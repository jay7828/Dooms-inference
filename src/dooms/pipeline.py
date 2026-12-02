"""End-to-end pipeline: 01 decompose -> 02 recipes -> 03 parameters -> per-subtask 04 grounding -> compile -> execute."""
from __future__ import annotations

import json
import re
import time
import traceback
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

import imageio
import numpy as np

from .agents.base import AgentError
from .agents.parameter_setter import ParameterSetter
from .agents.skill_generator import SkillGenerator
from .agents.task_decomposer import TaskDecomposer
from .agents.vision_grounder import GroundingError, OracleGrounder, VisionGrounder
from .bench.success_checks import evaluate
from .execution.compiler import compile_subtask
from .execution.runtime import Runtime
from .llm.base import LLMClient, Usage
from .controllers.library import keypoint_of, referenced_keypoints
from .llm.schemas import ControllerSpec, Decomposition, KeypointRequest, Subtask
from .advisor import make_advisor
from .monitor import Monitor
from .perception.keypoint_store import KeypointStore
from .skills import Skill, SkillLibrary, generalize
from .controllers.base import Context
from .perception.backproject import points_world
from .perception.geometry import stain_region
from .perception.clearance import analyze_reach, describe
from .perception.viz import draw_points, draw_regions, encode_jpeg
from .sim.mujoco_env import MuJoCoEnv
from .task import TaskSpec

MAX_EPISODE_SIM_SECONDS = 240.0
GRASP_TCP_MIN = 0.012          # m: never push the fingertips lower than this above the table for a searched grasp
HOVER_MIN = 0.05              # m: carry a held opening at least this far above the post before inserting
PUT_BACK = 0.03                # m: putting an object down this close to where it was picked up changes nothing
STACKED_ON = 0.045             # m: a point this close sideways and higher than the grasped one is on the object grasped
MAX_PLAN_ROUNDS = 2
WIPE_AGAIN = 4                 # go over what is left of a wiped area at most this many more times
WIPE_FIRM, WIPE_MAX = 40.0, 90.0    # N: a wipe presses at least this hard; repeated ones harder, up to the maximum
FELL = 0.02                   # m: a placed object this much lower than where it was let go has fallen
HELD_SOURCE_RADIUS = 0.15      # m: keypoints a stage moves as held are attached at grasp if this close to the fingers


class Infeasible(Exception):
    """The Task Decomposer judged the command impossible for this robot in this scene."""


@dataclass
class EpisodeResult:
    task: str
    seed: int
    success: bool = False
    error: str = ""
    subtasks_total: int = 0
    subtasks_ok: int = 0
    replans: int = 0
    retries: int = 0
    llm_calls: int = 0
    llm_calls_by_agent: dict = field(default_factory=dict)
    input_tokens: int = 0
    output_tokens: int = 0
    cost_usd: float = 0.0
    llm_latency_s: float = 0.0
    jev_calls: int = 0
    jev_latency_s: float = 0.0
    jev_cost_usd: float = 0.0
    advisor: str = "rules"
    advisor_log: list = field(default_factory=list)   # shadow mode: rule-vs-Jev answers per decision
    wall_s: float = 0.0
    sim_s: float = 0.0
    grounding_err_mm: list = field(default_factory=list)
    refined_err_mm: list = field(default_factory=list)      # after wrist-camera re-grounding
    wrist_refinements: int = 0
    regrounds: int = 0
    infeasible: bool = False
    obstacles: list = field(default_factory=list)          # what blocked the task (descriptions the agents got)
    obstacles_cleared: int = 0
    skills_new: list = field(default_factory=list)
    skills_reused: list = field(default_factory=list)
    observations: str = ""
    normal_err_deg: list = field(default_factory=list)
    predicates: dict = field(default_factory=dict)
    verified: bool = True   # False when no ground-truth predicate exists for the command
    subtask_log: list = field(default_factory=list)


class Pipeline:
    def __init__(self, env: MuJoCoEnv, llm: LLMClient, cfg: dict, task: TaskSpec, run_dir: Path | None = None,
                 emit=None, library: SkillLibrary | None = None):
        from .robots import apply_profile
        cfg = apply_profile(cfg, env.profile)               # this arm's speeds / options
        if env.task.scene_context != task.scene_context:      # the scene as this arm sees it (scaled objects, its gripper)
            task = task.model_copy(update={"scene_context": env.task.scene_context})
        self.env, self.llm, self.cfg, self.task = env, llm, cfg, task
        self.emit = emit or (lambda e: None)
        self.run_dir = Path(run_dir) if run_dir else None
        pc = cfg["pipeline"]
        bc = {**cfg["bedrock"], "robot": env.profile.id}    # agents pick the arm's spec / controller notes from this
        self.decomposer = TaskDecomposer(llm, bc)
        self.skillgen = SkillGenerator(llm, bc)
        self.paramset = ParameterSetter(llm, bc)
        self.grounder = (OracleGrounder(env) if pc["grounding"] == "oracle"
                         else VisionGrounder(llm, bc, refine_iters=pc["refine_iters"]))
        if isinstance(self.grounder, VisionGrounder):
            self.grounder.geometric = pc.get("geometric_grounding", True)
            self.grounder.mask = not self.grounder.geometric and pc.get("geometric_grounding_mode") == "mask"
            self.grounder.max_open, self.grounder.finger = env.max_width, env.profile.finger
        self.runtime = Runtime(env, cfg, env.q_home)
        self.monitor = Monitor(getattr(env, "grasp_min_width", env.profile.grasp_min_width))
        self.advisor = make_advisor(cfg)
        self.store = KeypointStore()
        self.res: EpisodeResult | None = None
        self._t_start = 0.0
        self._start_pos: dict = {}
        lib_dir = pc.get("skill_library_dir")
        if library is None and lib_dir:
            from . import DATA_DIR
            library = SkillLibrary(Path(lib_dir) if Path(lib_dir).is_absolute() else DATA_DIR / lib_dir)
        self.library = library
        self._infos: list[dict] = []
        self._recipes, self._current = None, 0
        self._released: dict = {}      # held keypoints and where they were let go, until checked
        self._reobserved = False       # held offset keypoints already looked at again for the current grasp
        self._stage_start = 0          # recipe index where the current scene stage began (resume point for regrounds)
        self._plan_params = None
        self._final_ok: dict[int, bool] = {}
        for a in (self.decomposer, self.skillgen, self.paramset, self.grounder):
            a.emit = self.emit

    # ------------------------------------------------------------------ helpers
    def _save(self, name: str, data):
        if self.run_dir is None:
            return
        self.run_dir.mkdir(parents=True, exist_ok=True)
        p = self.run_dir / name
        if isinstance(data, np.ndarray):
            imageio.imwrite(p, data)
        else:
            p.write_text(data if isinstance(data, str) else json.dumps(data, indent=2, default=float))

    def _plan(self, failure_context: str | None):
        obs = self.env.render("scene")
        t, pc = self.task, self.cfg["pipeline"]
        if pc.get("use_decomposer", True):
            dec = self.decomposer.run(t.instruction, obs, t.scene_context, failure_context)
        else:
            dec = Decomposition(subtasks=[Subtask(id=1, name=t.instruction, description="Complete the whole task")])
        self.res.observations = dec.observations
        if not dec.feasible:
            raise Infeasible(dec.reason)
        recipes, infos = self.skillgen.run(t.instruction, dec, t.keypoints, self.library, failure_context)
        self._infos = infos
        self.emit({"type": "recipes", "recipes": [r.model_dump() for r in recipes.recipes],
                   "skills": [{"subtask_id": i["subtask_id"], "skill": i["skill_name"], "reused": i["reused"],
                               "description": i["description"]} for i in infos],
                   "library_size": len(self.library.names()) if self.library else 0})
        hints = {i["subtask_id"]: dict(self.library.get(i["skill_name"]).defaults) for i in infos
                 if i["reused"] and self.library and self.library.get(i["skill_name"])}
        params = self.paramset.run(t.instruction, dec, recipes, obs, t.scene_context, failure_context, hints=hints)
        self._plan_params = params
        return dec, recipes, params

    @staticmethod
    def _stages(recipes) -> list[int]:
        """Scene stage of each subtask: a release (Gripper open) may change the scene, so the subtasks after it are in
        a new stage. Keypoints first needed in a later stage are grounded when that stage begins, from a fresh look:
        at plan start they may be hidden (e.g. the top of a cube under another cube)."""
        out, s, holding = [], 0, False
        for r in recipes.recipes:
            out.append(s)
            for c in sorted((c for c in r.controllers if c.type == "Gripper"), key=lambda c: c.stage):
                if c.action == "close":
                    holding = True
                elif c.action == "open" and holding:      # a release; opening an empty gripper changes nothing
                    holding = False
                    s += 1
        return out

    def _stage_keypoints(self, recipes, start: int) -> list[str]:
        """Object keypoints first referenced by the subtasks of the stage that begins at recipe index `start`
        (or used there and needed again later)."""
        stages = self._stages(recipes)
        names: list[str] = []
        for i in range(start, len(recipes.recipes)):
            if stages[i] != stages[start]:
                break
            for k in referenced_keypoints(recipes.recipes[i].controllers):
                if k not in names:
                    names.append(k)
        return names

    def _ground_plan(self, recipes, tag: str, names: list[str] | None = None) -> None:
        """Ground object keypoints the plan needs (all of them, or `names`) that are not known yet, from a clean image
        of the scene."""
        need: dict[str, KeypointRequest] = {}
        for r in recipes.recipes:
            for k in r.keypoints:
                need.setdefault(k.name, k)
        wanted = [n for n in need if names is None or n in names]
        todo = [need[n] for n in self.store.missing(wanted)]
        if not todo:
            return
        obs = self.env.render("scene")
        if isinstance(self.grounder, VisionGrounder):
            self.grounder.grasp_names = self._grasp_names(recipes)
            self.grounder.wipe_names = {c.target for r in recipes.recipes for c in r.controllers if c.type == "Wipe"}
        kps = self.grounder.ground(todo, obs)
        self.store.update(kps)
        pixels = getattr(self.grounder, "last_pixels", None)
        if pixels:
            self._save(f"{tag}_grounding.png", draw_points(obs.rgb, pixels))
        if getattr(self.grounder, "mask_regions", None):        # mask baseline only: the regions it used
            self._save(f"{tag}_mask.png", draw_regions(obs.rgb, self.grounder.mask_regions))
        overlay = draw_points(obs.rgb, pixels) if pixels else obs.rgb
        import base64
        self.emit({"type": "grounding", "image": base64.b64encode(encode_jpeg(overlay, 85)).decode(),
                   "keypoints": {n: {"pos": k.pos.round(4).tolist(),
                                     "normal": None if k.normal is None else k.normal.round(3).tolist(),
                                     "pixel": pixels.get(n) if pixels else None} for n, k in kps.items()}})
        for name, kp in kps.items():
            if self.env.has_keypoint(name):
                gt_p, gt_n = self.env.gt_keypoint(name)
                self.res.grounding_err_mm.append(float(np.linalg.norm(kp.pos - gt_p) * 1000))
                if kp.normal is not None:
                    self.res.normal_err_deg.append(float(np.degrees(np.arccos(np.clip(kp.normal @ gt_n, -1, 1)))))

    @staticmethod
    def _grasp_names(recipes) -> set[str]:
        """Keypoints the fingers are lowered onto before closing (not pushes, where the gripper closes first)."""
        out = set()
        for r in recipes.recipes:
            close = [c.stage for c in r.controllers if c.type == "Gripper" and c.action == "close"]
            if close:
                out |= {c.target for c in r.controllers if c.type == "PosAlign" and c.source == "eef_tcp" and c.axis == "z"
                        and c.target != "eef_tcp" and c.stage < min(close)
                        and not re.search(r"push|start", c.target or "")}
        return out

    def _mask_axis(self, recipe, recipes, values: dict) -> tuple:
        """Mask baseline: the only use of the region's axis. A hand lowered onto a grasp point the region placed closes
        across the region's principal axis (eef_y at 90 deg to it), as ON does with its measured axis. Nothing else."""
        g, grasps = self.grounder, self._grasp_names(recipes)
        hits = [c for c in recipe.controllers if c.type == "PosAlign" and c.source == "eef_tcp" and c.axis == "z"
                and c.target in grasps and c.target in g.mask_measured and c.target in self.store.kps
                and self.store.kps[c.target].axis is not None]
        if not hits:
            return recipe, values
        recipe, values = recipe.model_copy(deep=True), dict(values)
        for c in hits:
            recipe.controllers = [x for x in recipe.controllers
                                  if not (x.type == "YawAlign" and x.stage == c.stage and x.arm == c.arm)]
            name = f"mask_yaw_{c.arm}_{c.stage}"
            recipe.controllers.append(ControllerSpec(type="YawAlign", source="eef_y", target=f"{c.target}_axis", param=name,
                                                     priority=2, stage=c.stage, arm=c.arm))
            values[name] = 90.0
        return recipe, values

    def _apply_geometry(self, recipe, recipes, values: dict) -> tuple:
        """Make the plan use what was measured: (1) a searched grasp has a required finger direction and a safe depth;
        (2) a square opening over a square post must be turned square to it."""
        g = self.grounder
        if isinstance(g, VisionGrounder) and g.mask:
            return self._mask_axis(recipe, recipes, values)
        if not isinstance(g, VisionGrounder) or not g.geometric:
            return recipe, values
        recipe, values = recipe.model_copy(deep=True), dict(values)

        def yaw(axis_of: str, deg: float, stage: int, override: bool):
            cur = [c for c in recipe.controllers if c.type == "YawAlign" and c.stage == stage]
            if cur and not override:
                return
            recipe.controllers = [c for c in recipe.controllers if c not in cur]
            name = f"geo_yaw_{stage}"
            recipe.controllers.append(ControllerSpec(type="YawAlign", source="eef_y", target=f"{axis_of}_axis", param=name,
                                                     priority=2, stage=stage))
            values[name] = deg

        for c in list(recipe.controllers):
            if c.type == "PosAlign" and c.source == "eef_tcp" and c.axis == "z" and c.target in g.grasp_measured:
                yaw(c.target, 90.0, c.stage, override=True)
                if any(x.type == "Gripper" and x.action == "close" for x in recipe.controllers):
                    z = float(self.store.kps[c.target].pos[2]) if c.target in self.store.kps else 0.02
                    lowest = min(GRASP_TCP_MIN - z, -0.002)
                    values[c.param] = float(np.clip(values[c.param], lowest, max(lowest, -0.006)))
        for c in list(recipe.controllers):
            if c.type == "Wipe":
                values[c.param] = max(values[c.param], WIPE_FIRM)
                if not any(x.type == "AxisAlign" and x.stage == c.stage for x in recipe.controllers):
                    recipe.controllers.append(ControllerSpec(type="AxisAlign", source="eef_z", target="world_z",
                                                             param="geo_flat", priority=2, stage=c.stage))
                    values["geo_flat"] = 180.0
        pairs = {(c.source, c.target) for r in recipes.recipes for c in r.controllers if c.type == "Insert"}
        for c in list(recipe.controllers):
            if (c.source, c.target) in pairs and c.type in ("PosAlign", "Insert"):
                kp = self.store.kps.get(c.target)
                if kp is not None and kp.axis is not None and c.target in g.measured:
                    yaw(c.target, 0.0, c.stage, override=False)
        # the point that is inserted is the point to hover over the post (not the handle the object is held by)
        for src, dst in pairs:
            for c in recipe.controllers:
                if c.type == "PosAlign" and c.target == dst and c.source != src and c.source in self.store.held \
                        and src in self.store.held:
                    c.source = src
        # a top-down gripper stays pointing down while it moves a held object, even if the plan forgot to say so
        for st in {c.stage for c in recipe.controllers if c.type in ("PosAlign", "Insert") and c.source in self.store.held}:
            if not any(c.type == "AxisAlign" and c.stage == st for c in recipe.controllers):
                recipe.controllers.append(ControllerSpec(type="AxisAlign", source="eef_z", target="world_z",
                                                         param="geo_down", priority=2, stage=st))
                values["geo_down"] = 180.0
        # carry up first, then across: at low height the held object would hit the post / the object it goes onto
        zs = [c for c in recipe.controllers if c.type == "PosAlign" and c.axis == "z" and c.stage == 0
              and c.source in self.store.held and c.target not in ("eef_tcp", c.source) and c.target in self.store.kps]
        if zs and not any(c.type in ("Insert", "Force", "Gripper") and c.stage == 0 for c in recipe.controllers):
            c = zs[0]
            if (c.source, c.target) in pairs:
                values[c.param] = max(values[c.param], HOVER_MIN)
            s = self.env.state()
            src, dst = self.store.snapshot([c.source], s)[c.source].pos, self.store.kps[c.target].pos
            if src[2] < dst[2] + values[c.param] - 0.01 and np.linalg.norm(src[:2] - dst[:2]) > 0.06:
                for x in recipe.controllers:
                    x.stage += 1
                recipe.controllers += [c.model_copy(update={"stage": 0})] + [
                    x.model_copy(update={"stage": 0}) for x in recipe.controllers if x.type == "AxisAlign" and x.stage == 1]
        return recipe, values

    def _finish_wipe(self, recipe, name: str, values: dict) -> str | None:
        """After a Wipe: look (from home) at what is left of each area and go over it again, pressing harder each time.
        Returns what went wrong, or None."""
        wipes = [c for c in recipe.controllers if c.type == "Wipe"]
        for c in wipes:
            kp = self.store.kps.get(c.target)
            if kp is None or kp.colour is None:
                continue
            for k in range(WIPE_AGAIN + 1):
                self.runtime.go_home()
                left = stain_region(self.env.render("scene"), 0, 0, like=kp.colour)
                if left is None:
                    break
                if k == WIPE_AGAIN:
                    return f"part of '{c.target}' is still there after wiping it {k + 1} times"
                self.store.kps[c.target] = replace(kp, pos=np.array([*left[0].mean(axis=0), 0.0]), region=left[0])
                vals = {**values, c.param: min(max(values[c.param], WIPE_FIRM) * 1.25 ** (k + 1), WIPE_MAX)}
                again = compile_subtask(recipe, name, vals)
                out = self.runtime.run_subtask(again, lambda: self.store.snapshot([c.target], self.env.state()))
                self.res.subtask_log.append({"plan": "wipe again", "subtask": recipe.subtask_id, "name": name, "attempt": k + 1,
                                             "reason": out.reason, "ok": out.success, "sim_s": round(out.sim_seconds, 2),
                                             "gripper_mm": 0.0, "verdict": f"{len(left[0])} px left", "script": again.to_text(),
                                             "keypoints": {}})
        return None

    def _verify_release(self, recipes, i: int) -> str | None:
        """After a contact placement or insertion was released: is the object still where it was let go? Looked at with
        depth, from home if the arm hides it. Returns what went wrong, or None (also when it cannot be seen)."""
        rel, self._released = self._released, {}
        if not rel or not self.cfg["pipeline"].get("verify_release", True) or not isinstance(self.grounder, VisionGrounder):
            return None
        stages = self._stages(recipes)
        before = [c for k, r in enumerate(recipes.recipes) if k <= i and stages[k] == stages[i] for c in r.controllers]
        inserted = any(c.type == "Insert" for c in before)
        if not inserted and not any(c.type == "Force" for c in before):
            return None                                        # dropped on purpose (into a box): nothing to compare
        for n, pos in rel.items():
            if n not in self._grasp_names(recipes):
                continue
            # with the hand over the place the view of it is not reliable: move away before looking
            over = np.linalg.norm(self.env.state().tcp_pos[:2] - pos[:2]) < 0.06
            z = None if over else self._surface_at(pos[:2], pos[2] + 0.03)
            if z is None:
                self.runtime.go_home()
                z = self._surface_at(pos[:2], pos[2] + 0.03)
            if z is None:
                continue
            if inserted and z < 0.01:
                return f"after release, nothing is at the place where '{n}' was inserted (it came off)"
            if not inserted and z < pos[2] - FELL:
                return (f"after release, '{n}' is not where it was placed: the surface there is {1000 * (pos[2] - z):.0f} mm "
                        "lower (it fell)")
        return None

    def _surface_at(self, xy, below: float, r: float = 0.012) -> float | None:
        obs = self._without_arm(self.env.render("scene"))
        if obs.depth is None:
            return None
        h, w = obs.depth.shape
        vs, us = np.mgrid[0:h, 0:w]
        p = points_world(obs, us.ravel(), vs.ravel())[obs.depth.ravel() > 0]
        # what is higher than the object can be is the arm, in front of the place
        near = p[(np.linalg.norm(p[:, :2] - np.asarray(xy), axis=1) < r) & (p[:, 2] < below)]
        return float(np.percentile(near[:, 2], 80)) if len(near) >= 10 else None

    def _wrist_refine(self, recipe) -> None:
        """Coarse-to-fine grounding: when the gripper is about to reach for a keypoint and already hovers near it,
        look again with the wrist camera (closer, so the same pointing error costs fewer millimetres)."""
        if not self.cfg["pipeline"].get("wrist_refine", True) or not hasattr(self.grounder, "refine_iters"):
            return
        s = self.env.state()
        names = []
        for c in recipe.controllers:
            k = keypoint_of(c.target) if c.type == "PosAlign" and c.source == "eef_tcp" else None
            if k and k in self.store.kps and k not in self.store.held and k not in names:
                names.append(k)
        for n in names:
            old = self.store.kps[n]
            if np.linalg.norm(old.pos[:2] - s.tcp_pos[:2]) > 0.10:      # not above it yet: a close-up is useless
                continue
            obs = self.env.render("wrist")
            try:
                new = self.grounder.ground([KeypointRequest(name=n, description=next((k.description for k in recipe.keypoints if k.name == n), self.task.keypoints.get(n, "")))], obs)[n]
            except (GroundingError, AgentError) as e:
                self.emit({"type": "status", "text": f"wrist re-grounding of {n} failed, keeping the scene estimate ({e})"})
                continue
            jump = np.linalg.norm(new.pos - old.pos)
            if jump > 0.06:                                                  # implausible: keep the old estimate
                self.emit({"type": "status", "text": f"wrist re-grounding of {n} moved it {jump * 100:.0f} cm - rejected"})
                continue
            self.store.kps[n] = new
            self.res.wrist_refinements += 1
            if self.env.has_keypoint(n):
                self.res.refined_err_mm.append(float(np.linalg.norm(new.pos - self.env.gt_keypoint(n)[0]) * 1000))
            pixels = getattr(self.grounder, "last_pixels", None)
            import base64
            self.emit({"type": "grounding", "source": "wrist close-up",
                       "image": base64.b64encode(encode_jpeg(draw_points(obs.rgb, pixels) if pixels else obs.rgb, 85)).decode(),
                       "keypoints": {k: {"pos": v.pos.round(4).tolist(), "normal": None if v.normal is None else v.normal.round(3).tolist(),
                                         "pixel": (pixels or {}).get(k)} for k, v in self.store.kps.items() if k not in self.store.held}})

    def _commit_skills(self, episode_ok: bool) -> None:
        """Learn: save NEW skills after a successful episode; update the stats of reused ones."""
        if self.library is None or not self._infos or self._plan_params is None:
            return
        for info in self._infos:
            sid, name = info["subtask_id"], info["skill_name"]
            rec = info["recipe"]
            declared = {p.name for p in rec.params}
            values = {k: v for k, v in ParameterSetter.values_for(self._plan_params, sid).items() if k in declared}
            if info["reused"]:
                if sid in self._final_ok:
                    self.library.record(name, self._final_ok[sid], values)
                    self.res.skills_reused.append(name)
            elif episode_ok and self._final_ok.get(sid, False):
                roles = sorted(info["role_bindings"])
                self.library.add(Skill(name=name, description=info["description"].strip(), roles=roles,
                                       controllers=generalize(rec.controllers, info["role_bindings"]),
                                       params=rec.params, defaults=values, uses=1, successes=1))
                self.res.skills_new.append(name)
        self.emit({"type": "library", "skills": self.library.api()})

    def _stage_done(self, stage) -> None:
        """Runtime hook: a stage converged -> update what the robot is holding (keypoint tracking)."""
        actions = [c.action for c in stage if c.name == "Gripper"]
        if "close" in actions and self.env.state().gripper_width >= self.monitor.min_grasp_width:
            s = self.env.state()
            # a point the held object will be moved TO is on something else (the cube next to it): never attach it,
            # however close, or the destination would travel with the hand
            dest = self._held_targets()
            self.store.on_grasp([k for k in self.store.kps if k not in dest], s)
            # keypoints this scene stage later MOVES as a held object (PosAlign source) are on the grasped object even
            # when farther from the fingers (the centre of a ring held by its handle): attach them too
            self.store.on_grasp([k for k in self._held_sources() if k in self.store.kps], s, radius=HELD_SOURCE_RADIUS)
        elif "open" in actions:
            s = self.env.state()
            self._released = {n: k.pos.copy() for n, k in self.store.snapshot(list(self.store.held), s).items()}
            self.store.on_release(self.env.state())
            self._reobserved = False

    def _reobserve_held(self, recipes) -> None:
        """Once per grasp, after the held object is lifted clear: look again at held keypoints that are OFFSET from the
        fingers (the centre of a ring held by its handle) and correct their offsets. An object shifts or turns while
        the fingers close on it, and a 1 cm error at an offset point decides whether it fits over a post. The point is
        lifted at its tracked height (a hole has no surface of its own)."""
        if self._reobserved or not self.store.held or not hasattr(self.grounder, "refine_iters"):
            return
        s = self.env.state()
        if s.tcp_pos[2] < 0.08:                                    # not lifted clear yet
            return
        names = [n for n, (r, _) in self.store.held.items() if n not in getattr(self.grounder, "measured", ()) and np.linalg.norm((s.tcp_rot @ r)[:2]) > 0.02]
        if not names:
            return
        self._reobserved = True
        desc = {k.name: k for r in recipes.recipes for k in r.keypoints}
        reqs = [desc[n] for n in names if n in desc]
        if not reqs:
            return
        snap = self.store.snapshot(names, s)
        try:
            kps = self.grounder.ground(reqs, self.env.render("scene"), heights={n: float(snap[n].pos[2]) for n in names})
        except (GroundingError, AgentError, ValueError) as e:
            self.emit({"type": "status", "text": f"could not look again at the held object ({e}); keeping the estimate"})
            return
        for n, kp in kps.items():
            if np.linalg.norm(kp.pos - snap[n].pos) < 0.04:          # larger jumps are implausible: keep the old one
                moved = self.store.reattach(n, kp.pos, self.env.state())
                self.res.subtask_log.append({"plan": "reobserve", "subtask": 0, "name": f"look again at held {n}",
                                             "attempt": 0, "reason": f"corrected by {moved * 1000:.0f} mm", "ok": True,
                                             "sim_s": 0.0, "gripper_mm": 0.0, "verdict": "", "script": "", "keypoints": {}})

    def _held_targets(self) -> set[str]:
        """Destination keypoints: PosAlign/Insert targets of a held point, other than that point itself."""
        recipes = getattr(self, "_recipes", None)
        if recipes is None:
            return set()
        stages = self._stages(recipes)
        cur = stages[self._current]
        return {c.target for i, r in enumerate(recipes.recipes) if stages[i] == cur and i >= self._current
                for c in r.controllers if c.type in ("PosAlign", "Insert") and c.source and c.target
                and c.source != "eef_tcp" and c.target not in ("eef_tcp", c.source)}

    def _held_sources(self) -> list[str]:
        """Object keypoints used as the moved point (PosAlign source) by subtasks of the current scene stage."""
        recipes = getattr(self, "_recipes", None)
        if recipes is None:
            return []
        stages = self._stages(recipes)
        cur = stages[self._current]
        out: list[str] = []
        for i, r in enumerate(recipes.recipes):
            if stages[i] != cur or i < self._current:
                continue
            for c in r.controllers:
                if c.type in ("PosAlign", "Insert") and c.source and c.source not in ("eef_tcp",) and c.source not in out:
                    out.append(c.source)
        return out

    def _finger_dir(self, recipe, values: dict) -> np.ndarray:
        """Horizontal direction along which the open fingers will lie when this subtask grasps."""
        st = self.env.state()
        yaw = next((c for c in recipe.controllers if c.type == "YawAlign"), None)
        if yaw is not None:
            try:
                names = [k.name for k in recipe.keypoints]
                v = Context(self.env, st, self.store.snapshot(names, st), self.cfg).vector(yaw.target)[:2]
                if np.linalg.norm(v) > 1e-6:
                    v = v / np.linalg.norm(v)
                    ang = values.get(yaw.param, 90.0)
                    return np.array([-v[1], v[0]]) if abs(ang - 90) < 45 else v
            except KeyError:
                pass
        e = st.tcp_rot[:, 1][:2]
        return e / np.linalg.norm(e)

    @staticmethod
    def _busy_hand(recipes) -> str | None:
        """A plan that sends the gripper to another object while it still holds the first one cannot work."""
        holding = None
        for r in recipes.recipes:
            for st in sorted({c.stage for c in r.controllers}):
                cs = [c for c in r.controllers if c.stage == st]
                if holding:
                    other = next((c.target for c in cs if c.type == "PosAlign" and c.source == "eef_tcp"
                                  and c.target not in (None, "eef_tcp", holding)), None)
                    if other:
                        return (f"subtask {r.subtask_id} moves the gripper to '{other}' while it still holds the object grasped at "
                                f"'{holding}'. The gripper can hold only one object: put the held object down where it should go "
                                "(move the HELD keypoint there, lower it, release, retract) before approaching anything else.")
                for c in cs:
                    if c.type == "Gripper" and c.action == "open":
                        holding = None
                    elif c.type == "Gripper" and c.action == "close" and holding is None:
                        holding = next((x.target for x in r.controllers if x.type == "PosAlign" and x.source == "eef_tcp"
                                        and x.stage < st and x.target != "eef_tcp"), None)
        return None

    def _put_back(self, recipes) -> str | None:
        """A plan that puts an object down where it was picked up changes nothing; and an object cannot be put on top of the
        one that stands on it."""
        grasps, i0 = self._grasp_names(recipes), self._stage_start
        stages = self._stages(recipes)
        for i, r in enumerate(recipes.recipes):
            if i < i0 or stages[i] != stages[i0]:
                continue
            for c in r.controllers:
                if c.type == "PosAlign" and c.axis == "x" and c.source in grasps and c.target not in (None, "eef_tcp", c.source):
                    a, b = self.store.kps.get(c.source), self.store.kps.get(c.target)
                    d = np.linalg.norm(a.pos[:2] - b.pos[:2]) if a is not None and b is not None else np.inf
                    # the grasp point of a cube with another on top of it is on the part still visible: its edge, up to
                    # about a cube's width from the upper one's centre
                    if d < STACKED_ON and b.pos[2] > a.pos[2] + 0.015:
                        return (f"'{c.target}' is directly ABOVE '{c.source}': that object stands on the one the plan picks up, so "
                                "it cannot be picked up and put on top of it. First move the upper object to a free place "
                                "(an empty spot on the table), then continue.")
                    if d < PUT_BACK:
                        return (f"the plan picks up the object at '{c.source}' and puts it down at '{c.target}', which is where it was "
                                "picked up: that changes nothing. Compare the arrangement the instruction asks for (which object "
                                "must end up on or in which) with the arrangement in the image, and plan to reach the former.")
        return None

    def _check_geometry(self, recipes, params) -> str | None:
        """A top-down gripper cannot point opposite to a sideways-facing surface (e.g. the cap of a bottle lying down)."""
        for recipe in recipes.recipes:
            values = ParameterSetter.values_for(params, recipe.subtask_id)
            for c in recipe.controllers:
                if not (c.type == "AxisAlign" and c.source in ("eef_z", "eef_z_axis") and (c.target or "").endswith(("_normal", "_norm"))):
                    continue
                k = keypoint_of(c.target)
                kp = self.store.kps.get(k)
                if kp is None or kp.normal is None or k in self.store.held:
                    continue
                if values.get(c.param, 180.0) > 120 and abs(float(kp.normal[2])) < 0.6:
                    n = kp.normal
                    return (f"Surface check: keypoint '{k}' lies on a surface whose normal points SIDEWAYS (n = {n[0]:+.2f}, "
                            f"{n[1]:+.2f}, {n[2]:+.2f} in world x, y, z). Aligning the gripper with it (AxisAlign eef_z vs "
                            f"{c.target}, {values.get(c.param, 180.0):.0f} deg) would make the gripper point horizontally, which this "
                            "top-down gripper cannot do. Do NOT clear anything: re-plan the task and grasp/target a point on an "
                            "UPWARD-facing surface instead (for an object lying on its side, define new keypoints such as "
                            "`<obj>_body_center`: the top of its body, and `<obj>_cap_end`: its far end). To point the gripper "
                            "straight down use AxisAlign(eef_z, world_z, 180) - never the measured normal of a curved surface.")
        return None

    def _without_arm(self, obs):
        """Blank the depth pixels of the robot's own hand (known from kinematics): it is not an obstacle."""
        if obs.depth is None:
            return obs
        h, w = obs.depth.shape
        vs, us = np.mgrid[0:h, 0:w]
        p = points_world(obs, us.ravel(), vs.ravel())
        t = self.env.state().tcp_pos
        hand = (np.linalg.norm(p[:, :2] - t[:2], axis=1) < 0.12) & (p[:, 2] > t[2] - 0.02)
        return replace(obs, depth=np.where(hand.reshape(h, w), 0.0, obs.depth).astype(obs.depth.dtype))

    def _check_obstacles(self, recipes, params) -> str | None:
        """Depth-based clearance check at every grasp target: would a finger hit a neighbouring object?"""
        obs = self._without_arm(self.env.render("scene"))
        geo = isinstance(self.grounder, VisionGrounder) and self.grounder.geometric
        if obs.depth is None:                                   # RGB-only camera: no height map to check against
            return None
        for recipe in recipes.recipes:
            if not any(c.type == "Gripper" and c.action == "close" for c in recipe.controllers):
                continue
            targets = []
            for c in recipe.controllers:
                k = keypoint_of(c.target) if c.type == "PosAlign" and c.source == "eef_tcp" else None
                if k and k in self.store.kps and k not in self.store.held and k not in targets:
                    targets.append(k)
            values = ParameterSetter.values_for(params, recipe.subtask_id)
            for k in targets:
                if k in getattr(self.grounder, "grasp_measured", ()):      # the search already checked both fingers
                    continue
                fd = self._finger_dir(recipe, values)
                res = analyze_reach(obs, self.store.kps[k].pos[:2], fd, finger=self.env.profile.finger)
                kp = self.store.kps[k]
                if res.get("blocked") and geo and kp.axis is not None and kp.axis_sym == 90.0:
                    # a square face can be gripped across either pair of sides: use the free one, and commit to it
                    other = np.array([-fd[1], fd[0]])
                    if analyze_reach(obs, kp.pos[:2], other, finger=self.env.profile.finger).get("blocked") is False:
                        kp.axis, kp.axis_sym = np.array([-other[1], other[0], 0.0]), 180.0
                        self.grounder.grasp_measured.add(k)      # the yaw is now part of the grasp
                        continue
                if res.get("blocked"):
                    nearby = {n: kp.pos for n, kp in self.store.kps.items() if n != k}
                    return describe(res, k, nearby)
        return None

    def _execute_plan(self, dec, recipes, params, tag: str, check_obstacles: bool = False, start: int = 0) -> str | None:
        """Run the subtasks from index `start` on; return a failure description or None. Keypoints are grounded per
        scene stage (see `_stages`): those of the first stage now, later ones when their stage begins."""
        pc = self.cfg["pipeline"]
        names = {s.id: s.name for s in dec.subtasks}
        stages = self._stages(recipes)
        if start == 0:
            self._final_ok = {}
        self._stage_start = start
        self.monitor.reset()
        self.monitor.expect_grasp = not dec.clears_obstacle
        self.store.clear()
        try:
            self._ground_plan(recipes, tag, self._stage_keypoints(recipes, start))
        except (GroundingError, AgentError) as e:
            return f"grounding failed: {e}"
        if start == 0 and not dec.clears_obstacle and self.cfg["pipeline"].get("plan_check", True):
            wrong = self._busy_hand(recipes) or self._put_back(recipes)
            if wrong:
                return "PLAN: " + wrong
        if check_obstacles and self.cfg["pipeline"].get("obstacle_check", True):
            blocked = self._check_geometry(recipes, params) or self._check_obstacles(recipes, params)
            if blocked:
                return "OBSTACLE: " + blocked
        self.res.subtasks_total += len(dec.subtasks) - start
        for i in range(start, len(recipes.recipes)):
            recipe = recipes.recipes[i]
            self._recipes, self._current = recipes, i
            if i > start and stages[i] != stages[i - 1]:      # a release may have changed the scene: look again
                self._stage_start = i
                todo = [k for k in self._stage_keypoints(recipes, i) if k not in self.store.kps]
                if todo:
                    self.emit({"type": "status", "text": f"looking again for {', '.join(todo)}"})
                    self.runtime.go_home()
                    try:
                        self._ground_plan(recipes, f"{tag}s{stages[i]}", todo)
                    except (GroundingError, AgentError) as e:
                        return f"grounding failed: {e}"
            sid, name = recipe.subtask_id, names[recipe.subtask_id]
            values = ParameterSetter.values_for(params, sid)
            recipe, values = self._apply_geometry(recipe, recipes, values)
            script = compile_subtask(recipe, name, values)
            req_names = [k for k in dict.fromkeys([k.name for k in recipe.keypoints] + list(referenced_keypoints(recipe.controllers)))
                         if k in self.store.kps]
            for attempt in range(1 + pc["max_subtask_retries"]):
                if self.env.state().t - self._t_start > MAX_EPISODE_SIM_SECONDS:
                    return "episode time budget exhausted"
                snap = lambda: self.store.snapshot(req_names, self.env.state())
                self._wrist_refine(recipe)
                kps = snap()
                self.emit({"type": "subtask_start", "id": sid, "name": name, "attempt": attempt, "script": script.to_text()})
                out = self.runtime.run_subtask(script, snap, on_stage_done=self._stage_done)
                verdict = self.monitor.check(script, out)
                verdict = self.advisor.verdict(
                    verdict, name=name, actions=[c.action for st in script.stages for c in st if c.name == "Gripper"],
                    res=out, holding=self.monitor.holding, expect_grasp=self.monitor.expect_grasp)
                self.res.subtask_log.append({
                    "plan": tag, "subtask": sid, "name": name, "attempt": attempt, "reason": out.reason,
                    "sim_s": round(out.sim_seconds, 2), "gripper_mm": round(out.gripper_width * 1000, 1),
                    "ok": verdict.ok, "verdict": verdict.reason, "script": script.to_text(),
                    "keypoints": {k: v.pos.round(4).tolist() for k, v in kps.items()}})
                self.emit({"type": "subtask_end", "id": sid, "name": name, "ok": verdict.ok, "reason": out.reason,
                           "verdict": verdict.reason, "sim_s": round(out.sim_seconds, 2)})
                self._final_ok[sid] = verdict.ok
                if verdict.ok:
                    self.res.subtasks_ok += 1
                    if any(c.type == "Wipe" for c in recipe.controllers):
                        left = self._finish_wipe(recipe, name, values)
                        if left:
                            self._final_ok[sid] = False
                            return left
                    if self._released:
                        fell = self._verify_release(recipes, i)
                        if fell:
                            self.emit({"type": "status", "text": fell})
                            self.res.subtask_log[-1]["verdict"] = fell
                            self._final_ok[sid] = False
                            return fell
                    self._reobserve_held(recipes)
                    break
                if attempt < pc["max_subtask_retries"] and out.reason == "timeout":
                    self.res.retries += 1
                    continue
                return verdict.reason
        return None

    # ------------------------------------------------------------------ episode
    def run(self, seed: int, reset: bool = True) -> EpisodeResult:
        """reset=False continues from the simulator's current state (persistent session): the arm first returns
        home, objects stay wherever earlier commands left them."""
        t0 = time.time()
        self.res = res = EpisodeResult(task=self.task.name, seed=seed)
        self.llm.usage = Usage()
        if self.advisor.usage is not None:
            self.advisor.usage.calls.clear()
            self.advisor.shadow.clear()
        for a in (self.decomposer, self.skillgen, self.paramset, self.grounder):
            getattr(a, "trace", []).clear()
        pc = self.cfg["pipeline"]
        try:
            if reset:
                self.env.reset(seed)
            elif np.linalg.norm(self.env.state().q - self.env.q_home) > 0.05 or self.env.state().gripper_width < 0.87 * self.env.max_width:
                self.emit({"type": "status", "text": "returning to the home pose"})
                self.runtime.go_home()
            self._t_start = self.env.state().t
            gt = getattr(self.env, "ground_truth_env", self.env)       # real hardware: None (nothing to grade against)
            self._start_pos = {o.name: gt.object_pos(o.name).copy() for o in self.task.objects} if gt is not None else {}
            self.env.record = bool(pc.get("record_video", False)) and self.run_dir is not None
            self._save("scene.png", self.env.render("scene").rgb)
            failure = None
            replans_used, obstacle_rounds, plan_no, plan_rounds = 0, 0, 0, 0
            while True:
                dec, recipes, params = self._plan(failure)
                self._save(f"plan_{plan_no}.json", {"subtasks": dec.model_dump(), "recipes": recipes.model_dump(),
                                                    "params": params.model_dump(), "failure_context": failure})
                tries, action, start = 0, "replan", 0
                while True:
                    failure = self._execute_plan(
                        dec, recipes, params, tag=f"p{plan_no}" + (f"r{tries}" if tries else ""),
                        check_obstacles=(not dec.clears_obstacle) and obstacle_rounds < pc.get("max_obstacle_rounds", 2),
                        start=start)
                    if failure is None or failure.startswith(("OBSTACLE:", "PLAN:")) or "time budget" in failure:
                        break
                    action = self.advisor.recovery(
                        failure, regrounds_used=tries, max_regrounds=pc.get("max_regrounds", 0), replans_used=replans_used,
                        gripper_mm=self.env.state().gripper_width * 1000, sim_s=self.env.state().t - self._t_start)
                    if action != "reground":
                        break
                    # targeted feedback: the plan is probably fine, the perception was not -> home, look again, re-run
                    # from the start of the scene stage that failed (earlier stages are done: their objects have moved)
                    start = self._stage_start
                    tries += 1
                    res.regrounds += 1
                    self.emit({"type": "status", "text": f"{failure} - returning home to look again (attempt {tries + 1})"})
                    self.runtime.go_home()
                    if hasattr(self.grounder, "temp_boost"):
                        self.grounder.temp_boost = 0.4
                if hasattr(self.grounder, "temp_boost"):
                    self.grounder.temp_boost = 0.0
                plan_no += 1
                if failure is None:
                    if dec.clears_obstacle and plan_no < 8:      # obstacle gone: plan the actual task again from the new scene
                        self._commit_skills(True)
                        res.obstacles_cleared += 1
                        self.emit({"type": "status", "text": "obstacle cleared - looking at the scene again to plan the task"})
                        self.runtime.go_home()
                        continue
                    break
                if failure.startswith("PLAN:") and plan_rounds < MAX_PLAN_ROUNDS:
                    plan_rounds += 1
                    res.subtask_log.append({"plan": f"p{plan_no - 1}", "subtask": 0, "name": "plan check", "attempt": 0, "reason": failure,
                                            "ok": False, "sim_s": 0.0, "gripper_mm": 0.0, "verdict": failure, "script": "", "keypoints": {}})
                    failure = f"The proposed plan was rejected before it was executed (nothing has moved): {failure[5:].strip()}"
                    continue
                if failure.startswith("OBSTACLE:") and plan_no < 8:
                    obstacle_rounds += 1
                    res.obstacles.append(failure[len("OBSTACLE:"):].strip())
                    self.emit({"type": "obstacle", "text": res.obstacles[-1]})
                    continue                                       # `failure` is handed to the agents as planning context
                res.error = failure
                if action != "give_up" and replans_used < pc["max_replans"]:
                    replans_used += 1
                    res.replans += 1
                    self.emit({"type": "replan", "reason": failure})
                    self.runtime.go_home()
                    w = self.env.state().gripper_width
                    failure = (f"The previous plan failed: {failure}. The gripper is currently "
                               f"{'open' if w > 0.06 else 'closed'} (opening {w * 1000:.0f} mm). "
                               "Plan a recovery from the current scene.")
                    continue
                break
            if failure is None:
                res.error = ""
            self.runtime.hold(1.0)
            ev = (evaluate(gt, self.task, self._start_pos) if gt is not None
                  else {"success": None, "predicates": {}})
            res.verified = ev["success"] is not None
            res.success = ev["success"] if res.verified else (res.error == "")
            res.predicates = ev["predicates"]
            self._commit_skills(res.success)
        except Infeasible as e:
            res.error, res.infeasible, res.verified, res.success = f"cannot do this: {e}", True, False, False
        except Exception as e:  # keep benchmark runs going; the failure is recorded on the episode
            res.error = f"{type(e).__name__}: {e}"
            if self.run_dir is not None:
                self._save("traceback.txt", traceback.format_exc())
        u = self.llm.usage
        res.llm_calls, res.llm_calls_by_agent = u.n_calls, u.by_agent()
        res.input_tokens, res.output_tokens = u.input_tokens, u.output_tokens
        res.cost_usd = u.cost(self.cfg["bedrock"]["pricing"])
        res.llm_latency_s = u.latency_s
        res.advisor = self.advisor.name
        if self.advisor.usage is not None:
            j = self.advisor.usage
            res.jev_calls, res.jev_latency_s = j.n_calls, j.latency_s
            res.jev_cost_usd = j.cost(self.cfg.get("jev", {}).get("pricing", {"input_per_m": 0.042, "output_per_m": 0.0}))
            res.advisor_log = list(getattr(self.advisor, "shadow", []))
        res.wall_s = time.time() - t0
        res.sim_s = self.env.state().t - getattr(self, "_t_start", 0.0)
        if self.run_dir is not None:
            self._save("result.json", asdict(res))
            self._save("transcript.json", [t for a in (self.decomposer, self.skillgen, self.paramset, self.grounder)
                                           for t in getattr(a, "trace", [])])
            if self.env.frames:
                imageio.mimsave(self.run_dir / "video.mp4", self.env.frames, fps=pc.get("video_fps", 20),
                                macro_block_size=1)
        return res
