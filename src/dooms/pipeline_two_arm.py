"""The pipeline for two arms: same agents and plans, every controller names its arm (execution/two_arm.py)."""
from __future__ import annotations

import numpy as np

from .agents.vision_grounder import GroundingError, VisionGrounder
from .controllers.base import Keypoint
from .execution.two_arm import TwoArmRuntime, TwoArmStore
from .llm.schemas import ControllerSpec
from .monitor import Monitor, Verdict
from .perception.geometry import bar_point, handle_section
from .pipeline import Pipeline

MIDPOINT = "arms_midpoint"
VOCABULARY = {MIDPOINT: "the point on the table plane (z = 0) halfway between the two robot bases, on the straight line "
                        "between them; known exactly (nothing has to be seen there)"}
SAME_OBJECT = 0.30             # m: points of a grasped object the plan uses later are attached up to this far from the hand
GIVE_BACK = (0.05, 0.12)       # m: the giving hand stays this far on its own side of the point between the arms
GIVE_HEIGHT = (0.22, 0.32)     # m above the table plane
TAKE_AT, HAND_GAP, HEAD_ROOM = 0.020, 0.068, 0.050     # m: receiving hand from the free end; between hands; hand to head
RELOOK_MAX = 0.06              # m: a re-measured held point further off than this is something else
RAISED = 0.05                  # m: a held object this much higher than where it was seen is in the air
LOW_TOP = 0.08                 # m: a part whose top is lower than this stands or lies on the table
BAR_DEPTH = (-0.020, -0.012)   # m: fingertip depth on a free-standing or held bar
LOW_TCP, REACH_DOWN = 0.025, 0.034     # m: lowest fingertip height, and how far below a part's top the palm allows


class TwoArmMonitor(Monitor):
    def reset(self):
        self.hold = [False, False]
        self.holding = False

    def check(self, script, res) -> Verdict:
        if not res.success:
            return Verdict(False, f"subtask '{res.name}' did not finish ({res.reason} after {res.sim_seconds:.1f}s)")
        for arm in (0, 1):
            acts = [c.action for st in script.stages for c in st if c.name == "Gripper" and c.arm == arm]
            w = res.widths[arm]
            if "close" in acts:
                if w < self.min_grasp_width:
                    return Verdict(False, f"grasp missed: arm {arm}'s gripper closed to {w * 1000:.1f} mm on nothing")
                self.hold[arm] = True
            elif "open" in acts:
                self.hold[arm] = False
            elif self.hold[arm] and w < self.min_grasp_width:
                return Verdict(False, f"arm {arm} dropped the held object during the motion")
        self.holding = any(self.hold)
        return Verdict(True)


class TwoArmPipeline(Pipeline):
    def __init__(self, env, llm, cfg, task, **kw):
        task = task.model_copy(update={"keypoints": {**task.keypoints, **VOCABULARY}})
        super().__init__(env, llm, cfg, task, **kw)
        self.runtime = TwoArmRuntime(env, self.cfg)
        self.monitor = TwoArmMonitor(self.monitor.min_grasp_width)
        self.monitor.reset()
        self.store = TwoArmStore(env.arms)
        self.store.fixed = {MIDPOINT: Keypoint(MIDPOINT, np.array([env.base1[0] / 2, env.base1[1] / 2, 0.0]),
                                               np.array([0.0, 0.0, 1.0]))}
        self.store.clear()
        self._looked: set[str] = set()
        if isinstance(self.grounder, VisionGrounder):
            self.geo = bool(self.cfg["pipeline"].get("geometric_grounding", True))    # off only for ablations
            self.grounder.bars = self.geo
            if self.geo:
                self.grounder.workspace = ((0.20, env.base1[0] - 0.20), (-0.50, 0.50), (-0.02, 0.30))

    # ------------------------------------------------ plan structure
    @staticmethod
    def _stages(recipes) -> list[int]:
        """A new scene stage begins only when the LAST holding arm lets go (a handover is not a release)."""
        out, s, holding = [], 0, set()
        for r in recipes.recipes:
            out.append(s)
            for c in sorted((c for c in r.controllers if c.type == "Gripper"), key=lambda c: c.stage):
                if c.action == "close":
                    holding.add(c.arm)
                elif c.action == "open" and c.arm in holding:
                    holding.discard(c.arm)
                    s += not holding
        return out

    @staticmethod
    def _closing_moves(recipes) -> set[tuple[int, int]]:
        """(recipe index, arm): the arm's move in that subtask is followed by a subtask in which the same arm only closes its
        gripper (a plan often splits 'move to the handle' and 'close' in two). That move is a grasp approach all the same."""
        out = set()
        for i, r in enumerate(recipes.recipes):
            for arm in (0, 1):
                if not any(c.type == "PosAlign" and c.source == "eef_tcp" and c.arm == arm for c in r.controllers):
                    continue
                for nxt in recipes.recipes[i + 1:]:
                    mine = [c for c in nxt.controllers if c.arm == arm]
                    if not mine:
                        continue
                    if all(c.type == "Gripper" for c in mine) and any(c.action == "close" for c in mine):
                        out.add((i, arm))
                    break
        return out

    @staticmethod
    def _grasp_names(recipes) -> set[str]:
        out = set()
        split = TwoArmPipeline._closing_moves(recipes)
        for i, r in enumerate(recipes.recipes):
            for arm in (0, 1):
                close = [c.stage for c in r.controllers if c.type == "Gripper" and c.action == "close" and c.arm == arm]
                if (i, arm) in split:
                    close = [max([c.stage for c in r.controllers] + [0]) + 1]
                if close:
                    out |= {c.target for c in r.controllers if c.type == "PosAlign" and c.source == "eef_tcp" and c.arm == arm
                            and c.target not in ("eef_tcp", MIDPOINT) and c.stage < min(close)}
        return out

    def _same_object(self, arm: int) -> list[str]:
        """Points the plan uses from now on together with what `arm` holds: moved as held points, part of a held
        direction (A__to__B), or grasped by the other arm in a later subtask."""
        recipes, names = getattr(self, "_recipes", None), []
        if recipes is None:
            return names
        stages = self._stages(recipes)
        for i, r in enumerate(recipes.recipes):
            if stages[i] != stages[self._current] or i < self._current:
                continue
            for c in r.controllers:
                if c.type in ("YawAlign", "AxisAlign") and c.source and "__to__" in c.source and c.arm == arm:
                    names += c.source.split("__to__")
                if c.type in ("PosAlign", "Insert") and c.arm == arm and c.source not in (None, "eef_tcp"):
                    names.append(c.source)
                if i > self._current and c.type == "PosAlign" and c.arm != arm and c.source == "eef_tcp" and c.target != "eef_tcp":
                    names.append(c.target)
        return [n for n in dict.fromkeys(names) if n in self.store.kps and n not in self.store.fixed]

    def _stage_done(self, stage) -> None:
        for c in stage:
            if c.name != "Gripper":
                continue
            if c.action == "close" and self.env.arms[c.arm].state().gripper_width >= self.monitor.min_grasp_width:
                dest = self._held_targets()
                near = [k for k in self.store.kps if k not in dest and k not in self.store.fixed]
                self.store.grasp(c.arm, near, 0.06)
                self.store.grasp(c.arm, self._same_object(c.arm), SAME_OBJECT)
            elif c.action == "open":
                self.store.release(c.arm)
                self._looked.clear()

    def _relook(self, recipe) -> None:
        """Before a hand reaches for something the other hand holds in the air: measure where that bar really is (the object
        tips and turns while the first gripper closes on it). No model call: the tracked point says where to look."""
        for c in recipe.controllers if getattr(self, "geo", True) else ():
            n = c.target
            if not (c.type == "PosAlign" and c.source == "eef_tcp" and c.axis == "z" and n and self._in_air(n)
                    and c.arm not in self.store.holders(n)) or n in self._looked:
                continue
            self._looked.add(n)
            obs = self.env.render("scene")
            if obs.depth is None:
                continue
            now = self.store._now(n).pos
            got = bar_point(obs, now, max_width=self.env.max_width - 0.01)
            moved = None if got is None else float(np.linalg.norm(got[0] - now))
            if moved is not None and moved < RELOOK_MAX:
                self.store.reattach(n, got[0])
            self.res.subtask_log.append({"plan": "relook", "subtask": recipe.subtask_id, "name": f"look again at held {n}", "attempt": 0,
                                         "reason": "not seen" if moved is None else f"corrected by {1000 * moved:.0f} mm", "ok": True, "sim_s": 0.0,
                                         "gripper_mm": 0.0, "verdict": "", "script": "", "keypoints": {n: now.round(4).tolist()}})

    def _in_air(self, name: str) -> bool:
        kp = self.store.kps.get(name)
        return kp is not None and bool(self.store.holders(name)) and self.store._now(name).pos[2] > kp.pos[2] + RAISED

    @staticmethod
    def _handover_pair(recipes) -> tuple[str, str] | None:
        """(grip, take): one arm closes on `grip`, then the other closes on `take`, then the first opens."""
        closed: list[tuple[int, str]] = []
        moved: dict[int, str] = {}                     # the last point each arm's fingers were brought to
        for r in recipes.recipes:
            for x in r.controllers:
                if x.type == "PosAlign" and x.source == "eef_tcp" and x.target not in ("eef_tcp", MIDPOINT):
                    moved[x.arm] = x.target
            for c in sorted((c for c in r.controllers if c.type == "Gripper"), key=lambda c: c.stage):
                if c.action == "close":
                    t = next((x.target for x in r.controllers if x.type == "PosAlign" and x.source == "eef_tcp" and x.arm == c.arm
                              and x.target not in ("eef_tcp", MIDPOINT)), None) or moved.get(c.arm)   # close-only subtask
                    if t:
                        closed.append((c.arm, t))
                elif c.action == "open" and len(closed) == 2 and closed[0][0] == c.arm != closed[1][0] and closed[0][1] != closed[1][1]:
                    return closed[0][1], closed[1][1]
        return None

    def _ground_plan(self, recipes, tag: str, names=None) -> None:
        pair = self._handover_pair(recipes) if isinstance(self.grounder, VisionGrounder) and self.geo else None
        todo = pair is not None and any(n not in self.store.kps and (names is None or n in names) for n in pair)
        self.grounder.pair_names = set(pair) if todo else set()
        super()._ground_plan(recipes, tag, names)
        if not todo or any(n not in self.store.kps for n in pair):
            return
        # the model says which object; depth says where its handle and its free end are (a model mixes up the two ends of a
        # tool). The receiving hand gets the free end; the giving hand grips as far from it as the head's room allows.
        obs = self.env.render("scene")
        uv = next((self.grounder.last_pixels[n] for n in pair if n in self.grounder.last_pixels), None)
        got = None if uv is None or obs.depth is None else handle_section(obs, uv)
        if got is None:
            raise GroundingError(f"{pair[0]}, {pair[1]}: the object pointed at has no handle that can be measured")
        inner, free = got
        length = float(np.linalg.norm((inner - free)[:2]))
        axis = np.array([*((inner - free)[:2] / length), 0.0])
        slope = float((inner[2] - free[2]) / length)
        up = np.array([0.0, 0.0, 1.0])
        for n, d in ((pair[0], max(HAND_GAP + TAKE_AT, length - HEAD_ROOM)), (pair[1], TAKE_AT)):
            self.store.kps[n] = Keypoint(n, free + axis * d + up * slope * d, up, axis, 180.0)
            self.grounder.measured.add(n)

    # ------------------------------------------------ geometry
    def _apply_geometry(self, recipe, recipes, values: dict) -> tuple:
        """What was measured decides how a bar is gripped: fingers across it, at a safe depth; and a hand that reaches for
        something the OTHER hand holds in the air comes in slanted (two vertical hands side by side would collide)."""
        self._relook(recipe)
        if getattr(self.grounder, "mask", False):
            recipe, values = self._mask_axis(recipe, recipes, values)
        recipe, values = recipe.model_copy(deep=True), dict(values)
        measured = getattr(self.grounder, "measured", set())
        grasps = self._grasp_names(recipes)

        def set_rot(kind, source, target, arm, stage, deg, drop):
            recipe.controllers = [c for c in recipe.controllers if not (c.arm == arm and c.stage == stage and drop(c))]
            name = f"geo_{kind}_{arm}_{stage}"
            recipe.controllers.append(ControllerSpec(type=kind, source=source, target=target, param=name, priority=2,
                                                     stage=stage, arm=arm))
            values[name] = deg

        for c in list(recipe.controllers):
            if not (c.type == "PosAlign" and c.source == "eef_tcp" and c.axis == "z" and c.target in grasps):
                continue
            kp = self.store.kps.get(c.target)
            if kp is None:
                continue
            closes = any(x.type == "Gripper" and x.action == "close" and x.arm == c.arm and x.stage > c.stage for x in recipe.controllers) \
                or (self._current, c.arm) in self._closing_moves(recipes)
            rot = lambda x: x.type in ("AxisAlign", "YawAlign")
            if self._in_air(c.target) and c.arm not in self.store.holders(c.target):
                set_rot("AxisAlign", "eef_z", f"reach_in_{c.arm}", c.arm, c.stage, 0.0, rot)
                recipe.controllers.append(ControllerSpec(type="AxisAlign", source="eef_y", target="world_z", param="geo_level",
                                                         priority=2, stage=c.stage, arm=c.arm))
                values["geo_level"] = 90.0
                if closes:
                    values[c.param] = float(np.clip(values[c.param], *BAR_DEPTH))
                else:                                             # wait back along the slanted approach, not straight above
                    for x in recipe.controllers:
                        if x.type == "PosAlign" and x.source == "eef_tcp" and x.target == c.target and x.axis == "x" \
                                and x.arm == c.arm and x.stage == c.stage:
                            back = max(values[c.param], 0.08)
                            values[c.param], values[f"geo_back_{c.arm}"] = back, back * (1 if c.arm == 1 else -1)
                            x.param = f"geo_back_{c.arm}"
            elif getattr(self.grounder, "mask", False):
                continue                                  # mask baseline: its axis is used by _mask_axis only
            elif c.target in measured and kp.axis is not None:
                set_rot("YawAlign", "eef_y", f"{c.target}_axis", c.arm, c.stage, 90.0, lambda x: x.type == "YawAlign")
                if not any(x.type == "AxisAlign" and x.arm == c.arm and x.stage == c.stage for x in recipe.controllers):
                    set_rot("AxisAlign", "eef_z", "world_z", c.arm, c.stage, 180.0, lambda x: False)
                if closes:
                    top = float(kp.pos[2])
                    values[c.param] = (max(LOW_TCP - top, -REACH_DOWN) if top < LOW_TOP
                                       else float(np.clip(values[c.param], *BAR_DEPTH)))
        self._face_receiver(recipe, recipes, values)
        for c in recipe.controllers:
            if c.type == "AxisAlign" and str(c.target).startswith("reach_in_"):
                c.target, c.param = f"reach_in_{c.arm}", "geo_reach"      # it names a direction to point in: the angle is 0
                values["geo_reach"] = 0.0
        # an arm moving what it holds keeps its hand pointing down, unless the plan says otherwise
        for arm, st in {(c.arm, c.stage) for c in recipe.controllers if c.type == "PosAlign"}:
            if any(c.type == "AxisAlign" and c.arm == arm and c.stage == st and c.source == "eef_z" for c in recipe.controllers):
                continue
            if any(h == arm for n in self.store.kps for h in self.store.holders(n)) and \
                    self.env.arms[arm].state().tcp_rot[2, 2] < -0.9:
                recipe.controllers.append(ControllerSpec(type="AxisAlign", source="eef_z", target="world_z", param="geo_down",
                                                         priority=2, stage=st, arm=arm))
                values["geo_down"] = 180.0
        return recipe, values

    def _face_receiver(self, recipe, recipes, values: dict) -> None:
        """Bringing a held object to the point between the arms, of which the other hand will take another part: the giving
        hand stays on its own side, and that part faces the receiving arm (a plan often names the right points but gets a
        sign or the turned vector wrong)."""
        arm_of = {c.source: c.arm for c in recipe.controllers if c.type == "PosAlign" and c.target == MIDPOINT
                  and c.arm in self.store.holders(c.source)}
        for grip, arm in arm_of.items():
            stages = self._stages(recipes)
            later = [c for i, r in enumerate(recipes.recipes) if i > self._current and stages[i] == stages[self._current] for c in r.controllers]
            take = next((c.target for c in later if c.type == "PosAlign" and c.arm != arm and c.source == "eef_tcp"
                         and c.target != grip and arm in self.store.holders(c.target)), None)
            if take is None:
                continue
            st = min(c.stage for c in recipe.controllers if c.type == "PosAlign" and c.source == grip and c.target == MIDPOINT)
            sign = -1.0 if arm == 0 else 1.0
            for c in recipe.controllers:
                if c.type == "PosAlign" and c.source == grip and c.target == MIDPOINT:
                    name = f"geo_{c.axis}_{arm}"
                    v = values[c.param]
                    values[name] = (sign * float(np.clip(abs(v), *GIVE_BACK)) if c.axis == "x" else
                                    float(np.clip(v, *GIVE_HEIGHT)) if c.axis == "z" else float(np.clip(v, -0.05, 0.05)))
                    c.param = name
            recipe.controllers = [c for c in recipe.controllers if not (c.arm == arm and c.type == "YawAlign" and c.stage >= st)
                                  and not (c.arm == arm and c.type == "AxisAlign" and c.source != "eef_z")]
            stages_here = {c.stage for c in recipe.controllers if c.arm == arm and c.type == "PosAlign" and c.source == grip}
            for s in stages_here:
                recipe.controllers.append(ControllerSpec(type="YawAlign", source=f"{grip}__to__{take}", target="world_x",
                                                         param="geo_face", priority=2, stage=s, arm=arm))
            values["geo_face"] = 0.0 if arm == 0 else 180.0

    # single-arm checks that do not carry over
    def _verify_release(self, recipes, i):
        return None

    def _reobserve_held(self, recipes) -> None:
        return None

    @staticmethod
    def _busy_hand(recipes):
        return None

    def _put_back(self, recipes):
        return None

    def _check_obstacles(self, recipes, params):
        return None
