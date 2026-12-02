"""A second, different agent: code-as-policy in the style of CaP-X.

One model writes a whole Python program against a small robot API; the program runs, and the model gets the error (if
any), what it printed and a new picture, and may write a follow-up program (multi-turn). There is no task decomposition,
no recipes, no parameter agent, no monitor and no automatic recovery: everything is in the model's code.

The only part shared with Dooms is perception: `locate()` asks the vision grounder to point, and the depth image lifts
the point to 3D. With geometric measurement ON the grounder also measures the feature it was asked for (face centre,
grasp spot, handle, spill extent); OFF uses the pointed pixel as it is. That switch is the ablation.
"""
from __future__ import annotations

import io
import json
import math
import time
import traceback
from contextlib import redirect_stdout
from dataclasses import asdict, dataclass
from pathlib import Path

import imageio
import numpy as np
from pydantic import BaseModel, Field

from .agents.base import Agent
from .agents.vision_grounder import VisionGrounder
from .controllers.axis_align import AxisAlign
from .controllers.base import Keypoint
from .controllers.force import Force
from .controllers.gripper import Gripper
from .controllers.pos_align import PosAlign
from .controllers.wipe import Wipe
from .controllers.yaw_align import YawAlign
from .execution.compiler import SubtaskScript
from .execution.runtime import Runtime
from .llm.base import Image, Usage
from .llm.schemas import KeypointRequest
from .perception.viz import draw_points, draw_world_axes, encode_png
from .pipeline import EpisodeResult

MAX_TURNS = 3
UP = np.array([0.0, 0.0, 1.0])
SAFE_BUILTINS = {k: __builtins__[k] if isinstance(__builtins__, dict) else getattr(__builtins__, k) for k in (
    "abs", "all", "any", "bool", "dict", "enumerate", "float", "int", "isinstance", "len", "list", "max", "min", "print",
    "range", "reversed", "round", "set", "sorted", "str", "sum", "tuple", "zip", "Exception", "RuntimeError",
    "ValueError")}


class CodeTurn(BaseModel):
    reasoning: str = Field("", description="what you see and how the program will do the task")
    code: str = Field("", description="the Python program (empty when finished)")
    finished: bool = Field(False, description="true only when the latest picture shows the task is done")


class CodeAgent(Agent):
    name = "code_agent"
    schema = CodeTurn

    def __init__(self, llm, bedrock_cfg):
        super().__init__(llm, bedrock_cfg)
        self.acfg = {"max_tokens": 4000, **self.acfg}          # a whole program is longer than an agent's JSON answer


class RobotApiError(RuntimeError):
    pass


@dataclass
class Point:
    name: str
    pos: np.ndarray
    grasp_yaw: float | None
    kp: Keypoint

    def __repr__(self):
        y = "None" if self.grasp_yaw is None else f"{self.grasp_yaw:.0f}"
        return f"Point({self.name}, pos={np.round(self.pos, 3).tolist()}, grasp_yaw={y})"


@dataclass
class Area:
    name: str
    pos: np.ndarray
    kp: Keypoint

    def __repr__(self):
        return f"Area({self.name}, centre={np.round(self.pos, 3).tolist()})"


class CodeAgentPipeline:
    def __init__(self, env, llm, cfg: dict, task, run_dir: Path | None = None, **_):
        from .robots import apply_profile
        self.cfg = cfg = apply_profile(cfg, env.profile)
        self.env, self.llm, self.task = env, llm, task
        self.run_dir = Path(run_dir) if run_dir else None
        pc = cfg["pipeline"]
        bc = {**cfg["bedrock"], "robot": env.profile.id}
        self.agent = CodeAgent(llm, bc)
        self.grounder = VisionGrounder(llm, bc, refine_iters=pc["refine_iters"])
        self.geo = bool(pc.get("geometric_grounding", True))
        self.grounder.geometric = self.geo
        self.grounder.max_open, self.grounder.finger = env.max_width, env.profile.finger
        self.two = getattr(env.profile, "arms", 1) == 2
        if self.two:
            from .execution.two_arm import TwoArmRuntime
            self.runtime = TwoArmRuntime(env, cfg)
            self.grounder.bars = self.geo
            if self.geo:                     # as in the two-arm pipeline: only the part of the image the hands can reach
                self.grounder.workspace = ((0.20, env.base1[0] - 0.20), (-0.50, 0.50), (-0.02, 0.30))
        else:
            self.runtime = Runtime(env, cfg, env.q_home)
        self._obs = None
        self._n_look = 0
        self.log: list[dict] = []

    # ------------------------------------------------------------------ the robot API given to the program
    def _arm(self, arm) -> int:
        arm = int(arm)
        if arm not in ((0, 1) if self.two else (0,)):
            raise RobotApiError(f"there is no arm {arm}")
        return arm

    def _state(self, arm: int):
        return self.env.arms[arm].state() if self.two else self.env.state()

    def _run(self, name: str, ctls: list, kps: dict, arm: int):
        for c in ctls:
            c.arm = arm
        res = self.runtime.run_subtask(SubtaskScript(len(self.log) + 1, name, [ctls], {}), kps)
        self.log.append({"call": name, "arm": arm, "ok": res.success, "reason": res.reason,
                         "tcp": np.round(self._state(arm).tcp_pos, 4).tolist()})
        if not res.success:
            raise RobotApiError(f"{name} did not finish: {res.reason}")
        return res

    def look(self) -> None:
        self._obs = self.env.render("scene")
        self._n_look += 1

    def _ground(self, name: str, description: str, grasp: bool = False, area: bool = False) -> Keypoint:
        if self._obs is None:
            self.look()
        self.grounder.grasp_names = {name} if grasp else set()
        self.grounder.wipe_names = {name} if area else set()
        kp = self.grounder.ground([KeypointRequest(name=name, description=description)], self._obs)[name]
        if self.run_dir is not None and self.grounder.last_pixels:
            imageio.imwrite(self.run_dir / f"locate_{len(self.log):02d}_{name[:40]}.png",
                            draw_points(self._obs.rgb, self.grounder.last_pixels))
        return kp

    def locate(self, name: str, description: str, grasp: bool = False) -> Point:
        name = str(name)
        kp = self._ground(name, str(description), grasp=bool(grasp))
        yaw = None
        if kp.axis is not None and np.linalg.norm(kp.axis[:2]) > 1e-6:      # fingers close across the edge direction
            yaw = float((math.degrees(math.atan2(kp.axis[1], kp.axis[0])) + 90.0 + 90.0) % 180.0 - 90.0)
        p = Point(name, kp.pos.copy(), yaw, kp)
        self.log.append({"call": "locate", "name": name, "pos": np.round(kp.pos, 4).tolist(), "grasp_yaw": yaw})
        return p

    def locate_area(self, name: str, description: str) -> Area:
        kp = self._ground(str(name), str(description), area=True)
        self.log.append({"call": "locate_area", "name": name, "pos": np.round(kp.pos, 4).tolist(),
                         "region_px": 0 if kp.region is None else len(kp.region)})
        return Area(str(name), kp.pos.copy(), kp)

    def move_to(self, pos, yaw=None, arm=0) -> None:
        arm = self._arm(arm)
        p = np.asarray(getattr(pos, "pos", pos), float).reshape(3)
        axis = None
        if yaw is not None:
            a = math.radians(float(yaw))
            axis = np.array([math.cos(a), math.sin(a), 0.0])
        kps = {"goal": Keypoint("goal", p, UP, axis, 180.0)}
        ctls = [PosAlign("eef_tcp", "goal", ax, 0.0, 1, 0) for ax in "xyz"] + [AxisAlign("eef_z", "world_z", np.pi, 2, 0)]
        if axis is not None:
            ctls.append(YawAlign("eef_y", "goal_axis", 0.0, 2, 0))
        self._run(f"move_to({np.round(p, 3).tolist()}, yaw={yaw})", ctls, kps, arm)

    def move_both(self, pos0, pos1, yaw0=None, yaw1=None) -> None:
        """Two arms: both fingertip centres move at the same time (e.g. lifting one object with both hands)."""
        if not self.two:
            raise RobotApiError("move_both needs a robot with two arms")
        kps, ctls = {}, []
        for arm, pos, yaw in ((0, pos0, yaw0), (1, pos1, yaw1)):
            p = np.asarray(getattr(pos, "pos", pos), float).reshape(3)
            axis = None if yaw is None else np.array([math.cos(math.radians(float(yaw))), math.sin(math.radians(float(yaw))), 0.0])
            kps[f"goal{arm}"] = Keypoint(f"goal{arm}", p, UP, axis, 180.0)
            mine = [PosAlign("eef_tcp", f"goal{arm}", ax, 0.0, 1, 0) for ax in "xyz"] + [AxisAlign("eef_z", "world_z", np.pi, 2, 0)]
            if axis is not None:
                mine.append(YawAlign("eef_y", f"goal{arm}_axis", 0.0, 2, 0))
            for c in mine:
                c.arm = arm
            ctls += mine
        res = self.runtime.run_subtask(SubtaskScript(len(self.log) + 1, "move_both", [ctls], {}), kps)
        self.log.append({"call": "move_both", "ok": res.success, "reason": res.reason})
        if not res.success:
            raise RobotApiError(f"move_both did not finish: {res.reason}")

    def open_gripper(self, arm=0) -> None:
        arm = self._arm(arm)
        self._run("open_gripper", [Gripper("open")], {}, arm)

    def close_gripper(self, arm=0) -> float:
        arm = self._arm(arm)
        res = self._run("close_gripper", [Gripper("close")], {}, arm)
        return float(res.widths[arm] if self.two and res.widths else res.gripper_width)

    def lower_until_contact(self, arm=0, force=3.0) -> None:
        arm = self._arm(arm)
        self._run("lower_until_contact", [Force("-z", float(force), 1, 0), AxisAlign("eef_z", "world_z", np.pi, 2, 0)], {}, arm)

    def wipe(self, area, force=40.0) -> None:
        if not isinstance(area, Area):
            raise RobotApiError("wipe() needs an Area from locate_area()")
        self._run(f"wipe({area.name})", [Wipe(area.name, float(force), 1, 0), AxisAlign("eef_z", "world_z", np.pi, 2, 0)],
                  {area.name: area.kp}, 0)

    def home(self, arm=0) -> None:
        self.runtime.go_home()
        self.log.append({"call": "home"})

    def tcp(self, arm=0) -> np.ndarray:
        return self._state(self._arm(arm)).tcp_pos.copy()

    def _namespace(self, out) -> dict:
        def _print(*a, **k):
            k.pop("file", None)
            print(*a, **k, file=out)
        b = dict(SAFE_BUILTINS, print=_print)
        return {"__builtins__": b, "np": np, "math": math, "locate": self.locate, "locate_area": self.locate_area,
                "look": self.look, "move_to": self.move_to, "move_both": self.move_both, "open_gripper": self.open_gripper,
                "close_gripper": self.close_gripper, "lower_until_contact": self.lower_until_contact, "wipe": self.wipe,
                "home": self.home, "tcp": self.tcp}

    # ------------------------------------------------------------------ the episode
    def _picture(self) -> Image:
        obs = self.env.render("scene")
        return Image(encode_png(draw_world_axes(obs.rgb, obs.camera)))

    def _execute(self, code: str) -> tuple[str, str | None]:
        from .llm.bedrock_client import InfrastructureDown
        from .sim.capx_robosuite import StepBudgetExhausted
        out = io.StringIO()
        self._obs = None                                   # every program starts from a fresh picture
        try:
            exec(compile(code, "<program>", "exec"), self._namespace(out))   # noqa: S102  (the agent's program, sandboxed builtins)
            err = None
        except (StepBudgetExhausted, InfrastructureDown):
            raise
        except Exception as e:  # noqa: BLE001  the program's own failure goes back to the model
            tb = traceback.extract_tb(e.__traceback__)
            line = next((f.lineno for f in reversed(tb) if f.filename == "<program>"), None)
            err = f"{type(e).__name__}: {e}" + (f" (program line {line})" if line else "")
        return out.getvalue()[-3000:], err

    def run(self, seed: int, reset: bool = True) -> EpisodeResult:
        t0 = time.time()
        res = EpisodeResult(task=self.task.name, seed=seed)
        self.llm.usage = Usage()
        pc = self.cfg["pipeline"]
        turns = []
        try:
            if reset:
                self.env.reset(seed)
            t_start = self.env.state().t
            self.env.record = bool(pc.get("record_video", False)) and self.run_dir is not None
            if self.run_dir is not None:
                self.run_dir.mkdir(parents=True, exist_ok=True)
                imageio.imwrite(self.run_dir / "scene.png", self.env.render("scene").rgb)
            scene = self.env.task.scene_context if getattr(self.env, "task", None) else self.task.scene_context
            first = self._picture()
            content = [f"Task: {self.task.instruction}\n\nScene facts: {scene}\n\nWrite the program.", first]
            for turn in range(MAX_TURNS):
                def check(t: CodeTurn):
                    if t.finished and turn > 0:
                        return
                    if not t.code.strip():
                        raise ValueError("no program given")
                    compile(t.code, "<program>", "exec")
                t = self.agent.call(content, validate=check, attempts=3, label=f"turn{turn}")
                if t.finished and turn > 0:
                    turns.append({"turn": turn, "finished": True, "reasoning": t.reasoning})
                    break
                printed, err = self._execute(t.code)
                turns.append({"turn": turn, "reasoning": t.reasoning, "code": t.code, "printed": printed, "error": err})
                res.subtasks_total += 1
                res.subtasks_ok += err is None
                res.error = err or ""
                if turn == MAX_TURNS - 1:
                    break
                state = self._state(0)
                content = content[:1] + [
                    f"\n\nYour program (turn {turn + 1}):\n```python\n{t.code}\n```\n"
                    f"Result: {'it ran to the end without an error' if err is None else 'it stopped: ' + err}.\n"
                    f"Printed:\n{printed or '(nothing)'}\n"
                    f"Gripper opening now: {1000 * state.gripper_width:.0f} mm; fingertip centre at "
                    f"{np.round(state.tcp_pos, 3).tolist()}.\nThe new picture of the scene follows. If it shows the task "
                    "done, answer finished=true. Otherwise write a new program that continues from the current state.",
                    self._picture()]
                res.replans += turn > 0
            res.sim_s = self.env.state().t - t_start
        except Exception as e:  # noqa: BLE001  (step budget, infrastructure: re-raised by the runner's own handler)
            from .llm.bedrock_client import InfrastructureDown
            if isinstance(e, InfrastructureDown):
                raise
            res.error = f"{type(e).__name__}: {e}"
            if self.run_dir is not None:
                (self.run_dir / "traceback.txt").write_text(traceback.format_exc())
        u = self.llm.usage
        res.llm_calls, res.llm_calls_by_agent = u.n_calls, u.by_agent()
        res.input_tokens, res.output_tokens = u.input_tokens, u.output_tokens
        res.cost_usd = u.cost(self.cfg["bedrock"]["pricing"])
        res.llm_latency_s = u.latency_s
        res.wall_s = time.time() - t0
        res.subtask_log = self.log
        if self.run_dir is not None:
            (self.run_dir / "turns.json").write_text(json.dumps(turns, indent=2, default=float))
            (self.run_dir / "api_log.json").write_text(json.dumps(self.log, indent=2, default=float))
            (self.run_dir / "result.json").write_text(json.dumps(asdict(res), indent=2, default=float))
            (self.run_dir / "transcript.json").write_text(json.dumps(self.agent.trace + self.grounder.trace, indent=2, default=str))
            if getattr(self.env, "frames", None):
                imageio.mimsave(self.run_dir / "video.mp4", self.env.frames, fps=pc.get("video_fps", 20), macro_block_size=1)
        return res
