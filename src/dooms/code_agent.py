"""A second, different agent: code-as-policy in the style of CaP-X.

One model writes a whole Python program against a small robot API; the program runs, and the model gets the error (if
any), what it printed and a new picture, and may write a follow-up program (multi-turn). There is no task decomposition,
no recipes, no parameter agent, no monitor and no automatic recovery: everything is in the model's code.

The only part shared with Dooms is perception: `locate()` asks the vision grounder to point, and the depth image lifts
the point to 3D. With geometric measurement ON the grounder also measures the feature it was asked for (face centre,
grasp spot, handle, spill extent); OFF uses the pointed pixel as it is. That switch is the ablation.
"""
from __future__ import annotations

import ast
import io
import json
import math
import signal
import threading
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
REACH = (0.25, 0.92)       # m: horizontal distance from an arm's base its gripper can reach pointing down (Franka)
HOVER_ABOVE_POST = 0.06    # m: insert_onto carries the held point this far above the post before lowering it
SAFE_BUILTINS = {k: __builtins__[k] if isinstance(__builtins__, dict) else getattr(__builtins__, k) for k in (
    "abs", "all", "any", "bool", "dict", "enumerate", "float", "int", "isinstance", "len", "list", "max", "min", "print",
    "range", "reversed", "round", "set", "sorted", "str", "sum", "tuple", "zip", "Exception", "RuntimeError",
    "ValueError", "KeyError", "IndexError", "ZeroDivisionError")}
ALLOWED_IMPORTS = {"numpy", "math"}
PROGRAM_TIMEOUT_S = 900.0  # wall clock for one program (locate() calls a model, so this is generous): stops endless loops


class ProgramRejected(ValueError):
    """The program uses something outside the sandbox (private attributes, other modules)."""


class ProgramTimeout(BaseException):
    """One program ran too long. A BaseException so `except Exception` in the program does not swallow it."""


def check_program(code: str) -> None:
    """Static check of the model's program. Names and attributes starting with '_' are refused (they are the way out
    of a restricted namespace: obj.__class__, f.__globals__, np.__builtins__ ...); imports only of numpy and math; no bare
    `except:`. This makes leaving the sandbox hard, not impossible: the programs come from our own model, not from users."""
    tree = ast.parse(code, "<program>")
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and node.attr.startswith("_"):
            raise ProgramRejected(f"line {node.lineno}: attribute '{node.attr}' is not allowed")
        if isinstance(node, ast.Name) and node.id.startswith("__"):
            raise ProgramRejected(f"line {node.lineno}: name '{node.id}' is not allowed")
        if isinstance(node, ast.ExceptHandler) and node.type is None:     # would also catch the stop of a program
            raise ProgramRejected(f"line {node.lineno}: a bare 'except:' is not allowed; use 'except Exception:'")
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            mods = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or ""]
            bad = [m for m in mods if m.split(".")[0] not in ALLOWED_IMPORTS]
            if bad or (isinstance(node, ast.ImportFrom) and node.level):
                raise ProgramRejected(f"line {node.lineno}: only numpy and math can be imported")


def _safe_import(name, globals=None, locals=None, fromlist=(), level=0):
    if level or name.split(".")[0] not in ALLOWED_IMPORTS:
        raise ImportError(f"only numpy and math can be imported, not {name}")
    return __import__(name, globals, locals, fromlist, level)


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
        self._grasp: dict[int, tuple[np.ndarray, np.ndarray]] = {}      # arm -> tcp pose when it closed on something
        self._fatal: BaseException | None = None    # an episode-ending exception; the program may not swallow it
        self._out = io.StringIO()
        self._ns: dict | None = None                # the programs' namespace: variables persist between turns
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

    def _base(self, arm: int) -> np.ndarray:
        return np.asarray(self.env.base1, float)[:2] if (self.two and arm == 1) else np.zeros(2)

    def _check_reach(self, p: np.ndarray, arm: int) -> None:
        r = float(np.linalg.norm(p[:2] - self._base(arm)))
        if not REACH[0] <= r <= REACH[1]:
            who = f"arm {arm}" if self.two else "the arm"
            raise RobotApiError(f"{np.round(p, 3).tolist()} is {r:.2f} m (horizontally) from {who}'s base; {who} reaches "
                                f"{REACH[0]:.2f}-{REACH[1]:.2f} m. Nothing moved." + (" Use the other arm, or bring the object "
                                "closer with the arm that can reach it." if self.two else ""))

    def _held_now(self, point: Point, arm: int) -> np.ndarray:
        """Where a point of the grasped object (located before the grasp) is now: it moves rigidly with the hand."""
        if arm not in self._grasp:
            raise RobotApiError(f"{point.name}: the gripper is not holding anything (close_gripper first)")
        t0, R0 = self._grasp[arm]
        s = self._state(arm)
        return s.tcp_pos + s.tcp_rot @ (R0.T @ (np.asarray(point.pos, float) - t0))

    def look(self) -> None:
        self._obs = self.env.render("scene")
        self._n_look += 1

    def _ground(self, name: str, description: str, grasp: bool = False, area: bool = False) -> Keypoint:
        if self._obs is None:
            self.look()
        self.grounder.grasp_names = {name} if grasp else set()
        self.grounder.wipe_names = {name} if area else set()
        from .agents.vision_grounder import GroundingError
        req = KeypointRequest(name=name, description=description)
        try:
            kp = self.grounder.ground([req], self._obs)[name]
        except GroundingError:            # one more look, as Dooms does (a point on a thin part can miss the depth)
            self.grounder.temp_boost = 0.4
            try:
                kp = self.grounder.ground([req], self._obs)[name]
            finally:
                self.grounder.temp_boost = 0.0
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
        self._check_reach(p, arm)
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
            self._check_reach(p, arm)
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
        self._grasp.pop(arm, None)
        self._run("open_gripper", [Gripper("open")], {}, arm)

    def close_gripper(self, arm=0) -> float:
        arm = self._arm(arm)
        res = self._run("close_gripper", [Gripper("close")], {}, arm)
        w = float(res.widths[arm] if self.two and res.widths else res.gripper_width)
        if w > 0.002:
            s = self._state(arm)
            self._grasp[arm] = (s.tcp_pos.copy(), s.tcp_rot.copy())
        return w

    def insert_onto(self, held_point, post, arm=0) -> None:
        """Put a held object's opening onto a post: carry `held_point` (located BEFORE the grasp, e.g. the centre of a
        nut's hole) above `post` (e.g. the centre of the top of a peg), square it to the post, and lower it with a
        guarded spiral search until it rests. The gripper stays closed."""
        from .controllers.insert import Insert
        arm = self._arm(arm)
        if not isinstance(held_point, Point) or not isinstance(post, Point):
            raise RobotApiError("insert_onto(held_point, post) needs two Points from locate()")
        hole = self._held_now(held_point, arm)
        tcp = self._state(arm).tcp_pos
        d = tcp[:2] - hole[:2]                                   # hole -> hand, horizontal
        kps = lambda: {"held_hole": Keypoint("held_hole", self._held_now(held_point, arm), UP),
                       "held_hand": Keypoint("held_hand", self._state(arm).tcp_pos.copy(), UP),
                       "post": post.kp}
        ctls = [PosAlign("held_hole", "post", "x", 0.0, 1, 0), PosAlign("held_hole", "post", "y", 0.0, 1, 0),
                PosAlign("held_hole", "post", "z", HOVER_ABOVE_POST, 1, 0), AxisAlign("eef_z", "world_z", np.pi, 2, 0)]
        ax = post.kp.axis
        st = self._state(arm)
        if ax is not None and np.linalg.norm(ax[:2]) > 1e-6 and np.linalg.norm(d) > 0.01:
            # square: turn the hand so hole->hand lies along the post's edge direction. The goal direction for the
            # fingers is given with 90 degree symmetry, so the runtime picks, of the 4 square orientations, the one that
            # leaves the hand nearest the arm's base (reach)
            turn = math.atan2(ax[1], ax[0]) - math.atan2(d[1], d[0])
            ey = st.tcp_rot[:, 1]
            psi = math.atan2(ey[1], ey[0]) + turn
            kp0 = kps
            goal = Keypoint("finger_goal", post.pos.copy(), UP, np.array([math.cos(psi), math.sin(psi), 0.0]), 90.0)
            kps = lambda: {**kp0(), "finger_goal": goal}
            ctls.append(YawAlign("eef_y", "finger_goal_axis", 0.0, 2, 0))
        for c in ctls:
            c.arm = arm
        res = self.runtime.run_subtask(SubtaskScript(len(self.log) + 1, "insert_onto: carry over the post",
                                                     [ctls, [Insert("held_hole", "post", -0.2, 1, 0),
                                                             AxisAlign("eef_z", "world_z", np.pi, 2, 0)]], {}), kps)
        self.log.append({"call": f"insert_onto({held_point.name}, {post.name})", "arm": arm, "ok": res.success, "reason": res.reason,
                         "tcp": np.round(self._state(arm).tcp_pos, 4).tolist()})
        if not res.success:
            raise RobotApiError(f"insert_onto did not finish: {res.reason}")

    def lower_until_contact(self, arm=0, force=3.0) -> None:
        arm = self._arm(arm)
        self._run("lower_until_contact", [Force("-z", float(force), 1, 0), AxisAlign("eef_z", "world_z", np.pi, 2, 0)], {}, arm)

    def wipe(self, area, force=40.0) -> None:
        if not isinstance(area, Area):
            raise RobotApiError("wipe() needs an Area from locate_area()")
        self._run(f"wipe({area.name})", [Wipe(area.name, float(force), 1, 0), AxisAlign("eef_z", "world_z", np.pi, 2, 0)],
                  {area.name: area.kp}, 0)

    def home(self, arm=0) -> None:
        self.runtime.go_home()                      # every arm, gripper open: nothing is held any more
        self._grasp.clear()
        self.log.append({"call": "home"})

    def tcp(self, arm=0) -> np.ndarray:
        return self._state(self._arm(arm)).tcp_pos.copy()

    def _api(self, fn):
        """Wrap an API function for the program. An exception that ends the episode (step budget, episode over,
        infrastructure down) is remembered: if the program catches it, it is raised again after the program."""
        from .llm.bedrock_client import InfrastructureDown
        from .sim.capx_robosuite import EpisodeOver, StepBudgetExhausted

        def call(*a, **k):
            if self._fatal is not None:
                raise self._fatal
            try:
                return fn(*a, **k)
            except (StepBudgetExhausted, EpisodeOver, InfrastructureDown) as e:
                self._fatal = e
                raise
        call.__name__ = call.__qualname__ = fn.__name__
        call.__doc__ = fn.__doc__
        return call

    def _namespace(self) -> dict:
        def _print(*a, **k):
            k.pop("file", None)
            print(*a, **k, file=self._out)
        b = dict(SAFE_BUILTINS, print=_print, __import__=_safe_import, __build_class__=__build_class__)
        api = {n: self._api(getattr(self, n)) for n in ("locate", "locate_area", "look", "move_to", "move_both",
                                                       "open_gripper", "close_gripper", "insert_onto",
                                                       "lower_until_contact", "wipe", "home", "tcp")}
        return {"__builtins__": b, "__name__": "program", "np": np, "math": math, **api}

    # ------------------------------------------------------------------ the episode
    def _picture(self) -> Image:
        obs = self.env.render("scene")
        return Image(encode_png(draw_world_axes(obs.rgb, obs.camera)))

    def _execute(self, code: str, timeout_s: float = PROGRAM_TIMEOUT_S) -> tuple[str, str | None]:
        """Run one program in the episode's namespace. Returns (what it printed, its error or None). Exceptions that
        end the episode are raised, even if the program caught them."""
        self._out = io.StringIO()
        self._obs = None                                   # every program starts from a fresh picture
        if self._ns is None:
            self._ns = self._namespace()
        timer = bool(timeout_s) and threading.current_thread() is threading.main_thread()   # signals: main thread only
        live = [True]
        if timer:
            def _alarm(*_):
                if live[0]:
                    raise ProgramTimeout(f"the program ran longer than {timeout_s:.0f} s and was stopped")
            old = signal.signal(signal.SIGALRM, _alarm)
            signal.setitimer(signal.ITIMER_REAL, timeout_s, 1.0)   # keeps firing every second until the program ends
        err = None
        try:
            try:
                check_program(code)
                exec(compile(code, "<program>", "exec"), self._ns)   # noqa: S102  (the agent's program, sandboxed)
            finally:
                live[0] = False
        except ProgramTimeout as e:
            err = f"ProgramTimeout: {e}"
        except Exception as e:  # noqa: BLE001  the program's own failure goes back to the model
            tb = traceback.extract_tb(e.__traceback__)
            line = next((f.lineno for f in reversed(tb) if f.filename == "<program>"), None)
            err = f"{type(e).__name__}: {e}" + (f" (program line {line})" if line else "")
        finally:
            if timer:
                signal.setitimer(signal.ITIMER_REAL, 0)
                signal.signal(signal.SIGALRM, old)
        if self._fatal is not None:
            raise self._fatal
        return self._out.getvalue()[-3000:], err

    def run(self, seed: int, reset: bool = True) -> EpisodeResult:
        t0 = time.time()
        res = EpisodeResult(task=self.task.name, seed=seed)
        self.llm.usage = Usage()
        pc = self.cfg["pipeline"]
        turns = []
        self._fatal, self._ns, self._grasp = None, None, {}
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
            reach = (f"Each arm's gripper reaches points {REACH[0]:.2f}-{REACH[1]:.2f} m (horizontally) from its own base"
                     + (f"; the two hands' areas meet around x = {self.env.base1[0] / 2:.2f}, so each hand works on its own "
                        "side of that and the hands must not run into each other." if self.two else "."))
            content = [f"Task: {self.task.instruction}\n\nScene facts: {scene} {reach}\n\nWrite the program.", first]
            for turn in range(MAX_TURNS):
                def check(t: CodeTurn):
                    if t.finished and turn > 0:
                        return
                    if not t.code.strip():
                        raise ValueError("no program given")
                    check_program(t.code)
                t = self.agent.call(content, validate=check, attempts=3, label=f"turn{turn}")
                if t.finished and turn > 0:
                    turns.append({"turn": turn, "finished": True, "reasoning": t.reasoning})
                    res.error = ""                         # the model judged the task done after the last program
                    break
                res.replans += turn > 0                     # every program after the first is a replan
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
            res.sim_s = self.env.state().t - t_start
        except Exception as e:  # noqa: BLE001  (step budget, episode over: the episode ends and is judged as it stands;
            # InfrastructureDown is a BaseException and goes to the runner)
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
