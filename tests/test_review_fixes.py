"""Fixes from the code review: code-agent sandbox, grasp bookkeeping, runner hygiene."""
from __future__ import annotations

import io
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from dooms.code_agent import CodeAgentPipeline, Point, ProgramRejected, check_program
from dooms.controllers.base import Keypoint
from dooms.controllers.insert import MAX_DEPTH, Insert
from dooms.execution.compiler import SubtaskScript
from dooms.execution.runtime import SubtaskResult
from dooms.execution.two_arm import TwoArmStore
from dooms.llm.bedrock_client import InfrastructureDown
from dooms.llm.schemas import ControllerSpec, SkillRecipe
from dooms.monitor import Monitor
from dooms.pipeline import _descends_to_close
from dooms.sim.capx_robosuite import StepBudgetExhausted

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "capgym"))
import run_robosuite as runner  # noqa: E402


# ---------------------------------------------------------------- code agent
def _rot_z(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])


class _Arm:
    def __init__(self, pos=(0.5, 0.0, 0.2), rot=None):
        self.s = SimpleNamespace(tcp_pos=np.array(pos, float), tcp_rot=np.eye(3) if rot is None else rot, gripper_width=0.0)

    def state(self):
        return self.s


def _agent(two=False):
    p = object.__new__(CodeAgentPipeline)
    arm = _Arm()
    p.two, p._obs, p._n_look, p.log = two, None, 0, []
    p._grasp, p._fatal, p._ns, p._out = {}, None, None, io.StringIO()
    p.env = SimpleNamespace(state=arm.state, arms=[arm, _Arm()], base1=(1.62, 0.0, 0.0))
    p.runtime = SimpleNamespace(go_home=lambda: None)
    return p, arm


@pytest.mark.parametrize("code", ["np.__builtins__", "tcp.__self__", "x = __import__('os')", "import os",
                                  "from subprocess import run", "import numpy.ctypeslib as c; import os",
                                  "try:\n    pass\nexcept:\n    pass"])
def test_program_check_refuses_ways_out(code):
    with pytest.raises(ProgramRejected):
        check_program(code)


def test_program_check_allows_normal_code():
    check_program("import numpy as np\nimport math\nfrom math import pi\n_x = 1\nclass A:\n    v = 2\n"
                  "try:\n    pass\nexcept Exception as e:\n    print(e)")


def test_variables_imports_and_classes_persist_between_programs():
    p, _ = _agent()
    printed, err = p._execute("import numpy\nfrom math import pi\nclass Box:\n    side = 0.05\nb = Box()\nx = 5")
    assert err is None, err
    printed, err = p._execute("print(x, b.side, round(pi, 2), numpy.zeros(2).shape)")
    assert err is None and printed.strip() == "5 0.05 3.14 (2,)"


def test_import_of_other_modules_fails_at_run_time_too():
    p, _ = _agent()
    _, err = p._execute("y = 1")
    p._ns["__builtins__"]["__import__"]("math")             # allowed
    with pytest.raises(ImportError):
        p._ns["__builtins__"]["__import__"]("os")


@pytest.mark.parametrize("exc", [StepBudgetExhausted("out of steps"), InfrastructureDown("network down")])
def test_program_cannot_swallow_an_episode_ending_exception(exc):
    p, _ = _agent()

    def boom(arm=0):
        raise exc
    p.tcp = boom
    with pytest.raises(type(exc)):
        p._execute("try:\n    tcp()\nexcept Exception:\n    pass\nprint('went on')")
    with pytest.raises(type(exc)):                          # and every later call in the episode ends it too
        p._execute("print('next program')")


def test_endless_program_is_stopped():
    p, _ = _agent()
    printed, err = p._execute("print('start')\nwhile True:\n    pass", timeout_s=0.3)
    assert err.startswith("ProgramTimeout") and printed.strip() == "start"
    printed, err = p._execute("while True:\n    try:\n        x = 1\n    except Exception:\n        pass", timeout_s=0.3)
    assert err.startswith("ProgramTimeout")


def test_program_error_reports_line():
    p, _ = _agent()
    _, err = p._execute("x = 1\ny = x / 0")
    assert err.startswith("ZeroDivisionError") and "line 2" in err


def test_home_forgets_the_grasp():
    p, arm = _agent()
    p._grasp[0] = (arm.s.tcp_pos.copy(), arm.s.tcp_rot.copy())
    p.home()
    assert p._grasp == {}


def test_held_point_moves_rigidly_with_the_hand():
    p, arm = _agent()
    hole = Point("hole", np.array([0.55, 0.0, 0.2]), None, Keypoint("hole", np.zeros(3)))
    p._grasp[0] = (arm.s.tcp_pos.copy(), arm.s.tcp_rot.copy())          # grasp at (0.5, 0, 0.2), hole 5 cm along +x
    arm.s.tcp_pos, arm.s.tcp_rot = np.array([0.4, 0.1, 0.3]), _rot_z(90)
    assert np.allclose(p._held_now(hole, 0), [0.4, 0.15, 0.3])           # the offset turned with the hand


# ---------------------------------------------------------------- dooms grasp bookkeeping
def _cs(type, stage, **k):
    return ControllerSpec(type=type, stage=stage, **k)


def test_only_the_last_descent_before_a_close_is_a_grasp_depth():
    z = dict(source="eef_tcp", target="cube_top", axis="z")
    hover, descend = _cs("PosAlign", 0, **z), _cs("PosAlign", 1, **z)
    lift, other_arm = _cs("PosAlign", 3, **z), _cs("PosAlign", 1, arm=1, **z)
    recipe = SkillRecipe(subtask_id=1, keypoints=[], params=[], controllers=[
        hover, descend, _cs("Gripper", 2, action="close"), lift, other_arm])
    assert [_descends_to_close(recipe, c) for c in (hover, descend, lift, other_arm)] == [False, True, False, False]
    same = _cs("PosAlign", 2, **z)                                       # descent in the same stage as the close
    recipe.controllers.append(same)
    assert _descends_to_close(recipe, same) and not _descends_to_close(recipe, same, same_stage=False)


def test_two_arm_store_release_keeps_the_other_hands_offset_and_axis():
    arms = [_Arm((0.5, -0.1, 0.2)), _Arm((0.5, 0.1, 0.2))]
    st = TwoArmStore(arms)
    st.kps["bar"] = Keypoint("bar", np.array([0.5, 0.0, 0.2]), np.array([0, 0, 1.0]), np.array([0, 1.0, 0]))
    st.grasp(0, ["bar"], 0.2)
    st.grasp(1, ["bar"], 0.2)
    st.release(0)
    assert st.holders("bar") == [1] and ("bar", 0) not in st._axes and ("bar", 1) in st._axes
    assert np.allclose(st.held["bar"][0], [0, -0.1, 0])                   # arm 1's offset, not arm 0's
    st.release(1)
    assert "bar" not in st.held and not st._axes
    st.grasp(0, ["bar"], 0.2)
    st.clear()
    assert not st._axes and not st.held


def test_insert_never_goes_past_the_safety_depth():
    assert Insert("hole", "peg", -0.4).offset == -MAX_DEPTH
    assert Insert("hole", "peg", -0.02).offset == -MAX_DEPTH


def _result(width):
    return SubtaskResult(1, "insert", True, "", 1.0, 2, gripper_width=width)


def test_monitor_insert_release_needs_a_full_hand_at_the_start():
    for start, ok in ((0.03, True), (0.0, False), (None, False)):
        m = Monitor()
        m.holding = True
        ins = Insert("hole", "peg", -0.02)
        ins.start_width = start
        assert m.check(SubtaskScript(1, "insert", [[ins]], {}), _result(0.0)).ok is ok


# ---------------------------------------------------------------- runner
META = {"dev": False, "dooms_commit": "abc", "capx_commit": "def", "model": "m", "perturb": "none",
        "self_calibrate": False, "geometry": True, "agent": "dooms"}


def test_resume_refuses_other_settings():
    assert runner.meta_mismatch([dict(META)], META) == []
    assert runner.meta_mismatch([{k: v for k, v in META.items() if k not in ("agent", "geometry")}], META) == []  # old rows
    bad = runner.meta_mismatch([dict(META, geometry=False)], META)
    assert len(bad) == 1 and bad[0].startswith("geometry")


def test_budget_counts_outage_spend(tmp_path):
    (tmp_path / "cube_lifting.jsonl").write_text(json.dumps({"cost_usd": 0.5}) + "\n" + json.dumps({"cost_usd": 0.25}) + "\n")
    (tmp_path / "infrastructure.log").write_text(json.dumps({"cost_usd": 0.1}) + "\n" + json.dumps({"error": "old"}) + "\n")
    assert runner.spent_usd(tmp_path) == pytest.approx(0.85)
