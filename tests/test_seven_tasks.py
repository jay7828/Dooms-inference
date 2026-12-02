"""Wipe, area measurement, bar measurement, two-arm plan rules (no simulator, no model calls)."""
import numpy as np
import pytest

from dooms.controllers.library import controller_doc
from dooms.controllers.wipe import coverage_path
from dooms.execution.two_arm import TwoArmStore
from dooms.controllers.base import Keypoint
from dooms.llm.bedrock_client import tool_schema
from dooms.llm.schemas import (ControllerSpec, Decomposition, SkillPlan, SkillRecipe, SkillRecipes, Subtask, ToolSkillPlan,
                               TwoArmSkillPlan)
from dooms.agents.skill_generator import SkillGenerator
from dooms.perception import geometry
from dooms.perception.camera import CameraParams, RGBDObservation
from dooms.pipeline_two_arm import TwoArmPipeline
from dooms.robots import ADAPTER_PROFILES, PROFILES, get_profile
from dooms.agents.task_decomposer import TaskDecomposer


def _view(height=1.2, n=240):
    T = np.eye(4)
    T[:3, 3] = [0.5, 0.0, height]                             # straight down
    cam = CameraParams("scene", n, n, 300.0, 300.0, n / 2, n / 2, T)
    return RGBDObservation(np.full((n, n, 3), 245, np.uint8), np.full((n, n), height, np.float32), cam)


def _paint(obs, x0, x1, y0, y1, z=0.0, rgb=None):
    h, w = obs.depth.shape
    d = obs.camera.T_world_cam[2, 3] - z
    vs, us = np.mgrid[0:h, 0:w]
    X, Y = 0.5 + (us - w / 2) / 300 * d, -(vs - h / 2) / 300 * d
    m = (X > x0) & (X < x1) & (Y > y0) & (Y < y1)
    obs.depth[m] = d
    if rgb is not None:
        obs.rgb[m] = rgb


def test_stain_region_is_the_whole_stain_and_gone_when_wiped():
    obs = _view()
    _paint(obs, 0.40, 0.62, -0.05, 0.02, rgb=(90, 70, 45))
    u, v = geometry.to_pixel(obs, np.array([[0.42, 0.0, 0.0]]))[0]
    region, colour = geometry.stain_region(obs, u, v)
    assert np.allclose([region[:, 0].min(), region[:, 0].max()], [0.40, 0.62], atol=0.012)
    assert np.allclose([region[:, 1].min(), region[:, 1].max()], [-0.05, 0.02], atol=0.012)
    assert geometry.stain_region(_view(), 0, 0, like=colour) is None
    assert geometry.stain_region(_view(), 100, 100) is None      # bare table


@pytest.mark.parametrize("ang", [0.0, 0.4, np.pi / 2])
def test_coverage_path_sweeps_the_tool_over_every_cell(ang):
    rng = np.random.default_rng(0)
    region = np.column_stack([rng.uniform(0.35, 0.6, 400), rng.uniform(-0.2, 0.1, 400)])
    ld = np.array([np.cos(ang), np.sin(ang)])
    sd = np.array([-ld[1], ld[0]])
    path = coverage_path(region, ld, (0.12, 0.05))
    dense = np.concatenate([np.linspace(a, b, 100) for a, b in zip(path, path[1:])])
    for q in region:
        d = dense - q
        assert np.any((np.abs(d @ ld) < 0.06) & (np.abs(d @ sd) < 0.025))


def test_bar_point_centres_on_the_bar_and_stays_off_its_end():
    obs = _view()
    _paint(obs, 0.42, 0.58, -0.015, 0.015, z=0.05)
    for x in (0.50, 0.575):
        u, v = geometry.to_pixel(obs, np.array([[x, 0.010, 0.05]]))[0]
        p, axis = geometry.bar_point(obs, np.array([x, 0.01, 0.05]), (u, v))
        assert abs(p[1]) < 0.004 and abs(p[2] - 0.05) < 0.004 and abs(axis[0]) > 0.98
        assert p[0] < 0.58 - 0.012
    assert geometry.bar_point(_view(), np.array([0.5, 0.0, 0.0]), (120, 120)) is None


def test_schemas_show_each_robot_only_what_it_has():
    import json
    one, tool, two = (json.dumps(tool_schema(s)) for s in (SkillPlan, ToolSkillPlan, TwoArmSkillPlan))
    assert '"arm"' not in one and "Wipe" not in one
    assert "Wipe" in tool and '"Gripper"' not in tool and '"arm"' not in tool
    assert '"arm"' in two and "Wipe" not in two
    assert "TWO ARMS" not in controller_doc() and "Wipe(" not in controller_doc()
    assert "Wipe(" in controller_doc(tool=True) and "Gripper(action)" not in controller_doc(tool=True)
    assert not set(ADAPTER_PROFILES) & set(PROFILES)


@pytest.mark.parametrize("robot", sorted(ADAPTER_PROFILES))
def test_prompt_substitutions_hit(robot):
    t = TaskDecomposer(None, {"robot": robot})
    assert all(new in t.system for _, new in get_profile(robot).prompt_subs)


def _recipes(*cs):
    return (SkillRecipes(recipes=[SkillRecipe(subtask_id=i + 1, keypoints=[], controllers=c, params=[]) for i, c in enumerate(cs)]),
            Decomposition(subtasks=[Subtask(id=i + 1, name="x", description="y") for i in range(len(cs))]))


def test_tool_robot_rejects_grippers_and_one_armed_robot_rejects_wipe():
    r, d = _recipes([ControllerSpec(type="Gripper", action="close")])
    with pytest.raises(ValueError, match="no gripper"):
        SkillGenerator._check(r, d, {}, True, True)
    r, d = _recipes([ControllerSpec(type="Wipe", target="spill", param="f")])
    with pytest.raises(ValueError, match="no wiping tool"):
        SkillGenerator._check(r, d, {"spill": "x"}, True, False)
    r, d = _recipes([ControllerSpec(type="Wipe", target="spill", param="f")])
    SkillGenerator._check(r, d, {"spill": "x"}, True, True)
    assert r.recipes[0].keypoints[0].name == "spill"


def test_a_handover_is_not_a_release():
    g = lambda act, arm: [ControllerSpec(type="Gripper", action=act, arm=arm)]
    r, _ = _recipes(g("close", 0), g("close", 1), g("open", 0), g("open", 1), [])
    assert TwoArmPipeline._stages(r) == [0, 0, 0, 0, 1]


def test_two_arm_store_keeps_a_point_while_either_hand_holds_it():
    class Arm:
        def __init__(self, p):
            self.p = np.array(p, float)

        def state(self):
            return type("S", (), {"tcp_pos": self.p, "tcp_rot": np.eye(3)})()
    arms = [Arm([0, 0, 0]), Arm([0.1, 0, 0])]
    s = TwoArmStore(arms)
    s.update({"k": Keypoint("k", np.array([0.05, 0, 0]), np.array([0, 0, 1.0]))})
    s.grasp(0, ["k"], 0.3)
    arms[0].p = arms[0].p + [0, 0, 0.2]
    assert np.allclose(s._now("k").pos, [0.05, 0, 0.2])
    arms[1].p = np.array([0.1, 0, 0.2])
    s.grasp(1, ["k"], 0.3)
    s.release(0)
    assert s.holders("k") == [1]
    arms[1].p = np.array([0.3, 0, 0.2])
    assert np.allclose(s._now("k").pos, [0.25, 0, 0.2])
    s.release(1)
    arms[1].p = np.zeros(3)
    assert np.allclose(s.kps["k"].pos, [0.25, 0, 0.2]) and not s.held


def test_handle_section_finds_the_free_end_whatever_was_pointed_at():
    obs = _view()
    _paint(obs, 0.42, 0.58, -0.015, 0.015, z=0.04)             # handle along x
    _paint(obs, 0.38, 0.42, -0.06, 0.06, z=0.04)               # head at the low-x end
    for x in (0.40, 0.57):
        u, v = geometry.to_pixel(obs, np.array([[x, 0.0, 0.04]]))[0]
        inner, free = geometry.handle_section(obs, (u, v))
        assert abs(free[0] - 0.58) < 0.012 and abs(inner[0] - 0.42) < 0.02 and abs(free[1]) < 0.005
    plain = _view()
    _paint(plain, 0.42, 0.58, -0.015, 0.015, z=0.04)           # no head: which end is free is unknown
    assert geometry.handle_section(plain, (u, v)) is None


def test_handover_pair_is_recognised_and_a_joint_lift_is_not():
    P = lambda t, arm: ControllerSpec(type="PosAlign", source="eef_tcp", target=t, axis="z", param="o", arm=arm)
    G = lambda act, arm: ControllerSpec(type="Gripper", action=act, arm=arm, stage=1)
    r, _ = _recipes([P("grip", 0), G("close", 0)], [P("end", 1), G("close", 1)], [G("open", 0)])
    assert TwoArmPipeline._handover_pair(r) == ("grip", "end")
    r, _ = _recipes([P("a", 0), G("close", 0)], [P("b", 1), G("close", 1)], [])
    assert TwoArmPipeline._handover_pair(r) is None
