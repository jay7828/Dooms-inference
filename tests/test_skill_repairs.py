from dooms.agents.skill_generator import SkillGenerator
from dooms.llm.schemas import (ControllerSpec, Decomposition, KeypointRequest, SkillChoice, SkillPlan, SkillRecipe,
                               Subtask)


def test_bare_yaw_keypoint_and_unbound_role_are_repaired():
    dec = Decomposition(observations="", subtasks=[Subtask(id=1, name="approach", description="hover over the cube")])
    recipe = SkillRecipe(subtask_id=1, keypoints=[], params=[], controllers=[
        ControllerSpec(type="PosAlign", source="eef_tcp", target="cube_top", axis="z", param="o_z", priority=1, stage=0),
        ControllerSpec(type="YawAlign", source="eef_y", target="cube_edge", param="o_yaw", priority=2, stage=0)])
    plan = SkillPlan(choices=[SkillChoice(
        subtask_id=1, skill_name="approach_cube", role_bindings={"obj": "cube_top"}, recipe=recipe,
        description="Hover the open gripper above a cube, squared to its faces.",
        keypoints=[KeypointRequest(name="cube_top", description="centre of the cube's top face"),
                   KeypointRequest(name="cube_edge", description="an edge of the cube's top face")])])
    out, infos = SkillGenerator.assemble(plan, dec, {}, None)
    yaw = [c for c in out.recipes[0].controllers if c.type == "YawAlign"][0]
    assert yaw.target == "cube_edge_axis"
    assert set(infos[0]["role_bindings"].values()) == {"cube_top", "cube_edge"}


def _plan_check_recipes(*stages):
    from dooms.llm.schemas import SkillRecipe, SkillRecipes
    return SkillRecipes(recipes=[SkillRecipe(subtask_id=i + 1, keypoints=[], controllers=c, params=[]) for i, c in enumerate(stages)])


def test_plan_checks_catch_a_busy_hand_and_pointless_placements():
    import numpy as np
    from types import SimpleNamespace
    from dooms.controllers.base import Keypoint
    from dooms.llm.schemas import ControllerSpec as C
    from dooms.pipeline import Pipeline
    pos = lambda s, t, st=0: [C(type="PosAlign", source=s, target=t, axis=a, param="o", stage=st) for a in "xyz"]
    close, opened = C(type="Gripper", action="close", stage=1), C(type="Gripper", action="open", stage=0)
    grasp = pos("eef_tcp", "green") + [close]
    busy = _plan_check_recipes(grasp, pos("eef_tcp", "red"), [opened])
    assert "still holds" in Pipeline._busy_hand(busy)
    good = _plan_check_recipes(grasp, pos("green", "spot"), [opened] + pos("eef_tcp", "eef_tcp", 1), pos("eef_tcp", "red") + [close], pos("red", "green"))
    assert Pipeline._busy_hand(good) is None

    def put_back(recipes, kps):
        me = SimpleNamespace(_grasp_names=Pipeline._grasp_names, _stages=Pipeline._stages, _stage_start=0,
                             store=SimpleNamespace(kps={k: Keypoint(k, np.array(v)) for k, v in kps.items()}))
        return Pipeline._put_back(me, recipes)
    onto_red = _plan_check_recipes(grasp, pos("green", "red"), [opened])
    assert "changes nothing" in put_back(onto_red, {"green": [0.5, 0, 0.08], "red": [0.51, 0, 0.04]})
    assert "ABOVE" in put_back(onto_red, {"green": [0.5, 0, 0.04], "red": [0.51, 0, 0.08]})
    assert put_back(onto_red, {"green": [0.5, 0, 0.04], "red": [0.6, 0, 0.04]}) is None
