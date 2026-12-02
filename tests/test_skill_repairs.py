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
