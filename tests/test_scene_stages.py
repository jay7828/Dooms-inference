"""Scene stages: only a release of something grasped starts a new stage (keypoints after it are grounded afresh)."""
from dooms.llm.schemas import ControllerSpec, SkillRecipe, SkillRecipes
from dooms.pipeline import Pipeline


def _r(sid: int, *grip: str) -> SkillRecipe:
    ctl = [ControllerSpec(type="PosAlign", source="eef_tcp", target="a_top", axis="z", param="o_z")]
    ctl += [ControllerSpec(type="Gripper", action=a, stage=i + 1) for i, a in enumerate(grip)]
    return SkillRecipe(subtask_id=sid, keypoints=[], controllers=ctl, params=[])


def test_pick_and_place_is_one_stage_even_if_the_approach_opens_the_gripper():
    plan = SkillRecipes(recipes=[_r(1, "open"), _r(2, "close"), _r(3), _r(4), _r(5), _r(6, "open")])
    assert Pipeline._stages(plan) == [0, 0, 0, 0, 0, 0]


def test_each_release_starts_a_new_stage():
    # unstack (move the top cube aside), then stack the other cube on it
    plan = SkillRecipes(recipes=[_r(1, "open"), _r(2, "close"), _r(3), _r(4, "open"),
                                 _r(5), _r(6, "close"), _r(7), _r(8, "open")])
    assert Pipeline._stages(plan) == [0, 0, 0, 0, 1, 1, 1, 1]


def test_close_and_open_in_one_subtask():
    plan = SkillRecipes(recipes=[_r(1, "close", "open"), _r(2)])
    assert Pipeline._stages(plan) == [0, 1]
