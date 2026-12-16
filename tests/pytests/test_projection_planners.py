import pytest

from ompl import geometric as og

from geo_env import create_simple_setup


def create_setup_with_obstacle():
    ss = create_simple_setup()
    ss.getSpaceInformation().setStateValidityChecker(
        lambda state: not (-0.2 < state[0] < 0.2 and -0.2 < state[1] < 0.2)
    )
    return ss


def configure_range(planner):
    planner.setRange(0.3)
    assert planner.getRange() == pytest.approx(0.3)


def configure_goal_bias(planner):
    planner.setGoalBias(0.1)
    assert planner.getGoalBias() == pytest.approx(0.1)


def configure_stride(planner):
    planner.setDegree(12)
    assert planner.getDegree() == 12
    configure_range(planner)


PLANNERS = [
    (og.SBL, configure_range),
    (og.EST, configure_goal_bias),
    (og.BiEST, configure_range),
    (og.ProjEST, configure_goal_bias),
    (og.PDST, configure_goal_bias),
    (og.STRIDE, configure_stride),
]


@pytest.mark.parametrize(
    "cls, configure", PLANNERS, ids=[cls.__name__ for cls, _ in PLANNERS]
)
def test_projection_planner_finds_exact_solution(cls, configure):
    ss = create_setup_with_obstacle()
    planner = cls(ss.getSpaceInformation())
    configure(planner)
    ss.setPlanner(planner)
    ss.solve(10.0)
    assert ss.haveExactSolutionPath()


@pytest.mark.parametrize("cls", [og.SBL, og.ProjEST, og.PDST, og.STRIDE])
def test_projection_planner_uses_default_projection(cls):
    ss = create_simple_setup()
    planner = cls(ss.getSpaceInformation())
    ss.setPlanner(planner)
    ss.setup()
    assert planner.getProjectionEvaluator() is ss.getStateSpace().getDefaultProjection()


@pytest.mark.parametrize("cls", [og.SBL, og.ProjEST, og.PDST, og.STRIDE])
def test_projection_planner_takes_a_projection_evaluator(cls):
    ss = create_simple_setup()
    projection = ss.getStateSpace().getDefaultProjection()
    planner = cls(ss.getSpaceInformation())
    assert planner.getProjectionEvaluator() is None
    planner.setProjectionEvaluator(projection)
    assert planner.getProjectionEvaluator() is projection

    planner = cls(ss.getSpaceInformation())
    planner.setProjectionEvaluator("")
    assert planner.getProjectionEvaluator() is projection
