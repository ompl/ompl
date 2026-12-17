import pytest

from ompl import geometric as og

from geo_env import create_simple_setup


def create_setup_with_obstacle():
    ss = create_simple_setup()
    ss.getSpaceInformation().setStateValidityChecker(
        lambda state: not (-0.2 < state[0] < 0.2 and -0.2 < state[1] < 0.2)
    )
    return ss


TEMPERATURE_SETTINGS = {
    "Range": 0.3,
    "TempChangeFactor": 0.2,
    "CostThreshold": 5.0,
    "InitTemperature": 50.0,
}

FRONTIER_SETTINGS = {
    **TEMPERATURE_SETTINGS,
    "FrontierThreshold": 0.5,
    "FrontierNodeRatio": 0.2,
}

SETTINGS = {
    og.TRRT: {**FRONTIER_SETTINGS, "GoalBias": 0.1},
    og.BiTRRT: FRONTIER_SETTINGS,
    og.ATRRT: {**FRONTIER_SETTINGS, "GoalBias": 0.1},
    og.TRRTstar: {
        **TEMPERATURE_SETTINGS,
        "GoalBias": 0.1,
        "RewireFactor": 1.5,
        "DelayCC": False,
        "TreePruning": True,
        "PruneThreshold": 0.1,
        "AdmissibleCostToCome": False,
        "BatchSize": 2,
        "KNearest": False,
        "NumSamplingAttempts": 50,
    },
}

# These keep refining until solve returns, so they always use the whole budget.
FULL_BUDGET = (og.ATRRT, og.TRRTstar)


@pytest.mark.parametrize("cls", SETTINGS, ids=lambda cls: cls.__name__)
def test_trrt_planner_settings_round_trip(cls):
    planner = cls(create_simple_setup().getSpaceInformation())
    for name, value in SETTINGS[cls].items():
        getattr(planner, "set" + name)(value)
        assert getattr(planner, "get" + name)() == pytest.approx(value)


@pytest.mark.parametrize("cls", SETTINGS, ids=lambda cls: cls.__name__)
def test_trrt_planner_finds_exact_solution(cls):
    ss = create_setup_with_obstacle()
    ss.setPlanner(cls(ss.getSpaceInformation()))
    ss.solve(0.5 if cls in FULL_BUDGET else 10.0)
    assert ss.haveExactSolutionPath()
