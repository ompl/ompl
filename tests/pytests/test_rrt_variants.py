import pytest

from ompl import geometric as og

from geo_env import create_simple_setup


def create_setup_with_obstacle():
    ss = create_simple_setup()
    ss.getSpaceInformation().setStateValidityChecker(
        lambda state: not (-0.2 < state[0] < 0.2 and -0.2 < state[1] < 0.2)
    )
    return ss


RRTX_SETTINGS = {
    "GoalBias": 0.1,
    "InformedSampling": True,
    "NumSamplingAttempts": 50,
    "Range": 0.3,
    "RewireFactor": 1.5,
    "KNearest": False,
    "UpdateChildren": False,
    "Variant": 1,
    "Alpha": 0.5,
}

SETTINGS = {
    og.LazyRRT: {"GoalBias": 0.1, "Range": 0.3},
    og.RRTXstatic: {**RRTX_SETTINGS, "Epsilon": 0.05},
    # RRT# overrides setEpsilon to reject any change.
    og.RRTsharp: RRTX_SETTINGS,
    og.LBTRRT: {"GoalBias": 0.1, "Range": 0.3, "ApproximationFactor": 0.5},
    og.LazyLBTRRT: {"GoalBias": 0.1, "Range": 0.3},
    og.RLRT: {"GoalBias": 0.1, "Range": 0.3, "KeepLast": True},
    og.BiRLRT: {"Range": 0.3, "MaxDistanceNear": 0.2, "KeepLast": True},
}

# These only post their solution when solve returns, so they always use the whole budget.
FULL_BUDGET = (og.RRTXstatic, og.RRTsharp, og.LBTRRT, og.LazyLBTRRT)


@pytest.mark.parametrize("cls", SETTINGS, ids=lambda cls: cls.__name__)
def test_rrt_variant_settings_round_trip(cls):
    planner = cls(create_simple_setup().getSpaceInformation())
    for name, value in SETTINGS[cls].items():
        getattr(planner, "set" + name)(value)
        assert getattr(planner, "get" + name)() == pytest.approx(value)


def test_lazy_lbtrrt_accepts_an_approximation_factor():
    og.LazyLBTRRT(create_simple_setup().getSpaceInformation()).setApproximationFactor(
        0.5
    )


@pytest.mark.parametrize("cls", SETTINGS, ids=lambda cls: cls.__name__)
def test_rrt_variant_finds_exact_solution(cls):
    ss = create_setup_with_obstacle()
    ss.setPlanner(cls(ss.getSpaceInformation()))
    ss.solve(0.5 if cls in FULL_BUDGET else 10.0)
    assert ss.haveExactSolutionPath()
