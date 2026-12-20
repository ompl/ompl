import pytest

from ompl import base as ob
from ompl import control as oc
from ompl import geometric as og

from geo_env import create_simple_setup


def bounded_plane():
    space = ob.RealVectorStateSpace(2)
    bounds = ob.RealVectorBounds(2)
    bounds.setLow(0.0)
    bounds.setHigh(1.0)
    space.setBounds(bounds)
    return space


def geometric_planner(cls):
    ss = create_simple_setup()
    planner = cls(ss.getSpaceInformation())
    planner.setProblemDefinition(ss.getProblemDefinition())
    planner.setup()
    return planner


def propagate(start, control, duration, result):
    result[0] = start[0] + duration * control[0]
    result[1] = start[1] + duration * control[1]


def control_planner(cls):
    space = bounded_plane()
    cspace = oc.RealVectorControlSpace(space, 2)
    cbounds = ob.RealVectorBounds(2)
    cbounds.setLow(-0.3)
    cbounds.setHigh(0.3)
    cspace.setBounds(cbounds)
    ss = oc.SimpleSetup(cspace)
    ss.setStateValidityChecker(lambda state: True)
    ss.setStatePropagator(propagate)
    start = space.allocState()
    start[0] = 0.1
    start[1] = 0.1
    goal = space.allocState()
    goal[0] = 0.2
    goal[1] = 0.2
    ss.setStartAndGoalStates(start, goal, 0.1)
    planner = cls(ss.getSpaceInformation())
    planner.setProblemDefinition(ss.getProblemDefinition())
    planner.setup()
    return planner


GEOMETRIC = [og.RRT, og.KPIECE1, og.RRTstar]
CONTROL = [oc.RRT, oc.EST, oc.KPIECE1]


@pytest.mark.parametrize("cls", GEOMETRIC, ids=lambda c: c.__name__)
def test_geometric_solve_accepts_termination_condition(cls):
    assert geometric_planner(cls).solve(ob.timedPlannerTerminationCondition(1.0))


@pytest.mark.parametrize("cls", GEOMETRIC, ids=lambda c: c.__name__)
@pytest.mark.parametrize("seconds", [1.0, 1], ids=["float", "int"])
def test_geometric_solve_accepts_time(cls, seconds):
    assert geometric_planner(cls).solve(seconds)


@pytest.mark.parametrize("cls", GEOMETRIC, ids=lambda c: c.__name__)
def test_geometric_solve_accepts_callable(cls):
    status = geometric_planner(cls).solve(lambda: True)
    assert isinstance(status, ob.PlannerStatus)


@pytest.mark.parametrize("cls", CONTROL, ids=lambda c: c.__name__)
def test_control_solve_accepts_every_form(cls):
    planner = control_planner(cls)
    assert isinstance(
        planner.solve(ob.timedPlannerTerminationCondition(0.1)), ob.PlannerStatus
    )
    assert isinstance(
        planner.solve(terminationCondition=ob.timedPlannerTerminationCondition(0.1)),
        ob.PlannerStatus,
    )
    assert isinstance(planner.solve(0.1), ob.PlannerStatus)
    assert isinstance(planner.solve(lambda: True), ob.PlannerStatus)
