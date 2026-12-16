from ompl import base as ob
from ompl import geometric as og

from geo_env import create_simple_setup


def test_iteration_condition_counts_its_own_calls():
    condition = ob.IterationTerminationCondition(3)
    assert [condition.eval() for _ in range(5)] == [False, False, False, True, True]
    assert condition.getTimesCalled() == 5
    condition.reset()
    assert condition.getTimesCalled() == 0


def test_iteration_condition_converts_to_planner_termination_condition():
    ptc = ob.PlannerTerminationCondition(ob.IterationTerminationCondition(2))
    assert [ptc.eval() for _ in range(3)] == [False, False, True]

    combined = ob.plannerOrTerminationCondition(
        ob.IterationTerminationCondition(2), ob.timedPlannerTerminationCondition(60.0)
    )
    assert [combined.eval() for _ in range(3)] == [False, False, True]


def test_iteration_condition_bounds_a_solve():
    ss = create_simple_setup()
    ss.setPlanner(og.RRTConnect(ss.getSpaceInformation()))
    condition = ob.IterationTerminationCondition(1)
    assert isinstance(ss.solve(condition), ob.PlannerStatus)
    # The planner evaluates a converted copy, as in C++.
    assert condition.getTimesCalled() == 0


def test_cost_convergence_condition_stops_an_optimizing_solve():
    ss = create_simple_setup()
    si = ss.getSpaceInformation()
    si.setStateValidityChecker(lambda state: True)
    pdef = ss.getProblemDefinition()
    pdef.setOptimizationObjective(ob.PathLengthOptimizationObjective(si))
    ss.setPlanner(og.RRTstar(si))
    convergence = ob.CostConvergenceTerminationCondition(pdef, 3, 0.5)
    timeout = ob.timedPlannerTerminationCondition(30.0)
    assert ss.solve(ob.plannerOrTerminationCondition(convergence, timeout))
    assert convergence.eval()
    assert not timeout.eval()
