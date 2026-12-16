import gc

from ompl import base as ob


def make_problem_definition():
    space = ob.RealVectorStateSpace(2)
    bounds = ob.RealVectorBounds(2)
    bounds.setLow(-1)
    bounds.setHigh(1)
    space.setBounds(bounds)
    si = ob.SpaceInformation(space)
    si.setStateValidityChecker(lambda state: True)
    si.setup()
    start = si.allocState()
    start[0] = 0.1
    start[1] = 0.2
    goal = si.allocState()
    goal[0] = 0.3
    goal[1] = 0.4
    pdef = ob.ProblemDefinition(si)
    pdef.setStartAndGoalStates(start, goal)
    return pdef


def test_start_state_survives_repeated_access():
    pdef = make_problem_definition()
    for _ in range(5):
        state = pdef.getStartState(0)
        assert (state[0], state[1]) == (0.1, 0.2)
        del state
        gc.collect()
    assert pdef.getStartStateCount() == 1


def test_start_state_is_a_view_into_the_problem_definition():
    pdef = make_problem_definition()
    pdef.getStartState(0)[0] = 0.7
    assert pdef.getStartState(0)[0] == 0.7


def test_start_state_keeps_problem_definition_alive():
    pdef = make_problem_definition()
    state = pdef.getStartState(0)
    del pdef
    gc.collect()
    assert (state[0], state[1]) == (0.1, 0.2)


def test_input_states_are_views_into_the_problem_definition():
    pdef = make_problem_definition()
    for _ in range(5):
        states = pdef.getInputStates()
        assert [(s[0], s[1]) for s in states] == [(0.1, 0.2), (0.3, 0.4)]
        del states
        gc.collect()
    states = pdef.getInputStates()
    del pdef
    gc.collect()
    assert (states[0][0], states[0][1]) == (0.1, 0.2)
