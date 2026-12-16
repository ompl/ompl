from ompl import base as ob
from ompl import geometric as og


def make_path(points, is_valid):
    space = ob.RealVectorStateSpace(2)
    bounds = ob.RealVectorBounds(2)
    bounds.setLow(-1)
    bounds.setHigh(1)
    space.setBounds(bounds)
    si = ob.SpaceInformation(space)
    si.setStateValidityChecker(is_valid)
    si.setup()
    path = og.PathGeometric(si)
    for x, y in points:
        state = si.allocState()
        state[0] = x
        state[1] = y
        path.append(state)
    return path


def test_check_and_repair_valid_path():
    path = make_path([(-0.5, 0.0), (0.0, 0.0), (0.5, 0.0)], lambda state: True)
    assert path.checkAndRepair(10) == (True, True)


def test_check_and_repair_fixes_invalid_state():
    path = make_path(
        [(-0.5, 0.0), (0.0, 0.0), (0.5, 0.0)],
        lambda state: abs(state[0]) > 0.01 or abs(state[1]) > 0.01,
    )
    assert path.checkAndRepair(1000) == (False, True)
    assert path.check()
