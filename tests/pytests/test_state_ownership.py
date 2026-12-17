import gc
import sys

import pytest

from ompl import base as ob


def real_vector():
    space = ob.RealVectorStateSpace(3)
    bounds = ob.RealVectorBounds(3)
    bounds.setLow(-1)
    bounds.setHigh(1)
    space.setBounds(bounds)
    return space


def se2():
    space = ob.SE2StateSpace()
    bounds = ob.RealVectorBounds(2)
    bounds.setLow(-1)
    bounds.setHigh(1)
    space.setBounds(bounds)
    return space


def se3():
    space = ob.SE3StateSpace()
    bounds = ob.RealVectorBounds(3)
    bounds.setLow(-1)
    bounds.setHigh(1)
    space.setBounds(bounds)
    return space


def compound():
    space = ob.CompoundStateSpace()
    space.addSubspace(real_vector(), 1.0)
    space.addSubspace(ob.SO2StateSpace(), 0.5)
    return space


SPACES = [real_vector, se2, se3, ob.SO2StateSpace, ob.SO3StateSpace, compound]


@pytest.mark.parametrize("make_space", SPACES, ids=lambda f: f.__name__)
def test_alloc_and_clone_keep_values(make_space):
    space = make_space()
    si = ob.SpaceInformation(space)
    si.setStateValidityChecker(lambda state: True)
    si.setup()
    sampler = si.allocStateSampler()

    for owner in (space, si):
        source = owner.allocState()
        sampler.sampleUniform(source)
        clone = owner.cloneState(source)
        assert space.equalStates(clone, source)

        changed = owner.allocState()
        sampler.sampleUniform(changed)
        space.copyState(source, changed)
        assert space.equalStates(source, changed)
        del clone, source, changed
        gc.collect()


def test_clone_is_independent_of_source():
    space = real_vector()
    si = ob.SpaceInformation(space)
    for owner in (space, si):
        source = owner.allocState()
        source[0] = 0.25
        clone = owner.cloneState(source)
        source[0] = -0.5
        assert clone[0] == 0.25


def test_states_outlive_their_space_wrapper():
    def make_states():
        space = real_vector()
        si = ob.SpaceInformation(space)
        state = space.allocState()
        state[0] = 0.5
        return state, si.cloneState(state)

    state, clone = make_states()
    gc.collect()
    assert state[0] == 0.5
    assert clone[0] == 0.5


@pytest.mark.parametrize(
    "call", ["space.allocState", "space.cloneState", "si.cloneState"]
)
def test_dropped_states_are_freed(call):
    resource = pytest.importorskip("resource")
    scale = 1 if sys.platform == "darwin" else 1024
    dim, count = 1000, 20000
    space = ob.RealVectorStateSpace(dim)
    si = ob.SpaceInformation(space)
    source = si.allocState()
    make = {
        "space.allocState": lambda: space.allocState(),
        "space.cloneState": lambda: space.cloneState(source),
        "si.cloneState": lambda: si.cloneState(source),
    }[call]

    before = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss * scale
    for _ in range(count):
        make()
    grown = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss * scale - before
    # A leak would keep count * dim doubles (about 150 MB) alive.
    assert grown < count * dim * 8 / 4
