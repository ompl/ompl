#pragma once

#include <memory>

#include "ompl/base/State.h"

namespace ompl::binding::base
{
    // Bind with nb::keep_alive<0, 1>(): the deleter refers to the allocator, which must outlive the state.
    template <typename Allocator>
    std::shared_ptr<ompl::base::State> ownedState(const Allocator &allocator, ompl::base::State *state)
    {
        return {state, [&allocator](ompl::base::State *s) { allocator.freeState(s); }};
    }
}  // namespace ompl::binding::base
