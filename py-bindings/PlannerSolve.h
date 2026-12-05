#pragma once

#include <nanobind/nanobind.h>
#include <nanobind/stl/function.h>

#include "ompl/base/PlannerTerminationCondition.h"

namespace ompl::binding
{
    namespace nb = nanobind;

    inline ompl::base::PlannerTerminationCondition toTerminationCondition(nb::handle what)
    {
        if (nb::isinstance<ompl::base::PlannerTerminationCondition>(what))
            return nb::cast<ompl::base::PlannerTerminationCondition>(what);
        if ((PyFloat_Check(what.ptr()) || PyLong_Check(what.ptr())) && !PyBool_Check(what.ptr()))
            return ompl::base::timedPlannerTerminationCondition(nb::cast<double>(what));
        if (PyCallable_Check(what.ptr()))
            return ompl::base::PlannerTerminationCondition(nb::cast<ompl::base::PlannerTerminationConditionFn>(what));
        throw nb::type_error("expected a PlannerTerminationCondition, a callable or a time in seconds");
    }
}  // namespace ompl::binding
