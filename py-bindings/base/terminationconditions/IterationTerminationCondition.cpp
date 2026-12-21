#include <nanobind/nanobind.h>

#include "ompl/base/PlannerTerminationCondition.h"
#include "ompl/base/terminationconditions/IterationTerminationCondition.h"
#include "../init.h"

namespace nb = nanobind;
namespace ob = ompl::base;

void ompl::binding::base::initTerminationconditions_IterationTerminationCondition(nb::module_ &m)
{
    nb::class_<ob::IterationTerminationCondition>(m, "IterationTerminationCondition")
        .def(nb::init<unsigned int>(), nb::arg("numIterations"))
        .def("eval", &ob::IterationTerminationCondition::eval)
        .def("reset", &ob::IterationTerminationCondition::reset)
        .def("getTimesCalled", &ob::IterationTerminationCondition::getTimesCalled);

    nb::implicitly_convertible<ob::IterationTerminationCondition, ob::PlannerTerminationCondition>();
}
