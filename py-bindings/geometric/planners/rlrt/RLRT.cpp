#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>

#include "ompl/geometric/planners/rlrt/RLRT.h"
#include "../../init.h"

namespace nb = nanobind;
namespace ob = ompl::base;
namespace og = ompl::geometric;

void ompl::binding::geometric::initPlannersRlrt_RLRT(nb::module_ &m)
{
    nb::class_<og::RLRT, ob::Planner>(m, "RLRT")
        .def(nb::init<const ob::SpaceInformationPtr &>(), nb::arg("si"))
        .def("setGoalBias", &og::RLRT::setGoalBias, nb::arg("goalBias"))
        .def("getGoalBias", &og::RLRT::getGoalBias)
        .def("setRange", &og::RLRT::setRange, nb::arg("distance"))
        .def("getRange", &og::RLRT::getRange)
        .def("getKeepLast", &og::RLRT::getKeepLast)
        .def("setKeepLast", &og::RLRT::setKeepLast, nb::arg("keepLast"));
}
