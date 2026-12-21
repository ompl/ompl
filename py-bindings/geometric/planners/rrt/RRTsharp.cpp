#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>

#include "ompl/geometric/planners/rrt/RRTsharp.h"
#include "../../init.h"

namespace nb = nanobind;
namespace ob = ompl::base;
namespace og = ompl::geometric;

void ompl::binding::geometric::initPlannersRrt_RRTsharp(nb::module_ &m)
{
    nb::class_<og::RRTsharp, og::RRTXstatic>(m, "RRTsharp")
        .def(nb::init<const ob::SpaceInformationPtr &>(), nb::arg("si"));
}
