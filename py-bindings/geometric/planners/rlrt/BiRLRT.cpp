#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>

#include "ompl/geometric/planners/rlrt/BiRLRT.h"
#include "../../init.h"

namespace nb = nanobind;
namespace ob = ompl::base;
namespace og = ompl::geometric;

void ompl::binding::geometric::initPlannersRlrt_BiRLRT(nb::module_ &m)
{
    nb::class_<og::BiRLRT, ob::Planner>(m, "BiRLRT")
        .def(nb::init<const ob::SpaceInformationPtr &>(), nb::arg("si"))
        .def("setRange", &og::BiRLRT::setRange, nb::arg("distance"))
        .def("getRange", &og::BiRLRT::getRange)
        .def("setMaxDistanceNear", &og::BiRLRT::setMaxDistanceNear, nb::arg("dNear"))
        .def("getMaxDistanceNear", &og::BiRLRT::getMaxDistanceNear)
        .def("getKeepLast", &og::BiRLRT::getKeepLast)
        .def("setKeepLast", &og::BiRLRT::setKeepLast, nb::arg("keepLast"));
}
