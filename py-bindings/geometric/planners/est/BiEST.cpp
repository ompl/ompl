#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>

#include "ompl/geometric/planners/est/BiEST.h"
#include "../../init.h"

namespace nb = nanobind;
namespace ob = ompl::base;
namespace og = ompl::geometric;

void ompl::binding::geometric::initPlannersEst_BiEST(nb::module_ &m)
{
    nb::class_<og::BiEST, ob::Planner>(m, "BiEST")
        .def(nb::init<const ob::SpaceInformationPtr &>(), nb::arg("si"))
        .def("setRange", &og::BiEST::setRange, nb::arg("distance"))
        .def("getRange", &og::BiEST::getRange);
}
