#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>

#include "ompl/geometric/planners/pdst/PDST.h"
#include "../../init.h"

namespace nb = nanobind;
namespace ob = ompl::base;
namespace og = ompl::geometric;

void ompl::binding::geometric::initPlannersPdst_PDST(nb::module_ &m)
{
    nb::class_<og::PDST, ob::Planner>(m, "PDST")
        .def(nb::init<const ob::SpaceInformationPtr &>(), nb::arg("si"))
        .def("setProjectionEvaluator",
             static_cast<void (og::PDST::*)(const ob::ProjectionEvaluatorPtr &)>(&og::PDST::setProjectionEvaluator),
             nb::arg("projectionEvaluator"))
        .def("setProjectionEvaluator",
             static_cast<void (og::PDST::*)(const std::string &)>(&og::PDST::setProjectionEvaluator), nb::arg("name"))
        .def("getProjectionEvaluator", &og::PDST::getProjectionEvaluator, nb::rv_policy::reference_internal)
        .def("setGoalBias", &og::PDST::setGoalBias, nb::arg("goalBias"))
        .def("getGoalBias", &og::PDST::getGoalBias);
}
