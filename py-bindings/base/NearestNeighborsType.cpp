#include <nanobind/nanobind.h>

#include "NearestNeighborsType.h"
#include "init.h"

namespace nb = nanobind;
using ompl::binding::base::NearestNeighborsType;

void ompl::binding::base::init_NearestNeighborsType(nb::module_ &m)
{
    nb::enum_<NearestNeighborsType> type(m, "NearestNeighborsType");
    type.value("GNAT", NearestNeighborsType::GNAT)
        .value("GNAT_NO_THREAD_SAFETY", NearestNeighborsType::GNAT_NO_THREAD_SAFETY)
        .value("LINEAR", NearestNeighborsType::LINEAR)
        .value("SQRT_APPROX", NearestNeighborsType::SQRT_APPROX);
#if OMPL_HAVE_FLANN
    type.value("FLANN_LINEAR", NearestNeighborsType::FLANN_LINEAR)
        .value("FLANN_HIERARCHICAL_CLUSTERING", NearestNeighborsType::FLANN_HIERARCHICAL_CLUSTERING);
#endif
}
