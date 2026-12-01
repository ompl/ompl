#pragma once

#include "ompl/config.h"
#include "ompl/datastructures/NearestNeighborsGNAT.h"
#include "ompl/datastructures/NearestNeighborsGNATNoThreadSafety.h"
#include "ompl/datastructures/NearestNeighborsLinear.h"
#include "ompl/datastructures/NearestNeighborsSqrtApprox.h"
#if OMPL_HAVE_FLANN
#include "ompl/datastructures/NearestNeighborsFLANN.h"
#endif

namespace ompl::binding::base
{
    /// A selector for the nearest neighbor search algorithms available in OMPL.
    enum class NearestNeighborsType
    {
        GNAT,
        GNAT_NO_THREAD_SAFETY,
        LINEAR,
        SQRT_APPROX,
#if OMPL_HAVE_FLANN
        FLANN_LINEAR,
        FLANN_HIERARCHICAL_CLUSTERING,
#endif
    };

    /// Calls planner.setNearestNeighbors<NN>() with the provided type.
    template <typename Planner>
    void setNearestNeighbors(Planner &planner, NearestNeighborsType type)
    {
        switch (type)
        {
            case NearestNeighborsType::GNAT:
                planner.template setNearestNeighbors<ompl::NearestNeighborsGNAT>();
                break;
            case NearestNeighborsType::GNAT_NO_THREAD_SAFETY:
                planner.template setNearestNeighbors<ompl::NearestNeighborsGNATNoThreadSafety>();
                break;
            case NearestNeighborsType::LINEAR:
                planner.template setNearestNeighbors<ompl::NearestNeighborsLinear>();
                break;
            case NearestNeighborsType::SQRT_APPROX:
                planner.template setNearestNeighbors<ompl::NearestNeighborsSqrtApprox>();
                break;
#if OMPL_HAVE_FLANN
            case NearestNeighborsType::FLANN_LINEAR:
                planner.template setNearestNeighbors<ompl::NearestNeighborsFLANNLinear>();
                break;
            case NearestNeighborsType::FLANN_HIERARCHICAL_CLUSTERING:
                planner.template setNearestNeighbors<ompl::NearestNeighborsFLANNHierarchicalClustering>();
                break;
#endif
        }
    }
}  // namespace ompl::binding::base
