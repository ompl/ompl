/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Rice University
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: TranHoaiPhu */

#define BOOST_TEST_MODULE "Multilevel planning memory regression"
#include <boost/test/unit_test.hpp>

#include <ompl/base/PlannerTerminationCondition.h>
#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/goals/GoalStates.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/multilevel/planners/qmp/QMP.h>
#include <ompl/multilevel/planners/qmp/QMPStar.h>
#include <ompl/multilevel/planners/qrrt/QRRT.h>
#include <ompl/multilevel/planners/qrrt/QRRTStar.h>

#include <memory>
#include <vector>

namespace ob = ompl::base;
namespace og = ompl::geometric;
namespace om = ompl::multilevel;

namespace
{
    std::vector<ob::SpaceInformationPtr> makeHierarchy(
        const std::vector<unsigned int> &dims,
        const ob::StateValidityCheckerFn &checker = [](const ob::State *) { return true; })
    {
        std::vector<ob::SpaceInformationPtr> siVec;
        siVec.reserve(dims.size());
        for (unsigned int dim : dims)
        {
            auto space = std::make_shared<ob::RealVectorStateSpace>(dim);
            ob::RealVectorBounds bounds(dim);
            bounds.setLow(0.0);
            bounds.setHigh(1.0);
            space->setBounds(bounds);

            auto si = std::make_shared<ob::SpaceInformation>(space);
            si->setStateValidityChecker(checker);
            si->setStateValidityCheckingResolution(0.01);
            si->setup();
            siVec.push_back(si);
        }
        return siVec;
    }

    template <typename PlannerT>
    void checkSolveClearResolve(const std::vector<unsigned int> &dims)
    {
        auto siVec = makeHierarchy(dims);
        const auto &topSi = siVec.back();
        const auto &topSpace = topSi->getStateSpace();

        auto pdef = std::make_shared<ob::ProblemDefinition>(topSi);
        ob::ScopedState<> start(topSpace), goal(topSpace);
        for (unsigned int i = 0; i < dims.back(); ++i)
        {
            start[i] = 0.1;
            goal[i] = 0.9;
        }
        pdef->setStartAndGoalStates(start, goal);

        auto planner = std::make_shared<PlannerT>(siVec);
        planner->setProblemDefinition(pdef);
        planner->setup();

        BOOST_CHECK(planner->solve(ob::timedPlannerTerminationCondition(2.0)));
        BOOST_CHECK(pdef->hasExactSolution());

        planner->clear();
        pdef->clearSolutionPaths();
        planner->setup();

        BOOST_CHECK(planner->solve(ob::timedPlannerTerminationCondition(2.0)));
        BOOST_CHECK(pdef->hasExactSolution());
    }
}  // namespace

BOOST_AUTO_TEST_CASE(MultiLevelQRRT_SolveClearResolve)
{
    checkSolveClearResolve<om::QRRT>({2, 4, 6});
}

BOOST_AUTO_TEST_CASE(MultiLevelQRRT_GoalStates)
{
    const std::vector<unsigned int> dims{2, 4, 6};
    auto siVec = makeHierarchy(dims);
    const auto &topSi = siVec.back();
    const auto &topSpace = topSi->getStateSpace();

    auto pdef = std::make_shared<ob::ProblemDefinition>(topSi);
    ob::ScopedState<> start(topSpace), goalA(topSpace), goalB(topSpace);
    for (unsigned int i = 0; i < dims.back(); ++i)
    {
        start[i] = 0.1;
        goalA[i] = 0.85;
        goalB[i] = 0.9;
    }
    pdef->addStartState(start);
    auto goals = std::make_shared<ob::GoalStates>(topSi);
    goals->setThreshold(1e-3);
    goals->addState(goalA);
    goals->addState(goalB);
    pdef->setGoal(goals);

    auto planner = std::make_shared<om::QRRT>(siVec);
    planner->setProblemDefinition(pdef);
    planner->setup();

    BOOST_CHECK(planner->solve(ob::timedPlannerTerminationCondition(2.0)));
    BOOST_CHECK(pdef->hasExactSolution());

    planner->clear();
}

BOOST_AUTO_TEST_CASE(MultiLevelQRRTStar_QMP_QMPStar_Lifecycle)
{
    checkSolveClearResolve<om::QRRTStar>({2, 4, 6});
    checkSolveClearResolve<om::QMP>({2, 4, 6});
    checkSolveClearResolve<om::QMPStar>({2, 4, 6});
}

BOOST_AUTO_TEST_CASE(SingleLevelQRRT_SolveClearResolve)
{
    auto siVec = makeHierarchy({4});
    const auto &si = siVec.front();
    const auto &space = si->getStateSpace();

    og::SimpleSetup ss(si);
    ob::ScopedState<> start(space), goal(space);
    for (unsigned int i = 0; i < 4; ++i)
    {
        start[i] = 0.1;
        goal[i] = 0.9;
    }
    ss.setStartAndGoalStates(start, goal);
    ss.setPlanner(std::make_shared<om::QRRT>(si));

    BOOST_CHECK(ss.solve(2.0));
    ss.clear();
    BOOST_CHECK(ss.solve(2.0));
}

BOOST_AUTO_TEST_CASE(MultiLevelQRRT_TimeoutWithUnattachedGoal)
{
    auto wallChecker = [](const ob::State *s)
    {
        const double x = s->as<ob::RealVectorStateSpace::StateType>()->values[0];
        return x < 0.45 || x > 0.55;
    };
    const std::vector<unsigned int> dims{2, 4, 6};
    auto siVec = makeHierarchy(dims, wallChecker);
    const auto &topSi = siVec.back();
    const auto &topSpace = topSi->getStateSpace();

    auto pdef = std::make_shared<ob::ProblemDefinition>(topSi);
    ob::ScopedState<> start(topSpace), goal(topSpace);
    for (unsigned int i = 0; i < dims.back(); ++i)
    {
        start[i] = 0.1;
        goal[i] = 0.9;
    }
    pdef->setStartAndGoalStates(start, goal);

    auto planner = std::make_shared<om::QRRT>(siVec);
    planner->setProblemDefinition(pdef);
    planner->setup();

    const ob::PlannerStatus status = planner->solve(ob::timedPlannerTerminationCondition(0.05));
    BOOST_CHECK(status == ob::PlannerStatus::TIMEOUT);
    BOOST_CHECK(!pdef->hasExactSolution());

    planner->clear();
}
