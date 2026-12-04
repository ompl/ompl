/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, PhysicalFleet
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

/* Author: PhysicalFleet */

// The PRM family of planners reports every improved solution through the
// intermediate solution callback of the problem definition.

#define BOOST_TEST_MODULE "Intermediate solutions"
#include <boost/test/unit_test.hpp>

#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/planners/prm/LazyPRM.h>
#include <ompl/geometric/planners/prm/LazyPRMstar.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/geometric/planners/prm/PRMstar.h>
#include <ompl/util/Console.h>

#include <limits>
#include <memory>
#include <vector>

namespace ob = ompl::base;
namespace og = ompl::geometric;

namespace
{
    constexpr double PLANNING_TIME = 0.5;

    struct ReportedSolution
    {
        std::vector<std::vector<double>> states;
        ob::Cost cost;
    };

    /// A unit square with a wall in the middle, so that the first solutions found are rarely optimal.
    ob::SpaceInformationPtr wallSpaceInformation()
    {
        auto space = std::make_shared<ob::RealVectorStateSpace>(2);
        space->setBounds(0., 1.);
        auto si = std::make_shared<ob::SpaceInformation>(space);
        si->setStateValidityChecker(
            [](const ob::State *state)
            {
                const double *x = state->as<ob::RealVectorStateSpace::StateType>()->values;
                return !(x[0] > 0.45 && x[0] < 0.55 && x[1] > 0.2 && x[1] < 0.8);
            });
        si->setStateValidityCheckingResolution(0.005);
        si->setup();
        return si;
    }

    template <typename PlannerT>
    void checkIntermediateSolutions()
    {
        ompl::msg::setLogLevel(ompl::msg::LOG_WARN);

        ob::SpaceInformationPtr si = wallSpaceInformation();
        ob::ScopedState<> start(si), goal(si);
        start[0] = 0.1;
        start[1] = 0.5;
        goal[0] = 0.9;
        goal[1] = 0.5;

        auto pdef = std::make_shared<ob::ProblemDefinition>(si);
        pdef->setStartAndGoalStates(start, goal);
        // an objective that is never satisfied, so the planner keeps improving until it times out
        auto opt = std::make_shared<ob::PathLengthOptimizationObjective>(si);
        opt->setCostThreshold(ob::Cost(0.));
        pdef->setOptimizationObjective(opt);

        std::vector<ReportedSolution> reported;
        pdef->setIntermediateSolutionCallback(
            [&reported, &si](const ob::Planner *, const std::vector<const ob::State *> &states, const ob::Cost cost)
            {
                ReportedSolution solution{{}, cost};
                for (const ob::State *state : states)
                {
                    solution.states.emplace_back();
                    si->getStateSpace()->copyToReals(solution.states.back(), state);
                }
                reported.push_back(solution);
            });

        ob::PlannerPtr planner = std::make_shared<PlannerT>(si);
        planner->setProblemDefinition(pdef);
        planner->setup();
        BOOST_REQUIRE(planner->solve(PLANNING_TIME) == ob::PlannerStatus::EXACT_SOLUTION);

        BOOST_TEST_MESSAGE(planner->getName() << " reported " << reported.size() << " intermediate solutions");
        BOOST_REQUIRE(!reported.empty());

        double previousCost = std::numeric_limits<double>::infinity();
        for (const ReportedSolution &solution : reported)
        {
            BOOST_REQUIRE_GE(solution.states.size(), 2u);
            BOOST_CHECK(solution.states.front() == start.reals());
            BOOST_CHECK(solution.states.back() == goal.reals());

            // the reported cost is the cost of the reported path, and the path is valid
            og::PathGeometric path(si);
            ob::ScopedState<> state(si);
            for (const std::vector<double> &reals : solution.states)
            {
                state = reals;
                path.append(state.get());
            }
            BOOST_CHECK(path.check());
            BOOST_CHECK_CLOSE(path.cost(opt).value(), solution.cost.value(), 1e-9);

            // each reported solution is strictly better than the previous one
            BOOST_CHECK_LT(solution.cost.value(), previousCost);
            previousCost = solution.cost.value();
        }

        // the last reported solution is the solution the planner returns
        const ob::Cost finalCost = pdef->getSolutionPath()->cost(opt);
        BOOST_CHECK_CLOSE(finalCost.value(), reported.back().cost.value(), 1e-9);
    }
}  // namespace

BOOST_AUTO_TEST_CASE(PRM_reports_intermediate_solutions)
{
    checkIntermediateSolutions<og::PRM>();
}

BOOST_AUTO_TEST_CASE(PRMstar_reports_intermediate_solutions)
{
    checkIntermediateSolutions<og::PRMstar>();
}

BOOST_AUTO_TEST_CASE(LazyPRM_reports_intermediate_solutions)
{
    checkIntermediateSolutions<og::LazyPRM>();
}

BOOST_AUTO_TEST_CASE(LazyPRMstar_reports_intermediate_solutions)
{
    checkIntermediateSolutions<og::LazyPRMstar>();
}
