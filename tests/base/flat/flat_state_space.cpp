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
 *   * Neither the name of the Rice University nor the names of its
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

/* Author: Clayton W. Ramsey */

#include <boost/math/constants/constants.hpp>
#define BOOST_TEST_MODULE "FlatStateSpace"
#include <boost/test/unit_test.hpp>

#include "ompl/base/ScopedState.h"
#include "ompl/base/SpaceInformation.h"
#include "ompl/base/spaces/SO2StateSpace.h"
#include "ompl/base/spaces/flat/FlatStateSpace.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include <thread>
#include <vector>

using namespace ompl::base;

namespace
{
    constexpr unsigned int ORDER = 2;
    constexpr unsigned int DIMENSION = 2;

    /** \brief A flat space over a bounded Euclidean output with a box bound on the velocity. */
    std::shared_ptr<FlatStateSpace> makeSpace()
    {
        auto output = std::make_shared<RealVectorStateSpace>(DIMENSION);
        output->setBounds(-1., 1.);
        auto space = std::make_shared<FlatStateSpace>(output, ORDER);
        space->setDerivativeBound(1, 2.);
        space->setup();
        return space;
    }

    /** \brief Write a flat output and a velocity into \e state. */
    void setState(const FlatStateSpace *space, State *state, std::initializer_list<double> output,
                  std::initializer_list<double> velocity)
    {
        Eigen::MatrixXd flat(ORDER, space->getOutputDimension());
        flat.row(0) = Eigen::RowVectorXd::Map(output.begin(), static_cast<Eigen::Index>(output.size()));
        flat.row(1) = Eigen::RowVectorXd::Map(velocity.begin(), static_cast<Eigen::Index>(velocity.size()));
        space->fromFlatState(flat, state);
    }

}  // namespace

BOOST_AUTO_TEST_CASE(SanityChecksPassUnderTrajectoryCost)
{
    auto space = makeSpace();

    // The stock battery covers the metric axioms, interpolation at either end, continued interpolation,
    // and interpolating through overlapping memory, so the flat suite doesn't repeat any of that.
    BOOST_CHECK_EQUAL(space->getDistanceType(), FlatStateSpace::FLAT_STATE_METRIC);
    BOOST_CHECK(space->isMetricSpace());
    BOOST_CHECK(space->hasSymmetricDistance());
    BOOST_CHECK_NO_THROW(space->sanityChecks());

    // Charging the steering cost gives up the metric, and the flags have to come off with it.
    space->setDistanceType(FlatStateSpace::TRAJECTORY_COST);
    space->setup();
    BOOST_CHECK(!space->isMetricSpace());
    BOOST_CHECK(!space->hasSymmetricDistance());
    BOOST_CHECK_NO_THROW(space->sanityChecks());

    ScopedState<> from(space), to(space);
    setState(space.get(), from.get(), {-0.5, 0.1}, {0.2, -0.3});
    setState(space.get(), to.get(), {0.6, -0.2}, {-0.1, 0.4});
    BOOST_CHECK_CLOSE(space->distance(from.get(), to.get()), space->steeringCost(from.get(), to.get()), 1e-9);

    // A flat state carrying a velocity has a polynomial that loops back around to it, and nobody has to
    // fly that loop to be where they already are.
    BOOST_CHECK_EQUAL(space->distance(from.get(), from.get()), 0.);

    // Edges run forward in time, so the two directions cost different amounts.
    BOOST_CHECK_GT(std::abs(space->distance(from.get(), to.get()) - space->distance(to.get(), from.get())), 1e-6);
}

BOOST_AUTO_TEST_CASE(PrunedWindingSearch)
{
    // Check that the steering process finds the best winding subject to speed limits.
    constexpr double LIMIT = 1.;
    auto space = std::make_shared<FlatStateSpace>(std::make_shared<SO2StateSpace>(), 2u);
    space->setDerivativeBound(1, LIMIT);
    space->setup();
    MinimumEffortSteering reference(2u);
    reference.setRho(space->getRho());

    std::mt19937_64 engine(5u);
    std::uniform_real_distribution<double> angle(-3., 3.), speed(-4., 4.);
    ScopedState<> from(space), to(space);
    unsigned int mattered = 0u;
    for (unsigned int trial = 0; trial < 100u; ++trial)
    {
        Eigen::MatrixXd initial(2, 1), terminal(2, 1);
        initial << angle(engine), speed(engine);
        terminal << angle(engine), speed(engine);
        space->fromFlatState(initial, from.get());
        space->fromFlatState(terminal, to.get());

        const double offset = std::remainder(terminal(0, 0) - initial(0, 0), boost::math::constants::two_pi<double>());
        initial(0, 0) = 0.;
        const auto price = [&](int turns)
        {
            terminal(0, 0) = offset + turns * boost::math::constants::two_pi<double>();
            const auto motion = reference.optimalDuration(initial, terminal);
            return motion ? motion->cost : std::numeric_limits<double>::infinity();
        };

        const double direct = price(0);
        const double reach = LIMIT * direct / space->getRho();
        double any = direct, permitted = direct;
        for (int turns = -8; turns <= 8; ++turns)
        {
            any = std::min(any, price(turns));
            if (std::abs(offset + turns * boost::math::constants::two_pi<double>()) <= reach)
                permitted = std::min(permitted, price(turns));
        }
        mattered += permitted > any * (1. + 1e-9);

        const double cost = space->steeringCost(from.get(), to.get());
        BOOST_CHECK_GE(cost, permitted * (1. - 1e-9));
        BOOST_CHECK_LE(cost, direct * (1. + 1e-9));
    }

    BOOST_CHECK_GT(mattered, 0u);
}

BOOST_AUTO_TEST_CASE(StepFraction)
{
    auto space = makeSpace();
    ScopedState<> from(space), to(space);
    setState(space.get(), from.get(), {-0.5, 0.1}, {0.2, -0.3});
    setState(space.get(), to.get(), {0.6, -0.2}, {-0.1, 0.4});

    const std::optional<FlatMotion> motion = space->steer(from.get(), to.get());
    BOOST_REQUIRE(motion.has_value());
    BOOST_CHECK_CLOSE(space->stepFraction(from.get(), to.get(), 0.25 * motion->duration()), 0.25, 1e-9);
    BOOST_CHECK_EQUAL(space->stepFraction(from.get(), to.get(), 2. * motion->duration()), 1.);
}

BOOST_AUTO_TEST_CASE(RecycledStateMemoryGivesFreshMotions)
{
    auto space = makeSpace();

    // Solve an edge, then hand the memory back and take it again.
    State *from = space->allocState();
    State *to = space->allocState();
    State *result = space->allocState();

    setState(space.get(), from, {-0.8, -0.8}, {0., 0.});
    setState(space.get(), to, {0.8, 0.8}, {0., 0.});
    space->interpolate(from, to, 0.5, result);

    space->freeState(from);
    space->freeState(to);

    // The second edge's midpoint sits at x = -0.2, away from the first edge's x = 0, so stale state left
    // over from the first solve would show up as the wrong answer here.
    State *recycledFrom = space->allocState();
    State *recycledTo = space->allocState();
    setState(space.get(), recycledFrom, {-0.9, 0.}, {0., 0.});
    setState(space.get(), recycledTo, {0.5, 0.}, {0., 0.});
    space->interpolate(recycledFrom, recycledTo, 0.5, result);
    const double secondX =
        result->as<FlatStateSpace::StateType>()->output()->as<RealVectorStateSpace::StateType>()->values[0];
    BOOST_CHECK_CLOSE(secondX, -0.2, 1e-6);

    space->freeState(recycledFrom);
    space->freeState(recycledTo);
    space->freeState(result);
}

BOOST_AUTO_TEST_CASE(InterpolationIsThreadSafe)
{
    auto space = makeSpace();

    std::vector<std::thread> workers;
    std::vector<int> failures(4, 0);
    for (unsigned int worker = 0; worker < 4u; ++worker)
        workers.emplace_back(
            [&space, &failures, worker]
            {
                StateSamplerPtr sampler = space->allocStateSampler();
                State *from = space->allocState();
                State *to = space->allocState();
                State *result = space->allocState();
                for (unsigned int trial = 0; trial < 2000u; ++trial)
                {
                    sampler->sampleUniform(from);
                    sampler->sampleUniform(to);
                    space->interpolate(from, to, 0., result);
                    if (!space->equalStates(result, from))
                        ++failures[worker];
                    space->interpolate(from, to, 1., result);
                    if (!space->equalStates(result, to))
                        ++failures[worker];
                    // The ends copy without steering, so the midpoint is what drives the solve on every
                    // thread at once.
                    space->interpolate(from, to, 0.5, result);
                }
                space->freeState(from);
                space->freeState(to);
                space->freeState(result);
            });

    for (std::thread &thread : workers)
        thread.join();
    for (int count : failures)
        BOOST_CHECK_EQUAL(count, 0);
}

namespace
{
    /** \brief A derivative component bounding the norm of the whole vector rather than each axis.

        It overrides the three places a hard constraint has to reach, so the space treats the ball as a
        bound rather than as a preference the sampler happens to follow.
    */
    class BallDerivativeSpace : public RealVectorStateSpace
    {
    public:
        BallDerivativeSpace(unsigned int dimension, double radius) : RealVectorStateSpace(dimension), radius_(radius)
        {
            setBounds(-radius, radius);
        }

        bool satisfiesBounds(const State *state) const override
        {
            return norm(state) <= radius_;
        }

        void enforceBounds(State *state) const override
        {
            const double length = norm(state);
            if (length > radius_)
            {
                // Aiming at exactly the radius rounds the wrong way often enough to matter, so this aims
                // a few of the last bits inside and satisfiesBounds above can compare exactly.
                const double target = radius_ * (1. - 4. * std::numeric_limits<double>::epsilon());
                double *values = state->as<StateType>()->values;
                for (unsigned int i = 0; i < getDimension(); ++i)
                    values[i] *= target / length;
            }
        }

        StateSamplerPtr allocDefaultStateSampler() const override;

        double norm(const State *state) const
        {
            const double *values = state->as<StateType>()->values;
            return Eigen::Map<const Eigen::VectorXd>(values, getDimension()).norm();
        }

    private:
        double radius_;
    };

    /** \brief Draws from the ball by rejecting draws from the box around it. */
    class BallSampler : public StateSampler
    {
    public:
        explicit BallSampler(const BallDerivativeSpace *space) : StateSampler(space), ball_(space)
        {
        }

        void sampleUniform(State *state) override
        {
            double *values = state->as<RealVectorStateSpace::StateType>()->values;
            const RealVectorBounds &bounds = ball_->getBounds();
            do
            {
                for (unsigned int i = 0; i < ball_->getDimension(); ++i)
                    values[i] = rng_.uniformReal(bounds.low[i], bounds.high[i]);
            } while (!ball_->satisfiesBounds(state));
        }

        void sampleUniformNear(State *state, const State *near, double distance) override
        {
            space_->copyState(state, near);
            double *values = state->as<RealVectorStateSpace::StateType>()->values;
            for (unsigned int i = 0; i < ball_->getDimension(); ++i)
                values[i] += rng_.uniformReal(-distance, distance);
            ball_->enforceBounds(state);
        }

        void sampleGaussian(State *state, const State *mean, double stdDev) override
        {
            space_->copyState(state, mean);
            double *values = state->as<RealVectorStateSpace::StateType>()->values;
            for (unsigned int i = 0; i < ball_->getDimension(); ++i)
                values[i] += rng_.gaussian(0., stdDev);
            ball_->enforceBounds(state);
        }

    private:
        const BallDerivativeSpace *ball_;
    };

    StateSamplerPtr BallDerivativeSpace::allocDefaultStateSampler() const
    {
        return std::make_shared<BallSampler>(this);
    }
}  // namespace

BOOST_AUTO_TEST_CASE(SubstitutedDerivativeSpaceIsHonored)
{
    auto output = std::make_shared<RealVectorStateSpace>(DIMENSION);
    output->setBounds(-1., 1.);

    const double radius = 1.5;
    std::vector<StateSpacePtr> derivatives{std::make_shared<BallDerivativeSpace>(DIMENSION, radius)};
    auto space = std::make_shared<FlatStateSpace>(output, derivatives);
    space->setup();

    auto *ball = dynamic_cast<const BallDerivativeSpace *>(space->getDerivativeSpace(1));
    BOOST_REQUIRE(ball != nullptr);

    ScopedState<> state(space);

    // The corner of the box around the ball sits outside the ball, and the compound says so.
    setState(space.get(), state.get(), {0., 0.}, {1.4, 1.4});
    BOOST_CHECK(!space->satisfiesBounds(state.get()));
    space->enforceBounds(state.get());
    BOOST_CHECK(space->satisfiesBounds(state.get()));
    BOOST_CHECK_CLOSE(ball->norm(state->as<FlatStateSpace::StateType>()->derivative(1)), radius, 1e-6);

    // The flat output is untouched by any of that.
    const double *values =
        state->as<FlatStateSpace::StateType>()->output()->as<RealVectorStateSpace::StateType>()->values;
    BOOST_CHECK_SMALL(values[0], 1e-12);
    BOOST_CHECK_SMALL(values[1], 1e-12);

    // The component's sampler reaches the compound through delegation, so every draw lands in the ball.
    StateSamplerPtr sampler = space->allocStateSampler();
    for (unsigned int trial = 0; trial < 2000u; ++trial)
    {
        sampler->sampleUniform(state.get());
        BOOST_REQUIRE(space->satisfiesBounds(state.get()));
    }

    // Whatever enforceBounds leaves behind, satisfiesBounds has to accept.
    // Scaling a vector to a given length rounds either way, so a ball has to aim inside where a box can
    // assign its bound exactly.
    ompl::RNG rng;
    for (unsigned int trial = 0; trial < 5000u; ++trial)
    {
        double *velocity = state->as<FlatStateSpace::StateType>()->derivative(1)->values;
        for (unsigned int axis = 0; axis < DIMENSION; ++axis)
            velocity[axis] = rng.uniformReal(-4. * radius, 4. * radius);

        space->enforceBounds(state.get());
        BOOST_REQUIRE(space->satisfiesBounds(state.get()));
    }
}
