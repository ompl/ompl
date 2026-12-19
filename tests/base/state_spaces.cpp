/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010, Rice University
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

/* Author: Ioan Sucan */

#define BOOST_TEST_MODULE "StateSpaces"
#include <boost/test/unit_test.hpp>
#include <iostream>
#include <stdexcept>

#include "ompl/base/ScopedState.h"
#include "ompl/base/SpaceInformation.h"

#include "ompl/base/spaces/TimeStateSpace.h"
#include "ompl/base/spaces/RealVectorStateSpace.h"
#include "ompl/base/spaces/SO2StateSpace.h"
#include "ompl/base/spaces/SO3StateSpace.h"
#include "ompl/base/spaces/SE2StateSpace.h"
#include "ompl/base/spaces/SE3StateSpace.h"
#include "ompl/base/spaces/DiscreteStateSpace.h"
#include "ompl/base/spaces/ReedsSheppStateSpace.h"
#include "ompl/base/spaces/DubinsStateSpace.h"
#include "ompl/base/spaces/TrochoidStateSpace.h"

#include "ompl/base/spaces/OwenStateSpace.h"
#include "ompl/base/spaces/VanaStateSpace.h"
#include "ompl/base/spaces/VanaOwenStateSpace.h"

#include "ompl/base/spaces/special/TorusStateSpace.h"
#include "ompl/base/spaces/special/SphereStateSpace.h"
#include "ompl/base/spaces/special/MobiusStateSpace.h"
#include "ompl/base/spaces/special/KleinBottleStateSpace.h"

#include <boost/math/constants/constants.hpp>

#include "StateSpaceTest.h"

using namespace ompl;

// define a convenience macro
#define BOOST_OMPL_EXPECT_NEAR(a, b, diff) BOOST_CHECK_SMALL((a) - (b), diff)

const double PI = boost::math::constants::pi<double>();

BOOST_AUTO_TEST_CASE(Dubins_Simple)
{
    auto d(std::make_shared<base::DubinsStateSpace>());
    auto dsym(std::make_shared<base::DubinsStateSpace>(1., true));

    base::RealVectorBounds bounds2(2);
    bounds2.setLow(-3);
    bounds2.setHigh(3);
    d->setBounds(bounds2);
    dsym->setBounds(bounds2);

    d->setup();
    d->sanityChecks();

    dsym->setup();
    dsym->sanityChecks();
}

BOOST_AUTO_TEST_CASE(ReedsShepp_Simple)
{
    auto d(std::make_shared<base::ReedsSheppStateSpace>());

    base::RealVectorBounds bounds2(2);
    bounds2.setLow(-3);
    bounds2.setHigh(3);
    d->setBounds(bounds2);

    d->setup();
    d->sanityChecks();
}

BOOST_AUTO_TEST_CASE(ReedsShepp_InterpolatedDistance)
{
    auto d(std::make_shared<base::ReedsSheppStateSpace>());

    base::ScopedState<base::SE2StateSpace> from(d);
    base::ScopedState<base::SE2StateSpace> to(d);
    base::ScopedState<base::SE2StateSpace> interpolated(d);
    from->setX(-1.1548105771891992);
    from->setY(-2.4936594425062641);
    from->setYaw(1.2904602927652871);
    to->setX(0.68068876235161824);
    to->setY(0.9577618497293372);
    to->setYaw(-1.3773442068009523);

    constexpr double fraction = 0.043926969507538036;
    const double expectedDistance = fraction * d->distance(from.get(), to.get());
    d->interpolate(from.get(), to.get(), fraction, interpolated.get());

    BOOST_CHECK_LE(d->distance(from.get(), interpolated.get()), expectedDistance + 1e-9);
}

BOOST_AUTO_TEST_CASE(Owen_Simple)
{
    auto d(std::make_shared<base::OwenStateSpace>());

    base::RealVectorBounds bounds(3);
    bounds.setLow(-10);
    bounds.setHigh(10);
    d->setBounds(bounds);

    d->setup();
    d->sanityChecks();
}

BOOST_AUTO_TEST_CASE(Owen_PathLengthAndRootFinding)
{
    constexpr double rho = 1.0;
    const double maxPitch = PI / 6.0;
    const double tanPitch = std::tan(maxPitch);
    const double twopi = 2.0 * PI;

    auto space(std::make_shared<base::OwenStateSpace>(rho, maxPitch));
    base::RealVectorBounds bounds(3);
    bounds.setLow(-10);
    bounds.setHigh(10);
    space->setBounds(bounds);
    space->setup();

    base::ScopedState<base::OwenStateSpace> s1(space);
    base::ScopedState<base::OwenStateSpace> s2(space);
    base::ScopedState<base::OwenStateSpace> st(space);
    base::ScopedState<base::OwenStateSpace> prev(space);

    auto verifyPath = [&](const base::OwenStateSpace::StateType *from, const base::OwenStateSpace::StateType *to)
    {
        auto path = space->getPath(from, to);
        BOOST_REQUIRE(path.has_value());
        BOOST_CHECK(path->category() != base::OwenStateSpace::PathCategory::UNKNOWN);
        BOOST_CHECK_GE(path->turnRadius_, rho - 1e-12);

        const double dz = (*to)[2] - (*from)[2];
        const double hlen = path->turnRadius_ * (path->path_.length() + twopi * path->numTurns_ + std::abs(path->phi_));
        const double expectedLen = std::hypot(hlen, dz);
        BOOST_CHECK_SMALL(path->length() - expectedLen, 1e-9);
        BOOST_CHECK_LE(std::abs(dz), hlen * tanPitch + 1e-4);

        space->interpolate(from, to, 1.0 - 1e-9, *path, st.get());
        const double dx = (*st)[0] - (*to)[0];
        const double dy = (*st)[1] - (*to)[1];
        const double dzErr = (*st)[2] - (*to)[2];
        const double dyaw = std::atan2(std::sin(st->yaw() - to->yaw()), std::cos(st->yaw() - to->yaw()));
        BOOST_CHECK_SMALL(std::sqrt(dx * dx + dy * dy + dzErr * dzErr), 1e-4);
        BOOST_CHECK_SMALL(dyaw, 1e-4);

        constexpr int steps = 200;
        double arcLen = 0.0;
        space->interpolate(from, to, 0.0, *path, prev.get());
        for (int i = 1; i <= steps; ++i)
        {
            space->interpolate(from, to, static_cast<double>(i) / steps, *path, st.get());
            const double sx = (*st)[0] - (*prev)[0];
            const double sy = (*st)[1] - (*prev)[1];
            const double sz = (*st)[2] - (*prev)[2];
            arcLen += std::sqrt(sx * sx + sy * sy + sz * sz);
            space->copyState(prev.get(), st.get());
        }
        BOOST_CHECK_LE(arcLen, path->length() + 1e-4);
        BOOST_CHECK_GE(arcLen, path->length() - 0.05);
    };

    // Negative phi path length should add |phi|, not subtract it
    {
        base::DubinsStateSpace dubins(rho);
        (*s1)[0] = 0.0;
        (*s1)[1] = 0.0;
        (*s1)[2] = 0.0;
        s1->yaw() = 0.0;
        (*s2)[0] = 3.0;
        (*s2)[1] = 0.0;
        (*s2)[2] = 2.0;
        s2->yaw() = 0.0;
        auto dpath = dubins.getPath(s1.get(), s2.get(), rho);
        base::OwenStateSpace::PathType negPhiPath(dpath, rho, 2.0, -1.0);
        const double expectedH = rho * (dpath.length() + 1.0);
        BOOST_CHECK_SMALL(negPhiPath.length() - std::hypot(expectedH, 2.0), 1e-9);
    }

    // Regression cases that previously failed due to Dubins discontinuities and broken negative-phi search
    const double cases[][4] = {
        {2.9042, 1.74891, 8.32554, 2.26591},       // high-altitude discontinuity
        {-1.07048, 3.83153, 4.59873, 2.69508},     // medium-altitude requiring negative phi
        {3.47247, 0.0532837, -3.03907, 0.442512},  // medium-altitude discontinuity on both turn signs
        {0.0, 0.0, 2.0, 0.0},                      // vertical climb (medium)
        {0.0, 0.0, 8.0, 0.0},                      // vertical climb (high)
    };
    (*s1)[0] = 0.0;
    (*s1)[1] = 0.0;
    (*s1)[2] = 0.0;
    s1->yaw() = 0.0;
    for (const auto &c : cases)
    {
        (*s2)[0] = c[0];
        (*s2)[1] = c[1];
        (*s2)[2] = c[2];
        s2->yaw() = c[3];
        verifyPath(s1.get(), s2.get());
    }

    // Random state pairs across the space
    for (int i = 0; i < 500; ++i)
    {
        s1.random();
        s2.random();
        verifyPath(s1.get(), s2.get());
    }

    // Invalid turning radius or pitch range should be rejected in the constructor
    BOOST_CHECK_THROW(base::OwenStateSpace(0.0, maxPitch), Exception);
    BOOST_CHECK_THROW(base::OwenStateSpace(-1.0, maxPitch), Exception);
    BOOST_CHECK_THROW(base::OwenStateSpace(rho, std::make_pair(0.0, maxPitch)), Exception);
    BOOST_CHECK_THROW(base::OwenStateSpace(rho, std::make_pair(-maxPitch, 0.0)), Exception);
    BOOST_CHECK_THROW(base::OwenStateSpace(rho, std::make_pair(-boost::math::double_constants::half_pi, maxPitch)),
                      Exception);
    BOOST_CHECK_THROW(base::OwenStateSpace(rho, std::make_pair(-maxPitch, boost::math::double_constants::half_pi)),
                      Exception);
}

BOOST_AUTO_TEST_CASE(Vana_Simple)
{
    auto d(std::make_shared<base::VanaStateSpace>());

    base::RealVectorBounds bounds(3);
    bounds.setLow(-10);
    bounds.setHigh(10);
    d->setBounds(bounds);

    d->setup();
    d->sanityChecks();
}

BOOST_AUTO_TEST_CASE(Vana_PathAndPitchBounds)
{
    auto verifyVanaSpace = [](double rho, std::pair<double, double> pitchRange, int numRandom)
    {
        auto space(std::make_shared<base::VanaStateSpace>(rho, pitchRange));
        base::RealVectorBounds bounds(3);
        bounds.setLow(-10);
        bounds.setHigh(10);
        space->setBounds(bounds);
        space->setup();

        base::ScopedState<base::VanaStateSpace> s1(space);
        base::ScopedState<base::VanaStateSpace> s2(space);
        base::ScopedState<base::VanaStateSpace> st(space);

        auto verifyPath = [&](const base::VanaStateSpace::StateType *from, const base::VanaStateSpace::StateType *to)
        {
            auto path = space->getPath(from, to);
            BOOST_REQUIRE(path.has_value());
            BOOST_CHECK(std::isfinite(path->length()));
            BOOST_CHECK_GE(path->length(), 0.0);
            BOOST_CHECK_GE(path->horizontalRadius_, rho - 1e-12);
            if (path->verticalRadius_ > 0.0)
            {
                const double k2 = 1.0 / (path->horizontalRadius_ * path->horizontalRadius_) +
                                  1.0 / (path->verticalRadius_ * path->verticalRadius_);
                BOOST_CHECK_LE(k2, 1.0 / (rho * rho) + 1e-7);
            }

            space->interpolate(from, to, 1.0 - 1e-8, *path, st.get());
            const double dx = (*st)[0] - (*to)[0];
            const double dy = (*st)[1] - (*to)[1];
            const double dz = (*st)[2] - (*to)[2];
            const double dp = st->pitch() - to->pitch();
            const double dyaw = std::atan2(std::sin(st->yaw() - to->yaw()), std::cos(st->yaw() - to->yaw()));
            BOOST_CHECK_SMALL(std::sqrt(dx * dx + dy * dy + dz * dz), 1e-3);
            BOOST_CHECK_SMALL(dp, 1e-3);
            BOOST_CHECK_SMALL(dyaw, 1e-3);

            constexpr int steps = 100;
            for (int i = 1; i < steps; ++i)
            {
                space->interpolate(from, to, static_cast<double>(i) / steps, *path, st.get());
                BOOST_CHECK_GE(st->pitch(), pitchRange.first - 1e-4);
                BOOST_CHECK_LE(st->pitch(), pitchRange.second + 1e-4);
            }
            return *path;
        };

        // Flat horizontal path at minimum turning radius and identical states
        (*s1)[0] = 0.0;
        (*s1)[1] = 0.0;
        (*s1)[2] = 5.0;
        s1->pitch() = 0.0;
        s1->yaw() = 0.0;
        (*s2)[0] = 0.0;
        (*s2)[1] = 3.0;
        (*s2)[2] = 5.0;
        s2->pitch() = 0.0;
        s2->yaw() = PI;
        auto flatPath = verifyPath(s1.get(), s2.get());
        BOOST_CHECK_SMALL(flatPath.horizontalRadius_ - rho, 1e-9);
        space->interpolate(s1.get(), s2.get(), 0.5, flatPath, st.get());
        BOOST_CHECK_SMALL((*st)[2] - 5.0, 1e-6);
        BOOST_CHECK_SMALL(st->pitch(), 1e-6);

        // Identical states with nonzero pitch
        s1->pitch() = 0.5 * pitchRange.second;
        space->copyState(s2.get(), s1.get());
        auto zeroPath = verifyPath(s1.get(), s2.get());
        BOOST_CHECK_SMALL(zeroPath.length(), 1e-9);

        for (int i = 0; i < numRandom; ++i)
        {
            s1.random();
            s2.random();
            verifyPath(s1.get(), s2.get());
        }
    };

    verifyVanaSpace(1.0, {-PI / 6.0, PI / 6.0}, 200);
    verifyVanaSpace(2.5, {-PI / 8.0, PI / 4.0}, 200);

    // Regression cases that previously produced vertical 2*pi loop-the-loops violating pitch bounds
    {
        auto space(std::make_shared<base::VanaStateSpace>(2.5, std::make_pair(-PI / 8.0, PI / 4.0)));
        base::RealVectorBounds bounds(3);
        bounds.setLow(-10);
        bounds.setHigh(10);
        space->setBounds(bounds);
        space->setup();

        base::ScopedState<base::VanaStateSpace> s1(space);
        base::ScopedState<base::VanaStateSpace> s2(space);
        base::ScopedState<base::VanaStateSpace> st(space);

        const double cases[][10] = {
            {-1.6586, 3.67007, -8.39221, 0.191164, 2.95569, -7.11636, -0.587365, -9.41571, 0.67067, -2.27675},
            {5.64117, -1.91966, 1.72323, 0.490711, -2.40116, -2.25444, -2.40225, 0.985079, 0.66552, 2.79077},
        };
        for (const auto &c : cases)
        {
            (*s1)[0] = c[0];
            (*s1)[1] = c[1];
            (*s1)[2] = c[2];
            s1->pitch() = c[3];
            s1->yaw() = c[4];
            (*s2)[0] = c[5];
            (*s2)[1] = c[6];
            (*s2)[2] = c[7];
            s2->pitch() = c[8];
            s2->yaw() = c[9];
            auto path = space->getPath(s1.get(), s2.get());
            BOOST_REQUIRE(path.has_value());
            for (int i = 1; i < 100; ++i)
            {
                space->interpolate(s1.get(), s2.get(), i / 100.0, *path, st.get());
                BOOST_CHECK_GE(st->pitch(), -PI / 8.0 - 1e-4);
                BOOST_CHECK_LE(st->pitch(), PI / 4.0 + 1e-4);
            }
        }
        // Second case should find the short ~8.85 branch rather than a ~28.9 loop-the-loop
        (*s1)[0] = cases[1][0];
        (*s1)[1] = cases[1][1];
        (*s1)[2] = cases[1][2];
        s1->pitch() = cases[1][3];
        s1->yaw() = cases[1][4];
        (*s2)[0] = cases[1][5];
        (*s2)[1] = cases[1][6];
        (*s2)[2] = cases[1][7];
        s2->pitch() = cases[1][8];
        s2->yaw() = cases[1][9];
        auto shortPath = space->getPath(s1.get(), s2.get());
        BOOST_REQUIRE(shortPath.has_value());
        BOOST_CHECK_LT(shortPath->length(), 10.0);
    }

    // Invalid turning radius or pitch range should be rejected in the constructor
    const double maxPitch = PI / 6.0;
    BOOST_CHECK_THROW(base::VanaStateSpace(0.0, maxPitch), Exception);
    BOOST_CHECK_THROW(base::VanaStateSpace(-1.0, maxPitch), Exception);
    BOOST_CHECK_THROW(base::VanaStateSpace(1.0, std::make_pair(0.0, maxPitch)), Exception);
    BOOST_CHECK_THROW(base::VanaStateSpace(1.0, std::make_pair(-maxPitch, 0.0)), Exception);
    BOOST_CHECK_THROW(base::VanaStateSpace(1.0, std::make_pair(-boost::math::double_constants::half_pi, maxPitch)),
                      Exception);
    BOOST_CHECK_THROW(base::VanaStateSpace(1.0, std::make_pair(-maxPitch, boost::math::double_constants::half_pi)),
                      Exception);
}

BOOST_AUTO_TEST_CASE(VanaOwen_Simple)
{
    auto d(std::make_shared<base::VanaOwenStateSpace>());

    base::RealVectorBounds bounds(3);
    bounds.setLow(-10);
    bounds.setHigh(10);
    d->setBounds(bounds);

    d->setup();
    d->sanityChecks();
}

BOOST_AUTO_TEST_CASE(VanaOwen_PathAndRootFinding)
{
    const double twopi = 2.0 * PI;

    auto verifyVanaOwenSpace = [&](double rho, std::pair<double, double> pitchRange, int numRandom)
    {
        auto space(std::make_shared<base::VanaOwenStateSpace>(rho, pitchRange));
        base::RealVectorBounds bounds(3);
        bounds.setLow(0, -3.0 * rho);
        bounds.setHigh(0, 3.0 * rho);
        bounds.setLow(1, -3.0 * rho);
        bounds.setHigh(1, 3.0 * rho);
        bounds.setLow(2, -10.0 * rho);
        bounds.setHigh(2, 10.0 * rho);
        space->setBounds(bounds);
        space->setup();

        base::ScopedState<base::VanaOwenStateSpace> s1(space);
        base::ScopedState<base::VanaOwenStateSpace> s2(space);
        base::ScopedState<base::VanaOwenStateSpace> st(space);
        base::DubinsStateSpace dubins(rho);
        auto szEnd = dubins.allocState()->as<base::DubinsStateSpace::StateType>();
        std::array<base::DubinsStateSpace::StateType *, 3> scratch;
        for (auto &s : scratch)
            s = dubins.allocState()->as<base::DubinsStateSpace::StateType>();

        auto verifyPath =
            [&](const base::VanaOwenStateSpace::StateType *from, const base::VanaOwenStateSpace::StateType *to)
        {
            auto path = space->getPath(from, to);
            BOOST_REQUIRE(path.has_value());
            BOOST_CHECK(path->category() != base::VanaOwenStateSpace::PathCategory::UNKNOWN);
            BOOST_CHECK(std::isfinite(path->length()));
            BOOST_CHECK_GE(path->length(), 0.0);
            BOOST_CHECK_GE(path->horizontalRadius_, rho - 1e-12);
            if (path->verticalRadius_ > 0.0)
            {
                const double k2 = 1.0 / (path->horizontalRadius_ * path->horizontalRadius_) +
                                  1.0 / (path->verticalRadius_ * path->verticalRadius_);
                BOOST_CHECK_LE(k2, 1.0 / (rho * rho) + 1e-7);

                dubins.interpolate(path->startSZ_, path->pathSZ_, 1.0, szEnd, path->verticalRadius_);
                const double expectedH =
                    path->horizontalRadius_ * (path->pathXY_.length() + twopi * path->numTurns_ + std::abs(path->phi_));
                BOOST_CHECK_SMALL(szEnd->getX() - expectedH, 1e-3);
            }

            space->interpolate(from, to, 1.0 - 1e-8, *path, st.get());
            const double dx = (*st)[0] - (*to)[0];
            const double dy = (*st)[1] - (*to)[1];
            const double dz = (*st)[2] - (*to)[2];
            const double dp = st->pitch() - to->pitch();
            const double dyaw = std::atan2(std::sin(st->yaw() - to->yaw()), std::cos(st->yaw() - to->yaw()));
            BOOST_CHECK_SMALL(std::sqrt(dx * dx + dy * dy + dz * dz), 1e-3);
            BOOST_CHECK_SMALL(dp, 1e-3);
            BOOST_CHECK_SMALL(dyaw, 1e-3);

            constexpr int steps = 100;
            for (int i = 1; i < steps; ++i)
            {
                space->interpolate(from, to, static_cast<double>(i) / steps, *path, st.get());
                BOOST_CHECK_GE(st->pitch(), pitchRange.first - 1e-4);
                BOOST_CHECK_LE(st->pitch(), pitchRange.second + 1e-4);
            }
        };

        // Direct flat-path test at radius == rho with poisoned startSZ_ (verifies startSZ_ initialization)
        {
            (*s1)[0] = 0.0;
            (*s1)[1] = 0.0;
            (*s1)[2] = 5.0;
            s1->pitch() = 0.0;
            s1->yaw() = 0.0;
            (*s2)[0] = 3.0 * rho;
            (*s2)[1] = 0.0;
            (*s2)[2] = 5.0;
            s2->pitch() = 0.0;
            s2->yaw() = 0.0;
            base::VanaOwenStateSpace::PathType freshPath;
            freshPath.startSZ_->setXY(999.0, 999.0);
            freshPath.startSZ_->setYaw(0.42);
            BOOST_REQUIRE(space->decoupled(s1.get(), s2.get(), rho, freshPath, scratch));
            space->interpolate(s1.get(), s2.get(), 0.5, freshPath, st.get());
            BOOST_CHECK_SMALL((*st)[2] - 5.0, 1e-6);
            BOOST_CHECK_SMALL(st->pitch(), 1e-6);

            // Nonzero pitch with dz == 0 cannot be traversed at infinite vertical radius
            s1->pitch() = 0.5 * pitchRange.second;
            s2->pitch() = s1->pitch();
            BOOST_CHECK(!space->decoupled(s1.get(), s2.get(), rho, freshPath, scratch));
        }

        // Pure vertical climbs and descents (previously failed across medium-altitude jumps)
        for (double dz : {-12.0, -4.0, -2.0, -0.5, 0.5, 2.0, 4.0, 12.0})
        {
            (*s1)[0] = 0.0;
            (*s1)[1] = 0.0;
            (*s1)[2] = 0.0;
            s1->pitch() = 0.0;
            s1->yaw() = 0.0;
            (*s2)[0] = 0.0;
            (*s2)[1] = 0.0;
            (*s2)[2] = dz;
            s2->pitch() = 0.0;
            s2->yaw() = 0.0;
            verifyPath(s1.get(), s2.get());
        }

        // Random steep pairs: both decoupled(1.5 * rho) and getPath() should succeed
        for (int i = 0; i < numRandom; ++i)
        {
            s1.random();
            s2.random();
            base::VanaOwenStateSpace::PathType decPath;
            BOOST_CHECK(space->decoupled(s1.get(), s2.get(), 1.5 * rho, decPath, scratch));
            verifyPath(s1.get(), s2.get());
        }

        for (auto &s : scratch)
            dubins.freeState(s);
        dubins.freeState(szEnd);
    };

    verifyVanaOwenSpace(1.0, {-PI / 6.0, PI / 6.0}, 200);
    verifyVanaOwenSpace(2.5, {-PI / 8.0, PI / 4.0}, 150);

    // Deterministic regression cases: negative-phi length sign bug and vertical 2*pi loop-the-loop
    {
        auto space(std::make_shared<base::VanaOwenStateSpace>(1.0, PI / 6.0));
        base::RealVectorBounds bounds(3);
        bounds.setLow(-15);
        bounds.setHigh(15);
        space->setBounds(bounds);
        space->setup();

        base::ScopedState<base::VanaOwenStateSpace> s1(space);
        base::ScopedState<base::VanaOwenStateSpace> s2(space);
        base::ScopedState<base::VanaOwenStateSpace> st(space);
        base::DubinsStateSpace dubins(1.0);
        auto szEnd = dubins.allocState()->as<base::DubinsStateSpace::StateType>();

        const double cases[][10] = {
            {1.54315, -0.672899, -0.518803, 0.515695, 2.65807, -0.588567, -0.198084, -4.52502, -0.20238, -3.0671},
            {-0.634771, 2.33697, -9.83769, 0.0851465, 0.603977, -0.738768, -1.30205, -1.10657, 0.31267, -0.361927},
            {-1.91733, -2.47809, 0.895964, -0.131701, 0.841977, 0.178475, -0.972311, -1.01512, 0.459362, 0.00765328},
        };
        for (const auto &c : cases)
        {
            (*s1)[0] = c[0];
            (*s1)[1] = c[1];
            (*s1)[2] = c[2];
            s1->pitch() = c[3];
            s1->yaw() = c[4];
            (*s2)[0] = c[5];
            (*s2)[1] = c[6];
            (*s2)[2] = c[7];
            s2->pitch() = c[8];
            s2->yaw() = c[9];
            auto path = space->getPath(s1.get(), s2.get());
            BOOST_REQUIRE(path.has_value());
            if (path->verticalRadius_ > 0.0)
            {
                dubins.interpolate(path->startSZ_, path->pathSZ_, 1.0, szEnd, path->verticalRadius_);
                const double expectedH =
                    path->horizontalRadius_ * (path->pathXY_.length() + twopi * path->numTurns_ + std::abs(path->phi_));
                BOOST_CHECK_SMALL(szEnd->getX() - expectedH, 1e-3);
            }
            for (int i = 1; i < 100; ++i)
            {
                space->interpolate(s1.get(), s2.get(), i / 100.0, *path, st.get());
                BOOST_CHECK_GE(st->pitch(), -PI / 6.0 - 1e-4);
                BOOST_CHECK_LE(st->pitch(), PI / 6.0 + 1e-4);
            }
        }
        dubins.freeState(szEnd);
    }

    // Invalid turning radius or pitch range should be rejected in the constructor
    const double maxPitch = PI / 6.0;
    BOOST_CHECK_THROW(base::VanaOwenStateSpace(0.0, maxPitch), Exception);
    BOOST_CHECK_THROW(base::VanaOwenStateSpace(-1.0, maxPitch), Exception);
    BOOST_CHECK_THROW(base::VanaOwenStateSpace(1.0, std::make_pair(0.0, maxPitch)), Exception);
    BOOST_CHECK_THROW(base::VanaOwenStateSpace(1.0, std::make_pair(-maxPitch, 0.0)), Exception);
    BOOST_CHECK_THROW(base::VanaOwenStateSpace(1.0, std::make_pair(-boost::math::double_constants::half_pi, maxPitch)),
                      Exception);
    BOOST_CHECK_THROW(base::VanaOwenStateSpace(1.0, std::make_pair(-maxPitch, boost::math::double_constants::half_pi)),
                      Exception);
}

BOOST_AUTO_TEST_CASE(Discrete_Simple)
{
    auto d(std::make_shared<base::DiscreteStateSpace>(0, 2));
    base::DiscreteStateSpace &dm = *d;
    d->setup();
    d->sanityChecks();

    BOOST_CHECK_EQUAL(d->getDimension(), 1u);
    BOOST_CHECK_EQUAL(d->getMaximumExtent(), 2);
    BOOST_CHECK_EQUAL(dm.getStateCount(), 3u);
    base::ScopedState<base::DiscreteStateSpace> s1(d);
    base::ScopedState<base::DiscreteStateSpace> s2(d);
    base::ScopedState<base::DiscreteStateSpace> s3(d);
    s1->value = 0;
    s2->value = 2;
    s3->value = 0;
    BOOST_CHECK_EQUAL(s1, s3);
    BOOST_CHECK_EQUAL(s2->value, 2);
    d->interpolate(s1.get(), s2.get(), 0.3, s3.get());
    BOOST_CHECK_EQUAL(s3->value, 1);
    d->interpolate(s1.get(), s2.get(), 0.2, s3.get());
    BOOST_CHECK_EQUAL(s3->value, 0);
}

BOOST_AUTO_TEST_CASE(SO2_Simple)
{
    auto m(std::make_shared<base::SO2StateSpace>());
    m->setup();
    m->sanityChecks();

    StateSpaceTest mt(m, 1000, 1e-15);
    mt.test();

    BOOST_CHECK_EQUAL(m->getDimension(), 1u);
    BOOST_CHECK_EQUAL(m->getMaximumExtent(), PI);

    base::ScopedState<base::SO2StateSpace> s1(m);
    base::ScopedState<base::SO2StateSpace> s2(m);
    base::ScopedState<base::SO2StateSpace> s3(m);

    s1->value = PI - 0.1;
    s2->value = -PI + 0.1;
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s1.get()), 0.0, 1e-3);

    s1->value = PI - 0.08;
    m->interpolate(s1.get(), s2.get(), 0.5, s3.get());
    BOOST_OMPL_EXPECT_NEAR(s3->value, -PI + 0.01, 1e-3);

    s1->value = PI - 0.1;
    s2->value = 0.1;
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), PI - 0.2, 1e-3);

    m->interpolate(s1.get(), s2.get(), 0.5, s3.get());
    BOOST_OMPL_EXPECT_NEAR(s3->value, PI / 2.0, 1e-3);

    s2 = s1;
    m->interpolate(s1.get(), s1.get(), 0.5, s1.get());
    BOOST_CHECK_EQUAL(s1, s2);

    m->interpolate(s1.get(), s2.get(), 0.5, s1.get());
    BOOST_CHECK_EQUAL(s1, s2);
    s1->value = 0.5;
    s2->value = 1.5;

    m->interpolate(s1.get(), s2.get(), 0.0, s3.get());
    BOOST_OMPL_EXPECT_NEAR(s3->value, s1->value, 1e-3);
    m->interpolate(s1.get(), s2.get(), 1.0, s3.get());
    BOOST_OMPL_EXPECT_NEAR(s3->value, s2->value, 1e-3);
}

BOOST_AUTO_TEST_CASE(SO2_Projection)
{
    auto m(std::make_shared<base::SO2StateSpace>());
    m->setup();

    base::ProjectionEvaluatorPtr proj = m->getDefaultProjection();
    BOOST_CHECK_EQUAL(proj->getDimension(), 1u);

    Eigen::VectorXd p(proj->getDimension());
    base::ScopedState<base::SO2StateSpace> s(m);
    proj->project(s.get(), p);
    BOOST_CHECK_EQUAL(p[0], s->value);
}

BOOST_AUTO_TEST_CASE(SO2_Sampler)
{
    auto m(std::make_shared<base::SO2StateSpace>());
    m->setup();
    base::StateSamplerPtr s = m->allocStateSampler();
    base::ScopedState<base::SO2StateSpace> x(m);
    base::ScopedState<base::SO2StateSpace> y(m);
    x.random();
    for (int i = 0; i < 100; ++i)
    {
        s->sampleUniformNear(y.get(), x.get(), 10000);
        BOOST_CHECK(y.satisfiesBounds());
    }
}

BOOST_AUTO_TEST_CASE(SO3_Simple)
{
    auto m(std::make_shared<base::SO3StateSpace>());
    m->setup();
    m->sanityChecks();

    StateSpaceTest mt(m, 1000, 1e-12);
    mt.test();

    BOOST_CHECK_EQUAL(m->getDimension(), 3u);
    BOOST_CHECK_EQUAL(m->getMaximumExtent(), .5 * PI);

    base::ScopedState<base::SO3StateSpace> s1(m);
    base::ScopedState<base::SO3StateSpace> s2(m);

    s1.random();
    s2 = s1;

    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.0, 1e-3);
    BOOST_CHECK_EQUAL(s1, s2);

    s2.random();

    base::SpaceInformation si(m);
    si.setStateValidityChecker([](const base::State *) { return true; });
    si.setup();

    std::vector<base::State *> states;
    unsigned int ns = 100;
    unsigned int count = si.getMotionStates(s1.get(), s2.get(), states, ns, true, true);
    BOOST_CHECK(states.size() == count);
    BOOST_CHECK(ns + 2 == count);

    for (auto &state : states)
    {
        double nrm = m->as<base::SO3StateSpace>()->norm(state->as<base::SO3StateSpace::StateType>());
        BOOST_OMPL_EXPECT_NEAR(nrm, 1.0, 1e-15);
        BOOST_CHECK(m->satisfiesBounds(state));
        si.freeState(state);
    }

    base::ProjectionEvaluatorPtr proj = m->getDefaultProjection();
    BOOST_CHECK_EQUAL(proj->getDimension(), 3u);
}

BOOST_AUTO_TEST_CASE(RealVector_Bounds)
{
    base::RealVectorBounds bounds1(1);
    bounds1.setLow(0);
    bounds1.setHigh(1);
    base::RealVectorStateSpace rsm1(1);
    rsm1.setBounds(bounds1);
    rsm1.setup();
    BOOST_CHECK_EQUAL(rsm1.getDimension(), 1u);
    BOOST_OMPL_EXPECT_NEAR(rsm1.getMaximumExtent(), 1.0, 1e-3);

    base::RealVectorBounds bounds3(3);
    bounds3.setLow(0);
    bounds3.setHigh(1);
    base::RealVectorStateSpace rsm3(3);
    rsm3.setBounds(bounds3);
    rsm3.setup();
    BOOST_CHECK(rsm3.getDimension() == 3);
    BOOST_OMPL_EXPECT_NEAR(rsm3.getMaximumExtent(), sqrt(3.0), 1e-3);

    BOOST_CHECK(rsm3.getBounds().low == bounds3.low);
    BOOST_CHECK(rsm3.getBounds().high == bounds3.high);

    bounds3.setLow(0, -2.0);
    bounds3.setHigh(2, 4.0);
    BOOST_OMPL_EXPECT_NEAR(bounds3.low[0], -2.0, 1e-12);
    BOOST_OMPL_EXPECT_NEAR(bounds3.high[2], 4.0, 1e-12);

    BOOST_CHECK_THROW(bounds3.setLow(3, -1.0), std::out_of_range);
    BOOST_CHECK_THROW(bounds3.setHigh(3, 1.0), std::out_of_range);
    BOOST_CHECK_THROW(bounds3.setLow(100, -1.0), std::out_of_range);
    BOOST_CHECK_THROW(bounds3.setHigh(100, 1.0), std::out_of_range);

    base::RealVectorBounds bounds0(0);
    BOOST_CHECK_THROW(bounds0.setLow(0, 0.0), std::out_of_range);
    BOOST_CHECK_THROW(bounds0.setHigh(0, 0.0), std::out_of_range);
}

BOOST_AUTO_TEST_CASE(RealVector_Simple)
{
    base::RealVectorBounds bounds3(3);
    bounds3.setLow(0);
    bounds3.setHigh(1);
    auto m(std::make_shared<base::RealVectorStateSpace>(3));
    base::RealVectorStateSpace &rm = *m->as<base::RealVectorStateSpace>();
    rm.setBounds(bounds3);
    rm.setDimensionName(2, "testDim");
    m->setup();
    m->sanityChecks();

    StateSpaceTest mt(m, 1000, 1e-12);
    mt.test();

    base::ScopedState<base::RealVectorStateSpace> s0(m);
    (*s0)[0] = 0;
    (*s0)[1] = 0;
    (*s0)[2] = 0;

    BOOST_CHECK(m->satisfiesBounds(s0.get()));

    base::ScopedState<base::RealVectorStateSpace> s1 = s0;
    BOOST_CHECK_EQUAL(s0, s1);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s0.get(), s1.get()), 0.0, 1e-3);
    m->interpolate(s0.get(), s0.get(), 0.6, s0.get());
    BOOST_CHECK_EQUAL(s0, s1);
    s1->values[2] = 1.0;

    BOOST_CHECK(m->satisfiesBounds(s1.get()));
    m->interpolate(s0.get(), s1.get(), 0.5, s0.get());

    BOOST_OMPL_EXPECT_NEAR((*s0)[rm.getDimensionIndex("testDim")], 0.5, 1e-3);

    auto m2(std::make_shared<base::RealVectorStateSpace>());
    m2->addDimension(1, 2);
    m2->setup();
    BOOST_OMPL_EXPECT_NEAR(m2->getMaximumExtent(), 1.0, 1e-3);
    BOOST_CHECK_EQUAL(m2->getDimension(), 1u);
}

BOOST_AUTO_TEST_CASE(Time_Bounds)
{
    base::TimeStateSpace t;
    t.setup();

    BOOST_CHECK_EQUAL(t.getDimension(), 1u);
    BOOST_CHECK_EQUAL(t.isBounded(), false);
    BOOST_OMPL_EXPECT_NEAR(t.getMaximumExtent(), 1.0, 1e-3);

    t.setBounds(-1, 1);
    BOOST_CHECK(t.isBounded());
    BOOST_OMPL_EXPECT_NEAR(t.getMaximumExtent(), 2.0, 1e-3);
}

BOOST_AUTO_TEST_CASE(Time_Simple)
{
    auto t(std::make_shared<base::TimeStateSpace>());
    t->setup();
    t->sanityChecks();
    t->params()["valid_segment_count_factor"] = 1;

    StateSpaceTest mt(t, 1000, 1e-12);
    mt.test();

    base::ScopedState<base::TimeStateSpace> ss(t);
    ss.random();
    BOOST_CHECK_EQUAL(ss->position, 0.0);
    BOOST_CHECK(t->satisfiesBounds(ss.get()));

    t->as<base::TimeStateSpace>()->setBounds(-1, 1);
    t->setup();

    for (int i = 0; i < 100; ++i)
    {
        ss.random();
        if (fabs(ss->position) > 0.0)
            break;
    }
    BOOST_CHECK(fabs(ss->position) > 0.0);

    ss->position = 2.0;
    BOOST_CHECK_EQUAL(t->satisfiesBounds(ss.get()), false);
    t->enforceBounds(ss.get());
    BOOST_OMPL_EXPECT_NEAR(ss->position, 1.0, 1e-3);
    BOOST_CHECK(t->satisfiesBounds(ss.get()));

    base::ScopedState<base::TimeStateSpace> s0 = ss;
    s0->position = 0.5;
    t->interpolate(s0.get(), ss.get(), 0.5, ss.get());
    BOOST_OMPL_EXPECT_NEAR(ss->position, 0.75, 1e-3);
    BOOST_CHECK_NE(s0, ss);
    ss = s0;
    BOOST_CHECK(s0 == ss);
}

BOOST_AUTO_TEST_CASE(Compound_Simple)
{
    auto m1(std::make_shared<base::SE2StateSpace>());
    auto m2(std::make_shared<base::SE3StateSpace>());
    auto m3(std::make_shared<base::SO2StateSpace>());
    auto m4(std::make_shared<base::SO3StateSpace>());

    BOOST_CHECK(m1 + m1 == m1);

    base::StateSpacePtr s = m1 + m2 + m3;
    BOOST_CHECK(s + s == s);
    BOOST_CHECK(s - s + s == s);
    BOOST_CHECK(s + s - s + s == s);
    BOOST_CHECK(s * s == s);
    BOOST_CHECK(s * m2 == m2);
    BOOST_CHECK(m1 * s == m1);
    BOOST_CHECK(m1 + s == s);
    BOOST_CHECK(s + m2 == s);
    BOOST_CHECK(m1 + s + m2 == s);
    BOOST_CHECK(m1 + s + m2 - "x" == s);
    BOOST_CHECK(s - "random" == s);
    BOOST_CHECK(m3 + m3 == m3);
    BOOST_CHECK(m3 + s * m3 * s - m2 - m1 == m3 * s);

    BOOST_CHECK(base::StateSpacePtr() + m1 == m1);
    BOOST_CHECK(m1 + base::StateSpacePtr() == m1);
    BOOST_CHECK_EQUAL(m1 + base::StateSpacePtr() == m2 * s, false);
    BOOST_CHECK(base::StateSpacePtr() * s + m1 == m1);
    BOOST_CHECK(m3 * base::StateSpacePtr() + m1 == m1);
    BOOST_CHECK(base::StateSpacePtr() * base::StateSpacePtr() + m4 == m4);
    BOOST_CHECK(base::StateSpacePtr() + base::StateSpacePtr() + m4 == m4);
    BOOST_CHECK(base::StateSpacePtr() - base::StateSpacePtr() + m4 == m4);
    BOOST_CHECK((base::StateSpacePtr() - "")->getDimension() == 0);

    BOOST_CHECK_EQUAL(s->getDimension(), m1->getDimension() + m2->getDimension() + m3->getDimension());
    base::StateSpacePtr d = s - m2;
    BOOST_CHECK_EQUAL(d->getDimension(), m1->getDimension() + m3->getDimension());
    BOOST_CHECK((s + d)->getDimension() == s->getDimension());

    m4->setName("test");
    BOOST_CHECK(m4->getName() == "test");

    base::StateSpacePtr t = m1 + m4;
    BOOST_CHECK_EQUAL((t - "test")->getDimension(), m1->getDimension());
    BOOST_CHECK_EQUAL((m1 - m1)->getDimension(), 0u);
    t->setName(t->getName());
    base::ScopedState<> st(t);
    BOOST_CHECK(t->getValueAddressAtIndex(st.get(), 10000) == nullptr);
    BOOST_CHECK(t->includes(m1));
    BOOST_CHECK_EQUAL(t->includes(m2), false);
    BOOST_CHECK_EQUAL(m1->includes(t), false);
    BOOST_CHECK(m3->includes(m3));
    BOOST_CHECK(t->includes(t));
}

BOOST_AUTO_TEST_CASE(Compound_IsMetric)
{
    auto d = std::make_shared<base::DubinsStateSpace>();

    auto real_state_space_1 = std::make_shared<base::RealVectorStateSpace>(2);
    real_state_space_1->setBounds(-3, 3);

    auto real_state_space_2 = std::make_shared<base::RealVectorStateSpace>(4);
    real_state_space_2->setBounds(-3, 3);

    base::RealVectorBounds bounds2(2);
    bounds2.setLow(-3);
    bounds2.setHigh(3);
    d->setBounds(bounds2);

    auto rs = real_state_space_1 + real_state_space_2;
    rs->setup();
    BOOST_CHECK(rs->isMetricSpace());

    auto n = d + real_state_space_1 + real_state_space_2;
    n->setup();
    BOOST_CHECK(!n->isMetricSpace());
}

BOOST_AUTO_TEST_CASE(Torus_Simple)
{
    auto m(std::make_shared<base::TorusStateSpace>());
    m->setup();
    m->sanityChecks();

    StateSpaceTest mt(m, 1000, 1e-12);
    mt.test();

    BOOST_CHECK_EQUAL(m->getDimension(), 2u);
    base::ScopedState<base::TorusStateSpace> s1(m);
    base::ScopedState<base::TorusStateSpace> s2(m);

    // Check distances on first dimension
    s1->setS1(PI - 0.1);
    s1->setS2(0);
    s2->setS1(-PI + 0.1);
    s2->setS2(0);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s1.get()), 0.0, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s2.get()), 0.0, 1e-3);

    // Check distances on second dimension
    s1->setS1(0);
    s1->setS2(+PI - 0.1);
    s2->setS1(0);
    s2->setS2(-PI + 0.1);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s1.get()), 0.0, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s2.get()), 0.0, 1e-3);

    // Check interpolation
    s2 = s1;
    m->interpolate(s1.get(), s1.get(), 0.5, s1.get());
    BOOST_CHECK_EQUAL(s1, s2);
    m->interpolate(s1.get(), s2.get(), 0.5, s1.get());
    BOOST_CHECK_EQUAL(s1, s2);
}

BOOST_AUTO_TEST_CASE(Mobius_Simple)
{
    const double intervalMax = 1.0;

    auto m(std::make_shared<base::MobiusStateSpace>(intervalMax));
    m->setup();
    m->sanityChecks();

    StateSpaceTest mt(m, 1000, 1e-12);
    mt.test();

    BOOST_CHECK_EQUAL(m->getDimension(), 2u);

    base::ScopedState<base::MobiusStateSpace> s1(m);
    base::ScopedState<base::MobiusStateSpace> s2(m);

    s1->setU(-PI);
    s1->setV(-intervalMax);
    s2->setU(-PI);
    s2->setV(+intervalMax);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 2 * intervalMax, 1e-3);

    s1->setU(+PI);
    s1->setV(-intervalMax);
    s2->setU(+PI);
    s2->setV(+intervalMax);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 2 * intervalMax, 1e-3);

    // check that the both endings are correctly glued together
    s1->setU(+PI - 0.1);
    s1->setV(+intervalMax);
    s2->setU(-PI + 0.1);
    s2->setV(-intervalMax);  // segment should be inverted!
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);

    s1->setU(+PI - 0.1);
    s1->setV(+0);
    s2->setU(-PI + 0.1);
    s2->setV(+0);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);

    s1->setU(+PI - 0.1);
    s1->setV(+intervalMax);
    s2->setU(-PI + 0.1);
    s2->setV(+intervalMax);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 2 * intervalMax + 0.2, 1e-3);
}

BOOST_AUTO_TEST_CASE(Sphere_Simple)
{
    auto m(std::make_shared<base::SphereStateSpace>(1.0));
    m->setup();

    unsigned int flags = ~0;
    double eps = std::numeric_limits<double>::epsilon();
    m->sanityChecks(eps, 1e-6, flags);

    StateSpaceTest mt(m, 1000, 1e-12);
    mt.testDistance();

    BOOST_CHECK_EQUAL(m->getDimension(), 2u);
    base::ScopedState<base::SphereStateSpace> s1(m);
    base::ScopedState<base::SphereStateSpace> s2(m);

    // north-south interpolation
    s1->setTheta(0);
    s1->setPhi(0);
    s2->setTheta(0);
    s2->setPhi(PI);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), PI, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), PI, 1e-3);

    // east-west interpolation (at south pole)
    s1->setTheta(0);
    s1->setPhi(0);
    s2->setTheta(+PI);
    s2->setPhi(0);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.0, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.0, 1e-3);

    // east-west interpolation (at north pole)
    s1->setTheta(PI);
    s1->setPhi(PI);
    s2->setTheta(0);
    s2->setPhi(PI);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.0, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.0, 1e-3);

    // east-west interpolation (at equator)
    s1->setTheta(0);
    s1->setPhi(+PI / 2.0);
    s2->setTheta(+PI / 3);
    s2->setPhi(+PI / 2.0);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), PI / 3, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), PI / 3, 1e-3);
}

BOOST_AUTO_TEST_CASE(KleinBottle_Simple)
{
    auto m(std::make_shared<base::KleinBottleStateSpace>());
    m->setup();
    m->sanityChecks();
    BOOST_CHECK_EQUAL(m->getDimension(), 2u);

    StateSpaceTest mt(m, 1000, 1e-12);
    mt.test();

    base::ScopedState<base::KleinBottleStateSpace> s1(m);
    base::ScopedState<base::KleinBottleStateSpace> s2(m);

    // Check that gluing overlaps in the correct way
    s1->setUV(0.1, 0);
    s2->setUV(PI - 0.1, -PI);

    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);

    s1->setUV(0.1, 0);
    s2->setUV(PI - 0.1, +PI);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);

    s1->setUV(0.1, 0.5 * PI);
    s2->setUV(PI - 0.1, 0.5 * PI);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);

    s1->setUV(0.1, -0.3 * PI);
    s2->setUV(PI - 0.1, -PI + 0.3 * PI);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s1.get(), s2.get()), 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s2.get(), s1.get()), 0.2, 1e-3);

    // Check interpolations along gluing
    base::ScopedState<base::KleinBottleStateSpace> s3(m);
    base::ScopedState<base::KleinBottleStateSpace> s4(m);

    s1->setUV(0.1, -0.3 * PI);
    s2->setUV(PI - 0.1, -PI + 0.3 * PI);

    m->interpolate(s1.get(), s2.get(), 0.3, s3.get());
    BOOST_OMPL_EXPECT_NEAR(m->distance(s3.get(), s1.get()), 0.3 * 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s3.get(), s2.get()), 0.7 * 0.2, 1e-3);
    m->interpolate(s1.get(), s2.get(), 0.7, s3.get());
    BOOST_OMPL_EXPECT_NEAR(m->distance(s3.get(), s1.get()), 0.7 * 0.2, 1e-3);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s3.get(), s2.get()), 0.3 * 0.2, 1e-3);

    m->interpolate(s1.get(), s2.get(), 0.5, s3.get());

    s4->setUV(PI, -PI + 0.3 * PI);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s3.get(), s4.get()), 0.0, 1e-3);

    s4->setUV(0, -0.3 * PI);
    BOOST_OMPL_EXPECT_NEAR(m->distance(s3.get(), s4.get()), 0.0, 1e-3);

    // Check interpolation
    s2 = s1;
    m->interpolate(s1.get(), s1.get(), 0.5, s1.get());
    BOOST_CHECK_EQUAL(s1, s2);
    m->interpolate(s1.get(), s2.get(), 0.5, s1.get());
    BOOST_CHECK_EQUAL(s1, s2);
}
