/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2024, Metron, Inc.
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
 *   * Neither the name of the Metron, Inc. nor the names of its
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

/* Author: Mark Moll */

#include "ompl/base/spaces/OwenStateSpace.h"
#include "ompl/base/spaces/Dubins3DMotionValidator.h"
#include "ompl/base/SpaceInformation.h"
#include "ompl/tools/config/MagicConstants.h"
#include "ompl/util/Exception.h"
#include <algorithm>
#include <limits>
#include <boost/math/tools/toms748_solve.hpp>

using namespace ompl::base;

namespace
{
    constexpr double twopi = 2. * boost::math::constants::pi<double>();

    // tolerance for boost root finding algorithm
    const boost::math::tools::eps_tolerance<double> TOLERANCE(20);

    // max # iterations for searching for roots
    constexpr std::uintmax_t MAX_ITER = 32;

    // residual tolerance for an exact pitch match
    constexpr double ROOT_TOL = 1e-5;

    struct RootResult
    {
        double x;
        double fx;
        bool exact;
    };

    // Solve f(x) == 0 on [lo, hi] with f(lo) <= 0 <= f(hi).
    // Dubins path length can jump discontinuously; if direct root finding lands on
    // a jump discontinuity, scan sub-intervals for a continuous zero crossing and
    // otherwise return the tightest feasible point with f(x) >= 0.
    template <typename F>
    std::optional<RootResult> solveRootOrFeasible(F &&f, double lo, double hi, double flo, double fhi)
    {
        if (std::abs(flo) <= ROOT_TOL)
        {
            return RootResult{lo, flo, true};
        }
        if (std::abs(fhi) <= ROOT_TOL)
        {
            return RootResult{hi, fhi, true};
        }

        // Track the kinematically feasible point with the smallest non-negative
        // residual f(x) = hlen * tanPitch - |dz| >= 0 (within ROOT_TOL).
        // f(x) < 0 violates the pitch limit (|pitch| > maxPitch), while
        // f(x) >= 0 is feasible and smaller f(x) gives a shorter horizontal path.
        std::optional<RootResult> bestFeasible;
        auto recordFeasible = [&](double x, double fx)
        {
            if (fx >= -ROOT_TOL && (!bestFeasible || fx < bestFeasible->fx))
            {
                bestFeasible = RootResult{x, fx, std::abs(fx) <= ROOT_TOL};
            }
        };
        if (fhi >= 0.)
        {
            recordFeasible(hi, fhi);
        }

        auto tryBracket = [&](double a, double b, double fa, double fb) -> std::optional<RootResult>
        {
            if (std::abs(fa) <= ROOT_TOL)
            {
                return RootResult{a, fa, true};
            }
            if (std::abs(fb) <= ROOT_TOL)
            {
                return RootResult{b, fb, true};
            }
            if ((fa > 0. && fb > 0.) || (fa < 0. && fb < 0.))
            {
                return std::nullopt;
            }
            std::uintmax_t iter = MAX_ITER;
            auto res = boost::math::tools::toms748_solve(f, a, b, fa, fb, TOLERANCE, iter);
            const double mid = .5 * (res.first + res.second);
            const double fmid = f(mid);
            if (std::abs(fmid) <= ROOT_TOL)
            {
                return RootResult{mid, fmid, true};
            }
            const double f1 = f(res.first);
            if (std::abs(f1) <= ROOT_TOL)
            {
                return RootResult{res.first, f1, true};
            }
            const double f2 = f(res.second);
            if (std::abs(f2) <= ROOT_TOL)
            {
                return RootResult{res.second, f2, true};
            }
            recordFeasible(res.first, f1);
            recordFeasible(mid, fmid);
            recordFeasible(res.second, f2);
            return std::nullopt;
        };

        if (flo <= 0. && fhi >= 0.)
        {
            if (auto exact = tryBracket(lo, hi, flo, fhi))
            {
                return exact;
            }
        }

        constexpr int numSubIntervals = 16;
        double prevX = lo;
        double prevF = flo;
        for (int i = 1; i <= numSubIntervals; ++i)
        {
            const double curX = lo + (hi - lo) * static_cast<double>(i) / numSubIntervals;
            const double curF = (i == numSubIntervals) ? fhi : f(curX);
            if (std::abs(curF) <= ROOT_TOL)
            {
                return RootResult{curX, curF, true};
            }
            // Record only if tighter than the best feasible residual seen so far
            // (captures a positive local minimum that never crosses zero).
            if (curF >= 0.)
            {
                recordFeasible(curX, curF);
            }
            if ((prevF < 0. && curF > 0.) || (prevF > 0. && curF < 0.))
            {
                if (auto exact = tryBracket(prevX, curX, prevF, curF))
                {
                    return exact;
                }
            }
            prevX = curX;
            prevF = curF;
        }
        return bestFeasible;
    }
}  // namespace

OwenStateSpace::OwenStateSpace(double turningRadius, double maxPitch)
  : OwenStateSpace(turningRadius, {-maxPitch, maxPitch})
{
}

OwenStateSpace::OwenStateSpace(double turningRadius, std::pair<double, double> pitchRange)
  : rho_(turningRadius)
  , tanMaxPitch_(std::tan(pitchRange.second))
  , tanMinPitch_(std::tan(pitchRange.first))
  , dubinsSpace_(turningRadius)
{
    if (!(turningRadius > 0.))
        throw Exception("Turning radius must be strictly positive");
    if (!(pitchRange.first > -boost::math::double_constants::half_pi && pitchRange.first < 0. &&
          pitchRange.second > 0. && pitchRange.second < boost::math::double_constants::half_pi))
        throw Exception("Pitch range must satisfy -pi/2 < minPitch < 0 < maxPitch < pi/2");
    setName("Owen" + getName());
    type_ = STATE_SPACE_OWEN;
    addSubspace(std::make_shared<RealVectorStateSpace>(3), 1.0);
    addSubspace(std::make_shared<SO2StateSpace>(), 0.5);
    lock();
}

State *OwenStateSpace::allocState() const
{
    auto *state = new StateType();
    allocStateComponents(state);
    return state;
}

void OwenStateSpace::registerProjections()
{
    class OwenDefaultProjection : public ProjectionEvaluator
    {
    public:
        OwenDefaultProjection(const StateSpace *space) : ProjectionEvaluator(space)
        {
        }

        unsigned int getDimension() const override
        {
            return 3;
        }

        void defaultCellSizes() override
        {
            cellSizes_.resize(3);
            bounds_ = space_->as<OwenStateSpace>()->getBounds();
            cellSizes_[0] = (bounds_.high[0] - bounds_.low[0]) / magic::PROJECTION_DIMENSION_SPLITS;
            cellSizes_[1] = (bounds_.high[1] - bounds_.low[1]) / magic::PROJECTION_DIMENSION_SPLITS;
            cellSizes_[2] = (bounds_.high[2] - bounds_.low[2]) / magic::PROJECTION_DIMENSION_SPLITS;
        }

        void project(const State *state, Eigen::Ref<Eigen::VectorXd> projection) const override
        {
            projection = Eigen::Map<const Eigen::VectorXd>(
                state->as<OwenStateSpace::StateType>()->as<RealVectorStateSpace::StateType>(0)->values, 3);
        }
    };

    registerDefaultProjection(std::make_shared<OwenDefaultProjection>(this));
}

std::optional<OwenStateSpace::PathType> OwenStateSpace::getPath(const State *state1, const State *state2) const
{
    auto s1 = state1->as<StateType>();
    auto s2 = state2->as<StateType>();
    auto path = dubinsSpace_.getPath(state1, state2, rho_);
    const double dz = (*s2)[2] - (*s1)[2];
    const double adz = std::abs(dz);
    const double len = rho_ * path.length();
    const double tanPitch = std::abs(dz > 0 ? tanMaxPitch_ : tanMinPitch_);
    if (adz <= len * tanPitch)
    {
        // low altitude path
        return PathType{path, rho_, dz};
    }
    if (adz > (len + twopi * rho_) * tanPitch)
    {
        // high altitude path
        const auto kMax = static_cast<unsigned int>(std::floor((adz / tanPitch - len) / (twopi * rho_)));
        std::optional<PathType> bestFeasible;
        double bestHlen = std::numeric_limits<double>::infinity();

        auto trySpirals = [&](unsigned int k) -> std::optional<PathType>
        {
            auto radiusFun = [&, this, k](double r)
            {
                return (dubinsSpace_.getPath(state1, state2, r).length() + twopi * k) * r * tanPitch - adz;
            };
            const double fLo = (len + twopi * k * rho_) * tanPitch - adz;
            double rHi = (k > 0) ? std::max(rho_ * 2., (adz / tanPitch) / (twopi * k)) : rho_ * 2.;
            double fHi = radiusFun(rHi);
            for (int step = 0; step < 32 && fHi < 0.; ++step)
            {
                rHi *= 2.;
                fHi = radiusFun(rHi);
            }
            if (fHi < 0.)
            {
                return std::nullopt;
            }
            if (auto sol = solveRootOrFeasible(radiusFun, rho_, rHi, fLo, fHi))
            {
                auto p = dubinsSpace_.getPath(state1, state2, sol->x);
                if (sol->exact)
                {
                    return PathType{p, sol->x, dz, k};
                }
                const double hlen = (p.length() + twopi * k) * sol->x;
                if (hlen < bestHlen)
                {
                    bestHlen = hlen;
                    bestFeasible = PathType{p, sol->x, dz, k};
                }
            }
            return std::nullopt;
        };

        // Try kMax spirals first. If a Dubins path-length discontinuity prevents
        // an exact root at k = kMax, stepping down to kMax - 1 shifts the
        // required turning radius upward past the discontinuity so an exact
        // max-pitch (minimum-length) path can still be found (when kMax == 1,
        // kMax - 1 == 0 yields a widened-radius Dubins path with no full spiral).
        if (auto exact = trySpirals(kMax))
        {
            return exact;
        }
        if (kMax >= 1)
        {
            if (auto exact = trySpirals(kMax - 1))
            {
                return exact;
            }
        }
        if (bestFeasible)
        {
            return bestFeasible;
        }
        return PathType{path, rho_, dz, kMax + 1};
    }

    // medium altitude path
    {
        auto zi = dubinsSpace_.allocState()->as<DubinsStateSpace::StateType>();
        const double f0 = len * tanPitch - adz;
        const double f2pi = (len + twopi * rho_) * tanPitch - adz;
        std::optional<PathType> bestFeasible;
        double bestHlen = len + twopi * rho_;

        for (double sign : {1.0, -1.0})
        {
            auto phiFun = [&, this, sign](double alpha)
            {
                turn(state1, rho_, sign * alpha, zi);
                return (alpha + dubinsSpace_.getPath(zi, state2, rho_).length()) * rho_ * tanPitch - adz;
            };
            if (auto sol = solveRootOrFeasible(phiFun, 0., twopi, f0, f2pi))
            {
                const double phi = sign * sol->x;
                turn(state1, rho_, phi, zi);
                auto p = dubinsSpace_.getPath(zi, state2, rho_);
                if (sol->exact)
                {
                    dubinsSpace_.freeState(zi);
                    return PathType{p, rho_, dz, phi};
                }
                const double hlen = (p.length() + std::abs(phi)) * rho_;
                if (hlen < bestHlen)
                {
                    bestHlen = hlen;
                    bestFeasible = PathType{p, rho_, dz, phi};
                }
            }
        }
        dubinsSpace_.freeState(zi);
        if (bestFeasible)
        {
            return bestFeasible;
        }
        return PathType{path, rho_, dz, 1u};
    }
}

void OwenStateSpace::turn(const State *from, double turnRadius, double angle, State *state) const
{
    auto s0 = from->as<DubinsStateSpace::StateType>();
    auto s1 = state->as<DubinsStateSpace::StateType>();
    double theta = s0->getYaw(), phi = theta + angle, r = (angle > 0 ? turnRadius : -turnRadius);
    s1->setXY(s0->getX() + r * (std::sin(phi) - std::sin(theta)), s0->getY() + r * (-std::cos(phi) + std::cos(theta)));
    s1->setYaw(phi);
}

double OwenStateSpace::distance(const State *state1, const State *state2) const
{
    if (auto path = getPath(state1, state2))
        return path->length();
    return getMaximumExtent();
}

unsigned int OwenStateSpace::validSegmentCount(const State *state1, const State *state2) const
{
    return StateSpace::validSegmentCount(state1, state2);
}

void OwenStateSpace::interpolate(const State *from, const State *to, double t, State *state) const
{
    if (auto path = getPath(from, to))
        interpolate(from, to, t, *path, state);
    else if (from != state)
        copyState(state, from);
}

void OwenStateSpace::interpolate(const State *from, const State *to, double t, PathType &path, State *state) const
{
    if (t >= 1.)
    {
        if (to != state)
            copyState(state, to);
        return;
    }
    if (t <= 0.)
    {
        if (from != state)
            copyState(state, from);
        return;
    }

    auto f = from->as<StateType>();
    auto s = state->as<StateType>();
    (*s)[2] = (*f)[2] + t * path.deltaZ_;
    if (path.phi_ == 0.)
    {
        if (path.numTurns_ == 0)
        {
            // low altitude path
            dubinsSpace_.interpolate(from, path.path_, t, state, path.turnRadius_);
        }
        else
        {
            // high altitude path
            auto lengthSpiral = twopi * path.turnRadius_ * path.numTurns_;
            auto lengthPath = path.turnRadius_ * path.path_.length();
            auto length = lengthSpiral + lengthPath, dist = t * length;
            if (dist > lengthSpiral)
                dubinsSpace_.interpolate(from, path.path_, (dist - lengthSpiral) / lengthPath, state, path.turnRadius_);
            else
                turn(from, path.turnRadius_, dist / path.turnRadius_, state);
        }
    }
    else
    {
        // medium altitude path
        auto lengthTurn = std::abs(path.phi_) * path.turnRadius_;
        auto lengthPath = path.turnRadius_ * path.path_.length();
        auto length = lengthTurn + lengthPath, dist = t * length;
        if (dist > lengthTurn)
        {
            State *s = (state == to) ? dubinsSpace_.allocState() : state;
            turn(from, path.turnRadius_, path.phi_, s);
            dubinsSpace_.interpolate(s, path.path_, (dist - lengthTurn) / lengthPath, state, path.turnRadius_);
            if (state == to)
                dubinsSpace_.freeState(s);
        }
        else
        {
            auto angle = dist / path.turnRadius_;
            if (path.phi_ < 0)
                angle = -angle;
            turn(from, path.turnRadius_, angle, state);
        }
    }

    getSubspace(1)->enforceBounds(state->as<CompoundStateSpace::StateType>()->as<SO2StateSpace::StateType>(1));
}

double OwenStateSpace::PathType::length() const
{
    double hlen = turnRadius_ * (path_.length() + twopi * numTurns_ + std::abs(phi_));
    return std::sqrt(hlen * hlen + deltaZ_ * deltaZ_);
}

OwenStateSpace::PathCategory OwenStateSpace::PathType::category() const
{
    if (phi_ == 0.)
    {
        if (numTurns_ == 0)
            return PathCategory::LOW_ALTITUDE;
        else
            return PathCategory::HIGH_ALTITUDE;
    }
    else
    {
        if (numTurns_ == 0)
            return PathCategory::MEDIUM_ALTITUDE;
        else
            return PathCategory::UNKNOWN;
    }
}

namespace ompl::base
{
    std::ostream &operator<<(std::ostream &os, const OwenStateSpace::PathType &path)
    {
        static const DubinsStateSpace dubinsStateSpace;

        os << "OwenPath[ category = " << (char)path.category() << "\n\tlength = " << path.length()
           << "\n\tturnRadius=" << path.turnRadius_ << "\n\tdeltaZ=" << path.deltaZ_ << "\n\tphi=" << path.phi_
           << "\n\tnumTurns=" << path.numTurns_ << "\n\tpath=" << path.path_;
        os << "]";
        return os;
    }
}  // namespace ompl::base
