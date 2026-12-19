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

#include "ompl/base/spaces/VanaOwenStateSpace.h"
#include "ompl/tools/config/MagicConstants.h"
#include "ompl/util/Exception.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <boost/math/tools/toms748_solve.hpp>

using namespace ompl::base;

namespace
{
    constexpr double twopi = 2. * boost::math::constants::pi<double>();

    // tolerance for boost root finding algorithm
    const boost::math::tools::eps_tolerance<double> TOLERANCE(20);

    // max # iterations for boost root finding algorithm
    constexpr std::uintmax_t ROOT_MAX_ITER = 32;

    // residual tolerance for an exact pitch match
    constexpr double ROOT_TOL = 1e-5;

    // max # iterations for doubling turning radius for initial solution path
    constexpr unsigned int MAX_ITER = 64;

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
        if (flo >= -1e-7 && flo <= ROOT_TOL)
        {
            return RootResult{lo, flo, true};
        }
        if (fhi >= -1e-7 && fhi <= ROOT_TOL)
        {
            return RootResult{hi, fhi, true};
        }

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
            if (fa >= -1e-7 && fa <= ROOT_TOL)
            {
                return RootResult{a, fa, true};
            }
            if (fb >= -1e-7 && fb <= ROOT_TOL)
            {
                return RootResult{b, fb, true};
            }
            if ((fa > 0. && fb > 0.) || (fa < 0. && fb < 0.))
            {
                return std::nullopt;
            }
            std::uintmax_t iter = ROOT_MAX_ITER;
            auto res = boost::math::tools::toms748_solve(f, a, b, fa, fb, TOLERANCE, iter);
            const double mid = .5 * (res.first + res.second);
            const double fmid = f(mid);
            const double f1 = f(res.first);
            const double f2 = f(res.second);
            std::optional<RootResult> exact;
            auto considerExact = [&](double x, double fx)
            {
                if (std::abs(fx) <= ROOT_TOL)
                {
                    if (!exact || (fx >= 0. && (exact->fx < 0. || fx < exact->fx)) ||
                        (exact->fx < 0. && fx < 0. && std::abs(fx) < std::abs(exact->fx)))
                    {
                        exact = RootResult{x, fx, true};
                    }
                }
            };
            considerExact(mid, fmid);
            considerExact(res.first, f1);
            considerExact(res.second, f2);
            if (exact)
            {
                return exact;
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
            if (curF >= -1e-7 && curF <= ROOT_TOL)
            {
                return RootResult{curX, curF, true};
            }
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

    void turn(const State *from, double turnRadius, double angle, State *state)
    {
        auto s0 = from->as<DubinsStateSpace::StateType>();
        auto s1 = state->as<DubinsStateSpace::StateType>();
        double theta = s0->getYaw(), phi = theta + angle, r = (angle > 0 ? turnRadius : -turnRadius);
        s1->setXY(s0->getX() + r * (std::sin(phi) - std::sin(theta)),
                  s0->getY() + r * (-std::cos(phi) + std::cos(theta)));
        s1->setYaw(phi);
    }

}  // namespace

VanaOwenStateSpace::VanaOwenStateSpace(double turningRadius, double maxPitch)
  : VanaOwenStateSpace(turningRadius, {-maxPitch, maxPitch})
{
}
VanaOwenStateSpace::VanaOwenStateSpace(double turningRadius, std::pair<double, double> pitchRange)
  : rho_(turningRadius), minPitch_(pitchRange.first), maxPitch_(pitchRange.second), dubinsSpace_(turningRadius)
{
    if (!(turningRadius > 0.))
        throw Exception("Turning radius must be strictly positive");
    if (!(pitchRange.first > -boost::math::double_constants::half_pi && pitchRange.first < 0. &&
          pitchRange.second > 0. && pitchRange.second < boost::math::double_constants::half_pi))
        throw Exception("Pitch range must satisfy -pi/2 < minPitch < 0 < maxPitch < pi/2");
    setName("VanaOwen" + getName());
    type_ = STATE_SPACE_VANA_OWEN;
    auto space = std::make_shared<RealVectorStateSpace>(4);
    ompl::base::RealVectorBounds pitchBounds(4);
    pitchBounds.setLow(3, minPitch_);
    pitchBounds.setHigh(3, maxPitch_);
    space->setBounds(pitchBounds);
    addSubspace(space, 1.0);
    addSubspace(std::make_shared<SO2StateSpace>(), 0.5);
    lock();
}

State *VanaOwenStateSpace::allocState() const
{
    auto *state = new StateType();
    allocStateComponents(state);
    return state;
}

void VanaOwenStateSpace::registerProjections()
{
    class VanaOwenDefaultProjection : public ProjectionEvaluator
    {
    public:
        VanaOwenDefaultProjection(const StateSpace *space) : ProjectionEvaluator(space)
        {
        }

        unsigned int getDimension() const override
        {
            return 3;
        }

        void defaultCellSizes() override
        {
            cellSizes_.resize(3);
            bounds_ = space_->as<VanaOwenStateSpace>()->getBounds();
            bounds_.resize(3);
            cellSizes_[0] = (bounds_.high[0] - bounds_.low[0]) / magic::PROJECTION_DIMENSION_SPLITS;
            cellSizes_[1] = (bounds_.high[1] - bounds_.low[1]) / magic::PROJECTION_DIMENSION_SPLITS;
            cellSizes_[2] = (bounds_.high[2] - bounds_.low[2]) / magic::PROJECTION_DIMENSION_SPLITS;
        }

        void project(const State *state, Eigen::Ref<Eigen::VectorXd> projection) const override
        {
            projection = Eigen::Map<const Eigen::VectorXd>(
                state->as<StateType>()->as<RealVectorStateSpace::StateType>(0)->values, 3);
        }
    };

    registerDefaultProjection(std::make_shared<VanaOwenDefaultProjection>(this));
}

DubinsStateSpace::StateType *VanaOwenStateSpace::get2DPose(double x, double y, double yaw) const
{
    auto state = dubinsSpace_.allocState()->as<DubinsStateSpace::StateType>();
    state->setXY(x, y);
    state->setYaw(yaw);
    return state;
}

bool VanaOwenStateSpace::isValid(DubinsStateSpace::PathType const &path, StateType const *state) const
{
    // in three cases the result is invalid:
    // 1. path of type CCC (i.e., RLR or LRL)
    // 2. intermediate pitch outside [minPitch_, maxPitch_]
    // 3. final pitch outside [minPitch_, maxPitch_] (2*pi wrap-around on segment 2)
    if (path.type_->at(1) != DubinsStateSpace::DUBINS_STRAIGHT)
        return false;
    constexpr double eps = 1e-6;
    const double midPitch =
        state->pitch() + (path.type_->at(0) == DubinsStateSpace::DUBINS_LEFT ? path.length_[0] : -path.length_[0]);
    if (!(midPitch >= minPitch_ - eps && midPitch <= maxPitch_ + eps))
        return false;
    const double endPitch =
        midPitch + (path.type_->at(2) == DubinsStateSpace::DUBINS_LEFT ? path.length_[2] : -path.length_[2]);
    return endPitch >= minPitch_ - eps && endPitch <= maxPitch_ + eps;
}

bool VanaOwenStateSpace::decoupled(const StateType *from, const StateType *to, double radius, PathType &result,
                                   std::array<DubinsStateSpace::StateType *, 3> &scratch) const
{
    auto verticalRadiusFor = [this](double r)
    {
        if (r <= rho_)
            return std::numeric_limits<double>::infinity();
        const double ratio = rho_ / r;
        return rho_ / std::sqrt((1. - ratio) * (1. + ratio));
    };

    result.horizontalRadius_ = radius;
    result.verticalRadius_ = verticalRadiusFor(radius);
    result.deltaZ_ = (*to)[2] - (*from)[2];
    // note that we are exploiting properties of the memory layout of state types
    result.pathXY_ = dubinsSpace_.getPath(from, to, radius);
    result.phi_ = 0.;
    result.numTurns_ = 0;

    auto startSZ = result.startSZ_, endSZ = scratch[0];
    startSZ->setXY(0., (*from)[2]);
    startSZ->setYaw(from->pitch());

    // can't change altitude if vertical turning radius is infinite, but that's ok if we don't need a vertical turn
    if (!std::isfinite(result.verticalRadius_))
    {
        if (std::abs(result.deltaZ_) < 1e-8 && std::abs(to->pitch() - from->pitch()) < 1e-8 &&
            (std::abs(from->pitch()) < 1e-8 || radius * result.pathXY_.length() < 1e-8))
        {
            result.pathSZ_.type_ = &DubinsStateSpace::dubinsPathType()[0];  // LSL type
            result.pathSZ_.length_[0] = result.pathSZ_.length_[1] = result.pathSZ_.length_[2] = 0.;
            // don't break length() and interpolation()
            result.verticalRadius_ = 0.;
            return true;
        }
        return false;
    }

    const double len = radius * result.pathXY_.length();
    endSZ->setXY(len, (*to)[2]);
    endSZ->setYaw(to->pitch());
    result.pathSZ_ = dubinsSpace_.getPath(startSZ, endSZ, result.verticalRadius_);
    if (isValid(result.pathSZ_, from))
    {
        // low altitude path
        return true;
    }

    const double pitch = (result.deltaZ_ < 0.) ? minPitch_ : maxPitch_;
    const double tanPitch = std::tan(pitch);
    const double dir = (result.deltaZ_ < 0.) ? -1. : 1.;
    const double absTanPitch = std::abs(tanPitch);
    const double sinP = std::sin(pitch), cosP = std::cos(pitch);
    const double sinP1 = std::sin(from->pitch()), cosP1 = std::cos(from->pitch());
    const double sinP2 = std::sin(to->pitch()), cosP2 = std::cos(to->pitch());

    auto computeTurnSZ = [&](double rv, double &turnS, double &turnZ)
    {
        const double r1 = (pitch > from->pitch()) ? rv : -rv;
        const double r2 = (to->pitch() > pitch) ? rv : -rv;
        turnS = r1 * (sinP - sinP1) + r2 * (sinP2 - sinP);
        turnZ = r1 * (-cosP + cosP1) + r2 * (-cosP2 + cosP);
    };

    auto residualFor = [&](double horizLen, double rv)
    {
        double turnS, turnZ;
        computeTurnSZ(rv, turnS, turnZ);
        return (horizLen - turnS) * absTanPitch + dir * (turnZ - result.deltaZ_);
    };

    double turnS0, turnZ0;
    computeTurnSZ(result.verticalRadius_, turnS0, turnZ0);
    const double highAltitudeS = len + twopi * radius;
    const double fHigh = (highAltitudeS - turnS0) * absTanPitch + dir * (turnZ0 - result.deltaZ_);

    if (fHigh < 0. || highAltitudeS < turnS0)
    {
        // high altitude path
        const double reqS = turnS0 + (result.deltaZ_ - turnZ0) / tanPitch;
        const auto kMax = static_cast<unsigned int>(std::max(1., std::floor((reqS - len) / (twopi * radius))));
        std::optional<PathType> bestFeasible;
        double bestLength = std::numeric_limits<double>::infinity();
        PathType cand;

        auto buildHighCandidate = [&](double r, unsigned int k, PathType &out) -> bool
        {
            out.horizontalRadius_ = r;
            out.verticalRadius_ = verticalRadiusFor(r);
            out.deltaZ_ = result.deltaZ_;
            out.phi_ = 0.;
            out.numTurns_ = k;
            out.pathXY_ = dubinsSpace_.getPath(from, to, r);
            out.startSZ_->setXY(0., (*from)[2]);
            out.startSZ_->setYaw(from->pitch());
            endSZ->setXY((out.pathXY_.length() + twopi * k) * r, (*to)[2]);
            endSZ->setYaw(to->pitch());
            out.pathSZ_ = dubinsSpace_.getPath(out.startSZ_, endSZ, out.verticalRadius_);
            return isValid(out.pathSZ_, from);
        };

        auto trySpirals = [&](unsigned int k) -> bool
        {
            auto radiusFun = [&, k](double r)
            {
                const double rv = verticalRadiusFor(r);
                const double hlen = (dubinsSpace_.getPath(from, to, r).length() + twopi * k) * r;
                return residualFor(hlen, rv);
            };
            const double fLo = residualFor((result.pathXY_.length() + twopi * k) * radius, result.verticalRadius_);
            double rHi = (k > 0) ? std::max(radius * 2., reqS / (twopi * k)) : radius * 2.;
            double fHi = radiusFun(rHi);
            for (int step = 0; step < 32 && fHi < 0.; ++step)
            {
                rHi *= 2.;
                fHi = radiusFun(rHi);
            }
            if (fHi < 0.)
            {
                return false;
            }
            if (auto sol = solveRootOrFeasible(radiusFun, radius, rHi, fLo, fHi))
            {
                if (buildHighCandidate(sol->x, k, cand))
                {
                    if (sol->exact)
                    {
                        result = cand;
                        return true;
                    }
                    const double candLen = cand.length();
                    if (candLen < bestLength)
                    {
                        bestLength = candLen;
                        bestFeasible = cand;
                    }
                }
            }
            return false;
        };

        if (trySpirals(kMax))
        {
            return true;
        }
        if (kMax >= 1 && trySpirals(kMax - 1))
        {
            return true;
        }
        if (bestFeasible)
        {
            result = *bestFeasible;
            return true;
        }
        if (buildHighCandidate(radius, kMax + 1, cand))
        {
            result = cand;
            return true;
        }
        return false;
    }

    // medium altitude path
    {
        auto zi = scratch[1];
        const double f0 = (len - turnS0) * absTanPitch + dir * (turnZ0 - result.deltaZ_);
        std::optional<PathType> bestPath;
        double bestLength = std::numeric_limits<double>::infinity();
        PathType cand;

        auto considerCandidate = [&](const PathType &c)
        {
            const double candLen = c.length();
            if (candLen < bestLength)
            {
                bestLength = candLen;
                bestPath = c;
            }
        };

        auto buildMedCandidate = [&](double phi, PathType &out) -> bool
        {
            out.horizontalRadius_ = radius;
            out.verticalRadius_ = result.verticalRadius_;
            out.deltaZ_ = result.deltaZ_;
            out.phi_ = phi;
            out.numTurns_ = 0;
            turn(from, radius, phi, zi);
            out.pathXY_ = dubinsSpace_.getPath(zi, to, radius);
            out.startSZ_->setXY(0., (*from)[2]);
            out.startSZ_->setYaw(from->pitch());
            endSZ->setXY((out.pathXY_.length() + std::abs(phi)) * radius, (*to)[2]);
            endSZ->setYaw(to->pitch());
            out.pathSZ_ = dubinsSpace_.getPath(out.startSZ_, endSZ, out.verticalRadius_);
            return isValid(out.pathSZ_, from);
        };

        for (double sign : {1.0, -1.0})
        {
            auto phiFun = [&, sign](double alpha)
            {
                turn(from, radius, sign * alpha, zi);
                const double hlen = (alpha + dubinsSpace_.getPath(zi, to, radius).length()) * radius;
                return (hlen - turnS0) * absTanPitch + dir * (turnZ0 - result.deltaZ_);
            };
            if (auto sol = solveRootOrFeasible(phiFun, 0., twopi, f0, fHigh))
            {
                if (sol->x > 0. && buildMedCandidate(sign * sol->x, cand))
                {
                    if (sol->exact)
                    {
                        result = cand;
                        return true;
                    }
                    considerCandidate(cand);
                }
            }
        }

        // If f0 >= 0 (e.g. short horizontal segment where vertical curvature prevented low-altitude validity),
        // scan nonzero turn angles for the shortest valid medium-altitude path.
        if (!bestPath && f0 >= 0.)
        {
            constexpr int numSamples = 16;
            for (double sign : {1.0, -1.0})
            {
                for (int i = 1; i < numSamples; ++i)
                {
                    const double phi = sign * twopi * static_cast<double>(i) / numSamples;
                    if (buildMedCandidate(phi, cand))
                    {
                        considerCandidate(cand);
                    }
                }
            }
        }

        // Single full spiral fallback (also breaks ties when medium-altitude degenerates to a full circle,
        // such as pure vertical climbs).
        {
            cand.horizontalRadius_ = radius;
            cand.verticalRadius_ = result.verticalRadius_;
            cand.deltaZ_ = result.deltaZ_;
            cand.phi_ = 0.;
            cand.numTurns_ = 1;
            cand.pathXY_ = result.pathXY_;
            cand.startSZ_->setXY(0., (*from)[2]);
            cand.startSZ_->setYaw(from->pitch());
            endSZ->setXY(highAltitudeS, (*to)[2]);
            endSZ->setYaw(to->pitch());
            cand.pathSZ_ = dubinsSpace_.getPath(cand.startSZ_, endSZ, cand.verticalRadius_);
            if (isValid(cand.pathSZ_, from) && (!bestPath || cand.length() <= bestLength + 1e-6))
            {
                bestPath = cand;
            }
        }

        if (bestPath)
        {
            result = *bestPath;
            return true;
        }
        return false;
    }
}

std::optional<VanaOwenStateSpace::PathType> VanaOwenStateSpace::getPath(const State *state1, const State *state2) const
{
    auto from = state1->as<StateType>(), to = state2->as<StateType>();
    std::array<DubinsStateSpace::StateType *, 3> scratch;
    PathType path;

    std::generate(scratch.begin(), scratch.end(),
                  [this]() { return dubinsSpace_.allocState()->as<DubinsStateSpace::StateType>(); });

    if (decoupled(from, to, rho_, path, scratch))
    {
        for (auto s : scratch)
            dubinsSpace_.freeState(s);
        return path;
    }

    double radiusMultiplier = 1.5;
    double prevMultiplier = 1.;
    bool found = false;
    for (unsigned int iter = 0; iter < MAX_ITER; ++iter)
    {
        if (decoupled(from, to, rho_ * radiusMultiplier, path, scratch))
        {
            found = true;
            break;
        }
        prevMultiplier = radiusMultiplier;
        radiusMultiplier *= 2.;
    }
    if (!found)
    {
        OMPL_ERROR("Maximum number of iterations exceeded in VanaOwenStateSpace::PathType");
        for (auto s : scratch)
            dubinsSpace_.freeState(s);
        return {};
    }

    PathType path2;
    double minLength = path.length(), length;
    if (prevMultiplier > 1.)
    {
        double lo = prevMultiplier, hi = radiusMultiplier;
        for (int i = 0; i < 12; ++i)
        {
            const double mid = .5 * (lo + hi);
            if (decoupled(from, to, rho_ * mid, path2, scratch))
            {
                hi = mid;
                if ((length = path2.length()) < minLength)
                {
                    radiusMultiplier = mid;
                    path = path2;
                    minLength = length;
                }
            }
            else
            {
                lo = mid;
            }
        }
    }

    // Local optimization between horizontal and vertical radii
    double step = .1 * radiusMultiplier;
    while (std::abs(step) > tolerance_ * std::max(1., radiusMultiplier))
    {
        const double radiusMultiplier2 = std::max(1., radiusMultiplier + step);
        if (radiusMultiplier2 != radiusMultiplier && decoupled(from, to, rho_ * radiusMultiplier2, path2, scratch) &&
            (length = path2.length()) < minLength)
        {
            radiusMultiplier = radiusMultiplier2;
            path = path2;
            minLength = length;
            step *= 2.;
        }
        else
            step *= -.1;
    }

    for (auto s : scratch)
        dubinsSpace_.freeState(s);
    return path;
}

double VanaOwenStateSpace::distance(const State *state1, const State *state2) const
{
    if (auto path = getPath(state1, state2))
        return path->length();
    return getMaximumExtent();
}

unsigned int VanaOwenStateSpace::validSegmentCount(const State *state1, const State *state2) const
{
    return StateSpace::validSegmentCount(state1, state2);
}

void VanaOwenStateSpace::interpolate(const State *from, const State *to, const double t, State *state) const
{
    if (auto path = getPath(from, to))
        interpolate(from, to, t, *path, state);
    else if (from != state)
        copyState(state, from);
}

void VanaOwenStateSpace::interpolate(const State *from, const State *to, const double t, PathType &path,
                                     State *state) const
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

    auto intermediate = (from == state) ? dubinsSpace_.allocState() : state;
    auto s = state->as<StateType>();
    auto i = intermediate->as<DubinsStateSpace::StateType>();

    // This is exploiting internal properties of compound state spaces like DubinsStateSpace
    // and VanaOwenStateSpace
    dubinsSpace_.interpolate(path.startSZ_, path.pathSZ_, t, intermediate, path.verticalRadius_);
    (*s)[2] = i->getY();
    s->pitch() = i->getYaw();

    if (path.phi_ == 0.)
    {
        if (path.numTurns_ == 0)
        {
            // low altitude path
            dubinsSpace_.interpolate(from, path.pathXY_, t, state, path.horizontalRadius_);
        }
        else
        {
            // high altitude path
            auto lengthSpiral = twopi * path.horizontalRadius_ * path.numTurns_;
            auto lengthPath = path.horizontalRadius_ * path.pathXY_.length();
            auto length = lengthSpiral + lengthPath, dist = t * length;
            if (dist > lengthSpiral)
                dubinsSpace_.interpolate(from, path.pathXY_, (dist - lengthSpiral) / lengthPath, state,
                                         path.horizontalRadius_);
            else
                turn(from, path.horizontalRadius_, dist / path.horizontalRadius_, state);
        }
    }
    else
    {
        // medium altitude path
        auto lengthTurn = std::abs(path.phi_) * path.horizontalRadius_;
        auto lengthPath = path.horizontalRadius_ * path.pathXY_.length();
        auto length = lengthTurn + lengthPath, dist = t * length;
        if (dist > lengthTurn)
        {
            State *s = (state == to) ? dubinsSpace_.allocState() : state;
            turn(from, path.horizontalRadius_, path.phi_, s);
            dubinsSpace_.interpolate(s, path.pathXY_, (dist - lengthTurn) / lengthPath, state, path.horizontalRadius_);
            if (state == to)
                dubinsSpace_.freeState(s);
        }
        else
        {
            auto angle = dist / path.horizontalRadius_;
            if (path.phi_ < 0)
                angle = -angle;
            turn(from, path.horizontalRadius_, angle, state);
        }
    }

    if (from == state)
        dubinsSpace_.freeState(intermediate);
    getSubspace(1)->enforceBounds(state->as<CompoundStateSpace::StateType>()->as<SO2StateSpace::StateType>(1));
}

VanaOwenStateSpace::PathType::~PathType()
{
    static const DubinsStateSpace dubinsStateSpace_;
    dubinsStateSpace_.freeState(startSZ_);
}

VanaOwenStateSpace::PathType::PathType()
{
    static const DubinsStateSpace dubinsStateSpace_;
    startSZ_ = dubinsStateSpace_.allocState()->as<DubinsStateSpace::StateType>();
}

VanaOwenStateSpace::PathType::PathType(const VanaOwenStateSpace::PathType &path)
  : pathXY_(path.pathXY_)
  , pathSZ_(path.pathSZ_)
  , horizontalRadius_(path.horizontalRadius_)
  , verticalRadius_(path.verticalRadius_)
  , deltaZ_(path.deltaZ_)
  , phi_(path.phi_)
  , numTurns_(path.numTurns_)
{
    static const DubinsStateSpace dubinsStateSpace_;
    startSZ_ = dubinsStateSpace_.allocState()->as<DubinsStateSpace::StateType>();
    dubinsStateSpace_.copyState(startSZ_, path.startSZ_);
}

VanaOwenStateSpace::PathType &VanaOwenStateSpace::PathType::operator=(const VanaOwenStateSpace::PathType &path)
{
    static const DubinsStateSpace dubinsStateSpace_;
    pathXY_ = path.pathXY_;
    pathSZ_ = path.pathSZ_;
    horizontalRadius_ = path.horizontalRadius_;
    verticalRadius_ = path.verticalRadius_;
    deltaZ_ = path.deltaZ_;
    phi_ = path.phi_;
    numTurns_ = path.numTurns_;
    dubinsStateSpace_.copyState(startSZ_, path.startSZ_);
    return *this;
}

double VanaOwenStateSpace::PathType::length() const
{
    return verticalRadius_ > 0. ? verticalRadius_ * pathSZ_.length() : horizontalRadius_ * pathXY_.length();
}

VanaOwenStateSpace::PathCategory VanaOwenStateSpace::PathType::category() const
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
    std::ostream &operator<<(std::ostream &os, const VanaOwenStateSpace::PathType &path)
    {
        static const DubinsStateSpace dubinsStateSpace;

        os << "VanaOwenPath[ category = " << (char)path.category() << "\n\tlength = " << path.length()
           << "\n\tXY = " << path.pathXY_ << "\n\tSZ = " << path.pathSZ_ << "\n\trh = " << path.horizontalRadius_
           << "\n\trv = " << path.verticalRadius_ << "\n\tdeltaZ = " << path.deltaZ_ << "\n\tphi = " << path.phi_
           << "\n\tnumTurns = " << path.numTurns_ << "\n\tstartSZ = ";
        dubinsStateSpace.printState(path.startSZ_, os);
        os << "]";
        return os;
    }
}  // namespace ompl::base
