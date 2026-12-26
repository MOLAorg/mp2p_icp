/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 A repertory of multi primitive-to-primitive (MP2P) ICP algorithms
 and map building tools. mp2p_icp is part of MOLA.

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: BSD-3-Clause
*/

/**
 * @file   test-mp2p_deskew_trajectory_lookup.cpp
 * @brief  FlatTrajectory::beforeAfter() against the definition of its result.
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mrpt/core/exceptions.h>

#include <cmath>
#include <iostream>
#include <iterator>
#include <optional>
#include <random>

// Private header of the library:
#include "../mp2p_icp_filters/src/FlatTrajectory.h"

namespace
{
using mola::imu::Trajectory;
using mp2p_icp_filters::internal::FlatTrajectory;

/** The last point before a time, and the first one after it, walking the whole trajectory. If one
 * of them does not exist: the point at that very time, if any, or else the other one. */
std::pair<double, double> expectedTimes(const Trajectory& tr, double t)
{
    std::optional<double> before;
    std::optional<double> after;
    for (const auto& [time, point] : tr)
    {
        if (time < t)
        {
            before = time;
        }
        if (time > t && !after)
        {
            after = time;
        }
    }
    const bool isExact = tr.count(t) != 0;
    if (!before)
    {
        before = isExact ? t : *after;
    }
    if (!after)
    {
        after = isExact ? t : *before;
    }
    return {*before, *after};
}

void check(const Trajectory& tr, double t)
{
    const FlatTrajectory flat(tr);
    const auto [before, after]   = flat.beforeAfter(t);
    const auto [tBefore, tAfter] = expectedTimes(tr, t);
    ASSERT_EQUAL_(before->first, tBefore);
    ASSERT_EQUAL_(after->first, tAfter);
    // And they are the points of the trajectory itself:
    ASSERT_(before->second == &tr.at(tBefore));
    ASSERT_(after->second == &tr.at(tAfter));
}
}  // namespace

int main()
{
    try
    {
        std::mt19937                           rng(5);
        std::uniform_real_distribution<double> dist(-0.1, 0.1);

        for (const int size : {1, 2, 3, 10, 101})
        {
            Trajectory tr;
            while (tr.size() < static_cast<std::size_t>(size))
            {
                tr[dist(rng)];
            }

            // Times of its points, and right next to them:
            for (const auto& [t, point] : tr)
            {
                check(tr, t);
                check(tr, std::nextafter(t, -1.0));
                check(tr, std::nextafter(t, 1.0));
            }
            // Others, also out of the trajectory:
            check(tr, -1.0);
            check(tr, 1.0);
            for (int i = 0; i < 300; i++)
            {
                check(tr, 1.2 * dist(rng));
            }
        }
        std::cout << "Test successful.\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
