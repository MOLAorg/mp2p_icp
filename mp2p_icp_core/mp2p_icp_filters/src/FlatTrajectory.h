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
 * @file   FlatTrajectory.h
 * @brief  Look-ups by time in a reconstructed IMU trajectory
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */
#pragma once

#include <mola_imu_preintegration/trajectory_from_buffer.h>

#include <algorithm>
#include <utility>
#include <vector>

namespace mp2p_icp_filters::internal
{
/** The points of a trajectory in one array, for the look-ups below. */
class FlatTrajectory
{
   public:
    using Node = std::pair<double, const mola::imu::TrajectoryPoint*>;

    explicit FlatTrajectory(const mola::imu::Trajectory& trajectory)
    {
        nodes_.reserve(trajectory.size());
        for (const auto& [t, point] : trajectory)
        {
            nodes_.emplace_back(t, &point);
        }
    }

    /** The points right before and after a time, or the same one twice for times out of the
     *  trajectory. The latter cannot be empty: it is checked in the caller. */
    [[nodiscard]] std::pair<const Node*, const Node*> beforeAfter(const double t) const
    {
        const Node* const begin = nodes_.data();
        const Node* const end   = begin + nodes_.size();
        const Node* const lower = std::lower_bound(
            begin, end, t, [](const Node& n, const double value) { return n.first < value; });

        if (lower == end)
        {
            // key is larger than all elements
            return {end - 1, end - 1};
        }
        if (lower->first == t)
        {
            // Exact match: before = prev, after = next (clamped)
            const Node* before = lower == begin ? lower : lower - 1;
            const Node* after  = lower + 1 == end ? lower : lower + 1;
            return {before, after};
        }
        if (lower == begin)
        {
            // key is smaller than all elements
            return {lower, lower};
        }
        // General case: key lies between prev(lower) and lower
        return {lower - 1, lower};
    }

   private:
    std::vector<Node> nodes_;
};

}  // namespace mp2p_icp_filters::internal
