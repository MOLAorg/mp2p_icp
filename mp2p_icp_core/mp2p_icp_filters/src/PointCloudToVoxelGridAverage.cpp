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
 * @file   PointCloudToVoxelGridAverage.cpp
 * @brief  Voxel grid that summarizes each voxel without keeping its points.
 * @author Jose Luis Blanco Claraco
 * @date   Sep 22, 2026
 */

#include <mp2p_icp_filters/PointCloudToVoxelGridAverage.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/round.h>

// Used in the PIMP:
#include <tsl/robin_map.h>

#include <limits>
#include <map>

#include "VoxelNumbering.h"

using namespace mp2p_icp_filters;

namespace
{
/** Running sums of one voxel, plus the best candidate found so far by the
 *  second pass. Kept in a flat vector, indexed by the slot the hash map assigns
 *  to the voxel key.
 */
struct alignas(32) Accumulator
{
    float sumX = 0, sumY = 0, sumZ = 0;
    float bestSqrErr = std::numeric_limits<float>::max();

    uint32_t bestIdx = 0;
    uint32_t count   = 0;
};
}  // namespace

struct PointCloudToVoxelGridAverage::Impl
{
    /// Voxel key -> slot within `accumulators`.
    tsl::robin_map<indices_t, uint32_t, IndicesHash> slot_of_voxel;
    std::map<indices_t, uint32_t, IndicesHash>       slot_of_voxel_std_map;

    std::vector<Accumulator> accumulators;

    /// Finds the voxel of each point with one hash per point. The hash map above
    /// then gets each voxel once, in order of first appearance, which leaves it
    /// in the very same state (and iteration order) as one look-up per point.
    internal::VoxelNumbering numbering;

    /// Slot, within `accumulators`, of each voxel of `numbering`.
    std::vector<uint32_t> slot_of_number;
};

PointCloudToVoxelGridAverage::PointCloudToVoxelGridAverage() : impl_(mrpt::make_impl<Impl>()) {}

void PointCloudToVoxelGridAverage::setConfiguration(const float voxel_size, bool use_tsl_robin_map)
{
    MRPT_START

    resolution_        = voxel_size;
    use_tsl_robin_map_ = use_tsl_robin_map;

    this->clear();

    MRPT_END
}

void PointCloudToVoxelGridAverage::processPointCloud(
    const mrpt::maps::CPointsMap& p, bool findClosestToAverage)
{
    MRPT_START

    const auto& xs = p.getPointsBufferRef_x();
    const auto& ys = p.getPointsBufferRef_y();
    const auto& zs = p.getPointsBufferRef_z();

    const std::size_t nPts = xs.size();

    auto& accum = impl_->accumulators;
    auto& slots = impl_->slot_of_number;

    impl_->numbering.run(xs.data(), ys.data(), zs.data(), nPts, resolution_);
    const auto& voxelOfPoint = impl_->numbering.voxelOfPoint();

    const auto registerVoxels = [&](auto& voxels)
    {
        slots.clear();
        slots.reserve(impl_->numbering.size());
        for (const auto& k : impl_->numbering.keys())
        {
            // The mapped value is the slot this voxel takes if it is new:
            const auto [it, inserted] =
                voxels.try_emplace(indices_t(k.x, k.y, k.z), static_cast<uint32_t>(accum.size()));
            if (inserted)
            {
                accum.emplace_back();
            }
            slots.push_back(it->second);
        }
    };

    if (use_tsl_robin_map_)
    {
        registerVoxels(impl_->slot_of_voxel);
    }
    else
    {
        registerVoxels(impl_->slot_of_voxel_std_map);
    }

    // 1st pass: accumulate the sums of each voxel.
    for (std::size_t i = 0; i < nPts; i++)
    {
        auto& a = accum[slots[voxelOfPoint[i]]];

        a.sumX += xs[i];
        a.sumY += ys[i];
        a.sumZ += zs[i];
        a.count++;
    }

    // Turn the sums into averages:
    for (auto& a : accum)
    {
        const float inv_n = 1.0f / static_cast<float>(a.count);
        a.sumX *= inv_n;
        a.sumY *= inv_n;
        a.sumZ *= inv_n;
    }

    if (!findClosestToAverage)
    {
        return;
    }

    // 2nd pass: the point closest to its voxel average.
    for (std::size_t i = 0; i < nPts; i++)
    {
        auto& a = accum[slots[voxelOfPoint[i]]];

        const float sqrErr = mrpt::square(xs[i] - a.sumX) + mrpt::square(ys[i] - a.sumY) +
                             mrpt::square(zs[i] - a.sumZ);

        if (sqrErr < a.bestSqrErr)
        {
            a.bestSqrErr = sqrErr;
            a.bestIdx    = static_cast<uint32_t>(i);
        }
    }

    MRPT_END
}

void PointCloudToVoxelGridAverage::clear()
{
    if (use_tsl_robin_map_)
    {
        // Low min_load_factor lets clear() shrink the bucket array, freeing
        // peak memory rather than retaining it across filter invocations.
        impl_->slot_of_voxel.min_load_factor(0.01f);
        impl_->slot_of_voxel.clear();
    }
    else
    {
        impl_->slot_of_voxel_std_map.clear();
    }

    // Keep its capacity: it is refilled on every run with a similar number of
    // entries.
    impl_->accumulators.clear();
}

void PointCloudToVoxelGridAverage::visit_voxels(
    const std::function<void(const indices_t idx, const voxel_t& vxl)>& userCode) const
{
    auto visit = [&](const auto& voxels)
    {
        for (const auto& [idx, slot] : voxels)
        {
            const auto& a = impl_->accumulators[slot];

            voxel_t v;
            v.average             = {a.sumX, a.sumY, a.sumZ};
            v.closestToAverageIdx = a.bestIdx;
            v.pointCount          = a.count;

            userCode(idx, v);
        }
    };

    if (use_tsl_robin_map_)
    {
        visit(impl_->slot_of_voxel);
    }
    else
    {
        visit(impl_->slot_of_voxel_std_map);
    }
}

std::size_t PointCloudToVoxelGridAverage::size() const
{
    return use_tsl_robin_map_ ? impl_->slot_of_voxel.size() : impl_->slot_of_voxel_std_map.size();
}
