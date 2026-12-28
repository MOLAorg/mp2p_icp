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

#include <limits>
#include <vector>

#include "VoxelNumbering.h"

using namespace mp2p_icp_filters;

struct PointCloudToVoxelGridAverage::Impl
{
    /// Finds the voxel of each point, and numbers the voxels by order of first appearance.
    internal::VoxelNumbering numbering;

    /// Per voxel of `numbering`. Holds sums instead of averages during the first pass.
    std::vector<voxel_t> voxels;

    /// Per voxel: squared distance from its average to the closest point so far.
    std::vector<float> closestSqrErr;
};

PointCloudToVoxelGridAverage::PointCloudToVoxelGridAverage() : impl_(mrpt::make_impl<Impl>()) {}

void PointCloudToVoxelGridAverage::setConfiguration(
    const float voxel_size, [[maybe_unused]] bool use_tsl_robin_map)
{
    resolution_ = voxel_size;
    this->clear();
}

void PointCloudToVoxelGridAverage::processPointCloud(
    const mrpt::maps::CPointsMap& p, bool findClosestToAverage)
{
    MRPT_START

    const auto& xs = p.getPointsBufferRef_x();
    const auto& ys = p.getPointsBufferRef_y();
    const auto& zs = p.getPointsBufferRef_z();

    const std::size_t nPts = xs.size();

    auto& voxels        = impl_->voxels;
    auto& closestSqrErr = impl_->closestSqrErr;

    // All memory is allocated before writing any voxel, so that a failure leaves an empty grid:
    voxels.clear();
    impl_->numbering.run(xs.data(), ys.data(), zs.data(), nPts, resolution_);
    closestSqrErr.assign(
        findClosestToAverage ? impl_->numbering.size() : 0, std::numeric_limits<float>::max());
    voxels.assign(impl_->numbering.size(), voxel_t());

    const auto& voxelOfPoint = impl_->numbering.voxelOfPoint();

    // 1st pass: the average of each voxel.
    for (std::size_t i = 0; i < nPts; i++)
    {
        auto& sum = voxels[voxelOfPoint[i]].average;
        sum.x += xs[i];
        sum.y += ys[i];
        sum.z += zs[i];
    }
    for (std::size_t v = 0; v < voxels.size(); v++)
    {
        voxels[v].pointCount = impl_->numbering.pointCount()[v];
        voxels[v].average *= 1.0f / static_cast<float>(voxels[v].pointCount);
    }

    if (!findClosestToAverage)
    {
        return;
    }

    // 2nd pass: the point closest to its voxel average.
    for (std::size_t i = 0; i < nPts; i++)
    {
        auto& voxel  = voxels[voxelOfPoint[i]];
        auto& minErr = closestSqrErr[voxelOfPoint[i]];

        const float sqrErr = mrpt::square(xs[i] - voxel.average.x) +
                             mrpt::square(ys[i] - voxel.average.y) +
                             mrpt::square(zs[i] - voxel.average.z);
        if (sqrErr < minErr)
        {
            minErr                    = sqrErr;
            voxel.closestToAverageIdx = static_cast<uint32_t>(i);
        }
    }

    MRPT_END
}

void PointCloudToVoxelGridAverage::clear()
{
    // Keeps the capacity: it is refilled on every run with a similar number of voxels.
    impl_->voxels.clear();
}

void PointCloudToVoxelGridAverage::visit_voxels(
    const std::function<void(const indices_t idx, const voxel_t& vxl)>& userCode) const
{
    for (std::size_t v = 0; v < impl_->voxels.size(); v++)
    {
        const auto& k = impl_->numbering.keys()[v];
        userCode(indices_t(k.x, k.y, k.z), impl_->voxels[v]);
    }
}

std::size_t PointCloudToVoxelGridAverage::size() const { return impl_->voxels.size(); }
