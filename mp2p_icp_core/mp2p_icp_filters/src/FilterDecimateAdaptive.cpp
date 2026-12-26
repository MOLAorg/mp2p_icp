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
 * @file   FilterDecimateAdaptive.cpp
 * @brief  An adaptive sampler of pointclouds
 * @author Jose Luis Blanco Claraco
 * @date   Nov 24, 2023
 */

#include <mp2p_icp/pointcloud_field_utils.h>
#include <mp2p_icp_filters/FilterDecimateAdaptive.h>
#include <mp2p_icp_filters/GetOrCreatePointLayer.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/round.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/version.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "VoxelNumbering.h"
#include "append_points.h"

IMPLEMENTS_MRPT_OBJECT(FilterDecimateAdaptive, mp2p_icp_filters::FilterBase, mp2p_icp_filters)

using namespace mp2p_icp_filters;

namespace
{
/** Which point of a voxel the rotating rule takes.
 *
 * Derived from the voxel's own integer coordinates, so neighboring voxels take
 * different offsets while the answer stays independent of traversal order,
 * thread count and map type.
 */
uint32_t rotatingVoxelOffset(const internal::VoxelNumbering::Key& idx, size_t n)
{
    const int64_t s =
        static_cast<int64_t>(idx.x) + static_cast<int64_t>(idx.y) + static_cast<int64_t>(idx.z);
    const int64_t m = static_cast<int64_t>(n);
    return static_cast<uint32_t>(((s % m) + m) % m);
}
}  // namespace

void FilterDecimateAdaptive::OutputTarget::load_from_yaml(
    const mrpt::containers::yaml& c, FilterDecimateAdaptive& parent)
{
    MCP_LOAD_REQ(c, output_pointcloud_layer);
    DECLARE_PARAMETER_IN_REQ(c, desired_output_point_count, parent);
    DECLARE_PARAMETER_IN_OPT(c, maximum_voxel_stride, parent);
}

void FilterDecimateAdaptive::Parameters::load_from_yaml(
    const mrpt::containers::yaml& c, FilterDecimateAdaptive& parent)
{
    MCP_LOAD_REQ(c, input_pointcloud_layer);

    outputs.clear();

    if (c.has("outputs"))
    {
        ASSERTMSG_(
            !c.has("output_pointcloud_layer") && !c.has("desired_output_point_count"),
            "Use either the 'outputs' sequence, or the single-output keys "
            "'output_pointcloud_layer'/'desired_output_point_count', but not both.");

        auto cfgOutputs = c["outputs"];
        ASSERTMSG_(cfgOutputs.isSequence(), "'outputs' must be a YAML sequence.");
        ASSERTMSG_(!cfgOutputs.asSequence().empty(), "'outputs' cannot be an empty sequence.");

        // Sized up front, never grown: declaring a dynamic parameter stores a
        // pointer to the target field, which a reallocation would dangle.
        outputs.resize(cfgOutputs.asSequence().size());

        size_t idx = 0;
        for (const auto& entry : cfgOutputs.asSequence())
        {
            outputs.at(idx++).load_from_yaml(entry, parent);
        }
    }
    else
    {
        outputs.resize(1);
        outputs.front().load_from_yaml(c, parent);
    }

    DECLARE_PARAMETER_IN_OPT(c, voxel_size, parent);
    MCP_LOAD_OPT(c, minimum_input_points_per_voxel);
    MCP_LOAD_OPT(c, parallelization_grain_size);
    MCP_LOAD_OPT(c, decimate_method);
}

struct FilterDecimateAdaptive::Impl
{
    internal::VoxelNumbering numbering;

    /// Points of each voxel. Only filled if some output needs more than the first one.
    std::vector<uint32_t> offsets;
    std::vector<uint32_t> indices;
};

FilterDecimateAdaptive::FilterDecimateAdaptive() : impl_(mrpt::make_impl<Impl>())
{
    mrpt::system::COutputLogger::setLoggerName("FilterDecimateAdaptive");
}

void FilterDecimateAdaptive::initialize_filter(const mrpt::containers::yaml& c)
{
    MRPT_START

    MRPT_LOG_DEBUG_STREAM("Loading these params:\n" << c);
    params.load_from_yaml(c, *this);

    MRPT_END
}

void FilterDecimateAdaptive::filter(mp2p_icp::metric_map_t& inOut) const
{
    MRPT_START

    checkAllParametersAreRealized();

    // sanity checks:
    ASSERT_(!params.outputs.empty());
    for (const auto& o : params.outputs)
    {
        ASSERT_GT_(o.desired_output_point_count, 0);
    }
    ASSERT_GT_(params.voxel_size, 0);

    // In:
    ASSERTMSG_(
        inOut.layers.count(params.input_pointcloud_layer) != 0,
        mrpt::format(
            "Input point cloud layer '%s' was not found.", params.input_pointcloud_layer.c_str()));

    auto pcPtr = mp2p_icp::MapToPointsMap(*inOut.layers.at(params.input_pointcloud_layer));
    if (!pcPtr)
    {
        THROW_EXCEPTION_FMT(
            "Layer '%s' must be of point cloud type.", params.input_pointcloud_layer.c_str());
    }

    const auto& pc = *pcPtr;

    const auto& _ = params;  // shortcut

    struct DataPerVoxel
    {
        uint32_t id         = 0;  //!< its number in the VoxelNumbering
        uint32_t pointCount = 0;
        uint32_t nextIdx    = 0;
        bool     exhausted  = false;

        /// Where to start taking points from within the voxel (!=0 only for
        /// DecimateMethod::RandomPoint and DecimateMethod::RotatingIndex).
        uint32_t startOffset = 0;

        /// Representative of the whole voxel, precomputed once since it does
        /// not depend on the output target. Only for the two average-based
        /// decimation methods: the input point closest to `average`. For
        /// VoxelAverage, only its per-point fields are used.
        uint32_t              representativeIdx = 0;
        mrpt::math::TPoint3Df average           = {0, 0, 0};
    };

    // Parse input cloud through subsampling. Voxels come numbered by their
    // first input point, which is the canonical order the resampling below
    // walks them in: it does not depend on any hash table.
    auto& numbering = impl_->numbering;
    numbering.run(
        pc.getPointsBufferRef_x().data(), pc.getPointsBufferRef_y().data(),
        pc.getPointsBufferRef_z().data(), pc.size(), params.voxel_size);

    const std::size_t nTotalVoxels = numbering.size();

    // A list of all "valid" voxels:
    std::vector<DataPerVoxel> voxels;
    voxels.reserve(nTotalVoxels);
    for (std::size_t i = 0; i < nTotalVoxels; i++)
    {
        const uint32_t count = numbering.pointCount()[i];
        if (count < _.minimum_input_points_per_voxel)
        {
            continue;
        }
        auto& v      = voxels.emplace_back();
        v.id         = static_cast<uint32_t>(i);
        v.pointCount = count;
    }

    // The k-th point of a voxel. Only the first one is known beforehand:
    bool       pointsListed = false;
    const auto pointOfVoxel = [&](const DataPerVoxel& v, uint32_t k) -> uint32_t
    {
        if (k == 0)
        {
            return numbering.firstPoint()[v.id];
        }
        if (!pointsListed)
        {
            numbering.listPoints(impl_->offsets, impl_->indices);
            pointsListed = true;
        }
        return impl_->indices[impl_->offsets[v.id] + k];
    };

    const size_t nVoxels = voxels.size();

    // Precompute, once for all output targets, whatever the selected
    // decimation method needs per voxel:
    // ----------------------------------------------------------------
    const bool usesAverage = _.decimate_method == DecimateMethod::ClosestToAverage ||
                             _.decimate_method == DecimateMethod::VoxelAverage;

    if (_.decimate_method == DecimateMethod::RandomPoint)
    {
        auto rng = mrpt::random::CRandomGenerator();

        for (auto& v : voxels)
        {
            v.startOffset = static_cast<uint32_t>(rng.drawUniform64bit() % v.pointCount);
        }
    }
    else if (_.decimate_method == DecimateMethod::RotatingIndex)
    {
        for (auto& v : voxels)
        {
            v.startOffset = rotatingVoxelOffset(numbering.keys()[v.id], v.pointCount);
        }
    }
    else if (usesAverage)
    {
        const auto& xs = pc.getPointsBufferRef_x();
        const auto& ys = pc.getPointsBufferRef_y();
        const auto& zs = pc.getPointsBufferRef_z();

        for (auto& v : voxels)
        {
            const float inv_n = 1.0f / static_cast<float>(v.pointCount);

            auto mean = mrpt::math::TPoint3Df(0, 0, 0);
            for (uint32_t i = 0; i < v.pointCount; i++)
            {
                const auto ptIdx = pointOfVoxel(v, i);
                mean.x += xs[ptIdx];
                mean.y += ys[ptIdx];
                mean.z += zs[ptIdx];
            }
            mean *= inv_n;
            v.average = mean;

            // Also needed for VoxelAverage: the per-point fields (intensity,
            // color, ...) of this point are the ones carried over.
            std::optional<float> minSqrErr;
            for (uint32_t i = 0; i < v.pointCount; i++)
            {
                const auto  ptIdx  = pointOfVoxel(v, i);
                const float sqrErr = mrpt::square(xs[ptIdx] - mean.x) +
                                     mrpt::square(ys[ptIdx] - mean.y) +
                                     mrpt::square(zs[ptIdx] - mean.z);

                if (!minSqrErr.has_value() || sqrErr < *minSqrErr)
                {
                    minSqrErr           = sqrErr;
                    v.representativeIdx = ptIdx;
                }
            }
        }
    }

    // Perform resampling:
    // -------------------
    // Note that all requested output layers are sampled from this same, single
    // voxelization pass above (the dominant cost), each one walking the voxel
    // list independently with its own stride.
    constexpr int FRACTIONARY_BIT_COUNT = 12;

    if (nVoxels == 0)
    {
        MRPT_LOG_WARN("FilterDecimateAdaptive: No occupied voxels. Outputs will be empty.");
    }

    for (const auto& target : _.outputs)
    {
        // Bound the sampling ratio, if asked to: the absolute count then acts
        // as a floor, so this can only add coverage, never remove it.
        uint32_t pointCountTarget = target.desired_output_point_count;
        if (target.maximum_voxel_stride > 0)
        {
            // The input is the hard ceiling: no method can emit more points
            // than it was given. Clamping there also keeps an arbitrarily
            // small stride from overflowing the conversion below. Strides
            // under 1 are legitimate for the methods that can take several
            // points out of one voxel, so they are not rejected.
            const double cap = static_cast<double>(
                std::min<std::size_t>(pc.size(), std::numeric_limits<uint32_t>::max()));
            const double wanted =
                std::ceil(static_cast<double>(nVoxels) / target.maximum_voxel_stride);

            pointCountTarget =
                std::max(pointCountTarget, static_cast<uint32_t>(std::min(wanted, cap)));
        }

        // Create if new: Append to existing layer, if already existed.
        mrpt::maps::CPointsMap::Ptr outPc = GetOrCreatePointLayer(
            inOut, target.output_pointcloud_layer,
            /*do not allow empty*/
            false,
            /* create cloud of the same type */
            pcPtr->GetRuntimeClass()->className);

        const size_t sizeBefore = outPc->size();

        outPc->reserve(sizeBefore + pointCountTarget);
        outPc->registerPointFieldsFrom(pc);

        if (nVoxels == 0)
        {
            continue;  // Avoid division by zero below; layer is left as created.
        }

        mrpt::maps::CPointsMap::InsertCtx ctx = outPc->prepareForInsertPointsFrom(pc);
        mp2p_icp::warn_on_field_padding_mismatch(pc, *outPc, *this);

        // Each output starts its own walk over the shared voxel list:
        for (auto& v : voxels)
        {
            v.nextIdx   = 0;
            v.exhausted = false;
        }

        float voxelIdxIncrement = 1.0f;
        if (nVoxels > pointCountTarget)
        {
            voxelIdxIncrement = static_cast<float>(nVoxels) / static_cast<float>(pointCountTarget);
        }

        const auto voxelIdxIncrement_frac =
            static_cast<std::size_t>(voxelIdxIncrement * (1 << FRACTIONARY_BIT_COUNT));

        bool anyInsertInTheRound = false;

        // The points to copy to the output, once all are known:
        std::vector<uint32_t> selected;
        selected.reserve(std::min<size_t>(pointCountTarget, pc.size()));

        // For DecimateMethod::VoxelAverage only: their new coordinates.
        std::vector<mrpt::math::TPoint3Df> averages;

        std::size_t i_frac = 0;
        while (selected.size() < pointCountTarget)
        {
            std::size_t i = i_frac >> FRACTIONARY_BIT_COUNT;

            if (i >= nVoxels)
            {
                i_frac = i_frac % (nVoxels << FRACTIONARY_BIT_COUNT);
                i      = i_frac >> FRACTIONARY_BIT_COUNT;

                if (!anyInsertInTheRound)
                {
                    // This means there is no more points and we must end
                    // despite we didn't reached the user's desired number of
                    // points:
                    break;
                }

                anyInsertInTheRound = false;
            }

            auto& ith = voxels[i];
            if (!ith.exhausted)
            {
                if (usesAverage)
                {
                    // These two methods summarize the whole voxel, so each one
                    // can only ever emit one point:
                    selected.push_back(ith.representativeIdx);
                    if (_.decimate_method == DecimateMethod::VoxelAverage)
                    {
                        averages.push_back(ith.average);
                    }
                    ith.exhausted = true;
                }
                else
                {
                    // Take successive points out of the voxel, starting at
                    // startOffset (0 unless picking at random):
                    const uint32_t k = (ith.startOffset + ith.nextIdx++) % ith.pointCount;

                    selected.push_back(pointOfVoxel(ith, k));

                    if (ith.nextIdx >= ith.pointCount)
                    {
                        ith.exhausted = true;
                    }
                }
                anyInsertInTheRound = true;
            }

            i_frac += voxelIdxIncrement_frac;
        }

        internal::appendPoints(*outPc, ctx, selected);
        for (size_t j = 0; j < averages.size(); j++)
        {
            outPc->setPointFast(sizeBefore + j, averages[j].x, averages[j].y, averages[j].z);
        }

        // A stride above 1 means the budget is binding: only one in
        // `voxelIdxIncrement` occupied cells is ever visited, so coverage is a
        // stride-shaped subsample of the scene rather than the whole of it.
        // Reported so a configuration can be checked against its input instead
        // of assumed.
        MRPT_LOG_DEBUG_FMT(
            "output '%s': nVoxels=%zu budget=%u stride=%.2f emitted=%zu",
            target.output_pointcloud_layer.c_str(), nVoxels, pointCountTarget, voxelIdxIncrement,
            outPc->size() - sizeBefore);
    }

    MRPT_LOG_DEBUG_STREAM("used voxels=" << nTotalVoxels);

    MRPT_END
}
