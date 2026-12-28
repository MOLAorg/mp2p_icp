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
 * @file   FilterDecimateVoxels.cpp
 * @brief  Builds a new layer with a decimated version of an input layer.
 * @author Jose Luis Blanco Claraco
 * @date   Sep 10, 2021
 */

#include <mp2p_icp/pointcloud_field_utils.h>
#include <mp2p_icp/pointcloud_sanity_check.h>
#include <mp2p_icp_filters/FilterDecimateVoxels.h>
#include <mp2p_icp_filters/GetOrCreatePointLayer.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/math/ops_containers.h>  // dotProduct
#include <mrpt/random/RandomGenerators.h>

#include <algorithm>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <vector>

#include "append_points.h"

IMPLEMENTS_MRPT_OBJECT(FilterDecimateVoxels, mp2p_icp_filters::FilterBase, mp2p_icp_filters)

using namespace mp2p_icp_filters;

namespace
{
// Inserts point `srcIdx` with all its fields, then overrides its coordinates.
// Synthesized points (averages, flattened) must still go through
// insertPointFrom(), or the registered per-point fields fall out of sync with x/y/z.
void insertPointWithXYZ(
    mrpt::maps::CPointsMap& out, size_t srcIdx, const mrpt::maps::CPointsMap::InsertCtx& ctx,
    float x, float y, float z)
{
    out.insertPointFrom(srcIdx, ctx);
    out.setPointFast(out.size() - 1, x, y, z);
}
}  // namespace

void FilterDecimateVoxels::Parameters::load_from_yaml(
    const mrpt::containers::yaml& c, FilterDecimateVoxels& parent)
{
    ASSERTMSG_(
        c.has("input_pointcloud_layer"),
        "YAML configuration must have an entry `input_pointcloud_layer` with a "
        "scalar or sequence.");

    input_pointcloud_layer.clear();

    auto cfgIn = c["input_pointcloud_layer"];
    if (cfgIn.isScalar())
    {
        input_pointcloud_layer.push_back(cfgIn.as<std::string>());
    }
    else
    {
        ASSERTMSG_(
            cfgIn.isSequence(),
            "YAML configuration must have an entry `input_pointcloud_layer` "
            "with a scalar or sequence.");

        for (const auto& s : cfgIn.asSequence())
        {
            input_pointcloud_layer.push_back(s.as<std::string>());
        }
    }
    ASSERT_(!input_pointcloud_layer.empty());

    MCP_LOAD_OPT(c, error_on_missing_input_layer);
    MCP_LOAD_REQ(c, decimate_method);

    MCP_LOAD_REQ(c, output_pointcloud_layer);
    MCP_LOAD_OPT(c, minimum_input_points_to_filter);
    MCP_LOAD_OPT(c, minimum_points_per_voxel);

    DECLARE_PARAMETER_IN_REQ(c, voxel_filter_resolution, parent);
    MCP_LOAD_OPT(c, use_tsl_robin_map);

    if (c.has("flatten_to"))
    {
        flatten_to = c["flatten_to"].as<double>();
    }
}

FilterDecimateVoxels::FilterDecimateVoxels()
{
    mrpt::system::COutputLogger::setLoggerName("FilterDecimateVoxels");
}

void FilterDecimateVoxels::initialize_filter(const mrpt::containers::yaml& c)
{
    MRPT_START

    MRPT_LOG_DEBUG_STREAM("Loading these params:\n" << c);
    params.load_from_yaml(c, *this);

    // Create only the grid flavor this decimation method needs:
    filter_grid_.reset();
    filter_grid_single_.reset();
    filter_grid_average_.reset();

    if (useSingleGrid())
    {
        filter_grid_single_.emplace();
    }
    else if (useAverageGrid())
    {
        filter_grid_average_.emplace();
    }
    else
    {
        filter_grid_.emplace();
    }

    MRPT_END
}

void FilterDecimateVoxels::filter(mp2p_icp::metric_map_t& inOut) const
{
    MRPT_START

    checkAllParametersAreRealized();

    // In:
    std::vector<mrpt::maps::CPointsMap*> pcPtrs;
    size_t                               reserveSize = 0;
    for (const auto& inputLayer : params.input_pointcloud_layer)
    {
        if (auto itLy = inOut.layers.find(inputLayer); itLy != inOut.layers.end())
        {
            auto pcPtr = mp2p_icp::MapToPointsMap(*itLy->second);
            if (!pcPtr)
            {
                THROW_EXCEPTION_FMT("Layer '%s' must be of point cloud type.", inputLayer.c_str());
            }

            pcPtrs.push_back(pcPtr);
            reserveSize += pcPtr->size() / 10;  // heuristic
        }
        else
        {
            // Input layer doesn't exist:
            if (params.error_on_missing_input_layer)
            {
                THROW_EXCEPTION_FMT("Input layer '%s' not found on input map.", inputLayer.c_str());
            }

            // Silently return with an unmodified output layer "outPc"
            continue;
        }
    }

    ASSERT_(!pcPtrs.empty());

    // Out:
    ASSERT_(!params.output_pointcloud_layer.empty());

    // Create if new: Append to existing layer, if already existed.
    mrpt::maps::CPointsMap::Ptr outPc = GetOrCreatePointLayer(
        inOut, params.output_pointcloud_layer,
        /*do not allow empty*/
        false,
        /* create cloud of the same type */
        pcPtrs.at(0)->GetRuntimeClass()->className);

    outPc->reserve(outPc->size() + reserveSize);

    // A copy of the output layer before adding any point, only if needed:
    mrpt::maps::CPointsMap::Ptr originalOfOutput;

    // Skip filtering for layers with less than
    // "minimum_input_points_to_filter":
    if (params.minimum_input_points_to_filter > 0)
    {
        // The number of points before adding any, since the output may be one of the inputs:
        std::vector<size_t> inputSizes;
        for (const auto* pc : pcPtrs)
        {
            inputSizes.push_back(pc->size());
        }

        // An input to be decimated that is the output too must be taken as it is now, without the
        // points of the other inputs that are added to it below:
        const auto isSmall = [&](size_t n) { return n <= params.minimum_input_points_to_filter; };
        if (std::any_of(inputSizes.begin(), inputSizes.end(), isSmall))
        {
            for (size_t mapIdx = 0; mapIdx < pcPtrs.size(); mapIdx++)
            {
                if (pcPtrs[mapIdx] != outPc.get() || isSmall(inputSizes[mapIdx]))
                {
                    continue;
                }
                if (!originalOfOutput)  // The same input may be given more than once
                {
                    originalOfOutput = std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(
                        outPc->duplicateGetSmartPtr());
                }
                pcPtrs[mapIdx] = originalOfOutput.get();
            }
        }

        std::vector<size_t> idxsToRemove;
        for (size_t mapIdx = 0; mapIdx < pcPtrs.size(); mapIdx++)
        {
            if (!isSmall(inputSizes[mapIdx]))
            {  // just proceed as standard with this large map:
                continue;
            }
            // Remove this one from the list of maps to filter,
            // and just add all points:
            idxsToRemove.push_back(mapIdx);

            const auto& xs = pcPtrs[mapIdx]->getPointsBufferRef_x();
            const auto& ys = pcPtrs[mapIdx]->getPointsBufferRef_y();

            outPc->registerPointFieldsFrom(*pcPtrs[mapIdx]);
            mrpt::maps::CPointsMap::InsertCtx ctxOut =
                outPc->prepareForInsertPointsFrom(*pcPtrs[mapIdx]);
            mp2p_icp::warn_on_field_padding_mismatch(*pcPtrs[mapIdx], *outPc, *this);

            for (size_t i = 0; i < inputSizes[mapIdx]; i++)
            {
                if (params.flatten_to.has_value())
                {
                    insertPointWithXYZ(
                        *outPc, i, ctxOut, xs[i], ys[i], static_cast<float>(*params.flatten_to));
                }
                else
                {
                    outPc->insertPointFrom(i, ctxOut);
                }
            }
        }
        for (auto it = idxsToRemove.rbegin(); it != idxsToRemove.rend(); ++it)
        {
            pcPtrs.erase(
                pcPtrs.begin() + static_cast<std::vector<std::size_t>::difference_type>(*it));
        }

    }  // end handle special case minimum_input_points_to_filter

    // Do filter:
    size_t nonEmptyVoxels = 0;

    if (useSingleGrid())
    {
        ASSERTMSG_(
            filter_grid_single_.has_value(),
            "Has you called initialize() after updating/loading parameters?");

        auto& grid = filter_grid_single_.value();
        grid.setConfiguration(params.voxel_filter_resolution, params.use_tsl_robin_map);
        grid.clear();

        // 1st) go thru all the input layers:
        for (const auto& pcPtr : pcPtrs)
        {
            const auto& pc = *pcPtr;
            grid.processPointCloud(pc);

            const bool sanityPassed = mp2p_icp::pointcloud_sanity_check(pc);
            ASSERT_(sanityPassed);
        }

        // 2nd) collect grid results:
        std::set<PointCloudToVoxelGridSingle::indices_t, PointCloudToVoxelGridSingle::IndicesHash>
            flattenUsedBins;

        // Register the fields of all the inputs before preparing the insertion of points from any
        // of them, or those inserted before a new field appears would lack it:
        for (const auto* pcPtr : pcPtrs)
        {
            if (!pcPtr->empty())
            {
                outPc->registerPointFieldsFrom(*pcPtr);
            }
        }
        std::map<const mrpt::maps::CPointsMap*, mrpt::maps::CPointsMap::InsertCtx> ctxs;
        for (const auto* pcPtr : pcPtrs)
        {
            ctxs[pcPtr] = outPc->prepareForInsertPointsFrom(*pcPtr);
        }

        grid.visit_voxels(
            [&](const PointCloudToVoxelGridSingle::indices_t& idx,
                const PointCloudToVoxelGridSingle::voxel_t&   vxl)
            {
                if (vxl.pointCount == 0)
                {
                    return;
                }

                nonEmptyVoxels++;

                if (params.flatten_to.has_value())
                {
                    const PointCloudToVoxelGridSingle::indices_t flattenIdx = {idx.cx_, idx.cy_, 0};

                    // first time?
                    if (flattenUsedBins.count(flattenIdx) != 0)
                    {
                        return;  // nope. Skip this point.
                    }

                    // First time we see this (x,y) cell:
                    flattenUsedBins.insert(flattenIdx);

                    const auto* pc = grid.sourceCloud(vxl.sourceIdx);

                    outPc->insertPointFrom(vxl.pointIdx, ctxs.at(pc));
                    // Actual flatten in "z":
                    outPc->getPointsBufferRef_float_field("z")->back() =
                        static_cast<float>(*params.flatten_to);
                }
                else
                {
                    const auto* pc = grid.sourceCloud(vxl.sourceIdx);

                    outPc->insertPointFrom(vxl.pointIdx, ctxs.at(pc));
                }
            });
    }
    else if (useAverageGrid() && !pcPtrs.empty())
    {
        ASSERTMSG_(
            pcPtrs.size() == 1, mrpt::format(
                                    "Only one input layer allowed when requiring the non-single "
                                    "decimating grid, found %zu",
                                    pcPtrs.size()));

        const auto& pc = *pcPtrs.at(0);

        ASSERTMSG_(
            filter_grid_average_.has_value(),
            "Has you called initialize() after updating/loading parameters?");

        const bool keepClosestPoint = params.decimate_method == DecimateMethod::ClosestToAverage;

        auto& grid = filter_grid_average_.value();
        grid.setConfiguration(params.voxel_filter_resolution, params.use_tsl_robin_map);
        grid.clear();

        // The point closest to the average is also needed for VoxelAverage:
        // its per-point fields (intensity, color, ...) are the ones carried over.
        grid.processPointCloud(pc, /*findClosestToAverage=*/true);

        std::set<PointCloudToVoxelGridAverage::indices_t, PointCloudToVoxelGridAverage::IndicesHash>
            flattenUsedBins;

        outPc->registerPointFieldsFrom(pc);
        auto ctx = outPc->prepareForInsertPointsFrom(pc);

        // The points to copy to the output, once all are known:
        std::vector<uint32_t> selected;

        grid.visit_voxels(
            [&](const PointCloudToVoxelGridAverage::indices_t& idx,
                const PointCloudToVoxelGridAverage::voxel_t&   vxl)
            {
                if (vxl.pointCount < params.minimum_points_per_voxel)
                {
                    return;
                }

                nonEmptyVoxels++;

                if (params.flatten_to.has_value())
                {
                    const PointCloudToVoxelGridAverage::indices_t flattenIdx = {
                        idx.cx_, idx.cy_, 0};

                    // first time?
                    if (flattenUsedBins.count(flattenIdx) != 0)
                    {
                        return;  // nope. Skip this point.
                    }

                    // First time we see this (x,y) cell:
                    flattenUsedBins.insert(flattenIdx);

                    const auto pt = keepClosestPoint
                                        ? mrpt::math::TPoint3Df(
                                              pc.getPointsBufferRef_x()[vxl.closestToAverageIdx],
                                              pc.getPointsBufferRef_y()[vxl.closestToAverageIdx],
                                              pc.getPointsBufferRef_z()[vxl.closestToAverageIdx])
                                        : vxl.average;

                    insertPointWithXYZ(
                        *outPc, vxl.closestToAverageIdx, ctx, pt.x, pt.y,
                        static_cast<float>(*params.flatten_to));
                }
                else if (keepClosestPoint)
                {
                    selected.push_back(vxl.closestToAverageIdx);
                }
                else
                {
                    insertPointWithXYZ(
                        *outPc, vxl.closestToAverageIdx, ctx, vxl.average.x, vxl.average.y,
                        vxl.average.z);
                }
            });
        internal::appendPoints(*outPc, ctx, selected);
    }
    else if (!pcPtrs.empty())
    {
        ASSERTMSG_(
            pcPtrs.size() == 1, mrpt::format(
                                    "Only one input layer allowed when requiring the non-single "
                                    "decimating grid, found %zu",
                                    pcPtrs.size()));

        const auto& pc = *pcPtrs.at(0);

        ASSERTMSG_(
            filter_grid_.has_value(),
            "Has you called initialize() after updating/loading parameters?");

        auto& grid = filter_grid_.value();
        grid.setConfiguration(params.voxel_filter_resolution, params.use_tsl_robin_map);
        grid.clear();

        grid.processPointCloud(pc);

        const auto& xs = pc.getPointsBufferRef_x();
        const auto& ys = pc.getPointsBufferRef_y();

        auto rng = mrpt::random::CRandomGenerator();
        // TODO?: rng.randomize(seed);

        std::set<PointCloudToVoxelGrid::indices_t, PointCloudToVoxelGrid::IndicesHash>
            flattenUsedBins;

        outPc->registerPointFieldsFrom(pc);
        auto ctx = outPc->prepareForInsertPointsFrom(pc);

        grid.visit_voxels(
            [&](const PointCloudToVoxelGrid::indices_t& idx,
                const PointCloudToVoxelGrid::voxel_t&   vxl)
            {
                if (vxl.size() < params.minimum_points_per_voxel)
                {
                    return;
                }

                nonEmptyVoxels++;

                // Only the methods that need the voxel's point list reach
                // this grid: the rest are served by the two specialized grids
                // above, which keep a summary instead.
                size_t insertPtIdx = 0;
                switch (params.decimate_method)
                {
                    case DecimateMethod::RandomPoint:
                    {
                        insertPtIdx = vxl[rng.drawUniform64bit() % vxl.size()];
                    }
                    break;

                    case DecimateMethod::RotatingIndex:
                    {
                        // Rotate which point is taken from one voxel to the
                        // next, so that whatever the scan order does to the
                        // choice is spread over the voxels instead of
                        // displacing all of them alike. The index comes from
                        // the voxel's own coordinates, so it does not depend
                        // on traversal order or on the number of threads.
                        const int64_t k = static_cast<int64_t>(idx.cx_) +
                                          static_cast<int64_t>(idx.cy_) +
                                          static_cast<int64_t>(idx.cz_);
                        const int64_t n = static_cast<int64_t>(vxl.size());

                        insertPtIdx = vxl[static_cast<size_t>(((k % n) + n) % n)];
                    }
                    break;

                    default:
                    {
                        THROW_EXCEPTION("Should not reach here!");
                    }
                }

                // insert it, if passed the flatten filter:
                if (params.flatten_to.has_value())
                {
                    const PointCloudToVoxelGrid::indices_t flattenIdx = {idx.cx_, idx.cy_, 0};

                    // first time?
                    if (flattenUsedBins.count(flattenIdx) != 0)
                    {
                        return;  // nope. Skip this point.
                    }

                    // First time we see this (x,y) cell:
                    flattenUsedBins.insert(flattenIdx);

                    insertPointWithXYZ(
                        *outPc, insertPtIdx, ctx, xs[insertPtIdx], ys[insertPtIdx],
                        static_cast<float>(*params.flatten_to));
                }
                else
                {
                    outPc->insertPointFrom(insertPtIdx, ctx);
                }
            });

    }  // end: non-single grid

    outPc->mark_as_modified();

    MRPT_LOG_DEBUG_STREAM(
        "Voxel count=" << nonEmptyVoxels << ", output_layer=" << params.output_pointcloud_layer
                       << " type=" << outPc->GetRuntimeClass()->className
                       << " useSingleGrid=" << (useSingleGrid() ? "Yes" : "No"));

    const bool sanityPassed = mp2p_icp::pointcloud_sanity_check(*outPc);
    ASSERT_(sanityPassed);

    MRPT_END
}
