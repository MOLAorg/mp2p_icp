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
 * @file   FilterDecimateVoxels.h
 * @brief  Builds a new layer with a decimated version of an input layer.
 * @author Jose Luis Blanco Claraco
 * @date   Sep 10, 2021
 */

#pragma once

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/DecimateMethod.h>
#include <mp2p_icp_filters/FilterBase.h>
#include <mp2p_icp_filters/PointCloudToVoxelGrid.h>
#include <mp2p_icp_filters/PointCloudToVoxelGridAverage.h>
#include <mp2p_icp_filters/PointCloudToVoxelGridSingle.h>
#include <mrpt/maps/CPointsMap.h>

namespace mp2p_icp_filters
{
/** Builds a new layer with a decimated version of one or more input layers,
 * merging their contents.
 *
 * This builds a voxel grid from the input point cloud, and then takes either,
 * the mean of the points in the voxel, or one of the points picked at random,
 * depending on the parameter `decimate_method`.
 *
 * If the given output pointcloud layer already exists, new points will be
 * appended, without clearing the former contents.
 *
 * If the parameter `flatten_to` is defined, this filter will also "flatten" or
 * "summarize" the 3D points into a 2D planar (constant height `z`) cloud.
 *
 * Additional input point fields (ring, intensity, timestamp) will be copied
 * into the output target cloud. When the output point is synthesized (the
 * average for DecimateMethod::VoxelAverage, or a flattened point), they are
 * taken from the input point it stands for (for VoxelAverage, the one
 * closest to the average).
 *
 * With DecimateMethod::ClosestToAverage and DecimateMethod::VoxelAverage, output
 * points are sorted by the first input point of their voxels. If flattening, each
 * (x,y) cell keeps the point of the first of its voxels in that same order. With
 * the other methods, the order is that of the hash map or `std::map` in use.
 *
 * If `minimum_input_points_to_filter` is defined, input clouds smaller than
 * that size will not be decimated at all.
 *
 * Not compatible with calling from different threads simultaneously for
 * different input point clouds. Use independent instances for each thread if
 * needed.
 *
 * \ingroup mp2p_icp_filters_grp
 */
class FilterDecimateVoxels : public mp2p_icp_filters::FilterBase
{
    DEFINE_MRPT_OBJECT(FilterDecimateVoxels, mp2p_icp_filters)
   public:
    FilterDecimateVoxels();

    // See docs in FilterBase
    void filter(mp2p_icp::metric_map_t& inOut) const override;

    struct Parameters
    {
        void load_from_yaml(const mrpt::containers::yaml& c, FilterDecimateVoxels& parent);

        /** One or more input layers, from which to read (and merge) input
         * points */
        std::vector<std::string> input_pointcloud_layer = {mp2p_icp::metric_map_t::PT_LAYER_RAW};

        /** Whether to throw an exception if the input layer does not exist, or,
         * otherwise, it should be silently ignored producing an empty output.
         */
        bool error_on_missing_input_layer = true;

        /** The output point cloud layer name */
        std::string output_pointcloud_layer;

        /** Size of each voxel edge [meters] */
        float voxel_filter_resolution = 1.0f;  // [m]

        /** Whether to use as container implementation
         * tsl::robin_map (true, default), or a std::map (false).
         * tsl::robin_map is faster at any cloud size; std::map needs somewhat
         * less peak memory.
         * It has no effect with DecimateMethod::ClosestToAverage and
         * DecimateMethod::VoxelAverage, which do not use any of them.
         */
        bool use_tsl_robin_map = true;

        /** If !=0 and there are less input points that this number,
         *  all points will be just moved through without decimation.
         */
        uint32_t minimum_input_points_to_filter = 0;

        /** Minimum number of points in each voxel to use that voxel output.
         * It applies to all `decimate_method` options, except DecimateMethod::FirstPoint
         */
        uint32_t minimum_points_per_voxel = 0;

        /// See description on top of this page.
        std::optional<double> flatten_to;

        /** The method to pick what point will be used as representative of each
         * voxel */
        DecimateMethod decimate_method = DecimateMethod::FirstPoint;
    };

    /** Algorithm parameters */
    Parameters params;

   protected:
    // See docs in base class.
    void initialize_filter(const mrpt::containers::yaml& c) override;

   private:
    mutable std::optional<PointCloudToVoxelGrid>        filter_grid_;
    mutable std::optional<PointCloudToVoxelGridSingle>  filter_grid_single_;
    mutable std::optional<PointCloudToVoxelGridAverage> filter_grid_average_;

    /** FirstPoint needs nothing but one point per voxel. */
    bool useSingleGrid() const { return params.decimate_method == DecimateMethod::FirstPoint; }

    /** These two only need a summary of each voxel, not its point list. */
    bool useAverageGrid() const
    {
        return params.decimate_method == DecimateMethod::ClosestToAverage ||
               params.decimate_method == DecimateMethod::VoxelAverage;
    }
};

/** @} */

}  // namespace mp2p_icp_filters
