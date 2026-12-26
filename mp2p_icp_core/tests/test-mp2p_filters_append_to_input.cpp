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
 * @file   test-mp2p_filters_append_to_input.cpp
 * @brief  Filters whose output layer is their input: the points they select are appended once
 * @date   Dec 26, 2026
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterBase.h>
#include <mp2p_icp_filters/FilterBoundingBox.h>
#include <mp2p_icp_filters/FilterDecimateVoxels.h>
#include <mp2p_icp_filters/FilterPolygon2D.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include <iostream>

using namespace mp2p_icp_filters;

namespace
{
constexpr size_t NUM_POINTS = 100;

/** Points along the X axis, one per meter */
mrpt::maps::CGenericPointsMap::Ptr makeCloud()
{
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    pc->registerField_float("intensity");
    for (size_t i = 0; i < NUM_POINTS; i++)
    {
        pc->insertPointFast(static_cast<float>(i), 0.5f, 0.5f);
        pc->insertPointField_float("intensity", 2.0f * static_cast<float>(i));
    }
    return pc;
}

/** Runs a filter over the layer `raw`, and checks that it has the original points followed by the
 *  `numSelected` first ones */
void checkAppended(FilterBase& filter, const std::string& yamlParams, size_t numSelected)
{
    filter.initialize(mrpt::containers::yaml::FromText(yamlParams));

    const auto             pc = makeCloud();
    mp2p_icp::metric_map_t map;
    map.layers["raw"] = pc;
    filter.filter(map);

    ASSERT_EQUAL_(pc->size(), NUM_POINTS + numSelected);

    const auto& xs = pc->getPointsBufferRef_x();
    const auto& is = *pc->getPointsBufferRef_float_field("intensity");
    ASSERT_EQUAL_(is.size(), pc->size());
    for (size_t i = 0; i < pc->size(); i++)
    {
        const auto original = static_cast<float>(i < NUM_POINTS ? i : i - NUM_POINTS);
        ASSERT_EQUAL_(xs[i], original);
        ASSERT_EQUAL_(is[i], 2.0f * original);
    }
}

/** Two inputs, the second one being the output too: the points of each one are added once */
void checkTwoInputs()
{
    FilterDecimateVoxels filter;
    filter.initialize(mrpt::containers::yaml::FromText(R"(
input_pointcloud_layer: [other, raw]
output_pointcloud_layer: raw
voxel_filter_resolution: 5.0
decimate_method: DecimateMethod::FirstPoint
minimum_input_points_to_filter: 150
)"));

    const auto             pc = makeCloud();
    mp2p_icp::metric_map_t map;
    map.layers["other"] = makeCloud();
    map.layers["raw"]   = pc;
    filter.filter(map);
    ASSERT_EQUAL_(pc->size(), 3 * NUM_POINTS);
}
}  // namespace

int main()
{
    try
    {
        // Fewer points than the minimum to decimate: all of them are taken
        FilterDecimateVoxels decimate;
        checkAppended(
            decimate, R"(
input_pointcloud_layer: raw
output_pointcloud_layer: raw
voxel_filter_resolution: 5.0
decimate_method: DecimateMethod::FirstPoint
minimum_input_points_to_filter: 1000
)",
            NUM_POINTS);

        checkTwoInputs();

        FilterBoundingBox boundingBox;
        checkAppended(
            boundingBox, R"(
input_pointcloud_layer: raw
inside_pointcloud_layer: raw
bounding_box_min: [-1, -1, -1]
bounding_box_max: [9.5, 1, 1]
)",
            10);

        FilterPolygon2D polygon;
        checkAppended(
            polygon, R"(
input_pointcloud_layer: raw
inside_pointcloud_layer: raw
polygon: [[-1, -1], [9.5, -1], [9.5, 1], [-1, 1]]
)",
            10);
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    std::cout << "Success" << std::endl;
    return 0;
}
