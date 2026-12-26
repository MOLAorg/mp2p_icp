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
 * @file   test-mp2p_decimate_voxels_several_inputs.cpp
 * @brief  FilterDecimateVoxels with several input layers
 * @date   Dec 26, 2026
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterDecimateVoxels.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include <iostream>
#include <string>
#include <vector>

namespace
{
constexpr size_t NUM_RAW    = 100;
constexpr size_t NUM_SMALL  = 10;
constexpr size_t NUM_VOXELS = 20;  // occupied by the points of `raw`
constexpr float  SMALL_X    = 1000.0f;

mp2p_icp_filters::FilterDecimateVoxels makeFilter(
    const std::vector<std::string>& inputs, const std::string& output, const std::string& method)
{
    mrpt::containers::yaml p      = mrpt::containers::yaml::Map();
    mrpt::containers::yaml layers = mrpt::containers::yaml::Sequence();
    for (const auto& name : inputs)
    {
        layers.push_back(name);
    }
    p["input_pointcloud_layer"]         = layers;
    p["output_pointcloud_layer"]        = output;
    p["voxel_filter_resolution"]        = 5.0;
    p["decimate_method"]                = "DecimateMethod::" + method;
    p["minimum_input_points_to_filter"] = 50;

    mp2p_icp_filters::FilterDecimateVoxels filter;
    filter.initialize(p);
    return filter;
}

/** Points along the X axis, one per meter */
mrpt::maps::CGenericPointsMap::Ptr makeLine(size_t numPoints, float firstX)
{
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    for (size_t i = 0; i < numPoints; i++)
    {
        pc->insertPointFast(firstX + static_cast<float>(i), 0.5f, 0.5f);
    }
    return pc;
}

/** The output is one of the inputs, and gets the points of a small one, which are not to be
 *  decimated. Only the original points of the former must be. */
void testSmallInputAddedToOutput(const std::vector<std::string>& inputs, const std::string& method)
{
    std::cout << "[small input added to the output] " << method << ", first input: " << inputs[0]
              << "\n";

    const auto             raw = makeLine(NUM_RAW, 0.0f);
    mp2p_icp::metric_map_t map;
    map.layers["raw"]   = raw;
    map.layers["small"] = makeLine(NUM_SMALL, SMALL_X);
    makeFilter(inputs, "raw", method).filter(map);

    // The original points, then those of the small layer, and then the decimated ones:
    ASSERT_EQUAL_(raw->size(), NUM_RAW + NUM_SMALL + NUM_VOXELS);
    const auto& xs = raw->getPointsBufferRef_x();
    for (size_t i = 0; i < NUM_RAW; i++)
    {
        ASSERT_EQUAL_(xs[i], static_cast<float>(i));
    }
    for (size_t i = 0; i < NUM_SMALL; i++)
    {
        ASSERT_EQUAL_(xs[NUM_RAW + i], SMALL_X + static_cast<float>(i));
    }
    for (size_t i = NUM_RAW + NUM_SMALL; i < xs.size(); i++)
    {
        ASSERT_LT_(xs[i], static_cast<float>(NUM_RAW));
    }
}

/** Two inputs to be decimated, each one with a field that the other lacks: it is zero for the
 * points of the other */
void testInputsWithDifferentFields()
{
    std::cout << "[inputs with different fields]\n";

    // Every second voxel has points of each input:
    auto a = mrpt::maps::CGenericPointsMap::Create();
    auto b = mrpt::maps::CGenericPointsMap::Create();
    a->registerField_float("intensity");
    b->registerField_uint16("ring");
    constexpr size_t numVoxels = 200;
    for (size_t i = 0; i < numVoxels; i++)
    {
        const float x = 5.0f * static_cast<float>(i) + 2.5f;
        if (i % 2 == 0)
        {
            a->insertPointFast(x, 0.5f, 0.5f);
            a->insertPointField_float("intensity", x);
        }
        else
        {
            b->insertPointFast(x, 0.5f, 0.5f);
            b->insertPointField_uint16("ring", static_cast<uint16_t>(i));
        }
    }

    mp2p_icp::metric_map_t map;
    map.layers["a"] = a;
    map.layers["b"] = b;

    // And another input with points only in voxels that are taken already, so none is selected:
    auto c = mrpt::maps::CGenericPointsMap::Create();
    c->registerField_double("range");
    for (size_t i = 0; i < 100; i++)
    {
        c->insertPointFast(2.5f, 0.5f, 0.5f);
        c->insertPointField_double("range", 1.0);
    }
    map.layers["c"] = c;
    makeFilter({"a", "b", "c"}, "out", "FirstPoint").filter(map);

    const auto out = map.point_layer("out");
    ASSERT_EQUAL_(out->size(), numVoxels);
    const auto* intensity = out->getPointsBufferRef_float_field("intensity");
    const auto* ring      = out->getPointsBufferRef_uint16_field("ring");
    const auto* range     = out->getPointsBufferRef_double_field("range");
    ASSERT_(intensity && ring && range);
    ASSERT_EQUAL_(range->size(), numVoxels);
    ASSERT_EQUAL_(intensity->size(), numVoxels);
    ASSERT_EQUAL_(ring->size(), numVoxels);
    for (size_t k = 0; k < numVoxels; k++)
    {
        const float x   = out->getPointsBufferRef_x()[k];
        const auto  i   = static_cast<size_t>(x / 5.0f);
        const bool  isA = i % 2 == 0;
        ASSERT_EQUAL_((*intensity)[k], isA ? x : 0.0f);
        ASSERT_EQUAL_((*ring)[k], static_cast<uint16_t>(isA ? 0 : i));
        ASSERT_EQUAL_((*range)[k], 0.0);
    }
}
}  // namespace

int main()
{
    try
    {
        for (const char* method :
             {"FirstPoint", "ClosestToAverage", "VoxelAverage", "RandomPoint", "RotatingIndex"})
        {
            testSmallInputAddedToOutput({"small", "raw"}, method);
            testSmallInputAddedToOutput({"raw", "small"}, method);
        }
        // The same input twice:
        testSmallInputAddedToOutput({"raw", "raw", "small"}, "FirstPoint");
        testSmallInputAddedToOutput({"small", "raw", "raw"}, "FirstPoint");

        testInputsWithDifferentFields();
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    std::cout << "Success" << std::endl;
    return 0;
}
