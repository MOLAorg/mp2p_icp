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
 * @file   test-mp2p_FilterMerge.cpp
 * @brief  Tests for FilterMerge point insertion and frames
 * @author Jose Luis Blanco Claraco
 * @date   Oct 2026
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterMerge.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/poses/CPose3D.h>

#include <iostream>
#include <limits>
#include <utility>
#include <vector>

using namespace mp2p_icp_filters;

namespace
{
constexpr size_t NUM_POINTS = 5;

mrpt::maps::CGenericPointsMap::Ptr makeCloud()
{
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    pc->registerField_float("intensity");
    for (size_t i = 0; i < NUM_POINTS; i++)
    {
        pc->insertPointFast(1.0f + static_cast<float>(i), 2.0f, 3.0f);
        pc->insertPointField_float("intensity", static_cast<float>(i));
    }
    pc->mark_as_modified();
    return pc;
}

FilterMerge makeFilter(bool localCoordinates, const mrpt::math::TPose3D& robotPose)
{
    FilterMerge f;
    f.params.input_pointcloud_layer           = "input";
    f.params.target_layer                     = "target";
    f.params.input_layer_in_local_coordinates = localCoordinates;
    f.params.robot_pose                       = robotPose;
    return f;
}

// Checks the target holds the input points transformed by `tf`, and the input is untouched:
void checkMerge(mp2p_icp::metric_map_t& map, const mrpt::poses::CPose3D& tf, size_t expectedSize)
{
    const auto ref = makeCloud();
    auto       in  = map.layer<mrpt::maps::CGenericPointsMap>("input");
    auto       out = map.layer<mrpt::maps::CGenericPointsMap>("target");
    ASSERT_(in);
    ASSERT_(out);
    ASSERT_EQUAL_(in->size(), NUM_POINTS);
    ASSERT_EQUAL_(out->size(), expectedSize);

    const size_t i0 = expectedSize - NUM_POINTS;
    for (size_t i = 0; i < NUM_POINTS; i++)
    {
        ASSERT_EQUAL_(in->getPointsBufferRef_x()[i], ref->getPointsBufferRef_x()[i]);

        const auto expected = tf.composePoint(mrpt::math::TPoint3D(
            ref->getPointsBufferRef_x()[i], ref->getPointsBufferRef_y()[i],
            ref->getPointsBufferRef_z()[i]));
        ASSERT_NEAR_(out->getPointsBufferRef_x()[i0 + i], expected.x, 1e-4);
        ASSERT_NEAR_(out->getPointsBufferRef_y()[i0 + i], expected.y, 1e-4);
        ASSERT_NEAR_(out->getPointsBufferRef_z()[i0 + i], expected.z, 1e-4);
        ASSERT_EQUAL_(out->getPointField_float(i0 + i, "intensity"), static_cast<float>(i));
    }
}

void test_local_coordinates()
{
    const auto robotPose = mrpt::math::TPose3D(1.0, 2.0, 0.5, 0.3, 0.1, -0.2);

    mp2p_icp::metric_map_t map;
    map.layers["input"]  = makeCloud();
    map.layers["target"] = mrpt::maps::CGenericPointsMap::Create();

    makeFilter(true, robotPose).filter(map);
    checkMerge(map, mrpt::poses::CPose3D(robotPose), NUM_POINTS);
    std::cout << "[Test Passed] FilterMerge: input in local coordinates\n";
}

void test_global_coordinates()
{
    const auto robotPose = mrpt::math::TPose3D(1.0, 2.0, 0.5, 0.3, 0.1, -0.2);

    for (const auto& pose : {mrpt::math::TPose3D::Identity(), robotPose})
    {
        mp2p_icp::metric_map_t map;
        map.layers["input"]  = makeCloud();
        map.layers["target"] = mrpt::maps::CGenericPointsMap::Create();

        makeFilter(false, pose).filter(map);
        checkMerge(map, mrpt::poses::CPose3D::Identity(), NUM_POINTS);
    }
    std::cout << "[Test Passed] FilterMerge: input in global coordinates\n";
}

void test_merge_into_itself()
{
    mp2p_icp::metric_map_t map;
    map.layers["input"] = makeCloud();

    auto f                = makeFilter(true, mrpt::math::TPose3D::Identity());
    f.params.target_layer = "input";
    f.filter(map);

    auto out = map.layer<mrpt::maps::CGenericPointsMap>("input");
    ASSERT_EQUAL_(out->size(), 2 * NUM_POINTS);
    for (size_t i = 0; i < NUM_POINTS; i++)
    {
        ASSERT_EQUAL_(out->getPointsBufferRef_x()[i], out->getPointsBufferRef_x()[NUM_POINTS + i]);
    }
    std::cout << "[Test Passed] FilterMerge: input merged into itself\n";
}

void test_min_distance_to_target()
{
    const auto robotPose = mrpt::math::TPose3D(1.0, 2.0, 0.5, 0.3, 0.1, -0.2);
    const auto tf        = mrpt::poses::CPose3D(robotPose);

    // The input has points at x = 1, 2, 3, 4, 5. The target has one at 5 cm of the second,
    // one at 15 cm of the fourth, and one far from them all:
    const auto makeTarget = [&]()
    {
        auto target = mrpt::maps::CGenericPointsMap::Create();
        target->registerField_float("intensity");
        for (const auto& pt : {mrpt::math::TPoint3D(2.05, 2, 3), {4.15, 2, 3}, {50, 2, 3}})
        {
            target->insertPoint(tf.composePoint(pt));
            target->insertPointField_float("intensity", 100.0f);
        }
        return target;
    };

    // Distance, and the points of the input that are inserted:
    const std::vector<std::pair<double, std::vector<size_t>>> cases = {
        {0.0, {0, 1, 2, 3, 4}}, {0.1, {0, 2, 3, 4}}, {0.2, {0, 2, 4}}, {100.0, {}}};

    for (const bool localCoordinates : {true, false})
    {
        for (const auto& [distance, expected] : cases)
        {
            mp2p_icp::metric_map_t map;
            auto                   input = makeCloud();
            if (!localCoordinates)
            {
                input->changeCoordinatesReference(tf);
            }
            map.layers["input"]  = input;
            map.layers["target"] = makeTarget();

            auto f                          = makeFilter(localCoordinates, robotPose);
            f.params.min_distance_to_target = distance;
            f.filter(map);

            const auto out = map.layer<mrpt::maps::CGenericPointsMap>("target");
            ASSERT_EQUAL_(out->size(), 3 + expected.size());
            ASSERT_EQUAL_(input->size(), NUM_POINTS);
            for (size_t i = 0; i < expected.size(); i++)
            {
                const auto pt = tf.composePoint(mrpt::math::TPoint3D(1.0 + expected[i], 2, 3));
                ASSERT_NEAR_(out->getPointsBufferRef_x()[3 + i], pt.x, 1e-4);
                ASSERT_NEAR_(out->getPointsBufferRef_y()[3 + i], pt.y, 1e-4);
                ASSERT_NEAR_(out->getPointsBufferRef_z()[3 + i], pt.z, 1e-4);
                ASSERT_EQUAL_(
                    out->getPointField_float(3 + i, "intensity"), static_cast<float>(expected[i]));
            }
        }
    }

    // A point that is not finite is at no distance of the target, so it is not inserted:
    {
        mp2p_icp::metric_map_t map;
        auto                   input = makeCloud();
        input->insertPointFast(std::numeric_limits<float>::quiet_NaN(), 0, 0);
        input->insertPointField_float("intensity", 0.0f);
        input->mark_as_modified();
        map.layers["input"]  = input;
        map.layers["target"] = makeTarget();

        auto f                          = makeFilter(true, robotPose);
        f.params.min_distance_to_target = 0.1;
        f.filter(map);
        ASSERT_EQUAL_(map.layer<mrpt::maps::CGenericPointsMap>("target")->size(), 3 + 4);

        // The same with an empty target:
        map.layers["target"] = mrpt::maps::CGenericPointsMap::Create();
        f.filter(map);
        ASSERT_EQUAL_(map.layer<mrpt::maps::CGenericPointsMap>("target")->size(), NUM_POINTS);
    }

    // An empty target takes all the points:
    mp2p_icp::metric_map_t map;
    map.layers["input"]             = makeCloud();
    map.layers["target"]            = mrpt::maps::CGenericPointsMap::Create();
    auto f                          = makeFilter(true, robotPose);
    f.params.min_distance_to_target = 0.2;
    f.filter(map);
    checkMerge(map, tf, NUM_POINTS);

    std::cout << "[Test Passed] FilterMerge: only the points far from the target\n";
}

void test_min_distance_from_yaml()
{
    mrpt::containers::yaml params = mrpt::containers::yaml::Map();

    params["input_pointcloud_layer"] = std::string("input");
    params["target_layer"]           = std::string("target");
    {
        FilterMerge f;
        f.initialize(params);
        ASSERT_EQUAL_(f.params.min_distance_to_target, 0.0);
    }
    params["min_distance_to_target"] = std::string("2*RADIUS");

    FilterMerge               f;
    mp2p_icp::ParameterSource source;
    f.initialize(params);
    f.attachToParameterSource(source);
    source.updateVariable("RADIUS", 0.15);
    source.realize();
    ASSERT_NEAR_(f.params.min_distance_to_target, 0.3, 1e-9);
    std::cout << "[Test Passed] FilterMerge: min_distance_to_target as a formula\n";
}

}  // namespace

int main()
{
    try
    {
        test_local_coordinates();
        test_global_coordinates();
        test_merge_into_itself();
        test_min_distance_to_target();
        test_min_distance_from_yaml();
        std::cout << "\nAll FilterMerge tests passed!" << std::endl;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Test suite failed: " << mrpt::exception_to_str(e) << std::endl;
        return 1;
    }
    return 0;
}
