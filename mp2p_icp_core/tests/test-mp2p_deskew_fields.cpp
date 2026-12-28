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
 * @file   test-mp2p_deskew_fields.cpp
 * @brief  De-skew keeps the fields of all the points, also of those without a return
 * @date   Dec 26, 2026
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp/pointcloud_sanity_check.h>
#include <mp2p_icp_filters/FilterDeskew.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include <iostream>

namespace
{
mrpt::maps::CGenericPointsMap::Ptr makeCloud(size_t numPoints)
{
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    pc->registerField_float("t");
    pc->registerField_float("intensity");
    pc->registerField_double("range");
    pc->registerField_uint16("ring");
    pc->registerField_uint8("tag");
    pc->registerField_uint32("id");
    for (size_t i = 0; i < numPoints; i++)
    {
        // LiDAR beams without a return are given as points at the origin:
        const float x = i % 3 == 1 ? 0.0f : 1.0f + static_cast<float>(i);
        pc->insertPointFast(x, 0, 0);
        pc->insertPointField_float("t", 1e-3f * static_cast<float>(i + 1));
        pc->insertPointField_float("intensity", 10.0f + static_cast<float>(i));
        pc->insertPointField_double("range", 0.5 + static_cast<double>(i));
        pc->insertPointField_uint16("ring", static_cast<uint16_t>(1000 + i));
        pc->insertPointField_uint8("tag", static_cast<uint8_t>(1 + i));
        pc->insertPointField_uint32("id", static_cast<uint32_t>(3000000000U + i));
    }
    return pc;
}

template <typename VECTOR>
void checkField(const VECTOR* in, const VECTOR* out, size_t numPrevious)
{
    ASSERT_(in && out);
    ASSERT_EQUAL_(out->size(), numPrevious + in->size());
    for (size_t i = 0; i < in->size(); i++)
    {
        ASSERT_EQUAL_((*out)[numPrevious + i], (*in)[i]);
    }
}

void runTest(size_t numPrevious)
{
    mp2p_icp_filters::FilterDeskew deskew;
    deskew.input_pointcloud_layer  = "in";
    deskew.output_pointcloud_layer = "out";
    deskew.method                  = mp2p_icp_filters::MotionCompensationMethod::Linear;
    deskew.twist                   = mrpt::math::TTwist3D(5.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    const auto             in = makeCloud(60);
    mp2p_icp::metric_map_t map;
    map.layers["in"] = in;
    if (numPrevious != 0)
    {
        map.layers["out"] = makeCloud(numPrevious);
    }
    deskew.filter(map);

    const auto out = map.point_layer("out");
    checkField(
        in->getPointsBufferRef_float_field("t"), out->getPointsBufferRef_float_field("t"),
        numPrevious);
    checkField(
        in->getPointsBufferRef_float_field("intensity"),
        out->getPointsBufferRef_float_field("intensity"), numPrevious);
    checkField(
        in->getPointsBufferRef_double_field("range"), out->getPointsBufferRef_double_field("range"),
        numPrevious);
    checkField(
        in->getPointsBufferRef_uint16_field("ring"), out->getPointsBufferRef_uint16_field("ring"),
        numPrevious);
    checkField(
        in->getPointsBufferRef_uint8_field("tag"), out->getPointsBufferRef_uint8_field("tag"),
        numPrevious);
    checkField(
        in->getPointsBufferRef_uint32_field("id"), out->getPointsBufferRef_uint32_field("id"),
        numPrevious);

    // Points move according to their time stamp, except those at the origin:
    for (size_t i = 0; i < in->size(); i++)
    {
        const float x        = in->getPointsBufferRef_x()[i];
        const float t        = (*in->getPointsBufferRef_float_field("t"))[i];
        const float expected = x == 0 ? 0.0f : x + 5.0f * t;
        ASSERT_NEAR_(out->getPointsBufferRef_x()[numPrevious + i], expected, 1e-4f);
    }
}

/** The check of the lengths of the fields has to know all their types */
void testSanityCheck()
{
    auto pc = makeCloud(10);
    ASSERT_(mp2p_icp::pointcloud_sanity_check(*pc));
    pc->getPointsBufferRef_uint32_field("id")->pop_back();
    ASSERT_(!mp2p_icp::pointcloud_sanity_check(*pc, false));
}
}  // namespace

int main()
{
    try
    {
        runTest(0);
        runTest(5);
        testSanityCheck();
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    std::cout << "Success" << std::endl;
    return 0;
}
