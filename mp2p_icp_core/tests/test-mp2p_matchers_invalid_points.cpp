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
 * @file   test-mp2p_matchers_invalid_points.cpp
 * @brief  Matchers must skip the local points that are not finite
 * @author Jose Luis Blanco Claraco
 */

#include <mp2p_icp/Matcher_Adaptive.h>
#include <mp2p_icp/Matcher_Points_Blend.h>
#include <mp2p_icp/Matcher_Points_DistanceThreshold.h>
#include <mp2p_icp/Matcher_Points_InlierRatio.h>
#include <mp2p_icp/metricmap.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimplePointsMap.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace mp2p_icp;

namespace
{
mrpt::tfest::TMatchingPairList match(
    Matcher& matcher, const mrpt::maps::CPointsMap::Ptr& global,
    const mrpt::maps::CPointsMap::Ptr& local)
{
    metric_map_t pcGlobal;
    metric_map_t pcLocal;
    pcGlobal.layers[metric_map_t::PT_LAYER_RAW] = global;
    pcLocal.layers[metric_map_t::PT_LAYER_RAW]  = local;

    Pairings   pairs;
    MatchState ms(pcGlobal, pcLocal);
    matcher.match(
        pcGlobal, pcLocal, mrpt::poses::CPose3D::FromTranslation(0.01, 0.02, 0), {}, ms, pairs);
    return pairs.paired_pt2pt;
}

/** The pairings are the same as in a cloud without the points that are not finite. */
void testSkipsInvalidPoints(Matcher& matcher)
{
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    constexpr float inf = std::numeric_limits<float>::infinity();

    auto global = mrpt::maps::CSimplePointsMap::Create();
    auto valid  = mrpt::maps::CSimplePointsMap::Create();
    auto local  = mrpt::maps::CSimplePointsMap::Create();

    std::vector<size_t> indices;  // of the valid points in "local"
    for (int i = 0; i < 17; i++)
    {
        for (int j = 0; j < 17; j++)
        {
            const float x = static_cast<float>(i) * 0.3f;
            const float y = static_cast<float>(j) * 0.4f;
            const float z = 0.1f * std::sin(x + 2 * y);
            global->insertPoint(x, y, z);

            switch ((i + j) % 5)
            {
                case 0:
                    local->insertPoint(nan, nan, nan);
                    break;
                case 1:
                    local->insertPoint(x, nan, z);
                    break;
                case 2:
                    local->insertPoint(x, y, inf);
                    break;
                default:
                    break;
            }
            indices.push_back(local->size());
            local->insertPoint(x, y, z);
            valid->insertPoint(x, y, z);
        }
    }

    const auto expected = match(matcher, global, valid);
    ASSERT_GT_(expected.size(), 200U);

    const auto pairs = match(matcher, global, local);
    ASSERT_EQUAL_(pairs.size(), expected.size());
    for (size_t k = 0; k < pairs.size(); k++)
    {
        ASSERT_EQUAL_(pairs[k].localIdx, indices.at(expected[k].localIdx));
        ASSERT_EQUAL_(pairs[k].globalIdx, expected[k].globalIdx);
        ASSERT_(pairs[k].global == expected[k].global);
        ASSERT_(pairs[k].local == expected[k].local);
    }
}

void testDistanceThreshold(uint32_t pairingsPerPoint)
{
    mrpt::containers::yaml p;
    p["threshold"]           = 0.5;
    p["thresholdAngularDeg"] = 0.1;
    p["pairingsPerPoint"]    = pairingsPerPoint;

    Matcher_Points_DistanceThreshold m;
    m.initialize(p);
    testSkipsInvalidPoints(m);
}

void testBlend(double temperature)
{
    mrpt::containers::yaml p;
    p["threshold"]           = 0.5;
    p["thresholdAngularDeg"] = 0.1;
    p["temperature"]         = temperature;

    Matcher_Points_Blend m;
    m.initialize(p);
    testSkipsInvalidPoints(m);
}

void testInlierRatio()
{
    mrpt::containers::yaml p;
    p["inliersRatio"] = 0.99;

    Matcher_Points_InlierRatio m;
    m.initialize(p);
    testSkipsInvalidPoints(m);
}

void testAdaptive(uint32_t maxPt2PtCorrespondences)
{
    mrpt::containers::yaml p;
    p["confidenceInterval"]        = 0.9;
    p["firstToSecondDistanceMax"]  = 2.0;
    p["absoluteMaxSearchDistance"] = 1.0;
    p["enableDetectPlanes"]        = false;
    p["maxPt2PtCorrespondences"]   = maxPt2PtCorrespondences;

    Matcher_Adaptive m;
    m.initialize(p);
    testSkipsInvalidPoints(m);
}
}  // namespace

int main(int argc, char** argv)
{
    // An argument runs only one of the cases:
    const std::string only = argc > 1 ? argv[1] : "";
    const auto run = [&only](const std::string& name) { return only.empty() || only == name; };

    try
    {
        if (run("threshold"))
        {
            testDistanceThreshold(1);
            testDistanceThreshold(3);
        }
        if (run("blend"))
        {
            testBlend(0.0);
            testBlend(0.2);
        }
        if (run("ratio"))
        {
            testInlierRatio();
        }
        if (run("adaptive"))
        {
            testAdaptive(1);
            testAdaptive(2);
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << "\n";
        return 1;
    }
    return 0;
}
