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
 * @brief  Matchers must skip the points that are not finite, and not count them
 * @author Jose Luis Blanco Claraco
 */

#include <mp2p_icp/Matcher_Adaptive.h>
#include <mp2p_icp/Matcher_NDT_Blend.h>
#include <mp2p_icp/Matcher_Point2Line.h>
#include <mp2p_icp/Matcher_Point2Plane.h>
#include <mp2p_icp/Matcher_Points_Blend.h>
#include <mp2p_icp/Matcher_Points_DistanceThreshold.h>
#include <mp2p_icp/Matcher_Points_InlierRatio.h>
#include <mp2p_icp/Matcher_Points_KnnPlane.h>
#include <mp2p_icp/NearestPlaneCapable.h>
#include <mp2p_icp/metricmap.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimplePointsMap.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

using namespace mp2p_icp;

namespace
{
/** A reference that can be searched for points, and also for planes: there is only one, z=0.
 *  It gives a plane for any query, so the matchers must not ask for points that are not finite. */
class TestGround : public mrpt::maps::CSimplePointsMap, public NearestPlaneCapable
{
   public:
    NearestPlaneResult nn_search_pt2pl(
        const mrpt::math::TPoint3Df& p, const float /*max_search_distance*/) const override
    {
        NearestPlaneResult r;
        auto&              pairing = r.pairing.emplace();
        pairing.pt_local           = p;
        pairing.pl_global.centroid = {p.x, p.y, 0};
        pairing.pl_global.plane    = mrpt::math::TPlane::FromPointAndNormal({0, 0, 0}, {0, 0, 1});
        r.distance                 = std::abs(p.z);
        return r;
    }
};

/** A reference with points in which none is ever found, as if they were not finite. */
class TestNothingToFind : public mrpt::maps::CSimplePointsMap
{
   public:
    bool nn_single_search(
        const mrpt::math::TPoint3Df&, mrpt::math::TPoint3Df&, float&, uint64_t&) const override
    {
        return false;
    }
};

Pairings match(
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
    return pairs;
}

/** The pairings, and the number of the potential ones, are the same as in a cloud without the
 * points that are not finite. */
void testSkipsInvalidPoints(Matcher& matcher, size_t pairingsPerPoint = 1)
{
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    constexpr float inf = std::numeric_limits<float>::infinity();

    auto global = std::make_shared<TestGround>();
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

    const auto expectedPairings = match(matcher, global, valid);
    ASSERT_GT_(expectedPairings.size(), 200U);
    ASSERT_EQUAL_(expectedPairings.potential_pairings, valid->size() * pairingsPerPoint);

    const auto pairings = match(matcher, global, local);
    ASSERT_EQUAL_(pairings.size(), expectedPairings.size());
    ASSERT_EQUAL_(pairings.potential_pairings, expectedPairings.potential_pairings);

    const auto& expected = expectedPairings.paired_pt2pt;
    const auto& pairs    = pairings.paired_pt2pt;
    ASSERT_EQUAL_(pairs.size(), expected.size());
    for (size_t k = 0; k < pairs.size(); k++)
    {
        ASSERT_EQUAL_(pairs[k].localIdx, indices.at(expected[k].localIdx));
        ASSERT_EQUAL_(pairs[k].globalIdx, expected[k].globalIdx);
        ASSERT_(pairs[k].global == expected[k].global);
        ASSERT_(pairs[k].local == expected[k].local);
    }

    const auto& expectedPlanes = expectedPairings.paired_pt2pl;
    const auto& planes         = pairings.paired_pt2pl;
    ASSERT_EQUAL_(planes.size(), expectedPlanes.size());
    for (size_t k = 0; k < planes.size(); k++)
    {
        ASSERT_(planes[k].pt_local == expectedPlanes[k].pt_local);
        ASSERT_(planes[k].pl_global.centroid == expectedPlanes[k].pl_global.centroid);
        ASSERT_(planes[k].pl_global.plane.coefs == expectedPlanes[k].pl_global.plane.coefs);
    }

    const auto& expectedLines = expectedPairings.paired_pt2ln;
    const auto& lines         = pairings.paired_pt2ln;
    ASSERT_EQUAL_(lines.size(), expectedLines.size());
    for (size_t k = 0; k < lines.size(); k++)
    {
        ASSERT_(lines[k].pt_local == expectedLines[k].pt_local);
        ASSERT_(lines[k].ln_global.pBase == expectedLines[k].ln_global.pBase);
        ASSERT_(lines[k].ln_global.director == expectedLines[k].ln_global.director);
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
    testSkipsInvalidPoints(m, pairingsPerPoint);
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

    // It is not an error if there is nothing to pair with:
    auto global = std::make_shared<TestNothingToFind>();
    global->insertPoint(0, 0, 0);
    auto local = mrpt::maps::CSimplePointsMap::Create();
    local->insertPoint(0, 0, 0);
    local->insertPoint(0.1f, 0, 0);

    const auto pairings = match(m, global, local);
    ASSERT_(pairings.empty());
    ASSERT_EQUAL_(pairings.potential_pairings, local->size());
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
    testSkipsInvalidPoints(m, maxPt2PtCorrespondences);
}

void testPlanesAndLines()
{
    {
        mrpt::containers::yaml p;
        p["distanceThreshold"] = 0.5;

        Matcher_Point2Plane m;
        m.initialize(p);
        testSkipsInvalidPoints(m);
    }
    for (const double temperature : {0.0, 0.2})
    {
        mrpt::containers::yaml p;
        p["distanceThreshold"] = 0.5;
        p["temperature"]       = temperature;

        Matcher_NDT_Blend m;
        m.initialize(p);
        testSkipsInvalidPoints(m);
    }
    {
        mrpt::containers::yaml p;
        p["knn"]                  = 5;
        p["maxNeighborDistance"]  = 1.0;
        p["planeFitMaxDeviation"] = 0.2;

        Matcher_Points_KnnPlane m;
        m.initialize(p);
        testSkipsInvalidPoints(m);
    }
    {
        // The closest points to each one are itself and those at both sides, in x:
        mrpt::containers::yaml p;
        p["distanceThreshold"]  = 1.0;
        p["knn"]                = 3;
        p["lineEigenThreshold"] = 0.1;
        p["minimumLinePoints"]  = 3;

        Matcher_Point2Line m;
        m.initialize(p);
        testSkipsInvalidPoints(m);
    }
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
        if (run("planes"))
        {
            testPlanesAndLines();
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << "\n";
        return 1;
    }
    return 0;
}
