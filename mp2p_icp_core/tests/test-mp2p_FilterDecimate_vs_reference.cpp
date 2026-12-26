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
 * @file   test-mp2p_FilterDecimate_vs_reference.cpp
 * @brief  The points picked by the voxel decimation filters, one by one, against a plain
 *         implementation of their documented rules
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mp2p_icp_filters/FilterDecimateAdaptive.h>
#include <mp2p_icp_filters/FilterDecimateVoxels.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/typemeta/TEnumType.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <tuple>
#include <vector>

namespace
{
using mp2p_icp_filters::DecimateMethod;
using mrpt::math::TPoint3Df;

constexpr float VOXEL = 0.5f;

struct Voxel
{
    std::tuple<int, int, int> key;
    std::vector<std::size_t>  points;  //!< Ascending
};

/** Occupied voxels, ordered by their first point */
std::vector<Voxel> voxelize(const std::vector<TPoint3Df>& pts, std::size_t minPoints)
{
    std::map<std::tuple<int, int, int>, std::size_t> numberOf;
    std::vector<Voxel>                               all;

    const auto idx = [](float v) { return static_cast<int>(std::floor(v / VOXEL)); };

    for (std::size_t i = 0; i < pts.size(); i++)
    {
        const std::tuple<int, int, int> k(idx(pts[i].x), idx(pts[i].y), idx(pts[i].z));

        const auto [it, isNew] = numberOf.try_emplace(k, all.size());
        if (isNew)
        {
            all.emplace_back().key = k;
        }
        all[it->second].points.push_back(i);
    }

    std::vector<Voxel> kept;
    for (const auto& v : all)
    {
        if (v.points.size() >= minPoints)
        {
            kept.push_back(v);
        }
    }
    return kept;
}

TPoint3Df averageOf(const std::vector<TPoint3Df>& pts, const Voxel& v)
{
    TPoint3Df mean(0, 0, 0);
    for (const auto i : v.points)
    {
        mean += pts[i];
    }
    mean *= 1.0f / static_cast<float>(v.points.size());
    return mean;
}

TPoint3Df closestToAverage(const std::vector<TPoint3Df>& pts, const Voxel& v)
{
    const auto  mean = averageOf(pts, v);
    std::size_t best = v.points.front();
    for (const auto i : v.points)
    {
        if ((pts[i] - mean).sqrNorm() < (pts[best] - mean).sqrNorm())
        {
            best = i;
        }
    }
    return pts[best];
}

/** Position, within its voxel, of the first point taken from it */
std::size_t startOffset(const Voxel& v, DecimateMethod method)
{
    if (method != DecimateMethod::RotatingIndex)
    {
        return 0;
    }
    const auto [x, y, z] = v.key;
    const int n          = static_cast<int>(v.points.size());
    return static_cast<std::size_t>((((x + y + z) % n) + n) % n);
}

/** Rounds over the voxels, one point from each, until having `count` points or no more left */
std::vector<TPoint3Df> referenceAdaptive(
    const std::vector<TPoint3Df>& pts, const std::vector<Voxel>& voxels, DecimateMethod method,
    std::size_t count)
{
    std::vector<TPoint3Df> out;

    if (voxels.size() > count)
    {
        // One partial round, with an even stride in units of 1/4096:
        const float stride  = static_cast<float>(voxels.size()) / static_cast<float>(count);
        const auto  stride_ = static_cast<std::size_t>(stride * 4096);

        for (std::size_t i = 0; i < count; i++)
        {
            const auto& v = voxels.at((i * stride_) / 4096);
            if (method == DecimateMethod::VoxelAverage)
            {
                out.push_back(averageOf(pts, v));
            }
            else if (method == DecimateMethod::ClosestToAverage)
            {
                out.push_back(closestToAverage(pts, v));
            }
            else
            {
                out.push_back(pts[v.points[startOffset(v, method)]]);
            }
        }
        return out;
    }

    const bool onePerVoxel =
        method == DecimateMethod::VoxelAverage || method == DecimateMethod::ClosestToAverage;

    for (std::size_t round = 0; out.size() < count; round++)
    {
        const auto sizeBefore = out.size();
        for (const auto& v : voxels)
        {
            if (out.size() >= count || round >= (onePerVoxel ? 1 : v.points.size()))
            {
                continue;
            }
            if (method == DecimateMethod::VoxelAverage)
            {
                out.push_back(averageOf(pts, v));
            }
            else if (method == DecimateMethod::ClosestToAverage)
            {
                out.push_back(closestToAverage(pts, v));
            }
            else
            {
                const auto k = (startOffset(v, method) + round) % v.points.size();
                out.push_back(pts[v.points[k]]);
            }
        }
        if (out.size() == sizeBefore)
        {
            break;
        }
    }
    return out;
}

mp2p_icp::metric_map_t toMap(const std::vector<TPoint3Df>& pts)
{
    auto pc = mrpt::maps::CSimplePointsMap::Create();
    for (const auto& p : pts)
    {
        pc->insertPoint(p.x, p.y, p.z);
    }
    mp2p_icp::metric_map_t m;
    m.layers["raw"] = pc;
    return m;
}

std::vector<TPoint3Df> outputOf(const mp2p_icp::metric_map_t& m)
{
    const auto             pc = m.layer<mrpt::maps::CPointsMap>("out");
    std::vector<TPoint3Df> out(pc->size());
    for (std::size_t i = 0; i < out.size(); i++)
    {
        pc->getPointFast(i, out[i].x, out[i].y, out[i].z);
    }
    return out;
}

void assertSame(const std::vector<TPoint3Df>& a, const std::vector<TPoint3Df>& b)
{
    ASSERT_EQUAL_(a.size(), b.size());
    for (std::size_t i = 0; i < a.size(); i++)
    {
        ASSERT_EQUAL_(a[i].x, b[i].x);
        ASSERT_EQUAL_(a[i].y, b[i].y);
        ASSERT_EQUAL_(a[i].z, b[i].z);
    }
}

std::vector<TPoint3Df> sorted(std::vector<TPoint3Df> v)
{
    std::sort(
        v.begin(), v.end(),
        [](const TPoint3Df& a, const TPoint3Df& b)
        { return std::tie(a.x, a.y, a.z) < std::tie(b.x, b.y, b.z); });
    return v;
}

const std::vector<DecimateMethod> METHODS = {
    DecimateMethod::FirstPoint, DecimateMethod::ClosestToAverage, DecimateMethod::VoxelAverage,
    DecimateMethod::RotatingIndex};

void testAdaptive(
    mp2p_icp_filters::FilterDecimateAdaptive& filter, const std::vector<TPoint3Df>& pts,
    const char* name)
{
    for (const auto method : METHODS)
    {
        for (const std::size_t minPoints : {1, 3})
        {
            const auto voxels = voxelize(pts, minPoints);

            for (const std::size_t count :
                 {voxels.size() / 7 + 1, voxels.size(), voxels.size() * 2, pts.size() + 10})
            {
                mrpt::containers::yaml p;
                p["input_pointcloud_layer"]         = "raw";
                p["output_pointcloud_layer"]        = "out";
                p["voxel_size"]                     = VOXEL;
                p["desired_output_point_count"]     = count;
                p["minimum_input_points_per_voxel"] = minPoints;
                p["decimate_method"]                = mrpt::typemeta::enum2str(method);

                auto m = toMap(pts);
                filter.initialize(p);
                filter.filter(m);
                assertSame(outputOf(m), referenceAdaptive(pts, voxels, method, count));
            }
        }
    }
    std::cout << "[FilterDecimateAdaptive] " << name << ": OK\n";
}

/** The order of the output of this filter is that of its hash map, so it is not compared */
void testVoxels(
    mp2p_icp_filters::FilterDecimateVoxels& filter, const std::vector<TPoint3Df>& pts,
    const char* name)
{
    const auto voxels = voxelize(pts, 1);

    for (const auto method : {DecimateMethod::ClosestToAverage, DecimateMethod::VoxelAverage})
    {
        mrpt::containers::yaml p;
        p["input_pointcloud_layer"]  = "raw";
        p["output_pointcloud_layer"] = "out";
        p["voxel_filter_resolution"] = VOXEL;
        p["decimate_method"]         = mrpt::typemeta::enum2str(method);

        auto m = toMap(pts);
        filter.initialize(p);
        filter.filter(m);
        assertSame(
            sorted(outputOf(m)), sorted(referenceAdaptive(pts, voxels, method, voxels.size())));
    }
    std::cout << "[FilterDecimateVoxels] " << name << ": OK\n";
}

std::vector<TPoint3Df> randomCloud(std::size_t n, float halfSide)
{
    auto&                  rng = mrpt::random::getRandomGenerator();
    std::vector<TPoint3Df> pts(n);
    for (auto& p : pts)
    {
        p.x = rng.drawUniform<float>(-halfSide, halfSide);
        p.y = rng.drawUniform<float>(-halfSide, halfSide);
        p.z = rng.drawUniform<float>(-halfSide, halfSide);
    }
    return pts;
}
}  // namespace

int main()
{
    try
    {
        mrpt::random::getRandomGenerator().randomize(1234);

        // The same objects for all clouds: their buffers are reused between calls.
        mp2p_icp_filters::FilterDecimateAdaptive adaptive;
        mp2p_icp_filters::FilterDecimateVoxels   voxels;

        const std::vector<std::pair<const char*, std::vector<TPoint3Df>>> clouds = {
            {"dense", randomCloud(20000, 2.0f)},
            {"sparse", randomCloud(20000, 15.0f)},
            {"small", randomCloud(100, 1.0f)},
            {"dense, again", randomCloud(20000, 2.0f)}};

        for (const auto& [name, pts] : clouds)
        {
            testAdaptive(adaptive, pts, name);
            testVoxels(voxels, pts, name);
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
    return 0;
}
