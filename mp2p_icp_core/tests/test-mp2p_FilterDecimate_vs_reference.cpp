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
#include <mp2p_icp_filters/PointCloudToVoxelGridAverage.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/typemeta/TEnumType.h>

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <tuple>
#include <vector>

namespace
{
using mp2p_icp_filters::DecimateMethod;
using mrpt::math::TPoint3Df;

constexpr float VOXEL     = 0.5f;
constexpr auto  INTENSITY = "intensity";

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

    // Coordinates that are not finite go to the lowest index:
    const auto idx = [](float v)
    {
        return std::isfinite(v) ? static_cast<int>(std::floor(v / VOXEL))
                                : std::numeric_limits<int>::min();
    };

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

std::size_t closestToAverage(const std::vector<TPoint3Df>& pts, const Voxel& v)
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
    return best;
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
                out.push_back(pts[closestToAverage(pts, v)]);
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
                out.push_back(pts[closestToAverage(pts, v)]);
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

/** An output point, and the input point its fields come from */
struct Picked
{
    TPoint3Df pt;
    float     index = 0;
};

/** One point per voxel, or per (x,y) cell if flattening, in order of first appearance */
std::vector<Picked> referenceVoxels(
    const std::vector<TPoint3Df>& pts, DecimateMethod method, std::size_t minPoints,
    const std::optional<float>& flattenTo)
{
    std::vector<Picked>            out;
    std::set<std::tuple<int, int>> usedCells;

    for (const auto& v : voxelize(pts, minPoints))
    {
        const auto [x, y, z] = v.key;
        if (flattenTo && !usedCells.emplace(x, y).second)
        {
            continue;
        }
        const auto closest = closestToAverage(pts, v);

        auto& p = out.emplace_back();
        p.index = static_cast<float>(closest);
        p.pt    = method == DecimateMethod::VoxelAverage ? averageOf(pts, v) : pts[closest];
        if (flattenTo)
        {
            p.pt.z = *flattenTo;
        }
    }
    return out;
}

/** A cloud with the index of each point in its intensity field */
mrpt::maps::CGenericPointsMap::Ptr toIndexedCloud(const std::vector<TPoint3Df>& pts)
{
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    pc->registerField_float(INTENSITY);
    for (std::size_t i = 0; i < pts.size(); i++)
    {
        pc->insertPointFast(pts[i].x, pts[i].y, pts[i].z);
        pc->insertPointField_float(INTENSITY, static_cast<float>(i));
    }
    return pc;
}

void assertSame(const mp2p_icp::metric_map_t& m, const std::vector<Picked>& expected)
{
    const auto  pts = outputOf(m);
    const auto* index =
        m.layer<mrpt::maps::CPointsMap>("out")->getPointsBufferRef_float_field(INTENSITY);

    ASSERT_EQUAL_(pts.size(), expected.size());
    ASSERT_(index != nullptr);
    ASSERT_EQUAL_(index->size(), expected.size());
    for (std::size_t i = 0; i < pts.size(); i++)
    {
        ASSERT_EQUAL_(pts[i].x, expected[i].pt.x);
        ASSERT_EQUAL_(pts[i].y, expected[i].pt.y);
        ASSERT_EQUAL_(pts[i].z, expected[i].pt.z);
        ASSERT_EQUAL_((*index)[i], expected[i].index);
    }
}

mrpt::containers::yaml voxelsParams(DecimateMethod method)
{
    mrpt::containers::yaml p;
    p["input_pointcloud_layer"]  = "raw";
    p["output_pointcloud_layer"] = "out";
    p["voxel_filter_resolution"] = VOXEL;
    p["decimate_method"]         = mrpt::typemeta::enum2str(method);
    return p;
}

const std::vector<DecimateMethod> AVERAGE_METHODS = {
    DecimateMethod::ClosestToAverage, DecimateMethod::VoxelAverage};

void testVoxels(
    mp2p_icp_filters::FilterDecimateVoxels& filter, const std::vector<TPoint3Df>& pts,
    const char* name)
{
    for (const auto method : AVERAGE_METHODS)
    {
        for (const std::size_t minPoints : {0, 1, 3, 1000000})
        {
            for (const std::optional<float> flattenTo :
                 {std::optional<float>(), std::optional<float>(0.25f)})
            {
                for (const bool useRobinMap : {true, false})
                {
                    auto p                        = voxelsParams(method);
                    p["minimum_points_per_voxel"] = minPoints;
                    p["use_tsl_robin_map"]        = useRobinMap;
                    if (flattenTo)
                    {
                        p["flatten_to"] = *flattenTo;
                    }

                    mp2p_icp::metric_map_t m;
                    m.layers["raw"] = toIndexedCloud(pts);
                    filter.params   = {};
                    filter.initialize(p);
                    filter.filter(m);
                    assertSame(m, referenceVoxels(pts, method, minPoints, flattenTo));
                }
            }
        }
    }
    std::cout << "[FilterDecimateVoxels] " << name << ": OK\n";
}

/** One filter for several clouds, initialized only once: nothing may be left between them */
void testVoxelsReused(const std::vector<std::vector<TPoint3Df>>& clouds)
{
    for (const auto method : AVERAGE_METHODS)
    {
        mp2p_icp_filters::FilterDecimateVoxels filter;
        filter.initialize(voxelsParams(method));

        for (const auto& pts : clouds)
        {
            mp2p_icp::metric_map_t m;
            m.layers["raw"] = toIndexedCloud(pts);
            filter.filter(m);
            assertSame(m, referenceVoxels(pts, method, 0, {}));
        }
    }
    std::cout << "[FilterDecimateVoxels] initialized once for all clouds: OK\n";
}

/** Points that are not finite have voxels of their own, and do not change the other ones */
void testVoxelsNotFinite(std::vector<TPoint3Df> pts)
{
    constexpr float INF   = std::numeric_limits<float>::infinity();
    constexpr float NaN   = std::numeric_limits<float>::quiet_NaN();
    std::size_t     count = 0;
    for (std::size_t i = 0; i < pts.size(); i += 50)
    {
        const float bad                = std::array<float, 3>{NaN, INF, -INF}[count % 3];
        auto&       pt                 = pts[i];
        (count % 2 == 0 ? pt.x : pt.z) = bad;
        count++;
    }

    for (const auto method : AVERAGE_METHODS)
    {
        mp2p_icp::metric_map_t m;
        m.layers["raw"] = toIndexedCloud(pts);
        mp2p_icp_filters::FilterDecimateVoxels filter;
        filter.initialize(voxelsParams(method));
        filter.filter(m);

        const auto  out      = outputOf(m);
        const auto  expected = referenceVoxels(pts, method, 0, {});
        const auto& index =
            *m.layer<mrpt::maps::CPointsMap>("out")->getPointsBufferRef_float_field(INTENSITY);

        std::size_t notFinite = 0;
        ASSERT_EQUAL_(out.size(), expected.size());
        for (std::size_t i = 0; i < out.size(); i++)
        {
            const auto& e = expected[i].pt;
            if (!std::isfinite(e.x) || !std::isfinite(e.y) || !std::isfinite(e.z))
            {
                // No point is the closest one to such an average, so the choice is not checked.
                notFinite++;
                continue;
            }
            ASSERT_(out[i] == e);
            ASSERT_EQUAL_(index[i], expected[i].index);
        }
        ASSERT_GT_(notFinite, 0U);
        ASSERT_GT_(out.size(), notFinite);
    }
    std::cout << "[FilterDecimateVoxels] points that are not finite: OK\n";
}

/** The output goes after the points that its layer already has, and after those of the input
 *  layers which are too small to be decimated. Only one layer can be decimated. */
void testVoxelsSeveralLayers(const std::vector<TPoint3Df>& pts, const std::vector<TPoint3Df>& few)
{
    for (const auto method : AVERAGE_METHODS)
    {
        auto p                      = voxelsParams(method);
        p["input_pointcloud_layer"] = mrpt::containers::yaml::Sequence({"few", "raw"});

        mp2p_icp::metric_map_t m;
        m.layers["raw"] = toIndexedCloud(pts);
        m.layers["few"] = toIndexedCloud(few);
        m.layers["out"] = toIndexedCloud(few);

        mp2p_icp_filters::FilterDecimateVoxels filter;
        filter.initialize(p);
        bool thrown = false;
        try
        {
            filter.filter(m);
        }
        catch (const std::exception&)
        {
            thrown = true;
        }
        ASSERT_(thrown);
        ASSERT_EQUAL_(m.layer<mrpt::maps::CPointsMap>("out")->size(), few.size());

        p["minimum_input_points_to_filter"] = few.size();
        filter.initialize(p);
        filter.filter(m);

        std::vector<Picked> expected;
        for (int copy = 0; copy < 2; copy++)
        {
            for (std::size_t i = 0; i < few.size(); i++)
            {
                expected.push_back({few[i], static_cast<float>(i)});
            }
        }
        const auto decimated = referenceVoxels(pts, method, 0, {});
        expected.insert(expected.end(), decimated.begin(), decimated.end());
        assertSame(m, expected);
    }
    std::cout << "[FilterDecimateVoxels] several layers: OK\n";
}

/** Each cloud replaces the former one, also without clear() */
void testGrid(
    mp2p_icp_filters::PointCloudToVoxelGridAverage& grid, const std::vector<TPoint3Df>& pts,
    bool findClosest)
{
    using Grid = mp2p_icp_filters::PointCloudToVoxelGridAverage;

    const auto voxels = voxelize(pts, 1);

    grid.processPointCloud(*toIndexedCloud(pts), findClosest);
    ASSERT_EQUAL_(grid.size(), voxels.size());

    std::size_t n = 0;
    grid.visit_voxels(
        [&](const Grid::indices_t& idx, const Grid::voxel_t& vxl)
        {
            const auto& v = voxels.at(n++);
            ASSERT_(v.key == std::make_tuple(idx.cx_, idx.cy_, idx.cz_));
            ASSERT_EQUAL_(vxl.pointCount, v.points.size());
            ASSERT_(vxl.average == averageOf(pts, v));
            if (findClosest)
            {
                ASSERT_EQUAL_(vxl.closestToAverageIdx, closestToAverage(pts, v));
            }
        });
    ASSERT_EQUAL_(n, voxels.size());
}

void testGridReuse(const std::vector<TPoint3Df>& pts, const std::vector<TPoint3Df>& few)
{
    mp2p_icp_filters::PointCloudToVoxelGridAverage grid;
    grid.setConfiguration(VOXEL);

    // The closest points are asked for several times in a row, and also after not doing it:
    for (const bool findClosest : {true, false, true})
    {
        testGrid(grid, few, findClosest);
        testGrid(grid, pts, findClosest);
        testGrid(grid, pts, findClosest);
        testGrid(grid, few, findClosest);
        testGrid(grid, {}, findClosest);
        testGrid(grid, pts, findClosest);
    }

    grid.clear();
    ASSERT_EQUAL_(grid.size(), 0U);
    grid.visit_voxels([](const auto&, const auto&) { THROW_EXCEPTION("Not empty"); });
    std::cout << "[PointCloudToVoxelGridAverage] reused object: OK\n";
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

        // The same objects for all clouds. Only the first one keeps its buffers when it is
        // initialized again; for the second one, see testVoxelsReused().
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

        const auto& dense  = clouds.at(0).second;
        const auto& sparse = clouds.at(1).second;
        const auto& small  = clouds.at(2).second;
        const auto& dense2 = clouds.at(3).second;

        testVoxels(voxels, {}, "empty cloud");
        testVoxels(voxels, {{-1.2f, 3.4f, 5.6f}}, "one point");
        testVoxelsReused({small, dense, dense2, dense2, sparse, {}, dense, small});
        testVoxelsNotFinite(dense);
        testVoxelsSeveralLayers(dense, small);
        testGridReuse(dense, small);
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
    return 0;
}
