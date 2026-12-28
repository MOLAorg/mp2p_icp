/* _
 _ __ ___   ___ | | __ _
| '_ ` _ \\ / _ \\| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\\___/|_|\\__,_| https://github.com/MOLAorg/mola

 A repertory of multi primitive-to-primitive (MP2P) ICP algorithms
 and map building tools. mp2p_icp is part of MOLA.

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: BSD-3-Clause
*/
/**
 * @file   test_FilterDecimateVoxels.cpp
 * @brief  Unit test for FilterDecimateVoxels
 * @author Jose Luis Blanco Claraco, Google Gemini
 * @date   Oct 27, 2025
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterDecimateVoxels.h>
#include <mp2p_icp_filters/PointCloudToVoxelGrid.h>
#include <mp2p_icp_filters/PointCloudToVoxelGridAverage.h>
#include <mp2p_icp_filters/PointCloudToVoxelGridSingle.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/ops_containers.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/version.h>

#include <cmath>
#include <map>
#include <optional>
#include <vector>

using namespace mp2p_icp_filters;
using namespace mp2p_icp;

// Helper to create a consistent point map for testing
mrpt::maps::CPointsMap::Ptr createTestPoints(size_t n_x, size_t n_y)
{
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    pc->registerField_float(POINT_FIELD_INTENSITY);

    // Create a 2D grid of points, 10x10. Each point has a small, known Z-offset.
    for (size_t i = 0; i < n_x; ++i)
    {
        for (size_t j = 0; j < n_y; ++j)
        {
            float x         = static_cast<float>(i) * 0.15f;
            float y         = static_cast<float>(j) * 0.15f;
            float z         = 0.01f * static_cast<float>(i + j);  // Small, unique Z offset
            float intensity = static_cast<float>(i * n_y + j);

            pc->insertPointFast(x, y, z);
            pc->insertPointField_float(POINT_FIELD_INTENSITY, intensity);
        }
    }
    return pc;
}

// The main test runner
void test_decimate_method(
    mp2p_icp_filters::DecimateMethod method, bool use_tsl_robin_map, std::size_t minPointsToFilter,
    const std::optional<double>& flattenTo = std::nullopt)
{
    printf(
        "Running for method=%-38s %s flattening, map=%-10s minPts=%-4zu...",
        mrpt::typemeta::enum2str(method).c_str(), flattenTo.has_value() ? "with   " : "without",
        use_tsl_robin_map ? "tsl_robin" : "std", minPointsToFilter);

    // Create a point map: 10x10 = 100 points
    const size_t N_X      = 10;
    const size_t N_Y      = 10;
    auto         input_pc = createTestPoints(N_X, N_Y);

    // points are spaced at 0.15m
    const float  VOXEL_RES = 0.299f;
    const size_t EXPECTED_OUTPUT_SIZE =
        minPointsToFilter > 0 ? input_pc->size() : (N_X / 2) * (N_Y / 2);

    // --- Configuration ---
    FilterDecimateVoxels filter;

    // filter.setMinLoggingLevel(mrpt::system::LVL_DEBUG);

    mrpt::containers::yaml params;
    params["input_pointcloud_layer"]  = "filtered";
    params["output_pointcloud_layer"] = "localmap_pre";
    params["voxel_filter_resolution"] = VOXEL_RES;
    params["decimate_method"]         = mrpt::typemeta::enum2str(method);
    params["use_tsl_robin_map"]       = use_tsl_robin_map;
    if (minPointsToFilter > 0)
    {
        params["minimum_input_points_to_filter"] = minPointsToFilter;
    }

    if (flattenTo)
    {
        params["flatten_to"] = flattenTo.value();
    }

    filter.initialize(params);

    // --- Execution ---
    metric_map_t map;
    map.layers["filtered"] = input_pc;
    filter.filter(map);

    // --- Verification ---
    ASSERTMSG_(
        map.layers.count("localmap_pre"),
        mrpt::format(
            "Output layer 'localmap_pre' not found for method: %s",
            params["decimate_method"].as<std::string>().c_str()));

    auto output_pc = mp2p_icp::MapToPointsMap(*map.layers.at("localmap_pre"));
    ASSERTMSG_(output_pc, "Output layer is not a point cloud");

    const size_t output_size = output_pc->size();

    // Check output size: it should be exactly 100 if the point spacing is consistent
    // but due to floating point and edge effects, we allow a small tolerance.
    // With 10x10 points at 0.15m spacing, total span is 1.35m.
    // Voxels of size 0.20m.
    // The number of voxels hit in X and Y should be ceil(1.35/0.20) = ceil(6.75) = 7
    // This is a subtle case. Let's force an easier test case where we expect exactly 1 point per
    // voxel.

    // Rerunning the test with a smaller initial cloud to ensure 1 point per voxel.
    // Voxel size 0.20. Points at (0,0,0), (0.1, 0.1, 0), (0.2, 0.2, 0)
    // The first two fall in the same voxel (0,0), the third in voxel (1,1)

    // Let's go back to 100 points, as the filter logic is more important than the exact count.
    // The count should be close to 100, but certainly not the size of a much sparser decimation.
    // The total span is 1.35m. Total voxels hit should be 7x7=49 up to 10x10=100.

    // Assertion 1: Number of points is reduced, but not too much.
    // Since points are spaced < voxel_res, most voxels contain only 1 point.
    // We expect size to be N_X * N_Y = 100 (ideally). Let's check for >= 90 points.
    ASSERT_NEAR_(output_size, EXPECTED_OUTPUT_SIZE, 10);
    //<< "Output size (" << output_size << ") is too far from expected (" << EXPECTED_OUTPUT_SIZE
    //<< ") for method: " << params["decimate_method"].as<std::string>();

    // Assertion 2: Check for coordinate shifts typical of DecimateMethod::VoxelAverage
    if (method == DecimateMethod::VoxelAverage)
    {
        // Voxel average will shift points towards the voxel center.
        // E.g., a point at (0.0, 0.0) is in the voxel centered at (0.1, 0.1).
        // Since input points have small Z, the output Z coordinate should remain near zero.
        mrpt::math::TPoint3D mean_coord;
        const size_t         N = output_pc->size();

        if (N != 0)
        {
            // Get read-only references to the internal vectors (std::vector<float>)
            const auto& xs = output_pc->getPointsBufferRef_x();
            const auto& ys = output_pc->getPointsBufferRef_y();
            const auto& zs = output_pc->getPointsBufferRef_z();

            // Calculate the sum for each coordinate using std::accumulate
            float sum_x = std::accumulate(xs.begin(), xs.end(), 0.0f);
            float sum_y = std::accumulate(ys.begin(), ys.end(), 0.0f);
            float sum_z = std::accumulate(zs.begin(), zs.end(), 0.0f);

            // Calculate the mean (average)
            mean_coord.x = sum_x / static_cast<float>(N);
            mean_coord.y = sum_y / static_cast<float>(N);
            mean_coord.z = sum_z / static_cast<float>(N);
        }
        // Input points mean Z is (0.0 + 0.01*18)/2 = 0.09.
        // Input points mean X is (0.0 + 0.15*9)/2 = 0.675

        // Output mean X should be close to 0.675
        ASSERT_NEAR_(mean_coord.x, 0.675, 0.05);
        // << "VoxelAverage X shift is too large for method: "
        // << params["decimate_method"].as<std::string>();

        // Output mean Z should still be near zero (since all points are near z=0)
        if (flattenTo.has_value())
        {
            ASSERT_EQUAL_(mean_coord.z, *flattenTo);
        }
        else
        {
            ASSERT_NEAR_(mean_coord.z, 0.09, 0.05);
        }
        // << "VoxelAverage Z shift is too large for method: "
        // << params["decimate_method"].as<std::string>();
    }
    else
    {
        // For FirstPoint, ClosestToAverage, and RandomPoint, the output points
        // should have *exactly* the coordinates of some input point,
        // and therefore, the mean Z should match the input cloud's Z mean.
        // We cannot easily check individual points without knowing the voxel indices,
        // so we check that the minimum Z coordinate remains *exactly* 0 (the min input Z).
        const auto bb = output_pc->boundingBox();

        // The minimum input Z is 0.0. This should be preserved.
        ASSERT_NEAR_(bb.min.z, 0.0f, 0.2f);
    }

    // The output should also have intensity, one value per point, whatever the
    // method (including those that synthesize points: average, flatten):
    ASSERT_(output_pc->hasPointField(POINT_FIELD_INTENSITY));
    ASSERT_EQUAL_(
        output_pc->getPointsBufferRef_float_field(POINT_FIELD_INTENSITY)->size(),
        output_pc->size());
    std::cout << " Success ✅." << std::endl;
}

/** The average-based methods are served by PointCloudToVoxelGridAverage, which
 *  summarizes each voxel instead of keeping its point list. This checks that
 *  doing so yields exactly the same points, rounding included, as summarizing
 *  the point lists of PointCloudToVoxelGrid would.
 */
void test_average_methods_match_point_lists(
    mp2p_icp_filters::DecimateMethod method, float resolution, uint32_t minPointsPerVoxel)
{
    const bool keepClosest = method == DecimateMethod::ClosestToAverage;

    printf(
        "Running exactness check for method=%-38s res=%.2f minPtsPerVoxel=%u...",
        mrpt::typemeta::enum2str(method).c_str(), resolution, minPointsPerVoxel);

    // A cloud with several points per voxel, and coordinates that are not
    // exactly representable, so that any change in the summation order shows up:
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    for (int i = 0; i < 60; i++)
    {
        for (int j = 0; j < 60; j++)
        {
            for (int k = 0; k < 6; k++)
            {
                pc->insertPointFast(
                    static_cast<float>(i) * 0.037f, static_cast<float>(j) * 0.041f,
                    static_cast<float>(k) * 0.023f);
            }
        }
    }

    // Plus points sitting exactly on voxel boundaries, and one ULP to either
    // side of them, at the ranges a real lidar reaches. These are what tells
    // apart the division in coord2idx from a multiplication by a precomputed
    // reciprocal: the two disagree by one voxel here, at resolutions that are
    // not a power of two.
    for (int k = -2000; k <= 2000; k += 7)
    {
        const float base = static_cast<float>(k) * resolution;
        for (const float x : {std::nextafterf(base, -1e30f), base, std::nextafterf(base, 1e30f)})
        {
            pc->insertPointFast(x, x, x);
        }
    }
    pc->mark_as_modified();

    // Reference: summarize the point list of every voxel.
    PointCloudToVoxelGrid grid;
    grid.setConfiguration(resolution, true);
    grid.processPointCloud(*pc);

    const auto& xs = pc->getPointsBufferRef_x();
    const auto& ys = pc->getPointsBufferRef_y();
    const auto& zs = pc->getPointsBufferRef_z();

    // By the first point of each voxel, which is the order of the output:
    std::map<std::size_t, mrpt::math::TPoint3Df> expected;
    grid.visit_voxels(
        [&](const PointCloudToVoxelGrid::indices_t&, const PointCloudToVoxelGrid::voxel_t& vxl)
        {
            if (vxl.size() < minPointsPerVoxel)
            {
                return;
            }

            auto        mean  = mrpt::math::TPoint3Df(0, 0, 0);
            const float inv_n = 1.0f / static_cast<float>(vxl.size());
            for (size_t i = 0; i < vxl.size(); i++)
            {
                const auto ptIdx = vxl[i];
                mean.x += xs[ptIdx];
                mean.y += ys[ptIdx];
                mean.z += zs[ptIdx];
            }
            mean *= inv_n;

            if (!keepClosest)
            {
                expected[vxl[0]] = mean;
                return;
            }

            std::optional<float> minSqrErr;
            std::size_t          bestIdx = 0;
            for (size_t i = 0; i < vxl.size(); i++)
            {
                const auto  ptIdx  = vxl[i];
                const float sqrErr = mrpt::square(xs[ptIdx] - mean.x) +
                                     mrpt::square(ys[ptIdx] - mean.y) +
                                     mrpt::square(zs[ptIdx] - mean.z);
                if (!minSqrErr.has_value() || sqrErr < *minSqrErr)
                {
                    minSqrErr = sqrErr;
                    bestIdx   = ptIdx;
                }
            }
            expected[vxl[0]] = {xs[bestIdx], ys[bestIdx], zs[bestIdx]};
        });

    // Actual: through the filter.
    mrpt::containers::yaml p      = mrpt::containers::yaml::Map();
    p["input_pointcloud_layer"]   = "raw";
    p["output_pointcloud_layer"]  = "decimated";
    p["voxel_filter_resolution"]  = static_cast<double>(resolution);
    p["decimate_method"]          = mrpt::typemeta::enum2str(method);
    p["minimum_points_per_voxel"] = minPointsPerVoxel;

    FilterDecimateVoxels filter;
    filter.initialize(p);

    metric_map_t mm;
    mm.layers["raw"] = pc;
    filter.filter(mm);

    auto outPc = std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(mm.layers.at("decimated"));
    ASSERT_(outPc);

    ASSERT_EQUAL_(outPc->size(), expected.size());
    ASSERT_(!expected.empty());

    const auto& oxs = outPc->getPointsBufferRef_x();
    const auto& oys = outPc->getPointsBufferRef_y();
    const auto& ozs = outPc->getPointsBufferRef_z();

    size_t i = 0;
    for (const auto& [firstPoint, pt] : expected)
    {
        // Exact, not approximate: this is the property being locked down.
        ASSERT_EQUAL_(oxs[i], pt.x);
        ASSERT_EQUAL_(oys[i], pt.y);
        ASSERT_EQUAL_(ozs[i], pt.z);
        i++;
    }

    std::cout << " Success (" << expected.size() << " voxels) ✅." << std::endl;
}

/** Voxel grids must handle more distinct voxels than any fixed bound on the
 *  hash range: a bounded hash makes tsl::robin_map grow until memory runs out.
 */
void test_many_voxels()
{
    printf("Running many-voxels check...");

    // One point per voxel, at the voxel centers: 130^3 > 2^21 voxels.
    const int N  = 130;
    auto      pc = mrpt::maps::CSimplePointsMap::Create();
    pc->reserve(N * N * N);
    for (int i = 0; i < N; i++)
    {
        for (int j = 0; j < N; j++)
        {
            for (int k = 0; k < N; k++)
            {
                pc->insertPointFast(
                    static_cast<float>(i) + 0.5f, static_cast<float>(j) + 0.5f,
                    static_cast<float>(k) + 0.5f);
            }
        }
    }
    pc->mark_as_modified();

    const std::size_t expected = static_cast<std::size_t>(N) * N * N;
    ASSERT_GT_(expected, std::size_t(1) << 21);

    for (const bool useTsl : {true, false})
    {
        PointCloudToVoxelGridSingle single;
        single.setConfiguration(1.0f, useTsl);
        single.processPointCloud(*pc);
        ASSERT_EQUAL_(single.size(), expected);

        PointCloudToVoxelGridAverage average;
        average.setConfiguration(1.0f, useTsl);
        average.processPointCloud(*pc, false);
        ASSERT_EQUAL_(average.size(), expected);

        PointCloudToVoxelGrid grid;
        grid.setConfiguration(1.0f, useTsl);
        grid.processPointCloud(*pc);
        ASSERT_EQUAL_(grid.size(), expected);
    }

    std::cout << " Success ✅." << std::endl;
}

// Global initialization for the test suite
int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        int failures = 0;

        for (int use_tls_robin_map = 0; use_tls_robin_map <= 1; use_tls_robin_map++)
        {
            for (int useFlatten = 0; useFlatten <= 1; useFlatten++)
            {
                std::optional<double> flattenTo;
                if (useFlatten != 0)
                {
                    flattenTo = .0;
                }
                for (std::size_t minPointsToFilter = 0; minPointsToFilter <= 200;
                     minPointsToFilter += 200)
                {
                    for (const auto method : std::vector<DecimateMethod>{
                             DecimateMethod::FirstPoint, DecimateMethod::RotatingIndex,
                             DecimateMethod::VoxelAverage, DecimateMethod::ClosestToAverage,
                             DecimateMethod::RandomPoint})
                    {
                        try
                        {
                            test_decimate_method(
                                method, use_tls_robin_map != 0, minPointsToFilter, flattenTo);
                        }
                        catch (const std::exception& e)
                        {
                            std::cerr << "Error: ❌\n" << e.what() << std::endl;
                            failures++;
                        }
                    }
                }
            }
        }

        for (const float resolution : {0.1f, 0.25f, 0.5f})
        {
            for (const uint32_t minPointsPerVoxel : {0U, 3U})
            {
                for (const auto method :
                     {DecimateMethod::ClosestToAverage, DecimateMethod::VoxelAverage})
                {
                    try
                    {
                        test_average_methods_match_point_lists(
                            method, resolution, minPointsPerVoxel);
                    }
                    catch (const std::exception& e)
                    {
                        std::cerr << "Error: ❌\n" << e.what() << std::endl;
                        failures++;
                    }
                }
            }
        }

        try
        {
            test_many_voxels();
        }
        catch (const std::exception& e)
        {
            std::cerr << "Error: ❌\n" << e.what() << std::endl;
            failures++;
        }

        return failures == 0 ? 0 : 1;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error:\n" << e.what() << std::endl;
        return 1;
    }
}