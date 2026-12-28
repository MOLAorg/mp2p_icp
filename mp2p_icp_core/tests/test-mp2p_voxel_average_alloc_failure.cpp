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
 * @file   test-mp2p_voxel_average_alloc_failure.cpp
 * @brief  PointCloudToVoxelGridAverage is left empty, and can be used again, if memory runs out
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mp2p_icp_filters/PointCloudToVoxelGridAverage.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/random/RandomGenerators.h>

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <new>
#include <tuple>
#include <vector>

namespace
{
/// Allocations that will succeed before one fails. Negative: none fails.
std::atomic<long> allocationsBeforeFailure{-1};
}  // namespace

void* operator new(std::size_t n)
{
    const bool fails = allocationsBeforeFailure >= 0 && allocationsBeforeFailure-- == 0;
    void*      p     = fails ? nullptr : std::malloc(n == 0 ? 1 : n);
    if (p == nullptr)
    {
        throw std::bad_alloc();
    }
    return p;
}

void* operator new[](std::size_t n) { return ::operator new(n); }

void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { ::operator delete(p); }
void operator delete(void* p, [[maybe_unused]] std::size_t n) noexcept { ::operator delete(p); }
void operator delete[](void* p, [[maybe_unused]] std::size_t n) noexcept { ::operator delete(p); }

namespace
{
using Grid = mp2p_icp_filters::PointCloudToVoxelGridAverage;

/// Indices, average, number of points, and closest point
using Voxel = std::tuple<int32_t, int32_t, int32_t, float, float, float, uint32_t, uint32_t>;

std::vector<Voxel> contentsOf(const Grid& grid)
{
    std::vector<Voxel> out;
    grid.visit_voxels(
        [&](const Grid::indices_t& i, const Grid::voxel_t& v)
        {
            out.emplace_back(
                i.cx_, i.cy_, i.cz_, v.average.x, v.average.y, v.average.z, v.pointCount,
                v.closestToAverageIdx);
        });
    return out;
}

mrpt::maps::CSimplePointsMap randomCloud(std::size_t n)
{
    auto&                        rng = mrpt::random::getRandomGenerator();
    mrpt::maps::CSimplePointsMap pc;
    for (std::size_t i = 0; i < n; i++)
    {
        pc.insertPoint(
            rng.drawUniform<float>(-5.0f, 5.0f), rng.drawUniform<float>(-5.0f, 5.0f),
            rng.drawUniform<float>(-5.0f, 5.0f));
    }
    return pc;
}

/** Makes each of the allocations of processPointCloud() fail, one at a time */
void testFailures(bool usedBefore, bool findClosest)
{
    const auto few = randomCloud(500);
    const auto pts = randomCloud(5000);

    Grid reference;
    reference.setConfiguration(0.5f);
    reference.processPointCloud(pts, true);
    const auto expected = contentsOf(reference);

    long failures = 0;
    while (true)
    {
        Grid grid;
        grid.setConfiguration(0.5f);
        if (usedBefore)
        {
            grid.processPointCloud(few, true);
            ASSERT_GT_(grid.size(), 0U);
        }

        bool failed              = false;
        allocationsBeforeFailure = failures;
        try
        {
            grid.processPointCloud(pts, findClosest);
        }
        catch (const std::bad_alloc&)
        {
            failed = true;
        }
        allocationsBeforeFailure = -1;
        if (!failed)
        {
            break;
        }
        failures++;

        ASSERT_EQUAL_(grid.size(), 0U);
        ASSERT_(contentsOf(grid).empty());

        grid.processPointCloud(pts, true);
        ASSERT_(contentsOf(grid) == expected);
    }
    ASSERT_GT_(failures, 0);
    std::cout << "[voxel_average_alloc_failure] used before: " << usedBefore
              << ", closest points: " << findClosest << ": " << failures << " failures: OK\n";
}
}  // namespace

int main()
{
    try
    {
        mrpt::random::getRandomGenerator().randomize(1234);

        for (const bool usedBefore : {false, true})
        {
            for (const bool findClosest : {false, true})
            {
                testFailures(usedBefore, findClosest);
            }
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
    return 0;
}
