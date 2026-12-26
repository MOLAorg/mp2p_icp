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
 * @file   test-mp2p_VoxelNumbering.cpp
 * @brief  Unit tests for VoxelNumbering, against a plain implementation
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mrpt/core/exceptions.h>
#include <mrpt/random/RandomGenerators.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <tuple>
#include <vector>

// Private header of the library:
#include "../mp2p_icp_filters/src/VoxelNumbering.h"

namespace
{
using mp2p_icp_filters::internal::VoxelNumbering;

struct Cloud
{
    std::vector<float> x;
    std::vector<float> y;
    std::vector<float> z;

    void add(float px, float py, float pz)
    {
        x.push_back(px);
        y.push_back(py);
        z.push_back(pz);
    }
};

/** Compares the numbering with that of one look-up per point in a std::map */
void check(VoxelNumbering& vn, const Cloud& c, float resolution, const char* name)
{
    using key_t = std::tuple<int32_t, int32_t, int32_t>;

    std::map<key_t, uint32_t>          numberOf;
    std::vector<key_t>                 keys;
    std::vector<std::vector<uint32_t>> pointsOf;

    const auto idx = [&](float v)
    {
        const double q = std::floor(v / resolution);
        // Also false for NaN:
        const bool fits =
            q >= std::numeric_limits<int32_t>::min() && q <= std::numeric_limits<int32_t>::max();
        return fits ? static_cast<int32_t>(q) : std::numeric_limits<int32_t>::min();
    };

    vn.run(c.x.data(), c.y.data(), c.z.data(), c.x.size(), resolution);
    ASSERT_EQUAL_(vn.voxelOfPoint().size(), c.x.size());

    for (uint32_t i = 0; i < c.x.size(); i++)
    {
        const key_t k(idx(c.x[i]), idx(c.y[i]), idx(c.z[i]));

        const auto [it, isNew] = numberOf.try_emplace(k, static_cast<uint32_t>(keys.size()));
        if (isNew)
        {
            keys.push_back(k);
            pointsOf.emplace_back();
        }
        pointsOf[it->second].push_back(i);
        ASSERT_EQUAL_(vn.voxelOfPoint()[i], it->second);
    }

    ASSERT_EQUAL_(vn.size(), keys.size());
    ASSERT_EQUAL_(vn.keys().size(), keys.size());
    ASSERT_EQUAL_(vn.firstPoint().size(), keys.size());
    ASSERT_EQUAL_(vn.pointCount().size(), keys.size());

    std::vector<uint32_t> offsets;
    std::vector<uint32_t> indices;
    vn.listPoints(offsets, indices);
    ASSERT_EQUAL_(offsets.size(), keys.size() + 1);
    ASSERT_EQUAL_(indices.size(), c.x.size());
    ASSERT_EQUAL_(offsets.front(), 0U);
    ASSERT_EQUAL_(offsets.back(), c.x.size());

    for (std::size_t v = 0; v < keys.size(); v++)
    {
        const auto& k = vn.keys()[v];
        ASSERT_(key_t(k.x, k.y, k.z) == keys[v]);
        ASSERT_EQUAL_(vn.firstPoint()[v], pointsOf[v].front());
        ASSERT_EQUAL_(vn.pointCount()[v], pointsOf[v].size());

        const std::vector<uint32_t> listed(
            indices.begin() + offsets[v], indices.begin() + offsets[v + 1]);
        ASSERT_(listed == pointsOf[v]);
    }
    std::cout << "[VoxelNumbering] " << name << ": " << c.x.size() << " points, " << vn.size()
              << " voxels: OK\n";
}

Cloud randomCloud(std::size_t n, float halfSide)
{
    auto& rng = mrpt::random::getRandomGenerator();
    Cloud c;
    for (std::size_t i = 0; i < n; i++)
    {
        c.add(
            rng.drawUniform<float>(-halfSide, halfSide),
            rng.drawUniform<float>(-halfSide, halfSide),
            rng.drawUniform<float>(-halfSide, halfSide));
    }
    return c;
}
}  // namespace

int main()
{
    try
    {
        mrpt::random::getRandomGenerator().randomize(1234);

        // The same object for all the clouds, as filters do: nothing may be left from the
        // previous one, and the table has to grow from the size that suited it.
        VoxelNumbering vn;

        check(vn, {}, 0.5f, "empty cloud, first call");
        check(vn, randomCloud(1, 10.0f), 0.5f, "one point");
        check(vn, randomCloud(50000, 100.0f), 0.5f, "sparse, the table grows");
        check(vn, randomCloud(50000, 2.0f), 0.5f, "many points per voxel");
        check(vn, {}, 0.5f, "empty cloud, after others");
        check(vn, randomCloud(255, 5.0f), 0.3f, "one point less than a block");
        check(vn, randomCloud(256, 5.0f), 0.3f, "one block");
        check(vn, randomCloud(257, 5.0f), 0.3f, "one point more than a block");

        // Coordinates on the borders of the voxels, on both sides of zero:
        {
            Cloud c;
            for (int i = -40; i <= 40; i++)
            {
                const float v = 0.25f * static_cast<float>(i);
                c.add(v, -v, 0.0f);
                c.add(std::nextafter(v, -1e3f), v, -0.0f);
                c.add(std::nextafter(v, 1e3f), v, v);
            }
            check(vn, c, 0.5f, "borders of voxels");
        }

        // Voxels whose coordinates only differ in their high bits, prone to share a slot:
        {
            Cloud c;
            for (int rep = 0; rep < 2; rep++)
            {
                for (int i = -8; i < 8; i++)
                {
                    for (int j = -8; j < 8; j++)
                    {
                        c.add(
                            static_cast<float>(i * (1 << 16)), static_cast<float>(j * (1 << 16)),
                            static_cast<float>((i + j) * (1 << 17)));
                    }
                }
            }
            check(vn, c, 1.0f, "distant voxels");
        }

        // Coordinates that are not finite, or do not fit in an index, among normal ones:
        {
            constexpr float INF = std::numeric_limits<float>::infinity();
            constexpr float NaN = std::numeric_limits<float>::quiet_NaN();

            Cloud c = randomCloud(300, 5.0f);
            for (const float v :
                 {-INF, -1e20f, -3e9f, -2147483648.0f, -2147483520.0f, 2147483520.0f, 2147483648.0f,
                  3e9f, INF, NaN})
            {
                c.add(v, 1.0f, 1.0f);
                c.add(1.0f, v, v);
            }
            check(vn, c, 1.0f, "out of range");
        }

        // A line of voxels, visited back and forth:
        {
            Cloud c;
            for (int i = 0; i < 6000; i++)
            {
                const int k = i < 3000 ? i : 5999 - i;
                c.add(static_cast<float>(k) - 1500.0f, 0.5f, 0.5f);
            }
            check(vn, c, 1.0f, "line, back and forth");
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
    return 0;
}
