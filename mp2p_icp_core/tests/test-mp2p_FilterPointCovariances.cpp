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
 * @file   test-mp2p_FilterPointCovariances.cpp
 * @brief  Unit tests for FilterPointCovariances
 * @author Jose Luis Blanco Claraco
 * @date   Dec 2, 2026
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterPointCovariances.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <random>
#include <vector>

using namespace mp2p_icp_filters;

namespace
{
constexpr uint32_t KNN      = 20;
constexpr float    RADIUS   = 2.0f;
constexpr uint32_t MIN_NEIG = 5;
constexpr double   FLOOR    = 1e-4;

FilterPointCovariances makeFilter()
{
    FilterPointCovariances filter;
    mrpt::containers::yaml p;
    p["pointcloud_layer"]    = "pts";
    p["knn"]                 = KNN;
    p["max_search_distance"] = RADIUS;
    p["min_neighbors"]       = MIN_NEIG;
    p["eigenvalue_floor"]    = FLOOR;
    filter.initialize(p);
    return filter;
}

Eigen::Matrix3d fieldCov(const mrpt::maps::CPointsMap& pc, size_t i)
{
    const auto f = [&](const char* name) { return (*pc.getPointsBufferRef_float_field(name))[i]; };
    Eigen::Matrix3d C;
    C << f("cov_xx"), f("cov_xy"), f("cov_xz"), f("cov_xy"), f("cov_yy"), f("cov_yz"), f("cov_xz"),
        f("cov_yz"), f("cov_zz");
    return C;
}

// Against a brute-force k-NN and covariance, on a noisy tilted plane plus
// a few isolated points.
void test_vs_brute_force()
{
    std::mt19937                           rng(9);
    std::uniform_real_distribution<double> U(-3.0, 3.0);
    std::normal_distribution<double>       N(0.0, 0.01);

    auto                         pc = mrpt::maps::CGenericPointsMap::Create();
    std::vector<Eigen::Vector3d> pts;
    for (int i = 0; i < 400; i++)
    {
        const double          x = U(rng);
        const double          y = U(rng);
        const Eigen::Vector3d p(x, y, 0.2 * x - 0.1 * y + N(rng));
        pts.push_back(p);
    }
    // Isolated points, far from everything:
    for (int i = 0; i < 3; i++)
    {
        pts.emplace_back(50.0 + 10.0 * i, 0, 0);
    }
    for (const auto& p : pts)
    {
        pc->insertPoint(float(p.x()), float(p.y()), float(p.z()));
    }

    mp2p_icp::metric_map_t m;
    m.layers["pts"] = pc;
    makeFilter().filter(m);

    for (size_t i = 0; i < pts.size(); i++)
    {
        // Brute force, from the stored (float) coordinates:
        std::vector<std::pair<double, size_t>> d;
        for (size_t j = 0; j < pts.size(); j++)
        {
            float x = 0;
            float y = 0;
            float z = 0;
            pc->getPoint(j, x, y, z);
            float xi = 0;
            float yi = 0;
            float zi = 0;
            pc->getPoint(i, xi, yi, zi);
            const double dd = Eigen::Vector3d(x - xi, y - yi, z - zi).squaredNorm();
            if (dd <= double(RADIUS) * RADIUS)
            {
                d.emplace_back(dd, j);
            }
        }
        std::sort(d.begin(), d.end());
        if (d.size() > KNN)
        {
            d.resize(KNN);
        }

        const Eigen::Matrix3d C = fieldCov(*pc, i);
        if (d.size() < MIN_NEIG)
        {
            ASSERT_EQUAL_(C.cwiseAbs().maxCoeff(), 0.0);
            continue;
        }

        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto& [dd, j] : d)
        {
            float x = 0;
            float y = 0;
            float z = 0;
            pc->getPoint(j, x, y, z);
            mean += Eigen::Vector3d(x, y, z);
        }
        mean /= double(d.size());
        Eigen::Matrix3d S = Eigen::Matrix3d::Zero();
        for (const auto& [dd, j] : d)
        {
            float x = 0;
            float y = 0;
            float z = 0;
            pc->getPoint(j, x, y, z);
            const Eigen::Vector3d e = Eigen::Vector3d(x, y, z) - mean;
            S += e * e.transpose();
        }
        S /= double(d.size());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(S);
        const Eigen::Vector3d                          ev = es.eigenvalues().cwiseMax(FLOOR);
        const Eigen::Matrix3d                          expected =
            es.eigenvectors() * ev.asDiagonal() * es.eigenvectors().transpose();

        ASSERT_LT_((C - expected).cwiseAbs().maxCoeff(), 1e-6 + 1e-4 * expected.norm());

        // Metric: the thickness of a 1 cm noisy plane, floored at 1e-4 m^2.
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> esC(C);
        ASSERT_GE_(esC.eigenvalues()[0], FLOOR * (1 - 1e-4));
        ASSERT_LT_(esC.eigenvalues()[0], 4e-4);
    }
    std::cout << "test_vs_brute_force: OK\n";
}

// A layer without support for extra fields must stop the run.
void test_needs_fields()
{
    mp2p_icp::metric_map_t m;
    m.layers["pts"] = mrpt::maps::CSimplePointsMap::Create();
    bool thrown     = false;
    try
    {
        makeFilter().filter(m);
    }
    catch (const std::exception&)
    {
        thrown = true;
    }
    ASSERT_(thrown);
    std::cout << "test_needs_fields: OK\n";
}
}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_vs_brute_force();
        test_needs_fields();
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
