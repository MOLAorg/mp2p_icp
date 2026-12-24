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
 * @file   test-mp2p_matcher_voxel_cell.cpp
 * @brief  Unit tests for Matcher_VoxelCell
 * @author Jose Luis Blanco Claraco
 * @date   Dec 2, 2026
 */

#include <mp2p_icp/Matcher_VoxelCell.h>
#include <mp2p_icp/NearestCellCapable.h>
#include <mp2p_icp/OptimalTF_Result.h>
#include <mp2p_icp/metricmap.h>
#include <mp2p_icp/optimal_tf_gauss_newton.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/poses/CPose3D.h>

#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <iostream>
#include <map>
#include <tuple>
#include <vector>

namespace
{
constexpr float  CELL         = 0.5f;
constexpr double SIGMA        = 0.01;
constexpr double DELTA        = 1e-3;
constexpr double TOL_RELATIVE = 1e-5;

using CellRef = mp2p_icp::NearestCellCapable::CellRef;

/** A stand-in for a statistics map: cells are stated exactly, not fitted. */
class TestCellMap : public mrpt::maps::CSimplePointsMap, public mp2p_icp::NearestCellCapable
{
   public:
    using key_t = std::tuple<int, int, int>;

    std::map<key_t, CellRef> cells;

    static key_t keyOf(const mrpt::math::TPoint3Df& p)
    {
        return {
            static_cast<int>(std::floor(p.x / CELL)), static_cast<int>(std::floor(p.y / CELL)),
            static_cast<int>(std::floor(p.z / CELL))};
    }

    void addPlane(
        const mrpt::math::TPoint3Df& mean, const mrpt::math::TVector3Df& normal, float th2)
    {
        CellRef c;
        c.mean             = mean;
        c.normal           = normal;
        c.thickness2       = th2;
        c.model            = mp2p_icp::CellModel::Plane;
        cells[keyOf(mean)] = c;
        insertPointFast(mean.x, mean.y, mean.z);
    }

    void addGaussian(const mrpt::math::TPoint3Df& mean, const float (&cov)[6])
    {
        CellRef c;
        c.mean = mean;
        for (int i = 0; i < 6; i++)
        {
            c.cov[i] = cov[i];
        }
        c.model            = mp2p_icp::CellModel::Gaussian;
        cells[keyOf(mean)] = c;
        insertPointFast(mean.x, mean.y, mean.z);
    }

    /** A cell with statistics but no model yet. */
    void addInactive(const mrpt::math::TPoint3Df& mean)
    {
        CellRef c;
        c.mean             = mean;
        c.model            = mp2p_icp::CellModel::Inactive;
        cells[keyOf(mean)] = c;
    }

    CellQuery nn_search_cell(const mrpt::math::TPoint3Df& p, bool neighbor_fallback) const override
    {
        CellQuery  q;
        const auto k = keyOf(p);
        if (auto it = cells.find(k); it != cells.end())
        {
            q.supported = true;
            if (it->second.model != mp2p_icp::CellModel::Inactive)
            {
                q.cell = &it->second;
                return q;
            }
        }
        if (!neighbor_fallback)
        {
            return q;
        }
        float bestD = 3 * CELL * CELL;
        for (int dx = -1; dx <= 1; dx++)
        {
            for (int dy = -1; dy <= 1; dy++)
            {
                for (int dz = -1; dz <= 1; dz++)
                {
                    const key_t n{std::get<0>(k) + dx, std::get<1>(k) + dy, std::get<2>(k) + dz};
                    auto        it = cells.find(n);
                    if (it == cells.end())
                    {
                        continue;
                    }
                    q.supported = true;
                    if (it->second.model == mp2p_icp::CellModel::Inactive)
                    {
                        continue;
                    }
                    const float d = (it->second.mean - p).sqrNorm();
                    if (d <= bestD)
                    {
                        bestD           = d;
                        q.cell          = &it->second;
                        q.from_neighbor = true;
                    }
                }
            }
        }
        return q;
    }
};

mp2p_icp::Matcher_VoxelCell makeMatcher(const std::string& extraYaml = {})
{
    mp2p_icp::Matcher_VoxelCell m;
    const auto                  cfg = mrpt::containers::yaml::FromText(
                         "layerMatches:\n"
                                          "  - {global: 'cells', local: 'scan'}\n" +
                         extraYaml);
    m.initialize(cfg);
    return m;
}

mp2p_icp::Pairings runMatcher(
    const mp2p_icp::Matcher& m, const std::shared_ptr<TestCellMap>& map,
    const mrpt::maps::CMetricMap::Ptr& scan, const mrpt::poses::CPose3D& pose = {})
{
    mp2p_icp::metric_map_t g;
    g.layers["cells"] = map;
    mp2p_icp::metric_map_t l;
    l.layers["scan"] = scan;

    mp2p_icp::Pairings   out;
    mp2p_icp::MatchState ms(g, l);
    m.match(g, l, pose, {}, ms, out);
    return out;
}

double maxRelDiff(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b)
{
    return (a - b).cwiseAbs().maxCoeff() / std::max(1.0, b.cwiseAbs().maxCoeff());
}

// The plane and Gaussian formulas, with and without a scan-side covariance,
// against a direct evaluation. With S = 0 they are CIO-LIO's informations.
void test_pair_information()
{
    const Eigen::Vector3d n = Eigen::Vector3d(0.2, -0.3, 0.9).normalized();

    CellRef plane;
    plane.model      = mp2p_icp::CellModel::Plane;
    plane.normal     = {float(n.x()), float(n.y()), float(n.z())};
    plane.thickness2 = 4e-5f;

    const mrpt::math::CMatrixDouble33 zero;
    {
        const auto info = mp2p_icp::Matcher_VoxelCell::pair_information(plane, zero, SIGMA, DELTA);
        const Eigen::Matrix3d expected =
            n * n.transpose() / (double(plane.thickness2) + SIGMA * SIGMA) +
            DELTA * Eigen::Matrix3d::Identity();
        ASSERT_LT_(maxRelDiff(info.asEigen(), expected), TOL_RELATIVE);

        // Metric units: 1/(thickness^2 + sigma^2) along the normal.
        const double alongNormal = n.dot(info.asEigen() * n);
        ASSERT_NEAR_(alongNormal, 1.0 / (4e-5 + 1e-4) + DELTA, 1e-6 * alongNormal);
    }

    // A scan-side covariance only acts through its variance along the normal:
    Eigen::Matrix3d S;
    S << 3e-4, 1e-5, -2e-5, 1e-5, 2e-4, 3e-5, -2e-5, 3e-5, 5e-5;
    {
        const auto info = mp2p_icp::Matcher_VoxelCell::pair_information(
            plane, mrpt::math::CMatrixDouble33(S), SIGMA, DELTA);
        const Eigen::Matrix3d expected =
            n * n.transpose() / (double(plane.thickness2) + SIGMA * SIGMA + n.dot(S * n)) +
            DELTA * Eigen::Matrix3d::Identity();
        ASSERT_LT_(maxRelDiff(info.asEigen(), expected), TOL_RELATIVE);
    }

    CellRef gauss;
    gauss.model         = mp2p_icp::CellModel::Gaussian;
    const float cov6[6] = {4e-3f, 1e-4f, -2e-4f, 2e-3f, 3e-4f, 1e-3f};
    for (int i = 0; i < 6; i++)
    {
        gauss.cov[i] = cov6[i];
    }
    Eigen::Matrix3d C;
    C << cov6[0], cov6[1], cov6[2], cov6[1], cov6[3], cov6[4], cov6[2], cov6[4], cov6[5];
    {
        const auto info = mp2p_icp::Matcher_VoxelCell::pair_information(gauss, zero, SIGMA, DELTA);
        const Eigen::Matrix3d expected =
            (C + SIGMA * SIGMA * Eigen::Matrix3d::Identity()).inverse() +
            DELTA * Eigen::Matrix3d::Identity();
        ASSERT_LT_(maxRelDiff(info.asEigen(), expected), TOL_RELATIVE);
    }
    {
        const auto info = mp2p_icp::Matcher_VoxelCell::pair_information(
            gauss, mrpt::math::CMatrixDouble33(S), SIGMA, DELTA);
        const Eigen::Matrix3d expected =
            (C + SIGMA * SIGMA * Eigen::Matrix3d::Identity() + S).inverse() +
            DELTA * Eigen::Matrix3d::Identity();
        ASSERT_LT_(maxRelDiff(info.asEigen(), expected), TOL_RELATIVE);
    }
    std::cout << "test_pair_information: OK\n";
}

// Points against a horizontal plane cell: residuals and information.
void test_points_residuals()
{
    auto map = std::make_shared<TestCellMap>();
    map->addPlane({0.25f, 0.25f, 0.20f}, {0, 0, 1}, 0.0f);

    auto scan = mrpt::maps::CSimplePointsMap::Create();
    scan->insertPointFast(0.10f, 0.40f, 0.23f);  // 3 cm above the plane
    scan->insertPointFast(0.30f, 0.10f, 0.20f);  // on the plane
    scan->insertPointFast(2.00f, 2.00f, 2.00f);  // nowhere

    const auto m   = makeMatcher();
    const auto out = runMatcher(m, map, scan);

    ASSERT_EQUAL_(out.paired_cov2cov.size(), 2U);
    ASSERT_EQUAL_(out.potential_pairings, 3U);

    const auto& p0 = out.paired_cov2cov.at(0);
    ASSERT_EQUAL_(p0.local_idx, 0U);
    ASSERT_NEAR_(p0.global.z, 0.20f, 1e-6f);

    // Mahalanobis distance of the residual: 3 cm over a 1 cm sigma along z,
    // plus the small isotropic floor over the in-plane offset.
    const Eigen::Vector3d r(
        p0.local.x - p0.global.x, p0.local.y - p0.global.y, p0.local.z - p0.global.z);
    const double m2       = r.dot(p0.cov_inv.asEigen().cast<double>() * r);
    const double expected = 0.03 * 0.03 / (SIGMA * SIGMA) + DELTA * r.squaredNorm();
    ASSERT_NEAR_(m2, expected, 1e-3 * expected);
    std::cout << "test_points_residuals: OK\n";
}

// The own cell first, then the closest active neighbor, if enabled.
void test_neighbor_fallback()
{
    auto map = std::make_shared<TestCellMap>();
    map->addPlane({0.25f, 0.25f, 0.20f}, {0, 0, 1}, 0.0f);
    map->addPlane({0.75f, 0.25f, 0.30f}, {0, 0, 1}, 0.0f);

    auto scan = mrpt::maps::CSimplePointsMap::Create();
    scan->insertPointFast(0.30f, 0.30f, 0.55f);  // the cell above the first one
    scan->insertPointFast(0.70f, 0.20f, 0.70f);  // the cell above the second one
    scan->insertPointFast(0.70f, 0.20f, 1.30f);  // three cells away

    {
        const auto out = runMatcher(makeMatcher("neighbor_fallback: false\n"), map, scan);
        ASSERT_EQUAL_(out.paired_cov2cov.size(), 0U);
    }
    {
        const auto out = runMatcher(makeMatcher(), map, scan);
        ASSERT_EQUAL_(out.paired_cov2cov.size(), 2U);
        ASSERT_NEAR_(out.paired_cov2cov.at(0).global.x, 0.25f, 1e-6f);
        ASSERT_NEAR_(out.paired_cov2cov.at(1).global.x, 0.75f, 1e-6f);
    }
    std::cout << "test_neighbor_fallback: OK\n";
}

// `weight`, `pairs_reference_count` and `max_mahalanobis`.
void test_weights_and_gates()
{
    auto map = std::make_shared<TestCellMap>();
    map->addPlane({0.25f, 0.25f, 0.25f}, {0, 0, 1}, 0.0f);

    auto scan = mrpt::maps::CSimplePointsMap::Create();
    for (int i = 0; i < 4; i++)
    {
        scan->insertPointFast(0.1f + 0.1f * float(i), 0.25f, 0.25f + 0.01f * float(i));
    }

    const auto base = runMatcher(makeMatcher(), map, scan);
    ASSERT_EQUAL_(base.paired_cov2cov.size(), 4U);
    const float zz = base.paired_cov2cov.at(0).cov_inv(2, 2);

    {
        const auto out = runMatcher(makeMatcher("weight: 0.25\n"), map, scan);
        ASSERT_NEAR_(out.paired_cov2cov.at(0).cov_inv(2, 2), 0.25f * zz, 1e-3f * zz);
    }
    {
        // 4 pairings, reference 12: each one carries 3x.
        const auto out = runMatcher(makeMatcher("pairs_reference_count: 12\n"), map, scan);
        ASSERT_NEAR_(out.paired_cov2cov.at(0).cov_inv(2, 2), 3.0f * zz, 1e-3f * zz);
    }
    {
        // Residuals along z of 0, 1, 2, 3 cm: 0, 1, 2, 3 sigmas.
        const auto out = runMatcher(makeMatcher("max_mahalanobis: 2.5\n"), map, scan);
        ASSERT_EQUAL_(out.paired_cov2cov.size(), 3U);
    }
    std::cout << "test_weights_and_gates: OK\n";
}

/// A horizontal plane cell seen at 60 m along x, wider along y, with a given
/// number of scan lines, and the scan point on its mean, in the map frame.
constexpr double THIN_CELL_VAR[3] = {4e-4, 2e-2, 1e-5};

mrpt::math::TPoint3Df addCellWithRings(TestCellMap& map, size_t i, uint8_t rings)
{
    const mrpt::math::TPoint3Df pt(60.25f, 0.25f + 0.5f * static_cast<float>(i), 0.25f);
    map.addPlane(pt, {0, 0, 1}, static_cast<float>(THIN_CELL_VAR[2]));
    auto& cell  = map.cells.at(TestCellMap::keyOf(pt));
    cell.cov[0] = static_cast<float>(THIN_CELL_VAR[0]);
    cell.cov[3] = static_cast<float>(THIN_CELL_VAR[1]);
    cell.cov[5] = static_cast<float>(THIN_CELL_VAR[2]);
    cell.rings  = rings;
    return pt;
}

/// The expected information of that cell as a thin one, for a scan point
/// `local` seen from `pose` and an elevation sigma [deg]. The elevation
/// direction comes from a numeric derivative, not from the formula under test.
Eigen::Matrix3d thinInformation(
    const mrpt::poses::CPose3D& pose, const mrpt::math::TPoint3D& local, double sigmaDeg,
    unsigned rings)
{
    const double range = local.norm();
    const double az    = std::atan2(local.y, local.x);
    const double el    = std::asin(local.z / range);

    const auto atElevation = [&](double e)
    {
        const mrpt::math::TPoint3D p(
            range * std::cos(e) * std::cos(az), range * std::cos(e) * std::sin(az),
            range * std::sin(e));
        const auto g = pose.composePoint(p);
        return Eigen::Vector3d(g.x, g.y, g.z);
    };
    constexpr double      STEP = 1e-6;
    const Eigen::Vector3d dpde = (atElevation(el + STEP) - atElevation(el - STEP)) / (2 * STEP);

    Eigen::Matrix3d C =
        Eigen::Vector3d(THIN_CELL_VAR[0], THIN_CELL_VAR[1], THIN_CELL_VAR[2]).asDiagonal();
    C += SIGMA * SIGMA * Eigen::Matrix3d::Identity();
    C += mrpt::square(mrpt::DEG2RAD(sigmaDeg)) / rings * dpde * dpde.transpose();
    return C.inverse() + DELTA * Eigen::Matrix3d::Identity();
}

Eigen::Matrix3d informationOf(const mp2p_icp::Pairings& p, size_t i)
{
    return p.paired_cov2cov.at(i).cov_inv.asEigen().cast<double>();
}

// Cells fed by few scan lines are paired by their full covariance, without the
// elevation direction, from any pose.
void test_thin_cells()
{
    // One, two and three scan lines, and an unknown number of them:
    const std::vector<uint8_t> rings = {1, 2, 3, 0};

    const double full = 1.0 / (THIN_CELL_VAR[2] + SIGMA * SIGMA) + DELTA;

    const std::vector<mrpt::poses::CPose3D> poses = {
        mrpt::poses::CPose3D(),
        mrpt::poses::CPose3D::FromXYZYawPitchRoll(3.0, -8.0, 5.0, 0.9, 0.35, -0.25)};

    for (const auto& pose : poses)
    {
        auto                              map  = std::make_shared<TestCellMap>();
        auto                              scan = mrpt::maps::CSimplePointsMap::Create();
        std::vector<mrpt::math::TPoint3D> locals;
        for (size_t i = 0; i < rings.size(); i++)
        {
            const auto g = addCellWithRings(*map, i, rings.at(i));
            const auto l = pose.inverseComposePoint(mrpt::math::TPoint3D(g));
            locals.push_back(l);
            scan->insertPoint(l.x, l.y, l.z);
        }

        // Off by default: all of them are planes.
        {
            const auto o = runMatcher(makeMatcher(), map, scan, pose);
            ASSERT_EQUAL_(o.paired_cov2cov.size(), rings.size());
            for (size_t i = 0; i < rings.size(); i++)
            {
                ASSERT_NEAR_(informationOf(o, i)(2, 2), full, 1e-3 * full);
                ASSERT_LT_(informationOf(o, i)(0, 0), 1.0);
            }
        }
        // The first two are thin, for the default and for a given sigma:
        const std::string on = "thin_cell_rings: 3\n";
        for (const double sigmaDeg : {10.0, 0.1})
        {
            const std::string sigma =
                "thin_cell_elevation_sigma_deg: " + std::to_string(sigmaDeg) + "\n";
            const auto o =
                runMatcher(makeMatcher(sigmaDeg == 10.0 ? on : on + sigma), map, scan, pose);
            ASSERT_EQUAL_(o.paired_cov2cov.size(), rings.size());
            for (size_t i = 0; i < 2; i++)
            {
                const auto expected = thinInformation(pose, locals.at(i), sigmaDeg, rings.at(i));
                ASSERT_LT_(maxRelDiff(informationOf(o, i), expected), 1e-3);
            }
            for (size_t i = 2; i < rings.size(); i++)
            {
                ASSERT_NEAR_(informationOf(o, i)(2, 2), full, 1e-3 * full);
                ASSERT_LT_(informationOf(o, i)(0, 0), 1.0);
            }
        }
    }
    std::cout << "test_thin_cells: OK\n";
}

// `max_median_mahalanobis`: the weight falls if most of the cells do not fit.
void test_median_mahalanobis()
{
    auto map = std::make_shared<TestCellMap>();
    for (int i = 0; i < 5; i++)
    {
        map->addPlane({0.25f + 0.5f * static_cast<float>(i), 0.25f, 0.25f}, {0, 0, 1}, 0.0f);
    }
    // The information of the pairings, relative to that without the option, for a
    // scan with the first three points at `far` sigmas from their planes:
    const auto relativeInformation = [&](double far)
    {
        auto scan = mrpt::maps::CSimplePointsMap::Create();
        for (int i = 0; i < 5; i++)
        {
            const double z = 0.25 + SIGMA * (i < 3 ? far : 0.1);
            scan->insertPoint(0.25 + 0.5 * i, 0.25, z);
        }
        const auto off = runMatcher(makeMatcher(), map, scan);
        const auto on  = runMatcher(makeMatcher("max_median_mahalanobis: 2\n"), map, scan);
        ASSERT_EQUAL_(on.paired_cov2cov.size(), 5U);
        return informationOf(on, 4)(2, 2) / informationOf(off, 4)(2, 2);
    };
    ASSERT_NEAR_(relativeInformation(1.0), 1.0, 1e-6);
    ASSERT_NEAR_(relativeInformation(1.9), 1.0, 1e-6);
    ASSERT_NEAR_(relativeInformation(4.0), 1.0 / 16, 1e-3);
    std::cout << "test_median_mahalanobis: OK\n";
}

// `angular_sigma_deg`: a variance that grows with the distance, only across the ray.
void test_angular_sigma()
{
    constexpr double RANGE = 100.25;
    auto             map   = std::make_shared<TestCellMap>();
    map->addPlane({RANGE, 0.25f, 0.25f}, {0, 0, 1}, 0.0f);  // seen at grazing incidence
    map->addPlane({0.25f, RANGE, 0.25f}, {0, 1, 0}, 0.0f);  // seen from its front
    auto scan = mrpt::maps::CSimplePointsMap::Create();
    scan->insertPoint(RANGE, 0.25, 0.25);
    scan->insertPoint(0.25, RANGE, 0.25);

    const auto off = runMatcher(makeMatcher(), map, scan);
    const auto on  = runMatcher(makeMatcher("angular_sigma_deg: 0.1\n"), map, scan);
    ASSERT_EQUAL_(on.paired_cov2cov.size(), 2U);

    const double across = mrpt::square(RANGE * mrpt::DEG2RAD(0.1));
    ASSERT_NEAR_(
        1.0 / informationOf(on, 0)(2, 2), 1.0 / informationOf(off, 0)(2, 2) + across, 1e-3);
    // The ray is almost its normal, there is only a tiny part of it:
    ASSERT_NEAR_(1.0 / informationOf(on, 1)(1, 1), 1.0 / informationOf(off, 1)(1, 1), 1e-5);
    std::cout << "test_angular_sigma: OK\n";
}

// `gaussian_weight` scales the pairings with Gaussian and thin cells, not those with planes.
void test_gaussian_weight()
{
    auto map  = std::make_shared<TestCellMap>();
    auto scan = mrpt::maps::CSimplePointsMap::Create();

    scan->insertPoint(addCellWithRings(*map, 0, 4));
    scan->insertPoint(addCellWithRings(*map, 1, 2));
    const mrpt::math::TPoint3Df gaussian(5.25f, 0.25f, 0.25f);
    map->addGaussian(gaussian, {1e-3f, 0.0f, 0.0f, 2e-3f, 0.0f, 3e-3f});
    scan->insertPoint(gaussian);

    const std::string thin = "thin_cell_rings: 3\n";
    const auto        base = runMatcher(makeMatcher(thin), map, scan);
    const auto        half = runMatcher(makeMatcher(thin + "gaussian_weight: 0.5\n"), map, scan);
    ASSERT_EQUAL_(base.paired_cov2cov.size(), 3U);
    ASSERT_EQUAL_(half.paired_cov2cov.size(), 3U);

    const std::array<double, 3> expected = {1.0, 0.5, 0.5};
    for (size_t i = 0; i < expected.size(); i++)
    {
        const Eigen::Matrix3d ref = expected.at(i) * informationOf(base, i);
        ASSERT_LT_(maxRelDiff(informationOf(half, i), ref), TOL_RELATIVE);
    }
    std::cout << "test_gaussian_weight: OK\n";
}

// Thin cells are left out of the count of `pairs_reference_count`, down to a
// quarter of the pairings; gated pairings do not count at all.
void test_thin_cells_pair_count()
{
    // The scale of a scan with `nThin` thin cells and `nOther` other ones, read
    // from the elevation-free azimuth information of a thin cell:
    const auto scaleOf = [](size_t nThin, size_t nOther, bool gatedThin)
    {
        auto map  = std::make_shared<TestCellMap>();
        auto scan = mrpt::maps::CSimplePointsMap::Create();
        for (size_t i = 0; i < nThin + nOther; i++)
        {
            const auto g = addCellWithRings(*map, i, i < nThin ? 1 : 5);
            scan->insertPointFast(g.x, g.y, g.z);
        }
        if (gatedThin)
        {
            // A thin cell whose point is many sigmas away along the range:
            const auto g = addCellWithRings(*map, nThin + nOther, 1);
            scan->insertPointFast(g.x + 0.2f, g.y, g.z);
        }
        const std::string cfg = "thin_cell_rings: 3\nmax_mahalanobis: 5\n";
        const auto        a   = runMatcher(makeMatcher(cfg), map, scan);
        const auto b = runMatcher(makeMatcher(cfg + "pairs_reference_count: 12\n"), map, scan);
        ASSERT_EQUAL_(a.paired_cov2cov.size(), nThin + nOther);
        ASSERT_EQUAL_(b.paired_cov2cov.size(), nThin + nOther);

        const double scale = informationOf(b, 0)(1, 1) / informationOf(a, 0)(1, 1);
        for (size_t i = 0; i < nThin + nOther; i++)
        {
            // All the pairings share it:
            ASSERT_LT_(
                maxRelDiff(informationOf(b, i), Eigen::Matrix3d(scale * informationOf(a, i))),
                1e-3);
        }
        return scale;
    };

    constexpr double TOL = 1e-3;
    ASSERT_NEAR_(scaleOf(0, 4, false), 12.0 / 4, TOL);
    ASSERT_NEAR_(scaleOf(2, 2, false), 12.0 / 2, TOL);
    ASSERT_NEAR_(scaleOf(6, 2, false), 12.0 / 2, TOL);  // exactly a quarter
    ASSERT_NEAR_(scaleOf(7, 1, false), 12.0 / 2, TOL);  // the lower bound
    ASSERT_NEAR_(scaleOf(8, 0, false), 12.0 / 2, TOL);  // thin cells only
    ASSERT_NEAR_(scaleOf(2, 2, true), 12.0 / 2, TOL);
    ASSERT_NEAR_(scaleOf(8, 0, true), 12.0 / 2, TOL);

    std::cout << "test_thin_cells_pair_count: OK\n";
}

// Entities on cells that exist but are not active are left out of the paired
// ratio; entities outside the map count as failures.
void test_paired_ratio_ignores_immature_cells()
{
    auto map = std::make_shared<TestCellMap>();
    map->addPlane({0.25f, 0.25f, 0.25f}, {0, 0, 1}, 0.0f);
    map->addInactive({1.75f, 0.25f, 0.25f});

    auto scan = mrpt::maps::CSimplePointsMap::Create();
    scan->insertPointFast(0.20f, 0.20f, 0.25f);  // active cell
    scan->insertPointFast(1.70f, 0.20f, 0.25f);  // inactive cell
    scan->insertPointFast(5.00f, 5.00f, 5.00f);  // outside the map

    const auto out = runMatcher(makeMatcher(), map, scan);
    ASSERT_EQUAL_(out.paired_cov2cov.size(), 1U);
    ASSERT_EQUAL_(out.potential_pairings, 2U);

    ASSERT_NEAR_(out.paired_ratio(), 0.5, 1e-9);

    // The same pairings, without any effect on the ratio of other matchers:
    auto all               = mp2p_icp::Pairings();
    all.potential_pairings = 10;
    all.paired_cov2cov.resize(4);
    all.push_back(runMatcher(makeMatcher("count_in_paired_ratio: false\n"), map, scan));
    ASSERT_EQUAL_(all.paired_cov2cov.size(), 5U);
    ASSERT_NEAR_(all.paired_ratio(), 0.4, 1e-9);
    std::cout << "test_paired_ratio_ignores_immature_cells: OK\n";
}

// scan_side: point_covs. Each point's covariance fields, rotated to the map
// frame, enter the formula as S; missing fields stop the run.
void test_point_covs_scan_side()
{
    auto map = std::make_shared<TestCellMap>();
    map->addPlane({0.25f, 0.25f, 0.25f}, {0, 0, 1}, 1e-5f);
    const float gcov[6] = {2e-2f, 1e-3f, 0, 1e-2f, 0, 5e-3f};
    map->addGaussian({0.75f, 0.25f, 0.25f}, gcov);

    auto scan = mrpt::maps::CGenericPointsMap::Create();
    scan->insertPoint(0.25f, 0.20f, 0.25f);  // lands in the plane cell
    scan->insertPoint(0.25f, 0.20f, -0.25f);  // lands in the Gaussian cell

    // A covariance long along the scan x axis, thin in y and z:
    const std::array<float, 6>       c6    = {3e-3f, 2e-5f, 0, 2e-4f, 1e-5f, 1e-4f};
    const std::array<const char*, 6> names = {"cov_xx", "cov_xy", "cov_xz",
                                              "cov_yy", "cov_yz", "cov_zz"};
    for (size_t k = 0; k < names.size(); k++)
    {
        ASSERT_(scan->registerField_float(names[k]));
        auto* f = scan->getPointsBufferRef_float_field(names[k]);
        ASSERT_EQUAL_(f->size(), 2U);
        f->assign(2, c6[k]);
    }

    const auto pose = mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.5, 0, 0, 0, -M_PI / 2, 0);
    const auto out  = runMatcher(makeMatcher("scan_side: point_covs\n"), map, scan, pose);
    ASSERT_EQUAL_(out.paired_cov2cov.size(), 2U);

    Eigen::Matrix3d S;
    S << c6[0], c6[1], c6[2], c6[1], c6[3], c6[4], c6[2], c6[4], c6[5];
    const Eigen::Matrix3d R = pose.getRotationMatrix().asEigen();
    for (const auto& p : out.paired_cov2cov)
    {
        const auto  g    = pose.composePoint(p.local);
        const auto* cell = map->nn_search_cell(mrpt::math::TPoint3Df(g.x, g.y, g.z), false).cell;
        ASSERT_(cell != nullptr);
        const auto expected = mp2p_icp::Matcher_VoxelCell::pair_information(
            *cell, mrpt::math::CMatrixDouble33(R * S * R.transpose()), SIGMA, DELTA);
        ASSERT_LT_(
            maxRelDiff(p.cov_inv.asEigen().cast<double>(), expected.asEigen()), TOL_RELATIVE);
    }
    // The plane normal (map z) sees the scan's long axis (x):
    ASSERT_NEAR_(out.paired_cov2cov.at(0).cov_inv(2, 2), 1.0 / (1e-5 + 1e-4 + 3e-3) + DELTA, 0.5);

    // Without the fields:
    {
        auto pts = mrpt::maps::CSimplePointsMap::Create();
        pts->insertPointFast(0.2f, 0.2f, 0.2f);
        bool thrown = false;
        try
        {
            runMatcher(makeMatcher("scan_side: point_covs\n"), map, pts);
        }
        catch (const std::exception&)
        {
            thrown = true;
        }
        ASSERT_(thrown);
    }
    std::cout << "test_point_covs_scan_side: OK\n";
}

// An empty map of cells is not an error, and its missing pairings are not
// counted as failed ones.
void test_empty_map_is_skipped()
{
    auto map  = std::make_shared<TestCellMap>();
    auto scan = mrpt::maps::CSimplePointsMap::Create();
    scan->insertPointFast(0.25f, 0.25f, 0.25f);

    const auto out = runMatcher(makeMatcher(), map, scan);
    ASSERT_(out.empty());
    ASSERT_EQUAL_(out.potential_pairings, 0U);

    // A scan layer that does not match the settings is an error all the same:
    bool thrown = false;
    try
    {
        runMatcher(makeMatcher("scan_side: point_covs\n"), map, scan);
    }
    catch (const std::exception&)
    {
        thrown = true;
    }
    ASSERT_(thrown);
    std::cout << "test_empty_map_is_skipped: OK\n";
}

// A map without the interface, or a missing layer, must stop the run.
void test_wrong_layers_throw()
{
    auto notCells = mrpt::maps::CSimplePointsMap::Create();
    notCells->insertPointFast(0, 0, 0);
    auto scan = mrpt::maps::CSimplePointsMap::Create();
    scan->insertPointFast(0, 0, 0);

    const auto             m = makeMatcher();
    mp2p_icp::metric_map_t g;
    g.layers["cells"] = notCells;
    mp2p_icp::metric_map_t l;
    l.layers["scan"] = scan;

    bool thrown = false;
    try
    {
        mp2p_icp::Pairings   out;
        mp2p_icp::MatchState ms(g, l);
        m.match(g, l, {}, {}, ms, out);
    }
    catch (const std::exception&)
    {
        thrown = true;
    }
    ASSERT_(thrown);
    std::cout << "test_wrong_layers_throw: OK\n";
}

// Three orthogonal planes of cells: the pairings, fed to the Gauss-Newton
// solver, must recover the displacement of a scan sampled on them.
void test_solve_three_planes()
{
    auto map = std::make_shared<TestCellMap>();
    // Cells from index 1 on, so the three planes never share a cell:
    for (int i = 1; i < 8; i++)
    {
        for (int j = 1; j < 8; j++)
        {
            const float a = CELL * (float(i) + 0.5f);
            const float b = CELL * (float(j) + 0.5f);
            map->addPlane({a, b, 0.26f}, {0, 0, 1}, 0.0f);  // floor
            map->addPlane({0.26f, a, b}, {1, 0, 0}, 0.0f);  // wall x
            map->addPlane({a, 0.26f, b}, {0, 1, 0}, 0.0f);  // wall y
        }
    }

    auto scan = mrpt::maps::CSimplePointsMap::Create();
    for (int i = 0; i < 30; i++)
    {
        for (int j = 0; j < 30; j++)
        {
            const float a = 0.8f + 0.1f * float(i);
            const float b = 0.8f + 0.1f * float(j);
            scan->insertPointFast(a, b, 0.26f);
            scan->insertPointFast(0.26f, a, b);
            scan->insertPointFast(a, 0.26f, b);
        }
    }

    // The scan as seen from a displaced sensor:
    const auto truth = mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.04, -0.03, 0.02, 0.01, 0, 0);
    auto       local = mrpt::maps::CSimplePointsMap::Create();
    local->insertAnotherMap(scan.get(), -truth);

    const auto           m = makeMatcher("neighbor_fallback: false\n");
    mrpt::poses::CPose3D est;
    for (int iter = 0; iter < 10; iter++)
    {
        const auto pairings = runMatcher(m, map, local, est);
        ASSERT_GT_(pairings.paired_cov2cov.size(), 1000U);

        mp2p_icp::OptimalTF_GN_Parameters gn;
        gn.linearizationPoint = est;
        mp2p_icp::OptimalTF_Result res;
        ASSERT_(mp2p_icp::optimal_tf_gauss_newton(pairings, res, gn));
        est = res.optimalPose;
    }
    const auto err = (est - truth).asVectorVal();
    for (int k = 0; k < 6; k++)
    {
        ASSERT_LT_(std::abs(err[k]), 1e-4);
    }
    std::cout << "test_solve_three_planes: OK\n";
}
}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_pair_information();
        test_points_residuals();
        test_neighbor_fallback();
        test_weights_and_gates();
        test_thin_cells();
        test_thin_cells_pair_count();
        test_gaussian_weight();
        test_median_mahalanobis();
        test_angular_sigma();
        test_wrong_layers_throw();
        test_empty_map_is_skipped();
        test_paired_ratio_ignores_immature_cells();
        test_point_covs_scan_side();
        test_solve_three_planes();
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
