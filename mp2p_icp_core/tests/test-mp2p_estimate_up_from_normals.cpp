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
 * @file   test-mp2p_estimate_up_from_normals.cpp
 * @brief  Unit test for estimate_up_from_normals()
 * @author Jose Luis Blanco Claraco
 * @date   Oct 8, 2026
 */

#include <mp2p_icp_filters/estimate_up_from_normals.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/poses/Lie/SO.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <tuple>
#include <vector>

using namespace mp2p_icp_filters;

namespace
{
struct RoomOptions
{
    bool   floor       = true;
    bool   ceiling     = true;
    bool   wallsAlongX = true;  // walls at y=const (normal along y)
    bool   wallsAlongY = true;  // walls at x=const (normal along x)
    double noiseStd    = 0.003;
    double bumps       = 0;  // amplitude [m] of smooth bumps on every surface (rock-like)
};

// Displacement of a rough surface at in-plane coordinates (u, v): bumps of
// about 1-2 m with slopes of a few degrees, like a rock face.
double bump(double amplitude, double u, double v)
{
    const double k = mrpt::DEG2RAD(360.0);
    return amplitude * (std::sin(k * u / 1.7 + 0.3) * std::sin(k * v / 1.3 + 1.1) +
                        0.6 * std::sin(k * u / 0.9 + 2.0) * std::cos(k * v / 2.1));
}

// A 6 x 4 x 2.5 m room sampled every 5 cm, transformed by `T`.
mrpt::maps::CSimplePointsMap makeRoom(const mrpt::poses::CPose3D& T, const RoomOptions& o = {})
{
    constexpr double sx   = 6.0;
    constexpr double sy   = 4.0;
    constexpr double sz   = 2.5;
    constexpr double step = 0.05;

    std::mt19937                     rng(1234);
    std::normal_distribution<double> noise(0.0, o.noiseStd);

    mrpt::maps::CSimplePointsMap pc;
    const auto                   add = [&](double x, double y, double z)
    {
        const auto p =
            T.composePoint(mrpt::math::TPoint3D(x + noise(rng), y + noise(rng), z + noise(rng)));
        pc.insertPoint(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
    };

    const auto nx = static_cast<int>(sx / step);
    const auto ny = static_cast<int>(sy / step);
    const auto nz = static_cast<int>(sz / step);

    for (int i = 0; i <= nx; i++)
    {
        for (int j = 0; j <= ny; j++)
        {
            const double dz = bump(o.bumps, i * step, j * step);
            if (o.floor)
            {
                add(i * step, j * step, dz);
            }
            if (o.ceiling)
            {
                add(i * step, j * step, sz - dz);
            }
        }
    }
    for (int k = 1; k < nz; k++)
    {
        for (int i = 0; i <= nx; i++)
        {
            if (o.wallsAlongX)
            {
                const double dy = bump(o.bumps, i * step, k * step);
                add(i * step, dy, k * step);
                add(i * step, sy - dy, k * step);
            }
        }
        for (int j = 0; j <= ny; j++)
        {
            if (o.wallsAlongY)
            {
                const double dx = bump(o.bumps, j * step, k * step);
                add(dx, j * step, k * step);
                add(sx - dx, j * step, k * step);
            }
        }
    }
    return pc;
}

// Rotation of `angle_deg` about a horizontal axis at azimuth `azimuth_deg`.
mrpt::poses::CPose3D tiltPose(double angle_deg, double azimuth_deg)
{
    const double                      a = mrpt::DEG2RAD(angle_deg);
    const double                      b = mrpt::DEG2RAD(azimuth_deg);
    mrpt::math::CVectorFixedDouble<3> w;
    w[0] = a * std::cos(b);
    w[1] = a * std::sin(b);
    w[2] = 0;
    return mrpt::poses::CPose3D::FromRotationAndTranslation(
        mrpt::poses::Lie::SO<3>::exp(w), mrpt::math::TVector3D(0, 0, 0));
}

double rotationAngleDeg(const mrpt::poses::CPose3D& p)
{
    return mrpt::RAD2DEG(mrpt::poses::Lie::SO<3>::log(p.getRotationMatrix()).norm());
}

void test_recover_tilt()
{
    for (const double angle : {0.0, 0.3, 1.0, 3.0})
    {
        for (const double azimuth : {0.0, 35.0, 210.0})
        {
            const auto T  = tiltPose(angle, azimuth);
            const auto pc = makeRoom(T);

            const auto normals = estimate_planar_normals(pc);
            const auto est     = estimate_up_from_normals(normals);
            const auto R       = rotation_aligning_up_to_z(est.up);

            // Exact recovery of a horizontal-axis tilt, including its heading:
            const double err = rotationAngleDeg(R + T);
            std::cout << "  tilt " << angle << " deg @ " << azimuth << " deg: estimated "
                      << est.tilt_deg() << " deg, walls=" << est.wall_count
                      << " flats=" << est.flat_count << ", error " << err << " deg\n";
            ASSERT_LT_(err, 0.05);
            ASSERT_NEAR_(est.tilt_deg(), angle, 0.05);
            ASSERT_(!est.single_wall_direction);

            // Its rotation axis is horizontal:
            const auto w = mrpt::poses::Lie::SO<3>::log(R.getRotationMatrix());
            ASSERT_LT_(std::abs(w[2]), 1e-9);
        }
    }
}

void test_single_wall_direction_rejected()
{
    RoomOptions o;
    o.floor       = false;
    o.ceiling     = false;
    o.wallsAlongY = false;

    const auto pc      = makeRoom(tiltPose(1.0, 20.0), o);
    const auto normals = estimate_planar_normals(pc);

    bool thrown = false;
    try
    {
        [[maybe_unused]] const auto est = estimate_up_from_normals(normals);
    }
    catch (const std::exception&)
    {
        thrown = true;
    }
    ASSERTMSG_(thrown, "A single wall direction without floors must be rejected");
}

void test_single_wall_direction_with_floor()
{
    RoomOptions o;
    o.wallsAlongY = false;

    const auto T       = tiltPose(1.0, 20.0);
    const auto pc      = makeRoom(T, o);
    const auto normals = estimate_planar_normals(pc);
    const auto est     = estimate_up_from_normals(normals);

    ASSERT_(est.single_wall_direction);
    ASSERT_LT_(rotationAngleDeg(rotation_aligning_up_to_z(est.up) + T), 0.05);
}

void test_deterministic()
{
    const auto pc = makeRoom(tiltPose(0.7, 120.0));

    const auto n1 = estimate_planar_normals(pc);
    const auto n2 = estimate_planar_normals(pc);
    ASSERT_EQUAL_(n1.size(), n2.size());
    for (size_t i = 0; i < n1.size(); i++)
    {
        ASSERT_(n1[i] == n2[i]);
    }

    const auto e1 = estimate_up_from_normals(n1);
    const auto e2 = estimate_up_from_normals(n2);
    ASSERT_(e1.up == e2.up);
    ASSERT_(e1.eigVals == e2.eigVals);
}

void test_walls_only_ignores_sloped_floor()
{
    // Walls tilted 1 deg, the floor and ceiling 3 deg more (a ramp-like floor):
    const auto T     = tiltPose(1.0, 40.0);
    const auto Tflat = tiltPose(3.0, 130.0) + T;

    RoomOptions walls;
    walls.floor   = false;
    walls.ceiling = false;
    RoomOptions flats;
    flats.wallsAlongX = false;
    flats.wallsAlongY = false;

    auto       normals      = estimate_planar_normals(makeRoom(T, walls));
    const auto flatsNormals = estimate_planar_normals(makeRoom(Tflat, flats));
    normals.insert(normals.end(), flatsNormals.begin(), flatsNormals.end());

    EstimateUpParams p;
    p.flats_weight = 0;
    // The floor leans 3 deg against the walls: walls only must ignore it.
    const auto est = estimate_up_from_normals(normals, p);
    const auto err = rotationAngleDeg(rotation_aligning_up_to_z(est.up) + T);
    std::cout << "  walls only: error " << err << " deg (flats used: " << est.flat_count << ")\n";
    ASSERT_LT_(err, 0.05);
    ASSERT_EQUAL_(est.flat_count, 0UL);

    // With the flats, the sloped floor pulls the estimate away:
    const auto mixed = estimate_up_from_normals(normals);
    ASSERT_GT_(rotationAngleDeg(rotation_aligning_up_to_z(mixed.up) + T), 0.5);
}

void test_walls_only_single_direction_rejected()
{
    RoomOptions o;
    o.wallsAlongY = false;  // one wall direction, plus floor and ceiling

    const auto       normals = estimate_planar_normals(makeRoom(tiltPose(1.0, 20.0), o));
    EstimateUpParams p;
    p.flats_weight = 0;

    bool thrown = false;
    try
    {
        [[maybe_unused]] const auto est = estimate_up_from_normals(normals, p);
    }
    catch (const std::exception&)
    {
        thrown = true;
    }
    ASSERTMSG_(thrown, "Walls only with a single wall direction must be rejected");
}

void test_wall_deviation()
{
    const auto T = tiltPose(2.0, 30.0);

    // Plumb planar walls (a building): only the noise of the normals
    const auto   plain    = estimate_planar_normals(makeRoom(T));
    const auto   estPlain = estimate_up_from_normals(plain);
    const double devPlain = wall_deviation_deg(plain, estPlain.up);

    // Rough walls and floor with bumps of a few cm (rock): the tilt is still
    // recovered, and walls and floors agree, but the walls are far from plumb
    RoomOptions rough;
    rough.bumps           = 0.025;
    const auto   rocky    = estimate_planar_normals(makeRoom(T, rough));
    const auto   estRocky = estimate_up_from_normals(rocky);
    const double devRocky = wall_deviation_deg(rocky, estRocky.up);

    std::cout << "  walls off plumb: planar " << devPlain << " deg, rough " << devRocky
              << " deg (rough tilt error "
              << rotationAngleDeg(rotation_aligning_up_to_z(estRocky.up) + T)
              << " deg, walls vs floors " << estRocky.walls_flats_angle_deg << " deg)\n";
    ASSERT_LT_(devPlain, 0.5);
    ASSERT_GT_(devRocky, 2.0);
    ASSERT_(!estRocky.walls_contradict_flats);

    // Invariant to a rotation of normals and up together, so the walls of
    // several estimates can be pooled about +Z:
    const auto                         R = rotation_aligning_up_to_z(estRocky.up);
    std::vector<mrpt::math::TVector3D> rotated;
    for (const auto& n : rocky)
    {
        rotated.push_back(R.rotateVector(n));
    }
    ASSERT_NEAR_(wall_deviation_deg(rotated, {0, 0, 1}), devRocky, 1e-6);

    // No walls: NaN
    RoomOptions noWalls;
    noWalls.wallsAlongX = false;
    noWalls.wallsAlongY = false;
    ASSERT_(
        std::isnan(wall_deviation_deg(estimate_planar_normals(makeRoom(T, noWalls)), {0, 0, 1})));

    // A null up is an error
    bool thrown = false;
    try
    {
        [[maybe_unused]] const double d = wall_deviation_deg(plain, {0, 0, 0});
    }
    catch (const std::exception&)
    {
        thrown = true;
    }
    ASSERTMSG_(thrown, "A null up must be rejected");
}

void test_walls_flats_agreement()
{
    const auto T = tiltPose(1.0, 40.0);

    // A plain room: walls and floors agree.
    {
        const auto normals = estimate_planar_normals(makeRoom(T));
        const auto est     = estimate_up_from_normals(normals);
        std::cout << "  room: walls vs flats " << est.walls_flats_angle_deg << " deg\n";
        ASSERT_(std::isfinite(est.walls_flats_angle_deg));
        ASSERT_LT_(est.walls_flats_angle_deg, 0.2);
        ASSERT_(!est.references_disagree);
        ASSERT_(!est.walls_contradict_flats);
    }

    // The floor and ceiling slope 5 deg against plumb walls: flagged, with the angle.
    RoomOptions walls;
    walls.floor   = false;
    walls.ceiling = false;
    RoomOptions flats;
    flats.wallsAlongX       = false;
    flats.wallsAlongY       = false;
    auto       normals      = estimate_planar_normals(makeRoom(T, walls));
    const auto flatsNormals = estimate_planar_normals(makeRoom(tiltPose(5.0, 130.0) + T, flats));
    normals.insert(normals.end(), flatsNormals.begin(), flatsNormals.end());
    {
        const auto est = estimate_up_from_normals(normals);
        std::cout << "  sloped floor: walls vs flats " << est.walls_flats_angle_deg << " deg\n";
        ASSERT_NEAR_(est.walls_flats_angle_deg, 5.0, 0.3);
        ASSERT_(est.references_disagree);
        ASSERT_(est.walls_contradict_flats);
    }
    // A wider limit, or 0, accepts it, still reporting the angle.
    for (const double limit : {6.0, 0.0})
    {
        EstimateUpParams p;
        p.max_walls_flats_angle_deg = limit;
        const auto est              = estimate_up_from_normals(normals, p);
        ASSERT_NEAR_(est.walls_flats_angle_deg, 5.0, 0.3);
        ASSERT_(!est.references_disagree);
        ASSERT_(!est.walls_contradict_flats);
    }
    // Walls only: no flats to compare with.
    {
        EstimateUpParams p;
        p.flats_weight = 0;
        const auto est = estimate_up_from_normals(normals, p);
        ASSERT_(!std::isfinite(est.walls_flats_angle_deg));
        ASSERT_(!est.references_disagree);
    }
    // One wall direction: the walls alone cannot confirm the floors, which
    // are then not trusted (the estimate is still returned).
    {
        RoomOptions o;
        o.wallsAlongY       = false;
        const auto normals1 = estimate_planar_normals(makeRoom(tiltPose(5.0, 0.0), o));
        const auto est      = estimate_up_from_normals(normals1);
        ASSERT_(est.single_wall_direction);
        ASSERT_(!std::isfinite(est.walls_flats_angle_deg));
        ASSERT_(est.references_disagree);
        ASSERT_(!est.walls_contradict_flats);
        EstimateUpParams p;
        p.max_walls_flats_angle_deg = 0;
        ASSERT_(!estimate_up_from_normals(normals1, p).references_disagree);
    }
    // A negative limit is invalid.
    {
        EstimateUpParams p;
        p.max_walls_flats_angle_deg = -1;
        bool thrown                 = false;
        try
        {
            [[maybe_unused]] const auto est = estimate_up_from_normals(normals, p);
        }
        catch (const std::exception&)
        {
            thrown = true;
        }
        ASSERT_(thrown);
    }
}

// A unit vector at a random angle of `sigma` [rad] per axis from `n`.
mrpt::math::TVector3D perturb(const mrpt::math::TVector3D& n, double sigma, std::mt19937& rng)
{
    if (sigma <= 0)
    {
        return n;
    }
    std::normal_distribution<double> g(0.0, sigma);
    mrpt::math::TVector3D            v(n.x + g(rng), n.y + g(rng), n.z + g(rng));
    return v * (1.0 / v.norm());
}

struct CalibrationResult
{
    double empiricalSigmaX = 0;
    double empiricalSigmaY = 0;
    double reportedSigmaX  = 0;
    double reportedSigmaY  = 0;
    double meanErrorDeg    = 0;
};

// Monte Carlo of the up estimate on synthetic normals of a room tilted by
// `T`: `clusters` groups of `perCluster` normals per population (walls along
// X, walls along Y, flats), each group sharing an angular offset of
// `sigmaShared` [rad] plus `sigmaEach` [rad] per normal. Each group lies in
// its own cell: this checks the algebra of up_cov on groups that coincide
// with the cells, not how the normals of real clouds group.
CalibrationResult monteCarlo(
    const mrpt::poses::CPose3D& T, size_t clusters, size_t perCluster, double sigmaShared,
    double sigmaEach, bool givePoints, const EstimateUpParams& params, size_t trials)
{
    std::mt19937 rng(42);

    const std::array<mrpt::math::TVector3D, 3> bases = {
        T.rotateVector({1, 0, 0}), T.rotateVector({0, 1, 0}), T.rotateVector({0, 0, 1})};
    const auto trueUp = bases[2];

    std::vector<double> ex;
    std::vector<double> ey;
    double              repX = 0;
    double              repY = 0;
    double              err  = 0;

    for (size_t trial = 0; trial < trials; trial++)
    {
        std::vector<mrpt::math::TVector3D> normals;
        std::vector<mrpt::math::TPoint3Df> points;
        for (size_t b = 0; b < bases.size(); b++)
        {
            if (params.flats_weight == 0 && b == 2)
            {
                continue;
            }
            for (size_t c = 0; c < clusters; c++)
            {
                const auto shared = perturb(bases[b], sigmaShared, rng);
                const auto cell   = mrpt::math::TPoint3Df(
                      static_cast<float>(10.0 * c + 1.0), static_cast<float>(10.0 * b + 1.0), 1.0f);
                for (size_t i = 0; i < perCluster; i++)
                {
                    const auto n = perturb(shared, sigmaEach, rng);
                    normals.push_back((i % 2) ? n : -n);  // arbitrary signs
                    points.push_back(cell);
                }
            }
        }
        const auto est = estimate_up_from_normals(normals, params, givePoints ? &points : nullptr);
        ex.push_back(est.up.x - trueUp.x);
        ey.push_back(est.up.y - trueUp.y);
        repX += est.up_cov(0, 0);
        repY += est.up_cov(1, 1);
        err += mrpt::RAD2DEG(std::acos(mrpt::saturate_val(est.up.dot(trueUp), -1.0, 1.0)));
    }

    const auto rms = [](const std::vector<double>& v)
    {
        double m = 0;
        for (const double x : v)
        {
            m += x;
        }
        m /= static_cast<double>(v.size());
        double s = 0;
        for (const double x : v)
        {
            s += (x - m) * (x - m);
        }
        return std::sqrt(s / static_cast<double>(v.size() - 1));
    };

    const auto        n = static_cast<double>(trials);
    CalibrationResult r;
    r.empiricalSigmaX = mrpt::RAD2DEG(rms(ex));
    r.empiricalSigmaY = mrpt::RAD2DEG(rms(ey));
    r.reportedSigmaX  = mrpt::RAD2DEG(std::sqrt(repX / n));
    r.reportedSigmaY  = mrpt::RAD2DEG(std::sqrt(repY / n));
    r.meanErrorDeg    = err / n;
    return r;
}

void checkCalibrated(const CalibrationResult& r, const char* label)
{
    const double ratioX = r.reportedSigmaX / r.empiricalSigmaX;
    const double ratioY = r.reportedSigmaY / r.empiricalSigmaY;
    std::cout << "  " << label << ": sigma x reported " << r.reportedSigmaX << " vs empirical "
              << r.empiricalSigmaX << " deg (" << ratioX << "), y " << r.reportedSigmaY << " vs "
              << r.empiricalSigmaY << " (" << ratioY << ")\n";
    // 400 trials: the standard error of an empirical sigma is ~3.5 %
    ASSERT_GT_(ratioX, 0.85);
    ASSERT_LT_(ratioX, 1.15);
    ASSERT_GT_(ratioY, 0.85);
    ASSERT_LT_(ratioY, 1.15);
}

void test_covariance_independent_normals()
{
    const auto T = tiltPose(1.0, 60.0);

    EstimateUpParams withFlats;
    checkCalibrated(
        monteCarlo(T, 300, 1, 0.0, mrpt::DEG2RAD(2.0), false, withFlats, 400), "walls + flats");

    EstimateUpParams wallsOnly;
    wallsOnly.flats_weight = 0;
    checkCalibrated(
        monteCarlo(T, 300, 1, 0.0, mrpt::DEG2RAD(2.0), false, wallsOnly, 400), "walls only");
}

void test_covariance_grouped_errors()
{
    // Each group of 20 normals shares a 1 deg error, as the normals of one
    // leaning plane do:
    const auto T = tiltPose(0.5, 200.0);

    EstimateUpParams p;
    p.cluster_size = 2.0;
    checkCalibrated(
        monteCarlo(T, 40, 20, mrpt::DEG2RAD(1.0), mrpt::DEG2RAD(2.0), true, p, 400),
        "grouped, with points");

    // Without the points, every normal counts as independent: optimistic.
    const auto r = monteCarlo(T, 40, 20, mrpt::DEG2RAD(1.0), mrpt::DEG2RAD(2.0), false, p, 400);
    std::cout << "  grouped, no points: sigma x reported " << r.reportedSigmaX << " vs empirical "
              << r.empiricalSigmaX << " deg\n";
    ASSERT_LT_(r.reportedSigmaX, 0.6 * r.empiricalSigmaX);
}

void test_covariance_few_groups()
{
    const auto perNormal = [](const std::vector<mrpt::math::TVector3D>& normals)
    { return estimate_up_from_normals(normals).up_cov; };

    // The room at a known place, so the cells it falls in are known:
    for (const auto& [origin, cell, groups] :
         {std::tuple<double, double, size_t>{1.0, 25.0, 1},
          std::tuple<double, double, size_t>{14.0, 16.0, 2}})
    {
        const auto T =
            mrpt::poses::CPose3D::FromTranslation(origin, 1.0, 1.0) + tiltPose(1.0, 70.0);
        std::vector<mrpt::math::TPoint3Df> points;
        const auto normals = estimate_planar_normals(makeRoom(T), {}, &points);

        EstimateUpParams p;
        p.cluster_size = cell;
        const auto est = estimate_up_from_normals(normals, p, &points);
        std::cout << "  " << est.cov_groups << " group(s): sigma x " << est.up_sigmas_deg()[0]
                  << " deg, reliable " << est.cov_reliable << "\n";
        ASSERT_EQUAL_(est.cov_groups, groups);
        ASSERT_(!est.cov_reliable);
        // Falls back to the per-normal covariance, never a null or rank-1 one:
        const auto ind = perNormal(normals);
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                ASSERT_EQUAL_(est.up_cov(i, j), ind(i, j));
            }
        }
        const double det =
            est.up_cov(0, 0) * est.up_cov(1, 1) - est.up_cov(0, 1) * est.up_cov(1, 0);
        ASSERT_GT_(det, 0);
    }

    // Without cells (no points, or cluster_size 0) up_cov is the per-normal one:
    {
        const auto       normals = estimate_planar_normals(makeRoom(tiltPose(1.0, 70.0)));
        EstimateUpParams noCells;
        noCells.cluster_size = 0;
        ASSERT_(!estimate_up_from_normals(normals).cov_reliable);
        ASSERT_(!estimate_up_from_normals(normals, noCells).cov_reliable);
    }

    // Enough cells: grouped, and never below the per-normal covariance
    const auto T = mrpt::poses::CPose3D::FromTranslation(1.0, 1.0, 1.0) + tiltPose(1.0, 70.0);
    std::vector<mrpt::math::TPoint3Df> points;
    const auto                         normals = estimate_planar_normals(makeRoom(T), {}, &points);
    EstimateUpParams                   p;
    p.cluster_size = 1.0;
    const auto est = estimate_up_from_normals(normals, p, &points);
    ASSERT_(est.cov_reliable);
    ASSERT_GE_(est.cov_groups, p.min_cov_groups);
    const auto ind = perNormal(normals);
    ASSERT_GE_(est.up_cov(0, 0), ind(0, 0));
    ASSERT_GE_(est.up_cov(1, 1), ind(1, 1));
}

void test_covariance_bad_points()
{
    // Points that are not finite, far away, or with cells too small for an
    // integer index stay out of the cells, without undefined behavior.
    std::vector<mrpt::math::TPoint3Df> points;
    const auto normals = estimate_planar_normals(makeRoom(tiltPose(1.0, 45.0)), {}, &points);
    ASSERT_GT_(points.size(), 300UL);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (size_t i = 0; i < 100; i++)
    {
        points[i]       = {nan, 0.0f, 0.0f};
        points[100 + i] = {1e30f, 0.0f, 0.0f};
        points[200 + i] = {std::numeric_limits<float>::infinity(), 0.0f, 0.0f};
    }
    for (const double cell : {2.0, 1e-12})
    {
        EstimateUpParams p;
        p.cluster_size = cell;
        const auto est = estimate_up_from_normals(normals, p, &points);
        std::cout << "  cell " << cell << ": " << est.cov_groups << " groups, sigma x "
                  << est.up_sigmas_deg()[0] << " deg, reliable " << est.cov_reliable << "\n";
        ASSERT_(std::isfinite(est.up_cov(0, 0)) && std::isfinite(est.up_cov(1, 1)));
        ASSERT_(est.cov_reliable);
        ASSERT_LT_(est.cov_groups, normals.size() - 299);
    }
}

void test_covariance_uses_fit_classification()
{
    // One iteration classifies against +Z. Normals that +Z ignores but the
    // returned up would take for walls must not reach the covariance, since
    // they did not reach the fit either.
    EstimateUpParams p;
    p.iterations = 1;

    const auto normals = estimate_planar_normals(makeRoom(tiltPose(3.0, 0.0)));
    const auto base    = estimate_up_from_normals(normals, p);

    const double h = std::hypot(base.up.x, base.up.y);
    ASSERT_GT_(h, 0.04);
    // |n.z| = 0.26 (ignored at +Z), |n.up| ~ 0.21 (a wall against the result)
    const mrpt::math::TVector3D extra(-0.9656 * base.up.x / h, -0.9656 * base.up.y / h, 0.26);
    ASSERT_LT_(std::abs(extra.dot(base.up) / extra.norm()), p.wall_nz);

    auto withExtra = normals;
    for (int i = 0; i < 500; i++)
    {
        withExtra.push_back(extra * (1.0 / extra.norm()));
    }
    const auto est = estimate_up_from_normals(withExtra, p);
    ASSERT_(est.up == base.up);
    for (int i = 0; i < 2; i++)
    {
        for (int j = 0; j < 2; j++)
        {
            ASSERT_EQUAL_(est.up_cov(i, j), base.up_cov(i, j));
        }
    }
}

// A walk at 1 m/s, turning at 1.5 deg/s, whose estimated vertical drifts from
// 0 to 3 deg in 100 s about a turning axis. The drifted trajectory is the
// integral of the drifted velocity (fine steps), not the inverse of the
// leveling rule. One keyframe per second.
struct DriftingWalk
{
    std::vector<double>               times;
    std::vector<mrpt::poses::CPose3D> truth;
    std::vector<mrpt::poses::CPose3D> drifted;

    static mrpt::poses::CPose3D drift(double t)
    {
        return tiltPose(3.0 * t / 100.0, 30.0 + 0.5 * t);
    }

    DriftingWalk()
    {
        constexpr int        subSteps = 400;
        constexpr double     dt       = 1.0 / subSteps;
        mrpt::math::TPoint3D p(0, 0, 0);
        mrpt::math::TPoint3D q(0, 0, 0);
        for (int k = 0; k <= 100; k++)
        {
            const double t = k;
            if (k > 0)
            {
                for (int i = 0; i < subSteps; i++)
                {
                    const double ts  = t - 1.0 + (i + 0.5) * dt;
                    const double yaw = mrpt::DEG2RAD(1.5 * ts);
                    const auto   v   = mrpt::math::TVector3D(std::cos(yaw), std::sin(yaw), 0);
                    p                = p + v * dt;
                    q                = q + drift(ts).rotateVector(v) * dt;
                }
            }
            const double yaw = mrpt::DEG2RAD(1.5 * t);
            times.push_back(t);
            truth.push_back(mrpt::poses::CPose3D::FromXYZYawPitchRoll(p.x, p.y, p.z, yaw, 0, 0));
            drifted.push_back(mrpt::poses::CPose3D::FromRotationAndTranslation(
                drift(t).getRotationMatrix() * truth.back().getRotationMatrix(), q));
        }
    }
};

struct LevelErrors
{
    double maxAttInside = 0;  // between the first and last sample [deg]
    double maxAtt       = 0;  // [deg]
    double maxPos       = 0;  // [m]
};

LevelErrors levelErrors(
    const DriftingWalk& walk, const std::vector<mrpt::poses::CPose3D>& leveled, double tIn0,
    double tIn1)
{
    ASSERT_EQUAL_(leveled.size(), walk.truth.size());
    LevelErrors e;
    for (size_t k = 0; k < walk.truth.size(); k++)
    {
        const auto   up  = leveled[k].rotateVector({0, 0, 1});
        const auto   tu  = walk.truth[k].rotateVector({0, 0, 1});
        const double err = mrpt::RAD2DEG(std::acos(mrpt::saturate_val(up.dot(tu), -1.0, 1.0)));
        e.maxAtt         = std::max(e.maxAtt, err);
        if (walk.times[k] >= tIn0 && walk.times[k] <= tIn1)
        {
            e.maxAttInside = std::max(e.maxAttInside, err);
        }
        e.maxPos =
            std::max(e.maxPos, (leveled[k].translation() - walk.truth[k].translation()).norm());
        if (k > 0)
        {
            // Continuous: each step keeps its length
            const double a = (leveled[k].translation() - leveled[k - 1].translation()).norm();
            const double b =
                (walk.drifted[k].translation() - walk.drifted[k - 1].translation()).norm();
            ASSERT_NEAR_(a, b, 1e-9);
        }
    }
    return e;
}

void test_level_poses_from_up()
{
    const DriftingWalk walk;

    double driftedZ = 0;
    for (const auto& d : walk.drifted)
    {
        driftedZ = std::max(driftedZ, std::abs(d.z()));
    }
    ASSERT_GT_(driftedZ, 1.0);

    // Exact up samples every 0.25 s: only the integration rule is left. The
    // mid-time rotation of each step is second-order accurate (~0.1 mm here);
    // the rotation at either end of the step would leave ~4 mm.
    {
        std::vector<UpSample> samples;
        for (int i = 0; i <= 400; i++)
        {
            const double t = 0.25 * i;
            samples.push_back({t, DriftingWalk::drift(t).rotateVector({0, 0, 1})});
        }
        const auto e =
            levelErrors(walk, level_poses_from_up(walk.times, walk.drifted, samples), 0, 100);
        std::cout << "  exact up: attitude error max " << e.maxAtt << " deg, position error max "
                  << e.maxPos << " m (drifted |z| " << driftedZ << " m)\n";
        ASSERT_LT_(e.maxAtt, 0.002);
        ASSERT_LT_(e.maxPos, 0.001);
    }

    // Up estimated from a room cloud per 10 s window, leaning by the drift then:
    {
        std::vector<UpSample> samples;
        for (int w = 0; w < 10; w++)
        {
            const double tc  = 10.0 * w + 5.0;
            const auto   est = estimate_up_from_normals(
                  estimate_planar_normals(makeRoom(DriftingWalk::drift(tc))));
            samples.push_back({tc, est.up});
        }
        const auto e =
            levelErrors(walk, level_poses_from_up(walk.times, walk.drifted, samples), 5, 95);
        std::cout << "  windows: attitude error max " << e.maxAtt << " deg (" << e.maxAttInside
                  << " between window centers), position error max " << e.maxPos << " m\n";
        ASSERT_LT_(e.maxAttInside, 0.05);
        ASSERT_LT_(e.maxAtt, 0.2);
        ASSERT_LT_(e.maxPos, 0.05);
    }
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_recover_tilt();
        std::cout << "test_recover_tilt: Success" << std::endl;

        test_single_wall_direction_rejected();
        std::cout << "test_single_wall_direction_rejected: Success" << std::endl;

        test_single_wall_direction_with_floor();
        std::cout << "test_single_wall_direction_with_floor: Success" << std::endl;

        test_deterministic();
        std::cout << "test_deterministic: Success" << std::endl;

        test_walls_only_ignores_sloped_floor();
        std::cout << "test_walls_only_ignores_sloped_floor: Success" << std::endl;

        test_walls_only_single_direction_rejected();
        std::cout << "test_walls_only_single_direction_rejected: Success" << std::endl;

        test_walls_flats_agreement();
        std::cout << "test_walls_flats_agreement: Success" << std::endl;

        test_wall_deviation();
        std::cout << "test_wall_deviation: Success" << std::endl;

        test_covariance_independent_normals();
        std::cout << "test_covariance_independent_normals: Success" << std::endl;

        test_covariance_grouped_errors();
        std::cout << "test_covariance_grouped_errors: Success" << std::endl;

        test_covariance_few_groups();
        std::cout << "test_covariance_few_groups: Success" << std::endl;

        test_covariance_bad_points();
        std::cout << "test_covariance_bad_points: Success" << std::endl;

        test_covariance_uses_fit_classification();
        std::cout << "test_covariance_uses_fit_classification: Success" << std::endl;

        test_level_poses_from_up();
        std::cout << "test_level_poses_from_up: Success" << std::endl;

        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error:\n" << e.what() << std::endl;
        return 1;
    }
}
