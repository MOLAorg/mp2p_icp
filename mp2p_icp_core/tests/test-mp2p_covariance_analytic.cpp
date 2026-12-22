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
 * @file   test-mp2p_covariance_analytic.cpp
 * @brief  The analytic InverseHessian covariance reproduces the numeric one,
 *         and pairings that do not determine the pose do not make it throw
 * @author Jose Luis Blanco Claraco
 * @date   Dec 2, 2026
 */

#include <mp2p_icp/Pairings.h>
#include <mp2p_icp/covariance.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/random.h>

#include <Eigen/Dense>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

namespace
{
using mrpt::poses::CPose3D;
using Method = mp2p_icp::CovarianceParameters::Method;
using M6     = Eigen::Matrix<double, 6, 6>;

/** Central differences with a step h have a round-off error of about
 *  eps * |r| / h in each Jacobian entry, with |r| the magnitude of the
 *  transformed coordinates: 2.2e-16 * 1e3 m / 1e-7 = 2e-6 at a kilometer from
 *  the origin, the farthest pose below, and the truncation error, h^2 times a
 *  third derivative, is far below that. Hence this bound on how much the
 *  variance may differ along any direction. */
constexpr double REL_TOLERANCE = 1e-5;

mrpt::math::TPoint3D random_point(double extent)
{
    auto& rng = mrpt::random::getRandomGenerator();
    return {
        rng.drawUniform(-extent, extent), rng.drawUniform(-extent, extent),
        rng.drawUniform(-0.2 * extent, 0.2 * extent)};
}

mrpt::math::TVector3D random_unit_vector()
{
    auto&                 rng = mrpt::random::getRandomGenerator();
    mrpt::math::TVector3D v(
        rng.drawGaussian1D_normalized(), rng.drawGaussian1D_normalized(),
        rng.drawGaussian1D_normalized());
    return v * (1.0 / v.norm());
}

mrpt::math::TPoint3D add_noise(const mrpt::math::TPoint3D& p, double sigma)
{
    auto& rng = mrpt::random::getRandomGenerator();
    return {
        p.x + rng.drawGaussian1D(0, sigma), p.y + rng.drawGaussian1D(0, sigma),
        p.z + rng.drawGaussian1D(0, sigma)};
}

/** Pairings of every kind the analytic path supports, near `pose`: noisy
 *  correspondences, so that chi^2 / dof scales the result as well. */
mp2p_icp::Pairings make_pairings(const CPose3D& pose, const std::string& kinds, size_t count)
{
    auto& rng = mrpt::random::getRandomGenerator();

    constexpr double extent = 20.0;
    constexpr double sigma  = 0.03;

    mp2p_icp::Pairings P;
    for (size_t i = 0; i < count; i++)
    {
        const auto local  = random_point(extent);
        const auto global = add_noise(pose.composePoint(local), sigma);

        if (kinds.find("pt2pt") != std::string::npos)
        {
            P.paired_pt2pt.emplace_back(
                static_cast<uint32_t>(i), static_cast<uint32_t>(i), global.cast<float>(),
                local.cast<float>());
        }
        if (kinds.find("pt2ln") != std::string::npos)
        {
            auto& p    = P.paired_pt2ln.emplace_back();
            p.pt_local = local;
            // Some lines with a non-unit director, as the residual allows:
            const auto u = random_unit_vector() * rng.drawUniform(0.5, 2.0);
            p.ln_global  = mrpt::math::TLine3D::FromPointAndDirector(global, u);
        }
        if (kinds.find("pt2pl") != std::string::npos)
        {
            auto& p    = P.paired_pt2pl.emplace_back();
            p.pt_local = local.cast<float>();
            // Some planes with a non-unit normal, as the residual allows:
            const auto n = random_unit_vector() * rng.drawUniform(0.5, 2.0);
            p.pl_global  = mp2p_icp::plane_patch_t(
                 mrpt::math::TPlane3D::FromPointAndNormal(global, n), global);
        }
        if (kinds.find("pl2pl") != std::string::npos)
        {
            auto&      p  = P.paired_pl2pl.emplace_back();
            const auto nl = random_unit_vector();
            auto       ng = pose.rotateVector(nl);
            ng            = add_noise(mrpt::math::TPoint3D(ng), 0.01);
            p.p_local =
                mp2p_icp::plane_patch_t(mrpt::math::TPlane3D::FromPointAndNormal(local, nl), local);
            p.p_global = mp2p_icp::plane_patch_t(
                mrpt::math::TPlane3D::FromPointAndNormal(global, ng), global);
        }
        if (kinds.find("cov2cov") != std::string::npos)
        {
            auto& p  = P.paired_cov2cov.emplace_back();
            p.local  = local.cast<float>();
            p.global = global.cast<float>();
            // An anisotropic information matrix, as a GICP surface gives:
            Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
            for (int r = 0; r < 3; r++)
            {
                for (int c = 0; c < 3; c++)
                {
                    A(r, c) = rng.drawGaussian1D_normalized();
                }
            }
            const Eigen::Matrix3d cov =
                1e-4 * (A * A.transpose() + 0.05 * Eigen::Matrix3d::Identity());
            p.cov_inv.asEigen() = cov.inverse().cast<float>();
        }
    }
    return P;
}

/** max |lambda(C_ref^-1 C) - 1|: the largest relative change of the variance
 *  along any direction, which does not depend on units or conditioning. */
double max_relative_variance_change(const M6& Cref, const M6& C)
{
    const Eigen::GeneralizedSelfAdjointEigenSolver<M6> es(C, Cref, Eigen::EigenvaluesOnly);
    return (es.eigenvalues().array() - 1.0).abs().maxCoeff();
}

M6 covariance_by(const mp2p_icp::Pairings& P, const CPose3D& pose, Method method)
{
    mp2p_icp::CovarianceParameters par;
    par.method = method;
    return mp2p_icp::covariance(P, pose, par).asEigen();
}

void test_analytic_matches_numeric()
{
    const CPose3D poses[] = {
        CPose3D::FromXYZYawPitchRoll(0, 0, 0, 0, 0, 0),
        CPose3D::FromXYZYawPitchRoll(2.0, -1.0, 0.5, 1.05, 0.17, -0.44),
        CPose3D::FromXYZYawPitchRoll(-35.0, 12.0, 3.0, -2.6, -0.6, 2.9),
        CPose3D::FromXYZYawPitchRoll(800.0, -600.0, 25.0, 0.3, 1.2, -1.1),
    };
    const std::string kindSets[] = {
        "pt2pt", "pt2ln", "pt2pl", "pt2pt+pl2pl", "cov2cov", "pt2pt+pt2ln+pt2pl+pl2pl+cov2cov",
    };

    for (const auto& pose : poses)
    {
        for (const auto& kinds : kindSets)
        {
            const auto P = make_pairings(pose, kinds, 400);

            const M6 numeric  = covariance_by(P, pose, Method::InverseHessianNumeric);
            const M6 analytic = covariance_by(P, pose, Method::InverseHessian);

            const double dev = max_relative_variance_change(numeric, analytic);
            std::cout << "[covariance_analytic] " << kinds << " at " << pose.asString()
                      << ": max relative variance change " << dev << "\n";
            ASSERT_LT_(dev, REL_TOLERANCE);
            ASSERT_LT_((analytic - analytic.transpose()).norm(), 1e-12 * analytic.norm());
        }
    }
}

/** Line-to-line pairings take the numeric path, whatever the method name. */
void test_line2line_falls_back_to_numeric()
{
    const auto pose = CPose3D::FromXYZYawPitchRoll(1.0, 2.0, 0.3, 0.4, -0.2, 0.1);
    auto       P    = make_pairings(pose, "pt2pt", 200);

    auto& l              = P.paired_ln2ln.emplace_back();
    l.ln_local           = mrpt::math::TLine3D::FromPointAndDirector({1, 0, 0}, {0, 0, 1});
    const auto gBase     = pose.composePoint(mrpt::math::TPoint3D(1, 0, 0));
    const auto gDirector = pose.rotateVector(mrpt::math::TVector3D(0, 0, 1));
    l.ln_global          = mrpt::math::TLine3D::FromPointAndDirector(gBase, gDirector);

    const M6 numeric  = covariance_by(P, pose, Method::InverseHessianNumeric);
    const M6 analytic = covariance_by(P, pose, Method::InverseHessian);
    ASSERT_((numeric.array() == analytic.array()).all());
    std::cout << "[covariance_analytic] line-to-line falls back to numeric: OK\n";
}

/** Pairings that leave the pose undetermined give a large finite covariance. */
void test_undetermined_pose()
{
    // A single point does not constrain the rotation:
    mp2p_icp::Pairings onePoint;
    onePoint.paired_pt2pt.emplace_back().local = {1.0f, 0.0f, 0.0f};
    onePoint.paired_pt2pt.back().global        = {1.0f, 0.0f, 0.0f};

    // Points on one plane constrain neither the sliding along it nor the yaw:
    mp2p_icp::Pairings onePlane;
    for (int i = 0; i < 20; i++)
    {
        auto& p              = onePlane.paired_pt2pl.emplace_back();
        p.pt_local           = {static_cast<float>(i % 5), static_cast<float>(i / 5), 0.01f};
        p.pl_global.plane    = mrpt::math::TPlane::FromPointAndNormal({0, 0, 0}, {0, 0, 1});
        p.pl_global.centroid = {0, 0, 0};
    }

    // Not finite:
    mp2p_icp::Pairings notFinite          = onePoint;
    notFinite.paired_pt2pt.back().local.x = std::numeric_limits<float>::quiet_NaN();

    for (const auto& P : {onePoint, onePlane, notFinite})
    {
        for (const auto method :
             {Method::InverseHessian, Method::InverseHessianNumeric, Method::Censi3D})
        {
            const M6 cov = covariance_by(P, CPose3D::Identity(), method);
            ASSERT_(cov.allFinite());
            ASSERT_GE_(cov.diagonal().maxCoeff(), 1e3);
        }
        const M6 cov = covariance_by(P, CPose3D::Identity(), Method::InverseHessian);
        ASSERT_(cov.isApprox(1e6 * M6::Identity()));
    }
    std::cout << "[covariance_analytic] undetermined pose: OK\n";
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        mrpt::random::getRandomGenerator().randomize(4321);

        test_analytic_matches_numeric();
        test_line2line_falls_back_to_numeric();
        test_undetermined_pose();
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
    return 0;
}
