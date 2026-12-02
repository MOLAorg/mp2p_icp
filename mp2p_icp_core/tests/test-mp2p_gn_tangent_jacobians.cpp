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
 * @file   test-mp2p_gn_tangent_jacobians.cpp
 * @brief  The GN solver's normal equations match the generic Jacobian product
 * @author Jose Luis Blanco Claraco
 * @date   Dec 2, 2026
 */

#include <mp2p_icp/Pairings.h>
#include <mp2p_icp/errorTerms.h>
#include <mp2p_icp/optimal_tf_gauss_newton.h>
#include <mp2p_icp/robust_kernels.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/Lie/SE.h>
#include <mrpt/random.h>

#include <Eigen/Dense>
#include <iostream>
#include <string>

namespace
{
using mrpt::poses::CPose3D;
using M6  = Eigen::Matrix<double, 6, 6>;
using V6  = Eigen::Matrix<double, 6, 1>;
using J36 = Eigen::Matrix<double, 3, 6>;

/** The solver and the reference below compute every per-pairing term with a
 *  few roundings each, and then sum a few hundred of them in different
 *  orders (the solver in fixed-size parallel chunks, the reference in one
 *  sequential pass). The sum of N terms may then differ by about N * eps
 *  relative to the sum of their magnitudes: 400 * 2.2e-16 = 1e-13, which the
 *  bound below leaves a margin over. An error in a Jacobian, a weight or a
 *  kernel changes H by orders of magnitude more. */
constexpr double REL_TOLERANCE_H = 1e-12;

/** The one-step solution: H^-1 g with H well conditioned here, so its relative
 *  error stays near that of H and g, times the step length (< 1 m). */
constexpr double TOLERANCE_POSE = 1e-9;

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

/** Noisy pairings of the given kinds near `pose`, with a few outliers so that
 *  the robust kernels have something to down-weight. */
mp2p_icp::Pairings make_pairings(const CPose3D& pose, const std::string& kinds, size_t count)
{
    auto& rng = mrpt::random::getRandomGenerator();

    constexpr double extent = 20.0;

    mp2p_icp::Pairings P;
    for (size_t i = 0; i < count; i++)
    {
        const double sigma  = (i % 10 == 0) ? 0.5 : 0.03;
        const auto   local  = random_point(extent);
        const auto   global = add_noise(pose.composePoint(local), sigma);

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

/** The measurement part of the normal equations as the solver used to build
 *  them: the 3x12 Jacobians of errorTerms.h times SE<3>::jacob_dDexpe_de(),
 *  the same weights and kernels, summed sequentially. */
struct Reference
{
    M6 H = M6::Zero();
    V6 g = V6::Zero();
};

Reference reference_normal_equations(
    const mp2p_icp::Pairings& in, const CPose3D& pose, const mp2p_icp::OptimalTF_GN_Parameters& gn)
{
    const auto kernel    = mp2p_icp::create_robust_kernel(gn.kernel, gn.kernelScale);
    const auto dDexpe_de = mrpt::poses::Lie::SE<3>::jacob_dDexpe_de(pose);
    const auto robust    = [&](double sqrNorm) { return kernel ? kernel(sqrNorm) : 1.0; };

    Reference  ref;
    const auto accum = [&](const mrpt::math::CMatrixFixed<double, 3, 12>& J1,
                           const mrpt::math::CVectorFixedDouble<3>& r, double pairWeight)
    {
        const double sqrNorm = r.asEigen().squaredNorm();
        const double w       = pairWeight * robust(pairWeight * sqrNorm);
        const J36    J       = J1.asEigen() * dDexpe_de.asEigen();
        ref.g += w * J.transpose() * r.asEigen();
        ref.H += w * J.transpose() * J;
    };

    mrpt::math::CMatrixFixed<double, 3, 12> J1;
    for (const auto& p : in.paired_pt2pt)
    {
        const auto r = mp2p_icp::error_point2point(p.local, p.global, pose, J1);
        accum(J1, r, gn.pairWeights.pt2pt);
    }
    for (const auto& p : in.paired_pt2ln)
    {
        const auto r = mp2p_icp::error_point2line(p, pose, J1);
        accum(J1, r, gn.pairWeights.pt2ln);
    }
    for (const auto& p : in.paired_pt2pl)
    {
        const auto r = mp2p_icp::error_point2plane(p, pose, J1);
        accum(J1, r, gn.pairWeights.pt2pl);
    }
    for (const auto& p : in.paired_pl2pl)
    {
        const auto r = mp2p_icp::error_plane2plane(p, pose, J1);
        accum(J1, r, gn.pairWeights.pl2pl);
    }
    // Whitened by the information matrix, kernel on the Mahalanobis norm
    // (no prior here, so the cov2cov block is not rescaled):
    for (const auto& p : in.paired_cov2cov)
    {
        const auto            r = mp2p_icp::error_point2point(p.local, p.global, pose, J1);
        const Eigen::Matrix3d W = p.cov_inv.asEigen().cast<double>();
        const double          w = robust(r.asEigen().dot(W * r.asEigen()));
        const J36             J = J1.asEigen() * dDexpe_de.asEigen();
        ref.g += w * J.transpose() * W * r.asEigen();
        ref.H += w * J.transpose() * W * J;
    }
    return ref;
}

void test_one_step_matches_generic_product()
{
    const CPose3D poses[] = {
        CPose3D::FromXYZYawPitchRoll(0, 0, 0, 0, 0, 0),
        CPose3D::FromXYZYawPitchRoll(2.0, -1.0, 0.5, 1.05, 0.17, -0.44),
        CPose3D::FromXYZYawPitchRoll(-35.0, 12.0, 3.0, -2.6, -0.6, 2.9),
        CPose3D::FromXYZYawPitchRoll(800.0, -600.0, 25.0, 0.3, 1.2, -1.1),
    };
    // pl2pl alone constrains no translation, so it always comes with points:
    const std::string kindSets[] = {
        "pt2pt", "pt2ln", "pt2pl", "pt2pt+pl2pl", "cov2cov", "pt2pt+pt2ln+pt2pl+pl2pl+cov2cov",
    };

    struct Config
    {
        std::string            name;
        mp2p_icp::RobustKernel kernel;
        double                 scale;
        mp2p_icp::PairWeights  weights;
    };
    mp2p_icp::PairWeights nonUnit;
    nonUnit.pt2pt = 0.7;
    nonUnit.pt2ln = 1.3;
    nonUnit.pt2pl = 2.5;
    nonUnit.pl2pl = 0.4;

    const Config configs[] = {
        {"no kernel", mp2p_icp::RobustKernel::None, 1.0, {}},
        {"Geman-McClure", mp2p_icp::RobustKernel::GemanMcClure, 2.449489742783178, {}},
        {"Cauchy, pair weights", mp2p_icp::RobustKernel::Cauchy, 0.5, nonUnit},
    };

    // The linearization point is off the true pose, so that residuals,
    // weights and the step are all far from zero:
    const auto offset = CPose3D::FromXYZYawPitchRoll(0.12, -0.08, 0.05, 0.03, -0.02, 0.015);

    for (const auto& pose : poses)
    {
        for (const auto& kinds : kindSets)
        {
            const auto P   = make_pairings(pose, kinds, 400);
            const auto lin = pose + offset;

            for (const auto& cfg : configs)
            {
                mp2p_icp::OptimalTF_GN_Parameters gn;
                gn.linearizationPoint     = lin;
                gn.maxInnerLoopIterations = 1;
                gn.kernel                 = cfg.kernel;
                gn.kernelScale            = cfg.scale;
                gn.pairWeights            = cfg.weights;

                mp2p_icp::OptimalTF_Result res;
                ASSERT_(mp2p_icp::optimal_tf_gauss_newton(P, res, gn));

                const Reference ref = reference_normal_equations(P, lin, gn);

                const M6     H    = res.measurement_information.asEigen();
                const double errH = (H - ref.H).cwiseAbs().maxCoeff() / ref.H.cwiseAbs().maxCoeff();

                const V6   delta = -ref.H.ldlt().solve(ref.g);
                const auto refSol =
                    lin + mrpt::poses::Lie::SE<3>::exp(mrpt::math::CVectorFixed<double, 6>(delta));
                const double errPose = (res.optimalPose.asVectorVal() - refSol.asVectorVal())
                                           .asEigen()
                                           .cwiseAbs()
                                           .maxCoeff();

                std::cout << "[gn_tangent_jacobians] " << kinds << ", " << cfg.name << " at "
                          << pose.asString() << ": H rel. diff " << errH << ", step diff "
                          << errPose << "\n";
                ASSERT_LT_(errH, REL_TOLERANCE_H);
                ASSERT_LT_(errPose, TOLERANCE_POSE);
            }
        }
    }
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        mrpt::random::getRandomGenerator().randomize(1234);

        test_one_step_matches_generic_product();
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
    return 0;
}
