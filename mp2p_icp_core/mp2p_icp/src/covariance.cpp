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
 * @file   covariance.cpp
 * @brief  Covariance estimation methods for ICP results
 * @author Jose Luis Blanco Claraco
 * @date   Jun 9, 2020
 */

#include <mp2p_icp/covariance.h>
#include <mp2p_icp/errorTerms.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/math/CVectorDynamic.h>
#include <mrpt/math/num_jacobian.h>

#include <Eigen/Dense>
#include <cmath>
#include <optional>
#include <vector>

#if defined(MP2P_HAS_TBB)
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

#include "tangent_jacobians.h"

using namespace mp2p_icp;

namespace
{
using M6 = Eigen::Matrix<double, 6, 6>;
using internal::J36;
using internal::jacobian_pl2pl;
using internal::jacobian_point;
using internal::jacobian_pt2ln;
using internal::jacobian_pt2pl;

/** The covariance of a pose that the pairings do not determine. */
mrpt::math::CMatrixDouble66 covariance_undetermined()
{
    mrpt::math::CMatrixDouble66 cov;
    cov.setDiagonal(1e6);
    return cov;
}

/** Inverse of a Gauss-Newton Hessian, or nothing if it is not finite and
 *  positive definite: too few pairings, or a direction they do not constrain. */
std::optional<mrpt::math::CMatrixDouble66> inverse_of_hessian(
    const mrpt::math::CMatrixDouble66& hessian)
{
    if (!hessian.asEigen().allFinite())
    {
        return std::nullopt;
    }
    const Eigen::LLT<M6> llt(hessian.asEigen());
    if (llt.info() != Eigen::Success)
    {
        return std::nullopt;
    }
    mrpt::math::CMatrixDouble66 inv;
    inv.asEigen() = llt.solve(M6::Identity());
    return inv;
}

/** Apply the per-axis floor (in std-dev) to the diagonal of `cov`. */
void apply_floor(mrpt::math::CMatrixDouble66& cov, const CovarianceParameters& p)
{
    const double sx = p.floor_sigma_xyz * p.floor_sigma_xyz;
    const double sa = p.floor_sigma_angles * p.floor_sigma_angles;
    if (sx > 0)
    {
        for (int i = 0; i < 3; ++i)
        {
            cov(i, i) += sx;
        }
    }
    if (sa > 0)
    {
        for (int i = 3; i < 6; ++i)
        {
            cov(i, i) += sa;
        }
    }
}

/** A-posteriori residual-variance scaling: cov *= chi^2 / (m - n), with m
 *  scalar residuals and n = 6 pose parameters. */
void scale_by_residual_variance(mrpt::math::CMatrixDouble66& cov, double chi2, size_t m)
{
    const int dof = static_cast<int>(m) - 6;
    if (dof > 0 && std::isfinite(chi2))
    {
        cov.asEigen() *= chi2 / static_cast<double>(dof);
    }
}

mrpt::math::CMatrixDouble66 covariance_inverse_hessian_numeric(
    const Pairings& in, const mrpt::poses::CPose3D& finalAlignSolution,
    const CovarianceParameters& param)
{
    mrpt::math::CMatrixDouble61 xInitial;
    xInitial[0] = finalAlignSolution.x();
    xInitial[1] = finalAlignSolution.y();
    xInitial[2] = finalAlignSolution.z();
    xInitial[3] = finalAlignSolution.yaw();
    xInitial[4] = finalAlignSolution.pitch();
    xInitial[5] = finalAlignSolution.roll();

    mrpt::math::CMatrixDouble61 xIncrs;
    for (int i = 0; i < 3; i++)
    {
        xIncrs[i] = param.finDif_xyz;
    }
    for (int i = 0; i < 3; i++)
    {
        xIncrs[3 + i] = param.finDif_angles;
    }

    struct LambdaParams
    {
    };

    LambdaParams lmbParams;

    auto errorLambda = [&](const mrpt::math::CMatrixDouble61& x, const LambdaParams&,
                           mrpt::math::CVectorDouble&         err)
    {
        mrpt::poses::CPose3D pose;
        pose.setFromValues(x[0], x[1], x[2], x[3], x[4], x[5]);

        const auto nPt2Pt   = in.paired_pt2pt.size();
        const auto nPt2Ln   = in.paired_pt2ln.size();
        const auto nPt2Pl   = in.paired_pt2pl.size();
        const auto nPl2Pl   = in.paired_pl2pl.size();
        const auto nLn2Ln   = in.paired_ln2ln.size();
        const auto nCov2Cov = in.paired_cov2cov.size();

        const auto nErrorTerms = (nPt2Pt + nPl2Pl + nPt2Ln + nPt2Pl + nCov2Cov) * 3 + nLn2Ln * 4;
        ASSERT_(nErrorTerms > 0);
        err.resize(nErrorTerms);

        for (size_t idx_pt = 0; idx_pt < nPt2Pt; idx_pt++)
        {
            const auto&                       p = in.paired_pt2pt[idx_pt];
            mrpt::math::CVectorFixedDouble<3> ret =
                mp2p_icp::error_point2point(p.local, p.global, pose);
            err.block<3, 1>(static_cast<int>(idx_pt * 3), 0) = ret.asEigen();
        }
        auto base_idx = nPt2Pt * 3;

        for (size_t idx_pt = 0; idx_pt < nPt2Ln; idx_pt++)
        {
            const auto&                       p   = in.paired_pt2ln[idx_pt];
            mrpt::math::CVectorFixedDouble<3> ret = mp2p_icp::error_point2line(p, pose);
            err.block<3, 1>(static_cast<int>(base_idx + idx_pt * 3), 0) = ret.asEigen();
        }
        base_idx += nPt2Ln * 3;

        for (size_t idx_ln = 0; idx_ln < nLn2Ln; idx_ln++)
        {
            const auto&                       p   = in.paired_ln2ln[idx_ln];
            mrpt::math::CVectorFixedDouble<4> ret = mp2p_icp::error_line2line(p, pose);
            err.block<4, 1>(static_cast<int>(base_idx + idx_ln * 4), 0) = ret.asEigen();
        }
        base_idx += nLn2Ln * 4;

        for (size_t idx_pl = 0; idx_pl < nPt2Pl; idx_pl++)
        {
            const auto&                       p   = in.paired_pt2pl[idx_pl];
            mrpt::math::CVectorFixedDouble<3> ret = mp2p_icp::error_point2plane(p, pose);
            err.block<3, 1>(static_cast<int>(base_idx + idx_pl * 3), 0) = ret.asEigen();
        }
        base_idx += nPt2Pl * 3;

        for (size_t idx_pl = 0; idx_pl < nPl2Pl; idx_pl++)
        {
            const auto&                       p   = in.paired_pl2pl[idx_pl];
            mrpt::math::CVectorFixedDouble<3> ret = mp2p_icp::error_plane2plane(p, pose);
            err.block<3, 1>(static_cast<int>(base_idx + idx_pl * 3), 0) = ret.asEigen();
        }
        base_idx += nPl2Pl * 3;

        for (size_t idx_cov2cov = 0; idx_cov2cov < nCov2Cov; idx_cov2cov++)
        {
            const auto& p = in.paired_cov2cov[idx_cov2cov];

            const mrpt::math::CVectorFixedDouble<3> ret =
                mp2p_icp::error_point2point(p.local, p.global, pose);

            const Eigen::Matrix3d cov_inv = p.cov_inv.asEigen().cast<double>();

            // Whitening: residual = L^T * e, where L L^T = cov_inv (Cholesky).
            // This way Jacobian^T * Jacobian directly accumulates the proper
            // information matrix J^T * cov_inv * J, matching the GN solver.
            const Eigen::Matrix3d L_T = Eigen::LLT<Eigen::Matrix3d>(cov_inv).matrixU();
            err.block<3, 1>(static_cast<int>(base_idx + idx_cov2cov * 3), 0) = L_T * ret.asEigen();
        }
    };

    mrpt::math::CMatrixDouble jacob;
    mrpt::math::estimateJacobian(
        xInitial,
        std::function<void(
            const mrpt::math::CMatrixDouble61&, const LambdaParams&, mrpt::math::CVectorDouble&)>(
            errorLambda),
        xIncrs, lmbParams, jacob);

    const mrpt::math::CMatrixDouble66 hessian(jacob.asEigen().transpose() * jacob.asEigen());

    auto cov = inverse_of_hessian(hessian);
    if (!cov)
    {
        return covariance_undetermined();
    }

    mrpt::math::CVectorDouble errAtOpt;
    errorLambda(xInitial, lmbParams, errAtOpt);
    scale_by_residual_variance(
        *cov, errAtOpt.asEigen().squaredNorm(), static_cast<size_t>(errAtOpt.size()));

    return *cov;
}

/** Jacobian of the right tangent perturbation eps of `pose` with respect to
 *  its `[x y z yaw pitch roll]` coordinates: the inverse of
 *  jacobian_ypr_wrt_tangent(), written in closed form so that it stays finite
 *  at pitch = +-90 deg, where only the ypr Hessian becomes singular. */
M6 jacobian_tangent_wrt_ypr(const mrpt::poses::CPose3D& pose)
{
    const double cp = std::cos(pose.pitch());
    const double sp = std::sin(pose.pitch());
    const double cr = std::cos(pose.roll());
    const double sr = std::sin(pose.roll());

    M6 D                = M6::Zero();
    D.block<3, 3>(0, 0) = pose.getRotationMatrix().asEigen().transpose();

    // Body angular rate from the yaw, pitch and roll rates:
    D(3, 3) = -sp;
    D(3, 5) = 1.0;
    D(4, 3) = sr * cp;
    D(4, 4) = cr;
    D(5, 3) = cr * cp;
    D(5, 4) = -sr;
    return D;
}

/** The same estimate as covariance_inverse_hessian_numeric(), with the
 *  Hessian accumulated from analytic Jacobians in the solver's SE(3) tangent,
 *  and then expressed in [x y z yaw pitch roll]. */
mrpt::math::CMatrixDouble66 covariance_inverse_hessian(
    const Pairings& in, const mrpt::poses::CPose3D& pose, const CovarianceParameters& param)
{
    // Line-to-line pairings have no verified analytic Jacobian:
    if (!in.paired_ln2ln.empty())
    {
        return covariance_inverse_hessian_numeric(in, pose, param);
    }

    const Eigen::Matrix3d R = pose.getRotationMatrix().asEigen();

    M6     H    = M6::Zero();
    double chi2 = 0;

    // Unit-weight residuals, as in the numeric version:
    auto accum = [&](const J36& J, const mrpt::math::CVectorFixedDouble<3>& err)
    {
        H.noalias() += J.transpose() * J;
        chi2 += err.asEigen().squaredNorm();
    };

    for (const auto& p : in.paired_pt2pt)
    {
        accum(jacobian_point(R, p.local), mp2p_icp::error_point2point(p.local, p.global, pose));
    }
    for (const auto& p : in.paired_pt2ln)
    {
        accum(jacobian_pt2ln(R, p), mp2p_icp::error_point2line(p, pose));
    }
    for (const auto& p : in.paired_pt2pl)
    {
        accum(jacobian_pt2pl(R, p), mp2p_icp::error_point2plane(p, pose));
    }
    for (const auto& p : in.paired_pl2pl)
    {
        accum(jacobian_pl2pl(R, p), mp2p_icp::error_plane2plane(p, pose));
    }
    // Residuals whitened by their information matrix:
    for (const auto& p : in.paired_cov2cov)
    {
        const auto            err = mp2p_icp::error_point2point(p.local, p.global, pose);
        const J36             J   = jacobian_point(R, p.local);
        const Eigen::Matrix3d W   = p.cov_inv.asEigen().cast<double>();
        H.noalias() += J.transpose() * W * J;
        chi2 += err.asEigen().dot(W * err.asEigen());
    }

    const M6                    D = jacobian_tangent_wrt_ypr(pose);
    mrpt::math::CMatrixDouble66 hessian;
    hessian.asEigen() = D.transpose() * H * D;

    auto cov = inverse_of_hessian(hessian);
    if (!cov)
    {
        return covariance_undetermined();
    }

    const size_t m = 3 * (in.paired_pt2pt.size() + in.paired_pt2ln.size() + in.paired_pt2pl.size() +
                          in.paired_pl2pl.size() + in.paired_cov2cov.size());
    scale_by_residual_variance(*cov, chi2, m);

    return *cov;
}

/** Censi-style sandwich H^{-1} M H^{-1}, computed analytically using the
 *  same SE(3) Jacobians as the GN solver.
 *
 *  Currently supports pt2pt and cov2cov pairings (the dominant cases for
 *  the cov2cov pipeline). pt2ln / pt2pl / pl2pl pairings, if present, are
 *  accumulated with isotropic Sigma_z = defaultPointSigma^2 * I as a
 *  reasonable fallback. ln2ln pairings are skipped.
 */
mrpt::math::CMatrixDouble66 covariance_censi3d(
    const Pairings& in, const mrpt::poses::CPose3D& pose, const CovarianceParameters& p)
{
    M6 H = M6::Zero();
    M6 M = M6::Zero();

    const Eigen::Matrix3d R = pose.getRotationMatrix().asEigen();

    const double          s2              = p.defaultPointSigma * p.defaultPointSigma;
    const Eigen::Matrix3d Sigma_iso_pt2pt = s2 * Eigen::Matrix3d::Identity();

    auto accum_3x6 = [&](const J36& J, const Eigen::Matrix3d& Sigma_z)
    {
        H.noalias() += J.transpose() * J;
        M.noalias() += J.transpose() * Sigma_z * J;
    };

    // pt2pt: assume isotropic sensor noise.
    for (const auto& pr : in.paired_pt2pt)
    {
        accum_3x6(jacobian_point(R, pr.local), Sigma_iso_pt2pt);
    }

    // cov2cov: per-pair Sigma_z = inv(cov_inv), maybe bounded.
    const double minInfo = p.max_pair_sigma > 0 ? 1.0 / (p.max_pair_sigma * p.max_pair_sigma) : 0.0;
    const auto   sigmaOf = [&](const point_with_cov_pair_t& pr) -> Eigen::Matrix3d
    {
        const Eigen::Matrix3d cov_inv = pr.cov_inv.asEigen().cast<double>();
        Eigen::Matrix3d       Sigma_z;
        // Assigned, not returned as expressions: Eigen evaluates them in another
        // order then, which changes the last digits.
        if (minInfo > 0)
        {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
            es.computeDirect(cov_inv);
            const Eigen::Vector3d variances = es.eigenvalues().cwiseMax(minInfo).cwiseInverse();
            Sigma_z = es.eigenvectors() * variances.asDiagonal() * es.eigenvectors().transpose();
        }
        else
        {
            // Use LDLT-based solve to avoid forming an explicit inverse on
            // ill-conditioned matrices.
            Sigma_z = cov_inv.ldlt().solve(Eigen::Matrix3d::Identity());
        }
        return Sigma_z;
    };

    // Most of the cost is here, in independent terms. They are added up later, one by
    // one and in order, so the result does not depend on the number of threads.
    std::vector<Eigen::Matrix3d> sigmas(in.paired_cov2cov.size());
#if defined(MP2P_HAS_TBB)
    constexpr size_t GRAIN_SIZE = 256;
    tbb::parallel_for(
        tbb::blocked_range<size_t>(0, sigmas.size(), GRAIN_SIZE),
        [&](const tbb::blocked_range<size_t>& r)
        {
            for (size_t i = r.begin(); i < r.end(); i++)
            {
                sigmas[i] = sigmaOf(in.paired_cov2cov[i]);
            }
        });
#else
    for (size_t i = 0; i < sigmas.size(); i++)
    {
        sigmas[i] = sigmaOf(in.paired_cov2cov[i]);
    }
#endif
    for (size_t i = 0; i < sigmas.size(); i++)
    {
        accum_3x6(jacobian_point(R, in.paired_cov2cov[i].local), sigmas[i]);
    }

    // Other 3-D residual pairings: fall back to isotropic noise.
    for (const auto& pr : in.paired_pt2ln)
    {
        accum_3x6(jacobian_pt2ln(R, pr), Sigma_iso_pt2pt);
    }
    for (const auto& pr : in.paired_pt2pl)
    {
        accum_3x6(jacobian_pt2pl(R, pr), Sigma_iso_pt2pt);
    }
    for (const auto& pr : in.paired_pl2pl)
    {
        // Plane-normal residual is dimensionless; treat with unit-noise
        // approximation. (ln2ln pairings are intentionally skipped here.)
        accum_3x6(jacobian_pl2pl(R, pr), Eigen::Matrix3d::Identity());
    }

    // Sandwich cov = H^{-1} M H^{-1}, computed via two LDLT solves on H.
    Eigen::LDLT<M6> Hldlt(H);
    const auto      d = Hldlt.vectorD();
    if ((d.array().abs() < 1e-12).any() || !d.allFinite())  // safety numerical check
    {
        return covariance_undetermined();
    }
    const M6 Hinv_M    = Hldlt.solve(M);
    const M6 cov_eigen = Hldlt.solve(Hinv_M.transpose()).transpose();

    // That is the covariance of the tangent perturbation the Jacobians above
    // are taken in (pose * exp(eps)), not of [x y z yaw pitch roll]:
    mrpt::math::CMatrixDouble66 covTangent;
    covTangent.asEigen() = cov_eigen;
    return covariance_tangent_to_ypr(covTangent, pose);
}

}  // namespace

mrpt::math::CMatrixDouble66 mp2p_icp::covariance(
    const Pairings& in, const mrpt::poses::CPose3D& finalAlignSolution,
    const CovarianceParameters& param)
{
    if (in.empty())
    {
        auto cov = covariance_undetermined();
        apply_floor(cov, param);
        return cov;
    }

    mrpt::math::CMatrixDouble66 cov;
    switch (param.method)
    {
        case CovarianceParameters::Method::InverseHessian:
            cov = covariance_inverse_hessian(in, finalAlignSolution, param);
            break;
        case CovarianceParameters::Method::InverseHessianNumeric:
            cov = covariance_inverse_hessian_numeric(in, finalAlignSolution, param);
            break;
        case CovarianceParameters::Method::Censi3D:
            cov = covariance_censi3d(in, finalAlignSolution, param);
            break;
    }

    apply_floor(cov, param);
    return cov;
}

void CovarianceParameters::load_from(const mrpt::containers::yaml& p)
{
    if (p.has("method"))
    {
        method = mrpt::typemeta::TEnumType<Method>::name2value(p["method"].as<std::string>());
    }
    MCP_LOAD_OPT(p, defaultPointSigma);
    MCP_LOAD_OPT(p, max_pair_sigma);
    MCP_LOAD_OPT(p, floor_sigma_xyz);
    MCP_LOAD_OPT(p, floor_sigma_angles);
    if (p.has("floor_sigma_angles_deg"))
    {
        floor_sigma_angles = mrpt::DEG2RAD(p["floor_sigma_angles_deg"].as<double>());
    }
    MCP_LOAD_OPT(p, finDif_xyz);
    MCP_LOAD_OPT(p, finDif_angles);
}

void CovarianceParameters::save_to(mrpt::containers::yaml& p) const
{
    p["method"] = mrpt::typemeta::TEnumType<Method>::value2name(method);
    MCP_SAVE(p, defaultPointSigma);
    MCP_SAVE(p, max_pair_sigma);
    MCP_SAVE(p, floor_sigma_xyz);
    MCP_SAVE(p, floor_sigma_angles);
    MCP_SAVE(p, finDif_xyz);
    MCP_SAVE(p, finDif_angles);
}

mrpt::math::CMatrixDouble66 mp2p_icp::jacobian_ypr_wrt_tangent(const mrpt::poses::CPose3D& pose)
{
    // MRPT's SE(3) pseudo-exponential leaves the translation unrotated, so
    // pose * exp([rho, omega]) = [R * Exp(omega) | t + R * rho]: the
    // translation only depends on rho, through R.
    //
    // For R = Rz(yaw) * Ry(pitch) * Rx(roll), a body angular rate omega and the
    // Euler angle rates are related by
    //   omega = [ roll' - sin(pitch) * yaw',
    //             cos(roll) * pitch' + sin(roll) * cos(pitch) * yaw',
    //            -sin(roll) * pitch' + cos(roll) * cos(pitch) * yaw' ]
    // whose inverse is the rotation block below.
    const double cp = std::cos(pose.pitch());
    const double sp = std::sin(pose.pitch());
    const double cr = std::cos(pose.roll());
    const double sr = std::sin(pose.roll());

    // Gimbal lock: yaw and roll are undefined there; keep the result finite.
    constexpr double MIN_COS_PITCH = 1e-9;
    const double     cpSafe = std::abs(cp) < MIN_COS_PITCH ? std::copysign(MIN_COS_PITCH, cp) : cp;

    mrpt::math::CMatrixDouble66 J;
    J.setZero();
    J.asEigen().block<3, 3>(0, 0) = pose.getRotationMatrix().asEigen();

    // yaw:
    J(3, 4) = sr / cpSafe;
    J(3, 5) = cr / cpSafe;
    // pitch:
    J(4, 4) = cr;
    J(4, 5) = -sr;
    // roll:
    J(5, 3) = 1.0;
    J(5, 4) = sr * sp / cpSafe;
    J(5, 5) = cr * sp / cpSafe;

    return J;
}

mrpt::math::CMatrixDouble66 mp2p_icp::covariance_tangent_to_ypr(
    const mrpt::math::CMatrixDouble66& covTangent, const mrpt::poses::CPose3D& pose)
{
    const M6 J = jacobian_ypr_wrt_tangent(pose).asEigen();

    mrpt::math::CMatrixDouble66 cov;
    cov.asEigen() = J * covTangent.asEigen() * J.transpose();
    return cov;
}

mrpt::math::CMatrixDouble66 mp2p_icp::information_ypr_to_tangent(
    const mrpt::math::CMatrixDouble66& infoYpr, const mrpt::poses::CPose3D& pose)
{
    const M6 J = jacobian_ypr_wrt_tangent(pose).asEigen();

    mrpt::math::CMatrixDouble66 info;
    info.asEigen() = J.transpose() * infoYpr.asEigen() * J;
    return info;
}

// other ideas?
// See: http://censi.mit.edu/pub/research/2007-icra-icpcov-slides.pdf
