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
 * @file   optimal_tf_gauss_newton.cpp
 * @brief  Iterative non-linear optimizer for the optimal SE(3) transformation from diverse pairings
 * @author Jose Luis Blanco Claraco
 * @date   Jun 16, 2019
 */

#include <mp2p_icp/errorTerms.h>
#include <mp2p_icp/optimal_tf_gauss_newton.h>
#include <mp2p_icp/robust_kernels.h>
#include <mrpt/poses/Lie/SE.h>

#include <Eigen/Dense>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>

#include "tangent_jacobians.h"

#if defined(MP2P_HAS_TBB)
#include <tbb/blocked_range.h>
#include <tbb/parallel_reduce.h>
#endif

using namespace mp2p_icp;

namespace
{
using internal::J36;
using internal::jacobian_pl2pl;
using internal::jacobian_point;
using internal::jacobian_pt2ln;
using internal::jacobian_pt2pl;

#if defined(MP2P_HAS_TBB)
/** Chunk length of the parallel accumulation of H, g and the cost.
 *
 *  Floating-point addition is not associative, so the summation order decides
 *  the last bits of the normal equations, and a Gauss-Newton iteration then
 *  carries that difference forward. Plain tbb::parallel_reduce shapes its
 *  reduction tree from whichever workers happen to be free, which makes the
 *  solution depend on the thread count, and at a fixed thread count on the
 *  scheduling of the individual run. tbb::parallel_deterministic_reduce splits
 *  a given range the same way every time, but only if it is told where to stop
 *  splitting: hence this explicit grain size, which makes the partition a
 *  function of the number of pairings alone.
 *
 *  The value trades task overhead against how small a problem can still keep
 *  every core busy, and it is not a guess: it was measured against the plain
 *  parallel_reduce it replaces, sweeping the pairing count from 200 to 20000
 *  on 4 and on 12 workers, for all three blocks. A grain of 32 comes out a few
 *  percent FASTER up to a few thousand pairings, which is where LiDAR odometry
 *  runs, and 2-3% slower at 20000, where the extra tasks stop paying for
 *  themselves. Both directions were reproducible across interleaved runs.
 *  Coarser grains (128, 256) were far worse on small problems, up to 4x on 12
 *  workers, because a 500-pairing range then splits into too few chunks to
 *  fill the pool. Re-measure before changing it: this is a hot path.
 */
constexpr size_t DETERMINISTIC_GRAIN_SIZE = 32;

/** Sums `body` over the chunks of [0,n) in an order that depends only on `n`.
 *  `Result` must be default-constructible to the identity and define operator+.
 */
template <typename Result, typename Body>
Result deterministic_reduce(size_t n, const Body& body)
{
    return tbb::parallel_deterministic_reduce(
        tbb::blocked_range<size_t>{0, n, DETERMINISTIC_GRAIN_SIZE}, Result(), body,
        [](const Result& a, const Result& b) -> Result { return a + b; });
}
#endif

/** Optional diagnostic: append the eigenvalue spectrum of the normal-equations
 *  matrix H to a TSV file, one row per inner Gauss-Newton iteration.
 *
 *  Enabled only if the environment variable MP2P_ICP_H_SPECTRUM_FILE is set to
 *  a writable path, so it costs one cached lookup when unused. Meant for
 *  sensitivity studies: the increment is H^-1 g, so how far a perturbed
 *  residual can move the solution is bounded by the conditioning of H, and
 *  that is not observable from the trajectory alone.
 *
 *  Not thread-safe by design: it is for single-threaded diagnostic runs.
 */
std::atomic<uint64_t> hSpectrumCallCounter{0};

std::ostream* hSpectrumStream()
{
    static std::unique_ptr<std::ofstream> s_file = []() -> std::unique_ptr<std::ofstream>
    {
        const char* path = ::getenv("MP2P_ICP_H_SPECTRUM_FILE");
        if (!path || !path[0])
        {
            return {};
        }
        auto f = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::app);
        if (!f->is_open())
        {
            return {};
        }
        *f << "# call\titer\tnPairs\terrNorm\tev0\tev1\tev2\tev3\tev4\tev5\tcond"
              "\tmeas_ev0\tmeas_ev1\tmeas_ev2\tmeas_ev3\tmeas_ev4\tmeas_ev5"
              "\tmeas_cond\ttrace_meas_over_reg\tdeltaNorm\n";
        if (!f->good())
        {
            return {};
        }
        return f;
    }();
    // A write that failed silently would leave a truncated log looking like a
    // complete one, so stop handing out a stream that has already gone bad.
    if (s_file && !s_file->good())
    {
        s_file.reset();
    }
    return s_file ? s_file.get() : nullptr;
}

void dumpHSpectrum(
    std::ostream& o, uint64_t call, size_t iter, size_t nPairs, double errNorm,
    const Eigen::Matrix<double, 6, 6>& H, const Eigen::Matrix<double, 6, 6>& H_meas,
    double deltaNorm)
{
    // Eigenvalues come out sorted ascending, so the ratio of the extremes is the
    // 2-norm condition number of these symmetric positive-semidefinite matrices.
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(H, Eigen::EigenvaluesOnly);
    const auto                                                       ev = es.eigenvalues();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> esM(
        H_meas, Eigen::EigenvaluesOnly);
    const auto evM = esM.eigenvalues();

    const double cond  = ev[0] > 0 ? ev[5] / ev[0] : std::numeric_limits<double>::infinity();
    const double condM = evM[0] > 0 ? evM[5] / evM[0] : std::numeric_limits<double>::infinity();
    // How hard everything added AFTER the measurement block pulls back, in the
    // one unit that is comparable across frameworks: the share of the total
    // information it contributes. That is the pose prior plus the rank-2
    // gravity term, not the pose prior alone, hence the column name.
    const double traceReg = H.trace() - H_meas.trace();
    const double traceRatio =
        traceReg > 0 ? H_meas.trace() / traceReg : std::numeric_limits<double>::infinity();

    o << call << '\t' << iter << '\t' << nPairs << '\t' << errNorm;
    for (int i = 0; i < 6; i++)
    {
        o << '\t' << ev[i];
    }
    o << '\t' << cond;
    for (int i = 0; i < 6; i++)
    {
        o << '\t' << evM[i];
    }
    o << '\t' << condM << '\t' << traceRatio << '\t' << deltaNorm << '\n';
}

/** Optional diagnostic: append the Birge-ratio rescaling of the cov2cov data
 *  block to a TSV file, one row per inner Gauss-Newton iteration.
 *
 *  Enabled only if the environment variable MP2P_ICP_BIRGE_FILE is set to a
 *  writable path, so it costs one cached lookup when unused. The ratio divides
 *  the whole cov2cov block of H and g, so how much of the LiDAR information
 *  actually survives into the normal equations is not observable from the
 *  trajectory, nor from the H spectrum alone.
 *
 *  Not thread-safe by design: it is for single-threaded diagnostic runs.
 */
std::ostream* birgeStream()
{
    static std::unique_ptr<std::ofstream> s_file = []() -> std::unique_ptr<std::ofstream>
    {
        const char* path = ::getenv("MP2P_ICP_BIRGE_FILE");
        if (!path || !path[0])
        {
            return {};
        }
        auto f = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::app);
        if (!f->is_open())
        {
            return {};
        }
        *f << "# call\titer\tnCov2Cov\tchi2_cc\tdof\tkappa\tcc_scale\tactive\n";
        if (!f->good())
        {
            return {};
        }
        return f;
    }();
    // A write that failed silently would leave a truncated log looking like a
    // complete one, so stop handing out a stream that has already gone bad.
    if (s_file && !s_file->good())
    {
        s_file.reset();
    }
    return s_file ? s_file.get() : nullptr;
}

/** Per-thread storage of gauss_newton_diagnostics(). */
thread_local GaussNewtonDiagnostics tlsGaussNewtonDiagnostics;

/** Orthonormal basis (3x2) of the plane orthogonal to the unit vector u. */
Eigen::Matrix<double, 3, 2> orthonormalComplement(const Eigen::Vector3d& u)
{
    // Seed with the canonical axis least aligned with u, for conditioning:
    int seedAxis = 0;
    u.cwiseAbs().minCoeff(&seedAxis);
    Eigen::Vector3d seed = Eigen::Vector3d::Zero();
    seed[seedAxis]       = 1.0;

    Eigen::Vector3d b1 = u.cross(seed);
    b1.normalize();
    Eigen::Vector3d b2 = u.cross(b1);
    b2.normalize();

    Eigen::Matrix<double, 3, 2> B;
    B.col(0) = b1;
    B.col(1) = b2;
    return B;
}
}  // namespace

bool mp2p_icp::optimal_tf_gauss_newton(
    const Pairings& in, OptimalTF_Result& result, const OptimalTF_GN_Parameters& gnParams)
{
    using std::size_t;

    // Reset here, not only where it is written: `result` carries the running pose
    // between calls, so a reused instance would otherwise report the share of an
    // earlier solve that did have a gravity prior.
    result.gravity_information_share = -1.0;
    result.measurement_information.setZero();

    MRPT_START

    // Only read by the optional H-spectrum diagnostic, so that its rows can be
    // grouped per solver call (i.e. per ICP iteration).
    const uint64_t hSpectrumCall = hSpectrumCallCounter++;

    // Run Gauss-Newton steps, using SE(3) relinearization at the current solution:
    ASSERTMSG_(
        gnParams.linearizationPoint.has_value(), "This method requires a linearization point");

    result.optimalPose = gnParams.linearizationPoint.value();

    const robust_sqrt_weight_func_t robustSqrtWeightFunc =
        mp2p_icp::create_robust_kernel(gnParams.kernel, gnParams.kernelScale);

    // Approach B: prior-referenced robust kernel.
    // When enabled, the residual that feeds the robust kernel is blended between
    // the current linearization point and the residual predicted at the prior
    // mean pose, so factors that are inconsistent with the prior Gaussian get
    // down-weighted regardless of the (possibly already corrupted) current
    // iterate. Inert when no prior, no kernel, or blend==0.
    const bool usePriorKernelRef = static_cast<bool>(robustSqrtWeightFunc) &&
                                   gnParams.prior.has_value() && gnParams.kernelPriorRefBlend > 0;
    const double               priorRefBlend = std::clamp(gnParams.kernelPriorRefBlend, 0.0, 1.0);
    const mrpt::poses::CPose3D priorRefPose =
        usePriorKernelRef ? gnParams.prior->mean : mrpt::poses::CPose3D::Identity();

    // Returns the robust square-root weight multiplier for a factor, given its
    // residual squared-norm at the current iterate and at the prior mean pose.
    //
    // Both arguments must be WHITENED, i.e. already divided by the factor's
    // variance, so that `kernelScale` is compared against one common scale for
    // every residual type. Cov-to-cov pairings pass a Mahalanobis norm and are
    // whitened by construction; the geometric ones are metric, so they scale
    // their norm by their PairWeights entry, which is an inverse variance.
    // Without that, one kernel threshold would be read in sigmas for one block
    // and in metres for another, and the kernel would be inert on any block
    // whose residuals are small in absolute units.
    const auto robustWeight = [&](double curSqrNorm, double priorSqrNorm) -> double
    {
        if (!robustSqrtWeightFunc)
        {
            return 1.0;
        }
        const double arg = usePriorKernelRef
                               ? (1.0 - priorRefBlend) * curSqrNorm + priorRefBlend * priorSqrNorm
                               : curSqrNorm;
        return robustSqrtWeightFunc(arg);
    };

    // Gravity term: precompute the (rotation-independent) horizontal basis B
    // of the plane orthogonal to the map-frame gravity direction, plus the
    // normalized body-frame "up". Only the Jacobian below depends on the
    // current rotation, so this part is hoisted out of the iteration loop.
    std::optional<std::pair<Eigen::Matrix<double, 3, 2>, Eigen::Vector3d>> gravityBasis;
    if (gnParams.gravityPrior.has_value())
    {
        const auto& gp = *gnParams.gravityPrior;
        ASSERTMSG_(gp.sigma_rad > 0, "gravityPrior.sigma_rad must be >0");

        const Eigen::Vector3d u_b_raw(gp.up_body.x, gp.up_body.y, gp.up_body.z);
        const Eigen::Vector3d u_m_raw(gp.up_map.x, gp.up_map.y, gp.up_map.z);
        ASSERTMSG_(
            u_b_raw.norm() > 1e-6 && u_m_raw.norm() > 1e-6,
            "gravityPrior up_body/up_map must be non-null vectors");

        const Eigen::Vector3d u_m = u_m_raw.normalized();
        gravityBasis = std::make_pair(orthonormalComplement(u_m), u_b_raw.normalized());
    }

    tlsGaussNewtonDiagnostics.calls++;

    const auto nPt2Pt   = in.paired_pt2pt.size();
    const auto nCov2Cov = in.paired_cov2cov.size();
    const auto nPt2Ln   = in.paired_pt2ln.size();
    const auto nPt2Pl   = in.paired_pt2pl.size();
    const auto nPl2Pl   = in.paired_pl2pl.size();
    const auto nLn2Ln   = in.paired_ln2ln.size();

    auto w = gnParams.pairWeights;

    for (size_t iter = 0; iter < gnParams.maxInnerLoopIterations; iter++)
    {
        // Note: Using Matrix<N,1> instead of Vector<N> for compatibility
        //       with Eigen<=3.4 in ROS Noetic.
        Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();

        // Closed-form tangent Jacobians, see tangent_jacobians.h:
        const Eigen::Matrix3d R = result.optimalPose.getRotationMatrix().asEigen();

        double errNormSqr = 0;

        //
        // ============== point-to-point ===============
        //
#if defined(MP2P_HAS_TBB)
        // For the TBB lambdas:
        // TBB call structure based on the beautiful implementation in KISS-ICP.
        struct Result
        {
            Result()
            {
                H.setZero();
                g.setZero();
                errNormSqr = 0;
            }

            Result operator+(const Result& other) const
            {
                Result res = *this;
                res.H += other.H;
                res.g += other.g;
                res.errNormSqr += other.errNormSqr;
                return res;
            }

            Eigen::Matrix<double, 6, 6> H;
            Eigen::Matrix<double, 6, 1> g;
            double                      errNormSqr = 0;
        };

        const auto [H_tbb_pt2pt, g_tbb_pt2pt, errNormSqr_tbb_pt2pt] = deterministic_reduce<Result>(
            nPt2Pt,
            // Accumulate one chunk of pairings:
            [&](const tbb::blocked_range<size_t>& r, Result res) -> Result
            {
                auto& [H_local, g_local, errNormSqr_local] = res;
                for (size_t idx_pt = r.begin(); idx_pt < r.end(); idx_pt++)
                {
                    // Error:
                    const auto&                       p = in.paired_pt2pt[idx_pt];
                    mrpt::math::CVectorFixedDouble<3> ret =
                        mp2p_icp::error_point2point(p.local, p.global, result.optimalPose);

                    // Apply robust kernel? (optionally prior-referenced)
                    double weight = w.pt2pt, retSqrNorm = ret.asEigen().squaredNorm();
                    double priorSqrNorm = retSqrNorm;
                    if (usePriorKernelRef)
                    {
                        priorSqrNorm = mp2p_icp::error_point2point(p.local, p.global, priorRefPose)
                                           .asEigen()
                                           .squaredNorm();
                    }
                    weight *= robustWeight(weight * retSqrNorm, weight * priorSqrNorm);

                    // Error and Jacobian:
                    const Eigen::Vector3d err_i = ret.asEigen();
                    errNormSqr_local += weight * retSqrNorm;

                    const J36                         Ji  = jacobian_point(R, p.local);
                    const Eigen::Matrix<double, 6, 3> wJt = weight * Ji.transpose();
                    g_local.noalias() += wJt * err_i;
                    H_local.noalias() += wJt * Ji;
                }
                return res;
            });

        H          = std::move(H_tbb_pt2pt);
        g          = std::move(g_tbb_pt2pt);
        errNormSqr = errNormSqr_tbb_pt2pt;
#else
        // Point-to-point:
        for (size_t idx_pt = 0; idx_pt < nPt2Pt; idx_pt++)
        {
            // Error:
            const auto&                       p = in.paired_pt2pt[idx_pt];
            mrpt::math::CVectorFixedDouble<3> ret =
                mp2p_icp::error_point2point(p.local, p.global, result.optimalPose);

            // Apply robust kernel? (optionally prior-referenced)
            double weight = w.pt2pt, retSqrNorm = ret.asEigen().squaredNorm();
            double priorSqrNorm = retSqrNorm;
            if (usePriorKernelRef)
            {
                priorSqrNorm = mp2p_icp::error_point2point(p.local, p.global, priorRefPose)
                                   .asEigen()
                                   .squaredNorm();
            }
            weight *= robustWeight(weight * retSqrNorm, weight * priorSqrNorm);

            // Error and Jacobian:
            const Eigen::Vector3d err_i = ret.asEigen();
            errNormSqr += weight * retSqrNorm;

            const J36                         Ji  = jacobian_point(R, p.local);
            const Eigen::Matrix<double, 6, 3> wJt = weight * Ji.transpose();
            g.noalias() += wJt * err_i;
            H.noalias() += wJt * Ji;
        }
#endif

        //
        // ============== cov-to-cov ===============
        //
        // Accumulate the cov2cov block separately so we can apply a global
        // scale (generalized-Bayes α and/or Birge-ratio κ) before adding to H/g.
        Eigen::Matrix<double, 6, 6> H_cc    = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> g_cc    = Eigen::Matrix<double, 6, 1>::Zero();
        double                      chi2_cc = 0;  // sum of Mahalanobis squared norms
#if defined(MP2P_HAS_TBB)
        const auto [H_tbb_cov2cov, g_tbb_cov2cov, errNormSqr_tbb_cov2cov] =
            deterministic_reduce<Result>(
                nCov2Cov,
                // Accumulate one chunk of pairings:
                [&](const tbb::blocked_range<size_t>& r, Result res) -> Result
                {
                    auto& [H_local, g_local, errNormSqr_local] = res;
                    for (size_t idx_pairing = r.begin(); idx_pairing < r.end(); idx_pairing++)
                    {
                        // Error:
                        const auto& p = in.paired_cov2cov[idx_pairing];

                        mrpt::math::CVectorFixedDouble<3> ret =
                            mp2p_icp::error_point2point(p.local, p.global, result.optimalPose);

                        const Eigen::Matrix3d cov_inv = p.cov_inv.asEigen().cast<double>();

                        // Apply robust kernel? (optionally prior-referenced)
                        double weight     = 1.0;
                        double retSqrNorm = ret.transpose() * cov_inv * ret.asEigen();

                        double priorSqrNorm = retSqrNorm;
                        if (usePriorKernelRef)
                        {
                            const auto pr =
                                mp2p_icp::error_point2point(p.local, p.global, priorRefPose);
                            priorSqrNorm = pr.transpose() * cov_inv * pr.asEigen();
                        }
                        weight *= robustWeight(retSqrNorm, priorSqrNorm);

                        // Error and Jacobian:
                        const Eigen::Vector3d err_i = ret.asEigen();
                        errNormSqr_local += weight * retSqrNorm;

                        const J36 Ji = jacobian_point(R, p.local);

                        // Whitening: multiply times \Sigma^{-1/2}
                        const Eigen::Matrix<double, 6, 3> wJtW = weight * Ji.transpose() * cov_inv;
                        g_local.noalias() += wJtW * err_i;
                        H_local.noalias() += wJtW * Ji;
                    }
                    return res;
                });

        H_cc    = H_tbb_cov2cov;
        g_cc    = g_tbb_cov2cov;
        chi2_cc = errNormSqr_tbb_cov2cov;
#else
        // Cov-to-cov:
        for (size_t idx_pairing = 0; idx_pairing < nCov2Cov; idx_pairing++)
        {
            // Error:
            const auto& p = in.paired_cov2cov[idx_pairing];

            mrpt::math::CVectorFixedDouble<3> ret =
                mp2p_icp::error_point2point(p.local, p.global, result.optimalPose);

            const Eigen::Matrix3d cov_inv = p.cov_inv.asEigen().cast<double>();

            // Apply robust kernel? (optionally prior-referenced)
            double weight     = 1.0;
            double retSqrNorm = ret.transpose() * cov_inv * ret.asEigen();

            double priorSqrNorm = retSqrNorm;
            if (usePriorKernelRef)
            {
                const auto pr = mp2p_icp::error_point2point(p.local, p.global, priorRefPose);
                priorSqrNorm  = pr.transpose() * cov_inv * pr.asEigen();
            }
            weight *= robustWeight(retSqrNorm, priorSqrNorm);

            // Error and Jacobian:
            const Eigen::Vector3d err_i = ret.asEigen();
            chi2_cc += weight * retSqrNorm;

            const J36 Ji = jacobian_point(R, p.local);

            // Whitening: multiply by Σ^{-1/2}
            const Eigen::Matrix<double, 6, 3> wJtW = weight * Ji.transpose() * cov_inv;
            g_cc.noalias() += wJtW * err_i;
            H_cc.noalias() += wJtW * Ji;
        }
#endif
        // Generalized-Bayes / Birge-ratio scaling of the cov2cov data block,
        // to keep a meaningful balance against the prior when many cov2cov
        // pairings carry correlated information not captured by their per-pair
        // modeled covariances. See OptimalTF_GN_Parameters docs.
        {
            double       cc_scale    = gnParams.cov2cov_alpha;
            const double dof         = std::max(1.0, 3.0 * static_cast<double>(nCov2Cov) - 6.0);
            double       kappa       = 1.0;
            const bool   birgeActive = gnParams.cov2cov_auto_balance_with_prior &&
                                     gnParams.prior.has_value() && nCov2Cov >= 3;
            if (birgeActive)
            {
                kappa = std::max(1.0, chi2_cc / dof);
                cc_scale /= kappa;
            }
            H.noalias() += cc_scale * H_cc;
            g.noalias() += cc_scale * g_cc;
            errNormSqr += cc_scale * chi2_cc;

            auto& diag = tlsGaussNewtonDiagnostics;
            if (diag.inner_iterations == 0)
            {
                diag.first_kappa = kappa;
            }
            diag.inner_iterations++;
            if (birgeActive)
            {
                diag.birge_active_iterations++;
                if (kappa > 1.0)
                {
                    diag.birge_above_one_iterations++;
                }
            }
            diag.last_kappa        = kappa;
            diag.max_kappa         = std::max(diag.max_kappa, kappa);
            diag.last_chi2_cov2cov = chi2_cc;
            diag.last_dof_cov2cov  = dof;
            diag.last_n_cov2cov    = nCov2Cov;

            if (auto* bs = birgeStream(); bs)
            {
                *bs << hSpectrumCall << '\t' << iter << '\t' << nCov2Cov << '\t' << chi2_cc << '\t'
                    << dof << '\t' << kappa << '\t' << cc_scale << '\t' << (birgeActive ? 1 : 0)
                    << '\n';
            }
        }
        //
        // ============== Point-to-line ===============
        //
        for (size_t idx_pt = 0; idx_pt < nPt2Ln; idx_pt++)
        {
            // Error
            const auto&                       p = in.paired_pt2ln[idx_pt];
            mrpt::math::CVectorFixedDouble<3> ret =
                mp2p_icp::error_point2line(p, result.optimalPose);

            // Apply robust kernel? (optionally prior-referenced)
            double weight = w.pt2ln, retSqrNorm = ret.asEigen().squaredNorm();
            double priorSqrNorm = retSqrNorm;
            if (usePriorKernelRef)
            {
                priorSqrNorm = mp2p_icp::error_point2line(p, priorRefPose).asEigen().squaredNorm();
            }
            weight *= robustWeight(weight * retSqrNorm, weight * priorSqrNorm);

            // Error and Jacobian:
            const Eigen::Vector3d err_i = ret.asEigen();
            errNormSqr += weight * retSqrNorm;

            const J36                         Ji  = jacobian_pt2ln(R, p);
            const Eigen::Matrix<double, 6, 3> wJt = weight * Ji.transpose();
            g.noalias() += wJt * err_i;
            H.noalias() += wJt * Ji;
        }

        //
        // ============== Line-to-Line ===============
        //
        // Line-to-line keeps the generic 4x12 Jacobian times d(D exp(e))/de:
        const auto dDexpe_de = mrpt::poses::Lie::SE<3>::jacob_dDexpe_de(result.optimalPose);
        for (size_t idx_ln = 0; idx_ln < nLn2Ln; idx_ln++)
        {
            const auto&                             p = in.paired_ln2ln[idx_ln];
            mrpt::math::CMatrixFixed<double, 4, 12> J1;
            mrpt::math::CVectorFixedDouble<4>       ret =
                mp2p_icp::error_line2line(p, result.optimalPose, J1);

            // Apply robust kernel? (optionally prior-referenced)
            double weight = w.ln2ln, retSqrNorm = ret.asEigen().squaredNorm();
            double priorSqrNorm = retSqrNorm;
            if (usePriorKernelRef)
            {
                priorSqrNorm = mp2p_icp::error_line2line(p, priorRefPose).asEigen().squaredNorm();
            }
            weight *= robustWeight(weight * retSqrNorm, weight * priorSqrNorm);

            // Error and Jacobian:
            const Eigen::Vector4d err_i = ret.asEigen();
            errNormSqr += weight * retSqrNorm;

            const Eigen::Matrix<double, 4, 6> Ji = J1.asEigen() * dDexpe_de.asEigen();
            g.noalias() += weight * Ji.transpose() * err_i;
            H.noalias() += weight * Ji.transpose() * Ji;
        }

        //
        // ============== Point-to-plane ===============
        //
#if defined(MP2P_HAS_TBB)
        const auto [H_tbb_pt2pl, g_tbb_pt2pl, errNormSqr_tbb_pl2pl] = deterministic_reduce<Result>(
            nPt2Pl,
            // Accumulate one chunk of pairings:
            [&](const tbb::blocked_range<size_t>& r, Result res) -> Result
            {
                auto& [H_local, g_local, errNormSqr_local] = res;
                for (size_t idx_pl = r.begin(); idx_pl < r.end(); idx_pl++)
                {
                    // Error:
                    const auto&                       p = in.paired_pt2pl[idx_pl];
                    mrpt::math::CVectorFixedDouble<3> ret =
                        mp2p_icp::error_point2plane(p, result.optimalPose);

                    // Apply robust kernel? (optionally prior-referenced)
                    double weight = w.pt2pl, retSqrNorm = ret.asEigen().squaredNorm();
                    double priorSqrNorm = retSqrNorm;
                    if (usePriorKernelRef)
                    {
                        priorSqrNorm =
                            mp2p_icp::error_point2plane(p, priorRefPose).asEigen().squaredNorm();
                    }
                    weight *= robustWeight(weight * retSqrNorm, weight * priorSqrNorm);

                    // Error and Jacobian:
                    const Eigen::Vector3d err_i = ret.asEigen();
                    errNormSqr_local += weight * retSqrNorm;

                    const J36                         Ji  = jacobian_pt2pl(R, p);
                    const Eigen::Matrix<double, 6, 3> wJt = weight * Ji.transpose();
                    g_local.noalias() += wJt * err_i;
                    H_local.noalias() += wJt * Ji;
                }
                return res;
            });

        H += H_tbb_pt2pl;
        g += g_tbb_pt2pl;
        errNormSqr += errNormSqr_tbb_pl2pl;
#else
        // Point-to-plane:
        for (size_t idx_pl = 0; idx_pl < nPt2Pl; idx_pl++)
        {
            // Error:
            const auto&                       p = in.paired_pt2pl[idx_pl];
            mrpt::math::CVectorFixedDouble<3> ret =
                mp2p_icp::error_point2plane(p, result.optimalPose);

            // Apply robust kernel? (optionally prior-referenced)
            double weight = w.pt2pl, retSqrNorm = ret.asEigen().squaredNorm();
            double priorSqrNorm = retSqrNorm;
            if (usePriorKernelRef)
            {
                priorSqrNorm = mp2p_icp::error_point2plane(p, priorRefPose).asEigen().squaredNorm();
            }
            weight *= robustWeight(weight * retSqrNorm, weight * priorSqrNorm);

            // Error and Jacobian:
            const Eigen::Vector3d err_i = ret.asEigen();
            errNormSqr += weight * retSqrNorm;

            const J36                         Ji  = jacobian_pt2pl(R, p);
            const Eigen::Matrix<double, 6, 3> wJt = weight * Ji.transpose();
            g.noalias() += wJt * err_i;
            H.noalias() += wJt * Ji;
        }
#endif

        // ============= Plane-to-plane ====================
        // (only direction of normal vectors)
        for (size_t idx_pl = 0; idx_pl < nPl2Pl; idx_pl++)
        {
            // Error term:
            const auto&                       p = in.paired_pl2pl[idx_pl];
            mrpt::math::CVectorFixedDouble<3> ret =
                mp2p_icp::error_plane2plane(p, result.optimalPose);

            // Apply robust kernel? (optionally prior-referenced)
            double weight = w.pl2pl, retSqrNorm = ret.asEigen().squaredNorm();
            double priorSqrNorm = retSqrNorm;
            if (usePriorKernelRef)
            {
                priorSqrNorm = mp2p_icp::error_plane2plane(p, priorRefPose).asEigen().squaredNorm();
            }
            weight *= robustWeight(weight * retSqrNorm, weight * priorSqrNorm);

            const Eigen::Vector3d err_i = ret.asEigen();
            errNormSqr += weight * retSqrNorm;

            const J36                         Ji  = jacobian_pl2pl(R, p);
            const Eigen::Matrix<double, 6, 3> wJt = weight * Ji.transpose();
            g.noalias() += wJt * err_i;
            H.noalias() += wJt * Ji;
        }

        // How much of the information is in the measurements, before the
        // priors are added (reported in the result, and to the optional
        // H-spectrum diagnostic):
        const Eigen::Matrix<double, 6, 6> H_meas = H;
        result.measurement_information           = mrpt::math::CMatrixDouble66(H_meas);

        // Prior guess term:
        if (gnParams.prior.has_value())
        {
            const auto& priorMean = gnParams.prior->mean;
            const auto& priorInf  = gnParams.prior->cov_inv;

            // Compute the residual pose error of these pair of nodes + its constraint:
            // SE(3) error = inv(P_prior) * P_current
            //             = (P_current \ominus P_prior)

            const mrpt::poses::CPose3D P1invP2 = result.optimalPose - priorMean;
            auto                       err_i   = mrpt::poses::Lie::SE<3>::log(P1invP2);

            mrpt::math::CMatrixDouble66 df_de2;

            mrpt::poses::Lie::SE<3>::jacob_dDinvP1invP2_de1e2(
                // edge between the two poses:in this case, both should coincide
                mrpt::poses::CPose3D::Identity(),
                // P1:
                priorMean,
                // P2:
                result.optimalPose,
                // df_de1
                std::nullopt,
                // df_de2
                df_de2);

            g.noalias() += (df_de2.transpose() * priorInf.asEigen()) * err_i.asEigen();
            H.noalias() += (df_de2.transpose() * priorInf.asEigen()) * df_de2.asEigen();
        }

        // Gravity ("verticality") term: a rank-2, yaw-free tilt observation.
        //
        // Residual: the horizontal component of the predicted "up" vector,
        //   r(R) = B^T · (R · u_b)  in R^2,
        // with B (3x2) an orthonormal basis of the plane orthogonal to u_m.
        // r = 0 exactly when R·u_b is parallel to u_m, i.e. when the solution
        // is level; for small tilt ‖r‖ is the tilt angle [rad].
        //
        // The solver applies increments on the right, P <- P · Exp(eps), so
        //   d(B^T · R · Exp(w) · u_b)/dw |w=0 = -B^T · R · [u_b]_x
        // and translations do not enter the residual at all.
        //
        // Weighting is ISOTROPIC (1/sigma^2 · I_2): that is what makes the
        // cost invariant to rotation about gravity. The induced 6x6
        // information J^T·W·J then has rank 2, zero translation block, and
        // null space exactly span(u_b) = rotation about the gravity axis,
        // so yaw stays free at ANY attitude (not only near yaw=0).
        if (gravityBasis.has_value())
        {
            const auto& [B, u_b] = *gravityBasis;

            const Eigen::Vector2d r_g = B.transpose() * (R * u_b);

            // 2x6 Jacobian: [ 0 (translation) | -B^T·R·[u_b]_x (rotation) ]
            Eigen::Matrix<double, 2, 6> Jg = Eigen::Matrix<double, 2, 6>::Zero();
            Jg.block<2, 3>(0, 3).noalias() = -B.transpose() * R * internal::skew(u_b);

            const double w_g =
                1.0 / (gnParams.gravityPrior->sigma_rad * gnParams.gravityPrior->sigma_rad);

            const Eigen::Matrix<double, 6, 6> Hg = w_g * Jg.transpose() * Jg;

            // How much of the rotational information this term actually
            // supplies, against everything the pairs contribute to the same
            // block. Sigma alone does not say: the pairs' contribution scales
            // with their number and the square of their lever arms.
            const double trRotPairs          = H.block<3, 3>(3, 3).trace();
            const double trRotGrav           = Hg.block<3, 3>(3, 3).trace();
            result.gravity_information_share = trRotGrav / std::max(1e-30, trRotPairs + trRotGrav);

            g.noalias() += w_g * Jg.transpose() * r_g;
            H.noalias() += Hg;
        }

        // ============ Termination criterion =============
        // Target error?
        const double errNorm = std::sqrt(errNormSqr);
        if (errNorm <= gnParams.maxCost)
        {
            // Terminal row: this iteration assembled H but takes no step, so
            // the increment is reported as NaN rather than omitting the row.
            if (auto* hs = hSpectrumStream(); hs)
            {
                dumpHSpectrum(
                    *hs, hSpectrumCall, iter, nPt2Pt + nCov2Cov + nPt2Ln + nPt2Pl + nPl2Pl + nLn2Ln,
                    errNorm, H, H_meas, std::numeric_limits<double>::quiet_NaN());
            }
            break;
        }

        // 3) Solve Gauss-Newton:
        // g = J.transpose() * err;
        // H = J.transpose() * J;
        const auto                        ldlt  = H.ldlt();
        const Eigen::Matrix<double, 6, 1> delta = -ldlt.solve(g);

        // A non-finite pairing or a numerically broken system must not reach
        // the pose: keep the last valid estimate and report the failure.
        if (ldlt.info() != Eigen::Success || !delta.allFinite())
        {
            if (gnParams.verbose)
            {
                std::cout << "[P2P GN] iter:" << iter << " non-finite step, aborting.\n";
            }
            return false;
        }

        if (auto* hs = hSpectrumStream(); hs)
        {
            dumpHSpectrum(
                *hs, hSpectrumCall, iter, nPt2Pt + nCov2Cov + nPt2Ln + nPt2Pl + nPl2Pl + nLn2Ln,
                errNorm, H, H_meas, delta.norm());
        }

        // 4) add SE(3) increment:
        const auto dE = mrpt::poses::Lie::SE<3>::exp(mrpt::math::CVectorFixed<double, 6>(delta));

        result.optimalPose = result.optimalPose + dE;

        if (gnParams.verbose)
        {
            std::cout << "[P2P GN] iter:" << iter << " err:" << errNorm
                      << " delta:" << delta.transpose() << "\n";
        }

        // Termination criterion:
        if (delta.norm() < gnParams.minDelta)
        {
            break;
        }

    }  // for each iteration

    return true;

    MRPT_END
}

void mp2p_icp::gauss_newton_diagnostics_reset() { tlsGaussNewtonDiagnostics = {}; }

mp2p_icp::GaussNewtonDiagnostics mp2p_icp::gauss_newton_diagnostics()
{
    return tlsGaussNewtonDiagnostics;
}
