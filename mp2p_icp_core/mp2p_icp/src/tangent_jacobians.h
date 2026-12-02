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
 * @file   tangent_jacobians.h
 * @brief  Closed-form residual Jacobians in the SE(3) right tangent.
 */
#pragma once

#include <mp2p_icp/Pairings.h>
#include <mrpt/math/TPoint3D.h>

#include <Eigen/Dense>

namespace mp2p_icp::internal
{
using J36 = Eigen::Matrix<double, 3, 6>;

/** Skew-symmetric matrix [v]x, such that [v]x * w = v x w. */
inline Eigen::Matrix3d skew(const Eigen::Vector3d& v)
{
    Eigen::Matrix3d S;
    // clang-format off
    S <<     0, -v.z(),  v.y(),
         v.z(),      0, -v.x(),
        -v.y(),  v.x(),      0;
    // clang-format on
    return S;
}

/** Jacobian of `g = R l + t`, the point `l` transformed by the pose, with
 *  respect to the right perturbation `pose * exp(eps)` the GN solver
 *  linearizes in: `[R, -R [l]x]`.
 *
 *  The residual Jacobians below are the 3x12 ones of errorTerms.h times
 *  `SE<3>::jacob_dDexpe_de(pose)`, written in closed form, since that generic
 *  3x12 by 12x6 product costs more than all the rest of an accumulation.
 *  Every entry of jacobian_point() and jacobian_pl2pl() is a sum of at most
 *  two nonzero products, so, without fused multiply-adds, it rounds exactly
 *  as that product does: the same bits in any summation order. */
template <typename T>
J36 jacobian_point(const Eigen::Matrix3d& R, const mrpt::math::TPoint3D_<T>& l)
{
    J36 J;
    J.leftCols<3>()  = R;
    J.rightCols<3>() = -R * skew(Eigen::Vector3d(l.x, l.y, l.z));
    return J;
}

/** error_point2line(): the point's offset from the line, (I - u u^T) (g - p0). */
inline J36 jacobian_pt2ln(const Eigen::Matrix3d& R, const point_line_pair_t& p)
{
    const auto&           u = p.ln_global.director;
    const Eigen::Vector3d ue(u.x, u.y, u.z);
    const Eigen::Matrix3d A = Eigen::Matrix3d::Identity() - ue * ue.transpose();
    return A * jacobian_point(R, p.pt_local);
}

/** error_point2plane(): -n (n^T g + d) / |n|^2. */
inline J36 jacobian_pt2pl(const Eigen::Matrix3d& R, const point_plane_pair_t& p)
{
    const auto&           c = p.pl_global.plane.coefs;
    const Eigen::Vector3d n(c[0], c[1], c[2]);
    const Eigen::Matrix3d A = -(n * n.transpose()) / n.squaredNorm();
    return A * jacobian_point(R, p.pt_local);
}

/** error_plane2plane(): R n_local - n_global, insensitive to translation. */
inline J36 jacobian_pl2pl(const Eigen::Matrix3d& R, const matched_plane_t& p)
{
    const auto nl = p.p_local.plane.getNormalVector();
    J36        J;
    J.leftCols<3>().setZero();
    J.rightCols<3>() = -R * skew(Eigen::Vector3d(nl.x, nl.y, nl.z));
    return J;
}

}  // namespace mp2p_icp::internal
