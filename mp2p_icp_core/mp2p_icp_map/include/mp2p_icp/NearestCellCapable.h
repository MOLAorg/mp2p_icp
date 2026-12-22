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
 * @file   NearestCellCapable.h
 * @brief  Virtual interface for maps of per-cell surface statistics
 * @author Jose Luis Blanco Claraco
 * @date   Dec 2, 2026
 */
#pragma once

#include <mrpt/math/TPoint3D.h>

#include <cstdint>

/** Feature-test macro: NearestCellCapable::CellRef has the field `rings`. */
#define MP2P_ICP_HAS_CELL_RINGS 1

namespace mp2p_icp
{
/** \addtogroup  mp2p_icp_map_grp
 * @{ */

/** The surface model a map cell offers to a matcher. */
enum class CellModel : uint8_t
{
    /** Not usable yet: too few points or scans, or a degenerate scatter. */
    Inactive = 0,
    /** A thin cell: only the distance along `normal` is constrained. */
    Plane = 1,
    /** A thick or poorly spread cell: the full covariance is used. */
    Gaussian = 2
};

/** Virtual interface for maps that hold the statistics of the surface inside
 * each cell of a lattice, rather than points (e.g. mola::VoxelStatsMap).
 *
 * A matcher (mp2p_icp::Matcher_VoxelCell) looks up the cell a query point
 * falls in and builds a cov2cov pairing from the cell's model. All quantities
 * are metric: covariances in m^2, so the information of a pairing is an
 * inverse variance.
 *
 * \sa Matcher_VoxelCell
 */
class NearestCellCapable
{
   public:
    NearestCellCapable() = default;
    virtual ~NearestCellCapable();

    NearestCellCapable(const NearestCellCapable&)            = default;
    NearestCellCapable& operator=(const NearestCellCapable&) = default;
    NearestCellCapable(NearestCellCapable&&)                 = default;
    NearestCellCapable& operator=(NearestCellCapable&&)      = default;

    /** What a map cell offers to a matcher, already in the map frame. */
    struct CellRef
    {
        /** Mean of the points in the cell [m]. */
        mrpt::math::TPoint3Df mean;

        /** Unbiased covariance of the points [m^2], symmetric, stored as its
         *  upper triangle: xx, xy, xz, yy, yz, zz. */
        float cov[6] = {0, 0, 0, 0, 0, 0};

        /** Unit normal: the direction of the smallest eigenvalue. Meaningful
         *  for planes only. */
        mrpt::math::TVector3Df normal{0, 0, 1};

        /** Smallest eigenvalue of `cov`, the squared plane thickness [m^2].
         *  Meaningful for planes only. */
        float thickness2 = 0;

        CellModel model = CellModel::Inactive;

        /** Number of distinct LiDAR scan lines that fed the cell, as told by
         *  the ring ids of its points; 0 if unknown. */
        uint8_t rings = 0;
    };

    /** Result of nn_search_cell(). */
    struct CellQuery
    {
        /** The active cell to pair with, or nullptr. */
        const CellRef* cell = nullptr;

        /** Whether the map holds statistics where it looked (the own cell or,
         *  with the fallback, any of the neighbors searched), active or not,
         *  and whether or not one was close enough to be returned. No cell but
         *  support means the query fell next to statistics it cannot be paired
         *  with yet (not mature, or no active one close enough), so a matcher
         *  can leave it out of its pairing ratio; no support means it fell
         *  outside the map. */
        bool supported = false;

        /** Whether `cell` is a neighbor of the query's own cell. */
        bool from_neighbor = false;
    };

    /** Looks up the active cell containing `p_global` (map frame).
     *
     * With `neighbor_fallback`, if that cell is not active, the closest
     * active cell among its 26 neighbors is returned instead, provided its
     * mean lies within one cell diagonal of the query.
     *
     * The returned pointer is valid until the map is next modified. Must be
     * a pure read, safe to call from several threads at once.
     */
    [[nodiscard]] virtual CellQuery nn_search_cell(
        const mrpt::math::TPoint3Df& p_global, bool neighbor_fallback) const = 0;
};

/** @} */

}  // namespace mp2p_icp
