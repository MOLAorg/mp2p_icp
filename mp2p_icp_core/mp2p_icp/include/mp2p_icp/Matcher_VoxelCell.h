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
 * @file   Matcher_VoxelCell.h
 * @brief  Pairs scan points or cells with the cells of a statistics map
 * @author Jose Luis Blanco Claraco
 * @date   Dec 2, 2026
 */
#pragma once

#include <mp2p_icp/Matcher.h>
#include <mp2p_icp/NearestCellCapable.h>
#include <mrpt/math/CMatrixFixed.h>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace mp2p_icp
{
/** Pairs the current scan with the cells of a map of surface statistics.
 *
 * The global layer must implement mp2p_icp::NearestCellCapable (e.g.
 * mola::VoxelStatsMap). Each scan entity x is looked up in the map; the cell it
 * falls in (or, optionally, the closest active neighbor) gives a cov2cov
 * pairing `{global: cell mean, local: x, cov_inv: weight * Omega}`, so the
 * Gauss-Newton solver and its robust kernel take it unchanged.
 *
 * What x is, and its own variance S (rotated to the map frame), is set by
 * `scan_side`:
 *
 * | scan_side    | x          | S                         |
 * |--------------|------------|---------------------------|
 * | `points`     | each point | 0                         |
 * | `point_covs` | each point | its `cov_*` point fields  |
 *
 * In `point_covs`, a point whose six fields are zero (FilterPointCovariances
 * writes that when it finds fewer than `min_neighbors` neighbors) has S = 0
 * and is paired exactly as in `points`.
 *
 * One formula serves both (see pair_information()):
 *  - plane cell:    Omega = n n^T / (lambda0 + sigma^2 + n^T S n) + delta I
 *  - Gaussian cell: Omega = (Sigma + sigma^2 I + S)^-1 + delta I
 *
 * with sigma = `residual_sigma` and delta = `information_floor`. Every term is
 * metric (m^2), so Omega is an inverse variance. S is only ever added to the
 * map cell's variance, never inverted alone, so a thin or degenerate scan
 * covariance is harmless. With S = 0 the residual is the point-to-distribution
 * one of CIO-LIO's covariance-informed cells.
 *
 * Thin cells: the points of one or two scan lines do not define a surface.
 * Their direction of least variance is set by the sensor noise, so such a cell
 * may pass for a plane with an arbitrary normal and constrain the elevation of
 * the scan with a false precision. With `thin_cell_rings` > 0, a cell fed by
 * fewer scan lines than that is paired as a Gaussian, whatever its model, with
 * an extra variance along the elevation direction of the scan point
 * (`thin_cell_elevation_sigma_deg`): it keeps what it knows about the range
 * and the azimuth. Cells with an unknown number of scan lines are not affected.
 * The elevation is measured from the origin and the vertical axis of the local
 * frame, so this assumes a LiDAR whose spinning axis is close to that axis.
 *
 * The mode is explicit, not deduced from the layer: a local layer that does
 * not match it is an error.
 *
 * Scan entities that fall on map cells that exist but are not active yet
 * (too few scans or points) are neither paired nor counted in
 * `potential_pairings`, so the paired ratio (QualityEvaluator_PairedRatio)
 * measures the part of the scan that can be judged: a young map is not taken
 * for a bad registration, while a scan landing outside the map still is.
 *
 * Diagnostics: if the environment variable `MP2P_ICP_VOXELCELL_FILE` names a
 * writable file, one line per call is appended with the pairing counts (own
 * cell, neighbor, immature, outside the map), the plane/Gaussian split, and
 * the information and Mahalanobis distances of the pairings. Off by default;
 * it does not change the pairings.
 *
 * \ingroup mp2p_icp_grp
 */
class Matcher_VoxelCell : public Matcher
{
    DEFINE_MRPT_OBJECT(Matcher_VoxelCell, mp2p_icp)

   public:
    Matcher_VoxelCell() = default;

    /** What is paired with each map cell. */
    enum class ScanSide : uint8_t
    {
        /** Plain points of the local layer: S = 0. */
        Points = 0,

        /** Points of the local layer with their own covariances, in the
         *  `cov_xx`...`cov_zz` fields (mp2p_icp_filters::FilterPointCovariances). */
        PointCovs = 1,
    };

    /** Pairs of {global, local} layers to match. */
    std::vector<std::pair<std::string, std::string>> layer_matches;

    ScanSide scan_side = ScanSide::Points;

    /** Scale of every pairing's information. */
    double weight = 1.0;

    /** Point noise sigma [m], added to the cell variance. */
    double residual_sigma = 0.01;

    /** Isotropic information [m^-2] added to every pairing. */
    double information_floor = 1e-3;

    /** If the own cell is not active, try its 26 neighbors. */
    bool neighbor_fallback = true;

    /** If >0, drop pairings whose Mahalanobis distance (before `weight`)
     *  exceeds this [sigmas]. */
    double max_mahalanobis = 0;

    /** If >0, and the median Mahalanobis distance of the pairings of a layer
     *  match (before `weight`) is larger, all of them are scaled by the fourth
     *  power of `max_median_mahalanobis / median`. If most cells do not fit,
     *  either the scan is still too far from its place to be paired with them
     *  or they do not describe what it sees: other matchers must decide. */
    double max_median_mahalanobis = 0;

    /** If >0, every pairing's information is further scaled by
     *  `pairs_reference_count / N`, N the number of pairings of each layer
     *  match, so the total information of the block does not depend on how
     *  many pairings the scan side produces. Note that the solver's robust
     *  kernel sees this scale too. */
    uint32_t pairs_reference_count = 0;

    /** If >0, cells fed by at least one and fewer than this many scan lines
     *  (NearestCellCapable::CellRef::rings) are thin cells: see the class
     *  description. They are scaled by `pairs_reference_count / N` as the
     *  rest, but not counted in N, which is never less than a quarter of all
     *  the pairings: with few other cells, the scale stays bounded. */
    uint32_t thin_cell_rings = 0;

    /** Angular sigma [deg] of a scan line of a thin cell along the elevation
     *  direction: `(d sigma)^2 / rings` is added to the variance there, with `d`
     *  the distance of the point to the origin of the local frame. */
    double thin_cell_elevation_sigma_deg = 10.0;

    /** If >0, angular error [deg] of the scan points, about the origin of the
     *  local frame: `(d sigma)^2` is added to the variance in the directions
     *  normal to the ray, with `d` the distance of the point. It stands for the
     *  errors of the orientation while the scan was taken: far from the sensor
     *  they are much larger than the thickness of the cells. */
    double angular_sigma_deg = 0;

    /** Extra scale of the pairings with Gaussian cells (thin cells included),
     *  relative to those with plane cells. */
    double gaussian_weight = 1.0;

    /** If false, neither the pairings nor the points without one enter the
     *  paired ratio, the usual measure of the overlap of a scan with the map.
     *  Points farther apart than the cells (e.g. the ground seen from high
     *  above) leave most cells empty, however good the overlap is. Only for
     *  its use next to another matcher, which then gives the ratio alone. */
    bool count_in_paired_ratio = true;

    /** When TBB is enabled, the grain size of the parallel loop. */
    uint32_t parallelization_grain_size = 512;

    /** Parameters (all optional, except `layerMatches`):
     *  - `layerMatches`: sequence of `{global: "name", local: "name"}`.
     *  - `scan_side`: `points` (default), `point_covs`.
     *  - `weight`, `residual_sigma`, `information_floor`,
     *    `neighbor_fallback`, `max_mahalanobis`, `max_median_mahalanobis`,
     *    `pairs_reference_count`, `thin_cell_rings`,
     *    `thin_cell_elevation_sigma_deg`, `angular_sigma_deg`, `gaussian_weight`,
     *    `count_in_paired_ratio`, `parallelization_grain_size`: see the
     *    fields above.
     */
    void initialize(const mrpt::containers::yaml& params) override;

    /** The information of a pairing with `cell`, given the scan-side
     *  covariance already rotated to the map frame (zero for none), before
     *  `weight` and `pairs_reference_count`. */
    [[nodiscard]] static mrpt::math::CMatrixDouble33 pair_information(
        const NearestCellCapable::CellRef& cell, const mrpt::math::CMatrixDouble33& scanCovInMap,
        double residualSigma, double informationFloor);

    /** A scan entity to pair: a point in the local frame, with
     *  its own covariance (upper triangle xx, xy, xz, yy, yz, zz), if any. */
    struct ScanEntity
    {
        mrpt::math::TPoint3Df local;
        float                 cov[6] = {0, 0, 0, 0, 0, 0};
        bool                  hasCov = false;
        uint32_t              idx    = 0;
    };

   protected:
    bool impl_match(
        const metric_map_t& pcGlobal, const metric_map_t& pcLocal,
        const mrpt::poses::CPose3D& localPose, const MatchContext& mc, MatchState& ms,
        Pairings& out) const override;

   private:
    /** Collects the scan entities of a local layer, according to `scan_side`. */
    void collect_scan_entities(
        const mrpt::maps::CMetricMap& localLayer, const std::string& localLayerName,
        std::vector<ScanEntity>& entities) const;

    /** Pairs each entity with the map and appends the pairings to `out`. */
    void pair_entities(
        const NearestCellCapable& map, const std::vector<ScanEntity>& entities,
        const mrpt::poses::CPose3D& localPose, uint32_t icpIteration, Pairings& out) const;
};

}  // namespace mp2p_icp
