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
#pragma once

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterBase.h>

namespace mp2p_icp_filters
{
/**
 * @brief Estimates the covariance of each point's neighborhood, in place, in
 * metric units.
 *
 * For each point, the k nearest neighbors in the same layer (including the
 * point itself) within `max_search_distance` give a sample covariance about
 * their centroid. Its eigenvalues are kept as found, but floored at
 * `eigenvalue_floor` [m^2], so a perfectly flat or collinear neighborhood
 * stays invertible. Points with fewer than `min_neighbors` neighbors get a
 * zero covariance.
 *
 * Adds the "cov_xx", "cov_xy", "cov_xz", "cov_yy", "cov_yz", "cov_zz" fields
 * [m^2] to the layer, which must support extra fields (e.g.
 * mrpt::maps::CGenericPointsMap). Read by mp2p_icp::Matcher_VoxelCell with
 * `scan_side: point_covs`.
 *
 * Unlike the shape-only covariances of the cov2cov point maps (unit variance
 * in the plane), these are the neighborhood's own spread, in m^2.
 *
 * \ingroup mp2p_icp_filters_grp
 */
class FilterPointCovariances : public mp2p_icp_filters::FilterBase
{
    DEFINE_MRPT_OBJECT(FilterPointCovariances, mp2p_icp_filters)

   public:
    FilterPointCovariances() = default;

    void filter(mp2p_icp::metric_map_t& inOut) const override;

    struct Parameters
    {
        void load_from_yaml(const mrpt::containers::yaml& c, FilterPointCovariances& parent);

        /** The layer to which the covariances are added. */
        std::string pointcloud_layer = mp2p_icp::metric_map_t::PT_LAYER_RAW;

        /** Number of neighbors (including the point itself). */
        uint32_t knn = 20;

        /** Neighbors farther than this [m] are ignored. */
        float max_search_distance = 2.0f;

        /** Fewer neighbors than this give a zero covariance. */
        uint32_t min_neighbors = 5;

        /** Lower bound of every eigenvalue [m^2]. */
        double eigenvalue_floor = 1e-4;

        /** When TBB is enabled, the grainsize for parallel processing. */
        size_t parallelization_grain_size = 256UL;
    };

    Parameters params;

   protected:
    void initialize_filter(const mrpt::containers::yaml& c) override;
};

}  // namespace mp2p_icp_filters
