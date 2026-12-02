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

#include <mp2p_icp_filters/FilterPointCovariances.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/maps/CPointsMap.h>

#include <Eigen/Eigenvalues>
#include <array>

#if defined(MP2P_HAS_TBB)
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

IMPLEMENTS_MRPT_OBJECT(FilterPointCovariances, mp2p_icp_filters::FilterBase, mp2p_icp_filters)

using namespace mp2p_icp_filters;

namespace
{
const std::array<const char*, 6> COV_FIELDS = {"cov_xx", "cov_xy", "cov_xz",
                                               "cov_yy", "cov_yz", "cov_zz"};
}

void FilterPointCovariances::Parameters::load_from_yaml(
    const mrpt::containers::yaml& c, [[maybe_unused]] FilterPointCovariances& parent)
{
    MCP_LOAD_REQ(c, pointcloud_layer);
    MCP_LOAD_OPT(c, knn);
    MCP_LOAD_OPT(c, max_search_distance);
    MCP_LOAD_OPT(c, min_neighbors);
    MCP_LOAD_OPT(c, eigenvalue_floor);
    MCP_LOAD_OPT(c, parallelization_grain_size);
}

void FilterPointCovariances::initialize_filter(const mrpt::containers::yaml& c)
{
    params.load_from_yaml(c, *this);
}

void FilterPointCovariances::filter(mp2p_icp::metric_map_t& inOut) const
{
    checkAllParametersAreRealized();
    ASSERT_GE_(params.knn, 3U);
    ASSERT_GE_(params.min_neighbors, 3U);
    ASSERT_GT_(params.max_search_distance, 0);
    ASSERT_GE_(params.eigenvalue_floor, 0);
    ASSERT_GT_(params.parallelization_grain_size, 0U);

    auto pcPtr = inOut.layer<mrpt::maps::CPointsMap>(params.pointcloud_layer);
    ASSERTMSG_(pcPtr, "FilterPointCovariances: input layer not found or not a point cloud");
    auto& pc = *pcPtr;

    // Register the output fields before building the KD-tree:
    for (const char* f : COV_FIELDS)
    {
        if (pc.getPointsBufferRef_float_field(f) != nullptr)
        {
            continue;
        }
        ASSERTMSG_(
            pc.registerField_float(f),
            "FilterPointCovariances: the input layer class does not support extra fields");
    }

    const size_t N = pc.size();
    if (N == 0)
    {
        return;
    }

    std::array<mrpt::aligned_std_vector<float>*, 6> out{};
    for (size_t k = 0; k < COV_FIELDS.size(); k++)
    {
        out[k] = pc.getPointsBufferRef_float_field(COV_FIELDS[k]);
        ASSERT_(out[k] && out[k]->size() == N);
    }

    const auto& xs = pc.getPointsBufferRef_x();
    const auto& ys = pc.getPointsBufferRef_y();
    const auto& zs = pc.getPointsBufferRef_z();

    pc.nn_prepare_for_3d_queries();

    const float maxDist2 = params.max_search_distance * params.max_search_distance;

    auto lambda_process = [&](size_t i)
    {
        thread_local std::vector<size_t> indices;
        thread_local std::vector<float>  dists_sq;

        for (auto* o : out)
        {
            (*o)[i] = 0;
        }

        pc.kdTreeNClosestPoint3DIdx(xs[i], ys[i], zs[i], params.knn, indices, dists_sq, maxDist2);
        if (indices.size() < params.min_neighbors)
        {
            return;
        }

        // Sample covariance about the centroid, relative to the query point
        // for numerical accuracy:
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        Eigen::Matrix3d S    = Eigen::Matrix3d::Zero();
        for (const auto idx : indices)
        {
            const Eigen::Vector3d d(xs[idx] - xs[i], ys[idx] - ys[i], zs[idx] - zs[i]);
            mean += d;
            S.noalias() += d * d.transpose();
        }
        const auto k = static_cast<double>(indices.size());
        mean /= k;
        S = S / k - mean * mean.transpose();

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
        es.computeDirect(S, Eigen::ComputeEigenvectors);
        const Eigen::Vector3d ev = es.eigenvalues().cwiseMax(params.eigenvalue_floor);
        const Eigen::Matrix3d C =
            es.eigenvectors() * ev.asDiagonal() * es.eigenvectors().transpose();

        (*out[0])[i] = static_cast<float>(C(0, 0));
        (*out[1])[i] = static_cast<float>(C(0, 1));
        (*out[2])[i] = static_cast<float>(C(0, 2));
        (*out[3])[i] = static_cast<float>(C(1, 1));
        (*out[4])[i] = static_cast<float>(C(1, 2));
        (*out[5])[i] = static_cast<float>(C(2, 2));
    };

#if defined(MP2P_HAS_TBB)
    tbb::parallel_for(
        tbb::blocked_range<size_t>(0, N, params.parallelization_grain_size),
        [&](const tbb::blocked_range<size_t>& r)
        {
            for (size_t i = r.begin(); i < r.end(); ++i)
            {
                lambda_process(i);
            }
        });
#else
    for (size_t i = 0; i < N; ++i)
    {
        lambda_process(i);
    }
#endif
}
