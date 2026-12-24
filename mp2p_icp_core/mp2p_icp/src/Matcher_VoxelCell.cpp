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
 * @file   Matcher_VoxelCell.cpp
 * @brief  Pairs scan points or cells with the cells of a statistics map
 * @author Jose Luis Blanco Claraco
 * @date   Dec 2, 2026
 */

#include <mp2p_icp/Matcher_VoxelCell.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/maps/CPointsMap.h>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>

#if defined(MP2P_HAS_TBB)
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

IMPLEMENTS_MRPT_OBJECT(Matcher_VoxelCell, Matcher, mp2p_icp)

using namespace mp2p_icp;

namespace
{
Eigen::Matrix3d symFromUpper(const float* c)
{
    Eigen::Matrix3d m;
    m(0, 0) = c[0];
    m(0, 1) = c[1];
    m(0, 2) = c[2];
    m(1, 1) = c[3];
    m(1, 2) = c[4];
    m(2, 2) = c[5];
    m(1, 0) = m(0, 1);
    m(2, 0) = m(0, 2);
    m(2, 1) = m(1, 2);
    return m;
}

/** Optional per-call diagnostics, see the class docs. Not meant for parallel
 *  ICP runs in one process. */
std::ostream* voxelCellStream()
{
    static std::unique_ptr<std::ofstream> s_file = []() -> std::unique_ptr<std::ofstream>
    {
        const char* path = ::getenv("MP2P_ICP_VOXELCELL_FILE");
        if (!path || !path[0])
        {
            return {};
        }
        auto f = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::app);
        if (!f->is_open())
        {
            return {};
        }
        *f << "# call\ticp_iter\tentities\tpaired\town\tneighbor\timmature\toutside\tgated"
              "\tplane\tgauss\tmed_plane_sigma_mm\tmed_mahal\tin_2.449\tin_3\tgm_w_2.449"
              "\tgm_w_3\tscale\n";
        return f;
    }();
    return s_file ? s_file.get() : nullptr;
}

std::atomic<uint64_t> voxelCellCallCounter{0};

double median(std::vector<double>& v)
{
    if (v.empty())
    {
        return 0;
    }
    const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
    std::nth_element(v.begin(), mid, v.end());
    return *mid;
}

Matcher_VoxelCell::ScanSide parseScanSide(const std::string& s)
{
    if (s == "points")
    {
        return Matcher_VoxelCell::ScanSide::Points;
    }
    if (s == "point_covs")
    {
        return Matcher_VoxelCell::ScanSide::PointCovs;
    }
    THROW_EXCEPTION_FMT("Matcher_VoxelCell: unknown scan_side '%s'", s.c_str());
}

/** Pairings with thin cells are left out of the count that scales all the
 *  pairings, down to this fraction of them. */
constexpr double MIN_COUNTED_FRACTION = 0.25;

/** The covariance, in the map frame, of the mean of `rings` scan lines, each
 *  with an angular error `sigmaRad` along the elevation direction of the point
 *  `local`: normal to its ray, in the plane that holds the vertical axis of the
 *  local frame. Zero for (nearly) vertical rays, which have no elevation
 *  direction. */
Eigen::Matrix3d elevationCovariance(
    const mrpt::math::TPoint3Df& local, const Eigen::Matrix3d& R, double sigmaRad, uint8_t rings)
{
    const double d = local.norm();
    if (!(d > 0))
    {
        return Eigen::Matrix3d::Zero();
    }
    const Eigen::Vector3d ray(local.x / d, local.y / d, local.z / d);
    const Eigen::Vector3d elevation = Eigen::Vector3d::UnitZ() - ray.z() * ray;
    const double          norm      = elevation.norm();

    constexpr double MIN_NORM = 1e-3;
    if (norm < MIN_NORM)
    {
        return Eigen::Matrix3d::Zero();
    }
    const Eigen::Vector3d u   = R * (elevation / norm);
    const double          var = mrpt::square(d * sigmaRad) / static_cast<double>(rings);
    return var * u * u.transpose();
}
}  // namespace

mrpt::math::CMatrixDouble33 Matcher_VoxelCell::pair_information(
    const NearestCellCapable::CellRef& cell, const mrpt::math::CMatrixDouble33& scanCovInMap,
    double residualSigma, double informationFloor)
{
    const double          sigma2 = residualSigma * residualSigma;
    const Eigen::Matrix3d S      = scanCovInMap.asEigen();
    Eigen::Matrix3d       info;

    if (cell.model == CellModel::Plane)
    {
        const Eigen::Vector3d n(cell.normal.x, cell.normal.y, cell.normal.z);
        const double          var = static_cast<double>(cell.thickness2) + sigma2 + n.dot(S * n);
        info                      = n * n.transpose() / var;
    }
    else
    {
        const Eigen::Matrix3d C = symFromUpper(cell.cov) + sigma2 * Eigen::Matrix3d::Identity() + S;
        info                    = C.inverse();
    }
    info += informationFloor * Eigen::Matrix3d::Identity();

    return mrpt::math::CMatrixDouble33(info);
}

void Matcher_VoxelCell::initialize(const mrpt::containers::yaml& params)
{
    Matcher::initialize(params);

    if (params.has("scan_side"))
    {
        scan_side = parseScanSide(params["scan_side"].as<std::string>());
    }

    DECLARE_PARAMETER_OPT(params, weight);
    MCP_LOAD_OPT(params, residual_sigma);
    MCP_LOAD_OPT(params, information_floor);
    MCP_LOAD_OPT(params, neighbor_fallback);
    MCP_LOAD_OPT(params, max_mahalanobis);
    MCP_LOAD_OPT(params, max_median_mahalanobis);
    MCP_LOAD_OPT(params, pairs_reference_count);
    MCP_LOAD_OPT(params, thin_cell_rings);
    MCP_LOAD_OPT(params, thin_cell_elevation_sigma_deg);
    MCP_LOAD_OPT(params, angular_sigma_deg);
    MCP_LOAD_OPT(params, gaussian_weight);
    MCP_LOAD_OPT(params, count_in_paired_ratio);
    MCP_LOAD_OPT(params, parallelization_grain_size);

    ASSERT_GT_(residual_sigma, 0);
    ASSERT_GE_(information_floor, 0);
    ASSERT_GE_(thin_cell_elevation_sigma_deg, 0);
    ASSERT_GE_(angular_sigma_deg, 0);
    ASSERT_GE_(gaussian_weight, 0);
    ASSERT_GT_(parallelization_grain_size, 0U);

    ASSERTMSG_(params.has("layerMatches"), "Matcher_VoxelCell: 'layerMatches' is required");
    const auto& p = params["layerMatches"];
    ASSERT_(p.isSequence());

    layer_matches.clear();
    for (const auto& entry : p.asSequence())
    {
        ASSERT_(entry.isMap());
        const mrpt::containers::yaml em(entry);
        ASSERT_(em.has("global"));
        ASSERT_(em.has("local"));
        layer_matches.emplace_back(em["global"].as<std::string>(), em["local"].as<std::string>());
    }
}

void Matcher_VoxelCell::collect_scan_entities(
    const mrpt::maps::CMetricMap& localLayer, const std::string& localLayerName,
    std::vector<ScanEntity>& entities) const
{
    entities.clear();

    const auto* pc = mp2p_icp::MapToPointsMap(localLayer);
    ASSERTMSG_(
        pc, mrpt::format(
                "Matcher_VoxelCell: local layer '%s' (class '%s') must be a point cloud for this "
                "scan_side",
                localLayerName.c_str(), localLayer.GetRuntimeClass()->className));

    const auto& xs = pc->getPointsBufferRef_x();
    const auto& ys = pc->getPointsBufferRef_y();
    const auto& zs = pc->getPointsBufferRef_z();
    const auto  N  = xs.size();

    entities.resize(N);
    for (size_t i = 0; i < N; i++)
    {
        auto& e = entities[i];
        e.local = {xs[i], ys[i], zs[i]};
        e.idx   = static_cast<uint32_t>(i);
    }

    if (scan_side == ScanSide::PointCovs)
    {
        constexpr std::array<const char*, 6> fields = {"cov_xx", "cov_xy", "cov_xz",
                                                       "cov_yy", "cov_yz", "cov_zz"};
        for (size_t k = 0; k < fields.size(); k++)
        {
            const auto* f = pc->getPointsBufferRef_float_field(fields[k]);
            ASSERTMSG_(
                f && f->size() == N,
                mrpt::format(
                    "Matcher_VoxelCell: scan_side 'point_covs' needs the per-point field '%s' "
                    "in local layer '%s' (see FilterPointCovariances)",
                    fields[k], localLayerName.c_str()));
            for (size_t i = 0; i < N; i++)
            {
                entities[i].cov[k] = (*f)[i];
            }
        }
        for (auto& e : entities)
        {
            e.hasCov = true;
        }
    }
}

void Matcher_VoxelCell::pair_entities(
    const NearestCellCapable& map, const std::vector<ScanEntity>& entities,
    const mrpt::poses::CPose3D& localPose, uint32_t icpIteration, Pairings& out) const
{
    std::ostream* dbg = voxelCellStream();

    const size_t N = entities.size();

    const Eigen::Matrix3d R          = localPose.getRotationMatrix().asEigen();
    const double          maxMahal2  = max_mahalanobis * max_mahalanobis;
    const bool            checkMahal = max_mahalanobis > 0;
    const bool            needMahal  = checkMahal || max_median_mahalanobis > 0 || dbg;
    const double          elevSigma  = mrpt::DEG2RAD(thin_cell_elevation_sigma_deg);
    const double          angularVar = mrpt::square(mrpt::DEG2RAD(angular_sigma_deg));

    // One slot per entity, filled in parallel and compacted in order, so the
    // output does not depend on the number of threads:
    std::vector<point_with_cov_pair_t> slots(N);
    std::vector<uint8_t>               valid(N, 0);
    std::vector<uint8_t>               immature(N, 0);
    std::vector<uint8_t>               thin(N, 0);
    std::vector<float>                 mahal2(needMahal ? N : 0, 0);

    // Diagnostics only: 0 none, 1 own cell, 2 neighbor, 3 outside, 4 gated.
    std::vector<uint8_t> dbgKind(dbg ? N : 0, 0);
    std::vector<float>   dbgPlaneVar(dbg ? N : 0, -1);

    auto lambdaPair = [&](size_t i)
    {
        const ScanEntity&           e = entities[i];
        const mrpt::math::TPoint3Df g = localPose.composePoint(e.local);

        const auto                         q    = map.nn_search_cell(g, neighbor_fallback);
        const NearestCellCapable::CellRef* cell = q.cell;
        if (!cell)
        {
            immature[i] = q.supported ? 1 : 0;
            if (dbg && !q.supported)
            {
                dbgKind[i] = 3;
            }
            return;
        }

        mrpt::math::CMatrixDouble33 S;  // zero-initialized
        if (e.hasCov)
        {
            S = mrpt::math::CMatrixDouble33(R * symFromUpper(e.cov) * R.transpose());
        }
        if (angularVar > 0)
        {
            const Eigen::Vector3d v = R * Eigen::Vector3d(e.local.x, e.local.y, e.local.z);
            S.asEigen() +=
                angularVar * (v.squaredNorm() * Eigen::Matrix3d::Identity() - v * v.transpose());
        }

        NearestCellCapable::CellRef thinCell;
        if (cell->rings > 0 && cell->rings < thin_cell_rings)
        {
            thin[i]        = 1;
            thinCell       = *cell;
            thinCell.model = CellModel::Gaussian;
            cell           = &thinCell;
            S.asEigen() += elevationCovariance(e.local, R, elevSigma, thinCell.rings);
        }

        auto info = pair_information(*cell, S, residual_sigma, information_floor);

        if (needMahal)
        {
            const Eigen::Vector3d r(g.x - cell->mean.x, g.y - cell->mean.y, g.z - cell->mean.z);
            mahal2[i] = static_cast<float>(r.dot(info.asEigen() * r));
        }
        if (dbg)
        {
            dbgKind[i] = q.from_neighbor ? 2 : 1;
            if (cell->model == CellModel::Plane)
            {
                const Eigen::Vector3d n(cell->normal.x, cell->normal.y, cell->normal.z);
                dbgPlaneVar[i] = static_cast<float>(1.0 / n.dot(info.asEigen() * n));
            }
        }

        if (checkMahal && mahal2[i] > maxMahal2)
        {
            if (dbg)
            {
                dbgKind[i] = 4;
            }
            return;
        }

        if (cell->model != CellModel::Plane && gaussian_weight != 1.0)
        {
            info *= gaussian_weight;
        }

        auto& p     = slots[i];
        p.global    = cell->mean;
        p.local     = e.local;
        p.local_idx = e.idx;
        p.cov_inv   = mrpt::math::CMatrixFloat33(info.asEigen().cast<float>());
        valid[i]    = 1;
    };

#if defined(MP2P_HAS_TBB)
    tbb::parallel_for(
        tbb::blocked_range<size_t>(0, N, parallelization_grain_size),
        [&](const tbb::blocked_range<size_t>& r)
        {
            for (size_t i = r.begin(); i < r.end(); i++)
            {
                lambdaPair(i);
            }
        });
#else
    for (size_t i = 0; i < N; i++)
    {
        lambdaPair(i);
    }
#endif

    size_t nPaired   = 0;
    size_t nImmature = 0;
    size_t nThin     = 0;
    for (size_t i = 0; i < N; i++)
    {
        nPaired += valid[i];
        nImmature += immature[i];
        nThin += (valid[i] && thin[i]) ? 1 : 0;
    }

    double scale = weight;
    if (pairs_reference_count > 0 && nPaired > 0)
    {
        const double nCounted = std::max(
            static_cast<double>(nPaired - nThin),
            MIN_COUNTED_FRACTION * static_cast<double>(nPaired));
        scale *= static_cast<double>(pairs_reference_count) / nCounted;
    }
    if (max_median_mahalanobis > 0 && nPaired > 0)
    {
        std::vector<float> d2;
        d2.reserve(nPaired);
        for (size_t i = 0; i < N; i++)
        {
            if (valid[i])
            {
                d2.push_back(mahal2[i]);
            }
        }
        const auto mid = d2.begin() + static_cast<std::ptrdiff_t>(d2.size() / 2);
        std::nth_element(d2.begin(), mid, d2.end());

        const double excess2 = *mid / mrpt::square(max_median_mahalanobis);
        if (excess2 > 1)
        {
            scale /= mrpt::square(excess2);
        }
    }
    const auto scalef = static_cast<float>(scale);

    out.paired_cov2cov.reserve(out.paired_cov2cov.size() + nPaired);
    for (size_t i = 0; i < N; i++)
    {
        if (!valid[i])
        {
            continue;
        }
        auto& p = out.paired_cov2cov.emplace_back(slots[i]);
        p.cov_inv *= scalef;
    }
    // Entities on cells that are not mature yet can be neither paired nor
    // failed: they are left out of the paired ratio, so a young map is not
    // mistaken for a bad registration.
    if (count_in_paired_ratio)
    {
        out.potential_pairings += N - nImmature;
    }
    else
    {
        out.pairings_out_of_ratio += nPaired;
    }

    if (dbg)
    {
        std::array<size_t, 5> kinds{};
        size_t                nPlane = 0;
        std::vector<double>   planeSigma;
        std::vector<double>   mahal;
        double                in2 = 0;
        double                in3 = 0;
        double                w2  = 0;
        double                w3  = 0;
        const double          c2  = 2.449489742783178 * 2.449489742783178;
        const double          c3  = 9.0;
        for (size_t i = 0; i < N; i++)
        {
            kinds[dbgKind[i]]++;
            if (!valid[i])
            {
                continue;
            }
            const double m2 = mahal2[i];
            mahal.push_back(std::sqrt(m2));
            in2 += m2 <= c2 ? 1 : 0;
            in3 += m2 <= c3 ? 1 : 0;
            w2 += mrpt::square(c2 / (c2 + m2));
            w3 += mrpt::square(c3 / (c3 + m2));
            if (dbgPlaneVar[i] > 0)
            {
                nPlane++;
                planeSigma.push_back(1e3 * std::sqrt(dbgPlaneVar[i]));
            }
        }
        const double np = nPaired > 0 ? static_cast<double>(nPaired) : 1.0;
        *dbg << voxelCellCallCounter++ << '\t' << icpIteration << '\t' << N << '\t' << nPaired
             << '\t' << kinds[1] << '\t' << kinds[2] << '\t' << nImmature << '\t' << kinds[3]
             << '\t' << kinds[4] << '\t' << nPlane << '\t' << (nPaired - nPlane) << '\t'
             << median(planeSigma) << '\t' << median(mahal) << '\t' << in2 / np << '\t' << in3 / np
             << '\t' << w2 / np << '\t' << w3 / np << '\t' << scale << '\n';
    }
}

bool Matcher_VoxelCell::impl_match(
    const metric_map_t& pcGlobal, const metric_map_t& pcLocal,
    const mrpt::poses::CPose3D& localPose, const MatchContext& mc, [[maybe_unused]] MatchState& ms,
    Pairings& out) const
{
    MRPT_START

    out = Pairings();

    std::vector<ScanEntity> entities;

    for (const auto& [globalLayerName, localLayerName] : layer_matches)
    {
        const auto itGlobal = pcGlobal.layers.find(globalLayerName);
        if (itGlobal == pcGlobal.layers.end())
        {
            THROW_EXCEPTION_FMT(
                "Matcher_VoxelCell: global layer '%s' not found", globalLayerName.c_str());
        }
        const auto itLocal = pcLocal.layers.find(localLayerName);
        if (itLocal == pcLocal.layers.end())
        {
            THROW_EXCEPTION_FMT(
                "Matcher_VoxelCell: local layer '%s' not found", localLayerName.c_str());
        }
        ASSERT_(itGlobal->second);
        ASSERT_(itLocal->second);

        const auto* map = dynamic_cast<const NearestCellCapable*>(itGlobal->second.get());
        if (!map)
        {
            THROW_EXCEPTION_FMT(
                "Matcher_VoxelCell: global layer '%s' (class '%s') must implement "
                "mp2p_icp::NearestCellCapable",
                globalLayerName.c_str(), itGlobal->second->GetRuntimeClass()->className);
        }

        collect_scan_entities(*itLocal->second, localLayerName, entities);

        // Nothing to pair with yet. The scan points are not counted as potential
        // pairings either, so the rest of matchers set the paired ratio.
        if (itGlobal->second->isEmpty())
        {
            continue;
        }

        pair_entities(*map, entities, localPose, mc.icpIteration, out);
    }

    return true;
    MRPT_END
}
