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
 * @file   test-mp2p_graph_partition.cpp
 * @brief  Unit tests for the normalized-cut graph partition
 */

#include <mp2p_icp_filters/graph_partition.h>
#include <mp2p_icp_filters/keyframe_overlap.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimplePointsMap.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <set>

using namespace mp2p_icp_filters;

namespace
{
// Nodes [first, first+n) fully connected with weight w
void addClique(std::vector<WeightedEdge>& e, uint32_t first, uint32_t n, double w)
{
    for (uint32_t i = 0; i < n; i++)
    {
        for (uint32_t j = i + 1; j < n; j++)
        {
            e.push_back({first + i, first + j, w});
        }
    }
}

void test_two_clusters()
{
    std::vector<WeightedEdge> e;
    addClique(e, 0, 20, 1.0);
    addClique(e, 20, 25, 0.8);
    e.push_back({3, 30, 0.05});
    e.push_back({7, 41, 0.05});

    const auto labels = spectral_partition(45, e);
    for (uint32_t k = 0; k < 45; k++)
    {
        ASSERT_EQUAL_(labels[k], k < 20 ? 0U : 1U);
    }

    // A strict threshold keeps them together:
    GraphPartitionParams p;
    p.max_ncut        = 1e-4;
    const auto single = spectral_partition(45, e, p);
    ASSERT_EQUAL_(std::set<uint32_t>(single.begin(), single.end()).size(), 1UL);
}

void test_components()
{
    // Three components, one of them a lone node: always split
    std::vector<WeightedEdge> e;
    addClique(e, 0, 10, 1.0);
    addClique(e, 11, 3, 1.0);
    GraphPartitionParams p;
    p.min_part_size   = 5;
    const auto labels = spectral_partition(14, e, p);
    ASSERT_EQUAL_(labels[0], 0U);
    ASSERT_EQUAL_(labels[9], 0U);
    ASSERT_EQUAL_(labels[10], 1U);
    ASSERT_EQUAL_(labels[11], 2U);
    ASSERT_EQUAL_(labels[13], 2U);
}

// A path where each node overlaps the next `reach` nodes, fading
std::vector<WeightedEdge> chain(uint32_t n, uint32_t reach)
{
    std::vector<WeightedEdge> e;
    for (uint32_t i = 0; i < n; i++)
    {
        for (uint32_t d = 1; d <= reach && i + d < n; d++)
        {
            e.push_back({i, i + d, 1.0 - static_cast<double>(d) / (reach + 1)});
        }
    }
    return e;
}

void test_chain_segments()
{
    const uint32_t       n = 200;
    GraphPartitionParams p;
    p.max_ncut        = 0.2;
    p.min_part_size   = 5;
    const auto labels = spectral_partition(n, chain(n, 8), p);

    // Contiguous segments, none shorter than the minimum:
    std::vector<uint32_t> sizes;
    for (uint32_t k = 0; k < n; k++)
    {
        if (k == 0 || labels[k] != labels[k - 1])
        {
            sizes.push_back(0);
            // Parts are numbered by their first node: in order along a chain
            ASSERT_EQUAL_(labels[k], static_cast<uint32_t>(sizes.size() - 1));
        }
        sizes.back()++;
    }
    ASSERT_GT_(sizes.size(), 3UL);
    for (const auto s : sizes)
    {
        ASSERT_GE_(s, p.min_part_size);
    }

    // Deterministic:
    ASSERT_(labels == spectral_partition(n, chain(n, 8), p));
}

void test_fiedler_vs_dense()
{
    // A random sparse connected graph
    const uint32_t            n = 120;
    std::mt19937              rng(7);
    std::vector<WeightedEdge> e = chain(n, 2);
    for (int k = 0; k < 300; k++)
    {
        const auto i = static_cast<uint32_t>(rng() % n);
        const auto j = static_cast<uint32_t>(rng() % n);
        if (i != j)
        {
            e.push_back({i, j, 0.01 + static_cast<double>(rng() % 100) / 1000.0});
        }
    }
    double     lambda2 = 0;
    const auto f       = fiedler_vector(n, e, {}, &lambda2);

    // Dense reference: D^-1/2 (D - W) D^-1/2
    Eigen::MatrixXd W = Eigen::MatrixXd::Zero(n, n);
    for (const auto& x : e)
    {
        W(x.i, x.j) += x.w;
        W(x.j, x.i) += x.w;
    }
    const Eigen::VectorXd d   = W.rowwise().sum();
    const Eigen::VectorXd isd = d.cwiseSqrt().cwiseInverse();
    const Eigen::MatrixXd L =
        Eigen::MatrixXd::Identity(n, n) - isd.asDiagonal() * W * isd.asDiagonal();
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(L);
    const Eigen::VectorXd ref = isd.asDiagonal() * es.eigenvectors().col(1);

    ASSERT_NEAR_(lambda2, es.eigenvalues()[1], 1e-6);
    Eigen::VectorXd fe(n);
    for (uint32_t k = 0; k < n; k++)
    {
        fe[k] = f[k];
    }
    const double c = std::abs(fe.normalized().dot(ref.normalized()));
    ASSERT_GT_(c, 0.9999);
}

// A long chain converges slowly (clustered eigenvalues): it must still
// converge, and its Fiedler vector is monotonic along the chain
void test_long_chain()
{
    const uint32_t n       = 1500;
    double         lambda2 = 0;
    bool           conv    = false;
    const auto     f       = fiedler_vector(n, chain(n, 3), {}, &lambda2, &conv);
    ASSERT_(conv);
    ASSERT_GT_(lambda2, 0.0);
    const double sign = f.back() > f.front() ? 1.0 : -1.0;
    for (uint32_t k = 0; k + 1 < n; k++)
    {
        ASSERT_GE_(sign * (f[k + 1] - f[k]), -1e-9);
    }
    GraphPartitionStats stats;
    const auto          labels = spectral_partition(n, chain(n, 3), {}, &stats);
    ASSERT_GT_(stats.eigen_solves, 0UL);
    ASSERT_EQUAL_(stats.unconverged, 0UL);
    (void)labels;
}

void test_fiedler_disconnected()
{
    // An isolated node makes the graph disconnected: lambda2 is 0
    double     lambda2 = -1;
    const auto f       = fiedler_vector(3, {{0, 1, 1.0}}, {}, &lambda2);
    ASSERT_EQUAL_(f.size(), 3UL);
    ASSERT_NEAR_(lambda2, 0.0, 1e-12);
    ASSERT_NEAR_(f[2], 0.0, 1e-12);
}

void test_normalized_cut()
{
    std::vector<WeightedEdge> e = {{0, 1, 1.0}, {1, 2, 0.5}, {2, 3, 1.0}};
    // cut = 0.5, vol(A) = 1+1.5 = 2.5, vol(B) = 2.5
    const double v = normalized_cut(4, e, {true, true, false, false});
    ASSERT_NEAR_(v, 0.4, 1e-12);
    ASSERT_NEAR_(normalized_cut(4, e, {true, true, true, true}), 0.0, 1e-12);
}

// A path of evenly overlapping nodes has low normalized cuts but no clear one:
// with the contrast test it stays whole, flagged as unclear
void test_contrast_chain_unclear()
{
    const uint32_t       n = 200;
    GraphPartitionParams p;
    p.max_cut_contrast = 0.5;
    std::vector<GraphPartInfo> parts;
    const auto                 labels = spectral_partition(n, chain(n, 8), p, nullptr, &parts);
    ASSERT_EQUAL_(std::set<uint32_t>(labels.begin(), labels.end()).size(), 1UL);
    ASSERT_EQUAL_(parts.size(), 1UL);
    ASSERT_(parts[0].unclear);
    ASSERT_LT_(parts[0].best_ncut, p.max_ncut);

    // Without the test: segments, none of them flagged
    std::vector<GraphPartInfo> parts0;
    const auto                 labels0 = spectral_partition(n, chain(n, 8), {}, nullptr, &parts0);
    ASSERT_GT_(parts0.size(), 3UL);
    for (const auto& info : parts0)
    {
        ASSERT_(!info.unclear);
    }
    ASSERT_EQUAL_(std::set<uint32_t>(labels0.begin(), labels0.end()).size(), parts0.size());
}

// Two rooms joined by a weak link: a clear cut, split with or without the test
void test_contrast_rooms()
{
    std::vector<WeightedEdge> e;
    addClique(e, 0, 20, 1.0);
    addClique(e, 20, 25, 0.8);
    e.push_back({3, 30, 0.05});
    e.push_back({7, 41, 0.05});
    GraphPartitionParams p;
    p.max_cut_contrast = 0.5;
    std::vector<GraphPartInfo> parts;
    const auto                 labels = spectral_partition(45, e, p, nullptr, &parts);
    for (uint32_t k = 0; k < 45; k++)
    {
        ASSERT_EQUAL_(labels[k], k < 20 ? 0U : 1U);
    }
    ASSERT_EQUAL_(parts.size(), 2UL);
    ASSERT_(!parts[0].unclear && !parts[1].unclear);
}

// A path in the open that ends in a room: the room boundary is the only clear
// cut, so the path stays one part, flagged, and the room another
void test_contrast_path_and_room()
{
    const uint32_t            nPath = 120;
    std::vector<WeightedEdge> e     = chain(nPath, 4);
    addClique(e, nPath, 15, 0.6);
    e.push_back({nPath - 1, nPath, 0.03});
    e.push_back({nPath - 2, nPath + 1, 0.03});
    GraphPartitionParams p;
    p.max_cut_contrast = 0.5;
    std::vector<GraphPartInfo> parts;
    const auto                 labels = spectral_partition(nPath + 15, e, p, nullptr, &parts);
    ASSERT_EQUAL_(parts.size(), 2UL);
    for (uint32_t k = 0; k < nPath + 15; k++)
    {
        ASSERT_EQUAL_(labels[k], k < nPath ? 0U : 1U);
    }
    ASSERT_(parts[0].unclear);
    ASSERT_(!parts[1].unclear);
}

// Sweep positions with a side below min_part_size are never candidates of the
// contrast test, whatever max_ncut is
void test_contrast_respects_min_part_size()
{
    std::vector<WeightedEdge> e;
    addClique(e, 0, 10, 1.0);
    GraphPartitionParams p;
    p.max_ncut                        = std::numeric_limits<double>::infinity();
    p.max_cut_contrast                = 1.0;
    p.min_part_size                   = 5;
    const auto                 labels = spectral_partition(10, e, p);
    std::map<uint32_t, size_t> sizes;
    for (const auto l : labels)
    {
        sizes[l]++;
    }
    for (const auto& [l, n] : sizes)
    {
        ASSERT_GE_(n, p.min_part_size);
    }
}

// Parallel edges add up in the contrast test, as everywhere else: two edges of
// 0.4 are one of 0.8
void test_contrast_parallel_edges()
{
    GraphPartitionParams p;
    p.max_cut_contrast = 0.5;
    p.min_part_size    = 3;
    std::vector<WeightedEdge> twoEdges;
    addClique(twoEdges, 0, 5, 1.0);
    addClique(twoEdges, 5, 5, 1.0);
    std::vector<WeightedEdge> oneEdge = twoEdges;
    twoEdges.push_back({4, 5, 0.4});
    twoEdges.push_back({4, 5, 0.4});
    oneEdge.push_back({4, 5, 0.8});
    const auto a = spectral_partition(10, twoEdges, p);
    const auto b = spectral_partition(10, oneEdge, p);
    ASSERT_(a == b);
    // 0.8 > 0.5 times 1: not a clear cut
    ASSERT_EQUAL_(std::set<uint32_t>(a.begin(), a.end()).size(), 1UL);
}

// Random sorted, unique signatures over a small key space, so they overlap
KeyframeSignature randomSignature(std::mt19937& rng, size_t size, uint64_t space)
{
    std::set<uint64_t> keys;
    while (keys.size() < size)
    {
        keys.insert(rng() % space);
    }
    return {keys.begin(), keys.end()};
}

// Replacing signatures gives the same graph as building it from scratch
void test_overlap_graph_update()
{
    std::mt19937                   rng(3);
    const size_t                   n = 40;
    std::vector<KeyframeSignature> sigs;
    for (size_t k = 0; k < n; k++)
    {
        sigs.push_back(randomSignature(rng, 50 + rng() % 50, 400));
    }
    KeyframeOverlapGraph::Parameters gp;
    gp.keep_signatures = true;
    KeyframeOverlapGraph g(gp);
    for (const auto& s : sigs)
    {
        g.add_node(s);
    }

    // Change a third of them, twice (the second time, some again):
    for (int round = 0; round < 2; round++)
    {
        std::vector<std::pair<uint32_t, KeyframeSignature>> updates;
        for (uint32_t k = round; k < n; k += 3)
        {
            sigs[k] = randomSignature(rng, 30 + rng() % 80, 400);
            updates.emplace_back(k, sigs[k]);
        }
        // Not in node order, on purpose:
        std::reverse(updates.begin(), updates.end());
        g.update_nodes(updates);
    }

    KeyframeOverlapGraph ref(gp);
    for (const auto& s : sigs)
    {
        ref.add_node(s);
    }
    ASSERT_EQUAL_(g.edges().size(), ref.edges().size());
    for (size_t i = 0; i < ref.edges().size(); i++)
    {
        const auto& a = g.edges()[i];
        const auto& b = ref.edges()[i];
        ASSERT_(a.i == b.i && a.j == b.j && a.w == b.w);
    }
    for (uint32_t k = 0; k < n; k++)
    {
        ASSERT_(g.node_signature(k) == sigs[k]);
        ASSERT_EQUAL_(g.signature_sizes()[k], sigs[k].size());
        // The queries agree too:
        ASSERT_(g.query(sigs[k]) == ref.query(sigs[k]));
    }

    // Without kept signatures, updates are refused:
    KeyframeOverlapGraph plain;
    plain.add_node(sigs[0]);
    bool thrown = false;
    try
    {
        plain.update_nodes({{0, sigs[1]}});
    }
    catch (const std::exception&)
    {
        thrown = true;
    }
    ASSERT_(thrown);
}

// Voxel centers decode the keys of a signature
void test_signature_voxel_center()
{
    mrpt::maps::CSimplePointsMap pts;
    pts.insertPoint(1.2f, -3.7f, 0.1f);
    pts.insertPoint(-20.3f, 7.9f, -2.2f);
    KeyframeSignatureParams p;
    p.oriented                            = true;
    const auto                        sig = keyframe_signature(pts, {0, 0, 0}, p);
    std::vector<mrpt::math::TPoint3D> centers;
    for (const auto key : sig)
    {
        centers.push_back(signature_voxel_center(key, p.voxel_size));
    }
    ASSERT_EQUAL_(centers.size(), 2UL);
    const auto near = [&](const mrpt::math::TPoint3D& q)
    {
        return std::any_of(
            centers.begin(), centers.end(),
            [&](const auto& c)
            {
                return std::abs(c.x - q.x) <= 0.25 + 1e-9 && std::abs(c.y - q.y) <= 0.25 + 1e-9 &&
                       std::abs(c.z - q.z) <= 0.25 + 1e-9;
            });
    };
    ASSERT_(near({1.2, -3.7, 0.1}));
    ASSERT_(near({-20.3, 7.9, -2.2}));
}

// Rooms of different sizes in a row, each joined to the next by a weak link,
// with the last one cut short at `n` nodes
std::vector<WeightedEdge> rooms(uint32_t n)
{
    std::vector<WeightedEdge> e;
    uint32_t                  first = 0;
    for (uint32_t r = 0; first < n; r++)
    {
        const uint32_t size = std::min<uint32_t>(10 + (r * 7) % 9, n - first);
        addClique(e, first, size, 0.5 + 0.05 * (r % 5));
        if (first > 0)
        {
            e.push_back({first - 1, first, 0.02});
        }
        first += size;
    }
    return e;
}

// A growing graph re-cut with a warm start: same parts as a cold start, and a
// long chain needs far fewer Lanczos runs once warm
void test_warm_start()
{
    GraphPartitionWarmStart warm;
    GraphPartitionParams    p;
    size_t                  coldRuns = 0;
    size_t                  warmRuns = 0;
    for (uint32_t n = 100; n <= 160; n += 3)
    {
        const auto          e = rooms(n);
        GraphPartitionStats cold;
        GraphPartitionStats hot;
        const auto          a = spectral_partition(n, e, p, &cold);
        const auto          b = spectral_partition(n, e, p, &hot, nullptr, &warm);
        ASSERT_(a == b);
        // One sorted vector per part solved (a part and its child that keeps
        // its lowest node are different entries):
        for (const auto& [key, vec] : warm.vectors)
        {
            ASSERT_EQUAL_(vec.front().first, key.first);
            for (size_t i = 1; i < vec.size(); i++)
            {
                ASSERT_LT_(vec[i - 1].first, vec[i].first);
            }
        }
        if (n > 100)
        {
            coldRuns += cold.lanczos_runs;
            warmRuns += hot.lanczos_runs;
            ASSERT_GT_(hot.warm_starts, 0UL);
        }
    }
    std::cout << "warm start, growing rooms: " << warmRuns << " Lanczos runs vs " << coldRuns
              << " cold\n";
    ASSERT_LE_(warmRuns, coldRuns);

    // Long chain, one part (contrast test on): a few runs once warm
    GraphPartitionWarmStart warm2;
    p.max_cut_contrast = 0.5;
    size_t lastCold    = 0;
    size_t lastWarm    = 0;
    for (uint32_t n = 1500; n <= 1510; n += 2)
    {
        GraphPartitionStats cold;
        GraphPartitionStats hot;
        const auto          a = spectral_partition(n, chain(n, 3), p, &cold);
        const auto          b = spectral_partition(n, chain(n, 3), p, &hot, nullptr, &warm2);
        ASSERT_(a == b);
        lastCold = cold.lanczos_runs;
        lastWarm = hot.lanczos_runs;
    }
    std::cout << "warm start, long chain: " << lastWarm << " Lanczos runs vs " << lastCold
              << " cold\n";
    ASSERT_LT_(4 * lastWarm, lastCold);

    // Without the clear-cut test, a uniform path has no clear cut: warm and
    // cold partitions may differ (the result depends on the history of
    // calls), but both are valid, contiguous segments of min_part_size nodes
    GraphPartitionWarmStart    warm3;
    const GraphPartitionParams q;
    size_t                     differ = 0;
    size_t                     tried  = 0;
    for (uint32_t n = 300; n <= 330; n += 3, tried++)
    {
        const auto e = chain(n, 3);
        const auto a = spectral_partition(n, e, q);
        const auto b = spectral_partition(n, e, q, nullptr, nullptr, &warm3);
        differ += a == b ? 0 : 1;
        for (const auto* labels : {&a, &b})
        {
            std::set<uint32_t> seen;
            size_t             run = 1;
            for (size_t k = 1; k <= n; k++)
            {
                if (k < n && (*labels)[k] == (*labels)[k - 1])
                {
                    run++;
                    continue;
                }
                ASSERT_GE_(run, q.min_part_size);
                ASSERT_(seen.insert((*labels)[k - 1]).second);  // one run per part
                run = 1;
            }
        }
    }
    std::cout << "warm start, chain without the clear-cut test: " << differ << " of " << tried
              << " partitions differ from a cold start\n";
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_two_clusters();
        test_components();
        test_chain_segments();
        test_fiedler_vs_dense();
        test_fiedler_disconnected();
        test_long_chain();
        test_normalized_cut();
        test_contrast_chain_unclear();
        test_contrast_rooms();
        test_contrast_path_and_room();
        test_contrast_respects_min_part_size();
        test_contrast_parallel_edges();
        test_overlap_graph_update();
        test_signature_voxel_center();
        test_warm_start();
        std::cout << "All tests passed.\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
