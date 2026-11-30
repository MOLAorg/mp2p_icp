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
 * @file   graph_partition.cpp
 * @brief  Normalized-cut partition of sparse weighted graphs.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 27, 2026
 */

#include <mp2p_icp_filters/graph_partition.h>
#include <mrpt/core/exceptions.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <random>

namespace mp2p_icp_filters
{
namespace
{
// Symmetric adjacency in compressed rows
struct Csr
{
    std::vector<size_t>   start;  // n+1
    std::vector<uint32_t> nbr;
    std::vector<double>   w;

    [[nodiscard]] size_t size() const { return start.empty() ? 0 : start.size() - 1; }
};

// Adjacency of the nodes in `nodes` (global ids), renumbered 0..n-1 in that
// order. `local` is a global-sized scratch lookup, all -1 on entry and exit.
Csr subgraph(const Csr& g, const std::vector<uint32_t>& nodes, std::vector<int64_t>& local)
{
    for (size_t k = 0; k < nodes.size(); k++)
    {
        local[nodes[k]] = static_cast<int64_t>(k);
    }
    Csr s;
    s.start.reserve(nodes.size() + 1);
    s.start.push_back(0);
    for (const uint32_t u : nodes)
    {
        for (size_t e = g.start[u]; e < g.start[u + 1]; e++)
        {
            if (const int64_t v = local[g.nbr[e]]; v >= 0)
            {
                s.nbr.push_back(static_cast<uint32_t>(v));
                s.w.push_back(g.w[e]);
            }
        }
        s.start.push_back(s.nbr.size());
    }
    for (const uint32_t u : nodes)
    {
        local[u] = -1;
    }
    return s;
}

Csr buildCsr(size_t n, const std::vector<WeightedEdge>& edges)
{
    std::vector<size_t> count(n, 0);
    for (const auto& e : edges)
    {
        ASSERTMSG_(e.i < n && e.j < n, "spectral_partition(): edge node index out of range");
        ASSERTMSG_(e.w >= 0 && std::isfinite(e.w), "spectral_partition(): invalid edge weight");
        if (e.i != e.j && e.w > 0)
        {
            count[e.i]++;
            count[e.j]++;
        }
    }
    Csr g;
    g.start.assign(n + 1, 0);
    for (size_t k = 0; k < n; k++)
    {
        g.start[k + 1] = g.start[k] + count[k];
    }
    g.nbr.resize(g.start[n]);
    g.w.resize(g.start[n]);
    std::vector<size_t> pos(g.start.begin(), g.start.end() - 1);
    for (const auto& e : edges)
    {
        if (e.i != e.j && e.w > 0)
        {
            g.nbr[pos[e.i]] = e.j;
            g.w[pos[e.i]++] = e.w;
            g.nbr[pos[e.j]] = e.i;
            g.w[pos[e.j]++] = e.w;
        }
    }
    return g;
}

std::vector<double> degrees(const Csr& g)
{
    std::vector<double> d(g.size(), 0.0);
    for (size_t u = 0; u < g.size(); u++)
    {
        for (size_t e = g.start[u]; e < g.start[u + 1]; e++)
        {
            d[u] += g.w[e];
        }
    }
    return d;
}

// Connected components, as lists of local node indices in increasing order
std::vector<std::vector<uint32_t>> components(const Csr& g)
{
    const size_t                       n = g.size();
    std::vector<int64_t>               comp(n, -1);
    std::vector<std::vector<uint32_t>> out;
    std::vector<uint32_t>              queue;
    for (size_t s = 0; s < n; s++)
    {
        if (comp[s] >= 0)
        {
            continue;
        }
        const auto id = static_cast<int64_t>(out.size());
        out.emplace_back();
        queue.assign(1, static_cast<uint32_t>(s));
        comp[s] = id;
        for (size_t q = 0; q < queue.size(); q++)
        {
            const uint32_t u = queue[q];
            for (size_t e = g.start[u]; e < g.start[u + 1]; e++)
            {
                if (comp[g.nbr[e]] < 0)
                {
                    comp[g.nbr[e]] = id;
                    queue.push_back(g.nbr[e]);
                }
            }
        }
        std::sort(queue.begin(), queue.end());
        out.back() = queue;
    }
    return out;
}

// Fiedler vector of a connected graph with n >= 2 nodes (all degrees > 0):
// Lanczos with full reorthogonalization on A = D^-1/2 W D^-1/2, restricted to
// the complement of its top eigenvector D^1/2 1, restarted from the Ritz vector.
// `start`, if given, is an approximate Fiedler vector to start from (NaN where
// unknown); `restarts`, if given, is incremented by the Lanczos runs done.
std::vector<double> fiedlerConnected(
    const Csr& g, const std::vector<double>& d, const GraphPartitionParams& p, double* lambda2,
    bool* converged, const std::vector<double>* start = nullptr, size_t* restarts = nullptr,
    bool* usedStart = nullptr)
{
    if (usedStart)
    {
        *usedStart = false;
    }
    const size_t n = g.size();
    ASSERT_GE_(n, 2UL);

    Eigen::VectorXd sd(n);
    for (size_t k = 0; k < n; k++)
    {
        ASSERT_GT_(d[k], 0.0);
        sd[k] = std::sqrt(d[k]);
    }
    const Eigen::VectorXd v1 = sd.normalized();

    const auto matvec = [&](const Eigen::VectorXd& x, Eigen::VectorXd& y)
    {
        for (size_t u = 0; u < n; u++)
        {
            double acc = 0;
            for (size_t e = g.start[u]; e < g.start[u + 1]; e++)
            {
                acc += g.w[e] * x[g.nbr[e]] / sd[g.nbr[e]];
            }
            y[u] = acc / sd[u];
        }
    };

    // Deterministic start vector:
    Eigen::VectorXd q(n);
    {
        std::mt19937 rng(12345);
        for (size_t k = 0; k < n; k++)
        {
            q[k] = static_cast<double>(rng()) / 4294967296.0 - 0.5;
        }
    }
    // Or near the one given (unknown entries: the mean of their known
    // neighbors, else 0), plus a little of the random one: a start that is
    // close to some other eigenvector (an invariant subspace) would otherwise
    // stop Lanczos there, at the wrong eigenvalue.
    if (start)
    {
        ASSERT_EQUAL_(start->size(), n);
        Eigen::VectorXd w(n);
        for (size_t k = 0; k < n; k++)
        {
            double f = (*start)[k];
            if (std::isnan(f))
            {
                double acc  = 0;
                double wsum = 0;
                for (size_t e = g.start[k]; e < g.start[k + 1]; e++)
                {
                    if (const double fn = (*start)[g.nbr[e]]; !std::isnan(fn))
                    {
                        acc += g.w[e] * fn;
                        wsum += g.w[e];
                    }
                }
                f = wsum > 0 ? acc / wsum : 0.0;
            }
            w[k] = sd[k] * f;
        }
        w -= v1 * v1.dot(w);
        if (const double wn = w.norm(); w.allFinite() && wn > 1e-12)
        {
            constexpr double RANDOM_SHARE = 1e-3;
            q                             = w / wn + RANDOM_SHARE * q / q.norm();
            if (usedStart)
            {
                *usedStart = true;
            }
        }
    }

    const size_t    m = std::max<size_t>(1, std::min(p.lanczos_size, n - 1));
    Eigen::MatrixXd Q(n, m);
    Eigen::VectorXd r(n);
    Eigen::VectorXd ritz  = q;
    double          theta = 0;
    bool            done  = false;

    for (size_t restart = 0; restart <= p.lanczos_max_restarts; restart++)
    {
        if (restarts)
        {
            (*restarts)++;
        }
        q = ritz;
        q -= v1 * v1.dot(q);
        q -= v1 * v1.dot(q);
        const double qn = q.norm();
        ASSERT_(qn > 0);
        q /= qn;

        std::vector<double> alpha;
        std::vector<double> beta;
        size_t              k = 0;
        for (; k < m; k++)
        {
            Q.col(static_cast<Eigen::Index>(k)) = q;
            matvec(q, r);
            const double a = q.dot(r);
            alpha.push_back(a);
            // Full reorthogonalization, twice, also against v1:
            for (int pass = 0; pass < 2; pass++)
            {
                const auto Qk = Q.leftCols(static_cast<Eigen::Index>(k + 1));
                r -= Qk * (Qk.transpose() * r);
                r -= v1 * v1.dot(r);
            }
            const double b = r.norm();
            if (k + 1 == m || b < 1e-12)
            {
                beta.push_back(b);
                k++;
                break;
            }
            beta.push_back(b);
            q = r / b;
        }

        // Largest Ritz pair of the tridiagonal matrix:
        Eigen::VectorXd diag(static_cast<Eigen::Index>(k));
        Eigen::VectorXd sub(static_cast<Eigen::Index>(std::max<size_t>(1, k) - 1));
        for (size_t i = 0; i < k; i++)
        {
            diag[static_cast<Eigen::Index>(i)] = alpha[i];
            if (i + 1 < k)
            {
                sub[static_cast<Eigen::Index>(i)] = beta[i];
            }
        }
        Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es;
        es.computeFromTridiagonal(diag, sub, Eigen::ComputeEigenvectors);
        const auto      last = static_cast<Eigen::Index>(k - 1);
        Eigen::VectorXd s    = es.eigenvectors().col(last);
        theta                = es.eigenvalues()[last];
        ritz                 = Q.leftCols(static_cast<Eigen::Index>(k)) * s;
        ritz.normalize();

        const double residual = std::abs(beta.back() * s[last]);
        if (residual < p.lanczos_tolerance || beta.back() < 1e-12 || k < m)
        {
            done = true;
            break;
        }
    }

    if (lambda2)
    {
        *lambda2 = std::max(0.0, 1.0 - theta);
    }
    if (converged)
    {
        *converged = done;
    }
    std::vector<double> f(n);
    for (size_t k = 0; k < n; k++)
    {
        f[k] = ritz[static_cast<Eigen::Index>(k)] / sd[static_cast<Eigen::Index>(k)];
    }
    return f;
}

struct Split
{
    bool                  found = false;
    double                ncut  = std::numeric_limits<double>::infinity();
    std::vector<uint32_t> a;  // local indices
    std::vector<uint32_t> b;

    // Lowest normalized cut among the positions with both sides large enough
    double best_ncut = std::numeric_limits<double>::infinity();
    // With the contrast test: some position had a normalized cut within the
    // threshold, whether it passed the test or not
    bool any_low = false;
};

// The same graph with parallel edges merged into one (weights add up)
Csr coalesced(const Csr& g)
{
    Csr                                      out;
    std::vector<std::pair<uint32_t, double>> nbrs;
    out.start.reserve(g.size() + 1);
    out.start.push_back(0);
    for (size_t u = 0; u < g.size(); u++)
    {
        nbrs.clear();
        for (size_t e = g.start[u]; e < g.start[u + 1]; e++)
        {
            nbrs.emplace_back(g.nbr[e], g.w[e]);
        }
        std::sort(
            nbrs.begin(), nbrs.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
        for (size_t i = 0; i < nbrs.size(); i++)
        {
            if (i > 0 && nbrs[i].first == out.nbr.back())
            {
                out.w.back() += nbrs[i].second;
                continue;
            }
            out.nbr.push_back(nbrs[i].first);
            out.w.push_back(nbrs[i].second);
        }
        out.start.push_back(out.nbr.size());
    }
    return out;
}

// For each sweep position k (cut between order[k] and order[k+1]), the weight of
// the strongest edge across it: an edge between positions p < q crosses the
// cuts p..q-1. Edges in decreasing weight fill the positions not filled yet.
std::vector<double> strongestCrossing(const Csr& g, const std::vector<size_t>& order)
{
    const size_t        n = g.size();
    std::vector<size_t> pos(n);
    for (size_t k = 0; k < n; k++)
    {
        pos[order[k]] = k;
    }
    struct E
    {
        double w;
        size_t p;
        size_t q;
    };
    std::vector<E> es;
    for (size_t u = 0; u < n; u++)
    {
        for (size_t e = g.start[u]; e < g.start[u + 1]; e++)
        {
            if (u < g.nbr[e])
            {
                es.push_back(
                    {g.w[e], std::min(pos[u], pos[g.nbr[e]]), std::max(pos[u], pos[g.nbr[e]])});
            }
        }
    }
    std::sort(
        es.begin(), es.end(),
        [](const E& a, const E& b)
        { return a.w > b.w || (a.w == b.w && (a.p < b.p || (a.p == b.p && a.q < b.q))); });
    std::vector<double> out(n > 0 ? n - 1 : 0, 0.0);
    // next[k]: the first position >= k not filled yet (path-compressed)
    std::vector<size_t> next(out.size() + 1);
    std::iota(next.begin(), next.end(), 0);
    const auto find = [&](size_t k)
    {
        size_t r = k;
        while (next[r] != r)
        {
            r = next[r];
        }
        while (next[k] != r)
        {
            const size_t up = next[k];
            next[k]         = r;
            k               = up;
        }
        return r;
    };
    for (const auto& e : es)
    {
        for (size_t k = find(e.p); k < e.q; k = find(k))
        {
            out[k]  = e.w;
            next[k] = k + 1;
        }
    }
    return out;
}

// The typical strongest edge of a node: the median over the nodes of the
// weight of their strongest edge
double typicalStrongestEdge(const Csr& g)
{
    std::vector<double> best(g.size(), 0.0);
    for (size_t u = 0; u < g.size(); u++)
    {
        for (size_t e = g.start[u]; e < g.start[u + 1]; e++)
        {
            best[u] = std::max(best[u], g.w[e]);
        }
    }
    if (best.empty())
    {
        return 0;
    }
    const auto mid = best.begin() + static_cast<std::ptrdiff_t>(best.size() / 2);
    std::nth_element(best.begin(), mid, best.end());
    return *mid;
}

// Minimum normalized cut among the splits along the ordering of `f`, and with
// maxContrast > 0, among the clear ones (see GraphPartitionParams::max_cut_contrast)
// with a normalized cut of at most maxNcut: those whose strongest crossing edge is
// at most maxContrast times the typical strongest edge of a node.
Split sweepCut(
    const Csr& g, const std::vector<double>& d, const std::vector<double>& f, size_t minSize,
    double maxNcut, double maxContrast)
{
    const size_t        n = g.size();
    std::vector<size_t> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::sort(
        order.begin(), order.end(),
        [&](size_t x, size_t y) { return f[x] < f[y] || (f[x] == f[y] && x < y); });

    const double        vol  = std::accumulate(d.begin(), d.end(), 0.0);
    double              cut  = 0;
    double              volS = 0;
    std::vector<bool>   inS(n, false);
    std::vector<double> cuts(n > 0 ? n - 1 : 0, 0.0);
    std::vector<double> ncuts(cuts.size(), std::numeric_limits<double>::infinity());
    Split               best;
    size_t              bestK = 0;
    for (size_t k = 0; k + 1 < n; k++)
    {
        const size_t u = order[k];
        for (size_t e = g.start[u]; e < g.start[u + 1]; e++)
        {
            cut += inS[g.nbr[e]] ? -g.w[e] : g.w[e];
        }
        inS[u] = true;
        volS += d[u];
        cuts[k] = std::max(0.0, cut);
        if (k + 1 < minSize || n - k - 1 < minSize)
        {
            continue;
        }
        const double c    = cuts[k];
        const double ncut = c / volS + c / (vol - volS);
        ncuts[k]          = ncut;
        if (ncut < best.ncut)
        {
            best.ncut  = ncut;
            best.found = true;
            bestK      = k;
        }
    }
    best.best_ncut = best.ncut;

    if (best.found && maxContrast > 0)
    {
        // The clear positions only, in order of normalized cut:
        std::vector<size_t> candidates;
        for (size_t k = 0; k < ncuts.size(); k++)
        {
            const bool sidesLargeEnough = k + 1 >= minSize && n - k - 1 >= minSize;
            if (sidesLargeEnough && ncuts[k] <= maxNcut)
            {
                candidates.push_back(k);
            }
        }
        std::sort(
            candidates.begin(), candidates.end(),
            [&](size_t x, size_t y)
            { return ncuts[x] < ncuts[y] || (ncuts[x] == ncuts[y] && x < y); });
        best.any_low = !candidates.empty();
        best.found   = false;
        best.ncut    = std::numeric_limits<double>::infinity();
        if (!candidates.empty())
        {
            // Parallel edges count as one, with their weights added up:
            const Csr    merged   = coalesced(g);
            const auto   crossing = strongestCrossing(merged, order);
            const double typical  = typicalStrongestEdge(merged);
            for (const size_t k : candidates)
            {
                if (crossing[k] <= maxContrast * typical)
                {
                    best.found = true;
                    best.ncut  = ncuts[k];
                    bestK      = k;
                    break;
                }
            }
        }
    }

    if (best.found)
    {
        for (size_t k = 0; k < n; k++)
        {
            (k <= bestK ? best.a : best.b).push_back(static_cast<uint32_t>(order[k]));
        }
        std::sort(best.a.begin(), best.a.end());
        std::sort(best.b.begin(), best.b.end());
    }
    return best;
}

std::vector<uint32_t> toGlobal(const std::vector<uint32_t>& loc, const std::vector<uint32_t>& nodes)
{
    std::vector<uint32_t> out;
    out.reserve(loc.size());
    for (const uint32_t k : loc)
    {
        out.push_back(nodes[k]);
    }
    return out;
}

}  // namespace

double normalized_cut(
    std::size_t nodeCount, const std::vector<WeightedEdge>& edges, const std::vector<bool>& inA)
{
    ASSERT_EQUAL_(inA.size(), nodeCount);
    double cut  = 0;
    double volA = 0;
    double volB = 0;
    for (const auto& e : edges)
    {
        ASSERT_(e.i < nodeCount && e.j < nodeCount);
        if (e.i == e.j || !(e.w > 0))
        {
            continue;
        }
        (inA[e.i] ? volA : volB) += e.w;
        (inA[e.j] ? volA : volB) += e.w;
        if (inA[e.i] != inA[e.j])
        {
            cut += e.w;
        }
    }
    if (cut == 0)
    {
        return 0;
    }
    return cut / volA + cut / volB;
}

std::vector<double> fiedler_vector(
    std::size_t nodeCount, const std::vector<WeightedEdge>& edges,
    const GraphPartitionParams& params, double* lambda2, bool* converged)
{
    MRPT_START
    const Csr             g = buildCsr(nodeCount, edges);
    const auto            d = degrees(g);
    std::vector<uint32_t> active;
    for (size_t k = 0; k < nodeCount; k++)
    {
        if (d[k] > 0)
        {
            active.push_back(static_cast<uint32_t>(k));
        }
    }
    std::vector<double> f(nodeCount, 0.0);
    if (lambda2)
    {
        *lambda2 = 0;
    }
    if (converged)
    {
        *converged = true;
    }
    if (active.size() < 2)
    {
        return f;
    }
    std::vector<int64_t> local(nodeCount, -1);
    const Csr            s  = subgraph(g, active, local);
    const auto           fs = fiedlerConnected(s, degrees(s), params, lambda2, converged);
    for (size_t k = 0; k < active.size(); k++)
    {
        f[active[k]] = fs[k];
    }
    // Isolated nodes, or several components: the graph is disconnected
    if (lambda2 && (active.size() < nodeCount || components(s).size() > 1))
    {
        *lambda2 = 0;
    }
    return f;
    MRPT_END
}

std::vector<uint32_t> spectral_partition(
    std::size_t nodeCount, const std::vector<WeightedEdge>& edges,
    const GraphPartitionParams& params, GraphPartitionStats* stats,
    std::vector<GraphPartInfo>* parts, GraphPartitionWarmStart* warmStart)
{
    MRPT_START
    ASSERT_GE_(params.min_part_size, 1UL);
    ASSERT_GE_(params.max_cut_contrast, 0.0);

    std::vector<uint32_t> labels(nodeCount, 0);
    if (parts)
    {
        parts->clear();
    }
    if (nodeCount == 0)
    {
        if (warmStart)
        {
            warmStart->vectors.clear();
        }
        return labels;
    }

    const Csr            g = buildCsr(nodeCount, edges);
    std::vector<int64_t> local(nodeCount, -1);
    // Parts still to split, with their depth in the recursion
    std::vector<std::pair<std::vector<uint32_t>, uint32_t>> stack;
    std::vector<std::vector<uint32_t>>                      leaves;
    std::vector<GraphPartInfo>                              leafInfo;
    // Fiedler vectors solved in this call, for the next one
    decltype(GraphPartitionWarmStart::vectors) solved;

    stack.emplace_back(std::vector<uint32_t>(nodeCount), 0U);
    std::iota(stack.back().first.begin(), stack.back().first.end(), 0U);

    while (!stack.empty())
    {
        const std::vector<uint32_t> nodes = std::move(stack.back().first);
        const uint32_t              depth = stack.back().second;
        stack.pop_back();
        // A part and the child that keeps its lowest node differ in depth:
        const auto key = std::make_pair(nodes.front(), depth);

        const Csr  s     = subgraph(g, nodes, local);
        const auto comps = components(s);
        if (comps.size() > 1)
        {
            for (const auto& c : comps)
            {
                stack.emplace_back(toGlobal(c, nodes), depth);
            }
            continue;
        }
        if (nodes.size() < 2 * params.min_part_size || nodes.size() < 2)
        {
            leaves.push_back(nodes);
            leafInfo.emplace_back();
            continue;
        }
        const auto d         = degrees(s);
        bool       converged = true;
        size_t     restarts  = 0;

        // A start vector from the part of an earlier call with the same lowest
        // node and depth:
        std::vector<double> start;
        if (warmStart)
        {
            if (const auto it = warmStart->vectors.find(key); it != warmStart->vectors.end())
            {
                start.assign(nodes.size(), std::numeric_limits<double>::quiet_NaN());
                size_t k = 0;
                for (const auto& [node, value] : it->second)
                {
                    // Both sorted by node:
                    while (k < nodes.size() && nodes[k] < node)
                    {
                        k++;
                    }
                    if (k < nodes.size() && nodes[k] == node)
                    {
                        start[k] = value;
                    }
                }
            }
        }
        bool       warmUsed = false;
        const auto f        = fiedlerConnected(
                   s, d, params, nullptr, &converged, start.empty() ? nullptr : &start, &restarts,
                   &warmUsed);
        if (stats)
        {
            stats->eigen_solves++;
            stats->unconverged += converged ? 0 : 1;
            stats->lanczos_runs += restarts;
            stats->warm_starts += warmUsed ? 1 : 0;
        }
        if (warmStart)
        {
            auto& v = solved[key];
            v.clear();
            v.reserve(nodes.size());
            for (size_t k = 0; k < nodes.size(); k++)
            {
                v.emplace_back(nodes[k], f[k]);
            }
        }
        const auto split =
            sweepCut(s, d, f, params.min_part_size, params.max_ncut, params.max_cut_contrast);
        if (!split.found || split.ncut > params.max_ncut)
        {
            leaves.push_back(nodes);
            auto& info     = leafInfo.emplace_back();
            info.best_ncut = split.best_ncut;
            info.unclear   = split.any_low;
            continue;
        }
        stack.emplace_back(toGlobal(split.a, nodes), depth + 1);
        stack.emplace_back(toGlobal(split.b, nodes), depth + 1);
    }

    if (warmStart)
    {
        warmStart->vectors = std::move(solved);
    }

    // Number the parts by their lowest node:
    std::vector<size_t> byFirst(leaves.size());
    std::iota(byFirst.begin(), byFirst.end(), 0);
    std::sort(
        byFirst.begin(), byFirst.end(),
        [&](size_t a, size_t b) { return leaves[a].front() < leaves[b].front(); });
    for (size_t p = 0; p < byFirst.size(); p++)
    {
        for (const uint32_t u : leaves[byFirst[p]])
        {
            labels[u] = static_cast<uint32_t>(p);
        }
        if (parts)
        {
            parts->push_back(leafInfo[byFirst[p]]);
        }
    }
    return labels;
    MRPT_END
}

}  // namespace mp2p_icp_filters
