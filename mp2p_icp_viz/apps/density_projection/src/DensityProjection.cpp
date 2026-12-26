/* -------------------------------------------------------------------------
 *  A repertory of multi primitive-to-primitive (MP2P) ICP algorithms in C++
 * Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria
 * See COPYING for license information.
 * ------------------------------------------------------------------------- */

/**
 * @file   DensityProjection.cpp
 * @brief  Orthographic projection of point clouds as a 2D density image
 */

#include <density_projection/DensityProjection.h>
#include <mrpt/core/bits_math.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <system_error>
#include <thread>

namespace mp2p_icp_viz
{
namespace
{
constexpr double kPercentile = 0.995;
constexpr double kGamma      = 0.8;

// Counts up to this value are mapped to gray levels with a look-up table:
constexpr uint32_t kMaxLutCount = 1U << 16;

/** Image coordinates (h, v) and depth d of a point. See DensityProjectionParams. */
struct ViewFrame
{
    double ca   = 1;
    double sa   = 0;
    bool   side = true;

    void project(float x, float y, float z, double& h, double& v, double& d) const
    {
        h               = ca * x + sa * y;
        const double hv = -sa * x + ca * y;
        if (side)
        {
            v = z;
            d = hv;
        }
        else
        {
            v = hv;
            d = z;
        }
    }
};

/** A range of points of one cloud. */
struct Chunk
{
    const mrpt::maps::CPointsMap* pc    = nullptr;
    size_t                        begin = 0;
    size_t                        end   = 0;
};

std::vector<Chunk> makeChunks(const std::vector<const mrpt::maps::CPointsMap*>& clouds)
{
    constexpr size_t   kChunkSize = 1U << 18;
    std::vector<Chunk> chunks;
    for (const auto* pc : clouds)
    {
        if (!pc)
        {
            continue;
        }
        for (size_t i = 0; i < pc->size(); i += kChunkSize)
        {
            chunks.push_back({pc, i, std::min(pc->size(), i + kChunkSize)});
        }
    }
    return chunks;
}

/** Calls f(threadIndex, chunk) for each chunk, from up to `numThreads` threads. */
template <class F>
void forEachChunk(const std::vector<Chunk>& chunks, unsigned numThreads, const F& f)
{
    std::atomic<size_t> next{0};
    const auto          worker = [&](unsigned threadIdx)
    {
        for (size_t i = next++; i < chunks.size(); i = next++)
        {
            f(threadIdx, chunks[i]);
        }
    };
    std::vector<std::thread> threads;
    for (unsigned t = 1; t < numThreads; t++)
    {
        try
        {
            threads.emplace_back(worker, t);
        }
        catch (const std::system_error&)
        {
            break;  // the threads already running take the remaining chunks
        }
    }
    worker(0);
    for (auto& t : threads)
    {
        t.join();
    }
}

/** Same as numpy.percentile() with its default linear interpolation. Reorders `values`. */
double percentile(std::vector<uint32_t>& values, double q)
{
    const double pos  = q * static_cast<double>(values.size() - 1);
    const auto   k    = static_cast<size_t>(pos);
    const double frac = pos - static_cast<double>(k);
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(k), values.end());
    const double v0 = std::log1p(static_cast<double>(values[k]));
    if (k + 1 >= values.size())
    {
        return v0;
    }
    const auto next =
        *std::min_element(values.begin() + static_cast<std::ptrdiff_t>(k) + 1, values.end());
    const double v1 = std::log1p(static_cast<double>(next));
    return v0 + frac * (v1 - v0);
}

/** False for an empty box, as initialized by PlusMinusInfinity(). */
bool isValidBox(const mrpt::math::TBoundingBoxf& b)
{
    return b.min.x <= b.max.x && b.min.y <= b.max.y && b.min.z <= b.max.z;
}

uint8_t grayLevel(uint32_t count, double logMax)
{
    if (count == 0)
    {
        return 0xff;
    }
    const double val = std::min(1.0, std::log1p(static_cast<double>(count)) / logMax);
    return static_cast<uint8_t>(std::lround(255.0 * (1.0 - std::pow(val, kGamma))));
}
}  // namespace

bool DensityProjectionParams::operator==(const DensityProjectionParams& o) const
{
    return plane == o.plane && azimuthDeg == o.azimuthDeg && cellSize == o.cellSize &&
           verticalExaggeration == o.verticalExaggeration && zRange == o.zRange &&
           depthRange == o.depthRange && hRange == o.hRange && vRange == o.vRange;
}

DensityProjection computeDensityProjection(
    const std::vector<const mrpt::maps::CPointsMap*>& clouds, const DensityProjectionParams& p)
{
    DensityProjection out;

    ViewFrame vf;
    vf.ca   = std::cos(mrpt::DEG2RAD(p.azimuthDeg));
    vf.sa   = std::sin(mrpt::DEG2RAD(p.azimuthDeg));
    vf.side = (p.plane == DensityPlane::Side);

    constexpr double inf  = std::numeric_limits<double>::infinity();
    const double     zLo  = p.zRange ? p.zRange->first : -inf;
    const double     zHi  = p.zRange ? p.zRange->second : inf;
    const bool       useD = vf.side && p.depthRange;
    const double     dLo  = useD ? p.depthRange->first : -inf;
    const double     dHi  = useD ? p.depthRange->second : inf;
    const double     hLo  = p.hRange ? p.hRange->first : -inf;
    const double     hHi  = p.hRange ? p.hRange->second : inf;
    const double     vLo  = p.vRange ? p.vRange->first : -inf;
    const double     vHi  = p.vRange ? p.vRange->second : inf;

    // Calls f(h, v) for each point of a chunk within the ranges (NaN coordinates are skipped):
    const auto forEachPoint = [&](const Chunk& chunk, auto&& f)
    {
        const auto& xs = chunk.pc->getPointsBufferRef_x();
        const auto& ys = chunk.pc->getPointsBufferRef_y();
        const auto& zs = chunk.pc->getPointsBufferRef_z();
        for (size_t i = chunk.begin; i < chunk.end; i++)
        {
            const double z = zs[i];
            if (!(z >= zLo && z <= zHi))
            {
                continue;
            }
            double h = 0;
            double v = 0;
            double d = 0;
            vf.project(xs[i], ys[i], zs[i], h, v, d);
            if (!(d >= dLo && d <= dHi) || !std::isfinite(h) || !std::isfinite(v))
            {
                continue;
            }
            if (h < hLo || h > hHi || v < vLo || v > vHi)
            {
                continue;
            }
            f(h, v);
        }
    };

    // Large maps are processed in parallel. The result does not depend on the number of threads.
    const auto     chunks     = makeChunks(clouds);
    const unsigned numThreads = static_cast<unsigned>(std::clamp<size_t>(
        std::thread::hardware_concurrency(), 1, std::max<size_t>(1, chunks.size())));

    // 1st pass: bounds of the input points, and of the image.
    struct Bounds
    {
        mrpt::math::TBoundingBoxf input = mrpt::math::TBoundingBoxf::PlusMinusInfinity();

        double hMin = std::numeric_limits<double>::max();
        double hMax = std::numeric_limits<double>::lowest();
        double vMin = std::numeric_limits<double>::max();
        double vMax = std::numeric_limits<double>::lowest();
        size_t n    = 0;
    };
    std::vector<Bounds> threadBounds(numThreads);
    forEachChunk(
        chunks, numThreads,
        [&](unsigned threadIdx, const Chunk& chunk)
        {
            auto&       b  = threadBounds[threadIdx];
            const auto& xs = chunk.pc->getPointsBufferRef_x();
            const auto& ys = chunk.pc->getPointsBufferRef_y();
            const auto& zs = chunk.pc->getPointsBufferRef_z();
            for (size_t i = chunk.begin; i < chunk.end; i++)
            {
                // Only finite points, so the range controls get usable limits:
                if (std::isfinite(xs[i]) && std::isfinite(ys[i]) && std::isfinite(zs[i]))
                {
                    b.input.updateWithPoint({xs[i], ys[i], zs[i]});
                }
            }
            forEachPoint(
                chunk,
                [&b](double h, double v)
                {
                    b.hMin = std::min(b.hMin, h);
                    b.hMax = std::max(b.hMax, h);
                    b.vMin = std::min(b.vMin, v);
                    b.vMax = std::max(b.vMax, v);
                    b.n++;
                });
        });
    auto   input  = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
    double hMin   = std::numeric_limits<double>::max();
    double hMax   = std::numeric_limits<double>::lowest();
    double vMin   = std::numeric_limits<double>::max();
    double vMax   = std::numeric_limits<double>::lowest();
    size_t numPts = 0;
    for (const auto& b : threadBounds)
    {
        // Boxes of threads without valid points are left out (some MRPT versions assert on them):
        if (isValidBox(b.input))
        {
            input = input.unionWith(b.input);
        }
        hMin = std::min(hMin, b.hMin);
        hMax = std::max(hMax, b.hMax);
        vMin = std::min(vMin, b.vMin);
        vMax = std::max(vMax, b.vMax);
        numPts += b.n;
    }
    if (isValidBox(input))
    {
        out.inputBounds = input;
    }
    if (numPts == 0)
    {
        return out;
    }

    // Cell size, grown if needed to keep the image within the limits. Sizes that are not finite or
    // not positive would never fit, so they take their defaults:
    const DensityProjectionParams defaults;
    const double                  cellSize =
        std::isfinite(p.cellSize) && p.cellSize > 0 ? p.cellSize : defaults.cellSize;
    const double exagIn  = std::isfinite(p.verticalExaggeration) ? p.verticalExaggeration
                                                                 : defaults.verticalExaggeration;
    const double exag    = vf.side ? std::max(1.0, exagIn) : 1.0;
    const double extH    = hMax - hMin;
    const double extV    = (vMax - vMin) * exag;
    const auto   maxPix  = static_cast<double>(kDensityMaxImagePixels);
    const auto   maxSide = static_cast<double>(kDensityMaxImageSide - 1);

    double cell =
        std::max({cellSize, 1e-4, extH / maxSide, extV / maxSide, std::sqrt(extH * extV / maxPix)});

    int    imgW  = 0;
    int    imgH  = 0;
    double cellV = 0;
    for (;;)
    {
        cellV = cell / exag;
        imgW  = static_cast<int>(std::floor(extH / cell)) + 1;
        imgH  = static_cast<int>(std::floor((vMax - vMin) / cellV)) + 1;
        if (imgW <= kDensityMaxImageSide && imgH <= kDensityMaxImageSide &&
            static_cast<size_t>(imgW) * static_cast<size_t>(imgH) <= kDensityMaxImagePixels)
        {
            break;
        }
        cell *= 1.05;
    }

    // 2nd pass: histogram.
    const auto stride = static_cast<size_t>(imgW);
    out.counts.resize(stride * static_cast<size_t>(imgH));
    {
        std::vector<std::atomic<uint32_t>> hist(out.counts.size());
        forEachChunk(
            chunks, numThreads,
            [&](unsigned /*threadIdx*/, const Chunk& chunk)
            {
                forEachPoint(
                    chunk,
                    [&](double ph, double pv)
                    {
                        const int col = std::min(imgW - 1, static_cast<int>((ph - hMin) / cell));
                        const int row = std::min(imgH - 1, static_cast<int>((vMax - pv) / cellV));
                        hist[static_cast<size_t>(row) * stride + static_cast<size_t>(col)]
                            .fetch_add(1, std::memory_order_relaxed);
                    });
            });
        for (size_t i = 0; i < hist.size(); i++)
        {
            out.counts[i] = hist[i].load(std::memory_order_relaxed);
        }
    }

    // Normalization, by the given percentile of the log counts of non-empty cells:
    std::vector<uint32_t> nonEmpty;
    uint32_t              maxCount = 0;
    for (const auto c : out.counts)
    {
        if (c != 0)
        {
            nonEmpty.push_back(c);
            maxCount = std::max(maxCount, c);
        }
    }
    double logMax = percentile(nonEmpty, kPercentile);
    if (!(logMax > 0))
    {
        logMax = 1.0;
    }

    std::vector<uint8_t> lut(std::min(maxCount, kMaxLutCount) + 1);
    for (size_t c = 0; c < lut.size(); c++)
    {
        lut[c] = grayLevel(static_cast<uint32_t>(c), logMax);
    }

    out.image = mrpt::img::CImage(imgW, imgH, mrpt::img::CH_GRAY);
    for (int r = 0; r < imgH; r++)
    {
        auto*       dst = out.image.ptrLine<uint8_t>(r);
        const auto* src = &out.counts[static_cast<size_t>(r) * stride];
        for (int c = 0; c < imgW; c++)
        {
            dst[c] = src[c] < lut.size() ? lut[src[c]] : grayLevel(src[c], logMax);
        }
    }

    out.hMin      = hMin;
    out.vMax      = vMax;
    out.cellH     = cell;
    out.cellV     = cellV;
    out.numPoints = numPts;
    return out;
}

}  // namespace mp2p_icp_viz
