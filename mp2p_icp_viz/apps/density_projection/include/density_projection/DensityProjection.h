/* -------------------------------------------------------------------------
 *  A repertory of multi primitive-to-primitive (MP2P) ICP algorithms in C++
 * Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria
 * See COPYING for license information.
 * ------------------------------------------------------------------------- */

/**
 * @file   DensityProjection.h
 * @brief  Orthographic projection of point clouds as a 2D density image
 */
#pragma once

#include <mrpt/img/CImage.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/math/TBoundingBox.h>

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace mp2p_icp_viz
{
enum class DensityPlane : int
{
    /** Horizontal plane, seen from above. */
    Top = 0,
    /** Vertical plane, with Z up. */
    Side
};

/** Parameters of computeDensityProjection().
 *
 *  The image axes are `h` (to the right) and `v` (up), and `d` is the depth (perpendicular to the
 *  image). With `a` the azimuth and `(x,y,z)` a point:
 *  - `h = x cos(a) + y sin(a)` in both planes;
 *  - Top: `v = -x sin(a) + y cos(a)`, `d = z`;
 *  - Side: `v = z`, `d = -x sin(a) + y cos(a)`.
 *
 *  So, with `a=0`, the top view is the XY plane and the side view the XZ plane; with `a=90` deg,
 *  the side view is the YZ plane.
 */
struct DensityProjectionParams
{
    DensityPlane plane = DensityPlane::Side;

    /** Direction of the image `h` axis in the XY plane [deg], from +X towards +Y. */
    double azimuthDeg = 0;

    /** Side of the histogram cells [m]. Grown if the image would be too large. */
    double cellSize = 0.02;

    /** Side view only: the vertical side of the cells is this many times smaller. */
    double verticalExaggeration = 1.0;

    /** If set, only points with `z` within this range. */
    std::optional<std::pair<double, double>> zRange;

    /** Side view only: if set, only points with a depth `d` within this range. */
    std::optional<std::pair<double, double>> depthRange;

    /** If set, only points with an image coordinate `h` within this range. */
    std::optional<std::pair<double, double>> hRange;

    /** If set, only points with an image coordinate `v` within this range. */
    std::optional<std::pair<double, double>> vRange;

    bool operator==(const DensityProjectionParams& o) const;
    bool operator!=(const DensityProjectionParams& o) const { return !(*this == o); }
};

/** Output of computeDensityProjection(). */
struct DensityProjection
{
    /** Grayscale image, one pixel per cell: white where empty, darker where denser.
     *  Empty if no point was within the ranges. */
    mrpt::img::CImage image;

    /** Number of points in each pixel, row by row, the first row at the top. */
    std::vector<uint32_t> counts;

    /** Coordinates `h`, `v` of the top-left image corner [m]. */
    double hMin = 0;
    double vMax = 0;

    /** Pixel size along `h` and `v` [m]. */
    double cellH = 0;
    double cellV = 0;

    /** Number of points within the ranges. */
    size_t numPoints = 0;

    /** Bounding box of all the input points, before applying the ranges. */
    std::optional<mrpt::math::TBoundingBoxf> inputBounds;

    [[nodiscard]] int width() const
    {
        return image.isEmpty() ? 0 : static_cast<int>(image.getWidth());
    }
    [[nodiscard]] int height() const
    {
        return image.isEmpty() ? 0 : static_cast<int>(image.getHeight());
    }
};

/** Limits of the output image, so it fits in memory and in an OpenGL texture. */
constexpr int    kDensityMaxImageSide   = 8192;
constexpr size_t kDensityMaxImagePixels = size_t(4096) * 4096;

/** Projects all points of `clouds` onto the plane defined by `p`, and builds the image of their
 *  density: a 2D histogram over (h, v), shown as `1 - min(1, log1p(count) / P)^0.8`, with `P`
 *  the 99.5th percentile of log1p(count) over the non-empty cells.
 *
 *  Runs on all hardware threads; the result does not depend on their number.
 */
DensityProjection computeDensityProjection(
    const std::vector<const mrpt::maps::CPointsMap*>& clouds, const DensityProjectionParams& p);

}  // namespace mp2p_icp_viz
