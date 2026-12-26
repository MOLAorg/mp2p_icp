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
 * @file   append_points.h
 * @brief  Copies a selection of points between clouds, field by field
 * @author Jose Luis Blanco Claraco
 * @date   Dec 25, 2026
 */
#pragma once

#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CPointsMap.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace mp2p_icp_filters::internal
{
/** Appends to `out` the points of a cloud with the given indices, with all their fields, as
 *  calling `out.insertPointFrom()` for each one would do.
 *
 *  Fields are copied one after another. Selected points are usually spread in memory, and this
 *  way the processor can load many of them at once.
 *
 *  \param ctx From `out.prepareForInsertPointsFrom()`
 */
inline void appendPoints(
    mrpt::maps::CPointsMap& out, const mrpt::maps::CPointsMap::InsertCtx& ctx,
    const std::vector<uint32_t>& indices)
{
    const std::size_t before = out.size();
    const std::size_t count  = indices.size();
    if (count == 0)
    {
        return;
    }

    const auto gather = [&](const auto* src, auto* dst)
    {
        ASSERT_(dst);
        dst->resize(before + count, 0);
        if (src == nullptr)
        {
            return;  // the source lacks this field: left as zeros
        }
        const auto* s = src->data();
        auto*       d = dst->data() + before;
        for (std::size_t i = 0; i < count; i++)
        {
            d[i] = s[indices[i]];
        }
    };

    gather(ctx.xs_src, out.getPointsBufferRef_float_field("x"));
    gather(ctx.ys_src, out.getPointsBufferRef_float_field("y"));
    gather(ctx.zs_src, out.getPointsBufferRef_float_field("z"));

    const auto gatherAll = [&](const auto& fields)
    {
        for (const auto& f : fields)
        {
            gather(f.src_buf, f.dst_buf);
        }
    };
    gatherAll(ctx.float_fields);
    gatherAll(ctx.double_fields);
    gatherAll(ctx.uint16_fields);
    gatherAll(ctx.uint8_fields);
    gatherAll(ctx.uint32_fields);

    out.mark_as_modified();
}

}  // namespace mp2p_icp_filters::internal
