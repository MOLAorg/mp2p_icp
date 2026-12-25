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
 * @file   FilterByRange.cpp
 * @brief  Leaves or removes points by min/max range from the origin.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 14, 2023
 */

#include <mp2p_icp/pointcloud_field_utils.h>
#include <mp2p_icp/pointcloud_sanity_check.h>
#include <mp2p_icp_filters/FilterByRange.h>
#include <mp2p_icp_filters/GetOrCreatePointLayer.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/version.h>

#include <cstdint>
#include <vector>

#include "append_points.h"

IMPLEMENTS_MRPT_OBJECT(FilterByRange, mp2p_icp_filters::FilterBase, mp2p_icp_filters)

using namespace mp2p_icp_filters;

void FilterByRange::Parameters::load_from_yaml(
    const mrpt::containers::yaml& c, FilterByRange& parent)
{
    MCP_LOAD_REQ(c, input_pointcloud_layer);
    MCP_LOAD_OPT(c, output_layer_between);
    MCP_LOAD_OPT(c, output_layer_outside);
    MCP_LOAD_OPT(c, metric_l_infinity);
    DECLARE_PARAMETER_IN_REQ(c, range_min, parent);
    DECLARE_PARAMETER_IN_REQ(c, range_max, parent);

    ASSERTMSG_(
        !output_layer_between.empty() || !output_layer_outside.empty(),
        "At least one 'output_layer_between' or "
        "'output_layer_outside' must be provided.");

    if (c.has("center"))
    {
        ASSERT_(c["center"].isSequence() && c["center"].asSequence().size() == 3);

        auto cc = c["center"].asSequence();

        for (int i = 0; i < 3; i++)
        {
            parent.parseAndDeclareParameter(cc.at(i).as<std::string>(), center[i]);
        }
    }
}

FilterByRange::FilterByRange() { mrpt::system::COutputLogger::setLoggerName("FilterByRange"); }

void FilterByRange::initialize_filter(const mrpt::containers::yaml& c)
{
    MRPT_START

    MRPT_LOG_DEBUG_STREAM("Loading these params:\n" << c);
    params.load_from_yaml(c, *this);

    MRPT_END
}

void FilterByRange::filter(mp2p_icp::metric_map_t& inOut) const
{
    MRPT_START

    checkAllParametersAreRealized();

    ASSERT_NOT_EQUAL_(params.input_pointcloud_layer, params.output_layer_between);
    ASSERT_NOT_EQUAL_(params.input_pointcloud_layer, params.output_layer_outside);

    // In:
    const auto pcPtr = inOut.point_layer(params.input_pointcloud_layer);
    ASSERTMSG_(
        pcPtr,
        mrpt::format(
            "Input point cloud layer '%s' was not found.", params.input_pointcloud_layer.c_str()));

    const auto& pc = *pcPtr;

    // Create if new: Append to existing layer, if already existed.
    mrpt::maps::CPointsMap::Ptr outBetween = GetOrCreatePointLayer(
        inOut, params.output_layer_between, true /*allow empty for nullptr*/,
        /* create cloud of the same type */
        pcPtr->GetRuntimeClass()->className);

    // Optional output layer for deleted points:
    mrpt::maps::CPointsMap::Ptr outOutside = GetOrCreatePointLayer(
        inOut, params.output_layer_outside, true /*allow empty for nullptr*/,
        /* create cloud of the same type */
        pcPtr->GetRuntimeClass()->className);

    const auto& xs = pc.getPointsBufferRef_x();
    const auto& ys = pc.getPointsBufferRef_y();
    const auto& zs = pc.getPointsBufferRef_z();

    const float sqrMin = mrpt::square(params.range_min);
    const float sqrMax = mrpt::square(params.range_max);

    const auto isInside = [&](size_t i)
    {
        if (params.metric_l_infinity)
        {
            const float lInfNorm = mrpt::max3(
                std::abs(xs[i] - params.center.x), std::abs(ys[i] - params.center.y),
                std::abs(zs[i] - params.center.z));

            return lInfNorm >= params.range_min && lInfNorm <= params.range_max;
        }
        const float sqrNorm =
            (mrpt::math::TPoint3Df(xs[i], ys[i], zs[i]) - params.center).sqrNorm();

        return sqrNorm >= sqrMin && sqrNorm <= sqrMax;
    };

    // Number of new points per output layer, to reserve their storage once.
    // With a single output, its worst case (every point) is close enough; with
    // both, count them so that neither layer over-reserves.
    size_t countBetween = xs.size();
    size_t countOutside = xs.size();
    if (outBetween && outOutside)
    {
        countBetween = 0;
        for (size_t i = 0; i < xs.size(); i++)
        {
            if (isInside(i))
            {
                countBetween++;
            }
        }
        countOutside = xs.size() - countBetween;
    }

    // Fields are registered first, so that reserve() covers their storage too:
    std::optional<mrpt::maps::CPointsMap::InsertCtx> ctxBetween;
    std::optional<mrpt::maps::CPointsMap::InsertCtx> ctxOutside;
    if (outBetween)
    {
        outBetween->registerPointFieldsFrom(pc);
        outBetween->reserve(outBetween->size() + countBetween);
        ctxBetween = outBetween->prepareForInsertPointsFrom(pc);
        mp2p_icp::warn_on_field_padding_mismatch(pc, *outBetween, *this);
    }
    if (outOutside)
    {
        outOutside->registerPointFieldsFrom(pc);
        outOutside->reserve(outOutside->size() + countOutside);
        ctxOutside = outOutside->prepareForInsertPointsFrom(pc);
        mp2p_icp::warn_on_field_padding_mismatch(pc, *outOutside, *this);
    }

    // Written without branches: whether a point is inside cannot be predicted.
    std::vector<uint32_t> between(xs.size());
    std::vector<uint32_t> outside(outOutside ? xs.size() : 0);
    size_t                nBetween = 0;
    size_t                nOutside = 0;
    for (size_t i = 0; i < xs.size(); i++)
    {
        const bool inside = isInside(i);
        between[nBetween] = static_cast<uint32_t>(i);
        nBetween += inside ? 1 : 0;
        if (outOutside)
        {
            outside[nOutside] = static_cast<uint32_t>(i);
            nOutside += inside ? 0 : 1;
        }
    }
    between.resize(nBetween);
    outside.resize(nOutside);

    if (outBetween)
    {
        internal::appendPoints(*outBetween, *ctxBetween, between);
    }
    if (outOutside)
    {
        internal::appendPoints(*outOutside, *ctxOutside, outside);
    }

    MRPT_LOG_DEBUG_STREAM(
        "Have run on input layer: "
        << pc.asString()
        << " outputBetween: " << (outBetween ? outBetween->asString().c_str() : "(none)")
        << " outputOutside: " << (outOutside ? outOutside->asString().c_str() : "(none)"));

    if (outBetween)
    {
        const bool sanityPassed = mp2p_icp::pointcloud_sanity_check(*outBetween);
        ASSERT_(sanityPassed);
    }
    if (outOutside)
    {
        const bool sanityPassed = mp2p_icp::pointcloud_sanity_check(*outOutside);
        ASSERT_(sanityPassed);
    }

    MRPT_END
}
