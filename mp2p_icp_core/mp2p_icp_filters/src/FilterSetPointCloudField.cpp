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
 * @file   FilterSetPointCloudField.cpp
 * @brief  Sets a point cloud field to one value in all points
 * @author Jose Luis Blanco Claraco
 * @date   Dec 12, 2026
 */

#include <mp2p_icp_filters/FilterSetPointCloudField.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/maps/CPointsMap.h>

#include <algorithm>

IMPLEMENTS_MRPT_OBJECT(FilterSetPointCloudField, mp2p_icp_filters::FilterBase, mp2p_icp_filters)

using namespace mp2p_icp_filters;

void FilterSetPointCloudField::Parameters::load_from_yaml(
    const mrpt::containers::yaml& c, FilterSetPointCloudField& parent)
{
    MCP_LOAD_OPT(c, pointcloud_layer);
    MCP_LOAD_REQ(c, field_name);
    ASSERTMSG_(!field_name.empty(), "`field_name` must not be empty");
    DECLARE_PARAMETER_IN_REQ(c, value, parent);
}

FilterSetPointCloudField::FilterSetPointCloudField()
{
    mrpt::system::COutputLogger::setLoggerName("FilterSetPointCloudField");
}

void FilterSetPointCloudField::initialize_filter(const mrpt::containers::yaml& c)
{
    MRPT_START

    MRPT_LOG_DEBUG_STREAM("Loading these params:\n" << c);
    params.load_from_yaml(c, *this);

    MRPT_END
}

void FilterSetPointCloudField::filter(mp2p_icp::metric_map_t& inOut) const
{
    MRPT_START
    checkAllParametersAreRealized();

    const auto it = inOut.layers.find(params.pointcloud_layer);
    ASSERTMSG_(
        it != inOut.layers.end() && it->second,
        mrpt::format("Input layer '%s' not found on input map.", params.pointcloud_layer.c_str()));

    auto* pc = mp2p_icp::MapToPointsMap(*it->second);
    ASSERTMSG_(
        pc,
        mrpt::format("Layer '%s' must be of point cloud type.", params.pointcloud_layer.c_str()));

    if (!pc->hasPointField(params.field_name))
    {
        ASSERTMSG_(
            pc->registerField_float(params.field_name),
            mrpt::format(
                "Layer '%s' (%s) cannot hold the custom field '%s': use a point cloud class "
                "with custom fields, e.g. mrpt::maps::CGenericPointsMap",
                params.pointcloud_layer.c_str(), pc->GetRuntimeClass()->className,
                params.field_name.c_str()));
    }

    auto* values = pc->getPointsBufferRef_float_field(params.field_name);
    ASSERTMSG_(
        values, mrpt::format(
                    "Field '%s' of layer '%s' is not a float field.", params.field_name.c_str(),
                    params.pointcloud_layer.c_str()));
    std::fill(values->begin(), values->end(), static_cast<float>(params.value));
    pc->mark_as_modified();

    MRPT_END
}
