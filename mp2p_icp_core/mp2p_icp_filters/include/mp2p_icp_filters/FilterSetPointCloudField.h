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
 * @file   FilterSetPointCloudField.h
 * @brief  Sets a point cloud field to one value in all points
 * @author Jose Luis Blanco Claraco
 * @date   Dec 12, 2026
 */

#pragma once

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterBase.h>

namespace mp2p_icp_filters
{
/** Sets a float field of every point of a point cloud layer to one value,
 *  registering the field if the layer does not have it yet.
 *
 * The value may be a formula of the pipeline variables, e.g. `place_id` in
 * sm2mm pipelines, which tags the points of each keyframe with its place
 * (see simplemap_to_metricmap()). In sm2mm, apply it to the layer of the
 * keyframe being processed, before merging it into the layers that accumulate
 * the map: applied to those, it would set the field of all points so far.
 *
 * The layer must be a point cloud that can hold custom fields, e.g.
 * mrpt::maps::CGenericPointsMap. A field of that name and another type is an
 * error.
 *
 * \ingroup mp2p_icp_filters_grp
 */
class FilterSetPointCloudField : public mp2p_icp_filters::FilterBase
{
    DEFINE_MRPT_OBJECT(FilterSetPointCloudField, mp2p_icp_filters)
   public:
    FilterSetPointCloudField();

    // See docs in FilterBase
    void filter(mp2p_icp::metric_map_t& inOut) const override;

    struct Parameters
    {
        void load_from_yaml(const mrpt::containers::yaml& c, FilterSetPointCloudField& parent);

        /** The point cloud layer to process */
        std::string pointcloud_layer = "raw";

        /** Name of the float field to set (e.g. "place") */
        std::string field_name;

        /** The value of the field in all points: a number or a formula of the
         *  pipeline variables */
        double value = 0;
    };

    /** Algorithm parameters */
    Parameters params;

   protected:
    // See docs in base class.
    void initialize_filter(const mrpt::containers::yaml& c) override;
};

/** @} */

}  // namespace mp2p_icp_filters
