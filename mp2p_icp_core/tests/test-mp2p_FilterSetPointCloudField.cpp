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
 * @file   test-mp2p_FilterSetPointCloudField.cpp
 * @brief  Unit test for FilterSetPointCloudField, and the place_id variable of sm2mm
 * @author Jose Luis Blanco Claraco
 * @date   Dec 12, 2026
 */
#include <mp2p_icp/Parameterizable.h>
#include <mp2p_icp/keyframe_metadata.h>
#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterSetPointCloudField.h>
#include <mp2p_icp_filters/simplemap_partition.h>
#include <mp2p_icp_filters/sm2mm.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <iostream>
#include <map>
#include <optional>

using namespace mp2p_icp_filters;

namespace
{
mrpt::maps::CGenericPointsMap::Ptr cloud(size_t n, float x0)
{
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    for (size_t i = 0; i < n; i++)
    {
        pc->insertPoint(x0 + 0.1f * static_cast<float>(i), 0.0f, 0.0f);
    }
    return pc;
}

FilterSetPointCloudField makeFilter(const std::string& layer, const std::string& value)
{
    FilterSetPointCloudField f;
    mrpt::containers::yaml   p;
    p["pointcloud_layer"] = layer;
    p["field_name"]       = "place";
    p["value"]            = value;
    f.initialize(p);
    return f;
}

bool throws(const FilterSetPointCloudField& f, mp2p_icp::metric_map_t& map)
{
    try
    {
        f.filter(map);
    }
    catch (const std::exception&)
    {
        return true;
    }
    return false;
}

void test_filter()
{
    // A new field, then the same one overwritten:
    {
        mp2p_icp::metric_map_t map;
        auto                   pc = cloud(5, 0);
        map.layers["raw"]         = pc;
        makeFilter("raw", "7").filter(map);
        const auto* v = pc->getPointsBufferRef_float_field("place");
        ASSERT_(v);
        ASSERT_EQUAL_(v->size(), 5UL);
        for (const float x : *v)
        {
            ASSERT_EQUAL_(x, 7.0f);
        }
        makeFilter("raw", "-1").filter(map);
        for (const float x : *pc->getPointsBufferRef_float_field("place"))
        {
            ASSERT_EQUAL_(x, -1.0f);
        }
    }
    // A formula of variables, realized again when they change:
    {
        mp2p_icp::metric_map_t map;
        auto                   pc   = cloud(3, 0);
        map.layers["raw"]           = pc;
        auto                      f = makeFilter("raw", "place_id + 1");
        mp2p_icp::ParameterSource ps;
        f.attachToParameterSource(ps);
        for (const double id : {2.0, 5.0})
        {
            ps.updateVariables({{"place_id", id}});
            ps.realize();
            f.filter(map);
            for (const float x : *pc->getPointsBufferRef_float_field("place"))
            {
                ASSERT_EQUAL_(x, static_cast<float>(id + 1));
            }
        }
    }
    // Errors: no such layer, a cloud without custom fields, a field of another type:
    {
        mp2p_icp::metric_map_t map;
        ASSERT_(throws(makeFilter("raw", "1"), map));

        auto simple = mrpt::maps::CSimplePointsMap::Create();
        simple->insertPoint(0, 0, 0);
        map.layers["simple"] = simple;
        ASSERT_(throws(makeFilter("simple", "1"), map));

        auto pc = cloud(2, 0);
        ASSERT_(pc->registerField_uint8("place"));
        map.layers["raw"] = pc;
        ASSERT_(throws(makeFilter("raw", "1"), map));
    }
    // A field name is required:
    {
        FilterSetPointCloudField f;
        mrpt::containers::yaml   p;
        p["value"]  = "1";
        bool thrown = false;
        try
        {
            f.initialize(p);
        }
        catch (const std::exception&)
        {
            thrown = true;
        }
        ASSERT_(thrown);
    }
    std::cout << "FilterSetPointCloudField: OK\n";
}

// sm2mm: each keyframe's points are tagged with its stored place (-1: none),
// and the tag is kept in the layer that accumulates the map
void test_sm2mm_place_id()
{
    const std::vector<std::optional<uint32_t>> placeOf = {3, 3, 8, std::nullopt};
    constexpr size_t                           PTS     = 4;
    mrpt::maps::CSimpleMap                     sm;
    for (size_t k = 0; k < placeOf.size(); k++)
    {
        auto obs         = mrpt::obs::CObservationPointCloud::Create();
        obs->sensorLabel = "lidar";
        obs->pointcloud  = cloud(PTS, 0);
        auto sf          = mrpt::obs::CSensoryFrame::Create();
        sf->insert(obs);
        if (placeOf[k])
        {
            KeyframePlace place;
            place.id = *placeOf[k];
            mp2p_icp::set_keyframe_metadata(*sf, KEYFRAME_PLACE_KEY, place.to_yaml());
        }
        auto pose  = mrpt::poses::CPose3DPDFGaussian::Create();
        pose->mean = mrpt::poses::CPose3D::FromXYZYawPitchRoll(10.0 * k, 0, 0, 0, 0, 0);
        sm.insert(pose, sf);
    }

    const auto             pipeline = mrpt::containers::yaml::FromText(R"(
generators:
  - class_name: mp2p_icp_filters::Generator
    params:
      target_layer: raw
filters:
  - class_name: mp2p_icp_filters::FilterSetPointCloudField
    params:
      pointcloud_layer: raw
      field_name: place
      value: place_id
  - class_name: mp2p_icp_filters::FilterByRange
    params:
      input_pointcloud_layer: raw
      output_layer_between: map
      range_min: 0.0
      range_max: 1000.0
      center: [robot_x, robot_y, robot_z]
  - class_name: mp2p_icp_filters::FilterDeleteLayer
    params:
      pointcloud_layer_to_remove: [raw]
)");
    mp2p_icp::metric_map_t mm;
    sm2mm_options_t        opts;
    opts.verbosity = mrpt::system::LVL_WARN;
    simplemap_to_metricmap(sm, mm, pipeline, opts);

    const auto map = mm.layer<mrpt::maps::CPointsMap>("map");
    ASSERT_(map);
    ASSERT_EQUAL_(map->size(), placeOf.size() * PTS);
    const auto* v = map->getPointsBufferRef_float_field("place");
    ASSERT_(v);
    const auto& xs = map->getPointsBufferRef_x();
    for (size_t i = 0; i < map->size(); i++)
    {
        // Keyframes are 10 m apart in x:
        const auto k = static_cast<size_t>(xs[i] / 10.0f + 0.5f);
        ASSERT_LT_(k, placeOf.size());
        const float expected = placeOf[k] ? static_cast<float>(*placeOf[k]) : -1.0f;
        ASSERT_EQUAL_((*v)[i], expected);
    }
    std::cout << "sm2mm place_id: OK\n";
}
}  // namespace

int main()
{
    try
    {
        test_filter();
        test_sm2mm_place_id();
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
