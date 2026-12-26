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
 * @file   test-mp2p_Filter_parallel_branches.cpp
 * @brief  Filter pipelines with `parallel_branch`: same output as without it,
 *         and an error for what a branch is not allowed to do.
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mp2p_icp_filters/FilterBase.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/random/RandomGenerators.h>

#include <functional>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace
{
using mp2p_icp::metric_map_t;

// Two chains of filters from the same layer, mixed in the list, and one more
// filter that needs the output of both. %1 and %2 are the branch of each chain.
constexpr const char* PIPELINE = R"yaml(
- class_name: mp2p_icp_filters::FilterDecimateVoxels
  params:
    input_pointcloud_layer: raw
    output_pointcloud_layer: b1
    voxel_filter_resolution: 0.25
    decimate_method: DecimateMethod::ClosestToAverage
    %2
- class_name: mp2p_icp_filters::FilterDecimateAdaptive
  params:
    input_pointcloud_layer: raw
    output_pointcloud_layer: a1
    voxel_size: 0.15
    desired_output_point_count: 5000
    decimate_method: DecimateMethod::FirstPoint
    %1
- class_name: mp2p_icp_filters::FilterDecimateVoxels
  params:
    input_pointcloud_layer: b1
    output_pointcloud_layer: b2
    voxel_filter_resolution: 1.0
    decimate_method: DecimateMethod::ClosestToAverage
    %2
- class_name: mp2p_icp_filters::FilterDecimateAdaptive
  params:
    input_pointcloud_layer: a1
    output_pointcloud_layer: a2
    voxel_size: 0.30
    desired_output_point_count: 1000
    decimate_method: DecimateMethod::FirstPoint
    %1
- class_name: mp2p_icp_filters::FilterMerge
  params:
    input_pointcloud_layer: a2
    target_layer: b2
    input_layer_in_local_coordinates: false
)yaml";

mp2p_icp_filters::FilterPipeline makePipeline(bool withBranches)
{
    std::string s = PIPELINE;
    for (const auto& [key, name] : {std::pair("%1", "points"), std::pair("%2", "cells")})
    {
        const std::string value =
            withBranches ? "parallel_branch: \"" + std::string(name) + "\"" : std::string();
        for (auto pos = s.find(key); pos != std::string::npos; pos = s.find(key))
        {
            s.replace(pos, 2, value);
        }
    }
    std::istringstream     iss(s);
    mrpt::containers::yaml y;
    y.loadFromStream(iss);
    return mp2p_icp_filters::filter_pipeline_from_yaml(y);
}

metric_map_t makeMap()
{
    auto& rng = mrpt::random::getRandomGenerator();
    rng.randomize(1234);

    auto pts = mrpt::maps::CGenericPointsMap::Create();
    for (int i = 0; i < 30000; i++)
    {
        pts->insertPoint(
            rng.drawUniform<float>(-8.0f, 8.0f), rng.drawUniform<float>(-8.0f, 8.0f),
            rng.drawUniform<float>(-1.0f, 1.0f));
    }
    metric_map_t m;
    m.layers["raw"] = pts;
    return m;
}

void assertSame(const metric_map_t& a, const metric_map_t& b)
{
    ASSERT_EQUAL_(a.layers.size(), b.layers.size());
    for (const auto& [name, layer] : a.layers)
    {
        const auto pa = a.point_layer(name);
        const auto pb = b.point_layer(name);
        ASSERT_EQUAL_(pa->size(), pb->size());
        ASSERT_GT_(pa->size(), 0U);
        for (std::size_t i = 0; i < pa->size(); i++)
        {
            mrpt::math::TPoint3Df p;
            mrpt::math::TPoint3Df q;
            pa->getPointFast(i, p.x, p.y, p.z);
            pb->getPointFast(i, q.x, q.y, q.z);
            ASSERT_(p.x == q.x && p.y == q.y && p.z == q.z);
        }
    }
}

void test_same_output()
{
    auto reference = makeMap();
    mp2p_icp_filters::apply_filter_pipeline(makePipeline(false), reference);
    ASSERT_EQUAL_(reference.layers.size(), 5U);

    // The same filter objects for all the repetitions, as in odometry:
    const auto pipeline = makePipeline(true);
    ASSERT_EQUAL_(pipeline.at(0)->parallel_branch, "cells");
    ASSERT_EQUAL_(pipeline.at(1)->parallel_branch, "points");
    ASSERT_(pipeline.at(4)->parallel_branch.empty());

    mrpt::system::CTimeLogger profiler;
    for (int rep = 0; rep < 30; rep++)
    {
        auto m = makeMap();
        mp2p_icp_filters::apply_filter_pipeline(pipeline, m, profiler);
        assertSame(reference, m);
    }
    profiler.clear(true);
    std::cout << "[OK ] same output\n";
}

/** A filter made of a function */
class FunctionFilter : public mp2p_icp_filters::FilterBase
{
   public:
    FunctionFilter(const std::string& branch, std::function<void(metric_map_t&)> f)
        : function_(std::move(f))
    {
        parallel_branch = branch;
    }

    void filter(metric_map_t& inOut) const override { function_(inOut); }

    [[nodiscard]] mrpt::rtti::CObject* clone() const override { return new FunctionFilter(*this); }

   protected:
    void initialize_filter(const mrpt::containers::yaml&) override {}

   private:
    std::function<void(metric_map_t&)> function_;
};

using Function = std::function<void(metric_map_t&)>;

/** Runs one function per branch, in branches "0", "1"... */
metric_map_t runBranches(const std::vector<Function>& functions)
{
    mp2p_icp_filters::FilterPipeline pipeline;
    for (std::size_t i = 0; i < functions.size(); i++)
    {
        pipeline.push_back(std::make_shared<FunctionFilter>(std::to_string(i), functions[i]));
    }
    auto m = makeMap();
    mp2p_icp_filters::apply_filter_pipeline(pipeline, m);
    return m;
}

void test_layers_of_branches()
{
    const Function create = [](metric_map_t& m)
    {
        ASSERT_EQUAL_(m.layers.count("other"), 0U);
        m.layers["mine"] = mrpt::maps::CGenericPointsMap::Create();
    };
    const Function createOther = [](metric_map_t& m)
    {
        ASSERT_EQUAL_(m.layers.count("mine"), 0U);
        m.layers["other"] = mrpt::maps::CGenericPointsMap::Create();
    };
    // Creating a temporary layer and removing it is fine:
    const Function temporary = [](metric_map_t& m)
    {
        m.layers["tmp"] = mrpt::maps::CGenericPointsMap::Create();
        m.layers.erase("tmp");
    };
    // And so is putting a new object in the place of a layer, if it is the only branch to do so:
    const Function replace = [](metric_map_t& m)
    { m.layers["raw"] = mrpt::maps::CGenericPointsMap::Create(); };

    const auto m = runBranches({create, createOther, temporary, replace});
    ASSERT_EQUAL_(m.layers.size(), 3U);
    ASSERT_EQUAL_(m.point_layer("raw")->size(), 0U);
    std::cout << "[OK ] layers of the branches\n";
}

void expectError(
    const std::string& name, const std::vector<Function>& functions, const std::string& message)
{
    std::string error;
    try
    {
        runBranches(functions);
    }
    catch (const std::exception& e)
    {
        error = e.what();
    }
    ASSERTMSG_(error.find(message) != std::string::npos, name + ": unexpected error: " + error);
    std::cout << "[OK ] error: " << name << "\n";
}

void test_errors()
{
    const Function nothing = [](metric_map_t&) {};
    const Function create  = [](metric_map_t& m)
    { m.layers["same"] = mrpt::maps::CGenericPointsMap::Create(); };
    const Function replace = [](metric_map_t& m)
    { m.layers["raw"] = mrpt::maps::CGenericPointsMap::Create(); };

    expectError(
        "layer removed", {nothing, [](metric_map_t& m) { m.layers.erase("raw"); }},
        "removed the layer 'raw'");
    expectError(
        "planes added", {[](metric_map_t& m) { m.planes.emplace_back(); }, nothing},
        "changed the lines or planes");
    expectError(
        "lines added", {[](metric_map_t& m) { m.lines.emplace_back(); }, nothing},
        "changed the lines or planes");
    expectError("same layer twice", {create, create}, "create the same layer: 'same'");
    expectError("same layer replaced twice", {replace, replace}, "create the same layer: 'raw'");
    expectError(
        "exception in a filter",
        {nothing, [](metric_map_t&) { throw std::runtime_error("from the filter"); }},
        "from the filter");
}
}  // namespace

int main()
{
    try
    {
        test_same_output();
        test_layers_of_branches();
        test_errors();
        std::cout << "Test successful.\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
