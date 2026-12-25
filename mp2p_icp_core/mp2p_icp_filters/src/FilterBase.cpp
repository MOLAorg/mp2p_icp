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
 * @file   FilterBase.cpp
 * @brief  Base virtual class for point cloud filters
 * @author Jose Luis Blanco Claraco
 * @date   Jun 10, 2019
 */

#include <mp2p_icp/load_plugin.h>
#include <mp2p_icp/yaml_variables.h>
#include <mp2p_icp_filters/FilterBase.h>
#include <mrpt/system/CTimeLogger.h>

#include <algorithm>
#include <optional>
#include <vector>

#if defined(MP2P_HAS_TBB)
#include <tbb/parallel_for.h>
#endif

IMPLEMENTS_VIRTUAL_MRPT_OBJECT(FilterBase, mrpt::rtti::CObject, mp2p_icp_filters)

using namespace mp2p_icp_filters;

FilterBase::FilterBase() : mrpt::system::COutputLogger("FilterBase") {}

FilterBase::~FilterBase() = default;

void FilterBase::initialize(const mrpt::containers::yaml& cfg_block)
{
    initialize_filter(cfg_block);

    // Load custom user-provided name for this filter:
    MCP_LOAD_OPT(cfg_block, name);

    if (!name.empty())
    {
        mrpt::system::COutputLogger::setLoggerName(name);
    }

    MCP_LOAD_OPT(cfg_block, parallel_branch);

    // Load the optional enabled flag (default: true).
    // Accepts bool literals (true/false) and string "0"/"1" so that
    // mola_yaml ${ENV_VAR|1} expansions work transparently.
    if (cfg_block.has("enabled"))
    {
        const auto& ev = cfg_block["enabled"];
        if (ev.isScalar())
        {
            const std::string vs = ev.as<std::string>();
            if (vs == "0" || vs == "false" || vs == "False" || vs == "FALSE")
            {
                enabled = false;
            }
            else
            {
                enabled = true;
            }
        }
        else
        {
            enabled = ev.as<bool>();
        }
    }
}

namespace
{
void run_filter(
    const FilterBase& f, mp2p_icp::metric_map_t& inOut,
    const mrpt::optional_ref<mrpt::system::CTimeLogger>& profiler)
{
    // Optional profiler:
    std::optional<mrpt::system::CTimeLoggerEntry> tle;
    if (profiler)
    {
        tle.emplace(*profiler, f.name.empty() ? f.GetRuntimeClass()->className : f.name.c_str());
    }

    f.filter(inOut);
}

/** The filters of one branch, and the map they work on. */
struct Branch
{
    std::string                    name;
    std::vector<const FilterBase*> filters;
    mp2p_icp::metric_map_t         map;
};

void run_branches(
    std::vector<Branch>& branches, mp2p_icp::metric_map_t& inOut,
    const mrpt::optional_ref<mrpt::system::CTimeLogger>& profiler)
{
    if (branches.empty())
    {
        return;
    }

    // Each branch has its own list of layers, so they can add new ones at once. The layers
    // themselves are shared, not copied:
    for (auto& b : branches)
    {
        b.map.layers = inOut.layers;
    }

    const auto runBranch = [&](size_t i)
    {
        for (const auto* f : branches[i].filters)
        {
            run_filter(*f, branches[i].map, profiler);
        }
    };

#if defined(MP2P_HAS_TBB)
    tbb::parallel_for(size_t{0}, branches.size(), runBranch);
#else
    for (size_t i = 0; i < branches.size(); i++)
    {
        runBranch(i);
    }
#endif

    // Gather the new layers:
    const auto before = inOut.layers;
    for (const auto& b : branches)
    {
        for (const auto& [name, layer] : b.map.layers)
        {
            const auto it = before.find(name);
            if (it == before.end() || it->second != layer)
            {
                inOut.layers[name] = layer;
            }
        }
    }
    branches.clear();
}
}  // namespace

void mp2p_icp_filters::apply_filter_pipeline(
    const FilterPipeline& filters, mp2p_icp::metric_map_t& inOut,
    const mrpt::optional_ref<mrpt::system::CTimeLogger>& profiler)
{
    std::vector<Branch> branches;

    for (const auto& f : filters)
    {
        ASSERT_(f.get() != nullptr);

        if (!f->enabled)
        {
            continue;
        }

        if (f->parallel_branch.empty())
        {
            run_branches(branches, inOut, profiler);
            run_filter(*f, inOut, profiler);
            continue;
        }

        auto it = std::find_if(
            branches.begin(), branches.end(),
            [&](const Branch& b) { return b.name == f->parallel_branch; });
        if (it == branches.end())
        {
            it       = branches.emplace(branches.end());
            it->name = f->parallel_branch;
        }
        it->filters.push_back(f.get());
    }
    run_branches(branches, inOut, profiler);
}

FilterPipeline mp2p_icp_filters::filter_pipeline_from_yaml(
    const mrpt::containers::yaml& c, const mrpt::system::VerbosityLevel& vLevel)
{
    if (c.isNullNode())
    {
        return {};
    }

    ASSERT_(c.isSequence());

    FilterPipeline filters;

    for (const auto& entry : c.asSequence())
    {
        const mrpt::containers::yaml e(entry);

        // optional plugin module?
        if (e.has("plugin"))
        {
            const auto moduleToLoad = e["plugin"].as<std::string>();
            mp2p_icp::load_plugin(moduleToLoad);
        }

        const auto sClass = e["class_name"].as<std::string>();
        auto       o      = mrpt::rtti::classFactory(sClass);
        ASSERTMSG_(
            o,
            mrpt::format("Cannot create object of class `%s`, is it registered?", sClass.c_str()));

        auto f = std::dynamic_pointer_cast<FilterBase>(o);
        ASSERTMSG_(
            f, mrpt::format("`%s` class seems not to be derived from FilterBase", sClass.c_str()));

        f->setMinLoggingLevel(vLevel);

        f->initialize(e["params"]);
        filters.push_back(f);
    }

    return filters;
}

FilterPipeline mp2p_icp_filters::filter_pipeline_from_yaml_file(
    const std::string& filename, const mrpt::system::VerbosityLevel& vLevel)
{
    const auto yamlContent = mp2p_icp::load_yaml_file(filename);

    ASSERT_(yamlContent.has("filters") && yamlContent["filters"].isSequence());

    return filter_pipeline_from_yaml(yamlContent["filters"], vLevel);
}
