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
 * @file   sm-cli-partition.cpp
 * @brief  Splits a simplemap into submaps of keyframes that observe the same place.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 27, 2026
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp/yaml_variables.h>
#include <mp2p_icp_filters/simplemap_partition.h>
#include <mp2p_icp_filters/sm2mm.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/img/color_maps.h>
#include <mrpt/io/lazy_load_path.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/system/filesystem.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <unordered_set>

#include "sm-cli.h"

namespace
{
int printCommandsPartition(bool showErrorMsg);

// One color per place, the same palette as the live place view in MOLA: golden-ratio
// steps in hue, so consecutive ids look different; unclear places are pale.
mrpt::img::TColor placeColor(uint32_t id, bool unclear)
{
    constexpr double GOLDEN = 0.61803398874989484820;
    const double     h      = std::fmod(0.11 + GOLDEN * static_cast<double>(id), 1.0);
    const double     s      = unclear ? 0.18 : (id % 2 == 0 ? 0.80 : 0.60);
    const double     v      = unclear ? 0.80 : (id % 3 == 0 ? 0.95 : 0.80);
    return mrpt::img::hsv2rgb(static_cast<float>(h), static_cast<float>(s), static_cast<float>(v))
        .asTColor();
}

// Keyframe points with the place id of their submap as the "submap" field and
// its color, one point per 0.2 m voxel (the first one seen)
void writeColoredMap(
    const mrpt::maps::CSimpleMap& sm, const mrpt::containers::yaml& pipeline,
    const mp2p_icp_filters::SimplemapPartition& part, const std::string& file)
{
    constexpr double voxel = 0.2;
    using mrpt::maps::CPointsMap;
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    pc->registerField_float("submap");
    pc->registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Ru8);
    pc->registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Gu8);
    pc->registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Bu8);
    std::unordered_set<uint64_t> seen;
    for (size_t k = 0; k < sm.size(); k++)
    {
        mp2p_icp_filters::sm2mm_options_t opts;
        opts.verbosity   = mrpt::system::LVL_WARN;
        opts.start_index = k;
        opts.end_index   = k;
        mp2p_icp::metric_map_t mm;
        mp2p_icp_filters::simplemap_to_metricmap(sm, mm, pipeline, opts);
        const uint32_t s  = part.keyframe_submap[k];
        const uint32_t id = part.submap_ids.empty() ? s : part.submap_ids[s];
        const bool     unclear =
            s < part.submap_flags.size() &&
            (part.submap_flags[s] & mp2p_icp_filters::SimplemapPartition::SUBMAP_UNCLEAR);
        const auto color = placeColor(id, unclear);
        for (const auto& [name, layer] : mm.layers)
        {
            const auto* src = mp2p_icp::MapToPointsMap(*layer);
            if (!src)
            {
                continue;
            }
            const auto& xs = src->getPointsBufferRef_x();
            const auto& ys = src->getPointsBufferRef_y();
            const auto& zs = src->getPointsBufferRef_z();
            for (size_t i = 0; i < src->size(); i++)
            {
                const auto ix  = static_cast<int64_t>(std::floor(xs[i] / voxel)) & 0x1FFFFF;
                const auto iy  = static_cast<int64_t>(std::floor(ys[i] / voxel)) & 0x1FFFFF;
                const auto iz  = static_cast<int64_t>(std::floor(zs[i] / voxel)) & 0x1FFFFF;
                const auto key = (static_cast<uint64_t>(ix) << 42) |
                                 (static_cast<uint64_t>(iy) << 21) | static_cast<uint64_t>(iz);
                if (seen.insert(key).second)
                {
                    pc->insertPointFast(xs[i], ys[i], zs[i]);
                    pc->insertPointField_float("submap", static_cast<float>(id));
                    pc->insertPointField_uint8(CPointsMap::POINT_FIELD_COLOR_Ru8, color.R);
                    pc->insertPointField_uint8(CPointsMap::POINT_FIELD_COLOR_Gu8, color.G);
                    pc->insertPointField_uint8(CPointsMap::POINT_FIELD_COLOR_Bu8, color.B);
                }
            }
        }
    }
    pc->mark_as_modified();
    mp2p_icp::metric_map_t out;
    out.layers["submaps"] = pc;
    ASSERTMSG_(out.save_to_file(file), "Error writing --output-colored-map: " + file);
    std::cout << "Map of submaps (" << pc->size() << " points) written to: '" << file << "'\n";
}

// Each keyframe keeps its place in its metadata, under "place"
void writePlaces(
    mrpt::maps::CSimpleMap& sm, const mp2p_icp_filters::SimplemapPartitionParams& p,
    const mp2p_icp_filters::SimplemapPartition& part, const std::string& inFile,
    const std::string& outFile)
{
    mp2p_icp_filters::write_keyframe_places(sm, part, mp2p_icp_filters::partition_params_hash(p));
    ASSERTMSG_(sm.saveToFile(outFile), "Error writing the output simple-map: " + outFile);
    std::cout << "Simple-map with the place of each keyframe written to: '" << outFile << "'\n";
    if (const auto inImages = mrpt::system::fileNameChangeExtension(inFile, "") + "_Images";
        mrpt::system::directoryExists(inImages))
    {
        std::cout << "Note: its keyframes refer to files in '" << inImages
                  << "', which are not copied: link or copy that directory as '"
                  << mrpt::system::fileNameChangeExtension(outFile, "") + "_Images"
                  << "' to load them from the output.\n";
    }
}

}  // namespace

mp2p_icp_filters::SimplemapPartitionParams partitionParamsFromCli()
{
    mp2p_icp_filters::SimplemapPartitionParams p;
    p.sample_distance            = cli->arg_sample_distance;
    p.sample_angle_deg           = cli->arg_sample_angle_deg;
    p.decimation_voxel           = cli->arg_overlap_decimation;
    p.signature.voxel_size       = cli->arg_overlap_voxel;
    p.signature.max_range        = cli->arg_overlap_max_range;
    p.partition.max_ncut         = cli->arg_max_ncut;
    p.partition.max_cut_contrast = cli->arg_max_cut_contrast;
    p.partition.min_part_size    = cli->arg_min_submap_nodes;
    if (!cli->arg_pipeline.empty())
    {
        ASSERT_FILE_EXISTS_(cli->arg_pipeline);
        p.pipeline = mp2p_icp::load_yaml_file(cli->arg_pipeline);
    }
    return p;
}

int commandPartition()
{
    const auto& lstCmds = cli->argCmd;
    if (cli->argHelp)
    {
        return printCommandsPartition(false);
    }
    // With --from-places, the places stored in the input are read: no output simple-map
    const bool fromPlaces = cli->arg_from_places;
    if (lstCmds.size() != (fromPlaces ? 2U : 3U))
    {
        return printCommandsPartition(true);
    }

    const std::string inFile  = lstCmds.at(1);
    const std::string outFile = fromPlaces ? std::string() : lstCmds.at(2);

    // Checked before the map is loaded: no output may overwrite the input or another output
    {
        const std::string& mapOut = cli->arg_output_colored_map;
        ASSERTMSG_(
            fromPlaces || !same_file(outFile, inFile),
            "The output simple-map must not be the input one");
        ASSERTMSG_(
            mapOut.empty() ||
                (!same_file(mapOut, inFile) && (fromPlaces || !same_file(mapOut, outFile))),
            "--output-colored-map must not be the input nor the output simple-map");
    }

    mrpt::maps::CSimpleMap sm = read_input_sm_from_cli(inFile);
    ASSERT_(!sm.empty());

    // Same lazy-load base directory convention as sm2mm:
    if (const auto lazyBaseDir = mrpt::system::fileNameChangeExtension(inFile, "") + "_Images";
        mrpt::system::directoryExists(lazyBaseDir))
    {
        mrpt::io::setLazyLoadPathBase(lazyBaseDir);
        std::cout << "Using lazy-load base dir: " << lazyBaseDir << std::endl;
    }

    const auto p = partitionParamsFromCli();

    mp2p_icp_filters::SimplemapPartitionStats stats;
    const auto part = fromPlaces ? mp2p_icp_filters::simplemap_partition_from_places(sm, p, &stats)
                                 : mp2p_icp_filters::partition_simplemap(sm, p, &stats);

    const auto groups = part.submap_keyframes();
    std::cout << mrpt::format(
        "Keyframes: %zu, nodes: %zu, node edges: %zu, submaps: %zu\n", part.keyframe_count(),
        part.node_keyframe.size(), part.node_edges.size(), groups.size());
    std::cout << mrpt::format(
        "Time: nodes %.2f s, other keyframes %.2f s, partition %.2f s (%zu node voxels)\n",
        stats.nodes_seconds, stats.keyframes_seconds, stats.partition_seconds,
        stats.signature_voxels);
    if (stats.unconverged_eigen_solves > 0)
    {
        std::cout << mrpt::format(
            "Warning: %zu Fiedler vector solves did not converge; their cuts were taken along "
            "the best vector found.\n",
            stats.unconverged_eigen_solves);
    }
    for (size_t s = 0; s < groups.size(); s++)
    {
        const auto& g = groups[s];
        // Visits: maximal runs of consecutive keyframes
        size_t visits = 0;
        for (size_t i = 0; i < g.size(); i++)
        {
            visits += (i == 0 || g[i] != g[i - 1] + 1) ? 1 : 0;
        }
        const uint32_t flags   = s < part.submap_flags.size() ? part.submap_flags[s] : 0U;
        const bool     unclear = flags & mp2p_icp_filters::SimplemapPartition::SUBMAP_UNCLEAR;
        const bool     closed  = flags & mp2p_icp_filters::SimplemapPartition::SUBMAP_CLOSED;
        const auto     place   = s < part.submap_ids.size()
                                     ? mrpt::format(" (place %u)", part.submap_ids[s])
                                     : std::string();
        std::cout << mrpt::format(
            "Submap %zu%s: %zu keyframes in %zu visits, first %zu, last %zu%s%s\n", s,
            place.c_str(), g.size(), visits, g.empty() ? 0UL : g.front(),
            g.empty() ? 0UL : g.back(), unclear ? " (unclear: no clear boundary inside)" : "",
            closed ? " (closed)" : "");
    }

    if (!fromPlaces)
    {
        writePlaces(sm, p, part, inFile, outFile);
    }

    if (!cli->arg_output_colored_map.empty())
    {
        const auto pipeline =
            p.pipeline.empty() ? mp2p_icp_filters::decimated_keyframes_pipeline(0.2) : p.pipeline;
        writeColoredMap(sm, pipeline, part, cli->arg_output_colored_map);
    }
    return 0;
}

namespace
{
int printCommandsPartition(bool showErrorMsg)
{
    if (showErrorMsg)
    {
        setConsoleErrorColor();
        std::cerr << "Error: missing or unknown subcommand.\n";
        setConsoleNormalColor();
    }

    fprintf(
        stderr,
        R"XXX(Usage:

    sm-cli partition <input.simplemap> <output.simplemap>
    sm-cli partition <input.simplemap> --from-places
        [--pipeline <sm2mm-pipeline.yaml>]  # keyframes to points (default: built-in)
        [--sample-distance 2.0]             # distance between graph nodes [m]
        [--sample-angle-deg 30]             # rotation between graph nodes [deg]
        [--overlap-voxel 0.5]               # voxel size of the shared content [m]
        [--overlap-max-range 0]             # ignore points farther than this [m] (0: all)
        [--overlap-decimation 0.1]          # decimation of each keyframe first [m]
        [--max-ncut 0.2]                    # split only below this normalized cut
        [--max-cut-contrast 0]              # split only at clear cuts (0: no test)
        [--min-submap-nodes 5]              # fewest nodes on each side of a split
        [--output-colored-map <out.mm>]     # points with their place id and color

Splits the keyframes into submaps that observe the same place, whenever they
were visited: keyframes are sampled (graph nodes), each one is turned into
voxels in the map frame, tagged with the side of the surface seen from its
sensor (sensorPose; see the docs) and with whether they are above
or below it, and two nodes are as similar as the voxels they share (Jaccard). The
graph is split by recursive normalized cuts. Every keyframe joins the submap
of its most similar node. Poses are used as they are: no registration.

With --max-cut-contrast, a split must also be clear: no edge of the graph across
it may be stronger than that fraction of what a node typically shares with its
most similar neighbor (pairs below the minimum similarity are not edges, and
disconnected parts are always split). A walk in the open has low cuts anywhere
but no clear one; such submaps are kept whole and flagged as unclear.

The output is the same simple-map, with the place of each keyframe in its
metadata (the "place" entry of the keyframe metadata comment: the submap id,
its flags, and a hash of the graph options). Other metadata is kept. It is read by
`sm-cli level-walls --by-submap`. Files the keyframes refer to (in
<input>_Images/) are not copied: link or copy them as <output>_Images/.

With --from-places, the places already stored in the input (by this command or
by a live partition, e.g. in a mapper) are listed instead of cutting again, and
no simple-map is written. With --output-colored-map, they are drawn too.

The colored map has the points of the keyframes (0.2 m voxels), each one with
its place id as the 'submap' field and one RGB color per place.

)XXX");

    return showErrorMsg ? 1 : 0;
}
}  // namespace
