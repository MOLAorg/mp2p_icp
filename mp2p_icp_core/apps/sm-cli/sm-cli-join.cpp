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

#include <mp2p_icp/keyframe_metadata.h>
#include <mp2p_icp_filters/simplemap_partition.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimpleMap.h>

#include <algorithm>
#include <iostream>
#include <limits>

#include "sm-cli.h"

static int printCommandsJoin(bool showErrorMsg);

int commandJoin()
{
    const auto& lstCmds = cli->argCmd;
    if (cli->argHelp)
    {
        return printCommandsJoin(false);
    }
    if (lstCmds.size() < 2 || cli->opt_output->count() == 0)
    {
        return printCommandsJoin(true);
    }

    // Take second unlabeled argument:
    mrpt::maps::CSimpleMap outSM;

    // Place ids (keyframe metadata) of each map follow those of the previous
    // ones, so places of different maps stay apart:
    uint64_t nextPlaceId = 0;
    bool     warnedNewer = false;
    for (size_t i = 1; i < lstCmds.size(); i++)
    {
        const std::string      file   = lstCmds.at(i);
        mrpt::maps::CSimpleMap sm     = read_input_sm_from_cli(file);
        const uint64_t         offset = nextPlaceId;

        for (size_t k = 0; k < sm.size(); k++)
        {
            auto kf = sm.get(k);
            // The version first: a newer format may lay out its place differently
            const auto md    = kf.sf ? mp2p_icp::get_keyframe_metadata(*kf.sf) : std::nullopt;
            const bool newer = md && mp2p_icp::keyframe_metadata_version(*md) >
                                         mp2p_icp::KEYFRAME_METADATA_VERSION;
            const auto place =
                (md && !newer) ? mp2p_icp_filters::KeyframePlace::FromMetadata(*md) : std::nullopt;
            if (newer && md->has(mp2p_icp_filters::KEYFRAME_PLACE_KEY))
            {
                // A newer format: its place is not ours to renumber
                if (!warnedNewer)
                {
                    std::cout << "Warning: '" << file
                              << "' has keyframe metadata of a newer format version: its place ids "
                                 "are kept as they are (they may clash with other maps)\n";
                    warnedNewer = true;
                }
            }
            else if (place)
            {
                const uint64_t id = place->id + offset;
                ASSERTMSG_(
                    id <= std::numeric_limits<uint32_t>::max(),
                    "Place ids of '" + file + "' do not fit after those of the previous maps");
                nextPlaceId = std::max<uint64_t>(nextPlaceId, id + 1);
                if (offset > 0)
                {
                    // Only the id changes: other fields of the entry are kept
                    auto entry =
                        mrpt::containers::yaml((*md)[mp2p_icp_filters::KEYFRAME_PLACE_KEY]);
                    entry["id"] = id;
                    auto sf     = std::make_shared<mrpt::obs::CSensoryFrame>(*kf.sf);
                    mp2p_icp::set_keyframe_metadata(
                        *sf, mp2p_icp_filters::KEYFRAME_PLACE_KEY, entry);
                    kf.sf = sf;
                }
            }
            outSM.insert(kf);
        }
        if (offset > 0 && nextPlaceId > offset)
        {
            std::cout << "Place ids of '" << file << "' moved by " << offset << "\n";
        }
    }

    const auto outFil = cli->arg_output;

    std::cout << "Writing merged simplemap with " << outSM.size() << " keyframes to '" << outFil
              << "'" << std::endl;

    const bool saveOk = outSM.saveToFile(outFil);
    ASSERTMSG_(saveOk, "Error writing output file");

    return 0;
}

int printCommandsJoin(bool showErrorMsg)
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

    sm-cli join <filename_1> [<filename_2> ...] --output <MERGED.simplemap>

Keyframes keep their metadata. The place ids stored in it (`sm-cli partition`)
are renumbered: those of each map follow the largest one of the maps before
it, so places of different maps never share an id.

)XXX");

    return showErrorMsg ? 1 : 0;
}
