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

#include <mp2p_icp_filters/simplemap_partition.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/math/TBoundingBox.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/system/filesystem.h>

#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <variant>

#include "sm-cli.h"

static int printCommandsInfo(bool showErrorMsg);

namespace
{
// Places stored in the keyframe metadata (e.g. by `sm-cli partition`), if any
void printPlaces(const mrpt::maps::CSimpleMap& sm)
{
    struct PlaceSummary
    {
        mp2p_icp_filters::KeyframePlace place;  // as in its first keyframe
        size_t                          keyframes = 0;
        size_t                          visits    = 0;  // runs of consecutive keyframes
        size_t                          first     = 0;
        size_t                          last      = 0;
    };
    std::map<uint32_t, PlaceSummary> places;
    size_t                           withPlace = 0;
    std::optional<uint32_t>          previous;
    for (size_t k = 0; k < sm.size(); k++)
    {
        const auto& sf = sm.get(k).sf;
        const auto  p  = sf ? mp2p_icp_filters::KeyframePlace::FromKeyframe(*sf) : std::nullopt;
        if (!p)
        {
            previous.reset();
            continue;
        }
        withPlace++;
        auto [it, isNew] = places.try_emplace(p->id);
        auto& summary    = it->second;
        if (isNew)
        {
            summary.place = *p;
            summary.first = k;
        }
        summary.keyframes++;
        summary.last = k;
        if (previous != p->id)
        {
            summary.visits++;
        }
        previous = p->id;
    }

    std::cout << "keyframes_with_place: " << withPlace << "\n";
    if (places.empty())
    {
        return;
    }
    std::cout << "places:\n";
    for (const auto& [id, summary] : places)
    {
        // Flag names as stored in the keyframe metadata:
        std::string flags;
        if (const auto y = summary.place.to_yaml(); y.has("flags"))
        {
            for (const auto& f : y["flags"].asSequence())
            {
                const auto* sc   = std::get_if<mrpt::containers::yaml::scalar_t>(&f.d);
                const auto* name = sc ? std::get_if<std::string>(sc) : nullptr;
                if (name)
                {
                    flags += (flags.empty() ? "" : ", ") + *name;
                }
            }
        }
        std::cout << "  - id: " << id << "\n";
        std::cout << "    keyframes: " << summary.keyframes << "\n";
        std::cout << "    visits: " << summary.visits << "\n";
        std::cout << "    first_keyframe: " << summary.first << "\n";
        std::cout << "    last_keyframe: " << summary.last << "\n";
        std::cout << "    flags: [" << flags << "]\n";
    }
}
}  // namespace

int commandInfo()
{
    const auto& lstCmds = cli->argCmd;
    if (cli->argHelp)
    {
        return printCommandsInfo(false);
    }
    if (lstCmds.size() != 2)
    {
        return printCommandsInfo(true);
    }

    // Take second unlabeled argument:
    const std::string file = lstCmds.at(1);

    const mrpt::maps::CSimpleMap sm = read_input_sm_from_cli(file);

    // estimate path bounding box:
    auto                                   bbox     = mrpt::math::TBoundingBox::PlusMinusInfinity();
    bool                                   hasTwist = false;
    std::optional<mrpt::Clock::time_point> timeMin, timeMax;

    std::map<std::string, std::string> obsTypes;
    std::map<std::string, size_t>      obsCount;

    // First (chronologically oldest, per CSimpleMap's insertion order) keyframe's pose, useful to
    // recover the actual absolute orientation a map was built with (e.g. after IMU-based pitch/roll
    // leveling overrode the initial seed at mapping time):
    std::optional<mrpt::poses::CPose3D> kf0Pose;

    for (const auto& [pose, sf, twist] : sm)
    {
        if (!kf0Pose)
        {
            kf0Pose = pose->getMeanVal();
        }

        if (twist.has_value())
        {
            hasTwist = true;
        }

        const auto p = pose->getMeanVal().asTPose();
        bbox.updateWithPoint(p.translation());

        if (!sf)
        {
            continue;
        }

        for (const auto& o : *sf)
        {
            ASSERT_(o);
            auto t = o->getTimeStamp();
            if (!timeMin || t < *timeMin)
            {
                timeMin = t;
            }
            if (!timeMax || t > *timeMax)
            {
                timeMax = t;
            }

            obsTypes[o->sensorLabel] = o->GetRuntimeClass()->className;
            obsCount[o->sensorLabel]++;
        }
    }

    const auto sizeBytes = mrpt::system::getFileSize(file);

    std::cout << "\n";
    std::cout << "size_bytes:           " << sizeBytes << "\n";
    std::cout << "keyframe_count:       " << sm.size() << "\n";
    std::cout << "kf0_pose_xyzypr_deg:  " << (kf0Pose ? kf0Pose->asString() : "None") << "\n";
    std::cout << "has_twist:            " << (hasTwist ? "true" : "false") << "\n";
    std::cout << "kf_bounding_box_min:  " << bbox.min.asString() << "\n";
    std::cout << "kf_bounding_box_max:  " << bbox.max.asString() << "\n";
    std::cout << "kf_bounding_box_span: " << (bbox.max - bbox.min).asString() << "\n";
    std::cout << "timestamp_first_utc:  "
              << (timeMin ? mrpt::system::dateTimeToString(*timeMin) : "None") << "\n";
    std::cout << "timestamp_last_utc:   "
              << (timeMax ? mrpt::system::dateTimeToString(*timeMax) : "None") << "\n";
    std::cout << "timestamp_span:       "
              << ((timeMin && timeMax) ? mrpt::system::formatTimeInterval(
                                             mrpt::system::timeDifference(*timeMax, *timeMin))
                                       : "None")
              << "\n";
    std::cout << "observations:\n";

    for (const auto& [label, type] : obsTypes)
    {
        std::cout << "  - label: '" << label << "'\n";
        std::cout << "    class: '" << type << "'\n";
        std::cout << "    count: " << obsCount[label] << "\n";
    }

    printPlaces(sm);

    return 0;
}

int printCommandsInfo(bool showErrorMsg)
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

    sm-cli info <filename.simplemap>  Loads and analyze the given map

Besides keyframe and observation stats, it lists the places stored in the
keyframes (by `sm-cli partition`, or by a live partition while mapping), if any.

)XXX");

    return showErrorMsg ? 1 : 0;
}
