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
 * @file   test-mp2p_sm_cli_join.cpp
 * @brief  sm-cli join: place ids of later maps move; newer-format metadata is kept as is
 */

#include <mp2p_icp/keyframe_metadata.h>
#include <mp2p_icp_filters/simplemap_partition.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/system/filesystem.h>
#include <sys/wait.h>

#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

namespace
{
constexpr int SKIP_RET = 77;  // ctest SKIP_RETURN_CODE

// A simplemap whose keyframes have these metadata texts
void writeSimplemap(const std::string& f, const std::vector<std::string>& texts)
{
    mrpt::maps::CSimpleMap sm;
    double                 t = 1000.0;
    for (const auto& text : texts)
    {
        auto c         = mrpt::obs::CObservationComment::Create();
        c->timestamp   = mrpt::Clock::fromDouble(t);
        c->sensorLabel = mp2p_icp::KEYFRAME_METADATA_LABEL;
        c->text        = text;
        auto sf        = mrpt::obs::CSensoryFrame::Create();
        sf->insert(c);
        auto pose = mrpt::poses::CPose3DPDFGaussian::Create();
        pose->mean.x(t - 1000.0);
        sm.insert(pose, sf);
        t += 1.0;
    }
    ASSERT_(sm.saveToFile(f));
}

std::string readFile(const std::string& f)
{
    std::ifstream in(f);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

std::string place(int id) { return "place:\n  id: " + std::to_string(id) + "\n"; }
}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        const std::string bin = SM_CLI_PATH;
        if (bin.empty() || !mrpt::system::fileExists(bin))
        {
            std::cout << "sm-cli not built: test skipped.\n";
            return SKIP_RET;
        }
        const std::string dir = mrpt::system::getTempFileName() + "_sm_cli_join";
        ASSERT_(mrpt::system::createDirectory(dir));

        // A newer format whose place has another layout: kept as it is
        const std::string newer = "version: 2\nplace:\n  - 7\n  - 8\n";
        writeSimplemap(dir + "/a.simplemap", {place(0), place(1)});
        writeSimplemap(dir + "/b.simplemap", {newer, "version: 2\n"});
        writeSimplemap(dir + "/c.simplemap", {place(0), "other: 1\n"});

        const std::string out = dir + "/out.simplemap";
        const std::string log = dir + "/stdout.txt";
        const std::string cmd = std::string("\"") + bin + "\" join " + dir + "/a.simplemap " + dir +
                                "/b.simplemap " + dir + "/c.simplemap -o " + out + " > " + log;
        std::cout << "Running: " << cmd << std::endl;
        const int status = std::system(cmd.c_str());
        ASSERT_(WIFEXITED(status) && WEXITSTATUS(status) == 0);
        ASSERTMSG_(
            readFile(log).find("newer format version") != std::string::npos,
            "expected a warning about the newer format version");

        mrpt::maps::CSimpleMap sm;
        ASSERT_(sm.loadFromFile(out));
        ASSERT_EQUAL_(sm.size(), 6U);
        const auto placeId = [&](size_t k)
        {
            const auto p = mp2p_icp_filters::KeyframePlace::FromKeyframe(*sm.get(k).sf);
            ASSERT_(p);
            return p->id;
        };
        ASSERT_EQUAL_(placeId(0), 0U);
        ASSERT_EQUAL_(placeId(1), 1U);
        ASSERT_EQUAL_(mp2p_icp::find_keyframe_metadata_obs(*sm.get(2).sf)->text, newer);
        ASSERT_EQUAL_(mp2p_icp::find_keyframe_metadata_obs(*sm.get(3).sf)->text, "version: 2\n");
        ASSERT_EQUAL_(placeId(4), 2U);  // after those of the first map
        ASSERT_EQUAL_(mp2p_icp::find_keyframe_metadata_obs(*sm.get(5).sf)->text, "other: 1\n");

        mrpt::system::deleteFilesInDirectory(dir, true);
        std::cout << "All tests passed.\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
