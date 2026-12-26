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
 * @file   test-mp2p_export_tools_fields.cpp
 * @brief  mm2txt, mm2ply and mm2las: --export-fields with fields of all types
 * @date   Dec 26, 2026
 */

#include <mp2p_icp/metricmap.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/system/filesystem.h>
#include <sys/wait.h>

#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>

namespace
{
constexpr int SKIP_RET = 77;  // ctest SKIP_RETURN_CODE

std::string readFile(const std::string& f)
{
    std::ifstream in(f, std::ios::binary);
    ASSERTMSG_(in.is_open(), "Missing file: " + f);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// Runs a tool from the given directory. Returns its exit code:
int run(const std::string& dir, const std::string& tool, const std::string& args)
{
    const std::string cmd =
        "cd \"" + dir + "\" && \"" + tool + "\" " + args + " > stdout.txt 2> stderr.txt";
    std::cout << "Running: " << cmd << std::endl;
    const int status = std::system(cmd.c_str());
    ASSERT_(WIFEXITED(status));
    return WEXITSTATUS(status);
}
}  // namespace

int main()
{
    try
    {
        const std::string mm2txt = MM2TXT_PATH;
        const std::string mm2ply = MM2PLY_PATH;
        const std::string mm2las = MM2LAS_PATH;
        for (const auto& bin : {mm2txt, mm2ply, mm2las})
        {
            if (bin.empty() || !mrpt::system::fileExists(bin))
            {
                std::cout << "Export tools not built: test skipped.\n";
                return SKIP_RET;
            }
        }
        const std::string dir = mrpt::system::getTempFileName() + "_export_tools";
        ASSERT_(mrpt::system::createDirectory(dir));

        auto pc = mrpt::maps::CGenericPointsMap::Create();
        pc->registerField_float("intensity");
        pc->registerField_double("range");
        pc->registerField_uint16("ring");
        pc->registerField_uint8("tag");
        pc->registerField_uint32("id");
        pc->insertPointFast(1.0F, 2.0F, 3.0F);
        pc->insertPointField_float("intensity", 0.5F);
        pc->insertPointField_double("range", 0.25);
        pc->insertPointField_uint16("ring", 65535);
        pc->insertPointField_uint8("tag", 255);
        pc->insertPointField_uint32("id", 4294967295U);

        mp2p_icp::metric_map_t mm;
        mm.layers["raw"] = pc;
        ASSERT_(mm.save_to_file(dir + "/map.mm"));

        const std::string fields = " --export-fields id,tag,ring,range,intensity,x,y,z";

        ASSERT_EQUAL_(run(dir, mm2txt, "map.mm" + fields), 0);
        const auto txt = readFile(dir + "/map_raw.txt");
        ASSERT_EQUAL_(txt.find("id tag ring range intensity x y z\n4294967295 255 65535 "), 0U);

        ASSERT_EQUAL_(run(dir, mm2ply, "-i map.mm -o out" + fields), 0);
        const auto ply = readFile(dir + "/out_raw.ply");
        ASSERT_(ply.find("property uint id\nproperty uchar tag\n") != std::string::npos);
        ASSERT_(ply.find("end_header\n4294967295 255 65535 ") != std::string::npos);

        ASSERT_EQUAL_(run(dir, mm2las, "-i map.mm -o out" + fields), 0);
        const auto las = readFile(dir + "/out_raw.las");
        // The extra bytes of the only point are the end of the file, in the order of the command:
        constexpr size_t EXTRA_BYTES = 4 + 1 + 2 + 8;
        ASSERT_GE_(las.size(), EXTRA_BYTES);
        ASSERT_EQUAL_(las.substr(las.size() - EXTRA_BYTES, 4), "\xff\xff\xff\xff");

        // A field that does not exist is an error, and the message has the names of those that do:
        for (const auto& [tool, input] : {std::pair{mm2txt, "map.mm"}, {mm2ply, "-i map.mm"}})
        {
            ASSERT_(run(dir, tool, std::string(input) + " --export-fields foo") != 0);
            const auto err = readFile(dir + "/stderr.txt");
            for (const auto* name : {"intensity", "range", "ring", "tag", "id"})
            {
                ASSERT_(err.find(std::string(", ") + name) != std::string::npos);
            }
        }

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
