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
 * @file   test-mp2p_point_cloud_export.cpp
 * @brief  The TXT, PLY and LAS files have the per-point fields of all types, with exact values
 * @date   Dec 26, 2026
 */

#include <mp2p_icp/point_cloud_export.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/system/filesystem.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>

namespace
{
constexpr size_t NUM_POINTS = 5;

float    intensityOf(size_t i) { return 0.5F + static_cast<float>(i); }
double   rangeOf(size_t i) { return 1e6 + 1e-6 * static_cast<double>(i); }
uint16_t ringOf(size_t i) { return static_cast<uint16_t>(65535 - i); }
uint8_t  tagOf(size_t i) { return static_cast<uint8_t>(255 - i); }
// Values that neither a float nor a signed 32-bit integer can represent:
uint32_t idOf(size_t i) { return 4294967295U - static_cast<uint32_t>(i); }

mrpt::maps::CGenericPointsMap makeCloud()
{
    mrpt::maps::CGenericPointsMap pc;
    pc.registerField_float("intensity");
    pc.registerField_double("range");
    pc.registerField_uint16("ring");
    pc.registerField_uint8("tag");
    pc.registerField_uint32("id");
    for (size_t i = 0; i < NUM_POINTS; i++)
    {
        pc.insertPointFast(static_cast<float>(i), 1.0F, 2.0F);
        pc.insertPointField_float("intensity", intensityOf(i));
        pc.insertPointField_double("range", rangeOf(i));
        pc.insertPointField_uint16("ring", ringOf(i));
        pc.insertPointField_uint8("tag", tagOf(i));
        pc.insertPointField_uint32("id", idOf(i));
    }
    return pc;
}

std::string readFile(const std::string& filename)
{
    std::ifstream f(filename, std::ios::binary);
    ASSERT_(f.is_open());
    return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}

template <typename T>
T valueAt(const std::string& data, size_t offset)
{
    ASSERT_LE_(offset + sizeof(T), data.size());
    T v;
    std::memcpy(&v, data.data() + offset, sizeof(T));
    return v;
}

void test_txt(const std::string& filename)
{
    const auto pc = makeCloud();

    mp2p_icp::save_point_cloud_to_txt(pc, filename);
    {
        std::istringstream ss(readFile(filename));
        std::string        header;
        std::getline(ss, header);
        ASSERT_EQUAL_(header, "x y z intensity ring range tag id");
        for (size_t i = 0; i < NUM_POINTS; i++)
        {
            double x         = 0;
            double y         = 0;
            double z         = 0;
            double intensity = 0;
            double range     = 0;
            // Read as wide integers, so a negative or a rounded number would be seen:
            int64_t ring = 0;
            int64_t tag  = 0;
            int64_t id   = 0;
            ss >> x >> y >> z >> intensity >> ring >> range >> tag >> id;
            ASSERT_(!ss.fail());
            ASSERT_EQUAL_(x, static_cast<double>(i));
            ASSERT_EQUAL_(intensity, static_cast<double>(intensityOf(i)));
            ASSERT_EQUAL_(ring, static_cast<int64_t>(ringOf(i)));
            ASSERT_EQUAL_(range, rangeOf(i));
            ASSERT_EQUAL_(tag, static_cast<int64_t>(tagOf(i)));
            ASSERT_EQUAL_(id, static_cast<int64_t>(idOf(i)));
        }
    }

    mp2p_icp::txt_export_options_t opts;
    opts.header = false;
    opts.fields = {"id", "x"};
    mp2p_icp::save_point_cloud_to_txt(pc, filename, opts);
    {
        std::istringstream ss(readFile(filename));
        for (size_t i = 0; i < NUM_POINTS; i++)
        {
            int64_t id = 0;
            double  x  = 0;
            ss >> id >> x;
            ASSERT_(!ss.fail());
            ASSERT_EQUAL_(id, static_cast<int64_t>(idOf(i)));
            ASSERT_EQUAL_(x, static_cast<double>(i));
        }
    }
}

void test_ply(const std::string& filename, bool binary)
{
    const auto pc = makeCloud();

    mp2p_icp::ply_export_options_t opts;
    opts.binary = binary;
    mp2p_icp::save_point_cloud_to_ply(pc, filename, opts);

    const auto        data      = readFile(filename);
    const std::string endHeader = "end_header\n";
    const auto        headerEnd = data.find(endHeader);
    ASSERT_(headerEnd != std::string::npos);
    ASSERT_(
        data.substr(0, headerEnd)
            .find("property float x\nproperty float y\nproperty float z\n"
                  "property float intensity\nproperty double range\nproperty ushort ring\n"
                  "property uchar tag\nproperty uint id\n") != std::string::npos);

    const auto body = data.substr(headerEnd + endHeader.size());
    if (binary)
    {
        constexpr size_t RECORD = 4 * sizeof(float) + sizeof(double) + sizeof(uint16_t) +
                                  sizeof(uint8_t) + sizeof(uint32_t);
        ASSERT_EQUAL_(body.size(), NUM_POINTS * RECORD);
        for (size_t i = 0; i < NUM_POINTS; i++)
        {
            const size_t o = i * RECORD;
            ASSERT_EQUAL_(valueAt<float>(body, o), static_cast<float>(i));
            ASSERT_EQUAL_(valueAt<float>(body, o + 12), intensityOf(i));
            ASSERT_EQUAL_(valueAt<double>(body, o + 16), rangeOf(i));
            ASSERT_EQUAL_(valueAt<uint16_t>(body, o + 24), ringOf(i));
            ASSERT_EQUAL_(valueAt<uint8_t>(body, o + 26), tagOf(i));
            ASSERT_EQUAL_(valueAt<uint32_t>(body, o + 27), idOf(i));
        }
    }
    else
    {
        std::istringstream ss(body);
        for (size_t i = 0; i < NUM_POINTS; i++)
        {
            double  skip = 0;
            int64_t ring = 0;
            int64_t tag  = 0;
            int64_t id   = 0;
            ss >> skip >> skip >> skip >> skip >> skip >> ring >> tag >> id;
            ASSERT_(!ss.fail());
            ASSERT_EQUAL_(ring, static_cast<int64_t>(ringOf(i)));
            ASSERT_EQUAL_(tag, static_cast<int64_t>(tagOf(i)));
            ASSERT_EQUAL_(id, static_cast<int64_t>(idOf(i)));
        }
    }
}

void test_las(const std::string& filename)
{
    const auto pc = makeCloud();
    mp2p_icp::save_point_cloud_to_las(pc, filename);

    const auto data = readFile(filename);

    // Offsets and codes of the LAS 1.4 specification:
    constexpr size_t OFFSET_TO_POINT_DATA = 96;
    constexpr size_t RECORD_LENGTH        = 105;
    constexpr size_t HEADER_SIZE          = 375;
    constexpr size_t VLR_HEADER_SIZE      = 54;
    constexpr size_t EXTRA_BYTES_RECORD   = 192;
    constexpr size_t POINT_FORMAT_8       = 38;

    struct ExtraDimension
    {
        std::string name;
        uint8_t     dataType;
        size_t      size;
    };
    // "intensity" is a standard dimension. The rest are extra ones:
    const std::vector<ExtraDimension> extra = {
        {"range", 10, sizeof(double)},
        {"ring", 3, sizeof(uint16_t)},
        {"tag", 1, sizeof(uint8_t)},
        {"id", 5, sizeof(uint32_t)}};

    size_t extraBytes = 0;
    for (size_t k = 0; k < extra.size(); k++)
    {
        const size_t o = HEADER_SIZE + VLR_HEADER_SIZE + k * EXTRA_BYTES_RECORD;
        ASSERT_EQUAL_(valueAt<uint8_t>(data, o + 2), extra[k].dataType);
        ASSERT_EQUAL_(std::string(data.c_str() + o + 4), extra[k].name);
        extraBytes += extra[k].size;
    }

    const auto   firstPoint = valueAt<uint32_t>(data, OFFSET_TO_POINT_DATA);
    const size_t record     = valueAt<uint16_t>(data, RECORD_LENGTH);
    ASSERT_EQUAL_(record, POINT_FORMAT_8 + extraBytes);
    ASSERT_EQUAL_(data.size(), firstPoint + NUM_POINTS * record);

    for (size_t i = 0; i < NUM_POINTS; i++)
    {
        const size_t o = firstPoint + i * record + POINT_FORMAT_8;
        ASSERT_EQUAL_(valueAt<double>(data, o), rangeOf(i));
        ASSERT_EQUAL_(valueAt<uint16_t>(data, o + 8), ringOf(i));
        ASSERT_EQUAL_(valueAt<uint8_t>(data, o + 10), tagOf(i));
        ASSERT_EQUAL_(valueAt<uint32_t>(data, o + 11), idOf(i));
    }
}

// uint32 fields with the name of a standard dimension go into the point records:
void test_las_standard_names(const std::string& filename)
{
    // Where each dimension is in the point record. The unit of the scan angle is 0.006 degrees:
    struct Dimension
    {
        const char* name;
        size_t      offset;
        size_t      size;
        uint32_t    max;
        double      unitsPerValue;
    };
    const std::vector<Dimension> dims = {
        {"intensity", 12, 2, 65535, 1},
        {"classification", 16, 1, 255, 1},
        {"user_data", 17, 1, 255, 1},
        {"scan_angle", 18, 2, 30000, 1 / 0.006},
        {"point_source_id", 20, 2, 65535, 1},
        {"red", 30, 2, 65535, 1},
        {"green", 32, 2, 65535, 1},
        {"blue", 34, 2, 65535, 1},
        {"nir", 36, 2, 65535, 1}};

    mrpt::maps::CGenericPointsMap pc;
    pc.registerField_uint32("return_number");
    pc.registerField_uint32("number_of_returns");
    pc.registerField_uint32("gps_time");
    for (const auto& d : dims)
    {
        pc.registerField_uint32(d.name);
    }
    // The values of the first point are too large for the standard dimensions:
    const auto valueOf = [](size_t i, size_t k) -> uint32_t
    { return i == 0 ? 65536U : 3U * static_cast<uint32_t>(i + k); };

    for (size_t i = 0; i < NUM_POINTS; i++)
    {
        pc.insertPointFast(static_cast<float>(i), 1.0F, 2.0F);
        pc.insertPointField_uint32("return_number", i == 0 ? 16U : 1U + i);
        pc.insertPointField_uint32("number_of_returns", i == 0 ? 300U : 2U + i);
        pc.insertPointField_uint32("gps_time", idOf(i));
        for (size_t k = 0; k < dims.size(); k++)
        {
            pc.insertPointField_uint32(dims[k].name, valueOf(i, k));
        }
    }
    mp2p_icp::save_point_cloud_to_las(pc, filename);

    const auto       data           = readFile(filename);
    constexpr size_t POINT_FORMAT_8 = 38;
    const auto       firstPoint     = valueAt<uint32_t>(data, 96);
    ASSERT_EQUAL_(data.size(), firstPoint + NUM_POINTS * POINT_FORMAT_8);
    for (size_t i = 0; i < NUM_POINTS; i++)
    {
        const size_t o       = firstPoint + i * POINT_FORMAT_8;
        const auto   returns = valueAt<uint8_t>(data, o + 14);
        ASSERT_EQUAL_((returns & 0x0F), static_cast<int>(i == 0 ? 15 : 1 + i));
        ASSERT_EQUAL_((returns >> 4), static_cast<int>(i == 0 ? 15 : 2 + i));
        ASSERT_EQUAL_(valueAt<double>(data, o + 22), static_cast<double>(idOf(i)));
        for (size_t k = 0; k < dims.size(); k++)
        {
            const auto&    d      = dims[k];
            const uint32_t stored = d.size == 1 ? valueAt<uint8_t>(data, o + d.offset)
                                                : valueAt<uint16_t>(data, o + d.offset);
            const double   expected =
                std::min<double>(d.max, std::round(valueOf(i, k) * d.unitsPerValue));
            ASSERTMSG_(stored == expected, std::string("Wrong value of ") + d.name);
        }
    }
}
}  // namespace

int main()
{
    const auto filename = mrpt::system::getTempFileName();
    int        ret      = 0;
    try
    {
        test_txt(filename);
        test_ply(filename, false);
        test_ply(filename, true);
        test_las(filename);
        test_las_standard_names(filename);
        std::cout << "All tests passed.\n";
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << "\n";
        ret = 1;
    }
    mrpt::system::deleteFile(filename);
    return ret;
}
