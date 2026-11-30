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
 * @file   test-mp2p_keyframe_metadata.cpp
 * @brief  Unit tests for the keyframe metadata helpers
 */

#include <mp2p_icp/keyframe_metadata.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/system/datetime.h>

#include <iostream>
#include <sstream>

using namespace mp2p_icp;

namespace
{
// What the odometry writes today: one map emitted at once, no version key
const char* LEGACY_TEXT =
    "frame_bbox_min: '[-1.5 2.25 -0.75]'\n"
    "frame_bbox_max: '[3.5 4.25 1.75]'\n"
    "local_velocity_buffer:\n"
    "  t0: 1793109541.8012345\n"
    "  linear: []\n"
    "deskew_twist:\n"
    "  - 0.10000000000000001\n"
    "  - 0\n"
    "  - 0\n"
    "  - 0\n"
    "  - 0\n"
    "  - 0.33333333333333331\n";

// Whether MRPT's YAML printer quotes strings that need it (MRPT >= 3.7)
bool printerQuotes()
{
    mrpt::containers::yaml m = mrpt::containers::yaml::Map();
    m["k"]                   = std::string("a: b");
    std::stringstream ss;
    ss << m;
    return ss.str().find("k: a: b") == std::string::npos;
}

mrpt::obs::CSensoryFrame keyframeWith(const std::string& text, double t = 100.0)
{
    mrpt::obs::CSensoryFrame sf;
    auto                     imu = mrpt::obs::CObservationIMU::Create();
    imu->timestamp               = mrpt::Clock::fromDouble(t);
    sf.insert(imu);
    auto c         = mrpt::obs::CObservationComment::Create();
    c->timestamp   = mrpt::Clock::fromDouble(t + 0.5);
    c->sensorLabel = KEYFRAME_METADATA_LABEL;
    c->text        = text;
    sf.insert(c);
    return sf;
}

std::string textOf(const mrpt::obs::CSensoryFrame& sf)
{
    const auto c = find_keyframe_metadata_obs(sf);
    ASSERT_(c);
    return c->text;
}

mrpt::containers::yaml place(int id)
{
    mrpt::containers::yaml y = mrpt::containers::yaml::Map();
    y["id"]                  = id;
    auto flags               = mrpt::containers::yaml::Sequence();
    flags.asSequence().emplace_back(std::string("closed"));
    y["flags"] = flags;
    return y;
}

void test_legacy_without_version()
{
    const auto sf = keyframeWith(LEGACY_TEXT);
    const auto md = get_keyframe_metadata(sf);
    ASSERT_(md);
    ASSERT_(md->isMap());
    ASSERT_(!md->has("version"));
    ASSERT_EQUAL_(keyframe_metadata_version(*md), 1);
    ASSERT_EQUAL_((*md)["frame_bbox_min"].as<std::string>(), std::string("[-1.5 2.25 -0.75]"));

    auto v2 = keyframeWith(std::string("version: 2\n") + LEGACY_TEXT);
    ASSERT_EQUAL_(keyframe_metadata_version(*get_keyframe_metadata(v2)), 2);
    // A newer format is read, but not changed
    bool refused = false;
    try
    {
        set_keyframe_metadata(v2, "place", mrpt::containers::yaml(1));
    }
    catch (const std::exception&)
    {
        refused = true;
    }
    ASSERT_(refused);
    ASSERT_EQUAL_(textOf(v2), std::string("version: 2\n") + LEGACY_TEXT);
    // Nor relabeled: lowering or removing its version is refused too, also when
    // the whole map is written again (a flow map)
    for (const auto& text :
         {std::string("version: 2\n") + LEGACY_TEXT, std::string("{version: 2, other: 1}")})
    {
        for (const auto& value : {mrpt::containers::yaml(1), mrpt::containers::yaml()})
        {
            auto sfV      = keyframeWith(text);
            bool refused2 = false;
            try
            {
                set_keyframe_metadata(sfV, "version", value);
            }
            catch (const std::exception&)
            {
                refused2 = true;
            }
            ASSERT_(refused2);
            ASSERT_EQUAL_(textOf(sfV), text);
        }
    }

    // Only the comment with the metadata label counts:
    mrpt::obs::CSensoryFrame other;
    auto                     c = mrpt::obs::CObservationComment::Create();
    c->text                    = LEGACY_TEXT;
    other.insert(c);
    ASSERT_(!get_keyframe_metadata(other));
    ASSERT_(!find_keyframe_metadata_obs(other));
}

void test_round_trip_keeps_unknown_keys()
{
    auto       sf       = keyframeWith(LEGACY_TEXT);
    const auto original = find_keyframe_metadata_obs(sf);

    set_keyframe_metadata(sf, "place", place(3));
    const std::string withPlace = textOf(sf);
    // Every other entry is kept byte for byte, the new one goes last:
    ASSERT_EQUAL_(withPlace.substr(0, std::string(LEGACY_TEXT).size()), std::string(LEGACY_TEXT));
    const auto md = get_keyframe_metadata(sf);
    ASSERT_EQUAL_((*md)["place"]["id"].as<int>(), 3);
    ASSERT_EQUAL_((*md)["place"]["flags"].asSequence().size(), 1UL);
    ASSERT_EQUAL_((*md)["frame_bbox_max"].as<std::string>(), std::string("[3.5 4.25 1.75]"));

    // The shared observation was not changed, but replaced by a copy:
    ASSERT_EQUAL_(original->text, std::string(LEGACY_TEXT));
    const auto copy = find_keyframe_metadata_obs(sf);
    ASSERT_(copy != original);
    ASSERT_(copy->timestamp == original->timestamp);
    ASSERT_EQUAL_(sf.size(), 2UL);

    // Replacing the key keeps its position and the rest:
    set_keyframe_metadata(sf, "place", place(4));
    ASSERT_EQUAL_(get_keyframe_metadata(sf).value()["place"]["id"].as<int>(), 4);
    ASSERT_EQUAL_(textOf(sf).substr(0, std::string(LEGACY_TEXT).size()), std::string(LEGACY_TEXT));
    set_keyframe_metadata(sf, "zzz", mrpt::containers::yaml(std::string("last")));
    set_keyframe_metadata(sf, "place", place(5));
    const auto t = textOf(sf);
    ASSERT_(t.find("place:") < t.find("zzz:"));

    // Removing it gives the original text back:
    set_keyframe_metadata(sf, "zzz", mrpt::containers::yaml());
    set_keyframe_metadata(sf, "place", mrpt::containers::yaml());
    ASSERT_EQUAL_(textOf(sf), std::string(LEGACY_TEXT));

    // An entry in the middle: the comments and blank lines after it stay,
    // also when it is removed
    const std::string text = "# made by hand\na: 1\nb:\n  - x\n\n# about c\nc: 3\n";
    auto              sf2  = keyframeWith(text);
    set_keyframe_metadata(sf2, "b", mrpt::containers::yaml(7));
    ASSERT_EQUAL_(textOf(sf2), std::string("# made by hand\na: 1\nb: 7\n\n# about c\nc: 3\n"));
    set_keyframe_metadata(sf2, "b", mrpt::containers::yaml());
    ASSERT_EQUAL_(textOf(sf2), std::string("# made by hand\na: 1\n\n# about c\nc: 3\n"));
    set_keyframe_metadata(sf2, "a", mrpt::containers::yaml());
    ASSERT_EQUAL_(textOf(sf2), std::string("# made by hand\n\n# about c\nc: 3\n"));

    // A UTF-8 byte order mark stays before everything
    auto bom = keyframeWith(
        "\xEF\xBB\xBF"
        "a: 1\n");
    set_keyframe_metadata(bom, "b", mrpt::containers::yaml(2));
    ASSERT_EQUAL_(
        textOf(bom), std::string("\xEF\xBB\xBF"
                                 "a: 1\nb: 2\n"));

    // A sequence at the indentation of its key stays with it:
    auto sf3 = keyframeWith("a:\n- 1\n- 2\nb: 2\n");
    set_keyframe_metadata(sf3, "b", mrpt::containers::yaml(5));
    ASSERT_EQUAL_(textOf(sf3), std::string("a:\n- 1\n- 2\nb: 5\n"));
}

// Strings read back as given: the helper quotes those that need it if MRPT's
// printer writes strings as they are (before 3.7); strings that are already
// quoted scalars (as the odometry writes) stand for their contents.
void test_strings_read_back()
{
    for (const std::string str :
         {"door: open", "", " lead", "a # b", "it's", "[1 2]", "plain words", "closed"})
    {
        mrpt::obs::CSensoryFrame sf;
        set_keyframe_metadata(sf, "s", mrpt::containers::yaml(str), mrpt::Clock::fromDouble(1.0));
        const auto md = get_keyframe_metadata(sf);
        ASSERT_(md);
        ASSERT_EQUAL_((*md)["s"].node().typeName(), std::string("scalar(std::string)"));
        ASSERT_EQUAL_((*md)["s"].as<std::string>(), str);
    }
    // Strings that read as numbers, booleans or null: depending on the MRPT
    // version, the printer or the parser treats them as such, so they may be
    // refused, but are never stored wrong
    for (const std::string str : {"1.0", "true", "~", "yes", "-3"})
    {
        mrpt::obs::CSensoryFrame sf;
        try
        {
            set_keyframe_metadata(
                sf, "s", mrpt::containers::yaml(str), mrpt::Clock::fromDouble(1.0));
        }
        catch (const std::exception&)
        {
            ASSERT_(!find_keyframe_metadata_obs(sf));
            continue;
        }
        const auto md = get_keyframe_metadata(sf);
        ASSERT_(md);
        ASSERT_EQUAL_((*md)["s"].node().typeName(), std::string("scalar(std::string)"));
        ASSERT_EQUAL_((*md)["s"].as<std::string>(), str);
    }
    // Plain-safe strings are not quoted (the place flags):
    mrpt::obs::CSensoryFrame plain;
    set_keyframe_metadata(plain, "s", mrpt::containers::yaml(std::string("closed")), {});
    ASSERT_EQUAL_(textOf(plain), std::string("s: closed\n"));
    // Pre-quoted strings stand for their contents (and are written as they are
    // if the printer does not quote)
    mrpt::obs::CSensoryFrame pre;
    set_keyframe_metadata(pre, "b", mrpt::containers::yaml(std::string("'[1 2 3]'")), {});
    ASSERT_EQUAL_(
        textOf(pre),
        printerQuotes() ? std::string("b: \"[1 2 3]\"\n") : std::string("b: '[1 2 3]'\n"));
    ASSERT_EQUAL_(
        get_keyframe_metadata(pre).value()["b"].as<std::string>(), std::string("[1 2 3]"));

    // Written again whole (not a block map): the other entries read the same,
    // a quoted bounding box included
    auto flow = keyframeWith("{bbox: '[-1.5 2.25 -0.75]', n: 2}");
    set_keyframe_metadata(flow, "c", mrpt::containers::yaml(3));
    const auto md = get_keyframe_metadata(flow);
    ASSERT_EQUAL_((*md)["bbox"].as<std::string>(), std::string("[-1.5 2.25 -0.75]"));
    ASSERT_EQUAL_((*md)["n"].as<int>(), 2);
    ASSERT_EQUAL_((*md)["c"].as<int>(), 3);
}

void test_new_comment()
{
    mrpt::obs::CSensoryFrame sf;
    auto                     imu = mrpt::obs::CObservationIMU::Create();
    imu->timestamp               = mrpt::Clock::fromDouble(42.0);
    sf.insert(imu);
    set_keyframe_metadata(sf, "place", place(1));
    ASSERT_EQUAL_(sf.size(), 2UL);
    const auto c = find_keyframe_metadata_obs(sf);
    ASSERT_(c);
    ASSERT_(c->timestamp == imu->timestamp);
    ASSERT_EQUAL_(get_keyframe_metadata(sf).value()["place"]["id"].as<int>(), 1);

    // An explicit stamp:
    mrpt::obs::CSensoryFrame empty;
    set_keyframe_metadata(empty, "a", mrpt::containers::yaml(1), mrpt::Clock::fromDouble(7.0));
    ASSERT_(find_keyframe_metadata_obs(empty)->timestamp == mrpt::Clock::fromDouble(7.0));

    // Removing a key that is not there creates nothing:
    mrpt::obs::CSensoryFrame none;
    set_keyframe_metadata(none, "a", mrpt::containers::yaml());
    ASSERT_EQUAL_(none.size(), 0UL);
}

void test_whole_map_equals_key_by_key()
{
    // The same text as emitting the whole map at once, as the odometry did:
    mrpt::containers::yaml m   = mrpt::containers::yaml::Map();
    m["frame_bbox_min"]        = std::string("'[-1.5 2.25 -0.75]'");
    m["frame_bbox_max"]        = std::string("'[3.5 4.25 1.75]'");
    mrpt::containers::yaml lvb = mrpt::containers::yaml::Map();
    lvb["t0"]                  = 1793109541.80123456;
    lvb["linear"]              = mrpt::containers::yaml::Map();
    m["local_velocity_buffer"] = lvb;
    auto twist                 = mrpt::containers::yaml::Sequence();
    for (const double v : {0.1, 0.0, -2.5e-7, 1.0 / 3.0, 0.0, 1e9})
    {
        twist.asSequence().emplace_back(v);
    }
    m["deskew_twist"] = twist;
    std::stringstream ss;
    ss << m;

    mrpt::obs::CSensoryFrame sf;
    set_keyframe_metadata(sf, m, mrpt::Clock::fromDouble(1.0));
    if (!printerQuotes())
    {
        ASSERT_EQUAL_(textOf(sf), ss.str());
    }
    // Printers that quote strings would write the odometry's pre-quoted
    // strings with their quotes: the helper writes what they stand for
    const auto md = get_keyframe_metadata(sf).value();
    ASSERT_EQUAL_(md["frame_bbox_min"].as<std::string>(), std::string("[-1.5 2.25 -0.75]"));
    ASSERT_EQUAL_(md["deskew_twist"].asSequence().size(), 6UL);
}

void test_flow_map_and_errors()
{
    // Not a block map: parsed and written again
    auto sf = keyframeWith("{a: 1, b: 2}");
    set_keyframe_metadata(sf, "c", mrpt::containers::yaml(3));
    const auto md = get_keyframe_metadata(sf);
    ASSERT_(md);
    ASSERT_EQUAL_((*md)["a"].as<int>(), 1);
    ASSERT_EQUAL_((*md)["c"].as<int>(), 3);

    // Empty text: an empty map
    auto e = keyframeWith("");
    ASSERT_(get_keyframe_metadata(e).has_value());
    set_keyframe_metadata(e, "a", mrpt::containers::yaml(1));
    ASSERT_EQUAL_(textOf(e), std::string("a: 1\n"));

    // Shapes the line splitter leaves to the parser: escaped quoted keys, keys
    // starting with '-'; all entries survive
    auto esc = keyframeWith("\"\\u0070lace\": 1\nb: 2\n");
    set_keyframe_metadata(esc, "place", mrpt::containers::yaml());
    ASSERT_(!get_keyframe_metadata(esc).value().has("place"));
    ASSERT_EQUAL_(get_keyframe_metadata(esc).value()["b"].as<int>(), 2);
    auto dash = keyframeWith("place: 1\n-vendor: keep\n");
    set_keyframe_metadata(dash, "place", mrpt::containers::yaml(2));
    ASSERT_EQUAL_(get_keyframe_metadata(dash).value()["-vendor"].as<std::string>(), "keep");
    ASSERT_EQUAL_(get_keyframe_metadata(dash).value()["place"].as<int>(), 2);

    // A comment without a final line break does not swallow the new entry
    auto pre = keyframeWith("# generated");
    set_keyframe_metadata(pre, "a", mrpt::containers::yaml(1));
    ASSERT_EQUAL_(textOf(pre), std::string("# generated\na: 1\n"));

    // A block scalar without a final line break stays last, as it was
    auto lit = keyframeWith("a: 1\nnote: |\n  keep");
    set_keyframe_metadata(lit, "place", mrpt::containers::yaml(1));
    ASSERT_EQUAL_(textOf(lit), std::string("a: 1\nplace: 1\nnote: |\n  keep"));

    // Invalid YAML with a block-map shape is refused by the parsers that report
    // it (some versions only print the error, and then it cannot be detected)
    {
        auto sfBad  = keyframeWith("a: [\n");
        bool thrown = false;
        try
        {
            set_keyframe_metadata(sfBad, "c", mrpt::containers::yaml(1));
        }
        catch (const std::exception&)
        {
            thrown = true;
        }
        if (thrown)
        {
            ASSERT_EQUAL_(textOf(sfBad), std::string("a: [\n"));
        }
    }

    // Not a map: no metadata, and it cannot be set
    auto seq = keyframeWith("- 1\n- 2\n");
    ASSERT_(!get_keyframe_metadata(seq));
    bool thrown = false;
    try
    {
        set_keyframe_metadata(seq, "a", mrpt::containers::yaml(1));
    }
    catch (const std::exception&)
    {
        thrown = true;
    }
    ASSERT_(thrown);
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_legacy_without_version();
        test_round_trip_keeps_unknown_keys();
        test_strings_read_back();
        test_new_comment();
        test_whole_map_equals_key_by_key();
        test_flow_map_and_errors();
        std::cout << "All tests passed.\n";
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
