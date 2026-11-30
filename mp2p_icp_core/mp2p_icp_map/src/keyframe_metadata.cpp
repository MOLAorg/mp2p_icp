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
 * @file   keyframe_metadata.cpp
 * @brief  Read and write the "MOLA keyframe metadata" of simple-map keyframes
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */

#include <mp2p_icp/keyframe_metadata.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/system/datetime.h>

#include <sstream>
#include <vector>

namespace
{
/// One top-level entry of a block-style YAML map: its key and exact text
struct Entry
{
    std::string key;
    std::string text;
};

/// A line without its end of line characters
std::string lineContent(const std::string& line)
{
    auto n = line.size();
    while (n > 0 && (line[n - 1] == '\n' || line[n - 1] == '\r'))
    {
        n--;
    }
    return line.substr(0, n);
}

/// The key of a line that starts a top-level entry ("key:" or "key: value"),
/// with or without quotes, or std::nullopt.
std::optional<std::string> topLevelKey(const std::string& line)
{
    if (line.empty())
    {
        return std::nullopt;
    }
    const char c = line[0];
    if (c == '\'' || c == '"')
    {
        const auto end = line.find(c, 1);
        if (end == std::string::npos || end + 1 >= line.size() || line[end + 1] != ':')
        {
            return std::nullopt;
        }
        if (end + 2 < line.size() && line[end + 2] != ' ' && line[end + 2] != '\t')
        {
            return std::nullopt;
        }
        const auto key = line.substr(1, end - 1);
        if (c == '"' && key.find('\\') != std::string::npos)
        {
            return std::nullopt;  // escapes: left to the parser
        }
        return key;
    }
    // Characters that cannot start a plain key, or start something else:
    if (std::string(" \t#-{[?&*!|>%@`,]}").find(c) != std::string::npos)
    {
        return std::nullopt;
    }
    for (std::size_t i = 0; i < line.size(); i++)
    {
        if (line[i] == ':' && (i + 1 == line.size() || line[i + 1] == ' ' || line[i + 1] == '\t'))
        {
            auto key = line.substr(0, i);
            while (!key.empty() && (key.back() == ' ' || key.back() == '\t'))
            {
                key.pop_back();
            }
            return key;
        }
        if (line[i] == '#' && (line[i - 1] == ' ' || line[i - 1] == '\t'))
        {
            return std::nullopt;
        }
    }
    return std::nullopt;
}

/// Splits a block-style YAML map into the lines before its first key and its
/// top-level entries. False if the text does not have that shape (e.g. a flow
/// map, or several documents).
bool splitEntries(const std::string& text, std::string& preamble, std::vector<Entry>& entries)
{
    preamble.clear();
    entries.clear();
    std::size_t pos = 0;
    while (pos < text.size())
    {
        auto eol               = text.find('\n', pos);
        eol                    = eol == std::string::npos ? text.size() : eol + 1;
        const std::string line = text.substr(pos, eol - pos);
        pos                    = eol;

        const std::string s       = lineContent(line);
        const bool        blank   = s.find_first_not_of(" \t") == std::string::npos;
        const bool        comment = !blank && s[s.find_first_not_of(" \t")] == '#';
        const bool        marker  = s.rfind("---", 0) == 0 || s.rfind("...", 0) == 0;
        if (entries.empty())
        {
            if (blank || comment || (s.rfind("---", 0) == 0 && s.size() == 3) ||
                s.rfind('%', 0) == 0)
            {
                preamble += line;
                continue;
            }
            if (const auto key = topLevelKey(s); key)
            {
                entries.push_back({*key, line});
                continue;
            }
            return false;
        }
        if (marker)
        {
            return false;
        }
        // A sequence item at the indentation of its key belongs to it; any
        // other line starting with '-' (e.g. a key) is left to the parser.
        const bool item = s[0] == '-' && (s.size() == 1 || s[1] == ' ' || s[1] == '\t');
        if (blank || comment || s[0] == ' ' || s[0] == '\t' || item)
        {
            entries.back().text += line;
            continue;
        }
        if (const auto key = topLevelKey(s); key)
        {
            entries.push_back({*key, line});
            continue;
        }
        return false;
    }
    return true;
}

std::string emit(const mrpt::containers::yaml& y)
{
    std::stringstream ss;
    ss << y;
    return ss.str();
}

/// The text of one top-level entry `key: value`
std::string entryText(const std::string& key, const mrpt::containers::yaml& value)
{
    mrpt::containers::yaml m = mrpt::containers::yaml::Map();
    m[key]                   = value;
    auto s                   = emit(m);
    if (!s.empty() && s.back() != '\n')
    {
        s += '\n';
    }
    return s;
}

/// Whether `text` has anything but blank lines, comments and document markers
bool hasContent(const std::string& text)
{
    std::size_t pos = 0;
    while (pos < text.size())
    {
        auto eol         = text.find('\n', pos);
        eol              = eol == std::string::npos ? text.size() : eol;
        const auto s     = lineContent(text.substr(pos, eol - pos));
        pos              = eol + 1;
        const auto first = s.find_first_not_of(" \t");
        if (first == std::string::npos || s[first] == '#' || s == "---" || s == "...")
        {
            continue;
        }
        return true;
    }
    return false;
}

/// The YAML map in `text` (null if it has no content). Throws if it is
/// something else, or does not parse (some parser versions report errors by
/// returning a null node).
mrpt::containers::yaml parsedMap(const std::string& text)
{
    if (!hasContent(text))
    {
        return {};
    }
    auto y = mrpt::containers::yaml::FromText(text);
    ASSERTMSG_(y.isMap(), "The keyframe metadata is not a YAML map");
    return y;
}

/// Throws if `text` is not a YAML map (an empty text is an empty map)
void checkIsMap(const std::string& text) { (void)parsedMap(text); }

/// set_keyframe_metadata() on a text the line splitter does not handle:
/// parsed and written again whole.
std::string rewrittenWith(
    const std::string& text, const std::string& key, const mrpt::containers::yaml& value)
{
    const auto             y   = parsedMap(text);
    mrpt::containers::yaml out = mrpt::containers::yaml::Map();
    bool                   set = false;
    if (y.isMap())
    {
        for (const auto& [k, v] : y.asMap())
        {
            const auto name = mrpt::containers::yaml(k).as<std::string>();
            if (name != key)
            {
                out[name] = mrpt::containers::yaml(v);
            }
            else if (!set && !value.isNullNode())
            {
                out[name] = value;
                set       = true;
            }
        }
    }
    if (!set && !value.isNullNode())
    {
        out[key] = value;
    }
    return out.empty() ? std::string() : emit(out);
}

mrpt::Clock::time_point firstValidStamp(const mrpt::obs::CSensoryFrame& sf)
{
    for (const auto& o : sf)
    {
        if (o && o->timestamp != mrpt::system::InvalidTimeStamp())
        {
            return o->timestamp;
        }
    }
    return mrpt::system::InvalidTimeStamp();
}

}  // namespace

mrpt::obs::CObservationComment::ConstPtr mp2p_icp::find_keyframe_metadata_obs(
    const mrpt::obs::CSensoryFrame& sf)
{
    for (std::size_t i = 0; i < sf.size(); i++)
    {
        auto c = std::dynamic_pointer_cast<const mrpt::obs::CObservationComment>(
            sf.getObservationByIndex(i));
        if (c && c->sensorLabel == KEYFRAME_METADATA_LABEL)
        {
            return c;
        }
    }
    return nullptr;
}

std::optional<mrpt::containers::yaml> mp2p_icp::parse_keyframe_metadata(
    const mrpt::obs::CObservation& obs)
{
    const auto* c = dynamic_cast<const mrpt::obs::CObservationComment*>(&obs);
    if (!c || c->sensorLabel != KEYFRAME_METADATA_LABEL)
    {
        return std::nullopt;
    }
    try
    {
        auto y = parsedMap(c->text);
        if (y.isNullNode())
        {
            return mrpt::containers::yaml::Map();
        }
        return y;
    }
    catch (const std::exception&)
    {
        return std::nullopt;  // not a YAML map
    }
}

std::optional<mrpt::containers::yaml> mp2p_icp::get_keyframe_metadata(
    const mrpt::obs::CSensoryFrame& sf)
{
    const auto c = find_keyframe_metadata_obs(sf);
    if (!c)
    {
        return std::nullopt;
    }
    return parse_keyframe_metadata(*c);
}

int mp2p_icp::keyframe_metadata_version(const mrpt::containers::yaml& metadata)
{
    if (!metadata.isMap() || !metadata.has("version"))
    {
        return 1;
    }
    return metadata["version"].as<int>();
}

namespace
{
/// keyframe_metadata_text_with(), for a text already known to be a YAML map
/// (or not, then it is checked first).
std::string textWith(
    const std::string& text, const std::string& key, const mrpt::containers::yaml& value,
    bool knownValid)
{
    ASSERT_(!key.empty());
    std::string        preamble;
    std::vector<Entry> entries;
    if (!splitEntries(text, preamble, entries))
    {
        return rewrittenWith(text, key, value);
    }
    if (!knownValid)
    {
        checkIsMap(text);
    }
    std::vector<std::string> pieces;
    bool                     set = false;
    for (const auto& e : entries)
    {
        if (e.key != key)
        {
            pieces.push_back(e.text);
            continue;
        }
        // Only the first one, if repeated:
        if (!set && !value.isNullNode())
        {
            pieces.push_back(entryText(key, value));
        }
        set = true;
    }
    if (!set && !value.isNullNode())
    {
        // A last entry without a final line break stays last: a line break
        // would change the value of a block scalar
        const auto t = entryText(key, value);
        if (!pieces.empty() && pieces.back().back() != '\n')
        {
            pieces.insert(pieces.end() - 1, t);
        }
        else
        {
            pieces.push_back(t);
        }
    }
    std::string out = preamble;
    for (const auto& t : pieces)
    {
        if (!out.empty() && out.back() != '\n')
        {
            out += '\n';
        }
        out += t;
    }
    return out;
}

/// The metadata comment of `sf` (its index), if any
std::optional<std::size_t> metadataIndex(const mrpt::obs::CSensoryFrame& sf)
{
    for (std::size_t i = 0; i < sf.size(); i++)
    {
        const auto c = std::dynamic_pointer_cast<const mrpt::obs::CObservationComment>(
            sf.getObservationByIndex(i));
        if (c && c->sensorLabel == mp2p_icp::KEYFRAME_METADATA_LABEL)
        {
            return i;
        }
    }
    return std::nullopt;
}

/// Sets several keys (in order) in the metadata comment of `sf`, checking its
/// existing text once.
void setKeys(
    mrpt::obs::CSensoryFrame&                                          sf,
    const std::vector<std::pair<std::string, mrpt::containers::yaml>>& keys,
    const std::optional<mrpt::Clock::time_point>&                      stamp)
{
    const auto idx = metadataIndex(sf);
    if (!idx)
    {
        std::string text;
        for (const auto& [k, v] : keys)
        {
            text = textWith(text, k, v, true);
        }
        if (text.empty())
        {
            return;  // only removals of keys that are not there
        }
        auto c         = mrpt::obs::CObservationComment::Create();
        c->timestamp   = stamp ? *stamp : firstValidStamp(sf);
        c->sensorLabel = mp2p_icp::KEYFRAME_METADATA_LABEL;
        c->text        = std::move(text);
        sf.insert(c);
        return;
    }
    auto&      o       = *(sf.begin() + static_cast<std::ptrdiff_t>(*idx));
    const auto c       = std::dynamic_pointer_cast<mrpt::obs::CObservationComment>(o);
    auto       text    = c->text;
    bool       checked = false;
    for (const auto& [k, v] : keys)
    {
        text    = textWith(text, k, v, checked);
        checked = true;
    }
    // A modified copy: the original may be shared with other maps
    auto copy  = std::make_shared<mrpt::obs::CObservationComment>(*c);
    copy->text = std::move(text);
    o          = copy;
}

}  // namespace

std::string mp2p_icp::keyframe_metadata_text_with(
    const std::string& text, const std::string& key, const mrpt::containers::yaml& value)
{
    return textWith(text, key, value, false);
}

void mp2p_icp::set_keyframe_metadata(
    mrpt::obs::CSensoryFrame& sf, const std::string& key, const mrpt::containers::yaml& value,
    const std::optional<mrpt::Clock::time_point>& stamp)
{
    setKeys(sf, {{key, value}}, stamp);
}

void mp2p_icp::set_keyframe_metadata(
    mrpt::obs::CSensoryFrame& sf, const mrpt::containers::yaml& entries,
    const std::optional<mrpt::Clock::time_point>& stamp)
{
    ASSERTMSG_(entries.isMap(), "set_keyframe_metadata(): `entries` must be a YAML map");
    std::vector<std::pair<std::string, mrpt::containers::yaml>> keys;
    for (const auto& [k, v] : entries.asMap())
    {
        keys.emplace_back(mrpt::containers::yaml(k).as<std::string>(), mrpt::containers::yaml(v));
    }
    setKeys(sf, keys, stamp);
}
