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

#include <algorithm>
#include <cctype>
#include <cmath>
#include <optional>
#include <sstream>
#include <variant>
#include <vector>

namespace
{
using node_t = mrpt::containers::yaml::node_t;
using Keys   = std::vector<std::pair<std::string, mrpt::containers::yaml>>;

constexpr const char* UTF8_BOM = "\xEF\xBB\xBF";

// ---------------------------------------------------------------------------
// Line structure of a block-style YAML map
// ---------------------------------------------------------------------------

/// One top-level entry of a block-style YAML map: its key, its exact text, and
/// the blank and comment lines after it (kept when the entry changes)
struct Entry
{
    std::string key;
    std::string text;
    std::string trailer;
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
    if (text.rfind(UTF8_BOM, 0) == 0)
    {
        preamble = UTF8_BOM;
        pos      = 3;
    }
    std::string pending;  // blank and comment lines after the last entry content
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
                entries.push_back({*key, line, {}});
                continue;
            }
            return false;
        }
        if (marker)
        {
            return false;
        }
        if (blank || comment)
        {
            pending += line;
            continue;
        }
        // A sequence item at the indentation of its key belongs to it; any
        // other line starting with '-' (e.g. a key) is left to the parser.
        const bool item = s[0] == '-' && (s.size() == 1 || s[1] == ' ' || s[1] == '\t');
        if (s[0] == ' ' || s[0] == '\t' || item)
        {
            entries.back().text += pending + line;
            pending.clear();
            continue;
        }
        if (const auto key = topLevelKey(s); key)
        {
            entries.back().trailer = pending;
            pending.clear();
            entries.push_back({*key, line, {}});
            continue;
        }
        return false;
    }
    if (!entries.empty())
    {
        entries.back().trailer = pending;
    }
    return true;
}

/// Whether `text` has anything but blank lines, comments and document markers
bool hasContent(const std::string& text)
{
    std::size_t pos = text.rfind(UTF8_BOM, 0) == 0 ? 3 : 0;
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

// ---------------------------------------------------------------------------
// String quoting. MRPT's emitter writes strings as they are, so a string that
// is itself a quoted YAML scalar (what the odometry writes) is written as is,
// and every other one is quoted unless it reads back as the same string.
// ---------------------------------------------------------------------------

/// Whether `s` is already a quoted YAML scalar, e.g. "'[1 2 3]'"
bool isPreQuoted(const std::string& s)
{
    if (s.size() < 2)
    {
        return false;
    }
    const char q = s.front();
    if ((q != '\'' && q != '"') || s.back() != q || s.find('\n') != std::string::npos)
    {
        return false;
    }
    for (std::size_t i = 1; i + 1 < s.size(); i++)
    {
        if (q == '\'' && s[i] == '\'')
        {
            if (s[i + 1] != '\'' || i + 2 >= s.size())
            {
                return false;  // an inner quote that is not doubled
            }
            i++;
        }
        else if (q == '"' && s[i] == '\\')
        {
            if (i + 2 >= s.size())
            {
                return false;  // the closing quote is escaped
            }
            i++;
        }
        else if (q == '"' && s[i] == '"')
        {
            return false;
        }
    }
    return true;
}

/// The string a parser reads from a pre-quoted one
std::string unquoted(const std::string& s)
{
    if (s.front() == '\'')
    {
        std::string out;
        for (std::size_t i = 1; i + 1 < s.size(); i++)
        {
            out += s[i];
            if (s[i] == '\'')
            {
                i++;  // doubled quote
            }
        }
        return out;
    }
    return mrpt::containers::yaml::FromText("k: " + s)["k"].as<std::string>();
}

/// Whether `s` written plain reads back as the same string (conservative)
bool plainSafe(const std::string& s)
{
    if (s.empty() || s.front() == ' ' || s.back() == ' ')
    {
        return false;
    }
    const auto c0 = static_cast<unsigned char>(s.front());
    if (!std::isalpha(c0) && s.front() != '_' && s.front() != '/')
    {
        return false;
    }
    for (const char ch : s)
    {
        const auto c = static_cast<unsigned char>(ch);
        if (!std::isalnum(c) && std::string("_./+- ").find(ch) == std::string::npos)
        {
            return false;
        }
    }
    std::string lower = s;
    std::transform(
        lower.begin(), lower.end(), lower.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    for (const char* word :
         {"true", "false", "yes", "no", "on", "off", "y", "n", "null", "nan", "inf"})
    {
        if (lower == word)
        {
            return false;
        }
    }
    return true;
}

std::string singleQuoted(const std::string& s)
{
    std::string out = "'";
    for (const char c : s)
    {
        out += c;
        if (c == '\'')
        {
            out += '\'';
        }
    }
    return out + "'";
}

/// Whether MRPT's YAML printer quotes strings that need it (MRPT >= 3.7), or
/// writes every string as it is (older versions)
bool printerQuotes()
{
    static const bool quotes = []
    {
        mrpt::containers::yaml m = mrpt::containers::yaml::Map();
        m["k"]                   = std::string("a: b");
        std::stringstream ss;
        ss << m;
        return ss.str().find("k: a: b") == std::string::npos;
    }();
    return quotes;
}

/// Prepares the strings of a value for the printer, so they read back the
/// same. Strings that are already quoted scalars stand for their unquoted
/// contents if `keepPreQuoted` (values given by a caller); otherwise (values
/// read from YAML) they are plain strings like any other.
/// - Printers that write strings as they are: strings that would not read
///   back the same are quoted here, pre-quoted ones kept as they are.
/// - Printers that quote strings: pre-quoted strings are passed unquoted.
void quoteStrings(node_t& n, bool keepPreQuoted)
{
    if (auto* m = std::get_if<mrpt::containers::yaml::map_t>(&n.d))
    {
        for (auto& kv : *m)
        {
            quoteStrings(kv.second, keepPreQuoted);
        }
    }
    else if (auto* seq = std::get_if<mrpt::containers::yaml::sequence_t>(&n.d))
    {
        for (auto& e : *seq)
        {
            quoteStrings(e, keepPreQuoted);
        }
    }
    else if (auto* sc = std::get_if<mrpt::containers::yaml::scalar_t>(&n.d))
    {
        if (auto* str = std::get_if<std::string>(sc))
        {
            if (printerQuotes())
            {
                if (keepPreQuoted && isPreQuoted(*str))
                {
                    *str = unquoted(*str);
                }
                return;
            }
            if ((keepPreQuoted && isPreQuoted(*str)) || str->find('\n') != std::string::npos ||
                plainSafe(*str))
            {
                return;
            }
            *str = singleQuoted(*str);
        }
        else if (auto* sub = std::get_if<std::shared_ptr<mrpt::containers::yaml>>(sc); sub && *sub)
        {
            quoteStrings((*sub)->node(), keepPreQuoted);
        }
    }
}

// ---------------------------------------------------------------------------
// Comparison of a value with what a parser reads back
// ---------------------------------------------------------------------------

std::string keyString(const node_t& k) { return mrpt::containers::yaml(k).as<std::string>(); }

const node_t& deref(const node_t& n)
{
    if (const auto* sc = std::get_if<mrpt::containers::yaml::scalar_t>(&n.d))
    {
        if (const auto* sub = std::get_if<std::shared_ptr<mrpt::containers::yaml>>(sc); sub && *sub)
        {
            return deref((*sub)->node());
        }
    }
    return n;
}

/// Whether `got` (parsed) is what `want` reads as. With `preQuoted`, strings of
/// `want` that are quoted scalars read as their unquoted contents.
bool sameValue(const node_t& wantIn, const node_t& gotIn, bool preQuoted)
{
    const node_t& want = deref(wantIn);
    const node_t& got  = deref(gotIn);
    if (want.isNullNode() || got.isNullNode())
    {
        return want.isNullNode() && got.isNullNode();
    }
    if (const auto* wm = std::get_if<mrpt::containers::yaml::map_t>(&want.d))
    {
        const auto* gm = std::get_if<mrpt::containers::yaml::map_t>(&got.d);
        if (!gm || gm->size() != wm->size())
        {
            return false;
        }
        for (const auto& [wk, wv] : *wm)
        {
            const auto name = keyString(wk);
            const auto it   = std::find_if(
                  gm->begin(), gm->end(),
                  [&](const auto& kv) { return keyString(kv.first) == name; });
            if (it == gm->end() || !sameValue(wv, it->second, preQuoted))
            {
                return false;
            }
        }
        return true;
    }
    if (const auto* ws = std::get_if<mrpt::containers::yaml::sequence_t>(&want.d))
    {
        const auto* gs = std::get_if<mrpt::containers::yaml::sequence_t>(&got.d);
        if (!gs || gs->size() != ws->size())
        {
            return false;
        }
        for (std::size_t i = 0; i < ws->size(); i++)
        {
            if (!sameValue((*ws)[i], (*gs)[i], preQuoted))
            {
                return false;
            }
        }
        return true;
    }
    const auto* wsc = std::get_if<mrpt::containers::yaml::scalar_t>(&want.d);
    const auto* gsc = std::get_if<mrpt::containers::yaml::scalar_t>(&got.d);
    if (!wsc || !gsc)
    {
        return false;
    }
    if (const auto* w = std::get_if<std::string>(wsc))
    {
        const auto* g = std::get_if<std::string>(gsc);
        return g && *g == ((preQuoted && isPreQuoted(*w)) ? unquoted(*w) : *w);
    }
    if (const auto* w = std::get_if<bool>(wsc))
    {
        const auto* g = std::get_if<bool>(gsc);
        return g && *g == *w;
    }
    // Numbers: by value, whatever their type (a double 1.0 may be written "1")
    const auto number = [](const mrpt::containers::yaml::scalar_t& v) -> std::optional<double>
    {
        if (const auto* i = std::get_if<int64_t>(&v))
        {
            return static_cast<double>(*i);
        }
        if (const auto* u = std::get_if<uint64_t>(&v))
        {
            return static_cast<double>(*u);
        }
        if (const auto* d = std::get_if<double>(&v))
        {
            return *d;
        }
        return std::nullopt;
    };
    const auto a = number(*wsc);
    const auto b = number(*gsc);
    return a && b && (*a == *b || (std::isnan(*a) && std::isnan(*b)));
}

// ---------------------------------------------------------------------------
// Composing a new text
// ---------------------------------------------------------------------------

std::string emit(const mrpt::containers::yaml& y)
{
    std::stringstream ss;
    ss << y;
    return ss.str();
}

/// The text of one top-level entry `key: value`, strings quoted as needed
std::string entryText(const std::string& key, const mrpt::containers::yaml& value)
{
    mrpt::containers::yaml v = value;
    quoteStrings(v.node(), true);
    mrpt::containers::yaml m = mrpt::containers::yaml::Map();
    m[key]                   = v;
    auto s                   = emit(m);
    if (!s.empty() && s.back() != '\n')
    {
        s += '\n';
    }
    return s;
}

/// Throws if `metadata` (a map, or null) is of a newer format version
void checkVersion(const mrpt::containers::yaml& metadata)
{
    if (metadata.isMap() && metadata.has("version"))
    {
        ASSERTMSG_(
            metadata["version"].as<int>() <= mp2p_icp::KEYFRAME_METADATA_VERSION,
            "set_keyframe_metadata(): the metadata is of a newer format version (" +
                metadata["version"].as<std::string>() + ")");
    }
}

/// Checks that `text` reads as `original` (a map, or null) with `keys` set.
/// With `checkOthers`, the other entries must read as in `original` too.
void verify(
    const std::string& text, const mrpt::containers::yaml& original, const Keys& keys,
    bool checkOthers)
{
    const auto y = parsedMap(text);
    checkVersion(y);
    for (const auto& [key, value] : keys)
    {
        if (value.isNullNode())
        {
            ASSERTMSG_(
                !y.isMap() || !y.has(key),
                "set_keyframe_metadata(): could not remove the key '" + key + "'");
            continue;
        }
        ASSERTMSG_(
            y.isMap() && y.has(key) && sameValue(value.node(), y[key].node(), true),
            "set_keyframe_metadata(): the value of '" + key +
                "' would not read back as given (a YAML string that does not parse?)");
    }
    if (!checkOthers || !original.isMap())
    {
        return;
    }
    for (const auto& [k, v] : original.asMap())
    {
        const auto name = keyString(k);
        if (std::any_of(keys.begin(), keys.end(), [&](const auto& kv) { return kv.first == name; }))
        {
            continue;
        }
        ASSERTMSG_(
            y.isMap() && y.has(name) && sameValue(v, y[name].node(), false),
            "set_keyframe_metadata(): the entry '" + name + "' would change");
    }
}

/// Fallback for texts the line splitter does not handle: parsed, changed and
/// written again whole (the values read the same; the text may differ).
std::string rewrittenWith(const std::string& text, const Keys& keys)
{
    const auto original = parsedMap(text);
    checkVersion(original);
    mrpt::containers::yaml out = mrpt::containers::yaml::Map();
    if (original.isMap())
    {
        for (const auto& [k, v] : original.asMap())
        {
            mrpt::containers::yaml value(v);
            quoteStrings(value.node(), false);
            out[keyString(k)] = value;
        }
    }
    for (const auto& [key, value] : keys)
    {
        if (value.isNullNode())
        {
            auto& m = out.asMap();
            m.erase(
                std::remove_if(
                    m.begin(), m.end(), [&](const auto& kv) { return keyString(kv.first) == key; }),
                m.end());
            continue;
        }
        mrpt::containers::yaml v = value;
        quoteStrings(v.node(), true);
        out[key] = v;
    }
    const auto result = out.asMap().empty() ? std::string() : emit(out);
    verify(result, original, keys, true);
    return result;
}

/// The text of a metadata comment `text` (empty for a new one) with `keys` set
/// (a null value removes the key).
std::string composed(const std::string& text, const Keys& keys)
{
    for (const auto& kv : keys)
    {
        ASSERTMSG_(!kv.first.empty(), "set_keyframe_metadata(): empty key");
    }
    std::string        preamble;
    std::vector<Entry> entries;
    if (!splitEntries(text, preamble, entries))
    {
        return rewrittenWith(text, keys);
    }
    // The version of the original (its own entry only): a newer format is not
    // ours to change, nor to relabel
    for (const auto& e : entries)
    {
        if (e.key == "version")
        {
            checkVersion(mrpt::containers::yaml::FromText(e.text));
        }
    }
    for (const auto& [key, value] : keys)
    {
        bool set = false;
        for (std::size_t i = 0; i < entries.size();)
        {
            if (entries[i].key != key)
            {
                i++;
                continue;
            }
            if (!set && !value.isNullNode())
            {
                entries[i].text = entryText(key, value);  // the trailer stays
                set             = true;
                i++;
                continue;
            }
            // Removed (or a repeated key): its trailing comments stay
            if (i > 0)
            {
                entries[i - 1].trailer += entries[i].trailer;
            }
            else
            {
                preamble += entries[i].trailer;
            }
            entries.erase(entries.begin() + static_cast<std::ptrdiff_t>(i));
            set = set || value.isNullNode();
        }
        if (set || value.isNullNode())
        {
            continue;
        }
        Entry e{key, entryText(key, value), {}};
        // A last entry without a final line break stays last: a line break
        // would change the value of a block scalar
        const bool unterminated =
            !entries.empty() && (entries.back().text + entries.back().trailer).back() != '\n';
        if (unterminated)
        {
            entries.insert(entries.end() - 1, e);
        }
        else
        {
            entries.push_back(e);
        }
    }
    std::string out = preamble;
    for (const auto& e : entries)
    {
        for (const std::string* piece : {&e.text, &e.trailer})
        {
            if (piece->empty())
            {
                continue;
            }
            if (!out.empty() && out.back() != '\n' && out != UTF8_BOM)
            {
                out += '\n';
            }
            out += *piece;
        }
    }
    verify(out, {}, keys, false);
    return out;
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

/// Sets several keys (in order) in the metadata comment of `sf`
void setKeys(
    mrpt::obs::CSensoryFrame& sf, const Keys& keys,
    const std::optional<mrpt::Clock::time_point>& stamp)
{
    for (auto& o : sf)
    {
        const auto c = std::dynamic_pointer_cast<mrpt::obs::CObservationComment>(o);
        if (!c || c->sensorLabel != mp2p_icp::KEYFRAME_METADATA_LABEL)
        {
            continue;
        }
        // A modified copy: the original may be shared with other maps
        auto copy  = std::make_shared<mrpt::obs::CObservationComment>(*c);
        copy->text = composed(c->text, keys);
        o          = copy;
        return;
    }
    auto text = composed({}, keys);
    if (text.empty())
    {
        return;  // only removals of keys that are not there
    }
    auto c         = mrpt::obs::CObservationComment::Create();
    c->timestamp   = stamp ? *stamp : firstValidStamp(sf);
    c->sensorLabel = mp2p_icp::KEYFRAME_METADATA_LABEL;
    c->text        = std::move(text);
    sf.insert(c);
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

std::string mp2p_icp::keyframe_metadata_text_with(
    const std::string& text, const std::string& key, const mrpt::containers::yaml& value)
{
    return composed(text, {{key, value}});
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
    Keys keys;
    for (const auto& [k, v] : entries.asMap())
    {
        keys.emplace_back(keyString(k), mrpt::containers::yaml(v));
    }
    setKeys(sf, keys, stamp);
}
