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
 * @file   keyframe_metadata.h
 * @brief  Read and write the "MOLA keyframe metadata" of simple-map keyframes
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */
#pragma once

#include <mrpt/containers/yaml.h>
#include <mrpt/core/Clock.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CSensoryFrame.h>

#include <optional>
#include <string>

namespace mp2p_icp
{
/** \defgroup mp2p_icp_keyframe_metadata MOLA keyframe metadata
 *
 * Each keyframe of a simple-map may hold one mrpt::obs::CObservationComment
 * with sensorLabel `metadata` whose text is a YAML map: per-keyframe facts
 * written by the tools that build or process the map (odometry, partitions...).
 * Each top-level key belongs to the tool that writes it; every tool that
 * rewrites a keyframe keeps the keys it does not know.
 * A `version` key gives the format version; a missing one means 1.
 * See the "MOLA keyframe metadata" page of the MOLA documentation.
 *  @{ */

/// sensorLabel of the keyframe metadata comment
constexpr const char* KEYFRAME_METADATA_LABEL = "metadata";

/// The current format version (the value of the optional `version` key)
constexpr int KEYFRAME_METADATA_VERSION = 1;

/** The keyframe metadata comment of `sf` (the first CObservationComment with
 *  sensorLabel KEYFRAME_METADATA_LABEL), or nullptr. */
[[nodiscard]] mrpt::obs::CObservationComment::ConstPtr find_keyframe_metadata_obs(
    const mrpt::obs::CSensoryFrame& sf);

/** The YAML map in `obs` if it is a keyframe metadata comment, std::nullopt
 *  otherwise: another kind of observation or label, or a text that is not a
 *  YAML map (an empty text gives an empty map). */
[[nodiscard]] std::optional<mrpt::containers::yaml> parse_keyframe_metadata(
    const mrpt::obs::CObservation& obs);

/** The keyframe metadata of `sf` as a YAML map, std::nullopt if it has none
 *  (see parse_keyframe_metadata()). */
[[nodiscard]] std::optional<mrpt::containers::yaml> get_keyframe_metadata(
    const mrpt::obs::CSensoryFrame& sf);

/** The format version of some keyframe metadata: its `version` key, or 1 if
 *  it has none (legacy files). */
[[nodiscard]] int keyframe_metadata_version(const mrpt::containers::yaml& metadata);

/** Sets the top-level `key` of the keyframe metadata of `sf` to `value`, or
 *  removes it if `value` is a null node. Without a metadata comment, one is
 *  appended, stamped with `stamp` or, if not given, with the first valid
 *  timestamp of the observations in `sf`.
 *
 *  Other entries: if the text is a block-style YAML map whose top-level keys
 *  are plain or simply quoted (what every producer writes), their text is
 *  kept as it is, with the blank and comment lines around them. Anything else
 *  (flow maps, keys with escapes or starting with '-', several documents) is
 *  parsed and written again whole: the entries read back the same, but their
 *  text may change.
 *
 *  Strings: a string that is already a quoted YAML scalar (e.g. "'[1 2 3]'",
 *  as the odometry writes its bounding boxes) stands for its contents. MRPT's
 *  YAML printer writes strings as they are before MRPT 3.7: such strings are
 *  then written as is, and any other string is quoted unless it reads back
 *  as the same string. From MRPT 3.7 on, the printer quotes strings itself
 *  (except those that read as numbers, booleans or null), and pre-quoted
 *  strings are given to it unquoted. The new text is parsed once and must
 *  read back with `key` equal to `value` (and, when written again whole, the
 *  other entries unchanged), or nothing is changed and an exception is
 *  thrown: a string that reads as a number, boolean or null may be refused,
 *  depending on the MRPT version.
 *
 *  `sf` itself is modified: its metadata comment is replaced by a modified
 *  copy (the comment object is never changed in place), or a new one is
 *  added. Copies of a CSimpleMap share their sensory frames, so to leave other
 *  maps unchanged, copy the CSensoryFrame first and change the copy.
 *
 *  \exception std::exception If the existing comment is not a YAML map or is
 *  of a newer format version (a `version` above KEYFRAME_METADATA_VERSION),
 *  the key is empty, or the result would not read back as described.
 */
void set_keyframe_metadata(
    mrpt::obs::CSensoryFrame& sf, const std::string& key, const mrpt::containers::yaml& value,
    const std::optional<mrpt::Clock::time_point>& stamp = std::nullopt);

/** Sets several top-level keys at once: each entry of the YAML map `entries`,
 *  in order, as set_keyframe_metadata() with one key does. */
void set_keyframe_metadata(
    mrpt::obs::CSensoryFrame& sf, const mrpt::containers::yaml& entries,
    const std::optional<mrpt::Clock::time_point>& stamp = std::nullopt);

/** The text set_keyframe_metadata() leaves in a comment whose text is
 *  `text` (empty for a new one): `key` set to `value`, or removed if it is a
 *  null node, and every other entry unchanged.
 *
 *  \exception std::exception As set_keyframe_metadata().
 */
[[nodiscard]] std::string keyframe_metadata_text_with(
    const std::string& text, const std::string& key, const mrpt::containers::yaml& value);

/** @} */

}  // namespace mp2p_icp

/// Feature macro: keyframe metadata helpers (keyframe_metadata.h)
#define MP2P_ICP_HAS_KEYFRAME_METADATA 1
