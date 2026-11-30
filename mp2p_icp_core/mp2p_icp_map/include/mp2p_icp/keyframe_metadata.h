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
 * rewrites a keyframe keeps the keys it does not know, as they are.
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
 *  removes it if `value` is a null node. Every other entry is kept byte for
 *  byte if the text is a block-style YAML map (what every producer writes);
 *  other shapes are parsed and written again. Without a metadata comment, one
 *  is appended, stamped with `stamp` or, if not given, with the first valid
 *  timestamp of the observations in `sf`.
 *
 *  The comment is replaced by a modified copy, never changed in place, since
 *  keyframes often share their observation objects with other maps.
 *
 *  \exception std::exception If the existing comment is not a YAML map.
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
 *  \exception std::exception If `text` is not a YAML map.
 */
[[nodiscard]] std::string keyframe_metadata_text_with(
    const std::string& text, const std::string& key, const mrpt::containers::yaml& value);

/** @} */

}  // namespace mp2p_icp

/// Feature macro: keyframe metadata helpers (keyframe_metadata.h)
#define MP2P_ICP_HAS_KEYFRAME_METADATA 1
