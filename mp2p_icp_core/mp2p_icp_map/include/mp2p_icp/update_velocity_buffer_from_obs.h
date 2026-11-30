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
 * @file   update_velocity_buffer_from_obs.h
 * @brief  Utility to parse CObservationComments with local velocity metadata
 * @author Jose Luis Blanco Claraco
 * @date   Jan 28, 2026
 */
#pragma once

#include <mrpt/obs/CObservation.h>

// Including this header requires having MP2P_ICP_HAS_MOLA_IMU_PREINTEGRATION
#include <mola_imu_preintegration/LocalVelocityBuffer.h>

namespace mp2p_icp
{

/**
 * @brief Updates a LocalVelocityBuffer instance from a given observation.
 *
 * This function inspects the provided MRPT observation and, if it is a
 * CObservationComment whose text is a YAML map with a `"local_velocity_buffer"`
 * entry, parses and loads that data into the given `mola::LocalVelocityBuffer`
 * object. That is normally the keyframe metadata comment (keyframe_metadata.h:
 * sensorLabel `metadata`), but comments with other labels are read too. When a
 * keyframe may hold both, try its `metadata` comment first (as sm2mm() does).
 *
 * This is a required step in sm2mm() and may be reused in other parts
 * while parsing simple-maps and there is a need to run deskew filters.
 *
 * If the observation is not the keyframe metadata, or it lacks a valid
 * `"local_velocity_buffer"` entry, `localVelocityBuffer` is left unmodified
 * (malformed entries are reported to `std::cerr`).
 *
 * @note This functionality is only available if
 *       `MP2P_ICP_HAS_MOLA_IMU_PREINTEGRATION` is defined at compile time.
 *       Otherwise, the function performs no operation.
 *
 * @param localVelocityBuffer Reference to a `mola::LocalVelocityBuffer` instance that will
 *        be updated if valid velocity buffer data is found in the observation.
 * @param obs Shared pointer to the MRPT observation to be inspected.
 * @return true if `localVelocityBuffer` was loaded from this observation.
 */
bool update_velocity_buffer_from_obs(
    mola::imu::LocalVelocityBuffer& localVelocityBuffer, const mrpt::obs::CObservation::Ptr& obs);

}  // namespace mp2p_icp
