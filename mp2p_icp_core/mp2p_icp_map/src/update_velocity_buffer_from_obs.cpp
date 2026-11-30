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
 * @file   update_velocity_buffer_from_obs.cpp
 * @brief  Utility to parse CObservationComments with local velocity metadata
 * @author Jose Luis Blanco Claraco
 * @date   Jan 28, 2026
 */

#if defined(MP2P_ICP_HAS_MOLA_IMU_PREINTEGRATION)
#include <mp2p_icp/update_velocity_buffer_from_obs.h>
#endif

#include <mp2p_icp/keyframe_metadata.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/obs/CObservationComment.h>

#include <iostream>

#if defined(MP2P_ICP_HAS_MOLA_IMU_PREINTEGRATION)

bool mp2p_icp::update_velocity_buffer_from_obs(
    mola::imu::LocalVelocityBuffer& localVelocityBuffer, const mrpt::obs::CObservation::Ptr& obs)
{
    if (!obs)
    {
        return false;
    }
    auto commentYaml = mp2p_icp::parse_keyframe_metadata(*obs);
    if (!commentYaml)
    {
        const auto* c = dynamic_cast<const mrpt::obs::CObservationComment*>(obs.get());
        if (!c)
        {
            return false;
        }
        if (c->sensorLabel == mp2p_icp::KEYFRAME_METADATA_LABEL)
        {
            std::cerr << "Error: the keyframe metadata comment is not a YAML map" << std::endl;
            return false;
        }
        // A comment without the label (other tools, older files): a YAML map
        // with the buffer is used too
        try
        {
            auto y = mrpt::containers::yaml::FromText(c->text);
            if (y.isMap())
            {
                commentYaml = std::move(y);
            }
        }
        catch (const std::exception&)
        {
            // Not YAML: not a buffer
        }
        if (!commentYaml)
        {
            return false;
        }
    }
    if (!commentYaml->has("local_velocity_buffer"))
    {
        return false;
    }

    const auto lvb = (*commentYaml)["local_velocity_buffer"];
    if (!lvb.isMap())
    {
        std::cerr << "Error: 'local_velocity_buffer' field is not a map!" << std::endl;
        return false;
    }

    try
    {
        localVelocityBuffer.fromYAML(lvb);
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error parsing 'local_velocity_buffer': " << e.what() << std::endl;
        return false;
    }
    return true;
}

#endif