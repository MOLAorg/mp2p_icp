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
 * @file   sm2mm.cpp
 * @brief  simplemap-to-metricmap utility function
 * @author Jose Luis Blanco Claraco
 * @date   Dec 18, 2023
 */

#include <mp2p_icp/pointcloud_sanity_check.h>
#include <mp2p_icp_filters/FilterBase.h>
#include <mp2p_icp_filters/Generator.h>
#include <mp2p_icp_filters/simplemap_partition.h>
#include <mp2p_icp_filters/sm2mm.h>
#include <mrpt/core/Clock.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/system/progress.h>

#if defined(MP2P_ICP_HAS_MOLA_IMU_PREINTEGRATION)
#include <mp2p_icp/keyframe_metadata.h>
#include <mp2p_icp/update_velocity_buffer_from_obs.h>
#endif

#include <algorithm>
#include <cmath>
#include <iostream>

namespace
{
std::string first_n_lines(const std::string& input, std::size_t n)
{
    if (n == 0)
    {
        return {};
    }

    std::size_t pos   = 0;
    std::size_t lines = 0;

    while (lines < n)
    {
        pos = input.find('\n', pos);
        if (pos == std::string::npos)
        {
            // Fewer than n lines: return entire string
            return input;
        }
        ++pos;  // move past '\n'
        ++lines;
    }

    return input.substr(0, pos);
}
}  // namespace

void mp2p_icp_filters::simplemap_to_metricmap(
    const mrpt::maps::CSimpleMap& sm, mp2p_icp::metric_map_t& mm,
    const mrpt::containers::yaml& yamlData, const sm2mm_options_t& options)
{
    mm.clear();

    // Generators:
    mp2p_icp_filters::GeneratorSet generators;
    if (yamlData.has("generators"))
    {
        generators =
            mp2p_icp_filters::generators_from_yaml(yamlData["generators"], options.verbosity);
    }
    else
    {
        std::cout << "[sm2mm] Warning: no generators defined in the pipeline, "
                     "using default generator.\n";

        auto defaultGen = mp2p_icp_filters::Generator::Create();
        defaultGen->setMinLoggingLevel(options.verbosity);
        defaultGen->initialize({});
        generators.push_back(defaultGen);
    }

    // Filters:
    mp2p_icp_filters::FilterPipeline filters;
    if (yamlData.has("filters"))
    {
        filters =
            mp2p_icp_filters::filter_pipeline_from_yaml(yamlData["filters"], options.verbosity);
    }
    else
    {
        std::cout << "[sm2mm] Warning: no filters defined in the pipeline.\n";
    }

    // Final, overall filters for the whole metric map:
    mp2p_icp_filters::FilterPipeline finalFilters;
    if (yamlData.has("final_filters"))
    {
        finalFilters = mp2p_icp_filters::filter_pipeline_from_yaml(
            yamlData["final_filters"], options.verbosity);
    }

    // Precompute the ENU transform if georeferencing is provided.
    // T_enu_to_map is the SE(3) pose such that:
    //   p_enu = T_enu_to_map (+) p_local
    // We want to express robot poses in ENU, so we compose:
    //   robotPose_enu = T_enu_to_map (+) robotPose_local
    std::optional<mrpt::poses::CPose3D> T_enu_to_map;
    if (options.georeferencing.has_value())
    {
        T_enu_to_map = options.georeferencing->T_enu_to_map.mean;

        if (options.verbosity <= mrpt::system::LVL_INFO)
        {
            std::cout << "[sm2mm] Georeferencing enabled. T_enu_to_map=" << T_enu_to_map->asString()
                      << "\n";
        }
    }

    // sm2mm core code:

    // Parameters for twist, and possibly other user-provided variables.
    mp2p_icp::ParameterSource ps;
    mp2p_icp::AttachToParameterSource(filters, ps);
    mp2p_icp::AttachToParameterSource(finalFilters, ps);
    mp2p_icp::AttachToParameterSource(generators, ps);

    // Default values for twist variables:
    ps.updateVariables({{"vx", .0}, {"vy", .0}, {"vz", .0}, {"wx", .0}, {"wy", .0}, {"wz", .0}});
    ps.updateVariables(
        {{"robot_x", .0},
         {"robot_y", .0},
         {"robot_z", .0},
         {"robot_yaw", .0},
         {"robot_pitch", .0},
         {"robot_roll", .0}});
    ps.updateVariables({{"place_id", -1.0}});
    ps.updateVariables(options.customVariables);
    ps.realize();

    // progress bar:
    if (options.showProgressBar)
    {
        std::cout << "\n";  // Needed for the VT100 codes below.
    }

    const double tStart = mrpt::Clock::nowDouble();

    size_t nKFs = sm.size();
    if (options.end_index.has_value())
    {
        mrpt::keep_min(nKFs, *options.end_index + 1);
    }

    size_t curKF = 0;
    if (options.start_index.has_value())
    {
        mrpt::keep_max(curKF, *options.start_index);
    }

    if (options.decimate_every_nth_frame.has_value() &&
        options.decimate_maximum_frame_count.has_value())
    {
        throw std::invalid_argument(
            "sm2mm: 'decimate_every_nth_frame' and 'decimate_maximum_frame_count' "
            "cannot be set simultaneously.");
    }

    // Build the ordered list of KF indices that will actually be processed.
    // For decimate_maximum_frame_count we pre-scan to count data-bearing frames
    // (those with at least one non-comment observation) so that the stride is
    // computed over the real observable count, not the raw keyframe count.
    // This matters when many keyframes carry only metadata observations.
    std::vector<size_t> kfsToProcess;

    if (options.decimate_maximum_frame_count.has_value())
    {
        const size_t maxCount = *options.decimate_maximum_frame_count;
        if (maxCount == 0)
        {
            return;
        }

        // Pre-scan: find indices of keyframes that carry at least one data observation.
        std::vector<size_t> validIndices;
        for (size_t i = curKF; i < nKFs; ++i)
        {
            const auto& [p, sf, tw] = sm.get(i);
            for (const auto& obs : *sf)
            {
                if (obs && !IS_CLASS(*obs, mrpt::obs::CObservationComment))
                {
                    validIndices.push_back(i);
                    break;
                }
            }
        }

        const size_t validCount = validIndices.size();
        const size_t numToPick  = std::min(validCount, maxCount);

        // Evenly spread numToPick picks across the full [0, validCount) range
        // (using a floating-point stride, not a truncated integer one) so the
        // selection always reaches the end of the trajectory, regardless of
        // whether validCount is an exact multiple of maxCount.
        for (size_t k = 0; k < numToPick; ++k)
        {
            const size_t j = (numToPick > 1)
                                 ? (k * (validCount - 1) + (numToPick - 1) / 2) / (numToPick - 1)
                                 : 0;
            kfsToProcess.push_back(validIndices[j]);
        }
    }
    else
    {
        // decimate_every_nth_frame or no decimation: fill sequentially with stride.
        const size_t stride = options.decimate_every_nth_frame.has_value()
                                  ? std::max<size_t>(1, *options.decimate_every_nth_frame)
                                  : 1;
        for (size_t i = curKF; i < nKFs; i += stride)
        {
            kfsToProcess.push_back(i);
        }
    }

    size_t processedKFs = 0;

    const size_t totalToProcess = kfsToProcess.size();

    for (const size_t kfIdx : kfsToProcess)
    {
        curKF = kfIdx;

        // Get KF data:
        const auto& [pose, sf, twist] = sm.get(curKF);
        if (twist.has_value())
        {
            ps.updateVariables(
                {{"vx", twist->vx},
                 {"vy", twist->vy},
                 {"vz", twist->vz},
                 {"wx", twist->wx},
                 {"wy", twist->wy},
                 {"wz", twist->wz}});
        }
        ASSERT_(pose);
        ASSERT_(sf);
        const mrpt::poses::CPose3D robotPose = pose->getMeanVal();

        // If georeferencing is active, express the robot pose in the ENU frame:
        //   robotPose_enu = T_enu_to_map (+) robotPose_local
        const mrpt::poses::CPose3D effectiveRobotPose =
            T_enu_to_map.has_value() ? (*T_enu_to_map + robotPose) : robotPose;

        // Update pose variables (using the effective pose seen by generators):
        ps.updateVariables(
            {{"robot_x", effectiveRobotPose.x()},
             {"robot_y", effectiveRobotPose.y()},
             {"robot_z", effectiveRobotPose.z()},
             {"robot_yaw", effectiveRobotPose.yaw()},
             {"robot_pitch", effectiveRobotPose.pitch()},
             {"robot_roll", effectiveRobotPose.roll()}});
        // The place stored with the keyframe, if any:
        const auto place = KeyframePlace::FromKeyframe(*sf);
        ps.updateVariables({{"place_id", place ? static_cast<double>(place->id) : -1.0}});
        ps.realize();

        // First, search for velocity buffer data: in the keyframe metadata
        // comment, else in any other comment
        bool kfHasVelocityBuffer = false;
        for (const bool labeled : {true, false})
        {
            for (const auto& obs : *sf)
            {
                ASSERT_(obs);
#if defined(MP2P_ICP_HAS_MOLA_IMU_PREINTEGRATION)
                if ((obs->sensorLabel == mp2p_icp::KEYFRAME_METADATA_LABEL) == labeled &&
                    mp2p_icp::update_velocity_buffer_from_obs(ps.localVelocityBuffer, obs))
                {
                    kfHasVelocityBuffer = true;
                }
#else
                (void)labeled;
#endif
            }
            if (kfHasVelocityBuffer)
            {
                break;
            }
        }

        try
        {
            // Next, do the actual sensor data processing:
            for (const auto& obs : *sf)
            {
                ASSERT_(obs);

                // The velocity buffer stored by the odometry already holds every IMU sample
                // of this sweep, from the IMU it de-skewed with. Keyframe IMU readings must
                // not be added to it: they may come from another IMU (e.g. an attitude-only
                // one), and whether they reached the de-skew depended on their order in the
                // keyframe.
                if (kfHasVelocityBuffer && IS_CLASS(*obs, mrpt::obs::CObservationIMU))
                {
                    continue;
                }

                obs->load();

                bool handled = mp2p_icp_filters::apply_generators(
                    generators, *obs, mm, effectiveRobotPose, options.profiler);

                // IMU readings are consumed by the generators only to feed the velocity buffer:
                // they add no map content, so the per-frame filters must not run for them.
                if (!handled || IS_CLASS(*obs, mrpt::obs::CObservationIMU))
                {
                    obs->unload();
                    continue;
                }

                // process it:
                mp2p_icp_filters::apply_filter_pipeline(filters, mm, options.profiler);
                obs->unload();
            }
        }
        catch (const std::exception& e)
        {
            // If the exception msg contains "Assert file existence failed", it's due to missing
            // external files.
            const std::string errMsg = e.what();
            if (errMsg.find("Assert file existence failed") != std::string::npos &&
                !options.throw_on_missing_external_files)
            {
                std::cerr << "[sm2mm] Keyframe #" << curKF
                          << ": skipping observation due to missing external files: "
                          << first_n_lines(errMsg, 3) << "\n";
                continue;
            }
            throw;  // Rethrow other exceptions
        }

#if 0
        // sanity checks:
        for (const auto& [name, map] : mm.layers)
        {
            const auto* pc = mp2p_icp::MapToPointsMap(*map);
            if (!pc) continue;  // not a point map
            const bool sanityPassed = mp2p_icp::pointcloud_sanity_check(*pc);
            ASSERTMSG_(
                sanityPassed,
                mrpt::format(
                    "Sanity check did not pass for layer: '%s'", name.c_str()));
        }
#endif

        processedKFs++;

        // progress bar:
        if (options.showProgressBar)
        {
            const double pc = totalToProcess > 0 ? static_cast<double>(processedKFs) /
                                                       static_cast<double>(totalToProcess)
                                                 : 1.0;

            const double tNow      = mrpt::Clock::nowDouble();
            const double ETA       = pc > 0 ? (tNow - tStart) * (1.0 / pc - 1) : .0;
            const double totalTime = ETA + (tNow - tStart);

            std::cout << "\033[A\33[2KT\r"  // VT100 codes: cursor up and clear line
                      << mrpt::system::progress(pc, 30)
                      << mrpt::format(
                             " %6zu/%6zu (%.02f%%) ETA=%s / T=%s\n", curKF, nKFs, 100 * pc,
                             mrpt::system::formatTimeInterval(ETA).c_str(),
                             mrpt::system::formatTimeInterval(totalTime).c_str());
            std::cout.flush();
        }
    }  // end for each KF.

    // Final optional filtering:
    if (!finalFilters.empty())
    {
        if (options.verbosity <= mrpt::system::LVL_INFO)
        {
            std::cout << "Applying 'final_filters'..." << std::endl;
        }

        mp2p_icp_filters::apply_filter_pipeline(finalFilters, mm, options.profiler);

        if (options.verbosity <= mrpt::system::LVL_INFO)
        {
            std::cout << "Done with 'final_filters'." << std::endl;
        }
    }

    // If georeferencing was provided, tag the output map accordingly.
    // The geodetic reference point is preserved verbatim, but T_enu_to_map is
    // reset to the identity (the map is already in ENU coordinates).
    if (options.georeferencing.has_value())
    {
        mp2p_icp::metric_map_t::Georeferencing outGeoref;
        outGeoref.geo_coord = options.georeferencing->geo_coord;

        // Identity mean pose, but keep the covariance:
        const auto inverse_T_enu_to_map = -options.georeferencing->T_enu_to_map.mean;

        outGeoref.T_enu_to_map = options.georeferencing->T_enu_to_map +
                                 mrpt::poses::CPose3DPDFGaussian(
                                     inverse_T_enu_to_map, mrpt::math::CMatrixDouble66::Zero());

        mm.georeferencing = outGeoref;

        if (options.verbosity <= mrpt::system::LVL_INFO)
        {
            std::cout << "[sm2mm] Output map tagged with georeferencing\n";
        }
    }
}
