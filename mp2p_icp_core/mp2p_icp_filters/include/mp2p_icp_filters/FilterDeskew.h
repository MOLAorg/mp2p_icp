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
 * @file   FilterDeskew.h
 * @brief  Deskew (motion compensate) a pointcloud from a moving LIDAR
 * @author Jose Luis Blanco Claraco
 * @date   Dec 13, 2023
 */

#pragma once

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterBase.h>
#include <mp2p_icp_filters/PointCloudToVoxelGrid.h>
#include <mp2p_icp_filters/PointCloudToVoxelGridSingle.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/math/TTwist3D.h>
#include <mrpt/typemeta/TEnumType.h>

#include <cstdint>

namespace mp2p_icp_filters
{
/** Enum to select the pointcloud motion compensation method in FilterDeskew.
 *
 * Refer to mathematical description for each method in the paper [TO-DO].
 *
 * \ingroup mp2p_icp_filters_grp
 */
enum class MotionCompensationMethod : uint8_t
{
    /** No compensation: all points are considered to be at vehicle pose for `reference_time`=0 */
    None = 0,
    /** Constant linear and angular velocity model to interpolate between key-frames */
    Linear,
    /** IMU-based integration between IMU frames using Euler integration of constant linear
       acceleration and angular velocity */
    IMU,
    /** IMU-based integration between IMU frames using (h) higher-order terms: constant jerk and
     * angular acceleration */
    IMUh,
    /** IMU-based integration between IMU frames using (t) trapezoidal integration of constant
     * linear acceleration and angular velocity */
    IMUt
};

/** Builds a new layer with a deskewed (motion compensated) version of an
 *  input pointcloud from a moving LIDAR, where points are time-stamped.
 *
 * Important notes:
 * - The relative timestamp `t` field of each point is assumed to be in seconds since the
 *   reference time point, which can be the start or middle point of the scan. This can be
 *   controlled by adding a FilterAdjustTimestamps before this block.
 *
 * - The input layer must contain a point cloud of type mrpt::maps::CGenericPointsMap
 *   so timestamps are present.
 *
 * - If the input layer is of a different type, or the `t` field is missing,
 *   an exception will be thrown by default, unless the option
 *   `silently_ignore_no_timestamps` is set to `true`, in which case the input
 *   cloud will be just moved forward to the output.
 *
 * \ingroup mp2p_icp_filters_grp
 */
class FilterDeskew : public mp2p_icp_filters::FilterBase
{
    DEFINE_MRPT_OBJECT(FilterDeskew, mp2p_icp_filters)
   public:
    FilterDeskew();

   protected:
    /** Parameters:
     *
     * \code
     * params:
     *   input_pointcloud_layer: 'raw'
     *   output_pointcloud_layer: 'deskewed'
     *   method: 'MotionCompensationMethod::Linear'
     *   #in_place: true   # Set to true for the output layer to be the same input layer
     *   # silently_ignore_no_timestamps: false
     *   # These (vx,...,wz) are variable names that must be defined via the
     *   # mp2p_icp::Parameterizable API to update them dynamically.
     *   twist: [vx,vy,vz,wx,wy,wz]
     *   # IMU methods: false to use the buffer's velocity sample at its own stamp
     *   # use_twist_with_imu_methods: true
     *   # IMU methods: layer that gives the time span of the sweep (default: the input layer)
     *   # time_span_layer: 'raw'
     * \endcode
     *
     */
    void initialize_filter(const mrpt::containers::yaml& c) override;

   public:
    // See docs in FilterBase
    void filter(mp2p_icp::metric_map_t& inOut) const override;

    /** An input layer, from which to read input points
     *  Points must be already in the vehicle frame.
     */
    std::string input_pointcloud_layer = mp2p_icp::metric_map_t::PT_LAYER_RAW;

    /** If set to `true` to deskew directly on the same input layer, so no new map is created  */
    bool in_place = false;

    /** The output point cloud layer name, required unless `in_place` is `true` */
    std::string output_pointcloud_layer;

    /** The class name for output layer if it does not exist and needs to be
     * created */
    std::string output_layer_class = "mrpt::maps::CGenericPointsMap";

    /** Whether to skip throwing an exception if the input layer does not
     * contain timestamps.
     */
    bool silently_ignore_no_timestamps = false;

    /** If enabled (true), the constant `twist` field is ignored and the precise twist trajectory
     *  is retrieved from the LocalVelocityBuffer from the ParameterSource attached to this block.
     */
    MotionCompensationMethod method = MotionCompensationMethod::Linear;

    /** The velocity (linear and angular) of the vehicle in the local
     * vehicle frame. See FilterDeskew::initialize for an example of how
     * to define it via dynamic variables.
     * Required for `method=MotionCompensationMethod::Linear`. For the IMU-based methods it is
     * optional: if defined (and `use_twist_with_imu_methods` is true, or as a fallback, see
     * there), its linear part is the vehicle velocity at the scan reference time
     * (t=0), from which the IMU readings are integrated, instead of the most recent velocity
     * sample in the LocalVelocityBuffer. Its angular part is not used by those methods (the
     * gyroscope is).
     */
    std::optional<mrpt::math::TTwist3D> twist;

    /** If input points are already in global coordinates (as in the context of sm2mm) set to true
     * and then fill in `robot_pose` */
    bool points_already_global = false;

    /** Only used when `points_already_global` is `true` */
    mrpt::math::TPose3D robot_pose;

    /// Accelerometer bias (in sensor frame coordinates)
    mrpt::math::TVector3D bias_acc{0, 0, 0};

    /// Gyroscope bias (in sensor frame coordinates)
    mrpt::math::TVector3D bias_gyro{0, 0, 0};

    /// Gravity vector (in global frame)
    mrpt::math::TVector3D gravity_vector{0, 0, -9.81};

    /** If set to `true`, accelerometer readings are completely ignored during IMU-based path
     * integration.  Rotation (gyroscope) and the initial velocity seed are still used, so the
     * trajectory is reconstructed with a **gyroscope-only, constant-velocity-between-frames**
     * model.
     *
     * This is useful when the lever arm between `base_link` and the IMU/LiDAR is large and
     * the accelerometer correction is noisier than a simple constant-velocity assumption.
     * Has no effect when `method` is `Linear` or `None`.
     */
    bool ignore_accelerometer = false;

    /** Whether the IMU-based methods take the linear part of `twist` as the
     * velocity at the scan reference time (t=0), replacing the velocity samples
     * of the LocalVelocityBuffer. This is the default, for compatibility.
     *
     * If `false`, the IMU-based methods take the velocity sample of the
     * LocalVelocityBuffer closest to the end of the sample window, at its own
     * stamp, and the IMU readings are integrated from there. A velocity estimated
     * some time before the scan (e.g. at the previous scan, by a state estimator)
     * is then carried to the scan with the IMU, instead of being applied as if it
     * were current. With `ignore_accelerometer`, that velocity is only rotated
     * with the gyroscope, not changed. The sample window spans twice the scan
     * time span (see `time_span_layer`) around t=0: if it holds no velocity sample, a defined
     * `twist` is used at t=0 as with `true` (with a throttled warning).
     *
     * Carrying the velocity sample into the frame of t=0 requires
     * mola_imu_preintegration newer than 3.0.1.
     */
    bool use_twist_with_imu_methods = true;

    /** IMU-based methods: the layer whose per-point times give the time span of the sweep, which
     * sets the window of samples taken from the LocalVelocityBuffer. If empty (default), those of
     * the input layer.
     *
     * Set it to the unfiltered cloud (e.g. "raw") if the input layer was already filtered, for
     * instance by range: the points left may cover a small part of the sweep, and a window sized
     * after them may hold neither the attitude nor the velocity sample that the integration starts
     * from, so the scan would not be de-skewed at all.
     */
    std::string time_span_layer;

    /** Number of clouds that an IMU-based method has passed through without any de-skew because the
     * motion could not be reconstructed: the window did not hold the samples needed, or the
     * integration failed. Clouds without per-point times, or with one single time for the whole
     * sweep, are not counted. The warning for that is throttled, so it cannot be counted from the
     * log. */
    [[nodiscard]] uint64_t clouds_without_deskew() const { return clouds_without_deskew_; }

   private:
    /** Not atomic: an instance must not filter from several threads at once. */
    mutable uint64_t clouds_without_deskew_ = 0;
};

/// Defined in versions that have FilterDeskew::clouds_without_deskew()
#define MP2P_ICP_HAS_DESKEW_SKIP_COUNT 1

/** @} */

}  // namespace mp2p_icp_filters

MRPT_ENUM_TYPE_BEGIN_NAMESPACE(mp2p_icp_filters, mp2p_icp_filters::MotionCompensationMethod)
MRPT_FILL_ENUM(MotionCompensationMethod::None);
MRPT_FILL_ENUM(MotionCompensationMethod::Linear);
MRPT_FILL_ENUM(MotionCompensationMethod::IMU);
MRPT_FILL_ENUM(MotionCompensationMethod::IMUh);
MRPT_FILL_ENUM(MotionCompensationMethod::IMUt);
MRPT_ENUM_TYPE_END()
