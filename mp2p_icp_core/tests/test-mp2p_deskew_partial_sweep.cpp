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
 * @file   test-mp2p_deskew_partial_sweep.cpp
 * @brief  A cloud filtered down to a small part of the sweep must be de-skewed
 *         as the whole sweep is, if FilterDeskew::time_span_layer names it.
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterDeskew.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <optional>
#include <string>

namespace
{
constexpr double HALF_SWEEP = 0.05;  // [s]
constexpr double YAW_RATE   = 3.5;  // [rad/s]
constexpr double STAMP      = 1000.0;  // [s]
constexpr double RANGE      = 10.0;  // [m]

mrpt::maps::CGenericPointsMap::Ptr make_scan(double t_first, double t_last)
{
    auto pts = mrpt::maps::CGenericPointsMap::Create();
    pts->registerField_float(mp2p_icp_filters::POINT_FIELD_TIMESTAMP);

    constexpr int N = 20;
    for (int i = 0; i < N; i++)
    {
        const double t = t_first + (t_last - t_first) * i / (N - 1);
        pts->insertPointFast(static_cast<float>(RANGE), 0, 0);
        pts->insertPointField_float(mp2p_icp_filters::POINT_FIELD_TIMESTAMP, static_cast<float>(t));
    }
    return pts;
}

struct Result
{
    std::optional<double> error;  //!< largest distance [m] of a point to its exact position
    double                moved   = 0;  //!< largest displacement [m] of a point by the filter
    uint64_t              skipped = 0;  //!< FilterDeskew::clouds_without_deskew()
};

/** De-skews the points of the sweep between two times, as if the rest had been filtered out. */
Result run_deskew(
    const mp2p_icp_filters::MotionCompensationMethod method, const std::string& time_span_layer,
    double t_first, double t_last)
{
    // A steady turn, with the attitude known at the start of the sweep, and the velocity one
    // sweep before its middle:
    mp2p_icp::ParameterSource ps;
    auto&                     buf  = ps.localVelocityBuffer;
    buf.parameters.max_time_window = 2.0;
    buf.set_reference_zero_time(STAMP);
    for (int i = -80; i <= 20; i++)
    {
        const double t = STAMP + i * 0.0025;
        buf.add_angular_velocity(t, {0, 0, YAW_RATE});
        buf.add_linear_acceleration(t, {0, 0, 9.81});
    }
    buf.add_orientation(STAMP - HALF_SWEEP, mrpt::math::CMatrixDouble33::Identity());
    buf.add_linear_velocity(STAMP - 2 * HALF_SWEEP, {0, 0, 0});

    mp2p_icp_filters::FilterDeskew deskew;
    deskew.input_pointcloud_layer     = "filtered";
    deskew.in_place                   = true;
    deskew.method                     = method;
    deskew.use_twist_with_imu_methods = false;
    deskew.time_span_layer            = time_span_layer;
    deskew.attachToParameterSource(ps);

    mp2p_icp::metric_map_t m;
    m.layers["raw"]      = make_scan(-HALF_SWEEP, HALF_SWEEP);
    m.layers["filtered"] = make_scan(t_first, t_last);
    deskew.filter(m);

    Result r;
    r.skipped      = deskew.clouds_without_deskew();
    const auto out = m.point_layer("filtered");
    if (!out || out->size() == 0)
    {
        return r;
    }
    const auto* ts = out->getPointsBufferRef_float_field(mp2p_icp_filters::POINT_FIELD_TIMESTAMP);
    double      e  = 0;
    for (size_t i = 0; i < out->size(); i++)
    {
        mrpt::math::TPoint3Df p;
        out->getPoint(i, p.x, p.y, p.z);
        const double                yaw = YAW_RATE * (*ts)[i];
        const mrpt::math::TPoint3Df exact(
            static_cast<float>(RANGE * std::cos(yaw)), static_cast<float>(RANGE * std::sin(yaw)),
            0.0f);
        const double d = (p - exact).norm();
        if (!std::isfinite(d))
        {
            return r;  // no error value: a failure for all the checks
        }
        e = std::max(e, d);

        const mrpt::math::TPoint3Df input(static_cast<float>(RANGE), 0.0f, 0.0f);
        r.moved = std::max<double>(r.moved, (p - input).norm());
    }
    r.error = e;
    return r;
}

/** Either de-skewed, or passed through unchanged and counted. */
int check(const std::string& what, const Result& r, bool deskewed)
{
    const bool ok =
        r.error.has_value() && (deskewed ? (*r.error < 0.01 && r.skipped == 0)
                                         : (*r.error > 1.0 && r.moved == 0 && r.skipped == 1));
    std::cout << (ok ? "[ok]   " : "[FAIL] ") << what << ": error " << r.error.value_or(-1)
              << " m, clouds without de-skew: " << r.skipped << "\n";
    return ok ? 0 : 1;
}
}  // namespace

int main()
{
    int failures = 0;
#if defined(MP2P_ICP_HAS_MOLA_IMU_PREINTEGRATION)
    using Method = mp2p_icp_filters::MotionCompensationMethod;

    constexpr double H = HALF_SWEEP;
    for (const auto method : {Method::IMU, Method::IMUh, Method::IMUt})
    {
        std::cout << mrpt::typemeta::enum2str(method) << ":\n";

        // Only the points of the last part of the sweep are left:
        failures += check("5 % left, raw", run_deskew(method, "raw", 0.8 * H, 0.9 * H), true);
        failures += check("one time left, raw", run_deskew(method, "raw", 0.9 * H, 0.9 * H), true);

        // A window sized after them misses the attitude sample: the cloud is passed through as it
        // was, and counted.
        failures += check("5 % left, default", run_deskew(method, "", 0.8 * H, 0.9 * H), false);
        failures += check(
            "5 % left, missing layer", run_deskew(method, "no_such_layer", 0.8 * H, 0.9 * H),
            false);

        // With the whole sweep, the option makes no difference:
        for (const char* layer : {"", "raw", "no_such_layer"})
        {
            failures += check(
                std::string("whole sweep, '") + layer + "'", run_deskew(method, layer, -H, H),
                true);
        }
    }
#else
    std::cout << "Skipping test: built without mola_imu_preintegration.\n";
#endif
    return failures == 0 ? 0 : 1;
}
