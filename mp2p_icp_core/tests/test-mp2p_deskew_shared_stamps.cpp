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
 * @file   test-mp2p_deskew_shared_stamps.cpp
 * @brief  FilterDeskew: how a point is corrected depends on its own stamp only,
 *         whatever the stamps of the rest of the cloud are.
 */

#include <mp2p_icp/metricmap.h>
#include <mp2p_icp_filters/FilterDeskew.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include <cmath>
#include <iostream>
#include <random>
#include <string>
#include <vector>

namespace
{
using mp2p_icp_filters::MotionCompensationMethod;

constexpr double REF_TIME = 100.0;  // [s] scan reference time

struct Point
{
    mrpt::math::TPoint3Df pt;
    float                 t         = 0;
    float                 intensity = 0;
};
using Cloud = std::vector<Point>;

struct Config
{
    MotionCompensationMethod method   = MotionCompensationMethod::Linear;
    bool                     global   = false;  //!< points_already_global
    bool                     in_place = false;
};

mrpt::maps::CGenericPointsMap::Ptr to_map(const Cloud& cloud)
{
    auto pts = mrpt::maps::CGenericPointsMap::Create();
    pts->registerField_float(mp2p_icp_filters::POINT_FIELD_TIMESTAMP);
    pts->registerField_float(mp2p_icp_filters::POINT_FIELD_INTENSITY);
    for (const auto& p : cloud)
    {
        pts->insertPointFast(p.pt.x, p.pt.y, p.pt.z);
        pts->insertPointField_float(mp2p_icp_filters::POINT_FIELD_TIMESTAMP, p.t);
        pts->insertPointField_float(mp2p_icp_filters::POINT_FIELD_INTENSITY, p.intensity);
    }
    return pts;
}

// IMU readings of a vehicle that turns and accelerates, both changing with time:
void fill_buffer(mp2p_icp::ParameterSource& ps)
{
    auto& buf = ps.localVelocityBuffer;
    // The buffer keeps the last 0.5 s only:
    for (int k = -40; k <= 50; k++)
    {
        const double t = 0.005 * k;
        buf.add_angular_velocity(REF_TIME + t, {0.3 * std::sin(20 * t), 0.2, 1.0 + 5.0 * t});
        buf.add_linear_acceleration(REF_TIME + t, {2.0 * std::cos(15 * t), 0.5, 9.81});
    }
    buf.add_orientation(REF_TIME - 0.05, mrpt::math::CMatrixDouble33::Identity());
    buf.add_linear_velocity(REF_TIME - 0.05, {5.0, 0.1, 0.0});
    buf.set_reference_zero_time(REF_TIME);
}

// De-skews `cloud`, a part of `sweep` or all of it.
Cloud run(const Config& c, const Cloud& cloud, const mrpt::maps::CGenericPointsMap::Ptr& sweep)
{
    mp2p_icp::ParameterSource ps;
    fill_buffer(ps);

    mp2p_icp_filters::FilterDeskew deskew;
    deskew.input_pointcloud_layer  = "in";
    deskew.output_pointcloud_layer = "out";
    deskew.time_span_layer         = "sweep";
    deskew.method                  = c.method;
    deskew.in_place                = c.in_place;
    deskew.twist                   = mrpt::math::TTwist3D(5.0, 0.1, -0.2, 0.1, -0.3, 1.5);
    deskew.points_already_global   = c.global;
    if (c.global)
    {
        deskew.robot_pose = mrpt::math::TPose3D(10.0, -20.0, 3.0, 0.5, -0.1, 0.2);
    }
    deskew.attachToParameterSource(ps);

    mp2p_icp::metric_map_t m;
    m.layers["in"]    = to_map(cloud);
    m.layers["sweep"] = sweep;
    deskew.filter(m);

    const auto  out = m.point_layer(c.in_place ? "in" : "out");
    const auto* ts  = out->getPointsBufferRef_float_field(mp2p_icp_filters::POINT_FIELD_TIMESTAMP);
    const auto* is  = out->getPointsBufferRef_float_field(mp2p_icp_filters::POINT_FIELD_INTENSITY);
    ASSERT_(ts && is);
    ASSERT_EQUAL_(out->size(), cloud.size());
    ASSERT_EQUAL_(deskew.clouds_without_deskew(), 0U);

    Cloud ret(out->size());
    for (std::size_t i = 0; i < ret.size(); i++)
    {
        out->getPoint(i, ret[i].pt.x, ret[i].pt.y, ret[i].pt.z);
        ret[i].t         = (*ts)[i];
        ret[i].intensity = (*is)[i];
    }
    return ret;
}

mrpt::math::TPoint3Df random_point(std::mt19937& rng)
{
    std::uniform_real_distribution<float> dist(-50.0f, 50.0f);

    mrpt::math::TPoint3Df p;
    p.x = dist(rng);
    p.y = dist(rng);
    p.z = dist(rng);
    return p;
}

Cloud make_cloud(const std::vector<float>& stamps)
{
    std::mt19937 rng(1234);
    Cloud        cloud;
    for (const float t : stamps)
    {
        cloud.push_back({random_point(rng), t, static_cast<float>(cloud.size())});
    }
    return cloud;
}

// A spinning LiDAR, ring by ring: the points of a firing share their stamp.
std::vector<float> stamps_by_rings()
{
    std::vector<float> ts;
    for (int ring = 0; ring < 32; ring++)
    {
        for (int col = 0; col < 256; col++)
        {
            ts.push_back(-0.05f + 0.1f * static_cast<float>(col) / 255.0f);
        }
    }
    return ts;
}

// One stamp per point, in no order:
std::vector<float> stamps_all_different()
{
    std::mt19937                          rng(99);
    std::uniform_real_distribution<float> dist(-0.05f, 0.05f);
    std::vector<float>                    ts(20000);
    for (auto& t : ts)
    {
        t = dist(rng);
    }
    return ts;
}

// Almost all the stamps within a very small part of the time span:
std::vector<float> stamps_with_outlier()
{
    std::mt19937                          rng(5);
    std::uniform_real_distribution<float> dist(0.0f, 1e-5f);
    std::vector<float>                    ts(5000);
    for (auto& t : ts)
    {
        t = dist(rng);
    }
    ts[1000] = 0.2f;
    return ts;
}

bool same(const mrpt::math::TPoint3Df& a, const mrpt::math::TPoint3Df& b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

// Compares the points of a cloud with the result of passing each one through the
// filter in a cloud with just another point.
void check(const std::string& name, const Config& c, const Cloud& cloud)
{
    const auto sweep = to_map(cloud);
    const auto all   = run(c, cloud, sweep);

    std::size_t moved = 0;
    for (std::size_t i = 0; i < cloud.size(); i++)
    {
        ASSERT_EQUAL_(all[i].intensity, cloud[i].intensity);

        // Only some of them, since each one integrates the IMU again:
        if (i % 13 != 0)
        {
            continue;
        }

        Point other = cloud[i];
        other.t     = cloud[i].t > 0 ? -0.05f : 0.05f;

        const auto alone = run(c, {other, cloud[i]}, sweep);
        ASSERTMSG_(
            same(all[i].pt, alone[1].pt),
            mrpt::format(
                "point %zu, t=%f: %s in the cloud, %s alone", i, cloud[i].t,
                all[i].pt.asString().c_str(), alone[1].pt.asString().c_str()));

        moved += same(all[i].pt, cloud[i].pt) ? 0 : 1;
    }
    ASSERT_GT_(moved, cloud.size() / 13 / 2);

    std::cout << "[OK ] " << name << "\n";
}

void check_all(const std::string& name, const std::vector<float>& stamps)
{
    const Cloud cloud = make_cloud(stamps);

    for (const auto method :
         {MotionCompensationMethod::Linear, MotionCompensationMethod::IMU,
          MotionCompensationMethod::IMUh, MotionCompensationMethod::IMUt})
    {
        const auto s =
            name + ", " + mrpt::typemeta::TEnumType<MotionCompensationMethod>::value2name(method);

        check(s, {method, false, false}, cloud);
        check(s + ", in place", {method, false, true}, cloud);
        check(s + ", global points", {method, true, false}, cloud);
    }
}

// Points at the origin are "no return" and must stay there:
void check_origin()
{
    auto cloud   = make_cloud(stamps_by_rings());
    cloud[70].pt = {0, 0, 0};

    for (const bool in_place : {false, true})
    {
        const auto out =
            run({MotionCompensationMethod::IMU, false, in_place}, cloud, to_map(cloud));
        ASSERT_(same(out[70].pt, cloud[70].pt));
        ASSERT_(!same(out[71].pt, cloud[71].pt));
    }
    std::cout << "[OK ] points at the origin\n";
}
}  // namespace

int main()
{
    try
    {
        check_all("shared stamps", stamps_by_rings());
        check_all("different stamps", stamps_all_different());
        check_all("close stamps", stamps_with_outlier());
        check_origin();
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[FAIL] " << e.what() << "\n";
        return 1;
    }
}
