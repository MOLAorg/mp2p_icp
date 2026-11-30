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
 * @file   test-mp2p_level_by_place.cpp
 * @brief  Unit tests for simple-map partitions and leveling by place
 */

#include <mp2p_icp/keyframe_metadata.h>
#include <mp2p_icp_filters/estimate_up_from_normals.h>
#include <mp2p_icp_filters/level_by_place.h>
#include <mp2p_icp_filters/simplemap_partition.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/system/filesystem.h>

#if defined(MP2P_TEST_HAS_TBB)
#include <tbb/global_control.h>
#endif

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <set>

using namespace mp2p_icp_filters;

namespace
{
using Pts = std::vector<mrpt::math::TPoint3D>;

// Surfaces of an axis-aligned box room, every 10 cm
Pts room(double x0, double x1, double y0, double y1, double z0, double z1)
{
    constexpr double step = 0.1;
    Pts              pts;
    for (double x = x0; x <= x1 + 1e-9; x += step)
    {
        for (double y = y0; y <= y1 + 1e-9; y += step)
        {
            pts.emplace_back(x, y, z0);
            pts.emplace_back(x, y, z1);
        }
    }
    for (double z = z0 + step; z < z1 - 1e-9; z += step)
    {
        for (double x = x0; x <= x1 + 1e-9; x += step)
        {
            pts.emplace_back(x, y0, z);
            pts.emplace_back(x, y1, z);
        }
        for (double y = y0; y <= y1 + 1e-9; y += step)
        {
            pts.emplace_back(x0, y, z);
            pts.emplace_back(x1, y, z);
        }
    }
    return pts;
}

// A keyframe at `pose` seeing `world` from a sensor at `sensorPose` on it,
// optionally with a copy of the points in the vehicle frame (identity pose)
void addKeyframe(
    mrpt::maps::CSimpleMap& sm, const Pts& world, const mrpt::poses::CPose3D& pose, double t,
    const mrpt::poses::CPose3D& sensorPose = {}, bool vehicleFrameCopy = false)
{
    auto       pc     = mrpt::maps::CSimplePointsMap::Create();
    const auto sensor = pose + sensorPose;
    for (const auto& w : world)
    {
        const auto l = sensor.inverseComposePoint(w);
        pc->insertPoint(static_cast<float>(l.x), static_cast<float>(l.y), static_cast<float>(l.z));
    }
    auto obs         = mrpt::obs::CObservationPointCloud::Create();
    obs->timestamp   = mrpt::Clock::fromDouble(t);
    obs->sensorLabel = "lidar";
    obs->sensorPose  = sensorPose;
    obs->pointcloud  = pc;
    auto sf          = mrpt::obs::CSensoryFrame::Create();
    sf->insert(obs);
    if (vehicleFrameCopy)
    {
        auto copy = mrpt::maps::CSimplePointsMap::Create();
        for (const auto& w : world)
        {
            const auto l = pose.inverseComposePoint(w);
            copy->insertPoint(
                static_cast<float>(l.x), static_cast<float>(l.y), static_cast<float>(l.z));
        }
        auto c         = mrpt::obs::CObservationPointCloud::Create();
        c->timestamp   = obs->timestamp;
        c->sensorLabel = "deskewed";
        c->pointcloud  = copy;
        sf->insert(c);
    }
    auto pdf  = mrpt::poses::CPose3DPDFGaussian::Create();
    pdf->mean = pose;
    sm.insert(pdf, sf);
}

// Two rooms side by side with a thin common wall (both faces in one voxel),
// visited A, B, A: the two visits of A must share a submap, B another one.
void test_partition_two_rooms(bool oriented)
{
    const Pts roomA = room(0.0, 8.0, 0.0, 6.0, 0.0, 3.0);
    const Pts roomB = room(8.1, 16.0, 0.0, 6.0, 0.0, 3.0);

    mrpt::maps::CSimpleMap sm;
    double                 t = 0;
    for (int k = 0; k < 15; k++, t += 1)
    {
        addKeyframe(sm, roomA, mrpt::poses::CPose3D(1.0 + 0.4 * k, 3.0, 1.2, 0, 0, 0), t);
    }
    for (int k = 0; k < 15; k++, t += 1)
    {
        addKeyframe(sm, roomB, mrpt::poses::CPose3D(9.0 + 0.4 * k, 3.0, 1.2, 0, 0, 0), t);
    }
    for (int k = 0; k < 15; k++, t += 1)
    {
        addKeyframe(sm, roomA, mrpt::poses::CPose3D(6.8 - 0.4 * k, 2.5, 1.2, 0, 0, 0), t);
    }

    SimplemapPartitionParams p;
    p.sample_distance         = 1.0;
    p.signature.oriented      = oriented;
    p.partition.min_part_size = 3;
    const auto part           = partition_simplemap(sm, p);
    ASSERT_EQUAL_(part.keyframe_count(), sm.size());

    // Largest similarity between a node of A and a node of B:
    double crossAB = 0;
    for (const auto& e : part.node_edges)
    {
        const bool aInB = part.node_keyframe[e.i] >= 15 && part.node_keyframe[e.i] < 30;
        const bool bInB = part.node_keyframe[e.j] >= 15 && part.node_keyframe[e.j] < 30;
        if (aInB != bInB)
        {
            crossAB = std::max(crossAB, e.w);
        }
    }
    std::cout << "two rooms, oriented=" << oriented << ": " << part.submap_count()
              << " submaps, largest A-B similarity " << crossAB << "\n";

    if (!oriented)
    {
        // The wall voxels are seen from both rooms: some similarity is left
        ASSERT_GT_(crossAB, 0.0);
        return;
    }
    // Different sides of the wall are different content:
    ASSERT_EQUAL_(crossAB, 0.0);
    ASSERT_EQUAL_(part.submap_count(), 2UL);
    for (size_t k = 0; k < sm.size(); k++)
    {
        const bool inB = k >= 15 && k < 30;
        ASSERT_EQUAL_(part.keyframe_submap[k], inB ? 1U : 0U);
    }

    // Places stored in the keyframes, and the partition read back from them:
    {
        auto       withPlaces = sm;
        const auto hash       = partition_params_hash(p);
        write_keyframe_places(withPlaces, part, hash);
        // The input map is not changed:
        ASSERT_(!KeyframePlace::FromKeyframe(*sm.get(0).sf));
        for (size_t k = 0; k < withPlaces.size(); k++)
        {
            const auto place = KeyframePlace::FromKeyframe(*withPlaces.get(k).sf);
            ASSERT_(place);
            ASSERT_EQUAL_(place->id, part.keyframe_submap[k]);
            ASSERT_EQUAL_(place->flags, 0U);
            ASSERT_EQUAL_(place->params_hash, hash);
        }
        const auto back = simplemap_partition_from_places(withPlaces, p);
        ASSERT_(back.keyframe_submap == part.keyframe_submap);
        ASSERT_(back.node_keyframe == part.node_keyframe);
        ASSERT_(back.node_submap == part.node_submap);
        ASSERT_(back.node_voxels == part.node_voxels);
        ASSERT_EQUAL_(back.node_edges.size(), part.node_edges.size());
        for (size_t e = 0; e < back.node_edges.size(); e++)
        {
            ASSERT_EQUAL_(back.node_edges[e].i, part.node_edges[e].i);
            ASSERT_EQUAL_(back.node_edges[e].j, part.node_edges[e].j);
            ASSERT_EQUAL_(back.node_edges[e].w, part.node_edges[e].w);
        }
        ASSERT_(back.keyframe_links == part.keyframe_links);
        ASSERT_((back.submap_ids == std::vector<uint32_t>{0, 1}));
        ASSERT_((back.submap_flags == std::vector<uint32_t>{0, 0}));

        // Stable ids and flags (as a live partition writes them), sparse ids,
        // and keyframes without a place:
        auto withIds         = part;
        withIds.submap_ids   = {7, 3};
        withIds.submap_flags = {
            SimplemapPartition::SUBMAP_CLOSED,
            SimplemapPartition::SUBMAP_UNCLEAR | SimplemapPartition::SUBMAP_CLOSED};
        write_keyframe_places(withPlaces, withIds, 0);
        const auto y = mp2p_icp::get_keyframe_metadata(*withPlaces.get(0).sf);
        ASSERT_(y && (*y)["place"]["flags"].isSequence());
        ASSERT_EQUAL_((*y)["place"]["flags"].asSequence().size(), 1UL);
        const auto first = KeyframePlace::FromKeyframe(*withPlaces.get(0).sf);
        ASSERT_(first && first->id == 7 && first->flags == SimplemapPartition::SUBMAP_CLOSED);
        // A keyframe of the second submap loses its place: it takes that of its
        // neighbor in the sequence.
        {
            auto& kf = withPlaces.get(20);
            auto  sf = std::make_shared<mrpt::obs::CSensoryFrame>(*kf.sf);
            mp2p_icp::set_keyframe_metadata(*sf, KEYFRAME_PLACE_KEY, mrpt::containers::yaml());
            kf.sf = sf;
        }
        const auto backIds = simplemap_partition_from_places(withPlaces, p);
        // Submaps in increasing id order:
        ASSERT_((backIds.submap_ids == std::vector<uint32_t>{3, 7}));
        ASSERT_(
            (backIds.submap_flags ==
             std::vector<uint32_t>{
                 SimplemapPartition::SUBMAP_UNCLEAR | SimplemapPartition::SUBMAP_CLOSED,
                 SimplemapPartition::SUBMAP_CLOSED}));
        for (size_t k = 0; k < sm.size(); k++)
        {
            ASSERT_EQUAL_(backIds.keyframe_submap[k], 1U - part.keyframe_submap[k]);
        }

        // A place none of whose keyframes is sampled as a node gets a node, so
        // its estimate reaches the up field:
        {
            size_t lone = 0;
            while (std::find(part.node_keyframe.begin(), part.node_keyframe.end(), lone) !=
                   part.node_keyframe.end())
            {
                lone++;
            }
            ASSERT_LT_(lone, sm.size());
            auto&         kf = withPlaces.get(lone);
            auto          sf = std::make_shared<mrpt::obs::CSensoryFrame>(*kf.sf);
            KeyframePlace pl;
            pl.id = 99;
            mp2p_icp::set_keyframe_metadata(*sf, KEYFRAME_PLACE_KEY, pl.to_yaml());
            kf.sf           = sf;
            const auto with = simplemap_partition_from_places(withPlaces, p);
            const auto s99  = static_cast<uint32_t>(
                std::find(with.submap_ids.begin(), with.submap_ids.end(), 99U) -
                with.submap_ids.begin());
            ASSERT_LT_(s99, with.submap_ids.size());
            ASSERT_EQUAL_(with.node_keyframe.size(), part.node_keyframe.size() + 1);
            ASSERT_(
                std::find(with.node_submap.begin(), with.node_submap.end(), s99) !=
                with.node_submap.end());
        }

        // Unknown flags, of any type, are ignored; the hash covers the graph
        // options only
        {
            const auto md = mrpt::containers::yaml::FromText(
                "place:\n  id: 4\n  flags: [closed, 3, {a: 1}, future]\n  params_hash: 9\n");
            const auto pl = KeyframePlace::FromMetadata(md);
            ASSERT_(pl && pl->id == 4 && pl->flags == SimplemapPartition::SUBMAP_CLOSED);
            ASSERT_(!KeyframePlace::FromMetadata(
                mrpt::containers::yaml::FromText("place:\n  id: 4294967296\n")));
            auto q                       = p;
            q.partition.max_cut_contrast = 0.5;
            q.partition.max_ncut         = 0.4;
            ASSERT_EQUAL_(partition_params_hash(q), partition_params_hash(p));
            q.sample_distance = p.sample_distance + 1;
            ASSERT_(partition_params_hash(q) != partition_params_hash(p));
        }

        // Without any place:
        bool thrown = false;
        try
        {
            (void)simplemap_partition_from_places(sm, p);
        }
        catch (const std::exception&)
        {
            thrown = true;
        }
        ASSERT_(thrown);
    }

    // The public signature and node rule are the ones partition_simplemap() uses:
    {
        KeyframeOverlapGraph  g(p.graph);
        const auto            pipeline = decimated_keyframes_pipeline(p.decimation_voxel);
        mrpt::poses::CPose3D  last;
        std::vector<uint32_t> nodes;
        for (size_t k = 0; k < sm.size(); k++)
        {
            const auto& [pose, sf, twist] = sm.get(k);
            const auto robot              = pose->getMeanVal();
            if (k > 0 && !keyframe_is_node(last, robot, p))
            {
                continue;
            }
            last = robot;
            nodes.push_back(static_cast<uint32_t>(k));
            g.add_node(keyframe_signature_from_observations(*sf, robot, pipeline, p.signature));
        }
        ASSERT_(nodes == part.node_keyframe);
        ASSERT_EQUAL_(g.edges().size(), part.node_edges.size());
        for (size_t e = 0; e < g.edges().size(); e++)
        {
            ASSERT_EQUAL_(g.edges()[e].i, part.node_edges[e].i);
            ASSERT_EQUAL_(g.edges()[e].j, part.node_edges[e].j);
            ASSERT_EQUAL_(g.edges()[e].w, part.node_edges[e].w);
        }
    }

    // Same result with a single thread:
#if defined(MP2P_TEST_HAS_TBB)
    {
        tbb::global_control one(tbb::global_control::max_allowed_parallelism, 1);
        const auto          single = partition_simplemap(sm, p);
        ASSERT_(single.keyframe_submap == part.keyframe_submap);
        ASSERT_(single.node_submap == part.node_submap);
        ASSERT_EQUAL_(single.node_edges.size(), part.node_edges.size());
        for (size_t e = 0; e < single.node_edges.size(); e++)
        {
            ASSERT_EQUAL_(single.node_edges[e].w, part.node_edges[e].w);
        }
    }
#endif
}

// Two storeys, one above the other, a thin slab between them: the ceiling
// below and the floor above fall in the same voxels but face away, and walls
// crossing the slab are above one sensor and below the other. The keyframe
// pose is `base` above each floor, and the sensor 1.2 m above the floor.
void test_partition_two_floors(double base)
{
    const Pts                  lower = room(0.0, 10.0, 0.0, 6.0, 0.0, 2.6);
    const Pts                  upper = room(0.0, 10.0, 0.0, 6.0, 2.7, 5.3);
    const mrpt::poses::CPose3D sensorPose(0, 0, 1.2 - base, 0, 0, 0);

    mrpt::maps::CSimpleMap sm;
    double                 t = 0;
    for (int k = 0; k < 20; k++, t += 1)
    {
        addKeyframe(
            sm, lower, mrpt::poses::CPose3D(1.0 + 0.4 * k, 3.0, base, 0, 0, 0), t, sensorPose);
    }
    for (int k = 0; k < 20; k++, t += 1)
    {
        addKeyframe(
            sm, upper, mrpt::poses::CPose3D(9.0 - 0.4 * k, 3.0, 2.7 + base, 0, 0, 0), t,
            sensorPose);
    }
    for (int k = 0; k < 20; k++, t += 1)
    {
        addKeyframe(
            sm, lower, mrpt::poses::CPose3D(1.2 + 0.4 * k, 2.5, base, 0, 0, 0), t, sensorPose);
    }
    SimplemapPartitionParams p;
    p.sample_distance         = 1.0;
    p.partition.min_part_size = 3;
    const auto part           = partition_simplemap(sm, p);

    // No content is shared across the slab:
    for (const auto& e : part.node_edges)
    {
        const auto up = [](uint32_t kf) { return kf >= 20 && kf < 40; };
        ASSERT_(up(part.node_keyframe[e.i]) == up(part.node_keyframe[e.j]));
    }
    ASSERT_EQUAL_(part.submap_count(), 2UL);
    for (size_t k = 0; k < sm.size(); k++)
    {
        const bool upperFloor = k >= 20 && k < 40;
        ASSERT_EQUAL_(part.keyframe_submap[k], upperFloor ? 1U : 0U);
    }
}

mrpt::math::TVector3D upTilted(double pitchDeg, double rollDeg)
{
    const auto R = mrpt::poses::CPose3D::FromYawPitchRoll(
        0.0, mrpt::DEG2RAD(pitchDeg), mrpt::DEG2RAD(rollDeg));
    return R.rotateVector({0, 0, 1});
}

// A constant up: the positions rotate rigidly about the first one
void test_constant_up_is_rigid()
{
    std::vector<mrpt::poses::CPose3D> poses;
    for (int k = 0; k < 50; k++)
    {
        const double a = 0.2 * k;
        poses.emplace_back(10 * std::cos(a), 10 * std::sin(a), 0.05 * k, a, 0, 0);
    }
    const auto                         up = upTilted(1.5, -0.7);
    std::vector<mrpt::math::TVector3D> ups(poses.size(), up);
    const std::vector<WeightedEdge>    links = {{3, 40, 5.0}, {10, 30, 2.0}};
    const auto                         res   = level_poses_by_place(poses, ups, links);

    const auto C = rotation_aligning_up_to_z(up);
    for (size_t k = 0; k < poses.size(); k++)
    {
        const auto expected = poses[0].translation() +
                              C.rotateVector(poses[k].translation() - poses[0].translation());
        ASSERT_LT_((res.poses[k].translation() - expected).norm(), 1e-9);
        const auto Rexp = C.getRotationMatrix().asEigen() * poses[k].getRotationMatrix().asEigen();
        ASSERT_LT_((res.poses[k].getRotationMatrix().asEigen() - Rexp).norm(), 1e-9);
    }
    ASSERT_LT_(res.sequential_residual_max, 1e-9);
    ASSERT_LT_(res.link_residual_max, 1e-9);
}

// Out through place A into place B and back through A, each place with its
// own tilt. Leveled by place, the two visits of A keep their relative
// position; an integration in time order separates them.
void test_revisit_consistency()
{
    std::vector<mrpt::poses::CPose3D>  poses;
    std::vector<double>                times;
    std::vector<mrpt::math::TVector3D> ups;
    const auto                         upA   = upTilted(2.0, 0.5);
    const auto                         upB   = upTilted(-1.0, 1.5);
    const auto                         place = [&](double y) { return y < 10.0 ? upA : upB; };
    for (int k = 0; k <= 40; k++)  // out: y = 0..20
    {
        poses.emplace_back(0.0, 0.5 * k, 0.0, mrpt::DEG2RAD(90.0), 0, 0);
    }
    for (int k = 39; k >= 0; k--)  // back: y = 19.5..0, 0.2 m aside
    {
        poses.emplace_back(0.2, 0.5 * k, 0.0, mrpt::DEG2RAD(-90.0), 0, 0);
    }
    for (size_t k = 0; k < poses.size(); k++)
    {
        times.push_back(static_cast<double>(k));
        ups.push_back(place(poses[k].y()));
    }
    // Links between the two visits of each spot:
    std::vector<WeightedEdge> links;
    for (uint32_t k = 0; k < 40; k++)
    {
        links.push_back({k, static_cast<uint32_t>(poses.size() - 1 - k), 10.0});
    }
    const auto res = level_poses_by_place(poses, ups, links);

    // The split of each revisit pair: the change of its height difference
    double maxSplit = 0;
    for (const auto& l : links)
    {
        if (poses[l.i].y() >= 10.0)
        {
            continue;  // only place A
        }
        const double split =
            (res.poses[l.j].z() - res.poses[l.i].z()) - (poses[l.j].z() - poses[l.i].z());
        // A rigid rotation of a 0.2 m offset, at most:
        const double rigid =
            std::abs(rotation_aligning_up_to_z(upA)
                         .rotateVector(poses[l.j].translation() - poses[l.i].translation())
                         .z);
        maxSplit = std::max(maxSplit, std::abs(split) - rigid);
    }
    std::cout << "revisit split beyond the rigid part (by place): " << maxSplit * 1e3 << " mm\n";
    ASSERT_LT_(maxSplit, 1e-4);

    // Time windows of the same ups separate the visits:
    std::vector<UpSample> samples = {{20.0, upA}, {40.0, upB}, {60.0, upA}};
    const auto            byTime  = level_poses_from_up(times, poses, samples);
    double                maxTime = 0;
    for (const auto& l : links)
    {
        if (poses[l.i].y() < 10.0)
        {
            maxTime = std::max(
                maxTime,
                std::abs((byTime[l.j].z() - byTime[l.i].z()) - (poses[l.j].z() - poses[l.i].z())));
        }
    }
    std::cout << "revisit split (by time): " << maxTime * 1e3 << " mm\n";
    ASSERT_GT_(maxTime, 1e-3);

    // A dense path at the keyframe times moves with the keyframes:
    const auto dense = level_path_by_place(times, poses, times, poses, res.poses, ups);
    for (size_t k = 0; k < poses.size(); k++)
    {
        ASSERT_LT_((dense[k].translation() - res.poses[k].translation()).norm(), 1e-9);
    }
    // ...and between keyframes it stays between them:
    const std::vector<double>               tMid = {10.5};
    const std::vector<mrpt::poses::CPose3D> pMid = {mrpt::poses::CPose3D(0.0, 5.25, 0.0, 0, 0, 0)};
    const auto mid = level_path_by_place(tMid, pMid, times, poses, res.poses, ups);
    const auto avg = (res.poses[10].translation() + res.poses[11].translation()) * 0.5;
    ASSERT_LT_((mid[0].translation() - avg).norm(), 1e-9);
}

// Two sensors at the same place give the signature of all their points: a
// keyframe split into two observations partitions as the whole one
void test_two_observations_same_sensor()
{
    const Pts              roomA = room(0.0, 8.0, 0.0, 6.0, 0.0, 3.0);
    mrpt::maps::CSimpleMap one;
    mrpt::maps::CSimpleMap two;
    for (int k = 0; k < 15; k++)
    {
        const mrpt::poses::CPose3D pose(1.0 + 0.4 * k, 3.0, 1.2, 0, 0, 0);
        addKeyframe(one, roomA, pose, k);
        auto a = mrpt::maps::CSimplePointsMap::Create();
        auto b = mrpt::maps::CSimplePointsMap::Create();
        for (size_t i = 0; i < roomA.size(); i++)
        {
            const auto l = pose.inverseComposePoint(roomA[i]);
            (i % 2 ? a : b)
                ->insertPoint(
                    static_cast<float>(l.x), static_cast<float>(l.y), static_cast<float>(l.z));
        }
        auto sf = mrpt::obs::CSensoryFrame::Create();
        for (const auto& pc : {a, b})
        {
            auto obs         = mrpt::obs::CObservationPointCloud::Create();
            obs->timestamp   = mrpt::Clock::fromDouble(k);
            obs->sensorLabel = "lidar";
            obs->pointcloud  = pc;
            sf->insert(obs);
        }
        auto pdf  = mrpt::poses::CPose3DPDFGaussian::Create();
        pdf->mean = pose;
        two.insert(pdf, sf);
    }
    SimplemapPartitionParams p;
    p.sample_distance  = 1.0;
    p.decimation_voxel = 0.001;  // so the split does not change which points are kept
    const auto pa      = partition_simplemap(one, p);
    const auto pb      = partition_simplemap(two, p);
    // The same partition and nearly the same similarities (points of each
    // observation are decimated and summed apart):
    ASSERT_(pa.keyframe_submap == pb.keyframe_submap);
    ASSERT_EQUAL_(pa.node_edges.size(), pb.node_edges.size());
    for (size_t n = 0; n < pa.node_voxels.size(); n++)
    {
        ASSERT_NEAR_(pa.node_voxels[n], pb.node_voxels[n], 0.05 * pa.node_voxels[n]);
    }
    for (size_t e = 0; e < pa.node_edges.size(); e++)
    {
        ASSERT_NEAR_(pa.node_edges[e].w, pb.node_edges[e].w, 0.05);
    }
}

// A copy of each scan in the vehicle frame (identity pose) does not move the
// sensor origin: with a range limit around the sensor, the signatures equal
// those of the scans alone
void test_vehicle_frame_copy()
{
    // Off the voxel grids, so rounding does not split a surface between voxels:
    const Pts                  roomA = room(0.13, 12.13, 0.21, 6.21, 0.07, 3.07);
    mrpt::maps::CSimpleMap     scans;
    mrpt::maps::CSimpleMap     withCopy;
    const mrpt::poses::CPose3D sensorPose(0, 0, 1.2, 0, 0, 0);
    for (int k = 0; k < 15; k++)
    {
        const mrpt::poses::CPose3D pose(1.0 + 0.6 * k, 3.0, 0.0, 0, 0, 0);
        addKeyframe(scans, roomA, pose, k, sensorPose);
        addKeyframe(withCopy, roomA, pose, k, sensorPose, true);
    }
    SimplemapPartitionParams p;
    p.sample_distance     = 1.0;
    p.signature.max_range = 3.0;
    const auto pa         = partition_simplemap(scans, p);
    const auto pb         = partition_simplemap(withCopy, p);
    ASSERT_(pa.keyframe_submap == pb.keyframe_submap);
    ASSERT_EQUAL_(pa.node_voxels.size(), pb.node_voxels.size());
    for (size_t n = 0; n < pa.node_voxels.size(); n++)
    {
        ASSERT_NEAR_(pa.node_voxels[n], pb.node_voxels[n], 0.02 * pa.node_voxels[n]);
    }
}

void test_single_keyframe()
{
    mrpt::maps::CSimpleMap sm;
    addKeyframe(
        sm, room(0.0, 8.0, 0.0, 6.0, 0.0, 3.0), mrpt::poses::CPose3D(2, 3, 1.2, 0, 0, 0), 0);
    const auto part = partition_simplemap(sm);
    ASSERT_EQUAL_(part.keyframe_count(), 1UL);
    ASSERT_EQUAL_(part.submap_count(), 1UL);
    ASSERT_EQUAL_(part.node_keyframe.size(), 1UL);
    ASSERT_EQUAL_(part.keyframe_links[0].size(), 1UL);
}

void test_place_links()
{
    // Keyframes 0..5 on a line; node keyframes 0 and 4
    SimplemapPartition p;
    p.node_keyframe  = {0, 4};
    p.node_submap    = {0, 0};
    p.node_voxels    = {100, 100};
    p.node_edges     = {{0, 1, 0.5}};
    p.keyframe_links = {{{0, 1.0}, {1, 0.5}}, {{0, 0.9}},           {{0, 0.6}, {1, 0.4}},
                        {{1, 0.7}},           {{0, 0.5}, {1, 1.0}}, {{1, 0.8}, {0, 0.1}}};
    p.keyframe_submap.assign(6, 0);
    std::vector<mrpt::math::TPoint3D> pos;
    for (int k = 0; k < 6; k++)
    {
        pos.emplace_back(1.0 * k, 0, 0);
    }
    const auto links = keyframe_place_links(p, pos, 3.0, 10.0);
    // Consecutive pairs are left to the sequence, too long ones dropped, and
    // each pair appears once with the largest weight:
    std::set<std::pair<uint32_t, uint32_t>> seen;
    for (const auto& l : links)
    {
        ASSERT_LT_(l.i, l.j);
        ASSERT_GE_(l.j - l.i, 2U);
        ASSERT_LE_(std::abs(pos[l.j].x - pos[l.i].x), 3.0);
        ASSERT_(seen.insert({l.i, l.j}).second);
    }
    ASSERT_(seen.count({0, 2}) == 1);  // kf 2 -> node 0 (kf 0)
    ASSERT_(seen.count({2, 4}) == 1);  // kf 2 -> node 1 (kf 4)
    ASSERT_(seen.count({0, 4}) == 0);  // 4 m: too long
    for (const auto& l : links)
    {
        if (l.i == 0 && l.j == 2)
        {
            ASSERT_NEAR_(l.w, 6.0, 1e-12);
        }
    }
}

// An up estimate with the same sigma [deg] on both axes
SubmapUp est(const mrpt::math::TVector3D& up, double sigmaDeg)
{
    SubmapUp e;
    e.up        = up;
    e.cov(0, 0) = mrpt::square(mrpt::DEG2RAD(sigmaDeg));
    e.cov(1, 1) = e.cov(0, 0);
    return e;
}

void test_keyframe_ups()
{
    // A chain of 20 nodes (one keyframe each), two submaps of 10 nodes, plus
    // a keyframe without links. Neighbors share most of their content.
    SimplemapPartition p;
    for (uint32_t n = 0; n < 20; n++)
    {
        p.node_keyframe.push_back(n);
        p.node_submap.push_back(n < 10 ? 0 : 1);
        p.node_voxels.push_back(100);
        if (n + 1 < 20)
        {
            p.node_edges.push_back({n, n + 1, 0.6});
        }
    }
    p.keyframe_links.resize(21);
    for (uint32_t n = 0; n < 20; n++)
    {
        p.keyframe_links[n].emplace_back(n, 1.0);
    }
    p.keyframe_submap.assign(21, 1);
    const auto upA    = upTilted(1.0, 0.0);
    const auto upB    = upTilted(-1.0, 0.0);
    const auto tiltOf = [](const mrpt::math::TVector3D& u)
    { return mrpt::RAD2DEG(std::atan2(u.x, u.z)); };

    // Loose field: each submap keeps its own estimate
    UpFieldParams loose;
    loose.step_sigma_deg = 5.0;
    const auto a         = keyframe_ups_from_submaps(p, {est(upA, 0.05), est(upB, 0.05)}, loose);
    ASSERT_NEAR_(tiltOf(a[0]), 1.0, 0.01);
    ASSERT_NEAR_(tiltOf(a[19]), -1.0, 0.01);
    // The keyframe without links takes its neighbor's:
    ASSERT_LT_((a[20] - a[19]).norm(), 1e-12);

    // Stiff field, uncertain estimates: close to their mean everywhere
    UpFieldParams stiff;
    stiff.step_sigma_deg = 0.001;
    const auto b         = keyframe_ups_from_submaps(p, {est(upA, 0.5), est(upB, 0.5)}, stiff);
    ASSERT_LT_(std::abs(tiltOf(b[0])), 0.02);
    ASSERT_LT_(std::abs(tiltOf(b[19])), 0.02);

    // Default stiffness: a smooth transition, monotonic along the chain
    const auto c = keyframe_ups_from_submaps(p, {est(upA, 0.05), est(upB, 0.05)});
    for (size_t k = 0; k + 1 < 20; k++)
    {
        ASSERT_GE_(tiltOf(c[k]) + 1e-9, tiltOf(c[k + 1]));
    }
    ASSERT_GT_(tiltOf(c[0]), 0.0);
    ASSERT_LT_(tiltOf(c[19]), 0.0);

    // A submap without an estimate follows its neighbors:
    const auto d = keyframe_ups_from_submaps(p, {est(upA, 0.05), std::nullopt});
    ASSERT_NEAR_(tiltOf(d[19]), 1.0, 0.01);

    // A node without content edges (an empty scan) in its own submap, with no
    // estimate, follows its neighbors in the sequence, not the mean:
    SimplemapPartition q = p;
    q.node_edges.erase(
        std::remove_if(
            q.node_edges.begin(), q.node_edges.end(),
            [](const WeightedEdge& e) { return e.i == 4 || e.j == 4; }),
        q.node_edges.end());
    q.node_submap[4] = 2;
    const auto e     = keyframe_ups_from_submaps(q, {est(upA, 0.05), est(upB, 0.05), std::nullopt});
    // ...between its two neighbors (the global mean would be near 0 deg):
    const double lo = std::min(tiltOf(e[3]), tiltOf(e[5]));
    const double hi = std::max(tiltOf(e[3]), tiltOf(e[5]));
    ASSERT_GE_(tiltOf(e[4]), lo - 1e-6);
    ASSERT_LE_(tiltOf(e[4]), hi + 1e-6);
    ASSERT_GT_(tiltOf(e[4]), 0.5);
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv)
{
    try
    {
        test_partition_two_rooms(true);
        test_partition_two_rooms(false);
        test_partition_two_floors(1.2);
        test_partition_two_floors(0.0);  // pose at floor level, sensor above it
        test_single_keyframe();
        test_two_observations_same_sensor();
        test_vehicle_frame_copy();
        test_constant_up_is_rigid();
        test_revisit_consistency();
        test_keyframe_ups();
        test_place_links();
        std::cout << "All tests passed.\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
