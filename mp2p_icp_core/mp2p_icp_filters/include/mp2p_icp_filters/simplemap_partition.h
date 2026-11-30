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
 * @file   simplemap_partition.h
 * @brief  Splits a simple-map into submaps of keyframes that observe the same place.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 27, 2026
 */

#pragma once

#include <mp2p_icp_filters/graph_partition.h>
#include <mp2p_icp_filters/keyframe_overlap.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/math/TTwist3D.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/CPose3D.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mp2p_icp_filters
{
/** \addtogroup mp2p_icp_filters_grp
 *  @{ */

/// Parameters for partition_simplemap()
struct SimplemapPartitionParams
{
    /// A keyframe becomes a graph node when it is this far [m], or turned this
    /// much [deg], from the previous node.
    double sample_distance  = 2.0;
    double sample_angle_deg = 30.0;

    /// Voxel size [m] the keyframe points are decimated to before their
    /// signature is computed, with the default pipeline (must be > 0).
    double decimation_voxel = 0.1;

    KeyframeSignatureParams          signature;
    KeyframeOverlapGraph::Parameters graph;
    GraphPartitionParams             partition;

    /// Most similar nodes kept per keyframe (KeyframePartition::keyframe_links)
    std::size_t max_keyframe_links = 8;

    /// sm2mm pipeline turning a keyframe into points. Empty: the raw points of
    /// every observation, decimated with `decimation_voxel`.
    mrpt::containers::yaml pipeline;
};

/** A split of the keyframes of a simple-map into submaps, each one a group of
 *  keyframes that observe the same place, plus the similarity graph it comes
 *  from. Some keyframes (the nodes) are sampled to build the graph; every
 *  keyframe is then linked to the nodes it shares content with.
 */
struct SimplemapPartition
{
    /// Keyframe index of each node
    std::vector<uint32_t> node_keyframe;

    /// Similarity between nodes (node indices, i < j)
    std::vector<WeightedEdge> node_edges;

    /// Submap of each node
    std::vector<uint32_t> node_submap;

    /// Size (voxels) of the signature of each node: with the similarity of an
    /// edge, it gives the content two nodes share.
    std::vector<uint32_t> node_voxels;

    /// For each keyframe: the nodes it shares content with and the similarity,
    /// sorted by node. A node keyframe lists itself with 1.
    std::vector<std::vector<std::pair<uint32_t, double>>> keyframe_links;

    /// Submap of each keyframe: that of its most similar node, or, without
    /// links (no points), that of the closest keyframe in the sequence.
    std::vector<uint32_t> keyframe_submap;

    /// Bits of submap_flags
    enum SubmapFlag : uint32_t
    {
        /// The cut found no clear boundary inside it (GraphPartInfo::unclear):
        /// it may hold several places, e.g. a path in the open. Stored in the
        /// keyframe metadata as the flag `unpartitioned`.
        SUBMAP_UNCLEAR = 1,
        /// Not observed for a while when the partition was made (live
        /// partitions). Stored as the flag `closed`.
        SUBMAP_CLOSED = 2
    };

    /// Optional (empty, or one per submap): a stable id of each submap, e.g.
    /// the place id of a live partition, kept as the map grows
    std::vector<uint32_t> submap_ids;

    /// Optional (empty, or one per submap): SubmapFlag bits
    std::vector<uint32_t> submap_flags;

    [[nodiscard]] std::size_t keyframe_count() const { return keyframe_submap.size(); }
    [[nodiscard]] std::size_t submap_count() const;

    /// Keyframes of each submap, in increasing order
    [[nodiscard]] std::vector<std::vector<size_t>> submap_keyframes() const;
};

/// Statistics of partition_simplemap()
struct SimplemapPartitionStats
{
    double      nodes_seconds     = 0;  //!< Node signatures and the node graph
    double      keyframes_seconds = 0;  //!< Signatures and links of the other keyframes
    double      partition_seconds = 0;  //!< Spectral partition of the node graph
    std::size_t signature_voxels  = 0;  //!< Sum of the voxels of all node signatures

    /// Fiedler vector solves that did not converge (see GraphPartitionStats)
    std::size_t unconverged_eigen_solves = 0;
};

/** The default sm2mm pipeline to turn keyframes into points: every point of
 *  every observation, decimated per keyframe to one point per voxel of
 *  `voxel` [m] (the first one).
 */
[[nodiscard]] mrpt::containers::yaml decimated_keyframes_pipeline(double voxel);

/** Whether a keyframe at `pose` becomes a graph node, given the pose of the
 *  previous node (SimplemapPartitionParams::sample_distance, sample_angle_deg).
 *  The first keyframe is always one. */
[[nodiscard]] bool keyframe_is_node(
    const mrpt::poses::CPose3D& previousNode, const mrpt::poses::CPose3D& pose,
    const SimplemapPartitionParams& params);

/** The signature of one keyframe (keyframe_signature()) from its observations
 *  and robot pose in the map frame, as partition_simplemap() computes it: the
 *  points from `pipeline` (sm2mm), the origin at the mean of its range sensors
 *  (sensorPose), or at the robot if they all have an identity sensorPose (e.g.
 *  a de-skewed copy in the vehicle frame). The pipeline may load and unload
 *  the observations: pass copies if other threads use them. */
[[nodiscard]] KeyframeSignature keyframe_signature_from_observations(
    const mrpt::obs::CSensoryFrame& observations, const mrpt::poses::CPose3D& robotPose,
    const mrpt::containers::yaml& pipeline, const KeyframeSignatureParams& params,
    const std::optional<mrpt::math::TTwist3D>& twist = std::nullopt);

/** Splits the keyframes of `sm` into submaps of shared content: samples nodes
 *  (SimplemapPartitionParams::sample_distance, sample_angle_deg), builds their
 *  similarity graph from keyframe_signature() in the map frame, partitions it
 *  with spectral_partition(), and links every keyframe to its most similar
 *  nodes. Keyframe poses are used as they are: no registration.
 */
[[nodiscard]] SimplemapPartition partition_simplemap(
    const mrpt::maps::CSimpleMap& sm, const SimplemapPartitionParams& params = {},
    SimplemapPartitionStats* stats = nullptr);

/// Keyframe metadata key (keyframe_metadata.h) of the place of a keyframe
constexpr const char* KEYFRAME_PLACE_KEY = "place";

/** The place of one keyframe, as stored in its metadata under
 *  KEYFRAME_PLACE_KEY: `{id: 3, flags: [unpartitioned, closed], params_hash:
 *  123}`, without `flags` if there are none. */
struct KeyframePlace
{
    /// Place id: unique within the map, not necessarily consecutive
    uint32_t id = 0;
    /// SimplemapPartition::SubmapFlag bits
    uint32_t flags = 0;
    /// partition_params_hash() of the partition that made it (0: unknown)
    uint32_t params_hash = 0;

    [[nodiscard]] mrpt::containers::yaml to_yaml() const;

    /** From keyframe metadata (its KEYFRAME_PLACE_KEY entry): std::nullopt if
     *  it has none or it is malformed. Unknown flags are ignored. */
    [[nodiscard]] static std::optional<KeyframePlace> FromMetadata(
        const mrpt::containers::yaml& metadata);

    /// The place stored in the metadata of a keyframe, if any
    [[nodiscard]] static std::optional<KeyframePlace> FromKeyframe(
        const mrpt::obs::CSensoryFrame& sf);
};

/** A short hash of the parameters that build the graph between keyframes
 *  (node sampling, signatures, the points pipeline, links), stored with each
 *  keyframe place: simplemap_partition_from_places() rebuilds that graph, and
 *  must use the same ones to get the links the partition saw. The cut options
 *  (GraphPartitionParams) are not included: they do not change the graph. */
[[nodiscard]] uint32_t partition_params_hash(const SimplemapPartitionParams& params);

/** Writes the place of each keyframe of `sm` into its metadata, from a
 *  partition made for it: the id of its submap (submap_ids, or the submap
 *  index if empty), the submap flags and `paramsHash`. Other metadata entries
 *  are kept. Keyframes get copies of their sensory frames, so other maps that
 *  share them are not changed.
 */
void write_keyframe_places(
    mrpt::maps::CSimpleMap& sm, const SimplemapPartition& partition, uint32_t paramsHash);

/** The partition stored in the keyframe metadata of `sm` (write_keyframe_places()):
 *  the graph is built again, as partition_simplemap() does with `params`, but
 *  the submaps are the stored places, not a new cut. Submaps follow increasing
 *  place ids (in submap_ids); submap_flags holds the flags of each one. Keyframes
 *  without a place take that of the closest one in the sequence with one.
 *
 *  \exception std::exception If no keyframe has a place.
 */
[[nodiscard]] SimplemapPartition simplemap_partition_from_places(
    const mrpt::maps::CSimpleMap& sm, const SimplemapPartitionParams& params = {},
    SimplemapPartitionStats* stats = nullptr);

/// The up estimate of one submap, for keyframe_ups_from_submaps()
struct SubmapUp
{
    mrpt::math::TVector3D up{0, 0, 1};  //!< Unit up vector, in the map frame

    /// Covariance [rad^2] of the horizontal components (x, y) of `up`, as in
    /// EstimateUpResult::up_cov: an axis the walls do not constrain counts
    /// little along it, and fully along the other one. UpFieldParams::min_sigma_deg
    /// is always added. Default: zero.
    mrpt::math::CMatrixDouble22 cov;
};

/// Parameters for keyframe_ups_from_submaps()
struct UpFieldParams
{
    /// Stiffness of the up field: standard deviation [deg] of the change of up
    /// between two nodes that share as much content as a typical node sees
    /// (the median signature size), and larger as they share less, with the
    /// inverse square root of the shared content. Two keyframes that see the
    /// same surface with different corrections draw it twice, apart by about
    /// that difference times the range: this keeps differences between nodes
    /// that share content small, unless the submap estimates demand them.
    double step_sigma_deg = 0.3;

    /// Added to the submap sigmas [deg]: the systematic error of the references
    /// of a place (floors that are not quite level, facades that lean), which
    /// the covariance of the fit does not see. Differences between submaps
    /// smaller than this are taken as noise rather than as a tilt that varies.
    double min_sigma_deg = 0.3;
};

/** Up vector of each keyframe, from the up estimate of each submap
 *  (std::nullopt where a submap has none).
 *
 *  The up of the nodes is a smooth field over the node graph: the most
 *  probable one given the submap estimates, each one a measurement of the up
 *  of its nodes with its covariance (counted once per submap, whatever its
 *  size),
 *  and a prior that nodes sharing content have similar ups (see
 *  UpFieldParams::step_sigma_deg), plus a weak one between consecutive
 *  nodes. One sparse solve. Nodes without an estimate of their own (a submap
 *  without a usable up, an empty scan) follow their neighbors. Each keyframe then takes the mean of
 * the ups of the nodes it is linked to, weighted by similarity, or without links, that of the
 *  closest keyframe in the sequence.
 *
 *  \exception std::exception If no submap has an up.
 */
[[nodiscard]] std::vector<mrpt::math::TVector3D> keyframe_ups_from_submaps(
    const SimplemapPartition& partition, const std::vector<std::optional<SubmapUp>>& submapUp,
    const UpFieldParams& params = {});

/** Edges between keyframes that observe the same surfaces, for
 *  level_poses_by_place(): each keyframe to the keyframes of its linked
 *  nodes (those it shares content with, in its own submap or in another one),
 *  if closer than `maxLength` [m], with weight `weight` times their
 *  similarity. Consecutive keyframes are not included.
 */
[[nodiscard]] std::vector<WeightedEdge> keyframe_place_links(
    const SimplemapPartition& partition, const std::vector<mrpt::math::TPoint3D>& kfPositions,
    double maxLength, double weight);

/** @} */

}  // namespace mp2p_icp_filters

/** Feature macro: simple-map partitions (partition_simplemap()), the up field
 *  (keyframe_ups_from_submaps()) and leveling by place (level_by_place.h) */
#define MP2P_ICP_HAS_SIMPLEMAP_PARTITION 1

/** Feature macro: partitions stored as keyframe places in the keyframe
 *  metadata (KeyframePlace, write_keyframe_places()) */
#define MP2P_ICP_HAS_KEYFRAME_PLACES 1
