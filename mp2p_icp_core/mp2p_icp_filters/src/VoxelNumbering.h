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
 * @file   VoxelNumbering.h
 * @brief  Numbers the occupied voxels of a cloud by order of first appearance
 * @author Jose Luis Blanco Claraco
 * @date   Dec 25, 2026
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace mp2p_icp_filters::internal
{
/** Finds the voxel of each point of a cloud. Voxels are numbered 0,1,2... by the order in which
 *  the points reach them, so the result depends on the cloud only, and not on any hash table.
 *
 *  Each point is hashed once, into a flat open-addressing table which is reused between calls.
 */
class VoxelNumbering
{
   public:
    struct Key
    {
        int32_t x = 0;
        int32_t y = 0;
        int32_t z = 0;
    };

    /** Voxel `i` spans `[i*resolution, (i+1)*resolution)` along each axis. */
    void run(const float* xs, const float* ys, const float* zs, std::size_t n, float resolution);

    /// Number of occupied voxels
    [[nodiscard]] std::size_t size() const { return keys_.size(); }

    /// Voxel coordinates, per voxel
    [[nodiscard]] const std::vector<Key>& keys() const { return keys_; }

    /// Index of the first point of each voxel. Ascending.
    [[nodiscard]] const std::vector<uint32_t>& firstPoint() const { return firstPoint_; }

    /// Number of points of each voxel
    [[nodiscard]] const std::vector<uint32_t>& pointCount() const { return pointCount_; }

    /// Voxel of each point
    [[nodiscard]] const std::vector<uint32_t>& voxelOfPoint() const { return voxelOfPoint_; }

    /** The points of all voxels, one run per voxel, each in ascending order: those of voxel `v`
     *  are `indices[offsets[v]]` to `indices[offsets[v+1]-1]`. */
    void listPoints(std::vector<uint32_t>& offsets, std::vector<uint32_t>& indices) const;

   private:
    struct Slot
    {
        Key      key;
        uint32_t voxel = 0;
    };

    std::vector<Slot>     table_;
    std::vector<Key>      keys_;
    std::vector<uint32_t> firstPoint_;
    std::vector<uint32_t> pointCount_;
    std::vector<uint32_t> voxelOfPoint_;

    void resetTable(unsigned bits);
    void growTable();

    unsigned bits_ = 0;  //!< log2 of the number of slots
};

}  // namespace mp2p_icp_filters::internal
