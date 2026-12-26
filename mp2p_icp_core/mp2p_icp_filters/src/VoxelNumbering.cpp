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
 * @file   VoxelNumbering.cpp
 * @brief  Numbers the occupied voxels of a cloud by order of first appearance
 * @author Jose Luis Blanco Claraco
 * @date   Dec 25, 2026
 */

#include "VoxelNumbering.h"

#include <mrpt/core/exceptions.h>

#include <algorithm>
#include <array>
#include <limits>

using namespace mp2p_icp_filters::internal;

namespace
{
constexpr uint32_t    NO_VOXEL   = std::numeric_limits<uint32_t>::max();
constexpr unsigned    MIN_BITS   = 10;
constexpr std::size_t BLOCK_SIZE = 256;

/// Points between a slot being prefetched and being read:
constexpr std::size_t PREFETCH_DISTANCE = 12;

/** floor(v/resolution) as an integer. Written without branches or library calls, so compilers
 *  vectorize it with the baseline instructions of each architecture. */
void coordsToIndices(const float* v, std::size_t n, float resolution, int32_t* out)
{
    for (std::size_t i = 0; i < n; i++)
    {
        const float    q       = v[i] / resolution;
        const int32_t  trunc   = static_cast<int32_t>(q);
        const uint32_t isAbove = static_cast<uint32_t>(static_cast<float>(trunc) > q);
        // Coordinates out of range, -infinity among them, stay in the lowest index:
        const uint32_t isInRange =
            static_cast<uint32_t>(trunc != std::numeric_limits<int32_t>::min());
        out[i] = trunc - static_cast<int32_t>(isAbove & isInRange);
    }
}

void hashIndices(
    const int32_t* x, const int32_t* y, const int32_t* z, std::size_t n, unsigned shift,
    uint32_t* out)
{
    for (std::size_t i = 0; i < n; i++)
    {
        uint32_t h = static_cast<uint32_t>(x[i]) * 73856093U ^
                     static_cast<uint32_t>(y[i]) * 19349663U ^
                     static_cast<uint32_t>(z[i]) * 83492791U;
        h ^= h >> 15;
        out[i] = (h * 2654435769U) >> shift;
    }
}
}  // namespace

void VoxelNumbering::resetTable(unsigned bits)
{
    bits_ = bits;
    Slot empty;
    empty.voxel = NO_VOXEL;
    table_.assign(std::size_t{1} << bits, empty);
}

void VoxelNumbering::growTable()
{
    resetTable(bits_ + 1);
    const std::size_t mask = table_.size() - 1;

    for (std::size_t v = 0; v < keys_.size(); v++)
    {
        const Key& k = keys_[v];
        uint32_t   h = 0;
        hashIndices(&k.x, &k.y, &k.z, 1, 32 - bits_, &h);
        std::size_t s = h;
        while (table_[s].voxel != NO_VOXEL)
        {
            s = (s + 1) & mask;
        }
        table_[s].key   = k;
        table_[s].voxel = static_cast<uint32_t>(v);
    }
}

void VoxelNumbering::run(
    const float* xs, const float* ys, const float* zs, std::size_t n, float resolution)
{
    ASSERT_LT_(n, static_cast<std::size_t>(NO_VOXEL));

    // The table starts with the size that suited the last cloud, at a load of 1/4 to 1/2:
    unsigned bits = MIN_BITS;
    while ((std::size_t{1} << bits) < 2 * keys_.size())
    {
        bits++;
    }
    resetTable(bits);

    keys_.clear();
    firstPoint_.clear();
    pointCount_.clear();
    voxelOfPoint_.resize(n);

    std::array<int32_t, BLOCK_SIZE>  ix;
    std::array<int32_t, BLOCK_SIZE>  iy;
    std::array<int32_t, BLOCK_SIZE>  iz;
    std::array<uint32_t, BLOCK_SIZE> hash;

    Key      last;
    uint32_t lastVoxel = NO_VOXEL;

    for (std::size_t first = 0; first < n; first += BLOCK_SIZE)
    {
        const std::size_t len = std::min(BLOCK_SIZE, n - first);

        // Room for a whole block of new voxels, so the table does not grow within it:
        while (2 * (keys_.size() + len) > table_.size())
        {
            growTable();
        }
        const std::size_t mask = table_.size() - 1;

        coordsToIndices(xs + first, len, resolution, ix.data());
        coordsToIndices(ys + first, len, resolution, iy.data());
        coordsToIndices(zs + first, len, resolution, iz.data());
        hashIndices(ix.data(), iy.data(), iz.data(), len, 32 - bits_, hash.data());

        for (std::size_t i = 0; i < len; i++)
        {
#if defined(__GNUC__)
            if (i + PREFETCH_DISTANCE < len)
            {
                __builtin_prefetch(&table_[hash[i + PREFETCH_DISTANCE]]);
            }
#endif
            // Consecutive points often share a voxel:
            if (lastVoxel == NO_VOXEL || ix[i] != last.x || iy[i] != last.y || iz[i] != last.z)
            {
                last = {ix[i], iy[i], iz[i]};

                std::size_t s = hash[i];
                while (table_[s].voxel != NO_VOXEL &&
                       (table_[s].key.x != last.x || table_[s].key.y != last.y ||
                        table_[s].key.z != last.z))
                {
                    s = (s + 1) & mask;
                }
                if (table_[s].voxel == NO_VOXEL)
                {
                    table_[s].key   = last;
                    table_[s].voxel = static_cast<uint32_t>(keys_.size());
                    keys_.push_back(last);
                    firstPoint_.push_back(static_cast<uint32_t>(first + i));
                    pointCount_.push_back(0);
                }
                lastVoxel = table_[s].voxel;
            }
            pointCount_[lastVoxel]++;
            voxelOfPoint_[first + i] = lastVoxel;
        }
    }
}

void VoxelNumbering::listPoints(
    std::vector<uint32_t>& offsets, std::vector<uint32_t>& indices) const
{
    // Runs are filled by moving the start of each voxel, then moved back:
    offsets.resize(keys_.size() + 1);
    uint32_t next = 0;
    for (std::size_t v = 0; v < keys_.size(); v++)
    {
        offsets[v] = next;
        next += pointCount_[v];
    }
    offsets[keys_.size()] = next;

    indices.resize(voxelOfPoint_.size());
    for (std::size_t i = 0; i < voxelOfPoint_.size(); i++)
    {
        indices[offsets[voxelOfPoint_[i]]++] = static_cast<uint32_t>(i);
    }
    for (std::size_t v = keys_.size(); v > 0; v--)
    {
        offsets[v] = offsets[v - 1];
    }
    offsets[0] = 0;
}
