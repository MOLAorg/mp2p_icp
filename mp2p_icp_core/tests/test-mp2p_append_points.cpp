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
 * @file   test-mp2p_append_points.cpp
 * @brief  Copy of selected points field by field, against one insertion per point.
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/random/RandomGenerators.h>

#include <iostream>
#include <numeric>
#include <string>
#include <vector>

// Private header of the library:
#include "../mp2p_icp_filters/src/append_points.h"

namespace
{
using mrpt::maps::CGenericPointsMap;
using mrpt::maps::CPointsMap;

CGenericPointsMap::Ptr makeCloud(std::size_t n, const std::vector<std::string>& fields)
{
    auto& rng = mrpt::random::getRandomGenerator();
    auto  pc  = CGenericPointsMap::Create();
    for (const auto& f : fields)
    {
        switch (f.front())
        {
            case 'f':
                pc->registerField_float(f);
                break;
            case 'd':
                pc->registerField_double(f);
                break;
            case 's':
                pc->registerField_uint16(f);
                break;
            case 'c':
                pc->registerField_uint8(f);
                break;
            default:
                pc->registerField_uint32(f);
                break;
        }
    }
    for (std::size_t i = 0; i < n; i++)
    {
        pc->insertPointFast(
            rng.drawUniform<float>(-9.0f, 9.0f), rng.drawUniform<float>(-9.0f, 9.0f),
            rng.drawUniform<float>(-9.0f, 9.0f));
        for (const auto& f : fields)
        {
            const auto v = rng.drawUniform32bit();
            switch (f.front())
            {
                case 'f':
                    pc->insertPointField_float(f, static_cast<float>(v) * 0.37f);
                    break;
                case 'd':
                    pc->insertPointField_double(f, static_cast<double>(v) * 0.37);
                    break;
                case 's':
                    pc->insertPointField_uint16(f, static_cast<uint16_t>(v));
                    break;
                case 'c':
                    pc->insertPointField_uint8(f, static_cast<uint8_t>(v));
                    break;
                default:
                    pc->insertPointField_uint32(f, v);
                    break;
            }
        }
    }
    return pc;
}

template <class T>
void assertSameBuffer(const T* a, const T* b, std::size_t n, const std::string& name)
{
    ASSERTMSG_((a == nullptr) == (b == nullptr), name);
    if (a == nullptr)
    {
        return;
    }
    ASSERTMSG_(a->size() == n && b->size() == n, name);
    ASSERTMSG_(*a == *b, name);
}

void assertSame(const CPointsMap& a, const CPointsMap& b, const std::vector<std::string>& fields)
{
    const std::size_t n = a.size();
    ASSERT_EQUAL_(n, b.size());
    for (const auto* f : {"x", "y", "z"})
    {
        assertSameBuffer(
            a.getPointsBufferRef_float_field(f), b.getPointsBufferRef_float_field(f), n, f);
    }
    for (const auto& f : fields)
    {
        assertSameBuffer(
            a.getPointsBufferRef_float_field(f), b.getPointsBufferRef_float_field(f), n, f);
        assertSameBuffer(
            a.getPointsBufferRef_double_field(f), b.getPointsBufferRef_double_field(f), n, f);
        assertSameBuffer(
            a.getPointsBufferRef_uint16_field(f), b.getPointsBufferRef_uint16_field(f), n, f);
        assertSameBuffer(
            a.getPointsBufferRef_uint8_field(f), b.getPointsBufferRef_uint8_field(f), n, f);
        assertSameBuffer(
            a.getPointsBufferRef_uint32_field(f), b.getPointsBufferRef_uint32_field(f), n, f);
    }
}

/** Appends a selection of the points of `src` to two copies of `out0`, in both ways */
void check(
    const CPointsMap& src, const CPointsMap& out0, const std::vector<uint32_t>& selection,
    const std::vector<std::string>& fields, const std::string& name)
{
    const auto clone = [&]()
    { return std::dynamic_pointer_cast<CPointsMap>(out0.duplicateGetSmartPtr()); };

    const auto one = clone();
    one->registerPointFieldsFrom(src);
    const auto ctxOne = one->prepareForInsertPointsFrom(src);
    for (const auto i : selection)
    {
        one->insertPointFrom(i, ctxOne);
    }

    const auto all = clone();
    all->registerPointFieldsFrom(src);
    const auto ctxAll = all->prepareForInsertPointsFrom(src);
    mp2p_icp_filters::internal::appendPoints(*all, ctxAll, selection);

    ASSERT_EQUAL_(all->size(), out0.size() + selection.size());
    assertSame(*one, *all, fields);
    std::cout << "[OK ] " << name << "\n";
}
}  // namespace

int main()
{
    try
    {
        auto& rng = mrpt::random::getRandomGenerator();
        rng.randomize(1234);

        const std::vector<std::string> ALL = {"f1", "f2", "d1", "s1", "c1", "u1"};

        const auto src   = makeCloud(5000, ALL);
        const auto empty = CGenericPointsMap::Create();

        std::vector<uint32_t> some;  // in no order, some of them repeated
        for (int i = 0; i < 1500; i++)
        {
            some.push_back(static_cast<uint32_t>(rng.drawUniform32bit() % src->size()));
        }
        std::vector<uint32_t> every(src->size());
        std::iota(every.begin(), every.end(), 0U);

        check(*src, *empty, some, ALL, "to an empty cloud");
        check(*src, *empty, every, ALL, "the whole cloud");
        check(*src, *empty, {}, ALL, "nothing");
        check(*src, *makeCloud(700, ALL), some, ALL, "to a cloud with points");
        check(*src, *makeCloud(700, {"f1", "u1"}), some, ALL, "to a cloud with fewer fields");

        // The fields that only the output has are filled in with zeros:
        const auto fewer = makeCloud(5000, {"f1", "s1"});
        check(*fewer, *makeCloud(700, ALL), some, ALL, "to a cloud with more fields");

        const auto simple = mrpt::maps::CSimplePointsMap::Create();
        check(*src, *simple, some, ALL, "to a cloud without optional fields");
        simple->insertPoint(1.0f, 2.0f, 3.0f);
        check(*src, *simple, some, ALL, "to a cloud without optional fields, with points");
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << mrpt::exception_to_str(e) << "\n";
        return 1;
    }
}
