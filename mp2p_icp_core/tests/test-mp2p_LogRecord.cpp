/*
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
 * @file   test-mp2p_LogRecord.cpp
 * @brief  Unit tests for the LogRecord class (file I/O)
 * @author Jose Luis Blanco Claraco
 * @date   Jan 27, 2026
 */

#include <mp2p_icp/LogRecord.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/matrix_serialization.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/optional_serialization.h>
#include <mrpt/serialization/stl_serialization.h>
#include <mrpt/system/filesystem.h>

#include <cstring>
#include <iostream>
#include <string>

using namespace mp2p_icp;

namespace
{

// Helper to create a dummy metric map
metric_map_t::Ptr create_dummy_map()
{
    auto pc = mrpt::maps::CSimplePointsMap::Create();
    pc->insertPoint(1.0, 2.0, 3.0);
    pc->insertPoint(4.0, 5.0, 6.0);

    auto mm           = metric_map_t::Create();
    mm->layers["raw"] = pc;
    return mm;
}

void test_LogRecord_IO()
{
    const std::string filename = mrpt::system::getTempFileName() + ".icplog";

    // 1. Create and populate LogRecord
    // ---------------------------------------------------
    {
        LogRecord log;

        // Populate standard fields
        log.icpResult.nIterations                          = 42;
        log.icpResult.quality                              = 0.95;
        log.icpParameters.maxIterations                    = 100;
        log.icpParameters.freezePairingsAfterIteration     = 3;
        log.icpParameters.covariance_params.max_pair_sigma = 1.5;
        log.initialGuessLocalWrtGlobal = mrpt::math::TPose3D(1, 2, 3, 0.1, 0.2, 0.3);

        // Populate maps
        log.pcGlobal = create_dummy_map();
        log.pcLocal  = create_dummy_map();

        // Populate dynamic variables
        log.dynamicVariables["temperature"] = 25.5;
        log.dynamicVariables["pressure"]    = 101.3;

        // Populate iterations details (DebugInfoPerIteration)
        LogRecord::IterationsDetails details;

        LogRecord::DebugInfoPerIteration step1;
        step1.optimalPose = mrpt::poses::CPose3D(0.1, 0, 0, 0, 0, 0);
        step1.pairings.paired_pt2pt.resize(5);  // Dummy pairings
        details[0] = step1;

        LogRecord::DebugInfoPerIteration step2;
        step2.optimalPose = mrpt::poses::CPose3D(0.2, 0, 0, 0, 0, 0);
        step2.pairings.paired_pt2pl.resize(2);  // Dummy pairings
        details[1] = step2;

        log.iterationsDetails = details;

        // Save
        const bool save_ok = log.save_to_file(filename);
        ASSERT_(save_ok);
    }

    // 2. Load and Verify
    // ---------------------------------------------------
    {
        LogRecord  log;
        const bool load_ok = log.load_from_file(filename);
        ASSERT_(load_ok);

        // Verify Scalars
        ASSERT_EQUAL_(log.icpResult.nIterations, 42ULL);
        ASSERT_NEAR_(log.icpResult.quality, 0.95, 1e-6);
        ASSERT_EQUAL_(log.icpParameters.maxIterations, 100U);
        ASSERT_EQUAL_(log.icpParameters.freezePairingsAfterIteration, 3U);
        ASSERT_NEAR_(log.icpParameters.covariance_params.max_pair_sigma, 1.5, 1e-9);
        ASSERT_NEAR_(log.initialGuessLocalWrtGlobal.x, 1.0, 1e-6);

        // Verify Maps
        ASSERT_(log.pcGlobal);
        ASSERT_(log.pcLocal);
        ASSERT_EQUAL_(log.pcGlobal->layers.count("raw"), 1ULL);

        // Verify Dynamic Variables
        ASSERT_EQUAL_(log.dynamicVariables.size(), 2ULL);
        ASSERT_NEAR_(log.dynamicVariables.at("temperature"), 25.5, 1e-6);

        // Verify Iterations
        ASSERT_(log.iterationsDetails.has_value());
        ASSERT_EQUAL_(log.iterationsDetails->size(), 2ULL);

        const auto& step1 = log.iterationsDetails->at(0);
        ASSERT_NEAR_(step1.optimalPose.x(), 0.1, 1e-6);
        ASSERT_EQUAL_(step1.pairings.paired_pt2pt.size(), 5ULL);

        const auto& step2 = log.iterationsDetails->at(1);
        ASSERT_EQUAL_(step2.pairings.paired_pt2pl.size(), 2ULL);
    }

    // Cleanup
    mrpt::system::deleteFile(filename);

    std::cout << "[Test Passed] LogRecord File I/O\n";
}

void test_Results_BackwardCompatDeserialization()
{
    // Manually craft a v2-format stream (as produced while Results still had a
    // gravity information share) to check that older icplog files can be read.
    mrpt::io::CMemoryStream mem;
    auto                    arch = mrpt::serialization::archiveFrom(mem);

    mrpt::poses::CPose3DPDFGaussian optimalTf;
    optimalTf.mean = mrpt::poses::CPose3D(1.0, 2.0, 3.0, 0, 0, 0);
    mrpt::math::CMatrixDouble66 measInfo;
    measInfo.setIdentity();

    arch.WriteAs<uint8_t>(2);  // old serialization version
    arch << optimalTf << 1.0 /*optimalScale*/;
    arch.WriteAs<uint64_t>(7);  // nIterations
    arch << static_cast<uint8_t>(IterTermReason::Stalled);
    arch << 0.8;  // quality
    Pairings().serializeTo(arch);
    arch << 0.25;  // the removed gravity information share
    arch << measInfo;

    mem.Seek(0);
    Results r;
    arch >> r;

    ASSERT_NEAR_(r.optimal_tf.mean.x(), 1.0, 1e-9);
    ASSERT_EQUAL_(r.nIterations, 7ULL);
    ASSERT_NEAR_(r.quality, 0.8, 1e-9);
    ASSERT_NEAR_(r.measurement_information(0, 0), 1.0, 1e-9);

    std::cout << "[Test Passed] Results backward-compat deserialization (v2)\n";
}

void test_LogRecord_BackwardCompatV3(bool withGravityPrior)
{
    // Manually craft a v3 LogRecord object (as written while it still stored an
    // optional gravity prior) to check that such icplog files can be read.
    mrpt::io::CMemoryStream mem;
    auto                    arch = mrpt::serialization::archiveFrom(mem);

    const char*  className = "mp2p_icp::LogRecord";
    const size_t nameLen   = std::strlen(className);
    arch << static_cast<int8_t>(nameLen | 0x80);
    arch.WriteBuffer(className, nameLen);
    arch << static_cast<uint8_t>(3);  // old serialization version

    Parameters params;
    params.maxIterations = 77;
    Results res;
    res.nIterations = 5;
    const std::optional<LogRecord::IterationsDetails> noDetails;
    const std::map<std::string, double>               vars = {{"speed", 1.5}};
    std::optional<mrpt::poses::CPose3DPDFGaussianInf> prior;

    arch.WriteAs<bool>(false);  // no global map
    arch.WriteAs<bool>(false);  // no local map
    arch << mrpt::math::TPose3D(1, 2, 3, 0, 0, 0) << params << res << noDetails;
    arch << vars << prior;
    // The removed optional gravity prior, as std::optional serialization wrote it:
    arch << std::string("std::optional") << std::string("mp2p_icp::GravityPrior");
    arch << withGravityPrior;
    if (withGravityPrior)
    {
        arch.WriteAs<uint8_t>(0);
        arch << mrpt::math::TVector3D(0, 0, 1) << mrpt::math::TVector3D(0.01, 0, 1) << 0.02;
    }
    arch << static_cast<uint8_t>(0x88);  // end of object

    mem.Seek(0);
    LogRecord lr;
    arch >> lr;
    ASSERT_NEAR_(lr.initialGuessLocalWrtGlobal.x, 1.0, 1e-9);
    ASSERT_EQUAL_(lr.icpParameters.maxIterations, 77U);
    ASSERT_EQUAL_(lr.icpResult.nIterations, 5ULL);
    ASSERT_NEAR_(lr.dynamicVariables.at("speed"), 1.5, 1e-9);

    std::cout << "[Test Passed] LogRecord backward-compat deserialization (v3, "
              << (withGravityPrior ? "with" : "without") << " gravity prior)\n";
}
}  // namespace

int main()
{
    try
    {
        test_LogRecord_IO();
        test_Results_BackwardCompatDeserialization();
        test_LogRecord_BackwardCompatV3(true);
        test_LogRecord_BackwardCompatV3(false);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Test failed: " << e.what() << "\n";
        return 1;
    }
}