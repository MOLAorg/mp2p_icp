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

#include <mp2p_icp/LogRecord.h>
#include <mrpt/io/CCompressedInputStream.h>
#include <mrpt/io/CCompressedOutputStream.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSerializable.h>
#include <mrpt/serialization/optional_serialization.h>
#include <mrpt/serialization/stl_serialization.h>

#include <string>

IMPLEMENTS_MRPT_OBJECT(LogRecord, mrpt::serialization::CSerializable, mp2p_icp)

using namespace mp2p_icp;

namespace
{
/** Version 3 stored an optional gravity ("verticality") observation, which no
 *  longer exists: read it as std::optional serialization wrote it, and drop it. */
void skipLegacyGravityPrior(mrpt::serialization::CArchive& in)
{
    std::string preamble;
    std::string typeName;
    in >> preamble >> typeName;
    ASSERT_EQUAL_(preamble, std::string("std::optional"));

    bool hasValue = false;
    in >> hasValue;
    if (!hasValue)
    {
        return;
    }
    const auto version = in.ReadAs<uint8_t>();
    ASSERT_EQUAL_(version, 0);
    mrpt::math::TVector3D upBody;
    mrpt::math::TVector3D upMap;
    double                sigmaRad = 0;
    in >> upBody >> upMap >> sigmaRad;
}
}  // namespace

// Implementation of the CSerializable virtual interface:
// v4: removed the gravity prior (v3).
uint8_t LogRecord::serializeGetVersion() const { return 4; }
void    LogRecord::serializeTo(mrpt::serialization::CArchive& out) const
{
    if (pcGlobal)
    {
        out.WriteAs<bool>(true);
        out << *pcGlobal;
    }
    else
    {
        out.WriteAs<bool>(false);
    }
    if (pcLocal)
    {
        out.WriteAs<bool>(true);
        out << *pcLocal;
    }
    else
    {
        out.WriteAs<bool>(false);
    }
    out << initialGuessLocalWrtGlobal;
    out << icpParameters;
    out << icpResult;
    out << iterationsDetails;
    out << dynamicVariables;  // added in v1
    out << prior;  // added in v2
}
void LogRecord::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
    *this = LogRecord();

    switch (version)
    {
        case 0:
        case 1:
        case 2:
        case 3:
        case 4:
        {
            if (in.ReadAs<bool>())
            {
                pcGlobal = metric_map_t::Create();
                in >> const_cast<metric_map_t&>(*pcGlobal);
            }
            if (in.ReadAs<bool>())
            {
                pcLocal = metric_map_t::Create();
                in >> const_cast<metric_map_t&>(*pcLocal);
            }

            in >> initialGuessLocalWrtGlobal >> icpParameters >> icpResult >> iterationsDetails;

            if (version >= 1)
            {
                in >> dynamicVariables;
            }
            else
            {
                dynamicVariables.clear();
            }

            if (version >= 2)
            {
                in >> prior;
            }
            else
            {
                prior.reset();
            }

            if (version == 3)
            {
                skipLegacyGravityPrior(in);
            }
        }
        break;
        default:
            MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
    };
}

bool LogRecord::save_to_file(
    const std::string& fileName, const mrpt::io::CompressionOptions& co) const
{
    try
    {
        auto f = mrpt::io::CCompressedOutputStream(fileName, mrpt::io::OpenMode::TRUNCATE, co);
        if (!f.is_open())
        {
            return false;
        }

        auto arch = mrpt::serialization::archiveFrom(f);
        arch << *this;

        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[LogRecord::save_to_file] Error: " << e.what();
        return false;
    }
}

bool LogRecord::load_from_file(const std::string& fileName)
{
    try
    {
        auto f = mrpt::io::CCompressedInputStream(fileName);
        if (!f.is_open())
        {
            return false;
        }

        auto arch = mrpt::serialization::archiveFrom(f);
        arch >> *this;

        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[LogRecord::load_from_file] Error: " << e.what();
        return false;
    }
}

static const uint8_t DIPI_SERIALIZATION_VERSION = 0;

void LogRecord::DebugInfoPerIteration::serializeTo(mrpt::serialization::CArchive& out) const
{
    out.WriteAs<uint8_t>(DIPI_SERIALIZATION_VERSION);

    out << optimalPose << pairings;
}
void LogRecord::DebugInfoPerIteration::serializeFrom(mrpt::serialization::CArchive& in)
{
    const auto readVersion = in.ReadAs<uint8_t>();
    ASSERT_EQUAL_(readVersion, DIPI_SERIALIZATION_VERSION);
    in >> optimalPose >> pairings;
}

mrpt::serialization::CArchive& mrpt::serialization::operator<<(
    mrpt::serialization::CArchive& out, const LogRecord::DebugInfoPerIteration& obj)
{
    obj.serializeTo(out);
    return out;
}

mrpt::serialization::CArchive& mrpt::serialization::operator>>(
    mrpt::serialization::CArchive& in, LogRecord::DebugInfoPerIteration& obj)
{
    obj.serializeFrom(in);
    return in;
}
