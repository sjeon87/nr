// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-common.h"

#include "ns3/geocentric-constant-position-mobility-model.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

namespace nr_ntn
{

Vector
GetEcefPosition(Ptr<const MobilityModel> mob)
{
    if (!mob)
    {
        return Vector(0.0, 0.0, 0.0);
    }
    if (auto geo = DynamicCast<const GeocentricConstantPositionMobilityModel>(mob))
    {
        return geo->GetGeocentricPosition();
    }
    return mob->GetPosition();
}

double
ComputeElevationAngleDeg(const Vector& terminalEcef, const Vector& satEcef)
{
    const double upLen = terminalEcef.GetLength();
    const Vector los(satEcef.x - terminalEcef.x,
                     satEcef.y - terminalEcef.y,
                     satEcef.z - terminalEcef.z);
    const double losLen = los.GetLength();
    if (upLen < 1e-12 || losLen < 1e-12)
    {
        return 0.0;
    }
    const double dot = (terminalEcef.x * los.x + terminalEcef.y * los.y + terminalEcef.z * los.z) /
                       (upLen * losLen);
    return std::asin(std::clamp(dot, -1.0, 1.0)) * (180.0 / M_PI);
}

} // namespace nr_ntn

Vector
NrNtnEphemerisState::PredictPosition(Time now) const
{
    const double dt = (now - epochTime).GetSeconds();
    return Vector(positionEcef.x + velocityEcef.x * dt,
                  positionEcef.y + velocityEcef.y * dt,
                  positionEcef.z + velocityEcef.z * dt);
}

double
NrNtnTaCommonInfo::Evaluate(Time now) const
{
    const double dt = (now - epochTime).GetSeconds();
    const double ta =
        taCommonSec + taCommonDriftSecPerSec * dt + 0.5 * taCommonDriftVariant * dt * dt;
    return std::max(0.0, ta);
}

std::string
ToString(NrNtnOrbitType type)
{
    switch (type)
    {
    case NrNtnOrbitType::LEO:
        return "LEO";
    case NrNtnOrbitType::MEO:
        return "MEO";
    case NrNtnOrbitType::GEO:
        return "GEO";
    case NrNtnOrbitType::HEO:
        return "HEO";
    case NrNtnOrbitType::HAPS:
        return "HAPS";
    }
    return "UNKNOWN";
}

std::string
ToString(NrNtnPayloadType type)
{
    switch (type)
    {
    case NrNtnPayloadType::TRANSPARENT:
        return "TRANSPARENT";
    case NrNtnPayloadType::REGENERATIVE_FULL_GNB:
        return "REGENERATIVE_FULL_GNB";
    case NrNtnPayloadType::REGENERATIVE_DU:
        return "REGENERATIVE_DU";
    }
    return "UNKNOWN";
}

std::string
ToString(NrNtnTerminalType type)
{
    switch (type)
    {
    case NrNtnTerminalType::HANDHELD:
        return "HANDHELD";
    case NrNtnTerminalType::VSAT:
        return "VSAT";
    case NrNtnTerminalType::BACKHAUL:
        return "BACKHAUL";
    }
    return "UNKNOWN";
}

std::string
ToString(NrNtnCellType type)
{
    switch (type)
    {
    case NrNtnCellType::EARTH_FIXED:
        return "EARTH_FIXED";
    case NrNtnCellType::EARTH_MOVING:
        return "EARTH_MOVING";
    }
    return "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NrNtnOrbitType type)
{
    return os << ToString(type);
}

std::ostream&
operator<<(std::ostream& os, NrNtnPayloadType type)
{
    return os << ToString(type);
}

std::ostream&
operator<<(std::ostream& os, NrNtnTerminalType type)
{
    return os << ToString(type);
}

std::ostream&
operator<<(std::ostream& os, NrNtnCellType type)
{
    return os << ToString(type);
}

} // namespace ns3
