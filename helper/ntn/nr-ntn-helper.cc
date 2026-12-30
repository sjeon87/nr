// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-helper.h"

#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/geographic-positions.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/log.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nr-epc-gnb-application.h"
#include "ns3/nr-epc-mme-application.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-mac-scheduler-ns3.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/aerospace-satellite-attitude.h"
#include "ns3/aerospace-sgp4-mobility-model.h"
#include "ns3/point-to-point-channel.h"
#include "ns3/point-to-point-net-device.h"
#include "ns3/pointer.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/simulator.h"
#include "ns3/string.h"
#include "ns3/uinteger.h"
#include "ns3/uniform-planar-array.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnHelper");
NS_OBJECT_ENSURE_REGISTERED(NrNtnHelper);

namespace
{

/**
 * Locate the S1-U PointToPointChannel connecting a satellite gNB node to the EPC SGW node.
 *
 * @param satNode Satellite node hosting the gNB.
 * @param sgwNode EPC SGW node.
 * @return Connecting PointToPointChannel, or nullptr if not found.
 */
Ptr<PointToPointChannel>
FindS1uP2pChannel(Ptr<Node> satNode, Ptr<Node> sgwNode)
{
    if (!satNode || !sgwNode)
    {
        return nullptr;
    }
    for (uint32_t i = 0; i < satNode->GetNDevices(); ++i)
    {
        Ptr<PointToPointNetDevice> p2pDev =
            DynamicCast<PointToPointNetDevice>(satNode->GetDevice(i));
        if (!p2pDev)
        {
            continue;
        }
        Ptr<PointToPointChannel> ch = DynamicCast<PointToPointChannel>(p2pDev->GetChannel());
        if (!ch || ch->GetNDevices() < 2)
        {
            continue;
        }
        for (uint32_t d = 0; d < ch->GetNDevices(); ++d)
        {
            Ptr<NetDevice> peerDev = ch->GetDevice(d);
            if (peerDev && peerDev->GetNode() == sgwNode)
            {
                return ch;
            }
        }
    }
    return nullptr;
}

/**
 * Compute the Earth-surface sub-satellite (nadir) reference location in ECEF [m] for a satellite
 * mobility model, using the spherical Earth model shared with GeocentricEcefMobilityModel.
 *
 * @param satMob Satellite mobility model.
 * @return Earth-surface reference location in ECEF [m], or (0, 0, 0) if unavailable.
 */
Vector
ComputeSubSatelliteSurfaceEcef(Ptr<const MobilityModel> satMob)
{
    if (!satMob)
    {
        return Vector(0.0, 0.0, 0.0);
    }
    if (auto geoMob = DynamicCast<const GeocentricConstantPositionMobilityModel>(satMob))
    {
        const Vector geo = geoMob->GetGeographicPosition();
        return GeographicPositions::GeographicToCartesianCoordinates(
            geo.x,
            geo.y,
            0.0,
            GeographicPositions::SPHERE);
    }
    const Vector satPos = aerospace::GetEcefPosition(satMob);
    if (satPos.GetLength() <= 1e-6)
    {
        return Vector(0.0, 0.0, 0.0);
    }
    const Vector geo = GeographicPositions::CartesianToGeographicCoordinates(
        satPos,
        GeographicPositions::SPHERE);
    return GeographicPositions::GeographicToCartesianCoordinates(
        geo.x,
        geo.y,
        0.0,
        GeographicPositions::SPHERE);
}

/**
 * Compute the arithmetic centroid of a non-empty list of ECEF positions.
 *
 * @param positions ECEF positions [m].
 * @return Arithmetic mean ECEF position [m], or (0, 0, 0) if empty.
 */
Vector
ComputeEcefCentroid(const std::vector<Vector>& positions)
{
    if (positions.empty())
    {
        return Vector(0.0, 0.0, 0.0);
    }
    Vector sum(0.0, 0.0, 0.0);
    for (const Vector& p : positions)
    {
        sum.x += p.x;
        sum.y += p.y;
        sum.z += p.z;
    }
    const double invN = 1.0 / static_cast<double>(positions.size());
    return Vector(sum.x * invN, sum.y * invN, sum.z * invN);
}

/**
 * Predict the Earth-fixed cell t-Service stop time when an orbiting SGP4 satellite drops below
 * the minimum elevation angle as seen from a ground reference point (3GPP TS 38.331 Sec. 5.5.4.19).
 *
 * @param sgp4 Satellite SGP4 mobility model.
 * @param groundRefEcef Ground reference point in ECEF [m].
 * @param minElevDeg Minimum service elevation angle [deg].
 * @param now Current simulation time.
 * @return Predicted service-stop timestamp, or Time(0) if the satellite never sets within horizon.
 */
Time
ComputeSatelliteServiceStopTime(Ptr<const AerospaceSgp4MobilityModel> sgp4,
                                const Vector& groundRefEcef,
                                double minElevDeg,
                                Time now)
{
    if (!sgp4 || groundRefEcef.GetLength() <= 1e-6)
    {
        return Time(0);
    }
    const double periodSec = sgp4->GetOrbitalPeriodSeconds();
    if (periodSec <= 0.0)
    {
        return Time(0);
    }

    auto elevAt = [&](double offsetSec) -> double {
        const Vector satPos = sgp4->PropagateEcef(now + Seconds(offsetSec)).first;
        return AerospaceSatelliteAttitude::ComputeElevationAngleDeg(groundRefEcef, satPos);
    };

    const double maxHorizonSec = std::min(periodSec, 14400.0);
    double prevOffset = 0.0;
    bool seenVisible = (elevAt(0.0) >= minElevDeg);

    double offset = 0.0;
    while (offset < maxHorizonSec)
    {
        double step = 60.0;
        if (offset < 60.0)
        {
            step = 0.25;
        }
        else if (offset < 300.0)
        {
            step = 2.0;
        }
        else if (offset < 1800.0)
        {
            step = 10.0;
        }

        const double nextOffset = std::min(maxHorizonSec, offset + step);
        const double nextEl = elevAt(nextOffset);

        if (seenVisible && nextEl < minElevDeg)
        {
            double lo = prevOffset;
            double hi = nextOffset;
            for (int iter = 0; iter < 24; ++iter)
            {
                const double mid = 0.5 * (lo + hi);
                if (elevAt(mid) >= minElevDeg)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            return now + Seconds(hi);
        }

        if (nextEl >= minElevDeg)
        {
            seenVisible = true;
        }
        prevOffset = nextOffset;
        offset = nextOffset;
    }

    return Time(0);
}

/**
 * Steer every satellite gNB UPA independently toward the centroid of its served (or visible) UEs
 * and every UE UPA toward its serving (or highest-elevation) satellite, rescheduling periodically
 * when @p period is positive (3GPP TR 38.821 Sec. 6.1.1).
 *
 * @param gnbDevs Satellite gNB devices.
 * @param ueDevs Ground/mobile UE devices.
 * @param period Periodic tracking interval (0 disables rescheduling).
 * @param minElevDeg Minimum service elevation angle [deg] for visibility filtering.
 * @param visFilter Optional visibility filter whose current MinElevationDeg overrides @p minElevDeg
 *                  when present.
 */
void
PointAntennasImpl(NetDeviceContainer gnbDevs,
                  NetDeviceContainer ueDevs,
                  Time period,
                  double minElevDeg,
                  Ptr<AerospaceVisibilityFilter> visFilter)
{
    const uint32_t nSats = gnbDevs.GetN();
    const uint32_t nUes = ueDevs.GetN();
    if (nSats == 0 || nUes == 0)
    {
        return;
    }

    const double effMinElevDeg = visFilter ? visFilter->GetMinElevationDeg() : minElevDeg;
    const double horizonElevDeg = std::min(0.0, effMinElevDeg);

    std::vector<Ptr<NrGnbNetDevice>> gnbs(nSats);
    std::vector<Ptr<MobilityModel>> satMobs(nSats);
    std::vector<Vector> satPositions(nSats, Vector(0.0, 0.0, 0.0));
    std::map<uint16_t, uint32_t> cellIdToSatIdx;

    for (uint32_t g = 0; g < nSats; ++g)
    {
        Ptr<NetDevice> dev = gnbDevs.Get(g);
        if (!dev || !dev->GetNode())
        {
            continue;
        }
        Ptr<MobilityModel> satMob = dev->GetNode()->GetObject<MobilityModel>();
        if (!satMob)
        {
            continue;
        }
        satMobs[g] = satMob;
        satPositions[g] = aerospace::GetEcefPosition(satMob);

        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(dev);
        gnbs[g] = gnb;
        if (gnb && gnb->GetCellId() > 0)
        {
            cellIdToSatIdx.emplace(gnb->GetCellId(), g);
        }
    }

    std::vector<std::vector<Vector>> servedVisibleUes(nSats);
    std::vector<std::vector<Vector>> visibleUes(nSats);
    std::vector<std::vector<Vector>> servedAboveHorizonUes(nSats);
    std::vector<std::vector<Vector>> aboveHorizonUes(nSats);
    std::vector<Vector> allUePositions;
    allUePositions.reserve(nUes);

    // Classify each UE's serving/visible satellites and steer each UE UPA toward its serving
    // (or highest-elevation) satellite.
    for (uint32_t u = 0; u < nUes; ++u)
    {
        Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(ueDevs.Get(u));
        if (!ue || !ue->GetNode())
        {
            continue;
        }
        Ptr<MobilityModel> ueMob = ue->GetNode()->GetObject<MobilityModel>();
        if (!ueMob)
        {
            continue;
        }
        const Vector uePos = aerospace::GetEcefPosition(ueMob);
        allUePositions.push_back(uePos);

        std::optional<uint32_t> rrcSatIdx;
        const uint16_t servingCellId = ue->GetRrc() ? ue->GetRrc()->GetCellId() : 0;
        if (servingCellId > 0)
        {
            auto it = cellIdToSatIdx.find(servingCellId);
            if (it != cellIdToSatIdx.end())
            {
                rrcSatIdx = it->second;
            }
        }

        std::optional<uint32_t> bestElevSatIdx;
        double bestElev = -999.0;
        double rrcSatElev = -999.0;
        for (uint32_t g = 0; g < nSats; ++g)
        {
            if (!satMobs[g])
            {
                continue;
            }
            const double el =
                AerospaceSatelliteAttitude::ComputeElevationAngleDeg(uePos, satPositions[g]);
            if (el >= effMinElevDeg)
            {
                visibleUes[g].push_back(uePos);
            }
            if (el >= horizonElevDeg)
            {
                aboveHorizonUes[g].push_back(uePos);
            }
            if (rrcSatIdx.has_value() && *rrcSatIdx == g)
            {
                rrcSatElev = el;
            }
            if (el > bestElev)
            {
                bestElev = el;
                bestElevSatIdx = g;
            }
        }

        const std::optional<uint32_t> assignedSatIdx =
            rrcSatIdx.has_value() ? rrcSatIdx : bestElevSatIdx;
        if (assignedSatIdx.has_value())
        {
            const uint32_t g = *assignedSatIdx;
            const double assignedElev = rrcSatIdx.has_value() ? rrcSatElev : bestElev;
            if (assignedElev >= effMinElevDeg)
            {
                servedVisibleUes[g].push_back(uePos);
            }
            if (assignedElev >= horizonElevDeg)
            {
                servedAboveHorizonUes[g].push_back(uePos);
            }

            const Vector& satPos = satPositions[g];
            for (uint32_t cc = 0; cc < ue->GetCcMapSize(); ++cc)
            {
                if (ue->GetPhy(cc) && ue->GetPhy(cc)->GetSpectrumPhy())
                {
                    Ptr<UniformPlanarArray> upa = DynamicCast<UniformPlanarArray>(
                        ue->GetPhy(cc)->GetSpectrumPhy()->GetAntenna());
                    AerospaceSatelliteAttitude::SteerArrayToward(upa, uePos, satPos);
                }
            }
        }
    }

    // Steer each satellite UPA independently toward its own served/visible UEs, falling back to
    // sub-satellite nadir when no UEs are visible (3GPP TR 38.821 Sec. 6.1.1).
    for (uint32_t g = 0; g < nSats; ++g)
    {
        if (!gnbs[g] || !satMobs[g])
        {
            continue;
        }
        const Vector& satPos = satPositions[g];

        Vector aimTarget(0.0, 0.0, 0.0);
        bool hasTarget = false;
        if (!servedVisibleUes[g].empty())
        {
            aimTarget = ComputeEcefCentroid(servedVisibleUes[g]);
            hasTarget = true;
        }
        else if (!visibleUes[g].empty())
        {
            aimTarget = ComputeEcefCentroid(visibleUes[g]);
            hasTarget = true;
        }
        else if (!servedAboveHorizonUes[g].empty())
        {
            aimTarget = ComputeEcefCentroid(servedAboveHorizonUes[g]);
            hasTarget = true;
        }
        else if (!aboveHorizonUes[g].empty())
        {
            aimTarget = ComputeEcefCentroid(aboveHorizonUes[g]);
            hasTarget = true;
        }
        else
        {
            const Vector nadir = (satPos.GetLength() > 6000000.0)
                                     ? ComputeSubSatelliteSurfaceEcef(satMobs[g])
                                     : Vector(0.0, 0.0, 0.0);
            if (nadir.GetLength() > 1e-6 && CalculateDistance(satPos, nadir) > 1e-3)
            {
                aimTarget = nadir;
                hasTarget = true;
            }
            else if (!allUePositions.empty())
            {
                aimTarget = ComputeEcefCentroid(allUePositions);
                hasTarget = true;
            }
        }

        if (!hasTarget)
        {
            continue;
        }
        for (uint32_t cc = 0; cc < gnbs[g]->GetCcMapSize(); ++cc)
        {
            if (gnbs[g]->GetPhy(cc) && gnbs[g]->GetPhy(cc)->GetSpectrumPhy())
            {
                Ptr<UniformPlanarArray> upa = DynamicCast<UniformPlanarArray>(
                    gnbs[g]->GetPhy(cc)->GetSpectrumPhy()->GetAntenna());
                AerospaceSatelliteAttitude::SteerArrayToward(upa, satPos, aimTarget);
            }
        }
    }

    if (period > Time(0))
    {
        Simulator::Schedule(period,
                            &PointAntennasImpl,
                            gnbDevs,
                            ueDevs,
                            period,
                            minElevDeg,
                            visFilter);
    }
}

} // namespace

TypeId
NrNtnHelper::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrNtnHelper")
                            .SetParent<Object>()
                            .SetGroupName("Nr")
                            .AddConstructor<NrNtnHelper>();
    return tid;
}

NrNtnHelper::NrNtnHelper()
    : m_orbitPreset(NrNtnTerminalPresets::GetOrbitPreset(NrNtnOrbitPresetId::LEO_600)),
      m_terminalPreset(NrNtnTerminalPresets::GetTerminalPreset(
          NrNtnTerminalPresetId::HANDHELD_SBAND_FDD))
{
}

void
NrNtnHelper::SetOrbitPreset(NrNtnOrbitPresetId orbitId)
{
    m_orbitPreset = NrNtnTerminalPresets::GetOrbitPreset(orbitId);
}

void
NrNtnHelper::SetOrbitPreset(const NrNtnOrbitPreset& customOrbit)
{
    m_orbitPreset = customOrbit;
}

void
NrNtnHelper::SetTerminalPreset(NrNtnTerminalPresetId terminalId)
{
    m_terminalPreset = NrNtnTerminalPresets::GetTerminalPreset(terminalId);
}

void
NrNtnHelper::SetTerminalPreset(const NrNtnTerminalPreset& customTerminal)
{
    m_terminalPreset = customTerminal;
}

void
NrNtnHelper::SetPayloadType(NrNtnPayloadType payloadType)
{
    m_payloadType = payloadType;
}

void
NrNtnHelper::SetScenario(const std::string& scenario)
{
    m_scenario = scenario;
}

void
NrNtnHelper::SetCondition(const std::string& condition)
{
    m_condition = condition;
}

void
NrNtnHelper::SetShadowingEnabled(bool enabled)
{
    m_shadowingEnabled = enabled;
}

void
NrNtnHelper::SetMinElevationDeg(double minElevDeg)
{
    m_minElevOverrideDeg = minElevDeg;
}

void
NrNtnHelper::SetRainRateMmHr(double rainRateMmHr)
{
    m_rainRateMmHr = rainRateMmHr;
}

void
NrNtnHelper::SetBuildingEntryLossEnabled(bool enabled, bool thermallyEfficient)
{
    m_belEnabled = enabled;
    m_belThermallyEfficient = thermallyEfficient;
}

void
NrNtnHelper::SetUseIdealRrc(bool useIdealRrc)
{
    m_useIdealRrc = useIdealRrc;
}

void
NrNtnHelper::SetDisableHarqFeedback(bool disable)
{
    m_disableHarqOverride = disable;
}

void
NrNtnHelper::SetHalfDuplexFdd(bool enable)
{
    m_hdFddOverride = enable;
}

void
NrNtnHelper::SetUseNtnRlcAm(bool enable)
{
    m_useNtnRlcAmOverride = enable;
}

void
NrNtnHelper::SetEnableCho(bool enable, NrNtnChoAlgorithm::ChoTriggerMode mode)
{
    m_enableCho = enable;
    m_choMode = mode;
}

void
NrNtnHelper::SetEnableRachLessHandover(bool enable)
{
    m_enableRachLessHo = enable;
}

void
NrNtnHelper::SetEnableIsl(bool enable, uint32_t numPlanes, uint32_t satsPerPlane)
{
    m_enableIsl = enable;
    m_islPlanes = std::max(1u, numPlanes);
    m_islSatsPerPlane = std::max(1u, satsPerPlane);
}

void
NrNtnHelper::SetExtraLinkMarginDb(double marginDb)
{
    m_extraLinkMarginDb = marginDb;
}

void
NrNtnHelper::SetSib19Periodicity(Time period)
{
    m_sib19Periodicity = period;
}

void
NrNtnHelper::SetAntennaTrackingInterval(Time period)
{
    m_antennaTrackInterval = period;
}

void
NrNtnHelper::PointAntennasLoop(NetDeviceContainer gnbDevs,
                               NetDeviceContainer ueDevs,
                               Time period)
{
    PointAntennasImpl(gnbDevs, ueDevs, period, 0.0, nullptr);
}

NrNtnScenarioResult
NrNtnHelper::InstallScenario(NodeContainer satNodes,
                             NodeContainer ueNodes,
                             NodeContainer gwNodes,
                             bool attachUes)
{
    NS_ABORT_MSG_IF(satNodes.GetN() == 0, "NrNtnHelper requires at least 1 satellite node");
    NS_ABORT_MSG_IF(ueNodes.GetN() == 0, "NrNtnHelper requires at least 1 UE node");

    NrNtnScenarioResult res;
    res.orbitPreset = m_orbitPreset;
    res.terminalPreset = m_terminalPreset;
    res.payloadType = m_payloadType;
    res.satNodes = satNodes;
    res.ueNodes = ueNodes;

    const double minElevDeg =
        m_minElevOverrideDeg.has_value() ? *m_minElevOverrideDeg : m_orbitPreset.minElevationDeg;
    const bool disableHarq = m_disableHarqOverride.has_value()
                                 ? *m_disableHarqOverride
                                 : m_terminalPreset.disableHarqFeedback;
    const bool hdFdd =
        m_hdFddOverride.has_value() ? *m_hdFddOverride : m_terminalPreset.halfDuplexFdd;
    const bool useNtnRlcAm =
        m_useNtnRlcAmOverride.has_value() ? *m_useNtnRlcAmOverride : m_terminalPreset.use18BitNtnRlcAm;
    const bool isTransparent = (m_payloadType == NrNtnPayloadType::TRANSPARENT);

    // 1. Ensure satellite mobility (default to SGP4 circular/Walker orbit if unset).
    // When ISL is enabled, honor m_islSatsPerPlane while clamping nPlanes * satsPerPlane <= nSats
    // so SGP4 plane assignment and AerospaceIslTopology::BuildWalkerMesh() stay consistent
    // (3GPP TR 38.821 Sec. 5.2).
    const uint32_t nSats = satNodes.GetN();
    const uint32_t nPlanes = m_enableIsl ? std::min(m_islPlanes, nSats) : 1u;
    const uint32_t maxSatsPerPlane = std::max(1u, nSats / nPlanes);
    const uint32_t satsPerPlane =
        m_enableIsl ? std::min(m_islSatsPerPlane, maxSatsPerPlane) : nSats;
    if (m_enableIsl && (nPlanes < m_islPlanes || satsPerPlane < m_islSatsPerPlane))
    {
        NS_LOG_WARN("Clamping Walker ISL grid from " << m_islPlanes << "x" << m_islSatsPerPlane
                                                     << " to " << nPlanes << "x" << satsPerPlane
                                                     << " for " << nSats << " satellite(s)");
    }
    for (uint32_t i = 0; i < nSats; ++i)
    {
        if (!satNodes.Get(i)->GetObject<MobilityModel>())
        {
            Ptr<AerospaceSgp4MobilityModel> sgp4 = CreateObject<AerospaceSgp4MobilityModel>();
            const uint32_t planeIdx = (nPlanes > 1) ? (i / satsPerPlane) : 0u;
            const uint32_t satInPlane = (nPlanes > 1) ? (i % satsPerPlane) : i;
            const double planeSpacingDeg = (nPlanes > 1) ? std::min(30.0, 180.0 / nPlanes) : 0.0;
            const double raanDeg = planeIdx * planeSpacingDeg;
            const double anomDeg = satInPlane * 15.0;
            sgp4->SetCircularOrbit(m_orbitPreset.altitudeKm,
                                   m_orbitPreset.inclinationDeg,
                                   raanDeg,
                                   anomDeg);
            satNodes.Get(i)->AggregateObject(sgp4);
        }
    }

    // Reference sub-satellite point of sat 0 for default UE/GW placement
    Vector sat0Geo(0.0, 0.0, m_orbitPreset.altitudeKm * 1000.0);
    if (auto sat0GeoMob =
            DynamicCast<GeocentricConstantPositionMobilityModel>(satNodes.Get(0)->GetObject<MobilityModel>()))
    {
        sat0Geo = sat0GeoMob->GetGeographicPosition();
    }

    // 2. Ensure UE mobility (default around nadir of satellite 0)
    for (uint32_t u = 0; u < ueNodes.GetN(); ++u)
    {
        if (!ueNodes.Get(u)->GetObject<MobilityModel>())
        {
            Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
            const double dLat = 0.02 * static_cast<double>(u % 5);
            const double dLon = 0.02 * static_cast<double>(u / 5);
            ueMob->SetGeographicPosition(Vector(std::clamp(sat0Geo.x + dLat, -89.0, 89.0),
                                                sat0Geo.y + dLon,
                                                0.0));
            ueNodes.Get(u)->AggregateObject(ueMob);
        }
    }

    // 3. Ensure Gateway node(s)
    if (gwNodes.GetN() == 0)
    {
        gwNodes.Create(1);
    }
    for (uint32_t g = 0; g < gwNodes.GetN(); ++g)
    {
        if (!gwNodes.Get(g)->GetObject<MobilityModel>())
        {
            Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
            gwMob->SetGeographicPosition(Vector(sat0Geo.x, sat0Geo.y + 0.05 * g, 0.0));
            gwNodes.Get(g)->AggregateObject(gwMob);
        }
    }
    res.gwNodes = gwNodes;

    // 4. Propagation delay model (1-hop ConstantSpeed vs 2-hop Transparent)
    if (isTransparent)
    {
        res.twoHopDelayModel = CreateObject<AerospaceTwoHopPropagationDelayModel>();
        res.twoHopDelayModel->SetTransponderProcessingDelay(MicroSeconds(20));
        for (uint32_t i = 0; i < nSats; ++i)
        {
            Ptr<MobilityModel> satMob = satNodes.Get(i)->GetObject<MobilityModel>();
            Ptr<MobilityModel> gwMob =
                gwNodes.Get(i % gwNodes.GetN())->GetObject<MobilityModel>();
            res.twoHopDelayModel->SetGatewayForSatellite(satMob, gwMob);
        }
        res.delayModel = res.twoHopDelayModel;
    }
    else
    {
        res.delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
    }

    // 5. Compute worst-case RTT & CellSpecificKoffset (3GPP TS 38.213 Sec. 4.1)
    Time maxObservedOneWay = Seconds(0);
    for (uint32_t s = 0; s < nSats; ++s)
    {
        Ptr<MobilityModel> sm = satNodes.Get(s)->GetObject<MobilityModel>();
        for (uint32_t u = 0; u < ueNodes.GetN(); ++u)
        {
            Ptr<MobilityModel> um = ueNodes.Get(u)->GetObject<MobilityModel>();
            const double el = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
                aerospace::GetEcefPosition(um),
                aerospace::GetEcefPosition(sm));
            if (el >= minElevDeg)
            {
                maxObservedOneWay = std::max(maxObservedOneWay, res.delayModel->GetDelay(sm, um));
            }
        }
    }
    const double worstGwElevDeg = std::min(minElevDeg, 10.0);
    const Time transponderProcDelay = isTransparent ? MicroSeconds(20) : Seconds(0);
    const Time worstCaseOrbitOneWay =
        NrNtnTerminalPresets::ComputeMaxOneWayDelay(m_orbitPreset.altitudeKm,
                                                    minElevDeg,
                                                    isTransparent,
                                                    worstGwElevDeg) +
        transponderProcDelay;
    const Time worstCaseOneWay = std::max(maxObservedOneWay, worstCaseOrbitOneWay);
    const Time slotPeriod = MicroSeconds(1000 >> m_terminalPreset.numerology);
    const Time designRtt = std::max(worstCaseOneWay * 2, MilliSeconds(4));
    res.kOffsetSlots = NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(
        designRtt + MilliSeconds(16),
        slotPeriod,
        8);

    // 6. Spectrum Bands & NTN Channel Setup
    CcBwpCreator ccBwpCreator;
    res.bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
        CcBwpCreator::SimpleOperationBandConf(m_terminalPreset.dlCarrierFreqHz,
                                              m_terminalPreset.bandwidthHz,
                                              1));
    res.bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
        CcBwpCreator::SimpleOperationBandConf(m_terminalPreset.ulCarrierFreqHz,
                                              m_terminalPreset.bandwidthHz,
                                              1));

    res.channelHelper = CreateObject<NrChannelHelper>();
    res.channelHelper->ConfigureFactories(m_scenario, m_condition, "ThreeGpp");
    res.channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(m_shadowingEnabled));
    res.channelHelper->SetPropagationDelayModel(res.delayModel);
    res.channelHelper->AssignChannelsToBands({res.bandDl, res.bandUl});

    // SpectrumChannel chains transmit filters and propagation loss models via intrusive
    // m_next pointers, so each distinct channel must receive dedicated instances at its
    // own carrier frequency (3GPP TR 38.811 Sec. 6.6.1-6.6.4).
    const double maxSlantRangeM =
        NrNtnTerminalPresets::ComputeMaxSlantRangeM(m_orbitPreset.altitudeKm, 0.0) * 1.2;
    const bool enableImpairment = (m_rainRateMmHr > 0.0 || m_belEnabled);
    AerospaceImpairmentPropagationLossModel::BuildingType buildingType =
        AerospaceImpairmentPropagationLossModel::OUTDOOR;
    if (m_belEnabled)
    {
        buildingType = m_belThermallyEfficient
                           ? AerospaceImpairmentPropagationLossModel::THERMALLY_EFFICIENT
                           : AerospaceImpairmentPropagationLossModel::TRADITIONAL;
    }

    auto allBwps = CcBwpCreator::GetAllBwps({res.bandDl, res.bandUl});
    std::set<SpectrumChannel*> configuredChannels;
    for (auto& bwpRef : allBwps)
    {
        Ptr<SpectrumChannel> ch = bwpRef.get()->GetChannel();
        if (!ch || !configuredChannels.insert(PeekPointer(ch)).second)
        {
            continue;
        }

        Ptr<AerospaceVisibilityFilter> visFilter = CreateObject<AerospaceVisibilityFilter>();
        visFilter->SetAttribute("MinElevationDeg", DoubleValue(minElevDeg));
        visFilter->SetAttribute("MaxSlantRangeM", DoubleValue(maxSlantRangeM));
        ch->AddSpectrumTransmitFilter(visFilter);
        if (!res.visibilityFilter)
        {
            res.visibilityFilter = visFilter;
        }

        if (enableImpairment)
        {
            Ptr<AerospaceImpairmentPropagationLossModel> impModel =
                CreateObject<AerospaceImpairmentPropagationLossModel>();
            impModel->SetAttribute("Frequency", DoubleValue(bwpRef.get()->m_centralFrequency));
            impModel->SetAttribute("RainRateMmHr", DoubleValue(m_rainRateMmHr));
            impModel->SetAttribute("BuildingType", EnumValue(buildingType));
            ch->AddPropagationLossModel(impModel);
            if (!res.impairmentModel)
            {
                res.impairmentModel = impModel;
            }
        }
    }

    // 7. Protocol Timers, RLC/PDCP, EPC & NrHelper
    const Time rrcTimeout = std::max(Seconds(2), designRtt * 6);
    const Time ueRrcTimeout = std::min(rrcTimeout, Seconds(10));
    const Time hoJoiningTimeout = std::max(Seconds(2), designRtt * 6);
    const Time hoLeavingTimeout = (m_payloadType == NrNtnPayloadType::REGENERATIVE_FULL_GNB)
                                      ? std::max(Seconds(2), designRtt * 8)
                                      : hoJoiningTimeout;
    const Time hoPrepTimeout = std::max(Seconds(1), designRtt * 4);
    Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration", TimeValue(rrcTimeout));
    Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration", TimeValue(rrcTimeout));
    Config::SetDefault("ns3::NrGnbRrc::HandoverJoiningTimeoutDuration",
                       TimeValue(hoJoiningTimeout));
    Config::SetDefault("ns3::NrGnbRrc::HandoverLeavingTimeoutDuration",
                       TimeValue(hoLeavingTimeout));
    Config::SetDefault("ns3::NrGnbRrc::HandoverPreparationTimeoutDuration",
                       TimeValue(hoPrepTimeout));
    Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(ueRrcTimeout));
    Config::SetDefault("ns3::NrUeRrc::T301", TimeValue(ueRrcTimeout));
    Config::SetDefault("ns3::NrUeRrc::T304", TimeValue(std::min(hoJoiningTimeout, Seconds(10))));
    Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset",
                       TimeValue(std::max(Seconds(1), designRtt * 3)));
    Config::SetDefault("ns3::NrGnbRrc::EnableRachLessHandover", BooleanValue(m_enableRachLessHo));
    Config::SetDefault("ns3::NrUeRrc::EnableRachLessHandover", BooleanValue(m_enableRachLessHo));

    // SRB1 unconditionally uses NrRlcAm on both UE and gNB (and AM DRBs use NrRlcAm when
    // useNtnRlcAm is false). Scale t-PollRetransmit beyond RTT + K_offset so STATUS ACKs
    // arrive before polling hits MaxRetxThreshold (3GPP TS 38.322 Sec. 5.3.3.4).
    const Time kOffsetDuration = slotPeriod * res.kOffsetSlots;
    const Time rlcPollRetxTimer = std::max(MilliSeconds(200), designRtt * 2 + kOffsetDuration);
    const Time rlcReorderingTimer = std::max(MilliSeconds(100), designRtt);
    Config::SetDefault("ns3::NrRlcAm::PollRetransmitTimer", TimeValue(rlcPollRetxTimer));
    Config::SetDefault("ns3::NrRlcAm::ReorderingTimer", TimeValue(rlcReorderingTimer));

    if (useNtnRlcAm)
    {
        Config::SetDefault("ns3::NrGnbRrc::QosFlowToRlcMapping",
                           EnumValue(NrGnbRrc::RLC_NTN_AM_ALWAYS));
        Config::SetDefault("ns3::NrUeRrc::UseNtnRlcAm", BooleanValue(true));
        Config::SetDefault("ns3::NrNtnRlcAm::MaxTxBufferSize",
                           UintegerValue(m_terminalPreset.rlcMaxTxBufferBytes));
        Config::SetDefault("ns3::NrNtnRlcAm::SnFieldLength", UintegerValue(18));
        Config::SetDefault("ns3::NrNtnRlcAm::PollRetransmitTimer", TimeValue(rlcPollRetxTimer));
        Config::SetDefault("ns3::NrNtnRlcAm::ReassemblyTimer", TimeValue(rlcReorderingTimer));
    }
    else
    {
        // Reset leaked 18-bit NTN RLC AM defaults across multi-scenario sweeps while preserving an
        // explicit caller QosFlowToRlcMapping such as RLC_AM_ALWAYS (3GPP TS 38.322 Sec. 6.2.2.3).
        TypeId::AttributeInformation rlcMapInfo;
        if (NrGnbRrc::GetTypeId().LookupAttributeByName("QosFlowToRlcMapping", &rlcMapInfo) &&
            rlcMapInfo.initialValue)
        {
            auto currentRlcMap =
                DynamicCast<const EnumValue<NrGnbRrc::NrQosFlowToRlcMapping_t>>(
                    rlcMapInfo.initialValue);
            if (currentRlcMap && currentRlcMap->Get() == NrGnbRrc::RLC_NTN_AM_ALWAYS)
            {
                Config::SetDefault("ns3::NrGnbRrc::QosFlowToRlcMapping",
                                   EnumValue(NrGnbRrc::RLC_SM_ALWAYS));
            }
        }
        Config::SetDefault("ns3::NrUeRrc::UseNtnRlcAm", BooleanValue(false));
    }
    if (m_terminalPreset.use18BitPdcp)
    {
        Config::SetDefault("ns3::NrPdcp::SnFieldLength", UintegerValue(18));
        Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
        Config::SetDefault(
            "ns3::NrPdcp::ReorderingTimer",
            TimeValue(std::min(Seconds(10), std::max(MilliSeconds(100), designRtt))));
    }
    else
    {
        Config::SetDefault("ns3::NrPdcp::SnFieldLength", UintegerValue(12));
        Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(false));
        Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(MilliSeconds(100)));
    }

    res.epcHelper = CreateObject<NrPointToPointEpcHelper>();
    Time s1uDelay = Seconds(0);
    if (m_payloadType == NrNtnPayloadType::REGENERATIVE_FULL_GNB)
    {
        // Onboard full gNB traverses the satellite-to-gateway feeder link on S1-U (3GPP TR 38.821
        // Sec. 5.2). Seed with satellite 0 feeder delay; per-satellite channels are bound to their
        // AerospaceFeederLinkController after device installation.
        const double d0 = CalculateDistance(
            aerospace::GetEcefPosition(satNodes.Get(0)->GetObject<MobilityModel>()),
            aerospace::GetEcefPosition(gwNodes.Get(0)->GetObject<MobilityModel>()));
        s1uDelay = Seconds(d0 / aerospace::SPEED_OF_LIGHT_MPS);
    }
    else if (m_payloadType == NrNtnPayloadType::REGENERATIVE_DU)
    {
        // Split CU/DU carries the feeder hop on F1-C/F1-U; CU-to-SGW S1-U is terrestrial.
        s1uDelay = MilliSeconds(2);
    }
    res.epcHelper->SetAttribute("S1uLinkDelay", TimeValue(s1uDelay));

    res.bfHelper = CreateObject<IdealBeamformingHelper>();
    res.bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

    res.nrHelper = CreateObject<NrHelper>();
    res.nrHelper->SetEpcHelper(res.epcHelper);
    res.nrHelper->SetBeamformingHelper(res.bfHelper);
    res.nrHelper->SetAttribute("UseIdealRrc", BooleanValue(m_useIdealRrc));
    if (m_enableCho)
    {
        res.nrHelper->SetHandoverAlgorithmType("ns3::NrNtnChoAlgorithm");
        res.nrHelper->SetHandoverAlgorithmAttribute("TriggerMode", EnumValue(m_choMode));
    }

    res.nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
    res.nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(res.kOffsetSlots + 64));
    res.nrHelper->SetSchedulerAttribute("DisableDlHarqFeedback", BooleanValue(disableHarq));
    res.nrHelper->SetSchedulerAttribute("DisableUlHarqFeedback", BooleanValue(disableHarq));
    res.nrHelper->SetSchedulerAttribute("AllUesHalfDuplexFdd", BooleanValue(hdFdd));
    res.nrHelper->SetGnbMacAttribute("NumHarqProcess",
                                     UintegerValue(m_terminalPreset.numHarqProcesses));
    res.nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(80));
    res.nrHelper->SetUeMacAttribute("NumHarqProcess",
                                    UintegerValue(m_terminalPreset.numHarqProcesses));

    // Configure antennas from terminal preset (plus optional extra margin)
    NrNtnTerminalPreset effPreset = m_terminalPreset;
    effPreset.satAntennaGainDb += m_extraLinkMarginDb * 0.5;
    effPreset.ueAntennaGainDb += m_extraLinkMarginDb * 0.5;
    NrNtnTerminalPresets::ConfigureSatAntenna(res.nrHelper, effPreset);
    NrNtnTerminalPresets::ConfigureUeAntenna(res.nrHelper, effPreset);

    // 8. Install Devices & Configure FDD BWPs + Power + K_offset
    res.gnbDevs = res.nrHelper->InstallGnbDevice(satNodes, allBwps);
    res.ueDevs = res.nrHelper->InstallUeDevice(ueNodes, allBwps);

    for (uint32_t g = 0; g < res.gnbDevs.GetN(); ++g)
    {
        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(g));
        gnb->GetPhy(0)->SetAttribute("Numerology", UintegerValue(m_terminalPreset.numerology));
        gnb->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnb->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(res.kOffsetSlots));
        gnb->GetPhy(0)->SetTxPower(m_terminalPreset.satTxPowerDbm);
        gnb->GetPhy(0)->SetNoiseFigure(m_terminalPreset.satNoiseFigureDb);

        gnb->GetPhy(1)->SetAttribute("Numerology", UintegerValue(m_terminalPreset.numerology));
        gnb->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnb->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(res.kOffsetSlots));
        gnb->GetPhy(1)->SetNoiseFigure(m_terminalPreset.satNoiseFigureDb);

        if (hdFdd)
        {
            auto hdFddMap = std::make_shared<NrMacSchedulerNs3::HdFddSlotMap>();
            for (uint32_t cc = 0; cc < gnb->GetCcMapSize(); ++cc)
            {
                if (Ptr<NrMacSchedulerNs3> sched =
                        DynamicCast<NrMacSchedulerNs3>(gnb->GetScheduler(cc)))
                {
                    sched->SetHdFddSlotReservationMap(hdFddMap);
                }
            }
        }

        // Allow NTN OFDM cyclic-prefix / ephemeris-drift arrival tolerance across multi-UE UL
        for (uint32_t cc = 0; cc < gnb->GetCcMapSize(); ++cc)
        {
            if (gnb->GetPhy(cc) && gnb->GetPhy(cc)->GetSpectrumPhy())
            {
                gnb->GetPhy(cc)->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                                TimeValue(MicroSeconds(50)));
            }
        }
    }

    Time hdFddSwitchGuard = MicroSeconds(25);
    if (hdFdd && res.gnbDevs.GetN() > 0)
    {
        if (auto gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0)))
        {
            if (auto sched0 = DynamicCast<NrMacSchedulerNs3>(gnb0->GetScheduler(0)))
            {
                TimeValue guardVal;
                sched0->GetAttribute("HdFddSwitchGuard", guardVal);
                hdFddSwitchGuard = guardVal.Get();
            }
        }
    }

    for (uint32_t u = 0; u < res.ueDevs.GetN(); ++u)
    {
        Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(u));
        ue->GetPhy(0)->SetTxPower(m_terminalPreset.ueTxPowerDbm);
        ue->GetPhy(0)->SetNoiseFigure(m_terminalPreset.ueNoiseFigureDb);
        ue->GetPhy(1)->SetTxPower(m_terminalPreset.ueTxPowerDbm);
        ue->GetPhy(1)->SetNoiseFigure(m_terminalPreset.ueNoiseFigureDb);
        if (hdFdd)
        {
            for (uint32_t cc = 0; cc < ue->GetCcMapSize(); ++cc)
            {
                if (ue->GetPhy(cc))
                {
                    ue->GetPhy(cc)->SetHalfDuplexFdd(true);
                    ue->GetPhy(cc)->SetHdFddSwitchGuard(hdFddSwitchGuard);
                }
            }
        }
    }

    // 9. Point directional satellite & UE arrays along true ECEF LOS
    PointAntennasImpl(res.gnbDevs,
                      res.ueDevs,
                      m_antennaTrackInterval,
                      minElevDeg,
                      res.visibilityFilter);

    // 10. Doppler model (bind to all gNB and UE NrSpectrumPhy per 3GPP TR 38.821 Sec. 6.1.3)
    res.dopplerModel = CreateObject<NrNtnDopplerModel>();
    res.dopplerModel->SetAttribute("CarrierFrequencyHz",
                                   DoubleValue(m_terminalPreset.dlCarrierFreqHz));

    Ptr<NrNtnDopplerModel> ulDopplerModel = res.dopplerModel;
    if (std::abs(m_terminalPreset.ulCarrierFreqHz - m_terminalPreset.dlCarrierFreqHz) > 1.0)
    {
        ulDopplerModel = CreateObject<NrNtnDopplerModel>();
        ulDopplerModel->SetAttribute("CarrierFrequencyHz",
                                     DoubleValue(m_terminalPreset.ulCarrierFreqHz));
    }

    for (uint32_t g = 0; g < res.gnbDevs.GetN(); ++g)
    {
        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(g));
        if (!gnb)
        {
            continue;
        }
        for (uint32_t cc = 0; cc < gnb->GetCcMapSize(); ++cc)
        {
            if (gnb->GetPhy(cc) && gnb->GetPhy(cc)->GetSpectrumPhy())
            {
                gnb->GetPhy(cc)->GetSpectrumPhy()->SetNtnDopplerModel(
                    (cc == 0) ? res.dopplerModel : ulDopplerModel);
            }
        }
    }

    for (uint32_t u = 0; u < res.ueDevs.GetN(); ++u)
    {
        Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(u));
        if (!ue)
        {
            continue;
        }
        for (uint32_t cc = 0; cc < ue->GetCcMapSize(); ++cc)
        {
            if (ue->GetPhy(cc) && ue->GetPhy(cc)->GetSpectrumPhy())
            {
                ue->GetPhy(cc)->GetSpectrumPhy()->SetNtnDopplerModel(
                    (cc == 0) ? res.dopplerModel : ulDopplerModel);
            }
        }
    }

    // 11. Payload Architecture Wiring (Transparent vs Regenerative Full vs Regenerative Split DU)
    // Bind regenerative S1-AP delay proxies to this scenario's EPC MME (3GPP TS 38.413) rather
    // than scanning global NodeList, preserving isolation in multi-EPC and roaming scenarios.
    Ptr<NrEpcMmeApplication> mmeApp =
        res.epcHelper ? res.epcHelper->GetMmeApplication() : nullptr;

    for (uint32_t g = 0; g < res.gnbDevs.GetN(); ++g)
    {
        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(g));
        Ptr<MobilityModel> satMob = satNodes.Get(g)->GetObject<MobilityModel>();
        Ptr<MobilityModel> gwMob = gwNodes.Get(g % gwNodes.GetN())->GetObject<MobilityModel>();

        Ptr<PointToPointChannel> s1uChannel =
            (m_payloadType == NrNtnPayloadType::REGENERATIVE_FULL_GNB)
                ? FindS1uP2pChannel(satNodes.Get(g), res.epcHelper->GetSgwNode())
                : nullptr;
        Ptr<AerospaceFeederLinkController> feederCtrl = CreateObject<AerospaceFeederLinkController>();
        constexpr double feederCarrierFreqHz = 30.0e9;
        feederCtrl->SetAttribute("CarrierFrequencyHz", DoubleValue(feederCarrierFreqHz));
        feederCtrl->Configure(satMob, gwMob, s1uChannel);
        if (s1uChannel && m_sib19Periodicity > Time(0))
        {
            feederCtrl->Start(m_sib19Periodicity);
        }
        if (m_rainRateMmHr > 0.0)
        {
            Ptr<AerospaceImpairmentPropagationLossModel> feederImpairment =
                CreateObject<AerospaceImpairmentPropagationLossModel>();
            feederImpairment->SetAttribute("Frequency", DoubleValue(feederCarrierFreqHz));
            feederImpairment->SetAttribute("RainRateMmHr", DoubleValue(m_rainRateMmHr));
            feederImpairment->SetAttribute(
                "BuildingType",
                EnumValue(AerospaceImpairmentPropagationLossModel::OUTDOOR));
            feederCtrl->SetImpairmentModel(feederImpairment);
        }
        res.feederControllers.push_back(feederCtrl);

        if (m_payloadType == NrNtnPayloadType::TRANSPARENT)
        {
            Ptr<NrNtnTransparentRelay> relay = CreateObject<NrNtnTransparentRelay>();
            relay->Configure(gnb, satMob, gwMob, res.twoHopDelayModel, feederCtrl);
            relay->Start(m_sib19Periodicity);
            res.relays.push_back(relay);
        }
        else
        {
            // Regenerative: broadcast ephemeris SIB19 (common TA = 0)
            NrRrcSap::SystemInformationBlockType19 sib19;
            sib19.satPositionEcef = aerospace::GetEcefPosition(satMob);
            sib19.satVelocityEcef = satMob->GetVelocity();
            sib19.epochTime = Simulator::Now();
            sib19.taCommonSec = 0.0;
            sib19.ntnUlSyncValidityDuration = Seconds(60);
            gnb->GetPhy(0)->SetSib19(sib19);
            gnb->GetPhy(0)->SetSib19Periodicity(m_sib19Periodicity);

            if (m_payloadType == NrNtnPayloadType::REGENERATIVE_FULL_GNB && mmeApp)
            {
                Ptr<NrEpcGnbApplication> gnbApp;
                for (uint32_t a = 0; a < satNodes.Get(g)->GetNApplications(); ++a)
                {
                    gnbApp = DynamicCast<NrEpcGnbApplication>(satNodes.Get(g)->GetApplication(a));
                    if (gnbApp)
                    {
                        break;
                    }
                }
                if (gnbApp)
                {
                    Ptr<NrNtnS1apDelayProxy> proxy = CreateObject<NrNtnS1apDelayProxy>();
                    proxy->Install(
                        gnb->GetCellId(),
                        gnbApp,
                        mmeApp,
                        MakeCallback(&AerospaceFeederLinkController::GetCurrentOneWayDelay, feederCtrl));
                    res.s1apProxies.push_back(proxy);
                }
            }
            else if (m_payloadType == NrNtnPayloadType::REGENERATIVE_DU)
            {
                Ptr<NrNtnF1SplitManager> f1Mgr = CreateObject<NrNtnF1SplitManager>();
                f1Mgr->Install(
                    gnb,
                    MakeCallback(&AerospaceFeederLinkController::GetCurrentOneWayDelay, feederCtrl));
                res.f1SplitManagers.push_back(f1Mgr);
            }
        }
    }

    // 12. Optional Walker ISL Topology
    if (m_enableIsl && nSats > 1)
    {
        res.islTopology = CreateObject<AerospaceIslTopology>();
        res.islTopology->SetSatellites(satNodes);
        res.islTopology->BuildWalkerMesh(nPlanes, satsPerPlane, false);
        res.islTopology->UpdateTopology();
    }

    // 13. Internet, RemoteHost, UE NTN Timing Advance & Attachment
    auto [remoteHost, remoteHostAddr] =
        res.epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
    res.remoteHost = remoteHost;
    res.remoteHostAddr = remoteHostAddr;

    if (attachUes)
    {
        InternetStackHelper internet;
        internet.Install(ueNodes);
        res.ueIpIfaces = res.epcHelper->AssignUeIpv4Address(res.ueDevs);
    }

    // Pre-compute initial highest-elevation serving satellite per UE so both CHO cell contexts
    // (Earth-fixed t-Service stop time) and UE attachment share the same geometry.
    std::vector<uint32_t> ueBestSat(res.ueDevs.GetN(), 0);
    std::vector<std::vector<Vector>> attachedUePositions(nSats);
    std::vector<std::vector<Vector>> visibleUePositions(nSats);
    std::vector<Vector> allUePositions;
    allUePositions.reserve(res.ueDevs.GetN());
    for (uint32_t u = 0; u < res.ueDevs.GetN(); ++u)
    {
        Ptr<MobilityModel> ueMob = ueNodes.Get(u)->GetObject<MobilityModel>();
        const Vector uePos = aerospace::GetEcefPosition(ueMob);
        allUePositions.push_back(uePos);

        uint32_t bestSatIdx = 0;
        double bestElev = -999.0;
        for (uint32_t s = 0; s < nSats; ++s)
        {
            const Vector satPos =
                aerospace::GetEcefPosition(satNodes.Get(s)->GetObject<MobilityModel>());
            const double el = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(uePos, satPos);
            if (el >= minElevDeg)
            {
                visibleUePositions[s].push_back(uePos);
            }
            if (el > bestElev)
            {
                bestElev = el;
                bestSatIdx = s;
            }
        }
        ueBestSat[u] = bestSatIdx;
        attachedUePositions[bestSatIdx].push_back(uePos);
    }
    const Vector overallUeCentroid = ComputeEcefCentroid(allUePositions);

    // Register X2 interfaces and CHO serving/neighbor NTN contexts on every satellite
    // (3GPP TS 38.300 Sec. 9.2.3.4, TS 38.331 Sec. 5.3.5.13, 5.5.4.18, 5.5.4.19).
    if (m_enableCho)
    {
        if (nSats > 1)
        {
            res.nrHelper->AddX2Interface(satNodes);
        }

        const Time now = Simulator::Now();
        std::vector<NrNtnChoAlgorithm::CellNtnContext> cellContexts(nSats);
        for (uint32_t s = 0; s < nSats; ++s)
        {
            Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(s));
            Ptr<MobilityModel> satMob = satNodes.Get(s)->GetObject<MobilityModel>();
            if (!gnb || !satMob)
            {
                continue;
            }
            NrNtnChoAlgorithm::CellNtnContext ctx;
            ctx.cellId = gnb->GetCellId();
            ctx.satMob = satMob;
            ctx.referenceLocationEcef = ComputeSubSatelliteSurfaceEcef(satMob);

            if (auto sgp4 = DynamicCast<const AerospaceSgp4MobilityModel>(satMob))
            {
                Vector serviceRefEcef = ctx.referenceLocationEcef;
                if (!attachedUePositions[s].empty())
                {
                    serviceRefEcef = ComputeEcefCentroid(attachedUePositions[s]);
                }
                else if (!visibleUePositions[s].empty())
                {
                    serviceRefEcef = ComputeEcefCentroid(visibleUePositions[s]);
                }
                else if (overallUeCentroid.GetLength() > 1e-6)
                {
                    serviceRefEcef = overallUeCentroid;
                }
                ctx.tServiceStop =
                    ComputeSatelliteServiceStopTime(sgp4, serviceRefEcef, minElevDeg, now);
                if (ctx.tServiceStop <= Time(0) &&
                    CalculateDistance(serviceRefEcef, ctx.referenceLocationEcef) > 1.0)
                {
                    ctx.tServiceStop = ComputeSatelliteServiceStopTime(sgp4,
                                                                       ctx.referenceLocationEcef,
                                                                       minElevDeg,
                                                                       now);
                }
            }
            cellContexts[s] = ctx;
        }

        for (uint32_t s = 0; s < nSats; ++s)
        {
            PointerValue pv;
            if (!res.gnbDevs.Get(s) ||
                !res.gnbDevs.Get(s)->GetAttributeFailSafe("NrHandoverAlgorithm", pv))
            {
                continue;
            }
            Ptr<NrNtnChoAlgorithm> choAlg = pv.Get<NrNtnChoAlgorithm>();
            if (!choAlg || cellContexts[s].cellId == 0)
            {
                continue;
            }
            choAlg->RegisterServingCell(cellContexts[s]);
            for (uint32_t other = 0; other < nSats; ++other)
            {
                if (other != s && cellContexts[other].cellId != 0)
                {
                    choAlg->RegisterNeighborCell(cellContexts[other]);
                }
            }
        }
    }

    for (uint32_t u = 0; u < res.ueDevs.GetN(); ++u)
    {
        Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(u));
        Ptr<MobilityModel> ueMob = ueNodes.Get(u)->GetObject<MobilityModel>();
        const uint32_t bestSatIdx = ueBestSat[u];

        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satNodes.Get(bestSatIdx)->GetObject<MobilityModel>());
        ta->SetPropagationDelayModel(res.delayModel);
        ue->GetPhy(0)->SetNtnTimingAdvance(ta);
        ue->GetPhy(1)->SetNtnTimingAdvance(ta);
        res.ueTimingAdvances.push_back(ta);

        if (isTransparent && bestSatIdx < res.relays.size() && res.relays[bestSatIdx])
        {
            res.relays[bestSatIdx]->AttachUeDevice(ue);
        }

        if (attachUes)
        {
            res.nrHelper->AttachToGnb(res.ueDevs.Get(u), res.gnbDevs.Get(bestSatIdx));
        }
    }

    // 14. KPI Collector ready to Start()
    res.kpiCollector = CreateObject<NrNtnKpiCollector>();
    res.kpiCollector->Configure(res.gnbDevs, res.ueDevs);
    res.kpiCollector->SetDopplerModel(res.dopplerModel);
    if (!res.relays.empty())
    {
        res.kpiCollector->SetTransparentRelays(res.relays);
    }

    return res;
}

} // namespace ns3
