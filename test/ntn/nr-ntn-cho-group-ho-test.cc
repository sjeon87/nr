// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/bandwidth-part-gnb.h"
#include "ns3/bwp-manager-algorithm.h"
#include "ns3/bwp-manager-gnb.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/error-model.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-epc-gnb-application.h"
#include "ns3/nr-epc-gnb-s1-sap.h"
#include "ns3/nr-epc-gtpu-header.h"
#include "ns3/nr-epc-ue-nas.h"
#include "ns3/nr-epc-x2-header.h"
#include "ns3/nr-epc-x2-sap.h"
#include "ns3/nr-epc-x2.h"
#include "ns3/nr-gnb-cmac-sap.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-sap.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-ntn-cho-algorithm.h"
#include "ns3/nr-ntn-rlc-am.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-pdcp-header.h"
#include "ns3/nr-pdcp-tag.h"
#include "ns3/nr-pdcp.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-qos-flow-tag.h"
#include "ns3/nr-qos-flow.h"
#include "ns3/nr-qos-rule.h"
#include "ns3/nr-radio-bearer-info.h"
#include "ns3/nr-rlc-am-header.h"
#include "ns3/nr-rlc-am.h"
#include "ns3/nr-rlc-header.h"
#include "ns3/nr-rlc-tag.h"
#include "ns3/nr-rlc-tm.h"
#include "ns3/nr-rlc-um.h"
#include "ns3/nr-rrc-header.h"
#include "ns3/nr-rrc-protocol-ideal.h"
#include "ns3/nr-rrc-protocol-real-gnb.h"
#include "ns3/nr-rrc-sap.h"
#include "ns3/nr-ue-mac.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/point-to-point-module.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/test.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/wait.h>
#include <unistd.h>
#define NR_NTN_CHO_TEST_HAS_FORK 1
#endif

using namespace ns3;

namespace
{

/**
 * @ingroup tests
 * @brief Convert geographic (lat [deg], lon [deg], alt [m]) to ECEF Cartesian coordinates [m].
 *
 * @param latDeg Geodetic latitude in degrees.
 * @param lonDeg Geodetic longitude in degrees.
 * @param altM Altitude above WGS84 ellipsoid in meters.
 * @return ECEF position vector [m].
 */
Vector
GeoToEcef(double latDeg, double lonDeg, double altM = 0.0)
{
    Ptr<GeocentricConstantPositionMobilityModel> tmp =
        CreateObject<GeocentricConstantPositionMobilityModel>();
    tmp->SetGeographicPosition(Vector(latDeg, lonDeg, altM));
    return tmp->GetGeocentricPosition();
}

/**
 * @ingroup tests
 * @brief Forwarding proxy on NrGnbRrcSapUser to inspect Uu RRC Reconfiguration traffic
 *        and optionally block source-gNB Uu reconfigurations after CHO delivery.
 *
 * Used to verify 3GPP TS 38.300 Sec. 9.2.3.4 / TS 38.331 Sec. 5.3.5.13 CHO decoupling:
 * once conditionalReconfiguration (haveMobilityControlInfo == false) is delivered to the UE,
 * severing all subsequent Uu RRC Reconfigurations from the source gNB proves the UE evaluates
 * condExecutionCond and executes the stored condRRCReconfig autonomously.
 */
class SpyGnbRrcSapUser : public NrGnbRrcSapUser
{
  public:
    /**
     * @brief Attach this spy in front of the gNB RRC's active NrGnbRrcSapUser.
     *
     * @param gnbRrc Source gNB RRC instance to observe.
     */
    void Attach(Ptr<NrGnbRrc> gnbRrc)
    {
        Detach();
        if (gnbRrc)
        {
            m_gnbRrc = gnbRrc;
            m_inner = gnbRrc->GetNrGnbRrcSapUser();
            gnbRrc->SetNrGnbRrcSapUser(this);
        }
    }

    /**
     * @brief Restore the original NrGnbRrcSapUser before simulator disposal.
     */
    void Detach()
    {
        if (m_gnbRrc && m_inner)
        {
            m_gnbRrc->SetNrGnbRrcSapUser(m_inner);
        }
        m_gnbRrc = nullptr;
        m_inner = nullptr;
    }

    void SetupUe(uint16_t rnti, SetupUeParameters params) override
    {
        ++setupUeCount;
        m_inner->SetupUe(rnti, params);
    }

    void RemoveUe(uint16_t rnti) override
    {
        m_inner->RemoveUe(rnti);
    }

    void SendSystemInformation(uint16_t cellId, SystemInformation msg) override
    {
        m_inner->SendSystemInformation(cellId, msg);
    }

    void SendRrcConnectionSetup(uint16_t rnti, RrcConnectionSetup msg) override
    {
        ++connSetupCount;
        ++connSetupCountByRnti[rnti];
        lastConnSetupDrbCount =
            static_cast<uint32_t>(msg.radioResourceConfigDedicated.drbToAddModList.size());
        if (onConnSetup)
        {
            onConnSetup(rnti, msg);
        }
        m_inner->SendRrcConnectionSetup(rnti, msg);
    }

    void SendRrcConnectionReconfiguration(uint16_t rnti, RrcConnectionReconfiguration msg) override
    {
        if (msg.haveMobilityControlInfo)
        {
            ++reactiveHoCmdCount;
        }
        else
        {
            ++nonHoReconfigCount;
            ++nonHoReconfigCountByRnti[rnti];
            lastNonHoReconfigTime = Simulator::Now();
        }
        if (dropAllReconfigs)
        {
            ++droppedReconfigCount;
            return;
        }
        m_inner->SendRrcConnectionReconfiguration(rnti, msg);
    }

    void SendRrcConnectionReestablishment(uint16_t rnti, RrcConnectionReestablishment msg) override
    {
        m_inner->SendRrcConnectionReestablishment(rnti, msg);
    }

    void SendRrcConnectionReestablishmentReject(uint16_t rnti,
                                                RrcConnectionReestablishmentReject msg) override
    {
        m_inner->SendRrcConnectionReestablishmentReject(rnti, msg);
    }

    void SendRrcConnectionRelease(uint16_t rnti, RrcConnectionRelease msg) override
    {
        m_inner->SendRrcConnectionRelease(rnti, msg);
    }

    void SendRrcConnectionReject(uint16_t rnti, RrcConnectionReject msg) override
    {
        ++connRejectCount;
        ++connRejectCountByRnti[rnti];
        m_inner->SendRrcConnectionReject(rnti, msg);
    }

    Ptr<Packet> EncodeHandoverPreparationInformation(HandoverPreparationInfo msg) override
    {
        return m_inner->EncodeHandoverPreparationInformation(msg);
    }

    HandoverPreparationInfo DecodeHandoverPreparationInformation(Ptr<Packet> p) override
    {
        return m_inner->DecodeHandoverPreparationInformation(p);
    }

    Ptr<Packet> EncodeHandoverCommand(RrcConnectionReconfiguration msg) override
    {
        return m_inner->EncodeHandoverCommand(msg);
    }

    RrcConnectionReconfiguration DecodeHandoverCommand(Ptr<Packet> p) override
    {
        return m_inner->DecodeHandoverCommand(p);
    }

    bool dropAllReconfigs{false};     ///< Drop Uu RRC Reconfig from source gNB when true
    uint32_t nonHoReconfigCount{0};   ///< Count of RRC Reconfigs with haveMobilityControlInfo=false
    uint32_t reactiveHoCmdCount{0};   ///< Count of RRC Reconfigs with haveMobilityControlInfo=true
    uint32_t droppedReconfigCount{0}; ///< Count of dropped source RRC Reconfigs after cut
    Time lastNonHoReconfigTime{Seconds(0)}; ///< Timestamp of latest non-HO RRC Reconfig
    std::map<uint16_t, uint32_t>
        nonHoReconfigCountByRnti;     ///< Count of non-HO RRC Reconfigs per source RNTI
    uint32_t setupUeCount{0};         ///< Count of SetupUe calls from gNB RRC
    uint32_t connSetupCount{0};       ///< Count of SendRrcConnectionSetup calls
    uint32_t lastConnSetupDrbCount{0}; ///< drbToAddModList size in latest SendRrcConnectionSetup
    uint32_t connRejectCount{0};      ///< Count of SendRrcConnectionReject calls
    std::map<uint16_t, uint32_t>
        connSetupCountByRnti; ///< Count of SendRrcConnectionSetup per RNTI
    std::map<uint16_t, uint32_t>
        connRejectCountByRnti; ///< Count of SendRrcConnectionReject per RNTI
    std::function<void(uint16_t, const RrcConnectionSetup&)>
        onConnSetup; ///< Optional hook invoked on SendRrcConnectionSetup

  private:
    Ptr<NrGnbRrc> m_gnbRrc;             ///< Observed source gNB RRC
    NrGnbRrcSapUser* m_inner{nullptr};  ///< Original underlying RRC SAP user
};

/**
 * @ingroup tests
 * @brief RAII guard ensuring SpyGnbRrcSapUser detachment and Simulator::Destroy() run
 *        before stack-allocated trace targets unwind on any assertion failure.
 */
struct NtnChoSimCleanupGuard
{
    /**
     * @brief Construct cleanup guard with optional RRC spy to detach first.
     *
     * @param spyPtr Optional SpyGnbRrcSapUser to detach prior to Simulator::Destroy().
     */
    explicit NtnChoSimCleanupGuard(SpyGnbRrcSapUser* spyPtr = nullptr)
        : spy(spyPtr)
    {
    }

    /**
     * @brief Detach spy and destroy ns-3 simulator state.
     */
    ~NtnChoSimCleanupGuard()
    {
        if (spy)
        {
            spy->Detach();
        }
        Simulator::Destroy();
    }

    SpyGnbRrcSapUser* spy{nullptr}; ///< Optional RRC spy to detach before destroy
};

/**
 * @ingroup tests
 * @brief Bundle of installed NTN CHO multi-satellite scenario nodes and devices.
 */
struct NtnChoScenario
{
    NodeContainer satNodes;                  ///< Satellite gNB nodes
    NodeContainer ueNodes;                   ///< Ground UE node container (1 UE)
    NetDeviceContainer gnbDevs;              ///< Installed gNB net devices
    NetDeviceContainer ueDevs;               ///< Installed UE net devices
    Ptr<NrHelper> nrHelper;                  ///< NR helper instance
    Ptr<NrPointToPointEpcHelper> epcHelper;  ///< EPC helper instance
    Ptr<IdealBeamformingHelper> bfHelper;    ///< Ideal beamforming helper
    Ptr<GeocentricEcefMobilityModel> ueMob;  ///< Ground UE mobility model
    Ptr<NrUeNetDevice> ueDev;                ///< Ground UE net device
    Ptr<NrNtnTimingAdvance> ueTa;            ///< UE NTN timing advance manager
    Ptr<NrNtnChoAlgorithm> srcChoAlg;        ///< Source gNB CHO algorithm instance
    std::vector<uint16_t> cellIds;                         ///< Cell ID per satellite index
    std::vector<Ptr<GeocentricEcefMobilityModel>> satMobs; ///< Satellite ECEF mobility models
    std::vector<Ptr<GeocentricEcefMobilityModel>> ueMobs;  ///< Ground UE ECEF mobility models
    std::vector<Ptr<NrNtnTimingAdvance>> ueTas;            ///< Per-UE NTN timing advance managers
};

/**
 * @ingroup tests
 * @brief Build a deterministic multi-satellite, multi-UE NTN scenario configured with
 *        NrNtnChoAlgorithm and configurable RACH parameters.
 *
 * @param satGeoPositions Geographic positions (lat [deg], lon [deg], alt [m]) for each satellite.
 * @param ueGeoPositions Initial geographic positions (lat [deg], lon [deg], alt [m]) for each UE.
 * @param ueAttachSatIndices Serving satellite index for initial attachment of each UE.
 * @param triggerModeName 3GPP TriggerMode enum string ("CondEventT1", "CondEventD1", "HybridA3Ntn").
 * @param isotropic1x1 If true, use 1x1 isotropic arrays so equidistant cells have zero angular bias.
 * @param measFilterPeriod UE PHY L1 measurement report interval.
 * @param numberOfRaPreambles Number of contention-based RACH preambles (NC-RACH pool is 64 - N).
 * @param preambleTransMax Maximum number of RACH preamble transmissions before failure.
 * @param raResponseWindowSize Random access response window size in slots.
 * @param useIdealRrc If true, use ideal RRC protocol; if false, use real RRC protocol.
 * @return Populated NtnChoScenario with UEs attached to their assigned satellites and full X2 mesh.
 */
NtnChoScenario
BuildNtnChoMultiUeScenario(const std::vector<Vector>& satGeoPositions,
                           const std::vector<Vector>& ueGeoPositions,
                           const std::vector<uint32_t>& ueAttachSatIndices,
                           const std::string& triggerModeName,
                           bool isotropic1x1 = false,
                           Time measFilterPeriod = MilliSeconds(200),
                           uint8_t numberOfRaPreambles = 52,
                           uint8_t preambleTransMax = 50,
                           uint8_t raResponseWindowSize = 40,
                           bool useIdealRrc = true)
{
    Config::Reset();
    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);
    Config::SetDefault("ns3::NrUePhy::UeMeasurementsFilterPeriod", TimeValue(measFilterPeriod));
    Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(Seconds(5)));
    Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                       TimeValue(MilliSeconds(300)));
    Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                       TimeValue(MilliSeconds(400)));
    Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(MilliSeconds(500)));
    Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset", TimeValue(MilliSeconds(300)));

    NtnChoScenario s;
    s.satNodes.Create(satGeoPositions.size());
    for (uint32_t i = 0; i < satGeoPositions.size(); ++i)
    {
        Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
        mob->SetGeographicPosition(satGeoPositions[i]);
        s.satNodes.Get(i)->AggregateObject(mob);
        s.satMobs.push_back(mob);
    }

    s.ueNodes.Create(ueGeoPositions.size());
    for (uint32_t u = 0; u < ueGeoPositions.size(); ++u)
    {
        Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
        mob->SetGeographicPosition(ueGeoPositions[u]);
        s.ueNodes.Get(u)->AggregateObject(mob);
        s.ueMobs.push_back(mob);
    }
    s.ueMob = s.ueMobs[0];

    CcBwpCreator ccBwpCreator;
    OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
        CcBwpCreator::SimpleOperationBandConf(2.17e9, 10e6, 1));
    OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
        CcBwpCreator::SimpleOperationBandConf(1.98e9, 10e6, 1));
    Ptr<ConstantSpeedPropagationDelayModel> delayModel =
        CreateObject<ConstantSpeedPropagationDelayModel>();
    Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
    chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
    chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
    chHelper->SetPropagationDelayModel(delayModel);
    const uint8_t chFlags = isotropic1x1
                                ? NrChannelHelper::INIT_PROPAGATION
                                : (NrChannelHelper::INIT_PROPAGATION | NrChannelHelper::INIT_FADING);
    chHelper->AssignChannelsToBands({bandDl, bandUl}, chFlags);
    auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

    s.epcHelper = CreateObject<NrPointToPointEpcHelper>();
    s.bfHelper = CreateObject<IdealBeamformingHelper>();
    s.bfHelper->SetAttribute("BeamformingMethod",
                             TypeIdValue(DirectPathBeamforming::GetTypeId()));

    s.nrHelper = CreateObject<NrHelper>();
    s.nrHelper->SetEpcHelper(s.epcHelper);
    s.nrHelper->SetBeamformingHelper(s.bfHelper);
    s.nrHelper->SetAttribute("UseIdealRrc", BooleanValue(useIdealRrc));
    s.nrHelper->SetGnbMacAttribute("NumberOfRaPreambles", UintegerValue(numberOfRaPreambles));
    s.nrHelper->SetGnbMacAttribute("PreambleTransMax", UintegerValue(preambleTransMax));
    s.nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(raResponseWindowSize));
    s.nrHelper->SetHandoverAlgorithmType("ns3::NrNtnChoAlgorithm");
    s.nrHelper->SetHandoverAlgorithmAttribute("TriggerMode", StringValue(triggerModeName));

    s.nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
    s.nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
    if (isotropic1x1)
    {
        s.nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(1));
        s.nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(1));
        s.nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(55.0))));
        s.nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(1));
        s.nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(1));
        s.nrHelper->SetUeAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(40.0))));
    }
    else
    {
        s.nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
        s.nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
        s.nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));
        s.nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        s.nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        s.nrHelper->SetUeAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));
    }

    s.gnbDevs = s.nrHelper->InstallGnbDevice(s.satNodes, allBwps);
    s.ueDevs = s.nrHelper->InstallUeDevice(s.ueNodes, allBwps);
    for (uint32_t g = 0; g < s.gnbDevs.GetN(); ++g)
    {
        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(g));
        gnb->GetPhy(0)->SetAttribute("Numerology", UintegerValue(0));
        gnb->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnb->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(12));
        gnb->GetPhy(1)->SetAttribute("Numerology", UintegerValue(0));
        gnb->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnb->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(12));
        gnb->GetPhy(1)->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                       TimeValue(MicroSeconds(50)));
    }
    s.nrHelper->AddX2Interface(s.satNodes);

    for (uint32_t u = 0; u < ueGeoPositions.size(); ++u)
    {
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(u));
        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(s.ueMobs[u]);
        ueTa->SetSatelliteMobility(s.satMobs[ueAttachSatIndices[u]]);
        ueTa->SetPropagationDelayModel(delayModel);
        ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);
        ueDev->GetPhy(1)->SetNtnTimingAdvance(ueTa);
        s.ueTas.push_back(ueTa);
    }
    s.ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));
    s.ueTa = s.ueTas[0];

    InternetStackHelper internet;
    internet.Install(s.ueNodes);
    s.epcHelper->AssignUeIpv4Address(s.ueDevs);
    for (uint32_t u = 0; u < ueGeoPositions.size(); ++u)
    {
        s.nrHelper->AttachToGnb(s.ueDevs.Get(u), s.gnbDevs.Get(ueAttachSatIndices[u]));
    }

    for (uint32_t i = 0; i < s.gnbDevs.GetN(); ++i)
    {
        s.cellIds.push_back(DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(i))->GetCellId());
    }

    PointerValue pv;
    s.gnbDevs.Get(0)->GetAttribute("NrHandoverAlgorithm", pv);
    s.srcChoAlg = pv.Get<NrNtnChoAlgorithm>();
    return s;
}

/**
 * @ingroup tests
 * @brief Build a deterministic multi-satellite NTN scenario configured with NrNtnChoAlgorithm.
 *
 * @param satGeoPositions Geographic positions (lat [deg], lon [deg], alt [m]) for each satellite.
 * @param ueGeoPos Initial geographic position (lat [deg], lon [deg], alt [m]) of the UE.
 * @param triggerModeName 3GPP TriggerMode enum string ("CondEventT1", "CondEventD1", "HybridA3Ntn").
 * @param isotropic1x1 If true, use 1x1 isotropic arrays so equidistant cells have zero angular bias.
 * @param measFilterPeriod UE PHY L1 measurement report interval.
 * @param numberOfRaPreambles Number of contention-based RACH preambles (NC-RACH pool is 64 - N).
 * @param preambleTransMax Maximum number of RACH preamble transmissions before failure.
 * @param raResponseWindowSize Random access response window size in slots.
 * @param useIdealRrc If true, use ideal RRC protocol; if false, use real RRC protocol.
 * @return Populated NtnChoScenario with UE attached to satellite 0 and X2 enabled between all sats.
 */
NtnChoScenario
BuildNtnChoScenario(const std::vector<Vector>& satGeoPositions,
                    const Vector& ueGeoPos,
                    const std::string& triggerModeName,
                    bool isotropic1x1 = false,
                    Time measFilterPeriod = MilliSeconds(200),
                    uint8_t numberOfRaPreambles = 52,
                    uint8_t preambleTransMax = 50,
                    uint8_t raResponseWindowSize = 40,
                    bool useIdealRrc = true)
{
    return BuildNtnChoMultiUeScenario(satGeoPositions,
                                      {ueGeoPos},
                                      {0},
                                      triggerModeName,
                                      isotropic1x1,
                                      measFilterPeriod,
                                      numberOfRaPreambles,
                                      preambleTransMax,
                                      raResponseWindowSize,
                                      useIdealRrc);
}

// -----------------------------------------------------------------------------
// Case 1: 3GPP TS 38.331 NTN CHO Attributes & Trigger Mode Conformance
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 NTN CHO trigger modes and mandatory parameters:
 *        - Non-standard COND_EVENT_ELEVATION ("Elevation") is rejected and not default;
 *        - CondEventT1 exposes T1Duration (duration-r17);
 *        - CondEventD1 exposes D1HysteresisLocationM (hysteresisLocation-r17) and
 *          D1TimeToTrigger (timeToTrigger).
 */
class NrNtnChoSpecConformanceTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoSpecConformanceTestCase()
        : TestCase("3GPP TS 38.331 NTN CHO trigger modes, T1Duration, and D1 hysteresis and TTT")
    {
    }

  private:
    void DoRun() override
    {
        NtnChoSimCleanupGuard cleanup;
        Config::Reset();

        Ptr<NrNtnChoAlgorithm> cho = CreateObject<NrNtnChoAlgorithm>();

        // 1. Non-standard COND_EVENT_ELEVATION must NOT be default or accepted (TS 38.331).
        StringValue defaultMode;
        const bool gotDefaultMode = cho->GetAttributeFailSafe("TriggerMode", defaultMode);
        NS_TEST_ASSERT_MSG_EQ(gotDefaultMode,
                              true,
                              "NrNtnChoAlgorithm must expose TriggerMode attribute");
        NS_TEST_EXPECT_MSG_NE(defaultMode.Get(),
                              "Elevation",
                              "Default TriggerMode must not be non-standard 'Elevation'");
        const bool defaultIsStandard = (defaultMode.Get() == "CondEventT1") ||
                                       (defaultMode.Get() == "CondEventD1") ||
                                       (defaultMode.Get() == "HybridA3Ntn");
        NS_TEST_EXPECT_MSG_EQ(defaultIsStandard,
                              true,
                              "Default TriggerMode must be a 3GPP-standardized NTN CHO mode "
                              "(got '"
                                  << defaultMode.Get() << "')");

        const bool elevAccepted = cho->SetAttributeFailSafe("TriggerMode", StringValue("Elevation"));
        NS_TEST_EXPECT_MSG_EQ(elevAccepted,
                              false,
                              "Non-standard COND_EVENT_ELEVATION ('Elevation') must be rejected");

        NS_TEST_EXPECT_MSG_EQ(cho->SetAttributeFailSafe("TriggerMode", StringValue("CondEventT1")),
                              true,
                              "TriggerMode='CondEventT1' must be accepted");
        NS_TEST_EXPECT_MSG_EQ(cho->SetAttributeFailSafe("TriggerMode", StringValue("CondEventD1")),
                              true,
                              "TriggerMode='CondEventD1' must be accepted");
        NS_TEST_EXPECT_MSG_EQ(cho->SetAttributeFailSafe("TriggerMode", StringValue("HybridA3Ntn")),
                              true,
                              "TriggerMode='HybridA3Ntn' must be accepted");

        // 2. CondEventT1 duration-r17 attribute (TS 38.331 Sec. 5.5.4.19).
        TimeValue t1Duration;
        const bool hasT1Duration = cho->GetAttributeFailSafe("T1Duration", t1Duration);
        NS_TEST_EXPECT_MSG_EQ(hasT1Duration,
                              true,
                              "NrNtnChoAlgorithm must expose T1Duration (TS 38.331 duration-r17)");
        if (hasT1Duration)
        {
            NS_TEST_EXPECT_MSG_GT(t1Duration.Get(),
                                  Seconds(0),
                                  "Default T1Duration must be strictly positive");
            NS_TEST_EXPECT_MSG_EQ(
                cho->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150))),
                true,
                "Setting T1Duration=150ms must succeed");
            TimeValue readBack;
            cho->GetAttributeFailSafe("T1Duration", readBack);
            NS_TEST_EXPECT_MSG_EQ(readBack.Get(),
                                  MilliSeconds(150),
                                  "T1Duration read-back must match configured value");
        }

        // 3. CondEventD1 hysteresisLocation-r17 and timeToTrigger (TS 38.331 Sec. 5.5.4.18).
        DoubleValue d1Hys;
        const bool hasD1Hys = cho->GetAttributeFailSafe("D1HysteresisLocationM", d1Hys);
        NS_TEST_EXPECT_MSG_EQ(hasD1Hys,
                              true,
                              "NrNtnChoAlgorithm must expose D1HysteresisLocationM "
                              "(TS 38.331 hysteresisLocation-r17)");
        if (hasD1Hys)
        {
            NS_TEST_EXPECT_MSG_EQ(
                cho->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0)),
                true,
                "Setting D1HysteresisLocationM=10000m must succeed");
            DoubleValue readBack;
            cho->GetAttributeFailSafe("D1HysteresisLocationM", readBack);
            NS_TEST_EXPECT_MSG_EQ_TOL(readBack.Get(),
                                      10000.0,
                                      1e-6,
                                      "D1HysteresisLocationM read-back must match");
        }

        TimeValue d1Ttt;
        const bool hasD1Ttt = cho->GetAttributeFailSafe("D1TimeToTrigger", d1Ttt);
        NS_TEST_EXPECT_MSG_EQ(hasD1Ttt,
                              true,
                              "NrNtnChoAlgorithm must expose D1TimeToTrigger "
                              "(TS 38.331 CondEventD1 timeToTrigger)");
        if (hasD1Ttt)
        {
            NS_TEST_EXPECT_MSG_EQ(
                cho->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(160))),
                true,
                "Setting D1TimeToTrigger=160ms must succeed");
            TimeValue readBack;
            cho->GetAttributeFailSafe("D1TimeToTrigger", readBack);
            NS_TEST_EXPECT_MSG_EQ(readBack.Get(),
                                  MilliSeconds(160),
                                  "D1TimeToTrigger read-back must match");
        }
    }
};

// -----------------------------------------------------------------------------
// Case 2: UE-Autonomous CondEventT1 CHO + duration-r17 Expiry + TA Retargeting
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.300 Sec. 9.2.3.4 / TS 38.331 Sec. 5.3.5.13 & 5.5.4.19:
 *        (A) Pre-preparation of target cell + conditionalReconfiguration delivery BEFORE
 *            t1-Threshold, followed by UE-autonomous execution inside [t1Threshold,
 *            t1Threshold + T1Duration] AFTER source Uu RRC DL is severed and WITHOUT calling
 *            RegisterUeMobility() on the gNB, plus NrNtnTimingAdvance retargeting;
 *        (B) CondEventT1 leaving condition (duration-r17 expiry): configuring T1 after
 *            t1Threshold + T1Duration must NOT trigger handover.
 */
class NrNtnChoUeAutonomousCondEventT1TestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoUeAutonomousCondEventT1TestCase()
        : TestCase("UE-autonomous CondEventT1 CHO with pre-prep, severed source link, and "
                   "duration-r17 expiry")
    {
    }

  private:
    void VerifyAutonomousT1Execution()
    {
        SpyGnbRrcSapUser spy;
        uint32_t hoStartCount = 0;
        Time hoStartTime = Seconds(0);
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint32_t targetUeCountAtPrep = 0;
        uint32_t nonHoReconfigsAtPrep = 0;
        uint32_t reactiveHoCmdsAtPrep = 0;
        uint16_t ueCellAtPrep = 0;
        NrUeRrc::State ueStateAtPrep = NrUeRrc::IDLE_START;
        bool srcHasUeAtPrep = false;
        NrUeManager::State srcUeStateAtPrep = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t hoStartBeforeT1 = 0;
        double oneWayAfterMs = 999.0;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t ueFinalCell = 0;
        bool t1DurationSetOk = false;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            // Sat 0 setting (~1200 km slant range), Sat 1 overhead (600 km slant range, ~2 ms)
            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> srcGnbRrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> tgtGnbRrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            spy.Attach(srcGnbRrc);

            // tServiceStop = 750ms, T1LeadTime = 200ms -> t1Threshold = 550ms
            // T1Duration = 150ms -> active window [550ms, 700ms]
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            t1DurationSetOk =
                s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(750);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);
            // Intentionally do NOT call RegisterUeMobility(): UE must evaluate CHO autonomously.

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, Time*> out, uint64_t, uint16_t, uint16_t, uint16_t) {
                        ++(*out.first);
                        *out.second = Simulator::Now();
                    },
                    std::make_pair(&hoStartCount, &hoStartTime)));

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            // Ensure CHO preparation starts once UE is connected (idempotent if triggered on attach)
            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // At t = 350ms (200ms BEFORE t1Threshold = 550ms): verify pre-preparation and sever
            // source Uu RRC Reconfiguration DL so reactive gNB HO is physically impossible.
            Simulator::Schedule(MilliSeconds(350), [&]() {
                targetUeCountAtPrep = tgtGnbRrc->GetUeMap().size();
                nonHoReconfigsAtPrep = spy.nonHoReconfigCount;
                reactiveHoCmdsAtPrep = spy.reactiveHoCmdCount;
                ueCellAtPrep = s.ueDev->GetRrc()->GetCellId();
                ueStateAtPrep = s.ueDev->GetRrc()->GetState();
                const uint16_t ueRnti = s.ueDev->GetRrc()->GetRnti();
                srcHasUeAtPrep = srcGnbRrc->HasUeManager(ueRnti);
                if (srcHasUeAtPrep)
                {
                    srcUeStateAtPrep = srcGnbRrc->GetUeManager(ueRnti)->GetState();
                }
                spy.dropAllReconfigs = true;
            });

            // At t = 500ms (50ms BEFORE t1Threshold = 550ms): must not trigger early.
            Simulator::Schedule(MilliSeconds(500), [&]() { hoStartBeforeT1 = hoStartCount; });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            oneWayAfterMs = s.ueTa->GetTrueOneWayDelay().GetMilliSeconds();
        }

        NS_TEST_EXPECT_MSG_EQ(t1DurationSetOk,
                              true,
                              "T1Duration attribute must exist on NrNtnChoAlgorithm");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(targetUeCountAtPrep,
                              1u,
                              "Target gNB must be pre-prepared over X2 BEFORE t1Threshold");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(nonHoReconfigsAtPrep,
                              2u,
                              "Source gNB must deliver conditionalReconfiguration "
                              "(haveMobilityControlInfo=false) after attach and BEFORE t1Threshold");
        NS_TEST_EXPECT_MSG_EQ(reactiveHoCmdsAtPrep,
                              0u,
                              "Source gNB must not send reactive HO command during CHO prep");
        NS_TEST_EXPECT_MSG_EQ(ueCellAtPrep,
                              cell0,
                              "UE must remain on serving cell0 prior to t1Threshold");
        NS_TEST_EXPECT_MSG_EQ(ueStateAtPrep,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must remain CONNECTED_NORMALLY after receiving CHO config");
        NS_TEST_EXPECT_MSG_EQ(srcHasUeAtPrep,
                              true,
                              "Source gNB must retain UE context after CHO preparation");
        NS_TEST_EXPECT_MSG_EQ(srcUeStateAtPrep,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Source gNB must keep UE in CONNECTED_NORMALLY (not "
                              "HANDOVER_LEAVING) after CHO preparation");
        NS_TEST_EXPECT_MSG_EQ(hoStartBeforeT1,
                              0u,
                              "UE must not execute CondEventT1 before t1Threshold (550ms)");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must autonomously execute stored CondEventT1 CHO despite "
                              "severed source RRC DL");
        if (hoStartCount > 0)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(hoStartTime,
                                  MilliSeconds(550),
                                  "CondEventT1 execution must not occur before t1Threshold");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(hoStartTime,
                                  MilliSeconds(700),
                                  "CondEventT1 execution must occur within [t1Threshold, "
                                  "t1Threshold + T1Duration]");
        }
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "UE-autonomous CondEventT1 CHO must complete 1 handover");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell1, "UE must complete CHO to target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, "UE serving cellId must be target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(spy.reactiveHoCmdCount,
                              0u,
                              "Source gNB must never send reactive HO command "
                              "(haveMobilityControlInfo=true) for CHO");
        NS_TEST_EXPECT_MSG_LT(oneWayAfterMs,
                              3.0,
                              "NrNtnTimingAdvance must retarget to overhead Sat 1 (~2 ms delay)");
    }

    void VerifyExpiredT1DurationDoesNotTrigger()
    {
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t cell0 = 0;
        uint16_t ueFinalCell = 0;
        bool t1DurationSetOk = false;

        {
            NtnChoSimCleanupGuard cleanup;

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");
            cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];

            // tServiceStop = 200ms, T1LeadTime = 100ms, T1Duration = 100ms
            // -> t1Threshold = 100ms, leaving condition Mt > 200ms.
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(100)));
            t1DurationSetOk =
                s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(100)));

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &hoEndOkCount));

            // Configure CHO at t = 300ms (strictly AFTER t1Threshold + T1Duration = 200ms).
            Simulator::Schedule(MilliSeconds(300), [&, cell1]() {
                NrNtnChoAlgorithm::CellNtnContext servCtx;
                servCtx.cellId = cell0;
                servCtx.satMob = s.satMobs[0];
                servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
                servCtx.tServiceStop = MilliSeconds(200);
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neighCtx;
                neighCtx.cellId = cell1;
                neighCtx.satMob = s.satMobs[1];
                neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
                neighCtx.tServiceStop = Seconds(5.0);
                s.srcChoAlg->RegisterNeighborCell(neighCtx);
                s.srcChoAlg->EvaluateAllUes();
            });

            Simulator::Stop(MilliSeconds(650));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
        }

        NS_TEST_EXPECT_MSG_EQ(t1DurationSetOk,
                              true,
                              "T1Duration attribute must exist on NrNtnChoAlgorithm");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              0u,
                              "CondEventT1 must NOT trigger once now > t1Threshold + T1Duration "
                              "(TS 38.331 Sec. 5.5.4.19 leaving condition T1-2)");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              0u,
                              "Expired CondEventT1 window must not execute handover");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell,
                              cell0,
                              "UE must remain on serving cell0 when T1 duration has expired");
    }

    void DoRun() override
    {
        VerifyAutonomousT1Execution();
        VerifyExpiredT1DurationDoesNotTrigger();
    }
};

// -----------------------------------------------------------------------------
// Case 3: UE-Autonomous CondEventD1 with hysteresisLocation, TTT, and Leaving
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 Sec. 5.5.4.18 CondEventD1 at the UE:
 *        - Serving-side hysteresisLocation deadband (Thresh1 < Ml1 < Thresh1 + Hys) blocks entry;
 *        - Target-side hysteresisLocation deadband (Thresh2 - Hys < Ml2 < Thresh2) blocks entry;
 *        - timeToTrigger (160ms) prevents immediate trigger on entering D1-1 & D1-2;
 *        - Leaving condition D1-3 (Ml1 + Hys < Thresh1) cancels pending TTT;
 *        - Leaving condition D1-4 (Ml2 - Hys > Thresh2) cancels pending TTT and resets timer;
 *        - Sustained entry >= 160ms executes UE-autonomous CHO with severed source RRC DL and
 *          zero RegisterUeMobility() calls.
 */
class NrNtnChoUeAutonomousCondEventD1TestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoUeAutonomousCondEventD1TestCase()
        : TestCase("UE-autonomous CondEventD1 CHO with hysteresisLocation, TTT, and D1-3 D1-4 "
                   "leaving")
    {
    }

  private:
    void DoRun() override
    {
        constexpr double kThresh1M = 200000.0; // Serving reference threshold (200 km)
        constexpr double kThresh2M = 150000.0; // Target reference threshold (150 km)
        constexpr double kHysM = 10000.0;      // Location hysteresis (10 km)
        const Time kTtt = MilliSeconds(160);   // Standard 3GPP timeToTrigger (160 ms)

        const Vector ref0Geo(0.0, 0.0, 0.0);
        const Vector ref1Geo(0.0, 2.6, 0.0);
        const Vector posHomeGeo(0.0, 0.5, 0.0);
        const Vector posDeadbandServGeo(0.0, 1.84, 0.0);
        const Vector posDeadbandTargetGeo(1.30, 2.60, 0.0);
        const Vector posEnterGeo(0.0, 2.10, 0.0);
        const Vector posLeaveD13Geo(0.0, 1.50, 0.0);
        const Vector posLeaveD14Geo(1.55, 2.60, 0.0);

        // Self-check analytical ECEF distances against D1-1..D1-4 inequalities.
        const Vector ref0Ecef = GeoToEcef(ref0Geo.x, ref0Geo.y, ref0Geo.z);
        const Vector ref1Ecef = GeoToEcef(ref1Geo.x, ref1Geo.y, ref1Geo.z);
        auto checkDist = [&](const Vector& geo) {
            const Vector ecef = GeoToEcef(geo.x, geo.y, geo.z);
            return std::make_pair(CalculateDistance(ecef, ref0Ecef),
                                  CalculateDistance(ecef, ref1Ecef));
        };
        {
            const auto [ds, dt] = checkDist(posDeadbandServGeo);
            NS_TEST_ASSERT_MSG_GT(ds, kThresh1M, "Deadband-serv must exceed raw Thresh1");
            NS_TEST_ASSERT_MSG_LT(ds,
                                  kThresh1M + kHysM,
                                  "Deadband-serv must be inside [Thresh1, Thresh1 + Hys]");
            NS_TEST_ASSERT_MSG_LT(dt, kThresh2M - kHysM, "Deadband-serv must satisfy D1-2");
        }
        {
            const auto [ds, dt] = checkDist(posDeadbandTargetGeo);
            NS_TEST_ASSERT_MSG_GT(ds, kThresh1M + kHysM, "Deadband-target must satisfy D1-1");
            NS_TEST_ASSERT_MSG_LT(dt, kThresh2M, "Deadband-target must be below raw Thresh2");
            NS_TEST_ASSERT_MSG_GT(dt,
                                  kThresh2M - kHysM,
                                  "Deadband-target must be inside [Thresh2 - Hys, Thresh2]");
        }
        {
            const auto [ds, dt] = checkDist(posEnterGeo);
            NS_TEST_ASSERT_MSG_GT(ds, kThresh1M + kHysM, "Enter pos must satisfy D1-1");
            NS_TEST_ASSERT_MSG_LT(dt, kThresh2M - kHysM, "Enter pos must satisfy D1-2");
        }
        {
            const auto [ds, dt] = checkDist(posLeaveD13Geo);
            NS_TEST_ASSERT_MSG_LT(ds, kThresh1M - kHysM, "Leave-D1-3 pos must satisfy D1-3");
            NS_TEST_ASSERT_MSG_LT(dt, kThresh2M - kHysM, "Leave-D1-3 pos keeps D1-2 satisfied");
        }
        {
            const auto [ds, dt] = checkDist(posLeaveD14Geo);
            NS_TEST_ASSERT_MSG_GT(ds, kThresh1M + kHysM, "Leave-D1-4 pos keeps D1-1 satisfied");
            NS_TEST_ASSERT_MSG_GT(dt, kThresh2M + kHysM, "Leave-D1-4 pos must satisfy D1-4");
        }

        SpyGnbRrcSapUser spy;
        uint32_t hoStartCount = 0;
        Time hoStartTime = Seconds(0);
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint32_t targetUeCountAtPrep = 0;
        uint32_t nonHoReconfigsAtPrep = 0;
        uint32_t hoAfterDeadbandServ = 0;
        uint32_t hoAfterDeadbandTarget = 0;
        uint32_t hoDuringFirstTtt = 0;
        uint32_t hoAfterLeaveD13 = 0;
        uint32_t hoDuringSecondTtt = 0;
        uint32_t hoAfterLeaveD14 = 0;
        uint32_t hoDuringFinalTtt = 0;
        uint16_t cell1 = 0;
        uint16_t ueFinalCell = 0;
        bool hysSetOk = false;
        bool tttSetOk = false;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, 0.0, 600000.0), Vector(0.0, 2.6, 600000.0)},
                posHomeGeo,
                "CondEventD1");
            const uint16_t cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> srcGnbRrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> tgtGnbRrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            spy.Attach(srcGnbRrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(kThresh1M));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(kThresh2M));
            hysSetOk =
                s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(kHysM));
            tttSetOk = s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(kTtt));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = ref0Ecef;
            servCtx.tServiceStop = Seconds(0);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = ref1Ecef;
            neighCtx.tServiceStop = Seconds(0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, Time*> out, uint64_t, uint16_t, uint16_t, uint16_t) {
                        ++(*out.first);
                        *out.second = Simulator::Now();
                    },
                    std::make_pair(&hoStartCount, &hoStartTime)));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // t = 300ms: verify pre-preparation and sever source Uu RRC Reconfiguration DL.
            Simulator::Schedule(MilliSeconds(300), [&]() {
                targetUeCountAtPrep = tgtGnbRrc->GetUeMap().size();
                nonHoReconfigsAtPrep = spy.nonHoReconfigCount;
                spy.dropAllReconfigs = true;
            });

            // Phase A [320ms..560ms]: serving-side hysteresis deadband (240ms > 160ms TTT).
            Simulator::Schedule(MilliSeconds(320),
                                [mob = s.ueMob, posDeadbandServGeo]() {
                                    mob->SetGeographicPosition(posDeadbandServGeo);
                                });
            Simulator::Schedule(MilliSeconds(555), [&]() { hoAfterDeadbandServ = hoStartCount; });

            // Phase B [560ms..800ms]: target-side hysteresis deadband (240ms > 160ms TTT).
            Simulator::Schedule(MilliSeconds(560),
                                [mob = s.ueMob, posDeadbandTargetGeo]() {
                                    mob->SetGeographicPosition(posDeadbandTargetGeo);
                                });
            Simulator::Schedule(MilliSeconds(795), [&]() { hoAfterDeadbandTarget = hoStartCount; });

            // Phase C [800ms..1080ms]: enter D1 for 70ms (< 160ms TTT), then leave via D1-3.
            Simulator::Schedule(MilliSeconds(800), [mob = s.ueMob, posEnterGeo]() {
                mob->SetGeographicPosition(posEnterGeo);
            });
            Simulator::Schedule(MilliSeconds(865), [&]() { hoDuringFirstTtt = hoStartCount; });
            Simulator::Schedule(MilliSeconds(870), [mob = s.ueMob, posLeaveD13Geo]() {
                mob->SetGeographicPosition(posLeaveD13Geo);
            });
            Simulator::Schedule(MilliSeconds(1075), [&]() { hoAfterLeaveD13 = hoStartCount; });

            // Phase D [1080ms..1360ms]: re-enter D1 for 70ms (< 160ms TTT), then leave via D1-4.
            Simulator::Schedule(MilliSeconds(1080), [mob = s.ueMob, posEnterGeo]() {
                mob->SetGeographicPosition(posEnterGeo);
            });
            Simulator::Schedule(MilliSeconds(1145), [&]() { hoDuringSecondTtt = hoStartCount; });
            Simulator::Schedule(MilliSeconds(1150), [mob = s.ueMob, posLeaveD14Geo]() {
                mob->SetGeographicPosition(posLeaveD14Geo);
            });
            Simulator::Schedule(MilliSeconds(1355), [&]() { hoAfterLeaveD14 = hoStartCount; });

            // Phase E [1360ms..1850ms]: enter D1 and sustain continuously > 160ms TTT -> trigger
            // at >= 1520ms.
            Simulator::Schedule(MilliSeconds(1360), [mob = s.ueMob, posEnterGeo]() {
                mob->SetGeographicPosition(posEnterGeo);
            });
            Simulator::Schedule(MilliSeconds(1480), [&]() { hoDuringFinalTtt = hoStartCount; });

            Simulator::Stop(MilliSeconds(1850));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
        }

        NS_TEST_EXPECT_MSG_EQ(hysSetOk,
                              true,
                              "D1HysteresisLocationM attribute must exist on NrNtnChoAlgorithm");
        NS_TEST_EXPECT_MSG_EQ(tttSetOk,
                              true,
                              "D1TimeToTrigger attribute must exist on NrNtnChoAlgorithm");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(targetUeCountAtPrep,
                              1u,
                              "Target gNB must be pre-prepared before CondEventD1 triggers");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(nonHoReconfigsAtPrep,
                              2u,
                              "Source gNB must deliver conditionalReconfiguration before D1");
        NS_TEST_EXPECT_MSG_EQ(hoAfterDeadbandServ,
                              0u,
                              "Serving-side hysteresisLocation deadband must not trigger D1");
        NS_TEST_EXPECT_MSG_EQ(hoAfterDeadbandTarget,
                              0u,
                              "Target-side hysteresisLocation deadband must not trigger D1");
        NS_TEST_EXPECT_MSG_EQ(hoDuringFirstTtt,
                              0u,
                              "CondEventD1 must not trigger before D1TimeToTrigger elapses");
        NS_TEST_EXPECT_MSG_EQ(hoAfterLeaveD13,
                              0u,
                              "Leaving condition D1-3 (Ml1 + Hys < Thresh1) must cancel TTT");
        NS_TEST_EXPECT_MSG_EQ(hoDuringSecondTtt,
                              0u,
                              "Re-entering D1 must restart TTT from zero (no stale carryover)");
        NS_TEST_EXPECT_MSG_EQ(hoAfterLeaveD14,
                              0u,
                              "Leaving condition D1-4 (Ml2 - Hys > Thresh2) must cancel TTT");
        NS_TEST_EXPECT_MSG_EQ(hoDuringFinalTtt,
                              0u,
                              "Final D1 entry must hold for full 160ms TTT before executing");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must autonomously execute CondEventD1 CHO after sustained TTT");
        if (hoStartCount > 0)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(hoStartTime,
                                  MilliSeconds(1520),
                                  "CondEventD1 execution must occur at or after 1360ms + 160ms TTT");
        }
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "UE-autonomous CondEventD1 CHO must complete 1 handover");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell1, "UE must complete D1 CHO to target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, "UE serving cellId must be target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(spy.reactiveHoCmdCount,
                              0u,
                              "Source gNB must not send reactive HO command for D1 CHO");
    }
};

// -----------------------------------------------------------------------------
// Case 4: HYBRID_A3_NTN AND-Logic and m_a3HysteresisDb Enforcement
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 Sec. 5.3.5.13.4 dual-condition AND-logic and Sec. 5.5.4.4
 *        A3 hysteresis in HYBRID_A3_NTN mode:
 *        (A) A3 RSRP margin (+4.5 dB > 3.0 dB hys) WITHOUT NTN condition -> NO handover;
 *        (B) NTN condition (both D1 and T1 met) WITHOUT A3 (-4.0 dB) -> NO handover;
 *        (C) NTN condition met + positive RSRP margin (+1.5 dB <= 3.0 dB hys) -> NO handover;
 *        (D) BOTH NTN condition met AND A3 margin (+4.5 dB > 3.0 dB hys) with severed source
 *            RRC DL -> UE autonomously executes CHO to target cell.
 */
class NrNtnChoHybridA3NtnAndLogicTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoHybridA3NtnAndLogicTestCase()
        : TestCase("HYBRID_A3_NTN enforces A3HysteresisDb and 3GPP AND-logic (not OR-logic)")
    {
    }

  private:
    struct HybridRunResult
    {
        uint32_t hoStartCount{0};       ///< UE HandoverStart count
        uint32_t hoEndOkCount{0};       ///< UE HandoverEndOk count
        uint16_t cell0{0};              ///< Serving cell ID
        uint16_t cell1{0};              ///< Target cell ID
        uint16_t finalCellId{0};        ///< Final UE serving cell ID
        uint32_t targetUeCountAtPrep{0}; ///< Target gNB prepared UE count at prep check
        uint32_t nonHoReconfigsAtPrep{0}; ///< Non-HO RRC Reconfigs before cut
        uint32_t reactiveHoCmdCount{0}; ///< Source reactive HO command count
        double lastRsrp0Dbm{std::numeric_limits<double>::quiet_NaN()}; ///< Latest UE L1 RSRP cell0
        double lastRsrp1Dbm{std::numeric_limits<double>::quiet_NaN()}; ///< Latest UE L1 RSRP cell1
    };

    /**
     * @brief Execute one deterministic symmetric 2-satellite HYBRID_A3_NTN scenario.
     *
     * @param ntnConditionsMet If true, both D1 and T1 conditions are satisfied after t=450ms.
     * @param sat0TxPowerDbm Serving satellite TX power [dBm].
     * @param sat1InitialTxPowerDbm Target satellite TX power [dBm] during attach/prep.
     * @param sat1StepTxPowerDbm Target satellite TX power [dBm] applied at t=450ms.
     * @param severSourceAfterPrep If true, block source Uu RRC Reconfigs at t=350ms.
     * @param injectSubHysteresisMeasReport If true, inject a +2 dB (<= 3.0 dB hysteresis)
     *        MeasResults report at t=600ms to test DoReportUeMeas hysteresis enforcement.
     * @return Captured handover and RSRP measurement results.
     */
    HybridRunResult RunHybridCase(bool ntnConditionsMet,
                                  double sat0TxPowerDbm,
                                  double sat1InitialTxPowerDbm,
                                  double sat1StepTxPowerDbm,
                                  bool severSourceAfterPrep,
                                  bool injectSubHysteresisMeasReport = false)
    {
        HybridRunResult res;
        SpyGnbRrcSapUser spy;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            // Equidistant satellites at lon = -1 deg and +1 deg, UE at lon = 0 deg with 1x1
            // isotropic arrays -> RSRP(cell1) - RSRP(cell0) == TxPower(sat1) - TxPower(sat0).
            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -1.0, 600000.0), Vector(0.0, 1.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "HybridA3Ntn",
                true,
                MilliSeconds(50));
            res.cell0 = s.cellIds[0];
            res.cell1 = s.cellIds[1];

            Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            gnb0->GetPhy(0)->SetTxPower(sat0TxPowerDbm);
            gnb1->GetPhy(0)->SetTxPower(sat1InitialTxPowerDbm);

            Ptr<NrGnbRrc> srcGnbRrc = gnb0->GetRrc();
            Ptr<NrGnbRrc> tgtGnbRrc = gnb1->GetRrc();
            spy.Attach(srcGnbRrc);

            s.srcChoAlg->SetAttribute("A3HysteresisDb", DoubleValue(3.0));
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(500)));
            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = res.cell0;
            servCtx.satMob = s.satMobs[0];
            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = res.cell1;
            neighCtx.satMob = s.satMobs[1];

            if (ntnConditionsMet)
            {
                // UE at lon=0 -> dServ (~278 km) > 210 km, dTarget (~22 km) < 140 km (D1 true);
                // tServiceStop = 650ms, lead = 200ms, dur = 500ms -> T1 window [450ms, 950ms].
                servCtx.referenceLocationEcef = GeoToEcef(0.0, -2.5, 0.0);
                servCtx.tServiceStop = MilliSeconds(650);
                neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.2, 0.0);
                neighCtx.tServiceStop = Seconds(5.0);
            }
            else
            {
                // UE at lon=0 -> dServ = 0 km < 190 km, dTarget (~334 km) > 160 km (D1 false);
                // tServiceStop = 10s -> T1 false throughout simulation.
                servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
                servCtx.tServiceStop = Seconds(10.0);
                neighCtx.referenceLocationEcef = GeoToEcef(0.0, 3.0, 0.0);
                neighCtx.tServiceStop = Seconds(10.0);
            }
            s.srcChoAlg->RegisterServingCell(servCtx);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            s.ueDev->GetPhy(0)->TraceConnectWithoutContext(
                "ReportUeMeasurements",
                MakeBoundCallback(
                    +[](HybridRunResult* out,
                        uint16_t,
                        uint16_t cellId,
                        double rsrp,
                        double,
                        bool,
                        uint8_t) {
                        if (cellId == out->cell0)
                        {
                            out->lastRsrp0Dbm = rsrp;
                        }
                        else if (cellId == out->cell1)
                        {
                            out->lastRsrp1Dbm = rsrp;
                        }
                    },
                    &res));

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &res.hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &res.hoEndOkCount));

            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            Simulator::Schedule(MilliSeconds(350), [&]() {
                res.targetUeCountAtPrep = tgtGnbRrc->GetUeMap().size();
                res.nonHoReconfigsAtPrep = spy.nonHoReconfigCount;
                if (severSourceAfterPrep)
                {
                    spy.dropAllReconfigs = true;
                }
            });

            Simulator::Schedule(MilliSeconds(450),
                                [phy1 = gnb1->GetPhy(0), sat1StepTxPowerDbm]() {
                                    phy1->SetTxPower(sat1StepTxPowerDbm);
                                });

            if (injectSubHysteresisMeasReport)
            {
                Simulator::Schedule(MilliSeconds(600), [&, alg = s.srcChoAlg]() {
                    NrRrcSap::MeasResults mr{};
                    mr.measId = 1;
                    mr.measResultPCell.rsrpResult = 50;
                    mr.measResultPCell.rsrqResult = 20;
                    mr.haveMeasResultNeighCells = true;
                    NrRrcSap::MeasResultEutra neigh{};
                    neigh.physCellId = res.cell1;
                    neigh.haveRsrpResult = true;
                    neigh.rsrpResult = 52; // +2 dB margin <= A3HysteresisDb (3.0 dB)
                    neigh.haveRsrqResult = true;
                    neigh.rsrqResult = 20;
                    mr.measResultListEutra.push_back(neigh);
                    alg->GetNrHandoverManagementSapProvider()->ReportUeMeas(
                        s.ueDev->GetRrc()->GetRnti(),
                        mr);
                });
            }

            Simulator::Stop(MilliSeconds(1050));
            Simulator::Run();

            res.finalCellId = s.ueDev->GetRrc()->GetCellId();
            res.reactiveHoCmdCount = spy.reactiveHoCmdCount;
        }
        return res;
    }

    void DoRun() override
    {
        // A. A3 strongly met (+4.5 dB > 3.0 dB hys), NTN condition FALSE -> must NOT trigger.
        {
            const HybridRunResult r = RunHybridCase(false, 45.0, 45.0, 49.5, false);
            NS_TEST_ASSERT_MSG_EQ(std::isfinite(r.lastRsrp0Dbm) && std::isfinite(r.lastRsrp1Dbm),
                                  true,
                                  "UE PHY must report RSRP for both serving and neighbor cells");
            NS_TEST_EXPECT_MSG_GT(r.lastRsrp1Dbm - r.lastRsrp0Dbm,
                                  3.5,
                                  "Case 4A setup must have neighbor RSRP > serving + 3.0 dB hys");
            NS_TEST_EXPECT_MSG_EQ(r.hoStartCount,
                                  0u,
                                  "HYBRID_A3_NTN must NOT trigger on A3 alone when NTN condition "
                                  "is false (AND-logic, not OR-logic)");
            NS_TEST_EXPECT_MSG_EQ(r.finalCellId,
                                  r.cell0,
                                  "UE must remain on serving cell0 in Case 4A");
        }

        // B. NTN conditions TRUE (D1 and T1), A3 negative (-4.0 dB) -> must NOT trigger.
        {
            const HybridRunResult r = RunHybridCase(true, 49.0, 45.0, 45.0, false);
            NS_TEST_ASSERT_MSG_EQ(std::isfinite(r.lastRsrp0Dbm) && std::isfinite(r.lastRsrp1Dbm),
                                  true,
                                  "UE PHY must report RSRP for both cells in Case 4B");
            NS_TEST_EXPECT_MSG_LT(r.lastRsrp1Dbm - r.lastRsrp0Dbm,
                                  -3.0,
                                  "Case 4B setup must have neighbor RSRP below serving RSRP");
            NS_TEST_EXPECT_MSG_EQ(r.hoStartCount,
                                  0u,
                                  "HYBRID_A3_NTN must NOT trigger on NTN condition alone when A3 "
                                  "is false (AND-logic, not OR-logic)");
            NS_TEST_EXPECT_MSG_EQ(r.finalCellId,
                                  r.cell0,
                                  "UE must remain on serving cell0 in Case 4B");
        }

        // C. NTN conditions TRUE, positive A3 margin (+1.5 dB / +2.0 dB) <= A3HysteresisDb (3.0 dB)
        //    -> must NOT trigger (verifies m_a3HysteresisDb is enforced on both UE CHO and
        //    DoReportUeMeas).
        {
            const HybridRunResult r = RunHybridCase(true, 45.0, 45.0, 46.5, false, true);
            NS_TEST_ASSERT_MSG_EQ(std::isfinite(r.lastRsrp0Dbm) && std::isfinite(r.lastRsrp1Dbm),
                                  true,
                                  "UE PHY must report RSRP for both cells in Case 4C");
            const double deltaDb = r.lastRsrp1Dbm - r.lastRsrp0Dbm;
            NS_TEST_EXPECT_MSG_GT(deltaDb,
                                  0.8,
                                  "Case 4C setup must have strictly positive neighbor RSRP margin");
            NS_TEST_EXPECT_MSG_LT(deltaDb,
                                  2.5,
                                  "Case 4C setup must keep RSRP margin below 3.0 dB hysteresis");
            NS_TEST_EXPECT_MSG_EQ(r.hoStartCount,
                                  0u,
                                  "HYBRID_A3_NTN must enforce A3HysteresisDb (3.0 dB): +1.5 dB "
                                  "margin must NOT trigger handover");
            NS_TEST_EXPECT_MSG_EQ(r.finalCellId,
                                  r.cell0,
                                  "UE must remain on serving cell0 in Case 4C");
        }

        // D. BOTH NTN conditions TRUE AND A3 margin (+4.5 dB > 3.0 dB hys), with source RRC DL
        //    severed after CHO preparation -> UE autonomously executes CHO to target cell1.
        {
            const HybridRunResult r = RunHybridCase(true, 45.0, 45.0, 49.5, true);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(r.targetUeCountAtPrep,
                                  1u,
                                  "Target gNB must be pre-prepared before HYBRID_A3_NTN execution");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(r.nonHoReconfigsAtPrep,
                                  2u,
                                  "Source gNB must deliver conditionalReconfiguration for "
                                  "HYBRID_A3_NTN");
            NS_TEST_EXPECT_MSG_EQ(r.hoStartCount,
                                  1u,
                                  "UE must autonomously trigger HYBRID_A3_NTN CHO when both A3 "
                                  "(with hysteresis) and NTN conditions hold");
            NS_TEST_EXPECT_MSG_EQ(r.hoEndOkCount,
                                  1u,
                                  "HYBRID_A3_NTN CHO must complete 1 handover");
            NS_TEST_EXPECT_MSG_EQ(r.finalCellId,
                                  r.cell1,
                                  "UE must complete HYBRID_A3_NTN CHO to target cell1");
            NS_TEST_EXPECT_MSG_EQ(r.reactiveHoCmdCount,
                                  0u,
                                  "Source gNB must not send reactive HO command for HYBRID_A3_NTN");
        }
    }
};

// -----------------------------------------------------------------------------
// Case 5: Multi-Candidate CHO Preparation, Selective Execution, and Cancel
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.300 Sec. 9.2.3.4 / TS 38.331 Sec. 5.3.5.13 multi-candidate CHO:
 *        Source Sat 0 prepares BOTH Sat 1 (West) and Sat 2 (East) ahead of time, delivers
 *        conditionalReconfiguration to the UE, then source Uu RRC DL is severed. When the UE
 *        moves East to satisfy CondEventD1 for Sat 2, the UE autonomously executes CHO to Sat 2,
 *        source Sat 0 releases the UE context, and unused candidate Sat 1 is cancelled via X2
 *        HANDOVER CANCEL.
 */
class NrNtnChoMultiCandidatePreparationTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoMultiCandidatePreparationTestCase()
        : TestCase("Multi-candidate NTN CHO prepares multiple targets, executes chosen target, "
                   "and cancels unused candidate")
    {
    }

  private:
    void DoRun() override
    {
        SpyGnbRrcSapUser spy;
        uint32_t hoStartCount = 0;
        Time hoStartTime = Seconds(0);
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint32_t sat1UeCountAtPrep = 0;
        uint32_t sat2UeCountAtPrep = 0;
        uint32_t nonHoReconfigsAtPrep = 0;
        uint32_t sat0UeCountAtEnd = 999;
        uint32_t sat1UeCountAtEnd = 999;
        uint16_t cell2 = 0;
        uint16_t ueFinalCell = 0;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0),
                                                    Vector(0.0, -2.6, 600000.0),
                                                    Vector(0.0, 2.6, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventD1");
            const uint16_t cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
            neigh1Ctx.cellId = cell1;
            neigh1Ctx.satMob = s.satMobs[1];
            neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, -2.6, 0.0);
            s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

            NrNtnChoAlgorithm::CellNtnContext neigh2Ctx;
            neigh2Ctx.cellId = cell2;
            neigh2Ctx.satMob = s.satMobs[2];
            neigh2Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
            s.srcChoAlg->RegisterNeighborCell(neigh2Ctx);

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, Time*> out, uint64_t, uint16_t, uint16_t, uint16_t) {
                        ++(*out.first);
                        *out.second = Simulator::Now();
                    },
                    std::make_pair(&hoStartCount, &hoStartTime)));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // t = 350ms: both candidate targets must be prepared; sever source RRC DL.
            Simulator::Schedule(MilliSeconds(350), [&]() {
                sat1UeCountAtPrep = sat1Rrc->GetUeMap().size();
                sat2UeCountAtPrep = sat2Rrc->GetUeMap().size();
                nonHoReconfigsAtPrep = spy.nonHoReconfigCount;
                spy.dropAllReconfigs = true;
            });

            // t = 400ms: move UE East toward Sat 2 (dServ ~234 km > 210 km, dSat2 ~56 km < 140 km).
            Simulator::Schedule(MilliSeconds(400), [mob = s.ueMob]() {
                mob->SetGeographicPosition(Vector(0.0, 2.10, 0.0));
            });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            sat0UeCountAtEnd = sat0Rrc->GetUeMap().size();
            sat1UeCountAtEnd = sat1Rrc->GetUeMap().size();
        }

        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAtPrep,
                              1u,
                              "Candidate Sat 1 must hold pre-prepared UE context before trigger");
        NS_TEST_EXPECT_MSG_EQ(sat2UeCountAtPrep,
                              1u,
                              "Candidate Sat 2 must hold pre-prepared UE context before trigger");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(nonHoReconfigsAtPrep,
                              2u,
                              "Source gNB must deliver conditionalReconfiguration before trigger");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must autonomously execute CHO to East candidate Sat 2");
        if (hoStartCount > 0)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(hoStartTime,
                                  MilliSeconds(500),
                                  "Execution must respect 100ms D1TimeToTrigger after t=400ms");
        }
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "Multi-candidate CHO must complete 1 handover");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell2, "UE must select East Sat 2 (not West Sat 1)");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell2, "UE serving cellId must be Sat 2");
        NS_TEST_EXPECT_MSG_EQ(spy.reactiveHoCmdCount,
                              0u,
                              "Source gNB must not send reactive HO command");
        NS_TEST_EXPECT_MSG_EQ(sat0UeCountAtEnd,
                              0u,
                              "Source Sat 0 must release UE context after CHO completion");
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAtEnd,
                              0u,
                              "Unused candidate Sat 1 must be cancelled via X2 HANDOVER CANCEL "
                              "(TS 38.300 Sec. 9.2.3.4)");
    }
};

// -----------------------------------------------------------------------------
// Case 6: 50-UE Simultaneous RACH-less Group Handover (Preserved Baseline)
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 50 simultaneous UEs complete RACH-less NTN group handover without
 *        non-contention preamble exhaustion.
 */
class NrNtn50UeRachLessGroupHoTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtn50UeRachLessGroupHoTestCase()
        : TestCase("50-UE simultaneous RACH-less NTN group handover without preamble exhaustion")
    {
    }

  private:
    void DoRun() override
    {
        uint32_t noPreambleFailures = 0;
        std::set<uint64_t> completedImsis;
        constexpr uint32_t NUM_UES = 50;

        {
            NtnChoSimCleanupGuard cleanup;
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            Config::SetDefault("ns3::NrGnbRrc::EnableRachLessHandover", BooleanValue(true));
            Config::SetDefault("ns3::NrUeRrc::EnableRachLessHandover", BooleanValue(true));
            Config::SetDefault("ns3::NrGnbRrc::HandoverJoiningTimeoutDuration",
                               TimeValue(Seconds(2)));
            Config::SetDefault("ns3::NrGnbRrc::HandoverLeavingTimeoutDuration",
                               TimeValue(Seconds(2)));

            NodeContainer satNodes;
            satNodes.Create(2);
            for (uint32_t i = 0; i < 2; ++i)
            {
                Ptr<GeocentricConstantPositionMobilityModel> mob =
                    CreateObject<GeocentricConstantPositionMobilityModel>();
                mob->SetGeographicPosition(Vector(0.0, i * 1.0, 600000.0));
                satNodes.Get(i)->AggregateObject(mob);
            }

            NodeContainer ueNodes;
            ueNodes.Create(NUM_UES);
            for (uint32_t i = 0; i < NUM_UES; ++i)
            {
                Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
                mob->SetGeographicPosition(Vector(0.01 * (i % 5), 0.01 * (i / 5), 0.0));
                ueNodes.Get(i)->AggregateObject(mob);
            }

            CcBwpCreator ccBwpCreator;
            OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(
                CcBwpCreator::SimpleOperationBandConf(2.0e9, 20e6, 1));
            Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
            chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
            chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
            chHelper->AssignChannelsToBands({band});
            auto allBwps = CcBwpCreator::GetAllBwps({band});

            Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
            Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
            bfHelper->SetAttribute("BeamformingMethod",
                                   TypeIdValue(DirectPathBeamforming::GetTypeId()));

            Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
            nrHelper->SetEpcHelper(epcHelper);
            nrHelper->SetBeamformingHelper(bfHelper);
            nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
            nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
            nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
            nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
            nrHelper->SetGnbAntennaAttribute(
                "AntennaElement",
                PointerValue(
                    CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));
            nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
            nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
            nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
            nrHelper->SetUeAntennaAttribute(
                "AntennaElement",
                PointerValue(
                    CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));

            auto gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
            auto ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);
            nrHelper->AddX2Interface(satNodes);

            InternetStackHelper internet;
            internet.Install(ueNodes);
            epcHelper->AssignUeIpv4Address(ueDevs);
            for (uint32_t i = 0; i < NUM_UES; ++i)
            {
                nrHelper->AttachToGnb(ueDevs.Get(i), gnbDevs.Get(0));
            }

            DynamicCast<NrGnbNetDevice>(gnbDevs.Get(1))
                ->GetRrc()
                ->TraceConnectWithoutContext(
                    "HandoverFailureNoPreamble",
                    MakeBoundCallback(
                        +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                        &noPreambleFailures));

            for (uint32_t i = 0; i < NUM_UES; ++i)
            {
                DynamicCast<NrUeNetDevice>(ueDevs.Get(i))
                    ->GetRrc()
                    ->TraceConnectWithoutContext(
                        "HandoverEndOk",
                        MakeBoundCallback(
                            +[](std::set<uint64_t>* s, uint64_t imsi, uint16_t, uint16_t) {
                                s->insert(imsi);
                            },
                            &completedImsis));
            }

            // Trigger ALL 50 UEs simultaneously at t = 0.25 s (would fail >12 UEs without
            // RACH-less).
            for (uint32_t i = 0; i < NUM_UES; ++i)
            {
                nrHelper->HandoverRequest(MilliSeconds(250),
                                          ueDevs.Get(i),
                                          gnbDevs.Get(0),
                                          gnbDevs.Get(1));
            }

            Simulator::Stop(Seconds(0.8));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(noPreambleFailures,
                              0,
                              "RACH-less group HO must incur ZERO NC-RACH preamble failures");
        NS_TEST_ASSERT_MSG_EQ(completedImsis.size(),
                              NUM_UES,
                              "All 50 simultaneous UEs must complete RACH-less group handover");
    }
};

// -----------------------------------------------------------------------------
// Case 7: CHO Target Execution Failure Source Cleanup & Sibling Cancellation
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.300 Sec. 9.2.3.4, TS 38.331 Sec. 5.3.5.8.3, and Sec. 5.3.5.13.5
 *        when UE-autonomous CHO execution fails at the chosen target cell:
 *        (A) Multi-candidate CHO target RACH failure: source gNB must not send a follow-up
 *            RrcConnectionReconfiguration or deadlock the departed UE context in
 *            CONNECTION_RECONFIGURATION, must release the departed source context so periodic
 *            CHO evaluation does not re-prepare ghost candidates, must cancel unused sibling
 *            CHO candidates over X2 HANDOVER CANCEL, and must reclaim sibling NC-RACH preambles
 *            so a subsequent handover to the sibling succeeds without HandoverFailureNoPreamble;
 *        (B) Single-candidate CHO target RACH failure: even with zero sibling candidates, source
 *            gNB must not deadlock the departed UE context in CONNECTION_RECONFIGURATION, and
 *            the UE must cleanly re-attach to the source cell with zero leaked zombie contexts;
 *        (C) CHO preparation rejection (isChoPrep == true): rejecting one candidate during
 *            preparation must keep the UE connected on source, preserve the sibling candidate,
 *            and allow autonomous CHO execution to the sibling.
 */
class NrNtnChoTargetExecutionFailureCleanupTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoTargetExecutionFailureCleanupTestCase()
        : TestCase("CHO target execution failure avoids source deadlock and cancels sibling "
                   "contexts and NC-RACH preambles")
    {
    }

  private:
    void VerifyMultiCandidateTargetFailureAndPreambleReclamation()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell2 = 0;
        uint16_t cell3 = 0;
        uint16_t ue0SrcRnti = 0;
        uint16_t ue0Sat2Rnti = 0;
        bool sat0HasUeAtPrep = false;
        NrUeManager::State sat0StateAtPrep = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t sat1UeCountAtPrep = 0;
        uint32_t sat2UeCountAtPrep = 0;
        uint32_t nonHoReconfigsAtPrep = 0;
        NrUeRrc::State ue1StateAtPrep = NrUeRrc::IDLE_START;
        uint16_t ue1CellAtPrep = 0;

        uint32_t ue0HoStartCount = 0;
        uint32_t ue0HoEndOkCount = 0;
        uint32_t ue0HoEndErrorCount = 0;
        uint32_t sat1MaxRachFailCount = 0;
        uint32_t sat2NoPreambleFailCount = 0;
        uint32_t ue1HoEndOkCount = 0;
        bool srcEnteredReconfigAfterPrep = false;

        bool sat0HasUeAfterFail = true;
        NrUeManager::State sat0StateAfterFail = NrUeManager::CONNECTION_RECONFIGURATION;
        uint32_t sat1UeCountAfterFail = 999;
        uint32_t sat2UeCountAfterFail = 999;
        bool sat2HasOldUeAfterFail = true;
        uint32_t nonHoReconfigsAfterFail = 999;
        uint32_t sat2UeCountAfterReeval = 999;
        uint16_t ue1FinalCell = 0;
        NrUeRrc::State ue1FinalState = NrUeRrc::IDLE_START;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            // Sat 0: source for UE 0; Sat 1 (West): chosen CHO target that drops RACH preambles;
            // Sat 2 (East): unused sibling CHO candidate with NumberOfRaPreambles=63 (1 NC-RACH
            // preamble); Sat 3 (far East): independent source for UE 1 to test preamble reuse.
            NtnChoScenario s = BuildNtnChoMultiUeScenario({Vector(0.0, 0.0, 600000.0),
                                                           Vector(0.0, -2.6, 600000.0),
                                                           Vector(0.0, 2.6, 600000.0),
                                                           Vector(0.0, 6.0, 600000.0)},
                                                          {Vector(0.0, 0.0, 0.0),
                                                           Vector(0.0, 6.0, 0.0)},
                                                          {0, 3},
                                                          "CondEventD1",
                                                          false,
                                                          MilliSeconds(200),
                                                          63,
                                                          3,
                                                          20);

            const uint16_t cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];
            cell3 = s.cellIds[3];

            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbNetDevice> sat2Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = sat2Dev->GetRrc();
            Ptr<NrUeRrc> ue0Rrc = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0))->GetRrc();
            Ptr<NrUeRrc> ue1Rrc = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(1))->GetRrc();
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
            neigh1Ctx.cellId = cell1;
            neigh1Ctx.satMob = s.satMobs[1];
            neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, -2.6, 0.0);
            s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

            NrNtnChoAlgorithm::CellNtnContext neigh2Ctx;
            neigh2Ctx.cellId = cell2;
            neigh2Ctx.satMob = s.satMobs[2];
            neigh2Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
            s.srcChoAlg->RegisterNeighborCell(neigh2Ctx);

            ue0Rrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &ue0HoStartCount));
            ue0Rrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &ue0HoEndOkCount));
            ue0Rrc->TraceConnectWithoutContext(
                "HandoverEndError",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &ue0HoEndErrorCount));
            sat1Rrc->TraceConnectWithoutContext(
                "HandoverFailureMaxRach",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &sat1MaxRachFailCount));
            sat2Rrc->TraceConnectWithoutContext(
                "HandoverFailureNoPreamble",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &sat2NoPreambleFailCount));
            ue1Rrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &ue1HoEndOkCount));

            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // At t = 350ms: confirm both CHO candidates are pre-prepared and arm RACH preamble
            // drop on Sat 1 so UE 0's autonomous CHO execution to Sat 1 fails at max RACH.
            Simulator::Schedule(MilliSeconds(350), [&]() {
                ue0SrcRnti = ue0Rrc->GetRnti();
                sat0HasUeAtPrep = sat0Rrc->HasUeManager(ue0SrcRnti);
                if (sat0HasUeAtPrep)
                {
                    Ptr<NrUeManager> srcMgr = sat0Rrc->GetUeManager(ue0SrcRnti);
                    sat0StateAtPrep = srcMgr->GetState();
                    srcMgr->TraceConnectWithoutContext(
                        "StateTransition",
                        MakeBoundCallback(
                            +[](bool* enteredReconfig,
                                uint64_t,
                                uint16_t,
                                uint16_t,
                                NrUeManager::State,
                                NrUeManager::State newState) {
                                if (newState == NrUeManager::CONNECTION_RECONFIGURATION)
                                {
                                    *enteredReconfig = true;
                                }
                            },
                            &srcEnteredReconfigAfterPrep));
                }
                sat1UeCountAtPrep = sat1Rrc->GetUeMap().size();
                sat2UeCountAtPrep = sat2Rrc->GetUeMap().size();
                if (!sat2Rrc->GetUeMap().empty())
                {
                    ue0Sat2Rnti = sat2Rrc->GetUeMap().begin()->first;
                }
                nonHoReconfigsAtPrep = spy.nonHoReconfigCountByRnti[ue0SrcRnti];
                ue1StateAtPrep = ue1Rrc->GetState();
                ue1CellAtPrep = ue1Rrc->GetCellId();

                sat1Dev->GetPhy(0)->SetAttribute("TestDropRachPreambles", BooleanValue(true));
                sat1Dev->GetPhy(1)->SetAttribute("TestDropRachPreambles", BooleanValue(true));
            });

            // At t = 400ms: move UE 0 West toward Sat 1 to satisfy CondEventD1 for Sat 1.
            Simulator::Schedule(MilliSeconds(400), [mob = s.ueMobs[0]]() {
                mob->SetGeographicPosition(Vector(0.0, -2.10, 0.0));
            });

            // At t = 820ms: capture source and sibling state after max-RACH failure and X2 cleanup.
            Simulator::Schedule(MilliSeconds(820), [&]() {
                sat0HasUeAfterFail = sat0Rrc->HasUeManager(ue0SrcRnti);
                if (sat0HasUeAfterFail)
                {
                    sat0StateAfterFail = sat0Rrc->GetUeManager(ue0SrcRnti)->GetState();
                }
                sat1UeCountAfterFail = sat1Rrc->GetUeMap().size();
                sat2UeCountAfterFail = sat2Rrc->GetUeMap().size();
                sat2HasOldUeAfterFail =
                    (ue0Sat2Rnti != 0) && sat2Rrc->HasUeManager(ue0Sat2Rnti);
                nonHoReconfigsAfterFail = spy.nonHoReconfigCountByRnti[ue0SrcRnti];
            });

            // At t = 850ms: periodic CHO refresh on Sat 0 must not re-prepare a ghost context.
            Simulator::Schedule(MilliSeconds(850), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // At t = 880ms: move UE 1 under Sat 2 and snapshot Sat 2 before handing UE 1 over.
            Simulator::Schedule(MilliSeconds(880), [&]() {
                sat2UeCountAfterReeval = sat2Rrc->GetUeMap().size();
                s.ueMobs[1]->SetGeographicPosition(Vector(0.0, 2.6, 0.0));
            });

            // At t = 900ms: hand UE 1 from Sat 3 to Sat 2. Because Sat 2 has NumberOfRaPreambles=63
            // (1 NC-RACH preamble), this succeeds only if UE 0's sibling preamble was reclaimed.
            Simulator::Schedule(MilliSeconds(900), [&]() {
                s.nrHelper->HandoverRequest(Seconds(0),
                                            s.ueDevs.Get(1),
                                            s.gnbDevs.Get(3),
                                            s.gnbDevs.Get(2));
            });

            Simulator::Stop(MilliSeconds(1200));
            Simulator::Run();

            ue1FinalCell = ue1Rrc->GetCellId();
            ue1FinalState = ue1Rrc->GetState();
        }

        NS_TEST_EXPECT_MSG_EQ(sat0HasUeAtPrep,
                              true,
                              "Source Sat 0 must hold UE 0 context after CHO preparation");
        NS_TEST_EXPECT_MSG_EQ(sat0StateAtPrep,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Source Sat 0 must be in CONNECTED_NORMALLY after CHO delivery");
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAtPrep,
                              1u,
                              "Candidate Sat 1 must hold pre-prepared UE 0 context");
        NS_TEST_EXPECT_MSG_EQ(sat2UeCountAtPrep,
                              1u,
                              "Sibling Sat 2 must hold pre-prepared UE 0 context");
        NS_TEST_EXPECT_MSG_EQ(ue1StateAtPrep,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE 1 must be connected on Sat 3 prior to preamble reuse check");
        NS_TEST_EXPECT_MSG_EQ(ue1CellAtPrep, cell3, "UE 1 must initially be served by Sat 3");

        NS_TEST_EXPECT_MSG_EQ(ue0HoStartCount,
                              1u,
                              "UE 0 must autonomously initiate CHO execution to Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ue0HoEndOkCount,
                              0u,
                              "CHO execution to Sat 1 must fail when Sat 1 drops RACH preambles");
        NS_TEST_EXPECT_MSG_EQ(ue0HoEndErrorCount,
                              1u,
                              "UE 0 must report HandoverEndError after max RACH failure on Sat 1");
        NS_TEST_EXPECT_MSG_EQ(sat1MaxRachFailCount,
                              1u,
                              "Target Sat 1 must fire HandoverFailureMaxRach and notify source");

        // Sub-bug 1: no follow-up RRCReconfiguration or deadlock in CONNECTION_RECONFIGURATION.
        NS_TEST_EXPECT_MSG_EQ(nonHoReconfigsAfterFail,
                              nonHoReconfigsAtPrep,
                              "Source Sat 0 must not send condReconfigToRemoveList "
                              "RrcConnectionReconfiguration to departed UE after CHO execution "
                              "failure (TS 38.331 Sec. 5.3.5.8.3 / Sec. 5.3.5.13.5)");
        NS_TEST_EXPECT_MSG_EQ(srcEnteredReconfigAfterPrep,
                              false,
                              "Source Sat 0 must not transition departed UE context into "
                              "CONNECTION_RECONFIGURATION upon CHO target execution failure");
        NS_TEST_EXPECT_MSG_EQ(sat0HasUeAfterFail,
                              false,
                              "Source Sat 0 must release departed UE context upon CHO target "
                              "execution failure (observed state: "
                                  << ToString(sat0StateAfterFail) << ")");

        // Sub-bug 2: sibling CHO candidate context cancelled over X2 HANDOVER CANCEL.
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAfterFail,
                              0u,
                              "Failed target Sat 1 must remove UE 0 context after max RACH");
        NS_TEST_EXPECT_MSG_EQ(sat2UeCountAfterFail,
                              0u,
                              "Unused sibling candidate Sat 2 must be cancelled via X2 HANDOVER "
                              "CANCEL upon CHO target execution failure (TS 38.300 Sec. 9.2.3.4)");
        NS_TEST_EXPECT_MSG_EQ(sat2HasOldUeAfterFail,
                              false,
                              "Sibling Sat 2 must not retain leaked HANDOVER_JOINING context");
        NS_TEST_EXPECT_MSG_EQ(sat2UeCountAfterReeval,
                              0u,
                              "Subsequent CHO evaluation on source Sat 0 must not re-prepare a "
                              "ghost candidate context on Sat 2");

        // Sub-bug 3: sibling NC-RACH preamble reclaimed for subsequent handovers.
        NS_TEST_EXPECT_MSG_EQ(sat2NoPreambleFailCount,
                              0u,
                              "Sibling Sat 2 must reclaim its NC-RACH preamble so subsequent "
                              "handovers do not fail with HandoverFailureNoPreamble");
        NS_TEST_EXPECT_MSG_EQ(ue1HoEndOkCount,
                              1u,
                              "UE 1 must complete handover to Sat 2 using the reclaimed NC-RACH "
                              "preamble");
        NS_TEST_EXPECT_MSG_EQ(ue1FinalCell, cell2, "UE 1 must be served by Sat 2 after handover");
        NS_TEST_EXPECT_MSG_EQ(ue1FinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE 1 must reach CONNECTED_NORMALLY on Sat 2");
    }

    void VerifySingleCandidateTargetFailureNoDeadlockAndReattach()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t origRnti = 0;
        uint16_t origSat1Rnti = 0;
        uint32_t nonHoReconfigsAtPrep = 0;
        uint32_t nonHoReconfigsForOrigRntiAtEnd = 999;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint32_t hoEndErrorCount = 0;
        uint32_t sat1MaxRachFailCount = 0;
        bool origEnteredReconfigAfterPrep = false;
        bool sat0HasOrigRntiAtEnd = true;
        NrUeManager::State sat0OrigStateAtEnd = NrUeManager::CONNECTION_RECONFIGURATION;
        bool sat1HasOrigRntiAtEnd = true;
        uint32_t sat0UeCountAtEnd = 999;
        uint16_t ueFinalCell = 0;
        uint16_t ueFinalRnti = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            // Equidistant satellites with isotropic 1x1 arrays and Sat 0 +5 dB TxPower so
            // Sat 0 has strictly highest RSRP (deterministic re-selection after Sat 1 RACH fail)
            // and identical slant range (zero TA residual upon re-attach).
            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -1.0, 600000.0), Vector(0.0, 1.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                true,
                MilliSeconds(50),
                52,
                3,
                20);
            cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];

            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            sat0Dev->GetPhy(0)->SetTxPower(50.0);
            sat1Dev->GetPhy(0)->SetTxPower(45.0);
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            spy.Attach(sat0Rrc);

            // Active T1 window [400ms, 550ms]; expired before UE re-attaches to Sat 0.
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -1.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(600);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 1.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            ueRrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &hoEndOkCount));
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndError",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &hoEndErrorCount));
            sat1Rrc->TraceConnectWithoutContext(
                "HandoverFailureMaxRach",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &sat1MaxRachFailCount));

            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            Simulator::Schedule(MilliSeconds(350), [&]() {
                origRnti = ueRrc->GetRnti();
                nonHoReconfigsAtPrep = spy.nonHoReconfigCountByRnti[origRnti];
                if (sat0Rrc->HasUeManager(origRnti))
                {
                    sat0Rrc->GetUeManager(origRnti)->TraceConnectWithoutContext(
                        "StateTransition",
                        MakeBoundCallback(
                            +[](bool* enteredReconfig,
                                uint64_t,
                                uint16_t,
                                uint16_t,
                                NrUeManager::State,
                                NrUeManager::State newState) {
                                if (newState == NrUeManager::CONNECTION_RECONFIGURATION)
                                {
                                    *enteredReconfig = true;
                                }
                            },
                            &origEnteredReconfigAfterPrep));
                }
                if (!sat1Rrc->GetUeMap().empty())
                {
                    origSat1Rnti = sat1Rrc->GetUeMap().begin()->first;
                }
                sat1Dev->GetPhy(0)->SetAttribute("TestDropRachPreambles", BooleanValue(true));
                sat1Dev->GetPhy(1)->SetAttribute("TestDropRachPreambles", BooleanValue(true));
            });

            Simulator::Stop(MilliSeconds(1100));
            Simulator::Run();

            nonHoReconfigsForOrigRntiAtEnd = spy.nonHoReconfigCountByRnti[origRnti];
            sat0HasOrigRntiAtEnd = sat0Rrc->HasUeManager(origRnti);
            if (sat0HasOrigRntiAtEnd)
            {
                sat0OrigStateAtEnd = sat0Rrc->GetUeManager(origRnti)->GetState();
            }
            sat1HasOrigRntiAtEnd = (origSat1Rnti != 0) && sat1Rrc->HasUeManager(origSat1Rnti);
            sat0UeCountAtEnd = sat0Rrc->GetUeMap().size();
            ueFinalCell = ueRrc->GetCellId();
            ueFinalRnti = ueRrc->GetRnti();
            ueFinalState = ueRrc->GetState();
        }

        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "Single-candidate CondEventT1 CHO must execute once");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 0u, "CHO to Sat 1 must fail when RACH is dropped");
        NS_TEST_EXPECT_MSG_EQ(hoEndErrorCount, 1u, "UE must report HandoverEndError on Sat 1");
        NS_TEST_EXPECT_MSG_EQ(sat1MaxRachFailCount,
                              1u,
                              "Sat 1 must report HandoverFailureMaxRach");
        NS_TEST_EXPECT_MSG_EQ(nonHoReconfigsForOrigRntiAtEnd,
                              nonHoReconfigsAtPrep,
                              "Even with zero sibling candidates, source Sat 0 must not send "
                              "condReconfigToRemoveList RrcConnectionReconfiguration to departed "
                              "origRnti");
        NS_TEST_EXPECT_MSG_EQ(origEnteredReconfigAfterPrep,
                              false,
                              "Source Sat 0 must not deadlock origRnti in "
                              "CONNECTION_RECONFIGURATION on single-candidate CHO failure");
        NS_TEST_EXPECT_MSG_EQ(sat0HasOrigRntiAtEnd,
                              false,
                              "Source Sat 0 must release stale origRnti (observed state: "
                                  << ToString(sat0OrigStateAtEnd) << ")");
        NS_TEST_EXPECT_MSG_EQ(sat1HasOrigRntiAtEnd,
                              false,
                              "Failed target Sat 1 must release origSat1Rnti");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell,
                              cell0,
                              "UE must cleanly re-attach to strongest source Sat 0 after CHO "
                              "execution failure");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "Re-attached UE must reach CONNECTED_NORMALLY on Sat 0");
        NS_TEST_EXPECT_MSG_NE(ueFinalRnti,
                              origRnti,
                              "Re-attached UE must allocate a fresh C-RNTI on Sat 0");
        NS_TEST_EXPECT_MSG_EQ(sat0UeCountAtEnd,
                              1u,
                              "Source Sat 0 must hold only the re-attached UE context (zero "
                              "deadlocked zombie contexts)");
    }

    void VerifyChoPreparationRejectionPreservesSiblingCandidate()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell2 = 0;
        bool sat0HasUeAtPrep = false;
        NrUeManager::State sat0StateAtPrep = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t sat1UeCountAtPrep = 999;
        uint32_t sat2UeCountAtPrep = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        uint32_t sat0UeCountAtEnd = 999;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0),
                                                    Vector(0.0, -2.6, 600000.0),
                                                    Vector(0.0, 2.6, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventD1");
            const uint16_t cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            // Reject CHO preparation (isChoPrep == true) at Sat 1 while admitting at Sat 2.
            sat1Rrc->SetAttribute("AdmitHandoverRequest", BooleanValue(false));
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
            neigh1Ctx.cellId = cell1;
            neigh1Ctx.satMob = s.satMobs[1];
            neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, -2.6, 0.0);
            s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

            NrNtnChoAlgorithm::CellNtnContext neigh2Ctx;
            neigh2Ctx.cellId = cell2;
            neigh2Ctx.satMob = s.satMobs[2];
            neigh2Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
            s.srcChoAlg->RegisterNeighborCell(neigh2Ctx);

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            Simulator::Schedule(MilliSeconds(350), [&]() {
                const uint16_t ueRnti = s.ueDev->GetRrc()->GetRnti();
                sat0HasUeAtPrep = sat0Rrc->HasUeManager(ueRnti);
                if (sat0HasUeAtPrep)
                {
                    sat0StateAtPrep = sat0Rrc->GetUeManager(ueRnti)->GetState();
                }
                sat1UeCountAtPrep = sat1Rrc->GetUeMap().size();
                sat2UeCountAtPrep = sat2Rrc->GetUeMap().size();
                spy.dropAllReconfigs = true;
            });

            Simulator::Schedule(MilliSeconds(400), [mob = s.ueMob]() {
                mob->SetGeographicPosition(Vector(0.0, 2.10, 0.0));
            });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            sat0UeCountAtEnd = sat0Rrc->GetUeMap().size();
        }

        NS_TEST_EXPECT_MSG_EQ(sat0HasUeAtPrep,
                              true,
                              "CHO preparation rejection at Sat 1 must keep UE connected on Sat 0");
        NS_TEST_EXPECT_MSG_EQ(sat0StateAtPrep,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Source Sat 0 must return to CONNECTED_NORMALLY after delivering "
                              "surviving sibling Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAtPrep,
                              0u,
                              "Rejecting candidate Sat 1 must hold zero UE contexts");
        NS_TEST_EXPECT_MSG_EQ(sat2UeCountAtPrep,
                              1u,
                              "CHO preparation rejection at Sat 1 must NOT cancel admitted "
                              "sibling candidate Sat 2");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must autonomously execute CHO to surviving sibling Sat 2");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "CHO to surviving sibling Sat 2 must complete");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell2, "UE must complete CHO to sibling Sat 2");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell2, "UE serving cellId must be sibling Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat0UeCountAtEnd,
                              0u,
                              "Source Sat 0 must release UE context after CHO completion to Sat 2");
    }

    void DoRun() override
    {
        VerifyMultiCandidateTargetFailureAndPreambleReclamation();
        VerifySingleCandidateTargetFailureNoDeadlockAndReattach();
        VerifyChoPreparationRejectionPreservesSiblingCandidate();
    }
};

/**
 * @ingroup tests
 * @brief Find the point-to-point X2 NetDevice on localNode connected to remoteNode.
 *
 * @param localNode Local gNB node owning the device.
 * @param remoteNode Peer gNB node at the opposite end of the X2 link.
 * @return Matching PointToPointNetDevice, or nullptr if none connects the two nodes.
 */
Ptr<PointToPointNetDevice>
FindX2P2pDevice(Ptr<Node> localNode, Ptr<Node> remoteNode)
{
    for (uint32_t i = 0; i < localNode->GetNDevices(); ++i)
    {
        Ptr<PointToPointNetDevice> p2pDev =
            DynamicCast<PointToPointNetDevice>(localNode->GetDevice(i));
        if (!p2pDev)
        {
            continue;
        }
        Ptr<Channel> ch = p2pDev->GetChannel();
        if (!ch)
        {
            continue;
        }
        for (std::size_t j = 0; j < ch->GetNDevices(); ++j)
        {
            if (ch->GetDevice(j)->GetNode() == remoteNode)
            {
                return p2pDev;
            }
        }
    }
    return nullptr;
}

/**
 * @ingroup tests
 * @brief Minimal NrEpcX2SapUser spy counting received X2 control and user-plane primitives.
 */
class SpyEpcX2SapUser : public NrEpcX2SapUser
{
  public:
    void RecvHandoverRequest(HandoverRequestParams params) override
    {
        ++hoReqCount;
        lastHoReqSourceCell = params.sourceCellId;
        lastHoReqTargetCell = params.targetCellId;
    }

    void RecvHandoverRequestAck(HandoverRequestAckParams) override
    {
        ++hoReqAckCount;
    }

    void RecvHandoverPreparationFailure(HandoverPreparationFailureParams) override
    {
        ++hoPrepFailCount;
    }

    void RecvSnStatusTransfer(SnStatusTransferParams) override
    {
        ++snStatusCount;
    }

    void RecvUeContextRelease(UeContextReleaseParams) override
    {
        ++ueCtxRelCount;
    }

    void RecvLoadInformation(LoadInformationParams) override
    {
        ++loadInfoCount;
    }

    void RecvResourceStatusUpdate(ResourceStatusUpdateParams) override
    {
        ++resStatusCount;
    }

    void RecvUeData(UeDataParams) override
    {
        ++ueDataCount;
    }

    void RecvHandoverCancel(HandoverCancelParams) override
    {
        ++hoCancelCount;
    }

    uint32_t hoReqCount{0};          ///< Count of received X2 HANDOVER REQUEST messages
    uint32_t hoReqAckCount{0};       ///< Count of received X2 HANDOVER REQUEST ACK messages
    uint32_t hoPrepFailCount{0};     ///< Count of received X2 HANDOVER PREPARATION FAILURE messages
    uint32_t snStatusCount{0};       ///< Count of received X2 SN STATUS TRANSFER messages
    uint32_t ueCtxRelCount{0};       ///< Count of received X2 UE CONTEXT RELEASE messages
    uint32_t loadInfoCount{0};       ///< Count of received X2 LOAD INFORMATION messages
    uint32_t resStatusCount{0};      ///< Count of received X2 RESOURCE STATUS UPDATE messages
    uint32_t ueDataCount{0};         ///< Count of received X2-U forwarded data packets
    uint32_t hoCancelCount{0};       ///< Count of received X2 HANDOVER CANCEL messages
    uint16_t lastHoReqSourceCell{0}; ///< Source cell ID of latest HANDOVER REQUEST
    uint16_t lastHoReqTargetCell{0}; ///< Target cell ID of latest HANDOVER REQUEST
};

/**
 * @ingroup tests
 * @brief RAII guard detaching NrEpcX2SapUser pointers before Simulator::Destroy() unwinds.
 */
struct X2SapUserCleanupGuard
{
    /**
     * @brief Register NrEpcX2 instances whose SAP user must be cleared on scope exit.
     *
     * @param x2List List of NrEpcX2 entities to detach before destruction.
     */
    explicit X2SapUserCleanupGuard(std::vector<Ptr<NrEpcX2>> x2List)
        : entities(std::move(x2List))
    {
    }

    /**
     * @brief Detach SAP user callbacks and destroy simulator state.
     */
    ~X2SapUserCleanupGuard()
    {
        for (auto& x2 : entities)
        {
            if (x2)
            {
                x2->SetEpcX2SapUser(nullptr);
            }
        }
        entities.clear();
        Simulator::Destroy();
    }

    std::vector<Ptr<NrEpcX2>> entities; ///< Observed NrEpcX2 instances
};

// -----------------------------------------------------------------------------
// Case 8: CHO X2 Preparation Head-of-Line Deadlock & TRELOCprep Conformance
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.423 Sec. 8.2.1.2, Sec. 8.2.1.3, and TS 38.300 Sec. 9.2.3.4 for
 *        CHO X2 preparation supervision (TRELOCprep):
 *        (A) Unresponsive CHO candidate (lost X2 HANDOVER REQUEST) must time out after
 *            HandoverPreparationTimeoutDuration (TRELOCprep), fire HandoverFailurePreparation,
 *            and unblock delivery of surviving admitted sibling candidate Sat 2 so the UE
 *            completes autonomous CHO without head-of-line deadlock;
 *        (B) Timed-out CHO candidate must be evicted from m_choCandidates on TRELOCprep expiry
 *            so subsequent CHO evaluation re-prepares that candidate once X2 recovers;
 *        (C) Late CHO X2 HANDOVER REQUEST ACK arriving after TRELOCprep expiry must be cancelled
 *            via X2 HANDOVER CANCEL so the target does not permanently leak its HANDOVER_JOINING
 *            context (which has no HandoverJoiningTimeout armed for CHO).
 */
class NrNtnChoX2PrepTimeoutHolTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoX2PrepTimeoutHolTestCase()
        : TestCase("CHO X2 preparation TRELOCprep breaks head-of-line deadlock, allows retry, "
                   "and cancels late ACK")
    {
    }

  private:
    void VerifyLostCandidatePrepUnblocksSiblingViaTrelocPrep()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell2 = 0;
        bool sat0ConnectedAt200 = false;
        uint32_t nonHoReconfigsBeforePrep = 0;
        uint32_t prepFailCount = 0;
        Time prepFailTime = Seconds(0);
        uint16_t prepFailCell = 0;
        uint32_t prepFailBeforeTimeout = 999;
        uint32_t sat1UeAt300 = 999;
        uint32_t sat2UeAt300 = 0;
        uint32_t prepFailAfterTimeout = 0;
        uint32_t nonHoReconfigsAfterTimeout = 0;
        bool sat0HasUeAfterTimeout = false;
        NrUeManager::State sat0StateAfterTimeout = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t sat1UeAfterTimeout = 999;
        uint32_t sat2UeAfterTimeout = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        uint32_t sat0UeCountAtEnd = 999;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0),
                                                    Vector(0.0, -2.6, 600000.0),
                                                    Vector(0.0, 2.6, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventD1");
            cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            sat0Rrc->SetAttribute("HandoverPreparationTimeoutDuration",
                                  TimeValue(MilliSeconds(150)));
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            // Drop all X2 messages arriving at Sat 1 from Sat 0 so Sat 1 never answers CHO prep.
            Ptr<PointToPointNetDevice> sat1X2Dev =
                FindX2P2pDevice(s.satNodes.Get(1), s.satNodes.Get(0));
            NS_TEST_ASSERT_MSG_NE(sat1X2Dev,
                                  nullptr,
                                  "Sat 1 X2 point-to-point device to Sat 0 must exist");
            Ptr<RateErrorModel> dropSat1Rx = CreateObject<RateErrorModel>();
            dropSat1Rx->SetUnit(RateErrorModel::ERROR_UNIT_PACKET);
            dropSat1Rx->SetRate(1.0);
            sat1X2Dev->SetReceiveErrorModel(dropSat1Rx);

            sat0Rrc->TraceConnectWithoutContext(
                "HandoverFailurePreparation",
                MakeBoundCallback(
                    +[](std::tuple<uint32_t*, Time*, uint16_t*> out,
                        uint64_t,
                        uint16_t,
                        uint16_t cid) {
                        ++(*std::get<0>(out));
                        *std::get<1>(out) = Simulator::Now();
                        *std::get<2>(out) = cid;
                    },
                    std::make_tuple(&prepFailCount, &prepFailTime, &prepFailCell)));

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            // Trigger CHO preparation at exact t = 200ms after initial attach completes.
            Simulator::Schedule(MilliSeconds(200), [&, cell1]() {
                const uint16_t ueRnti = s.ueDev->GetRrc()->GetRnti();
                sat0ConnectedAt200 =
                    sat0Rrc->HasUeManager(ueRnti) &&
                    (sat0Rrc->GetUeManager(ueRnti)->GetState() == NrUeManager::CONNECTED_NORMALLY);
                nonHoReconfigsBeforePrep = spy.nonHoReconfigCount;

                NrNtnChoAlgorithm::CellNtnContext servCtx;
                servCtx.cellId = cell0;
                servCtx.satMob = s.satMobs[0];
                servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
                neigh1Ctx.cellId = cell1;
                neigh1Ctx.satMob = s.satMobs[1];
                neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, -2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

                NrNtnChoAlgorithm::CellNtnContext neigh2Ctx;
                neigh2Ctx.cellId = cell2;
                neigh2Ctx.satMob = s.satMobs[2];
                neigh2Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh2Ctx);

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 300ms (100ms < 150ms TRELOCprep): must not time out prematurely.
            Simulator::Schedule(MilliSeconds(300), [&]() {
                prepFailBeforeTimeout = prepFailCount;
                sat1UeAt300 = sat1Rrc->GetUeMap().size();
                sat2UeAt300 = sat2Rrc->GetUeMap().size();
            });

            // t = 420ms (220ms > 150ms TRELOCprep): Sat 1 must have timed out and surviving
            // Sat 2 must be delivered to the UE; sever source Uu RRC DL.
            Simulator::Schedule(MilliSeconds(420), [&]() {
                prepFailAfterTimeout = prepFailCount;
                nonHoReconfigsAfterTimeout = spy.nonHoReconfigCount;
                const uint16_t ueRnti = s.ueDev->GetRrc()->GetRnti();
                sat0HasUeAfterTimeout = sat0Rrc->HasUeManager(ueRnti);
                if (sat0HasUeAfterTimeout)
                {
                    sat0StateAfterTimeout = sat0Rrc->GetUeManager(ueRnti)->GetState();
                }
                sat1UeAfterTimeout = sat1Rrc->GetUeMap().size();
                sat2UeAfterTimeout = sat2Rrc->GetUeMap().size();
                spy.dropAllReconfigs = true;
            });

            // t = 450ms: move UE East toward surviving candidate Sat 2.
            Simulator::Schedule(MilliSeconds(450), [mob = s.ueMob]() {
                mob->SetGeographicPosition(Vector(0.0, 2.10, 0.0));
            });

            Simulator::Stop(MilliSeconds(1000));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            sat0UeCountAtEnd = sat0Rrc->GetUeMap().size();
        }

        NS_TEST_EXPECT_MSG_EQ(sat0ConnectedAt200,
                              true,
                              "UE must reach CONNECTED_NORMALLY on Sat 0 before CHO prep");
        NS_TEST_EXPECT_MSG_EQ(prepFailBeforeTimeout,
                              0u,
                              "CHO TRELOCprep must not expire before 150ms duration");
        NS_TEST_EXPECT_MSG_EQ(sat1UeAt300,
                              0u,
                              "Unreachable Sat 1 must hold zero contexts when request is lost");
        NS_TEST_EXPECT_MSG_EQ(sat2UeAt300,
                              1u,
                              "Reachable sibling Sat 2 must admit CHO preparation promptly");
        NS_TEST_EXPECT_MSG_EQ(prepFailAfterTimeout,
                              1u,
                              "Unresponsive CHO candidate Sat 1 must trigger TRELOCprep "
                              "HandoverFailurePreparation once (TS 38.423 Sec. 8.2.1.3)");
        if (prepFailAfterTimeout > 0)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(prepFailTime,
                                        MilliSeconds(350),
                                        "CHO TRELOCprep must expire at or after t_prep + 150ms");
            NS_TEST_EXPECT_MSG_EQ(prepFailCell,
                                  cell0,
                                  "HandoverFailurePreparation must report source cell0");
        }
        NS_TEST_EXPECT_MSG_GT(nonHoReconfigsAfterTimeout,
                              nonHoReconfigsBeforePrep,
                              "Surviving admitted candidate Sat 2 must be delivered in "
                              "conditionalReconfiguration (no head-of-line deadlock)");
        NS_TEST_EXPECT_MSG_EQ(sat0HasUeAfterTimeout,
                              true,
                              "Source Sat 0 must retain UE context after CHO TRELOCprep expiry");
        NS_TEST_EXPECT_MSG_EQ(sat0StateAfterTimeout,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Source Sat 0 must return to CONNECTED_NORMALLY after delivering "
                              "surviving candidate Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat1UeAfterTimeout, 0u, "Timed-out Sat 1 must hold zero contexts");
        NS_TEST_EXPECT_MSG_EQ(sat2UeAfterTimeout,
                              1u,
                              "Surviving sibling Sat 2 must remain prepared after Sat 1 timeout");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must autonomously execute CHO to surviving Sat 2 despite "
                              "severed source RRC DL");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "Autonomous CHO to surviving Sat 2 must complete");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell2, "UE must hand over to surviving sibling Sat 2");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell2, "UE serving cell must be Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat0UeCountAtEnd,
                              0u,
                              "Source Sat 0 must release UE context upon CHO completion");
        NS_TEST_EXPECT_MSG_EQ(prepFailCount,
                              1u,
                              "Admitted candidate Sat 2 must cancel its TRELOCprep timer on ACK "
                              "(TS 38.423 Sec. 8.2.1.2)");
    }

    void VerifyTimedOutCandidateEvictedAndRePreparedAfterLinkRecovery()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint32_t nonHoReconfigsBeforePrep = 0;
        uint32_t prepFailCount = 0;
        uint32_t prepFailAfterFirstTimeout = 0;
        uint32_t sat1UeAfterFirstTimeout = 999;
        uint32_t sat1UeAfterRetry = 0;
        uint32_t nonHoReconfigsAfterRetry = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, 0.0, 600000.0), Vector(0.0, 2.6, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventD1");
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            sat0Rrc->SetAttribute("HandoverPreparationTimeoutDuration",
                                  TimeValue(MilliSeconds(150)));
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            Ptr<PointToPointNetDevice> sat1X2Dev =
                FindX2P2pDevice(s.satNodes.Get(1), s.satNodes.Get(0));
            NS_TEST_ASSERT_MSG_NE(sat1X2Dev,
                                  nullptr,
                                  "Sat 1 X2 point-to-point device to Sat 0 must exist");
            Ptr<RateErrorModel> dropSat1Rx = CreateObject<RateErrorModel>();
            dropSat1Rx->SetUnit(RateErrorModel::ERROR_UNIT_PACKET);
            dropSat1Rx->SetRate(1.0);
            sat1X2Dev->SetReceiveErrorModel(dropSat1Rx);

            sat0Rrc->TraceConnectWithoutContext(
                "HandoverFailurePreparation",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &prepFailCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            // t = 200ms: first CHO preparation attempt to Sat 1 fails silently on the wire.
            Simulator::Schedule(MilliSeconds(200), [&]() {
                nonHoReconfigsBeforePrep = spy.nonHoReconfigCount;

                NrNtnChoAlgorithm::CellNtnContext servCtx;
                servCtx.cellId = cell0;
                servCtx.satMob = s.satMobs[0];
                servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
                neigh1Ctx.cellId = cell1;
                neigh1Ctx.satMob = s.satMobs[1];
                neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 380ms (after 150ms TRELOCprep): restore X2 link and retry CHO preparation.
            Simulator::Schedule(MilliSeconds(380), [&, dropSat1Rx]() {
                prepFailAfterFirstTimeout = prepFailCount;
                sat1UeAfterFirstTimeout = sat1Rrc->GetUeMap().size();
                dropSat1Rx->Disable();
                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 480ms: Sat 1 must now be prepared and delivered; sever source RRC DL.
            Simulator::Schedule(MilliSeconds(480), [&]() {
                sat1UeAfterRetry = sat1Rrc->GetUeMap().size();
                nonHoReconfigsAfterRetry = spy.nonHoReconfigCount;
                spy.dropAllReconfigs = true;
            });

            // t = 500ms: move UE East toward Sat 1 to execute autonomous CHO.
            Simulator::Schedule(MilliSeconds(500), [mob = s.ueMob]() {
                mob->SetGeographicPosition(Vector(0.0, 2.10, 0.0));
            });

            Simulator::Stop(MilliSeconds(1050));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
        }

        NS_TEST_EXPECT_MSG_EQ(prepFailAfterFirstTimeout,
                              1u,
                              "First unanswered CHO preparation must expire via TRELOCprep");
        NS_TEST_EXPECT_MSG_EQ(sat1UeAfterFirstTimeout,
                              0u,
                              "Sat 1 must hold zero contexts while X2 request was dropped");
        NS_TEST_EXPECT_MSG_EQ(sat1UeAfterRetry,
                              1u,
                              "TRELOCprep expiry must evict timed-out candidate from "
                              "m_choCandidates so retry re-prepares Sat 1 once X2 recovers");
        NS_TEST_EXPECT_MSG_GT(nonHoReconfigsAfterRetry,
                              nonHoReconfigsBeforePrep,
                              "Re-prepared candidate Sat 1 must be delivered to the UE");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must autonomously execute CHO to re-prepared Sat 1");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "CHO to re-prepared Sat 1 must complete");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell1, "UE must hand over to re-prepared Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, "UE serving cell must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(prepFailCount,
                              1u,
                              "Second successful preparation must stop its TRELOCprep timer");
    }

    void VerifyLateChoAckAfterTrelocPrepCancelsTargetContext()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell2 = 0;
        uint32_t nonHoReconfigsBeforePrep = 0;
        uint32_t prepFailCount = 0;
        uint32_t prepFailAt400 = 0;
        uint32_t sat1UeAt400 = 0;
        uint32_t sat2UeAt400 = 0;
        uint32_t nonHoReconfigsAt400 = 0;
        uint32_t sat1UeAt620 = 999;
        uint32_t sat2UeAt620 = 0;
        uint32_t nonHoReconfigsAt620 = 999;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        uint32_t sat0UeCountAtEnd = 999;
        uint32_t sat1UeCountAtEnd = 999;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0),
                                                    Vector(0.0, -2.6, 600000.0),
                                                    Vector(0.0, 2.6, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventD1");
            cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            sat0Rrc->SetAttribute("HandoverPreparationTimeoutDuration",
                                  TimeValue(MilliSeconds(150)));
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            // Configure Sat 0 <-> Sat 1 X2 one-way delay = 120ms (240ms RTT > 150ms TRELOCprep)
            // while Sat 0 <-> Sat 2 remains 0ms. Sat 1 admits at t=320ms, TRELOCprep expires at
            // t=350ms, late ACK arrives at Sat 0 at t=440ms, and cancel reaches Sat 1 at t=560ms.
            Ptr<PointToPointNetDevice> sat0ToSat1Dev =
                FindX2P2pDevice(s.satNodes.Get(0), s.satNodes.Get(1));
            NS_TEST_ASSERT_MSG_NE(sat0ToSat1Dev,
                                  nullptr,
                                  "Sat 0 X2 point-to-point device to Sat 1 must exist");
            Ptr<PointToPointChannel> sat0Sat1Ch =
                DynamicCast<PointToPointChannel>(sat0ToSat1Dev->GetChannel());
            NS_TEST_ASSERT_MSG_NE(sat0Sat1Ch, nullptr, "Sat 0 <-> Sat 1 X2 channel must exist");
            sat0Sat1Ch->SetAttribute("Delay", TimeValue(MilliSeconds(120)));

            sat0Rrc->TraceConnectWithoutContext(
                "HandoverFailurePreparation",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &prepFailCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            Simulator::Schedule(MilliSeconds(200), [&, cell1]() {
                nonHoReconfigsBeforePrep = spy.nonHoReconfigCount;

                NrNtnChoAlgorithm::CellNtnContext servCtx;
                servCtx.cellId = cell0;
                servCtx.satMob = s.satMobs[0];
                servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
                neigh1Ctx.cellId = cell1;
                neigh1Ctx.satMob = s.satMobs[1];
                neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, -2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

                NrNtnChoAlgorithm::CellNtnContext neigh2Ctx;
                neigh2Ctx.cellId = cell2;
                neigh2Ctx.satMob = s.satMobs[2];
                neigh2Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh2Ctx);

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 400ms (after 350ms TRELOCprep, before 440ms late ACK).
            Simulator::Schedule(MilliSeconds(400), [&]() {
                prepFailAt400 = prepFailCount;
                sat1UeAt400 = sat1Rrc->GetUeMap().size();
                sat2UeAt400 = sat2Rrc->GetUeMap().size();
                nonHoReconfigsAt400 = spy.nonHoReconfigCount;
            });

            // t = 620ms (after 440ms late ACK + 120ms X2 HANDOVER CANCEL delivery = 560ms).
            Simulator::Schedule(MilliSeconds(620), [&]() {
                sat1UeAt620 = sat1Rrc->GetUeMap().size();
                sat2UeAt620 = sat2Rrc->GetUeMap().size();
                nonHoReconfigsAt620 = spy.nonHoReconfigCount;
                spy.dropAllReconfigs = true;
            });

            // t = 640ms: move UE East toward surviving Sat 2.
            Simulator::Schedule(MilliSeconds(640), [mob = s.ueMob]() {
                mob->SetGeographicPosition(Vector(0.0, 2.10, 0.0));
            });

            Simulator::Stop(MilliSeconds(1200));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            sat0UeCountAtEnd = sat0Rrc->GetUeMap().size();
            sat1UeCountAtEnd = sat1Rrc->GetUeMap().size();
        }

        NS_TEST_EXPECT_MSG_EQ(sat1UeAt400,
                              1u,
                              "Slow X2 HANDOVER REQUEST must have created a HANDOVER_JOINING "
                              "context on Sat 1 before TRELOCprep expiry");
        NS_TEST_EXPECT_MSG_EQ(prepFailAt400,
                              1u,
                              "Slow Sat 1 preparation exceeding TRELOCprep must time out once");
        NS_TEST_EXPECT_MSG_EQ(sat2UeAt400, 1u, "Fast sibling Sat 2 must remain prepared");
        NS_TEST_EXPECT_MSG_GT(nonHoReconfigsAt400,
                              nonHoReconfigsBeforePrep,
                              "Surviving Sat 2 must be delivered after slow Sat 1 times out");
        NS_TEST_EXPECT_MSG_EQ(sat1UeAt620,
                              0u,
                              "Late CHO X2 HANDOVER REQUEST ACK arriving after TRELOCprep expiry "
                              "must be cancelled via X2 HANDOVER CANCEL so Sat 1 does not leak "
                              "its HANDOVER_JOINING context (TS 38.423 Sec. 8.2.1.3)");
        NS_TEST_EXPECT_MSG_EQ(sat2UeAt620,
                              1u,
                              "Cancelling late Sat 1 ACK must preserve surviving sibling Sat 2");
        NS_TEST_EXPECT_MSG_EQ(nonHoReconfigsAt620,
                              nonHoReconfigsAt400,
                              "Late timed-out Sat 1 ACK must not trigger a new CHO delivery");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must autonomously execute CHO to surviving Sat 2");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "CHO to surviving Sat 2 must complete");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell2, "UE must complete CHO on Sat 2");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell2, "UE serving cell must be Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat0UeCountAtEnd,
                              0u,
                              "Source Sat 0 must release UE context upon CHO completion");
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAtEnd,
                              0u,
                              "Sat 1 must retain zero leaked UE contexts at end of simulation");
    }

    void DoRun() override
    {
        VerifyLostCandidatePrepUnblocksSiblingViaTrelocPrep();
        VerifyTimedOutCandidateEvictedAndRePreparedAfterLinkRecovery();
        VerifyLateChoAckAfterTrelocPrepCancelsTargetContext();
    }
};

// -----------------------------------------------------------------------------
// Case 9: Dynamic ISL NrEpcX2::RemoveX2Interface Safety (No NS_ASSERT Crash)
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify dynamic NTN ISL teardown via NrEpcX2::RemoveX2Interface():
 *        (A) All 9 NrEpcX2SapProvider send primitives targeting a removed remote cell ID drop
 *            gracefully without hitting unconditional NS_ASSERT_MSG aborts, in-flight X2-C and
 *            X2-U packets arriving after removal do not crash, and re-adding the ISL restores
 *            live X2 messaging;
 *        (B) Removing Sat 0 <-> Sat 1 ISL before CHO preparation does not crash
 *            DoSendHandoverRequest and still allows surviving sibling Sat 2 to be delivered and
 *            executed autonomously;
 *        (C) Removing Sat 0 <-> Sat 1 ISL after multi-candidate CHO preparation does not crash
 *            DoSendHandoverCancel when CHO completes to Sat 2;
 *        (D) Removing Sat 0 <-> Sat 1 ISL after CHO delivery does not crash
 *            DoSendUeContextRelease when UE completes autonomous CHO on target Sat 1.
 */
class NrNtnChoDynamicIslRemoveX2TestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoDynamicIslRemoveX2TestCase()
        : TestCase("Dynamic ISL NrEpcX2::RemoveX2Interface drops sends gracefully without "
                   "NS_ASSERT crash")
    {
    }

  private:
    void VerifyAllX2SendPrimitivesSurviveRemoveX2Interface()
    {
        SpyEpcX2SapUser spyA;
        SpyEpcX2SapUser spyB;
        constexpr uint16_t cellA = 11;
        constexpr uint16_t cellB = 22;
        bool hasBeforeRemove = false;
        bool hasAfterRemove = true;
        bool hasAfterReadd = false;
        uint32_t spyAHoReqAfterInflight = 999;
        uint32_t spyAUeDataAfterInflight = 999;

        {
            Config::Reset();
            NodeContainer nodes;
            nodes.Create(2);
            InternetStackHelper internet;
            internet.Install(nodes);

            PointToPointHelper p2p;
            p2p.SetDeviceAttribute("DataRate", StringValue("10Gbps"));
            p2p.SetChannelAttribute("Delay", TimeValue(MilliSeconds(5)));
            NetDeviceContainer devs = p2p.Install(nodes);

            Ipv4AddressHelper ipv4;
            ipv4.SetBase("10.88.0.0", "255.255.255.0");
            Ipv4InterfaceContainer ifaces = ipv4.Assign(devs);
            const Ipv4Address addrA = ifaces.GetAddress(0);
            const Ipv4Address addrB = ifaces.GetAddress(1);

            Ptr<NrEpcX2> x2A = CreateObject<NrEpcX2>();
            Ptr<NrEpcX2> x2B = CreateObject<NrEpcX2>();
            nodes.Get(0)->AggregateObject(x2A);
            nodes.Get(1)->AggregateObject(x2B);
            x2A->SetEpcX2SapUser(&spyA);
            x2B->SetEpcX2SapUser(&spyB);

            X2SapUserCleanupGuard cleanup({x2A, x2B});

            x2A->AddX2Interface(cellA, addrA, cellB, addrB);
            x2B->AddX2Interface(cellB, addrB, cellA, addrA);
            hasBeforeRemove = x2A->HasX2Interface(cellB);

            // t = 1ms: peer B transmits X2-C and X2-U packets toward A (arrive at t = 6ms).
            Simulator::Schedule(MilliSeconds(1), [x2B]() {
                NrEpcX2SapProvider::HandoverRequestParams hoReq{};
                hoReq.oldGnbUeX2apId = 7;
                hoReq.cause = NrEpcX2Sap::ConditionalHandover;
                hoReq.sourceCellId = cellB;
                hoReq.targetCellId = cellA;
                hoReq.mmeUeS1apId = 100;
                hoReq.ueAggregateMaxBitRateDownlink = 100000;
                hoReq.ueAggregateMaxBitRateUplink = 50000;
                hoReq.rrcContext = Create<Packet>(16);
                x2B->GetEpcX2SapProvider()->SendHandoverRequest(hoReq);

                NrEpcX2SapProvider::UeDataParams ueData{};
                ueData.sourceCellId = cellB;
                ueData.targetCellId = cellA;
                ueData.gtpTeid = 77;
                ueData.ueData = Create<Packet>(64);
                x2B->GetEpcX2SapProvider()->SendUeData(ueData);
            });

            // t = 3ms: tear down ISL on A while B's X2-C/X2-U packets are in flight.
            Simulator::Schedule(MilliSeconds(3), [&, x2A]() {
                x2A->RemoveX2Interface(cellB);
                x2A->RemoveX2Interface(cellB); // Idempotent second removal must be safe.
                hasAfterRemove = x2A->HasX2Interface(cellB);
            });

            // t = 4ms: exercise ALL 9 X2 SAP send primitives targeting removed peer cellB.
            Simulator::Schedule(MilliSeconds(4), [x2A]() {
                NrEpcX2SapProvider* sap = x2A->GetEpcX2SapProvider();

                NrEpcX2SapProvider::HandoverRequestParams hoReq{};
                hoReq.oldGnbUeX2apId = 1;
                hoReq.cause = NrEpcX2Sap::ConditionalHandover;
                hoReq.sourceCellId = cellA;
                hoReq.targetCellId = cellB;
                hoReq.mmeUeS1apId = 1;
                hoReq.ueAggregateMaxBitRateDownlink = 100000;
                hoReq.ueAggregateMaxBitRateUplink = 50000;
                hoReq.rrcContext = Create<Packet>(16);
                sap->SendHandoverRequest(hoReq);

                NrEpcX2SapProvider::HandoverRequestAckParams hoAck{};
                hoAck.oldGnbUeX2apId = 1;
                hoAck.newGnbUeX2apId = 2;
                hoAck.sourceCellId = cellB;
                hoAck.targetCellId = cellA;
                hoAck.rrcContext = Create<Packet>(16);
                sap->SendHandoverRequestAck(hoAck);

                NrEpcX2SapProvider::HandoverPreparationFailureParams prepFail{};
                prepFail.oldGnbUeX2apId = 1;
                prepFail.sourceCellId = cellB;
                prepFail.targetCellId = cellA;
                prepFail.cause = 0;
                prepFail.criticalityDiagnostics = 0;
                sap->SendHandoverPreparationFailure(prepFail);

                NrEpcX2SapProvider::SnStatusTransferParams snStatus{};
                snStatus.oldGnbUeX2apId = 1;
                snStatus.newGnbUeX2apId = 2;
                snStatus.sourceCellId = cellA;
                snStatus.targetCellId = cellB;
                sap->SendSnStatusTransfer(snStatus);

                NrEpcX2SapProvider::UeContextReleaseParams ctxRel{};
                ctxRel.oldGnbUeX2apId = 1;
                ctxRel.newGnbUeX2apId = 2;
                ctxRel.sourceCellId = cellB;
                ctxRel.targetCellId = cellA;
                sap->SendUeContextRelease(ctxRel);

                NrEpcX2SapProvider::LoadInformationParams loadInfo{};
                loadInfo.targetCellId = cellB;
                sap->SendLoadInformation(loadInfo);

                NrEpcX2SapProvider::ResourceStatusUpdateParams resStatus{};
                resStatus.targetCellId = cellB;
                resStatus.gnb1MeasurementId = 1;
                resStatus.gnb2MeasurementId = 2;
                sap->SendResourceStatusUpdate(resStatus);

                NrEpcX2SapProvider::UeDataParams ueData{};
                ueData.sourceCellId = cellA;
                ueData.targetCellId = cellB;
                ueData.gtpTeid = 42;
                ueData.ueData = Create<Packet>(64);
                sap->SendUeData(ueData);

                NrEpcX2SapProvider::HandoverCancelParams hoCancel{};
                hoCancel.oldGnbUeX2apId = 1;
                hoCancel.newGnbUeX2apId = 2;
                hoCancel.sourceCellId = cellA;
                hoCancel.targetCellId = cellB;
                hoCancel.cause = NrEpcX2Sap::ConditionalHandover;
                sap->SendHandoverCancel(hoCancel);
            });

            // t = 12ms: confirm in-flight packets arriving at t = 6ms were dropped cleanly.
            Simulator::Schedule(MilliSeconds(12), [&]() {
                spyAHoReqAfterInflight = spyA.hoReqCount;
                spyAUeDataAfterInflight = spyA.ueDataCount;
            });

            // t = 15ms: re-establish ISL on A and confirm live X2 delivery to B resumes.
            Simulator::Schedule(MilliSeconds(15), [&, x2A, addrA, addrB]() {
                x2A->AddX2Interface(cellA, addrA, cellB, addrB);
                hasAfterReadd = x2A->HasX2Interface(cellB);

                NrEpcX2SapProvider::HandoverRequestParams hoReq{};
                hoReq.oldGnbUeX2apId = 9;
                hoReq.cause = NrEpcX2Sap::ConditionalHandover;
                hoReq.sourceCellId = cellA;
                hoReq.targetCellId = cellB;
                hoReq.mmeUeS1apId = 200;
                hoReq.ueAggregateMaxBitRateDownlink = 100000;
                hoReq.ueAggregateMaxBitRateUplink = 50000;
                hoReq.rrcContext = Create<Packet>(16);
                x2A->GetEpcX2SapProvider()->SendHandoverRequest(hoReq);
            });

            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(hasBeforeRemove, true, "X2 interface to cellB must start active");
        NS_TEST_EXPECT_MSG_EQ(hasAfterRemove,
                              false,
                              "RemoveX2Interface must remove cellB mapping");
        NS_TEST_EXPECT_MSG_EQ(spyAHoReqAfterInflight,
                              0u,
                              "In-flight X2-C message must not be delivered after removal");
        NS_TEST_EXPECT_MSG_EQ(spyAUeDataAfterInflight,
                              0u,
                              "In-flight X2-U packet must not be delivered after removal");
        NS_TEST_EXPECT_MSG_EQ(hasAfterReadd,
                              true,
                              "Re-adding dynamic ISL via AddX2Interface must succeed");
        NS_TEST_EXPECT_MSG_EQ(spyB.hoReqCount,
                              1u,
                              "Peer B must receive only the post-recovery X2 HANDOVER REQUEST");
        NS_TEST_EXPECT_MSG_EQ(spyB.lastHoReqSourceCell,
                              cellA,
                              "Post-recovery X2 HANDOVER REQUEST must carry source cellA");
        NS_TEST_EXPECT_MSG_EQ(spyB.lastHoReqTargetCell,
                              cellB,
                              "Post-recovery X2 HANDOVER REQUEST must carry target cellB");
    }

    void VerifyChoPrepSurvivesDynamicIslRemovalBeforePreparation()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell2 = 0;
        bool hasSat1X2AfterRemoval = true;
        bool hasSat2X2AfterRemoval = false;
        uint32_t nonHoReconfigsBeforePrep = 0;
        uint32_t nonHoReconfigsAfterTimeout = 0;
        bool sat0HasUeAfterTimeout = false;
        NrUeManager::State sat0StateAfterTimeout = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t sat1UeAfterTimeout = 999;
        uint32_t sat2UeAfterTimeout = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        uint32_t sat0UeCountAtEnd = 999;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0),
                                                    Vector(0.0, -2.6, 600000.0),
                                                    Vector(0.0, 2.6, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventD1");
            cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrEpcX2> sat1X2 = s.satNodes.Get(1)->GetObject<NrEpcX2>();
            NS_TEST_ASSERT_MSG_NE(sat0X2, nullptr, "Sat 0 must have NrEpcX2 aggregated");
            NS_TEST_ASSERT_MSG_NE(sat1X2, nullptr, "Sat 1 must have NrEpcX2 aggregated");

            sat0Rrc->SetAttribute("HandoverPreparationTimeoutDuration",
                                  TimeValue(MilliSeconds(150)));
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            // t = 180ms: dynamically shut down Sat 0 <-> Sat 1 ISL prior to CHO preparation.
            Simulator::Schedule(MilliSeconds(180), [&, sat0X2, sat1X2, cell1]() {
                sat0X2->RemoveX2Interface(cell1);
                sat1X2->RemoveX2Interface(cell0);
                hasSat1X2AfterRemoval = sat0X2->HasX2Interface(cell1);
                hasSat2X2AfterRemoval = sat0X2->HasX2Interface(cell2);
            });

            // t = 200ms: CHO preparation attempts both Sat 1 (removed ISL) and Sat 2 (live ISL).
            Simulator::Schedule(MilliSeconds(200), [&, cell1]() {
                nonHoReconfigsBeforePrep = spy.nonHoReconfigCount;

                NrNtnChoAlgorithm::CellNtnContext servCtx;
                servCtx.cellId = cell0;
                servCtx.satMob = s.satMobs[0];
                servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
                neigh1Ctx.cellId = cell1;
                neigh1Ctx.satMob = s.satMobs[1];
                neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, -2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

                NrNtnChoAlgorithm::CellNtnContext neigh2Ctx;
                neigh2Ctx.cellId = cell2;
                neigh2Ctx.satMob = s.satMobs[2];
                neigh2Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh2Ctx);

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 420ms: Sat 2 must be delivered to UE despite Sat 1 ISL teardown; sever RRC DL.
            Simulator::Schedule(MilliSeconds(420), [&]() {
                nonHoReconfigsAfterTimeout = spy.nonHoReconfigCount;
                const uint16_t ueRnti = s.ueDev->GetRrc()->GetRnti();
                sat0HasUeAfterTimeout = sat0Rrc->HasUeManager(ueRnti);
                if (sat0HasUeAfterTimeout)
                {
                    sat0StateAfterTimeout = sat0Rrc->GetUeManager(ueRnti)->GetState();
                }
                sat1UeAfterTimeout = sat1Rrc->GetUeMap().size();
                sat2UeAfterTimeout = sat2Rrc->GetUeMap().size();
                spy.dropAllReconfigs = true;
            });

            Simulator::Schedule(MilliSeconds(450), [mob = s.ueMob]() {
                mob->SetGeographicPosition(Vector(0.0, 2.10, 0.0));
            });

            Simulator::Stop(MilliSeconds(1000));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            sat0UeCountAtEnd = sat0Rrc->GetUeMap().size();
        }

        NS_TEST_EXPECT_MSG_EQ(hasSat1X2AfterRemoval,
                              false,
                              "Sat 0 X2 interface to Sat 1 must be removed");
        NS_TEST_EXPECT_MSG_EQ(hasSat2X2AfterRemoval,
                              true,
                              "Sat 0 X2 interface to Sat 2 must remain active");
        NS_TEST_EXPECT_MSG_GT(nonHoReconfigsAfterTimeout,
                              nonHoReconfigsBeforePrep,
                              "Surviving sibling Sat 2 must be delivered after Sat 1 ISL removal");
        NS_TEST_EXPECT_MSG_EQ(sat0HasUeAfterTimeout,
                              true,
                              "Source Sat 0 must keep UE connected after Sat 1 ISL removal");
        NS_TEST_EXPECT_MSG_EQ(sat0StateAfterTimeout,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Source Sat 0 must remain CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_EQ(sat1UeAfterTimeout,
                              0u,
                              "Removed-ISL Sat 1 must hold zero prepared UE contexts");
        NS_TEST_EXPECT_MSG_EQ(sat2UeAfterTimeout,
                              1u,
                              "Surviving sibling Sat 2 must hold prepared UE context");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must autonomously execute CHO to surviving Sat 2");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "CHO to surviving Sat 2 must complete");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell2, "UE must complete CHO on Sat 2");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell2, "UE serving cell must be Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat0UeCountAtEnd,
                              0u,
                              "Source Sat 0 must release UE context upon CHO completion");
    }

    void VerifyChoCancelSurvivesDynamicIslRemovalAfterPreparation()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell2 = 0;
        uint32_t sat1UeAtPrep = 0;
        uint32_t sat2UeAtPrep = 0;
        uint32_t nonHoReconfigsAtPrep = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        uint32_t sat0UeCountAtEnd = 999;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0),
                                                    Vector(0.0, -2.6, 600000.0),
                                                    Vector(0.0, 2.6, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventD1");
            const uint16_t cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrEpcX2> sat1X2 = s.satNodes.Get(1)->GetObject<NrEpcX2>();
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
            neigh1Ctx.cellId = cell1;
            neigh1Ctx.satMob = s.satMobs[1];
            neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, -2.6, 0.0);
            s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

            NrNtnChoAlgorithm::CellNtnContext neigh2Ctx;
            neigh2Ctx.cellId = cell2;
            neigh2Ctx.satMob = s.satMobs[2];
            neigh2Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
            s.srcChoAlg->RegisterNeighborCell(neigh2Ctx);

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // t = 350ms: both candidates prepared; remove Sat 0 <-> Sat 1 ISL before CHO to Sat 2
            // so Sat 0's CancelAllChoCandidates(cell2) calls DoSendHandoverCancel on removed cell1.
            Simulator::Schedule(MilliSeconds(350), [&, sat0X2, sat1X2, cell0, cell1]() {
                sat1UeAtPrep = sat1Rrc->GetUeMap().size();
                sat2UeAtPrep = sat2Rrc->GetUeMap().size();
                nonHoReconfigsAtPrep = spy.nonHoReconfigCount;
                spy.dropAllReconfigs = true;
                sat0X2->RemoveX2Interface(cell1);
                sat1X2->RemoveX2Interface(cell0);
            });

            Simulator::Schedule(MilliSeconds(400), [mob = s.ueMob]() {
                mob->SetGeographicPosition(Vector(0.0, 2.10, 0.0));
            });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            sat0UeCountAtEnd = sat0Rrc->GetUeMap().size();
        }

        NS_TEST_EXPECT_MSG_EQ(sat1UeAtPrep, 1u, "Sat 1 must be prepared prior to ISL teardown");
        NS_TEST_EXPECT_MSG_EQ(sat2UeAtPrep, 1u, "Sat 2 must be prepared prior to ISL teardown");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(nonHoReconfigsAtPrep,
                                    2u,
                                    "CHO config must be delivered prior to ISL teardown");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount, 1u, "UE must execute autonomous CHO to Sat 2");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "CHO to Sat 2 must complete without crashing on sibling cancel");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell2, "UE must complete CHO on Sat 2");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell2, "UE serving cell must be Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat0UeCountAtEnd,
                              0u,
                              "Source Sat 0 must release UE context cleanly despite removed Sat 1 "
                              "ISL during CancelAllChoCandidates");
    }

    void VerifyChoUeContextReleaseSurvivesDynamicIslRemovalAfterDelivery()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell1 = 0;
        uint32_t sat1UeAtPrep = 0;
        uint32_t nonHoReconfigsAtPrep = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");
            const uint16_t cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrEpcX2> sat1X2 = s.satNodes.Get(1)->GetObject<NrEpcX2>();
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(750);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            Simulator::Schedule(MilliSeconds(200), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // t = 350ms (before t1Threshold = 550ms): sever source RRC DL AND tear down Sat 0 <->
            // Sat 1 ISL so target Sat 1 calls DoSendUeContextRelease on removed cell0 upon CHO.
            Simulator::Schedule(MilliSeconds(350), [&, sat0X2, sat1X2, cell0]() {
                sat1UeAtPrep = sat1Rrc->GetUeMap().size();
                nonHoReconfigsAtPrep = spy.nonHoReconfigCount;
                spy.dropAllReconfigs = true;
                sat0X2->RemoveX2Interface(cell1);
                sat1X2->RemoveX2Interface(cell0);
            });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            ueFinalState = s.ueDev->GetRrc()->GetState();
        }

        NS_TEST_EXPECT_MSG_EQ(sat1UeAtPrep, 1u, "Sat 1 must be prepared prior to ISL teardown");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(nonHoReconfigsAtPrep,
                                    2u,
                                    "CHO config must be delivered prior to ISL teardown");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount, 1u, "UE must autonomously execute T1 CHO to Sat 1");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "Target Sat 1 must complete CHO without NS_ASSERT crash on "
                              "DoSendUeContextRelease after RemoveX2Interface");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell1, "UE must complete CHO on Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, "UE serving cell must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must reach CONNECTED_NORMALLY on target Sat 1");
    }

    void DoRun() override
    {
        VerifyAllX2SendPrimitivesSurviveRemoveX2Interface();
        VerifyChoPrepSurvivesDynamicIslRemovalBeforePreparation();
        VerifyChoCancelSurvivesDynamicIslRemovalAfterPreparation();
        VerifyChoUeContextReleaseSurvivesDynamicIslRemovalAfterDelivery();
    }
};

// -----------------------------------------------------------------------------
// Case 10: Post-HO / CHO NrNtnTimingAdvance m_taCommon & m_ephemeris Retargeting
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Standalone 2-hop NTN propagation delay model adding a per-satellite one-way
 *        feeder-link delay to the ECEF service-link speed-of-light delay.
 */
class TestTwoHopFeederDelayModel : public PropagationDelayModel
{
  public:
    /**
     * @brief Configure the one-way feeder-link delay for a given satellite mobility model.
     *
     * @param satMob Satellite mobility model pointer.
     * @param oneWayDelay One-way feeder-link propagation delay.
     */
    void SetFeederOneWayDelay(Ptr<const MobilityModel> satMob, Time oneWayDelay)
    {
        m_feederOneWay[PeekPointer(satMob)] = oneWayDelay;
    }

    /**
     * @brief Compute one-way delay between @p a and @p b (service link + feeder link if any).
     *
     * @param a First endpoint mobility model.
     * @param b Second endpoint mobility model.
     * @return Total one-way propagation delay.
     */
    Time GetDelay(Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
    {
        const double distM =
            CalculateDistance(nr_ntn::GetEcefPosition(a), nr_ntn::GetEcefPosition(b));
        Time total = Seconds(distM / nr_ntn::SPEED_OF_LIGHT_MPS);
        if (auto it = m_feederOneWay.find(PeekPointer(a)); it != m_feederOneWay.end())
        {
            total += it->second;
        }
        else if (auto it = m_feederOneWay.find(PeekPointer(b)); it != m_feederOneWay.end())
        {
            total += it->second;
        }
        return total;
    }

  private:
    int64_t DoAssignStreams(int64_t /*stream*/) override
    {
        return 0;
    }

    std::map<const MobilityModel*, Time> m_feederOneWay; ///< Per-satellite one-way feeder delay
};

/**
 * @ingroup tests
 * @brief Bundle of installed 2-satellite NTN handover/CHO scenario objects for TA retargeting.
 */
struct NtnTaRetargetScenario
{
    NodeContainer satNodes;                            ///< Satellite gNB nodes (Sat 0, Sat 1)
    NodeContainer ueNodes;                             ///< Ground UE node container (1 UE)
    NetDeviceContainer gnbDevs;                        ///< Installed gNB net devices
    NetDeviceContainer ueDevs;                         ///< Installed UE net devices
    Ptr<NrHelper> nrHelper;                            ///< NR helper instance
    Ptr<NrPointToPointEpcHelper> epcHelper;            ///< EPC helper instance
    Ptr<IdealBeamformingHelper> bfHelper;              ///< Ideal beamforming helper
    Ptr<TestTwoHopFeederDelayModel> delayModel;        ///< Standalone 2-hop feeder delay model
    Ptr<GeocentricEcefMobilityModel> sat0Mob;          ///< Source satellite ECEF mobility
    Ptr<GeocentricEcefMobilityModel> sat1Mob;          ///< Target satellite ECEF mobility
    Ptr<GeocentricEcefMobilityModel> ueMob;            ///< Ground UE ECEF mobility
    Ptr<NrGnbNetDevice> gnb0Dev;                       ///< Source satellite gNB net device
    Ptr<NrGnbNetDevice> gnb1Dev;                       ///< Target satellite gNB net device
    Ptr<NrUeNetDevice> ueDev;                          ///< Ground UE net device
    Ptr<NrNtnTimingAdvance> ueTaDl;                    ///< UE BWP 0 (DL) NTN TA manager
    Ptr<NrNtnTimingAdvance> ueTaUl;                    ///< UE BWP 1 (UL) NTN TA manager
    Ptr<NrNtnChoAlgorithm> srcChoAlg;                  ///< Source gNB CHO algorithm instance
    Ptr<Node> remoteHost;                              ///< EPC remote host node
    Ipv4Address remoteHostAddr;                        ///< EPC remote host IPv4 address
    uint16_t cell0{0};                                 ///< Source cell ID
    uint16_t cell1{0};                                 ///< Target cell ID
};

/**
 * @ingroup tests
 * @brief Build a deterministic 2-satellite NTN HO/CHO scenario with configurable 2-hop
 *        feeder delays, per-cell K_offset, open-loop TA mode, RACH-less HO, and per-BWP TA.
 *
 * @param sat0FeederOneWay One-way feeder-link delay for source Sat 0.
 * @param sat1FeederOneWay One-way feeder-link delay for target Sat 1.
 * @param sat0KoffsetSlots Cell-specific K_offset [slots] for source Sat 0.
 * @param sat1KoffsetSlots Cell-specific K_offset [slots] for target Sat 1.
 * @param useIdealOpenLoopTa Value for NrNtnTimingAdvance::UseIdealOpenLoopTa attribute.
 * @param enableRachLessHo If true, enable RACH-less handover on gNB and UE RRC.
 * @param distinctPerBwpTa If true, attach distinct NrNtnTimingAdvance objects to BWP 0 and BWP 1.
 * @return Populated NtnTaRetargetScenario with UE attached to Sat 0 and X2 between Sat 0 and Sat 1.
 */
NtnTaRetargetScenario
BuildNtnTaRetargetScenario(Time sat0FeederOneWay,
                           Time sat1FeederOneWay,
                           uint32_t sat0KoffsetSlots,
                           uint32_t sat1KoffsetSlots,
                           bool useIdealOpenLoopTa,
                           bool enableRachLessHo,
                           bool distinctPerBwpTa = false)
{
    Config::Reset();
    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);
    Config::SetDefault("ns3::NrUePhy::UeMeasurementsFilterPeriod", TimeValue(MilliSeconds(200)));
    Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(Seconds(5)));
    Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                       TimeValue(MilliSeconds(300)));
    Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                       TimeValue(MilliSeconds(400)));
    Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(MilliSeconds(500)));
    Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset", TimeValue(MilliSeconds(300)));
    Config::SetDefault("ns3::NrGnbRrc::EnableRachLessHandover", BooleanValue(enableRachLessHo));
    Config::SetDefault("ns3::NrUeRrc::EnableRachLessHandover", BooleanValue(enableRachLessHo));

    NtnTaRetargetScenario s;
    s.satNodes.Create(2);
    s.sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
    s.sat0Mob->SetGeographicPosition(Vector(0.0, -10.0, 600000.0));
    s.satNodes.Get(0)->AggregateObject(s.sat0Mob);

    s.sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
    s.sat1Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
    s.satNodes.Get(1)->AggregateObject(s.sat1Mob);

    s.ueNodes.Create(1);
    s.ueMob = CreateObject<GeocentricEcefMobilityModel>();
    s.ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
    s.ueNodes.Get(0)->AggregateObject(s.ueMob);

    s.delayModel = CreateObject<TestTwoHopFeederDelayModel>();
    s.delayModel->SetFeederOneWayDelay(s.sat0Mob, sat0FeederOneWay);
    s.delayModel->SetFeederOneWayDelay(s.sat1Mob, sat1FeederOneWay);

    CcBwpCreator ccBwpCreator;
    OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
        CcBwpCreator::SimpleOperationBandConf(2.17e9, 10e6, 1));
    OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
        CcBwpCreator::SimpleOperationBandConf(1.98e9, 10e6, 1));
    Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
    chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
    chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
    chHelper->SetPropagationDelayModel(s.delayModel);
    chHelper->AssignChannelsToBands({bandDl, bandUl},
                                    NrChannelHelper::INIT_PROPAGATION |
                                        NrChannelHelper::INIT_FADING);
    auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

    s.epcHelper = CreateObject<NrPointToPointEpcHelper>();
    s.epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
    s.bfHelper = CreateObject<IdealBeamformingHelper>();
    s.bfHelper->SetAttribute("BeamformingMethod",
                             TypeIdValue(DirectPathBeamforming::GetTypeId()));

    s.nrHelper = CreateObject<NrHelper>();
    s.nrHelper->SetEpcHelper(s.epcHelper);
    s.nrHelper->SetBeamformingHelper(s.bfHelper);
    s.nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
    s.nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
    s.nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(64));
    s.nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
    s.nrHelper->SetGnbMacAttribute("NumberOfRaPreambles", UintegerValue(52));
    s.nrHelper->SetGnbMacAttribute("PreambleTransMax", UintegerValue(50));
    s.nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
    s.nrHelper->SetHandoverAlgorithmType("ns3::NrNtnChoAlgorithm");
    s.nrHelper->SetHandoverAlgorithmAttribute("TriggerMode", StringValue("CondEventT1"));

    s.nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
    s.nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
    s.nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
    s.nrHelper->SetGnbAntennaAttribute(
        "AntennaElement",
        PointerValue(
            CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));
    s.nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
    s.nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
    s.nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
    s.nrHelper->SetUeAntennaAttribute(
        "AntennaElement",
        PointerValue(
            CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));

    s.gnbDevs = s.nrHelper->InstallGnbDevice(s.satNodes, allBwps);
    s.ueDevs = s.nrHelper->InstallUeDevice(s.ueNodes, allBwps);
    s.gnb0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
    s.gnb1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
    s.ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));

    const uint32_t kOffsets[2] = {sat0KoffsetSlots, sat1KoffsetSlots};
    for (uint32_t g = 0; g < 2; ++g)
    {
        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(g));
        gnb->GetPhy(0)->SetAttribute("Numerology", UintegerValue(0));
        gnb->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnb->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsets[g]));
        gnb->GetPhy(1)->SetAttribute("Numerology", UintegerValue(0));
        gnb->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnb->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsets[g]));
        gnb->GetPhy(1)->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                       TimeValue(MicroSeconds(50)));
    }
    s.nrHelper->AddX2Interface(s.satNodes);

    s.ueTaDl = CreateObject<NrNtnTimingAdvance>();
    s.ueTaDl->SetAttribute("UseIdealOpenLoopTa", BooleanValue(useIdealOpenLoopTa));
    s.ueTaDl->SetUeMobility(s.ueMob);
    s.ueTaDl->SetSatelliteMobility(s.sat0Mob);
    s.ueTaDl->SetPropagationDelayModel(s.delayModel);
    if (distinctPerBwpTa)
    {
        s.ueTaUl = CreateObject<NrNtnTimingAdvance>();
        s.ueTaUl->SetAttribute("UseIdealOpenLoopTa", BooleanValue(useIdealOpenLoopTa));
        s.ueTaUl->SetUeMobility(s.ueMob);
        s.ueTaUl->SetSatelliteMobility(s.sat0Mob);
        s.ueTaUl->SetPropagationDelayModel(s.delayModel);
    }
    else
    {
        s.ueTaUl = s.ueTaDl;
    }
    s.ueDev->GetPhy(0)->SetNtnTimingAdvance(s.ueTaDl);
    s.ueDev->GetPhy(1)->SetNtnTimingAdvance(s.ueTaUl);

    auto [remoteHost, remoteHostAddr] =
        s.epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
    s.remoteHost = remoteHost;
    s.remoteHostAddr = remoteHostAddr;

    InternetStackHelper internet;
    internet.Install(s.ueNodes);
    s.epcHelper->AssignUeIpv4Address(s.ueDevs);
    s.nrHelper->AttachToGnb(s.ueDevs.Get(0), s.gnbDevs.Get(0));

    s.cell0 = s.gnb0Dev->GetCellId();
    s.cell1 = s.gnb1Dev->GetCellId();

    PointerValue pv;
    s.gnbDevs.Get(0)->GetAttribute("NrHandoverAlgorithm", pv);
    s.srcChoAlg = pv.Get<NrNtnChoAlgorithm>();
    return s;
}

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 Sec. 5.3.5.5.2 (ReconfigurationWithSync, ntn-Config-r17) and
 *        TS 38.213 Sec. 4.2 NTN Timing Advance retargeting in
 *        NrUeRrc::RetargetNtnTimingAdvanceToCell across handover and CHO:
 *        (A) Autonomous CondEventT1 CHO from transparent NTN source to transparent NTN target
 *            with distinct common TA polynomial, ephemeris position/velocity/epoch/validity,
 *            and no post-HO over-the-air SIB19 immediately retargets m_taCommon and m_ephemeris,
 *            recovers UL sync validity from an expired source ephemeris, resets closed-loop N_TA
 *            while preserving N_TA_offset, and sustains post-HO UL sync and UL UDP delivery;
 *        (B) Reactive X2 handover from SIB19-broadcasting NTN source to a target cell without
 *            SIB19 (UseIdealOpenLoopTa=false) clears stale m_taCommon and m_ephemeris across
 *            all per-BWP NrNtnTimingAdvance instances so IsUlSyncValid() becomes false and
 *            GetCommonTa() becomes zero;
 *        (C) Reactive X2 handover in ideal open-loop mode (UseIdealOpenLoopTa=true) to a target
 *            cell without SIB19 clears stale m_taCommon so the 2-hop delay-model branch
 *            produces zero residual TA error;
 *        (D) RACH-less autonomous CHO from transparent NTN (taCommon > 0) to regenerative NTN
 *            (HasSib19() == true with taCommonSec == 0) immediately zeroes m_taCommon, loads
 *            target ephemeris, and sustains zero-RACH post-HO UL UDP delivery.
 */
class NrNtnHoChoTaRetargetingTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnHoChoTaRetargetingTestCase()
        : TestCase("NrUeRrc::RetargetNtnTimingAdvanceToCell updates and clears m_taCommon and "
                   "m_ephemeris on HO and CHO (TS 38.331 Sec. 5.3.5.5.2, TS 38.213 Sec. 4.2)")
    {
    }

  private:
    /**
     * @brief Evaluate quadratic common TA polynomial at offset @p dtSec from epoch.
     *
     * @param ta0 Common TA at epoch [s].
     * @param drift First derivative [s/s].
     * @param driftVar Second derivative [s/s^2].
     * @param dtSec Elapsed time since epoch [s].
     * @return Evaluated common TA [s].
     */
    static double EvalCommonTaPoly(double ta0, double drift, double driftVar, double dtSec)
    {
        return std::max(0.0, ta0 + drift * dtSec + 0.5 * driftVar * dtSec * dtSec);
    }

    /**
     * @brief Sub-test A: Autonomous CondEventT1 CHO between two transparent NTN satellites
     *        with distinct SIB19 common TA polynomials and ephemerides (no post-HO SIB19 RX).
     */
    void VerifyChoRetargetsTargetSib19TaCommonAndEphemeris()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

        uint32_t sib19RxAtHoStart = 0;
        uint32_t sib19RxAtHo = 0;
        uint32_t sib19RxAtEnd = 0;
        bool validAt350Ms = false;
        bool validAt500MsBeforeHo = true;
        Time commonAt350Ms;

        bool capturedAtHo = false;
        Time hoTime = Seconds(0);
        Time oneWayAtHo;
        Time commonAtHo;
        Time commonPlus100AtHo;
        Time commonPlus200AtHo;
        Time ueSpecAtHo;
        Time ueSpecPlus100AtHo;
        Time totalTaAtHo;
        Time residualAtHo;
        uint32_t nTaOffsetAtHo = 0;
        bool validAtHo = false;
        bool validAt650Ms = false;
        bool validAt750Ms = true;

        bool targetHasReportedTa = false;
        Time targetReportedTa;
        uint64_t ulRxBytes = 0;

        const Vector ueEcef = GeoToEcef(0.0, 0.0, 0.0);
        const Vector sat0Ecef = GeoToEcef(0.0, -10.0, 600000.0);
        const Vector sat1Ecef = GeoToEcef(0.0, 0.0, 600000.0);

        const Time targetEpoch = MilliSeconds(400);
        const Vector targetVel(3000.0, 0.0, 0.0);
        const Vector targetPosAtEpoch(sat1Ecef.x - targetVel.x * 0.15, sat1Ecef.y, sat1Ecef.z);
        const double targetTaCommon0 = 0.004;
        const double targetDrift = -3.0e-6;
        const double targetDriftVar = -1.0e-6;
        const Time targetValidity = MilliSeconds(300);
        constexpr uint32_t kNTaOffsetTc = 25600u;

        struct HoStartCtx
        {
            std::function<void(uint64_t, uint16_t, uint16_t, uint16_t)> cb;
        };
        HoStartCtx hoStartCtx;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnTaRetargetScenario s = BuildNtnTaRetargetScenario(MilliSeconds(6),
                                                                 MilliSeconds(2),
                                                                 24,
                                                                 14,
                                                                 false,
                                                                 false,
                                                                 false);
            cell0 = s.cell0;
            cell1 = s.cell1;
            s.ueTaDl->SetAttribute("NTaOffsetTc", UintegerValue(kNTaOffsetTc));

            // Source Sat 0 SIB19: 12 ms common TA with positive drift, validity expires at 400 ms
            NrRrcSap::SystemInformationBlockType19 srcSib19;
            srcSib19.satPositionEcef = sat0Ecef;
            srcSib19.satVelocityEcef = Vector(0.0, 0.0, 0.0);
            srcSib19.epochTime = Seconds(0);
            srcSib19.taCommonSec = 0.012;
            srcSib19.taCommonDriftSecPerSec = 5.0e-6;
            srcSib19.taCommonDriftVariantSecPerSec2 = 2.0e-6;
            srcSib19.ntnUlSyncValidityDuration = MilliSeconds(400);
            s.gnb0Dev->GetPhy(0)->SetAutoUpdateSib19Ephemeris(false);
            s.gnb0Dev->GetPhy(0)->SetSib19(srcSib19);
            s.gnb0Dev->GetPhy(0)->SetSib19Periodicity(MilliSeconds(40));

            // Target Sat 1 SIB19: 4 ms common TA with negative drift, radial velocity +3000 m/s,
            // 10 s periodicity so NO over-the-air SIB19 arrives on Sat 1 after CHO.
            NrRrcSap::SystemInformationBlockType19 tgtSib19;
            tgtSib19.satPositionEcef = targetPosAtEpoch;
            tgtSib19.satVelocityEcef = targetVel;
            tgtSib19.epochTime = targetEpoch;
            tgtSib19.taCommonSec = targetTaCommon0;
            tgtSib19.taCommonDriftSecPerSec = targetDrift;
            tgtSib19.taCommonDriftVariantSecPerSec2 = targetDriftVar;
            tgtSib19.ntnUlSyncValidityDuration = targetValidity;
            s.gnb1Dev->GetPhy(0)->SetAutoUpdateSib19Ephemeris(false);
            s.gnb1Dev->GetPhy(0)->SetSib19(tgtSib19);
            s.gnb1Dev->GetPhy(0)->SetSib19Periodicity(Seconds(10));

            spy.Attach(s.gnb0Dev->GetRrc());

            // CondEventT1: tServiceStop = 750 ms, T1LeadTime = 200 ms -> t1Threshold = 550 ms
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.sat0Mob;
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(750);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.sat1Mob;
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            Ptr<NrUeNetDevice> ueDev = s.ueDev;
            Ptr<NrNtnTimingAdvance> ueTa = s.ueTaDl;
            hoStartCtx.cb = [&, ueDev, ueTa](uint64_t, uint16_t, uint16_t, uint16_t) {
                ++hoStartCount;
                sib19RxAtHoStart = ueDev->GetPhy(0)->GetSib19RxCount();
                Simulator::ScheduleNow([&, ueDev, ueTa]() {
                    capturedAtHo = true;
                    hoTime = Simulator::Now();
                    sib19RxAtHo = ueDev->GetPhy(0)->GetSib19RxCount();
                    oneWayAtHo = ueTa->GetTrueOneWayDelay();
                    commonAtHo = ueTa->GetCommonTa(hoTime);
                    commonPlus100AtHo = ueTa->GetCommonTa(hoTime + MilliSeconds(100));
                    commonPlus200AtHo = ueTa->GetCommonTa(hoTime + MilliSeconds(200));
                    ueSpecAtHo = ueTa->GetUeSpecificTa(hoTime);
                    ueSpecPlus100AtHo = ueTa->GetUeSpecificTa(hoTime + MilliSeconds(100));
                    totalTaAtHo = ueTa->GetTotalTa(hoTime);
                    residualAtHo = ueTa->GetResidualTaError(hoTime);
                    nTaOffsetAtHo = ueTa->GetNTaOffsetTc();
                    validAtHo = ueTa->IsUlSyncValid(hoTime);
                    validAt650Ms = ueTa->IsUlSyncValid(MilliSeconds(650));
                    validAt750Ms = ueTa->IsUlSyncValid(MilliSeconds(750));
                });
            };
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](HoStartCtx* ctx,
                        uint64_t imsi,
                        uint16_t cid,
                        uint16_t rnti,
                        uint16_t tcid) { ctx->cb(imsi, cid, rnti, tcid); },
                    &hoStartCtx));

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            // Post-CHO UL UDP traffic from UE to remoteHost through Target Sat 1
            constexpr uint16_t ulPort = 9010;
            PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            ApplicationContainer sinkApps = sinkHelper.Install(s.remoteHost);
            sinkApps.Start(MilliSeconds(500));
            sinkApps.Stop(MilliSeconds(950));

            UdpClientHelper ulClient(s.remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(30));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulClient.SetAttribute("PacketSize", UintegerValue(300));
            ApplicationContainer ulClientApps = ulClient.Install(s.ueNodes.Get(0));
            ulClientApps.Start(MilliSeconds(620));
            ulClientApps.Stop(MilliSeconds(900));

            Simulator::Schedule(MilliSeconds(200),
                                [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // t = 350 ms: verify source SIB19 was received and sever source Uu RRC DL
            Simulator::Schedule(MilliSeconds(350), [&, ueDev, ueTa]() {
                validAt350Ms = ueTa->IsUlSyncValid(Simulator::Now());
                commonAt350Ms = ueTa->GetCommonTa(Simulator::Now());
                spy.dropAllReconfigs = true;
            });

            // t = 500 ms: source ephemeris has expired (> 400 ms); inject non-zero closed-loop TA
            Simulator::Schedule(MilliSeconds(500), [&, ueTa]() {
                validAt500MsBeforeHo = ueTa->IsUlSyncValid(Simulator::Now());
                ueTa->ApplyRarTaCommand(200, 0);
            });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            ueFinalState = s.ueDev->GetRrc()->GetState();
            sib19RxAtEnd = s.ueDev->GetPhy(0)->GetSib19RxCount();
            const uint16_t newRnti = s.ueDev->GetRrc()->GetRnti();
            targetHasReportedTa = s.gnb1Dev->GetMac(1)->HasUeReportedTa(newRnti);
            if (targetHasReportedTa)
            {
                targetReportedTa = s.gnb1Dev->GetMac(1)->GetUeReportedTa(newRnti);
            }
            ulRxBytes = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        }

        // Pre-CHO source sanity assertions
        NS_TEST_ASSERT_MSG_GT_OR_EQ(sib19RxAtHoStart,
                                    1u,
                                    "UE must receive source Sat 0 SIB19 before CHO");
        NS_TEST_EXPECT_MSG_EQ(validAt350Ms,
                              true,
                              "Source Sat 0 ephemeris must be valid at t = 350 ms");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonAt350Ms.GetSeconds(),
            EvalCommonTaPoly(0.012, 5.0e-6, 2.0e-6, 0.35),
            1e-6,
            "UE common TA before CHO must match source Sat 0 SIB19 (~12 ms)");
        NS_TEST_EXPECT_MSG_EQ(validAt500MsBeforeHo,
                              false,
                              "Source Sat 0 ephemeris must expire by t = 500 ms before CHO");

        // CHO execution and zero post-CHO SIB19 isolation assertions
        NS_TEST_ASSERT_MSG_EQ(hoStartCount, 1u, "UE must autonomously execute CondEventT1 CHO");
        NS_TEST_ASSERT_MSG_EQ(capturedAtHo, true, "Immediate post-retarget probe must execute");
        NS_TEST_EXPECT_MSG_EQ(
            sib19RxAtHo,
            sib19RxAtHoStart,
            "No target SIB19 may have arrived at immediate post-retarget instant");
        NS_TEST_EXPECT_MSG_EQ(sib19RxAtEnd,
                              sib19RxAtHoStart,
                              "Target Sat 1 10 s SIB19 periodicity must prevent OTA SIB19 RX");

        // Expected target Sat 1 NTN TA values at hoTime (TS 38.331 Sec. 5.3.5.5.2, TS 38.213 4.2)
        const double d1M = CalculateDistance(ueEcef, sat1Ecef);
        const double expectedOneWay1Sec = d1M / nr_ntn::SPEED_OF_LIGHT_MPS + 0.002;
        const double dtHo = (hoTime - targetEpoch).GetSeconds();
        const double dtHoPlus100 = (hoTime + MilliSeconds(100) - targetEpoch).GetSeconds();
        const double dtHoPlus200 = (hoTime + MilliSeconds(200) - targetEpoch).GetSeconds();

        const double expectedCommonAtHo =
            EvalCommonTaPoly(targetTaCommon0, targetDrift, targetDriftVar, dtHo);
        const double expectedCommonPlus100 =
            EvalCommonTaPoly(targetTaCommon0, targetDrift, targetDriftVar, dtHoPlus100);
        const double expectedCommonPlus200 =
            EvalCommonTaPoly(targetTaCommon0, targetDrift, targetDriftVar, dtHoPlus200);

        const Vector predSatAtHo(targetPosAtEpoch.x + targetVel.x * dtHo,
                                 targetPosAtEpoch.y + targetVel.y * dtHo,
                                 targetPosAtEpoch.z + targetVel.z * dtHo);
        const Vector predSatPlus100(targetPosAtEpoch.x + targetVel.x * dtHoPlus100,
                                    targetPosAtEpoch.y + targetVel.y * dtHoPlus100,
                                    targetPosAtEpoch.z + targetVel.z * dtHoPlus100);
        const double expectedUeSpecAtHo =
            2.0 * CalculateDistance(ueEcef, predSatAtHo) / nr_ntn::SPEED_OF_LIGHT_MPS;
        const double expectedUeSpecPlus100 =
            2.0 * CalculateDistance(ueEcef, predSatPlus100) / nr_ntn::SPEED_OF_LIGHT_MPS;
        const double expectedTaOffsetSec =
            static_cast<double>(kNTaOffsetTc) * NrNtnTimingAdvance::NR_TC_SECONDS;
        const double expectedTotalAtHo =
            expectedCommonAtHo + expectedUeSpecAtHo + expectedTaOffsetSec;
        const double expectedResidualAtHo =
            (2.0 * expectedOneWay1Sec) + expectedTaOffsetSec - expectedTotalAtHo;

        constexpr double kTolSec = 1e-8;
        NS_TEST_EXPECT_MSG_EQ_TOL(oneWayAtHo.GetSeconds(),
                                  expectedOneWay1Sec,
                                  1e-6,
                                  "True one-way delay must retarget to Target Sat 1 (~4.001 ms)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonAtHo.GetSeconds(),
            expectedCommonAtHo,
            kTolSec,
            "m_taCommon must immediately switch to Target Sat 1 (~4 ms), not stale 12 ms source");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonPlus100AtHo.GetSeconds(),
            expectedCommonPlus100,
            kTolSec,
            "m_taCommon drift at t_HO + 100 ms must follow Target Sat 1 negative drift");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonPlus200AtHo.GetSeconds(),
            expectedCommonPlus200,
            kTolSec,
            "m_taCommon quadratic drift at t_HO + 200 ms must follow Target Sat 1 polynomial");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueSpecAtHo.GetSeconds(),
            expectedUeSpecAtHo,
            kTolSec,
            "m_ephemeris must immediately switch to Target Sat 1 (~4.003 ms), not stale Sat 0");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            (ueSpecPlus100AtHo - ueSpecAtHo).GetSeconds(),
            expectedUeSpecPlus100 - expectedUeSpecAtHo,
            kTolSec,
            "m_ephemeris velocity extrapolation at t_HO + 100 ms must use Target Sat 1 velocity "
            "(+2.001 us for +3000 m/s radial velocity)");
        NS_TEST_EXPECT_MSG_EQ(nTaOffsetAtHo,
                              kNTaOffsetTc,
                              "N_TA_offset must be preserved across handover/CHO retargeting");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            totalTaAtHo.GetSeconds(),
            expectedTotalAtHo,
            kTolSec,
            "Total TA at t_HO must equal target common + target UE-specific + N_TA_offset with "
            "closed-loop N_TA reset to zero");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            residualAtHo.GetSeconds(),
            expectedResidualAtHo,
            kTolSec,
            "Residual TA error at t_HO must match target open-loop residual (near zero)");
        NS_TEST_EXPECT_MSG_LT(std::abs(residualAtHo.GetSeconds()),
                              10e-6,
                              "Post-CHO residual TA error must be < 10 us, not stale multi-ms");
        NS_TEST_EXPECT_MSG_EQ(
            validAtHo,
            true,
            "Target Sat 1 valid ephemeris must immediately restore IsUlSyncValid(t_HO) = true");
        NS_TEST_EXPECT_MSG_EQ(
            validAt650Ms,
            true,
            "Target Sat 1 ephemeris must remain valid at 650 ms (within 400 + 300 ms window)");
        NS_TEST_EXPECT_MSG_EQ(
            validAt750Ms,
            false,
            "Target Sat 1 ephemeris must expire at 750 ms (beyond 400 + 300 ms window)");

        // End-to-end post-CHO UL sync verification on Target Sat 1
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "CHO to Target Sat 1 must complete cleanly");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell1, "HandoverEndOk must report Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, "UE serving cell must be Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must reach CONNECTED_NORMALLY on Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(targetHasReportedTa,
                              true,
                              "Target Sat 1 UL MAC must receive post-CHO UE NTN_TA_REPORT");
        if (targetHasReportedTa)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                targetReportedTa.GetSeconds(),
                expectedTotalAtHo,
                50e-6,
                "Target Sat 1 reported TA must match Target Sat 1 (~8.01 ms), not stale ~20.9 ms");
        }
        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              0u,
                              "Post-CHO UL UDP traffic must succeed over Target Sat 1");
    }

    /**
     * @brief Sub-test B: Reactive X2 handover from SIB19-broadcasting transparent NTN source
     *        to a target cell with NO SIB19 configured (UseIdealOpenLoopTa=false), verifying
     *        that stale m_taCommon and m_ephemeris are cleared on every per-BWP TA manager.
     */
    void VerifyReactiveHoToCellWithoutSib19ClearsStaleTaAndEphemeris()
    {
        uint16_t cell1 = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        uint32_t sib19RxBeforeHo = 0;
        bool validBeforeHoDl = false;
        bool validBeforeHoUl = false;

        bool capturedAtHo = false;
        Time commonDlAtHo;
        Time commonDlPlus200;
        NrNtnTaCommonInfo commonInfoDlAtHo{};
        bool validDlAtHo = true;
        Time ueSpecDlAtHo;
        Time totalDlAtHo;
        Time residualDlAtHo;

        Time commonUlAtHo;
        NrNtnTaCommonInfo commonInfoUlAtHo{};
        bool validUlAtHo = true;
        Time ueSpecUlAtHo;
        Time totalUlAtHo;
        Time residualUlAtHo;

        bool targetHasReportedTa = false;
        Time targetReportedTa;

        const Vector ueEcef = GeoToEcef(0.0, 0.0, 0.0);
        const Vector sat0Ecef = GeoToEcef(0.0, -10.0, 600000.0);
        const Vector sat1Ecef = GeoToEcef(0.0, 0.0, 600000.0);

        struct ProbeCtx
        {
            std::function<void()> onHoStart;
        };
        ProbeCtx probeCtx;

        {
            NtnChoSimCleanupGuard cleanup;

            NtnTaRetargetScenario s = BuildNtnTaRetargetScenario(MilliSeconds(6),
                                                                 Seconds(0),
                                                                 24,
                                                                 12,
                                                                 false,
                                                                 false,
                                                                 true);
            cell1 = s.cell1;

            // Source Sat 0 broadcasts SIB19 (12 ms common TA + drift + Sat 0 ephemeris).
            // Target Sat 1 intentionally has NO SIB19 (HasSib19() == false on all PHYs).
            NrRrcSap::SystemInformationBlockType19 srcSib19;
            srcSib19.satPositionEcef = sat0Ecef;
            srcSib19.satVelocityEcef = Vector(0.0, 0.0, 0.0);
            srcSib19.epochTime = Seconds(0);
            srcSib19.taCommonSec = 0.012;
            srcSib19.taCommonDriftSecPerSec = 5.0e-6;
            srcSib19.taCommonDriftVariantSecPerSec2 = 2.0e-6;
            srcSib19.ntnUlSyncValidityDuration = Seconds(60);
            s.gnb0Dev->GetPhy(0)->SetAutoUpdateSib19Ephemeris(false);
            s.gnb0Dev->GetPhy(0)->SetSib19(srcSib19);
            s.gnb0Dev->GetPhy(0)->SetSib19Periodicity(MilliSeconds(40));

            Ptr<NrNtnTimingAdvance> taDl = s.ueTaDl;
            Ptr<NrNtnTimingAdvance> taUl = s.ueTaUl;
            probeCtx.onHoStart = [&, taDl, taUl]() {
                ++hoStartCount;
                Simulator::ScheduleNow([&, taDl, taUl]() {
                    capturedAtHo = true;
                    const Time now = Simulator::Now();
                    commonDlAtHo = taDl->GetCommonTa(now);
                    commonDlPlus200 = taDl->GetCommonTa(now + MilliSeconds(200));
                    commonInfoDlAtHo = taDl->GetTaCommonInfo();
                    validDlAtHo = taDl->IsUlSyncValid(now);
                    ueSpecDlAtHo = taDl->GetUeSpecificTa(now);
                    totalDlAtHo = taDl->GetTotalTa(now);
                    residualDlAtHo = taDl->GetResidualTaError(now);

                    commonUlAtHo = taUl->GetCommonTa(now);
                    commonInfoUlAtHo = taUl->GetTaCommonInfo();
                    validUlAtHo = taUl->IsUlSyncValid(now);
                    ueSpecUlAtHo = taUl->GetUeSpecificTa(now);
                    totalUlAtHo = taUl->GetTotalTa(now);
                    residualUlAtHo = taUl->GetResidualTaError(now);
                });
            };

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](ProbeCtx* ctx, uint64_t, uint16_t, uint16_t, uint16_t) {
                        ctx->onHoStart();
                    },
                    &probeCtx));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            Simulator::Schedule(MilliSeconds(300), [&, ueDev = s.ueDev, taDl, taUl]() {
                sib19RxBeforeHo = ueDev->GetPhy(0)->GetSib19RxCount();
                validBeforeHoDl = taDl->IsUlSyncValid(Simulator::Now());
                validBeforeHoUl = taUl->IsUlSyncValid(Simulator::Now());
                taDl->ApplyRarTaCommand(150, 0);
                taUl->ApplyRarTaCommand(150, 0);
            });

            // Trigger reactive X2 handover at t = 350 ms
            s.nrHelper->HandoverRequest(MilliSeconds(350), s.ueDev, s.gnb0Dev, s.gnb1Dev);

            Simulator::Stop(MilliSeconds(850));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            const uint16_t newRnti = s.ueDev->GetRrc()->GetRnti();
            targetHasReportedTa = s.gnb1Dev->GetMac(1)->HasUeReportedTa(newRnti);
            if (targetHasReportedTa)
            {
                targetReportedTa = s.gnb1Dev->GetMac(1)->GetUeReportedTa(newRnti);
            }
        }

        const double expectedTargetRttSec =
            2.0 * CalculateDistance(ueEcef, sat1Ecef) / nr_ntn::SPEED_OF_LIGHT_MPS;
        constexpr double kTolSec = 1e-6;

        NS_TEST_ASSERT_MSG_GT_OR_EQ(sib19RxBeforeHo,
                                    1u,
                                    "UE must receive source Sat 0 SIB19 before reactive HO");
        NS_TEST_EXPECT_MSG_EQ(validBeforeHoDl, true, "DL TA must have valid source ephemeris");
        NS_TEST_EXPECT_MSG_EQ(validBeforeHoUl, true, "UL TA must have valid source ephemeris");
        NS_TEST_ASSERT_MSG_EQ(hoStartCount, 1u, "Reactive X2 HO must start once");
        NS_TEST_ASSERT_MSG_EQ(capturedAtHo, true, "Immediate post-retarget probe must execute");

        // DL BWP TA manager assertions
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonDlAtHo.GetSeconds(),
            0.0,
            1e-12,
            "Target without SIB19 must clear stale source m_taCommon to 0 (DL TA)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonDlPlus200.GetSeconds(),
            0.0,
            1e-12,
            "Target without SIB19 must clear stale source m_taCommon drift to 0 (DL TA)");
        NS_TEST_EXPECT_MSG_EQ(commonInfoDlAtHo.taCommonSec,
                              0.0,
                              "Cleared m_taCommon.taCommonSec must be 0 (DL TA)");
        NS_TEST_EXPECT_MSG_EQ(commonInfoDlAtHo.taCommonDriftSecPerSec,
                              0.0,
                              "Cleared m_taCommon.taCommonDriftSecPerSec must be 0 (DL TA)");
        NS_TEST_EXPECT_MSG_EQ(commonInfoDlAtHo.taCommonDriftVariant,
                              0.0,
                              "Cleared m_taCommon.taCommonDriftVariant must be 0 (DL TA)");
        NS_TEST_EXPECT_MSG_EQ(
            validDlAtHo,
            false,
            "Clearing source ephemeris on non-SIB19 target with UseIdealOpenLoopTa=false must "
            "report IsUlSyncValid() == false (DL TA)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueSpecDlAtHo.GetSeconds(),
            expectedTargetRttSec,
            kTolSec,
            "After clearing stale source ephemeris, GetUeSpecificTa must match Target Sat 1 "
            "(~4.003 ms), not stale Sat 0 (~8.88 ms) (DL TA)");
        NS_TEST_EXPECT_MSG_EQ_TOL(totalDlAtHo.GetSeconds(),
                                  expectedTargetRttSec,
                                  kTolSec,
                                  "Total TA on non-SIB19 target must match Target Sat 1 RTT");
        NS_TEST_EXPECT_MSG_EQ_TOL(residualDlAtHo.GetSeconds(),
                                  0.0,
                                  kTolSec,
                                  "Residual TA error on non-SIB19 target must be ~0 (DL TA)");

        // UL BWP distinct TA manager assertions
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonUlAtHo.GetSeconds(),
            0.0,
            1e-12,
            "Target without SIB19 must clear stale source m_taCommon to 0 (UL TA)");
        NS_TEST_EXPECT_MSG_EQ(commonInfoUlAtHo.taCommonSec,
                              0.0,
                              "Cleared m_taCommon.taCommonSec must be 0 (UL TA)");
        NS_TEST_EXPECT_MSG_EQ(commonInfoUlAtHo.taCommonDriftSecPerSec,
                              0.0,
                              "Cleared m_taCommon.taCommonDriftSecPerSec must be 0 (UL TA)");
        NS_TEST_EXPECT_MSG_EQ(commonInfoUlAtHo.taCommonDriftVariant,
                              0.0,
                              "Cleared m_taCommon.taCommonDriftVariant must be 0 (UL TA)");
        NS_TEST_EXPECT_MSG_EQ(
            validUlAtHo,
            false,
            "Clearing source ephemeris on non-SIB19 target with UseIdealOpenLoopTa=false must "
            "report IsUlSyncValid() == false (UL TA)");
        NS_TEST_EXPECT_MSG_EQ_TOL(ueSpecUlAtHo.GetSeconds(),
                                  expectedTargetRttSec,
                                  kTolSec,
                                  "Distinct UL TA GetUeSpecificTa must match Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ_TOL(totalUlAtHo.GetSeconds(),
                                  expectedTargetRttSec,
                                  kTolSec,
                                  "Distinct UL TA GetTotalTa must match Target Sat 1 RTT");
        NS_TEST_EXPECT_MSG_EQ_TOL(residualUlAtHo.GetSeconds(),
                                  0.0,
                                  kTolSec,
                                  "Distinct UL TA residual error must be ~0");

        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "Reactive X2 HO to non-SIB19 target must complete");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell1, "HandoverEndOk must report Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, "UE serving cell must be Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(targetHasReportedTa,
                              true,
                              "Target Sat 1 UL MAC must receive post-HO UE NTN_TA_REPORT");
        if (targetHasReportedTa)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                targetReportedTa.GetSeconds(),
                expectedTargetRttSec,
                50e-6,
                "Target Sat 1 reported TA must match Target Sat 1 (~4.003 ms), not stale ~20.9 ms");
        }
    }

    /**
     * @brief Sub-test C: Reactive X2 handover in ideal open-loop mode (UseIdealOpenLoopTa=true)
     *        from SIB19 source to a non-SIB19 2-hop target cell, verifying that clearing all
     *        m_taCommon fields restores the ideal 2-hop propagation-delay-model branch.
     */
    void VerifyIdealOpenLoopModeClearsStaleCommonTaOnNoSib19Target()
    {
        uint16_t cell1 = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint32_t sib19RxBeforeHo = 0;
        bool capturedAtHo = false;
        Time commonAtHo;
        NrNtnTaCommonInfo commonInfoAtHo{};
        bool validAtHo = false;
        Time totalAtHo;
        Time residualAtHo;
        bool targetHasReportedTa = false;
        Time targetReportedTa;

        const Vector ueEcef = GeoToEcef(0.0, 0.0, 0.0);
        const Vector sat0Ecef = GeoToEcef(0.0, -10.0, 600000.0);
        const Vector sat1Ecef = GeoToEcef(0.0, 0.0, 600000.0);

        struct ProbeCtx
        {
            std::function<void()> onHoStart;
        };
        ProbeCtx probeCtx;

        {
            NtnChoSimCleanupGuard cleanup;

            // Target Sat 1 has 1.5 ms one-way feeder delay in delayModel and NO SIB19.
            NtnTaRetargetScenario s = BuildNtnTaRetargetScenario(MilliSeconds(6),
                                                                 MicroSeconds(1500),
                                                                 24,
                                                                 14,
                                                                 true,
                                                                 false,
                                                                 false);
            cell1 = s.cell1;

            NrRrcSap::SystemInformationBlockType19 srcSib19;
            srcSib19.satPositionEcef = sat0Ecef;
            srcSib19.satVelocityEcef = Vector(0.0, 0.0, 0.0);
            srcSib19.epochTime = Seconds(0);
            srcSib19.taCommonSec = 0.012;
            srcSib19.taCommonDriftSecPerSec = 5.0e-6;
            srcSib19.taCommonDriftVariantSecPerSec2 = 2.0e-6;
            srcSib19.ntnUlSyncValidityDuration = Seconds(60);
            s.gnb0Dev->GetPhy(0)->SetAutoUpdateSib19Ephemeris(false);
            s.gnb0Dev->GetPhy(0)->SetSib19(srcSib19);
            s.gnb0Dev->GetPhy(0)->SetSib19Periodicity(MilliSeconds(40));

            Ptr<NrNtnTimingAdvance> ueTa = s.ueTaDl;
            probeCtx.onHoStart = [&, ueTa]() {
                ++hoStartCount;
                Simulator::ScheduleNow([&, ueTa]() {
                    capturedAtHo = true;
                    const Time now = Simulator::Now();
                    commonAtHo = ueTa->GetCommonTa(now);
                    commonInfoAtHo = ueTa->GetTaCommonInfo();
                    validAtHo = ueTa->IsUlSyncValid(now);
                    totalAtHo = ueTa->GetTotalTa(now);
                    residualAtHo = ueTa->GetResidualTaError(now);
                });
            };

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](ProbeCtx* ctx, uint64_t, uint16_t, uint16_t, uint16_t) {
                        ctx->onHoStart();
                    },
                    &probeCtx));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &hoEndOkCount));

            Simulator::Schedule(MilliSeconds(300), [&, ueDev = s.ueDev]() {
                sib19RxBeforeHo = ueDev->GetPhy(0)->GetSib19RxCount();
            });

            s.nrHelper->HandoverRequest(MilliSeconds(350), s.ueDev, s.gnb0Dev, s.gnb1Dev);

            Simulator::Stop(MilliSeconds(850));
            Simulator::Run();

            const uint16_t newRnti = s.ueDev->GetRrc()->GetRnti();
            targetHasReportedTa = s.gnb1Dev->GetMac(1)->HasUeReportedTa(newRnti);
            if (targetHasReportedTa)
            {
                targetReportedTa = s.gnb1Dev->GetMac(1)->GetUeReportedTa(newRnti);
            }
        }

        const double expectedTwoHopRttSec =
            2.0 * (CalculateDistance(ueEcef, sat1Ecef) / nr_ntn::SPEED_OF_LIGHT_MPS + 0.0015);
        constexpr double kTolSec = 1e-6;

        NS_TEST_ASSERT_MSG_GT_OR_EQ(sib19RxBeforeHo,
                                    1u,
                                    "UE must receive source Sat 0 SIB19 before HO");
        NS_TEST_ASSERT_MSG_EQ(hoStartCount, 1u, "Reactive HO must start once");
        NS_TEST_ASSERT_MSG_EQ(capturedAtHo, true, "Immediate post-retarget probe must execute");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonAtHo.GetSeconds(),
            0.0,
            1e-12,
            "Ideal open-loop HO to non-SIB19 target must clear stale source m_taCommon");
        NS_TEST_EXPECT_MSG_EQ(commonInfoAtHo.taCommonSec,
                              0.0,
                              "Ideal mode cleared taCommonSec must be 0");
        NS_TEST_EXPECT_MSG_EQ(commonInfoAtHo.taCommonDriftSecPerSec,
                              0.0,
                              "Ideal mode cleared taCommonDriftSecPerSec must be 0");
        NS_TEST_EXPECT_MSG_EQ(commonInfoAtHo.taCommonDriftVariant,
                              0.0,
                              "Ideal mode cleared taCommonDriftVariant must be 0");
        NS_TEST_EXPECT_MSG_EQ(
            validAtHo,
            true,
            "Ideal open-loop mode must remain IsUlSyncValid() == true after ephemeris clear");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            totalAtHo.GetSeconds(),
            expectedTwoHopRttSec,
            kTolSec,
            "Zeroing all m_taCommon fields must re-enable ideal 2-hop GetTotalTa (~7.003 ms)");
        NS_TEST_EXPECT_MSG_EQ_TOL(residualAtHo.GetSeconds(),
                                  0.0,
                                  kTolSec,
                                  "Ideal 2-hop residual TA error after HO must be ~0");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "Ideal mode HO to non-SIB19 target must complete");
        NS_TEST_EXPECT_MSG_EQ(targetHasReportedTa,
                              true,
                              "Target Sat 1 must receive post-HO NTN_TA_REPORT");
        if (targetHasReportedTa)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(targetReportedTa.GetSeconds(),
                                      expectedTwoHopRttSec,
                                      50e-6,
                                      "Target Sat 1 reported TA must match ideal 2-hop RTT");
        }
        (void)cell1;
    }

    /**
     * @brief Sub-test D: RACH-less autonomous CondEventT1 CHO from transparent NTN
     *        (taCommon = 12 ms) to regenerative NTN (HasSib19() == true with taCommonSec = 0),
     *        verifying immediate zeroing of m_taCommon and zero-RACH post-CHO UL UDP delivery.
     */
    void VerifyRachLessChoTransparentToRegenerativeZeroCommonTa()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        uint16_t ueFinalCell = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;
        uint32_t sib19RxAtHoStart = 0;
        uint32_t sib19RxAtEnd = 0;

        bool capturedAtHo = false;
        Time commonAtHo;
        Time ueSpecAtHo;
        Time totalAtHo;
        Time residualAtHo;
        bool validAtHo = false;

        bool targetHasReportedTa = false;
        Time targetReportedTa;
        uint64_t ulRxBytes = 0;

        const Vector ueEcef = GeoToEcef(0.0, 0.0, 0.0);
        const Vector sat0Ecef = GeoToEcef(0.0, -10.0, 600000.0);
        const Vector sat1Ecef = GeoToEcef(0.0, 0.0, 600000.0);

        struct ProbeCtx
        {
            std::function<void()> onHoStart;
        };
        ProbeCtx probeCtx;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnTaRetargetScenario s = BuildNtnTaRetargetScenario(MilliSeconds(6),
                                                                 Seconds(0),
                                                                 24,
                                                                 12,
                                                                 false,
                                                                 true,
                                                                 false);
            cell0 = s.cell0;
            cell1 = s.cell1;

            // Source transparent Sat 0 SIB19: 12 ms common TA
            NrRrcSap::SystemInformationBlockType19 srcSib19;
            srcSib19.satPositionEcef = sat0Ecef;
            srcSib19.satVelocityEcef = Vector(0.0, 0.0, 0.0);
            srcSib19.epochTime = Seconds(0);
            srcSib19.taCommonSec = 0.012;
            srcSib19.taCommonDriftSecPerSec = 4.0e-6;
            srcSib19.ntnUlSyncValidityDuration = Seconds(60);
            s.gnb0Dev->GetPhy(0)->SetSib19(srcSib19);
            s.gnb0Dev->GetPhy(0)->SetSib19Periodicity(MilliSeconds(40));

            // Target regenerative Sat 1 SIB19: taCommonSec == 0.0, default auto-update enabled,
            // 10 s periodicity so no post-CHO over-the-air SIB19 arrives.
            NrRrcSap::SystemInformationBlockType19 tgtSib19;
            tgtSib19.satPositionEcef = sat1Ecef;
            tgtSib19.satVelocityEcef = Vector(0.0, 0.0, 0.0);
            tgtSib19.epochTime = Seconds(0);
            tgtSib19.taCommonSec = 0.0;
            tgtSib19.taCommonDriftSecPerSec = 0.0;
            tgtSib19.taCommonDriftVariantSecPerSec2 = 0.0;
            tgtSib19.ntnUlSyncValidityDuration = Seconds(60);
            s.gnb1Dev->GetPhy(0)->SetSib19(tgtSib19);
            s.gnb1Dev->GetPhy(0)->SetSib19Periodicity(Seconds(10));

            spy.Attach(s.gnb0Dev->GetRrc());
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.sat0Mob;
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(750);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.sat1Mob;
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            Ptr<NrUeNetDevice> ueDev = s.ueDev;
            Ptr<NrNtnTimingAdvance> ueTa = s.ueTaDl;
            probeCtx.onHoStart = [&, ueDev, ueTa]() {
                ++hoStartCount;
                sib19RxAtHoStart = ueDev->GetPhy(0)->GetSib19RxCount();
                Simulator::ScheduleNow([&, ueTa]() {
                    capturedAtHo = true;
                    const Time now = Simulator::Now();
                    commonAtHo = ueTa->GetCommonTa(now);
                    ueSpecAtHo = ueTa->GetUeSpecificTa(now);
                    totalAtHo = ueTa->GetTotalTa(now);
                    residualAtHo = ueTa->GetResidualTaError(now);
                    validAtHo = ueTa->IsUlSyncValid(now);
                });
            };

            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](ProbeCtx* ctx, uint64_t, uint16_t, uint16_t, uint16_t) {
                        ctx->onHoStart();
                    },
                    &probeCtx));
            s.ueDev->GetRrc()->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalCellId)));

            constexpr uint16_t ulPort = 9011;
            PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            ApplicationContainer sinkApps = sinkHelper.Install(s.remoteHost);
            sinkApps.Start(MilliSeconds(500));
            sinkApps.Stop(MilliSeconds(950));

            UdpClientHelper ulClient(s.remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(30));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulClient.SetAttribute("PacketSize", UintegerValue(300));
            ApplicationContainer ulClientApps = ulClient.Install(s.ueNodes.Get(0));
            ulClientApps.Start(MilliSeconds(600));
            ulClientApps.Stop(MilliSeconds(900));

            Simulator::Schedule(MilliSeconds(200),
                                [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });
            Simulator::Schedule(MilliSeconds(350), [&]() { spy.dropAllReconfigs = true; });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            ueFinalCell = s.ueDev->GetRrc()->GetCellId();
            ueFinalState = s.ueDev->GetRrc()->GetState();
            sib19RxAtEnd = s.ueDev->GetPhy(0)->GetSib19RxCount();
            const uint16_t newRnti = s.ueDev->GetRrc()->GetRnti();
            targetHasReportedTa = s.gnb1Dev->GetMac(1)->HasUeReportedTa(newRnti);
            if (targetHasReportedTa)
            {
                targetReportedTa = s.gnb1Dev->GetMac(1)->GetUeReportedTa(newRnti);
            }
            ulRxBytes = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        }

        const double expectedTargetRttSec =
            2.0 * CalculateDistance(ueEcef, sat1Ecef) / nr_ntn::SPEED_OF_LIGHT_MPS;
        constexpr double kTolSec = 1e-6;

        NS_TEST_ASSERT_MSG_GT_OR_EQ(sib19RxAtHoStart,
                                    1u,
                                    "UE must receive source transparent Sat 0 SIB19 before CHO");
        NS_TEST_ASSERT_MSG_EQ(hoStartCount, 1u, "RACH-less CondEventT1 CHO must execute once");
        NS_TEST_ASSERT_MSG_EQ(capturedAtHo, true, "Immediate post-retarget probe must execute");
        NS_TEST_EXPECT_MSG_EQ(sib19RxAtEnd,
                              sib19RxAtHoStart,
                              "No post-CHO OTA SIB19 should arrive from Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            commonAtHo.GetSeconds(),
            0.0,
            1e-12,
            "Regenerative target SIB19 with taCommonSec=0 must overwrite stale 12 ms source TA");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueSpecAtHo.GetSeconds(),
            expectedTargetRttSec,
            kTolSec,
            "Regenerative target ephemeris must immediately match Target Sat 1 (~4.003 ms)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            totalAtHo.GetSeconds(),
            expectedTargetRttSec,
            kTolSec,
            "RACH-less post-CHO GetTotalTa must match regenerative Target Sat 1 RTT");
        NS_TEST_EXPECT_MSG_EQ_TOL(residualAtHo.GetSeconds(),
                                  0.0,
                                  kTolSec,
                                  "RACH-less post-CHO residual TA error must be ~0");
        NS_TEST_EXPECT_MSG_EQ(
            validAtHo,
            true,
            "Regenerative target SIB19 ephemeris must set IsUlSyncValid(t_HO) == true");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, "RACH-less CHO must complete on Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(finalCellId, cell1, "HandoverEndOk must report Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, "UE serving cell must be Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must reach CONNECTED_NORMALLY after RACH-less CHO");
        NS_TEST_EXPECT_MSG_EQ(targetHasReportedTa,
                              true,
                              "Target Sat 1 UL MAC must receive post-CHO NTN_TA_REPORT");
        if (targetHasReportedTa)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                targetReportedTa.GetSeconds(),
                expectedTargetRttSec,
                50e-6,
                "Target Sat 1 reported TA must match regenerative RTT (~4.003 ms)");
        }
        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              0u,
                              "Zero-RACH post-CHO UL UDP traffic must succeed over Target Sat 1");
    }

    void DoRun() override
    {
        VerifyChoRetargetsTargetSib19TaCommonAndEphemeris();
        VerifyReactiveHoToCellWithoutSib19ClearsStaleTaAndEphemeris();
        VerifyIdealOpenLoopModeClearsStaleCommonTaOnNoSib19Target();
        VerifyRachLessChoTransparentToRegenerativeZeroCommonTa();
    }
};

// -----------------------------------------------------------------------------
// Case 11: Real RRC NrGnbRrcProtocolReal::DoSendRrcConnectionRelease Guards
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Minimal no-op NrGnbRrcSapProvider stub for isolated NrGnbRrcProtocolReal unit tests.
 */
class StubGnbRrcSapProvider : public NrGnbRrcSapProvider
{
  public:
    void CompleteSetupUe(uint16_t, CompleteSetupUeParameters) override
    {
    }

    void RecvRrcConnectionRequest(uint16_t, RrcConnectionRequest) override
    {
    }

    void RecvRrcConnectionSetupCompleted(uint16_t, RrcConnectionSetupCompleted) override
    {
    }

    void RecvRrcConnectionReconfigurationCompleted(uint16_t,
                                                   RrcConnectionReconfigurationCompleted) override
    {
    }

    void RecvRrcConnectionReestablishmentRequest(uint16_t,
                                                 RrcConnectionReestablishmentRequest) override
    {
    }

    void RecvRrcConnectionReestablishmentComplete(uint16_t,
                                                  RrcConnectionReestablishmentComplete) override
    {
    }

    void RecvMeasurementReport(uint16_t, MeasurementReport) override
    {
    }

    void RecvIdealUeContextRemoveRequest(uint16_t) override
    {
    }

    void RecvIdealBwpSwitchIndication(uint16_t, uint8_t) override
    {
    }
};

/**
 * @ingroup tests
 * @brief RAII guard disposing a standalone NrGnbRrcProtocolReal and destroying the simulator
 *        before stack-allocated SAP stubs go out of scope.
 */
struct RealRrcProtoCleanupGuard
{
    /**
     * @brief Construct guard owning disposal of @p p.
     *
     * @param p NrGnbRrcProtocolReal instance to detach and dispose on scope exit.
     */
    explicit RealRrcProtoCleanupGuard(Ptr<nr::NrGnbRrcProtocolReal> p)
        : proto(std::move(p))
    {
    }

    /**
     * @brief Clear provider pointer, dispose protocol object, and destroy simulator state.
     */
    ~RealRrcProtoCleanupGuard()
    {
        if (proto)
        {
            proto->SetNrGnbRrcSapProvider(nullptr);
            proto->Dispose();
            proto = nullptr;
        }
        Simulator::Destroy();
    }

    Ptr<nr::NrGnbRrcProtocolReal> proto; ///< Protocol instance to dispose before unwind
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 Sec. 5.3.8.3 and TS 38.300 Sec. 9.2.3.4 guards in
 *        NrGnbRrcProtocolReal::DoSendRrcConnectionRelease:
 *        (A) Post-CHO stale source RrcConnectionRelease (UseIdealRrc = false) must be dropped
 *            via IsUeAttachedToGnb so it does not tear down the UE's target connection or UL
 *            user-plane flow on Target Sat 1;
 *        (B) Late reactive-HO HandoverLeavingTimeout on Source Sat 0 (UseIdealRrc = false) must
 *            not tear down an already-completed target connection on Target Sat 1;
 *        (C) Same-tick CHO execution vs source RrcConnectionRelease race must be dropped at
 *            delivery time (DeliverRrcConnectionRelease re-checks IsUeAttachedToGnb);
 *        (D) Stale RNTI release on the same gNB after UE re-attaches with a fresh RNTI must be
 *            dropped by the RNTI-match check in IsUeAttachedToGnb;
 *        (E) Legitimate RrcConnectionRelease for an actively attached UE must still be delivered;
 *        (F) Null-SAP (HANDOVER_JOINING), already-removed RNTI, and unknown RNTI must be dropped
 *            without scheduling a null-pointer call (SIGSEGV) or hitting NS_ASSERT_MSG.
 */
class NrNtnRealRrcConnectionReleaseGuardTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnRealRrcConnectionReleaseGuardTestCase()
        : TestCase("Real RRC NrGnbRrcProtocolReal::DoSendRrcConnectionRelease guards against "
                   "stale post-CHO release and null-SAP HANDOVER_JOINING")
    {
    }

  private:
    /**
     * @brief Sub-test A: Post-CHO stale source RrcConnectionRelease in Real RRC mode must not
     *        kill the UE's active target connection or post-CHO UL UDP flow on Target Sat 1.
     */
    void VerifyPostChoStaleSourceReleasePreservesTargetConnection()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        bool hasRealProto0 = false;
        bool hasRealProto1 = false;
        uint16_t srcRnti = 0;
        uint16_t tgtRntiAt700 = 0;
        uint16_t ueCellAt700 = 0;
        NrUeRrc::State ueStateAt700 = NrUeRrc::IDLE_START;
        bool sat0HasSrcAt700 = false;
        bool sat1HasTgtAt700 = false;
        bool sat0HasSrcAtEnd = true;
        bool sat1HasTgtAtEnd = false;
        NrUeManager::State sat1TgtStateAtEnd = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint16_t ueFinalCell = 0;
        uint16_t ueFinalRnti = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalHoCell = 0;
        uint32_t rlfConnReleaseCount = 0;
        uint64_t ulRxBeforeRelease = 0;
        uint64_t ulRxAfterRelease = 0;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                MilliSeconds(200),
                52,
                50,
                40,
                false);
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            hasRealProto0 = (sat0Rrc->GetObject<nr::NrGnbRrcProtocolReal>() != nullptr);
            hasRealProto1 = (sat1Rrc->GetObject<nr::NrGnbRrcProtocolReal>() != nullptr);

            // Connect a remote host to PGW to verify post-release UL data continuity on Sat 1.
            NodeContainer remoteHostContainer;
            remoteHostContainer.Create(1);
            Ptr<Node> remoteHost = remoteHostContainer.Get(0);
            InternetStackHelper internet;
            internet.Install(remoteHostContainer);

            PointToPointHelper p2ph;
            p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
            p2ph.SetDeviceAttribute("Mtu", UintegerValue(2500));
            p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
            NetDeviceContainer internetDevs =
                p2ph.Install(s.epcHelper->GetPgwNode(), remoteHost);
            Ipv4AddressHelper ipv4h;
            ipv4h.SetBase("1.0.0.0", "255.0.0.0");
            Ipv4InterfaceContainer internetIfaces = ipv4h.Assign(internetDevs);
            Ipv4Address remoteHostAddr = internetIfaces.GetAddress(1);

            Ipv4StaticRoutingHelper routingHelper;
            Ptr<Ipv4StaticRouting> remoteRouting =
                routingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>());
            remoteRouting->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
            Ptr<Ipv4StaticRouting> ueRouting =
                routingHelper.GetStaticRouting(s.ueNodes.Get(0)->GetObject<Ipv4>());
            ueRouting->SetDefaultRoute(s.epcHelper->GetUeDefaultGatewayAddress(), 1);

            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrEpcX2> sat1X2 = s.satNodes.Get(1)->GetObject<NrEpcX2>();
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(750);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            ueRrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalHoCell)));
            ueRrc->TraceConnectWithoutContext(
                "RadioLinkFailureCause",
                MakeBoundCallback(
                    +[](uint32_t* c,
                        uint64_t,
                        uint16_t,
                        uint16_t,
                        uint16_t,
                        std::string cause,
                        int64_t,
                        int64_t) {
                        if (cause == "CONNECTION_RELEASE")
                        {
                            ++(*c);
                        }
                    },
                    &rlfConnReleaseCount));

            constexpr uint16_t ulPort = 9021;
            PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            ApplicationContainer sinkApps = sinkHelper.Install(remoteHost);
            sinkApps.Start(MilliSeconds(595));
            sinkApps.Stop(MilliSeconds(830));

            // Pre-release burst [600ms, 670ms] confirms live post-CHO UL UDP delivery on Sat 1;
            // post-release burst [710ms, 810ms] confirms stale source release at t=700ms does not
            // interrupt Target Sat 1 user-plane delivery.
            UdpClientHelper ulPreClient(remoteHostAddr, ulPort);
            ulPreClient.SetAttribute("MaxPackets", UintegerValue(6));
            ulPreClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulPreClient.SetAttribute("PacketSize", UintegerValue(300));
            ApplicationContainer ulPreApps = ulPreClient.Install(s.ueNodes.Get(0));
            ulPreApps.Start(MilliSeconds(600));
            ulPreApps.Stop(MilliSeconds(670));

            UdpClientHelper ulPostClient(remoteHostAddr, ulPort);
            ulPostClient.SetAttribute("MaxPackets", UintegerValue(10));
            ulPostClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulPostClient.SetAttribute("PacketSize", UintegerValue(300));
            ApplicationContainer ulPostApps = ulPostClient.Install(s.ueNodes.Get(0));
            ulPostApps.Start(MilliSeconds(710));
            ulPostApps.Stop(MilliSeconds(810));

            Simulator::Schedule(MilliSeconds(200), [&, alg = s.srcChoAlg]() {
                srcRnti = ueRrc->GetRnti();
                alg->EvaluateAllUes();
            });

            // t = 380ms: CHO delivered over real RRC; sever source Uu RRC DL and tear down ISL
            // so Target Sat 1's X2 UE CONTEXT RELEASE does not reach Source Sat 0.
            Simulator::Schedule(MilliSeconds(380), [&, sat0X2, sat1X2]() {
                spy.dropAllReconfigs = true;
                sat0X2->RemoveX2Interface(cell1);
                sat1X2->RemoveX2Interface(cell0);
            });

            // t = 700ms: UE has completed CHO on Target Sat 1; Source Sat 0 still holds stale
            // srcRnti and invokes UeContextReleaseCommand -> DoSendRrcConnectionRelease.
            Simulator::Schedule(MilliSeconds(700), [&, ueDev = s.ueDev]() {
                ulRxBeforeRelease = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
                ueCellAt700 = ueRrc->GetCellId();
                ueStateAt700 = ueRrc->GetState();
                tgtRntiAt700 = ueRrc->GetRnti();
                sat0HasSrcAt700 = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
                sat1HasTgtAt700 = (tgtRntiAt700 != 0) && sat1Rrc->HasUeManager(tgtRntiAt700);
                sat0Rrc->GetS1SapUser()->UeContextReleaseCommand(ueDev->GetImsi(), srcRnti);
            });

            Simulator::Stop(MilliSeconds(830));
            Simulator::Run();

            sat0HasSrcAtEnd = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
            sat1HasTgtAtEnd = (tgtRntiAt700 != 0) && sat1Rrc->HasUeManager(tgtRntiAt700);
            if (sat1HasTgtAtEnd)
            {
                sat1TgtStateAtEnd = sat1Rrc->GetUeManager(tgtRntiAt700)->GetState();
            }
            ueFinalCell = ueRrc->GetCellId();
            ueFinalRnti = ueRrc->GetRnti();
            ueFinalState = ueRrc->GetState();
            const uint64_t ulRxTotal = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
            ulRxAfterRelease =
                (ulRxTotal >= ulRxBeforeRelease) ? (ulRxTotal - ulRxBeforeRelease) : 0;
        }

        NS_TEST_ASSERT_MSG_EQ(hasRealProto0,
                              true,
                              "Source Sat 0 must use NrGnbRrcProtocolReal (UseIdealRrc=false)");
        NS_TEST_ASSERT_MSG_EQ(hasRealProto1,
                              true,
                              "Target Sat 1 must use NrGnbRrcProtocolReal (UseIdealRrc=false)");
        NS_TEST_ASSERT_MSG_EQ(hoStartCount, 1u, "Real-RRC CondEventT1 CHO must execute once");
        NS_TEST_ASSERT_MSG_EQ(hoEndOkCount, 1u, "Real-RRC CHO to Target Sat 1 must complete");
        NS_TEST_ASSERT_MSG_EQ(finalHoCell, cell1, "CHO must complete on Target Sat 1");
        NS_TEST_ASSERT_MSG_GT(ulRxBeforeRelease,
                              0u,
                              "Post-CHO UL UDP traffic over Target Sat 1 must succeed before "
                              "stale source release at t=700ms");
        NS_TEST_ASSERT_MSG_EQ(ueCellAt700,
                              cell1,
                              "UE must be attached to Target Sat 1 before stale source release");
        NS_TEST_ASSERT_MSG_EQ(ueStateAt700,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must be CONNECTED_NORMALLY on Target Sat 1 at t=700ms");
        NS_TEST_ASSERT_MSG_EQ(sat0HasSrcAt700,
                              true,
                              "Source Sat 0 must still hold stale srcRnti before release");
        NS_TEST_ASSERT_MSG_EQ(sat1HasTgtAt700,
                              true,
                              "Target Sat 1 must hold active tgtRnti before stale source release");

        NS_TEST_EXPECT_MSG_EQ(sat0HasSrcAtEnd,
                              false,
                              "Source Sat 0 must remove its own stale srcRnti context");
        NS_TEST_EXPECT_MSG_EQ(rlfConnReleaseCount,
                              0u,
                              "Stale source NrGnbRrcProtocolReal::DoSendRrcConnectionRelease must "
                              "be dropped and must not trigger RLF_CONNECTION_RELEASE on UE "
                              "(3GPP TS 38.331 Sec. 5.3.8.3 / TS 38.300 Sec. 9.2.3.4)");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell,
                              cell1,
                              "UE must remain on Target Sat 1 after stale source release");
        NS_TEST_EXPECT_MSG_EQ(ueFinalRnti,
                              tgtRntiAt700,
                              "UE target C-RNTI must remain unchanged after stale source release");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must remain CONNECTED_NORMALLY on Target Sat 1 after stale "
                              "source release");
        NS_TEST_EXPECT_MSG_EQ(sat1HasTgtAtEnd,
                              true,
                              "Target Sat 1 must retain active tgtRnti context (must not be "
                              "destroyed by stale source release)");
        NS_TEST_EXPECT_MSG_EQ(sat1TgtStateAtEnd,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Target Sat 1 UE manager must remain CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_GT(ulRxAfterRelease,
                              0u,
                              "Post-CHO UL UDP traffic over Target Sat 1 must continue after "
                              "stale source release");
    }

    /**
     * @brief Sub-test B: Reactive X2 handover in Real RRC mode where Target Sat 1's X2 UE CONTEXT
     *        RELEASE is lost and Source Sat 0's HandoverLeavingTimeout expires naturally after
     *        handover completion. Source's SendRrcConnectionRelease must not kill Target Sat 1.
     */
    void VerifyReactiveHoLateLeavingTimeoutPreservesTargetConnection()
    {
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t srcRnti = 0;
        uint16_t tgtRnti = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalHoCell = 0;
        uint32_t hoFailLeavingCount = 0;
        uint32_t rlfConnReleaseCount = 0;
        bool sat0HasSrcAtEnd = true;
        bool sat1HasTgtAtEnd = false;
        NrUeManager::State sat1TgtStateAtEnd = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint16_t ueFinalCell = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

        {
            NtnChoSimCleanupGuard cleanup;

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                MilliSeconds(200),
                52,
                50,
                40,
                false);
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrEpcX2> sat1X2 = s.satNodes.Get(1)->GetObject<NrEpcX2>();

            sat0Rrc->SetAttribute("HandoverLeavingTimeoutDuration", TimeValue(MilliSeconds(120)));

            struct HoStartCtx
            {
                Ptr<NrEpcX2> sat0X2;
                Ptr<NrEpcX2> sat1X2;
                uint16_t cell0;
                uint16_t cell1;
                uint16_t* srcRnti;
            };
            HoStartCtx hoStartCtx{sat0X2, sat1X2, cell0, cell1, &srcRnti};

            ueRrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](HoStartCtx* ctx, uint64_t, uint16_t, uint16_t rnti, uint16_t) {
                        *ctx->srcRnti = rnti;
                        // Tear down ISL after HO command is received so UE CONTEXT RELEASE is
                        // lost and Source Sat 0's HandoverLeavingTimeout expires naturally.
                        ctx->sat0X2->RemoveX2Interface(ctx->cell1);
                        ctx->sat1X2->RemoveX2Interface(ctx->cell0);
                    },
                    &hoStartCtx));
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::tuple<uint32_t*, uint16_t*, uint16_t*> out,
                        uint64_t,
                        uint16_t cid,
                        uint16_t rnti) {
                        ++(*std::get<0>(out));
                        *std::get<1>(out) = cid;
                        *std::get<2>(out) = rnti;
                    },
                    std::make_tuple(&hoEndOkCount, &finalHoCell, &tgtRnti)));
            sat0Rrc->TraceConnectWithoutContext(
                "HandoverFailureLeaving",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &hoFailLeavingCount));
            ueRrc->TraceConnectWithoutContext(
                "RadioLinkFailureCause",
                MakeBoundCallback(
                    +[](uint32_t* c,
                        uint64_t,
                        uint16_t,
                        uint16_t,
                        uint16_t,
                        std::string cause,
                        int64_t,
                        int64_t) {
                        if (cause == "CONNECTION_RELEASE")
                        {
                            ++(*c);
                        }
                    },
                    &rlfConnReleaseCount));

            s.nrHelper->HandoverRequest(MilliSeconds(250), s.ueDev, sat0Dev, sat1Dev);

            Simulator::Stop(MilliSeconds(470));
            Simulator::Run();

            sat0HasSrcAtEnd = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
            sat1HasTgtAtEnd = (tgtRnti != 0) && sat1Rrc->HasUeManager(tgtRnti);
            if (sat1HasTgtAtEnd)
            {
                sat1TgtStateAtEnd = sat1Rrc->GetUeManager(tgtRnti)->GetState();
            }
            ueFinalCell = ueRrc->GetCellId();
            ueFinalState = ueRrc->GetState();
        }

        NS_TEST_ASSERT_MSG_EQ(hoEndOkCount,
                              1u,
                              "Reactive Real-RRC X2 HO to Target Sat 1 must complete");
        NS_TEST_ASSERT_MSG_EQ(finalHoCell, cell1, "Reactive HO must complete on Target Sat 1");
        NS_TEST_ASSERT_MSG_EQ(hoFailLeavingCount,
                              1u,
                              "Source Sat 0 HandoverLeavingTimeout must fire once naturally");
        NS_TEST_EXPECT_MSG_EQ(sat0HasSrcAtEnd,
                              false,
                              "Source Sat 0 must clean up its own stale srcRnti on timeout");
        NS_TEST_EXPECT_MSG_EQ(rlfConnReleaseCount,
                              0u,
                              "Late HandoverLeavingTimeout RrcConnectionRelease from Source Sat 0 "
                              "must be dropped and must not release UE on Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell,
                              cell1,
                              "UE must remain on Target Sat 1 after late HandoverLeavingTimeout");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must remain CONNECTED_NORMALLY on Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(sat1HasTgtAtEnd,
                              true,
                              "Target Sat 1 must retain active UE context");
        NS_TEST_EXPECT_MSG_EQ(sat1TgtStateAtEnd,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Target Sat 1 UE manager must remain CONNECTED_NORMALLY");
    }

    /**
     * @brief Sub-test C: Same-tick race between Source Sat 0 DoSendRrcConnectionRelease and UE
     *        autonomous CHO execution at t1Threshold. UE is still attached to Source Sat 0 when
     *        DoSendRrcConnectionRelease runs (send-time check passes), then switches to Target
     *        Sat 1 before delivery fires, verifying delivery-time IsUeAttachedToGnb re-check.
     */
    void VerifySameTickChoDeliveryRaceDropsStaleRelease()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t srcRnti = 0;
        bool attachedAtSendTime = false;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t finalHoCell = 0;
        uint32_t rlfConnReleaseCount = 0;
        uint16_t ueFinalCell = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;
        bool sat1HasUeAtEnd = false;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                MilliSeconds(200),
                52,
                50,
                40,
                false);
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrEpcX2> sat1X2 = s.satNodes.Get(1)->GetObject<NrEpcX2>();
            spy.Attach(sat0Rrc);

            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(750);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            ueRrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                        ++(*out.first);
                        *out.second = cid;
                    },
                    std::make_pair(&hoEndOkCount, &finalHoCell)));
            ueRrc->TraceConnectWithoutContext(
                "RadioLinkFailureCause",
                MakeBoundCallback(
                    +[](uint32_t* c,
                        uint64_t,
                        uint16_t,
                        uint16_t,
                        uint16_t,
                        std::string cause,
                        int64_t,
                        int64_t) {
                        if (cause == "CONNECTION_RELEASE")
                        {
                            ++(*c);
                        }
                    },
                    &rlfConnReleaseCount));

            Simulator::Schedule(MilliSeconds(200), [&, alg = s.srcChoAlg]() {
                srcRnti = ueRrc->GetRnti();
                alg->EvaluateAllUes();
            });

            // t = 380ms: OnChoT1Start is already scheduled at t = 550ms with an earlier UID.
            // Scheduling source release here for t = 550ms guarantees FIFO order at t = 550ms:
            //   1) OnChoT1Start queues ExecutePendingConditionalHandover (UID_exec > UID_rel)
            //   2) Source release runs while UE is STILL on (cell0, srcRnti), scheduling delivery
            //      (UID_deliver > UID_exec)
            //   3) ExecutePendingConditionalHandover switches UE to cell1 synchronously
            //   4) Delivery callback runs with UE already on cell1 and must drop via re-check.
            Simulator::Schedule(MilliSeconds(380), [&, sat0X2, sat1X2, ueDev = s.ueDev]() {
                spy.dropAllReconfigs = true;
                sat0X2->RemoveX2Interface(cell1);
                sat1X2->RemoveX2Interface(cell0);
                Simulator::Schedule(MilliSeconds(170), [&, ueDev]() {
                    attachedAtSendTime = (ueRrc->GetCellId() == cell0) &&
                                         (ueRrc->GetRnti() == srcRnti) &&
                                         (ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY);
                    sat0Rrc->GetS1SapUser()->UeContextReleaseCommand(ueDev->GetImsi(),
                                                                             srcRnti);
                });
            });

            Simulator::Stop(MilliSeconds(900));
            Simulator::Run();

            ueFinalCell = ueRrc->GetCellId();
            ueFinalState = ueRrc->GetState();
            const uint16_t finalRnti = ueRrc->GetRnti();
            sat1HasUeAtEnd = (finalRnti != 0) && sat1Rrc->HasUeManager(finalRnti);
        }

        NS_TEST_ASSERT_MSG_EQ(attachedAtSendTime,
                              true,
                              "UE must still be attached to (cell0, srcRnti) at send time so "
                              "delivery-time IsUeAttachedToGnb re-check is strictly exercised");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "UE must execute CHO despite same-tick source release");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "Delivery-time IsUeAttachedToGnb guard must drop stale release so "
                              "CHO completes on Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(finalHoCell, cell1, "CHO must complete on Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(rlfConnReleaseCount,
                              0u,
                              "Same-tick queued release must not fire RLF_CONNECTION_RELEASE");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, "UE must end on Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must reach CONNECTED_NORMALLY on Target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(sat1HasUeAtEnd,
                              true,
                              "Target Sat 1 must hold active UE context after CHO completion");
    }

    /**
     * @brief Sub-test D: Same-gNB stale-RNTI guard in IsUeAttachedToGnb. After CHO to Sat 1
     *        (with Sat 0 retaining stale origRnti due to removed ISL), Sat 1 legitimately releases
     *        the UE and the UE re-attaches to Sat 0 with a fresh newRnti != origRnti. Releasing
     *        stale origRnti on Sat 0 must not kill the UE's active newRnti connection on cell0.
     */
    void VerifySameCellStaleRntiReleasePreservesFreshConnection()
    {
        SpyGnbRrcSapUser spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t origRnti = 0;
        uint16_t sat1Rnti = 0;
        uint16_t newSat0Rnti = 0;
        uint16_t ueCellBeforeStaleRelease = 0;
        NrUeRrc::State ueStateBeforeStaleRelease = NrUeRrc::IDLE_START;
        bool sat0HasOrigBeforeStaleRelease = false;
        bool sat0HasNewBeforeStaleRelease = false;
        uint32_t rlfBeforeStaleRelease = 0;
        uint32_t rlfConnReleaseCount = 0;
        bool sat0HasOrigAtEnd = true;
        bool sat0HasNewAtEnd = false;
        NrUeManager::State sat0NewStateAtEnd = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint16_t ueFinalCell = 0;
        uint16_t ueFinalRnti = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

        {
            NtnChoSimCleanupGuard cleanup(&spy);

            // Equidistant satellites with 4x4/2x2 direct-path beamforming (for high real-RRC
            // SRB0/SRB1 SINR) and Sat 0 +5 dB TxPower so Sat 0 has strictly highest RSRP
            // (deterministic re-selection back to Sat 0) and identical slant range (zero TA
            // residual upon re-attach).
            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -5.0, 600000.0), Vector(0.0, 5.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                MilliSeconds(50),
                52,
                50,
                40,
                false);
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            sat0Dev->GetPhy(0)->SetTxPower(50.0);
            sat1Dev->GetPhy(0)->SetTxPower(45.0);
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrEpcX2> sat1X2 = s.satNodes.Get(1)->GetObject<NrEpcX2>();
            spy.Attach(sat0Rrc);

            // Active T1 window [400ms, 520ms] so it has expired before UE re-attaches to Sat 0.
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(120)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -5.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(600);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 5.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            ueRrc->TraceConnectWithoutContext(
                "RadioLinkFailureCause",
                MakeBoundCallback(
                    +[](uint32_t* c,
                        uint64_t,
                        uint16_t,
                        uint16_t,
                        uint16_t,
                        std::string cause,
                        int64_t,
                        int64_t) {
                        if (cause == "CONNECTION_RELEASE")
                        {
                            ++(*c);
                        }
                    },
                    &rlfConnReleaseCount));

            Simulator::Schedule(MilliSeconds(200), [&, alg = s.srcChoAlg]() {
                origRnti = ueRrc->GetRnti();
                alg->EvaluateAllUes();
            });

            // t = 340ms: tear down ISL so Sat 0 retains stale origRnti after UE executes CHO.
            Simulator::Schedule(MilliSeconds(340), [&, sat0X2, sat1X2]() {
                spy.dropAllReconfigs = true;
                sat0X2->RemoveX2Interface(cell1);
                sat1X2->RemoveX2Interface(cell0);
            });

            // t = 540ms: UE is CONNECTED_NORMALLY on Sat 1; Sat 1 legitimately releases UE so UE
            // re-selects strongest Sat 0 and re-attaches with fresh newSat0Rnti != origRnti.
            Simulator::Schedule(MilliSeconds(540), [&, ueDev = s.ueDev]() {
                sat1Rnti = ueRrc->GetRnti();
                spy.dropAllReconfigs = false;
                sat1Rrc->GetS1SapUser()->UeContextReleaseCommand(ueDev->GetImsi(),
                                                                         sat1Rnti);
            });

            // t = 1050ms: UE has re-attached to Sat 0 (same cell0!) with newSat0Rnti != origRnti.
            // Now release stale origRnti on Sat 0: must NOT kill active newSat0Rnti on cell0.
            Simulator::Schedule(MilliSeconds(1050), [&, ueDev = s.ueDev]() {
                ueCellBeforeStaleRelease = ueRrc->GetCellId();
                ueStateBeforeStaleRelease = ueRrc->GetState();
                newSat0Rnti = ueRrc->GetRnti();
                sat0HasOrigBeforeStaleRelease = (origRnti != 0) && sat0Rrc->HasUeManager(origRnti);
                sat0HasNewBeforeStaleRelease =
                    (newSat0Rnti != 0) && sat0Rrc->HasUeManager(newSat0Rnti);
                rlfBeforeStaleRelease = rlfConnReleaseCount;
                sat0Rrc->GetS1SapUser()->UeContextReleaseCommand(ueDev->GetImsi(),
                                                                         origRnti);
            });

            Simulator::Stop(MilliSeconds(1200));
            Simulator::Run();

            sat0HasOrigAtEnd = (origRnti != 0) && sat0Rrc->HasUeManager(origRnti);
            sat0HasNewAtEnd = (newSat0Rnti != 0) && sat0Rrc->HasUeManager(newSat0Rnti);
            if (sat0HasNewAtEnd)
            {
                sat0NewStateAtEnd = sat0Rrc->GetUeManager(newSat0Rnti)->GetState();
            }
            ueFinalCell = ueRrc->GetCellId();
            ueFinalRnti = ueRrc->GetRnti();
            ueFinalState = ueRrc->GetState();
        }

        NS_TEST_ASSERT_MSG_EQ(rlfBeforeStaleRelease,
                              1u,
                              "Legitimate Sat 1 release must trigger RLF_CONNECTION_RELEASE once");
        NS_TEST_ASSERT_MSG_EQ(ueCellBeforeStaleRelease,
                              cell0,
                              "UE must re-select and re-attach to Sat 0 (cell0) before stale "
                              "origRnti release");
        NS_TEST_ASSERT_MSG_EQ(ueStateBeforeStaleRelease,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "Re-attached UE must reach CONNECTED_NORMALLY on Sat 0");
        NS_TEST_ASSERT_MSG_NE(newSat0Rnti,
                              origRnti,
                              "Re-attached UE must hold a fresh C-RNTI distinct from stale "
                              "origRnti on the same cell0");
        NS_TEST_ASSERT_MSG_EQ(sat0HasOrigBeforeStaleRelease,
                              true,
                              "Sat 0 must still hold stale origRnti before releasing it");
        NS_TEST_ASSERT_MSG_EQ(sat0HasNewBeforeStaleRelease,
                              true,
                              "Sat 0 must hold active newSat0Rnti before stale origRnti release");

        NS_TEST_EXPECT_MSG_EQ(sat0HasOrigAtEnd,
                              false,
                              "Sat 0 must remove stale origRnti context");
        NS_TEST_EXPECT_MSG_EQ(rlfConnReleaseCount,
                              1u,
                              "Stale origRnti release on same cell0 must be dropped by RNTI check "
                              "in IsUeAttachedToGnb (no second RLF_CONNECTION_RELEASE)");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell0, "UE must remain on cell0");
        NS_TEST_EXPECT_MSG_EQ(ueFinalRnti,
                              newSat0Rnti,
                              "UE must keep its active newSat0Rnti on cell0");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must remain CONNECTED_NORMALLY on cell0 with newSat0Rnti");
        NS_TEST_EXPECT_MSG_EQ(sat0HasNewAtEnd,
                              true,
                              "Sat 0 must retain active newSat0Rnti UE manager");
        NS_TEST_EXPECT_MSG_EQ(sat0NewStateAtEnd,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Sat 0 active newSat0Rnti UE manager must stay CONNECTED_NORMALLY");
    }

    /**
     * @brief Sub-test E: Positive control verifying legitimate RrcConnectionRelease in Real RRC
     *        mode still releases an actively attached UE on its current serving cell and RNTI.
     */
    void VerifyLegitimateReleaseStillReleasesAttachedUe()
    {
        uint16_t cell0 = 0;
        uint16_t srcRnti = 0;
        bool attachedAt250 = false;
        uint32_t rlfAt260 = 0;
        bool sat0HasSrcAt260 = true;
        NrUeRrc::State ueStateAt260 = NrUeRrc::CONNECTED_NORMALLY;

        {
            NtnChoSimCleanupGuard cleanup;

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventT1",
                                                   false,
                                                   MilliSeconds(200),
                                                   52,
                                                   50,
                                                   40,
                                                   false);
            cell0 = s.cellIds[0];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            ueRrc->TraceConnectWithoutContext(
                "RadioLinkFailureCause",
                MakeBoundCallback(
                    +[](uint32_t* c,
                        uint64_t,
                        uint16_t,
                        uint16_t,
                        uint16_t,
                        std::string cause,
                        int64_t,
                        int64_t) {
                        if (cause == "CONNECTION_RELEASE")
                        {
                            ++(*c);
                        }
                    },
                    &rlfAt260));

            Simulator::Schedule(MilliSeconds(250), [&, ueDev = s.ueDev]() {
                srcRnti = ueRrc->GetRnti();
                attachedAt250 = (ueRrc->GetCellId() == cell0) && (srcRnti != 0) &&
                                (ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY) &&
                                sat0Rrc->HasUeManager(srcRnti);
                sat0Rrc->GetS1SapUser()->UeContextReleaseCommand(ueDev->GetImsi(), srcRnti);
            });

            Simulator::Schedule(MilliSeconds(260), [&]() {
                sat0HasSrcAt260 = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
                ueStateAt260 = ueRrc->GetState();
            });

            Simulator::Stop(MilliSeconds(270));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(attachedAt250,
                              true,
                              "UE must be CONNECTED_NORMALLY on Sat 0 at t=250ms");
        NS_TEST_EXPECT_MSG_EQ(rlfAt260,
                              1u,
                              "Legitimate Real-RRC RrcConnectionRelease for attached UE must "
                              "still be delivered and trigger RLF_CONNECTION_RELEASE");
        NS_TEST_EXPECT_MSG_EQ(sat0HasSrcAt260,
                              false,
                              "Serving Sat 0 must remove UE context upon legitimate release");
        NS_TEST_EXPECT_MSG_NE(ueStateAt260,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must leave CONNECTED_NORMALLY upon legitimate release");
    }

    /**
     * @brief Sub-test F: Null-SAP (HANDOVER_JOINING), removed-RNTI, unknown-RNTI, and full-stack
     *        HANDOVER_JOINING UeContextReleaseCommand guards in NrGnbRrcProtocolReal.
     */
    void VerifyNullSapUnknownRntiAndHandoverJoiningGuards()
    {
        // Part F1: Isolated unit check of null SAP provider (exact HANDOVER_JOINING state right
        // after DoSetupUe sets m_gnbRrcSapProviderMap[rnti] = nullptr).
        {
            Config::Reset();
            StubGnbRrcSapProvider stubProvider;
            Ptr<nr::NrGnbRrcProtocolReal> proto = CreateObject<nr::NrGnbRrcProtocolReal>();
            RealRrcProtoCleanupGuard cleanup(proto);
            proto->SetNrGnbRrcSapProvider(&stubProvider);

            constexpr uint16_t joinRnti = 7;
            NrGnbRrcSapUser::SetupUeParameters setupParams{};
            proto->GetNrGnbRrcSapUser()->SetupUe(joinRnti, setupParams);
            NS_TEST_ASSERT_MSG_EQ(proto->GetUeRrcSapProvider(joinRnti),
                                  nullptr,
                                  "DoSetupUe must initialize HANDOVER_JOINING RNTI SAP to nullptr");
            NS_TEST_ASSERT_MSG_EQ(Simulator::IsFinished(),
                                  true,
                                  "Simulator queue must be empty before "
                                  "SendRrcConnectionRelease");

            NrRrcSap::RrcConnectionRelease releaseMsg{};
            releaseMsg.rrcTransactionIdentifier = 1;
            proto->GetNrGnbRrcSapUser()->SendRrcConnectionRelease(joinRnti, releaseMsg);

            // Check BEFORE Simulator::Run() so unpatched code (which schedules a nullptr
            // RecvRrcConnectionRelease event) fails cleanly with exit code 1 instead of SIGSEGV.
            const bool droppedNullSap = Simulator::IsFinished();
            NS_TEST_EXPECT_MSG_EQ(
                droppedNullSap,
                true,
                "NrGnbRrcProtocolReal::DoSendRrcConnectionRelease must drop null-SAP "
                "HANDOVER_JOINING RNTI without scheduling a nullptr delivery event");
            if (!droppedNullSap)
            {
                return;
            }
            Simulator::Run();

            // Part F2: Already-removed RNTI and unknown RNTI must drop cleanly without hitting
            // NS_ASSERT_MSG in GetUeRrcSapProvider() or scheduling any event.
            proto->GetNrGnbRrcSapUser()->RemoveUe(joinRnti);
            proto->GetNrGnbRrcSapUser()->SendRrcConnectionRelease(joinRnti, releaseMsg);
            NS_TEST_ASSERT_MSG_EQ(Simulator::IsFinished(),
                                  true,
                                  "DoSendRrcConnectionRelease must drop already-removed RNTI "
                                  "without asserting or scheduling");

            constexpr uint16_t unknownRnti = 999;
            proto->GetNrGnbRrcSapUser()->SendRrcConnectionRelease(unknownRnti, releaseMsg);
            NS_TEST_ASSERT_MSG_EQ(Simulator::IsFinished(),
                                  true,
                                  "DoSendRrcConnectionRelease must drop unknown RNTI without "
                                  "asserting or scheduling");
            Simulator::Run();
        }

        // Part F3: Full-stack Real-RRC HANDOVER_JOINING UeContextReleaseCommand on a prepared
        // CHO target cell whose UE SAP provider is still nullptr must not SIGSEGV and must leave
        // the UE's active source connection unaffected.
        uint16_t cell0 = 0;
        uint16_t srcRnti = 0;
        uint16_t joinRnti = 0;
        NrUeManager::State joinStateBeforeRelease = NrUeManager::INITIAL_RANDOM_ACCESS;
        bool joinSapWasNull = false;
        bool sat1HasJoinAtEnd = true;
        bool sat0HasSrcAtEnd = false;
        uint32_t rlfConnReleaseCount = 0;
        uint16_t ueFinalCell = 0;
        uint16_t ueFinalRnti = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

        {
            NtnChoSimCleanupGuard cleanup;

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                MilliSeconds(200),
                52,
                50,
                40,
                false);
            cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<nr::NrGnbRrcProtocolReal> sat1Proto =
                sat1Rrc->GetObject<nr::NrGnbRrcProtocolReal>();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrEpcX2> sat1X2 = s.satNodes.Get(1)->GetObject<NrEpcX2>();

            // Far-future tServiceStop so Sat 1 stays in HANDOVER_JOINING while UE stays on Sat 0.
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(10.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            ueRrc->TraceConnectWithoutContext(
                "RadioLinkFailureCause",
                MakeBoundCallback(
                    +[](uint32_t* c,
                        uint64_t,
                        uint16_t,
                        uint16_t,
                        uint16_t,
                        std::string cause,
                        int64_t,
                        int64_t) {
                        if (cause == "CONNECTION_RELEASE")
                        {
                            ++(*c);
                        }
                    },
                    &rlfConnReleaseCount));

            Simulator::Schedule(MilliSeconds(200), [&, alg = s.srcChoAlg]() {
                srcRnti = ueRrc->GetRnti();
                alg->EvaluateAllUes();
            });

            // t = 350ms: Sat 1 has admitted HANDOVER_JOINING context with null UE SAP provider.
            // Tear down ISL so Target Sat 1's local cleanup does not disturb Source Sat 0, then
            // invoke UeContextReleaseCommand on Target Sat 1's HANDOVER_JOINING RNTI.
            Simulator::Schedule(
                MilliSeconds(350),
                [&, sat0X2, sat1X2, sat1Proto, cell1, ueDev = s.ueDev]() {
                    sat0X2->RemoveX2Interface(cell1);
                    sat1X2->RemoveX2Interface(cell0);
                    if (!sat1Rrc->GetUeMap().empty())
                    {
                        joinRnti = sat1Rrc->GetUeMap().begin()->first;
                        joinStateBeforeRelease = sat1Rrc->GetUeManager(joinRnti)->GetState();
                        joinSapWasNull =
                            sat1Proto && (sat1Proto->GetUeRrcSapProvider(joinRnti) == nullptr);
                        sat1Rrc->GetS1SapUser()->UeContextReleaseCommand(ueDev->GetImsi(),
                                                                                 joinRnti);
                    }
                });

            Simulator::Stop(MilliSeconds(550));
            Simulator::Run();

            sat1HasJoinAtEnd = (joinRnti != 0) && sat1Rrc->HasUeManager(joinRnti);
            sat0HasSrcAtEnd = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
            ueFinalCell = ueRrc->GetCellId();
            ueFinalRnti = ueRrc->GetRnti();
            ueFinalState = ueRrc->GetState();
        }

        NS_TEST_ASSERT_MSG_NE(joinRnti,
                              0u,
                              "Target Sat 1 must admit a HANDOVER_JOINING context during CHO prep");
        NS_TEST_ASSERT_MSG_EQ(joinStateBeforeRelease,
                              NrUeManager::HANDOVER_JOINING,
                              "Target Sat 1 UE manager must be in HANDOVER_JOINING state");
        NS_TEST_ASSERT_MSG_EQ(joinSapWasNull,
                              true,
                              "Target Sat 1 HANDOVER_JOINING context must have null UE SAP");
        NS_TEST_EXPECT_MSG_EQ(sat1HasJoinAtEnd,
                              false,
                              "Target Sat 1 must clean up its HANDOVER_JOINING context without "
                              "SIGSEGV");
        NS_TEST_EXPECT_MSG_EQ(rlfConnReleaseCount,
                              0u,
                              "Releasing HANDOVER_JOINING context on Target Sat 1 must not "
                              "affect UE attached to Source Sat 0");
        NS_TEST_EXPECT_MSG_EQ(sat0HasSrcAtEnd,
                              true,
                              "Source Sat 0 must keep UE context intact");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell0, "UE must stay on Source Sat 0");
        NS_TEST_EXPECT_MSG_EQ(ueFinalRnti, srcRnti, "UE must keep Source Sat 0 C-RNTI");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must stay CONNECTED_NORMALLY on Source Sat 0");
    }

    void DoRun() override
    {
        VerifyPostChoStaleSourceReleasePreservesTargetConnection();
        VerifyReactiveHoLateLeavingTimeoutPreservesTargetConnection();
        VerifySameTickChoDeliveryRaceDropsStaleRelease();
        VerifySameCellStaleRntiReleasePreservesFreshConnection();
        VerifyLegitimateReleaseStillReleasesAttachedUe();
        VerifyNullSapUnknownRntiAndHandoverJoiningGuards();
    }
};

// -----------------------------------------------------------------------------
// Case 12: gNB RecvRrcConnectionRequest Reset & Reconnection (TS 38.331 5.3.3.3/4)
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Forwarding proxy on NrUeRrcSapUser to optionally drop ideal UE context remove
 *        requests (simulating silent UE link loss where gNB context stays live) and count
 *        UE uplink RRC signaling messages.
 */
class SpyUeRrcSapUser : public NrUeRrcSapUser
{
  public:
    /**
     * @brief Attach this proxy in front of the UE RRC's active NrUeRrcSapUser.
     *
     * @param ueRrc UE RRC instance to observe.
     */
    void Attach(Ptr<NrUeRrc> ueRrc)
    {
        Detach();
        if (ueRrc)
        {
            m_ueRrc = ueRrc;
            m_inner = ueRrc->GetNrUeRrcSapUser();
            ueRrc->SetNrUeRrcSapUser(this);
        }
    }

    /**
     * @brief Restore the original NrUeRrcSapUser before simulator disposal.
     */
    void Detach()
    {
        if (m_ueRrc && m_inner)
        {
            m_ueRrc->SetNrUeRrcSapUser(m_inner);
        }
        m_ueRrc = nullptr;
        m_inner = nullptr;
    }

    /**
     * @brief Reset signaling counters.
     */
    void ResetCounters()
    {
        connReqSentCount = 0;
        connSetupCompleteSentCount = 0;
        reconfigCompleteSentCount = 0;
    }

    void Setup(SetupParameters params) override
    {
        m_inner->Setup(params);
    }

    void SendRrcConnectionRequest(RrcConnectionRequest msg) override
    {
        ++connReqSentCount;
        m_inner->SendRrcConnectionRequest(msg);
    }

    void SendRrcConnectionSetupCompleted(RrcConnectionSetupCompleted msg) override
    {
        ++connSetupCompleteSentCount;
        m_inner->SendRrcConnectionSetupCompleted(msg);
    }

    void SendRrcConnectionReconfigurationCompleted(
        RrcConnectionReconfigurationCompleted msg) override
    {
        ++reconfigCompleteSentCount;
        m_inner->SendRrcConnectionReconfigurationCompleted(msg);
    }

    void SendRrcConnectionReestablishmentRequest(RrcConnectionReestablishmentRequest msg) override
    {
        m_inner->SendRrcConnectionReestablishmentRequest(msg);
    }

    void SendRrcConnectionReestablishmentComplete(RrcConnectionReestablishmentComplete msg) override
    {
        m_inner->SendRrcConnectionReestablishmentComplete(msg);
    }

    void SendMeasurementReport(MeasurementReport msg) override
    {
        m_inner->SendMeasurementReport(msg);
    }

    void SendIdealUeContextRemoveRequest(uint16_t rnti) override
    {
        if (dropIdealContextRemove)
        {
            ++droppedContextRemoveCount;
            return;
        }
        m_inner->SendIdealUeContextRemoveRequest(rnti);
    }

    void SendIdealBwpSwitchIndication(uint16_t rnti, uint8_t bwpId) override
    {
        m_inner->SendIdealBwpSwitchIndication(rnti, bwpId);
    }

    bool dropIdealContextRemove{false};    ///< Suppress ideal context remove when true
    uint32_t droppedContextRemoveCount{0}; ///< Count of suppressed ideal context removes
    uint32_t connReqSentCount{0};          ///< Count of RrcConnectionRequest sent by UE
    uint32_t connSetupCompleteSentCount{0}; ///< Count of RrcConnectionSetupComplete sent by UE
    uint32_t reconfigCompleteSentCount{0}; ///< Count of RrcConnectionReconfigComplete sent by UE

  private:
    Ptr<NrUeRrc> m_ueRrc;             ///< Observed UE RRC
    NrUeRrcSapUser* m_inner{nullptr}; ///< Original UE RRC SAP user
};

/**
 * @ingroup tests
 * @brief Forwarding proxy on NrGnbCmacSapUser that can deterministically reuse an existing
 *        C-RNTI once during contention-based random access.
 */
class ReuseRntiCmacSapUser : public NrGnbCmacSapUser
{
  public:
    /**
     * @brief Attach this proxy to a single gNB MAC component carrier.
     *
     * @param mac Target gNB MAC instance.
     * @param inner Original NrGnbCmacSapUser owned by NrGnbRrc.
     * @param sharedReuseRnti Optional pointer to a shared one-shot RNTI override.
     */
    void Attach(Ptr<NrGnbMac> mac, NrGnbCmacSapUser* inner, uint16_t* sharedReuseRnti)
    {
        Detach();
        if (mac && inner)
        {
            m_mac = mac;
            m_inner = inner;
            m_sharedReuseRnti = sharedReuseRnti;
            m_mac->SetGnbCmacSapUser(this);
        }
    }

    /**
     * @brief Restore the original NrGnbCmacSapUser before simulator disposal.
     */
    void Detach()
    {
        if (m_mac && m_inner)
        {
            m_mac->SetGnbCmacSapUser(m_inner);
        }
        m_mac = nullptr;
        m_inner = nullptr;
        m_sharedReuseRnti = nullptr;
    }

    uint16_t AllocateTemporaryCellRnti() override
    {
        if (m_sharedReuseRnti && *m_sharedReuseRnti != 0)
        {
            const uint16_t reused = *m_sharedReuseRnti;
            *m_sharedReuseRnti = 0;
            ++reusedCount;
            return reused;
        }
        return m_inner->AllocateTemporaryCellRnti();
    }

    void NotifyLcConfigResult(uint16_t rnti, uint8_t lcid, bool success) override
    {
        m_inner->NotifyLcConfigResult(rnti, lcid, success);
    }

    void RrcConfigurationUpdateInd(UeConfig params) override
    {
        m_inner->RrcConfigurationUpdateInd(params);
    }

    bool IsRandomAccessCompleted(uint16_t rnti) override
    {
        return m_inner->IsRandomAccessCompleted(rnti);
    }

    uint32_t reusedCount{0}; ///< Count of times the shared RNTI override was returned

  private:
    Ptr<NrGnbMac> m_mac;                  ///< Observed gNB MAC instance
    NrGnbCmacSapUser* m_inner{nullptr};   ///< Original gNB RRC CMAC SAP user
    uint16_t* m_sharedReuseRnti{nullptr}; ///< Shared one-shot RNTI override across CCs
};

/**
 * @ingroup tests
 * @brief Forwarding proxy on NrMacSapProvider for SRB1 (LCID 1) NrRlcAm to observe BSR
 *        emissions, DL PDU transmissions, RLC/PDCP SNs, and NrRlcTag transmitting entity IDs.
 */
class SpySrb1MacSapProvider : public NrMacSapProvider
{
  public:
    /**
     * @brief Snapshot of a single DL SRB1 PDU passed from NrRlcAm to MAC.
     */
    struct TxPduRecord
    {
        Time time{Seconds(0)};  ///< Simulation time of TransmitPdu
        uint16_t rnti{0};       ///< UE C-RNTI
        uint8_t lcid{0};        ///< Logical channel ID
        bool isDataPdu{false};  ///< True for RLC-AM Data PDU, false for Control/STATUS PDU
        uint16_t rlcSn{0};      ///< RLC-AM sequence number (valid when isDataPdu is true)
        bool hasPdcpHdr{false}; ///< True when payload carries a PDCP header
        uint32_t pdcpSn{0};     ///< PDCP sequence number (valid when hasPdcpHdr is true)
        uint32_t txEntityId{0}; ///< NrRlcTag transmitting RLC entity ID
        uint32_t pduSize{0};    ///< Total RLC PDU byte size
    };

    /**
     * @brief Snapshot of a single BufferStatusReport emitted by NrRlcAm to MAC.
     */
    struct BsrRecord
    {
        Time time{Seconds(0)};     ///< Simulation time of BufferStatusReport
        uint16_t rnti{0};          ///< UE C-RNTI
        uint8_t lcid{0};           ///< Logical channel ID
        uint32_t txQueueSize{0};   ///< TX queue bytes reported
        uint32_t retxQueueSize{0}; ///< RETX queue bytes reported
        uint16_t statusPduSize{0}; ///< STATUS PDU bytes reported
    };

    /**
     * @brief Attach this spy to a specific SRB1 NrRlc instance.
     *
     * @param rlc SRB1 NrRlc instance to observe.
     * @param inner Original NrMacSapProvider (BwpManagerGnb::GetNrMacSapProvider()).
     */
    void Attach(Ptr<NrRlc> rlc, NrMacSapProvider* inner)
    {
        Detach();
        if (rlc && inner)
        {
            m_rlc = rlc;
            m_inner = inner;
            m_rlc->SetNrMacSapProvider(this);
        }
    }

    /**
     * @brief Restore the original NrMacSapProvider before simulator disposal.
     */
    void Detach()
    {
        if (m_rlc && m_inner)
        {
            m_rlc->SetNrMacSapProvider(m_inner);
        }
        m_rlc = nullptr;
        m_inner = nullptr;
    }

    /**
     * @brief Clear all recorded TX PDUs and BSRs.
     */
    void ClearRecords()
    {
        txPdus.clear();
        bsrs.clear();
    }

    void TransmitPdu(TransmitPduParameters params) override
    {
        TxPduRecord rec;
        rec.time = Simulator::Now();
        rec.rnti = params.rnti;
        rec.lcid = params.lcid;
        if (params.pdu)
        {
            rec.pduSize = params.pdu->GetSize();
            NrRlcTag rlcTag;
            if (params.pdu->FindFirstMatchingByteTag(rlcTag))
            {
                rec.txEntityId = rlcTag.GetTxEntityId();
            }
            Ptr<Packet> copy = params.pdu->Copy();
            NrRlcAmHeader rlcHdr;
            copy->RemoveHeader(rlcHdr);
            rec.isDataPdu = rlcHdr.IsDataPdu();
            if (rec.isDataPdu)
            {
                rec.rlcSn = rlcHdr.GetSequenceNumber().GetValue();
                if ((rlcHdr.GetFramingInfo() & NrRlcAmHeader::NO_FIRST_BYTE) == 0 &&
                    copy->GetSize() >= 2)
                {
                    NrPdcpHeader pdcpHdr;
                    copy->PeekHeader(pdcpHdr);
                    rec.hasPdcpHdr = true;
                    rec.pdcpSn = pdcpHdr.GetSequenceNumber();
                }
            }
        }
        txPdus.push_back(rec);
        m_inner->TransmitPdu(params);
    }

    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        BsrRecord rec;
        rec.time = Simulator::Now();
        rec.rnti = params.rnti;
        rec.lcid = params.lcid;
        rec.txQueueSize = params.txQueueSize;
        rec.retxQueueSize = params.retxQueueSize;
        rec.statusPduSize = params.statusPduSize;
        bsrs.push_back(rec);
        m_inner->BufferStatusReport(params);
    }

    std::vector<TxPduRecord> txPdus; ///< Recorded DL SRB1 TransmitPdu calls
    std::vector<BsrRecord> bsrs;     ///< Recorded DL SRB1 BufferStatusReport calls

  private:
    Ptr<NrRlc> m_rlc;                   ///< Observed SRB1 RLC entity
    NrMacSapProvider* m_inner{nullptr}; ///< Original MAC SAP provider
};

/**
 * @ingroup tests
 * @brief RAII guard that detaches all RRC, UE-RRC, CMAC, and SRB1-MAC proxies before calling
 *        Simulator::Destroy(), ensuring clean teardown on any early assertion failure.
 */
struct ConnReconnSimGuard
{
    /**
     * @brief Detach all registered proxies and destroy simulator state.
     */
    ~ConnReconnSimGuard()
    {
        for (auto* spy : gnbRrcSpies)
        {
            if (spy)
            {
                spy->Detach();
            }
        }
        if (ueRrcSpy)
        {
            ueRrcSpy->Detach();
        }
        for (auto* cmac : cmacSpies)
        {
            if (cmac)
            {
                cmac->Detach();
            }
        }
        if (srb1MacSpy)
        {
            srb1MacSpy->Detach();
        }
        Simulator::Destroy();
    }

    std::vector<SpyGnbRrcSapUser*> gnbRrcSpies;   ///< Registered gNB RRC SAP spies
    SpyUeRrcSapUser* ueRrcSpy{nullptr};           ///< Registered UE RRC SAP spy
    std::vector<ReuseRntiCmacSapUser*> cmacSpies; ///< Registered CMAC SAP spies
    SpySrb1MacSapProvider* srb1MacSpy{nullptr};   ///< Registered SRB1 MAC SAP spy
};

/**
 * @ingroup tests
 * @brief Build a complete synthetic UL SRB1 RLC-AM Data PDU encapsulating a PDCP DATA PDU
 *        and an UL-DCCH RRC payload for deterministic gNB SRB1 reset verification.
 *
 * @param rrcPayload Serialized UL-DCCH RRC message payload.
 * @param rlcSn 10-bit RLC-AM sequence number.
 * @param pdcpSn 12-bit PDCP sequence number.
 * @param txEntityId NrRlcTag transmitting RLC entity identifier.
 * @param pollingBit RLC-AM polling bit (STATUS_REPORT_NOT_REQUESTED or STATUS_REPORT_IS_REQUESTED).
 * @return Ready-to-deliver RLC-AM PDU packet with NrPdcpTag and NrRlcTag attached.
 */
Ptr<Packet>
BuildSyntheticUlSrb1RlcAmDataPdu(Ptr<Packet> rrcPayload,
                                 uint16_t rlcSn,
                                 uint32_t pdcpSn,
                                 uint32_t txEntityId,
                                 uint8_t pollingBit)
{
    Ptr<Packet> p = rrcPayload->Copy();

    NrPdcpHeader pdcpHdr;
    pdcpHdr.SetDcBit(NrPdcpHeader::DATA_PDU);
    pdcpHdr.SetSequenceNumber(pdcpSn);
    p->AddHeader(pdcpHdr);
    NrPdcpTag pdcpTag(Simulator::Now());
    p->AddByteTag(pdcpTag, 1, pdcpHdr.GetSerializedSize());

    NrRlcAmHeader rlcHdr;
    rlcHdr.SetDataPdu();
    rlcHdr.SetResegmentationFlag(NrRlcAmHeader::PDU);
    rlcHdr.SetPollingBit(pollingBit);
    rlcHdr.SetFramingInfo(NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE);
    rlcHdr.PushExtensionBit(NrRlcAmHeader::DATA_FIELD_FOLLOWS);
    rlcHdr.SetSequenceNumber(nr::SequenceNumber10(rlcSn));
    p->AddHeader(rlcHdr);

    NrRlcTag rlcTag;
    rlcTag.SetSenderTimestamp(Simulator::Now());
    rlcTag.SetTxEntityId(txEntityId);
    p->AddByteTag(rlcTag, 1, rlcHdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 Sec. 5.3.3.3 / 5.3.3.4 gNB RecvRrcConnectionRequest handling
 *        when an existing UE context is in CONNECTED_NORMALLY or HANDOVER_LEAVING:
 *        - Must NOT fall through into case HANDOVER_JOINING's break (which left UE context
 *          zombified in INITIAL_RANDOM_ACCESS without sending RrcConnectionSetup or arming
 *          ConnectionSetupTimeout);
 *        - Must reset SRB1 NrRlcAm and NrPdcp in-place (without calling DoSetupUe()), clearing
 *          stale TX/RX SNs, pending/retransmitting PDUs (cancelled HandoverCommand), RLC timers,
 *          peer entity ID, bumping local entity ID, emitting zeroed LCID 1 BSR, and clearing PDCP
 *          reordering window/timers/TX SDU buffers;
 *        - Must tear down stale DRBs and cancel CHO candidates;
 *        - Must reset non-default primary BWP back to default component carrier without breaking
 *          FDD DL scheduling;
 *        - Must work end-to-end in both Ideal RRC and Real RRC (UseIdealRrc=false) + EPC with
 *          NrPdcp::EnableReordering=true through RrcConnectionSetupComplete ->
 *          RrcConnectionReconfiguration -> active DL and UL DRB traffic;
 *        - Must arm ConnectionSetupTimeout and ConnectionRejectedTimeout (AdmitRrcConnectionRequest
 *          = false), while still ignoring RecvRrcConnectionRequest in HANDOVER_JOINING.
 */
class NrNtnGnbRrcConnRequestReconnectionTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnGnbRrcConnRequestReconnectionTestCase()
        : TestCase("3GPP TS 38.331 5.3.3.3 and 5.3.3.4 gNB RecvRrcConnectionRequest reset and "
                   "reconnection (Ideal and Real RRC, EPC, SRB1 RLC and PDCP, BWP)")
    {
    }

  private:
    /**
     * @brief Sub-tests A (Ideal RRC) and B (Real RRC): Full over-the-air same-RNTI reconnection
     *        from CONNECTED_NORMALLY with a prepared CHO candidate on Sat 1, EPC, and
     *        NrPdcp::EnableReordering=true (for Real RRC), verifying RrcConnectionSetup, CHO
     *        cancellation, SRB1 PDCP reset, DRB recreation, and active DL & UL UDP traffic.
     *
     * @param useIdealRrc True for Ideal RRC (Sub-test A), false for Real RRC (Sub-test B).
     */
    void VerifyReconnectFromConnectedNormally(bool useIdealRrc)
    {
        const std::string tag = useIdealRrc ? "[Sub-test A: Ideal CONNECTED_NORMALLY] "
                                            : "[Sub-test B: Real CONNECTED_NORMALLY] ";

        uint16_t cell0 = 0;
        uint16_t srcRnti = 0;
        uint16_t reuseRntiOnce = 0;
        uint32_t sat1UeCountBeforeReconn = 0;
        uint16_t sat1OldTargetRnti = 0;
        uint32_t sat1UeCountAtEnd = 999;
        bool sat1HasOldTargetAtEnd = true;
        uint16_t sat1NewTargetRnti = 0;
        uint32_t connSetupAfterReset = 0;
        uint32_t lastConnSetupDrbCount = 999;
        uint32_t setupUeAfterReset = 0;
        uint32_t ueConnReqSent = 0;
        uint32_t ueConnSetupCompleteSent = 0;
        uint32_t ueReconfigCompleteSent = 0;
        uint32_t reusedRntiCount = 0;
        bool pdcpReorderingEnabled = false;
        NrPdcp::Status srb1PdcpBeforeReset{0, 0};
        NrPdcp::Status srb1PdcpAtConnSetup{999, 999};
        uint32_t drbCountAtConnSetup = 999;
        uint32_t drbCountAtEnd = 0;
        NrUeManager::State gnbFinalState = NrUeManager::INITIAL_RANDOM_ACCESS;
        bool gnbHasSrcAtEnd = false;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;
        uint16_t ueFinalCell = 0;
        uint16_t ueFinalRnti = 0;
        NrEpcUeNas::State nasFinalState = NrEpcUeNas::OFF;
        uint64_t dlRxBytes = 0;
        uint64_t ulRxBytes = 0;

        {
            SpyGnbRrcSapUser spy0;
            SpyUeRrcSapUser ueSpy;
            ReuseRntiCmacSapUser cmacSpy0;
            ReuseRntiCmacSapUser cmacSpy1;
            ConnReconnSimGuard cleanup;
            cleanup.gnbRrcSpies.push_back(&spy0);
            cleanup.ueRrcSpy = &ueSpy;
            cleanup.cmacSpies.push_back(&cmacSpy0);
            cleanup.cmacSpies.push_back(&cmacSpy1);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                Seconds(2.0),
                52,
                50,
                40,
                useIdealRrc);
            if (!useIdealRrc)
            {
                Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
                Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(2.0)));
            }

            cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            ueRrc->SetAttribute("T300", TimeValue(Seconds(2.0)));

            spy0.Attach(sat0Rrc);
            ueSpy.Attach(ueRrc);
            cmacSpy0.Attach(sat0Dev->GetMac(0), sat0Rrc->GetNrGnbCmacSapUser(0), &reuseRntiOnce);
            cmacSpy1.Attach(sat0Dev->GetMac(1), sat0Rrc->GetNrGnbCmacSapUser(1), &reuseRntiOnce);

            // Connect a remote host to PGW for post-reconnection DL and UL UDP verification.
            NodeContainer remoteHostContainer;
            remoteHostContainer.Create(1);
            Ptr<Node> remoteHost = remoteHostContainer.Get(0);
            InternetStackHelper internet;
            internet.Install(remoteHostContainer);

            PointToPointHelper p2ph;
            p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
            p2ph.SetDeviceAttribute("Mtu", UintegerValue(2500));
            p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
            NetDeviceContainer internetDevs = p2ph.Install(s.epcHelper->GetPgwNode(), remoteHost);
            Ipv4AddressHelper ipv4h;
            ipv4h.SetBase("1.0.0.0", "255.0.0.0");
            Ipv4InterfaceContainer internetIfaces = ipv4h.Assign(internetDevs);
            Ipv4Address remoteHostAddr = internetIfaces.GetAddress(1);
            Ipv4Address ueAddr = s.ueNodes.Get(0)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();

            Ipv4StaticRoutingHelper routingHelper;
            routingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>())
                ->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
            routingHelper.GetStaticRouting(s.ueNodes.Get(0)->GetObject<Ipv4>())
                ->SetDefaultRoute(s.epcHelper->GetUeDefaultGatewayAddress(), 1);

            constexpr uint16_t dlPort = 9101;
            constexpr uint16_t ulPort = 9102;
            PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), dlPort));
            ApplicationContainer dlSinkApps = dlSinkHelper.Install(s.ueNodes.Get(0));
            dlSinkApps.Start(MilliSeconds(500));
            dlSinkApps.Stop(MilliSeconds(950));
            Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));

            UdpClientHelper dlClient(ueAddr, dlPort);
            dlClient.SetAttribute("MaxPackets", UintegerValue(25));
            dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            dlClient.SetAttribute("PacketSize", UintegerValue(200));
            ApplicationContainer dlClientApps = dlClient.Install(remoteHost);
            dlClientApps.Start(MilliSeconds(600));
            dlClientApps.Stop(MilliSeconds(900));

            PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            ApplicationContainer ulSinkApps = ulSinkHelper.Install(remoteHost);
            ulSinkApps.Start(MilliSeconds(500));
            ulSinkApps.Stop(MilliSeconds(950));
            Ptr<PacketSink> ulSink = DynamicCast<PacketSink>(ulSinkApps.Get(0));

            UdpClientHelper ulClient(remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(25));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulClient.SetAttribute("PacketSize", UintegerValue(200));
            ApplicationContainer ulClientApps = ulClient.Install(s.ueNodes.Get(0));
            ulClientApps.Start(MilliSeconds(600));
            ulClientApps.Stop(MilliSeconds(900));

            // Prepare a CHO candidate on Sat 1 with far-future T1 so Sat 1 holds a prepared
            // HANDOVER_JOINING context while UE stays CONNECTED_NORMALLY on Sat 0.
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));
            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(10.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            Simulator::Schedule(MilliSeconds(200), [&, alg = s.srcChoAlg]() {
                srcRnti = ueRrc->GetRnti();
                alg->EvaluateAllUes();
            });

            // t = 320 ms: UE drops link silently (gNB keeps CONNECTED_NORMALLY + CHO candidate).
            Simulator::Schedule(MilliSeconds(320), [&, sat0Rrc, sat1Rrc]() {
                sat1UeCountBeforeReconn = static_cast<uint32_t>(sat1Rrc->GetUeMap().size());
                if (!sat1Rrc->GetUeMap().empty())
                {
                    sat1OldTargetRnti = sat1Rrc->GetUeMap().begin()->first;
                }
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    PointerValue pv;
                    sat0Rrc->GetUeManager(srcRnti)->GetAttribute("Srb1", pv);
                    Ptr<NrSignalingRadioBearerInfo> srb1 = pv.Get<NrSignalingRadioBearerInfo>();
                    if (srb1 && srb1->m_pdcp)
                    {
                        BooleanValue reord;
                        srb1->m_pdcp->GetAttribute("EnableReordering", reord);
                        pdcpReorderingEnabled = reord.Get();
                        srb1PdcpBeforeReset = srb1->m_pdcp->GetStatus();
                    }
                }
                ueSpy.dropIdealContextRemove = true;
                ueRrc->ForceRadioLinkFailure();
            });

            // t = 330 ms: reconnect UE over the air to Sat 0 with the exact same C-RNTI.
            Simulator::Schedule(MilliSeconds(330), [&, sat0Dev, sat0Rrc, ueDev = s.ueDev]() {
                spy0.connSetupCount = 0;
                spy0.lastConnSetupDrbCount = 999;
                spy0.setupUeCount = 0;
                ueSpy.ResetCounters();
                spy0.onConnSetup = [&, sat0Rrc](uint16_t rnti, const NrRrcSap::RrcConnectionSetup&) {
                    if (rnti == srcRnti && sat0Rrc->HasUeManager(rnti))
                    {
                        Ptr<NrUeManager> mgr = sat0Rrc->GetUeManager(rnti);
                        PointerValue pv;
                        mgr->GetAttribute("Srb1", pv);
                        Ptr<NrSignalingRadioBearerInfo> srb1 = pv.Get<NrSignalingRadioBearerInfo>();
                        if (srb1 && srb1->m_pdcp)
                        {
                            srb1PdcpAtConnSetup = srb1->m_pdcp->GetStatus();
                        }
                        ObjectMapValue drbs;
                        mgr->GetAttribute("DataRadioBearerMap", drbs);
                        drbCountAtConnSetup = static_cast<uint32_t>(drbs.GetN());
                    }
                };
                reuseRntiOnce = srcRnti;
                ueDev->GetNas()->Connect(cell0, sat0Dev->GetBwpArfcn(0));
            });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            sat1UeCountAtEnd = static_cast<uint32_t>(sat1Rrc->GetUeMap().size());
            sat1HasOldTargetAtEnd =
                (sat1OldTargetRnti != 0) && sat1Rrc->HasUeManager(sat1OldTargetRnti);
            if (!sat1Rrc->GetUeMap().empty())
            {
                sat1NewTargetRnti = sat1Rrc->GetUeMap().begin()->first;
            }
            connSetupAfterReset = spy0.connSetupCount;
            lastConnSetupDrbCount = spy0.lastConnSetupDrbCount;
            setupUeAfterReset = spy0.setupUeCount;
            ueConnReqSent = ueSpy.connReqSentCount;
            ueConnSetupCompleteSent = ueSpy.connSetupCompleteSentCount;
            ueReconfigCompleteSent = ueSpy.reconfigCompleteSentCount;
            reusedRntiCount = cmacSpy0.reusedCount + cmacSpy1.reusedCount;
            gnbHasSrcAtEnd = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
            if (gnbHasSrcAtEnd)
            {
                Ptr<NrUeManager> mgr = sat0Rrc->GetUeManager(srcRnti);
                gnbFinalState = mgr->GetState();
                ObjectMapValue drbs;
                mgr->GetAttribute("DataRadioBearerMap", drbs);
                drbCountAtEnd = static_cast<uint32_t>(drbs.GetN());
            }
            ueFinalState = ueRrc->GetState();
            ueFinalCell = ueRrc->GetCellId();
            ueFinalRnti = ueRrc->GetRnti();
            nasFinalState = s.ueDev->GetNas()->GetState();
            dlRxBytes = dlSink->GetTotalRx();
            ulRxBytes = ulSink->GetTotalRx();
        }

        NS_TEST_ASSERT_MSG_NE(srcRnti, 0u, tag + "UE must attach to Sat 0 initially");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(sat1UeCountBeforeReconn,
                              1u,
                              tag + "Sat 1 must hold prepared CHO candidate before reconnection");
        NS_TEST_ASSERT_MSG_EQ(reusedRntiCount,
                              1u,
                              tag + "Reconnecting UE must reuse srcRnti via RACH");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(ueConnReqSent,
                              1u,
                              tag + "Reconnecting UE must transmit RrcConnectionRequest");

        if (!useIdealRrc)
        {
            NS_TEST_ASSERT_MSG_EQ(pdcpReorderingEnabled,
                                  true,
                                  tag + "SRB1 NrPdcp must have EnableReordering=true");
            NS_TEST_ASSERT_MSG_GT(srb1PdcpBeforeReset.txSn,
                                  0u,
                                  tag + "SRB1 PDCP TX SN must be non-zero before reconnection");
            NS_TEST_ASSERT_MSG_GT(srb1PdcpBeforeReset.rxSn,
                                  0u,
                                  tag + "SRB1 PDCP RX SN must be non-zero before reconnection");
        }

        NS_TEST_EXPECT_MSG_GT_OR_EQ(connSetupAfterReset,
                              1u,
                              tag + "gNB must send RrcConnectionSetup when resetting from "
                                     "CONNECTED_NORMALLY (must not hit HANDOVER_JOINING break)");
        NS_TEST_EXPECT_MSG_EQ(setupUeAfterReset,
                              0u,
                              tag + "Resetting UE context must NOT invoke DoSetupUe() in-place");
        NS_TEST_EXPECT_MSG_EQ(lastConnSetupDrbCount,
                              0u,
                              tag + "RrcConnectionSetup must carry empty drbToAddModList after "
                                     "stale DRB teardown");
        NS_TEST_EXPECT_MSG_EQ(drbCountAtConnSetup,
                              0u,
                              tag + "Stale DRBs must be cleared before RrcConnectionSetup");
        if (!useIdealRrc)
        {
            NS_TEST_EXPECT_MSG_EQ(srb1PdcpAtConnSetup.txSn,
                                  0u,
                                  tag + "SRB1 PDCP TX SN must be reset to 0 on context reset");
            NS_TEST_EXPECT_MSG_EQ(srb1PdcpAtConnSetup.rxSn,
                                  0u,
                                  tag + "SRB1 PDCP RX SN must be reset to 0 on context reset");
        }
        NS_TEST_EXPECT_MSG_EQ(sat1HasOldTargetAtEnd,
                              false,
                              tag + "Pre-reset CHO candidate on Sat 1 must be cancelled on reset");
        NS_TEST_EXPECT_MSG_EQ(
            sat1UeCountAtEnd,
            1u,
            tag + "NotifyUeConnected must freshly re-prepare CHO candidate on Sat 1 after "
                  "reconnection reaches CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_NE(sat1NewTargetRnti,
                              0u,
                              tag + "Re-prepared CHO candidate on Sat 1 must have a valid RNTI");
        NS_TEST_EXPECT_MSG_NE(
            sat1NewTargetRnti,
            sat1OldTargetRnti,
            tag + "Re-prepared CHO candidate must be a fresh target context, not stale RNTI");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(ueConnSetupCompleteSent,
                              1u,
                              tag + "UE must send RrcConnectionSetupComplete after reconnection");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ueReconfigCompleteSent,
            1u,
            tag + "UE must complete RrcConnectionReconfiguration after reconnection");
        NS_TEST_EXPECT_MSG_EQ(gnbHasSrcAtEnd, true, tag + "Sat 0 must retain reconnected UE");
        NS_TEST_EXPECT_MSG_EQ(gnbFinalState,
                              NrUeManager::CONNECTED_NORMALLY,
                              tag + "Sat 0 UE manager must reach CONNECTED_NORMALLY (not stuck "
                                     "in INITIAL_RANDOM_ACCESS)");
        NS_TEST_EXPECT_MSG_EQ(drbCountAtEnd,
                              1u,
                              tag + "Exactly one fresh DRB must be active after EPC reconnection");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag + "UE must reach CONNECTED_NORMALLY after reconnection");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell0, tag + "UE must remain on Sat 0");
        NS_TEST_EXPECT_MSG_EQ(ueFinalRnti, srcRnti, tag + "UE must reconnect with srcRnti");
        NS_TEST_EXPECT_MSG_EQ(nasFinalState,
                              NrEpcUeNas::ACTIVE,
                              tag + "UE NAS must return to ACTIVE after reconnection");
        NS_TEST_EXPECT_MSG_GT(dlRxBytes,
                              0u,
                              tag + "Post-reconnection DL UDP traffic must flow over new DRB");
        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              0u,
                              tag + "Post-reconnection UL UDP traffic must flow over new DRB");
    }

    /**
     * @brief Sub-tests C (Ideal RRC) and D (Real RRC): Full over-the-air same-RNTI reconnection
     *        from HANDOVER_LEAVING with an active HandoverLeavingTimeout (and in Real RRC, an
     *        unacknowledged/retransmitting HandoverCommand on SRB1 RLC-AM + EnableReordering=true).
     *
     * @param useIdealRrc True for Ideal RRC (Sub-test C), false for Real RRC (Sub-test D).
     */
    void VerifyReconnectFromHandoverLeaving(bool useIdealRrc)
    {
        const std::string tag = useIdealRrc ? "[Sub-test C: Ideal HANDOVER_LEAVING] "
                                            : "[Sub-test D: Real HANDOVER_LEAVING] ";

        uint16_t cell0 = 0;
        uint16_t srcRnti = 0;
        uint16_t reuseRntiOnce = 0;
        uint32_t sat1UeCountBeforeReconn = 0;
        uint32_t sat1UeCountAtEnd = 999;
        NrUeManager::State gnbStateBeforeReconn = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t connSetupAfterReset = 0;
        uint32_t lastConnSetupDrbCount = 999;
        uint32_t setupUeAfterReset = 0;
        uint32_t ueConnReqSent = 0;
        uint32_t ueConnSetupCompleteSent = 0;
        uint32_t ueReconfigCompleteSent = 0;
        uint32_t reusedRntiCount = 0;
        uint32_t hoFailureLeavingCount = 0;
        uint32_t ueHoStartAfterReconn = 0;
        bool pdcpReorderingEnabled = false;
        NrPdcp::Status srb1PdcpBeforeReset{0, 0};
        NrPdcp::Status srb1PdcpAtConnSetup{999, 999};
        uint32_t drbCountAtConnSetup = 999;
        uint32_t drbCountAtEnd = 0;
        NrUeManager::State gnbFinalState = NrUeManager::INITIAL_RANDOM_ACCESS;
        bool gnbHasSrcAtEnd = false;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;
        uint16_t ueFinalCell = 0;
        uint16_t ueFinalRnti = 0;
        NrEpcUeNas::State nasFinalState = NrEpcUeNas::OFF;
        uint64_t dlRxBytes = 0;
        uint64_t ulRxBytes = 0;

        {
            SpyGnbRrcSapUser spy0;
            SpyUeRrcSapUser ueSpy;
            ReuseRntiCmacSapUser cmacSpy0;
            ReuseRntiCmacSapUser cmacSpy1;
            ConnReconnSimGuard cleanup;
            cleanup.gnbRrcSpies.push_back(&spy0);
            cleanup.ueRrcSpy = &ueSpy;
            cleanup.cmacSpies.push_back(&cmacSpy0);
            cleanup.cmacSpies.push_back(&cmacSpy1);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                Seconds(2.0),
                52,
                50,
                40,
                useIdealRrc);
            if (!useIdealRrc)
            {
                Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
                Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(2.0)));
            }

            cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            // Set HandoverLeavingTimeoutDuration short enough that it WOULD fire (~490 ms) if not
            // cancelled on reset; keep Target Sat 1 HandoverJoiningTimeout beyond simulation end
            // so unrelated target expiry cannot interfere with source reset testing.
            sat0Rrc->SetAttribute("HandoverLeavingTimeoutDuration", TimeValue(MilliSeconds(250)));
            sat1Rrc->SetAttribute("HandoverJoiningTimeoutDuration", TimeValue(Seconds(5.0)));
            ueRrc->SetAttribute("T300", TimeValue(Seconds(2.0)));

            spy0.Attach(sat0Rrc);
            ueSpy.Attach(ueRrc);
            cmacSpy0.Attach(sat0Dev->GetMac(0), sat0Rrc->GetNrGnbCmacSapUser(0), &reuseRntiOnce);
            cmacSpy1.Attach(sat0Dev->GetMac(1), sat0Rrc->GetNrGnbCmacSapUser(1), &reuseRntiOnce);

            sat0Rrc->TraceConnectWithoutContext(
                "HandoverFailureLeaving",
                MakeBoundCallback(+[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                                  &hoFailureLeavingCount));
            ueRrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &ueHoStartAfterReconn));

            NodeContainer remoteHostContainer;
            remoteHostContainer.Create(1);
            Ptr<Node> remoteHost = remoteHostContainer.Get(0);
            InternetStackHelper internet;
            internet.Install(remoteHostContainer);

            PointToPointHelper p2ph;
            p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
            p2ph.SetDeviceAttribute("Mtu", UintegerValue(2500));
            p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
            NetDeviceContainer internetDevs = p2ph.Install(s.epcHelper->GetPgwNode(), remoteHost);
            Ipv4AddressHelper ipv4h;
            ipv4h.SetBase("1.0.0.0", "255.0.0.0");
            Ipv4InterfaceContainer internetIfaces = ipv4h.Assign(internetDevs);
            Ipv4Address remoteHostAddr = internetIfaces.GetAddress(1);
            Ipv4Address ueAddr = s.ueNodes.Get(0)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();

            Ipv4StaticRoutingHelper routingHelper;
            routingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>())
                ->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
            routingHelper.GetStaticRouting(s.ueNodes.Get(0)->GetObject<Ipv4>())
                ->SetDefaultRoute(s.epcHelper->GetUeDefaultGatewayAddress(), 1);

            constexpr uint16_t dlPort = 9111;
            constexpr uint16_t ulPort = 9112;
            PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), dlPort));
            ApplicationContainer dlSinkApps = dlSinkHelper.Install(s.ueNodes.Get(0));
            dlSinkApps.Start(MilliSeconds(500));
            dlSinkApps.Stop(MilliSeconds(950));
            Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));

            UdpClientHelper dlClient(ueAddr, dlPort);
            dlClient.SetAttribute("MaxPackets", UintegerValue(25));
            dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            dlClient.SetAttribute("PacketSize", UintegerValue(200));
            ApplicationContainer dlClientApps = dlClient.Install(remoteHost);
            dlClientApps.Start(MilliSeconds(600));
            dlClientApps.Stop(MilliSeconds(900));

            PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            ApplicationContainer ulSinkApps = ulSinkHelper.Install(remoteHost);
            ulSinkApps.Start(MilliSeconds(500));
            ulSinkApps.Stop(MilliSeconds(950));
            Ptr<PacketSink> ulSink = DynamicCast<PacketSink>(ulSinkApps.Get(0));

            UdpClientHelper ulClient(remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(25));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulClient.SetAttribute("PacketSize", UintegerValue(200));
            ApplicationContainer ulClientApps = ulClient.Install(s.ueNodes.Get(0));
            ulClientApps.Start(MilliSeconds(600));
            ulClientApps.Stop(MilliSeconds(900));

            // t = 220 ms: UE silently drops link; gNB keeps context in CONNECTED_NORMALLY.
            Simulator::Schedule(MilliSeconds(220), [&]() {
                srcRnti = ueRrc->GetRnti();
                ueSpy.dropIdealContextRemove = true;
                ueRrc->ForceRadioLinkFailure();
            });

            // t = 225 ms: trigger reactive HO on Sat 0 so Sat 0 enters HANDOVER_LEAVING, arms
            // HandoverLeavingTimeout, and (in Real RRC) transmits HandoverCommand on SRB1 RLC-AM
            // while UE is IDLE (stays unacked and retransmitting past PollRetransmitTimer).
            Simulator::Schedule(MilliSeconds(225), [&, sat0Rrc, cell1]() {
                if (srcRnti != 0)
                {
                    sat0Rrc->SendHandoverRequest(srcRnti, cell1);
                }
            });

            // t = 300 ms: reconnect UE over the air to Sat 0 with the exact same C-RNTI.
            Simulator::Schedule(MilliSeconds(300), [&, sat0Dev, sat0Rrc, sat1Rrc, ueDev = s.ueDev]() {
                sat1UeCountBeforeReconn = static_cast<uint32_t>(sat1Rrc->GetUeMap().size());
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    Ptr<NrUeManager> mgr = sat0Rrc->GetUeManager(srcRnti);
                    gnbStateBeforeReconn = mgr->GetState();
                    PointerValue pv;
                    mgr->GetAttribute("Srb1", pv);
                    Ptr<NrSignalingRadioBearerInfo> srb1 = pv.Get<NrSignalingRadioBearerInfo>();
                    if (srb1 && srb1->m_pdcp)
                    {
                        BooleanValue reord;
                        srb1->m_pdcp->GetAttribute("EnableReordering", reord);
                        pdcpReorderingEnabled = reord.Get();
                        srb1PdcpBeforeReset = srb1->m_pdcp->GetStatus();
                    }
                }
                spy0.connSetupCount = 0;
                spy0.lastConnSetupDrbCount = 999;
                spy0.setupUeCount = 0;
                ueSpy.ResetCounters();
                ueHoStartAfterReconn = 0;
                spy0.onConnSetup = [&, sat0Rrc](uint16_t rnti, const NrRrcSap::RrcConnectionSetup&) {
                    if (rnti == srcRnti && sat0Rrc->HasUeManager(rnti))
                    {
                        Ptr<NrUeManager> mgr = sat0Rrc->GetUeManager(rnti);
                        PointerValue pv;
                        mgr->GetAttribute("Srb1", pv);
                        Ptr<NrSignalingRadioBearerInfo> srb1 = pv.Get<NrSignalingRadioBearerInfo>();
                        if (srb1 && srb1->m_pdcp)
                        {
                            srb1PdcpAtConnSetup = srb1->m_pdcp->GetStatus();
                        }
                        ObjectMapValue drbs;
                        mgr->GetAttribute("DataRadioBearerMap", drbs);
                        drbCountAtConnSetup = static_cast<uint32_t>(drbs.GetN());
                    }
                };
                reuseRntiOnce = srcRnti;
                ueDev->GetNas()->Connect(cell0, sat0Dev->GetBwpArfcn(0));
            });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            sat1UeCountAtEnd = static_cast<uint32_t>(sat1Rrc->GetUeMap().size());
            connSetupAfterReset = spy0.connSetupCount;
            lastConnSetupDrbCount = spy0.lastConnSetupDrbCount;
            setupUeAfterReset = spy0.setupUeCount;
            ueConnReqSent = ueSpy.connReqSentCount;
            ueConnSetupCompleteSent = ueSpy.connSetupCompleteSentCount;
            ueReconfigCompleteSent = ueSpy.reconfigCompleteSentCount;
            reusedRntiCount = cmacSpy0.reusedCount + cmacSpy1.reusedCount;
            gnbHasSrcAtEnd = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
            if (gnbHasSrcAtEnd)
            {
                Ptr<NrUeManager> mgr = sat0Rrc->GetUeManager(srcRnti);
                gnbFinalState = mgr->GetState();
                ObjectMapValue drbs;
                mgr->GetAttribute("DataRadioBearerMap", drbs);
                drbCountAtEnd = static_cast<uint32_t>(drbs.GetN());
            }
            ueFinalState = ueRrc->GetState();
            ueFinalCell = ueRrc->GetCellId();
            ueFinalRnti = ueRrc->GetRnti();
            nasFinalState = s.ueDev->GetNas()->GetState();
            dlRxBytes = dlSink->GetTotalRx();
            ulRxBytes = ulSink->GetTotalRx();
        }

        NS_TEST_ASSERT_MSG_NE(srcRnti, 0u, tag + "UE must attach to Sat 0 initially");
        NS_TEST_ASSERT_MSG_EQ(gnbStateBeforeReconn,
                              NrUeManager::HANDOVER_LEAVING,
                              tag + "Sat 0 UE manager must be in HANDOVER_LEAVING before "
                                     "reconnection");
        NS_TEST_ASSERT_MSG_EQ(reusedRntiCount,
                              1u,
                              tag + "Reconnecting UE must reuse srcRnti via RACH");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(ueConnReqSent,
                              1u,
                              tag + "Reconnecting UE must transmit RrcConnectionRequest");

        if (!useIdealRrc)
        {
            NS_TEST_ASSERT_MSG_EQ(pdcpReorderingEnabled,
                                  true,
                                  tag + "SRB1 NrPdcp must have EnableReordering=true");
            NS_TEST_ASSERT_MSG_GT(srb1PdcpBeforeReset.txSn,
                                  1u,
                                  tag + "SRB1 PDCP TX SN must include pending HandoverCommand");
            NS_TEST_ASSERT_MSG_GT(srb1PdcpBeforeReset.rxSn,
                                  0u,
                                  tag + "SRB1 PDCP RX SN must be non-zero before reconnection");
        }

        NS_TEST_EXPECT_MSG_GT_OR_EQ(connSetupAfterReset,
                              1u,
                              tag + "gNB must send RrcConnectionSetup when resetting from "
                                     "HANDOVER_LEAVING (must not hit HANDOVER_JOINING break)");
        NS_TEST_EXPECT_MSG_EQ(setupUeAfterReset,
                              0u,
                              tag + "Resetting UE context must NOT invoke DoSetupUe() in-place");
        NS_TEST_EXPECT_MSG_EQ(lastConnSetupDrbCount,
                              0u,
                              tag + "RrcConnectionSetup must carry empty drbToAddModList");
        NS_TEST_EXPECT_MSG_EQ(drbCountAtConnSetup,
                              0u,
                              tag + "Stale DRBs must be cleared before RrcConnectionSetup");
        if (!useIdealRrc)
        {
            NS_TEST_EXPECT_MSG_EQ(srb1PdcpAtConnSetup.txSn,
                                  0u,
                                  tag + "SRB1 PDCP TX SN must be reset to 0 on context reset");
            NS_TEST_EXPECT_MSG_EQ(srb1PdcpAtConnSetup.rxSn,
                                  0u,
                                  tag + "SRB1 PDCP RX SN must be reset to 0 on context reset");
        }
        NS_TEST_ASSERT_MSG_EQ(sat1UeCountBeforeReconn,
                              1u,
                              tag + "Sat 1 must hold reactive HO HANDOVER_JOINING context before "
                                     "reconnection");
        NS_TEST_EXPECT_MSG_EQ(
            sat1UeCountAtEnd,
            0u,
            tag + "Abandoned reactive HO target context on Sat 1 must be cancelled via X2 "
                  "HANDOVER CANCEL on reset");
        NS_TEST_EXPECT_MSG_EQ(hoFailureLeavingCount,
                              0u,
                              tag + "HandoverLeavingTimeout must be cancelled and must not fire");
        NS_TEST_EXPECT_MSG_EQ(
            ueHoStartAfterReconn,
            0u,
            tag + "Cancelled HandoverCommand on SRB1 must never be delivered to reconnected UE");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(ueConnSetupCompleteSent,
                              1u,
                              tag + "UE must send RrcConnectionSetupComplete after reconnection");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ueReconfigCompleteSent,
            1u,
            tag + "UE must complete RrcConnectionReconfiguration after reconnection");
        NS_TEST_EXPECT_MSG_EQ(gnbHasSrcAtEnd, true, tag + "Sat 0 must retain reconnected UE");
        NS_TEST_EXPECT_MSG_EQ(gnbFinalState,
                              NrUeManager::CONNECTED_NORMALLY,
                              tag + "Sat 0 UE manager must reach CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_EQ(drbCountAtEnd,
                              1u,
                              tag + "Exactly one fresh DRB must be active after EPC reconnection");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag + "UE must reach CONNECTED_NORMALLY on Sat 0");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell0, tag + "UE must stay on Sat 0");
        NS_TEST_EXPECT_MSG_EQ(ueFinalRnti, srcRnti, tag + "UE must keep srcRnti on Sat 0");
        NS_TEST_EXPECT_MSG_EQ(nasFinalState,
                              NrEpcUeNas::ACTIVE,
                              tag + "UE NAS must return to ACTIVE after reconnection");
        NS_TEST_EXPECT_MSG_GT(dlRxBytes,
                              0u,
                              tag + "Post-reconnection DL UDP traffic must flow over new DRB");
        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              0u,
                              tag + "Post-reconnection UL UDP traffic must flow over new DRB");
    }

    /**
     * @brief Sub-test E: Deep SRB1 NrRlcAm and NrPdcp reset verification in Real RRC with
     *        NrPdcp::EnableReordering=true, NrPdcp::ReorderingTimer=80ms, and
     *        NrPdcp::DiscardTimer=1s. Verifies zeroed LCID 1 BSR, cleared TX/RX buffers and
     *        timers (no phantom HandoverCommand retx, no phantom RLC STATUS PDU, no phantom
     *        reordering-expired MeasurementReport), explicit peer entity ID reset (accepts
     *        txEntityId=1 < previous UE entity ID at RLC SN=0 / PDCP SN=0), bumped local
     *        m_rlcEntityId on fresh DL RrcConnectionReconfiguration, and fresh DL RLC/PDCP SN=0.
     */
    void VerifyDeepSrb1RlcAndPdcpReset()
    {
        const std::string tag = "[Sub-test E: Deep SRB1 RLC-AM & PDCP reset] ";

        uint16_t srcRnti = 0;
        NrUeManager::State stateBeforeReset = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t txEntityIdBefore = 0;
        NrPdcp::Status pdcpStatusBefore{0, 0};
        uint32_t pdcpTxBufBefore = 0;

        NrUeManager::State stateRightAfterReset = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t connSetupAfterReset = 0;
        uint32_t lastConnSetupDrbCount = 999;
        uint32_t setupUeAfterReset = 0;
        NrPdcp::Status pdcpStatusRightAfterReset{999, 999};
        uint32_t pdcpTxBufRightAfterReset = 999;
        bool zeroBsrEmittedOnReset = false;

        uint32_t quietWindowTxCount = 999;
        uint32_t quietWindowMeasReports = 999;
        uint32_t postResetMeasReportCount = 0;
        uint32_t quietWindowPdcpRxSn = 999;

        bool injectedSetupComplete = false;
        NrUeManager::State stateAfterSetupComplete = NrUeManager::INITIAL_RANDOM_ACCESS;
        NrPdcp::Status pdcpStatusAfterSetupComplete{999, 999};
        bool foundPostResetDlData = false;
        uint32_t firstPostResetTxEntityId = 0;
        uint16_t firstPostResetRlcSn = 999;
        bool firstPostResetHasPdcpHdr = false;
        uint32_t firstPostResetPdcpSn = 999;

        {
            SpyGnbRrcSapUser spy0;
            SpyUeRrcSapUser ueSpy;
            SpySrb1MacSapProvider srb1MacSpy;
            ConnReconnSimGuard cleanup;
            cleanup.gnbRrcSpies.push_back(&spy0);
            cleanup.ueRrcSpy = &ueSpy;
            cleanup.srb1MacSpy = &srb1MacSpy;

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                Seconds(2.0),
                52,
                50,
                40,
                false);
            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(MilliSeconds(80)));
            Config::SetDefault("ns3::NrPdcp::DiscardTimer", TimeValue(Seconds(1.0)));

            const uint16_t cell1 = s.cellIds[1];
            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            sat0Rrc->SetAttribute("ConnectionSetupTimeoutDuration", TimeValue(Seconds(1.0)));
            sat0Rrc->SetAttribute("HandoverLeavingTimeoutDuration", TimeValue(Seconds(2.0)));
            sat1Rrc->SetAttribute("HandoverJoiningTimeoutDuration", TimeValue(Seconds(5.0)));

            spy0.Attach(sat0Rrc);
            ueSpy.Attach(ueRrc);

            sat0Rrc->TraceConnectWithoutContext(
                "RecvMeasurementReport",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, NrRrcSap::MeasurementReport) {
                        ++(*c);
                    },
                    &postResetMeasReportCount));

            Ptr<NrSignalingRadioBearerInfo> srb1;

            // t = 220 ms: attach SRB1 MAC spy and silently drop UE so gNB context stays live.
            Simulator::Schedule(MilliSeconds(220), [&, sat0Dev, sat0Rrc]() {
                srcRnti = ueRrc->GetRnti();
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    PointerValue pv;
                    sat0Rrc->GetUeManager(srcRnti)->GetAttribute("Srb1", pv);
                    srb1 = pv.Get<NrSignalingRadioBearerInfo>();
                    if (srb1 && srb1->m_rlc)
                    {
                        srb1MacSpy.Attach(srb1->m_rlc, sat0Dev->GetBwpManager()->GetNrMacSapProvider());
                    }
                }
                ueSpy.dropIdealContextRemove = true;
                ueRrc->ForceRadioLinkFailure();
            });

            // t = 225 ms: trigger reactive HO so Sat 0 enters HANDOVER_LEAVING with an unacked
            // HandoverCommand actively retransmitting on SRB1 RLC-AM and buffered in NrPdcp.
            Simulator::Schedule(MilliSeconds(225), [&, sat0Rrc, cell1]() {
                if (srcRnti != 0)
                {
                    sat0Rrc->SendHandoverRequest(srcRnti, cell1);
                }
            });

            // t = 300.001 ms (off slot/symbol boundary so ScheduleNow executes with no
            // intervening MAC event): seed out-of-order UL PDCP MeasurementReport (starts PDCP
            // reordering timer = 80 ms) and out-of-order UL RLC AMD PDU with poll=1 (starts RLC
            // reordering timer and requests STATUS PDU), then trigger RecvRrcConnectionRequest.
            Simulator::Schedule(MilliSeconds(300) + MicroSeconds(1), [&, sat0Rrc, ueDev = s.ueDev]() {
                if (srcRnti == 0 || !sat0Rrc->HasUeManager(srcRnti) || !srb1 || !srb1->m_rlc ||
                    !srb1->m_pdcp)
                {
                    return;
                }
                Ptr<NrUeManager> mgr = sat0Rrc->GetUeManager(srcRnti);
                stateBeforeReset = mgr->GetState();
                pdcpStatusBefore = srb1->m_pdcp->GetStatus();
                pdcpTxBufBefore = static_cast<uint32_t>(srb1->m_pdcp->GetBufferedTxSdus().size());
                for (const auto& rec : srb1MacSpy.txPdus)
                {
                    if (rec.isDataPdu && rec.txEntityId > 0)
                    {
                        txEntityIdBefore = rec.txEntityId;
                        break;
                    }
                }

                // Inject out-of-order UL PDCP MeasurementReport at in-order RLC SN = curRxSn,
                // PDCP SN = curRxSn + 2 (txEntityId=0 bypasses peer entity re-establishment check).
                const uint32_t curRxSn = pdcpStatusBefore.rxSn;
                NrRrcSap::MeasurementReport measMsg{};
                measMsg.measResults.measId = 1;
                measMsg.measResults.measResultPCell.rsrpResult = 50;
                measMsg.measResults.measResultPCell.rsrqResult = 20;
                measMsg.measResults.haveMeasResultNeighCells = false;
                measMsg.measResults.haveMeasResultServFreqList = false;
                NrMeasurementReportHeader measHdr;
                measHdr.SetMessage(measMsg);
                Ptr<Packet> measSdu = Create<Packet>();
                measSdu->AddHeader(measHdr);

                Ptr<Packet> oooPdcpPdu =
                    BuildSyntheticUlSrb1RlcAmDataPdu(measSdu,
                                                     static_cast<uint16_t>(curRxSn),
                                                     curRxSn + 2,
                                                     0,
                                                     NrRlcAmHeader::STATUS_REPORT_NOT_REQUESTED);
                srb1->m_rlc->GetNrMacSapUser()->ReceivePdu(
                    NrMacSapUser::ReceivePduParameters(oooPdcpPdu, srcRnti, 1));

                // Inject out-of-order UL RLC AMD PDU with polling bit set to arm RLC reordering
                // timer and set m_statusPduRequested = true.
                Ptr<Packet> oooRlcPdu =
                    BuildSyntheticUlSrb1RlcAmDataPdu(measSdu,
                                                     static_cast<uint16_t>(curRxSn + 3),
                                                     curRxSn + 4,
                                                     0,
                                                     NrRlcAmHeader::STATUS_REPORT_IS_REQUESTED);
                srb1->m_rlc->GetNrMacSapUser()->ReceivePdu(
                    NrMacSapUser::ReceivePduParameters(oooRlcPdu, srcRnti, 1));

                // Clear observation logs immediately prior to RecvRrcConnectionRequest.
                srb1MacSpy.ClearRecords();
                spy0.connSetupCount = 0;
                spy0.lastConnSetupDrbCount = 999;
                spy0.setupUeCount = 0;
                postResetMeasReportCount = 0;

                NrRrcSap::RrcConnectionRequest reqMsg{};
                reqMsg.ueIdentity = ueDev->GetImsi();
                sat0Rrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(srcRnti, reqMsg);
            });

            // t = 300.002 ms: MemberNrGnbRrcSapProvider::RecvRrcConnectionRequest dispatches via
            // Simulator::ScheduleNow; sample the immediate post-reset state right after it runs.
            Simulator::Schedule(MilliSeconds(300) + MicroSeconds(2), [&, sat0Rrc]() {
                if (srcRnti == 0 || !sat0Rrc->HasUeManager(srcRnti) || !srb1 || !srb1->m_rlc ||
                    !srb1->m_pdcp)
                {
                    return;
                }
                Ptr<NrUeManager> mgr = sat0Rrc->GetUeManager(srcRnti);
                stateRightAfterReset = mgr->GetState();
                connSetupAfterReset = spy0.connSetupCount;
                lastConnSetupDrbCount = spy0.lastConnSetupDrbCount;
                setupUeAfterReset = spy0.setupUeCount;
                pdcpStatusRightAfterReset = srb1->m_pdcp->GetStatus();
                pdcpTxBufRightAfterReset =
                    static_cast<uint32_t>(srb1->m_pdcp->GetBufferedTxSdus().size());
                for (const auto& bsr : srb1MacSpy.bsrs)
                {
                    if (bsr.lcid == 1 && bsr.txQueueSize == 0 && bsr.retxQueueSize == 0 &&
                        bsr.statusPduSize == 0)
                    {
                        zeroBsrEmittedOnReset = true;
                        break;
                    }
                }
            });

            // t = 420 ms (120 ms quiet window > RLC PollRetransmit/Reordering/StatusProhibit/BSR
            // timers and > PDCP ReorderingTimer = 80 ms): verify zero phantom transmissions or
            // delayed MeasurementReport, then inject synthetic UL RrcConnectionSetupComplete with
            // txEntityId=1 (< previous UE entity ID), RLC SN=0, PDCP SN=0.
            Simulator::Schedule(MilliSeconds(420), [&, sat0Rrc]() {
                if (srcRnti == 0 || !sat0Rrc->HasUeManager(srcRnti) || !srb1 || !srb1->m_rlc ||
                    !srb1->m_pdcp)
                {
                    return;
                }
                quietWindowTxCount = static_cast<uint32_t>(srb1MacSpy.txPdus.size());
                quietWindowMeasReports = postResetMeasReportCount;
                quietWindowPdcpRxSn = srb1->m_pdcp->GetStatus().rxSn;

                Ptr<NrUeManager> mgr = sat0Rrc->GetUeManager(srcRnti);
                // Guard against NS_FATAL_ERROR on unpatched code where state is stuck in
                // INITIAL_RANDOM_ACCESS; only inject SetupComplete once CONNECTION_SETUP is entered.
                if (mgr->GetState() != NrUeManager::CONNECTION_SETUP)
                {
                    return;
                }
                injectedSetupComplete = true;
                srb1MacSpy.ClearRecords();

                NrRrcSap::RrcConnectionSetupCompleted setupCompleteMsg{};
                setupCompleteMsg.rrcTransactionIdentifier = 0;
                NrRrcConnectionSetupCompleteHeader setupCompleteHdr;
                setupCompleteHdr.SetMessage(setupCompleteMsg);
                Ptr<Packet> setupCompleteSdu = Create<Packet>();
                setupCompleteSdu->AddHeader(setupCompleteHdr);

                // txEntityId = 1 is strictly less than the previous UE SRB1 NrRlcAm entity ID
                // (>= 2), so this PDU is accepted ONLY if m_peerRlcEntityId was explicitly reset
                // to 0, m_vrR was reset to 0, and NrPdcp m_rxDeliv was reset to 0.
                Ptr<Packet> ulPdu =
                    BuildSyntheticUlSrb1RlcAmDataPdu(setupCompleteSdu,
                                                     0,
                                                     0,
                                                     1,
                                                     NrRlcAmHeader::STATUS_REPORT_NOT_REQUESTED);
                srb1->m_rlc->GetNrMacSapUser()->ReceivePdu(
                    NrMacSapUser::ReceivePduParameters(ulPdu, srcRnti, 1));
            });

            Simulator::Stop(MilliSeconds(540));
            Simulator::Run();

            if (injectedSetupComplete && srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti) && srb1 &&
                srb1->m_pdcp)
            {
                stateAfterSetupComplete = sat0Rrc->GetUeManager(srcRnti)->GetState();
                pdcpStatusAfterSetupComplete = srb1->m_pdcp->GetStatus();
                for (const auto& rec : srb1MacSpy.txPdus)
                {
                    if (rec.isDataPdu)
                    {
                        foundPostResetDlData = true;
                        firstPostResetTxEntityId = rec.txEntityId;
                        firstPostResetRlcSn = rec.rlcSn;
                        firstPostResetHasPdcpHdr = rec.hasPdcpHdr;
                        firstPostResetPdcpSn = rec.pdcpSn;
                        break;
                    }
                }
            }
        }

        NS_TEST_ASSERT_MSG_NE(srcRnti, 0u, tag + "UE must attach to Sat 0 initially");
        NS_TEST_ASSERT_MSG_EQ(stateBeforeReset,
                              NrUeManager::HANDOVER_LEAVING,
                              tag + "Sat 0 must be in HANDOVER_LEAVING before reset");
        NS_TEST_ASSERT_MSG_GT(txEntityIdBefore,
                              0u,
                              tag + "Sat 0 SRB1 must have transmitted HandoverCommand before "
                                     "reset");
        NS_TEST_ASSERT_MSG_GT(pdcpStatusBefore.txSn,
                              1u,
                              tag + "SRB1 PDCP TX SN must be > 1 before reset");
        NS_TEST_ASSERT_MSG_GT(pdcpStatusBefore.rxSn,
                              0u,
                              tag + "SRB1 PDCP RX SN must be > 0 before reset");
        NS_TEST_ASSERT_MSG_GT(pdcpTxBufBefore,
                              0u,
                              tag + "SRB1 PDCP TX SDU buffer must be populated before reset");

        NS_TEST_EXPECT_MSG_EQ(stateRightAfterReset,
                              NrUeManager::CONNECTION_SETUP,
                              tag + "RecvRrcConnectionRequest must transition to CONNECTION_SETUP");
        NS_TEST_EXPECT_MSG_EQ(connSetupAfterReset,
                              1u,
                              tag + "RecvRrcConnectionRequest must send RrcConnectionSetup");
        NS_TEST_EXPECT_MSG_EQ(setupUeAfterReset,
                              0u,
                              tag + "Reset must NOT call DoSetupUe() in-place");
        NS_TEST_EXPECT_MSG_EQ(lastConnSetupDrbCount,
                              0u,
                              tag + "RrcConnectionSetup must have empty drbToAddModList");
        NS_TEST_EXPECT_MSG_EQ(pdcpStatusRightAfterReset.txSn,
                              0u,
                              tag + "SRB1 PDCP TX SN must be reset to 0");
        NS_TEST_EXPECT_MSG_EQ(pdcpStatusRightAfterReset.rxSn,
                              0u,
                              tag + "SRB1 PDCP RX SN must be reset to 0");
        NS_TEST_EXPECT_MSG_EQ(pdcpTxBufRightAfterReset,
                              0u,
                              tag + "SRB1 PDCP TX SDU buffer must be cleared on reset");
        NS_TEST_EXPECT_MSG_EQ(zeroBsrEmittedOnReset,
                              true,
                              tag + "Resetting SRB1 NrRlcAm must report zeroed LCID 1 BSR "
                                     "(tx=0, retx=0, status=0)");

        NS_TEST_EXPECT_MSG_EQ(quietWindowTxCount,
                              0u,
                              tag + "No phantom SRB1 RLC retx or STATUS PDU may transmit during "
                                     "quiet window after reset");
        NS_TEST_EXPECT_MSG_EQ(quietWindowMeasReports,
                              0u,
                              tag + "Buffered out-of-order PDCP MeasurementReport must be "
                                     "discarded and PDCP reordering timer cancelled on reset");
        NS_TEST_EXPECT_MSG_EQ(quietWindowPdcpRxSn,
                              0u,
                              tag + "PDCP RX SN must remain 0 through quiet window after reset");

        if (injectedSetupComplete)
        {
            NS_TEST_EXPECT_MSG_EQ(
                pdcpStatusAfterSetupComplete.rxSn,
                1u,
                tag + "SRB1 must accept fresh UL RrcConnectionSetupComplete (txEntityId=1, "
                       "RLC SN=0, PDCP SN=0), proving m_peerRlcEntityId=0, m_vrR=0, m_rxDeliv=0");
            NS_TEST_EXPECT_MSG_EQ(
                stateAfterSetupComplete,
                NrUeManager::CONNECTION_RECONFIGURATION,
                tag + "Accepted RrcConnectionSetupComplete must drive EPC InitialContextSetup "
                       "and enter CONNECTION_RECONFIGURATION");
            NS_TEST_EXPECT_MSG_EQ(
                foundPostResetDlData,
                true,
                tag + "gNB must transmit fresh DL RrcConnectionReconfiguration over SRB1");
            NS_TEST_EXPECT_MSG_GT(firstPostResetTxEntityId,
                                  txEntityIdBefore,
                                  tag + "SRB1 NrRlcAm reset must bump local m_rlcEntityId");
            NS_TEST_EXPECT_MSG_EQ(firstPostResetRlcSn,
                                  0u,
                                  tag + "Fresh DL SRB1 RLC-AM PDU after reset must start at SN=0");
            NS_TEST_EXPECT_MSG_EQ(firstPostResetHasPdcpHdr,
                                  true,
                                  tag + "Fresh DL SRB1 RLC-AM PDU must carry PDCP header");
            NS_TEST_EXPECT_MSG_EQ(firstPostResetPdcpSn,
                                  0u,
                                  tag + "Fresh DL SRB1 PDCP PDU after reset must start at SN=0");
        }
    }

    /**
     * @brief Sub-test F: Verify ConnectionSetupTimeout arming (no RNTI/SRS/bearer leak),
     *        AdmitRrcConnectionRequest=false rejection + ConnectionRejectedTimeout cleanup, and
     *        HANDOVER_JOINING regression guard (RecvRrcConnectionRequest still ignored in
     *        HANDOVER_JOINING and cleaned up by HandoverJoiningTimeout).
     */
    void VerifyTimeoutsRejectAndHandoverJoiningGuard()
    {
        // Part F1: CONNECTED_NORMALLY -> RecvRrcConnectionRequest with no UE reply must enter
        // CONNECTION_SETUP, send RrcConnectionSetup, arm ConnectionSetupTimeout, and remove the
        // UE context once the timer expires (no permanent RNTI/SRS/bearer leak).
        {
            const std::string tag = "[Sub-test F1: ConnectionSetupTimeout cleanup] ";
            uint16_t srcRnti = 0;
            NrUeManager::State stateAfterReq = NrUeManager::INITIAL_RANDOM_ACCESS;
            uint32_t connSetupCount = 0;
            uint32_t setupUeCount = 0;
            uint32_t setupTimeoutCount = 0;
            bool hasUeAfterTimeout = true;

            {
                SpyGnbRrcSapUser spy0;
                SpyUeRrcSapUser ueSpy;
                ConnReconnSimGuard cleanup;
                cleanup.gnbRrcSpies.push_back(&spy0);
                cleanup.ueRrcSpy = &ueSpy;

                NtnChoScenario s = BuildNtnChoScenario(
                    {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                    Vector(0.0, 0.0, 0.0),
                    "CondEventT1",
                    false,
                    Seconds(2.0),
                    52,
                    50,
                    40,
                    true);
                Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
                Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
                sat0Rrc->SetAttribute("ConnectionSetupTimeoutDuration",
                                      TimeValue(MilliSeconds(150)));
                spy0.Attach(sat0Rrc);
                ueSpy.Attach(ueRrc);

                sat0Rrc->TraceConnectWithoutContext(
                    "RrcTimeout",
                    MakeBoundCallback(
                        +[](uint32_t* c, uint64_t, uint16_t, uint16_t, std::string cause) {
                            if (cause == "ConnectionSetupTimeout")
                            {
                                ++(*c);
                            }
                        },
                        &setupTimeoutCount));

                Simulator::Schedule(MilliSeconds(220), [&, sat0Rrc, ueDev = s.ueDev]() {
                    srcRnti = ueRrc->GetRnti();
                    ueSpy.dropIdealContextRemove = true;
                    ueRrc->ForceRadioLinkFailure();

                    spy0.connSetupCount = 0;
                    spy0.setupUeCount = 0;
                    NrRrcSap::RrcConnectionRequest reqMsg{};
                    reqMsg.ueIdentity = ueDev->GetImsi();
                    sat0Rrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(srcRnti, reqMsg);
                });

                Simulator::Schedule(MilliSeconds(225), [&, sat0Rrc]() {
                    if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                    {
                        stateAfterReq = sat0Rrc->GetUeManager(srcRnti)->GetState();
                    }
                    connSetupCount = spy0.connSetupCount;
                    setupUeCount = spy0.setupUeCount;
                });

                Simulator::Stop(MilliSeconds(450));
                Simulator::Run();

                hasUeAfterTimeout = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
            }

            NS_TEST_ASSERT_MSG_NE(srcRnti, 0u, tag + "UE must attach to Sat 0 initially");
            NS_TEST_EXPECT_MSG_EQ(stateAfterReq,
                                  NrUeManager::CONNECTION_SETUP,
                                  tag + "Must transition to CONNECTION_SETUP (not stay stuck in "
                                         "INITIAL_RANDOM_ACCESS)");
            NS_TEST_EXPECT_MSG_EQ(connSetupCount,
                                  1u,
                                  tag + "Must send RrcConnectionSetup on reset");
            NS_TEST_EXPECT_MSG_EQ(setupUeCount,
                                  0u,
                                  tag + "Must NOT call DoSetupUe() in-place");
            NS_TEST_EXPECT_MSG_EQ(setupTimeoutCount,
                                  1u,
                                  tag + "ConnectionSetupTimeout must be armed and fire");
            NS_TEST_EXPECT_MSG_EQ(hasUeAfterTimeout,
                                  false,
                                  tag + "UE context must be removed on ConnectionSetupTimeout "
                                         "(no RNTI/SRS/bearer leak)");
        }

        // Part F2: AdmitRrcConnectionRequest=false from CONNECTED_NORMALLY must send
        // RrcConnectionReject, enter CONNECTION_REJECTED, and remove UE context upon
        // ConnectionRejectedTimeout expiration.
        {
            const std::string tag = "[Sub-test F2: AdmitRrcConnectionRequest=false reject] ";
            uint16_t srcRnti = 0;
            NrUeManager::State stateAfterReq = NrUeManager::INITIAL_RANDOM_ACCESS;
            uint32_t connSetupCount = 0;
            uint32_t connRejectCount = 0;
            uint32_t rejectTimeoutCount = 0;
            bool hasUeAfterTimeout = true;

            {
                SpyGnbRrcSapUser spy0;
                SpyUeRrcSapUser ueSpy;
                ConnReconnSimGuard cleanup;
                cleanup.gnbRrcSpies.push_back(&spy0);
                cleanup.ueRrcSpy = &ueSpy;

                NtnChoScenario s = BuildNtnChoScenario(
                    {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                    Vector(0.0, 0.0, 0.0),
                    "CondEventT1",
                    false,
                    Seconds(2.0),
                    52,
                    50,
                    40,
                    true);
                Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
                Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
                spy0.Attach(sat0Rrc);
                ueSpy.Attach(ueRrc);

                sat0Rrc->TraceConnectWithoutContext(
                    "RrcTimeout",
                    MakeBoundCallback(
                        +[](uint32_t* c, uint64_t, uint16_t, uint16_t, std::string cause) {
                            if (cause == "ConnectionRejectedTimeout")
                            {
                                ++(*c);
                            }
                        },
                        &rejectTimeoutCount));

                Simulator::Schedule(MilliSeconds(220), [&, sat0Rrc, ueDev = s.ueDev]() {
                    srcRnti = ueRrc->GetRnti();
                    ueSpy.dropIdealContextRemove = true;
                    ueRrc->ForceRadioLinkFailure();

                    sat0Rrc->SetAttribute("AdmitRrcConnectionRequest", BooleanValue(false));
                    spy0.connSetupCount = 0;
                    spy0.connRejectCount = 0;

                    NrRrcSap::RrcConnectionRequest reqMsg{};
                    reqMsg.ueIdentity = ueDev->GetImsi();
                    sat0Rrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(srcRnti, reqMsg);
                });

                Simulator::Schedule(MilliSeconds(225), [&, sat0Rrc]() {
                    if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                    {
                        stateAfterReq = sat0Rrc->GetUeManager(srcRnti)->GetState();
                    }
                    connSetupCount = spy0.connSetupCount;
                    connRejectCount = spy0.connRejectCount;
                });

                Simulator::Stop(MilliSeconds(350));
                Simulator::Run();

                hasUeAfterTimeout = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
            }

            NS_TEST_ASSERT_MSG_NE(srcRnti, 0u, tag + "UE must attach to Sat 0 initially");
            NS_TEST_EXPECT_MSG_EQ(stateAfterReq,
                                  NrUeManager::CONNECTION_REJECTED,
                                  tag + "Must transition to CONNECTION_REJECTED");
            NS_TEST_EXPECT_MSG_EQ(connSetupCount,
                                  0u,
                                  tag + "Must not send RrcConnectionSetup when admission disabled");
            NS_TEST_EXPECT_MSG_EQ(connRejectCount,
                                  1u,
                                  tag + "Must send RrcConnectionReject when admission disabled");
            NS_TEST_EXPECT_MSG_EQ(rejectTimeoutCount,
                                  1u,
                                  tag + "ConnectionRejectedTimeout must fire");
            NS_TEST_EXPECT_MSG_EQ(hasUeAfterTimeout,
                                  false,
                                  tag + "UE context must be removed on ConnectionRejectedTimeout");
        }

        // Part F3: Regression guard for HANDOVER_JOINING: RecvRrcConnectionRequest received on a
        // target cell context in HANDOVER_JOINING must STILL be ignored (no RrcConnectionSetup or
        // RrcConnectionReject sent; HandoverJoiningTimeout performs canonical cleanup).
        {
            const std::string tag = "[Sub-test F3: HANDOVER_JOINING ignore guard] ";
            uint16_t joinRnti = 0;
            NrUeManager::State joinStateBefore = NrUeManager::INITIAL_RANDOM_ACCESS;
            NrUeManager::State joinStateAfter = NrUeManager::INITIAL_RANDOM_ACCESS;
            uint32_t sat1ConnSetupCount = 0;
            uint32_t sat1ConnRejectCount = 0;
            uint32_t hoFailureJoiningCount = 0;
            bool sat1HasJoinAtEnd = true;

            {
                SpyGnbRrcSapUser spy1;
                SpyUeRrcSapUser ueSpy;
                ConnReconnSimGuard cleanup;
                cleanup.gnbRrcSpies.push_back(&spy1);
                cleanup.ueRrcSpy = &ueSpy;

                NtnChoScenario s = BuildNtnChoScenario(
                    {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                    Vector(0.0, 0.0, 0.0),
                    "CondEventT1",
                    false,
                    Seconds(2.0),
                    52,
                    50,
                    40,
                    true);
                const uint16_t cell1 = s.cellIds[1];
                Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
                Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
                Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

                sat1Rrc->SetAttribute("HandoverJoiningTimeoutDuration",
                                      TimeValue(MilliSeconds(150)));
                spy1.Attach(sat1Rrc);
                ueSpy.Attach(ueRrc);

                sat1Rrc->TraceConnectWithoutContext(
                    "HandoverFailureJoining",
                    MakeBoundCallback(+[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                                      &hoFailureJoiningCount));

                Simulator::Schedule(MilliSeconds(220), [&, sat0Rrc, cell1]() {
                    const uint16_t rnti0 = ueRrc->GetRnti();
                    ueSpy.dropIdealContextRemove = true;
                    ueRrc->ForceRadioLinkFailure();
                    if (rnti0 != 0)
                    {
                        sat0Rrc->SendHandoverRequest(rnti0, cell1);
                    }
                });

                Simulator::Schedule(MilliSeconds(250), [&, sat1Rrc, ueDev = s.ueDev]() {
                    if (sat1Rrc->GetUeMap().empty())
                    {
                        return;
                    }
                    joinRnti = sat1Rrc->GetUeMap().begin()->first;
                    Ptr<NrUeManager> joinMgr = sat1Rrc->GetUeManager(joinRnti);
                    joinStateBefore = joinMgr->GetState();
                    spy1.connSetupCount = 0;
                    spy1.connRejectCount = 0;

                    NrRrcSap::RrcConnectionRequest reqMsg{};
                    reqMsg.ueIdentity = ueDev->GetImsi();
                    sat1Rrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(joinRnti, reqMsg);
                });

                Simulator::Schedule(MilliSeconds(260), [&, sat1Rrc]() {
                    if (joinRnti != 0 && sat1Rrc->HasUeManager(joinRnti))
                    {
                        joinStateAfter = sat1Rrc->GetUeManager(joinRnti)->GetState();
                    }
                    sat1ConnSetupCount = spy1.connSetupCount;
                    sat1ConnRejectCount = spy1.connRejectCount;
                });

                Simulator::Stop(MilliSeconds(450));
                Simulator::Run();

                sat1HasJoinAtEnd = (joinRnti != 0) && sat1Rrc->HasUeManager(joinRnti);
            }

            NS_TEST_ASSERT_MSG_NE(joinRnti,
                                  0u,
                                  tag + "Target Sat 1 must admit HANDOVER_JOINING context");
            NS_TEST_ASSERT_MSG_EQ(joinStateBefore,
                                  NrUeManager::HANDOVER_JOINING,
                                  tag + "Target Sat 1 context must be in HANDOVER_JOINING");
            NS_TEST_EXPECT_MSG_EQ(joinStateAfter,
                                  NrUeManager::HANDOVER_JOINING,
                                  tag + "RecvRrcConnectionRequest in HANDOVER_JOINING must stay "
                                         "in HANDOVER_JOINING");
            NS_TEST_EXPECT_MSG_EQ(sat1ConnSetupCount,
                                  0u,
                                  tag + "Must NOT send RrcConnectionSetup in HANDOVER_JOINING");
            NS_TEST_EXPECT_MSG_EQ(sat1ConnRejectCount,
                                  0u,
                                  tag + "Must NOT send RrcConnectionReject in HANDOVER_JOINING");
            NS_TEST_EXPECT_MSG_EQ(hoFailureJoiningCount,
                                  1u,
                                  tag + "HandoverJoiningTimeout must still fire");
            NS_TEST_EXPECT_MSG_EQ(sat1HasJoinAtEnd,
                                  false,
                                  tag + "Target Sat 1 context must be removed by "
                                         "HandoverJoiningTimeout");
        }
    }

    /**
     * @brief Sub-test G: Verify non-default primary BWP state (set via same-cell BWP switch on a
     *        2-BWP TDD gNB) is reset back to m_componentCarrierId on RecvRrcConnectionRequest so
     *        downlink scheduling and post-reconnection traffic do not leak onto the old BWP.
     *
     * @param useIdealRrc True for Ideal RRC, false for Real RRC + NrPdcp::EnableReordering=true.
     */
    void VerifyPrimaryBwpResetOnReconnection(bool useIdealRrc)
    {
        const std::string tag = useIdealRrc ? "[Sub-test G1: Ideal 2-BWP primary BWP reset] "
                                            : "[Sub-test G2: Real 2-BWP primary BWP reset] ";

        uint16_t srcRnti = 0;
        uint16_t reuseRntiOnce = 0;
        uint8_t ccIdInitial = 255;
        uint8_t primaryBwpInitial = 255;
        uint8_t primaryBwpAfterSwitch = 255;
        uint8_t bwpIndexAfterSwitch = 255;
        uint8_t primaryBwpAtConnSetup = 255;
        uint8_t bwpIndexAtConnSetup = 255;
        uint8_t primaryBwpFinal = 255;
        uint8_t bwpIndexFinal = 255;
        uint32_t connSetupAfterReset = 0;
        uint32_t setupUeAfterReset = 0;
        NrUeManager::State gnbFinalState = NrUeManager::INITIAL_RANDOM_ACCESS;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;
        uint16_t ueFinalRnti = 0;
        uint64_t dlRxBytes = 0;
        uint64_t ulRxBytes = 0;

        {
            SpyGnbRrcSapUser spy0;
            SpyUeRrcSapUser ueSpy;
            ReuseRntiCmacSapUser cmacSpy0;
            ReuseRntiCmacSapUser cmacSpy1;
            ConnReconnSimGuard cleanup;
            cleanup.gnbRrcSpies.push_back(&spy0);
            cleanup.ueRrcSpy = &ueSpy;
            cleanup.cmacSpies.push_back(&cmacSpy0);
            cleanup.cmacSpies.push_back(&cmacSpy1);

            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);
            Config::SetDefault("ns3::NrUePhy::UeMeasurementsFilterPeriod", TimeValue(Seconds(2.0)));
            Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(Seconds(2.0)));
            Config::SetDefault("ns3::NrGnbPhy::TxPower", DoubleValue(40.0));
            Config::SetDefault("ns3::NrUePhy::TxPower", DoubleValue(23.0));
            Config::SetDefault("ns3::NrUePhy::EnableUplinkPowerControl", BooleanValue(false));
            if (!useIdealRrc)
            {
                Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
                Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(2.0)));
            }

            Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
            Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
            nrHelper->SetEpcHelper(epcHelper);
            nrHelper->SetAttribute("UseIdealRrc", BooleanValue(useIdealRrc));
            nrHelper->SetUeAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());
            nrHelper->SetGnbAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());

            NodeContainer gnbNodes;
            gnbNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);
            Ptr<ConstantPositionMobilityModel> gnbMob =
                CreateObject<ConstantPositionMobilityModel>();
            gnbMob->SetPosition(Vector(0.0, 0.0, 0.0));
            gnbNodes.Get(0)->AggregateObject(gnbMob);
            Ptr<ConstantPositionMobilityModel> ueMob =
                CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(80.0, 0.0, 0.0));
            ueNodes.Get(0)->AggregateObject(ueMob);

            Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
            chHelper->ConfigurePropagationFactory(FriisPropagationLossModel::GetTypeId());

            CcBwpCreator ccBwpCreator;
            OperationBandInfo bandA = ccBwpCreator.CreateOperationBandContiguousCc(
                CcBwpCreator::SimpleOperationBandConf(2.8e9, 5e6, 1));
            chHelper->AssignChannelsToBands({bandA});
            BandwidthPartInfoPtrVector bwpsA = CcBwpCreator::GetAllBwps({bandA});

            OperationBandInfo bandB = ccBwpCreator.CreateOperationBandContiguousCc(
                CcBwpCreator::SimpleOperationBandConf(3.5e9, 5e6, 1));
            chHelper->AssignChannelsToBands({bandB});
            BandwidthPartInfoPtrVector bwpsB = CcBwpCreator::GetAllBwps({bandB});

            NetDeviceContainer gnbDevs =
                nrHelper->InstallGnbDevice(gnbNodes.Get(0), {bwpsA.front(), bwpsB.front()});
            NetDeviceContainer ueDevs =
                nrHelper->InstallUeDevice(ueNodes.Get(0), {bwpsA.front(), bwpsB.front()});

            Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));
            gnbDev->GetPhy(0)->SetAttribute("Numerology", UintegerValue(0));
            gnbDev->GetPhy(1)->SetAttribute("Numerology", UintegerValue(0));

            NodeContainer remoteHostContainer;
            remoteHostContainer.Create(1);
            Ptr<Node> remoteHost = remoteHostContainer.Get(0);
            InternetStackHelper internet;
            internet.Install(remoteHostContainer);
            internet.Install(ueNodes);

            PointToPointHelper p2ph;
            p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
            p2ph.SetDeviceAttribute("Mtu", UintegerValue(1500));
            p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
            NetDeviceContainer internetDevs = p2ph.Install(epcHelper->GetPgwNode(), remoteHost);
            Ipv4AddressHelper ipv4h;
            ipv4h.SetBase("1.0.0.0", "255.0.0.0");
            Ipv4InterfaceContainer internetIfaces = ipv4h.Assign(internetDevs);
            Ipv4Address remoteHostAddr = internetIfaces.GetAddress(1);
            Ipv4InterfaceContainer ueIfaces = epcHelper->AssignUeIpv4Address(ueDevs);
            Ipv4Address ueAddr = ueIfaces.GetAddress(0);

            Ipv4StaticRoutingHelper routingHelper;
            routingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>())
                ->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
            routingHelper.GetStaticRouting(ueNodes.Get(0)->GetObject<Ipv4>())
                ->SetDefaultRoute(epcHelper->GetUeDefaultGatewayAddress(), 1);

            nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

            Ptr<NrGnbRrc> gnbRrc = gnbDev->GetRrc();
            Ptr<NrUeRrc> ueRrc = ueDev->GetRrc();
            const uint16_t cell0 = gnbDev->GetCellId();

            spy0.Attach(gnbRrc);
            ueSpy.Attach(ueRrc);
            cmacSpy0.Attach(gnbDev->GetMac(0), gnbRrc->GetNrGnbCmacSapUser(0), &reuseRntiOnce);
            cmacSpy1.Attach(gnbDev->GetMac(1), gnbRrc->GetNrGnbCmacSapUser(1), &reuseRntiOnce);

            constexpr uint16_t dlPort = 9121;
            constexpr uint16_t ulPort = 9122;
            PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), dlPort));
            ApplicationContainer dlSinkApps = dlSinkHelper.Install(ueNodes.Get(0));
            dlSinkApps.Start(MilliSeconds(350));
            dlSinkApps.Stop(MilliSeconds(750));
            Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));

            UdpClientHelper dlClient(ueAddr, dlPort);
            dlClient.SetAttribute("MaxPackets", UintegerValue(25));
            dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            dlClient.SetAttribute("PacketSize", UintegerValue(200));
            ApplicationContainer dlClientApps = dlClient.Install(remoteHost);
            dlClientApps.Start(MilliSeconds(450));
            dlClientApps.Stop(MilliSeconds(700));

            PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            ApplicationContainer ulSinkApps = ulSinkHelper.Install(remoteHost);
            ulSinkApps.Start(MilliSeconds(350));
            ulSinkApps.Stop(MilliSeconds(750));
            Ptr<PacketSink> ulSink = DynamicCast<PacketSink>(ulSinkApps.Get(0));

            UdpClientHelper ulClient(remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(25));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulClient.SetAttribute("PacketSize", UintegerValue(200));
            ApplicationContainer ulClientApps = ulClient.Install(ueNodes.Get(0));
            ulClientApps.Start(MilliSeconds(450));
            ulClientApps.Stop(MilliSeconds(700));

            // t = 215 ms: switch gNB primary BWP for srcRnti from default BWP 0 -> non-default
            // BWP 1 (dispatched via Simulator::ScheduleNow).
            Simulator::Schedule(MilliSeconds(215), [&, gnbRrc]() {
                srcRnti = ueRrc->GetRnti();
                if (srcRnti != 0 && gnbRrc->HasUeManager(srcRnti))
                {
                    Ptr<NrUeManager> mgr = gnbRrc->GetUeManager(srcRnti);
                    ccIdInitial = mgr->GetComponentCarrierId();
                    primaryBwpInitial = mgr->GetPrimaryBwp();
                    gnbRrc->GetNrGnbRrcSapProvider()->RecvIdealBwpSwitchIndication(srcRnti, 1);
                }
            });

            // t = 220 ms: verify primary BWP switch took effect, then silently drop the UE link
            // so gNB retains primaryBwpId=1.
            Simulator::Schedule(MilliSeconds(220), [&, gnbDev, gnbRrc]() {
                if (srcRnti != 0 && gnbRrc->HasUeManager(srcRnti))
                {
                    Ptr<NrUeManager> mgr = gnbRrc->GetUeManager(srcRnti);
                    primaryBwpAfterSwitch = mgr->GetPrimaryBwp();
                    bwpIndexAfterSwitch = gnbDev->GetBwpManager()->PeekBwpIndex(srcRnti, 1);
                }
                ueSpy.dropIdealContextRemove = true;
                ueRrc->ForceRadioLinkFailure();
            });

            // t = 240 ms: reconnect UE on default BWP 0 with the same srcRnti.
            Simulator::Schedule(MilliSeconds(240), [&, gnbDev, gnbRrc, ueDev, cell0]() {
                spy0.connSetupCount = 0;
                spy0.setupUeCount = 0;
                spy0.onConnSetup = [&, gnbDev, gnbRrc](uint16_t rnti,
                                                       const NrRrcSap::RrcConnectionSetup&) {
                    if (rnti == srcRnti && gnbRrc->HasUeManager(rnti))
                    {
                        primaryBwpAtConnSetup = gnbRrc->GetUeManager(rnti)->GetPrimaryBwp();
                        bwpIndexAtConnSetup = gnbDev->GetBwpManager()->GetBwpIndex(rnti, 1);
                    }
                };
                reuseRntiOnce = srcRnti;
                ueDev->GetNas()->Connect(cell0, gnbDev->GetBwpArfcn(0));
            });

            Simulator::Stop(MilliSeconds(750));
            Simulator::Run();

            connSetupAfterReset = spy0.connSetupCount;
            setupUeAfterReset = spy0.setupUeCount;
            if (srcRnti != 0 && gnbRrc->HasUeManager(srcRnti))
            {
                Ptr<NrUeManager> mgr = gnbRrc->GetUeManager(srcRnti);
                gnbFinalState = mgr->GetState();
                primaryBwpFinal = mgr->GetPrimaryBwp();
                bwpIndexFinal = gnbDev->GetBwpManager()->GetBwpIndex(srcRnti, 1);
            }
            ueFinalState = ueRrc->GetState();
            ueFinalRnti = ueRrc->GetRnti();
            dlRxBytes = dlSink->GetTotalRx();
            ulRxBytes = ulSink->GetTotalRx();
        }

        NS_TEST_ASSERT_MSG_NE(srcRnti, 0u, tag + "UE must attach on default BWP 0 initially");
        NS_TEST_ASSERT_MSG_EQ(+ccIdInitial, 0u, tag + "Initial CC ID must be 0");
        NS_TEST_ASSERT_MSG_EQ(+primaryBwpInitial, 0u, tag + "Initial primary BWP must be 0");
        NS_TEST_ASSERT_MSG_EQ(+primaryBwpAfterSwitch,
                              1u,
                              tag + "Primary BWP must switch to 1 before reconnection");
        NS_TEST_ASSERT_MSG_EQ(+bwpIndexAfterSwitch,
                              1u,
                              tag + "BwpManagerGnb DL routing must point to BWP 1 before reset");

        NS_TEST_EXPECT_MSG_GT_OR_EQ(connSetupAfterReset,
                              1u,
                              tag + "gNB must send RrcConnectionSetup on reconnection");
        NS_TEST_EXPECT_MSG_EQ(setupUeAfterReset,
                              0u,
                              tag + "Reset must NOT call DoSetupUe() in-place");
        NS_TEST_EXPECT_MSG_EQ(+primaryBwpAtConnSetup,
                              +ccIdInitial,
                              tag + "m_primaryBwpId must be reset to m_componentCarrierId (0) on "
                                     "RecvRrcConnectionRequest");
        NS_TEST_EXPECT_MSG_EQ(+bwpIndexAtConnSetup,
                              0u,
                              tag + "BwpManagerGnb DL routing for SRB1 must reset to BWP 0");
        NS_TEST_EXPECT_MSG_EQ(+primaryBwpFinal,
                              +ccIdInitial,
                              tag + "Final m_primaryBwpId must remain default BWP 0");
        NS_TEST_EXPECT_MSG_EQ(+bwpIndexFinal,
                              0u,
                              tag + "Final BwpManagerGnb DL routing must remain on BWP 0");
        NS_TEST_EXPECT_MSG_EQ(gnbFinalState,
                              NrUeManager::CONNECTED_NORMALLY,
                              tag + "gNB UE manager must reach CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag + "UE must reach CONNECTED_NORMALLY on default BWP 0");
        NS_TEST_EXPECT_MSG_EQ(ueFinalRnti, srcRnti, tag + "UE must keep srcRnti");
        NS_TEST_EXPECT_MSG_GT(dlRxBytes,
                              0u,
                              tag + "Post-reconnection DL UDP traffic must flow on BWP 0");
        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              0u,
                              tag + "Post-reconnection UL UDP traffic must flow on BWP 0");
    }

    /**
     * @brief Sub-test G3: Verify FDD primary BWP reset clears per-UE override instead of installing
     *        the UL-only m_componentCarrierId (BWP 1) as DL primary BWP after a prior DL BWP switch
     *        indication on a paired FDD NTN cell (Real RRC + EPC + NrPdcp::EnableReordering=true).
     */
    void VerifyFddPrimaryBwpResetOnReconnection()
    {
        const std::string tag = "[Sub-test G3: Real FDD BWP reset] ";

        uint16_t cell0 = 0;
        uint16_t srcRnti = 0;
        uint16_t reuseRntiOnce = 0;
        uint8_t ccIdInitial = 255;
        uint8_t primaryBwpAfterSwitch = 255;
        uint8_t bwpIndexAtConnSetup = 255;
        uint8_t bwpIndexFinal = 255;
        uint32_t connSetupAfterReset = 0;
        NrUeManager::State gnbFinalState = NrUeManager::INITIAL_RANDOM_ACCESS;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;
        uint64_t dlRxBytes = 0;
        uint64_t ulRxBytes = 0;

        {
            SpyGnbRrcSapUser spy0;
            SpyUeRrcSapUser ueSpy;
            ReuseRntiCmacSapUser cmacSpy0;
            ReuseRntiCmacSapUser cmacSpy1;
            ConnReconnSimGuard cleanup;
            cleanup.gnbRrcSpies.push_back(&spy0);
            cleanup.ueRrcSpy = &ueSpy;
            cleanup.cmacSpies.push_back(&cmacSpy0);
            cleanup.cmacSpies.push_back(&cmacSpy1);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                Seconds(2.0),
                52,
                50,
                40,
                false);
            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(2.0)));

            cell0 = s.cellIds[0];
            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            ueRrc->SetAttribute("T300", TimeValue(Seconds(2.0)));

            spy0.Attach(sat0Rrc);
            ueSpy.Attach(ueRrc);
            cmacSpy0.Attach(sat0Dev->GetMac(0), sat0Rrc->GetNrGnbCmacSapUser(0), &reuseRntiOnce);
            cmacSpy1.Attach(sat0Dev->GetMac(1), sat0Rrc->GetNrGnbCmacSapUser(1), &reuseRntiOnce);

            NodeContainer remoteHostContainer;
            remoteHostContainer.Create(1);
            Ptr<Node> remoteHost = remoteHostContainer.Get(0);
            InternetStackHelper internet;
            internet.Install(remoteHostContainer);

            PointToPointHelper p2ph;
            p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
            p2ph.SetDeviceAttribute("Mtu", UintegerValue(2500));
            p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
            NetDeviceContainer internetDevs = p2ph.Install(s.epcHelper->GetPgwNode(), remoteHost);
            Ipv4AddressHelper ipv4h;
            ipv4h.SetBase("1.0.0.0", "255.0.0.0");
            Ipv4InterfaceContainer internetIfaces = ipv4h.Assign(internetDevs);
            Ipv4Address remoteHostAddr = internetIfaces.GetAddress(1);
            Ipv4Address ueAddr = s.ueNodes.Get(0)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();

            Ipv4StaticRoutingHelper routingHelper;
            routingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>())
                ->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
            routingHelper.GetStaticRouting(s.ueNodes.Get(0)->GetObject<Ipv4>())
                ->SetDefaultRoute(s.epcHelper->GetUeDefaultGatewayAddress(), 1);

            constexpr uint16_t dlPort = 9131;
            constexpr uint16_t ulPort = 9132;
            PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), dlPort));
            ApplicationContainer dlSinkApps = dlSinkHelper.Install(s.ueNodes.Get(0));
            dlSinkApps.Start(MilliSeconds(450));
            dlSinkApps.Stop(MilliSeconds(950));
            Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));

            UdpClientHelper dlClient(ueAddr, dlPort);
            dlClient.SetAttribute("MaxPackets", UintegerValue(25));
            dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            dlClient.SetAttribute("PacketSize", UintegerValue(200));
            ApplicationContainer dlClientApps = dlClient.Install(remoteHost);
            dlClientApps.Start(MilliSeconds(550));
            dlClientApps.Stop(MilliSeconds(900));

            PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            ApplicationContainer ulSinkApps = ulSinkHelper.Install(remoteHost);
            ulSinkApps.Start(MilliSeconds(450));
            ulSinkApps.Stop(MilliSeconds(950));
            Ptr<PacketSink> ulSink = DynamicCast<PacketSink>(ulSinkApps.Get(0));

            UdpClientHelper ulClient(remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(25));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulClient.SetAttribute("PacketSize", UintegerValue(200));
            ApplicationContainer ulClientApps = ulClient.Install(s.ueNodes.Get(0));
            ulClientApps.Start(MilliSeconds(550));
            ulClientApps.Stop(MilliSeconds(900));

            // t = 215 ms: UE sends ideal BWP switch to DL BWP 0 while m_componentCarrierId is
            // UL-only BWP 1 in paired FDD.
            Simulator::Schedule(MilliSeconds(215), [&, sat0Rrc]() {
                srcRnti = ueRrc->GetRnti();
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    ccIdInitial = sat0Rrc->GetUeManager(srcRnti)->GetComponentCarrierId();
                    sat0Rrc->GetNrGnbRrcSapProvider()->RecvIdealBwpSwitchIndication(srcRnti, 0);
                }
            });

            // t = 220 ms: verify m_primaryBwpId became 0 (!= ccIdInitial == 1), then drop link.
            Simulator::Schedule(MilliSeconds(220), [&, sat0Rrc]() {
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    primaryBwpAfterSwitch = sat0Rrc->GetUeManager(srcRnti)->GetPrimaryBwp();
                }
                ueSpy.dropIdealContextRemove = true;
                ueRrc->ForceRadioLinkFailure();
            });

            // t = 240 ms: reconnect with same srcRnti; DL routing must stay on DL BWP 0, never
            // overridden to UL-only BWP 1.
            Simulator::Schedule(MilliSeconds(240), [&, sat0Dev, sat0Rrc, ueDev = s.ueDev]() {
                spy0.connSetupCount = 0;
                spy0.onConnSetup = [&, sat0Dev, sat0Rrc](uint16_t rnti,
                                                         const NrRrcSap::RrcConnectionSetup&) {
                    if (rnti == srcRnti && sat0Rrc->HasUeManager(rnti))
                    {
                        bwpIndexAtConnSetup = sat0Dev->GetBwpManager()->PeekBwpIndex(rnti, 1);
                    }
                };
                reuseRntiOnce = srcRnti;
                ueDev->GetNas()->Connect(cell0, sat0Dev->GetBwpArfcn(0));
            });

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            connSetupAfterReset = spy0.connSetupCount;
            if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
            {
                gnbFinalState = sat0Rrc->GetUeManager(srcRnti)->GetState();
                bwpIndexFinal = sat0Dev->GetBwpManager()->PeekBwpIndex(srcRnti, 1);
            }
            ueFinalState = ueRrc->GetState();
            dlRxBytes = dlSink->GetTotalRx();
            ulRxBytes = ulSink->GetTotalRx();
        }

        NS_TEST_ASSERT_MSG_NE(srcRnti, 0u, tag + "UE must attach to FDD Sat 0 initially");
        NS_TEST_ASSERT_MSG_EQ(+ccIdInitial,
                              1u,
                              tag + "Paired FDD RACH component carrier ID must be UL BWP 1");
        NS_TEST_ASSERT_MSG_EQ(+primaryBwpAfterSwitch,
                              0u,
                              tag + "Primary BWP must become DL BWP 0 after switch indication");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(connSetupAfterReset,
                                    1u,
                                    tag + "gNB must send RrcConnectionSetup on reconnection");
        NS_TEST_EXPECT_MSG_EQ(+bwpIndexAtConnSetup,
                              0u,
                              tag + "FDD reset must clear DL override to default DL BWP 0 (not "
                                    "UL-only BWP 1)");
        NS_TEST_EXPECT_MSG_EQ(+bwpIndexFinal,
                              0u,
                              tag + "Final FDD DL routing must remain on DL BWP 0");
        NS_TEST_EXPECT_MSG_EQ(gnbFinalState,
                              NrUeManager::CONNECTED_NORMALLY,
                              tag + "gNB UE manager must reach CONNECTED_NORMALLY in FDD");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag + "UE must reach CONNECTED_NORMALLY in FDD");
        NS_TEST_EXPECT_MSG_GT(dlRxBytes,
                              0u,
                              tag + "Post-reconnection DL UDP traffic must flow on FDD DL BWP 0");
        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              0u,
                              tag + "Post-reconnection UL UDP traffic must flow on FDD UL BWP 1");
    }

    void DoRun() override
    {
        VerifyReconnectFromConnectedNormally(true);
        VerifyReconnectFromConnectedNormally(false);
        VerifyReconnectFromHandoverLeaving(true);
        VerifyReconnectFromHandoverLeaving(false);
        VerifyDeepSrb1RlcAndPdcpReset();
        VerifyTimeoutsRejectAndHandoverJoiningGuard();
        VerifyPrimaryBwpResetOnReconnection(true);
        VerifyPrimaryBwpResetOnReconnection(false);
        VerifyFddPrimaryBwpResetOnReconnection();
    }
};

// -----------------------------------------------------------------------------
// Helpers and Spies for 3GPP TS 38.323 / TS 38.331 / TS 38.423 / TS 38.300
// AM DRB PDCP SN Continuity Across X2 Handover & CHO Tests
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Assign a 32-bit sequence number into a field that may be uint16_t (pre-fix) or
 *        uint32_t (post-fix) without triggering narrowing compiler warnings.
 *
 * @tparam T Destination integer field type.
 * @param dst Destination field reference.
 * @param val 32-bit PDCP sequence number value.
 */
template <typename T>
void
AssignPdcpSnField(T& dst, uint32_t val)
{
    dst = static_cast<T>(val);
}

/**
 * @ingroup tests
 * @brief Return the first NrDataRadioBearerInfo from an NrUeRrc or NrUeManager DataRadioBearerMap.
 *
 * @param owner Ptr to NrUeRrc or NrUeManager exposing DataRadioBearerMap.
 * @return First DRB info pointer, or nullptr if none exists.
 */
Ptr<NrDataRadioBearerInfo>
GetSingleDrbInfo(Ptr<Object> owner)
{
    if (!owner)
    {
        return nullptr;
    }
    ObjectMapValue drbMap;
    owner->GetAttribute("DataRadioBearerMap", drbMap);
    if (drbMap.GetN() == 0)
    {
        return nullptr;
    }
    return DynamicCast<NrDataRadioBearerInfo>(drbMap.Begin()->second);
}

/**
 * @ingroup tests
 * @brief Configure the propagation delay on the PointToPointChannel connecting two gNB X2 nodes.
 *
 * @param gnbA First satellite gNB node.
 * @param gnbB Second satellite gNB node.
 * @param delay Desired one-way X2 ISL propagation delay.
 * @return True if the connecting X2 channel was found and updated.
 */
bool
SetX2ChannelDelay(Ptr<Node> gnbA, Ptr<Node> gnbB, Time delay)
{
    if (!gnbA || !gnbB)
    {
        return false;
    }
    for (uint32_t i = 0; i < gnbA->GetNDevices(); ++i)
    {
        Ptr<PointToPointNetDevice> devA = DynamicCast<PointToPointNetDevice>(gnbA->GetDevice(i));
        if (!devA)
        {
            continue;
        }
        Ptr<Channel> ch = devA->GetChannel();
        if (!ch || ch->GetNDevices() != 2)
        {
            continue;
        }
        Ptr<Node> n0 = ch->GetDevice(0)->GetNode();
        Ptr<Node> n1 = ch->GetDevice(1)->GetNode();
        if ((n0 == gnbA && n1 == gnbB) || (n0 == gnbB && n1 == gnbA))
        {
            ch->SetAttribute("Delay", TimeValue(delay));
            return true;
        }
    }
    return false;
}

/**
 * @ingroup tests
 * @brief Build a tagged payload packet with 4-byte big-endian sequence number and 1-byte tag.
 *
 * @param seq Monotonic sequence number.
 * @param tag One-byte phase/cycle marker tag.
 * @param totalBytes Total packet payload size in bytes (>= 5).
 * @return Newly created tagged packet.
 */
Ptr<Packet>
CreateTaggedPayloadPacket(uint32_t seq, uint8_t tag, uint32_t totalBytes = 200)
{
    std::vector<uint8_t> buf(std::max<uint32_t>(totalBytes, 5u), 0u);
    buf[0] = static_cast<uint8_t>((seq >> 24) & 0xFFu);
    buf[1] = static_cast<uint8_t>((seq >> 16) & 0xFFu);
    buf[2] = static_cast<uint8_t>((seq >> 8) & 0xFFu);
    buf[3] = static_cast<uint8_t>(seq & 0xFFu);
    buf[4] = tag;
    return Create<Packet>(buf.data(), static_cast<uint32_t>(buf.size()));
}

/**
 * @ingroup tests
 * @brief Decode a tagged payload packet created by CreateTaggedPayloadPacket().
 *
 * @param p Packet containing at least 5 bytes of tagged payload.
 * @param seq Output sequence number.
 * @param tag Output one-byte phase/cycle tag.
 * @return True if packet had at least 5 bytes and was decoded.
 */
bool
ParseTaggedPayloadPacket(Ptr<const Packet> p, uint32_t& seq, uint8_t& tag)
{
    if (!p || p->GetSize() < 5)
    {
        return false;
    }
    uint8_t buf[5] = {0};
    p->CopyData(buf, 5);
    seq = (static_cast<uint32_t>(buf[0]) << 24) | (static_cast<uint32_t>(buf[1]) << 16) |
          (static_cast<uint32_t>(buf[2]) << 8) | static_cast<uint32_t>(buf[3]);
    tag = buf[4];
    return true;
}

/**
 * @ingroup tests
 * @brief Record of a single received tagged packet.
 */
struct TaggedPacketRecord
{
    Time rxTime;      ///< Simulator timestamp when packet was received
    uint32_t seq{0};  ///< Decoded 32-bit sequence number
    uint8_t tag{0};   ///< Decoded 1-byte phase/cycle tag
};

/**
 * @ingroup tests
 * @brief Lightweight UDP receiver recording tagged packets with arrival timestamps.
 */
class TaggedUdpReceiver
{
  public:
    /**
     * @brief Bind a UDP socket on @p node listening on @p port.
     *
     * @param node Node on which to create and bind the UDP socket.
     * @param port UDP port number.
     */
    void Install(Ptr<Node> node, uint16_t port)
    {
        Close();
        m_socket = Socket::CreateSocket(node, UdpSocketFactory::GetTypeId());
        const int rc = m_socket->Bind(InetSocketAddress(Ipv4Address::GetAny(), port));
        NS_ASSERT_MSG(rc == 0, "TaggedUdpReceiver bind failed on port " << port);
        m_socket->SetRecvCallback(MakeCallback(&TaggedUdpReceiver::HandleRead, this));
    }

    /**
     * @brief Detach receive callback and close socket cleanly before Simulator::Destroy().
     */
    void Close()
    {
        if (m_socket)
        {
            m_socket->SetRecvCallback(MakeNullCallback<void, Ptr<Socket>>());
            m_socket->Close();
            m_socket = nullptr;
        }
    }

    /**
     * @brief Return all received packet records.
     *
     * @return Const reference to received packet records.
     */
    const std::vector<TaggedPacketRecord>& GetRecords() const
    {
        return m_records;
    }

    /**
     * @brief Count received packets matching @p tag.
     *
     * @param tag Phase tag to count.
     * @return Number of received packets carrying @p tag.
     */
    uint32_t CountByTag(uint8_t tag) const
    {
        uint32_t count = 0;
        for (const auto& rec : m_records)
        {
            if (rec.tag == tag)
            {
                ++count;
            }
        }
        return count;
    }

    /**
     * @brief Count distinct sequence numbers received for @p tag.
     *
     * @param tag Phase tag to filter.
     * @return Number of unique sequence numbers received carrying @p tag.
     */
    uint32_t CountUniqueSeqByTag(uint8_t tag) const
    {
        std::set<uint32_t> uniq;
        for (const auto& rec : m_records)
        {
            if (rec.tag == tag)
            {
                uniq.insert(rec.seq);
            }
        }
        return static_cast<uint32_t>(uniq.size());
    }

  private:
    void HandleRead(Ptr<Socket> socket)
    {
        while (Ptr<Packet> p = socket->Recv())
        {
            uint32_t seq = 0;
            uint8_t tag = 0;
            if (ParseTaggedPayloadPacket(p, seq, tag))
            {
                m_records.push_back(TaggedPacketRecord{Simulator::Now(), seq, tag});
            }
        }
    }

    Ptr<Socket> m_socket;                    ///< Bound UDP receiver socket
    std::vector<TaggedPacketRecord> m_records; ///< Received tagged packet records
};

/**
 * @ingroup tests
 * @brief Lightweight UDP sender for injecting tagged packets at exact scheduled times.
 */
class TaggedUdpSender
{
  public:
    /**
     * @brief Create and connect a UDP socket on @p node targeting @p dstAddr:@p dstPort.
     *
     * @param node Source node.
     * @param dstAddr Destination IPv4 address.
     * @param dstPort Destination UDP port.
     */
    void Install(Ptr<Node> node, Ipv4Address dstAddr, uint16_t dstPort)
    {
        Close();
        m_socket = Socket::CreateSocket(node, UdpSocketFactory::GetTypeId());
        const int rc = m_socket->Connect(InetSocketAddress(dstAddr, dstPort));
        NS_ASSERT_MSG(rc == 0, "TaggedUdpSender connect failed");
    }

    /**
     * @brief Send one tagged UDP datagram immediately.
     *
     * @param seq Monotonic sequence number.
     * @param tag One-byte phase marker tag.
     * @param payloadBytes Payload size in bytes.
     */
    void Send(uint32_t seq, uint8_t tag, uint32_t payloadBytes = 200)
    {
        if (m_socket)
        {
            m_socket->Send(CreateTaggedPayloadPacket(seq, tag, payloadBytes));
        }
    }

    /**
     * @brief Close the UDP sender socket cleanly before Simulator::Destroy().
     */
    void Close()
    {
        if (m_socket)
        {
            m_socket->Close();
            m_socket = nullptr;
        }
    }

  private:
    Ptr<Socket> m_socket; ///< Connected UDP sender socket
};

/**
 * @ingroup tests
 * @brief Forwarding NrEpcX2SapUser spy that records received X2 SN STATUS TRANSFER messages
 *        while forwarding all X2 primitives transparently to the real NrGnbRrc.
 */
class SpyForwardingX2SapUser : public NrEpcX2SapUser
{
  public:
    /**
     * @brief Interpose this spy between @p x2 and @p gnbRrc.
     *
     * @param x2 Target gNB NrEpcX2 entity.
     * @param gnbRrc Target gNB NrGnbRrc entity.
     */
    void Attach(Ptr<NrEpcX2> x2, Ptr<NrGnbRrc> gnbRrc)
    {
        Detach();
        if (x2 && gnbRrc)
        {
            m_x2 = x2;
            m_inner = gnbRrc->GetEpcX2SapUser();
            m_x2->SetEpcX2SapUser(this);
        }
    }

    /**
     * @brief Restore the original NrEpcX2SapUser before Simulator::Destroy().
     */
    void Detach()
    {
        if (m_x2 && m_inner)
        {
            m_x2->SetEpcX2SapUser(m_inner);
        }
        m_x2 = nullptr;
        m_inner = nullptr;
    }

    void RecvHandoverRequest(HandoverRequestParams params) override
    {
        m_inner->RecvHandoverRequest(params);
    }

    void RecvHandoverRequestAck(HandoverRequestAckParams params) override
    {
        m_inner->RecvHandoverRequestAck(params);
    }

    void RecvHandoverPreparationFailure(HandoverPreparationFailureParams params) override
    {
        m_inner->RecvHandoverPreparationFailure(params);
    }

    void RecvSnStatusTransfer(SnStatusTransferParams params) override
    {
        snStatusTimes.push_back(Simulator::Now());
        snStatusMsgs.push_back(params);
        m_inner->RecvSnStatusTransfer(params);
    }

    void RecvUeContextRelease(UeContextReleaseParams params) override
    {
        m_inner->RecvUeContextRelease(params);
    }

    void RecvLoadInformation(LoadInformationParams params) override
    {
        m_inner->RecvLoadInformation(params);
    }

    void RecvResourceStatusUpdate(ResourceStatusUpdateParams params) override
    {
        m_inner->RecvResourceStatusUpdate(params);
    }

    void RecvUeData(UeDataParams params) override
    {
        m_inner->RecvUeData(params);
    }

    void RecvHandoverCancel(HandoverCancelParams params) override
    {
        m_inner->RecvHandoverCancel(params);
    }

    std::vector<SnStatusTransferParams> snStatusMsgs; ///< Captured SN STATUS TRANSFER messages
    std::vector<Time> snStatusTimes;                  ///< Timestamps of captured messages

  private:
    Ptr<NrEpcX2> m_x2;                 ///< Observed NrEpcX2 entity
    NrEpcX2SapUser* m_inner{nullptr};  ///< Original gNB RRC X2 SAP user
};

/**
 * @ingroup tests
 * @brief Observed PDCP PDU submission record captured between NrPdcp and NrRlc.
 */
struct ObservedPdcpPduRecord
{
    Time txTime;         ///< Submission timestamp
    uint32_t sn{0};      ///< Decoded PDCP sequence number
    bool flagAtTx{false}; ///< Snapshot of optional caller boolean flag at submission time
    bool hasTaggedSdu{false}; ///< True when SDU payload was decoded as tagged payload
    uint32_t sduSeq{0};  ///< Decoded tagged SDU sequence number (when hasTaggedSdu is true)
    uint8_t sduTag{0};   ///< Decoded tagged SDU marker byte (when hasTaggedSdu is true)
};

/**
 * @ingroup tests
 * @brief Forwarding NrRlcSapProvider spy interposed on NrPdcp to observe every PDCP PDU
 *        submitted to lower RLC (SN, timestamp, and optional raw-SDU payload marker).
 */
class SpyForwardingRlcSapProvider : public NrRlcSapProvider
{
  public:
    /**
     * @brief Attach this spy to @p pdcp, forwarding to @p innerRlcSap (or custom sink callback).
     *
     * @param pdcp NrPdcp entity whose RLC SAP provider is replaced.
     * @param innerRlcSap Underlying NrRlcSapProvider to forward to (may be nullptr if using cb).
     * @param parseRawTaggedSdu If true, parse first 5 bytes of PDCP SDU as tagged payload.
     * @param flagPtr Optional boolean pointer sampled at every TransmitPdcpPdu call.
     */
    void Attach(Ptr<NrPdcp> pdcp,
                NrRlcSapProvider* innerRlcSap,
                bool parseRawTaggedSdu = false,
                const bool* flagPtr = nullptr)
    {
        Detach();
        if (!pdcp)
        {
            return;
        }
        m_pdcp = pdcp;
        m_inner = innerRlcSap;
        m_snBits = pdcp->GetSnFieldLength();
        m_parseRawTaggedSdu = parseRawTaggedSdu;
        m_flagPtr = flagPtr;
        m_pdcp->SetNrRlcSapProvider(this);
    }

    /**
     * @brief Restore the original NrRlcSapProvider on the observed NrPdcp.
     */
    void Detach()
    {
        if (m_pdcp)
        {
            m_pdcp->SetNrRlcSapProvider(m_inner);
        }
        m_pdcp = nullptr;
        m_inner = nullptr;
        m_flagPtr = nullptr;
    }

    void TransmitPdcpPdu(TransmitPdcpPduParameters params) override
    {
        ObservedPdcpPduRecord rec{};
        rec.txTime = Simulator::Now();
        rec.flagAtTx = (m_flagPtr != nullptr) ? *m_flagPtr : false;
        if (params.pdcpPdu)
        {
            Ptr<Packet> copy = params.pdcpPdu->Copy();
            NrPdcpHeader hdr;
            hdr.SetSnFieldLength(m_snBits);
            copy->RemoveHeader(hdr);
            rec.sn = hdr.GetSequenceNumber();
            if (m_parseRawTaggedSdu)
            {
                rec.hasTaggedSdu = ParseTaggedPayloadPacket(copy, rec.sduSeq, rec.sduTag);
            }
        }
        records.push_back(rec);
        if (onTransmitPdu)
        {
            onTransmitPdu(params.pdcpPdu);
        }
        if (m_inner)
        {
            m_inner->TransmitPdcpPdu(params);
        }
    }

    std::vector<ObservedPdcpPduRecord> records;     ///< Captured PDCP PDU records
    std::function<void(Ptr<Packet>)> onTransmitPdu; ///< Optional sink/forward hook per PDCP PDU

  private:
    Ptr<NrPdcp> m_pdcp;                  ///< Observed NrPdcp instance
    NrRlcSapProvider* m_inner{nullptr};  ///< Underlying RLC SAP provider
    uint8_t m_snBits{12};                ///< Configured PDCP SN bit width
    bool m_parseRawTaggedSdu{false};     ///< Whether SDU payload carries raw tagged header
    const bool* m_flagPtr{nullptr};      ///< Optional caller flag sampled on each TX
};

/**
 * @ingroup tests
 * @brief RAII cleanup guard for PDCP handover and CHO SN continuity tests.
 *
 * Detaches all spies, closes all UDP sockets, disposes any standalone objects, and invokes
 * Simulator::Destroy() before stack-allocated mocks unwind on assertion failure.
 */
struct PdcpHoCleanupGuard
{
    std::vector<SpyGnbRrcSapUser*> gnbRrcSpies;        ///< gNB RRC spies to detach
    std::vector<SpyForwardingX2SapUser*> x2Spies;      ///< X2 SAP spies to detach
    std::vector<SpyForwardingRlcSapProvider*> rlcSpies; ///< RLC SAP spies to detach
    std::vector<TaggedUdpReceiver*> udpReceivers;      ///< UDP receivers to close
    std::vector<TaggedUdpSender*> udpSenders;          ///< UDP senders to close
    std::function<void()> extraCleanup;                ///< Optional extra disposal hook

    /**
     * @brief Detach all spies, close sockets, run extra cleanup, and destroy Simulator.
     */
    ~PdcpHoCleanupGuard()
    {
        for (auto* spy : rlcSpies)
        {
            if (spy)
            {
                spy->Detach();
            }
        }
        for (auto* spy : x2Spies)
        {
            if (spy)
            {
                spy->Detach();
            }
        }
        for (auto* spy : gnbRrcSpies)
        {
            if (spy)
            {
                spy->Detach();
            }
        }
        for (auto* rx : udpReceivers)
        {
            if (rx)
            {
                rx->Close();
            }
        }
        for (auto* tx : udpSenders)
        {
            if (tx)
            {
                tx->Close();
            }
        }
        if (extraCleanup)
        {
            extraCleanup();
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Install a remote host connected to PGW for bidirectional DL/UL tagged UDP verification.
 *
 * @param s Active NtnChoScenario with EPC helper and UE node.
 * @param remoteHostOut Output remote host node.
 * @param remoteHostAddrOut Output remote host IPv4 address.
 * @param ueAddrOut Output UE IPv4 address.
 */
void
AttachRemoteHostToNtnScenario(const NtnChoScenario& s,
                              Ptr<Node>& remoteHostOut,
                              Ipv4Address& remoteHostAddrOut,
                              Ipv4Address& ueAddrOut)
{
    NodeContainer remoteHostContainer;
    remoteHostContainer.Create(1);
    remoteHostOut = remoteHostContainer.Get(0);
    InternetStackHelper internet;
    internet.Install(remoteHostContainer);

    PointToPointHelper p2ph;
    p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
    p2ph.SetDeviceAttribute("Mtu", UintegerValue(2500));
    p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
    NetDeviceContainer internetDevs = p2ph.Install(s.epcHelper->GetPgwNode(), remoteHostOut);

    Ipv4AddressHelper ipv4h;
    ipv4h.SetBase("1.0.0.0", "255.0.0.0");
    Ipv4InterfaceContainer internetIfaces = ipv4h.Assign(internetDevs);
    remoteHostAddrOut = internetIfaces.GetAddress(1);
    ueAddrOut = s.ueNodes.Get(0)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();

    Ipv4StaticRoutingHelper routingHelper;
    routingHelper.GetStaticRouting(remoteHostOut->GetObject<Ipv4>())
        ->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
    routingHelper.GetStaticRouting(s.ueNodes.Get(0)->GetObject<Ipv4>())
        ->SetDefaultRoute(s.epcHelper->GetUeDefaultGatewayAddress(), 1);
}

/**
 * @ingroup tests
 * @brief Minimal mock UE CPHY SAP provider for deterministic NrUeRrc PDCP wraparound tests.
 */
class MockPdcpWrapCphySapProvider : public NrUeCphySapProvider
{
  public:
    void Reset() override
    {
    }
    void StartCellSearch(uint32_t) override
    {
    }
    void SynchronizeWithGnb(uint16_t cellId) override
    {
        m_cellId = cellId;
    }
    void SynchronizeWithGnb(uint16_t cellId, uint32_t arfcn) override
    {
        m_cellId = cellId;
        m_arfcn = arfcn;
    }
    uint16_t GetCellId() override
    {
        return m_cellId;
    }
    uint32_t GetArfcn() override
    {
        return m_arfcn;
    }
    void SetNumerology(uint16_t) override
    {
    }
    void SetDlBandwidth(uint16_t) override
    {
    }
    void ConfigureUplink(uint32_t, uint16_t) override
    {
    }
    void ConfigureReferenceSignalPower(int8_t) override
    {
    }
    void SetRnti(uint16_t) override
    {
    }
    void SetTransmissionMode(uint8_t) override
    {
    }
    void SetSrsConfigurationIndex(uint16_t) override
    {
    }
    void SetPa(double) override
    {
    }
    void SetRsrpFilterCoefficient(uint8_t) override
    {
    }
    void ResetPhyAfterRlf() override
    {
    }
    void ResetRlfParams() override
    {
    }
    void StartInSyncDetection() override
    {
    }
    void StartRadioLinkMonitoring() override
    {
    }
    void StopRadioLinkMonitoring() override
    {
    }
    Time GetLastDciTime() override
    {
        return Seconds(0);
    }
    void SetImsi(uint64_t) override
    {
    }
    void SetSymbolsPerSlot(uint32_t) override
    {
    }
    void SetPattern(std::string) override
    {
    }
    void SetDlCtrlSyms(uint8_t) override
    {
    }
    void SetUlCtrlSyms(uint8_t) override
    {
    }
    void SetNumRbPerRbg(uint32_t) override
    {
    }

  private:
    uint16_t m_cellId{0};   ///< Synchronized cell ID
    uint32_t m_arfcn{100};  ///< Configured carrier ARFCN
};

/**
 * @ingroup tests
 * @brief Minimal mock UE CMAC SAP provider for deterministic NrUeRrc PDCP wraparound tests.
 */
class MockPdcpWrapCmacSapProvider : public NrUeCmacSapProvider
{
  public:
    void ConfigureRach(RachConfig) override
    {
    }
    void StartContentionBasedRandomAccessProcedure() override
    {
    }
    void StartNonContentionBasedRandomAccessProcedure(uint16_t, uint8_t, uint8_t) override
    {
    }
    void AddLc(uint8_t, LogicalChannelConfig, NrMacSapUser*) override
    {
    }
    void RemoveLc(uint8_t) override
    {
    }
    void Reset() override
    {
    }
    void SetRnti(uint16_t) override
    {
    }
    void NotifyConnectionSuccessful() override
    {
    }
    void SetImsi(uint64_t) override
    {
    }
    void RegisterToGnb(uint16_t) override
    {
    }
};

/**
 * @ingroup tests
 * @brief Minimal mock UE CCM RRC SAP provider returning single-CC LC configuration.
 */
class MockPdcpWrapCcmRrcSapProvider : public NrUeCcmRrcSapProvider
{
  public:
    std::vector<LcsConfig> AddLc(uint8_t,
                                 NrUeCmacSapProvider::LogicalChannelConfig lcConfig,
                                 NrMacSapUser* msu) override
    {
        LcsConfig cfg{};
        cfg.componentCarrierId = 0;
        cfg.lcConfig = lcConfig;
        cfg.msu = msu;
        return {cfg};
    }
    std::vector<uint16_t> RemoveLc(uint8_t) override
    {
        return {0};
    }
    void Reset() override
    {
    }
    void NotifyConnectionReconfigurationMsg() override
    {
    }
    NrMacSapUser* ConfigureSignalBearer(uint8_t,
                                        NrUeCmacSapProvider::LogicalChannelConfig,
                                        NrMacSapUser* msu) override
    {
        return msu;
    }
};

/**
 * @ingroup tests
 * @brief Minimal no-op MAC SAP provider for deterministic NrUeRrc PDCP wraparound tests.
 */
class MockPdcpWrapMacSapProvider : public NrMacSapProvider
{
  public:
    void TransmitPdu(TransmitPduParameters) override
    {
    }
    void BufferStatusReport(BufferStatusReportParameters) override
    {
    }
};

/**
 * @ingroup tests
 * @brief Minimal no-op UE RRC SAP user for deterministic NrUeRrc PDCP wraparound tests.
 */
class MockPdcpWrapUeRrcSapUser : public NrUeRrcSapUser
{
  public:
    void Setup(SetupParameters) override
    {
    }
    void SendRrcConnectionRequest(RrcConnectionRequest) override
    {
    }
    void SendRrcConnectionSetupCompleted(RrcConnectionSetupCompleted) override
    {
    }
    void SendRrcConnectionReconfigurationCompleted(RrcConnectionReconfigurationCompleted) override
    {
    }
    void SendRrcConnectionReestablishmentRequest(RrcConnectionReestablishmentRequest) override
    {
    }
    void SendRrcConnectionReestablishmentComplete(RrcConnectionReestablishmentComplete) override
    {
    }
    void SendMeasurementReport(MeasurementReport) override
    {
    }
    void SendIdealUeContextRemoveRequest(uint16_t) override
    {
    }
    void SendIdealBwpSwitchIndication(uint16_t, uint8_t) override
    {
    }
};

/**
 * @ingroup tests
 * @brief Minimal no-op AS SAP user for deterministic NrUeRrc PDCP wraparound tests.
 */
class MockPdcpWrapAsSapUser : public NrAsSapUser
{
  public:
    void NotifyConnectionSuccessful() override
    {
    }
    void NotifyConnectionFailed() override
    {
    }
    void NotifyConnectionReleased() override
    {
    }
    void DeactivateQosFlow(uint8_t) override
    {
    }
    void RecvData(Ptr<Packet>, uint8_t) override
    {
    }
};

/**
 * @ingroup tests
 * @brief PDCP SAP user recording delivered tagged SDUs from a peer Target gNB NrPdcp.
 */
class RecordingPdcpSapUser : public NrPdcpSapUser
{
  public:
    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        uint32_t seq = 0;
        uint8_t tag = 0;
        if (ParseTaggedPayloadPacket(params.pdcpSdu, seq, tag))
        {
            delivered.push_back(TaggedPacketRecord{Simulator::Now(), seq, tag});
        }
    }

    std::vector<TaggedPacketRecord> delivered; ///< Delivered SDU records
};

// -----------------------------------------------------------------------------
// Case 13: UE HO/CHO AM DRB PDCP SN Continuity, 18-bit X2 SN, UL Suspend & Wrap
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.323 Sec. 5.1.2 / 5.2.2.1, TS 38.331 Sec. 5.3.5.5.2,
 *        TS 38.423 Sec. 9.2.2.4, and TS 38.300 Sec. 9.2.3.4 AM DRB PDCP SN continuity
 *        across X2 handover and autonomous CHO:
 *        1. X2 NrEpcX2SnStatusTransferHeader 18-bit SN widening (uint32_t) and full-stack X2 HO
 *           for 12-bit NrRlcAm and 18-bit NrNtnRlcAm (natural small SN and high SN >= mod/2)
 *           with EnableReordering=true, plus UM DRB SN=0 reset check;
 *        2. Full-stack multi-satellite autonomous CondEventT1 CHO SN continuity (12-bit & 18-bit,
 *           natural & high SN, non-zero 25 ms X2 ISL delay, EnableReordering=true);
 *        3. UL SDU suspension/buffering during CONNECTED_HANDOVER RA window (non-RACH-less HO
 *           with pre-HO unconfirmed AM SDUs, ascending SN order, lossless retx, zero duplicates);
 *        4. Cross-HFN wraparound eviction guard on NrPdcp::m_amUnconfirmedTxSdus (SnDist > mod/2,
 *           natural 4,095-packet wraparound + sparse-deque 12-bit & 18-bit jumps).
 */
class NrNtnHoChoPdcpSnContinuityTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnHoChoPdcpSnContinuityTestCase()
        : TestCase("3GPP TS 38.323 and TS 38.331 UE HO and CHO AM DRB PDCP SN continuity, "
                   "18-bit NrNtnRlcAm X2 status transfer, UL RA suspend, and HFN wraparound")
    {
    }

  private:
    /**
     * @brief Verify NrEpcX2SnStatusTransferHeader serializes/deserializes full 18-bit PDCP SNs.
     */
    void VerifyX2SnStatusTransferHeader18Bit()
    {
        const uint32_t expectedDlSn = 150000u;
        const uint32_t expectedUlSn = 262143u;
        const uint32_t expectedDlHfn = 7u;
        const uint32_t expectedUlHfn = 11u;

        NrEpcX2Sap::ErabsSubjectToStatusTransferItem txItem{};
        NS_TEST_EXPECT_MSG_EQ(sizeof(txItem.dlPdcpSn),
                              sizeof(uint32_t),
                              "ErabsSubjectToStatusTransferItem::dlPdcpSn must be widened to "
                              "uint32_t for 18-bit NR PDCP SNs (TS 38.423 Sec. 9.2.2.4)");
        NS_TEST_EXPECT_MSG_EQ(sizeof(txItem.ulPdcpSn),
                              sizeof(uint32_t),
                              "ErabsSubjectToStatusTransferItem::ulPdcpSn must be widened to "
                              "uint32_t for 18-bit NR PDCP SNs (TS 38.423 Sec. 9.2.2.4)");

        txItem.erabId = 1;
        txItem.receiveStatusOfUlPdcpSdus.set(0);
        txItem.receiveStatusOfUlPdcpSdus.set(63);
        txItem.receiveStatusOfUlPdcpSdus.set(4095);
        AssignPdcpSnField(txItem.dlPdcpSn, expectedDlSn);
        AssignPdcpSnField(txItem.ulPdcpSn, expectedUlSn);
        txItem.dlHfn = expectedDlHfn;
        txItem.ulHfn = expectedUlHfn;

        NrEpcX2SnStatusTransferHeader txHdr;
        txHdr.SetOldGnbUeX2apId(10);
        txHdr.SetNewGnbUeX2apId(20);
        txHdr.SetErabsSubjectToStatusTransferList({txItem});

        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(txHdr);

        NrEpcX2SnStatusTransferHeader rxHdr;
        const uint32_t consumed = pkt->RemoveHeader(rxHdr);
        NS_TEST_ASSERT_MSG_EQ(consumed,
                              txHdr.GetSerializedSize(),
                              "Deserialized NrEpcX2SnStatusTransferHeader size must match "
                              "serialized size");
        NS_TEST_EXPECT_MSG_EQ(pkt->GetSize(),
                              0u,
                              "Packet must have zero trailing bytes after deserializing "
                              "NrEpcX2SnStatusTransferHeader");
        const auto rxList = rxHdr.GetErabsSubjectToStatusTransferList();
        NS_TEST_ASSERT_MSG_EQ(rxList.size(),
                              1u,
                              "SN STATUS TRANSFER header must deserialize 1 E-RAB item");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxList[0].dlPdcpSn),
                              expectedDlSn,
                              "18-bit dlPdcpSn=150000 must transfer intact without mod-65536 "
                              "truncation");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxList[0].ulPdcpSn),
                              expectedUlSn,
                              "18-bit ulPdcpSn=262143 must transfer intact without mod-65536 "
                              "truncation");
        NS_TEST_EXPECT_MSG_EQ(rxList[0].dlHfn, expectedDlHfn, "dlHfn must round-trip intact");
        NS_TEST_EXPECT_MSG_EQ(rxList[0].ulHfn, expectedUlHfn, "ulHfn must round-trip intact");
        NS_TEST_EXPECT_MSG_EQ(rxList[0].receiveStatusOfUlPdcpSdus.test(0),
                              true,
                              "UL receive status bit 0 must round-trip intact");
        NS_TEST_EXPECT_MSG_EQ(rxList[0].receiveStatusOfUlPdcpSdus.test(4095),
                              true,
                              "UL receive status bit 4095 must round-trip intact");
    }

    /**
     * @brief Run a full-stack 2-satellite X2 handover verifying AM DRB PDCP SN continuity and
     *        reordering-window synchronization across natural small SNs or high SNs >= mod/2.
     *
     * @param useNtnRlcAm True for RLC_NTN_AM_ALWAYS + NrUeRrc::UseNtnRlcAm=true, false for
     *        RLC_AM_ALWAYS.
     * @param snBits PDCP (and NrNtnRlcAm) SN field length in bits (12 or 18).
     * @param highDlSn If > 0, advance DL SN to this value (>= mod/2) before handover.
     * @param highUlSn If > 0, advance UL SN to this value (>= mod/2) before handover.
     */
    void VerifyFullStackX2Handover(bool useNtnRlcAm,
                                   uint8_t snBits,
                                   uint32_t highDlSn,
                                   uint32_t highUlSn)
    {
        const bool isHighSn = (highDlSn > 0 || highUlSn > 0);
        const std::string tag = std::string("[X2-HO ") + (useNtnRlcAm ? "NrNtnRlcAm " : "NrRlcAm ") +
                                std::to_string(snBits) + "b " +
                                (isHighSn ? "HighSN] " : "SmallSN] ");

        constexpr uint8_t kTagWarmup = 0x10;
        constexpr uint8_t kTagPreHo = 0x20;
        constexpr uint8_t kTagPostHo = 0x30;
        const uint32_t nPreHo = isHighSn ? 5u : 15u;
        const uint32_t nPostHo = 15u;

        bool drbTypeMatches = false;
        bool drbReorderingEnabled = false;
        uint8_t drbSnBits = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t ueFinalCell = 0;
        uint16_t cell1 = 0;
        NrPdcp* uePdcpPtrBeforeHo = nullptr;
        NrPdcp* uePdcpPtrAfterHo = nullptr;
        NrPdcp::Status srcStatusBeforeHo{0, 0};
        NrPdcp::Status ueStatusBeforeHo{0, 0};
        NrPdcp::Status ueStatusRightAfterHo{0, 0};
        NrPdcp::Status tgtStatusRightAfterHo{0, 0};
        NrPdcp::Status ueStatusFinal{0, 0};
        NrPdcp::Status tgtStatusFinal{0, 0};
        uint32_t x2SnStatusCount = 0;
        uint32_t x2SnItemCount = 0;
        uint32_t x2TransferredDlSn = 0;
        uint32_t x2TransferredUlSn = 0;
        uint32_t preHoDlRx = 0;
        uint32_t preHoUlRx = 0;
        uint32_t postHoDlRx = 0;
        uint32_t postHoUlRx = 0;
        uint32_t postHoDlUnique = 0;
        uint32_t postHoUlUnique = 0;

        {
            SpyForwardingX2SapUser tgtX2Spy;
            TaggedUdpReceiver ueDlRx;
            TaggedUdpReceiver remoteUlRx;
            TaggedUdpSender remoteDlTx;
            TaggedUdpSender ueUlTx;
            PdcpHoCleanupGuard cleanup;
            cleanup.x2Spies.push_back(&tgtX2Spy);
            cleanup.udpReceivers.push_back(&ueDlRx);
            cleanup.udpReceivers.push_back(&remoteUlRx);
            cleanup.udpSenders.push_back(&remoteDlTx);
            cleanup.udpSenders.push_back(&ueUlTx);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");
            cell1 = s.cellIds[1];

            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            const auto rlcMapping =
                useNtnRlcAm ? NrGnbRrc::RLC_NTN_AM_ALWAYS : NrGnbRrc::RLC_AM_ALWAYS;
            sat0Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(rlcMapping));
            sat1Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(rlcMapping));
            ueRrc->SetAttribute("UseNtnRlcAm", BooleanValue(useNtnRlcAm));

            Config::SetDefault("ns3::NrPdcp::SnFieldLength", UintegerValue(snBits));
            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(5.0)));
            if (useNtnRlcAm)
            {
                Config::SetDefault("ns3::NrNtnRlcAm::SnFieldLength", UintegerValue(snBits));
            }

            tgtX2Spy.Attach(s.satNodes.Get(1)->GetObject<NrEpcX2>(), sat1Rrc);

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);

            constexpr uint16_t dlPort = 9201;
            constexpr uint16_t ulPort = 9202;
            ueDlRx.Install(s.ueNodes.Get(0), dlPort);
            remoteUlRx.Install(remoteHost, ulPort);
            remoteDlTx.Install(remoteHost, ueAddr, dlPort);
            ueUlTx.Install(s.ueNodes.Get(0), remoteHostAddr, ulPort);

            // Warm-up or pre-HO traffic.
            if (isHighSn)
            {
                for (uint32_t i = 0; i < 3; ++i)
                {
                    Simulator::Schedule(MilliSeconds(180 + i * 10),
                                        [&, i]() { remoteDlTx.Send(i, kTagWarmup); });
                    Simulator::Schedule(MilliSeconds(180 + i * 10),
                                        [&, i]() { ueUlTx.Send(i, kTagWarmup); });
                }
                // Advance both Source gNB and UE AM DRB PDCP entities to synchronized high SNs.
                Simulator::Schedule(MilliSeconds(260), [&, sat0Rrc, ueRrc]() {
                    const uint16_t srcRnti = ueRrc->GetRnti();
                    Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                    Ptr<NrDataRadioBearerInfo> gnbDrb =
                        sat0Rrc->HasUeManager(srcRnti)
                            ? GetSingleDrbInfo(sat0Rrc->GetUeManager(srcRnti))
                            : nullptr;
                    if (ueDrb && ueDrb->m_pdcp && gnbDrb && gnbDrb->m_pdcp)
                    {
                        gnbDrb->m_pdcp->SetStatus(NrPdcp::Status{highDlSn, highUlSn});
                        ueDrb->m_pdcp->SetStatus(NrPdcp::Status{highUlSn, highDlSn});
                    }
                });
                for (uint32_t i = 0; i < nPreHo; ++i)
                {
                    Simulator::Schedule(MilliSeconds(280 + i * 10),
                                        [&, i]() { remoteDlTx.Send(i, kTagPreHo); });
                    Simulator::Schedule(MilliSeconds(280 + i * 10),
                                        [&, i]() { ueUlTx.Send(i, kTagPreHo); });
                }
            }
            else
            {
                for (uint32_t i = 0; i < nPreHo; ++i)
                {
                    Simulator::Schedule(MilliSeconds(180 + i * 10),
                                        [&, i]() { remoteDlTx.Send(i, kTagPreHo); });
                    Simulator::Schedule(MilliSeconds(180 + i * 10),
                                        [&, i]() { ueUlTx.Send(i, kTagPreHo); });
                }
            }

            // Snapshot DRB state right before reactive X2 handover at t = 410 ms.
            Simulator::Schedule(MilliSeconds(405), [&, sat0Rrc, ueRrc]() {
                const uint16_t srcRnti = ueRrc->GetRnti();
                Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                Ptr<NrDataRadioBearerInfo> gnbDrb =
                    sat0Rrc->HasUeManager(srcRnti)
                        ? GetSingleDrbInfo(sat0Rrc->GetUeManager(srcRnti))
                        : nullptr;
                if (ueDrb && ueDrb->m_rlc && ueDrb->m_pdcp && gnbDrb && gnbDrb->m_rlc &&
                    gnbDrb->m_pdcp)
                {
                    drbTypeMatches = useNtnRlcAm
                                         ? (ueDrb->m_rlc->GetObject<NrNtnRlcAm>() != nullptr &&
                                            gnbDrb->m_rlc->GetObject<NrNtnRlcAm>() != nullptr)
                                         : (ueDrb->m_rlc->GetObject<NrRlcAm>() != nullptr &&
                                            gnbDrb->m_rlc->GetObject<NrRlcAm>() != nullptr);
                    BooleanValue reord;
                    ueDrb->m_pdcp->GetAttribute("EnableReordering", reord);
                    drbReorderingEnabled = reord.Get();
                    drbSnBits = ueDrb->m_pdcp->GetSnFieldLength();
                    uePdcpPtrBeforeHo = PeekPointer(ueDrb->m_pdcp);
                    ueStatusBeforeHo = ueDrb->m_pdcp->GetStatus();
                    srcStatusBeforeHo = gnbDrb->m_pdcp->GetStatus();
                }
            });

            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* count, uint64_t, uint16_t, uint16_t) { ++(*count); },
                    &hoEndOkCount));

            s.nrHelper->HandoverRequest(MilliSeconds(410),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(0),
                                        s.gnbDevs.Get(1));

            // Snapshot UE and Target gNB PDCP state after HO completes, before post-HO traffic.
            Simulator::Schedule(MilliSeconds(510), [&, sat1Rrc, ueRrc]() {
                Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                if (ueDrb && ueDrb->m_pdcp)
                {
                    uePdcpPtrAfterHo = PeekPointer(ueDrb->m_pdcp);
                    ueStatusRightAfterHo = ueDrb->m_pdcp->GetStatus();
                }
                const uint16_t tgtRnti = ueRrc->GetRnti();
                if (sat1Rrc->HasUeManager(tgtRnti))
                {
                    Ptr<NrDataRadioBearerInfo> tgtDrb =
                        GetSingleDrbInfo(sat1Rrc->GetUeManager(tgtRnti));
                    if (tgtDrb && tgtDrb->m_pdcp)
                    {
                        tgtStatusRightAfterHo = tgtDrb->m_pdcp->GetStatus();
                    }
                }
            });

            // Send post-HO DL and UL bursts well before the 5.0 s ReorderingTimer can expire.
            for (uint32_t i = 0; i < nPostHo; ++i)
            {
                Simulator::Schedule(MilliSeconds(530 + i * 10),
                                    [&, i]() { remoteDlTx.Send(i, kTagPostHo); });
                Simulator::Schedule(MilliSeconds(530 + i * 10),
                                    [&, i]() { ueUlTx.Send(i, kTagPostHo); });
            }

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            ueFinalCell = ueRrc->GetCellId();
            if (Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc); ueDrb && ueDrb->m_pdcp)
            {
                ueStatusFinal = ueDrb->m_pdcp->GetStatus();
            }
            const uint16_t tgtRnti = ueRrc->GetRnti();
            if (sat1Rrc->HasUeManager(tgtRnti))
            {
                if (Ptr<NrDataRadioBearerInfo> tgtDrb =
                        GetSingleDrbInfo(sat1Rrc->GetUeManager(tgtRnti));
                    tgtDrb && tgtDrb->m_pdcp)
                {
                    tgtStatusFinal = tgtDrb->m_pdcp->GetStatus();
                }
            }
            x2SnStatusCount = static_cast<uint32_t>(tgtX2Spy.snStatusMsgs.size());
            if (!tgtX2Spy.snStatusMsgs.empty())
            {
                const auto& list = tgtX2Spy.snStatusMsgs.back().erabsSubjectToStatusTransferList;
                x2SnItemCount = static_cast<uint32_t>(list.size());
                if (!list.empty())
                {
                    x2TransferredDlSn = static_cast<uint32_t>(list[0].dlPdcpSn);
                    x2TransferredUlSn = static_cast<uint32_t>(list[0].ulPdcpSn);
                }
            }
            preHoDlRx = ueDlRx.CountByTag(kTagPreHo);
            preHoUlRx = remoteUlRx.CountByTag(kTagPreHo);
            postHoDlRx = ueDlRx.CountByTag(kTagPostHo);
            postHoUlRx = remoteUlRx.CountByTag(kTagPostHo);
            postHoDlUnique = ueDlRx.CountUniqueSeqByTag(kTagPostHo);
            postHoUlUnique = remoteUlRx.CountUniqueSeqByTag(kTagPostHo);
        }

        const uint32_t expectedDlSnAtHo = highDlSn + nPreHo;
        const uint32_t expectedUlSnAtHo = highUlSn + nPreHo;

        NS_TEST_ASSERT_MSG_EQ(drbTypeMatches,
                              true,
                              tag + "DRB must use expected AM RLC type on both UE and gNB");
        NS_TEST_ASSERT_MSG_EQ(drbReorderingEnabled,
                              true,
                              tag + "DRB NrPdcp must have EnableReordering=true");
        NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(drbSnBits),
                              static_cast<uint32_t>(snBits),
                              tag + "DRB NrPdcp SnFieldLength must match configured bit width");
        NS_TEST_ASSERT_MSG_EQ(hoEndOkCount, 1u, tag + "X2 handover must complete cleanly");
        NS_TEST_ASSERT_MSG_EQ(ueFinalCell, cell1, tag + "UE must attach to Target Sat 1");

        // Pre-HO delivery at configured SN (exposes SetStatus reordering desync for high SN).
        NS_TEST_EXPECT_MSG_EQ(preHoDlRx,
                              nPreHo,
                              tag + "All pre-HO DL packets must be delivered before handover");
        NS_TEST_EXPECT_MSG_EQ(preHoUlRx,
                              nPreHo,
                              tag + "All pre-HO UL packets must be delivered before handover");
        NS_TEST_EXPECT_MSG_EQ(srcStatusBeforeHo.txSn,
                              expectedDlSnAtHo,
                              tag + "Source gNB pre-HO DL txSn must equal expected pre-HO count");
        NS_TEST_EXPECT_MSG_EQ(ueStatusBeforeHo.txSn,
                              expectedUlSnAtHo,
                              tag + "UE pre-HO UL txSn must equal expected pre-HO count");

        // X2 SN STATUS TRANSFER must include NrRlcAm AND NrNtnRlcAm with full 18-bit SNs.
        NS_TEST_EXPECT_MSG_GT_OR_EQ(x2SnStatusCount,
                                    1u,
                                    tag + "Target gNB must receive X2 SN STATUS TRANSFER");
        NS_TEST_EXPECT_MSG_EQ(x2SnItemCount,
                              1u,
                              tag + "X2 SN STATUS TRANSFER must include AM DRB (both NrRlcAm and "
                                    "NrNtnRlcAm)");
        NS_TEST_EXPECT_MSG_EQ(x2TransferredDlSn,
                              expectedDlSnAtHo,
                              tag + "Transferred X2 dlPdcpSn must match source gNB txSn without "
                                    "truncation");
        NS_TEST_EXPECT_MSG_EQ(x2TransferredUlSn,
                              expectedUlSnAtHo,
                              tag + "Transferred X2 ulPdcpSn must match source gNB rxSn without "
                                    "truncation");

        // UE AM DRB NrPdcp must be preserved across handover (never wiped to SN=0).
        NS_TEST_EXPECT_MSG_EQ(uePdcpPtrAfterHo,
                              uePdcpPtrBeforeHo,
                              tag + "UE must preserve existing AM DRB NrPdcp entity across "
                                    "handover (TS 38.323 Sec. 5.1.2)");
        NS_TEST_EXPECT_MSG_EQ(ueStatusRightAfterHo.txSn,
                              expectedUlSnAtHo,
                              tag + "UE UL txSn must be preserved across handover");
        NS_TEST_EXPECT_MSG_EQ(ueStatusRightAfterHo.rxSn,
                              expectedDlSnAtHo,
                              tag + "UE DL rxSn must be preserved across handover");
        NS_TEST_EXPECT_MSG_EQ(tgtStatusRightAfterHo.txSn,
                              expectedDlSnAtHo,
                              tag + "Target gNB DL txSn must match transferred X2 dlPdcpSn");
        NS_TEST_EXPECT_MSG_EQ(tgtStatusRightAfterHo.rxSn,
                              expectedUlSnAtHo,
                              tag + "Target gNB UL rxSn must match transferred X2 ulPdcpSn");

        // Post-HO DL & UL delivery MUST succeed immediately (well before 5.0 s ReorderingTimer).
        NS_TEST_EXPECT_MSG_EQ(postHoDlRx,
                              nPostHo,
                              tag + "All post-HO DL packets must arrive without duplicate-drop "
                                    "blackhole or ReorderingTimer stall");
        NS_TEST_EXPECT_MSG_EQ(postHoDlUnique,
                              nPostHo,
                              tag + "All post-HO DL packets must be unique");
        NS_TEST_EXPECT_MSG_EQ(postHoUlRx,
                              nPostHo,
                              tag + "All post-HO UL packets must arrive at Target gNB without "
                                    "duplicate-drop blackhole or ReorderingTimer stall");
        NS_TEST_EXPECT_MSG_EQ(postHoUlUnique,
                              nPostHo,
                              tag + "All post-HO UL packets must be unique");
        NS_TEST_EXPECT_MSG_EQ(tgtStatusFinal.txSn,
                              expectedDlSnAtHo + nPostHo,
                              tag + "Final Target gNB DL txSn must advance continuously");
        NS_TEST_EXPECT_MSG_EQ(ueStatusFinal.rxSn,
                              expectedDlSnAtHo + nPostHo,
                              tag + "Final UE DL rxSn must advance continuously");
        NS_TEST_EXPECT_MSG_EQ(ueStatusFinal.txSn,
                              expectedUlSnAtHo + nPostHo,
                              tag + "Final UE UL txSn must advance continuously");
        NS_TEST_EXPECT_MSG_EQ(tgtStatusFinal.rxSn,
                              expectedUlSnAtHo + nPostHo,
                              tag + "Final Target gNB UL rxSn must advance continuously");
    }

    /**
     * @brief Verify UM DRBs (RLC_UM_ALWAYS) still reset PDCP SNs to 0 on handover per
     *        3GPP TS 38.323 Sec. 5.1.2 (gNB sends no SN STATUS TRANSFER for UM DRBs).
     */
    void VerifyUmDrbHandoverReset()
    {
        constexpr uint8_t kTagPre = 0x21;
        constexpr uint8_t kTagPost = 0x31;
        constexpr uint32_t kPkts = 10u;

        bool isUmDrb = false;
        uint32_t hoEndOkCount = 0;
        NrPdcp::Status ueStatusRightAfterHo{999, 999};
        uint32_t postDlRx = 0;
        uint32_t postUlRx = 0;

        {
            TaggedUdpReceiver ueDlRx;
            TaggedUdpReceiver remoteUlRx;
            TaggedUdpSender remoteDlTx;
            TaggedUdpSender ueUlTx;
            PdcpHoCleanupGuard cleanup;
            cleanup.udpReceivers.push_back(&ueDlRx);
            cleanup.udpReceivers.push_back(&remoteUlRx);
            cleanup.udpSenders.push_back(&remoteDlTx);
            cleanup.udpSenders.push_back(&ueUlTx);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            sat0Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_UM_ALWAYS));
            sat1Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_UM_ALWAYS));
            Config::SetDefault("ns3::NrPdcp::SnFieldLength", UintegerValue(12));
            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(5.0)));

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);

            constexpr uint16_t dlPort = 9211;
            constexpr uint16_t ulPort = 9212;
            ueDlRx.Install(s.ueNodes.Get(0), dlPort);
            remoteUlRx.Install(remoteHost, ulPort);
            remoteDlTx.Install(remoteHost, ueAddr, dlPort);
            ueUlTx.Install(s.ueNodes.Get(0), remoteHostAddr, ulPort);

            for (uint32_t i = 0; i < kPkts; ++i)
            {
                Simulator::Schedule(MilliSeconds(180 + i * 10),
                                    [&, i]() { remoteDlTx.Send(i, kTagPre); });
                Simulator::Schedule(MilliSeconds(180 + i * 10),
                                    [&, i]() { ueUlTx.Send(i, kTagPre); });
            }

            Simulator::Schedule(MilliSeconds(340), [&, ueRrc]() {
                Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                isUmDrb = (ueDrb && ueDrb->m_rlc && ueDrb->m_rlc->GetObject<NrRlcUm>() != nullptr);
            });

            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* count, uint64_t, uint16_t, uint16_t) { ++(*count); },
                    &hoEndOkCount));

            s.nrHelper->HandoverRequest(MilliSeconds(350),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(0),
                                        s.gnbDevs.Get(1));

            Simulator::Schedule(MilliSeconds(460), [&, ueRrc]() {
                if (Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                    ueDrb && ueDrb->m_pdcp)
                {
                    ueStatusRightAfterHo = ueDrb->m_pdcp->GetStatus();
                }
            });

            for (uint32_t i = 0; i < kPkts; ++i)
            {
                Simulator::Schedule(MilliSeconds(480 + i * 10),
                                    [&, i]() { remoteDlTx.Send(i, kTagPost); });
                Simulator::Schedule(MilliSeconds(480 + i * 10),
                                    [&, i]() { ueUlTx.Send(i, kTagPost); });
            }

            Simulator::Stop(MilliSeconds(850));
            Simulator::Run();

            postDlRx = ueDlRx.CountByTag(kTagPost);
            postUlRx = remoteUlRx.CountByTag(kTagPost);
        }

        NS_TEST_ASSERT_MSG_EQ(isUmDrb, true, "[X2-HO UM] DRB must use NrRlcUm");
        NS_TEST_ASSERT_MSG_EQ(hoEndOkCount, 1u, "[X2-HO UM] Handover must succeed");
        NS_TEST_EXPECT_MSG_EQ(ueStatusRightAfterHo.txSn,
                              0u,
                              "[X2-HO UM] UM DRB PDCP txSn must reset to 0 on HO (TS 38.323 "
                              "Sec. 5.1.2)");
        NS_TEST_EXPECT_MSG_EQ(ueStatusRightAfterHo.rxSn,
                              0u,
                              "[X2-HO UM] UM DRB PDCP rxSn must reset to 0 on HO (TS 38.323 "
                              "Sec. 5.1.2)");
        NS_TEST_EXPECT_MSG_EQ(postDlRx,
                              kPkts,
                              "[X2-HO UM] Post-HO DL packets must flow cleanly on UM DRB");
        NS_TEST_EXPECT_MSG_EQ(postUlRx,
                              kPkts,
                              "[X2-HO UM] Post-HO UL packets must flow cleanly on UM DRB");
    }

    // -------------------------------------------------------------------------
    // Part 2: Full-Stack Autonomous CHO AM DRB PDCP SN Continuity (12-bit & 18-bit)
    // -------------------------------------------------------------------------
    /**
     * @brief Run full-stack multi-satellite autonomous CondEventT1 CHO SN continuity test.
     *
     * @param useNtnRlcAm True for RLC_NTN_AM_ALWAYS + NrUeRrc::UseNtnRlcAm=true, false for
     *        RLC_AM_ALWAYS.
     * @param snBits PDCP (and NrNtnRlcAm) SN field length in bits (12 or 18).
     * @param highDlSn If > 0, advance DL SN to this value (>= mod/2) after CHO prep.
     * @param highUlSn If > 0, advance UL SN to this value (>= mod/2) after CHO prep.
     */
    void VerifyFullStackChoSnContinuity(bool useNtnRlcAm,
                                        uint8_t snBits,
                                        uint32_t highDlSn,
                                        uint32_t highUlSn)
    {
        const bool isHighSn = (highDlSn > 0 || highUlSn > 0);
        const std::string tag = std::string("[CHO ") + (useNtnRlcAm ? "NrNtnRlcAm " : "NrRlcAm ") +
                                std::to_string(snBits) + "b " +
                                (isHighSn ? "HighSN] " : "SmallSN] ");

        constexpr uint8_t kTagWarmup = 0x11;
        constexpr uint8_t kTagPreCho = 0x22;
        constexpr uint8_t kTagImmUl = 0x33;
        constexpr uint8_t kTagPostCho = 0x44;
        const uint32_t nPreCho = isHighSn ? 5u : 15u;
        const uint32_t nImmUl = 3u;
        const uint32_t nPostCho = 15u;

        bool x2DelaySet = false;
        uint32_t targetUeCountAtPrep = 0;
        uint32_t hoStartCount = 0;
        uint32_t ueHoEndOkCount = 0;
        uint32_t tgtHoEndOkCount = 0;
        uint32_t reactiveHoCmdCount = 0;
        uint16_t ueFinalCell = 0;
        uint16_t cell1 = 0;
        NrPdcp* uePdcpBeforeCho = nullptr;
        NrPdcp* uePdcpAfterCho = nullptr;
        NrPdcp::Status srcStatusBeforeCho{0, 0};
        NrPdcp::Status ueStatusFinal{0, 0};
        NrPdcp::Status tgtStatusFinal{0, 0};
        uint32_t x2SnStatusCount = 0;
        uint32_t x2SnItemCount = 0;
        uint32_t x2TransferredDlSn = 0;
        uint32_t x2TransferredUlSn = 0;
        std::vector<ObservedPdcpPduRecord> tgtDlPdcpRecords;
        uint32_t preChoDlRx = 0;
        uint32_t preChoUlRx = 0;
        uint32_t immUlRx = 0;
        uint32_t immUlUnique = 0;
        uint32_t postChoDlRx = 0;
        uint32_t postChoDlUnique = 0;
        uint32_t postChoUlRx = 0;
        uint32_t postChoUlUnique = 0;

        {
            SpyGnbRrcSapUser srcRrcSpy;
            SpyForwardingX2SapUser tgtX2Spy;
            SpyForwardingRlcSapProvider tgtDlRlcSpy;
            TaggedUdpReceiver ueDlRx;
            TaggedUdpReceiver remoteUlRx;
            TaggedUdpSender remoteDlTx;
            TaggedUdpSender ueUlTx;
            PdcpHoCleanupGuard cleanup;
            cleanup.gnbRrcSpies.push_back(&srcRrcSpy);
            cleanup.x2Spies.push_back(&tgtX2Spy);
            cleanup.rlcSpies.push_back(&tgtDlRlcSpy);
            cleanup.udpReceivers.push_back(&ueDlRx);
            cleanup.udpReceivers.push_back(&remoteUlRx);
            cleanup.udpSenders.push_back(&remoteDlTx);
            cleanup.udpSenders.push_back(&ueUlTx);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");
            const uint16_t cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            // Configure 25 ms one-way X2 ISL delay (50 ms RTT) so immediate post-CHO UL packets
            // reach Target Sat 1 before X2 SN STATUS TRANSFER returns from Source Sat 0.
            x2DelaySet = SetX2ChannelDelay(s.satNodes.Get(0), s.satNodes.Get(1), MilliSeconds(25));

            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            const auto rlcMapping =
                useNtnRlcAm ? NrGnbRrc::RLC_NTN_AM_ALWAYS : NrGnbRrc::RLC_AM_ALWAYS;
            sat0Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(rlcMapping));
            sat1Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(rlcMapping));
            ueRrc->SetAttribute("UseNtnRlcAm", BooleanValue(useNtnRlcAm));

            Config::SetDefault("ns3::NrPdcp::SnFieldLength", UintegerValue(snBits));
            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(5.0)));
            if (useNtnRlcAm)
            {
                Config::SetDefault("ns3::NrNtnRlcAm::SnFieldLength", UintegerValue(snBits));
            }

            srcRrcSpy.Attach(sat0Rrc);
            tgtX2Spy.Attach(s.satNodes.Get(1)->GetObject<NrEpcX2>(), sat1Rrc);

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);

            constexpr uint16_t dlPort = 9301;
            constexpr uint16_t ulPort = 9302;
            ueDlRx.Install(s.ueNodes.Get(0), dlPort);
            remoteUlRx.Install(remoteHost, ulPort);
            remoteDlTx.Install(remoteHost, ueAddr, dlPort);
            ueUlTx.Install(s.ueNodes.Get(0), remoteHostAddr, ulPort);

            // Configure CondEventT1: t1Threshold = 600 ms, T1Duration = 150 ms -> [600, 750] ms.
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttributeFailSafe("T1Duration", TimeValue(MilliSeconds(150)));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(800);
            s.srcChoAlg->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neighCtx;
            neighCtx.cellId = cell1;
            neighCtx.satMob = s.satMobs[1];
            neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
            neighCtx.tServiceStop = Seconds(5.0);
            s.srcChoAlg->RegisterNeighborCell(neighCtx);

            // Trigger CHO preparation at t = 180 ms (completes by ~240 ms with 25 ms ISL delay).
            Simulator::Schedule(MilliSeconds(180), [alg = s.srcChoAlg]() { alg->EvaluateAllUes(); });

            // At t = 280 ms: verify Target Sat 1 holds prepared HANDOVER_JOINING context at SN=0,
            // attach Target DL RLC SAP spy, and sever source Uu RRC Reconfigs.
            Simulator::Schedule(MilliSeconds(280), [&, sat1Rrc]() {
                targetUeCountAtPrep = static_cast<uint32_t>(sat1Rrc->GetUeMap().size());
                if (!sat1Rrc->GetUeMap().empty())
                {
                    Ptr<NrUeManager> tgtMgr = sat1Rrc->GetUeMap().begin()->second;
                    Ptr<NrDataRadioBearerInfo> tgtDrb = GetSingleDrbInfo(tgtMgr);
                    if (tgtDrb && tgtDrb->m_pdcp && tgtDrb->m_rlc)
                    {
                        tgtDlRlcSpy.Attach(tgtDrb->m_pdcp, tgtDrb->m_rlc->GetNrRlcSapProvider());
                    }
                }
                srcRrcSpy.dropAllReconfigs = true;
            });

            // Exchange pre-CHO DL & UL traffic AFTER CHO preparation completes (Target stays at 0).
            if (isHighSn)
            {
                for (uint32_t i = 0; i < 3; ++i)
                {
                    Simulator::Schedule(MilliSeconds(290 + i * 10),
                                        [&, i]() { remoteDlTx.Send(i, kTagWarmup); });
                    Simulator::Schedule(MilliSeconds(290 + i * 10),
                                        [&, i]() { ueUlTx.Send(i, kTagWarmup); });
                }
                Simulator::Schedule(MilliSeconds(360), [&, sat0Rrc, ueRrc]() {
                    const uint16_t srcRnti = ueRrc->GetRnti();
                    Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                    Ptr<NrDataRadioBearerInfo> gnbDrb =
                        sat0Rrc->HasUeManager(srcRnti)
                            ? GetSingleDrbInfo(sat0Rrc->GetUeManager(srcRnti))
                            : nullptr;
                    if (ueDrb && ueDrb->m_pdcp && gnbDrb && gnbDrb->m_pdcp)
                    {
                        gnbDrb->m_pdcp->SetStatus(NrPdcp::Status{highDlSn, highUlSn});
                        ueDrb->m_pdcp->SetStatus(NrPdcp::Status{highUlSn, highDlSn});
                    }
                });
                for (uint32_t i = 0; i < nPreCho; ++i)
                {
                    Simulator::Schedule(MilliSeconds(380 + i * 10),
                                        [&, i]() { remoteDlTx.Send(i, kTagPreCho); });
                    Simulator::Schedule(MilliSeconds(380 + i * 10),
                                        [&, i]() { ueUlTx.Send(i, kTagPreCho); });
                }
            }
            else
            {
                for (uint32_t i = 0; i < nPreCho; ++i)
                {
                    Simulator::Schedule(MilliSeconds(300 + i * 10),
                                        [&, i]() { remoteDlTx.Send(i, kTagPreCho); });
                    Simulator::Schedule(MilliSeconds(300 + i * 10),
                                        [&, i]() { ueUlTx.Send(i, kTagPreCho); });
                }
            }

            // Snapshot Source gNB and UE DRB PDCP state right before t1Threshold = 600 ms.
            Simulator::Schedule(MilliSeconds(590), [&, sat0Rrc, ueRrc]() {
                const uint16_t srcRnti = ueRrc->GetRnti();
                if (Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                    ueDrb && ueDrb->m_pdcp)
                {
                    uePdcpBeforeCho = PeekPointer(ueDrb->m_pdcp);
                }
                if (sat0Rrc->HasUeManager(srcRnti))
                {
                    if (Ptr<NrDataRadioBearerInfo> gnbDrb =
                            GetSingleDrbInfo(sat0Rrc->GetUeManager(srcRnti));
                        gnbDrb && gnbDrb->m_pdcp)
                    {
                        srcStatusBeforeCho = gnbDrb->m_pdcp->GetStatus();
                    }
                }
            });

            ueRrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));

            struct UeHoEndCtx
            {
                uint32_t* count;
                TaggedUdpSender* ulTx;
                uint32_t nImm;
                uint8_t tagImm;
            };
            UeHoEndCtx ueHoEndCtx{&ueHoEndOkCount, &ueUlTx, nImmUl, kTagImmUl};
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](UeHoEndCtx* ctx, uint64_t, uint16_t, uint16_t) {
                        ++(*(ctx->count));
                        // Send immediate post-CHO UL packets right after RACH completes, while
                        // X2 SN STATUS TRANSFER is still traversing the 25 ms ISL.
                        for (uint32_t i = 0; i < ctx->nImm; ++i)
                        {
                            Simulator::Schedule(MilliSeconds(1 + i * 2),
                                                [ulTx = ctx->ulTx, i, tagImm = ctx->tagImm]() {
                                                    ulTx->Send(i, tagImm);
                                                });
                        }
                    },
                    &ueHoEndCtx));

            struct TgtHoEndCtx
            {
                uint32_t* count;
                TaggedUdpSender* dlTx;
                TaggedUdpSender* ulTx;
                uint32_t nPost;
                uint8_t tagPost;
            };
            TgtHoEndCtx tgtHoEndCtx{&tgtHoEndOkCount, &remoteDlTx, &ueUlTx, nPostCho, kTagPostCho};
            sat1Rrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](TgtHoEndCtx* ctx, uint64_t, uint16_t, uint16_t) {
                        ++(*(ctx->count));
                        // Start post-CHO DL & UL bursts immediately upon Target gNB HO completion.
                        for (uint32_t i = 0; i < ctx->nPost; ++i)
                        {
                            Simulator::Schedule(MilliSeconds(i * 10),
                                                [dlTx = ctx->dlTx,
                                                 ulTx = ctx->ulTx,
                                                 i,
                                                 tagPost = ctx->tagPost]() {
                                                    dlTx->Send(i, tagPost);
                                                    ulTx->Send(i, tagPost);
                                                });
                        }
                    },
                    &tgtHoEndCtx));

            Simulator::Stop(MilliSeconds(1250));
            Simulator::Run();

            reactiveHoCmdCount = srcRrcSpy.reactiveHoCmdCount;
            ueFinalCell = ueRrc->GetCellId();
            if (Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc); ueDrb && ueDrb->m_pdcp)
            {
                uePdcpAfterCho = PeekPointer(ueDrb->m_pdcp);
                ueStatusFinal = ueDrb->m_pdcp->GetStatus();
            }
            const uint16_t tgtRnti = ueRrc->GetRnti();
            if (sat1Rrc->HasUeManager(tgtRnti))
            {
                if (Ptr<NrDataRadioBearerInfo> tgtDrb =
                        GetSingleDrbInfo(sat1Rrc->GetUeManager(tgtRnti));
                    tgtDrb && tgtDrb->m_pdcp)
                {
                    tgtStatusFinal = tgtDrb->m_pdcp->GetStatus();
                }
            }
            x2SnStatusCount = static_cast<uint32_t>(tgtX2Spy.snStatusMsgs.size());
            if (!tgtX2Spy.snStatusMsgs.empty())
            {
                const auto& list = tgtX2Spy.snStatusMsgs.back().erabsSubjectToStatusTransferList;
                x2SnItemCount = static_cast<uint32_t>(list.size());
                if (!list.empty())
                {
                    x2TransferredDlSn = static_cast<uint32_t>(list[0].dlPdcpSn);
                    x2TransferredUlSn = static_cast<uint32_t>(list[0].ulPdcpSn);
                }
            }
            tgtDlPdcpRecords = tgtDlRlcSpy.records;
            preChoDlRx = ueDlRx.CountByTag(kTagPreCho);
            preChoUlRx = remoteUlRx.CountByTag(kTagPreCho);
            immUlRx = remoteUlRx.CountByTag(kTagImmUl);
            immUlUnique = remoteUlRx.CountUniqueSeqByTag(kTagImmUl);
            postChoDlRx = ueDlRx.CountByTag(kTagPostCho);
            postChoDlUnique = ueDlRx.CountUniqueSeqByTag(kTagPostCho);
            postChoUlRx = remoteUlRx.CountByTag(kTagPostCho);
            postChoUlUnique = remoteUlRx.CountUniqueSeqByTag(kTagPostCho);
        }

        const uint32_t expectedDlSnAtCho = highDlSn + nPreCho;
        const uint32_t expectedUlSnAtCho = highUlSn + nPreCho;

        NS_TEST_ASSERT_MSG_EQ(x2DelaySet, true, tag + "X2 ISL channel delay must be configured");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(targetUeCountAtPrep,
                                    1u,
                                    tag + "Target Sat 1 must be pre-prepared before pre-CHO traffic");
        NS_TEST_ASSERT_MSG_EQ(hoStartCount, 1u, tag + "UE must autonomously execute CHO");
        NS_TEST_ASSERT_MSG_EQ(ueHoEndOkCount, 1u, tag + "UE CHO must complete");
        NS_TEST_ASSERT_MSG_EQ(tgtHoEndOkCount, 1u, tag + "Target gNB CHO must complete");
        NS_TEST_ASSERT_MSG_EQ(reactiveHoCmdCount,
                              0u,
                              tag + "Source gNB must not send reactive HO command for CHO");
        NS_TEST_ASSERT_MSG_EQ(ueFinalCell, cell1, tag + "UE must move to Target Sat 1");

        NS_TEST_EXPECT_MSG_EQ(preChoDlRx,
                              nPreCho,
                              tag + "All pre-CHO DL packets must arrive before CHO execution");
        NS_TEST_EXPECT_MSG_EQ(preChoUlRx,
                              nPreCho,
                              tag + "All pre-CHO UL packets must arrive before CHO execution");
        NS_TEST_EXPECT_MSG_EQ(srcStatusBeforeCho.txSn,
                              expectedDlSnAtCho,
                              tag + "Source gNB pre-CHO DL txSn must reflect pre-CHO traffic");
        NS_TEST_EXPECT_MSG_EQ(srcStatusBeforeCho.rxSn,
                              expectedUlSnAtCho,
                              tag + "Source gNB pre-CHO UL rxSn must reflect pre-CHO traffic");

        // X2 SN STATUS TRANSFER must synchronize Target gNB AM DRB PDCP SNs on CHO completion.
        NS_TEST_EXPECT_MSG_GT_OR_EQ(x2SnStatusCount,
                                    1u,
                                    tag + "CHO execution must trigger X2 SN STATUS TRANSFER to "
                                          "Target gNB (TS 38.300 Sec. 9.2.3.4)");
        NS_TEST_EXPECT_MSG_EQ(x2SnItemCount,
                              1u,
                              tag + "CHO X2 SN STATUS TRANSFER must include AM DRB");
        NS_TEST_EXPECT_MSG_EQ(x2TransferredDlSn,
                              expectedDlSnAtCho,
                              tag + "CHO X2 dlPdcpSn must match source gNB pre-CHO txSn");
        NS_TEST_EXPECT_MSG_EQ(x2TransferredUlSn,
                              expectedUlSnAtCho,
                              tag + "CHO X2 ulPdcpSn must match source gNB pre-CHO rxSn");

        // Target gNB must NEVER transmit DL PDUs starting from SN=0 before SN sync completes.
        NS_TEST_EXPECT_MSG_GT_OR_EQ(tgtDlPdcpRecords.size(),
                                    nPostCho,
                                    tag + "Target gNB must transmit all post-CHO DL PDCP PDUs");
        if (!tgtDlPdcpRecords.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(tgtDlPdcpRecords.front().sn,
                                  expectedDlSnAtCho,
                                  tag + "First Target gNB post-CHO DL PDCP PDU must start at "
                                        "transferred pre-CHO SN, never SN=0");
        }
        uint32_t staleZeroStartDlCount = 0;
        for (const auto& rec : tgtDlPdcpRecords)
        {
            if (rec.sn < expectedDlSnAtCho)
            {
                ++staleZeroStartDlCount;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(staleZeroStartDlCount,
                              0u,
                              tag + "Target gNB must transmit zero DL PDCP PDUs from SN=0 before "
                                    "SN STATUS TRANSFER synchronization");

        // UE AM DRB NrPdcp must be preserved across CHO.
        NS_TEST_EXPECT_MSG_EQ(uePdcpAfterCho,
                              uePdcpBeforeCho,
                              tag + "UE must preserve AM DRB NrPdcp across autonomous CHO");

        // Post-CHO DL and immediate/post-CHO UL must all be delivered well before ReorderingTimer.
        NS_TEST_EXPECT_MSG_EQ(postChoDlRx,
                              nPostCho,
                              tag + "All post-CHO DL packets must arrive without duplicate drop "
                                    "or ReorderingTimer stall");
        NS_TEST_EXPECT_MSG_EQ(postChoDlUnique,
                              nPostCho,
                              tag + "All post-CHO DL packets must be unique");
        NS_TEST_EXPECT_MSG_EQ(immUlRx,
                              nImmUl,
                              tag + "Immediate post-CHO UL packets sent during ISL sync window "
                                    "must not be discarded by Target gNB");
        NS_TEST_EXPECT_MSG_EQ(immUlUnique,
                              nImmUl,
                              tag + "Immediate post-CHO UL packets must be unique");
        NS_TEST_EXPECT_MSG_EQ(postChoUlRx,
                              nPostCho,
                              tag + "All post-CHO UL packets must arrive at RemoteHost without "
                                    "duplicate drop or ReorderingTimer stall");
        NS_TEST_EXPECT_MSG_EQ(postChoUlUnique,
                              nPostCho,
                              tag + "All post-CHO UL packets must be unique");

        const uint32_t totalPostUl = nImmUl + nPostCho;
        NS_TEST_EXPECT_MSG_EQ(tgtStatusFinal.txSn,
                              expectedDlSnAtCho + nPostCho,
                              tag + "Final Target gNB DL txSn must continue monotonically");
        NS_TEST_EXPECT_MSG_EQ(ueStatusFinal.rxSn,
                              expectedDlSnAtCho + nPostCho,
                              tag + "Final UE DL rxSn must continue monotonically");
        NS_TEST_EXPECT_MSG_EQ(ueStatusFinal.txSn,
                              expectedUlSnAtCho + totalPostUl,
                              tag + "Final UE UL txSn must continue monotonically");
        NS_TEST_EXPECT_MSG_EQ(tgtStatusFinal.rxSn,
                              expectedUlSnAtCho + totalPostUl,
                              tag + "Final Target gNB UL rxSn must continue monotonically");
    }

    // -------------------------------------------------------------------------
    // Part 3: Suspend/Buffer UL SDU Submission During CONNECTED_HANDOVER RA Window
    // -------------------------------------------------------------------------
    /**
     * @brief Run full-stack non-RACH-less X2 handover UL suspension verification.
     *
     * @param useNtnRlcAm True for RLC_NTN_AM_ALWAYS + NrUeRrc::UseNtnRlcAm=true (18-bit),
     *        false for RLC_AM_ALWAYS (12-bit).
     * @param snBits PDCP SN field length in bits (12 or 18).
     */
    void VerifyUlSuspendDuringHandoverRa(bool useNtnRlcAm, uint8_t snBits)
    {
        const std::string tag = std::string("[UL-Suspend ") +
                                (useNtnRlcAm ? "NrNtnRlcAm 18b] " : "NrRlcAm 12b] ");
        const uint32_t snMod = (snBits >= 18) ? 262144u : 4096u;

        constexpr uint8_t kTagConfirmed = 0x51;
        constexpr uint8_t kTagUnconfirmed = 0x52;
        constexpr uint8_t kTagInHo = 0x53;
        constexpr uint8_t kTagPostHo = 0x54;
        constexpr uint32_t kNumConfirmed = 10u;
        constexpr uint32_t kNumUnconfirmed = 5u;
        constexpr uint32_t kNumInHo = 5u;
        constexpr uint32_t kNumPostHo = 5u;
        constexpr uint32_t kTotalUl = kNumConfirmed + kNumUnconfirmed + kNumInHo + kNumPostHo;

        bool hoStarted = false;
        bool hoRaCompleted = false;
        bool beforeRaCompleteFlag = false;
        Time hoStartTime = Seconds(0);
        Time hoRaEndTime = Seconds(0);
        uint32_t inHoSentCount = 0;
        uint32_t remoteRxAtHoStart = 0;
        uint32_t ueTxSnAtHoStart = 0;
        uint32_t srcRxSnAtHoStart = 0;
        uint32_t uePdcpTxTraceBeforeRa = 0;
        std::vector<ObservedPdcpPduRecord> targetRlcSubmissions;
        std::vector<TaggedPacketRecord> remoteUlRecords;

        {
            SpyForwardingRlcSapProvider targetRlcSpy;
            TaggedUdpReceiver remoteUlRx;
            TaggedUdpSender ueUlTx;
            PdcpHoCleanupGuard cleanup;
            cleanup.rlcSpies.push_back(&targetRlcSpy);
            cleanup.udpReceivers.push_back(&remoteUlRx);
            cleanup.udpSenders.push_back(&ueUlTx);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            const auto rlcMapping =
                useNtnRlcAm ? NrGnbRrc::RLC_NTN_AM_ALWAYS : NrGnbRrc::RLC_AM_ALWAYS;
            sat0Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(rlcMapping));
            sat1Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(rlcMapping));
            ueRrc->SetAttribute("UseNtnRlcAm", BooleanValue(useNtnRlcAm));
            ueRrc->SetAttribute("EnableRachLessHandover", BooleanValue(false));

            Config::SetDefault("ns3::NrPdcp::SnFieldLength", UintegerValue(snBits));
            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(5.0)));
            if (useNtnRlcAm)
            {
                Config::SetDefault("ns3::NrNtnRlcAm::SnFieldLength", UintegerValue(snBits));
            }

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);

            constexpr uint16_t ulPort = 9402;
            remoteUlRx.Install(remoteHost, ulPort);
            ueUlTx.Install(s.ueNodes.Get(0), remoteHostAddr, ulPort);

            // Phase 1: Send 10 confirmed pre-HO UL packets (seq 0..9) at t = 180..225 ms.
            for (uint32_t i = 0; i < kNumConfirmed; ++i)
            {
                Simulator::Schedule(MilliSeconds(180 + i * 5),
                                    [&, i]() { ueUlTx.Send(i, kTagConfirmed); });
            }

            // Phase 2: After a 120 ms idle gap, send 5 pre-HO unconfirmed UL packets (seq 10..14)
            // 0.2..1.0 ms before HO triggers at t = 350 ms so they get PDCP SNs 10..14 and stay
            // trapped unconfirmed inside the old source RLC when handover starts.
            for (uint32_t i = 0; i < kNumUnconfirmed; ++i)
            {
                Simulator::Schedule(MicroSeconds(349000 + i * 200), [&, i]() {
                    ueUlTx.Send(kNumConfirmed + i, kTagUnconfirmed);
                });
            }

            // Snapshot exact pre-HO unconfirmed state right before HO at t = 349.95 ms.
            Simulator::Schedule(MicroSeconds(349950), [&, sat0Rrc, ueRrc]() {
                remoteRxAtHoStart = static_cast<uint32_t>(remoteUlRx.GetRecords().size());
                if (Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                    ueDrb && ueDrb->m_pdcp)
                {
                    ueTxSnAtHoStart = ueDrb->m_pdcp->GetStatus().txSn;
                }
                const uint16_t srcRnti = ueRrc->GetRnti();
                if (sat0Rrc->HasUeManager(srcRnti))
                {
                    if (Ptr<NrDataRadioBearerInfo> gnbDrb =
                            GetSingleDrbInfo(sat0Rrc->GetUeManager(srcRnti));
                        gnbDrb && gnbDrb->m_pdcp)
                    {
                        srcRxSnAtHoStart = gnbDrb->m_pdcp->GetStatus().rxSn;
                    }
                }
            });

            // Observe CONNECTED_HANDOVER entry: attach spy to new target RLC via ScheduleNow
            // (after ApplyMobilityControlInfoReconfiguration finishes) and inject 5 continuous
            // UL packets strictly inside the CONNECTED_HANDOVER RA window.
            struct HoStateCtx
            {
                bool* hoStarted;
                bool* hoRaCompleted;
                bool* beforeRaFlag;
                Time* hoStartTime;
                uint32_t* inHoSentCount;
                uint32_t* txTraceBeforeRa;
                Ptr<NrUeRrc> ueRrc;
                SpyForwardingRlcSapProvider* targetRlcSpy;
                TaggedUdpSender* ueUlTx;
            };
            HoStateCtx hoStateCtx{&hoStarted,
                                  &hoRaCompleted,
                                  &beforeRaCompleteFlag,
                                  &hoStartTime,
                                  &inHoSentCount,
                                  &uePdcpTxTraceBeforeRa,
                                  ueRrc,
                                  &targetRlcSpy,
                                  &ueUlTx};

            ueRrc->TraceConnectWithoutContext(
                "StateTransition",
                MakeBoundCallback(
                    +[](HoStateCtx* ctx,
                        uint64_t,
                        uint16_t,
                        uint16_t,
                        NrUeRrc::State,
                        NrUeRrc::State newState) {
                        if (newState == NrUeRrc::CONNECTED_HANDOVER && !*(ctx->hoStarted))
                        {
                            *(ctx->hoStarted) = true;
                            *(ctx->beforeRaFlag) = true;
                            *(ctx->hoStartTime) = Simulator::Now();

                            Simulator::ScheduleNow([ctx]() {
                                Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ctx->ueRrc);
                                if (ueDrb && ueDrb->m_pdcp && ueDrb->m_rlc)
                                {
                                    ctx->targetRlcSpy->Attach(
                                        ueDrb->m_pdcp,
                                        ueDrb->m_rlc->GetNrRlcSapProvider(),
                                        false,
                                        ctx->beforeRaFlag);
                                    ueDrb->m_pdcp->TraceConnectWithoutContext(
                                        "TxPDU",
                                        MakeBoundCallback(
                                            +[](std::pair<const bool*, uint32_t*> p,
                                                uint16_t,
                                                uint8_t,
                                                uint32_t) {
                                                if (*(p.first))
                                                {
                                                    ++(*(p.second));
                                                }
                                            },
                                            std::make_pair(
                                                static_cast<const bool*>(ctx->beforeRaFlag),
                                                ctx->txTraceBeforeRa)));
                                }
                            });

                            // Inject 5 continuous UL packets inside the RA window (+0.4..+2.0 ms).
                            for (uint32_t i = 0; i < kNumInHo; ++i)
                            {
                                Simulator::Schedule(MicroSeconds(400 + i * 400), [ctx, i]() {
                                    if (*(ctx->hoStarted) && !*(ctx->hoRaCompleted))
                                    {
                                        ++(*(ctx->inHoSentCount));
                                        ctx->ueUlTx->Send(kNumConfirmed + kNumUnconfirmed + i,
                                                          kTagInHo);
                                    }
                                });
                            }
                        }
                    },
                    &hoStateCtx));

            // Observe RA completion (fires at the top of DoNotifyRandomAccessSuccessful(), before
            // ReestablishAmDrb() runs), then schedule 5 post-HO UL packets.
            struct HoRaCtx
            {
                bool* hoStarted;
                bool* hoRaCompleted;
                bool* beforeRaFlag;
                Time* hoRaEndTime;
                TaggedUdpSender* ueUlTx;
            };
            HoRaCtx hoRaCtx{&hoStarted, &hoRaCompleted, &beforeRaCompleteFlag, &hoRaEndTime, &ueUlTx};
            ueRrc->TraceConnectWithoutContext(
                "RandomAccessSuccessful",
                MakeBoundCallback(
                    +[](HoRaCtx* ctx, uint64_t, uint16_t, uint16_t) {
                        if (*(ctx->hoStarted) && !*(ctx->hoRaCompleted))
                        {
                            *(ctx->hoRaCompleted) = true;
                            *(ctx->beforeRaFlag) = false;
                            *(ctx->hoRaEndTime) = Simulator::Now();
                            for (uint32_t i = 0; i < kNumPostHo; ++i)
                            {
                                Simulator::Schedule(MilliSeconds(30 + i * 5), [ctx, i]() {
                                    ctx->ueUlTx->Send(kNumConfirmed + kNumUnconfirmed + kNumInHo +
                                                          i,
                                                      kTagPostHo);
                                });
                            }
                        }
                    },
                    &hoRaCtx));

            s.nrHelper->HandoverRequest(MilliSeconds(350),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(0),
                                        s.gnbDevs.Get(1));

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            targetRlcSubmissions = targetRlcSpy.records;
            remoteUlRecords = remoteUlRx.GetRecords();
        }

        NS_TEST_ASSERT_MSG_EQ(hoStarted, true, tag + "UE must enter CONNECTED_HANDOVER");
        NS_TEST_ASSERT_MSG_EQ(hoRaCompleted, true, tag + "Non-RACH-less handover RA must complete");
        NS_TEST_ASSERT_MSG_GT(hoRaEndTime,
                              hoStartTime,
                              tag + "Non-RACH-less handover must have a strictly positive RA "
                                    "window");
        NS_TEST_ASSERT_MSG_EQ(remoteRxAtHoStart,
                              kNumConfirmed,
                              tag + "Only the 10 pre-HO confirmed UL packets may reach RemoteHost "
                                    "before handover starts");
        NS_TEST_ASSERT_MSG_EQ(ueTxSnAtHoStart,
                              kNumConfirmed + kNumUnconfirmed,
                              tag + "UE PDCP must have assigned SNs 10..14 to the 5 pre-HO "
                                    "unconfirmed UL SDUs before handover");
        NS_TEST_ASSERT_MSG_EQ(srcRxSnAtHoStart,
                              kNumConfirmed,
                              tag + "Source gNB ulPdcpSn must be 10 (confirming 10..14 are "
                                    "unconfirmed)");
        NS_TEST_ASSERT_MSG_EQ(inHoSentCount,
                              kNumInHo,
                              tag + "All 5 in-handover UL packets must be injected strictly inside "
                                    "the CONNECTED_HANDOVER RA window");

        // 1. Zero premature PDCP PDU submissions to target RLC during CONNECTED_HANDOVER.
        uint32_t submittedBeforeRa = 0;
        for (const auto& rec : targetRlcSubmissions)
        {
            if (rec.flagAtTx)
            {
                ++submittedBeforeRa;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(submittedBeforeRa,
                              0u,
                              tag + "NrUeRrc::DoSendData() must suspend/buffer UL SDUs during "
                                    "CONNECTED_HANDOVER and never push them into target RLC before "
                                    "RA completion");
        NS_TEST_EXPECT_MSG_EQ(uePdcpTxTraceBeforeRa,
                              0u,
                              tag + "UE DRB NrPdcp TxPDU must not fire during CONNECTED_HANDOVER "
                                    "before RA completion");

        // 2. Target RLC must receive PDCP PDUs in strictly ascending SN order with zero duplicates,
        //    with all pre-HO unconfirmed SNs (10..14) preceding all in-handover SNs (15..19).
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            targetRlcSubmissions.size(),
            kNumUnconfirmed + kNumInHo + kNumPostHo,
            tag + "Target RLC must receive pre-HO unconfirmed + in-HO + post-HO PDCP PDUs");

        std::map<uint32_t, uint32_t> snSubmissionCount;
        std::map<uint32_t, std::size_t> snFirstIndex;
        uint32_t outOfOrderSteps = 0;
        for (std::size_t i = 0; i < targetRlcSubmissions.size(); ++i)
        {
            const uint32_t sn = targetRlcSubmissions[i].sn;
            ++snSubmissionCount[sn];
            if (snFirstIndex.find(sn) == snFirstIndex.end())
            {
                snFirstIndex[sn] = i;
            }
            if (i > 0)
            {
                const uint32_t prevSn = targetRlcSubmissions[i - 1].sn;
                const uint32_t step = (sn + snMod - prevSn) % snMod;
                if (step == 0 || step >= snMod / 2u)
                {
                    ++outOfOrderSteps;
                }
            }
        }
        NS_TEST_EXPECT_MSG_EQ(outOfOrderSteps,
                              0u,
                              tag + "All PDCP PDUs submitted to target RLC after RA must be in "
                                    "strictly ascending SN order");

        uint32_t duplicateTargetSubmissions = 0;
        for (const auto& [sn, cnt] : snSubmissionCount)
        {
            if (cnt > 1u)
            {
                ++duplicateTargetSubmissions;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(duplicateTargetSubmissions,
                              0u,
                              tag + "Zero PDCP SNs (especially in-handover buffered SDUs) may be "
                                    "submitted twice to target RLC");

        // Verify all 5 pre-HO unconfirmed SNs (10..14) and all 5 in-HO SNs (15..19) were
        // submitted exactly once, with every unconfirmed SN ahead of every in-HO SN.
        std::size_t maxUnconfIdx = 0;
        bool allUnconfPresent = true;
        for (uint32_t sn = kNumConfirmed; sn < kNumConfirmed + kNumUnconfirmed; ++sn)
        {
            if (snSubmissionCount[sn] != 1u)
            {
                allUnconfPresent = false;
            }
            else
            {
                maxUnconfIdx = std::max(maxUnconfIdx, snFirstIndex[sn]);
            }
        }
        std::size_t minInHoIdx = std::numeric_limits<std::size_t>::max();
        bool allInHoSubmittedOnce = true;
        for (uint32_t sn = kNumConfirmed + kNumUnconfirmed;
             sn < kNumConfirmed + kNumUnconfirmed + kNumInHo;
             ++sn)
        {
            if (snSubmissionCount[sn] != 1u)
            {
                allInHoSubmittedOnce = false;
            }
            else
            {
                minInHoIdx = std::min(minInHoIdx, snFirstIndex[sn]);
            }
        }
        NS_TEST_EXPECT_MSG_EQ(allUnconfPresent,
                              true,
                              tag + "All 5 pre-HO unconfirmed AM SDUs (SN 10..14) must be "
                                    "retransmitted to target RLC after RA");
        NS_TEST_EXPECT_MSG_EQ(allInHoSubmittedOnce,
                              true,
                              tag + "All 5 in-handover UL SDUs (SN 15..19) must be submitted "
                                    "exactly once to target RLC");
        if (allUnconfPresent && allInHoSubmittedOnce)
        {
            NS_TEST_EXPECT_MSG_LT(maxUnconfIdx,
                                  minInHoIdx,
                                  tag + "Pre-HO unconfirmed SDUs (10..14) must be submitted to "
                                        "target RLC ahead of in-handover buffered SDUs (15..19)");
        }

        // 3. End-to-end lossless and duplicate-free delivery of all 25 UL packets at RemoteHost.
        std::map<uint32_t, uint32_t> remoteSeqCounts;
        for (const auto& rec : remoteUlRecords)
        {
            ++remoteSeqCounts[rec.seq];
        }
        NS_TEST_EXPECT_MSG_EQ(remoteUlRecords.size(),
                              kTotalUl,
                              tag + "RemoteHost must receive all 25 UL packets (10 confirmed + "
                                    "5 unconfirmed retx + 5 in-HO + 5 post-HO) with zero loss and "
                                    "zero duplicates");
        uint32_t missingOrDupSeqs = 0;
        for (uint32_t seq = 0; seq < kTotalUl; ++seq)
        {
            if (remoteSeqCounts[seq] != 1u)
            {
                ++missingOrDupSeqs;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(missingOrDupSeqs,
                              0u,
                              tag + "Every UL packet seq 0..24 must arrive at RemoteHost exactly "
                                    "once");
    }

    // -------------------------------------------------------------------------
    // Part 4: Guard NrPdcp::m_amUnconfirmedTxSdus Against Cross-HFN Wraparound
    // -------------------------------------------------------------------------

    /**
     * @brief Helper to build an AM DRB setup/handover RadioResourceConfigDedicated for DRB 3.
     *
     * @param includeSrb1 Whether to include SRB1 in srbToAddModList.
     * @return Populated RadioResourceConfigDedicated.
     */
    static NrRrcSap::RadioResourceConfigDedicated BuildAmDrbConfig(bool includeSrb1)
    {
        NrRrcSap::RadioResourceConfigDedicated rrcd{};
        rrcd.havePhysicalConfigDedicated = false;
        if (includeSrb1)
        {
            NrRrcSap::SrbToAddMod srb1{};
            srb1.srbIdentity = 1;
            srb1.logicalChannelConfig.priority = 1;
            srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
            srb1.logicalChannelConfig.prioritizedBitRateKbps = 100;
            srb1.logicalChannelConfig.bucketSizeDurationMs = 100;
            srb1.logicalChannelConfig.logicalChannelGroup = 0;
            rrcd.srbToAddModList.push_back(srb1);
        }
        NrRrcSap::DrbToAddMod drb{};
        drb.qosFlowIdentity = 1;
        drb.drbIdentity = 3;
        drb.logicalChannelIdentity = 3;
        drb.rlcConfig.choice = NrRrcSap::RlcConfig::AM;
        drb.logicalChannelConfig.priority = 5;
        drb.logicalChannelConfig.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
        drb.logicalChannelConfig.prioritizedBitRateKbps = 0;
        drb.logicalChannelConfig.bucketSizeDurationMs = 1000;
        drb.logicalChannelConfig.logicalChannelGroup = 1;
        rrcd.drbToAddModList.push_back(drb);
        return rrcd;
    }

    /**
     * @brief Schedule mock-attached NrUeRrc transition to CONNECTED_NORMALLY with AM DRB 3.
     *
     * MemberNrUeRrcSapProvider dispatches via Simulator::ScheduleNow(), so each RRC step is
     * scheduled on its own millisecond boundary (t = 1..4 ms, connected with DRB 3 by t = 5 ms).
     *
     * @param rrc NrUeRrc instance already wired to mocks.
     */
    static void ScheduleMockUeRrcAttachWithAmDrb(Ptr<NrUeRrc> rrc)
    {
        Simulator::Schedule(MilliSeconds(1), [rrc]() {
            rrc->GetAsSapProvider()->ForceCampedOnGnb(1, 100);
            rrc->GetAsSapProvider()->Connect();

            NrRrcSap::MasterInformationBlock mib{};
            mib.dlBandwidth = 25;
            mib.numerology = 0;
            rrc->GetNrUeCphySapUser(0)->RecvMasterInformationBlock(1, 100, mib);

            NrRrcSap::SystemInformation si{};
            si.haveSib2 = true;
            si.sib2.freqInfo.ulCarrierFreq = 100;
            si.sib2.freqInfo.ulBandwidth = 25;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.preambleInfo.numberOfRaPreambles =
                52;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.preambleTransMax =
                10;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
                .raResponseWindowSize = 10;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.txFailParam.connEstFailCount = 2;
            si.sib2.radioResourceConfigCommon.pdschConfigCommon.referenceSignalPower = 0;
            rrc->GetNrUeRrcSapProvider()->RecvSystemInformation(si);
        });

        Simulator::Schedule(MilliSeconds(2), [rrc]() {
            rrc->GetNrUeCmacSapUser(0)->SetTemporaryCellRnti(11);
            rrc->GetNrUeCmacSapUser(0)->NotifyRandomAccessSuccessful();
        });

        Simulator::Schedule(MilliSeconds(3), [rrc]() {
            NrRrcSap::RrcConnectionSetup setup{};
            setup.rrcTransactionIdentifier = 1;
            NrRrcSap::SrbToAddMod srb1{};
            srb1.srbIdentity = 1;
            srb1.logicalChannelConfig.priority = 1;
            srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
            srb1.logicalChannelConfig.prioritizedBitRateKbps = 100;
            srb1.logicalChannelConfig.bucketSizeDurationMs = 100;
            srb1.logicalChannelConfig.logicalChannelGroup = 0;
            setup.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);
            rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionSetup(setup);
        });

        Simulator::Schedule(MilliSeconds(4), [rrc]() {
            NrRrcSap::RrcConnectionReconfiguration addDrb{};
            addDrb.rrcTransactionIdentifier = 2;
            addDrb.haveRadioResourceConfigDedicated = true;
            addDrb.radioResourceConfigDedicated = BuildAmDrbConfig(false);
            rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(addDrb);
        });
    }

    /**
     * @brief Build an X2 handover RrcConnectionReconfiguration command for the mock UE RRC.
     *
     * @return Populated handover reconfiguration message targeting cell 2 / RNTI 22.
     */
    static NrRrcSap::RrcConnectionReconfiguration BuildMockHandoverCmd()
    {
        NrRrcSap::RrcConnectionReconfiguration hoCmd{};
        hoCmd.rrcTransactionIdentifier = 3;
        hoCmd.haveMobilityControlInfo = true;
        hoCmd.mobilityControlInfo.targetPhysCellId = 1;
        hoCmd.mobilityControlInfo.newUeIdentity = 22;
        hoCmd.mobilityControlInfo.haveCarrierFreq = true;
        hoCmd.mobilityControlInfo.carrierFreq.dlCarrierFreq = 100;
        hoCmd.mobilityControlInfo.carrierFreq.ulCarrierFreq = 100;
        hoCmd.mobilityControlInfo.haveCarrierBandwidth = true;
        hoCmd.mobilityControlInfo.carrierBandwidth.dlBandwidth = 25;
        hoCmd.mobilityControlInfo.carrierBandwidth.ulBandwidth = 25;
        hoCmd.mobilityControlInfo.haveServingCellConfigCommon = true;
        hoCmd.mobilityControlInfo.servingCellConfigCommon.numerology = 0;
        hoCmd.mobilityControlInfo.servingCellConfigCommon.ulNumerology = 0;
        hoCmd.mobilityControlInfo.servingCellConfigCommon.symbolsPerSlot = 14;
        hoCmd.mobilityControlInfo.servingCellConfigCommon.dlCtrlSymsNum = 1;
        hoCmd.mobilityControlInfo.servingCellConfigCommon.ulCtrlSymsNum = 1;
        hoCmd.mobilityControlInfo.servingCellConfigCommon.tddPattern =
            "DL|DL|DL|DL|DL|S|UL|UL|UL|UL|";
        hoCmd.mobilityControlInfo.servingCellConfigCommon.rbgSize = 1;
        hoCmd.mobilityControlInfo.haveRachConfigDedicated = true;
        hoCmd.mobilityControlInfo.rachConfigDedicated.raPreambleIndex = 60;
        hoCmd.mobilityControlInfo.rachConfigDedicated.raPrachMaskIndex = 0;
        hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.preambleInfo
            .numberOfRaPreambles = 52;
        hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
            .preambleTransMax = 10;
        hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
            .raResponseWindowSize = 10;
        hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.txFailParam
            .connEstFailCount = 2;
        hoCmd.haveRadioResourceConfigDedicated = true;
        hoCmd.radioResourceConfigDedicated = BuildAmDrbConfig(true);
        return hoCmd;
    }

    /**
     * @brief Dispose all radio bearers owned by a standalone NrUeRrc before Simulator::Destroy().
     *
     * @param rrc Standalone NrUeRrc to tear down.
     */
    static void DisposeStandaloneUeRrc(Ptr<NrUeRrc>& rrc)
    {
        if (!rrc)
        {
            return;
        }
        ObjectMapValue drbMapVal;
        rrc->GetAttribute("DataRadioBearerMap", drbMapVal);
        for (auto it = drbMapVal.Begin(); it != drbMapVal.End(); ++it)
        {
            if (auto info = DynamicCast<NrDataRadioBearerInfo>(it->second))
            {
                if (info->m_rlc)
                {
                    info->m_rlc->Dispose();
                }
                if (info->m_pdcp)
                {
                    info->m_pdcp->Dispose();
                }
            }
        }
        PointerValue srb1Val;
        rrc->GetAttribute("Srb1", srb1Val);
        if (auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>())
        {
            if (srb1->m_rlc)
            {
                srb1->m_rlc->Dispose();
            }
            if (srb1->m_pdcp)
            {
                srb1->m_pdcp->Dispose();
            }
        }
        PointerValue srb0Val;
        rrc->GetAttribute("Srb0", srb0Val);
        if (auto srb0 = srb0Val.Get<NrSignalingRadioBearerInfo>())
        {
            if (srb0->m_rlc)
            {
                srb0->m_rlc->Dispose();
            }
        }
        rrc->Dispose();
        rrc = nullptr;
    }

    /**
     * @brief Sub-test D1: Natural 12-bit full-cycle transmission (4,095 SDUs, no SetStatus on UE).
     *
     * Verifies stale HFN-0 SNs 0..2046 (including 0..4 and exact boundary 2046) are evicted and
     * never retransmitted into a handover reordering window [4092..2043], while unconfirmed
     * 4092..4094 and post-HO HFN-1 SNs 4095, 0..3 arrive intact.
     */
    void VerifyNatural12BitFullCycleWraparound()
    {
        constexpr uint32_t kMod = 4096u;
        constexpr uint8_t kTagHfn0Early = 0xA0;
        constexpr uint8_t kTagHfn0Stale = 0xA1;
        constexpr uint8_t kTagHfn0Window = 0x55;
        constexpr uint8_t kTagHfn0Unconf = 0xBB;
        constexpr uint8_t kTagHfn1Fresh = 0xCC;

        uint32_t postHoTxSn = 99999u;
        std::vector<ObservedPdcpPduRecord> reestAndPostPdus;
        std::vector<TaggedPacketRecord> peerDelivered;

        {
            Config::Reset();
            Config::SetDefault("ns3::NrPdcp::SnFieldLength", UintegerValue(12));
            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(5.0)));

            MockPdcpWrapCphySapProvider mockCphy;
            MockPdcpWrapCmacSapProvider mockCmac;
            MockPdcpWrapCcmRrcSapProvider mockCcm;
            MockPdcpWrapMacSapProvider mockMac;
            MockPdcpWrapUeRrcSapUser mockRrcUser;
            MockPdcpWrapAsSapUser mockAsUser;
            RecordingPdcpSapUser peerPdcpUser;
            SpyForwardingRlcSapProvider preHoSinkRlc;
            SpyForwardingRlcSapProvider postHoCaptureRlc;
            Ptr<NrUeRrc> ueRrc;
            Ptr<NrPdcp> targetPdcp;

            PdcpHoCleanupGuard cleanup;
            cleanup.rlcSpies.push_back(&preHoSinkRlc);
            cleanup.rlcSpies.push_back(&postHoCaptureRlc);
            cleanup.extraCleanup = [&]() {
                if (targetPdcp)
                {
                    targetPdcp->SetNrPdcpSapUser(nullptr);
                    targetPdcp->Dispose();
                    targetPdcp = nullptr;
                }
                DisposeStandaloneUeRrc(ueRrc);
            };

            ueRrc = CreateObject<NrUeRrc>();
            ueRrc->SetUseRlcSm(false);
            ueRrc->SetAttribute("UseNtnRlcAm", BooleanValue(false));
            ueRrc->SetAttribute("EnableRachLessHandover", BooleanValue(false));
            ueRrc->InitializeSap();
            ueRrc->SetNrCcmRrcSapProvider(&mockCcm);
            ueRrc->SetNrMacSapProvider(&mockMac);
            ueRrc->SetNrUeCphySapProvider(&mockCphy, 0);
            ueRrc->SetNrUeCmacSapProvider(&mockCmac, 0);
            ueRrc->SetNrUeRrcSapUser(&mockRrcUser);
            ueRrc->SetAsSapUser(&mockAsUser);
            ueRrc->SetImsi(1);
            ueRrc->InitializeSrb0();

            targetPdcp = CreateObject<NrPdcp>();
            targetPdcp->SetRnti(22);
            targetPdcp->SetLcId(3);
            targetPdcp->SetNrPdcpSapUser(&peerPdcpUser);
            targetPdcp->SetStatus(NrPdcp::Status{0u, 4092u});

            ScheduleMockUeRrcAttachWithAmDrb(ueRrc);

            Simulator::Schedule(MilliSeconds(6), [&]() {
                Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                NS_ASSERT(ueDrb && ueDrb->m_pdcp);
                // Sink source RLC submissions so all 4,095 SDUs stay unconfirmed unless evicted.
                preHoSinkRlc.Attach(ueDrb->m_pdcp, nullptr, false, nullptr);

                for (uint32_t seq = 0; seq < 4095u; ++seq)
                {
                    uint8_t tag = kTagHfn0Window;
                    if (seq < 5u)
                    {
                        tag = kTagHfn0Early;
                    }
                    else if (seq <= 2046u)
                    {
                        tag = kTagHfn0Stale;
                    }
                    else if (seq >= 4092u)
                    {
                        tag = kTagHfn0Unconf;
                    }
                    ueRrc->GetAsSapProvider()->SendData(CreateTaggedPayloadPacket(seq, tag, 20), 1);
                }

                // Detach source sink before handover wires the new target RLC.
                preHoSinkRlc.Detach();

                // Execute handover command (enters CONNECTED_HANDOVER, creates target RLC).
                ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(
                    BuildMockHandoverCmd());
            });

            Simulator::Schedule(MilliSeconds(8), [&]() {
                // Interpose capture-and-forward spy on the post-HO DRB PDCP before RA completes.
                Ptr<NrDataRadioBearerInfo> hoDrb = GetSingleDrbInfo(ueRrc);
                NS_ASSERT(hoDrb && hoDrb->m_pdcp);
                postHoCaptureRlc.onTransmitPdu = [tgt = targetPdcp](Ptr<Packet> pdu) {
                    if (pdu)
                    {
                        tgt->GetNrRlcSapUser()->ReceivePdcpPdu(pdu->Copy());
                    }
                };
                postHoCaptureRlc.Attach(hoDrb->m_pdcp, nullptr, true, nullptr);
            });

            Simulator::Schedule(MilliSeconds(10), [&]() {
                // Complete RA: triggers ReestablishAmDrb().
                ueRrc->GetNrUeCmacSapUser(0)->NotifyRandomAccessSuccessful();

                // Transmit 5 fresh HFN-1 SDUs: SNs 4095, 0, 1, 2, 3.
                for (uint32_t i = 0; i < 5u; ++i)
                {
                    ueRrc->GetAsSapProvider()->SendData(
                        CreateTaggedPayloadPacket(4095u + i, kTagHfn1Fresh, 20),
                        1);
                }
                if (Ptr<NrDataRadioBearerInfo> drb = GetSingleDrbInfo(ueRrc); drb && drb->m_pdcp)
                {
                    postHoTxSn = drb->m_pdcp->GetStatus().txSn;
                }
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            reestAndPostPdus = postHoCaptureRlc.records;
            peerDelivered = peerPdcpUser.delivered;
        }

        NS_TEST_EXPECT_MSG_EQ(postHoTxSn,
                              (4095u + 5u) % kMod,
                              "[Wrap-12b-Natural] UE AM DRB txSn must wrap cleanly from 4095 to 4");

        uint32_t staleHfn0RetxCount = 0;
        for (const auto& rec : reestAndPostPdus)
        {
            if (rec.hasTaggedSdu &&
                (rec.sduTag == kTagHfn0Early || rec.sduTag == kTagHfn0Stale))
            {
                ++staleHfn0RetxCount;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(staleHfn0RetxCount,
                              0u,
                              "[Wrap-12b-Natural] Stale HFN-0 SNs 0..2046 (SnDist > mod/2) must "
                              "be evicted and NEVER retransmitted into handover window");

        // Peer Target gNB (m_rxDeliv=4092) must deliver exactly 3 unconfirmed HFN-0 (4092..4094)
        // followed by 5 fresh HFN-1 (4095..4099) SDUs, with ZERO stale HFN-0 corruption.
        NS_TEST_EXPECT_MSG_EQ(peerDelivered.size(),
                              8u,
                              "[Wrap-12b-Natural] Peer Target gNB must deliver 3 unconfirmed + "
                              "5 HFN-1 SDUs immediately before ReorderingTimer");
        if (peerDelivered.size() == 8u)
        {
            for (uint32_t i = 0; i < 3u; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(peerDelivered[i].seq,
                                      4092u + i,
                                      "[Wrap-12b-Natural] Unconfirmed HFN-0 seq mismatch");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(peerDelivered[i].tag),
                                      static_cast<uint32_t>(kTagHfn0Unconf),
                                      "[Wrap-12b-Natural] Unconfirmed HFN-0 tag mismatch");
            }
            for (uint32_t i = 0; i < 5u; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(peerDelivered[3u + i].seq,
                                      4095u + i,
                                      "[Wrap-12b-Natural] Fresh HFN-1 seq mismatch");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(peerDelivered[3u + i].tag),
                                      static_cast<uint32_t>(kTagHfn1Fresh),
                                      "[Wrap-12b-Natural] Fresh HFN-1 SNs 0..3 must carry HFN-1 "
                                      "payloads, never overwritten by stale HFN-0 SNs 0..3");
            }
        }
    }

    /**
     * @brief Sub-tests D2/D3/D4: Sparse-deque cross-HFN wraparound (deque size << mod/2).
     *
     * Verifies eviction uses modular SN distance (SnDist(m_txSequenceNumber, entry.sn) > mod/2U)
     * in BOTH DoTransmitPdcpSdu() (txBeforeHo=true) and ReestablishAmDrb() (txBeforeHo=false),
     * across both 12-bit (mod/2=2048) and 18-bit (mod/2=131072) SN lengths.
     *
     * @param useNtnRlcAm True for NrNtnRlcAm (18-bit), false for NrRlcAm (12-bit).
     * @param snBits PDCP SN field length in bits (12 or 18).
     * @param txBeforeHo If true, transmit 3 unconfirmed SDUs at mod-4..mod-2 before HO; if false,
     *        jump txSn directly to mod-1 and execute HO with zero intervening TX.
     */
    void VerifySparseDequeWraparound(bool useNtnRlcAm, uint8_t snBits, bool txBeforeHo)
    {
        const uint32_t kMod = (snBits >= 18) ? 262144u : 4096u;
        const std::string tag = std::string("[Wrap-Sparse ") + std::to_string(snBits) + "b " +
                                (txBeforeHo ? "TxBeforeHo] " : "DirectReest] ");
        constexpr uint8_t kTagHfn0Early = 0xA0;
        constexpr uint8_t kTagHfn0Unconf = 0xBB;
        constexpr uint8_t kTagHfn1Fresh = 0xCC;

        const uint32_t preHoJumpSn = txBeforeHo ? (kMod - 4u) : (kMod - 1u);
        const uint32_t peerRxDeliv = preHoJumpSn;
        const uint32_t expectedUnconf = txBeforeHo ? 3u : 0u;
        const uint32_t expectedFresh = 5u;

        uint32_t postHoTxSn = 999999u;
        std::vector<ObservedPdcpPduRecord> reestAndPostPdus;
        std::vector<TaggedPacketRecord> peerDelivered;

        {
            Config::Reset();
            Config::SetDefault("ns3::NrPdcp::SnFieldLength", UintegerValue(snBits));
            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(Seconds(5.0)));
            if (useNtnRlcAm)
            {
                Config::SetDefault("ns3::NrNtnRlcAm::SnFieldLength", UintegerValue(snBits));
            }

            MockPdcpWrapCphySapProvider mockCphy;
            MockPdcpWrapCmacSapProvider mockCmac;
            MockPdcpWrapCcmRrcSapProvider mockCcm;
            MockPdcpWrapMacSapProvider mockMac;
            MockPdcpWrapUeRrcSapUser mockRrcUser;
            MockPdcpWrapAsSapUser mockAsUser;
            RecordingPdcpSapUser peerPdcpUser;
            SpyForwardingRlcSapProvider preHoSinkRlc;
            SpyForwardingRlcSapProvider postHoCaptureRlc;
            Ptr<NrUeRrc> ueRrc;
            Ptr<NrPdcp> targetPdcp;

            PdcpHoCleanupGuard cleanup;
            cleanup.rlcSpies.push_back(&preHoSinkRlc);
            cleanup.rlcSpies.push_back(&postHoCaptureRlc);
            cleanup.extraCleanup = [&]() {
                if (targetPdcp)
                {
                    targetPdcp->SetNrPdcpSapUser(nullptr);
                    targetPdcp->Dispose();
                    targetPdcp = nullptr;
                }
                DisposeStandaloneUeRrc(ueRrc);
            };

            ueRrc = CreateObject<NrUeRrc>();
            ueRrc->SetUseRlcSm(false);
            ueRrc->SetAttribute("UseNtnRlcAm", BooleanValue(useNtnRlcAm));
            ueRrc->SetAttribute("EnableRachLessHandover", BooleanValue(false));
            ueRrc->InitializeSap();
            ueRrc->SetNrCcmRrcSapProvider(&mockCcm);
            ueRrc->SetNrMacSapProvider(&mockMac);
            ueRrc->SetNrUeCphySapProvider(&mockCphy, 0);
            ueRrc->SetNrUeCmacSapProvider(&mockCmac, 0);
            ueRrc->SetNrUeRrcSapUser(&mockRrcUser);
            ueRrc->SetAsSapUser(&mockAsUser);
            ueRrc->SetImsi(1);
            ueRrc->InitializeSrb0();

            targetPdcp = CreateObject<NrPdcp>();
            targetPdcp->SetRnti(22);
            targetPdcp->SetLcId(3);
            targetPdcp->SetNrPdcpSapUser(&peerPdcpUser);
            targetPdcp->SetStatus(NrPdcp::Status{0u, peerRxDeliv});

            ScheduleMockUeRrcAttachWithAmDrb(ueRrc);

            Simulator::Schedule(MilliSeconds(6), [&]() {
                Ptr<NrDataRadioBearerInfo> ueDrb = GetSingleDrbInfo(ueRrc);
                NS_ASSERT(ueDrb && ueDrb->m_pdcp);
                preHoSinkRlc.Attach(ueDrb->m_pdcp, nullptr, false, nullptr);

                // Seed 3 stale HFN-0 unconfirmed SDUs at SN 0, 1, 2 (deque size = 3 << mod/2).
                for (uint32_t seq = 0; seq < 3u; ++seq)
                {
                    ueRrc->GetAsSapProvider()->SendData(
                        CreateTaggedPayloadPacket(seq, kTagHfn0Early, 20),
                        1);
                }

                // Jump m_txSequenceNumber near HFN wraparound while deque size remains <= 6.
                ueDrb->m_pdcp->SetStatus(NrPdcp::Status{preHoJumpSn, 0u});

                if (txBeforeHo)
                {
                    for (uint32_t i = 0; i < expectedUnconf; ++i)
                    {
                        ueRrc->GetAsSapProvider()->SendData(
                            CreateTaggedPayloadPacket(preHoJumpSn + i, kTagHfn0Unconf, 20),
                            1);
                    }
                }

                preHoSinkRlc.Detach();
                ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(
                    BuildMockHandoverCmd());
            });

            Simulator::Schedule(MilliSeconds(8), [&]() {
                Ptr<NrDataRadioBearerInfo> hoDrb = GetSingleDrbInfo(ueRrc);
                NS_ASSERT(hoDrb && hoDrb->m_pdcp);
                postHoCaptureRlc.onTransmitPdu = [tgt = targetPdcp](Ptr<Packet> pdu) {
                    if (pdu)
                    {
                        tgt->GetNrRlcSapUser()->ReceivePdcpPdu(pdu->Copy());
                    }
                };
                postHoCaptureRlc.Attach(hoDrb->m_pdcp, nullptr, true, nullptr);
            });

            Simulator::Schedule(MilliSeconds(10), [&]() {
                ueRrc->GetNrUeCmacSapUser(0)->NotifyRandomAccessSuccessful();
                for (uint32_t i = 0; i < expectedFresh; ++i)
                {
                    ueRrc->GetAsSapProvider()->SendData(
                        CreateTaggedPayloadPacket((kMod - 1u) + i, kTagHfn1Fresh, 20),
                        1);
                }
                if (Ptr<NrDataRadioBearerInfo> drb = GetSingleDrbInfo(ueRrc); drb && drb->m_pdcp)
                {
                    postHoTxSn = drb->m_pdcp->GetStatus().txSn;
                }
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            reestAndPostPdus = postHoCaptureRlc.records;
            peerDelivered = peerPdcpUser.delivered;
        }

        NS_TEST_EXPECT_MSG_EQ(postHoTxSn,
                              ((kMod - 1u) + expectedFresh) % kMod,
                              tag + "UE AM DRB txSn must wrap cleanly into HFN-1");

        uint32_t staleEarlyRetxCount = 0;
        std::vector<uint32_t> freshHfn1TxSns;
        for (const auto& rec : reestAndPostPdus)
        {
            if (rec.hasTaggedSdu && rec.sduTag == kTagHfn0Early)
            {
                ++staleEarlyRetxCount;
            }
            if (rec.hasTaggedSdu && rec.sduTag == kTagHfn1Fresh)
            {
                freshHfn1TxSns.push_back(rec.sn);
            }
        }
        NS_TEST_EXPECT_MSG_EQ(staleEarlyRetxCount,
                              0u,
                              tag + "Stale HFN-0 SNs 0..2 must be evicted by SN distance (> mod/2) "
                                    "even when deque size is far below mod/2");
        NS_TEST_EXPECT_MSG_EQ(freshHfn1TxSns.size(),
                              expectedFresh,
                              tag + "All 5 fresh HFN-1 SDUs must be transmitted after HO");
        if (freshHfn1TxSns.size() == expectedFresh)
        {
            for (uint32_t i = 0; i < expectedFresh; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(freshHfn1TxSns[i],
                                      ((kMod - 1u) + i) % kMod,
                                      tag + "Fresh HFN-1 TX PDCP SN must wrap across mod-1 -> 0");
            }
        }

        const uint32_t expectedDelivered = expectedUnconf + expectedFresh;
        NS_TEST_EXPECT_MSG_EQ(peerDelivered.size(),
                              expectedDelivered,
                              tag + "Peer Target gNB must deliver all expected unconfirmed and "
                                    "fresh HFN-1 SDUs immediately");
        if (peerDelivered.size() == expectedDelivered)
        {
            for (uint32_t i = 0; i < expectedUnconf; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(peerDelivered[i].seq,
                                      preHoJumpSn + i,
                                      tag + "Unconfirmed HFN-0 seq mismatch");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(peerDelivered[i].tag),
                                      static_cast<uint32_t>(kTagHfn0Unconf),
                                      tag + "Unconfirmed HFN-0 tag mismatch");
            }
            for (uint32_t i = 0; i < expectedFresh; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(peerDelivered[expectedUnconf + i].seq,
                                      (kMod - 1u) + i,
                                      tag + "Fresh HFN-1 seq mismatch");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(peerDelivered[expectedUnconf + i].tag),
                                      static_cast<uint32_t>(kTagHfn1Fresh),
                                      tag + "Fresh HFN-1 SNs 0..3 must never be corrupted by stale "
                                            "HFN-0 SNs");
            }
        }
    }

    void DoRun() override
    {
        // Part 1: X2 SN STATUS TRANSFER 18-bit widening + full-stack X2 HO (12-bit & 18-bit).
        VerifyX2SnStatusTransferHeader18Bit();
        VerifyFullStackX2Handover(false, 12, 0u, 0u);
        VerifyFullStackX2Handover(false, 12, 2500u, 2400u);
        VerifyFullStackX2Handover(true, 18, 0u, 0u);
        VerifyFullStackX2Handover(true, 18, 150000u, 145000u);
        VerifyUmDrbHandoverReset();

        // Part 2: Full-stack multi-satellite autonomous CHO SN continuity (12-bit & 18-bit).
        VerifyFullStackChoSnContinuity(false, 12, 0u, 0u);
        VerifyFullStackChoSnContinuity(false, 12, 2500u, 2400u);
        VerifyFullStackChoSnContinuity(true, 18, 0u, 0u);
        VerifyFullStackChoSnContinuity(true, 18, 150000u, 145000u);

        // Part 3: Suspend/buffer UL SDU submission during CONNECTED_HANDOVER RA window.
        VerifyUlSuspendDuringHandoverRa(false, 12);
        VerifyUlSuspendDuringHandoverRa(true, 18);

        // Part 4: Cross-HFN wraparound eviction guard on NrPdcp::m_amUnconfirmedTxSdus.
        VerifyNatural12BitFullCycleWraparound();
        VerifySparseDequeWraparound(false, 12, true);
        VerifySparseDequeWraparound(false, 12, false);
        VerifySparseDequeWraparound(true, 18, true);
    }
};

// -----------------------------------------------------------------------------
// Case 14: RRC / RadioBearerInfo RLC & PDCP Disposal Lifecycle (TS 38.331/322/323)
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Build a PDCP DATA PDU carrying an arbitrary payload with sequence number @p pdcpSn.
 *
 * @param pdcpSn PDCP sequence number.
 * @param payloadBytes Payload length in bytes.
 * @param snFieldLength PDCP SN field length in bits (12 or 18).
 * @return Serialized PDCP DATA PDU with NrPdcpTag attached.
 */
Ptr<Packet>
RrcDispBuildPdcpDataPdu(uint32_t pdcpSn, uint32_t payloadBytes = 40, uint8_t snFieldLength = 12)
{
    Ptr<Packet> p = Create<Packet>(payloadBytes);
    NrPdcpHeader hdr;
    hdr.SetSnFieldLength(snFieldLength);
    hdr.SetDcBit(NrPdcpHeader::DATA_PDU);
    hdr.SetSequenceNumber(pdcpSn);
    p->AddHeader(hdr);
    NrPdcpTag tag(Simulator::Now());
    p->AddByteTag(tag, 1, hdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Wrap a PDCP PDU inside a complete NrRlcAm DATA PDU with sequence number @p rlcSn.
 *
 * @param rlcSn 10-bit AM RLC sequence number.
 * @param pdcpPdu Inner PDCP PDU payload.
 * @param poll If true, set the RLC AM polling bit.
 * @return Serialized NrRlcAm DATA PDU with NrRlcTag attached.
 */
Ptr<Packet>
RrcDispBuildRlcAmDataPdu(uint16_t rlcSn, Ptr<Packet> pdcpPdu, bool poll = false)
{
    Ptr<Packet> p = pdcpPdu->Copy();
    NrRlcAmHeader hdr;
    hdr.SetDataPdu();
    hdr.SetResegmentationFlag(NrRlcAmHeader::PDU);
    hdr.SetFramingInfo(NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE);
    hdr.SetPollingBit(poll ? NrRlcAmHeader::STATUS_REPORT_IS_REQUESTED
                           : NrRlcAmHeader::STATUS_REPORT_NOT_REQUESTED);
    hdr.SetSequenceNumber(nr::SequenceNumber10(rlcSn));
    hdr.PushExtensionBit(NrRlcAmHeader::DATA_FIELD_FOLLOWS);
    p->AddHeader(hdr);
    NrRlcTag tag(Simulator::Now());
    p->AddByteTag(tag, 1, hdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Wrap a PDCP PDU inside a complete NrNtnRlcAm DATA PDU with sequence number @p rlcSn.
 *
 * @param rlcSn 18-bit NTN RLC AM sequence number.
 * @param pdcpPdu Inner PDCP PDU payload.
 * @param poll If true, set the NTN RLC AM polling bit.
 * @return Serialized NrNtnRlcAm DATA PDU with NrRlcTag attached.
 */
Ptr<Packet>
RrcDispBuildNtnRlcAmDataPdu(uint32_t rlcSn, Ptr<Packet> pdcpPdu, bool poll = false)
{
    Ptr<Packet> p = pdcpPdu->Copy();
    NrNtnRlcAmHeader hdr;
    hdr.SetDataPdu(true);
    hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_COMPLETE);
    hdr.SetPollingBit(poll);
    hdr.SetSequenceNumber(rlcSn);
    p->AddHeader(hdr);
    NrRlcTag tag(Simulator::Now());
    p->AddByteTag(tag, 1, hdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Wrap a PDCP PDU inside a complete NrRlcUm UMD PDU with sequence number @p rlcSn.
 *
 * @param rlcSn 10-bit UM RLC sequence number.
 * @param pdcpPdu Inner PDCP PDU payload.
 * @return Serialized NrRlcUm UMD PDU with NrRlcTag attached.
 */
Ptr<Packet>
RrcDispBuildRlcUmDataPdu(uint16_t rlcSn, Ptr<Packet> pdcpPdu)
{
    Ptr<Packet> p = pdcpPdu->Copy();
    NrRlcHeader hdr;
    hdr.SetFramingInfo(NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE);
    hdr.SetSequenceNumber(nr::SequenceNumber10(rlcSn));
    hdr.PushExtensionBit(NrRlcHeader::DATA_FIELD_FOLLOWS);
    p->AddHeader(hdr);
    NrRlcTag tag(Simulator::Now());
    p->AddByteTag(tag, 1, hdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Arm pending RLC timers (BSR, poll retransmit, reordering/reassembly) and PDCP timers
 *        (reordering and TX discard) on a bearer before testing release/disposal.
 *
 * @param rlc RLC entity (NrRlcAm, NrNtnRlcAm, NrRlcUm, or NrRlcTm).
 * @param pdcp Optional PDCP entity (nullptr for SRB0).
 * @param rnti C-RNTI of the bearer.
 * @param lcid Logical channel ID of the bearer.
 */
void
RrcDispArmBearerTimers(Ptr<NrRlc> rlc, Ptr<NrPdcp> pdcp, uint16_t rnti, uint8_t lcid)
{
    if (!rlc)
    {
        return;
    }

    if (!pdcp)
    {
        // SRB0 (NrRlcTm): enqueue two SDUs and transmit one so m_txBuffer remains non-empty
        // and RestartBsrTimer() arms m_bsrTimer.
        NrRlcSapProvider::TransmitPdcpPduParameters tx{};
        tx.rnti = rnti;
        tx.lcid = lcid;
        tx.pdcpPdu = Create<Packet>(32);
        rlc->GetNrRlcSapProvider()->TransmitPdcpPdu(tx);
        tx.pdcpPdu = Create<Packet>(32);
        rlc->GetNrRlcSapProvider()->TransmitPdcpPdu(tx);

        NrMacSapUser::TxOpportunityParameters opp{};
        opp.bytes = 64;
        opp.layer = 0;
        opp.harqId = 0;
        opp.componentCarrierId = 0;
        opp.rnti = rnti;
        opp.lcid = lcid;
        rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        return;
    }

    // 1. Transmit two PDCP SDUs -> arms PDCP m_txDiscardTimer and RLC m_bsrTimer.
    for (uint32_t i = 0; i < 2; ++i)
    {
        NrPdcpSapProvider::TransmitPdcpSduParameters sdu{};
        sdu.pdcpSdu = Create<Packet>(40);
        sdu.rnti = rnti;
        sdu.lcid = lcid;
        pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(sdu);
    }

    // 2. For AM / NTN-AM RLC, grant one TxOpportunity to send SN=0 (P=1) and arm
    // m_pollRetransmitTimer while leaving SDU #2 queued so m_bsrTimer stays active.
    const bool isAm = (rlc->GetObject<NrRlcAm>() != nullptr);
    const bool isNtnAm = (rlc->GetObject<NrNtnRlcAm>() != nullptr);
    const bool isUm = (rlc->GetObject<NrRlcUm>() != nullptr);
    if (isAm || isNtnAm)
    {
        NrMacSapUser::TxOpportunityParameters opp{};
        opp.bytes = 52;
        opp.layer = 0;
        opp.harqId = 0;
        opp.componentCarrierId = 0;
        opp.rnti = rnti;
        opp.lcid = lcid;
        rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
    }

    // 3. Deliver in-order RLC SN=0 carrying out-of-order PDCP SN=1 -> arms PDCP m_reorderingTimer.
    // 4. Deliver out-of-order RLC SN=2 (skipping SN=1) -> arms RLC m_reorderingTimer/m_reassemblyTimer.
    Ptr<Packet> oooPdcpPdu = RrcDispBuildPdcpDataPdu(1, 32, pdcp->GetSnFieldLength());
    Ptr<Packet> fillerPdcpPdu = RrcDispBuildPdcpDataPdu(2, 32, pdcp->GetSnFieldLength());

    NrMacSapUser::ReceivePduParameters rx0{};
    rx0.rnti = rnti;
    rx0.lcid = lcid;
    NrMacSapUser::ReceivePduParameters rx2{};
    rx2.rnti = rnti;
    rx2.lcid = lcid;

    if (isAm)
    {
        rx0.p = RrcDispBuildRlcAmDataPdu(0, oooPdcpPdu, false);
        rx2.p = RrcDispBuildRlcAmDataPdu(2, fillerPdcpPdu, false);
    }
    else if (isNtnAm)
    {
        rx0.p = RrcDispBuildNtnRlcAmDataPdu(0, oooPdcpPdu, false);
        rx2.p = RrcDispBuildNtnRlcAmDataPdu(2, fillerPdcpPdu, false);
    }
    else if (isUm)
    {
        rx0.p = RrcDispBuildRlcUmDataPdu(0, oooPdcpPdu);
        rx2.p = RrcDispBuildRlcUmDataPdu(2, fillerPdcpPdu);
    }

    if (rx0.p)
    {
        rlc->GetNrMacSapUser()->ReceivePdu(rx0);
    }
    if (rx2.p)
    {
        rlc->GetNrMacSapUser()->ReceivePdu(rx2);
    }
}

/**
 * @ingroup tests
 * @brief Spy NrMacSapProvider mirroring BwpManagerGnb active (RNTI, LCID) membership
 *        without aborting, recording stale BSRs cleanly for TDD Red/Green verification.
 */
class RrcDispSpyMacSapProvider : public NrMacSapProvider
{
  public:
    void TransmitPdu(TransmitPduParameters /*params*/) override
    {
    }

    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        ++totalBsrCount;
        if (recordPostWindow)
        {
            ++postWindowBsrCount;
            ++postWindowBsrByRnti[params.rnti];
            ++postWindowBsrByLc[{params.rnti, params.lcid}];
        }
        if (trackMembership)
        {
            if (activeRntis.find(params.rnti) == activeRntis.end())
            {
                ++bsrForRemovedUeCount;
                return;
            }
            if (activeLcs.find({params.rnti, params.lcid}) == activeLcs.end())
            {
                ++bsrForReleasedLcCount;
                return;
            }
            ++bsrForActiveLcCount;
            if (recordPostWindow)
            {
                ++postWindowActiveBsrByLc[{params.rnti, params.lcid}];
            }
        }
    }

    bool trackMembership{true};                     ///< Validate (rnti, lcid) membership on BSR
    bool recordPostWindow{false};                   ///< True after release/dispose trigger point
    std::set<uint16_t> activeRntis;                 ///< Active RNTIs mirrored from CCM
    std::set<std::pair<uint16_t, uint8_t>> activeLcs; ///< Active (rnti, lcid) mirrored from CCM
    uint32_t totalBsrCount{0};                      ///< Total BSRs received
    uint32_t bsrForActiveLcCount{0};                ///< BSRs for active (rnti, lcid)
    uint32_t bsrForRemovedUeCount{0};               ///< Stale BSRs after RemoveUe
    uint32_t bsrForReleasedLcCount{0};              ///< Stale BSRs after LC release
    uint32_t postWindowBsrCount{0};                 ///< Total BSRs after recordPostWindow=true
    std::map<uint16_t, uint32_t> postWindowBsrByRnti; ///< Post-window BSRs per RNTI
    std::map<std::pair<uint16_t, uint8_t>, uint32_t>
        postWindowBsrByLc; ///< Post-window BSRs per (rnti, lcid)
    std::map<std::pair<uint16_t, uint8_t>, uint32_t>
        postWindowActiveBsrByLc; ///< Post-window active BSRs per (rnti, lcid)
};

/**
 * @ingroup tests
 * @brief NrMacSapProvider forwarding RLC BSRs to the real BwpManagerGnb MAC SAP (so zombie
 *        timers still hit real CCM membership checks) while absorbing synthetic TransmitPdu
 *        calls that have no scheduled MAC TB in the unscheduled real NrGnbMac.
 */
class RrcDispForwardingMacSapProvider : public NrMacSapProvider
{
  public:
    void TransmitPdu(TransmitPduParameters /*params*/) override
    {
        ++absorbedTxPduCount;
    }

    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        if (realProvider)
        {
            realProvider->BufferStatusReport(params);
        }
    }

    NrMacSapProvider* realProvider{nullptr}; ///< Real BwpManagerGnb MAC SAP provider
    uint32_t absorbedTxPduCount{0};          ///< Synthetic TransmitPdu calls absorbed
};

/**
 * @ingroup tests
 * @brief Spy NrPdcpSapUser recording delivered PDCP SDUs and optionally running a hook
 *        synchronously inside ReceivePdcpSdu().
 */
class RrcDispSpyPdcpSapUser : public NrPdcpSapUser
{
  public:
    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        ++totalCount;
        if (recordPostWindow)
        {
            ++postWindowCount;
            ++postWindowByRnti[params.rnti];
            ++postWindowByLc[{params.rnti, params.lcid}];
        }
        if (onReceive)
        {
            onReceive(params);
        }
    }

    bool recordPostWindow{false};                             ///< True after release/dispose
    uint32_t totalCount{0};                                   ///< Total SDUs received
    uint32_t postWindowCount{0};                              ///< Post-window SDUs received
    std::map<uint16_t, uint32_t> postWindowByRnti;            ///< Post-window SDUs per RNTI
    std::map<std::pair<uint16_t, uint8_t>, uint32_t> postWindowByLc; ///< Post-window SDUs per LC
    std::function<void(const ReceivePdcpSduParameters&)> onReceive;  ///< Optional synchronous hook
};

/**
 * @ingroup tests
 * @brief Minimal NrRlcSapUser stub for SRB0 in standalone RRC lifecycle tests.
 */
class RrcDispStubRlcSapUser : public NrRlcSapUser
{
  public:
    void ReceivePdcpPdu(Ptr<Packet> /*p*/) override
    {
        ++rxCount;
    }

    uint32_t rxCount{0}; ///< Total RLC SDUs received
};

/**
 * @ingroup tests
 * @brief Minimal NrGnbCmacSapProvider stub for standalone NrGnbRrc disposal tests.
 */
class RrcDispStubGnbCmacSapProvider : public NrGnbCmacSapProvider
{
  public:
    void ConfigureMac(uint16_t /*ulBandwidth*/, uint16_t /*dlBandwidth*/) override
    {
    }

    void AddUe(uint16_t /*rnti*/) override
    {
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    void AddLc(LcInfo /*lcinfo*/, NrMacSapUser* /*msu*/) override
    {
    }

    void ReconfigureLc(LcInfo /*lcinfo*/) override
    {
    }

    void ReleaseLc(uint16_t /*rnti*/, uint8_t /*lcid*/) override
    {
    }

    void UeUpdateConfigurationReq(UeConfig /*params*/) override
    {
    }

    RachConfig GetRachConfig() override
    {
        RachConfig cfg{};
        cfg.numberOfRaPreambles = 50;
        cfg.preambleTransMax = 50;
        cfg.raResponseWindowSize = 3;
        cfg.connEstFailCount = 1;
        return cfg;
    }

    AllocateNcRaPreambleReturnValue AllocateNcRaPreamble(uint16_t /*rnti*/) override
    {
        AllocateNcRaPreambleReturnValue ret{};
        ret.valid = true;
        ret.raPreambleId = 55;
        ret.raPrachMaskIndex = 0;
        return ret;
    }

    bool IsMaxSrsReached() const override
    {
        return false;
    }
};

/**
 * @ingroup tests
 * @brief Minimal NrGnbCphySapProvider stub for standalone NrGnbRrc disposal tests.
 */
class RrcDispStubGnbCphySapProvider : public NrGnbCphySapProvider
{
  public:
    void SetCellId(uint16_t /*cellId*/) override
    {
    }

    void SetBandwidth(uint16_t /*ulBandwidth*/, uint16_t /*dlBandwidth*/) override
    {
    }

    void SetArfcn(uint32_t /*arfcn*/) override
    {
    }

    void AddUe(uint16_t /*rnti*/) override
    {
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    void SetPa(uint16_t /*rnti*/, double /*pa*/) override
    {
    }

    void SetTransmissionMode(uint16_t /*rnti*/, uint8_t /*txMode*/) override
    {
    }

    void SetSrsConfigurationIndex(uint16_t /*rnti*/, uint16_t /*srsCi*/) override
    {
    }

    void SetMasterInformationBlock(NrRrcSap::MasterInformationBlock /*mib*/) override
    {
    }

    void SetSystemInformationBlockType1(NrRrcSap::SystemInformationBlockType1 /*sib1*/) override
    {
    }

    int8_t GetReferenceSignalPower() override
    {
        return 0;
    }
};

/**
 * @ingroup tests
 * @brief Spy NrCcmRrcSapProvider syncing active RNTIs and LCIDs into RrcDispSpyMacSapProvider.
 */
class RrcDispSpyGnbCcmRrcSapProvider : public NrCcmRrcSapProvider
{
  public:
    /**
     * @brief Constructor.
     *
     * @param macSpy Companion MAC spy tracking active RNTIs and LCIDs.
     */
    explicit RrcDispSpyGnbCcmRrcSapProvider(RrcDispSpyMacSapProvider* macSpy)
        : m_macSpy(macSpy)
    {
    }

    void ReportUeMeas(uint16_t /*rnti*/, NrRrcSap::MeasResults /*measResults*/) override
    {
    }

    void AddUe(uint16_t rnti, uint8_t /*state*/) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeRntis.insert(rnti);
        }
    }

    void AddLc(NrGnbCmacSapProvider::LcInfo lcInfo, NrMacSapUser* /*msu*/) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeLcs.insert({lcInfo.rnti, lcInfo.lcId});
        }
    }

    void RemoveUe(uint16_t rnti) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeRntis.erase(rnti);
            for (auto it = m_macSpy->activeLcs.begin(); it != m_macSpy->activeLcs.end();)
            {
                if (it->first == rnti)
                {
                    it = m_macSpy->activeLcs.erase(it);
                }
                else
                {
                    ++it;
                }
            }
        }
    }

    std::vector<LcsConfig> SetupDataRadioBearer(NrQosFlow flow,
                                                uint8_t /*qfi*/,
                                                uint16_t rnti,
                                                uint8_t lcid,
                                                uint8_t lcGroup,
                                                NrMacSapUser* msu) override
    {
        LcsConfig cfg{};
        cfg.componentCarrierId = 0;
        cfg.lc.rnti = rnti;
        cfg.lc.lcId = lcid;
        cfg.lc.lcGroup = lcGroup;
        cfg.lc.fiveQi = flow.fiveQi;
        cfg.lc.resourceType = flow.GetResourceType();
        cfg.msu = msu;
        return {cfg};
    }

    std::vector<uint8_t> ReleaseDataRadioBearer(uint16_t rnti, uint8_t lcid) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeLcs.erase({rnti, lcid});
        }
        return {0};
    }

    NrMacSapUser* ConfigureSignalBearer(NrGnbCmacSapProvider::LcInfo lcInfo,
                                        NrMacSapUser* rlcMacSapUser) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeLcs.insert({lcInfo.rnti, lcInfo.lcId});
        }
        return rlcMacSapUser;
    }

    void RegisterSignalBearer(uint16_t rnti, uint8_t lcid, NrMacSapUser* /*rlcMacSapUser*/) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeLcs.insert({rnti, lcid});
        }
    }

  private:
    RrcDispSpyMacSapProvider* m_macSpy{nullptr}; ///< Companion MAC spy
};

/**
 * @ingroup tests
 * @brief Minimal NrEpcGnbS1SapProvider stub for standalone NrGnbRrc disposal tests.
 */
class RrcDispStubS1SapProvider : public NrEpcGnbS1SapProvider
{
  public:
    void InitialUeMessage(uint64_t /*imsi*/, uint16_t /*rnti*/) override
    {
    }

    void DoSendReleaseIndication(uint64_t /*imsi*/, uint16_t /*rnti*/, uint8_t /*qfi*/) override
    {
    }

    void PathSwitchRequest(PathSwitchRequestParameters /*params*/) override
    {
    }

    void UeContextRelease(uint16_t /*rnti*/) override
    {
    }
};

/**
 * @ingroup tests
 * @brief Minimal NrEpcX2SapProvider stub capturing target RNTI on HandoverRequestAck.
 */
class RrcDispSpyX2SapProvider : public NrEpcX2SapProvider
{
  public:
    void SendHandoverRequest(HandoverRequestParams /*params*/) override
    {
    }

    void SendHandoverRequestAck(HandoverRequestAckParams params) override
    {
        lastNewGnbUeX2apId = params.newGnbUeX2apId;
    }

    void SendHandoverPreparationFailure(HandoverPreparationFailureParams /*params*/) override
    {
    }

    void SendSnStatusTransfer(SnStatusTransferParams /*params*/) override
    {
    }

    void SendUeContextRelease(UeContextReleaseParams /*params*/) override
    {
    }

    void SendLoadInformation(LoadInformationParams /*params*/) override
    {
    }

    void SendResourceStatusUpdate(ResourceStatusUpdateParams /*params*/) override
    {
    }

    void SendUeData(UeDataParams /*params*/) override
    {
    }

    void SendHandoverCancel(HandoverCancelParams /*params*/) override
    {
    }

    uint16_t lastNewGnbUeX2apId{0}; ///< Latest target RNTI returned in HandoverRequestAck
};

/**
 * @ingroup tests
 * @brief Spy NrGnbRrcSapUser that completes UE setup with safe spy SRB0/SRB1 SAP users.
 */
class RrcDispSpyGnbRrcSapUser : public NrGnbRrcSapUser
{
  public:
    void SetupUe(uint16_t rnti, SetupUeParameters /*params*/) override
    {
        if (gnbRrcSapProvider)
        {
            NrGnbRrcSapProvider::CompleteSetupUeParameters csup{};
            csup.srb0SapUser = &srb0Spy;
            csup.srb1SapUser = &srb1Spy;
            gnbRrcSapProvider->CompleteSetupUe(rnti, csup);
        }
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    void SendSystemInformation(uint16_t /*cellId*/, SystemInformation /*msg*/) override
    {
    }

    void SendRrcConnectionSetup(uint16_t /*rnti*/, RrcConnectionSetup /*msg*/) override
    {
    }

    void SendRrcConnectionReconfiguration(uint16_t /*rnti*/,
                                          RrcConnectionReconfiguration /*msg*/) override
    {
    }

    void SendRrcConnectionReestablishment(uint16_t /*rnti*/,
                                          RrcConnectionReestablishment /*msg*/) override
    {
    }

    void SendRrcConnectionReestablishmentReject(uint16_t /*rnti*/,
                                                RrcConnectionReestablishmentReject /*msg*/) override
    {
    }

    void SendRrcConnectionRelease(uint16_t /*rnti*/, RrcConnectionRelease /*msg*/) override
    {
    }

    void SendRrcConnectionReject(uint16_t /*rnti*/, RrcConnectionReject /*msg*/) override
    {
    }

    Ptr<Packet> EncodeHandoverPreparationInformation(HandoverPreparationInfo /*msg*/) override
    {
        return Create<Packet>(10);
    }

    HandoverPreparationInfo DecodeHandoverPreparationInformation(Ptr<Packet> /*p*/) override
    {
        return HandoverPreparationInfo{};
    }

    Ptr<Packet> EncodeHandoverCommand(RrcConnectionReconfiguration /*msg*/) override
    {
        return Create<Packet>(10);
    }

    RrcConnectionReconfiguration DecodeHandoverCommand(Ptr<Packet> /*p*/) override
    {
        return RrcConnectionReconfiguration{};
    }

    NrGnbRrcSapProvider* gnbRrcSapProvider{nullptr}; ///< Target NrGnbRrc SAP provider
    RrcDispStubRlcSapUser srb0Spy;                   ///< Safe SRB0 RLC SAP user spy
    RrcDispSpyPdcpSapUser srb1Spy;                   ///< Safe SRB1 PDCP SAP user spy
};

/**
 * @ingroup tests
 * @brief Lightweight standalone NrGnbRrc harness with RAII disposal before stack spies unwind.
 */
struct RrcDispGnbHarness
{
    RrcDispSpyMacSapProvider macSpy;                       ///< MAC SAP spy
    RrcDispStubGnbCmacSapProvider cmacStub;                ///< CMAC SAP stub
    RrcDispStubGnbCphySapProvider cphyStub;                ///< CPHY SAP stub
    RrcDispSpyGnbCcmRrcSapProvider ccmSpy{&macSpy};        ///< CCM SAP spy
    RrcDispStubS1SapProvider s1Stub;                       ///< S1 SAP stub
    RrcDispSpyX2SapProvider x2Spy;                         ///< X2 SAP spy
    RrcDispSpyGnbRrcSapUser rrcUserSpy;                    ///< RRC SAP user spy

    Ptr<NrGnbRrc> gnbRrc;                                  ///< NrGnbRrc under test
    Ptr<BandwidthPartGnb> bwp;                             ///< Single BWP metadata carrier
    std::vector<Ptr<Object>> retainedObjects;              ///< Objects kept alive & disposed in RAII
    uint32_t nextTeid{7000};                               ///< Monotonic X2/S1 TEID counter
    uint16_t nextX2apId{10};                               ///< Monotonic source X2AP ID counter

    /**
     * @brief Configure short deterministic RLC/PDCP timers and instantiate NrGnbRrc.
     *
     * @param rlcMapping QosFlowToRlcMapping mode (AM, NTN-AM, or UM).
     */
    void Init(NrGnbRrc::NrQosFlowToRlcMapping_t rlcMapping)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
        Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(MilliSeconds(30)));
        Config::SetDefault("ns3::NrPdcp::DiscardTimer", TimeValue(MilliSeconds(40)));
        Config::SetDefault("ns3::NrRlcTm::BufferStatusReportTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrRlcAm::BufferStatusReportTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(20)));
        Config::SetDefault("ns3::NrRlcAm::ReorderingTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrRlcAm::PollPdu", UintegerValue(1));
        Config::SetDefault("ns3::NrNtnRlcAm::BufferStatusReportTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrNtnRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(25)));
        Config::SetDefault("ns3::NrNtnRlcAm::ReassemblyTimer", TimeValue(MilliSeconds(20)));
        Config::SetDefault("ns3::NrNtnRlcAm::PollPdu", UintegerValue(1));
        Config::SetDefault("ns3::NrRlcUm::BufferStatusReportTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrRlcUm::ReorderingTimer", TimeValue(MilliSeconds(20)));

        gnbRrc = CreateObject<NrGnbRrc>();
        gnbRrc->GetNrCcmRrcSapUser()->SetNumberOfComponentCarriers(1);
        gnbRrc->SetAttribute("QosFlowToRlcMapping", EnumValue(rlcMapping));
        gnbRrc->SetAttribute("EnableRachLessHandover", BooleanValue(true));
        gnbRrc->SetAttribute("RntiReservationDuration", TimeValue(MilliSeconds(1)));

        rrcUserSpy.gnbRrcSapProvider = gnbRrc->GetNrGnbRrcSapProvider();
        gnbRrc->SetNrGnbCmacSapProvider(&cmacStub, 0);
        gnbRrc->SetNrGnbCphySapProvider(&cphyStub, 0);
        gnbRrc->SetNrCcmRrcSapProvider(&ccmSpy);
        gnbRrc->SetNrMacSapProvider(&macSpy);
        gnbRrc->SetS1SapProvider(&s1Stub);
        gnbRrc->SetEpcX2SapProvider(&x2Spy);
        gnbRrc->SetNrGnbRrcSapUser(&rrcUserSpy);

        bwp = CreateObject<BandwidthPartGnb>();
        bwp->SetCellId(1);
        bwp->SetBwpId(0);
        Ptr<NrGnbPhy> phy = CreateObject<NrGnbPhy>();
        Ptr<NrGnbMac> mac = CreateObject<NrGnbMac>();
        Ptr<NrMacSchedulerTdmaRR> sched = CreateObject<NrMacSchedulerTdmaRR>();
        phy->SetPhySapUser(mac->GetPhySapUser());
        mac->SetNrMacSchedSapProvider(sched->GetMacSchedSapProvider());
        sched->SetMacSchedSapUser(mac->GetNrMacSchedSapUser());
        bwp->SetPhy(phy);
        bwp->SetMac(mac);
        bwp->SetNrMacScheduler(sched);
        std::map<uint8_t, Ptr<BandwidthPartGnb>> ccMap;
        ccMap[0] = bwp;
        gnbRrc->ConfigureCarriers(ccMap);
    }

    /**
     * @brief Attach a UE to CONNECTED_NORMALLY and establish @p numDrbs DRBs (QFI 1 and 3).
     *
     * @param imsi UE IMSI.
     * @param numDrbs Number of DRBs to establish (1 or 2).
     * @return Assigned C-RNTI.
     */
    uint16_t AttachUeWithDrbs(uint64_t imsi, uint8_t numDrbs)
    {
        const uint16_t rnti = gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();

        NrRrcSap::RrcConnectionRequest req{};
        req.ueIdentity = imsi;
        gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);

        NrRrcSap::RrcConnectionSetupCompleted setupComp{};
        setupComp.rrcTransactionIdentifier = 0;
        gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti, setupComp);

        Simulator::ScheduleNow([this, rnti, numDrbs]() {
            NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ctxReq{};
            ctxReq.rnti = rnti;
            gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ctxReq);

            const uint8_t qfis[2] = {1, 3};
            for (uint8_t i = 0; i < numDrbs && i < 2; ++i)
            {
                NrEpcGnbS1SapUser::DataRadioBearerSetupRequestParameters drbReq{};
                drbReq.rnti = rnti;
                drbReq.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                drbReq.qfi = qfis[i];
                drbReq.gtpTeid = nextTeid++;
                drbReq.transportLayerAddress = Ipv4Address("10.0.0.1");
                gnbRrc->GetS1SapUser()->DataRadioBearerSetupRequest(drbReq);
            }
            for (uint8_t i = 0; i < numDrbs && i < 2; ++i)
            {
                NrRrcSap::RrcConnectionReconfigurationCompleted reconfComp{};
                reconfComp.rrcTransactionIdentifier = 0;
                gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(
                    rnti,
                    reconfComp);
            }
        });
        return rnti;
    }

    /**
     * @brief Admit a handover-joining UE via X2 HandoverRequest with one DRB and known TEID.
     *
     * @param imsi UE IMSI.
     * @param gtpTeid Explicit X2-U/S1-U GTP TEID to register in m_x2uTeidInfoMap.
     * @param completeHandover If true, also complete handover to CONNECTED_NORMALLY.
     * @param outOldX2apId Output source X2AP ID for optional HandoverCancel.
     * @return Allocated target C-RNTI.
     */
    uint16_t AdmitHandoverUe(uint64_t imsi,
                             uint32_t gtpTeid,
                             bool completeHandover,
                             uint16_t& outOldX2apId)
    {
        outOldX2apId = nextX2apId++;
        NrEpcX2SapUser::HandoverRequestParams hoReq{};
        hoReq.oldGnbUeX2apId = outOldX2apId;
        hoReq.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
        hoReq.sourceCellId = 99;
        hoReq.targetCellId = 1;
        hoReq.mmeUeS1apId = imsi;

        NrEpcX2Sap::ErabToBeSetupItem item{};
        item.erabId = 1;
        item.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
        item.dlForwarding = false;
        item.transportLayerAddress = Ipv4Address("10.0.0.1");
        item.gtpTeid = gtpTeid;
        hoReq.bearers.push_back(item);

        gnbRrc->GetEpcX2SapUser()->RecvHandoverRequest(hoReq);
        const uint16_t targetRnti = x2Spy.lastNewGnbUeX2apId;

        if (completeHandover)
        {
            NrEpcX2SapUser::SnStatusTransferParams snParams{};
            snParams.oldGnbUeX2apId = outOldX2apId;
            snParams.newGnbUeX2apId = targetRnti;
            snParams.sourceCellId = 99;
            snParams.targetCellId = 1;
            NrEpcX2Sap::ErabsSubjectToStatusTransferItem st{};
            st.erabId = 1;
            st.dlPdcpSn = 0;
            st.ulPdcpSn = 0;
            snParams.erabsSubjectToStatusTransferList.push_back(st);
            gnbRrc->GetEpcX2SapUser()->RecvSnStatusTransfer(snParams);

            NrRrcSap::RrcConnectionReconfigurationCompleted hoComp{};
            hoComp.rrcTransactionIdentifier = 0;
            gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(targetRnti,
                                                                                       hoComp);
            Simulator::ScheduleNow([this, targetRnti]() {
                NrEpcGnbS1SapUser::PathSwitchRequestAcknowledgeParameters ack{};
                ack.rnti = targetRnti;
                gnbRrc->GetS1SapUser()->PathSwitchRequestAcknowledge(ack);
            });
        }
        return targetRnti;
    }

    /**
     * @brief Dispose all ns-3 objects owned or retained by this harness before spies unwind.
     */
    ~RrcDispGnbHarness()
    {
        if (gnbRrc)
        {
            for (const auto& [rnti, ueMgr] : gnbRrc->GetUeMap())
            {
                if (!ueMgr)
                {
                    continue;
                }
                for (const auto& [drbId, drb] : ueMgr->GetDrbMap())
                {
                    if (drb)
                    {
                        if (drb->m_pdcp)
                        {
                            drb->m_pdcp->Dispose();
                        }
                        if (drb->m_rlc)
                        {
                            drb->m_rlc->Dispose();
                        }
                    }
                }
                PointerValue srb1Val;
                ueMgr->GetAttribute("Srb1", srb1Val);
                if (auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>())
                {
                    if (srb1->m_pdcp)
                    {
                        srb1->m_pdcp->Dispose();
                    }
                    if (srb1->m_rlc)
                    {
                        srb1->m_rlc->Dispose();
                    }
                }
                if (auto srb0 = ueMgr->GetSrb0())
                {
                    if (srb0->m_rlc)
                    {
                        srb0->m_rlc->Dispose();
                    }
                }
                ueMgr->Dispose();
            }
            gnbRrc->Dispose();
            gnbRrc = nullptr;
        }
        for (auto& obj : retainedObjects)
        {
            if (obj)
            {
                obj->Dispose();
            }
        }
        retainedObjects.clear();
        if (bwp)
        {
            bwp->Dispose();
            bwp = nullptr;
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Spy NrUeRrcSapUser that completes SRB0/SRB1 setup with safe spy SAP users.
 */
class RrcDispSpyUeRrcSapUser : public NrUeRrcSapUser
{
  public:
    void Setup(SetupParameters /*params*/) override
    {
        if (ueRrcSapProvider)
        {
            NrUeRrcSapProvider::CompleteSetupParameters csup{};
            csup.srb0SapUser = &srb0Spy;
            csup.srb1SapUser = &srb1Spy;
            ueRrcSapProvider->CompleteSetup(csup);
        }
    }

    void SendRrcConnectionRequest(RrcConnectionRequest /*msg*/) override
    {
    }

    void SendRrcConnectionSetupCompleted(RrcConnectionSetupCompleted /*msg*/) override
    {
    }

    void SendRrcConnectionReconfigurationCompleted(
        RrcConnectionReconfigurationCompleted /*msg*/) override
    {
    }

    void SendRrcConnectionReestablishmentRequest(
        RrcConnectionReestablishmentRequest /*msg*/) override
    {
    }

    void SendRrcConnectionReestablishmentComplete(
        RrcConnectionReestablishmentComplete /*msg*/) override
    {
    }

    void SendMeasurementReport(MeasurementReport /*msg*/) override
    {
    }

    void SendIdealUeContextRemoveRequest(uint16_t /*rnti*/) override
    {
    }

    void SendIdealBwpSwitchIndication(uint16_t /*rnti*/, uint8_t /*bwpId*/) override
    {
    }

    NrUeRrcSapProvider* ueRrcSapProvider{nullptr}; ///< Target NrUeRrc SAP provider
    RrcDispStubRlcSapUser srb0Spy;                 ///< Safe SRB0 RLC SAP user spy
    RrcDispSpyPdcpSapUser srb1Spy;                 ///< Safe SRB1 PDCP SAP user spy
};

/**
 * @ingroup tests
 * @brief Spy NrAsSapUser forwarding optionally to real NrEpcUeNas while counting RecvData.
 */
class RrcDispSpyAsSapUser : public NrAsSapUser
{
  public:
    void NotifyConnectionSuccessful() override
    {
        if (inner)
        {
            inner->NotifyConnectionSuccessful();
        }
    }

    void NotifyConnectionFailed() override
    {
        if (inner)
        {
            inner->NotifyConnectionFailed();
        }
    }

    void NotifyConnectionReleased() override
    {
        ++connectionReleasedCount;
        if (inner)
        {
            inner->NotifyConnectionReleased();
        }
    }

    void DeactivateQosFlow(uint8_t qfi) override
    {
        if (inner)
        {
            inner->DeactivateQosFlow(qfi);
        }
    }

    void RecvData(Ptr<Packet> packet, uint8_t qfi) override
    {
        ++totalRecvDataCount;
        if (recordPostWindow)
        {
            ++postWindowRecvDataCount;
            ++postWindowRecvDataByQfi[qfi];
        }
        if (inner)
        {
            inner->RecvData(packet, qfi);
        }
    }

    NrAsSapUser* inner{nullptr};                       ///< Optional real NrEpcUeNas AS SAP user
    bool recordPostWindow{false};                      ///< True after release/dispose trigger
    uint32_t connectionReleasedCount{0};               ///< NotifyConnectionReleased count
    uint32_t totalRecvDataCount{0};                    ///< Total DL data packets received
    uint32_t postWindowRecvDataCount{0};               ///< Post-window DL data packets received
    std::map<uint8_t, uint32_t> postWindowRecvDataByQfi; ///< Post-window DL packets per QFI
};

/**
 * @ingroup tests
 * @brief Lightweight standalone NrUeRrc harness with RAII cleanup before stack spies unwind.
 */
struct RrcDispUeHarness
{
    MockPdcpWrapCphySapProvider cphyStub;     ///< Mock UE CPHY SAP provider
    MockPdcpWrapCmacSapProvider cmacStub;     ///< Mock UE CMAC SAP provider
    MockPdcpWrapCcmRrcSapProvider ccmStub;    ///< Mock UE CCM SAP provider
    RrcDispSpyMacSapProvider macSpy;          ///< UE MAC SAP spy recording BSRs by (rnti, lcid)
    RrcDispSpyUeRrcSapUser rrcUserSpy;        ///< UE RRC SAP user spy completing SRB1 setup
    RrcDispSpyAsSapUser asSpy;                ///< UE AS SAP user spy (optionally wrapping NAS)

    Ptr<NrUeRrc> ueRrc;                       ///< NrUeRrc under test
    Ptr<NrEpcUeNas> nas;                      ///< Optional real NrEpcUeNas for Release/RLF
    std::vector<Ptr<Object>> retainedObjects; ///< Objects kept alive & disposed cleanly in RAII

    /**
     * @brief Configure deterministic RLC/PDCP timers and initialize standalone NrUeRrc.
     *
     * @param useNtnRlcAm If true, AM DRBs instantiate NrNtnRlcAm instead of NrRlcAm.
     * @param attachRealNas If true, wire a real NrEpcUeNas behind asSpy.
     */
    void Init(bool useNtnRlcAm, bool attachRealNas)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
        Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(MilliSeconds(30)));
        Config::SetDefault("ns3::NrPdcp::DiscardTimer", TimeValue(MilliSeconds(40)));
        Config::SetDefault("ns3::NrRlcTm::BufferStatusReportTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrRlcAm::BufferStatusReportTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(20)));
        Config::SetDefault("ns3::NrRlcAm::ReorderingTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrRlcAm::PollPdu", UintegerValue(1));
        Config::SetDefault("ns3::NrNtnRlcAm::BufferStatusReportTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrNtnRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(25)));
        Config::SetDefault("ns3::NrNtnRlcAm::ReassemblyTimer", TimeValue(MilliSeconds(20)));
        Config::SetDefault("ns3::NrNtnRlcAm::PollPdu", UintegerValue(1));
        Config::SetDefault("ns3::NrRlcUm::BufferStatusReportTimer", TimeValue(MilliSeconds(15)));
        Config::SetDefault("ns3::NrRlcUm::ReorderingTimer", TimeValue(MilliSeconds(20)));

        macSpy.trackMembership = false;

        ueRrc = CreateObject<NrUeRrc>();
        ueRrc->SetUseRlcSm(false);
        ueRrc->SetAttribute("UseNtnRlcAm", BooleanValue(useNtnRlcAm));
        ueRrc->SetAttribute("EnableRachLessHandover", BooleanValue(false));
        ueRrc->InitializeSap();
        ueRrc->SetNrCcmRrcSapProvider(&ccmStub);
        ueRrc->SetNrMacSapProvider(&macSpy);
        ueRrc->SetNrUeCphySapProvider(&cphyStub, 0);
        ueRrc->SetNrUeCmacSapProvider(&cmacStub, 0);
        rrcUserSpy.ueRrcSapProvider = ueRrc->GetNrUeRrcSapProvider();
        ueRrc->SetNrUeRrcSapUser(&rrcUserSpy);

        if (attachRealNas)
        {
            nas = CreateObject<NrEpcUeNas>();
            nas->SetImsi(1);
            nas->SetAsSapProvider(ueRrc->GetAsSapProvider());
            nas->SetForwardUpCallback(MakeBoundCallback(+[](int*, Ptr<Packet>, uint16_t) {},
                                                        static_cast<int*>(nullptr)));
            asSpy.inner = nas->GetAsSapUser();
        }
        ueRrc->SetAsSapUser(&asSpy);
        ueRrc->SetImsi(1);
        ueRrc->InitializeSrb0();
    }

    /**
     * @brief Schedule attach to CONNECTED_NORMALLY with SRB1, DRB 3 (QFI 1), and DRB 4 (QFI 3).
     *
     * @param drb3IsAm True for RLC AM on DRB 3, false for RLC UM_BI_DIRECTIONAL.
     * @param drb4IsAm True for RLC AM on DRB 4, false for RLC UM_BI_DIRECTIONAL.
     */
    void ScheduleAttachWithTwoDrbs(bool drb3IsAm, bool drb4IsAm)
    {
        Simulator::Schedule(MilliSeconds(1), [this]() {
            if (nas)
            {
                nas->Connect(1, 100);
            }
            else
            {
                ueRrc->GetAsSapProvider()->ForceCampedOnGnb(1, 100);
                ueRrc->GetAsSapProvider()->Connect();
            }

            NrRrcSap::MasterInformationBlock mib{};
            mib.dlBandwidth = 25;
            mib.numerology = 0;
            ueRrc->GetNrUeCphySapUser(0)->RecvMasterInformationBlock(1, 100, mib);

            NrRrcSap::SystemInformation si{};
            si.haveSib2 = true;
            si.sib2.freqInfo.ulCarrierFreq = 100;
            si.sib2.freqInfo.ulBandwidth = 25;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.preambleInfo.numberOfRaPreambles =
                52;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.preambleTransMax =
                10;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
                .raResponseWindowSize = 10;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.txFailParam.connEstFailCount = 2;
            si.sib2.radioResourceConfigCommon.pdschConfigCommon.referenceSignalPower = 0;
            ueRrc->GetNrUeRrcSapProvider()->RecvSystemInformation(si);
        });

        Simulator::Schedule(MilliSeconds(2), [this]() {
            ueRrc->GetNrUeCmacSapUser(0)->SetTemporaryCellRnti(11);
            ueRrc->GetNrUeCmacSapUser(0)->NotifyRandomAccessSuccessful();
        });

        Simulator::Schedule(MilliSeconds(3), [this]() {
            NrRrcSap::RrcConnectionSetup setup{};
            setup.rrcTransactionIdentifier = 1;
            NrRrcSap::SrbToAddMod srb1{};
            srb1.srbIdentity = 1;
            srb1.logicalChannelConfig.priority = 1;
            srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
            srb1.logicalChannelConfig.prioritizedBitRateKbps = 100;
            srb1.logicalChannelConfig.bucketSizeDurationMs = 100;
            srb1.logicalChannelConfig.logicalChannelGroup = 0;
            setup.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);
            ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionSetup(setup);
        });

        Simulator::Schedule(MilliSeconds(4), [this, drb3IsAm, drb4IsAm]() {
            NrRrcSap::RrcConnectionReconfiguration reconf{};
            reconf.rrcTransactionIdentifier = 2;
            reconf.haveRadioResourceConfigDedicated = true;

            NrRrcSap::DrbToAddMod drb3{};
            drb3.qosFlowIdentity = 1;
            drb3.drbIdentity = 3;
            drb3.logicalChannelIdentity = 3;
            drb3.rlcConfig.choice =
                drb3IsAm ? NrRrcSap::RlcConfig::AM : NrRrcSap::RlcConfig::UM_BI_DIRECTIONAL;
            drb3.logicalChannelConfig.priority = 5;
            drb3.logicalChannelConfig.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            drb3.logicalChannelConfig.bucketSizeDurationMs = 1000;
            drb3.logicalChannelConfig.logicalChannelGroup = 1;
            reconf.radioResourceConfigDedicated.drbToAddModList.push_back(drb3);

            NrRrcSap::DrbToAddMod drb5{};
            drb5.qosFlowIdentity = 3;
            drb5.drbIdentity = 5;
            drb5.logicalChannelIdentity = 5;
            drb5.rlcConfig.choice =
                drb4IsAm ? NrRrcSap::RlcConfig::AM : NrRrcSap::RlcConfig::UM_BI_DIRECTIONAL;
            drb5.logicalChannelConfig.priority = 6;
            drb5.logicalChannelConfig.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            drb5.logicalChannelConfig.bucketSizeDurationMs = 1000;
            drb5.logicalChannelConfig.logicalChannelGroup = 1;
            reconf.radioResourceConfigDedicated.drbToAddModList.push_back(drb5);

            ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(reconf);
        });
    }

    /**
     * @brief Retrieve a DRB entry by DRB identity from ueRrc DataRadioBearerMap.
     *
     * @param drbId DRB identity (e.g. 3 or 4).
     * @return Matching NrDataRadioBearerInfo or nullptr if absent.
     */
    Ptr<NrDataRadioBearerInfo> GetDrb(uint8_t drbId) const
    {
        if (!ueRrc)
        {
            return nullptr;
        }
        ObjectMapValue drbMapVal;
        ueRrc->GetAttribute("DataRadioBearerMap", drbMapVal);
        for (auto it = drbMapVal.Begin(); it != drbMapVal.End(); ++it)
        {
            if (it->first == drbId)
            {
                return DynamicCast<NrDataRadioBearerInfo>(it->second);
            }
        }
        return nullptr;
    }

    /**
     * @brief Retrieve current SRB1 from ueRrc.
     *
     * @return Active NrSignalingRadioBearerInfo for SRB1, or nullptr.
     */
    Ptr<NrSignalingRadioBearerInfo> GetSrb1() const
    {
        if (!ueRrc)
        {
            return nullptr;
        }
        PointerValue srb1Val;
        ueRrc->GetAttribute("Srb1", srb1Val);
        return srb1Val.Get<NrSignalingRadioBearerInfo>();
    }

    /**
     * @brief Dispose all active and retained ns-3 objects before stack spies unwind.
     */
    ~RrcDispUeHarness()
    {
        if (ueRrc)
        {
            ObjectMapValue drbMapVal;
            ueRrc->GetAttribute("DataRadioBearerMap", drbMapVal);
            for (auto it = drbMapVal.Begin(); it != drbMapVal.End(); ++it)
            {
                if (auto info = DynamicCast<NrDataRadioBearerInfo>(it->second))
                {
                    if (info->m_pdcp)
                    {
                        info->m_pdcp->Dispose();
                    }
                    if (info->m_rlc)
                    {
                        info->m_rlc->Dispose();
                    }
                }
            }
            if (auto srb1 = GetSrb1())
            {
                if (srb1->m_pdcp)
                {
                    srb1->m_pdcp->Dispose();
                }
                if (srb1->m_rlc)
                {
                    srb1->m_rlc->Dispose();
                }
            }
            PointerValue srb0Val;
            ueRrc->GetAttribute("Srb0", srb0Val);
            if (auto srb0 = srb0Val.Get<NrSignalingRadioBearerInfo>())
            {
                if (srb0->m_rlc)
                {
                    srb0->m_rlc->Dispose();
                }
            }
        }
        for (auto& obj : retainedObjects)
        {
            if (obj)
            {
                obj->Dispose();
            }
        }
        retainedObjects.clear();
        if (nas)
        {
            nas->Dispose();
            nas = nullptr;
        }
        if (ueRrc)
        {
            ueRrc->Dispose();
            ueRrc = nullptr;
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 Sec. 5.3.5.5.2 & 5.3.8.3, TS 38.322 Sec. 5.1.3, and
 *        TS 38.323 Sec. 5.1.3 RLC/PDCP bearer disposal across gNB RRC, UE RRC, and
 *        NrRadioBearerInfo:
 *        1. NrRadioBearerInfo::DoDispose() disposes owned m_pdcp and m_rlc and cancels timers.
 *        2. NrGnbRrc::RemoveUe() disposes NrUeManager and its SRB0/SRB1/DRB RLC and PDCP
 *           entities across NrRlcAm, NrNtnRlcAm, and NrRlcUm, preventing zombie BSR timers
 *           into BwpManagerGnb::GetBwpIndex() and zombie PDCP reordering UAFs.
 *        3. NrGnbRrc::RemoveUe() invokes NrUeManager::DoDispose() so m_x2uTeidInfoMap entries
 *           are erased for both HANDOVER_JOINING and post-HO CONNECTED_NORMALLY UEs, preventing
 *           nullptr SIGSEGV and cross-UE TEID hijacking in NrGnbRrc::DoRecvUeData().
 *        4. NrUeManager::DoDispose() disposes SRB0, SRB1, and all DRB RLC/PDCP entities.
 *        5. NrUeManager::ReleaseDataRadioBearer() disposes released DRB RLC/PDCP entities
 *           without disturbing sibling DRBs.
 *        6. NrUeRrc::DisposeOldSrb1() disposes old SRB1 RLC/PDCP entities after handover.
 *        7. NrUeRrc drbToReleaseList disposes released DRB RLC/PDCP entities across AM, NTN-AM,
 *           and UM without disturbing sibling DRBs.
 *        8. NrUeRrc::LeaveConnectedMode() disposes DRBs and defers SRB1 disposal so synchronous
 *           call stacks through NrRlcAm::DoReceivePdu -> NrPdcp::DoReceivePdu unwind cleanly
 *           before DisposeOldSrb1() cancels all SRB1 timers (including timers re-armed during
 *           unwind), and handles RrcConnectionRelease and double-call ForceRadioLinkFailure.
 *        9. Real unguarded BwpManagerGnb + NrGnbMac + NrMacSchedulerTdmaRR + NrGnbRrcProtocolReal
 *           + NrUeRrc + NrEpcUeNas integration check (runs once Parts 1-8 pass).
 */
class NrRrcBearerDisposalLifecycleTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrRrcBearerDisposalLifecycleTestCase()
        : TestCase("3GPP TS 38.331 38.322 38.323 RLC and PDCP bearer disposal on gNB and UE "
                   "release, X2-U TEID cleanup, and synchronous SRB1 unwind safety")
    {
    }

  private:
    /**
     * @brief Part 1: Verify NrRadioBearerInfo::DoDispose() disposes owned m_rlc and m_pdcp
     *        for both NrDataRadioBearerInfo (AM, NTN-AM, UM) and NrSignalingRadioBearerInfo
     *        (SRB1 AM+PDCP and SRB0 TM).
     */
    void VerifyRadioBearerInfoDispose()
    {
        struct CaseSpec
        {
            std::string label;
            bool isSrb{false};
            bool hasPdcp{true};
            TypeId rlcTid;
        };

        const std::vector<CaseSpec> specs = {
            {"[Part 1: DRB-AM] ", false, true, NrRlcAm::GetTypeId()},
            {"[Part 1: DRB-NTN-AM] ", false, true, NrNtnRlcAm::GetTypeId()},
            {"[Part 1: DRB-UM] ", false, true, NrRlcUm::GetTypeId()},
            {"[Part 1: SRB1-AM] ", true, true, NrRlcAm::GetTypeId()},
            {"[Part 1: SRB0-TM] ", true, false, NrRlcTm::GetTypeId()},
        };

        for (const auto& spec : specs)
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(MilliSeconds(30)));
            Config::SetDefault("ns3::NrPdcp::DiscardTimer", TimeValue(MilliSeconds(40)));
            Config::SetDefault("ns3::NrRlcTm::BufferStatusReportTimer",
                               TimeValue(MilliSeconds(15)));
            Config::SetDefault("ns3::NrRlcAm::BufferStatusReportTimer",
                               TimeValue(MilliSeconds(15)));
            Config::SetDefault("ns3::NrRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(20)));
            Config::SetDefault("ns3::NrRlcAm::ReorderingTimer", TimeValue(MilliSeconds(15)));
            Config::SetDefault("ns3::NrRlcAm::PollPdu", UintegerValue(1));
            Config::SetDefault("ns3::NrNtnRlcAm::BufferStatusReportTimer",
                               TimeValue(MilliSeconds(15)));
            Config::SetDefault("ns3::NrNtnRlcAm::PollRetransmitTimer",
                               TimeValue(MilliSeconds(25)));
            Config::SetDefault("ns3::NrNtnRlcAm::ReassemblyTimer", TimeValue(MilliSeconds(20)));
            Config::SetDefault("ns3::NrNtnRlcAm::PollPdu", UintegerValue(1));
            Config::SetDefault("ns3::NrRlcUm::BufferStatusReportTimer",
                               TimeValue(MilliSeconds(15)));
            Config::SetDefault("ns3::NrRlcUm::ReorderingTimer", TimeValue(MilliSeconds(20)));

            RrcDispSpyMacSapProvider macSpy;
            macSpy.trackMembership = false;
            RrcDispSpyPdcpSapUser pdcpSpy;
            RrcDispStubRlcSapUser rlcUserStub;

            Ptr<NrRadioBearerInfo> bearer;
            Ptr<NrRlc> obsRlc;
            Ptr<NrPdcp> obsPdcp;
            bool txBufEmptyRightAfterDispose = false;

            {
                PdcpHoCleanupGuard cleanup;
                cleanup.extraCleanup = [&]() {
                    if (obsPdcp)
                    {
                        obsPdcp->Dispose();
                        obsPdcp = nullptr;
                    }
                    if (obsRlc)
                    {
                        obsRlc->Dispose();
                        obsRlc = nullptr;
                    }
                    if (bearer)
                    {
                        bearer->Dispose();
                        bearer = nullptr;
                    }
                };

                if (spec.isSrb)
                {
                    bearer = CreateObject<NrSignalingRadioBearerInfo>();
                }
                else
                {
                    bearer = CreateObject<NrDataRadioBearerInfo>();
                }

                ObjectFactory fac;
                fac.SetTypeId(spec.rlcTid);
                obsRlc = fac.Create()->GetObject<NrRlc>();
                obsRlc->SetRnti(1);
                obsRlc->SetLcId(spec.hasPdcp ? (spec.isSrb ? 1 : 3) : 0);
                obsRlc->SetNrMacSapProvider(&macSpy);
                bearer->m_rlc = obsRlc;

                if (spec.hasPdcp)
                {
                    obsPdcp = CreateObject<NrPdcp>();
                    obsPdcp->SetRnti(1);
                    obsPdcp->SetLcId(spec.isSrb ? 1 : 3);
                    obsPdcp->SetNrPdcpSapUser(&pdcpSpy);
                    obsPdcp->SetNrRlcSapProvider(obsRlc->GetNrRlcSapProvider());
                    obsRlc->SetNrRlcSapUser(obsPdcp->GetNrRlcSapUser());
                    bearer->m_pdcp = obsPdcp;
                }
                else
                {
                    obsRlc->SetNrRlcSapUser(&rlcUserStub);
                }

                Simulator::Schedule(MilliSeconds(2), [&]() {
                    RrcDispArmBearerTimers(obsRlc,
                                           obsPdcp,
                                           1,
                                           spec.hasPdcp ? (spec.isSrb ? 1 : 3) : 0);
                });

                Simulator::Schedule(MilliSeconds(5), [&]() {
                    bearer->Dispose();
                    if (obsPdcp)
                    {
                        txBufEmptyRightAfterDispose = obsPdcp->GetBufferedTxSdus().empty();
                    }
                    macSpy.recordPostWindow = true;
                    pdcpSpy.recordPostWindow = true;
                });

                Simulator::Stop(MilliSeconds(100));
                Simulator::Run();

                NS_TEST_EXPECT_MSG_EQ(
                    obsRlc->GetNrRlcSapProvider(),
                    nullptr,
                    spec.label + "NrRadioBearerInfo::Dispose() must dispose m_rlc (null "
                                 "NrRlcSapProvider)");
                NS_TEST_EXPECT_MSG_EQ(
                    obsRlc->GetNrMacSapUser(),
                    nullptr,
                    spec.label + "NrRadioBearerInfo::Dispose() must dispose m_rlc (null "
                                 "NrMacSapUser)");
                NS_TEST_EXPECT_MSG_EQ(
                    macSpy.postWindowBsrCount,
                    0u,
                    spec.label + "NrRadioBearerInfo::Dispose() must cancel all pending RLC "
                                 "BSR/poll/reordering timers");

                if (spec.hasPdcp)
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        obsPdcp->GetNrPdcpSapProvider(),
                        nullptr,
                        spec.label + "NrRadioBearerInfo::Dispose() must dispose m_pdcp (null "
                                     "NrPdcpSapProvider)");
                    NS_TEST_EXPECT_MSG_EQ(
                        obsPdcp->GetNrRlcSapUser(),
                        nullptr,
                        spec.label + "NrRadioBearerInfo::Dispose() must dispose m_pdcp (null "
                                     "NrRlcSapUser)");
                    NS_TEST_EXPECT_MSG_EQ(
                        pdcpSpy.postWindowCount,
                        0u,
                        spec.label + "NrRadioBearerInfo::Dispose() must cancel pending PDCP "
                                     "m_reorderingTimer");
                    NS_TEST_EXPECT_MSG_EQ(
                        txBufEmptyRightAfterDispose,
                        true,
                        spec.label + "NrRadioBearerInfo::Dispose() must immediately clear PDCP "
                                     "TX buffer and cancel m_txDiscardTimer");
                }
            }
        }
    }

    /**
     * @brief Part 2: Verify NrGnbRrc::RemoveUe() disposes NrUeManager and all owned SRB0/SRB1/DRB
     *        RLC and PDCP entities across AM, NTN-AM, and UM bearers without disturbing sibling
     *        UEs.
     */
    void VerifyGnbRemoveUeDisposesBearers()
    {
        struct CaseSpec
        {
            std::string label;
            NrGnbRrc::NrQosFlowToRlcMapping_t mapping;
            bool releaseViaSendRrcConnRelease{false};
        };

        const std::vector<CaseSpec> specs = {
            {"[Part 2: RemoveUe AM] ", NrGnbRrc::RLC_AM_ALWAYS, false},
            {"[Part 2: RemoveUe NTN-AM] ", NrGnbRrc::RLC_NTN_AM_ALWAYS, true},
            {"[Part 2: RemoveUe UM] ", NrGnbRrc::RLC_UM_ALWAYS, false},
        };

        for (const auto& spec : specs)
        {
            RrcDispGnbHarness h;
            h.Init(spec.mapping);

            uint32_t ulDrbForRemovedUeCount = 0;
            h.gnbRrc->SetForwardUpCallback(MakeBoundCallback(
                +[](std::pair<Ptr<NrGnbRrc>, uint32_t*> ctx, Ptr<Packet> p) {
                    NrQosFlowTag tag;
                    if (p && p->PeekPacketTag(tag))
                    {
                        if (!ctx.first->HasUeManager(tag.GetRnti()))
                        {
                            ++(*ctx.second);
                        }
                    }
                },
                std::make_pair(h.gnbRrc, &ulDrbForRemovedUeCount)));

            uint16_t rntiA = 0;
            uint16_t rntiB = 0;
            Ptr<NrUeManager> obsUeMgr;
            Ptr<NrRlc> obsSrb0Rlc;
            Ptr<NrRlc> obsSrb1Rlc;
            Ptr<NrPdcp> obsSrb1Pdcp;
            Ptr<NrRlc> obsDrbRlc;
            Ptr<NrPdcp> obsDrbPdcp;
            bool drbTxBufEmptyRightAfterRemove = false;

            Simulator::Schedule(MilliSeconds(2), [&]() {
                rntiA = h.AttachUeWithDrbs(1001, 1);
                rntiB = h.AttachUeWithDrbs(1002, 1);
            });

            // t = 6 ms: arm timers on SRB0, SRB1, and DRB 3 of UE A. Retain Ptr handles so
            // TDD Red never suffers heap UAF when undisposed timers expire.
            Simulator::Schedule(MilliSeconds(6), [&]() {
                obsUeMgr = h.gnbRrc->GetUeManager(rntiA);
                NS_ASSERT(obsUeMgr != nullptr);
                h.retainedObjects.push_back(obsUeMgr);

                if (auto srb0 = obsUeMgr->GetSrb0())
                {
                    obsSrb0Rlc = srb0->m_rlc;
                    h.retainedObjects.push_back(obsSrb0Rlc);
                    RrcDispArmBearerTimers(obsSrb0Rlc, nullptr, rntiA, 0);
                }

                PointerValue srb1Val;
                obsUeMgr->GetAttribute("Srb1", srb1Val);
                if (auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>())
                {
                    obsSrb1Rlc = srb1->m_rlc;
                    obsSrb1Pdcp = srb1->m_pdcp;
                    h.retainedObjects.push_back(obsSrb1Rlc);
                    h.retainedObjects.push_back(obsSrb1Pdcp);
                    RrcDispArmBearerTimers(obsSrb1Rlc, obsSrb1Pdcp, rntiA, 1);
                }

                auto drbIt = obsUeMgr->GetDrbMap().find(3);
                NS_ASSERT(drbIt != obsUeMgr->GetDrbMap().end());
                obsDrbRlc = drbIt->second->m_rlc;
                obsDrbPdcp = drbIt->second->m_pdcp;
                h.retainedObjects.push_back(obsDrbRlc);
                h.retainedObjects.push_back(obsDrbPdcp);
                RrcDispArmBearerTimers(obsDrbRlc, obsDrbPdcp, rntiA, 3);
            });

            // t = 10 ms: trigger RemoveUe(rntiA).
            Simulator::Schedule(MilliSeconds(10), [&]() {
                if (spec.releaseViaSendRrcConnRelease)
                {
                    h.gnbRrc->GetUeManager(rntiA)->SendRrcConnectionRelease();
                }
                else
                {
                    h.gnbRrc->GetNrGnbRrcSapProvider()->RecvIdealUeContextRemoveRequest(rntiA);
                }
            });

            // t = 11 ms: sample immediate PDCP TX buffer clearance (before 40 ms DiscardTimer),
            // start post-release observation, and verify sibling UE B stays live.
            Simulator::Schedule(MilliSeconds(11), [&]() {
                drbTxBufEmptyRightAfterRemove = obsDrbPdcp->GetBufferedTxSdus().empty();
                h.macSpy.recordPostWindow = true;
                h.rrcUserSpy.srb1Spy.recordPostWindow = true;

                auto drbB = h.gnbRrc->GetUeManager(rntiB)->GetDrbMap().at(3);
                NrPdcpSapProvider::TransmitPdcpSduParameters sdu{};
                sdu.pdcpSdu = Create<Packet>(60);
                sdu.rnti = rntiB;
                sdu.lcid = 3;
                drbB->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(sdu);
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(h.gnbRrc->HasUeManager(rntiA),
                                  false,
                                  spec.label + "UE A must be removed from m_ueMap");
            NS_TEST_EXPECT_MSG_EQ(
                obsSrb0Rlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label + "RemoveUe() must dispose SRB0 NrRlcTm (null NrRlcSapProvider)");
            NS_TEST_EXPECT_MSG_EQ(
                obsSrb1Rlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label + "RemoveUe() must dispose SRB1 NrRlcAm (null NrRlcSapProvider)");
            NS_TEST_EXPECT_MSG_EQ(
                obsSrb1Pdcp->GetNrPdcpSapProvider(),
                nullptr,
                spec.label + "RemoveUe() must dispose SRB1 NrPdcp (null NrPdcpSapProvider)");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrbRlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label + "RemoveUe() must dispose DRB NrRlc (null NrRlcSapProvider)");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrbPdcp->GetNrPdcpSapProvider(),
                nullptr,
                spec.label + "RemoveUe() must dispose DRB NrPdcp (null NrPdcpSapProvider)");
            NS_TEST_EXPECT_MSG_EQ(
                h.macSpy.bsrForRemovedUeCount,
                0u,
                spec.label + "No zombie RLC timer (BSR/poll/reordering) may emit a BSR for "
                             "removed RNTI (would assert BwpManagerGnb::GetBwpIndex Unknown UE)");
            NS_TEST_EXPECT_MSG_EQ(
                ulDrbForRemovedUeCount,
                0u,
                spec.label + "No zombie DRB NrPdcp::m_reorderingTimer may deliver an UL SDU into "
                             "freed NrUeManager::DoReceivePdcpSdu");
            NS_TEST_EXPECT_MSG_EQ(
                h.rrcUserSpy.srb1Spy.postWindowByRnti[rntiA],
                0u,
                spec.label + "No zombie SRB1 NrPdcp::m_reorderingTimer may deliver an UL SDU "
                             "after RemoveUe (would UAF deleted srb1SapUser)");
            NS_TEST_EXPECT_MSG_EQ(
                drbTxBufEmptyRightAfterRemove,
                true,
                spec.label + "DRB NrPdcp TX buffer must be cleared immediately by RemoveUe()");
            const uint32_t siblingBsrCount = h.macSpy.postWindowActiveBsrByLc[{rntiB, 3}];
            NS_TEST_EXPECT_MSG_GT(
                siblingBsrCount,
                0u,
                spec.label + "Sibling UE B must remain active and emit BSRs after UE A release");
        }
    }

    /**
     * @brief Part 3: Verify NrGnbRrc::RemoveUe() erases m_x2uTeidInfoMap entries via
     *        NrUeManager::DoDispose() for both HANDOVER_JOINING (RecvHandoverCancel) and
     *        post-HO CONNECTED_NORMALLY releases, preventing nullptr SIGSEGV and cross-UE
     *        X2-U forwarding hijacking in DoRecvUeData().
     */
    void VerifyGnbRemoveUeErasesX2uTeidMap()
    {
        RrcDispGnbHarness h;
        h.Init(NrGnbRrc::RLC_AM_ALWAYS);

        uint32_t x2DropCount = 0;
        std::vector<uint32_t> droppedTeids;
        bool connected = h.gnbRrc->TraceConnectWithoutContext(
            "X2DataForwardingDrop",
            MakeBoundCallback(
                +[](std::pair<uint32_t*, std::vector<uint32_t>*> out,
                    uint16_t,
                    uint16_t,
                    uint32_t teid,
                    Ptr<const Packet>) {
                    ++(*out.first);
                    out.second->push_back(teid);
                },
                std::make_pair(&x2DropCount, &droppedTeids)));
        NS_TEST_ASSERT_MSG_EQ(connected,
                              true,
                              "[Part 3] Must connect X2DataForwardingDrop trace");

        constexpr uint32_t kTeidJoining = 7777;
        constexpr uint32_t kTeidConnected = 8888;
        uint16_t rntiJoining = 0;
        uint16_t rntiConnected = 0;
        uint16_t oldX2apJoining = 0;
        uint16_t oldX2apConnected = 0;
        Ptr<NrPdcp> obsJoiningPdcp;
        Ptr<NrPdcp> obsConnectedPdcp;

        uint32_t emptyMapDropCount = 0;
        bool checkedEmptyMap = false;
        uint16_t reused1 = 0;
        uint16_t reused2 = 0;
        uint32_t reusedRntiDropCount = 0;

        // t = 2 ms: admit UE1 (HANDOVER_JOINING, TEID 7777) and UE2 (post-HO CONNECTED, TEID 8888).
        Simulator::Schedule(MilliSeconds(2), [&]() {
            rntiJoining = h.AdmitHandoverUe(2001, kTeidJoining, false, oldX2apJoining);
            rntiConnected = h.AdmitHandoverUe(2002, kTeidConnected, true, oldX2apConnected);
        });

        // t = 5 ms: retain NrUeManager handles (mirroring callers/observers that hold a
        // Ptr<NrUeManager> across RemoveUe() so Object::DoDelete() cannot mask missing
        // explicit Dispose()), then release both UEs through RemoveUe().
        Simulator::Schedule(MilliSeconds(5), [&]() {
            Ptr<NrUeManager> mgr1 = h.gnbRrc->GetUeManager(rntiJoining);
            Ptr<NrUeManager> mgr2 = h.gnbRrc->GetUeManager(rntiConnected);
            NS_ASSERT(mgr1 && mgr2);
            obsJoiningPdcp = mgr1->GetDrbMap().at(3)->m_pdcp;
            obsConnectedPdcp = mgr2->GetDrbMap().at(3)->m_pdcp;
            h.retainedObjects.push_back(mgr1);
            h.retainedObjects.push_back(mgr2);
            h.retainedObjects.push_back(obsJoiningPdcp);
            h.retainedObjects.push_back(obsConnectedPdcp);

            // Cancel UE1 while in HANDOVER_JOINING -> DoRecvHandoverCancel -> RemoveUe().
            NrEpcX2SapUser::HandoverCancelParams cancel{};
            cancel.oldGnbUeX2apId = oldX2apJoining;
            cancel.newGnbUeX2apId = rntiJoining;
            cancel.sourceCellId = 99;
            cancel.targetCellId = 1;
            cancel.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
            h.gnbRrc->GetEpcX2SapUser()->RecvHandoverCancel(cancel);

            // Release UE2 after handover completed -> SendRrcConnectionRelease -> RemoveUe().
            mgr2->SendRrcConnectionRelease();
        });

        // t = 10 ms (past 1 ms RntiReservationDuration):
        // Step 1: When Dispose() ran (Green), directly probe DoRecvUeData() while HasUeManager
        // is false (verifies zero nullptr SIGSEGV).
        // Step 2: Unconditionally wrap RNTI allocator so fresh UEs occupy the exact released
        // RNTIs (GetUeManager != nullptr -> zero SIGSEGV in Red), then send X2-U packets for
        // both stale TEIDs. Leaked m_x2uTeidInfoMap entries route to the new UEs and yield 0
        // drops; properly erased entries fire X2DataForwardingDrop twice.
        Simulator::Schedule(MilliSeconds(10), [&]() {
            const bool bothDisposed = (obsJoiningPdcp->GetNrPdcpSapProvider() == nullptr) &&
                                      (obsConnectedPdcp->GetNrPdcpSapProvider() == nullptr);
            if (bothDisposed)
            {
                checkedEmptyMap = true;
                x2DropCount = 0;
                for (uint32_t teid : {kTeidJoining, kTeidConnected})
                {
                    NrEpcX2SapUser::UeDataParams p{};
                    p.sourceCellId = 99;
                    p.targetCellId = 1;
                    p.gtpTeid = teid;
                    p.ueData = Create<Packet>(100);
                    h.gnbRrc->GetEpcX2SapUser()->RecvUeData(p);
                }
                emptyMapDropCount = x2DropCount;
            }

            // Advance 16-bit RNTI allocator from rntiConnected (2) around 65535 back to 1.
            for (uint32_t i = 0; i < 65533u; ++i)
            {
                const uint16_t tmp = h.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
                h.gnbRrc->GetUeManager(tmp)->SendRrcConnectionRelease();
            }
            reused1 = h.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
            reused2 = h.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();

            x2DropCount = 0;
            for (uint32_t teid : {kTeidJoining, kTeidConnected})
            {
                NrEpcX2SapUser::UeDataParams p{};
                p.sourceCellId = 99;
                p.targetCellId = 1;
                p.gtpTeid = teid;
                p.ueData = Create<Packet>(100);
                h.gnbRrc->GetEpcX2SapUser()->RecvUeData(p);
            }
            reusedRntiDropCount = x2DropCount;
        });

        Simulator::Stop(MilliSeconds(20));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rntiJoining, 1u, "[Part 3] Expected initial RNTI 1");
        NS_TEST_ASSERT_MSG_EQ(rntiConnected, 2u, "[Part 3] Expected initial RNTI 2");
        NS_TEST_ASSERT_MSG_EQ(reused1, rntiJoining, "[Part 3] RNTI 1 must be reused");
        NS_TEST_ASSERT_MSG_EQ(reused2, rntiConnected, "[Part 3] RNTI 2 must be reused");

        NS_TEST_EXPECT_MSG_EQ(
            obsJoiningPdcp->GetNrPdcpSapProvider(),
            nullptr,
            "[Part 3] RemoveUe() on HANDOVER_JOINING must dispose NrUeManager and DRB PDCP");
        NS_TEST_EXPECT_MSG_EQ(
            obsConnectedPdcp->GetNrPdcpSapProvider(),
            nullptr,
            "[Part 3] RemoveUe() on post-HO CONNECTED UE must dispose NrUeManager and DRB PDCP");
        NS_TEST_EXPECT_MSG_EQ(
            reusedRntiDropCount,
            2u,
            "[Part 3] Both stale X2-U TEIDs (HANDOVER_JOINING cancel and post-HO release) must "
            "be erased from m_x2uTeidInfoMap on RemoveUe() so DoRecvUeData() drops them instead "
            "of hitting nullptr SIGSEGV or hijacking a reused RNTI");
        if (checkedEmptyMap)
        {
            NS_TEST_EXPECT_MSG_EQ(
                emptyMapDropCount,
                2u,
                "[Part 3] DoRecvUeData() with HasUeManager==false must drop both stale TEIDs "
                "without nullptr SIGSEGV");
        }
    }

    /**
     * @brief Part 4: Verify NrUeManager::DoDispose() directly disposes SRB0, SRB1, and all DRB
     *        RLC/PDCP entities across AM, NTN-AM, and UM modes.
     */
    void VerifyUeManagerDirectDispose()
    {
        struct CaseSpec
        {
            std::string label;
            NrGnbRrc::NrQosFlowToRlcMapping_t mapping;
        };

        const std::vector<CaseSpec> specs = {
            {"[Part 4: NrUeManager::DoDispose AM] ", NrGnbRrc::RLC_AM_ALWAYS},
            {"[Part 4: NrUeManager::DoDispose NTN-AM] ", NrGnbRrc::RLC_NTN_AM_ALWAYS},
            {"[Part 4: NrUeManager::DoDispose UM] ", NrGnbRrc::RLC_UM_ALWAYS},
        };

        for (const auto& spec : specs)
        {
            RrcDispGnbHarness h;
            h.Init(spec.mapping);
            h.macSpy.trackMembership = false;
            RrcDispSpyPdcpSapUser safeDrbPdcpSpy;

            uint16_t rnti = 0;
            Ptr<NrRlc> obsSrb0Rlc;
            Ptr<NrRlc> obsSrb1Rlc;
            Ptr<NrPdcp> obsSrb1Pdcp;
            Ptr<NrRlc> obsDrbRlc;
            Ptr<NrPdcp> obsDrbPdcp;

            Simulator::Schedule(MilliSeconds(2), [&]() { rnti = h.AttachUeWithDrbs(3001, 1); });

            Simulator::Schedule(MilliSeconds(6), [&]() {
                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(rnti);
                NS_ASSERT(ueMgr != nullptr);

                obsSrb0Rlc = ueMgr->GetSrb0()->m_rlc;
                h.retainedObjects.push_back(obsSrb0Rlc);
                RrcDispArmBearerTimers(obsSrb0Rlc, nullptr, rnti, 0);

                PointerValue srb1Val;
                ueMgr->GetAttribute("Srb1", srb1Val);
                auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>();
                obsSrb1Rlc = srb1->m_rlc;
                obsSrb1Pdcp = srb1->m_pdcp;
                h.retainedObjects.push_back(obsSrb1Rlc);
                h.retainedObjects.push_back(obsSrb1Pdcp);
                RrcDispArmBearerTimers(obsSrb1Rlc, obsSrb1Pdcp, rnti, 1);

                auto drb3 = ueMgr->GetDrbMap().at(3);
                obsDrbRlc = drb3->m_rlc;
                obsDrbPdcp = drb3->m_pdcp;
                h.retainedObjects.push_back(obsDrbRlc);
                h.retainedObjects.push_back(obsDrbPdcp);
                RrcDispArmBearerTimers(obsDrbRlc, obsDrbPdcp, rnti, 3);

                // Guard DRB PDCP SAP user before calling ueMgr->Dispose() directly so that in
                // TDD Red (where NrUeManager::DoDispose deletes m_drbPdcpSapUser without
                // disposing obsDrbPdcp), the undisposed m_reorderingTimer records cleanly
                // instead of triggering heap UAF.
                obsDrbPdcp->SetNrPdcpSapUser(&safeDrbPdcpSpy);
            });

            Simulator::Schedule(MilliSeconds(10), [&]() {
                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(rnti);
                ueMgr->Dispose();
                h.macSpy.recordPostWindow = true;
                h.rrcUserSpy.srb1Spy.recordPostWindow = true;
                safeDrbPdcpSpy.recordPostWindow = true;
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                obsSrb0Rlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label << "NrUeManager::DoDispose() must dispose SRB0 NrRlcTm");
            NS_TEST_EXPECT_MSG_EQ(
                obsSrb1Rlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label << "NrUeManager::DoDispose() must dispose SRB1 NrRlcAm");
            NS_TEST_EXPECT_MSG_EQ(
                obsSrb1Pdcp->GetNrPdcpSapProvider(),
                nullptr,
                spec.label << "NrUeManager::DoDispose() must dispose SRB1 NrPdcp");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrbRlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label << "NrUeManager::DoDispose() must dispose DRB NrRlc");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrbPdcp->GetNrPdcpSapProvider(),
                nullptr,
                spec.label << "NrUeManager::DoDispose() must dispose DRB NrPdcp");
            NS_TEST_EXPECT_MSG_EQ(
                h.macSpy.postWindowBsrCount,
                0u,
                spec.label << "NrUeManager::DoDispose() must cancel all SRB0/SRB1/DRB RLC timers");
            NS_TEST_EXPECT_MSG_EQ(
                safeDrbPdcpSpy.postWindowCount,
                0u,
                spec.label << "NrUeManager::DoDispose() must cancel DRB PDCP m_reorderingTimer");
            NS_TEST_EXPECT_MSG_EQ(
                h.rrcUserSpy.srb1Spy.postWindowCount,
                0u,
                spec.label << "NrUeManager::DoDispose() must cancel SRB1 PDCP m_reorderingTimer");
        }
    }

    /**
     * @brief Part 5: Verify NrUeManager::ReleaseDataRadioBearer() disposes only the released
     *        DRB's RLC and PDCP entities across AM, NTN-AM, and UM while keeping sibling DRBs
     *        operational.
     */
    void VerifyGnbReleaseDataRadioBearer()
    {
        struct CaseSpec
        {
            std::string label;
            NrGnbRrc::NrQosFlowToRlcMapping_t mapping;
        };

        const std::vector<CaseSpec> specs = {
            {"[Part 5: ReleaseDRB AM] ", NrGnbRrc::RLC_AM_ALWAYS},
            {"[Part 5: ReleaseDRB NTN-AM] ", NrGnbRrc::RLC_NTN_AM_ALWAYS},
            {"[Part 5: ReleaseDRB UM] ", NrGnbRrc::RLC_UM_ALWAYS},
        };

        for (const auto& spec : specs)
        {
            RrcDispGnbHarness h;
            h.Init(spec.mapping);

            bool drb3Released = false;
            uint32_t ulSduForReleasedQfiCount = 0;
            h.gnbRrc->SetForwardUpCallback(MakeBoundCallback(
                +[](std::pair<const bool*, uint32_t*> ctx, Ptr<Packet> p) {
                    NrQosFlowTag tag;
                    if (*(ctx.first) && p && p->PeekPacketTag(tag) && tag.GetQfi() == 1)
                    {
                        ++(*ctx.second);
                    }
                },
                std::make_pair(&drb3Released, &ulSduForReleasedQfiCount)));

            uint16_t rnti = 0;
            Ptr<NrRlc> obsDrb3Rlc;
            Ptr<NrPdcp> obsDrb3Pdcp;
            Ptr<NrRlc> obsDrb4Rlc;
            Ptr<NrPdcp> obsDrb4Pdcp;

            Simulator::Schedule(MilliSeconds(2), [&]() { rnti = h.AttachUeWithDrbs(4001, 2); });

            Simulator::Schedule(MilliSeconds(6), [&]() {
                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(rnti);
                NS_ASSERT(ueMgr != nullptr);
                auto drb3 = ueMgr->GetDrbMap().at(3);
                auto drb4 = ueMgr->GetDrbMap().at(5);
                obsDrb3Rlc = drb3->m_rlc;
                obsDrb3Pdcp = drb3->m_pdcp;
                obsDrb4Rlc = drb4->m_rlc;
                obsDrb4Pdcp = drb4->m_pdcp;
                h.retainedObjects.push_back(obsDrb3Rlc);
                h.retainedObjects.push_back(obsDrb3Pdcp);
                h.retainedObjects.push_back(obsDrb4Rlc);
                h.retainedObjects.push_back(obsDrb4Pdcp);

                RrcDispArmBearerTimers(obsDrb3Rlc, obsDrb3Pdcp, rnti, 3);
            });

            // t = 10 ms: release DRB 3 (QFI 1, LCID 3) while DRB 4 (QFI 3, LCID 4) stays active.
            Simulator::Schedule(MilliSeconds(10), [&]() {
                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(rnti);
                ueMgr->ReleaseDataRadioBearer(3);
                drb3Released = true;
                h.macSpy.recordPostWindow = true;

                // Send DL SDU on sibling DRB 5 (QFI 3, LCID 5) to prove it remains operational.
                NrPdcpSapProvider::TransmitPdcpSduParameters sdu{};
                sdu.pdcpSdu = Create<Packet>(60);
                sdu.rnti = rnti;
                sdu.lcid = 5;
                obsDrb4Pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(sdu);
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                obsDrb3Rlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label << "ReleaseDataRadioBearer() must dispose DRB 3 NrRlc");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrb3Pdcp->GetNrPdcpSapProvider(),
                nullptr,
                spec.label << "ReleaseDataRadioBearer() must dispose DRB 3 NrPdcp");
            NS_TEST_EXPECT_MSG_EQ(
                h.macSpy.bsrForReleasedLcCount,
                0u,
                spec.label << "No zombie RLC timer may emit a BSR for released LCID 3 (would "
                              "assert BwpManagerGnb::GetBwpIndex Unknown logical channel)");
            NS_TEST_EXPECT_MSG_EQ(
                ulSduForReleasedQfiCount,
                0u,
                spec.label << "No zombie PDCP m_reorderingTimer may deliver an UL SDU for "
                              "released DRB 3 (QFI 1)");
            NS_TEST_EXPECT_MSG_NE(
                obsDrb4Rlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label << "Sibling DRB 5 NrRlc must remain undisposed");
            NS_TEST_EXPECT_MSG_NE(
                obsDrb4Pdcp->GetNrPdcpSapProvider(),
                nullptr,
                spec.label << "Sibling DRB 5 NrPdcp must remain undisposed");
            const uint32_t drb4BsrCount = h.macSpy.postWindowActiveBsrByLc[{rnti, 5}];
            NS_TEST_EXPECT_MSG_GT(
                drb4BsrCount,
                0u,
                spec.label + "Sibling DRB 5 must continue emitting active BSRs after DRB 3 "
                             "release");
        }
    }

    /**
     * @brief Part 6: Verify UE NrUeRrc::DisposeOldSrb1() disposes old SRB1 RLC and PDCP
     *        entities after handover (ApplyMobilityControlInfoReconfiguration) so no zombie
     *        old-RNTI timers fire into MAC or RRC SAP user.
     */
    void VerifyUeDisposeOldSrb1()
    {
        RrcDispUeHarness h;
        h.Init(false, false);
        h.ScheduleAttachWithTwoDrbs(true, true);

        Ptr<NrSignalingRadioBearerInfo> obsOldSrb1;
        Ptr<NrRlc> obsOldSrb1Rlc;
        Ptr<NrPdcp> obsOldSrb1Pdcp;
        Ptr<NrSignalingRadioBearerInfo> newSrb1;
        uint32_t oldSrb1RefAfterDispose = 0;
        bool oldSrb1TxBufEmptyRightAfterDispose = false;

        // t = 6 ms: arm all RLC and PDCP timers on old SRB1 (RNTI 11).
        Simulator::Schedule(MilliSeconds(6), [&]() {
            obsOldSrb1 = h.GetSrb1();
            NS_ASSERT(obsOldSrb1 && obsOldSrb1->m_rlc && obsOldSrb1->m_pdcp);
            obsOldSrb1Rlc = obsOldSrb1->m_rlc;
            obsOldSrb1Pdcp = obsOldSrb1->m_pdcp;
            h.retainedObjects.push_back(obsOldSrb1Rlc);
            h.retainedObjects.push_back(obsOldSrb1Pdcp);
            RrcDispArmBearerTimers(obsOldSrb1Rlc, obsOldSrb1Pdcp, 11, 1);
        });

        // t = 10 ms: trigger handover to RNTI 22 -> ApplyMobilityControlInfoReconfiguration ->
        // ScheduleNow(&NrUeRrc::DisposeOldSrb1).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            NrRrcSap::RrcConnectionReconfiguration hoCmd{};
            hoCmd.rrcTransactionIdentifier = 3;
            hoCmd.haveMobilityControlInfo = true;
            hoCmd.mobilityControlInfo.targetPhysCellId = 1;
            hoCmd.mobilityControlInfo.newUeIdentity = 22;
            hoCmd.mobilityControlInfo.haveCarrierFreq = true;
            hoCmd.mobilityControlInfo.carrierFreq.dlCarrierFreq = 100;
            hoCmd.mobilityControlInfo.carrierFreq.ulCarrierFreq = 100;
            hoCmd.mobilityControlInfo.haveCarrierBandwidth = true;
            hoCmd.mobilityControlInfo.carrierBandwidth.dlBandwidth = 25;
            hoCmd.mobilityControlInfo.carrierBandwidth.ulBandwidth = 25;
            hoCmd.mobilityControlInfo.haveServingCellConfigCommon = true;
            hoCmd.mobilityControlInfo.servingCellConfigCommon.numerology = 0;
            hoCmd.mobilityControlInfo.servingCellConfigCommon.ulNumerology = 0;
            hoCmd.mobilityControlInfo.servingCellConfigCommon.symbolsPerSlot = 14;
            hoCmd.mobilityControlInfo.servingCellConfigCommon.dlCtrlSymsNum = 1;
            hoCmd.mobilityControlInfo.servingCellConfigCommon.ulCtrlSymsNum = 1;
            hoCmd.mobilityControlInfo.servingCellConfigCommon.tddPattern =
                "DL|DL|DL|DL|DL|S|UL|UL|UL|UL|";
            hoCmd.mobilityControlInfo.servingCellConfigCommon.rbgSize = 1;
            hoCmd.mobilityControlInfo.haveRachConfigDedicated = true;
            hoCmd.mobilityControlInfo.rachConfigDedicated.raPreambleIndex = 60;
            hoCmd.mobilityControlInfo.rachConfigDedicated.raPrachMaskIndex = 0;
            hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.preambleInfo
                .numberOfRaPreambles = 52;
            hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
                .preambleTransMax = 10;
            hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
                .raResponseWindowSize = 10;
            hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.txFailParam
                .connEstFailCount = 2;
            hoCmd.haveRadioResourceConfigDedicated = true;
            NrRrcSap::SrbToAddMod srb1Cfg{};
            srb1Cfg.srbIdentity = 1;
            srb1Cfg.logicalChannelConfig.priority = 1;
            srb1Cfg.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
            srb1Cfg.logicalChannelConfig.prioritizedBitRateKbps = 100;
            srb1Cfg.logicalChannelConfig.bucketSizeDurationMs = 100;
            srb1Cfg.logicalChannelConfig.logicalChannelGroup = 0;
            hoCmd.radioResourceConfigDedicated.srbToAddModList.push_back(srb1Cfg);

            h.ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(hoCmd);
        });

        // t = 11 ms: after ScheduleNow(&DisposeOldSrb1) ran at t = 10 ms, begin post-HO window.
        Simulator::Schedule(MilliSeconds(11), [&]() {
            oldSrb1RefAfterDispose = obsOldSrb1->GetReferenceCount();
            oldSrb1TxBufEmptyRightAfterDispose = obsOldSrb1Pdcp->GetBufferedTxSdus().empty();
            newSrb1 = h.GetSrb1();
            h.macSpy.recordPostWindow = true;
            h.rrcUserSpy.srb1Spy.recordPostWindow = true;
        });

        Simulator::Stop(MilliSeconds(150));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(
            oldSrb1RefAfterDispose,
            1u,
            "[Part 6: DisposeOldSrb1] NrUeRrc must release m_srb1Old reference");
        NS_TEST_EXPECT_MSG_EQ(
            obsOldSrb1Rlc->GetNrRlcSapProvider(),
            nullptr,
            "[Part 6: DisposeOldSrb1] DisposeOldSrb1() must dispose old SRB1 NrRlcAm");
        NS_TEST_EXPECT_MSG_EQ(
            obsOldSrb1Pdcp->GetNrPdcpSapProvider(),
            nullptr,
            "[Part 6: DisposeOldSrb1] DisposeOldSrb1() must dispose old SRB1 NrPdcp");
        NS_TEST_EXPECT_MSG_EQ(
            h.macSpy.postWindowBsrByRnti[11],
            0u,
            "[Part 6: DisposeOldSrb1] No zombie old-SRB1 (RNTI 11) RLC timer may emit BSR "
            "after handover");
        NS_TEST_EXPECT_MSG_EQ(
            h.rrcUserSpy.srb1Spy.postWindowByRnti[11],
            0u,
            "[Part 6: DisposeOldSrb1] No zombie old-SRB1 (RNTI 11) PDCP m_reorderingTimer "
            "may deliver stale RRC SDUs after handover");
        NS_TEST_EXPECT_MSG_EQ(
            oldSrb1TxBufEmptyRightAfterDispose,
            true,
            "[Part 6: DisposeOldSrb1] Old SRB1 PDCP TX buffer must be cleared immediately");
        NS_TEST_ASSERT_MSG_NE(newSrb1,
                              nullptr,
                              "[Part 6: DisposeOldSrb1] New target SRB1 must be instantiated");
        NS_TEST_EXPECT_MSG_NE(
            newSrb1->m_rlc->GetNrRlcSapProvider(),
            nullptr,
            "[Part 6: DisposeOldSrb1] New target SRB1 NrRlcAm must remain active");
    }

    /**
     * @brief Part 7: Verify UE drbToReleaseList (3GPP TS 38.331 Sec. 5.3.5.5.2) disposes
     *        released DRB RLC/PDCP entities across AM, NTN-AM, and UM without disturbing
     *        sibling DRBs.
     */
    void VerifyUeDrbToReleaseList()
    {
        struct CaseSpec
        {
            std::string label;
            bool useNtnRlcAm;
            bool drb3IsAm;
        };

        const std::vector<CaseSpec> specs = {
            {"[Part 7: UE drbToReleaseList AM] ", false, true},
            {"[Part 7: UE drbToReleaseList NTN-AM] ", true, true},
            {"[Part 7: UE drbToReleaseList UM] ", false, false},
        };

        for (const auto& spec : specs)
        {
            RrcDispUeHarness h;
            h.Init(spec.useNtnRlcAm, false);
            h.ScheduleAttachWithTwoDrbs(spec.drb3IsAm, true);

            Ptr<NrRlc> obsDrb3Rlc;
            Ptr<NrPdcp> obsDrb3Pdcp;
            Ptr<NrRlc> obsDrb4Rlc;
            Ptr<NrPdcp> obsDrb4Pdcp;

            Simulator::Schedule(MilliSeconds(6), [&]() {
                auto drb3 = h.GetDrb(3);
                auto drb4 = h.GetDrb(5);
                NS_ASSERT(drb3 && drb4);
                obsDrb3Rlc = drb3->m_rlc;
                obsDrb3Pdcp = drb3->m_pdcp;
                obsDrb4Rlc = drb4->m_rlc;
                obsDrb4Pdcp = drb4->m_pdcp;
                h.retainedObjects.push_back(obsDrb3Rlc);
                h.retainedObjects.push_back(obsDrb3Pdcp);
                h.retainedObjects.push_back(obsDrb4Rlc);
                h.retainedObjects.push_back(obsDrb4Pdcp);

                RrcDispArmBearerTimers(obsDrb3Rlc, obsDrb3Pdcp, 11, 3);
            });

            // t = 10 ms: deliver RrcConnectionReconfiguration releasing DRB 3 only.
            Simulator::Schedule(MilliSeconds(10), [&]() {
                NrRrcSap::RrcConnectionReconfiguration rel{};
                rel.rrcTransactionIdentifier = 3;
                rel.haveRadioResourceConfigDedicated = true;
                rel.radioResourceConfigDedicated.drbToReleaseList.push_back(3);
                h.ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(rel);
            });

            // t = 11 ms: begin post-release window and verify sibling DRB 4 still works.
            Simulator::Schedule(MilliSeconds(11), [&]() {
                h.macSpy.recordPostWindow = true;
                h.asSpy.recordPostWindow = true;
                h.ueRrc->GetAsSapProvider()->SendData(Create<Packet>(60), 3);
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(h.GetDrb(3),
                                  nullptr,
                                  spec.label << "DRB 3 must be removed from UE DataRadioBearerMap");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrb3Rlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label << "drbToReleaseList must dispose released DRB 3 NrRlc");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrb3Pdcp->GetNrPdcpSapProvider(),
                nullptr,
                spec.label << "drbToReleaseList must dispose released DRB 3 NrPdcp");
            const uint32_t lcid3PostBsr = h.macSpy.postWindowBsrByLc[{11, 3}];
            const uint32_t lcid4PostBsr = h.macSpy.postWindowBsrByLc[{11, 5}];
            NS_TEST_EXPECT_MSG_EQ(
                lcid3PostBsr,
                0u,
                spec.label + "No zombie RLC timer may emit BSR for released UE LCID 3");
            NS_TEST_EXPECT_MSG_EQ(
                h.asSpy.postWindowRecvDataByQfi[1],
                0u,
                spec.label + "No zombie PDCP m_reorderingTimer may deliver DL data for "
                             "released QFI 1");
            NS_TEST_EXPECT_MSG_NE(
                obsDrb4Rlc->GetNrRlcSapProvider(),
                nullptr,
                spec.label + "Sibling UE DRB 5 NrRlc must remain undisposed");
            NS_TEST_EXPECT_MSG_GT(
                lcid4PostBsr,
                0u,
                spec.label + "Sibling UE DRB 5 must remain functional after DRB 3 release");
        }
    }

    /**
     * @brief Part 8A: Verify UE NrUeRrc::LeaveConnectedMode() invoked synchronously on the
     *        active NrRlcAm::DoReceivePdu -> NrPdcp::DoReceivePdu call stack defers SRB1
     *        disposal until after stack unwind, disposes all DRBs (AM/NTN-AM and UM), and
     *        cancels even SRB1 reordering timers re-armed during stack unwind.
     */
    void VerifyUeLeaveConnectedModeSynchronousSrb1Unwind()
    {
        for (bool useNtnRlcAm : {false, true})
        {
            const std::string tag = useNtnRlcAm ? "[Part 8A: SyncLeave NTN-AM+UM] "
                                                : "[Part 8A: SyncLeave AM+UM] ";

            RrcDispUeHarness h;
            h.Init(useNtnRlcAm, false);
            h.ScheduleAttachWithTwoDrbs(true, false);

            Ptr<NrSignalingRadioBearerInfo> obsSrb1;
            Ptr<NrRlc> obsSrb1Rlc;
            Ptr<NrPdcp> obsSrb1Pdcp;
            Ptr<NrRlc> obsDrb3Rlc;
            Ptr<NrPdcp> obsDrb3Pdcp;
            Ptr<NrRlc> obsDrb4Rlc;
            Ptr<NrPdcp> obsDrb4Pdcp;

            bool triggeredSyncDisconnect = false;
            bool srb1NullOnRrcAtT1 = false;
            uint32_t srb1RefAtT1 = 0;
            bool srb1RlcAliveAtT1 = false;
            bool srb1PdcpAliveAtT1 = false;
            uint32_t srb1RefAtT2 = 0;

            // t = 6 ms: arm timers on DRB 3, DRB 4, and SRB1, and pre-load out-of-order PDCP
            // SN=2 (via RLC SN=0) and out-of-order RLC SN=3 (skipping SN=2) on SRB1 so that
            // delivering RLC SN=1 (PDCP SN=0) exercises BOTH NrPdcp::DeliverContiguousRxBuffer()
            // iterator erase AND NrRlcAm::DoReceivePdu() post-delivery reordering timer arming
            // during synchronous stack unwind.
            Simulator::Schedule(MilliSeconds(6), [&]() {
                obsSrb1 = h.GetSrb1();
                auto drb3 = h.GetDrb(3);
                auto drb4 = h.GetDrb(5);
                NS_ASSERT(obsSrb1 && drb3 && drb4);

                obsSrb1Rlc = obsSrb1->m_rlc;
                obsSrb1Pdcp = obsSrb1->m_pdcp;
                obsDrb3Rlc = drb3->m_rlc;
                obsDrb3Pdcp = drb3->m_pdcp;
                obsDrb4Rlc = drb4->m_rlc;
                obsDrb4Pdcp = drb4->m_pdcp;

                h.retainedObjects.push_back(obsSrb1Rlc);
                h.retainedObjects.push_back(obsSrb1Pdcp);
                h.retainedObjects.push_back(obsDrb3Rlc);
                h.retainedObjects.push_back(obsDrb3Pdcp);
                h.retainedObjects.push_back(obsDrb4Rlc);
                h.retainedObjects.push_back(obsDrb4Pdcp);

                RrcDispArmBearerTimers(obsDrb3Rlc, obsDrb3Pdcp, 11, 3);
                RrcDispArmBearerTimers(obsDrb4Rlc, obsDrb4Pdcp, 11, 5);

                // Arm SRB1 UL BSR + PollRetransmit + TX DiscardTimer.
                for (uint32_t i = 0; i < 2; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters sdu{};
                    sdu.pdcpSdu = Create<Packet>(36);
                    sdu.rnti = 11;
                    sdu.lcid = 1;
                    obsSrb1Pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(sdu);
                }
                NrMacSapUser::TxOpportunityParameters opp{};
                opp.bytes = 48;
                opp.layer = 0;
                opp.harqId = 0;
                opp.componentCarrierId = 0;
                opp.rnti = 11;
                opp.lcid = 1;
                obsSrb1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);

                // Pre-load SRB1 RX with RLC SN=0 carrying out-of-order PDCP SN=2 (leaves gap at
                // PDCP SN=0,1) and out-of-order RLC SN=3 (leaves gap at RLC SN=2).
                NrMacSapUser::ReceivePduParameters rx0{};
                rx0.rnti = 11;
                rx0.lcid = 1;
                rx0.p = RrcDispBuildRlcAmDataPdu(0, RrcDispBuildPdcpDataPdu(2, 32, 12), false);
                obsSrb1Rlc->GetNrMacSapUser()->ReceivePdu(rx0);

                NrMacSapUser::ReceivePduParameters rx3{};
                rx3.rnti = 11;
                rx3.lcid = 1;
                rx3.p = RrcDispBuildRlcAmDataPdu(3, RrcDispBuildPdcpDataPdu(3, 32, 12), false);
                obsSrb1Rlc->GetNrMacSapUser()->ReceivePdu(rx3);
            });

            // t = 10 ms: deliver RLC SN=1 carrying PDCP SN=0; inside srb1Spy::ReceivePdcpSdu
            // (with NrRlcAm::DoReceivePdu and NrPdcp::DoReceivePdu live on the C++ call stack),
            // synchronously invoke Disconnect() -> DoDisconnect() -> LeaveConnectedMode().
            Simulator::Schedule(MilliSeconds(10), [&]() {
                h.rrcUserSpy.srb1Spy.onReceive = [&](const NrPdcpSapUser::ReceivePdcpSduParameters&) {
                    if (triggeredSyncDisconnect)
                    {
                        return;
                    }
                    triggeredSyncDisconnect = true;
                    h.ueRrc->GetAsSapProvider()->Disconnect();

                    // Instant T1: still on active NrRlcAm::DoReceivePdu -> NrPdcp::DoReceivePdu
                    // stack before stack unwind completes.
                    srb1NullOnRrcAtT1 = (h.GetSrb1() == nullptr);
                    srb1RefAtT1 = obsSrb1->GetReferenceCount();
                    srb1RlcAliveAtT1 = (obsSrb1Rlc->GetNrRlcSapProvider() != nullptr);
                    srb1PdcpAliveAtT1 = (obsSrb1Pdcp->GetNrPdcpSapProvider() != nullptr);
                };

                NrMacSapUser::ReceivePduParameters rx1{};
                rx1.rnti = 11;
                rx1.lcid = 1;
                rx1.p = RrcDispBuildRlcAmDataPdu(1, RrcDispBuildPdcpDataPdu(0, 32, 12), false);
                obsSrb1Rlc->GetNrMacSapUser()->ReceivePdu(rx1);
                h.rrcUserSpy.srb1Spy.onReceive = nullptr;
            });

            // t = 11 ms (Instant T2: after ScheduleNow(&DisposeOldSrb1) ran at t = 10 ms):
            // sample refcount and start post-release timer silence observation.
            Simulator::Schedule(MilliSeconds(11), [&]() {
                srb1RefAtT2 = obsSrb1->GetReferenceCount();
                h.macSpy.recordPostWindow = true;
                h.rrcUserSpy.srb1Spy.recordPostWindow = true;
                h.asSpy.recordPostWindow = true;
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(triggeredSyncDisconnect,
                                  true,
                                  tag << "Precondition: synchronous SRB1 delivery must trigger");
            NS_TEST_EXPECT_MSG_EQ(
                srb1NullOnRrcAtT1,
                true,
                tag << "[T1] LeaveConnectedMode() must clear NrUeRrc::m_srb1 immediately");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                srb1RefAtT1,
                2u,
                tag + "[T1] LeaveConnectedMode() must defer SRB1 destruction (keep refcount >= 2 "
                      "on active NrRlcAm::DoReceivePdu -> NrPdcp::DoReceivePdu call stack to "
                      "prevent synchronous heap UAF during stack unwind)");
            NS_TEST_EXPECT_MSG_EQ(
                srb1RlcAliveAtT1,
                true,
                tag << "[T1] SRB1 NrRlcAm must stay undisposed until DoReceivePdu unwinds");
            NS_TEST_EXPECT_MSG_EQ(
                srb1PdcpAliveAtT1,
                true,
                tag << "[T1] SRB1 NrPdcp must stay undisposed until DeliverContiguousRxBuffer "
                       "unwinds");

            NS_TEST_EXPECT_MSG_EQ(
                srb1RefAtT2,
                1u,
                tag << "[T2] Deferred DisposeOldSrb1() must release m_srb1Old at same timestamp");
            NS_TEST_EXPECT_MSG_EQ(
                obsSrb1Rlc->GetNrRlcSapProvider(),
                nullptr,
                tag << "[T2] Deferred DisposeOldSrb1() must dispose SRB1 NrRlcAm");
            NS_TEST_EXPECT_MSG_EQ(
                obsSrb1Pdcp->GetNrPdcpSapProvider(),
                nullptr,
                tag << "[T2] Deferred DisposeOldSrb1() must dispose SRB1 NrPdcp");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrb3Rlc->GetNrRlcSapProvider(),
                nullptr,
                tag << "[T2] LeaveConnectedMode() must dispose AM/NTN-AM DRB 3 NrRlc");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrb3Pdcp->GetNrPdcpSapProvider(),
                nullptr,
                tag << "[T2] LeaveConnectedMode() must dispose AM/NTN-AM DRB 3 NrPdcp");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrb4Rlc->GetNrRlcSapProvider(),
                nullptr,
                tag + "[T2] LeaveConnectedMode() must dispose UM DRB 5 NrRlc");
            NS_TEST_EXPECT_MSG_EQ(
                obsDrb4Pdcp->GetNrPdcpSapProvider(),
                nullptr,
                tag + "[T2] LeaveConnectedMode() must dispose UM DRB 5 NrPdcp");
            NS_TEST_EXPECT_MSG_EQ(
                h.macSpy.postWindowBsrCount,
                0u,
                tag + "No zombie RLC timer from SRB1, DRB 3, or DRB 5 (including reordering "
                      "timers re-armed during DoReceivePdu unwind) may fire after release");
            NS_TEST_EXPECT_MSG_EQ(
                h.rrcUserSpy.srb1Spy.postWindowCount,
                0u,
                tag << "No zombie SRB1 PDCP m_reorderingTimer may fire after release");
            NS_TEST_EXPECT_MSG_EQ(
                h.asSpy.postWindowRecvDataCount,
                0u,
                tag << "No zombie DRB PDCP m_reorderingTimer may deliver DL data after release");
        }
    }

    /**
     * @brief Part 8B: Verify RecvRrcConnectionRelease() (3GPP TS 38.331 Sec. 5.3.8.3) and
     *        ForceRadioLinkFailure() (which invokes LeaveConnectedMode() twice back-to-back
     *        with real NrEpcUeNas) both dispose SRB1 and all DRBs without clobbering m_srb1Old.
     */
    void VerifyUeRrcReleaseAndDoubleLeaveConnectedMode()
    {
        for (bool useForceRlf : {false, true})
        {
            const std::string tag = useForceRlf ? "[Part 8B: ForceRlf DoubleLeave] "
                                                : "[Part 8B: RrcConnectionRelease] ";

            RrcDispUeHarness h;
            h.Init(false, true);
            h.ScheduleAttachWithTwoDrbs(true, false);

            Ptr<NrSignalingRadioBearerInfo> obsSrb1;
            Ptr<NrRlc> obsSrb1Rlc;
            Ptr<NrPdcp> obsSrb1Pdcp;
            Ptr<NrRlc> obsDrb3Rlc;
            Ptr<NrPdcp> obsDrb3Pdcp;
            Ptr<NrRlc> obsDrb4Rlc;
            Ptr<NrPdcp> obsDrb4Pdcp;
            uint32_t srb1RefAfter = 0;

            Simulator::Schedule(MilliSeconds(6), [&]() {
                obsSrb1 = h.GetSrb1();
                auto drb3 = h.GetDrb(3);
                auto drb4 = h.GetDrb(5);
                NS_ASSERT(obsSrb1 && drb3 && drb4);

                obsSrb1Rlc = obsSrb1->m_rlc;
                obsSrb1Pdcp = obsSrb1->m_pdcp;
                obsDrb3Rlc = drb3->m_rlc;
                obsDrb3Pdcp = drb3->m_pdcp;
                obsDrb4Rlc = drb4->m_rlc;
                obsDrb4Pdcp = drb4->m_pdcp;

                h.retainedObjects.push_back(obsSrb1Rlc);
                h.retainedObjects.push_back(obsSrb1Pdcp);
                h.retainedObjects.push_back(obsDrb3Rlc);
                h.retainedObjects.push_back(obsDrb3Pdcp);
                h.retainedObjects.push_back(obsDrb4Rlc);
                h.retainedObjects.push_back(obsDrb4Pdcp);

                RrcDispArmBearerTimers(obsSrb1Rlc, obsSrb1Pdcp, 11, 1);
                RrcDispArmBearerTimers(obsDrb3Rlc, obsDrb3Pdcp, 11, 3);
                RrcDispArmBearerTimers(obsDrb4Rlc, obsDrb4Pdcp, 11, 5);
            });

            Simulator::Schedule(MilliSeconds(10), [&]() {
                if (useForceRlf)
                {
                    // Calls NotifyConnectionReleased() -> NAS::Disconnect -> LeaveConnectedMode(),
                    // then calls LeaveConnectedMode() a second time with m_srb1 == nullptr.
                    h.ueRrc->ForceRadioLinkFailure();
                }
                else
                {
                    NrRrcSap::RrcConnectionRelease rel{};
                    rel.rrcTransactionIdentifier = 1;
                    h.ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionRelease(rel);
                }
            });

            Simulator::Schedule(MilliSeconds(11), [&]() {
                srb1RefAfter = obsSrb1->GetReferenceCount();
                h.macSpy.recordPostWindow = true;
                h.rrcUserSpy.srb1Spy.recordPostWindow = true;
                h.asSpy.recordPostWindow = true;
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(h.asSpy.connectionReleasedCount,
                                  1u,
                                  tag << "NAS must be notified of connection release once");
            NS_TEST_EXPECT_MSG_EQ(srb1RefAfter,
                                  1u,
                                  tag << "Deferred m_srb1Old must be released (not leaked or "
                                         "clobbered by second LeaveConnectedMode call)");
            NS_TEST_EXPECT_MSG_EQ(obsSrb1Rlc->GetNrRlcSapProvider(),
                                  nullptr,
                                  tag << "SRB1 NrRlcAm must be disposed");
            NS_TEST_EXPECT_MSG_EQ(obsSrb1Pdcp->GetNrPdcpSapProvider(),
                                  nullptr,
                                  tag << "SRB1 NrPdcp must be disposed");
            NS_TEST_EXPECT_MSG_EQ(obsDrb3Rlc->GetNrRlcSapProvider(),
                                  nullptr,
                                  tag << "DRB 3 NrRlcAm must be disposed");
            NS_TEST_EXPECT_MSG_EQ(obsDrb3Pdcp->GetNrPdcpSapProvider(),
                                  nullptr,
                                  tag << "DRB 3 NrPdcp must be disposed");
            NS_TEST_EXPECT_MSG_EQ(obsDrb4Rlc->GetNrRlcSapProvider(),
                                  nullptr,
                                  tag + "DRB 5 NrRlcUm must be disposed");
            NS_TEST_EXPECT_MSG_EQ(obsDrb4Pdcp->GetNrPdcpSapProvider(),
                                  nullptr,
                                  tag + "DRB 5 NrPdcp must be disposed");
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.postWindowBsrCount,
                                  0u,
                                  tag << "Zero zombie RLC BSRs may fire after release");
            NS_TEST_EXPECT_MSG_EQ(h.rrcUserSpy.srb1Spy.postWindowCount,
                                  0u,
                                  tag << "Zero zombie SRB1 PDCP SDUs may fire after release");
            NS_TEST_EXPECT_MSG_EQ(h.asSpy.postWindowRecvDataCount,
                                  0u,
                                  tag << "Zero zombie DRB PDCP SDUs may fire after release");
        }
    }

    /**
     * @brief Part 9 (Tier 2): Unguarded real-stack integration verification with real
     *        BwpManagerGnb, real NrGnbMac, real NrMacSchedulerTdmaRR, real NrGnbRrcProtocolReal,
     *        and real NrUeRrc + NrEpcUeNas WITHOUT retaining any Ptr to released bearers or
     *        NrUeManager. Executed only once Parts 1-8 pass so TDD Red exits cleanly with code 1
     *        while TDD Green proves real-heap crash freedom end to end.
     */
    void VerifyUnguardedRealBwpAndStackUnwindIntegration()
    {
        // --- 9A: Real BwpManagerGnb + NrGnbMac + NrMacSchedulerTdmaRR + NrGnbRrcProtocolReal ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            Config::SetDefault("ns3::NrPdcp::EnableReordering", BooleanValue(true));
            Config::SetDefault("ns3::NrPdcp::ReorderingTimer", TimeValue(MilliSeconds(30)));
            Config::SetDefault("ns3::NrPdcp::DiscardTimer", TimeValue(MilliSeconds(40)));
            Config::SetDefault("ns3::NrRlcAm::BufferStatusReportTimer",
                               TimeValue(MilliSeconds(15)));
            Config::SetDefault("ns3::NrRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(20)));
            Config::SetDefault("ns3::NrRlcAm::ReorderingTimer", TimeValue(MilliSeconds(15)));
            Config::SetDefault("ns3::NrRlcAm::PollPdu", UintegerValue(1));

            RrcDispStubGnbCphySapProvider cphyStub;
            RrcDispStubS1SapProvider s1Stub;
            RrcDispSpyX2SapProvider x2Spy;
            RrcDispForwardingMacSapProvider macFwd;

            Ptr<NrGnbRrc> gnbRrc;
            Ptr<nr::NrGnbRrcProtocolReal> proto;
            Ptr<BwpManagerGnb> bwpMgr;
            Ptr<BandwidthPartGnb> bwp;
            uint32_t x2DropCount = 0;
            uint32_t ulForwardAfterRelease = 0;
            bool ueReleased = false;

            {
                PdcpHoCleanupGuard cleanup;
                cleanup.extraCleanup = [&]() {
                    if (gnbRrc)
                    {
                        gnbRrc->Dispose();
                        gnbRrc = nullptr;
                    }
                    if (bwpMgr)
                    {
                        bwpMgr->Dispose();
                        bwpMgr = nullptr;
                    }
                    if (bwp)
                    {
                        bwp->Dispose();
                        bwp = nullptr;
                    }
                };

                bwpMgr = CreateObject<BwpManagerGnb>();
                bwpMgr->SetBwpManagerAlgorithm(CreateObject<BwpManagerAlgorithmStatic>());

                bwp = CreateObject<BandwidthPartGnb>();
                bwp->SetCellId(1);
                bwp->SetBwpId(0);
                bwp->SetUlBandwidth(50); // 5 MHz in NR 100 kHz units
                bwp->SetDlBandwidth(50);

                Ptr<NrGnbPhy> phy = CreateObject<NrGnbPhy>();
                Ptr<NrGnbMac> mac = CreateObject<NrGnbMac>();
                Ptr<NrMacSchedulerTdmaRR> sched = CreateObject<NrMacSchedulerTdmaRR>();
                sched->InstallDlAmc(CreateObject<NrAmc>());
                sched->InstallUlAmc(CreateObject<NrAmc>());
                phy->SetPhySapUser(mac->GetPhySapUser());
                mac->SetPhySapProvider(phy->GetPhySapProvider());
                mac->SetNrMacSchedSapProvider(sched->GetMacSchedSapProvider());
                mac->SetNrMacCschedSapProvider(sched->GetMacCschedSapProvider());
                sched->SetMacSchedSapUser(mac->GetNrMacSchedSapUser());
                sched->SetMacCschedSapUser(mac->GetNrMacCschedSapUser());
                bwp->SetPhy(phy);
                bwp->SetMac(mac);
                bwp->SetNrMacScheduler(sched);

                gnbRrc = CreateObject<NrGnbRrc>();
                gnbRrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
                gnbRrc->SetAttribute("EnableRachLessHandover", BooleanValue(true));
                gnbRrc->SetNrCcmRrcSapProvider(bwpMgr->GetNrCcmRrcSapProvider());
                bwpMgr->SetNrCcmRrcSapUser(gnbRrc->GetNrCcmRrcSapUser());
                bwpMgr->SetNumberOfComponentCarriers(1);
                std::map<uint8_t, Ptr<BandwidthPartGnb>> ccMap{{0, bwp}};
                gnbRrc->ConfigureCarriers(ccMap);

                proto = CreateObject<nr::NrGnbRrcProtocolReal>();
                proto->SetNrGnbRrcSapProvider(gnbRrc->GetNrGnbRrcSapProvider());
                gnbRrc->SetNrGnbRrcSapUser(proto->GetNrGnbRrcSapUser());
                gnbRrc->AggregateObject(proto);

                macFwd.realProvider = bwpMgr->GetNrMacSapProvider();
                gnbRrc->SetNrMacSapProvider(&macFwd);
                gnbRrc->SetNrGnbCmacSapProvider(mac->GetGnbCmacSapProvider(), 0);
                mac->SetGnbCmacSapUser(gnbRrc->GetNrGnbCmacSapUser(0));
                gnbRrc->SetNrGnbCphySapProvider(&cphyStub, 0);
                mac->SetNrCcmMacSapUser(bwpMgr->GetNrCcmMacSapUser());
                bwpMgr->SetCcmMacSapProviders(0, mac->GetNrCcmMacSapProvider());
                bwpMgr->SetMacSapProvider(0, mac->GetMacSapProvider());
                gnbRrc->SetS1SapProvider(&s1Stub);
                gnbRrc->SetEpcX2SapProvider(&x2Spy);
                gnbRrc->SetForwardUpCallback(MakeBoundCallback(
                    +[](std::pair<const bool*, uint32_t*> ctx, Ptr<Packet>) {
                        if (*(ctx.first))
                        {
                            ++(*ctx.second);
                        }
                    },
                    std::make_pair(&ueReleased, &ulForwardAfterRelease)));
                gnbRrc->TraceConnectWithoutContext(
                    "X2DataForwardingDrop",
                    MakeBoundCallback(
                        +[](uint32_t* c, uint16_t, uint16_t, uint32_t, Ptr<const Packet>) {
                            ++(*c);
                        },
                        &x2DropCount));

                uint16_t hoRnti = 0;
                constexpr uint32_t kRealTeid = 9191;

                Simulator::Schedule(MilliSeconds(2), [&]() {
                    NrEpcX2SapUser::HandoverRequestParams hoReq{};
                    hoReq.oldGnbUeX2apId = 50;
                    hoReq.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
                    hoReq.sourceCellId = 99;
                    hoReq.targetCellId = 1;
                    hoReq.mmeUeS1apId = 9001;
                    for (uint8_t idx = 0; idx < 2; ++idx)
                    {
                        NrEpcX2Sap::ErabToBeSetupItem item{};
                        item.erabId = (idx == 0) ? 1 : 3;
                        item.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                        item.dlForwarding = false;
                        item.transportLayerAddress = Ipv4Address("10.0.0.1");
                        item.gtpTeid = kRealTeid + idx;
                        hoReq.bearers.push_back(item);
                    }
                    gnbRrc->GetEpcX2SapUser()->RecvHandoverRequest(hoReq);
                    hoRnti = x2Spy.lastNewGnbUeX2apId;

                    // Arm timers on SRB1, DRB 3, and DRB 4 without retaining any Ptr outside RRC.
                    Ptr<NrUeManager> mgr = gnbRrc->GetUeManager(hoRnti);
                    PointerValue srb1Val;
                    mgr->GetAttribute("Srb1", srb1Val);
                    auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>();
                    RrcDispArmBearerTimers(srb1->m_rlc, srb1->m_pdcp, hoRnti, 1);
                    RrcDispArmBearerTimers(mgr->GetDrbMap().at(3)->m_rlc,
                                           mgr->GetDrbMap().at(3)->m_pdcp,
                                           hoRnti,
                                           3);
                    RrcDispArmBearerTimers(mgr->GetDrbMap().at(5)->m_rlc,
                                           mgr->GetDrbMap().at(5)->m_pdcp,
                                           hoRnti,
                                           5);
                });

                // t = 6 ms: release DRB 3 via ReleaseDataRadioBearer() (no Ptr retained!).
                Simulator::Schedule(MilliSeconds(6), [&]() {
                    gnbRrc->GetUeManager(hoRnti)->ReleaseDataRadioBearer(3);
                });

                // t = 10 ms: cancel/remove UE via RecvHandoverCancel -> RemoveUe() (no Ptr
                // retained!), then immediately deliver X2-U data for both stale TEIDs.
                Simulator::Schedule(MilliSeconds(10), [&]() {
                    NrEpcX2SapUser::HandoverCancelParams cancel{};
                    cancel.oldGnbUeX2apId = 50;
                    cancel.newGnbUeX2apId = hoRnti;
                    cancel.sourceCellId = 99;
                    cancel.targetCellId = 1;
                    cancel.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
                    gnbRrc->GetEpcX2SapUser()->RecvHandoverCancel(cancel);
                    ueReleased = true;

                    for (uint32_t teid : {kRealTeid, kRealTeid + 1})
                    {
                        NrEpcX2SapUser::UeDataParams p{};
                        p.sourceCellId = 99;
                        p.targetCellId = 1;
                        p.gtpTeid = teid;
                        p.ueData = Create<Packet>(100);
                        gnbRrc->GetEpcX2SapUser()->RecvUeData(p);
                    }
                });

                // Advance well past all RLC and PDCP timers: any zombie timer would assert in
                // BwpManagerGnb::GetBwpIndex("Unknown UE"), abort in NrMacSchedulerNs3, or UAF.
                Simulator::Stop(MilliSeconds(150));
                Simulator::Run();
            }

            NS_TEST_EXPECT_MSG_EQ(
                x2DropCount,
                2u,
                "[Part 9A: RealBwp] Stale X2-U packets after real-BWP RemoveUe() must drop "
                "cleanly without nullptr SIGSEGV");
            NS_TEST_EXPECT_MSG_EQ(
                ulForwardAfterRelease,
                0u,
                "[Part 9A: RealBwp] Zero UL PDCP packets may forward after real-BWP RemoveUe()");
        }

        // --- 9B: Unguarded UE synchronous SRB1 NrRlcAm::DoReceivePdu -> NrPdcp::DoReceivePdu ->
        // LeaveConnectedMode() with ZERO external Ptr keeping m_srb1 alive ---
        {
            RrcDispUeHarness h;
            h.Init(false, true);
            h.ScheduleAttachWithTwoDrbs(true, false);

            bool syncUnwindCompleted = false;

            Simulator::Schedule(MilliSeconds(6), [&]() {
                auto srb1 = h.GetSrb1();
                auto drb3 = h.GetDrb(3);
                auto drb4 = h.GetDrb(5);
                NS_ASSERT(srb1 && drb3 && drb4);

                RrcDispArmBearerTimers(drb3->m_rlc, drb3->m_pdcp, 11, 3);
                RrcDispArmBearerTimers(drb4->m_rlc, drb4->m_pdcp, 11, 5);

                // Pre-load out-of-order PDCP SN=2 (RLC SN=0) and out-of-order RLC SN=3 on SRB1.
                NrMacSapUser::ReceivePduParameters rx0{};
                rx0.rnti = 11;
                rx0.lcid = 1;
                rx0.p = RrcDispBuildRlcAmDataPdu(0, RrcDispBuildPdcpDataPdu(2, 32, 12), false);
                srb1->m_rlc->GetNrMacSapUser()->ReceivePdu(rx0);

                NrMacSapUser::ReceivePduParameters rx3{};
                rx3.rnti = 11;
                rx3.lcid = 1;
                rx3.p = RrcDispBuildRlcAmDataPdu(3, RrcDispBuildPdcpDataPdu(3, 32, 12), false);
                srb1->m_rlc->GetNrMacSapUser()->ReceivePdu(rx3);
            });

            // t = 10 ms: invoke ReceivePdu via raw NrMacSapUser* without holding any local Ptr
            // to m_srb1, m_srb1->m_rlc, or m_srb1->m_pdcp on the stack!
            Simulator::Schedule(MilliSeconds(10), [&]() {
                NrMacSapUser* rawSrb1MacUser = h.GetSrb1()->m_rlc->GetNrMacSapUser();
                h.rrcUserSpy.srb1Spy.onReceive = [&](const NrPdcpSapUser::ReceivePdcpSduParameters&) {
                    h.ueRrc->GetAsSapProvider()->Disconnect();
                };
                NrMacSapUser::ReceivePduParameters rx1{};
                rx1.rnti = 11;
                rx1.lcid = 1;
                rx1.p = RrcDispBuildRlcAmDataPdu(1, RrcDispBuildPdcpDataPdu(0, 32, 12), false);
                rawSrb1MacUser->ReceivePdu(rx1);
                h.rrcUserSpy.srb1Spy.onReceive = nullptr;
                syncUnwindCompleted = true;
            });

            Simulator::Schedule(MilliSeconds(11), [&]() {
                h.macSpy.recordPostWindow = true;
                h.rrcUserSpy.srb1Spy.recordPostWindow = true;
                h.asSpy.recordPostWindow = true;
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                syncUnwindCompleted,
                true,
                "[Part 9B: UnguardedSyncUnwind] Synchronous LeaveConnectedMode() inside "
                "NrRlcAm::DoReceivePdu -> NrPdcp::DoReceivePdu must unwind cleanly with zero "
                "external Ptr references");
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.postWindowBsrCount,
                                  0u,
                                  "[Part 9B: UnguardedSyncUnwind] Zero zombie RLC BSRs after "
                                  "unguarded synchronous LeaveConnectedMode()");
            NS_TEST_EXPECT_MSG_EQ(h.rrcUserSpy.srb1Spy.postWindowCount,
                                  0u,
                                  "[Part 9B: UnguardedSyncUnwind] Zero zombie SRB1 PDCP SDUs");
            NS_TEST_EXPECT_MSG_EQ(h.asSpy.postWindowRecvDataCount,
                                  0u,
                                  "[Part 9B: UnguardedSyncUnwind] Zero zombie DRB PDCP SDUs");
        }
    }

    void DoRun() override
    {
        VerifyRadioBearerInfoDispose();
        VerifyGnbRemoveUeDisposesBearers();
        VerifyGnbRemoveUeErasesX2uTeidMap();
        VerifyUeManagerDirectDispose();
        VerifyGnbReleaseDataRadioBearer();
        VerifyUeDisposeOldSrb1();
        VerifyUeDrbToReleaseList();
        VerifyUeLeaveConnectedModeSynchronousSrb1Unwind();
        VerifyUeRrcReleaseAndDoubleLeaveConnectedMode();

        if (!IsStatusFailure())
        {
            VerifyUnguardedRealBwpAndStackUnwindIntegration();
        }
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.300 Sec. 9.2.3.2 / TS 36.423 Sec. 8.2.1 source gNB handling of an
 *        X2 HANDOVER PREPARATION FAILURE received in HANDOVER_LEAVING for a reactive handover:
 *        - The UE has already been commanded to leave the source cell, and the target gNB has
 *          aborted the handover (HandoverJoiningTimeout) and deleted its own UE context, so the
 *          source gNB must release the departed source UE context (NrUeManager, C-RNTI, SRS
 *          configuration index, MAC/PHY/CCM UE entries, S1-U bearers and X2-U forwarding
 *          TEIDs) instead of only cancelling HandoverLeavingTimeout and keeping it forever;
 *        - The release must fire NotifyConnectionRelease for the source C-RNTI exactly once;
 *        - A stale HANDOVER PREPARATION FAILURE naming a cell other than the handover target
 *          must still be ignored and must not abort the ongoing HANDOVER_LEAVING procedure;
 *        - Must hold for both Ideal RRC and Real RRC (UseIdealRrc=false).
 */
class NrNtnHoLeavingPrepFailureReleaseTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnHoLeavingPrepFailureReleaseTestCase()
        : TestCase("3GPP TS 38.300 9.2.3.2 and TS 36.423 8.2.1 source gNB releases UE context "
                   "on HO preparation failure in HANDOVER_LEAVING (Ideal and Real RRC)")
    {
    }

  private:
    /**
     * @brief Run a reactive handover whose target gNB aborts with HandoverJoiningTimeout while
     *        the source gNB is in HANDOVER_LEAVING, and verify source UE context release.
     *
     * @param useIdealRrc True for Ideal RRC, false for Real RRC.
     */
    void VerifyReleaseOnPrepFailureInLeaving(bool useIdealRrc)
    {
        const std::string tag = useIdealRrc ? "[Ideal RRC HANDOVER_LEAVING prep failure] "
                                            : "[Real RRC HANDOVER_LEAVING prep failure] ";

        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t srcRnti = 0;
        NrUeManager::State stateBeforePrepFail = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t sat1UeCountBeforePrepFail = 0;
        NrUeManager::State stateAfterStalePrepFail = NrUeManager::INITIAL_RANDOM_ACCESS;
        bool hasSrcAfterStalePrepFail = false;
        uint32_t hoFailureJoiningCount = 0;
        uint32_t sat1UeCountAtEnd = 999;
        bool sat0HasSrcAtEnd = true;
        NrUeManager::State sat0FinalState = NrUeManager::INITIAL_RANDOM_ACCESS;
        std::vector<uint16_t> sat0ReleasedRntis;

        {
            SpyUeRrcSapUser ueSpy;
            ConnReconnSimGuard cleanup;
            cleanup.ueRrcSpy = &ueSpy;

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                Seconds(2.0),
                52,
                50,
                40,
                useIdealRrc);

            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];
            Ptr<NrGnbNetDevice> sat0Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> sat1Dev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1));
            Ptr<NrGnbRrc> sat0Rrc = sat0Dev->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = sat1Dev->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            // Keep the source HandoverLeavingTimeout far beyond simulation end so that only the
            // X2 HANDOVER PREPARATION FAILURE from the target can release the source context.
            sat0Rrc->SetAttribute("HandoverLeavingTimeoutDuration", TimeValue(Seconds(10.0)));
            sat1Rrc->SetAttribute("HandoverJoiningTimeoutDuration", TimeValue(MilliSeconds(150)));
            ueRrc->SetAttribute("T300", TimeValue(Seconds(2.0)));
            ueSpy.Attach(ueRrc);

            sat1Rrc->TraceConnectWithoutContext(
                "HandoverFailureJoining",
                MakeBoundCallback(+[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                                  &hoFailureJoiningCount));
            sat0Rrc->TraceConnectWithoutContext(
                "NotifyConnectionRelease",
                MakeBoundCallback(
                    +[](std::vector<uint16_t>* v, uint64_t, uint16_t, uint16_t rnti) {
                        v->push_back(rnti);
                    },
                    &sat0ReleasedRntis));

            // t = 220 ms: UE silently leaves the source cell; source keeps CONNECTED_NORMALLY.
            Simulator::Schedule(MilliSeconds(220), [&]() {
                srcRnti = ueRrc->GetRnti();
                ueSpy.dropIdealContextRemove = true;
                ueRrc->ForceRadioLinkFailure();
            });

            // t = 225 ms: reactive HO to Sat 1. Sat 0 enters HANDOVER_LEAVING; Sat 1 enters
            // HANDOVER_JOINING and its HandoverJoiningTimeout will expire as the UE never
            // arrives, sending X2 HANDOVER PREPARATION FAILURE back to Sat 0.
            Simulator::Schedule(MilliSeconds(225), [&, sat0Rrc]() {
                if (srcRnti != 0)
                {
                    sat0Rrc->SendHandoverRequest(srcRnti, cell1);
                }
            });

            // t = 300 ms: snapshot pre-failure state, then inject a stale failure naming a cell
            // that is not the handover target; it must be ignored.
            Simulator::Schedule(MilliSeconds(300), [&, sat0Rrc, sat1Rrc]() {
                sat1UeCountBeforePrepFail = static_cast<uint32_t>(sat1Rrc->GetUeMap().size());
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    stateBeforePrepFail = sat0Rrc->GetUeManager(srcRnti)->GetState();
                }
                if (stateBeforePrepFail == NrUeManager::HANDOVER_LEAVING)
                {
                    NrEpcX2SapUser::HandoverPreparationFailureParams stale{};
                    stale.oldGnbUeX2apId = srcRnti;
                    stale.sourceCellId = cell0;
                    stale.targetCellId = static_cast<uint16_t>(cell0 + cell1 + 100);
                    stale.cause = 0;
                    stale.criticalityDiagnostics = 0;
                    sat0Rrc->GetEpcX2SapUser()->RecvHandoverPreparationFailure(stale);
                }
            });

            Simulator::Schedule(MilliSeconds(305), [&, sat0Rrc]() {
                hasSrcAfterStalePrepFail = srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti);
                if (hasSrcAfterStalePrepFail)
                {
                    stateAfterStalePrepFail = sat0Rrc->GetUeManager(srcRnti)->GetState();
                }
            });

            Simulator::Stop(MilliSeconds(700));
            Simulator::Run();

            sat1UeCountAtEnd = static_cast<uint32_t>(sat1Rrc->GetUeMap().size());
            sat0HasSrcAtEnd = (srcRnti != 0) && sat0Rrc->HasUeManager(srcRnti);
            if (sat0HasSrcAtEnd)
            {
                sat0FinalState = sat0Rrc->GetUeManager(srcRnti)->GetState();
            }
        }

        NS_TEST_ASSERT_MSG_NE(srcRnti, 0u, tag + "UE must attach to Sat 0 initially");
        NS_TEST_ASSERT_MSG_EQ(stateBeforePrepFail,
                              NrUeManager::HANDOVER_LEAVING,
                              tag + "Sat 0 UE manager must be in HANDOVER_LEAVING before the "
                                    "target aborts the handover");
        NS_TEST_ASSERT_MSG_EQ(sat1UeCountBeforePrepFail,
                              1u,
                              tag + "Sat 1 must hold the HANDOVER_JOINING context before abort");

        NS_TEST_EXPECT_MSG_EQ(hasSrcAfterStalePrepFail,
                              true,
                              tag + "Stale HO preparation failure from a non-target cell must "
                                    "not release the source UE context");
        NS_TEST_EXPECT_MSG_EQ(stateAfterStalePrepFail,
                              NrUeManager::HANDOVER_LEAVING,
                              tag + "Stale HO preparation failure from a non-target cell must "
                                    "not abort HANDOVER_LEAVING");

        NS_TEST_ASSERT_MSG_EQ(hoFailureJoiningCount,
                              1u,
                              tag + "Sat 1 HandoverJoiningTimeout must fire and send X2 "
                                    "HANDOVER PREPARATION FAILURE to Sat 0");
        NS_TEST_ASSERT_MSG_EQ(sat1UeCountAtEnd,
                              0u,
                              tag + "Sat 1 must delete its aborted HANDOVER_JOINING context");

        NS_TEST_EXPECT_MSG_EQ(sat0HasSrcAtEnd,
                              false,
                              tag + "Sat 0 must release the departed source UE context on X2 "
                                    "HANDOVER PREPARATION FAILURE in HANDOVER_LEAVING (leaked "
                                    "in state "
                                        << (sat0HasSrcAtEnd ? ToString(sat0FinalState)
                                                            : std::string("none"))
                                        << ")");
        const auto releasedSrc = static_cast<uint32_t>(
            std::count(sat0ReleasedRntis.begin(), sat0ReleasedRntis.end(), srcRnti));
        NS_TEST_EXPECT_MSG_EQ(releasedSrc,
                              1u,
                              tag + "Sat 0 must fire NotifyConnectionRelease exactly once for "
                                    "the source C-RNTI (RemoveUe of NrUeManager, MAC/PHY/CCM, "
                                    "S1 and SRS resources)");
    }

    void DoRun() override
    {
        VerifyReleaseOnPrepFailureInLeaving(true);
        VerifyReleaseOnPrepFailureInLeaving(false);
    }
};

/**
 * @ingroup tests
 * @brief Spy UE CPHY SAP provider recording uplink frequency/bandwidth, reference signal
 *        power, and DL bandwidth reconfigurations for cross-cell SIB2 guard verification.
 */
class SpySib2UeCphySapProvider : public NrUeCphySapProvider
{
  public:
    /**
     * @brief Construct spy CPHY provider tuned to @p arfcn.
     *
     * @param arfcn Carrier ARFCN owned by this UE BWP.
     */
    explicit SpySib2UeCphySapProvider(uint32_t arfcn = 100)
        : m_arfcn(arfcn)
    {
    }

    void Reset() override
    {
    }

    void StartCellSearch(uint32_t arfcn) override
    {
        m_arfcn = arfcn;
    }

    void SynchronizeWithGnb(uint16_t cellId) override
    {
        m_cellId = cellId;
    }

    void SynchronizeWithGnb(uint16_t cellId, uint32_t arfcn) override
    {
        m_cellId = cellId;
        m_arfcn = arfcn;
    }

    uint16_t GetCellId() override
    {
        return m_cellId;
    }

    uint32_t GetArfcn() override
    {
        return m_arfcn;
    }

    void SetNumerology(uint16_t) override
    {
    }

    void SetDlBandwidth(uint16_t dlBandwidth) override
    {
        ++setDlBandwidthCount;
        lastDlBandwidth = dlBandwidth;
    }

    void ConfigureUplink(uint32_t ulArfcn, uint16_t ulBandwidth) override
    {
        ++configureUplinkCount;
        lastUlArfcn = ulArfcn;
        lastUlBandwidth = ulBandwidth;
        configureUplinkHistory.emplace_back(ulArfcn, ulBandwidth);
    }

    void ConfigureReferenceSignalPower(int8_t referenceSignalPower) override
    {
        ++configureRefSigPowerCount;
        lastRefSigPower = referenceSignalPower;
    }

    void SetRnti(uint16_t) override
    {
    }

    void SetTransmissionMode(uint8_t) override
    {
    }

    void SetSrsConfigurationIndex(uint16_t) override
    {
    }

    void SetPa(double) override
    {
    }

    void SetRsrpFilterCoefficient(uint8_t) override
    {
    }

    void ResetPhyAfterRlf() override
    {
    }

    void ResetRlfParams() override
    {
    }

    void StartInSyncDetection() override
    {
    }

    void StartRadioLinkMonitoring() override
    {
    }

    void StopRadioLinkMonitoring() override
    {
    }

    Time GetLastDciTime() override
    {
        return Seconds(0);
    }

    void SetImsi(uint64_t) override
    {
    }

    void SetSymbolsPerSlot(uint32_t) override
    {
    }

    void SetPattern(std::string) override
    {
    }

    void SetDlCtrlSyms(uint8_t) override
    {
    }

    void SetUlCtrlSyms(uint8_t) override
    {
    }

    void SetNumRbPerRbg(uint32_t) override
    {
    }

    uint32_t configureUplinkCount{0};      ///< Total ConfigureUplink calls received
    uint32_t lastUlArfcn{0};               ///< Most recent ConfigureUplink UL ARFCN
    uint16_t lastUlBandwidth{0};           ///< Most recent ConfigureUplink UL bandwidth
    std::vector<std::pair<uint32_t, uint16_t>>
        configureUplinkHistory;            ///< Sequence of (ulArfcn, ulBandwidth) calls
    uint32_t configureRefSigPowerCount{0}; ///< Total ConfigureReferenceSignalPower calls
    int8_t lastRefSigPower{0};             ///< Most recent ConfigureReferenceSignalPower value
    uint32_t setDlBandwidthCount{0};       ///< Total SetDlBandwidth calls received
    uint16_t lastDlBandwidth{0};           ///< Most recent SetDlBandwidth value

  private:
    uint16_t m_cellId{0};   ///< Synchronized cell ID
    uint32_t m_arfcn{100};  ///< Configured carrier ARFCN
};

/**
 * @ingroup tests
 * @brief Spy UE CMAC SAP provider recording RACH configuration and random access starts
 *        for cross-cell SIB2 guard verification.
 */
class SpySib2UeCmacSapProvider : public NrUeCmacSapProvider
{
  public:
    void ConfigureRach(RachConfig rc) override
    {
        ++configureRachCount;
        lastRachConfig = rc;
    }

    void StartContentionBasedRandomAccessProcedure() override
    {
        ++contentionRachCount;
    }

    void StartNonContentionBasedRandomAccessProcedure(uint16_t rnti, uint8_t, uint8_t) override
    {
        ++nonContentionRachCount;
        lastNcRachRnti = rnti;
    }

    void AddLc(uint8_t, LogicalChannelConfig, NrMacSapUser*) override
    {
    }

    void RemoveLc(uint8_t) override
    {
    }

    void Reset() override
    {
    }

    void SetRnti(uint16_t) override
    {
    }

    void NotifyConnectionSuccessful() override
    {
    }

    void SetImsi(uint64_t) override
    {
    }

    void RegisterToGnb(uint16_t cellId) override
    {
        lastRegisteredCellId = cellId;
    }

    uint32_t configureRachCount{0};      ///< Total ConfigureRach calls received
    RachConfig lastRachConfig{};         ///< Most recent RACH config applied
    uint32_t contentionRachCount{0};     ///< Contention-based RACH procedures started
    uint32_t nonContentionRachCount{0};  ///< Non-contention RACH procedures started
    uint16_t lastNcRachRnti{0};          ///< Most recent NC-RACH RNTI
    uint16_t lastRegisteredCellId{0};    ///< Most recent cellId passed to RegisterToGnb
};

/**
 * @ingroup tests
 * @brief Lightweight NrGnbNetDevice subclass that skips full PHY/MAC ConfigureCell() during
 *        Node::Initialize() so isolated protocol SIB2 tests can register gNB cellIds in
 *        NodeList without spectrum channels.
 */
class StubSib2GnbNetDevice : public NrGnbNetDevice
{
  public:
    /**
     * @brief Get the TypeId.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::StubSib2GnbNetDevice")
                                .SetParent<NrGnbNetDevice>()
                                .AddConstructor<StubSib2GnbNetDevice>();
        return tid;
    }

  protected:
    void DoInitialize() override
    {
    }
};

/**
 * @ingroup tests
 * @brief Lightweight NrUeNetDevice subclass that skips NAS initialization during
 *        Node::Initialize() so isolated NrUeRrc SIB2 tests can register UE devices in NodeList
 *        with spy PHY/MAC SAPs.
 */
class StubSib2UeNetDevice : public NrUeNetDevice
{
  public:
    /**
     * @brief Get the TypeId.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::StubSib2UeNetDevice")
                                .SetParent<NrUeNetDevice>()
                                .AddConstructor<StubSib2UeNetDevice>();
        return tid;
    }

  protected:
    void DoInitialize() override
    {
    }
};

/**
 * @ingroup tests
 * @brief Lightweight multi-BWP two-cell harness for deterministic cross-cell SIB2 delivery
 *        tests covering NrGnbRrcProtocolReal (UseRealAirDelayForSib2=true/false),
 *        NrGnbRrcProtocolIdeal, TDD/FDD inter-frequency HO/CHO, and RLF cell reselection.
 *
 * Stack-allocated SAP spies are declared before ns-3 smart pointers, and the RAII destructor
 * explicitly disposes all devices/protocols and invokes Simulator::Destroy() before any stack
 * spy unwinds.
 */
struct StaleSib2Harness
{
    static constexpr uint16_t kCell1 = 1;           ///< Source cell ID
    static constexpr uint16_t kCell2 = 2;           ///< Target cell ID
    static constexpr uint32_t kCell1DlArfcn = 100;  ///< Cell 1 DL ARFCN
    static constexpr uint32_t kCell1UlFdd = 101;    ///< Cell 1 FDD UL ARFCN
    static constexpr uint32_t kCell2DlArfcn = 200;  ///< Cell 2 DL ARFCN
    static constexpr uint32_t kCell2UlFdd = 201;    ///< Cell 2 FDD UL ARFCN
    static constexpr uint16_t kCell1UlBw = 50;      ///< Cell 1 UL bandwidth (RBs)
    static constexpr uint16_t kCell2UlBw = 25;      ///< Cell 2 UL bandwidth (RBs)
    static constexpr int8_t kCell1RefPwr = 30;      ///< Cell 1 referenceSignalPower (dBm)
    static constexpr int8_t kCell2RefPwr = 18;      ///< Cell 2 referenceSignalPower (dBm)
    static constexpr uint8_t kCell1Preambles = 52;  ///< Cell 1 numberOfRaPreambles
    static constexpr uint8_t kCell1PtxMax = 10;     ///< Cell 1 preambleTransMax
    static constexpr uint8_t kCell1RarWin = 10;     ///< Cell 1 raResponseWindowSize
    static constexpr uint8_t kCell1ConnFail = 2;    ///< Cell 1 connEstFailCount
    static constexpr uint8_t kCell2Preambles = 40;  ///< Cell 2 numberOfRaPreambles
    static constexpr uint8_t kCell2PtxMax = 20;     ///< Cell 2 preambleTransMax
    static constexpr uint8_t kCell2RarWin = 20;     ///< Cell 2 raResponseWindowSize
    static constexpr uint8_t kCell2ConnFail = 3;    ///< Cell 2 connEstFailCount

    /// Recorded Sib2Received trace event.
    struct Sib2TraceRecord
    {
        Time time;        ///< Simulation timestamp when Sib2Received fired
        uint16_t cellId;  ///< Serving cell ID reported by NrUeRrc
        uint16_t rnti;    ///< UE RNTI reported by NrUeRrc
    };

    // Stack SAP spies/stubs declared FIRST so they outlive ns-3 objects during destruction.
    std::vector<SpySib2UeCphySapProvider> cphySpies; ///< Per-BWP UE CPHY SAP spies
    std::vector<SpySib2UeCmacSapProvider> cmacSpies; ///< Per-BWP UE CMAC SAP spies
    MockPdcpWrapCcmRrcSapProvider ccmStub;           ///< Minimal UE CCM SAP provider
    MockPdcpWrapMacSapProvider macStub;              ///< Minimal UE MAC SAP provider
    RrcDispSpyUeRrcSapUser rrcUserSpy;               ///< UE RRC SAP user spy (SRB0/SRB1)
    RrcDispSpyAsSapUser asSpy;                       ///< UE AS SAP user spy
    StubGnbRrcSapProvider gnbProviderStub1;          ///< Cell 1 gNB RRC SAP provider stub
    StubGnbRrcSapProvider gnbProviderStub2;          ///< Cell 2 gNB RRC SAP provider stub
    std::vector<Sib2TraceRecord> sib2Records;        ///< Captured Sib2Received trace events

    bool isIdeal{false};                             ///< True for Ideal RRC, false for Real RRC
    bool isFdd{false};                               ///< True for 4-BWP FDD, false for 2-BWP TDD
    uint16_t cell1DlBwp{0};                          ///< Cell 1 DL BWP index
    uint16_t cell1UlBwp{0};                          ///< Cell 1 UL BWP index
    uint16_t cell2DlBwp{1};                          ///< Cell 2 DL BWP index
    uint16_t cell2UlBwp{1};                          ///< Cell 2 UL BWP index

    Ptr<Node> gnbNode1;                              ///< Cell 1 gNB node (39,000 km NTN GEO)
    Ptr<Node> gnbNode2;                              ///< Cell 2 gNB node (600 km NTN LEO)
    Ptr<Node> ueNode;                                ///< UE node at origin
    Ptr<NrGnbNetDevice> gnbDev1;                     ///< Cell 1 gNB NetDevice
    Ptr<NrGnbNetDevice> gnbDev2;                     ///< Cell 2 gNB NetDevice
    Ptr<BandwidthPartGnb> bwp1;                      ///< Cell 1 gNB BWP metadata
    Ptr<BandwidthPartGnb> bwp2;                      ///< Cell 2 gNB BWP metadata
    Ptr<nr::NrGnbRrcProtocolReal> protoReal1;        ///< Cell 1 Real RRC protocol (if !isIdeal)
    Ptr<nr::NrGnbRrcProtocolReal> protoReal2;        ///< Cell 2 Real RRC protocol (if !isIdeal)
    Ptr<NrGnbRrcProtocolIdeal> protoIdeal1;          ///< Cell 1 Ideal RRC protocol (if isIdeal)
    Ptr<NrGnbRrcProtocolIdeal> protoIdeal2;          ///< Cell 2 Ideal RRC protocol (if isIdeal)
    Ptr<NrUeNetDevice> ueDev;                        ///< UE NetDevice registered in NodeList
    Ptr<NrUeRrc> ueRrc;                              ///< Real NrUeRrc under test

    /**
     * @brief Build nodes, gNB RRC protocol instances, and multi-BWP NrUeRrc.
     *
     * @param useIdealRrc True for NrGnbRrcProtocolIdeal, false for NrGnbRrcProtocolReal.
     * @param useRealAirDelayForSib2 Value for NrGnbRrcProtocolReal::UseRealAirDelayForSib2.
     * @param fddMode If true, create 4 BWPs (separate DL/UL carriers per cell); else 2 TDD BWPs.
     */
    void Init(bool useIdealRrc, bool useRealAirDelayForSib2, bool fddMode)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        isIdeal = useIdealRrc;
        isFdd = fddMode;

        const uint16_t numBwps = fddMode ? 4u : 2u;
        cphySpies.clear();
        cphySpies.reserve(numBwps);
        cmacSpies.clear();
        cmacSpies.resize(numBwps);

        if (fddMode)
        {
            cell1DlBwp = 0;
            cell1UlBwp = 1;
            cell2DlBwp = 2;
            cell2UlBwp = 3;
            cphySpies.emplace_back(kCell1DlArfcn);
            cphySpies.emplace_back(kCell1UlFdd);
            cphySpies.emplace_back(kCell2DlArfcn);
            cphySpies.emplace_back(kCell2UlFdd);
        }
        else
        {
            cell1DlBwp = 0;
            cell1UlBwp = 0;
            cell2DlBwp = 1;
            cell2UlBwp = 1;
            cphySpies.emplace_back(kCell1DlArfcn);
            cphySpies.emplace_back(kCell2DlArfcn);
        }

        // Place Cell 1 at 39,000 km (~130.09 ms one-way light time) and Cell 2 at 600 km (~2 ms).
        gnbNode1 = CreateObject<Node>();
        gnbNode2 = CreateObject<Node>();
        ueNode = CreateObject<Node>();

        Ptr<ConstantPositionMobilityModel> mob1 = CreateObject<ConstantPositionMobilityModel>();
        mob1->SetPosition(Vector(0.0, 0.0, 39000000.0));
        gnbNode1->AggregateObject(mob1);

        Ptr<ConstantPositionMobilityModel> mob2 = CreateObject<ConstantPositionMobilityModel>();
        mob2->SetPosition(Vector(0.0, 0.0, 600000.0));
        gnbNode2->AggregateObject(mob2);

        Ptr<ConstantPositionMobilityModel> ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueNode->AggregateObject(ueMob);

        auto setupGnb = [&](Ptr<Node> node,
                            uint16_t cellId,
                            StubGnbRrcSapProvider& provStub,
                            Ptr<NrGnbNetDevice>& outDev,
                            Ptr<BandwidthPartGnb>& outBwp,
                            Ptr<nr::NrGnbRrcProtocolReal>& outReal,
                            Ptr<NrGnbRrcProtocolIdeal>& outIdeal) {
            outDev = CreateObject<StubSib2GnbNetDevice>();
            outDev->SetCellId(cellId);
            Ptr<NrGnbRrc> gnbRrc = CreateObject<NrGnbRrc>();
            gnbRrc->GetNrCcmRrcSapUser()->SetNumberOfComponentCarriers(1);
            outBwp = CreateObject<BandwidthPartGnb>();
            outBwp->SetCellId(cellId);
            outBwp->SetBwpId(0);
            Ptr<NrGnbPhy> gnbPhy = CreateObject<NrGnbPhy>();
            Ptr<NrGnbMac> gnbMac = CreateObject<NrGnbMac>();
            Ptr<NrMacSchedulerTdmaRR> gnbSched = CreateObject<NrMacSchedulerTdmaRR>();
            gnbPhy->SetPhySapUser(gnbMac->GetPhySapUser());
            gnbMac->SetNrMacSchedSapProvider(gnbSched->GetMacSchedSapProvider());
            gnbSched->SetMacSchedSapUser(gnbMac->GetNrMacSchedSapUser());
            outBwp->SetPhy(gnbPhy);
            outBwp->SetMac(gnbMac);
            outBwp->SetNrMacScheduler(gnbSched);
            std::map<uint8_t, Ptr<BandwidthPartGnb>> ccMap;
            ccMap[0] = outBwp;
            gnbRrc->ConfigureCarriers(ccMap);

            if (useIdealRrc)
            {
                outIdeal = CreateObject<NrGnbRrcProtocolIdeal>();
                outIdeal->SetNrGnbRrcSapProvider(&provStub);
                gnbRrc->SetNrGnbRrcSapUser(outIdeal->GetNrGnbRrcSapUser());
                gnbRrc->AggregateObject(outIdeal);
            }
            else
            {
                outReal = CreateObject<nr::NrGnbRrcProtocolReal>();
                outReal->SetCellId(cellId);
                outReal->SetAttribute("UseRealAirDelayForSib2",
                                      BooleanValue(useRealAirDelayForSib2));
                outReal->SetNrGnbRrcSapProvider(&provStub);
                gnbRrc->SetNrGnbRrcSapUser(outReal->GetNrGnbRrcSapUser());
                gnbRrc->AggregateObject(outReal);
            }
            outDev->SetRrc(gnbRrc);
            outDev->SetAttribute("NrGnbComponentCarrierManager",
                                 PointerValue(CreateObject<BwpManagerGnb>()));
            node->AddDevice(outDev);
        };

        setupGnb(gnbNode1, kCell1, gnbProviderStub1, gnbDev1, bwp1, protoReal1, protoIdeal1);
        setupGnb(gnbNode2, kCell2, gnbProviderStub2, gnbDev2, bwp2, protoReal2, protoIdeal2);

        ueRrc = CreateObject<NrUeRrc>();
        ueRrc->SetUseRlcSm(false);
        ueRrc->SetAttribute("EnableRachLessHandover", BooleanValue(false));
        ueRrc->GetNrCcmRrcSapUser()->SetNumberOfComponentCarriers(numBwps);
        ueRrc->InitializeSap();
        ueRrc->SetNrCcmRrcSapProvider(&ccmStub);
        ueRrc->SetNrMacSapProvider(&macStub);
        for (uint16_t i = 0; i < numBwps; ++i)
        {
            ueRrc->SetNrUeCphySapProvider(&cphySpies[i], i);
            ueRrc->SetNrUeCmacSapProvider(&cmacSpies[i], i);
        }
        rrcUserSpy.ueRrcSapProvider = ueRrc->GetNrUeRrcSapProvider();
        ueRrc->SetNrUeRrcSapUser(&rrcUserSpy);
        ueRrc->SetAsSapUser(&asSpy);
        ueRrc->SetImsi(1);
        ueRrc->InitializeSrb0();

        ueDev = CreateObject<StubSib2UeNetDevice>();
        ueDev->SetAttribute("NrUeRrc", PointerValue(ueRrc));
        ueDev->SetImsi(1);
        ueNode->AddDevice(ueDev);

        ueRrc->TraceConnectWithoutContext(
            "Sib2Received",
            MakeBoundCallback(
                +[](std::vector<Sib2TraceRecord>* out, uint64_t, uint16_t cid, uint16_t rnti) {
                    out->push_back({Simulator::Now(), cid, rnti});
                },
                &sib2Records));
    }

    /**
     * @brief Get the active gNB RRC SAP user for Cell 1 or Cell 2.
     *
     * @param cellId kCell1 or kCell2.
     * @return Pointer to the corresponding NrGnbRrcSapUser.
     */
    NrGnbRrcSapUser* GetGnbRrcSapUser(uint16_t cellId) const
    {
        if (cellId == kCell1)
        {
            return isIdeal ? protoIdeal1->GetNrGnbRrcSapUser() : protoReal1->GetNrGnbRrcSapUser();
        }
        return isIdeal ? protoIdeal2->GetNrGnbRrcSapUser() : protoReal2->GetNrGnbRrcSapUser();
    }

    /**
     * @brief Build Cell 1's SystemInformation (SIB2) with distinct UL/RACH/power parameters.
     *
     * @return Populated Cell 1 SystemInformation message.
     */
    NrRrcSap::SystemInformation MakeCell1Sib2() const
    {
        NrRrcSap::SystemInformation si{};
        si.haveSib2 = true;
        si.sib2.freqInfo.ulCarrierFreq = isFdd ? kCell1UlFdd : kCell1DlArfcn;
        si.sib2.freqInfo.ulBandwidth = kCell1UlBw;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.preambleInfo.numberOfRaPreambles =
            kCell1Preambles;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.preambleTransMax =
            kCell1PtxMax;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.raResponseWindowSize =
            kCell1RarWin;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.txFailParam.connEstFailCount =
            kCell1ConnFail;
        si.sib2.radioResourceConfigCommon.pdschConfigCommon.referenceSignalPower = kCell1RefPwr;
        return si;
    }

    /**
     * @brief Build Cell 2's SystemInformation (SIB2) with distinct UL/RACH/power parameters.
     *
     * @return Populated Cell 2 SystemInformation message.
     */
    NrRrcSap::SystemInformation MakeCell2Sib2() const
    {
        NrRrcSap::SystemInformation si{};
        si.haveSib2 = true;
        si.sib2.freqInfo.ulCarrierFreq = isFdd ? kCell2UlFdd : kCell2DlArfcn;
        si.sib2.freqInfo.ulBandwidth = kCell2UlBw;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.preambleInfo.numberOfRaPreambles =
            kCell2Preambles;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.preambleTransMax =
            kCell2PtxMax;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.raResponseWindowSize =
            kCell2RarWin;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.txFailParam.connEstFailCount =
            kCell2ConnFail;
        si.sib2.radioResourceConfigCommon.pdschConfigCommon.referenceSignalPower = kCell2RefPwr;
        return si;
    }

    /**
     * @brief Build an inter-frequency handover RrcConnectionReconfiguration targeting Cell 2.
     *
     * @return Populated handover command targeting kCell2 with Cell 2 UL and RACH config.
     */
    NrRrcSap::RrcConnectionReconfiguration MakeInterFreqHoToCell2() const
    {
        NrRrcSap::RrcConnectionReconfiguration ho{};
        ho.rrcTransactionIdentifier = 1;
        ho.haveMobilityControlInfo = true;
        ho.mobilityControlInfo.targetPhysCellId = kCell2;
        ho.mobilityControlInfo.haveCarrierFreq = true;
        ho.mobilityControlInfo.carrierFreq.dlCarrierFreq = kCell2DlArfcn;
        ho.mobilityControlInfo.carrierFreq.ulCarrierFreq = isFdd ? kCell2UlFdd : kCell2DlArfcn;
        ho.mobilityControlInfo.haveCarrierBandwidth = true;
        ho.mobilityControlInfo.carrierBandwidth.dlBandwidth = kCell2UlBw;
        ho.mobilityControlInfo.carrierBandwidth.ulBandwidth = kCell2UlBw;
        ho.mobilityControlInfo.newUeIdentity = 22;
        ho.mobilityControlInfo.haveRachConfigDedicated = true;
        ho.mobilityControlInfo.rachConfigDedicated.raPreambleIndex = 5;
        ho.mobilityControlInfo.rachConfigDedicated.raPrachMaskIndex = 0;
        ho.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.preambleInfo
            .numberOfRaPreambles = kCell2Preambles;
        ho.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
            .preambleTransMax = kCell2PtxMax;
        ho.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
            .raResponseWindowSize = kCell2RarWin;
        ho.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.txFailParam
            .connEstFailCount = kCell2ConnFail;
        ho.mobilityControlInfo.haveServingCellConfigCommon = true;
        ho.mobilityControlInfo.servingCellConfigCommon.numerology = 0;
        ho.mobilityControlInfo.servingCellConfigCommon.ulNumerology = 0;
        ho.mobilityControlInfo.servingCellConfigCommon.ulCarrierFreq =
            isFdd ? kCell2UlFdd : kCell2DlArfcn;
        ho.mobilityControlInfo.servingCellConfigCommon.symbolsPerSlot = 14;
        ho.mobilityControlInfo.servingCellConfigCommon.dlCtrlSymsNum = 1;
        ho.mobilityControlInfo.servingCellConfigCommon.ulCtrlSymsNum = 1;
        ho.mobilityControlInfo.servingCellConfigCommon.tddPattern =
            isFdd ? "DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|" : "F|F|F|F|F|F|F|F|F|F|";
        ho.mobilityControlInfo.servingCellConfigCommon.rbgSize = 1;

        ho.haveRadioResourceConfigDedicated = true;
        NrRrcSap::SrbToAddMod srb1{};
        srb1.srbIdentity = 1;
        srb1.logicalChannelConfig.priority = 1;
        srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
        srb1.logicalChannelConfig.prioritizedBitRateKbps = 100;
        srb1.logicalChannelConfig.bucketSizeDurationMs = 100;
        srb1.logicalChannelConfig.logicalChannelGroup = 0;
        ho.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);
        return ho;
    }

    /**
     * @brief Schedule initial attach of ueRrc to Cell 1 reaching CONNECTED_NORMALLY by t = 4 ms.
     */
    void ScheduleInitialAttachToCell1()
    {
        Simulator::Schedule(MilliSeconds(1), [this]() {
            ueRrc->GetAsSapProvider()->ForceCampedOnGnb(kCell1, kCell1DlArfcn);
            if (isFdd)
            {
                ueRrc->SetPrimaryUlIndex(cell1UlBwp);
            }
            ueRrc->GetAsSapProvider()->Connect();

            NrRrcSap::MasterInformationBlock mib{};
            mib.dlBandwidth = kCell1UlBw;
            mib.numerology = 0;
            ueRrc->GetNrUeCphySapUser(cell1DlBwp)
                ->RecvMasterInformationBlock(kCell1, kCell1DlArfcn, mib);

            ueRrc->GetNrUeRrcSapProvider()->RecvSystemInformation(MakeCell1Sib2());
        });

        Simulator::Schedule(MilliSeconds(2), [this]() {
            ueRrc->GetNrUeCmacSapUser(cell1UlBwp)->SetTemporaryCellRnti(11);
            ueRrc->GetNrUeCmacSapUser(cell1UlBwp)->NotifyRandomAccessSuccessful();
        });

        Simulator::Schedule(MilliSeconds(3), [this]() {
            NrRrcSap::RrcConnectionSetup setup{};
            setup.rrcTransactionIdentifier = 0;
            NrRrcSap::SrbToAddMod srb1{};
            srb1.srbIdentity = 1;
            srb1.logicalChannelConfig.priority = 1;
            srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
            srb1.logicalChannelConfig.prioritizedBitRateKbps = 100;
            srb1.logicalChannelConfig.bucketSizeDurationMs = 100;
            srb1.logicalChannelConfig.logicalChannelGroup = 0;
            setup.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);
            ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionSetup(setup);
        });
    }

    /**
     * @brief Synchronously trigger RLF on Cell 1 and reselect to Cell 2 into IDLE_WAIT_SIB2.
     */
    void ExecuteSyncRlfReselectionToCell2()
    {
        ueRrc->ForceRadioLinkFailure();

        NrUeCphySapUser::UeMeasurementsParameters measParams{};
        measParams.m_componentCarrierId = static_cast<uint8_t>(cell2DlBwp);
        NrUeCphySapUser::UeMeasurementsElement elem{};
        elem.m_cellId = kCell2;
        elem.m_rsrp = -80.0;
        elem.m_rsrq = -10.0;
        measParams.m_ueMeasurementsList.push_back(elem);
        ueRrc->GetNrUeCphySapUser(cell2DlBwp)->ReportUeMeasurements(measParams);

        NrRrcSap::MasterInformationBlock mib2{};
        mib2.dlBandwidth = kCell2UlBw;
        mib2.numerology = 0;
        ueRrc->GetNrUeCphySapUser(cell2DlBwp)
            ->RecvMasterInformationBlock(kCell2, kCell2DlArfcn, mib2);

        NrRrcSap::SystemInformationBlockType1 sib1{};
        sib1.cellAccessRelatedInfo.cellIdentity = kCell2;
        sib1.cellAccessRelatedInfo.csgIndication = false;
        sib1.cellSelectionInfo.qRxLevMin = -70;
        sib1.servingCellConfigCommon.numerology = 0;
        sib1.servingCellConfigCommon.ulNumerology = 0;
        sib1.servingCellConfigCommon.ulCarrierFreq = isFdd ? kCell2UlFdd : kCell2DlArfcn;
        sib1.servingCellConfigCommon.symbolsPerSlot = 14;
        sib1.servingCellConfigCommon.dlCtrlSymsNum = 1;
        sib1.servingCellConfigCommon.ulCtrlSymsNum = 1;
        sib1.servingCellConfigCommon.tddPattern =
            isFdd ? "DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|" : "F|F|F|F|F|F|F|F|F|F|";
        sib1.servingCellConfigCommon.rbgSize = 1;
        ueRrc->GetNrUeCphySapUser(cell2DlBwp)
            ->RecvSystemInformationBlockType1(kCell2, kCell2DlArfcn, sib1);
    }

    /**
     * @brief Count Sib2Received events recorded strictly within (@p tStart, @p tEnd].
     *
     * @param tStart Exclusive lower time bound.
     * @param tEnd Inclusive upper time bound.
     * @return Number of Sib2Received trace events in the window.
     */
    uint32_t CountSib2InWindow(Time tStart, Time tEnd) const
    {
        uint32_t count = 0;
        for (const auto& rec : sib2Records)
        {
            if (rec.time > tStart && rec.time <= tEnd)
            {
                ++count;
            }
        }
        return count;
    }

    /**
     * @brief Dispose all ns-3 devices/protocols and destroy simulator before stack spies unwind.
     */
    ~StaleSib2Harness()
    {
        if (protoReal1)
        {
            protoReal1->SetNrGnbRrcSapProvider(nullptr);
            protoReal1 = nullptr;
        }
        if (protoReal2)
        {
            protoReal2->SetNrGnbRrcSapProvider(nullptr);
            protoReal2 = nullptr;
        }
        if (protoIdeal1)
        {
            protoIdeal1->SetNrGnbRrcSapProvider(nullptr);
            protoIdeal1 = nullptr;
        }
        if (protoIdeal2)
        {
            protoIdeal2->SetNrGnbRrcSapProvider(nullptr);
            protoIdeal2 = nullptr;
        }
        if (ueDev)
        {
            ueDev->Dispose();
            ueDev = nullptr;
        }
        ueRrc = nullptr;
        if (gnbDev1)
        {
            gnbDev1->Dispose();
            gnbDev1 = nullptr;
        }
        if (gnbDev2)
        {
            gnbDev2->Dispose();
            gnbDev2 = nullptr;
        }
        if (bwp1)
        {
            bwp1->Dispose();
            bwp1 = nullptr;
        }
        if (bwp2)
        {
            bwp2->Dispose();
            bwp2 = nullptr;
        }
        gnbNode1 = nullptr;
        gnbNode2 = nullptr;
        ueNode = nullptr;
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 Sec. 5.2.2.2 and Sec. 5.2.2.4 delivery-time cellId validation
 *        for delayed cross-cell SIB2 across Real RRC (UseRealAirDelayForSib2=true and false),
 *        Ideal RRC, and NrUeRrc::DoRecvSystemInformation():
 *        - Sub-test A: NrGnbRrcProtocolReal (UseRealAirDelayForSib2=true, ~130 ms NTN one-way
 *          delay) + inter-frequency HO (TDD and FDD) to Cell 2; delayed Cell 1 SIB2 must not
 *          overwrite target UL ARFCN, UL bandwidth, PHY uplink/refPower/FDD-DL-BW config, or
 *          MAC RACH config;
 *        - Sub-test B: NrGnbRrcProtocolReal (UseRealAirDelayForSib2=true, ~130 ms NTN delay)
 *          + autonomous CondEventT1 inter-frequency CHO to Cell 2 (in CONNECTED_HANDOVER);
 *          delayed Cell 1 SIB2 must not overwrite target mobilityControlInfo UL/RACH config;
 *        - Sub-test C: NrGnbRrcProtocolReal (UseRealAirDelayForSib2=true, ~130 ms NTN delay)
 *          + RLF cell reselection to Cell 2 (IDLE_WAIT_SIB2); delayed Cell 1 SIB2 must not
 *          apply Cell 1 config or trigger StartConnection(), while Cell 2's subsequent SIB2
 *          must apply Cell 2 config and start contention-based RACH;
 *        - Sub-test D: NrGnbRrcProtocolReal (UseRealAirDelayForSib2=false, 0 ms delay)
 *          same-timestamp HO and RLF IDLE_WAIT_SIB2 races must drop stale Cell 1 SIB2 on
 *          delivery;
 *        - Sub-test E: NrGnbRrcProtocolIdeal same-timestamp HO and RLF IDLE_WAIT_SIB2 races
 *          must drop stale Cell 1 SIB2 (covering both immediate and scheduled delivery paths)
 *          while still delivering legitimate Cell 2 SIB2;
 *        - Sub-test F: Full-stack NrHelper inter-frequency Real RRC handover with
 *          UseRealAirDelayForSib2=true (~130 ms source SIB2 air delay) verifying NrUeRrc
 *          UL bandwidth and NrUeMac RACH config survive Cell 1's late-arriving SIB2.
 */
class NrNtnStaleCrossCellSib2GuardTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnStaleCrossCellSib2GuardTestCase()
        : TestCase("3GPP TS 38.331 5.2.2.2 and 5.2.2.4 delivery-time cellId guard against stale "
                   "cross-cell SIB2 in Real and Ideal RRC")
    {
    }

  private:
    /**
     * @brief Sub-test A: Real RRC with UseRealAirDelayForSib2=true (~130 ms NTN air delay)
     *        and inter-frequency handover to Cell 2 (TDD or FDD).
     *
     * @param fddMode False for 2-BWP TDD, true for 4-BWP FDD.
     */
    void VerifyRealRrcDelayedSib2AfterInterFreqHo(bool fddMode)
    {
        const std::string tag = fddMode ? "[Sub-test A-FDD: Real ~130ms HO] "
                                        : "[Sub-test A-TDD: Real ~130ms HO] ";
        const uint32_t cell2UlArfcn =
            fddMode ? StaleSib2Harness::kCell2UlFdd : StaleSib2Harness::kCell2DlArfcn;

        StaleSib2Harness h;
        h.Init(false, true, fddMode);
        h.ScheduleInitialAttachToCell1();

        bool cell1AtSend = false;
        uint16_t cellAt60 = 0;
        NrUeRrc::State stateAt60 = NrUeRrc::IDLE_START;
        uint8_t ulBwAt60 = 0;
        uint32_t ulCfgCountAt60 = 0;
        uint32_t dlPhyUlCfgCountAt60 = 0;
        uint32_t refPwrCountAt60 = 0;
        uint32_t ulSetDlBwCountAt60 = 0;
        uint32_t rachCfgCountAt60 = 0;

        // t = 10 ms: Cell 1 broadcasts SIB2 while UE is on Cell 1 (~130.09 ms -> t ~ 140.09 ms).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            cell1AtSend = (h.ueRrc->GetCellId() == StaleSib2Harness::kCell1) &&
                          (h.ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY);
            h.GetGnbRrcSapUser(StaleSib2Harness::kCell1)
                ->SendSystemInformation(StaleSib2Harness::kCell1, h.MakeCell1Sib2());
        });

        // t = 30 ms: Inter-frequency HO to Cell 2; t = 35 ms: RA completes on Cell 2.
        Simulator::Schedule(MilliSeconds(30), [&]() {
            h.ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(
                h.MakeInterFreqHoToCell2());
        });
        Simulator::Schedule(MilliSeconds(35), [&]() {
            h.ueRrc->GetNrUeCmacSapUser(h.cell2UlBwp)->NotifyRandomAccessSuccessful();
        });

        // t = 50 ms: Cell 2 sends its own SIB2 (600 km -> arrives at t ~ 52.00 ms).
        Simulator::Schedule(MilliSeconds(50), [&]() {
            h.GetGnbRrcSapUser(StaleSib2Harness::kCell2)
                ->SendSystemInformation(StaleSib2Harness::kCell2, h.MakeCell2Sib2());
        });

        // t = 60 ms: Pre-arrival checkpoint confirming Cell 2 parameters are active.
        Simulator::Schedule(MilliSeconds(60), [&]() {
            cellAt60 = h.ueRrc->GetCellId();
            stateAt60 = h.ueRrc->GetState();
            ulBwAt60 = h.ueRrc->GetUlBandwidth();
            ulCfgCountAt60 = h.cphySpies[h.cell2UlBwp].configureUplinkCount;
            dlPhyUlCfgCountAt60 = h.cphySpies[h.cell2DlBwp].configureUplinkCount;
            refPwrCountAt60 = h.cphySpies[h.cell2UlBwp].configureRefSigPowerCount;
            ulSetDlBwCountAt60 = h.cphySpies[h.cell2UlBwp].setDlBandwidthCount;
            rachCfgCountAt60 = h.cmacSpies[h.cell2UlBwp].configureRachCount;
        });

        Simulator::Stop(MilliSeconds(200));
        Simulator::Run();

        const uint32_t staleSib2Count = h.CountSib2InWindow(MilliSeconds(60), MilliSeconds(200));
        const uint32_t cell2Sib2Count = h.CountSib2InWindow(MilliSeconds(49), MilliSeconds(60));
        const auto& ulPhy = h.cphySpies[h.cell2UlBwp];
        const auto& dlPhy = h.cphySpies[h.cell2DlBwp];
        const auto& ulMac = h.cmacSpies[h.cell2UlBwp];

        NS_TEST_ASSERT_MSG_EQ(cell1AtSend,
                              true,
                              tag + "UE must be CONNECTED_NORMALLY on Cell 1 at SIB2 send time");
        NS_TEST_ASSERT_MSG_EQ(cellAt60, StaleSib2Harness::kCell2, tag + "UE must move to Cell 2");
        NS_TEST_ASSERT_MSG_EQ(stateAt60,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag + "UE must finish HO to Cell 2 before t = 60 ms");
        NS_TEST_ASSERT_MSG_EQ(cell2Sib2Count,
                              1u,
                              tag + "Legitimate Cell 2 SIB2 must be delivered before t = 60 ms");
        NS_TEST_ASSERT_MSG_EQ(+ulBwAt60,
                              +StaleSib2Harness::kCell2UlBw,
                              tag + "Cell 2 UL bandwidth must be active at t = 60 ms");

        NS_TEST_EXPECT_MSG_EQ(staleSib2Count,
                              0u,
                              tag + "Delayed Cell 1 SIB2 (~130 ms) must be dropped on delivery "
                                    "and must not fire Sib2Received on Cell 2");
        NS_TEST_EXPECT_MSG_EQ(+h.ueRrc->GetUlBandwidth(),
                              +StaleSib2Harness::kCell2UlBw,
                              tag + "Delayed Cell 1 SIB2 must not overwrite target UL bandwidth");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.configureUplinkCount,
                              ulCfgCountAt60,
                              tag + "Delayed Cell 1 SIB2 must not invoke ConfigureUplink on "
                                    "Cell 2 primary UL PHY");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlArfcn,
                              cell2UlArfcn,
                              tag + "Cell 2 UL PHY ARFCN must not be overwritten with Cell 1");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlBandwidth,
                              StaleSib2Harness::kCell2UlBw,
                              tag + "Cell 2 UL PHY bandwidth must remain Cell 2's value");
        NS_TEST_EXPECT_MSG_EQ(dlPhy.configureUplinkCount,
                              dlPhyUlCfgCountAt60,
                              tag + "Delayed Cell 1 SIB2 must not invoke ConfigureUplink on "
                                    "Cell 2 primary DL PHY");
        NS_TEST_EXPECT_MSG_EQ(dlPhy.lastUlArfcn,
                              cell2UlArfcn,
                              tag + "Cell 2 DL PHY UL ARFCN must remain Cell 2's value");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.configureRefSigPowerCount,
                              refPwrCountAt60,
                              tag + "Delayed Cell 1 SIB2 must not overwrite referenceSignalPower");
        NS_TEST_EXPECT_MSG_EQ(+ulPhy.lastRefSigPower,
                              +StaleSib2Harness::kCell2RefPwr,
                              tag + "Cell 2 referenceSignalPower must remain Cell 2's value");
        if (fddMode)
        {
            NS_TEST_EXPECT_MSG_EQ(ulPhy.setDlBandwidthCount,
                                  ulSetDlBwCountAt60,
                                  tag + "Delayed Cell 1 SIB2 must not overwrite FDD UL PHY "
                                        "SetDlBandwidth");
            NS_TEST_EXPECT_MSG_EQ(ulPhy.lastDlBandwidth,
                                  StaleSib2Harness::kCell2UlBw,
                                  tag + "FDD UL PHY SetDlBandwidth must remain Cell 2's UL BW");
        }
        NS_TEST_EXPECT_MSG_EQ(ulMac.configureRachCount,
                              rachCfgCountAt60,
                              tag + "Delayed Cell 1 SIB2 must not overwrite Cell 2 MAC RACH");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.numberOfRaPreambles,
                              +StaleSib2Harness::kCell2Preambles,
                              tag + "Cell 2 numberOfRaPreambles must not be overwritten");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.preambleTransMax,
                              +StaleSib2Harness::kCell2PtxMax,
                              tag + "Cell 2 preambleTransMax must not be overwritten");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.raResponseWindowSize,
                              +StaleSib2Harness::kCell2RarWin,
                              tag + "Cell 2 raResponseWindowSize must not be overwritten");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.connEstFailCount,
                              +StaleSib2Harness::kCell2ConnFail,
                              tag + "Cell 2 connEstFailCount must not be overwritten");
    }

    /**
     * @brief Sub-test B: Real RRC with UseRealAirDelayForSib2=true (~130 ms NTN delay) and
     *        autonomous CondEventT1 inter-frequency CHO to Cell 2 remaining in
     *        CONNECTED_HANDOVER when Cell 1's delayed SIB2 arrives.
     */
    void VerifyRealRrcDelayedSib2DuringInterFreqCho()
    {
        const std::string tag = "[Sub-test B: Real ~130ms CHO CONNECTED_HANDOVER] ";

        StaleSib2Harness h;
        h.Init(false, true, false);
        h.ScheduleInitialAttachToCell1();

        bool cell1AtSend = false;
        uint16_t cellAt60 = 0;
        NrUeRrc::State stateAt60 = NrUeRrc::IDLE_START;
        uint32_t ulCfgCountAt60 = 0;
        uint32_t refPwrCountAt60 = 0;
        uint32_t rachCfgCountAt60 = 0;

        // t = 5 ms: Configure CondEventT1 CHO targeting Cell 2 at t = 40 ms.
        Simulator::Schedule(MilliSeconds(5), [&]() {
            NrRrcSap::RrcConnectionReconfiguration choCfg{};
            choCfg.rrcTransactionIdentifier = 2;
            choCfg.haveConditionalReconfiguration = true;
            NrRrcSap::CondReconfigToAddMod item{};
            item.condReconfigId = 1;
            NrRrcSap::CondTriggerConfig cond{};
            cond.eventType = NrRrcSap::CondTriggerConfig::COND_EVENT_T1;
            cond.t1Threshold = MilliSeconds(40);
            cond.t1Duration = MilliSeconds(100);
            cond.timeToTrigger = MilliSeconds(0);
            item.condExecutionCond.push_back(cond);
            item.condRrcReconfig = std::make_shared<NrRrcSap::RrcConnectionReconfiguration>(
                h.MakeInterFreqHoToCell2());
            choCfg.conditionalReconfiguration.condReconfigToAddModList.push_back(item);
            h.ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(choCfg);
        });

        // t = 10 ms: Cell 1 broadcasts SIB2 while UE is on Cell 1 (~130.09 ms -> t ~ 140.09 ms).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            cell1AtSend = (h.ueRrc->GetCellId() == StaleSib2Harness::kCell1) &&
                          (h.ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY);
            h.GetGnbRrcSapUser(StaleSib2Harness::kCell1)
                ->SendSystemInformation(StaleSib2Harness::kCell1, h.MakeCell1Sib2());
        });

        // t = 60 ms: CHO executed at t = 40 ms; UE is in CONNECTED_HANDOVER on Cell 2.
        Simulator::Schedule(MilliSeconds(60), [&]() {
            cellAt60 = h.ueRrc->GetCellId();
            stateAt60 = h.ueRrc->GetState();
            ulCfgCountAt60 = h.cphySpies[h.cell2UlBwp].configureUplinkCount;
            refPwrCountAt60 = h.cphySpies[h.cell2UlBwp].configureRefSigPowerCount;
            rachCfgCountAt60 = h.cmacSpies[h.cell2UlBwp].configureRachCount;
        });

        Simulator::Stop(MilliSeconds(200));
        Simulator::Run();

        const uint32_t staleSib2Count = h.CountSib2InWindow(MilliSeconds(60), MilliSeconds(200));
        const auto& ulPhy = h.cphySpies[h.cell2UlBwp];
        const auto& ulMac = h.cmacSpies[h.cell2UlBwp];

        NS_TEST_ASSERT_MSG_EQ(cell1AtSend,
                              true,
                              tag + "UE must be CONNECTED_NORMALLY on Cell 1 at SIB2 send time");
        NS_TEST_ASSERT_MSG_EQ(cellAt60,
                              StaleSib2Harness::kCell2,
                              tag + "Autonomous CondEventT1 CHO must move UE to Cell 2");
        NS_TEST_ASSERT_MSG_EQ(stateAt60,
                              NrUeRrc::CONNECTED_HANDOVER,
                              tag + "UE must be in CONNECTED_HANDOVER on Cell 2 at t = 60 ms");

        NS_TEST_EXPECT_MSG_EQ(staleSib2Count,
                              0u,
                              tag + "Delayed Cell 1 SIB2 must be dropped during Cell 2 CHO");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.configureUplinkCount,
                              ulCfgCountAt60,
                              tag + "Delayed Cell 1 SIB2 must not overwrite CHO UL PHY config");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlArfcn,
                              StaleSib2Harness::kCell2DlArfcn,
                              tag + "Cell 2 CHO UL ARFCN must remain Cell 2's value");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlBandwidth,
                              StaleSib2Harness::kCell2UlBw,
                              tag + "Cell 2 CHO UL bandwidth must remain Cell 2's value");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.configureRefSigPowerCount,
                              refPwrCountAt60,
                              tag + "Delayed Cell 1 SIB2 must not apply Cell 1 refPower during "
                                    "Cell 2 CHO");
        NS_TEST_EXPECT_MSG_EQ(ulMac.configureRachCount,
                              rachCfgCountAt60,
                              tag + "Delayed Cell 1 SIB2 must not overwrite CHO MAC RACH config");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.numberOfRaPreambles,
                              +StaleSib2Harness::kCell2Preambles,
                              tag + "CHO MAC numberOfRaPreambles must remain Cell 2's value");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.preambleTransMax,
                              +StaleSib2Harness::kCell2PtxMax,
                              tag + "CHO MAC preambleTransMax must remain Cell 2's value");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.raResponseWindowSize,
                              +StaleSib2Harness::kCell2RarWin,
                              tag + "CHO MAC raResponseWindowSize must remain Cell 2's value");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.connEstFailCount,
                              +StaleSib2Harness::kCell2ConnFail,
                              tag + "CHO MAC connEstFailCount must remain Cell 2's value");
    }

    /**
     * @brief Sub-test C: Real RRC with UseRealAirDelayForSib2=true (~130 ms NTN delay) and
     *        RLF cell reselection to Cell 2 into IDLE_WAIT_SIB2. Delayed Cell 1 SIB2 must not
     *        apply Cell 1 parameters or trigger StartConnection(); Cell 2's subsequent SIB2
     *        must apply Cell 2 parameters and start contention-based RACH.
     */
    void VerifyRealRrcDelayedSib2AfterRlfReselectionIdleWaitSib2()
    {
        const std::string tag = "[Sub-test C: Real ~130ms RLF IDLE_WAIT_SIB2] ";

        StaleSib2Harness h;
        h.Init(false, true, false);
        h.ScheduleInitialAttachToCell1();

        bool cell1AtSend = false;
        uint16_t cellAt60 = 0;
        NrUeRrc::State stateAt60 = NrUeRrc::IDLE_START;
        NrUeRrc::State stateAt170 = NrUeRrc::IDLE_START;
        uint32_t contentionRachAt170 = 999;
        uint32_t configureRachAt170 = 999;
        uint32_t configureUlAt170 = 999;
        uint32_t refPwrAt170 = 999;

        // t = 10 ms: Cell 1 broadcasts SIB2 (~130.09 ms -> arrives at t ~ 140.09 ms).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            cell1AtSend = (h.ueRrc->GetCellId() == StaleSib2Harness::kCell1) &&
                          (h.ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY);
            h.GetGnbRrcSapUser(StaleSib2Harness::kCell1)
                ->SendSystemInformation(StaleSib2Harness::kCell1, h.MakeCell1Sib2());
        });

        // t = 30 ms: RLF on Cell 1 -> cell reselection to Cell 2 -> IDLE_WAIT_SIB2.
        Simulator::Schedule(MilliSeconds(30), [&]() { h.ExecuteSyncRlfReselectionToCell2(); });

        Simulator::Schedule(MilliSeconds(60), [&]() {
            cellAt60 = h.ueRrc->GetCellId();
            stateAt60 = h.ueRrc->GetState();
        });

        // t = 170 ms: After Cell 1's delayed SIB2 (~140.09 ms), before Cell 2's SIB2 (180 ms).
        Simulator::Schedule(MilliSeconds(170), [&]() {
            stateAt170 = h.ueRrc->GetState();
            contentionRachAt170 = h.cmacSpies[h.cell2UlBwp].contentionRachCount;
            configureRachAt170 = h.cmacSpies[h.cell2UlBwp].configureRachCount;
            configureUlAt170 = h.cphySpies[h.cell2UlBwp].configureUplinkCount;
            refPwrAt170 = h.cphySpies[h.cell2UlBwp].configureRefSigPowerCount;
        });

        // t = 180 ms: Positive follow-up -- Cell 2 sends its own legitimate SIB2 (~2 ms delay).
        Simulator::Schedule(MilliSeconds(180), [&]() {
            h.GetGnbRrcSapUser(StaleSib2Harness::kCell2)
                ->SendSystemInformation(StaleSib2Harness::kCell2, h.MakeCell2Sib2());
        });

        Simulator::Stop(MilliSeconds(220));
        Simulator::Run();

        const uint32_t staleSib2Count = h.CountSib2InWindow(MilliSeconds(60), MilliSeconds(170));
        const uint32_t validSib2Count = h.CountSib2InWindow(MilliSeconds(170), MilliSeconds(220));
        const auto& ulPhy = h.cphySpies[h.cell2UlBwp];
        const auto& ulMac = h.cmacSpies[h.cell2UlBwp];

        NS_TEST_ASSERT_MSG_EQ(cell1AtSend,
                              true,
                              tag + "UE must be CONNECTED_NORMALLY on Cell 1 at SIB2 send time");
        NS_TEST_ASSERT_MSG_EQ(cellAt60,
                              StaleSib2Harness::kCell2,
                              tag + "RLF reselection must camp UE on Cell 2");
        NS_TEST_ASSERT_MSG_EQ(stateAt60,
                              NrUeRrc::IDLE_WAIT_SIB2,
                              tag + "UE must be in IDLE_WAIT_SIB2 on Cell 2 at t = 60 ms");

        // Negative assertions: delayed Cell 1 SIB2 must NOT apply or start connection.
        NS_TEST_EXPECT_MSG_EQ(staleSib2Count,
                              0u,
                              tag + "Delayed Cell 1 SIB2 must not be accepted in IDLE_WAIT_SIB2");
        NS_TEST_EXPECT_MSG_EQ(stateAt170,
                              NrUeRrc::IDLE_WAIT_SIB2,
                              tag + "Delayed Cell 1 SIB2 must not trigger StartConnection() "
                                    "(must remain in IDLE_WAIT_SIB2 until Cell 2 SIB2 arrives)");
        NS_TEST_EXPECT_MSG_EQ(contentionRachAt170,
                              0u,
                              tag + "Delayed Cell 1 SIB2 must not start contention-based RACH");
        NS_TEST_EXPECT_MSG_EQ(configureRachAt170,
                              0u,
                              tag + "Delayed Cell 1 SIB2 must not configure Cell 2 MAC RACH");
        NS_TEST_EXPECT_MSG_EQ(configureUlAt170,
                              0u,
                              tag + "Delayed Cell 1 SIB2 must not configure Cell 2 UL PHY");
        NS_TEST_EXPECT_MSG_EQ(refPwrAt170,
                              0u,
                              tag + "Delayed Cell 1 SIB2 must not configure Cell 2 refPower");

        // Positive assertions: Cell 2's own SIB2 at t = 180 ms must connect with Cell 2 config.
        NS_TEST_EXPECT_MSG_EQ(validSib2Count,
                              1u,
                              tag + "Legitimate Cell 2 SIB2 must be accepted in IDLE_WAIT_SIB2");
        NS_TEST_EXPECT_MSG_EQ(h.ueRrc->GetState(),
                              NrUeRrc::IDLE_RANDOM_ACCESS,
                              tag + "Legitimate Cell 2 SIB2 must trigger StartConnection() -> "
                                    "IDLE_RANDOM_ACCESS");
        NS_TEST_EXPECT_MSG_EQ(ulMac.contentionRachCount,
                              1u,
                              tag + "Exactly one contention-based RACH must start on Cell 2 SIB2");
        NS_TEST_EXPECT_MSG_EQ(ulMac.lastRegisteredCellId,
                              StaleSib2Harness::kCell2,
                              tag + "Contention-based RACH must target Cell 2");
        NS_TEST_EXPECT_MSG_EQ(+h.ueRrc->GetUlBandwidth(),
                              +StaleSib2Harness::kCell2UlBw,
                              tag + "Cell 2 UL bandwidth must be applied on Cell 2 SIB2");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlArfcn,
                              StaleSib2Harness::kCell2DlArfcn,
                              tag + "Cell 2 UL ARFCN must be applied on Cell 2 SIB2");
        NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlBandwidth,
                              StaleSib2Harness::kCell2UlBw,
                              tag + "Cell 2 UL PHY bandwidth must be applied on Cell 2 SIB2");
        NS_TEST_EXPECT_MSG_EQ(+ulPhy.lastRefSigPower,
                              +StaleSib2Harness::kCell2RefPwr,
                              tag + "Cell 2 referenceSignalPower must be applied on Cell 2 SIB2");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.numberOfRaPreambles,
                              +StaleSib2Harness::kCell2Preambles,
                              tag + "Cell 2 numberOfRaPreambles must be applied on Cell 2 SIB2");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.preambleTransMax,
                              +StaleSib2Harness::kCell2PtxMax,
                              tag + "Cell 2 preambleTransMax must be applied on Cell 2 SIB2");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.raResponseWindowSize,
                              +StaleSib2Harness::kCell2RarWin,
                              tag + "Cell 2 raResponseWindowSize must be applied on Cell 2 SIB2");
        NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.connEstFailCount,
                              +StaleSib2Harness::kCell2ConnFail,
                              tag + "Cell 2 connEstFailCount must be applied on Cell 2 SIB2");
    }

    /**
     * @brief Sub-tests D (Real RRC, UseRealAirDelayForSib2=false, 0 ms delay) and E (Ideal RRC,
     *        NrGnbRrcProtocolIdeal, 0 ms delay): same-timestamp inter-frequency HO race and
     *        same-timestamp RLF reselection (IDLE_WAIT_SIB2) race.
     *
     * @param useIdealRrc True for NrGnbRrcProtocolIdeal (Sub-test E), false for
     *                    NrGnbRrcProtocolReal with UseRealAirDelayForSib2=false (Sub-test D).
     */
    void VerifyZeroDelaySameTickCrossCellRaces(bool useIdealRrc)
    {
        // Part 1: Inter-frequency HO race at t = 20 ms.
        // FIFO order at t = 20 ms:
        //   1) RecvRrcConnectionReconfiguration(hoToCell2) queues DoRecvRrcConnectionReconfig (E3)
        //   2) SendSystemInformation(cell1, sib2Cell1) runs while UE is STILL on cell1, queueing
        //      SIB2 delivery (E4, and E5 in unfixed Ideal RRC)
        //   3) DoRecvRrcConnectionReconfig (E3) synchronously switches UE to cell2 with cell2
        //      config
        //   4) Queued Cell 1 SIB2 delivery (E4/E5) runs with UE already on cell2 and must drop.
        {
            const std::string tag = useIdealRrc ? "[Sub-test E1: Ideal RRC same-tick HO] "
                                                : "[Sub-test D1: Real 0ms same-tick HO] ";
            StaleSib2Harness h;
            h.Init(useIdealRrc, false, false);
            h.ScheduleInitialAttachToCell1();

            bool cell1AtSend = false;

            Simulator::Schedule(MilliSeconds(15), [&]() {
                Simulator::Schedule(MilliSeconds(5), [&]() {
                    h.ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(
                        h.MakeInterFreqHoToCell2());
                });
                Simulator::Schedule(MilliSeconds(5), [&]() {
                    cell1AtSend = (h.ueRrc->GetCellId() == StaleSib2Harness::kCell1) &&
                                  (h.ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY);
                    h.GetGnbRrcSapUser(StaleSib2Harness::kCell1)
                        ->SendSystemInformation(StaleSib2Harness::kCell1, h.MakeCell1Sib2());
                });
            });

            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();

            const uint32_t staleSib2Count =
                h.CountSib2InWindow(MilliSeconds(19), MilliSeconds(40));
            const auto& ulPhy = h.cphySpies[h.cell2UlBwp];
            const auto& ulMac = h.cmacSpies[h.cell2UlBwp];

            NS_TEST_ASSERT_MSG_EQ(cell1AtSend,
                                  true,
                                  tag + "UE must still be on Cell 1 when SendSystemInformation "
                                        "runs so delivery-time validation is strictly exercised");
            NS_TEST_ASSERT_MSG_EQ(h.ueRrc->GetCellId(),
                                  StaleSib2Harness::kCell2,
                                  tag + "UE must have switched to Cell 2 via HO");

            NS_TEST_EXPECT_MSG_EQ(staleSib2Count,
                                  0u,
                                  tag + "Same-tick queued Cell 1 SIB2 must be dropped after HO "
                                        "switches UE to Cell 2");
            NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlArfcn,
                                  StaleSib2Harness::kCell2DlArfcn,
                                  tag + "Cell 2 UL ARFCN must not be overwritten by Cell 1 SIB2");
            NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlBandwidth,
                                  StaleSib2Harness::kCell2UlBw,
                                  tag + "Cell 2 UL BW must not be overwritten by Cell 1 SIB2");
            NS_TEST_EXPECT_MSG_EQ(ulPhy.configureRefSigPowerCount,
                                  0u,
                                  tag + "Cell 1 referenceSignalPower must not be applied on "
                                        "Cell 2");
            NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.numberOfRaPreambles,
                                  +StaleSib2Harness::kCell2Preambles,
                                  tag + "Cell 2 numberOfRaPreambles must not be overwritten");
            NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.preambleTransMax,
                                  +StaleSib2Harness::kCell2PtxMax,
                                  tag + "Cell 2 preambleTransMax must not be overwritten");
            NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.raResponseWindowSize,
                                  +StaleSib2Harness::kCell2RarWin,
                                  tag + "Cell 2 raResponseWindowSize must not be overwritten");
            NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.connEstFailCount,
                                  +StaleSib2Harness::kCell2ConnFail,
                                  tag + "Cell 2 connEstFailCount must not be overwritten");
        }

        // Part 2: RLF cell reselection to Cell 2 (IDLE_WAIT_SIB2) race at t = 20 ms, followed
        // by positive control Cell 2 SIB2 at t = 40 ms.
        // FIFO order at t = 20 ms:
        //   1) SendSystemInformation(cell1, sib2Cell1) runs while UE is STILL on cell1, queueing
        //      SIB2 delivery (E3, and E4 in unfixed Ideal RRC)
        //   2) ExecuteSyncRlfReselectionToCell2() synchronously moves UE to Cell 2 IDLE_WAIT_SIB2
        //   3) Queued Cell 1 SIB2 delivery runs with UE on Cell 2 IDLE_WAIT_SIB2 and must drop.
        {
            const std::string tag = useIdealRrc
                                        ? "[Sub-test E2: Ideal RRC same-tick RLF IDLE_WAIT_SIB2] "
                                        : "[Sub-test D2: Real 0ms same-tick RLF IDLE_WAIT_SIB2] ";
            StaleSib2Harness h;
            h.Init(useIdealRrc, false, false);
            h.ScheduleInitialAttachToCell1();

            bool cell1AtSend = false;
            NrUeRrc::State stateAt30 = NrUeRrc::IDLE_START;
            uint32_t contentionRachAt30 = 999;
            uint32_t configureRachAt30 = 999;
            uint32_t configureUlAt30 = 999;
            uint32_t refPwrAt30 = 999;

            Simulator::Schedule(MilliSeconds(15), [&]() {
                Simulator::Schedule(MilliSeconds(5), [&]() {
                    cell1AtSend = (h.ueRrc->GetCellId() == StaleSib2Harness::kCell1) &&
                                  (h.ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY);
                    h.GetGnbRrcSapUser(StaleSib2Harness::kCell1)
                        ->SendSystemInformation(StaleSib2Harness::kCell1, h.MakeCell1Sib2());
                });
                Simulator::Schedule(MilliSeconds(5),
                                    [&]() { h.ExecuteSyncRlfReselectionToCell2(); });
            });

            Simulator::Schedule(MilliSeconds(30), [&]() {
                stateAt30 = h.ueRrc->GetState();
                contentionRachAt30 = h.cmacSpies[h.cell2UlBwp].contentionRachCount;
                configureRachAt30 = h.cmacSpies[h.cell2UlBwp].configureRachCount;
                configureUlAt30 = h.cphySpies[h.cell2UlBwp].configureUplinkCount;
                refPwrAt30 = h.cphySpies[h.cell2UlBwp].configureRefSigPowerCount;
            });

            // Positive control: Cell 2 sends its own SIB2 at t = 40 ms.
            Simulator::Schedule(MilliSeconds(40), [&]() {
                h.GetGnbRrcSapUser(StaleSib2Harness::kCell2)
                    ->SendSystemInformation(StaleSib2Harness::kCell2, h.MakeCell2Sib2());
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            const uint32_t staleSib2Count =
                h.CountSib2InWindow(MilliSeconds(19), MilliSeconds(30));
            const uint32_t validSib2Count =
                h.CountSib2InWindow(MilliSeconds(30), MilliSeconds(60));
            const auto& ulPhy = h.cphySpies[h.cell2UlBwp];
            const auto& ulMac = h.cmacSpies[h.cell2UlBwp];

            NS_TEST_ASSERT_MSG_EQ(cell1AtSend,
                                  true,
                                  tag + "UE must still be on Cell 1 when SendSystemInformation "
                                        "runs");
            NS_TEST_EXPECT_MSG_EQ(staleSib2Count,
                                  0u,
                                  tag + "Same-tick queued Cell 1 SIB2 must be dropped after RLF "
                                        "reselection to Cell 2 IDLE_WAIT_SIB2");
            NS_TEST_EXPECT_MSG_EQ(stateAt30,
                                  NrUeRrc::IDLE_WAIT_SIB2,
                                  tag + "Stale Cell 1 SIB2 must not call StartConnection()");
            NS_TEST_EXPECT_MSG_EQ(contentionRachAt30,
                                  0u,
                                  tag + "Stale Cell 1 SIB2 must not start contention-based RACH");
            NS_TEST_EXPECT_MSG_EQ(configureRachAt30,
                                  0u,
                                  tag + "Stale Cell 1 SIB2 must not configure Cell 2 MAC RACH");
            NS_TEST_EXPECT_MSG_EQ(configureUlAt30,
                                  0u,
                                  tag + "Stale Cell 1 SIB2 must not configure Cell 2 UL PHY");
            NS_TEST_EXPECT_MSG_EQ(refPwrAt30,
                                  0u,
                                  tag + "Stale Cell 1 SIB2 must not apply Cell 1 refPower");

            // Positive control: legitimate Cell 2 SIB2 must be accepted and start connection.
            NS_TEST_EXPECT_MSG_GT_OR_EQ(validSib2Count,
                                        1u,
                                        tag + "Legitimate Cell 2 SIB2 must be delivered and "
                                              "accepted");
            NS_TEST_EXPECT_MSG_EQ(h.ueRrc->GetState(),
                                  NrUeRrc::IDLE_RANDOM_ACCESS,
                                  tag + "Legitimate Cell 2 SIB2 must transition to "
                                        "IDLE_RANDOM_ACCESS");
            NS_TEST_EXPECT_MSG_EQ(ulMac.contentionRachCount,
                                  1u,
                                  tag + "Legitimate Cell 2 SIB2 must start contention-based RACH");
            NS_TEST_EXPECT_MSG_EQ(+h.ueRrc->GetUlBandwidth(),
                                  +StaleSib2Harness::kCell2UlBw,
                                  tag + "Cell 2 UL bandwidth must be active after Cell 2 SIB2");
            NS_TEST_EXPECT_MSG_EQ(ulPhy.lastUlArfcn,
                                  StaleSib2Harness::kCell2DlArfcn,
                                  tag + "Cell 2 UL ARFCN must be active after Cell 2 SIB2");
            NS_TEST_EXPECT_MSG_EQ(+ulMac.lastRachConfig.numberOfRaPreambles,
                                  +StaleSib2Harness::kCell2Preambles,
                                  tag + "Cell 2 numberOfRaPreambles must be active after Cell 2 "
                                        "SIB2");
        }
    }

    /**
     * @brief Sub-test F: Full-stack NrHelper Real RRC inter-frequency handover with
     *        UseRealAirDelayForSib2=true (~130 ms source SIB2 air delay vs ~2 ms target delay).
     *        Source Cell 1's periodic SIB2 sent at t = 256 ms lands at t ~ 386.09 ms, after the
     *        UE has completed handover to Target Cell 2 and acquired Target Cell 2's SIB2
     *        (t ~ 338 ms); it must not overwrite NrUeRrc UL bandwidth or NrUeMac RACH config.
     */
    void VerifyFullStackRealRrcInterFreqHoStaleSib2()
    {
        const std::string tag = "[Sub-test F: Full-stack Real RRC ~130ms inter-freq HO] ";

        static constexpr uint8_t kSrcPreambles = 52;
        static constexpr uint8_t kSrcPtxMax = 50;
        static constexpr uint8_t kSrcRarWin = 10;
        static constexpr uint8_t kSrcConnFail = 1;

        static constexpr uint8_t kTgtPreambles = 40;
        static constexpr uint8_t kTgtPtxMax = 20;
        static constexpr uint8_t kTgtRarWin = 8;
        static constexpr uint8_t kTgtConnFail = 2;

        uint16_t srcCellId = 0;
        uint16_t tgtCellId = 0;
        uint16_t srcUlBw = 0;
        uint16_t tgtUlBw = 0;
        bool hoCompleted = false;
        uint16_t cellAt355 = 0;
        NrUeRrc::State stateAt355 = NrUeRrc::IDLE_START;
        uint8_t bwAt355 = 0;
        NrUeCmacSapProvider::RachConfig rachAt355{};
        uint16_t cellAt405 = 0;
        uint8_t bwAt405 = 0;
        NrUeCmacSapProvider::RachConfig rachAt405{};
        uint32_t sib2InStaleWindow = 0;

        {
            NtnChoSimCleanupGuard cleanup;

            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            Config::SetDefault("ns3::NrGnbRrcProtocolReal::UseRealAirDelayForSib2",
                               BooleanValue(true));
            Config::SetDefault("ns3::NrGnbRrc::SystemInformationPeriodicity",
                               TimeValue(MilliSeconds(80)));
            Config::SetDefault("ns3::NrGnbRrc::HandoverDecisionDelay", TimeValue(Seconds(0)));
            Config::SetDefault("ns3::NrGnbRrc::HandoverTriggeringDelay", TimeValue(Seconds(0)));
            Config::SetDefault("ns3::NrGnbMac::NumberOfRaPreambles", UintegerValue(kSrcPreambles));
            Config::SetDefault("ns3::NrGnbMac::PreambleTransMax", UintegerValue(kSrcPtxMax));
            Config::SetDefault("ns3::NrGnbMac::RaResponseWindowSize", UintegerValue(kSrcRarWin));
            Config::SetDefault("ns3::NrGnbMac::ConnEstFailCount", UintegerValue(kSrcConnFail));
            Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(MilliSeconds(500)));
            Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(Seconds(5)));

            Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();

            Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
            nrHelper->SetEpcHelper(epcHelper);
            nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
            nrHelper->SetUeAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());
            nrHelper->SetGnbAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());

            Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
            chHelper->ConfigurePropagationFactory(FixedRssLossModel::GetTypeId());
            chHelper->SetPathlossAttribute("Rss", DoubleValue(-70.0));
            Ptr<RandomPropagationDelayModel> zeroDelay =
                CreateObject<RandomPropagationDelayModel>();
            zeroDelay->SetAttribute("Variable",
                                    StringValue("ns3::ConstantRandomVariable[Constant=0.0]"));
            chHelper->SetPropagationDelayModel(zeroDelay);

            CcBwpCreator ccBwpCreator;
            OperationBandInfo band0 = ccBwpCreator.CreateOperationBandContiguousCc(
                CcBwpCreator::SimpleOperationBandConf(2.8e9, 10e6, static_cast<uint8_t>(1)));
            OperationBandInfo band1 = ccBwpCreator.CreateOperationBandContiguousCc(
                CcBwpCreator::SimpleOperationBandConf(3.5e9, 5e6, static_cast<uint8_t>(1)));
            chHelper->AssignChannelsToBands({band0, band1}, NrChannelHelper::INIT_PROPAGATION);
            BandwidthPartInfoPtrVector bwps0 = CcBwpCreator::GetAllBwps({band0});
            BandwidthPartInfoPtrVector bwps1 = CcBwpCreator::GetAllBwps({band1});
            BandwidthPartInfoPtrVector ueBwps = CcBwpCreator::GetAllBwps({band0, band1});

            NodeContainer gnbNodes;
            gnbNodes.Create(2);
            Ptr<Node> ueNode = CreateObject<Node>();

            // Source gNB at 39,000 km (~130.09 ms SIB2 air delay); target gNB at 600 km (~2 ms).
            Ptr<ConstantPositionMobilityModel> gnbMob0 =
                CreateObject<ConstantPositionMobilityModel>();
            gnbMob0->SetPosition(Vector(0.0, 0.0, 39000000.0));
            gnbNodes.Get(0)->AggregateObject(gnbMob0);

            Ptr<ConstantPositionMobilityModel> gnbMob1 =
                CreateObject<ConstantPositionMobilityModel>();
            gnbMob1->SetPosition(Vector(0.0, 0.0, 600000.0));
            gnbNodes.Get(1)->AggregateObject(gnbMob1);

            Ptr<ConstantPositionMobilityModel> ueMob =
                CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(0.0, 0.0, 0.0));
            ueNode->AggregateObject(ueMob);

            NetDeviceContainer gnbDevs;
            gnbDevs.Add(nrHelper->InstallGnbDevice(gnbNodes.Get(0), bwps0));
            gnbDevs.Add(nrHelper->InstallGnbDevice(gnbNodes.Get(1), bwps1));
            NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNode, ueBwps);

            NrHelper::GetGnbPhy(gnbDevs.Get(0), 0)->SetAttribute("Numerology", UintegerValue(0));
            NrHelper::GetGnbPhy(gnbDevs.Get(1), 0)->SetAttribute("Numerology", UintegerValue(0));

            Ptr<NrGnbNetDevice> srcGnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> tgtGnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(1));
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));
            Ptr<NrUeRrc> ueRrc = ueDev->GetRrc();

            // Distinct target RACH configuration so any stale source SIB2 overwrite is visible.
            Ptr<NrGnbMac> tgtMac = tgtGnbDev->GetMac(0);
            tgtMac->SetAttribute("NumberOfRaPreambles", UintegerValue(kTgtPreambles));
            tgtMac->SetAttribute("PreambleTransMax", UintegerValue(kTgtPtxMax));
            tgtMac->SetAttribute("RaResponseWindowSize", UintegerValue(kTgtRarWin));
            tgtMac->SetAttribute("ConnEstFailCount", UintegerValue(kTgtConnFail));

            InternetStackHelper inetStack;
            inetStack.Install(ueNode);
            epcHelper->AssignUeIpv4Address(ueDevs);

            nrHelper->AddX2Interface(gnbNodes);
            nrHelper->AttachToGnb(ueDev, srcGnbDev);

            srcCellId = srcGnbDev->GetCellId();
            tgtCellId = tgtGnbDev->GetCellId();
            srcUlBw = srcGnbDev->GetBwpUlBandwidth(0);
            tgtUlBw = tgtGnbDev->GetBwpUlBandwidth(0);

            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](bool* ok, uint64_t, uint16_t, uint16_t) { *ok = true; },
                    &hoCompleted));
            ueRrc->TraceConnectWithoutContext(
                "Sib2Received",
                MakeBoundCallback(
                    +[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) {
                        const Time now = Simulator::Now();
                        if (now > MilliSeconds(355) && now <= MilliSeconds(405))
                        {
                            ++(*cnt);
                        }
                    },
                    &sib2InStaleWindow));

            // Source SIB2 fires at 16, 96, 176, 256 ms (256 ms -> arrives at ~386.09 ms).
            // Hand over at t = 280 ms while the 256 ms source SIB2 is in flight.
            nrHelper->HandoverRequest(MilliSeconds(280), ueDev, srcGnbDev, tgtGnbDev);

            // Target SIB2 fires at 336 ms -> arrives at ~338 ms. Snapshot at 355 ms and 405 ms.
            Simulator::Schedule(MilliSeconds(355), [&, ueDev, ueRrc]() {
                cellAt355 = ueRrc->GetCellId();
                stateAt355 = ueRrc->GetState();
                bwAt355 = ueRrc->GetUlBandwidth();
                rachAt355 = ueDev->GetMac(ueRrc->GetPrimaryUlIndex())->GetRachConfig();
            });
            Simulator::Schedule(MilliSeconds(405), [&, ueDev, ueRrc]() {
                cellAt405 = ueRrc->GetCellId();
                bwAt405 = ueRrc->GetUlBandwidth();
                rachAt405 = ueDev->GetMac(ueRrc->GetPrimaryUlIndex())->GetRachConfig();
            });

            nrHelper->AssignStreams({.assignEpc = true,
                                     .ueNodes = NodeContainer(ueNode),
                                     .gnbNodes = gnbNodes,
                                     .gnbDevs = gnbDevs,
                                     .ueDevs = ueDevs,
                                     .gnbNodeStream = 1000,
                                     .gnbDevStream = 3000,
                                     .ueDevStream = 4000});

            Simulator::Stop(MilliSeconds(420));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_NE(srcUlBw,
                              tgtUlBw,
                              tag + "Source and target cells must have distinct UL bandwidths");
        NS_TEST_ASSERT_MSG_EQ(hoCompleted,
                              true,
                              tag + "Inter-frequency handover to target cell must complete");
        NS_TEST_ASSERT_MSG_EQ(cellAt355,
                              tgtCellId,
                              tag + "UE must be on target cell at t = 355 ms");
        NS_TEST_ASSERT_MSG_EQ(stateAt355,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag + "UE must be CONNECTED_NORMALLY on target cell at t = 355 ms");
        NS_TEST_ASSERT_MSG_EQ(+bwAt355,
                              +tgtUlBw,
                              tag + "Target SIB2 (~338 ms) must establish target UL BW by 355 ms");
        NS_TEST_ASSERT_MSG_EQ(+rachAt355.numberOfRaPreambles,
                              +kTgtPreambles,
                              tag + "Target MAC RACH config must be active at t = 355 ms");

        NS_TEST_EXPECT_MSG_EQ(cellAt405, tgtCellId, tag + "UE must remain on target cell");
        NS_TEST_EXPECT_MSG_EQ(sib2InStaleWindow,
                              0u,
                              tag + "Source Cell 1's 256 ms SIB2 arriving at ~386.09 ms must be "
                                    "dropped and must not fire Sib2Received on target cell");
        NS_TEST_EXPECT_MSG_EQ(+bwAt405,
                              +tgtUlBw,
                              tag + "Delayed source SIB2 must not overwrite target UL bandwidth "
                                    "(source="
                                        << srcUlBw << ", target=" << tgtUlBw << ")");
        NS_TEST_EXPECT_MSG_EQ(+rachAt405.numberOfRaPreambles,
                              +kTgtPreambles,
                              tag + "Delayed source SIB2 must not overwrite target "
                                    "numberOfRaPreambles");
        NS_TEST_EXPECT_MSG_EQ(+rachAt405.preambleTransMax,
                              +kTgtPtxMax,
                              tag + "Delayed source SIB2 must not overwrite target "
                                    "preambleTransMax");
        NS_TEST_EXPECT_MSG_EQ(+rachAt405.raResponseWindowSize,
                              +kTgtRarWin,
                              tag + "Delayed source SIB2 must not overwrite target "
                                    "raResponseWindowSize");
        NS_TEST_EXPECT_MSG_EQ(+rachAt405.connEstFailCount,
                              +kTgtConnFail,
                              tag + "Delayed source SIB2 must not overwrite target "
                                    "connEstFailCount");
        NS_TEST_ASSERT_MSG_NE(srcCellId,
                              tgtCellId,
                              tag + "Source and target cells must have distinct cell IDs");
    }

    void DoRun() override
    {
        VerifyRealRrcDelayedSib2AfterInterFreqHo(false);
        VerifyRealRrcDelayedSib2AfterInterFreqHo(true);
        VerifyRealRrcDelayedSib2DuringInterFreqCho();
        VerifyRealRrcDelayedSib2AfterRlfReselectionIdleWaitSib2();
        VerifyZeroDelaySameTickCrossCellRaces(false);
        VerifyZeroDelaySameTickCrossCellRaces(true);
        VerifyFullStackRealRrcInterFreqHoStaleSib2();
    }
};

// -----------------------------------------------------------------------------
// Case 14: NrGnbRrc QFI vs DRBID Mapping in X2-U Forwarding & S1-AP Release
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Build a minimal IPv4+UDP packet carrying a 5-byte tagged payload.
 *
 * @param srcIp Source IPv4 address.
 * @param dstIp Destination IPv4 address.
 * @param srcPort Source UDP port.
 * @param dstPort Destination UDP port.
 * @param seq Monotonic sequence number.
 * @param tag One-byte phase/flow marker tag.
 * @return Newly constructed IPv4+UDP packet with tagged payload.
 */
Ptr<Packet>
CreateTaggedIpv4UdpPacket(Ipv4Address srcIp,
                          Ipv4Address dstIp,
                          uint16_t srcPort,
                          uint16_t dstPort,
                          uint32_t seq,
                          uint8_t tag)
{
    Ptr<Packet> p = CreateTaggedPayloadPacket(seq, tag, 120);
    UdpHeader udp;
    udp.SetSourcePort(srcPort);
    udp.SetDestinationPort(dstPort);
    p->AddHeader(udp);
    Ipv4Header ip;
    ip.SetSource(srcIp);
    ip.SetDestination(dstIp);
    ip.SetProtocol(17);
    ip.SetPayloadSize(p->GetSize());
    ip.SetTtl(64);
    p->AddHeader(ip);
    return p;
}

/**
 * @ingroup tests
 * @brief Extract inner UDP destination port and tagged payload from an IPv4+UDP packet.
 *
 * @param p Packet containing an IPv4+UDP datagram.
 * @param dstPortOut Output UDP destination port.
 * @param seqOut Output decoded sequence number.
 * @param tagOut Output decoded one-byte tag.
 * @return True if IPv4, UDP, and 5-byte tagged payload were all parsed.
 */
bool
ParseTaggedIpv4UdpPacket(Ptr<const Packet> p,
                         uint16_t& dstPortOut,
                         uint32_t& seqOut,
                         uint8_t& tagOut)
{
    if (!p || p->GetSize() < 28)
    {
        return false;
    }
    uint8_t firstByte = 0;
    p->CopyData(&firstByte, 1);
    if ((firstByte >> 4) != 4)
    {
        return false;
    }
    Ptr<Packet> copy = p->Copy();
    Ipv4Header ip;
    if (copy->RemoveHeader(ip) == 0 || ip.GetProtocol() != 17)
    {
        return false;
    }
    UdpHeader udp;
    if (copy->RemoveHeader(udp) == 0)
    {
        return false;
    }
    dstPortOut = udp.GetDestinationPort();
    return ParseTaggedPayloadPacket(copy, seqOut, tagOut);
}

/**
 * @ingroup tests
 * @brief Locate the NrEpcGnbApplication installed on a gNB node.
 *
 * @param gnbNode gNB node to inspect.
 * @return Pointer to NrEpcGnbApplication if present, otherwise nullptr.
 */
Ptr<NrEpcGnbApplication>
FindGnbEpcApplication(Ptr<Node> gnbNode)
{
    if (!gnbNode)
    {
        return nullptr;
    }
    for (uint32_t i = 0; i < gnbNode->GetNApplications(); ++i)
    {
        if (Ptr<NrEpcGnbApplication> app =
                DynamicCast<NrEpcGnbApplication>(gnbNode->GetApplication(i)))
        {
            return app;
        }
    }
    return nullptr;
}

/**
 * @ingroup tests
 * @brief Observed per-DRB PDCP PDU record intercepted between NrPdcp and NrRlc.
 */
struct DrbPdcpTxRecord
{
    uint8_t lcid{0};        ///< Logical channel ID supplied by NrPdcp
    uint16_t udpDstPort{0}; ///< Parsed IPv4+UDP destination port (0 if unparsed)
    bool hasTag{false};     ///< True if 5-byte tagged payload was decoded
    uint32_t seq{0};        ///< Decoded sequence number
    uint8_t tag{0};         ///< Decoded one-byte marker tag
};

/**
 * @ingroup tests
 * @brief Forwarding NrRlcSapProvider spy inspecting per-DRB PDCP PDU routing (LCID, port, tag).
 */
class SpyPerDrbRlcSapProvider : public NrRlcSapProvider
{
  public:
    /**
     * @brief Attach this spy onto @p pdcp while forwarding PDUs to @p innerRlcSap.
     *
     * @param pdcp NrPdcp entity whose RLC SAP provider is intercepted.
     * @param innerRlcSap Real underlying NrRlcSapProvider to forward to.
     */
    void Attach(Ptr<NrPdcp> pdcp, NrRlcSapProvider* innerRlcSap)
    {
        Detach();
        if (!pdcp)
        {
            return;
        }
        m_pdcp = pdcp;
        m_inner = innerRlcSap;
        m_snBits = pdcp->GetSnFieldLength();
        m_pdcp->SetNrRlcSapProvider(this);
    }

    /**
     * @brief Restore the original NrRlcSapProvider on the observed NrPdcp.
     */
    void Detach()
    {
        if (m_pdcp)
        {
            m_pdcp->SetNrRlcSapProvider(m_inner);
        }
        m_pdcp = nullptr;
        m_inner = nullptr;
    }

    void TransmitPdcpPdu(TransmitPdcpPduParameters params) override
    {
        DrbPdcpTxRecord rec{};
        rec.lcid = params.lcid;
        if (params.pdcpPdu)
        {
            Ptr<Packet> copy = params.pdcpPdu->Copy();
            NrPdcpHeader hdr;
            hdr.SetSnFieldLength(m_snBits);
            copy->RemoveHeader(hdr);
            rec.hasTag = ParseTaggedIpv4UdpPacket(copy, rec.udpDstPort, rec.seq, rec.tag);
            if (!rec.hasTag)
            {
                rec.hasTag = ParseTaggedPayloadPacket(copy, rec.seq, rec.tag);
            }
        }
        records.push_back(rec);
        if (m_inner)
        {
            m_inner->TransmitPdcpPdu(params);
        }
    }

    /**
     * @brief Count transmitted PDCP PDUs matching @p tag and @p expectedLcid.
     *
     * @param tag One-byte marker tag to match.
     * @param expectedLcid Expected LCID (0 ignores LCID).
     * @return Number of matching PDCP PDU records.
     */
    uint32_t CountByTag(uint8_t tag, uint8_t expectedLcid = 0) const
    {
        uint32_t count = 0;
        for (const auto& rec : records)
        {
            if (rec.hasTag && rec.tag == tag && (expectedLcid == 0 || rec.lcid == expectedLcid))
            {
                ++count;
            }
        }
        return count;
    }

    std::vector<DrbPdcpTxRecord> records; ///< Captured PDCP PDU records on this DRB

  private:
    Ptr<NrPdcp> m_pdcp;                 ///< Observed NrPdcp instance
    NrRlcSapProvider* m_inner{nullptr}; ///< Original underlying NrRlcSapProvider
    uint8_t m_snBits{12};               ///< Configured PDCP SN field length in bits
};

/**
 * @ingroup tests
 * @brief Record of an X2-U SendUeData call emitted by NrGnbRrc.
 */
struct ForwardedX2uRecord
{
    uint16_t sourceCellId{0}; ///< X2-U source cell ID
    uint16_t targetCellId{0}; ///< X2-U target cell ID
    uint32_t gtpTeid{0};      ///< X2-U GTP TEID
    bool hasTag{false};       ///< True if inner tagged payload was parsed
    uint32_t seq{0};          ///< Decoded sequence number
    uint8_t tag{0};           ///< Decoded marker tag
};

/**
 * @ingroup tests
 * @brief Forwarding NrEpcX2SapProvider spy observing X2-U SendUeData and X2-C HO messages.
 */
class SpyForwardingX2SapProvider : public NrEpcX2SapProvider
{
  public:
    /**
     * @brief Interpose this spy between @p gnbRrc and @p x2.
     *
     * @param gnbRrc gNB RRC instance whose X2 SAP provider is intercepted.
     * @param x2 Underlying NrEpcX2 entity.
     */
    void Attach(Ptr<NrGnbRrc> gnbRrc, Ptr<NrEpcX2> x2)
    {
        Detach();
        if (gnbRrc && x2)
        {
            m_gnbRrc = gnbRrc;
            m_inner = x2->GetEpcX2SapProvider();
            m_gnbRrc->SetEpcX2SapProvider(this);
        }
    }

    /**
     * @brief Restore the original NrEpcX2SapProvider before Simulator::Destroy().
     */
    void Detach()
    {
        if (m_gnbRrc && m_inner)
        {
            m_gnbRrc->SetEpcX2SapProvider(m_inner);
        }
        m_gnbRrc = nullptr;
        m_inner = nullptr;
    }

    void SendHandoverRequest(HandoverRequestParams params) override
    {
        if (m_inner)
        {
            m_inner->SendHandoverRequest(params);
        }
    }

    void SendHandoverRequestAck(HandoverRequestAckParams params) override
    {
        if (onSendHoRequestAck)
        {
            onSendHoRequestAck(params);
        }
        if (m_inner)
        {
            m_inner->SendHandoverRequestAck(params);
        }
    }

    void SendHandoverPreparationFailure(HandoverPreparationFailureParams params) override
    {
        if (m_inner)
        {
            m_inner->SendHandoverPreparationFailure(params);
        }
    }

    void SendSnStatusTransfer(SnStatusTransferParams params) override
    {
        if (onSendSnStatusTransfer)
        {
            onSendSnStatusTransfer(params);
        }
        if (m_inner)
        {
            m_inner->SendSnStatusTransfer(params);
        }
    }

    void SendUeContextRelease(UeContextReleaseParams params) override
    {
        if (m_inner)
        {
            m_inner->SendUeContextRelease(params);
        }
    }

    void SendLoadInformation(LoadInformationParams params) override
    {
        if (m_inner)
        {
            m_inner->SendLoadInformation(params);
        }
    }

    void SendResourceStatusUpdate(ResourceStatusUpdateParams params) override
    {
        if (m_inner)
        {
            m_inner->SendResourceStatusUpdate(params);
        }
    }

    void SendUeData(UeDataParams params) override
    {
        ForwardedX2uRecord rec{};
        rec.sourceCellId = params.sourceCellId;
        rec.targetCellId = params.targetCellId;
        rec.gtpTeid = params.gtpTeid;
        uint16_t dstPort = 0;
        if (params.ueData)
        {
            rec.hasTag = ParseTaggedIpv4UdpPacket(params.ueData, dstPort, rec.seq, rec.tag);
            if (!rec.hasTag)
            {
                rec.hasTag = ParseTaggedPayloadPacket(params.ueData, rec.seq, rec.tag);
            }
        }
        forwardedUeData.push_back(rec);
        if (m_inner)
        {
            m_inner->SendUeData(params);
        }
    }

    void SendHandoverCancel(HandoverCancelParams params) override
    {
        if (m_inner)
        {
            m_inner->SendHandoverCancel(params);
        }
    }

    std::vector<ForwardedX2uRecord> forwardedUeData; ///< Captured X2-U SendUeData records
    std::function<void(const HandoverRequestAckParams&)>
        onSendHoRequestAck; ///< Optional hook on SendHandoverRequestAck
    std::function<void(const SnStatusTransferParams&)>
        onSendSnStatusTransfer; ///< Optional hook on SendSnStatusTransfer

  private:
    Ptr<NrGnbRrc> m_gnbRrc;                ///< Observed NrGnbRrc instance
    NrEpcX2SapProvider* m_inner{nullptr};  ///< Original underlying X2 SAP provider
};

/**
 * @ingroup tests
 * @brief Forwarding NrEpcX2SapUser spy counting incoming X2-U RecvUeData calls and UE state.
 */
class SpyX2uRxSapUser : public NrEpcX2SapUser
{
  public:
    /**
     * @brief Interpose this spy between @p x2 and @p gnbRrc.
     *
     * @param x2 Target gNB NrEpcX2 entity.
     * @param gnbRrc Target gNB NrGnbRrc entity.
     */
    void Attach(Ptr<NrEpcX2> x2, Ptr<NrGnbRrc> gnbRrc)
    {
        Detach();
        if (x2 && gnbRrc)
        {
            m_x2 = x2;
            m_gnbRrc = gnbRrc;
            m_inner = gnbRrc->GetEpcX2SapUser();
            m_x2->SetEpcX2SapUser(this);
        }
    }

    /**
     * @brief Restore the original NrEpcX2SapUser before Simulator::Destroy().
     */
    void Detach()
    {
        if (m_x2 && m_inner)
        {
            m_x2->SetEpcX2SapUser(m_inner);
        }
        m_x2 = nullptr;
        m_gnbRrc = nullptr;
        m_inner = nullptr;
    }

    void RecvHandoverRequest(HandoverRequestParams params) override
    {
        m_inner->RecvHandoverRequest(params);
    }

    void RecvHandoverRequestAck(HandoverRequestAckParams params) override
    {
        m_inner->RecvHandoverRequestAck(params);
    }

    void RecvHandoverPreparationFailure(HandoverPreparationFailureParams params) override
    {
        m_inner->RecvHandoverPreparationFailure(params);
    }

    void RecvSnStatusTransfer(SnStatusTransferParams params) override
    {
        m_inner->RecvSnStatusTransfer(params);
    }

    void RecvUeContextRelease(UeContextReleaseParams params) override
    {
        m_inner->RecvUeContextRelease(params);
    }

    void RecvLoadInformation(LoadInformationParams params) override
    {
        m_inner->RecvLoadInformation(params);
    }

    void RecvResourceStatusUpdate(ResourceStatusUpdateParams params) override
    {
        m_inner->RecvResourceStatusUpdate(params);
    }

    void RecvUeData(UeDataParams params) override
    {
        ++rxCount;
        rxTeids.push_back(params.gtpTeid);
        if (m_gnbRrc && trackedRnti != 0 && m_gnbRrc->HasUeManager(trackedRnti) &&
            m_gnbRrc->GetUeManager(trackedRnti)->GetState() == NrUeManager::HANDOVER_JOINING)
        {
            ++rxWhileJoiningCount;
        }
        m_inner->RecvUeData(params);
    }

    void RecvHandoverCancel(HandoverCancelParams params) override
    {
        m_inner->RecvHandoverCancel(params);
    }

    uint16_t trackedRnti{0};         ///< Optional target RNTI to check HANDOVER_JOINING state
    uint32_t rxCount{0};             ///< Total RecvUeData calls observed
    uint32_t rxWhileJoiningCount{0}; ///< RecvUeData calls received while target is HANDOVER_JOINING
    std::vector<uint32_t> rxTeids;   ///< TEIDs observed on RecvUeData

  private:
    Ptr<NrEpcX2> m_x2;                 ///< Observed NrEpcX2 entity
    Ptr<NrGnbRrc> m_gnbRrc;            ///< Target NrGnbRrc entity
    NrEpcX2SapUser* m_inner{nullptr};  ///< Original underlying X2 SAP user
};

/**
 * @ingroup tests
 * @brief Record of an S1-AP DoSendReleaseIndication call issued by NrGnbRrc.
 */
struct S1ReleaseIndicationRecord
{
    uint64_t imsi{0}; ///< UE IMSI
    uint16_t rnti{0}; ///< UE RNTI
    uint8_t qfi{0};   ///< Bearer/QFI argument passed to DoSendReleaseIndication
};

/**
 * @ingroup tests
 * @brief Forwarding NrEpcGnbS1SapProvider spy recording DoSendReleaseIndication arguments.
 */
class SpyForwardingS1SapProvider : public NrEpcGnbS1SapProvider
{
  public:
    /**
     * @brief Interpose this spy between @p gnbRrc and @p gnbApp.
     *
     * @param gnbRrc gNB RRC instance whose S1 SAP provider is intercepted.
     * @param gnbApp gNB NrEpcGnbApplication providing the real S1 SAP provider.
     */
    void Attach(Ptr<NrGnbRrc> gnbRrc, Ptr<NrEpcGnbApplication> gnbApp)
    {
        Detach();
        if (gnbRrc && gnbApp)
        {
            m_gnbRrc = gnbRrc;
            m_inner = gnbApp->GetS1SapProvider();
            m_gnbRrc->SetS1SapProvider(this);
        }
    }

    /**
     * @brief Restore the original NrEpcGnbS1SapProvider before Simulator::Destroy().
     */
    void Detach()
    {
        if (m_gnbRrc && m_inner)
        {
            m_gnbRrc->SetS1SapProvider(m_inner);
        }
        m_gnbRrc = nullptr;
        m_inner = nullptr;
    }

    void InitialUeMessage(uint64_t imsi, uint16_t rnti) override
    {
        if (m_inner)
        {
            m_inner->InitialUeMessage(imsi, rnti);
        }
    }

    void DoSendReleaseIndication(uint64_t imsi, uint16_t rnti, uint8_t qfi) override
    {
        releaseIndications.push_back(S1ReleaseIndicationRecord{imsi, rnti, qfi});
        if (m_inner)
        {
            m_inner->DoSendReleaseIndication(imsi, rnti, qfi);
        }
    }

    void PathSwitchRequest(PathSwitchRequestParameters params) override
    {
        if (m_inner)
        {
            m_inner->PathSwitchRequest(params);
        }
    }

    void UeContextRelease(uint16_t rnti) override
    {
        if (m_inner)
        {
            m_inner->UeContextRelease(rnti);
        }
    }

    std::vector<S1ReleaseIndicationRecord>
        releaseIndications; ///< Recorded DoSendReleaseIndication calls

  private:
    Ptr<NrGnbRrc> m_gnbRrc;                    ///< Observed NrGnbRrc instance
    NrEpcGnbS1SapProvider* m_inner{nullptr};   ///< Original underlying S1 SAP provider
};

/**
 * @ingroup tests
 * @brief Record of a downlink GTP-U packet transmitted by PGW onto S5-U (UDP port 2152).
 */
struct PgwS5uGtpuTxRecord
{
    Time txTime;              ///< Simulator timestamp of PGW S5-U TX
    uint32_t teid{0};         ///< GTP-U tunnel endpoint identifier selected by PGW
    uint16_t innerDstPort{0}; ///< Inner downlink UDP destination port
};

/**
 * @ingroup tests
 * @brief RAII trace observer attached to PGW Ipv4L3Protocol::Tx to record S5-U GTP-U tunnels.
 */
class PgwS5uGtpuTxObserver
{
  public:
    /**
     * @brief Connect to @p pgwNode's Ipv4L3Protocol::Tx trace source.
     *
     * @param pgwNode EPC PGW node.
     */
    void Attach(Ptr<Node> pgwNode)
    {
        Detach();
        if (!pgwNode)
        {
            return;
        }
        m_ipv4 = pgwNode->GetObject<Ipv4L3Protocol>();
        if (m_ipv4)
        {
            m_ipv4->TraceConnectWithoutContext("Tx",
                                               MakeCallback(&PgwS5uGtpuTxObserver::OnIpv4Tx, this));
        }
    }

    /**
     * @brief Disconnect trace sink before Simulator::Destroy().
     */
    void Detach()
    {
        if (m_ipv4)
        {
            m_ipv4->TraceDisconnectWithoutContext(
                "Tx",
                MakeCallback(&PgwS5uGtpuTxObserver::OnIpv4Tx, this));
            m_ipv4 = nullptr;
        }
    }

    /**
     * @brief Collect all PGW S5-U GTP-U TX records matching @p dstPort on or after @p since.
     *
     * @param dstPort Inner UDP destination port to filter.
     * @param since Minimum simulator timestamp (inclusive).
     * @return Matching PGW S5-U GTP-U TX records.
     */
    std::vector<PgwS5uGtpuTxRecord> Filter(uint16_t dstPort, Time since) const
    {
        std::vector<PgwS5uGtpuTxRecord> out;
        for (const auto& rec : records)
        {
            if (rec.innerDstPort == dstPort && rec.txTime >= since)
            {
                out.push_back(rec);
            }
        }
        return out;
    }

    std::vector<PgwS5uGtpuTxRecord> records; ///< Recorded PGW S5-U GTP-U transmissions

  private:
    void OnIpv4Tx(Ptr<const Packet> packet, Ptr<Ipv4>, uint32_t)
    {
        if (!packet || packet->GetSize() < 28)
        {
            return;
        }
        Ptr<Packet> copy = packet->Copy();
        Ipv4Header outerIp;
        if (copy->RemoveHeader(outerIp) == 0 || outerIp.GetProtocol() != 17)
        {
            return;
        }
        UdpHeader outerUdp;
        if (copy->RemoveHeader(outerUdp) == 0 || outerUdp.GetDestinationPort() != 2152)
        {
            return;
        }
        NrGtpuHeader gtpu;
        if (copy->RemoveHeader(gtpu) == 0)
        {
            return;
        }
        uint16_t innerDstPort = 0;
        uint32_t seq = 0;
        uint8_t tag = 0;
        ParseTaggedIpv4UdpPacket(copy, innerDstPort, seq, tag);
        records.push_back(PgwS5uGtpuTxRecord{Simulator::Now(), gtpu.GetTeid(), innerDstPort});
    }

    Ptr<Ipv4L3Protocol> m_ipv4; ///< Observed PGW IPv4 L3 protocol
};

/**
 * @ingroup tests
 * @brief RAII cleanup guard detaching all DRBID/QFI test spies, observers, and sockets before
 *        destroying Simulator state.
 */
struct DrbidQfiTestCleanupGuard
{
    std::vector<SpyPerDrbRlcSapProvider*> rlcSpies;      ///< Per-DRB RLC SAP spies to detach
    std::vector<SpyForwardingX2SapProvider*> x2TxSpies;  ///< X2 TX SAP spies to detach
    std::vector<SpyX2uRxSapUser*> x2RxSpies;             ///< X2 RX SAP spies to detach
    std::vector<SpyForwardingS1SapProvider*> s1Spies;    ///< S1 SAP spies to detach
    std::vector<PgwS5uGtpuTxObserver*> pgwObservers;     ///< PGW S5-U observers to detach
    std::vector<TaggedUdpReceiver*> udpReceivers;        ///< UDP receivers to close
    std::vector<TaggedUdpSender*> udpSenders;            ///< UDP senders to close

    /**
     * @brief Detach all spies and observers, close sockets, and destroy ns-3 simulator state.
     */
    ~DrbidQfiTestCleanupGuard()
    {
        for (auto* s : rlcSpies)
        {
            if (s)
            {
                s->Detach();
            }
        }
        for (auto* s : x2TxSpies)
        {
            if (s)
            {
                s->Detach();
            }
        }
        for (auto* s : x2RxSpies)
        {
            if (s)
            {
                s->Detach();
            }
        }
        for (auto* s : s1Spies)
        {
            if (s)
            {
                s->Detach();
            }
        }
        for (auto* obs : pgwObservers)
        {
            if (obs)
            {
                obs->Detach();
            }
        }
        for (auto* rx : udpReceivers)
        {
            if (rx)
            {
                rx->Close();
            }
        }
        for (auto* tx : udpSenders)
        {
            if (tx)
            {
                tx->Close();
            }
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.300 Sec. 9.2.3.2.1, TS 38.423 Sec. 9.2.1.1, and TS 38.413 Sec. 8.2.4
 *        QFI vs DRBID mapping in NrGnbRrc:
 *        (1a) Single-bearer UE (QFI 1 -> DRBID 3): X2-U forwarded DL packets arriving at target
 *             gNB during HANDOVER_JOINING (buffered/drained) and CONNECTED_NORMALLY (direct)
 *             must be delivered on DRBID 3 (LCID 3) instead of silently dropped via Qfi2Drbid(3)=5;
 *        (1b) Multi-bearer UE (QFI 1 -> DRBID 3 + QFI 3 -> DRBID 5): X2-U forwarded QFI 1 packets
 *             must route onto DRBID 3 (never misrouted onto DRBID 5), and QFI 3 packets must
 *             route onto DRBID 5 (never silently dropped via Qfi2Drbid(5)=7);
 *        (1c) Chained HO (Sat 0 -> Sat 1 -> Sat 2, HANDOVER_LEAVING): delayed X2-U packets
 *             arriving at intermediate Sat 1 must forward to Sat 2 with the exact matching bearer
 *             TEID without misrouting TEIDs (multi-bearer) or hitting NS_ABORT_IF in
 *             GetDataRadioBearerInfo (single-bearer QFI 1 and multi-bearer QFI 3);
 *        (2a) Single-bearer RecvIdealUeContextRemoveRequest must send DoSendReleaseIndication
 *             with QFI 1 (not DRBID 3) so PGW deactivates QFI 1 classifier/TEID without leaking;
 *        (2b) Multi-bearer full RecvIdealUeContextRemoveRequest must send QFIs {1, 3} (not
 *             {3, 5}) so PGW deactivates both QFI 1 and QFI 3;
 *        (2c) Partial-bearer RecvIdealUeContextRemoveRequest holding only QFI 1 (DRBID 3) while
 *             EPC also holds dedicated QFI 3 must deactivate QFI 1 and preserve dedicated QFI 3
 *             (never delete wrong dedicated QFI 3 via DRBID 3 collision).
 */
class NrNtnGnbRrcDrbidQfiMappingTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnGnbRrcDrbidQfiMappingTestCase()
        : TestCase("3GPP TS 38.300 9.2.3.2.1, TS 38.423 9.2.1.1, TS 38.413 8.2.4 gNB RRC QFI "
                   "vs DRBID mapping in X2-U forwarding and S1-AP E-RAB Release Indication")
    {
    }

  private:
    /**
     * @brief Create a dedicated downlink NrQosFlow and NrQosRule matching UDP @p dstPort.
     *
     * @param dstPort Downlink UDP destination port on the UE.
     * @param flowOut Output dedicated NrQosFlow.
     * @param ruleOut Output dedicated NrQosRule (precedence 10 < default 255).
     */
    static void BuildDedicatedDlFlowAndRule(uint16_t dstPort,
                                            NrQosFlow& flowOut,
                                            Ptr<NrQosRule>& ruleOut)
    {
        NrGbrQosInformation qos;
        qos.gbrDl = 100000;
        qos.gbrUl = 100000;
        qos.mbrDl = 200000;
        qos.mbrUl = 200000;
        flowOut = NrQosFlow(NrQosFlow::GBR_CONV_VOICE, qos);
        flowOut.arp.priorityLevel = 8;
        flowOut.arp.preemptionCapability = true;
        flowOut.arp.preemptionVulnerability = true;

        ruleOut = Create<NrQosRule>();
        ruleOut->SetPrecedence(10);
        NrQosRule::PacketFilter filter;
        filter.direction = NrQosRule::DOWNLINK;
        filter.localPortStart = dstPort;
        filter.localPortEnd = dstPort;
        ruleOut->Add(filter);
    }

    /**
     * @brief Sub-test 1a: Single-bearer (QFI 1 -> DRBID 3) X2-U forwarding during
     *        HANDOVER_JOINING (end-to-end) and CONNECTED_NORMALLY (direct RecvUeData).
     *
     * @return True if all single-bearer X2-U forwarding assertions passed.
     */
    bool VerifySingleBearerX2uForwarding()
    {
        const std::string tag = "[1a: Single-Bearer X2-U] ";
        constexpr uint16_t kDlPort = 9301;
        constexpr uint8_t kTagJoinX2u = 0x41;
        constexpr uint8_t kTagDirectX2u = 0x42;
        constexpr uint32_t kJoinCount = 5;
        constexpr uint32_t kDirectCount = 3;

        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint32_t teid1 = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t ueFinalCell = 0;
        uint32_t srcForwardedJoinCount = 0;
        uint32_t tgtRxJoinCount = 0;
        uint32_t tgtRxWhileJoiningCount = 0;
        uint32_t tgtDrb3JoinPdcpCount = 0;
        uint32_t tgtDrb3DirectPdcpCount = 0;
        uint32_t ueRxJoinCount = 0;
        uint32_t ueRxDirectCount = 0;

        {
            SpyPerDrbRlcSapProvider tgtDrb3Spy;
            SpyForwardingX2SapProvider sat0X2TxSpy;
            SpyForwardingX2SapProvider sat1X2TxSpy;
            SpyX2uRxSapUser sat1X2RxSpy;
            TaggedUdpReceiver ueDlRx;
            TaggedUdpSender remoteDlTx;
            DrbidQfiTestCleanupGuard cleanup;
            cleanup.rlcSpies.push_back(&tgtDrb3Spy);
            cleanup.x2TxSpies.push_back(&sat0X2TxSpy);
            cleanup.x2TxSpies.push_back(&sat1X2TxSpy);
            cleanup.x2RxSpies.push_back(&sat1X2RxSpy);
            cleanup.udpReceivers.push_back(&ueDlRx);
            cleanup.udpSenders.push_back(&remoteDlTx);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -2.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            sat0Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
            sat1Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));

            sat0X2TxSpy.Attach(sat0Rrc, s.satNodes.Get(0)->GetObject<NrEpcX2>());
            sat1X2TxSpy.Attach(sat1Rrc, s.satNodes.Get(1)->GetObject<NrEpcX2>());
            sat1X2RxSpy.Attach(s.satNodes.Get(1)->GetObject<NrEpcX2>(), sat1Rrc);

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);

            ueDlRx.Install(s.ueNodes.Get(0), kDlPort);
            remoteDlTx.Install(remoteHost, ueAddr, kDlPort);

            sat1X2TxSpy.onSendHoRequestAck =
                [&, sat1Rrc](const NrEpcX2Sap::HandoverRequestAckParams& ack) {
                    const uint16_t tgtRnti = ack.newGnbUeX2apId;
                    sat1X2RxSpy.trackedRnti = tgtRnti;
                    if (sat1Rrc->HasUeManager(tgtRnti))
                    {
                        const auto& drbs = sat1Rrc->GetUeManager(tgtRnti)->GetDrbMap();
                        auto it3 = drbs.find(3);
                        if (it3 != drbs.end() && it3->second && it3->second->m_pdcp &&
                            it3->second->m_rlc)
                        {
                            tgtDrb3Spy.Attach(it3->second->m_pdcp,
                                              it3->second->m_rlc->GetNrRlcSapProvider());
                        }
                    }
                };

            sat0X2TxSpy.onSendSnStatusTransfer =
                [&](const NrEpcX2Sap::SnStatusTransferParams&) {
                    for (uint32_t i = 0; i < kJoinCount; ++i)
                    {
                        Simulator::Schedule(MicroSeconds(500 + i * 1000),
                                            [&, i]() { remoteDlTx.Send(i, kTagJoinX2u); });
                    }
                };

            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* count, uint64_t, uint16_t, uint16_t) { ++(*count); },
                    &hoEndOkCount));

            Simulator::Schedule(MilliSeconds(200), [&, sat0Rrc, ueRrc]() {
                const uint16_t srcRnti = ueRrc->GetRnti();
                if (sat0Rrc->HasUeManager(srcRnti))
                {
                    const auto& drbs = sat0Rrc->GetUeManager(srcRnti)->GetDrbMap();
                    auto it3 = drbs.find(3);
                    if (it3 != drbs.end() && it3->second)
                    {
                        teid1 = it3->second->m_gtpTeid;
                    }
                }
            });

            s.nrHelper->HandoverRequest(MilliSeconds(240),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(0),
                                        s.gnbDevs.Get(1));

            // Direct X2-U forwarding while target UE is CONNECTED_NORMALLY.
            Simulator::Schedule(MilliSeconds(460), [&, sat1Rrc, remoteHostAddr, ueAddr]() {
                if (teid1 == 0)
                {
                    return;
                }
                for (uint32_t i = 0; i < kDirectCount; ++i)
                {
                    NrEpcX2SapUser::UeDataParams p{};
                    p.sourceCellId = cell0;
                    p.targetCellId = cell1;
                    p.gtpTeid = teid1;
                    p.ueData = CreateTaggedIpv4UdpPacket(remoteHostAddr,
                                                         ueAddr,
                                                         40000,
                                                         kDlPort,
                                                         i,
                                                         kTagDirectX2u);
                    sat1Rrc->GetEpcX2SapUser()->RecvUeData(p);
                }
            });

            Simulator::Stop(MilliSeconds(580));
            Simulator::Run();

            ueFinalCell = ueRrc->GetCellId();
            for (const auto& rec : sat0X2TxSpy.forwardedUeData)
            {
                if (rec.gtpTeid == teid1 && rec.hasTag && rec.tag == kTagJoinX2u)
                {
                    ++srcForwardedJoinCount;
                }
            }
            tgtRxJoinCount = sat1X2RxSpy.rxCount;
            tgtRxWhileJoiningCount = sat1X2RxSpy.rxWhileJoiningCount;
            tgtDrb3JoinPdcpCount = tgtDrb3Spy.CountByTag(kTagJoinX2u, 3);
            tgtDrb3DirectPdcpCount = tgtDrb3Spy.CountByTag(kTagDirectX2u, 3);
            ueRxJoinCount = ueDlRx.CountUniqueSeqByTag(kTagJoinX2u);
            ueRxDirectCount = ueDlRx.CountUniqueSeqByTag(kTagDirectX2u);
        }

        NS_TEST_EXPECT_MSG_NE(teid1, 0u, tag + "Default bearer DRBID 3 must have non-zero TEID");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, tag + "X2 handover Sat 0 -> Sat 1 must complete");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell1, tag + "UE must end attached to target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(srcForwardedJoinCount,
                              kJoinCount,
                              tag + "Source Sat 0 must forward all DL packets over X2-U during "
                                    "HANDOVER_LEAVING");
        NS_TEST_EXPECT_MSG_EQ(tgtRxJoinCount,
                              kJoinCount,
                              tag + "Target Sat 1 must receive all forwarded X2-U packets");
        NS_TEST_EXPECT_MSG_EQ(tgtRxWhileJoiningCount,
                              kJoinCount,
                              tag + "Forwarded X2-U packets must arrive during HANDOVER_JOINING");

        NS_TEST_EXPECT_MSG_EQ(tgtDrb3JoinPdcpCount,
                              kJoinCount,
                              tag + "Target Sat 1 DRBID 3 (QFI 1) PDCP must transmit all "
                                    "X2-U packets buffered during HANDOVER_JOINING (must not "
                                    "silently drop via Qfi2Drbid(drbid=3)=5)");
        NS_TEST_EXPECT_MSG_EQ(ueRxJoinCount,
                              kJoinCount,
                              tag + "UE must receive 100% of X2-U forwarded DL UDP packets "
                                    "across handover");
        NS_TEST_EXPECT_MSG_EQ(tgtDrb3DirectPdcpCount,
                              kDirectCount,
                              tag + "Target Sat 1 DRBID 3 (QFI 1) PDCP must transmit all direct "
                                    "CONNECTED_NORMALLY X2-U forwarded packets");
        NS_TEST_EXPECT_MSG_EQ(ueRxDirectCount,
                              kDirectCount,
                              tag + "UE must receive 100% of direct CONNECTED_NORMALLY X2-U "
                                    "forwarded DL packets");

        return (teid1 != 0u && hoEndOkCount == 1u && tgtDrb3JoinPdcpCount == kJoinCount &&
                ueRxJoinCount == kJoinCount && tgtDrb3DirectPdcpCount == kDirectCount &&
                ueRxDirectCount == kDirectCount);
    }

    /**
     * @brief Sub-test 1b: Multi-bearer UE (QFI 1 -> DRBID 3 + QFI 3 -> DRBID 5) X2-U forwarding
     *        verifying QFI 1 is never misrouted onto DRBID 5 and QFI 3 is never silently dropped.
     *
     * @return True if all multi-bearer X2-U routing assertions passed.
     */
    bool VerifyMultiBearerX2uForwarding()
    {
        const std::string tag = "[1b: Multi-Bearer X2-U] ";
        constexpr uint16_t kDefaultPort = 9311;
        constexpr uint16_t kDedicatedPort = 9313;
        constexpr uint8_t kTagJoinQfi1 = 0x51;
        constexpr uint8_t kTagJoinQfi3 = 0x53;
        constexpr uint8_t kTagDirectQfi1 = 0x61;
        constexpr uint8_t kTagDirectQfi3 = 0x63;
        constexpr uint32_t kJoinCount = 3;
        constexpr uint32_t kDirectCount = 2;

        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint8_t dedicatedQfi = 0;
        uint32_t teid1 = 0;
        uint32_t teid3 = 0;
        uint32_t hoEndOkCount = 0;
        uint32_t srcFwdQfi1 = 0;
        uint32_t srcFwdQfi3 = 0;
        uint32_t drb3JoinQfi1 = 0;
        uint32_t drb3JoinQfi3 = 0;
        uint32_t drb5JoinQfi1 = 0;
        uint32_t drb5JoinQfi3 = 0;
        uint32_t drb3DirectQfi1 = 0;
        uint32_t drb3DirectQfi3 = 0;
        uint32_t drb5DirectQfi1 = 0;
        uint32_t drb5DirectQfi3 = 0;
        uint32_t ueRxJoinQfi1 = 0;
        uint32_t ueRxJoinQfi3 = 0;
        uint32_t ueRxDirectQfi1 = 0;
        uint32_t ueRxDirectQfi3 = 0;

        {
            SpyPerDrbRlcSapProvider tgtDrb3Spy;
            SpyPerDrbRlcSapProvider tgtDrb5Spy;
            SpyForwardingX2SapProvider sat0X2TxSpy;
            SpyForwardingX2SapProvider sat1X2TxSpy;
            TaggedUdpReceiver ueDefaultRx;
            TaggedUdpReceiver ueDedicatedRx;
            TaggedUdpSender remoteDefaultTx;
            TaggedUdpSender remoteDedicatedTx;
            DrbidQfiTestCleanupGuard cleanup;
            cleanup.rlcSpies.push_back(&tgtDrb3Spy);
            cleanup.rlcSpies.push_back(&tgtDrb5Spy);
            cleanup.x2TxSpies.push_back(&sat0X2TxSpy);
            cleanup.x2TxSpies.push_back(&sat1X2TxSpy);
            cleanup.udpReceivers.push_back(&ueDefaultRx);
            cleanup.udpReceivers.push_back(&ueDedicatedRx);
            cleanup.udpSenders.push_back(&remoteDefaultTx);
            cleanup.udpSenders.push_back(&remoteDedicatedTx);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -2.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            NrQosFlow dedicatedFlow;
            Ptr<NrQosRule> dedicatedRule;
            BuildDedicatedDlFlowAndRule(kDedicatedPort, dedicatedFlow, dedicatedRule);
            dedicatedQfi =
                s.nrHelper->ActivateDedicatedQosFlow(s.ueDevs.Get(0), dedicatedFlow, dedicatedRule);

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            sat0Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
            sat1Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));

            sat0X2TxSpy.Attach(sat0Rrc, s.satNodes.Get(0)->GetObject<NrEpcX2>());
            sat1X2TxSpy.Attach(sat1Rrc, s.satNodes.Get(1)->GetObject<NrEpcX2>());

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);

            ueDefaultRx.Install(s.ueNodes.Get(0), kDefaultPort);
            ueDedicatedRx.Install(s.ueNodes.Get(0), kDedicatedPort);
            remoteDefaultTx.Install(remoteHost, ueAddr, kDefaultPort);
            remoteDedicatedTx.Install(remoteHost, ueAddr, kDedicatedPort);

            sat1X2TxSpy.onSendHoRequestAck =
                [&, sat1Rrc](const NrEpcX2Sap::HandoverRequestAckParams& ack) {
                    const uint16_t tgtRnti = ack.newGnbUeX2apId;
                    if (sat1Rrc->HasUeManager(tgtRnti))
                    {
                        const auto& drbs = sat1Rrc->GetUeManager(tgtRnti)->GetDrbMap();
                        if (auto it3 = drbs.find(3);
                            it3 != drbs.end() && it3->second && it3->second->m_pdcp &&
                            it3->second->m_rlc)
                        {
                            tgtDrb3Spy.Attach(it3->second->m_pdcp,
                                              it3->second->m_rlc->GetNrRlcSapProvider());
                        }
                        if (auto it5 = drbs.find(5);
                            it5 != drbs.end() && it5->second && it5->second->m_pdcp &&
                            it5->second->m_rlc)
                        {
                            tgtDrb5Spy.Attach(it5->second->m_pdcp,
                                              it5->second->m_rlc->GetNrRlcSapProvider());
                        }
                    }
                };

            sat0X2TxSpy.onSendSnStatusTransfer =
                [&](const NrEpcX2Sap::SnStatusTransferParams&) {
                    for (uint32_t i = 0; i < kJoinCount; ++i)
                    {
                        Simulator::Schedule(MicroSeconds(500 + i * 1000), [&, i]() {
                            remoteDefaultTx.Send(i, kTagJoinQfi1);
                            remoteDedicatedTx.Send(i, kTagJoinQfi3);
                        });
                    }
                };

            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* count, uint64_t, uint16_t, uint16_t) { ++(*count); },
                    &hoEndOkCount));

            Simulator::Schedule(MilliSeconds(200), [&, sat0Rrc, ueRrc]() {
                const uint16_t srcRnti = ueRrc->GetRnti();
                if (sat0Rrc->HasUeManager(srcRnti))
                {
                    const auto& drbs = sat0Rrc->GetUeManager(srcRnti)->GetDrbMap();
                    if (auto it3 = drbs.find(3); it3 != drbs.end() && it3->second)
                    {
                        teid1 = it3->second->m_gtpTeid;
                    }
                    if (auto it5 = drbs.find(5); it5 != drbs.end() && it5->second)
                    {
                        teid3 = it5->second->m_gtpTeid;
                    }
                }
            });

            s.nrHelper->HandoverRequest(MilliSeconds(240),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(0),
                                        s.gnbDevs.Get(1));

            Simulator::Schedule(MilliSeconds(460), [&, sat1Rrc, remoteHostAddr, ueAddr]() {
                if (teid1 == 0 || teid3 == 0)
                {
                    return;
                }
                for (uint32_t i = 0; i < kDirectCount; ++i)
                {
                    NrEpcX2SapUser::UeDataParams p1{};
                    p1.sourceCellId = cell0;
                    p1.targetCellId = cell1;
                    p1.gtpTeid = teid1;
                    p1.ueData = CreateTaggedIpv4UdpPacket(remoteHostAddr,
                                                          ueAddr,
                                                          40100,
                                                          kDefaultPort,
                                                          i,
                                                          kTagDirectQfi1);
                    sat1Rrc->GetEpcX2SapUser()->RecvUeData(p1);

                    NrEpcX2SapUser::UeDataParams p3{};
                    p3.sourceCellId = cell0;
                    p3.targetCellId = cell1;
                    p3.gtpTeid = teid3;
                    p3.ueData = CreateTaggedIpv4UdpPacket(remoteHostAddr,
                                                          ueAddr,
                                                          40101,
                                                          kDedicatedPort,
                                                          i,
                                                          kTagDirectQfi3);
                    sat1Rrc->GetEpcX2SapUser()->RecvUeData(p3);
                }
            });

            Simulator::Stop(MilliSeconds(580));
            Simulator::Run();

            for (const auto& rec : sat0X2TxSpy.forwardedUeData)
            {
                if (rec.gtpTeid == teid1 && rec.hasTag && rec.tag == kTagJoinQfi1)
                {
                    ++srcFwdQfi1;
                }
                if (rec.gtpTeid == teid3 && rec.hasTag && rec.tag == kTagJoinQfi3)
                {
                    ++srcFwdQfi3;
                }
            }
            drb3JoinQfi1 = tgtDrb3Spy.CountByTag(kTagJoinQfi1, 3);
            drb3JoinQfi3 = tgtDrb3Spy.CountByTag(kTagJoinQfi3, 3);
            drb5JoinQfi1 = tgtDrb5Spy.CountByTag(kTagJoinQfi1, 5);
            drb5JoinQfi3 = tgtDrb5Spy.CountByTag(kTagJoinQfi3, 5);
            drb3DirectQfi1 = tgtDrb3Spy.CountByTag(kTagDirectQfi1, 3);
            drb3DirectQfi3 = tgtDrb3Spy.CountByTag(kTagDirectQfi3, 3);
            drb5DirectQfi1 = tgtDrb5Spy.CountByTag(kTagDirectQfi1, 5);
            drb5DirectQfi3 = tgtDrb5Spy.CountByTag(kTagDirectQfi3, 5);
            ueRxJoinQfi1 = ueDefaultRx.CountUniqueSeqByTag(kTagJoinQfi1);
            ueRxJoinQfi3 = ueDedicatedRx.CountUniqueSeqByTag(kTagJoinQfi3);
            ueRxDirectQfi1 = ueDefaultRx.CountUniqueSeqByTag(kTagDirectQfi1);
            ueRxDirectQfi3 = ueDedicatedRx.CountUniqueSeqByTag(kTagDirectQfi3);
        }

        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dedicatedQfi),
                              3u,
                              tag + "First dedicated QoS flow must be assigned QFI 3");
        NS_TEST_EXPECT_MSG_NE(teid1, 0u, tag + "QFI 1 (DRBID 3) must have valid TEID");
        NS_TEST_EXPECT_MSG_NE(teid3, 0u, tag + "QFI 3 (DRBID 5) must have valid TEID");
        NS_TEST_EXPECT_MSG_NE(teid1, teid3, tag + "QFI 1 and QFI 3 must have distinct TEIDs");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount, 1u, tag + "Multi-bearer X2 handover must complete");
        NS_TEST_EXPECT_MSG_EQ(srcFwdQfi1,
                              kJoinCount,
                              tag + "Source Sat 0 must X2-U forward all QFI 1 packets");
        NS_TEST_EXPECT_MSG_EQ(srcFwdQfi3,
                              kJoinCount,
                              tag + "Source Sat 0 must X2-U forward all QFI 3 packets");

        NS_TEST_EXPECT_MSG_EQ(drb3JoinQfi1,
                              kJoinCount,
                              tag + "HANDOVER_JOINING QFI 1 packets must transmit on DRBID 3 "
                                    "(LCID 3)");
        NS_TEST_EXPECT_MSG_EQ(drb5JoinQfi1,
                              0u,
                              tag + "HANDOVER_JOINING QFI 1 packets must NOT be silently misrouted "
                                    "onto DRBID 5 (QFI 3)");
        NS_TEST_EXPECT_MSG_EQ(drb5JoinQfi3,
                              kJoinCount,
                              tag + "HANDOVER_JOINING QFI 3 packets must transmit on DRBID 5 "
                                    "(LCID 5), not drop via Qfi2Drbid(5)=7");
        NS_TEST_EXPECT_MSG_EQ(drb3JoinQfi3,
                              0u,
                              tag + "HANDOVER_JOINING QFI 3 packets must NOT appear on DRBID 3");
        NS_TEST_EXPECT_MSG_EQ(ueRxJoinQfi1,
                              kJoinCount,
                              tag + "UE default port must receive all HANDOVER_JOINING QFI 1 "
                                    "packets");
        NS_TEST_EXPECT_MSG_EQ(ueRxJoinQfi3,
                              kJoinCount,
                              tag + "UE dedicated port must receive all HANDOVER_JOINING QFI 3 "
                                    "packets");

        NS_TEST_EXPECT_MSG_EQ(drb3DirectQfi1,
                              kDirectCount,
                              tag + "CONNECTED_NORMALLY QFI 1 packets must transmit on DRBID 3");
        NS_TEST_EXPECT_MSG_EQ(drb5DirectQfi1,
                              0u,
                              tag + "CONNECTED_NORMALLY QFI 1 packets must NOT be misrouted onto "
                                    "DRBID 5");
        NS_TEST_EXPECT_MSG_EQ(drb5DirectQfi3,
                              kDirectCount,
                              tag + "CONNECTED_NORMALLY QFI 3 packets must transmit on DRBID 5");
        NS_TEST_EXPECT_MSG_EQ(drb3DirectQfi3,
                              0u,
                              tag + "CONNECTED_NORMALLY QFI 3 packets must NOT appear on DRBID 3");
        NS_TEST_EXPECT_MSG_EQ(ueRxDirectQfi1,
                              kDirectCount,
                              tag + "UE default port must receive direct X2-U QFI 1 packets");
        NS_TEST_EXPECT_MSG_EQ(ueRxDirectQfi3,
                              kDirectCount,
                              tag + "UE dedicated port must receive direct X2-U QFI 3 packets");

        return (dedicatedQfi == 3u && teid1 != 0u && teid3 != 0u && drb3JoinQfi1 == kJoinCount &&
                drb5JoinQfi1 == 0u && drb5JoinQfi3 == kJoinCount &&
                drb3DirectQfi1 == kDirectCount && drb5DirectQfi1 == 0u &&
                drb5DirectQfi3 == kDirectCount);
    }

    /**
     * @brief Sub-test 1c-i: Multi-bearer chained HO (Sat 0 -> Sat 1 -> Sat 2) verifying delayed
     *        X2-U packets arriving at intermediate Sat 1 during HANDOVER_LEAVING forward to Sat 2
     *        with the exact matching TEID (QFI 1 -> teid1, QFI 3 -> teid3) without misrouting or
     *        crashing in GetDataRadioBearerInfo.
     *
     * @return True if chained HO forwarding preserved both QFI 1 and QFI 3 TEIDs cleanly.
     */
    bool VerifyChainedHoX2uForwardingMultiBearer()
    {
        const std::string tag = "[1c-i: Chained HO Multi-Bearer] ";
        constexpr uint16_t kDefaultPort = 9321;
        constexpr uint16_t kDedicatedPort = 9323;
        constexpr uint8_t kTagChainQfi1 = 0x71;
        constexpr uint8_t kTagChainQfi3 = 0x73;

        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t cell2 = 0;
        uint32_t teid1 = 0;
        uint32_t teid3 = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t ueFinalCell = 0;
        bool sat1WasLeavingAtInject = false;
        bool qfi1Forwarded = false;
        uint16_t qfi1FwdTargetCell = 0;
        uint32_t qfi1FwdTeid = 0;
        bool qfi3Forwarded = false;
        uint16_t qfi3FwdTargetCell = 0;
        uint32_t qfi3FwdTeid = 0;
        uint32_t ueRxChainQfi1 = 0;
        uint32_t ueRxChainQfi3 = 0;

        {
            SpyForwardingX2SapProvider sat1X2TxSpy;
            TaggedUdpReceiver ueDefaultRx;
            TaggedUdpReceiver ueDedicatedRx;
            DrbidQfiTestCleanupGuard cleanup;
            cleanup.x2TxSpies.push_back(&sat1X2TxSpy);
            cleanup.udpReceivers.push_back(&ueDefaultRx);
            cleanup.udpReceivers.push_back(&ueDedicatedRx);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, -2.0, 600000.0),
                                                    Vector(0.0, 0.0, 600000.0),
                                                    Vector(0.0, 2.0, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventT1");
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            NrQosFlow dedicatedFlow;
            Ptr<NrQosRule> dedicatedRule;
            BuildDedicatedDlFlowAndRule(kDedicatedPort, dedicatedFlow, dedicatedRule);
            s.nrHelper->ActivateDedicatedQosFlow(s.ueDevs.Get(0), dedicatedFlow, dedicatedRule);

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            sat0Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
            sat1Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
            sat2Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));

            sat1X2TxSpy.Attach(sat1Rrc, s.satNodes.Get(1)->GetObject<NrEpcX2>());

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);

            ueDefaultRx.Install(s.ueNodes.Get(0), kDefaultPort);
            ueDedicatedRx.Install(s.ueNodes.Get(0), kDedicatedPort);

            uint16_t sat1Rnti = 0;
            sat1X2TxSpy.onSendHoRequestAck =
                [&](const NrEpcX2Sap::HandoverRequestAckParams& ack) {
                    if (ack.sourceCellId == cell0 && ack.targetCellId == cell1)
                    {
                        sat1Rnti = ack.newGnbUeX2apId;
                    }
                };

            sat1X2TxSpy.onSendSnStatusTransfer =
                [&, sat1Rrc, remoteHostAddr, ueAddr](
                    const NrEpcX2Sap::SnStatusTransferParams& sst) {
                    if (sst.targetCellId != cell2)
                    {
                        return;
                    }
                    Simulator::Schedule(MicroSeconds(100), [&, sat1Rrc, remoteHostAddr, ueAddr]() {
                        if (sat1Rnti == 0 || !sat1Rrc->HasUeManager(sat1Rnti))
                        {
                            return;
                        }
                        sat1WasLeavingAtInject = (sat1Rrc->GetUeManager(sat1Rnti)->GetState() ==
                                                  NrUeManager::HANDOVER_LEAVING);
                        if (!sat1WasLeavingAtInject || teid1 == 0 || teid3 == 0)
                        {
                            return;
                        }

                        const size_t beforeQfi1 = sat1X2TxSpy.forwardedUeData.size();
                        NrEpcX2SapUser::UeDataParams p1{};
                        p1.sourceCellId = cell0;
                        p1.targetCellId = cell1;
                        p1.gtpTeid = teid1;
                        p1.ueData = CreateTaggedIpv4UdpPacket(remoteHostAddr,
                                                              ueAddr,
                                                              40200,
                                                              kDefaultPort,
                                                              1u,
                                                              kTagChainQfi1);
                        sat1Rrc->GetEpcX2SapUser()->RecvUeData(p1);
                        if (sat1X2TxSpy.forwardedUeData.size() > beforeQfi1)
                        {
                            const auto& rec = sat1X2TxSpy.forwardedUeData.back();
                            qfi1Forwarded = true;
                            qfi1FwdTargetCell = rec.targetCellId;
                            qfi1FwdTeid = rec.gtpTeid;
                        }

                        // Only exercise QFI 3 (DRBID 5 -> Qfi2Drbid(5)=7) in HANDOVER_LEAVING
                        // after confirming QFI 1 was not shifted to DRBID 5, so TDD Red exits
                        // cleanly with code 1 instead of triggering NS_ABORT_IF(7).
                        if (qfi1Forwarded && qfi1FwdTeid == teid1)
                        {
                            const size_t beforeQfi3 = sat1X2TxSpy.forwardedUeData.size();
                            NrEpcX2SapUser::UeDataParams p3{};
                            p3.sourceCellId = cell0;
                            p3.targetCellId = cell1;
                            p3.gtpTeid = teid3;
                            p3.ueData = CreateTaggedIpv4UdpPacket(remoteHostAddr,
                                                                  ueAddr,
                                                                  40201,
                                                                  kDedicatedPort,
                                                                  1u,
                                                                  kTagChainQfi3);
                            sat1Rrc->GetEpcX2SapUser()->RecvUeData(p3);
                            if (sat1X2TxSpy.forwardedUeData.size() > beforeQfi3)
                            {
                                const auto& rec = sat1X2TxSpy.forwardedUeData.back();
                                qfi3Forwarded = true;
                                qfi3FwdTargetCell = rec.targetCellId;
                                qfi3FwdTeid = rec.gtpTeid;
                            }
                        }
                    });
                };

            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* count, uint64_t, uint16_t, uint16_t) { ++(*count); },
                    &hoEndOkCount));

            Simulator::Schedule(MilliSeconds(180), [&, sat0Rrc, ueRrc]() {
                const uint16_t srcRnti = ueRrc->GetRnti();
                if (sat0Rrc->HasUeManager(srcRnti))
                {
                    const auto& drbs = sat0Rrc->GetUeManager(srcRnti)->GetDrbMap();
                    if (auto it3 = drbs.find(3); it3 != drbs.end() && it3->second)
                    {
                        teid1 = it3->second->m_gtpTeid;
                    }
                    if (auto it5 = drbs.find(5); it5 != drbs.end() && it5->second)
                    {
                        teid3 = it5->second->m_gtpTeid;
                    }
                }
            });

            // HO #1: Sat 0 -> Sat 1.
            s.nrHelper->HandoverRequest(MilliSeconds(200),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(0),
                                        s.gnbDevs.Get(1));
            // HO #2: Sat 1 -> Sat 2 (chained HO while Sat 1 retains Sat 0->Sat 1 X2-U TEIDs).
            s.nrHelper->HandoverRequest(MilliSeconds(400),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(1),
                                        s.gnbDevs.Get(2));

            Simulator::Stop(MilliSeconds(650));
            Simulator::Run();

            ueFinalCell = ueRrc->GetCellId();
            ueRxChainQfi1 = ueDefaultRx.CountUniqueSeqByTag(kTagChainQfi1);
            ueRxChainQfi3 = ueDedicatedRx.CountUniqueSeqByTag(kTagChainQfi3);
        }

        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              2u,
                              tag + "Chained handovers Sat 0 -> Sat 1 -> Sat 2 must complete");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell2, tag + "UE must end attached to Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat1WasLeavingAtInject,
                              true,
                              tag + "Intermediate Sat 1 must be in HANDOVER_LEAVING when delayed "
                                    "X2-U packet arrives");
        NS_TEST_EXPECT_MSG_EQ(qfi1Forwarded,
                              true,
                              tag + "Delayed X2-U QFI 1 packet must be re-forwarded to Sat 2");
        NS_TEST_EXPECT_MSG_EQ(qfi1FwdTargetCell,
                              cell2,
                              tag + "Re-forwarded QFI 1 X2-U packet must target Sat 2");
        NS_TEST_EXPECT_MSG_EQ(qfi1FwdTeid,
                              teid1,
                              tag + "Chained HO HANDOVER_LEAVING must forward QFI 1 packet with "
                                    "teid1 (must not look up DRBID 5 / teid3 via Qfi2Drbid(3)=5)");
        NS_TEST_EXPECT_MSG_EQ(qfi3Forwarded,
                              true,
                              tag + "Delayed X2-U QFI 3 packet must re-forward to Sat 2 without "
                                    "aborting in GetDataRadioBearerInfo(7)");
        NS_TEST_EXPECT_MSG_EQ(qfi3FwdTargetCell,
                              cell2,
                              tag + "Re-forwarded QFI 3 X2-U packet must target Sat 2");
        NS_TEST_EXPECT_MSG_EQ(qfi3FwdTeid,
                              teid3,
                              tag + "Chained HO HANDOVER_LEAVING must forward QFI 3 packet with "
                                    "teid3");
        NS_TEST_EXPECT_MSG_EQ(ueRxChainQfi1,
                              1u,
                              tag + "UE on Sat 2 must receive chained X2-U forwarded QFI 1 packet");
        NS_TEST_EXPECT_MSG_EQ(ueRxChainQfi3,
                              1u,
                              tag + "UE on Sat 2 must receive chained X2-U forwarded QFI 3 packet");

        return (qfi1Forwarded && qfi1FwdTeid == teid1 && qfi3Forwarded && qfi3FwdTeid == teid3 &&
                ueRxChainQfi1 == 1u && ueRxChainQfi3 == 1u);
    }

    /**
     * @brief Sub-test 1c-ii: Single-bearer chained HO (Sat 0 -> Sat 1 -> Sat 2) with ONLY DRBID 3
     *        in m_drbMap (no DRBID 5), proving DoRecvUeData in HANDOVER_LEAVING does not hit
     *        NS_ABORT_IF in GetDataRadioBearerInfo(5) and forwards cleanly with teid1.
     */
    void VerifyChainedHoX2uForwardingSingleBearerNoAbort()
    {
        const std::string tag = "[1c-ii: Chained HO Single-Bearer No-Abort] ";
        constexpr uint16_t kDefaultPort = 9331;
        constexpr uint8_t kTagChainSingle = 0x75;

        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t cell2 = 0;
        uint32_t teid1 = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t ueFinalCell = 0;
        bool sat1WasLeavingAtInject = false;
        uint32_t sat1DrbCountAtInject = 0;
        bool forwarded = false;
        uint16_t fwdTargetCell = 0;
        uint32_t fwdTeid = 0;
        uint32_t ueRxChainSingle = 0;

        {
            SpyForwardingX2SapProvider sat1X2TxSpy;
            TaggedUdpReceiver ueDefaultRx;
            DrbidQfiTestCleanupGuard cleanup;
            cleanup.x2TxSpies.push_back(&sat1X2TxSpy);
            cleanup.udpReceivers.push_back(&ueDefaultRx);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, -2.0, 600000.0),
                                                    Vector(0.0, 0.0, 600000.0),
                                                    Vector(0.0, 2.0, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventT1");
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            sat0Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
            sat1Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
            sat2Rrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));

            sat1X2TxSpy.Attach(sat1Rrc, s.satNodes.Get(1)->GetObject<NrEpcX2>());

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);
            ueDefaultRx.Install(s.ueNodes.Get(0), kDefaultPort);

            uint16_t sat1Rnti = 0;
            sat1X2TxSpy.onSendHoRequestAck =
                [&](const NrEpcX2Sap::HandoverRequestAckParams& ack) {
                    if (ack.sourceCellId == cell0 && ack.targetCellId == cell1)
                    {
                        sat1Rnti = ack.newGnbUeX2apId;
                    }
                };

            sat1X2TxSpy.onSendSnStatusTransfer =
                [&, sat1Rrc, remoteHostAddr, ueAddr](
                    const NrEpcX2Sap::SnStatusTransferParams& sst) {
                    if (sst.targetCellId != cell2)
                    {
                        return;
                    }
                    Simulator::Schedule(MicroSeconds(100), [&, sat1Rrc, remoteHostAddr, ueAddr]() {
                        if (sat1Rnti == 0 || !sat1Rrc->HasUeManager(sat1Rnti))
                        {
                            return;
                        }
                        Ptr<NrUeManager> mgr = sat1Rrc->GetUeManager(sat1Rnti);
                        sat1WasLeavingAtInject = (mgr->GetState() == NrUeManager::HANDOVER_LEAVING);
                        sat1DrbCountAtInject = static_cast<uint32_t>(mgr->GetDrbMap().size());
                        if (!sat1WasLeavingAtInject || teid1 == 0)
                        {
                            return;
                        }

                        const size_t before = sat1X2TxSpy.forwardedUeData.size();
                        NrEpcX2SapUser::UeDataParams p{};
                        p.sourceCellId = cell0;
                        p.targetCellId = cell1;
                        p.gtpTeid = teid1;
                        p.ueData = CreateTaggedIpv4UdpPacket(remoteHostAddr,
                                                             ueAddr,
                                                             40300,
                                                             kDefaultPort,
                                                             1u,
                                                             kTagChainSingle);
                        sat1Rrc->GetEpcX2SapUser()->RecvUeData(p);
                        if (sat1X2TxSpy.forwardedUeData.size() > before)
                        {
                            const auto& rec = sat1X2TxSpy.forwardedUeData.back();
                            forwarded = true;
                            fwdTargetCell = rec.targetCellId;
                            fwdTeid = rec.gtpTeid;
                        }
                    });
                };

            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* count, uint64_t, uint16_t, uint16_t) { ++(*count); },
                    &hoEndOkCount));

            Simulator::Schedule(MilliSeconds(180), [&, sat0Rrc, ueRrc]() {
                const uint16_t srcRnti = ueRrc->GetRnti();
                if (sat0Rrc->HasUeManager(srcRnti))
                {
                    const auto& drbs = sat0Rrc->GetUeManager(srcRnti)->GetDrbMap();
                    if (auto it3 = drbs.find(3); it3 != drbs.end() && it3->second)
                    {
                        teid1 = it3->second->m_gtpTeid;
                    }
                }
            });

            s.nrHelper->HandoverRequest(MilliSeconds(200),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(0),
                                        s.gnbDevs.Get(1));
            s.nrHelper->HandoverRequest(MilliSeconds(400),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(1),
                                        s.gnbDevs.Get(2));

            Simulator::Stop(MilliSeconds(650));
            Simulator::Run();

            ueFinalCell = ueRrc->GetCellId();
            ueRxChainSingle = ueDefaultRx.CountUniqueSeqByTag(kTagChainSingle);
        }

        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              2u,
                              tag + "Single-bearer chained handovers Sat 0 -> Sat 1 -> Sat 2 must "
                                    "complete");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell2, tag + "UE must end attached to Sat 2");
        NS_TEST_EXPECT_MSG_EQ(sat1WasLeavingAtInject,
                              true,
                              tag + "Sat 1 must be in HANDOVER_LEAVING during chained X2-U RX");
        NS_TEST_EXPECT_MSG_EQ(sat1DrbCountAtInject,
                              1u,
                              tag + "Single-bearer UE must hold only DRBID 3 (no DRBID 5)");
        NS_TEST_EXPECT_MSG_EQ(forwarded,
                              true,
                              tag + "Single-bearer HANDOVER_LEAVING must forward delayed X2-U "
                                    "packet without NS_ABORT_IF in GetDataRadioBearerInfo(5)");
        NS_TEST_EXPECT_MSG_EQ(fwdTargetCell, cell2, tag + "Forwarded packet must target Sat 2");
        NS_TEST_EXPECT_MSG_EQ(fwdTeid, teid1, tag + "Forwarded packet must carry teid1");
        NS_TEST_EXPECT_MSG_EQ(ueRxChainSingle,
                              1u,
                              tag + "UE on Sat 2 must receive chained X2-U packet");
    }

    /**
     * @brief Sub-test 2a: Single-bearer (QFI 1 -> DRBID 3) RecvIdealUeContextRemoveRequest must
     *        call DoSendReleaseIndication with QFI 1 (not DRBID 3) so PGW deactivates QFI 1
     *        classifier and TEID without permanent leak.
     */
    void VerifyS1ReleaseIndicationSingleBearer()
    {
        const std::string tag = "[2a: S1 Release Single-Bearer] ";
        constexpr uint16_t kDlPort = 9401;
        constexpr uint8_t kTagProbe = 0x81;

        uint64_t ueImsi = 0;
        uint16_t srcRnti = 0;
        uint32_t teid1 = 0;
        std::vector<S1ReleaseIndicationRecord> relInds;
        std::vector<PgwS5uGtpuTxRecord> preReleaseGtpu;
        std::vector<PgwS5uGtpuTxRecord> postReleaseGtpu;

        {
            SpyForwardingS1SapProvider s1Spy;
            PgwS5uGtpuTxObserver pgwObs;
            TaggedUdpSender remoteDlTx;
            DrbidQfiTestCleanupGuard cleanup;
            cleanup.s1Spies.push_back(&s1Spy);
            cleanup.pgwObservers.push_back(&pgwObs);
            cleanup.udpSenders.push_back(&remoteDlTx);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventT1");
            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            ueImsi = s.ueDev->GetImsi();

            Ptr<NrEpcGnbApplication> sat0App = FindGnbEpcApplication(s.satNodes.Get(0));
            s1Spy.Attach(sat0Rrc, sat0App);
            pgwObs.Attach(s.epcHelper->GetPgwNode());

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);
            remoteDlTx.Install(remoteHost, ueAddr, kDlPort);

            // Pre-release probe confirming QFI 1 classifier/TEID is active in PGW.
            Simulator::Schedule(MilliSeconds(200), [&, sat0Rrc, ueRrc]() {
                srcRnti = ueRrc->GetRnti();
                if (sat0Rrc->HasUeManager(srcRnti))
                {
                    const auto& drbs = sat0Rrc->GetUeManager(srcRnti)->GetDrbMap();
                    if (auto it3 = drbs.find(3); it3 != drbs.end() && it3->second)
                    {
                        teid1 = it3->second->m_gtpTeid;
                    }
                }
                remoteDlTx.Send(1u, kTagProbe);
            });

            // Trigger NrUeManager::RecvIdealUeContextRemoveRequest via gNB RRC SAP.
            Simulator::Schedule(MilliSeconds(240), [&, sat0Rrc]() {
                if (srcRnti != 0)
                {
                    sat0Rrc->GetNrGnbRrcSapProvider()->RecvIdealUeContextRemoveRequest(srcRnti);
                }
            });

            // Post-release probes after S1-AP / GTP-C DeleteFlow* completes.
            Simulator::Schedule(MilliSeconds(300), [&]() {
                remoteDlTx.Send(2u, kTagProbe);
                remoteDlTx.Send(3u, kTagProbe);
            });

            Simulator::Stop(MilliSeconds(360));
            Simulator::Run();

            relInds = s1Spy.releaseIndications;
            preReleaseGtpu = pgwObs.Filter(kDlPort, MilliSeconds(190));
            std::vector<PgwS5uGtpuTxRecord> preOnly;
            for (const auto& rec : preReleaseGtpu)
            {
                if (rec.txTime < MilliSeconds(240))
                {
                    preOnly.push_back(rec);
                }
            }
            preReleaseGtpu = std::move(preOnly);
            postReleaseGtpu = pgwObs.Filter(kDlPort, MilliSeconds(295));
        }

        NS_TEST_EXPECT_MSG_NE(teid1, 0u, tag + "QFI 1 bearer must be active before release");
        NS_TEST_EXPECT_MSG_EQ(preReleaseGtpu.size(),
                              1u,
                              tag + "PGW must tunnel pre-release DL probe on QFI 1");
        if (!preReleaseGtpu.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(preReleaseGtpu[0].teid,
                                  teid1,
                                  tag + "Pre-release PGW GTP-U packet must carry teid1");
        }

        NS_TEST_EXPECT_MSG_EQ(relInds.size(),
                              1u,
                              tag + "RecvIdealUeContextRemoveRequest must send 1 S1-AP E-RAB "
                                    "Release Indication");
        if (!relInds.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(relInds[0].imsi,
                                  ueImsi,
                                  tag + "Release indication IMSI mismatch");
            NS_TEST_EXPECT_MSG_EQ(relInds[0].rnti,
                                  srcRnti,
                                  tag + "Release indication RNTI mismatch");
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(relInds[0].qfi),
                1u,
                tag + "DoSendReleaseIndication must receive QFI 1 (it.second->m_qosFlowIdentity), "
                      "not DRBID 3 (it.first)");
        }
        NS_TEST_EXPECT_MSG_EQ(postReleaseGtpu.size(),
                              0u,
                              tag + "PGW must deactivate QFI 1 classifier and TEID so post-release "
                                    "DL probes are NOT tunneled (must not leak QFI 1)");
    }

    /**
     * @brief Sub-test 2b: Multi-bearer (QFI 1 -> DRBID 3 + QFI 3 -> DRBID 5) full context removal
     *        via SendRrcConnectionRelease -> RecvIdealUeContextRemoveRequest must report QFIs
     *        {1, 3} (not DRBIDs {3, 5}) so PGW deactivates both bearers cleanly.
     */
    void VerifyS1ReleaseIndicationMultiBearerFull()
    {
        const std::string tag = "[2b: S1 Release Multi-Bearer Full] ";
        constexpr uint16_t kDefaultPort = 9411;
        constexpr uint16_t kDedicatedPort = 9413;
        constexpr uint8_t kTagProbe = 0x82;

        uint8_t dedicatedQfi = 0;
        uint16_t srcRnti = 0;
        uint32_t teid1 = 0;
        uint32_t teid3 = 0;
        std::vector<uint8_t> releasedQfis;
        std::vector<PgwS5uGtpuTxRecord> preDefault;
        std::vector<PgwS5uGtpuTxRecord> preDedicated;
        std::vector<PgwS5uGtpuTxRecord> postDefault;
        std::vector<PgwS5uGtpuTxRecord> postDedicated;

        {
            SpyForwardingS1SapProvider s1Spy;
            PgwS5uGtpuTxObserver pgwObs;
            TaggedUdpSender remoteDefaultTx;
            TaggedUdpSender remoteDedicatedTx;
            DrbidQfiTestCleanupGuard cleanup;
            cleanup.s1Spies.push_back(&s1Spy);
            cleanup.pgwObservers.push_back(&pgwObs);
            cleanup.udpSenders.push_back(&remoteDefaultTx);
            cleanup.udpSenders.push_back(&remoteDedicatedTx);

            NtnChoScenario s = BuildNtnChoScenario({Vector(0.0, 0.0, 600000.0)},
                                                   Vector(0.0, 0.0, 0.0),
                                                   "CondEventT1");
            NrQosFlow dedicatedFlow;
            Ptr<NrQosRule> dedicatedRule;
            BuildDedicatedDlFlowAndRule(kDedicatedPort, dedicatedFlow, dedicatedRule);
            dedicatedQfi =
                s.nrHelper->ActivateDedicatedQosFlow(s.ueDevs.Get(0), dedicatedFlow, dedicatedRule);

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            Ptr<NrEpcGnbApplication> sat0App = FindGnbEpcApplication(s.satNodes.Get(0));
            s1Spy.Attach(sat0Rrc, sat0App);
            pgwObs.Attach(s.epcHelper->GetPgwNode());

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);
            remoteDefaultTx.Install(remoteHost, ueAddr, kDefaultPort);
            remoteDedicatedTx.Install(remoteHost, ueAddr, kDedicatedPort);

            Simulator::Schedule(MilliSeconds(200), [&, sat0Rrc, ueRrc]() {
                srcRnti = ueRrc->GetRnti();
                if (sat0Rrc->HasUeManager(srcRnti))
                {
                    const auto& drbs = sat0Rrc->GetUeManager(srcRnti)->GetDrbMap();
                    if (auto it3 = drbs.find(3); it3 != drbs.end() && it3->second)
                    {
                        teid1 = it3->second->m_gtpTeid;
                    }
                    if (auto it5 = drbs.find(5); it5 != drbs.end() && it5->second)
                    {
                        teid3 = it5->second->m_gtpTeid;
                    }
                }
                remoteDefaultTx.Send(1u, kTagProbe);
                remoteDedicatedTx.Send(1u, kTagProbe);
            });

            // Release UE context via SendRrcConnectionRelease -> DoRecvIdealUeContextRemoveRequest.
            Simulator::Schedule(MilliSeconds(240), [&, sat0Rrc]() {
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    sat0Rrc->GetUeManager(srcRnti)->SendRrcConnectionRelease();
                }
            });

            Simulator::Schedule(MilliSeconds(300), [&]() {
                remoteDefaultTx.Send(2u, kTagProbe);
                remoteDedicatedTx.Send(2u, kTagProbe);
            });

            Simulator::Stop(MilliSeconds(360));
            Simulator::Run();

            for (const auto& rec : s1Spy.releaseIndications)
            {
                releasedQfis.push_back(rec.qfi);
            }
            std::sort(releasedQfis.begin(), releasedQfis.end());

            for (const auto& rec : pgwObs.Filter(kDefaultPort, MilliSeconds(190)))
            {
                if (rec.txTime < MilliSeconds(240))
                {
                    preDefault.push_back(rec);
                }
            }
            for (const auto& rec : pgwObs.Filter(kDedicatedPort, MilliSeconds(190)))
            {
                if (rec.txTime < MilliSeconds(240))
                {
                    preDedicated.push_back(rec);
                }
            }
            postDefault = pgwObs.Filter(kDefaultPort, MilliSeconds(295));
            postDedicated = pgwObs.Filter(kDedicatedPort, MilliSeconds(295));
        }

        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dedicatedQfi),
                              3u,
                              tag + "Dedicated QoS flow must be assigned QFI 3");
        NS_TEST_EXPECT_MSG_EQ(preDefault.size(),
                              1u,
                              tag + "Pre-release default DL probe must be tunneled by PGW");
        if (!preDefault.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(preDefault[0].teid, teid1, tag + "Pre-release QFI 1 TEID");
        }
        NS_TEST_EXPECT_MSG_EQ(preDedicated.size(),
                              1u,
                              tag + "Pre-release dedicated DL probe must be tunneled by PGW");
        if (!preDedicated.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(preDedicated[0].teid, teid3, tag + "Pre-release QFI 3 TEID");
        }

        NS_TEST_EXPECT_MSG_EQ(releasedQfis.size(),
                              2u,
                              tag + "Multi-bearer context removal must send 2 release indications");
        if (releasedQfis.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(releasedQfis[0]),
                                  1u,
                                  tag + "First released QFI must be 1 (not DRBID 3)");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(releasedQfis[1]),
                                  3u,
                                  tag + "Second released QFI must be 3 (not DRBID 5)");
        }
        NS_TEST_EXPECT_MSG_EQ(postDefault.size(),
                              0u,
                              tag + "PGW must deactivate QFI 1 (default port probe must not leak "
                                    "onto QFI 1 TEID)");
        NS_TEST_EXPECT_MSG_EQ(postDedicated.size(),
                              0u,
                              tag + "PGW must deactivate QFI 3 and QFI 1 (dedicated port probe "
                                    "must not fall back onto leaked QFI 1 TEID)");
    }

    /**
     * @brief Sub-test 2c: Multi-bearer UE in EPC (QFI 1 + dedicated QFI 3) verifying:
     *        (a) 3GPP TS 38.413 Sec. 8.2.4: a non-serving pre-Path-Switch HANDOVER_JOINING gNB
     *            (Sat 1) holding DRBID 3 (QFI 1) emits QFI 1 (not DRBID 3) on context removal and
     *            is rejected by MME so neither active flow on serving Sat 0 is torn down;
     *        (b) When the active serving gNB (Sat 0) holds ONLY DRBID 3 (QFI 1) while PGW still
     *            holds both QFI 1 and dedicated QFI 3, RecvIdealUeContextRemoveRequest on Sat 0
     *            must deactivate QFI 1 and preserve dedicated QFI 3 (never delete QFI 3 via
     *            DRBID 3).
     */
    void VerifyS1ReleaseIndicationWrongDedicatedQfiPreservation()
    {
        const std::string tag = "[2c: S1 Release Wrong Dedicated QFI 3 Guard] ";
        constexpr uint16_t kDefaultPort = 9421;
        constexpr uint16_t kDedicatedPort = 9423;
        constexpr uint8_t kTagProbe = 0x83;

        uint64_t ueImsi = 0;
        uint16_t srcRnti = 0;
        uint16_t sat1Rnti = 0;
        uint32_t teid1 = 0;
        uint32_t teid3 = 0;
        std::vector<S1ReleaseIndicationRecord> sat1RelInds;
        std::vector<S1ReleaseIndicationRecord> sat0RelInds;
        std::vector<PgwS5uGtpuTxRecord> midDefault;
        std::vector<PgwS5uGtpuTxRecord> midDedicated;
        std::vector<PgwS5uGtpuTxRecord> postDefault;
        std::vector<PgwS5uGtpuTxRecord> postDedicated;

        {
            SpyForwardingS1SapProvider sat0S1Spy;
            SpyForwardingS1SapProvider sat1S1Spy;
            PgwS5uGtpuTxObserver pgwObs;
            TaggedUdpSender remoteDefaultTx;
            TaggedUdpSender remoteDedicatedTx;
            DrbidQfiTestCleanupGuard cleanup;
            cleanup.s1Spies.push_back(&sat0S1Spy);
            cleanup.s1Spies.push_back(&sat1S1Spy);
            cleanup.pgwObservers.push_back(&pgwObs);
            cleanup.udpSenders.push_back(&remoteDefaultTx);
            cleanup.udpSenders.push_back(&remoteDedicatedTx);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -2.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1");
            const uint16_t cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];

            NrQosFlow dedicatedFlow;
            Ptr<NrQosRule> dedicatedRule;
            BuildDedicatedDlFlowAndRule(kDedicatedPort, dedicatedFlow, dedicatedRule);
            s.nrHelper->ActivateDedicatedQosFlow(s.ueDevs.Get(0), dedicatedFlow, dedicatedRule);

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            ueImsi = s.ueDev->GetImsi();

            Ptr<NrEpcGnbApplication> sat0App = FindGnbEpcApplication(s.satNodes.Get(0));
            Ptr<NrEpcGnbApplication> sat1App = FindGnbEpcApplication(s.satNodes.Get(1));
            sat0S1Spy.Attach(sat0Rrc, sat0App);
            sat1S1Spy.Attach(sat1Rrc, sat1App);
            pgwObs.Attach(s.epcHelper->GetPgwNode());

            Ptr<Node> remoteHost;
            Ipv4Address remoteHostAddr;
            Ipv4Address ueAddr;
            AttachRemoteHostToNtnScenario(s, remoteHost, remoteHostAddr, ueAddr);
            remoteDefaultTx.Install(remoteHost, ueAddr, kDefaultPort);
            remoteDedicatedTx.Install(remoteHost, ueAddr, kDedicatedPort);

            // Set up a non-serving HANDOVER_JOINING context on Sat 1 containing ONLY QFI 1
            // (DRBID 3) while Sat 0 remains the active serving gNB with QFI 1 + QFI 3.
            Simulator::Schedule(MilliSeconds(220), [&, sat0Rrc, sat1Rrc, ueRrc, cell0, cell1]() {
                srcRnti = ueRrc->GetRnti();
                if (!sat0Rrc->HasUeManager(srcRnti))
                {
                    return;
                }
                Ptr<NrUeManager> srcMgr = sat0Rrc->GetUeManager(srcRnti);
                const auto& drbs = srcMgr->GetDrbMap();
                if (auto it3 = drbs.find(3); it3 != drbs.end() && it3->second)
                {
                    teid1 = it3->second->m_gtpTeid;
                }
                if (auto it5 = drbs.find(5); it5 != drbs.end() && it5->second)
                {
                    teid3 = it5->second->m_gtpTeid;
                }

                NrEpcX2SapUser::HandoverRequestParams req{};
                req.oldGnbUeX2apId = 999; // Unused on Sat 0 so Sat 0 ignores prep-fail/ack
                req.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
                req.sourceCellId = cell0;
                req.targetCellId = cell1;
                req.mmeUeS1apId = ueImsi;
                req.ueAggregateMaxBitRateDownlink = 200000;
                req.ueAggregateMaxBitRateUplink = 100000;
                req.rrcContext = Create<Packet>(16);
                for (const auto& erab : srcMgr->GetErabList())
                {
                    if (erab.erabId == 1)
                    {
                        req.bearers.push_back(erab);
                    }
                }
                sat1Rrc->GetEpcX2SapUser()->RecvHandoverRequest(req);
                if (!sat1Rrc->GetUeMap().empty())
                {
                    sat1Rnti = sat1Rrc->GetUeMap().begin()->first;
                }
            });

            // Phase A: Remove the non-serving pre-Path-Switch context on Sat 1. MME must reject
            // it (3GPP TS 38.413 Sec. 8.2.4) so active serving Sat 0 flows remain intact.
            Simulator::Schedule(MilliSeconds(250), [&, sat1Rrc]() {
                if (sat1Rnti != 0)
                {
                    sat1Rrc->GetNrGnbRrcSapProvider()->RecvIdealUeContextRemoveRequest(sat1Rnti);
                }
            });

            Simulator::Schedule(MilliSeconds(290), [&]() {
                remoteDefaultTx.Send(1u, kTagProbe);
                remoteDedicatedTx.Send(1u, kTagProbe);
            });

            Simulator::Schedule(MilliSeconds(315), [&]() {
                midDefault = pgwObs.Filter(kDefaultPort, MilliSeconds(285));
                midDedicated = pgwObs.Filter(kDedicatedPort, MilliSeconds(285));
            });

            // Phase B: Locally drop DRBID 5 (QFI 3) on active serving Sat 0 (no S1-AP release)
            // so Sat 0 holds ONLY DRBID 3 (QFI 1) while PGW still holds both QFI 1 and QFI 3.
            Simulator::Schedule(MilliSeconds(320), [&, sat0Rrc]() {
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    sat0Rrc->GetUeManager(srcRnti)->ReleaseDataRadioBearer(5);
                }
            });

            // Trigger context removal on active serving Sat 0: must release QFI 1, NOT QFI 3.
            Simulator::Schedule(MilliSeconds(350), [&, sat0Rrc]() {
                if (srcRnti != 0)
                {
                    sat0Rrc->GetNrGnbRrcSapProvider()->RecvIdealUeContextRemoveRequest(srcRnti);
                }
            });

            // Probe PGW classification for both default (QFI 1) and dedicated (QFI 3) ports.
            Simulator::Schedule(MilliSeconds(400), [&]() {
                remoteDefaultTx.Send(1u, kTagProbe);
                remoteDedicatedTx.Send(1u, kTagProbe);
            });

            Simulator::Stop(MilliSeconds(460));
            Simulator::Run();

            sat1RelInds = sat1S1Spy.releaseIndications;
            sat0RelInds = sat0S1Spy.releaseIndications;
            postDefault = pgwObs.Filter(kDefaultPort, MilliSeconds(395));
            postDedicated = pgwObs.Filter(kDedicatedPort, MilliSeconds(395));
        }

        NS_TEST_EXPECT_MSG_NE(srcRnti, 0u, tag + "Serving Sat 0 RNTI must be non-zero");
        NS_TEST_EXPECT_MSG_NE(sat1Rnti,
                              0u,
                              tag + "Sat 1 must create HANDOVER_JOINING context for QFI 1");
        NS_TEST_EXPECT_MSG_NE(teid1, 0u, tag + "QFI 1 TEID must be non-zero");
        NS_TEST_EXPECT_MSG_NE(teid3, 0u, tag + "QFI 3 TEID must be non-zero");
        NS_TEST_EXPECT_MSG_EQ(sat1RelInds.size(),
                              1u,
                              tag + "Non-serving Sat 1 context removal must emit 1 indication");
        if (!sat1RelInds.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(sat1RelInds[0].qfi),
                1u,
                tag + "Sat 1 must report QFI 1, NOT DRBID 3 (which collides with dedicated QFI 3)");
        }
        NS_TEST_EXPECT_MSG_EQ(midDefault.size(),
                              1u,
                              tag + "MME must reject non-serving pre-Path-Switch Sat 1 release so "
                                    "serving Sat 0 QFI 1 remains active");
        NS_TEST_EXPECT_MSG_EQ(midDedicated.size(),
                              1u,
                              tag + "MME must reject non-serving pre-Path-Switch Sat 1 release so "
                                    "serving Sat 0 dedicated QFI 3 remains active");
        NS_TEST_EXPECT_MSG_EQ(sat0RelInds.size(),
                              1u,
                              tag + "Active serving Sat 0 context removal must emit 1 indication");
        if (!sat0RelInds.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(sat0RelInds[0].qfi),
                1u,
                tag + "Active serving Sat 0 must release QFI 1, NOT DRBID 3");
        }
        NS_TEST_EXPECT_MSG_EQ(postDefault.size(),
                              0u,
                              tag + "PGW must deactivate QFI 1 after active serving Sat 0 release");
        NS_TEST_EXPECT_MSG_EQ(postDedicated.size(),
                              1u,
                              tag + "PGW must preserve dedicated QFI 3 (must not mistakenly delete "
                                    "QFI 3 when releasing DRBID 3 / QFI 1)");
        if (!postDedicated.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(
                postDedicated[0].teid,
                teid3,
                tag + "Dedicated port must remain classified on teid3 (QFI 3), not fall back onto "
                      "leaked teid1 (QFI 1)");
        }
    }

    void DoRun() override
    {
        // Part 1: NrGnbRrc::DoRecvUeData() QFI vs DRBID mapping in X2-U forwarding.
        const bool singleOk = VerifySingleBearerX2uForwarding();
        const bool multiOk = VerifyMultiBearerX2uForwarding();
        const bool chainedMultiOk = VerifyChainedHoX2uForwardingMultiBearer();

        // Part 2: NrUeManager::RecvIdealUeContextRemoveRequest() S1-AP E-RAB Release Indication.
        VerifyS1ReleaseIndicationSingleBearer();
        VerifyS1ReleaseIndicationMultiBearerFull();
        VerifyS1ReleaseIndicationWrongDedicatedQfiPreservation();

        // Part 1c-ii: Exercise single-bearer HANDOVER_LEAVING (only DRBID 3 in m_drbMap, no
        // DRBID 5). Explicitly guarded with an if-check (since ns-3 test-runner continues past
        // NS_TEST_ASSERT_* by default) so TDD Red exits cleanly with code 1 instead of aborting
        // via NS_ABORT_IF in GetDataRadioBearerInfo(5), while TDD Green runs it in full.
        const bool x2uQfiMappingOk = singleOk && multiOk && chainedMultiOk;
        NS_TEST_EXPECT_MSG_EQ(
            x2uQfiMappingOk,
            true,
            "DoRecvUeData X2-U QFI mapping must pass before running single-bearer "
            "HANDOVER_LEAVING no-abort verification");
        if (x2uQfiMappingOk)
        {
            VerifyChainedHoX2uForwardingSingleBearerNoAbort();
        }
    }
};

// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Spy NrMacSapProvider recording DL buffer status reports by (RNTI, LCID).
 */
class HoDrbQfiSpyMacSapProvider : public NrMacSapProvider
{
  public:
    void TransmitPdu(TransmitPduParameters /*params*/) override
    {
    }

    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        ++totalBsrCount;
        ++bsrByLc[{params.rnti, params.lcid}];
    }

    uint32_t totalBsrCount{0}; ///< Total BSRs received
    std::map<std::pair<uint16_t, uint8_t>, uint32_t> bsrByLc; ///< BSR count per (RNTI, LCID)
};

/**
 * @ingroup tests
 * @brief Spy NrCcmRrcSapProvider recording (QFI, LCID) pairs passed to SetupDataRadioBearer.
 */
class HoDrbQfiSpyCcmRrcSapProvider : public NrCcmRrcSapProvider
{
  public:
    void ReportUeMeas(uint16_t /*rnti*/, NrRrcSap::MeasResults /*measResults*/) override
    {
    }

    void AddUe(uint16_t /*rnti*/, uint8_t /*state*/) override
    {
    }

    void AddLc(NrGnbCmacSapProvider::LcInfo /*lcInfo*/, NrMacSapUser* /*msu*/) override
    {
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    std::vector<LcsConfig> SetupDataRadioBearer(NrQosFlow flow,
                                                uint8_t qfi,
                                                uint16_t rnti,
                                                uint8_t lcid,
                                                uint8_t lcGroup,
                                                NrMacSapUser* msu) override
    {
        setupCalls.emplace_back(qfi, lcid);
        LcsConfig cfg{};
        cfg.componentCarrierId = 0;
        cfg.lc.rnti = rnti;
        cfg.lc.lcId = lcid;
        cfg.lc.lcGroup = lcGroup;
        cfg.lc.fiveQi = flow.fiveQi;
        cfg.lc.resourceType = flow.GetResourceType();
        cfg.msu = msu;
        return {cfg};
    }

    std::vector<uint8_t> ReleaseDataRadioBearer(uint16_t /*rnti*/, uint8_t lcid) override
    {
        releasedLcids.push_back(lcid);
        return {0};
    }

    NrMacSapUser* ConfigureSignalBearer(NrGnbCmacSapProvider::LcInfo /*lcInfo*/,
                                        NrMacSapUser* rlcMacSapUser) override
    {
        return rlcMacSapUser;
    }

    void RegisterSignalBearer(uint16_t /*rnti*/,
                              uint8_t /*lcid*/,
                              NrMacSapUser* /*rlcMacSapUser*/) override
    {
    }

    std::vector<std::pair<uint8_t, uint8_t>> setupCalls; ///< Recorded (qfi, lcid) setups
    std::vector<uint8_t> releasedLcids;                  ///< Recorded released LCIDs
};

/**
 * @ingroup tests
 * @brief Spy NrEpcGnbS1SapProvider capturing PathSwitchRequest and bearer release indications.
 */
class HoDrbQfiSpyS1SapProvider : public NrEpcGnbS1SapProvider
{
  public:
    void InitialUeMessage(uint64_t imsi, uint16_t rnti) override
    {
        initialUeCalls.emplace_back(imsi, rnti);
    }

    void DoSendReleaseIndication(uint64_t /*imsi*/, uint16_t /*rnti*/, uint8_t qfi) override
    {
        releasedQfis.push_back(qfi);
    }

    void PathSwitchRequest(PathSwitchRequestParameters params) override
    {
        ++pathSwitchCount;
        lastPathSwitch = std::move(params);
    }

    void UeContextRelease(uint16_t /*rnti*/) override
    {
    }

    std::vector<std::pair<uint64_t, uint16_t>> initialUeCalls; ///< Recorded InitialUeMessage calls
    std::vector<uint8_t> releasedQfis;                         ///< Recorded released QFIs
    uint32_t pathSwitchCount{0};                               ///< PathSwitchRequest call count
    PathSwitchRequestParameters lastPathSwitch;                ///< Latest PathSwitchRequest params
};

/**
 * @ingroup tests
 * @brief Spy NrGnbRrcSapUser capturing encoded handover commands and reconfigurations.
 */
class HoDrbQfiSpyGnbRrcSapUser : public NrGnbRrcSapUser
{
  public:
    void SetupUe(uint16_t rnti, SetupUeParameters /*params*/) override
    {
        if (gnbRrcSapProvider)
        {
            NrGnbRrcSapProvider::CompleteSetupUeParameters csup{};
            csup.srb0SapUser = &srb0Spy;
            csup.srb1SapUser = &srb1Spy;
            gnbRrcSapProvider->CompleteSetupUe(rnti, csup);
        }
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    void SendSystemInformation(uint16_t /*cellId*/, SystemInformation /*msg*/) override
    {
    }

    void SendRrcConnectionSetup(uint16_t /*rnti*/, RrcConnectionSetup /*msg*/) override
    {
    }

    void SendRrcConnectionReconfiguration(uint16_t /*rnti*/,
                                          RrcConnectionReconfiguration msg) override
    {
        lastSentReconfig = std::move(msg);
    }

    void SendRrcConnectionReestablishment(uint16_t /*rnti*/,
                                          RrcConnectionReestablishment /*msg*/) override
    {
    }

    void SendRrcConnectionReestablishmentReject(uint16_t /*rnti*/,
                                                RrcConnectionReestablishmentReject /*msg*/) override
    {
    }

    void SendRrcConnectionRelease(uint16_t /*rnti*/, RrcConnectionRelease /*msg*/) override
    {
    }

    void SendRrcConnectionReject(uint16_t /*rnti*/, RrcConnectionReject /*msg*/) override
    {
    }

    Ptr<Packet> EncodeHandoverPreparationInformation(HandoverPreparationInfo /*msg*/) override
    {
        return Create<Packet>(10);
    }

    HandoverPreparationInfo DecodeHandoverPreparationInformation(Ptr<Packet> /*p*/) override
    {
        return HandoverPreparationInfo{};
    }

    Ptr<Packet> EncodeHandoverCommand(RrcConnectionReconfiguration msg) override
    {
        ++encodeHoCmdCount;
        lastEncodedHoCmd = std::move(msg);
        return Create<Packet>(10);
    }

    RrcConnectionReconfiguration DecodeHandoverCommand(Ptr<Packet> /*p*/) override
    {
        return decodeHoCmdReply;
    }

    NrGnbRrcSapProvider* gnbRrcSapProvider{nullptr};  ///< Target NrGnbRrc SAP provider
    RrcDispStubRlcSapUser srb0Spy;                    ///< Safe SRB0 RLC SAP user spy
    RrcDispSpyPdcpSapUser srb1Spy;                    ///< Safe SRB1 PDCP SAP user spy
    uint32_t encodeHoCmdCount{0};                     ///< EncodeHandoverCommand call count
    RrcConnectionReconfiguration lastEncodedHoCmd{};  ///< Latest encoded handover command
    RrcConnectionReconfiguration lastSentReconfig{};  ///< Latest sent RRC reconfiguration
    RrcConnectionReconfiguration decodeHoCmdReply{};  ///< Handover command returned on decode
};

/**
 * @ingroup tests
 * @brief Lightweight standalone NrGnbRrc harness with RAII cleanup for DRB/QFI mapping tests.
 */
struct HoDrbQfiGnbHarness
{
    HoDrbQfiSpyMacSapProvider macSpy;        ///< MAC SAP spy
    RrcDispStubGnbCmacSapProvider cmacStub;  ///< CMAC SAP stub
    RrcDispStubGnbCphySapProvider cphyStub;  ///< CPHY SAP stub
    HoDrbQfiSpyCcmRrcSapProvider ccmSpy;     ///< CCM SAP spy
    HoDrbQfiSpyS1SapProvider s1Spy;          ///< S1 SAP spy
    RrcDispSpyX2SapProvider x2Spy;           ///< X2 SAP spy
    HoDrbQfiSpyGnbRrcSapUser rrcUserSpy;     ///< RRC SAP user spy

    Ptr<NrGnbRrc> gnbRrc;                                 ///< NrGnbRrc under test
    Ptr<BandwidthPartGnb> bwp;                            ///< Single BWP carrier
    std::vector<std::pair<uint16_t, uint8_t>> ulForwarded; ///< Recorded UL (RNTI, QFI) tags

    /**
     * @brief Initialize standalone NrGnbRrc with AM RLC bearers and spies.
     */
    void Init()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        gnbRrc = CreateObject<NrGnbRrc>();
        gnbRrc->GetNrCcmRrcSapUser()->SetNumberOfComponentCarriers(1);
        gnbRrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
        gnbRrc->SetAttribute("EnableRachLessHandover", BooleanValue(true));

        rrcUserSpy.gnbRrcSapProvider = gnbRrc->GetNrGnbRrcSapProvider();
        gnbRrc->SetNrGnbCmacSapProvider(&cmacStub, 0);
        gnbRrc->SetNrGnbCphySapProvider(&cphyStub, 0);
        gnbRrc->SetNrCcmRrcSapProvider(&ccmSpy);
        gnbRrc->SetNrMacSapProvider(&macSpy);
        gnbRrc->SetS1SapProvider(&s1Spy);
        gnbRrc->SetEpcX2SapProvider(&x2Spy);
        gnbRrc->SetNrGnbRrcSapUser(&rrcUserSpy);
        gnbRrc->SetForwardUpCallback(MakeBoundCallback(
            +[](std::vector<std::pair<uint16_t, uint8_t>>* out, Ptr<Packet> p) {
                NrQosFlowTag tag;
                if (p && p->PeekPacketTag(tag))
                {
                    out->emplace_back(tag.GetRnti(), tag.GetQfi());
                }
            },
            &ulForwarded));

        bwp = CreateObject<BandwidthPartGnb>();
        bwp->SetCellId(1);
        bwp->SetBwpId(0);
        Ptr<NrGnbPhy> phy = CreateObject<NrGnbPhy>();
        Ptr<NrGnbMac> mac = CreateObject<NrGnbMac>();
        Ptr<NrMacSchedulerTdmaRR> sched = CreateObject<NrMacSchedulerTdmaRR>();
        phy->SetPhySapUser(mac->GetPhySapUser());
        mac->SetNrMacSchedSapProvider(sched->GetMacSchedSapProvider());
        sched->SetMacSchedSapUser(mac->GetNrMacSchedSapUser());
        bwp->SetPhy(phy);
        bwp->SetMac(mac);
        bwp->SetNrMacScheduler(sched);
        std::map<uint8_t, Ptr<BandwidthPartGnb>> ccMap;
        ccMap[0] = bwp;
        gnbRrc->ConfigureCarriers(ccMap);
        gnbRrc->ConfigureCell(ccMap);
    }

    /**
     * @brief Dispose all ns-3 objects owned by this harness before stack spies unwind.
     */
    ~HoDrbQfiGnbHarness()
    {
        if (gnbRrc)
        {
            for (const auto& [rnti, ueMgr] : gnbRrc->GetUeMap())
            {
                if (!ueMgr)
                {
                    continue;
                }
                for (const auto& [drbId, drb] : ueMgr->GetDrbMap())
                {
                    if (drb)
                    {
                        if (drb->m_pdcp)
                        {
                            drb->m_pdcp->Dispose();
                        }
                        if (drb->m_rlc)
                        {
                            drb->m_rlc->Dispose();
                        }
                    }
                }
                PointerValue srb1Val;
                ueMgr->GetAttribute("Srb1", srb1Val);
                if (auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>())
                {
                    if (srb1->m_pdcp)
                    {
                        srb1->m_pdcp->Dispose();
                    }
                    if (srb1->m_rlc)
                    {
                        srb1->m_rlc->Dispose();
                    }
                }
                if (auto srb0 = ueMgr->GetSrb0())
                {
                    if (srb0->m_rlc)
                    {
                        srb0->m_rlc->Dispose();
                    }
                }
                ueMgr->Dispose();
            }
            gnbRrc->Dispose();
            gnbRrc = nullptr;
        }
        if (bwp)
        {
            bwp->Dispose();
            bwp = nullptr;
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.423 Sec. 9.1.1.1 / TS 38.300 Sec. 9.2.3.2 DRB-to-QFI preservation
 *        in NrUeManager::SetupDataRadioBearer() after non-contiguous QoS flow release:
 *        1. Target DoRecvHandoverRequest() with non-contiguous QFIs (e.g. {1, 4, 6} after
 *           releasing QFI 3 and QFI 5), out-of-order QFIs ({4, 1}), CHO cause
 *           (ConditionalHandover), and qfi==0 fallback must allocate DRBID = Qfi2Drbid(qfi)
 *           for every non-zero QFI instead of sequential DRBIDs (3, 5, 6, ...), preventing
 *           NS_ASSERT_MSG("QFI mismatch") crashes and DL blackholes;
 *        2. RLF reconnection invoking ResetContextForFreshConnection() (from both
 *           CONNECTED_NORMALLY and HANDOVER_LEAVING) followed by S1 bearer setup for
 *           non-contiguous surviving QFIs {1, 4} must allocate DRB 3 and DRB 6 with working
 *           DL SendData and UL QFI tagging;
 *        3. End-to-end reactive X2 handover (Ideal and Real RRC) after activating QFI 1, 3, 4
 *           and releasing QFI 3 must preserve DRB 3 (QFI 1) and DRB 6 (QFI 4) on both target
 *           gNB and UE with zero DL blackhole and working bidirectional UDP traffic on QFI 4;
 *        4. End-to-end UE-autonomous CondEventT1 CHO (Ideal and Real RRC) after releasing
 *           QFI 3 must pre-prepare DRB 3 and DRB 6 at the target, execute CHO autonomously,
 *           and deliver post-CHO DL and UL UDP traffic on both QFI 1 and QFI 4.
 */
class NrNtnHoNonContiguousQfiDrbTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnHoNonContiguousQfiDrbTestCase()
        : TestCase("3GPP TS 38.423 9.1.1.1 and TS 38.300 9.2.3.2 target gNB SetupDataRadioBearer "
                   "respects QFI on handover, CHO, and RLF reconnect after non-contiguous flow "
                   "release")
    {
    }

  private:
    /**
     * @brief Record a failure diagnostic into @p err when @p cond is false.
     *
     * @param err Output diagnostic stream.
     * @param cond Boolean condition that must hold.
     * @param msg Failure description to record if @p cond is false.
     */
    static void Check(std::ostringstream& err, bool cond, const std::string& msg)
    {
        if (!cond)
        {
            if (!err.str().empty())
            {
                err << " | ";
            }
            err << msg;
        }
    }

    /**
     * @brief Run @p fn in an isolated child process (when fork is available) so an NS_ASSERT
     *        or fatal crash in the unfixed implementation fails the test cleanly with exit code 1
     *        while release-build functional mismatches report detailed diagnostics over a pipe.
     *
     * @param tag Sub-test label prefix for failure messages.
     * @param fn Test body appending any failure diagnostics to its output stream.
     */
    void RunIsolatedSubtest(const std::string& tag,
                            const std::function<void(std::ostringstream&)>& fn)
    {
#ifdef NR_NTN_CHO_TEST_HAS_FORK
        std::cout.flush();
        std::cerr.flush();
        std::clog.flush();
        std::fflush(nullptr);

        int pipeFd[2] = {-1, -1};
        if (pipe(pipeFd) != 0)
        {
            NS_TEST_EXPECT_MSG_EQ(false, true, tag << "pipe() failed before isolated sub-test");
            return;
        }

        const pid_t pid = fork();
        if (pid < 0)
        {
            close(pipeFd[0]);
            close(pipeFd[1]);
            NS_TEST_EXPECT_MSG_EQ(false, true, tag << "fork() failed for isolated sub-test");
            return;
        }

        if (pid == 0)
        {
            close(pipeFd[0]);
            std::ostringstream err;
            fn(err);
            const std::string msg = err.str();
            const char* data = msg.data();
            std::size_t remaining = msg.size();
            while (remaining > 0)
            {
                const ssize_t written = write(pipeFd[1], data, remaining);
                if (written > 0)
                {
                    data += written;
                    remaining -= static_cast<std::size_t>(written);
                }
                else if (written < 0 && errno == EINTR)
                {
                    continue;
                }
                else
                {
                    break;
                }
            }
            close(pipeFd[1]);
            _exit(msg.empty() ? 0 : 2);
        }

        close(pipeFd[1]);
        std::string childMsg;
        char buf[512];
        for (;;)
        {
            const ssize_t n = read(pipeFd[0], buf, sizeof(buf));
            if (n > 0)
            {
                childMsg.append(buf, static_cast<std::size_t>(n));
            }
            else if (n < 0 && errno == EINTR)
            {
                continue;
            }
            else
            {
                break;
            }
        }
        close(pipeFd[0]);

        int status = 0;
        while (waitpid(pid, &status, 0) < 0)
        {
            if (errno != EINTR)
            {
                NS_TEST_EXPECT_MSG_EQ(false, true, tag << "waitpid() failed");
                return;
            }
        }

        if (WIFSIGNALED(status))
        {
            NS_TEST_EXPECT_MSG_EQ(false,
                                  true,
                                  tag << "aborted with signal " << WTERMSIG(status)
                                      << " (target SetupDataRadioBearer must allocate DRBID from "
                                         "qfi without hitting NS_ASSERT QFI mismatch)");
            return;
        }
        if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
        {
            NS_TEST_EXPECT_MSG_EQ(false,
                                  true,
                                  tag << (childMsg.empty() ? "sub-test exited with non-zero status"
                                                           : childMsg));
        }
#else
        std::ostringstream err;
        fn(err);
        NS_TEST_EXPECT_MSG_EQ(err.str().empty(), true, tag << err.str());
#endif
    }

    /**
     * @brief Extract sorted DRB IDs from an NrUeRrc or NrUeManager DataRadioBearerMap attribute.
     *
     * @param owner Object exposing DataRadioBearerMap.
     * @return Map of drbid -> (m_qosFlowIdentity, m_drbIdentity, m_logicalChannelIdentity).
     */
    static std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> SnapshotDrbMap(
        Ptr<Object> owner)
    {
        std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> out;
        if (!owner)
        {
            return out;
        }
        ObjectMapValue drbMapVal;
        owner->GetAttribute("DataRadioBearerMap", drbMapVal);
        for (auto it = drbMapVal.Begin(); it != drbMapVal.End(); ++it)
        {
            Ptr<NrDataRadioBearerInfo> info = DynamicCast<NrDataRadioBearerInfo>(it->second);
            if (info)
            {
                out[static_cast<uint8_t>(it->first)] = {info->m_qosFlowIdentity,
                                                        info->m_drbIdentity,
                                                        info->m_logicalChannelIdentity};
            }
        }
        return out;
    }

    /**
     * @brief Build a dedicated NrQosRule matching a specific DL UE port and UL remote host port.
     *
     * @param dlLocalPort UE-side UDP destination port for downlink traffic.
     * @param ulRemotePort RemoteHost-side UDP destination port for uplink traffic.
     * @param precedence QoS rule evaluation precedence (lower value = higher priority).
     * @return Configured NrQosRule.
     */
    static Ptr<NrQosRule> MakeDedicatedPortRule(uint16_t dlLocalPort,
                                                uint16_t ulRemotePort,
                                                uint8_t precedence)
    {
        Ptr<NrQosRule> rule = Create<NrQosRule>();
        rule->SetPrecedence(precedence);

        NrQosRule::PacketFilter dlFilter;
        dlFilter.direction = NrQosRule::DOWNLINK;
        dlFilter.localPortStart = dlLocalPort;
        dlFilter.localPortEnd = dlLocalPort;
        rule->Add(dlFilter);

        NrQosRule::PacketFilter ulFilter;
        ulFilter.direction = NrQosRule::UPLINK;
        ulFilter.remotePortStart = ulRemotePort;
        ulFilter.remotePortEnd = ulRemotePort;
        rule->Add(ulFilter);

        return rule;
    }

    /**
     * @brief Sub-test 1A: Standalone target gNB DoRecvHandoverRequest() with non-contiguous QFIs
     *        {1, 4, 6} (gaps at released QFI 3 and QFI 5), verifying DRB map, handover command,
     *        CCM setup LCIDs, SN STATUS TRANSFER, DL packet delivery (no blackhole), UL QFI
     *        tagging, and post-HO release of QFI 4.
     */
    void VerifyStandaloneNonContiguousHandover()
    {
        RunIsolatedSubtest(
            "[Sub-test 1A: Standalone HO non-contiguous QFIs {1,4,6}] ",
            [](std::ostringstream& err) {
                HoDrbQfiGnbHarness h;
                h.Init();

                constexpr uint64_t kImsi = 101;
                constexpr uint16_t kOldX2apId = 17;
                const std::vector<std::tuple<uint8_t, uint8_t, uint32_t, uint32_t, uint32_t>>
                    kBearers = {
                        // (qfi, expectedDrbid, teid, dlSn, ulSn)
                        {1, 3, 8001, 11, 21},
                        {4, 6, 8004, 44, 54},
                        {6, 8, 8006, 66, 76},
                    };

                NrEpcX2SapUser::HandoverRequestParams hoReq{};
                hoReq.oldGnbUeX2apId = kOldX2apId;
                hoReq.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
                hoReq.sourceCellId = 99;
                hoReq.targetCellId = 1;
                hoReq.mmeUeS1apId = kImsi;
                for (const auto& [qfi, expectedDrb, teid, dlSn, ulSn] : kBearers)
                {
                    (void)expectedDrb;
                    (void)dlSn;
                    (void)ulSn;
                    NrEpcX2Sap::ErabToBeSetupItem item{};
                    item.erabId = qfi;
                    item.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                    item.dlForwarding = false;
                    item.transportLayerAddress = Ipv4Address("10.0.0.1");
                    item.gtpTeid = teid;
                    hoReq.bearers.push_back(item);
                }

                h.gnbRrc->GetEpcX2SapUser()->RecvHandoverRequest(hoReq);
                const uint16_t targetRnti = h.x2Spy.lastNewGnbUeX2apId;
                Check(err, targetRnti != 0, "Target gNB must admit UE and return non-zero RNTI");
                Check(err,
                      targetRnti != 0 && h.gnbRrc->HasUeManager(targetRnti),
                      "Target gNB must hold NrUeManager for admitted handover RNTI");
                if (targetRnti == 0 || !h.gnbRrc->HasUeManager(targetRnti))
                {
                    return;
                }

                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(targetRnti);
                const auto& drbMap = ueMgr->GetDrbMap();
                Check(err,
                      drbMap.size() == 3u,
                      "Target m_drbMap must contain 3 bearers (got " +
                          std::to_string(drbMap.size()) + ")");
                Check(err,
                      drbMap.find(5) == drbMap.end() && drbMap.find(7) == drbMap.end(),
                      "Target m_drbMap must not allocate skipped DRBIDs 5 or 7");

                for (const auto& [qfi, expectedDrb, teid, dlSn, ulSn] : kBearers)
                {
                    (void)dlSn;
                    (void)ulSn;
                    auto it = drbMap.find(expectedDrb);
                    Check(err,
                          it != drbMap.end(),
                          "Target m_drbMap missing expected DRBID " + std::to_string(expectedDrb) +
                              " for QFI " + std::to_string(qfi));
                    if (it != drbMap.end() && it->second)
                    {
                        Check(err,
                              it->second->m_drbIdentity == expectedDrb,
                              "DRB identity mismatch for QFI " + std::to_string(qfi));
                        Check(err,
                              it->second->m_logicalChannelIdentity == expectedDrb,
                              "LCID mismatch for QFI " + std::to_string(qfi));
                        Check(err,
                              it->second->m_qosFlowIdentity == qfi,
                              "Stored QFI mismatch for DRB " + std::to_string(expectedDrb));
                        Check(err,
                              it->second->m_gtpTeid == teid,
                              "Stored TEID mismatch for DRB " + std::to_string(expectedDrb));
                        Check(err,
                              it->second->m_pdcp != nullptr && it->second->m_rlc != nullptr,
                              "PDCP and RLC must be created for DRB " +
                                  std::to_string(expectedDrb));
                    }
                }

                // Verify CCM SetupDataRadioBearer received exact (qfi, lcid) pairs.
                const std::vector<std::pair<uint8_t, uint8_t>> expectedCcm = {
                    {1, 3},
                    {4, 6},
                    {6, 8},
                };
                Check(err,
                      h.ccmSpy.setupCalls == expectedCcm,
                      "CCM SetupDataRadioBearer must receive LCIDs {3, 6, 8} matching QFIs {1, 4, "
                      "6}");

                // Verify encoded handover command carries matching drbToAddModList entries.
                Check(err, h.rrcUserSpy.encodeHoCmdCount == 1u, "Handover command must be encoded");
                std::map<uint8_t, std::pair<uint8_t, uint8_t>> cmdDrbs;
                for (const auto& dtam :
                     h.rrcUserSpy.lastEncodedHoCmd.radioResourceConfigDedicated.drbToAddModList)
                {
                    cmdDrbs[dtam.drbIdentity] = {dtam.qosFlowIdentity,
                                                 dtam.logicalChannelIdentity};
                }
                const std::map<uint8_t, std::pair<uint8_t, uint8_t>> expectedCmdDrbs = {
                    {3, {1, 3}},
                    {6, {4, 6}},
                    {8, {6, 8}},
                };
                Check(err,
                      cmdDrbs == expectedCmdDrbs,
                      "Handover command drbToAddModList must map DRB {3,6,8} to QFI {1,4,6} and "
                      "LCID {3,6,8}");

                // Deliver SN STATUS TRANSFER for QFIs {1, 4, 6} and verify PDCP SN sync.
                NrEpcX2SapUser::SnStatusTransferParams snParams{};
                snParams.oldGnbUeX2apId = kOldX2apId;
                snParams.newGnbUeX2apId = targetRnti;
                snParams.sourceCellId = 99;
                snParams.targetCellId = 1;
                for (const auto& [qfi, expectedDrb, teid, dlSn, ulSn] : kBearers)
                {
                    (void)expectedDrb;
                    (void)teid;
                    NrEpcX2Sap::ErabsSubjectToStatusTransferItem st{};
                    st.erabId = qfi;
                    st.dlPdcpSn = dlSn;
                    st.ulPdcpSn = ulSn;
                    snParams.erabsSubjectToStatusTransferList.push_back(st);
                }
                h.gnbRrc->GetEpcX2SapUser()->RecvSnStatusTransfer(snParams);
                for (const auto& [qfi, expectedDrb, teid, dlSn, ulSn] : kBearers)
                {
                    (void)teid;
                    auto it = drbMap.find(expectedDrb);
                    if (it != drbMap.end() && it->second && it->second->m_pdcp)
                    {
                        const NrPdcp::Status st = it->second->m_pdcp->GetStatus();
                        Check(err,
                              st.txSn == dlSn && st.rxSn == ulSn,
                              "SN STATUS TRANSFER must set txSn/rxSn on DRB " +
                                  std::to_string(expectedDrb) + " (QFI " + std::to_string(qfi) +
                                  ")");
                    }
                }

                // Complete handover to CONNECTED_NORMALLY. MemberNrGnbRrcSapProvider dispatches
                // via Simulator::ScheduleNow(), so each subsequent step runs on its own ms tick.
                Simulator::Schedule(MilliSeconds(1), [&]() {
                    NrRrcSap::RrcConnectionReconfigurationCompleted hoComp{};
                    hoComp.rrcTransactionIdentifier = 0;
                    h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(
                        targetRnti,
                        hoComp);
                });

                Simulator::Schedule(MilliSeconds(2), [&]() {
                    Check(err,
                          h.s1Spy.pathSwitchCount == 1u &&
                              h.s1Spy.lastPathSwitch.flowsToBeSwitched.size() == 3u,
                          "PathSwitchRequest must include all 3 surviving QFIs {1, 4, 6}");

                    NrEpcGnbS1SapUser::PathSwitchRequestAcknowledgeParameters psAck{};
                    psAck.rnti = targetRnti;
                    h.gnbRrc->GetS1SapUser()->PathSwitchRequestAcknowledge(psAck);
                    if (ueMgr->GetState() == NrUeManager::CONNECTION_RECONFIGURATION)
                    {
                        NrRrcSap::RrcConnectionReconfigurationCompleted postPsComp{};
                        postPsComp.rrcTransactionIdentifier = 0;
                        h.gnbRrc->GetNrGnbRrcSapProvider()
                            ->RecvRrcConnectionReconfigurationCompleted(targetRnti, postPsComp);
                    }
                });

                Simulator::Schedule(MicroSeconds(2500), [&]() {
                    Check(err,
                          ueMgr->GetState() == NrUeManager::CONNECTED_NORMALLY,
                          "Target UE manager must reach CONNECTED_NORMALLY after PathSwitchAck");
                });

                // Schedule DL SendData for QFI 1, 4, 6, UL PDCP RX on DRB 6 & 8, and QFI 4 release.
                Simulator::Schedule(MilliSeconds(3), [&]() {
                    for (const auto& [qfi, expectedDrb, teid, dlSn, ulSn] : kBearers)
                    {
                        (void)expectedDrb;
                        (void)teid;
                        (void)dlSn;
                        (void)ulSn;
                        Ptr<Packet> dlPkt = Create<Packet>(64);
                        NrQosFlowTag tag(targetRnti, qfi);
                        dlPkt->AddPacketTag(tag);
                        h.gnbRrc->SendData(dlPkt);
                    }
                });

                Simulator::Schedule(MilliSeconds(4), [&]() {
                    for (const auto& [qfi, expectedDrb, teid, dlSn, ulSn] : kBearers)
                    {
                        (void)teid;
                        (void)ulSn;
                        auto it = ueMgr->GetDrbMap().find(expectedDrb);
                        if (it != ueMgr->GetDrbMap().end() && it->second && it->second->m_pdcp)
                        {
                            const uint32_t txSn = it->second->m_pdcp->GetStatus().txSn;
                            Check(err,
                                  txSn == dlSn + 1u,
                                  "DL SendData(qfi=" + std::to_string(qfi) +
                                      ") must reach DRB " + std::to_string(expectedDrb) +
                                      " PDCP (expected txSn=" + std::to_string(dlSn + 1u) +
                                      ", got " + std::to_string(txSn) + ")");
                        }
                    }

                    // UL PDCP DATA PDUs on DRB 6 (QFI 4) and DRB 8 (QFI 6).
                    auto it6 = ueMgr->GetDrbMap().find(6);
                    if (it6 != ueMgr->GetDrbMap().end() && it6->second && it6->second->m_pdcp)
                    {
                        it6->second->m_pdcp->GetNrRlcSapUser()->ReceivePdcpPdu(
                            RrcDispBuildPdcpDataPdu(54, 48, 12));
                    }
                    auto it8 = ueMgr->GetDrbMap().find(8);
                    if (it8 != ueMgr->GetDrbMap().end() && it8->second && it8->second->m_pdcp)
                    {
                        it8->second->m_pdcp->GetNrRlcSapUser()->ReceivePdcpPdu(
                            RrcDispBuildPdcpDataPdu(76, 48, 12));
                    }
                });

                Simulator::Schedule(MilliSeconds(6), [&]() {
                    h.gnbRrc->DoSendReleaseQosFlow(kImsi, targetRnti, 4);
                });

                Simulator::Stop(MilliSeconds(10));
                Simulator::Run();

                Check(err,
                      h.macSpy.bsrByLc[{targetRnti, 3}] >= 1u &&
                          h.macSpy.bsrByLc[{targetRnti, 6}] >= 1u &&
                          h.macSpy.bsrByLc[{targetRnti, 8}] >= 1u,
                      "DL SendData must trigger MAC BSR on LCIDs 3, 6, and 8 (no DL blackhole)");
                Check(err,
                      h.macSpy.bsrByLc[{targetRnti, 5}] == 0u &&
                          h.macSpy.bsrByLc[{targetRnti, 7}] == 0u,
                      "No DL BSR may occur on unallocated LCIDs 5 or 7");

                const std::vector<std::pair<uint16_t, uint8_t>> expectedUl = {
                    {targetRnti, 4},
                    {targetRnti, 6},
                };
                Check(err,
                      h.ulForwarded == expectedUl,
                      "UL PDCP SDUs on DRB 6 and DRB 8 must be tagged with QFI 4 and QFI 6");

                Check(err,
                      ueMgr->GetDrbMap().size() == 2u &&
                          ueMgr->GetDrbMap().find(6) == ueMgr->GetDrbMap().end() &&
                          ueMgr->GetDrbMap().find(3) != ueMgr->GetDrbMap().end() &&
                          ueMgr->GetDrbMap().find(8) != ueMgr->GetDrbMap().end(),
                      "Post-HO DoSendReleaseQosFlow(qfi=4) must cleanly remove DRB 6 and keep "
                      "DRB 3 and DRB 8");
                Check(err,
                      !h.s1Spy.releasedQfis.empty() && h.s1Spy.releasedQfis.back() == 4u,
                      "Post-HO DoSendReleaseQosFlow(qfi=4) must send S1 release indication for "
                      "QFI 4");
            });
    }

    /**
     * @brief Sub-test 1B: Standalone target DoRecvHandoverRequest() with out-of-order QFIs
     *        {4, 1} must still map QFI 4 -> DRB 6 and QFI 1 -> DRB 3 with working DL delivery.
     */
    void VerifyStandaloneOutOfOrderHandoverQfis()
    {
        RunIsolatedSubtest(
            "[Sub-test 1B: Standalone HO out-of-order QFIs {4,1}] ",
            [](std::ostringstream& err) {
                HoDrbQfiGnbHarness h;
                h.Init();

                NrEpcX2SapUser::HandoverRequestParams req{};
                req.oldGnbUeX2apId = 21;
                req.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
                req.sourceCellId = 99;
                req.targetCellId = 1;
                req.mmeUeS1apId = 201;

                NrEpcX2Sap::ErabToBeSetupItem b4{};
                b4.erabId = 4;
                b4.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                b4.transportLayerAddress = Ipv4Address("10.0.0.1");
                b4.gtpTeid = 8104;
                req.bearers.push_back(b4);

                NrEpcX2Sap::ErabToBeSetupItem b1{};
                b1.erabId = 1;
                b1.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                b1.transportLayerAddress = Ipv4Address("10.0.0.1");
                b1.gtpTeid = 8101;
                req.bearers.push_back(b1);

                h.gnbRrc->GetEpcX2SapUser()->RecvHandoverRequest(req);
                const uint16_t rnti = h.x2Spy.lastNewGnbUeX2apId;
                Check(err,
                      rnti != 0 && h.gnbRrc->HasUeManager(rnti),
                      "Out-of-order HO request {QFI 4, QFI 1} must be admitted");
                if (rnti == 0 || !h.gnbRrc->HasUeManager(rnti))
                {
                    return;
                }

                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(rnti);
                const auto& drbMap = ueMgr->GetDrbMap();
                Check(err,
                      drbMap.size() == 2u && drbMap.count(3) == 1u && drbMap.count(6) == 1u &&
                          drbMap.count(5) == 0u,
                      "Out-of-order HO {QFI 4, QFI 1} must map strictly to DRB 3 and DRB 6");
                if (drbMap.count(6) == 1u && drbMap.at(6))
                {
                    Check(err,
                          drbMap.at(6)->m_qosFlowIdentity == 4u &&
                              drbMap.at(6)->m_drbIdentity == 6u &&
                              drbMap.at(6)->m_logicalChannelIdentity == 6u,
                          "Out-of-order QFI 4 bearer must have DRB 6 / LCID 6 / QFI 4");
                }

                NrEpcX2SapUser::SnStatusTransferParams sn{};
                sn.oldGnbUeX2apId = 21;
                sn.newGnbUeX2apId = rnti;
                sn.sourceCellId = 99;
                sn.targetCellId = 1;
                {
                    NrEpcX2Sap::ErabsSubjectToStatusTransferItem st4{};
                    st4.erabId = 4;
                    st4.dlPdcpSn = 14;
                    st4.ulPdcpSn = 24;
                    sn.erabsSubjectToStatusTransferList.push_back(st4);
                    NrEpcX2Sap::ErabsSubjectToStatusTransferItem st1{};
                    st1.erabId = 1;
                    st1.dlPdcpSn = 4;
                    st1.ulPdcpSn = 14;
                    sn.erabsSubjectToStatusTransferList.push_back(st1);
                }
                h.gnbRrc->GetEpcX2SapUser()->RecvSnStatusTransfer(sn);

                Simulator::Schedule(MilliSeconds(1), [&]() {
                    NrRrcSap::RrcConnectionReconfigurationCompleted comp{};
                    h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(
                        rnti,
                        comp);
                });
                Simulator::Schedule(MilliSeconds(2), [&]() {
                    NrEpcGnbS1SapUser::PathSwitchRequestAcknowledgeParameters ack{};
                    ack.rnti = rnti;
                    h.gnbRrc->GetS1SapUser()->PathSwitchRequestAcknowledge(ack);
                });
                Simulator::Schedule(MilliSeconds(3), [&]() {
                    for (uint8_t qfi : {static_cast<uint8_t>(4), static_cast<uint8_t>(1)})
                    {
                        Ptr<Packet> p = Create<Packet>(64);
                        NrQosFlowTag tag(rnti, qfi);
                        p->AddPacketTag(tag);
                        h.gnbRrc->SendData(p);
                    }
                });

                Simulator::Stop(MilliSeconds(6));
                Simulator::Run();

                Check(err,
                      drbMap.count(6) == 1u && drbMap.at(6)->m_pdcp &&
                          drbMap.at(6)->m_pdcp->GetStatus().txSn == 15u,
                      "Out-of-order HO DL SendData(qfi=4) must advance DRB 6 PDCP txSn to 15");
                Check(err,
                      drbMap.count(3) == 1u && drbMap.at(3)->m_pdcp &&
                          drbMap.at(3)->m_pdcp->GetStatus().txSn == 5u,
                      "Out-of-order HO DL SendData(qfi=1) must advance DRB 3 PDCP txSn to 5");
                Check(err,
                      h.macSpy.bsrByLc[{rnti, 6}] >= 1u && h.macSpy.bsrByLc[{rnti, 3}] >= 1u &&
                          h.macSpy.bsrByLc[{rnti, 5}] == 0u,
                      "Out-of-order HO DL SendData must trigger MAC BSR on LCIDs 3 and 6 only");
            });
    }

    /**
     * @brief Sub-test 1C: Standalone CHO cause (ConditionalHandover) with non-contiguous QFIs
     *        {1, 4} must allocate DRB 3 and DRB 6 and deliver post-CHO DL packets on QFI 4.
     */
    void VerifyStandaloneChoNonContiguousQfis()
    {
        RunIsolatedSubtest(
            "[Sub-test 1C: Standalone CHO cause non-contiguous QFIs {1,4}] ",
            [](std::ostringstream& err) {
                HoDrbQfiGnbHarness h;
                h.Init();

                NrEpcX2SapUser::HandoverRequestParams req{};
                req.oldGnbUeX2apId = 22;
                req.cause = NrEpcX2Sap::ConditionalHandover;
                req.sourceCellId = 99;
                req.targetCellId = 1;
                req.mmeUeS1apId = 202;
                for (uint8_t qfi : {static_cast<uint8_t>(1), static_cast<uint8_t>(4)})
                {
                    NrEpcX2Sap::ErabToBeSetupItem item{};
                    item.erabId = qfi;
                    item.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                    item.transportLayerAddress = Ipv4Address("10.0.0.1");
                    item.gtpTeid = 8200u + qfi;
                    req.bearers.push_back(item);
                }

                h.gnbRrc->GetEpcX2SapUser()->RecvHandoverRequest(req);
                const uint16_t choRnti = h.x2Spy.lastNewGnbUeX2apId;
                Check(err,
                      choRnti != 0 && h.gnbRrc->HasUeManager(choRnti),
                      "CHO preparation {QFI 1, QFI 4} must be admitted");
                if (choRnti == 0 || !h.gnbRrc->HasUeManager(choRnti))
                {
                    return;
                }

                Ptr<NrUeManager> choMgr = h.gnbRrc->GetUeManager(choRnti);
                const auto& drbMap = choMgr->GetDrbMap();
                Check(err,
                      drbMap.size() == 2u && drbMap.count(3) == 1u && drbMap.count(6) == 1u &&
                          drbMap.count(5) == 0u,
                      "CHO target must allocate DRB 3 (QFI 1) and DRB 6 (QFI 4)");

                NrEpcX2SapUser::SnStatusTransferParams sn{};
                sn.oldGnbUeX2apId = 22;
                sn.newGnbUeX2apId = choRnti;
                sn.sourceCellId = 99;
                sn.targetCellId = 1;
                {
                    NrEpcX2Sap::ErabsSubjectToStatusTransferItem st1{};
                    st1.erabId = 1;
                    st1.dlPdcpSn = 5;
                    st1.ulPdcpSn = 6;
                    sn.erabsSubjectToStatusTransferList.push_back(st1);
                    NrEpcX2Sap::ErabsSubjectToStatusTransferItem st4{};
                    st4.erabId = 4;
                    st4.dlPdcpSn = 15;
                    st4.ulPdcpSn = 16;
                    sn.erabsSubjectToStatusTransferList.push_back(st4);
                }
                h.gnbRrc->GetEpcX2SapUser()->RecvSnStatusTransfer(sn);

                Simulator::Schedule(MilliSeconds(1), [&]() {
                    NrRrcSap::RrcConnectionReconfigurationCompleted comp{};
                    h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(
                        choRnti,
                        comp);
                });
                Simulator::Schedule(MilliSeconds(2), [&]() {
                    NrEpcGnbS1SapUser::PathSwitchRequestAcknowledgeParameters ack{};
                    ack.rnti = choRnti;
                    h.gnbRrc->GetS1SapUser()->PathSwitchRequestAcknowledge(ack);
                    if (choMgr->GetState() == NrUeManager::CONNECTION_RECONFIGURATION)
                    {
                        NrRrcSap::RrcConnectionReconfigurationCompleted postPsComp{};
                        postPsComp.rrcTransactionIdentifier = 0;
                        h.gnbRrc->GetNrGnbRrcSapProvider()
                            ->RecvRrcConnectionReconfigurationCompleted(choRnti, postPsComp);
                    }
                });
                Simulator::Schedule(MilliSeconds(3), [&]() {
                    Ptr<Packet> p = Create<Packet>(64);
                    NrQosFlowTag tag(choRnti, 4);
                    p->AddPacketTag(tag);
                    h.gnbRrc->SendData(p);
                });

                Simulator::Stop(MilliSeconds(6));
                Simulator::Run();

                Check(err,
                      choMgr->GetState() == NrUeManager::CONNECTED_NORMALLY,
                      "CHO target must reach CONNECTED_NORMALLY after PathSwitchAck");
                Check(err,
                      drbMap.count(6) == 1u && drbMap.at(6)->m_pdcp &&
                          drbMap.at(6)->m_pdcp->GetStatus().txSn == 16u,
                      "CHO target DL SendData(qfi=4) must advance DRB 6 PDCP txSn to 16");
                Check(err,
                      h.macSpy.bsrByLc[{choRnti, 6}] >= 1u && h.macSpy.bsrByLc[{choRnti, 5}] == 0u,
                      "CHO target DL SendData(qfi=4) must produce MAC BSR on LCID 6 (zero on 5)");
            });
    }

    /**
     * @brief Sub-test 1D: Sequential qfi == 0 fallback after explicit non-contiguous {QFI 1, 4}
     *        allocation must preserve DRB 3 and DRB 6 without colliding or using reserved IDs.
     */
    void VerifyStandaloneZeroQfiFallbackAfterExplicitQfis()
    {
        RunIsolatedSubtest(
            "[Sub-test 1D: Sequential qfi=0 fallback after explicit {QFI 1,4}] ",
            [](std::ostringstream& err) {
                HoDrbQfiGnbHarness h;
                h.Init();

                const uint16_t fbRnti = h.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();

                Simulator::Schedule(MilliSeconds(1), [&]() {
                    NrRrcSap::RrcConnectionRequest creq{};
                    creq.ueIdentity = 203;
                    h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(fbRnti, creq);
                });
                Simulator::Schedule(MilliSeconds(2), [&]() {
                    NrRrcSap::RrcConnectionSetupCompleted sc{};
                    h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(fbRnti, sc);
                });
                Simulator::Schedule(MilliSeconds(3), [&]() {
                    for (uint8_t qfi : {static_cast<uint8_t>(1),
                                        static_cast<uint8_t>(4),
                                        static_cast<uint8_t>(0)})
                    {
                        NrEpcGnbS1SapUser::DataRadioBearerSetupRequestParameters drbReq{};
                        drbReq.rnti = fbRnti;
                        drbReq.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                        drbReq.qfi = qfi;
                        drbReq.gtpTeid = 8300u + qfi;
                        drbReq.transportLayerAddress = Ipv4Address("10.0.0.1");
                        h.gnbRrc->GetS1SapUser()->DataRadioBearerSetupRequest(drbReq);
                    }
                    NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ics{};
                    ics.rnti = fbRnti;
                    h.gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ics);
                });
                Simulator::Schedule(MilliSeconds(4), [&]() {
                    NrRrcSap::RrcConnectionReconfigurationCompleted rc{};
                    h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(
                        fbRnti,
                        rc);
                });

                Simulator::Stop(MilliSeconds(6));
                Simulator::Run();

                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(fbRnti);
                Check(err,
                      ueMgr->GetState() == NrUeManager::CONNECTED_NORMALLY,
                      "UE with {QFI 1, QFI 4, qfi=0} must reach CONNECTED_NORMALLY");
                const auto& drbMap = ueMgr->GetDrbMap();
                Check(err,
                      drbMap.size() == 3u && drbMap.count(3) == 1u && drbMap.count(6) == 1u,
                      "qfi=0 fallback after {QFI 1, QFI 4} must preserve DRB 3 and DRB 6 "
                      "without colliding");
                if (drbMap.count(3) == 1u && drbMap.count(6) == 1u)
                {
                    Check(err,
                          drbMap.at(3)->m_qosFlowIdentity == 1u &&
                              drbMap.at(6)->m_qosFlowIdentity == 4u,
                          "DRB 3 and DRB 6 must keep QFI 1 and QFI 4 after qfi=0 fallback");
                }
                for (const auto& [drbId, info] : drbMap)
                {
                    Check(err,
                          drbId != 0 && drbId != 1 && drbId != 2 && drbId != 4,
                          "qfi=0 fallback must not allocate reserved DRBID " +
                              std::to_string(drbId));
                    (void)info;
                }
            });
    }

    /**
     * @brief Sub-test 2: RLF reconnect calling ResetContextForFreshConnection() (from both
     *        CONNECTED_NORMALLY and HANDOVER_LEAVING) followed by S1 bearer setup for
     *        non-contiguous surviving QFIs {1, 4}.
     *
     * @param fromHandoverLeaving If true, put UE into HANDOVER_LEAVING before RLF reconnect.
     */
    void VerifyRlfReconnectResetContextNonContiguousQfis(bool fromHandoverLeaving)
    {
        const std::string tag =
            fromHandoverLeaving
                ? "[Sub-test 2B: ResetContextForFreshConnection from HANDOVER_LEAVING] "
                : "[Sub-test 2A: ResetContextForFreshConnection from CONNECTED_NORMALLY] ";

        RunIsolatedSubtest(tag, [fromHandoverLeaving](std::ostringstream& err) {
            HoDrbQfiGnbHarness h;
            h.Init();

            constexpr uint64_t kImsi = 301;
            const uint16_t rnti = h.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
            Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(rnti);

            // t = 1..4 ms: initial attach with contiguous QFI 1 (DRB 3), QFI 3 (DRB 5),
            // QFI 4 (DRB 6).
            Simulator::Schedule(MilliSeconds(1), [&]() {
                NrRrcSap::RrcConnectionRequest creq{};
                creq.ueIdentity = kImsi;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, creq);
            });
            Simulator::Schedule(MilliSeconds(2), [&]() {
                NrRrcSap::RrcConnectionSetupCompleted sc{};
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti, sc);
            });
            Simulator::Schedule(MilliSeconds(3), [&]() {
                for (uint8_t qfi :
                     {static_cast<uint8_t>(1), static_cast<uint8_t>(3), static_cast<uint8_t>(4)})
                {
                    NrEpcGnbS1SapUser::DataRadioBearerSetupRequestParameters drbReq{};
                    drbReq.rnti = rnti;
                    drbReq.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                    drbReq.qfi = qfi;
                    drbReq.gtpTeid = 9000u + qfi;
                    drbReq.transportLayerAddress = Ipv4Address("10.0.0.1");
                    h.gnbRrc->GetS1SapUser()->DataRadioBearerSetupRequest(drbReq);
                }
                NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ics{};
                ics.rnti = rnti;
                h.gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ics);
            });
            Simulator::Schedule(MilliSeconds(4), [&]() {
                NrRrcSap::RrcConnectionReconfigurationCompleted rc{};
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(rnti,
                                                                                              rc);
            });

            // t = 5 ms: verify initial DRBs {3, 5, 6}, release QFI 3, and optionally enter
            // HANDOVER_LEAVING.
            Simulator::Schedule(MilliSeconds(5), [&]() {
                Check(err,
                      ueMgr->GetState() == NrUeManager::CONNECTED_NORMALLY &&
                          ueMgr->GetDrbMap().size() == 3u,
                      "Precondition: UE must start CONNECTED_NORMALLY with DRBs {3, 5, 6}");

                h.gnbRrc->DoSendReleaseQosFlow(kImsi, rnti, 3);
                Check(err,
                      ueMgr->GetDrbMap().size() == 2u && ueMgr->GetDrbMap().count(3) == 1u &&
                          ueMgr->GetDrbMap().count(6) == 1u,
                      "Precondition: after QFI 3 release, active DRBs must be {3, 6}");

                if (fromHandoverLeaving)
                {
                    h.rrcUserSpy.decodeHoCmdReply = NrRrcSap::RrcConnectionReconfiguration{};
                    h.rrcUserSpy.decodeHoCmdReply.haveMobilityControlInfo = true;
                    h.rrcUserSpy.decodeHoCmdReply.mobilityControlInfo.targetPhysCellId = 2;
                    h.gnbRrc->SendHandoverRequest(rnti, 2);

                    NrEpcX2SapUser::HandoverRequestAckParams ack{};
                    ack.oldGnbUeX2apId = rnti;
                    ack.newGnbUeX2apId = 55;
                    ack.sourceCellId = 1;
                    ack.targetCellId = 2;
                    ack.admittedBearers.push_back({1});
                    ack.admittedBearers.push_back({4});
                    ack.rrcContext = Create<Packet>(10);
                    h.gnbRrc->GetEpcX2SapUser()->RecvHandoverRequestAck(ack);
                    Check(err,
                          ueMgr->GetState() == NrUeManager::HANDOVER_LEAVING,
                          "Precondition: UE must enter HANDOVER_LEAVING before RLF reconnect");
                }
            });

            // t = 6 ms: fresh RRC Connection Request invokes ResetContextForFreshConnection(),
            // clearing m_drbMap and resetting m_lastAllocatedDrbid = 2.
            Simulator::Schedule(MilliSeconds(6), [&]() {
                NrRrcSap::RrcConnectionRequest creq{};
                creq.ueIdentity = kImsi;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, creq);
            });

            // t = 7 ms: verify reset cleared m_drbMap and complete RRC Connection Setup.
            Simulator::Schedule(MilliSeconds(7), [&]() {
                Check(err,
                      ueMgr->GetState() == NrUeManager::CONNECTION_SETUP &&
                          ueMgr->GetDrbMap().empty(),
                      "ResetContextForFreshConnection must clear m_drbMap and enter "
                      "CONNECTION_SETUP");
                NrRrcSap::RrcConnectionSetupCompleted sc{};
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti, sc);
            });

            // t = 8 ms: S1-AP re-establishes surviving non-contiguous flows {QFI 1, QFI 4}.
            Simulator::Schedule(MilliSeconds(8), [&]() {
                Check(err,
                      ueMgr->GetState() == NrUeManager::ATTACH_REQUEST,
                      "UE must enter ATTACH_REQUEST after RRC Connection Setup Completed");
                for (uint8_t qfi : {static_cast<uint8_t>(1), static_cast<uint8_t>(4)})
                {
                    NrEpcGnbS1SapUser::DataRadioBearerSetupRequestParameters drbReq{};
                    drbReq.rnti = rnti;
                    drbReq.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                    drbReq.qfi = qfi;
                    drbReq.gtpTeid = 9100u + qfi;
                    drbReq.transportLayerAddress = Ipv4Address("10.0.0.1");
                    h.gnbRrc->GetS1SapUser()->DataRadioBearerSetupRequest(drbReq);
                }
                NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ics{};
                ics.rnti = rnti;
                h.gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ics);
            });

            // t = 9 ms: complete RRC Reconfiguration back to CONNECTED_NORMALLY.
            Simulator::Schedule(MilliSeconds(9), [&]() {
                NrRrcSap::RrcConnectionReconfigurationCompleted rc{};
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(rnti,
                                                                                              rc);
            });

            // t = 10 ms: verify post-reset DRB map and exercise DL & UL data on QFI 4 / DRB 6.
            Simulator::Schedule(MilliSeconds(10), [&]() {
                Check(err,
                      ueMgr->GetState() == NrUeManager::CONNECTED_NORMALLY,
                      "Reconnected UE must reach CONNECTED_NORMALLY");
                const auto& drbMap = ueMgr->GetDrbMap();
                Check(err,
                      drbMap.size() == 2u && drbMap.count(3) == 1u && drbMap.count(6) == 1u &&
                          drbMap.count(5) == 0u,
                      "Post-reset m_drbMap must contain DRB 3 (QFI 1) and DRB 6 (QFI 4), never "
                      "DRB 5");
                if (drbMap.count(6) == 1u && drbMap.at(6))
                {
                    Check(err,
                          drbMap.at(6)->m_drbIdentity == 6u &&
                              drbMap.at(6)->m_logicalChannelIdentity == 6u &&
                              drbMap.at(6)->m_qosFlowIdentity == 4u,
                          "Post-reset DRB 6 must have drbIdentity=6, lcid=6, qfi=4");
                }

                Ptr<Packet> dlPkt = Create<Packet>(64);
                NrQosFlowTag tag(rnti, 4);
                dlPkt->AddPacketTag(tag);
                h.gnbRrc->SendData(dlPkt);

                auto it6 = drbMap.find(6);
                if (it6 != drbMap.end() && it6->second && it6->second->m_pdcp)
                {
                    it6->second->m_pdcp->GetNrRlcSapUser()->ReceivePdcpPdu(
                        RrcDispBuildPdcpDataPdu(0, 48, 12));
                }
            });

            Simulator::Stop(MilliSeconds(12));
            Simulator::Run();

            const auto& drbMap = ueMgr->GetDrbMap();
            if (drbMap.count(6) == 1u && drbMap.at(6) && drbMap.at(6)->m_pdcp)
            {
                Check(err,
                      drbMap.at(6)->m_pdcp->GetStatus().txSn == 1u,
                      "Post-reset DL SendData(qfi=4) must advance DRB 6 PDCP txSn to 1");
            }
            Check(err,
                  h.macSpy.bsrByLc[{rnti, 6}] >= 1u && h.macSpy.bsrByLc[{rnti, 5}] == 0u,
                  "Post-reset DL SendData(qfi=4) must trigger MAC BSR on LCID 6 (zero on LCID 5)");
            const std::vector<std::pair<uint16_t, uint8_t>> expectedUl = {{rnti, 4}};
            Check(err,
                  h.ulForwarded == expectedUl,
                  "Post-reset UL PDCP SDU on DRB 6 must be tagged with QFI 4");
        });
    }

    /**
     * @brief Sub-test 3: Full E2E reactive X2 handover after activating QFI 1 (default), QFI 3,
     *        QFI 4 and releasing QFI 3, verifying target/UE DRB maps and post-HO DL/UL UDP
     *        delivery on both QFI 1 and QFI 4 (Ideal and Real RRC).
     *
     * @param useIdealRrc True for Ideal RRC, false for Real RRC.
     */
    void VerifyE2eReactiveHandoverAfterMiddleFlowRelease(bool useIdealRrc)
    {
        const std::string tag = useIdealRrc
                                    ? "[Sub-test 3A: E2E Reactive X2 HO after QFI 3 release (Ideal "
                                      "RRC)] "
                                    : "[Sub-test 3B: E2E Reactive X2 HO after QFI 3 release (Real "
                                      "RRC)] ";

        RunIsolatedSubtest(tag, [useIdealRrc](std::ostringstream& err) {
            NtnChoSimCleanupGuard cleanup;

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                Seconds(2.0),
                52,
                50,
                40,
                useIdealRrc);

            const uint16_t cell1 = s.cellIds[1];
            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();

            // RemoteHost wired to PGW for end-to-end DL and UL IPv4 UDP traffic.
            NodeContainer remoteHostContainer;
            remoteHostContainer.Create(1);
            Ptr<Node> remoteHost = remoteHostContainer.Get(0);
            InternetStackHelper internet;
            internet.Install(remoteHostContainer);

            PointToPointHelper p2ph;
            p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
            p2ph.SetDeviceAttribute("Mtu", UintegerValue(2500));
            p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
            NetDeviceContainer internetDevs = p2ph.Install(s.epcHelper->GetPgwNode(), remoteHost);
            Ipv4AddressHelper ipv4h;
            ipv4h.SetBase("1.0.0.0", "255.0.0.0");
            Ipv4InterfaceContainer internetIfaces = ipv4h.Assign(internetDevs);
            Ipv4Address remoteHostAddr = internetIfaces.GetAddress(1);
            Ipv4Address ueAddr = s.ueNodes.Get(0)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();

            Ipv4StaticRoutingHelper routingHelper;
            routingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>())
                ->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
            routingHelper.GetStaticRouting(s.ueNodes.Get(0)->GetObject<Ipv4>())
                ->SetDefaultRoute(s.epcHelper->GetUeDefaultGatewayAddress(), 1);

            // Activate dedicated QFI 3 (DRB 5) and QFI 4 (DRB 6) alongside default QFI 1 (DRB 3).
            constexpr uint16_t kQfi1DlPort = 9101;
            constexpr uint16_t kQfi1UlPort = 9102;
            constexpr uint16_t kQfi3DlPort = 9201;
            constexpr uint16_t kQfi3UlPort = 9202;
            constexpr uint16_t kQfi4DlPort = 9301;
            constexpr uint16_t kQfi4UlPort = 9302;

            const uint8_t qfi3 = s.nrHelper->ActivateDedicatedQosFlow(
                s.ueDevs.Get(0),
                NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_OPERATOR),
                MakeDedicatedPortRule(kQfi3DlPort, kQfi3UlPort, 10));
            const uint8_t qfi4 = s.nrHelper->ActivateDedicatedQosFlow(
                s.ueDevs.Get(0),
                NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_PREMIUM),
                MakeDedicatedPortRule(kQfi4DlPort, kQfi4UlPort, 5));
            Check(err, qfi3 == 3u, "First dedicated flow must receive QFI 3");
            Check(err, qfi4 == 4u, "Second dedicated flow must receive QFI 4");

            // Install post-HO DL and UL UDP flows on QFI 1 and QFI 4 (starting strictly after HO
            // completion so X2-U forwarding is not exercised).
            auto installUdpPair = [&](Ptr<Node> txNode,
                                      Ptr<Node> rxNode,
                                      Ipv4Address dstAddr,
                                      uint16_t port) -> Ptr<PacketSink> {
                PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                            InetSocketAddress(Ipv4Address::GetAny(), port));
                ApplicationContainer sinkApps = sinkHelper.Install(rxNode);
                sinkApps.Start(MilliSeconds(500));
                sinkApps.Stop(MilliSeconds(950));

                UdpClientHelper client(dstAddr, port);
                client.SetAttribute("MaxPackets", UintegerValue(20));
                client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
                client.SetAttribute("PacketSize", UintegerValue(160));
                ApplicationContainer clientApps = client.Install(txNode);
                clientApps.Start(MilliSeconds(560));
                clientApps.Stop(MilliSeconds(860));

                return DynamicCast<PacketSink>(sinkApps.Get(0));
            };

            Ptr<PacketSink> qfi1DlSink =
                installUdpPair(remoteHost, s.ueNodes.Get(0), ueAddr, kQfi1DlPort);
            Ptr<PacketSink> qfi1UlSink =
                installUdpPair(s.ueNodes.Get(0), remoteHost, remoteHostAddr, kQfi1UlPort);
            Ptr<PacketSink> qfi4DlSink =
                installUdpPair(remoteHost, s.ueNodes.Get(0), ueAddr, kQfi4DlPort);
            Ptr<PacketSink> qfi4UlSink =
                installUdpPair(s.ueNodes.Get(0), remoteHost, remoteHostAddr, kQfi4UlPort);

            uint32_t hoEndOkCount = 0;
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(+[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                                  &hoEndOkCount));

            std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> sat0DrbsBeforeRel;
            std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> sat0DrbsAfterRel;
            std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> ueDrbsAfterRel;

            // t = 220 ms: verify all 3 DRBs {3, 5, 6} are active, then release middle flow QFI 3.
            Simulator::Schedule(MilliSeconds(220), [&]() {
                const uint16_t srcRnti = ueRrc->GetRnti();
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    sat0DrbsBeforeRel = SnapshotDrbMap(sat0Rrc->GetUeManager(srcRnti));
                }
                s.nrHelper->DeActivateDedicatedQosFlow(s.ueDevs.Get(0), s.gnbDevs.Get(0), 3);
            });

            // t = 280 ms: confirm DRB 5 (QFI 3) is gone on both Sat 0 and UE, leaving {3, 6}.
            Simulator::Schedule(MilliSeconds(280), [&]() {
                const uint16_t srcRnti = ueRrc->GetRnti();
                if (srcRnti != 0 && sat0Rrc->HasUeManager(srcRnti))
                {
                    sat0DrbsAfterRel = SnapshotDrbMap(sat0Rrc->GetUeManager(srcRnti));
                }
                ueDrbsAfterRel = SnapshotDrbMap(ueRrc);
            });

            // t = 320 ms: reactive X2 handover from Sat 0 to Sat 1 with surviving QFIs {1, 4}.
            s.nrHelper->HandoverRequest(MilliSeconds(320),
                                        s.ueDevs.Get(0),
                                        s.gnbDevs.Get(0),
                                        s.gnbDevs.Get(1));

            Simulator::Stop(MilliSeconds(950));
            Simulator::Run();

            const std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> expectedThree = {
                {3, {1, 3, 3}},
                {5, {3, 5, 5}},
                {6, {4, 6, 6}},
            };
            const std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> expectedTwo = {
                {3, {1, 3, 3}},
                {6, {4, 6, 6}},
            };

            Check(err,
                  sat0DrbsBeforeRel == expectedThree,
                  "Precondition: Sat 0 must hold DRBs {3, 5, 6} before QFI 3 release");
            Check(err,
                  sat0DrbsAfterRel == expectedTwo,
                  "Precondition: Sat 0 must hold exact DRBs {3, 6} after QFI 3 release");
            Check(err,
                  ueDrbsAfterRel == expectedTwo,
                  "Precondition: UE must hold exact DRBs {3, 6} after QFI 3 release");

            Check(err, hoEndOkCount == 1u, "Reactive X2 handover must complete once");
            Check(err,
                  ueRrc->GetCellId() == cell1 && ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY,
                  "UE must be CONNECTED_NORMALLY on target Sat 1 after handover");

            const uint16_t tgtRnti = ueRrc->GetRnti();
            Check(err,
                  tgtRnti != 0 && sat1Rrc->HasUeManager(tgtRnti),
                  "Target Sat 1 must hold active NrUeManager for handed-over UE");
            if (tgtRnti != 0 && sat1Rrc->HasUeManager(tgtRnti))
            {
                Ptr<NrUeManager> tgtMgr = sat1Rrc->GetUeManager(tgtRnti);
                Check(err,
                      tgtMgr->GetState() == NrUeManager::CONNECTED_NORMALLY,
                      "Target Sat 1 NrUeManager must be CONNECTED_NORMALLY");
                Check(err,
                      SnapshotDrbMap(tgtMgr) == expectedTwo,
                      "Target Sat 1 DataRadioBearerMap must preserve DRB 3 (QFI 1) and DRB 6 "
                      "(QFI 4) without DRB 5");
                auto drb6It = tgtMgr->GetDrbMap().find(6);
                Check(err,
                      drb6It != tgtMgr->GetDrbMap().end() && drb6It->second &&
                          drb6It->second->m_pdcp && drb6It->second->m_pdcp->GetStatus().txSn > 0u &&
                          drb6It->second->m_pdcp->GetStatus().rxSn > 0u,
                      "Target Sat 1 DRB 6 PDCP must carry both DL (txSn > 0) and UL (rxSn > 0) "
                      "QFI 4 traffic after handover");
            }
            Check(err,
                  SnapshotDrbMap(ueRrc) == expectedTwo,
                  "UE DataRadioBearerMap must preserve DRB 3 (QFI 1) and DRB 6 (QFI 4) after "
                  "handover");

            Check(err,
                  qfi4DlSink->GetTotalRx() > 0u,
                  "Post-HO DL UDP traffic on QFI 4 must be received by UE (zero DL blackhole)");
            Check(err,
                  qfi4UlSink->GetTotalRx() > 0u,
                  "Post-HO UL UDP traffic on QFI 4 must be received by RemoteHost");
            Check(err,
                  qfi1DlSink->GetTotalRx() > 0u,
                  "Post-HO DL UDP traffic on default QFI 1 must be received by UE");
            Check(err,
                  qfi1UlSink->GetTotalRx() > 0u,
                  "Post-HO UL UDP traffic on default QFI 1 must be received by RemoteHost");
        });
    }

    /**
     * @brief Sub-test 4: Full E2E UE-autonomous CondEventT1 CHO after activating QFI 1, 3, 4 and
     *        releasing QFI 3, verifying target pre-preparation of DRB 3 and DRB 6, autonomous
     *        CHO execution with severed source RRC DL, and post-CHO DL/UL UDP delivery on QFI 4
     *        (Ideal and Real RRC).
     *
     * @param useIdealRrc True for Ideal RRC, false for Real RRC.
     */
    void VerifyE2eChoAfterMiddleFlowRelease(bool useIdealRrc)
    {
        const std::string tag =
            useIdealRrc ? "[Sub-test 4A: E2E CondEventT1 CHO after QFI 3 release (Ideal RRC)] "
                        : "[Sub-test 4B: E2E CondEventT1 CHO after QFI 3 release (Real RRC)] ";

        RunIsolatedSubtest(tag, [useIdealRrc](std::ostringstream& err) {
            SpyGnbRrcSapUser spy;
            NtnChoSimCleanupGuard cleanup(&spy);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -10.0, 600000.0), Vector(0.0, 0.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                false,
                Seconds(2.0),
                52,
                50,
                40,
                useIdealRrc);

            const uint16_t cell0 = s.cellIds[0];
            const uint16_t cell1 = s.cellIds[1];
            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            spy.Attach(sat0Rrc);

            // RemoteHost wired to PGW for post-CHO DL and UL UDP traffic.
            NodeContainer remoteHostContainer;
            remoteHostContainer.Create(1);
            Ptr<Node> remoteHost = remoteHostContainer.Get(0);
            InternetStackHelper internet;
            internet.Install(remoteHostContainer);

            PointToPointHelper p2ph;
            p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
            p2ph.SetDeviceAttribute("Mtu", UintegerValue(2500));
            p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
            NetDeviceContainer internetDevs = p2ph.Install(s.epcHelper->GetPgwNode(), remoteHost);
            Ipv4AddressHelper ipv4h;
            ipv4h.SetBase("1.0.0.0", "255.0.0.0");
            Ipv4InterfaceContainer internetIfaces = ipv4h.Assign(internetDevs);
            Ipv4Address remoteHostAddr = internetIfaces.GetAddress(1);
            Ipv4Address ueAddr = s.ueNodes.Get(0)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();

            Ipv4StaticRoutingHelper routingHelper;
            routingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>())
                ->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
            routingHelper.GetStaticRouting(s.ueNodes.Get(0)->GetObject<Ipv4>())
                ->SetDefaultRoute(s.epcHelper->GetUeDefaultGatewayAddress(), 1);

            constexpr uint16_t kQfi1DlPort = 9401;
            constexpr uint16_t kQfi1UlPort = 9402;
            constexpr uint16_t kQfi3DlPort = 9501;
            constexpr uint16_t kQfi3UlPort = 9502;
            constexpr uint16_t kQfi4DlPort = 9601;
            constexpr uint16_t kQfi4UlPort = 9602;

            const uint8_t qfi3 = s.nrHelper->ActivateDedicatedQosFlow(
                s.ueDevs.Get(0),
                NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_OPERATOR),
                MakeDedicatedPortRule(kQfi3DlPort, kQfi3UlPort, 10));
            const uint8_t qfi4 = s.nrHelper->ActivateDedicatedQosFlow(
                s.ueDevs.Get(0),
                NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_PREMIUM),
                MakeDedicatedPortRule(kQfi4DlPort, kQfi4UlPort, 5));
            Check(err, qfi3 == 3u && qfi4 == 4u, "Dedicated flows must receive QFI 3 and QFI 4");

            auto installUdpPair = [&](Ptr<Node> txNode,
                                      Ptr<Node> rxNode,
                                      Ipv4Address dstAddr,
                                      uint16_t port) -> Ptr<PacketSink> {
                PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                            InetSocketAddress(Ipv4Address::GetAny(), port));
                ApplicationContainer sinkApps = sinkHelper.Install(rxNode);
                sinkApps.Start(MilliSeconds(620));
                sinkApps.Stop(MilliSeconds(980));

                UdpClientHelper client(dstAddr, port);
                client.SetAttribute("MaxPackets", UintegerValue(20));
                client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
                client.SetAttribute("PacketSize", UintegerValue(160));
                ApplicationContainer clientApps = client.Install(txNode);
                clientApps.Start(MilliSeconds(650));
                clientApps.Stop(MilliSeconds(910));

                return DynamicCast<PacketSink>(sinkApps.Get(0));
            };

            Ptr<PacketSink> qfi1DlSink =
                installUdpPair(remoteHost, s.ueNodes.Get(0), ueAddr, kQfi1DlPort);
            Ptr<PacketSink> qfi1UlSink =
                installUdpPair(s.ueNodes.Get(0), remoteHost, remoteHostAddr, kQfi1UlPort);
            Ptr<PacketSink> qfi4DlSink =
                installUdpPair(remoteHost, s.ueNodes.Get(0), ueAddr, kQfi4DlPort);
            Ptr<PacketSink> qfi4UlSink =
                installUdpPair(s.ueNodes.Get(0), remoteHost, remoteHostAddr, kQfi4UlPort);

            uint32_t hoEndOkCount = 0;
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(+[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                                  &hoEndOkCount));

            std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> sat1DrbsAtPrep;

            // t = 220 ms: release middle flow QFI 3 while UE is CONNECTED_NORMALLY on Sat 0.
            Simulator::Schedule(MilliSeconds(220), [&]() {
                s.nrHelper->DeActivateDedicatedQosFlow(s.ueDevs.Get(0), s.gnbDevs.Get(0), 3);
            });

            // t = 280 ms: register CHO cells and prepare Sat 1 with surviving non-contiguous
            // flows {QFI 1, QFI 4}. tServiceStop=650ms, T1LeadTime=200ms -> t1Threshold=450ms.
            Simulator::Schedule(MilliSeconds(280), [&]() {
                s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
                s.srcChoAlg->SetAttribute("T1Duration", TimeValue(MilliSeconds(150)));

                NrNtnChoAlgorithm::CellNtnContext servCtx;
                servCtx.cellId = cell0;
                servCtx.satMob = s.satMobs[0];
                servCtx.referenceLocationEcef = GeoToEcef(0.0, -10.0, 0.0);
                servCtx.tServiceStop = MilliSeconds(650);
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neighCtx;
                neighCtx.cellId = cell1;
                neighCtx.satMob = s.satMobs[1];
                neighCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
                neighCtx.tServiceStop = Seconds(5.0);
                s.srcChoAlg->RegisterNeighborCell(neighCtx);

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 400 ms (before t1Threshold = 450 ms): inspect Sat 1 pre-prepared DRB map and
            // sever source Uu RRC Reconfiguration DL so execution must be UE-autonomous CHO.
            Simulator::Schedule(MilliSeconds(400), [&]() {
                if (!sat1Rrc->GetUeMap().empty())
                {
                    sat1DrbsAtPrep = SnapshotDrbMap(sat1Rrc->GetUeMap().begin()->second);
                }
                spy.dropAllReconfigs = true;
            });

            Simulator::Stop(MilliSeconds(980));
            Simulator::Run();

            const std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> expectedTwo = {
                {3, {1, 3, 3}},
                {6, {4, 6, 6}},
            };

            Check(err,
                  sat1DrbsAtPrep == expectedTwo,
                  "CHO target Sat 1 must pre-prepare exact DRBs {3 (QFI 1), 6 (QFI 4)} without "
                  "DRB 5");
            Check(err,
                  spy.reactiveHoCmdCount == 0u,
                  "Source gNB must not send a reactive HO command during CondEventT1 CHO");
            Check(err, hoEndOkCount == 1u, "UE-autonomous CondEventT1 CHO must complete once");
            Check(err,
                  ueRrc->GetCellId() == cell1 && ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY,
                  "UE must reach CONNECTED_NORMALLY on target Sat 1 after CHO");

            const uint16_t tgtRnti = ueRrc->GetRnti();
            Check(err,
                  tgtRnti != 0 && sat1Rrc->HasUeManager(tgtRnti),
                  "Target Sat 1 must hold active NrUeManager after CHO");
            if (tgtRnti != 0 && sat1Rrc->HasUeManager(tgtRnti))
            {
                Ptr<NrUeManager> tgtMgr = sat1Rrc->GetUeManager(tgtRnti);
                Check(err,
                      SnapshotDrbMap(tgtMgr) == expectedTwo,
                      "Post-CHO target Sat 1 DataRadioBearerMap must preserve DRB 3 and DRB 6");
                auto drb6It = tgtMgr->GetDrbMap().find(6);
                Check(err,
                      drb6It != tgtMgr->GetDrbMap().end() && drb6It->second &&
                          drb6It->second->m_pdcp && drb6It->second->m_pdcp->GetStatus().txSn > 0u &&
                          drb6It->second->m_pdcp->GetStatus().rxSn > 0u,
                      "Post-CHO target Sat 1 DRB 6 PDCP must carry both DL and UL QFI 4 traffic");
            }
            Check(err,
                  SnapshotDrbMap(ueRrc) == expectedTwo,
                  "Post-CHO UE DataRadioBearerMap must preserve DRB 3 (QFI 1) and DRB 6 (QFI 4)");

            Check(err,
                  qfi4DlSink->GetTotalRx() > 0u,
                  "Post-CHO DL UDP traffic on QFI 4 must be received by UE (zero DL blackhole)");
            Check(err,
                  qfi4UlSink->GetTotalRx() > 0u,
                  "Post-CHO UL UDP traffic on QFI 4 must be received by RemoteHost");
            Check(err,
                  qfi1DlSink->GetTotalRx() > 0u,
                  "Post-CHO DL UDP traffic on default QFI 1 must be received by UE");
            Check(err,
                  qfi1UlSink->GetTotalRx() > 0u,
                  "Post-CHO UL UDP traffic on default QFI 1 must be received by RemoteHost");
        });
    }

    void DoRun() override
    {
        VerifyStandaloneNonContiguousHandover();
        VerifyStandaloneOutOfOrderHandoverQfis();
        VerifyStandaloneChoNonContiguousQfis();
        VerifyStandaloneZeroQfiFallbackAfterExplicitQfis();
        VerifyRlfReconnectResetContextNonContiguousQfis(false);
        VerifyRlfReconnectResetContextNonContiguousQfis(true);
        VerifyE2eReactiveHandoverAfterMiddleFlowRelease(true);
        VerifyE2eReactiveHandoverAfterMiddleFlowRelease(false);
        VerifyE2eChoAfterMiddleFlowRelease(true);
        VerifyE2eChoAfterMiddleFlowRelease(false);
    }
};

// -----------------------------------------------------------------------------
// Case 19: CHO Cancellation When All Prepared Candidates Become Restricted/Empty
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.331 Sec. 5.3.5.13.3 and TS 38.423 Sec. 8.2.4 CHO cancellation when
 *        the allowed CHO candidate list becomes empty after prior preparation:
 *        (A) NrNtnChoAlgorithm::PrepareUe() must still invoke PrepareConditionalHandover(rnti, {})
 *            when all candidates become O-RAN restricted or invalid (empty BuildCandidateConfigs),
 *            via both EvaluateAllUes() and ReportUeMeas();
 *        (B) Restricting all previously prepared multi-candidate targets via
 *            SetOranCellSwitchRestrictionList() (Ideal RRC and Real RRC) must send X2 HANDOVER
 *            CANCEL to every previously prepared target, deliver RRC condReconfigToRemoveList
 *            removing all previously armed condReconfigIds, prevent unauthorized autonomous CHO
 *            execution, reclaim target NC-RACH preambles (NumberOfRaPreambles=63), be idempotent
 *            on repeated refresh, and allow clean re-preparation once restriction is lifted;
 *        (C) Invalidating serving cell CondEventT1 timing (tServiceStop=0) after preparation must
 *            cancel target preparation and remove the armed T1 entry before t1Threshold;
 *        (D) Calling NrUeManager::PrepareConditionalHandover({}) directly must reach the X2
 *            HANDOVER CANCEL and RRC condReconfigToRemoveList cleanup loop and reclaim target
 *            NC-RACH preambles;
 *        (E) Cancelling an in-flight (unacknowledged) CHO preparation must suppress RRC delivery
 *            and cancel any late target X2 ACK, and requesting empty-list CHO cancellation while
 *            NrUeManager is in CONNECTION_RECONFIGURATION (Real RRC) must execute the deferred
 *            cancellation once CONNECTED_NORMALLY is re-entered.
 */
class NrNtnChoEmptyOrRestrictedCancelTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoEmptyOrRestrictedCancelTestCase()
        : TestCase("CHO cancellation sends X2 HANDOVER CANCEL and RRC condReconfigToRemoveList "
                   "when all prepared candidates become restricted or empty")
    {
    }

  private:
    /**
     * @brief Captured conditionalReconfiguration RRC reconfiguration record.
     */
    struct CondReconfigRecord
    {
        uint16_t rnti{0};                ///< Target UE C-RNTI
        bool haveMobilityControlInfo{false}; ///< True if reactive HO command
        std::vector<uint8_t> removeIds;  ///< condReconfigToRemoveList contents
        std::vector<uint8_t> addModIds;  ///< condReconfigToAddModList IDs
    };

    /**
     * @brief Minimal NrHandoverManagementSapUser mock for unit-testing NrNtnChoAlgorithm.
     */
    class MockChoHandoverManagementSapUser : public NrHandoverManagementSapUser
    {
      public:
        std::vector<uint8_t> AddUeMeasReportConfigForHandover(
            NrRrcSap::ReportConfigEutra /*reportConfig*/) override
        {
            return {1};
        }

        void TriggerHandover(uint16_t /*rnti*/, uint16_t /*targetCellId*/) override
        {
            ++reactiveTriggerCount;
        }

        bool IsHandoverRestricted(uint16_t /*rnti*/, uint16_t targetCellId) override
        {
            return restrictedCells.contains(targetCellId);
        }

        std::vector<uint16_t> GetConnectedUeRntis() const override
        {
            return connectedRntis;
        }

        void PrepareConditionalHandover(
            uint16_t rnti,
            const std::vector<ChoCandidateConfig>& candidates) override
        {
            std::vector<uint16_t> targetCells;
            targetCells.reserve(candidates.size());
            for (const auto& cand : candidates)
            {
                targetCells.push_back(cand.targetCellId);
            }
            prepareCalls.emplace_back(rnti, std::move(targetCells));
        }

        std::vector<uint16_t> connectedRntis; ///< Connected UE RNTIs returned to algorithm
        std::set<uint16_t> restrictedCells;   ///< Target cell IDs marked handover-restricted
        std::vector<std::pair<uint16_t, std::vector<uint16_t>>>
            prepareCalls;                     ///< Recorded (rnti, targetCellIds) calls
        uint32_t reactiveTriggerCount{0};     ///< Count of reactive TriggerHandover calls
    };

    /**
     * @brief Forwarding NrGnbRrcSapUser spy capturing CHO addMod/remove reconfiguration messages.
     */
    class SpyChoRrcSapUser : public NrGnbRrcSapUser
    {
      public:
        /**
         * @brief Interpose this spy on @p gnbRrc.
         *
         * @param gnbRrc Source gNB RRC instance to observe.
         */
        void Attach(Ptr<NrGnbRrc> gnbRrc)
        {
            Detach();
            if (gnbRrc)
            {
                m_gnbRrc = gnbRrc;
                m_inner = gnbRrc->GetNrGnbRrcSapUser();
                gnbRrc->SetNrGnbRrcSapUser(this);
            }
        }

        /**
         * @brief Restore the original NrGnbRrcSapUser prior to Simulator::Destroy().
         */
        void Detach()
        {
            if (m_gnbRrc && m_inner)
            {
                m_gnbRrc->SetNrGnbRrcSapUser(m_inner);
            }
            m_gnbRrc = nullptr;
            m_inner = nullptr;
        }

        void SetupUe(uint16_t rnti, SetupUeParameters params) override
        {
            m_inner->SetupUe(rnti, params);
        }

        void RemoveUe(uint16_t rnti) override
        {
            m_inner->RemoveUe(rnti);
        }

        void SendSystemInformation(uint16_t cellId, SystemInformation msg) override
        {
            m_inner->SendSystemInformation(cellId, msg);
        }

        void SendRrcConnectionSetup(uint16_t rnti, RrcConnectionSetup msg) override
        {
            m_inner->SendRrcConnectionSetup(rnti, msg);
        }

        void SendRrcConnectionReconfiguration(uint16_t rnti,
                                              RrcConnectionReconfiguration msg) override
        {
            ++reconfigCountByRnti[rnti];
            if (msg.haveConditionalReconfiguration)
            {
                CondReconfigRecord rec{};
                rec.rnti = rnti;
                rec.haveMobilityControlInfo = msg.haveMobilityControlInfo;
                rec.removeIds.assign(
                    msg.conditionalReconfiguration.condReconfigToRemoveList.begin(),
                    msg.conditionalReconfiguration.condReconfigToRemoveList.end());
                for (const auto& item : msg.conditionalReconfiguration.condReconfigToAddModList)
                {
                    rec.addModIds.push_back(item.condReconfigId);
                }
                condReconfigRecords.push_back(std::move(rec));
            }
            if (onReconfig)
            {
                onReconfig(rnti, msg);
            }
            m_inner->SendRrcConnectionReconfiguration(rnti, msg);
        }

        void SendRrcConnectionReestablishment(uint16_t rnti,
                                              RrcConnectionReestablishment msg) override
        {
            m_inner->SendRrcConnectionReestablishment(rnti, msg);
        }

        void SendRrcConnectionReestablishmentReject(
            uint16_t rnti,
            RrcConnectionReestablishmentReject msg) override
        {
            m_inner->SendRrcConnectionReestablishmentReject(rnti, msg);
        }

        void SendRrcConnectionRelease(uint16_t rnti, RrcConnectionRelease msg) override
        {
            m_inner->SendRrcConnectionRelease(rnti, msg);
        }

        void SendRrcConnectionReject(uint16_t rnti, RrcConnectionReject msg) override
        {
            m_inner->SendRrcConnectionReject(rnti, msg);
        }

        Ptr<Packet> EncodeHandoverPreparationInformation(HandoverPreparationInfo msg) override
        {
            return m_inner->EncodeHandoverPreparationInformation(msg);
        }

        HandoverPreparationInfo DecodeHandoverPreparationInformation(Ptr<Packet> p) override
        {
            return m_inner->DecodeHandoverPreparationInformation(p);
        }

        Ptr<Packet> EncodeHandoverCommand(RrcConnectionReconfiguration msg) override
        {
            return m_inner->EncodeHandoverCommand(msg);
        }

        RrcConnectionReconfiguration DecodeHandoverCommand(Ptr<Packet> p) override
        {
            return m_inner->DecodeHandoverCommand(p);
        }

        std::map<uint16_t, uint32_t> reconfigCountByRnti; ///< Total RRC reconfigs per RNTI
        std::vector<CondReconfigRecord> condReconfigRecords; ///< Captured CHO RRC reconfigs
        std::function<void(uint16_t, const RrcConnectionReconfiguration&)>
            onReconfig; ///< Optional hook invoked on SendRrcConnectionReconfiguration

      private:
        Ptr<NrGnbRrc> m_gnbRrc;            ///< Observed source gNB RRC
        NrGnbRrcSapUser* m_inner{nullptr}; ///< Original underlying RRC SAP user
    };

    /**
     * @brief Forwarding NrEpcX2SapProvider spy capturing outbound X2 HANDOVER CANCEL primitives.
     */
    class SpyChoX2SapProvider : public NrEpcX2SapProvider
    {
      public:
        /**
         * @brief Interpose this spy between @p gnbRrc and @p x2.
         *
         * @param gnbRrc Source gNB RRC whose X2 provider is intercepted.
         * @param x2 Underlying NrEpcX2 entity.
         */
        void Attach(Ptr<NrGnbRrc> gnbRrc, Ptr<NrEpcX2> x2)
        {
            Detach();
            if (gnbRrc && x2)
            {
                m_gnbRrc = gnbRrc;
                m_inner = x2->GetEpcX2SapProvider();
                gnbRrc->SetEpcX2SapProvider(this);
            }
        }

        /**
         * @brief Restore the original NrEpcX2SapProvider before Simulator::Destroy().
         */
        void Detach()
        {
            if (m_gnbRrc && m_inner)
            {
                m_gnbRrc->SetEpcX2SapProvider(m_inner);
            }
            m_gnbRrc = nullptr;
            m_inner = nullptr;
        }

        void SendHandoverRequest(HandoverRequestParams params) override
        {
            if (m_inner)
            {
                m_inner->SendHandoverRequest(params);
            }
        }

        void SendHandoverRequestAck(HandoverRequestAckParams params) override
        {
            if (m_inner)
            {
                m_inner->SendHandoverRequestAck(params);
            }
        }

        void SendHandoverPreparationFailure(HandoverPreparationFailureParams params) override
        {
            if (m_inner)
            {
                m_inner->SendHandoverPreparationFailure(params);
            }
        }

        void SendSnStatusTransfer(SnStatusTransferParams params) override
        {
            if (m_inner)
            {
                m_inner->SendSnStatusTransfer(params);
            }
        }

        void SendUeContextRelease(UeContextReleaseParams params) override
        {
            if (m_inner)
            {
                m_inner->SendUeContextRelease(params);
            }
        }

        void SendLoadInformation(LoadInformationParams params) override
        {
            if (m_inner)
            {
                m_inner->SendLoadInformation(params);
            }
        }

        void SendResourceStatusUpdate(ResourceStatusUpdateParams params) override
        {
            if (m_inner)
            {
                m_inner->SendResourceStatusUpdate(params);
            }
        }

        void SendUeData(UeDataParams params) override
        {
            if (m_inner)
            {
                m_inner->SendUeData(params);
            }
        }

        void SendHandoverCancel(HandoverCancelParams params) override
        {
            hoCancels.push_back(params);
            if (m_inner)
            {
                m_inner->SendHandoverCancel(params);
            }
        }

        std::vector<HandoverCancelParams> hoCancels; ///< Captured X2 HANDOVER CANCEL calls

      private:
        Ptr<NrGnbRrc> m_gnbRrc;               ///< Observed source gNB RRC
        NrEpcX2SapProvider* m_inner{nullptr}; ///< Original underlying X2 SAP provider
    };

    /**
     * @brief RAII guard detaching RRC and X2 spies before Simulator::Destroy().
     */
    struct ChoCancelSimGuard
    {
        /**
         * @brief Construct cleanup guard for optional RRC and X2 spies.
         *
         * @param rrcSpyPtr Optional RRC SAP spy to detach.
         * @param x2SpyPtr Optional X2 SAP spy to detach.
         */
        ChoCancelSimGuard(SpyChoRrcSapUser* rrcSpyPtr, SpyChoX2SapProvider* x2SpyPtr)
            : rrcSpy(rrcSpyPtr),
              x2Spy(x2SpyPtr)
        {
        }

        /**
         * @brief Detach spies and destroy ns-3 simulator state.
         */
        ~ChoCancelSimGuard()
        {
            if (rrcSpy)
            {
                rrcSpy->onReconfig = nullptr;
                rrcSpy->Detach();
            }
            if (x2Spy)
            {
                x2Spy->Detach();
            }
            Simulator::Destroy();
        }

        SpyChoRrcSapUser* rrcSpy{nullptr};    ///< Optional RRC SAP spy
        SpyChoX2SapProvider* x2Spy{nullptr};  ///< Optional X2 SAP spy
    };

    void VerifyAlgorithmSapEmptyCandidateDispatch()
    {
        MockChoHandoverManagementSapUser mockSap;
        mockSap.connectedRntis = {7};

        {
            Config::Reset();
            Ptr<NrNtnChoAlgorithm> cho = CreateObject<NrNtnChoAlgorithm>();
            struct ChoAlgoCleanupGuard
            {
                Ptr<NrNtnChoAlgorithm> alg; ///< Algorithm instance to detach and dispose

                ~ChoAlgoCleanupGuard()
                {
                    if (alg)
                    {
                        alg->SetNrHandoverManagementSapUser(nullptr);
                        alg->Dispose();
                    }
                    Simulator::Destroy();
                }
            } cleanup{cho};

            cho->SetAttribute("TriggerMode", StringValue("CondEventT1"));
            cho->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            cho->SetAttribute("T1Duration", TimeValue(MilliSeconds(200)));
            cho->SetNrHandoverManagementSapUser(&mockSap);
            cho->Initialize();

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = 1;
            servCtx.tServiceStop = MilliSeconds(800);
            cho->RegisterServingCell(servCtx);

            NrNtnChoAlgorithm::CellNtnContext neigh2;
            neigh2.cellId = 2;
            neigh2.referenceLocationEcef = GeoToEcef(0.0, -2.0, 0.0);
            cho->RegisterNeighborCell(neigh2);

            NrNtnChoAlgorithm::CellNtnContext neigh3;
            neigh3.cellId = 3;
            neigh3.referenceLocationEcef = GeoToEcef(0.0, 2.0, 0.0);
            cho->RegisterNeighborCell(neigh3);

            // 1. Initial preparation prepares both neighbors {2, 3}.
            cho->EvaluateAllUes();
            NS_TEST_ASSERT_MSG_EQ(mockSap.prepareCalls.size(),
                                  1u,
                                  "Initial EvaluateAllUes must call PrepareConditionalHandover");
            NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().first,
                                  7u,
                                  "Initial preparation must target RNTI 7");
            NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().second.size(),
                                  2u,
                                  "Initial preparation must include both unrestricted neighbors");

            // 2. Partial restriction {2} prepares only {3}.
            mockSap.restrictedCells = {2};
            cho->EvaluateAllUes();
            NS_TEST_ASSERT_MSG_EQ(mockSap.prepareCalls.size(),
                                  2u,
                                  "Partial restriction must refresh PrepareConditionalHandover");
            NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().second.size(),
                                  1u,
                                  "Partial restriction must keep surviving neighbor cell 3");
            if (!mockSap.prepareCalls.back().second.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().second[0],
                                      3u,
                                      "Surviving neighbor must be cell 3");
            }

            // 3. Restricting ALL previously prepared neighbors {2, 3} must still invoke
            //    PrepareConditionalHandover(7, {}) so gNB RRC cancels X2 and sends
            //    condReconfigToRemoveList (nr-ntn-cho-algorithm.cc PrepareUe early return).
            const std::size_t callsBeforeFullRestrict = mockSap.prepareCalls.size();
            mockSap.restrictedCells = {2, 3};
            cho->EvaluateAllUes();
            NS_TEST_EXPECT_MSG_GT(
                mockSap.prepareCalls.size(),
                callsBeforeFullRestrict,
                "PrepareUe must call PrepareConditionalHandover(rnti, {}) when all candidates "
                "become handover-restricted");
            if (mockSap.prepareCalls.size() > callsBeforeFullRestrict)
            {
                NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().first,
                                      7u,
                                      "Empty cancellation call must target RNTI 7");
                NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().second.empty(),
                                      true,
                                      "All-restricted cancellation must pass an empty candidate "
                                      "list");
            }

            // 4. Lift restrictions to re-prepare {2, 3}, then invalidate serving cell T1 timing
            //    (tServiceStop=0 -> BuildCandidateConfigs() returns empty).
            mockSap.restrictedCells.clear();
            cho->EvaluateAllUes();
            NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().second.size(),
                                  2u,
                                  "Lifting restrictions must re-prepare both neighbors");

            const std::size_t callsBeforeInvalidateT1 = mockSap.prepareCalls.size();
            servCtx.tServiceStop = Seconds(0);
            cho->RegisterServingCell(servCtx);
            cho->EvaluateAllUes();
            NS_TEST_EXPECT_MSG_GT(
                mockSap.prepareCalls.size(),
                callsBeforeInvalidateT1,
                "PrepareUe must call PrepareConditionalHandover(rnti, {}) when "
                "BuildCandidateConfigs() becomes empty (invalidated tServiceStop)");
            if (mockSap.prepareCalls.size() > callsBeforeInvalidateT1)
            {
                NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().first,
                                      7u,
                                      "Invalidated T1 cancellation must target RNTI 7");
                NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().second.empty(),
                                      true,
                                      "Invalidated T1 cancellation must pass an empty candidate "
                                      "list");
            }

            // 5. Restore valid T1 timing, re-prepare {2, 3}, then restrict all and invoke
            //    ReportUeMeas() -> DoReportUeMeas() -> PrepareUe().
            servCtx.tServiceStop = MilliSeconds(800);
            cho->RegisterServingCell(servCtx);
            cho->EvaluateAllUes();
            NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().second.size(),
                                  2u,
                                  "Restored T1 timing must re-prepare both neighbors");

            const std::size_t callsBeforeMeasReport = mockSap.prepareCalls.size();
            mockSap.restrictedCells = {2, 3};
            NrRrcSap::MeasResults meas{};
            meas.measId = 1;
            cho->GetNrHandoverManagementSapProvider()->ReportUeMeas(7, meas);
            NS_TEST_EXPECT_MSG_GT(
                mockSap.prepareCalls.size(),
                callsBeforeMeasReport,
                "ReportUeMeas must propagate empty candidate list when all targets are restricted");
            if (mockSap.prepareCalls.size() > callsBeforeMeasReport)
            {
                NS_TEST_EXPECT_MSG_EQ(mockSap.prepareCalls.back().second.empty(),
                                      true,
                                      "ReportUeMeas cancellation must pass an empty candidate "
                                      "list");
            }
            NS_TEST_EXPECT_MSG_EQ(mockSap.reactiveTriggerCount,
                                  0u,
                                  "NrNtnChoAlgorithm must never trigger reactive handover");
        }
    }

    void VerifyAllTargetsRestrictedCancelsAndReclaimsPreambles(bool useIdealRrc)
    {
        const std::string tag =
            useIdealRrc ? "[All-Restricted Ideal RRC] " : "[All-Restricted Real RRC] ";

        SpyChoRrcSapUser rrcSpy;
        SpyChoX2SapProvider x2Spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t cell2 = 0;
        uint16_t ue0SrcRnti = 0;

        bool sat0HasUeAtPrep = false;
        NrUeManager::State sat0StateAtPrep = NrUeManager::INITIAL_RANDOM_ACCESS;
        uint32_t sat1UeCountAtPrep = 0;
        uint32_t sat2UeCountAtPrep = 0;
        std::set<uint8_t> deliveredAddIds;
        std::size_t cancelIdxAtRestrict = 0;
        std::size_t condRecIdxAtRestrict = 0;

        uint32_t sat1UeCountAfterCancel = 999;
        uint32_t sat2UeCountAfterCancel = 999;
        NrUeManager::State sat0StateAfterCancel = NrUeManager::CONNECTION_RECONFIGURATION;
        uint32_t cancelsToCell1AfterRestrict = 0;
        uint32_t cancelsToCell2AfterRestrict = 0;
        std::set<uint8_t> removedIdsAfterRestrict;
        bool sawRemoveOnlyReconfig = false;
        uint32_t reconfigsAt470 = 0;
        std::size_t cancelsAt470 = 0;
        uint32_t reconfigsAt530 = 999;
        std::size_t cancelsAt530 = 999;

        uint32_t sat1NoPreambleFailCount = 0;
        uint32_t sat2NoPreambleFailCount = 0;
        uint32_t ue0HoStartCount = 0;
        uint32_t ue0HoEndOkCount = 0;
        uint32_t ue1HoEndOkCount = 0;

        uint32_t ue0HoStartBeforeUnrestrict = 999;
        uint32_t ue0HoEndOkBeforeUnrestrict = 999;
        uint16_t ue0CellBeforeUnrestrict = 0;
        NrUeRrc::State ue0StateBeforeUnrestrict = NrUeRrc::IDLE_START;

        uint16_t ue0FinalCell = 0;
        NrUeRrc::State ue0FinalState = NrUeRrc::IDLE_START;
        uint16_t ue1FinalCell = 0;
        NrUeRrc::State ue1FinalState = NrUeRrc::IDLE_START;

        {
            ChoCancelSimGuard cleanup(&rrcSpy, &x2Spy);

            // Ideal RRC uses NumberOfRaPreambles=63 (1 NC-RACH preamble per cell) so any leaked
            // CHO preparation immediately starves subsequent handovers; Real RRC uses the largest
            // ASN.1-valid multiple of 4 below 64 (NumberOfRaPreambles=60, TS 38.331).
            const uint8_t numberOfRaPreambles = useIdealRrc ? 63 : 60;
            NtnChoScenario s = BuildNtnChoMultiUeScenario({Vector(0.0, 0.0, 600000.0),
                                                           Vector(0.0, -2.6, 600000.0),
                                                           Vector(0.0, 2.6, 600000.0),
                                                           Vector(0.0, 6.0, 600000.0)},
                                                          {Vector(0.0, 0.0, 0.0),
                                                           Vector(0.0, 6.0, 0.0)},
                                                          {0, 3},
                                                          "CondEventD1",
                                                          false,
                                                          MilliSeconds(200),
                                                          numberOfRaPreambles,
                                                          50,
                                                          40,
                                                          useIdealRrc);

            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];
            cell2 = s.cellIds[2];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrGnbRrc> sat2Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(2))->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrUeRrc> ue0Rrc = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0))->GetRrc();
            Ptr<NrUeRrc> ue1Rrc = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(1))->GetRrc();

            rrcSpy.Attach(sat0Rrc);
            x2Spy.Attach(sat0Rrc, sat0X2);

            s.srcChoAlg->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
            s.srcChoAlg->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1HysteresisLocationM", DoubleValue(10000.0));
            s.srcChoAlg->SetAttributeFailSafe("D1TimeToTrigger", TimeValue(MilliSeconds(100)));

            ue0Rrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &ue0HoStartCount));
            ue0Rrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &ue0HoEndOkCount));
            ue1Rrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &ue1HoEndOkCount));
            sat1Rrc->TraceConnectWithoutContext(
                "HandoverFailureNoPreamble",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &sat1NoPreambleFailCount));
            sat2Rrc->TraceConnectWithoutContext(
                "HandoverFailureNoPreamble",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &sat2NoPreambleFailCount));

            // t = 200ms: register serving + both neighbor cells and prepare CHO candidates.
            Simulator::Schedule(MilliSeconds(200), [&]() {
                NrNtnChoAlgorithm::CellNtnContext servCtx;
                servCtx.cellId = cell0;
                servCtx.satMob = s.satMobs[0];
                servCtx.referenceLocationEcef = GeoToEcef(0.0, 0.0, 0.0);
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neigh1Ctx;
                neigh1Ctx.cellId = cell1;
                neigh1Ctx.satMob = s.satMobs[1];
                neigh1Ctx.referenceLocationEcef = GeoToEcef(0.0, -2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh1Ctx);

                NrNtnChoAlgorithm::CellNtnContext neigh2Ctx;
                neigh2Ctx.cellId = cell2;
                neigh2Ctx.satMob = s.satMobs[2];
                neigh2Ctx.referenceLocationEcef = GeoToEcef(0.0, 2.6, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neigh2Ctx);

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 350ms: confirm both candidates are prepared and delivered, then restrict ALL
            // candidates via O-RAN Style 3/Action 4 cell switch restriction list.
            Simulator::Schedule(MilliSeconds(350), [&]() {
                ue0SrcRnti = ue0Rrc->GetRnti();
                sat0HasUeAtPrep = sat0Rrc->HasUeManager(ue0SrcRnti);
                if (sat0HasUeAtPrep)
                {
                    sat0StateAtPrep = sat0Rrc->GetUeManager(ue0SrcRnti)->GetState();
                }
                sat1UeCountAtPrep = sat1Rrc->GetUeMap().size();
                sat2UeCountAtPrep = sat2Rrc->GetUeMap().size();
                for (const auto& rec : rrcSpy.condReconfigRecords)
                {
                    if (rec.rnti == ue0SrcRnti)
                    {
                        for (uint8_t id : rec.addModIds)
                        {
                            deliveredAddIds.insert(id);
                        }
                    }
                }
                cancelIdxAtRestrict = x2Spy.hoCancels.size();
                condRecIdxAtRestrict = rrcSpy.condReconfigRecords.size();

                sat0Rrc->SetOranCellSwitchRestrictionList(0, {cell1, cell2});
                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 470ms: verify X2 HANDOVER CANCEL and RRC condReconfigToRemoveList completed,
            // then invoke a redundant EvaluateAllUes() to verify idempotency.
            Simulator::Schedule(MilliSeconds(470), [&]() {
                sat1UeCountAfterCancel = sat1Rrc->GetUeMap().size();
                sat2UeCountAfterCancel = sat2Rrc->GetUeMap().size();
                if (sat0Rrc->HasUeManager(ue0SrcRnti))
                {
                    sat0StateAfterCancel = sat0Rrc->GetUeManager(ue0SrcRnti)->GetState();
                }
                for (std::size_t i = cancelIdxAtRestrict; i < x2Spy.hoCancels.size(); ++i)
                {
                    const auto& c = x2Spy.hoCancels[i];
                    if (c.cause == NrEpcX2Sap::ConditionalHandover && c.newGnbUeX2apId != 0)
                    {
                        if (c.targetCellId == cell1)
                        {
                            ++cancelsToCell1AfterRestrict;
                        }
                        else if (c.targetCellId == cell2)
                        {
                            ++cancelsToCell2AfterRestrict;
                        }
                    }
                }
                for (std::size_t i = condRecIdxAtRestrict; i < rrcSpy.condReconfigRecords.size();
                     ++i)
                {
                    const auto& rec = rrcSpy.condReconfigRecords[i];
                    if (rec.rnti == ue0SrcRnti && !rec.haveMobilityControlInfo &&
                        rec.addModIds.empty() && !rec.removeIds.empty())
                    {
                        sawRemoveOnlyReconfig = true;
                        for (uint8_t id : rec.removeIds)
                        {
                            removedIdsAfterRestrict.insert(id);
                        }
                    }
                }
                reconfigsAt470 = rrcSpy.reconfigCountByRnti[ue0SrcRnti];
                cancelsAt470 = x2Spy.hoCancels.size();

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 530ms: confirm redundant refresh was an idempotent no-op; move UE 1 under Sat 2.
            Simulator::Schedule(MilliSeconds(530), [&]() {
                reconfigsAt530 = rrcSpy.reconfigCountByRnti[ue0SrcRnti];
                cancelsAt530 = x2Spy.hoCancels.size();
                s.ueMobs[1]->SetGeographicPosition(Vector(0.0, 2.6, 0.0));
            });

            // t = 550ms: hand UE 1 from Sat 3 to Sat 2 BEFORE moving UE 0 so Sat 2 preamble
            // reclamation is tested strictly from the restriction-driven cancellation.
            Simulator::Schedule(MilliSeconds(550), [&]() {
                s.nrHelper->HandoverRequest(Seconds(0),
                                            s.ueDevs.Get(1),
                                            s.gnbDevs.Get(3),
                                            s.gnbDevs.Get(2));
            });

            // t = 700ms: move UE 0 West toward restricted Sat 1 to satisfy CondEventD1.
            Simulator::Schedule(MilliSeconds(700), [mob = s.ueMobs[0]]() {
                mob->SetGeographicPosition(Vector(0.0, -2.10, 0.0));
            });

            // t = 960ms (260ms after move > 100ms D1TimeToTrigger): verify UE 0 did NOT execute
            // unauthorized CHO, then lift Sat 1 restriction and verify clean re-arming/CHO.
            Simulator::Schedule(MilliSeconds(960), [&]() {
                ue0HoStartBeforeUnrestrict = ue0HoStartCount;
                ue0HoEndOkBeforeUnrestrict = ue0HoEndOkCount;
                ue0CellBeforeUnrestrict = ue0Rrc->GetCellId();
                ue0StateBeforeUnrestrict = ue0Rrc->GetState();

                sat0Rrc->SetOranCellSwitchRestrictionList(0, {cell2});
                s.srcChoAlg->EvaluateAllUes();
            });

            Simulator::Stop(MilliSeconds(1350));
            Simulator::Run();

            ue0FinalCell = ue0Rrc->GetCellId();
            ue0FinalState = ue0Rrc->GetState();
            ue1FinalCell = ue1Rrc->GetCellId();
            ue1FinalState = ue1Rrc->GetState();
        }

        NS_TEST_EXPECT_MSG_EQ(sat0HasUeAtPrep,
                              true,
                              tag << "Source Sat 0 must hold UE 0 after CHO preparation");
        NS_TEST_EXPECT_MSG_EQ(sat0StateAtPrep,
                              NrUeManager::CONNECTED_NORMALLY,
                              tag << "Source Sat 0 must be CONNECTED_NORMALLY after CHO delivery");
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAtPrep,
                              1u,
                              tag << "Candidate Sat 1 must hold pre-prepared UE 0 context");
        NS_TEST_EXPECT_MSG_EQ(sat2UeCountAtPrep,
                              1u,
                              tag << "Candidate Sat 2 must hold pre-prepared UE 0 context");
        NS_TEST_EXPECT_MSG_EQ(deliveredAddIds.size(),
                              2u,
                              tag << "Source Sat 0 must deliver both CHO condReconfigIds before "
                                     "restriction");

        NS_TEST_EXPECT_MSG_EQ(cancelsToCell1AfterRestrict,
                              1u,
                              tag << "Source Sat 0 must send X2 HANDOVER CANCEL "
                                     "(ConditionalHandover) to restricted Sat 1 "
                                     "(TS 38.423 Sec. 8.2.4)");
        NS_TEST_EXPECT_MSG_EQ(cancelsToCell2AfterRestrict,
                              1u,
                              tag << "Source Sat 0 must send X2 HANDOVER CANCEL "
                                     "(ConditionalHandover) to restricted Sat 2 "
                                     "(TS 38.423 Sec. 8.2.4)");
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAfterCancel,
                              0u,
                              tag << "Restricted Sat 1 must release its HANDOVER_JOINING context");
        NS_TEST_EXPECT_MSG_EQ(sat2UeCountAfterCancel,
                              0u,
                              tag << "Restricted Sat 2 must release its HANDOVER_JOINING context");
        NS_TEST_EXPECT_MSG_EQ(sawRemoveOnlyReconfig,
                              true,
                              tag << "Source Sat 0 must send RRCReconfiguration with "
                                     "condReconfigToRemoveList and empty condReconfigToAddModList "
                                     "(TS 38.331 Sec. 5.3.5.13.3)");
        NS_TEST_EXPECT_MSG_EQ((removedIdsAfterRestrict == deliveredAddIds),
                              true,
                              tag << "condReconfigToRemoveList must remove every previously "
                                     "delivered condReconfigId (removed="
                                  << removedIdsAfterRestrict.size()
                                  << ", delivered=" << deliveredAddIds.size() << ")");
        NS_TEST_EXPECT_MSG_EQ(sat0StateAfterCancel,
                              NrUeManager::CONNECTED_NORMALLY,
                              tag << "Source Sat 0 must return to CONNECTED_NORMALLY after "
                                     "condReconfigToRemoveList completion");
        NS_TEST_EXPECT_MSG_EQ(reconfigsAt530,
                              reconfigsAt470,
                              tag << "Repeated EvaluateAllUes while all targets remain restricted "
                                     "must not emit spurious RRCReconfiguration messages");
        NS_TEST_EXPECT_MSG_EQ(cancelsAt530,
                              cancelsAt470,
                              tag << "Repeated EvaluateAllUes while all targets remain restricted "
                                     "must not emit spurious X2 HANDOVER CANCEL messages");

        NS_TEST_EXPECT_MSG_EQ(sat2NoPreambleFailCount,
                              0u,
                              tag << "Cancelled Sat 2 must reclaim its sole NC-RACH preamble");
        NS_TEST_EXPECT_MSG_EQ(ue1HoEndOkCount,
                              1u,
                              tag << "UE 1 must complete handover to Sat 2 using reclaimed "
                                     "preamble");
        NS_TEST_EXPECT_MSG_EQ(ue1FinalCell, cell2, tag << "UE 1 must be served by Sat 2");
        NS_TEST_EXPECT_MSG_EQ(ue1FinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag << "UE 1 must reach CONNECTED_NORMALLY on Sat 2");

        NS_TEST_EXPECT_MSG_EQ(ue0HoStartBeforeUnrestrict,
                              0u,
                              tag << "UE 0 must NOT execute unauthorized autonomous CHO to "
                                     "restricted Sat 1 when CondEventD1 becomes satisfied");
        NS_TEST_EXPECT_MSG_EQ(ue0HoEndOkBeforeUnrestrict,
                              0u,
                              tag << "UE 0 must not complete CHO while all targets are restricted");
        NS_TEST_EXPECT_MSG_EQ(ue0CellBeforeUnrestrict,
                              cell0,
                              tag << "UE 0 must remain on source Sat 0 while restricted");
        NS_TEST_EXPECT_MSG_EQ(ue0StateBeforeUnrestrict,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag << "UE 0 must stay CONNECTED_NORMALLY on Sat 0 while restricted");

        NS_TEST_EXPECT_MSG_EQ(sat1NoPreambleFailCount,
                              0u,
                              tag << "Cancelled Sat 1 must reclaim its sole NC-RACH preamble so "
                                     "re-preparation succeeds after lifting restriction");
        NS_TEST_EXPECT_MSG_EQ(ue0HoStartCount,
                              1u,
                              tag << "UE 0 must autonomously execute CHO after Sat 1 restriction "
                                     "is lifted");
        NS_TEST_EXPECT_MSG_EQ(ue0HoEndOkCount,
                              1u,
                              tag << "UE 0 must complete CHO to Sat 1 after unrestriction");
        NS_TEST_EXPECT_MSG_EQ(ue0FinalCell,
                              cell1,
                              tag << "UE 0 must be served by Sat 1 after unrestriction");
        NS_TEST_EXPECT_MSG_EQ(ue0FinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              tag << "UE 0 must reach CONNECTED_NORMALLY on Sat 1");
    }

    void VerifyInvalidatedCondEventT1CancelsAndPreventsExecution()
    {
        SpyChoRrcSapUser rrcSpy;
        SpyChoX2SapProvider x2Spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t ueSrcRnti = 0;
        uint32_t sat1UeCountAtPrep = 0;
        std::set<uint8_t> deliveredAddIds;
        std::size_t cancelIdxAtInvalidate = 0;
        std::size_t condRecIdxAtInvalidate = 0;
        uint32_t sat1UeCountAfterCancel = 999;
        NrUeManager::State sat0StateAfterCancel = NrUeManager::CONNECTION_RECONFIGURATION;
        uint32_t cancelsToCell1 = 0;
        std::set<uint8_t> removedIds;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t ueFinalCell = 0;
        NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

        {
            ChoCancelSimGuard cleanup(&rrcSpy, &x2Spy);

            NtnChoScenario s = BuildNtnChoScenario(
                {Vector(0.0, -1.0, 600000.0), Vector(0.0, 1.0, 600000.0)},
                Vector(0.0, 0.0, 0.0),
                "CondEventT1",
                true,
                MilliSeconds(100),
                63);
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
            rrcSpy.Attach(sat0Rrc);
            x2Spy.Attach(sat0Rrc, sat0X2);

            // T1 window [500ms, 700ms).
            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttribute("T1Duration", TimeValue(MilliSeconds(200)));

            ueRrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &hoStartCount));
            ueRrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &hoEndOkCount));

            NrNtnChoAlgorithm::CellNtnContext servCtx;
            servCtx.cellId = cell0;
            servCtx.satMob = s.satMobs[0];
            servCtx.referenceLocationEcef = GeoToEcef(0.0, -1.0, 0.0);
            servCtx.tServiceStop = MilliSeconds(700);

            Simulator::Schedule(MilliSeconds(200), [&, servCtx]() {
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neighCtx;
                neighCtx.cellId = cell1;
                neighCtx.satMob = s.satMobs[1];
                neighCtx.referenceLocationEcef = GeoToEcef(0.0, 1.0, 0.0);
                s.srcChoAlg->RegisterNeighborCell(neighCtx);

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 350ms (before t1Threshold = 500ms): invalidate serving cell tServiceStop=0 so
            // BuildCandidateConfigs() returns empty.
            Simulator::Schedule(MilliSeconds(350), [&, servCtx]() {
                ueSrcRnti = ueRrc->GetRnti();
                sat1UeCountAtPrep = sat1Rrc->GetUeMap().size();
                for (const auto& rec : rrcSpy.condReconfigRecords)
                {
                    if (rec.rnti == ueSrcRnti)
                    {
                        for (uint8_t id : rec.addModIds)
                        {
                            deliveredAddIds.insert(id);
                        }
                    }
                }
                cancelIdxAtInvalidate = x2Spy.hoCancels.size();
                condRecIdxAtInvalidate = rrcSpy.condReconfigRecords.size();

                NrNtnChoAlgorithm::CellNtnContext clearedServCtx = servCtx;
                clearedServCtx.tServiceStop = Seconds(0);
                s.srcChoAlg->RegisterServingCell(clearedServCtx);
                s.srcChoAlg->EvaluateAllUes();
            });

            Simulator::Schedule(MilliSeconds(440), [&]() {
                sat1UeCountAfterCancel = sat1Rrc->GetUeMap().size();
                if (sat0Rrc->HasUeManager(ueSrcRnti))
                {
                    sat0StateAfterCancel = sat0Rrc->GetUeManager(ueSrcRnti)->GetState();
                }
                for (std::size_t i = cancelIdxAtInvalidate; i < x2Spy.hoCancels.size(); ++i)
                {
                    if (x2Spy.hoCancels[i].targetCellId == cell1 &&
                        x2Spy.hoCancels[i].cause == NrEpcX2Sap::ConditionalHandover)
                    {
                        ++cancelsToCell1;
                    }
                }
                for (std::size_t i = condRecIdxAtInvalidate; i < rrcSpy.condReconfigRecords.size();
                     ++i)
                {
                    const auto& rec = rrcSpy.condReconfigRecords[i];
                    if (rec.rnti == ueSrcRnti && !rec.haveMobilityControlInfo &&
                        rec.addModIds.empty())
                    {
                        for (uint8_t id : rec.removeIds)
                        {
                            removedIds.insert(id);
                        }
                    }
                }
            });

            Simulator::Stop(MilliSeconds(850));
            Simulator::Run();

            ueFinalCell = ueRrc->GetCellId();
            ueFinalState = ueRrc->GetState();
        }

        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAtPrep,
                              1u,
                              "T1 invalidation: Sat 1 must hold prepared UE context at t=350ms");
        NS_TEST_EXPECT_MSG_EQ(deliveredAddIds.size(),
                              1u,
                              "T1 invalidation: UE must hold 1 delivered condReconfigId");
        NS_TEST_EXPECT_MSG_EQ(cancelsToCell1,
                              1u,
                              "T1 invalidation: source must send X2 HANDOVER CANCEL when "
                              "BuildCandidateConfigs() becomes empty");
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAfterCancel,
                              0u,
                              "T1 invalidation: Sat 1 must release prepared UE context");
        NS_TEST_EXPECT_MSG_EQ((removedIds == deliveredAddIds),
                              true,
                              "T1 invalidation: source must remove armed condReconfigId via "
                              "condReconfigToRemoveList (removed="
                                  << removedIds.size()
                                  << ", delivered=" << deliveredAddIds.size() << ")");
        NS_TEST_EXPECT_MSG_EQ(sat0StateAfterCancel,
                              NrUeManager::CONNECTED_NORMALLY,
                              "T1 invalidation: source must return to CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              0u,
                              "T1 invalidation: UE must NOT execute cancelled CondEventT1 CHO at "
                              "t=500ms..700ms");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              0u,
                              "T1 invalidation: no CHO completion may occur after cancellation");
        NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell0, "T1 invalidation: UE must remain on Sat 0");
        NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "T1 invalidation: UE must remain CONNECTED_NORMALLY on Sat 0");
    }

    void VerifyDirectEmptyPrepareConditionalHandoverOnUeManager()
    {
        SpyChoRrcSapUser rrcSpy;
        SpyChoX2SapProvider x2Spy;
        uint16_t cell0 = 0;
        uint16_t cell1 = 0;
        uint16_t ue0SrcRnti = 0;
        uint32_t sat1UeCountAtPrep = 0;
        std::set<uint8_t> deliveredAddIds;
        std::size_t cancelIdxAtClear = 0;
        std::size_t condRecIdxAtClear = 0;
        uint32_t sat1UeCountAfterClear = 999;
        NrUeManager::State sat0StateAfterClear = NrUeManager::CONNECTION_RECONFIGURATION;
        uint32_t cancelsToCell1 = 0;
        std::set<uint8_t> removedIds;
        uint32_t sat1NoPreambleFailCount = 0;
        uint32_t ue0HoStartCount = 0;
        uint32_t ue1HoEndOkCount = 0;
        uint16_t ue0FinalCell = 0;
        uint16_t ue1FinalCell = 0;
        NrUeRrc::State ue1FinalState = NrUeRrc::IDLE_START;

        {
            ChoCancelSimGuard cleanup(&rrcSpy, &x2Spy);

            // Sat 0: source for UE 0; Sat 1 (NumberOfRaPreambles=63): single CHO candidate for
            // UE 0; Sat 2: independent source for UE 1 to verify Sat 1 NC-RACH preamble reuse.
            NtnChoScenario s = BuildNtnChoMultiUeScenario({Vector(0.0, 0.0, 600000.0),
                                                           Vector(0.0, -2.6, 600000.0),
                                                           Vector(0.0, -6.0, 600000.0)},
                                                          {Vector(0.0, 0.0, 0.0),
                                                           Vector(0.0, -6.0, 0.0)},
                                                          {0, 2},
                                                          "CondEventT1",
                                                          false,
                                                          MilliSeconds(200),
                                                          63,
                                                          50,
                                                          40,
                                                          true);
            cell0 = s.cellIds[0];
            cell1 = s.cellIds[1];

            Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
            Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
            Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
            Ptr<NrUeRrc> ue0Rrc = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0))->GetRrc();
            Ptr<NrUeRrc> ue1Rrc = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(1))->GetRrc();
            rrcSpy.Attach(sat0Rrc);
            x2Spy.Attach(sat0Rrc, sat0X2);

            s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
            s.srcChoAlg->SetAttribute("T1Duration", TimeValue(MilliSeconds(200)));

            ue0Rrc->TraceConnectWithoutContext(
                "HandoverStart",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                    &ue0HoStartCount));
            ue1Rrc->TraceConnectWithoutContext(
                "HandoverEndOk",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &ue1HoEndOkCount));
            sat1Rrc->TraceConnectWithoutContext(
                "HandoverFailureNoPreamble",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &sat1NoPreambleFailCount));

            Simulator::Schedule(MilliSeconds(200), [&]() {
                NrNtnChoAlgorithm::CellNtnContext servCtx;
                servCtx.cellId = cell0;
                servCtx.satMob = s.satMobs[0];
                servCtx.tServiceStop = MilliSeconds(700);
                s.srcChoAlg->RegisterServingCell(servCtx);

                NrNtnChoAlgorithm::CellNtnContext neighCtx;
                neighCtx.cellId = cell1;
                neighCtx.satMob = s.satMobs[1];
                s.srcChoAlg->RegisterNeighborCell(neighCtx);

                s.srcChoAlg->EvaluateAllUes();
            });

            // t = 350ms: invoke NrUeManager::PrepareConditionalHandover({}) directly (bypassing
            // NrNtnChoAlgorithm and O-RAN restriction list) to test nr-gnb-rrc.cc independently.
            Simulator::Schedule(MilliSeconds(350), [&]() {
                ue0SrcRnti = ue0Rrc->GetRnti();
                sat1UeCountAtPrep = sat1Rrc->GetUeMap().size();
                for (const auto& rec : rrcSpy.condReconfigRecords)
                {
                    if (rec.rnti == ue0SrcRnti)
                    {
                        for (uint8_t id : rec.addModIds)
                        {
                            deliveredAddIds.insert(id);
                        }
                    }
                }
                cancelIdxAtClear = x2Spy.hoCancels.size();
                condRecIdxAtClear = rrcSpy.condReconfigRecords.size();

                Ptr<NrUeManager> ueMgr = sat0Rrc->GetUeManager(ue0SrcRnti);
                NS_TEST_ASSERT_MSG_NE(ueMgr, nullptr, "Source Sat 0 UeManager must exist");
                ueMgr->PrepareConditionalHandover({});
            });

            Simulator::Schedule(MilliSeconds(440), [&]() {
                sat1UeCountAfterClear = sat1Rrc->GetUeMap().size();
                if (sat0Rrc->HasUeManager(ue0SrcRnti))
                {
                    sat0StateAfterClear = sat0Rrc->GetUeManager(ue0SrcRnti)->GetState();
                }
                for (std::size_t i = cancelIdxAtClear; i < x2Spy.hoCancels.size(); ++i)
                {
                    if (x2Spy.hoCancels[i].targetCellId == cell1 &&
                        x2Spy.hoCancels[i].cause == NrEpcX2Sap::ConditionalHandover)
                    {
                        ++cancelsToCell1;
                    }
                }
                for (std::size_t i = condRecIdxAtClear; i < rrcSpy.condReconfigRecords.size(); ++i)
                {
                    const auto& rec = rrcSpy.condReconfigRecords[i];
                    if (rec.rnti == ue0SrcRnti && !rec.haveMobilityControlInfo &&
                        rec.addModIds.empty())
                    {
                        for (uint8_t id : rec.removeIds)
                        {
                            removedIds.insert(id);
                        }
                    }
                }
            });

            // Move UE 1 under Sat 1 and hand over at t = 450ms (BEFORE UE 0's old T1 window
            // [500ms, 700ms)) so Sat 1's sole NC-RACH preamble is strictly tested against
            // PrepareConditionalHandover({}) cleanup rather than UE 0 executing CHO first.
            Simulator::Schedule(MilliSeconds(445), [mob = s.ueMobs[1]]() {
                mob->SetGeographicPosition(Vector(0.0, -2.6, 0.0));
            });

            Simulator::Schedule(MilliSeconds(450), [&]() {
                s.nrHelper->HandoverRequest(Seconds(0),
                                            s.ueDevs.Get(1),
                                            s.gnbDevs.Get(2),
                                            s.gnbDevs.Get(1));
            });

            Simulator::Stop(MilliSeconds(850));
            Simulator::Run();

            ue0FinalCell = ue0Rrc->GetCellId();
            ue1FinalCell = ue1Rrc->GetCellId();
            ue1FinalState = ue1Rrc->GetState();
        }

        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAtPrep,
                              1u,
                              "Direct empty PrepareConditionalHandover: Sat 1 must be prepared");
        NS_TEST_EXPECT_MSG_EQ(deliveredAddIds.size(),
                              1u,
                              "Direct empty PrepareConditionalHandover: UE 0 must hold 1 CHO ID");
        NS_TEST_EXPECT_MSG_EQ(cancelsToCell1,
                              1u,
                              "NrUeManager::PrepareConditionalHandover({}) must send X2 HANDOVER "
                              "CANCEL to previously prepared Sat 1");
        NS_TEST_EXPECT_MSG_EQ(sat1UeCountAfterClear,
                              0u,
                              "NrUeManager::PrepareConditionalHandover({}) must free Sat 1 "
                              "HANDOVER_JOINING context");
        NS_TEST_EXPECT_MSG_EQ((removedIds == deliveredAddIds),
                              true,
                              "NrUeManager::PrepareConditionalHandover({}) must send "
                              "condReconfigToRemoveList for previously delivered condReconfigId "
                              "(removed="
                                  << removedIds.size()
                                  << ", delivered=" << deliveredAddIds.size() << ")");
        NS_TEST_EXPECT_MSG_EQ(sat0StateAfterClear,
                              NrUeManager::CONNECTED_NORMALLY,
                              "Source Sat 0 must return to CONNECTED_NORMALLY after empty-list "
                              "CHO removal");
        NS_TEST_EXPECT_MSG_EQ(sat1NoPreambleFailCount,
                              0u,
                              "Direct empty PrepareConditionalHandover must reclaim Sat 1 NC-RACH "
                              "preamble");
        NS_TEST_EXPECT_MSG_EQ(ue1HoEndOkCount,
                              1u,
                              "UE 1 must complete handover to Sat 1 using reclaimed preamble");
        NS_TEST_EXPECT_MSG_EQ(ue1FinalCell, cell1, "UE 1 must be served by Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ue1FinalState,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE 1 must reach CONNECTED_NORMALLY on Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ue0HoStartCount,
                              0u,
                              "UE 0 must NOT execute cancelled CHO during old T1 window");
        NS_TEST_EXPECT_MSG_EQ(ue0FinalCell, cell0, "UE 0 must remain on Sat 0");
    }

    void VerifyInFlightX2AndDeferredReconfigCancellation()
    {
        // Part A: All candidates become restricted while X2 HANDOVER REQUEST is still in flight
        // (ackReceived == false, deliveredToUe == false). Must cancel in-flight prep and late ACK
        // without delivering conditionalReconfiguration to the UE.
        {
            SpyChoRrcSapUser rrcSpy;
            SpyChoX2SapProvider x2Spy;
            uint16_t cell0 = 0;
            uint16_t cell1 = 0;
            uint32_t sat1UeCountAt450 = 999;
            uint32_t cancelsToCell1 = 0;
            std::size_t choReconfigCountAt450 = 999;
            uint32_t hoStartCount = 0;
            uint16_t ueFinalCell = 0;
            NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

            {
                ChoCancelSimGuard cleanup(&rrcSpy, &x2Spy);

                NtnChoScenario s = BuildNtnChoScenario(
                    {Vector(0.0, -1.0, 600000.0), Vector(0.0, 1.0, 600000.0)},
                    Vector(0.0, 0.0, 0.0),
                    "CondEventT1",
                    true,
                    MilliSeconds(100),
                    63);
                cell0 = s.cellIds[0];
                cell1 = s.cellIds[1];

                Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
                Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
                Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
                Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
                rrcSpy.Attach(sat0Rrc);
                x2Spy.Attach(sat0Rrc, sat0X2);

                // 40ms one-way X2 ISL delay (80ms RTT): HO REQ sent at t=200ms reaches Sat 1 at
                // t=240ms and ACK returns to Sat 0 at t=280ms.
                Ptr<PointToPointNetDevice> sat0ToSat1Dev =
                    FindX2P2pDevice(s.satNodes.Get(0), s.satNodes.Get(1));
                NS_TEST_ASSERT_MSG_NE(sat0ToSat1Dev,
                                      nullptr,
                                      "Sat 0 <-> Sat 1 X2 device must exist");
                Ptr<PointToPointChannel> sat0Sat1Ch =
                    DynamicCast<PointToPointChannel>(sat0ToSat1Dev->GetChannel());
                NS_TEST_ASSERT_MSG_NE(sat0Sat1Ch, nullptr, "Sat 0 <-> Sat 1 X2 channel must exist");
                sat0Sat1Ch->SetAttribute("Delay", TimeValue(MilliSeconds(40)));

                s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
                s.srcChoAlg->SetAttribute("T1Duration", TimeValue(MilliSeconds(200)));

                ueRrc->TraceConnectWithoutContext(
                    "HandoverStart",
                    MakeBoundCallback(
                        +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                        &hoStartCount));

                Simulator::Schedule(MilliSeconds(200), [&]() {
                    NrNtnChoAlgorithm::CellNtnContext servCtx;
                    servCtx.cellId = cell0;
                    servCtx.satMob = s.satMobs[0];
                    servCtx.tServiceStop = MilliSeconds(700);
                    s.srcChoAlg->RegisterServingCell(servCtx);

                    NrNtnChoAlgorithm::CellNtnContext neighCtx;
                    neighCtx.cellId = cell1;
                    neighCtx.satMob = s.satMobs[1];
                    s.srcChoAlg->RegisterNeighborCell(neighCtx);

                    s.srcChoAlg->EvaluateAllUes();
                });

                // t = 210ms: restrict Sat 1 while X2 HANDOVER REQUEST is still in flight.
                Simulator::Schedule(MilliSeconds(210), [&]() {
                    sat0Rrc->SetOranCellSwitchRestrictionList(0, {cell1});
                    s.srcChoAlg->EvaluateAllUes();
                });

                Simulator::Schedule(MilliSeconds(450), [&]() {
                    sat1UeCountAt450 = sat1Rrc->GetUeMap().size();
                    for (const auto& c : x2Spy.hoCancels)
                    {
                        if (c.targetCellId == cell1 &&
                            c.cause == NrEpcX2Sap::ConditionalHandover)
                        {
                            ++cancelsToCell1;
                        }
                    }
                    choReconfigCountAt450 = rrcSpy.condReconfigRecords.size();
                });

                Simulator::Stop(MilliSeconds(800));
                Simulator::Run();

                ueFinalCell = ueRrc->GetCellId();
                ueFinalState = ueRrc->GetState();
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                cancelsToCell1,
                1u,
                "In-flight CHO cancel: source must send X2 HANDOVER CANCEL for cancelled "
                "unacknowledged candidate");
            NS_TEST_EXPECT_MSG_EQ(sat1UeCountAt450,
                                  0u,
                                  "In-flight CHO cancel: Sat 1 must release its context upon "
                                  "X2 HANDOVER CANCEL / late ACK cancellation");
            NS_TEST_EXPECT_MSG_EQ(choReconfigCountAt450,
                                  0u,
                                  "In-flight CHO cancel: undelivered candidate must not trigger "
                                  "any conditionalReconfiguration RRC message to UE");
            NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                                  0u,
                                  "In-flight CHO cancel: UE must not execute CHO");
            NS_TEST_EXPECT_MSG_EQ(ueFinalCell, cell0, "In-flight CHO cancel: UE stays on Sat 0");
            NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                                  NrUeRrc::CONNECTED_NORMALLY,
                                  "In-flight CHO cancel: UE stays CONNECTED_NORMALLY on Sat 0");
        }

        // Part B: Empty-list CHO cancellation requested while NrUeManager is in
        // CONNECTION_RECONFIGURATION (Real RRC while initial CHO delivery is in flight) must be
        // executed once CONNECTED_NORMALLY is re-entered rather than silently dropped by
        // m_deferredChoCandidates.empty().
        {
            SpyChoRrcSapUser rrcSpy;
            SpyChoX2SapProvider x2Spy;
            uint16_t cell0 = 0;
            uint16_t cell1 = 0;
            uint16_t ueSrcRnti = 0;
            bool triggeredDuringReconfig = false;
            NrUeManager::State stateAtRestrict = NrUeManager::INITIAL_RANDOM_ACCESS;
            std::set<uint8_t> deliveredAddIds;
            uint32_t sat1UeCountAt450 = 999;
            NrUeManager::State sat0StateAt450 = NrUeManager::CONNECTION_RECONFIGURATION;
            uint32_t cancelsToCell1 = 0;
            std::set<uint8_t> removedIds;
            uint32_t hoStartCount = 0;
            uint32_t hoEndOkCount = 0;
            uint16_t ueFinalCell = 0;
            NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;

            {
                ChoCancelSimGuard cleanup(&rrcSpy, &x2Spy);

                NtnChoScenario s = BuildNtnChoScenario(
                    {Vector(0.0, 0.0, 600000.0), Vector(0.0, -2.6, 600000.0)},
                    Vector(0.0, 0.0, 0.0),
                    "CondEventT1",
                    false,
                    MilliSeconds(200),
                    52,
                    50,
                    40,
                    false);
                cell0 = s.cellIds[0];
                cell1 = s.cellIds[1];

                Ptr<NrGnbRrc> sat0Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0))->GetRrc();
                Ptr<NrGnbRrc> sat1Rrc = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(1))->GetRrc();
                Ptr<NrEpcX2> sat0X2 = s.satNodes.Get(0)->GetObject<NrEpcX2>();
                Ptr<NrUeRrc> ueRrc = s.ueDev->GetRrc();
                rrcSpy.Attach(sat0Rrc);
                x2Spy.Attach(sat0Rrc, sat0X2);

                s.srcChoAlg->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
                s.srcChoAlg->SetAttribute("T1Duration", TimeValue(MilliSeconds(200)));

                ueRrc->TraceConnectWithoutContext(
                    "HandoverStart",
                    MakeBoundCallback(
                        +[](uint32_t* c, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*c); },
                        &hoStartCount));
                ueRrc->TraceConnectWithoutContext(
                    "HandoverEndOk",
                    MakeBoundCallback(
                        +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                        &hoEndOkCount));

                // 1ms after initial CHO addMod Real RRC Reconfiguration is sent (while NrUeManager
                // is in CONNECTION_RECONFIGURATION awaiting UE ReconfigurationComplete over the
                // 600km NTN link), restrict Sat 1 and invoke EvaluateAllUes().
                rrcSpy.onReconfig = [&](uint16_t rnti,
                                        const NrRrcSap::RrcConnectionReconfiguration& msg) {
                    if (!triggeredDuringReconfig && msg.haveConditionalReconfiguration &&
                        !msg.conditionalReconfiguration.condReconfigToAddModList.empty())
                    {
                        triggeredDuringReconfig = true;
                        ueSrcRnti = rnti;
                        for (const auto& item :
                             msg.conditionalReconfiguration.condReconfigToAddModList)
                        {
                            deliveredAddIds.insert(item.condReconfigId);
                        }
                        Simulator::Schedule(MilliSeconds(1), [&, rnti]() {
                            if (sat0Rrc->HasUeManager(rnti))
                            {
                                stateAtRestrict = sat0Rrc->GetUeManager(rnti)->GetState();
                            }
                            sat0Rrc->SetOranCellSwitchRestrictionList(0, {cell1});
                            s.srcChoAlg->EvaluateAllUes();
                        });
                    }
                };

                Simulator::Schedule(MilliSeconds(200), [&]() {
                    NrNtnChoAlgorithm::CellNtnContext servCtx;
                    servCtx.cellId = cell0;
                    servCtx.satMob = s.satMobs[0];
                    servCtx.tServiceStop = MilliSeconds(700);
                    s.srcChoAlg->RegisterServingCell(servCtx);

                    NrNtnChoAlgorithm::CellNtnContext neighCtx;
                    neighCtx.cellId = cell1;
                    neighCtx.satMob = s.satMobs[1];
                    s.srcChoAlg->RegisterNeighborCell(neighCtx);

                    s.srcChoAlg->EvaluateAllUes();
                });

                Simulator::Schedule(MilliSeconds(450), [&]() {
                    sat1UeCountAt450 = sat1Rrc->GetUeMap().size();
                    if (sat0Rrc->HasUeManager(ueSrcRnti))
                    {
                        sat0StateAt450 = sat0Rrc->GetUeManager(ueSrcRnti)->GetState();
                    }
                    for (const auto& c : x2Spy.hoCancels)
                    {
                        if (c.targetCellId == cell1 &&
                            c.cause == NrEpcX2Sap::ConditionalHandover)
                        {
                            ++cancelsToCell1;
                        }
                    }
                    for (const auto& rec : rrcSpy.condReconfigRecords)
                    {
                        if (rec.rnti == ueSrcRnti && !rec.haveMobilityControlInfo &&
                            rec.addModIds.empty())
                        {
                            for (uint8_t id : rec.removeIds)
                            {
                                removedIds.insert(id);
                            }
                        }
                    }
                });

                Simulator::Stop(MilliSeconds(800));
                Simulator::Run();

                ueFinalCell = ueRrc->GetCellId();
                ueFinalState = ueRrc->GetState();
            }

            NS_TEST_EXPECT_MSG_EQ(triggeredDuringReconfig,
                                  true,
                                  "Deferred Real RRC cancel: initial CHO addMod must be observed");
            NS_TEST_EXPECT_MSG_EQ(stateAtRestrict,
                                  NrUeManager::CONNECTION_RECONFIGURATION,
                                  "Deferred Real RRC cancel: restriction must occur while "
                                  "NrUeManager is in CONNECTION_RECONFIGURATION");
            NS_TEST_EXPECT_MSG_EQ(cancelsToCell1,
                                  1u,
                                  "Deferred Real RRC cancel: empty-list cancellation requested "
                                  "in CONNECTION_RECONFIGURATION must still send X2 HANDOVER "
                                  "CANCEL");
            NS_TEST_EXPECT_MSG_EQ(sat1UeCountAt450,
                                  0u,
                                  "Deferred Real RRC cancel: Sat 1 must release prepared context");
            NS_TEST_EXPECT_MSG_EQ((removedIds == deliveredAddIds),
                                  true,
                                  "Deferred Real RRC cancel: source must send "
                                  "condReconfigToRemoveList once CONNECTED_NORMALLY resumes "
                                  "(removed="
                                      << removedIds.size()
                                      << ", delivered=" << deliveredAddIds.size() << ")");
            NS_TEST_EXPECT_MSG_EQ(sat0StateAt450,
                                  NrUeManager::CONNECTED_NORMALLY,
                                  "Deferred Real RRC cancel: source must return to "
                                  "CONNECTED_NORMALLY after removal completes");
            NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                                  0u,
                                  "Deferred Real RRC cancel: UE must NOT execute cancelled CHO "
                                  "during T1 window [500ms, 700ms)");
            NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                                  0u,
                                  "Deferred Real RRC cancel: no CHO completion may occur");
            NS_TEST_EXPECT_MSG_EQ(ueFinalCell,
                                  cell0,
                                  "Deferred Real RRC cancel: UE stays on Sat 0");
            NS_TEST_EXPECT_MSG_EQ(ueFinalState,
                                  NrUeRrc::CONNECTED_NORMALLY,
                                  "Deferred Real RRC cancel: UE stays CONNECTED_NORMALLY on Sat 0");
        }
    }

    void DoRun() override
    {
        VerifyAlgorithmSapEmptyCandidateDispatch();
        VerifyAllTargetsRestrictedCancelsAndReclaimsPreambles(true);
        VerifyAllTargetsRestrictedCancelsAndReclaimsPreambles(false);
        VerifyInvalidatedCondEventT1CancelsAndPreventsExecution();
        VerifyDirectEmptyPrepareConditionalHandoverOnUeManager();
        VerifyInFlightX2AndDeferredReconfigCancellation();
    }
};

/**
 * @ingroup tests
 * @brief Test suite for 3GPP Rel-17/18 NTN CHO and RACH-less group handover.
 */
class NrNtnChoGroupHoTestSuite : public TestSuite
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnChoGroupHoTestSuite()
        : TestSuite("nr-ntn-cho-group-ho", Type::SYSTEM)
    {
        AddTestCase(new NrNtnChoSpecConformanceTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnChoUeAutonomousCondEventT1TestCase(), Duration::QUICK);
        AddTestCase(new NrNtnChoUeAutonomousCondEventD1TestCase(), Duration::QUICK);
        AddTestCase(new NrNtnChoHybridA3NtnAndLogicTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnChoMultiCandidatePreparationTestCase(), Duration::QUICK);
        AddTestCase(new NrNtn50UeRachLessGroupHoTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnChoTargetExecutionFailureCleanupTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnChoX2PrepTimeoutHolTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnChoDynamicIslRemoveX2TestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHoChoTaRetargetingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRealRrcConnectionReleaseGuardTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnGnbRrcConnRequestReconnectionTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHoChoPdcpSnContinuityTestCase(), Duration::QUICK);
        AddTestCase(new NrRrcBearerDisposalLifecycleTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHoLeavingPrepFailureReleaseTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnStaleCrossCellSib2GuardTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnGnbRrcDrbidQfiMappingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHoNonContiguousQfiDrbTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnChoEmptyOrRestrictedCancelTestCase(), Duration::QUICK);
    }
};

static NrNtnChoGroupHoTestSuite g_nrNtnChoGroupHoTestSuite;

} // namespace
