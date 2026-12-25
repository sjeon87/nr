// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-ntn-cho-algorithm.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-rrc-sap.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/test.h"

#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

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

    void SendRrcConnectionReconfiguration(uint16_t rnti, RrcConnectionReconfiguration msg) override
    {
        if (msg.haveMobilityControlInfo)
        {
            ++reactiveHoCmdCount;
        }
        else
        {
            ++nonHoReconfigCount;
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
    std::vector<uint16_t> cellIds;           ///< Cell ID per satellite index
    std::vector<Ptr<GeocentricEcefMobilityModel>> satMobs; ///< Satellite ECEF mobility models
};

/**
 * @ingroup tests
 * @brief Build a deterministic multi-satellite NTN scenario configured with NrNtnChoAlgorithm.
 *
 * @param satGeoPositions Geographic positions (lat [deg], lon [deg], alt [m]) for each satellite.
 * @param ueGeoPos Initial geographic position (lat [deg], lon [deg], alt [m]) of the UE.
 * @param triggerModeName 3GPP TriggerMode enum string ("CondEventT1", "CondEventD1", "HybridA3Ntn").
 * @param isotropic1x1 If true, use 1x1 isotropic arrays so equidistant cells have zero angular bias.
 * @param measFilterPeriod UE PHY L1 measurement report interval.
 * @return Populated NtnChoScenario with UE attached to satellite 0 and X2 enabled between all sats.
 */
NtnChoScenario
BuildNtnChoScenario(const std::vector<Vector>& satGeoPositions,
                    const Vector& ueGeoPos,
                    const std::string& triggerModeName,
                    bool isotropic1x1 = false,
                    Time measFilterPeriod = MilliSeconds(200))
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

    s.ueNodes.Create(1);
    s.ueMob = CreateObject<GeocentricEcefMobilityModel>();
    s.ueMob->SetGeographicPosition(ueGeoPos);
    s.ueNodes.Get(0)->AggregateObject(s.ueMob);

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
    s.nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
    s.nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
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

    s.ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));
    s.ueTa = CreateObject<NrNtnTimingAdvance>();
    s.ueTa->SetUeMobility(s.ueMob);
    s.ueTa->SetSatelliteMobility(s.satMobs[0]);
    s.ueTa->SetPropagationDelayModel(delayModel);
    s.ueDev->GetPhy(0)->SetNtnTimingAdvance(s.ueTa);
    s.ueDev->GetPhy(1)->SetNtnTimingAdvance(s.ueTa);

    InternetStackHelper internet;
    internet.Install(s.ueNodes);
    s.epcHelper->AssignUeIpv4Address(s.ueDevs);
    s.nrHelper->AttachToGnb(s.ueDevs.Get(0), s.gnbDevs.Get(0));

    for (uint32_t i = 0; i < s.gnbDevs.GetN(); ++i)
    {
        s.cellIds.push_back(DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(i))->GetCellId());
    }

    PointerValue pv;
    s.gnbDevs.Get(0)->GetAttribute("NrHandoverAlgorithm", pv);
    s.srcChoAlg = pv.Get<NrNtnChoAlgorithm>();
    return s;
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
    }
};

static NrNtnChoGroupHoTestSuite g_nrNtnChoGroupHoTestSuite;

} // namespace
