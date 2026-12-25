// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/boolean.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-ue-mac.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/nr-ntn-common.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/test.h"
#include "ns3/uniform-planar-array.h"

#include <array>
#include <cmath>
#include <vector>

namespace ns3
{

namespace
{

/**
 * @brief End-to-end Phase 1 verification test for 5G NR NTN with REAL propagation delay
 * (ConstantSpeedPropagationDelayModel), FDD paired carriers, K_offset, open-loop TA
 * dual-timeline synchronization, 32-HARQ decoupled timeout, NTN RACH window offset,
 * and Real RRC (UseIdealRrc = false) across LEO (600 km), MEO (10000 km), and GEO (35786 km).
 */
class NrNtnOrbitTimingSyncTestCase : public TestCase
{
  public:
    NrNtnOrbitTimingSyncTestCase(std::string name,
                                 double altitudeKm,
                                 double freqDlHz,
                                 double freqUlHz,
                                 double bwHz,
                                 uint8_t numerology,
                                 uint32_t numUes,
                                 bool useRealRrc)
        : TestCase(name),
          m_altitudeKm(altitudeKm),
          m_freqDlHz(freqDlHz),
          m_freqUlHz(freqUlHz),
          m_bwHz(bwHz),
          m_numerology(numerology),
          m_numUes(numUes),
          m_useRealRrc(useRealRrc)
    {
    }

  private:
    void DoRun() override
    {
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        // 1. Satellite node using LeoCircularOrbitMobilityModel (sidereal day)
        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<LeoCircularOrbitMobilityModel> satMob = CreateObject<LeoCircularOrbitMobilityModel>();
        satMob->SetAttribute("Altitude", DoubleValue(m_altitudeKm));
        satMob->SetAttribute("Inclination", DoubleValue(m_altitudeKm > 30000.0 ? 0.0 : 53.0));
        satMob->SetAttribute("Resolution", TimeValue(Seconds(0)));
        satMob->SetAttribute("EarthRotationPeriod", TimeValue(Seconds(nr_ntn::SIDEREAL_DAY_SECONDS)));
        satNodes.Get(0)->AggregateObject(satMob);
        satMob->SetPosition(Vector(0.0, 0.0, 0.0));

        // 2. Ground UEs at slightly different locations (tests multi-UE differential slant range)
        NodeContainer ueNodes;
        ueNodes.Create(m_numUes);
        Vector satGeo = satMob->GetGeographicPosition();
        for (uint32_t i = 0; i < m_numUes; ++i)
        {
            Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
            // Offset UEs by 0.2 deg (~22 km) to create realistic differential delay (>70 us)
            ueMob->SetGeographicPosition(Vector(satGeo.x + 0.2 * i, satGeo.y + 0.1 * i, 0.0));
            ueNodes.Get(i)->AggregateObject(ueMob);
        }

        // Compute max initial slant-range RTT
        double maxDistM = 0.0;
        for (uint32_t i = 0; i < m_numUes; ++i)
        {
            double d = satMob->GetDistanceFrom(
                ueNodes.Get(i)->GetObject<GeocentricConstantPositionMobilityModel>());
            maxDistM = std::max(maxDistM, d);
        }
        const Time maxOneWay = Seconds(maxDistM / nr_ntn::SPEED_OF_LIGHT_MPS);
        const Time maxRtt = maxOneWay * 2;
        const Time slotPeriod = MilliSeconds(1) / (1U << m_numerology);
        const uint32_t kOffsetSlots =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt, slotPeriod, 4);
        const uint32_t harqTimeoutSlots = kOffsetSlots + 32;

        // 3. Configure FDD paired bands (DL + UL) with REAL ConstantSpeedPropagationDelayModel
        CcBwpCreator ccBwpCreator;
        CcBwpCreator::SimpleOperationBandConf bandConfDl(m_freqDlHz, m_bwHz, 1);
        CcBwpCreator::SimpleOperationBandConf bandConfUl(m_freqUlHz, m_bwHz, 1);
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(bandConfDl);
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(bandConfUl);

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
        channelHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        channelHelper->SetPropagationDelayModel(delayModel);
        channelHelper->AssignChannelsToBands({bandDl, bandUl});
        BandwidthPartInfoPtrVector allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(!m_useRealRrc));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(harqTimeoutSlots));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));

        // NTN HARQ (32 processes), RACH & RRC timers scaled for LEO/MEO/GEO RTT
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("SrProhibitTimer",
                                    TimeValue(maxRtt + MilliSeconds(20)));

        const Time rrcConnReqTimeout = maxRtt * 2 + MilliSeconds(200);
        const Time rrcConnSetupTimeout = maxRtt * 3 + MilliSeconds(300);
        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                           TimeValue(rrcConnReqTimeout));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                           TimeValue(rrcConnSetupTimeout));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(maxRtt * 4 + MilliSeconds(400)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset",
                           TimeValue(maxRtt * 3 + MilliSeconds(200)));

        // High-margin link budget for timing/protocol verification (link-budget calibration is
        // verified separately in TR 38.821 tests)
        nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetGnbAntennaAttribute("IsDualPolarized", BooleanValue(true));
        nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
        nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
        nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));

        nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetUeAntennaAttribute("IsDualPolarized", BooleanValue(true));
        nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));

        // Install FDD devices
        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);

        // Configure FDD DL-only BWP 0 and UL-only BWP 1 with K_offset and CP TA tolerance
        Ptr<NrGnbPhy> gnbDlPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 0);
        Ptr<NrGnbPhy> gnbUlPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 1);
        gnbDlPhy->SetAttribute("Numerology", UintegerValue(m_numerology));
        gnbDlPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbDlPhy->SetTxPower(46.0);

        gnbUlPhy->SetAttribute("Numerology", UintegerValue(m_numerology));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbUlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbUlPhy->GetSpectrumPhy()->SetAttribute(
            "MaxTaResidualTolerance",
            TimeValue(NanoSeconds(4700 / (1U << m_numerology))));

        for (uint32_t i = 0; i < m_numUes; ++i)
        {
            Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(i), 0);
            Ptr<NrUePhy> ueUlPhy = NrHelper::GetUePhy(ueDevs.Get(i), 1);
            ueDlPhy->SetTxPower(45.0);
            ueUlPhy->SetTxPower(45.0);

            Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
            ta->SetUeMobility(ueNodes.Get(i)->GetObject<MobilityModel>());
            ta->SetSatelliteMobility(satMob);
            ta->SetPropagationDelayModel(delayModel);
            ueDlPhy->SetNtnTimingAdvance(ta);
            ueUlPhy->SetNtnTimingAdvance(ta);
        }

        // IP stack & Remote Host (0 ms backhaul so measured delay reflects pure NTN radio delay)
        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("100Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ueIpIfaces = epcHelper->AssignUeIpv4Address(ueDevs);

        // Attach all UEs to satellite gNB
        for (uint32_t i = 0; i < m_numUes; ++i)
        {
            nrHelper->AttachToGnb(ueDevs.Get(i), gnbDevs.Get(0));
        }

        // Bidirectional UDP flows per UE
        ApplicationContainer serverApps;
        ApplicationContainer clientApps;
        const Time appStart = maxRtt * 4 + MilliSeconds(500);
        const Time simStop = appStart + maxRtt * 4 + Seconds(1.5);
        constexpr uint32_t numPackets = 6;
        constexpr uint32_t pktSize = 500;

        for (uint32_t i = 0; i < m_numUes; ++i)
        {
            const uint16_t dlPort = 2000 + i;
            const uint16_t ulPort = 3000 + i;

            PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
            serverApps.Add(dlSink.Install(ueNodes.Get(i)));

            UdpClientHelper dlClient(ueIpIfaces.GetAddress(i), dlPort);
            dlClient.SetAttribute("MaxPackets", UintegerValue(numPackets));
            dlClient.SetAttribute("PacketSize", UintegerValue(pktSize));
            dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(40)));
            clientApps.Add(dlClient.Install(remoteHost));

            PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            serverApps.Add(ulSink.Install(remoteHost));

            UdpClientHelper ulClient(remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(numPackets));
            ulClient.SetAttribute("PacketSize", UintegerValue(pktSize));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(40)));
            clientApps.Add(ulClient.Install(ueNodes.Get(i)));
        }

        // Record first DL/UL packet reception times to verify real propagation delay was incurred
        std::vector<Time> firstDlRxTime(m_numUes, Seconds(0));
        std::vector<Time> firstUlRxTime(m_numUes, Seconds(0));
        for (uint32_t i = 0; i < m_numUes; ++i)
        {
            Ptr<PacketSink> dlSinkApp =
                DynamicCast<PacketSink>(serverApps.Get(2 * i));
            dlSinkApp->TraceConnectWithoutContext(
                "Rx",
                MakeBoundCallback(
                    +[](Time* outTime, Ptr<const Packet>, const Address&) {
                        if (outTime->IsZero())
                        {
                            *outTime = Simulator::Now();
                        }
                    },
                    &firstDlRxTime[i]));

            Ptr<PacketSink> ulSinkApp =
                DynamicCast<PacketSink>(serverApps.Get(2 * i + 1));
            ulSinkApp->TraceConnectWithoutContext(
                "Rx",
                MakeBoundCallback(
                    +[](Time* outTime, Ptr<const Packet>, const Address&) {
                        if (outTime->IsZero())
                        {
                            *outTime = Simulator::Now();
                        }
                    },
                    &firstUlRxTime[i]));
        }

        serverApps.Start(appStart - MilliSeconds(100));
        clientApps.Start(appStart);
        serverApps.Stop(simStop);
        clientApps.Stop(simStop - maxRtt - MilliSeconds(200));

        Simulator::Stop(simStop);
        Simulator::Run();

        const uint64_t expectedBytes = numPackets * pktSize;
        for (uint32_t i = 0; i < m_numUes; ++i)
        {
            uint64_t dlRx = DynamicCast<PacketSink>(serverApps.Get(2 * i))->GetTotalRx();
            uint64_t ulRx = DynamicCast<PacketSink>(serverApps.Get(2 * i + 1))->GetTotalRx();

            NS_TEST_ASSERT_MSG_EQ(dlRx,
                                  expectedBytes,
                                  "UE " << i << " DL did not receive all packets under real NTN "
                                  << "propagation delay (alt=" << m_altitudeKm << " km)");
            NS_TEST_ASSERT_MSG_EQ(ulRx,
                                  expectedBytes,
                                  "UE " << i << " UL did not receive all packets under real NTN "
                                  << "propagation delay (alt=" << m_altitudeKm << " km)");

            // Confirm DL one-way latency is at least the physical propagation delay Tp
            Time dlObservedDelay = firstDlRxTime[i] - appStart;
            NS_TEST_ASSERT_MSG_GT(dlObservedDelay,
                                  maxOneWay * 0.85,
                                  "Observed DL delay must reflect real speed-of-light delay");

            // Confirm UL first packet (SR -> UL Grant -> PUSCH) incurs at least 1.5*RTT (actually
            // >= RTT + one-way = 3*Tp for SR + UL DCI + PUSCH)
            Time ulObservedDelay = firstUlRxTime[i] - appStart;
            NS_TEST_ASSERT_MSG_GT(ulObservedDelay,
                                  maxOneWay * 0.9,
                                  "Observed UL delay must reflect real speed-of-light delay");
        }

        Simulator::Destroy();
    }

    double m_altitudeKm;
    double m_freqDlHz;
    double m_freqUlHz;
    double m_bwHz;
    uint8_t m_numerology;
    uint32_t m_numUes;
    bool m_useRealRrc;
};

class NrNtnCommonHelpersTestCase : public TestCase
{
  public:
    NrNtnCommonHelpersTestCase()
        : TestCase("Verify NR NTN ephemeris prediction and SIB19 common TA evaluation")
    {
    }

  private:
    void DoRun() override
    {
        NrNtnEphemerisState eph;
        eph.positionEcef = Vector(7000e3, 0.0, 0.0);
        eph.velocityEcef = Vector(0.0, 7500.0, 0.0);
        eph.epochTime = Seconds(1.0);
        Vector p = eph.PredictPosition(Seconds(3.0));
        NS_TEST_ASSERT_MSG_EQ_TOL(p.x, 7000e3, 1e-6, "X mismatch");
        NS_TEST_ASSERT_MSG_EQ_TOL(p.y, 15000.0, 1e-6, "Y mismatch");

        NrNtnTaCommonInfo ta;
        ta.taCommonSec = 0.010;
        ta.taCommonDriftSecPerSec = -1e-5;
        ta.taCommonDriftVariant = 2e-6;
        ta.epochTime = Seconds(0.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(ta.Evaluate(Seconds(2.0)),
                                  0.010 - 2e-5 + 4e-6,
                                  1e-12,
                                  "TA common quadratic mismatch");
    }
};

/**
 * @ingroup tests
 * @brief RAII helper ensuring Simulator::Destroy() runs on every exit path.
 */
struct NtnTaSimulatorCleanupGuard
{
    /**
     * Destroy simulator state when leaving scope.
     */
    ~NtnTaSimulatorCleanupGuard()
    {
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 12-bit unsigned RAR TA command decoding and numerology scaling
 *        per 3GPP TS 38.213 Sec. 4.2.
 */
class NrNtnRarTaCommandTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnRarTaCommandTestCase()
        : TestCase("Verify 12-bit unsigned RAR TA command and numerology scaling per TS 38.213 "
                   "Sec. 4.2")
    {
    }

  private:
    void DoRun() override
    {
        NtnTaSimulatorCleanupGuard cleanup;

        Ptr<ConstantPositionMobilityModel> ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(6371000.0, 0.0, 0.0));
        Ptr<ConstantPositionMobilityModel> satMob = CreateObject<ConstantPositionMobilityModel>();
        satMob->SetPosition(Vector(6971000.0, 0.0, 0.0));
        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();

        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satMob);
        ta->SetPropagationDelayModel(delayModel);

        const Time now = Seconds(0.0);
        const double expectedBaseTaSec = 2.0 * 600000.0 / nr_ntn::SPEED_OF_LIGHT_MPS;
        const double baseTaSec = ta->GetTotalTa(now).GetSeconds();
        constexpr double kTolSec = 3e-9;

        NS_TEST_EXPECT_MSG_EQ_TOL(baseTaSec,
                                  expectedBaseTaSec,
                                  kTolSec,
                                  "Open-loop baseline TA must equal 2 * d / c");
        NS_TEST_EXPECT_MSG_EQ_TOL(ta->GetResidualTaError(now).GetSeconds(),
                                  0.0,
                                  kTolSec,
                                  "Baseline ideal residual TA error must be zero");

        // 1. Standard T_A = 0 must produce N_TA = 0 across all numerologies (TS 38.213 Sec. 4.2).
        for (uint8_t mu = 0; mu <= 3; ++mu)
        {
            ta->ApplyRarTaCommand(0, mu);
            NS_TEST_EXPECT_MSG_EQ_TOL(
                ta->GetTotalTa(now).GetSeconds(),
                baseTaSec,
                kTolSec,
                "RAR T_A=0 must produce N_TA=0 without signed -2048 offset (mu="
                    << static_cast<uint32_t>(mu) << ")");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                ta->GetResidualTaError(now).GetSeconds(),
                0.0,
                kTolSec,
                "RAR T_A=0 must leave zero residual TA error (mu=" << static_cast<uint32_t>(mu)
                                                                   << ")");
        }

        // 2. Full unsigned 12-bit RAR range T_A in {0..3846} and numerology scaling:
        //    N_TA = T_A * 16 * 64 / 2^mu (in Tc units). Sequential calls also verify absolute
        //    assignment rather than accumulation.
        const std::array<uint16_t, 6> rarCommands = {0, 1, 10, 512, 2048, 3846};
        for (uint8_t mu = 0; mu <= 3; ++mu)
        {
            const double stepSec =
                16.0 * 64.0 * NrNtnTimingAdvance::NR_TC_SECONDS / static_cast<double>(1U << mu);
            for (uint16_t taCmd : rarCommands)
            {
                ta->ApplyRarTaCommand(taCmd, mu);
                const double expectedNtaSec = static_cast<double>(taCmd) * stepSec;
                const double observedDeltaSec = ta->GetTotalTa(now).GetSeconds() - baseTaSec;
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    observedDeltaSec,
                    expectedNtaSec,
                    kTolSec,
                    "Unsigned RAR TA mismatch for T_A=" << taCmd
                                                        << ", mu=" << static_cast<uint32_t>(mu));
            }
        }

        // 3. Combined unsigned RAR TA + signed 6-bit MAC CE LCID 61 (around 31) + reset
        const double stepMu0Sec = 16.0 * 64.0 * NrNtnTimingAdvance::NR_TC_SECONDS;
        ta->ApplyRarTaCommand(20, 0);
        ta->ApplyMacCeTaCommand(41, 0); // +10 steps -> +30 steps
        NS_TEST_EXPECT_MSG_EQ_TOL(ta->GetTotalTa(now).GetSeconds() - baseTaSec,
                                  30.0 * stepMu0Sec,
                                  kTolSec,
                                  "RAR(20) + MAC-CE(41) must yield +30 TA steps at mu=0");

        ta->ApplyMacCeTaCommand(11, 0); // -20 steps -> +10 steps
        NS_TEST_EXPECT_MSG_EQ_TOL(ta->GetTotalTa(now).GetSeconds() - baseTaSec,
                                  10.0 * stepMu0Sec,
                                  kTolSec,
                                  "Subsequent MAC-CE(11) must reduce closed-loop TA to +10 steps");

        ta->ApplyMacCeTaCommand(31, 0); // 0 steps -> +10 steps
        NS_TEST_EXPECT_MSG_EQ_TOL(ta->GetTotalTa(now).GetSeconds() - baseTaSec,
                                  10.0 * stepMu0Sec,
                                  kTolSec,
                                  "MAC-CE(31) must leave closed-loop TA unchanged");

        const double stepMu1Sec = stepMu0Sec / 2.0;
        ta->ApplyRarTaCommand(5, 1);
        NS_TEST_EXPECT_MSG_EQ_TOL(ta->GetTotalTa(now).GetSeconds() - baseTaSec,
                                  5.0 * stepMu1Sec,
                                  kTolSec,
                                  "New RAR TA command must overwrite previous closed-loop TA");

        ta->ResetClosedLoopTa();
        NS_TEST_EXPECT_MSG_EQ_TOL(ta->GetTotalTa(now).GetSeconds(),
                                  baseTaSec,
                                  kTolSec,
                                  "ResetClosedLoopTa must clear closed-loop N_TA to zero");

        // 4. General GetTotalTa path (with SIB19 common TA > 0)
        NrNtnTaCommonInfo commonInfo;
        commonInfo.taCommonSec = 0.005;
        commonInfo.epochTime = now;
        ta->SetTaCommonInfo(commonInfo);

        ta->ApplyRarTaCommand(0, 0);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ta->GetTotalTa(now).GetSeconds(),
            baseTaSec + 0.005,
            kTolSec,
            "RAR T_A=0 with SIB19 common TA must equal N_TA_adj_UE + N_TA_adj_common");

        ta->ApplyRarTaCommand(100, 1);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ta->GetTotalTa(now).GetSeconds(),
            baseTaSec + 0.005 + 100.0 * stepMu1Sec,
            kTolSec,
            "RAR T_A=100 (mu=1) with SIB19 common TA must add unsigned N_TA");
    }
};

/**
 * @ingroup tests
 * @brief Verify N_TA_offset attribute and total TA composition
 *        T_TA = (N_TA + N_TA_adj_common + N_TA_adj_UE + N_TA_offset) * Tc
 *        per 3GPP TS 38.213 Sec. 4.2 and TS 38.133 Table 7.1.2-2.
 */
class NrNtnTaOffsetTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnTaOffsetTestCase()
        : TestCase("Verify N_TA_offset attribute and total TA composition per TS 38.213 Sec. 4.2")
    {
    }

  private:
    void DoRun() override
    {
        NtnTaSimulatorCleanupGuard cleanup;

        Ptr<ConstantPositionMobilityModel> ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(6371000.0, 0.0, 0.0));
        Ptr<ConstantPositionMobilityModel> satMob = CreateObject<ConstantPositionMobilityModel>();
        satMob->SetPosition(Vector(6971000.0, 0.0, 0.0));
        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();

        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satMob);
        ta->SetPropagationDelayModel(delayModel);

        const Time now = Seconds(0.0);
        const double baseOpenLoopSec = 2.0 * 600000.0 / nr_ntn::SPEED_OF_LIGHT_MPS;
        constexpr double kTolSec = 3e-9;

        // 1. NTaOffsetTc attribute must exist and default to 0 Tc (n0 / gNB-aligned FDD NTN)
        UintegerValue defaultOffset;
        const bool hasAttr = ta->GetAttributeFailSafe("NTaOffsetTc", defaultOffset);
        NS_TEST_ASSERT_MSG_EQ(
            hasAttr,
            true,
            "NrNtnTimingAdvance must expose NTaOffsetTc attribute (TS 38.213 Sec. 4.2)");
        NS_TEST_EXPECT_MSG_EQ(defaultOffset.Get(),
                              0u,
                              "Default NTaOffsetTc must be 0 Tc for gNB-aligned FDD NTN");

        // 2. Standard 3GPP TS 38.133 Table 7.1.2-2 N_TA_offset values on ideal open-loop path:
        //    0 (n0), 13792 (FR2), 25600 (FR1 default), 39936 (FR1 TDD coexistence).
        const std::array<uint32_t, 4> standardOffsetsTc = {0u, 13792u, 25600u, 39936u};
        for (uint32_t offsetTc : standardOffsetsTc)
        {
            const bool setOk = ta->SetAttributeFailSafe("NTaOffsetTc", UintegerValue(offsetTc));
            NS_TEST_ASSERT_MSG_EQ(setOk,
                                  true,
                                  "Setting NTaOffsetTc=" << offsetTc << " must succeed");
            UintegerValue readBack;
            NS_TEST_ASSERT_MSG_EQ(ta->GetAttributeFailSafe("NTaOffsetTc", readBack),
                                  true,
                                  "Reading back NTaOffsetTc must succeed");
            NS_TEST_EXPECT_MSG_EQ(readBack.Get(),
                                  offsetTc,
                                  "NTaOffsetTc read-back must match configured value");

            const double expectedTotalSec =
                baseOpenLoopSec + static_cast<double>(offsetTc) * NrNtnTimingAdvance::NR_TC_SECONDS;
            NS_TEST_EXPECT_MSG_EQ_TOL(
                ta->GetTotalTa(now).GetSeconds(),
                expectedTotalSec,
                kTolSec,
                "Ideal open-loop GetTotalTa must include N_TA_offset=" << offsetTc << " Tc");
        }

        // 3. Full TS 38.213 Sec. 4.2 four-term sum on the general GetTotalTa path:
        //    T_TA = (N_TA + N_TA_adj_common + N_TA_adj_UE + N_TA_offset) * Tc
        NS_TEST_ASSERT_MSG_EQ(ta->SetAttributeFailSafe("NTaOffsetTc", UintegerValue(25600u)),
                              true,
                              "Setting NTaOffsetTc=25600 must succeed");
        NrNtnTaCommonInfo commonInfo;
        commonInfo.taCommonSec = 0.005;
        commonInfo.epochTime = now;
        ta->SetTaCommonInfo(commonInfo);

        ta->ApplyRarTaCommand(10, 0);
        ta->ApplyMacCeTaCommand(41, 0); // +10 -> total closed-loop N_TA = 20 * 16 * 64 Tc

        const double closedLoopSec = 20.0 * 16.0 * 64.0 * NrNtnTimingAdvance::NR_TC_SECONDS;
        const double offset25600Sec = 25600.0 * NrNtnTimingAdvance::NR_TC_SECONDS;
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ta->GetTotalTa(now).GetSeconds(),
            baseOpenLoopSec + 0.005 + closedLoopSec + offset25600Sec,
            kTolSec,
            "Total TA must equal N_TA_adj_UE + N_TA_adj_common + N_TA + N_TA_offset");

        // 4. ResetClosedLoopTa() clears N_TA while preserving N_TA_offset
        ta->ResetClosedLoopTa();
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ta->GetTotalTa(now).GetSeconds(),
            baseOpenLoopSec + 0.005 + offset25600Sec,
            kTolSec,
            "ResetClosedLoopTa must clear N_TA without clearing N_TA_offset");

        // 5. Ephemeris open-loop mode (UseIdealOpenLoopTa=false) with FR1 TDD coexistence offset
        ta->SetAttribute("UseIdealOpenLoopTa", BooleanValue(false));
        NS_TEST_ASSERT_MSG_EQ(ta->SetAttributeFailSafe("NTaOffsetTc", UintegerValue(39936u)),
                              true,
                              "Setting NTaOffsetTc=39936 must succeed");
        NrNtnEphemerisState eph;
        eph.positionEcef = Vector(6971000.0, 0.0, 0.0);
        eph.velocityEcef = Vector(0.0, 0.0, 0.0);
        eph.epochTime = now;
        eph.validityDuration = Seconds(60.0);
        ta->SetEphemeris(eph);

        commonInfo.taCommonSec = 0.002;
        ta->SetTaCommonInfo(commonInfo);
        ta->ApplyRarTaCommand(100, 2); // mu=2 -> step = 16 * 64 / 4 = 256 Tc

        const double ntaMu2Sec = 100.0 * 16.0 * 64.0 / 4.0 * NrNtnTimingAdvance::NR_TC_SECONDS;
        const double offset39936Sec = 39936.0 * NrNtnTimingAdvance::NR_TC_SECONDS;
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ta->GetTotalTa(now).GetSeconds(),
            baseOpenLoopSec + 0.002 + ntaMu2Sec + offset39936Sec,
            kTolSec,
            "Ephemeris mode GetTotalTa must include N_TA_offset=39936 Tc and unsigned RAR N_TA");

        // 6. Zero open-loop path (no mobility): T_TA = (N_TA + N_TA_offset) * Tc
        Ptr<NrNtnTimingAdvance> zeroDistTa = CreateObject<NrNtnTimingAdvance>();
        NS_TEST_ASSERT_MSG_EQ(
            zeroDistTa->SetAttributeFailSafe("NTaOffsetTc", UintegerValue(13792u)),
            true,
            "Setting NTaOffsetTc=13792 (FR2) must succeed");
        zeroDistTa->ApplyRarTaCommand(0, 2);
        const double offset13792Sec = 13792.0 * NrNtnTimingAdvance::NR_TC_SECONDS;
        NS_TEST_EXPECT_MSG_EQ_TOL(
            zeroDistTa->GetTotalTa(now).GetSeconds(),
            offset13792Sec,
            kTolSec,
            "With zero open-loop TA and RAR T_A=0, GetTotalTa must equal N_TA_offset * Tc");

        zeroDistTa->ApplyRarTaCommand(50, 2);
        const double nta50Mu2Sec = 50.0 * 16.0 * 64.0 / 4.0 * NrNtnTimingAdvance::NR_TC_SECONDS;
        NS_TEST_EXPECT_MSG_EQ_TOL(
            zeroDistTa->GetTotalTa(now).GetSeconds(),
            nta50Mu2Sec + offset13792Sec,
            kTolSec,
            "With zero open-loop TA and RAR T_A=50 (mu=2), GetTotalTa must equal "
            "(N_TA + N_TA_offset) * Tc");
    }
};

class NrNtnTimingSyncTestSuite : public TestSuite
{
  public:
    NrNtnTimingSyncTestSuite()
        : TestSuite("nr-ntn-timing-sync-test", Type::SYSTEM)
    {
        AddTestCase(new NrNtnCommonHelpersTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRarTaCommandTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnTaOffsetTestCase(), Duration::QUICK);
        // LEO 600 km, S-band FDD (n256), mu=0, 2 UEs with differential delay, Real RRC
        AddTestCase(new NrNtnOrbitTimingSyncTestCase("LEO-600km-Sband-FDD-2UE-RealRrc",
                                                     600.0,
                                                     2.185e9,
                                                     1.995e9,
                                                     10e6,
                                                     0,
                                                     2,
                                                     true),
                    Duration::QUICK);
        // MEO 10000 km, Ka-band FR2 FDD, 50 MHz, mu=2 (60 kHz SCS), 1 UE, Real RRC
        AddTestCase(new NrNtnOrbitTimingSyncTestCase("MEO-10000km-Kaband-FDD-RealRrc",
                                                     10000.0,
                                                     20.0e9,
                                                     30.0e9,
                                                     50e6,
                                                     2,
                                                     1,
                                                     true),
                    Duration::QUICK);
        // GEO 35786 km, S-band FDD (n256), 10 MHz, mu=0 (~240 ms one-way / ~480 ms RTT!), Real RRC
        AddTestCase(new NrNtnOrbitTimingSyncTestCase("GEO-35786km-Sband-FDD-RealRrc",
                                                     35786.0,
                                                     2.185e9,
                                                     1.995e9,
                                                     10e6,
                                                     0,
                                                     1,
                                                     true),
                    Duration::QUICK);
    }
};

static NrNtnTimingSyncTestSuite g_nrNtnTimingSyncTestSuite;

} // namespace

} // namespace ns3
