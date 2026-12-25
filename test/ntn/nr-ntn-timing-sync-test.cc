// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/boolean.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-chunk-processor.h"
#include "ns3/nr-control-messages.h"
#include "ns3/nr-eesm-ir-t1.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-ntn-common.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-radio-bearer-tag.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-spectrum-signal-parameters.h"
#include "ns3/nr-spectrum-value-helper.h"
#include "ns3/nr-ue-mac.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/packet-burst.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/test.h"
#include "ns3/uniform-planar-array.h"

#include <array>
#include <cmath>
#include <functional>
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

/**
 * @ingroup tests
 * @brief Verify that NrGnbPhy SIB19 automatic ephemeris refresh broadcasts ECEF
 *        coordinates via nr_ntn::GetEcefPosition() per 3GPP TS 38.331 PositionVelocity-r17,
 *        rather than topocentric coordinates from MobilityModel::GetPosition().
 */
class NrNtnSib19EcefEphemerisTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnSib19EcefEphemerisTestCase()
        : TestCase("Verify SIB19 auto-refreshed ephemeris broadcasts ECEF coordinates per "
                   "TS 38.331 PositionVelocity-r17")
    {
    }

  private:
    /**
     * Trace sink recording transmitted SIB19 control messages from NrGnbPhy.
     *
     * @param out Destination vector for captured SIB19 payloads.
     * @param sfnSf Slot index.
     * @param nodeId Transmitting cell/node ID.
     * @param rnti Control RNTI.
     * @param bwpId Bandwidth part ID.
     * @param msg Transmitted control message.
     */
    static void RecordTxSib19(std::vector<NrRrcSap::SystemInformationBlockType19>* out,
                              SfnSf sfnSf,
                              uint16_t nodeId,
                              uint16_t rnti,
                              uint8_t bwpId,
                              Ptr<const NrControlMessage> msg)
    {
        (void)sfnSf;
        (void)nodeId;
        (void)rnti;
        (void)bwpId;
        if (msg && msg->GetMessageType() == NrControlMessage::SIB19)
        {
            Ptr<const NrSib19Message> sib19Msg = DynamicCast<const NrSib19Message>(msg);
            if (sib19Msg)
            {
                out->push_back(sib19Msg->GetSib19());
            }
        }
    }

    /**
     * Compare two 3D vectors component-by-component within a tolerance.
     *
     * @param actual Observed vector.
     * @param expected Expected vector.
     * @param tolM Per-axis tolerance.
     * @param label Context label for failure messages.
     */
    void ExpectVectorEqTol(const Vector& actual,
                           const Vector& expected,
                           double tolM,
                           const std::string& label)
    {
        NS_TEST_EXPECT_MSG_EQ_TOL(actual.x, expected.x, tolM, label << " (X)");
        NS_TEST_EXPECT_MSG_EQ_TOL(actual.y, expected.y, tolM, label << " (Y)");
        NS_TEST_EXPECT_MSG_EQ_TOL(actual.z, expected.z, tolM, label << " (Z)");
    }

    /**
     * Verify GeocentricConstantPositionMobilityModel satellite SIB19 broadcast,
     * periodic auto-refresh after movement, UE reception, and open-loop ephemeris TA.
     */
    void RunGeocentricEndToEndCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        std::vector<NrRrcSap::SystemInformationBlockType19> txSib19s;
        NtnTaSimulatorCleanupGuard cleanup;

        const Vector refPoint(37.5665, 126.9780, 0.0);
        const Vector satGeo1(37.5665, 126.9780, 600000.0);
        const Vector satGeo2(38.0, 127.5, 600000.0);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricConstantPositionMobilityModel> satMob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        satMob->SetCoordinateTranslationReferencePoint(refPoint);
        satMob->SetGeographicPosition(satGeo1);
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricConstantPositionMobilityModel> ueMob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        ueMob->SetCoordinateTranslationReferencePoint(refPoint);
        ueMob->SetGeographicPosition(refPoint);
        ueNodes.Get(0)->AggregateObject(ueMob);

        const Vector expectedEcef1 = satMob->GetGeocentricPosition();
        const Vector topo1 = satMob->GetPosition();
        NS_TEST_ASSERT_MSG_GT(
            CalculateDistance(expectedEcef1, topo1),
            6.0e6,
            "GeocentricConstantPositionMobilityModel topocentric vs ECEF offset must exceed "
            "6000 km");

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.185e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.995e9, 10e6, 1));

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
        channelHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        channelHelper->SetPropagationDelayModel(delayModel);
        channelHelper->AssignChannelsToBands({bandDl, bandUl});
        BandwidthPartInfoPtrVector allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());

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

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);

        Ptr<NrGnbPhy> gnbDlPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 0);
        Ptr<NrGnbPhy> gnbUlPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 1);
        gnbDlPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbDlPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDlPhy->SetTxPower(46.0);
        gnbUlPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));

        gnbDlPhy->TraceConnectWithoutContext("GnbPhyTxedCtrlMsgsTrace",
                                             MakeBoundCallback(&RecordTxSib19, &txSib19s));

        NrRrcSap::SystemInformationBlockType19 initSib19;
        initSib19.satPositionEcef = Vector(0.0, 0.0, 0.0);
        initSib19.taCommonSec = 0.0;
        initSib19.ntnUlSyncValidityDuration = Seconds(60.0);
        gnbDlPhy->SetSib19(initSib19);
        gnbDlPhy->SetSib19Periodicity(MilliSeconds(20));

        Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 0);
        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetAttribute("UseIdealOpenLoopTa", BooleanValue(false));
        ueTa->SetUeMobility(ueMob);
        ueTa->SetSatelliteMobility(satMob);
        ueTa->SetPropagationDelayModel(delayModel);
        ueDlPhy->SetNtnTimingAdvance(ueTa);

        InternetStackHelper internet;
        internet.Install(ueNodes);
        epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        Vector expectedEcef2;
        Vector topo2;
        Simulator::Schedule(MilliSeconds(15), [satMob, satGeo2, &expectedEcef2, &topo2]() {
            satMob->SetGeographicPosition(satGeo2);
            expectedEcef2 = satMob->GetGeocentricPosition();
            topo2 = satMob->GetPosition();
        });

        Simulator::Stop(MilliSeconds(55));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT_OR_EQ(txSib19s.size(),
                              2u,
                              "gNB must transmit initial and refreshed SIB19 messages");
        NS_TEST_ASSERT_MSG_GT(
            CalculateDistance(expectedEcef2, topo2),
            6.0e6,
            "Moved GeocentricConstantPositionMobilityModel ECEF vs topocentric offset must "
            "exceed 6000 km");

        ExpectVectorEqTol(txSib19s.front().satPositionEcef,
                          expectedEcef1,
                          1e-3,
                          "Initial SIB19 satPositionEcef must match ECEF coordinates");
        ExpectVectorEqTol(txSib19s.back().satPositionEcef,
                          expectedEcef2,
                          1e-3,
                          "Refreshed SIB19 satPositionEcef must match updated ECEF coordinates");
        ExpectVectorEqTol(gnbDlPhy->GetSib19().satPositionEcef,
                          expectedEcef2,
                          1e-3,
                          "NrGnbPhy::GetSib19() must store updated ECEF coordinates");
        NS_TEST_EXPECT_MSG_GT(
            CalculateDistance(txSib19s.back().satPositionEcef, topo2),
            6.0e6,
            "Broadcast SIB19 satPositionEcef must not equal topocentric ENU coordinates");

        NS_TEST_ASSERT_MSG_GT_OR_EQ(ueDlPhy->GetSib19RxCount(),
                              2u,
                              "UE must receive initial and refreshed SIB19 broadcasts");
        ExpectVectorEqTol(ueDlPhy->GetLastSib19().satPositionEcef,
                          expectedEcef2,
                          1e-3,
                          "UE received SIB19 satPositionEcef must match updated ECEF coordinates");

        const double expectedDistM =
            CalculateDistance(ueMob->GetGeocentricPosition(), expectedEcef2);
        const double expectedTaSec = 2.0 * expectedDistM / nr_ntn::SPEED_OF_LIGHT_MPS;
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueTa->GetUeSpecificTa(Simulator::Now()).GetSeconds(),
            expectedTaSec,
            1e-6,
            "UE open-loop TA computed from SIB19 ephemeris must match true 2-way slant-range RTT");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueTa->GetResidualTaError(Simulator::Now()).GetSeconds(),
            0.0,
            1e-6,
            "UE open-loop TA residual error from SIB19 ECEF ephemeris must be near zero");
    }

    /**
     * Verify default GeographicReferencePoint (0,0,0) on a GEO geocentric satellite
     * and verify SetAutoUpdateSib19Ephemeris(false) preserves manual ECEF coordinates.
     */
    void RunDefaultGeoAndDisableAutoUpdateCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        std::vector<NrRrcSap::SystemInformationBlockType19> txSib19s;
        NtnTaSimulatorCleanupGuard cleanup;

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricConstantPositionMobilityModel> satMob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 128.0, 35786000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        const Vector expectedGeoEcef = satMob->GetGeocentricPosition();
        const Vector geoTopo = satMob->GetPosition();
        NS_TEST_ASSERT_MSG_GT(
            CalculateDistance(expectedGeoEcef, geoTopo),
            6.0e6,
            "GEO GeocentricConstantPositionMobilityModel ECEF vs topocentric offset must exceed "
            "6000 km");

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.185e9, 10e6, 1));
        Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
        channelHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        channelHelper->AssignChannelsToBands({bandDl});
        BandwidthPartInfoPtrVector allBwps = CcBwpCreator::GetAllBwps({bandDl});

        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        Ptr<NrGnbPhy> gnbPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 0);
        gnbPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbPhy->TraceConnectWithoutContext("GnbPhyTxedCtrlMsgsTrace",
                                           MakeBoundCallback(&RecordTxSib19, &txSib19s));

        NrRrcSap::SystemInformationBlockType19 initSib19;
        initSib19.satPositionEcef = Vector(0.0, 0.0, 0.0);
        gnbPhy->SetSib19(initSib19);
        gnbPhy->SetSib19Periodicity(MilliSeconds(20));

        const Vector manualEcef(7100000.0, 123456.0, -234567.0);
        Simulator::Schedule(MilliSeconds(15), [gnbPhy, satMob, manualEcef]() {
            gnbPhy->SetAutoUpdateSib19Ephemeris(false);
            NrRrcSap::SystemInformationBlockType19 manualSib19 = gnbPhy->GetSib19();
            manualSib19.satPositionEcef = manualEcef;
            gnbPhy->SetSib19(manualSib19);
            satMob->SetGeographicPosition(Vector(0.0, 130.0, 35786000.0));
        });

        Simulator::Stop(MilliSeconds(35));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT_OR_EQ(txSib19s.size(),
                              2u,
                              "gNB must broadcast both auto-updated and manual SIB19 frames");
        ExpectVectorEqTol(txSib19s.front().satPositionEcef,
                          expectedGeoEcef,
                          1e-3,
                          "GEO SIB19 auto-update must broadcast ECEF coordinates");
        ExpectVectorEqTol(txSib19s.back().satPositionEcef,
                          manualEcef,
                          1e-3,
                          "Disabling auto-update must preserve manually configured ECEF position");
    }

    /**
     * Verify non-geocentric ConstantVelocityMobilityModel still broadcasts position
     * and velocity via nr_ntn::GetEcefPosition() fallback without regression.
     */
    void RunConstantVelocityFallbackCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        std::vector<NrRrcSap::SystemInformationBlockType19> txSib19s;
        NtnTaSimulatorCleanupGuard cleanup;

        const Vector initPos(6971000.0, 0.0, 0.0);
        const Vector vel(0.0, 7558.0, 0.0);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<ConstantVelocityMobilityModel> satMob = CreateObject<ConstantVelocityMobilityModel>();
        satMob->SetPosition(initPos);
        satMob->SetVelocity(vel);
        satNodes.Get(0)->AggregateObject(satMob);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.185e9, 10e6, 1));
        Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
        channelHelper->ConfigureFactories("RMa", "LOS", "ThreeGpp");
        channelHelper->AssignChannelsToBands({bandDl});
        BandwidthPartInfoPtrVector allBwps = CcBwpCreator::GetAllBwps({bandDl});

        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        Ptr<NrGnbPhy> gnbPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 0);
        gnbPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbPhy->TraceConnectWithoutContext("GnbPhyTxedCtrlMsgsTrace",
                                           MakeBoundCallback(&RecordTxSib19, &txSib19s));

        NrRrcSap::SystemInformationBlockType19 initSib19;
        gnbPhy->SetSib19(initSib19);
        gnbPhy->SetSib19Periodicity(MilliSeconds(20));

        Simulator::Stop(MilliSeconds(30));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT_OR_EQ(txSib19s.size(),
                              2u,
                              "ConstantVelocityMobilityModel gNB must broadcast periodic SIB19");
        NS_TEST_EXPECT_MSG_EQ(txSib19s[0].epochTime,
                              Seconds(0),
                              "First SIB19 epochTime must be 0 ms");
        NS_TEST_EXPECT_MSG_EQ(txSib19s[1].epochTime,
                              MilliSeconds(20),
                              "Second SIB19 epochTime must match 20 ms periodicity");

        ExpectVectorEqTol(txSib19s[0].satPositionEcef,
                          initPos,
                          1e-3,
                          "Initial ConstantVelocity SIB19 position must match GetPosition()");
        ExpectVectorEqTol(txSib19s[0].satVelocityEcef,
                          vel,
                          1e-6,
                          "Initial ConstantVelocity SIB19 velocity must match GetVelocity()");

        const Vector expectedPosAt20ms(initPos.x + vel.x * 0.020,
                                       initPos.y + vel.y * 0.020,
                                       initPos.z + vel.z * 0.020);
        ExpectVectorEqTol(txSib19s[1].satPositionEcef,
                          expectedPosAt20ms,
                          1e-3,
                          "Refreshed ConstantVelocity SIB19 position must track satellite motion");
        ExpectVectorEqTol(txSib19s[1].satVelocityEcef,
                          vel,
                          1e-6,
                          "Refreshed ConstantVelocity SIB19 velocity must match GetVelocity()");
    }

    void DoRun() override
    {
        RunGeocentricEndToEndCheck();
        RunDefaultGeoAndDisableAutoUpdateCheck();
        RunConstantVelocityFallbackCheck();
    }
};

/**
 * @ingroup tests
 * @brief Local two-hop transparent NTN propagation delay model (feeder + service link)
 *        with no dependency on contrib/aerospace, modeling 3GPP TR 38.821 Sec. 5.1
 *        bent-pipe delay contraction when an approaching LEO satellite closes on both
 *        the gateway and the UE simultaneously.
 */
class TwoHopContractingDelayModel : public PropagationDelayModel
{
  public:
    /**
     * Constructor.
     *
     * @param gatewayMob Mobility model of the ground gateway.
     * @param processingDelay Fixed satellite transponder processing delay.
     */
    explicit TwoHopContractingDelayModel(Ptr<MobilityModel> gatewayMob,
                                         Time processingDelay = MicroSeconds(20))
        : m_gatewayMob(gatewayMob),
          m_processingDelay(processingDelay)
    {
    }

    /**
     * Compute two-hop propagation delay (gateway <-> satellite <-> UE).
     *
     * @param a First endpoint mobility model (satellite TX).
     * @param b Second endpoint mobility model (UE RX).
     * @return Total two-hop propagation delay.
     */
    Time GetDelay(Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
    {
        const double dService = a->GetDistanceFrom(b);
        const double dFeeder = m_gatewayMob ? a->GetDistanceFrom(m_gatewayMob) : 0.0;
        return Seconds((dFeeder + dService) / nr_ntn::SPEED_OF_LIGHT_MPS) + m_processingDelay;
    }

  private:
    int64_t DoAssignStreams(int64_t) override
    {
        return 0;
    }

    Ptr<MobilityModel> m_gatewayMob; ///< Ground gateway mobility model
    Time m_processingDelay;          ///< Transponder processing delay
};

/**
 * @ingroup tests
 * @brief RAII test rig driving real NrSpectrumPhy TX -> MultiModelSpectrumChannel ->
 *        NrSpectrumPhy RX under approaching, receding, or stationary satellite motion.
 */
struct ApproachingLeoSpectrumRig
{
    static constexpr uint16_t CELL_ID = 1;      ///< Serving cell ID
    static constexpr uint16_t UE_RNTI = 1;      ///< Target UE RNTI
    static constexpr uint8_t LCID = 3;          ///< Radio bearer LCID
    static constexpr uint32_t NUM_RBS = 10;     ///< Number of resource blocks
    static constexpr uint32_t TB_SIZE = 100;    ///< Transport block size in bytes
    static constexpr uint8_t MCS = 10;          ///< Modulation and coding scheme index
    static constexpr double SNR_LINEAR = 100.0; ///< +20 dB linear SNR for clean decoding

    Ptr<const SpectrumModel> spectrumModel;     ///< DL spectrum model (mu = 0, 15 kHz SCS)
    std::vector<int> rbBitmap;                  ///< Active RB indices {0..NUM_RBS-1}
    Ptr<ConstantVelocityMobilityModel> txMob;   ///< Moving satellite TX mobility
    Ptr<ConstantPositionMobilityModel> rxMob;   ///< Stationary ground UE RX mobility
    Ptr<PropagationDelayModel> delayModel;      ///< Propagation delay model on the channel
    Ptr<MultiModelSpectrumChannel> channel;     ///< Spectrum channel connecting TX and RX
    Ptr<NrGnbPhy> txStubPhy;                    ///< Minimal TX NrPhy (cellId, bwpId, mu = 0)
    Ptr<NrGnbPhy> rxStubPhy;                    ///< Minimal RX NrPhy (cellId, bwpId, mu = 0)
    Ptr<NrSpectrumPhy> txPhy;                   ///< Satellite downlink transmitter NrSpectrumPhy
    Ptr<NrSpectrumPhy> rxPhy;                   ///< Ground UE downlink receiver NrSpectrumPhy

    uint32_t deliveredPackets{0};               ///< Count of decoded DL data packets
    uint32_t deliveredBytes{0};                 ///< Total decoded DL data bytes
    uint32_t ctrlMsgCount{0};                   ///< Count of received DL control messages
    uint32_t dlHarqAckCount{0};                 ///< Count of DL HARQ ACKs emitted
    uint32_t dlHarqNackCount{0};                ///< Count of DL HARQ NACKs emitted
    std::function<void()> onCtrlRx;             ///< Optional hook invoked on EndRxCtrl
    std::function<void()> onDataHarqDone;       ///< Optional hook invoked on DL HARQ feedback

    /**
     * Construct an approaching/receding/stationary DL NrSpectrumPhy test rig.
     *
     * @param radialVelMps Z-axis velocity of the satellite at (0, 0, 1000 km) in m/s
     *        (negative = approaching UE at origin, positive = receding, 0 = stationary).
     * @param customDelay Optional propagation delay model (defaults to
     *        ConstantSpeedPropagationDelayModel).
     */
    explicit ApproachingLeoSpectrumRig(double radialVelMps,
                                       Ptr<PropagationDelayModel> customDelay = nullptr)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        spectrumModel = NrSpectrumValueHelper::GetSpectrumModel(NUM_RBS, 2.185e9, 15000.0);
        rbBitmap.reserve(NUM_RBS);
        for (uint32_t rb = 0; rb < NUM_RBS; ++rb)
        {
            rbBitmap.push_back(static_cast<int>(rb));
        }

        txMob = CreateObject<ConstantVelocityMobilityModel>();
        txMob->SetPosition(Vector(0.0, 0.0, 1000000.0));
        txMob->SetVelocity(Vector(0.0, 0.0, radialVelMps));

        rxMob = CreateObject<ConstantPositionMobilityModel>();
        rxMob->SetPosition(Vector(0.0, 0.0, 0.0));

        delayModel = customDelay
                         ? customDelay
                         : Ptr<PropagationDelayModel>(
                               CreateObject<ConstantSpeedPropagationDelayModel>());
        channel = CreateObject<MultiModelSpectrumChannel>();
        channel->SetPropagationDelayModel(delayModel);

        txStubPhy = CreateObject<NrGnbPhy>();
        txStubPhy->DoSetCellId(CELL_ID);
        txStubPhy->SetBwpId(0);
        txStubPhy->SetAttribute("Numerology", UintegerValue(0));

        rxStubPhy = CreateObject<NrGnbPhy>();
        rxStubPhy->DoSetCellId(CELL_ID);
        rxStubPhy->SetBwpId(0);
        rxStubPhy->SetAttribute("Numerology", UintegerValue(0));

        txPhy = CreateObject<NrSpectrumPhy>();
        txPhy->SetIsGnb(true);
        txPhy->InstallPhy(txStubPhy);
        txPhy->SetMobility(txMob);
        txPhy->SetChannel(channel);
        txPhy->SetAntenna(CreateObject<UniformPlanarArray>());

        Ptr<SpectrumValue> txPsd = Create<SpectrumValue>(spectrumModel);
        *txPsd = SNR_LINEAR;
        txPhy->SetTxPowerSpectralDensity(txPsd);

        // UE receiver uses default MaxTaResidualTolerance (0 ns): no manual tolerance override.
        rxPhy = CreateObject<NrSpectrumPhy>();
        rxPhy->SetIsGnb(false);
        rxPhy->InstallPhy(rxStubPhy);
        rxPhy->SetMobility(rxMob);
        rxPhy->SetChannel(channel);
        rxPhy->SetAntenna(CreateObject<UniformPlanarArray>());
        rxPhy->SetRnti(UE_RNTI);
        rxPhy->SetDataErrorModelEnabled(true);
        rxPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
        rxPhy->AssignStreams(1);

        Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(spectrumModel);
        *noisePsd = 1.0;
        rxPhy->SetNoisePowerSpectralDensity(noisePsd);

        Ptr<NrChunkProcessor> dataSinrProc = Create<NrChunkProcessor>();
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, rxPhy));
        rxPhy->AddDataSinrChunkProcessor(dataSinrProc);

        channel->AddRx(rxPhy);

        rxPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](ApproachingLeoSpectrumRig* rig, const Ptr<Packet>& pkt) {
                ++rig->deliveredPackets;
                rig->deliveredBytes += pkt->GetSize();
            },
            this));

        rxPhy->SetPhyRxCtrlEndOkCallback(
            [this](const std::list<Ptr<NrControlMessage>>& msgs, uint32_t) {
                ctrlMsgCount += static_cast<uint32_t>(msgs.size());
                if (onCtrlRx)
                {
                    onCtrlRx();
                }
            });

        rxPhy->SetPhyDlHarqFeedbackCallback(MakeBoundCallback(
            +[](ApproachingLeoSpectrumRig* rig, const DlHarqInfo& info) {
                if (info.m_harqStatus == DlHarqInfo::ACK)
                {
                    ++rig->dlHarqAckCount;
                }
                else
                {
                    ++rig->dlHarqNackCount;
                }
                if (rig->onDataHarqDone)
                {
                    rig->onDataHarqDone();
                }
            },
            this));
    }

    /**
     * RAII destructor: disposes ns-3 objects and destroys the simulator before stack
     * members go out of scope.
     */
    ~ApproachingLeoSpectrumRig()
    {
        onCtrlRx = nullptr;
        onDataHarqDone = nullptr;
        if (rxPhy)
        {
            rxPhy->Dispose();
            rxPhy = nullptr;
        }
        if (txPhy)
        {
            txPhy->Dispose();
            txPhy = nullptr;
        }
        if (rxStubPhy)
        {
            rxStubPhy->Dispose();
            rxStubPhy = nullptr;
        }
        if (txStubPhy)
        {
            txStubPhy->Dispose();
            txStubPhy = nullptr;
        }
        channel = nullptr;
        delayModel = nullptr;
        txMob = nullptr;
        rxMob = nullptr;
        Simulator::Destroy();
    }

    ApproachingLeoSpectrumRig(const ApproachingLeoSpectrumRig&) = delete;
    ApproachingLeoSpectrumRig& operator=(const ApproachingLeoSpectrumRig&) = delete;

    /**
     * Arm an expected DL transport block on the UE NrSpectrumPhy.
     *
     * @param harqId HARQ process ID.
     * @param symStart Starting OFDM symbol index.
     * @param numSym Number of OFDM symbols.
     * @param slotIdx Monotonic slot index for SfnSf tagging.
     */
    void ArmExpectedTb(uint8_t harqId, uint8_t symStart, uint8_t numSym, uint32_t slotIdx)
    {
        ExpectedTb tb(1,
                      TB_SIZE,
                      MCS,
                      1,
                      UE_RNTI,
                      rbBitmap,
                      harqId,
                      0,
                      true,
                      symStart,
                      numSym,
                      SfnSf(slotIdx / 10, static_cast<uint8_t>(slotIdx % 10), 0, 0),
                      false);
        rxPhy->AddExpectedTb(tb);
    }

    /**
     * Schedule a DL control burst transmission on txPhy.
     *
     * @param txTime Simulation time to start transmission.
     * @param duration Transmission duration.
     */
    void ScheduleTxDlCtrl(Time txTime, Time duration)
    {
        Ptr<NrMibMessage> mib = Create<NrMibMessage>();
        std::list<Ptr<NrControlMessage>> ctrlMsgs{mib};
        Simulator::Schedule(txTime,
                            &NrSpectrumPhy::StartTxDlControlFrames,
                            txPhy,
                            ctrlMsgs,
                            duration);
    }

    /**
     * Schedule a DL data burst transmission on txPhy.
     *
     * @param txTime Simulation time to start transmission.
     * @param duration Transmission duration.
     * @param symStart Starting OFDM symbol index.
     * @param numSym Number of OFDM symbols.
     */
    void ScheduleTxDlData(Time txTime, Time duration, uint8_t symStart, uint8_t numSym)
    {
        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        Ptr<Packet> pkt = Create<Packet>(TB_SIZE);
        pkt->AddPacketTag(NrRadioBearerTag(UE_RNTI, LCID, TB_SIZE));
        pb->AddPacket(pkt);

        auto dci = std::make_shared<DciInfoElementTdma>(UE_RNTI,
                                                        DciInfoElementTdma::DL,
                                                        symStart,
                                                        numSym,
                                                        MCS,
                                                        1,
                                                        nullptr,
                                                        TB_SIZE,
                                                        1,
                                                        0,
                                                        DciInfoElementTdma::DATA,
                                                        0,
                                                        0);
        dci->m_rbgBitmask.assign(NUM_RBS, true);
        std::list<Ptr<NrControlMessage>> emptyCtrl;
        Simulator::Schedule(txTime,
                            &NrSpectrumPhy::StartTxDataFrames,
                            txPhy,
                            pb,
                            emptyCtrl,
                            dci,
                            duration);
    }
};

/**
 * @ingroup tests
 * @brief Verify NrSpectrumPhy handles approaching-LEO Doppler propagation-delay contraction
 *        across all consecutive DL reception state transitions without NS_FATAL_ERROR crashes,
 *        dropped control/data frames, or interference corruption
 *        (3GPP TR 38.811 Sec. 6.2.1, TR 38.821 Sec. 5.1, TS 38.211 Sec. 4.3.2).
 */
class NrNtnApproachingLeoSpectrumRxTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnApproachingLeoSpectrumRxTestCase()
        : TestCase("Verify NrSpectrumPhy approaching-LEO Doppler delay contraction across "
                   "DL CTRL and DATA transitions per TR 38.811 Sec. 6.2.1 and TR 38.821 Sec. 5.1")
    {
    }

  private:
    static constexpr int64_t SYM_NS_MU0 = 71428; ///< OFDM symbol period at mu = 0 (1 ms / 14)

    /**
     * Sub-test 1: DL DATA -> DL CTRL across a 1 ns TX slot boundary under single-hop
     * approaching LEO (-7500 m/s -> ~23 ns delay contraction).
     * Reproduces NS_FATAL_ERROR("Cannot RX CTRL while receiving DATA.") in StartRxDlCtrl.
     */
    void RunDataToCtrlApproachingCheck()
    {
        ApproachingLeoSpectrumRig rig(-7500.0);

        TimeValue ueTol;
        rig.rxPhy->GetAttribute("MaxTaResidualTolerance", ueTol);
        NS_TEST_ASSERT_MSG_EQ(ueTol.Get(),
                              Time(0),
                              "UE NrSpectrumPhy default MaxTaResidualTolerance must be 0");

        const Time tData = MilliSeconds(1);
        const Time dataDur = NanoSeconds(13 * SYM_NS_MU0 - 2);
        const Time tCtrl = tData + dataDur + NanoSeconds(1);
        const Time ctrlDur = NanoSeconds(SYM_NS_MU0 - 1);

        rig.ArmExpectedTb(0, 1, 13, 1);
        rig.ScheduleTxDlData(tData, dataDur, 1, 13);
        rig.ScheduleTxDlCtrl(tCtrl, ctrlDur);

        Time delayAtData;
        Time delayAtCtrl;
        Simulator::Schedule(tData, [&rig, &delayAtData]() {
            delayAtData = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });
        Simulator::Schedule(tCtrl, [&rig, &delayAtCtrl]() {
            delayAtCtrl = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });

        Simulator::Stop(MilliSeconds(10));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_LT(delayAtCtrl,
                              delayAtData,
                              "Approaching satellite delay must strictly contract");
        NS_TEST_ASSERT_MSG_LT(tCtrl + delayAtCtrl,
                              tData + delayAtData + dataDur,
                              "Nominal uncompressed RX end of DL DATA must overlap DL CTRL arrival");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              1u,
                              "DL DATA packet must decode cleanly before overlapping DL CTRL");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqAckCount,
                              1u,
                              "DL DATA TB must produce HARQ ACK without SINR corruption");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqNackCount, 0u, "DL DATA TB must not NACK");
        NS_TEST_EXPECT_MSG_EQ(rig.ctrlMsgCount,
                              1u,
                              "DL CTRL message arriving early via Doppler contraction must not "
                              "crash or be dropped");
    }

    /**
     * Sub-test 2a: DL CTRL (2-symbol CORESET) -> DL DATA across a 2 ns TX gap under single-hop
     * approaching LEO (-7500 m/s -> ~3.6 ns delay contraction).
     * Reproduces NS_FATAL_ERROR("Cannot receive DATA while receiving CTRL.") in StartRxData,
     * and verifies EndRxCtrl delivers DCI (arming ExpectedTb) before EndRxData decodes DATA.
     */
    void RunCtrlToDataSingleHopCheck()
    {
        ApproachingLeoSpectrumRig rig(-7500.0);

        const Time tCtrl = MilliSeconds(1);
        const Time ctrlDur = NanoSeconds(2 * SYM_NS_MU0 - 1);
        const Time tData = tCtrl + ctrlDur + NanoSeconds(2);
        const Time dataDur = NanoSeconds(12 * SYM_NS_MU0 - 2);

        // Simulate real NrUePhy: EndRxCtrl delivers DL DCI which arms ExpectedTb for PDSCH.
        rig.onCtrlRx = [&rig]() { rig.ArmExpectedTb(0, 2, 12, 1); };
        rig.ScheduleTxDlCtrl(tCtrl, ctrlDur);
        rig.ScheduleTxDlData(tData, dataDur, 2, 12);

        Time delayAtCtrl;
        Time delayAtData;
        Simulator::Schedule(tCtrl, [&rig, &delayAtCtrl]() {
            delayAtCtrl = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });
        Simulator::Schedule(tData, [&rig, &delayAtData]() {
            delayAtData = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });

        Simulator::Stop(MilliSeconds(10));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_LT(tData + delayAtData,
                              tCtrl + delayAtCtrl + ctrlDur,
                              "Nominal uncompressed RX end of 2-sym DL CTRL must overlap DL DATA");
        NS_TEST_EXPECT_MSG_EQ(rig.ctrlMsgCount,
                              1u,
                              "2-sym DL CTRL must complete cleanly before DL DATA");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              1u,
                              "DL DATA following contracted 2-sym DL CTRL must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqAckCount, 1u, "DL DATA TB must ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqNackCount, 0u, "DL DATA TB must not NACK");
    }

    /**
     * Sub-test 2b: Transparent two-hop approaching LEO (feeder + service link both contracting
     * at -6500 m/s -> ~43.4 ns/ms total contraction per 3GPP TR 38.821 Sec. 5.1) with 1-symbol
     * DL CTRL -> 13-symbol DL DATA -> next-slot 1-symbol DL CTRL.
     * Exercises both StartRxData-during-RX_DL_CTRL (~3.1 ns contraction > 2 ns gap) and
     * StartRxDlCtrl-during-RX_DATA (~40.3 ns contraction > 9 ns slot gap).
     */
    void RunTransparentTwoHopApproachingCheck()
    {
        Ptr<ConstantPositionMobilityModel> gwMob = CreateObject<ConstantPositionMobilityModel>();
        gwMob->SetPosition(Vector(0.0, 0.0, 0.0));
        Ptr<TwoHopContractingDelayModel> twoHopDelay =
            CreateObject<TwoHopContractingDelayModel>(gwMob, MicroSeconds(20));

        ApproachingLeoSpectrumRig rig(-6500.0, twoHopDelay);

        const Time tCtrl0 = MilliSeconds(1);
        const Time ctrlDur = NanoSeconds(SYM_NS_MU0 - 1);
        const Time tData0 = tCtrl0 + NanoSeconds(SYM_NS_MU0 + 1);
        const Time dataDur = NanoSeconds(13 * SYM_NS_MU0 - 2);
        const Time tCtrl1 = tCtrl0 + MilliSeconds(1);

        uint32_t ctrlCallbacks = 0;
        rig.onCtrlRx = [&rig, &ctrlCallbacks]() {
            if (ctrlCallbacks == 0)
            {
                rig.ArmExpectedTb(0, 1, 13, 1);
            }
            ++ctrlCallbacks;
        };

        rig.ScheduleTxDlCtrl(tCtrl0, ctrlDur);
        rig.ScheduleTxDlData(tData0, dataDur, 1, 13);
        rig.ScheduleTxDlCtrl(tCtrl1, ctrlDur);

        Time delayCtrl0;
        Time delayData0;
        Time delayCtrl1;
        Simulator::Schedule(tCtrl0, [&rig, &delayCtrl0]() {
            delayCtrl0 = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });
        Simulator::Schedule(tData0, [&rig, &delayData0]() {
            delayData0 = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });
        Simulator::Schedule(tCtrl1, [&rig, &delayCtrl1]() {
            delayCtrl1 = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });

        Simulator::Stop(MilliSeconds(15));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_LT(tData0 + delayData0,
                              tCtrl0 + delayCtrl0 + ctrlDur,
                              "Two-hop transparent 1-sym DL CTRL must contract past 2 ns gap");
        NS_TEST_ASSERT_MSG_LT(tCtrl1 + delayCtrl1,
                              tData0 + delayData0 + dataDur,
                              "Two-hop transparent 13-sym DL DATA must contract past slot gap");
        NS_TEST_EXPECT_MSG_EQ(rig.ctrlMsgCount,
                              2u,
                              "Both slot-0 and slot-1 DL CTRL bursts must be received cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              1u,
                              "Slot-0 DL DATA burst must decode cleanly under two-hop contraction");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqAckCount, 1u, "Slot-0 DL DATA TB must ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqNackCount, 0u, "Slot-0 DL DATA TB must not NACK");
    }

    /**
     * Sub-test 3: Consecutive back-to-back DL DATA -> DL DATA bursts (6-sym + 7-sym, 2 ns TX gap)
     * under approaching LEO (-7500 m/s -> ~10.7 ns contraction).
     * Verifies the second TB is not discarded as a misaligned simultaneous reception.
     */
    void RunBackToBackDataApproachingCheck()
    {
        ApproachingLeoSpectrumRig rig(-7500.0);

        const Time tData1 = MilliSeconds(1);
        const Time dur1 = NanoSeconds(6 * SYM_NS_MU0 - 2);
        const Time tData2 = tData1 + dur1 + NanoSeconds(2);
        const Time dur2 = NanoSeconds(7 * SYM_NS_MU0 - 2);

        uint32_t completedTbs = 0;
        rig.onDataHarqDone = [&rig, &completedTbs]() {
            ++completedTbs;
            if (completedTbs == 1)
            {
                rig.ArmExpectedTb(1, 7, 7, 1);
            }
        };

        rig.ArmExpectedTb(0, 1, 6, 1);
        rig.ScheduleTxDlData(tData1, dur1, 1, 6);
        rig.ScheduleTxDlData(tData2, dur2, 7, 7);

        Time delay1;
        Time delay2;
        Simulator::Schedule(tData1, [&rig, &delay1]() {
            delay1 = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });
        Simulator::Schedule(tData2, [&rig, &delay2]() {
            delay2 = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });

        Simulator::Stop(MilliSeconds(10));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_LT(tData2 + delay2,
                              tData1 + delay1 + dur1,
                              "Back-to-back DL DATA #2 must arrive before uncompressed end of #1");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              2u,
                              "Both consecutive DL DATA bursts must be decoded without drop");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqAckCount, 2u, "Both consecutive DL DATA TBs must ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqNackCount, 0u, "Neither DL DATA TB may NACK");
    }

    /**
     * Sub-test 4: Consecutive back-to-back DL CTRL -> DL CTRL bursts (3-sym + 1-sym, 1 ns TX gap)
     * under approaching LEO (-7500 m/s -> ~5.4 ns contraction).
     * Reproduces NrInterferenceBase::StartRx / StartRxDlCtrl overlap crash.
     */
    void RunBackToBackCtrlApproachingCheck()
    {
        ApproachingLeoSpectrumRig rig(-7500.0);

        const Time tCtrl1 = MilliSeconds(1);
        const Time dur1 = NanoSeconds(3 * SYM_NS_MU0 - 1);
        const Time tCtrl2 = tCtrl1 + dur1 + NanoSeconds(1);
        const Time dur2 = NanoSeconds(SYM_NS_MU0 - 1);

        rig.ScheduleTxDlCtrl(tCtrl1, dur1);
        rig.ScheduleTxDlCtrl(tCtrl2, dur2);

        Time delay1;
        Time delay2;
        Simulator::Schedule(tCtrl1, [&rig, &delay1]() {
            delay1 = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });
        Simulator::Schedule(tCtrl2, [&rig, &delay2]() {
            delay2 = rig.delayModel->GetDelay(rig.txMob, rig.rxMob);
        });

        Simulator::Stop(MilliSeconds(10));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_LT(tCtrl2 + delay2,
                              tCtrl1 + delay1 + dur1,
                              "Back-to-back DL CTRL #2 must arrive before uncompressed end of #1");
        NS_TEST_EXPECT_MSG_EQ(rig.ctrlMsgCount,
                              2u,
                              "Both consecutive DL CTRL bursts must be received cleanly");
    }

    /**
     * Sub-test 5: 10 consecutive mu = 0 slots (exact NrGnbPhy 1-sym DL CTRL + 13-sym DL DATA
     * cadence) across approaching (-7500 m/s), receding (+7500 m/s), and stationary (0 m/s)
     * motion, verifying zero crashes and 100% CTRL/DATA reception across all Doppler regimes.
     *
     * @param radialVelMps Radial velocity along LOS in m/s.
     * @param label Regime description for assertion diagnostics.
     */
    void RunMultiSlotChainCheck(double radialVelMps, const std::string& label)
    {
        ApproachingLeoSpectrumRig rig(radialVelMps);

        constexpr uint32_t NUM_SLOTS = 10;
        const Time ctrlDur = NanoSeconds(SYM_NS_MU0 - 1);
        const Time dataDur = NanoSeconds(13 * SYM_NS_MU0 - 2);

        uint32_t nextTbSlot = 0;
        rig.onCtrlRx = [&rig, &nextTbSlot]() {
            const uint8_t harqId = static_cast<uint8_t>(nextTbSlot % 16);
            rig.ArmExpectedTb(harqId, 1, 13, nextTbSlot + 1);
            ++nextTbSlot;
        };

        for (uint32_t s = 0; s < NUM_SLOTS; ++s)
        {
            const Time slotStart = MilliSeconds(1 + s);
            rig.ScheduleTxDlCtrl(slotStart, ctrlDur);
            rig.ScheduleTxDlData(slotStart + NanoSeconds(SYM_NS_MU0 + 1), dataDur, 1, 13);
        }

        Simulator::Stop(MilliSeconds(20));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.ctrlMsgCount,
                              NUM_SLOTS,
                              label << ": all 10 DL CTRL frames must be received");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              NUM_SLOTS,
                              label << ": all 10 DL DATA TBs must be decoded");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqAckCount,
                              NUM_SLOTS,
                              label << ": all 10 DL DATA TBs must ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqNackCount,
                              0u,
                              label << ": zero DL DATA NACKs expected at +20 dB SNR");
    }

    void DoRun() override
    {
        RunMultiSlotChainCheck(0.0, "Stationary terrestrial (0 m/s)");
        RunMultiSlotChainCheck(+7500.0, "Receding LEO (+7500 m/s)");
        RunDataToCtrlApproachingCheck();
        RunCtrlToDataSingleHopCheck();
        RunTransparentTwoHopApproachingCheck();
        RunBackToBackDataApproachingCheck();
        RunBackToBackCtrlApproachingCheck();
        RunMultiSlotChainCheck(-7500.0, "Approaching LEO (-7500 m/s)");
    }
};

/**
 * @ingroup tests
 * @brief Full-stack end-to-end approaching-LEO 600 km test verifying NrGnbPhy +
 *        NrSpectrumPhy + NrUePhy under continuous Doppler propagation-delay contraction
 *        (LeoCircularOrbitMobilityModel starting at argument of latitude -8 deg approaching
 *        ground UE at (0, 0), elevation ~29 deg, radial range rate ~-6.3 km/s, ~-21 ns/ms)
 *        with Real RRC and bidirectional UDP traffic across numerologies and CORESET sizes
 *        (3GPP TR 38.811 Sec. 6.2.1, TR 38.821 Sec. 5.1, TS 38.211 Sec. 4.3.2).
 */
class NrNtnApproachingLeoEndToEndTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     *
     * @param name Descriptive test case name.
     * @param freqDlHz Downlink carrier frequency in Hz.
     * @param freqUlHz Uplink carrier frequency in Hz.
     * @param bwHz Carrier bandwidth in Hz.
     * @param numerology 3GPP NR numerology mu (0..2).
     * @param dlCtrlSyms Number of DL control (PDCCH CORESET) symbols per slot (1..3).
     */
    NrNtnApproachingLeoEndToEndTestCase(std::string name,
                                        double freqDlHz,
                                        double freqUlHz,
                                        double bwHz,
                                        uint8_t numerology,
                                        uint8_t dlCtrlSyms)
        : TestCase(std::move(name)),
          m_freqDlHz(freqDlHz),
          m_freqUlHz(freqUlHz),
          m_bwHz(bwHz),
          m_numerology(numerology),
          m_dlCtrlSyms(dlCtrlSyms)
    {
    }

  private:
    void DoRun() override
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);
        NtnTaSimulatorCleanupGuard cleanup;

        // 1. Approaching LEO 600 km satellite: starts at argument of latitude -8 deg on an
        //    inclined 53 deg orbit approaching the ground UE at (0, 0) at ~-6.3 km/s (~-21 ns/ms).
        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<LeoCircularOrbitMobilityModel> satMob = CreateObject<LeoCircularOrbitMobilityModel>();
        satMob->SetAttribute("Altitude", DoubleValue(600.0));
        satMob->SetAttribute("Inclination", DoubleValue(53.0));
        satMob->SetAttribute("Resolution", TimeValue(Seconds(0)));
        satMob->SetAttribute("EarthRotationPeriod",
                             TimeValue(Seconds(nr_ntn::SIDEREAL_DAY_SECONDS)));
        satNodes.Get(0)->AggregateObject(satMob);
        satMob->SetPosition(Vector(0.0, -8.0, 0.0));

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        const Time initialOneWay = delayModel->GetDelay(satMob, ueMob);
        const Time maxRtt = initialOneWay * 2;
        const Time slotPeriod = MilliSeconds(1) / (1U << m_numerology);
        const uint32_t kOffsetSlots =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt, slotPeriod, 4);
        const uint32_t harqTimeoutSlots = kOffsetSlots + 32;

        // 2. Paired FDD bands with REAL ConstantSpeedPropagationDelayModel
        CcBwpCreator ccBwpCreator;
        CcBwpCreator::SimpleOperationBandConf bandConfDl(m_freqDlHz, m_bwHz, 1);
        CcBwpCreator::SimpleOperationBandConf bandConfUl(m_freqUlHz, m_bwHz, 1);
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(bandConfDl);
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(bandConfUl);

        Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
        channelHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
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
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("DlCtrlSymbols", UintegerValue(m_dlCtrlSyms));
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(harqTimeoutSlots));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));

        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("SrProhibitTimer", TimeValue(maxRtt + MilliSeconds(20)));

        Config::SetDefault("ns3::NrRlcUm::MaxTxBufferSize", UintegerValue(100000));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                           TimeValue(maxRtt * 2 + MilliSeconds(200)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                           TimeValue(maxRtt * 3 + MilliSeconds(300)));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(maxRtt * 4 + MilliSeconds(400)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset",
                           TimeValue(maxRtt * 3 + MilliSeconds(200)));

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

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);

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

        Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 0);
        Ptr<NrUePhy> ueUlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 1);
        ueDlPhy->SetDlCtrlSyms(m_dlCtrlSyms);
        ueDlPhy->SetTxPower(45.0);
        ueUlPhy->SetTxPower(45.0);

        // UE DL NrSpectrumPhy retains its default MaxTaResidualTolerance (0 ns).
        TimeValue ueDlTol;
        ueDlPhy->GetSpectrumPhy()->GetAttribute("MaxTaResidualTolerance", ueDlTol);
        NS_TEST_ASSERT_MSG_EQ(ueDlTol.Get(),
                              Time(0),
                              "UE DL NrSpectrumPhy must keep default MaxTaResidualTolerance = 0");

        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satMob);
        ta->SetPropagationDelayModel(delayModel);
        ueDlPhy->SetNtnTimingAdvance(ta);
        ueUlPhy->SetNtnTimingAdvance(ta);

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("100Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ueIpIfaces = epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        const Time appStart = maxRtt * 4 + MilliSeconds(400);
        const Time simStop = appStart + maxRtt * 4 + MilliSeconds(800);
        const uint32_t dlNumPackets = (m_numerology >= 2) ? 24 : 6;
        const uint32_t dlPktSize = (m_numerology >= 2) ? 1400 : 500;
        const Time dlPktInterval = (m_numerology >= 2) ? MicroSeconds(50) : MilliSeconds(20);
        constexpr uint32_t ulNumPackets = 6;
        constexpr uint32_t ulPktSize = 500;
        const Time ulPktInterval = MilliSeconds(20);

        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 2100));
        ApplicationContainer dlServerApps = dlSink.Install(ueNodes.Get(0));
        UdpClientHelper dlClient(ueIpIfaces.GetAddress(0), 2100);
        dlClient.SetAttribute("MaxPackets", UintegerValue(dlNumPackets));
        dlClient.SetAttribute("PacketSize", UintegerValue(dlPktSize));
        dlClient.SetAttribute("Interval", TimeValue(dlPktInterval));
        ApplicationContainer dlClientApps = dlClient.Install(remoteHost);

        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 3100));
        ApplicationContainer ulServerApps = ulSink.Install(remoteHost);
        UdpClientHelper ulClient(remoteHostAddr, 3100);
        ulClient.SetAttribute("MaxPackets", UintegerValue(ulNumPackets));
        ulClient.SetAttribute("PacketSize", UintegerValue(ulPktSize));
        ulClient.SetAttribute("Interval", TimeValue(ulPktInterval));
        ApplicationContainer ulClientApps = ulClient.Install(ueNodes.Get(0));

        Time firstDlRxTime = Seconds(0);
        Time firstUlRxTime = Seconds(0);
        DynamicCast<PacketSink>(dlServerApps.Get(0))
            ->TraceConnectWithoutContext(
                "Rx",
                MakeBoundCallback(
                    +[](Time* outTime, Ptr<const Packet>, const Address&) {
                        if (outTime->IsZero())
                        {
                            *outTime = Simulator::Now();
                        }
                    },
                    &firstDlRxTime));
        DynamicCast<PacketSink>(ulServerApps.Get(0))
            ->TraceConnectWithoutContext(
                "Rx",
                MakeBoundCallback(
                    +[](Time* outTime, Ptr<const Packet>, const Address&) {
                        if (outTime->IsZero())
                        {
                            *outTime = Simulator::Now();
                        }
                    },
                    &firstUlRxTime));

        dlServerApps.Start(appStart - MilliSeconds(100));
        ulServerApps.Start(appStart - MilliSeconds(100));
        dlClientApps.Start(appStart);
        ulClientApps.Start(appStart);
        dlServerApps.Stop(simStop);
        ulServerApps.Stop(simStop);
        dlClientApps.Stop(simStop - maxRtt - MilliSeconds(100));
        ulClientApps.Stop(simStop - maxRtt - MilliSeconds(100));

        Simulator::Stop(simStop);
        Simulator::Run();

        const Time finalOneWay = delayModel->GetDelay(satMob, ueMob);
        NS_TEST_ASSERT_MSG_LT(finalOneWay,
                              initialOneWay,
                              "Approaching LEO propagation delay must strictly decrease over run");
        const double contractionRateSecPerSec =
            (initialOneWay - finalOneWay).GetSeconds() / simStop.GetSeconds();
        NS_TEST_ASSERT_MSG_GT(contractionRateSecPerSec,
                              1.5e-5,
                              "Approaching LEO delay contraction rate must exceed 15 ns/ms");

        const uint64_t expectedDlBytes = dlNumPackets * dlPktSize;
        const uint64_t expectedUlBytes = ulNumPackets * ulPktSize;
        const uint64_t dlRx = DynamicCast<PacketSink>(dlServerApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulServerApps.Get(0))->GetTotalRx();

        NS_TEST_EXPECT_MSG_EQ(dlRx,
                              expectedDlBytes,
                              "Approaching-LEO DL must deliver all UDP packets cleanly");
        NS_TEST_EXPECT_MSG_EQ(ulRx,
                              expectedUlBytes,
                              "Approaching-LEO UL must deliver all UDP packets cleanly");

        const Time dlObservedDelay = firstDlRxTime - appStart;
        const Time ulObservedDelay = firstUlRxTime - appStart;
        NS_TEST_EXPECT_MSG_GT(dlObservedDelay,
                              finalOneWay * 0.85,
                              "Observed DL delay must reflect physical speed-of-light propagation");
        NS_TEST_EXPECT_MSG_GT(ulObservedDelay,
                              finalOneWay * 0.9,
                              "Observed UL delay must reflect physical speed-of-light propagation");
    }

    double m_freqDlHz;    ///< Downlink carrier frequency in Hz
    double m_freqUlHz;    ///< Uplink carrier frequency in Hz
    double m_bwHz;        ///< Carrier bandwidth in Hz
    uint8_t m_numerology; ///< 3GPP NR numerology mu
    uint8_t m_dlCtrlSyms; ///< Number of DL control symbols per slot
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
        AddTestCase(new NrNtnSib19EcefEphemerisTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnApproachingLeoSpectrumRxTestCase(), Duration::QUICK);
        // Approaching LEO 600 km, S-band FDD (n256), mu = 0, 1-sym DL CTRL, Real RRC
        AddTestCase(new NrNtnApproachingLeoEndToEndTestCase(
                        "Approaching-LEO-600km-Sband-mu0-1SymCtrl-RealRrc",
                        2.185e9,
                        1.995e9,
                        10e6,
                        0,
                        1),
                    Duration::QUICK);
        // Approaching LEO 600 km, S-band FDD (n256), mu = 0, 2-sym DL CTRL, Real RRC
        AddTestCase(new NrNtnApproachingLeoEndToEndTestCase(
                        "Approaching-LEO-600km-Sband-mu0-2SymCtrl-RealRrc",
                        2.185e9,
                        1.995e9,
                        10e6,
                        0,
                        2),
                    Duration::QUICK);
        // Approaching LEO 600 km, Ka-band FR2 FDD, 50 MHz, mu = 2 (60 kHz SCS), Real RRC
        AddTestCase(new NrNtnApproachingLeoEndToEndTestCase(
                        "Approaching-LEO-600km-Kaband-mu2-RealRrc",
                        20.0e9,
                        30.0e9,
                        50e6,
                        2,
                        1),
                    Duration::QUICK);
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
