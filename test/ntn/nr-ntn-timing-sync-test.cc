// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/bandwidth-part-ue.h"
#include "ns3/boolean.h"
#include "ns3/bwp-manager-gnb.h"
#include "ns3/bwp-manager-ue.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/default-simulator-impl.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nr-amc.h"
#include "ns3/nr-ch-access-manager.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-chunk-processor.h"
#include "ns3/nr-control-messages.h"
#include "ns3/nr-eesm-ir-t1.h"
#include "ns3/nr-epc-ue-nas.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-interference.h"
#include "ns3/nr-mac-scheduler-ns3.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-mac-short-bsr-ce.h"
#include "ns3/nr-mimo-chunk-processor.h"
#include "ns3/nr-mimo-matrices.h"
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
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <set>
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
 * @brief Verify 3GPP TS 38.331 Sec. 6.3.1 (SIB19, TA-Info-r17, EphemerisInfo-r17) and
 *        TS 38.213 Sec. 4.2 epochTime handling in NrGnbPhy::QueueSib19():
 *        (1) auto-update propagates taCommonSec and taCommonDriftSecPerSec via quadratic
 *            Taylor re-centering when advancing epochTime = Now(),
 *        (2) SetAutoUpdateSib19Ephemeris(false) preserves manual epochTime, ephemeris,
 *            TA-Info, continuous TA evaluation, and ntnUlSyncValidityDuration expiration,
 *        (3) toggling auto-update ON -> OFF -> ON preserves continuity across multi-period
 *            gaps using (Now() - sib19.epochTime), and
 *        (4) auto-update without a mobility model preserves epochTime and TA-Info.
 */
class NrNtnSib19EpochTimeAndTaDriftTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnSib19EpochTimeAndTaDriftTestCase()
        : TestCase("Verify SIB19 epochTime preservation and quadratic TA-Info drift propagation "
                   "per TS 38.331 Sec. 6.3.1 and TS 38.213 Sec. 4.2")
    {
    }

  private:
    /**
     * Captured transmitted SIB19 control message and satellite state at TX time.
     */
    struct TxSib19Record
    {
        Time txTime;                                    ///< Simulation time of SIB19 TX
        NrRrcSap::SystemInformationBlockType19 sib19;   ///< Broadcast SIB19 payload
        Vector liveSatEcef;                             ///< Live satellite ECEF position at TX
        Vector liveSatVel;                              ///< Live satellite ECEF velocity at TX
    };

    /**
     * Trace sink recording transmitted SIB19 messages and live mobility snapshot at TX time.
     *
     * @param out Destination vector for captured SIB19 records.
     * @param satMob Satellite mobility model (may be nullptr).
     * @param sfnSf Slot index.
     * @param nodeId Transmitting cell/node ID.
     * @param rnti Control RNTI.
     * @param bwpId Bandwidth part ID.
     * @param msg Transmitted control message.
     */
    static void RecordTxSib19(std::vector<TxSib19Record>* out,
                              Ptr<const MobilityModel> satMob,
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
                TxSib19Record rec;
                rec.txTime = Simulator::Now();
                rec.sib19 = sib19Msg->GetSib19();
                rec.liveSatEcef = satMob ? nr_ntn::GetEcefPosition(satMob) : Vector(0.0, 0.0, 0.0);
                rec.liveSatVel = satMob ? satMob->GetVelocity() : Vector(0.0, 0.0, 0.0);
                out->push_back(rec);
            }
        }
    }

    /**
     * Evaluate quadratic common TA polynomial at elapsed seconds dt from epoch.
     *
     * @param ta0 Common TA at epoch [s].
     * @param drift0 First derivative of common TA at epoch [s/s].
     * @param driftVar Second derivative of common TA [s/s^2].
     * @param dt Elapsed time since epoch [s].
     * @return Common TA [s].
     */
    static double EvalTaCommon(double ta0, double drift0, double driftVar, double dt)
    {
        return std::max(0.0, ta0 + drift0 * dt + 0.5 * driftVar * dt * dt);
    }

    /**
     * Compare two 3D vectors component-by-component within a tolerance.
     *
     * @param actual Observed vector.
     * @param expected Expected vector.
     * @param tol Per-axis tolerance.
     * @param label Context label for failure messages.
     */
    void ExpectVectorEqTol(const Vector& actual,
                           const Vector& expected,
                           double tol,
                           const std::string& label)
    {
        NS_TEST_EXPECT_MSG_EQ_TOL(actual.x, expected.x, tol, label << " (X)");
        NS_TEST_EXPECT_MSG_EQ_TOL(actual.y, expected.y, tol, label << " (Y)");
        NS_TEST_EXPECT_MSG_EQ_TOL(actual.z, expected.z, tol, label << " (Z)");
    }

    /**
     * Verify quadratic TA-Info drift propagation when auto-update advances epochTime = Now(),
     * including sign-changing 1st derivative via taCommonDriftVariantSecPerSec2, continuous
     * gNB and UE common TA evaluation between broadcasts, and a mid-period SetSib19() update.
     */
    void RunAutoUpdateQuadraticTaDriftPropagationCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        std::vector<TxSib19Record> txSib19s;
        std::map<Time, Time> gnbCommonTaSamples;
        std::map<Time, Time> ueCommonTaSamples;
        NtnTaSimulatorCleanupGuard cleanup;

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<LeoCircularOrbitMobilityModel> satMob = CreateObject<LeoCircularOrbitMobilityModel>();
        satMob->SetAttribute("Altitude", DoubleValue(600.0));
        satMob->SetAttribute("Inclination", DoubleValue(53.0));
        satMob->SetAttribute("Resolution", TimeValue(Seconds(0)));
        satMob->SetAttribute("EarthRotationPeriod",
                             TimeValue(Seconds(nr_ntn::SIDEREAL_DAY_SECONDS)));
        satNodes.Get(0)->AggregateObject(satMob);
        satMob->SetPosition(Vector(0.0, 0.0, 0.0));

        NodeContainer ueNodes;
        ueNodes.Create(1);
        const Vector satGeo = satMob->GetGeographicPosition();
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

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

        gnbDlPhy->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordTxSib19, &txSib19s, Ptr<const MobilityModel>(satMob)));

        const double ta0 = 0.010;
        const double drift0 = 2.0e-4;
        const double driftVar0 = -4.0e-3;
        NrRrcSap::SystemInformationBlockType19 initSib19;
        initSib19.epochTime = Seconds(0);
        initSib19.taCommonSec = ta0;
        initSib19.taCommonDriftSecPerSec = drift0;
        initSib19.taCommonDriftVariantSecPerSec2 = driftVar0;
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

        // Sample gNB and UE common TA mid-period between SIB19 broadcasts
        for (uint32_t ms : {10u, 30u, 50u, 70u, 110u})
        {
            Simulator::Schedule(MilliSeconds(ms),
                                [gnbDlPhy, ueTa, &gnbCommonTaSamples, &ueCommonTaSamples]() {
                                    const Time now = Simulator::Now();
                                    gnbCommonTaSamples[now] = gnbDlPhy->GetCellCommonTa();
                                    ueCommonTaSamples[now] = ueTa->GetCommonTa(now);
                                });
        }

        // Mid-period SetSib19 update at t = 85 ms (dt = 15 ms to next broadcast at 100 ms)
        const Time updateEpoch = MilliSeconds(85);
        const double ta1 = 0.015;
        const double drift1 = -1.5e-4;
        const double driftVar1 = 2.0e-3;
        Simulator::Schedule(updateEpoch,
                            [gnbDlPhy, updateEpoch, ta1, drift1, driftVar1]() {
                                NrRrcSap::SystemInformationBlockType19 updated =
                                    gnbDlPhy->GetSib19();
                                updated.epochTime = updateEpoch;
                                updated.taCommonSec = ta1;
                                updated.taCommonDriftSecPerSec = drift1;
                                updated.taCommonDriftVariantSecPerSec2 = driftVar1;
                                gnbDlPhy->SetSib19(updated);
                            });

        Simulator::Stop(MilliSeconds(115));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(txSib19s.size(),
                              6u,
                              "Expected 6 periodic SIB19 broadcasts at 0, 20, 40, 60, 80, 100 ms");

        // Broadcasts 0..4 (t = 0, 20, 40, 60, 80 ms) propagate from t = 0
        for (size_t i = 0; i < 5; ++i)
        {
            const auto& rec = txSib19s[i];
            const Time expectedTime = MilliSeconds(static_cast<uint64_t>(i * 20));
            const double dt = expectedTime.GetSeconds();
            NS_TEST_EXPECT_MSG_EQ(rec.txTime, expectedTime, "Unexpected SIB19 TX timestamp");
            NS_TEST_EXPECT_MSG_EQ(rec.sib19.epochTime,
                                  expectedTime,
                                  "Auto-updated SIB19 epochTime must match TX time");
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonSec,
                                      EvalTaCommon(ta0, drift0, driftVar0, dt),
                                      1e-12,
                                      "Auto-updated SIB19 taCommonSec must propagate quadratic "
                                      "drift to new epochTime");
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonDriftSecPerSec,
                                      drift0 + driftVar0 * dt,
                                      1e-12,
                                      "Auto-updated SIB19 taCommonDriftSecPerSec must propagate "
                                      "2nd-derivative driftVariant to new epochTime");
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonDriftVariantSecPerSec2,
                                      driftVar0,
                                      1e-12,
                                      "SIB19 taCommonDriftVariantSecPerSec2 must remain constant");
            ExpectVectorEqTol(rec.sib19.satPositionEcef,
                              rec.liveSatEcef,
                              1e-3,
                              "Auto-updated SIB19 satPositionEcef must match live mobility");
            ExpectVectorEqTol(rec.sib19.satVelocityEcef,
                              rec.liveSatVel,
                              1e-6,
                              "Auto-updated SIB19 satVelocityEcef must match live mobility");
        }

        // Broadcast 5 (t = 100 ms) propagates across dt = 15 ms from the t = 85 ms SetSib19 update
        {
            const auto& rec = txSib19s[5];
            const double dtFromUpdate = (MilliSeconds(100) - updateEpoch).GetSeconds();
            NS_TEST_EXPECT_MSG_EQ(rec.txTime, MilliSeconds(100), "Sixth SIB19 TX at 100 ms");
            NS_TEST_EXPECT_MSG_EQ(rec.sib19.epochTime,
                                  MilliSeconds(100),
                                  "Sixth SIB19 epochTime must match 100 ms");
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonSec,
                                      EvalTaCommon(ta1, drift1, driftVar1, dtFromUpdate),
                                      1e-12,
                                      "Mid-period SetSib19 taCommonSec must propagate by "
                                      "(Now() - sib19.epochTime) = 15 ms, not 20 ms periodicity");
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonDriftSecPerSec,
                                      drift1 + driftVar1 * dtFromUpdate,
                                      1e-12,
                                      "Mid-period SetSib19 taCommonDriftSecPerSec must propagate "
                                      "by 15 ms");
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonDriftVariantSecPerSec2,
                                      driftVar1,
                                      1e-12,
                                      "Updated taCommonDriftVariantSecPerSec2 must be preserved");
        }

        // Stored gNB and last UE SIB19 payloads must match the 100 ms broadcast
        const auto storedGnbSib19 = gnbDlPhy->GetSib19();
        NS_TEST_EXPECT_MSG_EQ(storedGnbSib19.epochTime,
                              MilliSeconds(100),
                              "NrGnbPhy::GetSib19() epochTime must match latest auto-update");
        NS_TEST_EXPECT_MSG_EQ_TOL(storedGnbSib19.taCommonSec,
                                  txSib19s[5].sib19.taCommonSec,
                                  1e-12,
                                  "NrGnbPhy::GetSib19() taCommonSec must match broadcast");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(ueDlPhy->GetSib19RxCount(),
                                    6u,
                                    "UE must receive all 6 SIB19 broadcasts");
        const auto lastUeSib19 = ueDlPhy->GetLastSib19();
        NS_TEST_EXPECT_MSG_EQ(lastUeSib19.epochTime,
                              MilliSeconds(100),
                              "UE last received SIB19 epochTime must be 100 ms");
        NS_TEST_EXPECT_MSG_EQ_TOL(lastUeSib19.taCommonSec,
                                  txSib19s[5].sib19.taCommonSec,
                                  1e-12,
                                  "UE last received SIB19 taCommonSec must match broadcast");
        NS_TEST_EXPECT_MSG_EQ_TOL(lastUeSib19.taCommonDriftSecPerSec,
                                  txSib19s[5].sib19.taCommonDriftSecPerSec,
                                  1e-12,
                                  "UE last received SIB19 drift must match broadcast");

        // Mid-period continuous TA evaluation at gNB and UE
        for (uint32_t ms : {10u, 30u, 50u, 70u})
        {
            const Time sampleTime = MilliSeconds(ms);
            const double expectedTa = EvalTaCommon(ta0, drift0, driftVar0, sampleTime.GetSeconds());
            NS_TEST_EXPECT_MSG_EQ_TOL(gnbCommonTaSamples[sampleTime].GetSeconds(),
                                      expectedTa,
                                      2e-9,
                                      "gNB GetCellCommonTa() must stay continuous at " << ms
                                                                                       << " ms");
            NS_TEST_EXPECT_MSG_EQ_TOL(ueCommonTaSamples[sampleTime].GetSeconds(),
                                      expectedTa,
                                      2e-9,
                                      "UE GetCommonTa() must stay continuous at " << ms << " ms");
        }
        const double expectedAt110Ms =
            EvalTaCommon(ta1, drift1, driftVar1, (MilliSeconds(110) - updateEpoch).GetSeconds());
        NS_TEST_EXPECT_MSG_EQ_TOL(gnbCommonTaSamples[MilliSeconds(110)].GetSeconds(),
                                  expectedAt110Ms,
                                  2e-9,
                                  "gNB GetCellCommonTa() at 110 ms must track post-update curve");
        NS_TEST_EXPECT_MSG_EQ_TOL(ueCommonTaSamples[MilliSeconds(110)].GetSeconds(),
                                  expectedAt110Ms,
                                  2e-9,
                                  "UE GetCommonTa() at 110 ms must track post-update curve");
    }

    /**
     * Verify SetAutoUpdateSib19Ephemeris(false) preserves manually configured epochTime,
     * ephemeris, and TA-Info across repeated SIB19 broadcasts, keeps gNB/UE common TA and
     * ephemeris prediction continuous, and allows ntnUlSyncValidityDuration to expire.
     */
    void RunManualModePreservesEpochAndValidityCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        std::vector<TxSib19Record> txSib19s;
        NtnTaSimulatorCleanupGuard cleanup;

        const Vector refPoint(37.5665, 126.9780, 0.0);
        const Vector satGeo1(37.5665, 126.9780, 600000.0);
        const Vector satGeo2(38.2, 127.6, 600000.0);
        const Vector ueGeo(38.5, 127.8, 0.0);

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
        ueMob->SetGeographicPosition(ueGeo);
        ueNodes.Get(0)->AggregateObject(ueMob);

        const Vector manualPos = satMob->GetGeocentricPosition();
        const Vector manualVel(-4000.0, 5000.0, 4000.0);
        const Vector ueEcef = ueMob->GetGeocentricPosition();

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

        gnbDlPhy->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordTxSib19, &txSib19s, Ptr<const MobilityModel>(satMob)));

        const Time manualEpoch = MilliSeconds(5);
        const Time validityDuration = MilliSeconds(50);
        const double manualTa0 = 0.008;
        const double manualDrift0 = 3.0e-4;
        const double manualDriftVar = 2.0e-3;

        NrRrcSap::SystemInformationBlockType19 manualSib19;
        manualSib19.epochTime = manualEpoch;
        manualSib19.satPositionEcef = manualPos;
        manualSib19.satVelocityEcef = manualVel;
        manualSib19.taCommonSec = manualTa0;
        manualSib19.taCommonDriftSecPerSec = manualDrift0;
        manualSib19.taCommonDriftVariantSecPerSec2 = manualDriftVar;
        manualSib19.ntnUlSyncValidityDuration = validityDuration;

        gnbDlPhy->SetAutoUpdateSib19Ephemeris(false);
        gnbDlPhy->SetSib19(manualSib19);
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

        // Move underlying mobility to ensure it does not leak into manual SIB19
        Simulator::Schedule(MilliSeconds(15),
                            [satMob, satGeo2]() { satMob->SetGeographicPosition(satGeo2); });

        bool validAt30Ms = false;
        bool validAt50Ms = false;
        bool validAt70Ms = true;
        uint32_t rxCountAt70Ms = 0;
        Time gnbCommonAt50Ms;
        Time ueCommonAt50Ms;
        Time ueSpecificAt50Ms;

        Simulator::Schedule(MilliSeconds(30), [ueTa, &validAt30Ms]() {
            validAt30Ms = ueTa->IsUlSyncValid(Simulator::Now());
        });
        Simulator::Schedule(
            MilliSeconds(50),
            [gnbDlPhy, ueTa, &validAt50Ms, &gnbCommonAt50Ms, &ueCommonAt50Ms, &ueSpecificAt50Ms]() {
                const Time now = Simulator::Now();
                validAt50Ms = ueTa->IsUlSyncValid(now);
                gnbCommonAt50Ms = gnbDlPhy->GetCellCommonTa();
                ueCommonAt50Ms = ueTa->GetCommonTa(now);
                ueSpecificAt50Ms = ueTa->GetUeSpecificTa(now);
            });
        Simulator::Schedule(MilliSeconds(70), [ueTa, ueDlPhy, &validAt70Ms, &rxCountAt70Ms]() {
            validAt70Ms = ueTa->IsUlSyncValid(Simulator::Now());
            rxCountAt70Ms = ueDlPhy->GetSib19RxCount();
        });

        Simulator::Stop(MilliSeconds(85));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(txSib19s.size(),
                              5u,
                              "Expected 5 manual SIB19 broadcasts at 0, 20, 40, 60, 80 ms");
        for (size_t i = 0; i < txSib19s.size(); ++i)
        {
            const auto& rec = txSib19s[i];
            NS_TEST_EXPECT_MSG_EQ(rec.sib19.epochTime,
                                  manualEpoch,
                                  "Manual SIB19 epochTime must not be overwritten on broadcast "
                                      << i);
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonSec,
                                      manualTa0,
                                      1e-12,
                                      "Manual SIB19 taCommonSec must be preserved verbatim");
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonDriftSecPerSec,
                                      manualDrift0,
                                      1e-12,
                                      "Manual SIB19 taCommonDriftSecPerSec must be preserved");
            NS_TEST_EXPECT_MSG_EQ_TOL(rec.sib19.taCommonDriftVariantSecPerSec2,
                                      manualDriftVar,
                                      1e-12,
                                      "Manual SIB19 taCommonDriftVariantSecPerSec2 must be "
                                      "preserved");
            ExpectVectorEqTol(rec.sib19.satPositionEcef,
                              manualPos,
                              1e-3,
                              "Manual SIB19 satPositionEcef must remain frozen");
            ExpectVectorEqTol(rec.sib19.satVelocityEcef,
                              manualVel,
                              1e-6,
                              "Manual SIB19 satVelocityEcef must remain frozen");
        }

        NS_TEST_EXPECT_MSG_EQ(gnbDlPhy->GetSib19().epochTime,
                              manualEpoch,
                              "NrGnbPhy::GetSib19() must preserve manual epochTime");
        NS_TEST_EXPECT_MSG_EQ(ueDlPhy->GetLastSib19().epochTime,
                              manualEpoch,
                              "UE last received SIB19 must preserve manual epochTime");

        // At t = 50 ms (dt = 45 ms since manualEpoch = 5 ms), after the 40 ms broadcast arrived
        const double dt50 = (MilliSeconds(50) - manualEpoch).GetSeconds();
        const double expectedCommon50 = EvalTaCommon(manualTa0, manualDrift0, manualDriftVar, dt50);
        NS_TEST_EXPECT_MSG_EQ_TOL(gnbCommonAt50Ms.GetSeconds(),
                                  expectedCommon50,
                                  2e-9,
                                  "gNB GetCellCommonTa() at 50 ms must accumulate full 45 ms "
                                  "drift from manual epochTime without sawtooth reset");
        NS_TEST_EXPECT_MSG_EQ_TOL(ueCommonAt50Ms.GetSeconds(),
                                  expectedCommon50,
                                  2e-9,
                                  "UE GetCommonTa() at 50 ms must accumulate full 45 ms drift "
                                  "from manual epochTime");

        const Vector expectedPredSat50(manualPos.x + manualVel.x * dt50,
                                       manualPos.y + manualVel.y * dt50,
                                       manualPos.z + manualVel.z * dt50);
        const double expectedUeSpecific50 =
            2.0 * CalculateDistance(ueEcef, expectedPredSat50) / nr_ntn::SPEED_OF_LIGHT_MPS;
        NS_TEST_EXPECT_MSG_EQ_TOL(ueSpecificAt50Ms.GetSeconds(),
                                  expectedUeSpecific50,
                                  2e-9,
                                  "UE open-loop ephemeris prediction at 50 ms must use manual "
                                  "epochTime (dt = 45 ms), not broadcast time (dt = 10 ms)");

        // Validity window is [5 ms, 55 ms]: valid at 30 ms and 50 ms, expired at 70 ms
        NS_TEST_EXPECT_MSG_EQ(validAt30Ms, true, "UL sync must be valid at 30 ms");
        NS_TEST_EXPECT_MSG_EQ(validAt50Ms, true, "UL sync must be valid at 50 ms");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(rxCountAt70Ms,
                                    4u,
                                    "UE must have received the 60 ms SIB19 broadcast before 70 ms");
        NS_TEST_EXPECT_MSG_EQ(validAt70Ms,
                              false,
                              "UL sync must expire after manual epochTime + validityDuration even "
                              "when periodic SIB19 broadcasts continue");
    }

    /**
     * Verify toggling SetAutoUpdateSib19Ephemeris ON -> OFF -> ON freezes epochTime during OFF
     * without requiring a new SetSib19() call and propagates across the full multi-period gap
     * (Now() - sib19.epochTime) when re-enabled.
     */
    void RunAutoUpdateToggleContinuityCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        std::vector<TxSib19Record> txSib19s;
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
        gnbPhy->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordTxSib19, &txSib19s, Ptr<const MobilityModel>(satMob)));

        const double ta0 = 0.012;
        const double drift0 = 1.5e-4;
        const double driftVar = -2.0e-3;
        NrRrcSap::SystemInformationBlockType19 initSib19;
        initSib19.epochTime = Seconds(0);
        initSib19.taCommonSec = ta0;
        initSib19.taCommonDriftSecPerSec = drift0;
        initSib19.taCommonDriftVariantSecPerSec2 = driftVar;
        gnbPhy->SetSib19(initSib19);
        gnbPhy->SetSib19Periodicity(MilliSeconds(20));

        Time gnbCommonAt50Ms;
        Time gnbCommonAt90Ms;
        Simulator::Schedule(MilliSeconds(25),
                            [gnbPhy]() { gnbPhy->SetAutoUpdateSib19Ephemeris(false); });
        Simulator::Schedule(MilliSeconds(50),
                            [gnbPhy, &gnbCommonAt50Ms]() { gnbCommonAt50Ms = gnbPhy->GetCellCommonTa(); });
        Simulator::Schedule(MilliSeconds(65),
                            [gnbPhy]() { gnbPhy->SetAutoUpdateSib19Ephemeris(true); });
        Simulator::Schedule(MilliSeconds(90),
                            [gnbPhy, &gnbCommonAt90Ms]() { gnbCommonAt90Ms = gnbPhy->GetCellCommonTa(); });

        Simulator::Stop(MilliSeconds(95));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(txSib19s.size(),
                              5u,
                              "Expected 5 broadcasts at 0, 20, 40, 60, 80 ms");

        const Vector expectedPosAt20(initPos.x + vel.x * 0.020,
                                     initPos.y + vel.y * 0.020,
                                     initPos.z + vel.z * 0.020);
        const Vector expectedPosAt80(initPos.x + vel.x * 0.080,
                                     initPos.y + vel.y * 0.080,
                                     initPos.z + vel.z * 0.080);

        // Broadcast 0 (0 ms) and 1 (20 ms): auto-update ON
        NS_TEST_EXPECT_MSG_EQ(txSib19s[0].sib19.epochTime, Seconds(0), "0 ms broadcast epoch");
        NS_TEST_EXPECT_MSG_EQ(txSib19s[1].sib19.epochTime,
                              MilliSeconds(20),
                              "20 ms broadcast epoch");
        NS_TEST_EXPECT_MSG_EQ_TOL(txSib19s[1].sib19.taCommonSec,
                                  EvalTaCommon(ta0, drift0, driftVar, 0.020),
                                  1e-12,
                                  "20 ms broadcast taCommonSec");

        // Broadcasts 2 (40 ms) and 3 (60 ms): auto-update OFF -> frozen at 20 ms snapshot
        for (size_t idx : {size_t(2), size_t(3)})
        {
            NS_TEST_EXPECT_MSG_EQ(txSib19s[idx].sib19.epochTime,
                                  MilliSeconds(20),
                                  "Frozen SIB19 broadcast must keep 20 ms epochTime");
            NS_TEST_EXPECT_MSG_EQ_TOL(txSib19s[idx].sib19.taCommonSec,
                                      EvalTaCommon(ta0, drift0, driftVar, 0.020),
                                      1e-12,
                                      "Frozen SIB19 broadcast must keep 20 ms taCommonSec");
            NS_TEST_EXPECT_MSG_EQ_TOL(txSib19s[idx].sib19.taCommonDriftSecPerSec,
                                      drift0 + driftVar * 0.020,
                                      1e-12,
                                      "Frozen SIB19 broadcast must keep 20 ms drift");
            ExpectVectorEqTol(txSib19s[idx].sib19.satPositionEcef,
                              expectedPosAt20,
                              1e-3,
                              "Frozen SIB19 broadcast must keep 20 ms satPositionEcef");
        }

        // Broadcast 4 (80 ms): auto-update re-enabled -> full 60 ms jump from 20 ms to 80 ms
        NS_TEST_EXPECT_MSG_EQ(txSib19s[4].sib19.epochTime,
                              MilliSeconds(80),
                              "Re-enabled auto-update must advance epochTime to 80 ms");
        NS_TEST_EXPECT_MSG_EQ_TOL(txSib19s[4].sib19.taCommonSec,
                                  EvalTaCommon(ta0, drift0, driftVar, 0.080),
                                  1e-12,
                                  "Re-enabled auto-update must propagate taCommonSec across full "
                                  "60 ms gap (20 ms -> 80 ms)");
        NS_TEST_EXPECT_MSG_EQ_TOL(txSib19s[4].sib19.taCommonDriftSecPerSec,
                                  drift0 + driftVar * 0.080,
                                  1e-12,
                                  "Re-enabled auto-update must propagate drift across full 60 ms "
                                  "gap");
        ExpectVectorEqTol(txSib19s[4].sib19.satPositionEcef,
                          expectedPosAt80,
                          1e-3,
                          "Re-enabled auto-update must refresh satPositionEcef at 80 ms");

        // Continuous gNB GetCellCommonTa() across OFF and resumed ON intervals
        NS_TEST_EXPECT_MSG_EQ_TOL(gnbCommonAt50Ms.GetSeconds(),
                                  EvalTaCommon(ta0, drift0, driftVar, 0.050),
                                  2e-9,
                                  "gNB GetCellCommonTa() at 50 ms must remain continuous while "
                                  "auto-update is disabled");
        NS_TEST_EXPECT_MSG_EQ_TOL(gnbCommonAt90Ms.GetSeconds(),
                                  EvalTaCommon(ta0, drift0, driftVar, 0.090),
                                  2e-9,
                                  "gNB GetCellCommonTa() at 90 ms must remain continuous after "
                                  "auto-update is re-enabled");
    }

    /**
     * Verify that when auto-update is enabled but the gNB spectrum PHY has no mobility model
     * (so ephemeris cannot be refreshed), QueueSib19() preserves epochTime and TA-Info rather
     * than stamping epochTime = Now() onto stale coordinates.
     */
    void RunMissingMobilityPreservesEpochCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        std::vector<TxSib19Record> txSib19s;
        NtnTaSimulatorCleanupGuard cleanup;

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<ConstantPositionMobilityModel> satMob = CreateObject<ConstantPositionMobilityModel>();
        satMob->SetPosition(Vector(6971000.0, 0.0, 0.0));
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
        gnbPhy->GetSpectrumPhy()->SetMobility(nullptr);
        gnbPhy->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordTxSib19, &txSib19s, Ptr<const MobilityModel>(nullptr)));

        const Time fixedEpoch = MilliSeconds(7);
        const Vector fixedPos(6971000.0, 1000.0, 2000.0);
        const Vector fixedVel(0.0, 7558.0, 0.0);
        const double fixedTa0 = 0.006;
        const double fixedDrift0 = 5.0e-5;
        const double fixedDriftVar = 1.0e-3;

        NrRrcSap::SystemInformationBlockType19 sib19;
        sib19.epochTime = fixedEpoch;
        sib19.satPositionEcef = fixedPos;
        sib19.satVelocityEcef = fixedVel;
        sib19.taCommonSec = fixedTa0;
        sib19.taCommonDriftSecPerSec = fixedDrift0;
        sib19.taCommonDriftVariantSecPerSec2 = fixedDriftVar;
        gnbPhy->SetAutoUpdateSib19Ephemeris(true);
        gnbPhy->SetSib19(sib19);
        gnbPhy->SetSib19Periodicity(MilliSeconds(20));

        Time gnbCommonAt35Ms;
        Simulator::Schedule(MilliSeconds(35), [gnbPhy, &gnbCommonAt35Ms]() {
            gnbCommonAt35Ms = gnbPhy->GetCellCommonTa();
        });

        Simulator::Stop(MilliSeconds(45));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(txSib19s.size(),
                              3u,
                              "Expected 3 broadcasts at 0, 20, 40 ms without mobility");
        for (size_t i = 0; i < txSib19s.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(txSib19s[i].sib19.epochTime,
                                  fixedEpoch,
                                  "Missing mobility must preserve SIB19 epochTime on broadcast "
                                      << i);
            NS_TEST_EXPECT_MSG_EQ_TOL(txSib19s[i].sib19.taCommonSec,
                                      fixedTa0,
                                      1e-12,
                                      "Missing mobility must preserve taCommonSec");
            NS_TEST_EXPECT_MSG_EQ_TOL(txSib19s[i].sib19.taCommonDriftSecPerSec,
                                      fixedDrift0,
                                      1e-12,
                                      "Missing mobility must preserve taCommonDriftSecPerSec");
            ExpectVectorEqTol(txSib19s[i].sib19.satPositionEcef,
                              fixedPos,
                              1e-3,
                              "Missing mobility must preserve satPositionEcef");
            ExpectVectorEqTol(txSib19s[i].sib19.satVelocityEcef,
                              fixedVel,
                              1e-6,
                              "Missing mobility must preserve satVelocityEcef");
        }

        NS_TEST_EXPECT_MSG_EQ_TOL(
            gnbCommonAt35Ms.GetSeconds(),
            EvalTaCommon(fixedTa0, fixedDrift0, fixedDriftVar, (MilliSeconds(35) - fixedEpoch).GetSeconds()),
            2e-9,
            "gNB GetCellCommonTa() at 35 ms must evaluate from preserved epochTime = 7 ms");
    }

    void DoRun() override
    {
        RunAutoUpdateQuadraticTaDriftPropagationCheck();
        RunManualModePreservesEpochAndValidityCheck();
        RunAutoUpdateToggleContinuityCheck();
        RunMissingMobilityPreservesEpochCheck();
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

/**
 * @ingroup tests
 * @brief Verify NrGnbPhy::DoStartSlot() dispatches RARs, UL DATA DCIs, and UL SRS DCIs
 *        from FDD UL carriers during empty startup slots 0..K_offset+3 without silent drops
 *        (3GPP TS 38.321 Sec. 5.1.4, TS 38.213 Sec. 8.2, TS 38.214 Sec. 6.1.2.1).
 */
class NrNtnGnbPhyEmptySlotUlCtrlDispatchTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnGnbPhyEmptySlotUlCtrlDispatchTestCase()
        : TestCase("Verify NrGnbPhy::DoStartSlot() dispatches RAR, UL DATA DCI, and UL SRS DCI "
                   "on empty FDD UL slots 0..K_offset+3 per TS 38.321 Sec. 5.1.4, TS 38.213 "
                   "Sec. 8.2, and TS 38.214 Sec. 6.1.2.1")
    {
    }

  private:
    /**
     * @brief Captured gNB DL PHY RAR transmission record.
     */
    struct RecordedRarTx
    {
        uint64_t slot{0};    ///< Monotonic DL slot index where RAR was transmitted
        uint8_t rapId{255};  ///< RA preamble ID inside RAR payload
        uint32_t k2Delay{0}; ///< K2 + K_offset delay stamped into RAR payload
        uint16_t rnti{0};    ///< Temporary C-RNTI assigned in RAR Msg3 grant
    };

    /**
     * @brief Captured UL DCI (DATA or SRS) transmission or UE reception record.
     */
    struct RecordedUlDci
    {
        uint64_t slot{0};                                             ///< Monotonic slot index
        uint16_t rnti{0};                                             ///< Target UE RNTI
        DciInfoElementTdma::VarTtiType type{DciInfoElementTdma::SRS}; ///< DATA or SRS
        uint32_t kDelay{0};                                           ///< K2 + K_offset delay
    };

    /**
     * @brief Aggregated trace audit state for empty-slot UL control dispatch tests.
     */
    struct EmptySlotCtrlAudit
    {
        std::vector<RecordedRarTx> txRars;           ///< RARs transmitted by paired DL PHY
        std::vector<RecordedUlDci> txUlDataDcis;     ///< UL DATA DCIs transmitted by DL PHY
        std::vector<RecordedUlDci> txUlSrsDcis;      ///< UL SRS DCIs transmitted by DL PHY
        std::vector<RecordedUlDci> ueRxUlDataDcis;   ///< UL DATA DCIs received by UE DL PHY
        std::vector<RecordedUlDci> ueRxUlSrsDcis;    ///< UL SRS DCIs received by UE DL PHY
        std::map<uint64_t, uint32_t> ulSlotDataSym;  ///< UL PHY SlotDataStats usedSym per slot
        std::map<uint64_t, uint32_t> ulSlotCtrlSym;  ///< UL PHY SlotCtrlStats usedSym per slot
    };

    /**
     * @brief Handles built FDD cell components for a sub-test run.
     */
    struct FddTestCell
    {
        Ptr<NrChannelHelper> channelHelper;     ///< Channel helper kept alive through run
        Ptr<NrPointToPointEpcHelper> epcHelper; ///< EPC helper kept alive through run
        Ptr<IdealBeamformingHelper> bfHelper;   ///< Beamforming helper kept alive through run
        Ptr<NrHelper> nrHelper;                 ///< NR helper kept alive through run
        NodeContainer gnbNodes;                 ///< gNB node container
        NodeContainer ueNodes;                  ///< UE node container
        NetDeviceContainer gnbDevs;             ///< gNB NetDevice container
        NetDeviceContainer ueDevs;              ///< UE NetDevice container
        Ptr<NrGnbPhy> gnbDlPhy;                 ///< Paired DL PHY receiving routed UL control msgs
        Ptr<NrGnbPhy> gnbUlPhy;                 ///< FDD UL-only PHY under test
        Ptr<NrGnbMac> gnbUlMac;                 ///< FDD UL MAC
        Ptr<NrUePhy> ueDlPhy;                   ///< UE DL PHY paired with gnbDlPhy
        Ptr<NrUePhy> ueUlPhy;                   ///< UE UL PHY receiving routed UL_DCI messages
        uint8_t ulBwpId{1};                     ///< gNB UL BWP ID
        uint8_t dlBwpId{0};                     ///< gNB paired DL BWP ID
        uint16_t ueRnti{0};                     ///< Pre-registered UE C-RNTI
    };

    /**
     * Trace sink recording RAR, UL DATA DCI, and UL SRS DCI transmitted by gNB DL PHY.
     *
     * @param audit Destination audit struct.
     * @param sfn Transmitting slot SfnSf.
     * @param nodeId Transmitting cell/node ID.
     * @param rnti Control RNTI.
     * @param bwpId Transmitting BWP ID.
     * @param msg Transmitted control message.
     */
    static void RecordGnbTxCtrl(EmptySlotCtrlAudit* audit,
                                SfnSf sfn,
                                uint16_t nodeId,
                                uint16_t rnti,
                                uint8_t bwpId,
                                Ptr<const NrControlMessage> msg)
    {
        (void)nodeId;
        (void)rnti;
        (void)bwpId;
        if (!msg)
        {
            return;
        }
        const uint64_t slot = sfn.Normalize();
        if (msg->GetMessageType() == NrControlMessage::RAR)
        {
            auto rarMsg = DynamicCast<const NrRarMessage>(msg);
            if (!rarMsg)
            {
                return;
            }
            for (auto it = rarMsg->RarListBegin(); it != rarMsg->RarListEnd(); ++it)
            {
                RecordedRarTx rec;
                rec.slot = slot;
                rec.rapId = it->rarPayload.raPreambleId;
                rec.k2Delay = it->rarPayload.k2Delay;
                rec.rnti = it->rarPayload.ulMsg3Dci ? it->rarPayload.ulMsg3Dci->m_rnti : 0;
                audit->txRars.push_back(rec);
            }
        }
        else if (msg->GetMessageType() == NrControlMessage::UL_DCI)
        {
            auto dciMsg = ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
            auto dci = dciMsg ? dciMsg->GetDciInfoElement() : nullptr;
            if (!dci)
            {
                return;
            }
            RecordedUlDci rec{slot, dci->m_rnti, dci->m_type, dciMsg->GetKDelay()};
            if (dci->m_type == DciInfoElementTdma::DATA)
            {
                audit->txUlDataDcis.push_back(rec);
            }
            else if (dci->m_type == DciInfoElementTdma::SRS)
            {
                audit->txUlSrsDcis.push_back(rec);
            }
        }
    }

    /**
     * Trace sink recording UL DATA DCI and UL SRS DCI received by UE DL PHY.
     *
     * @param audit Destination audit struct.
     * @param sfn Receiving slot SfnSf.
     * @param nodeId UE node ID.
     * @param rnti UE RNTI.
     * @param bwpId Receiving BWP ID.
     * @param msg Received control message.
     */
    static void RecordUeRxCtrl(EmptySlotCtrlAudit* audit,
                               SfnSf sfn,
                               uint16_t nodeId,
                               uint16_t rnti,
                               uint8_t bwpId,
                               Ptr<const NrControlMessage> msg)
    {
        (void)nodeId;
        (void)rnti;
        (void)bwpId;
        if (!msg || msg->GetMessageType() != NrControlMessage::UL_DCI)
        {
            return;
        }
        auto dciMsg = ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
        auto dci = dciMsg ? dciMsg->GetDciInfoElement() : nullptr;
        if (!dci)
        {
            return;
        }
        RecordedUlDci rec{sfn.Normalize(), dci->m_rnti, dci->m_type, dciMsg->GetKDelay()};
        if (dci->m_type == DciInfoElementTdma::DATA)
        {
            audit->ueRxUlDataDcis.push_back(rec);
        }
        else if (dci->m_type == DciInfoElementTdma::SRS)
        {
            audit->ueRxUlSrsDcis.push_back(rec);
        }
    }

    /**
     * Trace sink recording gNB UL PHY SlotDataStats usedSym per slot.
     *
     * @param out Map from monotonic slot index to used data symbols.
     * @param sfnSf Slot SfnSf.
     * @param scheduledUe Number of scheduled UEs.
     * @param usedReg Used REGs.
     * @param usedSym Used data symbols.
     * @param availableRb Available RBs.
     * @param availableSym Available data symbols.
     * @param bwpId BWP ID.
     * @param cellId Cell ID.
     */
    static void RecordUlSlotDataStats(std::map<uint64_t, uint32_t>* out,
                                      const SfnSf& sfnSf,
                                      uint32_t scheduledUe,
                                      uint32_t usedReg,
                                      uint32_t usedSym,
                                      uint32_t availableRb,
                                      uint32_t availableSym,
                                      uint16_t bwpId,
                                      uint16_t cellId)
    {
        (void)scheduledUe;
        (void)usedReg;
        (void)availableRb;
        (void)availableSym;
        (void)bwpId;
        (void)cellId;
        (*out)[sfnSf.Normalize()] = usedSym;
    }

    /**
     * Trace sink recording gNB UL PHY SlotCtrlStats usedSym per slot.
     *
     * @param out Map from monotonic slot index to used control symbols.
     * @param sfnSf Slot SfnSf.
     * @param scheduledUe Number of scheduled UEs.
     * @param usedReg Used REGs.
     * @param usedSym Used control symbols.
     * @param availableRb Available RBs.
     * @param availableSym Available control symbols.
     * @param bwpId BWP ID.
     * @param cellId Cell ID.
     */
    static void RecordUlSlotCtrlStats(std::map<uint64_t, uint32_t>* out,
                                      const SfnSf& sfnSf,
                                      uint32_t scheduledUe,
                                      uint32_t usedReg,
                                      uint32_t usedSym,
                                      uint32_t availableRb,
                                      uint32_t availableSym,
                                      uint16_t bwpId,
                                      uint16_t cellId)
    {
        (void)scheduledUe;
        (void)usedReg;
        (void)availableRb;
        (void)availableSym;
        (void)bwpId;
        (void)cellId;
        (*out)[sfnSf.Normalize()] = usedSym;
    }

    /**
     * Build a pre-queued future UL SlotAllocInfo for slot 0 boundary dispatch testing.
     *
     * @param numerology Configured NR numerology mu.
     * @param targetSlot Monotonic target UL slot index (0 + K2).
     * @param ulBwpId UL BWP ID.
     * @param numRbgs Number of RBGs in the UL BWP.
     * @param type VarTtiType (MSG3, DATA, or SRS).
     * @param rnti Target UE RNTI.
     * @param rapId RA preamble ID (used only when type == MSG3).
     * @return Populated UL SlotAllocInfo ready for SetSlotAllocInfo().
     */
    static SlotAllocInfo CreatePreQueuedUlSlotAlloc(uint8_t numerology,
                                                    uint64_t targetSlot,
                                                    uint8_t ulBwpId,
                                                    uint32_t numRbgs,
                                                    DciInfoElementTdma::VarTtiType type,
                                                    uint16_t rnti,
                                                    uint8_t rapId)
    {
        SfnSf targetSfn(0, 0, 0, numerology);
        targetSfn.Add(static_cast<uint32_t>(targetSlot));
        SlotAllocInfo alloc(targetSfn);
        alloc.m_type = SlotAllocInfo::UL;

        const uint8_t symStart = (type == DciInfoElementTdma::SRS) ? 12 : 1;
        const uint8_t numSym = (type == DciInfoElementTdma::SRS) ? 1 : 4;
        const uint32_t tbSize = (type == DciInfoElementTdma::SRS) ? 0 : 20;

        auto dci = std::make_shared<DciInfoElementTdma>(rnti,
                                                        DciInfoElementTdma::UL,
                                                        symStart,
                                                        numSym,
                                                        0,
                                                        1,
                                                        nullptr,
                                                        tbSize,
                                                        1,
                                                        0,
                                                        type,
                                                        ulBwpId,
                                                        0);
        dci->m_rbgBitmask.assign(std::max<uint32_t>(1u, numRbgs), true);
        if (type == DciInfoElementTdma::DATA)
        {
            dci->m_harqProcess = 31;
            dci->m_harqFeedbackDisabled = true;
        }
        alloc.m_varTtiAllocInfo.emplace_back(dci);
        alloc.m_numSymAlloc = alloc.GetAllocInfoNumSymbols();

        if (type == DciInfoElementTdma::MSG3)
        {
            NrBuildRarListElement_s rarElem;
            rarElem.raPreambleId = rapId;
            rarElem.ulMsg3Dci = dci;
            alloc.m_buildRarList.push_back(rarElem);
        }
        return alloc;
    }

    /**
     * Build a deterministic standalone FDD gNB+UE cell for empty-slot UL control dispatch tests.
     *
     * @param numerology 3GPP NR numerology mu.
     * @param kOffsetSlots Cell-specific K_offset in slots.
     * @param enableSrsInUlSlots Whether scheduler allocates periodic SRS in UL slots.
     * @param srsPeriodicity SRS StartingPeriodicity when SRS is enabled.
     * @param useUlBeforeDlOrder If true, creates 3 BWPs (DL0, UL1, DL2) and routes UL1 -> DL2
     *        so UL PHY runs StartSlot() before its paired DL PHY on every slot boundary.
     * @param audit Destination audit struct whose trace sinks are connected.
     * @return Populated FddTestCell handles.
     */
    static FddTestCell BuildFddCell(uint8_t numerology,
                                    uint32_t kOffsetSlots,
                                    bool enableSrsInUlSlots,
                                    uint32_t srsPeriodicity,
                                    bool useUlBeforeDlOrder,
                                    EmptySlotCtrlAudit* audit)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                           TimeValue(Seconds(2.0)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                           TimeValue(Seconds(2.0)));
        if (enableSrsInUlSlots)
        {
            Config::SetDefault("ns3::NrMacSchedulerSrsDefault::StartingPeriodicity",
                               UintegerValue(srsPeriodicity));
        }

        FddTestCell cell;
        cell.gnbNodes.Create(1);
        cell.ueNodes.Create(1);

        Ptr<ConstantPositionMobilityModel> gnbMob = CreateObject<ConstantPositionMobilityModel>();
        gnbMob->SetPosition(Vector(0.0, 0.0, 25.0));
        cell.gnbNodes.Get(0)->AggregateObject(gnbMob);

        Ptr<ConstantPositionMobilityModel> ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(100.0, 0.0, 1.5));
        cell.ueNodes.Get(0)->AggregateObject(ueMob);

        const double bwHz = (numerology >= 2) ? 40e6 : 10e6;
        CcBwpCreator ccBwpCreator;
        OperationBandInfo band0 = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.185e9, bwHz, 1));
        OperationBandInfo band1 = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.995e9, bwHz, 1));
        OperationBandInfo band2;

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        cell.channelHelper = CreateObject<NrChannelHelper>();
        cell.channelHelper->ConfigureFactories("RMa", "LOS", "ThreeGpp");
        cell.channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        cell.channelHelper->SetPropagationDelayModel(delayModel);

        BandwidthPartInfoPtrVector allBwps;
        if (useUlBeforeDlOrder)
        {
            band2 = ccBwpCreator.CreateOperationBandContiguousCc(
                CcBwpCreator::SimpleOperationBandConf(2.265e9, bwHz, 1));
            cell.channelHelper->AssignChannelsToBands({band0, band1, band2});
            allBwps = CcBwpCreator::GetAllBwps({band0, band1, band2});
        }
        else
        {
            cell.channelHelper->AssignChannelsToBands({band0, band1});
            allBwps = CcBwpCreator::GetAllBwps({band0, band1});
        }

        cell.epcHelper = CreateObject<NrPointToPointEpcHelper>();
        cell.bfHelper = CreateObject<IdealBeamformingHelper>();
        cell.bfHelper->SetAttribute("BeamformingMethod",
                                    TypeIdValue(DirectPathBeamforming::GetTypeId()));

        cell.nrHelper = CreateObject<NrHelper>();
        cell.nrHelper->SetEpcHelper(cell.epcHelper);
        cell.nrHelper->SetBeamformingHelper(cell.bfHelper);
        cell.nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        cell.nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        cell.nrHelper->SetSchedulerAttribute("EnableSrsInUlSlots",
                                             BooleanValue(enableSrsInUlSlots));
        cell.nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffsetSlots + 32));
        cell.nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        cell.nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));

        cell.gnbDevs = cell.nrHelper->InstallGnbDevice(cell.gnbNodes, allBwps);
        cell.ueDevs = cell.nrHelper->InstallUeDevice(cell.ueNodes, allBwps);

        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(cell.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(cell.ueDevs.Get(0));

        cell.ulBwpId = 1;
        cell.dlBwpId = useUlBeforeDlOrder ? 2 : 0;

        Ptr<NrGnbPhy> phy0 = gnbDev->GetPhy(0);
        phy0->SetAttribute("Numerology", UintegerValue(numerology));
        phy0->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        phy0->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        phy0->SetTxPower(30.0);

        Ptr<NrGnbPhy> phy1 = gnbDev->GetPhy(1);
        phy1->SetAttribute("Numerology", UintegerValue(numerology));
        phy1->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        phy1->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));

        if (useUlBeforeDlOrder)
        {
            Ptr<NrGnbPhy> phy2 = gnbDev->GetPhy(2);
            phy2->SetAttribute("Numerology", UintegerValue(numerology));
            phy2->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
            phy2->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
            phy2->SetTxPower(30.0);
            gnbDev->GetBwpManager()->SetOutputLink(1, 2);
        }

        cell.gnbDlPhy = gnbDev->GetPhy(cell.dlBwpId);
        cell.gnbUlPhy = gnbDev->GetPhy(cell.ulBwpId);
        cell.gnbUlMac = gnbDev->GetMac(cell.ulBwpId);
        cell.ueDlPhy = ueDev->GetPhy(cell.dlBwpId);
        cell.ueUlPhy = ueDev->GetPhy(cell.ulBwpId);

        // Configure the cell and pre-register a connected C-RNTI (50, disjoint from RACH
        // T-C-RNTIs starting at 1) on both gNB and UE without initiating unsolicited RACH,
        // so UL DATA and UL SRS scheduling are active from slot 0.
        constexpr uint16_t TEST_RNTI = 50;
        gnbDev->ConfigureCell();
        cell.gnbUlMac->GetGnbCmacSapProvider()->AddUe(TEST_RNTI);
        cell.gnbUlPhy->GetGnbCphySapProvider()->AddUe(TEST_RNTI);

        ueDev->GetRrc()->SetPrimaryDlIndex(cell.dlBwpId);
        ueDev->GetRrc()->SetPrimaryUlIndex(cell.ulBwpId);
        for (uint32_t i = 0; i < gnbDev->GetCcMapSize(); ++i)
        {
            const auto& gnbSched = gnbDev->GetScheduler(i);
            const auto& gnbPhy = gnbDev->GetPhy(i);
            const uint32_t arfcn = gnbDev->GetBwpArfcn(i);
            const uint16_t ueBwpId = ueDev->GetArfcnBwpId(arfcn);
            ueDev->GetPhy(ueBwpId)->RegisterToGnb(gnbDev->GetCellId());
            ueDev->GetMac(ueBwpId)->SetNumHarqProcess(gnbDev->GetMac(i)->GetNumHarqProcess());
            ueDev->GetRrc()->ReconfigureFromSib1(ueBwpId,
                                                 gnbDev->GetCellId(),
                                                 gnbSched->GetDlCtrlSyms(),
                                                 gnbSched->GetUlCtrlSyms(),
                                                 gnbPhy->GetSymbolsPerSlot(),
                                                 gnbPhy->GetNumerology(),
                                                 gnbPhy->GetPattern(),
                                                 gnbPhy->GetNumRbPerRbg());
            ueDev->GetPhy(ueBwpId)->GetUeCphySapProvider()->SetDlBandwidth(
                gnbDev->GetBwpDlBandwidth(i));
            ueDev->GetPhy(ueBwpId)->GetUeCphySapProvider()->SetRnti(TEST_RNTI);
            ueDev->GetMac(ueBwpId)->GetUeCmacSapProvider()->SetRnti(TEST_RNTI);
            gnbPhy->RegisterUe(ueDev->GetImsi(), ueDev);
        }
        cell.ueRnti = TEST_RNTI;

        cell.gnbDlPhy->TraceConnectWithoutContext("GnbPhyTxedCtrlMsgsTrace",
                                                  MakeBoundCallback(&RecordGnbTxCtrl, audit));
        // NrUeNetDevice::RouteIngoingCtrlMsgs routes received UL_DCI messages to the UE UL BWP.
        cell.ueUlPhy->TraceConnectWithoutContext("UePhyRxedCtrlMsgsTrace",
                                                 MakeBoundCallback(&RecordUeRxCtrl, audit));
        cell.gnbUlPhy->TraceConnectWithoutContext(
            "SlotDataStats",
            MakeBoundCallback(&RecordUlSlotDataStats, &audit->ulSlotDataSym));
        cell.gnbUlPhy->TraceConnectWithoutContext(
            "SlotCtrlStats",
            MakeBoundCallback(&RecordUlSlotCtrlStats, &audit->ulSlotCtrlSym));

        return cell;
    }

    /**
     * Sub-test 1: Verify RARs on FDD UL carrier are dispatched across empty slots 0..K_offset+3
     * (slot 0 boundary, slot 2, slot 3, last empty slot K_offset+3 = 23) as well as control
     * slot K_offset+4 = 24, with k2Delay == N2 + K_offset (TS 38.321 Sec. 5.1.4, TS 38.213
     * Sec. 8.2).
     */
    void RunRarEarlySlotsCheck()
    {
        constexpr uint32_t K_OFFSET = 20;
        constexpr uint32_t N2_DELAY = 2;
        constexpr uint32_t K2_DELAY = N2_DELAY + K_OFFSET;

        EmptySlotCtrlAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;
        auto cell = BuildFddCell(0, K_OFFSET, false, 80, false, &audit);

        const uint32_t numRbgs =
            (cell.gnbUlPhy->GetRbNum() + cell.gnbUlPhy->GetNumRbPerRbg() - 1) /
            cell.gnbUlPhy->GetNumRbPerRbg();

        // 1. Earliest boundary slot 0: pre-queue MSG3 + RAR for target slot 0 + K2 = 22.
        cell.gnbUlPhy->GetPhySapProvider()->SetSlotAllocInfo(
            CreatePreQueuedUlSlotAlloc(0,
                                       K2_DELAY,
                                       cell.ulBwpId,
                                       numRbgs,
                                       DciInfoElementTdma::MSG3,
                                       100,
                                       7));

        // 2. Earliest MAC-generated DCI slot 2: preamble buffered before slot 0 -> MAC schedules
        //    slot K_offset + 4 = 24 -> RAR DCI slot 24 - 22 = 2.
        cell.gnbUlMac->GetPhySapUser()->ReceiveRachPreamble(10);

        // 3. Early interior empty slot 3 (preamble at 0.5 ms -> MAC slot 1 -> target 25 -> DCI 3).
        Simulator::Schedule(MicroSeconds(500), [phy = cell.gnbUlPhy]() {
            Ptr<NrRachPreambleMessage> msg = Create<NrRachPreambleMessage>();
            msg->SetRapId(11);
            msg->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(msg);
        });

        // 4. Last empty-slot boundary K_offset + 3 = 23 (preamble at 20.5 ms -> MAC slot 21 ->
        //    target 45 -> DCI 23).
        Simulator::Schedule(MicroSeconds(20500), [phy = cell.gnbUlPhy]() {
            Ptr<NrRachPreambleMessage> msg = Create<NrRachPreambleMessage>();
            msg->SetRapId(12);
            msg->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(msg);
        });

        // 5. Control check at first non-empty UL slot K_offset + 4 = 24 (preamble at 21.5 ms ->
        //    MAC slot 22 -> target 46 -> DCI 24).
        Simulator::Schedule(MicroSeconds(21500), [phy = cell.gnbUlPhy]() {
            Ptr<NrRachPreambleMessage> msg = Create<NrRachPreambleMessage>();
            msg->SetRapId(13);
            msg->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(msg);
        });

        Simulator::Stop(MilliSeconds(30));
        Simulator::Run();

        // Confirm UL PHY genuinely had empty m_currSlotAllocInfo on slots 0, 2, 3, and 23,
        // and non-empty allocation starting at slot K_offset + 4 = 24.
        for (uint64_t emptySlot : {0ULL, 2ULL, 3ULL, static_cast<uint64_t>(K_OFFSET + 3)})
        {
            NS_TEST_ASSERT_MSG_EQ(audit.ulSlotCtrlSym.count(emptySlot),
                                  1u,
                                  "UL PHY DoStartSlot must run on empty startup slot "
                                      << emptySlot);
            NS_TEST_ASSERT_MSG_EQ(audit.ulSlotDataSym[emptySlot] + audit.ulSlotCtrlSym[emptySlot],
                                  0u,
                                  "UL PHY m_currSlotAllocInfo must be empty on slot " << emptySlot);
        }
        NS_TEST_ASSERT_MSG_GT(audit.ulSlotCtrlSym[K_OFFSET + 4],
                              0u,
                              "UL PHY slot K_offset+4 must carry scheduled UL CTRL allocation");

        auto findRar = [&audit](uint8_t rapId) -> const RecordedRarTx* {
            for (const auto& r : audit.txRars)
            {
                if (r.rapId == rapId)
                {
                    return &r;
                }
            }
            return nullptr;
        };

        const std::array<std::pair<uint8_t, uint64_t>, 5> expectedRars = {{
            {7, 0},
            {10, 2},
            {11, 3},
            {12, K_OFFSET + 3},
            {13, K_OFFSET + 4},
        }};
        for (const auto& [rapId, expectedSlot] : expectedRars)
        {
            const RecordedRarTx* rec = findRar(rapId);
            NS_TEST_EXPECT_MSG_NE(rec,
                                  nullptr,
                                  "RAR for rapId=" << static_cast<uint32_t>(rapId)
                                                   << " expected at slot " << expectedSlot
                                                   << " must not be silently dropped");
            if (rec)
            {
                NS_TEST_EXPECT_MSG_EQ(rec->slot,
                                      expectedSlot,
                                      "RAR for rapId=" << static_cast<uint32_t>(rapId)
                                                       << " must be transmitted at exact DCI slot");
                NS_TEST_EXPECT_MSG_EQ(rec->k2Delay,
                                      K2_DELAY,
                                      "RAR k2Delay must equal N2 + K_offset (TS 38.213 Sec. 8.2)");
            }
        }
    }

    /**
     * Sub-test 2: Verify UL DATA DCIs on FDD UL carrier are dispatched across empty startup slots
     * 0..K_offset+3 (slot 0 boundary, slot 3, last empty slot K_offset+3 = 23) and received by
     * the UE over the air (TS 38.214 Sec. 6.1.2.1).
     */
    void RunUlDataDciEarlySlotsCheck()
    {
        constexpr uint32_t K_OFFSET = 20;
        constexpr uint32_t N2_DELAY = 2;
        constexpr uint32_t K2_DELAY = N2_DELAY + K_OFFSET;

        EmptySlotCtrlAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;
        auto cell = BuildFddCell(0, K_OFFSET, false, 80, false, &audit);

        const uint16_t ueRnti = cell.ueRnti;
        NS_TEST_ASSERT_MSG_GT(ueRnti, 0u, "Pre-registered UE must have a valid C-RNTI");

        const uint32_t numRbgs =
            (cell.gnbUlPhy->GetRbNum() + cell.gnbUlPhy->GetNumRbPerRbg() - 1) /
            cell.gnbUlPhy->GetNumRbPerRbg();

        // 1. Slot 0 boundary: pre-queue UL DATA grant for target slot 0 + K2 = 22.
        cell.gnbUlPhy->GetPhySapProvider()->SetSlotAllocInfo(
            CreatePreQueuedUlSlotAlloc(0,
                                       K2_DELAY,
                                       cell.ulBwpId,
                                       numRbgs,
                                       DciInfoElementTdma::DATA,
                                       ueRnti,
                                       255));

        auto scheduleSrAt = [&cell, ueRnti](Time when) {
            Simulator::Schedule(when, [phy = cell.gnbUlPhy, ueRnti]() {
                Ptr<NrSRMessage> sr = Create<NrSRMessage>();
                sr->SetRNTI(ueRnti);
                sr->SetSourceBwpArfcn(phy->DoGetArfcn());
                phy->PhyCtrlMessagesReceived(sr);
            });
        };

        // 2. Early empty slot 3 (SR at 0.5 ms -> MAC slot 1 -> UL slot 25 -> DCI slot 3).
        scheduleSrAt(MicroSeconds(500));
        // 3. Last empty-slot boundary K_offset + 3 = 23 (SR at 20.5 ms -> MAC slot 21 -> DCI 23).
        scheduleSrAt(MicroSeconds(20500));
        // 4. Control check at first non-empty UL slot K_offset + 4 = 24 (SR at 21.5 ms -> DCI 24).
        scheduleSrAt(MicroSeconds(21500));

        Simulator::Stop(MilliSeconds(30));
        Simulator::Run();

        std::map<uint64_t, uint32_t> txDataSlotToK2;
        for (const auto& d : audit.txUlDataDcis)
        {
            if (d.rnti == ueRnti)
            {
                txDataSlotToK2[d.slot] = d.kDelay;
            }
        }

        for (uint64_t expectedSlot : {0ULL,
                                      3ULL,
                                      static_cast<uint64_t>(K_OFFSET + 3),
                                      static_cast<uint64_t>(K_OFFSET + 4)})
        {
            const bool found = txDataSlotToK2.count(expectedSlot) > 0;
            NS_TEST_EXPECT_MSG_EQ(found,
                                  true,
                                  "UL DATA DCI must be transmitted at slot "
                                      << expectedSlot << " (K_offset=" << K_OFFSET << ")");
            if (found)
            {
                NS_TEST_EXPECT_MSG_EQ(txDataSlotToK2[expectedSlot],
                                      K2_DELAY,
                                      "UL DATA DCI kDelay must equal N2 + K_offset at slot "
                                          << expectedSlot);
            }
        }

        uint32_t ueRxEarlyCount = 0;
        uint32_t ueRxControlCount = 0;
        for (const auto& d : audit.ueRxUlDataDcis)
        {
            if (d.rnti == ueRnti && d.slot <= K_OFFSET + 3)
            {
                ++ueRxEarlyCount;
            }
            else if (d.rnti == ueRnti && d.slot == K_OFFSET + 4)
            {
                ++ueRxControlCount;
            }
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ueRxControlCount,
            1u,
            "Control check: UE UL PHY must receive slot K_offset+4 UL DATA DCI over the air");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ueRxEarlyCount,
            3u,
            "UE UL PHY must receive all 3 early UL DATA DCIs during slots 0..K_offset+3");
    }

    /**
     * Sub-test 3: Verify UL SRS DCIs on FDD UL carrier are dispatched across empty startup slots
     * 0..K_offset+3 (pre-queued slot 0 boundary and scheduler-generated periodic SRS DCIs across
     * slots 2..K_offset+3) and received by the UE over the air (TS 38.214 Sec. 6.1.2.1).
     */
    void RunUlSrsDciEarlySlotsCheck()
    {
        constexpr uint32_t K_OFFSET = 20;
        constexpr uint32_t N2_DELAY = 2;
        constexpr uint32_t K2_DELAY = N2_DELAY + K_OFFSET;
        constexpr uint32_t SRS_PERIODICITY = 4;

        EmptySlotCtrlAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;
        auto cell = BuildFddCell(0, K_OFFSET, true, SRS_PERIODICITY, false, &audit);

        const uint16_t ueRnti = cell.ueRnti;
        NS_TEST_ASSERT_MSG_GT(ueRnti, 0u, "Pre-registered UE must have a valid C-RNTI");

        const uint32_t numRbgs =
            (cell.gnbUlPhy->GetRbNum() + cell.gnbUlPhy->GetNumRbPerRbg() - 1) /
            cell.gnbUlPhy->GetNumRbPerRbg();

        // Pre-queue UL SRS allocation for target slot 0 + K2 = 22 to test slot 0 boundary.
        cell.gnbUlPhy->GetPhySapProvider()->SetSlotAllocInfo(
            CreatePreQueuedUlSlotAlloc(0,
                                       K2_DELAY,
                                       cell.ulBwpId,
                                       numRbgs,
                                       DciInfoElementTdma::SRS,
                                       ueRnti,
                                       255));

        Simulator::Stop(MilliSeconds(30));
        Simulator::Run();

        bool sawSlot0Srs = false;
        uint32_t macScheduledEarlySrsCount = 0;
        uint32_t controlPostStartupSrsCount = 0;
        for (const auto& d : audit.txUlSrsDcis)
        {
            if (d.rnti != ueRnti)
            {
                continue;
            }
            if (d.slot == 0)
            {
                sawSlot0Srs = true;
                NS_TEST_EXPECT_MSG_EQ(d.kDelay,
                                      K2_DELAY,
                                      "Slot 0 UL SRS DCI kDelay must equal N2 + K_offset");
            }
            else if (d.slot >= 2 && d.slot <= K_OFFSET + 3)
            {
                ++macScheduledEarlySrsCount;
                NS_TEST_EXPECT_MSG_EQ(d.kDelay,
                                      K2_DELAY,
                                      "Early UL SRS DCI kDelay must equal N2 + K_offset at slot "
                                          << d.slot);
            }
            else if (d.slot >= K_OFFSET + 4)
            {
                ++controlPostStartupSrsCount;
            }
        }

        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            controlPostStartupSrsCount,
            1u,
            "Control check: gNB DL PHY must transmit periodic UL SRS DCI at slots >= K_offset+4");
        NS_TEST_EXPECT_MSG_EQ(sawSlot0Srs,
                              true,
                              "UL SRS DCI must be transmitted at empty startup slot 0");
        // 22 MAC slots (0..21) at SRS periodicity 4 yield floor(22/4) >= 5 SRS DCIs in slots 2..23.
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            macScheduledEarlySrsCount,
            5u,
            "All periodic UL SRS DCIs in empty startup slots 2..K_offset+3 must be transmitted");

        uint32_t ueRxEarlySrsCount = 0;
        uint32_t ueRxControlSrsCount = 0;
        for (const auto& d : audit.ueRxUlSrsDcis)
        {
            if (d.rnti == ueRnti && d.slot <= K_OFFSET + 3)
            {
                ++ueRxEarlySrsCount;
            }
            else if (d.rnti == ueRnti && d.slot >= K_OFFSET + 4)
            {
                ++ueRxControlSrsCount;
            }
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ueRxControlSrsCount,
            1u,
            "Control check: UE UL PHY must receive post-startup UL SRS DCI over the air");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ueRxEarlySrsCount,
            6u,
            "UE UL PHY must receive both slot 0 and periodic early UL SRS DCIs during "
            "slots 0..K_offset+3");
    }

    /**
     * Sub-test 4: Verify UL-before-DL BWP execution order (3-BWP FDD CA: UL BWP 1 -> DL BWP 2)
     * at higher numerology mu = 2 (250 us slot, K_offset = 40, empty UL slots 0..43) dispatches
     * RAR, UL DATA DCI, and UL SRS DCI cleanly without m_ctrlMsgsEncodedAt assertion failures.
     */
    void RunUlBeforeDlBwpOrderAndMu2Check()
    {
        constexpr uint8_t MU = 2;
        constexpr uint32_t K_OFFSET = 40;
        constexpr uint32_t N2_DELAY = 2;
        constexpr uint32_t K2_DELAY = N2_DELAY + K_OFFSET;
        constexpr uint32_t SRS_PERIODICITY = 8;
        const Time slotPeriod = MicroSeconds(250);

        EmptySlotCtrlAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;
        auto cell = BuildFddCell(MU, K_OFFSET, true, SRS_PERIODICITY, true, &audit);

        const uint16_t ueRnti = cell.ueRnti;
        NS_TEST_ASSERT_MSG_GT(ueRnti, 0u, "Pre-registered UE must have a valid C-RNTI");

        // RACH preamble before slot 1 -> MAC slot 1 -> target 45 -> RAR DCI slot 3.
        Simulator::Schedule(MicroSeconds(100), [phy = cell.gnbUlPhy]() {
            Ptr<NrRachPreambleMessage> msg = Create<NrRachPreambleMessage>();
            msg->SetRapId(20);
            msg->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(msg);
        });
        // RACH preamble before slot 41 -> MAC slot 41 -> target 85 -> RAR DCI slot 43 (K_offset+3).
        Simulator::Schedule(slotPeriod * 41 - MicroSeconds(100), [phy = cell.gnbUlPhy]() {
            Ptr<NrRachPreambleMessage> msg = Create<NrRachPreambleMessage>();
            msg->SetRapId(21);
            msg->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(msg);
        });

        // Control check: RACH preamble before slot 42 -> MAC slot 42 -> target 86 -> DCI slot 44.
        Simulator::Schedule(slotPeriod * 42 - MicroSeconds(100), [phy = cell.gnbUlPhy]() {
            Ptr<NrRachPreambleMessage> msg = Create<NrRachPreambleMessage>();
            msg->SetRapId(22);
            msg->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(msg);
        });

        // SR before slot 2 -> MAC slot 2 -> target 46 -> UL DATA DCI slot 4.
        Simulator::Schedule(slotPeriod * 2 - MicroSeconds(100), [phy = cell.gnbUlPhy, ueRnti]() {
            Ptr<NrSRMessage> sr = Create<NrSRMessage>();
            sr->SetRNTI(ueRnti);
            sr->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(sr);
        });
        // SR before slot 40 -> MAC slot 40 -> target 84 -> UL DATA DCI slot 42.
        Simulator::Schedule(slotPeriod * 40 - MicroSeconds(100), [phy = cell.gnbUlPhy, ueRnti]() {
            Ptr<NrSRMessage> sr = Create<NrSRMessage>();
            sr->SetRNTI(ueRnti);
            sr->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(sr);
        });

        Simulator::Stop(slotPeriod * 55);
        Simulator::Run();

        bool sawRarEarly = false;
        bool sawRarBoundary = false;
        bool sawRarControl = false;
        for (const auto& r : audit.txRars)
        {
            if (r.rapId == 20 && r.slot == 3 && r.k2Delay == K2_DELAY)
            {
                sawRarEarly = true;
            }
            if (r.rapId == 21 && r.slot == K_OFFSET + 3 && r.k2Delay == K2_DELAY)
            {
                sawRarBoundary = true;
            }
            if (r.rapId == 22 && r.slot == K_OFFSET + 4 && r.k2Delay == K2_DELAY)
            {
                sawRarControl = true;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(
            sawRarControl,
            true,
            "Control check: UL-before-DL mu=2 FDD must transmit RAR at slot K_offset+4=44");
        NS_TEST_EXPECT_MSG_EQ(sawRarEarly,
                              true,
                              "UL-before-DL mu=2 FDD must transmit RAR at slot 3 with k2=42");
        NS_TEST_EXPECT_MSG_EQ(
            sawRarBoundary,
            true,
            "UL-before-DL mu=2 FDD must transmit RAR at last empty slot K_offset+3=43");

        std::set<uint64_t> ulDataSlots;
        for (const auto& d : audit.txUlDataDcis)
        {
            if (d.rnti == ueRnti && d.kDelay == K2_DELAY)
            {
                ulDataSlots.insert(d.slot);
            }
        }
        NS_TEST_EXPECT_MSG_EQ(ulDataSlots.count(4),
                              1u,
                              "UL-before-DL mu=2 FDD must transmit UL DATA DCI at slot 4");
        NS_TEST_EXPECT_MSG_EQ(ulDataSlots.count(42),
                              1u,
                              "UL-before-DL mu=2 FDD must transmit UL DATA DCI at slot 42");

        uint32_t earlySrsCount = 0;
        for (const auto& d : audit.txUlSrsDcis)
        {
            if (d.rnti == ueRnti && d.slot >= 2 && d.slot <= K_OFFSET + 3 && d.kDelay == K2_DELAY)
            {
                ++earlySrsCount;
            }
        }
        // 42 MAC slots (0..41) at periodicity 8 yield floor(42/8) >= 5 SRS DCIs in slots 2..43.
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            earlySrsCount,
            5u,
            "UL-before-DL mu=2 FDD must transmit all periodic UL SRS DCIs during slots 2..43");
    }

    /**
     * Sub-test 5: Verify terrestrial FDD (CellSpecificKoffset = 0, empty UL slots 0..3) also
     * dispatches RAR and UL DATA DCI at slots 2 and 3 without silent drop.
     */
    void RunTerrestrialKoffsetZeroCheck()
    {
        constexpr uint32_t K_OFFSET = 0;
        constexpr uint32_t K2_DELAY = 2;

        EmptySlotCtrlAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;
        auto cell = BuildFddCell(0, K_OFFSET, false, 80, false, &audit);

        const uint16_t ueRnti = cell.ueRnti;
        NS_TEST_ASSERT_MSG_GT(ueRnti, 0u, "Pre-registered UE must have a valid C-RNTI");

        // Preamble buffered before slot 0 -> MAC slot 0 -> target slot 4 -> RAR DCI slot 2.
        cell.gnbUlMac->GetPhySapUser()->ReceiveRachPreamble(30);

        // SR at 0.5 ms -> MAC slot 1 -> target slot 5 -> UL DATA DCI slot 3 (K_offset + 3).
        Simulator::Schedule(MicroSeconds(500), [phy = cell.gnbUlPhy, ueRnti]() {
            Ptr<NrSRMessage> sr = Create<NrSRMessage>();
            sr->SetRNTI(ueRnti);
            sr->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(sr);
        });

        // Control check: preamble at 1.5 ms -> MAC slot 2 -> target slot 6 -> RAR DCI slot 4.
        Simulator::Schedule(MicroSeconds(1500), [phy = cell.gnbUlPhy]() {
            Ptr<NrRachPreambleMessage> msg = Create<NrRachPreambleMessage>();
            msg->SetRapId(31);
            msg->SetSourceBwpArfcn(phy->DoGetArfcn());
            phy->PhyCtrlMessagesReceived(msg);
        });

        Simulator::Stop(MilliSeconds(10));
        Simulator::Run();

        bool sawSlot2Rar = false;
        bool sawSlot4Rar = false;
        for (const auto& r : audit.txRars)
        {
            if (r.rapId == 30 && r.slot == 2 && r.k2Delay == K2_DELAY)
            {
                sawSlot2Rar = true;
            }
            if (r.rapId == 31 && r.slot == 4 && r.k2Delay == K2_DELAY)
            {
                sawSlot4Rar = true;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(
            sawSlot4Rar,
            true,
            "Control check: terrestrial FDD (K_offset=0) must dispatch RAR at slot 4");
        NS_TEST_EXPECT_MSG_EQ(sawSlot2Rar,
                              true,
                              "Terrestrial FDD (K_offset=0) must dispatch RAR at empty slot 2");

        bool sawSlot3UlData = false;
        for (const auto& d : audit.txUlDataDcis)
        {
            if (d.rnti == ueRnti && d.slot == 3 && d.kDelay == K2_DELAY)
            {
                sawSlot3UlData = true;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(
            sawSlot3UlData,
            true,
            "Terrestrial FDD (K_offset=0) must dispatch UL DATA DCI at empty slot 3");
    }

    void DoRun() override
    {
        RunRarEarlySlotsCheck();
        RunUlDataDciEarlySlotsCheck();
        RunUlSrsDciEarlySlotsCheck();
        RunUlBeforeDlBwpOrderAndMu2Check();
        RunTerrestrialKoffsetZeroCheck();
    }
};

/**
 * @ingroup tests
 * @brief End-to-end Real-RRC FDD NTN test verifying that a UE whose initial RACH preamble
 *        arrives during gNB UL startup slots 0..K_offset+1 receives its RAR inside slots
 *        0..K_offset+3 and completes RRC attachment on the very first preamble without
 *        ra-ResponseWindow expiry (3GPP TS 38.321 Sec. 5.1.4, TS 38.213 Sec. 8.2).
 */
class NrNtnEarlyStartupRachAttachTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnEarlyStartupRachAttachTestCase()
        : TestCase("Verify Real-RRC FDD NTN UE attaches on first RACH preamble when RAR falls "
                   "in empty UL slots 0..K_offset+3 per TS 38.321 Sec. 5.1.4 and TS 38.213 "
                   "Sec. 8.2")
    {
    }

  private:
    /**
     * @brief Trace state capturing end-to-end RACH preamble, RAR, and RRC attach events.
     */
    struct RachAuditState
    {
        uint32_t preambleRxCount{0};      ///< Total RACH preambles received by gNB UL PHY
        uint64_t firstPreambleRxSlot{0};  ///< Slot of first RACH preamble reception
        bool hasFirstPreamble{false};     ///< True once first preamble is recorded
        uint32_t rarTxCount{0};           ///< Total RAR messages transmitted by gNB DL PHY
        uint64_t firstRarTxSlot{0};       ///< Slot of first RAR transmission
        uint32_t firstRarK2Delay{0};      ///< k2Delay of first RAR transmission
        bool hasFirstRar{false};          ///< True once first RAR is recorded
        bool rrcConnected{false};         ///< True when UE RRC ConnectionEstablished fires
    };

    void DoRun() override
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        RachAuditState audit;
        NtnTaSimulatorCleanupGuard cleanup;

        // 600 km LEO nadir UE (one-way Tp ~ 2.0 ms, RTT ~ 4.0 ms) inside a cell whose
        // cell-specific K_offset = 30 slots covers cell-edge RTT (empty UL slots 0..33).
        // Initial MIB (slot 0) + SIB1 (slot 5) reach the UE at ~7 ms, so Msg1 arrives at
        // gNB UL PHY around slot 9..10 and its RAR DCI falls inside slots 0..K_offset+3.
        constexpr uint8_t MU = 0;
        constexpr uint32_t K_OFFSET_SLOTS = 30;
        constexpr uint32_t N2_DELAY = 2;
        const Time slotPeriod = MilliSeconds(1);
        const Time kOffsetTime = slotPeriod * K_OFFSET_SLOTS;

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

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
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(K_OFFSET_SLOTS + 32));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(20));
        nrHelper->SetGnbMacAttribute("PreambleTransMax", UintegerValue(10));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));

        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                           TimeValue(kOffsetTime * 2 + MilliSeconds(100)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                           TimeValue(kOffsetTime * 3 + MilliSeconds(150)));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(kOffsetTime * 4 + MilliSeconds(200)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset",
                           TimeValue(kOffsetTime * 3 + MilliSeconds(100)));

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
        gnbDlPhy->SetAttribute("Numerology", UintegerValue(MU));
        gnbDlPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(K_OFFSET_SLOTS));
        gnbDlPhy->SetTxPower(46.0);

        gnbUlPhy->SetAttribute("Numerology", UintegerValue(MU));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbUlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(K_OFFSET_SLOTS));
        gnbUlPhy->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                 TimeValue(NanoSeconds(4700)));

        Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 0);
        Ptr<NrUePhy> ueUlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 1);
        ueDlPhy->SetTxPower(45.0);
        ueUlPhy->SetTxPower(45.0);

        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satMob);
        ta->SetPropagationDelayModel(delayModel);
        ueDlPhy->SetNtnTimingAdvance(ta);
        ueUlPhy->SetNtnTimingAdvance(ta);

        gnbUlPhy->TraceConnectWithoutContext(
            "GnbPhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](RachAuditState* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (msg && msg->GetMessageType() == NrControlMessage::RACH_PREAMBLE)
                    {
                        ++st->preambleRxCount;
                        if (!st->hasFirstPreamble)
                        {
                            st->hasFirstPreamble = true;
                            st->firstPreambleRxSlot = sfn.Normalize();
                        }
                    }
                },
                &audit));

        gnbDlPhy->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](RachAuditState* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (msg && msg->GetMessageType() == NrControlMessage::RAR)
                    {
                        auto rarMsg = DynamicCast<const NrRarMessage>(msg);
                        ++st->rarTxCount;
                        if (!st->hasFirstRar)
                        {
                            st->hasFirstRar = true;
                            st->firstRarTxSlot = sfn.Normalize();
                            if (rarMsg && rarMsg->RarListBegin() != rarMsg->RarListEnd())
                            {
                                st->firstRarK2Delay =
                                    rarMsg->RarListBegin()->rarPayload.k2Delay;
                            }
                        }
                    }
                },
                &audit));

        DynamicCast<NrUeNetDevice>(ueDevs.Get(0))
            ->GetRrc()
            ->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeBoundCallback(
                    +[](RachAuditState* st, uint64_t, uint16_t, uint16_t) {
                        st->rrcConnected = true;
                    },
                    &audit));

        InternetStackHelper internet;
        internet.Install(ueNodes);
        epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        Simulator::Stop(MilliSeconds(200));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(audit.hasFirstPreamble,
                              true,
                              "gNB UL PHY must receive initial RACH preamble");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(
            audit.firstPreambleRxSlot,
            K_OFFSET_SLOTS,
            "Initial RACH preamble must arrive early enough that its RAR falls in "
            "slots 0..K_offset+3");
        NS_TEST_EXPECT_MSG_EQ(audit.rrcConnected,
                              true,
                              "UE must complete real-RRC connection establishment");
        NS_TEST_EXPECT_MSG_EQ(audit.hasFirstRar,
                              true,
                              "gNB DL PHY must transmit RAR for initial RACH preamble");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            audit.firstRarTxSlot,
            K_OFFSET_SLOTS + 3,
            "First RAR must be transmitted inside empty UL startup slots 0..K_offset+3 "
            "(TS 38.321 Sec. 5.1.4)");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            audit.firstRarTxSlot,
            audit.firstPreambleRxSlot + 3,
            "First RAR must be transmitted promptly after Msg1 without waiting for RACH retry");
        NS_TEST_EXPECT_MSG_EQ(audit.firstRarK2Delay,
                              N2_DELAY + K_OFFSET_SLOTS,
                              "RAR k2Delay must equal N2 + K_offset (TS 38.213 Sec. 8.2)");
        NS_TEST_EXPECT_MSG_EQ(
            audit.preambleRxCount,
            1u,
            "UE must attach on first RACH preamble without RA response window expiry retry "
            "(TS 38.321 Sec. 5.1.4)");
        NS_TEST_EXPECT_MSG_EQ(audit.rarTxCount,
                              1u,
                              "Exactly one RAR transmission is expected for single-attempt RACH");
    }
};

/**
 * @ingroup tests
 * @brief Verify NrUePhy::StartSlot() numerology-change restart preserves the m_ntnTa
 *        dual-timeline offset (+T_p for DL/TDD, T_p - T_TA for FDD UL-only) without freezing
 *        UE DL PHY for T_p or corrupting SfnSf / UL slot phase (3GPP TS 38.211 Sec. 4.3.1,
 *        TS 38.213 Sec. 4.2).
 */
class NrNtnUePhyNumerologyRestartTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnUePhyNumerologyRestartTestCase()
        : TestCase("Verify NrUePhy::StartSlot() numerology-change restart preserves m_ntnTa "
                   "DL, UL, and TDD timeline offsets, SfnSf, and UL phase per TS 38.211 "
                   "Sec. 4.3.1 and TS 38.213 Sec. 4.2")
    {
    }

  private:
    /**
     * @brief Captured SlotIndication sample from NrUePhy::StartSlot().
     */
    struct SlotRecord
    {
        Time time;          ///< Simulator::Now() when SlotIndication fired
        SfnSf sfn;          ///< SfnSf passed to SlotIndication
        Time lastSlotStart; ///< NrUePhy::GetLastSlotStart() during SlotIndication
    };

    /**
     * @brief Thin NrUePhy subclass exposing protected GetLastSlotStart() for unit inspection.
     */
    class InspectableNrUePhy : public NrUePhy
    {
      public:
        /**
         * Retrieve the protected m_lastSlotStart timestamp recorded by StartSlot().
         *
         * @return Last slot start timestamp.
         */
        Time ReadLastSlotStart() const
        {
            return GetLastSlotStart();
        }
    };

    /**
     * @brief Minimal NrUePhySapUser recording every executed slot boundary.
     */
    class RecordingUePhySapUser : public NrUePhySapUser
    {
      public:
        /**
         * Attach the observed NrUePhy so GetLastSlotStart() is recorded at each slot.
         *
         * @param phy Observed InspectableNrUePhy instance.
         */
        void SetObservedPhy(Ptr<const InspectableNrUePhy> phy)
        {
            m_phy = phy;
        }

        void ReceivePhyPdu(Ptr<Packet> p) override
        {
            (void)p;
        }

        void ReceiveControlMessage(Ptr<NrControlMessage> msg) override
        {
            (void)msg;
        }

        void SlotIndication(SfnSf s) override
        {
            const Time now = Simulator::Now();
            const Time lastStart = m_phy ? m_phy->ReadLastSlotStart() : Time(0);
            m_slots.push_back({now, s, lastStart});
        }

        uint8_t GetNumHarqProcess() const override
        {
            return 32;
        }

        /**
         * Retrieve all recorded SlotIndication samples.
         *
         * @return Vector of recorded SlotRecord samples.
         */
        const std::vector<SlotRecord>& GetSlots() const
        {
            return m_slots;
        }

      private:
        Ptr<const InspectableNrUePhy> m_phy; ///< Observed NrUePhy instance
        std::vector<SlotRecord> m_slots;     ///< Recorded slot boundary samples
    };

    /**
     * @brief No-op NrUeCphySapUser preventing null dereference on periodic measurements.
     */
    class NullUeCphySapUser : public NrUeCphySapUser
    {
      public:
        void RecvMasterInformationBlock(uint16_t cellId,
                                        uint32_t arfcn,
                                        NrRrcSap::MasterInformationBlock mib) override
        {
            (void)cellId;
            (void)arfcn;
            (void)mib;
        }

        void RecvSystemInformationBlockType1(uint16_t cellId,
                                             uint32_t arfcn,
                                             NrRrcSap::SystemInformationBlockType1 sib1) override
        {
            (void)cellId;
            (void)arfcn;
            (void)sib1;
        }

        void ReportUeMeasurements(UeMeasurementsParameters params) override
        {
            (void)params;
        }

        void NotifyOutOfSync() override
        {
        }

        void NotifyInSync() override
        {
        }

        void ResetSyncIndicationCounter() override
        {
        }
    };

    /**
     * @brief RAII rig holding a standalone NrUePhy and its stack SAP mocks.
     *
     * The destructor destroys the simulator and disposes the PHY before member mocks
     * go out of scope, guaranteeing clean exits even when assertions fail.
     */
    struct StandaloneUePhyRig
    {
        RecordingUePhySapUser phySapUser;          ///< Recording MAC-side SAP mock
        NullUeCphySapUser cphySapUser;             ///< No-op RRC-side SAP mock
        Ptr<Node> node;                            ///< Owning UE node for context scheduling
        Ptr<InspectableNrUePhy> uePhy;             ///< NrUePhy under test
        Ptr<NrSpectrumPhy> spectrumPhy;            ///< Attached NrSpectrumPhy
        Ptr<ConstantPositionMobilityModel> ueMob;  ///< UE mobility model
        Ptr<ConstantPositionMobilityModel> satMob; ///< Satellite mobility model
        Ptr<ConstantSpeedPropagationDelayModel> delayModel; ///< Speed-of-light delay model
        Ptr<NrNtnTimingAdvance> ntnTa;             ///< Optional NTN TA manager

        /**
         * Construct and configure a standalone NrUePhy instance.
         *
         * @param pattern Slot pattern string (e.g., "DL|DL|...", "UL|UL|...", or TDD).
         * @param initialMu Initial NR numerology mu.
         * @param freqHz Carrier center frequency in Hz.
         * @param attachNtnTa Whether to attach an NrNtnTimingAdvance instance.
         * @param slantRangeM Slant range in meters when attachNtnTa is true.
         * @param nTaOffsetTc Fixed N_TA_offset in Tc units (TS 38.213 Sec. 4.2).
         */
        StandaloneUePhyRig(const std::string& pattern,
                           uint8_t initialMu,
                           double freqHz,
                           bool attachNtnTa,
                           double slantRangeM,
                           uint32_t nTaOffsetTc = 0)
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            node = CreateObject<Node>();
            uePhy = CreateObject<InspectableNrUePhy>();
            spectrumPhy = CreateObject<NrSpectrumPhy>();
            spectrumPhy->InstallPhy(uePhy);
            uePhy->InstallSpectrumPhy(spectrumPhy);
            uePhy->SetCam(CreateObject<NrAlwaysOnAccessManager>());
            phySapUser.SetObservedPhy(uePhy);
            uePhy->SetPhySapUser(&phySapUser);
            uePhy->SetUeCphySapUser(&cphySapUser);
            uePhy->InstallCentralFrequency(freqHz);
            uePhy->SetNumerology(initialMu);
            // 40 MHz (400 * 100 kHz) fits numerologies mu = 0, 1, and 2 cleanly.
            uePhy->GetUeCphySapProvider()->SetDlBandwidth(400);
            uePhy->SetPattern(pattern);
            uePhy->SetDlCtrlSyms(1);
            uePhy->SetUlCtrlSyms(1);
            uePhy->SetNumRbPerRbg(1);
            uePhy->RegisterToGnb(1);

            if (attachNtnTa)
            {
                ueMob = CreateObject<ConstantPositionMobilityModel>();
                ueMob->SetPosition(Vector(0.0, 0.0, 0.0));
                satMob = CreateObject<ConstantPositionMobilityModel>();
                satMob->SetPosition(Vector(0.0, 0.0, slantRangeM));
                delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
                ntnTa = CreateObject<NrNtnTimingAdvance>();
                ntnTa->SetUeMobility(ueMob);
                ntnTa->SetSatelliteMobility(satMob);
                ntnTa->SetPropagationDelayModel(delayModel);
                ntnTa->SetNTaOffsetTc(nTaOffsetTc);
                uePhy->SetNtnTimingAdvance(ntnTa);
            }

            uePhy->ScheduleStartEventLoop(node->GetId(), 0, 0, 0);
        }

        /**
         * Tear down simulator events and dispose PHY before member mocks destruct.
         */
        ~StandaloneUePhyRig()
        {
            Simulator::Destroy();
            phySapUser.SetObservedPhy(nullptr);
            if (uePhy)
            {
                uePhy->SetPhySapUser(nullptr);
                uePhy->SetUeCphySapUser(nullptr);
                uePhy->Dispose();
                uePhy = nullptr;
            }
            if (node)
            {
                node->Dispose();
                node = nullptr;
            }
        }
    };

    /**
     * Collect all SlotRecord entries on @p targetMu recorded at or after @p minTime.
     *
     * @param slots Full recorded slot history.
     * @param targetMu Expected numerology mu after switch.
     * @param minTime Earliest simulation time to include.
     * @return Filtered vector of matching SlotRecord samples.
     */
    static std::vector<SlotRecord> FilterSlots(const std::vector<SlotRecord>& slots,
                                               uint8_t targetMu,
                                               Time minTime)
    {
        std::vector<SlotRecord> out;
        for (const auto& rec : slots)
        {
            if (rec.time >= minTime && rec.sfn.GetNumerology() == targetMu)
            {
                out.push_back(rec);
            }
        }
        return out;
    }

    /**
     * Compute absolute difference between two ns-3 Time values.
     *
     * @param a First timestamp.
     * @param b Second timestamp.
     * @return Non-negative |a - b|.
     */
    static Time AbsDiff(Time a, Time b)
    {
        return (a >= b) ? (a - b) : (b - a);
    }

    /**
     * Sub-test 1A: DL-only NTN PHY numerology increase (mu = 0 -> mu = 2) with non-integer
     * T_p / T_slot (MEO 10,000 km, T_p ~ 33.356 ms), triggered both in the idle slot gap
     * and inside DlCtrl (mirroring MIB arrival). Verifies no T_p freeze, exact DL SfnSf,
     * and exact DL slot phase alignment (+T_p).
     */
    void RunDlNumerologyIncreaseCheck()
    {
        constexpr double SLANT_RANGE_M = 10000000.0;
        const Time slotPeriodMu2 = MicroSeconds(250);

        // Case 1A-i: Switch during idle gap after EndVarTti(DlCtrl) of slot 2 (t = T_p + 2.3 ms).
        {
            StandaloneUePhyRig rig("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|",
                                   0,
                                   20.0e9,
                                   true,
                                   SLANT_RANGE_M);
            const Time tp = rig.ntnTa->GetTrueOneWayDelay();
            const Time switchTime = tp + MilliSeconds(2) + MicroSeconds(300);
            const Time expectedRestartTrigger = tp + MilliSeconds(3);
            const Time simStop = tp + MilliSeconds(20); // Window after switch (17 ms) < T_p

            Simulator::Schedule(switchTime, [phy = rig.uePhy]() { phy->SetNumerology(2); });
            Simulator::Stop(simStop);
            Simulator::Run();

            const auto mu2Slots = FilterSlots(rig.phySapUser.GetSlots(), 2, switchTime);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                mu2Slots.size(),
                60u,
                "DL NTN PHY must not freeze for T_p after mu 0 -> 2 restart (idle-gap switch)");
            if (!mu2Slots.empty())
            {
                const SlotRecord& first = mu2Slots.front();
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    first.time,
                    expectedRestartTrigger,
                    "First restarted DL slot must not precede the restart trigger");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    first.time,
                    expectedRestartTrigger + slotPeriodMu2,
                    "First restarted DL slot must start within one new slot period (no T_p "
                    "freeze)");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    first.sfn.Normalize(),
                    12u,
                    "Restarted DL SfnSf must match elapsed gNB slots (~12)");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    first.sfn.Normalize(),
                    13u,
                    "Restarted DL SfnSf must not be inflated by +floor(T_p / T_slot)");

                for (size_t i = 0; i < mu2Slots.size(); ++i)
                {
                    const Time expectedStart = slotPeriodMu2 * mu2Slots[i].sfn.Normalize() + tp;
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        AbsDiff(mu2Slots[i].time, expectedStart),
                        NanoSeconds(2),
                        "DL slot " << i
                                   << " must align to n * T_slot + T_p (TS 38.211 Sec. 4.3.1)");
                    NS_TEST_EXPECT_MSG_EQ(mu2Slots[i].lastSlotStart,
                                          mu2Slots[i].time,
                                          "GetLastSlotStart() must equal SlotIndication timestamp");
                    if (i + 1 < mu2Slots.size())
                    {
                        NS_TEST_EXPECT_MSG_EQ(mu2Slots[i + 1].sfn.Normalize(),
                                              mu2Slots[i].sfn.Normalize() + 1,
                                              "DL SfnSf must advance monotonically by 1 slot");
                        NS_TEST_EXPECT_MSG_LT_OR_EQ(
                            AbsDiff(mu2Slots[i + 1].time - mu2Slots[i].time, slotPeriodMu2),
                            NanoSeconds(2),
                            "Consecutive DL slots must be spaced by T_slot without freeze gap");
                    }
                }
            }
        }

        // Case 1A-ii: Switch inside DlCtrl of slot 2 (t = T_p + 2 ms + 20 us, like MIB arrival),
        // hitting StartSlot at a non-integer boundary of mu = 2.
        {
            StandaloneUePhyRig rig("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|",
                                   0,
                                   20.0e9,
                                   true,
                                   SLANT_RANGE_M);
            const Time tp = rig.ntnTa->GetTrueOneWayDelay();
            const Time switchTime = tp + MilliSeconds(2) + MicroSeconds(20);
            const Time simStop = tp + MilliSeconds(20);

            Simulator::Schedule(switchTime, [phy = rig.uePhy]() { phy->SetNumerology(2); });
            Simulator::Stop(simStop);
            Simulator::Run();

            const auto mu2Slots = FilterSlots(rig.phySapUser.GetSlots(), 2, switchTime);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                mu2Slots.size(),
                64u,
                "DL NTN PHY must not freeze for T_p after mid-DlCtrl mu 0 -> 2 restart");
            if (!mu2Slots.empty())
            {
                const SlotRecord& first = mu2Slots.front();
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    first.sfn.Normalize(),
                    9u,
                    "Mid-DlCtrl restarted DL SfnSf must start at slot >= 9");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    first.sfn.Normalize(),
                    13u,
                    "Mid-DlCtrl restarted DL SfnSf must not be inflated by +floor(T_p / T_slot)");
                for (size_t i = 0; i < mu2Slots.size(); ++i)
                {
                    const Time expectedStart = slotPeriodMu2 * mu2Slots[i].sfn.Normalize() + tp;
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        AbsDiff(mu2Slots[i].time, expectedStart),
                        NanoSeconds(2),
                        "Mid-DlCtrl DL slot " << i << " must align to n * T_slot + T_p");
                    if (i + 1 < mu2Slots.size())
                    {
                        NS_TEST_EXPECT_MSG_EQ(mu2Slots[i + 1].sfn.Normalize(),
                                              mu2Slots[i].sfn.Normalize() + 1,
                                              "Mid-DlCtrl DL SfnSf must advance monotonically");
                        NS_TEST_EXPECT_MSG_LT_OR_EQ(
                            AbsDiff(mu2Slots[i + 1].time - mu2Slots[i].time, slotPeriodMu2),
                            NanoSeconds(2),
                            "Mid-DlCtrl consecutive DL slots must have T_slot spacing");
                    }
                }
            }
        }
    }

    /**
     * Sub-test 1B: FDD UL-only NTN PHY (HasUlSlot() && !HasDlSlot()) numerology increase
     * (mu = 0 -> mu = 2) with non-integer T_p / T_slot and non-zero N_TA_offset = 25600 Tc.
     * Verifies UL SfnSf is not under-counted by -floor(T_p / T_slot), EndVarTti does not
     * skip slots, and UL phase aligns to n * T_slot + T_p - T_TA(t) on every subsequent slot
     * (3GPP TS 38.213 Sec. 4.2).
     */
    void RunFddUlOnlyNumerologyIncreaseCheck()
    {
        constexpr double SLANT_RANGE_M = 10000000.0;
        constexpr uint32_t N_TA_OFFSET_TC = 25600;
        const Time slotPeriodMu2 = MicroSeconds(250);

        StandaloneUePhyRig rig("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|",
                               0,
                               30.0e9,
                               true,
                               SLANT_RANGE_M,
                               N_TA_OFFSET_TC);
        const Time tp = rig.ntnTa->GetTrueOneWayDelay();
        const Time switchTime = MilliSeconds(5);
        const Time simStop = MilliSeconds(20);

        Simulator::Schedule(switchTime, [phy = rig.uePhy]() { phy->SetNumerology(2); });
        Simulator::Stop(simStop);
        Simulator::Run();

        const auto mu2Slots = FilterSlots(rig.phySapUser.GetSlots(), 2, switchTime);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            mu2Slots.size(),
            50u,
            "FDD UL-only NTN PHY must execute continuous mu = 2 slots after restart");
        if (mu2Slots.empty())
        {
            return;
        }

        const SlotRecord& first = mu2Slots.front();
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            first.sfn.Normalize(),
            156u,
            "Restarted FDD UL SfnSf must include TA advance (+(T_TA - T_p) / T_slot), "
            "not wall-clock floor(now / T_slot) + 1");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(first.sfn.Normalize(),
                                    157u,
                                    "Restarted FDD UL SfnSf must match immediate next UL slot");

        for (size_t i = 0; i < mu2Slots.size(); ++i)
        {
            const Time ulOffset = tp - rig.ntnTa->GetTotalTa(mu2Slots[i].time);
            const Time expectedStart = slotPeriodMu2 * mu2Slots[i].sfn.Normalize() + ulOffset;
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                AbsDiff(mu2Slots[i].time, expectedStart),
                NanoSeconds(2),
                "FDD UL slot " << i
                               << " must align to n * T_slot + T_p - T_TA (including N_TA_offset) "
                                  "without permanent phase drift (TS 38.213 Sec. 4.2)");
            if (i + 1 < mu2Slots.size())
            {
                NS_TEST_EXPECT_MSG_EQ(mu2Slots[i + 1].sfn.Normalize(),
                                      mu2Slots[i].sfn.Normalize() + 1,
                                      "FDD UL SfnSf must advance by 1 without slot-skip jump");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(mu2Slots[i + 1].time - mu2Slots[i].time, slotPeriodMu2),
                    NanoSeconds(2),
                    "Consecutive FDD UL slots must remain spaced by T_slot");
            }
        }
    }

    /**
     * Sub-test 1C: Numerology decrease (mu = 2 -> mu = 0, e.g., FR2 Ka-band to S-band HO or
     * RLF reselection) on both DL-only and FDD UL-only NTN PHYs. Verifies neither StartSlot()
     * nor EndVarTti() freezes or corrupts SfnSf / UL phase.
     */
    void RunNumerologyDecreaseCheck()
    {
        constexpr double SLANT_RANGE_M = 10000000.0;
        const Time slotPeriodMu0 = MilliSeconds(1);

        // DL-only mu = 2 -> mu = 0
        {
            StandaloneUePhyRig rig("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|",
                                   2,
                                   20.0e9,
                                   true,
                                   SLANT_RANGE_M);
            const Time tp = rig.ntnTa->GetTrueOneWayDelay();
            // Switch in idle gap of mu = 2 slot 20 (t = T_p + 5.1 ms); StartSlot fires at
            // T_p + 5.25 ms, uniquely restarting at mu = 0 slot 6 (t = T_p + 6.0 ms).
            const Time switchTime = tp + MilliSeconds(5) + MicroSeconds(100);
            const Time simStop = tp + MilliSeconds(20);

            Simulator::Schedule(switchTime, [phy = rig.uePhy]() { phy->SetNumerology(0); });
            Simulator::Stop(simStop);
            Simulator::Run();

            const auto mu0Slots = FilterSlots(rig.phySapUser.GetSlots(), 0, switchTime);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                mu0Slots.size(),
                12u,
                "DL NTN PHY must not freeze after mu 2 -> 0 numerology decrease");
            if (!mu0Slots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    mu0Slots.front().sfn.Normalize(),
                    6u,
                    "DL mu 2 -> 0 restart at T_p + 5.25 ms must resume at slot 6");
                for (size_t i = 0; i < mu0Slots.size(); ++i)
                {
                    const Time expectedStart = slotPeriodMu0 * mu0Slots[i].sfn.Normalize() + tp;
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        AbsDiff(mu0Slots[i].time, expectedStart),
                        NanoSeconds(2),
                        "DL mu = 0 slot " << i << " must align to n * 1ms + T_p");
                    if (i + 1 < mu0Slots.size())
                    {
                        NS_TEST_EXPECT_MSG_EQ(mu0Slots[i + 1].sfn.Normalize(),
                                              mu0Slots[i].sfn.Normalize() + 1,
                                              "DL mu = 0 SfnSf must advance monotonically");
                    }
                }
            }
        }

        // FDD UL-only mu = 2 -> mu = 0
        {
            StandaloneUePhyRig rig("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|",
                                   2,
                                   30.0e9,
                                   true,
                                   SLANT_RANGE_M);
            const Time tp = rig.ntnTa->GetTrueOneWayDelay();
            // At t = 5 ms, UL PHY is inside mu = 2 slot 153 (ends at 5.1436 ms); next aligned
            // mu = 0 UL slot is slot 39 (39 ms - T_p ~ 5.6436 ms).
            const Time switchTime = MilliSeconds(5);
            const Time simStop = MilliSeconds(20);

            Simulator::Schedule(switchTime, [phy = rig.uePhy]() { phy->SetNumerology(0); });
            Simulator::Stop(simStop);
            Simulator::Run();

            const auto mu0Slots = FilterSlots(rig.phySapUser.GetSlots(), 0, switchTime);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                mu0Slots.size(),
                12u,
                "FDD UL-only NTN PHY must not freeze after mu 2 -> 0 numerology decrease");
            if (!mu0Slots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    mu0Slots.front().sfn.Normalize(),
                    39u,
                    "FDD UL mu 2 -> 0 restart around t = 5.14 ms must resume at UL slot 39");
                for (size_t i = 0; i < mu0Slots.size(); ++i)
                {
                    const Time ulOffset = tp - rig.ntnTa->GetTotalTa(mu0Slots[i].time);
                    const Time expectedStart =
                        slotPeriodMu0 * mu0Slots[i].sfn.Normalize() + ulOffset;
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        AbsDiff(mu0Slots[i].time, expectedStart),
                        NanoSeconds(2),
                        "FDD UL mu = 0 slot " << i << " must align to n * 1ms + T_p - T_TA");
                    if (i + 1 < mu0Slots.size())
                    {
                        NS_TEST_EXPECT_MSG_EQ(mu0Slots[i + 1].sfn.Normalize(),
                                              mu0Slots[i].sfn.Normalize() + 1,
                                              "FDD UL mu = 0 SfnSf must advance monotonically");
                    }
                }
            }
        }
    }

    /**
     * Sub-test 1D: TDD NTN PHY (HasDlSlot() && HasUlSlot()) numerology change (mu = 0 -> mu = 1)
     * uses the +T_p DL timeline offset (matching StartEventLoop/EndVarTti) rather than
     * T_p - T_TA or 0.
     */
    void RunTddNumerologyChangeCheck()
    {
        constexpr double SLANT_RANGE_M = 6050000.0; // T_p ~ 20.1806 ms (mod 0.5 ms = 180.6 us)
        const Time slotPeriodMu1 = MicroSeconds(500);

        StandaloneUePhyRig rig("DL|DL|DL|F|UL|", 0, 2.185e9, true, SLANT_RANGE_M);
        const Time tp = rig.ntnTa->GetTrueOneWayDelay();
        const Time switchTime = tp + MilliSeconds(2) + MicroSeconds(200);
        const Time simStop = tp + MilliSeconds(15); // Window (12.8 ms) < T_p (20.18 ms)

        Simulator::Schedule(switchTime, [phy = rig.uePhy]() { phy->SetNumerology(1); });
        Simulator::Stop(simStop);
        Simulator::Run();

        const auto mu1Slots = FilterSlots(rig.phySapUser.GetSlots(), 1, switchTime);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(mu1Slots.size(),
                                    20u,
                                    "TDD NTN PHY must not freeze for T_p after mu 0 -> 1 restart");
        if (mu1Slots.empty())
        {
            return;
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(mu1Slots.front().sfn.Normalize(),
                                    6u,
                                    "TDD restarted SfnSf must start at slot 6 or 7");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(mu1Slots.front().sfn.Normalize(),
                                    7u,
                                    "TDD restarted SfnSf must not be inflated by +T_p / T_slot");
        for (size_t i = 0; i < mu1Slots.size(); ++i)
        {
            const Time expectedStart = slotPeriodMu1 * mu1Slots[i].sfn.Normalize() + tp;
            NS_TEST_EXPECT_MSG_LT_OR_EQ(AbsDiff(mu1Slots[i].time, expectedStart),
                                        NanoSeconds(2),
                                        "TDD NTN slot " << i << " must align to n * 0.5ms + T_p");
            if (i + 1 < mu1Slots.size())
            {
                NS_TEST_EXPECT_MSG_EQ(mu1Slots[i + 1].sfn.Normalize(),
                                      mu1Slots[i].sfn.Normalize() + 1,
                                      "TDD NTN SfnSf must advance monotonically");
            }
        }
    }

    /**
     * Sub-test 1E: Edge case now < timelineOffset (handover from nearby LEO T_p ~ 2 ms to
     * distant MEO T_p ~ 33.36 ms with numerology change mu = 0 -> mu = 2). Verifies
     * StartSlot() clamps elapsed < 0 cleanly to slot 0 at t = T_p_new without unsigned
     * underflow or scheduling before T_p_new.
     */
    void RunNowBeforeTimelineOffsetEdgeCheck()
    {
        constexpr double LEO_RANGE_M = 600000.0;
        constexpr double MEO_RANGE_M = 10000000.0;
        const Time slotPeriodMu2 = MicroSeconds(250);

        StandaloneUePhyRig rig("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|", 0, 20.0e9, true, LEO_RANGE_M);
        Ptr<ConstantPositionMobilityModel> meoSatMob =
            CreateObject<ConstantPositionMobilityModel>();
        meoSatMob->SetPosition(Vector(0.0, 0.0, MEO_RANGE_M));
        const Time tpMeo = rig.delayModel->GetDelay(meoSatMob, rig.ueMob);

        // At t = 4.5 ms (idle gap of LEO slot 2, well before tpMeo ~ 33.36 ms), switch target
        // satellite to MEO and change numerology 0 -> 2. StartSlot triggers at ~5.001 ms < tpMeo.
        const Time switchTime = MilliSeconds(4) + MicroSeconds(500);
        const Time simStop = tpMeo + MilliSeconds(5);

        Simulator::Schedule(switchTime, [phy = rig.uePhy, ta = rig.ntnTa, meoSatMob]() {
            ta->SetSatelliteMobility(meoSatMob);
            phy->SetNumerology(2);
        });
        Simulator::Stop(simStop);
        Simulator::Run();

        const auto mu2Slots = FilterSlots(rig.phySapUser.GetSlots(), 2, switchTime);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            mu2Slots.size(),
            18u,
            "DL PHY switching to farther cell (now < T_p_new) must run slots from T_p_new onward");
        if (mu2Slots.empty())
        {
            return;
        }
        NS_TEST_EXPECT_MSG_EQ(
            mu2Slots.front().sfn.Normalize(),
            0u,
            "When now < timelineOffset, restart must begin at SfnSf slot 0 (no unsigned wrap)");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            AbsDiff(mu2Slots.front().time, tpMeo),
            NanoSeconds(2),
            "When now < timelineOffset, slot 0 must start at exact t = timelineOffset (T_p_new)");
        for (size_t i = 0; i < mu2Slots.size(); ++i)
        {
            const Time expectedStart = slotPeriodMu2 * mu2Slots[i].sfn.Normalize() + tpMeo;
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                AbsDiff(mu2Slots[i].time, expectedStart),
                NanoSeconds(2),
                "Post-HO MEO slot " << i << " must align to n * T_slot + T_p_new");
            if (i + 1 < mu2Slots.size())
            {
                NS_TEST_EXPECT_MSG_EQ(mu2Slots[i + 1].sfn.Normalize(),
                                      mu2Slots[i].sfn.Normalize() + 1,
                                      "Post-HO MEO SfnSf must advance monotonically from 0");
            }
        }
    }

    /**
     * Sub-test 1F: Terrestrial regression guard (m_ntnTa == nullptr). Verifies numerology
     * change mu = 0 -> mu = 2 keeps zero-offset wall-clock alignment t = n * T_slot.
     */
    void RunTerrestrialRegressionCheck()
    {
        const Time slotPeriodMu2 = MicroSeconds(250);
        StandaloneUePhyRig rig("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|", 0, 3.5e9, false, 0.0);

        const Time switchTime = MilliSeconds(2) + MicroSeconds(300);
        const Time simStop = MilliSeconds(10);

        Simulator::Schedule(switchTime, [phy = rig.uePhy]() { phy->SetNumerology(2); });
        Simulator::Stop(simStop);
        Simulator::Run();

        const auto mu2Slots = FilterSlots(rig.phySapUser.GetSlots(), 2, switchTime);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(mu2Slots.size(),
                                    25u,
                                    "Terrestrial UE PHY must continue running after mu 0 -> 2");
        if (mu2Slots.empty())
        {
            return;
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(mu2Slots.front().sfn.Normalize(),
                                    12u,
                                    "Terrestrial restart must resume at slot 12 or 13");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(mu2Slots.front().sfn.Normalize(),
                                    13u,
                                    "Terrestrial restart must resume at slot 12 or 13");
        for (size_t i = 0; i < mu2Slots.size(); ++i)
        {
            const Time expectedStart = slotPeriodMu2 * mu2Slots[i].sfn.Normalize();
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                AbsDiff(mu2Slots[i].time, expectedStart),
                NanoSeconds(2),
                "Terrestrial slot " << i << " must stay aligned to n * T_slot");
            if (i + 1 < mu2Slots.size())
            {
                NS_TEST_EXPECT_MSG_EQ(mu2Slots[i + 1].sfn.Normalize(),
                                      mu2Slots[i].sfn.Normalize() + 1,
                                      "Terrestrial SfnSf must advance monotonically");
            }
        }
    }

    void DoRun() override
    {
        RunDlNumerologyIncreaseCheck();
        RunFddUlOnlyNumerologyIncreaseCheck();
        RunNumerologyDecreaseCheck();
        RunTddNumerologyChangeCheck();
        RunNowBeforeTimelineOffsetEdgeCheck();
        RunTerrestrialRegressionCheck();
    }
};

/**
 * @ingroup tests
 * @brief End-to-end FDD NTN verification of NrUePhy::StartSlot() numerology-change restart:
 *        (1) Real-RRC MEO Ka-band (mu = 2) initial attach where CampOnGnb starts UE DL PHY at
 *        mu = 0 and MIB switches it to mu = 2: confirms no T_p freeze, exact SIB1/RAR/UL_DCI
 *        SfnSf and RxSfnSf, and successful connection establishment;
 *        (2) Both-BWP (DL and UL) mu = 0 -> mu = 2 switch over real speed-of-light channel:
 *        confirms DL->UL UL_DCI RxSfnSf inside the [T_p, 2*T_p] window matches gNB TX slot and
 *        subsequent UL PRACH transmission arrives at gNB UL PHY with zero phase error
 *        (3GPP TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2).
 */
class NrNtnUePhyNumerologyRestartE2eTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnUePhyNumerologyRestartE2eTestCase()
        : TestCase("Verify end-to-end FDD NTN mu = 0 to 2 restart preserves DL slot loop, "
                   "SIB1 and UL_DCI RxSfnSf, and UL gNB arrival phase per TS 38.211 Sec. 4.3.1 "
                   "and TS 38.213 Sec. 4.2")
    {
    }

  private:
    /**
     * @brief Sampled UE DL PHY slot state captured at a probe timestamp.
     */
    struct DlProbeSample
    {
        uint64_t expectedSlot{0}; ///< Expected gNB-aligned mu = 2 slot index
        SfnSf observedSfn;        ///< Observed ueDlPhy->GetCurrentSfnSf()
    };

    /**
     * @brief Captured control message reception metadata for RxSfnSf audit.
     */
    struct CtrlRxRecord
    {
        Time rxTime;            ///< Reception timestamp at UE PHY
        SfnSf traceSfn;         ///< SfnSf reported by UePhyRxedCtrlMsgsTrace
        bool hasRxSfnSf{false}; ///< Whether NrUeNetDevice stamped RxSfnSf
        SfnSf rxSfnSf;          ///< Stamped RxSfnSf from NrUeNetDevice::RouteIngoingCtrlMsgs
    };

    /**
     * @brief Audit state for Sub-test 2A (Real-RRC MEO mu = 2 initial attach).
     */
    struct RealRrcAttachAudit
    {
        std::vector<DlProbeSample> dlProbes;  ///< Periodic DL PHY slot probes during [T_p, 2*T_p]
        bool hasGnbSib1Tx{false};             ///< True once first gNB SIB1 TX is recorded
        uint64_t firstGnbSib1TxSlot{0};       ///< First gNB SIB1 TX normalized slot index
        bool hasUeSib1Rx{false};              ///< True once first UE SIB1 RX is recorded
        CtrlRxRecord firstUeSib1Rx;           ///< First UE SIB1 RX record
        std::set<uint64_t> gnbRarTxSlots;     ///< All gNB DL TX slots carrying RAR
        std::set<uint64_t> gnbUlDciTxSlots;   ///< All gNB DL TX slots carrying UL_DCI
        std::vector<CtrlRxRecord> ueRarRxs;   ///< RARs received on UE UL PHY
        std::vector<CtrlRxRecord> ueUlDciRxs; ///< UL_DCIs received on UE UL PHY
        bool rrcConnected{false};             ///< True when UE RRC ConnectionEstablished fires
    };

    /**
     * @brief Audit state for Sub-test 2B (both-BWP mu 0 -> 2 switch with UL_DCI and UL TX).
     */
    struct BothBwpSwitchAudit
    {
        std::set<uint64_t> gnbUlDciTxSlots; ///< gNB DL TX slots carrying UL_DCI for test RNTI
        std::vector<CtrlRxRecord> ueUlDcis; ///< UL_DCI receptions on UE UL PHY
        bool hasUeRachTx{false};            ///< True once UE UL PHY transmits probe RACH preamble
        Time ueRachTxTime;                  ///< UE UL PHY TX timestamp for probe RACH preamble
        SfnSf ueRachTxSfn;                  ///< UE UL PHY SfnSf at probe RACH TX
        bool hasGnbRachRx{false};           ///< True once gNB UL PHY receives probe RACH preamble
        Time gnbRachRxTime;                 ///< gNB UL PHY RX timestamp for probe RACH preamble
        SfnSf gnbRachRxSfn;                 ///< gNB UL PHY SfnSf at probe RACH RX
    };

    /**
     * Compute absolute difference between two ns-3 Time values.
     *
     * @param a First timestamp.
     * @param b Second timestamp.
     * @return Non-negative |a - b|.
     */
    static Time AbsDiff(Time a, Time b)
    {
        return (a >= b) ? (a - b) : (b - a);
    }

    /**
     * Sub-test 2A: Real-RRC FDD Ka-band MEO 10,000 km (mu = 2, T_p ~ 33.36 ms).
     * AttachToGnb initializes UE DL PHY to mu = 0 via CampOnGnb, then MIB switches it to
     * mu = 2 at t = T_p. Verifies no T_p freeze across [T_p + 5 ms, T_p + 25 ms], exact
     * SIB1 SfnSf/RxSfnSf at t = T_p + 5 ms, exact RAR/UL_DCI RxSfnSf, and RRC attach.
     */
    void RunRealRrcMeoMu2AttachNoFreezeCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        RealRrcAttachAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;

        constexpr uint8_t MU = 2;
        const Time slotPeriod = MicroSeconds(250);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 10000000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        const Time tp = delayModel->GetDelay(satMob, ueMob);
        const Time maxRtt = tp * 2;
        const uint32_t kOffsetSlots =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt, slotPeriod, 4);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(20.0e9, 50e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(30.0e9, 50e6, 1));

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
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffsetSlots + 32));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));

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
        gnbDlPhy->SetAttribute("Numerology", UintegerValue(MU));
        gnbDlPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbDlPhy->SetTxPower(46.0);

        gnbUlPhy->SetAttribute("Numerology", UintegerValue(MU));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbUlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbUlPhy->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                 TimeValue(NanoSeconds(4700 / (1U << MU))));

        Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 0);
        Ptr<NrUePhy> ueUlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 1);
        ueDlPhy->SetTxPower(45.0);
        ueUlPhy->SetTxPower(45.0);

        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satMob);
        ta->SetPropagationDelayModel(delayModel);
        ueDlPhy->SetNtnTimingAdvance(ta);
        ueUlPhy->SetNtnTimingAdvance(ta);

        gnbDlPhy->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](RealRrcAttachAudit* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg)
                    {
                        return;
                    }
                    const uint64_t slot = sfn.Normalize();
                    if (msg->GetMessageType() == NrControlMessage::SIB1 && !st->hasGnbSib1Tx)
                    {
                        st->hasGnbSib1Tx = true;
                        st->firstGnbSib1TxSlot = slot;
                    }
                    else if (msg->GetMessageType() == NrControlMessage::RAR)
                    {
                        st->gnbRarTxSlots.insert(slot);
                    }
                    else if (msg->GetMessageType() == NrControlMessage::UL_DCI)
                    {
                        st->gnbUlDciTxSlots.insert(slot);
                    }
                },
                &audit));

        ueDlPhy->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](RealRrcAttachAudit* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg || msg->GetMessageType() != NrControlMessage::SIB1 ||
                        st->hasUeSib1Rx)
                    {
                        return;
                    }
                    st->hasUeSib1Rx = true;
                    st->firstUeSib1Rx = {Simulator::Now(),
                                         sfn,
                                         msg->HasRxSfnSf(),
                                         msg->HasRxSfnSf() ? msg->GetRxSfnSf() : SfnSf()};
                },
                &audit));

        ueUlPhy->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](RealRrcAttachAudit* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg)
                    {
                        return;
                    }
                    CtrlRxRecord rec{Simulator::Now(),
                                     sfn,
                                     msg->HasRxSfnSf(),
                                     msg->HasRxSfnSf() ? msg->GetRxSfnSf() : SfnSf()};
                    if (msg->GetMessageType() == NrControlMessage::RAR)
                    {
                        st->ueRarRxs.push_back(rec);
                    }
                    else if (msg->GetMessageType() == NrControlMessage::UL_DCI)
                    {
                        st->ueUlDciRxs.push_back(rec);
                    }
                },
                &audit));

        DynamicCast<NrUeNetDevice>(ueDevs.Get(0))
            ->GetRrc()
            ->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeBoundCallback(
                    +[](RealRrcAttachAudit* st, uint64_t, uint16_t, uint16_t) {
                        st->rrcConnected = true;
                    },
                    &audit));

        InternetStackHelper internet;
        internet.Install(ueNodes);
        epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        // Probe UE DL PHY inside [T_p + 5 ms, T_p + 25 ms] (which falls completely inside the
        // T_p ~ 33.36 ms freeze window if StartSlot ignores m_ntnTa after MIB mu 0 -> 2).
        for (uint32_t msOffset : {5u, 10u, 15u, 20u, 25u})
        {
            const uint64_t expectedSlot = static_cast<uint64_t>(msOffset) * 4u;
            const Time probeTime = tp + MilliSeconds(msOffset) + MicroSeconds(100);
            Simulator::Schedule(probeTime, [&audit, ueDlPhy, expectedSlot]() {
                audit.dlProbes.push_back({expectedSlot, ueDlPhy->GetCurrentSfnSf()});
            });
        }

        Simulator::Stop(maxRtt * 4 + MilliSeconds(250));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(audit.dlProbes.size(),
                              5u,
                              "All five DL slot probes during [T_p + 5 ms, T_p + 25 ms] must run");
        for (const auto& probe : audit.dlProbes)
        {
            NS_TEST_EXPECT_MSG_EQ(probe.observedSfn.GetNumerology(),
                                  MU,
                                  "UE DL PHY must be on mu = 2 after MIB switch");
            NS_TEST_EXPECT_MSG_EQ(
                probe.observedSfn.Normalize(),
                probe.expectedSlot,
                "UE DL PHY must advance continuously through [T_p, 2*T_p] without T_p freeze "
                "or inflated SfnSf");
        }

        NS_TEST_EXPECT_MSG_EQ(audit.hasGnbSib1Tx, true, "gNB must transmit initial SIB1");
        NS_TEST_EXPECT_MSG_EQ(audit.hasUeSib1Rx, true, "UE DL PHY must receive initial SIB1");
        if (audit.hasGnbSib1Tx && audit.hasUeSib1Rx)
        {
            NS_TEST_EXPECT_MSG_EQ(audit.firstUeSib1Rx.traceSfn.GetNumerology(),
                                  MU,
                                  "First SIB1 must be received on restarted mu = 2 slot");
            NS_TEST_EXPECT_MSG_EQ(
                audit.firstUeSib1Rx.traceSfn.Normalize(),
                audit.firstGnbSib1TxSlot,
                "First SIB1 arrival SfnSf at T_p + 5 ms must match gNB TX slot (not inflated)");
            NS_TEST_EXPECT_MSG_EQ(audit.firstUeSib1Rx.hasRxSfnSf,
                                  true,
                                  "NrUeNetDevice must stamp RxSfnSf onto received SIB1");
            if (audit.firstUeSib1Rx.hasRxSfnSf)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    audit.firstUeSib1Rx.rxSfnSf.Normalize(),
                    audit.firstGnbSib1TxSlot,
                    "Stamped RxSfnSf on first SIB1 must match gNB TX slot (not frozen/inflated)");
            }
        }

        NS_TEST_EXPECT_MSG_EQ(audit.rrcConnected,
                              true,
                              "MEO mu = 2 Real-RRC UE must complete RRC connection establishment");
        NS_TEST_EXPECT_MSG_GT(audit.ueRarRxs.size(), 0u, "UE must receive at least one RAR");
        for (const auto& rar : audit.ueRarRxs)
        {
            NS_TEST_EXPECT_MSG_EQ(rar.hasRxSfnSf, true, "RAR must carry stamped RxSfnSf");
            NS_TEST_EXPECT_MSG_EQ(rar.rxSfnSf.GetNumerology(),
                                  MU,
                                  "RAR RxSfnSf must use serving numerology mu = 2");
            NS_TEST_EXPECT_MSG_EQ(audit.gnbRarTxSlots.count(rar.rxSfnSf.Normalize()),
                                  1u,
                                  "RAR RxSfnSf must match an actual gNB RAR TX slot");
        }
        NS_TEST_EXPECT_MSG_GT(audit.ueUlDciRxs.size(),
                              0u,
                              "UE must receive at least one UL_DCI during RRC setup");
        for (const auto& dci : audit.ueUlDciRxs)
        {
            NS_TEST_EXPECT_MSG_EQ(dci.hasRxSfnSf, true, "UL_DCI must carry stamped RxSfnSf");
            NS_TEST_EXPECT_MSG_EQ(dci.rxSfnSf.GetNumerology(),
                                  MU,
                                  "UL_DCI RxSfnSf must use serving numerology mu = 2");
            NS_TEST_EXPECT_MSG_EQ(audit.gnbUlDciTxSlots.count(dci.rxSfnSf.Normalize()),
                                  1u,
                                  "UL_DCI RxSfnSf must match an actual gNB UL_DCI TX slot");
        }
    }

    /**
     * Sub-test 2B: End-to-end FDD NTN both-BWP numerology switch (UE DL and UL PHYs start
     * at mu = 0 while MEO gNB runs at mu = 2; MIB switches UE DL PHY at t = T_p and UL PHY
     * switches at t = T_p + 4 ms). Verifies:
     *  1. A real gNB UL_DCI arriving inside [T_p + 5 ms, 2 * T_p] carries exact RxSfnSf
     *     matching the gNB TX slot (no DL freeze / SfnSf corruption),
     *  2. A real UL PRACH transmission sent after UL mu 0 -> 2 restart transmits at the exact
     *     TA-advanced UL phase and arrives at gNB UL PHY in the matching gNB slot with
     *     residual timing error <= 10 ns (well inside mu = 2 CP tolerance 1175 ns).
     */
    void RunFddBothBwpNumerologySwitchRxSfnAndUlPhaseCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        BothBwpSwitchAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;

        constexpr uint8_t MU = 2;
        constexpr uint16_t TEST_RNTI = 50;
        constexpr uint8_t PROBE_RAP_ID = 42;
        const Time slotPeriod = MicroSeconds(250);
        const Time symPeriod = slotPeriod / 14;

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 10000000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        const Time tp = delayModel->GetDelay(satMob, ueMob);
        const Time maxRtt = tp * 2;
        const uint32_t kOffsetSlots =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt, slotPeriod, 4);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(20.0e9, 40e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(30.0e9, 40e6, 1));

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
        nrHelper->SetSchedulerAttribute("EnableSrsInUlSlots", BooleanValue(false));
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffsetSlots + 32));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));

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

        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        Ptr<NrGnbPhy> gnbDlPhy = gnbDev->GetPhy(0);
        Ptr<NrGnbPhy> gnbUlPhy = gnbDev->GetPhy(1);
        gnbDlPhy->SetAttribute("Numerology", UintegerValue(MU));
        gnbDlPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbDlPhy->SetTxPower(46.0);

        gnbUlPhy->SetAttribute("Numerology", UintegerValue(MU));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbUlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbUlPhy->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                 TimeValue(NanoSeconds(4700 / (1U << MU))));

        Ptr<NrUePhy> ueDlPhy = ueDev->GetPhy(0);
        Ptr<NrUePhy> ueUlPhy = ueDev->GetPhy(1);
        ueDlPhy->SetTxPower(45.0);
        ueUlPhy->SetTxPower(45.0);
        ueUlPhy->SetAttribute("NtnTaReportPeriod", TimeValue(Time(0)));

        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satMob);
        ta->SetPropagationDelayModel(delayModel);
        ueDlPhy->SetNtnTimingAdvance(ta);
        ueUlPhy->SetNtnTimingAdvance(ta);

        gnbDev->ConfigureCell();
        gnbDev->GetMac(1)->GetGnbCmacSapProvider()->AddUe(TEST_RNTI);
        gnbUlPhy->GetGnbCphySapProvider()->AddUe(TEST_RNTI);

        ueDev->GetRrc()->SetPrimaryDlIndex(0);
        ueDev->GetRrc()->SetPrimaryUlIndex(1);
        for (uint32_t i = 0; i < gnbDev->GetCcMapSize(); ++i)
        {
            const auto& gnbSched = gnbDev->GetScheduler(i);
            const auto& gnbPhy = gnbDev->GetPhy(i);
            const uint32_t arfcn = gnbDev->GetBwpArfcn(i);
            const uint16_t ueBwpId = ueDev->GetArfcnBwpId(arfcn);
            ueDev->GetPhy(ueBwpId)->RegisterToGnb(gnbDev->GetCellId());
            ueDev->GetMac(ueBwpId)->SetNumHarqProcess(gnbDev->GetMac(i)->GetNumHarqProcess());
            // Start both UE DL and UL PHYs at mu = 0 (mirroring DoStartCellSelection()) so
            // both undergo a real mu = 0 -> 2 numerology restart after starting.
            ueDev->GetRrc()->ReconfigureFromSib1(ueBwpId,
                                                 gnbDev->GetCellId(),
                                                 gnbSched->GetDlCtrlSyms(),
                                                 gnbSched->GetUlCtrlSyms(),
                                                 gnbPhy->GetSymbolsPerSlot(),
                                                 0,
                                                 gnbPhy->GetPattern(),
                                                 gnbPhy->GetNumRbPerRbg());
            ueDev->GetPhy(ueBwpId)->GetUeCphySapProvider()->SetDlBandwidth(
                gnbDev->GetBwpDlBandwidth(i));
            ueDev->GetPhy(ueBwpId)->GetUeCphySapProvider()->SetRnti(TEST_RNTI);
            ueDev->GetMac(ueBwpId)->GetUeCmacSapProvider()->SetRnti(TEST_RNTI);
            gnbPhy->RegisterUe(ueDev->GetImsi(), ueDev);
        }

        gnbDlPhy->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](BothBwpSwitchAudit* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg || msg->GetMessageType() != NrControlMessage::UL_DCI)
                    {
                        return;
                    }
                    auto dciMsg =
                        ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
                    if (dciMsg && dciMsg->GetDciInfoElement() &&
                        dciMsg->GetDciInfoElement()->m_rnti == TEST_RNTI)
                    {
                        st->gnbUlDciTxSlots.insert(sfn.Normalize());
                    }
                },
                &audit));

        ueUlPhy->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](BothBwpSwitchAudit* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg || msg->GetMessageType() != NrControlMessage::UL_DCI)
                    {
                        return;
                    }
                    auto dciMsg =
                        ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
                    if (!dciMsg || !dciMsg->GetDciInfoElement() ||
                        dciMsg->GetDciInfoElement()->m_rnti != TEST_RNTI)
                    {
                        return;
                    }
                    st->ueUlDcis.push_back({Simulator::Now(),
                                            sfn,
                                            msg->HasRxSfnSf(),
                                            msg->HasRxSfnSf() ? msg->GetRxSfnSf() : SfnSf()});
                },
                &audit));

        ueUlPhy->TraceConnectWithoutContext(
            "UePhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](BothBwpSwitchAudit* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg || msg->GetMessageType() != NrControlMessage::RACH_PREAMBLE ||
                        st->hasUeRachTx)
                    {
                        return;
                    }
                    auto rachMsg = DynamicCast<const NrRachPreambleMessage>(msg);
                    if (rachMsg && rachMsg->GetRapId() == PROBE_RAP_ID)
                    {
                        st->hasUeRachTx = true;
                        st->ueRachTxTime = Simulator::Now();
                        st->ueRachTxSfn = sfn;
                    }
                },
                &audit));

        gnbUlPhy->TraceConnectWithoutContext(
            "GnbPhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](BothBwpSwitchAudit* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg || msg->GetMessageType() != NrControlMessage::RACH_PREAMBLE ||
                        st->hasGnbRachRx)
                    {
                        return;
                    }
                    auto rachMsg = DynamicCast<const NrRachPreambleMessage>(msg);
                    if (rachMsg && rachMsg->GetRapId() == PROBE_RAP_ID)
                    {
                        st->hasGnbRachRx = true;
                        st->gnbRachRxTime = Simulator::Now();
                        st->gnbRachRxSfn = sfn;
                    }
                },
                &audit));

        // 1. Trigger a real gNB UL_DCI around t ~ 12.5 ms (arriving at UE DL PHY around
        //    t ~ 45.9 ms, squarely inside the T_p ~ 33.36 ms freeze window after MIB switch).
        Simulator::Schedule(MilliSeconds(12), [gnbUlPhy]() {
            Ptr<NrSRMessage> sr = Create<NrSRMessage>();
            sr->SetRNTI(TEST_RNTI);
            sr->SetSourceBwpArfcn(gnbUlPhy->DoGetArfcn());
            gnbUlPhy->PhyCtrlMessagesReceived(sr);
        });

        // 2. Switch UE UL PHY from mu = 0 -> mu = 2 at t = T_p + 4 ms (mirroring SIB1 UL
        //    reconfiguration; UE DL PHY already switches 0 -> 2 on MIB arrival at t = T_p).
        Simulator::Schedule(tp + MilliSeconds(4), [ueUlPhy]() { ueUlPhy->SetNumerology(MU); });

        // 3. Transmit a probe RACH preamble well after UL mu = 0 -> 2 restart (t = T_p + 10.05 ms)
        //    to expose any persistent UL phase corruption at gNB UL PHY.
        Simulator::Schedule(tp + MilliSeconds(10) + MicroSeconds(50), [ueUlPhy]() {
            ueUlPhy->GetPhySapProvider()->SendRachPreamble(PROBE_RAP_ID, 0);
        });

        Simulator::Stop(tp * 2 + MilliSeconds(25));
        Simulator::Run();

        // Check 1: UL_DCI received inside [T_p + 5 ms, 2 * T_p] carries exact RxSfnSf.
        NS_TEST_ASSERT_MSG_GT(audit.gnbUlDciTxSlots.size(),
                              0u,
                              "gNB must transmit UL_DCI in response to SR");
        NS_TEST_ASSERT_MSG_GT(audit.ueUlDcis.size(),
                              0u,
                              "UE UL PHY must receive routed UL_DCI inside [T_p, 2*T_p]");
        for (const auto& dci : audit.ueUlDcis)
        {
            NS_TEST_EXPECT_MSG_EQ(dci.hasRxSfnSf,
                                  true,
                                  "Routed UL_DCI must carry stamped RxSfnSf from DL PHY");
            NS_TEST_EXPECT_MSG_EQ(dci.rxSfnSf.GetNumerology(),
                                  MU,
                                  "Routed UL_DCI RxSfnSf must have numerology mu = 2");
            NS_TEST_EXPECT_MSG_EQ(
                audit.gnbUlDciTxSlots.count(dci.rxSfnSf.Normalize()),
                1u,
                "UL_DCI RxSfnSf stamped during [T_p, 2*T_p] must match exact gNB DL TX slot");
        }

        // Check 2: UL transmission phase at UE and arrival slot/phase at gNB UL PHY.
        NS_TEST_EXPECT_MSG_EQ(audit.hasUeRachTx,
                              true,
                              "UE UL PHY must transmit probe RACH preamble after mu 0 -> 2");
        NS_TEST_EXPECT_MSG_EQ(audit.hasGnbRachRx,
                              true,
                              "gNB UL PHY must receive probe RACH preamble after propagation");
        if (!audit.hasUeRachTx || !audit.hasGnbRachRx)
        {
            return;
        }
        NS_TEST_EXPECT_MSG_EQ(audit.ueRachTxSfn.GetNumerology(),
                              MU,
                              "UE UL TX SfnSf must use restarted numerology mu = 2");
        NS_TEST_EXPECT_MSG_EQ(audit.gnbRachRxSfn.GetNumerology(),
                              MU,
                              "gNB UL RX SfnSf must use numerology mu = 2");

        const Time expectedUeTxTime =
            slotPeriod * audit.ueRachTxSfn.Normalize() - tp + symPeriod * 13;
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            AbsDiff(audit.ueRachTxTime, expectedUeTxTime),
            NanoSeconds(10),
            "Post-restart UE UL CTRL TX must occur at n * T_slot - T_p + 13 * T_sym "
            "(TS 38.213 Sec. 4.2)");
        NS_TEST_EXPECT_MSG_EQ(
            audit.gnbRachRxSfn.Normalize(),
            audit.ueRachTxSfn.Normalize(),
            "Post-restart UL transmission must arrive inside the matching gNB UL slot");

        const Time expectedGnbRxTime =
            slotPeriod * audit.ueRachTxSfn.Normalize() + symPeriod * 14 - NanoSeconds(1);
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            AbsDiff(audit.gnbRachRxTime, expectedGnbRxTime),
            NanoSeconds(10),
            "Post-restart UL transmission must arrive aligned to gNB UL slot end within "
            "<= 10 ns (well inside mu = 2 CP tolerance 1175 ns)");
    }

    void DoRun() override
    {
        RunRealRrcMeoMu2AttachNoFreezeCheck();
        RunFddBothBwpNumerologySwitchRxSfnAndUlPhaseCheck();
    }
};

/**
 * @ingroup tests
 * @brief Minimal NrPhySapProvider mock capturing UL SlotAllocInfo emitted by NrGnbMac.
 */
class InflightBsrStubPhySapProvider : public NrPhySapProvider
{
  public:
    /**
     * Constructor.
     *
     * @param rbNum Number of physical resource blocks on the BWP.
     */
    explicit InflightBsrStubPhySapProvider(uint32_t rbNum)
        : m_rbNum(rbNum)
    {
    }

    void SendMacPdu(const Ptr<Packet>&, const SfnSf&, uint8_t, uint16_t) override
    {
    }

    void SendControlMessage(Ptr<NrControlMessage>) override
    {
    }

    void SendRachPreamble(uint8_t, uint8_t) override
    {
    }

    void SetSlotAllocInfo(const SlotAllocInfo& slotAllocInfo) override
    {
        m_lastSlotAlloc = slotAllocInfo;
        m_hasSlotAlloc = true;
    }

    void NotifyConnectionSuccessful() override
    {
    }

    BeamId GetBeamId(uint8_t) const override
    {
        return BeamId(0, 120.0);
    }

    Ptr<const SpectrumModel> GetSpectrumModel() override
    {
        return nullptr;
    }

    uint16_t GetBwpId() const override
    {
        return 0;
    }

    uint16_t GetCellId() const override
    {
        return 1;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    uint32_t GetRbNum() const override
    {
        return m_rbNum;
    }

    void RegisterToGnb(uint16_t) override
    {
    }

    uint32_t GetArfcn() const override
    {
        return 0;
    }

    /**
     * Reset captured allocation state before invoking the next slot indication.
     */
    void ClearLastSlotAlloc()
    {
        m_hasSlotAlloc = false;
        m_lastSlotAlloc = SlotAllocInfo(SfnSf(0, 0, 0, 0));
    }

    /**
     * Retrieve the last SlotAllocInfo installed by NrGnbMac.
     *
     * @return Reference to the last captured SlotAllocInfo.
     */
    const SlotAllocInfo& GetLastSlotAlloc() const
    {
        return m_lastSlotAlloc;
    }

    /**
     * Check whether SetSlotAllocInfo was called since the last ClearLastSlotAlloc().
     *
     * @return True if an allocation was captured.
     */
    bool HasSlotAlloc() const
    {
        return m_hasSlotAlloc;
    }

  private:
    uint32_t m_rbNum{50};                             ///< Configured number of RBs on the UL BWP
    bool m_hasSlotAlloc{false};                       ///< Whether a slot allocation was captured
    SlotAllocInfo m_lastSlotAlloc{SfnSf(0, 0, 0, 0)}; ///< Last captured SlotAllocInfo
};

/**
 * @ingroup tests
 * @brief Minimal NrCcmMacSapUser mock forwarding received BSR MAC CEs back to NrGnbMac,
 *        mirroring BwpManagerGnb::DoUlReceiveMacCe().
 */
class InflightBsrStubCcmMacSapUser : public NrCcmMacSapUser
{
  public:
    /**
     * Set the target NrCcmMacSapProvider on the gNB MAC under test.
     *
     * @param provider CCM MAC SAP provider exposed by NrGnbMac.
     */
    void SetProvider(NrCcmMacSapProvider* provider)
    {
        m_provider = provider;
    }

    void UlReceiveMacCe(nr::MacCeListElement_s bsr, uint8_t) override
    {
        if (m_provider)
        {
            m_provider->ReportMacCeToScheduler(bsr);
        }
    }

    void UlReceiveSr(uint16_t rnti, uint8_t) override
    {
        if (m_provider)
        {
            m_provider->ReportSrToScheduler(rnti);
        }
    }

    void NotifyPrbOccupancy(double, uint8_t) override
    {
    }

    void NotifyTxOpportunity(TxOpportunityParameters) override
    {
    }

    void NotifyHarqDeliveryFailure() override
    {
    }

    void ReceivePdu(ReceivePduParameters) override
    {
    }

  private:
    NrCcmMacSapProvider* m_provider{nullptr}; ///< Target NrGnbMac CCM SAP provider
};

/**
 * @ingroup tests
 * @brief RAII test rig wiring a real NrGnbMac to a real NrMacSchedulerTdmaRR via production SAPs,
 *        with deterministic cleanup before stack mocks go out of scope.
 */
struct InflightBsrGnbMacRig
{
    static constexpr uint16_t TEST_RNTI = 1; ///< Target UE C-RNTI
    static constexpr uint32_t NUM_RBS = 50;  ///< UL BWP width in RBs (1 RB per RBG)
    static constexpr uint8_t UL_MCS = 14;    ///< Fixed UL MCS index (~131 B/symbol)

    InflightBsrStubPhySapProvider phyProvider{NUM_RBS}; ///< Stub PHY SAP provider
    InflightBsrStubCcmMacSapUser ccmUser;               ///< Loopback CCM SAP user
    Ptr<NrGnbMac> mac;                                  ///< Real NrGnbMac under test
    Ptr<NrMacSchedulerTdmaRR> sched;                    ///< Real TDMA RR scheduler under test
    Ptr<NrAmc> ulAmc;                                   ///< UL AMC used by the scheduler
    SfnSf nextSlot{0, 0, 1, 0};                         ///< Next UL slot to schedule

    /**
     * Construct and configure a gNB MAC + scheduler pair with a single UE and 4 UL LCGs
     * (LCG 0 = LCID 1 SRB1, LCG 1 = LCID 3, LCG 2 = LCID 4, LCG 3 = LCID 5).
     *
     * @param enableInflightAccounting Value for EnableNtnInflightBsrAccounting attribute.
     */
    explicit InflightBsrGnbMacRig(bool enableInflightAccounting)
    {
        Config::Reset();

        mac = CreateObject<NrGnbMac>();
        mac->SetAttribute("NumHarqProcess", UintegerValue(32));
        mac->SetNumRbPerRbg(1);

        sched = CreateObject<NrMacSchedulerTdmaRR>();
        sched->SetAttribute("FixedMcsDl", BooleanValue(true));
        sched->SetAttribute("StartingMcsDl", UintegerValue(UL_MCS));
        sched->SetAttribute("FixedMcsUl", BooleanValue(true));
        sched->SetAttribute("StartingMcsUl", UintegerValue(UL_MCS));
        sched->SetAttribute("HarqTimeoutSlots", UintegerValue(200));
        sched->SetAttribute("EnableNtnInflightBsrAccounting",
                            BooleanValue(enableInflightAccounting));
        sched->SetAttribute("EnableHarqReTx", BooleanValue(true));
        sched->SetAttribute("MaxHarqReTx", UintegerValue(3));
        sched->SetAttribute("EnableSrsInUlSlots", BooleanValue(false));
        sched->SetAttribute("EnableSrsInFSlots", BooleanValue(false));

        ulAmc = CreateObject<NrAmc>();
        sched->InstallDlAmc(CreateObject<NrAmc>());
        sched->InstallUlAmc(ulAmc);
        sched->SetDlCtrlSyms(1);
        sched->SetUlCtrlSyms(1);

        mac->SetPhySapProvider(&phyProvider);
        mac->SetNrCcmMacSapUser(&ccmUser);
        ccmUser.SetProvider(mac->GetNrCcmMacSapProvider());
        mac->SetNrMacSchedSapProvider(sched->GetMacSchedSapProvider());
        mac->SetNrMacCschedSapProvider(sched->GetMacCschedSapProvider());
        sched->SetMacSchedSapUser(mac->GetNrMacSchedSapUser());
        sched->SetMacCschedSapUser(mac->GetNrMacCschedSapUser());

        mac->GetGnbCmacSapProvider()->ConfigureMac(NUM_RBS, NUM_RBS);
        mac->GetGnbCmacSapProvider()->AddUe(TEST_RNTI);

        const std::array<std::pair<uint8_t, uint8_t>, 4> lcMap = {
            {{0, 1}, {1, 3}, {2, 4}, {3, 5}}};
        for (const auto& [lcg, lcId] : lcMap)
        {
            NrGnbCmacSapProvider::LcInfo lcInfo{};
            lcInfo.rnti = TEST_RNTI;
            lcInfo.lcId = lcId;
            lcInfo.lcGroup = lcg;
            lcInfo.fiveQi = 9;
            lcInfo.resourceType = nr::LogicalChannelConfigListElement_s::QBT_NON_GBR;
            mac->GetGnbCmacSapProvider()->AddLc(lcInfo, nullptr);
        }
    }

    /**
     * Detach SAP pointers, dispose ns-3 objects, and destroy simulator state cleanly.
     */
    ~InflightBsrGnbMacRig()
    {
        ccmUser.SetProvider(nullptr);
        if (sched)
        {
            sched->SetMacSchedSapUser(nullptr);
            sched->SetMacCschedSapUser(nullptr);
            sched->Dispose();
            sched = nullptr;
        }
        if (mac)
        {
            mac->SetNrMacSchedSapProvider(nullptr);
            mac->SetNrMacCschedSapProvider(nullptr);
            mac->SetPhySapProvider(nullptr);
            mac->SetNrCcmMacSapUser(nullptr);
            mac->Dispose();
            mac = nullptr;
        }
        ulAmc = nullptr;
        Simulator::Destroy();
    }

    /**
     * Inject a real SHORT_BSR MAC CE packet through NrGnbMac::DoReceivePhyPdu().
     *
     * @param lcgLevels Four 5-bit Short BSR buffer size levels for LCGs 0..3.
     */
    void DeliverShortBsr(const std::array<uint8_t, 4>& lcgLevels)
    {
        Ptr<Packet> pkt = Create<Packet>();
        NrMacShortBsrCe bsrCe;
        bsrCe.m_bufferSizeLevel_0 = lcgLevels[0];
        bsrCe.m_bufferSizeLevel_1 = lcgLevels[1];
        bsrCe.m_bufferSizeLevel_2 = lcgLevels[2];
        bsrCe.m_bufferSizeLevel_3 = lcgLevels[3];
        pkt->AddHeader(bsrCe);
        NrRadioBearerTag tag(TEST_RNTI, NrMacHeaderFsUl::SHORT_BSR, 0);
        pkt->AddPacketTag(tag);
        mac->GetPhySapUser()->ReceivePhyPdu(pkt);
    }

    /**
     * Inject an UL HARQ feedback indication into NrGnbMac::DoUlHarqFeedback().
     *
     * @param harqProcessId HARQ process ID.
     * @param ok True for ACK (UlHarqInfo::Ok), false for NACK (UlHarqInfo::NotOk).
     * @param numRetx Number of previous retransmissions (RV index).
     */
    void DeliverUlHarqFeedback(uint8_t harqProcessId, bool ok, uint8_t numRetx = 0)
    {
        UlHarqInfo info{};
        info.m_rnti = TEST_RNTI;
        info.m_harqProcessId = harqProcessId;
        info.m_bwpIndex = 0;
        info.m_tpc = 0;
        info.m_numRetx = numRetx;
        info.m_receptionStatus = ok ? UlHarqInfo::Ok : UlHarqInfo::NotOk;
        mac->GetPhySapUser()->UlHarqFeedback(info);
    }

    /**
     * Trigger one UL slot scheduling cycle through NrGnbMac::DoSlotUlIndication() and
     * return the UL DATA DCI allocated to TEST_RNTI, if any.
     *
     * @return Shared pointer to the allocated UL DATA DCI, or nullptr if none was scheduled.
     */
    std::shared_ptr<DciInfoElementTdma> StepUlSlot()
    {
        const SfnSf slot = nextSlot;
        nextSlot.Add(1);
        phyProvider.ClearLastSlotAlloc();
        mac->GetPhySapUser()->SetCurrentSfn(slot);
        mac->GetPhySapUser()->SlotUlIndication(slot, LteNrTddSlotType::UL);
        if (!phyProvider.HasSlotAlloc())
        {
            return nullptr;
        }
        for (const auto& alloc : phyProvider.GetLastSlotAlloc().m_varTtiAllocInfo)
        {
            if (alloc.m_dci && alloc.m_dci->m_format == DciInfoElementTdma::UL &&
                alloc.m_dci->m_type == DciInfoElementTdma::DATA &&
                alloc.m_dci->m_rnti == TEST_RNTI)
            {
                return alloc.m_dci;
            }
        }
        return nullptr;
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.321 Sec. 5.4.5 and Sec. 5.4.2.1 compliance for
 *        EnableNtnInflightBsrAccounting:
 *        (1) no self-TB subtraction when a TB delivers a BSR with same-TTI UL HARQ ACK,
 *        (2) no 4x per-LCG over-subtraction wiping legitimate UL/SRB buffers across LCGs,
 *        (3) no double-subtraction of active HARQ retransmissions (NDI = 0 / RV > 0), and
 *        (4) preservation of true anti-double-granting subtraction for genuinely in-flight
 *            initial-TX grants (NDI = 1, RV = 0, unACKed).
 */
class NrNtnInflightBsrAccountingTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnInflightBsrAccountingTestCase()
        : TestCase("NTN inflight BSR accounting: no self-TB, 4x per-LCG, or retx "
                   "over-subtraction (3GPP TS 38.321 Sec. 5.4.5, 5.4.2.1)")
    {
    }

  private:
    static constexpr uint8_t BSR_L8 = 8;   ///< 3GPP Table 6.1.3-1 level 8 = 102 B
    static constexpr uint8_t BSR_L11 = 11; ///< 3GPP Table 6.1.3-1 level 11 = 276 B
    static constexpr uint8_t BSR_L12 = 12; ///< 3GPP Table 6.1.3-1 level 12 = 384 B
    static constexpr uint8_t BSR_L13 = 13; ///< 3GPP Table 6.1.3-1 level 13 = 535 B
    static constexpr uint8_t BSR_L14 = 14; ///< 3GPP Table 6.1.3-1 level 14 = 745 B
    static constexpr uint8_t BSR_L15 = 15; ///< 3GPP Table 6.1.3-1 level 15 = 1038 B

    static constexpr uint32_t BSR_L8_BYTES = 102;   ///< Bytes for BSR_L8
    static constexpr uint32_t BSR_L11_BYTES = 276;  ///< Bytes for BSR_L11
    static constexpr uint32_t BSR_L12_BYTES = 384;  ///< Bytes for BSR_L12
    static constexpr uint32_t BSR_L13_BYTES = 535;  ///< Bytes for BSR_L13
    static constexpr uint32_t BSR_L14_BYTES = 745;  ///< Bytes for BSR_L14
    static constexpr uint32_t BSR_L15_BYTES = 1038; ///< Bytes for BSR_L15

    /**
     * Sub-bug 1a (3GPP TS 38.321 Sec. 5.4.5): a UL TB decoded OK in the same TTI carries
     * a SHORT_BSR reporting remaining DRB bytes (< self TBS). The already-ACKed self-TB must
     * not be subtracted from its own BSR.
     */
    void RunSelfTbSubtractionDrbCheck()
    {
        InflightBsrGnbMacRig rig(true);

        rig.DeliverShortBsr({0, BSR_L13, 0, 0});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Initial UL grant must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(dci0->m_ndi, 1, "Initial UL grant must have NDI = 1");
        NS_TEST_ASSERT_MSG_GT(dci0->m_tbSize,
                              BSR_L11_BYTES,
                              "Precondition: self-TB TBS must exceed remaining BSR");

        // Self-TB decodes OK and delivers SHORT_BSR before the same DoSlotUlIndication.
        rig.DeliverUlHarqFeedback(dci0->m_harqProcess, true, 0);
        rig.DeliverShortBsr({0, BSR_L11, 0, 0});
        auto dci1 = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dci1,
            nullptr,
            "Same-TTI ACKed self-TB must NOT subtract itself and wipe remaining DRB BSR "
            "(TS 38.321 Sec. 5.4.5)");
        if (dci1)
        {
            NS_TEST_EXPECT_MSG_EQ(dci1->m_ndi, 1, "Follow-up UL grant must be new TX (NDI = 1)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(dci1->m_tbSize,
                                        BSR_L11_BYTES,
                                        "Follow-up UL grant must cover remaining 276 B DRB buffer");
        }
    }

    /**
     * Sub-bug 1b (3GPP TS 38.321 Sec. 5.4.5): same-TTI ACKed self-TB must not wipe out
     * a small pending SRB1 buffer on LCG 0 regardless of intra-slot PDU/ACK arrival order.
     */
    void RunSelfTbSubtractionSrbReverseOrderCheck()
    {
        InflightBsrGnbMacRig rig(true);

        rig.DeliverShortBsr({0, BSR_L13, 0, 0});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Initial UL grant must be scheduled");
        NS_TEST_ASSERT_MSG_GT(dci0->m_tbSize,
                              BSR_L8_BYTES,
                              "Precondition: self-TB TBS must exceed SRB1 BSR");

        // Reverse intra-slot arrival order: SHORT_BSR (SRB1 on LCG 0) arrives before HARQ ACK.
        rig.DeliverShortBsr({BSR_L8, 0, 0, 0});
        rig.DeliverUlHarqFeedback(dci0->m_harqProcess, true, 0);
        auto dci1 = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dci1,
            nullptr,
            "Same-TTI ACKed self-TB must NOT wipe pending SRB1 buffer on LCG 0 "
            "(TS 38.321 Sec. 5.4.5)");
        if (dci1)
        {
            NS_TEST_EXPECT_MSG_EQ(dci1->m_ndi, 1, "SRB1 UL grant must be new TX (NDI = 1)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(dci1->m_tbSize,
                                        BSR_L8_BYTES,
                                        "SRB1 UL grant must cover 102 B signaling buffer");
        }
    }

    /**
     * Sub-bug 1c (3GPP TS 38.321 Sec. 5.4.5): when self-TB pid0 is ACKed in the same TTI while
     * a second initial-TX grant pid1 remains genuinely in flight, only pid1 (not pid0) is
     * subtracted from the incoming BSR.
     */
    void RunSelfTbWithOtherInflightGrantCheck()
    {
        InflightBsrGnbMacRig rig(true);

        // Slot 1: schedule pid0 (~535+ B).
        rig.DeliverShortBsr({0, BSR_L13, 0, 0});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Slot 1 grant pid0 must be scheduled");

        // Slot 2: while pid0 is still in flight, report 1038 B so pid1 is scheduled for remainder.
        rig.DeliverShortBsr({0, BSR_L15, 0, 0});
        auto dci1 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci1, nullptr, "Slot 2 grant pid1 must be scheduled for remainder");
        NS_TEST_ASSERT_MSG_NE(dci1->m_harqProcess,
                              dci0->m_harqProcess,
                              "pid1 must use a distinct HARQ process ID from pid0");

        const uint32_t tbs0 = dci0->m_tbSize;
        const uint32_t tbs1 = dci1->m_tbSize;
        NS_TEST_ASSERT_MSG_LT(tbs1,
                              BSR_L14_BYTES,
                              "Precondition: pid1 TBS must be strictly below 745 B");
        NS_TEST_ASSERT_MSG_GT(tbs0 + tbs1,
                              BSR_L14_BYTES,
                              "Precondition: pid0 + pid1 TBS must exceed 745 B");

        // Slot 3: pid0 decodes OK and delivers BSR = 745 B; pid1 remains genuinely in flight.
        rig.DeliverUlHarqFeedback(dci0->m_harqProcess, true, 0);
        rig.DeliverShortBsr({0, BSR_L14, 0, 0});
        auto dci2 = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dci2,
            nullptr,
            "ACKed self-TB pid0 must be excluded so 745 B - tbs1 remains positive");
        if (dci2)
        {
            NS_TEST_EXPECT_MSG_EQ(dci2->m_ndi, 1, "Slot 3 grant must be new TX (NDI = 1)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(dci2->m_tbSize,
                                        BSR_L14_BYTES - tbs1,
                                        "Slot 3 grant must cover 745 B minus genuinely inflight "
                                        "pid1 only (not self-TB pid0)");
            NS_TEST_EXPECT_MSG_LT(dci2->m_tbSize,
                                  BSR_L14_BYTES,
                                  "Genuinely inflight pid1 must still be subtracted from 745 B");
        }
    }

    /**
     * Sub-bug 2a (3GPP TS 38.321 Sec. 5.4.5): a single genuinely in-flight UL grant must not
     * be subtracted 4 times (once per LCG), which wipes out all 4 active LCGs when each
     * individual LCG is smaller than the grant TBS but their sum far exceeds it.
     */
    void RunFourLcgPerLcgSubtractionCheck()
    {
        InflightBsrGnbMacRig rig(true);

        // Slot 1: create 1 genuinely in-flight initial-TX grant on LCG 3 (~535+ B).
        rig.DeliverShortBsr({0, 0, 0, BSR_L13});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Slot 1 grant pid0 must be scheduled");
        const uint32_t tbs0 = dci0->m_tbSize;
        NS_TEST_ASSERT_MSG_GT(tbs0,
                              BSR_L12_BYTES,
                              "Precondition: single inflight grant TBS must exceed per-LCG 384 B");

        // Slot 2: pid0 is still in flight (unACKed); BSR reports 384 B on each of LCG 0..3
        // (total 1536 B >> tbs0).
        constexpr uint32_t totalReported = 4 * BSR_L12_BYTES;
        NS_TEST_ASSERT_MSG_GT(totalReported,
                              tbs0,
                              "Precondition: 4-LCG total reported bytes must exceed tbs0");
        rig.DeliverShortBsr({BSR_L12, BSR_L12, BSR_L12, BSR_L12});
        auto dci1 = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dci1,
            nullptr,
            "Inflight grant must be subtracted at most once across the UE, NOT 4x per LCG "
            "(total 1536 B - tbs0 must remain scheduled)");
        if (dci1)
        {
            NS_TEST_EXPECT_MSG_EQ(dci1->m_ndi, 1, "Slot 2 grant must be new TX (NDI = 1)");
            NS_TEST_EXPECT_MSG_NE(dci1->m_harqProcess,
                                  dci0->m_harqProcess,
                                  "Slot 2 grant must use a new HARQ process");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dci1->m_tbSize,
                totalReported - tbs0,
                "Scheduled UL grant must cover at least (1536 B - tbs0) across the 4 LCGs");
            NS_TEST_EXPECT_MSG_LT(
                dci1->m_tbSize,
                totalReported,
                "Inflight grant tbs0 must still be subtracted once from total reported 1536 B");
        }
    }

    /**
     * Sub-bug 2b (3GPP TS 38.321 Sec. 5.4.5): a single genuinely in-flight DRB grant must not
     * be subtracted independently from both LCG 0 (SRB1) and LCG 3 (DRB3), wiping out SRB1
     * and DRB3 when each is individually below the grant TBS while their sum exceeds it.
     */
    void RunSrbAndDrbMultiLcgSubtractionCheck()
    {
        InflightBsrGnbMacRig rig(true);

        rig.DeliverShortBsr({0, 0, 0, BSR_L13});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Slot 1 DRB grant pid0 must be scheduled");
        const uint32_t tbs0 = dci0->m_tbSize;
        NS_TEST_ASSERT_MSG_GT(tbs0,
                              BSR_L13_BYTES,
                              "Precondition: tbs0 must exceed both 384 B and 535 B");

        constexpr uint32_t totalReported = BSR_L12_BYTES + BSR_L13_BYTES; // 384 + 535 = 919 B
        NS_TEST_ASSERT_MSG_GT(totalReported,
                              tbs0,
                              "Precondition: SRB1 + DRB3 total (919 B) must exceed tbs0");

        rig.DeliverShortBsr({BSR_L12, 0, 0, BSR_L13});
        auto dci1 = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dci1,
            nullptr,
            "Single inflight grant must NOT be subtracted twice to wipe out SRB1 + DRB3");
        if (dci1)
        {
            NS_TEST_EXPECT_MSG_EQ(dci1->m_ndi, 1, "Slot 2 grant must be new TX (NDI = 1)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dci1->m_tbSize,
                totalReported - tbs0,
                "Slot 2 grant must preserve at least (SRB1 + DRB3 - tbs0) bytes");
            NS_TEST_EXPECT_MSG_LT(dci1->m_tbSize,
                                  totalReported,
                                  "Inflight grant tbs0 must still be deducted once");
        }
    }

    /**
     * Sub-bug 3a (3GPP TS 38.321 Sec. 5.4.2.1, Sec. 5.4.5): an active UL HARQ retransmission
     * (NDI = 0, RV = 1) retransmits the already-assembled HARQ buffer and drains 0 new bytes
     * from UE RLC queues; it must not be double-subtracted from incoming BSRs.
     */
    void RunHarqRetxDoubleSubtractionDrbCheck()
    {
        InflightBsrGnbMacRig rig(true);

        // Slot 1: initial TX pid0 (~535+ B).
        rig.DeliverShortBsr({0, BSR_L13, 0, 0});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Initial UL grant pid0 must be scheduled");
        const uint8_t pid0 = dci0->m_harqProcess;
        const uint32_t tbs0 = dci0->m_tbSize;

        // Slot 2: NACK pid0 -> scheduler issues HARQ retransmission (NDI = 0, RV = 1).
        rig.DeliverUlHarqFeedback(pid0, false, 0);
        auto dciRetx = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dciRetx, nullptr, "HARQ retx DCI must be scheduled after NACK");
        NS_TEST_ASSERT_MSG_EQ(dciRetx->m_harqProcess, pid0, "Retx must reuse pid0");
        NS_TEST_ASSERT_MSG_EQ(dciRetx->m_ndi, 0, "Retx DCI must have NDI = 0");
        NS_TEST_ASSERT_MSG_EQ(dciRetx->m_rv, 1, "First retx DCI must have RV = 1");

        // Slot 3: while pid0 retx is in flight (WAITING_FEEDBACK, NDI = 0), BSR reports 276 B.
        rig.DeliverShortBsr({0, BSR_L11, 0, 0});
        auto dciNew = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dciNew,
            nullptr,
            "In-flight HARQ retransmission (NDI = 0, RV = 1) drains 0 RLC bytes and must NOT "
            "be double-subtracted from BSR (TS 38.321 Sec. 5.4.2.1)");
        if (dciNew)
        {
            NS_TEST_EXPECT_MSG_EQ(dciNew->m_ndi, 1, "New UL grant must have NDI = 1");
            NS_TEST_EXPECT_MSG_EQ(dciNew->m_rv, 0, "New UL grant must have RV = 0");
            NS_TEST_EXPECT_MSG_NE(dciNew->m_harqProcess,
                                  pid0,
                                  "New UL grant must use a different HARQ process from retx pid0");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(dciNew->m_tbSize,
                                        BSR_L11_BYTES,
                                        "New UL grant must cover full 276 B DRB buffer "
                                        "(tbs0=" << tbs0 << " B retx must contribute 0)");
        }
    }

    /**
     * Sub-bug 3b (3GPP TS 38.321 Sec. 5.4.2.1, Sec. 5.4.5): a multi-attempt UL HARQ
     * retransmission (NDI = 0, RV = 2) must not wipe out a small SRB1 buffer on LCG 0.
     */
    void RunHarqRetxMultiAttemptDoubleSubtractionSrbCheck()
    {
        InflightBsrGnbMacRig rig(true);

        rig.DeliverShortBsr({0, BSR_L13, 0, 0});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Initial UL grant pid0 must be scheduled");
        const uint8_t pid0 = dci0->m_harqProcess;

        // First NACK -> RV = 1 retx.
        rig.DeliverUlHarqFeedback(pid0, false, 0);
        auto dciRetx1 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dciRetx1, nullptr, "First HARQ retx (RV = 1) must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(dciRetx1->m_rv, 1, "First retx must have RV = 1");

        // Second NACK -> RV = 2 retx.
        rig.DeliverUlHarqFeedback(pid0, false, 1);
        auto dciRetx2 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dciRetx2, nullptr, "Second HARQ retx (RV = 2) must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(dciRetx2->m_ndi, 0, "Second retx must have NDI = 0");
        NS_TEST_ASSERT_MSG_EQ(dciRetx2->m_rv, 2, "Second retx must have RV = 2");

        // While RV = 2 retx is in flight, SRB1 (LCG 0) reports 102 B.
        rig.DeliverShortBsr({BSR_L8, 0, 0, 0});
        auto dciSrb = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dciSrb,
            nullptr,
            "In-flight RV = 2 HARQ retransmission must NOT wipe pending SRB1 buffer on LCG 0");
        if (dciSrb)
        {
            NS_TEST_EXPECT_MSG_EQ(dciSrb->m_ndi, 1, "SRB1 grant must be new TX (NDI = 1)");
            NS_TEST_EXPECT_MSG_NE(dciSrb->m_harqProcess,
                                  pid0,
                                  "SRB1 grant must not collide with retx pid0");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(dciSrb->m_tbSize,
                                        BSR_L8_BYTES,
                                        "SRB1 grant must cover full 102 B signaling buffer");
        }
    }

    /**
     * Sub-bug 3c (3GPP TS 38.321 Sec. 5.4.2.1, Sec. 5.4.5): when one HARQ process (pid0) is
     * in flight as a retransmission (NDI = 0, RV = 1) and another HARQ process (pid1) is in
     * flight as an initial new-data transmission (NDI = 1, RV = 0), only pid1 is subtracted.
     */
    void RunMixedRetxAndNewInflightGrantCheck()
    {
        InflightBsrGnbMacRig rig(true);

        // Slot 1: initial TX pid0 (~535+ B).
        rig.DeliverShortBsr({0, BSR_L13, 0, 0});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Slot 1 grant pid0 must be scheduled");
        const uint8_t pid0 = dci0->m_harqProcess;
        const uint32_t tbs0 = dci0->m_tbSize;

        // Slot 2: while pid0 is still initial-TX in flight, report 1038 B so pid1 is scheduled.
        rig.DeliverShortBsr({0, BSR_L15, 0, 0});
        auto dci1 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci1, nullptr, "Slot 2 grant pid1 must be scheduled");
        const uint8_t pid1 = dci1->m_harqProcess;
        const uint32_t tbs1 = dci1->m_tbSize;
        NS_TEST_ASSERT_MSG_NE(pid1, pid0, "pid1 must be distinct from pid0");
        NS_TEST_ASSERT_MSG_LT(tbs1, BSR_L14_BYTES, "Precondition: tbs1 < 745 B");
        NS_TEST_ASSERT_MSG_GT(tbs0 + tbs1, BSR_L14_BYTES, "Precondition: tbs0 + tbs1 > 745 B");

        // Slot 3: NACK pid0 -> pid0 becomes an in-flight RETX (NDI = 0, RV = 1) while pid1 stays
        // an in-flight initial TX (NDI = 1, RV = 0).
        rig.DeliverUlHarqFeedback(pid0, false, 0);
        auto dciRetx = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dciRetx, nullptr, "Slot 3 must schedule pid0 retx");
        NS_TEST_ASSERT_MSG_EQ(dciRetx->m_harqProcess, pid0, "Slot 3 retx must be pid0");
        NS_TEST_ASSERT_MSG_EQ(dciRetx->m_ndi, 0, "Slot 3 retx must have NDI = 0");

        // Slot 4: BSR reports 745 B. Retx pid0 must contribute 0; initial-TX pid1 subtracts tbs1.
        rig.DeliverShortBsr({0, BSR_L14, 0, 0});
        auto dci2 = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dci2,
            nullptr,
            "Mixed retx pid0 + initial-TX pid1 must subtract only pid1, leaving 745 B - tbs1 > 0");
        if (dci2)
        {
            NS_TEST_EXPECT_MSG_EQ(dci2->m_ndi, 1, "Slot 4 grant must be new TX (NDI = 1)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dci2->m_tbSize,
                BSR_L14_BYTES - tbs1,
                "Slot 4 grant must cover 745 B - tbs1 (retx pid0 excluded)");
            NS_TEST_EXPECT_MSG_LT(dci2->m_tbSize,
                                  BSR_L14_BYTES,
                                  "Initial-TX pid1 must still be subtracted from 745 B");
        }
    }

    /**
     * Positive anti-double-granting guard: EnableNtnInflightBsrAccounting = true must still
     * subtract genuinely in-flight unACKed initial-TX grants (NDI = 1, RV = 0) from stale BSRs,
     * while EnableNtnInflightBsrAccounting = false must not subtract them.
     */
    void RunTrueInflightAntiDoubleGrantCheck()
    {
        // Case 4a: EnableNtnInflightBsrAccounting = true, stale BSR <= inflight initial-TX TBS.
        {
            InflightBsrGnbMacRig rig(true);
            rig.DeliverShortBsr({0, BSR_L13, 0, 0});
            auto dci0 = rig.StepUlSlot();
            NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Slot 1 grant must be scheduled");
            NS_TEST_ASSERT_MSG_GT(dci0->m_tbSize, BSR_L12_BYTES, "Precondition: tbs0 > 384 B");

            // Stale BSR arrives while pid0 (NDI = 1, RV = 0) is still genuinely in flight.
            rig.DeliverShortBsr({0, BSR_L12, 0, 0});
            auto dci1 = rig.StepUlSlot();
            NS_TEST_EXPECT_MSG_EQ(
                dci1,
                nullptr,
                "EnableNtnInflightBsrAccounting = true must suppress double-grant when a genuinely "
                "in-flight initial-TX grant already covers the stale BSR");
        }

        // Case 4b: EnableNtnInflightBsrAccounting = false baseline must NOT subtract inflight TBS.
        {
            InflightBsrGnbMacRig rig(false);
            rig.DeliverShortBsr({0, BSR_L13, 0, 0});
            auto dci0 = rig.StepUlSlot();
            NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Slot 1 grant must be scheduled");

            rig.DeliverShortBsr({0, BSR_L12, 0, 0});
            auto dci1 = rig.StepUlSlot();
            NS_TEST_EXPECT_MSG_NE(
                dci1,
                nullptr,
                "EnableNtnInflightBsrAccounting = false must schedule full reported 384 B");
            if (dci1)
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(dci1->m_tbSize,
                                            BSR_L12_BYTES,
                                            "Disabled accounting must grant >= 384 B");
            }
        }

        // Case 4c: EnableNtnInflightBsrAccounting = true, partial subtraction when BSR > tbs0.
        {
            InflightBsrGnbMacRig rig(true);
            rig.DeliverShortBsr({0, BSR_L12, 0, 0});
            auto dci0 = rig.StepUlSlot();
            NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Slot 1 grant must be scheduled");
            const uint32_t tbs0 = dci0->m_tbSize;
            NS_TEST_ASSERT_MSG_LT(tbs0, BSR_L15_BYTES, "Precondition: tbs0 < 1038 B");

            rig.DeliverShortBsr({0, BSR_L15, 0, 0});
            auto dci1 = rig.StepUlSlot();
            NS_TEST_EXPECT_MSG_NE(dci1,
                                  nullptr,
                                  "Partial inflight subtraction must schedule remaining delta");
            if (dci1)
            {
                NS_TEST_EXPECT_MSG_EQ(dci1->m_ndi, 1, "Delta grant must have NDI = 1");
                NS_TEST_EXPECT_MSG_NE(dci1->m_harqProcess,
                                      dci0->m_harqProcess,
                                      "Delta grant must use a new HARQ process");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(dci1->m_tbSize,
                                            BSR_L15_BYTES - tbs0,
                                            "Delta grant must cover 1038 B - tbs0");
                NS_TEST_EXPECT_MSG_LT(dci1->m_tbSize,
                                      BSR_L15_BYTES,
                                      "Delta grant must be reduced by genuinely inflight tbs0");
            }
        }
    }

    /**
     * Combined interaction check: a HARQ retransmission TB decodes OK and delivers a multi-LCG
     * (SRB1 + DRB1) SHORT_BSR in the same TTI. Neither the self-TB nor the retx may be
     * subtracted from either LCG.
     */
    void RunSameTtiRetxAckAndSelfBsrCheck()
    {
        InflightBsrGnbMacRig rig(true);

        rig.DeliverShortBsr({0, BSR_L13, 0, 0});
        auto dci0 = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dci0, nullptr, "Initial UL grant pid0 must be scheduled");
        const uint8_t pid0 = dci0->m_harqProcess;

        rig.DeliverUlHarqFeedback(pid0, false, 0);
        auto dciRetx = rig.StepUlSlot();
        NS_TEST_ASSERT_MSG_NE(dciRetx, nullptr, "HARQ retx pid0 must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(dciRetx->m_ndi, 0, "Retx must have NDI = 0");

        // Retx TB decodes OK and delivers SHORT_BSR carrying both SRB1 (102 B) and DRB1 (276 B).
        rig.DeliverUlHarqFeedback(pid0, true, 1);
        rig.DeliverShortBsr({BSR_L8, BSR_L11, 0, 0});
        auto dciNew = rig.StepUlSlot();

        NS_TEST_EXPECT_MSG_NE(
            dciNew,
            nullptr,
            "Same-TTI retx ACK + self-TB multi-LCG BSR must preserve full SRB1 + DRB1 buffer");
        if (dciNew)
        {
            NS_TEST_EXPECT_MSG_EQ(dciNew->m_ndi, 1, "Follow-up grant must have NDI = 1");
            NS_TEST_EXPECT_MSG_EQ(dciNew->m_rv, 0, "Follow-up grant must have RV = 0");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(dciNew->m_tbSize,
                                        BSR_L8_BYTES + BSR_L11_BYTES,
                                        "Follow-up grant must cover full 102 + 276 = 378 B");
        }
    }

    void DoRun() override
    {
        RunSelfTbSubtractionDrbCheck();
        RunSelfTbSubtractionSrbReverseOrderCheck();
        RunSelfTbWithOtherInflightGrantCheck();
        RunFourLcgPerLcgSubtractionCheck();
        RunSrbAndDrbMultiLcgSubtractionCheck();
        RunHarqRetxDoubleSubtractionDrbCheck();
        RunHarqRetxMultiAttemptDoubleSubtractionSrbCheck();
        RunMixedRetxAndNewInflightGrantCheck();
        RunTrueInflightAntiDoubleGrantCheck();
        RunSameTtiRetxAckAndSelfBsrCheck();
    }
};

/**
 * @ingroup tests
 * @brief NrChunkProcessor subclass that records every evaluated SINR chunk
 *        before forwarding to the base time-averaging accumulator.
 */
class RecordingSinrChunkProcessor : public NrChunkProcessor
{
  public:
    /**
     * Single evaluated SINR chunk snapshot.
     */
    struct ChunkRecord
    {
        Time time;                 ///< Simulation time when EvaluateChunk was invoked
        Ptr<SpectrumValue> sinr;   ///< Copy of per-RB linear SINR evaluated for this chunk
        Time duration;             ///< Duration of this chunk
    };

    /**
     * Record a single evaluated SINR chunk and forward to NrChunkProcessor.
     *
     * @param sinr Per-RB linear SINR for the chunk.
     * @param duration Duration of the chunk.
     */
    void EvaluateChunk(const SpectrumValue& sinr, Time duration) override
    {
        m_chunks.push_back(ChunkRecord{Simulator::Now(), sinr.Copy(), duration});
        NrChunkProcessor::EvaluateChunk(sinr, duration);
    }

    /**
     * Get all recorded chunk evaluations.
     *
     * @return Const reference to recorded chunks.
     */
    const std::vector<ChunkRecord>& GetChunks() const
    {
        return m_chunks;
    }

  private:
    std::vector<ChunkRecord> m_chunks; ///< Recorded per-chunk SINR snapshots
};

/**
 * @ingroup tests
 * @brief RAII test rig driving a gNB UL NrSpectrumPhy directly through StartRx
 *        for deterministic TA-tolerance deferral and multi-UE MIMO SINR testing
 *        (3GPP TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2).
 */
struct GnbUlTaDeferralRig
{
    static constexpr uint16_t CELL_ID = 1;       ///< Serving gNB cell ID
    static constexpr uint8_t LCID = 3;           ///< Radio bearer LCID
    static constexpr uint32_t NUM_RBS = 10;      ///< Number of resource blocks
    static constexpr uint32_t TB_SIZE = 50;      ///< Transport block size in bytes
    static constexpr uint8_t MCS = 5;            ///< Conservative QPSK MCS for clean decoding
    static constexpr double NOISE_PSD = 1.0;     ///< Unit noise PSD for exact analytical SINR
    static constexpr double HIGH_SNR_PSD = 100.0; ///< +20 dB linear SNR when NOISE_PSD == 1.0

    /**
     * Timestamped averaged SISO SINR report emitted on NrChunkProcessor::End.
     */
    struct SinrReport
    {
        Time time;               ///< Simulation time when End() fired
        Ptr<SpectrumValue> sinr; ///< Time-averaged per-RB SINR
    };

    /**
     * Timestamped MIMO SINR chunk batch emitted on NrMimoChunkProcessor::End.
     */
    struct MimoReport
    {
        Time time;                         ///< Simulation time when End() fired
        std::vector<MimoSinrChunk> chunks; ///< MIMO SINR chunks delivered at End()
    };

    /**
     * Timestamped SRS SINR callback invocation from NrSpectrumPhy.
     */
    struct SrsSinrReport
    {
        Time time;       ///< Simulation time when callback fired
        uint16_t cellId; ///< Serving cell ID
        uint16_t rnti;   ///< Expected SRS RNTI
        double avgSinr;  ///< Band-averaged linear SRS SINR
    };

    /**
     * Timestamped UL HARQ feedback entry.
     */
    struct UlHarqRecord
    {
        Time time;       ///< Simulation time when UL HARQ feedback fired
        UlHarqInfo info; ///< UL HARQ info reported by NrSpectrumPhy
    };

    uint8_t numerology{2};                             ///< NR numerology mu
    Ptr<const SpectrumModel> spectrumModel;            ///< UL spectrum model
    Ptr<ConstantPositionMobilityModel> gnbMob;         ///< Stationary gNB mobility
    Ptr<ConstantPositionMobilityModel> ueMob;          ///< Stationary UE mobility
    Ptr<MultiModelSpectrumChannel> channel;            ///< Spectrum channel attached to gNB
    Ptr<NrGnbPhy> gnbStubPhy;                          ///< Minimal gNB NrPhy (cellId, bwpId, mu)
    Ptr<NrSpectrumPhy> gnbRxPhy;                       ///< gNB UL receiver NrSpectrumPhy
    Ptr<NrSpectrumPhy> ueTxStubPhy;                    ///< Minimal UE TX NrSpectrumPhy handle
    Ptr<RecordingSinrChunkProcessor> dataSinrProc;     ///< Data SISO SINR chunk processor
    Ptr<RecordingSinrChunkProcessor> srsSinrProc;      ///< SRS SISO SINR chunk processor
    Ptr<NrMimoChunkProcessor> dataMimoProc;            ///< Optional Data MIMO chunk processor

    std::vector<SinrReport> dataSinrReports;           ///< Averaged data SISO SINR reports
    std::vector<SinrReport> srsSinrSpectrumReports;    ///< Averaged SRS SISO SINR spectra
    std::vector<MimoReport> mimoSinrReports;           ///< Data MIMO SINR chunk batches
    std::vector<SrsSinrReport> srsSinrReports;         ///< SRS SINR report callback records
    std::vector<UlHarqRecord> ulHarqRecords;           ///< UL HARQ feedback records
    std::map<uint16_t, uint32_t> decodedByRnti;        ///< Decoded UL packet count per RNTI
    uint32_t deliveredPackets{0};                      ///< Total decoded UL data packets
    uint32_t rxCtrlCount{0};                           ///< Total non-SRS UL CTRL messages received
    uint32_t rxSrsCtrlCount{0};                        ///< Total SRS UL CTRL messages received
    std::function<void()> onNonSrsCtrlRx;              ///< Optional hook invoked on EndRxCtrl

    /**
     * Construct a gNB UL NrSpectrumPhy test rig with configurable numerology,
     * TA residual tolerance, and optional MIMO chunk processor.
     *
     * @param mu NR numerology (e.g., 0 or 2).
     * @param maxTaTol MaxTaResidualTolerance attribute value on gnbRxPhy.
     * @param enableMimo Whether to attach an NrMimoChunkProcessor to DATA interference.
     */
    GnbUlTaDeferralRig(uint8_t mu, Time maxTaTol, bool enableMimo)
        : numerology(mu)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        const double scsHz = 15000.0 * static_cast<double>(1U << mu);
        const double centerFreqHz = (mu >= 2) ? 30.0e9 : 1.995e9;
        spectrumModel = NrSpectrumValueHelper::GetSpectrumModel(NUM_RBS, centerFreqHz, scsHz);

        gnbMob = CreateObject<ConstantPositionMobilityModel>();
        gnbMob->SetPosition(Vector(0.0, 0.0, 600000.0));
        ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(0.0, 0.0, 0.0));

        channel = CreateObject<MultiModelSpectrumChannel>();

        gnbStubPhy = CreateObject<NrGnbPhy>();
        gnbStubPhy->DoSetCellId(CELL_ID);
        gnbStubPhy->SetBwpId(0);
        gnbStubPhy->SetAttribute("Numerology", UintegerValue(mu));

        ueTxStubPhy = CreateObject<NrSpectrumPhy>();
        ueTxStubPhy->SetIsGnb(false);
        ueTxStubPhy->SetMobility(ueMob);
        ueTxStubPhy->SetAntenna(CreateObject<UniformPlanarArray>());

        gnbRxPhy = CreateObject<NrSpectrumPhy>();
        gnbRxPhy->SetIsGnb(true);
        gnbRxPhy->InstallPhy(gnbStubPhy);
        // SetDevice after SetIsGnb(true) initializes m_interferenceSrs at the gNB.
        gnbRxPhy->SetDevice(nullptr);
        gnbRxPhy->SetMobility(gnbMob);
        gnbRxPhy->SetChannel(channel);
        gnbRxPhy->SetAntenna(CreateObject<UniformPlanarArray>());
        gnbRxPhy->SetAttribute("MaxTaResidualTolerance", TimeValue(maxTaTol));
        gnbRxPhy->SetDataErrorModelEnabled(true);
        gnbRxPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
        gnbRxPhy->AssignStreams(1);

        Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(spectrumModel);
        *noisePsd = NOISE_PSD;
        gnbRxPhy->SetNoisePowerSpectralDensity(noisePsd);

        dataSinrProc = Create<RecordingSinrChunkProcessor>();
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, gnbRxPhy));
        dataSinrProc->AddCallback(MakeBoundCallback(
            +[](GnbUlTaDeferralRig* rig, const SpectrumValue& sinr) {
                rig->dataSinrReports.push_back(SinrReport{Simulator::Now(), sinr.Copy()});
            },
            this));
        gnbRxPhy->AddDataSinrChunkProcessor(dataSinrProc);

        if (enableMimo)
        {
            dataMimoProc = Create<NrMimoChunkProcessor>();
            dataMimoProc->AddCallback(
                MakeCallback(&NrSpectrumPhy::UpdateMimoSinrPerceived, gnbRxPhy));
            dataMimoProc->AddCallback(MakeBoundCallback(
                +[](GnbUlTaDeferralRig* rig, const std::vector<MimoSinrChunk>& chunks) {
                    rig->mimoSinrReports.push_back(MimoReport{Simulator::Now(), chunks});
                },
                this));
            gnbRxPhy->AddDataMimoChunkProcessor(dataMimoProc);
        }

        srsSinrProc = Create<RecordingSinrChunkProcessor>();
        srsSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSrsSinrPerceived, gnbRxPhy));
        srsSinrProc->AddCallback(MakeBoundCallback(
            +[](GnbUlTaDeferralRig* rig, const SpectrumValue& sinr) {
                rig->srsSinrSpectrumReports.push_back(SinrReport{Simulator::Now(), sinr.Copy()});
            },
            this));
        gnbRxPhy->AddSrsSinrChunkProcessor(srsSinrProc);

        gnbRxPhy->AddSrsSinrReportCallback(MakeBoundCallback(
            +[](GnbUlTaDeferralRig* rig, uint16_t cellId, uint16_t rnti, double avgSinr) {
                rig->srsSinrReports.push_back(
                    SrsSinrReport{Simulator::Now(), cellId, rnti, avgSinr});
            },
            this));

        gnbRxPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](GnbUlTaDeferralRig* rig, const Ptr<Packet>& pkt) {
                ++rig->deliveredPackets;
                NrRadioBearerTag tag;
                if (pkt && pkt->PeekPacketTag(tag))
                {
                    ++rig->decodedByRnti[tag.GetRnti()];
                }
            },
            this));

        gnbRxPhy->SetPhyRxCtrlEndOkCallback(
            [this](const std::list<Ptr<NrControlMessage>>& msgs, uint32_t) {
                bool sawNonSrs = false;
                for (const auto& msg : msgs)
                {
                    if (msg && msg->GetMessageType() == NrControlMessage::SRS)
                    {
                        ++rxSrsCtrlCount;
                    }
                    else
                    {
                        ++rxCtrlCount;
                        sawNonSrs = true;
                    }
                }
                if (sawNonSrs && onNonSrsCtrlRx)
                {
                    onNonSrsCtrlRx();
                }
            });

        gnbRxPhy->SetPhyUlHarqFeedbackCallback(MakeBoundCallback(
            +[](GnbUlTaDeferralRig* rig, const UlHarqInfo& info) {
                rig->ulHarqRecords.push_back(UlHarqRecord{Simulator::Now(), info});
            },
            this));
    }

    /**
     * RAII destructor: disposes ns-3 objects and destroys the simulator before stack
     * members go out of scope so assertion failures exit cleanly without SIGSEGV.
     */
    ~GnbUlTaDeferralRig()
    {
        onNonSrsCtrlRx = nullptr;
        if (gnbRxPhy)
        {
            gnbRxPhy->Dispose();
            gnbRxPhy = nullptr;
        }
        if (ueTxStubPhy)
        {
            ueTxStubPhy->Dispose();
            ueTxStubPhy = nullptr;
        }
        if (gnbStubPhy)
        {
            gnbStubPhy->Dispose();
            gnbStubPhy = nullptr;
        }
        dataSinrProc = nullptr;
        srsSinrProc = nullptr;
        dataMimoProc = nullptr;
        channel = nullptr;
        gnbMob = nullptr;
        ueMob = nullptr;
        Simulator::Destroy();
    }

    GnbUlTaDeferralRig(const GnbUlTaDeferralRig&) = delete;
    GnbUlTaDeferralRig& operator=(const GnbUlTaDeferralRig&) = delete;

    /**
     * Build a SpectrumValue carrying @p psdVal on the RBs in @p rbs and 0 elsewhere.
     *
     * @param rbs Active RB indices.
     * @param psdVal Power spectral density value on each active RB.
     * @return Allocated SpectrumValue.
     */
    Ptr<SpectrumValue> MakePsd(const std::vector<int>& rbs, double psdVal) const
    {
        Ptr<SpectrumValue> psd = Create<SpectrumValue>(spectrumModel);
        *psd = 0.0;
        for (int rb : rbs)
        {
            (*psd)[rb] = psdVal;
        }
        return psd;
    }

    /**
     * Build a 1x1xNUM_RBS channel matrix matching @p psd so both Eigen and non-Eigen
     * builds run the full NrInterference MIMO covariance and SINR path.
     *
     * @param psd Received power spectral density across RBs.
     * @return Allocated Complex3DVector channel matrix.
     */
    Ptr<MatrixBasedChannelModel::Complex3DVector> MakeChannelMatrix(
        const Ptr<const SpectrumValue>& psd) const
    {
        auto chanMat = Create<MatrixBasedChannelModel::Complex3DVector>(1, 1, NUM_RBS);
        for (uint32_t rb = 0; rb < NUM_RBS; ++rb)
        {
            const double val = psd->ValuesAt(rb);
            if (val > 0.0)
            {
                chanMat->Elem(0, 0, rb) = std::complex<double>(std::sqrt(val), 0.0);
            }
        }
        return chanMat;
    }

    /**
     * Build a vector of all RB indices {0 .. NUM_RBS - 1}.
     *
     * @return Vector of all RB indices.
     */
    static std::vector<int> AllRbs()
    {
        std::vector<int> rbs;
        rbs.reserve(NUM_RBS);
        for (uint32_t rb = 0; rb < NUM_RBS; ++rb)
        {
            rbs.push_back(static_cast<int>(rb));
        }
        return rbs;
    }

    /**
     * Arm an expected UL transport block on gnbRxPhy.
     *
     * @param rnti UE RNTI.
     * @param rbs Assigned RB bitmap.
     * @param harqId HARQ process ID.
     * @param symStart Starting OFDM symbol index.
     * @param numSym Number of OFDM symbols.
     * @param slotIdx Monotonic slot index for SfnSf tagging.
     */
    void ArmUlExpectedTb(uint16_t rnti,
                         const std::vector<int>& rbs,
                         uint8_t harqId,
                         uint8_t symStart,
                         uint8_t numSym,
                         uint32_t slotIdx)
    {
        ExpectedTb tb(1,
                      TB_SIZE,
                      MCS,
                      1,
                      rnti,
                      rbs,
                      harqId,
                      0,
                      false,
                      symStart,
                      numSym,
                      SfnSf(slotIdx / 10, static_cast<uint8_t>(slotIdx % 10), 0, numerology),
                      false);
        gnbRxPhy->AddExpectedTb(tb);
    }

    /**
     * Schedule an expected UL transport block arming event at @p armTime.
     *
     * @param armTime Simulation time at which gNB PHY arms the expected TB.
     * @param rnti UE RNTI.
     * @param rbs Assigned RB bitmap.
     * @param harqId HARQ process ID.
     * @param symStart Starting OFDM symbol index.
     * @param numSym Number of OFDM symbols.
     * @param slotIdx Monotonic slot index for SfnSf tagging.
     */
    void ScheduleArmUlExpectedTb(Time armTime,
                                 uint16_t rnti,
                                 const std::vector<int>& rbs,
                                 uint8_t harqId,
                                 uint8_t symStart,
                                 uint8_t numSym,
                                 uint32_t slotIdx)
    {
        Simulator::Schedule(armTime, [this, rnti, rbs, harqId, symStart, numSym, slotIdx]() {
            ArmUlExpectedTb(rnti, rbs, harqId, symStart, numSym, slotIdx);
        });
    }

    /**
     * Create UL DATA signal parameters for a single UE.
     *
     * @param rnti UE RNTI.
     * @param rbs Active RB indices.
     * @param psdVal Received PSD on active RBs.
     * @param duration Signal duration.
     * @param cellId Cell ID carried by the signal (defaults to serving CELL_ID).
     * @return Allocated NrSpectrumSignalParametersDataFrame.
     */
    Ptr<NrSpectrumSignalParametersDataFrame> MakeUlDataParams(uint16_t rnti,
                                                              const std::vector<int>& rbs,
                                                              double psdVal,
                                                              Time duration,
                                                              uint16_t cellId = CELL_ID) const
    {
        auto params = Create<NrSpectrumSignalParametersDataFrame>();
        params->duration = duration;
        params->txPhy = ueTxStubPhy;
        params->psd = MakePsd(rbs, psdVal);
        params->spectrumChannelMatrix = MakeChannelMatrix(params->psd);
        params->cellId = cellId;
        params->rnti = rnti;
        params->subcarrierSpacingHz = 15000.0 * static_cast<double>(1U << numerology);

        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        Ptr<Packet> pkt = Create<Packet>(TB_SIZE);
        pkt->AddPacketTag(NrRadioBearerTag(rnti, LCID, TB_SIZE));
        pb->AddPacket(pkt);
        params->packetBurst = pb;
        return params;
    }

    /**
     * Create non-SRS UL CTRL (Scheduling Request) signal parameters.
     *
     * @param rnti UE RNTI.
     * @param rbs Active RB indices.
     * @param psdVal Received PSD on active RBs.
     * @param duration Signal duration.
     * @return Allocated NrSpectrumSignalParametersUlCtrlFrame.
     */
    Ptr<NrSpectrumSignalParametersUlCtrlFrame> MakeUlCtrlParams(uint16_t rnti,
                                                                const std::vector<int>& rbs,
                                                                double psdVal,
                                                                Time duration) const
    {
        auto params = Create<NrSpectrumSignalParametersUlCtrlFrame>();
        params->duration = duration;
        params->txPhy = ueTxStubPhy;
        params->psd = MakePsd(rbs, psdVal);
        params->spectrumChannelMatrix = MakeChannelMatrix(params->psd);
        params->cellId = CELL_ID;

        Ptr<NrSRMessage> sr = Create<NrSRMessage>();
        sr->SetRNTI(rnti);
        params->ctrlMsgList.push_back(sr);
        return params;
    }

    /**
     * Create UL SRS signal parameters.
     *
     * @param rbs Active RB indices.
     * @param psdVal Received PSD on active RBs.
     * @param duration Signal duration.
     * @return Allocated NrSpectrumSignalParametersUlCtrlFrame containing only an SRS message.
     */
    Ptr<NrSpectrumSignalParametersUlCtrlFrame> MakeUlSrsParams(const std::vector<int>& rbs,
                                                               double psdVal,
                                                               Time duration) const
    {
        auto params = Create<NrSpectrumSignalParametersUlCtrlFrame>();
        params->duration = duration;
        params->txPhy = ueTxStubPhy;
        params->psd = MakePsd(rbs, psdVal);
        params->spectrumChannelMatrix = MakeChannelMatrix(params->psd);
        params->cellId = CELL_ID;

        Ptr<NrSrsMessage> srs = Create<NrSrsMessage>();
        params->ctrlMsgList.push_back(srs);
        return params;
    }

    /**
     * Schedule an arrival on gnbRxPhy via StartRx.
     *
     * @param arrivalTime Simulation time of signal arrival.
     * @param params Signal parameters to deliver.
     */
    void ScheduleRx(Time arrivalTime, Ptr<SpectrumSignalParameters> params)
    {
        Simulator::Schedule(arrivalTime, &NrSpectrumPhy::StartRx, gnbRxPhy, params);
    }

    /**
     * Count UL HARQ ACK or NACK entries across recorded feedback.
     *
     * @param ok If true count UlHarqInfo::Ok, otherwise count UlHarqInfo::NotOk.
     * @return Number of matching UL HARQ feedback entries.
     */
    uint32_t CountUlHarq(bool ok) const
    {
        uint32_t count = 0;
        for (const auto& rec : ulHarqRecords)
        {
            if ((ok && rec.info.m_receptionStatus == UlHarqInfo::Ok) ||
                (!ok && rec.info.m_receptionStatus == UlHarqInfo::NotOk))
            {
                ++count;
            }
        }
        return count;
    }
};

/**
 * @ingroup tests
 * @brief Verify that NrSpectrumPhy::StartRxData and StartRxSrs TA-tolerance deferral
 *        never overruns NrInterference::DoSubtractSignalMimo and never corrupts SISO
 *        or MIMO SINR with negative post-subtraction tail chunks
 *        (3GPP TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2).
 */
class NrNtnSpectrumPhyTaDeferralSinrTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnSpectrumPhyTaDeferralSinrTestCase()
        : TestCase("Verify StartRxData and StartRxSrs TA-tolerance deferral aligns with "
                   "DoSubtractSignalMimo without SINR corruption (TS 38.211 Sec. 4.3.1, "
                   "TS 38.213 Sec. 4.2)")
    {
    }

  private:
    static constexpr int64_t SYM_NS_MU2 = 17857; ///< OFDM symbol duration at mu = 2 (250 us / 14)

    /**
     * Sub-test 1: Single-UE UL DATA deferred behind 1-symbol UL CTRL at t0 (mu = 2,
     * MaxTaResidualTolerance = 50 us, +20 dB SNR). Verifies EndRxData does not overrun
     * DoSubtractSignalMimo (t0 + D_data), no chunk has negative SINR, SISO and MIMO SINR
     * match exact +20 dB (100.0), and the TB decodes with UL HARQ ACK.
     */
    void RunDataDeferredAfterUlCtrlCheck()
    {
        GnbUlTaDeferralRig rig(2, MicroSeconds(50), true);
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const Time t0 = MilliSeconds(1);
        const Time ctrlDur = NanoSeconds(SYM_NS_MU2);
        const Time dataDur = NanoSeconds(12 * SYM_NS_MU2);

        rig.ScheduleArmUlExpectedTb(t0, 2, allRbs, 0, 1, 12, 1);
        rig.ScheduleRx(t0, rig.MakeUlCtrlParams(1, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, ctrlDur));
        rig.ScheduleRx(t0, rig.MakeUlDataParams(2, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, dataDur));

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.rxCtrlCount, 1u, "Preceding UL CTRL must be received");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets, 1u, "Deferred UL DATA TB must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 1u, "Deferred UL DATA TB must emit HARQ ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(false), 0u, "Deferred UL DATA TB must not NACK");
        NS_TEST_ASSERT_MSG_EQ(rig.ulHarqRecords.size(), 1u, "Expected 1 UL HARQ feedback entry");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            rig.ulHarqRecords[0].time,
            t0 + dataDur,
            "Deferred EndRxData must not overrun DoSubtractSignalMimo at t0 + dataDur");

        NS_TEST_ASSERT_MSG_GT(rig.dataSinrProc->GetChunks().size(),
                              0u,
                              "Expected at least one evaluated data SINR chunk");
        for (const auto& chunk : rig.dataSinrProc->GetChunks())
        {
            for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
            {
                const double v = chunk.sinr->ValuesAt(rb);
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                      true,
                                      "Data SINR chunk at " << chunk.time.As(Time::NS) << " RB "
                                                            << rb << " must be finite and > 0 (got "
                                                            << v << ")");
            }
        }

        NS_TEST_ASSERT_MSG_EQ(rig.dataSinrReports.size(), 1u, "Expected 1 averaged data SINR");
        for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.dataSinrReports[0].sinr->ValuesAt(rb),
                GnbUlTaDeferralRig::HIGH_SNR_PSD,
                1e-2,
                "Deferred UL DATA averaged SISO SINR must equal exact 100.0 on RB " << rb);
        }

        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrReports.size(), 1u, "Expected 1 MIMO SINR batch");
        NS_TEST_ASSERT_MSG_GT(rig.mimoSinrReports[0].chunks.size(),
                              0u,
                              "Expected non-empty MIMO SINR chunks for deferred UL DATA");
        for (const auto& mc : rig.mimoSinrReports[0].chunks)
        {
            NS_TEST_EXPECT_MSG_EQ(mc.rnti, 2u, "MIMO SINR chunk RNTI must match deferred UE");
            for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    mc.mimoSinr(0, rb),
                    GnbUlTaDeferralRig::HIGH_SNR_PSD,
                    1e-2,
                    "Deferred UL DATA MIMO SINR must equal exact 100.0 on RB " << rb);
            }
        }
    }

    /**
     * Sub-test 2: 2-symbol UL DATA at low SNR (1.5 linear) deferred behind 1-symbol UL SRS
     * at t0 (SISO path). Without the fix, the post-subtraction tail chunk evaluates
     * interf = 0 - 1.5 + 1.0 = -0.5 (SINR = -3.0), driving the time-averaged perceived SINR
     * negative (-0.75 instead of +1.5).
     */
    void RunDataDeferredAfterSrsLowSnrCheck()
    {
        GnbUlTaDeferralRig rig(2, MicroSeconds(50), false);
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const Time t0 = MilliSeconds(1);
        const Time srsDur = NanoSeconds(SYM_NS_MU2);
        const Time dataDur = NanoSeconds(2 * SYM_NS_MU2);
        constexpr double LOW_SNR_PSD = 1.5;

        rig.gnbRxPhy->AddExpectedSrsRnti(1);
        rig.ScheduleArmUlExpectedTb(t0, 2, allRbs, 0, 1, 2, 1);
        rig.ScheduleRx(t0, rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, srsDur));
        rig.ScheduleRx(t0, rig.MakeUlDataParams(2, allRbs, LOW_SNR_PSD, dataDur));

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.rxSrsCtrlCount, 1u, "Preceding UL SRS must be received");
        NS_TEST_EXPECT_MSG_EQ(rig.srsSinrReports.size(), 1u, "Preceding UL SRS must report SINR");
        NS_TEST_ASSERT_MSG_EQ(rig.dataSinrReports.size(), 1u, "Deferred UL DATA must report SINR");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            rig.dataSinrReports[0].time,
            t0 + dataDur,
            "Deferred UL DATA EndRx must not overrun DoSubtractSignalMimo");

        for (const auto& chunk : rig.dataSinrProc->GetChunks())
        {
            for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
            {
                const double v = chunk.sinr->ValuesAt(rb);
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                      true,
                                      "Low-SNR deferred DATA chunk on RB "
                                          << rb << " must be finite and > 0 (got " << v << ")");
            }
        }
        for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.dataSinrReports[0].sinr->ValuesAt(rb),
                LOW_SNR_PSD,
                1e-3,
                "Low-SNR deferred UL DATA averaged SINR must equal +1.5, not negative, on RB "
                    << rb);
        }
    }

    /**
     * Sub-test 3: Short 1-symbol UL DATA (17857 ns) deferred behind a longer 2-symbol UL CTRL
     * (35714 ns) at t0, so DoSubtractSignalMimo fires BEFORE the deferred callback runs.
     * Verifies zero negative/NaN/infinite SINR chunks are produced and a follow-up slot
     * decodes cleanly at +20 dB SNR.
     */
    void RunDataExpiredDuringDeferralCheck()
    {
        GnbUlTaDeferralRig rig(2, MicroSeconds(50), true);
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const Time t0 = MilliSeconds(1);
        const Time ctrlDur = NanoSeconds(2 * SYM_NS_MU2);
        const Time shortDataDur = NanoSeconds(SYM_NS_MU2);
        const Time tNext = MilliSeconds(2);
        const Time nextDataDur = NanoSeconds(12 * SYM_NS_MU2);

        rig.ScheduleArmUlExpectedTb(t0, 2, allRbs, 0, 0, 1, 1);
        rig.ScheduleRx(t0, rig.MakeUlCtrlParams(1, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, ctrlDur));
        rig.ScheduleRx(t0,
                       rig.MakeUlDataParams(2, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, shortDataDur));

        Simulator::Schedule(tNext - MicroSeconds(10),
                            [&rig, &allRbs]() { rig.ArmUlExpectedTb(3, allRbs, 1, 1, 12, 2); });
        rig.ScheduleRx(tNext,
                       rig.MakeUlDataParams(3, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, nextDataDur));

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.rxCtrlCount, 1u, "2-symbol UL CTRL must be received");
        for (const auto& chunk : rig.dataSinrProc->GetChunks())
        {
            for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
            {
                const double v = chunk.sinr->ValuesAt(rb);
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v >= 0.0,
                                      true,
                                      "Expired deferred UL DATA must never produce negative/NaN "
                                      "SINR chunk (got "
                                          << v << " at " << chunk.time.As(Time::NS) << ")");
            }
        }
        for (const auto& rep : rig.dataSinrReports)
        {
            for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
            {
                const double v = rep.sinr->ValuesAt(rb);
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                      true,
                                      "Every reported UL DATA SINR must be finite and > 0 (got "
                                          << v << ")");
            }
        }

        NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[3],
                              1u,
                              "Follow-up UL DATA burst must decode cleanly after expired deferral");
        NS_TEST_ASSERT_MSG_GT(rig.dataSinrReports.size(),
                              0u,
                              "Follow-up UL DATA burst must emit a SINR report");
        for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.dataSinrReports.back().sinr->ValuesAt(rb),
                GnbUlTaDeferralRig::HIGH_SNR_PSD,
                1e-2,
                "Follow-up UL DATA SINR must be exact 100.0 on RB " << rb);
        }
    }

    /**
     * Sub-test 4: Chained 2-hop StartRxData deferral (UL CTRL -> back-to-back UL SRS ->
     * deferred UL DATA). Verifies original signal end time is tracked across re-deferral
     * so EndRxData still aligns with DoSubtractSignalMimo at t0 + dataDur.
     */
    void RunDataChainedTwoHopDeferralCheck()
    {
        GnbUlTaDeferralRig rig(2, MicroSeconds(50), true);
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const Time t0 = MilliSeconds(1);
        const Time ctrlDur = NanoSeconds(SYM_NS_MU2);
        const Time srsDur = NanoSeconds(SYM_NS_MU2);
        const Time dataDur = NanoSeconds(12 * SYM_NS_MU2);

        auto srsParams = rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, srsDur);
        bool srsScheduled = false;
        rig.onNonSrsCtrlRx = [&rig, srsParams, &srsScheduled]() {
            if (!srsScheduled)
            {
                srsScheduled = true;
                rig.gnbRxPhy->AddExpectedSrsRnti(2);
                // ScheduleNow fires at t0 + ctrlDur right after EndRxCtrl transitions to IDLE
                // and 1 ns BEFORE the deferred StartRxData wakes at t0 + ctrlDur + 1 ns.
                Simulator::ScheduleNow(&NrSpectrumPhy::StartRx, rig.gnbRxPhy, srsParams);
            }
        };

        rig.ScheduleArmUlExpectedTb(t0, 3, allRbs, 0, 2, 12, 1);
        rig.ScheduleRx(t0, rig.MakeUlCtrlParams(1, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, ctrlDur));
        rig.ScheduleRx(t0, rig.MakeUlDataParams(3, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, dataDur));

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.rxCtrlCount, 1u, "Hop-1 UL CTRL must complete");
        NS_TEST_EXPECT_MSG_EQ(rig.rxSrsCtrlCount, 1u, "Hop-2 UL SRS must complete");
        NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[3],
                              1u,
                              "2-hop deferred UL DATA must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 1u, "2-hop deferred UL DATA must HARQ ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(false), 0u, "2-hop deferred UL DATA must not NACK");
        NS_TEST_ASSERT_MSG_EQ(rig.ulHarqRecords.size(), 1u, "Expected 1 UL HARQ record");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            rig.ulHarqRecords[0].time,
            t0 + dataDur,
            "2-hop deferred EndRxData must not overrun DoSubtractSignalMimo at t0 + dataDur");

        for (const auto& chunk : rig.dataSinrProc->GetChunks())
        {
            for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
            {
                const double v = chunk.sinr->ValuesAt(rb);
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                      true,
                                      "2-hop deferred DATA SINR chunk must be finite and > 0 (got "
                                          << v << ")");
            }
        }
        NS_TEST_ASSERT_MSG_EQ(rig.dataSinrReports.size(), 1u, "Expected 1 averaged data SINR");
        for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.dataSinrReports[0].sinr->ValuesAt(rb),
                GnbUlTaDeferralRig::HIGH_SNR_PSD,
                1e-2,
                "2-hop deferred UL DATA SISO SINR must equal 100.0 on RB " << rb);
        }
    }

    /**
     * Sub-test 5: StartRxSrs TA-tolerance deferral across all three active RX states
     * (RX_UL_SRS, RX_UL_CTRL, RX_DATA), plus the fully-expired equal-duration SRS-behind-SRS
     * edge case where DoSubtractSignalMimo fires before the deferred StartRxSrs wakes.
     */
    void RunSrsDeferredAcrossAllStatesCheck()
    {
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const Time t0 = MilliSeconds(1);
        const Time oneSym = NanoSeconds(SYM_NS_MU2);
        const Time twoSym = NanoSeconds(2 * SYM_NS_MU2);

        // 5a: RX_UL_SRS -> deferred 2-sym StartRxSrs (+20 dB)
        {
            GnbUlTaDeferralRig rig(2, MicroSeconds(50), false);
            rig.gnbRxPhy->AddExpectedSrsRnti(1);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSym));
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSym));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.srsSinrReports.size(),
                                  2u,
                                  "5a (RX_UL_SRS->SRS): both SRS bursts must report SINR");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                rig.srsSinrReports[1].time,
                t0 + twoSym,
                "5a (RX_UL_SRS->SRS): deferred EndRxSrs must not overrun DoSubtractSignalMimo");
            for (const auto& chunk : rig.srsSinrProc->GetChunks())
            {
                for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
                {
                    const double v = chunk.sinr->ValuesAt(rb);
                    NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                          true,
                                          "5a (RX_UL_SRS->SRS): SRS SINR chunk must be finite "
                                          "and > 0 (got "
                                              << v << ")");
                }
            }
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.srsSinrReports[1].avgSinr,
                GnbUlTaDeferralRig::HIGH_SNR_PSD,
                1e-2,
                "5a (RX_UL_SRS->SRS): deferred 2-sym SRS SINR must equal exact 100.0");
        }

        // 5b: RX_UL_CTRL -> deferred 2-sym StartRxSrs (low SNR = 1.5, turns negative on Red)
        {
            GnbUlTaDeferralRig rig(2, MicroSeconds(50), false);
            constexpr double LOW_SNR_PSD = 1.5;
            rig.gnbRxPhy->AddExpectedSrsRnti(2);
            rig.ScheduleRx(
                t0,
                rig.MakeUlCtrlParams(1, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSym));
            rig.ScheduleRx(t0, rig.MakeUlSrsParams(allRbs, LOW_SNR_PSD, twoSym));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.rxCtrlCount,
                                  1u,
                                  "5b (RX_UL_CTRL->SRS): preceding UL CTRL must complete");
            NS_TEST_ASSERT_MSG_EQ(rig.srsSinrReports.size(),
                                  1u,
                                  "5b (RX_UL_CTRL->SRS): deferred SRS must report SINR");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                rig.srsSinrReports[0].time,
                t0 + twoSym,
                "5b (RX_UL_CTRL->SRS): deferred EndRxSrs must not overrun DoSubtractSignalMimo");
            for (const auto& chunk : rig.srsSinrProc->GetChunks())
            {
                for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
                {
                    const double v = chunk.sinr->ValuesAt(rb);
                    NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                          true,
                                          "5b (RX_UL_CTRL->SRS): SRS SINR chunk must be finite "
                                          "and > 0 (got "
                                              << v << ")");
                }
            }
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.srsSinrReports[0].avgSinr,
                LOW_SNR_PSD,
                1e-3,
                "5b (RX_UL_CTRL->SRS): deferred low-SNR SRS SINR must equal +1.5, not negative");
        }

        // 5c: RX_DATA -> deferred 2-sym StartRxSrs (+20 dB)
        {
            GnbUlTaDeferralRig rig(2, MicroSeconds(50), false);
            rig.ScheduleArmUlExpectedTb(t0, 1, allRbs, 0, 0, 1, 1);
            rig.gnbRxPhy->AddExpectedSrsRnti(2);
            rig.ScheduleRx(
                t0,
                rig.MakeUlDataParams(1, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSym));
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSym));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.srsSinrReports.size(),
                                  1u,
                                  "5c (RX_DATA->SRS): deferred SRS must report SINR");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                rig.srsSinrReports[0].time,
                t0 + twoSym,
                "5c (RX_DATA->SRS): deferred EndRxSrs must not overrun DoSubtractSignalMimo");
            for (const auto& chunk : rig.srsSinrProc->GetChunks())
            {
                for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
                {
                    const double v = chunk.sinr->ValuesAt(rb);
                    NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                          true,
                                          "5c (RX_DATA->SRS): SRS SINR chunk must be finite and "
                                          "> 0 (got "
                                              << v << ")");
                }
            }
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.srsSinrReports[0].avgSinr,
                GnbUlTaDeferralRig::HIGH_SNR_PSD,
                1e-2,
                "5c (RX_DATA->SRS): deferred 2-sym SRS SINR must equal exact 100.0");
        }

        // 5d: RX_UL_SRS -> equal-duration 1-sym StartRxSrs (expired before deferred wake)
        {
            GnbUlTaDeferralRig rig(2, MicroSeconds(50), false);
            const Time tNext = MilliSeconds(2);
            rig.gnbRxPhy->AddExpectedSrsRnti(1);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSym));
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSym));
            Simulator::Schedule(tNext - MicroSeconds(10),
                                [&rig]() { rig.gnbRxPhy->AddExpectedSrsRnti(3); });
            rig.ScheduleRx(tNext,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSym));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_GT_OR_EQ(rig.srsSinrReports.size(),
                                        2u,
                                        "5d (expired SRS->SRS): first and follow-up SRS must "
                                        "report SINR");
            for (const auto& chunk : rig.srsSinrProc->GetChunks())
            {
                for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
                {
                    const double v = chunk.sinr->ValuesAt(rb);
                    NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                          true,
                                          "5d (expired SRS->SRS): SRS SINR chunk must never be "
                                          "negative or NaN (got "
                                              << v << ")");
                }
            }
            for (const auto& rep : rig.srsSinrReports)
            {
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(rep.avgSinr) && rep.avgSinr > 0.0,
                                      true,
                                      "5d (expired SRS->SRS): reported SRS SINR must never be "
                                      "negative or NaN (got "
                                          << rep.avgSinr << ")");
            }
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.srsSinrReports.back().avgSinr,
                GnbUlTaDeferralRig::HIGH_SNR_PSD,
                1e-2,
                "5d (expired SRS->SRS): follow-up SRS SINR must equal exact 100.0");
        }
    }

    void DoRun() override
    {
        RunDataDeferredAfterUlCtrlCheck();
        RunDataDeferredAfterSrsLowSnrCheck();
        RunDataExpiredDuringDeferralCheck();
        RunDataChainedTwoHopDeferralCheck();
        RunSrsDeferredAcrossAllStatesCheck();
    }
};

/**
 * @ingroup tests
 * @brief Verify multi-UE MIMO UL DATA reception under NrSpectrumPhy TA-tolerance
 *        deferral and within-CP arrival skew does not crash
 *        NrInterference::CalcCurrInterfCov ("RX signal already deleted from
 *        m_allSignalsMimo") and preserves per-UE MIMO SINR chunks and TB decoding
 *        (3GPP TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2).
 */
class NrNtnSpectrumPhyTaDeferralMultiUeMimoTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnSpectrumPhyTaDeferralMultiUeMimoTestCase()
        : TestCase("Verify multi-UE MIMO UL DATA under TA-tolerance deferral and CP skew does "
                   "not crash NrInterference or lose MIMO SINR chunks (TS 38.211 Sec. 4.3.1, "
                   "TS 38.213 Sec. 4.2)")
    {
    }

  private:
    static constexpr int64_t SYM_NS_MU2 = 17857; ///< OFDM symbol duration at mu = 2

    /**
     * Sub-test 1: Two OFDMA UEs (disjoint RBs 0..4 and 5..9) with NrMimoChunkProcessor
     * attached are both deferred behind 1-symbol UL CTRL at t0. Without the fix, both
     * signals are subtracted from m_allSignalsMimo at t0 + dataDur before EndRxData fires,
     * triggering NS_ASSERT_MSG("RX signal already deleted from m_allSignalsMimo") in
     * NrInterference::CalcCurrInterfCov.
     */
    void RunMultiUeBothDeferredMimoCheck()
    {
        GnbUlTaDeferralRig rig(2, MicroSeconds(50), true);
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const std::vector<int> ue1Rbs{0, 1, 2, 3, 4};
        const std::vector<int> ue2Rbs{5, 6, 7, 8, 9};
        const Time t0 = MilliSeconds(1);
        const Time ctrlDur = NanoSeconds(SYM_NS_MU2);
        const Time dataDur = NanoSeconds(12 * SYM_NS_MU2);

        rig.ScheduleArmUlExpectedTb(t0, 1, ue1Rbs, 0, 1, 12, 1);
        rig.ScheduleArmUlExpectedTb(t0, 2, ue2Rbs, 0, 1, 12, 1);
        rig.ScheduleRx(t0, rig.MakeUlCtrlParams(10, allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, ctrlDur));
        rig.ScheduleRx(t0, rig.MakeUlDataParams(1, ue1Rbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, dataDur));
        rig.ScheduleRx(t0, rig.MakeUlDataParams(2, ue2Rbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, dataDur));

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.rxCtrlCount, 1u, "Preceding UL CTRL must complete");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets, 2u, "Both deferred UEs must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1], 1u, "UE 1 TB must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2], 1u, "UE 2 TB must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 2u, "Both deferred UEs must HARQ ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(false), 0u, "Neither deferred UE may HARQ NACK");
        for (const auto& rec : rig.ulHarqRecords)
        {
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                rec.time,
                t0 + dataDur,
                "Multi-UE deferred EndRxData must not overrun DoSubtractSignalMimo");
        }

        for (const auto& chunk : rig.dataSinrProc->GetChunks())
        {
            for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
            {
                const double v = chunk.sinr->ValuesAt(rb);
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v > 0.0,
                                      true,
                                      "Multi-UE deferred SISO chunk must be finite and > 0 (got "
                                          << v << ")");
            }
        }

        NS_TEST_ASSERT_MSG_EQ(rig.dataSinrReports.size(), 1u, "Expected 1 SISO SINR report");
        for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rig.dataSinrReports[0].sinr->ValuesAt(rb),
                GnbUlTaDeferralRig::HIGH_SNR_PSD,
                1e-2,
                "Multi-UE deferred SISO SINR must equal 100.0 on RB " << rb);
        }

        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrReports.size(), 1u, "Expected 1 MIMO SINR batch");
        bool sawUe1 = false;
        bool sawUe2 = false;
        for (const auto& mc : rig.mimoSinrReports[0].chunks)
        {
            if (mc.rnti == 1)
            {
                sawUe1 = true;
                for (int rb : ue1Rbs)
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(mc.mimoSinr(0, rb),
                                              GnbUlTaDeferralRig::HIGH_SNR_PSD,
                                              1e-2,
                                              "UE 1 MIMO SINR must equal 100.0 on RB " << rb);
                }
            }
            else if (mc.rnti == 2)
            {
                sawUe2 = true;
                for (int rb : ue2Rbs)
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(mc.mimoSinr(0, rb),
                                              GnbUlTaDeferralRig::HIGH_SNR_PSD,
                                              1e-2,
                                              "UE 2 MIMO SINR must equal 100.0 on RB " << rb);
                }
            }
        }
        NS_TEST_EXPECT_MSG_EQ(sawUe1, true, "MIMO SINR chunks must include deferred UE 1");
        NS_TEST_EXPECT_MSG_EQ(sawUe2, true, "MIMO SINR chunks must include deferred UE 2");
    }

    /**
     * Sub-test 2: Mixed multi-UE MIMO where UE 1 is deferred behind 1-symbol UL SRS at t0
     * (DoSubtractSignalMimo at t0 + dataDur) while UE 2 arrives on time at t_def or
     * t_def + 1 us (DoSubtractSignalMimo strictly later than UE 1). Exercises staggered
     * signal subtraction in both arrival orderings at t_def.
     *
     * @param ue2OffsetAfterDeferral Delay of UE 2 arrival relative to t_def (0 ns runs UE 2
     *        first at t_def via FIFO scheduling; 1 us runs UE 1 first and tests nominal
     *        duration matching against a TA-skewed simultaneous UE 2).
     */
    void RunMultiUeMixedDeferredAndOnTimeMimoCheck(Time ue2OffsetAfterDeferral)
    {
        GnbUlTaDeferralRig rig(2, MicroSeconds(50), true);
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const std::vector<int> ue1Rbs{0, 1, 2, 3, 4};
        const std::vector<int> ue2Rbs{5, 6, 7, 8, 9};
        const Time t0 = MilliSeconds(1);
        const Time srsDur = NanoSeconds(SYM_NS_MU2);
        const Time dataDur = NanoSeconds(12 * SYM_NS_MU2);
        const Time tDef = t0 + srsDur + NanoSeconds(1);

        rig.gnbRxPhy->AddExpectedSrsRnti(10);
        rig.ScheduleArmUlExpectedTb(t0, 1, ue1Rbs, 0, 1, 12, 1);
        rig.ScheduleArmUlExpectedTb(t0, 2, ue2Rbs, 0, 1, 12, 1);
        rig.ScheduleRx(t0, rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, srsDur));
        rig.ScheduleRx(t0, rig.MakeUlDataParams(1, ue1Rbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, dataDur));
        rig.ScheduleRx(tDef + ue2OffsetAfterDeferral,
                       rig.MakeUlDataParams(2, ue2Rbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, dataDur));

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.rxSrsCtrlCount, 1u, "Preceding UL SRS must complete");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              2u,
                              "Both deferred UE 1 and on-time UE 2 must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1], 1u, "Deferred UE 1 TB must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2], 1u, "On-time UE 2 TB must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 2u, "Both UEs must emit UL HARQ ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(false), 0u, "Neither UE may emit UL HARQ NACK");

        for (const auto& chunk : rig.dataSinrProc->GetChunks())
        {
            for (uint32_t rb = 0; rb < GnbUlTaDeferralRig::NUM_RBS; ++rb)
            {
                const double v = chunk.sinr->ValuesAt(rb);
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(v) && v >= 0.0,
                                      true,
                                      "Mixed deferred/on-time SISO chunk must be finite and >= 0 "
                                      "(got "
                                          << v << ")");
            }
        }

        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrReports.size(), 1u, "Expected 1 MIMO SINR batch");
        bool sawUe1 = false;
        bool sawUe2 = false;
        for (const auto& mc : rig.mimoSinrReports[0].chunks)
        {
            if (mc.rnti == 1)
            {
                sawUe1 = true;
                for (int rb : ue1Rbs)
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(mc.mimoSinr(0, rb),
                                              GnbUlTaDeferralRig::HIGH_SNR_PSD,
                                              1e-2,
                                              "Deferred UE 1 MIMO SINR must equal 100.0 on RB "
                                                  << rb);
                }
            }
            else if (mc.rnti == 2)
            {
                sawUe2 = true;
                for (int rb : ue2Rbs)
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(mc.mimoSinr(0, rb),
                                              GnbUlTaDeferralRig::HIGH_SNR_PSD,
                                              1e-2,
                                              "On-time UE 2 MIMO SINR must equal 100.0 on RB "
                                                  << rb);
                }
            }
        }
        NS_TEST_EXPECT_MSG_EQ(sawUe1, true, "MIMO SINR chunks must include deferred UE 1");
        NS_TEST_EXPECT_MSG_EQ(sawUe2, true, "MIMO SINR chunks must include on-time UE 2");
    }

    /**
     * Sub-test 3: Two simultaneous OFDMA UEs with a 4 us arrival skew inside the mu = 0
     * normal cyclic prefix (4700 ns per TS 38.211 Sec. 4.3.1), plus a 2 us out-of-cell
     * interferer during [t1, t1 + 2 us]. Verifies NrInterference::StartRxMimo does not
     * call cp->Start() when m_receiving is already true and thus preserves UE 1's earlier
     * MIMO SINR chunks across the full 2-symbol reception window.
     */
    void RunMultiUeSkewedWithinCpMimoChunkPreservationCheck()
    {
        GnbUlTaDeferralRig rig(0, NanoSeconds(4700), true);
        const std::vector<int> ue1Rbs{0, 1, 2, 3, 4};
        const std::vector<int> ue2Rbs{5, 6, 7, 8, 9};
        const Time t1 = MilliSeconds(1);
        const Time dataDur = rig.gnbStubPhy->GetSymbolPeriod() * 2 - NanoSeconds(2);
        const Time interfDur = MicroSeconds(2);
        const Time skew = MicroSeconds(4);

        rig.ScheduleArmUlExpectedTb(t1, 1, ue1Rbs, 0, 0, 2, 1);
        rig.ScheduleArmUlExpectedTb(t1, 2, ue2Rbs, 0, 0, 2, 1);

        // UE 1 and a brief 2 us out-of-cell interferer (cellId = 99) arrive at t1;
        // UE 2 arrives 4 us later (inside 4700 ns CP tolerance).
        rig.ScheduleRx(t1, rig.MakeUlDataParams(1, ue1Rbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, dataDur));
        rig.ScheduleRx(
            t1,
            rig.MakeUlDataParams(99, ue1Rbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, interfDur, 99));
        rig.ScheduleRx(
            t1 + skew,
            rig.MakeUlDataParams(2, ue2Rbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, dataDur));

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets, 2u, "Both skewed UEs must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1], 1u, "UE 1 TB must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2], 1u, "UE 2 TB must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 2u, "Both skewed UEs must HARQ ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(false), 0u, "Neither skewed UE may HARQ NACK");

        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrReports.size(), 1u, "Expected 1 MIMO SINR batch");
        Time ue1TotalDur = Seconds(0);
        Time ue2TotalDur = Seconds(0);
        uint32_t ue1Chunks = 0;
        bool sawInterferedUe1Chunk = false;
        const double expectedInterfSinr =
            GnbUlTaDeferralRig::HIGH_SNR_PSD /
            (GnbUlTaDeferralRig::HIGH_SNR_PSD + GnbUlTaDeferralRig::NOISE_PSD);
        for (const auto& mc : rig.mimoSinrReports[0].chunks)
        {
            if (mc.rnti == 1)
            {
                ++ue1Chunks;
                ue1TotalDur += mc.dur;
                if (ue1Chunks == 1 && mc.dur == interfDur)
                {
                    sawInterferedUe1Chunk = true;
                    for (int rb : ue1Rbs)
                    {
                        NS_TEST_EXPECT_MSG_EQ_TOL(
                            mc.mimoSinr(0, rb),
                            expectedInterfSinr,
                            1e-3,
                            "UE 1 initial 2 us MIMO chunk must reflect out-of-cell interference");
                    }
                }
            }
            else if (mc.rnti == 2)
            {
                ue2TotalDur += mc.dur;
                for (int rb : ue2Rbs)
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(mc.mimoSinr(0, rb),
                                              GnbUlTaDeferralRig::HIGH_SNR_PSD,
                                              1e-2,
                                              "UE 2 MIMO SINR must equal 100.0 on RB " << rb);
                }
            }
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ue1Chunks,
            2u,
            "UE 1 must retain earlier MIMO chunks when second TA-skewed UE arrives");
        NS_TEST_EXPECT_MSG_EQ(
            ue1TotalDur,
            dataDur,
            "UE 1 total MIMO chunk duration must cover full 2-symbol reception (StartRxMimo must "
            "not clear earlier MIMO chunks when second TA-skewed UE arrives)");
        NS_TEST_EXPECT_MSG_EQ(
            sawInterferedUe1Chunk,
            true,
            "UE 1 must retain the initial 2 us interfered MIMO chunk before UE 2 arrived");
        NS_TEST_EXPECT_MSG_EQ(ue2TotalDur,
                              dataDur - skew,
                              "UE 2 MIMO chunk duration must cover the full overlap window");
    }

    void DoRun() override
    {
        RunMultiUeBothDeferredMimoCheck();
        RunMultiUeMixedDeferredAndOnTimeMimoCheck(NanoSeconds(0));
        RunMultiUeMixedDeferredAndOnTimeMimoCheck(MicroSeconds(1));
        RunMultiUeSkewedWithinCpMimoChunkPreservationCheck();
    }
};

/**
 * @ingroup tests
 * @brief Bidirectional two-hop transparent NTN propagation delay model (gateway <-> satellite <->
 *        UE) with no dependency on contrib/aerospace. Computes symmetric service + feeder delay
 *        for both DL (sat -> UE) and UL (UE -> sat) queries.
 */
class BidirectionalTwoHopDelayModel : public PropagationDelayModel
{
  public:
    /**
     * Constructor.
     *
     * @param satMob Satellite mobility model.
     * @param gatewayMob Ground gateway mobility model.
     * @param processingDelay Fixed satellite transponder processing delay.
     */
    BidirectionalTwoHopDelayModel(Ptr<const MobilityModel> satMob,
                                  Ptr<const MobilityModel> gatewayMob,
                                  Time processingDelay = MicroSeconds(20))
        : m_satMob(satMob),
          m_gatewayMob(gatewayMob),
          m_processingDelay(processingDelay)
    {
    }

    /**
     * Compute symmetric two-hop propagation delay for DL or UL transmission.
     *
     * @param a Transmitter mobility model.
     * @param b Receiver mobility model.
     * @return Total two-hop propagation delay.
     */
    Time GetDelay(Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
    {
        const double dService = a->GetDistanceFrom(b);
        const double dFeeder =
            (m_satMob && m_gatewayMob) ? m_satMob->GetDistanceFrom(m_gatewayMob) : 0.0;
        return Seconds((dFeeder + dService) / nr_ntn::SPEED_OF_LIGHT_MPS) + m_processingDelay;
    }

  private:
    int64_t DoAssignStreams(int64_t) override
    {
        return 0;
    }

    Ptr<const MobilityModel> m_satMob;     ///< Satellite mobility model
    Ptr<const MobilityModel> m_gatewayMob; ///< Ground gateway mobility model
    Time m_processingDelay;                ///< Fixed transponder processing delay
};

/**
 * @ingroup tests
 * @brief Deterministic step-perturbed propagation delay model used to force a single DL TB's
 *        EndRxData to fire strictly after StartSlot(N + 1) advances m_currentSlot from N to N + 1,
 *        isolating NrUePhy::EnqueueDlHarqFeedback() slot indexing (ExpectedTb::m_sfn vs live
 *        m_currentSlot) per 3GPP TS 38.213 Sec. 9.2.3.
 */
class CrossSlotStepDelayModel : public PropagationDelayModel
{
  public:
    /**
     * Constructor.
     *
     * @param baseDelay Baseline one-way delay before the step.
     * @param dataPerturbStart Simulation time when the temporary positive perturbation starts.
     * @param dataPerturbEnd Simulation time when the temporary positive perturbation ends.
     * @param dataPerturbDelay Perturbed one-way delay during [dataPerturbStart, dataPerturbEnd).
     * @param stepDownTime Simulation time when the permanent step-down begins.
     * @param steppedDelay Reduced one-way delay for t >= stepDownTime.
     */
    CrossSlotStepDelayModel(Time baseDelay,
                            Time dataPerturbStart,
                            Time dataPerturbEnd,
                            Time dataPerturbDelay,
                            Time stepDownTime,
                            Time steppedDelay)
        : m_baseDelay(baseDelay),
          m_dataPerturbStart(dataPerturbStart),
          m_dataPerturbEnd(dataPerturbEnd),
          m_dataPerturbDelay(dataPerturbDelay),
          m_stepDownTime(stepDownTime),
          m_steppedDelay(steppedDelay)
    {
    }

    /**
     * Evaluate deterministic time-dependent one-way delay at Simulator::Now().
     *
     * @param a Transmitter mobility model (unused).
     * @param b Receiver mobility model (unused).
     * @return One-way propagation delay at the current simulation instant.
     */
    Time GetDelay(Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
    {
        (void)a;
        (void)b;
        const Time now = Simulator::Now();
        if (now >= m_dataPerturbStart && now < m_dataPerturbEnd)
        {
            return m_dataPerturbDelay;
        }
        if (now >= m_stepDownTime)
        {
            return m_steppedDelay;
        }
        return m_baseDelay;
    }

  private:
    int64_t DoAssignStreams(int64_t) override
    {
        return 0;
    }

    Time m_baseDelay;        ///< Baseline delay before perturbation/step
    Time m_dataPerturbStart; ///< Start of positive perturbation window for slot N DL DATA
    Time m_dataPerturbEnd;   ///< End of positive perturbation window
    Time m_dataPerturbDelay; ///< Delay applied during slot N DL DATA TX
    Time m_stepDownTime;     ///< Time when delay permanently steps down
    Time m_steppedDelay;     ///< Reduced delay for slot N+1 onward
};

/**
 * @ingroup tests
 * @brief Verify NrUePhy evaluates propagation delay Tp at retarded TX time t_tx = N * T_slot
 *        rather than UE reception time (~t_tx + Tp), preserving SISO DL CQI feedback
 *        (3GPP TS 38.214 Sec. 5.2.2) and exact N + K1 DL HARQ-ACK PUCCH slot scheduling
 *        (3GPP TS 38.213 Sec. 9.2.3) across single-hop approaching LEO (~-147 ns), two-hop
 *        transparent approaching LEO (~-522 ns), receding LEO (+147 ns), multiple numerologies,
 *        and cross-slot-boundary EndRxData events.
 */
class NrNtnUePhyRetardedTpSlotTimingTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnUePhyRetardedTpSlotTimingTestCase()
        : TestCase("Verify NrUePhy retarded TX-time Tp alignment, SISO DL CQI emission, and "
                   "exact N + K1 HARQ-ACK timing across approaching, 2-hop transparent, receding, "
                   "and cross-slot-boundary LEO regimes per TS 38.213 Sec. 9.2.3 and TS 38.214 "
                   "Sec. 5.2.2")
    {
    }

  private:
    /**
     * @brief Minimal NrUePhySapUser recording DL/UL slot start timestamps.
     */
    class SlotRecordingPhySapUser : public NrUePhySapUser
    {
      public:
        void ReceivePhyPdu(Ptr<Packet> p) override
        {
            (void)p;
        }

        void ReceiveControlMessage(Ptr<NrControlMessage> msg) override
        {
            (void)msg;
        }

        void SlotIndication(SfnSf s) override
        {
            m_slotStartTimes[s.Normalize()] = Simulator::Now();
        }

        uint8_t GetNumHarqProcess() const override
        {
            return 32;
        }

        /**
         * Retrieve the map from normalized slot index to StartSlot timestamp.
         *
         * @return Map of normalized SfnSf index -> SlotIndication wall-clock time.
         */
        const std::map<uint64_t, Time>& GetSlotStartTimes() const
        {
            return m_slotStartTimes;
        }

      private:
        std::map<uint64_t, Time> m_slotStartTimes; ///< Recorded StartSlot timestamps
    };

    /**
     * @brief Minimal no-op NrUeCphySapUser for standalone paired UE PHY tests.
     */
    class NullCphySapUser : public NrUeCphySapUser
    {
      public:
        void RecvMasterInformationBlock(uint16_t,
                                        uint32_t,
                                        NrRrcSap::MasterInformationBlock) override
        {
        }

        void RecvSystemInformationBlockType1(uint16_t,
                                             uint32_t,
                                             NrRrcSap::SystemInformationBlockType1) override
        {
        }

        void ReportUeMeasurements(UeMeasurementsParameters) override
        {
        }

        void NotifyOutOfSync() override
        {
        }

        void NotifyInSync() override
        {
        }

        void ResetSyncIndicationCounter() override
        {
        }
    };

    /**
     * @brief Recorded DL HARQ feedback invocation at EndRxData.
     */
    struct HarqCallbackRecord
    {
        Time time;            ///< Simulator::Now() when SendDlHarqFeedback fired
        SfnSf liveUeDlSfn;    ///< dlPhy->GetCurrentSfnSf() at callback invocation
        DlHarqInfo harqInfo;  ///< DlHarqInfo emitted by NrSpectrumPhy
    };

    /**
     * @brief Recorded UL CTRL DL_HARQ transmission on the paired UL BWP PHY.
     */
    struct UlHarqTxRecord
    {
        Time time;             ///< Simulator::Now() at UlCtrl transmission
        SfnSf txSfn;           ///< UL BWP m_currentSlot when transmitted
        uint8_t harqProcessId; ///< HARQ process ID carried by NrDlHarqFeedbackMessage
        DlHarqInfo::HarqStatus status; ///< ACK or NACK status
    };

    /**
     * @brief Recorded UE SISO CQI feedback trace sample.
     */
    struct CqiSample
    {
        Time time;   ///< Timestamp of CqiFeedbackTrace
        uint8_t cqi; ///< Wideband CQI index
        uint8_t mcs; ///< Mapped MCS index
    };

    /**
     * @brief RAII rig pairing a real DL BWP NrUePhy (BWP 0) and UL BWP NrUePhy (BWP 1) inside
     *        an NrUeNetDevice with real MultiModelSpectrumChannel propagation delay, SISO CQI
     *        chunk-processor wiring (matching NrHelper default), and gNB-timed TX NrSpectrumPhy.
     */
    struct RetardedTpPhyRig
    {
        static constexpr uint16_t CELL_ID = 1;      ///< Serving cell ID
        static constexpr uint16_t UE_RNTI = 1;      ///< Connected UE RNTI
        static constexpr uint64_t UE_IMSI = 1;      ///< UE IMSI
        static constexpr uint8_t LCID = 3;          ///< Radio bearer LCID
        static constexpr uint32_t TB_SIZE = 200;    ///< Transport block size in bytes
        static constexpr uint8_t TX_MCS = 10;       ///< Fixed TX MCS index
        static constexpr double SNR_LINEAR = 100.0; ///< +20 dB linear SNR

        SlotRecordingPhySapUser dlPhySapUser; ///< DL BWP PHY SAP user
        SlotRecordingPhySapUser ulPhySapUser; ///< UL BWP PHY SAP user
        NullCphySapUser dlCphySapUser;        ///< DL BWP CPHY SAP user
        NullCphySapUser ulCphySapUser;        ///< UL BWP CPHY SAP user

        uint8_t numerology{0};     ///< Active NR numerology mu
        uint8_t dlCtrlSyms{1};     ///< Number of DL CTRL symbols per slot
        uint32_t deliveredPkts{0}; ///< Count of cleanly decoded DL data packets
        uint32_t dlDataSinrCount{0}; ///< Count of NrUePhy DlDataSinr trace firings
        uint32_t ulTxedDlCqiCount{0}; ///< Count of DL_CQI msgs transmitted on ulPhy
        std::vector<CqiSample> cqiSamples; ///< CqiFeedbackTrace samples from dlPhy
        std::vector<HarqCallbackRecord> harqCallbacks; ///< EndRxData HARQ callback events
        std::vector<UlHarqTxRecord> ulTxedHarqs; ///< DL_HARQ messages transmitted on ulPhy
        std::map<uint32_t, Time> txRetardedTp;   ///< True Tp(t_tx) sampled at gNB TX slot start
        std::map<uint32_t, Time> rxInstantTp;    ///< Instantaneous Tp(t_rx) sampled at UE RX time

        Ptr<Node> txNode;                          ///< Satellite TX node
        Ptr<Node> ueNode;                          ///< Ground UE node
        Ptr<ConstantVelocityMobilityModel> txMob;  ///< Moving satellite mobility
        Ptr<ConstantPositionMobilityModel> rxMob;  ///< Stationary UE mobility
        Ptr<PropagationDelayModel> delayModel;     ///< Propagation delay model
        Ptr<MultiModelSpectrumChannel> dlChan;     ///< DL spectrum channel
        Ptr<MultiModelSpectrumChannel> ulChan;     ///< UL spectrum channel
        Ptr<NrGnbPhy> txStubPhy;                   ///< Minimal TX NrPhy metadata carrier
        Ptr<NrSpectrumPhy> txSpecPhy;              ///< Satellite DL TX NrSpectrumPhy
        Ptr<NrUeNetDevice> ueDev;                  ///< Paired DL/UL UE net device
        Ptr<BandwidthPartUe> bwpDl;                ///< BWP 0 (DL)
        Ptr<BandwidthPartUe> bwpUl;                ///< BWP 1 (UL)
        Ptr<NrUePhy> dlPhy;                        ///< UE DL BWP PHY
        Ptr<NrUePhy> ulPhy;                        ///< UE UL BWP PHY
        Ptr<NrSpectrumPhy> dlSpecPhy;              ///< UE DL SpectrumPhy
        Ptr<NrSpectrumPhy> ulSpecPhy;              ///< UE UL SpectrumPhy
        Ptr<NrNtnTimingAdvance> ntnTa;             ///< Shared UE NTN TA manager

        /**
         * Construct a paired DL/UL UE PHY rig with configurable satellite velocity, range,
         * numerology, CORESET size, and propagation delay model.
         *
         * @param startZM Initial satellite Z altitude in meters.
         * @param radialVelMps Satellite Z velocity in m/s (negative = approaching UE at origin).
         * @param mu NR numerology (0 or 2).
         * @param ctrlSyms Number of DL CTRL symbols per slot (1 or 2).
         * @param customDelay Optional custom propagation delay model (defaults to
         *        ConstantSpeedPropagationDelayModel).
         */
        RetardedTpPhyRig(double startZM,
                         double radialVelMps,
                         uint8_t mu,
                         uint8_t ctrlSyms,
                         Ptr<PropagationDelayModel> customDelay = nullptr)
            : numerology(mu),
              dlCtrlSyms(ctrlSyms)
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            txNode = CreateObject<Node>();
            ueNode = CreateObject<Node>();

            txMob = CreateObject<ConstantVelocityMobilityModel>();
            txMob->SetPosition(Vector(0.0, 0.0, startZM));
            txMob->SetVelocity(Vector(0.0, 0.0, radialVelMps));
            txNode->AggregateObject(txMob);

            rxMob = CreateObject<ConstantPositionMobilityModel>();
            rxMob->SetPosition(Vector(0.0, 0.0, 0.0));
            ueNode->AggregateObject(rxMob);

            delayModel = customDelay
                             ? customDelay
                             : Ptr<PropagationDelayModel>(
                                   CreateObject<ConstantSpeedPropagationDelayModel>());

            dlChan = CreateObject<MultiModelSpectrumChannel>();
            dlChan->SetPropagationDelayModel(delayModel);
            ulChan = CreateObject<MultiModelSpectrumChannel>();
            ulChan->SetPropagationDelayModel(delayModel);

            // Configure UE NetDevice with BWP 0 (DL) -> BWP 1 (UL) outgoing control link.
            ueDev = CreateObject<NrUeNetDevice>();
            ueDev->SetNode(ueNode);
            ueDev->SetImsi(UE_IMSI);
            ueDev->SetAttribute("NrUeRrc", PointerValue(CreateObject<NrUeRrc>()));
            ueDev->SetAttribute("NrEpcUeNas", PointerValue(CreateObject<NrEpcUeNas>()));
            Ptr<BwpManagerUe> bwpMgr = CreateObject<BwpManagerUe>();
            bwpMgr->SetOutputLink(0, 1);
            ueDev->SetAttribute("NrUeComponentCarrierManager", PointerValue(bwpMgr));

            dlSpecPhy = CreateObject<NrSpectrumPhy>();
            ulSpecPhy = CreateObject<NrSpectrumPhy>();
            dlPhy = CreateObject<NrUePhy>();
            ulPhy = CreateObject<NrUePhy>();

            Ptr<NrAmc> amc = CreateObject<NrAmc>();
            amc->SetAttribute("ErrorModelType", TypeIdValue(NrEesmIrT1::GetTypeId()));

            const uint16_t bwIn100Khz = (mu >= 2) ? 200 : 50;
            const double dlFreqHz = (mu >= 2) ? 20.0e9 : 2.185e9;
            const double ulFreqHz = (mu >= 2) ? 30.0e9 : 1.995e9;

            auto configureUePhy = [&](Ptr<NrUePhy> phy,
                                      Ptr<NrSpectrumPhy> specPhy,
                                      Ptr<MultiModelSpectrumChannel> chan,
                                      SlotRecordingPhySapUser* phyUser,
                                      NullCphySapUser* cphyUser,
                                      uint8_t bwpId,
                                      double freqHz,
                                      const std::string& pattern) {
                specPhy->SetIsGnb(false);
                specPhy->InstallPhy(phy);
                specPhy->SetDevice(ueDev);
                specPhy->SetChannel(chan);
                specPhy->SetMobility(rxMob);
                specPhy->SetAntenna(CreateObject<UniformPlanarArray>());
                specPhy->SetRnti(UE_RNTI);
                specPhy->SetDataErrorModelEnabled(true);
                specPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
                specPhy->AssignStreams(1);

                phy->InstallSpectrumPhy(specPhy);
                phy->SetDevice(ueDev);
                phy->SetBwpId(bwpId);
                phy->InstallCentralFrequency(freqHz);
                phy->SetNumerology(mu);
                phy->GetUeCphySapProvider()->SetDlBandwidth(bwIn100Khz);
                phy->SetNumRbPerRbg(1);
                phy->SetTxPower(23.0);
                phy->SetPattern(pattern);
                phy->SetDlCtrlSyms(ctrlSyms);
                phy->SetUlCtrlSyms(1);
                phy->SetDlAmc(amc);
                phy->SetCam(CreateObject<NrAlwaysOnAccessManager>());
                phy->SetPhySapUser(phyUser);
                phy->SetUeCphySapUser(cphyUser);
                phy->RegisterToGnb(CELL_ID);
                phy->GetUeCphySapProvider()->ConfigureUplink(0, static_cast<uint8_t>(bwIn100Khz));
                phy->GetUeCphySapProvider()->SetRnti(UE_RNTI);
            };

            configureUePhy(dlPhy,
                           dlSpecPhy,
                           dlChan,
                           &dlPhySapUser,
                           &dlCphySapUser,
                           0,
                           dlFreqHz,
                           "DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|");
            configureUePhy(ulPhy,
                           ulSpecPhy,
                           ulChan,
                           &ulPhySapUser,
                           &ulCphySapUser,
                           1,
                           ulFreqHz,
                           "UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|");

            ntnTa = CreateObject<NrNtnTimingAdvance>();
            ntnTa->SetUeMobility(rxMob);
            ntnTa->SetSatelliteMobility(txMob);
            ntnTa->SetPropagationDelayModel(delayModel);
            dlPhy->SetNtnTimingAdvance(ntnTa);
            ulPhy->SetNtnTimingAdvance(ntnTa);

            bwpDl = CreateObject<BandwidthPartUe>();
            bwpDl->SetPhy(dlPhy);
            bwpDl->SetMac(CreateObject<NrUeMac>());
            bwpUl = CreateObject<BandwidthPartUe>();
            bwpUl->SetPhy(ulPhy);
            bwpUl->SetMac(CreateObject<NrUeMac>());
            ueDev->SetCcMap({{0, bwpDl}, {1, bwpUl}});

            // Wire SISO data SINR chunk processor (matches NrHelper default CQI_PDSCH_SISO).
            Ptr<const SpectrumModel> dlSm = dlPhy->GetSpectrumModel();
            Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(dlSm);
            *noisePsd = 1.0;
            dlSpecPhy->SetNoisePowerSpectralDensity(noisePsd);

            Ptr<NrChunkProcessor> dataSinrProc = Create<NrChunkProcessor>();
            dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, dlSpecPhy));
            dataSinrProc->AddCallback(MakeCallback(&NrUePhy::GenerateDlCqiReport, dlPhy));
            dlSpecPhy->AddDataSinrChunkProcessor(dataSinrProc);
            dlChan->AddRx(dlSpecPhy);

            dlSpecPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
                +[](RetardedTpPhyRig* rig, const Ptr<Packet>&) { ++rig->deliveredPkts; },
                this));
            dlSpecPhy->SetPhyRxCtrlEndOkCallback(
                [this](const std::list<Ptr<NrControlMessage>>& msgs, uint32_t) {
                    for (const auto& msg : msgs)
                    {
                        dlPhy->PhyCtrlMessagesReceived(msg);
                    }
                });
            dlSpecPhy->SetPhyDlHarqFeedbackCallback(MakeBoundCallback(
                +[](RetardedTpPhyRig* rig, const DlHarqInfo& info) {
                    rig->harqCallbacks.push_back(
                        {Simulator::Now(), rig->dlPhy->GetCurrentSfnSf(), info});
                    rig->dlPhy->EnqueueDlHarqFeedback(info);
                },
                this));

            // Connect observable traces on DL and UL UE PHYs.
            dlPhy->TraceConnectWithoutContext(
                "DlDataSinr",
                MakeBoundCallback(
                    +[](RetardedTpPhyRig* rig, uint16_t, uint16_t, double, uint16_t) {
                        ++rig->dlDataSinrCount;
                    },
                    this));
            dlPhy->TraceConnectWithoutContext(
                "CqiFeedbackTrace",
                MakeBoundCallback(
                    +[](RetardedTpPhyRig* rig, uint16_t, uint8_t cqi, uint8_t mcs, uint8_t) {
                        rig->cqiSamples.push_back({Simulator::Now(), cqi, mcs});
                    },
                    this));
            ulPhy->TraceConnectWithoutContext(
                "UePhyTxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](RetardedTpPhyRig* rig,
                        SfnSf sfnSf,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (!msg)
                        {
                            return;
                        }
                        if (msg->GetMessageType() == NrControlMessage::DL_CQI)
                        {
                            ++rig->ulTxedDlCqiCount;
                        }
                        else if (msg->GetMessageType() == NrControlMessage::DL_HARQ)
                        {
                            auto harqMsg = ConstCast<NrDlHarqFeedbackMessage>(
                                DynamicCast<const NrDlHarqFeedbackMessage>(msg));
                            const DlHarqInfo info = harqMsg->GetDlHarqFeedback();
                            rig->ulTxedHarqs.push_back(
                                {Simulator::Now(), sfnSf, info.m_harqProcessId, info.m_harqStatus});
                        }
                    },
                    this));

            // Configure satellite DL TX NrSpectrumPhy on the same DL spectrum channel.
            txStubPhy = CreateObject<NrGnbPhy>();
            txStubPhy->DoSetCellId(CELL_ID);
            txStubPhy->SetBwpId(0);
            txStubPhy->SetAttribute("Numerology", UintegerValue(mu));

            txSpecPhy = CreateObject<NrSpectrumPhy>();
            txSpecPhy->SetIsGnb(true);
            txSpecPhy->InstallPhy(txStubPhy);
            txSpecPhy->SetMobility(txMob);
            txSpecPhy->SetChannel(dlChan);
            txSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());

            Ptr<SpectrumValue> txPsd = Create<SpectrumValue>(dlSm);
            *txPsd = SNR_LINEAR;
            txSpecPhy->SetTxPowerSpectralDensity(txPsd);

            dlPhy->ScheduleStartEventLoop(ueNode->GetId(), 0, 0, 0);
            ulPhy->ScheduleStartEventLoop(ueNode->GetId(), 0, 0, 0);
        }

        /**
         * RAII destructor: tears down Simulator events and disposes all ns-3 objects before stack
         * SAP mocks go out of scope, guaranteeing clean exits on assertion failure.
         */
        ~RetardedTpPhyRig()
        {
            Simulator::Destroy();
            if (dlSpecPhy)
            {
                dlSpecPhy->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
                dlSpecPhy->SetPhyRxCtrlEndOkCallback(NrSpectrumPhy::NrPhyRxCtrlEndOkCallback());
                dlSpecPhy->SetPhyDlHarqFeedbackCallback(
                    NrSpectrumPhy::NrPhyDlHarqFeedbackCallback());
                dlSpecPhy->SetDevice(nullptr);
                dlSpecPhy->Dispose();
                dlSpecPhy = nullptr;
            }
            if (ulSpecPhy)
            {
                ulSpecPhy->SetDevice(nullptr);
                ulSpecPhy->Dispose();
                ulSpecPhy = nullptr;
            }
            if (txSpecPhy)
            {
                txSpecPhy->Dispose();
                txSpecPhy = nullptr;
            }
            if (txStubPhy)
            {
                txStubPhy->Dispose();
                txStubPhy = nullptr;
            }
            if (dlPhy)
            {
                dlPhy->SetPhySapUser(nullptr);
                dlPhy->SetUeCphySapUser(nullptr);
                dlPhy->SetDevice(nullptr);
                dlPhy->Dispose();
                dlPhy = nullptr;
            }
            if (ulPhy)
            {
                ulPhy->SetPhySapUser(nullptr);
                ulPhy->SetUeCphySapUser(nullptr);
                ulPhy->SetDevice(nullptr);
                ulPhy->Dispose();
                ulPhy = nullptr;
            }
            if (ueDev)
            {
                ueDev->Dispose();
                ueDev = nullptr;
            }
            bwpDl = nullptr;
            bwpUl = nullptr;
            ntnTa = nullptr;
            dlChan = nullptr;
            ulChan = nullptr;
            txMob = nullptr;
            rxMob = nullptr;
            delayModel = nullptr;
            if (ueNode)
            {
                ueNode->Dispose();
                ueNode = nullptr;
            }
            if (txNode)
            {
                txNode->Dispose();
                txNode = nullptr;
            }
        }

        RetardedTpPhyRig(const RetardedTpPhyRig&) = delete;
        RetardedTpPhyRig& operator=(const RetardedTpPhyRig&) = delete;

        /**
         * Schedule a gNB-timed DL CTRL (carrying NrDlDciMessage with K0 = 0, K1 = k1Delay) and
         * DL DATA burst for slot @p slotIdx, matching NrGnbPhy::DlCtrl / NrGnbPhy::DlData timing.
         *
         * @param slotIdx Monotonic gNB slot index N.
         * @param harqId HARQ process ID for the scheduled transport block.
         * @param k1Delay K1 HARQ-ACK slot offset in slots.
         */
        void ScheduleDlSlotTx(uint32_t slotIdx, uint8_t harqId, uint32_t k1Delay)
        {
            const Time slotPeriod = dlPhy->GetSlotPeriod();
            const Time symPeriod = dlPhy->GetSymbolPeriod();
            const Time slotStart = slotPeriod * slotIdx;
            const Time ctrlDur = symPeriod * dlCtrlSyms - NanoSeconds(1);
            const uint8_t dataNumSym = static_cast<uint8_t>(14 - dlCtrlSyms);
            const Time dataStart = slotStart + symPeriod * dlCtrlSyms + NanoSeconds(1);
            const Time dataDur = symPeriod * dataNumSym - NanoSeconds(2);

            auto dci = std::make_shared<DciInfoElementTdma>(UE_RNTI,
                                                            DciInfoElementTdma::DL,
                                                            dlCtrlSyms,
                                                            dataNumSym,
                                                            TX_MCS,
                                                            1,
                                                            nullptr,
                                                            TB_SIZE,
                                                            1,
                                                            0,
                                                            DciInfoElementTdma::DATA,
                                                            0,
                                                            0);
            dci->m_harqProcess = harqId;
            dci->m_rbgBitmask.assign(dlPhy->GetRbNum(), true);

            Ptr<NrDlDciMessage> dciMsg = Create<NrDlDciMessage>(dci);
            dciMsg->SetKDelay(0);
            dciMsg->SetK1Delay(k1Delay);
            dciMsg->SetSourceBwpArfcn(0);

            std::list<Ptr<NrControlMessage>> ctrlMsgs{dciMsg};
            Simulator::Schedule(slotStart,
                                &NrSpectrumPhy::StartTxDlControlFrames,
                                txSpecPhy,
                                ctrlMsgs,
                                ctrlDur);

            Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
            Ptr<Packet> pkt = Create<Packet>(TB_SIZE);
            pkt->AddPacketTag(NrRadioBearerTag(UE_RNTI, LCID, TB_SIZE));
            pb->AddPacket(pkt);

            std::list<Ptr<NrControlMessage>> emptyCtrl;
            Simulator::Schedule(dataStart,
                                &NrSpectrumPhy::StartTxDataFrames,
                                txSpecPhy,
                                pb,
                                emptyCtrl,
                                dci,
                                dataDur);

            // Sample true retarded Tp(t_tx) at gNB TX time and Tp(t_rx) at reception time.
            Simulator::Schedule(slotStart, [this, slotIdx, slotStart]() {
                const Time tpAtTx = delayModel->GetDelay(txMob, rxMob);
                txRetardedTp[slotIdx] = tpAtTx;
                Simulator::Schedule(tpAtTx, [this, slotIdx]() {
                    rxInstantTp[slotIdx] = delayModel->GetDelay(txMob, rxMob);
                });
            });
        }
    };

    /**
     * Compute absolute difference between two ns-3 Time values.
     *
     * @param a First timestamp.
     * @param b Second timestamp.
     * @return Non-negative |a - b|.
     */
    static Time AbsDiff(Time a, Time b)
    {
        return (a >= b) ? (a - b) : (b - a);
    }

    /**
     * Run a 10-slot DL CTRL + DL DATA cadence under approaching or receding LEO motion and assert
     * retarded-time DL slot alignment, 100% SISO DL CQI emission, and 100% exact N + K1 HARQ-ACK
     * PUCCH slot alignment.
     *
     * @param label Regime label for assertion messages.
     * @param startZM Initial satellite Z altitude in meters.
     * @param radialVelMps Radial velocity along Z in m/s (negative = approaching).
     * @param mu NR numerology (0 or 2).
     * @param dlCtrlSyms Number of DL CTRL symbols per slot.
     * @param firstDataSlot First slot index N to transmit DL data (after warmup > Tp).
     * @param k1Delay K1 HARQ-ACK delay in slots.
     * @param minExpectedRetardedDiffNs Minimum expected |Tp(t_tx) - Tp(t_rx)| in ns.
     * @param customDelay Optional propagation delay model (nullptr -> 1-hop speed-of-light).
     */
    void RunDynamicPassCheck(const std::string& label,
                             double startZM,
                             double radialVelMps,
                             uint8_t mu,
                             uint8_t dlCtrlSyms,
                             uint32_t firstDataSlot,
                             uint32_t k1Delay,
                             int64_t minExpectedRetardedDiffNs,
                             Ptr<PropagationDelayModel> customDelay = nullptr)
    {
        constexpr uint32_t NUM_SLOTS = 10;
        RetardedTpPhyRig rig(startZM, radialVelMps, mu, dlCtrlSyms, customDelay);

        std::map<uint8_t, uint32_t> harqIdToDlSlot;
        for (uint32_t i = 0; i < NUM_SLOTS; ++i)
        {
            const uint32_t slotIdx = firstDataSlot + i;
            const uint8_t harqId = static_cast<uint8_t>(i);
            harqIdToDlSlot[harqId] = slotIdx;
            rig.ScheduleDlSlotTx(slotIdx, harqId, k1Delay);
        }

        const Time slotPeriod = rig.dlPhy->GetSlotPeriod();
        const Time simStop =
            slotPeriod * (firstDataSlot + NUM_SLOTS + k1Delay + 15) + MilliSeconds(20);
        Simulator::Stop(simStop);
        Simulator::Run();

        // 1. Confirm test geometry produced the intended Tp(t_tx) vs Tp(t_rx) discrepancy.
        NS_TEST_ASSERT_MSG_EQ(rig.txRetardedTp.count(firstDataSlot),
                              1u,
                              label << ": missing TX-time Tp probe");
        NS_TEST_ASSERT_MSG_EQ(rig.rxInstantTp.count(firstDataSlot),
                              1u,
                              label << ": missing RX-time Tp probe");
        const Time tpAtTx = rig.txRetardedTp.at(firstDataSlot);
        const Time tpAtRx = rig.rxInstantTp.at(firstDataSlot);
        const int64_t diffNs = (tpAtTx - tpAtRx).GetNanoSeconds();
        if (radialVelMps < 0.0)
        {
            NS_TEST_ASSERT_MSG_GT_OR_EQ(
                diffNs,
                minExpectedRetardedDiffNs,
                label << ": approaching geometry must have Tp(t_tx) - Tp(t_rx) >= "
                      << minExpectedRetardedDiffNs << " ns");
        }
        else if (radialVelMps > 0.0)
        {
            NS_TEST_ASSERT_MSG_LT_OR_EQ(
                diffNs,
                -minExpectedRetardedDiffNs,
                label << ": receding geometry must have Tp(t_tx) - Tp(t_rx) <= -"
                      << minExpectedRetardedDiffNs << " ns");
        }

        // 2. Verify UE DL StartSlot(firstDataSlot) aligns to retarded TX-time Tp(t_tx), NOT
        //    reception-time Tp(t_rx).
        const auto& dlStarts = rig.dlPhySapUser.GetSlotStartTimes();
        NS_TEST_ASSERT_MSG_EQ(dlStarts.count(firstDataSlot),
                              1u,
                              label << ": UE DL PHY must execute firstDataSlot");
        const Time expectedFirstSlotStart = slotPeriod * firstDataSlot + tpAtTx;
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            AbsDiff(dlStarts.at(firstDataSlot), expectedFirstSlotStart),
            NanoSeconds(20),
            label << ": UE DL StartSlot(" << firstDataSlot
                  << ") must align to N * T_slot + Tp(t_tx) within 20 ns (got offset "
                  << (dlStarts.at(firstDataSlot) - expectedFirstSlotStart).GetNanoSeconds()
                  << " ns vs buggy Tp(t_rx) error " << -diffNs << " ns)");

        // No subsequent data slot may start prematurely before retarded TX-time arrival.
        for (uint32_t i = 0; i < NUM_SLOTS; ++i)
        {
            const uint32_t slotIdx = firstDataSlot + i;
            NS_TEST_ASSERT_MSG_EQ(dlStarts.count(slotIdx),
                                  1u,
                                  label << ": missing DL slot " << slotIdx);
            const Time retardedStart = slotPeriod * slotIdx + rig.txRetardedTp.at(slotIdx);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlStarts.at(slotIdx),
                retardedStart - NanoSeconds(20),
                label << ": UE DL StartSlot(" << slotIdx
                      << ") must not fire prematurely ahead of retarded TX-time Tp(t_tx)");
        }

        // 3. All 10 DL data TBs must decode cleanly.
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPkts,
                              NUM_SLOTS,
                              label << ": all 10 DL data packets must decode cleanly");

        // 4. 100% of SISO DL CQI reports must be generated and transmitted (TS 38.214 Sec. 5.2.2).
        NS_TEST_EXPECT_MSG_EQ(rig.dlDataSinrCount,
                              NUM_SLOTS,
                              label << ": GenerateDlCqiReport() must not drop SISO DL CQI "
                                       "(DlDataSinr trace count)");
        NS_TEST_EXPECT_MSG_EQ(rig.cqiSamples.size(),
                              NUM_SLOTS,
                              label << ": CqiFeedbackTrace must emit 10/10 SISO CQI reports");
        for (const auto& s : rig.cqiSamples)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(s.cqi,
                                        10u,
                                        label << ": +20 dB SISO WB CQI must be >= 10");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(s.mcs,
                                        20u,
                                        label << ": +20 dB SISO CQI-mapped MCS must be >= 20");
        }
        NS_TEST_EXPECT_MSG_EQ(rig.ulTxedDlCqiCount,
                              NUM_SLOTS,
                              label << ": paired UL PHY must transmit all 10 SISO DL_CQI reports");

        // 5. 100% of DL HARQ-ACKs must transmit in EXACT UL slot N + K1 (TS 38.213 Sec. 9.2.3).
        NS_TEST_ASSERT_MSG_EQ(rig.ulTxedHarqs.size(),
                              NUM_SLOTS,
                              label << ": paired UL PHY must transmit all 10 DL_HARQ ACKs");
        for (const auto& rec : rig.ulTxedHarqs)
        {
            NS_TEST_EXPECT_MSG_EQ(rec.status,
                                  DlHarqInfo::ACK,
                                  label << ": DL HARQ feedback must be ACK at +20 dB SNR");
            NS_TEST_ASSERT_MSG_EQ(harqIdToDlSlot.count(rec.harqProcessId),
                                  1u,
                                  label << ": unexpected HARQ process ID");
            const uint64_t expectedUlSlot =
                static_cast<uint64_t>(harqIdToDlSlot.at(rec.harqProcessId)) + k1Delay;
            NS_TEST_EXPECT_MSG_EQ(rec.txSfn.Normalize(),
                                  expectedUlSlot,
                                  label << ": HARQ process " << +rec.harqProcessId
                                        << " PUCCH HARQ-ACK must transmit at exact N + K1 ("
                                        << expectedUlSlot << "), not shifted to N + 1 + K1");
        }
    }

    /**
     * Sub-test 1D: Directly isolate NrUePhy::EnqueueDlHarqFeedback() when EndRxData for slot N
     * fires strictly after StartSlot(N + 1) has overwritten live m_currentSlot to N + 1.
     * Verifies PUCCH HARQ-ACK is still scheduled for ExpectedTb::m_sfn + K1 (N + K1) rather than
     * live m_currentSlot + K1 (N + 1 + K1) per 3GPP TS 38.213 Sec. 9.2.3.
     */
    void RunCrossSlotHarqFeedbackSfnCheck()
    {
        constexpr uint32_t DL_SLOT_N = 15;
        constexpr uint8_t HARQ_ID = 3;
        constexpr uint32_t K1_DELAY = 24;

        // Slot 15 DL CTRL launches at t = 15.000 ms (delay = 10.000000 ms -> arrives 25.000000 ms).
        // Slot 15 DL DATA launches at t = 15.071429 ms (delay = 10.000050 ms -> EndRxData at
        // 26.000041 ms). At t = 15.500 ms, delay steps down to 9.999980 ms so StartSlot(16)
        // fires at <= 25.999992 ms, strictly BEFORE slot 15's EndRxData at 26.000041 ms.
        Ptr<CrossSlotStepDelayModel> stepDelay =
            CreateObject<CrossSlotStepDelayModel>(MilliSeconds(10),
                                                  MilliSeconds(15) + MicroSeconds(50),
                                                  MilliSeconds(15) + MicroSeconds(500),
                                                  MilliSeconds(10) + NanoSeconds(50),
                                                  MilliSeconds(15) + MicroSeconds(500),
                                                  MilliSeconds(10) - NanoSeconds(20));

        RetardedTpPhyRig rig(3000000.0, 0.0, 0, 1, stepDelay);
        rig.ScheduleDlSlotTx(DL_SLOT_N, HARQ_ID, K1_DELAY);

        Simulator::Stop(MilliSeconds(60));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPkts,
                              1u,
                              "Cross-slot HARQ test: DL TB must decode cleanly");
        NS_TEST_ASSERT_MSG_EQ(rig.harqCallbacks.size(),
                              1u,
                              "Cross-slot HARQ test: exactly 1 EndRxData HARQ callback expected");
        NS_TEST_ASSERT_MSG_EQ(
            rig.harqCallbacks.front().liveUeDlSfn.Normalize(),
            static_cast<uint64_t>(DL_SLOT_N + 1),
            "Cross-slot HARQ test precondition: live m_currentSlot must already be N + 1 when "
            "slot N EndRxData fires");

        NS_TEST_ASSERT_MSG_EQ(rig.ulTxedHarqs.size(),
                              1u,
                              "Cross-slot HARQ test: paired UL PHY must transmit 1 DL_HARQ ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.ulTxedHarqs.front().status,
                              DlHarqInfo::ACK,
                              "Cross-slot HARQ test: DL_HARQ status must be ACK");
        NS_TEST_EXPECT_MSG_EQ(
            rig.ulTxedHarqs.front().txSfn.Normalize(),
            static_cast<uint64_t>(DL_SLOT_N + K1_DELAY),
            "EnqueueDlHarqFeedback() must schedule PUCCH HARQ-ACK at ExpectedTb::m_sfn + K1 ("
                << (DL_SLOT_N + K1_DELAY) << "), not live m_currentSlot + K1 ("
                << (DL_SLOT_N + 1 + K1_DELAY) << ")");
    }

    void DoRun() override
    {
        // Sub-test 1A-i: 1-hop approaching 600 km LEO (Tp ~ 6.4 ms, dTp/dt ~ -23 ns/ms,
        // retarded offset ~ -147 ns), mu = 0, 1-sym DL CTRL.
        RunDynamicPassCheck("1-hop-approaching-LEO-mu0-1SymCtrl",
                            1920000.0,
                            -6900.0,
                            0,
                            1,
                            15,
                            16,
                            130);

        // Sub-test 1A-ii: 1-hop approaching 600 km LEO at FR2 Ka-band mu = 2 (T_slot = 250 us).
        RunDynamicPassCheck("1-hop-approaching-LEO-mu2-1SymCtrl",
                            1920000.0,
                            -6900.0,
                            2,
                            1,
                            40,
                            60,
                            130);

        // Sub-test 1B: 2-hop transparent approaching LEO (Tp ~ 12.0 ms, dTp/dt ~ -43.4 ns/ms,
        // retarded offset ~ -522 ns), mu = 0, 1-sym DL CTRL (no aerospace dependency).
        {
            Ptr<ConstantPositionMobilityModel> gwMob =
                CreateObject<ConstantPositionMobilityModel>();
            gwMob->SetPosition(Vector(0.0, 0.0, 0.0));
            Ptr<TwoHopContractingDelayModel> twoHopDelay =
                CreateObject<TwoHopContractingDelayModel>(gwMob, MicroSeconds(20));
            RunDynamicPassCheck("2-hop-transparent-approaching-LEO-mu0",
                                1800000.0,
                                -6500.0,
                                0,
                                1,
                                20,
                                28,
                                480,
                                twoHopDelay);
        }

        // Sub-test 1C: Receding LEO regression controls (+23 ns/ms, retarded offset ~ +147 ns)
        // with both 1-sym and 2-sym DL CTRL so intra-slot delay expansion cannot drop SISO CQI.
        RunDynamicPassCheck("1-hop-receding-LEO-mu0-1SymCtrl",
                            1920000.0,
                            +6900.0,
                            0,
                            1,
                            15,
                            16,
                            130);
        RunDynamicPassCheck("1-hop-receding-LEO-mu0-2SymCtrl",
                            1920000.0,
                            +6900.0,
                            0,
                            2,
                            15,
                            16,
                            130);

        // Sub-test 1D: Direct cross-slot-boundary EnqueueDlHarqFeedback() isolation.
        RunCrossSlotHarqFeedbackSfnCheck();
    }
};

/**
 * @ingroup tests
 * @brief Full-stack end-to-end approaching-LEO 600 km test with default NrHelper SISO CQI
 *        (CQI_PDSCH_SISO) and adaptive DL MCS (FixedMcsDl = false, StartingMcsDl = 0), verifying:
 *        (1) SISO DL CQI reports are generated and delivered to the gNB (not dropped 100%),
 *        (2) gNB DL MCS adapts above MCS 0 rather than staying frozen at MCS 0,
 *        (3) PUCCH DL HARQ-ACK transmits and arrives at exact UL slot N + K1 (not N + 1 + K1),
 *        (4) HD-FDD approaching LEO preserves K1 HARQ-ACK reservations without dropping UCI, and
 *        (5) 2-hop transparent approaching LEO (~520 ns retarded offset) satisfies all invariants
 *        (3GPP TS 38.213 Sec. 9.2.3 & Sec. 11.1, TS 38.214 Sec. 5.2.2).
 */
class NrNtnApproachingLeoSisoCqiMcsHarqHdFddTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnApproachingLeoSisoCqiMcsHarqHdFddTestCase()
        : TestCase("Full-stack approaching-LEO 600 km SISO DL CQI, adaptive DL MCS, exact N + K1 "
                   "HARQ-ACK timing, HD-FDD reservations, and 2-hop transparent LEO per TS 38.213 "
                   "Sec. 9.2.3 and TS 38.214 Sec. 5.2.2")
    {
    }

  private:
    /**
     * @brief Trace collector correlating DL DCI, received DL TBs, SISO CQI, scheduled DL MCS,
     *        and UE-TX / gNB-RX DL HARQ-ACK slot indices.
     */
    struct E2eAuditCollector
    {
        struct DciInfo
        {
            uint64_t dlSlot{0}; ///< Normalized DL slot index N
            uint32_t k1{0};     ///< K1 delay in slots
        };

        struct PendingHarq
        {
            uint64_t dlSlot{0};         ///< Scheduled DL slot N
            uint64_t expectedUlSlot{0}; ///< Expected UL slot N + K1
            bool inDataWindow{false};   ///< True if TB arrived at or after dataWindowStart
        };

        uint8_t numerology{0};            ///< Active NR numerology mu
        Time dataWindowStart{Seconds(0)}; ///< Start time of post-attach data-plane audit window
        Time mcsAuditStart{Seconds(0)};   ///< Start time of steady-state adaptive MCS audit window

        uint32_t dlDataSinrCount{0};      ///< Count of UE DlDataSinr trace samples
        uint32_t cqiTraceCount{0};        ///< Count of UE CqiFeedbackTrace samples
        double cqiSum{0.0};               ///< Sum of WB CQI values from CqiFeedbackTrace
        uint32_t gnbRxDlCqiCount{0};      ///< Count of DL_CQI messages received at gNB UL PHY

        uint32_t steadyTbCount{0};        ///< Unique DL TBs decoded in steady-state MCS window
        double steadyMcsSum{0.0};         ///< Sum of scheduled DL MCS in steady-state window
        uint8_t maxScheduledMcs{0};       ///< Maximum scheduled DL MCS observed

        uint32_t dataWindowTbCount{0};          ///< Unique DL TBs decoded in data-plane window
        uint32_t ueHarqOnTimeCount{0};          ///< UE TX DL_HARQ at exact N + K1 (data window)
        uint32_t ueHarqLateByOneCount{0};       ///< UE TX DL_HARQ shifted to N + 1 + K1
        uint32_t ueHarqOtherMismatchCount{0};   ///< UE TX DL_HARQ with other slot mismatch
        uint32_t gnbHarqOnTimeCount{0};         ///< gNB RX DL_HARQ at exact N + K1 (data window)
        uint32_t gnbHarqLateByOneCount{0};      ///< gNB RX DL_HARQ shifted to N + 1 + K1
        uint32_t gnbHarqOtherMismatchCount{0};  ///< gNB RX DL_HARQ with other slot mismatch

        std::map<uint8_t, DciInfo> latestDciByHarq;               ///< Latest DL DCI per HARQ ID
        std::set<std::pair<uint64_t, uint8_t>> seenTbs;           ///< Dedup (tbSlot, harqId)
        std::map<uint8_t, std::deque<PendingHarq>> pendingUeHarq; ///< Expected UE TX HARQs
        std::map<uint8_t, std::deque<PendingHarq>> pendingGnbHarq; ///< Expected gNB RX HARQs

        /**
         * Record DL DCI reception from NrUePhy::UePhyRxedDlDciTrace.
         *
         * @param sfnSf DL slot index N.
         * @param harqId HARQ process ID.
         * @param k1Delay K1 delay in slots.
         */
        void OnUeRxedDlDci(SfnSf sfnSf, uint8_t harqId, uint32_t k1Delay)
        {
            latestDciByHarq[harqId] = {sfnSf.Normalize(), k1Delay};
        }

        /**
         * Record decoded DL TB from NrSpectrumPhy::RxPacketTraceUe (deduplicated per TB).
         *
         * @param params Received packet trace parameters.
         */
        void OnUeRxPacketTrace(RxPacketTraceParams params)
        {
            if (params.m_rnti == 0)
            {
                return;
            }
            const SfnSf tbSfn(params.m_frameNum,
                              params.m_subframeNum,
                              params.m_slotNum,
                              numerology);
            const uint64_t tbSlot = tbSfn.Normalize();
            if (!seenTbs.insert({tbSlot, params.m_harqProcessId}).second)
            {
                return;
            }

            const Time now = Simulator::Now();
            if (now >= mcsAuditStart)
            {
                ++steadyTbCount;
                steadyMcsSum += params.m_mcs;
                maxScheduledMcs = std::max(maxScheduledMcs, params.m_mcs);
            }

            auto dciIt = latestDciByHarq.find(params.m_harqProcessId);
            if (dciIt == latestDciByHarq.end())
            {
                return;
            }
            const bool inDataWindow = (now >= dataWindowStart);
            if (inDataWindow)
            {
                ++dataWindowTbCount;
            }
            const PendingHarq item{tbSlot, tbSlot + dciIt->second.k1, inDataWindow};
            pendingUeHarq[params.m_harqProcessId].push_back(item);
            pendingGnbHarq[params.m_harqProcessId].push_back(item);
        }

        /**
         * Record transmitted DL_HARQ on UE UL PHY via UePhyTxedCtrlMsgsTrace.
         *
         * @param sfnSf UL BWP slot index at transmission.
         * @param msg Transmitted control message.
         */
        void OnUeTxedUlCtrl(SfnSf sfnSf, Ptr<const NrControlMessage> msg)
        {
            if (!msg || msg->GetMessageType() != NrControlMessage::DL_HARQ)
            {
                return;
            }
            auto harqMsg = ConstCast<NrDlHarqFeedbackMessage>(
                DynamicCast<const NrDlHarqFeedbackMessage>(msg));
            const uint8_t harqId = harqMsg->GetDlHarqFeedback().m_harqProcessId;
            auto it = pendingUeHarq.find(harqId);
            if (it == pendingUeHarq.end() || it->second.empty())
            {
                return;
            }
            const PendingHarq expected = it->second.front();
            it->second.pop_front();
            if (!expected.inDataWindow)
            {
                return;
            }
            const uint64_t actualSlot = sfnSf.Normalize();
            if (actualSlot == expected.expectedUlSlot)
            {
                ++ueHarqOnTimeCount;
            }
            else if (actualSlot == expected.expectedUlSlot + 1)
            {
                ++ueHarqLateByOneCount;
            }
            else
            {
                ++ueHarqOtherMismatchCount;
            }
        }

        /**
         * Record received DL_CQI and DL_HARQ on gNB UL PHY via GnbPhyRxedCtrlMsgsTrace.
         *
         * @param sfnSf gNB UL slot index at reception.
         * @param msg Received control message.
         */
        void OnGnbRxedUlCtrl(SfnSf sfnSf, Ptr<const NrControlMessage> msg)
        {
            if (!msg)
            {
                return;
            }
            if (msg->GetMessageType() == NrControlMessage::DL_CQI)
            {
                if (Simulator::Now() >= dataWindowStart)
                {
                    ++gnbRxDlCqiCount;
                }
                return;
            }
            if (msg->GetMessageType() != NrControlMessage::DL_HARQ)
            {
                return;
            }
            auto harqMsg = ConstCast<NrDlHarqFeedbackMessage>(
                DynamicCast<const NrDlHarqFeedbackMessage>(msg));
            const uint8_t harqId = harqMsg->GetDlHarqFeedback().m_harqProcessId;
            auto it = pendingGnbHarq.find(harqId);
            if (it == pendingGnbHarq.end() || it->second.empty())
            {
                return;
            }
            const PendingHarq expected = it->second.front();
            it->second.pop_front();
            if (!expected.inDataWindow)
            {
                return;
            }
            const uint64_t actualSlot = sfnSf.Normalize();
            if (actualSlot == expected.expectedUlSlot)
            {
                ++gnbHarqOnTimeCount;
            }
            else if (actualSlot == expected.expectedUlSlot + 1)
            {
                ++gnbHarqLateByOneCount;
            }
            else
            {
                ++gnbHarqOtherMismatchCount;
            }
        }
    };

    /**
     * Run a full-stack approaching-LEO 600 km FDD scenario with default NrHelper SISO CQI and
     * adaptive DL MCS, auditing SISO CQI, MCS ramp-up, exact N + K1 HARQ-ACK alignment, and
     * optional HD-FDD / 2-hop transparent modes.
     *
     * @param label Scenario label for assertion messages.
     * @param enableHdFdd True to enable Half-Duplex FDD on gNB schedulers and UE PHYs.
     * @param twoHopTransparent True to use symmetric 2-hop transparent propagation delay.
     */
    void RunApproachingLeoE2eAudit(const std::string& label,
                                   bool enableHdFdd,
                                   bool twoHopTransparent)
    {
        // Declare collector BEFORE cleanup guard so Simulator::Destroy() runs before collector
        // unwinds even on early assertion failure.
        E2eAuditCollector audit;
        NtnTaSimulatorCleanupGuard cleanup;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        // Approaching LEO 600 km satellite starting at argument of latitude -14.5 deg
        // (elevation ~12.6 deg, slant range ~1805 km -> 1-hop Tp ~ 6.02 ms, dTp/dt ~ -22.8 ns/ms;
        // 2-hop transparent Tp ~ 12.06 ms, dTp/dt ~ -45.6 ns/ms, retarded offset ~ -550 ns).
        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<LeoCircularOrbitMobilityModel> satMob = CreateObject<LeoCircularOrbitMobilityModel>();
        satMob->SetAttribute("Altitude", DoubleValue(600.0));
        satMob->SetAttribute("Inclination", DoubleValue(53.0));
        satMob->SetAttribute("Resolution", TimeValue(Seconds(0)));
        satMob->SetAttribute("EarthRotationPeriod",
                             TimeValue(Seconds(nr_ntn::SIDEREAL_DAY_SECONDS)));
        satNodes.Get(0)->AggregateObject(satMob);
        satMob->SetPosition(Vector(0.0, -14.5, 0.0));

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<GeocentricEcefMobilityModel> gwMob;
        Ptr<PropagationDelayModel> delayModel;
        if (twoHopTransparent)
        {
            gwMob = CreateObject<GeocentricEcefMobilityModel>();
            gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            delayModel =
                CreateObject<BidirectionalTwoHopDelayModel>(satMob, gwMob, MicroSeconds(20));
        }
        else
        {
            delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        }

        const Time initialOneWay = delayModel->GetDelay(satMob, ueMob);
        const Time maxRtt = initialOneWay * 2;
        const Time slotPeriod = MilliSeconds(1);
        const uint32_t kOffsetSlots =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt, slotPeriod, 4);
        const uint32_t harqTimeoutSlots = kOffsetSlots + 48;

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.185e9, 5e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.995e9, 5e6, 1));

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
        nrHelper->SetDlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetUlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("FixedMcsDl", BooleanValue(false));
        nrHelper->SetSchedulerAttribute("StartingMcsDl", UintegerValue(0));
        // Expire any single-symbol RRCConnectionSetup CQI before data traffic begins so the
        // approaching-pass DL burst exercises full-slot MCS-0 -> high-MCS adaptation.
        nrHelper->SetSchedulerAttribute("CqiTimerThreshold", TimeValue(MilliSeconds(200)));
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(harqTimeoutSlots));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
        if (enableHdFdd)
        {
            nrHelper->SetSchedulerAttribute("AllUesHalfDuplexFdd", BooleanValue(true));
            nrHelper->SetSchedulerAttribute("HdFddSwitchGuard", TimeValue(MicroSeconds(30)));
        }

        // Verify default NrHelper CSI configuration is SISO (CQI_PDSCH_SISO).
        UintegerValue csiFlagsVal;
        nrHelper->GetAttribute("CsiFeedbackFlags", csiFlagsVal);
        NS_TEST_ASSERT_MSG_EQ(csiFlagsVal.Get(),
                              static_cast<uint64_t>(CQI_PDSCH_SISO),
                              label << ": default NrHelper CsiFeedbackFlags must be CQI_PDSCH_SISO");

        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(60));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("SrProhibitTimer", TimeValue(maxRtt + MilliSeconds(20)));

        Config::SetDefault("ns3::NrRlcUm::MaxTxBufferSize", UintegerValue(200000));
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

        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrGnbPhy> gnbDlPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 0);
        Ptr<NrGnbPhy> gnbUlPhy = NrHelper::GetGnbPhy(gnbDevs.Get(0), 1);
        gnbDlPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbDlPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbDlPhy->SetTxPower(46.0);

        gnbUlPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbUlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbUlPhy->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                 TimeValue(NanoSeconds(4700)));

        if (enableHdFdd)
        {
            auto sharedHdMap = std::make_shared<NrMacSchedulerNs3::HdFddSlotMap>();
            DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(0))
                ->SetHdFddSlotReservationMap(sharedHdMap);
            DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(1))
                ->SetHdFddSlotReservationMap(sharedHdMap);
        }

        Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 0);
        Ptr<NrUePhy> ueUlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 1);
        ueDlPhy->SetTxPower(45.0);
        ueUlPhy->SetTxPower(45.0);
        if (enableHdFdd)
        {
            ueDlPhy->SetHalfDuplexFdd(true);
            ueDlPhy->SetHdFddSwitchGuard(MicroSeconds(25));
            ueUlPhy->SetHalfDuplexFdd(true);
            ueUlPhy->SetHdFddSwitchGuard(MicroSeconds(25));
        }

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

        const Time appStart = maxRtt * 4 + MilliSeconds(450);
        const uint32_t dlBurstCount = 30;
        const uint32_t dlPktsPerBurst = 3;
        const uint32_t dlNumPackets = dlBurstCount * dlPktsPerBurst;
        const uint32_t dlPktSize = 1200;
        const Time dlBurstPeriod = enableHdFdd ? MilliSeconds(12) : MilliSeconds(8);
        const Time trafficEnd = appStart + dlBurstPeriod * dlBurstCount;
        const Time simStop = trafficEnd + maxRtt * 4 + MilliSeconds(250);

        audit.numerology = 0;
        audit.dataWindowStart = appStart;
        audit.mcsAuditStart = appStart + maxRtt * 2 + MilliSeconds(60);

        // Connect PHY and SpectrumPhy audit traces.
        // Note: In paired FDD, NrGnbNetDevice::RouteIngoingCtrlMsgs routes DL_CQI and DL_HARQ
        // received on BWP 1 (UL) to BWP 0 (DL) by sourceBwpArfcn, so gnbDlPhy emits their
        // GnbPhyRxedCtrlMsgsTrace.
        ueDlPhy->TraceConnectWithoutContext(
            "DlDataSinr",
            MakeBoundCallback(
                +[](E2eAuditCollector* c, uint16_t, uint16_t, double, uint16_t) {
                    if (Simulator::Now() >= c->dataWindowStart)
                    {
                        ++c->dlDataSinrCount;
                    }
                },
                &audit));
        ueDlPhy->TraceConnectWithoutContext(
            "CqiFeedbackTrace",
            MakeBoundCallback(
                +[](E2eAuditCollector* c, uint16_t, uint8_t cqi, uint8_t, uint8_t) {
                    if (Simulator::Now() >= c->dataWindowStart)
                    {
                        ++c->cqiTraceCount;
                        c->cqiSum += cqi;
                    }
                },
                &audit));
        ueDlPhy->TraceConnectWithoutContext(
            "UePhyRxedDlDciTrace",
            MakeBoundCallback(
                +[](E2eAuditCollector* c,
                    SfnSf sfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    uint8_t harqId,
                    uint32_t k1Delay) { c->OnUeRxedDlDci(sfnSf, harqId, k1Delay); },
                &audit));
        ueDlPhy->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](E2eAuditCollector* c, RxPacketTraceParams params) {
                    c->OnUeRxPacketTrace(params);
                },
                &audit));
        ueUlPhy->TraceConnectWithoutContext(
            "UePhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](E2eAuditCollector* c,
                    SfnSf sfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) { c->OnUeTxedUlCtrl(sfnSf, msg); },
                &audit));
        gnbDlPhy->TraceConnectWithoutContext(
            "GnbPhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](E2eAuditCollector* c,
                    SfnSf sfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) { c->OnGnbRxedUlCtrl(sfnSf, msg); },
                &audit));

        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 2200));
        ApplicationContainer dlServerApps = dlSink.Install(ueNodes.Get(0));
        // Schedule bursts of 3 x 1200 B (= 3600 B, > 1 full 13-sym slot on 5 MHz even at MCS 28)
        // so both initial MCS-0 slots and steady-state slots fill all 13 PDSCH data symbols.
        Ptr<Socket> dlTxSocket = Socket::CreateSocket(remoteHost, UdpSocketFactory::GetTypeId());
        const InetSocketAddress dlDst(ueIpIfaces.GetAddress(0), 2200);
        for (uint32_t b = 0; b < dlBurstCount; ++b)
        {
            const Time burstTime = appStart + dlBurstPeriod * b;
            for (uint32_t p = 0; p < dlPktsPerBurst; ++p)
            {
                Simulator::Schedule(burstTime + MicroSeconds(10 * p),
                                    [dlTxSocket, dlDst, dlPktSize]() {
                                        dlTxSocket->SendTo(Create<Packet>(dlPktSize), 0, dlDst);
                                    });
            }
        }

        dlServerApps.Start(appStart - MilliSeconds(100));
        dlServerApps.Stop(simStop);

        ApplicationContainer ulServerApps;
        ApplicationContainer ulClientApps;
        constexpr uint32_t ulNumPackets = 6;
        constexpr uint32_t ulPktSize = 500;
        if (enableHdFdd)
        {
            PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), 3200));
            ulServerApps = ulSink.Install(remoteHost);
            UdpClientHelper ulClient(remoteHostAddr, 3200);
            ulClient.SetAttribute("MaxPackets", UintegerValue(ulNumPackets));
            ulClient.SetAttribute("PacketSize", UintegerValue(ulPktSize));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(40)));
            ulClientApps = ulClient.Install(ueNodes.Get(0));

            ulServerApps.Start(appStart - MilliSeconds(100));
            ulClientApps.Start(appStart + MilliSeconds(20));
            ulServerApps.Stop(simStop);
            ulClientApps.Stop(trafficEnd + MilliSeconds(20));
        }

        Simulator::Stop(simStop);
        Simulator::Run();

        // 1. Verify approaching LEO orbital geometry and delay contraction rate.
        const Time finalOneWay = delayModel->GetDelay(satMob, ueMob);
        NS_TEST_ASSERT_MSG_LT(finalOneWay,
                              initialOneWay,
                              label << ": approaching LEO propagation delay must strictly shrink");
        const double contractionRateSecPerSec =
            (initialOneWay - finalOneWay).GetSeconds() / simStop.GetSeconds();
        const double minContractionRate = twoHopTransparent ? 4.0e-5 : 2.0e-5;
        NS_TEST_ASSERT_MSG_GT(contractionRateSecPerSec,
                              minContractionRate,
                              label << ": approaching delay contraction rate below expected regime");

        // 2. Verify SISO DL CQI feedback is generated and received by gNB (TS 38.214 Sec. 5.2.2).
        const uint32_t minCqiSamples = enableHdFdd ? 15u : 20u;
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.dlDataSinrCount,
            minCqiSamples,
            label << ": approaching-LEO SISO DlDataSinr must not be dropped");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.cqiTraceCount,
            minCqiSamples,
            label << ": approaching-LEO SISO CqiFeedbackTrace must not be dropped");
        if (audit.cqiTraceCount > 0)
        {
            const double meanCqi = audit.cqiSum / static_cast<double>(audit.cqiTraceCount);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(meanCqi,
                                        10.0,
                                        label << ": mean reported SISO WB CQI must reflect high "
                                                 "SNR link budget");
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.gnbRxDlCqiCount,
            minCqiSamples,
            label << ": gNB UL PHY must receive UE SISO DL_CQI reports");

        // 3. Verify DL MCS adapts well above MCS 0 (not frozen at StartingMcsDl = 0).
        NS_TEST_ASSERT_MSG_GT_OR_EQ(audit.steadyTbCount,
                                    10u,
                                    label << ": steady-state window must decode >= 10 DL TBs");
        const double meanSteadyMcs =
            audit.steadyMcsSum / static_cast<double>(audit.steadyTbCount);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            meanSteadyMcs,
            15.0,
            label << ": approaching-LEO steady-state DL MCS must adapt above MCS 0 (got "
                  << meanSteadyMcs << ")");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            static_cast<uint32_t>(audit.maxScheduledMcs),
            20u,
            label << ": approaching-LEO peak DL MCS must not be frozen at MCS 0");

        // 4. Verify 100% exact N + K1 PUCCH HARQ-ACK slot alignment at both UE TX and gNB RX,
        //    and zero dropped DL_HARQ messages (critical for HD-FDD reservations,
        //    3GPP TS 38.213 Sec. 9.2.3 & Sec. 11.1).
        NS_TEST_ASSERT_MSG_GT_OR_EQ(audit.dataWindowTbCount,
                                    minCqiSamples,
                                    label << ": expected >= " << minCqiSamples
                                          << " DL TBs in data-plane audit window");
        NS_TEST_EXPECT_MSG_EQ(
            audit.ueHarqLateByOneCount,
            0u,
            label << ": zero UE DL HARQ-ACKs may shift late by +1 slot to N + 1 + K1");
        NS_TEST_EXPECT_MSG_EQ(
            audit.ueHarqOtherMismatchCount,
            0u,
            label << ": zero UE DL HARQ-ACKs may miss N + K1 slot");
        NS_TEST_EXPECT_MSG_EQ(
            audit.ueHarqOnTimeCount,
            audit.dataWindowTbCount,
            label << ": every DL TB must transmit PUCCH HARQ-ACK at exact N + K1 without drops");

        NS_TEST_EXPECT_MSG_EQ(
            audit.gnbHarqLateByOneCount,
            0u,
            label << ": zero gNB-received DL HARQ-ACKs may arrive late at N + 1 + K1");
        NS_TEST_EXPECT_MSG_EQ(
            audit.gnbHarqOtherMismatchCount,
            0u,
            label << ": zero gNB-received DL HARQ-ACKs may miss N + K1 slot");
        NS_TEST_EXPECT_MSG_EQ(
            audit.gnbHarqOnTimeCount,
            audit.dataWindowTbCount,
            label << ": gNB UL PHY must receive every DL HARQ-ACK in exact slot N + K1");

        // 5. Verify 100% end-to-end UDP delivery.
        const uint64_t dlRx = DynamicCast<PacketSink>(dlServerApps.Get(0))->GetTotalRx();
        NS_TEST_EXPECT_MSG_EQ(dlRx,
                              static_cast<uint64_t>(dlNumPackets) * dlPktSize,
                              label << ": all DL UDP packets must be delivered cleanly");
        if (enableHdFdd)
        {
            const uint64_t ulRx = DynamicCast<PacketSink>(ulServerApps.Get(0))->GetTotalRx();
            NS_TEST_EXPECT_MSG_EQ(ulRx,
                                  static_cast<uint64_t>(ulNumPackets) * ulPktSize,
                                  label << ": all HD-FDD UL UDP packets must be delivered cleanly");
        }
    }

    void DoRun() override
    {
        RunApproachingLeoE2eAudit("Approaching-LEO-600km-SISO-CQI-MCS-K1-FDD", false, false);
        RunApproachingLeoE2eAudit("Approaching-LEO-600km-SISO-CQI-MCS-K1-HD-FDD", true, false);
        RunApproachingLeoE2eAudit("Approaching-LEO-600km-2Hop-Transparent-SISO-CQI-MCS-K1",
                                  false,
                                  true);
    }
};

/**
 * @ingroup tests
 * @brief Verify NrUePhy NTN slot-loop tracking on moving 600 km LEO satellites does not
 *        accumulate unbounded lag or skip slots when the UL or DL timeline contracts faster
 *        than the 8 us/s symbol-truncation slack (3GPP TS 38.211 Sec. 4.3.1, TS 38.213
 *        Sec. 4.2, TS 38.133 Sec. 7.1A).
 *
 * Covers every failure mode identified in the LEO moving-satellite audit:
 *  1. Receding 600 km LEO (v_r = +6.9 km/s) 1-hop (~23 us/s) and 2-hop transparent (~46 us/s)
 *     UL slot-loop lag across mu = 0, 1, 2 (idle UlCtrl, active UlCtrl, full-slot UlData +
 *     UlCtrl, and non-zero N_TA_offset), plus stationary/approaching UL regression guards.
 *  2. T_slot-lag silent UL slot skipping in EndVarTti() orphaning scheduled PUSCH, MSG3,
 *     and SRS allocations (2-hop mu = 2 over 7.5 s and 1-hop mu = 2 over 17.5 s).
 *  3. Over-the-air gNB UL NrSpectrumPhy arrival lag exceeding normal OFDM CP and
 *     MaxTaResidualTolerance, causing UE 1's lagged slot-N UL CTRL to collide with a
 *     synchronized UE 2's slot-(N+1) UL DATA.
 *  4. Lag > 1 OFDM symbol shifting EnqueueDlHarqFeedback() one UL slot early (N + K1 - 1
 *     instead of N + K1).
 *  5. Lag > 1 OFDM symbol breaking conflict-free UE-side HD-FDD reservations (25 us guard).
 *  6. Symmetric approaching 600 km LEO (v_r = -6.9 km/s) under continuous full-slot DL
 *     traffic (DlCtrl sym 0 + DlData syms 1..13): EndVarTti(DlData) lag causing
 *     NrUeNetDevice::RouteIngoingCtrlMsgs() to stamp stale RxSfnSf = N - 1 on UL_DCI and
 *     RAR (shifting PUSCH/MSG3 grants one slot early) and skipping DL slots at T_slot lag.
 */
class NrNtnUePhyLeoSlotTrackingTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnUePhyLeoSlotTrackingTestCase()
        : TestCase("Verify NrUePhy NTN slot-loop tracking on moving LEO satellites prevents "
                   "unbounded lag, slot skipping, UL CTRL-DATA collision, early HARQ shift, "
                   "HD-FDD reservation breaks, and stale DL RxSfnSf per TS 38.211 Sec. 4.3.1, "
                   "TS 38.213 Sec. 4.2, and TS 38.133 Sec. 7.1A")
    {
    }

  private:
    static constexpr double LEO_RADIAL_VEL_MPS = 6900.0; ///< 600 km LEO radial speed [m/s]
    static constexpr double LEO_ALTITUDE_M = 600000.0;   ///< Nominal 600 km LEO slant range [m]

    /**
     * @brief Symmetric two-hop transparent NTN propagation delay model (gateway <-> sat <-> UE)
     *        whose GetDelay(a, b) is identical for both downlink (a = sat, b = UE) and uplink
     *        (a = UE, b = sat) transfers, with zero dependency on contrib/aerospace.
     */
    class SymmetricTwoHopDelayModel : public PropagationDelayModel
    {
      public:
        /**
         * Constructor.
         *
         * @param satMob Satellite mobility model (shared relay node).
         * @param gatewayMob Stationary ground gateway mobility model.
         * @param processingDelay Fixed satellite transponder processing delay.
         */
        SymmetricTwoHopDelayModel(Ptr<const MobilityModel> satMob,
                                  Ptr<const MobilityModel> gatewayMob,
                                  Time processingDelay = Time(0))
            : m_satMob(satMob),
              m_gatewayMob(gatewayMob),
              m_processingDelay(processingDelay)
        {
        }

        /**
         * Compute symmetric two-hop propagation delay (feeder + service link + processing).
         *
         * @param a First endpoint mobility model (TX).
         * @param b Second endpoint mobility model (RX).
         * @return Total two-hop one-way propagation delay.
         */
        Time GetDelay(Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
        {
            const double dService = a->GetDistanceFrom(b);
            const double dFeeder =
                (m_satMob && m_gatewayMob) ? m_satMob->GetDistanceFrom(m_gatewayMob) : 0.0;
            return Seconds((dFeeder + dService) / nr_ntn::SPEED_OF_LIGHT_MPS) + m_processingDelay;
        }

      private:
        int64_t DoAssignStreams(int64_t) override
        {
            return 0;
        }

        Ptr<const MobilityModel> m_satMob;     ///< Satellite mobility model
        Ptr<const MobilityModel> m_gatewayMob; ///< Ground gateway mobility model
        Time m_processingDelay;                ///< Fixed transponder processing delay
    };

    /**
     * @brief Thin NrUePhy subclass exposing protected GetLastSlotStart() for exact slot audit.
     */
    class InspectableLeoUePhy : public NrUePhy
    {
      public:
        /**
         * Read protected m_lastSlotStart timestamp recorded by StartSlot().
         *
         * @return Last slot start time.
         */
        Time ReadLastSlotStart() const
        {
            return GetLastSlotStart();
        }
    };

    /**
     * @brief Minimal NrUePhySapUser recording slot-boundary timing and control messages.
     */
    class LeoSlotTrackingPhySapUser : public NrUePhySapUser
    {
      public:
        /**
         * Attach the observed PHY instance for m_lastSlotStart inspection.
         *
         * @param phy Observed InspectableLeoUePhy pointer.
         */
        void SetObservedPhy(Ptr<const InspectableLeoUePhy> phy)
        {
            m_phy = phy;
        }

        void ReceivePhyPdu(Ptr<Packet> p) override
        {
            (void)p;
        }

        void ReceiveControlMessage(Ptr<NrControlMessage> msg) override
        {
            if (onCtrlMsg)
            {
                onCtrlMsg(msg);
            }
        }

        void SlotIndication(SfnSf s) override
        {
            const Time now = Simulator::Now();
            const Time lastStart = m_phy ? m_phy->ReadLastSlotStart() : Time(0);
            if (onSlotIndication)
            {
                onSlotIndication(s, now, lastStart);
            }
        }

        uint8_t GetNumHarqProcess() const override
        {
            return 32;
        }

        /// Optional hook invoked on every StartSlot() -> SlotIndication().
        std::function<void(const SfnSf&, Time, Time)> onSlotIndication;
        /// Optional hook invoked on every ReceiveControlMessage().
        std::function<void(Ptr<NrControlMessage>)> onCtrlMsg;

      private:
        Ptr<const InspectableLeoUePhy> m_phy; ///< Observed NrUePhy instance
    };

    /**
     * @brief No-op NrUeCphySapUser preventing null dereference on periodic measurements.
     */
    class LeoSlotTrackingCphySapUser : public NrUeCphySapUser
    {
      public:
        void RecvMasterInformationBlock(uint16_t,
                                        uint32_t,
                                        NrRrcSap::MasterInformationBlock) override
        {
        }

        void RecvSystemInformationBlockType1(uint16_t,
                                             uint32_t,
                                             NrRrcSap::SystemInformationBlockType1) override
        {
        }

        void ReportUeMeasurements(UeMeasurementsParameters) override
        {
        }

        void NotifyOutOfSync() override
        {
        }

        void NotifyInSync() override
        {
        }

        void ResetSyncIndicationCounter() override
        {
        }
    };

    /**
     * @brief Aggregated online slot-loop alignment statistics (O(1) memory across 70k+ slots).
     */
    struct SlotLoopStats
    {
        uint64_t slotCount{0};          ///< Total executed SlotIndication calls
        uint64_t skippedSlotCount{0};   ///< Count of non-unit SfnSf jumps (delta > 1)
        uint64_t lastStartMismatch{0};  ///< Count of slots where m_lastSlotStart != Now()
        bool hasPrevSfn{false};         ///< True after first slot observed
        uint64_t prevSfn{0};            ///< Normalized index of previous slot
        Time maxAbsError{Seconds(0)};   ///< Maximum |t_actual - t_ideal| observed
        Time lastSignedLag{Seconds(0)}; ///< Most recent (t_actual - t_ideal)
        Time maxSignedLag{Seconds(0)};  ///< Maximum positive (t_actual - t_ideal)
        uint64_t firstSkipSlot{0};      ///< First skipped SfnSf index (0 if none)

        /**
         * Record one SlotIndication sample against the 3GPP ideal slot start timestamp.
         *
         * @param sfn Observed SfnSf.
         * @param now Simulator::Now() at SlotIndication.
         * @param lastStart Observed GetLastSlotStart() at SlotIndication.
         * @param idealStart Ideal 3GPP slot start timestamp at time @p now.
         */
        void Record(const SfnSf& sfn, Time now, Time lastStart, Time idealStart)
        {
            ++slotCount;
            if (lastStart != now)
            {
                ++lastStartMismatch;
            }
            const uint64_t idx = sfn.Normalize();
            if (hasPrevSfn && idx != prevSfn + 1)
            {
                if (skippedSlotCount == 0)
                {
                    firstSkipSlot = prevSfn + 1;
                }
                if (idx > prevSfn + 1)
                {
                    skippedSlotCount += (idx - prevSfn - 1);
                }
                else
                {
                    ++skippedSlotCount;
                }
            }
            hasPrevSfn = true;
            prevSfn = idx;

            const Time signedLag = now - idealStart;
            const Time absErr = (signedLag >= Time(0)) ? signedLag : (Time(0) - signedLag);
            lastSignedLag = signedLag;
            if (absErr > maxAbsError)
            {
                maxAbsError = absErr;
            }
            if (signedLag > maxSignedLag)
            {
                maxSignedLag = signedLag;
            }
        }
    };

    /**
     * @brief RAII paired FDD DL/UL NrUeNetDevice + NrUePhy rig with moving LEO mobility and
     *        ideal NrNtnTimingAdvance (1-hop or 2-hop transparent, zero aerospace dependency).
     */
    struct LeoPairedUePhyRig
    {
        static constexpr uint16_t CELL_ID = 1;  ///< Serving cell ID
        static constexpr uint16_t UE_RNTI = 1;  ///< Connected UE RNTI
        static constexpr uint64_t UE_IMSI = 1;  ///< UE IMSI
        static constexpr uint8_t MCS = 10;      ///< Fixed MCS index
        static constexpr uint8_t LCID = 3;      ///< Logical channel ID for NrRadioBearerTag

        LeoSlotTrackingPhySapUser dlPhySapUser;   ///< DL MAC-side SAP mock
        LeoSlotTrackingPhySapUser ulPhySapUser;   ///< UL MAC-side SAP mock
        LeoSlotTrackingCphySapUser dlCphySapUser; ///< DL RRC-side SAP mock
        LeoSlotTrackingCphySapUser ulCphySapUser; ///< UL RRC-side SAP mock

        Ptr<Node> node;                              ///< Owning UE node
        Ptr<NrUeNetDevice> ueDev;                    ///< Paired FDD UE NetDevice
        Ptr<BwpManagerUe> bwpMgr;                    ///< UE BWP manager (DL 0 -> UL 1 link)
        Ptr<BandwidthPartUe> bwpDl;                  ///< BWP 0 (DL-only)
        Ptr<BandwidthPartUe> bwpUl;                  ///< BWP 1 (UL-only)
        Ptr<MultiModelSpectrumChannel> dlChan;       ///< DL spectrum channel
        Ptr<MultiModelSpectrumChannel> ulChan;       ///< UL spectrum channel
        Ptr<InspectableLeoUePhy> dlPhy;              ///< DL-only NrUePhy under test
        Ptr<InspectableLeoUePhy> ulPhy;              ///< UL-only NrUePhy under test
        Ptr<NrSpectrumPhy> dlSpecPhy;                ///< DL NrSpectrumPhy
        Ptr<NrSpectrumPhy> ulSpecPhy;                ///< UL NrSpectrumPhy
        Ptr<ConstantPositionMobilityModel> ueMob;    ///< Stationary ground UE mobility
        Ptr<ConstantPositionMobilityModel> gwMob;    ///< Ground gateway mobility (for 2-hop)
        Ptr<ConstantVelocityMobilityModel> satMob;   ///< Moving LEO satellite mobility
        Ptr<PropagationDelayModel> delayModel;       ///< 1-hop or 2-hop propagation delay model
        Ptr<NrNtnTimingAdvance> ntnTa;               ///< Ideal open-loop NTN TA manager
        std::vector<int> dlRbBitmap;                 ///< Active DL RB indices

        /**
         * Construct and wire a paired FDD DL/UL NrUePhy rig on a moving LEO satellite.
         *
         * @param mu NR subcarrier spacing numerology (0, 1, or 2).
         * @param radialVelMps Satellite radial velocity along +Z in m/s
         *        (+ = receding, - = approaching).
         * @param twoHop True for 2-hop transparent delay model, false for 1-hop regenerative.
         * @param initialRangeM Initial satellite slant range along +Z in meters.
         * @param nTaOffsetTc Fixed N_TA_offset in Tc units (TS 38.213 Sec. 4.2).
         * @param hdFddEnable True to enable UE-side Half-Duplex FDD enforcement.
         * @param hdFddGuard Switching guard duration when hdFddEnable is true.
         * @param startDlLoop True to schedule StartEventLoop on DL PHY.
         * @param startUlLoop True to schedule StartEventLoop on UL PHY.
         */
        LeoPairedUePhyRig(uint8_t mu,
                          double radialVelMps,
                          bool twoHop,
                          double initialRangeM = LEO_ALTITUDE_M,
                          uint32_t nTaOffsetTc = 0,
                          bool hdFddEnable = false,
                          Time hdFddGuard = MicroSeconds(25),
                          bool startDlLoop = true,
                          bool startUlLoop = true)
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            node = CreateObject<Node>();
            ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(0.0, 0.0, 0.0));
            node->AggregateObject(ueMob);

            gwMob = CreateObject<ConstantPositionMobilityModel>();
            gwMob->SetPosition(Vector(0.0, 0.0, 0.0));

            satMob = CreateObject<ConstantVelocityMobilityModel>();
            satMob->SetPosition(Vector(0.0, 0.0, initialRangeM));
            satMob->SetVelocity(Vector(0.0, 0.0, radialVelMps));

            if (twoHop)
            {
                delayModel = CreateObject<SymmetricTwoHopDelayModel>(satMob, gwMob, Time(0));
            }
            else
            {
                delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            }

            ntnTa = CreateObject<NrNtnTimingAdvance>();
            ntnTa->SetUeMobility(ueMob);
            ntnTa->SetSatelliteMobility(satMob);
            ntnTa->SetPropagationDelayModel(delayModel);
            ntnTa->SetNTaOffsetTc(nTaOffsetTc);

            bwpMgr = CreateObject<BwpManagerUe>();
            bwpMgr->SetOutputLink(0, 1);

            ueDev = CreateObject<NrUeNetDevice>();
            ueDev->SetNode(node);
            ueDev->SetImsi(UE_IMSI);
            ueDev->SetAttribute("NrUeRrc", PointerValue(CreateObject<NrUeRrc>()));
            ueDev->SetAttribute("NrEpcUeNas", PointerValue(CreateObject<NrEpcUeNas>()));
            ueDev->SetAttribute("NrUeComponentCarrierManager", PointerValue(bwpMgr));

            dlChan = CreateObject<MultiModelSpectrumChannel>();
            dlChan->SetPropagationDelayModel(delayModel);
            ulChan = CreateObject<MultiModelSpectrumChannel>();
            ulChan->SetPropagationDelayModel(delayModel);

            dlSpecPhy = CreateObject<NrSpectrumPhy>();
            ulSpecPhy = CreateObject<NrSpectrumPhy>();
            dlPhy = CreateObject<InspectableLeoUePhy>();
            ulPhy = CreateObject<InspectableLeoUePhy>();

            const double dlFreqHz = (mu >= 2) ? 20.0e9 : 2.185e9;
            const double ulFreqHz = (mu >= 2) ? 30.0e9 : 1.995e9;
            // 20 MHz (200 * 100 kHz) gives valid RB counts across mu = 0, 1, and 2.
            const uint16_t bwIn100Khz = 200;

            auto configurePhy = [&](Ptr<InspectableLeoUePhy> phy,
                                    Ptr<NrSpectrumPhy> specPhy,
                                    Ptr<MultiModelSpectrumChannel> chan,
                                    LeoSlotTrackingPhySapUser* phyUser,
                                    LeoSlotTrackingCphySapUser* cphyUser,
                                    uint8_t bwpId,
                                    double freqHz,
                                    const std::string& pattern) {
                specPhy->SetIsGnb(false);
                specPhy->InstallPhy(phy);
                specPhy->SetDevice(ueDev);
                specPhy->SetMobility(ueMob);
                specPhy->SetAntenna(CreateObject<UniformPlanarArray>());
                specPhy->SetChannel(chan);
                specPhy->SetDataErrorModelEnabled(true);
                specPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
                specPhy->AssignStreams(1);

                phy->InstallSpectrumPhy(specPhy);
                phy->SetDevice(ueDev);
                phy->SetBwpId(bwpId);
                phy->InstallCentralFrequency(freqHz);
                phy->SetNumerology(mu);
                phy->GetUeCphySapProvider()->SetDlBandwidth(bwIn100Khz);
                phy->SetNumRbPerRbg(1);
                phy->SetTxPower(23.0);
                phy->SetPattern(pattern);
                phy->SetDlCtrlSyms(1);
                phy->SetUlCtrlSyms(1);
                phy->SetDlAmc(CreateObject<NrAmc>());
                phy->SetCam(CreateObject<NrAlwaysOnAccessManager>());
                phyUser->SetObservedPhy(phy);
                phy->SetPhySapUser(phyUser);
                phy->SetUeCphySapUser(cphyUser);
                phy->SetAttribute("NtnTaReportPeriod", TimeValue(Time(0)));
                phy->SetAttribute("NtnTaReportThreshold", TimeValue(Seconds(100)));
                phy->SetNtnTimingAdvance(ntnTa);
                phy->RegisterToGnb(CELL_ID);
                phy->GetUeCphySapProvider()->SetRnti(UE_RNTI);
                phy->SetHalfDuplexFdd(hdFddEnable);
                phy->SetHdFddSwitchGuard(hdFddGuard);
            };

            configurePhy(dlPhy,
                         dlSpecPhy,
                         dlChan,
                         &dlPhySapUser,
                         &dlCphySapUser,
                         0,
                         dlFreqHz,
                         "DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|");
            configurePhy(ulPhy,
                         ulSpecPhy,
                         ulChan,
                         &ulPhySapUser,
                         &ulCphySapUser,
                         1,
                         ulFreqHz,
                         "UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|");

            bwpDl = CreateObject<BandwidthPartUe>();
            bwpDl->SetPhy(dlPhy);
            bwpDl->SetMac(CreateObject<NrUeMac>());
            bwpDl->SetArfcn(dlPhy->DoGetArfcn());
            bwpUl = CreateObject<BandwidthPartUe>();
            bwpUl->SetPhy(ulPhy);
            bwpUl->SetMac(CreateObject<NrUeMac>());
            bwpUl->SetArfcn(ulPhy->DoGetArfcn());
            ueDev->SetCcMap({{0, bwpDl}, {1, bwpUl}});

            dlSpecPhy->SetPhyRxCtrlEndOkCallback(std::bind(&NrUeNetDevice::RouteIngoingCtrlMsgs,
                                                           ueDev,
                                                           std::placeholders::_1,
                                                           dlPhy->DoGetArfcn()));

            Ptr<const SpectrumModel> dlSm = dlPhy->GetSpectrumModel();
            Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(dlSm);
            *noisePsd = 1.0;
            dlSpecPhy->SetNoisePowerSpectralDensity(noisePsd);

            Ptr<NrChunkProcessor> dataSinrProc = Create<NrChunkProcessor>();
            dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, dlSpecPhy));
            dlSpecPhy->AddDataSinrChunkProcessor(dataSinrProc);

            dlRbBitmap.reserve(dlPhy->GetRbNum());
            for (uint32_t rb = 0; rb < dlPhy->GetRbNum(); ++rb)
            {
                dlRbBitmap.push_back(static_cast<int>(rb));
            }

            if (startDlLoop)
            {
                dlPhy->ScheduleStartEventLoop(node->GetId(), 0, 0, 0);
            }
            if (startUlLoop)
            {
                ulPhy->ScheduleStartEventLoop(node->GetId(), 0, 0, 0);
            }
        }

        /**
         * RAII destructor: tears down pending simulator events and disposes PHYs and device
         * before stack SAP mocks go out of scope.
         */
        ~LeoPairedUePhyRig()
        {
            Simulator::Destroy();
            dlPhySapUser.onSlotIndication = nullptr;
            dlPhySapUser.onCtrlMsg = nullptr;
            ulPhySapUser.onSlotIndication = nullptr;
            ulPhySapUser.onCtrlMsg = nullptr;
            dlPhySapUser.SetObservedPhy(nullptr);
            ulPhySapUser.SetObservedPhy(nullptr);
            if (dlSpecPhy)
            {
                dlSpecPhy->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
                dlSpecPhy->SetPhyDlHarqFeedbackCallback(
                    NrSpectrumPhy::NrPhyDlHarqFeedbackCallback());
                dlSpecPhy->SetPhyRxCtrlEndOkCallback(NrSpectrumPhy::NrPhyRxCtrlEndOkCallback());
                dlSpecPhy->SetDevice(nullptr);
                dlSpecPhy->Dispose();
                dlSpecPhy = nullptr;
            }
            if (ulSpecPhy)
            {
                ulSpecPhy->SetDevice(nullptr);
                ulSpecPhy->Dispose();
                ulSpecPhy = nullptr;
            }
            if (dlPhy)
            {
                dlPhy->SetPhySapUser(nullptr);
                dlPhy->SetUeCphySapUser(nullptr);
                dlPhy->SetDevice(nullptr);
                dlPhy->Dispose();
                dlPhy = nullptr;
            }
            if (ulPhy)
            {
                ulPhy->SetPhySapUser(nullptr);
                ulPhy->SetUeCphySapUser(nullptr);
                ulPhy->SetDevice(nullptr);
                ulPhy->Dispose();
                ulPhy = nullptr;
            }
            if (ueDev)
            {
                ueDev->Dispose();
                ueDev = nullptr;
            }
            if (node)
            {
                node->Dispose();
                node = nullptr;
            }
            bwpMgr = nullptr;
            bwpDl = nullptr;
            bwpUl = nullptr;
            dlChan = nullptr;
            ulChan = nullptr;
            ntnTa = nullptr;
            delayModel = nullptr;
            satMob = nullptr;
            gwMob = nullptr;
            ueMob = nullptr;
        }

        LeoPairedUePhyRig(const LeoPairedUePhyRig&) = delete;
        LeoPairedUePhyRig& operator=(const LeoPairedUePhyRig&) = delete;

        /**
         * Compute ideal 3GPP UL slot start timestamp t_ideal(sfn) = n * T_slot + Tp - TA.
         *
         * @param sfn Target UL slot SfnSf.
         * @param now Evaluation simulation time.
         * @return Ideal UL slot start timestamp.
         */
        Time IdealUlSlotStart(const SfnSf& sfn, Time now) const
        {
            const Time offset = ntnTa->GetTrueOneWayDelay() - ntnTa->GetTotalTa(now);
            return (ulPhy->GetSlotPeriod() * sfn.Normalize()) + offset;
        }

        /**
         * Compute ideal 3GPP DL slot start timestamp t_ideal(sfn) = n * T_slot + Tp.
         *
         * @param sfn Target DL slot SfnSf.
         * @return Ideal DL slot start timestamp.
         */
        Time IdealDlSlotStart(const SfnSf& sfn) const
        {
            const Time tTx = dlPhy->GetSlotPeriod() * sfn.Normalize();
            return tTx + ntnTa->GetRetardedOneWayDelay(tTx);
        }

        /**
         * Create a full-BW TDMA DCI element for UL or DL allocations.
         *
         * @param format DciInfoElementTdma::DL or DciInfoElementTdma::UL.
         * @param type VarTtiType (DATA, MSG3, SRS).
         * @param symStart Starting OFDM symbol index.
         * @param numSym Number of OFDM symbols.
         * @param tbSize Transport block size in bytes.
         * @param harqPid HARQ process ID.
         * @param rbNum Number of RBs in the carrier bitmask.
         * @return Shared pointer to constructed DciInfoElementTdma.
         */
        static std::shared_ptr<DciInfoElementTdma> MakeDci(DciInfoElementTdma::DciFormat format,
                                                           DciInfoElementTdma::VarTtiType type,
                                                           uint8_t symStart,
                                                           uint8_t numSym,
                                                           uint32_t tbSize,
                                                           uint8_t harqPid,
                                                           uint32_t rbNum)
        {
            auto dci = std::make_shared<DciInfoElementTdma>(UE_RNTI,
                                                            format,
                                                            symStart,
                                                            numSym,
                                                            MCS,
                                                            1,
                                                            nullptr,
                                                            tbSize,
                                                            1,
                                                            0,
                                                            type,
                                                            1,
                                                            0);
            dci->m_harqProcess = harqPid;
            dci->m_rbgBitmask.assign(rbNum, true);
            return dci;
        }

        /**
         * Queue a MAC PDU tagged with NrRadioBearerTag for UL DATA or MSG3 transmission.
         *
         * @param sfn Target UL slot SfnSf.
         * @param symStart Starting OFDM symbol index.
         * @param tbSize Packet payload size in bytes.
         */
        void QueueUlPdu(const SfnSf& sfn, uint8_t symStart, uint32_t tbSize)
        {
            Ptr<Packet> pkt = Create<Packet>(tbSize);
            pkt->AddPacketTag(NrRadioBearerTag(UE_RNTI, LCID, tbSize));
            ulPhy->GetPhySapProvider()->SendMacPdu(pkt, sfn, symStart, UE_RNTI);
        }

        /**
         * Build a high-SNR (+30 dB) DL DATA spectrum signal parameter burst for UE_RNTI.
         *
         * @param duration Signal duration.
         * @param tbSize Transport block size in bytes.
         * @return Constructed NrSpectrumSignalParametersDataFrame.
         */
        Ptr<NrSpectrumSignalParametersDataFrame> MakeDlDataParams(Time duration,
                                                                  uint32_t tbSize) const
        {
            Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
            Ptr<Packet> pkt = Create<Packet>(tbSize);
            pkt->AddPacketTag(NrRadioBearerTag(UE_RNTI, LCID, tbSize));
            pb->AddPacket(pkt);

            auto params = Create<NrSpectrumSignalParametersDataFrame>();
            params->duration = duration;
            params->psd = Create<SpectrumValue>(dlPhy->GetSpectrumModel());
            *(params->psd) = 1000.0;
            params->cellId = CELL_ID;
            params->rnti = UE_RNTI;
            params->packetBurst = pb;
            return params;
        }
    };

    /**
     * Compute 3GPP TS 38.133 Sec. 7.1A-compatible bounded slot-loop alignment limit per mu
     * (strictly below both TS 38.133 T_e and 0.1 * normal OFDM CP, while safely exceeding
     * single-slot Doppler contraction steps).
     *
     * @param mu NR numerology (0, 1, or 2).
     * @return Maximum allowed |t_actual - t_ideal| slot timing error.
     */
    static Time MaxBoundedSlotErrorForMu(uint8_t mu)
    {
        if (mu == 0)
        {
            return NanoSeconds(300);
        }
        if (mu == 1)
        {
            return NanoSeconds(200);
        }
        return NanoSeconds(100);
    }

    /**
     * Compute absolute difference between two ns-3 Time values.
     *
     * @param a First timestamp.
     * @param b Second timestamp.
     * @return Non-negative |a - b|.
     */
    static Time AbsDiff(Time a, Time b)
    {
        return (a >= b) ? (a - b) : (b - a);
    }

    /**
     * Sub-test 1A: Verify FDD UL-only NrUePhy tracks a receding 600 km LEO (v_r = +6.9 km/s)
     * across mu = 0, 1, 2 for both 1-hop (~23 us/s) and 2-hop transparent (~46 us/s),
     * including non-zero N_TA_offset, idle UlCtrl, continuous active UlCtrl, and continuous
     * full-slot UlData + active UlCtrl. Also checks stationary and approaching UL regression.
     */
    void RunRecedingLeoUlSlotLagAcrossNumerologiesCheck()
    {
        struct CaseSpec
        {
            const char* label;
            uint8_t mu;
            double radialVelMps;
            bool twoHop;
            Time duration;
            uint32_t nTaOffsetTc;
            bool activeUlCtrlEverySlot;
            bool activeUlDataEverySlot;
            Time maxErr;
        };

        const std::vector<CaseSpec> cases = {
            // 1-hop receding LEO (23 us/s > 8 us/s slack): buggy lag breaches normal CP in <= 0.31s
            {"1-hop receding LEO mu=0 idle UL (1.0 s)",
             0,
             +LEO_RADIAL_VEL_MPS,
             false,
             Seconds(1.0),
             0u,
             false,
             false,
             MaxBoundedSlotErrorForMu(0)},
            {"1-hop receding LEO mu=1 idle UL (0.5 s)",
             1,
             +LEO_RADIAL_VEL_MPS,
             false,
             Seconds(0.5),
             0u,
             false,
             false,
             MaxBoundedSlotErrorForMu(1)},
            {"1-hop receding LEO mu=2 idle UL (0.3 s)",
             2,
             +LEO_RADIAL_VEL_MPS,
             false,
             Seconds(0.3),
             0u,
             false,
             false,
             MaxBoundedSlotErrorForMu(2)},
            // 2-hop transparent receding LEO (46 us/s): buggy lag exceeds 1 sym & 50 us tolerance
            {"2-hop receding LEO mu=0 idle UL + N_TA_offset (2.5 s)",
             0,
             +LEO_RADIAL_VEL_MPS,
             true,
             Seconds(2.5),
             25600u,
             false,
             false,
             MaxBoundedSlotErrorForMu(0)},
            {"2-hop receding LEO mu=1 idle UL (1.2 s)",
             1,
             +LEO_RADIAL_VEL_MPS,
             true,
             Seconds(1.2),
             0u,
             false,
             false,
             MaxBoundedSlotErrorForMu(1)},
            {"2-hop receding LEO mu=2 idle UL (0.6 s)",
             2,
             +LEO_RADIAL_VEL_MPS,
             true,
             Seconds(0.6),
             0u,
             false,
             false,
             MaxBoundedSlotErrorForMu(2)},
            // Active UL CTRL every slot (guards against only omitting empty UlCtrl without fixing)
            {"2-hop receding LEO mu=1 active UlCtrl every slot (1.2 s)",
             1,
             +LEO_RADIAL_VEL_MPS,
             true,
             Seconds(1.2),
             0u,
             true,
             false,
             MaxBoundedSlotErrorForMu(1)},
            // Full-slot UL DATA (syms 0..12) + active UlCtrl (sym 13) every slot
            {"2-hop receding LEO mu=1 full-slot UlData+UlCtrl every slot (1.2 s)",
             1,
             +LEO_RADIAL_VEL_MPS,
             true,
             Seconds(1.2),
             0u,
             true,
             true,
             MaxBoundedSlotErrorForMu(1)},
            // Regression guards: stationary (0 m/s) and approaching (-6.9 km/s, expanding UL)
            {"Stationary LEO mu=1 idle UL regression (0.5 s)",
             1,
             0.0,
             false,
             Seconds(0.5),
             0u,
             false,
             false,
             NanoSeconds(2)},
            {"Approaching LEO mu=1 idle UL expanding-offset regression (0.5 s)",
             1,
             -LEO_RADIAL_VEL_MPS,
             true,
             Seconds(0.5),
             0u,
             false,
             false,
             MaxBoundedSlotErrorForMu(1)},
        };

        for (const auto& cfg : cases)
        {
            LeoPairedUePhyRig rig(cfg.mu,
                                  cfg.radialVelMps,
                                  cfg.twoHop,
                                  LEO_ALTITUDE_M,
                                  cfg.nTaOffsetTc,
                                  false,
                                  MicroSeconds(25),
                                  false,
                                  true);

            SlotLoopStats stats;
            uint32_t ulCtrlTxCount = 0;
            uint32_t ulDataTxCount = 0;

            rig.ulPhy->TraceConnectWithoutContext(
                "UePhyTxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](uint32_t* cnt,
                        SfnSf,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (msg && msg->GetMessageType() == NrControlMessage::SR)
                        {
                            ++(*cnt);
                        }
                    },
                    &ulCtrlTxCount));

            rig.ulSpecPhy->TraceConnectWithoutContext(
                "TxDataTrace",
                MakeBoundCallback(+[](uint32_t* cnt, Time) { ++(*cnt); }, &ulDataTxCount));

            rig.ulPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time now, Time lastStart) {
                const Time ideal = rig.IdealUlSlotStart(sfn, now);
                stats.Record(sfn, now, lastStart, ideal);
                if (cfg.activeUlCtrlEverySlot)
                {
                    Ptr<NrSRMessage> sr = Create<NrSRMessage>();
                    sr->SetRNTI(LeoPairedUePhyRig::UE_RNTI);
                    sr->SetSourceBwpArfcn(rig.ulPhy->DoGetArfcn());
                    rig.ulPhy->EncodeCtrlMsg(sr);
                }
                if (cfg.activeUlDataEverySlot)
                {
                    const SfnSf futSfn = sfn.GetFutureSfnSf(2);
                    SlotAllocInfo alloc(futSfn);
                    alloc.m_varTtiAllocInfo.emplace_back(
                        LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::UL,
                                                   DciInfoElementTdma::DATA,
                                                   0,
                                                   13,
                                                   256,
                                                   static_cast<uint8_t>(futSfn.Normalize() % 16),
                                                   rig.ulPhy->GetRbNum()));
                    rig.ulPhy->GetPhySapProvider()->SetSlotAllocInfo(alloc);
                    rig.QueueUlPdu(futSfn, 0, 256);
                }
            };

            Simulator::Stop(cfg.duration);
            Simulator::Run();

            const uint64_t expectedMinSlots =
                static_cast<uint64_t>(cfg.duration.GetTimeStep() /
                                      rig.ulPhy->GetSlotPeriod().GetTimeStep()) -
                2;
            NS_TEST_EXPECT_MSG_GT_OR_EQ(stats.slotCount,
                                        expectedMinSlots,
                                        cfg.label << ": UL slot loop must execute continuously");
            NS_TEST_EXPECT_MSG_EQ(stats.lastStartMismatch,
                                  0u,
                                  cfg.label << ": m_lastSlotStart must match SlotIndication time");
            NS_TEST_EXPECT_MSG_EQ(stats.skippedSlotCount,
                                  0u,
                                  cfg.label << ": UL slot loop must not skip slots");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                stats.maxAbsError,
                cfg.maxErr,
                cfg.label << ": UL slot lag must stay bounded within " << cfg.maxErr.As(Time::NS)
                          << " (observed maxAbsError=" << stats.maxAbsError.As(Time::US)
                          << ", finalSignedLag=" << stats.lastSignedLag.As(Time::US)
                          << ", TS 38.213 Sec. 4.2 / TS 38.133 Sec. 7.1A)");
            if (cfg.activeUlCtrlEverySlot)
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    ulCtrlTxCount,
                    expectedMinSlots - 2,
                    cfg.label << ": active UlCtrl must actually transmit on every UL slot");
            }
            if (cfg.activeUlDataEverySlot)
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    ulDataTxCount,
                    expectedMinSlots - 4,
                    cfg.label << ": active full-slot UlData must transmit without TX overlap "
                                 "drops");
            }
        }
    }

    /**
     * Sub-test 1B: Verify UL slot loop never hits T_slot lag and never skips UL slots or
     * orphans scheduled PUSCH, MSG3, and SRS allocations on a receding 600 km LEO:
     *  - 2-hop transparent mu = 2 over 7.5 s (~30,000 slots; buggy skip at ~6.57 s), with
     *    PUSCH + MSG3 + SRS scheduled on every slot across [5.8 s, 7.3 s].
     *  - 1-hop regenerative mu = 2 over 17.5 s (~70,000 slots; buggy skip at ~16.65 s).
     */
    void RunRecedingLeoUlSlotSkipAndOrphanedGrantsCheck()
    {
        // Case 1B-i: 2-hop transparent mu = 2 (T_slot = 250 us), 7.5 s with PUSCH + MSG3 + SRS.
        {
            LeoPairedUePhyRig rig(2,
                                  +LEO_RADIAL_VEL_MPS,
                                  true,
                                  LEO_ALTITUDE_M,
                                  0u,
                                  false,
                                  MicroSeconds(25),
                                  false,
                                  true);

            const Time symPeriod = rig.ulPhy->GetSymbolPeriod();
            const Time puschDur = symPeriod * 3 - NanoSeconds(2);
            const Time msg3Dur = symPeriod * 4 - NanoSeconds(2);

            SlotLoopStats stats;
            std::set<uint64_t> scheduledGrantSlots;
            std::set<uint64_t> txPuschSlots;
            std::set<uint64_t> txMsg3Slots;
            std::set<uint64_t> txSrsSlots;

            rig.ulSpecPhy->TraceConnectWithoutContext(
                "TxDataTrace",
                MakeBoundCallback(
                    +[](Ptr<InspectableLeoUePhy> phy,
                        Time expPuschDur,
                        Time expMsg3Dur,
                        std::set<uint64_t>* puschOut,
                        std::set<uint64_t>* msg3Out,
                        Time dur) {
                        const uint64_t slotIdx = phy->GetCurrentSfnSf().Normalize();
                        if (dur == expPuschDur)
                        {
                            puschOut->insert(slotIdx);
                        }
                        else if (dur == expMsg3Dur)
                        {
                            msg3Out->insert(slotIdx);
                        }
                    },
                    rig.ulPhy,
                    puschDur,
                    msg3Dur,
                    &txPuschSlots,
                    &txMsg3Slots));

            rig.ulPhy->TraceConnectWithoutContext(
                "UePhyTxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](std::set<uint64_t>* srsOut,
                        SfnSf sfn,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (msg && msg->GetMessageType() == NrControlMessage::SRS)
                        {
                            srsOut->insert(sfn.Normalize());
                        }
                    },
                    &txSrsSlots));

            rig.ulPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time now, Time lastStart) {
                stats.Record(sfn, now, lastStart, rig.IdealUlSlotStart(sfn, now));
                // Schedule PUSCH (syms 0..2), MSG3 (syms 4..7), and SRS (sym 12) in sfn + 4
                // across [5.8 s, 7.3 s], spanning the ~6.57 s T_slot-lag skip horizon.
                if (now >= Seconds(5.8) && now <= Seconds(7.3))
                {
                    const SfnSf targetSfn = sfn.GetFutureSfnSf(4);
                    const uint64_t targetIdx = targetSfn.Normalize();
                    if (scheduledGrantSlots.insert(targetIdx).second)
                    {
                        const uint32_t rbNum = rig.ulPhy->GetRbNum();
                        SlotAllocInfo alloc(targetSfn);
                        alloc.m_varTtiAllocInfo.emplace_back(
                            LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::UL,
                                                       DciInfoElementTdma::DATA,
                                                       0,
                                                       3,
                                                       256,
                                                       0,
                                                       rbNum));
                        alloc.m_varTtiAllocInfo.emplace_back(
                            LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::UL,
                                                       DciInfoElementTdma::MSG3,
                                                       4,
                                                       4,
                                                       128,
                                                       1,
                                                       rbNum));
                        alloc.m_varTtiAllocInfo.emplace_back(
                            LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::UL,
                                                       DciInfoElementTdma::SRS,
                                                       12,
                                                       1,
                                                       0,
                                                       2,
                                                       rbNum));
                        rig.ulPhy->GetPhySapProvider()->SetSlotAllocInfo(alloc);
                        rig.QueueUlPdu(targetSfn, 0, 256);
                        rig.QueueUlPdu(targetSfn, 4, 128);
                    }
                }
            };

            Simulator::Stop(Seconds(7.5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_GT_OR_EQ(stats.slotCount,
                                        29900u,
                                        "2-hop receding LEO mu=2 over 7.5 s must run ~30000 slots");
            NS_TEST_EXPECT_MSG_EQ(
                stats.skippedSlotCount,
                0u,
                "2-hop receding LEO mu=2 must not silently skip UL slots at T_slot lag "
                "(firstSkipSlot="
                    << stats.firstSkipSlot << ", maxAbsError=" << stats.maxAbsError.As(Time::US)
                    << ")");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                stats.maxAbsError,
                MaxBoundedSlotErrorForMu(2),
                "2-hop receding LEO mu=2 UL slot lag must stay bounded over 7.5 s");

            NS_TEST_ASSERT_MSG_GT(scheduledGrantSlots.size(),
                                  5000u,
                                  "Test must schedule PUSCH/MSG3/SRS across skip window");
            uint32_t orphanedPusch = 0;
            uint32_t orphanedMsg3 = 0;
            uint32_t orphanedSrs = 0;
            for (uint64_t targetIdx : scheduledGrantSlots)
            {
                if (txPuschSlots.count(targetIdx) == 0)
                {
                    ++orphanedPusch;
                }
                if (txMsg3Slots.count(targetIdx) == 0)
                {
                    ++orphanedMsg3;
                }
                if (txSrsSlots.count(targetIdx) == 0)
                {
                    ++orphanedSrs;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(orphanedPusch,
                                  0u,
                                  "Zero scheduled PUSCH grants may be orphaned by UL slot skips");
            NS_TEST_EXPECT_MSG_EQ(orphanedMsg3,
                                  0u,
                                  "Zero scheduled MSG3 grants may be orphaned by UL slot skips");
            NS_TEST_EXPECT_MSG_EQ(orphanedSrs,
                                  0u,
                                  "Zero scheduled SRS grants may be orphaned by UL slot skips");
        }

        // Case 1B-ii: 1-hop regenerative mu = 2 over 17.5 s (~70k slots; buggy skip at ~16.65 s).
        {
            LeoPairedUePhyRig rig(2,
                                  +LEO_RADIAL_VEL_MPS,
                                  false,
                                  LEO_ALTITUDE_M,
                                  0u,
                                  false,
                                  MicroSeconds(25),
                                  false,
                                  true);

            SlotLoopStats stats;
            rig.ulPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time now, Time lastStart) {
                stats.Record(sfn, now, lastStart, rig.IdealUlSlotStart(sfn, now));
            };

            Simulator::Stop(Seconds(17.5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                stats.slotCount,
                69900u,
                "1-hop receding LEO mu=2 over 17.5 s must run ~70000 slots");
            NS_TEST_EXPECT_MSG_EQ(
                stats.skippedSlotCount,
                0u,
                "1-hop receding LEO mu=2 must not silently skip UL slots over 17.5 s "
                "(firstSkipSlot="
                    << stats.firstSkipSlot << ", maxAbsError=" << stats.maxAbsError.As(Time::US)
                    << ")");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                stats.maxAbsError,
                MaxBoundedSlotErrorForMu(2),
                "1-hop receding LEO mu=2 UL slot lag must stay bounded over 17.5 s");
        }
    }

    /**
     * Sub-test 1C: Over-the-air gNB UL NrSpectrumPhy arrival timing and UL CTRL vs next-slot
     * UL DATA collision check on a 2-hop receding 600 km LEO (mu = 1, T_slot = 500 us,
     * T_sym = 35.714 us, normal CP = 2343.75 ns, MaxTaResidualTolerance = 50 us).
     * At t = 1.5 s (buggy lag ~57 us > 1 symbol and > 50 us tolerance), UE 1 transmits slot N
     * UL DATA (syms 0..11) + UL CTRL (sym 13) while synchronized UE 2 transmits slot N+1 UL DATA
     * (syms 0..11). Verifies UE 1 arrives within normal CP and UE 1's UL CTRL does not collide
     * with or get dropped against UE 2's slot-(N+1) UL DATA.
     */
    void RunRecedingLeoGnbUlArrivalLagAndCtrlDataCollisionCheck()
    {
        constexpr uint8_t MU = 1;
        constexpr uint16_t UE2_RNTI = 2;
        constexpr uint32_t TB_SIZE = 256;
        constexpr uint64_t PROBE_SLOT = 3000; // t_gNB = 1.500 s

        LeoPairedUePhyRig rig(MU,
                              +LEO_RADIAL_VEL_MPS,
                              true,
                              LEO_ALTITUDE_M,
                              0u,
                              false,
                              MicroSeconds(25),
                              false,
                              true);

        const Time slotPeriod = rig.ulPhy->GetSlotPeriod();
        const Time symPeriod = rig.ulPhy->GetSymbolPeriod();
        const Time normalCp = NanoSeconds(2343);
        const Time tGnbSlotN = slotPeriod * PROBE_SLOT;
        const Time tGnbSlotN1 = slotPeriod * (PROBE_SLOT + 1);
        const uint32_t rbNum = rig.ulPhy->GetRbNum();
        std::vector<int> allRbs(rbNum);
        std::iota(allRbs.begin(), allRbs.end(), 0);

        // Attach a real gNB UL NrSpectrumPhy and a synchronized UE 2 TX NrSpectrumPhy to ulChan.
        Ptr<NrGnbPhy> gnbStubPhy = CreateObject<NrGnbPhy>();
        gnbStubPhy->DoSetCellId(LeoPairedUePhyRig::CELL_ID);
        gnbStubPhy->SetBwpId(1);
        gnbStubPhy->SetAttribute("Numerology", UintegerValue(MU));

        Ptr<NrSpectrumPhy> gnbRxPhy = CreateObject<NrSpectrumPhy>();
        gnbRxPhy->SetIsGnb(true);
        gnbRxPhy->InstallPhy(gnbStubPhy);
        gnbRxPhy->SetMobility(rig.satMob);
        gnbRxPhy->SetChannel(rig.ulChan);
        gnbRxPhy->SetAntenna(CreateObject<UniformPlanarArray>());
        gnbRxPhy->SetDataErrorModelEnabled(true);
        gnbRxPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
        gnbRxPhy->SetAttribute("MaxTaResidualTolerance", TimeValue(MicroSeconds(50)));
        gnbRxPhy->AssignStreams(2);

        Ptr<SpectrumValue> noisePsd =
            NrSpectrumValueHelper::CreateNoisePowerSpectralDensity(5.0,
                                                                   rig.ulPhy->GetSpectrumModel());
        gnbRxPhy->SetNoisePowerSpectralDensity(noisePsd);

        Ptr<NrChunkProcessor> ulSinrProc = Create<NrChunkProcessor>();
        ulSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, gnbRxPhy));
        gnbRxPhy->AddDataSinrChunkProcessor(ulSinrProc);
        rig.ulChan->AddRx(gnbRxPhy);

        Ptr<NrGnbPhy> ue2StubPhy = CreateObject<NrGnbPhy>();
        ue2StubPhy->DoSetCellId(LeoPairedUePhyRig::CELL_ID);
        ue2StubPhy->SetBwpId(1);
        ue2StubPhy->SetAttribute("Numerology", UintegerValue(MU));

        Ptr<NrSpectrumPhy> ue2TxPhy = CreateObject<NrSpectrumPhy>();
        ue2TxPhy->SetIsGnb(false);
        ue2TxPhy->InstallPhy(ue2StubPhy);
        ue2TxPhy->SetMobility(rig.ueMob);
        ue2TxPhy->SetChannel(rig.ulChan);
        ue2TxPhy->SetAntenna(CreateObject<UniformPlanarArray>());
        Ptr<SpectrumValue> ue2Psd = NrSpectrumValueHelper::CreateTxPowerSpectralDensity(
            23.0,
            allRbs,
            rig.ulPhy->GetSpectrumModel(),
            NrSpectrumValueHelper::UNIFORM_POWER_ALLOCATION_USED);
        ue2TxPhy->SetTxPowerSpectralDensity(ue2Psd);

        // RAII teardown for local gNB RX and UE 2 TX objects before Simulator::Destroy() in ~rig.
        struct LocalCleanup
        {
            Ptr<NrSpectrumPhy>& gnbRx;
            Ptr<NrGnbPhy>& gnbStub;
            Ptr<NrSpectrumPhy>& ue2Tx;
            Ptr<NrGnbPhy>& ue2Stub;

            ~LocalCleanup()
            {
                Simulator::Destroy();
                if (gnbRx)
                {
                    gnbRx->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
                    gnbRx->SetPhyRxCtrlEndOkCallback(NrSpectrumPhy::NrPhyRxCtrlEndOkCallback());
                    gnbRx->SetPhyUlHarqFeedbackCallback(
                        NrSpectrumPhy::NrPhyUlHarqFeedbackCallback());
                    gnbRx->Dispose();
                    gnbRx = nullptr;
                }
                if (ue2Tx)
                {
                    ue2Tx->Dispose();
                    ue2Tx = nullptr;
                }
                if (gnbStub)
                {
                    gnbStub->Dispose();
                    gnbStub = nullptr;
                }
                if (ue2Stub)
                {
                    ue2Stub->Dispose();
                    ue2Stub = nullptr;
                }
            }
        } localCleanup{gnbRxPhy, gnbStubPhy, ue2TxPhy, ue2StubPhy};

        uint32_t ue1Decoded = 0;
        uint32_t ue2Decoded = 0;
        uint32_t ulHarqAcks = 0;
        uint32_t ulHarqNacks = 0;
        uint32_t gnbSrRxCount = 0;
        Time ue1DataArrTime = Time::Min();
        Time ue1CtrlEndArrTime = Time::Min();
        uint32_t dataRxTraceIdx = 0;

        gnbRxPhy->TraceConnectWithoutContext(
            "RxDataTrace",
            MakeBoundCallback(
                +[](uint32_t* idx,
                    Time* firstArr,
                    const SfnSf&,
                    Ptr<const SpectrumValue>,
                    const Time&,
                    uint16_t,
                    uint16_t) {
                    if (*idx == 0)
                    {
                        *firstArr = Simulator::Now();
                    }
                    ++(*idx);
                },
                &dataRxTraceIdx,
                &ue1DataArrTime));

        gnbRxPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](uint32_t* cnt1, uint32_t* cnt2, const Ptr<Packet>& pkt) {
                NrRadioBearerTag tag;
                if (pkt && pkt->PeekPacketTag(tag))
                {
                    if (tag.GetRnti() == LeoPairedUePhyRig::UE_RNTI)
                    {
                        ++(*cnt1);
                    }
                    else if (tag.GetRnti() == UE2_RNTI)
                    {
                        ++(*cnt2);
                    }
                }
            },
            &ue1Decoded,
            &ue2Decoded));

        gnbRxPhy->SetPhyUlHarqFeedbackCallback(MakeBoundCallback(
            +[](uint32_t* acks, uint32_t* nacks, const UlHarqInfo& info) {
                if (info.m_receptionStatus == UlHarqInfo::Ok)
                {
                    ++(*acks);
                }
                else
                {
                    ++(*nacks);
                }
            },
            &ulHarqAcks,
            &ulHarqNacks));

        gnbRxPhy->SetPhyRxCtrlEndOkCallback(
            [&](const std::list<Ptr<NrControlMessage>>& msgs, uint32_t) {
                for (const auto& msg : msgs)
                {
                    if (msg && msg->GetMessageType() == NrControlMessage::SR)
                    {
                        ++gnbSrRxCount;
                        ue1CtrlEndArrTime = Simulator::Now();
                    }
                }
            });

        // Queue UE 1 slot N PUSCH (syms 0..11) + UL CTRL (SR at sym 13).
        SfnSf sfnN(0, 0, 0, MU);
        sfnN.Add(static_cast<uint32_t>(PROBE_SLOT));
        SfnSf sfnN1 = sfnN.GetFutureSfnSf(1);

        rig.ulPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time, Time) {
            if (sfn.Normalize() == PROBE_SLOT - 2)
            {
                SlotAllocInfo alloc(sfnN);
                alloc.m_varTtiAllocInfo.emplace_back(
                    LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::UL,
                                               DciInfoElementTdma::DATA,
                                               0,
                                               12,
                                               TB_SIZE,
                                               0,
                                               rbNum));
                rig.ulPhy->GetPhySapProvider()->SetSlotAllocInfo(alloc);
                rig.QueueUlPdu(sfnN, 0, TB_SIZE);
            }
            else if (sfn.Normalize() == PROBE_SLOT)
            {
                Ptr<NrSRMessage> sr = Create<NrSRMessage>();
                sr->SetRNTI(LeoPairedUePhyRig::UE_RNTI);
                sr->SetSourceBwpArfcn(rig.ulPhy->DoGetArfcn());
                rig.ulPhy->EncodeCtrlMsg(sr);
            }
        };

        // Arm gNB ExpectedTb for UE 1 in slot N and UE 2 in slot N+1.
        Simulator::Schedule(tGnbSlotN - MicroSeconds(5), [&]() {
            gnbRxPhy->AddExpectedTb(ExpectedTb(1,
                                               TB_SIZE,
                                               LeoPairedUePhyRig::MCS,
                                               1,
                                               LeoPairedUePhyRig::UE_RNTI,
                                               allRbs,
                                               0,
                                               0,
                                               false,
                                               0,
                                               12,
                                               sfnN,
                                               false));
        });
        Simulator::Schedule(tGnbSlotN1 - MicroSeconds(5), [&]() {
            gnbRxPhy->AddExpectedTb(ExpectedTb(1,
                                               TB_SIZE,
                                               LeoPairedUePhyRig::MCS,
                                               1,
                                               UE2_RNTI,
                                               allRbs,
                                               0,
                                               0,
                                               false,
                                               0,
                                               12,
                                               sfnN1,
                                               false));
        });

        // Compute exact TX time for synchronized UE 2 so its slot N+1 PUSCH arrives at gNB at
        // exact tGnbSlotN1 + 1 ns: tp(t) = tp0 + rate * t => t_tx = (t_arr - tp0) / (1 + rate).
        const double tp0Sec = 2.0 * LEO_ALTITUDE_M / nr_ntn::SPEED_OF_LIGHT_MPS;
        const double rate = 2.0 * LEO_RADIAL_VEL_MPS / nr_ntn::SPEED_OF_LIGHT_MPS;
        const double ue2TxSec =
            ((tGnbSlotN1 + NanoSeconds(1)).GetSeconds() - tp0Sec) / (1.0 + rate);
        Simulator::Schedule(Seconds(ue2TxSec), [&]() {
            Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
            Ptr<Packet> pkt = Create<Packet>(TB_SIZE);
            pkt->AddPacketTag(NrRadioBearerTag(UE2_RNTI, LeoPairedUePhyRig::LCID, TB_SIZE));
            pb->AddPacket(pkt);

            auto dci2 = std::make_shared<DciInfoElementTdma>(UE2_RNTI,
                                                             DciInfoElementTdma::UL,
                                                             0,
                                                             12,
                                                             LeoPairedUePhyRig::MCS,
                                                             1,
                                                             nullptr,
                                                             TB_SIZE,
                                                             1,
                                                             0,
                                                             DciInfoElementTdma::DATA,
                                                             1,
                                                             0);
            dci2->m_rbgBitmask.assign(rbNum, true);
            std::list<Ptr<NrControlMessage>> emptyCtrl;
            ue2TxPhy->StartTxDataFrames(pb, emptyCtrl, dci2, symPeriod * 12 - NanoSeconds(2));
        });

        Simulator::Stop(tGnbSlotN1 + MilliSeconds(2));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_NE(ue1DataArrTime,
                              Time::Min(),
                              "gNB UL NrSpectrumPhy must receive UE 1 slot-N UL DATA");
        if (ue1DataArrTime != Time::Min())
        {
            const Time arrivalErr = AbsDiff(ue1DataArrTime, tGnbSlotN + NanoSeconds(1));
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                arrivalErr,
                normalCp,
                "UE 1 UL DATA arrival lag at gNB must stay inside mu=1 normal OFDM CP (2343 ns) "
                "under ideal TA (observed="
                    << arrivalErr.As(Time::US) << ", TS 38.211 Sec. 4.3.1 / TS 38.133 Sec. 7.1A)");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                arrivalErr,
                NanoSeconds(500),
                "UE 1 UL DATA arrival lag at gNB must stay tightly bounded (<= 500 ns)");
        }

        NS_TEST_EXPECT_MSG_EQ(
            gnbSrRxCount,
            1u,
            "UE 1 slot-N UL CTRL must arrive cleanly without colliding with or being dropped "
            "against synchronized UE 2 slot-(N+1) UL DATA at gNB NrSpectrumPhy");
        if (ue1CtrlEndArrTime != Time::Min())
        {
            const Time expectedCtrlEnd = tGnbSlotN + symPeriod * 14 - NanoSeconds(1);
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                AbsDiff(ue1CtrlEndArrTime, expectedCtrlEnd),
                NanoSeconds(500),
                "UE 1 slot-N UL CTRL must finish aligned to gNB slot-N boundary before slot N+1");
        }
        NS_TEST_EXPECT_MSG_EQ(ue1Decoded, 1u, "UE 1 slot-N UL DATA must decode cleanly at gNB");
        NS_TEST_EXPECT_MSG_EQ(
            ue2Decoded,
            1u,
            "Synchronized UE 2 slot-(N+1) UL DATA must decode cleanly without UL CTRL collision");
        NS_TEST_EXPECT_MSG_EQ(ulHarqAcks, 2u, "Both UE 1 and UE 2 UL TBs must ACK");
        NS_TEST_EXPECT_MSG_EQ(ulHarqNacks, 0u, "Zero UL HARQ NACKs expected");
    }

    /**
     * Sub-test 1D: Verify UL slot lag does not exceed 1 OFDM symbol and shift
     * NrUePhy::EnqueueDlHarqFeedback() one UL slot early (N + K1 - 1 instead of N + K1)
     * on receding 600 km LEO (tested on both 2-hop mu = 1 at t ~ 1.1 s and 1-hop mu = 2
     * at t ~ 1.4 s).
     */
    void RunRecedingLeoEnqueueDlHarqFeedbackSlotShiftCheck()
    {
        struct HarqCase
        {
            const char* label;
            uint8_t mu;
            bool twoHop;
            uint64_t dlSlotN;
            uint32_t k1Slots;
        };

        const std::vector<HarqCase> cases = {
            // 2-hop mu=1: T_sym = 35.714 us; at slot 2200 (~1.10 s), buggy lag ~41.8 us > 1 sym
            {"2-hop receding LEO mu=1 (t ~ 1.1 s)", 1, true, 2200u, 24u},
            // 1-hop mu=2: T_sym = 17.857 us; at slot 5600 (~1.40 s), buggy lag ~21.0 us > 1 sym
            {"1-hop receding LEO mu=2 (t ~ 1.4 s)", 2, false, 5600u, 24u},
        };

        for (const auto& cfg : cases)
        {
            constexpr uint8_t HARQ_PID = 5;
            LeoPairedUePhyRig rig(cfg.mu,
                                  +LEO_RADIAL_VEL_MPS,
                                  cfg.twoHop,
                                  LEO_ALTITUDE_M,
                                  0u,
                                  false,
                                  MicroSeconds(25),
                                  true,
                                  true);

            const Time symPeriod = rig.dlPhy->GetSymbolPeriod();
            const uint64_t expectedUlSlot = cfg.dlSlotN + cfg.k1Slots;

            struct RecordedHarqTx
            {
                SfnSf sfn;
                Time txTime;
                Time idealUlSlotStart;
                uint8_t harqPid{255};
            };
            std::vector<RecordedHarqTx> harqTxs;

            rig.ulPhy->TraceConnectWithoutContext(
                "UePhyTxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](std::vector<RecordedHarqTx>* out,
                        const LeoPairedUePhyRig* rigPtr,
                        SfnSf sfn,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (msg && msg->GetMessageType() == NrControlMessage::DL_HARQ)
                        {
                            auto h = ConstCast<NrDlHarqFeedbackMessage>(
                                DynamicCast<const NrDlHarqFeedbackMessage>(msg));
                            const Time txNow = Simulator::Now();
                            out->push_back({sfn,
                                            txNow,
                                            rigPtr->IdealUlSlotStart(sfn, txNow),
                                            h->GetDlHarqFeedback().m_harqProcessId});
                        }
                    },
                    &harqTxs,
                    &rig));

            // During DL slot N, deliver DL_DCI with K1 and invoke EnqueueDlHarqFeedback().
            rig.dlPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time now, Time) {
                if (sfn.Normalize() != cfg.dlSlotN)
                {
                    return;
                }
                auto dlDciElem = LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::DL,
                                                            DciInfoElementTdma::DATA,
                                                            1,
                                                            12,
                                                            256,
                                                            HARQ_PID,
                                                            rig.dlPhy->GetRbNum());
                Ptr<NrDlDciMessage> dlDci = Create<NrDlDciMessage>(dlDciElem);
                dlDci->SetSourceBwpArfcn(rig.dlPhy->DoGetArfcn());
                dlDci->SetKDelay(0);
                dlDci->SetK1Delay(cfg.k1Slots);

                // Deliver DL_DCI inside DlCtrl (sym 0), then enqueue HARQ feedback at sym 6.
                Simulator::Schedule(symPeriod / 2, [&, dlDci]() {
                    std::list<Ptr<NrControlMessage>> list{dlDci};
                    rig.ueDev->RouteIngoingCtrlMsgs(list, rig.dlPhy->DoGetArfcn());
                });
                Simulator::Schedule(symPeriod * 6, [&, now]() {
                    (void)now;
                    DlHarqInfo fb;
                    fb.m_rnti = LeoPairedUePhyRig::UE_RNTI;
                    fb.m_harqProcessId = HARQ_PID;
                    fb.m_bwpIndex = 0;
                    fb.m_harqStatus = DlHarqInfo::ACK;
                    rig.dlPhy->EnqueueDlHarqFeedback(fb);
                });
            };

            const Time stopTime =
                rig.dlPhy->GetSlotPeriod() * (expectedUlSlot + 10) + MilliSeconds(10);
            Simulator::Stop(stopTime);
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(harqTxs.size(),
                                  1u,
                                  cfg.label << ": UE UL PHY must transmit exactly one DL_HARQ");
            if (!harqTxs.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(harqTxs[0].harqPid,
                                      HARQ_PID,
                                      cfg.label << ": transmitted HARQ process ID must match");
                NS_TEST_EXPECT_MSG_EQ(
                    harqTxs[0].sfn.Normalize(),
                    expectedUlSlot,
                    cfg.label << ": EnqueueDlHarqFeedback must transmit in exact UL slot N + K1 ("
                              << expectedUlSlot << "), not shifted 1 slot early into N + K1 - 1 ("
                              << (expectedUlSlot - 1) << ") due to UL slot-loop lag");
                const Time idealHarqTx = harqTxs[0].idealUlSlotStart + symPeriod * 13;
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(harqTxs[0].txTime, idealHarqTx),
                    MaxBoundedSlotErrorForMu(cfg.mu),
                    cfg.label
                        << ": DL_HARQ PUCCH TX timestamp must align to ideal UL slot boundary");
            }
        }
    }

    /**
     * Sub-test 1E: Verify receding-LEO UL slot lag does not break conflict-free UE-side
     * Half-Duplex FDD (HD-FDD) reservations (3GPP TS 38.213 Sec. 11.1, 25 us switch guard).
     * Configures a 2-hop receding LEO (mu = 1, T_slot = 500 us) whose ideal UE wall-clock
     * gap between UL slot M end and DL slot D start at t ~ 1.5 s is ~45 us (> 25 us guard).
     * Today's ~57 us UL lag pushes UL slot M's UlCtrl past DL slot D start, breaking the
     * reservation and suppressing DL CTRL/DATA.
     */
    void RunRecedingLeoHdFddReservationPreservationCheck()
    {
        constexpr uint8_t MU = 1;
        constexpr uint32_t TB_SIZE = 256;
        constexpr uint64_t DL_SLOT_D = 3000; // t ~ 1.504 s
        const Time switchGuard = MicroSeconds(25);

        // Choose initial slant range near 600 km so that at t = 1.504 s (DL slot 3000),
        // 2 * Tp(t) mod 500 us ~ 45 us, giving a clean ~45 us (> 25 us guard) gap between
        // ideal UL slot M = D + 15 end and ideal DL slot D start.
        // At t = 1.504 s: z(t) = z0 + 6900 * 1.504 = z0 + 10377.6 m.
        // 2 * Tp = 4 * z(t) / c = 8.045 ms => z(t) = 602957.5 m => z0 = 592580.0 m.
        constexpr double TUNED_INITIAL_RANGE_M = 592580.0;

        LeoPairedUePhyRig rig(MU,
                              +LEO_RADIAL_VEL_MPS,
                              true,
                              TUNED_INITIAL_RANGE_M,
                              0u,
                              true,
                              switchGuard,
                              true,
                              true);

        const Time slotPeriod = rig.dlPhy->GetSlotPeriod();
        const Time symPeriod = rig.dlPhy->GetSymbolPeriod();
        const uint64_t ulSlotM = DL_SLOT_D + 15;

        uint32_t ulDataTxCount = 0;
        uint32_t ulHarqTxCount = 0;
        uint32_t dlDciRxCount = 0;
        uint32_t dlDeliveredPkts = 0;
        uint32_t dlHarqAckCount = 0;
        Time actualUlCtrlEnd = Time::Min();
        Time actualDlCtrlStart = Time::Min();
        Time measuredIdealGap = Time::Min();

        rig.ulSpecPhy->TraceConnectWithoutContext(
            "TxDataTrace",
            MakeBoundCallback(+[](uint32_t* cnt, Time) { ++(*cnt); }, &ulDataTxCount));

        rig.ulPhy->TraceConnectWithoutContext(
            "UePhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](uint32_t* cnt,
                    Time* ctrlEnd,
                    Time ctrlDur,
                    SfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (msg && msg->GetMessageType() == NrControlMessage::DL_HARQ)
                    {
                        ++(*cnt);
                        *ctrlEnd = Simulator::Now() + ctrlDur;
                    }
                },
                &ulHarqTxCount,
                &actualUlCtrlEnd,
                symPeriod - NanoSeconds(1)));

        rig.dlPhy->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](uint32_t* cnt,
                    Time* ctrlStart,
                    Time ctrlDur,
                    SfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (msg && msg->GetMessageType() == NrControlMessage::DL_DCI)
                    {
                        ++(*cnt);
                        *ctrlStart = Simulator::Now() - ctrlDur;
                    }
                },
                &dlDciRxCount,
                &actualDlCtrlStart,
                symPeriod - NanoSeconds(1)));

        rig.dlSpecPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](uint32_t* cnt, const Ptr<Packet>&) { ++(*cnt); },
            &dlDeliveredPkts));

        rig.dlSpecPhy->SetPhyDlHarqFeedbackCallback(MakeBoundCallback(
            +[](uint32_t* acks, const DlHarqInfo& info) {
                if (info.m_harqStatus == DlHarqInfo::ACK)
                {
                    ++(*acks);
                }
            },
            &dlHarqAckCount));

        // Schedule UL DATA (syms 0..11) + fixed-timing DL_HARQ in UL slot M.
        SfnSf sfnM(0, 0, 0, MU);
        sfnM.Add(static_cast<uint32_t>(ulSlotM));

        rig.ulPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time, Time) {
            if (sfn.Normalize() == ulSlotM - 2)
            {
                SlotAllocInfo alloc(sfnM);
                alloc.m_varTtiAllocInfo.emplace_back(
                    LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::UL,
                                               DciInfoElementTdma::DATA,
                                               0,
                                               12,
                                               TB_SIZE,
                                               0,
                                               rig.ulPhy->GetRbNum()));
                rig.ulPhy->GetPhySapProvider()->SetSlotAllocInfo(alloc);
                rig.QueueUlPdu(sfnM, 0, TB_SIZE);
            }
            else if (sfn.Normalize() == ulSlotM)
            {
                Ptr<NrDlHarqFeedbackMessage> harqMsg = Create<NrDlHarqFeedbackMessage>();
                harqMsg->SetSourceBwpArfcn(rig.ulPhy->DoGetArfcn());
                DlHarqInfo fb;
                fb.m_rnti = LeoPairedUePhyRig::UE_RNTI;
                fb.m_harqProcessId = 3;
                fb.m_bwpIndex = 0;
                fb.m_harqStatus = DlHarqInfo::ACK;
                harqMsg->SetDlHarqFeedback(fb);
                rig.ulPhy->EncodeCtrlMsg(harqMsg);
            }
        };

        // In DL slot D, verify ideal gap > switchGuard and deliver DL_DCI + DL DATA burst.
        rig.dlPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time now, Time) {
            if (sfn.Normalize() != DL_SLOT_D)
            {
                return;
            }
            const Time idealDlStart = rig.IdealDlSlotStart(sfn);
            const Time idealUlMEnd = rig.IdealUlSlotStart(sfnM, now) + slotPeriod;
            measuredIdealGap = idealDlStart - idealUlMEnd;

            auto dlDciElem = LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::DL,
                                                        DciInfoElementTdma::DATA,
                                                        1,
                                                        12,
                                                        TB_SIZE,
                                                        4,
                                                        rig.dlPhy->GetRbNum());
            Ptr<NrDlDciMessage> dlDci = Create<NrDlDciMessage>(dlDciElem);
            dlDci->SetSourceBwpArfcn(rig.dlPhy->DoGetArfcn());
            dlDci->SetKDelay(0);
            dlDci->SetK1Delay(24);

            // Deliver DL_DCI at end of DL CTRL sym 0, then DL DATA at sym 1 (+1 us margin).
            Simulator::Schedule(symPeriod - NanoSeconds(1), [&, dlDci]() {
                std::list<Ptr<NrControlMessage>> list{dlDci};
                rig.ueDev->RouteIngoingCtrlMsgs(list, rig.dlPhy->DoGetArfcn());
            });
            auto dlDataParams =
                rig.MakeDlDataParams(symPeriod * 12 - MicroSeconds(2), TB_SIZE);
            Simulator::Schedule(symPeriod + MicroSeconds(1),
                                [specPhy = rig.dlSpecPhy, dlDataParams]() {
                                    specPhy->StartRx(dlDataParams);
                                });
        };

        Simulator::Stop(slotPeriod * (DL_SLOT_D + 20) + MilliSeconds(10));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT_OR_EQ(measuredIdealGap,
                                    MicroSeconds(35),
                                    "Test setup must provide >= 35 us ideal HD-FDD gap "
                                    "(> 25 us switch guard)");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(measuredIdealGap,
                                    MicroSeconds(55),
                                    "Test setup must place ideal HD-FDD gap in [35 us, 55 us]");
        NS_TEST_EXPECT_MSG_EQ(
            ulDataTxCount,
            1u,
            "Conflict-free HD-FDD UL DATA in slot M must transmit without false conflict");
        NS_TEST_EXPECT_MSG_EQ(
            ulHarqTxCount,
            1u,
            "Conflict-free HD-FDD fixed-timing UL CTRL in slot M must transmit without drop");
        NS_TEST_EXPECT_MSG_EQ(
            dlDciRxCount,
            1u,
            "Conflict-free HD-FDD DL_DCI in slot D must not be suppressed by lagged UL slot M");
        NS_TEST_EXPECT_MSG_EQ(
            dlDeliveredPkts,
            1u,
            "Conflict-free HD-FDD DL DATA in slot D must decode cleanly without UL lag overlap");
        NS_TEST_EXPECT_MSG_EQ(dlHarqAckCount, 1u, "HD-FDD DL DATA TB must ACK");
        if (actualUlCtrlEnd != Time::Min() && actualDlCtrlStart != Time::Min())
        {
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                actualUlCtrlEnd + switchGuard,
                actualDlCtrlStart,
                "Actual UE UL CTRL end + 25 us HD-FDD switch guard must precede DL slot D start "
                "(TS 38.213 Sec. 11.1)");
        }
    }

    /**
     * Sub-test 1F: Symmetric approaching 600 km LEO (v_r = -6.9 km/s) under continuous
     * full-slot DL traffic (DlCtrl sym 0 + DlData syms 1..13 on every slot).
     * Verifies EndVarTti(DlData) does not accumulate unbounded DL slot lag:
     *  - On both 2-hop transparent (0.65 s, mu = 2) and 1-hop regenerative (1.40 s, mu = 2),
     *    RouteIngoingCtrlMsgs() stamps exact RxSfnSf = N (NOT stale N - 1) on UL_DCI and RAR,
     *    and UE UL PHY executes the scheduled PUSCH and MSG3 grants in exact UL slots
     *    N + K2 and N + K2 + 1 (not 1 slot early).
     *  - Over 7.5 s of continuous full-slot DL traffic (2-hop mu = 2, ~30,000 slots), DL slot
     *    loop never skips a DL slot and stays bounded within MaxBoundedSlotErrorForMu(2).
     */
    void RunApproachingLeoFullSlotDlTrafficLagAndStaleRxSfnSfCheck()
    {
        struct DlStaleRxCase
        {
            const char* label;
            bool twoHop;
            uint64_t probeSlotN;
            uint32_t k2Delay;
            Time simStop;
        };

        // At mu = 2 (T_slot = 250 us, T_sym = 17.857 us):
        //  - 2-hop approaching LEO (-46 us/s -> +38 us/s lag): > 1 sym at ~0.47 s (slot 1880).
        //    2-hop RTT is ~8 ms (~32 slots), so K2 = 40 slots covers RTT + scheduling margin.
        //  - 1-hop approaching LEO (-23 us/s -> +15 us/s lag): > 1 sym at ~1.19 s (slot 4760).
        const std::vector<DlStaleRxCase> cases = {
            {"2-hop approaching LEO mu=2 continuous full-slot DL (probe slot 2400)",
             true,
             2400u,
             40u,
             MilliSeconds(650)},
            {"1-hop approaching LEO mu=2 continuous full-slot DL (probe slot 5400)",
             false,
             5400u,
             40u,
             MilliSeconds(1400)},
        };

        for (const auto& cfg : cases)
        {
            constexpr uint8_t MU = 2;
            constexpr uint8_t PROBE_RAP_ID = 19;
            constexpr uint32_t PUSCH_TBS = 256;
            constexpr uint32_t MSG3_TBS = 128;

            LeoPairedUePhyRig rig(MU,
                                  -LEO_RADIAL_VEL_MPS,
                                  cfg.twoHop,
                                  LEO_ALTITUDE_M,
                                  0u,
                                  false,
                                  MicroSeconds(25),
                                  true,
                                  true);

            const Time slotPeriod = rig.dlPhy->GetSlotPeriod();
            const Time symPeriod = rig.dlPhy->GetSymbolPeriod();
            const Time puschDur = symPeriod * 3 - NanoSeconds(2);
            const Time msg3Dur = symPeriod * 4 - NanoSeconds(2);
            const uint32_t dlRbs = rig.dlPhy->GetRbNum();
            const uint32_t ulRbs = rig.ulPhy->GetRbNum();
            const uint32_t dlArfcn = rig.dlPhy->DoGetArfcn();
            const uint32_t ulArfcn = rig.ulPhy->DoGetArfcn();

            SlotLoopStats dlStats;
            bool gotUlDci = false;
            bool ulDciHasRxSfn = false;
            SfnSf ulDciRxSfn;
            bool gotRar = false;
            bool rarHasRxSfn = false;
            SfnSf rarRxSfn;
            std::vector<uint64_t> txPuschSlots;
            std::vector<uint64_t> txMsg3Slots;

            rig.ulPhy->TraceConnectWithoutContext(
                "UePhyRxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](bool* seenDci,
                        bool* dciHasSfn,
                        SfnSf* dciSfn,
                        bool* seenRar,
                        bool* rarHasSfn,
                        SfnSf* rSfn,
                        SfnSf,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (!msg)
                        {
                            return;
                        }
                        if (msg->GetMessageType() == NrControlMessage::UL_DCI)
                        {
                            *seenDci = true;
                            *dciHasSfn = msg->HasRxSfnSf();
                            if (*dciHasSfn)
                            {
                                *dciSfn = msg->GetRxSfnSf();
                            }
                        }
                        else if (msg->GetMessageType() == NrControlMessage::RAR)
                        {
                            *seenRar = true;
                            *rarHasSfn = msg->HasRxSfnSf();
                            if (*rarHasSfn)
                            {
                                *rSfn = msg->GetRxSfnSf();
                            }
                        }
                    },
                    &gotUlDci,
                    &ulDciHasRxSfn,
                    &ulDciRxSfn,
                    &gotRar,
                    &rarHasRxSfn,
                    &rarRxSfn));

            rig.ulSpecPhy->TraceConnectWithoutContext(
                "TxDataTrace",
                MakeBoundCallback(
                    +[](Ptr<InspectableLeoUePhy> phy,
                        Time expPuschDur,
                        Time expMsg3Dur,
                        std::vector<uint64_t>* puschOut,
                        std::vector<uint64_t>* msg3Out,
                        Time dur) {
                        const uint64_t slotIdx = phy->GetCurrentSfnSf().Normalize();
                        if (dur == expPuschDur)
                        {
                            puschOut->push_back(slotIdx);
                        }
                        else if (dur == expMsg3Dur)
                        {
                            msg3Out->push_back(slotIdx);
                        }
                    },
                    rig.ulPhy,
                    puschDur,
                    msg3Dur,
                    &txPuschSlots,
                    &txMsg3Slots));

            // Feed continuous full-slot DL DATA (symStart = 1, numSym = 13) on every DL slot so
            // EndVarTti(DlData) fires at symbol 14 on both buggy and fixed code.
            rig.dlPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time now, Time lastStart) {
                dlStats.Record(sfn, now, lastStart, rig.IdealDlSlotStart(sfn));

                auto dlDataDci = LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::DL,
                                                            DciInfoElementTdma::DATA,
                                                            1,
                                                            13,
                                                            256,
                                                            static_cast<uint8_t>(sfn.Normalize() %
                                                                                 16),
                                                            dlRbs);
                Ptr<NrDlDciMessage> dlDciMsg = Create<NrDlDciMessage>(dlDataDci);
                dlDciMsg->SetSourceBwpArfcn(dlArfcn);
                dlDciMsg->SetKDelay(0);
                dlDciMsg->SetK1Delay(cfg.k2Delay);
                Simulator::Schedule(symPeriod / 2, [&, dlDciMsg]() {
                    std::list<Ptr<NrControlMessage>> list{dlDciMsg};
                    rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
                });
            };

            // Arm RACH preamble on UL PHY shortly before probe DL slot N, and pre-stage MAC PDUs
            // for both the expected (N + K2) and buggy stale (N - 1 + K2) UL slots so we observe
            // the exact slot where UE UL PHY executes the PUSCH and MSG3 grants.
            const double hopScale = cfg.twoHop ? 2.0 : 1.0;
            const double tp0Sec = hopScale * LEO_ALTITUDE_M / nr_ntn::SPEED_OF_LIGHT_MPS;
            const double rate = hopScale * (-LEO_RADIAL_VEL_MPS) / nr_ntn::SPEED_OF_LIGHT_MPS;
            const Time tGnbProbeN = slotPeriod * cfg.probeSlotN;
            const Time tpAtGnbProbeN = Seconds(tp0Sec + rate * tGnbProbeN.GetSeconds());
            // Exact physical arrival end of gNB slot N DL CTRL (sym 0, duration T_sym - 1 ns).
            const Time probeCtrlRxEnd = tGnbProbeN + tpAtGnbProbeN + symPeriod - NanoSeconds(1);

            Simulator::Schedule(probeCtrlRxEnd - MilliSeconds(5), [&]() {
                rig.ulPhy->GetPhySapProvider()->SendRachPreamble(PROBE_RAP_ID, 0);
                for (uint64_t slotIdx :
                     {cfg.probeSlotN + cfg.k2Delay - 1, cfg.probeSlotN + cfg.k2Delay})
                {
                    SfnSf s(0, 0, 0, MU);
                    s.Add(static_cast<uint32_t>(slotIdx));
                    rig.QueueUlPdu(s, 0, PUSCH_TBS);
                }
                for (uint64_t slotIdx :
                     {cfg.probeSlotN + cfg.k2Delay, cfg.probeSlotN + cfg.k2Delay + 1})
                {
                    SfnSf s(0, 0, 0, MU);
                    s.Add(static_cast<uint32_t>(slotIdx));
                    rig.QueueUlPdu(s, 4, MSG3_TBS);
                }
            });

            Simulator::Schedule(probeCtrlRxEnd, [&]() {
                auto ulDataDci = LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::UL,
                                                            DciInfoElementTdma::DATA,
                                                            0,
                                                            3,
                                                            PUSCH_TBS,
                                                            0,
                                                            ulRbs);
                Ptr<NrUlDciMessage> ulDciMsg = Create<NrUlDciMessage>(ulDataDci);
                ulDciMsg->SetSourceBwpArfcn(ulArfcn);
                ulDciMsg->SetKDelay(cfg.k2Delay);

                auto msg3Dci = LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::UL,
                                                          DciInfoElementTdma::MSG3,
                                                          4,
                                                          4,
                                                          MSG3_TBS,
                                                          1,
                                                          ulRbs);
                Ptr<NrRarMessage> rarMsg = Create<NrRarMessage>();
                rarMsg->SetSourceBwpArfcn(ulArfcn);
                rarMsg->SetRaRnti(1);
                NrRarMessage::Rar rarEntry;
                rarEntry.rapId = PROBE_RAP_ID;
                rarEntry.rarPayload.raPreambleId = PROBE_RAP_ID;
                rarEntry.rarPayload.k2Delay = cfg.k2Delay + 1;
                rarEntry.rarPayload.ulMsg3Dci = msg3Dci;
                rarEntry.rarPayload.hasTimingAdvanceCommand = false;
                rarMsg->AddRar(rarEntry);

                std::list<Ptr<NrControlMessage>> ctrlList{ulDciMsg, rarMsg};
                rig.ueDev->RouteIngoingCtrlMsgs(ctrlList, dlArfcn);
            });

            Simulator::Stop(cfg.simStop);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dlStats.skippedSlotCount,
                                  0u,
                                  cfg.label << ": DL slot loop must not skip slots");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                dlStats.maxAbsError,
                MaxBoundedSlotErrorForMu(MU),
                cfg.label << ": continuous full-slot DL traffic must not accumulate DL slot lag "
                             "(observed maxAbsError="
                          << dlStats.maxAbsError.As(Time::US) << ")");

            NS_TEST_ASSERT_MSG_EQ(gotUlDci, true, cfg.label << ": UL PHY must receive UL_DCI");
            NS_TEST_EXPECT_MSG_EQ(ulDciHasRxSfn,
                                  true,
                                  cfg.label << ": RouteIngoingCtrlMsgs must stamp RxSfnSf on "
                                               "UL_DCI");
            if (ulDciHasRxSfn)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    ulDciRxSfn.Normalize(),
                    cfg.probeSlotN,
                    cfg.label << ": RouteIngoingCtrlMsgs must stamp exact RxSfnSf = N ("
                              << cfg.probeSlotN << ") on UL_DCI, not stale N - 1 ("
                              << (cfg.probeSlotN - 1) << ")");
            }

            NS_TEST_ASSERT_MSG_EQ(gotRar, true, cfg.label << ": UL PHY must receive RAR");
            NS_TEST_EXPECT_MSG_EQ(rarHasRxSfn,
                                  true,
                                  cfg.label << ": RouteIngoingCtrlMsgs must stamp RxSfnSf on RAR");
            if (rarHasRxSfn)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rarRxSfn.Normalize(),
                    cfg.probeSlotN,
                    cfg.label << ": RouteIngoingCtrlMsgs must stamp exact RxSfnSf = N ("
                              << cfg.probeSlotN << ") on RAR, not stale N - 1 ("
                              << (cfg.probeSlotN - 1) << ")");
            }

            NS_TEST_ASSERT_MSG_EQ(txPuschSlots.size(),
                                  1u,
                                  cfg.label << ": UE UL PHY must transmit scheduled PUSCH");
            if (!txPuschSlots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txPuschSlots[0],
                                      cfg.probeSlotN + cfg.k2Delay,
                                      cfg.label << ": UL_DCI PUSCH must execute on exact UL slot "
                                                   "N + K2 (not shifted early by stale RxSfnSf)");
            }

            NS_TEST_ASSERT_MSG_EQ(txMsg3Slots.size(),
                                  1u,
                                  cfg.label << ": UE UL PHY must transmit scheduled RAR MSG3");
            if (!txMsg3Slots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txMsg3Slots[0],
                                      cfg.probeSlotN + cfg.k2Delay + 1,
                                      cfg.label << ": RAR MSG3 must execute on exact UL slot "
                                                   "N + K2 + 1 (not shifted early by stale "
                                                   "RxSfnSf)");
            }
        }

        // Long-horizon DL slot-skip guard: 2-hop approaching LEO mu = 2 over 7.5 s (~30,000 slots)
        // under continuous full-slot DL DATA (buggy code hits T_slot lag and skips a DL slot at
        // ~6.57 s).
        {
            constexpr uint8_t MU = 2;
            LeoPairedUePhyRig rig(MU,
                                  -LEO_RADIAL_VEL_MPS,
                                  true,
                                  LEO_ALTITUDE_M,
                                  0u,
                                  false,
                                  MicroSeconds(25),
                                  true,
                                  false);

            const Time symPeriod = rig.dlPhy->GetSymbolPeriod();
            const uint32_t dlRbs = rig.dlPhy->GetRbNum();
            const uint32_t dlArfcn = rig.dlPhy->DoGetArfcn();
            SlotLoopStats dlStats;

            rig.dlPhySapUser.onSlotIndication = [&](const SfnSf& sfn, Time now, Time lastStart) {
                dlStats.Record(sfn, now, lastStart, rig.IdealDlSlotStart(sfn));
                auto dlDataDci = LeoPairedUePhyRig::MakeDci(DciInfoElementTdma::DL,
                                                            DciInfoElementTdma::DATA,
                                                            1,
                                                            13,
                                                            256,
                                                            static_cast<uint8_t>(sfn.Normalize() %
                                                                                 16),
                                                            dlRbs);
                Ptr<NrDlDciMessage> dlDciMsg = Create<NrDlDciMessage>(dlDataDci);
                dlDciMsg->SetSourceBwpArfcn(dlArfcn);
                dlDciMsg->SetKDelay(0);
                dlDciMsg->SetK1Delay(24);
                Simulator::Schedule(symPeriod / 2, [&, dlDciMsg]() {
                    std::list<Ptr<NrControlMessage>> list{dlDciMsg};
                    rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
                });
            };

            Simulator::Stop(Seconds(7.5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlStats.slotCount,
                29900u,
                "2-hop approaching LEO mu=2 continuous DL over 7.5 s must run ~30000 slots");
            NS_TEST_EXPECT_MSG_EQ(
                dlStats.skippedSlotCount,
                0u,
                "2-hop approaching LEO mu=2 continuous full-slot DL must not skip DL slots "
                "(firstSkipSlot="
                    << dlStats.firstSkipSlot << ", maxAbsError=" << dlStats.maxAbsError.As(Time::US)
                    << ")");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                dlStats.maxAbsError,
                MaxBoundedSlotErrorForMu(MU),
                "2-hop approaching LEO mu=2 continuous full-slot DL lag must stay bounded over "
                "7.5 s");
        }
    }

    void DoRun() override
    {
        RunRecedingLeoUlSlotLagAcrossNumerologiesCheck();
        RunRecedingLeoUlSlotSkipAndOrphanedGrantsCheck();
        RunRecedingLeoGnbUlArrivalLagAndCtrlDataCollisionCheck();
        RunRecedingLeoEnqueueDlHarqFeedbackSlotShiftCheck();
        RunRecedingLeoHdFddReservationPreservationCheck();
        RunApproachingLeoFullSlotDlTrafficLagAndStaleRxSfnSfCheck();
    }
};

/**
 * @ingroup tests
 * @brief Full-stack end-to-end receding-LEO 600 km test verifying NrGnbPhy + NrSpectrumPhy +
 *        NrUePhy under continuous UL timeline contraction (LeoCircularOrbitMobilityModel starting
 *        at argument of latitude +10 deg receding from ground UE at (0, 0) at ~6.5-6.8 km/s)
 *        with Real RRC, strict normal-CP MaxTaResidualTolerance, and bidirectional UDP traffic
 *        across S-band mu = 0 and Ka-band mu = 2
 *        (3GPP TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2, TS 38.133 Sec. 7.1A).
 */
class NrNtnRecedingLeoEndToEndTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnRecedingLeoEndToEndTestCase()
        : TestCase("Verify full-stack receding 600 km LEO S-band mu = 0 and Ka-band mu = 2 "
                   "Real-RRC UL timing stays within normal OFDM CP per TS 38.211 Sec. 4.3.1, "
                   "TS 38.213 Sec. 4.2, and TS 38.133 Sec. 7.1A")
    {
    }

  private:
    /**
     * @brief Captured UL CTRL transmission alignment statistics during the full-stack run.
     */
    struct UlTimingAudit
    {
        uint32_t ulCtrlSamples{0};           ///< Number of UE UL CTRL TX samples inspected
        Time maxUlCtrlTxLag{Seconds(0)};     ///< Max |t_tx - (n * T_slot + Tp - TA + 13 * T_sym)|
        Time lastUlCtrlTxLag{Seconds(0)};    ///< Final observed UL CTRL TX error
        uint32_t gnbUlCtrlSamples{0};        ///< Number of gNB UL CTRL RX samples inspected
        Time maxGnbUlCtrlArrErr{Seconds(0)}; ///< Max |t_rx_end - (ueSlot*T_slot + 14*T_sym - 1ns)|
        std::map<const NrControlMessage*, uint64_t> txSlotByMsg; ///< In-flight UE TX slot by ptr
        Time firstDlRxTime{Seconds(0)};      ///< First DL UDP packet RX timestamp
        Time firstUlRxTime{Seconds(0)};      ///< First UL UDP packet RX timestamp
    };

    /**
     * Compute absolute difference between two ns-3 Time values.
     *
     * @param a First timestamp.
     * @param b Second timestamp.
     * @return Non-negative |a - b|.
     */
    static Time AbsDiff(Time a, Time b)
    {
        return (a >= b) ? (a - b) : (b - a);
    }

    /**
     * Run one full-stack receding 600 km LEO scenario and audit UE/gNB UL CTRL alignment and
     * bidirectional UDP delivery.
     *
     * @param label Descriptive label for assertion diagnostics.
     * @param freqDlHz Downlink carrier frequency in Hz.
     * @param freqUlHz Uplink carrier frequency in Hz.
     * @param bwHz Carrier bandwidth in Hz.
     * @param numerology 3GPP NR numerology mu (0..2).
     */
    void RunRecedingLeoScenario(const std::string& label,
                                double freqDlHz,
                                double freqUlHz,
                                double bwHz,
                                uint8_t numerology)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        UlTimingAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;

        // 1. Receding LEO 600 km satellite: starts at argument of latitude +10 deg on a 53 deg
        //    inclined orbit, moving away from ground UE at (0, 0) at ~6.6 km/s (~22 us/s).
        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<LeoCircularOrbitMobilityModel> satMob = CreateObject<LeoCircularOrbitMobilityModel>();
        satMob->SetAttribute("Altitude", DoubleValue(600.0));
        satMob->SetAttribute("Inclination", DoubleValue(53.0));
        satMob->SetAttribute("Resolution", TimeValue(Seconds(0)));
        satMob->SetAttribute("EarthRotationPeriod",
                             TimeValue(Seconds(nr_ntn::SIDEREAL_DAY_SECONDS)));
        satNodes.Get(0)->AggregateObject(satMob);
        satMob->SetPosition(Vector(0.0, 10.0, 0.0));

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        const Time initialOneWay = delayModel->GetDelay(satMob, ueMob);
        // Reserve K_offset headroom for the increasing slant range over the ~1.4 s receding pass.
        const Time maxRtt = (initialOneWay + MicroSeconds(500)) * 2;
        const Time slotPeriod = MilliSeconds(1) / (1U << numerology);
        const Time symPeriod = slotPeriod / 14;
        const Time normalCp = NanoSeconds(4700 / (1U << numerology));
        const uint32_t kOffsetSlots =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt, slotPeriod, 4);
        const uint32_t harqTimeoutSlots = kOffsetSlots + 32;

        // 2. Paired FDD bands with real ConstantSpeedPropagationDelayModel
        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(freqDlHz, bwHz, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(freqUlHz, bwHz, 1));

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
        gnbDlPhy->SetAttribute("Numerology", UintegerValue(numerology));
        gnbDlPhy->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbDlPhy->SetTxPower(46.0);

        gnbUlPhy->SetAttribute("Numerology", UintegerValue(numerology));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbUlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbUlPhy->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance", TimeValue(normalCp));

        Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 0);
        Ptr<NrUePhy> ueUlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 1);
        ueDlPhy->SetTxPower(45.0);
        ueUlPhy->SetTxPower(45.0);

        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satMob);
        ta->SetPropagationDelayModel(delayModel);
        ueDlPhy->SetNtnTimingAdvance(ta);
        ueUlPhy->SetNtnTimingAdvance(ta);

        ueUlPhy->TraceConnectWithoutContext(
            "UePhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](UlTimingAudit* st,
                    Ptr<NrNtnTimingAdvance> ntnTa,
                    uint8_t mu,
                    Time sp,
                    Time symP,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg || msg->GetMessageType() == NrControlMessage::SRS ||
                        sfn.GetNumerology() != mu)
                    {
                        return;
                    }
                    const Time now = Simulator::Now();
                    const Time offset = ntnTa->GetTrueOneWayDelay() - ntnTa->GetTotalTa(now);
                    const Time expectedTx = (sp * sfn.Normalize()) + offset + (symP * 13);
                    const Time err = AbsDiff(now, expectedTx);
                    st->txSlotByMsg[PeekPointer(msg)] = sfn.Normalize();
                    ++st->ulCtrlSamples;
                    st->lastUlCtrlTxLag = err;
                    if (err > st->maxUlCtrlTxLag)
                    {
                        st->maxUlCtrlTxLag = err;
                    }
                },
                &audit,
                ta,
                numerology,
                slotPeriod,
                symPeriod));

        gnbUlPhy->TraceConnectWithoutContext(
            "GnbPhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](UlTimingAudit* st,
                    uint8_t mu,
                    Time sp,
                    Time symP,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg || msg->GetMessageType() == NrControlMessage::SRS ||
                        sfn.GetNumerology() != mu)
                    {
                        return;
                    }
                    auto it = st->txSlotByMsg.find(PeekPointer(msg));
                    if (it == st->txSlotByMsg.end())
                    {
                        return;
                    }
                    const uint64_t ueTxSlot = it->second;
                    st->txSlotByMsg.erase(it);
                    const Time now = Simulator::Now();
                    const Time expectedEnd = (sp * ueTxSlot) + (symP * 14) - NanoSeconds(1);
                    const Time err = AbsDiff(now, expectedEnd);
                    ++st->gnbUlCtrlSamples;
                    if (err > st->maxGnbUlCtrlArrErr)
                    {
                        st->maxGnbUlCtrlArrErr = err;
                    }
                },
                &audit,
                numerology,
                slotPeriod,
                symPeriod));

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("100Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ueIpIfaces = epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        const Time appStart = maxRtt * 4 + MilliSeconds(400);
        const Time simStop = appStart + maxRtt * 4 + MilliSeconds(900);
        constexpr uint32_t dlNumPackets = 8;
        constexpr uint32_t dlPktSize = 500;
        const Time dlPktInterval = MilliSeconds(40);
        constexpr uint32_t ulNumPackets = 8;
        constexpr uint32_t ulPktSize = 500;
        const Time ulPktInterval = MilliSeconds(40);

        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 2200));
        ApplicationContainer dlServerApps = dlSink.Install(ueNodes.Get(0));
        UdpClientHelper dlClient(ueIpIfaces.GetAddress(0), 2200);
        dlClient.SetAttribute("MaxPackets", UintegerValue(dlNumPackets));
        dlClient.SetAttribute("PacketSize", UintegerValue(dlPktSize));
        dlClient.SetAttribute("Interval", TimeValue(dlPktInterval));
        ApplicationContainer dlClientApps = dlClient.Install(remoteHost);

        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 3200));
        ApplicationContainer ulServerApps = ulSink.Install(remoteHost);
        UdpClientHelper ulClient(remoteHostAddr, 3200);
        ulClient.SetAttribute("MaxPackets", UintegerValue(ulNumPackets));
        ulClient.SetAttribute("PacketSize", UintegerValue(ulPktSize));
        ulClient.SetAttribute("Interval", TimeValue(ulPktInterval));
        ApplicationContainer ulClientApps = ulClient.Install(ueNodes.Get(0));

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
                    &audit.firstDlRxTime));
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
                    &audit.firstUlRxTime));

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
        NS_TEST_ASSERT_MSG_GT(finalOneWay,
                              initialOneWay,
                              label << ": Receding LEO propagation delay must strictly increase");
        const double recedingRateSecPerSec =
            (finalOneWay - initialOneWay).GetSeconds() / simStop.GetSeconds();
        NS_TEST_ASSERT_MSG_GT(recedingRateSecPerSec,
                              1.5e-5,
                              label << ": Receding LEO delay expansion rate must exceed 15 us/s");

        NS_TEST_EXPECT_MSG_GT(audit.ulCtrlSamples,
                              10u,
                              label << ": Receding-LEO run must produce UL CTRL samples");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            audit.maxUlCtrlTxLag,
            normalCp,
            label << ": Full-stack receding-LEO UE UL CTRL TX lag must stay inside normal OFDM CP "
                     "(observed maxUlCtrlTxLag="
                  << audit.maxUlCtrlTxLag.As(Time::US)
                  << ", normalCp=" << normalCp.As(Time::US) << ")");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            audit.maxUlCtrlTxLag,
            NanoSeconds(500),
            label << ": Full-stack receding-LEO UE UL CTRL TX lag must stay bounded <= 500 ns");

        NS_TEST_EXPECT_MSG_GT(audit.gnbUlCtrlSamples,
                              10u,
                              label << ": gNB UL PHY must receive UL CTRL frames throughout pass");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            audit.maxGnbUlCtrlArrErr,
            normalCp,
            label << ": Full-stack receding-LEO gNB UL CTRL arrival error must stay inside normal "
                     "OFDM CP (observed maxGnbUlCtrlArrErr="
                  << audit.maxGnbUlCtrlArrErr.As(Time::US) << ")");

        const uint64_t expectedDlBytes = dlNumPackets * dlPktSize;
        const uint64_t expectedUlBytes = ulNumPackets * ulPktSize;
        const uint64_t dlRx = DynamicCast<PacketSink>(dlServerApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulServerApps.Get(0))->GetTotalRx();
        NS_TEST_EXPECT_MSG_EQ(dlRx,
                              expectedDlBytes,
                              label << ": Receding-LEO DL must deliver all UDP packets cleanly");
        NS_TEST_EXPECT_MSG_EQ(ulRx,
                              expectedUlBytes,
                              label << ": Receding-LEO UL must deliver all UDP packets cleanly");
        NS_TEST_EXPECT_MSG_GT(audit.firstDlRxTime - appStart,
                              initialOneWay * 0.85,
                              label << ": Observed DL delay must reflect speed-of-light delay");
        NS_TEST_EXPECT_MSG_GT(audit.firstUlRxTime - appStart,
                              initialOneWay * 0.9,
                              label << ": Observed UL delay must reflect speed-of-light delay");
    }

    void DoRun() override
    {
        RunRecedingLeoScenario("Receding-LEO-600km-Sband-mu0-RealRrc",
                               2.185e9,
                               1.995e9,
                               10e6,
                               0);
        RunRecedingLeoScenario("Receding-LEO-600km-Kaband-mu2-RealRrc",
                               20.0e9,
                               30.0e9,
                               50e6,
                               2);
    }
};

/**
 * @ingroup tests
 * @brief Verify bidirectional NTN slot resynchronization in NrUePhy::EndVarTti() /
 *        ScheduleNtnStartSlot() across same-numerology satellite handovers and transparent
 *        gateway switchovers with |Tp_B - Tp_A| >= 1 slot (3GPP TS 38.331 Sec. 5.3.5.5.2,
 *        TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2):
 *        (1A) Far -> near HO (Tp_B < Tp_A: 10 deg LEO 6.5 ms -> zenith LEO 2.0 ms at mu = 0
 *             and mu = 1 with non-zero N_TA_offset, and GEO 270 ms -> LEO 5.0 ms at mu = 0):
 *             UL timelineOffset = Tp - T_TA jumps upward; verifies UL BWP rewinds without a
 *             (Tp_A - Tp_B) ms freeze and executes target UL_DCI (PUSCH), RAR (MSG3), and
 *             DL_HARQ targeting slots < old nextSlot with zero orphaned grants;
 *        (1B) Near -> far HO (Tp_B > Tp_A: zenith LEO 2.0 ms -> 10 deg LEO 6.5/7.0 ms at
 *             mu = 0 and mu = 1, LEO 5.0 ms -> GEO 270 ms at mu = 0, and TDD BWP):
 *             DL/TDD timelineOffset = +Tp jumps upward; verifies DL/TDD BWP rewinds without a
 *             (Tp_B - Tp_A) ms freeze, RouteIngoingCtrlMsgs() stamps exact target RxSfnSf
 *             (not stale +5..+265 slots ahead), and UL PUSCH/MSG3 execute on exact n_B + K2;
 *        (1C) Transparent gateway switchover (feeder delay jump without RRC HO): verifies both
 *             ideal open-loop and realistic SIB19 (ApplySib19ToAllBwps) far->near and near->far
 *             feeder jumps rewind cleanly with zero UL/DL BWP freeze and zero orphaned grants;
 *        (1D) Edge cases: early t_HO < Tp_B lower-bound clamp at SfnSf(0,0,0,mu) without
 *             underflow, and sub-slot (< 1 slot) MAC CE TA step without erroneous slot rewind.
 */
class NrNtnUePhyBidirectionalSlotResyncTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnUePhyBidirectionalSlotResyncTestCase()
        : TestCase("Verify bidirectional NrUePhy NTN slot resynchronization prevents DL and UL "
                   "BWP freezes, orphaned UL grants, MSG3, and HARQ, and stale RxSfnSf UL shifts "
                   "on satellite HO and gateway switchover per TS 38.331 Sec. 5.3.5.5.2 and "
                   "TS 38.211 Sec. 4.3.1")
    {
    }

  private:
    /**
     * @brief Standalone switchable two-hop propagation delay model (service link + switchable
     *        feeder one-way delay) with zero dependency on contrib/aerospace.
     */
    class SwitchableFeederTwoHopDelayModel : public PropagationDelayModel
    {
      public:
        /**
         * Constructor.
         *
         * @param initialFeederOneWay Initial feeder-link one-way delay.
         */
        explicit SwitchableFeederTwoHopDelayModel(Time initialFeederOneWay = Time(0))
            : m_feederOneWay(initialFeederOneWay)
        {
        }

        /**
         * Update the active feeder-link one-way propagation delay (gateway switchover).
         *
         * @param feederOneWay New feeder-link one-way delay.
         */
        void SetFeederOneWayDelay(Time feederOneWay)
        {
            m_feederOneWay = feederOneWay;
        }

        /**
         * Get the currently active feeder-link one-way propagation delay.
         *
         * @return Current feeder-link one-way delay.
         */
        Time GetFeederOneWayDelay() const
        {
            return m_feederOneWay;
        }

        Time GetDelay(Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
        {
            const double dService = a->GetDistanceFrom(b);
            return Seconds(dService / nr_ntn::SPEED_OF_LIGHT_MPS) + m_feederOneWay;
        }

      private:
        int64_t DoAssignStreams(int64_t) override
        {
            return 0;
        }

        Time m_feederOneWay; ///< Active feeder-link one-way delay
    };

    /**
     * @brief Thin NrUePhy subclass exposing protected GetLastSlotStart() for exact timing audit.
     */
    class InspectableResyncUePhy : public NrUePhy
    {
      public:
        /**
         * Read protected m_lastSlotStart recorded by StartSlot().
         *
         * @return Last slot start timestamp.
         */
        Time ReadLastSlotStart() const
        {
            return GetLastSlotStart();
        }
    };

    /**
     * @brief Captured SlotIndication event from NrUePhy::StartSlot().
     */
    struct SlotEvent
    {
        Time time;          ///< Simulator::Now() at SlotIndication
        SfnSf sfn;          ///< SfnSf passed to SlotIndication
        Time lastSlotStart; ///< GetLastSlotStart() during SlotIndication
    };

    /**
     * @brief Minimal NrUePhySapUser recording SlotIndication events.
     */
    class ResyncPhySapUser : public NrUePhySapUser
    {
      public:
        /**
         * Attach the observed PHY for m_lastSlotStart verification.
         *
         * @param phy Observed InspectableResyncUePhy pointer.
         */
        void SetObservedPhy(Ptr<const InspectableResyncUePhy> phy)
        {
            m_phy = phy;
        }

        void ReceivePhyPdu(Ptr<Packet> p) override
        {
            (void)p;
        }

        void ReceiveControlMessage(Ptr<NrControlMessage> msg) override
        {
            (void)msg;
        }

        void SlotIndication(SfnSf s) override
        {
            const Time now = Simulator::Now();
            const Time lastStart = m_phy ? m_phy->ReadLastSlotStart() : Time(0);
            m_slots.push_back({now, s, lastStart});
        }

        uint8_t GetNumHarqProcess() const override
        {
            return 32;
        }

        /**
         * Access all recorded slot boundary events.
         *
         * @return Vector of recorded SlotEvent samples.
         */
        const std::vector<SlotEvent>& GetSlots() const
        {
            return m_slots;
        }

      private:
        Ptr<const InspectableResyncUePhy> m_phy; ///< Observed NrUePhy instance
        std::vector<SlotEvent> m_slots;          ///< Recorded SlotIndication events
    };

    /**
     * @brief No-op NrUeCphySapUser preventing null dereference during periodic measurements.
     */
    class ResyncCphySapUser : public NrUeCphySapUser
    {
      public:
        void RecvMasterInformationBlock(uint16_t,
                                        uint32_t,
                                        NrRrcSap::MasterInformationBlock) override
        {
        }

        void RecvSystemInformationBlockType1(uint16_t,
                                             uint32_t,
                                             NrRrcSap::SystemInformationBlockType1) override
        {
        }

        void ReportUeMeasurements(UeMeasurementsParameters) override
        {
        }

        void NotifyOutOfSync() override
        {
        }

        void NotifyInSync() override
        {
        }

        void ResetSyncIndicationCounter() override
        {
        }
    };

    /**
     * @brief RAII paired FDD DL/UL NrUeNetDevice + NrUePhy rig with dual satellite mobility
     *        models (Sat A and Sat B) and optional switchable 2-hop feeder delay.
     */
    struct PairedResyncRig
    {
        static constexpr uint16_t CELL_ID = 1;  ///< Serving cell ID
        static constexpr uint16_t UE_RNTI = 1;  ///< UE RNTI
        static constexpr uint64_t UE_IMSI = 1;  ///< UE IMSI
        static constexpr uint8_t MCS = 10;      ///< Fixed MCS index
        static constexpr uint8_t LCID = 3;      ///< Logical channel ID for NrRadioBearerTag

        ResyncPhySapUser dlPhySapUser;   ///< DL MAC-side SAP mock
        ResyncPhySapUser ulPhySapUser;   ///< UL MAC-side SAP mock
        ResyncCphySapUser dlCphySapUser; ///< DL RRC-side SAP mock
        ResyncCphySapUser ulCphySapUser; ///< UL RRC-side SAP mock

        Ptr<Node> node;                                       ///< Owning UE node
        Ptr<NrUeNetDevice> ueDev;                             ///< Paired FDD UE device
        Ptr<BwpManagerUe> bwpMgr;                             ///< UE BWP manager (DL 0 -> UL 1)
        Ptr<BandwidthPartUe> bwpDl;                           ///< BWP 0 (DL-only)
        Ptr<BandwidthPartUe> bwpUl;                           ///< BWP 1 (UL-only)
        Ptr<MultiModelSpectrumChannel> dlChan;                ///< DL spectrum channel
        Ptr<MultiModelSpectrumChannel> ulChan;                ///< UL spectrum channel
        Ptr<InspectableResyncUePhy> dlPhy;                    ///< DL-only NrUePhy under test
        Ptr<InspectableResyncUePhy> ulPhy;                    ///< UL-only NrUePhy under test
        Ptr<NrSpectrumPhy> dlSpecPhy;                         ///< DL NrSpectrumPhy
        Ptr<NrSpectrumPhy> ulSpecPhy;                         ///< UL NrSpectrumPhy
        Ptr<ConstantPositionMobilityModel> ueMob;             ///< Stationary ground UE mobility
        Ptr<ConstantPositionMobilityModel> satAMob;           ///< Source Sat A mobility
        Ptr<ConstantPositionMobilityModel> satBMob;           ///< Target Sat B mobility
        Ptr<SwitchableFeederTwoHopDelayModel> delayModel;     ///< Propagation delay model
        Ptr<NrNtnTimingAdvance> ntnTa;                        ///< Shared NTN TA manager

        /**
         * Construct and wire a paired FDD DL/UL NrUePhy rig with Sat A and Sat B.
         *
         * @param mu NR subcarrier spacing numerology (0, 1, or 2).
         * @param satAServiceOneWay One-way service-link propagation delay to Sat A.
         * @param satBServiceOneWay One-way service-link propagation delay to Sat B.
         * @param initialFeederOneWay Initial feeder-link one-way delay (0 for regenerative).
         * @param nTaOffsetTc Fixed N_TA_offset in Tc units (TS 38.213 Sec. 4.2).
         * @param useIdealOpenLoopTa NrNtnTimingAdvance::UseIdealOpenLoopTa attribute value.
         */
        PairedResyncRig(uint8_t mu,
                        Time satAServiceOneWay,
                        Time satBServiceOneWay,
                        Time initialFeederOneWay = Time(0),
                        uint32_t nTaOffsetTc = 0,
                        bool useIdealOpenLoopTa = true)
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            node = CreateObject<Node>();
            ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(0.0, 0.0, 0.0));
            node->AggregateObject(ueMob);

            satAMob = CreateObject<ConstantPositionMobilityModel>();
            satAMob->SetPosition(
                Vector(0.0, 0.0, satAServiceOneWay.GetSeconds() * nr_ntn::SPEED_OF_LIGHT_MPS));

            satBMob = CreateObject<ConstantPositionMobilityModel>();
            satBMob->SetPosition(
                Vector(0.0, 0.0, satBServiceOneWay.GetSeconds() * nr_ntn::SPEED_OF_LIGHT_MPS));

            delayModel = CreateObject<SwitchableFeederTwoHopDelayModel>(initialFeederOneWay);

            ntnTa = CreateObject<NrNtnTimingAdvance>();
            ntnTa->SetAttribute("UseIdealOpenLoopTa", BooleanValue(useIdealOpenLoopTa));
            ntnTa->SetUeMobility(ueMob);
            ntnTa->SetSatelliteMobility(satAMob);
            ntnTa->SetPropagationDelayModel(delayModel);
            ntnTa->SetNTaOffsetTc(nTaOffsetTc);

            bwpMgr = CreateObject<BwpManagerUe>();
            bwpMgr->SetOutputLink(0, 1);

            ueDev = CreateObject<NrUeNetDevice>();
            ueDev->SetNode(node);
            ueDev->SetImsi(UE_IMSI);
            ueDev->SetAttribute("NrUeRrc", PointerValue(CreateObject<NrUeRrc>()));
            ueDev->SetAttribute("NrEpcUeNas", PointerValue(CreateObject<NrEpcUeNas>()));
            ueDev->SetAttribute("NrUeComponentCarrierManager", PointerValue(bwpMgr));

            dlChan = CreateObject<MultiModelSpectrumChannel>();
            dlChan->SetPropagationDelayModel(delayModel);
            ulChan = CreateObject<MultiModelSpectrumChannel>();
            ulChan->SetPropagationDelayModel(delayModel);

            dlSpecPhy = CreateObject<NrSpectrumPhy>();
            ulSpecPhy = CreateObject<NrSpectrumPhy>();
            dlPhy = CreateObject<InspectableResyncUePhy>();
            ulPhy = CreateObject<InspectableResyncUePhy>();

            const double dlFreqHz = (mu >= 2) ? 20.0e9 : 2.185e9;
            const double ulFreqHz = (mu >= 2) ? 30.0e9 : 1.995e9;
            const uint16_t bwIn100Khz = 200;

            auto configurePhy = [&](Ptr<InspectableResyncUePhy> phy,
                                    Ptr<NrSpectrumPhy> specPhy,
                                    Ptr<MultiModelSpectrumChannel> chan,
                                    ResyncPhySapUser* phyUser,
                                    ResyncCphySapUser* cphyUser,
                                    uint8_t bwpId,
                                    double freqHz,
                                    const std::string& pattern) {
                specPhy->SetIsGnb(false);
                specPhy->InstallPhy(phy);
                specPhy->SetDevice(ueDev);
                specPhy->SetMobility(ueMob);
                specPhy->SetAntenna(CreateObject<UniformPlanarArray>());
                specPhy->SetChannel(chan);
                specPhy->SetDataErrorModelEnabled(true);
                specPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
                specPhy->AssignStreams(1);

                phy->InstallSpectrumPhy(specPhy);
                phy->SetDevice(ueDev);
                phy->SetBwpId(bwpId);
                phy->InstallCentralFrequency(freqHz);
                phy->SetNumerology(mu);
                phy->GetUeCphySapProvider()->SetDlBandwidth(bwIn100Khz);
                phy->SetNumRbPerRbg(1);
                phy->SetTxPower(23.0);
                phy->SetPattern(pattern);
                phy->SetDlCtrlSyms(1);
                phy->SetUlCtrlSyms(1);
                phy->SetDlAmc(CreateObject<NrAmc>());
                phy->SetCam(CreateObject<NrAlwaysOnAccessManager>());
                phyUser->SetObservedPhy(phy);
                phy->SetPhySapUser(phyUser);
                phy->SetUeCphySapUser(cphyUser);
                phy->SetAttribute("NtnTaReportPeriod", TimeValue(Time(0)));
                phy->SetAttribute("NtnTaReportThreshold", TimeValue(Seconds(100)));
                phy->SetNtnTimingAdvance(ntnTa);
                phy->RegisterToGnb(CELL_ID);
                phy->GetUeCphySapProvider()->SetRnti(UE_RNTI);
            };

            configurePhy(dlPhy,
                         dlSpecPhy,
                         dlChan,
                         &dlPhySapUser,
                         &dlCphySapUser,
                         0,
                         dlFreqHz,
                         "DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|");
            configurePhy(ulPhy,
                         ulSpecPhy,
                         ulChan,
                         &ulPhySapUser,
                         &ulCphySapUser,
                         1,
                         ulFreqHz,
                         "UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|");

            bwpDl = CreateObject<BandwidthPartUe>();
            bwpDl->SetPhy(dlPhy);
            bwpDl->SetMac(CreateObject<NrUeMac>());
            bwpDl->SetArfcn(dlPhy->DoGetArfcn());
            bwpUl = CreateObject<BandwidthPartUe>();
            bwpUl->SetPhy(ulPhy);
            bwpUl->SetMac(CreateObject<NrUeMac>());
            bwpUl->SetArfcn(ulPhy->DoGetArfcn());
            ueDev->SetCcMap({{0, bwpDl}, {1, bwpUl}});

            dlSpecPhy->SetPhyRxCtrlEndOkCallback(std::bind(&NrUeNetDevice::RouteIngoingCtrlMsgs,
                                                           ueDev,
                                                           std::placeholders::_1,
                                                           dlPhy->DoGetArfcn()));

            dlPhy->ScheduleStartEventLoop(node->GetId(), 0, 0, 0);
            ulPhy->ScheduleStartEventLoop(node->GetId(), 0, 0, 0);
        }

        /**
         * RAII teardown: destroy pending simulator events and dispose PHYs and device
         * before stack SAP mocks go out of scope.
         */
        ~PairedResyncRig()
        {
            Simulator::Destroy();
            dlPhySapUser.SetObservedPhy(nullptr);
            ulPhySapUser.SetObservedPhy(nullptr);
            if (dlSpecPhy)
            {
                dlSpecPhy->SetPhyRxCtrlEndOkCallback(NrSpectrumPhy::NrPhyRxCtrlEndOkCallback());
                dlSpecPhy->SetDevice(nullptr);
                dlSpecPhy->Dispose();
                dlSpecPhy = nullptr;
            }
            if (ulSpecPhy)
            {
                ulSpecPhy->SetDevice(nullptr);
                ulSpecPhy->Dispose();
                ulSpecPhy = nullptr;
            }
            if (dlPhy)
            {
                dlPhy->SetPhySapUser(nullptr);
                dlPhy->SetUeCphySapUser(nullptr);
                dlPhy->SetDevice(nullptr);
                dlPhy->Dispose();
                dlPhy = nullptr;
            }
            if (ulPhy)
            {
                ulPhy->SetPhySapUser(nullptr);
                ulPhy->SetUeCphySapUser(nullptr);
                ulPhy->SetDevice(nullptr);
                ulPhy->Dispose();
                ulPhy = nullptr;
            }
            if (ueDev)
            {
                ueDev->Dispose();
                ueDev = nullptr;
            }
            if (node)
            {
                node->Dispose();
                node = nullptr;
            }
            bwpMgr = nullptr;
            bwpDl = nullptr;
            bwpUl = nullptr;
            dlChan = nullptr;
            ulChan = nullptr;
            ntnTa = nullptr;
            delayModel = nullptr;
            satAMob = nullptr;
            satBMob = nullptr;
            ueMob = nullptr;
        }

        PairedResyncRig(const PairedResyncRig&) = delete;
        PairedResyncRig& operator=(const PairedResyncRig&) = delete;

        /**
         * Construct a full-bandwidth TDMA DCI element for UL or DL allocations.
         *
         * @param format DciInfoElementTdma::DL or DciInfoElementTdma::UL.
         * @param type VarTtiType (DATA or MSG3).
         * @param symStart Starting OFDM symbol index.
         * @param numSym Number of OFDM symbols.
         * @param tbSize Transport block size in bytes.
         * @param harqPid HARQ process ID.
         * @param rbNum Number of carrier RBs.
         * @return Shared pointer to constructed DciInfoElementTdma.
         */
        static std::shared_ptr<DciInfoElementTdma> MakeDci(DciInfoElementTdma::DciFormat format,
                                                           DciInfoElementTdma::VarTtiType type,
                                                           uint8_t symStart,
                                                           uint8_t numSym,
                                                           uint32_t tbSize,
                                                           uint8_t harqPid,
                                                           uint32_t rbNum)
        {
            auto dci = std::make_shared<DciInfoElementTdma>(UE_RNTI,
                                                            format,
                                                            symStart,
                                                            numSym,
                                                            MCS,
                                                            1,
                                                            nullptr,
                                                            tbSize,
                                                            1,
                                                            0,
                                                            type,
                                                            1,
                                                            0);
            dci->m_harqProcess = harqPid;
            dci->m_rbgBitmask.assign(rbNum, true);
            return dci;
        }

        /**
         * Queue a tagged MAC PDU for UL DATA or MSG3 transmission in @p sfn.
         *
         * @param sfn Target UL slot SfnSf.
         * @param symStart Starting OFDM symbol index.
         * @param tbSize Payload size in bytes.
         */
        void QueueUlPdu(const SfnSf& sfn, uint8_t symStart, uint32_t tbSize)
        {
            Ptr<Packet> pkt = Create<Packet>(tbSize);
            pkt->AddPacketTag(NrRadioBearerTag(UE_RNTI, LCID, tbSize));
            ulPhy->GetPhySapProvider()->SendMacPdu(pkt, sfn, symStart, UE_RNTI);
        }
    };

    /**
     * Compute absolute difference between two ns-3 Time values.
     *
     * @param a First timestamp.
     * @param b Second timestamp.
     * @return Non-negative |a - b|.
     */
    static Time AbsDiff(Time a, Time b)
    {
        return (a >= b) ? (a - b) : (b - a);
    }

    /**
     * Collect recorded SlotEvent entries with timestamp in [@p startTime, @p endTime].
     *
     * @param events Full recorded slot event log.
     * @param startTime Inclusive window start time.
     * @param endTime Inclusive window end time.
     * @return Filtered slot events in chronological order.
     */
    static std::vector<SlotEvent> FilterWindow(const std::vector<SlotEvent>& events,
                                               Time startTime,
                                               Time endTime)
    {
        std::vector<SlotEvent> out;
        for (const auto& ev : events)
        {
            if (ev.time >= startTime && ev.time <= endTime)
            {
                out.push_back(ev);
            }
        }
        return out;
    }

    /**
     * Sub-test 1A: Far -> near satellite HO (Tp_B < Tp_A) where UL timelineOffset = Tp - T_TA
     * jumps upward by >= 1 slot. Verifies across:
     *  - 10 deg LEO (6.5 ms) -> zenith LEO (2.0 ms) at mu = 0 (non-integer 4.5-slot jump)
     *  - 10 deg LEO (6.5 ms) -> zenith LEO (2.0 ms) at mu = 1 (9-slot jump + N_TA_offset = 25600)
     *  - GEO (270 ms) -> LEO (5.0 ms) at mu = 0 (265-slot jump)
     * that UL BWP rewinds without a (Tp_A - Tp_B) ms freeze, aligns to Sat B's UL timeline,
     * and executes target UL_DCI (PUSCH), RAR (MSG3), and DL_HARQ targeting slots < old nextSlot
     * with zero orphaned grants.
     */
    void RunFarToNearHoUlRewindAndOrphanedGrantsCheck()
    {
        struct FarToNearCase
        {
            const char* label;
            uint8_t mu;
            Time tpA;
            Time tpB;
            uint32_t nTaOffsetTc;
            Time hoTime;
            uint32_t kGrantSlots;
            Time simStop;
        };

        const std::vector<FarToNearCase> cases = {
            {"Far->Near 10deg LEO (6.5ms) -> zenith LEO (2.0ms) mu=0",
             0,
             MicroSeconds(6500),
             MilliSeconds(2),
             0u,
             MilliSeconds(100),
             5u,
             MilliSeconds(115)},
            {"Far->Near 10deg LEO (6.5ms) -> zenith LEO (2.0ms) mu=1 + N_TA_offset",
             1,
             MicroSeconds(6500),
             MilliSeconds(2),
             25600u,
             MilliSeconds(100),
             10u,
             MilliSeconds(112)},
            {"Far->Near GEO (270ms) -> LEO (5.0ms) mu=0",
             0,
             MilliSeconds(270),
             MilliSeconds(5),
             0u,
             MilliSeconds(350),
             14u,
             MilliSeconds(400)},
        };

        for (const auto& cfg : cases)
        {
            constexpr uint8_t PROBE_RAP_ID = 17;
            constexpr uint8_t PROBE_HARQ_PID = 6;
            constexpr uint32_t PUSCH_TBS = 256;
            constexpr uint32_t MSG3_TBS = 128;

            PairedResyncRig rig(cfg.mu, cfg.tpA, cfg.tpB, Time(0), cfg.nTaOffsetTc, true);
            const Time slotPeriod = rig.ulPhy->GetSlotPeriod();
            const Time symPeriod = rig.ulPhy->GetSymbolPeriod();
            const Time puschDur = symPeriod * 3 - NanoSeconds(2);
            const Time msg3Dur = symPeriod * 4 - NanoSeconds(2);
            const Time taOffset = rig.ntnTa->GetTaOffset();
            const uint32_t dlArfcn = rig.dlPhy->DoGetArfcn();
            const uint32_t ulArfcn = rig.ulPhy->DoGetArfcn();
            const uint32_t ulRbs = rig.ulPhy->GetRbNum();
            const uint32_t dlRbs = rig.dlPhy->GetRbNum();

            std::vector<uint64_t> txPuschSlots;
            std::vector<uint64_t> txMsg3Slots;
            struct HarqTxRec
            {
                uint64_t slotIdx;
                Time txTime;
            };
            std::vector<HarqTxRec> txHarqs;

            rig.ulSpecPhy->TraceConnectWithoutContext(
                "TxDataTrace",
                MakeBoundCallback(
                    +[](Ptr<InspectableResyncUePhy> phy,
                        Time expPuschDur,
                        Time expMsg3Dur,
                        std::vector<uint64_t>* puschOut,
                        std::vector<uint64_t>* msg3Out,
                        Time dur) {
                        const uint64_t idx = phy->GetCurrentSfnSf().Normalize();
                        if (dur == expPuschDur)
                        {
                            puschOut->push_back(idx);
                        }
                        else if (dur == expMsg3Dur)
                        {
                            msg3Out->push_back(idx);
                        }
                    },
                    rig.ulPhy,
                    puschDur,
                    msg3Dur,
                    &txPuschSlots,
                    &txMsg3Slots));

            rig.ulPhy->TraceConnectWithoutContext(
                "UePhyTxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](std::vector<HarqTxRec>* out,
                        SfnSf sfn,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (msg && msg->GetMessageType() == NrControlMessage::DL_HARQ)
                        {
                            out->push_back({sfn.Normalize(), Simulator::Now()});
                        }
                    },
                    &txHarqs));

            uint64_t oldUlNextSlotAtHo = 0;
            Simulator::Schedule(cfg.hoTime, [&]() {
                oldUlNextSlotAtHo = rig.ulPhy->GetCurrentSfnSf().Normalize() + 1;
                // Mirror NrUeRrc::RetargetNtnTimingAdvanceToCell() on same-numerology HO.
                rig.ntnTa->SetSatelliteMobility(rig.satBMob);
                rig.ntnTa->ResetClosedLoopTa();
                rig.ulPhy->GetPhySapProvider()->SendRachPreamble(PROBE_RAP_ID, 0);
            });

            // Compute exact Sat B DL slots starting >= t_HO + 1 slot (after Sat A slot completes)
            // so target UL grants fall strictly below oldUlNextSlotAtHo while staying causal.
            const uint64_t baseDlSlotB = static_cast<uint64_t>(
                ((cfg.hoTime + slotPeriod - cfg.tpB).GetTimeStep() + slotPeriod.GetTimeStep() - 1) /
                slotPeriod.GetTimeStep());
            const uint64_t puschDlSlot = baseDlSlotB;
            const uint64_t msg3DlSlot = baseDlSlotB + 1;
            const uint64_t harqDlSlot = baseDlSlotB + 2;
            const uint64_t expectedPuschUlSlot = puschDlSlot + cfg.kGrantSlots;
            const uint64_t expectedMsg3UlSlot = msg3DlSlot + cfg.kGrantSlots;
            const uint64_t expectedHarqUlSlot = harqDlSlot + cfg.kGrantSlots;

            // Pre-stage UL MAC PDUs for PUSCH and MSG3 on Sat B's target UL slots.
            Simulator::Schedule(cfg.hoTime + NanoSeconds(10), [&]() {
                SfnSf sPusch(0, 0, 0, cfg.mu);
                sPusch.Add(static_cast<uint32_t>(expectedPuschUlSlot));
                rig.QueueUlPdu(sPusch, 0, PUSCH_TBS);

                SfnSf sMsg3(0, 0, 0, cfg.mu);
                sMsg3.Add(static_cast<uint32_t>(expectedMsg3UlSlot));
                rig.QueueUlPdu(sMsg3, 4, MSG3_TBS);
            });

            // Deliver target Sat B UL_DCI at puschDlSlot, RAR (MSG3) at msg3DlSlot, and
            // DL_DCI + EnqueueDlHarqFeedback at harqDlSlot via RouteIngoingCtrlMsgs().
            const Time puschCtrlTime = slotPeriod * puschDlSlot + cfg.tpB + symPeriod / 2;
            Simulator::Schedule(puschCtrlTime, [&]() {
                auto ulDciElem = PairedResyncRig::MakeDci(DciInfoElementTdma::UL,
                                                          DciInfoElementTdma::DATA,
                                                          0,
                                                          3,
                                                          PUSCH_TBS,
                                                          0,
                                                          ulRbs);
                Ptr<NrUlDciMessage> ulDci = Create<NrUlDciMessage>(ulDciElem);
                ulDci->SetSourceBwpArfcn(ulArfcn);
                ulDci->SetKDelay(cfg.kGrantSlots);
                std::list<Ptr<NrControlMessage>> list{ulDci};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            const Time msg3CtrlTime = slotPeriod * msg3DlSlot + cfg.tpB + symPeriod / 2;
            Simulator::Schedule(msg3CtrlTime, [&]() {
                auto msg3Dci = PairedResyncRig::MakeDci(DciInfoElementTdma::UL,
                                                        DciInfoElementTdma::MSG3,
                                                        4,
                                                        4,
                                                        MSG3_TBS,
                                                        1,
                                                        ulRbs);
                Ptr<NrRarMessage> rarMsg = Create<NrRarMessage>();
                rarMsg->SetSourceBwpArfcn(ulArfcn);
                rarMsg->SetRaRnti(1);
                NrRarMessage::Rar rarEntry;
                rarEntry.rapId = PROBE_RAP_ID;
                rarEntry.rarPayload.raPreambleId = PROBE_RAP_ID;
                rarEntry.rarPayload.k2Delay = cfg.kGrantSlots;
                rarEntry.rarPayload.ulMsg3Dci = msg3Dci;
                rarEntry.rarPayload.hasTimingAdvanceCommand = false;
                rarMsg->AddRar(rarEntry);
                std::list<Ptr<NrControlMessage>> list{rarMsg};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            const Time harqCtrlTime = slotPeriod * harqDlSlot + cfg.tpB + symPeriod / 2;
            Simulator::Schedule(harqCtrlTime, [&]() {
                auto dlDciElem = PairedResyncRig::MakeDci(DciInfoElementTdma::DL,
                                                          DciInfoElementTdma::DATA,
                                                          1,
                                                          10,
                                                          256,
                                                          PROBE_HARQ_PID,
                                                          dlRbs);
                Ptr<NrDlDciMessage> dlDci = Create<NrDlDciMessage>(dlDciElem);
                dlDci->SetSourceBwpArfcn(dlArfcn);
                dlDci->SetKDelay(0);
                dlDci->SetK1Delay(cfg.kGrantSlots);
                std::list<Ptr<NrControlMessage>> list{dlDci};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });
            Simulator::Schedule(harqCtrlTime + symPeriod * 5, [&]() {
                DlHarqInfo fb;
                fb.m_rnti = PairedResyncRig::UE_RNTI;
                fb.m_harqProcessId = PROBE_HARQ_PID;
                fb.m_bwpIndex = 0;
                fb.m_harqStatus = DlHarqInfo::ACK;
                fb.m_hasSfn = true;
                SfnSf dlSfn(0, 0, 0, cfg.mu);
                dlSfn.Add(static_cast<uint32_t>(harqDlSlot));
                fb.m_sfn = dlSfn;
                rig.dlPhy->EnqueueDlHarqFeedback(fb);
            });

            Simulator::Stop(cfg.simStop);
            Simulator::Run();

            // Precondition sanity: all three target UL slots lie strictly below oldUlNextSlotAtHo.
            NS_TEST_ASSERT_MSG_LT(expectedHarqUlSlot,
                                  oldUlNextSlotAtHo,
                                  cfg.label
                                      << ": Test setup must target UL slots < old nextSlot ("
                                      << oldUlNextSlotAtHo << ")");

            // Verify UL BWP resumed promptly after HO without a (Tp_A - Tp_B) ms freeze.
            const Time postStart = cfg.hoTime + slotPeriod * 2;
            const auto postUlSlots = FilterWindow(rig.ulPhySapUser.GetSlots(),
                                                  postStart,
                                                  cfg.simStop - slotPeriod);
            const uint64_t expectedMinUlSlots = static_cast<uint64_t>(
                ((cfg.simStop - slotPeriod - postStart).GetTimeStep()) / slotPeriod.GetTimeStep());
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                postUlSlots.size(),
                expectedMinUlSlots - 1,
                cfg.label << ": UL BWP must rewind immediately after far->near HO without "
                             "freezing for (Tp_A - Tp_B) ms (observed post-HO UL slots="
                          << postUlSlots.size() << ", expected >=" << (expectedMinUlSlots - 1)
                          << ")");

            const Time expectedUlOffsetB = Time(0) - cfg.tpB - taOffset;
            if (!postUlSlots.empty())
            {
                NS_TEST_EXPECT_MSG_LT(
                    postUlSlots.front().sfn.Normalize(),
                    oldUlNextSlotAtHo,
                    cfg.label << ": First post-HO UL slot must rewind below old nextSlot ("
                              << oldUlNextSlotAtHo << ")");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    postUlSlots.front().time,
                    postStart + slotPeriod,
                    cfg.label << ": First post-HO UL slot must not be delayed by UL BWP freeze");

                for (size_t i = 0; i < postUlSlots.size(); ++i)
                {
                    const Time expectedTime =
                        slotPeriod * postUlSlots[i].sfn.Normalize() + expectedUlOffsetB;
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        AbsDiff(postUlSlots[i].time, expectedTime),
                        NanoSeconds(2),
                        cfg.label << ": Post-HO UL slot " << postUlSlots[i].sfn.Normalize()
                                  << " must align to n * T_slot + Tp_B - T_TA_B "
                                     "(TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2)");
                    NS_TEST_EXPECT_MSG_EQ(postUlSlots[i].lastSlotStart,
                                          postUlSlots[i].time,
                                          cfg.label << ": m_lastSlotStart must match slot start");
                    if (i + 1 < postUlSlots.size())
                    {
                        NS_TEST_EXPECT_MSG_EQ(
                            postUlSlots[i + 1].sfn.Normalize(),
                            postUlSlots[i].sfn.Normalize() + 1,
                            cfg.label << ": Post-HO UL SfnSf must advance monotonically by 1");
                    }
                }
            }

            // Verify DL BWP also advanced cleanly onto Sat B's DL timeline.
            const auto postDlSlots = FilterWindow(rig.dlPhySapUser.GetSlots(),
                                                  postStart,
                                                  cfg.simStop - slotPeriod);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                postDlSlots.size(),
                expectedMinUlSlots - 1,
                cfg.label << ": DL BWP must advance cleanly to Sat B on far->near HO");
            for (const auto& ev : postDlSlots)
            {
                const Time expectedDlTime = slotPeriod * ev.sfn.Normalize() + cfg.tpB;
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(ev.time, expectedDlTime),
                    NanoSeconds(2),
                    cfg.label << ": Post-HO DL slot must align to n * T_slot + Tp_B");
            }

            // Verify zero orphaned UL_DCI (PUSCH), RAR (MSG3), and DL_HARQ targeting < oldNextSlot.
            NS_TEST_ASSERT_MSG_EQ(
                txPuschSlots.size(),
                1u,
                cfg.label << ": Target Sat B UL_DCI PUSCH grant targeting slot "
                          << expectedPuschUlSlot << " (< old nextSlot " << oldUlNextSlotAtHo
                          << ") must NOT be permanently orphaned");
            if (!txPuschSlots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txPuschSlots[0],
                                      expectedPuschUlSlot,
                                      cfg.label << ": Target PUSCH must transmit on exact UL slot");
            }

            NS_TEST_ASSERT_MSG_EQ(
                txMsg3Slots.size(),
                1u,
                cfg.label << ": Target Sat B RAR MSG3 grant targeting slot " << expectedMsg3UlSlot
                          << " (< old nextSlot " << oldUlNextSlotAtHo
                          << ") must NOT be permanently orphaned");
            if (!txMsg3Slots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txMsg3Slots[0],
                                      expectedMsg3UlSlot,
                                      cfg.label << ": Target MSG3 must transmit on exact UL slot");
            }

            NS_TEST_ASSERT_MSG_EQ(
                txHarqs.size(),
                1u,
                cfg.label << ": Target Sat B DL_HARQ targeting slot " << expectedHarqUlSlot
                          << " (< old nextSlot " << oldUlNextSlotAtHo << ") must transmit");
            if (!txHarqs.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    txHarqs[0].slotIdx,
                    expectedHarqUlSlot,
                    cfg.label << ": Target DL_HARQ must transmit on exact UL slot "
                              << expectedHarqUlSlot << ", not delayed to old nextSlot "
                              << oldUlNextSlotAtHo);
                const Time expectedHarqTx =
                    slotPeriod * expectedHarqUlSlot + expectedUlOffsetB + symPeriod * 13;
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(txHarqs[0].txTime, expectedHarqTx),
                    NanoSeconds(2),
                    cfg.label << ": Target DL_HARQ TX timestamp must align to Sat B UL slot");
            }
        }
    }

    /**
     * Sub-test 1B: Near -> far satellite HO (Tp_B > Tp_A) where DL/TDD timelineOffset = +Tp
     * jumps upward by >= 1 slot. Verifies across:
     *  - zenith LEO (2.0 ms) -> 10 deg LEO (6.5 ms) at mu = 0 (non-integer +4.5-slot jump)
     *  - zenith LEO (2.0 ms) -> 10 deg LEO (7.0 ms) at mu = 0 (+5-slot jump) and mu = 1 (+10)
     *  - LEO (5.0 ms) -> GEO (270.0 ms) at mu = 0 (+265-slot jump)
     *  - TDD BWP ("DL|DL|DL|F|UL|") 2.0 ms -> 7.0 ms at mu = 0
     * that DL/TDD BWP rewinds without a (Tp_B - Tp_A) ms freeze, RouteIngoingCtrlMsgs()
     * stamps exact target RxSfnSf (not stale m_currentSlot +5..+265 slots ahead), and UL
     * PUSCH and MSG3 transmit on exact UL slot n_B + K2 without +5..+265 slot shift.
     */
    void RunNearToFarHoDlRewindAndStaleRxSfnSfCheck()
    {
        struct NearToFarCase
        {
            const char* label;
            uint8_t mu;
            Time tpA;
            Time tpB;
            Time hoTime;
            uint32_t k2Delay;
            Time simStop;
        };

        const std::vector<NearToFarCase> cases = {
            {"Near->Far zenith LEO (2.0ms) -> 10deg LEO (6.5ms) mu=0",
             0,
             MilliSeconds(2),
             MicroSeconds(6500),
             MilliSeconds(100) + MicroSeconds(200),
             16u,
             MilliSeconds(130)},
            {"Near->Far zenith LEO (2.0ms) -> 10deg LEO (7.0ms) mu=0 (+5 slots)",
             0,
             MilliSeconds(2),
             MilliSeconds(7),
             MilliSeconds(100) + MicroSeconds(200),
             18u,
             MilliSeconds(135)},
            {"Near->Far zenith LEO (2.0ms) -> 10deg LEO (7.0ms) mu=1 (+10 slots)",
             1,
             MilliSeconds(2),
             MilliSeconds(7),
             MilliSeconds(100) + MicroSeconds(100),
             34u,
             MilliSeconds(130)},
            {"Near->Far LEO (5.0ms) -> GEO (270.0ms) mu=0 (+265 slots)",
             0,
             MilliSeconds(5),
             MilliSeconds(270),
             MilliSeconds(350) + MicroSeconds(200),
             548u,
             MilliSeconds(645)},
        };

        for (const auto& cfg : cases)
        {
            constexpr uint8_t PROBE_RAP_ID = 23;
            constexpr uint32_t PUSCH_TBS = 256;
            constexpr uint32_t MSG3_TBS = 128;

            PairedResyncRig rig(cfg.mu, cfg.tpA, cfg.tpB, Time(0), 0u, true);
            const Time slotPeriod = rig.dlPhy->GetSlotPeriod();
            const Time symPeriod = rig.dlPhy->GetSymbolPeriod();
            const Time puschDur = symPeriod * 3 - NanoSeconds(2);
            const Time msg3Dur = symPeriod * 4 - NanoSeconds(2);
            const uint32_t dlArfcn = rig.dlPhy->DoGetArfcn();
            const uint32_t ulArfcn = rig.ulPhy->DoGetArfcn();
            const uint32_t ulRbs = rig.ulPhy->GetRbNum();

            bool gotUlDci = false;
            bool ulDciHasRxSfn = false;
            SfnSf ulDciRxSfn;
            bool gotRar = false;
            bool rarHasRxSfn = false;
            SfnSf rarRxSfn;
            std::vector<uint64_t> txPuschSlots;
            std::vector<uint64_t> txMsg3Slots;

            rig.ulPhy->TraceConnectWithoutContext(
                "UePhyRxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](bool* seenDci,
                        bool* dciHasSfn,
                        SfnSf* dciSfn,
                        bool* seenRar,
                        bool* rarHasSfn,
                        SfnSf* rSfn,
                        SfnSf,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (!msg)
                        {
                            return;
                        }
                        if (msg->GetMessageType() == NrControlMessage::UL_DCI)
                        {
                            *seenDci = true;
                            *dciHasSfn = msg->HasRxSfnSf();
                            if (*dciHasSfn)
                            {
                                *dciSfn = msg->GetRxSfnSf();
                            }
                        }
                        else if (msg->GetMessageType() == NrControlMessage::RAR)
                        {
                            *seenRar = true;
                            *rarHasSfn = msg->HasRxSfnSf();
                            if (*rarHasSfn)
                            {
                                *rSfn = msg->GetRxSfnSf();
                            }
                        }
                    },
                    &gotUlDci,
                    &ulDciHasRxSfn,
                    &ulDciRxSfn,
                    &gotRar,
                    &rarHasRxSfn,
                    &rarRxSfn));

            rig.ulSpecPhy->TraceConnectWithoutContext(
                "TxDataTrace",
                MakeBoundCallback(
                    +[](Ptr<InspectableResyncUePhy> phy,
                        Time expPuschDur,
                        Time expMsg3Dur,
                        std::vector<uint64_t>* puschOut,
                        std::vector<uint64_t>* msg3Out,
                        Time dur) {
                        const uint64_t idx = phy->GetCurrentSfnSf().Normalize();
                        if (dur == expPuschDur)
                        {
                            puschOut->push_back(idx);
                        }
                        else if (dur == expMsg3Dur)
                        {
                            msg3Out->push_back(idx);
                        }
                    },
                    rig.ulPhy,
                    puschDur,
                    msg3Dur,
                    &txPuschSlots,
                    &txMsg3Slots));

            uint64_t oldDlSlotAtHo = 0;
            Simulator::Schedule(cfg.hoTime, [&]() {
                oldDlSlotAtHo = rig.dlPhy->GetCurrentSfnSf().Normalize();
                rig.ntnTa->SetSatelliteMobility(rig.satBMob);
                rig.ntnTa->ResetClosedLoopTa();
                rig.ulPhy->GetPhySapProvider()->SendRachPreamble(PROBE_RAP_ID, 0);
            });

            // Choose target Sat B DL probe slots strictly inside the would-be (Tp_B - Tp_A) ms
            // freeze window [t_HO + 2*T_slot, t_HO + (Tp_B - Tp_A) - T_slot].
            const uint64_t probeDlSlot = static_cast<uint64_t>(
                ((cfg.hoTime + slotPeriod * 2 - cfg.tpB).GetTimeStep() +
                 slotPeriod.GetTimeStep() - 1) /
                slotPeriod.GetTimeStep());
            const uint64_t probeRarDlSlot = probeDlSlot + 1;
            const uint64_t expectedPuschUlSlot = probeDlSlot + cfg.k2Delay;
            const uint64_t expectedMsg3UlSlot = probeRarDlSlot + cfg.k2Delay;
            const Time ulDciRxTime = slotPeriod * probeDlSlot + cfg.tpB + symPeriod - NanoSeconds(1);
            const Time rarRxTime =
                slotPeriod * probeRarDlSlot + cfg.tpB + symPeriod - NanoSeconds(1);

            // Stage UL PDUs for both exact target slots and potential buggy stale-shifted slots so
            // UL PHY actually transmits on whichever slot RouteIngoingCtrlMsgs() stamped.
            Simulator::Schedule(cfg.hoTime + NanoSeconds(10), [&]() {
                auto stageRange = [&](uint64_t exactSlot, uint8_t symStart, uint32_t tbSize) {
                    SfnSf sExact(0, 0, 0, cfg.mu);
                    sExact.Add(static_cast<uint32_t>(exactSlot));
                    rig.QueueUlPdu(sExact, symStart, tbSize);
                    for (uint64_t delta = 0; delta <= 2; ++delta)
                    {
                        const uint64_t staleSlot = oldDlSlotAtHo + delta + cfg.k2Delay;
                        if (staleSlot != exactSlot)
                        {
                            SfnSf sStale(0, 0, 0, cfg.mu);
                            sStale.Add(static_cast<uint32_t>(staleSlot));
                            rig.QueueUlPdu(sStale, symStart, tbSize);
                        }
                    }
                };
                stageRange(expectedPuschUlSlot, 0, PUSCH_TBS);
                stageRange(expectedMsg3UlSlot, 4, MSG3_TBS);
            });

            Simulator::Schedule(ulDciRxTime, [&]() {
                auto ulDciElem = PairedResyncRig::MakeDci(DciInfoElementTdma::UL,
                                                          DciInfoElementTdma::DATA,
                                                          0,
                                                          3,
                                                          PUSCH_TBS,
                                                          0,
                                                          ulRbs);
                Ptr<NrUlDciMessage> ulDci = Create<NrUlDciMessage>(ulDciElem);
                ulDci->SetSourceBwpArfcn(ulArfcn);
                ulDci->SetKDelay(cfg.k2Delay);
                std::list<Ptr<NrControlMessage>> list{ulDci};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            Simulator::Schedule(rarRxTime, [&]() {
                auto msg3Dci = PairedResyncRig::MakeDci(DciInfoElementTdma::UL,
                                                        DciInfoElementTdma::MSG3,
                                                        4,
                                                        4,
                                                        MSG3_TBS,
                                                        1,
                                                        ulRbs);
                Ptr<NrRarMessage> rarMsg = Create<NrRarMessage>();
                rarMsg->SetSourceBwpArfcn(ulArfcn);
                rarMsg->SetRaRnti(1);
                NrRarMessage::Rar rarEntry;
                rarEntry.rapId = PROBE_RAP_ID;
                rarEntry.rarPayload.raPreambleId = PROBE_RAP_ID;
                rarEntry.rarPayload.k2Delay = cfg.k2Delay;
                rarEntry.rarPayload.ulMsg3Dci = msg3Dci;
                rarEntry.rarPayload.hasTimingAdvanceCommand = false;
                rarMsg->AddRar(rarEntry);
                std::list<Ptr<NrControlMessage>> list{rarMsg};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            Simulator::Stop(cfg.simStop);
            Simulator::Run();

            // Verify DL BWP rewound immediately and did NOT freeze for (Tp_B - Tp_A) ms.
            const Time freezeEnd = cfg.hoTime + (cfg.tpB - cfg.tpA);
            const Time postStart = cfg.hoTime + slotPeriod * 2;
            const auto dlInFreezeWindow =
                FilterWindow(rig.dlPhySapUser.GetSlots(), postStart, freezeEnd);
            const uint64_t expectedMinDlSlots = static_cast<uint64_t>(
                ((freezeEnd - postStart).GetTimeStep()) / slotPeriod.GetTimeStep());
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlInFreezeWindow.size(),
                expectedMinDlSlots,
                cfg.label << ": DL BWP must rewind immediately after near->far HO without "
                             "freezing for (Tp_B - Tp_A) ms (observed DL slots in freeze window="
                          << dlInFreezeWindow.size() << ", expected >=" << expectedMinDlSlots
                          << ")");

            if (!dlInFreezeWindow.empty())
            {
                NS_TEST_EXPECT_MSG_LT(
                    dlInFreezeWindow.front().sfn.Normalize(),
                    oldDlSlotAtHo,
                    cfg.label << ": First post-HO DL slot must rewind below Sat A slot "
                              << oldDlSlotAtHo);
                for (size_t i = 0; i < dlInFreezeWindow.size(); ++i)
                {
                    const Time expectedTime =
                        slotPeriod * dlInFreezeWindow[i].sfn.Normalize() + cfg.tpB;
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        AbsDiff(dlInFreezeWindow[i].time, expectedTime),
                        NanoSeconds(2),
                        cfg.label << ": Post-HO DL slot " << dlInFreezeWindow[i].sfn.Normalize()
                                  << " must align to n * T_slot + Tp_B (TS 38.211 Sec. 4.3.1)");
                    if (i + 1 < dlInFreezeWindow.size())
                    {
                        NS_TEST_EXPECT_MSG_EQ(
                            dlInFreezeWindow[i + 1].sfn.Normalize(),
                            dlInFreezeWindow[i].sfn.Normalize() + 1,
                            cfg.label << ": Post-HO DL SfnSf must advance monotonically by 1");
                    }
                }
            }

            // Verify RouteIngoingCtrlMsgs stamped exact Sat B DL SfnSf (not stale Sat A slot).
            NS_TEST_ASSERT_MSG_EQ(gotUlDci, true, cfg.label << ": UL PHY must receive UL_DCI");
            NS_TEST_EXPECT_MSG_EQ(ulDciHasRxSfn,
                                  true,
                                  cfg.label << ": RouteIngoingCtrlMsgs must stamp RxSfnSf");
            if (ulDciHasRxSfn)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    ulDciRxSfn.Normalize(),
                    probeDlSlot,
                    cfg.label << ": RouteIngoingCtrlMsgs must stamp exact Sat B UL_DCI RxSfnSf="
                              << probeDlSlot << ", not stale m_currentSlot="
                              << ulDciRxSfn.Normalize());
            }

            NS_TEST_ASSERT_MSG_EQ(gotRar, true, cfg.label << ": UL PHY must receive RAR");
            NS_TEST_EXPECT_MSG_EQ(rarHasRxSfn,
                                  true,
                                  cfg.label << ": RouteIngoingCtrlMsgs must stamp RAR RxSfnSf");
            if (rarHasRxSfn)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rarRxSfn.Normalize(),
                    probeRarDlSlot,
                    cfg.label << ": RouteIngoingCtrlMsgs must stamp exact Sat B RAR RxSfnSf="
                              << probeRarDlSlot << ", not stale m_currentSlot="
                              << rarRxSfn.Normalize());
            }

            // Verify UL PUSCH and MSG3 executed on exact n_B + K2 (zero +5..+265 slot shift).
            NS_TEST_ASSERT_MSG_EQ(txPuschSlots.size(),
                                  1u,
                                  cfg.label << ": UE UL PHY must transmit target PUSCH");
            if (!txPuschSlots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    txPuschSlots[0],
                    expectedPuschUlSlot,
                    cfg.label << ": UL_DCI PUSCH must transmit on exact UL slot "
                              << expectedPuschUlSlot << ", not shifted by stale m_currentSlot");
            }

            NS_TEST_ASSERT_MSG_EQ(txMsg3Slots.size(),
                                  1u,
                                  cfg.label << ": UE UL PHY must transmit target RAR MSG3");
            if (!txMsg3Slots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    txMsg3Slots[0],
                    expectedMsg3UlSlot,
                    cfg.label << ": RAR MSG3 must transmit on exact UL slot "
                              << expectedMsg3UlSlot << ", not shifted by stale m_currentSlot");
            }
        }

        // Also verify standalone TDD BWP ("DL|DL|DL|F|UL|", HasDlSlot() == true -> +Tp timeline)
        // rewinds cleanly on near->far HO (2.0 ms -> 7.0 ms, mu = 0) without a 5 ms freeze.
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            ResyncPhySapUser tddPhyUser;
            ResyncCphySapUser tddCphyUser;
            Ptr<Node> tddNode = CreateObject<Node>();
            Ptr<InspectableResyncUePhy> tddPhy = CreateObject<InspectableResyncUePhy>();
            Ptr<NrSpectrumPhy> tddSpec = CreateObject<NrSpectrumPhy>();
            Ptr<ConstantPositionMobilityModel> ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(0.0, 0.0, 0.0));
            Ptr<ConstantPositionMobilityModel> satA = CreateObject<ConstantPositionMobilityModel>();
            satA->SetPosition(Vector(0.0, 0.0, 0.002 * nr_ntn::SPEED_OF_LIGHT_MPS));
            Ptr<ConstantPositionMobilityModel> satB = CreateObject<ConstantPositionMobilityModel>();
            satB->SetPosition(Vector(0.0, 0.0, 0.007 * nr_ntn::SPEED_OF_LIGHT_MPS));
            Ptr<ConstantSpeedPropagationDelayModel> dm =
                CreateObject<ConstantSpeedPropagationDelayModel>();
            Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
            ta->SetUeMobility(ueMob);
            ta->SetSatelliteMobility(satA);
            ta->SetPropagationDelayModel(dm);

            struct TddCleanup
            {
                ResyncPhySapUser& user;
                Ptr<InspectableResyncUePhy>& phy;
                Ptr<Node>& node;

                ~TddCleanup()
                {
                    Simulator::Destroy();
                    user.SetObservedPhy(nullptr);
                    if (phy)
                    {
                        phy->SetPhySapUser(nullptr);
                        phy->SetUeCphySapUser(nullptr);
                        phy->Dispose();
                        phy = nullptr;
                    }
                    if (node)
                    {
                        node->Dispose();
                        node = nullptr;
                    }
                }
            } tddCleanup{tddPhyUser, tddPhy, tddNode};

            tddSpec->InstallPhy(tddPhy);
            tddPhy->InstallSpectrumPhy(tddSpec);
            tddPhy->SetCam(CreateObject<NrAlwaysOnAccessManager>());
            tddPhyUser.SetObservedPhy(tddPhy);
            tddPhy->SetPhySapUser(&tddPhyUser);
            tddPhy->SetUeCphySapUser(&tddCphyUser);
            tddPhy->InstallCentralFrequency(2.185e9);
            tddPhy->SetNumerology(0);
            tddPhy->GetUeCphySapProvider()->SetDlBandwidth(200);
            tddPhy->SetPattern("DL|DL|DL|F|UL|");
            tddPhy->SetDlCtrlSyms(1);
            tddPhy->SetUlCtrlSyms(1);
            tddPhy->SetNumRbPerRbg(1);
            tddPhy->SetNtnTimingAdvance(ta);
            tddPhy->RegisterToGnb(1);
            tddPhy->ScheduleStartEventLoop(tddNode->GetId(), 0, 0, 0);

            const Time hoTime = MilliSeconds(100) + MicroSeconds(200);
            Simulator::Schedule(hoTime, [&]() {
                ta->SetSatelliteMobility(satB);
                ta->ResetClosedLoopTa();
            });
            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            const auto tddSlots =
                FilterWindow(tddPhyUser.GetSlots(), MilliSeconds(102), MilliSeconds(118));
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                tddSlots.size(),
                15u,
                "TDD BWP must rewind on near->far HO (2ms -> 7ms) without a 5 ms freeze");
            for (const auto& ev : tddSlots)
            {
                const Time expectedTime = MilliSeconds(1) * ev.sfn.Normalize() + MilliSeconds(7);
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(ev.time, expectedTime),
                    NanoSeconds(2),
                    "Post-HO TDD BWP slot must align to n * 1 ms + Tp_B (7 ms)");
            }
        }
    }

    /**
     * Sub-test 1C: Transparent gateway switchover (feeder delay jump without RRC HO or
     * NrUeRrc::RetargetNtnTimingAdvanceToCell()). Verifies:
     *  (i)  Far GW2 (7 ms feeder) -> Near GW1 (2 ms feeder) in ideal open-loop mode: UL BWP
     *       rewinds without a 5 ms freeze and executes UL_DCI (PUSCH), RAR (MSG3), and DL_HARQ
     *       targeting slots < old nextSlot with zero orphans;
     *  (ii) Far GW2 -> Near GW1 in realistic SIB19 mode (UseIdealOpenLoopTa = false): when
     *       ApplySib19ToAllBwps drops taCommon from 14 ms to 4 ms (+10 ms upward jump in
     *       ulOffset = Tp - T_TA), UL BWP rewinds cleanly without a 10 ms freeze;
     *  (iii) Near GW1 (2 ms feeder) -> Far GW2 (7 ms feeder) in realistic SIB19 mode: pre-SIB19
     *        +5 ms upward jump in ulOffset rewinds cleanly without a 5 ms UL freeze;
     *  (iv) Near GW1 -> Far GW2 with delay-model replacement (clearing retarded history): DL BWP
     *       rewinds cleanly without a 5 ms freeze and RouteIngoingCtrlMsgs stamps exact RxSfnSf.
     */
    void RunTransparentGatewaySwitchoverCheck()
    {
        // Case 1C-i: Far GW2 -> Near GW1 (ideal open-loop, service 2 ms, feeder 7 ms -> 2 ms).
        {
            constexpr uint8_t PROBE_RAP_ID = 31;
            constexpr uint8_t PROBE_HARQ_PID = 8;
            constexpr uint32_t PUSCH_TBS = 256;
            constexpr uint32_t MSG3_TBS = 128;

            PairedResyncRig rig(0, MilliSeconds(2), MilliSeconds(2), MilliSeconds(7), 0u, true);
            const Time slotPeriod = rig.ulPhy->GetSlotPeriod();
            const Time symPeriod = rig.ulPhy->GetSymbolPeriod();
            const Time puschDur = symPeriod * 3 - NanoSeconds(2);
            const Time msg3Dur = symPeriod * 4 - NanoSeconds(2);
            const uint32_t dlArfcn = rig.dlPhy->DoGetArfcn();
            const uint32_t ulArfcn = rig.ulPhy->DoGetArfcn();
            const uint32_t ulRbs = rig.ulPhy->GetRbNum();
            const uint32_t dlRbs = rig.dlPhy->GetRbNum();

            std::vector<uint64_t> txPuschSlots;
            std::vector<uint64_t> txMsg3Slots;
            std::vector<uint64_t> txHarqSlots;

            rig.ulSpecPhy->TraceConnectWithoutContext(
                "TxDataTrace",
                MakeBoundCallback(
                    +[](Ptr<InspectableResyncUePhy> phy,
                        Time expPuschDur,
                        Time expMsg3Dur,
                        std::vector<uint64_t>* puschOut,
                        std::vector<uint64_t>* msg3Out,
                        Time dur) {
                        const uint64_t idx = phy->GetCurrentSfnSf().Normalize();
                        if (dur == expPuschDur)
                        {
                            puschOut->push_back(idx);
                        }
                        else if (dur == expMsg3Dur)
                        {
                            msg3Out->push_back(idx);
                        }
                    },
                    rig.ulPhy,
                    puschDur,
                    msg3Dur,
                    &txPuschSlots,
                    &txMsg3Slots));

            rig.ulPhy->TraceConnectWithoutContext(
                "UePhyTxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](std::vector<uint64_t>* out,
                        SfnSf sfn,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (msg && msg->GetMessageType() == NrControlMessage::DL_HARQ)
                        {
                            out->push_back(sfn.Normalize());
                        }
                    },
                    &txHarqSlots));

            const Time swTime = MilliSeconds(100) + MicroSeconds(200);
            uint64_t oldUlNextSlot = 0;
            Simulator::Schedule(swTime, [&]() {
                oldUlNextSlot = rig.ulPhy->GetCurrentSfnSf().Normalize() + 1; // 110
                rig.delayModel->SetFeederOneWayDelay(MilliSeconds(2));
                rig.ulPhy->GetPhySapProvider()->SendRachPreamble(PROBE_RAP_ID, 0);
            });

            // At t = 101..103 ms, single-sat DL retarded slots are 92..94 (from pre-switch 9 ms
            // delay); with K2 = K1 = 15, target UL slots 107, 108, 109 are < oldUlNextSlot (110)
            // and transmit at 103, 104, 105 ms (strictly causal).
            constexpr uint32_t kDelay = 15;
            constexpr uint64_t targetPuschSlot = 107;
            constexpr uint64_t targetMsg3Slot = 108;
            constexpr uint64_t targetHarqSlot = 109;

            Simulator::Schedule(swTime + NanoSeconds(10), [&]() {
                SfnSf s1(0, 0, 0, 0);
                s1.Add(static_cast<uint32_t>(targetPuschSlot));
                rig.QueueUlPdu(s1, 0, PUSCH_TBS);

                SfnSf s2(0, 0, 0, 0);
                s2.Add(static_cast<uint32_t>(targetMsg3Slot));
                rig.QueueUlPdu(s2, 4, MSG3_TBS);
            });

            Simulator::Schedule(MilliSeconds(101) + symPeriod / 2, [&]() {
                auto ulDciElem = PairedResyncRig::MakeDci(DciInfoElementTdma::UL,
                                                          DciInfoElementTdma::DATA,
                                                          0,
                                                          3,
                                                          PUSCH_TBS,
                                                          0,
                                                          ulRbs);
                Ptr<NrUlDciMessage> ulDci = Create<NrUlDciMessage>(ulDciElem);
                ulDci->SetSourceBwpArfcn(ulArfcn);
                ulDci->SetKDelay(kDelay);
                std::list<Ptr<NrControlMessage>> list{ulDci};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            Simulator::Schedule(MilliSeconds(102) + symPeriod / 2, [&]() {
                auto msg3Dci = PairedResyncRig::MakeDci(DciInfoElementTdma::UL,
                                                        DciInfoElementTdma::MSG3,
                                                        4,
                                                        4,
                                                        MSG3_TBS,
                                                        1,
                                                        ulRbs);
                Ptr<NrRarMessage> rarMsg = Create<NrRarMessage>();
                rarMsg->SetSourceBwpArfcn(ulArfcn);
                rarMsg->SetRaRnti(1);
                NrRarMessage::Rar rarEntry;
                rarEntry.rapId = PROBE_RAP_ID;
                rarEntry.rarPayload.raPreambleId = PROBE_RAP_ID;
                rarEntry.rarPayload.k2Delay = kDelay;
                rarEntry.rarPayload.ulMsg3Dci = msg3Dci;
                rarEntry.rarPayload.hasTimingAdvanceCommand = false;
                rarMsg->AddRar(rarEntry);
                std::list<Ptr<NrControlMessage>> list{rarMsg};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            Simulator::Schedule(MilliSeconds(103) + symPeriod / 2, [&]() {
                auto dlDciElem = PairedResyncRig::MakeDci(DciInfoElementTdma::DL,
                                                          DciInfoElementTdma::DATA,
                                                          1,
                                                          10,
                                                          256,
                                                          PROBE_HARQ_PID,
                                                          dlRbs);
                Ptr<NrDlDciMessage> dlDci = Create<NrDlDciMessage>(dlDciElem);
                dlDci->SetSourceBwpArfcn(dlArfcn);
                dlDci->SetKDelay(0);
                dlDci->SetK1Delay(kDelay);
                std::list<Ptr<NrControlMessage>> list{dlDci};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });
            Simulator::Schedule(MilliSeconds(103) + symPeriod * 5, [&]() {
                DlHarqInfo fb;
                fb.m_rnti = PairedResyncRig::UE_RNTI;
                fb.m_harqProcessId = PROBE_HARQ_PID;
                fb.m_bwpIndex = 0;
                fb.m_harqStatus = DlHarqInfo::ACK;
                fb.m_hasSfn = true;
                SfnSf dlSfn(0, 0, 0, 0);
                dlSfn.Add(94u);
                fb.m_sfn = dlSfn;
                rig.dlPhy->EnqueueDlHarqFeedback(fb);
            });

            Simulator::Stop(MilliSeconds(115));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(oldUlNextSlot, 110u, "Pre-switch UL nextSlot sanity check");
            const auto postUlSlots =
                FilterWindow(rig.ulPhySapUser.GetSlots(), MilliSeconds(102), MilliSeconds(113));
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                postUlSlots.size(),
                11u,
                "Far->Near transparent gateway switchover must rewind UL BWP without 5 ms freeze");
            for (const auto& ev : postUlSlots)
            {
                const Time expectedTime = slotPeriod * ev.sfn.Normalize() - MilliSeconds(4);
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(ev.time, expectedTime),
                    NanoSeconds(2),
                    "Post-GW-switchover UL slot must align to n * 1 ms - 4 ms");
            }
            NS_TEST_ASSERT_MSG_EQ(
                txPuschSlots.size(),
                1u,
                "Far->Near GW switchover must not orphan PUSCH targeting slot < old nextSlot");
            if (!txPuschSlots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txPuschSlots[0],
                                      targetPuschSlot,
                                      "Exact PUSCH slot expected");
            }
            NS_TEST_ASSERT_MSG_EQ(
                txMsg3Slots.size(),
                1u,
                "Far->Near GW switchover must not orphan MSG3 targeting slot < old nextSlot");
            if (!txMsg3Slots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txMsg3Slots[0], targetMsg3Slot, "Exact MSG3 slot expected");
            }
            NS_TEST_ASSERT_MSG_EQ(
                txHarqSlots.size(),
                1u,
                "Far->Near GW switchover must transmit DL_HARQ on target slot");
            if (!txHarqSlots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txHarqSlots[0],
                                      targetHarqSlot,
                                      "Exact DL_HARQ slot expected");
            }
        }

        // Case 1C-ii: Far GW2 -> Near GW1 in realistic SIB19 mode (UseIdealOpenLoopTa = false).
        // When SIB19 drops taCommon from 14 ms to 4 ms, ulOffset jumps upward by +10 ms.
        {
            PairedResyncRig rig(0, MilliSeconds(2), MilliSeconds(2), MilliSeconds(7), 0u, false);
            const Time slotPeriod = rig.ulPhy->GetSlotPeriod();
            const uint32_t dlArfcn = rig.dlPhy->DoGetArfcn();

            NrNtnEphemerisState eph{};
            eph.positionEcef = rig.satAMob->GetPosition();
            eph.velocityEcef = Vector(0.0, 0.0, 0.0);
            eph.epochTime = Seconds(0);
            eph.validityDuration = Seconds(60);
            NrNtnTaCommonInfo gw2TaCommon{};
            gw2TaCommon.taCommonSec = 0.014;
            gw2TaCommon.epochTime = Seconds(0);
            rig.ntnTa->SetEphemeris(eph);
            rig.ntnTa->SetTaCommonInfo(gw2TaCommon);

            Simulator::Schedule(MilliSeconds(100) + MicroSeconds(200), [&]() {
                rig.delayModel->SetFeederOneWayDelay(MilliSeconds(2));
            });

            // Deliver new GW1 SIB19 (taCommon = 4 ms) at t = 105.05 ms -> +10 ms ulOffset jump.
            Simulator::Schedule(MilliSeconds(105) + MicroSeconds(50), [&]() {
                NrRrcSap::SystemInformationBlockType19 sib19{};
                sib19.satPositionEcef = rig.satAMob->GetPosition();
                sib19.satVelocityEcef = Vector(0.0, 0.0, 0.0);
                sib19.epochTime = Seconds(0);
                sib19.taCommonSec = 0.004;
                sib19.ntnUlSyncValidityDuration = Seconds(60);
                Ptr<NrSib19Message> sib19Msg = Create<NrSib19Message>();
                sib19Msg->SetSib19(sib19);
                sib19Msg->SetSourceBwpArfcn(dlArfcn);
                std::list<Ptr<NrControlMessage>> list{sib19Msg};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            const auto postSibUlSlots =
                FilterWindow(rig.ulPhySapUser.GetSlots(), MilliSeconds(107), MilliSeconds(118));
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                postSibUlSlots.size(),
                11u,
                "SIB19 taCommon drop (14 ms -> 4 ms) must rewind UL BWP without a 10 ms freeze");
            for (const auto& ev : postSibUlSlots)
            {
                const Time expectedTime = slotPeriod * ev.sfn.Normalize() - MilliSeconds(4);
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(ev.time, expectedTime),
                    NanoSeconds(2),
                    "Post-SIB19 GW1 UL slot must align to n * 1 ms - 4 ms");
            }
        }

        // Case 1C-iii: Near GW1 -> Far GW2 in realistic SIB19 mode (UseIdealOpenLoopTa = false).
        // Before new SIB19 arrives, feeder jumps 2 ms -> 7 ms while T_TA stays 8 ms (+5 ms jump in
        // ulOffset = Tp - T_TA: -4 ms -> +1 ms); UL BWP must rewind rather than freeze 5 ms.
        {
            PairedResyncRig rig(0, MilliSeconds(2), MilliSeconds(2), MilliSeconds(2), 0u, false);
            const Time slotPeriod = rig.ulPhy->GetSlotPeriod();
            const uint32_t dlArfcn = rig.dlPhy->DoGetArfcn();

            NrNtnEphemerisState eph{};
            eph.positionEcef = rig.satAMob->GetPosition();
            eph.velocityEcef = Vector(0.0, 0.0, 0.0);
            eph.epochTime = Seconds(0);
            eph.validityDuration = Seconds(60);
            NrNtnTaCommonInfo gw1TaCommon{};
            gw1TaCommon.taCommonSec = 0.004;
            gw1TaCommon.epochTime = Seconds(0);
            rig.ntnTa->SetEphemeris(eph);
            rig.ntnTa->SetTaCommonInfo(gw1TaCommon);

            Simulator::Schedule(MilliSeconds(100) + MicroSeconds(200), [&]() {
                rig.delayModel->SetFeederOneWayDelay(MilliSeconds(7));
            });

            // Deliver GW2 SIB19 (taCommon = 14 ms) at t = 110.05 ms -> ulOffset drops to -9 ms.
            Simulator::Schedule(MilliSeconds(110) + MicroSeconds(50), [&]() {
                NrRrcSap::SystemInformationBlockType19 sib19{};
                sib19.satPositionEcef = rig.satAMob->GetPosition();
                sib19.satVelocityEcef = Vector(0.0, 0.0, 0.0);
                sib19.epochTime = Seconds(0);
                sib19.taCommonSec = 0.014;
                sib19.ntnUlSyncValidityDuration = Seconds(60);
                Ptr<NrSib19Message> sib19Msg = Create<NrSib19Message>();
                sib19Msg->SetSib19(sib19);
                sib19Msg->SetSourceBwpArfcn(dlArfcn);
                std::list<Ptr<NrControlMessage>> list{sib19Msg};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            const auto preSibUlSlots =
                FilterWindow(rig.ulPhySapUser.GetSlots(), MilliSeconds(102), MilliSeconds(109));
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                preSibUlSlots.size(),
                7u,
                "Near->Far GW switchover pre-SIB19 +5 ms ulOffset jump must not freeze UL BWP");
            for (const auto& ev : preSibUlSlots)
            {
                const Time expectedTime = slotPeriod * ev.sfn.Normalize() + MilliSeconds(1);
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(ev.time, expectedTime),
                    NanoSeconds(2),
                    "Pre-SIB19 GW2 UL slot must align to n * 1 ms + (9 ms - 8 ms)");
            }

            const auto postSibUlSlots =
                FilterWindow(rig.ulPhySapUser.GetSlots(), MilliSeconds(112), MilliSeconds(118));
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                postSibUlSlots.size(),
                6u,
                "Post-SIB19 GW2 UL BWP must advance cleanly onto -9 ms UL timeline");
            for (const auto& ev : postSibUlSlots)
            {
                const Time expectedTime = slotPeriod * ev.sfn.Normalize() - MilliSeconds(9);
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(ev.time, expectedTime),
                    NanoSeconds(2),
                    "Post-SIB19 GW2 UL slot must align to n * 1 ms - 9 ms");
            }
        }

        // Case 1C-iv: Near GW1 -> Far GW2 via delay-model replacement (Tp: 4 ms -> 9 ms, +5 ms)
        // clears retarded delay history; verifies DL BWP rewinds without 5 ms freeze and
        // RouteIngoingCtrlMsgs() stamps exact RxSfnSf on arriving UL_DCI.
        {
            constexpr uint32_t PUSCH_TBS = 256;
            constexpr uint32_t K2_DELAY = 22;

            PairedResyncRig rig(0, MilliSeconds(2), MilliSeconds(2), MilliSeconds(2), 0u, true);
            const Time slotPeriod = rig.dlPhy->GetSlotPeriod();
            const Time symPeriod = rig.dlPhy->GetSymbolPeriod();
            const Time puschDur = symPeriod * 3 - NanoSeconds(2);
            const uint32_t dlArfcn = rig.dlPhy->DoGetArfcn();
            const uint32_t ulArfcn = rig.ulPhy->DoGetArfcn();
            const uint32_t ulRbs = rig.ulPhy->GetRbNum();

            Ptr<SwitchableFeederTwoHopDelayModel> gw2DelayModel =
                CreateObject<SwitchableFeederTwoHopDelayModel>(MilliSeconds(7));

            bool gotUlDci = false;
            SfnSf ulDciRxSfn;
            std::vector<uint64_t> txPuschSlots;

            rig.ulPhy->TraceConnectWithoutContext(
                "UePhyRxedCtrlMsgsTrace",
                MakeBoundCallback(
                    +[](bool* seen,
                        SfnSf* rxSfn,
                        SfnSf,
                        uint16_t,
                        uint16_t,
                        uint8_t,
                        Ptr<const NrControlMessage> msg) {
                        if (msg && msg->GetMessageType() == NrControlMessage::UL_DCI &&
                            msg->HasRxSfnSf())
                        {
                            *seen = true;
                            *rxSfn = msg->GetRxSfnSf();
                        }
                    },
                    &gotUlDci,
                    &ulDciRxSfn));

            rig.ulSpecPhy->TraceConnectWithoutContext(
                "TxDataTrace",
                MakeBoundCallback(
                    +[](Ptr<InspectableResyncUePhy> phy,
                        Time expDur,
                        std::vector<uint64_t>* out,
                        Time dur) {
                        if (dur == expDur)
                        {
                            out->push_back(phy->GetCurrentSfnSf().Normalize());
                        }
                    },
                    rig.ulPhy,
                    puschDur,
                    &txPuschSlots));

            const Time swTime = MilliSeconds(100) + MicroSeconds(200);
            constexpr uint64_t probeDlSlot = 94; // 94 ms + 9 ms = 103 ms (inside 5 ms freeze)
            constexpr uint64_t expectedPuschUlSlot = probeDlSlot + K2_DELAY;

            Simulator::Schedule(swTime, [&]() {
                rig.ntnTa->SetPropagationDelayModel(gw2DelayModel);
                SfnSf sExact(0, 0, 0, 0);
                sExact.Add(static_cast<uint32_t>(expectedPuschUlSlot));
                rig.QueueUlPdu(sExact, 0, PUSCH_TBS);
                for (uint64_t staleDl = 96; staleDl <= 99; ++staleDl)
                {
                    SfnSf sStale(0, 0, 0, 0);
                    sStale.Add(static_cast<uint32_t>(staleDl + K2_DELAY));
                    rig.QueueUlPdu(sStale, 0, PUSCH_TBS);
                }
            });

            Simulator::Schedule(MilliSeconds(103) + symPeriod - NanoSeconds(1), [&]() {
                auto ulDciElem = PairedResyncRig::MakeDci(DciInfoElementTdma::UL,
                                                          DciInfoElementTdma::DATA,
                                                          0,
                                                          3,
                                                          PUSCH_TBS,
                                                          0,
                                                          ulRbs);
                Ptr<NrUlDciMessage> ulDci = Create<NrUlDciMessage>(ulDciElem);
                ulDci->SetSourceBwpArfcn(ulArfcn);
                ulDci->SetKDelay(K2_DELAY);
                std::list<Ptr<NrControlMessage>> list{ulDci};
                rig.ueDev->RouteIngoingCtrlMsgs(list, dlArfcn);
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            const auto dlInFreeze =
                FilterWindow(rig.dlPhySapUser.GetSlots(), MilliSeconds(102), MilliSeconds(106));
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlInFreeze.size(),
                4u,
                "Near->Far GW delay-model switchover must rewind DL BWP without 5 ms freeze");
            NS_TEST_ASSERT_MSG_EQ(gotUlDci, true, "UL PHY must receive GW2 UL_DCI");
            NS_TEST_EXPECT_MSG_EQ(
                ulDciRxSfn.Normalize(),
                probeDlSlot,
                "RouteIngoingCtrlMsgs must stamp exact GW2 RxSfnSf = 94, not stale +5 ahead");
            NS_TEST_ASSERT_MSG_EQ(txPuschSlots.size(), 1u, "PUSCH must transmit once");
            if (!txPuschSlots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    txPuschSlots[0],
                    expectedPuschUlSlot,
                    "GW2 PUSCH must execute on exact slot 94 + K2 (zero +5 shift)");
            }
        }
    }

    /**
     * Sub-test 1D: Edge cases and regression guards:
     *  (i)  Early near->far HO with t_HO < Tp_B (5 ms -> 270 ms at t = 30.2 ms): rewind must
     *       clamp cleanly at SfnSf(0, 0, 0, 0) without unsigned underflow and start slot 0 at
     *       t = 270 ms;
     *  (ii) Sub-slot upward timelineOffset step (< 1 slot, via 6-bit MAC CE TA command T_A = 0,
     *       +16.146 us at mu = 0): must NOT rewind or duplicate any slot.
     */
    void RunBoundaryClampAndSubSlotRegressionCheck()
    {
        // Case 1D-i: Early t_HO = 30.2 ms < Tp_B = 270 ms clamp at slot 0.
        {
            PairedResyncRig rig(0, MilliSeconds(5), MilliSeconds(270), Time(0), 0u, true);
            Simulator::Schedule(MilliSeconds(30) + MicroSeconds(200), [&]() {
                rig.ntnTa->SetSatelliteMobility(rig.satBMob);
                rig.ntnTa->ResetClosedLoopTa();
            });
            Simulator::Stop(MilliSeconds(276));
            Simulator::Run();

            // No slot may fire in [32 ms, 269.5 ms] and no wraparound frame index may appear.
            const auto midWindow =
                FilterWindow(rig.dlPhySapUser.GetSlots(), MilliSeconds(32), MicroSeconds(269500));
            NS_TEST_EXPECT_MSG_EQ(
                midWindow.size(),
                0u,
                "Early near->far HO (t_HO < Tp_B) must wait cleanly until Tp_B = 270 ms");
            for (const auto& ev : rig.dlPhySapUser.GetSlots())
            {
                NS_TEST_EXPECT_MSG_LT(
                    ev.sfn.GetFrame(),
                    1000u,
                    "Early rewind clamp at slot 0 must never underflow SfnSf frame number");
            }

            const auto satBSlots =
                FilterWindow(rig.dlPhySapUser.GetSlots(), MicroSeconds(269500), MilliSeconds(275));
            NS_TEST_ASSERT_MSG_GT_OR_EQ(
                satBSlots.size(),
                5u,
                "DL BWP must start Sat B slot 0 at t = 270 ms and advance monotonically");
            if (!satBSlots.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    satBSlots[0].sfn.Normalize(),
                    0u,
                    "First Sat B DL slot after early t_HO < Tp_B clamp must be 0");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(satBSlots[0].time, MilliSeconds(270)),
                    NanoSeconds(2),
                    "Sat B DL slot 0 must start at exact Tp_B = 270 ms");
                for (size_t i = 0; i + 1 < satBSlots.size(); ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        satBSlots[i + 1].sfn.Normalize(),
                        satBSlots[i].sfn.Normalize() + 1,
                        "Post-clamp Sat B DL SfnSf must advance monotonically by 1");
                }
            }
        }

        // Case 1D-ii: Sub-slot upward ulOffset step (+16.146 us via MAC CE TA T_A = 0 at mu = 0)
        // must preserve strictly monotonic +1 SfnSf progression without rewinding/duplicating.
        {
            PairedResyncRig rig(0, MilliSeconds(4), MilliSeconds(4), Time(0), 0u, true);
            Simulator::Schedule(MilliSeconds(20) + MicroSeconds(200), [&]() {
                rig.ntnTa->ApplyMacCeTaCommand(0, 0);
            });
            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();

            const auto& ulSlots = rig.ulPhySapUser.GetSlots();
            NS_TEST_ASSERT_MSG_GT_OR_EQ(ulSlots.size(),
                                        38u,
                                        "UL slot loop must run continuously across MAC CE TA step");
            for (size_t i = 0; i + 1 < ulSlots.size(); ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    ulSlots[i + 1].sfn.Normalize(),
                    ulSlots[i].sfn.Normalize() + 1,
                    "Sub-slot (< 1 slot) upward timelineOffset step must NOT rewind or duplicate "
                    "any UL slot");
            }

            const auto postStep = FilterWindow(ulSlots, MilliSeconds(22), MilliSeconds(38));
            NS_TEST_ASSERT_MSG_GT_OR_EQ(postStep.size(),
                                        15u,
                                        "Post-MAC-CE UL slots must execute continuously");
            for (const auto& ev : postStep)
            {
                const Time ulOffset =
                    rig.ntnTa->GetTrueOneWayDelay() - rig.ntnTa->GetTotalTa(ev.time);
                const Time expectedTime = MilliSeconds(1) * ev.sfn.Normalize() + ulOffset;
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    AbsDiff(ev.time, expectedTime),
                    NanoSeconds(2),
                    "Post-MAC-CE UL slot must align to exact updated Tp - T_TA");
            }
        }
    }

    void DoRun() override
    {
        RunFarToNearHoUlRewindAndOrphanedGrantsCheck();
        RunNearToFarHoDlRewindAndStaleRxSfnSfCheck();
        RunTransparentGatewaySwitchoverCheck();
        RunBoundaryClampAndSubSlotRegressionCheck();
    }
};

/**
 * @ingroup tests
 * @brief Full-stack NrHelper end-to-end verification of bidirectional NTN slot resynchronization
 *        across NrUeRrc::RetargetNtnTimingAdvanceToCell() satellite handovers and transparent
 *        gateway switchovers (3GPP TS 38.331 Sec. 5.3.5.5.2, TS 38.211 Sec. 4.3.1,
 *        TS 38.321 Sec. 5.1.4):
 *        (2A) Far -> near same-numerology X2 HO:
 *             - 10 deg LEO (6.5 ms) -> zenith LEO (2.0 ms), mu = 1, RaResponseWindowSize = 4
 *             - GEO (270 ms) -> LEO (5.0 ms), mu = 0, RaResponseWindowSize = 20,
 *               PreambleTransMax = 4
 *             Verifies UL BWP rewinds without freezing, RACH Msg1 transmits immediately inside
 *             raResponseWindow (zero RaResponseTimeout, single preamble), HandoverEndOk succeeds,
 *             and post-HO UL & DL UDP deliver cleanly;
 *        (2B) Near -> far same-numerology X2 HO (LEO 5.0 ms -> GEO 270.0 ms, mu = 0):
 *             Verifies DL BWP rewinds immediately without a 265 ms freeze, real over-the-air
 *             Sat B MIB/SIB1 frames arriving via RouteIngoingCtrlMsgs() during the 265 ms window
 *             carry exact Sat B RxSfnSf (matching MIB.systemFrameNumber and gnb1 TX slot, not
 *             stale +265 slots ahead), and post-HO UL & DL UDP succeed on Sat B;
 *        (2C) Full-stack transparent gateway switchover (Far GW2 14 ms -> Near GW1 4 ms, mu = 0,
 *             without RRC HO): verifies UL BWP rewinds cleanly without a 10 ms freeze and active
 *             bidirectional UDP traffic continues cleanly across switchover.
 */
class NrNtnHoAndGatewaySwitchoverSlotResyncE2eTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnHoAndGatewaySwitchoverSlotResyncE2eTestCase()
        : TestCase("Verify full-stack NrHelper far-to-near HO RACH Msg1 raResponseWindow, "
                   "near-to-far HO DL BWP and RouteIngoingCtrlMsgs alignment, and transparent "
                   "gateway switchover slot resynchronization per TS 38.331 Sec. 5.3.5.5.2 and "
                   "TS 38.211 Sec. 4.3.1")
    {
    }

  private:
    /**
     * @brief Per-satellite configurable two-hop propagation delay model (service + feeder delay)
     *        allowing exact LEO/GEO one-way propagation delays with zero aerospace dependency.
     */
    class PerSatFeederDelayModel : public PropagationDelayModel
    {
      public:
        /**
         * Configure the feeder-link one-way delay associated with a satellite mobility model.
         *
         * @param satMob Satellite MobilityModel pointer.
         * @param feederOneWay Feeder-link one-way delay for @p satMob.
         */
        void SetSatFeederDelay(Ptr<const MobilityModel> satMob, Time feederOneWay)
        {
            m_feederBySat[PeekPointer(satMob)] = feederOneWay;
        }

        Time GetDelay(Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
        {
            const double dService = a->GetDistanceFrom(b);
            Time feeder(0);
            auto itA = m_feederBySat.find(PeekPointer(a));
            if (itA != m_feederBySat.end())
            {
                feeder = itA->second;
            }
            else
            {
                auto itB = m_feederBySat.find(PeekPointer(b));
                if (itB != m_feederBySat.end())
                {
                    feeder = itB->second;
                }
            }
            return Seconds(dService / nr_ntn::SPEED_OF_LIGHT_MPS) + feeder;
        }

      private:
        int64_t DoAssignStreams(int64_t) override
        {
            return 0;
        }

        std::map<const MobilityModel*, Time> m_feederBySat; ///< Per-satellite feeder delay map
    };

    /**
     * @brief Captured periodic PHY slot probe sample during the post-HO/post-switchover window.
     */
    struct SlotProbeSample
    {
        Time time;            ///< Probe wall-clock timestamp
        uint64_t observedSfn; ///< Observed phy->GetCurrentSfnSf().Normalize()
        uint64_t expectedSfn; ///< Expected target-timeline normalized slot index
    };

    /**
     * @brief Captured full-stack far->near HO RACH and UL-timeline audit metrics.
     */
    struct FarToNearHoAudit
    {
        bool hoStarted{false};                   ///< True when UE HandoverStart fired
        Time hoStartTime{Seconds(0)};            ///< Timestamp of HandoverStart
        uint32_t hoEndOkCount{0};                ///< Count of UE HandoverEndOk firings
        uint16_t hoEndCellId{0};                 ///< Target cell ID reported by HandoverEndOk
        Time hoEndTime{Seconds(0)};              ///< Timestamp of HandoverEndOk
        uint32_t raTimeoutCount{0};              ///< Count of NrUeMac RaResponseTimeout firings
        uint32_t postHoPreambleTxCount{0};       ///< Count of post-HO RACH_PREAMBLE TX on ueUlPhy
        bool hasFirstPostHoPreamble{false};      ///< True once first post-HO Msg1 TX is recorded
        Time firstPostHoPreambleTime{Seconds(0)};///< Timestamp of first post-HO Msg1 TX
        std::vector<SlotProbeSample> ulProbes;   ///< Periodic UL PHY SfnSf probes after HO
    };

    /**
     * Run one full-stack far -> near same-numerology X2 handover scenario and verify RACH Msg1
     * promptness, zero raResponseWindow timeout, UL BWP rewind, HandoverEndOk, and post-HO UDP.
     *
     * @param label Descriptive scenario label.
     * @param mu NR numerology (0 or 1).
     * @param tpA Source Sat A target one-way propagation delay.
     * @param tpB Target Sat B target one-way propagation delay.
     * @param raResponseWindowSize 3GPP ra-ResponseWindow size in slots.
     * @param preambleTransMax Maximum RACH preamble attempts before RA failure.
     * @param hoTime Scheduled X2 HandoverRequest timestamp.
     * @param probeEndTime End timestamp of periodic post-HO UL slot probing.
     * @param simStop Total simulation stop time.
     */
    void RunFarToNearHoE2eScenario(const std::string& label,
                                   uint8_t mu,
                                   Time tpA,
                                   Time tpB,
                                   uint8_t raResponseWindowSize,
                                   uint8_t preambleTransMax,
                                   Time hoTime,
                                   Time probeEndTime,
                                   Time simStop)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        FarToNearHoAudit audit;
        NtnTaSimulatorCleanupGuard cleanup;

        const Time slotPeriod = MilliSeconds(1) / (1U << mu);
        const Time maxRtt = std::max(tpA, tpB) * 2;
        const uint32_t kOffsetA =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(tpA * 2, slotPeriod, 4);
        const uint32_t kOffsetB =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(tpB * 2, slotPeriod, 4);
        const uint32_t maxKoffset = std::max(kOffsetA, kOffsetB);

        Config::SetDefault("ns3::NrUePhy::UeMeasurementsFilterPeriod", TimeValue(MilliSeconds(200)));
        Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(Seconds(5)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                           TimeValue(maxRtt * 2 + MilliSeconds(200)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                           TimeValue(maxRtt * 3 + MilliSeconds(300)));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(maxRtt * 4 + MilliSeconds(400)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset",
                           TimeValue(maxRtt * 3 + MilliSeconds(200)));
        Config::SetDefault("ns3::NrGnbRrc::HandoverJoiningTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::HandoverLeavingTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::EnableRachLessHandover", BooleanValue(false));
        Config::SetDefault("ns3::NrUeRrc::EnableRachLessHandover", BooleanValue(false));

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, -10.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        const Time svc0 = Seconds(sat0Mob->GetDistanceFrom(ueMob) / nr_ntn::SPEED_OF_LIGHT_MPS);
        const Time svc1 = Seconds(sat1Mob->GetDistanceFrom(ueMob) / nr_ntn::SPEED_OF_LIGHT_MPS);
        const Time feeder0 = (tpA > svc0) ? (tpA - svc0) : Time(0);
        const Time feeder1 = (tpB > svc1) ? (tpB - svc1) : Time(0);

        Ptr<PerSatFeederDelayModel> delayModel = CreateObject<PerSatFeederDelayModel>();
        delayModel->SetSatFeederDelay(sat0Mob, feeder0);
        delayModel->SetSatFeederDelay(sat1Mob, feeder1);
        const Time actualTpB = delayModel->GetDelay(sat1Mob, ueMob);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.17e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.98e9, 10e6, 1));
        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        chHelper->SetPropagationDelayModel(delayModel);
        chHelper->AssignChannelsToBands({bandDl, bandUl},
                                        NrChannelHelper::INIT_PROPAGATION |
                                            NrChannelHelper::INIT_FADING);
        auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(maxKoffset + 32));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("NumberOfRaPreambles", UintegerValue(52));
        nrHelper->SetGnbMacAttribute("PreambleTransMax", UintegerValue(preambleTransMax));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(raResponseWindowSize));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("SrProhibitTimer", TimeValue(tpB * 2 + MilliSeconds(15)));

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

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);
        Ptr<NrGnbNetDevice> gnb0Dev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1Dev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        const uint32_t kOffsets[2] = {kOffsetA, kOffsetB};
        for (uint32_t g = 0; g < 2; ++g)
        {
            Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(g));
            gnb->GetPhy(0)->SetAttribute("Numerology", UintegerValue(mu));
            gnb->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
            gnb->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsets[g]));
            gnb->GetPhy(0)->SetTxPower(46.0);
            gnb->GetPhy(1)->SetAttribute("Numerology", UintegerValue(mu));
            gnb->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
            gnb->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsets[g]));
            gnb->GetPhy(1)->GetSpectrumPhy()->SetAttribute(
                "MaxTaResidualTolerance",
                TimeValue(NanoSeconds(4700 / (1U << mu))));
        }
        ueDev->GetPhy(0)->SetTxPower(45.0);
        ueDev->GetPhy(1)->SetTxPower(45.0);
        nrHelper->AddX2Interface(satNodes);

        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(ueMob);
        ueTa->SetSatelliteMobility(sat0Mob);
        ueTa->SetPropagationDelayModel(delayModel);
        ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);
        ueDev->GetPhy(1)->SetNtnTimingAdvance(ueTa);

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ueIpIfaces = epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        ueDev->GetRrc()->TraceConnectWithoutContext(
            "HandoverStart",
            MakeBoundCallback(
                +[](FarToNearHoAudit* st, uint64_t, uint16_t, uint16_t, uint16_t) {
                    st->hoStarted = true;
                    st->hoStartTime = Simulator::Now();
                },
                &audit));

        ueDev->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](FarToNearHoAudit* st, uint64_t, uint16_t cid, uint16_t) {
                    ++st->hoEndOkCount;
                    st->hoEndCellId = cid;
                    st->hoEndTime = Simulator::Now();
                },
                &audit));

        ueDev->GetMac(1)->TraceConnectWithoutContext(
            "RaResponseTimeout",
            MakeBoundCallback(
                +[](FarToNearHoAudit* st, uint64_t, bool, uint8_t, uint8_t) {
                    ++st->raTimeoutCount;
                },
                &audit));

        ueDev->GetPhy(1)->TraceConnectWithoutContext(
            "UePhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](FarToNearHoAudit* st,
                    SfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (st->hoStarted && msg &&
                        msg->GetMessageType() == NrControlMessage::RACH_PREAMBLE)
                    {
                        ++st->postHoPreambleTxCount;
                        if (!st->hasFirstPostHoPreamble)
                        {
                            st->hasFirstPostHoPreamble = true;
                            st->firstPostHoPreambleTime = Simulator::Now();
                        }
                    }
                },
                &audit));

        // Schedule periodic post-HO UL slot probes inside the would-be (Tp_A - Tp_B) ms freeze.
        const Time probeStep = std::max(slotPeriod, (probeEndTime - (hoTime + slotPeriod * 2)) / 8);
        for (Time t = hoTime + slotPeriod * 2 + slotPeriod / 2; t <= probeEndTime; t += probeStep)
        {
            Simulator::Schedule(t, [&, ueUlPhy = ueDev->GetPhy(1), actualTpB, slotPeriod]() {
                const Time now = Simulator::Now();
                const uint64_t expSfn =
                    static_cast<uint64_t>((now + actualTpB).GetTimeStep() / slotPeriod.GetTimeStep());
                audit.ulProbes.push_back({now, ueUlPhy->GetCurrentSfnSf().Normalize(), expSfn});
            });
        }

        // Trigger reactive X2 HO via NrHelper::HandoverRequest (invokes
        // NrUeRrc::RetargetNtnTimingAdvanceToCell() + non-contention RACH).
        nrHelper->HandoverRequest(hoTime, ueDev, gnb0Dev, gnb1Dev);

        // Post-HO UL and DL UDP flows starting shortly after expected single-attempt HO completion.
        const Time raWindowDur =
            actualTpB * 2 + slotPeriod * (6 + static_cast<uint32_t>(raResponseWindowSize));
        const Time udpStart = hoTime + raWindowDur + MilliSeconds(10);
        constexpr uint32_t numPkts = 6;
        constexpr uint32_t pktBytes = 300;

        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 9100));
        ApplicationContainer ulSinkApps = ulSink.Install(remoteHost);
        ulSinkApps.Start(hoTime);
        ulSinkApps.Stop(simStop);

        UdpClientHelper ulClient(remoteHostAddr, 9100);
        ulClient.SetAttribute("MaxPackets", UintegerValue(numPkts));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(15)));
        ulClient.SetAttribute("PacketSize", UintegerValue(pktBytes));
        ApplicationContainer ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(udpStart);
        ulClientApps.Stop(simStop - MilliSeconds(20));

        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 9101));
        ApplicationContainer dlSinkApps = dlSink.Install(ueNodes.Get(0));
        dlSinkApps.Start(hoTime);
        dlSinkApps.Stop(simStop);

        UdpClientHelper dlClient(ueIpIfaces.GetAddress(0), 9101);
        dlClient.SetAttribute("MaxPackets", UintegerValue(numPkts));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(15)));
        dlClient.SetAttribute("PacketSize", UintegerValue(pktBytes));
        ApplicationContainer dlClientApps = dlClient.Install(remoteHost);
        dlClientApps.Start(udpStart);
        dlClientApps.Stop(simStop - MilliSeconds(20));

        Simulator::Stop(simStop);
        Simulator::Run();

        const uint16_t targetCellId = gnb1Dev->GetCellId();
        const uint64_t ulRxBytes = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        const uint64_t dlRxBytes = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();

        NS_TEST_ASSERT_MSG_EQ(audit.hoStarted, true, label + ": X2 HO must start");
        NS_TEST_ASSERT_MSG_EQ(
            audit.hasFirstPostHoPreamble,
            true,
            label + ": UE UL PHY must transmit RACH Msg1 after RetargetNtnTimingAdvanceToCell()");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            audit.firstPostHoPreambleTime - audit.hoStartTime,
            slotPeriod * 3,
            label + ": RACH Msg1 TX must occur within 3 slots of HO start (not delayed by UL BWP "
                    "freeze; observed delay="
                << (audit.firstPostHoPreambleTime - audit.hoStartTime).As(Time::MS) << ")");
        NS_TEST_EXPECT_MSG_EQ(
            audit.raTimeoutCount,
            0u,
            label + ": RACH Msg1 must not be delayed past raResponseWindow (TS 38.321 Sec. 5.1.4)");
        NS_TEST_EXPECT_MSG_EQ(
            audit.postHoPreambleTxCount,
            1u,
            label + ": Post-HO RACH must succeed on the very first preamble without retry");
        NS_TEST_EXPECT_MSG_EQ(audit.hoEndOkCount,
                              1u,
                              label + ": Far->near HO must complete HandoverEndOk cleanly");
        NS_TEST_EXPECT_MSG_EQ(audit.hoEndCellId,
                              targetCellId,
                              label + ": HandoverEndOk must report target Sat B cell ID");
        if (audit.hoEndOkCount == 1u)
        {
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                audit.hoEndTime - audit.hoStartTime,
                raWindowDur,
                label + ": HandoverEndOk must complete inside first raResponseWindow");
        }

        NS_TEST_ASSERT_MSG_GT(audit.ulProbes.size(),
                              0u,
                              label + ": Post-HO UL slot probes must execute");
        for (const auto& p : audit.ulProbes)
        {
            const uint64_t slotDiff = (p.observedSfn >= p.expectedSfn)
                                          ? (p.observedSfn - p.expectedSfn)
                                          : (p.expectedSfn - p.observedSfn);
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                slotDiff,
                1u,
                label + ": Post-HO UL PHY SfnSf at " << p.time.As(Time::MS)
                                                     << " must track Sat B UL timeline (observed="
                                                     << p.observedSfn
                                                     << ", expected=" << p.expectedSfn << ")");
        }

        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              0u,
                              label + ": Post-HO UL UDP delivery must succeed on target Sat B");
        NS_TEST_EXPECT_MSG_GT(dlRxBytes,
                              0u,
                              label + ": Post-HO DL UDP delivery must succeed on target Sat B");
    }

    /**
     * Sub-test 2B: Full-stack near -> far same-numerology X2 HO (LEO 5.0 ms -> GEO 270.0 ms,
     * mu = 0, RACH-less HO at t_HO = 350 ms > 270 ms). Verifies DL BWP rewinds immediately
     * without a 265 ms freeze, real over-the-air Sat B MIB/SIB1 frames arriving via
     * NrUeNetDevice::RouteIngoingCtrlMsgs() across [t_HO + 5 ms, t_HO + 250 ms] carry exact
     * Sat B RxSfnSf (matching MIB.systemFrameNumber and gnb1 TX slot, not stale +265 ahead),
     * and post-HO DL and UL UDP delivery succeed on Sat B.
     */
    void RunNearToFarHoE2eScenario()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        struct NearToFarAudit
        {
            bool hoStarted{false};
            Time hoStartTime{Seconds(0)};
            uint32_t hoEndOkCount{0};
            uint16_t hoEndCellId{0};
            std::vector<SlotProbeSample> dlProbes;
            uint32_t mibSamplesInWindow{0};
            uint32_t mibSfnMismatches{0};
            uint32_t sib1SamplesInWindow{0};
            uint32_t sib1SfnMismatches{0};
            std::set<uint64_t> gnb1Sib1TxSlots;
        } audit;

        NtnTaSimulatorCleanupGuard cleanup;

        constexpr uint8_t MU = 0;
        const Time slotPeriod = MilliSeconds(1);
        const Time tpA = MilliSeconds(5);
        const Time tpB = MilliSeconds(270);
        const Time hoTime = MilliSeconds(350);
        // Allow > 5 * Tp_B (~1.35 s) after HO for full GEO SR -> UL_DCI -> BSR -> UL_DCI -> PUSCH.
        const Time simStop = MilliSeconds(2200);
        const uint32_t kOffsetA =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(tpA * 2, slotPeriod, 4);
        const uint32_t kOffsetB =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(tpB * 2, slotPeriod, 4);

        const Time maxRtt = tpB * 2;
        Config::SetDefault("ns3::NrUePhy::UeMeasurementsFilterPeriod", TimeValue(MilliSeconds(200)));
        Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(Seconds(5)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                           TimeValue(maxRtt * 2 + MilliSeconds(200)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                           TimeValue(maxRtt * 3 + MilliSeconds(300)));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(maxRtt * 4 + MilliSeconds(400)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset",
                           TimeValue(maxRtt * 3 + MilliSeconds(200)));
        Config::SetDefault("ns3::NrGnbRrc::HandoverJoiningTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::HandoverLeavingTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::EnableRachLessHandover", BooleanValue(true));
        Config::SetDefault("ns3::NrUeRrc::EnableRachLessHandover", BooleanValue(true));

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, -10.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        const Time svc0 = Seconds(sat0Mob->GetDistanceFrom(ueMob) / nr_ntn::SPEED_OF_LIGHT_MPS);
        const Time svc1 = Seconds(sat1Mob->GetDistanceFrom(ueMob) / nr_ntn::SPEED_OF_LIGHT_MPS);
        Ptr<PerSatFeederDelayModel> delayModel = CreateObject<PerSatFeederDelayModel>();
        delayModel->SetSatFeederDelay(sat0Mob, tpA - svc0);
        delayModel->SetSatFeederDelay(sat1Mob, tpB - svc1);
        const Time actualTpB = delayModel->GetDelay(sat1Mob, ueMob);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.17e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.98e9, 10e6, 1));
        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        chHelper->SetPropagationDelayModel(delayModel);
        chHelper->AssignChannelsToBands({bandDl, bandUl},
                                        NrChannelHelper::INIT_PROPAGATION |
                                            NrChannelHelper::INIT_FADING);
        auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffsetB + 32));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("SrProhibitTimer", TimeValue(tpB * 2 + MilliSeconds(20)));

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

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);
        Ptr<NrGnbNetDevice> gnb0Dev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1Dev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        const uint32_t kOffsets[2] = {kOffsetA, kOffsetB};
        for (uint32_t g = 0; g < 2; ++g)
        {
            Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(g));
            gnb->GetPhy(0)->SetAttribute("Numerology", UintegerValue(MU));
            gnb->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
            gnb->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsets[g]));
            gnb->GetPhy(0)->SetTxPower(46.0);
            gnb->GetPhy(1)->SetAttribute("Numerology", UintegerValue(MU));
            gnb->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
            gnb->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsets[g]));
            gnb->GetPhy(1)->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                           TimeValue(NanoSeconds(4700)));
        }
        ueDev->GetPhy(0)->SetTxPower(45.0);
        ueDev->GetPhy(1)->SetTxPower(45.0);
        nrHelper->AddX2Interface(satNodes);

        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(ueMob);
        ueTa->SetSatelliteMobility(sat0Mob);
        ueTa->SetPropagationDelayModel(delayModel);
        ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);
        ueDev->GetPhy(1)->SetNtnTimingAdvance(ueTa);

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ueIpIfaces = epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        const uint16_t targetCellId = gnb1Dev->GetCellId();

        gnb1Dev->GetPhy(0)->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](NearToFarAudit* st,
                    SfnSf sfn,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (msg && msg->GetMessageType() == NrControlMessage::SIB1)
                    {
                        st->gnb1Sib1TxSlots.insert(sfn.Normalize());
                    }
                },
                &audit));

        ueDev->GetRrc()->TraceConnectWithoutContext(
            "HandoverStart",
            MakeBoundCallback(
                +[](NearToFarAudit* st, uint64_t, uint16_t, uint16_t, uint16_t) {
                    st->hoStarted = true;
                    st->hoStartTime = Simulator::Now();
                },
                &audit));

        ueDev->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](NearToFarAudit* st, uint64_t, uint16_t cid, uint16_t) {
                    ++st->hoEndOkCount;
                    st->hoEndCellId = cid;
                },
                &audit));

        // Audit real over-the-air Sat B MIB/SIB1 frames arriving via RouteIngoingCtrlMsgs()
        // throughout the would-be 265 ms DL freeze window [t_HO + 5 ms, t_HO + 250 ms].
        ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](NearToFarAudit* st,
                    uint16_t tgtCell,
                    Time winStart,
                    Time winEnd,
                    Time actualTpB,
                    Time slotPeriod,
                    SfnSf traceSfn,
                    uint16_t cellId,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    const Time now = Simulator::Now();
                    if (!msg || cellId != tgtCell || now < winStart || now > winEnd)
                    {
                        return;
                    }
                    const SfnSf stampedSfn = msg->HasRxSfnSf() ? msg->GetRxSfnSf() : traceSfn;
                    if (msg->GetMessageType() == NrControlMessage::MIB)
                    {
                        auto mibMsg = DynamicCast<const NrMibMessage>(msg);
                        ++st->mibSamplesInWindow;
                        if (stampedSfn.GetSfn() != mibMsg->GetMib().systemFrameNumber ||
                            stampedSfn.GetSubframe() != 0 || stampedSfn.GetSlot() != 0)
                        {
                            ++st->mibSfnMismatches;
                        }
                    }
                    else if (msg->GetMessageType() == NrControlMessage::SIB1)
                    {
                        ++st->sib1SamplesInWindow;
                        const uint64_t expectedSib1Slot = static_cast<uint64_t>(
                            (now - actualTpB).GetTimeStep() / slotPeriod.GetTimeStep());
                        const uint64_t stampedNorm = stampedSfn.Normalize();
                        const uint64_t slotErr = (stampedNorm >= expectedSib1Slot)
                                                     ? (stampedNorm - expectedSib1Slot)
                                                     : (expectedSib1Slot - stampedNorm);
                        if (slotErr > 1u || st->gnb1Sib1TxSlots.count(stampedNorm) == 0)
                        {
                            ++st->sib1SfnMismatches;
                        }
                    }
                },
                &audit,
                targetCellId,
                hoTime + MilliSeconds(5),
                hoTime + MilliSeconds(250),
                actualTpB,
                slotPeriod));

        // Probe DL PHY current slot every 25 ms across the would-be 265 ms DL freeze window.
        for (Time t = hoTime + MilliSeconds(5) + MicroSeconds(500);
             t <= hoTime + MilliSeconds(250);
             t += MilliSeconds(25))
        {
            Simulator::Schedule(t, [&, ueDlPhy = ueDev->GetPhy(0), actualTpB, slotPeriod]() {
                const Time now = Simulator::Now();
                const uint64_t expSfn =
                    static_cast<uint64_t>((now - actualTpB).GetTimeStep() / slotPeriod.GetTimeStep());
                audit.dlProbes.push_back({now, ueDlPhy->GetCurrentSfnSf().Normalize(), expSfn});
            });
        }

        nrHelper->HandoverRequest(hoTime, ueDev, gnb0Dev, gnb1Dev);

        // Post-HO DL and UL UDP flows over Target GEO Sat B (Tp_B = 270 ms).
        constexpr uint32_t numPkts = 4;
        constexpr uint32_t pktBytes = 300;
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 9200));
        ApplicationContainer dlSinkApps = dlSink.Install(ueNodes.Get(0));
        dlSinkApps.Start(hoTime);
        dlSinkApps.Stop(simStop);

        UdpClientHelper dlClient(ueIpIfaces.GetAddress(0), 9200);
        dlClient.SetAttribute("MaxPackets", UintegerValue(numPkts));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(30)));
        dlClient.SetAttribute("PacketSize", UintegerValue(pktBytes));
        ApplicationContainer dlClientApps = dlClient.Install(remoteHost);
        dlClientApps.Start(hoTime + MilliSeconds(20));
        dlClientApps.Stop(hoTime + MilliSeconds(200));

        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 9201));
        ApplicationContainer ulSinkApps = ulSink.Install(remoteHost);
        ulSinkApps.Start(hoTime);
        ulSinkApps.Stop(simStop);

        UdpClientHelper ulClient(remoteHostAddr, 9201);
        ulClient.SetAttribute("MaxPackets", UintegerValue(numPkts));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(30)));
        ulClient.SetAttribute("PacketSize", UintegerValue(pktBytes));
        ApplicationContainer ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(hoTime + MilliSeconds(20));
        ulClientApps.Stop(hoTime + MilliSeconds(200));

        Simulator::Stop(simStop);
        Simulator::Run();

        const uint64_t dlRxBytes = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRxBytes = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();

        NS_TEST_ASSERT_MSG_EQ(audit.hoStarted, true, "Near->Far X2 HO must start");
        NS_TEST_EXPECT_MSG_EQ(audit.hoEndOkCount, 1u, "Near->Far HO must complete HandoverEndOk");
        NS_TEST_EXPECT_MSG_EQ(audit.hoEndCellId,
                              targetCellId,
                              "Near->Far HandoverEndOk must report target GEO Sat B");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(
            audit.dlProbes.size(),
            8u,
            "Periodic DL slot probes must cover the 265 ms near->far freeze window");
        for (const auto& p : audit.dlProbes)
        {
            const uint64_t diff = (p.observedSfn >= p.expectedSfn)
                                      ? (p.observedSfn - p.expectedSfn)
                                      : (p.expectedSfn - p.observedSfn);
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                diff,
                1u,
                "Near->Far DL PHY SfnSf at "
                    << p.time.As(Time::MS)
                    << " must rewind to Sat B timeline instead of freezing at Sat A slot "
                       "(observed="
                    << p.observedSfn << ", expected=" << p.expectedSfn << ")");
        }

        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.mibSamplesInWindow,
            10u,
            "UE DL PHY must receive Sat B MIB frames throughout [t_HO+5ms, t_HO+250ms]");
        NS_TEST_EXPECT_MSG_EQ(
            audit.mibSfnMismatches,
            0u,
            "RouteIngoingCtrlMsgs() must stamp exact Sat B RxSfnSf matching MIB SFN throughout "
            "the 265 ms window (zero stale +265 slot shift)");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.sib1SamplesInWindow,
            10u,
            "UE DL PHY must receive Sat B SIB1 frames throughout [t_HO+5ms, t_HO+250ms]");
        NS_TEST_EXPECT_MSG_EQ(
            audit.sib1SfnMismatches,
            0u,
            "RouteIngoingCtrlMsgs() must stamp exact Sat B RxSfnSf matching gNB SIB1 TX slot "
            "throughout the 265 ms window");
        NS_TEST_EXPECT_MSG_GT(dlRxBytes,
                              0u,
                              "Post-HO DL UDP traffic must succeed over Target GEO Sat B");
        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              0u,
                              "Post-HO UL UDP traffic must succeed over Target GEO Sat B");
    }

    /**
     * Sub-test 2C: Full-stack transparent gateway switchover (Far GW2 14 ms -> Near GW1 4 ms at
     * t_sw = 250 ms, mu = 0, single satellite, NO RRC HO). Verifies UL BWP rewinds immediately
     * without a 10 ms freeze and active bidirectional UDP traffic continues cleanly across the
     * gateway switchover.
     */
    void RunTransparentGatewaySwitchoverE2eScenario()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        std::vector<SlotProbeSample> ulProbes;
        NtnTaSimulatorCleanupGuard cleanup;

        constexpr uint8_t MU = 0;
        const Time slotPeriod = MilliSeconds(1);
        const Time tpFarGw = MilliSeconds(14);
        // Use a non-integer 9.7 ms step so in-flight pre-switchover 1-sym DL CTRL frames
        // (.000..071 ms) and post-switchover DL CTRL frames (.300..371 ms) do not physically
        // collide at the exact same instant on MultiModelSpectrumChannel.
        const Time tpNearGw = MicroSeconds(4300);
        const Time swTime = MilliSeconds(250);
        const Time simStop = MilliSeconds(450);
        const uint32_t kOffset =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(tpFarGw * 2, slotPeriod, 4);
        const Time maxRtt = tpFarGw * 2;
        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                           TimeValue(maxRtt * 2 + MilliSeconds(200)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                           TimeValue(maxRtt * 3 + MilliSeconds(300)));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(maxRtt * 4 + MilliSeconds(400)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset",
                           TimeValue(maxRtt * 3 + MilliSeconds(200)));

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        const Time svc = Seconds(satMob->GetDistanceFrom(ueMob) / nr_ntn::SPEED_OF_LIGHT_MPS);
        Ptr<PerSatFeederDelayModel> delayModel = CreateObject<PerSatFeederDelayModel>();
        delayModel->SetSatFeederDelay(satMob, tpFarGw - svc);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.17e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.98e9, 10e6, 1));
        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        chHelper->SetPropagationDelayModel(delayModel);
        chHelper->AssignChannelsToBands({bandDl, bandUl},
                                        NrChannelHelper::INIT_PROPAGATION |
                                            NrChannelHelper::INIT_FADING);
        auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffset + 32));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(20));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("SrProhibitTimer", TimeValue(tpFarGw * 2 + MilliSeconds(15)));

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

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        gnbDev->GetPhy(0)->SetAttribute("Numerology", UintegerValue(MU));
        gnbDev->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDev->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
        gnbDev->GetPhy(0)->SetTxPower(46.0);
        gnbDev->GetPhy(1)->SetAttribute("Numerology", UintegerValue(MU));
        gnbDev->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbDev->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
        gnbDev->GetPhy(1)->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                          TimeValue(NanoSeconds(4700)));
        ueDev->GetPhy(0)->SetTxPower(45.0);
        ueDev->GetPhy(1)->SetTxPower(45.0);

        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(ueMob);
        ueTa->SetSatelliteMobility(satMob);
        ueTa->SetPropagationDelayModel(delayModel);
        ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);
        ueDev->GetPhy(1)->SetNtnTimingAdvance(ueTa);

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ueIpIfaces = epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        // Execute Far GW2 -> Near GW1 feeder switchover at t_sw = 250 ms (no RRC HO).
        Simulator::Schedule(swTime, [delayModel, satMob, tpNearGw, svc]() {
            delayModel->SetSatFeederDelay(satMob, tpNearGw - svc);
        });

        // Probe UL PHY SfnSf inside the would-be 10 ms UL freeze window [252 ms, 259 ms].
        for (Time t = swTime + MilliSeconds(2) + MicroSeconds(500);
             t <= swTime + MilliSeconds(9);
             t += MilliSeconds(1))
        {
            Simulator::Schedule(t, [&, ueUlPhy = ueDev->GetPhy(1), tpNearGw, slotPeriod]() {
                const Time now = Simulator::Now();
                const uint64_t expSfn =
                    static_cast<uint64_t>((now + tpNearGw).GetTimeStep() / slotPeriod.GetTimeStep());
                ulProbes.push_back({now, ueUlPhy->GetCurrentSfnSf().Normalize(), expSfn});
            });
        }

        // Bidirectional UDP before switchover (draining before t_sw - tpFarGw) and after
        // switchover so in-flight pre-switchover DL DATA cannot overlap post-switchover DL CTRL.
        uint64_t ulRxAtSwitch = 0;
        uint64_t dlRxAtSwitch = 0;

        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 9300));
        ApplicationContainer ulSinkApps = ulSink.Install(remoteHost);
        ulSinkApps.Start(MilliSeconds(50));
        ulSinkApps.Stop(simStop);

        UdpClientHelper ulPreClient(remoteHostAddr, 9300);
        ulPreClient.SetAttribute("MaxPackets", UintegerValue(5));
        ulPreClient.SetAttribute("Interval", TimeValue(MilliSeconds(15)));
        ulPreClient.SetAttribute("PacketSize", UintegerValue(300));
        ApplicationContainer ulPreApps = ulPreClient.Install(ueNodes.Get(0));
        ulPreApps.Start(MilliSeconds(100));
        ulPreApps.Stop(MilliSeconds(200));

        UdpClientHelper ulPostClient(remoteHostAddr, 9300);
        ulPostClient.SetAttribute("MaxPackets", UintegerValue(6));
        ulPostClient.SetAttribute("Interval", TimeValue(MilliSeconds(15)));
        ulPostClient.SetAttribute("PacketSize", UintegerValue(300));
        ApplicationContainer ulPostApps = ulPostClient.Install(ueNodes.Get(0));
        ulPostApps.Start(MilliSeconds(268));
        ulPostApps.Stop(MilliSeconds(400));

        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 9301));
        ApplicationContainer dlSinkApps = dlSink.Install(ueNodes.Get(0));
        dlSinkApps.Start(MilliSeconds(50));
        dlSinkApps.Stop(simStop);

        UdpClientHelper dlPreClient(ueIpIfaces.GetAddress(0), 9301);
        dlPreClient.SetAttribute("MaxPackets", UintegerValue(5));
        dlPreClient.SetAttribute("Interval", TimeValue(MilliSeconds(15)));
        dlPreClient.SetAttribute("PacketSize", UintegerValue(300));
        ApplicationContainer dlPreApps = dlPreClient.Install(remoteHost);
        dlPreApps.Start(MilliSeconds(100));
        dlPreApps.Stop(MilliSeconds(200));

        UdpClientHelper dlPostClient(ueIpIfaces.GetAddress(0), 9301);
        dlPostClient.SetAttribute("MaxPackets", UintegerValue(6));
        dlPostClient.SetAttribute("Interval", TimeValue(MilliSeconds(15)));
        dlPostClient.SetAttribute("PacketSize", UintegerValue(300));
        ApplicationContainer dlPostApps = dlPostClient.Install(remoteHost);
        dlPostApps.Start(MilliSeconds(268));
        dlPostApps.Stop(MilliSeconds(400));

        Simulator::Schedule(swTime, [&, ulSinkApp = ulSinkApps.Get(0), dlSinkApp = dlSinkApps.Get(0)]() {
            ulRxAtSwitch = DynamicCast<PacketSink>(ulSinkApp)->GetTotalRx();
            dlRxAtSwitch = DynamicCast<PacketSink>(dlSinkApp)->GetTotalRx();
        });

        Simulator::Stop(simStop);
        Simulator::Run();

        const uint64_t ulRxFinal = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        const uint64_t dlRxFinal = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();

        NS_TEST_ASSERT_MSG_GT_OR_EQ(ulProbes.size(),
                                    6u,
                                    "UL slot probes must execute inside the 10 ms GW switchover "
                                    "window");
        for (const auto& p : ulProbes)
        {
            const uint64_t diff = (p.observedSfn >= p.expectedSfn)
                                      ? (p.observedSfn - p.expectedSfn)
                                      : (p.expectedSfn - p.observedSfn);
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                diff,
                1u,
                "Far->Near GW switchover UL PHY SfnSf at "
                    << p.time.As(Time::MS)
                    << " must rewind to Near GW1 UL timeline (observed=" << p.observedSfn
                    << ", expected=" << p.expectedSfn << ")");
        }
        NS_TEST_EXPECT_MSG_GT(ulRxFinal,
                              ulRxAtSwitch,
                              "UL UDP traffic must continue delivering after Far->Near GW "
                              "switchover");
        NS_TEST_EXPECT_MSG_GT(dlRxFinal,
                              dlRxAtSwitch,
                              "DL UDP traffic must continue delivering after Far->Near GW "
                              "switchover");
    }

    void DoRun() override
    {
        RunFarToNearHoE2eScenario("E2E-FarToNear-10degLEO-6.5ms-to-ZenithLEO-2ms-mu1",
                                  1,
                                  MicroSeconds(6500),
                                  MilliSeconds(2),
                                  4,
                                  4,
                                  MilliSeconds(100),
                                  MilliSeconds(105),
                                  MilliSeconds(240));
        RunFarToNearHoE2eScenario("E2E-FarToNear-GEO-270ms-to-LEO-5ms-mu0",
                                  0,
                                  MilliSeconds(270),
                                  MilliSeconds(5),
                                  20,
                                  4,
                                  MilliSeconds(1000),
                                  MilliSeconds(1200),
                                  MilliSeconds(1220));
        RunNearToFarHoE2eScenario();
        RunTransparentGatewaySwitchoverE2eScenario();
    }
};


/**
 * @ingroup tests
 * @brief Spy NrErrorModel wrapper around a concrete NR error model recording every SISO/MIMO
 *        TB decode invocation (HARQ history depth, TBLER, effective SINR).
 */
class UlCqiSpyErrorModel : public NrErrorModel
{
  public:
    /**
     * Recorded TB decodification invocation.
     */
    struct DecodeCall
    {
        std::size_t historySize{0}; ///< Number of prior failed TX outputs passed in history
        double tbler{0.0};          ///< Resulting TB block error rate
        double sinrEff{0.0};        ///< Effective SINR reported by underlying EESM output
    };

    /**
     * Construct a spy wrapper around @p inner.
     *
     * @param inner Underlying concrete NrErrorModel (e.g., NrEesmIrT1).
     */
    explicit UlCqiSpyErrorModel(Ptr<NrErrorModel> inner)
        : m_inner(inner)
    {
    }

    /**
     * Retrieve all recorded decode calls.
     *
     * @return Vector of recorded DecodeCall entries.
     */
    const std::vector<DecodeCall>& GetCalls() const
    {
        return m_calls;
    }

    Ptr<NrErrorModelOutput> GetTbDecodificationStats(const SpectrumValue& sinr,
                                                     const std::vector<int>& map,
                                                     uint32_t size,
                                                     uint8_t mcs,
                                                     const NrErrorModelHistory& history) override
    {
        auto out = m_inner->GetTbDecodificationStats(sinr, map, size, mcs, history);
        auto eesm = DynamicCast<NrEesmErrorModelOutput>(out);
        m_calls.push_back(
            DecodeCall{history.size(), out ? out->m_tbler : 1.0, eesm ? eesm->m_sinrEff : 0.0});
        return out;
    }

    Ptr<NrErrorModelOutput> GetTbDecodificationStatsMimo(
        const std::vector<MimoSinrChunk>& mimoChunks,
        const std::vector<int>& map,
        uint32_t size,
        uint8_t mcs,
        uint8_t rank,
        const NrErrorModelHistory& history) override
    {
        auto out = m_inner->GetTbDecodificationStatsMimo(mimoChunks, map, size, mcs, rank, history);
        auto eesm = DynamicCast<NrEesmErrorModelOutput>(out);
        m_calls.push_back(
            DecodeCall{history.size(), out ? out->m_tbler : 1.0, eesm ? eesm->m_sinrEff : 0.0});
        return out;
    }

    NrSinrMatrix ComputeAvgSinrMimo(const std::vector<MimoSinrChunk>& sinrChunks) override
    {
        return m_inner->ComputeAvgSinrMimo(sinrChunks);
    }

    double GetSpectralEfficiencyForCqi(uint8_t cqi) override
    {
        return m_inner->GetSpectralEfficiencyForCqi(cqi);
    }

    double GetSpectralEfficiencyForMcs(uint8_t mcs) const override
    {
        return m_inner->GetSpectralEfficiencyForMcs(mcs);
    }

    uint32_t GetPayloadSize(uint32_t usefulSc,
                            uint8_t mcs,
                            uint8_t rank,
                            uint32_t rbNum,
                            Mode mode) const override
    {
        return m_inner->GetPayloadSize(usefulSc, mcs, rank, rbNum, mode);
    }

    uint32_t GetMaxCbSize(uint32_t tbSize, uint8_t mcs) const override
    {
        return m_inner->GetMaxCbSize(tbSize, mcs);
    }

    uint8_t GetMaxMcs() const override
    {
        return m_inner->GetMaxMcs();
    }

  private:
    Ptr<NrErrorModel> m_inner;       ///< Underlying concrete error model
    std::vector<DecodeCall> m_calls; ///< Recorded decode calls
};

/**
 * @ingroup tests
 * @brief Minimal NrGnbPhySapUser recording every UL CQI report emitted by NrGnbPhy and
 *        optionally forwarding it to a real NrMacSchedulerNs3 via SchedUlCqiInfoReq().
 */
class UlCqiRecordingPhySapUser : public NrGnbPhySapUser
{
  public:
    /**
     * Captured UL CQI report with simulation timestamp.
     */
    struct UlCqiRecord
    {
        Time time;                                                ///< Timestamp of UlCqiReport()
        NrMacSchedSapProvider::SchedUlCqiInfoReqParameters params; ///< Reported UL CQI parameters
    };

    /**
     * Construct a recording PHY SAP user.
     *
     * @param numRbs Number of RBs in the BWP (1 RB per RBG).
     */
    explicit UlCqiRecordingPhySapUser(uint32_t numRbs)
        : m_numRbs(numRbs)
    {
    }

    /**
     * Attach or detach an NrMacSchedSapProvider to receive forwarded UL CQI reports.
     *
     * @param provider Scheduler SAP provider, or nullptr to disable forwarding.
     */
    void SetSchedProvider(NrMacSchedSapProvider* provider)
    {
        m_schedProvider = provider;
    }

    void ReceivePhyPdu(Ptr<Packet>) override
    {
    }

    void ReceiveControlMessage(Ptr<NrControlMessage>) override
    {
    }

    void SetCurrentSfn(const SfnSf&) override
    {
    }

    void SlotDlIndication(const SfnSf&, LteNrTddSlotType) override
    {
    }

    void SlotUlIndication(const SfnSf&, LteNrTddSlotType) override
    {
    }

    void UlCqiReport(NrMacSchedSapProvider::SchedUlCqiInfoReqParameters ulcqi) override
    {
        m_reports.push_back(UlCqiRecord{Simulator::Now(), ulcqi});
        if (m_schedProvider)
        {
            m_schedProvider->SchedUlCqiInfoReq(ulcqi);
        }
    }

    void ReceiveRachPreamble(uint32_t) override
    {
    }

    void UlHarqFeedback(UlHarqInfo) override
    {
    }

    void BeamChangeReport(BeamId, uint8_t) override
    {
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return 1;
    }

    std::shared_ptr<DciInfoElementTdma> GetDlCtrlDci() const override
    {
        std::vector<bool> mask(m_numRbs, true);
        return std::make_shared<DciInfoElementTdma>(0,
                                                    1,
                                                    DciInfoElementTdma::DL,
                                                    DciInfoElementTdma::CTRL,
                                                    mask);
    }

    std::shared_ptr<DciInfoElementTdma> GetUlCtrlDci() const override
    {
        std::vector<bool> mask(m_numRbs, true);
        return std::make_shared<DciInfoElementTdma>(13,
                                                    1,
                                                    DciInfoElementTdma::UL,
                                                    DciInfoElementTdma::CTRL,
                                                    mask);
    }

    uint8_t GetDlCtrlSymbols() const override
    {
        return 1;
    }

    std::vector<UlCqiRecord> m_reports; ///< All recorded UL CQI reports

  private:
    uint32_t m_numRbs{10};                       ///< Number of RBs in the BWP
    NrMacSchedSapProvider* m_schedProvider{nullptr}; ///< Optional real scheduler target
};

/**
 * @ingroup tests
 * @brief Minimal NrMacSchedSapUser capturing real NrMacSchedulerTdmaRR SlotAllocInfo decisions.
 */
class UlCqiSchedSapUser : public NrMacSchedSapUser
{
  public:
    /**
     * Constructor.
     *
     * @param spectrumModel Spectrum model of the UL BWP.
     * @param cellId Serving cell ID.
     * @param slotPeriod Slot duration for the active numerology.
     */
    UlCqiSchedSapUser(Ptr<const SpectrumModel> spectrumModel, uint16_t cellId, Time slotPeriod)
        : m_spectrumModel(spectrumModel),
          m_cellId(cellId),
          m_slotPeriod(slotPeriod)
    {
    }

    void SchedConfigInd(const SchedConfigIndParameters& params) override
    {
        m_lastAlloc = params.m_slotAllocInfo;
        m_allocHistory.push_back(params.m_slotAllocInfo);
    }

    Ptr<const SpectrumModel> GetSpectrumModel() const override
    {
        return m_spectrumModel;
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return 1;
    }

    uint8_t GetNumHarqProcess() const override
    {
        return 32;
    }

    uint16_t GetBwpId() const override
    {
        return 0;
    }

    uint16_t GetCellId() const override
    {
        return m_cellId;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return m_slotPeriod;
    }

    void BuildRarList(SlotAllocInfo&) override
    {
    }

    std::optional<SlotAllocInfo> m_lastAlloc;  ///< Most recent SlotAllocInfo from scheduler
    std::vector<SlotAllocInfo> m_allocHistory; ///< Full history of scheduled SlotAllocInfo

  private:
    Ptr<const SpectrumModel> m_spectrumModel; ///< BWP spectrum model
    uint16_t m_cellId{1};                     ///< Serving cell ID
    Time m_slotPeriod{MilliSeconds(1)};       ///< Active slot duration
};

/**
 * @ingroup tests
 * @brief No-op NrMacCschedSapUser for standalone NrMacSchedulerTdmaRR wiring.
 */
class UlCqiCschedSapUser : public NrMacCschedSapUser
{
  public:
    void CschedCellConfigCnf(const CschedCellConfigCnfParameters&) override
    {
    }

    void CschedUeConfigCnf(const CschedUeConfigCnfParameters&) override
    {
    }

    void CschedLcConfigCnf(const CschedLcConfigCnfParameters&) override
    {
    }

    void CschedLcReleaseCnf(const CschedLcReleaseCnfParameters&) override
    {
    }

    void CschedUeReleaseCnf(const CschedUeReleaseCnfParameters&) override
    {
    }

    void CschedUeConfigUpdateInd(const CschedUeConfigUpdateIndParameters&) override
    {
    }

    void CschedCellConfigUpdateInd(const CschedCellConfigUpdateIndParameters&) override
    {
    }
};

/**
 * @ingroup tests
 * @brief RAII test rig wiring a real NrGnbPhy event loop (StartSlot / StartVarTti / UlData /
 *        UlCtrl / GenerateDataCqiReport / GenerateMimoDataCqiReport) to a real NrSpectrumPhy,
 *        NrInterference, optional UlCqiSpyErrorModel, and optional real NrMacSchedulerTdmaRR.
 */
struct GnbUlCqiPhyRig
{
    static constexpr uint16_t CELL_ID = 1;       ///< Serving cell ID
    static constexpr uint32_t NUM_RBS = 10;      ///< Exact UL BWP width in RBs (1 RB per RBG)
    static constexpr uint32_t TB_SIZE = 256;     ///< Default UL TB size in bytes
    static constexpr uint8_t DEFAULT_MCS = 4;    ///< Default UL MCS (low waterfall, reliable ACK)
    static constexpr uint8_t LCID = 3;           ///< Logical channel ID for NrRadioBearerTag
    static constexpr double NOISE_PSD = 1.0;     ///< Unit noise PSD so rxPsd == linear SINR
    static constexpr double HIGH_SNR_PSD = 100.0; ///< +20 dB linear SINR

    /**
     * Captured UL HARQ feedback entry.
     */
    struct UlHarqRecord
    {
        Time time;       ///< Feedback emission timestamp
        UlHarqInfo info; ///< Emitted UL HARQ feedback payload
    };

    uint8_t numerology{0};                     ///< Configured NR numerology mu
    NodeContainer gnbNodes;                    ///< Minimal node owning gNB mobility
    Ptr<ConstantPositionMobilityModel> gnbMob; ///< gNB mobility model
    Ptr<ConstantPositionMobilityModel> ueMob;  ///< UE stub mobility model
    Ptr<MultiModelSpectrumChannel> channel;    ///< Spectrum channel
    Ptr<NrAlwaysOnAccessManager> cam;          ///< Always-on channel access manager
    Ptr<NrGnbPhy> gnbPhy;                      ///< Real NrGnbPhy running StartSlot/StartVarTti
    Ptr<NrSpectrumPhy> gnbSpecPhy;             ///< Real gNB NrSpectrumPhy under test
    Ptr<NrSpectrumPhy> ueTxStubPhy;            ///< Minimal UE TX NrSpectrumPhy handle
    Ptr<NrChunkProcessor> dataSinrProc;        ///< Data SISO chunk processor
    Ptr<NrMimoChunkProcessor> dataMimoProc;    ///< Optional Data MIMO chunk processor
    Ptr<UlCqiSpyErrorModel> spyEm;             ///< Optional spy error model
    Ptr<NrMacSchedulerTdmaRR> sched;           ///< Optional real TDMA RR scheduler
    Ptr<NrAmc> ulAmc;                          ///< UL AMC attached to real scheduler
    UlCqiRecordingPhySapUser phySapUser{NUM_RBS}; ///< Recording PHY SAP user
    std::unique_ptr<UlCqiSchedSapUser> schedSapUser; ///< Optional scheduler SAP user
    UlCqiCschedSapUser cschedSapUser;          ///< Optional Csched SAP user

    std::vector<UlHarqRecord> ulHarqRecords;    ///< Captured UL HARQ feedbacks
    std::map<uint16_t, uint32_t> decodedByRnti; ///< Decoded packet count per RNTI
    uint32_t deliveredPackets{0};               ///< Total decoded UL data packets
    uint32_t rxCtrlCount{0};                    ///< Total non-SRS UL CTRL messages received
    std::vector<Time> rxCtrlEndTimes;           ///< EndRxCtrl timestamps for non-SRS UL CTRL

    /**
     * Construct a real NrGnbPhy + NrSpectrumPhy UL CQI test rig.
     *
     * @param mu NR numerology (0, 1, 2, or 4).
     * @param maxTaTol MaxTaResidualTolerance attribute value on gnbSpecPhy.
     * @param enableMimo True to wire NrMimoChunkProcessor -> GenerateMimoDataCqiReport;
     *        false to wire SISO NrChunkProcessor -> GenerateDataCqiReport.
     * @param useSpyErrorModel True to attach UlCqiSpyErrorModel wrapping NrEesmIrT1.
     * @param attachScheduler True to attach a real NrMacSchedulerTdmaRR (FixedMcsUl=false,
     *        StartingMcsUl=0).
     */
    GnbUlCqiPhyRig(uint8_t mu,
                   Time maxTaTol,
                   bool enableMimo,
                   bool useSpyErrorModel = false,
                   bool attachScheduler = false)
        : numerology(mu)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        gnbNodes.Create(1);
        gnbMob = CreateObject<ConstantPositionMobilityModel>();
        gnbMob->SetPosition(Vector(0.0, 0.0, 600000.0));
        gnbNodes.Get(0)->AggregateObject(gnbMob);

        ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(0.0, 0.0, 0.0));

        channel = CreateObject<MultiModelSpectrumChannel>();
        cam = CreateObject<NrAlwaysOnAccessManager>();

        const double centerFreqHz = (mu >= 2) ? 30.0e9 : 1.995e9;
        // 18 * 100 kHz * 2^mu / (12 * 15 kHz * 2^mu) == exact 10 RBs with RbOverhead == 0.
        const uint16_t bwIn100kHz = static_cast<uint16_t>(18u * (1u << mu));

        gnbPhy = CreateObject<NrGnbPhy>();
        gnbPhy->DoSetCellId(CELL_ID);
        gnbPhy->SetBwpId(0);
        gnbPhy->InstallCentralFrequency(centerFreqHz);
        gnbPhy->SetAttribute("Numerology", UintegerValue(mu));
        gnbPhy->SetRbOverhead(0.0);
        gnbPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbPhy->SetN2Delay(2);
        gnbPhy->SetPhySapUser(&phySapUser);
        gnbPhy->SetCam(cam);

        ueTxStubPhy = CreateObject<NrSpectrumPhy>();
        ueTxStubPhy->SetIsGnb(false);
        ueTxStubPhy->SetMobility(ueMob);
        ueTxStubPhy->SetAntenna(CreateObject<UniformPlanarArray>());

        gnbSpecPhy = CreateObject<NrSpectrumPhy>();
        gnbSpecPhy->SetIsGnb(true);
        gnbSpecPhy->InstallPhy(gnbPhy);
        gnbSpecPhy->SetDevice(nullptr);
        gnbSpecPhy->SetMobility(gnbMob);
        gnbSpecPhy->SetChannel(channel);
        gnbSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());
        gnbSpecPhy->SetAttribute("MaxTaResidualTolerance", TimeValue(maxTaTol));
        gnbSpecPhy->SetDataErrorModelEnabled(true);
        gnbSpecPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
        gnbSpecPhy->AssignStreams(1);
        cam->SetNrSpectrumPhy(gnbSpecPhy);

        if (useSpyErrorModel)
        {
            spyEm = CreateObject<UlCqiSpyErrorModel>(CreateObject<NrEesmIrT1>());
            gnbSpecPhy->SetErrorModel(spyEm);
        }

        gnbPhy->InstallSpectrumPhy(gnbSpecPhy);
        gnbPhy->GetGnbCphySapProvider()->SetBandwidth(bwIn100kHz, bwIn100kHz);
        NS_ABORT_MSG_IF(gnbPhy->GetRbNum() != NUM_RBS,
                        "Expected exact 10 RBs in GnbUlCqiPhyRig, got " << gnbPhy->GetRbNum());

        Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(gnbPhy->GetSpectrumModel());
        *noisePsd = NOISE_PSD;
        gnbSpecPhy->SetNoisePowerSpectralDensity(noisePsd);

        // Mirror NrHelper::CreateGnbPhy() chunk-processor wiring for SISO vs MIMO.
        dataSinrProc = Create<NrChunkProcessor>();
        if (!enableMimo)
        {
            dataSinrProc->AddCallback(MakeCallback(&NrGnbPhy::GenerateDataCqiReport, gnbPhy));
        }
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, gnbSpecPhy));
        gnbSpecPhy->AddDataSinrChunkProcessor(dataSinrProc);

        if (enableMimo)
        {
            dataMimoProc = Create<NrMimoChunkProcessor>();
            dataMimoProc->AddCallback(
                MakeCallback(&NrSpectrumPhy::UpdateMimoSinrPerceived, gnbSpecPhy));
            dataMimoProc->AddCallback(MakeCallback(&NrGnbPhy::GenerateMimoDataCqiReport, gnbPhy));
            gnbSpecPhy->AddDataMimoChunkProcessor(dataMimoProc);
        }

        gnbSpecPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](GnbUlCqiPhyRig* rig, const Ptr<Packet>& pkt) {
                ++rig->deliveredPackets;
                NrRadioBearerTag tag;
                if (pkt && pkt->PeekPacketTag(tag))
                {
                    ++rig->decodedByRnti[tag.GetRnti()];
                }
            },
            this));

        gnbSpecPhy->SetPhyRxCtrlEndOkCallback(
            [this](const std::list<Ptr<NrControlMessage>>& msgs, uint32_t) {
                bool sawNonSrs = false;
                for (const auto& msg : msgs)
                {
                    if (msg && msg->GetMessageType() != NrControlMessage::SRS)
                    {
                        ++rxCtrlCount;
                        sawNonSrs = true;
                    }
                }
                if (sawNonSrs)
                {
                    rxCtrlEndTimes.push_back(Simulator::Now());
                }
            });

        gnbSpecPhy->SetPhyUlHarqFeedbackCallback(MakeBoundCallback(
            +[](GnbUlCqiPhyRig* rig, const UlHarqInfo& info) {
                rig->ulHarqRecords.push_back(UlHarqRecord{Simulator::Now(), info});
            },
            this));

        if (attachScheduler)
        {
            sched = CreateObject<NrMacSchedulerTdmaRR>();
            sched->SetAttribute("FixedMcsDl", BooleanValue(true));
            sched->SetAttribute("StartingMcsDl", UintegerValue(0));
            sched->SetAttribute("FixedMcsUl", BooleanValue(false));
            sched->SetAttribute("StartingMcsUl", UintegerValue(0));
            sched->SetAttribute("CqiTimerThreshold", TimeValue(MilliSeconds(500)));
            sched->SetAttribute("EnableHarqReTx", BooleanValue(true));
            sched->SetAttribute("MaxHarqReTx", UintegerValue(3));
            sched->SetAttribute("EnableSrsInUlSlots", BooleanValue(false));
            sched->SetAttribute("EnableSrsInFSlots", BooleanValue(false));

            ulAmc = CreateObject<NrAmc>();
            ulAmc->SetAttribute("ErrorModelType", TypeIdValue(NrEesmIrT1::GetTypeId()));
            sched->InstallDlAmc(CreateObject<NrAmc>());
            sched->InstallUlAmc(ulAmc);
            sched->SetDlCtrlSyms(1);
            sched->SetUlCtrlSyms(1);

            schedSapUser = std::make_unique<UlCqiSchedSapUser>(gnbPhy->GetSpectrumModel(),
                                                               CELL_ID,
                                                               gnbPhy->GetSlotPeriod());
            sched->SetMacSchedSapUser(schedSapUser.get());
            sched->SetMacCschedSapUser(&cschedSapUser);
            phySapUser.SetSchedProvider(sched->GetMacSchedSapProvider());

            NrMacCschedSapProvider::CschedCellConfigReqParameters cellCfg{};
            cellCfg.m_ulBandwidth = NUM_RBS;
            cellCfg.m_dlBandwidth = NUM_RBS;
            sched->GetMacCschedSapProvider()->CschedCellConfigReq(cellCfg);
        }
    }

    /**
     * RAII destructor: detaches callbacks/SAPs, disposes ns-3 objects, and destroys simulator
     * before stack members go out of scope so assertion failures never SIGSEGV.
     */
    ~GnbUlCqiPhyRig()
    {
        phySapUser.SetSchedProvider(nullptr);
        if (sched)
        {
            sched->SetMacSchedSapUser(nullptr);
            sched->SetMacCschedSapUser(nullptr);
            sched->Dispose();
            sched = nullptr;
        }
        if (gnbSpecPhy)
        {
            gnbSpecPhy->SetErrorModel(nullptr);
            gnbSpecPhy->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
            gnbSpecPhy->SetPhyRxCtrlEndOkCallback(nullptr);
            gnbSpecPhy->SetPhyUlHarqFeedbackCallback(
                NrSpectrumPhy::NrPhyUlHarqFeedbackCallback());
            gnbSpecPhy->Dispose();
            gnbSpecPhy = nullptr;
        }
        if (gnbPhy)
        {
            gnbPhy->SetPhySapUser(nullptr);
            gnbPhy->Dispose();
            gnbPhy = nullptr;
        }
        if (ueTxStubPhy)
        {
            ueTxStubPhy->Dispose();
            ueTxStubPhy = nullptr;
        }
        if (cam)
        {
            cam->Dispose();
            cam = nullptr;
        }
        dataSinrProc = nullptr;
        dataMimoProc = nullptr;
        spyEm = nullptr;
        ulAmc = nullptr;
        channel = nullptr;
        gnbMob = nullptr;
        ueMob = nullptr;
        Simulator::Destroy();
    }

    GnbUlCqiPhyRig(const GnbUlCqiPhyRig&) = delete;
    GnbUlCqiPhyRig& operator=(const GnbUlCqiPhyRig&) = delete;

    /**
     * Build SfnSf for monotonic @p slotIdx at the configured numerology.
     *
     * @param slotIdx Monotonic slot index starting from 0.
     * @return Corresponding SfnSf.
     */
    SfnSf MakeSfn(uint32_t slotIdx) const
    {
        SfnSf sfn(0, 0, 0, numerology);
        sfn.Add(slotIdx);
        return sfn;
    }

    /**
     * Build a vector of all RB indices {0 .. NUM_RBS - 1}.
     *
     * @return Vector of all RB indices.
     */
    static std::vector<int> AllRbs()
    {
        std::vector<int> rbs(NUM_RBS);
        std::iota(rbs.begin(), rbs.end(), 0);
        return rbs;
    }

    /**
     * Convert an RB index list to a NUM_RBS boolean RBG bitmask (1 RB per RBG).
     *
     * @param rbs Assigned RB indices.
     * @return Boolean RBG bitmask of length NUM_RBS.
     */
    static std::vector<bool> MakeRbgBitmask(const std::vector<int>& rbs)
    {
        std::vector<bool> mask(NUM_RBS, false);
        for (int rb : rbs)
        {
            mask.at(static_cast<std::size_t>(rb)) = true;
        }
        return mask;
    }

    /**
     * Register a UE and a single UL logical channel (LCID 3, LCG 1) in the real scheduler.
     *
     * @param rnti UE C-RNTI to register.
     */
    void RegisterSchedulerUe(uint16_t rnti)
    {
        NS_ABORT_IF(sched == nullptr);
        NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
        ueCfg.m_rnti = rnti;
        ueCfg.m_beamId = BeamId(0, 0);
        sched->GetMacCschedSapProvider()->CschedUeConfigReq(ueCfg);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcCfg{};
        lcCfg.m_rnti = rnti;
        nr::LogicalChannelConfigListElement_s lc{};
        lc.m_logicalChannelIdentity = LCID;
        lc.m_logicalChannelGroup = 1;
        lc.m_direction = nr::LogicalChannelConfigListElement_s::DIR_UL;
        lc.m_qosBearerType = nr::LogicalChannelConfigListElement_s::QBT_NON_GBR;
        lc.m_fiveQi = 9;
        lcCfg.m_logicalChannelConfigList.push_back(lc);
        sched->GetMacCschedSapProvider()->CschedLcConfigReq(lcCfg);
    }

    /**
     * Deliver a Short BSR (LCG 1) for @p rnti to the real scheduler and trigger UL scheduling
     * for @p slotIdx, returning the produced SlotAllocInfo (which also populates
     * NrMacSchedulerNs3::m_ulAllocationMap).
     *
     * @param slotIdx Target UL slot index.
     * @param rntis UEs to report pending UL BSR for before triggering.
     * @param bsrLevel 5-bit BSR buffer size level for LCG 1.
     * @return SlotAllocInfo emitted by the real scheduler.
     */
    SlotAllocInfo TriggerSchedulerUlSlot(uint32_t slotIdx,
                                         const std::vector<uint16_t>& rntis,
                                         uint8_t bsrLevel = 25)
    {
        NS_ABORT_IF(sched == nullptr || !schedSapUser);
        const SfnSf targetSfn = MakeSfn(slotIdx);

        NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters macCtrl{};
        macCtrl.m_sfnSf = targetSfn;
        for (uint16_t rnti : rntis)
        {
            MacCeElement ce{};
            ce.m_rnti = rnti;
            ce.m_macCeType = MacCeElement::BSR;
            ce.m_macCeValue.m_bufferStatus = {0, bsrLevel, 0, 0};
            macCtrl.m_macCeList.push_back(ce);
        }
        sched->GetMacSchedSapProvider()->SchedUlMacCtrlInfoReq(macCtrl);

        schedSapUser->m_lastAlloc.reset();
        NrMacSchedSapProvider::SchedUlTriggerReqParameters trig{};
        trig.m_snfSf = targetSfn;
        trig.m_slotType = LteNrTddSlotType::UL;
        sched->GetMacSchedSapProvider()->SchedUlTriggerReq(trig);
        NS_ABORT_MSG_IF(!schedSapUser->m_lastAlloc.has_value(),
                        "Real scheduler did not emit SchedConfigInd for slot " << slotIdx);
        return *schedSapUser->m_lastAlloc;
    }

    /**
     * Start the real NrGnbPhy slot event loop at slot 0 (t = 0).
     */
    void StartGnbSlotLoop()
    {
        gnbPhy->ScheduleStartEventLoop(gnbNodes.Get(0)->GetId(), 0, 0, 0);
    }

    /**
     * Construct a UL DATA DciInfoElementTdma.
     *
     * @param rnti UE RNTI.
     * @param symStart Starting OFDM symbol index.
     * @param numSym Number of OFDM symbols.
     * @param harqPid HARQ process ID.
     * @param ndi New Data Indicator (1 = new TB, 0 = retx).
     * @param rv Redundancy Version.
     * @param rbs Assigned RB indices.
     * @param tbSize Transport block size in bytes.
     * @param mcs MCS index.
     * @param harqFeedbackDisabled Rel-17 NTN HARQ feedback disabled flag.
     * @return Allocated DciInfoElementTdma.
     */
    static std::shared_ptr<DciInfoElementTdma> MakeUlDataDci(uint16_t rnti,
                                                             uint8_t symStart,
                                                             uint8_t numSym,
                                                             uint8_t harqPid,
                                                             uint8_t ndi,
                                                             uint8_t rv,
                                                             const std::vector<int>& rbs,
                                                             uint32_t tbSize = TB_SIZE,
                                                             uint8_t mcs = DEFAULT_MCS,
                                                             bool harqFeedbackDisabled = false)
    {
        auto dci = std::make_shared<DciInfoElementTdma>(rnti,
                                                        DciInfoElementTdma::UL,
                                                        symStart,
                                                        numSym,
                                                        mcs,
                                                        1,
                                                        nullptr,
                                                        tbSize,
                                                        ndi,
                                                        rv,
                                                        DciInfoElementTdma::DATA,
                                                        0,
                                                        0);
        dci->m_harqProcess = harqPid;
        dci->m_rbgBitmask = MakeRbgBitmask(rbs);
        dci->m_harqFeedbackDisabled = harqFeedbackDisabled;
        return dci;
    }

    /**
     * Schedule a complete SlotAllocInfo to be installed on NrGnbPhy 1 ns before StartSlot(slotIdx)
     * so NrGnbPhy executes StartSlot -> FillTheEvent -> StartVarTti -> UlData/UlCtrl cleanly.
     *
     * @param slotIdx Target slot index (must be >= 1).
     * @param alloc SlotAllocInfo to install.
     */
    void ScheduleInstallSlotAlloc(uint32_t slotIdx, const SlotAllocInfo& alloc)
    {
        NS_ABORT_MSG_IF(slotIdx == 0, "ScheduleInstallSlotAlloc requires slotIdx >= 1");
        const Time installTime = gnbPhy->GetSlotPeriod() * slotIdx - NanoSeconds(1);
        Simulator::Schedule(installTime, [this, alloc]() {
            gnbPhy->GetPhySapProvider()->SetSlotAllocInfo(alloc);
        });
    }

    /**
     * Build and schedule a UL SlotAllocInfo containing @p ulDataDcis (in non-decreasing symStart
     * order) plus an optional UL CTRL allocation at symbol 13.
     *
     * @param slotIdx Target slot index (must be >= 1).
     * @param ulDataDcis UL DATA DCIs for the slot.
     * @param includeUlCtrlAtSym13 True to append 1-symbol UL CTRL at symbol 13.
     */
    void ScheduleUlSlotAlloc(uint32_t slotIdx,
                             const std::vector<std::shared_ptr<DciInfoElementTdma>>& ulDataDcis,
                             bool includeUlCtrlAtSym13 = true)
    {
        SlotAllocInfo alloc(MakeSfn(slotIdx));
        alloc.m_type = SlotAllocInfo::UL;
        for (const auto& dci : ulDataDcis)
        {
            alloc.m_varTtiAllocInfo.emplace_back(dci);
        }
        if (includeUlCtrlAtSym13)
        {
            alloc.m_varTtiAllocInfo.emplace_back(phySapUser.GetUlCtrlDci());
        }
        alloc.m_numSymAlloc = alloc.GetAllocInfoNumSymbols();
        ScheduleInstallSlotAlloc(slotIdx, alloc);
    }

    /**
     * Build a SpectrumValue carrying @p psdVal on the RBs in @p rbs and 0 elsewhere.
     *
     * @param rbs Active RB indices.
     * @param psdVal PSD value on each active RB.
     * @return Allocated SpectrumValue.
     */
    Ptr<SpectrumValue> MakePsd(const std::vector<int>& rbs, double psdVal) const
    {
        Ptr<SpectrumValue> psd = Create<SpectrumValue>(gnbPhy->GetSpectrumModel());
        *psd = 0.0;
        for (int rb : rbs)
        {
            (*psd)[rb] = psdVal;
        }
        return psd;
    }

    /**
     * Build a 1x1xNUM_RBS channel matrix matching @p psd for MIMO interference evaluation.
     *
     * @param psd Received PSD across RBs.
     * @return Allocated Complex3DVector channel matrix.
     */
    Ptr<MatrixBasedChannelModel::Complex3DVector> MakeChannelMatrix(
        const Ptr<const SpectrumValue>& psd) const
    {
        auto chanMat = Create<MatrixBasedChannelModel::Complex3DVector>(1, 1, NUM_RBS);
        for (uint32_t rb = 0; rb < NUM_RBS; ++rb)
        {
            const double val = psd->ValuesAt(rb);
            if (val > 0.0)
            {
                chanMat->Elem(0, 0, rb) = std::complex<double>(std::sqrt(val), 0.0);
            }
        }
        return chanMat;
    }

    /**
     * Build UL DATA signal parameters for a single UE burst.
     *
     * @param rnti UE RNTI.
     * @param rbs Active RB indices.
     * @param psdVal Received PSD on active RBs (equals linear SINR against unit noise).
     * @param duration Signal duration.
     * @param tbSize Packet payload size in bytes.
     * @param cellId Cell ID carried by the signal.
     * @return Allocated NrSpectrumSignalParametersDataFrame.
     */
    Ptr<NrSpectrumSignalParametersDataFrame> MakeUlDataParams(uint16_t rnti,
                                                              const std::vector<int>& rbs,
                                                              double psdVal,
                                                              Time duration,
                                                              uint32_t tbSize = TB_SIZE,
                                                              uint16_t cellId = CELL_ID) const
    {
        auto params = Create<NrSpectrumSignalParametersDataFrame>();
        params->duration = duration;
        params->txPhy = ueTxStubPhy;
        params->psd = MakePsd(rbs, psdVal);
        params->spectrumChannelMatrix = MakeChannelMatrix(params->psd);
        params->cellId = cellId;
        params->rnti = rnti;
        params->subcarrierSpacingHz = static_cast<double>(gnbPhy->GetSubcarrierSpacing());

        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        Ptr<Packet> pkt = Create<Packet>(tbSize);
        pkt->AddPacketTag(NrRadioBearerTag(rnti, LCID, tbSize));
        pb->AddPacket(pkt);
        params->packetBurst = pb;
        return params;
    }

    /**
     * Build non-SRS UL CTRL (Scheduling Request) signal parameters.
     *
     * @param rnti UE RNTI.
     * @param rbs Active RB indices.
     * @param psdVal Received PSD on active RBs.
     * @param duration Signal duration.
     * @return Allocated NrSpectrumSignalParametersUlCtrlFrame.
     */
    Ptr<NrSpectrumSignalParametersUlCtrlFrame> MakeUlCtrlParams(uint16_t rnti,
                                                                const std::vector<int>& rbs,
                                                                double psdVal,
                                                                Time duration) const
    {
        auto params = Create<NrSpectrumSignalParametersUlCtrlFrame>();
        params->duration = duration;
        params->txPhy = ueTxStubPhy;
        params->psd = MakePsd(rbs, psdVal);
        params->spectrumChannelMatrix = MakeChannelMatrix(params->psd);
        params->cellId = CELL_ID;

        Ptr<NrSRMessage> sr = Create<NrSRMessage>();
        sr->SetRNTI(rnti);
        params->ctrlMsgList.push_back(sr);
        return params;
    }

    /**
     * Schedule an arrival on gnbSpecPhy via StartRx().
     *
     * @param arrivalTime Simulation time of signal arrival.
     * @param params Signal parameters to deliver.
     */
    void ScheduleRx(Time arrivalTime, Ptr<SpectrumSignalParameters> params)
    {
        Simulator::Schedule(arrivalTime, &NrSpectrumPhy::StartRx, gnbSpecPhy, params);
    }

    /**
     * Count recorded UL HARQ ACK or NACK feedbacks.
     *
     * @param ok True to count UlHarqInfo::Ok, false to count UlHarqInfo::NotOk.
     * @return Number of matching UL HARQ records.
     */
    uint32_t CountUlHarq(bool ok) const
    {
        uint32_t count = 0;
        for (const auto& rec : ulHarqRecords)
        {
            if ((ok && rec.info.m_receptionStatus == UlHarqInfo::Ok) ||
                (!ok && rec.info.m_receptionStatus == UlHarqInfo::NotOk))
            {
                ++count;
            }
        }
        return count;
    }
};

/**
 * @ingroup tests
 * @brief Comprehensive component verification for NrGnbPhy::GenerateDataCqiReport() UL CQI
 *        timestamping and NrSpectrumPhy active/pending UL TB binding across:
 *        (1) >= 2 ns positive residual TA on full-slot PUSCH (SISO & MIMO) and cross-slot TA,
 *        (2) Multi-UE TDMA asymmetric-SNR MCS cross-corruption prevention and allocation-map
 *            cleanup in real NrMacSchedulerTdmaRR,
 *        (3) Positive-TA high-offset grants without staleBySpan / staleCloserToNew clobbering
 *            (mu = 2 4-UE TDMA 3-sym at +40 us, mu = 2 1-sym at +20 us, mu = 1 1-sym at +40 us,
 *            mu = 4 consecutive full-slot PUSCH at +35 us),
 *        (4) Standalone GenerateDataCqiReport / GenerateMimoDataCqiReport fallback vs suppression
 *            of unmatched/stray serving-cell UL bursts inside EndRxDataInternal(),
 *        (5) BindPendingTbToActiveRx() age (|origSignalStart - armTime| <= taTol) and
 *            symbol-span/duration compatibility validation,
 *        (6) MaybeCompleteContractedRx() distinctUlAllocation tailTol = min(ulTol, dur - 1 ns)
 *            and non-binding of PSD-rejected overlapping signals,
 *        (7) Deferred NDI == 1 HARQ reset executing on in-flight burst completion even when the
 *            newly armed NDI == 1 burst never arrives, and
 *        (8) TA-deferred UL DATA CQI stamping with simultaneous arrival (now == m_firstRxStart)
 *            genuinely exercising StartRxDataInternal(..., isDeferred = true).
 *        References: 3GPP TS 38.213 Sec. 4.2, TS 38.133 Sec. 7.1A.
 */
class NrNtnGnbPhyUlCqiTimestampAndBindingTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnGnbPhyUlCqiTimestampAndBindingTestCase()
        : TestCase("Verify NrGnbPhy UL CQI timestamping and NrSpectrumPhy UL TB binding under "
                   "residual TA per TS 38.213 Sec. 4.2 and TS 38.133 Sec. 7.1A")
    {
    }

  private:
    /**
     * Calibrate deterministic 2-attempt LDPC SINR operating points on NrEesmIrT1 for
     * @p tbSize bytes and @p mcs over @p rbBitmap.
     *
     * @param sm Spectrum model.
     * @param rbBitmap Active RB indices.
     * @param tbSize Transport block size in bytes.
     * @param mcs MCS index.
     * @param outFail1Pass2Db Output SINR in dB where 1-TX TBLER == 1.0 and 2-TX TBLER == 0.0.
     * @param outHighDb Output SINR in dB where 1-TX TBLER == 0.0.
     * @return True if calibration located a deterministic operating point.
     */
    static bool CalibrateTwoAttemptSinr(const Ptr<const SpectrumModel>& sm,
                                        const std::vector<int>& rbBitmap,
                                        uint32_t tbSize,
                                        uint8_t mcs,
                                        double& outFail1Pass2Db,
                                        double& outHighDb)
    {
        Ptr<NrEesmIrT1> em = CreateObject<NrEesmIrT1>();
        auto evalTbler = [&](double sinrDb, uint32_t numPrior) {
            SpectrumValue sinr(sm);
            sinr += std::pow(10.0, sinrDb / 10.0);
            NrErrorModel::NrErrorModelHistory hist;
            for (uint32_t i = 0; i < numPrior; ++i)
            {
                hist.push_back(em->GetTbDecodificationStats(sinr, rbBitmap, tbSize, mcs, hist));
            }
            return em->GetTbDecodificationStats(sinr, rbBitmap, tbSize, mcs, hist)->m_tbler;
        };
        auto findCliff = [&](uint32_t numPrior) {
            double lo = -30.0;
            double hi = 40.0;
            for (int iter = 0; iter < 60; ++iter)
            {
                const double mid = 0.5 * (lo + hi);
                if (evalTbler(mid, numPrior) > 0.5)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            return 0.5 * (lo + hi);
        };

        const double cliff1 = findCliff(0);
        const double cliff2 = findCliff(1);
        outHighDb = cliff1 + 10.0;

        double sum = 0.0;
        uint32_t cnt = 0;
        for (int i = 0; i <= 200; ++i)
        {
            const double s = cliff2 + (cliff1 - cliff2) * (static_cast<double>(i) / 200.0);
            if (evalTbler(s, 0) >= 1.0 && evalTbler(s, 1) <= 0.0)
            {
                sum += s;
                ++cnt;
            }
        }
        if (cnt == 0)
        {
            return false;
        }
        outFail1Pass2Db = sum / static_cast<double>(cnt);
        return true;
    }

    /**
     * Find the UL DATA DCI for @p rnti inside a SlotAllocInfo, or nullptr if absent.
     *
     * @param alloc Scheduled SlotAllocInfo.
     * @param rnti Target UE RNTI.
     * @return Matching UL DATA DCI or nullptr.
     */
    static std::shared_ptr<DciInfoElementTdma> FindUlDataDci(const SlotAllocInfo& alloc,
                                                             uint16_t rnti)
    {
        for (const auto& v : alloc.m_varTtiAllocInfo)
        {
            if (v.m_dci && v.m_dci->m_format == DciInfoElementTdma::UL &&
                v.m_dci->m_type == DciInfoElementTdma::DATA && v.m_dci->m_rnti == rnti)
            {
                return v.m_dci;
            }
        }
        return nullptr;
    }

    /**
     * Sub-test 1: Verify exact >= 2 ns positive residual TA boundary on full-slot PUSCH
     * (symStart = 0, numSym = 13) for BOTH SISO and MIMO paths with real NrMacSchedulerTdmaRR
     * (MCS adaptation from initial MCS 0 + zero m_ulAllocationMap leak), and cross-slot
     * positive TA (+25 us at mu = 2) stamping the true slot N instead of mutated slot N + 1.
     */
    void RunPositiveResidualTaBoundary2NsAndCrossSlotCheck()
    {
        // 1a: Exact +2 ns positive residual TA boundary at mu = 0 (SISO and MIMO)
        for (bool enableMimo : {false, true})
        {
            const std::string tag = enableMimo ? "1a-MIMO(+2ns)" : "1a-SISO(+2ns)";
            GnbUlCqiPhyRig rig(0, MicroSeconds(50), enableMimo, false, true);
            rig.RegisterSchedulerUe(1);

            const auto allRbs = GnbUlCqiPhyRig::AllRbs();
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            constexpr double HIGH_LIN_SINR = 316.227766; // +25 dB

            const SlotAllocInfo slot1Alloc = rig.TriggerSchedulerUlSlot(1, {1}, 25);
            const auto dci1 = FindUlDataDci(slot1Alloc, 1);
            NS_TEST_ASSERT_MSG_NE(dci1, nullptr, tag << ": scheduler must grant slot 1 UL DATA");
            NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(dci1->m_symStart),
                                  0u,
                                  tag << ": single-UE full-slot PUSCH must start at symbol 0");
            NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(dci1->m_numSym),
                                  13u,
                                  tag << ": single-UE full-slot PUSCH must span 13 symbols");
            NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(dci1->m_mcs),
                                  0u,
                                  tag << ": initial UL MCS before CQI must start at MCS 0");

            rig.StartGnbSlotLoop();
            rig.ScheduleInstallSlotAlloc(1, slot1Alloc);

            // NrUePhy::UlData() transmits over [t_UE + 1 ns, t_UE + 13*T_sym - 1 ns].
            // Adding exact +2 ns residual TA pushes EndRxData 1 ns PAST StartVarTti(UlCtrl)
            // at slot1_start + 13 * T_sym, where mutable m_currSymStart is already 13.
            const Time arrTime = slotPeriod * 1 + NanoSeconds(1) + NanoSeconds(2);
            const Time dataDur = symPeriod * dci1->m_numSym - NanoSeconds(2);
            rig.ScheduleRx(
                arrTime,
                rig.MakeUlDataParams(1, allRbs, HIGH_LIN_SINR, dataDur, dci1->m_tbSize));

            uint8_t adaptedMcs = 0;
            uint8_t postProbeMcs = 0;
            Simulator::Schedule(slotPeriod * 2 + MicroSeconds(50), [&]() {
                const SlotAllocInfo slot3Alloc = rig.TriggerSchedulerUlSlot(3, {1}, 25);
                const auto dci3 = FindUlDataDci(slot3Alloc, 1);
                if (dci3)
                {
                    adaptedMcs = dci3->m_mcs;
                }
                // Black-box m_ulAllocationMap leak probe: if slot 1 (symStart = 0) leaked
                // unconsumed in m_ulAllocationMap, feeding a low-SINR CQI for (slot 1, sym 0)
                // would match the leaked entry and crash UE 1's MCS back to 0.
                NrMacSchedSapProvider::SchedUlCqiInfoReqParameters probe{};
                probe.m_sfnSf = rig.MakeSfn(1);
                probe.m_symStart = 0;
                probe.m_ulCqi.m_type = UlCqiInfo::PUSCH;
                probe.m_ulCqi.m_sinr.assign(GnbUlCqiPhyRig::NUM_RBS, 0.01);
                rig.sched->GetMacSchedSapProvider()->SchedUlCqiInfoReq(probe);

                const SlotAllocInfo slot4Alloc = rig.TriggerSchedulerUlSlot(4, {1}, 25);
                const auto dci4 = FindUlDataDci(slot4Alloc, 1);
                if (dci4)
                {
                    postProbeMcs = dci4->m_mcs;
                }
            });

            Simulator::Stop(slotPeriod * 5);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  tag << ": +2 ns TA full-slot PUSCH TB must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 1u, tag << ": UL TB must HARQ ACK");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  1u,
                                  tag << ": exactly 1 UL CQI report must be emitted");
            if (!rig.phySapUser.m_reports.empty())
            {
                const auto& rep = rig.phySapUser.m_reports[0].params;
                NS_TEST_EXPECT_MSG_EQ(rep.m_sfnSf,
                                      rig.MakeSfn(1),
                                      tag << ": UL CQI m_sfnSf must match slot 1");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rep.m_symStart),
                                      0u,
                                      tag << ": UL CQI m_symStart must be 0 (not overwritten 13 by "
                                             "StartVarTti(UlCtrl) at +2 ns residual TA)");
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                static_cast<uint32_t>(adaptedMcs),
                15u,
                tag << ": real NrMacSchedulerTdmaRR UL MCS must adapt up from initial MCS 0 "
                       "under +2 ns residual TA (got MCS "
                    << static_cast<uint32_t>(adaptedMcs) << ")");
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(postProbeMcs),
                static_cast<uint32_t>(adaptedMcs),
                tag << ": slot 1 (symStart=0) must be erased from m_ulAllocationMap without leak");
        }

        // 1b: Cross-slot positive residual TA (+25 us at mu = 2, T_sym = 17.857 us, tol = 50 us)
        // pushes EndRxData past BOTH StartVarTti(UlCtrl, sym 13) AND StartSlot(slot 2).
        for (bool enableMimo : {false, true})
        {
            const std::string tag = enableMimo ? "1b-MIMO(cross-slot)" : "1b-SISO(cross-slot)";
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), enableMimo);
            const auto allRbs = GnbUlCqiPhyRig::AllRbs();
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1, {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, 0, 1, 0, allRbs)});
            // Slot 2 has a different UE starting at symStart = 2 so both m_currentSlot (2) and
            // m_currSymStart (2) differ from slot 1's (slot 1, symStart = 0).
            rig.ScheduleUlSlotAlloc(2, {GnbUlCqiPhyRig::MakeUlDataDci(2, 2, 10, 1, 1, 0, allRbs)});

            const Time arrTime = slotPeriod * 1 + MicroSeconds(25) + NanoSeconds(1);
            const Time dataDur = symPeriod * 13 - NanoSeconds(2);
            rig.ScheduleRx(arrTime,
                           rig.MakeUlDataParams(1, allRbs, GnbUlCqiPhyRig::HIGH_SNR_PSD, dataDur));

            Simulator::Stop(slotPeriod * 4);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1], 1u, tag << ": slot 1 TB must decode");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  1u,
                                  tag << ": expected 1 UL CQI report for cross-slot burst");
            if (!rig.phySapUser.m_reports.empty())
            {
                const auto& rep = rig.phySapUser.m_reports[0];
                NS_TEST_ASSERT_MSG_GT(
                    rep.time,
                    slotPeriod * 2,
                    tag << ": test setup must fire EndRxData strictly after StartSlot(slot 2)");
                NS_TEST_EXPECT_MSG_EQ(rep.params.m_sfnSf,
                                      rig.MakeSfn(1),
                                      tag << ": cross-slot UL CQI must stamp slot 1, not mutated "
                                             "m_currentSlot (slot 2)");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rep.params.m_symStart),
                                      0u,
                                      tag << ": cross-slot UL CQI must stamp symStart 0");
            }
        }
    }

    /**
     * Sub-test 2: Multi-UE TDMA PUSCH with strongly asymmetric SNRs (UE 1 at +6 dB, UE 2 at
     * +25 dB) under +5 ns positive residual TA (both SISO and MIMO) wired to real
     * NrMacSchedulerTdmaRR. Verifies StartVarTti(UE 2) intervening before UE 1's EndRxData
     * never applies UE 1's low SINR to UE 2's UL MCS and leaves zero m_ulAllocationMap leaks.
     */
    void RunMultiUeTdmaAsymmetricSinrCrossCorruptionCheck()
    {
        for (bool enableMimo : {false, true})
        {
            const std::string tag = enableMimo ? "2-MIMO(TDMA)" : "2-SISO(TDMA)";
            GnbUlCqiPhyRig rig(0, MicroSeconds(50), enableMimo, false, true);
            rig.RegisterSchedulerUe(1);
            rig.RegisterSchedulerUe(2);

            const auto allRbs = GnbUlCqiPhyRig::AllRbs();
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            constexpr double UE1_LOW_SINR = 4.0;          // +6 dB -> distinct mid-low MCS
            constexpr double UE2_HIGH_SINR = 316.227766;  // +25 dB -> high MCS (>= 20)

            const SlotAllocInfo slot1Alloc = rig.TriggerSchedulerUlSlot(1, {1, 2}, 25);
            const auto dci1 = FindUlDataDci(slot1Alloc, 1);
            const auto dci2 = FindUlDataDci(slot1Alloc, 2);
            NS_TEST_ASSERT_MSG_NE(dci1, nullptr, tag << ": scheduler must grant UE 1 in slot 1");
            NS_TEST_ASSERT_MSG_NE(dci2, nullptr, tag << ": scheduler must grant UE 2 in slot 1");
            NS_TEST_ASSERT_MSG_NE(dci1->m_symStart,
                                  dci2->m_symStart,
                                  tag << ": TDMA UEs must have distinct m_symStart");

            // Order by symbol start so firstUe ends right after secondUe's StartVarTti runs.
            const auto firstDci = (dci1->m_symStart < dci2->m_symStart) ? dci1 : dci2;
            const auto secondDci = (dci1->m_symStart < dci2->m_symStart) ? dci2 : dci1;
            const uint16_t lowRnti = firstDci->m_rnti;
            const uint16_t highRnti = secondDci->m_rnti;

            rig.StartGnbSlotLoop();
            rig.ScheduleInstallSlotAlloc(1, slot1Alloc);

            // Both UEs carry +5 ns residual TA: firstUe ends 4 ns AFTER StartVarTti(secondUe)
            // overwrites m_currSymStart; secondUe ends 4 ns AFTER StartVarTti(UlCtrl).
            const Time arr1 = slotPeriod * 1 + symPeriod * firstDci->m_symStart + NanoSeconds(6);
            const Time dur1 = symPeriod * firstDci->m_numSym - NanoSeconds(2);
            const Time arr2 = slotPeriod * 1 + symPeriod * secondDci->m_symStart + NanoSeconds(6);
            const Time dur2 = symPeriod * secondDci->m_numSym - NanoSeconds(2);

            rig.ScheduleRx(
                arr1,
                rig.MakeUlDataParams(lowRnti, allRbs, UE1_LOW_SINR, dur1, firstDci->m_tbSize));
            rig.ScheduleRx(
                arr2,
                rig.MakeUlDataParams(highRnti, allRbs, UE2_HIGH_SINR, dur2, secondDci->m_tbSize));

            uint8_t lowUeNextMcs = 255;
            uint8_t highUeNextMcs = 0;
            uint8_t lowUePostProbeMcs = 255;
            uint8_t highUePostProbeMcs = 0;
            Simulator::Schedule(slotPeriod * 2 + MicroSeconds(50), [&]() {
                const SlotAllocInfo slot3Alloc = rig.TriggerSchedulerUlSlot(3, {1, 2}, 25);
                if (const auto d = FindUlDataDci(slot3Alloc, lowRnti))
                {
                    lowUeNextMcs = d->m_mcs;
                }
                if (const auto d = FindUlDataDci(slot3Alloc, highRnti))
                {
                    highUeNextMcs = d->m_mcs;
                }

                // Probe both slot-1 symStarts with opposite extreme SINRs to detect any leak.
                for (uint8_t sym : {firstDci->m_symStart, secondDci->m_symStart})
                {
                    NrMacSchedSapProvider::SchedUlCqiInfoReqParameters probe{};
                    probe.m_sfnSf = rig.MakeSfn(1);
                    probe.m_symStart = sym;
                    probe.m_ulCqi.m_type = UlCqiInfo::PUSCH;
                    probe.m_ulCqi.m_sinr.assign(GnbUlCqiPhyRig::NUM_RBS,
                                                sym == firstDci->m_symStart ? 1000.0 : 0.001);
                    rig.sched->GetMacSchedSapProvider()->SchedUlCqiInfoReq(probe);
                }

                const SlotAllocInfo slot4Alloc = rig.TriggerSchedulerUlSlot(4, {1, 2}, 25);
                if (const auto d = FindUlDataDci(slot4Alloc, lowRnti))
                {
                    lowUePostProbeMcs = d->m_mcs;
                }
                if (const auto d = FindUlDataDci(slot4Alloc, highRnti))
                {
                    highUePostProbeMcs = d->m_mcs;
                }
            });

            Simulator::Stop(slotPeriod * 5);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[lowRnti],
                                  1u,
                                  tag << ": first TDMA UE must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[highRnti],
                                  1u,
                                  tag << ": second TDMA UE must decode cleanly");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  2u,
                                  tag << ": both TDMA UEs must emit UL CQI reports");
            if (rig.phySapUser.m_reports.size() >= 2 &&
                !rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.empty() &&
                !rig.phySapUser.m_reports[1].params.m_ulCqi.m_sinr.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(rig.phySapUser.m_reports[0].params.m_symStart),
                    static_cast<uint32_t>(firstDci->m_symStart),
                    tag << ": first TDMA UE CQI must stamp its own symStart (not "
                           "second UE's symStart)");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(rig.phySapUser.m_reports[1].params.m_symStart),
                    static_cast<uint32_t>(secondDci->m_symStart),
                    tag << ": second TDMA UE CQI must stamp its own symStart "
                           "(not UlCtrl symStart 13)");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.at(0),
                    UE1_LOW_SINR,
                    1e-2,
                    tag << ": first CQI report must carry first UE's low SINR");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.phySapUser.m_reports[1].params.m_ulCqi.m_sinr.at(0),
                    UE2_HIGH_SINR,
                    1e-1,
                    tag << ": second CQI report must carry second UE's high SINR");
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                static_cast<uint32_t>(highUeNextMcs),
                18u,
                tag << ": high-SNR TDMA UE 2 UL MCS must reach >= 18 without cross-corruption "
                       "from low-SNR UE 1 (got MCS "
                    << static_cast<uint32_t>(highUeNextMcs) << ")");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                static_cast<uint32_t>(lowUeNextMcs),
                1u,
                tag << ": low-SNR TDMA UE 1 (+6 dB) UL MCS must adapt above MCS 0 (got MCS "
                    << static_cast<uint32_t>(lowUeNextMcs) << ")");
            NS_TEST_EXPECT_MSG_LT(static_cast<uint32_t>(lowUeNextMcs),
                                  static_cast<uint32_t>(highUeNextMcs),
                                  tag << ": low-SNR UE 1 UL MCS must remain strictly below "
                                         "high-SNR UE 2 UL MCS");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(lowUePostProbeMcs),
                                  static_cast<uint32_t>(lowUeNextMcs),
                                  tag << ": first TDMA UE allocation must not leak in "
                                         "m_ulAllocationMap");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(highUePostProbeMcs),
                                  static_cast<uint32_t>(highUeNextMcs),
                                  tag << ": second TDMA UE allocation must not leak in "
                                         "m_ulAllocationMap");
        }
    }

    /**
     * Sub-test 3 (Round-2 Audit Requirement 1): Verify AddExpectedTb() does NOT use staleBySpan
     * or staleCloserToNew heuristics that clobber legitimate in-flight positive-TA TBs within
     * MaxTaResidualTolerance = 50 us whenever tau > (T_next - T_prev) / 2:
     *  - 3a: mu = 2, 4-UE TDMA 3-sym grants at +40 us TA,
     *  - 3b: mu = 2, 1-sym grants at +20 us TA (>= +18 us, multi-UE adjacent & same-UE spaced),
     *  - 3c: mu = 1, 1-sym grants at +40 us TA (>= +36 us, multi-UE adjacent & same-UE spaced),
     *  - 3d: mu = 4, consecutive full-slot PUSCH for same UE at +35 us TA (>= +32 us).
     */
    void RunNoStaleBySpanOrCloserToNewClobberingCheck()
    {
        const auto allRbs = GnbUlCqiPhyRig::AllRbs();

        // 3a: mu = 2, 4-UE TDMA 3-sym grants (symStart = 0, 3, 6, 9) at +40 us TA (tol = 50 us).
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), true);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time taErr = MicroSeconds(40);
            const std::array<uint8_t, 4> symStarts = {0, 3, 6, 9};
            const std::array<double, 4> snrs = {10.0, 40.0, 160.0, 640.0};

            std::vector<std::shared_ptr<DciInfoElementTdma>> dcis;
            for (std::size_t i = 0; i < 4; ++i)
            {
                dcis.push_back(GnbUlCqiPhyRig::MakeUlDataDci(static_cast<uint16_t>(i + 1),
                                                             symStarts[i],
                                                             3,
                                                             static_cast<uint8_t>(i),
                                                             1,
                                                             0,
                                                             allRbs));
            }

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1, dcis);

            const Time dur = symPeriod * 3 - NanoSeconds(2);
            for (std::size_t i = 0; i < 4; ++i)
            {
                const Time arr = slotPeriod * 1 + symPeriod * symStarts[i] + taErr + NanoSeconds(1);
                rig.ScheduleRx(
                    arr,
                    rig.MakeUlDataParams(static_cast<uint16_t>(i + 1), allRbs, snrs[i], dur));
            }

            Simulator::Stop(slotPeriod * 4);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  4u,
                                  "3a (mu=2 4-UE TDMA 3-sym @ +40us): all 4 UEs must decode");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true),
                                  4u,
                                  "3a (mu=2 4-UE TDMA 3-sym @ +40us): all 4 UEs must HARQ ACK");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  4u,
                                  "3a (mu=2 4-UE TDMA 3-sym @ +40us): expected 4 UL CQI reports");
            for (std::size_t i = 0; i < std::min<std::size_t>(4u, rig.phySapUser.m_reports.size());
                 ++i)
            {
                const auto& rep = rig.phySapUser.m_reports[i].params;
                NS_TEST_EXPECT_MSG_EQ(rep.m_sfnSf,
                                      rig.MakeSfn(1),
                                      "3a: UE " << (i + 1) << " UL CQI must stamp slot 1");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rep.m_symStart),
                                      static_cast<uint32_t>(symStarts[i]),
                                      "3a: UE " << (i + 1) << " UL CQI must stamp symStart "
                                                << static_cast<uint32_t>(symStarts[i]));
                if (!rep.m_ulCqi.m_sinr.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(rep.m_ulCqi.m_sinr.at(0),
                                              snrs[i],
                                              snrs[i] * 1e-2,
                                              "3a: UE " << (i + 1) << " UL CQI SINR must match");
                }
            }
        }

        // 3b: mu = 2, 1-sym grants at +20 us TA (>= +18 us, T_sym = 17.857 us < 20 us <= 50 us).
        // Tests both adjacent multi-UE (syms 0, 1, 2) and same-UE spaced 1-sym grants (syms 5, 7).
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), false);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time taErr = MicroSeconds(20);
            const Time oneSymDur = symPeriod - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1,
                                    {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 1, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(2, 1, 1, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(3, 2, 1, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(4, 5, 1, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(4, 7, 1, 1, 1, 0, allRbs)});

            const std::array<std::tuple<uint16_t, uint8_t, double>, 5> bursts = {
                {{1, 0, 20.0}, {2, 1, 80.0}, {3, 2, 160.0}, {4, 5, 30.0}, {4, 7, 250.0}}};
            for (const auto& [rnti, sym, snr] : bursts)
            {
                const Time arr = slotPeriod * 1 + symPeriod * sym + taErr + NanoSeconds(1);
                rig.ScheduleRx(arr, rig.MakeUlDataParams(rnti, allRbs, snr, oneSymDur));
            }

            Simulator::Stop(slotPeriod * 4);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  5u,
                                  "3b (mu=2 1-sym @ +20us): all 5 1-sym grants must decode");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true),
                                  5u,
                                  "3b (mu=2 1-sym @ +20us): all 5 1-sym grants must HARQ ACK");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  5u,
                                  "3b (mu=2 1-sym @ +20us): expected 5 UL CQI reports");
            for (std::size_t i = 0;
                 i < std::min(bursts.size(), rig.phySapUser.m_reports.size());
                 ++i)
            {
                const auto& [rnti, sym, snr] = bursts[i];
                const auto& rep = rig.phySapUser.m_reports[i].params;
                NS_TEST_EXPECT_MSG_EQ(rep.m_sfnSf, rig.MakeSfn(1), "3b: wrong slot on burst " << i);
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rep.m_symStart),
                                      static_cast<uint32_t>(sym),
                                      "3b: wrong symStart for RNTI " << rnti << " burst " << i);
                if (!rep.m_ulCqi.m_sinr.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(rep.m_ulCqi.m_sinr.at(0),
                                              snr,
                                              snr * 1e-2,
                                              "3b: wrong SINR for RNTI " << rnti << " burst " << i);
                }
            }
        }

        // 3c: mu = 1, 1-sym grants at +40 us TA (>= +36 us, T_sym = 35.714 us < 40 us <= 50 us).
        // Tests adjacent multi-UE (syms 0, 1) and same-UE spaced 1-sym grants (syms 4, 6).
        {
            GnbUlCqiPhyRig rig(1, MicroSeconds(50), false);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time taErr = MicroSeconds(40);
            const Time oneSymDur = symPeriod - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1,
                                    {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 1, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(2, 1, 1, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(3, 4, 1, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(3, 6, 1, 1, 1, 0, allRbs)});

            const std::array<std::tuple<uint16_t, uint8_t, double>, 4> bursts = {
                {{1, 0, 25.0}, {2, 1, 120.0}, {3, 4, 45.0}, {3, 6, 300.0}}};
            for (const auto& [rnti, sym, snr] : bursts)
            {
                const Time arr = slotPeriod * 1 + symPeriod * sym + taErr + NanoSeconds(1);
                rig.ScheduleRx(arr, rig.MakeUlDataParams(rnti, allRbs, snr, oneSymDur));
            }

            Simulator::Stop(slotPeriod * 4);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  4u,
                                  "3c (mu=1 1-sym @ +40us): all 4 1-sym grants must decode");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true),
                                  4u,
                                  "3c (mu=1 1-sym @ +40us): all 4 1-sym grants must HARQ ACK");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  4u,
                                  "3c (mu=1 1-sym @ +40us): expected 4 UL CQI reports");
            for (std::size_t i = 0;
                 i < std::min(bursts.size(), rig.phySapUser.m_reports.size());
                 ++i)
            {
                const auto& [rnti, sym, snr] = bursts[i];
                const auto& rep = rig.phySapUser.m_reports[i].params;
                NS_TEST_EXPECT_MSG_EQ(rep.m_sfnSf, rig.MakeSfn(1), "3c: wrong slot on burst " << i);
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rep.m_symStart),
                                      static_cast<uint32_t>(sym),
                                      "3c: wrong symStart for RNTI " << rnti << " burst " << i);
                if (!rep.m_ulCqi.m_sinr.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(rep.m_ulCqi.m_sinr.at(0),
                                              snr,
                                              snr * 1e-2,
                                              "3c: wrong SINR for RNTI " << rnti << " burst " << i);
                }
            }
        }

        // 3d: mu = 4, consecutive full-slot PUSCH (symStart = 0, numSym = 13, T_slot = 62.5 us)
        // for the SAME UE in slots 1 and 2 at +35 us TA (>= +32 us > T_slot / 2 = 31.25 us).
        {
            GnbUlCqiPhyRig rig(4, MicroSeconds(50), true);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time taErr = MicroSeconds(35);
            const Time dataDur = symPeriod * 13 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1, {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, 0, 1, 0, allRbs)});
            rig.ScheduleUlSlotAlloc(2, {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, 1, 1, 0, allRbs)});

            rig.ScheduleRx(slotPeriod * 1 + taErr + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, 20.0, dataDur));
            rig.ScheduleRx(slotPeriod * 2 + taErr + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, 300.0, dataDur));

            Simulator::Stop(slotPeriod * 6);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  2u,
                                  "3d (mu=4 full-slot @ +35us): both consecutive slot TBs for "
                                  "same RNTI must decode cleanly");
            NS_TEST_ASSERT_MSG_EQ(rig.ulHarqRecords.size(),
                                  2u,
                                  "3d (mu=4 full-slot @ +35us): expected 2 UL HARQ feedbacks");
            if (rig.ulHarqRecords.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[0].info.m_harqProcessId,
                                      0u,
                                      "3d: slot 1 burst must complete against HARQ PID 0");
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[0].info.m_receptionStatus,
                                      UlHarqInfo::Ok,
                                      "3d: slot 1 burst must ACK");
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[1].info.m_harqProcessId,
                                      1u,
                                      "3d: slot 2 burst must complete against HARQ PID 1");
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[1].info.m_receptionStatus,
                                      UlHarqInfo::Ok,
                                      "3d: slot 2 burst must ACK");
            }
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  2u,
                                  "3d (mu=4 full-slot @ +35us): expected 2 UL CQI reports");
            if (rig.phySapUser.m_reports.size() >= 2 &&
                !rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.empty() &&
                !rig.phySapUser.m_reports[1].params.m_ulCqi.m_sinr.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_sfnSf,
                                      rig.MakeSfn(1),
                                      "3d: first CQI must stamp slot 1 (not mutated slot 2)");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(rig.phySapUser.m_reports[0].params.m_symStart),
                    0u,
                    "3d: first CQI must stamp symStart 0");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.at(0),
                    20.0,
                    0.2,
                    "3d: first CQI must carry slot 1 SINR");
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[1].params.m_sfnSf,
                                      rig.MakeSfn(2),
                                      "3d: second CQI must stamp slot 2");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(rig.phySapUser.m_reports[1].params.m_symStart),
                    0u,
                    "3d: second CQI must stamp symStart 0");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.phySapUser.m_reports[1].params.m_ulCqi.m_sinr.at(0),
                    300.0,
                    3.0,
                    "3d: second CQI must carry slot 2 SINR");
            }
        }
    }

    /**
     * Sub-test 4 (Round-2 Audit Requirement 2): Verify NrGnbPhy::GenerateDataCqiReport()
     * distinguishes standalone unit-test calls outside EndRxDataInternal() (keeping fallback to
     * (m_currentSlot, m_currSymStart)) from unmatched/stray serving-cell UL bursts inside
     * EndRxDataInternal() (which MUST NOT fall back to mutable (m_currentSlot, m_currSymStart)
     * and cross-corrupt unrelated UEs in NrMacSchedulerNs3::m_ulAllocationMap).
     */
    void RunStandaloneVsStrayUnmatchedBurstCqiSuppressionCheck()
    {
        // 4a: Standalone calls outside EndRxDataInternal() keep (m_currentSlot, m_currSymStart).
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), true);
            const auto allRbs = GnbUlCqiPhyRig::AllRbs();
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(2, {GnbUlCqiPhyRig::MakeUlDataDci(1, 4, 5, 0, 1, 0, allRbs)});

            // Invoke GenerateDataCqiReport and GenerateMimoDataCqiReport directly outside
            // EndRxDataInternal() while NrGnbPhy is at (slot 2, symStart = 4).
            Simulator::Schedule(slotPeriod * 2 + symPeriod * 4 + NanoSeconds(100), [&]() {
                SpectrumValue sisoSinr(rig.gnbPhy->GetSpectrumModel());
                sisoSinr = 50.0;
                rig.gnbPhy->GenerateDataCqiReport(sisoSinr);

                NrSinrMatrix mat{1, GnbUlCqiPhyRig::NUM_RBS};
                for (std::size_t rb = 0; rb < GnbUlCqiPhyRig::NUM_RBS; ++rb)
                {
                    mat(0, rb) = 120.0;
                }
                rig.gnbPhy->GenerateMimoDataCqiReport(
                    {MimoSinrChunk{mat, 1, GnbUlCqiPhyRig::CELL_ID, MicroSeconds(10)}});
            });

            Simulator::Stop(slotPeriod * 3);
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  2u,
                                  "4a: standalone SISO and MIMO CQI calls outside EndRxData must "
                                  "still emit UL CQI reports");
            if (rig.phySapUser.m_reports.size() >= 2 &&
                !rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.empty() &&
                !rig.phySapUser.m_reports[1].params.m_ulCqi.m_sinr.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_sfnSf,
                                      rig.MakeSfn(2),
                                      "4a: standalone SISO call must fall back to m_currentSlot");
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_symStart,
                                      4u,
                                      "4a: standalone SISO call must fall back to m_currSymStart");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.at(0),
                    50.0,
                    1e-6,
                    "4a: standalone SISO SINR mismatch");
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[1].params.m_sfnSf,
                                      rig.MakeSfn(2),
                                      "4a: standalone MIMO call must fall back to m_currentSlot");
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[1].params.m_symStart,
                                      4u,
                                      "4a: standalone MIMO call must fall back to m_currSymStart");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.phySapUser.m_reports[1].params.m_ulCqi.m_sinr.at(0),
                    120.0,
                    1e-6,
                    "4a: standalone MIMO SINR mismatch");
            }
        }

        // 4b: Stray/unmatched serving-cell UL burst inside EndRxDataInternal() (SISO & MIMO)
        // must NOT fall back to (m_currentSlot, m_currSymStart) or corrupt UE 2 in
        // NrMacSchedulerNs3::m_ulAllocationMap.
        for (bool enableMimo : {false, true})
        {
            const std::string tag = enableMimo ? "4b-MIMO(stray)" : "4b-SISO(stray)";
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), enableMimo, false, true);
            rig.RegisterSchedulerUe(2);

            const auto allRbs = GnbUlCqiPhyRig::AllRbs();
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            constexpr double STRAY_LOW_SINR = 0.01;
            constexpr double UE2_HIGH_SINR = 316.227766; // +25 dB

            const SlotAllocInfo slot1Alloc = rig.TriggerSchedulerUlSlot(1, {2}, 25);
            const auto dci2 = FindUlDataDci(slot1Alloc, 2);
            NS_TEST_ASSERT_MSG_NE(dci2, nullptr, tag << ": scheduler must grant UE 2 in slot 1");

            rig.StartGnbSlotLoop();
            rig.ScheduleInstallSlotAlloc(1, slot1Alloc);

            // At t_slot1 + 1 ns, while NrGnbPhy is at (slot 1, symStart = 0) with UE 2's
            // ExpectedTb pending and m_ulAllocationMap[slot 1] waiting for symStart = 0, a stray
            // serving-cell UL burst from unscheduled RNTI 99 (deep-fade SINR 0.01, 1 sym) arrives
            // and completes EndRxDataInternal() BEFORE UE 2 arrives at +25 us (within 50 us tol).
            const Time strayArr = slotPeriod * 1 + NanoSeconds(1);
            const Time strayDur = symPeriod - NanoSeconds(2);
            rig.ScheduleRx(strayArr, rig.MakeUlDataParams(99, allRbs, STRAY_LOW_SINR, strayDur));

            std::size_t reportsAfterStray = 999;
            Simulator::Schedule(strayArr + strayDur + NanoSeconds(10), [&]() {
                reportsAfterStray = rig.phySapUser.m_reports.size();
            });

            // UE 2's real PUSCH arrives at +25 us (<= 50 us taTol) after the stray burst ends.
            const Time ue2Arr = slotPeriod * 1 + MicroSeconds(25);
            const Time ue2Dur = symPeriod * dci2->m_numSym - NanoSeconds(2);
            rig.ScheduleRx(
                ue2Arr,
                rig.MakeUlDataParams(2, allRbs, UE2_HIGH_SINR, ue2Dur, dci2->m_tbSize));

            uint8_t ue2NextMcs = 0;
            Simulator::Schedule(slotPeriod * 3 + MicroSeconds(50), [&]() {
                const SlotAllocInfo slot4Alloc = rig.TriggerSchedulerUlSlot(4, {2}, 25);
                if (const auto d = FindUlDataDci(slot4Alloc, 2))
                {
                    ue2NextMcs = d->m_mcs;
                }
            });

            Simulator::Stop(slotPeriod * 5);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                reportsAfterStray,
                0u,
                tag << ": unmatched stray serving-cell UL burst inside EndRxDataInternal() must "
                       "NOT emit a fallback UL CQI report");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[99],
                                  0u,
                                  tag << ": unscheduled stray RNTI 99 must not decode");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2],
                                  1u,
                                  tag << ": UE 2's pending ExpectedTb must survive stray burst "
                                         "and decode cleanly");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  1u,
                                  tag << ": only UE 2's matched PUSCH burst may emit UL CQI");
            if (!rig.phySapUser.m_reports.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_sfnSf,
                                      rig.MakeSfn(1),
                                      tag << ": UE 2 UL CQI must stamp slot 1");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(rig.phySapUser.m_reports[0].params.m_symStart),
                    static_cast<uint32_t>(dci2->m_symStart),
                    tag << ": UE 2 UL CQI must stamp UE 2 symStart");
                if (!rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(
                        rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.at(0),
                        UE2_HIGH_SINR,
                        1e-1,
                        tag << ": UE 2 UL CQI must carry UE 2 high SINR");
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                static_cast<uint32_t>(ue2NextMcs),
                18u,
                tag << ": UE 2 UL MCS in real NrMacSchedulerTdmaRR must reach >= 18 without "
                       "stray-burst cross-corruption (got MCS "
                    << static_cast<uint32_t>(ue2NextMcs) << ")");
        }
    }

    /**
     * Sub-test 5 (Round-2 Audit Requirement 3): Verify BindPendingTbToActiveRx() validates BOTH
     * |origSignalStart - armTime| <= taTol AND symbol-span/duration compatibility before moving
     * a pending m_transportBlocks[rnti] entry into m_activeRxTransportBlocks, discarding expired
     * or incompatible pending entries so unreceived prior-slot TBs never bind to a later burst.
     */
    void RunBindPendingTbAgeAndDurationValidationCheck()
    {
        const auto allRbs = GnbUlCqiPhyRig::AllRbs();

        // 5a: Expired unreceived prior-slot TB (age = 500 us >> 50 us taTol) must be discarded
        // and never bound to a later stray burst carrying the same RNTI and duration.
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), false);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur12 = symPeriod * 12 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            // Arm UE 1 in slot 1 (t = 250 us), but slot 1 RF burst never arrives.
            rig.ScheduleUlSlotAlloc(1, {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 12, 0, 1, 0, allRbs)});
            // Slot 3 (t = 750 us, age 500 us >> 50 us): no grant for UE 1, stray burst arrives.
            rig.ScheduleRx(slotPeriod * 3 + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, GnbUlCqiPhyRig::HIGH_SNR_PSD, dur12));

            Simulator::Stop(slotPeriod * 5);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  0u,
                                  "5a: expired slot-1 pending TB must not decode slot-3 burst");
            NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords.size(),
                                  0u,
                                  "5a: expired slot-1 pending TB must not emit UL HARQ feedback");
            NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  0u,
                                  "5a: expired slot-1 pending TB must not emit UL CQI report");
        }

        // 5b: Expired unreceived slot-1 TB (PID 0) discarded when slot-2 burst arrives 15 us
        // early (negative residual TA within 50 us of slot 2, but 235 us > 50 us from slot 1).
        // Slot 2's AddExpectedTb (PID 1) then late-binds to the active RX cleanly.
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), true);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur12 = symPeriod * 12 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1, {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 12, 0, 1, 0, allRbs)});
            rig.ScheduleUlSlotAlloc(2, {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 12, 1, 1, 0, allRbs)});

            // Slot 1 never arrives; slot 2 arrives 15 us early at t_slot2 - 15 us.
            rig.ScheduleRx(slotPeriod * 2 - MicroSeconds(15),
                           rig.MakeUlDataParams(1, allRbs, GnbUlCqiPhyRig::HIGH_SNR_PSD, dur12));

            Simulator::Stop(slotPeriod * 4);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  "5b: early-arriving slot-2 burst must decode against slot-2 TB");
            NS_TEST_ASSERT_MSG_EQ(rig.ulHarqRecords.size(),
                                  1u,
                                  "5b: expected 1 UL HARQ feedback");
            if (!rig.ulHarqRecords.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[0].info.m_harqProcessId,
                                      1u,
                                      "5b: must bind slot-2 PID 1, not expired slot-1 PID 0");
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[0].info.m_receptionStatus,
                                      UlHarqInfo::Ok,
                                      "5b: slot-2 burst must HARQ ACK");
            }
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  1u,
                                  "5b: expected 1 UL CQI report for slot-2 burst");
            if (!rig.phySapUser.m_reports.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_sfnSf,
                                      rig.MakeSfn(2),
                                      "5b: UL CQI must stamp slot 2, not expired slot 1");
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_symStart,
                                      0u,
                                      "5b: UL CQI must stamp symStart 0");
            }
        }

        // 5c: Symbol-span/duration-incompatible pending TB within taTol (both shorter-expected
        // vs longer-burst and longer-expected vs shorter-burst) must be rejected and discarded.
        for (bool expectShorter : {true, false})
        {
            const std::string tag =
                expectShorter ? "5c(exp2sym-rx12sym)" : "5c(exp12sym-rx2sym)";
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), false);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const uint8_t expNumSym = expectShorter ? 2 : 12;
            const uint8_t rxNumSym = expectShorter ? 12 : 2;
            const Time rxDur = symPeriod * rxNumSym - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(
                1,
                {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, expNumSym, 0, 1, 0, allRbs)});
            // Arrives within +5 us (<= 50 us taTol), but 10 symbols incompatible in duration.
            rig.ScheduleRx(slotPeriod * 1 + MicroSeconds(5),
                           rig.MakeUlDataParams(1, allRbs, GnbUlCqiPhyRig::HIGH_SNR_PSD, rxDur));

            Simulator::Stop(slotPeriod * 3);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  0u,
                                  tag << ": duration-incompatible pending TB must not bind");
            NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords.size(),
                                  0u,
                                  tag << ": duration-incompatible burst must not emit UL HARQ");
            NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  0u,
                                  tag << ": duration-incompatible burst must not emit UL CQI");
        }
    }

    /**
     * Sub-test 6 (Round-2 Audit Requirement 4A & 4B): Verify MaybeCompleteContractedRx() uses
     * tailTol = min(ulTol, m_firstRxDuration - 1 ns) (NOT m_firstRxDuration / 2) when
     * distinctUlAllocation is true (via m_transportBlocks or overlapping PSD), keeps simultaneous
     * same-allocation OFDMA un-flushed, and never binds PSD-rejected overlapping signals into
     * m_activeRxTransportBlocks.
     */
    void RunDistinctUlAllocationTailTolAndPsdRejectionCheck()
    {
        const auto allRbs = GnbUlCqiPhyRig::AllRbs();
        const std::vector<int> lowRbs{0, 1, 2, 3, 4};
        const std::vector<int> highRbs{5, 6, 7, 8, 9};

        // 6a: distinctUlAllocation confirmed via m_transportBlocks AND overlapping PSD with
        // m_firstRxDuration / 2 (26.78 us) < rem (40 us) <= min(ulTol=50 us, dur - 1 ns).
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), true);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur3 = symPeriod * 3 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1,
                                    {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 3, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(2, 3, 3, 0, 1, 0, allRbs)});

            // UE 1 has +40 us TA; UE 2 has 0 TA -> at UE 2 arrival (slot1 + 3*T_sym + 1 ns),
            // UE 1 still has rem = 39.998 us > dur3 / 2 (26.784 us), <= min(50 us, dur3 - 1 ns).
            rig.ScheduleRx(slotPeriod * 1 + MicroSeconds(40) + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, 40.0, dur3));
            rig.ScheduleRx(slotPeriod * 1 + symPeriod * 3 + NanoSeconds(1),
                           rig.MakeUlDataParams(2, allRbs, 300.0, dur3));

            Simulator::Stop(slotPeriod * 3);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  "6a: UE 1 must complete early cleanly and decode");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2],
                                  1u,
                                  "6a: UE 2 must start cleanly after UE 1 flush and decode");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 2u, "6a: both UEs must HARQ ACK");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  2u,
                                  "6a: both distinct TDMA allocations must emit UL CQI reports");
            if (rig.phySapUser.m_reports.size() >= 2 &&
                !rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.empty() &&
                !rig.phySapUser.m_reports[1].params.m_ulCqi.m_sinr.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_symStart,
                                      0u,
                                      "6a: UE 1 CQI must stamp symStart 0");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.phySapUser.m_reports[0].params.m_ulCqi.m_sinr.at(0),
                    40.0,
                    0.5,
                    "6a: UE 1 SINR must be free of phantom UE 2 interference");
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[1].params.m_symStart,
                                      3u,
                                      "6a: UE 2 CQI must stamp symStart 3");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.phySapUser.m_reports[1].params.m_ulCqi.m_sinr.at(0),
                    300.0,
                    3.0,
                    "6a: UE 2 SINR must be free of phantom UE 1 interference");
            }
        }

        // 6b: distinctUlAllocation confirmed via m_transportBlocks even on DISJOINT RBs
        // (UE 1 on RBs 0..4 at symStart 0, UE 2 on RBs 5..9 at symStart 3, rem = 40 us > dur/2).
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), false);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur3 = symPeriod * 3 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1,
                                    {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 3, 0, 1, 0, lowRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(2, 3, 3, 0, 1, 0, highRbs)});

            rig.ScheduleRx(slotPeriod * 1 + MicroSeconds(40) + NanoSeconds(1),
                           rig.MakeUlDataParams(1, lowRbs, 40.0, dur3));
            rig.ScheduleRx(slotPeriod * 1 + symPeriod * 3 + NanoSeconds(1),
                           rig.MakeUlDataParams(2, highRbs, 300.0, dur3));

            Simulator::Stop(slotPeriod * 3);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1], 1u, "6b: UE 1 must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2], 1u, "6b: UE 2 must decode cleanly");
            NS_TEST_ASSERT_MSG_EQ(
                rig.phySapUser.m_reports.size(),
                2u,
                "6b: disjoint-RB distinct TDMA allocations must flush UE 1 and emit 2 CQIs");
            if (rig.phySapUser.m_reports.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_symStart,
                                      0u,
                                      "6b: UE 1 CQI must stamp symStart 0");
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[1].params.m_symStart,
                                      3u,
                                      "6b: UE 2 CQI must stamp symStart 3");
            }
        }

        // 6c: distinctUlAllocation confirmed via overlapping PSD even when UE 2 arrives 2 us
        // early BEFORE StartVarTti(UE 2) arms m_transportBlocks[2] (rem = 42 us > dur / 2).
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), true);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur3 = symPeriod * 3 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1,
                                    {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 3, 0, 1, 0, allRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(2, 3, 3, 0, 1, 0, allRbs)});

            // UE 1 arrives at +40 us; UE 2 arrives at 3*T_sym - 2 us (2 us before AddExpectedTb(2),
            // rem = 42 us > dur3 / 2, overlapping PSD on allRbs).
            rig.ScheduleRx(slotPeriod * 1 + MicroSeconds(40) + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, 40.0, dur3));
            rig.ScheduleRx(slotPeriod * 1 + symPeriod * 3 - MicroSeconds(2),
                           rig.MakeUlDataParams(2, allRbs, 300.0, dur3));

            Simulator::Stop(slotPeriod * 3);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  "6c: overlapping-PSD early UE 2 must flush UE 1 cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2],
                                  1u,
                                  "6c: early UE 2 must late-bind at StartVarTti(UE 2) and decode");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  2u,
                                  "6c: expected 2 UL CQI reports");
            if (rig.phySapUser.m_reports.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_symStart,
                                      0u,
                                      "6c: UE 1 CQI must stamp symStart 0");
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[1].params.m_symStart,
                                      3u,
                                      "6c: UE 2 CQI must stamp symStart 3");
            }
        }

        // 6d: Negative control: simultaneous same-allocation OFDMA (same symStart = 0, disjoint
        // RBs, 10 us TA skew <= 50 us) MUST NOT flush UE 1 early.
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), true);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur3 = symPeriod * 3 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1,
                                    {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 3, 0, 1, 0, lowRbs),
                                     GnbUlCqiPhyRig::MakeUlDataDci(2, 0, 3, 0, 1, 0, highRbs)});

            rig.ScheduleRx(slotPeriod * 1 + NanoSeconds(1),
                           rig.MakeUlDataParams(1, lowRbs, 40.0, dur3));
            rig.ScheduleRx(slotPeriod * 1 + MicroSeconds(10),
                           rig.MakeUlDataParams(2, highRbs, 300.0, dur3));

            Simulator::Stop(slotPeriod * 3);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1], 1u, "6d: OFDMA UE 1 must decode");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2], 1u, "6d: OFDMA UE 2 must decode");
            NS_TEST_ASSERT_MSG_EQ(
                rig.phySapUser.m_reports.size(),
                1u,
                "6d: simultaneous OFDMA UEs must share one RX window (1 combined UL CQI report)");
            if (!rig.phySapUser.m_reports.empty())
            {
                const auto& rep = rig.phySapUser.m_reports[0].params;
                NS_TEST_EXPECT_MSG_EQ(rep.m_sfnSf,
                                      rig.MakeSfn(1),
                                      "6d: OFDMA CQI must stamp slot 1");
                NS_TEST_EXPECT_MSG_EQ(rep.m_symStart, 0u, "6d: OFDMA CQI must stamp symStart 0");
                if (rep.m_ulCqi.m_sinr.size() >= 6)
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(rep.m_ulCqi.m_sinr.at(0),
                                              40.0,
                                              0.5,
                                              "6d: OFDMA CQI RB 0 must carry UE 1 SINR");
                    NS_TEST_EXPECT_MSG_EQ_TOL(rep.m_ulCqi.m_sinr.at(5),
                                              300.0,
                                              3.0,
                                              "6d: OFDMA CQI RB 5 must carry UE 2 SINR");
                }
            }
        }

        // 6e (Clause 4B): PSD-rejected overlapping signal (rem = 222 us >> ulTol = 50 us so UE 1
        // cannot be flushed early) must NOT be bound into m_activeRxTransportBlocks.
        {
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), false, true);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur13 = symPeriod * 13 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            rig.ScheduleUlSlotAlloc(1, {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, 0, 1, 0, allRbs)});

            // UE 1 arrives at slot 1 + 5 ns (+5 ns TA -> ends past UlCtrl at sym 13), high PSD.
            rig.ScheduleRx(slotPeriod * 1 + NanoSeconds(6),
                           rig.MakeUlDataParams(1, allRbs, 1000.0, dur13));

            // At slot 1 + 10 us (startSkew = 10 us <= 50 us, rem = 222 us >> 50 us ulTol),
            // arm a pending ExpectedTb for UE 2 (symStart = 1) and inject an overlapping-PSD
            // signal from UE 2 with weak PSD = 1.0 (UE 1 keeps +27 dB SINR).
            Simulator::Schedule(slotPeriod * 1 + MicroSeconds(10), [&]() {
                ExpectedTb ue2Tb(1,
                                 GnbUlCqiPhyRig::TB_SIZE,
                                 GnbUlCqiPhyRig::DEFAULT_MCS,
                                 1,
                                 2,
                                 allRbs,
                                 0,
                                 0,
                                 false,
                                 1,
                                 13,
                                 rig.MakeSfn(1),
                                 false);
                rig.gnbSpecPhy->AddExpectedTb(ue2Tb);
                rig.gnbSpecPhy->StartRx(rig.MakeUlDataParams(2, allRbs, 1.0, dur13));
            });

            Simulator::Stop(slotPeriod * 3);
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  "6e: active UE 1 must decode cleanly despite weak PSD collider");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2],
                                  0u,
                                  "6e: PSD-rejected overlapping UE 2 must not decode");
            NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords.size(),
                                  1u,
                                  "6e: PSD-rejected UE 2 must emit zero UL HARQ feedback");
            if (!rig.ulHarqRecords.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[0].info.m_rnti,
                                      1u,
                                      "6e: sole UL HARQ feedback must belong to UE 1");
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[0].info.m_receptionStatus,
                                      UlHarqInfo::Ok,
                                      "6e: UE 1 must HARQ ACK");
            }
            NS_TEST_EXPECT_MSG_EQ(
                rig.spyEm->GetCalls().size(),
                1u,
                "6e: PSD-rejected UE 2 must NOT be bound into m_activeRxTransportBlocks or "
                "evaluated by the error model");
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  1u,
                                  "6e: UE 1 must emit exactly 1 UL CQI report");
            if (!rig.phySapUser.m_reports.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.phySapUser.m_reports[0].params.m_sfnSf,
                                      rig.MakeSfn(1),
                                      "6e: UE 1 UL CQI must stamp slot 1");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(rig.phySapUser.m_reports[0].params.m_symStart),
                    0u,
                    "6e: UE 1 UL CQI must stamp symStart 0 (uncorrupted by PSD-rejected UE 2 "
                    "symStart 1 or UlCtrl symStart 13)");
            }
        }
    }

    /**
     * Sub-test 7 (Round-2 Audit Requirement 4C): Verify deferred NDI == 1 HARQ reset:
     *  - When a new NDI == 1 TB is armed on the SAME (rnti, pid) while an earlier burst on that
     *    HARQ process is still in-flight, the HARQ soft buffer and decoded flag are NOT clobbered
     *    before the in-flight burst completes, AND
     *  - The deferred NDI == 1 reset executes when the in-flight burst completes EVEN IF the
     *    newly armed NDI == 1 burst never arrives (tested for both in-flight decode success ->
     *    cleared decoded flag, and in-flight decode failure -> cleared soft buffer).
     */
    void RunDeferredNdiHarqResetOnInflightCompletionCheck()
    {
        const auto allRbs = GnbUlCqiPhyRig::AllRbs();
        constexpr uint32_t CAL_TB_SIZE = 512;
        constexpr uint8_t CAL_MCS = 14;

        // 7a: In-flight NDI == 0 retx SUCCEEDS via soft combining while mid-flight NDI == 1 on
        // same (rnti = 1, pid = 4) is armed and NEVER arrives -> subsequent NDI == 0 of TB #2
        // must NOT be falsely suppressed as already decoded.
        {
            GnbUlCqiPhyRig rig(4, MicroSeconds(50), false, true);
            double fail1Pass2Db = 0.0;
            double highDb = 0.0;
            NS_TEST_ASSERT_MSG_EQ(CalibrateTwoAttemptSinr(rig.gnbPhy->GetSpectrumModel(),
                                                          allRbs,
                                                          CAL_TB_SIZE,
                                                          CAL_MCS,
                                                          fail1Pass2Db,
                                                          highDb),
                                  true,
                                  "7a: failed to calibrate 2-attempt LDPC SINR operating point");
            const double fail1Pass2Lin = std::pow(10.0, fail1Pass2Db / 10.0);
            const double highLin = std::pow(10.0, highDb / 10.0);

            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur13 = symPeriod * 13 - NanoSeconds(2);
            constexpr uint8_t PID = 4;

            rig.StartGnbSlotLoop();

            // Slot 1: TB #1 attempt 1 (NDI = 1, RV = 0) fails, populating soft buffer (history = 1).
            rig.ScheduleUlSlotAlloc(
                1,
                {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, PID, 1, 0, allRbs, CAL_TB_SIZE, CAL_MCS,
                                               true)});
            rig.ScheduleRx(slotPeriod * 1 + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, fail1Pass2Lin, dur13, CAL_TB_SIZE));

            // Slot 4: TB #1 attempt 2 (NDI = 0, RV = 1) arrives at +35 us TA (in-flight across
            // slot 5 start at t = 5 * 62.5 us = 312.5 us!).
            rig.ScheduleUlSlotAlloc(
                4,
                {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, PID, 0, 1, allRbs, CAL_TB_SIZE, CAL_MCS,
                                               true)});
            rig.ScheduleRx(slotPeriod * 4 + MicroSeconds(35) + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, fail1Pass2Lin, dur13, CAL_TB_SIZE));

            // Slot 5: TB #2 attempt 1 (NDI = 1, RV = 0) armed on SAME (rnti = 1, PID = 4) while
            // slot 4 is STILL IN-FLIGHT! Slot 5 RF burst NEVER ARRIVES.
            rig.ScheduleUlSlotAlloc(
                5,
                {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, PID, 1, 0, allRbs, CAL_TB_SIZE, CAL_MCS,
                                               true)});

            // Slot 10: TB #2 attempt 2 (NDI = 0, RV = 1) at high SNR must NOT be suppressed as
            // already-decoded because the deferred NDI = 1 reset from slot 5 cleared PID 4.
            rig.ScheduleUlSlotAlloc(
                10,
                {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, PID, 0, 1, allRbs, CAL_TB_SIZE, CAL_MCS,
                                               true)});
            rig.ScheduleRx(slotPeriod * 10 + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, highLin, dur13, CAL_TB_SIZE));

            Simulator::Stop(slotPeriod * 14);
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().size(),
                                  3u,
                                  "7a: all 3 received bursts (TB1#1, TB1#2, TB2#2) must invoke "
                                  "error model (TB2#2 must not be suppressed as already-decoded)");
            if (rig.spyEm->GetCalls().size() >= 1)
            {
                NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls()[0].historySize,
                                      0u,
                                      "7a: TB #1 attempt 1 must start with empty soft buffer");
            }
            if (rig.spyEm->GetCalls().size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls()[1].historySize,
                                      1u,
                                      "7a: mid-flight NDI==1 in slot 5 must DEFER HARQ reset so "
                                      "in-flight slot-4 TB #1 retx still sees historySize == 1");
                NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls()[1].tbler,
                                      0.0,
                                      "7a: slot-4 TB #1 retx must combine and achieve TBLER == 0");
            }
            if (rig.spyEm->GetCalls().size() >= 3)
            {
                NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls()[2].historySize,
                                      0u,
                                      "7a: slot-10 TB #2 retx must see clean empty soft buffer");
            }
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  2u,
                                  "7a: both TB #1 (slot 4) and TB #2 (slot 10) must be delivered "
                                  "even though slot-5 NDI==1 burst never arrived");
        }

        // 7b: In-flight burst FAILS (leaving failed output in soft buffer) while mid-flight
        // NDI == 1 on same (rnti = 1, pid = 5) is armed and NEVER arrives -> deferred NDI == 1
        // reset must flush the soft buffer on slot-4 completion so slot-10 TB #2 (NDI == 0)
        // sees historySize == 0 and does NOT illegally combine with TB #1.
        {
            GnbUlCqiPhyRig rig(4, MicroSeconds(50), false, true);
            double fail1Pass2Db = 0.0;
            double highDb = 0.0;
            NS_TEST_ASSERT_MSG_EQ(CalibrateTwoAttemptSinr(rig.gnbPhy->GetSpectrumModel(),
                                                          allRbs,
                                                          CAL_TB_SIZE,
                                                          CAL_MCS,
                                                          fail1Pass2Db,
                                                          highDb),
                                  true,
                                  "7b: failed to calibrate 2-attempt LDPC SINR operating point");
            const double fail1Pass2Lin = std::pow(10.0, fail1Pass2Db / 10.0);

            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time dur13 = symPeriod * 13 - NanoSeconds(2);
            constexpr uint8_t PID = 5;

            rig.StartGnbSlotLoop();

            // Slot 4: TB #1 attempt 1 (NDI = 1, fail1Pass2) arrives at +35 us TA -> FAILS at
            // 343.03 us (after slot 5 arms NDI = 1 at 312.5 us).
            rig.ScheduleUlSlotAlloc(
                4,
                {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, PID, 1, 0, allRbs, CAL_TB_SIZE, CAL_MCS,
                                               true)});
            rig.ScheduleRx(slotPeriod * 4 + MicroSeconds(35) + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, fail1Pass2Lin, dur13, CAL_TB_SIZE));

            // Slot 5: TB #2 attempt 1 (NDI = 1) armed mid-flight on SAME PID 5; NEVER arrives.
            rig.ScheduleUlSlotAlloc(
                5,
                {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, PID, 1, 0, allRbs, CAL_TB_SIZE, CAL_MCS,
                                               true)});

            // Slot 10: TB #2 attempt 2 (NDI = 0, fail1Pass2) must see historySize == 0 and FAIL
            // (must NOT combine with slot-4 TB #1's stale soft buffer).
            rig.ScheduleUlSlotAlloc(
                10,
                {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 13, PID, 0, 1, allRbs, CAL_TB_SIZE, CAL_MCS,
                                               true)});
            rig.ScheduleRx(slotPeriod * 10 + NanoSeconds(1),
                           rig.MakeUlDataParams(1, allRbs, fail1Pass2Lin, dur13, CAL_TB_SIZE));

            Simulator::Stop(slotPeriod * 14);
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().size(),
                                  2u,
                                  "7b: both slot-4 TB #1 and slot-10 TB #2 must invoke error "
                                  "model");
            if (rig.spyEm->GetCalls().size() >= 1)
            {
                NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls()[0].historySize,
                                      0u,
                                      "7b: slot-4 TB #1 attempt 1 must have historySize == 0");
            }
            if (rig.spyEm->GetCalls().size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rig.spyEm->GetCalls()[1].historySize,
                    0u,
                    "7b: deferred NDI==1 reset must flush slot-4 failed soft buffer on completion "
                    "even when slot-5 NDI==1 burst never arrived");
                NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls()[1].tbler,
                                      1.0,
                                      "7b: slot-10 TB #2 at fail1Pass2Db must fail without "
                                      "combining stale TB #1 history");
            }
            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  0u,
                                  "7b: neither single-attempt fail1Pass2Db burst may decode");
        }
    }

    /**
     * Sub-test 8 (Round-2 Audit Requirement 5 + Requirement 3): Verify TA-deferred UL DATA CQI
     * stamping when UL DATA arrives simultaneously with UL CTRL (now == m_firstRxStart), so
     * MaybeCompleteContractedRx() does NOT flush UL CTRL early and StartRxDataInternal(...,
     * isDeferred = true) is genuinely exercised. Also verifies BindPendingTbToActiveRx() checks
     * |origSignalStart - armTime| <= taTol using origSignalStart (40 us <= 50 us) rather than
     * deferred wakeup time (57.86 us > 50 us), for both SISO and MIMO paths.
     */
    void RunTaDeferredUlDataCqiStampSimultaneousArrivalCheck()
    {
        const auto allRbs = GnbUlCqiPhyRig::AllRbs();
        for (bool enableMimo : {false, true})
        {
            const std::string tag = enableMimo ? "8-MIMO(deferred)" : "8-SISO(deferred)";
            GnbUlCqiPhyRig rig(2, MicroSeconds(50), enableMimo);
            const Time slotPeriod = rig.gnbPhy->GetSlotPeriod();
            const Time symPeriod = rig.gnbPhy->GetSymbolPeriod();
            const Time ctrlDur = symPeriod;
            const Time dataDur = symPeriod * 12 - NanoSeconds(2);

            rig.StartGnbSlotLoop();
            // Slot 1 arms UE 1 at t_slot1 (symStart = 0, numSym = 12) + UlCtrl at sym 13.
            rig.ScheduleUlSlotAlloc(1, {GnbUlCqiPhyRig::MakeUlDataDci(1, 0, 12, 0, 1, 0, allRbs)});
            // Slot 2 mutates m_currentSlot = 2 and m_currSymStart = 3 BEFORE deferred UL DATA
            // finishes at t0 + dataDur = 290 us + 214.282 us = 504.282 us (> t_slot2 = 500 us).
            rig.ScheduleUlSlotAlloc(2, {GnbUlCqiPhyRig::MakeUlDataDci(2, 3, 8, 1, 1, 0, allRbs)});

            // Schedule UL CTRL and UE 1 UL DATA at the EXACT SAME timestamp t0 = t_slot1 + 40 us
            // (now == m_firstRxStart). UL CTRL is scheduled first so StartRxUlCtrl sets
            // m_state = RX_UL_CTRL and m_firstRxStart = t0; then StartRxData sees
            // now == m_firstRxStart (MaybeCompleteContractedRx returns without flushing) and
            // defers UL DATA to t0 + ctrlDur + 1 ns (isDeferred = true).
            // Note: origSignalStart - armTime = 40 us <= 50 us, whereas deferred wakeup time
            // now - armTime = 57.858 us > 50 us.
            const Time t0 = slotPeriod * 1 + MicroSeconds(40);
            rig.ScheduleRx(t0,
                           rig.MakeUlCtrlParams(10, allRbs, GnbUlCqiPhyRig::HIGH_SNR_PSD, ctrlDur));
            rig.ScheduleRx(t0,
                           rig.MakeUlDataParams(1, allRbs, GnbUlCqiPhyRig::HIGH_SNR_PSD, dataDur));

            Simulator::Stop(slotPeriod * 4);
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.rxCtrlCount,
                                  1u,
                                  tag << ": preceding UL CTRL must complete cleanly");
            NS_TEST_ASSERT_MSG_EQ(rig.rxCtrlEndTimes.size(),
                                  1u,
                                  tag << ": expected 1 EndRxCtrl timestamp");
            if (!rig.rxCtrlEndTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rig.rxCtrlEndTimes[0],
                    t0 + ctrlDur,
                    tag << ": UL CTRL must complete at full t0 + ctrlDur (proving simultaneous "
                           "arrival exercised StartRxDataInternal(..., isDeferred=true) rather "
                           "than early flush in MaybeCompleteContractedRx)");
            }
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  tag << ": TA-deferred UL DATA must bind using origSignalStart "
                                         "(40 us <= 50 us) and decode cleanly");
            NS_TEST_ASSERT_MSG_EQ(rig.ulHarqRecords.size(), 1u, tag << ": expected 1 UL HARQ");
            if (!rig.ulHarqRecords.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rig.ulHarqRecords[0].info.m_receptionStatus,
                                      UlHarqInfo::Ok,
                                      tag << ": TA-deferred UL DATA must HARQ ACK");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    rig.ulHarqRecords[0].time,
                    t0 + dataDur,
                    tag << ": deferred EndRxData must align to original signal end");
            }
            NS_TEST_ASSERT_MSG_EQ(rig.phySapUser.m_reports.size(),
                                  1u,
                                  tag << ": TA-deferred UL DATA must emit 1 UL CQI report");
            if (!rig.phySapUser.m_reports.empty())
            {
                const auto& rep = rig.phySapUser.m_reports[0];
                NS_TEST_ASSERT_MSG_GT(
                    rep.time,
                    slotPeriod * 2,
                    tag << ": test setup must complete deferred UL DATA after StartSlot(slot 2)");
                NS_TEST_EXPECT_MSG_EQ(rep.params.m_sfnSf,
                                      rig.MakeSfn(1),
                                      tag << ": TA-deferred UL CQI must stamp slot 1 (not mutated "
                                             "slot 2)");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rep.params.m_symStart),
                                      0u,
                                      tag << ": TA-deferred UL CQI must stamp symStart 0 (not "
                                             "UlCtrl 13 or slot-2 symStart 3)");
                if (!rep.params.m_ulCqi.m_sinr.empty())
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(rep.params.m_ulCqi.m_sinr.at(0),
                                              GnbUlCqiPhyRig::HIGH_SNR_PSD,
                                              1.0,
                                              tag << ": TA-deferred UL CQI SINR must equal 100.0");
                }
            }
        }
    }

    void DoRun() override
    {
        RunPositiveResidualTaBoundary2NsAndCrossSlotCheck();
        RunMultiUeTdmaAsymmetricSinrCrossCorruptionCheck();
        RunNoStaleBySpanOrCloserToNewClobberingCheck();
        RunStandaloneVsStrayUnmatchedBurstCqiSuppressionCheck();
        RunBindPendingTbAgeAndDurationValidationCheck();
        RunDistinctUlAllocationTailTolAndPsdRejectionCheck();
        RunDeferredNdiHarqResetOnInflightCompletionCheck();
        RunTaDeferredUlDataCqiStampSimultaneousArrivalCheck();
    }
};

/**
 * @ingroup tests
 * @brief Full-stack end-to-end verification of NrGnbPhy::GenerateDataCqiReport() with real
 *        NrUePhy, NrGnbPhy, NrGnbMac, NrMacSchedulerTdmaRR, NrNtnTimingAdvance, and
 *        ConstantSpeedPropagationDelayModel under realistic positive residual TA error (+5 ns,
 *        0.75 m GNSS/ephemeris range error, 10,000x smaller than MaxTaResidualTolerance = 50 us):
 *        (1) Single-UE full-slot PUSCH adapts UL MCS upward from initial MCS 0 instead of
 *            dropping 100% of UL CQI reports and freezing at MCS 0, and
 *        (2) Two-UE TDMA PUSCH with strongly asymmetric UL TxPowers maintains distinct UL MCS
 *            per UE without cross-corrupting the high-SNR UE with the low-SNR UE's SINR.
 *        References: 3GPP TS 38.213 Sec. 4.2, TS 38.133 Sec. 7.1A.
 */
class NrNtnGnbPhyUlCqiResidualTaE2eTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnGnbPhyUlCqiResidualTaE2eTestCase()
        : TestCase("Verify full-stack NTN UL MCS adaptation and multi-UE TDMA isolation under "
                   "+5 ns residual TA error per TS 38.213 Sec. 4.2 and TS 38.133 Sec. 7.1A")
    {
    }

  private:
    /**
     * Sub-test 1: Single-UE 600 km LEO FDD full-slot PUSCH with +5 ns positive residual TA
     * error (0.75 m ephemeris offset, UseIdealOpenLoopTa = false, FixedMcsUl = false,
     * StartingMcsUl = 0). Verifies UL MCS adapts above initial MCS 0 to >= 15 and all UL UDP
     * packets are delivered.
     */
    void RunSingleUeResidualTaUlMcsAdaptationCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        struct AuditState
        {
            Time dataWindowStart{Seconds(0)};
            uint32_t fullSlotGrants{0};
            uint8_t maxUlMcs{0};
            uint8_t lastUlMcs{0};
        } audit;

        NtnTaSimulatorCleanupGuard cleanup;

        // Stationary 600 km LEO geometry using GeocentricEcefMobilityModel so NTN-Rural channel
        // condition model is satisfied and exact +5 ns residual TA error (0.75 m range
        // underestimate along the nadir vector) is completely deterministic.
        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        const Vector trueSatEcef = satMob->GetGeocentricPosition();
        const Vector ueEcef = ueMob->GetGeocentricPosition();
        const Vector diffVec = trueSatEcef - ueEcef;
        const double diffLen = diffVec.GetLength();
        const Vector shiftedSatEcef(trueSatEcef.x - 0.75 * diffVec.x / diffLen,
                                    trueSatEcef.y - 0.75 * diffVec.y / diffLen,
                                    trueSatEcef.z - 0.75 * diffVec.z / diffLen);

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        const Time maxRtt = delayModel->GetDelay(satMob, ueMob) * 2;
        const Time slotPeriod = MilliSeconds(1);
        const uint32_t kOffsetSlots =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt, slotPeriod, 4);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.185e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.995e9, 10e6, 1));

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
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        nrHelper->SetDlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetUlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("FixedMcsDl", BooleanValue(true));
        nrHelper->SetSchedulerAttribute("StartingMcsDl", UintegerValue(14));
        nrHelper->SetSchedulerAttribute("FixedMcsUl", BooleanValue(false));
        nrHelper->SetSchedulerAttribute("StartingMcsUl", UintegerValue(0));
        nrHelper->SetSchedulerAttribute("CqiTimerThreshold", TimeValue(MilliSeconds(200)));
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffsetSlots + 32));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
        nrHelper->SetSchedulerAttribute("EnableSrsInUlSlots", BooleanValue(false));

        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("SrProhibitTimer", TimeValue(maxRtt + MilliSeconds(20)));
        Config::SetDefault("ns3::NrRlcUm::MaxTxBufferSize", UintegerValue(200000));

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
        gnbDlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbDlPhy->SetTxPower(46.0);

        gnbUlPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbUlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbUlPhy->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                 TimeValue(MicroSeconds(50)));

        Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 0);
        Ptr<NrUePhy> ueUlPhy = NrHelper::GetUePhy(ueDevs.Get(0), 1);
        ueDlPhy->SetTxPower(45.0);
        ueUlPhy->SetTxPower(45.0);

        // Configure deterministic +5 ns positive residual TA error (0.75 m closer ephemeris).
        Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
        ta->SetAttribute("UseIdealOpenLoopTa", BooleanValue(false));
        ta->SetUeMobility(ueMob);
        ta->SetSatelliteMobility(satMob);
        ta->SetPropagationDelayModel(delayModel);
        NrNtnEphemerisState eph;
        eph.positionEcef = shiftedSatEcef;
        eph.velocityEcef = Vector(0.0, 0.0, 0.0);
        eph.epochTime = Seconds(0);
        eph.validityDuration = Seconds(60.0);
        ta->SetEphemeris(eph);
        ueDlPhy->SetNtnTimingAdvance(ta);
        ueUlPhy->SetNtnTimingAdvance(ta);

        const Time residualTa = ta->GetResidualTaError(Seconds(0));
        NS_TEST_ASSERT_MSG_GT_OR_EQ(residualTa,
                                    NanoSeconds(2),
                                    "Test setup must inject >= 2 ns positive residual TA error");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(residualTa,
                                    NanoSeconds(10),
                                    "Test setup must inject tiny (+5 ns) residual TA error");

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("100Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        const Time appStart = MilliSeconds(150);
        const Time simStop = MilliSeconds(450);
        audit.dataWindowStart = appStart;

        Ptr<NrGnbMac> gnbUlMac = NrHelper::GetGnbMac(gnbDevs.Get(0), 1);
        gnbUlMac->TraceConnectWithoutContext(
            "UlScheduling",
            MakeBoundCallback(
                +[](AuditState* st, NrSchedulingCallbackInfo info) {
                    if (Simulator::Now() < st->dataWindowStart)
                    {
                        return;
                    }
                    if (info.m_symStart == 0 && info.m_numSym == 13)
                    {
                        ++st->fullSlotGrants;
                    }
                    if (info.m_mcs > st->maxUlMcs)
                    {
                        st->maxUlMcs = info.m_mcs;
                    }
                    st->lastUlMcs = info.m_mcs;
                },
                &audit));

        constexpr uint32_t numPackets = 120;
        constexpr uint32_t pktSize = 1400;
        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), 4100));
        ApplicationContainer serverApps = ulSink.Install(remoteHost);
        UdpClientHelper ulClient(remoteHostAddr, 4100);
        ulClient.SetAttribute("MaxPackets", UintegerValue(numPackets));
        ulClient.SetAttribute("PacketSize", UintegerValue(pktSize));
        ulClient.SetAttribute("Interval", TimeValue(MicroSeconds(150)));
        ApplicationContainer clientApps = ulClient.Install(ueNodes.Get(0));

        serverApps.Start(appStart - MilliSeconds(50));
        clientApps.Start(appStart);
        serverApps.Stop(simStop);
        clientApps.Stop(simStop - MilliSeconds(50));

        Simulator::Stop(simStop);
        Simulator::Run();

        const uint64_t ulRx = DynamicCast<PacketSink>(serverApps.Get(0))->GetTotalRx();
        NS_TEST_EXPECT_MSG_GT(audit.fullSlotGrants,
                              5u,
                              "E2E +5 ns TA scenario must schedule multiple full-slot (13-sym) "
                              "PUSCH allocations");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            static_cast<uint32_t>(audit.maxUlMcs),
            15u,
            "Full-slot PUSCH under +5 ns positive residual TA must adapt UL MCS up from MCS 0 "
            "(got maxUlMcs="
                << static_cast<uint32_t>(audit.maxUlMcs) << ")");
        NS_TEST_EXPECT_MSG_EQ(ulRx,
                              static_cast<uint64_t>(numPackets) * pktSize,
                              "All UL UDP packets must be delivered under +5 ns residual TA");
    }

    /**
     * Sub-test 2: Two-UE 600 km LEO FDD TDMA PUSCH under +5 ns positive residual TA with
     * strongly asymmetric UL TxPowers (UE 1 low SNR, UE 2 high SNR). Verifies multi-UE TDMA
     * scheduling occurs in shared UL slots and UE 2's steady-state UL MCS remains high (>= 20)
     * without cross-corruption from low-SNR UE 1.
     */
    void RunTwoUeTdmaAsymmetricSnrNoCrossCorruptionCheck()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        struct MultiUeAudit
        {
            Time steadyStart{Seconds(0)};
            std::map<uint64_t, std::set<uint16_t>> rntisPerSlot;
            std::map<uint16_t, std::vector<uint8_t>> steadyMcsByRnti;
        } audit;

        NtnTaSimulatorCleanupGuard cleanup;

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(2);
        for (uint32_t i = 0; i < 2; ++i)
        {
            Ptr<GeocentricEcefMobilityModel> ueMob =
                CreateObject<GeocentricEcefMobilityModel>();
            ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            ueNodes.Get(i)->AggregateObject(ueMob);
        }

        const Vector trueSatEcef = satMob->GetGeocentricPosition();
        const Vector ueEcef =
            ueNodes.Get(0)->GetObject<GeocentricEcefMobilityModel>()->GetGeocentricPosition();
        const Vector diffVec = trueSatEcef - ueEcef;
        const double diffLen = diffVec.GetLength();
        const Vector shiftedSatEcef(trueSatEcef.x - 0.75 * diffVec.x / diffLen,
                                    trueSatEcef.y - 0.75 * diffVec.y / diffLen,
                                    trueSatEcef.z - 0.75 * diffVec.z / diffLen);

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        const Time maxRtt = delayModel->GetDelay(satMob, ueNodes.Get(0)->GetObject<MobilityModel>()) * 2;
        const Time slotPeriod = MilliSeconds(1);
        const uint32_t kOffsetSlots =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt, slotPeriod, 4);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.185e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.995e9, 10e6, 1));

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
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        nrHelper->SetDlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetUlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("FixedMcsDl", BooleanValue(true));
        nrHelper->SetSchedulerAttribute("StartingMcsDl", UintegerValue(14));
        nrHelper->SetSchedulerAttribute("FixedMcsUl", BooleanValue(false));
        nrHelper->SetSchedulerAttribute("StartingMcsUl", UintegerValue(0));
        nrHelper->SetSchedulerAttribute("CqiTimerThreshold", TimeValue(MilliSeconds(200)));
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffsetSlots + 32));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
        nrHelper->SetSchedulerAttribute("EnableSrsInUlSlots", BooleanValue(false));

        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUeMacAttribute("SrProhibitTimer", TimeValue(maxRtt + MilliSeconds(20)));
        Config::SetDefault("ns3::NrRlcUm::MaxTxBufferSize", UintegerValue(200000));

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
        gnbDlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbDlPhy->SetTxPower(46.0);

        gnbUlPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbUlPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbUlPhy->SetAttribute("CellSpecificKoffset", UintegerValue(kOffsetSlots));
        gnbUlPhy->GetSpectrumPhy()->SetAttribute("MaxTaResidualTolerance",
                                                 TimeValue(MicroSeconds(50)));

        // Strong UL power asymmetry: UE 0 at -37 dBm (~+6 dB UL SNR -> low-mid MCS),
        // UE 1 at +45 dBm (>> +30 dB UL SNR -> MCS 28). Both carry +5 ns residual TA.
        const std::array<double, 2> ulTxPowersDbm = {-37.0, 45.0};
        for (uint32_t i = 0; i < 2; ++i)
        {
            Ptr<NrUePhy> ueDlPhy = NrHelper::GetUePhy(ueDevs.Get(i), 0);
            Ptr<NrUePhy> ueUlPhy = NrHelper::GetUePhy(ueDevs.Get(i), 1);
            ueDlPhy->SetTxPower(45.0);
            ueUlPhy->SetTxPower(ulTxPowersDbm[i]);

            Ptr<NrNtnTimingAdvance> ta = CreateObject<NrNtnTimingAdvance>();
            ta->SetAttribute("UseIdealOpenLoopTa", BooleanValue(false));
            ta->SetUeMobility(ueNodes.Get(i)->GetObject<MobilityModel>());
            ta->SetSatelliteMobility(satMob);
            ta->SetPropagationDelayModel(delayModel);
            NrNtnEphemerisState eph;
            eph.positionEcef = shiftedSatEcef;
            eph.velocityEcef = Vector(0.0, 0.0, 0.0);
            eph.epochTime = Seconds(0);
            eph.validityDuration = Seconds(60.0);
            ta->SetEphemeris(eph);
            ueDlPhy->SetNtnTimingAdvance(ta);
            ueUlPhy->SetNtnTimingAdvance(ta);
        }

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("100Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));
        nrHelper->AttachToGnb(ueDevs.Get(1), gnbDevs.Get(0));

        const Time appStart = MilliSeconds(150);
        const Time simStop = MilliSeconds(500);
        audit.steadyStart = MilliSeconds(250);

        Ptr<NrGnbMac> gnbUlMac = NrHelper::GetGnbMac(gnbDevs.Get(0), 1);
        gnbUlMac->TraceConnectWithoutContext(
            "UlScheduling",
            MakeBoundCallback(
                +[](MultiUeAudit* st, NrSchedulingCallbackInfo info) {
                    if (Simulator::Now() < MilliSeconds(150))
                    {
                        return;
                    }
                    const uint64_t slotKey = (static_cast<uint64_t>(info.m_frameNum) << 16) |
                                             (static_cast<uint64_t>(info.m_subframeNum) << 8) |
                                             static_cast<uint64_t>(info.m_slotNum);
                    st->rntisPerSlot[slotKey].insert(info.m_rnti);
                    if (Simulator::Now() >= st->steadyStart)
                    {
                        st->steadyMcsByRnti[info.m_rnti].push_back(info.m_mcs);
                    }
                },
                &audit));

        ApplicationContainer serverApps;
        ApplicationContainer clientApps;
        for (uint32_t i = 0; i < 2; ++i)
        {
            const uint16_t port = static_cast<uint16_t>(4200 + i);
            PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
            serverApps.Add(ulSink.Install(remoteHost));

            UdpClientHelper ulClient(remoteHostAddr, port);
            ulClient.SetAttribute("MaxPackets", UintegerValue(120));
            ulClient.SetAttribute("PacketSize", UintegerValue(1200));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
            clientApps.Add(ulClient.Install(ueNodes.Get(i)));
        }

        serverApps.Start(appStart - MilliSeconds(50));
        clientApps.Start(appStart);
        serverApps.Stop(simStop);
        clientApps.Stop(simStop - MilliSeconds(50));

        Simulator::Stop(simStop);
        Simulator::Run();

        const uint16_t lowRnti = NrHelper::GetUePhy(ueDevs.Get(0), 1)->GetRnti();
        const uint16_t highRnti = NrHelper::GetUePhy(ueDevs.Get(1), 1)->GetRnti();
        NS_TEST_ASSERT_MSG_NE(lowRnti, 0u, "Low-SNR UE must be attached with non-zero RNTI");
        NS_TEST_ASSERT_MSG_NE(highRnti, 0u, "High-SNR UE must be attached with non-zero RNTI");

        uint32_t coScheduledTdmaSlots = 0;
        for (const auto& [slotKey, rntis] : audit.rntisPerSlot)
        {
            (void)slotKey;
            if (rntis.size() >= 2)
            {
                ++coScheduledTdmaSlots;
            }
        }
        NS_TEST_ASSERT_MSG_GT_OR_EQ(
            coScheduledTdmaSlots,
            5u,
            "E2E 2-UE TDMA scenario must co-schedule both UEs in shared UL slots");

        const auto& lowMcsList = audit.steadyMcsByRnti[lowRnti];
        const auto& highMcsList = audit.steadyMcsByRnti[highRnti];
        NS_TEST_ASSERT_MSG_GT_OR_EQ(lowMcsList.size(),
                                    5u,
                                    "Low-SNR UE must have steady-state UL grants");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(highMcsList.size(),
                                    5u,
                                    "High-SNR UE must have steady-state UL grants");

        if (!lowMcsList.empty() && !highMcsList.empty())
        {
            const uint8_t lowMaxMcs = *std::max_element(lowMcsList.begin(), lowMcsList.end());
            const uint8_t highMinMcs = *std::min_element(highMcsList.begin(), highMcsList.end());

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                static_cast<uint32_t>(lowMaxMcs),
                4u,
                "Low-SNR TDMA UE (-37 dBm, ~+6 dB UL SNR) must adapt UL MCS above MCS 0 "
                "under +5 ns residual TA (observed max="
                    << static_cast<uint32_t>(lowMaxMcs) << ")");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                static_cast<uint32_t>(lowMaxMcs),
                15u,
                "Low-SNR TDMA UE (-37 dBm) UL MCS must stay in low-mid range <= 15 without "
                "cross-corruption from high-SNR UE (observed max="
                    << static_cast<uint32_t>(lowMaxMcs) << ")");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                static_cast<uint32_t>(highMinMcs),
                20u,
                "High-SNR TDMA UE steady-state UL MCS must stay >= 20 without cross-corruption "
                "from low-SNR UE under +5 ns residual TA (observed min="
                    << static_cast<uint32_t>(highMinMcs) << ")");
            NS_TEST_EXPECT_MSG_LT(
                static_cast<uint32_t>(lowMaxMcs),
                static_cast<uint32_t>(highMinMcs),
                "Low-SNR TDMA UE max UL MCS ("
                    << static_cast<uint32_t>(lowMaxMcs)
                    << ") must remain strictly below high-SNR UE min UL MCS ("
                    << static_cast<uint32_t>(highMinMcs) << ")");
        }
    }

    void DoRun() override
    {
        RunSingleUeResidualTaUlMcsAdaptationCheck();
        RunTwoUeTdmaAsymmetricSnrNoCrossCorruptionCheck();
    }
};

/**
 * @ingroup tests
 * @brief RAII rig exercising NrInterference directly with both SISO and MIMO chunk processors.
 */
struct DirectMimoInterfRig
{
    Ptr<NrInterference> interf;                     ///< NrInterference instance under test
    Ptr<NrChunkProcessor> sisoSinrProc;             ///< SISO SINR chunk processor
    Ptr<NrMimoChunkProcessor> mimoProc;             ///< MIMO SINR/signal chunk processor
    std::vector<Ptr<SpectrumValue>> sisoSinrReports; ///< Recorded SISO SINR chunks
    std::vector<std::vector<MimoSinrChunk>> mimoSinrBatches; ///< Recorded MIMO SINR batches
    std::vector<std::vector<MimoSignalChunk>> mimoSignalBatches; ///< Recorded MIMO signal batches

    /**
     * Constructor wiring SISO and MIMO chunk processors to NrInterference.
     */
    DirectMimoInterfRig()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        interf = CreateObject<NrInterference>();

        sisoSinrProc = Create<NrChunkProcessor>();
        sisoSinrProc->AddCallback(Callback<void, const SpectrumValue&>(
            [this](const SpectrumValue& sinr) { sisoSinrReports.push_back(sinr.Copy()); }));
        interf->AddSinrChunkProcessor(sisoSinrProc);

        mimoProc = Create<NrMimoChunkProcessor>();
        mimoProc->AddCallback(MimoSinrChunksCb(
            [this](const std::vector<MimoSinrChunk>& chunks) {
                mimoSinrBatches.push_back(chunks);
            }));
        mimoProc->AddCallback(MimoSignalChunksCb(
            [this](const std::vector<MimoSignalChunk>& chunks) {
                mimoSignalBatches.push_back(chunks);
            }));
        interf->AddMimoChunkProcessor(mimoProc);
    }

    /**
     * RAII destructor: disposes NrInterference and destroys the simulator before member
     * vectors destruct so assertion failures exit cleanly without SIGSEGV.
     */
    ~DirectMimoInterfRig()
    {
        if (interf)
        {
            interf->Dispose();
            interf = nullptr;
        }
        sisoSinrProc = nullptr;
        mimoProc = nullptr;
        Simulator::Destroy();
    }

    DirectMimoInterfRig(const DirectMimoInterfRig&) = delete;
    DirectMimoInterfRig& operator=(const DirectMimoInterfRig&) = delete;

    /**
     * Create a flat noise PSD on a SpectrumModel with @p numRbs bands and @p scsHz SCS.
     *
     * @param numRbs Number of resource blocks.
     * @param scsHz Subcarrier spacing in Hz.
     * @param centerFreqHz Carrier center frequency in Hz.
     * @param noisePerRb Linear noise PSD value per RB.
     * @return Allocated SpectrumValue for the noise PSD.
     */
    static Ptr<SpectrumValue> MakeNoisePsd(uint32_t numRbs,
                                           double scsHz,
                                           double centerFreqHz,
                                           double noisePerRb)
    {
        Ptr<const SpectrumModel> sm =
            NrSpectrumValueHelper::GetSpectrumModel(numRbs, centerFreqHz, scsHz);
        Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(sm);
        *noisePsd = noisePerRb;
        return noisePsd;
    }

    /**
     * Create a 1x1 MIMO data signal on @p sm with flat per-RB power @p powerPerRb.
     *
     * @param sm SpectrumModel matching the target RB count and numerology.
     * @param powerPerRb Linear received PSD per RB.
     * @param cellId Originating cell ID.
     * @param rnti Target UE RNTI.
     * @param withPrecoder True to attach a unit-norm 1x1 precoding matrix per RB.
     * @return Allocated NrSpectrumSignalParametersDataFrame.
     */
    static Ptr<NrSpectrumSignalParametersDataFrame> MakeSignal(const Ptr<const SpectrumModel>& sm,
                                                               double powerPerRb,
                                                               uint16_t cellId,
                                                               uint16_t rnti,
                                                               bool withPrecoder = false)
    {
        const uint32_t numRbs = sm->GetNumBands();
        auto params = Create<NrSpectrumSignalParametersDataFrame>();
        params->psd = Create<SpectrumValue>(sm);
        *params->psd = powerPerRb;
        auto chan = Create<ComplexMatrixArray>(1, 1, numRbs);
        const std::complex<double> h(std::sqrt(powerPerRb), 0.0);
        for (uint32_t rb = 0; rb < numRbs; ++rb)
        {
            chan->Elem(0, 0, rb) = h;
        }
        params->spectrumChannelMatrix = chan;
        if (withPrecoder)
        {
            auto prec = Create<ComplexMatrixArray>(1, 1, numRbs);
            for (uint32_t rb = 0; rb < numRbs; ++rb)
            {
                prec->Elem(0, 0, rb) = std::complex<double>(1.0, 0.0);
            }
            params->precodingMatrix = prec;
        }
        params->cellId = cellId;
        params->rnti = rnti;
        return params;
    }
};

/**
 * @ingroup tests
 * @brief RAII rig wiring a real NrUePhy, NrSpectrumPhy, and MultiModelSpectrumChannel
 *        (standalone NR, no aerospace dependency) to verify MIMO interference reset across
 *        MIB bandwidth expansion (TS 38.331 Sec. 5.2.2) and inter-BW/inter-numerology HO
 *        (TS 38.331 Sec. 5.3.5.5).
 */
struct UePhyBwSwitchMimoRig
{
    static constexpr uint16_t CELL_1 = 1;        ///< Initial serving cell ID
    static constexpr uint16_t NEIGHBOR_CELL = 2; ///< Interfering neighbor cell ID
    static constexpr uint16_t CELL_3 = 3;        ///< Target cell ID after inter-numerology HO
    static constexpr uint16_t UE_RNTI = 7;       ///< UE C-RNTI
    static constexpr uint8_t LCID = 3;           ///< Logical channel ID for NrRadioBearerTag
    static constexpr uint32_t TB_SIZE = 256;     ///< DL transport block size in bytes
    static constexpr uint8_t MCS = 4;            ///< Robust MCS for deterministic ACK at +20 dB
    static constexpr double SNR_LINEAR = 100.0;  ///< +20 dB linear SNR over noise
    static constexpr double INTERF_MULT = 50.0;  ///< Neighbor interferer power ratio over noise

    Ptr<Node> ueNode;                               ///< Owning UE node
    Ptr<ConstantPositionMobilityModel> ueMob;       ///< UE mobility model
    Ptr<ConstantPositionMobilityModel> gnbMob;      ///< gNB stub mobility model
    Ptr<MultiModelSpectrumChannel> channel;         ///< Spectrum channel
    Ptr<NrUeNetDevice> ueDev;                       ///< UE NetDevice for IMSI trace reporting
    Ptr<NrAmc> dlAmc;                               ///< DL AMC used by NrUePhy::ComputeCqi()
    Ptr<NrUePhy> uePhy;                             ///< Real NrUePhy under test
    Ptr<NrSpectrumPhy> ueSpecPhy;                   ///< Real UE NrSpectrumPhy under test
    Ptr<NrSpectrumPhy> gnbTxStubPhy;                ///< Minimal gNB TX NrSpectrumPhy handle
    Ptr<NrGnbPhy> gnbTxStubModel;                   ///< Minimal gNB TX NrPhy handle
    Ptr<NrAlwaysOnAccessManager> cam;               ///< Always-on channel access manager
    Ptr<NrChunkProcessor> dataSinrProc;             ///< Data SISO chunk processor
    Ptr<NrChunkProcessor> dlCtrlSinrProc;           ///< DL CTRL SISO chunk processor
    Ptr<NrMimoChunkProcessor> dataMimoProc;         ///< Data MIMO chunk processor
    Ptr<NrMimoChunkProcessor> csiRsMimoProc;        ///< CSI-RS MIMO chunk processor
    Ptr<NrMimoChunkProcessor> csiImMimoProc;        ///< CSI-IM MIMO chunk processor

    std::vector<Ptr<SpectrumValue>> dataSisoSinrReports;         ///< Recorded data SISO SINRs
    std::vector<std::vector<MimoSinrChunk>> dataMimoSinrBatches; ///< Recorded data MIMO SINRs
    std::vector<std::vector<MimoSignalChunk>> dataMimoSignalBatches; ///< Recorded data MIMO covs
    std::vector<std::vector<MimoSignalChunk>> csiRsMimoSignalBatches; ///< Recorded CSI-RS signals
    std::vector<std::vector<MimoSignalChunk>> csiImMimoSignalBatches; ///< Recorded CSI-IM covs
    uint32_t deliveredPackets{0};  ///< Count of decoded DL data packets
    uint32_t dlCtrlRxCount{0};     ///< Count of received DL control messages
    uint32_t dlHarqAckCount{0};    ///< Count of DL HARQ ACKs
    uint32_t dlHarqNackCount{0};   ///< Count of DL HARQ NACKs

    /**
     * Construct and wire the real NrUePhy + NrSpectrumPhy MIMO test rig starting at
     * initial 6 RBs (mu = 0) via SynchronizeWithGnb(CELL_1).
     */
    UePhyBwSwitchMimoRig()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        ueNode = CreateObject<Node>();
        ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueNode->AggregateObject(ueMob);

        gnbMob = CreateObject<ConstantPositionMobilityModel>();
        gnbMob->SetPosition(Vector(0.0, 0.0, 600000.0));

        channel = CreateObject<MultiModelSpectrumChannel>();
        cam = CreateObject<NrAlwaysOnAccessManager>();

        ueDev = CreateObject<NrUeNetDevice>();
        ueDev->SetImsi(1);
        ueDev->SetNode(ueNode);

        dlAmc = CreateObject<NrAmc>();
        dlAmc->SetAttribute("ErrorModelType", TypeIdValue(NrEesmIrT1::GetTypeId()));

        uePhy = CreateObject<NrUePhy>();
        uePhy->SetBwpId(0);
        uePhy->SetDevice(ueDev);
        uePhy->SetDlAmc(dlAmc);
        uePhy->SetRbOverhead(0.0);
        uePhy->InstallCentralFrequency(2.185e9);
        uePhy->SetNumerology(0);
        uePhy->SetCam(cam);

        ueSpecPhy = CreateObject<NrSpectrumPhy>();
        ueSpecPhy->SetIsGnb(false);
        ueSpecPhy->InstallPhy(uePhy);
        ueSpecPhy->SetDevice(ueDev);
        ueSpecPhy->SetMobility(ueMob);
        ueSpecPhy->SetChannel(channel);
        ueSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());
        ueSpecPhy->SetDataErrorModelEnabled(true);
        ueSpecPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
        ueSpecPhy->AssignStreams(1);
        cam->SetNrSpectrumPhy(ueSpecPhy);
        uePhy->InstallSpectrumPhy(ueSpecPhy);

        gnbTxStubModel = CreateObject<NrGnbPhy>();
        gnbTxStubModel->DoSetCellId(CELL_1);
        gnbTxStubPhy = CreateObject<NrSpectrumPhy>();
        gnbTxStubPhy->SetIsGnb(true);
        gnbTxStubPhy->InstallPhy(gnbTxStubModel);
        gnbTxStubPhy->SetMobility(gnbMob);
        gnbTxStubPhy->SetAntenna(CreateObject<UniformPlanarArray>());

        dataSinrProc = Create<NrChunkProcessor>();
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, ueSpecPhy));
        dataSinrProc->AddCallback(Callback<void, const SpectrumValue&>(
            [this](const SpectrumValue& sinr) { dataSisoSinrReports.push_back(sinr.Copy()); }));
        ueSpecPhy->AddDataSinrChunkProcessor(dataSinrProc);

        dlCtrlSinrProc = Create<NrChunkProcessor>();
        ueSpecPhy->AddDlCtrlSinrChunkProcessor(dlCtrlSinrProc);

        dataMimoProc = Create<NrMimoChunkProcessor>();
        dataMimoProc->AddCallback(
            MakeCallback(&NrSpectrumPhy::UpdateMimoSinrPerceived, ueSpecPhy));
        dataMimoProc->AddCallback(MimoSinrChunksCb(
            [this](const std::vector<MimoSinrChunk>& chunks) {
                dataMimoSinrBatches.push_back(chunks);
            }));
        dataMimoProc->AddCallback(MimoSignalChunksCb(
            [this](const std::vector<MimoSignalChunk>& chunks) {
                dataMimoSignalBatches.push_back(chunks);
            }));
        ueSpecPhy->AddDataMimoChunkProcessor(dataMimoProc);

        csiRsMimoProc = Create<NrMimoChunkProcessor>();
        csiRsMimoProc->AddCallback(MimoSignalChunksCb(
            [this](const std::vector<MimoSignalChunk>& chunks) {
                csiRsMimoSignalBatches.push_back(chunks);
            }));
        ueSpecPhy->AddCsiRsMimoChunkProcessor(csiRsMimoProc);

        csiImMimoProc = Create<NrMimoChunkProcessor>();
        csiImMimoProc->AddCallback(MimoSignalChunksCb(
            [this](const std::vector<MimoSignalChunk>& chunks) {
                csiImMimoSignalBatches.push_back(chunks);
            }));
        ueSpecPhy->AddCsiImMimoChunkProcessor(csiImMimoProc);

        ueSpecPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](UePhyBwSwitchMimoRig* rig, const Ptr<Packet>&) { ++rig->deliveredPackets; },
            this));

        ueSpecPhy->SetPhyRxCtrlEndOkCallback(
            [this](const std::list<Ptr<NrControlMessage>>& msgs, uint32_t) {
                dlCtrlRxCount += static_cast<uint32_t>(msgs.size());
            });

        ueSpecPhy->SetPhyDlHarqFeedbackCallback(MakeBoundCallback(
            +[](UePhyBwSwitchMimoRig* rig, const DlHarqInfo& info) {
                if (info.m_harqStatus == DlHarqInfo::ACK)
                {
                    ++rig->dlHarqAckCount;
                }
                else
                {
                    ++rig->dlHarqNackCount;
                }
            },
            this));

        // Initial cell synchronization configures 6 RBs (mu = 0) via DoSetInitialBandwidth().
        uePhy->GetUeCphySapProvider()->SynchronizeWithGnb(CELL_1);
        uePhy->GetUeCphySapProvider()->SetRnti(UE_RNTI);
    }

    /**
     * RAII destructor: detaches callbacks, disposes ns-3 objects, and destroys the simulator
     * before member containers destruct so assertion failures exit cleanly without SIGSEGV.
     */
    ~UePhyBwSwitchMimoRig()
    {
        if (ueSpecPhy)
        {
            ueSpecPhy->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
            ueSpecPhy->SetPhyRxCtrlEndOkCallback(nullptr);
            ueSpecPhy->SetPhyDlHarqFeedbackCallback(
                NrSpectrumPhy::NrPhyDlHarqFeedbackCallback());
            ueSpecPhy->Dispose();
            ueSpecPhy = nullptr;
        }
        if (uePhy)
        {
            uePhy->Dispose();
            uePhy = nullptr;
        }
        if (gnbTxStubPhy)
        {
            gnbTxStubPhy->Dispose();
            gnbTxStubPhy = nullptr;
        }
        if (gnbTxStubModel)
        {
            gnbTxStubModel->Dispose();
            gnbTxStubModel = nullptr;
        }
        if (ueDev)
        {
            ueDev->Dispose();
            ueDev = nullptr;
        }
        if (cam)
        {
            cam->Dispose();
            cam = nullptr;
        }
        if (ueNode)
        {
            ueNode->Dispose();
            ueNode = nullptr;
        }
        dataSinrProc = nullptr;
        dlCtrlSinrProc = nullptr;
        dataMimoProc = nullptr;
        csiRsMimoProc = nullptr;
        csiImMimoProc = nullptr;
        dlAmc = nullptr;
        channel = nullptr;
        ueMob = nullptr;
        gnbMob = nullptr;
        Simulator::Destroy();
    }

    UePhyBwSwitchMimoRig(const UePhyBwSwitchMimoRig&) = delete;
    UePhyBwSwitchMimoRig& operator=(const UePhyBwSwitchMimoRig&) = delete;

    /**
     * Build a 1x1xN channel matrix matching a flat per-RB PSD value.
     *
     * @param numRbs Number of resource blocks (pages).
     * @param psdVal Linear received PSD value per RB.
     * @return Allocated Complex3DVector channel matrix.
     */
    static Ptr<MatrixBasedChannelModel::Complex3DVector> MakeFlatChannelMatrix(uint32_t numRbs,
                                                                               double psdVal)
    {
        auto chan = Create<MatrixBasedChannelModel::Complex3DVector>(1, 1, numRbs);
        const std::complex<double> h(std::sqrt(psdVal), 0.0);
        for (uint32_t rb = 0; rb < numRbs; ++rb)
        {
            chan->Elem(0, 0, rb) = h;
        }
        return chan;
    }

    /**
     * Compute the exact linear per-RB thermal noise PSD currently configured on uePhy.
     *
     * @return Noise PSD per RB matching NrPhy::GetNoisePowerSpectralDensity().
     */
    double CurrentNoisePerRb() const
    {
        return NrSpectrumValueHelper::CreateNoisePowerSpectralDensity(uePhy->GetNoiseFigure(),
                                                                      uePhy->GetSpectrumModel())
            ->ValuesAt(0);
    }

    /**
     * Build a DL DATA signal matching the current UE SpectrumModel and noise floor.
     *
     * @param cellId Originating cell ID.
     * @param rnti Target UE RNTI.
     * @param snrMultiplier Linear ratio of signal PSD to current UE noise PSD.
     * @param duration Signal duration.
     * @return Allocated NrSpectrumSignalParametersDataFrame.
     */
    Ptr<NrSpectrumSignalParametersDataFrame> MakeCurrentDlData(uint16_t cellId,
                                                               uint16_t rnti,
                                                               double snrMultiplier,
                                                               Time duration) const
    {
        Ptr<const SpectrumModel> sm = uePhy->GetSpectrumModel();
        const double noiseVal = CurrentNoisePerRb();
        const double psdVal = snrMultiplier * noiseVal;

        auto params = Create<NrSpectrumSignalParametersDataFrame>();
        params->duration = duration;
        params->txPhy = gnbTxStubPhy;
        params->psd = Create<SpectrumValue>(sm);
        *params->psd = psdVal;
        params->spectrumChannelMatrix = MakeFlatChannelMatrix(sm->GetNumBands(), psdVal);
        params->cellId = cellId;
        params->rnti = rnti;

        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        Ptr<Packet> pkt = Create<Packet>(TB_SIZE);
        pkt->AddPacketTag(NrRadioBearerTag(rnti, LCID, TB_SIZE));
        pb->AddPacket(pkt);
        params->packetBurst = pb;
        return params;
    }

    /**
     * Build a DL CTRL signal matching the current UE SpectrumModel and noise floor.
     *
     * @param cellId Originating cell ID.
     * @param snrMultiplier Linear ratio of signal PSD to current UE noise PSD.
     * @param duration Signal duration.
     * @return Allocated NrSpectrumSignalParametersDlCtrlFrame.
     */
    Ptr<NrSpectrumSignalParametersDlCtrlFrame> MakeCurrentDlCtrl(uint16_t cellId,
                                                                 double snrMultiplier,
                                                                 Time duration) const
    {
        Ptr<const SpectrumModel> sm = uePhy->GetSpectrumModel();
        const double noiseVal = CurrentNoisePerRb();
        const double psdVal = snrMultiplier * noiseVal;

        auto params = Create<NrSpectrumSignalParametersDlCtrlFrame>();
        params->duration = duration;
        params->txPhy = gnbTxStubPhy;
        params->psd = Create<SpectrumValue>(sm);
        *params->psd = psdVal;
        params->spectrumChannelMatrix = MakeFlatChannelMatrix(sm->GetNumBands(), psdVal);
        params->cellId = cellId;
        params->pss = false;
        params->ctrlMsgList.push_back(Create<NrMibMessage>());
        return params;
    }

    /**
     * Build a DL CSI-RS signal matching the current UE SpectrumModel and noise floor.
     *
     * @param cellId Originating cell ID.
     * @param rnti Target UE RNTI.
     * @param snrMultiplier Linear ratio of signal PSD to current UE noise PSD.
     * @param duration Signal duration.
     * @return Allocated NrSpectrumSignalParametersCsiRs.
     */
    Ptr<NrSpectrumSignalParametersCsiRs> MakeCurrentCsiRs(uint16_t cellId,
                                                          uint16_t rnti,
                                                          double snrMultiplier,
                                                          Time duration) const
    {
        Ptr<const SpectrumModel> sm = uePhy->GetSpectrumModel();
        const double noiseVal = CurrentNoisePerRb();
        const double psdVal = snrMultiplier * noiseVal;

        auto params = Create<NrSpectrumSignalParametersCsiRs>();
        params->duration = duration;
        params->txPhy = gnbTxStubPhy;
        params->psd = Create<SpectrumValue>(sm);
        *params->psd = psdVal;
        params->spectrumChannelMatrix = MakeFlatChannelMatrix(sm->GetNumBands(), psdVal);
        params->cellId = cellId;
        params->rnti = rnti;
        params->beamId = 0;
        return params;
    }

    /**
     * Arm an expected DL transport block across all currently configured RBs.
     *
     * @param harqId HARQ process ID.
     * @param slotIdx Monotonic slot index for SfnSf tagging.
     */
    void ArmCurrentDlTb(uint8_t harqId, uint32_t slotIdx)
    {
        const uint32_t numRbs = uePhy->GetRbNum();
        std::vector<int> rbBitmap(numRbs);
        std::iota(rbBitmap.begin(), rbBitmap.end(), 0);
        ExpectedTb tb(1,
                      TB_SIZE,
                      MCS,
                      1,
                      UE_RNTI,
                      rbBitmap,
                      harqId,
                      0,
                      true,
                      1,
                      12,
                      SfnSf(slotIdx / 10,
                            static_cast<uint8_t>(slotIdx % 10),
                            0,
                            static_cast<uint8_t>(uePhy->GetNumerology())),
                      false);
        ueSpecPhy->AddExpectedTb(tb);
    }
};

/**
 * @ingroup tests
 * @brief Regression test verifying that NrInterference::SetNoisePowerSpectralDensity()
 *        purges stale m_allSignalsMimo and cancels/clears m_pendingMimoSignals even when
 *        the RB count is unchanged (3GPP TS 38.331 Sec. 5.2.2, Sec. 5.3.5.5).
 *
 * Without clearing m_allSignalsMimo and m_pendingMimoSignals, an in-flight interferer with
 * the same RB count does not trigger a dimension mismatch but silently injects phantom
 * out-of-cell interference into CalcOutOfCellInterfCov() (diverging from SISO SINR) and
 * fires a stale DoSubtractSignalMimo() that splits subsequent receptions.
 */
class NrNtnInterferenceSetNoisePsdSameRbMimoResetTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnInterferenceSetNoisePsdSameRbMimoResetTestCase()
        : TestCase("Verify NrInterference::SetNoisePowerSpectralDensity clears stale "
                   "m_allSignalsMimo and m_pendingMimoSignals for same-RB reconfiguration "
                   "(TS 38.331 Sec. 5.2.2, Sec. 5.3.5.5)")
    {
    }

  private:
    /**
     * Same-RB-count SetNoisePowerSpectralDensity() (10 RBs, mu = 0 -> 10 RBs, mu = 1) with an
     * in-flight MIMO interferer. Verifies stale m_allSignalsMimo does not inject phantom
     * interference into subsequent MIMO SINR or cause SISO/MIMO divergence, and that the stale
     * pending subtraction at t = 3 ms is cancelled so a straddling reception is not split.
     */
    void DoRun() override
    {
        DirectMimoInterfRig rig;
        constexpr uint32_t NUM_RBS = 10;
        constexpr double NOISE_1 = 1.0;
        constexpr double NOISE_2 = 2.0;
        constexpr double OLD_INTERF_PSD = 99.0;
        constexpr double SERVING_PSD = 100.0;

        auto noise1 = DirectMimoInterfRig::MakeNoisePsd(NUM_RBS, 15000.0, 2.185e9, NOISE_1);
        auto noise2 = DirectMimoInterfRig::MakeNoisePsd(NUM_RBS, 30000.0, 2.185e9, NOISE_2);
        auto oldInterf =
            DirectMimoInterfRig::MakeSignal(noise1->GetSpectrumModel(), OLD_INTERF_PSD, 2, 0);
        auto newServing1 =
            DirectMimoInterfRig::MakeSignal(noise2->GetSpectrumModel(), SERVING_PSD, 1, 1);
        auto newServing2 =
            DirectMimoInterfRig::MakeSignal(noise2->GetSpectrumModel(), SERVING_PSD, 1, 1);

        rig.interf->SetNoisePowerSpectralDensity(noise1);

        // In-flight interferer [1.0 ms, 3.0 ms] before SpectrumModel/noise reset at 1.5 ms.
        Simulator::Schedule(MilliSeconds(1),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            oldInterf,
                            MilliSeconds(2));
        Simulator::Schedule(MicroSeconds(1500),
                            &NrInterference::SetNoisePowerSpectralDensity,
                            rig.interf,
                            noise2);

        // Reception 1 [1.6 ms, 2.6 ms] completes before oldInterf's original 3.0 ms expiry.
        Simulator::Schedule(MicroSeconds(1600),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            newServing1,
                            MilliSeconds(1));
        Simulator::Schedule(MicroSeconds(1600),
                            &NrInterference::StartRxMimo,
                            rig.interf,
                            newServing1);
        Simulator::Schedule(MicroSeconds(2600), &NrInterference::EndRx, rig.interf);

        // Reception 2 [2.8 ms, 3.8 ms] straddles oldInterf's original 3.0 ms expiry.
        Simulator::Schedule(MicroSeconds(2800),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            newServing2,
                            MilliSeconds(1));
        Simulator::Schedule(MicroSeconds(2800),
                            &NrInterference::StartRxMimo,
                            rig.interf,
                            newServing2);
        Simulator::Schedule(MicroSeconds(3800), &NrInterference::EndRx, rig.interf);

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        const double expectedSinr = SERVING_PSD / NOISE_2;
        NS_TEST_ASSERT_MSG_EQ(rig.sisoSinrReports.size(),
                              2u,
                              "Both post-reset receptions must produce SISO SINR reports");
        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrBatches.size(),
                              2u,
                              "Both post-reset receptions must produce MIMO SINR batches");
        NS_TEST_ASSERT_MSG_EQ(rig.mimoSignalBatches.size(),
                              2u,
                              "Both post-reset receptions must produce MIMO signal batches");

        for (size_t b = 0; b < 2; ++b)
        {
            NS_TEST_ASSERT_MSG_EQ(
                rig.mimoSinrBatches[b].size(),
                1u,
                "Post-reset reception " << b << " must produce a single uninterrupted MIMO chunk");
            NS_TEST_EXPECT_MSG_EQ(rig.mimoSinrBatches[b][0].dur,
                                  MilliSeconds(1),
                                  "Post-reset reception " << b << " chunk duration must be 1 ms");
            const auto& mimoSinr = rig.mimoSinrBatches[b][0].mimoSinr;
            NS_TEST_ASSERT_MSG_EQ(mimoSinr.GetNumRbs(),
                                  NUM_RBS,
                                  "MIMO SINR RB count must remain 10");
            const auto& cov = rig.mimoSignalBatches[b][0].interfNoiseCov;
            NS_TEST_ASSERT_MSG_EQ(cov.GetNumPages(),
                                  NUM_RBS,
                                  "MIMO covariance page count must remain 10");
            for (uint32_t rb = 0; rb < NUM_RBS; ++rb)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rig.sisoSinrReports[b]->ValuesAt(rb),
                    expectedSinr,
                    1e-6,
                    "Post-reset SISO SINR must match noise-only SINR on RB " << rb);
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    mimoSinr(0, rb),
                    expectedSinr,
                    1e-6,
                    "Post-reset MIMO SINR must match SISO SINR with no stale interference on RB "
                        << rb);
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    std::real(cov(0, 0, rb)),
                    NOISE_2,
                    1e-6,
                    "Post-reset MIMO interference covariance must equal new noise floor on RB "
                        << rb);
            }
        }
    }
};

/**
 * @ingroup tests
 * @brief Regression test verifying that NrInterference::SetNoisePowerSpectralDensity()
 *        purges stale m_allSignalsMimo and cancels/clears m_pendingMimoSignals across
 *        bandwidth and numerology changes (3GPP TS 38.331 Sec. 5.2.2 and Sec. 5.3.5.5).
 *
 * Covers:
 * (1) Initial 6 RBs -> 52 RBs bandwidth expansion (MIB reception, TS 38.331 Sec. 5.2.2) with
 *     both unprecoded and precoded in-flight 6-RB interferers, new 52-RB interference, and
 *     straddling reception past old expiry,
 * (2) Bandwidth shrink (52 RBs -> 6 RBs) with idle passage past old expiry and inter-numerology
 *     HO (mu = 0 52 RBs -> mu = 2 13 RBs, TS 38.331 Sec. 5.3.5.5),
 * (3) Mid-reception SetNoisePowerSpectralDensity() abort plus stale EndRx(), stale
 *     StartRxMimo(oldSignal), and stale EndSignalMimoEarly(oldSignal), and
 * (4) Real NrUePhy + NrSpectrumPhy (m_interferenceData, m_interferenceCtrl, m_interferenceCsiRs,
 *     m_interferenceCsiIm) across SynchronizeWithGnb (6 RBs) -> SetDlBandwidth (52 RBs) ->
 *     SetNumerology(2) (13 RBs).
 */
class NrNtnInterferenceSetNoisePsdBwSwitchMimoResetTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnInterferenceSetNoisePsdBwSwitchMimoResetTestCase()
        : TestCase("Verify NrInterference::SetNoisePowerSpectralDensity prevents MIMO dimension "
                   "mismatch on BW and numerology switch (TS 38.331 Sec. 5.2.2, Sec. 5.3.5.5)")
    {
    }

  private:
    /**
     * Sub-test 1: Bandwidth expansion 6 RBs -> 52 RBs (MIB reception per TS 38.331 Sec. 5.2.2)
     * with both unprecoded and precoded 6-RB in-flight interferers. Verifies CalcOutOfCellInterfCov
     * does not crash in ValArray::AssertEqualDims, accurately accounts for a real new 52-RB
     * interferer, and cancels both stale 6-RB subtraction events before a straddling 52-RB burst.
     */
    void RunBandwidthExpansion6To52RbMibCheck()
    {
        DirectMimoInterfRig rig;
        constexpr uint32_t OLD_RBS = 6;
        constexpr uint32_t NEW_RBS = 52;
        constexpr double NOISE_PSD = 1.0;
        constexpr double OLD_INTERF_PSD = 50.0;
        constexpr double NEW_INTERF_PSD = 3.0;
        constexpr double SERVING_PSD = 100.0;

        auto noise6 = DirectMimoInterfRig::MakeNoisePsd(OLD_RBS, 15000.0, 2.185e9, NOISE_PSD);
        auto noise52 = DirectMimoInterfRig::MakeNoisePsd(NEW_RBS, 15000.0, 2.185e9, NOISE_PSD);

        auto oldInterfUnprecoded = DirectMimoInterfRig::MakeSignal(noise6->GetSpectrumModel(),
                                                                   OLD_INTERF_PSD,
                                                                   2,
                                                                   0,
                                                                   false);
        auto oldInterfPrecoded =
            DirectMimoInterfRig::MakeSignal(noise6->GetSpectrumModel(), OLD_INTERF_PSD, 3, 0, true);
        auto newInterf52 = DirectMimoInterfRig::MakeSignal(noise52->GetSpectrumModel(),
                                                           NEW_INTERF_PSD,
                                                           4,
                                                           0,
                                                           false);
        auto newServing1 =
            DirectMimoInterfRig::MakeSignal(noise52->GetSpectrumModel(), SERVING_PSD, 1, 1, false);
        auto newServing2 =
            DirectMimoInterfRig::MakeSignal(noise52->GetSpectrumModel(), SERVING_PSD, 1, 1, false);

        rig.interf->SetNoisePowerSpectralDensity(noise6);

        // Two 6-RB interferers expiring at 3.0 ms and 3.5 ms.
        Simulator::Schedule(MilliSeconds(1),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            oldInterfUnprecoded,
                            MilliSeconds(2));
        Simulator::Schedule(MilliSeconds(1),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            oldInterfPrecoded,
                            MicroSeconds(2500));

        // Switch 6 RBs -> 52 RBs at 1.4 ms while both 6-RB signals are in flight.
        Simulator::Schedule(MicroSeconds(1400),
                            &NrInterference::SetNoisePowerSpectralDensity,
                            rig.interf,
                            noise52);

        // Reception 1 [1.5 ms, 2.5 ms] on 52 RBs with a real 52-RB out-of-cell interferer.
        Simulator::Schedule(MicroSeconds(1500),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            newInterf52,
                            MilliSeconds(1));
        Simulator::Schedule(MicroSeconds(1500),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            newServing1,
                            MilliSeconds(1));
        Simulator::Schedule(MicroSeconds(1500),
                            &NrInterference::StartRxMimo,
                            rig.interf,
                            newServing1);
        Simulator::Schedule(MicroSeconds(2500), &NrInterference::EndRx, rig.interf);

        // Reception 2 [2.8 ms, 3.8 ms] straddles both old 3.0 ms and 3.5 ms expiry times.
        Simulator::Schedule(MicroSeconds(2800),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            newServing2,
                            MilliSeconds(1));
        Simulator::Schedule(MicroSeconds(2800),
                            &NrInterference::StartRxMimo,
                            rig.interf,
                            newServing2);
        Simulator::Schedule(MicroSeconds(3800), &NrInterference::EndRx, rig.interf);

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rig.sisoSinrReports.size(),
                              2u,
                              "Both 52-RB receptions must report SISO SINR");
        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrBatches.size(),
                              2u,
                              "Both 52-RB receptions must report MIMO SINR");
        NS_TEST_ASSERT_MSG_EQ(rig.mimoSignalBatches.size(),
                              2u,
                              "Both 52-RB receptions must report MIMO signal chunks");

        // Reception 1: real 52-RB interferer included, stale 6-RB interferers purged.
        const double expectedSinr1 = SERVING_PSD / (NOISE_PSD + NEW_INTERF_PSD);
        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrBatches[0].size(),
                              1u,
                              "Reception 1 must contain 1 MIMO chunk");
        const auto& sinr1 = rig.mimoSinrBatches[0][0].mimoSinr;
        const auto& cov1 = rig.mimoSignalBatches[0][0].interfNoiseCov;
        NS_TEST_ASSERT_MSG_EQ(sinr1.GetNumRbs(), NEW_RBS, "Reception 1 must span 52 RBs");
        NS_TEST_ASSERT_MSG_EQ(cov1.GetNumPages(), NEW_RBS, "Reception 1 cov must have 52 pages");
        for (uint32_t rb = 0; rb < NEW_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(rig.sisoSinrReports[0]->ValuesAt(rb),
                                      expectedSinr1,
                                      1e-6,
                                      "Reception 1 SISO SINR mismatch on RB " << rb);
            NS_TEST_EXPECT_MSG_EQ_TOL(sinr1(0, rb),
                                      expectedSinr1,
                                      1e-6,
                                      "Reception 1 MIMO SINR mismatch on RB " << rb);
            NS_TEST_EXPECT_MSG_EQ_TOL(std::real(cov1(0, 0, rb)),
                                      NOISE_PSD + NEW_INTERF_PSD,
                                      1e-6,
                                      "Reception 1 MIMO covariance mismatch on RB " << rb);
        }

        // Reception 2: straddles old 3.0 ms and 3.5 ms expiries cleanly as one 1 ms chunk.
        const double expectedSinr2 = SERVING_PSD / NOISE_PSD;
        NS_TEST_ASSERT_MSG_EQ(
            rig.mimoSinrBatches[1].size(),
            1u,
            "Reception 2 must not be split by cancelled stale 6-RB DoSubtractSignalMimo events");
        NS_TEST_EXPECT_MSG_EQ(rig.mimoSinrBatches[1][0].dur,
                              MilliSeconds(1),
                              "Reception 2 chunk duration must cover full 1 ms");
        const auto& sinr2 = rig.mimoSinrBatches[1][0].mimoSinr;
        NS_TEST_ASSERT_MSG_EQ(sinr2.GetNumRbs(), NEW_RBS, "Reception 2 must span 52 RBs");
        for (uint32_t rb = 0; rb < NEW_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(rig.sisoSinrReports[1]->ValuesAt(rb),
                                      expectedSinr2,
                                      1e-6,
                                      "Reception 2 SISO SINR mismatch on RB " << rb);
            NS_TEST_EXPECT_MSG_EQ_TOL(sinr2(0, rb),
                                      expectedSinr2,
                                      1e-6,
                                      "Reception 2 MIMO SINR mismatch on RB " << rb);
        }
    }

    /**
     * Sub-test 2: Bandwidth shrink (52 RBs -> 6 RBs) with idle passage past old expiry and
     * inter-numerology HO (mu = 0, 52 RBs -> mu = 2, 13 RBs) per TS 38.331 Sec. 5.3.5.5.
     */
    void RunBandwidthShrinkAndNumerologyChangeHoCheck()
    {
        // 3a: Bandwidth shrink 52 RBs -> 6 RBs, then completely idle across old 3.0 ms expiry.
        {
            DirectMimoInterfRig rig;
            auto noise52 = DirectMimoInterfRig::MakeNoisePsd(52, 15000.0, 2.185e9, 1.0);
            auto noise6 = DirectMimoInterfRig::MakeNoisePsd(6, 15000.0, 2.185e9, 1.0);
            auto old52 = DirectMimoInterfRig::MakeSignal(noise52->GetSpectrumModel(), 40.0, 2, 0);
            auto new6 = DirectMimoInterfRig::MakeSignal(noise6->GetSpectrumModel(), 80.0, 1, 1);

            rig.interf->SetNoisePowerSpectralDensity(noise52);
            Simulator::Schedule(MilliSeconds(1),
                                &NrInterference::AddSignalMimo,
                                rig.interf,
                                old52,
                                MilliSeconds(2));
            Simulator::Schedule(MicroSeconds(1200),
                                &NrInterference::SetNoisePowerSpectralDensity,
                                rig.interf,
                                noise6);
            Simulator::Schedule(MicroSeconds(1300),
                                &NrInterference::AddSignalMimo,
                                rig.interf,
                                new6,
                                MicroSeconds(500));
            Simulator::Schedule(MicroSeconds(1300),
                                &NrInterference::StartRxMimo,
                                rig.interf,
                                new6);
            Simulator::Schedule(MicroSeconds(1800), &NrInterference::EndRx, rig.interf);

            // Runs idle across t = 3.0 ms (old52 original expiry) when m_allSignalsMimo is empty.
            Simulator::Stop(MilliSeconds(4));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.sisoSinrReports.size(), 1u, "3a: expected 1 SISO report");
            NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrBatches.size(), 1u, "3a: expected 1 MIMO batch");
            const auto& sinr = rig.mimoSinrBatches[0][0].mimoSinr;
            NS_TEST_ASSERT_MSG_EQ(sinr.GetNumRbs(), 6u, "3a: expected 6 RBs after shrink");
            for (uint32_t rb = 0; rb < 6; ++rb)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(rig.sisoSinrReports[0]->ValuesAt(rb),
                                          80.0,
                                          1e-6,
                                          "3a: SISO SINR mismatch on RB " << rb);
                NS_TEST_EXPECT_MSG_EQ_TOL(sinr(0, rb),
                                          80.0,
                                          1e-6,
                                          "3a: MIMO SINR mismatch on RB " << rb);
            }
        }

        // 3b: Inter-numerology HO (mu = 0, 52 RBs -> mu = 2, 13 RBs).
        {
            DirectMimoInterfRig rig;
            auto noiseMu0 = DirectMimoInterfRig::MakeNoisePsd(52, 15000.0, 2.185e9, 1.0);
            auto noiseMu2 = DirectMimoInterfRig::MakeNoisePsd(13, 60000.0, 2.185e9, 2.0);
            auto oldMu0 =
                DirectMimoInterfRig::MakeSignal(noiseMu0->GetSpectrumModel(), 60.0, 2, 0);
            auto newMu2 =
                DirectMimoInterfRig::MakeSignal(noiseMu2->GetSpectrumModel(), 60.0, 3, 1);

            rig.interf->SetNoisePowerSpectralDensity(noiseMu0);
            Simulator::Schedule(MilliSeconds(1),
                                &NrInterference::AddSignalMimo,
                                rig.interf,
                                oldMu0,
                                MilliSeconds(2));
            Simulator::Schedule(MicroSeconds(1500),
                                &NrInterference::SetNoisePowerSpectralDensity,
                                rig.interf,
                                noiseMu2);
            Simulator::Schedule(MicroSeconds(1600),
                                &NrInterference::AddSignalMimo,
                                rig.interf,
                                newMu2,
                                MicroSeconds(250));
            Simulator::Schedule(MicroSeconds(1600),
                                &NrInterference::StartRxMimo,
                                rig.interf,
                                newMu2);
            Simulator::Schedule(MicroSeconds(1850), &NrInterference::EndRx, rig.interf);

            Simulator::Stop(MilliSeconds(4));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.sisoSinrReports.size(), 1u, "3b: expected 1 SISO report");
            NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrBatches.size(), 1u, "3b: expected 1 MIMO batch");
            const auto& sinr = rig.mimoSinrBatches[0][0].mimoSinr;
            const auto& cov = rig.mimoSignalBatches[0][0].interfNoiseCov;
            NS_TEST_ASSERT_MSG_EQ(sinr.GetNumRbs(), 13u, "3b: expected 13 RBs on mu = 2");
            NS_TEST_ASSERT_MSG_EQ(cov.GetNumPages(), 13u, "3b: expected 13 cov pages on mu = 2");
            for (uint32_t rb = 0; rb < 13; ++rb)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(rig.sisoSinrReports[0]->ValuesAt(rb),
                                          30.0,
                                          1e-6,
                                          "3b: SISO SINR mismatch on RB " << rb);
                NS_TEST_EXPECT_MSG_EQ_TOL(sinr(0, rb),
                                          30.0,
                                          1e-6,
                                          "3b: MIMO SINR mismatch on RB " << rb);
                NS_TEST_EXPECT_MSG_EQ_TOL(std::real(cov(0, 0, rb)),
                                          2.0,
                                          1e-6,
                                          "3b: MIMO cov mismatch on RB " << rb);
            }
        }
    }

    /**
     * Sub-test 3: Mid-reception SetNoisePowerSpectralDensity() (m_receiving == true,
     * m_usingMimoRx == true) followed by stale EndRx(), stale StartRxMimo(oldSignal),
     * and stale EndSignalMimoEarly(oldSignal) both while idle and during a subsequent
     * 52-RB reception.
     */
    void RunMidReceptionResetStaleStartRxAndEarlyEndCheck()
    {
        DirectMimoInterfRig rig;
        constexpr uint32_t OLD_RBS = 6;
        constexpr uint32_t NEW_RBS = 52;

        auto noise6 = DirectMimoInterfRig::MakeNoisePsd(OLD_RBS, 15000.0, 2.185e9, 1.0);
        auto noise52 = DirectMimoInterfRig::MakeNoisePsd(NEW_RBS, 15000.0, 2.185e9, 1.0);
        auto oldInterf = DirectMimoInterfRig::MakeSignal(noise6->GetSpectrumModel(), 40.0, 2, 0);
        auto oldServing = DirectMimoInterfRig::MakeSignal(noise6->GetSpectrumModel(), 50.0, 1, 1);
        auto newServing =
            DirectMimoInterfRig::MakeSignal(noise52->GetSpectrumModel(), 100.0, 1, 1);

        rig.interf->SetNoisePowerSpectralDensity(noise6);

        // Start an active 6-RB MIMO reception with an out-of-cell 6-RB interferer [1 ms, 4 ms].
        Simulator::Schedule(MilliSeconds(1),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            oldInterf,
                            MilliSeconds(3));
        Simulator::Schedule(MilliSeconds(1),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            oldServing,
                            MilliSeconds(3));
        Simulator::Schedule(MilliSeconds(1),
                            &NrInterference::StartRxMimo,
                            rig.interf,
                            oldServing);

        // Reconfigure 6 RBs -> 52 RBs mid-reception at 1.5 ms.
        Simulator::Schedule(MicroSeconds(1500),
                            &NrInterference::SetNoisePowerSpectralDensity,
                            rig.interf,
                            noise52);

        // Stale EndRx() from the aborted 6-RB reception must be ignored cleanly.
        Simulator::Schedule(MicroSeconds(1600), &NrInterference::EndRx, rig.interf);

        // Stale deferred StartRxMimo(oldInterf) must be rejected because oldInterf was purged.
        Simulator::Schedule(MicroSeconds(1700),
                            &NrInterference::StartRxMimo,
                            rig.interf,
                            oldInterf);

        // Stale EndSignalMimoEarly(oldServing) while idle must be a safe no-op.
        Simulator::Schedule(MicroSeconds(1800),
                            &NrInterference::EndSignalMimoEarly,
                            rig.interf,
                            oldServing);

        // New 52-RB serving reception [2.0 ms, 3.0 ms] before old 4.0 ms expiry.
        Simulator::Schedule(MilliSeconds(2),
                            &NrInterference::AddSignalMimo,
                            rig.interf,
                            newServing,
                            MilliSeconds(1));
        Simulator::Schedule(MilliSeconds(2),
                            &NrInterference::StartRxMimo,
                            rig.interf,
                            newServing);

        // Stale EndSignalMimoEarly(oldInterf) mid-new-reception must be a safe no-op.
        Simulator::Schedule(MicroSeconds(2500),
                            &NrInterference::EndSignalMimoEarly,
                            rig.interf,
                            oldInterf);

        Simulator::Schedule(MilliSeconds(3), &NrInterference::EndRx, rig.interf);

        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rig.sisoSinrReports.size(),
                              1u,
                              "Only the post-reset 52-RB reception should emit a SISO report");
        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrBatches.size(),
                              1u,
                              "Only the post-reset 52-RB reception should emit a MIMO batch");
        NS_TEST_ASSERT_MSG_EQ(rig.mimoSinrBatches[0].size(),
                              1u,
                              "Post-reset 52-RB reception must not carry aborted 6-RB chunks or "
                              "split on stale EndSignalMimoEarly");
        NS_TEST_EXPECT_MSG_EQ(rig.mimoSinrBatches[0][0].dur,
                              MilliSeconds(1),
                              "Post-reset 52-RB chunk duration must be 1 ms");
        NS_TEST_EXPECT_MSG_EQ(rig.mimoSinrBatches[0][0].cellId,
                              1u,
                              "Post-reset 52-RB chunk cellId must match serving cell");
        NS_TEST_EXPECT_MSG_EQ(rig.mimoSinrBatches[0][0].rnti,
                              1u,
                              "Post-reset 52-RB chunk RNTI must match serving UE");

        const auto& sinr = rig.mimoSinrBatches[0][0].mimoSinr;
        const auto& cov = rig.mimoSignalBatches[0][0].interfNoiseCov;
        NS_TEST_ASSERT_MSG_EQ(sinr.GetNumRbs(), NEW_RBS, "Post-reset MIMO SINR must span 52 RBs");
        NS_TEST_ASSERT_MSG_EQ(cov.GetNumPages(), NEW_RBS, "Post-reset MIMO cov must have 52 pages");
        for (uint32_t rb = 0; rb < NEW_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(rig.sisoSinrReports[0]->ValuesAt(rb),
                                      100.0,
                                      1e-6,
                                      "Post-reset SISO SINR mismatch on RB " << rb);
            NS_TEST_EXPECT_MSG_EQ_TOL(sinr(0, rb),
                                      100.0,
                                      1e-6,
                                      "Post-reset MIMO SINR mismatch on RB " << rb);
            NS_TEST_EXPECT_MSG_EQ_TOL(std::real(cov(0, 0, rb)),
                                      1.0,
                                      1e-6,
                                      "Post-reset MIMO cov mismatch on RB " << rb);
        }
    }

    /**
     * Sub-test 4: Real NrUePhy + NrSpectrumPhy + MultiModelSpectrumChannel across:
     * (4a) TS 38.331 Sec. 5.2.2 MIB bandwidth expansion (SynchronizeWithGnb 6 RBs ->
     *      SetDlBandwidth(94) 52 RBs) exercising m_interferenceData, m_interferenceCtrl,
     *      m_interferenceCsiRs, and m_interferenceCsiIm, and
     * (4b) TS 38.331 Sec. 5.3.5.5 inter-numerology HO (mu = 0 52 RBs -> mu = 2 13 RBs).
     */
    void RunUePhySpectrumPhyMibAndHoSwitchCheck()
    {
        UePhyBwSwitchMimoRig rig;
        NS_TEST_ASSERT_MSG_EQ(rig.uePhy->GetRbNum(),
                              6u,
                              "Initial cell synchronization must configure 6 RBs");

        // 4a: In-flight 6-RB signals [1.0 ms, 3.0 ms] populating data, ctrl, CSI-RS, and CSI-IM.
        Simulator::Schedule(MilliSeconds(1), [&rig]() {
            rig.ueSpecPhy->StartRx(rig.MakeCurrentDlData(UePhyBwSwitchMimoRig::NEIGHBOR_CELL,
                                                         99,
                                                         UePhyBwSwitchMimoRig::INTERF_MULT,
                                                         MilliSeconds(2)));
            rig.ueSpecPhy->StartRx(rig.MakeCurrentDlCtrl(UePhyBwSwitchMimoRig::NEIGHBOR_CELL,
                                                         UePhyBwSwitchMimoRig::INTERF_MULT,
                                                         MilliSeconds(2)));
            rig.ueSpecPhy->StartRx(rig.MakeCurrentCsiRs(UePhyBwSwitchMimoRig::CELL_1,
                                                        UePhyBwSwitchMimoRig::UE_RNTI,
                                                        UePhyBwSwitchMimoRig::SNR_LINEAR,
                                                        MilliSeconds(2)));
        });

        // MIB bandwidth expansion: 6 RBs -> 52 RBs at 1.3 ms while 6-RB signals are in flight.
        Simulator::Schedule(MicroSeconds(1300), [&rig]() {
            rig.uePhy->GetUeCphySapProvider()->SetDlBandwidth(94);
        });

        // Serving 52-RB DL CTRL [1.4 ms, 1.4 ms + 1 sym] before 3.0 ms expiry.
        Simulator::Schedule(MicroSeconds(1400), [&rig]() {
            rig.ueSpecPhy->StartRx(rig.MakeCurrentDlCtrl(UePhyBwSwitchMimoRig::CELL_1,
                                                         UePhyBwSwitchMimoRig::SNR_LINEAR,
                                                         rig.uePhy->GetSymbolPeriod()));
        });

        // Serving 52-RB DL DATA burst #1 [1.5 ms, 2.0 ms] before 3.0 ms expiry.
        Simulator::Schedule(MicroSeconds(1500), [&rig]() {
            rig.ArmCurrentDlTb(0, 1);
            rig.ueSpecPhy->StartRx(rig.MakeCurrentDlData(UePhyBwSwitchMimoRig::CELL_1,
                                                         UePhyBwSwitchMimoRig::UE_RNTI,
                                                         UePhyBwSwitchMimoRig::SNR_LINEAR,
                                                         MicroSeconds(500)));
        });

        // Serving 52-RB CSI-RS -> CSI-IM [2.1 ms, ~2.17 ms] before 3.0 ms expiry.
        Simulator::Schedule(MicroSeconds(2100), [&rig]() {
            rig.ueSpecPhy->StartRx(rig.MakeCurrentCsiRs(UePhyBwSwitchMimoRig::CELL_1,
                                                        UePhyBwSwitchMimoRig::UE_RNTI,
                                                        UePhyBwSwitchMimoRig::SNR_LINEAR,
                                                        rig.uePhy->GetSymbolPeriod()));
        });

        // Serving 52-RB DL DATA burst #2 [2.8 ms, 3.3 ms] straddling old 3.0 ms expiry.
        Simulator::Schedule(MicroSeconds(2800), [&rig]() {
            rig.ArmCurrentDlTb(1, 2);
            rig.ueSpecPhy->StartRx(rig.MakeCurrentDlData(UePhyBwSwitchMimoRig::CELL_1,
                                                         UePhyBwSwitchMimoRig::UE_RNTI,
                                                         UePhyBwSwitchMimoRig::SNR_LINEAR,
                                                         MicroSeconds(500)));
        });

        // 4b: Inter-numerology HO (mu = 0, 52 RBs -> mu = 2, 13 RBs) per TS 38.331 Sec. 5.3.5.5.
        Simulator::Schedule(MilliSeconds(5), [&rig]() {
            rig.ueSpecPhy->StartRx(rig.MakeCurrentDlData(UePhyBwSwitchMimoRig::NEIGHBOR_CELL,
                                                         99,
                                                         UePhyBwSwitchMimoRig::INTERF_MULT,
                                                         MilliSeconds(2)));
        });
        Simulator::Schedule(MicroSeconds(5300), [&rig]() {
            rig.uePhy->DoSetCellId(UePhyBwSwitchMimoRig::CELL_3);
            rig.uePhy->GetUeCphySapProvider()->SetNumerology(2);
        });

        // Serving 13-RB DL DATA burst #3 [5.5 ms, 5.75 ms] before 7.0 ms expiry.
        Simulator::Schedule(MicroSeconds(5500), [&rig]() {
            rig.ArmCurrentDlTb(2, 5);
            rig.ueSpecPhy->StartRx(rig.MakeCurrentDlData(UePhyBwSwitchMimoRig::CELL_3,
                                                         UePhyBwSwitchMimoRig::UE_RNTI,
                                                         UePhyBwSwitchMimoRig::SNR_LINEAR,
                                                         MicroSeconds(250)));
        });

        // Serving 13-RB DL DATA burst #4 [6.9 ms, 7.15 ms] straddling old 7.0 ms expiry.
        Simulator::Schedule(MicroSeconds(6900), [&rig]() {
            rig.ArmCurrentDlTb(3, 6);
            rig.ueSpecPhy->StartRx(rig.MakeCurrentDlData(UePhyBwSwitchMimoRig::CELL_3,
                                                         UePhyBwSwitchMimoRig::UE_RNTI,
                                                         UePhyBwSwitchMimoRig::SNR_LINEAR,
                                                         MicroSeconds(250)));
        });

        Simulator::Stop(MilliSeconds(9));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rig.uePhy->GetRbNum(),
                              13u,
                              "Inter-numerology HO to mu = 2 must yield 13 RBs");
        NS_TEST_EXPECT_MSG_EQ(rig.dlCtrlRxCount,
                              1u,
                              "Serving 52-RB DL CTRL after MIB BW switch must be received");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              4u,
                              "All 4 post-switch DL DATA transport blocks must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqAckCount,
                              4u,
                              "All 4 post-switch DL DATA transport blocks must emit HARQ ACK");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqNackCount,
                              0u,
                              "No post-switch DL DATA transport block may emit HARQ NACK");

        NS_TEST_ASSERT_MSG_EQ(rig.dataSisoSinrReports.size(),
                              4u,
                              "Expected 4 DL DATA SISO SINR reports");
        NS_TEST_ASSERT_MSG_EQ(rig.dataMimoSinrBatches.size(),
                              4u,
                              "Expected 4 DL DATA MIMO SINR batches");
        const std::array<uint32_t, 4> expectedRbs{52u, 52u, 13u, 13u};
        for (size_t i = 0; i < 4; ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(rig.dataMimoSinrBatches[i].size(),
                                  1u,
                                  "DL DATA burst " << i << " must have 1 uninterrupted MIMO chunk");
            const auto& mimoSinr = rig.dataMimoSinrBatches[i][0].mimoSinr;
            NS_TEST_ASSERT_MSG_EQ(mimoSinr.GetNumRbs(),
                                  expectedRbs[i],
                                  "DL DATA burst " << i << " RB count mismatch");
            for (uint32_t rb = 0; rb < expectedRbs[i]; ++rb)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(rig.dataSisoSinrReports[i]->ValuesAt(rb),
                                          UePhyBwSwitchMimoRig::SNR_LINEAR,
                                          1e-3,
                                          "DL DATA burst " << i << " SISO SINR mismatch on RB "
                                                           << rb);
                NS_TEST_EXPECT_MSG_EQ_TOL(mimoSinr(0, rb),
                                          UePhyBwSwitchMimoRig::SNR_LINEAR,
                                          1e-3,
                                          "DL DATA burst " << i << " MIMO SINR mismatch on RB "
                                                           << rb);
            }
        }

        // Verify post-switch 52-RB CSI-RS and CSI-IM chunks evaluated without stale 6-RB state.
        NS_TEST_ASSERT_MSG_EQ(rig.csiRsMimoSignalBatches.size(),
                              1u,
                              "Expected 1 post-switch 52-RB CSI-RS MIMO signal batch");
        NS_TEST_ASSERT_MSG_EQ(rig.csiRsMimoSignalBatches[0].empty(),
                              false,
                              "Post-switch CSI-RS MIMO signal batch must be non-empty");
        NS_TEST_EXPECT_MSG_EQ(rig.csiRsMimoSignalBatches[0].back().interfNoiseCov.GetNumPages(),
                              52u,
                              "Post-switch CSI-RS covariance must have 52 pages");

        NS_TEST_ASSERT_MSG_EQ(rig.csiImMimoSignalBatches.size(),
                              2u,
                              "Expected pre-switch 6-RB and post-switch 52-RB CSI-IM batches");
        NS_TEST_ASSERT_MSG_EQ(rig.csiImMimoSignalBatches[1].empty(),
                              false,
                              "Post-switch CSI-IM MIMO signal batch must be non-empty");
        const auto& postCsiImCov = rig.csiImMimoSignalBatches[1].back().interfNoiseCov;
        NS_TEST_ASSERT_MSG_EQ(postCsiImCov.GetNumPages(),
                              52u,
                              "Post-switch CSI-IM covariance must have 52 pages");
        const double noiseVal52 =
            NrSpectrumValueHelper::CreateNoisePowerSpectralDensity(
                rig.uePhy->GetNoiseFigure(),
                NrSpectrumValueHelper::GetSpectrumModel(52, 2.185e9, 15000.0))
                ->ValuesAt(0);
        for (uint32_t rb = 0; rb < 52; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                std::real(postCsiImCov(0, 0, rb)),
                noiseVal52,
                1e-6 * noiseVal52,
                "Post-switch CSI-IM covariance must contain only thermal noise on RB " << rb);
        }
    }

    void DoRun() override
    {
        RunBandwidthExpansion6To52RbMibCheck();
        RunBandwidthShrinkAndNumerologyChangeHoCheck();
        RunMidReceptionResetStaleStartRxAndEarlyEndCheck();
        RunUePhySpectrumPhyMibAndHoSwitchCheck();
    }
};

/**
 * @ingroup tests
 * @brief Verify that NrSpectrumPhy::StartRxUlCtrl tracks signalEnd across TA-tolerance
 *        deferral under RX_UL_SRS and RX_DATA, drops expired deferred bursts without ghost
 *        RX_UL_CTRL overlap or wrong-slot RACH/HARQ/SR delivery, clamps non-expired deferred
 *        receptions to remainingDuration = signalEnd - now, and registers deferred events
 *        via TrackDeferredRxEvent() so DoDispose() cancels them cleanly without dereferencing
 *        m_phy after disposal (3GPP TS 38.213 Sec. 4.2, TR 38.821 Sec. 6.1.1).
 */
class NrNtnSpectrumPhyStartRxUlCtrlDeferralTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnSpectrumPhyStartRxUlCtrlDeferralTestCase()
        : TestCase("Verify NrSpectrumPhy::StartRxUlCtrl signalEnd clamping, expired-burst "
                   "drop, and DoDispose deferred-event cancellation (TS 38.213 Sec. 4.2, "
                   "TR 38.821 Sec. 6.1.1)")
    {
    }

  private:
    static constexpr int64_t SYM_NS_MU1 = 35714; ///< OFDM symbol duration at mu = 1 (500 us / 14)
    static constexpr int64_t SYM_NS_MU2 = 17857; ///< OFDM symbol duration at mu = 2 (250 us / 14)

    /**
     * Timestamped delivery record for a non-SRS UL CTRL message.
     */
    struct CtrlDeliveryRecord
    {
        Time time;                             ///< Simulation time when EndRxCtrl delivered msg
        NrControlMessage::messageType msgType; ///< Delivered NrControlMessage type
    };

    /**
     * Timestamped ChannelOccupied trace record emitted by NrSpectrumPhy::ChangeState().
     */
    struct ChannelOccRecord
    {
        Time time;     ///< Simulation time when ChannelOccupied fired
        Time duration; ///< Occupancy duration reported to ChannelOccupied
    };

    /**
     * Observer struct declared ahead of GnbUlTaDeferralRig for safe RAII teardown.
     */
    struct CtrlObserver
    {
        std::vector<CtrlDeliveryRecord> nonSrsRecords; ///< Delivered non-SRS UL CTRL records
        std::vector<ChannelOccRecord> channelOccRecords; ///< ChannelOccupied trace records
        uint32_t srsCount{0};                          ///< Count of delivered SRS messages
        std::function<void()> onSrsRx;                 ///< Optional hook invoked on EndRxSrs
    };

    /**
     * Custom DefaultSimulatorImpl subclass detecting any uncancelled event that survives
     * NrSpectrumPhy::DoDispose(). Cancels leaked events right before Invoke() so TDD Red
     * fails cleanly via assertion (exit code 1) instead of SIGSEGV on m_phy->GetCellId().
     */
    class PostDisposeEventGuardSimulatorImpl : public DefaultSimulatorImpl
    {
      public:
        /**
         * Arm post-disposal leak detection for all events scheduled strictly after @p afterTime
         * excluding the simulation stop event @p stopEventUid.
         *
         * @param afterTime Timestamp at which NrSpectrumPhy::Dispose() was called.
         * @param stopEventUid Event UID returned by Simulator::Stop().
         */
        void ArmPostDisposeGuard(Time afterTime, uint32_t stopEventUid)
        {
            m_guardArmed = true;
            m_guardAfterTs = static_cast<uint64_t>(afterTime.GetTimeStep());
            m_stopEventUid = stopEventUid;
        }

        /**
         * Inspect each event popped from the scheduler before Invoke().
         *
         * @param id Event about to execute.
         */
        void PreEventHook(const EventId& id) override
        {
            if (!m_guardArmed || id.GetTs() <= m_guardAfterTs || id.GetUid() == m_stopEventUid)
            {
                return;
            }
            EventImpl* impl = id.PeekEventImpl();
            if (impl != nullptr && !impl->IsCancelled())
            {
                ++m_uncancelledPostDisposeEvents;
                m_uncancelledEventTimes.push_back(TimeStep(static_cast<int64_t>(id.GetTs())));
                impl->Cancel();
            }
        }

        uint32_t m_uncancelledPostDisposeEvents{0}; ///< Count of leaked uncancelled events
        std::vector<Time> m_uncancelledEventTimes;  ///< Timestamps of leaked uncancelled events

      private:
        bool m_guardArmed{false};                       ///< True after Dispose() is called
        uint64_t m_guardAfterTs{0};                     ///< Disposal timestamp in time steps
        uint32_t m_stopEventUid{EventId::UID::INVALID}; ///< Excluded Simulator::Stop() UID
    };

    /**
     * RAII guard installing PostDisposeEventGuardSimulatorImpl before rig construction and
     * ensuring Simulator::Destroy() resets the singleton simulator on scope exit.
     */
    struct ScopedPostDisposeSimGuard
    {
        Ptr<PostDisposeEventGuardSimulatorImpl> simImpl; ///< Installed custom simulator impl

        /**
         * Reset any prior simulator state and install PostDisposeEventGuardSimulatorImpl.
         */
        ScopedPostDisposeSimGuard()
        {
            Simulator::Destroy();
            simImpl = CreateObject<PostDisposeEventGuardSimulatorImpl>();
            Simulator::SetImplementation(simImpl);
        }

        /**
         * Tear down the custom simulator implementation before releasing simImpl.
         */
        ~ScopedPostDisposeSimGuard()
        {
            Simulator::Destroy();
            simImpl = nullptr;
        }

        ScopedPostDisposeSimGuard(const ScopedPostDisposeSimGuard&) = delete;
        ScopedPostDisposeSimGuard& operator=(const ScopedPostDisposeSimGuard&) = delete;
    };

    /**
     * Wire @p obs to record every UL CTRL delivery (with timestamp and message type), SRS
     * completions, and ChannelOccupied transitions on @p rig.
     *
     * @param rig Target GnbUlTaDeferralRig instance.
     * @param obs Observer struct (must outlive @p rig).
     */
    static void AttachObserver(GnbUlTaDeferralRig& rig, CtrlObserver& obs)
    {
        rig.gnbRxPhy->SetPhyRxCtrlEndOkCallback(
            [&obs](const std::list<Ptr<NrControlMessage>>& msgs, uint32_t) {
                bool sawSrs = false;
                for (const auto& msg : msgs)
                {
                    if (!msg)
                    {
                        continue;
                    }
                    if (msg->GetMessageType() == NrControlMessage::SRS)
                    {
                        ++obs.srsCount;
                        sawSrs = true;
                    }
                    else
                    {
                        obs.nonSrsRecords.push_back(
                            CtrlDeliveryRecord{Simulator::Now(), msg->GetMessageType()});
                    }
                }
                if (sawSrs && obs.onSrsRx)
                {
                    obs.onSrsRx();
                }
            });

        rig.gnbRxPhy->TraceConnectWithoutContext(
            "ChannelOccupied",
            MakeBoundCallback(
                +[](CtrlObserver* o, Time dur) {
                    o->channelOccRecords.push_back(ChannelOccRecord{Simulator::Now(), dur});
                },
                &obs));
    }

    /**
     * Build a non-SRS UL CTRL signal carrying RACH preamble, DL HARQ feedback, and SR messages.
     *
     * @param rig Rig providing spectrum model, PSD, channel matrix, and stub TX PHY.
     * @param rnti Originating UE RNTI for HARQ and SR messages.
     * @param rbs Active RB indices.
     * @param psdVal Linear received PSD value on active RBs.
     * @param duration Physical UL CTRL burst duration.
     * @return Allocated NrSpectrumSignalParametersUlCtrlFrame.
     */
    static Ptr<NrSpectrumSignalParametersUlCtrlFrame> MakeUlCtrlBundleParams(
        const GnbUlTaDeferralRig& rig,
        uint16_t rnti,
        const std::vector<int>& rbs,
        double psdVal,
        Time duration)
    {
        auto params = Create<NrSpectrumSignalParametersUlCtrlFrame>();
        params->duration = duration;
        params->txPhy = rig.ueTxStubPhy;
        params->psd = rig.MakePsd(rbs, psdVal);
        params->spectrumChannelMatrix = rig.MakeChannelMatrix(params->psd);
        params->cellId = GnbUlTaDeferralRig::CELL_ID;

        Ptr<NrRachPreambleMessage> rach = Create<NrRachPreambleMessage>();
        rach->SetRapId(7);
        params->ctrlMsgList.push_back(rach);

        Ptr<NrDlHarqFeedbackMessage> harq = Create<NrDlHarqFeedbackMessage>();
        DlHarqInfo dlHarq;
        dlHarq.m_rnti = rnti;
        dlHarq.m_harqProcessId = 0;
        dlHarq.m_harqStatus = DlHarqInfo::ACK;
        dlHarq.m_bwpIndex = 0;
        harq->SetDlHarqFeedback(dlHarq);
        params->ctrlMsgList.push_back(harq);

        Ptr<NrSRMessage> sr = Create<NrSRMessage>();
        sr->SetRNTI(rnti);
        params->ctrlMsgList.push_back(sr);
        return params;
    }

    /**
     * Build a single-message DL HARQ UL CTRL signal.
     *
     * @param rig Rig providing spectrum model, PSD, channel matrix, and stub TX PHY.
     * @param rnti Originating UE RNTI.
     * @param rbs Active RB indices.
     * @param psdVal Linear received PSD value on active RBs.
     * @param duration Physical UL CTRL burst duration.
     * @return Allocated NrSpectrumSignalParametersUlCtrlFrame.
     */
    static Ptr<NrSpectrumSignalParametersUlCtrlFrame> MakeUlCtrlHarqParams(
        const GnbUlTaDeferralRig& rig,
        uint16_t rnti,
        const std::vector<int>& rbs,
        double psdVal,
        Time duration)
    {
        auto params = Create<NrSpectrumSignalParametersUlCtrlFrame>();
        params->duration = duration;
        params->txPhy = rig.ueTxStubPhy;
        params->psd = rig.MakePsd(rbs, psdVal);
        params->spectrumChannelMatrix = rig.MakeChannelMatrix(params->psd);
        params->cellId = GnbUlTaDeferralRig::CELL_ID;

        Ptr<NrDlHarqFeedbackMessage> harq = Create<NrDlHarqFeedbackMessage>();
        DlHarqInfo dlHarq;
        dlHarq.m_rnti = rnti;
        dlHarq.m_harqProcessId = 1;
        dlHarq.m_harqStatus = DlHarqInfo::ACK;
        dlHarq.m_bwpIndex = 0;
        harq->SetDlHarqFeedback(dlHarq);
        params->ctrlMsgList.push_back(harq);
        return params;
    }

    /**
     * Sub-test 1: Expired UL CTRL behind RX_UL_SRS.
     * (1a) mu = 1, MaxTaResidualTolerance = 50 us: 1-sym SRS (35713 ns) co-arriving at the
     *      last symbol of slot N with 1-sym UL CTRL (35713 ns, RACH + DL_HARQ + SR).
     *      Verifies expired UL CTRL is dropped without ghost RX_UL_CTRL, zero wrong-slot
     *      RACH/HARQ/SR delivery in slot N+1, and zero overlap/deferral of slot N+1 UL DATA.
     * (1b) mu = 2, MaxTaResidualTolerance = 50 us: shorter 1-sym UL CTRL (17856 ns) behind
     *      2-sym SRS (35713 ns) in an otherwise idle next slot.
     */
    void RunExpiredUlCtrlBehindSrsCheck()
    {
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const std::vector<int> dataRbs{0, 1, 2, 3, 4, 5, 6, 7};
        const std::vector<int> ctrlRbs{8, 9};

        // 1a: mu = 1, 1-sym SRS + co-arriving 1-sym UL CTRL + next-slot UL DATA at tSlotNext.
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), true);
            AttachObserver(rig, obs);

            const Time tSlotNext = MilliSeconds(1) + MicroSeconds(500);
            const Time t0 = tSlotNext - NanoSeconds(SYM_NS_MU1);
            const Time oneSymDur = NanoSeconds(SYM_NS_MU1 - 1);
            const Time nextDataDur = NanoSeconds(12 * SYM_NS_MU1 - 2);

            rig.gnbRxPhy->AddExpectedSrsRnti(1);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlBundleParams(rig, 1, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));

            // Schedule slot-(N+1) UL DATA from t0 + 10 us so its event UID orders after any
            // ghost StartRxUlCtrl deferral created at t0 for tSlotNext.
            auto nextDataParams =
                rig.MakeUlDataParams(2, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, nextDataDur);
            Simulator::Schedule(t0 + MicroSeconds(10),
                                [&rig, &dataRbs, tSlotNext, nextDataParams]() {
                                    Simulator::Schedule(tSlotNext - Simulator::Now(),
                                                        [&rig, &dataRbs, nextDataParams]() {
                                                            rig.ArmUlExpectedTb(2,
                                                                                dataRbs,
                                                                                0,
                                                                                0,
                                                                                12,
                                                                                3);
                                                            rig.gnbRxPhy->StartRx(nextDataParams);
                                                        });
                                });

            Time sampledDataStart = Time(0);
            Time sampledDataDur = Time(0);
            Simulator::Schedule(tSlotNext + MicroSeconds(1),
                                [&rig, &sampledDataStart, &sampledDataDur]() {
                                    sampledDataStart = rig.gnbRxPhy->GetFirstRxStart();
                                    sampledDataDur = rig.gnbRxPhy->GetFirstRxDuration();
                                });

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(obs.srsCount, 1u, "1a: preceding 1-sym SRS must complete");
            NS_TEST_EXPECT_MSG_EQ(
                obs.nonSrsRecords.size(),
                0u,
                "1a: expired 1-sym UL CTRL behind 1-sym SRS must be dropped (zero wrong-slot "
                "RACH/HARQ/SR delivery)");
            NS_TEST_ASSERT_MSG_EQ(
                obs.channelOccRecords.size(),
                1u,
                "1a: only slot-(N+1) UL DATA may occupy channel (zero ghost RX_UL_CTRL)");
            if (!obs.channelOccRecords.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[0].time,
                                      tSlotNext,
                                      "1a: slot-(N+1) UL DATA must start immediately at tSlotNext");
                NS_TEST_EXPECT_MSG_EQ(
                    obs.channelOccRecords[0].duration,
                    nextDataDur,
                    "1a: slot-(N+1) UL DATA must not be truncated by ghost RX_UL_CTRL");
            }
            NS_TEST_EXPECT_MSG_EQ(sampledDataStart,
                                  tSlotNext,
                                  "1a: gnbRxPhy firstRxStart must equal tSlotNext (not deferred)");
            NS_TEST_EXPECT_MSG_EQ(sampledDataDur,
                                  nextDataDur,
                                  "1a: gnbRxPhy firstRxDuration must equal full nextDataDur");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2],
                                  1u,
                                  "1a: slot-(N+1) UL DATA must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true),
                                  1u,
                                  "1a: slot-(N+1) UL DATA must emit UL HARQ ACK");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(false),
                                  0u,
                                  "1a: slot-(N+1) UL DATA must not emit UL HARQ NACK");
        }

        // 1b: mu = 2, shorter 1-sym UL CTRL behind 2-sym SRS (idle next slot).
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(2, MicroSeconds(50), false);
            AttachObserver(rig, obs);

            const Time t0 = MilliSeconds(1);
            const Time twoSymDur = NanoSeconds(2 * SYM_NS_MU2 - 1);
            const Time oneSymDur = NanoSeconds(SYM_NS_MU2 - 1);

            rig.gnbRxPhy->AddExpectedSrsRnti(1);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlBundleParams(rig, 1, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(obs.srsCount, 1u, "1b: preceding 2-sym SRS must complete");
            NS_TEST_EXPECT_MSG_EQ(obs.nonSrsRecords.size(),
                                  0u,
                                  "1b: shorter expired UL CTRL behind 2-sym SRS must be dropped");
            NS_TEST_EXPECT_MSG_EQ(
                obs.channelOccRecords.size(),
                0u,
                "1b: expired UL CTRL must never trigger ghost RX_UL_CTRL ChannelOccupied");
        }
    }

    /**
     * Sub-test 2: Expired UL CTRL behind RX_DATA.
     * (2a) mu = 1, MaxTaResidualTolerance = 50 us: 1-sym UL DATA (35713 ns) co-arriving at the
     *      last symbol of slot N with 1-sym UL CTRL (35713 ns, RACH + DL_HARQ + SR on orthogonal
     *      PUCCH RBs), followed by slot-(N+1) UL DATA at tSlotNext.
     * (2b) mu = 2, MaxTaResidualTolerance = 50 us: shorter 1-sym UL CTRL (17856 ns) behind
     *      2-sym UL DATA (35713 ns) in an idle next slot.
     */
    void RunExpiredUlCtrlBehindDataCheck()
    {
        const std::vector<int> dataRbs{0, 1, 2, 3, 4, 5, 6, 7};
        const std::vector<int> ctrlRbs{8, 9};

        // 2a: mu = 1, 1-sym UL DATA + co-arriving 1-sym UL CTRL + next-slot UL DATA.
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), true);
            AttachObserver(rig, obs);

            const Time tSlotNext = MilliSeconds(1) + MicroSeconds(500);
            const Time t0 = tSlotNext - NanoSeconds(SYM_NS_MU1);
            const Time oneSymDur = NanoSeconds(SYM_NS_MU1 - 1);
            const Time nextDataDur = NanoSeconds(12 * SYM_NS_MU1 - 2);

            rig.ScheduleArmUlExpectedTb(t0, 1, dataRbs, 0, 13, 1, 2);
            rig.ScheduleRx(
                t0,
                rig.MakeUlDataParams(1, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlBundleParams(rig, 1, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));

            auto nextDataParams =
                rig.MakeUlDataParams(2, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, nextDataDur);
            Simulator::Schedule(t0 + MicroSeconds(10),
                                [&rig, &dataRbs, tSlotNext, nextDataParams]() {
                                    Simulator::Schedule(tSlotNext - Simulator::Now(),
                                                        [&rig, &dataRbs, nextDataParams]() {
                                                            rig.ArmUlExpectedTb(2,
                                                                                dataRbs,
                                                                                1,
                                                                                0,
                                                                                12,
                                                                                3);
                                                            rig.gnbRxPhy->StartRx(nextDataParams);
                                                        });
                                });

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  "2a: preceding 1-sym UL DATA must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(
                obs.nonSrsRecords.size(),
                0u,
                "2a: expired 1-sym UL CTRL behind 1-sym UL DATA must be dropped (zero wrong-slot "
                "RACH/HARQ/SR delivery)");
            NS_TEST_ASSERT_MSG_EQ(
                obs.channelOccRecords.size(),
                2u,
                "2a: only slot-N UL DATA and slot-(N+1) UL DATA may occupy channel (zero ghost "
                "RX_UL_CTRL)");
            if (obs.channelOccRecords.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[0].time,
                                      t0,
                                      "2a: first ChannelOccupied must be slot-N UL DATA at t0");
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[1].time,
                                      tSlotNext,
                                      "2a: second ChannelOccupied must be slot-(N+1) UL DATA at "
                                      "tSlotNext");
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[1].duration,
                                      nextDataDur,
                                      "2a: slot-(N+1) UL DATA duration must be unclipped");
            }
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2],
                                  1u,
                                  "2a: slot-(N+1) UL DATA must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true),
                                  2u,
                                  "2a: both UL DATA bursts must emit UL HARQ ACK");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(false),
                                  0u,
                                  "2a: neither UL DATA burst may emit UL HARQ NACK");
        }

        // 2b: mu = 2, shorter 1-sym UL CTRL behind 2-sym UL DATA (idle next slot).
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(2, MicroSeconds(50), false);
            AttachObserver(rig, obs);

            const Time t0 = MilliSeconds(1);
            const Time twoSymDur = NanoSeconds(2 * SYM_NS_MU2 - 1);
            const Time oneSymDur = NanoSeconds(SYM_NS_MU2 - 1);

            rig.ScheduleArmUlExpectedTb(t0, 1, dataRbs, 0, 12, 2, 2);
            rig.ScheduleRx(
                t0,
                rig.MakeUlDataParams(1, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlBundleParams(rig, 1, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  "2b: preceding 2-sym UL DATA must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(obs.nonSrsRecords.size(),
                                  0u,
                                  "2b: shorter expired UL CTRL behind 2-sym UL DATA must be "
                                  "dropped");
            NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords.size(),
                                  1u,
                                  "2b: only preceding UL DATA may emit ChannelOccupied");
        }
    }

    /**
     * Sub-test 3: Valid non-expired deferred UL CTRL must clamp EndRxCtrl, m_firstRxDuration,
     * and ChannelOccupied to remainingDuration = signalEnd - now while keeping
     * m_firstRxNominalDuration = params->duration for simultaneous multi-UE UL CTRL.
     * (3a) RX_UL_SRS (1 sym) -> 2-sym UL CTRL (RACH + DL_HARQ + SR) + next-slot UL DATA.
     * (3b) RX_DATA (1 sym) -> 2-sym UL CTRL (RACH + DL_HARQ + SR) + next-slot UL DATA.
     * (3c) Multi-UE simultaneous 2x 2-sym UL CTRL deferred behind 1-sym SRS.
     */
    void RunPartialDeferredUlCtrlClampedToSignalEndCheck()
    {
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const std::vector<int> dataRbs{0, 1, 2, 3, 4, 5, 6, 7};
        const std::vector<int> ctrlRbs{8, 9};
        const Time tSlotNext = MilliSeconds(1) + MicroSeconds(500);
        const Time t0 = tSlotNext - NanoSeconds(2 * SYM_NS_MU1);
        const Time oneSymDur = NanoSeconds(SYM_NS_MU1 - 1);
        const Time twoSymDur = NanoSeconds(2 * SYM_NS_MU1 - 1);
        const Time signalEnd = t0 + twoSymDur; // tSlotNext - 1 ns (strictly inside slot N)
        const Time expectedWake = t0 + oneSymDur + NanoSeconds(1);
        const Time expectedRemaining = signalEnd - expectedWake;
        const Time nextDataArrival = tSlotNext + MicroSeconds(5);
        const Time nextDataDur = NanoSeconds(12 * SYM_NS_MU1 - 2);

        // 3a: RX_UL_SRS -> 2-sym UL CTRL clamped to signalEnd.
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), true);
            AttachObserver(rig, obs);

            rig.gnbRxPhy->AddExpectedSrsRnti(1);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlBundleParams(rig, 1, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSymDur));

            Time sampledStart = Time(0);
            Time sampledDur = Time(0);
            Simulator::Schedule(expectedWake + MicroSeconds(5),
                                [&rig, &sampledStart, &sampledDur]() {
                                    sampledStart = rig.gnbRxPhy->GetFirstRxStart();
                                    sampledDur = rig.gnbRxPhy->GetFirstRxDuration();
                                });

            rig.ScheduleArmUlExpectedTb(nextDataArrival, 2, dataRbs, 0, 0, 12, 3);
            rig.ScheduleRx(
                nextDataArrival,
                rig.MakeUlDataParams(2, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, nextDataDur));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(obs.srsCount, 1u, "3a: preceding 1-sym SRS must complete");
            NS_TEST_ASSERT_MSG_EQ(obs.nonSrsRecords.size(),
                                  3u,
                                  "3a: non-expired 2-sym UL CTRL must deliver RACH, HARQ, and SR");
            for (const auto& rec : obs.nonSrsRecords)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rec.time,
                    signalEnd,
                    "3a: deferred UL CTRL must finish at exact signalEnd inside slot N (not "
                    "overrun into slot N+1)");
                NS_TEST_EXPECT_MSG_LT(rec.time,
                                      tSlotNext,
                                      "3a: deferred UL CTRL delivery must stay strictly in slot N");
            }
            NS_TEST_EXPECT_MSG_EQ(sampledStart,
                                  expectedWake,
                                  "3a: deferred UL CTRL must start at expectedWake");
            NS_TEST_EXPECT_MSG_EQ(
                sampledDur,
                expectedRemaining,
                "3a: deferred UL CTRL m_firstRxDuration must be clamped to remainingDuration");
            NS_TEST_ASSERT_MSG_EQ(obs.channelOccRecords.size(),
                                  2u,
                                  "3a: expected ChannelOccupied for deferred UL CTRL and next "
                                  "UL DATA");
            if (obs.channelOccRecords.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[0].time,
                                      expectedWake,
                                      "3a: deferred UL CTRL ChannelOccupied start mismatch");
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[0].duration,
                                      expectedRemaining,
                                      "3a: deferred UL CTRL ChannelOccupied must report "
                                      "remainingDuration");
                NS_TEST_EXPECT_MSG_EQ(
                    obs.channelOccRecords[1].time,
                    nextDataArrival,
                    "3a: next-slot UL DATA must start unblocked at nextDataArrival");
            }
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2],
                                  1u,
                                  "3a: next-slot UL DATA must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 1u, "3a: next-slot UL DATA must ACK");
        }

        // 3b: RX_DATA -> 2-sym UL CTRL clamped to signalEnd.
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), true);
            AttachObserver(rig, obs);

            rig.ScheduleArmUlExpectedTb(t0, 1, dataRbs, 0, 12, 1, 2);
            rig.ScheduleRx(
                t0,
                rig.MakeUlDataParams(1, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlBundleParams(rig, 1, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSymDur));

            Time sampledStart = Time(0);
            Time sampledDur = Time(0);
            Simulator::Schedule(expectedWake + MicroSeconds(5),
                                [&rig, &sampledStart, &sampledDur]() {
                                    sampledStart = rig.gnbRxPhy->GetFirstRxStart();
                                    sampledDur = rig.gnbRxPhy->GetFirstRxDuration();
                                });

            rig.ScheduleArmUlExpectedTb(nextDataArrival, 2, dataRbs, 1, 0, 12, 3);
            rig.ScheduleRx(
                nextDataArrival,
                rig.MakeUlDataParams(2, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, nextDataDur));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1],
                                  1u,
                                  "3b: preceding 1-sym UL DATA must decode cleanly");
            NS_TEST_ASSERT_MSG_EQ(obs.nonSrsRecords.size(),
                                  3u,
                                  "3b: non-expired 2-sym UL CTRL behind RX_DATA must deliver "
                                  "RACH, HARQ, and SR");
            for (const auto& rec : obs.nonSrsRecords)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rec.time,
                    signalEnd,
                    "3b: deferred UL CTRL behind RX_DATA must finish at exact signalEnd in slot N");
            }
            NS_TEST_EXPECT_MSG_EQ(sampledStart,
                                  expectedWake,
                                  "3b: deferred UL CTRL behind RX_DATA must start at expectedWake");
            NS_TEST_EXPECT_MSG_EQ(
                sampledDur,
                expectedRemaining,
                "3b: deferred UL CTRL behind RX_DATA m_firstRxDuration must equal "
                "remainingDuration");
            NS_TEST_ASSERT_MSG_EQ(obs.channelOccRecords.size(),
                                  3u,
                                  "3b: expected ChannelOccupied for UL DATA 1, deferred UL CTRL, "
                                  "and UL DATA 2");
            if (obs.channelOccRecords.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[1].duration,
                                      expectedRemaining,
                                      "3b: deferred UL CTRL behind RX_DATA ChannelOccupied must "
                                      "report remainingDuration");
            }
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[2],
                                  1u,
                                  "3b: next-slot UL DATA must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true), 2u, "3b: both UL DATA bursts must ACK");
        }

        // 3c: Multi-UE simultaneous 2x 2-sym UL CTRL deferred behind 1-sym SRS.
        // Verifies m_firstRxNominalDuration remains params->duration (71427 ns) while
        // m_firstRxDuration is clamped to remainingDuration (35713 ns) so UE 2 joins UE 1.
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), false);
            AttachObserver(rig, obs);

            rig.gnbRxPhy->AddExpectedSrsRnti(1);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(
                t0,
                rig.MakeUlCtrlParams(10, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlHarqParams(rig, 11, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSymDur));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(obs.srsCount, 1u, "3c: preceding 1-sym SRS must complete");
            NS_TEST_ASSERT_MSG_EQ(
                obs.nonSrsRecords.size(),
                2u,
                "3c: both simultaneous deferred 2-sym UL CTRL bursts (SR + DL_HARQ) must be "
                "accepted in the same RX_UL_CTRL window");
            if (obs.nonSrsRecords.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.nonSrsRecords[0].msgType,
                                      NrControlMessage::SR,
                                      "3c: first delivered UL CTRL must be SR");
                NS_TEST_EXPECT_MSG_EQ(obs.nonSrsRecords[1].msgType,
                                      NrControlMessage::DL_HARQ,
                                      "3c: second delivered UL CTRL must be DL_HARQ");
            }
            for (const auto& rec : obs.nonSrsRecords)
            {
                NS_TEST_EXPECT_MSG_EQ(rec.time,
                                      signalEnd,
                                      "3c: multi-UE deferred UL CTRL must complete at exact "
                                      "signalEnd");
            }
            NS_TEST_ASSERT_MSG_EQ(obs.channelOccRecords.size(),
                                  1u,
                                  "3c: shared RX_UL_CTRL window must emit 1 ChannelOccupied");
            if (!obs.channelOccRecords.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[0].duration,
                                      expectedRemaining,
                                      "3c: shared RX_UL_CTRL ChannelOccupied must equal "
                                      "remainingDuration");
            }
        }
    }

    /**
     * Sub-test 4: Chained 2-hop UL CTRL deferral (RX_UL_SRS -> back-to-back RX_DATA -> UL CTRL)
     * preserving original signalEnd across re-deferral (mu = 1, MaxTaResidualTolerance = 50 us).
     * (4a) Surviving 3-sym UL CTRL (107141 ns): survives 2 hops (35713 ns SRS + 35713 ns DATA)
     *      and clamps final reception to 35714 ns ending at exact signalEnd = tSlotNext - 1 ns,
     *      leaving slot-(N+1) UL DATA at tSlotNext unblocked (without fix, 71.4 us ghost
     *      RX_UL_CTRL overrun > 50 us drops slot-(N+1) UL DATA completely).
     * (4b) Expiring 2-sym UL CTRL (71427 ns): survives hop-1 SRS but hits exact boundary
     *      wakeTime == signalEnd on hop-2 DATA and must be dropped without scheduling a ghost
     *      RX_UL_CTRL or dropping slot-(N+1) UL DATA.
     */
    void RunChainedTwoHopUlCtrlDeferralCheck()
    {
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const std::vector<int> dataRbs{0, 1, 2, 3, 4, 5, 6, 7};
        const std::vector<int> ctrlRbs{8, 9};
        const Time tSlotNext = MilliSeconds(1) + MicroSeconds(500);
        const Time oneSymDur = NanoSeconds(SYM_NS_MU1 - 1);
        const Time nextDataDur = NanoSeconds(12 * SYM_NS_MU1 - 2);

        // 4a: Surviving 2-hop 3-sym UL CTRL + slot-(N+1) UL DATA at tSlotNext.
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), true);
            AttachObserver(rig, obs);

            const Time t0 = tSlotNext - NanoSeconds(3 * SYM_NS_MU1);
            const Time threeSymDur = NanoSeconds(3 * SYM_NS_MU1 - 1);
            const Time signalEnd = t0 + threeSymDur; // tSlotNext - 1 ns
            const Time expectedHop2Wake = t0 + oneSymDur + oneSymDur + NanoSeconds(1);
            const Time expectedRemaining = signalEnd - expectedHop2Wake;

            auto hop2DataParams =
                rig.MakeUlDataParams(1, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur);
            bool hop2Scheduled = false;
            obs.onSrsRx = [&rig, &dataRbs, hop2DataParams, &hop2Scheduled]() {
                if (!hop2Scheduled)
                {
                    hop2Scheduled = true;
                    // Fires at t0 + oneSymDur right after EndRxSrs transitions to IDLE and 1 ns
                    // before hop-1 deferred StartRxUlCtrl wakes at t0 + oneSymDur + 1 ns.
                    Simulator::ScheduleNow([&rig, &dataRbs, hop2DataParams]() {
                        rig.ArmUlExpectedTb(1, dataRbs, 0, 12, 1, 2);
                        rig.gnbRxPhy->StartRx(hop2DataParams);
                    });
                }
            };

            rig.gnbRxPhy->AddExpectedSrsRnti(10);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(t0,
                           MakeUlCtrlBundleParams(rig,
                                                  10,
                                                  ctrlRbs,
                                                  GnbUlTaDeferralRig::HIGH_SNR_PSD,
                                                  threeSymDur));

            rig.ScheduleArmUlExpectedTb(tSlotNext, 2, dataRbs, 1, 0, 12, 3);
            rig.ScheduleRx(
                tSlotNext,
                rig.MakeUlDataParams(2, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, nextDataDur));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(obs.srsCount, 1u, "4a: hop-1 SRS must complete");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1], 1u, "4a: hop-2 UL DATA must decode");
            NS_TEST_ASSERT_MSG_EQ(
                obs.nonSrsRecords.size(),
                3u,
                "4a: surviving 2-hop 3-sym UL CTRL must deliver RACH, HARQ, and SR");
            for (const auto& rec : obs.nonSrsRecords)
            {
                NS_TEST_EXPECT_MSG_EQ(rec.time,
                                      signalEnd,
                                      "4a: 2-hop deferred UL CTRL must complete at exact original "
                                      "signalEnd in slot N");
            }
            NS_TEST_ASSERT_MSG_EQ(
                obs.channelOccRecords.size(),
                3u,
                "4a: expected ChannelOccupied for hop-2 UL DATA, clamped 2-hop UL CTRL, and "
                "slot-(N+1) UL DATA");
            if (obs.channelOccRecords.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[1].time,
                                      expectedHop2Wake,
                                      "4a: 2-hop deferred UL CTRL wakeup timestamp mismatch");
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[1].duration,
                                      expectedRemaining,
                                      "4a: 2-hop deferred UL CTRL must clamp duration to remaining "
                                      "signalEnd - now");
            }
            NS_TEST_EXPECT_MSG_EQ(
                rig.decodedByRnti[2],
                1u,
                "4a: slot-(N+1) UL DATA must decode cleanly (not dropped by ghost RX_UL_CTRL)");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true),
                                  2u,
                                  "4a: both hop-2 and slot-(N+1) UL DATA must emit UL HARQ ACK");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(false), 0u, "4a: zero UL HARQ NACKs expected");
        }

        // 4b: Expiring 2-hop 2-sym UL CTRL (exact boundary wakeTime == signalEnd on hop 2).
        {
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), true);
            AttachObserver(rig, obs);

            const Time t0 = tSlotNext - NanoSeconds(2 * SYM_NS_MU1);
            const Time twoSymDur = NanoSeconds(2 * SYM_NS_MU1 - 1);

            auto hop2DataParams =
                rig.MakeUlDataParams(1, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur);
            bool hop2Scheduled = false;
            obs.onSrsRx = [&rig, &dataRbs, hop2DataParams, &hop2Scheduled]() {
                if (!hop2Scheduled)
                {
                    hop2Scheduled = true;
                    Simulator::ScheduleNow([&rig, &dataRbs, hop2DataParams]() {
                        rig.ArmUlExpectedTb(1, dataRbs, 0, 13, 1, 2);
                        rig.gnbRxPhy->StartRx(hop2DataParams);
                    });
                }
            };

            rig.gnbRxPhy->AddExpectedSrsRnti(10);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(t0,
                           MakeUlCtrlBundleParams(rig,
                                                  10,
                                                  ctrlRbs,
                                                  GnbUlTaDeferralRig::HIGH_SNR_PSD,
                                                  twoSymDur));

            rig.ScheduleArmUlExpectedTb(tSlotNext, 2, dataRbs, 1, 0, 12, 3);
            rig.ScheduleRx(
                tSlotNext,
                rig.MakeUlDataParams(2, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, nextDataDur));

            Simulator::Stop(MilliSeconds(5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(obs.srsCount, 1u, "4b: hop-1 SRS must complete");
            NS_TEST_EXPECT_MSG_EQ(rig.decodedByRnti[1], 1u, "4b: hop-2 UL DATA must decode");
            NS_TEST_EXPECT_MSG_EQ(
                obs.nonSrsRecords.size(),
                0u,
                "4b: 2-sym UL CTRL reaching wakeTime == signalEnd on hop 2 must be dropped");
            NS_TEST_ASSERT_MSG_EQ(obs.channelOccRecords.size(),
                                  2u,
                                  "4b: only hop-2 UL DATA and slot-(N+1) UL DATA may occupy "
                                  "channel (zero ghost RX_UL_CTRL)");
            if (obs.channelOccRecords.size() >= 2)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[1].time,
                                      tSlotNext,
                                      "4b: second ChannelOccupied must be slot-(N+1) UL DATA at "
                                      "tSlotNext");
                NS_TEST_EXPECT_MSG_EQ(obs.channelOccRecords[1].duration,
                                      nextDataDur,
                                      "4b: second ChannelOccupied must equal full nextDataDur");
            }
            NS_TEST_EXPECT_MSG_EQ(
                rig.decodedByRnti[2],
                1u,
                "4b: slot-(N+1) UL DATA must decode cleanly (not dropped by ghost RX_UL_CTRL)");
            NS_TEST_EXPECT_MSG_EQ(rig.CountUlHarq(true),
                                  2u,
                                  "4b: both hop-2 and slot-(N+1) UL DATA must emit UL HARQ ACK");
        }
    }

    /**
     * Sub-test 5: Verify StartRxUlCtrl registers deferred events via TrackDeferredRxEvent() so
     * NrSpectrumPhy::DoDispose() cancels them cleanly before wakeup for both RX_UL_SRS (5a)
     * and RX_DATA (5b) deferrals, preventing null-pointer dereference on m_phy->GetCellId().
     */
    void RunDisposeCancelsTrackedDeferredUlCtrlEventsCheck()
    {
        const auto allRbs = GnbUlTaDeferralRig::AllRbs();
        const std::vector<int> dataRbs{0, 1, 2, 3, 4, 5, 6, 7};
        const std::vector<int> ctrlRbs{8, 9};
        const Time t0 = MilliSeconds(1);
        const Time oneSymDur = NanoSeconds(SYM_NS_MU1 - 1);
        const Time twoSymDur = NanoSeconds(2 * SYM_NS_MU1 - 1);
        const Time tDispose = t0 + MicroSeconds(10);

        // 5a: Dispose while a valid non-expired deferred UL CTRL is pending behind RX_UL_SRS.
        {
            ScopedPostDisposeSimGuard simGuard;
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), true);
            AttachObserver(rig, obs);

            rig.gnbRxPhy->AddExpectedSrsRnti(1);
            rig.ScheduleRx(t0,
                           rig.MakeUlSrsParams(allRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlBundleParams(rig, 1, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSymDur));

            const EventId stopEv = Simulator::Stop(MilliSeconds(5));
            Simulator::Schedule(tDispose, [&rig, &simGuard, tDispose, stopEv]() {
                rig.gnbRxPhy->Dispose();
                simGuard.simImpl->ArmPostDisposeGuard(tDispose, stopEv.GetUid());
            });

            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                simGuard.simImpl->m_uncancelledPostDisposeEvents,
                0u,
                "5a (RX_UL_SRS->UL CTRL): DoDispose() must cancel tracked deferred StartRxUlCtrl "
                "event so zero uncancelled events survive past disposal");
            NS_TEST_EXPECT_MSG_EQ(
                obs.nonSrsRecords.size(),
                0u,
                "5a (RX_UL_SRS->UL CTRL): disposed NrSpectrumPhy must deliver zero UL CTRL");
        }

        // 5b: Dispose while a valid non-expired deferred UL CTRL is pending behind RX_DATA.
        {
            ScopedPostDisposeSimGuard simGuard;
            CtrlObserver obs;
            GnbUlTaDeferralRig rig(1, MicroSeconds(50), true);
            AttachObserver(rig, obs);

            rig.ScheduleArmUlExpectedTb(t0, 1, dataRbs, 0, 12, 1, 2);
            rig.ScheduleRx(
                t0,
                rig.MakeUlDataParams(1, dataRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, oneSymDur));
            rig.ScheduleRx(
                t0,
                MakeUlCtrlBundleParams(rig, 1, ctrlRbs, GnbUlTaDeferralRig::HIGH_SNR_PSD, twoSymDur));

            const EventId stopEv = Simulator::Stop(MilliSeconds(5));
            Simulator::Schedule(tDispose, [&rig, &simGuard, tDispose, stopEv]() {
                rig.gnbRxPhy->Dispose();
                simGuard.simImpl->ArmPostDisposeGuard(tDispose, stopEv.GetUid());
            });

            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                simGuard.simImpl->m_uncancelledPostDisposeEvents,
                0u,
                "5b (RX_DATA->UL CTRL): DoDispose() must cancel tracked deferred StartRxUlCtrl "
                "event so zero uncancelled events survive past disposal");
            NS_TEST_EXPECT_MSG_EQ(
                obs.nonSrsRecords.size(),
                0u,
                "5b (RX_DATA->UL CTRL): disposed NrSpectrumPhy must deliver zero UL CTRL");
        }
    }

    void DoRun() override
    {
        RunExpiredUlCtrlBehindSrsCheck();
        RunExpiredUlCtrlBehindDataCheck();
        RunPartialDeferredUlCtrlClampedToSignalEndCheck();
        RunChainedTwoHopUlCtrlDeferralCheck();
        RunDisposeCancelsTrackedDeferredUlCtrlEventsCheck();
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
        AddTestCase(new NrNtnSib19EcefEphemerisTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnSib19EpochTimeAndTaDriftTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnGnbPhyEmptySlotUlCtrlDispatchTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnEarlyStartupRachAttachTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnUePhyNumerologyRestartTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnUePhyNumerologyRestartE2eTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnApproachingLeoSpectrumRxTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnInflightBsrAccountingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnSpectrumPhyTaDeferralSinrTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnSpectrumPhyTaDeferralMultiUeMimoTestCase(), Duration::QUICK);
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
        AddTestCase(new NrNtnUePhyRetardedTpSlotTimingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnApproachingLeoSisoCqiMcsHarqHdFddTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnUePhyLeoSlotTrackingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRecedingLeoEndToEndTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnUePhyBidirectionalSlotResyncTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHoAndGatewaySwitchoverSlotResyncE2eTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnGnbPhyUlCqiTimestampAndBindingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnGnbPhyUlCqiResidualTaE2eTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnInterferenceSetNoisePsdSameRbMimoResetTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnInterferenceSetNoisePsdBwSwitchMimoResetTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnSpectrumPhyStartRxUlCtrlDeferralTestCase(), Duration::QUICK);
    }
};

static NrNtnTimingSyncTestSuite g_nrNtnTimingSyncTestSuite;

} // namespace

} // namespace ns3
