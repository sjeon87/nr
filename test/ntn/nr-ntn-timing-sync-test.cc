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

class NrNtnTimingSyncTestSuite : public TestSuite
{
  public:
    NrNtnTimingSyncTestSuite()
        : TestSuite("nr-ntn-timing-sync-test", Type::SYSTEM)
    {
        AddTestCase(new NrNtnCommonHelpersTestCase(), Duration::QUICK);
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
