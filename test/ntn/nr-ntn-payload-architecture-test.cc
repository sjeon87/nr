// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-control-messages.h"
#include "ns3/nr-epc-gnb-application.h"
#include "ns3/nr-epc-mme-application.h"
#include "ns3/nr-epc-sgw-application.h"
#include "ns3/nr-epc-x2.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-scheduler-ns3.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-ntn-helper.h"
#include "ns3/nr-ntn-s1ap-socket-proxy.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-ntn-transparent-relay.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/aerospace-common.h"
#include "ns3/aerospace-feeder-link-channel.h"
#include "ns3/aerospace-isl-topology.h"
#include "ns3/aerospace-propagation-loss-model.h"
#include "ns3/aerospace-sgp4-mobility-model.h"
#include "ns3/aerospace-two-hop-propagation-delay-model.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/test.h"

#include <cmath>
#include <set>
#include <string>
#include <utility>
#include <vector>

using namespace ns3;

namespace
{

// -----------------------------------------------------------------------------
// Case 1: Transparent (Bent-Pipe) 2-Hop Payload + Feeder Rain + Gateway Switchover
// -----------------------------------------------------------------------------
class NrNtnTransparentPayloadTestCase : public TestCase
{
  public:
    NrNtnTransparentPayloadTestCase()
        : TestCase("Transparent bent-pipe 2-hop delay, feeder SNR cascade, and gateway switchover")
    {
    }

  private:
    void DoRun() override
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        // Orbiting LEO satellite at 600 km + UE at nadir + GW1 (near) + GW2 (far, ~1100 km)
        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<AerospaceSgp4MobilityModel> satMob = CreateObject<AerospaceSgp4MobilityModel>();
        satMob->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
        satNodes.Get(0)->AggregateObject(satMob);

        Vector satGeo = satMob->GetGeographicPosition();
        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<GeocentricConstantPositionMobilityModel> gw1Mob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        gw1Mob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));

        Ptr<GeocentricConstantPositionMobilityModel> gw2Mob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        gw2Mob->SetGeographicPosition(Vector(satGeo.x, satGeo.y + 8.0, 0.0));

        // 2-hop bent-pipe propagation delay model
        Ptr<AerospaceTwoHopPropagationDelayModel> twoHopDelay =
            CreateObject<AerospaceTwoHopPropagationDelayModel>();
        twoHopDelay->SetTransponderProcessingDelay(MicroSeconds(20));
        twoHopDelay->SetGatewayForSatellite(satMob, gw1Mob);

        const Time maxOneWay2Hop = twoHopDelay->GetDelay(satMob, ueMob);
        const Time maxRtt = maxOneWay2Hop * 2;
        const uint32_t kOffset =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxRtt * 2, MilliSeconds(1), 6);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.0e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.9e9, 10e6, 1));

        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        chHelper->SetPropagationDelayModel(twoHopDelay);
        chHelper->AssignChannelsToBands({bandDl, bandUl});
        auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset", TimeValue(Seconds(1)));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffset + 32));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));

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

        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        gnbDev->GetPhy(0)->SetAttribute("Numerology", UintegerValue(0));
        gnbDev->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDev->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
        gnbDev->GetPhy(0)->SetTxPower(46.0);
        gnbDev->GetPhy(1)->SetAttribute("Numerology", UintegerValue(0));
        gnbDev->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbDev->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
        ueDev->GetPhy(0)->SetTxPower(45.0);
        ueDev->GetPhy(1)->SetTxPower(45.0);

        // Configure Feeder Link Controller (30 GHz Ka-band + light rain) & Transparent Relay
        Ptr<AerospaceFeederLinkController> feederCtrl = CreateObject<AerospaceFeederLinkController>();
        feederCtrl->SetAttribute("CarrierFrequencyHz", DoubleValue(30.0e9));
        feederCtrl->SetAttribute("GatewayEirpDbw", DoubleValue(72.0));
        Ptr<AerospaceImpairmentPropagationLossModel> feederRain =
            CreateObject<AerospaceImpairmentPropagationLossModel>();
        feederRain->SetAttribute("Frequency", DoubleValue(30.0e9));
        feederRain->SetAttribute("RainRateMmHr", DoubleValue(10.0));
        feederCtrl->SetImpairmentModel(feederRain);

        Ptr<NrNtnTransparentRelay> relay = CreateObject<NrNtnTransparentRelay>();
        relay->Configure(gnbDev, satMob, gw1Mob, twoHopDelay, feederCtrl);
        relay->AttachUeDevice(ueDev);
        relay->Start(MilliSeconds(40));

        // UE NTN Timing Advance driven by 2-hop delay + SIB19 common TA
        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(ueMob);
        ueTa->SetSatelliteMobility(satMob);
        ueTa->SetPropagationDelayModel(twoHopDelay);
        ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);
        ueDev->GetPhy(1)->SetNtnTimingAdvance(ueTa);

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        auto ueIp = epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        // Record Feeder-Link Switchover at t = 0.50 s
        const Time commonTaBefore = relay->GetCurrentCommonTa();
        Time commonTaAfter = Seconds(0);
        Simulator::Schedule(MilliSeconds(500), [relay, gw2Mob, &commonTaAfter]() {
            relay->SwitchGateway(gw2Mob);
            commonTaAfter = relay->GetCurrentCommonTa();
        });

        // Continuous DL UDP traffic across gateway switchover
        uint16_t port = 9000;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.1));
        sinkApps.Stop(Seconds(0.95));

        UdpClientHelper client(ueIp.GetAddress(0), port);
        client.SetAttribute("MaxPackets", UintegerValue(100));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        client.SetAttribute("PacketSize", UintegerValue(400));
        auto clientApps = client.Install(remoteHost);
        clientApps.Start(Seconds(0.25));
        clientApps.Stop(Seconds(0.85));

        Simulator::Stop(Seconds(0.95));
        Simulator::Run();

        const uint64_t rxBytes = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(rxBytes, 10000, "Transparent 2-hop link must deliver >10 kB");
        NS_TEST_ASSERT_MSG_EQ(relay->GetGatewaySwitchCount(), 1, "Gateway switch count must be 1");
        NS_TEST_ASSERT_MSG_GT(commonTaAfter,
                              commonTaBefore + MilliSeconds(2),
                              "Switching to farther GW2 must increase SIB19 common TA");
        NS_TEST_ASSERT_MSG_GT(ueDev->GetPhy(0)->GetSib19RxCount(),
                              1,
                              "UE must receive periodic SIB19 updates including post-switchover");
        NS_TEST_ASSERT_MSG_GT(ueTa->GetTaCommonInfo().taCommonSec,
                              commonTaBefore.GetSeconds() + 0.001,
                              "UE TA common info must update to new GW2 feeder RTT via SIB19");
        Simulator::Destroy();
    }
};

// -----------------------------------------------------------------------------
// Case 2: Regenerative Full gNB (Delayed S1-AP Proxy, GW Handover, Walker ISL)
// -----------------------------------------------------------------------------
class NrNtnRegenerativeAndIslTestCase : public TestCase
{
  public:
    NrNtnRegenerativeAndIslTestCase()
        : TestCase("Regenerative delayed S1-AP proxy, Gateway S1-U handover, and Walker ISL mesh")
    {
    }

  private:
    void DoRun() override
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        // --- A. 3-plane x 4-sat Walker-Delta ISL mesh with polar shutdown & shortest path ---
        NodeContainer satNodes;
        satNodes.Create(12);
        for (uint32_t p = 0; p < 3; ++p)
        {
            for (uint32_t s = 0; s < 4; ++s)
            {
                Ptr<AerospaceSgp4MobilityModel> mob = CreateObject<AerospaceSgp4MobilityModel>();
                // Plane spacing 30 deg RAAN, in-plane spacing 30 deg anomaly (near equator -> active)
                mob->SetCircularOrbit(600.0, 80.0, p * 25.0, s * 25.0);
                satNodes.Get(p * 4 + s)->AggregateObject(mob);
            }
        }
        Ptr<AerospaceIslTopology> isl = CreateObject<AerospaceIslTopology>();
        isl->SetAttribute("MaxInterPlaneLatitudeDeg", DoubleValue(65.0));
        isl->SetAttribute("MaxIslRangeM", DoubleValue(6000000.0));
        isl->SetSatellites(satNodes);
        isl->BuildWalkerMesh(3, 4, false);

        auto path = isl->ComputeShortestPath(0, 11); // Plane 0 Sat 0 -> Plane 2 Sat 3
        NS_TEST_ASSERT_MSG_EQ(path.reachable, true, "Walker ISL path across 3 planes must exist");
        NS_TEST_ASSERT_MSG_GT(path.hops.size(), 2, "Path from sat 0 to sat 11 must be multi-hop");
        NS_TEST_ASSERT_MSG_GT(path.totalDelay,
                              MilliSeconds(5),
                              "Multi-hop ISL delay must reflect physical inter-satellite range");

        // Force one satellite into high polar latitude (>75 deg) and verify inter-plane shutdown
        DynamicCast<AerospaceSgp4MobilityModel>(satNodes.Get(0)->GetObject<MobilityModel>())
            ->SetCircularOrbit(600.0, 85.0, 0.0, 88.0); // near North Pole
        isl->UpdateTopology();
        bool foundShutdownInterPlane = false;
        for (const auto& link : isl->GetLinks())
        {
            if (link.isInterPlane && (link.satA == 0 || link.satB == 0) && !link.isActive)
            {
                foundShutdownInterPlane = true;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(foundShutdownInterPlane,
                              true,
                              "Inter-plane ISL must shut down above polar latitude threshold");

        // --- B. Regenerative Full gNB with NrNtnS1apDelayProxy & Gateway S1-U Handover ---
        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(4)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        CcBwpCreator ccBwpCreator;
        OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.0e9, 10e6, 1));
        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->AssignChannelsToBands({band});
        auto allBwps = CcBwpCreator::GetAllBwps({band});

        NodeContainer regSat;
        regSat.Create(1);
        Ptr<GeocentricConstantPositionMobilityModel> regSatMob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        regSatMob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        regSat.Get(0)->AggregateObject(regSatMob);

        NodeContainer regUe;
        regUe.Create(1);
        Ptr<GeocentricConstantPositionMobilityModel> regUeMob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        regUeMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        regUe.Get(0)->AggregateObject(regUeMob);

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        auto gnbDevs = nrHelper->InstallGnbDevice(regSat, allBwps);
        auto ueDevs = nrHelper->InstallUeDevice(regUe, allBwps);

        // Locate NrEpcGnbApplication & NrEpcMmeApplication and install S1-AP delay proxy
        Ptr<NrEpcGnbApplication> gnbApp;
        for (uint32_t i = 0; i < regSat.Get(0)->GetNApplications(); ++i)
        {
            gnbApp = DynamicCast<NrEpcGnbApplication>(regSat.Get(0)->GetApplication(i));
            if (gnbApp)
            {
                break;
            }
        }
        NS_TEST_ASSERT_MSG_NE(gnbApp, nullptr, "gNB node must have NrEpcGnbApplication");

        Ptr<NrEpcMmeApplication> mmeApp;
        Ptr<NrEpcSgwApplication> sgwApp;
        Ptr<Node> sgwNode = epcHelper->GetSgwNode();
        for (uint32_t i = 0; i < sgwNode->GetNApplications(); ++i)
        {
            if (!sgwApp)
            {
                sgwApp = DynamicCast<NrEpcSgwApplication>(sgwNode->GetApplication(i));
            }
        }
        for (auto it = NodeList::Begin(); it != NodeList::End() && !mmeApp; ++it)
        {
            for (uint32_t a = 0; a < (*it)->GetNApplications(); ++a)
            {
                mmeApp = DynamicCast<NrEpcMmeApplication>((*it)->GetApplication(a));
                if (mmeApp)
                {
                    break;
                }
            }
        }
        NS_TEST_ASSERT_MSG_NE(mmeApp, nullptr, "EPC must have NrEpcMmeApplication");
        NS_TEST_ASSERT_MSG_NE(sgwApp, nullptr, "EPC must have NrEpcSgwApplication");

        const uint16_t cellId = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0))->GetCellId();
        Ptr<NrNtnS1apDelayProxy> s1apProxy = CreateObject<NrNtnS1apDelayProxy>();
        s1apProxy->SetFixedOneWayDelay(MilliSeconds(15));
        s1apProxy->Install(cellId, gnbApp, mmeApp, NrNtnS1apDelayProxy::DelayProviderCallback());

        // Verify dynamic Gateway S1-U Handover endpoint update API on gNB & SGW
        const Ipv4Address origGnbIp = gnbApp->GetGnbS1uAddress();
        const Ipv4Address origSgwIp = gnbApp->GetSgwS1uAddress();
        const Ipv4Address newGwGnbIp("10.99.0.2");
        gnbApp->UpdateS1uEndpoint(nullptr, newGwGnbIp, origSgwIp);
        sgwApp->UpdateGnbS1uAddress(cellId, newGwGnbIp, origSgwIp);
        NS_TEST_ASSERT_MSG_EQ(gnbApp->GetGnbS1uAddress(),
                              newGwGnbIp,
                              "gNB S1-U address must update on Gateway Handover");
        NS_TEST_ASSERT_MSG_EQ(sgwApp->GetGnbS1uAddress(cellId),
                              newGwGnbIp,
                              "SGW gNB S1-U address must update on Gateway Handover");
        // Restore original routable address so attach traffic flows cleanly over P2P S1-U
        gnbApp->UpdateS1uEndpoint(nullptr, origGnbIp, origSgwIp);
        sgwApp->UpdateGnbS1uAddress(cellId, origGnbIp, origSgwIp);

        // Verify X2 dynamic add/update/remove API on NrEpcX2 over a dedicated ISL P2P interface
        Ptr<Node> islPeer = CreateObject<Node>();
        InternetStackHelper islInternet;
        islInternet.Install(islPeer);
        PointToPointHelper islP2p;
        islP2p.SetDeviceAttribute("DataRate", StringValue("10Gbps"));
        islP2p.SetChannelAttribute("Delay", TimeValue(MilliSeconds(5)));
        auto islDevs = islP2p.Install(regSat.Get(0), islPeer);
        Ipv4AddressHelper islIpHelper;
        islIpHelper.SetBase("10.88.0.0", "255.255.255.0");
        auto islIfaces = islIpHelper.Assign(islDevs);

        Ptr<NrEpcX2> x2 = regSat.Get(0)->GetObject<NrEpcX2>();
        if (!x2)
        {
            x2 = CreateObject<NrEpcX2>();
            regSat.Get(0)->AggregateObject(x2);
        }
        x2->AddX2Interface(cellId, islIfaces.GetAddress(0), 99, islIfaces.GetAddress(1));
        NS_TEST_ASSERT_MSG_EQ(x2->HasX2Interface(99), true, "X2 interface 99 must be active");
        x2->UpdateX2RemoteAddress(99, Ipv4Address("10.88.0.55"));
        x2->RemoveX2Interface(99);
        NS_TEST_ASSERT_MSG_EQ(x2->HasX2Interface(99), false, "Removed ISL X2 interface must be gone");

        InternetStackHelper internet;
        internet.Install(regUe);
        epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        Simulator::Stop(Seconds(0.5));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT(s1apProxy->GetUplinkS1apCount(),
                              0,
                              "S1-AP delay proxy must intercept uplink InitialUeMessage");
        NS_TEST_ASSERT_MSG_GT(s1apProxy->GetDownlinkS1apCount(),
                              0,
                              "S1-AP delay proxy must intercept downlink InitialContextSetup");
        NS_TEST_ASSERT_MSG_EQ(s1apProxy->GetLastObservedDelay(),
                              MilliSeconds(15),
                              "Observed S1-AP delay must equal configured feeder delay");

        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify NrNtnHelper wires shared HD-FDD reservation maps for HANDHELD_SBAND_HDFDD
 *        and enforces TA-shifted UE-time non-overlap on live transparent 2-hop traffic.
 */
class NrNtnHelperHdFddWiringTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnHelperHdFddWiringTestCase()
        : TestCase("NrNtnHelper HANDHELD_SBAND_HDFDD reservation map wiring and live HD-FDD")
    {
    }

  private:
    /**
     * RAII guard destroying simulator state before local trace targets unwind.
     */
    struct SimDestroyGuard
    {
        /**
         * Destroy simulator state on scope exit.
         */
        ~SimDestroyGuard()
        {
            Simulator::Destroy();
        }
    };

    /**
     * Recorded UE-side RF activity interval in wall-clock simulation time.
     */
    struct UeInterval
    {
        Time start; ///< Interval start at UE antenna
        Time end;   ///< Interval end at UE antenna
    };

    /**
     * Recorded gNB scheduling event paired with instantaneous UE TA.
     */
    struct GnbSlotRecord
    {
        uint64_t absSlot{0}; ///< Normalized gNB slot index
        uint16_t rnti{0};    ///< Scheduled RNTI
        Time ta;             ///< UE total TA at scheduling time
    };

    /**
     * Verify HANDHELD_SBAND_HDFDD preset wires shared reservation map and enforces live HD-FDD
     * over a 2-hop transparent 600 km LEO link (~8 ms RTT).
     */
    void RunHandheldHdFddPresetAndLiveTraffic()
    {
        const Time auditStart = Seconds(0.20);
        std::vector<GnbSlotRecord> dlGnbSlots;
        std::vector<GnbSlotRecord> ulGnbSlots;
        std::vector<UeInterval> rxIntervals;
        std::vector<UeInterval> txIntervals;
        uint32_t dlDataCount = 0;
        uint32_t ulDataCount = 0;
        uint32_t dlCtrlCount = 0;
        uint32_t ulHarqCount = 0;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_HDFDD);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(10.0);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes);
        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrMacSchedulerNs3> dlSched = DynamicCast<NrMacSchedulerNs3>(gnb->GetScheduler(0));
        Ptr<NrMacSchedulerNs3> ulSched = DynamicCast<NrMacSchedulerNs3>(gnb->GetScheduler(1));
        NS_TEST_ASSERT_MSG_NE(dlSched, nullptr, "gNB BWP 0 scheduler must exist");
        NS_TEST_ASSERT_MSG_NE(ulSched, nullptr, "gNB BWP 1 scheduler must exist");

        BooleanValue dlAllHd(false);
        BooleanValue ulAllHd(false);
        dlSched->GetAttribute("AllUesHalfDuplexFdd", dlAllHd);
        ulSched->GetAttribute("AllUesHalfDuplexFdd", ulAllHd);
        NS_TEST_ASSERT_MSG_EQ(dlAllHd.Get(),
                              true,
                              "HANDHELD_SBAND_HDFDD must enable AllUesHalfDuplexFdd on DL BWP");
        NS_TEST_ASSERT_MSG_EQ(ulAllHd.Get(),
                              true,
                              "HANDHELD_SBAND_HDFDD must enable AllUesHalfDuplexFdd on UL BWP");

        auto dlMap = dlSched->GetHdFddSlotReservationMap();
        auto ulMap = ulSched->GetHdFddSlotReservationMap();
        NS_TEST_ASSERT_MSG_NE(dlMap,
                              nullptr,
                              "NrNtnHelper HANDHELD_SBAND_HDFDD must call "
                              "SetHdFddSlotReservationMap() on DL scheduler");
        NS_TEST_ASSERT_MSG_NE(ulMap,
                              nullptr,
                              "NrNtnHelper HANDHELD_SBAND_HDFDD must call "
                              "SetHdFddSlotReservationMap() on UL scheduler");
        NS_TEST_ASSERT_MSG_EQ(dlMap,
                              ulMap,
                              "NrNtnHelper HANDHELD_SBAND_HDFDD must share the same "
                              "HdFddSlotReservationMap across paired DL and UL schedulers");

        const uint8_t mu = gnb->GetPhy(0)->GetNumerology();
        const Time symPeriod = ue->GetPhy(0)->GetSymbolPeriod();
        const Time dlCtrlDur = symPeriod * dlSched->GetDlCtrlSyms() - NanoSeconds(1);
        const Time ulCtrlDur = symPeriod * ulSched->GetUlCtrlSyms() - NanoSeconds(1);
        Ptr<NrNtnTimingAdvance> ueTa = res.ueTimingAdvances.at(0);

        gnb->GetMac(0)->TraceConnectWithoutContext(
            "DlScheduling",
            MakeBoundCallback(
                +[](std::vector<GnbSlotRecord>* out,
                    Ptr<NrNtnTimingAdvance> ta,
                    Time startT,
                    uint8_t numerology,
                    NrSchedulingCallbackInfo info) {
                    if (Simulator::Now() < startT)
                    {
                        return;
                    }
                    SfnSf sfn(info.m_frameNum, info.m_subframeNum, info.m_slotNum, numerology);
                    out->push_back(
                        {sfn.Normalize(), info.m_rnti, ta->GetTotalTa(Simulator::Now())});
                },
                &dlGnbSlots,
                ueTa,
                auditStart,
                mu));

        gnb->GetMac(1)->TraceConnectWithoutContext(
            "UlScheduling",
            MakeBoundCallback(
                +[](std::vector<GnbSlotRecord>* out,
                    Ptr<NrNtnTimingAdvance> ta,
                    Time startT,
                    uint8_t numerology,
                    NrSchedulingCallbackInfo info) {
                    if (Simulator::Now() < startT)
                    {
                        return;
                    }
                    SfnSf sfn(info.m_frameNum, info.m_subframeNum, info.m_slotNum, numerology);
                    out->push_back(
                        {sfn.Normalize(), info.m_rnti, ta->GetTotalTa(Simulator::Now())});
                },
                &ulGnbSlots,
                ueTa,
                auditStart,
                mu));

        ue->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxDataTrace",
            MakeBoundCallback(
                +[](std::vector<UeInterval>* out,
                    uint32_t* cnt,
                    Time startT,
                    const SfnSf&,
                    Ptr<const SpectrumValue>,
                    const Time& duration,
                    uint16_t,
                    uint16_t) {
                    const Time now = Simulator::Now();
                    if (now < startT)
                    {
                        return;
                    }
                    out->push_back({now, now + duration});
                    ++(*cnt);
                },
                &rxIntervals,
                &dlDataCount,
                auditStart));

        ue->GetPhy(1)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "TxDataTrace",
            MakeBoundCallback(
                +[](std::vector<UeInterval>* out, uint32_t* cnt, Time startT, Time duration) {
                    const Time now = Simulator::Now();
                    if (now < startT)
                    {
                        return;
                    }
                    out->push_back({now, now + duration});
                    ++(*cnt);
                },
                &txIntervals,
                &ulDataCount,
                auditStart));

        ue->GetPhy(0)->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](std::vector<UeInterval>* out,
                    uint32_t* cnt,
                    Time startT,
                    Time ctrlDur,
                    SfnSf,
                    uint16_t,
                    uint16_t rnti,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    const Time now = Simulator::Now();
                    if (now < startT || !msg)
                    {
                        return;
                    }
                    bool addressed = false;
                    if (msg->GetMessageType() == NrControlMessage::DL_DCI)
                    {
                        auto d = ConstCast<NrDlDciMessage>(DynamicCast<const NrDlDciMessage>(msg));
                        addressed = d && d->GetDciInfoElement() && rnti > 0 &&
                                    d->GetDciInfoElement()->m_rnti == rnti;
                    }
                    else if (msg->GetMessageType() == NrControlMessage::UL_DCI)
                    {
                        auto d = ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
                        addressed = d && d->GetDciInfoElement() && rnti > 0 &&
                                    d->GetDciInfoElement()->m_rnti == rnti;
                    }
                    else if (msg->GetMessageType() == NrControlMessage::RAR)
                    {
                        addressed = true;
                    }
                    if (addressed)
                    {
                        const Time st = (now > ctrlDur) ? (now - ctrlDur) : Time(0);
                        out->push_back({st, now});
                        ++(*cnt);
                    }
                },
                &rxIntervals,
                &dlCtrlCount,
                auditStart,
                dlCtrlDur));

        ue->GetPhy(1)->TraceConnectWithoutContext(
            "UePhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](std::vector<UeInterval>* out,
                    uint32_t* cnt,
                    Time startT,
                    Time ctrlDur,
                    SfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    const Time now = Simulator::Now();
                    if (now < startT || !msg)
                    {
                        return;
                    }
                    if (msg->GetMessageType() == NrControlMessage::DL_HARQ)
                    {
                        out->push_back({now, now + ctrlDur});
                        ++(*cnt);
                    }
                },
                &txIntervals,
                &ulHarqCount,
                auditStart,
                ulCtrlDur));

        const uint16_t dlPort = 9300;
        const uint16_t ulPort = 9301;
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSink.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSink.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.1));
        dlSinkApps.Stop(Seconds(0.85));
        ulSinkApps.Start(Seconds(0.1));
        ulSinkApps.Stop(Seconds(0.85));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(300));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        dlClient.SetAttribute("PacketSize", UintegerValue(300));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.25));
        dlClientApps.Stop(Seconds(0.75));

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(300));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        ulClient.SetAttribute("PacketSize", UintegerValue(300));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.25));
        ulClientApps.Stop(Seconds(0.75));

        Simulator::Stop(Seconds(0.85));
        Simulator::Run();

        const uint64_t dlRx = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(dlRx, 0, "NrNtnHelper HANDHELD_SBAND_HDFDD must deliver DL traffic");
        NS_TEST_ASSERT_MSG_GT(ulRx, 0, "NrNtnHelper HANDHELD_SBAND_HDFDD must deliver UL traffic");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(dlDataCount,
                                    10u,
                                    "Live HANDHELD_SBAND_HDFDD run must schedule >= 10 DL slots");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(ulDataCount,
                                    10u,
                                    "Live HANDHELD_SBAND_HDFDD run must schedule >= 10 UL slots");
        NS_TEST_ASSERT_MSG_GT(dlCtrlCount, 0u, "UE must receive scheduled DL CTRL");
        NS_TEST_ASSERT_MSG_GT(ulHarqCount, 0u, "UE must transmit UL CTRL HARQ-ACK");

        // Verify zero TA-shifted gNB slot collisions (transparent 600 km 2-hop RTT ~8 ms).
        std::set<std::pair<uint64_t, uint16_t>> ulSet;
        for (const auto& u : ulGnbSlots)
        {
            ulSet.emplace(u.absSlot, u.rnti);
        }
        const double slotSec = gnb->GetPhy(0)->GetSlotPeriod().GetSeconds();
        uint32_t taShiftedConflicts = 0;
        for (const auto& d : dlGnbSlots)
        {
            const double taSlotsExact = d.ta.GetSeconds() / slotSec;
            const auto taFloor = static_cast<uint64_t>(std::floor(taSlotsExact));
            const auto taCeil = static_cast<uint64_t>(std::ceil(taSlotsExact));
            const double frac = taSlotsExact - static_cast<double>(taFloor);
            if (frac < 0.85 && ulSet.contains({d.absSlot + taFloor, d.rnti}))
            {
                ++taShiftedConflicts;
            }
            if (frac > 0.15 && taCeil > taFloor && ulSet.contains({d.absSlot + taCeil, d.rnti}))
            {
                ++taShiftedConflicts;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(taShiftedConflicts,
                              0u,
                              "NrNtnHelper HANDHELD_SBAND_HDFDD must prevent TA-shifted "
                              "DL/UL slot collisions on 2-hop transparent RTT");

        // Verify zero UE wall-clock overlap and >= 10 us switching guard across DATA and CTRL.
        uint32_t overlapCount = 0;
        uint32_t guardViolations = 0;
        Time minGap = Time::Max();
        for (const auto& rx : rxIntervals)
        {
            for (const auto& tx : txIntervals)
            {
                if (rx.start < tx.end && tx.start < rx.end)
                {
                    ++overlapCount;
                }
                else
                {
                    const Time gap =
                        (rx.end <= tx.start) ? (tx.start - rx.end) : (rx.start - tx.end);
                    if (gap < minGap)
                    {
                        minGap = gap;
                    }
                    if (gap < MicroSeconds(10))
                    {
                        ++guardViolations;
                    }
                }
            }
        }
        NS_TEST_ASSERT_MSG_EQ(overlapCount,
                              0u,
                              "NrNtnHelper HANDHELD_SBAND_HDFDD must have zero UE wall-clock "
                              "RX/TX overlap");
        NS_TEST_ASSERT_MSG_EQ(guardViolations,
                              0u,
                              "NrNtnHelper HANDHELD_SBAND_HDFDD must enforce >= 10 us switching "
                              "guard (min gap="
                                  << minGap.As(Time::US) << ")");
    }

    /**
     * Verify SetHalfDuplexFdd(true) override wires isolated per-gNB maps across multi-sat cells,
     * while full-duplex HANDHELD_SBAND_FDD leaves reservation maps unset.
     */
    void RunOverrideMultiSatAndFullDuplexNegative()
    {
        // 1. SetHalfDuplexFdd(true) override on 2 satellites must wire isolated per-gNB maps.
        {
            SimDestroyGuard simGuard;
            Config::Reset();
            NodeContainer sats;
            sats.Create(2);
            NodeContainer ues;
            ues.Create(1);

            Ptr<NrNtnHelper> hdHelper = CreateObject<NrNtnHelper>();
            hdHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            hdHelper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
            hdHelper->SetHalfDuplexFdd(true);
            hdHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);

            NrNtnScenarioResult res = hdHelper->InstallScenario(sats, ues, NodeContainer(), false);
            Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
            auto map0Dl = DynamicCast<NrMacSchedulerNs3>(gnb0->GetScheduler(0))
                              ->GetHdFddSlotReservationMap();
            auto map0Ul = DynamicCast<NrMacSchedulerNs3>(gnb0->GetScheduler(1))
                              ->GetHdFddSlotReservationMap();
            auto map1Dl = DynamicCast<NrMacSchedulerNs3>(gnb1->GetScheduler(0))
                              ->GetHdFddSlotReservationMap();
            auto map1Ul = DynamicCast<NrMacSchedulerNs3>(gnb1->GetScheduler(1))
                              ->GetHdFddSlotReservationMap();

            NS_TEST_ASSERT_MSG_NE(map0Dl,
                                  nullptr,
                                  "SetHalfDuplexFdd(true) must wire reservation map on sat 0");
            NS_TEST_ASSERT_MSG_EQ(map0Dl,
                                  map0Ul,
                                  "Sat 0 DL and UL schedulers must share one reservation map");
            NS_TEST_ASSERT_MSG_NE(map1Dl,
                                  nullptr,
                                  "SetHalfDuplexFdd(true) must wire reservation map on sat 1");
            NS_TEST_ASSERT_MSG_EQ(map1Dl,
                                  map1Ul,
                                  "Sat 1 DL and UL schedulers must share one reservation map");
            NS_TEST_ASSERT_MSG_NE(map0Dl,
                                  map1Dl,
                                  "Distinct gNB cells must not share one HD-FDD reservation map");
        }

        // 2. Full-duplex HANDHELD_SBAND_FDD must leave HD-FDD reservation maps unset.
        {
            SimDestroyGuard simGuard;
            Config::Reset();
            NodeContainer sats;
            sats.Create(1);
            NodeContainer ues;
            ues.Create(1);

            Ptr<NrNtnHelper> fdHelper = CreateObject<NrNtnHelper>();
            fdHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            fdHelper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
            fdHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);

            NrNtnScenarioResult res = fdHelper->InstallScenario(sats, ues, NodeContainer(), false);
            Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            auto dlSched = DynamicCast<NrMacSchedulerNs3>(gnb->GetScheduler(0));
            auto ulSched = DynamicCast<NrMacSchedulerNs3>(gnb->GetScheduler(1));
            BooleanValue dlAllHd(true);
            dlSched->GetAttribute("AllUesHalfDuplexFdd", dlAllHd);
            NS_TEST_ASSERT_MSG_EQ(dlAllHd.Get(),
                                  false,
                                  "Full-duplex HANDHELD_SBAND_FDD must keep AllUesHalfDuplexFdd "
                                  "false");
            NS_TEST_ASSERT_MSG_EQ(dlSched->GetHdFddSlotReservationMap(),
                                  nullptr,
                                  "Full-duplex HANDHELD_SBAND_FDD must not attach HD-FDD map on "
                                  "DL BWP");
            NS_TEST_ASSERT_MSG_EQ(ulSched->GetHdFddSlotReservationMap(),
                                  nullptr,
                                  "Full-duplex HANDHELD_SBAND_FDD must not attach HD-FDD map on "
                                  "UL BWP");
        }
    }

    void DoRun() override
    {
        RunHandheldHdFddPresetAndLiveTraffic();
        RunOverrideMultiSatAndFullDuplexNegative();
    }
};

class NrNtnPayloadArchitectureTestSuite : public TestSuite
{
  public:
    NrNtnPayloadArchitectureTestSuite()
        : TestSuite("nr-ntn-payload-architecture", Type::SYSTEM)
    {
        AddTestCase(new NrNtnTransparentPayloadTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRegenerativeAndIslTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHelperHdFddWiringTestCase(), Duration::QUICK);
    }
};

static NrNtnPayloadArchitectureTestSuite g_nrNtnPayloadArchitectureTestSuite;

} // namespace
