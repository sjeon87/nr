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
#include "ns3/nr-epc-gnb-application.h"
#include "ns3/nr-epc-mme-application.h"
#include "ns3/nr-epc-sgw-application.h"
#include "ns3/nr-epc-x2.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-ntn-s1ap-socket-proxy.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-ntn-transparent-relay.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/aerospace-common.h"
#include "ns3/aerospace-feeder-link-channel.h"
#include "ns3/aerospace-isl-topology.h"
#include "ns3/aerospace-propagation-loss-model.h"
#include "ns3/aerospace-sgp4-mobility-model.h"
#include "ns3/aerospace-two-hop-propagation-delay-model.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/test.h"

#include <cmath>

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

class NrNtnPayloadArchitectureTestSuite : public TestSuite
{
  public:
    NrNtnPayloadArchitectureTestSuite()
        : TestSuite("nr-ntn-payload-architecture", Type::SYSTEM)
    {
        AddTestCase(new NrNtnTransparentPayloadTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRegenerativeAndIslTestCase(), Duration::QUICK);
    }
};

static NrNtnPayloadArchitectureTestSuite g_nrNtnPayloadArchitectureTestSuite;

} // namespace
