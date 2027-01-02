// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/aerospace-common.h"
#include "ns3/aerospace-feeder-link-channel.h"
#include "ns3/aerospace-isl-topology.h"
#include "ns3/aerospace-propagation-loss-model.h"
#include "ns3/aerospace-satellite-attitude.h"
#include "ns3/aerospace-sgp4-mobility-model.h"
#include "ns3/aerospace-two-hop-propagation-delay-model.h"
#include "ns3/aerospace-visibility-filter.h"
#include "ns3/applications-module.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/channel-condition-model.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/nr-amc.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-control-messages.h"
#include "ns3/nr-csi-rs-filter.h"
#include "ns3/nr-eesm-ir-t1.h"
#include "ns3/nr-epc-gnb-application.h"
#include "ns3/nr-epc-gnb-s1-sap.h"
#include "ns3/nr-epc-gtpc-header.h"
#include "ns3/nr-epc-gtpu-header.h"
#include "ns3/nr-epc-mme-application.h"
#include "ns3/nr-epc-s1ap-sap.h"
#include "ns3/nr-epc-sgw-application.h"
#include "ns3/nr-epc-x2.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-scheduler-ns3.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-no-op-component-carrier-manager.h"
#include "ns3/nr-ntn-helper.h"
#include "ns3/nr-ntn-kpi-collector.h"
#include "ns3/nr-ntn-s1ap-socket-proxy.h"
#include "ns3/nr-ntn-rlc-am.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-ntn-transparent-relay.h"
#include "ns3/nr-phy-mac-common.h"
#include "ns3/nr-pdcp.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-qos-flow-tag.h"
#include "ns3/nr-qos-rule.h"
#include "ns3/nr-radio-bearer-info.h"
#include "ns3/nr-rlc-am.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-spectrum-signal-parameters.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/packet-socket-address.h"
#include "ns3/packet-socket-helper.h"
#include "ns3/point-to-point-channel.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/point-to-point-net-device.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simple-net-device-helper.h"
#include "ns3/spectrum-channel.h"
#include "ns3/spectrum-transmit-filter.h"
#include "ns3/test.h"
#include "ns3/three-gpp-propagation-loss-model.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <iostream>
#include <list>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/wait.h>
#include <unistd.h>
#define NR_NTN_S1AP_TEST_HAS_FORK 1
#endif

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
     * while full-duplex HANDHELD_SBAND_FDD keeps AllUesHalfDuplexFdd false and UE PHY full-duplex
     * while still wiring a shared default HdFddSlotMap across gNB BWPs for mixed FD+HD cells.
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

        // 2. Full-duplex HANDHELD_SBAND_FDD must keep AllUesHalfDuplexFdd == false and UE PHY
        // full-duplex while still wiring a shared default HdFddSlotMap across gNB BWPs so
        // per-UE SetUeHalfDuplexFdd(rnti, true) works in mixed FD+HD cells.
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
            Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
            auto dlSched = DynamicCast<NrMacSchedulerNs3>(gnb->GetScheduler(0));
            auto ulSched = DynamicCast<NrMacSchedulerNs3>(gnb->GetScheduler(1));
            BooleanValue dlAllHd(true);
            BooleanValue ulAllHd(true);
            dlSched->GetAttribute("AllUesHalfDuplexFdd", dlAllHd);
            ulSched->GetAttribute("AllUesHalfDuplexFdd", ulAllHd);
            NS_TEST_ASSERT_MSG_EQ(dlAllHd.Get(),
                                  false,
                                  "Full-duplex HANDHELD_SBAND_FDD must keep AllUesHalfDuplexFdd "
                                  "false on DL BWP");
            NS_TEST_ASSERT_MSG_EQ(ulAllHd.Get(),
                                  false,
                                  "Full-duplex HANDHELD_SBAND_FDD must keep AllUesHalfDuplexFdd "
                                  "false on UL BWP");
            NS_TEST_ASSERT_MSG_EQ(ue->GetPhy(0)->IsHalfDuplexFdd(),
                                  false,
                                  "Full-duplex HANDHELD_SBAND_FDD must keep UE DL PHY "
                                  "full-duplex");
            NS_TEST_ASSERT_MSG_EQ(ue->GetPhy(1)->IsHalfDuplexFdd(),
                                  false,
                                  "Full-duplex HANDHELD_SBAND_FDD must keep UE UL PHY "
                                  "full-duplex");
            auto dlMap = dlSched->GetHdFddSlotReservationMap();
            auto ulMap = ulSched->GetHdFddSlotReservationMap();
            NS_TEST_ASSERT_MSG_NE(dlMap,
                                  nullptr,
                                  "Full-duplex HANDHELD_SBAND_FDD gNB must still wire default "
                                  "shared HdFddSlotMap on DL BWP for mixed FD+HD cells");
            NS_TEST_ASSERT_MSG_NE(ulMap,
                                  nullptr,
                                  "Full-duplex HANDHELD_SBAND_FDD gNB must still wire default "
                                  "shared HdFddSlotMap on UL BWP for mixed FD+HD cells");
            NS_TEST_ASSERT_MSG_EQ(dlMap,
                                  ulMap,
                                  "Full-duplex HANDHELD_SBAND_FDD gNB must share one default "
                                  "HdFddSlotMap across paired DL and UL BWPs");
        }
    }

    void DoRun() override
    {
        RunHandheldHdFddPresetAndLiveTraffic();
        RunOverrideMultiSatAndFullDuplexNegative();
    }
};

/**
 * @ingroup tests
 * @brief Verify MIMO CSI feedback (MimoSignalChunk) applies the transparent-payload
 *        feeder-link SNR cascade across PDSCH MIMO, dynamic fade/recovery, and CSI-RS/CSI-IM
 *        modes per 3GPP TR 38.811 Sec. 6.1.2, TR 38.821 Sec. 6.1.1, and TS 38.214 Sec. 5.2.2.1.
 */
class NrNtnTransparentMimoCsiCascadeTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnTransparentMimoCsiCascadeTestCase()
        : TestCase("Transparent payload MIMO CSI feeder-link SNR cascade for CQI, MCS, and BLER")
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
     * Per-window CSI feedback and DL PDSCH decoding telemetry.
     */
    struct WindowStats
    {
        Time start{Seconds(0)};     ///< Inclusive audit window start
        Time end{Seconds(100)};     ///< Exclusive audit window end
        uint32_t cqiCount{0};       ///< Number of UE CqiFeedbackTrace samples
        double wbCqiSum{0.0};       ///< Sum of reported wideband CQI indices
        uint8_t maxWbCqi{0};        ///< Maximum reported wideband CQI index
        double cqiMcsSum{0.0};      ///< Sum of UE-computed MCS values
        uint32_t tbTotal{0};        ///< Total decoded PDSCH TBs in window
        uint32_t tbCorrupt{0};      ///< Corrupted PDSCH TBs in window
        uint32_t initTbTotal{0};    ///< Initial-transmission (rv == 0) TBs in window
        uint32_t initTbCorrupt{0};  ///< Corrupted initial-transmission TBs in window
        double schedMcsSum{0.0};    ///< Sum of gNB-scheduled MCS across TBs
        double tblerSum{0.0};       ///< Sum of error-model TBLER across TBs
        double decodedSinrDbSum{0.0}; ///< Sum of decoded post-EQ SINR [dB]
        uint32_t sinrCount{0};      ///< Number of positive decoded SINR samples

        /**
         * Record one CqiFeedbackTrace sample if timestamp lies in [start, end).
         *
         * @param now Current simulation time.
         * @param wbCqi Wideband CQI index (0..15).
         * @param mcs Computed MCS index.
         */
        void RecordCqi(Time now, uint8_t wbCqi, uint8_t mcs)
        {
            if (now < start || now >= end)
            {
                return;
            }
            ++cqiCount;
            wbCqiSum += static_cast<double>(wbCqi);
            maxWbCqi = std::max(maxWbCqi, wbCqi);
            cqiMcsSum += static_cast<double>(mcs);
        }

        /**
         * Record one RxPacketTraceUe sample if timestamp lies in [start, end).
         *
         * @param now Current simulation time.
         * @param p Received packet trace parameters.
         */
        void RecordTb(Time now, const RxPacketTraceParams& p)
        {
            if (now < start || now >= end)
            {
                return;
            }
            ++tbTotal;
            if (p.m_corrupt)
            {
                ++tbCorrupt;
            }
            if (p.m_rv == 0)
            {
                ++initTbTotal;
                if (p.m_corrupt)
                {
                    ++initTbCorrupt;
                }
            }
            schedMcsSum += static_cast<double>(p.m_mcs);
            tblerSum += p.m_tbler;
            if (p.m_sinr > 0.0)
            {
                decodedSinrDbSum += 10.0 * std::log10(p.m_sinr);
                ++sinrCount;
            }
        }

        /**
         * @return Mean reported wideband CQI in this window.
         */
        double AvgWbCqi() const
        {
            return (cqiCount > 0) ? (wbCqiSum / static_cast<double>(cqiCount)) : -1.0;
        }

        /**
         * @return Mean gNB-scheduled MCS in this window.
         */
        double AvgSchedMcs() const
        {
            return (tbTotal > 0) ? (schedMcsSum / static_cast<double>(tbTotal)) : -1.0;
        }

        /**
         * @return Mean error-model TBLER in this window.
         */
        double AvgTbler() const
        {
            return (tbTotal > 0) ? (tblerSum / static_cast<double>(tbTotal)) : 1.0;
        }

        /**
         * @return Empirical initial-TX (rv == 0) TB corruption ratio.
         */
        double InitTxBler() const
        {
            return (initTbTotal > 0)
                       ? (static_cast<double>(initTbCorrupt) / static_cast<double>(initTbTotal))
                       : 1.0;
        }

        /**
         * @return Mean decoded post-equalization SINR [dB].
         */
        double AvgDecodedSinrDb() const
        {
            return (sinrCount > 0) ? (decodedSinrDbSum / static_cast<double>(sinrCount)) : -999.0;
        }
    };

    /**
     * Compute reference TS 38.214 Table 5.2.2.1-2 (NrEesmIrT1) wideband CQI and MCS for a flat
     * single-layer linear SINR across numRbs resource blocks.
     *
     * @param linearSinr Flat per-RB linear SINR.
     * @param numRbs Number of resource blocks.
     * @return Pair of (wbCqi, mcs).
     */
    static std::pair<uint8_t, uint8_t> ComputeRefCqiMcs(double linearSinr, size_t numRbs)
    {
        Ptr<NrAmc> amc = CreateObject<NrAmc>();
        amc->SetDlMode();
        amc->SetErrorModelType(NrEesmIrT1::GetTypeId());
        NrSinrMatrix sinrMat(1, numRbs);
        for (size_t rb = 0; rb < numRbs; ++rb)
        {
            sinrMat(0, rb) = linearSinr;
        }
        const auto mcsParams = amc->GetMaxMcsParams(sinrMat, 4);
        return {mcsParams.wbCqi, mcsParams.mcs};
    }

    /**
     * Outcome of a transparent-vs-regenerative 2x2 MIMO NTN simulation run.
     */
    struct RunResult
    {
        WindowStats stats;          ///< Primary steady-state audit window stats
        uint64_t steadyRxBytes{0};  ///< UDP payload bytes delivered during audit window
        double feederSnrDb{100.0};  ///< Configured transparent feeder SNR [dB]
        uint32_t numRbs{52};        ///< DL BWP RB count
    };

    /**
     * Run a 600 km LEO 2-hop bent-pipe (or regenerative) 2x2 dual-polarized MIMO DL link with
     * adaptive MCS and NrEesmIrT1.
     *
     * @param csiFeedbackFlags Bitmask of CsiFeedbackFlag values.
     * @param enableTransparentRelay True to attach NrNtnTransparentRelay feeder SNR cascade.
     * @param gatewayEirpDbw Gateway EIRP [dBW] driving AerospaceFeederLinkController SNR.
     * @param rankLimit Maximum MIMO rank limit.
     * @return Collected steady-state CSI, BLER, and UDP throughput metrics.
     */
    RunResult RunMimoLink(uint8_t csiFeedbackFlags,
                          bool enableTransparentRelay,
                          double gatewayEirpDbw,
                          uint8_t rankLimit = 2)
    {
        const Time auditStart = MilliSeconds(380);
        const Time simStop = MilliSeconds(900);

        RunResult out;
        out.stats.start = auditStart;
        out.stats.end = simStop;
        uint64_t rxAtAuditStart = 0;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<AerospaceSgp4MobilityModel> satMob = CreateObject<AerospaceSgp4MobilityModel>();
        satMob->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
        satNodes.Get(0)->AggregateObject(satMob);

        const Vector satGeo = satMob->GetGeographicPosition();
        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<GeocentricConstantPositionMobilityModel> gwMob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        gwMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));

        Ptr<AerospaceTwoHopPropagationDelayModel> twoHopDelay =
            CreateObject<AerospaceTwoHopPropagationDelayModel>();
        twoHopDelay->SetTransponderProcessingDelay(MicroSeconds(20));
        twoHopDelay->SetGatewayForSatellite(satMob, gwMob);

        const Time maxOneWay = twoHopDelay->GetDelay(satMob, ueMob);
        const uint32_t kOffset =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxOneWay * 4, MilliSeconds(1), 6);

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
        nrHelper->SetAttribute("CsiFeedbackFlags", UintegerValue(csiFeedbackFlags));
        nrHelper->SetDlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetUlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("FixedMcsDl", BooleanValue(false));
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffset + 32));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbPhyAttribute("CsiRsPeriodicity", UintegerValue(10));
        nrHelper->SetUePhyAttribute("WbPmiUpdateInterval", TimeValue(MilliSeconds(10)));
        nrHelper->SetUePhyAttribute("SbPmiUpdateInterval", TimeValue(MilliSeconds(2)));

        NrHelper::MimoPmiParams mimoParams;
        mimoParams.pmSearchMethod = "ns3::NrPmSearchFull";
        mimoParams.fullSearchCb = "ns3::NrCbTwoPort";
        mimoParams.rankLimit = rankLimit;
        mimoParams.subbandSize = 4;
        nrHelper->SetupMimoPmi(mimoParams);

        // 2-port dual-polarized satellite and UE arrays with strong >25 dB service link
        nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetGnbAntennaAttribute("IsDualPolarized", BooleanValue(true));
        nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetGnbAntennaAttribute("NumHorizontalPorts", UintegerValue(1));
        nrHelper->SetGnbAntennaAttribute("NumVerticalPorts", UintegerValue(1));
        nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));

        nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetUeAntennaAttribute("IsDualPolarized", BooleanValue(true));
        nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumHorizontalPorts", UintegerValue(1));
        nrHelper->SetUeAntennaAttribute("NumVerticalPorts", UintegerValue(1));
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

        Ptr<NrNtnTransparentRelay> relay;
        if (enableTransparentRelay)
        {
            Ptr<AerospaceFeederLinkController> feederCtrl =
                CreateObject<AerospaceFeederLinkController>();
            feederCtrl->SetAttribute("CarrierFrequencyHz", DoubleValue(30.0e9));
            feederCtrl->SetAttribute("GatewayEirpDbw", DoubleValue(gatewayEirpDbw));
            relay = CreateObject<NrNtnTransparentRelay>();
            relay->Configure(gnbDev, satMob, gwMob, twoHopDelay, feederCtrl);
            relay->AttachUeDevice(ueDev);
            relay->Start(MilliSeconds(40));
            out.feederSnrDb = feederCtrl->ComputeFeederSnrDb();
        }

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

        ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "CqiFeedbackTrace",
            MakeBoundCallback(
                +[](WindowStats* st, uint16_t, uint8_t wbCqi, uint8_t mcs, uint8_t) {
                    st->RecordCqi(Simulator::Now(), wbCqi, mcs);
                },
                &out.stats));

        ueDev->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](WindowStats* st, RxPacketTraceParams p) {
                    st->RecordTb(Simulator::Now(), p);
                },
                &out.stats));

        const uint16_t port = 9400;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.1));
        sinkApps.Stop(simStop);
        Ptr<PacketSink> sink = DynamicCast<PacketSink>(sinkApps.Get(0));

        UdpClientHelper client(ueIp.GetAddress(0), port);
        client.SetAttribute("MaxPackets", UintegerValue(500));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(4)));
        client.SetAttribute("PacketSize", UintegerValue(500));
        auto clientApps = client.Install(remoteHost);
        clientApps.Start(MilliSeconds(200));
        clientApps.Stop(MilliSeconds(860));

        Simulator::Schedule(auditStart, [&rxAtAuditStart, sink]() {
            rxAtAuditStart = sink->GetTotalRx();
        });

        Simulator::Stop(simStop);
        Simulator::Run();

        out.numRbs = gnbDev->GetPhy(0)->GetRbNum();
        const uint64_t totalRx = sink->GetTotalRx();
        out.steadyRxBytes = (totalRx >= rxAtAuditStart) ? (totalRx - rxAtAuditStart) : 0;
        return out;
    }

    /**
     * Sub-test 1: Transparent bent-pipe PDSCH MIMO under ~4 dB feeder SNR vs regenerative baseline.
     */
    void RunPdschMimoConstrainedVsRegenerative()
    {
        // Regenerative baseline (no feeder SNR cascade): strong >25 dB service link
        const RunResult regen = RunMimoLink(CQI_PDSCH_MIMO, false, 72.0, 2);
        NS_TEST_ASSERT_MSG_GT(regen.stats.cqiCount,
                              5u,
                              "Regenerative MIMO baseline must emit steady-state CQI feedback");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(regen.stats.AvgWbCqi(),
                                    12.0,
                                    "Regenerative >25 dB MIMO link must report high wideband CQI");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(regen.stats.InitTxBler(),
                                    0.20,
                                    "Regenerative MIMO link must maintain low DL BLER");
        NS_TEST_ASSERT_MSG_GT(regen.steadyRxBytes,
                              20000u,
                              "Regenerative MIMO link must deliver steady-state DL UDP bytes");

        // Transparent bent-pipe (~4 dB Ka-band feeder SNR at 600 km nadir: 22.5 - 18.47 ~= 4.0 dB)
        const RunResult transp = RunMimoLink(CQI_PDSCH_MIMO, true, 22.5, 2);
        NS_TEST_ASSERT_MSG_GT(transp.feederSnrDb,
                              2.5,
                              "Feeder link controller must yield positive constrained SNR");
        NS_TEST_ASSERT_MSG_LT(transp.feederSnrDb,
                              5.5,
                              "Feeder link controller must yield ~4 dB constrained SNR");
        NS_TEST_ASSERT_MSG_GT(transp.stats.cqiCount,
                              5u,
                              "Transparent MIMO link must emit steady-state CQI feedback");
        NS_TEST_ASSERT_MSG_GT(transp.stats.initTbTotal,
                              10u,
                              "Transparent MIMO link must schedule steady-state DL TBs");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(transp.stats.AvgDecodedSinrDb(),
                                    transp.feederSnrDb + 0.5,
                                    "Decoded PDSCH SINR must be capped by transparent feeder SNR");

        NS_TEST_ASSERT_MSG_GT(transp.numRbs, 0u, "DL BWP must have positive RB count");
        const double feederLinear = std::pow(10.0, transp.feederSnrDb / 10.0);
        const auto [refCqiMax, refMcsMax] = ComputeRefCqiMcs(feederLinear, transp.numRbs);
        NS_TEST_ASSERT_MSG_GT(refCqiMax, 0u, "Reference CQI at ~4 dB feeder SNR must be > 0");

        NS_TEST_ASSERT_MSG_LT_OR_EQ(transp.stats.AvgWbCqi(),
                                    static_cast<double>(refCqiMax) + 1.0,
                                    "Transparent PDSCH MIMO CQI must reflect cascaded feeder SNR "
                                    "(avgWbCqi="
                                        << transp.stats.AvgWbCqi() << ", refCqiMax=" << +refCqiMax
                                        << ", feederSnrDb=" << transp.feederSnrDb << ")");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(transp.stats.AvgWbCqi(),
                                    regen.stats.AvgWbCqi() - 4.0,
                                    "Transparent 4 dB feeder SNR must reduce MIMO CQI well below "
                                    "regenerative service-link CQI");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(transp.stats.AvgWbCqi(),
                                    1.0,
                                    "Transparent 4 dB feeder SNR must remain above CQI 0");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(transp.stats.AvgSchedMcs(),
                                    static_cast<double>(refMcsMax) + 2.0,
                                    "gNB scheduled DL MCS must not overshoot feeder-cascaded SNR "
                                    "(avgMcs="
                                        << transp.stats.AvgSchedMcs()
                                        << ", refMcsMax=" << +refMcsMax << ")");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(transp.stats.InitTxBler(),
                                    0.25,
                                    "Transparent PDSCH MIMO must not collapse to 100% DL BLER "
                                    "(initTxBler="
                                        << transp.stats.InitTxBler()
                                        << ", avgTbler=" << transp.stats.AvgTbler() << ")");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(transp.stats.AvgTbler(),
                                    0.25,
                                    "Transparent PDSCH MIMO average error-model TBLER must stay "
                                    "near 3GPP TS 38.214 10% target");
        NS_TEST_ASSERT_MSG_GT(transp.steadyRxBytes,
                              8000u,
                              "Transparent PDSCH MIMO must sustain DL UDP delivery without BLER "
                              "collapse");
    }

    /**
     * Sub-test 2: Dynamic transparent feeder-link rain fade and recovery under live PDSCH MIMO.
     */
    void RunDynamicFeederFadeAndRecovery()
    {
        const Time fadeStart = MilliSeconds(460);
        const Time recoverStart = MilliSeconds(860);
        const Time simStop = MilliSeconds(1180);

        WindowStats preFade{MilliSeconds(280), MilliSeconds(450)};
        WindowStats inFade{MilliSeconds(560), MilliSeconds(850)};
        WindowStats postRecover{MilliSeconds(960), simStop};
        uint64_t rxAtInFadeStart = 0;
        uint64_t rxAtInFadeEnd = 0;
        double fadedFeederSnrDb = 100.0;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<AerospaceSgp4MobilityModel> satMob = CreateObject<AerospaceSgp4MobilityModel>();
        satMob->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
        satNodes.Get(0)->AggregateObject(satMob);

        const Vector satGeo = satMob->GetGeographicPosition();
        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<GeocentricConstantPositionMobilityModel> gwMob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        gwMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));

        Ptr<AerospaceTwoHopPropagationDelayModel> twoHopDelay =
            CreateObject<AerospaceTwoHopPropagationDelayModel>();
        twoHopDelay->SetTransponderProcessingDelay(MicroSeconds(20));
        twoHopDelay->SetGatewayForSatellite(satMob, gwMob);

        const Time maxOneWay = twoHopDelay->GetDelay(satMob, ueMob);
        const uint32_t kOffset =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxOneWay * 4, MilliSeconds(1), 6);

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
        nrHelper->SetAttribute("CsiFeedbackFlags", UintegerValue(CQI_PDSCH_MIMO));
        nrHelper->SetDlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetUlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("FixedMcsDl", BooleanValue(false));
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffset + 32));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetUePhyAttribute("WbPmiUpdateInterval", TimeValue(MilliSeconds(10)));
        nrHelper->SetUePhyAttribute("SbPmiUpdateInterval", TimeValue(MilliSeconds(2)));

        NrHelper::MimoPmiParams mimoParams;
        mimoParams.pmSearchMethod = "ns3::NrPmSearchFull";
        mimoParams.fullSearchCb = "ns3::NrCbTwoPort";
        mimoParams.rankLimit = 2;
        mimoParams.subbandSize = 4;
        nrHelper->SetupMimoPmi(mimoParams);

        nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetGnbAntennaAttribute("IsDualPolarized", BooleanValue(true));
        nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetGnbAntennaAttribute("NumHorizontalPorts", UintegerValue(1));
        nrHelper->SetGnbAntennaAttribute("NumVerticalPorts", UintegerValue(1));
        nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));

        nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetUeAntennaAttribute("IsDualPolarized", BooleanValue(true));
        nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumHorizontalPorts", UintegerValue(1));
        nrHelper->SetUeAntennaAttribute("NumVerticalPorts", UintegerValue(1));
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

        // Start in clear sky (feeder SNR > 25 dB), fade to ~4 dB at fadeStart, then recover
        Ptr<AerospaceFeederLinkController> feederCtrl =
            CreateObject<AerospaceFeederLinkController>();
        feederCtrl->SetAttribute("CarrierFrequencyHz", DoubleValue(30.0e9));
        feederCtrl->SetAttribute("GatewayEirpDbw", DoubleValue(52.0));
        Ptr<NrNtnTransparentRelay> relay = CreateObject<NrNtnTransparentRelay>();
        relay->Configure(gnbDev, satMob, gwMob, twoHopDelay, feederCtrl);
        relay->AttachUeDevice(ueDev);
        relay->Start(MilliSeconds(40));

        Simulator::Schedule(fadeStart, [feederCtrl, &fadedFeederSnrDb]() {
            feederCtrl->SetAttribute("GatewayEirpDbw", DoubleValue(22.5));
            fadedFeederSnrDb = feederCtrl->ComputeFeederSnrDb();
        });
        Simulator::Schedule(recoverStart, [feederCtrl]() {
            feederCtrl->SetAttribute("GatewayEirpDbw", DoubleValue(52.0));
        });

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

        ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "CqiFeedbackTrace",
            MakeBoundCallback(
                +[](WindowStats* w1,
                    WindowStats* w2,
                    WindowStats* w3,
                    uint16_t,
                    uint8_t wbCqi,
                    uint8_t mcs,
                    uint8_t) {
                    const Time now = Simulator::Now();
                    w1->RecordCqi(now, wbCqi, mcs);
                    w2->RecordCqi(now, wbCqi, mcs);
                    w3->RecordCqi(now, wbCqi, mcs);
                },
                &preFade,
                &inFade,
                &postRecover));

        ueDev->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](WindowStats* w1, WindowStats* w2, WindowStats* w3, RxPacketTraceParams p) {
                    const Time now = Simulator::Now();
                    w1->RecordTb(now, p);
                    w2->RecordTb(now, p);
                    w3->RecordTb(now, p);
                },
                &preFade,
                &inFade,
                &postRecover));

        const uint16_t port = 9401;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.1));
        sinkApps.Stop(simStop);
        Ptr<PacketSink> sink = DynamicCast<PacketSink>(sinkApps.Get(0));

        UdpClientHelper client(ueIp.GetAddress(0), port);
        client.SetAttribute("MaxPackets", UintegerValue(600));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(4)));
        client.SetAttribute("PacketSize", UintegerValue(500));
        auto clientApps = client.Install(remoteHost);
        clientApps.Start(MilliSeconds(200));
        clientApps.Stop(MilliSeconds(1140));

        Simulator::Schedule(inFade.start, [&rxAtInFadeStart, sink]() {
            rxAtInFadeStart = sink->GetTotalRx();
        });
        Simulator::Schedule(inFade.end, [&rxAtInFadeEnd, sink]() {
            rxAtInFadeEnd = sink->GetTotalRx();
        });

        Simulator::Stop(simStop);
        Simulator::Run();

        const uint32_t numRbs = gnbDev->GetPhy(0)->GetRbNum();
        NS_TEST_ASSERT_MSG_GT(numRbs, 0u, "DL BWP must have positive RB count");
        const double fadedLinear = std::pow(10.0, fadedFeederSnrDb / 10.0);
        const auto [refCqiFade, refMcsFade] = ComputeRefCqiMcs(fadedLinear, numRbs);
        NS_TEST_ASSERT_MSG_GT(refCqiFade, 0u, "Reference CQI during ~4 dB fade must be > 0");
        const uint64_t fadeRxBytes =
            (rxAtInFadeEnd >= rxAtInFadeStart) ? (rxAtInFadeEnd - rxAtInFadeStart) : 0;

        NS_TEST_ASSERT_MSG_GT(preFade.cqiCount, 3u, "Pre-fade window must record CQI feedback");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(preFade.AvgWbCqi(),
                                    12.0,
                                    "Clear-sky transparent MIMO link must report high CQI");
        NS_TEST_ASSERT_MSG_GT(inFade.cqiCount, 3u, "In-fade window must record CQI feedback");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(inFade.AvgWbCqi(),
                                    static_cast<double>(refCqiFade) + 1.0,
                                    "Dynamic feeder fade must drop MIMO CQI to cascaded ceiling "
                                    "(inFadeAvgWbCqi="
                                        << inFade.AvgWbCqi() << ", refCqiFade=" << +refCqiFade
                                        << ")");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(inFade.AvgSchedMcs(),
                                    static_cast<double>(refMcsFade) + 2.0,
                                    "Dynamic feeder fade must adapt gNB DL MCS downward");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(inFade.InitTxBler(),
                                    0.25,
                                    "Dynamic feeder fade must not collapse DL BLER to 100%");
        NS_TEST_ASSERT_MSG_GT(fadeRxBytes,
                              4000u,
                              "Live MIMO link must continue delivering DL UDP bytes during fade");
        NS_TEST_ASSERT_MSG_GT(postRecover.cqiCount,
                              3u,
                              "Post-recovery window must record CQI feedback");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(postRecover.AvgWbCqi(),
                                    inFade.AvgWbCqi() + 3.0,
                                    "MIMO CQI must recover once transparent feeder link clears");
    }

    /**
     * Sub-test 3: Transparent bent-pipe CSI-RS + CSI-IM feedback under constrained ~4 dB feeder.
     */
    void RunCsiRsAndCsiImTransparentLink()
    {
        const RunResult res = RunMimoLink(CQI_CSI_RS | CQI_CSI_IM, true, 22.5, 2);
        NS_TEST_ASSERT_MSG_GT(res.stats.cqiCount,
                              5u,
                              "Transparent CSI-RS|CSI-IM link must emit steady-state CQI feedback");
        NS_TEST_ASSERT_MSG_GT(res.stats.initTbTotal,
                              10u,
                              "Transparent CSI-RS|CSI-IM link must schedule steady-state DL TBs");

        const double feederLinear = std::pow(10.0, res.feederSnrDb / 10.0);
        const auto [refCqiMax, refMcsMax] = ComputeRefCqiMcs(feederLinear, res.numRbs);

        NS_TEST_ASSERT_MSG_LT_OR_EQ(res.stats.AvgWbCqi(),
                                    static_cast<double>(refCqiMax) + 1.0,
                                    "Transparent CSI-RS|CSI-IM CQI must reflect cascaded feeder "
                                    "SNR (avgWbCqi="
                                        << res.stats.AvgWbCqi() << ", refCqiMax=" << +refCqiMax
                                        << ")");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(res.stats.AvgWbCqi(),
                                    1.0,
                                    "Transparent CSI-RS|CSI-IM CQI at 4 dB feeder SNR must stay "
                                    ">= 1");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(res.stats.AvgSchedMcs(),
                                    static_cast<double>(refMcsMax) + 2.0,
                                    "Transparent CSI-RS|CSI-IM scheduled MCS must not overshoot");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(res.stats.InitTxBler(),
                                    0.25,
                                    "Transparent CSI-RS|CSI-IM must not collapse to 100% DL BLER "
                                    "(initTxBler="
                                        << res.stats.InitTxBler() << ")");
        NS_TEST_ASSERT_MSG_GT(res.steadyRxBytes,
                              8000u,
                              "Transparent CSI-RS|CSI-IM must sustain steady-state DL UDP "
                              "delivery");
    }

    void DoRun() override
    {
        RunPdschMimoConstrainedVsRegenerative();
        RunDynamicFeederFadeAndRecovery();
        RunCsiRsAndCsiImTransparentLink();
    }
};

// -----------------------------------------------------------------------------
// Case 5: NrEpcGnbApplication::UpdateS1uEndpoint Gateway Handover Socket Detach
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Minimal no-op NrEpcGnbS1SapUser stub for isolated NrEpcGnbApplication S1-U tests.
 */
class GnbS1uHandoverTestS1SapUser : public NrEpcGnbS1SapUser
{
  public:
    void InitialContextSetupRequest(InitialContextSetupRequestParameters params) override
    {
    }

    void DataRadioBearerSetupRequest(DataRadioBearerSetupRequestParameters params) override
    {
    }

    void PathSwitchRequestAcknowledge(PathSwitchRequestAcknowledgeParameters params) override
    {
    }

    void UeContextReleaseCommand(uint64_t imsi, uint16_t rnti) override
    {
    }
};

/**
 * @ingroup tests
 * @brief Minimal no-op NrEpcS1apSapMme stub for isolated NrEpcGnbApplication S1-U tests.
 */
class GnbS1uHandoverTestS1apSapMme : public NrEpcS1apSapMme
{
  public:
    void InitialUeMessage(uint64_t mmeUeS1Id,
                          uint16_t gnbUeS1Id,
                          uint64_t stmsi,
                          uint16_t ecgi) override
    {
    }

    void ErabReleaseIndication(
        uint64_t mmeUeS1Id,
        uint16_t gnbUeS1Id,
        std::list<ErabToBeReleasedIndication> erabToBeReleaseIndication) override
    {
    }

    void InitialContextSetupResponse(uint64_t mmeUeS1Id,
                                     uint16_t gnbUeS1Id,
                                     std::list<ErabSetupItem> erabSetupList) override
    {
    }

    void PathSwitchRequest(
        uint64_t gnbUeS1Id,
        uint64_t mmeUeS1Id,
        uint16_t gci,
        std::list<ErabSwitchedInDownlinkItem> erabToBeSwitchedInDownlinkList) override
    {
    }

    void UeContextReleaseComplete(uint64_t mmeUeS1Id, uint16_t gnbUeS1Id) override
    {
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TR 38.821 Sec. 7.3 and TS 38.300 S1-U gateway handover handling in
 *        NrEpcGnbApplication::UpdateS1uEndpoint:
 *        (1) Null-socket address-only update, same-socket idempotent update, and initial update
 *            before AddS1Interface preserve active DL/UL forwarding;
 *        (2) Switching to a new S1-U socket during gateway handover detaches the old socket's
 *            RecvCallback so in-flight and late DL GTP-U packets arriving on the old gateway
 *            do not trigger NS_ASSERT(socket == m_s1uSocket) or leak stale packets to NR;
 *        (3) Sequential multi-gateway handovers (GW1 -> GW2 -> GW3) detach every superseded
 *            socket while routing active DL/UL cleanly over the latest gateway;
 *        (4) End-to-end regenerative LEO gNB + NrPointToPointEpcHelper live DL/UL UDP traffic
 *            survives mid-flight GW1 -> GW2 handover without crashing on in-flight DL packets.
 */
class NrNtnEpcGnbUpdateS1uEndpointTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnEpcGnbUpdateS1uEndpointTestCase()
        : TestCase("NrEpcGnbApplication::UpdateS1uEndpoint detaches old S1-U socket RecvCallback "
                   "during NTN gateway handover")
    {
    }

  private:
    static constexpr uint16_t kGtpuPort = 2152;        ///< Standard GTP-U UDP port (TS 29.281)
    static constexpr uint16_t kIpv4EtherType = 0x0800; ///< IPv4 EtherType for NR PacketSocket
    static constexpr uint16_t kIpv6EtherType = 0x86DD; ///< IPv6 EtherType for NR PacketSocket

    /**
     * @brief RAII guard detaching SAP pointers and destroying ns-3 simulator state before
     *        stack-allocated stubs and trace targets unwind.
     */
    struct GnbAppCleanupGuard
    {
        /**
         * @brief Detach raw SAP user pointers, dispose app references, and destroy simulator.
         */
        ~GnbAppCleanupGuard()
        {
            if (gnbApp)
            {
                gnbApp->SetS1SapUser(nullptr);
                gnbApp->SetS1apSapMme(nullptr);
                gnbApp = nullptr;
            }
            Simulator::Destroy();
        }

        Ptr<NrEpcGnbApplication> gnbApp; ///< Application to detach before simulator teardown
    };

    /**
     * @brief Record of a downlink packet received on the NR side of NrEpcGnbApplication.
     */
    struct NrDlRxRecord
    {
        uint32_t size{0};    ///< Payload size in bytes
        uint8_t marker{0};   ///< Test marker byte at payload offset 1
        bool hasQosTag{false}; ///< True if NrQosFlowTag was present
        uint16_t rnti{0};    ///< RNTI extracted from NrQosFlowTag
        uint8_t qfi{0};      ///< QFI extracted from NrQosFlowTag
    };

    /**
     * @brief Record of an uplink GTP-U packet received on an SGW gateway socket.
     */
    struct SgwUlRxRecord
    {
        uint32_t teid{0};  ///< GTP-U TEID
        uint8_t qfi{0};    ///< QFI from PDU Session Container
        uint8_t marker{0}; ///< Test marker byte at inner payload offset 1
        uint32_t size{0};  ///< Inner payload size in bytes
    };

    /**
     * @brief Isolated single-gNB / single-SGW harness with configurable P2P gateway feeder links.
     */
    struct IsolatedS1uHarness
    {
        Ptr<Node> ueNode;                       ///< UE-side stand-in node on NR SimpleNetDevice
        Ptr<Node> gnbNode;                      ///< gNB node hosting NrEpcGnbApplication
        Ptr<Node> sgwNode;                      ///< SGW node hosting per-gateway UDP sockets
        Ptr<Socket> ueNrSocket;                 ///< UE PacketSocket for sending UL / receiving DL
        Ptr<NrEpcGnbApplication> gnbApp;        ///< Application under test
        std::vector<Ptr<PointToPointNetDevice>> gnbGwDevs; ///< gNB P2P devices per gateway link
        std::vector<Ipv4Address> gnbGwIps;      ///< gNB S1-U IPv4 address per gateway link
        std::vector<Ipv4Address> sgwGwIps;      ///< SGW S1-U IPv4 address per gateway link
        std::vector<Ptr<Socket>> sgwGwSockets;  ///< SGW UDP sockets bound per gateway IP:2152
    };

    /**
     * @brief Build a synthetic IPv4 DL packet encapsulated in a GTP-U header.
     *
     * @param teid Downlink GTP-U TEID.
     * @param qfi QoS flow identifier.
     * @param payloadSize Inner IPv4 payload size in bytes (>= 2).
     * @param marker Identifying byte placed at inner payload offset 1.
     * @return GTP-U encapsulated packet ready to transmit over S1-U.
     */
    static Ptr<Packet> CreateDlGtpuPacket(uint32_t teid,
                                          uint8_t qfi,
                                          uint32_t payloadSize,
                                          uint8_t marker)
    {
        std::vector<uint8_t> buf(payloadSize, 0);
        buf[0] = 0x45; // IPv4 version nibble so SendToNrSocket routes to m_nrSocket
        if (payloadSize > 1)
        {
            buf[1] = marker;
        }
        Ptr<Packet> packet = Create<Packet>(buf.data(), payloadSize);
        NrGtpuHeader gtpu;
        gtpu.SetTeid(teid);
        gtpu.SetPduSessionContainer(NrGtpuHeader::DL_PDU_SESSION_INFORMATION, qfi);
        gtpu.SetLength(packet->GetSize() + gtpu.GetSerializedSize() - 8);
        packet->AddHeader(gtpu);
        return packet;
    }

    /**
     * @brief Build a synthetic IPv4 UL packet tagged with NrQosFlowTag for the NR socket.
     *
     * @param rnti UE C-RNTI.
     * @param qfi QoS flow identifier.
     * @param payloadSize Inner IPv4 payload size in bytes (>= 2).
     * @param marker Identifying byte placed at inner payload offset 1.
     * @return Packet ready to transmit on ueNrSocket.
     */
    static Ptr<Packet> CreateUlNrPacket(uint16_t rnti,
                                        uint8_t qfi,
                                        uint32_t payloadSize,
                                        uint8_t marker)
    {
        std::vector<uint8_t> buf(payloadSize, 0);
        buf[0] = 0x45;
        if (payloadSize > 1)
        {
            buf[1] = marker;
        }
        Ptr<Packet> packet = Create<Packet>(buf.data(), payloadSize);
        packet->AddPacketTag(NrQosFlowTag(rnti, qfi));
        return packet;
    }

    /**
     * @brief Create a bound UDP socket on @p node at @p addr : kGtpuPort.
     *
     * @param node Node on which to create the UDP socket.
     * @param addr Local IPv4 bind address (may be Ipv4Address::GetAny()).
     * @return Bound UDP socket.
     */
    Ptr<Socket> CreateBoundGtpuSocket(Ptr<Node> node, Ipv4Address addr)
    {
        Ptr<Socket> sock =
            Socket::CreateSocket(node, TypeId::LookupByName("ns3::UdpSocketFactory"));
        const int rc = sock->Bind(InetSocketAddress(addr, kGtpuPort));
        NS_TEST_EXPECT_MSG_EQ(rc, 0, "GTP-U UDP socket bind must succeed for " << addr);
        return sock;
    }

    /**
     * @brief Build an isolated NrEpcGnbApplication harness with @p numGateways P2P feeder links.
     *
     * @param numGateways Number of distinct P2P feeder links between SGW and gNB.
     * @param feederDelay One-way propagation delay of each feeder link.
     * @param subnetBase Starting second octet for 10.<base+i>.0.0/24 link subnets.
     * @param s1SapUser Out-of-scope S1 SAP user stub.
     * @param s1apSapMme Out-of-scope S1-AP SAP MME stub.
     * @param imsi UE IMSI to register.
     * @param rnti UE RNTI to register.
     * @param qfi QoS flow ID to register.
     * @param teid GTP-U TEID to register.
     * @param dlRecords Output vector receiving NR-side DL packet records.
     * @param ulRecordsPerGw Output vector-of-vectors receiving SGW-side UL records per gateway.
     * @param cleanup Guard that will detach and destroy simulator state on scope exit.
     * @return Populated IsolatedS1uHarness.
     */
    IsolatedS1uHarness BuildIsolatedHarness(uint32_t numGateways,
                                            Time feederDelay,
                                            uint32_t subnetBase,
                                            GnbS1uHandoverTestS1SapUser* s1SapUser,
                                            GnbS1uHandoverTestS1apSapMme* s1apSapMme,
                                            uint64_t imsi,
                                            uint16_t rnti,
                                            uint8_t qfi,
                                            uint32_t teid,
                                            std::vector<NrDlRxRecord>* dlRecords,
                                            std::vector<std::vector<SgwUlRxRecord>>* ulRecordsPerGw,
                                            GnbAppCleanupGuard* cleanup)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        IsolatedS1uHarness h;
        h.ueNode = CreateObject<Node>();
        h.gnbNode = CreateObject<Node>();
        h.sgwNode = CreateObject<Node>();

        NodeContainer nrNodes;
        nrNodes.Add(h.ueNode);
        nrNodes.Add(h.gnbNode);

        SimpleNetDeviceHelper nrLink;
        NetDeviceContainer nrDevs = nrLink.Install(nrNodes);
        Ptr<NetDevice> ueNrDev = nrDevs.Get(0);
        Ptr<NetDevice> gnbNrDev = nrDevs.Get(1);

        PacketSocketHelper packetSocketHelper;
        packetSocketHelper.Install(nrNodes);

        InternetStackHelper internet;
        internet.Install(h.gnbNode);
        internet.Install(h.sgwNode);

        auto createNrPair = [&](uint16_t proto) {
            Ptr<Socket> gnbSock =
                Socket::CreateSocket(h.gnbNode, TypeId::LookupByName("ns3::PacketSocketFactory"));
            PacketSocketAddress bindAddr;
            bindAddr.SetSingleDevice(gnbNrDev->GetIfIndex());
            bindAddr.SetProtocol(proto);
            NS_TEST_EXPECT_MSG_EQ(gnbSock->Bind(bindAddr), 0, "gNB NR socket bind must succeed");
            PacketSocketAddress connAddr;
            connAddr.SetSingleDevice(gnbNrDev->GetIfIndex());
            connAddr.SetPhysicalAddress(ueNrDev->GetAddress());
            connAddr.SetProtocol(proto);
            NS_TEST_EXPECT_MSG_EQ(gnbSock->Connect(connAddr),
                                  0,
                                  "gNB NR socket connect must succeed");
            return gnbSock;
        };

        Ptr<Socket> gnbNrSocket = createNrPair(kIpv4EtherType);
        Ptr<Socket> gnbNrSocket6 = createNrPair(kIpv6EtherType);
        Ptr<Socket> gnbNrSocketUnstructured =
            createNrPair(NrEpcGnbApplication::UNSTRUCTURED_SOCKET_PROTOCOL);

        h.ueNrSocket =
            Socket::CreateSocket(h.ueNode, TypeId::LookupByName("ns3::PacketSocketFactory"));
        PacketSocketAddress ueBindAddr;
        ueBindAddr.SetSingleDevice(ueNrDev->GetIfIndex());
        ueBindAddr.SetProtocol(kIpv4EtherType);
        NS_TEST_EXPECT_MSG_EQ(h.ueNrSocket->Bind(ueBindAddr), 0, "UE NR socket bind must succeed");
        PacketSocketAddress ueConnAddr;
        ueConnAddr.SetSingleDevice(ueNrDev->GetIfIndex());
        ueConnAddr.SetPhysicalAddress(gnbNrDev->GetAddress());
        ueConnAddr.SetProtocol(kIpv4EtherType);
        NS_TEST_EXPECT_MSG_EQ(h.ueNrSocket->Connect(ueConnAddr),
                              0,
                              "UE NR socket connect must succeed");
        h.ueNrSocket->SetRecvCallback(MakeBoundCallback(
            +[](std::vector<NrDlRxRecord>* out, Ptr<Socket> sock) {
                while (Ptr<Packet> pkt = sock->Recv())
                {
                    NrDlRxRecord rec;
                    rec.size = pkt->GetSize();
                    if (rec.size >= 2)
                    {
                        uint8_t headerBytes[2] = {0, 0};
                        pkt->CopyData(headerBytes, 2);
                        rec.marker = headerBytes[1];
                    }
                    NrQosFlowTag qosTag;
                    rec.hasQosTag = pkt->PeekPacketTag(qosTag);
                    if (rec.hasQosTag)
                    {
                        rec.rnti = qosTag.GetRnti();
                        rec.qfi = qosTag.GetQfi();
                    }
                    out->push_back(rec);
                }
            },
            dlRecords));

        h.gnbApp = CreateObject<NrEpcGnbApplication>(gnbNrSocket,
                                                     gnbNrSocket6,
                                                     gnbNrSocketUnstructured,
                                                     1);
        h.gnbNode->AddApplication(h.gnbApp);
        cleanup->gnbApp = h.gnbApp;
        h.gnbApp->SetS1SapUser(s1SapUser);
        h.gnbApp->SetS1apSapMme(s1apSapMme);

        ulRecordsPerGw->assign(numGateways, {});
        for (uint32_t gw = 0; gw < numGateways; ++gw)
        {
            PointToPointHelper p2p;
            p2p.SetDeviceAttribute("DataRate", StringValue("10Gbps"));
            p2p.SetDeviceAttribute("Mtu", UintegerValue(2500));
            p2p.SetChannelAttribute("Delay", TimeValue(feederDelay));
            NetDeviceContainer linkDevs = p2p.Install(h.sgwNode, h.gnbNode);

            std::ostringstream base;
            base << "10." << (subnetBase + gw) << ".0.0";
            Ipv4AddressHelper ipHelper;
            ipHelper.SetBase(base.str().c_str(), "255.255.255.0");
            Ipv4InterfaceContainer ifaces = ipHelper.Assign(linkDevs);

            const Ipv4Address sgwIp = ifaces.GetAddress(0);
            const Ipv4Address gnbIp = ifaces.GetAddress(1);
            h.sgwGwIps.push_back(sgwIp);
            h.gnbGwIps.push_back(gnbIp);
            h.gnbGwDevs.push_back(DynamicCast<PointToPointNetDevice>(linkDevs.Get(1)));

            Ptr<Socket> sgwSock = CreateBoundGtpuSocket(h.sgwNode, sgwIp);
            sgwSock->SetRecvCallback(MakeBoundCallback(
                +[](std::vector<SgwUlRxRecord>* out, Ptr<Socket> sock) {
                    while (Ptr<Packet> pkt = sock->Recv())
                    {
                        NrGtpuHeader gtpu;
                        pkt->RemoveHeader(gtpu);
                        SgwUlRxRecord rec;
                        rec.teid = gtpu.GetTeid();
                        rec.qfi = gtpu.HasPduSessionContainer() ? gtpu.GetQfi() : 0;
                        rec.size = pkt->GetSize();
                        if (rec.size >= 2)
                        {
                            uint8_t headerBytes[2] = {0, 0};
                            pkt->CopyData(headerBytes, 2);
                            rec.marker = headerBytes[1];
                        }
                        out->push_back(rec);
                    }
                },
                &(*ulRecordsPerGw)[gw]));
            h.sgwGwSockets.push_back(sgwSock);
        }

        h.gnbApp->GetS1SapProvider()->InitialUeMessage(imsi, rnti);
        NrEpcS1apSapGnb::ErabToBeSetupItem erab;
        erab.erabId = qfi;
        erab.sgwTeid = teid;
        erab.gnbTeid = teid;
        erab.transportLayerAddress = h.sgwGwIps[0];
        h.gnbApp->GetS1apSapGnb()->InitialContextSetupRequest(imsi, rnti, {erab});

        return h;
    }

    /**
     * @brief Sub-test 1: Verify UpdateS1uEndpoint with nullptr socket (address-only update),
     *        same socket pointer (idempotent update), and null initial m_s1uSocket.
     */
    void VerifyNullAndSameSocketUpdateS1uEndpointSemantics()
    {
        constexpr uint64_t imsi = 1;
        constexpr uint16_t rnti = 5;
        constexpr uint8_t qfi = 1;
        constexpr uint32_t teid = 501;

        // Part A: nullptr address-only update + same-socket idempotent update on wildcard socket
        GnbS1uHandoverTestS1SapUser s1SapUser;
        GnbS1uHandoverTestS1apSapMme s1apSapMme;
        std::vector<NrDlRxRecord> dlRecords;
        std::vector<std::vector<SgwUlRxRecord>> ulRecordsPerGw;
        uint32_t rxFromS1uCount = 0;
        Ipv4Address gnbIpAfterNullUpdate;
        Ipv4Address sgwIpAfterNullUpdate;
        Ipv4Address gnbIpAfterSameUpdate;
        Ipv4Address sgwIpAfterSameUpdate;
        Ipv4Address expectedGw1GnbIp;
        Ipv4Address expectedGw1SgwIp;
        Ipv4Address expectedGw2GnbIp;
        Ipv4Address expectedGw2SgwIp;

        {
            GnbAppCleanupGuard cleanup;
            IsolatedS1uHarness h = BuildIsolatedHarness(2,
                                                        MilliSeconds(5),
                                                        31,
                                                        &s1SapUser,
                                                        &s1apSapMme,
                                                        imsi,
                                                        rnti,
                                                        qfi,
                                                        teid,
                                                        &dlRecords,
                                                        &ulRecordsPerGw,
                                                        &cleanup);
            expectedGw1GnbIp = h.gnbGwIps[0];
            expectedGw1SgwIp = h.sgwGwIps[0];
            expectedGw2GnbIp = h.gnbGwIps[1];
            expectedGw2SgwIp = h.sgwGwIps[1];

            Ptr<Socket> anySocket = CreateBoundGtpuSocket(h.gnbNode, Ipv4Address::GetAny());
            h.gnbApp->AddS1Interface(anySocket, h.gnbGwIps[0], h.sgwGwIps[0]);
            h.gnbApp->TraceConnectWithoutContext(
                "RxFromS1u",
                MakeBoundCallback(+[](uint32_t* c, Ptr<Packet>) { ++(*c); }, &rxFromS1uCount));

            // t = 1ms: baseline DL and UL via GW1
            Simulator::Schedule(MilliSeconds(1), [&, h]() {
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 100, 0x11),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
                h.ueNrSocket->Send(CreateUlNrPacket(rnti, qfi, 80, 0x91));
            });

            // t = 15ms: address-only update with nullptr socket to GW2
            Simulator::Schedule(MilliSeconds(15), [&, h]() {
                h.gnbApp->UpdateS1uEndpoint(nullptr, h.gnbGwIps[1], h.sgwGwIps[1]);
                gnbIpAfterNullUpdate = h.gnbApp->GetGnbS1uAddress();
                sgwIpAfterNullUpdate = h.gnbApp->GetSgwS1uAddress();
                h.sgwGwSockets[1]->SendTo(CreateDlGtpuPacket(teid, qfi, 120, 0x12),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[1], kGtpuPort));
                h.ueNrSocket->Send(CreateUlNrPacket(rnti, qfi, 84, 0x92));
            });

            // t = 30ms: idempotent update passing the exact same socket back to GW1
            Simulator::Schedule(MilliSeconds(30), [&, h, anySocket]() {
                h.gnbApp->UpdateS1uEndpoint(anySocket, h.gnbGwIps[0], h.sgwGwIps[0]);
                gnbIpAfterSameUpdate = h.gnbApp->GetGnbS1uAddress();
                sgwIpAfterSameUpdate = h.gnbApp->GetSgwS1uAddress();
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 140, 0x13),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
                h.ueNrSocket->Send(CreateUlNrPacket(rnti, qfi, 88, 0x93));
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(gnbIpAfterNullUpdate,
                              expectedGw2GnbIp,
                              "UpdateS1uEndpoint(nullptr, ...) must update gNB S1-U address");
        NS_TEST_EXPECT_MSG_EQ(sgwIpAfterNullUpdate,
                              expectedGw2SgwIp,
                              "UpdateS1uEndpoint(nullptr, ...) must update SGW S1-U address");
        NS_TEST_EXPECT_MSG_EQ(gnbIpAfterSameUpdate,
                              expectedGw1GnbIp,
                              "UpdateS1uEndpoint(sameSocket, ...) must update gNB S1-U address");
        NS_TEST_EXPECT_MSG_EQ(sgwIpAfterSameUpdate,
                              expectedGw1SgwIp,
                              "UpdateS1uEndpoint(sameSocket, ...) must update SGW S1-U address");
        NS_TEST_EXPECT_MSG_EQ(rxFromS1uCount,
                              3u,
                              "Null-socket and same-socket updates must preserve active DL RX");
        NS_TEST_ASSERT_MSG_EQ(dlRecords.size(),
                              3u,
                              "All 3 DL packets must be forwarded to NR socket");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[0].marker, 0x11u, "Pre-update DL marker mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[1].marker, 0x12u, "Post-null-update DL marker mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[2].marker, 0x13u, "Post-same-socket DL marker mismatch");
        NS_TEST_ASSERT_MSG_EQ(ulRecordsPerGw[0].size(),
                              2u,
                              "GW1 SGW socket must receive pre-update and post-same-socket UL");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[0][0].marker, 0x91u, "GW1 first UL marker mismatch");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[0][1].marker, 0x93u, "GW1 second UL marker mismatch");
        NS_TEST_ASSERT_MSG_EQ(ulRecordsPerGw[1].size(),
                              1u,
                              "GW2 SGW socket must receive post-null-update UL");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[1][0].marker, 0x92u, "GW2 UL marker mismatch");

        // Part B: UpdateS1uEndpoint invoked before AddS1Interface (initial m_s1uSocket == nullptr)
        std::vector<NrDlRxRecord> initDlRecords;
        std::vector<std::vector<SgwUlRxRecord>> initUlRecords;
        {
            GnbAppCleanupGuard cleanup;
            IsolatedS1uHarness h = BuildIsolatedHarness(1,
                                                        MilliSeconds(5),
                                                        35,
                                                        &s1SapUser,
                                                        &s1apSapMme,
                                                        imsi,
                                                        rnti,
                                                        qfi,
                                                        teid,
                                                        &initDlRecords,
                                                        &initUlRecords,
                                                        &cleanup);
            Ptr<Socket> initialSock = CreateBoundGtpuSocket(h.gnbNode, h.gnbGwIps[0]);
            h.gnbApp->UpdateS1uEndpoint(initialSock, h.gnbGwIps[0], h.sgwGwIps[0]);

            Simulator::Schedule(MilliSeconds(1), [&, h]() {
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 96, 0x2A),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
                h.ueNrSocket->Send(CreateUlNrPacket(rnti, qfi, 64, 0x2B));
            });

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();
        }

        NS_TEST_ASSERT_MSG_EQ(initDlRecords.size(),
                              1u,
                              "UpdateS1uEndpoint from null initial socket must receive DL");
        NS_TEST_EXPECT_MSG_EQ(initDlRecords[0].marker, 0x2Au, "Initial-update DL marker mismatch");
        NS_TEST_ASSERT_MSG_EQ(initUlRecords[0].size(),
                              1u,
                              "UpdateS1uEndpoint from null initial socket must send UL");
        NS_TEST_EXPECT_MSG_EQ(initUlRecords[0][0].marker,
                              0x2Bu,
                              "Initial-update UL marker mismatch");
    }

    /**
     * @brief Sub-test 2: Verify in-flight and late DL GTP-U packets arriving on the superseded
     *        GW1 S1-U socket after UpdateS1uEndpoint(newS1uSocket, ...) neither trigger
     *        NS_ASSERT(socket == m_s1uSocket) nor leak through RecvFromS1uSocket.
     */
    void VerifyInFlightDlPacketOnOldSocketSurvivesGatewayHandover()
    {
        constexpr uint64_t imsi = 1;
        constexpr uint16_t rnti = 7;
        constexpr uint8_t qfi = 1;
        constexpr uint32_t teid = 101;

        GnbS1uHandoverTestS1SapUser s1SapUser;
        GnbS1uHandoverTestS1apSapMme s1apSapMme;
        std::vector<NrDlRxRecord> dlRecords;
        std::vector<std::vector<SgwUlRxRecord>> ulRecordsPerGw;
        uint32_t rxFromS1uCount = 0;
        uint32_t gw1GnbPhyRxTotal = 0;
        uint32_t gw1GnbPhyRxPostHo = 0;
        Ipv4Address gnbIpAfterHo;
        Ipv4Address sgwIpAfterHo;
        Ipv4Address expectedGw2GnbIp;
        Ipv4Address expectedGw2SgwIp;

        {
            GnbAppCleanupGuard cleanup;
            IsolatedS1uHarness h = BuildIsolatedHarness(2,
                                                        MilliSeconds(10),
                                                        11,
                                                        &s1SapUser,
                                                        &s1apSapMme,
                                                        imsi,
                                                        rnti,
                                                        qfi,
                                                        teid,
                                                        &dlRecords,
                                                        &ulRecordsPerGw,
                                                        &cleanup);
            expectedGw2GnbIp = h.gnbGwIps[1];
            expectedGw2SgwIp = h.sgwGwIps[1];

            Ptr<Socket> gnbGw1Sock = CreateBoundGtpuSocket(h.gnbNode, h.gnbGwIps[0]);
            Ptr<Socket> gnbGw2Sock = CreateBoundGtpuSocket(h.gnbNode, h.gnbGwIps[1]);
            h.gnbApp->AddS1Interface(gnbGw1Sock, h.gnbGwIps[0], h.sgwGwIps[0]);

            h.gnbApp->TraceConnectWithoutContext(
                "RxFromS1u",
                MakeBoundCallback(+[](uint32_t* c, Ptr<Packet>) { ++(*c); }, &rxFromS1uCount));
            h.gnbGwDevs[0]->TraceConnectWithoutContext(
                "PhyRxEnd",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, uint32_t*> counters, Ptr<const Packet>) {
                        ++(*counters.first);
                        if (Simulator::Now() > MilliSeconds(25))
                        {
                            ++(*counters.second);
                        }
                    },
                    std::make_pair(&gw1GnbPhyRxTotal, &gw1GnbPhyRxPostHo)));

            // t = 1ms: pre-handover DL (0xA1) and UL (0x11) over GW1 (arrive at t = 11ms).
            Simulator::Schedule(MilliSeconds(1), [&, h]() {
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 100, 0xA1),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
                h.ueNrSocket->Send(CreateUlNrPacket(rnti, qfi, 90, 0x11));
            });

            // t = 20ms: launch two DL packets (0xB1, 0xB2) on GW1 (arrive at t = 30ms).
            Simulator::Schedule(MilliSeconds(20), [&, h]() {
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 111, 0xB1),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 111, 0xB2),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
            });

            // t = 25ms (mid-flight): switch gNB S1-U endpoint from GW1 socket to GW2 socket.
            Simulator::Schedule(MilliSeconds(25), [&, h, gnbGw2Sock]() {
                h.gnbApp->UpdateS1uEndpoint(gnbGw2Sock, h.gnbGwIps[1], h.sgwGwIps[1]);
                gnbIpAfterHo = h.gnbApp->GetGnbS1uAddress();
                sgwIpAfterHo = h.gnbApp->GetSgwS1uAddress();
            });

            // t = 35ms: send late straggler on old GW1 (0xB3), valid post-HO DL on GW2 (0xC1),
            // and valid post-HO UL from UE (0x22).
            Simulator::Schedule(MilliSeconds(35), [&, h]() {
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 122, 0xB3),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
                h.sgwGwSockets[1]->SendTo(CreateDlGtpuPacket(teid, qfi, 200, 0xC1),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[1], kGtpuPort));
                h.ueNrSocket->Send(CreateUlNrPacket(rnti, qfi, 92, 0x22));
            });

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(gnbIpAfterHo,
                              expectedGw2GnbIp,
                              "gNB S1-U address must update to GW2 on gateway handover");
        NS_TEST_EXPECT_MSG_EQ(sgwIpAfterHo,
                              expectedGw2SgwIp,
                              "SGW S1-U address must update to GW2 on gateway handover");
        NS_TEST_EXPECT_MSG_EQ(gw1GnbPhyRxTotal,
                              4u,
                              "GW1 gNB device must physically receive 1 pre-HO + 2 in-flight + "
                              "1 late straggler DL packet");
        NS_TEST_EXPECT_MSG_EQ(gw1GnbPhyRxPostHo,
                              3u,
                              "3 DL packets must arrive at GW1 gNB device after handover");
        NS_TEST_EXPECT_MSG_EQ(rxFromS1uCount,
                              2u,
                              "Old GW1 socket must detach RecvCallback so only pre-HO GW1 and "
                              "post-HO GW2 DL packets fire RxFromS1u");
        NS_TEST_ASSERT_MSG_EQ(dlRecords.size(),
                              2u,
                              "NR socket must receive only pre-HO GW1 (0xA1) and post-HO GW2 "
                              "(0xC1) DL packets with zero stale old-socket leaks");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[0].marker, 0xA1u, "First DL packet must be pre-HO GW1");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[0].size, 100u, "Pre-HO GW1 DL size mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[0].hasQosTag, true, "Pre-HO DL must carry NrQosFlowTag");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[0].rnti, rnti, "Pre-HO DL RNTI mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[0].qfi, qfi, "Pre-HO DL QFI mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[1].marker, 0xC1u, "Second DL packet must be post-HO GW2");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[1].size, 200u, "Post-HO GW2 DL size mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[1].hasQosTag, true, "Post-HO DL must carry NrQosFlowTag");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[1].rnti, rnti, "Post-HO DL RNTI mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[1].qfi, qfi, "Post-HO DL QFI mismatch");
        NS_TEST_ASSERT_MSG_EQ(ulRecordsPerGw[0].size(),
                              1u,
                              "GW1 SGW must receive only pre-HO UL packet");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[0][0].marker, 0x11u, "Pre-HO UL marker mismatch");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[0][0].teid, teid, "Pre-HO UL TEID mismatch");
        NS_TEST_ASSERT_MSG_EQ(ulRecordsPerGw[1].size(),
                              1u,
                              "GW2 SGW must receive post-HO UL packet");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[1][0].marker, 0x22u, "Post-HO UL marker mismatch");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[1][0].teid, teid, "Post-HO UL TEID mismatch");
    }

    /**
     * @brief Sub-test 3: Verify sequential multi-gateway handovers (GW1 -> GW2 -> GW3) detach
     *        all superseded sockets so late packets on both GW1 and GW2 neither crash nor leak.
     */
    void VerifySequentialMultiGatewayHandoversDetachAllOldSockets()
    {
        constexpr uint64_t imsi = 1;
        constexpr uint16_t rnti = 9;
        constexpr uint8_t qfi = 1;
        constexpr uint32_t teid = 202;

        GnbS1uHandoverTestS1SapUser s1SapUser;
        GnbS1uHandoverTestS1apSapMme s1apSapMme;
        std::vector<NrDlRxRecord> dlRecords;
        std::vector<std::vector<SgwUlRxRecord>> ulRecordsPerGw;
        uint32_t rxFromS1uCount = 0;
        Ipv4Address finalGnbIp;
        Ipv4Address finalSgwIp;
        Ipv4Address expectedGw3GnbIp;
        Ipv4Address expectedGw3SgwIp;

        {
            GnbAppCleanupGuard cleanup;
            IsolatedS1uHarness h = BuildIsolatedHarness(3,
                                                        MilliSeconds(10),
                                                        21,
                                                        &s1SapUser,
                                                        &s1apSapMme,
                                                        imsi,
                                                        rnti,
                                                        qfi,
                                                        teid,
                                                        &dlRecords,
                                                        &ulRecordsPerGw,
                                                        &cleanup);
            expectedGw3GnbIp = h.gnbGwIps[2];
            expectedGw3SgwIp = h.sgwGwIps[2];

            Ptr<Socket> gnbGw1Sock = CreateBoundGtpuSocket(h.gnbNode, h.gnbGwIps[0]);
            Ptr<Socket> gnbGw2Sock = CreateBoundGtpuSocket(h.gnbNode, h.gnbGwIps[1]);
            Ptr<Socket> gnbGw3Sock = CreateBoundGtpuSocket(h.gnbNode, h.gnbGwIps[2]);
            h.gnbApp->AddS1Interface(gnbGw1Sock, h.gnbGwIps[0], h.sgwGwIps[0]);
            h.gnbApp->TraceConnectWithoutContext(
                "RxFromS1u",
                MakeBoundCallback(+[](uint32_t* c, Ptr<Packet>) { ++(*c); }, &rxFromS1uCount));

            // t = 1ms: valid DL on GW1 (0xD1)
            Simulator::Schedule(MilliSeconds(1), [&, h]() {
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 100, 0xD1),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
            });

            // t = 20ms: in-flight DL on GW1 (0xE1, arrives t = 30ms)
            Simulator::Schedule(MilliSeconds(20), [&, h]() {
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 111, 0xE1),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
            });

            // t = 25ms: handover GW1 -> GW2
            Simulator::Schedule(MilliSeconds(25), [&, h, gnbGw2Sock]() {
                h.gnbApp->UpdateS1uEndpoint(gnbGw2Sock, h.gnbGwIps[1], h.sgwGwIps[1]);
            });

            // t = 35ms: valid DL on GW2 (0xD2, arrives t = 45ms)
            Simulator::Schedule(MilliSeconds(35), [&, h]() {
                h.sgwGwSockets[1]->SendTo(CreateDlGtpuPacket(teid, qfi, 120, 0xD2),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[1], kGtpuPort));
            });

            // t = 50ms: in-flight DL on GW2 (0xE2) + late straggler on GW1 (0xE3)
            Simulator::Schedule(MilliSeconds(50), [&, h]() {
                h.sgwGwSockets[1]->SendTo(CreateDlGtpuPacket(teid, qfi, 111, 0xE2),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[1], kGtpuPort));
                h.sgwGwSockets[0]->SendTo(CreateDlGtpuPacket(teid, qfi, 111, 0xE3),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[0], kGtpuPort));
            });

            // t = 55ms: handover GW2 -> GW3
            Simulator::Schedule(MilliSeconds(55), [&, h, gnbGw3Sock]() {
                h.gnbApp->UpdateS1uEndpoint(gnbGw3Sock, h.gnbGwIps[2], h.sgwGwIps[2]);
                finalGnbIp = h.gnbApp->GetGnbS1uAddress();
                finalSgwIp = h.gnbApp->GetSgwS1uAddress();
            });

            // t = 65ms: valid DL on GW3 (0xD3) + UL from UE (0x33)
            Simulator::Schedule(MilliSeconds(65), [&, h]() {
                h.sgwGwSockets[2]->SendTo(CreateDlGtpuPacket(teid, qfi, 140, 0xD3),
                                          0,
                                          InetSocketAddress(h.gnbGwIps[2], kGtpuPort));
                h.ueNrSocket->Send(CreateUlNrPacket(rnti, qfi, 84, 0x33));
            });

            Simulator::Stop(MilliSeconds(95));
            Simulator::Run();
        }

        NS_TEST_EXPECT_MSG_EQ(finalGnbIp,
                              expectedGw3GnbIp,
                              "Final gNB S1-U address must match GW3");
        NS_TEST_EXPECT_MSG_EQ(finalSgwIp,
                              expectedGw3SgwIp,
                              "Final SGW S1-U address must match GW3");
        NS_TEST_EXPECT_MSG_EQ(rxFromS1uCount,
                              3u,
                              "Only valid GW1, GW2, and GW3 DL packets must fire RxFromS1u");
        NS_TEST_ASSERT_MSG_EQ(dlRecords.size(),
                              3u,
                              "NR socket must receive only active-gateway DL packets (D1, D2, D3)");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[0].marker, 0xD1u, "GW1 active DL marker mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[1].marker, 0xD2u, "GW2 active DL marker mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlRecords[2].marker, 0xD3u, "GW3 active DL marker mismatch");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[0].size(), 0u, "GW1 must receive no post-GW3 UL");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[1].size(), 0u, "GW2 must receive no post-GW3 UL");
        NS_TEST_ASSERT_MSG_EQ(ulRecordsPerGw[2].size(), 1u, "GW3 must receive post-GW3 UL");
        NS_TEST_EXPECT_MSG_EQ(ulRecordsPerGw[2][0].marker, 0x33u, "GW3 UL marker mismatch");
    }

    /**
     * @brief Sub-test 4: End-to-end regenerative LEO gNB with NrPointToPointEpcHelper and live
     *        bidirectional UDP traffic surviving mid-flight GW1 -> GW2 gateway handover.
     */
    void VerifyEndToEndRegenerativeGatewayHandoverWithLiveTraffic()
    {
        const Time hoTime = MilliSeconds(400);
        const Time simStop = MilliSeconds(750);

        uint32_t gw1GnbPhyRxPostHo = 0;
        uint32_t gw2GnbPhyRx = 0;
        uint32_t gw2SgwPhyRx = 0;
        uint64_t dlRxAtHo = 0;
        uint64_t dlRxEnd = 0;
        uint64_t ulRxAtHo = 0;
        uint64_t ulRxEnd = 0;
        Ipv4Address gnbIpAfterHo;
        Ipv4Address sgwIpAfterHo;
        Ipv4Address expectedGw2GnbIp;
        Ipv4Address expectedGw2SgwIp;

        {
            GnbAppCleanupGuard cleanup;

            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(1);
            Ptr<GeocentricConstantPositionMobilityModel> satMob =
                CreateObject<GeocentricConstantPositionMobilityModel>();
            satMob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
            satNodes.Get(0)->AggregateObject(satMob);

            NodeContainer ueNodes;
            ueNodes.Create(1);
            Ptr<GeocentricConstantPositionMobilityModel> ueMob =
                CreateObject<GeocentricConstantPositionMobilityModel>();
            ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            ueNodes.Get(0)->AggregateObject(ueMob);

            Ptr<ConstantSpeedPropagationDelayModel> uuDelay =
                CreateObject<ConstantSpeedPropagationDelayModel>();
            const Time maxOneWay = uuDelay->GetDelay(satMob, ueMob);
            const uint32_t kOffset =
                NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(maxOneWay * 4, MilliSeconds(1), 6);

            CcBwpCreator ccBwpCreator;
            OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
                CcBwpCreator::SimpleOperationBandConf(2.0e9, 10e6, 1));
            OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
                CcBwpCreator::SimpleOperationBandConf(1.9e9, 10e6, 1));

            Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
            chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
            chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
            chHelper->SetPropagationDelayModel(uuDelay);
            chHelper->AssignChannelsToBands({bandDl, bandUl});
            auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

            Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
            epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(15)));
            Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
            bfHelper->SetAttribute("BeamformingMethod",
                                   TypeIdValue(DirectPathBeamforming::GetTypeId()));

            Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
            nrHelper->SetEpcHelper(epcHelper);
            nrHelper->SetBeamformingHelper(bfHelper);
            nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
            nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
            nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffset + 32));
            nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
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
            gnbDev->GetPhy(0)->SetAttribute("Pattern",
                                            StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
            gnbDev->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
            gnbDev->GetPhy(0)->SetTxPower(46.0);
            gnbDev->GetPhy(1)->SetAttribute("Numerology", UintegerValue(0));
            gnbDev->GetPhy(1)->SetAttribute("Pattern",
                                            StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
            gnbDev->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
            ueDev->GetPhy(0)->SetTxPower(45.0);
            ueDev->GetPhy(1)->SetTxPower(45.0);

            Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
            ueTa->SetUeMobility(ueMob);
            ueTa->SetSatelliteMobility(satMob);
            ueTa->SetPropagationDelayModel(uuDelay);
            ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);
            ueDev->GetPhy(1)->SetNtnTimingAdvance(ueTa);

            Ptr<Node> gnbNode = satNodes.Get(0);
            Ptr<Node> sgwNode = epcHelper->GetSgwNode();

            Ptr<NrEpcGnbApplication> gnbApp;
            for (uint32_t i = 0; i < gnbNode->GetNApplications(); ++i)
            {
                gnbApp = DynamicCast<NrEpcGnbApplication>(gnbNode->GetApplication(i));
                if (gnbApp)
                {
                    break;
                }
            }
            NS_TEST_ASSERT_MSG_NE(gnbApp, nullptr, "gNB node must host NrEpcGnbApplication");

            Ptr<NrEpcSgwApplication> sgwApp;
            for (uint32_t i = 0; i < sgwNode->GetNApplications(); ++i)
            {
                sgwApp = DynamicCast<NrEpcSgwApplication>(sgwNode->GetApplication(i));
                if (sgwApp)
                {
                    break;
                }
            }
            NS_TEST_ASSERT_MSG_NE(sgwApp, nullptr, "SGW node must host NrEpcSgwApplication");

            // Locate the original GW1 P2P device on gNB matching origGnbIp.
            const Ipv4Address origGnbIp = gnbApp->GetGnbS1uAddress();
            Ptr<Ipv4> gnbIpv4 = gnbNode->GetObject<Ipv4>();
            Ptr<PointToPointNetDevice> gw1GnbDev;
            for (uint32_t d = 0; d < gnbNode->GetNDevices(); ++d)
            {
                Ptr<PointToPointNetDevice> p2pDev =
                    DynamicCast<PointToPointNetDevice>(gnbNode->GetDevice(d));
                if (!p2pDev)
                {
                    continue;
                }
                const int32_t ifIdx = gnbIpv4->GetInterfaceForDevice(p2pDev);
                if (ifIdx >= 0 && gnbIpv4->GetAddress(ifIdx, 0).GetLocal() == origGnbIp)
                {
                    gw1GnbDev = p2pDev;
                    break;
                }
            }
            NS_TEST_ASSERT_MSG_NE(gw1GnbDev, nullptr, "GW1 P2P NetDevice on gNB must be found");

            // Install a second 15ms P2P feeder link (GW2) between SGW and regenerative gNB.
            PointToPointHelper gw2P2p;
            gw2P2p.SetDeviceAttribute("DataRate", StringValue("10Gb/s"));
            gw2P2p.SetDeviceAttribute("Mtu", UintegerValue(2500));
            gw2P2p.SetChannelAttribute("Delay", TimeValue(MilliSeconds(15)));
            NetDeviceContainer gw2Devs = gw2P2p.Install(sgwNode, gnbNode);

            Ipv4AddressHelper gw2IpHelper;
            gw2IpHelper.SetBase("10.99.0.0", "255.255.255.0");
            Ipv4InterfaceContainer gw2Ifaces = gw2IpHelper.Assign(gw2Devs);
            const Ipv4Address gw2SgwIp = gw2Ifaces.GetAddress(0);
            const Ipv4Address gw2GnbIp = gw2Ifaces.GetAddress(1);
            expectedGw2SgwIp = gw2SgwIp;
            expectedGw2GnbIp = gw2GnbIp;

            Ptr<PointToPointNetDevice> gw2SgwDev =
                DynamicCast<PointToPointNetDevice>(gw2Devs.Get(0));
            Ptr<PointToPointNetDevice> gw2GnbDev =
                DynamicCast<PointToPointNetDevice>(gw2Devs.Get(1));

            gw1GnbDev->TraceConnectWithoutContext(
                "PhyRxEnd",
                MakeBoundCallback(
                    +[](std::pair<uint32_t*, Time> ctx, Ptr<const Packet>) {
                        if (Simulator::Now() > ctx.second)
                        {
                            ++(*ctx.first);
                        }
                    },
                    std::make_pair(&gw1GnbPhyRxPostHo, hoTime)));
            gw2GnbDev->TraceConnectWithoutContext(
                "PhyRxEnd",
                MakeBoundCallback(+[](uint32_t* c, Ptr<const Packet>) { ++(*c); }, &gw2GnbPhyRx));
            gw2SgwDev->TraceConnectWithoutContext(
                "PhyRxEnd",
                MakeBoundCallback(+[](uint32_t* c, Ptr<const Packet>) { ++(*c); }, &gw2SgwPhyRx));

            auto [remoteHost, remoteHostAddr] =
                epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
            InternetStackHelper internet;
            internet.Install(ueNodes);
            auto ueIp = epcHelper->AssignUeIpv4Address(ueDevs);
            Ipv4StaticRoutingHelper routingHelper;
            Ptr<Ipv4StaticRouting> ueRouting =
                routingHelper.GetStaticRouting(ueNodes.Get(0)->GetObject<Ipv4>());
            ueRouting->SetDefaultRoute(epcHelper->GetUeDefaultGatewayAddress(), 1);

            nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));
            const uint16_t cellId = gnbDev->GetCellId();

            // Continuous DL stream (4ms interval across 15ms S1-U link => ~3-4 packets in flight)
            constexpr uint16_t dlPort = 9501;
            PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), dlPort));
            auto dlSinkApps = dlSinkHelper.Install(ueNodes.Get(0));
            dlSinkApps.Start(MilliSeconds(100));
            dlSinkApps.Stop(simStop);
            Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));

            UdpClientHelper dlClient(ueIp.GetAddress(0), dlPort);
            dlClient.SetAttribute("MaxPackets", UintegerValue(300));
            dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(4)));
            dlClient.SetAttribute("PacketSize", UintegerValue(300));
            auto dlClientApps = dlClient.Install(remoteHost);
            dlClientApps.Start(MilliSeconds(150));
            dlClientApps.Stop(MilliSeconds(700));

            // Continuous UL stream verifying post-handover UL switch to GW2
            constexpr uint16_t ulPort = 9502;
            PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            auto ulSinkApps = ulSinkHelper.Install(remoteHost);
            ulSinkApps.Start(MilliSeconds(100));
            ulSinkApps.Stop(simStop);
            Ptr<PacketSink> ulSink = DynamicCast<PacketSink>(ulSinkApps.Get(0));

            UdpClientHelper ulClient(remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(120));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            ulClient.SetAttribute("PacketSize", UintegerValue(200));
            auto ulClientApps = ulClient.Install(ueNodes.Get(0));
            ulClientApps.Start(MilliSeconds(150));
            ulClientApps.Stop(MilliSeconds(700));

            // Mid-flight GW1 -> GW2 S1-U gateway handover while GW1 carries live in-flight DL
            Simulator::Schedule(
                hoTime,
                [&, gnbNode, gnbApp, sgwApp, cellId, gw2GnbIp, gw2SgwIp, dlSink, ulSink]() {
                    dlRxAtHo = dlSink->GetTotalRx();
                    ulRxAtHo = ulSink->GetTotalRx();
                    Ptr<Socket> gw2S1uSocket = CreateBoundGtpuSocket(gnbNode, gw2GnbIp);
                    gnbApp->UpdateS1uEndpoint(gw2S1uSocket, gw2GnbIp, gw2SgwIp);
                    sgwApp->UpdateGnbS1uAddress(cellId, gw2GnbIp, gw2SgwIp);
                    gnbIpAfterHo = gnbApp->GetGnbS1uAddress();
                    sgwIpAfterHo = gnbApp->GetSgwS1uAddress();
                });

            Simulator::Stop(simStop);
            Simulator::Run();

            dlRxEnd = dlSink->GetTotalRx();
            ulRxEnd = ulSink->GetTotalRx();
        }

        NS_TEST_EXPECT_MSG_EQ(gnbIpAfterHo,
                              expectedGw2GnbIp,
                              "End-to-end gNB S1-U IP must switch to GW2");
        NS_TEST_EXPECT_MSG_EQ(sgwIpAfterHo,
                              expectedGw2SgwIp,
                              "End-to-end SGW S1-U IP must switch to GW2");
        NS_TEST_EXPECT_MSG_GT(gw1GnbPhyRxPostHo,
                              0u,
                              "At least one in-flight DL GTP-U packet must arrive on old GW1 "
                              "after UpdateS1uEndpoint without crashing");
        NS_TEST_EXPECT_MSG_GT(dlRxAtHo, 0u, "UE must receive DL UDP bytes over GW1 before HO");
        NS_TEST_EXPECT_MSG_GT(ulRxAtHo,
                              0u,
                              "RemoteHost must receive UL UDP bytes over GW1 before HO");
        NS_TEST_EXPECT_MSG_GT(dlRxEnd,
                              dlRxAtHo + 3000u,
                              "UE must continue receiving DL UDP bytes over GW2 after HO");
        NS_TEST_EXPECT_MSG_GT(ulRxEnd,
                              ulRxAtHo + 1000u,
                              "RemoteHost must continue receiving UL UDP bytes over GW2 after HO");
        NS_TEST_EXPECT_MSG_GT(gw2GnbPhyRx,
                              0u,
                              "Post-HO DL GTP-U traffic must physically traverse GW2 link");
        NS_TEST_EXPECT_MSG_GT(gw2SgwPhyRx,
                              0u,
                              "Post-HO UL GTP-U traffic must physically traverse GW2 link");
    }

    void DoRun() override
    {
        VerifyNullAndSameSocketUpdateS1uEndpointSemantics();
        VerifyInFlightDlPacketOnOldSocketSurvivesGatewayHandover();
        VerifySequentialMultiGatewayHandoversDetachAllOldSockets();
        VerifyEndToEndRegenerativeGatewayHandoverWithLiveTraffic();
    }
};

/**
 * @ingroup tests
 * @brief Verify NrNtnHelper creates isolated per-channel PropagationLossModel and
 *        SpectrumTransmitFilter chains across DL and UL SpectrumChannels without corrupting
 *        intrusive m_next pointers or replacing DL pathloss with UL pathloss
 *        (3GPP TR 38.811 Sec. 6.6.1-6.6.4).
 */
class NrNtnHelperChannelChainIsolationTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnHelperChannelChainIsolationTestCase()
        : TestCase("NrNtnHelper DL and UL PropagationLossModel and SpectrumTransmitFilter "
                   "chain isolation")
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
     * Per-channel live SpectrumChannel Gain trace audit accumulator.
     */
    struct GainAuditState
    {
        uint32_t samples{0};   ///< Number of Gain trace invocations recorded
        double maxAbsErrDb{0}; ///< Maximum absolute error vs 3GPP/ITU-R reference [dB]
        double sumLossDb{0};   ///< Accumulated observed propagation loss [dB]
    };

    /**
     * Walk an intrusive SpectrumTransmitFilter m_next chain with cycle detection.
     *
     * @param head Head of the transmit filter chain.
     * @param hasCycle Set to true if a cycle or excessive length is detected.
     * @return Ordered list of filter nodes visited from head to tail.
     */
    static std::vector<Ptr<const SpectrumTransmitFilter>> CollectFilterChain(
        Ptr<const SpectrumTransmitFilter> head,
        bool& hasCycle)
    {
        hasCycle = false;
        std::vector<Ptr<const SpectrumTransmitFilter>> chain;
        std::set<const SpectrumTransmitFilter*> seen;
        constexpr std::size_t maxHops = 32;
        for (Ptr<const SpectrumTransmitFilter> cur = head; cur; cur = cur->GetNext())
        {
            if (seen.contains(PeekPointer(cur)) || chain.size() >= maxHops)
            {
                hasCycle = true;
                break;
            }
            seen.insert(PeekPointer(cur));
            chain.push_back(cur);
        }
        return chain;
    }

    /**
     * Walk an intrusive PropagationLossModel m_next chain with cycle detection.
     *
     * @param head Head of the propagation loss model chain.
     * @param hasCycle Set to true if a cycle or excessive length is detected.
     * @return Ordered list of loss model nodes visited from head to tail.
     */
    static std::vector<Ptr<PropagationLossModel>> CollectLossChain(Ptr<PropagationLossModel> head,
                                                                   bool& hasCycle)
    {
        hasCycle = false;
        std::vector<Ptr<PropagationLossModel>> chain;
        std::set<const PropagationLossModel*> seen;
        constexpr std::size_t maxHops = 32;
        for (Ptr<PropagationLossModel> cur = head; cur; cur = cur->GetNext())
        {
            if (seen.contains(PeekPointer(cur)) || chain.size() >= maxHops)
            {
                hasCycle = true;
                break;
            }
            seen.insert(PeekPointer(cur));
            chain.push_back(cur);
        }
        return chain;
    }

    /**
     * Verify DL and UL SpectrumChannels have completely disjoint, acyclic transmit filter chains
     * with per-channel AerospaceVisibilityFilter and preserved NrCsiRsFilter instances.
     *
     * @param chDl Downlink SpectrumChannel.
     * @param chUl Uplink SpectrumChannel.
     * @param expectedMinElevDeg Expected minimum elevation cutoff [deg].
     * @param expectedMaxSlantRangeM Expected maximum slant range cutoff [m].
     * @param dlVisOut Output pointer to the DL AerospaceVisibilityFilter.
     * @param ulVisOut Output pointer to the UL AerospaceVisibilityFilter.
     * @param dlCsiRsOut Output pointer to the DL NrCsiRsFilter.
     * @param ulCsiRsOut Output pointer to the UL NrCsiRsFilter.
     */
    void VerifyDisjointTransmitFilterChains(Ptr<SpectrumChannel> chDl,
                                            Ptr<SpectrumChannel> chUl,
                                            double expectedMinElevDeg,
                                            double expectedMaxSlantRangeM,
                                            Ptr<AerospaceVisibilityFilter>& dlVisOut,
                                            Ptr<AerospaceVisibilityFilter>& ulVisOut,
                                            Ptr<const NrCsiRsFilter>& dlCsiRsOut,
                                            Ptr<const NrCsiRsFilter>& ulCsiRsOut)
    {
        dlVisOut = nullptr;
        ulVisOut = nullptr;
        dlCsiRsOut = nullptr;
        ulCsiRsOut = nullptr;

        NS_TEST_ASSERT_MSG_NE(chDl, nullptr, "DL SpectrumChannel must exist");
        NS_TEST_ASSERT_MSG_NE(chUl, nullptr, "UL SpectrumChannel must exist");
        NS_TEST_ASSERT_MSG_NE(chDl, chUl, "DL and UL must use distinct SpectrumChannels");

        bool dlCycle = false;
        bool ulCycle = false;
        auto dlChain = CollectFilterChain(chDl->GetSpectrumTransmitFilter(), dlCycle);
        auto ulChain = CollectFilterChain(chUl->GetSpectrumTransmitFilter(), ulCycle);

        NS_TEST_EXPECT_MSG_EQ(dlCycle,
                              false,
                              "DL SpectrumTransmitFilter chain must be acyclic");
        NS_TEST_EXPECT_MSG_EQ(ulCycle,
                              false,
                              "UL SpectrumTransmitFilter chain must be acyclic");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(dlChain.size(),
                                    2u,
                                    "DL SpectrumTransmitFilter chain must retain both "
                                    "AerospaceVisibilityFilter and NrCsiRsFilter");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(ulChain.size(),
                                    2u,
                                    "UL SpectrumTransmitFilter chain must retain both "
                                    "AerospaceVisibilityFilter and NrCsiRsFilter");

        std::set<const SpectrumTransmitFilter*> dlPtrs;
        for (const auto& f : dlChain)
        {
            dlPtrs.insert(PeekPointer(f));
            if (auto vis = DynamicCast<const AerospaceVisibilityFilter>(f))
            {
                dlVisOut = ConstCast<AerospaceVisibilityFilter>(vis);
            }
            if (auto csi = DynamicCast<const NrCsiRsFilter>(f))
            {
                dlCsiRsOut = csi;
            }
        }

        uint32_t sharedFilterNodes = 0;
        for (const auto& f : ulChain)
        {
            if (dlPtrs.contains(PeekPointer(f)))
            {
                ++sharedFilterNodes;
            }
            if (auto vis = DynamicCast<const AerospaceVisibilityFilter>(f))
            {
                ulVisOut = ConstCast<AerospaceVisibilityFilter>(vis);
            }
            if (auto csi = DynamicCast<const NrCsiRsFilter>(f))
            {
                ulCsiRsOut = csi;
            }
        }

        NS_TEST_EXPECT_MSG_EQ(sharedFilterNodes,
                              0u,
                              "DL and UL SpectrumTransmitFilter chains must not share any "
                              "filter instances across intrusive m_next lists");
        NS_TEST_ASSERT_MSG_NE(dlVisOut,
                              nullptr,
                              "DL SpectrumChannel must contain an AerospaceVisibilityFilter");
        NS_TEST_ASSERT_MSG_NE(ulVisOut,
                              nullptr,
                              "UL SpectrumChannel must contain an AerospaceVisibilityFilter");
        NS_TEST_EXPECT_MSG_NE(dlVisOut,
                              ulVisOut,
                              "DL and UL SpectrumChannels must have distinct "
                              "AerospaceVisibilityFilter instances");
        NS_TEST_ASSERT_MSG_NE(dlCsiRsOut,
                              nullptr,
                              "DL SpectrumChannel must preserve its NrCsiRsFilter");
        NS_TEST_ASSERT_MSG_NE(ulCsiRsOut,
                              nullptr,
                              "UL SpectrumChannel must preserve its NrCsiRsFilter");
        NS_TEST_EXPECT_MSG_NE(dlCsiRsOut,
                              ulCsiRsOut,
                              "DL and UL SpectrumChannels must preserve distinct "
                              "NrCsiRsFilter instances (DL m_next must not be overwritten by UL)");

        NS_TEST_EXPECT_MSG_EQ_TOL(dlVisOut->GetMinElevationDeg(),
                                  expectedMinElevDeg,
                                  1e-9,
                                  "DL AerospaceVisibilityFilter MinElevationDeg mismatch");
        NS_TEST_EXPECT_MSG_EQ_TOL(ulVisOut->GetMinElevationDeg(),
                                  expectedMinElevDeg,
                                  1e-9,
                                  "UL AerospaceVisibilityFilter MinElevationDeg mismatch");
        NS_TEST_EXPECT_MSG_EQ_TOL(dlVisOut->GetMaxSlantRangeM(),
                                  expectedMaxSlantRangeM,
                                  1e-3,
                                  "DL AerospaceVisibilityFilter MaxSlantRangeM mismatch");
        NS_TEST_EXPECT_MSG_EQ_TOL(ulVisOut->GetMaxSlantRangeM(),
                                  expectedMaxSlantRangeM,
                                  1e-3,
                                  "UL AerospaceVisibilityFilter MaxSlantRangeM mismatch");
    }

    /**
     * Verify DL and UL SpectrumChannels have completely disjoint, acyclic PropagationLossModel
     * chains containing per-channel AerospaceImpairmentPropagationLossModel and
     * ThreeGppNTNPropagationLossModel instances.
     *
     * @param chDl Downlink SpectrumChannel.
     * @param chUl Uplink SpectrumChannel.
     * @param dlImpOut Output pointer to the DL AerospaceImpairmentPropagationLossModel.
     * @param ulImpOut Output pointer to the UL AerospaceImpairmentPropagationLossModel.
     * @param dl3gppOut Output pointer to the DL ThreeGppNTNPropagationLossModel.
     * @param ul3gppOut Output pointer to the UL ThreeGppNTNPropagationLossModel.
     */
    void VerifyDisjointImpairedLossChains(Ptr<SpectrumChannel> chDl,
                                          Ptr<SpectrumChannel> chUl,
                                          Ptr<AerospaceImpairmentPropagationLossModel>& dlImpOut,
                                          Ptr<AerospaceImpairmentPropagationLossModel>& ulImpOut,
                                          Ptr<ThreeGppNTNPropagationLossModel>& dl3gppOut,
                                          Ptr<ThreeGppNTNPropagationLossModel>& ul3gppOut)
    {
        dlImpOut = nullptr;
        ulImpOut = nullptr;
        dl3gppOut = nullptr;
        ul3gppOut = nullptr;

        bool dlCycle = false;
        bool ulCycle = false;
        auto dlChain = CollectLossChain(chDl->GetPropagationLossModel(), dlCycle);
        auto ulChain = CollectLossChain(chUl->GetPropagationLossModel(), ulCycle);

        NS_TEST_EXPECT_MSG_EQ(dlCycle, false, "DL PropagationLossModel chain must be acyclic");
        NS_TEST_EXPECT_MSG_EQ(ulCycle, false, "UL PropagationLossModel chain must be acyclic");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(dlChain.size(),
                                    2u,
                                    "DL PropagationLossModel chain must contain both impairment "
                                    "and 3GPP NTN pathloss models");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(ulChain.size(),
                                    2u,
                                    "UL PropagationLossModel chain must contain both impairment "
                                    "and 3GPP NTN pathloss models");

        std::set<const PropagationLossModel*> dlPtrs;
        for (const auto& m : dlChain)
        {
            dlPtrs.insert(PeekPointer(m));
            if (auto imp = DynamicCast<AerospaceImpairmentPropagationLossModel>(m))
            {
                dlImpOut = imp;
            }
            if (auto tg = DynamicCast<ThreeGppNTNPropagationLossModel>(m))
            {
                dl3gppOut = tg;
            }
        }

        uint32_t sharedLossNodes = 0;
        for (const auto& m : ulChain)
        {
            if (dlPtrs.contains(PeekPointer(m)))
            {
                ++sharedLossNodes;
            }
            if (auto imp = DynamicCast<AerospaceImpairmentPropagationLossModel>(m))
            {
                ulImpOut = imp;
            }
            if (auto tg = DynamicCast<ThreeGppNTNPropagationLossModel>(m))
            {
                ul3gppOut = tg;
            }
        }

        NS_TEST_EXPECT_MSG_EQ(sharedLossNodes,
                              0u,
                              "DL and UL PropagationLossModel chains must not share any loss "
                              "model instances across intrusive m_next lists");
        NS_TEST_ASSERT_MSG_NE(dlImpOut,
                              nullptr,
                              "DL SpectrumChannel must contain an "
                              "AerospaceImpairmentPropagationLossModel");
        NS_TEST_ASSERT_MSG_NE(ulImpOut,
                              nullptr,
                              "UL SpectrumChannel must contain an "
                              "AerospaceImpairmentPropagationLossModel");
        NS_TEST_EXPECT_MSG_NE(dlImpOut,
                              ulImpOut,
                              "DL and UL SpectrumChannels must have distinct "
                              "AerospaceImpairmentPropagationLossModel instances");
        NS_TEST_ASSERT_MSG_NE(dl3gppOut,
                              nullptr,
                              "DL SpectrumChannel must retain its "
                              "ThreeGppNTNPropagationLossModel");
        NS_TEST_ASSERT_MSG_NE(ul3gppOut,
                              nullptr,
                              "UL SpectrumChannel must retain its "
                              "ThreeGppNTNPropagationLossModel");
        NS_TEST_EXPECT_MSG_NE(dl3gppOut,
                              ul3gppOut,
                              "DL and UL SpectrumChannels must retain distinct "
                              "ThreeGppNTNPropagationLossModel instances");
        NS_TEST_ASSERT_MSG_NE(dl3gppOut->GetChannelConditionModel(),
                              nullptr,
                              "DL 3GPP pathloss model must retain its ChannelConditionModel");
        NS_TEST_ASSERT_MSG_NE(ul3gppOut->GetChannelConditionModel(),
                              nullptr,
                              "UL 3GPP pathloss model must retain its ChannelConditionModel");
        NS_TEST_EXPECT_MSG_NE(dl3gppOut->GetChannelConditionModel(),
                              ul3gppOut->GetChannelConditionModel(),
                              "DL and UL 3GPP pathloss models must not alias the same "
                              "ChannelConditionModel");
    }

    /**
     * Sub-test 1: Clear-sky mode still attaches AerospaceVisibilityFilter to DL and UL channels;
     * verify distinct filter chains, preserved per-channel NrCsiRsFilter, counter/attribute
     * isolation, and Dispose() isolation.
     */
    void VerifyClearSkyTransmitFilterChainIsolation()
    {
        SimDestroyGuard simGuard;
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<AerospaceSgp4MobilityModel> satMob = CreateObject<AerospaceSgp4MobilityModel>();
        satMob->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
        satNodes.Get(0)->AggregateObject(satMob);
        const Vector satGeo = satMob->GetGeographicPosition();

        NodeContainer ueNodes;
        ueNodes.Create(2);
        // UE 0 at nadir (elevation ~90 deg >= 25 deg), UE 1 at ~15 deg central angle (~11 deg < 25)
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        Ptr<GeocentricEcefMobilityModel> ue1Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue1Mob->SetGeographicPosition(Vector(std::clamp(satGeo.x + 15.0, -89.0, 89.0),
                                             satGeo.y,
                                             0.0));
        ueNodes.Get(1)->AggregateObject(ue1Mob);

        const double ue0Elev = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
            aerospace::GetEcefPosition(ue0Mob),
            aerospace::GetEcefPosition(satMob));
        const double ue1Elev = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
            aerospace::GetEcefPosition(ue1Mob),
            aerospace::GetEcefPosition(satMob));
        NS_TEST_ASSERT_MSG_GT(ue0Elev, 80.0, "Nadir UE 0 must be well above 25 deg cutoff");
        NS_TEST_ASSERT_MSG_LT(ue1Elev, 25.0, "Low-elevation UE 1 must be below 25 deg cutoff");

        const double customMinElevDeg = 25.0;
        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetMinElevationDeg(customMinElevDeg);
        helper->SetRainRateMmHr(0.0);
        helper->SetBuildingEntryLossEnabled(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
        NS_TEST_EXPECT_MSG_NE(res.visibilityFilter,
                              nullptr,
                              "NrNtnScenarioResult::visibilityFilter must be populated");
        NS_TEST_EXPECT_MSG_EQ(res.impairmentModel,
                              nullptr,
                              "Clear-sky outdoor scenario must not create impairmentModel");

        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrUeNetDevice> ue1 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(1));
        Ptr<SpectrumChannel> chDl = res.bandDl.m_cc.at(0)->m_bwp.at(0)->GetChannel();
        Ptr<SpectrumChannel> chUl = res.bandUl.m_cc.at(0)->m_bwp.at(0)->GetChannel();
        NS_TEST_EXPECT_MSG_EQ(chDl,
                              gnb->GetPhy(0)->GetSpectrumPhy()->GetSpectrumChannel(),
                              "gNB BWP 0 must attach to DL SpectrumChannel");
        NS_TEST_EXPECT_MSG_EQ(chUl,
                              gnb->GetPhy(1)->GetSpectrumPhy()->GetSpectrumChannel(),
                              "gNB BWP 1 must attach to UL SpectrumChannel");

        const double expectedMaxRangeM =
            NrNtnTerminalPresets::ComputeMaxSlantRangeM(600.0, 0.0) * 1.2;
        Ptr<AerospaceVisibilityFilter> dlVis;
        Ptr<AerospaceVisibilityFilter> ulVis;
        Ptr<const NrCsiRsFilter> dlCsiRs;
        Ptr<const NrCsiRsFilter> ulCsiRs;
        VerifyDisjointTransmitFilterChains(chDl,
                                           chUl,
                                           customMinElevDeg,
                                           expectedMaxRangeM,
                                           dlVis,
                                           ulVis,
                                           dlCsiRs,
                                           ulCsiRs);

        // Clear-sky propagation loss models must remain single-node, distinct, at DL/UL frequencies.
        auto dl3gpp = DynamicCast<ThreeGppNTNRuralPropagationLossModel>(
            chDl->GetPropagationLossModel());
        auto ul3gpp = DynamicCast<ThreeGppNTNRuralPropagationLossModel>(
            chUl->GetPropagationLossModel());
        NS_TEST_ASSERT_MSG_NE(dl3gpp,
                              nullptr,
                              "Clear-sky DL channel must have ThreeGppNTNRuralPropagationLossModel");
        NS_TEST_ASSERT_MSG_NE(ul3gpp,
                              nullptr,
                              "Clear-sky UL channel must have ThreeGppNTNRuralPropagationLossModel");
        NS_TEST_EXPECT_MSG_NE(dl3gpp, ul3gpp, "Clear-sky DL/UL pathloss models must be distinct");
        NS_TEST_EXPECT_MSG_EQ(dl3gpp->GetNext(),
                              nullptr,
                              "Clear-sky DL pathloss must have no chained impairment");
        NS_TEST_EXPECT_MSG_EQ(ul3gpp->GetNext(),
                              nullptr,
                              "Clear-sky UL pathloss must have no chained impairment");
        NS_TEST_EXPECT_MSG_EQ_TOL(dl3gpp->GetFrequency(),
                                  2.0e9,
                                  1.0,
                                  "Clear-sky DL 3GPP pathloss frequency must be 2.0 GHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(ul3gpp->GetFrequency(),
                                  1.9e9,
                                  1.0,
                                  "Clear-sky UL 3GPP pathloss frequency must be 1.9 GHz");

        // Verify per-channel filter execution, counter isolation, and downstream NrCsiRsFilter.
        dlVis->ResetStats();
        ulVis->ResetStats();

        Ptr<SpectrumSignalParameters> dlSig = Create<SpectrumSignalParameters>();
        dlSig->txPhy = gnb->GetPhy(0)->GetSpectrumPhy();
        NS_TEST_EXPECT_MSG_EQ(
            chDl->GetSpectrumTransmitFilter()->Filter(dlSig, ue0->GetPhy(0)->GetSpectrumPhy()),
            false,
            "Visible nadir UE 0 DL signal must pass DL transmit filter chain");
        NS_TEST_EXPECT_MSG_EQ(
            chDl->GetSpectrumTransmitFilter()->Filter(dlSig, ue1->GetPhy(0)->GetSpectrumPhy()),
            true,
            "Low-elevation UE 1 DL signal must be pruned by DL AerospaceVisibilityFilter");

        Ptr<NrSpectrumSignalParametersCsiRs> otherCellCsiRs =
            Create<NrSpectrumSignalParametersCsiRs>();
        otherCellCsiRs->txPhy = gnb->GetPhy(0)->GetSpectrumPhy();
        otherCellCsiRs->cellId = 9999;
        otherCellCsiRs->rnti = 9999;
        NS_TEST_EXPECT_MSG_EQ(
            chDl->GetSpectrumTransmitFilter()->Filter(otherCellCsiRs,
                                                      ue0->GetPhy(0)->GetSpectrumPhy()),
            true,
            "Mismatched-cell CSI-RS on visible DL link must still be filtered by downstream "
            "DL NrCsiRsFilter");

        NS_TEST_EXPECT_MSG_EQ(dlVis->GetPassedCount(),
                              2u,
                              "DL visibility filter must count 2 passed nadir evaluations");
        NS_TEST_EXPECT_MSG_EQ(dlVis->GetFilteredCount(),
                              1u,
                              "DL visibility filter must count 1 filtered low-elevation link");
        NS_TEST_EXPECT_MSG_EQ(ulVis->GetPassedCount(),
                              0u,
                              "DL filtering must not increment UL visibility filter passed count");
        NS_TEST_EXPECT_MSG_EQ(ulVis->GetFilteredCount(),
                              0u,
                              "DL filtering must not increment UL visibility filter filtered count");

        Ptr<SpectrumSignalParameters> ulSig = Create<SpectrumSignalParameters>();
        ulSig->txPhy = ue0->GetPhy(1)->GetSpectrumPhy();
        NS_TEST_EXPECT_MSG_EQ(
            chUl->GetSpectrumTransmitFilter()->Filter(ulSig, gnb->GetPhy(1)->GetSpectrumPhy()),
            false,
            "Visible nadir UE 0 UL signal must pass UL transmit filter chain");
        NS_TEST_EXPECT_MSG_EQ(ulVis->GetPassedCount(),
                              1u,
                              "UL visibility filter must count 1 passed evaluation");
        NS_TEST_EXPECT_MSG_EQ(dlVis->GetPassedCount(),
                              2u,
                              "UL filtering must not mutate DL visibility filter passed count");

        // Attribute mutation and Dispose() on DL filter must not corrupt UL filter chain.
        dlVis->SetMinElevationDeg(89.9);
        NS_TEST_EXPECT_MSG_EQ_TOL(ulVis->GetMinElevationDeg(),
                                  customMinElevDeg,
                                  1e-9,
                                  "Mutating DL visibility filter MinElevationDeg must not affect "
                                  "UL visibility filter");

        dlVis->Dispose();
        NS_TEST_EXPECT_MSG_EQ(ulVis->GetNext(),
                              Ptr<const SpectrumTransmitFilter>(ulCsiRs),
                              "Disposing DL visibility filter must not clear UL filter m_next");
        NS_TEST_EXPECT_MSG_EQ(
            chUl->GetSpectrumTransmitFilter()->Filter(ulSig, gnb->GetPhy(1)->GetSpectrumPhy()),
            false,
            "UL filter chain must remain operational after disposing DL filter");
    }

    /**
     * Sub-test 2: Ka-band VSAT (20 GHz DL / 30 GHz UL) with ITU-R P.618 rain attenuation
     * (3GPP TR 38.811 Sec. 6.6.1-6.6.4). Verifies DL pathloss is NOT replaced by 30 GHz UL
     * pathloss, UL impairment uses 30 GHz rather than 20 GHz, CalcRxPower matches exact
     * analytical 3GPP + ITU-R P.618 references, and mutating DL impairment does not affect UL.
     */
    void VerifyKaBandRainImpairmentChainIsolationAndPathloss()
    {
        SimDestroyGuard simGuard;
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<AerospaceSgp4MobilityModel> satMob = CreateObject<AerospaceSgp4MobilityModel>();
        satMob->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
        satNodes.Get(0)->AggregateObject(satMob);
        const Vector satGeo = satMob->GetGeographicPosition();

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        const double rainRateMmHr = 10.0;
        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_LEO);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetScenario("NTN-Rural");
        helper->SetCondition("LOS");
        helper->SetShadowingEnabled(false);
        helper->SetRainRateMmHr(rainRateMmHr);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
        NS_TEST_EXPECT_MSG_NE(res.visibilityFilter,
                              nullptr,
                              "NrNtnScenarioResult::visibilityFilter must be populated");
        NS_TEST_EXPECT_MSG_NE(res.impairmentModel,
                              nullptr,
                              "Rain-impaired scenario must populate impairmentModel");

        Ptr<SpectrumChannel> chDl = res.bandDl.m_cc.at(0)->m_bwp.at(0)->GetChannel();
        Ptr<SpectrumChannel> chUl = res.bandUl.m_cc.at(0)->m_bwp.at(0)->GetChannel();

        const double expectedMaxRangeM =
            NrNtnTerminalPresets::ComputeMaxSlantRangeM(600.0, 0.0) * 1.2;
        Ptr<AerospaceVisibilityFilter> dlVis;
        Ptr<AerospaceVisibilityFilter> ulVis;
        Ptr<const NrCsiRsFilter> dlCsiRs;
        Ptr<const NrCsiRsFilter> ulCsiRs;
        VerifyDisjointTransmitFilterChains(chDl,
                                           chUl,
                                           res.orbitPreset.minElevationDeg,
                                           expectedMaxRangeM,
                                           dlVis,
                                           ulVis,
                                           dlCsiRs,
                                           ulCsiRs);

        Ptr<AerospaceImpairmentPropagationLossModel> dlImp;
        Ptr<AerospaceImpairmentPropagationLossModel> ulImp;
        Ptr<ThreeGppNTNPropagationLossModel> dl3gpp;
        Ptr<ThreeGppNTNPropagationLossModel> ul3gpp;
        VerifyDisjointImpairedLossChains(chDl, chUl, dlImp, ulImp, dl3gpp, ul3gpp);

        // Verify 3GPP NTN pathloss carrier frequencies (DL = 20 GHz, UL = 30 GHz).
        NS_TEST_EXPECT_MSG_NE(DynamicCast<ThreeGppNTNRuralPropagationLossModel>(dl3gpp),
                              nullptr,
                              "DL 3GPP pathloss must be ThreeGppNTNRuralPropagationLossModel");
        NS_TEST_EXPECT_MSG_NE(DynamicCast<ThreeGppNTNRuralPropagationLossModel>(ul3gpp),
                              nullptr,
                              "UL 3GPP pathloss must be ThreeGppNTNRuralPropagationLossModel");
        NS_TEST_EXPECT_MSG_EQ_TOL(dl3gpp->GetFrequency(),
                                  20.0e9,
                                  1.0,
                                  "DL ThreeGppNTNPropagationLossModel must remain at 20 GHz "
                                  "(must not be replaced by 30 GHz UL pathloss)");
        NS_TEST_EXPECT_MSG_EQ_TOL(ul3gpp->GetFrequency(),
                                  30.0e9,
                                  1.0,
                                  "UL ThreeGppNTNPropagationLossModel must remain at 30 GHz");

        // Verify per-channel impairment attributes (TR 38.811 Sec. 6.6.4 frequency dependence).
        DoubleValue dlImpFreq;
        DoubleValue ulImpFreq;
        DoubleValue dlImpRain;
        DoubleValue ulImpRain;
        EnumValue<AerospaceImpairmentPropagationLossModel::BuildingType> dlImpBt;
        EnumValue<AerospaceImpairmentPropagationLossModel::BuildingType> ulImpBt;
        dlImp->GetAttribute("Frequency", dlImpFreq);
        ulImp->GetAttribute("Frequency", ulImpFreq);
        dlImp->GetAttribute("RainRateMmHr", dlImpRain);
        ulImp->GetAttribute("RainRateMmHr", ulImpRain);
        dlImp->GetAttribute("BuildingType", dlImpBt);
        ulImp->GetAttribute("BuildingType", ulImpBt);

        NS_TEST_EXPECT_MSG_EQ_TOL(dlImpFreq.Get(),
                                  20.0e9,
                                  1.0,
                                  "DL impairment model Frequency must match DL carrier (20 GHz)");
        NS_TEST_EXPECT_MSG_EQ_TOL(ulImpFreq.Get(),
                                  30.0e9,
                                  1.0,
                                  "UL impairment model Frequency must match UL carrier (30 GHz)");
        NS_TEST_EXPECT_MSG_EQ_TOL(dlImpRain.Get(),
                                  rainRateMmHr,
                                  1e-9,
                                  "DL impairment model RainRateMmHr mismatch");
        NS_TEST_EXPECT_MSG_EQ_TOL(ulImpRain.Get(),
                                  rainRateMmHr,
                                  1e-9,
                                  "UL impairment model RainRateMmHr mismatch");
        NS_TEST_EXPECT_MSG_EQ(dlImpBt.Get(),
                              AerospaceImpairmentPropagationLossModel::OUTDOOR,
                              "Outdoor Ka-band DL impairment BuildingType must be OUTDOOR");
        NS_TEST_EXPECT_MSG_EQ(ulImpBt.Get(),
                              AerospaceImpairmentPropagationLossModel::OUTDOOR,
                              "Outdoor Ka-band UL impairment BuildingType must be OUTDOOR");

        // Exact quantitative CalcRxPower comparison vs standalone 3GPP + ITU-R P.618 references.
        auto makeRef3gpp = [](double freqHz) {
            auto m = CreateObject<ThreeGppNTNRuralPropagationLossModel>();
            m->SetAttribute("Frequency", DoubleValue(freqHz));
            m->SetAttribute("ShadowingEnabled", BooleanValue(false));
            m->SetChannelConditionModel(CreateObject<AlwaysLosChannelConditionModel>());
            return m;
        };
        auto makeRefImp = [rainRateMmHr](double freqHz) {
            auto m = CreateObject<AerospaceImpairmentPropagationLossModel>();
            m->SetAttribute("Frequency", DoubleValue(freqHz));
            m->SetAttribute("RainRateMmHr", DoubleValue(rainRateMmHr));
            m->SetAttribute("BuildingType",
                            EnumValue(AerospaceImpairmentPropagationLossModel::OUTDOOR));
            return m;
        };

        auto refDl3gpp = makeRef3gpp(20.0e9);
        auto refUl3gpp = makeRef3gpp(30.0e9);
        auto refDlImp = makeRefImp(20.0e9);
        auto refUlImp = makeRefImp(30.0e9);

        const double expectedDlLossDb = -refDl3gpp->CalcRxPower(0.0, satMob, ueMob) +
                                        refDlImp->ComputeTotalImpairmentDb(satMob, ueMob);
        const double expectedUlLossDb = -refUl3gpp->CalcRxPower(0.0, ueMob, satMob) +
                                        refUlImp->ComputeTotalImpairmentDb(ueMob, satMob);

        const double actualDlLossDb =
            -chDl->GetPropagationLossModel()->CalcRxPower(0.0, satMob, ueMob);
        const double actualUlLossDb =
            -chUl->GetPropagationLossModel()->CalcRxPower(0.0, ueMob, satMob);

        NS_TEST_EXPECT_MSG_EQ_TOL(actualDlLossDb,
                                  expectedDlLossDb,
                                  1e-6,
                                  "DL total propagation loss must match 20 GHz 3GPP NTN-Rural + "
                                  "20 GHz ITU-R P.618 rain attenuation");
        NS_TEST_EXPECT_MSG_EQ_TOL(actualUlLossDb,
                                  expectedUlLossDb,
                                  1e-6,
                                  "UL total propagation loss must match 30 GHz 3GPP NTN-Rural + "
                                  "30 GHz ITU-R P.618 rain attenuation");
        NS_TEST_EXPECT_MSG_GT(actualUlLossDb - actualDlLossDb,
                              5.0,
                              "30 GHz UL total loss must exceed 20 GHz DL total loss by > 5 dB "
                              "(FSPL +3.52 dB plus frequency-dependent atmospheric/rain loss)");

        // Mutating DL impairment model must not affect UL channel loss evaluation.
        dlImp->SetAttribute("RainRateMmHr", DoubleValue(35.0));
        const double dlLossAfterMut =
            -chDl->GetPropagationLossModel()->CalcRxPower(0.0, satMob, ueMob);
        const double ulLossAfterMut =
            -chUl->GetPropagationLossModel()->CalcRxPower(0.0, ueMob, satMob);
        NS_TEST_EXPECT_MSG_GT(dlLossAfterMut,
                              actualDlLossDb + 1.0,
                              "Increasing DL RainRateMmHr must increase DL propagation loss");
        NS_TEST_EXPECT_MSG_EQ_TOL(ulLossAfterMut,
                                  actualUlLossDb,
                                  1e-9,
                                  "Increasing DL RainRateMmHr must not alter UL propagation loss");
    }

    /**
     * Sub-test 3: Handheld S-band (2.0 GHz DL > 1.9 GHz UL) with ITU-R P.2109 Building Entry
     * Loss (BEL) enabled (both THERMALLY_EFFICIENT without rain, and TRADITIONAL + rain +
     * shadowing enabled). Verifies opposite DL > UL frequency ordering is preserved and
     * BEL + 3GPP NTN pathloss chains remain strictly isolated.
     */
    void VerifyHandheldBelImpairmentChainIsolationAndShadowing()
    {
        // Part A: BEL-only (rain = 0) thermally-efficient indoor handheld on NTN-Urban.
        {
            SimDestroyGuard simGuard;
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(1);
            Ptr<AerospaceSgp4MobilityModel> satMob = CreateObject<AerospaceSgp4MobilityModel>();
            satMob->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
            satNodes.Get(0)->AggregateObject(satMob);
            const Vector satGeo = satMob->GetGeographicPosition();

            NodeContainer ueNodes;
            ueNodes.Create(1);
            Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
            ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
            ueNodes.Get(0)->AggregateObject(ueMob);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
            helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
            helper->SetScenario("NTN-Urban");
            helper->SetCondition("LOS");
            helper->SetShadowingEnabled(false);
            helper->SetRainRateMmHr(0.0);
            helper->SetBuildingEntryLossEnabled(true, true);

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            NS_TEST_EXPECT_MSG_NE(res.impairmentModel,
                                  nullptr,
                                  "BEL-enabled scenario must populate impairmentModel");

            Ptr<SpectrumChannel> chDl = res.bandDl.m_cc.at(0)->m_bwp.at(0)->GetChannel();
            Ptr<SpectrumChannel> chUl = res.bandUl.m_cc.at(0)->m_bwp.at(0)->GetChannel();

            const double expectedMaxRangeM =
                NrNtnTerminalPresets::ComputeMaxSlantRangeM(600.0, 0.0) * 1.2;
            Ptr<AerospaceVisibilityFilter> dlVis;
            Ptr<AerospaceVisibilityFilter> ulVis;
            Ptr<const NrCsiRsFilter> dlCsiRs;
            Ptr<const NrCsiRsFilter> ulCsiRs;
            VerifyDisjointTransmitFilterChains(chDl,
                                               chUl,
                                               res.orbitPreset.minElevationDeg,
                                               expectedMaxRangeM,
                                               dlVis,
                                               ulVis,
                                               dlCsiRs,
                                               ulCsiRs);

            Ptr<AerospaceImpairmentPropagationLossModel> dlImp;
            Ptr<AerospaceImpairmentPropagationLossModel> ulImp;
            Ptr<ThreeGppNTNPropagationLossModel> dl3gpp;
            Ptr<ThreeGppNTNPropagationLossModel> ul3gpp;
            VerifyDisjointImpairedLossChains(chDl, chUl, dlImp, ulImp, dl3gpp, ul3gpp);

            NS_TEST_EXPECT_MSG_NE(DynamicCast<ThreeGppNTNUrbanPropagationLossModel>(dl3gpp),
                                  nullptr,
                                  "DL 3GPP pathloss must be ThreeGppNTNUrbanPropagationLossModel");
            NS_TEST_EXPECT_MSG_NE(DynamicCast<ThreeGppNTNUrbanPropagationLossModel>(ul3gpp),
                                  nullptr,
                                  "UL 3GPP pathloss must be ThreeGppNTNUrbanPropagationLossModel");
            NS_TEST_EXPECT_MSG_EQ_TOL(dl3gpp->GetFrequency(),
                                      2.0e9,
                                      1.0,
                                      "S-band DL 3GPP pathloss frequency must remain 2.0 GHz");
            NS_TEST_EXPECT_MSG_EQ_TOL(ul3gpp->GetFrequency(),
                                      1.9e9,
                                      1.0,
                                      "S-band UL 3GPP pathloss frequency must remain 1.9 GHz");

            DoubleValue dlImpFreq;
            DoubleValue ulImpFreq;
            EnumValue<AerospaceImpairmentPropagationLossModel::BuildingType> dlImpBt;
            EnumValue<AerospaceImpairmentPropagationLossModel::BuildingType> ulImpBt;
            dlImp->GetAttribute("Frequency", dlImpFreq);
            ulImp->GetAttribute("Frequency", ulImpFreq);
            dlImp->GetAttribute("BuildingType", dlImpBt);
            ulImp->GetAttribute("BuildingType", ulImpBt);
            NS_TEST_EXPECT_MSG_EQ_TOL(dlImpFreq.Get(),
                                      2.0e9,
                                      1.0,
                                      "S-band DL BEL impairment frequency must be 2.0 GHz");
            NS_TEST_EXPECT_MSG_EQ_TOL(ulImpFreq.Get(),
                                      1.9e9,
                                      1.0,
                                      "S-band UL BEL impairment frequency must be 1.9 GHz");
            NS_TEST_EXPECT_MSG_EQ(dlImpBt.Get(),
                                  AerospaceImpairmentPropagationLossModel::THERMALLY_EFFICIENT,
                                  "DL BEL BuildingType must be THERMALLY_EFFICIENT");
            NS_TEST_EXPECT_MSG_EQ(ulImpBt.Get(),
                                  AerospaceImpairmentPropagationLossModel::THERMALLY_EFFICIENT,
                                  "UL BEL BuildingType must be THERMALLY_EFFICIENT");

            auto makeRefUrban = [](double freqHz) {
                auto m = CreateObject<ThreeGppNTNUrbanPropagationLossModel>();
                m->SetAttribute("Frequency", DoubleValue(freqHz));
                m->SetAttribute("ShadowingEnabled", BooleanValue(false));
                m->SetChannelConditionModel(CreateObject<AlwaysLosChannelConditionModel>());
                return m;
            };
            auto makeRefBel = [](double freqHz) {
                auto m = CreateObject<AerospaceImpairmentPropagationLossModel>();
                m->SetAttribute("Frequency", DoubleValue(freqHz));
                m->SetAttribute("RainRateMmHr", DoubleValue(0.0));
                m->SetAttribute(
                    "BuildingType",
                    EnumValue(AerospaceImpairmentPropagationLossModel::THERMALLY_EFFICIENT));
                return m;
            };

            const double expectedDlLossDb = -makeRefUrban(2.0e9)->CalcRxPower(0.0, satMob, ueMob) +
                                            makeRefBel(2.0e9)->ComputeTotalImpairmentDb(satMob,
                                                                                        ueMob);
            const double expectedUlLossDb = -makeRefUrban(1.9e9)->CalcRxPower(0.0, ueMob, satMob) +
                                            makeRefBel(1.9e9)->ComputeTotalImpairmentDb(ueMob,
                                                                                        satMob);

            const double actualDlLossDb =
                -chDl->GetPropagationLossModel()->CalcRxPower(0.0, satMob, ueMob);
            const double actualUlLossDb =
                -chUl->GetPropagationLossModel()->CalcRxPower(0.0, ueMob, satMob);

            NS_TEST_EXPECT_MSG_EQ_TOL(actualDlLossDb,
                                      expectedDlLossDb,
                                      1e-6,
                                      "S-band DL loss must match 2.0 GHz NTN-Urban + 2.0 GHz BEL");
            NS_TEST_EXPECT_MSG_EQ_TOL(actualUlLossDb,
                                      expectedUlLossDb,
                                      1e-6,
                                      "S-band UL loss must match 1.9 GHz NTN-Urban + 1.9 GHz BEL");
            NS_TEST_EXPECT_MSG_GT(actualDlLossDb - actualUlLossDb,
                                  0.25,
                                  "2.0 GHz S-band DL total loss must exceed 1.9 GHz UL total loss");
        }

        // Part B: Traditional BEL + rain + shadowing enabled with default NTN condition model.
        {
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
            helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
            helper->SetScenario("NTN-Rural");
            helper->SetCondition("Default");
            helper->SetShadowingEnabled(true);
            helper->SetRainRateMmHr(5.0);
            helper->SetBuildingEntryLossEnabled(true, false);

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            Ptr<SpectrumChannel> chDl = res.bandDl.m_cc.at(0)->m_bwp.at(0)->GetChannel();
            Ptr<SpectrumChannel> chUl = res.bandUl.m_cc.at(0)->m_bwp.at(0)->GetChannel();

            Ptr<AerospaceImpairmentPropagationLossModel> dlImp;
            Ptr<AerospaceImpairmentPropagationLossModel> ulImp;
            Ptr<ThreeGppNTNPropagationLossModel> dl3gpp;
            Ptr<ThreeGppNTNPropagationLossModel> ul3gpp;
            VerifyDisjointImpairedLossChains(chDl, chUl, dlImp, ulImp, dl3gpp, ul3gpp);

            BooleanValue dlShadow;
            BooleanValue ulShadow;
            dl3gpp->GetAttribute("ShadowingEnabled", dlShadow);
            ul3gpp->GetAttribute("ShadowingEnabled", ulShadow);
            NS_TEST_EXPECT_MSG_EQ(dlShadow.Get(),
                                  true,
                                  "DL 3GPP pathloss must keep ShadowingEnabled=true");
            NS_TEST_EXPECT_MSG_EQ(ulShadow.Get(),
                                  true,
                                  "UL 3GPP pathloss must keep ShadowingEnabled=true");
            NS_TEST_EXPECT_MSG_EQ_TOL(dl3gpp->GetFrequency(),
                                      2.0e9,
                                      1.0,
                                      "DL 3GPP pathloss frequency must remain 2.0 GHz");
            NS_TEST_EXPECT_MSG_EQ_TOL(ul3gpp->GetFrequency(),
                                      1.9e9,
                                      1.0,
                                      "UL 3GPP pathloss frequency must remain 1.9 GHz");

            DoubleValue dlImpFreq;
            DoubleValue ulImpFreq;
            EnumValue<AerospaceImpairmentPropagationLossModel::BuildingType> dlBt;
            EnumValue<AerospaceImpairmentPropagationLossModel::BuildingType> ulBt;
            DoubleValue dlRain;
            DoubleValue ulRain;
            dlImp->GetAttribute("Frequency", dlImpFreq);
            ulImp->GetAttribute("Frequency", ulImpFreq);
            dlImp->GetAttribute("BuildingType", dlBt);
            ulImp->GetAttribute("BuildingType", ulBt);
            dlImp->GetAttribute("RainRateMmHr", dlRain);
            ulImp->GetAttribute("RainRateMmHr", ulRain);
            NS_TEST_EXPECT_MSG_EQ_TOL(dlImpFreq.Get(),
                                      2.0e9,
                                      1.0,
                                      "DL impairment Frequency must be 2.0 GHz");
            NS_TEST_EXPECT_MSG_EQ_TOL(ulImpFreq.Get(),
                                      1.9e9,
                                      1.0,
                                      "UL impairment Frequency must be 1.9 GHz");
            NS_TEST_EXPECT_MSG_EQ(dlBt.Get(),
                                  AerospaceImpairmentPropagationLossModel::TRADITIONAL,
                                  "DL BEL BuildingType must be TRADITIONAL");
            NS_TEST_EXPECT_MSG_EQ(ulBt.Get(),
                                  AerospaceImpairmentPropagationLossModel::TRADITIONAL,
                                  "UL BEL BuildingType must be TRADITIONAL");
            NS_TEST_EXPECT_MSG_EQ_TOL(dlRain.Get(), 5.0, 1e-9, "DL RainRateMmHr must be 5.0");
            NS_TEST_EXPECT_MSG_EQ_TOL(ulRain.Get(), 5.0, 1e-9, "UL RainRateMmHr must be 5.0");
        }
    }

    /**
     * Sub-test 4: Live Ka-band LEO VSAT bidirectional UDP simulation with rain attenuation;
     * connects SpectrumChannel::Gain trace on both DL (20 GHz) and UL (30 GHz) channels to
     * verify every live transmitted signal experiences its own link frequency's 3GPP NTN
     * pathloss + ITU-R P.618 rain attenuation and independent visibility filter accounting.
     */
    void VerifyLiveKaBandRainTrafficGainTraceAndFilterIsolation()
    {
        // Declare trace targets before SimDestroyGuard so Simulator::Destroy() runs first.
        GainAuditState dlAudit;
        GainAuditState ulAudit;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        const double rainRateMmHr = 10.0;
        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_LEO);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetScenario("NTN-Rural");
        helper->SetCondition("LOS");
        helper->SetShadowingEnabled(false);
        helper->SetRainRateMmHr(rainRateMmHr);
        helper->SetExtraLinkMarginDb(10.0);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, NodeContainer(), true);
        Ptr<SpectrumChannel> chDl = res.bandDl.m_cc.at(0)->m_bwp.at(0)->GetChannel();
        Ptr<SpectrumChannel> chUl = res.bandUl.m_cc.at(0)->m_bwp.at(0)->GetChannel();
        NS_TEST_ASSERT_MSG_NE(chDl, nullptr, "Live DL SpectrumChannel must exist");
        NS_TEST_ASSERT_MSG_NE(chUl, nullptr, "Live UL SpectrumChannel must exist");

        auto dlVis = DynamicCast<AerospaceVisibilityFilter>(chDl->GetSpectrumTransmitFilter());
        auto ulVis = DynamicCast<AerospaceVisibilityFilter>(chUl->GetSpectrumTransmitFilter());
        NS_TEST_ASSERT_MSG_NE(dlVis, nullptr, "Live DL visibility filter must exist");
        NS_TEST_ASSERT_MSG_NE(ulVis, nullptr, "Live UL visibility filter must exist");
        NS_TEST_EXPECT_MSG_NE(dlVis,
                              ulVis,
                              "Live DL and UL visibility filters must be distinct instances");

        auto makeRef3gpp = [](double freqHz) {
            auto m = CreateObject<ThreeGppNTNRuralPropagationLossModel>();
            m->SetAttribute("Frequency", DoubleValue(freqHz));
            m->SetAttribute("ShadowingEnabled", BooleanValue(false));
            m->SetChannelConditionModel(CreateObject<AlwaysLosChannelConditionModel>());
            return m;
        };
        auto makeRefImp = [rainRateMmHr](double freqHz) {
            auto m = CreateObject<AerospaceImpairmentPropagationLossModel>();
            m->SetAttribute("Frequency", DoubleValue(freqHz));
            m->SetAttribute("RainRateMmHr", DoubleValue(rainRateMmHr));
            m->SetAttribute("BuildingType",
                            EnumValue(AerospaceImpairmentPropagationLossModel::OUTDOOR));
            return m;
        };

        auto auditGainCb = +[](GainAuditState* state,
                               Ptr<ThreeGppNTNRuralPropagationLossModel> ref3gpp,
                               Ptr<AerospaceImpairmentPropagationLossModel> refImp,
                               Ptr<const MobilityModel> txMob,
                               Ptr<const MobilityModel> rxMob,
                               double /*txAntGain*/,
                               double /*rxAntGain*/,
                               double propGainDb,
                               double /*pathLossDb*/) {
            if (!txMob || !rxMob || txMob->GetPosition() == rxMob->GetPosition())
            {
                return;
            }
            auto a = ConstCast<MobilityModel>(txMob);
            auto b = ConstCast<MobilityModel>(rxMob);
            const double expectedLossDb =
                -ref3gpp->CalcRxPower(0.0, a, b) + refImp->ComputeTotalImpairmentDb(a, b);
            const double observedLossDb = -propGainDb;
            const double errDb = std::abs(observedLossDb - expectedLossDb);
            ++state->samples;
            state->sumLossDb += observedLossDb;
            state->maxAbsErrDb = std::max(state->maxAbsErrDb, errDb);
        };

        chDl->TraceConnectWithoutContext("Gain",
                                         MakeBoundCallback(auditGainCb,
                                                           &dlAudit,
                                                           makeRef3gpp(20.0e9),
                                                           makeRefImp(20.0e9)));
        chUl->TraceConnectWithoutContext("Gain",
                                         MakeBoundCallback(auditGainCb,
                                                           &ulAudit,
                                                           makeRef3gpp(30.0e9),
                                                           makeRefImp(30.0e9)));

        const uint16_t dlPort = 9410;
        const uint16_t ulPort = 9411;
        PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSinkHelper.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSinkHelper.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(0.75));
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(Seconds(0.75));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(40));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        dlClient.SetAttribute("PacketSize", UintegerValue(400));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.25));
        dlClientApps.Stop(Seconds(0.65));

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(40));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        ulClient.SetAttribute("PacketSize", UintegerValue(400));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.25));
        ulClientApps.Stop(Seconds(0.65));

        Simulator::Stop(Seconds(0.75));
        Simulator::Run();

        const uint64_t dlRx = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        NS_TEST_EXPECT_MSG_GT(dlRx,
                              0u,
                              "Live Ka-band LEO rain scenario must deliver DL UDP traffic");
        NS_TEST_EXPECT_MSG_GT(ulRx,
                              0u,
                              "Live Ka-band LEO rain scenario must deliver UL UDP traffic");
        NS_TEST_ASSERT_MSG_GT(dlAudit.samples,
                              0u,
                              "DL SpectrumChannel Gain trace must record live transmissions");
        NS_TEST_ASSERT_MSG_GT(ulAudit.samples,
                              0u,
                              "UL SpectrumChannel Gain trace must record live transmissions");
        NS_TEST_EXPECT_MSG_LT(dlAudit.maxAbsErrDb,
                              1e-4,
                              "Every live DL transmission must experience exact 20 GHz 3GPP "
                              "pathloss + 20 GHz ITU-R P.618 rain loss");
        NS_TEST_EXPECT_MSG_LT(ulAudit.maxAbsErrDb,
                              1e-4,
                              "Every live UL transmission must experience exact 30 GHz 3GPP "
                              "pathloss + 30 GHz ITU-R P.618 rain loss");

        const double meanDlLossDb = dlAudit.sumLossDb / static_cast<double>(dlAudit.samples);
        const double meanUlLossDb = ulAudit.sumLossDb / static_cast<double>(ulAudit.samples);
        NS_TEST_EXPECT_MSG_GT(meanUlLossDb - meanDlLossDb,
                              5.0,
                              "Mean live 30 GHz UL propagation loss must exceed 20 GHz DL "
                              "propagation loss by > 5 dB");
        NS_TEST_EXPECT_MSG_GT(dlVis->GetPassedCount(),
                              0u,
                              "DL visibility filter must record live passed transmissions");
        NS_TEST_EXPECT_MSG_GT(ulVis->GetPassedCount(),
                              0u,
                              "UL visibility filter must record live passed transmissions");
    }

    void DoRun() override
    {
        VerifyClearSkyTransmitFilterChainIsolation();
        VerifyKaBandRainImpairmentChainIsolationAndPathloss();
        VerifyHandheldBelImpairmentChainIsolationAndShadowing();
        VerifyLiveKaBandRainTrafficGainTraceAndFilterIsolation();
    }
};

/**
 * @ingroup tests
 * @brief Verify multi-satellite Transparent (bent-pipe) payload mode resolves each
 *        transmitting/receiving satellite's own feeder-link SNR rather than overwriting every
 *        UE's feeder SNR callback with the last satellite relay
 *        (3GPP TR 38.821 Sec. 5.1, Sec. 6.1.1).
 */
class NrNtnMultiSatTransparentFeederSnrTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnMultiSatTransparentFeederSnrTestCase()
        : TestCase("Multi-satellite transparent feeder SNR isolation across NrNtnHelper, "
                   "NrNtnTransparentRelay, multi-UE, and handover")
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
     * Per-window decoded DL PDSCH TB and SINR telemetry accumulator.
     */
    struct DlTbStats
    {
        Time start{Seconds(0)};  ///< Inclusive audit window start
        Time end{Seconds(100)};  ///< Exclusive audit window end
        uint32_t tbTotal{0};     ///< Total decoded PDSCH TBs in window
        uint32_t tbCorrupt{0};   ///< Corrupted PDSCH TBs in window
        double sinrDbSum{0.0};   ///< Sum of decoded post-EQ SINR [dB]
        uint32_t sinrCount{0};   ///< Number of positive SINR samples

        /**
         * Record one RxPacketTraceUe sample if timestamp lies in [start, end).
         *
         * @param now Current simulation time.
         * @param p Received packet trace parameters.
         */
        void Record(Time now, const RxPacketTraceParams& p)
        {
            if (now < start || now >= end)
            {
                return;
            }
            ++tbTotal;
            if (p.m_corrupt)
            {
                ++tbCorrupt;
            }
            if (p.m_sinr > 0.0)
            {
                sinrDbSum += 10.0 * std::log10(p.m_sinr);
                ++sinrCount;
            }
        }

        /**
         * @return Mean decoded DL SINR [dB] across recorded positive samples.
         */
        double MeanSinrDb() const
        {
            return sinrCount > 0 ? (sinrDbSum / static_cast<double>(sinrCount)) : -999.0;
        }

        /**
         * @return Transport block error rate across recorded TBs.
         */
        double Bler() const
        {
            return tbTotal > 0 ? (static_cast<double>(tbCorrupt) / static_cast<double>(tbTotal))
                               : 1.0;
        }
    };

    /**
     * Outcome of a two-satellite, two-UE asymmetric transparent feeder-SNR run.
     */
    struct TwoSatTwoUeResult
    {
        DlTbStats ue0Stats;        ///< UE 0 steady-state DL TB stats (served by Sat 0)
        DlTbStats ue1Stats;        ///< UE 1 steady-state DL TB stats (served by Sat 1)
        uint64_t ue0RxBytes{0};    ///< UE 0 received DL UDP bytes
        uint64_t ue1RxBytes{0};    ///< UE 1 received DL UDP bytes
        double feeder0Db{0.0};     ///< Sat 0 configured feeder SNR [dB]
        double feeder1Db{0.0};     ///< Sat 1 configured feeder SNR [dB]
        uint16_t ue0CellId{0};     ///< UE 0 serving cell ID
        uint16_t ue1CellId{0};     ///< UE 1 serving cell ID
        uint16_t sat0CellId{0};    ///< Sat 0 gNB cell ID
        uint16_t sat1CellId{0};    ///< Sat 1 gNB cell ID
    };

    /**
     * Verify effective DL and UL NrSpectrumPhy feeder-SNR resolution (matching
     * NrSpectrumPhy::StartRx RX-first with TX fallback) yields @p expectedLinear for
     * the specific (sat, ue) link and never leaks another satellite's feeder SNR.
     *
     * @param gnb Satellite gNB NetDevice.
     * @param satMob Satellite mobility model.
     * @param ue UE NetDevice.
     * @param ueMob UE mobility model.
     * @param expectedLinear Expected feeder SNR in linear scale for @p gnb.
     * @param label Context label for assertion messages.
     */
    void VerifyPerLinkFeederSnrResolution(Ptr<NrGnbNetDevice> gnb,
                                          Ptr<const MobilityModel> satMob,
                                          Ptr<NrUeNetDevice> ue,
                                          Ptr<const MobilityModel> ueMob,
                                          double expectedLinear,
                                          const std::string& label)
    {
        const double tol = std::max(1e-12, 1e-6 * expectedLinear);

        // DL BWP (cc = 0): RX is UE, TX is gNB
        Ptr<NrSpectrumPhy> ueDlSpec = ue->GetPhy(0)->GetSpectrumPhy();
        Ptr<NrSpectrumPhy> gnbDlSpec = gnb->GetPhy(0)->GetSpectrumPhy();
        const double ueDlVal = ueDlSpec->GetFeederSnrLinear(satMob, ueMob);
        const double gnbDlVal = gnbDlSpec->GetFeederSnrLinear(satMob, ueMob);
        const double resolvedDl = (ueDlVal > 0.0) ? ueDlVal : gnbDlVal;

        const bool ueDlIsolated =
            (ueDlVal <= 0.0) || (std::abs(ueDlVal - expectedLinear) <= tol);
        NS_TEST_EXPECT_MSG_EQ(ueDlIsolated,
                              true,
                              label << ": UE DL GetFeederSnrLinear must return <= 0 (allowing "
                                       "txSpecPhy fallback) or this satellite's feeder SNR "
                                       "(got="
                                    << ueDlVal << ", expected=0 or " << expectedLinear << ")");
        NS_TEST_EXPECT_MSG_EQ_TOL(resolvedDl,
                                  expectedLinear,
                                  tol,
                                  label << ": Effective DL feeder SNR must match transmitting "
                                           "satellite's feeder controller");

        // UL BWP (cc = 1): RX is gNB, TX is UE
        Ptr<NrSpectrumPhy> gnbUlSpec = gnb->GetPhy(1)->GetSpectrumPhy();
        Ptr<NrSpectrumPhy> ueUlSpec = ue->GetPhy(1)->GetSpectrumPhy();
        const double gnbUlVal = gnbUlSpec->GetFeederSnrLinear(ueMob, satMob);
        const double ueUlVal = ueUlSpec->GetFeederSnrLinear(ueMob, satMob);
        const double resolvedUl = (gnbUlVal > 0.0) ? gnbUlVal : ueUlVal;

        const bool ueUlIsolated =
            (ueUlVal <= 0.0) || (std::abs(ueUlVal - expectedLinear) <= tol);
        NS_TEST_EXPECT_MSG_EQ(ueUlIsolated,
                              true,
                              label << ": UE UL GetFeederSnrLinear must return <= 0 or this "
                                       "satellite's feeder SNR (got="
                                    << ueUlVal << ", expected=0 or " << expectedLinear << ")");
        NS_TEST_EXPECT_MSG_EQ_TOL(resolvedUl,
                                  expectedLinear,
                                  tol,
                                  label << ": Effective UL feeder SNR must match receiving "
                                           "satellite's feeder controller");
    }

    /**
     * Sub-test 1: Default 3-satellite LEO-600 Transparent constellation via NrNtnHelper
     * (anomalies 0 / 15 / 30 deg where Sat 2 is below the 5 deg GW horizon at -50 dB feeder SNR).
     * UE attached to overhead Sat 0 (90 deg elev, ~+56.5 dB feeder SNR) must receive clean DL
     * SINR and DL/UL UDP delivery rather than suffering 100% DL blackout (-50 dB).
     */
    void VerifyThreeSatLeoConstellationNoBlackout()
    {
        DlTbStats dlStats{MilliSeconds(200), MilliSeconds(800)};
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(3);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(10.0);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, NodeContainer(), true);
        NS_TEST_ASSERT_MSG_EQ(res.relays.size(),
                              3u,
                              "3-satellite Transparent scenario must create 3 relays");
        NS_TEST_ASSERT_MSG_EQ(res.feederControllers.size(),
                              3u,
                              "3-satellite Transparent scenario must create 3 feeder controllers");

        const double feeder0Db = res.feederControllers[0]->ComputeFeederSnrDb();
        const double feeder1Db = res.feederControllers[1]->ComputeFeederSnrDb();
        const double feeder2Db = res.feederControllers[2]->ComputeFeederSnrDb();
        NS_TEST_ASSERT_MSG_EQ(res.feederControllers[0]->IsVisible(),
                              true,
                              "Overhead Sat 0 must be visible to gateway");
        NS_TEST_ASSERT_MSG_GT(feeder0Db,
                              50.0,
                              "Overhead Sat 0 feeder SNR must be > +50 dB");
        NS_TEST_ASSERT_MSG_EQ(res.feederControllers[1]->IsVisible(),
                              true,
                              "Mid-elevation Sat 1 (15 deg anomaly) must be visible to gateway");
        NS_TEST_ASSERT_MSG_GT(feeder1Db,
                              30.0,
                              "Mid-elevation Sat 1 feeder SNR must be > +30 dB");
        NS_TEST_ASSERT_MSG_EQ(res.feederControllers[2]->IsVisible(),
                              false,
                              "Below-horizon Sat 2 (30 deg anomaly) must be in feeder blackout");
        NS_TEST_ASSERT_MSG_EQ_TOL(feeder2Db,
                                  -50.0,
                                  1e-6,
                                  "Below-horizon Sat 2 feeder SNR must be -50 dB");

        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<MobilityModel> ue0Mob = ueNodes.Get(0)->GetObject<MobilityModel>();
        for (uint32_t s = 0; s < 3; ++s)
        {
            Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(s));
            Ptr<MobilityModel> satMob = satNodes.Get(s)->GetObject<MobilityModel>();
            VerifyPerLinkFeederSnrResolution(gnb,
                                             satMob,
                                             ue0,
                                             ue0Mob,
                                             res.feederControllers[s]->ComputeFeederSnrLinear(),
                                             "3-sat LEO-600 sat " + std::to_string(s));
        }

        ue0->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](DlTbStats* st, RxPacketTraceParams p) { st->Record(Simulator::Now(), p); },
                &dlStats));

        const uint16_t dlPort = 9450;
        const uint16_t ulPort = 9451;
        PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSinkHelper.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSinkHelper.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(0.80));
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(Seconds(0.80));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(40));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        dlClient.SetAttribute("PacketSize", UintegerValue(300));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.25));
        dlClientApps.Stop(Seconds(0.75));

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(30));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(15)));
        ulClient.SetAttribute("PacketSize", UintegerValue(200));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.25));
        ulClientApps.Stop(Seconds(0.75));

        Simulator::Stop(Seconds(0.80));
        Simulator::Run();

        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        const uint64_t dlRxBytes = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRxBytes = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();

        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetCellId(),
                              gnb0->GetCellId(),
                              "UE must attach to overhead Sat 0");
        NS_TEST_ASSERT_MSG_GT(dlStats.tbTotal,
                              0u,
                              "UE attached to overhead Sat 0 must receive DL PDSCH TBs");
        NS_TEST_ASSERT_MSG_GT(dlStats.sinrCount,
                              0u,
                              "UE attached to overhead Sat 0 must record positive DL SINR samples");
        NS_TEST_EXPECT_MSG_GT(dlStats.MeanSinrDb(),
                              10.0,
                              "Overhead Sat 0 DL SINR must remain high (> +10 dB) and must not be "
                              "crushed to below-horizon Sat 2's -50 dB feeder SNR (meanSinrDb="
                                  << dlStats.MeanSinrDb() << ")");
        NS_TEST_EXPECT_MSG_LT(dlStats.Bler(),
                              0.25,
                              "Overhead Sat 0 DL BLER must stay low rather than 100% blackout "
                              "(bler="
                                  << dlStats.Bler() << ")");
        NS_TEST_EXPECT_MSG_GT(dlRxBytes,
                              3000u,
                              "UE on overhead Sat 0 must deliver > 3 kB DL UDP traffic without "
                              "blackout");
        NS_TEST_EXPECT_MSG_GT(ulRxBytes,
                              1000u,
                              "UE on overhead Sat 0 must deliver > 1 kB UL UDP traffic");
    }

    /**
     * Sub-test 2: Direct NrNtnTransparentRelay multi-satellite isolation. Calling
     * relay1->AttachUeDevice(ue0) for a below-horizon satellite after relay0->AttachUeDevice(ue0)
     * must not overwrite UE 0's effective feeder SNR for Sat 0 or poison live Sat 0 DL reception,
     * and relay0->SwitchGateway() must update only Sat 0's feeder SNR.
     */
    void VerifyDirectRelayMultiSatAttachIsolation()
    {
        DlTbStats dlStats{MilliSeconds(0), MilliSeconds(700)};
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 35.0, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));

        Ptr<GeocentricEcefMobilityModel> gwAltMob = CreateObject<GeocentricEcefMobilityModel>();
        gwAltMob->SetGeographicPosition(Vector(0.0, 10.0, 0.0));

        Ptr<AerospaceTwoHopPropagationDelayModel> twoHopDelay =
            CreateObject<AerospaceTwoHopPropagationDelayModel>();
        twoHopDelay->SetTransponderProcessingDelay(MicroSeconds(20));
        twoHopDelay->SetGatewayForSatellite(sat0Mob, gw0Mob);
        twoHopDelay->SetGatewayForSatellite(sat1Mob, gw0Mob);

        const Time oneWay = twoHopDelay->GetDelay(sat0Mob, ue0Mob);
        const uint32_t kOffset =
            NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(oneWay * 4, MilliSeconds(1), 6);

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
        const double maxSlantRangeM =
            NrNtnTerminalPresets::ComputeMaxSlantRangeM(600.0, 0.0) * 1.2;
        for (auto& bwpRef : allBwps)
        {
            Ptr<SpectrumChannel> ch = bwpRef.get()->GetChannel();
            Ptr<AerospaceVisibilityFilter> visFilter = CreateObject<AerospaceVisibilityFilter>();
            visFilter->SetAttribute("MinElevationDeg", DoubleValue(10.0));
            visFilter->SetAttribute("MaxSlantRangeM", DoubleValue(maxSlantRangeM));
            ch->AddSpectrumTransmitFilter(visFilter);
        }

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration",
                           TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration",
                           TimeValue(Seconds(2)));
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

        NrNtnTerminalPreset preset =
            NrNtnTerminalPresets::GetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        preset.satAntennaGainDb += 5.0;
        preset.ueAntennaGainDb += 5.0;
        NrNtnTerminalPresets::ConfigureSatAntenna(nrHelper, preset);
        NrNtnTerminalPresets::ConfigureUeAntenna(nrHelper, preset);

        auto gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        auto ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        for (uint32_t g = 0; g < 2; ++g)
        {
            Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(g));
            gnb->GetPhy(0)->SetAttribute("Numerology", UintegerValue(0));
            gnb->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
            gnb->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
            gnb->GetPhy(0)->SetTxPower(preset.satTxPowerDbm);
            gnb->GetPhy(0)->SetNoiseFigure(preset.satNoiseFigureDb);
            gnb->GetPhy(1)->SetAttribute("Numerology", UintegerValue(0));
            gnb->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
            gnb->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
            gnb->GetPhy(1)->SetNoiseFigure(preset.satNoiseFigureDb);
        }
        ue0->GetPhy(0)->SetTxPower(preset.ueTxPowerDbm);
        ue0->GetPhy(0)->SetNoiseFigure(preset.ueNoiseFigureDb);
        ue0->GetPhy(1)->SetTxPower(preset.ueTxPowerDbm);
        ue0->GetPhy(1)->SetNoiseFigure(preset.ueNoiseFigureDb);

        Ptr<AerospaceFeederLinkController> feeder0 = CreateObject<AerospaceFeederLinkController>();
        feeder0->SetAttribute("CarrierFrequencyHz", DoubleValue(30.0e9));
        Ptr<AerospaceFeederLinkController> feeder1 = CreateObject<AerospaceFeederLinkController>();
        feeder1->SetAttribute("CarrierFrequencyHz", DoubleValue(30.0e9));

        Ptr<NrNtnTransparentRelay> relay0 = CreateObject<NrNtnTransparentRelay>();
        relay0->Configure(gnb0, sat0Mob, gw0Mob, twoHopDelay, feeder0);
        Ptr<NrNtnTransparentRelay> relay1 = CreateObject<NrNtnTransparentRelay>();
        relay1->Configure(gnb1, sat1Mob, gw0Mob, twoHopDelay, feeder1);

        // Attach the same UE to both relays in sequence (last relay is in feeder blackout)
        relay0->AttachUeDevice(ue0);
        relay1->AttachUeDevice(ue0);

        NS_TEST_ASSERT_MSG_GT(feeder0->ComputeFeederSnrDb(),
                              50.0,
                              "Direct relay Sat 0 feeder SNR must be > +50 dB");
        NS_TEST_ASSERT_MSG_EQ_TOL(feeder1->ComputeFeederSnrDb(),
                                  -50.0,
                                  1e-6,
                                  "Direct relay Sat 1 (35 deg offset) must be in feeder blackout");

        VerifyPerLinkFeederSnrResolution(gnb0,
                                         sat0Mob,
                                         ue0,
                                         ue0Mob,
                                         feeder0->ComputeFeederSnrLinear(),
                                         "Direct relay Sat 0 after relay1->AttachUeDevice");
        VerifyPerLinkFeederSnrResolution(gnb1,
                                         sat1Mob,
                                         ue0,
                                         ue0Mob,
                                         feeder1->ComputeFeederSnrLinear(),
                                         "Direct relay Sat 1 after relay1->AttachUeDevice");

        // Verify gateway switchover on relay0 updates only Sat 0 without affecting Sat 1
        const double sat0BeforeSwitch = feeder0->ComputeFeederSnrLinear();
        relay0->SwitchGateway(gwAltMob);
        const double sat0AfterSwitch = feeder0->ComputeFeederSnrLinear();
        NS_TEST_ASSERT_MSG_LT(sat0AfterSwitch,
                              sat0BeforeSwitch * 0.5,
                              "Switching Sat 0 to farther GW must reduce Sat 0 feeder SNR");
        VerifyPerLinkFeederSnrResolution(gnb0,
                                         sat0Mob,
                                         ue0,
                                         ue0Mob,
                                         sat0AfterSwitch,
                                         "Direct relay Sat 0 after SwitchGateway");
        VerifyPerLinkFeederSnrResolution(gnb1,
                                         sat1Mob,
                                         ue0,
                                         ue0Mob,
                                         feeder1->ComputeFeederSnrLinear(),
                                         "Direct relay Sat 1 unaffected by Sat 0 SwitchGateway");
        relay0->SwitchGateway(gw0Mob);

        relay0->Start(MilliSeconds(80));
        relay1->Start(MilliSeconds(80));

        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(ue0Mob);
        ueTa->SetSatelliteMobility(sat0Mob);
        ueTa->SetPropagationDelayModel(twoHopDelay);
        ue0->GetPhy(0)->SetNtnTimingAdvance(ueTa);
        ue0->GetPhy(1)->SetNtnTimingAdvance(ueTa);

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        auto ueIp = epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        ue0->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](DlTbStats* st, RxPacketTraceParams p) { st->Record(Simulator::Now(), p); },
                &dlStats));

        const uint16_t port = 9452;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.05));
        sinkApps.Stop(Seconds(0.70));

        UdpClientHelper client(ueIp.GetAddress(0), port);
        client.SetAttribute("MaxPackets", UintegerValue(40));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        client.SetAttribute("PacketSize", UintegerValue(300));
        auto clientApps = client.Install(remoteHost);
        clientApps.Start(Seconds(0.22));
        clientApps.Stop(Seconds(0.65));

        Simulator::Stop(Seconds(0.70));
        Simulator::Run();

        const uint64_t rxBytes = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(dlStats.tbTotal,
                              0u,
                              "Direct relay Sat 0 must deliver DL PDSCH TBs to UE 0");
        NS_TEST_EXPECT_MSG_GT(dlStats.MeanSinrDb(),
                              10.0,
                              "Direct relay Sat 0 DL SINR must remain high (> +10 dB) after "
                              "relay1->AttachUeDevice(ue0) (meanSinrDb="
                                  << dlStats.MeanSinrDb() << ")");
        NS_TEST_EXPECT_MSG_LT(dlStats.Bler(),
                              0.25,
                              "Direct relay Sat 0 DL BLER must stay low (bler=" << dlStats.Bler()
                                                                                << ")");
        NS_TEST_EXPECT_MSG_GT(rxBytes,
                              3000u,
                              "Direct relay Sat 0 must deliver > 3 kB DL UDP bytes");
    }

    /**
     * Run a 2-satellite, 2-UE horizon-isolated Transparent scenario via NrNtnHelper with
     * distinct per-satellite gateway EIRPs (and therefore distinct feeder SNRs).
     *
     * @param sat0EirpDbw Gateway EIRP [dBW] configured on Sat 0's feeder controller.
     * @param sat1EirpDbw Gateway EIRP [dBW] configured on Sat 1's feeder controller.
     * @return Collected per-UE decoded SINR and UDP delivery metrics.
     */
    TwoSatTwoUeResult RunTwoSatTwoUeAsymmetricFeeder(double sat0EirpDbw, double sat1EirpDbw)
    {
        TwoSatTwoUeResult out;
        out.ue0Stats.start = MilliSeconds(250);
        out.ue0Stats.end = MilliSeconds(750);
        out.ue1Stats.start = MilliSeconds(250);
        out.ue1Stats.end = MilliSeconds(750);
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        // Two horizon-separated 600 km LEO satellites (40 deg lon > 23.9 deg horizon angle)
        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 40.0, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        Ptr<GeocentricEcefMobilityModel> ue1Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue1Mob->SetGeographicPosition(Vector(0.0, 40.0, 0.0));
        ueNodes.Get(1)->AggregateObject(ue1Mob);

        NodeContainer gwNodes;
        gwNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        Ptr<GeocentricEcefMobilityModel> gw1Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw1Mob->SetGeographicPosition(Vector(0.0, 40.0, 0.0));
        gwNodes.Get(1)->AggregateObject(gw1Mob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(20.0);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        res.feederControllers[0]->SetAttribute("GatewayEirpDbw", DoubleValue(sat0EirpDbw));
        res.feederControllers[1]->SetAttribute("GatewayEirpDbw", DoubleValue(sat1EirpDbw));
        out.feeder0Db = res.feederControllers[0]->ComputeFeederSnrDb();
        out.feeder1Db = res.feederControllers[1]->ComputeFeederSnrDb();

        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrUeNetDevice> ue1 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(1));
        out.sat0CellId = gnb0->GetCellId();
        out.sat1CellId = gnb1->GetCellId();

        VerifyPerLinkFeederSnrResolution(gnb0,
                                         sat0Mob,
                                         ue0,
                                         ue0Mob,
                                         res.feederControllers[0]->ComputeFeederSnrLinear(),
                                         "2-sat/2-UE (Sat 0, UE 0)");
        VerifyPerLinkFeederSnrResolution(gnb1,
                                         sat1Mob,
                                         ue1,
                                         ue1Mob,
                                         res.feederControllers[1]->ComputeFeederSnrLinear(),
                                         "2-sat/2-UE (Sat 1, UE 1)");
        VerifyPerLinkFeederSnrResolution(gnb0,
                                         sat0Mob,
                                         ue1,
                                         ue1Mob,
                                         res.feederControllers[0]->ComputeFeederSnrLinear(),
                                         "2-sat/2-UE cross (Sat 0, UE 1)");
        VerifyPerLinkFeederSnrResolution(gnb1,
                                         sat1Mob,
                                         ue0,
                                         ue0Mob,
                                         res.feederControllers[1]->ComputeFeederSnrLinear(),
                                         "2-sat/2-UE cross (Sat 1, UE 0)");

        ue0->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](DlTbStats* st, RxPacketTraceParams p) { st->Record(Simulator::Now(), p); },
                &out.ue0Stats));
        ue1->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](DlTbStats* st, RxPacketTraceParams p) { st->Record(Simulator::Now(), p); },
                &out.ue1Stats));

        const uint16_t port0 = 9460;
        const uint16_t port1 = 9461;
        PacketSinkHelper sinkHelper0("ns3::UdpSocketFactory",
                                     InetSocketAddress(Ipv4Address::GetAny(), port0));
        PacketSinkHelper sinkHelper1("ns3::UdpSocketFactory",
                                     InetSocketAddress(Ipv4Address::GetAny(), port1));
        auto sinkApps0 = sinkHelper0.Install(ueNodes.Get(0));
        auto sinkApps1 = sinkHelper1.Install(ueNodes.Get(1));
        sinkApps0.Start(Seconds(0.05));
        sinkApps0.Stop(Seconds(0.75));
        sinkApps1.Start(Seconds(0.05));
        sinkApps1.Stop(Seconds(0.75));

        UdpClientHelper client0(res.ueIpIfaces.GetAddress(0), port0);
        client0.SetAttribute("MaxPackets", UintegerValue(40));
        client0.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        client0.SetAttribute("PacketSize", UintegerValue(300));
        auto clientApps0 = client0.Install(res.remoteHost);
        clientApps0.Start(Seconds(0.22));
        clientApps0.Stop(Seconds(0.70));

        UdpClientHelper client1(res.ueIpIfaces.GetAddress(1), port1);
        client1.SetAttribute("MaxPackets", UintegerValue(40));
        client1.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        client1.SetAttribute("PacketSize", UintegerValue(300));
        auto clientApps1 = client1.Install(res.remoteHost);
        clientApps1.Start(Seconds(0.22));
        clientApps1.Stop(Seconds(0.70));

        Simulator::Stop(Seconds(0.75));
        Simulator::Run();

        out.ue0CellId = ue0->GetRrc()->GetCellId();
        out.ue1CellId = ue1->GetRrc()->GetCellId();
        out.ue0RxBytes = DynamicCast<PacketSink>(sinkApps0.Get(0))->GetTotalRx();
        out.ue1RxBytes = DynamicCast<PacketSink>(sinkApps1.Get(0))->GetTotalRx();
        return out;
    }

    /**
     * Sub-test 3: Multi-UE asymmetric feeder-SNR isolation in both orderings (Sat 0 constrained /
     * Sat 1 clear AND Sat 0 clear / Sat 1 constrained), proving every UE experiences its own
     * serving satellite's cascaded feeder SNR and neither leaks nor disables the cascade.
     */
    void VerifyMultiUeAsymmetricSatelliteFeederSnrIsolation()
    {
        // Ordering A: Sat 0 constrained (~4 dB), Sat 1 clear-sky (~+56.5 dB)
        const TwoSatTwoUeResult ordA = RunTwoSatTwoUeAsymmetricFeeder(22.5, 75.0);
        NS_TEST_ASSERT_MSG_EQ(ordA.ue0CellId, ordA.sat0CellId, "Ord A: UE 0 must attach to Sat 0");
        NS_TEST_ASSERT_MSG_EQ(ordA.ue1CellId, ordA.sat1CellId, "Ord A: UE 1 must attach to Sat 1");
        NS_TEST_ASSERT_MSG_GT(ordA.feeder0Db, 2.5, "Ord A: Sat 0 feeder SNR must be ~4 dB");
        NS_TEST_ASSERT_MSG_LT(ordA.feeder0Db, 5.5, "Ord A: Sat 0 feeder SNR must be ~4 dB");
        NS_TEST_ASSERT_MSG_GT(ordA.feeder1Db, 50.0, "Ord A: Sat 1 feeder SNR must be > +50 dB");
        NS_TEST_ASSERT_MSG_GT(ordA.ue0Stats.sinrCount, 0u, "Ord A: UE 0 must record DL TBs");
        NS_TEST_ASSERT_MSG_GT(ordA.ue1Stats.sinrCount, 0u, "Ord A: UE 1 must record DL TBs");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(ordA.ue0Stats.MeanSinrDb(),
                                    ordA.feeder0Db + 0.5,
                                    "Ord A: UE 0 DL SINR must be capped by Sat 0's ~4 dB feeder "
                                    "(not masked by Sat 1's +56.5 dB feeder; meanSinrDb="
                                        << ordA.ue0Stats.MeanSinrDb() << ")");
        NS_TEST_EXPECT_MSG_GT(ordA.ue1Stats.MeanSinrDb(),
                              12.0,
                              "Ord A: UE 1 DL SINR on clear Sat 1 must remain > +12 dB "
                              "(meanSinrDb="
                                  << ordA.ue1Stats.MeanSinrDb() << ")");
        NS_TEST_EXPECT_MSG_GT(ordA.ue1Stats.MeanSinrDb() - ordA.ue0Stats.MeanSinrDb(),
                              8.0,
                              "Ord A: Clear Sat 1 UE 1 SINR must exceed constrained Sat 0 UE 0 "
                              "SINR by > 8 dB");
        NS_TEST_EXPECT_MSG_GT(ordA.ue0RxBytes, 0u, "Ord A: UE 0 must deliver DL UDP bytes");
        NS_TEST_EXPECT_MSG_GT(ordA.ue1RxBytes, 3000u, "Ord A: UE 1 must deliver > 3 kB DL UDP");

        // Ordering B: Sat 0 clear-sky (~+56.5 dB), Sat 1 constrained (~4 dB)
        const TwoSatTwoUeResult ordB = RunTwoSatTwoUeAsymmetricFeeder(75.0, 22.5);
        NS_TEST_ASSERT_MSG_EQ(ordB.ue0CellId, ordB.sat0CellId, "Ord B: UE 0 must attach to Sat 0");
        NS_TEST_ASSERT_MSG_EQ(ordB.ue1CellId, ordB.sat1CellId, "Ord B: UE 1 must attach to Sat 1");
        NS_TEST_ASSERT_MSG_GT(ordB.feeder0Db, 50.0, "Ord B: Sat 0 feeder SNR must be > +50 dB");
        NS_TEST_ASSERT_MSG_GT(ordB.feeder1Db, 2.5, "Ord B: Sat 1 feeder SNR must be ~4 dB");
        NS_TEST_ASSERT_MSG_LT(ordB.feeder1Db, 5.5, "Ord B: Sat 1 feeder SNR must be ~4 dB");
        NS_TEST_ASSERT_MSG_GT(ordB.ue0Stats.sinrCount, 0u, "Ord B: UE 0 must record DL TBs");
        NS_TEST_ASSERT_MSG_GT(ordB.ue1Stats.sinrCount, 0u, "Ord B: UE 1 must record DL TBs");
        NS_TEST_EXPECT_MSG_GT(ordB.ue0Stats.MeanSinrDb(),
                              12.0,
                              "Ord B: UE 0 DL SINR on clear Sat 0 must remain > +12 dB and must "
                              "not be capped by Sat 1's ~4 dB feeder (meanSinrDb="
                                  << ordB.ue0Stats.MeanSinrDb() << ")");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(ordB.ue1Stats.MeanSinrDb(),
                                    ordB.feeder1Db + 0.5,
                                    "Ord B: UE 1 DL SINR must be capped by Sat 1's ~4 dB feeder "
                                    "(meanSinrDb="
                                        << ordB.ue1Stats.MeanSinrDb() << ")");
        NS_TEST_EXPECT_MSG_GT(ordB.ue0Stats.MeanSinrDb() - ordB.ue1Stats.MeanSinrDb(),
                              8.0,
                              "Ord B: Clear Sat 0 UE 0 SINR must exceed constrained Sat 1 UE 1 "
                              "SINR by > 8 dB");
        NS_TEST_EXPECT_MSG_GT(ordB.ue0RxBytes, 3000u, "Ord B: UE 0 must deliver > 3 kB DL UDP");
        NS_TEST_EXPECT_MSG_GT(ordB.ue1RxBytes, 0u, "Ord B: UE 1 must deliver DL UDP bytes");
    }

    /**
     * Sub-test 4: Dynamic post-handover feeder-SNR transition. A UE initially served by clear-sky
     * Sat 0 (~+56.5 dB feeder) hands over via X2 to constrained Sat 1 (~4 dB feeder). Pre-HO
     * decoded DL SINR must reflect Sat 0 (> +12 dB), and post-HO decoded DL SINR must follow
     * target Sat 1 (<= feeder1Db + 0.5 dB), proving the UE is not permanently pinned to its
     * initial satellite's feeder controller.
     */
    void VerifyPostHandoverFeederSnrSwitchesToTargetSatellite()
    {
        DlTbStats preHo{MilliSeconds(220), MilliSeconds(440)};
        DlTbStats postHo{MilliSeconds(620), MilliSeconds(940)};
        uint32_t hoEndOkCount = 0;
        uint16_t hoTargetCellId = 0;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 0.05, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(10.0);
        helper->SetUseIdealRrc(true);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        res.nrHelper->AddX2Interface(satNodes);

        // Sat 0 clear-sky (+56.5 dB), Sat 1 constrained (~4 dB)
        res.feederControllers[0]->SetAttribute("GatewayEirpDbw", DoubleValue(75.0));
        res.feederControllers[1]->SetAttribute("GatewayEirpDbw", DoubleValue(22.5));
        const double feeder0Db = res.feederControllers[0]->ComputeFeederSnrDb();
        const double feeder1Db = res.feederControllers[1]->ComputeFeederSnrDb();
        NS_TEST_ASSERT_MSG_GT(feeder0Db, 50.0, "HO source Sat 0 feeder SNR must be > +50 dB");
        NS_TEST_ASSERT_MSG_GT(feeder1Db, 2.5, "HO target Sat 1 feeder SNR must be ~4 dB");
        NS_TEST_ASSERT_MSG_LT(feeder1Db, 5.5, "HO target Sat 1 feeder SNR must be ~4 dB");

        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));

        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](uint32_t* cnt, uint16_t* cidOut, uint64_t, uint16_t cid, uint16_t) {
                    ++(*cnt);
                    *cidOut = cid;
                },
                &hoEndOkCount,
                &hoTargetCellId));

        ue0->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](DlTbStats* pre, DlTbStats* post, RxPacketTraceParams p) {
                    const Time now = Simulator::Now();
                    pre->Record(now, p);
                    post->Record(now, p);
                },
                &preHo,
                &postHo));

        const uint16_t port = 9470;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.05));
        sinkApps.Stop(Seconds(0.95));

        UdpClientHelper client(res.ueIpIfaces.GetAddress(0), port);
        client.SetAttribute("MaxPackets", UintegerValue(80));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        client.SetAttribute("PacketSize", UintegerValue(300));
        auto clientApps = client.Install(res.remoteHost);
        clientApps.Start(Seconds(0.18));
        clientApps.Stop(Seconds(0.92));

        res.nrHelper->HandoverRequest(MilliSeconds(450), ue0, gnb0, gnb1);

        Simulator::Stop(Seconds(0.95));
        Simulator::Run();

        const uint64_t rxBytes = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_EQ(hoEndOkCount, 1u, "X2 handover from Sat 0 to Sat 1 must complete");
        NS_TEST_ASSERT_MSG_EQ(hoTargetCellId,
                              gnb1->GetCellId(),
                              "HandoverEndOk target cell must be Sat 1");
        NS_TEST_ASSERT_MSG_EQ(ue0->GetRrc()->GetCellId(),
                              gnb1->GetCellId(),
                              "UE serving cell after HO must be Sat 1");
        NS_TEST_ASSERT_MSG_GT(preHo.sinrCount,
                              0u,
                              "Pre-HO window on Sat 0 must record DL PDSCH TBs");
        NS_TEST_ASSERT_MSG_GT(postHo.sinrCount,
                              0u,
                              "Post-HO window on Sat 1 must record DL PDSCH TBs");
        NS_TEST_EXPECT_MSG_GT(preHo.MeanSinrDb(),
                              12.0,
                              "Pre-HO DL SINR on clear Sat 0 must be > +12 dB (meanSinrDb="
                                  << preHo.MeanSinrDb() << ")");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(postHo.MeanSinrDb(),
                                    feeder1Db + 0.5,
                                    "Post-HO DL SINR on constrained Sat 1 must be capped by "
                                    "Sat 1's ~4 dB feeder SNR (meanSinrDb="
                                        << postHo.MeanSinrDb() << ")");
        NS_TEST_EXPECT_MSG_GT(preHo.MeanSinrDb() - postHo.MeanSinrDb(),
                              8.0,
                              "Handover from clear Sat 0 to constrained Sat 1 must drop DL SINR "
                              "by > 8 dB");
        NS_TEST_EXPECT_MSG_GT(rxBytes,
                              3000u,
                              "DL UDP flow must deliver > 3 kB across transparent X2 handover");
    }

    void DoRun() override
    {
        VerifyThreeSatLeoConstellationNoBlackout();
        VerifyDirectRelayMultiSatAttachIsolation();
        VerifyMultiUeAsymmetricSatelliteFeederSnrIsolation();
        VerifyPostHandoverFeederSnrSwitchesToTargetSatellite();
    }
};

/**
 * @ingroup tests
 * @brief Locate the S1-U PointToPointChannel and endpoints connecting a satellite gNB node
 *        to the EPC SGW node.
 *
 * @param satNode Satellite gNB node.
 * @param sgwNode EPC SGW node.
 * @param satDevOut Optional output pointer for the satellite-side PointToPointNetDevice.
 * @param sgwDevOut Optional output pointer for the SGW-side PointToPointNetDevice.
 * @return The S1-U PointToPointChannel, or nullptr if not found.
 */
Ptr<PointToPointChannel>
FindS1uP2pChannel(Ptr<Node> satNode,
                  Ptr<Node> sgwNode,
                  Ptr<PointToPointNetDevice>* satDevOut = nullptr,
                  Ptr<PointToPointNetDevice>* sgwDevOut = nullptr)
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
                if (satDevOut)
                {
                    *satDevOut = p2pDev;
                }
                if (sgwDevOut)
                {
                    *sgwDevOut = DynamicCast<PointToPointNetDevice>(peerDev);
                }
                return ch;
            }
        }
    }
    return nullptr;
}

/**
 * @ingroup tests
 * @brief Read the Delay attribute of a PointToPointChannel.
 *
 * @param ch PointToPointChannel to inspect.
 * @return Configured propagation delay.
 */
Time
GetP2pChannelDelay(Ptr<PointToPointChannel> ch)
{
    TimeValue tv;
    ch->GetAttribute("Delay", tv);
    return tv.Get();
}

/**
 * @ingroup tests
 * @brief Read the PollRetransmitTimer attribute of the SRB1 RLC entity attached to an
 *        NrUeRrc or NrUeManager object.
 *
 * @param holder Object exposing the "Srb1" PointerValue attribute.
 * @param out Output parameter receiving PollRetransmitTimer when SRB1 RLC is present.
 * @return True if SRB1 and its RLC entity exist and expose PollRetransmitTimer.
 */
bool
ReadSrb1PollRetransmitTimer(Ptr<Object> holder, Time& out)
{
    if (!holder)
    {
        return false;
    }
    PointerValue srb1Ptr;
    if (!holder->GetAttributeFailSafe("Srb1", srb1Ptr))
    {
        return false;
    }
    Ptr<NrSignalingRadioBearerInfo> srb1 = srb1Ptr.Get<NrSignalingRadioBearerInfo>();
    if (!srb1 || !srb1->m_rlc)
    {
        return false;
    }
    TimeValue tv;
    if (!srb1->m_rlc->GetAttributeFailSafe("PollRetransmitTimer", tv))
    {
        return false;
    }
    out = tv.Get();
    return true;
}

/**
 * @ingroup tests
 * @brief Verify NrNtnHelper fixes for three 3GPP NTN configuration defects:
 *        (1) REGENERATIVE_FULL_GNB S1-U feeder-link propagation delay (3GPP TR 38.821 Sec. 5.2),
 *        (2) worst-case minElevationDeg CellSpecificKoffset provisioning (3GPP TS 38.213 Sec. 4.1),
 *        and (3) SRB1 NrRlcAm PollRetransmitTimer and NrGnbRrc handover timeout scaling across
 *        MEO and GEO orbits (3GPP TS 38.322 Sec. 5.3.3.4, 3GPP TS 38.331 Sec. 5.3.10.3).
 */
class NrNtnHelperS1uKoffsetSrb1HoConfigTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnHelperS1uKoffsetSrb1HoConfigTestCase()
        : TestCase("NrNtnHelper REGENERATIVE_FULL_GNB S1-U feeder delay, worst-case "
                   "CellSpecificKoffset, and MEO and GEO SRB1 RLC-AM and handover timeouts")
    {
    }

  private:
    /**
     * RAII cleanup guard closing sockets and destroying simulator state before local trace
     * targets unwind.
     */
    struct SocketAndSimGuard
    {
        std::vector<Ptr<Socket>> sockets; ///< Active sockets to close before Simulator::Destroy

        /**
         * Close registered sockets and destroy simulator state on scope exit.
         */
        ~SocketAndSimGuard()
        {
            for (auto& s : sockets)
            {
                if (s)
                {
                    s->SetRecvCallback(MakeNullCallback<void, Ptr<Socket>>());
                    s->Close();
                    s = nullptr;
                }
            }
            Simulator::Destroy();
        }
    };

    /**
     * Live S1-U packet transit delay recorder using PointToPointNetDevice PhyTxBegin/PhyRxEnd.
     */
    struct P2pTransitStats
    {
        std::map<uint64_t, Time> txTimes; ///< Packet UID to PhyTxBegin timestamp
        uint32_t samples{0};              ///< Completed packet transit count
        Time minTransit{Time::Max()};     ///< Minimum observed packet transit time
        Time maxTransit{Seconds(0)};      ///< Maximum observed packet transit time

        /**
         * Record packet transmission start on sender PointToPointNetDevice.
         *
         * @param p Transmitted packet.
         */
        void OnTxBegin(Ptr<const Packet> p)
        {
            if (p)
            {
                txTimes[p->GetUid()] = Simulator::Now();
            }
        }

        /**
         * Record packet reception end on receiver PointToPointNetDevice.
         *
         * @param p Received packet.
         */
        void OnRxEnd(Ptr<const Packet> p)
        {
            if (!p)
            {
                return;
            }
            auto it = txTimes.find(p->GetUid());
            if (it == txTimes.end())
            {
                return;
            }
            const Time transit = Simulator::Now() - it->second;
            txTimes.erase(it);
            ++samples;
            minTransit = std::min(minTransit, transit);
            maxTransit = std::max(maxTransit, transit);
        }
    };

    /**
     * End-to-end UDP echo latency tracker between remoteHost and UE.
     */
    struct EchoLatencyStats
    {
        bool reconfigDone{false};        ///< True once initial attach reconfiguration completes
        uint32_t dlRxCount{0};           ///< Probes received at UE
        uint32_t echoRxCount{0};         ///< Echo replies received back at remoteHost
        Time minDlOneWay{Time::Max()};   ///< Minimum remoteHost -> UE one-way latency
        Time maxDlOneWay{Seconds(0)};    ///< Maximum remoteHost -> UE one-way latency
        Time minE2eRtt{Time::Max()};     ///< Minimum remoteHost -> UE -> remoteHost RTT
        Time maxE2eRtt{Seconds(0)};      ///< Maximum remoteHost -> UE -> remoteHost RTT
    };

    /**
     * Live attach, SRB1 RLC-AM timer, RLF, and X2 handover observer state.
     */
    struct LiveHoObserver
    {
        bool ueSrb1Sampled{false};          ///< True once UE SRB1 PollRetransmitTimer was read
        Time ueSrb1PollRetx{Seconds(0)};    ///< Observed UE SRB1 PollRetransmitTimer
        bool gnb0Srb1Sampled{false};        ///< True once source gNB SRB1 PollRetransmitTimer read
        Time gnb0Srb1PollRetx{Seconds(0)};  ///< Observed source gNB SRB1 PollRetransmitTimer
        bool gnb1Srb1Sampled{false};        ///< True once target gNB SRB1 PollRetransmitTimer read
        Time gnb1Srb1PollRetx{Seconds(0)};  ///< Observed target gNB SRB1 PollRetransmitTimer
        bool initialReconfigDone{false};    ///< True once initial attach reconfiguration completes
        uint32_t rlfCount{0};               ///< Total UE RadioLinkFailure firings
        uint32_t rlcMaxRetxRlfCount{0};     ///< RLF_RLC_MAX_RETX firings
        uint32_t hoFailureJoiningCount{0};  ///< gNB HandoverFailureJoining firings
        uint32_t hoFailureLeavingCount{0};  ///< gNB HandoverFailureLeaving firings
        uint32_t hoEndOkCount{0};           ///< UE HandoverEndOk firings
        uint16_t hoTargetCellId{0};         ///< Target cell ID reported by UE HandoverEndOk
    };

    /**
     * Schedule a deterministic DL UDP burst from remoteHost to the UE IPv4 address.
     *
     * @param sock Bound UDP socket on remoteHost.
     * @param dest Destination UE Address.
     * @param startOffset Delay from Simulator::Now() before sending the first packet.
     * @param count Number of UDP packets to send.
     * @param interval Spacing between consecutive packets.
     */
    static void ScheduleDlBurst(Ptr<Socket> sock,
                                const Address& dest,
                                Time startOffset,
                                uint32_t count,
                                Time interval)
    {
        for (uint32_t k = 0; k < count; ++k)
        {
            Simulator::Schedule(startOffset + interval * k, [sock, dest]() {
                if (sock)
                {
                    sock->SendTo(Create<Packet>(300), 0, dest);
                }
            });
        }
    }

    /**
     * Sub-test 1A: GEO 35,786 km REGENERATIVE_FULL_GNB S1-U P2P channel delay (~119.37 ms vs
     * buggy 2 ms), live DL/UL S1-U GTP-U packet transit delay, live DL one-way latency
     * (~238.7 ms), and live E2E UDP echo RTT (~477.5 ms, not ~242.7 ms).
     */
    void VerifyGeoRegenerativeS1uDelayAndLiveE2eRtt()
    {
        P2pTransitStats dlS1uStats;
        P2pTransitStats ulS1uStats;
        EchoLatencyStats echoStats;
        SocketAndSimGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 35786000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
        gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gwMob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::GEO_35786);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_GEO);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetExtraLinkMarginDb(10.0);
        helper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        NS_TEST_ASSERT_MSG_EQ(res.feederControllers.size(),
                              1u,
                              "GEO REGENERATIVE_FULL_GNB must create 1 feeder controller");
        NS_TEST_ASSERT_MSG_EQ(res.s1apProxies.size(),
                              1u,
                              "GEO REGENERATIVE_FULL_GNB must create 1 S1-AP delay proxy");

        Ptr<PointToPointNetDevice> satS1uDev;
        Ptr<PointToPointNetDevice> sgwS1uDev;
        Ptr<PointToPointChannel> s1uCh = FindS1uP2pChannel(satNodes.Get(0),
                                                           res.epcHelper->GetSgwNode(),
                                                           &satS1uDev,
                                                           &sgwS1uDev);
        NS_TEST_ASSERT_MSG_NE(s1uCh, nullptr, "Satellite gNB must have S1-U PointToPointChannel");
        NS_TEST_ASSERT_MSG_NE(satS1uDev, nullptr, "Satellite S1-U P2P NetDevice must exist");
        NS_TEST_ASSERT_MSG_NE(sgwS1uDev, nullptr, "SGW S1-U P2P NetDevice must exist");

        const Time expectedFeederDelay = res.feederControllers[0]->GetCurrentOneWayDelay();
        const Time serviceOneWay = res.delayModel->GetDelay(satMob, ueMob);
        NS_TEST_ASSERT_MSG_GT(expectedFeederDelay,
                              MilliSeconds(115),
                              "GEO nadir feeder one-way delay must be ~119.37 ms");

        const Time configuredS1uDelay = GetP2pChannelDelay(s1uCh);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            configuredS1uDelay.GetSeconds(),
            expectedFeederDelay.GetSeconds(),
            0.001,
            "GEO REGENERATIVE_FULL_GNB S1-U PointToPointChannel Delay must match satellite-to-GW "
            "feeder delay (~119.37 ms), not hardcoded 2 ms (actual="
                << configuredS1uDelay.As(Time::MS)
                << ", expected=" << expectedFeederDelay.As(Time::MS) << ")");

        sgwS1uDev->TraceConnectWithoutContext(
            "PhyTxBegin",
            MakeCallback(&P2pTransitStats::OnTxBegin, &dlS1uStats));
        satS1uDev->TraceConnectWithoutContext(
            "PhyRxEnd",
            MakeCallback(&P2pTransitStats::OnRxEnd, &dlS1uStats));
        satS1uDev->TraceConnectWithoutContext(
            "PhyTxBegin",
            MakeCallback(&P2pTransitStats::OnTxBegin, &ulS1uStats));
        sgwS1uDev->TraceConnectWithoutContext(
            "PhyRxEnd",
            MakeCallback(&P2pTransitStats::OnRxEnd, &ulS1uStats));

        const uint16_t echoPort = 9510;
        Ptr<Socket> ueEchoSock =
            Socket::CreateSocket(ueNodes.Get(0), TypeId::LookupByName("ns3::UdpSocketFactory"));
        Ptr<Socket> remoteSock =
            Socket::CreateSocket(res.remoteHost, TypeId::LookupByName("ns3::UdpSocketFactory"));
        cleanupGuard.sockets.push_back(ueEchoSock);
        cleanupGuard.sockets.push_back(remoteSock);

        ueEchoSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), echoPort));
        remoteSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 0));

        ueEchoSock->SetRecvCallback(MakeBoundCallback(
            +[](EchoLatencyStats* st, Ptr<Socket> sock) {
                Address from;
                while (Ptr<Packet> p = sock->RecvFrom(from))
                {
                    if (p->GetSize() < sizeof(int64_t))
                    {
                        continue;
                    }
                    uint8_t buf[64]{};
                    const uint32_t n = std::min<uint32_t>(p->GetSize(), sizeof(buf));
                    p->CopyData(buf, n);
                    int64_t txNs = 0;
                    std::memcpy(&txNs, buf, sizeof(int64_t));
                    const Time dlOneWay = Simulator::Now() - NanoSeconds(txNs);
                    ++st->dlRxCount;
                    st->minDlOneWay = std::min(st->minDlOneWay, dlOneWay);
                    st->maxDlOneWay = std::max(st->maxDlOneWay, dlOneWay);
                    sock->SendTo(Create<Packet>(buf, n), 0, from);
                }
            },
            &echoStats));

        remoteSock->SetRecvCallback(MakeBoundCallback(
            +[](EchoLatencyStats* st, Ptr<Socket> sock) {
                Address from;
                while (Ptr<Packet> p = sock->RecvFrom(from))
                {
                    if (p->GetSize() < sizeof(int64_t))
                    {
                        continue;
                    }
                    uint8_t buf[sizeof(int64_t)]{};
                    p->CopyData(buf, sizeof(buf));
                    int64_t txNs = 0;
                    std::memcpy(&txNs, buf, sizeof(int64_t));
                    const Time rtt = Simulator::Now() - NanoSeconds(txNs);
                    ++st->echoRxCount;
                    st->minE2eRtt = std::min(st->minE2eRtt, rtt);
                    st->maxE2eRtt = std::max(st->maxE2eRtt, rtt);
                }
            },
            &echoStats));

        const Address ueDest = InetSocketAddress(res.ueIpIfaces.GetAddress(0), echoPort);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        gnb0->GetRrc()->TraceConnectWithoutContext(
            "ConnectionReconfiguration",
            MakeBoundCallback(
                +[](EchoLatencyStats* st,
                    Ptr<Socket> rSock,
                    Address dest,
                    uint64_t,
                    uint16_t,
                    uint16_t) {
                    if (st->reconfigDone)
                    {
                        return;
                    }
                    st->reconfigDone = true;
                    for (uint32_t k = 0; k < 5; ++k)
                    {
                        Simulator::Schedule(
                            MilliSeconds(100 + k * 150),
                            [rSock, dest]() {
                                uint8_t buf[64];
                                std::memset(buf, 0xAB, sizeof(buf));
                                const int64_t nowNs = Simulator::Now().GetNanoSeconds();
                                std::memcpy(buf, &nowNs, sizeof(int64_t));
                                rSock->SendTo(Create<Packet>(buf, sizeof(buf)), 0, dest);
                            });
                    }
                },
                &echoStats,
                remoteSock,
                ueDest));

        Simulator::Stop(Seconds(4.5));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(echoStats.reconfigDone,
                              true,
                              "GEO REGENERATIVE_FULL_GNB UE must complete attach reconfiguration");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(echoStats.dlRxCount,
                                    3u,
                                    "GEO REGENERATIVE_FULL_GNB UE must receive >= 3 DL probes");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            echoStats.echoRxCount,
            3u,
            "GEO REGENERATIVE_FULL_GNB remoteHost must receive >= 3 echoed probes");

        NS_TEST_EXPECT_MSG_GT(dlS1uStats.samples,
                              0u,
                              "DL S1-U P2P link must observe live GTP-U packets");
        NS_TEST_EXPECT_MSG_GT(ulS1uStats.samples,
                              0u,
                              "UL S1-U P2P link must observe live GTP-U packets");
        if (dlS1uStats.samples > 0)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlS1uStats.minTransit,
                expectedFeederDelay - MilliSeconds(1),
                "Live DL S1-U GTP-U transit must incur ~119.4 ms feeder delay (observed="
                    << dlS1uStats.minTransit.As(Time::MS) << ")");
        }
        if (ulS1uStats.samples > 0)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                ulS1uStats.minTransit,
                expectedFeederDelay - MilliSeconds(1),
                "Live UL S1-U GTP-U transit must incur ~119.4 ms feeder delay (observed="
                    << ulS1uStats.minTransit.As(Time::MS) << ")");
        }

        const Time minExpectedDlOneWay = serviceOneWay + expectedFeederDelay - MilliSeconds(1);
        const Time minExpectedE2eRtt =
            (serviceOneWay + expectedFeederDelay) * 2 - MilliSeconds(2);
        if (echoStats.dlRxCount > 0)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                echoStats.minDlOneWay,
                minExpectedDlOneWay,
                "GEO REGENERATIVE_FULL_GNB E2E DL one-way latency must include both service and "
                "feeder hops (~238.7 ms, not ~121 ms; observed="
                    << echoStats.minDlOneWay.As(Time::MS) << ")");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                echoStats.minDlOneWay,
                MilliSeconds(350),
                "GEO REGENERATIVE_FULL_GNB E2E DL one-way latency must remain bounded (observed="
                    << echoStats.minDlOneWay.As(Time::MS) << ")");
        }
        if (echoStats.echoRxCount > 0)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                echoStats.minE2eRtt,
                minExpectedE2eRtt,
                "GEO REGENERATIVE_FULL_GNB live E2E RTT must include full 2-hop service + feeder "
                "propagation (>= 475.5 ms, not ~242.7 ms; observed="
                    << echoStats.minE2eRtt.As(Time::MS) << ")");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                echoStats.minE2eRtt,
                MilliSeconds(1500),
                "GEO REGENERATIVE_FULL_GNB live E2E RTT must remain bounded (observed="
                    << echoStats.minE2eRtt.As(Time::MS) << ")");
        }
    }

    /**
     * Sub-test 1B: MEO 10,000 km REGENERATIVE_FULL_GNB slanted-GW and asymmetric multi-sat
     * S1-U delays must reflect each satellite's true slant-range d(sat, gw)/c rather than
     * hardcoded 2 ms or nadir-only altitude/c.
     */
    void VerifyMeoSlantedAndMultiSatRegenerativeS1uDelays()
    {
        // Part 1: Single MEO satellite with slanted gateway at ~45 deg longitude offset.
        {
            SocketAndSimGuard cleanupGuard;
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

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

            NodeContainer gwNodes;
            gwNodes.Create(1);
            Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
            gwMob->SetGeographicPosition(Vector(0.0, 45.0, 0.0));
            gwNodes.Get(0)->AggregateObject(gwMob);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::MEO_10000);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_MEO);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);

            NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, false);
            Ptr<PointToPointChannel> s1uCh =
                FindS1uP2pChannel(satNodes.Get(0), res.epcHelper->GetSgwNode());
            NS_TEST_ASSERT_MSG_NE(s1uCh, nullptr, "MEO sat 0 must have S1-U PointToPointChannel");

            const Time expectedFeeder = res.feederControllers[0]->GetCurrentOneWayDelay();
            const Time actualS1u = GetP2pChannelDelay(s1uCh);
            NS_TEST_ASSERT_MSG_GT(expectedFeeder,
                                  MilliSeconds(40),
                                  "Slanted MEO feeder delay at 45 deg offset must exceed 40 ms");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                actualS1u.GetSeconds(),
                expectedFeeder.GetSeconds(),
                0.001,
                "Slanted-GW MEO REGENERATIVE_FULL_GNB S1-U delay must match true d(sat, gw)/c "
                "(actual="
                    << actualS1u.As(Time::MS) << ", expected=" << expectedFeeder.As(Time::MS)
                    << ")");
        }

        // Part 2: 2 MEO satellites with asymmetric feeder ranges to shared GW 0.
        {
            SocketAndSimGuard cleanupGuard;
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(2);
            Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
            sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 10000000.0));
            satNodes.Get(0)->AggregateObject(sat0Mob);

            Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
            sat1Mob->SetGeographicPosition(Vector(0.0, 45.0, 10000000.0));
            satNodes.Get(1)->AggregateObject(sat1Mob);

            NodeContainer ueNodes;
            ueNodes.Create(1);
            Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
            ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            ueNodes.Get(0)->AggregateObject(ueMob);

            NodeContainer gwNodes;
            gwNodes.Create(1);
            Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
            gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            gwNodes.Get(0)->AggregateObject(gwMob);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::MEO_10000);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_MEO);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);

            NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, false);
            Ptr<PointToPointChannel> s1uCh0 =
                FindS1uP2pChannel(satNodes.Get(0), res.epcHelper->GetSgwNode());
            Ptr<PointToPointChannel> s1uCh1 =
                FindS1uP2pChannel(satNodes.Get(1), res.epcHelper->GetSgwNode());
            NS_TEST_ASSERT_MSG_NE(s1uCh0, nullptr, "Multi-sat MEO sat 0 S1-U channel must exist");
            NS_TEST_ASSERT_MSG_NE(s1uCh1, nullptr, "Multi-sat MEO sat 1 S1-U channel must exist");

            const Time expected0 = res.feederControllers[0]->GetCurrentOneWayDelay();
            const Time expected1 = res.feederControllers[1]->GetCurrentOneWayDelay();
            const Time actual0 = GetP2pChannelDelay(s1uCh0);
            const Time actual1 = GetP2pChannelDelay(s1uCh1);
            NS_TEST_ASSERT_MSG_GT(expected1 - expected0,
                                  MilliSeconds(8),
                                  "Slanted Sat 1 feeder delay must exceed nadir Sat 0 by > 8 ms");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                actual0.GetSeconds(),
                expected0.GetSeconds(),
                0.001,
                "Sat 0 S1-U delay must match Sat 0 feeder delay (actual="
                    << actual0.As(Time::MS) << ", expected=" << expected0.As(Time::MS) << ")");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                actual1.GetSeconds(),
                expected1.GetSeconds(),
                0.001,
                "Sat 1 S1-U delay must match Sat 1 slanted feeder delay (actual="
                    << actual1.As(Time::MS) << ", expected=" << expected1.As(Time::MS) << ")");
        }
    }

    /**
     * Sub-test 1C: Verify TRANSPARENT (feeder already in 2-hop radio delay) and REGENERATIVE_DU
     * (feeder already in F1-U proxy) do NOT double-count satellite feeder delay on S1-U.
     */
    void VerifyTransparentAndSplitDuDoNotDoubleCountS1uFeederDelay()
    {
        // GEO Transparent: S1-U must remain 0 ms (gNB co-located with terrestrial gateway).
        {
            SocketAndSimGuard cleanupGuard;
            Config::Reset();
            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::GEO_35786);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_GEO);
            helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            Ptr<PointToPointChannel> s1uCh =
                FindS1uP2pChannel(satNodes.Get(0), res.epcHelper->GetSgwNode());
            NS_TEST_ASSERT_MSG_NE(s1uCh, nullptr, "GEO TRANSPARENT S1-U channel must exist");
            NS_TEST_EXPECT_MSG_EQ(GetP2pChannelDelay(s1uCh),
                                  Seconds(0),
                                  "GEO TRANSPARENT S1-U delay must stay 0 ms to avoid "
                                  "double-counting 2-hop feeder delay");
        }

        // GEO Regenerative Split DU: F1-U carries feeder delay, so CU-to-SGW S1-U is terrestrial.
        {
            SocketAndSimGuard cleanupGuard;
            Config::Reset();
            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::GEO_35786);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_GEO);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            Ptr<PointToPointChannel> s1uCh =
                FindS1uP2pChannel(satNodes.Get(0), res.epcHelper->GetSgwNode());
            NS_TEST_ASSERT_MSG_NE(s1uCh, nullptr, "GEO REGENERATIVE_DU S1-U channel must exist");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                GetP2pChannelDelay(s1uCh),
                MilliSeconds(5),
                "GEO REGENERATIVE_DU S1-U delay must remain terrestrial (<= 5 ms) because F1-U "
                "already models the satellite-to-gateway feeder hop");
        }
    }

    /**
     * Sub-test 2A: Default-nadir InstallScenario() across LEO-1200, MEO-10000, GEO-35786, and
     * custom MinElevationDeg=5 deg must provision CellSpecificKoffset >= ceil(worstCaseRtt /
     * slotPeriod) on both DL and UL BWPs and keep HarqTimeoutSlots > CellSpecificKoffset.
     */
    void VerifyWorstCaseMinElevationKoffsetMatrix()
    {
        struct CaseSpec
        {
            const char* label;                ///< Diagnostic case label
            NrNtnOrbitPresetId orbitId;       ///< Orbit preset ID
            NrNtnTerminalPresetId terminalId; ///< Terminal preset ID
            NrNtnPayloadType payloadType;     ///< Payload architecture
            double minElevOverrideDeg;        ///< Negative to use preset default minElevationDeg
        };

        const std::vector<CaseSpec> cases = {
            {"LEO-1200 Transparent VSAT (mu=2, 10 deg)",
             NrNtnOrbitPresetId::LEO_1200,
             NrNtnTerminalPresetId::VSAT_KABAND_LEO,
             NrNtnPayloadType::TRANSPARENT,
             -1.0},
            {"LEO-1200 Transparent Handheld (mu=0, 10 deg)",
             NrNtnOrbitPresetId::LEO_1200,
             NrNtnTerminalPresetId::HANDHELD_SBAND_FDD,
             NrNtnPayloadType::TRANSPARENT,
             -1.0},
            {"MEO-10000 Transparent VSAT (mu=2, 10 deg)",
             NrNtnOrbitPresetId::MEO_10000,
             NrNtnTerminalPresetId::VSAT_KABAND_MEO,
             NrNtnPayloadType::TRANSPARENT,
             -1.0},
            {"MEO-10000 Regenerative VSAT (mu=2, 10 deg)",
             NrNtnOrbitPresetId::MEO_10000,
             NrNtnTerminalPresetId::VSAT_KABAND_MEO,
             NrNtnPayloadType::REGENERATIVE_FULL_GNB,
             -1.0},
            {"GEO-35786 Transparent VSAT (mu=2, 10 deg)",
             NrNtnOrbitPresetId::GEO_35786,
             NrNtnTerminalPresetId::VSAT_KABAND_GEO,
             NrNtnPayloadType::TRANSPARENT,
             -1.0},
            {"GEO-35786 Regenerative VSAT (mu=2, 10 deg)",
             NrNtnOrbitPresetId::GEO_35786,
             NrNtnTerminalPresetId::VSAT_KABAND_GEO,
             NrNtnPayloadType::REGENERATIVE_FULL_GNB,
             -1.0},
            {"LEO-600 Transparent VSAT (mu=2, custom 5 deg)",
             NrNtnOrbitPresetId::LEO_600,
             NrNtnTerminalPresetId::VSAT_KABAND_LEO,
             NrNtnPayloadType::TRANSPARENT,
             5.0},
        };

        for (const auto& c : cases)
        {
            SocketAndSimGuard simGuard;
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(c.orbitId);
            helper->SetTerminalPreset(c.terminalId);
            helper->SetPayloadType(c.payloadType);
            if (c.minElevOverrideDeg >= 0.0)
            {
                helper->SetMinElevationDeg(c.minElevOverrideDeg);
            }

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            const bool isTransparent = (c.payloadType == NrNtnPayloadType::TRANSPARENT);
            const double minElevDeg =
                (c.minElevOverrideDeg >= 0.0) ? c.minElevOverrideDeg : res.orbitPreset.minElevationDeg;
            const Time worstOneWay =
                NrNtnTerminalPresets::ComputeMaxOneWayDelay(res.orbitPreset.altitudeKm,
                                                            minElevDeg,
                                                            isTransparent);
            const Time worstRtt = worstOneWay * 2;
            const Time slotPeriod = MicroSeconds(1000 >> res.terminalPreset.numerology);
            const uint32_t minRequiredSlots =
                NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(worstRtt, slotPeriod, 0);

            Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            NS_TEST_ASSERT_MSG_NE(gnb, nullptr, std::string(c.label) + ": gNB must exist");

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                res.kOffsetSlots,
                minRequiredSlots,
                std::string(c.label) + ": CellSpecificKoffset must cover worst-case minElevationDeg "
                                       "RTT (actual="
                    << res.kOffsetSlots << " slots ["
                    << (slotPeriod * res.kOffsetSlots).As(Time::MS) << "], minRequired="
                    << minRequiredSlots << " slots [" << worstRtt.As(Time::MS) << "])");
            NS_TEST_EXPECT_MSG_EQ(gnb->GetPhy(0)->GetCellSpecificKoffset(),
                                  res.kOffsetSlots,
                                  std::string(c.label) + ": DL PHY CellSpecificKoffset mismatch");
            NS_TEST_EXPECT_MSG_EQ(gnb->GetPhy(1)->GetCellSpecificKoffset(),
                                  res.kOffsetSlots,
                                  std::string(c.label) + ": UL PHY CellSpecificKoffset mismatch");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                res.kOffsetSlots,
                16384u,
                std::string(c.label) + ": CellSpecificKoffset must fit NrGnbPhy checker limit");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                slotPeriod * res.kOffsetSlots,
                worstRtt * 2 + MilliSeconds(100),
                std::string(c.label) + ": CellSpecificKoffset must not be grossly over-provisioned");

            for (uint32_t cc = 0; cc < 2; ++cc)
            {
                auto sched = DynamicCast<NrMacSchedulerNs3>(gnb->GetScheduler(cc));
                NS_TEST_ASSERT_MSG_NE(sched, nullptr, std::string(c.label) + ": scheduler missing");
                UintegerValue harqTimeout;
                sched->GetAttribute("HarqTimeoutSlots", harqTimeout);
                NS_TEST_EXPECT_MSG_GT(
                    harqTimeout.Get(),
                    res.kOffsetSlots,
                    std::string(c.label) + ": HarqTimeoutSlots must exceed CellSpecificKoffset");
            }
        }
    }

    /**
     * Sub-test 2B: Live LEO-1200 Transparent (VSAT_KABAND_LEO, mu=2) installed with t=0 nadir
     * geometry and then moved to ~11.3 deg elevation (> 10 deg minElevationDeg, actual 2-hop
     * RTT ~40.5 ms = ~162 slots > buggy nadir K_offset 137 slots = 34.25 ms). Both initial
     * attach and bidirectional DL + UL UDP delivery must succeed without past-slot drops.
     */
    void VerifyLowElevationTransparentTrafficAfterNadirInstall()
    {
        SocketAndSimGuard simGuard;
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 1200000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
        gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gwMob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_1200);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_LEO);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(10.0);
        helper->SetUseIdealRrc(false);
        helper->SetAntennaTrackingInterval(MilliSeconds(20));

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);

        // Simulate orbital pass from t=0 nadir to low elevation (~11.3 deg > 10 deg cutoff).
        ueMob->SetGeographicPosition(Vector(23.0, 0.0, 0.0));
        gwMob->SetGeographicPosition(Vector(-23.0, 0.0, 0.0));

        const Vector satPos = aerospace::GetEcefPosition(satMob);
        const Vector uePos = aerospace::GetEcefPosition(ueMob);
        const Vector gwPos = aerospace::GetEcefPosition(gwMob);
        const double ueElevDeg =
            AerospaceSatelliteAttitude::ComputeElevationAngleDeg(uePos, satPos);
        const double gwElevDeg =
            AerospaceSatelliteAttitude::ComputeElevationAngleDeg(gwPos, satPos);
        NS_TEST_ASSERT_MSG_GT(ueElevDeg, 10.5, "Low-elevation UE must remain above 10 deg cutoff");
        NS_TEST_ASSERT_MSG_LT(ueElevDeg, 13.0, "Low-elevation UE must be near 11 deg elevation");
        NS_TEST_ASSERT_MSG_GT(gwElevDeg, 10.5, "Low-elevation GW must remain above 10 deg cutoff");
        NS_TEST_ASSERT_MSG_LT(gwElevDeg, 13.0, "Low-elevation GW must be near 11 deg elevation");

        const Time lowElevRtt = res.delayModel->GetDelay(satMob, ueMob) * 2;
        NS_TEST_ASSERT_MSG_GT(lowElevRtt,
                              MilliSeconds(38),
                              "Low-elevation LEO-1200 Transparent 2-hop RTT must exceed 38 ms");

        // Re-aim satellite and UE directional dishes and refresh transparent relay SIB19 common TA.
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        for (uint32_t cc = 0; cc < gnb0->GetCcMapSize(); ++cc)
        {
            Ptr<UniformPlanarArray> satUpa =
                DynamicCast<UniformPlanarArray>(gnb0->GetPhy(cc)->GetSpectrumPhy()->GetAntenna());
            AerospaceSatelliteAttitude::SteerArrayToward(satUpa, satPos, uePos);
        }
        for (uint32_t cc = 0; cc < ue0->GetCcMapSize(); ++cc)
        {
            Ptr<UniformPlanarArray> ueUpa =
                DynamicCast<UniformPlanarArray>(ue0->GetPhy(cc)->GetSpectrumPhy()->GetAntenna());
            AerospaceSatelliteAttitude::SteerArrayToward(ueUpa, uePos, satPos);
        }
        res.relays[0]->Start(MilliSeconds(40));

        const uint16_t dlPort = 9520;
        const uint16_t ulPort = 9521;
        PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSinkHelper.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSinkHelper.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(1.05));
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(Seconds(1.05));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(40));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        dlClient.SetAttribute("PacketSize", UintegerValue(300));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.40));
        dlClientApps.Stop(Seconds(0.90));

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(40));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        ulClient.SetAttribute("PacketSize", UintegerValue(300));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.40));
        ulClientApps.Stop(Seconds(0.90));

        Simulator::Stop(Seconds(1.05));
        Simulator::Run();

        const uint64_t dlRx = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "Low-elevation LEO-1200 Transparent UE must complete attach "
                              "(CellSpecificKoffset="
                                  << res.kOffsetSlots << " slots, RTT=" << lowElevRtt.As(Time::MS)
                                  << ")");
        NS_TEST_EXPECT_MSG_GT(dlRx,
                              2000u,
                              "Low-elevation LEO-1200 Transparent link must deliver > 2 kB DL UDP");
        NS_TEST_EXPECT_MSG_GT(ulRx,
                              2000u,
                              "Low-elevation LEO-1200 Transparent link must deliver > 2 kB UL UDP");
    }

    /**
     * Sub-test 3A: Verify NrGnbRrc HandoverJoiningTimeoutDuration and
     * HandoverLeavingTimeoutDuration are scaled beyond 2 * worstCaseRtt across MEO and GEO
     * (including both useNtnRlcAm=true and useNtnRlcAm=false).
     */
    void VerifyHoTimeoutConfigMatrix()
    {
        struct ConfigCase
        {
            const char* label;                ///< Diagnostic case label
            NrNtnOrbitPresetId orbitId;       ///< Orbit preset ID
            NrNtnTerminalPresetId terminalId; ///< Terminal preset ID
            NrNtnPayloadType payloadType;     ///< Payload architecture
            bool forceDisableNtnRlcAm;        ///< True to call SetUseNtnRlcAm(false)
        };

        const std::vector<ConfigCase> cases = {
            {"MEO-10000 Transparent (useNtnRlcAm=true)",
             NrNtnOrbitPresetId::MEO_10000,
             NrNtnTerminalPresetId::VSAT_KABAND_MEO,
             NrNtnPayloadType::TRANSPARENT,
             false},
            {"MEO-10000 Transparent (useNtnRlcAm=false)",
             NrNtnOrbitPresetId::MEO_10000,
             NrNtnTerminalPresetId::VSAT_KABAND_MEO,
             NrNtnPayloadType::TRANSPARENT,
             true},
            {"GEO-35786 Regenerative (useNtnRlcAm=true)",
             NrNtnOrbitPresetId::GEO_35786,
             NrNtnTerminalPresetId::VSAT_KABAND_GEO,
             NrNtnPayloadType::REGENERATIVE_FULL_GNB,
             false},
            {"GEO-35786 Transparent (useNtnRlcAm=true)",
             NrNtnOrbitPresetId::GEO_35786,
             NrNtnTerminalPresetId::VSAT_KABAND_GEO,
             NrNtnPayloadType::TRANSPARENT,
             false},
        };

        for (const auto& c : cases)
        {
            SocketAndSimGuard cleanupGuard;
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(c.orbitId);
            helper->SetTerminalPreset(c.terminalId);
            helper->SetPayloadType(c.payloadType);
            if (c.forceDisableNtnRlcAm)
            {
                helper->SetUseNtnRlcAm(false);
            }

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            const bool isTransparent = (c.payloadType == NrNtnPayloadType::TRANSPARENT);
            const Time worstRtt =
                NrNtnTerminalPresets::ComputeMaxOneWayDelay(res.orbitPreset.altitudeKm,
                                                            res.orbitPreset.minElevationDeg,
                                                            isTransparent) *
                2;

            Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            NS_TEST_ASSERT_MSG_NE(gnb, nullptr, std::string(c.label) + ": gNB must exist");
            NS_TEST_ASSERT_MSG_NE(gnb->GetRrc(), nullptr, std::string(c.label) + ": gNB RRC null");

            TimeValue hoJoining;
            TimeValue hoLeaving;
            gnb->GetRrc()->GetAttribute("HandoverJoiningTimeoutDuration", hoJoining);
            gnb->GetRrc()->GetAttribute("HandoverLeavingTimeoutDuration", hoLeaving);

            NS_TEST_EXPECT_MSG_GT(
                hoJoining.Get(),
                worstRtt * 2,
                std::string(c.label) +
                    ": HandoverJoiningTimeoutDuration must exceed 2 * worstCaseRtt so X2 HO "
                    "cannot expire in flight (actual="
                    << hoJoining.Get().As(Time::MS)
                    << ", 2*worstRtt=" << (worstRtt * 2).As(Time::MS) << ")");
            NS_TEST_EXPECT_MSG_GT(
                hoLeaving.Get(),
                worstRtt * 2,
                std::string(c.label) +
                    ": HandoverLeavingTimeoutDuration must exceed 2 * worstCaseRtt so source "
                    "context survives until X2 UE Context Release (actual="
                    << hoLeaving.Get().As(Time::MS)
                    << ", 2*worstRtt=" << (worstRtt * 2).As(Time::MS) << ")");
        }
    }

    /**
     * Run a live 2-satellite Real-RRC attach + SRB1 RLC-AM inspection + X2 handover scenario
     * with RlcMaxRetxTriggersRlf=true (3GPP TS 38.331 Sec. 5.3.10.3).
     *
     * @param label Diagnostic prefix for assertion messages.
     * @param orbitId Orbit preset ID.
     * @param terminalId Terminal preset ID.
     * @param payloadType Payload architecture.
     * @param altitudeM Satellite altitude in meters.
     * @param extraLinkMarginDb Optional extra link margin in dB.
     * @param stopTime Simulation stop time.
     * @param dlPort UDP port for post-HO DL verification burst.
     */
    void RunLiveTwoSatAttachAndX2Handover(const std::string& label,
                                          NrNtnOrbitPresetId orbitId,
                                          NrNtnTerminalPresetId terminalId,
                                          NrNtnPayloadType payloadType,
                                          double altitudeM,
                                          double extraLinkMarginDb,
                                          Time stopTime,
                                          uint16_t dlPort)
    {
        LiveHoObserver obs;
        SocketAndSimGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, altitudeM));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 0.05, altitudeM));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(orbitId);
        helper->SetTerminalPreset(terminalId);
        helper->SetPayloadType(payloadType);
        helper->SetUseIdealRrc(false);
        if (extraLinkMarginDb > 0.0)
        {
            helper->SetExtraLinkMarginDb(extraLinkMarginDb);
        }

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        res.nrHelper->AddX2Interface(satNodes);

        const bool isTransparent = (payloadType == NrNtnPayloadType::TRANSPARENT);
        const Time worstRtt =
            NrNtnTerminalPresets::ComputeMaxOneWayDelay(res.orbitPreset.altitudeKm,
                                                        res.orbitPreset.minElevationDeg,
                                                        isTransparent) *
            2;

        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));

        // Activate 3GPP TS 38.331 Sec. 5.3.10.3 RLC max-retx RLF detection on the UE.
        ue0->GetRrc()->SetAttribute("RlcMaxRetxTriggersRlf", BooleanValue(true));

        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.05));
        sinkApps.Stop(stopTime);

        Ptr<Socket> remoteTxSock =
            Socket::CreateSocket(res.remoteHost, TypeId::LookupByName("ns3::UdpSocketFactory"));
        remoteTxSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 0));
        cleanupGuard.sockets.push_back(remoteTxSock);
        const Address ueDest = InetSocketAddress(res.ueIpIfaces.GetAddress(0), dlPort);

        ue0->GetRrc()->TraceConnectWithoutContext(
            "Srb1Created",
            MakeBoundCallback(
                +[](LiveHoObserver* o,
                    Ptr<NrUeRrc> ueRrc,
                    uint64_t,
                    uint16_t,
                    uint16_t) {
                    if (!o->ueSrb1Sampled)
                    {
                        o->ueSrb1Sampled = ReadSrb1PollRetransmitTimer(ueRrc, o->ueSrb1PollRetx);
                    }
                },
                &obs,
                ue0->GetRrc()));

        gnb0->GetRrc()->TraceConnectWithoutContext(
            "NewUeContext",
            MakeBoundCallback(
                +[](LiveHoObserver* o, Ptr<NrGnbRrc> gnbRrc, uint16_t, uint16_t rnti) {
                    if (!o->gnb0Srb1Sampled && gnbRrc->HasUeManager(rnti))
                    {
                        o->gnb0Srb1Sampled =
                            ReadSrb1PollRetransmitTimer(gnbRrc->GetUeManager(rnti),
                                                        o->gnb0Srb1PollRetx);
                    }
                },
                &obs,
                gnb0->GetRrc()));

        gnb0->GetRrc()->TraceConnectWithoutContext(
            "ConnectionReconfiguration",
            MakeBoundCallback(
                +[](LiveHoObserver* o,
                    Ptr<NrHelper> nrHelper,
                    Ptr<NrUeNetDevice> ueDev,
                    Ptr<NrGnbNetDevice> srcGnb,
                    Ptr<NrGnbNetDevice> tgtGnb,
                    uint64_t,
                    uint16_t,
                    uint16_t) {
                    if (o->initialReconfigDone)
                    {
                        return;
                    }
                    o->initialReconfigDone = true;
                    nrHelper->HandoverRequest(MilliSeconds(50), ueDev, srcGnb, tgtGnb);
                },
                &obs,
                res.nrHelper,
                ue0,
                gnb0,
                gnb1));

        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](LiveHoObserver* o, uint64_t, uint16_t cellId, uint16_t) {
                    ++o->hoEndOkCount;
                    o->hoTargetCellId = cellId;
                },
                &obs));

        gnb1->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](LiveHoObserver* o,
                    Ptr<NrGnbRrc> tgtRrc,
                    Ptr<Socket> txSock,
                    Address dest,
                    uint64_t,
                    uint16_t,
                    uint16_t rnti) {
                    if (!o->gnb1Srb1Sampled && tgtRrc->HasUeManager(rnti))
                    {
                        o->gnb1Srb1Sampled =
                            ReadSrb1PollRetransmitTimer(tgtRrc->GetUeManager(rnti),
                                                        o->gnb1Srb1PollRetx);
                    }
                    ScheduleDlBurst(txSock, dest, MilliSeconds(400), 10, MilliSeconds(20));
                },
                &obs,
                gnb1->GetRrc(),
                remoteTxSock,
                ueDest));

        auto onHoFailJoining =
            +[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); };
        auto onHoFailLeaving =
            +[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); };
        gnb0->GetRrc()->TraceConnectWithoutContext(
            "HandoverFailureJoining",
            MakeBoundCallback(onHoFailJoining, &obs.hoFailureJoiningCount));
        gnb1->GetRrc()->TraceConnectWithoutContext(
            "HandoverFailureJoining",
            MakeBoundCallback(onHoFailJoining, &obs.hoFailureJoiningCount));
        gnb0->GetRrc()->TraceConnectWithoutContext(
            "HandoverFailureLeaving",
            MakeBoundCallback(onHoFailLeaving, &obs.hoFailureLeavingCount));
        gnb1->GetRrc()->TraceConnectWithoutContext(
            "HandoverFailureLeaving",
            MakeBoundCallback(onHoFailLeaving, &obs.hoFailureLeavingCount));

        ue0->GetRrc()->TraceConnectWithoutContext(
            "RadioLinkFailure",
            MakeBoundCallback(+[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); },
                              &obs.rlfCount));
        ue0->GetRrc()->TraceConnectWithoutContext(
            "RadioLinkFailureCause",
            MakeBoundCallback(
                +[](uint32_t* cnt,
                    uint64_t,
                    uint16_t,
                    uint16_t,
                    uint16_t,
                    std::string causeStr,
                    int64_t,
                    int64_t) {
                    if (causeStr == "RLC_MAX_RETX")
                    {
                        ++(*cnt);
                    }
                },
                &obs.rlcMaxRetxRlfCount));

        Simulator::Stop(stopTime);
        Simulator::Run();

        const uint64_t postHoDlRx = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();

        NS_TEST_EXPECT_MSG_EQ(obs.ueSrb1Sampled,
                              true,
                              label + ": UE SRB1 RLC entity must be created and readable");
        if (obs.ueSrb1Sampled)
        {
            NS_TEST_EXPECT_MSG_GT(
                obs.ueSrb1PollRetx,
                worstRtt,
                label + ": UE SRB1 PollRetransmitTimer must exceed worst-case RTT (actual="
                    << obs.ueSrb1PollRetx.As(Time::MS)
                    << ", worstRtt=" << worstRtt.As(Time::MS) << ")");
        }
        NS_TEST_EXPECT_MSG_EQ(obs.gnb0Srb1Sampled,
                              true,
                              label + ": Source gNB SRB1 RLC entity must be created and readable");
        if (obs.gnb0Srb1Sampled)
        {
            NS_TEST_EXPECT_MSG_GT(
                obs.gnb0Srb1PollRetx,
                worstRtt,
                label + ": Source gNB SRB1 PollRetransmitTimer must exceed worst-case RTT (actual="
                    << obs.gnb0Srb1PollRetx.As(Time::MS)
                    << ", worstRtt=" << worstRtt.As(Time::MS) << ")");
        }
        NS_TEST_EXPECT_MSG_EQ(obs.rlcMaxRetxRlfCount,
                              0u,
                              label + ": Healthy link must suffer zero spurious RLF_RLC_MAX_RETX");
        NS_TEST_EXPECT_MSG_EQ(obs.rlfCount,
                              0u,
                              label + ": Healthy link must suffer zero RadioLinkFailure events");
        NS_TEST_EXPECT_MSG_EQ(obs.initialReconfigDone,
                              true,
                              label + ": Initial Real-RRC attach reconfiguration must complete");
        NS_TEST_EXPECT_MSG_EQ(obs.hoFailureJoiningCount,
                              0u,
                              label + ": Target gNB must not fire HandoverFailureJoining");
        NS_TEST_EXPECT_MSG_EQ(obs.hoFailureLeavingCount,
                              0u,
                              label + ": Source gNB must not fire HandoverFailureLeaving");
        NS_TEST_EXPECT_MSG_EQ(obs.hoEndOkCount,
                              1u,
                              label + ": X2 handover from Sat 0 to Sat 1 must complete cleanly");
        NS_TEST_EXPECT_MSG_EQ(obs.hoTargetCellId,
                              gnb1->GetCellId(),
                              label + ": UE HandoverEndOk target cell must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetCellId(),
                              gnb1->GetCellId(),
                              label + ": UE serving cell after HO must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(obs.gnb1Srb1Sampled,
                              true,
                              label + ": Target gNB SRB1 RLC entity must be created and readable");
        if (obs.gnb1Srb1Sampled)
        {
            NS_TEST_EXPECT_MSG_GT(
                obs.gnb1Srb1PollRetx,
                worstRtt,
                label + ": Target gNB SRB1 PollRetransmitTimer must exceed worst-case RTT (actual="
                    << obs.gnb1Srb1PollRetx.As(Time::MS)
                    << ", worstRtt=" << worstRtt.As(Time::MS) << ")");
        }
        NS_TEST_EXPECT_MSG_GT(postHoDlRx,
                              1000u,
                              label + ": Post-HO DL UDP burst must deliver > 1 kB on target Sat 1");
    }

    /**
     * Sub-test 3D: Live GEO 35,786 km Transparent (2-hop RTT ~477.5 ms nadir, ~541.5 ms worst-case
     * at 10 deg) Real-RRC attach + DL UDP delivery with RlcMaxRetxTriggersRlf=true.
     */
    void VerifyLiveGeoTransparentAttachSrb1NoRlf()
    {
        LiveHoObserver obs;
        SocketAndSimGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 35786000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
        gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gwMob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::GEO_35786);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_GEO);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(10.0);
        helper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        const Time worstRtt =
            NrNtnTerminalPresets::ComputeMaxOneWayDelay(res.orbitPreset.altitudeKm,
                                                        res.orbitPreset.minElevationDeg,
                                                        true) *
            2;

        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        ue0->GetRrc()->SetAttribute("RlcMaxRetxTriggersRlf", BooleanValue(true));

        const uint16_t dlPort = 9532;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.05));
        sinkApps.Stop(Seconds(5.0));

        Ptr<Socket> remoteTxSock =
            Socket::CreateSocket(res.remoteHost, TypeId::LookupByName("ns3::UdpSocketFactory"));
        remoteTxSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 0));
        cleanupGuard.sockets.push_back(remoteTxSock);
        const Address ueDest = InetSocketAddress(res.ueIpIfaces.GetAddress(0), dlPort);

        ue0->GetRrc()->TraceConnectWithoutContext(
            "Srb1Created",
            MakeBoundCallback(
                +[](LiveHoObserver* o,
                    Ptr<NrUeRrc> ueRrc,
                    uint64_t,
                    uint16_t,
                    uint16_t) {
                    if (!o->ueSrb1Sampled)
                    {
                        o->ueSrb1Sampled = ReadSrb1PollRetransmitTimer(ueRrc, o->ueSrb1PollRetx);
                    }
                },
                &obs,
                ue0->GetRrc()));

        gnb0->GetRrc()->TraceConnectWithoutContext(
            "NewUeContext",
            MakeBoundCallback(
                +[](LiveHoObserver* o, Ptr<NrGnbRrc> gnbRrc, uint16_t, uint16_t rnti) {
                    if (!o->gnb0Srb1Sampled && gnbRrc->HasUeManager(rnti))
                    {
                        o->gnb0Srb1Sampled =
                            ReadSrb1PollRetransmitTimer(gnbRrc->GetUeManager(rnti),
                                                        o->gnb0Srb1PollRetx);
                    }
                },
                &obs,
                gnb0->GetRrc()));

        gnb0->GetRrc()->TraceConnectWithoutContext(
            "ConnectionReconfiguration",
            MakeBoundCallback(
                +[](LiveHoObserver* o,
                    Ptr<Socket> txSock,
                    Address dest,
                    uint64_t,
                    uint16_t,
                    uint16_t) {
                    if (o->initialReconfigDone)
                    {
                        return;
                    }
                    o->initialReconfigDone = true;
                    ScheduleDlBurst(txSock, dest, MilliSeconds(100), 10, MilliSeconds(20));
                },
                &obs,
                remoteTxSock,
                ueDest));

        ue0->GetRrc()->TraceConnectWithoutContext(
            "RadioLinkFailure",
            MakeBoundCallback(+[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); },
                              &obs.rlfCount));
        ue0->GetRrc()->TraceConnectWithoutContext(
            "RadioLinkFailureCause",
            MakeBoundCallback(
                +[](uint32_t* cnt,
                    uint64_t,
                    uint16_t,
                    uint16_t,
                    uint16_t,
                    std::string causeStr,
                    int64_t,
                    int64_t) {
                    if (causeStr == "RLC_MAX_RETX")
                    {
                        ++(*cnt);
                    }
                },
                &obs.rlcMaxRetxRlfCount));

        Simulator::Stop(Seconds(5.0));
        Simulator::Run();

        const uint64_t dlRx = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        NS_TEST_EXPECT_MSG_EQ(obs.ueSrb1Sampled,
                              true,
                              "GEO Transparent: UE SRB1 RLC entity must be created and readable");
        if (obs.ueSrb1Sampled)
        {
            NS_TEST_EXPECT_MSG_GT(
                obs.ueSrb1PollRetx,
                worstRtt,
                "GEO Transparent: UE SRB1 PollRetransmitTimer must exceed worst-case 2-hop RTT "
                "(actual="
                    << obs.ueSrb1PollRetx.As(Time::MS)
                    << ", worstRtt=" << worstRtt.As(Time::MS) << ")");
        }
        NS_TEST_EXPECT_MSG_EQ(obs.gnb0Srb1Sampled,
                              true,
                              "GEO Transparent: gNB SRB1 RLC entity must be created and readable");
        if (obs.gnb0Srb1Sampled)
        {
            NS_TEST_EXPECT_MSG_GT(
                obs.gnb0Srb1PollRetx,
                worstRtt,
                "GEO Transparent: gNB SRB1 PollRetransmitTimer must exceed worst-case 2-hop RTT "
                "(actual="
                    << obs.gnb0Srb1PollRetx.As(Time::MS)
                    << ", worstRtt=" << worstRtt.As(Time::MS) << ")");
        }
        NS_TEST_EXPECT_MSG_EQ(obs.rlcMaxRetxRlfCount,
                              0u,
                              "GEO Transparent: healthy link must suffer zero RLF_RLC_MAX_RETX");
        NS_TEST_EXPECT_MSG_EQ(obs.rlfCount,
                              0u,
                              "GEO Transparent: healthy link must suffer zero RadioLinkFailure");
        NS_TEST_EXPECT_MSG_EQ(obs.initialReconfigDone,
                              true,
                              "GEO Transparent: Real-RRC attach reconfiguration must complete");
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "GEO Transparent: UE must remain in CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_GT(dlRx,
                              1000u,
                              "GEO Transparent: DL UDP burst must deliver > 1 kB");
    }

    void DoRun() override
    {
        VerifyGeoRegenerativeS1uDelayAndLiveE2eRtt();
        VerifyMeoSlantedAndMultiSatRegenerativeS1uDelays();
        VerifyTransparentAndSplitDuDoNotDoubleCountS1uFeederDelay();
        VerifyWorstCaseMinElevationKoffsetMatrix();
        VerifyLowElevationTransparentTrafficAfterNadirInstall();
        VerifyHoTimeoutConfigMatrix();
        RunLiveTwoSatAttachAndX2Handover("MEO-10000 Transparent",
                                         NrNtnOrbitPresetId::MEO_10000,
                                         NrNtnTerminalPresetId::VSAT_KABAND_MEO,
                                         NrNtnPayloadType::TRANSPARENT,
                                         10000000.0,
                                         10.0,
                                         Seconds(3.5),
                                         9530);
        RunLiveTwoSatAttachAndX2Handover("GEO-35786 Regenerative",
                                         NrNtnOrbitPresetId::GEO_35786,
                                         NrNtnTerminalPresetId::VSAT_KABAND_GEO,
                                         NrNtnPayloadType::REGENERATIVE_FULL_GNB,
                                         35786000.0,
                                         10.0,
                                         Seconds(5.0),
                                         9531);
        VerifyLiveGeoTransparentAttachSrb1NoRlf();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TR 38.821 Sec. 5.1 / Sec. 6.1.1 and TS 38.213 Sec. 5 transparent
 *        bent-pipe feeder-link SNR cascade on DL CTRL (RLM/RLF) and UL SRS across
 *        NrNtnTransparentRelay and AerospaceFeederLinkController:
 *        (1) Gateway elevation drop below MinGatewayElevationDeg (5 deg, -50 dB feeder blackout)
 *            crushes DL CTRL and UL SRS SINR and triggers RLF_T310_EXPIRY under default 3GPP
 *            RLM/RLF timers instead of leaving UEs permanently wedged in CONNECTED_NORMALLY;
 *        (2) Ka-band ITU-R P.618 deep rain fade below Qout (-5 dB) while gateway remains visible
 *            tracks the exact cascaded feeder SNR on DL CTRL and UL SRS and triggers T310 RLF;
 *        (3) Gateway switchover to a healthy backup gateway before T310 expiry restores DL CTRL
 *            above Qin (-3.9 dB) and UL SRS SINR, emits N311 in-sync indications, cancels T310,
 *            and preserves CONNECTED_NORMALLY;
 *        (4) Multi-satellite transparent isolation: feeder blackout on Sat 1 triggers RLF and
 *            UL SRS degradation only on Sat 1 / UE 1 while healthy Sat 0 / UE 0 stays unaffected.
 */
class NrNtnTransparentFeederRlmRlfAndSrsTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnTransparentFeederRlmRlfAndSrsTestCase()
        : TestCase("Transparent bent-pipe feeder blackout, deep rain fade, switchover recovery, "
                   "and multi-sat isolation for DL CTRL RLM-RLF and UL SRS")
    {
    }

  private:
    /**
     * RAII guard destroying ns-3 simulator state before local trace targets unwind.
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
     * Per-link live telemetry for DL CTRL, PDSCH BLER, UL SRS, and RRC RLM/RLF state.
     */
    struct TransparentLinkAudit
    {
        Time eventTime{MilliSeconds(300)};  ///< Feeder impairment onset time
        Time recoverTime{Time::Max()};      ///< Optional feeder recovery time (Max = none)

        double preDlCtrlDbSum{0.0};         ///< Pre-event DL CTRL SINR sum [dB]
        uint32_t preDlCtrlCount{0};         ///< Pre-event DL CTRL sample count
        double fadedDlCtrlDbSum{0.0};       ///< Impaired-window DL CTRL SINR sum [dB]
        uint32_t fadedDlCtrlCount{0};       ///< Impaired-window DL CTRL sample count
        double postRecDlCtrlDbSum{0.0};     ///< Post-recovery DL CTRL SINR sum [dB]
        uint32_t postRecDlCtrlCount{0};     ///< Post-recovery DL CTRL sample count

        double preSrsDbSum{0.0};            ///< Pre-event gNB UL SRS SINR sum [dB]
        uint32_t preSrsCount{0};            ///< Pre-event gNB UL SRS sample count
        double fadedSrsDbSum{0.0};          ///< Impaired-window gNB UL SRS SINR sum [dB]
        uint32_t fadedSrsCount{0};          ///< Impaired-window gNB UL SRS sample count
        double postRecSrsDbSum{0.0};        ///< Post-recovery gNB UL SRS SINR sum [dB]
        uint32_t postRecSrsCount{0};        ///< Post-recovery gNB UL SRS sample count

        uint32_t fadedPdschTotal{0};        ///< PDSCH TBs decoded during impaired window
        uint32_t fadedPdschCorrupt{0};      ///< Corrupted PDSCH TBs during impaired window

        uint32_t preOutOfSyncCount{0};      ///< Out-of-sync indications before eventTime
        uint32_t outOfSyncCount{0};         ///< Total PHY out-of-sync indications at RRC
        uint32_t inSyncCount{0};            ///< Total PHY in-sync indications at RRC
        uint32_t rlfCount{0};               ///< Total RadioLinkFailure firings
        uint32_t t310ExpiryCount{0};        ///< RadioLinkFailure firings with cause T310_EXPIRY
        Time firstRlfTime{Seconds(0)};      ///< Timestamp of first RadioLinkFailure

        /**
         * Record one NrUePhy DlCtrlSinr trace sample.
         *
         * @param now Current simulation time.
         * @param sinrLinear Averaged linear DL CTRL SINR.
         */
        void RecordDlCtrl(Time now, double sinrLinear)
        {
            if (sinrLinear <= 0.0)
            {
                return;
            }
            const double sinrDb = 10.0 * std::log10(sinrLinear);
            if (now >= MilliSeconds(160) && now < eventTime - MilliSeconds(10))
            {
                preDlCtrlDbSum += sinrDb;
                ++preDlCtrlCount;
            }
            else if (now >= eventTime + MilliSeconds(25) && now < recoverTime && rlfCount == 0)
            {
                fadedDlCtrlDbSum += sinrDb;
                ++fadedDlCtrlCount;
            }
            else if (recoverTime < Time::Max() && now >= recoverTime + MilliSeconds(30))
            {
                postRecDlCtrlDbSum += sinrDb;
                ++postRecDlCtrlCount;
            }
        }

        /**
         * Record one gNB UL SRS SINR report callback sample.
         *
         * @param now Current simulation time.
         * @param sinrLinear Band-averaged linear UL SRS SINR.
         */
        void RecordSrs(Time now, double sinrLinear)
        {
            if (sinrLinear <= 0.0)
            {
                return;
            }
            const double sinrDb = 10.0 * std::log10(sinrLinear);
            if (now >= MilliSeconds(160) && now < eventTime - MilliSeconds(10))
            {
                preSrsDbSum += sinrDb;
                ++preSrsCount;
            }
            else if (now >= eventTime + MilliSeconds(25) && now < recoverTime && rlfCount == 0)
            {
                fadedSrsDbSum += sinrDb;
                ++fadedSrsCount;
            }
            else if (recoverTime < Time::Max() && now >= recoverTime + MilliSeconds(30))
            {
                postRecSrsDbSum += sinrDb;
                ++postRecSrsCount;
            }
        }

        /**
         * Record one UE PDSCH RxPacketTraceUe sample during the impaired window.
         *
         * @param now Current simulation time.
         * @param p Received packet trace parameters.
         */
        void RecordPdsch(Time now, const RxPacketTraceParams& p)
        {
            if (now >= eventTime + MilliSeconds(25) && now < recoverTime && rlfCount == 0)
            {
                ++fadedPdschTotal;
                if (p.m_corrupt)
                {
                    ++fadedPdschCorrupt;
                }
            }
        }

        /**
         * @return Mean pre-event DL CTRL SINR [dB].
         */
        double PreDlCtrlDb() const
        {
            return (preDlCtrlCount > 0) ? (preDlCtrlDbSum / preDlCtrlCount) : -999.0;
        }

        /**
         * @return Mean impaired-window DL CTRL SINR [dB].
         */
        double FadedDlCtrlDb() const
        {
            return (fadedDlCtrlCount > 0) ? (fadedDlCtrlDbSum / fadedDlCtrlCount) : 999.0;
        }

        /**
         * @return Mean post-recovery DL CTRL SINR [dB].
         */
        double PostRecDlCtrlDb() const
        {
            return (postRecDlCtrlCount > 0) ? (postRecDlCtrlDbSum / postRecDlCtrlCount) : -999.0;
        }

        /**
         * @return Mean pre-event gNB UL SRS SINR [dB].
         */
        double PreSrsDb() const
        {
            return (preSrsCount > 0) ? (preSrsDbSum / preSrsCount) : -999.0;
        }

        /**
         * @return Mean impaired-window gNB UL SRS SINR [dB].
         */
        double FadedSrsDb() const
        {
            return (fadedSrsCount > 0) ? (fadedSrsDbSum / fadedSrsCount) : 999.0;
        }

        /**
         * @return Mean post-recovery gNB UL SRS SINR [dB].
         */
        double PostRecSrsDb() const
        {
            return (postRecSrsCount > 0) ? (postRecSrsDbSum / postRecSrsCount) : -999.0;
        }

        /**
         * @return Impaired-window PDSCH BLER.
         */
        double FadedPdschBler() const
        {
            return (fadedPdschTotal > 0)
                       ? (static_cast<double>(fadedPdschCorrupt) /
                          static_cast<double>(fadedPdschTotal))
                       : 0.0;
        }
    };

    /**
     * Connect DL CTRL, UL SRS, PDSCH, and RRC RLM/RLF traces to @p audit.
     *
     * @param gnb Satellite gNB NetDevice.
     * @param ue UE NetDevice.
     * @param audit Telemetry accumulator to populate.
     */
    static void ConnectLinkTraces(Ptr<NrGnbNetDevice> gnb,
                                  Ptr<NrUeNetDevice> ue,
                                  TransparentLinkAudit* audit)
    {
        ue->GetPhy(0)->TraceConnectWithoutContext(
            "DlCtrlSinr",
            MakeBoundCallback(
                +[](TransparentLinkAudit* a, uint16_t, uint16_t, double avgSinr, uint16_t) {
                    a->RecordDlCtrl(Simulator::Now(), avgSinr);
                },
                audit));

        gnb->GetPhy(1)->GetSpectrumPhy()->AddSrsSinrReportCallback(MakeBoundCallback(
            +[](TransparentLinkAudit* a, uint16_t, uint16_t, double avgSinr) {
                a->RecordSrs(Simulator::Now(), avgSinr);
            },
            audit));

        ue->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](TransparentLinkAudit* a, RxPacketTraceParams p) {
                    a->RecordPdsch(Simulator::Now(), p);
                },
                audit));

        ue->GetRrc()->TraceConnectWithoutContext(
            "PhySyncDetection",
            MakeBoundCallback(
                +[](TransparentLinkAudit* a,
                    uint64_t,
                    uint16_t,
                    uint16_t,
                    std::string type,
                    uint8_t) {
                    if (type == "Notify out of sync")
                    {
                        if (Simulator::Now() < a->eventTime)
                        {
                            ++a->preOutOfSyncCount;
                        }
                        ++a->outOfSyncCount;
                    }
                    else if (type == "Notify in sync")
                    {
                        ++a->inSyncCount;
                    }
                },
                audit));

        ue->GetRrc()->TraceConnectWithoutContext(
            "RadioLinkFailure",
            MakeBoundCallback(
                +[](TransparentLinkAudit* a, uint64_t, uint16_t, uint16_t) {
                    if (a->rlfCount == 0)
                    {
                        a->firstRlfTime = Simulator::Now();
                    }
                    ++a->rlfCount;
                },
                audit));

        ue->GetRrc()->TraceConnectWithoutContext(
            "RadioLinkFailureCause",
            MakeBoundCallback(
                +[](TransparentLinkAudit* a,
                    uint64_t,
                    uint16_t,
                    uint16_t,
                    uint16_t,
                    std::string causeStr,
                    int64_t,
                    int64_t) {
                    if (causeStr == "T310_EXPIRY")
                    {
                        ++a->t310ExpiryCount;
                    }
                },
                audit));
    }

    /**
     * Sub-test 1: Gateway elevation drop below MinGatewayElevationDeg (5 deg) in a live
     * LEO-600 Transparent scenario with default 3GPP RLM/RLF timers (Qout=-5 dB, Qin=-3.9 dB,
     * NumQoutEvalSf=200, N310=6, T310=1000 ms). Verifies 100% PDSCH BLER, DL CTRL SINR and
     * UL SRS SINR plunging from > +10 dB to ~ -50 dB, N310 out-of-sync indications, and
     * T310_EXPIRY RLF so the UE does not stay wedged in CONNECTED_NORMALLY.
     */
    void VerifyGatewayBlackoutTriggersRlfAndDegradesSrs()
    {
        TransparentLinkAudit audit;
        audit.eventTime = MilliSeconds(300);
        uint64_t preBlackoutDlRx = 0;
        bool blackoutVisible = true;
        double blackoutFeederDb = 100.0;
        double blackoutGwElevDeg = 90.0;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        // Keep default 3GPP RLM/RLF timers (N310=6, N311=2, T310=1000 ms, Qout=-5 dB);
        // keep RlcMaxRetxTriggersRlf=false so only DL CTRL RLM T310 expiry can trigger RLF.
        Config::SetDefault("ns3::NrUeRrc::RlcMaxRetxTriggersRlf", BooleanValue(false));
        Config::SetDefault("ns3::NrUePhy::EnableRlfDetection", BooleanValue(true));
        Config::SetDefault("ns3::NrMacSchedulerSrsDefault::StartingPeriodicity", UintegerValue(20));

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

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
        gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gwMob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(20.0);
        helper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<AerospaceFeederLinkController> feederCtrl = res.feederControllers.at(0);
        Ptr<NrNtnTransparentRelay> relay = res.relays.at(0);

        DynamicCast<NrMacSchedulerNs3>(gnb0->GetScheduler(1))
            ->SetAttribute("EnableSrsInUlSlots", BooleanValue(true));

        NS_TEST_ASSERT_MSG_EQ(feederCtrl->IsVisible(),
                              true,
                              "Initial overhead gateway must be visible above 5 deg");
        NS_TEST_ASSERT_MSG_GT(feederCtrl->ComputeFeederSnrDb(),
                              50.0,
                              "Initial overhead gateway feeder SNR must exceed +50 dB");

        ConnectLinkTraces(gnb0, ue0, &audit);

        const uint16_t dlPort = 9600;
        const uint16_t ulPort = 9601;
        PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSinkHelper.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSinkHelper.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(3.50));
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(Seconds(3.50));
        Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(4000));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(1)));
        dlClient.SetAttribute("PacketSize", UintegerValue(200));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.15));
        dlClientApps.Stop(Seconds(3.45));

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(800));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
        ulClient.SetAttribute("PacketSize", UintegerValue(120));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.15));
        ulClientApps.Stop(Seconds(3.45));

        // Move gateway beyond 22 deg longitude offset (~2.6 deg elevation < 5 deg MinGatewayElev)
        // at t = 300 ms while UE remains directly at nadir (90 deg service-link elevation).
        Simulator::Schedule(audit.eventTime, [&]() {
            preBlackoutDlRx = dlSink->GetTotalRx();
            gwMob->SetGeographicPosition(Vector(0.0, 22.0, 0.0));
            relay->RefreshSib19AndDelay();
            blackoutVisible = feederCtrl->IsVisible();
            blackoutFeederDb = feederCtrl->ComputeFeederSnrDb();
            blackoutGwElevDeg = feederCtrl->GetCurrentElevationDeg();
        });

        Simulator::Stop(Seconds(3.50));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT(preBlackoutDlRx,
                              0u,
                              "Pre-blackout clear-sky transparent link must deliver DL UDP bytes");
        NS_TEST_ASSERT_MSG_EQ(blackoutVisible,
                              false,
                              "Gateway moved to 22 deg offset must drop below MinGatewayElevationDeg");
        NS_TEST_ASSERT_MSG_LT(blackoutGwElevDeg,
                              5.0,
                              "Blackout gateway elevation must be < 5.0 deg (got="
                                  << blackoutGwElevDeg << " deg)");
        NS_TEST_ASSERT_MSG_EQ_TOL(blackoutFeederDb,
                                  -50.0,
                                  1e-6,
                                  "Below-mask gateway must produce -50.0 dB feeder blackout");
        NS_TEST_ASSERT_MSG_GT(audit.preDlCtrlCount,
                              10u,
                              "Pre-blackout window must collect DL CTRL SINR samples");
        NS_TEST_ASSERT_MSG_GT(audit.fadedDlCtrlCount,
                              1200u,
                              "Blackout window must collect >1200 DL CTRL SINR samples for N310=6");
        NS_TEST_ASSERT_MSG_GT(audit.preSrsCount,
                              2u,
                              "Pre-blackout window must collect multiple gNB UL SRS SINR reports");
        NS_TEST_ASSERT_MSG_GT(audit.fadedSrsCount,
                              5u,
                              "Blackout window must collect multiple gNB UL SRS SINR reports");
        NS_TEST_ASSERT_MSG_GT(audit.fadedPdschTotal,
                              5u,
                              "Blackout window must observe PDSCH TB decodes");

        NS_TEST_EXPECT_MSG_EQ(audit.preOutOfSyncCount,
                              0u,
                              "Clear-sky transparent link must suffer zero pre-blackout out-of-sync");
        NS_TEST_EXPECT_MSG_GT(audit.PreDlCtrlDb(),
                              10.0,
                              "Pre-blackout DL CTRL SINR must be > +10 dB (got="
                                  << audit.PreDlCtrlDb() << " dB)");
        NS_TEST_EXPECT_MSG_GT(audit.PreSrsDb(),
                              10.0,
                              "Pre-blackout gNB UL SRS SINR must be > +10 dB (got="
                                  << audit.PreSrsDb() << " dB)");
        NS_TEST_EXPECT_MSG_EQ_TOL(audit.FadedPdschBler(),
                                  1.0,
                                  0.05,
                                  "Feeder blackout must yield ~100% PDSCH BLER");
        NS_TEST_EXPECT_MSG_LT(audit.FadedDlCtrlDb(),
                              -45.0,
                              "Feeder blackout must crush DL CTRL SINR to ~ -50 dB (<< Qout=-5 dB; "
                              "got="
                                  << audit.FadedDlCtrlDb() << " dB)");
        NS_TEST_EXPECT_MSG_LT(audit.FadedSrsDb(),
                              -45.0,
                              "Feeder blackout must crush gNB UL SRS SINR to ~ -50 dB (got="
                                  << audit.FadedSrsDb() << " dB)");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.outOfSyncCount,
            6u,
            "Feeder blackout must trigger at least default N310=6 out-of-sync indications");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.rlfCount,
            1u,
            "Feeder blackout must trigger RadioLinkFailure under default 3GPP T310");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(audit.t310ExpiryCount,
                                    1u,
                                    "Feeder blackout RLF cause must be T310_EXPIRY");
        NS_TEST_EXPECT_MSG_NE(ue0->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must leave CONNECTED_NORMALLY upon transparent feeder blackout");
    }

    /**
     * Sub-test 2: Deep Ka-band ITU-R P.618 rain fade on a visible gateway (elev > 10 deg >> 5 deg)
     * that pushes transparent feeder SNR below Qout (-5 dB, into [-15 dB, -6 dB]) while the
     * service link stays clear-sky overhead (> +15 dB). Verifies DL CTRL and UL SRS SINR track
     * the rain-faded feeder SNR (not -50 dB blackout and not unpenalized +15 dB) and trigger
     * RLF_T310_EXPIRY.
     */
    void VerifyDeepRainFadeTriggersRlfAndDegradesSrs()
    {
        TransparentLinkAudit audit;
        audit.eventTime = MilliSeconds(300);
        uint64_t preFadeDlRx = 0;
        bool rainVisible = false;
        double rainFeederDb = 100.0;
        double clearFeederDb = 0.0;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        Config::SetDefault("ns3::NrUeRrc::N310", UintegerValue(2));
        Config::SetDefault("ns3::NrUeRrc::N311", UintegerValue(1));
        Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(MilliSeconds(300)));
        Config::SetDefault("ns3::NrUeRrc::RlcMaxRetxTriggersRlf", BooleanValue(false));
        Config::SetDefault("ns3::NrUePhy::EnableRlfDetection", BooleanValue(true));
        Config::SetDefault("ns3::NrMacSchedulerSrsDefault::StartingPeriodicity", UintegerValue(20));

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

        // Place gateway at 12 deg lon offset (~16 deg elevation >> 5 deg MinGatewayElevationDeg).
        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
        gwMob->SetGeographicPosition(Vector(0.0, 12.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gwMob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(20.0);
        helper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<AerospaceFeederLinkController> feederCtrl = res.feederControllers.at(0);
        Ptr<NrNtnTransparentRelay> relay = res.relays.at(0);

        DynamicCast<NrMacSchedulerNs3>(gnb0->GetScheduler(1))
            ->SetAttribute("EnableSrsInUlSlots", BooleanValue(true));

        // Attach a 30 GHz Ka-band ITU-R P.618 impairment model to the feeder link and calibrate
        // constant GatewayEirpDbw so clear sky (0 mm/hr) sits well above +10 dB while heavy
        // thunderstorm rain (50 mm/hr) alone pushes feeder SNR to -9 dB (< Qout = -5 dB).
        Ptr<AerospaceImpairmentPropagationLossModel> feederRain =
            CreateObject<AerospaceImpairmentPropagationLossModel>();
        feederRain->SetAttribute("Frequency", DoubleValue(30.0e9));
        feederRain->SetAttribute("BuildingType",
                                 EnumValue(AerospaceImpairmentPropagationLossModel::OUTDOOR));
        feederRain->SetAttribute("RainRateMmHr", DoubleValue(50.0));
        const double heavyRainLossDb = feederRain->ComputeTotalImpairmentDb(satMob, gwMob);
        NS_TEST_ASSERT_MSG_GT(heavyRainLossDb,
                              20.0,
                              "30 GHz Ka-band 50 mm/hr rain at ~16 deg elev must exceed 20 dB "
                              "(got="
                                  << heavyRainLossDb << " dB)");

        feederRain->SetAttribute("RainRateMmHr", DoubleValue(0.0));
        feederCtrl->SetImpairmentModel(feederRain);
        const double defaultClearSnrDb = feederCtrl->ComputeFeederSnrDb();
        // Choose constant EIRP so heavy rain drives feeder SNR to -9.0 dB while clear sky stays
        // at (-9.0 + heavyRainLossDb) > +11 dB.
        const double targetClearSnrDb = -9.0 + heavyRainLossDb;
        const double calibratedEirpDbw = 75.0 + (targetClearSnrDb - defaultClearSnrDb);
        feederCtrl->SetAttribute("GatewayEirpDbw", DoubleValue(calibratedEirpDbw));
        clearFeederDb = feederCtrl->ComputeFeederSnrDb();

        NS_TEST_ASSERT_MSG_EQ(feederCtrl->IsVisible(),
                              true,
                              "12 deg offset gateway must remain visible above 5 deg");
        NS_TEST_ASSERT_MSG_GT(clearFeederDb,
                              11.0,
                              "Clear-sky calibrated feeder SNR must exceed +11 dB (got="
                                  << clearFeederDb << " dB)");

        ConnectLinkTraces(gnb0, ue0, &audit);

        const uint16_t dlPort = 9610;
        const uint16_t ulPort = 9611;
        PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSinkHelper.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSinkHelper.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(1.50));
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(Seconds(1.50));
        Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(2000));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(1)));
        dlClient.SetAttribute("PacketSize", UintegerValue(200));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.15));
        dlClientApps.Stop(Seconds(1.45));

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(400));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
        ulClient.SetAttribute("PacketSize", UintegerValue(120));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.15));
        ulClientApps.Stop(Seconds(1.45));

        // Inject heavy 50 mm/hr Ka-band rain on the feeder link only (service link stays clear).
        Simulator::Schedule(audit.eventTime, [&]() {
            preFadeDlRx = dlSink->GetTotalRx();
            feederRain->SetAttribute("RainRateMmHr", DoubleValue(50.0));
            relay->RefreshSib19AndDelay();
            rainVisible = feederCtrl->IsVisible();
            rainFeederDb = feederCtrl->ComputeFeederSnrDb();
        });

        Simulator::Stop(Seconds(1.50));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT(preFadeDlRx,
                              0u,
                              "Pre-rain clear-sky link must deliver DL UDP bytes");
        NS_TEST_ASSERT_MSG_EQ(rainVisible,
                              true,
                              "Deep rain fade test must keep gateway visible (not elev blackout)");
        NS_TEST_ASSERT_MSG_LT(rainFeederDb,
                              -6.0,
                              "50 mm/hr Ka-band rain must push feeder SNR below -6 dB (got="
                                  << rainFeederDb << " dB)");
        NS_TEST_ASSERT_MSG_GT(rainFeederDb,
                              -15.0,
                              "Deep rain fade feeder SNR must remain above -15 dB (distinct from "
                              "-50 dB visibility blackout; got="
                                  << rainFeederDb << " dB)");
        NS_TEST_ASSERT_MSG_GT(audit.preDlCtrlCount,
                              10u,
                              "Pre-fade window must collect DL CTRL SINR samples");
        NS_TEST_ASSERT_MSG_GT(audit.fadedDlCtrlCount,
                              400u,
                              "Rain-fade window must collect >400 DL CTRL SINR samples for N310=2");
        NS_TEST_ASSERT_MSG_GT(audit.preSrsCount,
                              2u,
                              "Pre-fade window must collect multiple gNB UL SRS SINR reports");
        NS_TEST_ASSERT_MSG_GT(audit.fadedSrsCount,
                              5u,
                              "Rain-fade window must collect multiple gNB UL SRS SINR reports");

        NS_TEST_EXPECT_MSG_GT(audit.PreDlCtrlDb(),
                              8.0,
                              "Pre-rain DL CTRL SINR must be > +8 dB (got=" << audit.PreDlCtrlDb()
                                                                            << " dB)");
        NS_TEST_EXPECT_MSG_LT(audit.FadedDlCtrlDb(),
                              -5.0,
                              "Deep rain fade must push DL CTRL SINR below Qout=-5 dB (got="
                                  << audit.FadedDlCtrlDb() << " dB)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            audit.FadedDlCtrlDb(),
            rainFeederDb,
            1.5,
            "Rain-faded DL CTRL SINR must track the cascaded rain-faded feeder SNR");
        NS_TEST_EXPECT_MSG_GT(audit.PreSrsDb(),
                              8.0,
                              "Pre-rain gNB UL SRS SINR must be > +8 dB (got=" << audit.PreSrsDb()
                                                                               << " dB)");
        NS_TEST_EXPECT_MSG_LT(audit.FadedSrsDb(),
                              -5.0,
                              "Deep rain fade must push gNB UL SRS SINR below -5 dB (got="
                                  << audit.FadedSrsDb() << " dB)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            audit.FadedSrsDb(),
            rainFeederDb,
            1.5,
            "Rain-faded gNB UL SRS SINR must track the cascaded rain-faded feeder SNR");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.outOfSyncCount,
            2u,
            "Deep rain fade below Qout must trigger at least N310=2 out-of-sync indications");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(audit.rlfCount,
                                    1u,
                                    "Sustained deep rain fade must trigger RadioLinkFailure");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(audit.t310ExpiryCount,
                                    1u,
                                    "Sustained deep rain fade RLF cause must be T310_EXPIRY");
        NS_TEST_EXPECT_MSG_NE(ue0->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must leave CONNECTED_NORMALLY after rain-fade T310 expiry");
    }

    /**
     * Sub-test 3: Feeder-link switchover recovery before T310 expiry (3GPP TS 38.213 Sec. 5 /
     * TS 38.331 Sec. 5.3.10). After feeder blackout triggers N310=2 out-of-sync indications
     * (starting T310=600 ms), NrNtnTransparentRelay::SwitchGateway() switches to a healthy backup
     * gateway 50 ms later. Verifies DL CTRL SINR recovers above Qin (-3.9 dB), UL SRS SINR
     * recovers, N311=1 in-sync indication cancels T310, zero RLF fires, and DL UDP resumes.
     */
    void VerifyGatewaySwitchoverBeforeT310ExpiryRecoversInSync()
    {
        struct SwitchoverTriggerCtx
        {
            TransparentLinkAudit* audit{nullptr};
            Ptr<NrNtnTransparentRelay> relay;
            Ptr<GeocentricEcefMobilityModel> gwBackupMob;
            Ptr<PacketSink> dlSink;
            bool* scheduled{nullptr};
            bool* executed{nullptr};
            uint64_t* rxAtSwitchover{nullptr};
        };

        TransparentLinkAudit audit;
        audit.eventTime = MilliSeconds(250);
        bool switchoverScheduled = false;
        bool switchoverExecuted = false;
        uint64_t rxAtSwitchover = 0;
        SwitchoverTriggerCtx ctx;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        Config::SetDefault("ns3::NrUeRrc::N310", UintegerValue(2));
        Config::SetDefault("ns3::NrUeRrc::N311", UintegerValue(1));
        Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(MilliSeconds(600)));
        Config::SetDefault("ns3::NrUeRrc::RlcMaxRetxTriggersRlf", BooleanValue(false));
        Config::SetDefault("ns3::NrUePhy::EnableRlfDetection", BooleanValue(true));
        Config::SetDefault("ns3::NrMacSchedulerSrsDefault::StartingPeriodicity", UintegerValue(20));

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

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gw1Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw1Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw1Mob);

        Ptr<GeocentricEcefMobilityModel> gwDeadMob = CreateObject<GeocentricEcefMobilityModel>();
        gwDeadMob->SetGeographicPosition(Vector(0.0, 22.0, 0.0));

        Ptr<GeocentricEcefMobilityModel> gwBackupMob = CreateObject<GeocentricEcefMobilityModel>();
        gwBackupMob->SetGeographicPosition(Vector(0.0, 6.0, 0.0));

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(20.0);
        helper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrNtnTransparentRelay> relay = res.relays.at(0);

        DynamicCast<NrMacSchedulerNs3>(gnb0->GetScheduler(1))
            ->SetAttribute("EnableSrsInUlSlots", BooleanValue(true));

        ConnectLinkTraces(gnb0, ue0, &audit);

        const uint16_t dlPort = 9620;
        const uint16_t ulPort = 9621;
        PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSinkHelper.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSinkHelper.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(1.80));
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(Seconds(1.80));
        Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(2500));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(1)));
        dlClient.SetAttribute("PacketSize", UintegerValue(200));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.15));
        dlClientApps.Stop(Seconds(1.75));

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(500));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
        ulClient.SetAttribute("PacketSize", UintegerValue(120));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.15));
        ulClientApps.Stop(Seconds(1.75));

        // Induce feeder blackout at t = 250 ms.
        Simulator::Schedule(audit.eventTime, [relay, gwDeadMob]() {
            relay->SwitchGateway(gwDeadMob);
        });

        // Once N310=2 out-of-sync starts T310 (600 ms), switch to healthy backup GW 50 ms later.
        ctx = SwitchoverTriggerCtx{&audit,
                                   relay,
                                   gwBackupMob,
                                   dlSink,
                                   &switchoverScheduled,
                                   &switchoverExecuted,
                                   &rxAtSwitchover};

        ue0->GetRrc()->TraceConnectWithoutContext(
            "PhySyncDetection",
            MakeBoundCallback(
                +[](SwitchoverTriggerCtx* c,
                    uint64_t,
                    uint16_t,
                    uint16_t,
                    std::string type,
                    uint8_t count) {
                    if (type == "Notify out of sync" && count == 2 && !(*c->scheduled))
                    {
                        *c->scheduled = true;
                        Simulator::Schedule(MilliSeconds(50), [c]() {
                            c->audit->recoverTime = Simulator::Now();
                            *c->rxAtSwitchover = c->dlSink->GetTotalRx();
                            c->relay->SwitchGateway(c->gwBackupMob);
                            *c->executed = true;
                        });
                    }
                },
                &ctx));

        Simulator::Stop(Seconds(1.80));
        Simulator::Run();

        const uint64_t totalDlRx = dlSink->GetTotalRx();
        const uint64_t postSwitchDlRx =
            (totalDlRx >= rxAtSwitchover) ? (totalDlRx - rxAtSwitchover) : 0;

        NS_TEST_EXPECT_MSG_LT(audit.FadedDlCtrlDb(),
                              -45.0,
                              "Blackout phase DL CTRL SINR must drop to ~ -50 dB (got="
                                  << audit.FadedDlCtrlDb() << " dB)");
        NS_TEST_EXPECT_MSG_LT(audit.FadedSrsDb(),
                              -45.0,
                              "Blackout phase gNB UL SRS SINR must drop to ~ -50 dB (got="
                                  << audit.FadedSrsDb() << " dB)");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.outOfSyncCount,
            2u,
            "Feeder blackout must reach N310=2 out-of-sync to start T310");
        NS_TEST_ASSERT_MSG_EQ(switchoverExecuted,
                              true,
                              "Backup gateway switchover must fire after T310 starts");
        NS_TEST_ASSERT_MSG_GT(audit.postRecDlCtrlCount,
                              50u,
                              "Post-switchover window must collect DL CTRL SINR samples");
        NS_TEST_ASSERT_MSG_GT(audit.postRecSrsCount,
                              1u,
                              "Post-switchover window must collect gNB UL SRS SINR reports");
        NS_TEST_EXPECT_MSG_GT(audit.PostRecDlCtrlDb(),
                              10.0,
                              "Post-switchover DL CTRL SINR must recover above +10 dB (> Qin; got="
                                  << audit.PostRecDlCtrlDb() << " dB)");
        NS_TEST_EXPECT_MSG_GT(audit.PostRecSrsDb(),
                              10.0,
                              "Post-switchover gNB UL SRS SINR must recover above +10 dB (got="
                                  << audit.PostRecSrsDb() << " dB)");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.inSyncCount,
            1u,
            "Backup gateway recovery before T310 expiry must emit N311=1 in-sync indication");
        NS_TEST_EXPECT_MSG_EQ(audit.rlfCount,
                              0u,
                              "Timely backup gateway switchover must cancel T310 with zero RLF");
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must remain CONNECTED_NORMALLY after in-sync T310 cancellation");
        NS_TEST_EXPECT_MSG_GT(postSwitchDlRx,
                              2000u,
                              "DL UDP delivery must resume after backup gateway switchover");
    }

    /**
     * Sub-test 4: Multi-satellite transparent isolation for DL CTRL RLM/RLF and UL SRS.
     * Two horizon-separated LEO-600 transparent satellites serve UE 0 (Sat 0, GW 0) and
     * UE 1 (Sat 1, GW 1). When only GW 1 drops below 5 deg elevation at t = 300 ms, Sat 1 / UE 1
     * must experience -50 dB DL CTRL & UL SRS SINR and trigger RLF_T310_EXPIRY while Sat 0 / UE 0
     * keeps > +10 dB DL CTRL & UL SRS SINR, zero out-of-sync, zero RLF, and live UDP delivery.
     */
    void VerifyMultiSatTransparentBlackoutRlfAndSrsIsolation()
    {
        TransparentLinkAudit sat0Audit;
        TransparentLinkAudit sat1Audit;
        sat0Audit.eventTime = MilliSeconds(300);
        sat1Audit.eventTime = MilliSeconds(300);
        uint64_t ue0RxAtEvent = 0;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        Config::SetDefault("ns3::NrUeRrc::N310", UintegerValue(2));
        Config::SetDefault("ns3::NrUeRrc::N311", UintegerValue(1));
        Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(MilliSeconds(300)));
        Config::SetDefault("ns3::NrUeRrc::RlcMaxRetxTriggersRlf", BooleanValue(false));
        Config::SetDefault("ns3::NrUePhy::EnableRlfDetection", BooleanValue(true));
        Config::SetDefault("ns3::NrMacSchedulerSrsDefault::StartingPeriodicity", UintegerValue(20));

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 40.0, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        Ptr<GeocentricEcefMobilityModel> ue1Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue1Mob->SetGeographicPosition(Vector(0.0, 40.0, 0.0));
        ueNodes.Get(1)->AggregateObject(ue1Mob);

        NodeContainer gwNodes;
        gwNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        Ptr<GeocentricEcefMobilityModel> gw1Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw1Mob->SetGeographicPosition(Vector(0.0, 40.0, 0.0));
        gwNodes.Get(1)->AggregateObject(gw1Mob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
        helper->SetExtraLinkMarginDb(20.0);
        helper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrUeNetDevice> ue1 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(1));

        DynamicCast<NrMacSchedulerNs3>(gnb0->GetScheduler(1))
            ->SetAttribute("EnableSrsInUlSlots", BooleanValue(true));
        DynamicCast<NrMacSchedulerNs3>(gnb1->GetScheduler(1))
            ->SetAttribute("EnableSrsInUlSlots", BooleanValue(true));

        ConnectLinkTraces(gnb0, ue0, &sat0Audit);
        ConnectLinkTraces(gnb1, ue1, &sat1Audit);

        const uint16_t dlPort0 = 9630;
        const uint16_t dlPort1 = 9631;
        const uint16_t ulPort0 = 9632;
        const uint16_t ulPort1 = 9633;
        PacketSinkHelper dlSinkHelper0("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), dlPort0));
        PacketSinkHelper dlSinkHelper1("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), dlPort1));
        PacketSinkHelper ulSinkHelper0("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), ulPort0));
        PacketSinkHelper ulSinkHelper1("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), ulPort1));
        auto dlSinkApps0 = dlSinkHelper0.Install(ueNodes.Get(0));
        auto dlSinkApps1 = dlSinkHelper1.Install(ueNodes.Get(1));
        auto ulSinkApps0 = ulSinkHelper0.Install(res.remoteHost);
        auto ulSinkApps1 = ulSinkHelper1.Install(res.remoteHost);
        dlSinkApps0.Start(Seconds(0.05));
        dlSinkApps0.Stop(Seconds(1.50));
        dlSinkApps1.Start(Seconds(0.05));
        dlSinkApps1.Stop(Seconds(1.50));
        ulSinkApps0.Start(Seconds(0.05));
        ulSinkApps0.Stop(Seconds(1.50));
        ulSinkApps1.Start(Seconds(0.05));
        ulSinkApps1.Stop(Seconds(1.50));
        Ptr<PacketSink> dlSink0 = DynamicCast<PacketSink>(dlSinkApps0.Get(0));

        UdpClientHelper dlClient0(res.ueIpIfaces.GetAddress(0), dlPort0);
        dlClient0.SetAttribute("MaxPackets", UintegerValue(2000));
        dlClient0.SetAttribute("Interval", TimeValue(MilliSeconds(1)));
        dlClient0.SetAttribute("PacketSize", UintegerValue(200));
        auto dlClientApps0 = dlClient0.Install(res.remoteHost);
        dlClientApps0.Start(Seconds(0.15));
        dlClientApps0.Stop(Seconds(1.45));

        UdpClientHelper dlClient1(res.ueIpIfaces.GetAddress(1), dlPort1);
        dlClient1.SetAttribute("MaxPackets", UintegerValue(2000));
        dlClient1.SetAttribute("Interval", TimeValue(MilliSeconds(1)));
        dlClient1.SetAttribute("PacketSize", UintegerValue(200));
        auto dlClientApps1 = dlClient1.Install(res.remoteHost);
        dlClientApps1.Start(Seconds(0.15));
        dlClientApps1.Stop(Seconds(1.45));

        UdpClientHelper ulClient0(res.remoteHostAddr, ulPort0);
        ulClient0.SetAttribute("MaxPackets", UintegerValue(400));
        ulClient0.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
        ulClient0.SetAttribute("PacketSize", UintegerValue(120));
        auto ulClientApps0 = ulClient0.Install(ueNodes.Get(0));
        ulClientApps0.Start(Seconds(0.15));
        ulClientApps0.Stop(Seconds(1.45));

        UdpClientHelper ulClient1(res.remoteHostAddr, ulPort1);
        ulClient1.SetAttribute("MaxPackets", UintegerValue(400));
        ulClient1.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
        ulClient1.SetAttribute("PacketSize", UintegerValue(120));
        auto ulClientApps1 = ulClient1.Install(ueNodes.Get(1));
        ulClientApps1.Start(Seconds(0.15));
        ulClientApps1.Stop(Seconds(1.45));

        // Plunge ONLY Sat 1's gateway below 5 deg elevation (62 deg lon = 22 deg from Sat 1).
        Simulator::Schedule(MilliSeconds(300), [&, gw1Mob, relay1 = res.relays.at(1)]() {
            ue0RxAtEvent = dlSink0->GetTotalRx();
            gw1Mob->SetGeographicPosition(Vector(0.0, 62.0, 0.0));
            relay1->RefreshSib19AndDelay();
        });

        Simulator::Stop(Seconds(1.50));
        Simulator::Run();

        const uint64_t ue0PostEventRx =
            (dlSink0->GetTotalRx() >= ue0RxAtEvent) ? (dlSink0->GetTotalRx() - ue0RxAtEvent) : 0;

        // Healthy Sat 0 / UE 0 must stay completely unaffected.
        NS_TEST_EXPECT_MSG_GT(sat0Audit.FadedDlCtrlDb(),
                              10.0,
                              "Healthy Sat 0 UE 0 DL CTRL SINR must stay > +10 dB (got="
                                  << sat0Audit.FadedDlCtrlDb() << " dB)");
        NS_TEST_EXPECT_MSG_GT(sat0Audit.FadedSrsDb(),
                              10.0,
                              "Healthy Sat 0 UL SRS SINR must stay > +10 dB (got="
                                  << sat0Audit.FadedSrsDb() << " dB)");
        NS_TEST_EXPECT_MSG_EQ(sat0Audit.outOfSyncCount,
                              0u,
                              "Healthy Sat 0 UE 0 must suffer zero out-of-sync indications");
        NS_TEST_EXPECT_MSG_EQ(sat0Audit.rlfCount,
                              0u,
                              "Healthy Sat 0 UE 0 must suffer zero RadioLinkFailure events");
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "Healthy Sat 0 UE 0 must remain CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_GT(ue0PostEventRx,
                              5000u,
                              "Healthy Sat 0 UE 0 must continue delivering DL UDP bytes");

        // Blacked-out Sat 1 / UE 1 must detect blackout on DL CTRL & UL SRS and fire T310 RLF.
        NS_TEST_EXPECT_MSG_GT(sat1Audit.PreDlCtrlDb(),
                              10.0,
                              "Pre-blackout Sat 1 UE 1 DL CTRL SINR must be > +10 dB");
        NS_TEST_EXPECT_MSG_LT(sat1Audit.FadedDlCtrlDb(),
                              -45.0,
                              "Blacked-out Sat 1 UE 1 DL CTRL SINR must plunge to ~ -50 dB (got="
                                  << sat1Audit.FadedDlCtrlDb() << " dB)");
        NS_TEST_EXPECT_MSG_LT(sat1Audit.FadedSrsDb(),
                              -45.0,
                              "Blacked-out Sat 1 UL SRS SINR must plunge to ~ -50 dB (got="
                                  << sat1Audit.FadedSrsDb() << " dB)");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            sat1Audit.outOfSyncCount,
            2u,
            "Blacked-out Sat 1 UE 1 must trigger at least N310=2 out-of-sync indications");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(sat1Audit.rlfCount,
                                    1u,
                                    "Blacked-out Sat 1 UE 1 must trigger RadioLinkFailure");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(sat1Audit.t310ExpiryCount,
                                    1u,
                                    "Blacked-out Sat 1 UE 1 RLF cause must be T310_EXPIRY");
        NS_TEST_EXPECT_MSG_NE(ue1->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "Blacked-out Sat 1 UE 1 must leave CONNECTED_NORMALLY");
    }

    void DoRun() override
    {
        VerifyGatewayBlackoutTriggersRlfAndDegradesSrs();
        VerifyDeepRainFadeTriggersRlfAndDegradesSrs();
        VerifyGatewaySwitchoverBeforeT310ExpiryRecoversInSync();
        VerifyMultiSatTransparentBlackoutRlfAndSrsIsolation();
    }
};

// -----------------------------------------------------------------------------
// Case 10: Delayed S1-AP responses via NrNtnS1apDelayProxy (stale UE context / disposal / FIFO)
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief NrEpcGnbS1SapUser stub recording the RNTIs targeted by S1-AP driven RRC requests.
 */
class S1apDelayRecordingS1SapUser : public NrEpcGnbS1SapUser
{
  public:
    void InitialContextSetupRequest(InitialContextSetupRequestParameters params) override
    {
        icsRntis.push_back(params.rnti);
    }

    void DataRadioBearerSetupRequest(DataRadioBearerSetupRequestParameters params) override
    {
        drbRntis.push_back(params.rnti);
    }

    void PathSwitchRequestAcknowledge(PathSwitchRequestAcknowledgeParameters params) override
    {
        psrAckRntis.push_back(params.rnti);
    }

    void UeContextReleaseCommand(uint64_t imsi, uint16_t rnti) override
    {
    }

    std::vector<uint16_t> icsRntis;    ///< RNTIs of InitialContextSetupRequest deliveries
    std::vector<uint16_t> drbRntis;    ///< RNTIs of DataRadioBearerSetupRequest deliveries
    std::vector<uint16_t> psrAckRntis; ///< RNTIs of PathSwitchRequestAcknowledge deliveries
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.413 Sec. 8.3.1 / TS 36.413 Sec. 8.3.1 (Initial Context Setup) and
 *        TS 38.413 Sec. 8.4.4 (Path Switch Request) UE-associated logical S1/NG connection
 *        semantics when S1-AP responses are delayed by the regenerative feeder link
 *        (NrNtnS1apDelayProxy, 20-500 ms RTT):
 *        (1) NrEpcGnbApplication releases the IMSI -> RNTI association on UeContextRelease and
 *            drops an INITIAL CONTEXT SETUP REQUEST that arrives after the UE context is gone,
 *            instead of driving NrGnbRrc with a released RNTI;
 *        (2) A delayed INITIAL CONTEXT SETUP REQUEST whose gNB UE S1AP ID belongs to a released
 *            association is not redirected to the RNTI of a re-attached UE (same IMSI) nor to
 *            a different UE that reuses the released RNTI;
 *        (3) A delayed PATH SWITCH REQUEST ACKNOWLEDGE after release or re-attach is dropped,
 *            while a matching one is delivered;
 *        (4) NrGnbRrc ignores InitialContextSetupRequest, DataRadioBearerSetupRequest and
 *            PathSwitchRequestAcknowledge for an RNTI without UE context instead of
 *            dereferencing a null NrUeManager;
 *        (5) NrNtnS1apDelayProxy::Dispose cancels in-flight deliveries that hold raw SAP
 *            pointers;
 *        (6) NrNtnS1apDelayProxy preserves SCTP in-order delivery (TS 38.412 / TS 36.412)
 *            when the feeder one-way delay shrinks between two messages.
 */
class NrNtnS1apDelayedResponseStaleContextTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnS1apDelayedResponseStaleContextTestCase()
        : TestCase("Delayed S1-AP responses via NrNtnS1apDelayProxy do not target released or "
                   "reassigned RNTIs, and proxy disposal and delay shrink stay safe and ordered")
    {
    }

  private:
    static constexpr uint16_t kCellId = 1; ///< Cell ID of the isolated gNB

    /**
     * @brief RAII guard detaching raw SAP pointers and disposing ns-3 objects before the
     *        stack-allocated stubs go out of scope.
     */
    struct S1apHarnessGuard
    {
        /**
         * @brief Detach SAPs, dispose objects and destroy the simulator.
         */
        ~S1apHarnessGuard()
        {
            if (gnbApp)
            {
                gnbApp->SetS1SapUser(nullptr);
                gnbApp->SetS1apSapMme(nullptr);
            }
            if (proxy)
            {
                proxy->Dispose();
                proxy = nullptr;
            }
            if (gnbApp)
            {
                gnbApp->Dispose();
                gnbApp = nullptr;
            }
            if (mmeApp)
            {
                mmeApp->Dispose();
                mmeApp = nullptr;
            }
            if (rrc)
            {
                rrc->Dispose();
                rrc = nullptr;
            }
            Simulator::Destroy();
        }

        Ptr<NrEpcGnbApplication> gnbApp; ///< gNB application under test
        Ptr<NrEpcMmeApplication> mmeApp; ///< MME application behind the proxy
        Ptr<NrNtnS1apDelayProxy> proxy;  ///< S1-AP feeder delay proxy
        Ptr<NrGnbRrc> rrc;               ///< Standalone gNB RRC
    };

    /**
     * @brief Format a list of RNTIs as a comma separated string.
     *
     * @param v RNTI list.
     * @return Comma separated representation (empty string for an empty list).
     */
    static std::string Join(const std::vector<uint16_t>& v)
    {
        std::ostringstream oss;
        for (size_t i = 0; i < v.size(); ++i)
        {
            oss << (i ? "," : "") << v[i];
        }
        return oss.str();
    }

    /**
     * @brief Create a node with an Internet stack hosting the S1-related sockets.
     *
     * @return Node with an Internet stack installed.
     */
    static Ptr<Node> CreateInternetNode()
    {
        Ptr<Node> node = CreateObject<Node>();
        InternetStackHelper internet;
        internet.Install(node);
        return node;
    }

    /**
     * @brief Create an isolated NrEpcGnbApplication bound to UDP placeholder NR sockets.
     *
     * @param node Node with an Internet stack.
     * @return The gNB application for cell kCellId.
     */
    static Ptr<NrEpcGnbApplication> CreateGnbApp(Ptr<Node> node)
    {
        const TypeId udp = TypeId::LookupByName("ns3::UdpSocketFactory");
        return CreateObject<NrEpcGnbApplication>(Socket::CreateSocket(node, udp),
                                                 Socket::CreateSocket(node, udp),
                                                 Socket::CreateSocket(node, udp),
                                                 kCellId);
    }

    /**
     * @brief Build a single E-RAB to be setup item.
     *
     * @param qfi QoS flow / E-RAB identifier.
     * @param teid SGW GTP-U TEID.
     * @return E-RAB item.
     */
    static std::list<NrEpcS1apSapGnb::ErabToBeSetupItem> MakeErab(uint8_t qfi, uint32_t teid)
    {
        NrEpcS1apSapGnb::ErabToBeSetupItem erab;
        erab.erabId = qfi;
        erab.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
        erab.transportLayerAddress = Ipv4Address("10.0.0.1");
        erab.sgwTeid = teid;
        erab.gnbTeid = teid;
        return {erab};
    }

    /**
     * @brief Sub-test 1: UE detaches / RLFs during the S1-AP RTT; the delayed INITIAL CONTEXT
     *        SETUP REQUEST must not reach NrGnbRrc for the released RNTI.
     */
    void VerifyStaleIcsAfterUeContextReleaseIsDropped()
    {
        GnbS1uHandoverTestS1apSapMme mme;
        S1apDelayRecordingS1SapUser rrcUser;
        S1apHarnessGuard guard;
        guard.gnbApp = CreateGnbApp(CreateInternetNode());
        guard.gnbApp->SetS1SapUser(&rrcUser);
        guard.gnbApp->SetS1apSapMme(&mme);

        constexpr uint64_t imsi = 11;
        constexpr uint16_t rnti = 5;
        guard.gnbApp->GetS1SapProvider()->InitialUeMessage(imsi, rnti);
        guard.gnbApp->GetS1SapProvider()->UeContextRelease(rnti);
        guard.gnbApp->GetS1apSapGnb()->InitialContextSetupRequest(imsi, rnti, MakeErab(1, 100));

        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.drbRntis),
                              std::string(""),
                              "Delayed ICS after UeContextRelease must not request a DRB for the "
                              "released RNTI (NrGnbRrc would dereference a null UE manager)");
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.icsRntis),
                              std::string(""),
                              "Delayed ICS after UeContextRelease must not be forwarded to RRC");
    }

    /**
     * @brief Sub-test 2: the UE re-attaches with a new RNTI during the S1-AP RTT; the delayed
     *        response of the released association must not be redirected to the new RNTI.
     */
    void VerifyStaleIcsNotRedirectedToReattachedRnti()
    {
        GnbS1uHandoverTestS1apSapMme mme;
        S1apDelayRecordingS1SapUser rrcUser;
        S1apHarnessGuard guard;
        guard.gnbApp = CreateGnbApp(CreateInternetNode());
        guard.gnbApp->SetS1SapUser(&rrcUser);
        guard.gnbApp->SetS1apSapMme(&mme);

        constexpr uint64_t imsi = 11;
        constexpr uint16_t oldRnti = 5;
        constexpr uint16_t newRnti = 7;
        guard.gnbApp->GetS1SapProvider()->InitialUeMessage(imsi, oldRnti);
        guard.gnbApp->GetS1SapProvider()->UeContextRelease(oldRnti);
        guard.gnbApp->GetS1SapProvider()->InitialUeMessage(imsi, newRnti);

        guard.gnbApp->GetS1apSapGnb()->InitialContextSetupRequest(imsi,
                                                                  oldRnti,
                                                                  MakeErab(1, 100));
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.drbRntis),
                              std::string(""),
                              "Stale ICS (gNB UE S1AP ID " << oldRnti
                                                           << ") must not set up a DRB on the "
                                                              "re-attached RNTI "
                                                           << newRnti);
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.icsRntis),
                              std::string(""),
                              "Stale ICS must not be delivered to the re-attached RNTI");

        guard.gnbApp->GetS1apSapGnb()->InitialContextSetupRequest(imsi,
                                                                  newRnti,
                                                                  MakeErab(1, 200));
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.drbRntis),
                              std::string("7"),
                              "The ICS of the current association must set up exactly one DRB "
                              "on the re-attached RNTI");
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.icsRntis),
                              std::string("7"),
                              "The ICS of the current association must reach the re-attached "
                              "RNTI exactly once");
    }

    /**
     * @brief Sub-test 3: the released RNTI is reassigned to another UE during the S1-AP RTT;
     *        the delayed response of the first UE must not corrupt the second UE context.
     */
    void VerifyStaleIcsNotDeliveredToReusedRnti()
    {
        GnbS1uHandoverTestS1apSapMme mme;
        S1apDelayRecordingS1SapUser rrcUser;
        S1apHarnessGuard guard;
        guard.gnbApp = CreateGnbApp(CreateInternetNode());
        guard.gnbApp->SetS1SapUser(&rrcUser);
        guard.gnbApp->SetS1apSapMme(&mme);

        constexpr uint64_t imsiA = 11;
        constexpr uint64_t imsiB = 22;
        constexpr uint16_t rnti = 5;
        guard.gnbApp->GetS1SapProvider()->InitialUeMessage(imsiA, rnti);
        guard.gnbApp->GetS1SapProvider()->UeContextRelease(rnti);
        guard.gnbApp->GetS1SapProvider()->InitialUeMessage(imsiB, rnti);

        guard.gnbApp->GetS1apSapGnb()->InitialContextSetupRequest(imsiA, rnti, MakeErab(1, 100));
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.drbRntis),
                              std::string(""),
                              "Stale ICS of IMSI " << imsiA << " must not set up a DRB on RNTI "
                                                   << rnti << " now owned by IMSI " << imsiB);
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.icsRntis),
                              std::string(""),
                              "Stale ICS of a released UE must not reach a UE reusing its RNTI");

        guard.gnbApp->GetS1apSapGnb()->InitialContextSetupRequest(imsiB, rnti, MakeErab(1, 300));
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.drbRntis),
                              std::string("5"),
                              "The ICS of the UE owning the RNTI must set up exactly one DRB");
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.icsRntis),
                              std::string("5"),
                              "The ICS of the UE owning the RNTI must be delivered once");
    }

    /**
     * @brief Sub-test 4: delayed PATH SWITCH REQUEST ACKNOWLEDGE after the target-cell UE
     *        context is released, or after the UE re-attached with another RNTI, is dropped,
     *        while a matching acknowledge is still delivered.
     */
    void VerifyStalePathSwitchAckIsDropped()
    {
        GnbS1uHandoverTestS1apSapMme mme;
        S1apDelayRecordingS1SapUser rrcUser;
        S1apHarnessGuard guard;
        guard.gnbApp = CreateGnbApp(CreateInternetNode());
        guard.gnbApp->SetS1SapUser(&rrcUser);
        guard.gnbApp->SetS1apSapMme(&mme);

        auto pathSwitch = [&](uint64_t imsi, uint16_t rnti, uint32_t teid) {
            NrEpcGnbS1SapProvider::PathSwitchRequestParameters p;
            p.rnti = rnti;
            p.cellId = kCellId;
            p.mmeUeS1Id = static_cast<uint32_t>(imsi);
            p.flowsToBeSwitched.push_back({1, teid});
            guard.gnbApp->GetS1SapProvider()->PathSwitchRequest(p);
        };
        auto ack = [&](uint64_t imsi, uint16_t rnti) {
            guard.gnbApp->GetS1apSapGnb()->PathSwitchRequestAcknowledge(rnti, imsi, kCellId, {});
        };

        // Matching acknowledge is delivered
        pathSwitch(31, 4, 400);
        ack(31, 4);
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.psrAckRntis),
                              std::string("4"),
                              "A matching PATH SWITCH REQUEST ACKNOWLEDGE must be delivered");

        // Released during the S1-AP RTT
        pathSwitch(11, 5, 500);
        guard.gnbApp->GetS1SapProvider()->UeContextRelease(5);
        ack(11, 5);
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.psrAckRntis),
                              std::string("4"),
                              "PATH SWITCH REQUEST ACKNOWLEDGE after UeContextRelease must not "
                              "reach RRC for the released RNTI");

        // Re-attached with another RNTI during the S1-AP RTT
        pathSwitch(12, 6, 600);
        guard.gnbApp->GetS1SapProvider()->UeContextRelease(6);
        guard.gnbApp->GetS1SapProvider()->InitialUeMessage(12, 9);
        ack(12, 6);
        NS_TEST_EXPECT_MSG_EQ(Join(rrcUser.psrAckRntis),
                              std::string("4"),
                              "Stale PATH SWITCH REQUEST ACKNOWLEDGE (gNB UE S1AP ID 6) must not "
                              "be redirected to the re-attached RNTI 9");
    }

#ifdef NR_NTN_S1AP_TEST_HAS_FORK
    /**
     * @brief Run @p fn in a forked child process so a crash is reported as a test failure.
     *
     * @param fn Function to run in the child process.
     * @param outcome Output description of how the child terminated.
     * @return True if the child exited normally with status 0.
     */
    static bool RunsWithoutCrash(const std::function<void()>& fn, std::string* outcome)
    {
        std::cout.flush();
        std::cerr.flush();
        std::clog.flush();
        std::fflush(nullptr);
        const pid_t pid = fork();
        if (pid < 0)
        {
            *outcome = "fork failed";
            return false;
        }
        if (pid == 0)
        {
            fn();
            _exit(0);
        }
        int status = 0;
        if (waitpid(pid, &status, 0) != pid)
        {
            *outcome = "waitpid failed";
            return false;
        }
        std::ostringstream oss;
        if (WIFEXITED(status))
        {
            oss << "exited with status " << WEXITSTATUS(status);
            *outcome = oss.str();
            return WEXITSTATUS(status) == 0;
        }
        if (WIFSIGNALED(status))
        {
            oss << "terminated by signal " << WTERMSIG(status);
        }
        else
        {
            oss << "terminated abnormally";
        }
        *outcome = oss.str();
        return false;
    }
#endif

    /**
     * @brief Sub-test 5: NrGnbRrc S1 SAP user handlers for an RNTI without UE context (UE
     *        released during the S1-AP RTT) must be ignored instead of dereferencing a null
     *        NrUeManager. Each call runs in a child process so a crash fails cleanly.
     */
    void VerifyGnbRrcIgnoresS1apResponsesForUnknownRnti()
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
        S1apHarnessGuard guard;
        guard.rrc = CreateObject<NrGnbRrc>();
        constexpr uint16_t releasedRnti = 7;
        NS_TEST_ASSERT_MSG_EQ(guard.rrc->HasUeManager(releasedRnti),
                              false,
                              "Precondition: no UE context for the released RNTI");
        NrEpcGnbS1SapUser* sap = guard.rrc->GetS1SapUser();
        NS_TEST_ASSERT_MSG_NE(sap, nullptr, "NrGnbRrc must expose its S1 SAP user");

        std::string outcome;
        bool ok = RunsWithoutCrash(
            [sap]() {
                NrEpcGnbS1SapUser::DataRadioBearerSetupRequestParameters p;
                p.rnti = releasedRnti;
                p.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                p.qfi = 1;
                p.gtpTeid = 100;
                p.transportLayerAddress = Ipv4Address("10.0.0.1");
                sap->DataRadioBearerSetupRequest(p);
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "NrGnbRrc::DoDataRadioBearerSetupRequest for an RNTI without UE "
                              "context must be ignored (child "
                                  << outcome << ")");

        ok = RunsWithoutCrash(
            [sap]() {
                NrEpcGnbS1SapUser::InitialContextSetupRequestParameters p;
                p.rnti = releasedRnti;
                sap->InitialContextSetupRequest(p);
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "NrGnbRrc::DoInitialContextSetupRequest for an RNTI without UE "
                              "context must be ignored (child "
                                  << outcome << ")");

        ok = RunsWithoutCrash(
            [sap]() {
                NrEpcGnbS1SapUser::PathSwitchRequestAcknowledgeParameters p;
                p.rnti = releasedRnti;
                sap->PathSwitchRequestAcknowledge(p);
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "NrGnbRrc::DoPathSwitchRequestAcknowledge for an RNTI without UE "
                              "context must be ignored (child "
                                  << outcome << ")");
#endif
    }

    /**
     * @brief Record of an MME Attach trace firing (InitialUeMessage processed by the MME).
     */
    struct AttachRecord
    {
        Time at;          ///< Simulation time of the delivery at the MME
        uint64_t imsi{0}; ///< IMSI reported by the MME
    };

    /**
     * @brief Build the gNB / MME pair with the S1-AP delay proxy installed in between.
     *
     * @param guard Guard receiving the created objects.
     * @param rrcUser Stub S1 SAP user of the gNB application.
     * @param imsi Subscriber registered at the MME.
     * @param delayCb One-way delay provider of the proxy.
     * @param attaches Output vector receiving MME Attach records.
     */
    static void BuildProxyHarness(S1apHarnessGuard& guard,
                                  S1apDelayRecordingS1SapUser& rrcUser,
                                  uint64_t imsi,
                                  NrNtnS1apDelayProxy::DelayProviderCallback delayCb,
                                  std::vector<AttachRecord>* attaches)
    {
        Ptr<Node> node = CreateInternetNode();
        guard.gnbApp = CreateGnbApp(node);
        guard.gnbApp->SetS1SapUser(&rrcUser);

        guard.mmeApp = CreateObject<NrEpcMmeApplication>();
        Ptr<Socket> s11 = Socket::CreateSocket(node, TypeId::LookupByName("ns3::UdpSocketFactory"));
        // Unroutable SGW: the CreateSessionRequest is dropped, only the attach is observed
        guard.mmeApp->AddSgw(Ipv4Address("10.255.255.1"), Ipv4Address("10.255.255.2"), s11);
        guard.mmeApp->AddUe(imsi);
        guard.mmeApp->TraceConnectWithoutContext(
            "Attach",
            MakeBoundCallback(
                +[](std::vector<AttachRecord>* out, uint64_t id, uint16_t cellId, bool roaming) {
                    out->push_back({Simulator::Now(), id});
                },
                attaches));

        guard.proxy = CreateObject<NrNtnS1apDelayProxy>();
        guard.proxy->Install(kCellId, guard.gnbApp, guard.mmeApp, delayCb);
    }

    /**
     * @brief Sub-test 6: disposing the proxy while an S1-AP message is in flight must cancel
     *        the pending delivery that holds a raw SAP pointer.
     */
    void VerifyProxyDisposeCancelsInFlightDelivery()
    {
        constexpr uint64_t imsi = 41;
        S1apDelayRecordingS1SapUser rrcUser;
        std::vector<AttachRecord> controlAttaches;
        std::vector<AttachRecord> attaches;

        // Control: without disposal the InitialUeMessage reaches the MME after the delay
        {
            S1apHarnessGuard guard;
            BuildProxyHarness(guard,
                              rrcUser,
                              imsi,
                              NrNtnS1apDelayProxy::DelayProviderCallback(),
                              &controlAttaches);
            guard.proxy->SetFixedOneWayDelay(MilliSeconds(100));
            Ptr<NrEpcGnbApplication> gnbApp = guard.gnbApp;
            Simulator::Schedule(MilliSeconds(0), [gnbApp]() {
                gnbApp->GetS1SapProvider()->InitialUeMessage(imsi, 5);
            });
            Simulator::Stop(Seconds(1));
            Simulator::Run();
            NS_TEST_EXPECT_MSG_EQ(controlAttaches.size(),
                                  1U,
                                  "Control: InitialUeMessage must reach the MME via the proxy");
            if (!controlAttaches.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(controlAttaches[0].at,
                                      MilliSeconds(100),
                                      "Control: the feeder one-way delay must be applied");
            }
        }

        S1apHarnessGuard guard;
        BuildProxyHarness(guard,
                          rrcUser,
                          imsi,
                          NrNtnS1apDelayProxy::DelayProviderCallback(),
                          &attaches);
        guard.proxy->SetFixedOneWayDelay(MilliSeconds(100));
        Ptr<NrEpcGnbApplication> gnbApp = guard.gnbApp;
        Ptr<NrNtnS1apDelayProxy> proxy = guard.proxy;
        Simulator::Schedule(MilliSeconds(0), [gnbApp]() {
            gnbApp->GetS1SapProvider()->InitialUeMessage(imsi, 5);
        });
        Simulator::Schedule(MilliSeconds(50), [proxy, gnbApp]() {
            // The gNB application must not keep using the disposed proxy SAP
            gnbApp->SetS1apSapMme(nullptr);
            proxy->Dispose();
        });
        Simulator::Stop(Seconds(1));
        Simulator::Run();
        NS_TEST_EXPECT_MSG_EQ(attaches.size(),
                              0U,
                              "NrNtnS1apDelayProxy::Dispose must cancel the in-flight S1-AP "
                              "delivery holding a raw SAP pointer (use-after-free on disposal)");
    }

    /**
     * @brief Sub-test 7: when the dynamic feeder one-way delay shrinks between two S1-AP
     *        messages of the same UE, the later message must not overtake the earlier one
     *        (SCTP in-order delivery).
     */
    void VerifyProxyPreservesFifoWhenDelayShrinks()
    {
        constexpr uint64_t imsi = 51;
        S1apDelayRecordingS1SapUser rrcUser;
        std::vector<AttachRecord> attaches;
        Time oneWayDelay = MilliSeconds(300);

        S1apHarnessGuard guard;
        BuildProxyHarness(guard,
                          rrcUser,
                          imsi,
                          MakeBoundCallback(+[](Time* d) -> Time { return *d; }, &oneWayDelay),
                          &attaches);
        Ptr<NrEpcGnbApplication> gnbApp = guard.gnbApp;
        Simulator::Schedule(MilliSeconds(0), [gnbApp]() {
            gnbApp->GetS1SapProvider()->InitialUeMessage(imsi, 5);
        });
        Simulator::Schedule(MilliSeconds(10), [gnbApp, &oneWayDelay]() {
            // Gateway switch: the feeder one-way delay drops from 300 ms to 20 ms
            oneWayDelay = MilliSeconds(20);
            gnbApp->GetS1SapProvider()->InitialUeMessage(imsi, 6);
        });
        Simulator::Stop(Seconds(1));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(attaches.size(), 2U, "Both S1-AP messages must reach the MME");
        NS_TEST_EXPECT_MSG_EQ(attaches[0].at,
                              MilliSeconds(300),
                              "The first S1-AP message must be delivered first, after its "
                              "300 ms one-way delay (no overtaking by the later message)");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(attaches[1].at,
                                    attaches[0].at,
                                    "S1-AP deliveries must stay in sending order");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(attaches[1].at,
                                    MilliSeconds(300),
                                    "The second S1-AP message must not overtake the first one "
                                    "sent with a longer feeder delay (SCTP FIFO)");
    }

    void DoRun() override
    {
        VerifyStaleIcsAfterUeContextReleaseIsDropped();
        VerifyStaleIcsNotRedirectedToReattachedRnti();
        VerifyStaleIcsNotDeliveredToReusedRnti();
        VerifyStalePathSwitchAckIsDropped();
        VerifyGnbRrcIgnoresS1apResponsesForUnknownRnti();
        VerifyProxyDisposeCancelsInFlightDelivery();
        VerifyProxyPreservesFifoWhenDelayShrinks();
    }
};

// -----------------------------------------------------------------------------
// Case 11: NrNtnKpiCollector Handover Trace Lifecycle & Multi-UE / Sub-Window Throughput
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Minimal mock UE CPHY SAP provider for deterministic NrNtnKpiCollector handover tests.
 */
class MockKpiUeCphySapProvider : public NrUeCphySapProvider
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
    uint16_t m_cellId{0};  ///< Synchronized cell ID
    uint32_t m_arfcn{100}; ///< Configured carrier ARFCN
};

/**
 * @ingroup tests
 * @brief Minimal mock UE CMAC SAP provider for deterministic NrNtnKpiCollector handover tests.
 */
class MockKpiUeCmacSapProvider : public NrUeCmacSapProvider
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
 * @brief Minimal mock UE CCM RRC SAP provider for deterministic NrNtnKpiCollector handover tests.
 */
class MockKpiUeCcmRrcSapProvider : public NrUeCcmRrcSapProvider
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
 * @brief Minimal no-op MAC SAP provider for deterministic NrNtnKpiCollector handover tests.
 */
class MockKpiMacSapProvider : public NrMacSapProvider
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
 * @brief Minimal no-op UE RRC SAP user for deterministic NrNtnKpiCollector handover tests.
 */
class MockKpiUeRrcSapUser : public NrUeRrcSapUser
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
 * @brief Minimal no-op AS SAP user for deterministic NrNtnKpiCollector handover tests.
 */
class MockKpiAsSapUser : public NrAsSapUser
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
 * @brief Quarantine buffer tracking destruction and poisoning freed NrNtnKpiCollector memory.
 */
struct KpiCollectorQuarantine
{
    static constexpr uint8_t kPoisonByte = 0x5A; ///< Poison fill written upon deletion
    void* ptr{nullptr};                          ///< Quarantined object storage address
    std::size_t size{0};                         ///< Quarantined object byte size
    bool destroyed{false};                       ///< True once operator delete ran

    /**
     * @brief Release any quarantined storage back to the global allocator.
     */
    void Release()
    {
        if (ptr != nullptr)
        {
            ::operator delete(ptr);
            ptr = nullptr;
            size = 0;
        }
    }

    /**
     * @brief Verify all bytes in the quarantined object storage still hold the poison fill.
     *
     * @return True if storage was quarantined and zero bytes were mutated after deletion.
     */
    bool IsPoisonIntact() const
    {
        if (ptr == nullptr || size == 0)
        {
            return false;
        }
        const auto* bytes = static_cast<const uint8_t*>(ptr);
        for (std::size_t i = 0; i < size; ++i)
        {
            if (bytes[i] != kPoisonByte)
            {
                return false;
            }
        }
        return true;
    }
};

/**
 * @ingroup tests
 * @brief Zero-overhead NrNtnKpiCollector subclass that poisons and quarantines its storage on
 *        destruction so any dangling raw-this trace callback fails deterministically.
 */
class QuarantinedKpiCollector : public NrNtnKpiCollector
{
  public:
    /**
     * @brief Get the TypeId for the test subclass.
     *
     * @return Object TypeId inheriting from NrNtnKpiCollector.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::QuarantinedNrNtnKpiCollectorTest")
                                .SetParent<NrNtnKpiCollector>()
                                .AddConstructor<QuarantinedKpiCollector>();
        return tid;
    }

    /**
     * @brief Access the process-local quarantine state.
     *
     * @return Reference to the quarantine record.
     */
    static KpiCollectorQuarantine& Quarantine()
    {
        static KpiCollectorQuarantine q;
        return q;
    }

    /**
     * @brief Allocate storage from the global operator new.
     *
     * @param sz Allocation size in bytes.
     * @return Allocated storage pointer.
     */
    static void* operator new(std::size_t sz)
    {
        return ::operator new(sz);
    }

    /**
     * @brief Poison and quarantine storage on unsized delete.
     *
     * @param ptr Pointer to freed object storage.
     */
    static void operator delete(void* ptr) noexcept
    {
        operator delete(ptr, sizeof(QuarantinedKpiCollector));
    }

    /**
     * @brief Poison and quarantine storage on sized delete.
     *
     * @param ptr Pointer to freed object storage.
     * @param sz Size in bytes of the freed object.
     */
    static void operator delete(void* ptr, std::size_t sz) noexcept
    {
        if (ptr == nullptr)
        {
            return;
        }
        auto& q = Quarantine();
        q.Release();
        std::memset(ptr, KpiCollectorQuarantine::kPoisonByte, sz);
        q.ptr = ptr;
        q.size = sz;
        q.destroyed = true;
    }
};

/**
 * @ingroup tests
 * @brief Bundle of mock SAP objects backing a single standalone NrUeRrc.
 */
struct KpiMockUeSapBundle
{
    MockKpiUeCphySapProvider cphy;   ///< Mock UE CPHY SAP provider
    MockKpiUeCmacSapProvider cmac;   ///< Mock UE CMAC SAP provider
    MockKpiUeCcmRrcSapProvider ccm;  ///< Mock UE CCM RRC SAP provider
    MockKpiMacSapProvider mac;       ///< Mock MAC SAP provider
    MockKpiUeRrcSapUser rrcUser;     ///< Mock UE RRC SAP user
    MockKpiAsSapUser asUser;         ///< Mock AS SAP user
};

/**
 * @ingroup tests
 * @brief RAII cleanup guard disposing KPI collectors, UE RRCs, sockets, and simulator state
 *        before stack-allocated mock SAPs leave scope.
 */
struct KpiCollectorTestGuard
{
    std::vector<Ptr<NrNtnKpiCollector>> collectors; ///< Collectors to dispose on scope exit
    std::vector<Ptr<NrUeNetDevice>> ueDevs;         ///< UE devices to detach from nodes/RRCs
    std::vector<Ptr<NrGnbNetDevice>> gnbDevs;       ///< gNB devices to detach from nodes
    std::vector<Ptr<NrUeRrc>> ueRrcs;               ///< Standalone UE RRCs to dispose cleanly
    std::vector<Ptr<Socket>> txSockets;             ///< UDP sender sockets to close on exit

    /**
     * @brief Dispose all tracked radio bearers on a standalone NrUeRrc.
     *
     * @param rrc Standalone NrUeRrc to dispose.
     */
    static void DisposeUeRrc(Ptr<NrUeRrc>& rrc)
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
     * @brief Destructor releasing all tracked objects before Simulator::Destroy().
     */
    ~KpiCollectorTestGuard()
    {
        for (auto& c : collectors)
        {
            if (c)
            {
                c->Dispose();
                c = nullptr;
            }
        }
        collectors.clear();
        for (auto& rrc : ueRrcs)
        {
            DisposeUeRrc(rrc);
        }
        ueRrcs.clear();
        for (auto& ue : ueDevs)
        {
            if (ue)
            {
                ue->Dispose();
                ue = nullptr;
            }
        }
        ueDevs.clear();
        for (auto& gnb : gnbDevs)
        {
            if (gnb)
            {
                gnb->Dispose();
                gnb = nullptr;
            }
        }
        gnbDevs.clear();
        for (auto& sock : txSockets)
        {
            if (sock)
            {
                sock->Close();
                sock = nullptr;
            }
        }
        txSockets.clear();
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Regression tests for NrNtnKpiCollector handover trace lifecycle safety (destructor,
 *        DoDispose, re-Configure) and throughput window accounting (multi-UE single snapshot
 *        and sub-window delta bytes per 3GPP TR 38.821 Sec. 6.1.1).
 */
class NrNtnKpiCollectorLifecycleAndThroughputTestCase : public TestCase
{
  public:
    NrNtnKpiCollectorLifecycleAndThroughputTestCase()
        : TestCase("NrNtnKpiCollector disconnects handover traces on lifecycle transitions and "
                   "computes accurate multi-UE single-snapshot and sub-window throughput")
    {
    }

  private:
    /**
     * @brief Build an NrGnbNetDevice mounted on a LEO-altitude ECEF node.
     *
     * @param guard RAII cleanup guard tracking the device.
     * @param cellId Serving cell ID.
     * @return Pair of (gNB node, gNB net device).
     */
    static std::pair<Ptr<Node>, Ptr<NrGnbNetDevice>> CreateMockGnb(KpiCollectorTestGuard& guard,
                                                                   uint16_t cellId)
    {
        Ptr<Node> node = CreateObject<Node>();
        Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
        mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        node->AggregateObject(mob);

        Ptr<NrGnbNetDevice> dev = CreateObject<NrGnbNetDevice>();
        dev->SetNode(node);
        dev->SetCellId(cellId);
        dev->SetRrc(CreateObject<NrGnbRrc>());
        dev->SetAttribute("NrGnbComponentCarrierManager",
                          PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));
        guard.gnbDevs.push_back(dev);
        return {node, dev};
    }

    /**
     * @brief Build an NrUeNetDevice paired with a standalone NrUeRrc backed by mock SAPs.
     *
     * @param guard RAII cleanup guard tracking the device and RRC.
     * @param saps Caller-owned mock SAP bundle outliving @p guard.
     * @param imsi UE IMSI.
     * @return Tuple of (UE node, UE net device, UE RRC).
     */
    static std::tuple<Ptr<Node>, Ptr<NrUeNetDevice>, Ptr<NrUeRrc>> CreateMockUeWithRrc(
        KpiCollectorTestGuard& guard,
        KpiMockUeSapBundle& saps,
        uint64_t imsi)
    {
        Ptr<Node> node = CreateObject<Node>();
        Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
        mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        node->AggregateObject(mob);

        Ptr<NrUeRrc> rrc = CreateObject<NrUeRrc>();
        rrc->SetUseRlcSm(false);
        rrc->SetAttribute("UseNtnRlcAm", BooleanValue(false));
        rrc->SetAttribute("EnableRachLessHandover", BooleanValue(false));
        rrc->InitializeSap();
        rrc->SetNrCcmRrcSapProvider(&saps.ccm);
        rrc->SetNrMacSapProvider(&saps.mac);
        rrc->SetNrUeCphySapProvider(&saps.cphy, 0);
        rrc->SetNrUeCmacSapProvider(&saps.cmac, 0);
        rrc->SetNrUeRrcSapUser(&saps.rrcUser);
        rrc->SetAsSapUser(&saps.asUser);
        rrc->SetImsi(imsi);
        rrc->InitializeSrb0();

        Ptr<NrUeNetDevice> dev = CreateObject<NrUeNetDevice>();
        dev->SetNode(node);
        dev->SetAttribute("NrUeRrc", PointerValue(rrc));
        dev->SetImsi(imsi);

        guard.ueDevs.push_back(dev);
        guard.ueRrcs.push_back(rrc);
        return {node, dev, rrc};
    }

    /**
     * @brief Build a standalone NrUeNetDevice without RRC for throughput-only tests.
     *
     * @param guard RAII cleanup guard tracking the device.
     * @param imsi UE IMSI.
     * @return Pair of (UE node, UE net device).
     */
    static std::pair<Ptr<Node>, Ptr<NrUeNetDevice>> CreateMockUeForTraffic(
        KpiCollectorTestGuard& guard,
        uint64_t imsi)
    {
        Ptr<Node> node = CreateObject<Node>();
        Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
        mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        node->AggregateObject(mob);

        Ptr<NrUeNetDevice> dev = CreateObject<NrUeNetDevice>();
        dev->SetNode(node);
        dev->SetImsi(imsi);
        guard.ueDevs.push_back(dev);
        return {node, dev};
    }

    /**
     * @brief Schedule mock-attached NrUeRrc transition to CONNECTED_NORMALLY by t = 4 ms.
     *
     * @param rrc Standalone NrUeRrc instance.
     * @param cellId Initial serving cell ID.
     * @param rnti Initial C-RNTI.
     */
    static void ScheduleUeAttach(Ptr<NrUeRrc> rrc, uint16_t cellId, uint16_t rnti)
    {
        Simulator::Schedule(MilliSeconds(1), [rrc, cellId]() {
            rrc->GetAsSapProvider()->ForceCampedOnGnb(cellId, 100);
            rrc->GetAsSapProvider()->Connect();

            NrRrcSap::MasterInformationBlock mib{};
            mib.dlBandwidth = 25;
            mib.numerology = 0;
            rrc->GetNrUeCphySapUser(0)->RecvMasterInformationBlock(cellId, 100, mib);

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

        Simulator::Schedule(MilliSeconds(2), [rrc, rnti]() {
            rrc->GetNrUeCmacSapUser(0)->SetTemporaryCellRnti(rnti);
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
    }

    /**
     * @brief Build a handover RrcConnectionReconfiguration command for a standalone NrUeRrc.
     *
     * @param targetCellId Target cell ID.
     * @param newRnti Target C-RNTI.
     * @param txId RRC transaction identifier.
     * @return Handover reconfiguration message.
     */
    static NrRrcSap::RrcConnectionReconfiguration BuildHandoverCmd(uint16_t targetCellId,
                                                                   uint16_t newRnti,
                                                                   uint8_t txId)
    {
        NrRrcSap::RrcConnectionReconfiguration hoCmd{};
        hoCmd.rrcTransactionIdentifier = txId;
        hoCmd.haveMobilityControlInfo = true;
        hoCmd.mobilityControlInfo.targetPhysCellId = targetCellId;
        hoCmd.mobilityControlInfo.newUeIdentity = newRnti;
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
        hoCmd.radioResourceConfigDedicated.havePhysicalConfigDedicated = false;
        NrRrcSap::SrbToAddMod srb1{};
        srb1.srbIdentity = 1;
        srb1.logicalChannelConfig.priority = 1;
        srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
        srb1.logicalChannelConfig.prioritizedBitRateKbps = 100;
        srb1.logicalChannelConfig.bucketSizeDurationMs = 100;
        srb1.logicalChannelConfig.logicalChannelGroup = 0;
        hoCmd.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);
        return hoCmd;
    }

    /**
     * @brief Schedule one complete UE handover (HandoverStart at @p startAt, HandoverEndOk at
     *        @p endAt).
     *
     * @param rrc Target standalone NrUeRrc.
     * @param startAt Simulation time of HandoverStart.
     * @param endAt Simulation time of HandoverEndOk.
     * @param targetCellId Target cell ID.
     * @param newRnti New C-RNTI.
     * @param txId RRC transaction identifier.
     */
    static void ScheduleHandover(Ptr<NrUeRrc> rrc,
                                 Time startAt,
                                 Time endAt,
                                 uint16_t targetCellId,
                                 uint16_t newRnti,
                                 uint8_t txId)
    {
        Simulator::Schedule(startAt, [rrc, targetCellId, newRnti, txId]() {
            rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(
                BuildHandoverCmd(targetCellId, newRnti, txId));
        });
        Simulator::Schedule(endAt, [rrc]() {
            rrc->GetNrUeCmacSapUser(0)->NotifyRandomAccessSuccessful();
        });
    }

    /**
     * @brief Install a loopback UDP PacketSink and matching sender socket on @p node.
     *
     * @param guard RAII cleanup guard tracking the sender socket.
     * @param node Node with InternetStackHelper installed.
     * @param port Local UDP listening port.
     * @return Pair of (PacketSink, UDP sender socket targeting 127.0.0.1:@p port).
     */
    static std::pair<Ptr<PacketSink>, Ptr<Socket>> InstallLoopbackSink(
        KpiCollectorTestGuard& guard,
        Ptr<Node> node,
        uint16_t port)
    {
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        ApplicationContainer apps = sinkHelper.Install(node);
        apps.Start(Seconds(0.0));
        Ptr<PacketSink> sink = DynamicCast<PacketSink>(apps.Get(0));

        Ptr<Socket> txSock = Socket::CreateSocket(node, UdpSocketFactory::GetTypeId());
        txSock->Connect(InetSocketAddress(Ipv4Address("127.0.0.1"), port));
        guard.txSockets.push_back(txSock);
        return {sink, txSock};
    }

    /**
     * @brief Schedule a deterministic burst of UDP payload packets into a loopback PacketSink.
     *
     * @param at Simulation time to transmit the burst.
     * @param txSock Connected loopback UDP socket.
     * @param numPackets Number of packets to send in the burst.
     * @param packetBytes Payload size of each packet in bytes.
     */
    static void ScheduleUdpBurst(Time at,
                                 Ptr<Socket> txSock,
                                 uint32_t numPackets,
                                 uint32_t packetBytes)
    {
        Simulator::Schedule(at, [txSock, numPackets, packetBytes]() {
            for (uint32_t i = 0; i < numPackets; ++i)
            {
                txSock->Send(Create<Packet>(packetBytes));
            }
        });
    }

#ifdef NR_NTN_S1AP_TEST_HAS_FORK
    /**
     * @brief Run @p fn in a forked child process so a UAF crash is caught as a clean failure.
     *
     * @param fn Function to execute in the child process.
     * @param outcome Output description of child termination status.
     * @return True if the child exited normally with status 0.
     */
    static bool RunsWithoutCrash(const std::function<void()>& fn, std::string* outcome)
    {
        std::cout.flush();
        std::cerr.flush();
        std::clog.flush();
        std::fflush(nullptr);
        const pid_t pid = fork();
        if (pid < 0)
        {
            *outcome = "fork failed";
            return false;
        }
        if (pid == 0)
        {
            fn();
            _exit(0);
        }
        int status = 0;
        if (waitpid(pid, &status, 0) != pid)
        {
            *outcome = "waitpid failed";
            return false;
        }
        std::ostringstream oss;
        if (WIFEXITED(status))
        {
            oss << "exited with status " << WEXITSTATUS(status);
            *outcome = oss.str();
            return WEXITSTATUS(status) == 0;
        }
        if (WIFSIGNALED(status))
        {
            oss << "terminated by signal " << WTERMSIG(status);
        }
        else
        {
            oss << "terminated abnormally";
        }
        *outcome = oss.str();
        return false;
    }
#endif

    /**
     * @brief Sub-test 1: Destroying NrNtnKpiCollector without calling Dispose() (e.g., when
     *        NrNtnScenarioResult leaves scope before simulation end) must disconnect raw-this
     *        HandoverStart and HandoverEndOk callbacks from NrUeRrc so subsequent handovers do
     *        not trigger heap use-after-free.
     */
    void VerifyDestructorDisconnectsHandoverTracesNoUaf()
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
        for (const bool callStartBeforeDrop : {false, true})
        {
            std::string outcome;
            const bool ok = RunsWithoutCrash(
                [callStartBeforeDrop]() {
                    Config::Reset();
                    KpiMockUeSapBundle ueSaps;
                    KpiCollectorTestGuard guard;

                    auto [gnbNode, gnbDev] = CreateMockGnb(guard, 1);
                    auto [ueNode, ueDev, ueRrc] = CreateMockUeWithRrc(guard, ueSaps, 101);
                    NetDeviceContainer gnbDevs;
                    gnbDevs.Add(gnbDev);
                    NetDeviceContainer ueDevs;
                    ueDevs.Add(ueDev);

                    uint32_t observedStarts = 0;
                    uint32_t observedEnds = 0;
                    ueRrc->TraceConnectWithoutContext(
                        "HandoverStart",
                        MakeBoundCallback(
                            +[](uint32_t* cnt, uint64_t, uint16_t, uint16_t, uint16_t) {
                                ++(*cnt);
                            },
                            &observedStarts));
                    ueRrc->TraceConnectWithoutContext(
                        "HandoverEndOk",
                        MakeBoundCallback(
                            +[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); },
                            &observedEnds));

                    ScheduleUeAttach(ueRrc, 1, 11);

                    auto& quarantine = QuarantinedKpiCollector::Quarantine();
                    quarantine.Release();
                    quarantine.destroyed = false;

                    Ptr<NrNtnKpiCollector> collector = CreateObject<QuarantinedKpiCollector>();
                    collector->Configure(gnbDevs, ueDevs);
                    if (callStartBeforeDrop)
                    {
                        collector->Start(MilliSeconds(5));
                    }

                    // Drop collector without Dispose(), mirroring NrNtnScenarioResult leaving
                    // scope before simulation end.
                    Simulator::Schedule(MilliSeconds(6), [&collector, &quarantine]() {
                        collector = nullptr;
                        if (!quarantine.destroyed)
                        {
                            _exit(3);
                        }
                    });

                    // Subsequent handover fires both HandoverStart and HandoverEndOk while the
                    // freed collector memory is quarantined and poisoned with 0x5A.
                    ScheduleHandover(ueRrc, MilliSeconds(10), MilliSeconds(25), 1, 22, 2);

                    Simulator::Stop(MilliSeconds(35));
                    Simulator::Run();

                    if (observedStarts != 1u || observedEnds != 1u)
                    {
                        quarantine.Release();
                        _exit(5);
                    }
                    if (!quarantine.IsPoisonIntact())
                    {
                        quarantine.Release();
                        _exit(4);
                    }
                    quarantine.Release();
                },
                &outcome);

            NS_TEST_EXPECT_MSG_EQ(
                ok,
                true,
                "~NrNtnKpiCollector() (startBeforeDrop="
                    << callStartBeforeDrop
                    << ") must disconnect HandoverStart/HandoverEndOk traces before freeing "
                       "memory to prevent heap UAF ("
                    << outcome << ")");
        }
#endif
    }

    /**
     * @brief Sub-test 2: NrNtnKpiCollector::DoDispose() must disconnect HandoverStart and
     *        HandoverEndOk trace callbacks so handovers occurring after Dispose() do not fire
     *        into the disposed collector.
     */
    void VerifyDoDisposeDisconnectsHandoverTraces()
    {
        Config::Reset();
        KpiMockUeSapBundle ueSaps;
        KpiCollectorTestGuard guard;

        auto [gnbNode, gnbDev] = CreateMockGnb(guard, 1);
        auto [ueNode, ueDev, ueRrc] = CreateMockUeWithRrc(guard, ueSaps, 102);
        NetDeviceContainer gnbDevs;
        gnbDevs.Add(gnbDev);
        NetDeviceContainer ueDevs;
        ueDevs.Add(ueDev);

        uint32_t observedStarts = 0;
        uint32_t observedEnds = 0;
        ueRrc->TraceConnectWithoutContext(
            "HandoverStart",
            MakeBoundCallback(
                +[](uint32_t* cnt, uint64_t, uint16_t, uint16_t, uint16_t) { ++(*cnt); },
                &observedStarts));
        ueRrc->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(+[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); },
                              &observedEnds));

        ScheduleUeAttach(ueRrc, 1, 12);

        Ptr<NrNtnKpiCollector> collector = CreateObject<NrNtnKpiCollector>();
        collector->Configure(gnbDevs, ueDevs);

        // Handover #1 while active: 15 ms interruption.
        ScheduleHandover(ueRrc, MilliSeconds(10), MilliSeconds(25), 1, 22, 2);

        NrNtnKpiSummary beforeDispose;
        NrNtnKpiSummary rightAfterDispose;
        Simulator::Schedule(MilliSeconds(30), [&]() {
            beforeDispose = collector->GetSummary();
            collector->Dispose();
            rightAfterDispose = collector->GetSummary();
        });

        // Handover #2 after Dispose(): must not be delivered to collector.
        ScheduleHandover(ueRrc, MilliSeconds(40), MilliSeconds(60), 1, 33, 3);

        Simulator::Stop(MilliSeconds(70));
        Simulator::Run();

        const NrNtnKpiSummary afterPostDisposeHo = collector->GetSummary();

        NS_TEST_EXPECT_MSG_EQ(observedStarts,
                              2u,
                              "Precondition: UE RRC must fire HandoverStart twice");
        NS_TEST_EXPECT_MSG_EQ(observedEnds,
                              2u,
                              "Precondition: UE RRC must fire HandoverEndOk twice");
        NS_TEST_EXPECT_MSG_EQ(beforeDispose.totalHandoverStarts,
                              1u,
                              "Active collector must record the first HandoverStart");
        NS_TEST_EXPECT_MSG_EQ(beforeDispose.totalHandoverCompletions,
                              1u,
                              "Active collector must record the first HandoverEndOk");
        NS_TEST_EXPECT_MSG_EQ_TOL(beforeDispose.meanHandoverInterruptionMs,
                                  15.0,
                                  1e-3,
                                  "First handover interruption time must be 15.0 ms");
        NS_TEST_EXPECT_MSG_EQ(
            afterPostDisposeHo.totalHandoverStarts,
            rightAfterDispose.totalHandoverStarts,
            "DoDispose() must disconnect HandoverStart so post-dispose handovers are not counted");
        NS_TEST_EXPECT_MSG_EQ(
            afterPostDisposeHo.totalHandoverCompletions,
            rightAfterDispose.totalHandoverCompletions,
            "DoDispose() must disconnect HandoverEndOk so post-dispose handovers are not counted");
    }

    /**
     * @brief Sub-test 3: Re-calling NrNtnKpiCollector::Configure() must disconnect previously
     *        connected UE RRC handover traces so re-Configure() with the same UE does not
     *        double-count handovers, and re-Configure() with a replacement or empty UE set stops
     *        counting handovers on removed UEs.
     */
    void VerifyReConfigureDisconnectsPreviousHandoverTraces()
    {
        Config::Reset();
        KpiMockUeSapBundle ue0Saps;
        KpiMockUeSapBundle ue1Saps;
        KpiCollectorTestGuard guard;

        auto [gnbNode, gnbDev] = CreateMockGnb(guard, 1);
        auto [ue0Node, ue0Dev, ue0Rrc] = CreateMockUeWithRrc(guard, ue0Saps, 201);
        auto [ue1Node, ue1Dev, ue1Rrc] = CreateMockUeWithRrc(guard, ue1Saps, 202);

        NetDeviceContainer gnbDevs;
        gnbDevs.Add(gnbDev);
        NetDeviceContainer ue0Only;
        ue0Only.Add(ue0Dev);
        NetDeviceContainer ue1Only;
        ue1Only.Add(ue1Dev);

        ScheduleUeAttach(ue0Rrc, 1, 11);
        ScheduleUeAttach(ue1Rrc, 1, 12);

        Ptr<NrNtnKpiCollector> collector = CreateObject<NrNtnKpiCollector>();
        guard.collectors.push_back(collector);

        // Configure twice with the same UE: must not attach duplicate handover callbacks.
        collector->Configure(gnbDevs, ue0Only);
        collector->Configure(gnbDevs, ue0Only);

        // Single handover on UE0 (20 ms interruption).
        ScheduleHandover(ue0Rrc, MilliSeconds(10), MilliSeconds(30), 1, 21, 2);

        NrNtnKpiSummary afterSameUeReconfig;
        uint32_t sampleHoCountAfterReconfig = 0;
        NrNtnKpiSummary rightAfterSwitchToUe1;
        NrNtnKpiSummary afterOldUe0Ho;
        NrNtnKpiSummary afterNewUe1Ho;
        NrNtnKpiSummary rightAfterEmptyReconfig;
        NrNtnKpiSummary afterUe1HoWhenEmpty;

        Simulator::Schedule(MilliSeconds(35), [&]() {
            collector->SampleNow();
            afterSameUeReconfig = collector->GetSummary();
            if (!collector->GetSamples().empty())
            {
                sampleHoCountAfterReconfig = collector->GetSamples().back().handoverCount;
            }
            // Re-Configure to monitor only UE1, replacing UE0.
            collector->Configure(gnbDevs, ue1Only);
            rightAfterSwitchToUe1 = collector->GetSummary();
        });

        // Handover on replaced UE0 must not increment collector counts.
        ScheduleHandover(ue0Rrc, MilliSeconds(45), MilliSeconds(60), 1, 31, 3);
        Simulator::Schedule(MilliSeconds(65), [&]() { afterOldUe0Ho = collector->GetSummary(); });

        // Handover on newly configured UE1 must increment collector counts exactly once.
        ScheduleHandover(ue1Rrc, MilliSeconds(75), MilliSeconds(100), 1, 22, 2);
        Simulator::Schedule(MilliSeconds(105), [&]() {
            afterNewUe1Ho = collector->GetSummary();
            // Re-Configure with an empty UE container must disconnect UE1 as well.
            collector->Configure(gnbDevs, NetDeviceContainer());
            rightAfterEmptyReconfig = collector->GetSummary();
        });

        ScheduleHandover(ue1Rrc, MilliSeconds(115), MilliSeconds(130), 1, 32, 3);
        Simulator::Schedule(MilliSeconds(135),
                            [&]() { afterUe1HoWhenEmpty = collector->GetSummary(); });

        Simulator::Stop(MilliSeconds(145));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(
            afterSameUeReconfig.totalHandoverStarts,
            1u,
            "Re-Configure() with the same UE must not double-count HandoverStart");
        NS_TEST_EXPECT_MSG_EQ(
            afterSameUeReconfig.totalHandoverCompletions,
            1u,
            "Re-Configure() with the same UE must not double-count HandoverEndOk");
        NS_TEST_EXPECT_MSG_EQ(
            sampleHoCountAfterReconfig,
            1u,
            "Per-UE sample handoverCount must equal 1 after re-Configure() and one handover");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            afterSameUeReconfig.meanHandoverInterruptionMs,
            20.0,
            1e-3,
            "Handover interruption time after re-Configure() must remain 20.0 ms");

        NS_TEST_EXPECT_MSG_EQ(
            afterOldUe0Ho.totalHandoverStarts,
            rightAfterSwitchToUe1.totalHandoverStarts,
            "Re-Configure() to a different UE must disconnect HandoverStart from the removed UE");
        NS_TEST_EXPECT_MSG_EQ(
            afterOldUe0Ho.totalHandoverCompletions,
            rightAfterSwitchToUe1.totalHandoverCompletions,
            "Re-Configure() to a different UE must disconnect HandoverEndOk from the removed UE");

        NS_TEST_EXPECT_MSG_EQ(
            afterNewUe1Ho.totalHandoverStarts,
            rightAfterSwitchToUe1.totalHandoverStarts + 1u,
            "Re-Configure() must connect HandoverStart on the newly configured UE");
        NS_TEST_EXPECT_MSG_EQ(
            afterNewUe1Ho.totalHandoverCompletions,
            rightAfterSwitchToUe1.totalHandoverCompletions + 1u,
            "Re-Configure() must connect HandoverEndOk on the newly configured UE");

        NS_TEST_EXPECT_MSG_EQ(
            afterUe1HoWhenEmpty.totalHandoverStarts,
            rightAfterEmptyReconfig.totalHandoverStarts,
            "Re-Configure() with an empty UE container must disconnect previous HandoverStart");
        NS_TEST_EXPECT_MSG_EQ(
            afterUe1HoWhenEmpty.totalHandoverCompletions,
            rightAfterEmptyReconfig.totalHandoverCompletions,
            "Re-Configure() with an empty UE container must disconnect previous HandoverEndOk");
    }

    /**
     * @brief Sub-test 4: On a multi-UE single-snapshot run (delta_t == 0.0 with m_samples.size()
     *        >= 2 and no explicit throughputWindow or trafficDuration), GetSummary() must not
     *        clamp winSec to 1 us and inflate throughput by 1,000,000x.
     */
    void VerifyMultiUeSingleSnapshotThroughputNotInflated()
    {
        Config::Reset();
        KpiCollectorTestGuard guard;

        auto [gnbNode, gnbDev] = CreateMockGnb(guard, 1);
        auto [ue0Node, ue0Dev] = CreateMockUeForTraffic(guard, 301);
        auto [ue1Node, ue1Dev] = CreateMockUeForTraffic(guard, 302);

        InternetStackHelper internet;
        internet.Install(ue0Node);
        internet.Install(ue1Node);

        auto [ue0DlSink, ue0DlTx] = InstallLoopbackSink(guard, ue0Node, 9100);
        auto [ue0UlSink, ue0UlTx] = InstallLoopbackSink(guard, ue0Node, 9101);
        auto [ue1DlSink, ue1DlTx] = InstallLoopbackSink(guard, ue1Node, 9100);
        auto [ue1UlSink, ue1UlTx] = InstallLoopbackSink(guard, ue1Node, 9101);

        NetDeviceContainer gnbDevs;
        gnbDevs.Add(gnbDev);
        NetDeviceContainer ueDevs;
        ueDevs.Add(ue0Dev);
        ueDevs.Add(ue1Dev);

        Ptr<NrNtnKpiCollector> singleSnapCollector = CreateObject<NrNtnKpiCollector>();
        Ptr<NrNtnKpiCollector> startOnceCollector = CreateObject<NrNtnKpiCollector>();
        guard.collectors.push_back(singleSnapCollector);
        guard.collectors.push_back(startOnceCollector);

        singleSnapCollector->Configure(gnbDevs, ueDevs);
        singleSnapCollector->RegisterDlPacketSink(0, ue0DlSink);
        singleSnapCollector->RegisterDlPacketSink(1, ue1DlSink);
        singleSnapCollector->RegisterUlPacketSink(0, ue0UlSink);
        singleSnapCollector->RegisterUlPacketSink(1, ue1UlSink);

        startOnceCollector->Configure(gnbDevs, ueDevs);
        startOnceCollector->RegisterDlPacketSink(0, ue0DlSink);
        startOnceCollector->RegisterDlPacketSink(1, ue1DlSink);
        startOnceCollector->RegisterUlPacketSink(0, ue0UlSink);
        startOnceCollector->RegisterUlPacketSink(1, ue1UlSink);

        // Deliver 1.0 Mb DL (62,500 B/UE = 125,000 B total) and 0.5 Mb UL (31,250 B/UE =
        // 62,500 B total) across [0.1 s, 0.9 s] in 5 bursts of 1,250 B packets.
        constexpr uint32_t kPktBytes = 1250;
        for (uint32_t b = 0; b < 5; ++b)
        {
            const Time t = MilliSeconds(100 + b * 200);
            ScheduleUdpBurst(t, ue0DlTx, 10, kPktBytes);
            ScheduleUdpBurst(t, ue1DlTx, 10, kPktBytes);
            ScheduleUdpBurst(t, ue0UlTx, 5, kPktBytes);
            ScheduleUdpBurst(t, ue1UlTx, 5, kPktBytes);
        }

        // Start() with 500 ms interval at t = 0.95 s before stop at t = 1.0 s triggers only one
        // snapshot for 2 UEs (m_samples.size() == 2, delta_t == 0.0).
        Simulator::Schedule(MilliSeconds(950), [startOnceCollector]() {
            startOnceCollector->Start(MilliSeconds(500));
        });

        // Single manual SampleNow() at t = 1.0 s for 2 UEs (m_samples.size() == 2, delta_t == 0).
        Simulator::Schedule(Seconds(1.0),
                            [singleSnapCollector]() { singleSnapCollector->SampleNow(); });

        Simulator::Stop(Seconds(1.0));
        Simulator::Run();

        const NrNtnKpiSummary singleSum = singleSnapCollector->GetSummary();
        NS_TEST_EXPECT_MSG_EQ(singleSum.sampleCount,
                              2u,
                              "One SampleNow() across 2 UEs must yield 2 samples");
        NS_TEST_EXPECT_MSG_EQ(singleSum.totalDlRxBytes,
                              125000u,
                              "Cumulative DL bytes across 2 UEs must be 125,000 B");
        NS_TEST_EXPECT_MSG_EQ(singleSum.totalUlRxBytes,
                              62500u,
                              "Cumulative UL bytes across 2 UEs must be 62,500 B");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            singleSum.dlThroughputMbps,
            0.0,
            1e-9,
            "Multi-UE single snapshot (delta_t == 0) without explicit window must report 0.0 Mbps "
            "DL rather than clamping winSec to 1 us (1,000,000x inflation)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            singleSum.ulThroughputMbps,
            0.0,
            1e-9,
            "Multi-UE single snapshot (delta_t == 0) without explicit window must report 0.0 Mbps "
            "UL rather than clamping winSec to 1 us (1,000,000x inflation)");

        // Explicit throughputWindow = 1.0 s must still report exact 1.0 Mbps DL / 0.5 Mbps UL.
        const NrNtnKpiSummary explicitWinSum = singleSnapCollector->GetSummary(Seconds(1.0));
        NS_TEST_EXPECT_MSG_EQ_TOL(explicitWinSum.dlThroughputMbps,
                                  1.0,
                                  1e-6,
                                  "Explicit 1.0 s throughputWindow must yield 1.0 Mbps DL");
        NS_TEST_EXPECT_MSG_EQ_TOL(explicitWinSum.ulThroughputMbps,
                                  0.5,
                                  1e-6,
                                  "Explicit 1.0 s throughputWindow must yield 0.5 Mbps UL");

        // Second SampleNow() at the exact same timestamp (t = 1.0 s) still has delta_t == 0.
        singleSnapCollector->SampleNow();
        const NrNtnKpiSummary sameTimeSum = singleSnapCollector->GetSummary();
        NS_TEST_EXPECT_MSG_EQ(sameTimeSum.sampleCount,
                              4u,
                              "Two SampleNow() calls at t = 1.0 s across 2 UEs yield 4 samples");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            sameTimeSum.dlThroughputMbps,
            0.0,
            1e-9,
            "Repeated snapshots at identical timestamp (delta_t == 0) must report 0.0 Mbps DL");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            sameTimeSum.ulThroughputMbps,
            0.0,
            1e-9,
            "Repeated snapshots at identical timestamp (delta_t == 0) must report 0.0 Mbps UL");

        // Start() that fires only once before simulation end must also not inflate throughput.
        const NrNtnKpiSummary startOnceSum = startOnceCollector->GetSummary();
        NS_TEST_EXPECT_MSG_EQ(startOnceSum.sampleCount,
                              2u,
                              "Start(500 ms) at 0.95 s before stop at 1.0 s yields 2 samples");
        NS_TEST_EXPECT_MSG_EQ(startOnceSum.totalDlRxBytes,
                              125000u,
                              "Cumulative DL bytes must be 125,000 B");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            startOnceSum.dlThroughputMbps,
            0.0,
            1e-9,
            "Single-snapshot Start() across 2 UEs must report 0.0 Mbps DL, not 1 Tbps");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            startOnceSum.ulThroughputMbps,
            0.0,
            1e-9,
            "Single-snapshot Start() across 2 UEs must report 0.0 Mbps UL, not 500 Gbps");
    }

    /**
     * @brief Sub-test 5: When GetSummary() falls back to the sampling window (no explicit
     *        throughputWindow or trafficDuration), it must compute throughput from in-window
     *        per-UE delta bytes rather than dividing live cumulative sink->GetTotalRx() by the
     *        sub-window duration, while preserving explicit trafficDuration / throughputWindow
     *        semantics.
     */
    void VerifySubWindowSamplingUsesDeltaBytesNotCumulativeBytes()
    {
        Config::Reset();
        KpiCollectorTestGuard guard;

        auto [gnbNode, gnbDev] = CreateMockGnb(guard, 1);
        auto [ue0Node, ue0Dev] = CreateMockUeForTraffic(guard, 401);
        auto [ue1Node, ue1Dev] = CreateMockUeForTraffic(guard, 402);

        InternetStackHelper internet;
        internet.Install(ue0Node);
        internet.Install(ue1Node);

        auto [ue0DlSink, ue0DlTx] = InstallLoopbackSink(guard, ue0Node, 9200);
        auto [ue0UlSink, ue0UlTx] = InstallLoopbackSink(guard, ue0Node, 9201);
        auto [ue1DlSink, ue1DlTx] = InstallLoopbackSink(guard, ue1Node, 9200);
        auto [ue1UlSink, ue1UlTx] = InstallLoopbackSink(guard, ue1Node, 9201);

        NetDeviceContainer gnbDevs;
        gnbDevs.Add(gnbDev);
        NetDeviceContainer ueDevs;
        ueDevs.Add(ue0Dev);
        ueDevs.Add(ue1Dev);

        auto setupCollector = [&]() {
            Ptr<NrNtnKpiCollector> c = CreateObject<NrNtnKpiCollector>();
            guard.collectors.push_back(c);
            c->Configure(gnbDevs, ueDevs);
            c->RegisterDlPacketSink(0, ue0DlSink);
            c->RegisterDlPacketSink(1, ue1DlSink);
            c->RegisterUlPacketSink(0, ue0UlSink);
            c->RegisterUlPacketSink(1, ue1UlSink);
            return c;
        };

        Ptr<NrNtnKpiCollector> periodicSubWin = setupCollector();
        Ptr<NrNtnKpiCollector> manualSubWin = setupCollector();
        Ptr<NrNtnKpiCollector> idleSubWin = setupCollector();
        Ptr<NrNtnKpiCollector> explicitDurCollector = setupCollector();

        // Asymmetric steady rates using 1,250 B packets (0.01 Mb/pkt):
        //   UE0 DL: 12 pkts / 100 ms = 1.2 Mbps    UE1 DL: 4 pkts / 100 ms = 0.4 Mbps (sum 1.6)
        //   UE0 UL:  2 pkts / 100 ms = 0.2 Mbps    UE1 UL: 6 pkts / 100 ms = 0.6 Mbps (sum 0.8)
        constexpr uint32_t kPktBytes = 1250;
        auto scheduleSteadyBurst = [&](Time at) {
            ScheduleUdpBurst(at, ue0DlTx, 12, kPktBytes);
            ScheduleUdpBurst(at, ue1DlTx, 4, kPktBytes);
            ScheduleUdpBurst(at, ue0UlTx, 2, kPktBytes);
            ScheduleUdpBurst(at, ue1UlTx, 6, kPktBytes);
        };

        // Pre-window traffic: 10 bursts in [0.05 s, 0.95 s] -> 200,000 B DL, 100,000 B UL.
        for (uint32_t b = 0; b < 10; ++b)
        {
            scheduleSteadyBurst(MilliSeconds(50 + b * 100));
        }
        // In-window traffic: 5 bursts in [1.05 s, 1.45 s] -> +100,000 B DL, +50,000 B UL
        // over the 0.5 s sampling window [1.0 s, 1.5 s] (true rates: 1.6 Mbps DL, 0.8 Mbps UL).
        for (uint32_t b = 0; b < 5; ++b)
        {
            scheduleSteadyBurst(MilliSeconds(1050 + b * 100));
        }
        // Post-window traffic: 5 bursts in [1.55 s, 1.75 s] -> +100,000 B DL, +50,000 B UL
        // (final cumulative totals: 400,000 B DL, 200,000 B UL).
        for (uint32_t b = 0; b < 5; ++b)
        {
            scheduleSteadyBurst(MilliSeconds(1550 + b * 50));
        }

        // Collector D: explicit trafficDuration = 0.5 s started at t = 0.0 s.
        explicitDurCollector->Start(MilliSeconds(200), Seconds(0.5));

        // Collector A: periodic sampling over sub-window [1.0 s, 1.5 s] with trafficDuration == 0.
        Simulator::Schedule(Seconds(1.0),
                            [periodicSubWin]() { periodicSubWin->Start(MilliSeconds(100)); });
        NrNtnKpiSummary periodicMidSum;
        Simulator::Schedule(MilliSeconds(1520), [periodicSubWin, &periodicMidSum]() {
            periodicSubWin->Stop();
            periodicMidSum = periodicSubWin->GetSummary();
        });

        // Collector B: manual SampleNow() bounding the exact same sub-window [1.0 s, 1.5 s].
        Simulator::Schedule(Seconds(1.0), [manualSubWin]() { manualSubWin->SampleNow(); });
        Simulator::Schedule(MilliSeconds(1500), [manualSubWin]() { manualSubWin->SampleNow(); });

        // Collector C: idle post-traffic sub-window [1.8 s, 2.0 s] receiving zero new bytes.
        Simulator::Schedule(MilliSeconds(1800), [idleSubWin]() { idleSubWin->SampleNow(); });
        Simulator::Schedule(Seconds(2.0), [idleSubWin]() { idleSubWin->SampleNow(); });

        Simulator::Stop(Seconds(2.0));
        Simulator::Run();

        // Mid-run summary at t = 1.52 s (pre-window bytes excluded, no post-window bytes yet).
        NS_TEST_EXPECT_MSG_EQ(periodicMidSum.sampleCount,
                              12u,
                              "Periodic 100 ms sampling over [1.0 s, 1.5 s] for 2 UEs yields 12 "
                              "samples");
        NS_TEST_EXPECT_MSG_EQ(periodicMidSum.totalDlRxBytes,
                              300000u,
                              "Cumulative DL bytes at t = 1.52 s must be 300,000 B");
        NS_TEST_EXPECT_MSG_EQ(periodicMidSum.totalUlRxBytes,
                              150000u,
                              "Cumulative UL bytes at t = 1.52 s must be 150,000 B");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            periodicMidSum.dlThroughputMbps,
            1.6,
            1e-6,
            "Periodic sub-window [1.0 s, 1.5 s] DL throughput must use in-window delta (1.6 Mbps) "
            "instead of cumulative bytes / 0.5 s (4.8 Mbps)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            periodicMidSum.ulThroughputMbps,
            0.8,
            1e-6,
            "Periodic sub-window [1.0 s, 1.5 s] UL throughput must use in-window delta (0.8 Mbps) "
            "instead of cumulative bytes / 0.5 s (2.4 Mbps)");

        // End-of-sim summary at t = 2.0 s (both pre-window and post-window bytes excluded).
        const NrNtnKpiSummary periodicEndSum = periodicSubWin->GetSummary();
        NS_TEST_EXPECT_MSG_EQ(periodicEndSum.totalDlRxBytes,
                              400000u,
                              "Final cumulative DL bytes across 2 UEs must be 400,000 B");
        NS_TEST_EXPECT_MSG_EQ(periodicEndSum.totalUlRxBytes,
                              200000u,
                              "Final cumulative UL bytes across 2 UEs must be 200,000 B");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            periodicEndSum.dlThroughputMbps,
            1.6,
            1e-6,
            "Post-Stop traffic must not inflate periodic sub-window DL throughput above 1.6 Mbps");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            periodicEndSum.ulThroughputMbps,
            0.8,
            1e-6,
            "Post-Stop traffic must not inflate periodic sub-window UL throughput above 0.8 Mbps");

        // Manual SampleNow() sub-window [1.0 s, 1.5 s] with asymmetric UE0/UE1 rates.
        const NrNtnKpiSummary manualEndSum = manualSubWin->GetSummary();
        NS_TEST_EXPECT_MSG_EQ(manualEndSum.sampleCount,
                              4u,
                              "Two SampleNow() snapshots across 2 UEs must yield 4 samples");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            manualEndSum.dlThroughputMbps,
            1.6,
            1e-6,
            "Manual sub-window [1.0 s, 1.5 s] DL throughput must sum per-UE deltas (1.6 Mbps)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            manualEndSum.ulThroughputMbps,
            0.8,
            1e-6,
            "Manual sub-window [1.0 s, 1.5 s] UL throughput must sum per-UE deltas (0.8 Mbps)");

        // Idle post-traffic sub-window [1.8 s, 2.0 s] must report 0.0 Mbps despite 400 kB prior rx.
        const NrNtnKpiSummary idleSum = idleSubWin->GetSummary();
        NS_TEST_EXPECT_MSG_EQ(idleSum.totalDlRxBytes,
                              400000u,
                              "Idle-window summary must still report 400,000 cumulative DL bytes");
        NS_TEST_EXPECT_MSG_EQ(idleSum.totalUlRxBytes,
                              200000u,
                              "Idle-window summary must still report 200,000 cumulative UL bytes");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            idleSum.dlThroughputMbps,
            0.0,
            1e-9,
            "Idle post-traffic sub-window must report 0.0 Mbps DL rather than cumulative / 0.2 s");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            idleSum.ulThroughputMbps,
            0.0,
            1e-9,
            "Idle post-traffic sub-window must report 0.0 Mbps UL rather than cumulative / 0.2 s");

        // Explicit trafficDuration and explicit throughputWindow precedence must remain intact.
        const NrNtnKpiSummary explicitDurSum = explicitDurCollector->GetSummary();
        NS_TEST_EXPECT_MSG_EQ_TOL(
            explicitDurSum.dlThroughputMbps,
            6.4,
            1e-6,
            "Explicit trafficDuration (0.5 s) must divide cumulative 400,000 B DL to 6.4 Mbps");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            explicitDurSum.ulThroughputMbps,
            3.2,
            1e-6,
            "Explicit trafficDuration (0.5 s) must divide cumulative 200,000 B UL to 3.2 Mbps");

        const NrNtnKpiSummary explicitOverrideSum = explicitDurCollector->GetSummary(Seconds(1.0));
        NS_TEST_EXPECT_MSG_EQ_TOL(
            explicitOverrideSum.dlThroughputMbps,
            3.2,
            1e-6,
            "Explicit throughputWindow (1.0 s) must override trafficDuration (3.2 Mbps DL)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            explicitOverrideSum.ulThroughputMbps,
            1.6,
            1e-6,
            "Explicit throughputWindow (1.0 s) must override trafficDuration (1.6 Mbps UL)");
    }

    void DoRun() override
    {
        VerifyDestructorDisconnectsHandoverTracesNoUaf();
        VerifyDoDisposeDisconnectsHandoverTraces();
        VerifyReConfigureDisconnectsPreviousHandoverTraces();
        VerifyMultiUeSingleSnapshotThroughputNotInflated();
        VerifySubWindowSamplingUsesDeltaBytesNotCumulativeBytes();
    }
};

// Case 11: NrNtnHelper CHO Registration, Doppler SpectrumPhy Wiring, and
//          18-bit RLC/PDCP Global Config Default Isolation
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Verify fixes for three NrNtnHelper::InstallScenario() wiring defects:
 *        (1) 3GPP TS 38.300 Sec. 9.2.3.4 / TS 38.331 Sec. 5.3.5.13, 5.5.4.18, 5.5.4.19:
 *            When SetEnableCho(true, mode) is configured, register serving and neighbor cell
 *            NTN contexts (Earth-surface reference locations and tServiceStop) on every
 *            satellite's NrNtnChoAlgorithm so COND_EVENT_T1, COND_EVENT_D1, HYBRID_A3_NTN, and
 *            multi-satellite CHO pre-prepare and execute without manual cell registration;
 *        (2) 3GPP TR 38.821 Sec. 6.1.3:
 *            Bind SetNtnDopplerModel() on every gNB and UE NrSpectrumPhy (DL sharing
 *            res.dopplerModel with res.kpiCollector) so PreCompensationMode and
 *            FixedResidualCfoHz take effect in live DL and UL PHY without PHY/KPI divergence;
 *        (3) 3GPP TS 38.322 Sec. 6.2.2.3 / TS 38.323 Sec. 6.2.2.2:
 *            Reset NrGnbRrc::QosFlowToRlcMapping, NrUeRrc::UseNtnRlcAm, and NrPdcp
 *            18-bit/reordering defaults when disabled so multi-scenario sweeps without
 *            Config::Reset() do not leak 18-bit RLC/PDCP, SetUseNtnRlcAm(false) is honored,
 *            and gNB 10-bit NrRlcAm vs UE 18-bit NrNtnRlcAm header mismatch cannot occur.
 */
class NrNtnHelperChoDopplerRlcPdcpWiringTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnHelperChoDopplerRlcPdcpWiringTestCase()
        : TestCase("NrNtnHelper CHO cell registration, Doppler NrSpectrumPhy binding, and "
                   "18-bit RLC and PDCP Config default isolation")
    {
    }

  private:
    /**
     * @brief RAII guard closing sockets, destroying simulator state, and resetting Config
     *        defaults before local trace targets unwind.
     */
    struct ChoCleanupGuard
    {
        std::vector<Ptr<Socket>> sockets; ///< Active sockets closed before Simulator::Destroy

        /**
         * @brief Close sockets, destroy simulator state, and restore Config defaults.
         */
        ~ChoCleanupGuard()
        {
            for (auto& s : sockets)
            {
                if (s)
                {
                    s->SetRecvCallback(MakeNullCallback<void, Ptr<Socket>>());
                    s->Close();
                    s = nullptr;
                }
            }
            Simulator::Destroy();
            Config::Reset();
        }
    };

    /**
     * @brief Extract the NrNtnChoAlgorithm installed on a gNB NetDevice.
     *
     * @param dev Satellite gNB NetDevice.
     * @return Installed NrNtnChoAlgorithm pointer, or nullptr if absent.
     */
    static Ptr<NrNtnChoAlgorithm> GetChoAlgorithm(Ptr<NetDevice> dev)
    {
        if (!dev)
        {
            return nullptr;
        }
        PointerValue pv;
        if (!dev->GetAttributeFailSafe("NrHandoverAlgorithm", pv))
        {
            return nullptr;
        }
        return pv.Get<NrNtnChoAlgorithm>();
    }

    /**
     * @brief Schedule a deterministic post-CHO DL UDP burst from remoteHost to the UE.
     *
     * @param sock Bound UDP socket on remoteHost.
     * @param dest Destination UE socket address.
     * @param startOffset Delay after trigger before first packet.
     * @param count Number of UDP packets to send.
     * @param interval Spacing between consecutive packets.
     */
    static void SchedulePostChoDlBurst(Ptr<Socket> sock,
                                       const Address& dest,
                                       Time startOffset,
                                       uint32_t count,
                                       Time interval)
    {
        for (uint32_t k = 0; k < count; ++k)
        {
            Simulator::Schedule(startOffset + interval * k, [sock, dest]() {
                if (sock)
                {
                    sock->SendTo(Create<Packet>(300), 0, dest);
                }
            });
        }
    }

    /**
     * @brief Sub-test 1A: Default SetEnableCho(true) (COND_EVENT_T1) on 2 orbiting SGP4 LEO
     *        satellites with minElevationDeg=88.0 deg (Sat 0 drops below 88 deg at ~2.88 s while
     *        trailing Sat 1 rises to zenith). Must pre-prepare Sat 1 over X2 and autonomously
     *        execute CHO without any manual RegisterServingCell()/RegisterNeighborCell() calls.
     */
    void VerifyCondEventT1AutoRegistrationAndExecution()
    {
        uint32_t targetUeCountAtPrep = 0;
        uint16_t ueCellAtPrep = 0;
        uint32_t hoStartAt1s = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t hoTargetCellId = 0;
        Time hoStartTime = Seconds(0);
        ChoCleanupGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<AerospaceSgp4MobilityModel> sat0Mob = CreateObject<AerospaceSgp4MobilityModel>();
        sat0Mob->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
        satNodes.Get(0)->AggregateObject(sat0Mob);

        // Trailing satellite 0.14 deg behind in mean anomaly (~15.5 km arc, ~88.4 deg elev at t=0,
        // rising toward zenith near t=2.3 s and remaining >88 deg past t=4.0 s).
        Ptr<AerospaceSgp4MobilityModel> sat1Mob = CreateObject<AerospaceSgp4MobilityModel>();
        sat1Mob->SetCircularOrbit(600.0, 53.0, 0.0, 359.86);
        satNodes.Get(1)->AggregateObject(sat1Mob);

        const Vector sat0Geo = sat0Mob->GetGeographicPosition();
        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(sat0Geo.x, sat0Geo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(sat0Geo.x, sat0Geo.y, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        const Vector uePos = aerospace::GetEcefPosition(ue0Mob);
        const double sat0ElT0 = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
            uePos,
            aerospace::GetEcefPosition(sat0Mob));
        const double sat1ElT0 = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
            uePos,
            aerospace::GetEcefPosition(sat1Mob));
        const double sat0ElT32 = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
            uePos,
            sat0Mob->PropagateEcef(Seconds(3.2)).first);
        const double sat1ElT26 = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
            uePos,
            sat1Mob->PropagateEcef(Seconds(2.6)).first);
        const double sat1ElT38 = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
            uePos,
            sat1Mob->PropagateEcef(Seconds(3.8)).first);

        NS_TEST_ASSERT_MSG_GT(sat0ElT0, 89.5, "T1 setup: Sat 0 must start near zenith");
        NS_TEST_ASSERT_MSG_GT(sat1ElT0,
                              88.1,
                              "T1 setup: trailing Sat 1 must start above 88.0 deg cutoff");
        NS_TEST_ASSERT_MSG_LT(sat1ElT0,
                              sat0ElT0,
                              "T1 setup: Sat 0 must start at higher elevation than Sat 1");
        NS_TEST_ASSERT_MSG_LT(sat0ElT32,
                              88.0,
                              "T1 setup: Sat 0 must drop below 88.0 deg before t=3.2 s");
        NS_TEST_ASSERT_MSG_GT(sat1ElT26,
                              88.5,
                              "T1 setup: rising Sat 1 must be near zenith around t=2.6 s");
        NS_TEST_ASSERT_MSG_GT(sat1ElT38,
                              88.2,
                              "T1 setup: Sat 1 must remain visible above 88.0 deg at t=3.8 s");

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetMinElevationDeg(88.0);
        helper->SetExtraLinkMarginDb(15.0);
        helper->SetUseIdealRrc(false);
        helper->SetEnableCho(true); // Default COND_EVENT_T1; no manual cell registration

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrNtnChoAlgorithm> srcChoAlg = GetChoAlgorithm(gnb0);
        Ptr<NrNtnChoAlgorithm> tgtChoAlg = GetChoAlgorithm(gnb1);

        NS_TEST_ASSERT_MSG_NE(srcChoAlg,
                              nullptr,
                              "SetEnableCho(true) must install NrNtnChoAlgorithm on Sat 0");
        NS_TEST_ASSERT_MSG_NE(tgtChoAlg,
                              nullptr,
                              "SetEnableCho(true) must install NrNtnChoAlgorithm on Sat 1");

        const uint16_t dlPort = 9701;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.05));
        sinkApps.Stop(Seconds(4.0));

        Ptr<Socket> remoteTxSock =
            Socket::CreateSocket(res.remoteHost, TypeId::LookupByName("ns3::UdpSocketFactory"));
        remoteTxSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 0));
        cleanupGuard.sockets.push_back(remoteTxSock);
        const Address ueDest = InetSocketAddress(res.ueIpIfaces.GetAddress(0), dlPort);

        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverStart",
            MakeBoundCallback(
                +[](uint32_t* cnt, Time* tOut, uint64_t, uint16_t, uint16_t, uint16_t) {
                    if (*cnt == 0)
                    {
                        *tOut = Simulator::Now();
                    }
                    ++(*cnt);
                },
                &hoStartCount,
                &hoStartTime));

        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](uint32_t* cnt, uint16_t* cidOut, uint64_t, uint16_t cid, uint16_t) {
                    ++(*cnt);
                    *cidOut = cid;
                },
                &hoEndOkCount,
                &hoTargetCellId));

        gnb1->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](Ptr<Socket> sock, Address dest, uint64_t, uint16_t, uint16_t) {
                    SchedulePostChoDlBurst(sock, dest, MilliSeconds(80), 10, MilliSeconds(20));
                },
                remoteTxSock,
                ueDest));

        Simulator::Schedule(MilliSeconds(450), [&]() {
            ueCellAtPrep = ue0->GetRrc()->GetCellId();
            targetUeCountAtPrep = static_cast<uint32_t>(gnb1->GetRrc()->GetUeMap().size());
        });
        Simulator::Schedule(Seconds(1.0), [&]() { hoStartAt1s = hoStartCount; });

        Simulator::Stop(Seconds(4.0));
        Simulator::Run();

        const uint64_t postHoDlRx = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        const NrNtnKpiSummary kpiSum = res.kpiCollector->GetSummary();

        NS_TEST_EXPECT_MSG_EQ(ueCellAtPrep,
                              gnb0->GetCellId(),
                              "T1: UE must initially attach to overhead Sat 0");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            targetUeCountAtPrep,
            1u,
            "T1: NrNtnHelper::InstallScenario() must register serving/neighbor cells so Sat 0 "
            "pre-prepares target Sat 1 over X2 after UE attach");
        NS_TEST_EXPECT_MSG_EQ(hoStartAt1s,
                              0u,
                              "T1: CondEventT1 CHO must not trigger prematurely at t=1.0 s while "
                              "Sat 0 is still near zenith");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "T1: UE must autonomously initiate CondEventT1 CHO before Sat 0 sets");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "T1: CondEventT1 CHO must complete cleanly onto target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(hoTargetCellId,
                              gnb1->GetCellId(),
                              "T1: HandoverEndOk target cell must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetCellId(),
                              gnb1->GetCellId(),
                              "T1: UE serving cell after CHO must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(srcChoAlg->GetTriggeredHandoverCount(),
                              1u,
                              "T1: Source NrNtnChoAlgorithm must record 1 completed CHO handover");
        NS_TEST_EXPECT_MSG_EQ(kpiSum.totalHandoverCompletions,
                              1u,
                              "T1: NrNtnKpiCollector must record 1 completed CHO handover");
        NS_TEST_EXPECT_MSG_GT(postHoDlRx,
                              1000u,
                              "T1: Post-CHO DL UDP burst must deliver > 1 kB via target Sat 1");
    }

    /**
     * @brief Sub-test 1B: SetEnableCho(true, COND_EVENT_D1) on 2 equator satellites separated by
     *        3.0 deg (~334 km ground arc). Moving the UE from Sat 0 nadir to Sat 1 nadir must
     *        satisfy default D1 thresholds (250 km / 220 km / 10 km hys) and execute CHO without
     *        manual RegisterServingCell()/RegisterNeighborCell() calls.
     */
    void VerifyCondEventD1AutoRegistrationAndExecution()
    {
        uint32_t targetUeCountAtPrep = 0;
        uint32_t hoStartBeforeMove = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t hoTargetCellId = 0;
        ChoCleanupGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 3.0, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetExtraLinkMarginDb(15.0);
        helper->SetUseIdealRrc(false);
        helper->SetEnableCho(true, NrNtnChoAlgorithm::COND_EVENT_D1);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrNtnChoAlgorithm> srcChoAlg = GetChoAlgorithm(gnb0);
        NS_TEST_ASSERT_MSG_NE(srcChoAlg,
                              nullptr,
                              "D1: NrNtnChoAlgorithm must be installed on Sat 0");

        const uint16_t dlPort = 9702;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.05));
        sinkApps.Stop(Seconds(1.20));

        Ptr<Socket> remoteTxSock =
            Socket::CreateSocket(res.remoteHost, TypeId::LookupByName("ns3::UdpSocketFactory"));
        remoteTxSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 0));
        cleanupGuard.sockets.push_back(remoteTxSock);
        const Address ueDest = InetSocketAddress(res.ueIpIfaces.GetAddress(0), dlPort);

        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverStart",
            MakeBoundCallback(+[](uint32_t* cnt, uint64_t, uint16_t, uint16_t, uint16_t) {
                ++(*cnt);
            },
                              &hoStartCount));
        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](uint32_t* cnt, uint16_t* cidOut, uint64_t, uint16_t cid, uint16_t) {
                    ++(*cnt);
                    *cidOut = cid;
                },
                &hoEndOkCount,
                &hoTargetCellId));
        gnb1->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](Ptr<Socket> sock, Address dest, uint64_t, uint16_t, uint16_t) {
                    SchedulePostChoDlBurst(sock, dest, MilliSeconds(80), 10, MilliSeconds(20));
                },
                remoteTxSock,
                ueDest));

        Simulator::Schedule(MilliSeconds(300), [&]() {
            targetUeCountAtPrep = static_cast<uint32_t>(gnb1->GetRrc()->GetUeMap().size());
            hoStartBeforeMove = hoStartCount;
        });

        // Move UE from Sat 0 nadir (0 deg) to Sat 1 nadir (3.0 deg -> ml1~334 km > 260 km,
        // ml2=0 km < 210 km), satisfying 3GPP TS 38.331 Sec. 5.5.4.18 D1-1 and D1-2.
        Simulator::Schedule(MilliSeconds(350), [ue0Mob]() {
            ue0Mob->SetGeographicPosition(Vector(0.0, 3.0, 0.0));
        });

        Simulator::Stop(Seconds(1.20));
        Simulator::Run();

        const uint64_t postHoDlRx = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        const NrNtnKpiSummary kpiSum = res.kpiCollector->GetSummary();

        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            targetUeCountAtPrep,
            1u,
            "D1: NrNtnHelper::InstallScenario() must pre-prepare neighbor Sat 1 over X2");
        NS_TEST_EXPECT_MSG_EQ(hoStartBeforeMove,
                              0u,
                              "D1: UE at Sat 0 nadir must not trigger CHO before moving");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "D1: Moving UE to Sat 1 nadir must autonomously trigger 1 CHO");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "D1: CondEventD1 CHO must complete cleanly onto target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(hoTargetCellId,
                              gnb1->GetCellId(),
                              "D1: HandoverEndOk target cell must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetCellId(),
                              gnb1->GetCellId(),
                              "D1: UE serving cell after CHO must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(srcChoAlg->GetTriggeredHandoverCount(),
                              1u,
                              "D1: Source NrNtnChoAlgorithm must record 1 completed CHO handover");
        NS_TEST_EXPECT_MSG_EQ(kpiSum.totalHandoverCompletions,
                              1u,
                              "D1: NrNtnKpiCollector must record 1 completed CHO handover");
        NS_TEST_EXPECT_MSG_GT(postHoDlRx,
                              1000u,
                              "D1: Post-CHO DL UDP burst must deliver > 1 kB via target Sat 1");
    }

    /**
     * @brief Sub-test 1C: SetEnableCho(true, HYBRID_A3_NTN) with HybridNtnEvent=CondEventD1 on
     *        2 satellites separated by 5.5 deg (~612 km ground arc, >3.3 dB slant-range RSRP
     *        advantage at target nadir vs 2.0 dB A3 hysteresis). Must auto-register cells,
     *        pre-prepare neighbor, and execute CHO once both A3 and D1 hold.
     */
    void VerifyHybridA3NtnAutoRegistrationAndExecution()
    {
        uint32_t targetUeCountAtPrep = 0;
        uint32_t hoStartBeforeMove = 0;
        uint32_t hoStartCount = 0;
        uint32_t hoEndOkCount = 0;
        uint16_t hoTargetCellId = 0;
        ChoCleanupGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);
        Config::SetDefault("ns3::NrNtnChoAlgorithm::HybridNtnEvent", StringValue("CondEventD1"));
        Config::SetDefault("ns3::ThreeGppChannelModel::LosRayOnly", BooleanValue(true));

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, 5.5, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetExtraLinkMarginDb(15.0);
        helper->SetUseIdealRrc(false);
        helper->SetEnableCho(true, NrNtnChoAlgorithm::HYBRID_A3_NTN);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrNtnChoAlgorithm> srcChoAlg = GetChoAlgorithm(gnb0);
        NS_TEST_ASSERT_MSG_NE(srcChoAlg,
                              nullptr,
                              "HybridA3Ntn: NrNtnChoAlgorithm must be installed on Sat 0");

        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverStart",
            MakeBoundCallback(+[](uint32_t* cnt, uint64_t, uint16_t, uint16_t, uint16_t) {
                ++(*cnt);
            },
                              &hoStartCount));
        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](uint32_t* cnt, uint16_t* cidOut, uint64_t, uint16_t cid, uint16_t) {
                    ++(*cnt);
                    *cidOut = cid;
                },
                &hoEndOkCount,
                &hoTargetCellId));

        Simulator::Schedule(MilliSeconds(300), [&]() {
            targetUeCountAtPrep = static_cast<uint32_t>(gnb1->GetRrc()->GetUeMap().size());
            hoStartBeforeMove = hoStartCount;
        });

        // Move UE to Sat 1 nadir (5.5 deg -> Sat 1 RSRP exceeds Sat 0 by >3.3 dB > 2.0 dB hys,
        // and D1 ml1~612 km > 260 km, ml2=0 km < 210 km).
        Simulator::Schedule(MilliSeconds(350), [ue0Mob]() {
            ue0Mob->SetGeographicPosition(Vector(0.0, 5.5, 0.0));
        });

        Simulator::Stop(Seconds(1.20));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            targetUeCountAtPrep,
            1u,
            "HybridA3Ntn: NrNtnHelper::InstallScenario() must pre-prepare Sat 1 over X2");
        NS_TEST_EXPECT_MSG_EQ(hoStartBeforeMove,
                              0u,
                              "HybridA3Ntn: UE at Sat 0 nadir must not trigger CHO prematurely");
        NS_TEST_EXPECT_MSG_EQ(hoStartCount,
                              1u,
                              "HybridA3Ntn: Satisfying A3 + D1 must autonomously trigger 1 CHO");
        NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                              1u,
                              "HybridA3Ntn: CHO must complete cleanly onto target Sat 1");
        NS_TEST_EXPECT_MSG_EQ(hoTargetCellId,
                              gnb1->GetCellId(),
                              "HybridA3Ntn: HandoverEndOk target cell must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetCellId(),
                              gnb1->GetCellId(),
                              "HybridA3Ntn: UE serving cell after CHO must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(srcChoAlg->GetTriggeredHandoverCount(),
                              1u,
                              "HybridA3Ntn: Source NrNtnChoAlgorithm must record 1 CHO handover");
    }

    /**
     * @brief Sub-test 1D: 3-satellite topology confirming NrNtnHelper registers serving and
     *        neighbor contexts on every satellite (not only Sat 0). UE 1 initially served by
     *        Sat 2 executes CHO to Sat 1 when moved under Sat 1, while UE 0 stays on Sat 0.
     */
    void VerifyMultiSatAllSatellitesRegistered()
    {
        uint32_t ue0HoCount = 0;
        uint32_t ue1HoCount = 0;
        ChoCleanupGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(3);
        const double satLons[3] = {0.0, 3.0, 6.0};
        for (uint32_t i = 0; i < 3; ++i)
        {
            Ptr<GeocentricEcefMobilityModel> m = CreateObject<GeocentricEcefMobilityModel>();
            m->SetGeographicPosition(Vector(0.0, satLons[i], 600000.0));
            satNodes.Get(i)->AggregateObject(m);
        }

        NodeContainer ueNodes;
        ueNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        Ptr<GeocentricEcefMobilityModel> ue1Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue1Mob->SetGeographicPosition(Vector(0.0, 6.0, 0.0));
        ueNodes.Get(1)->AggregateObject(ue1Mob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 3.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetExtraLinkMarginDb(15.0);
        helper->SetUseIdealRrc(false);
        helper->SetEnableCho(true, NrNtnChoAlgorithm::COND_EVENT_D1);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        Ptr<NrGnbNetDevice> gnb2 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(2));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        Ptr<NrUeNetDevice> ue1 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(1));
        Ptr<NrNtnChoAlgorithm> sat2ChoAlg = GetChoAlgorithm(gnb2);
        NS_TEST_ASSERT_MSG_NE(sat2ChoAlg,
                              nullptr,
                              "3-sat: NrNtnChoAlgorithm must be installed on Sat 2");

        ue0->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(+[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); },
                              &ue0HoCount));
        ue1->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(+[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); },
                              &ue1HoCount));

        // Move only UE 1 from Sat 2 nadir (6.0 deg) to Sat 1 nadir (3.0 deg).
        Simulator::Schedule(MilliSeconds(350), [ue1Mob]() {
            ue1Mob->SetGeographicPosition(Vector(0.0, 3.0, 0.0));
        });

        Simulator::Stop(Seconds(1.20));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(ue0HoCount, 0u, "3-sat: Stationary UE 0 must remain on Sat 0");
        NS_TEST_EXPECT_MSG_EQ(ue0->GetRrc()->GetCellId(),
                              gnb0->GetCellId(),
                              "3-sat: UE 0 serving cell must remain Sat 0");
        NS_TEST_EXPECT_MSG_EQ(ue1HoCount,
                              1u,
                              "3-sat: UE 1 served by Sat 2 must autonomously execute CHO to Sat 1");
        NS_TEST_EXPECT_MSG_EQ(ue1->GetRrc()->GetCellId(),
                              gnb1->GetCellId(),
                              "3-sat: UE 1 serving cell after CHO must be Sat 1");
        NS_TEST_EXPECT_MSG_EQ(sat2ChoAlg->GetTriggeredHandoverCount(),
                              1u,
                              "3-sat: Sat 2 NrNtnChoAlgorithm must record 1 completed CHO");
    }

    // --- Part 2: NrNtnHelper Doppler Model Binding to gNB and UE NrSpectrumPhy ---

    /**
     * @brief RAII guard destroying simulator state and resetting Config defaults on scope exit.
     */
    struct DopplerCleanupGuard
    {
        /**
         * @brief Destroy simulator state and restore Config defaults.
         */
        ~DopplerCleanupGuard()
        {
            Simulator::Destroy();
            Config::Reset();
        }
    };

    /**
     * @brief Time-windowed linear SINR accumulator for PDSCH / PUSCH RxPacketTrace callbacks.
     */
    struct WindowSinrStats
    {
        Time start{Seconds(0)};   ///< Inclusive window start
        Time end{Seconds(100)};   ///< Exclusive window end
        double sinrLinSum{0.0};   ///< Accumulated linear SINR samples
        uint32_t count{0};        ///< Sample count

        /**
         * @brief Record a decoded TB SINR sample if inside [start, end).
         *
         * @param now Current simulation time.
         * @param p Received packet trace parameters.
         */
        void Record(Time now, const RxPacketTraceParams& p)
        {
            if (now >= start && now < end && p.m_sinr > 0.0)
            {
                sinrLinSum += p.m_sinr;
                ++count;
            }
        }

        /**
         * @return Mean linear SINR across recorded samples.
         */
        double MeanLinear() const
        {
            return (count > 0) ? (sinrLinSum / static_cast<double>(count)) : 0.0;
        }

        /**
         * @return Mean linear SINR expressed in dB.
         */
        double MeanDb() const
        {
            const double lin = MeanLinear();
            return (lin > 0.0) ? (10.0 * std::log10(lin)) : -999.0;
        }
    };

    /**
     * @brief Result bundle from a single live Doppler PHY + KPI run.
     */
    struct DopplerRunResult
    {
        WindowSinrStats dlStats;    ///< Steady-state DL PDSCH SINR stats
        WindowSinrStats ulStats;    ///< Steady-state UL PUSCH SINR stats
        double meanKpiRawHz{0.0};   ///< Mean KPI |rawDopplerHz|
        double meanKpiResidHz{0.0}; ///< Mean KPI |residualCfoHz|
        uint32_t kpiSamples{0};     ///< Number of KPI samples collected
    };

    /**
     * @brief Sub-test 2A: Verify every gNB and UE NrSpectrumPhy (DL and UL BWPs) receives a
     *        non-null NrNtnDopplerModel, with DL BWPs sharing res.dopplerModel across multi-sat
     *        and multi-UE Handheld and VSAT presets.
     */
    void VerifyDopplerModelBoundToAllSpectrumPhys()
    {
        const NrNtnTerminalPresetId presets[2] = {NrNtnTerminalPresetId::HANDHELD_SBAND_FDD,
                                                  NrNtnTerminalPresetId::VSAT_KABAND_LEO};

        for (NrNtnTerminalPresetId presetId : presets)
        {
            DopplerCleanupGuard cleanupGuard;
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(2);
            NodeContainer ueNodes;
            ueNodes.Create(2);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            helper->SetTerminalPreset(presetId);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            NS_TEST_ASSERT_MSG_NE(res.dopplerModel,
                                  nullptr,
                                  "NrNtnScenarioResult::dopplerModel must be created");

            const double dlFreq = res.terminalPreset.dlCarrierFreqHz;
            const double ulFreq = res.terminalPreset.ulCarrierFreqHz;

            for (uint32_t g = 0; g < res.gnbDevs.GetN(); ++g)
            {
                Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(g));
                NS_TEST_ASSERT_MSG_NE(gnb, nullptr, "gNB device must exist");
                for (uint32_t cc = 0; cc < gnb->GetCcMapSize(); ++cc)
                {
                    Ptr<NrSpectrumPhy> spec = gnb->GetPhy(cc)->GetSpectrumPhy();
                    NS_TEST_ASSERT_MSG_NE(spec, nullptr, "gNB NrSpectrumPhy must exist");
                    Ptr<NrNtnDopplerModel> bound = spec->GetNtnDopplerModel();
                    NS_TEST_EXPECT_MSG_NE(
                        bound,
                        nullptr,
                        "gNB " << g << " CC " << cc
                               << " NrSpectrumPhy must have SetNtnDopplerModel() bound");
                    if (cc == 0)
                    {
                        NS_TEST_EXPECT_MSG_EQ(
                            bound,
                            res.dopplerModel,
                            "gNB " << g
                                   << " DL NrSpectrumPhy must share res.dopplerModel with "
                                      "kpiCollector");
                    }
                    else if (bound)
                    {
                        const double f = bound->GetCarrierFrequencyHz();
                        const bool validUlFreq =
                            (std::abs(f - ulFreq) < 1.0) || (std::abs(f - dlFreq) < 1.0);
                        NS_TEST_EXPECT_MSG_EQ(
                            validUlFreq,
                            true,
                            "gNB " << g << " UL NrSpectrumPhy Doppler carrier frequency must "
                                           "match UL or DL carrier");
                    }
                }
            }

            for (uint32_t u = 0; u < res.ueDevs.GetN(); ++u)
            {
                Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(u));
                NS_TEST_ASSERT_MSG_NE(ue, nullptr, "UE device must exist");
                for (uint32_t cc = 0; cc < ue->GetCcMapSize(); ++cc)
                {
                    Ptr<NrSpectrumPhy> spec = ue->GetPhy(cc)->GetSpectrumPhy();
                    NS_TEST_ASSERT_MSG_NE(spec, nullptr, "UE NrSpectrumPhy must exist");
                    Ptr<NrNtnDopplerModel> bound = spec->GetNtnDopplerModel();
                    NS_TEST_EXPECT_MSG_NE(
                        bound,
                        nullptr,
                        "UE " << u << " CC " << cc
                              << " NrSpectrumPhy must have SetNtnDopplerModel() bound");
                    if (cc == 0)
                    {
                        NS_TEST_EXPECT_MSG_EQ(
                            bound,
                            res.dopplerModel,
                            "UE " << u
                                  << " DL NrSpectrumPhy must share res.dopplerModel with "
                                     "kpiCollector");
                    }
                    else if (bound)
                    {
                        const double f = bound->GetCarrierFrequencyHz();
                        const bool validUlFreq =
                            (std::abs(f - ulFreq) < 1.0) || (std::abs(f - dlFreq) < 1.0);
                        NS_TEST_EXPECT_MSG_EQ(
                            validUlFreq,
                            true,
                            "UE " << u << " UL NrSpectrumPhy Doppler carrier frequency must "
                                          "match UL or DL carrier");
                    }
                }
            }
        }
    }

    /**
     * @brief Execute a deterministic live LEO-600 Handheld bidirectional run with configurable
     *        Doppler attributes and static or orbiting satellite geometry.
     *
     * @param mode Doppler PreCompensationMode configured via Config::SetDefault.
     * @param fixedCfoHz FixedResidualCfoHz override [Hz] configured via Config::SetDefault.
     * @param orbitingOffNadir If true, use receding SGP4 LEO orbit (~3.3 kHz raw Doppler);
     *                         if false, use static nadir satellite (0 Hz raw Doppler).
     * @return Collected DL/UL PHY SINR and KPI Doppler statistics.
     */
    DopplerRunResult RunLiveDopplerScenario(NrNtnDopplerModel::PreCompensationMode mode,
                                            double fixedCfoHz,
                                            bool orbitingOffNadir)
    {
        DopplerRunResult out;
        out.dlStats.start = MilliSeconds(250);
        out.dlStats.end = MilliSeconds(750);
        out.ulStats.start = MilliSeconds(250);
        out.ulStats.end = MilliSeconds(750);
        DopplerCleanupGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);
        Config::SetDefault("ns3::NrNtnDopplerModel::PreCompensationMode", EnumValue(mode));
        Config::SetDefault("ns3::NrNtnDopplerModel::FixedResidualCfoHz", DoubleValue(fixedCfoHz));

        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);
        NodeContainer gwNodes;
        gwNodes.Create(1);

        if (orbitingOffNadir)
        {
            Ptr<AerospaceSgp4MobilityModel> refSat = CreateObject<AerospaceSgp4MobilityModel>();
            refSat->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
            const Vector refGeo = refSat->GetGeographicPosition();

            // Place satellite 0.35 deg ahead in mean anomaly (receding, ~500 m/s radial speed,
            // ~3.3 kHz raw Doppler at 2.0 GHz -> strong ICI under PreCompensationMode::NONE).
            Ptr<AerospaceSgp4MobilityModel> satMob = CreateObject<AerospaceSgp4MobilityModel>();
            satMob->SetCircularOrbit(600.0, 53.0, 0.0, 0.35);
            satNodes.Get(0)->AggregateObject(satMob);

            Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
            ueMob->SetGeographicPosition(Vector(refGeo.x, refGeo.y, 0.0));
            ueNodes.Get(0)->AggregateObject(ueMob);

            Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
            gwMob->SetGeographicPosition(Vector(refGeo.x, refGeo.y, 0.0));
            gwNodes.Get(0)->AggregateObject(gwMob);
        }
        else
        {
            Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
            satMob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
            satNodes.Get(0)->AggregateObject(satMob);

            Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
            ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            ueNodes.Get(0)->AggregateObject(ueMob);

            Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
            gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            gwNodes.Get(0)->AggregateObject(gwMob);
        }

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetExtraLinkMarginDb(26.0);
        helper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));

        ue0->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](WindowSinrStats* st, RxPacketTraceParams p) { st->Record(Simulator::Now(), p); },
                &out.dlStats));
        gnb0->GetPhy(1)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceGnb",
            MakeBoundCallback(
                +[](WindowSinrStats* st, RxPacketTraceParams p) { st->Record(Simulator::Now(), p); },
                &out.ulStats));

        const uint16_t dlPort = 9710;
        const uint16_t ulPort = 9711;
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSink.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSink.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(0.80));
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(Seconds(0.80));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(300));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        dlClient.SetAttribute("PacketSize", UintegerValue(250));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.20));
        dlClientApps.Stop(Seconds(0.75));

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(300));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        ulClient.SetAttribute("PacketSize", UintegerValue(250));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.20));
        ulClientApps.Stop(Seconds(0.75));

        res.kpiCollector->Start(MilliSeconds(100), Seconds(0.50));

        Simulator::Stop(Seconds(0.80));
        Simulator::Run();

        const auto& samples = res.kpiCollector->GetSamples();
        out.kpiSamples = static_cast<uint32_t>(samples.size());
        if (!samples.empty())
        {
            double rawAcc = 0.0;
            double residAcc = 0.0;
            for (const auto& s : samples)
            {
                rawAcc += std::abs(s.rawDopplerHz);
                residAcc += std::abs(s.residualCfoHz);
            }
            out.meanKpiRawHz = rawAcc / static_cast<double>(samples.size());
            out.meanKpiResidHz = residAcc / static_cast<double>(samples.size());
        }
        return out;
    }

    /**
     * @brief Sub-test 2B: Verify FixedResidualCfoHz=2500 Hz (15 kHz SCS -> ~10.15 dB ICI ceiling)
     *        degrades both live DL PDSCH and UL PUSCH SINR matching analytical OFDM ICI and
     *        res.kpiCollector residualCfoHz.
     */
    void VerifyFixedResidualCfoDegradesDlAndUlSinr()
    {
        const DopplerRunResult ideal =
            RunLiveDopplerScenario(NrNtnDopplerModel::IDEAL, 0.0, false);
        const DopplerRunResult cfo2500 =
            RunLiveDopplerScenario(NrNtnDopplerModel::EPHEMERIS_GNSS, 2500.0, false);

        NS_TEST_ASSERT_MSG_GT(ideal.dlStats.count,
                              10u,
                              "IDEAL baseline must record >10 DL PDSCH samples");
        NS_TEST_ASSERT_MSG_GT(ideal.ulStats.count,
                              10u,
                              "IDEAL baseline must record >10 UL PUSCH samples");
        NS_TEST_ASSERT_MSG_GT(cfo2500.dlStats.count,
                              10u,
                              "FixedResidualCfoHz=2500 run must record >10 DL PDSCH samples");
        NS_TEST_ASSERT_MSG_GT(cfo2500.ulStats.count,
                              10u,
                              "FixedResidualCfoHz=2500 run must record >10 UL PUSCH samples");

        NS_TEST_ASSERT_MSG_GT(ideal.dlStats.MeanDb(),
                              18.0,
                              "IDEAL baseline DL SINR must exceed +18 dB (got="
                                  << ideal.dlStats.MeanDb() << " dB)");
        NS_TEST_ASSERT_MSG_GT(ideal.ulStats.MeanDb(),
                              15.0,
                              "IDEAL baseline UL SINR must exceed +15 dB (got="
                                  << ideal.ulStats.MeanDb() << " dB)");

        NS_TEST_EXPECT_MSG_EQ_TOL(ideal.meanKpiResidHz,
                                  0.0,
                                  1e-6,
                                  "IDEAL KPI residualCfoHz must be 0 Hz");
        NS_TEST_EXPECT_MSG_EQ_TOL(cfo2500.meanKpiResidHz,
                                  2500.0,
                                  1e-3,
                                  "FixedResidualCfoHz=2500 KPI residualCfoHz must be 2500 Hz");

        const double expectedDlDb = 10.0 * std::log10(NrNtnDopplerModel::ApplyIciToLinearSinr(
                                               ideal.dlStats.MeanLinear(),
                                               2500.0,
                                               15000.0));
        const double expectedUlDb = 10.0 * std::log10(NrNtnDopplerModel::ApplyIciToLinearSinr(
                                               ideal.ulStats.MeanLinear(),
                                               2500.0,
                                               15000.0));

        NS_TEST_EXPECT_MSG_GT(ideal.dlStats.MeanDb() - cfo2500.dlStats.MeanDb(),
                              6.0,
                              "FixedResidualCfoHz=2500 Hz must degrade live DL PDSCH SINR by "
                              "> 6 dB vs IDEAL (ideal="
                                  << ideal.dlStats.MeanDb() << " dB, cfo2500="
                                  << cfo2500.dlStats.MeanDb() << " dB)");
        NS_TEST_EXPECT_MSG_EQ_TOL(cfo2500.dlStats.MeanDb(),
                                  expectedDlDb,
                                  1.5,
                                  "Live DL PDSCH SINR under FixedResidualCfoHz=2500 Hz must match "
                                  "3GPP OFDM ICI analytical formula");
        NS_TEST_EXPECT_MSG_GT(ideal.ulStats.MeanDb() - cfo2500.ulStats.MeanDb(),
                              4.0,
                              "FixedResidualCfoHz=2500 Hz must degrade live UL PUSCH SINR by "
                              "> 4 dB vs IDEAL (ideal="
                                  << ideal.ulStats.MeanDb() << " dB, cfo2500="
                                  << cfo2500.ulStats.MeanDb() << " dB)");
        NS_TEST_EXPECT_MSG_EQ_TOL(cfo2500.ulStats.MeanDb(),
                                  expectedUlDb,
                                  1.5,
                                  "Live UL PUSCH SINR under FixedResidualCfoHz=2500 Hz must match "
                                  "3GPP OFDM ICI analytical formula");
    }

    /**
     * @brief Sub-test 2C: Mutating res.dopplerModel mid-run must simultaneously update both
     *        live DL NrSpectrumPhy SINR and res.kpiCollector residualCfoHz (zero PHY/KPI split).
     */
    void VerifyRuntimeDopplerModelMutationUpdatesPhyAndKpiInLockstep()
    {
        WindowSinrStats preStats{MilliSeconds(200), MilliSeconds(420)};
        WindowSinrStats postStats{MilliSeconds(480), MilliSeconds(780)};
        DopplerCleanupGuard cleanupGuard;

        Config::Reset();
        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);
        Config::SetDefault("ns3::NrNtnDopplerModel::PreCompensationMode",
                           EnumValue(NrNtnDopplerModel::IDEAL));
        Config::SetDefault("ns3::NrNtnDopplerModel::FixedResidualCfoHz", DoubleValue(0.0));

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

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
        gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gwMob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetExtraLinkMarginDb(26.0);
        helper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));

        ue0->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](WindowSinrStats* pre, WindowSinrStats* post, RxPacketTraceParams p) {
                    const Time now = Simulator::Now();
                    pre->Record(now, p);
                    post->Record(now, p);
                },
                &preStats,
                &postStats));

        const uint16_t dlPort = 9712;
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        auto dlSinkApps = dlSink.Install(ueNodes.Get(0));
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(0.80));

        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(350));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        dlClient.SetAttribute("PacketSize", UintegerValue(250));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(Seconds(0.18));
        dlClientApps.Stop(Seconds(0.78));

        res.kpiCollector->Start(MilliSeconds(100), Seconds(0.60));

        Simulator::Schedule(MilliSeconds(450), [doppler = res.dopplerModel]() {
            doppler->SetAttribute("FixedResidualCfoHz", DoubleValue(2500.0));
        });

        Simulator::Stop(Seconds(0.80));
        Simulator::Run();

        double preKpiResid = -1.0;
        double postKpiResid = -1.0;
        for (const auto& s : res.kpiCollector->GetSamples())
        {
            if (s.timeSec >= 0.15 && s.timeSec <= 0.42)
            {
                preKpiResid = s.residualCfoHz;
            }
            else if (s.timeSec >= 0.48)
            {
                postKpiResid = s.residualCfoHz;
            }
        }

        NS_TEST_ASSERT_MSG_GT(preStats.count, 10u, "Pre-mutation window must record DL TBs");
        NS_TEST_ASSERT_MSG_GT(postStats.count, 10u, "Post-mutation window must record DL TBs");
        NS_TEST_EXPECT_MSG_EQ_TOL(preKpiResid, 0.0, 1e-6, "Pre-mutation KPI CFO must be 0 Hz");
        NS_TEST_EXPECT_MSG_EQ_TOL(postKpiResid,
                                  2500.0,
                                  1e-3,
                                  "Post-mutation KPI CFO must be 2500 Hz");
        NS_TEST_EXPECT_MSG_GT(preStats.MeanDb(),
                              18.0,
                              "Pre-mutation DL SINR must exceed +18 dB (got=" << preStats.MeanDb()
                                                                              << " dB)");
        NS_TEST_EXPECT_MSG_GT(preStats.MeanDb() - postStats.MeanDb(),
                              6.0,
                              "Mutating res.dopplerModel FixedResidualCfoHz mid-run must degrade "
                              "live DL PHY SINR by > 6 dB in lockstep with kpiCollector (pre="
                                  << preStats.MeanDb() << " dB, post=" << postStats.MeanDb()
                                  << " dB)");
    }

    /**
     * @brief Sub-test 2D: PreCompensationMode::NONE vs IDEAL on an orbiting SGP4 LEO satellite
     *        with non-zero radial Doppler (~3.3 kHz) must degrade both DL PDSCH and UL PUSCH SINR.
     */
    void VerifyPreCompensationModeNoneVsIdealOnOrbitingLeo()
    {
        const DopplerRunResult ideal =
            RunLiveDopplerScenario(NrNtnDopplerModel::IDEAL, 0.0, true);
        const DopplerRunResult none =
            RunLiveDopplerScenario(NrNtnDopplerModel::NONE, 0.0, true);

        NS_TEST_ASSERT_MSG_GT(ideal.dlStats.count, 10u, "Orbiting IDEAL must record DL TBs");
        NS_TEST_ASSERT_MSG_GT(ideal.ulStats.count, 10u, "Orbiting IDEAL must record UL TBs");
        NS_TEST_ASSERT_MSG_GT(none.dlStats.count, 10u, "Orbiting NONE must record DL TBs");
        NS_TEST_ASSERT_MSG_GT(none.ulStats.count, 10u, "Orbiting NONE must record UL TBs");

        NS_TEST_ASSERT_MSG_GT(none.meanKpiRawHz,
                              2000.0,
                              "Orbiting SGP4 LEO setup must exhibit > 2 kHz raw radial Doppler "
                              "(got="
                                  << none.meanKpiRawHz << " Hz)");
        NS_TEST_EXPECT_MSG_EQ_TOL(ideal.meanKpiResidHz,
                                  0.0,
                                  1e-6,
                                  "Orbiting IDEAL KPI residualCfoHz must be 0 Hz");
        NS_TEST_EXPECT_MSG_GT(none.meanKpiResidHz,
                              2000.0,
                              "Orbiting NONE KPI residualCfoHz must exceed 2 kHz");

        NS_TEST_EXPECT_MSG_GT(ideal.dlStats.MeanDb() - none.dlStats.MeanDb(),
                              6.0,
                              "PreCompensationMode::NONE on orbiting LEO must degrade live DL "
                              "PDSCH SINR by > 6 dB vs IDEAL (ideal="
                                  << ideal.dlStats.MeanDb() << " dB, none=" << none.dlStats.MeanDb()
                                  << " dB)");
        NS_TEST_EXPECT_MSG_GT(ideal.ulStats.MeanDb() - none.ulStats.MeanDb(),
                              4.0,
                              "PreCompensationMode::NONE on orbiting LEO must degrade live UL "
                              "PUSCH SINR by > 4 dB vs IDEAL (ideal="
                                  << ideal.ulStats.MeanDb() << " dB, none=" << none.ulStats.MeanDb()
                                  << " dB)");
    }

    // --- Part 3: NrNtnHelper RLC/PDCP Global Config Default Isolation ---

    /**
     * @brief RAII guard restoring global Config defaults when the enclosing test method exits.
     */
    struct SweepConfigResetGuard
    {
        /**
         * @brief Destroy any lingering simulator state and reset Config defaults.
         */
        ~SweepConfigResetGuard()
        {
            Simulator::Destroy();
            Config::Reset();
        }
    };

    /**
     * @brief RAII guard destroying only per-scenario simulator state (preserving Config defaults
     *        intentionally between sweep steps).
     */
    struct PerRunSimGuard
    {
        /**
         * @brief Destroy simulator state without resetting Config defaults.
         */
        ~PerRunSimGuard()
        {
            Simulator::Destroy();
        }
    };

    /**
     * @brief Snapshot of RRC and live DRB RLC/PDCP configuration observed at the end of a run.
     */
    struct DrbConfigSnapshot
    {
        NrGnbRrc::NrQosFlowToRlcMapping_t gnbMapping{NrGnbRrc::RLC_SM_ALWAYS}; ///< gNB RLC mapping
        bool ueUseNtnRlcAm{false};                                             ///< UE UseNtnRlcAm
        bool gnbDrbFound{false};          ///< True if active gNB DRB was inspected
        bool ueDrbFound{false};           ///< True if active UE DRB was inspected
        TypeId gnbRlcTypeId;              ///< Concrete gNB DRB RLC TypeId
        TypeId ueRlcTypeId;               ///< Concrete UE DRB RLC TypeId
        bool gnbRlcIsNtnAm{false};        ///< True if gNB DRB RLC is NrNtnRlcAm
        bool ueRlcIsNtnAm{false};         ///< True if UE DRB RLC is NrNtnRlcAm
        uint32_t gnbNtnRlcSnBits{0};       ///< gNB NrNtnRlcAm SnFieldLength (if NrNtnRlcAm)
        uint32_t ueNtnRlcSnBits{0};        ///< UE NrNtnRlcAm SnFieldLength (if NrNtnRlcAm)
        uint32_t gnbPdcpSnBits{0};         ///< gNB DRB NrPdcp SnFieldLength
        uint32_t uePdcpSnBits{0};          ///< UE DRB NrPdcp SnFieldLength
        bool gnbPdcpReordering{false};    ///< gNB DRB NrPdcp EnableReordering
        bool uePdcpReordering{false};     ///< UE DRB NrPdcp EnableReordering
        Time gnbPdcpReorderTimer{Time(0)}; ///< gNB DRB NrPdcp ReorderingTimer
        Time uePdcpReorderTimer{Time(0)};  ///< UE DRB NrPdcp ReorderingTimer
        uint64_t dlRxBytes{0};            ///< Delivered DL UDP bytes
        uint64_t ulRxBytes{0};            ///< Delivered UL UDP bytes
    };

    /**
     * @brief Run a single live NrNtnHelper scenario (without calling Config::Reset()) and capture
     *        gNB/UE RRC attributes, live DRB RLC/PDCP instances, and bidirectional UDP delivery.
     *
     * @param orbitId Orbit preset ID.
     * @param terminalId Terminal preset ID.
     * @param payloadType Payload architecture.
     * @param altitudeM Static satellite altitude [m].
     * @param overrideUseNtnRlcAm Optional explicit SetUseNtnRlcAm() override.
     * @param stopTime Simulation duration.
     * @param portBase Base UDP port for DL/UL traffic.
     * @return Captured RRC, DRB RLC/PDCP, and UDP delivery snapshot.
     */
    DrbConfigSnapshot RunSingleSweepStep(NrNtnOrbitPresetId orbitId,
                                         NrNtnTerminalPresetId terminalId,
                                         NrNtnPayloadType payloadType,
                                         double altitudeM,
                                         std::optional<bool> overrideUseNtnRlcAm,
                                         Time stopTime,
                                         uint16_t portBase)
    {
        DrbConfigSnapshot snap;
        PerRunSimGuard simGuard;

        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, altitudeM));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
        gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gwMob);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(orbitId);
        helper->SetTerminalPreset(terminalId);
        helper->SetPayloadType(payloadType);
        helper->SetExtraLinkMarginDb(12.0);
        helper->SetUseIdealRrc(false);
        if (overrideUseNtnRlcAm.has_value())
        {
            helper->SetUseNtnRlcAm(*overrideUseNtnRlcAm);
        }

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));

        EnumValue<NrGnbRrc::NrQosFlowToRlcMapping_t> mapVal;
        gnb0->GetRrc()->GetAttribute("QosFlowToRlcMapping", mapVal);
        snap.gnbMapping = mapVal.Get();

        BooleanValue ueNtnVal;
        ue0->GetRrc()->GetAttribute("UseNtnRlcAm", ueNtnVal);
        snap.ueUseNtnRlcAm = ueNtnVal.Get();

        // Avoid aborting the test-runner process inside Buffer::Iterator::Next (NS_ASSERT) when
        // gNB 10-bit NrRlcAm and UE 18-bit NrNtnRlcAm disagree on RLC header length; the caller
        // records this mismatch cleanly via NS_TEST_EXPECT assertions.
        const bool rlcAmHeaderMismatch =
            (snap.gnbMapping == NrGnbRrc::RLC_AM_ALWAYS && snap.ueUseNtnRlcAm) ||
            (snap.gnbMapping == NrGnbRrc::RLC_NTN_AM_ALWAYS && !snap.ueUseNtnRlcAm);
        if (rlcAmHeaderMismatch)
        {
            return snap;
        }

        const uint16_t dlPort = portBase;
        const uint16_t ulPort = static_cast<uint16_t>(portBase + 1);
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSink.Install(ueNodes.Get(0));
        auto ulSinkApps = ulSink.Install(res.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(stopTime);
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(stopTime);

        const Time txStart = (stopTime > Seconds(1.0)) ? Seconds(0.55) : Seconds(0.22);
        const Time txStop = stopTime - MilliSeconds(100);
        UdpClientHelper dlClient(res.ueIpIfaces.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(80));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        dlClient.SetAttribute("PacketSize", UintegerValue(250));
        auto dlClientApps = dlClient.Install(res.remoteHost);
        dlClientApps.Start(txStart);
        dlClientApps.Stop(txStop);

        UdpClientHelper ulClient(res.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(80));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        ulClient.SetAttribute("PacketSize", UintegerValue(250));
        auto ulClientApps = ulClient.Install(ueNodes.Get(0));
        ulClientApps.Start(txStart);
        ulClientApps.Stop(txStop);

        Simulator::Stop(stopTime);
        Simulator::Run();

        snap.dlRxBytes = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        snap.ulRxBytes = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();

        const uint16_t rnti = ue0->GetRrc()->GetRnti();
        if (rnti > 0 && gnb0->GetRrc()->HasUeManager(rnti))
        {
            Ptr<NrUeManager> ueMgr = gnb0->GetRrc()->GetUeManager(rnti);
            ObjectMapValue gnbDrbs;
            ueMgr->GetAttribute("DataRadioBearerMap", gnbDrbs);
            if (gnbDrbs.GetN() > 0)
            {
                Ptr<NrDataRadioBearerInfo> drb =
                    DynamicCast<NrDataRadioBearerInfo>(gnbDrbs.Begin()->second);
                if (drb && drb->m_rlc && drb->m_pdcp)
                {
                    snap.gnbDrbFound = true;
                    snap.gnbRlcTypeId = drb->m_rlc->GetInstanceTypeId();
                    if (Ptr<NrNtnRlcAm> ntnAm = DynamicCast<NrNtnRlcAm>(drb->m_rlc))
                    {
                        snap.gnbRlcIsNtnAm = true;
                        UintegerValue snVal;
                        ntnAm->GetAttribute("SnFieldLength", snVal);
                        snap.gnbNtnRlcSnBits = static_cast<uint32_t>(snVal.Get());
                    }
                    snap.gnbPdcpSnBits = drb->m_pdcp->GetSnFieldLength();
                    BooleanValue reordVal;
                    TimeValue timerVal;
                    drb->m_pdcp->GetAttribute("EnableReordering", reordVal);
                    drb->m_pdcp->GetAttribute("ReorderingTimer", timerVal);
                    snap.gnbPdcpReordering = reordVal.Get();
                    snap.gnbPdcpReorderTimer = timerVal.Get();
                }
            }
        }

        ObjectMapValue ueDrbs;
        ue0->GetRrc()->GetAttribute("DataRadioBearerMap", ueDrbs);
        if (ueDrbs.GetN() > 0)
        {
            Ptr<NrDataRadioBearerInfo> drb =
                DynamicCast<NrDataRadioBearerInfo>(ueDrbs.Begin()->second);
            if (drb && drb->m_rlc && drb->m_pdcp)
            {
                snap.ueDrbFound = true;
                snap.ueRlcTypeId = drb->m_rlc->GetInstanceTypeId();
                if (Ptr<NrNtnRlcAm> ntnAm = DynamicCast<NrNtnRlcAm>(drb->m_rlc))
                {
                    snap.ueRlcIsNtnAm = true;
                    UintegerValue snVal;
                    ntnAm->GetAttribute("SnFieldLength", snVal);
                    snap.ueNtnRlcSnBits = static_cast<uint32_t>(snVal.Get());
                }
                snap.uePdcpSnBits = drb->m_pdcp->GetSnFieldLength();
                BooleanValue reordVal;
                TimeValue timerVal;
                drb->m_pdcp->GetAttribute("EnableReordering", reordVal);
                drb->m_pdcp->GetAttribute("ReorderingTimer", timerVal);
                snap.uePdcpReordering = reordVal.Get();
                snap.uePdcpReorderTimer = timerVal.Get();
            }
        }

        return snap;
    }

    /**
     * @brief Sub-test 3A: Run MEO-10000 Transparent VSAT (18-bit RLC AM + 18-bit PDCP +
     *        ReorderingTimer > 150 ms), then run LEO-600 Handheld (12-bit PDCP, non-NTN RLC)
     *        without calling Config::Reset() in between.
     */
    void VerifyMultiScenarioSweepResets18BitRlcAndPdcp()
    {
        SweepConfigResetGuard resetGuard;
        Config::Reset();

        // Step 1: 18-bit NTN RLC AM + 18-bit PDCP + extended t-Reordering (~186 ms)
        const DrbConfigSnapshot vsat = RunSingleSweepStep(NrNtnOrbitPresetId::MEO_10000,
                                                          NrNtnTerminalPresetId::VSAT_KABAND_MEO,
                                                          NrNtnPayloadType::TRANSPARENT,
                                                          10000000.0,
                                                          std::nullopt,
                                                          Seconds(1.50),
                                                          9720);
        NS_TEST_ASSERT_MSG_EQ(vsat.gnbDrbFound && vsat.ueDrbFound,
                              true,
                              "Sweep step 1 (MEO VSAT): live gNB and UE DRBs must exist");
        NS_TEST_EXPECT_MSG_EQ(vsat.gnbMapping,
                              NrGnbRrc::RLC_NTN_AM_ALWAYS,
                              "Sweep step 1: MEO VSAT must enable RLC_NTN_AM_ALWAYS");
        NS_TEST_EXPECT_MSG_EQ(vsat.ueUseNtnRlcAm,
                              true,
                              "Sweep step 1: MEO VSAT must enable NrUeRrc::UseNtnRlcAm");
        NS_TEST_EXPECT_MSG_EQ(vsat.gnbRlcIsNtnAm && vsat.ueRlcIsNtnAm,
                              true,
                              "Sweep step 1: both gNB and UE DRBs must use NrNtnRlcAm");
        NS_TEST_EXPECT_MSG_EQ(vsat.gnbNtnRlcSnBits,
                              18u,
                              "Sweep step 1: gNB NrNtnRlcAm must use 18-bit SN");
        NS_TEST_EXPECT_MSG_EQ(vsat.ueNtnRlcSnBits,
                              18u,
                              "Sweep step 1: UE NrNtnRlcAm must use 18-bit SN");
        NS_TEST_EXPECT_MSG_EQ(vsat.gnbPdcpSnBits,
                              18u,
                              "Sweep step 1: gNB NrPdcp must use 18-bit SN");
        NS_TEST_EXPECT_MSG_EQ(vsat.uePdcpSnBits,
                              18u,
                              "Sweep step 1: UE NrPdcp must use 18-bit SN");
        NS_TEST_EXPECT_MSG_EQ(vsat.gnbPdcpReordering && vsat.uePdcpReordering,
                              true,
                              "Sweep step 1: MEO VSAT must enable PDCP reordering");
        NS_TEST_EXPECT_MSG_GT(vsat.gnbPdcpReorderTimer,
                              MilliSeconds(150),
                              "Sweep step 1: MEO Transparent PDCP ReorderingTimer must exceed "
                              "150 ms (got="
                                  << vsat.gnbPdcpReorderTimer.As(Time::MS) << ")");
        NS_TEST_EXPECT_MSG_GT(vsat.dlRxBytes, 1000u, "Sweep step 1 must deliver DL UDP bytes");
        NS_TEST_EXPECT_MSG_GT(vsat.ulRxBytes, 1000u, "Sweep step 1 must deliver UL UDP bytes");

        // Step 2: Intentionally NO Config::Reset()! Run LEO Handheld (use18BitNtnRlcAm=false,
        // use18BitPdcp=false). Must reset leaked 18-bit RLC and PDCP defaults.
        const DrbConfigSnapshot handheld =
            RunSingleSweepStep(NrNtnOrbitPresetId::LEO_600,
                               NrNtnTerminalPresetId::HANDHELD_SBAND_FDD,
                               NrNtnPayloadType::REGENERATIVE_FULL_GNB,
                               600000.0,
                               std::nullopt,
                               Seconds(0.85),
                               9722);
        NS_TEST_ASSERT_MSG_EQ(handheld.gnbDrbFound && handheld.ueDrbFound,
                              true,
                              "Sweep step 2 (LEO Handheld): live gNB and UE DRBs must exist");
        NS_TEST_EXPECT_MSG_NE(handheld.gnbMapping,
                              NrGnbRrc::RLC_NTN_AM_ALWAYS,
                              "Sweep step 2: LEO Handheld must not inherit leaked "
                              "RLC_NTN_AM_ALWAYS from prior VSAT scenario");
        NS_TEST_EXPECT_MSG_EQ(handheld.ueUseNtnRlcAm,
                              false,
                              "Sweep step 2: LEO Handheld must reset NrUeRrc::UseNtnRlcAm=false");
        NS_TEST_EXPECT_MSG_EQ(handheld.gnbRlcIsNtnAm,
                              false,
                              "Sweep step 2: LEO Handheld gNB DRB must not leak NrNtnRlcAm");
        NS_TEST_EXPECT_MSG_EQ(handheld.ueRlcIsNtnAm,
                              false,
                              "Sweep step 2: LEO Handheld UE DRB must not leak NrNtnRlcAm");
        NS_TEST_EXPECT_MSG_EQ(handheld.gnbRlcTypeId,
                              handheld.ueRlcTypeId,
                              "Sweep step 2: gNB and UE DRB RLC types must match");
        NS_TEST_EXPECT_MSG_EQ(handheld.gnbPdcpSnBits,
                              12u,
                              "Sweep step 2: LEO Handheld gNB NrPdcp must reset SnFieldLength=12");
        NS_TEST_EXPECT_MSG_EQ(handheld.uePdcpSnBits,
                              12u,
                              "Sweep step 2: LEO Handheld UE NrPdcp must reset SnFieldLength=12");
        NS_TEST_EXPECT_MSG_EQ(handheld.gnbPdcpReordering,
                              false,
                              "Sweep step 2: LEO Handheld gNB NrPdcp must reset "
                              "EnableReordering=false");
        NS_TEST_EXPECT_MSG_EQ(handheld.uePdcpReordering,
                              false,
                              "Sweep step 2: LEO Handheld UE NrPdcp must reset "
                              "EnableReordering=false");
        NS_TEST_EXPECT_MSG_EQ(handheld.gnbPdcpReorderTimer,
                              MilliSeconds(100),
                              "Sweep step 2: LEO Handheld gNB NrPdcp ReorderingTimer must reset "
                              "to default 100 ms (not leaked MEO timer)");
        NS_TEST_EXPECT_MSG_EQ(handheld.uePdcpReorderTimer,
                              MilliSeconds(100),
                              "Sweep step 2: LEO Handheld UE NrPdcp ReorderingTimer must reset "
                              "to default 100 ms (not leaked MEO timer)");
        NS_TEST_EXPECT_MSG_GT(handheld.dlRxBytes, 1000u, "Sweep step 2 must deliver DL UDP bytes");
        NS_TEST_EXPECT_MSG_GT(handheld.ulRxBytes, 1000u, "Sweep step 2 must deliver UL UDP bytes");
    }

    /**
     * @brief Sub-test 3B: Explicit SetUseNtnRlcAm(false) on VSAT_KABAND_LEO after an 18-bit NTN
     *        run (without Config::Reset()) must disable NrNtnRlcAm on both gNB and UE while
     *        retaining VSAT 18-bit PDCP.
     */
    void VerifyExplicitSetUseNtnRlcAmFalseOverride()
    {
        SweepConfigResetGuard resetGuard;
        Config::Reset();

        // Pollute global defaults with an 18-bit VSAT run first.
        RunSingleSweepStep(NrNtnOrbitPresetId::LEO_600,
                           NrNtnTerminalPresetId::VSAT_KABAND_LEO,
                           NrNtnPayloadType::REGENERATIVE_FULL_GNB,
                           600000.0,
                           true,
                           Seconds(0.80),
                           9724);

        // Intentionally NO Config::Reset(): override VSAT preset with SetUseNtnRlcAm(false).
        const DrbConfigSnapshot overridden =
            RunSingleSweepStep(NrNtnOrbitPresetId::LEO_600,
                               NrNtnTerminalPresetId::VSAT_KABAND_LEO,
                               NrNtnPayloadType::REGENERATIVE_FULL_GNB,
                               600000.0,
                               false,
                               Seconds(0.85),
                               9726);
        NS_TEST_ASSERT_MSG_EQ(overridden.gnbDrbFound && overridden.ueDrbFound,
                              true,
                              "SetUseNtnRlcAm(false) override: live gNB and UE DRBs must exist");
        NS_TEST_EXPECT_MSG_NE(overridden.gnbMapping,
                              NrGnbRrc::RLC_NTN_AM_ALWAYS,
                              "SetUseNtnRlcAm(false) must override leaked RLC_NTN_AM_ALWAYS");
        NS_TEST_EXPECT_MSG_EQ(overridden.ueUseNtnRlcAm,
                              false,
                              "SetUseNtnRlcAm(false) must reset NrUeRrc::UseNtnRlcAm=false");
        NS_TEST_EXPECT_MSG_EQ(overridden.gnbRlcIsNtnAm,
                              false,
                              "SetUseNtnRlcAm(false) gNB DRB must not use NrNtnRlcAm");
        NS_TEST_EXPECT_MSG_EQ(overridden.ueRlcIsNtnAm,
                              false,
                              "SetUseNtnRlcAm(false) UE DRB must not use NrNtnRlcAm");
        NS_TEST_EXPECT_MSG_EQ(overridden.gnbRlcTypeId,
                              overridden.ueRlcTypeId,
                              "SetUseNtnRlcAm(false) gNB and UE DRB RLC types must match");
        NS_TEST_EXPECT_MSG_EQ(overridden.gnbPdcpSnBits,
                              18u,
                              "VSAT_KABAND_LEO with SetUseNtnRlcAm(false) must still retain "
                              "18-bit gNB PDCP");
        NS_TEST_EXPECT_MSG_EQ(overridden.uePdcpSnBits,
                              18u,
                              "VSAT_KABAND_LEO with SetUseNtnRlcAm(false) must still retain "
                              "18-bit UE PDCP");
        NS_TEST_EXPECT_MSG_GT(overridden.dlRxBytes,
                              1000u,
                              "SetUseNtnRlcAm(false) override must deliver DL UDP bytes");
        NS_TEST_EXPECT_MSG_GT(overridden.ulRxBytes,
                              1000u,
                              "SetUseNtnRlcAm(false) override must deliver UL UDP bytes");
    }

    /**
     * @brief Sub-test 3C: After an 18-bit NTN run leaks NrUeRrc::UseNtnRlcAm=true, configuring
     *        gNB QosFlowToRlcMapping=RLC_AM_ALWAYS and calling NrNtnHelper with
     *        SetUseNtnRlcAm(false) must NOT leave gNB using 10-bit NrRlcAm against UE 18-bit
     *        NrNtnRlcAm (header mismatch).
     */
    void VerifyNoGnb10BitVsUe18BitRlcHeaderMismatch()
    {
        SweepConfigResetGuard resetGuard;
        Config::Reset();

        // Step 1: 18-bit VSAT run pollutes global NrUeRrc::UseNtnRlcAm=true.
        RunSingleSweepStep(NrNtnOrbitPresetId::LEO_600,
                           NrNtnTerminalPresetId::VSAT_KABAND_LEO,
                           NrNtnPayloadType::REGENERATIVE_FULL_GNB,
                           600000.0,
                           true,
                           Seconds(0.80),
                           9728);

        // Step 2: Caller selects standard 10-bit RLC_AM_ALWAYS for gNB without Config::Reset(),
        // then builds a Handheld scenario with SetUseNtnRlcAm(false).
        Config::SetDefault("ns3::NrGnbRrc::QosFlowToRlcMapping",
                           EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
        const DrbConfigSnapshot amSnap =
            RunSingleSweepStep(NrNtnOrbitPresetId::LEO_600,
                               NrNtnTerminalPresetId::HANDHELD_SBAND_FDD,
                               NrNtnPayloadType::REGENERATIVE_FULL_GNB,
                               600000.0,
                               false,
                               Seconds(0.85),
                               9730);
        NS_TEST_EXPECT_MSG_NE(amSnap.gnbMapping,
                              NrGnbRrc::RLC_NTN_AM_ALWAYS,
                              "RLC header-match check: gNB must not use RLC_NTN_AM_ALWAYS");
        NS_TEST_EXPECT_MSG_EQ(amSnap.ueUseNtnRlcAm,
                              false,
                              "RLC header-match check: UE must reset UseNtnRlcAm=false to avoid "
                              "10-bit NrRlcAm vs 18-bit NrNtnRlcAm header mismatch");
        NS_TEST_ASSERT_MSG_EQ(amSnap.gnbDrbFound && amSnap.ueDrbFound,
                              true,
                              "RLC header-match check: live gNB and UE DRBs must exist without "
                              "10-bit vs 18-bit RLC header mismatch");
        NS_TEST_EXPECT_MSG_EQ(amSnap.gnbRlcIsNtnAm,
                              false,
                              "RLC header-match check: gNB DRB must not use NrNtnRlcAm");
        NS_TEST_EXPECT_MSG_EQ(amSnap.ueRlcIsNtnAm,
                              false,
                              "RLC header-match check: UE DRB must not use NrNtnRlcAm");
        NS_TEST_EXPECT_MSG_EQ(amSnap.gnbRlcTypeId,
                              amSnap.ueRlcTypeId,
                              "RLC header-match check: gNB ("
                                  << amSnap.gnbRlcTypeId.GetName() << ") and UE ("
                                  << amSnap.ueRlcTypeId.GetName()
                                  << ") DRB RLC entities must match (no 10-bit vs 18-bit mismatch)");
        NS_TEST_EXPECT_MSG_GT(amSnap.dlRxBytes,
                              1000u,
                              "RLC header-match check: matched DRB must deliver > 1 kB DL UDP");
        NS_TEST_EXPECT_MSG_GT(amSnap.ulRxBytes,
                              1000u,
                              "RLC header-match check: matched DRB must deliver > 1 kB UL UDP");
    }

    void DoRun() override
    {
        // Defect (1): CHO serving/neighbor cell registration across T1, D1, Hybrid A3+NTN, multi-sat
        VerifyCondEventT1AutoRegistrationAndExecution();
        VerifyCondEventD1AutoRegistrationAndExecution();
        VerifyHybridA3NtnAutoRegistrationAndExecution();
        VerifyMultiSatAllSatellitesRegistered();

        // Defect (2): Doppler model binding to gNB and UE NrSpectrumPhy
        VerifyDopplerModelBoundToAllSpectrumPhys();
        VerifyFixedResidualCfoDegradesDlAndUlSinr();
        VerifyRuntimeDopplerModelMutationUpdatesPhyAndKpiInLockstep();
        VerifyPreCompensationModeNoneVsIdealOnOrbitingLeo();

        // Defect (3): 18-bit RLC/PDCP global Config default reset & SetUseNtnRlcAm(false)
        VerifyMultiScenarioSweepResets18BitRlcAndPdcp();
        VerifyExplicitSetUseNtnRlcAmFalseOverride();
        VerifyNoGnb10BitVsUe18BitRlcHeaderMismatch();
    }
};

// -----------------------------------------------------------------------------
// Case 13: NrNtnS1apDelayProxy Lifetime Safety (DoDispose / Destructor / Peer Disposal / Reinstall)
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Quarantines and poisons freed NrNtnS1apDelayProxy storage to detect UAF reads/writes.
 */
struct S1apProxyQuarantine
{
    static constexpr uint8_t kPoisonByte = 0x5A; ///< Poison pattern written on delete

    void* ptr{nullptr};    ///< Quarantined heap allocation
    std::size_t size{0};   ///< Allocation size in bytes
    bool destroyed{false}; ///< True once custom operator delete has run

    /**
     * @brief Verify all bytes in the quarantined allocation still hold the poison pattern.
     *
     * @return True if no quarantined byte was modified after destruction.
     */
    bool IsPoisonIntact() const
    {
        if (ptr == nullptr)
        {
            return true;
        }
        const auto* bytes = static_cast<const uint8_t*>(ptr);
        for (std::size_t i = 0; i < size; ++i)
        {
            if (bytes[i] != kPoisonByte)
            {
                return false;
            }
        }
        return true;
    }

    /**
     * @brief Release the quarantined storage back to the global allocator.
     */
    void Release()
    {
        if (ptr != nullptr)
        {
            ::operator delete(ptr);
            ptr = nullptr;
            size = 0;
        }
    }

    /**
     * @brief Destructor releasing any quarantined storage.
     */
    ~S1apProxyQuarantine()
    {
        Release();
    }
};

/**
 * @ingroup tests
 * @brief Test subclass of NrNtnS1apDelayProxy that quarantines and poisons its freed storage.
 */
class QuarantinedS1apDelayProxy : public NrNtnS1apDelayProxy
{
  public:
    /**
     * @brief Get the TypeId for the quarantined proxy test subclass.
     *
     * @return The TypeId.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::QuarantinedNrNtnS1apDelayProxyTest")
                                .SetParent<NrNtnS1apDelayProxy>()
                                .AddConstructor<QuarantinedS1apDelayProxy>();
        return tid;
    }

    /**
     * @brief Access the process-local quarantine record.
     *
     * @return Reference to the quarantine record.
     */
    static S1apProxyQuarantine& Quarantine()
    {
        static S1apProxyQuarantine q;
        return q;
    }

    /**
     * @brief Allocate storage from the global operator new.
     *
     * @param sz Allocation size in bytes.
     * @return Allocated storage pointer.
     */
    static void* operator new(std::size_t sz)
    {
        return ::operator new(sz);
    }

    /**
     * @brief Poison and quarantine storage on unsized delete.
     *
     * @param ptr Pointer to freed object storage.
     */
    static void operator delete(void* ptr) noexcept
    {
        operator delete(ptr, sizeof(QuarantinedS1apDelayProxy));
    }

    /**
     * @brief Poison and quarantine storage on sized delete.
     *
     * @param ptr Pointer to freed object storage.
     * @param sz Size in bytes of the freed object.
     */
    static void operator delete(void* ptr, std::size_t sz) noexcept
    {
        if (ptr == nullptr)
        {
            return;
        }
        auto& q = Quarantine();
        q.Release();
        std::memset(ptr, S1apProxyQuarantine::kPoisonByte, sz);
        q.ptr = ptr;
        q.size = sz;
        q.destroyed = true;
    }
};

/**
 * @ingroup tests
 * @brief Timestamped NrEpcGnbS1SapUser stub recording all downlink S1-AP callbacks at the gNB.
 */
class S1apLifetimeRecordingS1SapUser : public NrEpcGnbS1SapUser
{
  public:
    /**
     * @brief Timestamped RNTI delivery record.
     */
    struct RntiRecord
    {
        Time at;         ///< Simulation time of delivery
        uint16_t rnti{0}; ///< Target UE RNTI
    };

    /**
     * @brief Timestamped UE Context Release Command delivery record.
     */
    struct ReleaseCmdRecord
    {
        Time at;          ///< Simulation time of delivery
        uint64_t imsi{0}; ///< Target UE IMSI
        uint16_t rnti{0}; ///< Target UE RNTI
    };

    void InitialContextSetupRequest(InitialContextSetupRequestParameters params) override
    {
        icsRecords.push_back({Simulator::Now(), params.rnti});
    }

    void DataRadioBearerSetupRequest(DataRadioBearerSetupRequestParameters params) override
    {
        drbRecords.push_back({Simulator::Now(), params.rnti});
    }

    void PathSwitchRequestAcknowledge(PathSwitchRequestAcknowledgeParameters params) override
    {
        psrAckRecords.push_back({Simulator::Now(), params.rnti});
    }

    void UeContextReleaseCommand(uint64_t imsi, uint16_t rnti) override
    {
        releaseCmdRecords.push_back({Simulator::Now(), imsi, rnti});
    }

    std::vector<RntiRecord> icsRecords;               ///< InitialContextSetupRequest deliveries
    std::vector<RntiRecord> drbRecords;               ///< DataRadioBearerSetupRequest deliveries
    std::vector<RntiRecord> psrAckRecords;            ///< PathSwitchRequestAcknowledge deliveries
    std::vector<ReleaseCmdRecord> releaseCmdRecords;  ///< UeContextReleaseCommand deliveries
};

/**
 * @ingroup tests
 * @brief RAII guard cleaning up proxies, sockets, applications, and simulator state before
 *        stack-allocated SAP stubs leave scope.
 */
struct S1apLifetimeTestGuard
{
    std::vector<Ptr<NrNtnS1apDelayProxy>> proxies; ///< Delay proxies to dispose first
    std::vector<Ptr<Socket>> sockets;              ///< S11 sockets to detach and close
    std::vector<Ptr<NrEpcGnbApplication>> gnbApps; ///< gNB applications to detach and dispose
    std::vector<Ptr<NrEpcMmeApplication>> mmeApps; ///< MME applications to dispose

    /**
     * @brief Dispose tracked ns-3 objects in safe reverse dependency order and destroy simulator.
     */
    ~S1apLifetimeTestGuard()
    {
        for (auto& proxy : proxies)
        {
            if (proxy)
            {
                proxy->Dispose();
                proxy = nullptr;
            }
        }
        proxies.clear();
        for (auto& sock : sockets)
        {
            if (sock)
            {
                sock->SetRecvCallback(MakeNullCallback<void, Ptr<Socket>>());
                sock->Close();
                sock = nullptr;
            }
        }
        sockets.clear();
        for (auto& gnbApp : gnbApps)
        {
            if (gnbApp)
            {
                gnbApp->SetS1SapUser(nullptr);
                gnbApp->Dispose();
                gnbApp = nullptr;
            }
        }
        gnbApps.clear();
        for (auto& mmeApp : mmeApps)
        {
            if (mmeApp)
            {
                mmeApp->Dispose();
                mmeApp = nullptr;
            }
        }
        mmeApps.clear();
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Regression tests for NrNtnS1apDelayProxy lifetime safety (3GPP TS 38.413, ISO C++
 *        lifetime safety):
 *        (1) DoDispose() restores real SAP pointers on gnbApp and mmeApp before deleting proxy
 *            SAPs and cancels in-flight UL/DL deliveries so post-dispose S1-AP calls succeed
 *            directly without heap UAF;
 *        (2) ~NrNtnS1apDelayProxy() (dropping Ptr without Dispose(), mirroring
 *            NrNtnScenarioResult going out of scope) destroys the proxy and restores real SAP
 *            pointers on both gnbApp and mmeApp so subsequent UL/DL S1-AP calls succeed directly
 *            without heap UAF;
 *        (3) Scheduled UL delivery lambdas do not dereference cached raw m_realMmeSap after peer
 *            mmeApp disposal (across InitialUeMessage, PathSwitchRequest, ErabReleaseIndication,
 *            and UeContextReleaseComplete);
 *        (4) Scheduled DL delivery lambdas do not dereference cached raw m_realGnbSap after peer
 *            gnbApp disposal (across InitialContextSetupRequest, PathSwitchRequestAcknowledge,
 *            and UeContextReleaseCommand);
 *        (5) Multiple NrNtnS1apDelayProxy instances sharing one MME (multi-satellite regenerative
 *            NTN) install, dispose independently, and handle shared MME disposal safely;
 *        (6) Re-calling Install() (on different peers, same peers, or same MME with new cellId)
 *            cancels prior in-flight events and restores prior peers' real SAPs before deleting
 *            old proxy SAPs.
 */
class NrNtnS1apDelayProxyLifetimeSafetyTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnS1apDelayProxyLifetimeSafetyTestCase()
        : TestCase("NrNtnS1apDelayProxy restores real SAPs on dispose, destructor, and reinstall "
                   "and guards scheduled deliveries against peer disposal")
    {
    }

  private:
    static constexpr uint16_t kGtpcPort = 2123; ///< Standard GTP-C S11 UDP port

    /**
     * @brief Record of an MME Attach trace firing.
     */
    struct AttachRecord
    {
        Time at;          ///< Simulation time at MME
        uint64_t imsi{0}; ///< Attached UE IMSI
    };

    /**
     * @brief Record of a GTP-C message observed at the fake SGW S11 endpoint.
     */
    struct SgwGtpcRecord
    {
        Time at;             ///< Simulation time received at fake SGW
        uint8_t msgType{0};  ///< NrGtpcHeader message type
        uint32_t teid{0};    ///< GTP-C header TEID
    };

    /**
     * @brief Isolated MME + SGW S11 endpoint bundle for deterministic UL and DL S1-AP testing.
     */
    struct MmeS11Bundle
    {
        Ptr<Node> mmeNode;                ///< MME host node
        Ptr<Node> sgwNode;                ///< Fake SGW host node
        Ptr<NrEpcMmeApplication> mmeApp;  ///< MME application under test
        Ptr<Socket> mmeS11Sock;           ///< MME S11 UDP socket
        Ptr<Socket> sgwS11Sock;           ///< Fake SGW S11 UDP socket
        Ipv4Address mmeAddr;              ///< MME S11 IPv4 address
        Ipv4Address sgwAddr;              ///< Fake SGW S11 IPv4 address
        std::vector<AttachRecord> attaches;   ///< Observed MME Attach trace firings
        std::vector<SgwGtpcRecord> sgwGtpcRx; ///< Observed outgoing GTP-C messages from MME
    };

    /**
     * @brief Allocate poisoned small heap blocks to promptly reclaim freed SAP slots.
     *
     * @param heapSpray Storage keeping sprayed blocks alive for the test duration.
     */
    static void ChurnSmallHeapSlots(std::vector<std::vector<uint8_t>>& heapSpray)
    {
        for (uint32_t i = 0; i < 256; ++i)
        {
            heapSpray.emplace_back(16, S1apProxyQuarantine::kPoisonByte);
            heapSpray.emplace_back(24, S1apProxyQuarantine::kPoisonByte);
            heapSpray.emplace_back(32, S1apProxyQuarantine::kPoisonByte);
        }
        for (uint32_t i = 0; i < 128; ++i)
        {
            heapSpray.emplace_back(48, S1apProxyQuarantine::kPoisonByte);
        }
    }

    /**
     * @brief Create an isolated MME application wired to a fake SGW socket over a 0 ms P2P link.
     *
     * @param guard RAII cleanup guard tracking sockets and MME app.
     * @param bundle Output bundle receiving nodes, sockets, app, and trace vectors.
     * @param subnetBase Base IPv4 subnet (e.g. "10.10.1.0") for the S11 link.
     * @param imsis Subscriber IMSIs to register at the MME with a default QoS flow.
     */
    static void BuildMmeS11Bundle(S1apLifetimeTestGuard& guard,
                                  MmeS11Bundle& bundle,
                                  const char* subnetBase,
                                  const std::vector<uint64_t>& imsis)
    {
        bundle.mmeNode = CreateObject<Node>();
        bundle.sgwNode = CreateObject<Node>();
        InternetStackHelper internet;
        internet.Install(bundle.mmeNode);
        internet.Install(bundle.sgwNode);

        PointToPointHelper p2p;
        p2p.SetDeviceAttribute("DataRate", StringValue("100Gbps"));
        p2p.SetChannelAttribute("Delay", TimeValue(Seconds(0)));
        NetDeviceContainer devs = p2p.Install(bundle.mmeNode, bundle.sgwNode);

        Ipv4AddressHelper ipv4;
        ipv4.SetBase(subnetBase, "255.255.255.0");
        Ipv4InterfaceContainer ifaces = ipv4.Assign(devs);
        bundle.mmeAddr = ifaces.GetAddress(0);
        bundle.sgwAddr = ifaces.GetAddress(1);

        const TypeId udp = TypeId::LookupByName("ns3::UdpSocketFactory");
        bundle.mmeS11Sock = Socket::CreateSocket(bundle.mmeNode, udp);
        bundle.mmeS11Sock->Bind(InetSocketAddress(bundle.mmeAddr, kGtpcPort));
        bundle.sgwS11Sock = Socket::CreateSocket(bundle.sgwNode, udp);
        bundle.sgwS11Sock->Bind(InetSocketAddress(bundle.sgwAddr, kGtpcPort));
        bundle.sgwS11Sock->SetRecvCallback(MakeBoundCallback(
            +[](std::vector<SgwGtpcRecord>* out, Ptr<Socket> sock) {
                while (Ptr<Packet> pkt = sock->Recv())
                {
                    if (pkt->GetSize() >= 12)
                    {
                        NrGtpcHeader hdr;
                        pkt->PeekHeader(hdr);
                        out->push_back({Simulator::Now(), hdr.GetMessageType(), hdr.GetTeid()});
                    }
                }
            },
            &bundle.sgwGtpcRx));

        bundle.mmeApp = CreateObject<NrEpcMmeApplication>();
        bundle.mmeApp->AddSgw(bundle.sgwAddr, bundle.mmeAddr, bundle.mmeS11Sock);
        for (uint64_t imsi : imsis)
        {
            bundle.mmeApp->AddUe(imsi);
            bundle.mmeApp->AddFlow(imsi,
                                   NrQosRule::Default(),
                                   NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT));
        }
        bundle.mmeApp->TraceConnectWithoutContext(
            "Attach",
            MakeBoundCallback(
                +[](std::vector<AttachRecord>* out, uint64_t id, uint16_t cellId, bool roaming) {
                    out->push_back({Simulator::Now(), id});
                },
                &bundle.attaches));

        guard.sockets.push_back(bundle.mmeS11Sock);
        guard.sockets.push_back(bundle.sgwS11Sock);
        guard.mmeApps.push_back(bundle.mmeApp);
    }

    /**
     * @brief Create an isolated NrEpcGnbApplication and wire its real SAPs to @p mmeApp.
     *
     * @param guard RAII cleanup guard tracking the gNB app.
     * @param rrcUser Stack-owned recording S1 SAP user outliving @p guard.
     * @param cellId Cell ID assigned to the gNB application.
     * @param gnbS1uAddr S1-U IPv4 address for the gNB.
     * @param mmeApp Peer MME application.
     * @return The configured NrEpcGnbApplication.
     */
    static Ptr<NrEpcGnbApplication> BuildGnbApp(S1apLifetimeTestGuard& guard,
                                                S1apLifetimeRecordingS1SapUser& rrcUser,
                                                uint16_t cellId,
                                                Ipv4Address gnbS1uAddr,
                                                Ptr<NrEpcMmeApplication> mmeApp)
    {
        Ptr<Node> gnbNode = CreateObject<Node>();
        InternetStackHelper internet;
        internet.Install(gnbNode);
        const TypeId udp = TypeId::LookupByName("ns3::UdpSocketFactory");
        Ptr<NrEpcGnbApplication> gnbApp =
            CreateObject<NrEpcGnbApplication>(Socket::CreateSocket(gnbNode, udp),
                                              Socket::CreateSocket(gnbNode, udp),
                                              Socket::CreateSocket(gnbNode, udp),
                                              cellId);
        gnbApp->AddS1Interface(nullptr, gnbS1uAddr, Ipv4Address("10.20.0.254"));
        gnbApp->SetS1SapUser(&rrcUser);
        gnbApp->SetS1apSapMme(mmeApp->GetS1apSapMme());
        mmeApp->AddGnb(cellId, gnbApp->GetGnbS1uAddress(), gnbApp->GetS1apSapGnb());
        guard.gnbApps.push_back(gnbApp);
        return gnbApp;
    }

    /**
     * @brief Inject a GTP-C Create Session Response to trigger MME -> gNB
     *        InitialContextSetupRequest.
     *
     * @param bundle MME/SGW S11 bundle.
     * @param imsi Target UE IMSI (GTP-C TEID).
     * @param qfi QoS flow identifier.
     * @param teid SGW S1-U GTP-U TEID.
     */
    static void SendCreateSessionResponse(const MmeS11Bundle& bundle,
                                          uint64_t imsi,
                                          uint8_t qfi,
                                          uint32_t teid)
    {
        NrGtpcCreateSessionResponseMessage msg;
        msg.SetTeid(static_cast<uint32_t>(imsi));
        msg.SetCause(NrGtpcIes::REQUEST_ACCEPTED);
        NrGtpcHeader::Fteid_t sgwCpFteid{};
        sgwCpFteid.interfaceType = NrGtpcHeader::S5_SGW_GTPC;
        sgwCpFteid.teid = static_cast<uint32_t>(imsi);
        sgwCpFteid.addr = bundle.sgwAddr;
        msg.SetSenderCpFteid(sgwCpFteid);

        NrGtpcCreateSessionResponseMessage::FlowContextCreated flowCtx{};
        flowCtx.qfi = qfi;
        flowCtx.cause = NrGtpcIes::REQUEST_ACCEPTED;
        flowCtx.rule = NrQosRule::Default();
        flowCtx.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
        flowCtx.fteid.interfaceType = NrGtpcHeader::S5_SGW_GTPU;
        flowCtx.fteid.teid = teid;
        flowCtx.fteid.addr = Ipv4Address("10.20.0.254");
        msg.SetFlowContextsCreated({flowCtx});
        msg.ComputeMessageLength();

        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(msg);
        bundle.sgwS11Sock->SendTo(pkt, 0, InetSocketAddress(bundle.mmeAddr, kGtpcPort));
    }

    /**
     * @brief Inject a GTP-C Modify Flow Response to trigger MME -> gNB
     *        PathSwitchRequestAcknowledge.
     *
     * @param bundle MME/SGW S11 bundle.
     * @param imsi Target UE IMSI (GTP-C TEID).
     */
    static void SendModifyFlowResponse(const MmeS11Bundle& bundle, uint64_t imsi)
    {
        NrGtpcModifyFlowResponseMessage msg;
        msg.SetTeid(static_cast<uint32_t>(imsi));
        msg.SetCause(NrGtpcIes::REQUEST_ACCEPTED);
        msg.ComputeMessageLength();

        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(msg);
        bundle.sgwS11Sock->SendTo(pkt, 0, InetSocketAddress(bundle.mmeAddr, kGtpcPort));
    }

#ifdef NR_NTN_S1AP_TEST_HAS_FORK
    /**
     * @brief Execute @p fn in a forked child process so a UAF crash becomes a clean test failure.
     *
     * @param fn Function to execute in the child process.
     * @param outcome Output description of how the child terminated.
     * @return True if the child exited cleanly with status 0.
     */
    static bool RunsWithoutCrash(const std::function<void()>& fn, std::string* outcome)
    {
        std::cout.flush();
        std::cerr.flush();
        std::clog.flush();
        std::fflush(nullptr);
        const pid_t pid = fork();
        if (pid < 0)
        {
            *outcome = "fork failed";
            return false;
        }
        if (pid == 0)
        {
            fn();
            _exit(0);
        }
        int status = 0;
        if (waitpid(pid, &status, 0) != pid)
        {
            *outcome = "waitpid failed";
            return false;
        }
        std::ostringstream oss;
        if (WIFEXITED(status))
        {
            oss << "exited with status " << WEXITSTATUS(status);
            *outcome = oss.str();
            return WEXITSTATUS(status) == 0;
        }
        if (WIFSIGNALED(status))
        {
            oss << "terminated by signal " << WTERMSIG(status);
        }
        else
        {
            oss << "terminated abnormally";
        }
        *outcome = oss.str();
        return false;
    }
#endif

    /**
     * @brief Sub-test 1: NrNtnS1apDelayProxy::DoDispose() must cancel in-flight UL and DL
     *        deliveries and restore real SAP pointers on both gnbApp and mmeApp before deleting
     *        m_mmeProxy and m_gnbProxy so post-dispose S1-AP calls succeed directly without UAF.
     */
    void VerifyDoDisposeRestoresRealSapsUplinkAndDownlink()
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
        std::string outcome;
        const bool ok = RunsWithoutCrash(
            []() {
                Config::Reset();
                constexpr uint16_t kCellId = 1;
                constexpr uint64_t kImsi1 = 101;
                constexpr uint64_t kImsi2 = 102;
                constexpr uint64_t kImsi3 = 103;
                constexpr uint16_t kRnti1 = 11;
                constexpr uint16_t kRnti2 = 12;
                constexpr uint16_t kRnti3 = 13;

                S1apLifetimeRecordingS1SapUser rrcUser;
                S1apLifetimeTestGuard guard;
                MmeS11Bundle mme;
                BuildMmeS11Bundle(guard, mme, "10.10.1.0", {kImsi1, kImsi2, kImsi3});
                Ptr<NrEpcGnbApplication> gnbApp =
                    BuildGnbApp(guard, rrcUser, kCellId, Ipv4Address("10.20.0.1"), mme.mmeApp);

                Ptr<NrNtnS1apDelayProxy> proxy = CreateObject<NrNtnS1apDelayProxy>();
                proxy->SetFixedOneWayDelay(MilliSeconds(100));
                proxy->Install(kCellId,
                               gnbApp,
                               mme.mmeApp,
                               NrNtnS1apDelayProxy::DelayProviderCallback());
                guard.proxies.push_back(proxy);

                std::vector<std::vector<uint8_t>> heapSpray;
                uint32_t ulCountAtDispose = 0;
                uint32_t dlCountAtDispose = 0;

                // Active proxy delays UL and DL by 100 ms.
                Simulator::Schedule(MilliSeconds(0), [gnbApp]() {
                    gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi1, kRnti1);
                });
                Simulator::Schedule(MilliSeconds(110), [&mme]() {
                    if (mme.attaches.size() != 1u || mme.attaches[0].at != MilliSeconds(100))
                    {
                        _exit(10);
                    }
                    SendCreateSessionResponse(mme, kImsi1, 1, 1001);
                });

                // Enqueue both UL and DL in-flight messages, then Dispose() mid-flight.
                Simulator::Schedule(MilliSeconds(220), [gnbApp, &mme, &rrcUser]() {
                    if (rrcUser.icsRecords.size() != 1u ||
                        rrcUser.icsRecords[0].at < MilliSeconds(210) ||
                        rrcUser.icsRecords[0].at >= MilliSeconds(211))
                    {
                        _exit(11);
                    }
                    gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi2, kRnti2);
                    mme.mmeApp->CancelLocation(kImsi1);
                });
                Simulator::Schedule(MilliSeconds(250),
                                    [proxy, &heapSpray, &ulCountAtDispose, &dlCountAtDispose]() {
                                        proxy->Dispose();
                                        ulCountAtDispose = proxy->GetUplinkS1apCount();
                                        dlCountAtDispose = proxy->GetDownlinkS1apCount();
                                        ChurnSmallHeapSlots(heapSpray);
                                    });

                // Confirm in-flight messages were cancelled before sending post-dispose traffic.
                Simulator::Schedule(MilliSeconds(340), [&mme, &rrcUser]() {
                    if (mme.attaches.size() != 1u)
                    {
                        _exit(12);
                    }
                    if (!rrcUser.releaseCmdRecords.empty())
                    {
                        _exit(13);
                    }
                });

                // Post-dispose UL must bypass the disposed proxy and reach mmeApp directly.
                Simulator::Schedule(MilliSeconds(350), [gnbApp, &mme]() {
                    gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi3, kRnti3);
                    if (mme.attaches.size() != 2u || mme.attaches.back().imsi != kImsi3 ||
                        mme.attaches.back().at != MilliSeconds(350))
                    {
                        _exit(14);
                    }
                });

                // Post-dispose DL ICS and PSR-Ack must reach gnbApp directly without UAF.
                Simulator::Schedule(MilliSeconds(360), [&mme]() {
                    SendCreateSessionResponse(mme, kImsi3, 1, 1003);
                    SendModifyFlowResponse(mme, kImsi3);
                });
                Simulator::Schedule(MilliSeconds(365), [&rrcUser]() {
                    if (rrcUser.icsRecords.size() != 2u ||
                        rrcUser.icsRecords.back().rnti != kRnti3 ||
                        rrcUser.icsRecords.back().at < MilliSeconds(360) ||
                        rrcUser.icsRecords.back().at >= MilliSeconds(361))
                    {
                        _exit(15);
                    }
                    if (rrcUser.psrAckRecords.size() != 1u ||
                        rrcUser.psrAckRecords.back().rnti != kRnti3 ||
                        rrcUser.psrAckRecords.back().at < MilliSeconds(360) ||
                        rrcUser.psrAckRecords.back().at >= MilliSeconds(361))
                    {
                        _exit(16);
                    }
                });

                // Post-dispose DL UeContextReleaseCommand (plus UL UeContextReleaseComplete).
                Simulator::Schedule(MilliSeconds(370), [&mme, &rrcUser]() {
                    mme.mmeApp->CancelLocation(kImsi3);
                    if (rrcUser.releaseCmdRecords.size() != 1u ||
                        rrcUser.releaseCmdRecords.back().imsi != kImsi3 ||
                        rrcUser.releaseCmdRecords.back().rnti != kRnti3 ||
                        rrcUser.releaseCmdRecords.back().at != MilliSeconds(370))
                    {
                        _exit(17);
                    }
                });

                Simulator::Schedule(MilliSeconds(380),
                                    [proxy, &ulCountAtDispose, &dlCountAtDispose]() {
                                        if (proxy->GetUplinkS1apCount() != ulCountAtDispose ||
                                            proxy->GetDownlinkS1apCount() != dlCountAtDispose)
                                        {
                                            _exit(18);
                                        }
                                        // Second Dispose() must remain idempotent.
                                        proxy->Dispose();
                                    });

                Simulator::Stop(MilliSeconds(450));
                Simulator::Run();
            },
            &outcome);

        NS_TEST_EXPECT_MSG_EQ(
            ok,
            true,
            "NrNtnS1apDelayProxy::DoDispose() must restore real SAP pointers on gnbApp and "
            "mmeApp and cancel pending UL/DL deliveries without heap UAF ("
                << outcome << ")");
#endif
    }

    /**
     * @brief Sub-test 2: Destroying NrNtnS1apDelayProxy without calling Dispose() (e.g., when
     *        NrNtnScenarioResult goes out of scope before Simulator::Run() or mid-simulation)
     *        must restore real SAP pointers on both gnbApp and mmeApp before freeing proxy
     *        storage so subsequent UL and DL S1-AP calls succeed directly without heap UAF.
     */
    void VerifyDestructorRestoresRealSapsWithoutDispose()
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
        for (const bool dropBeforeTraffic : {true, false})
        {
            std::string outcome;
            const bool ok = RunsWithoutCrash(
                [dropBeforeTraffic]() {
                    Config::Reset();
                    constexpr uint16_t kCellId = 1;
                    constexpr uint64_t kImsi1 = 201;
                    constexpr uint64_t kImsi2 = 202;
                    constexpr uint16_t kRnti1 = 21;
                    constexpr uint16_t kRnti2 = 22;

                    S1apLifetimeRecordingS1SapUser rrcUser;
                    S1apLifetimeTestGuard guard;
                    MmeS11Bundle mme;
                    BuildMmeS11Bundle(guard, mme, "10.10.2.0", {kImsi1, kImsi2});
                    Ptr<NrEpcGnbApplication> gnbApp =
                        BuildGnbApp(guard, rrcUser, kCellId, Ipv4Address("10.20.0.2"), mme.mmeApp);

                    auto& quarantine = QuarantinedS1apDelayProxy::Quarantine();
                    quarantine.Release();
                    quarantine.destroyed = false;

                    Ptr<NrNtnS1apDelayProxy> proxy = CreateObject<QuarantinedS1apDelayProxy>();
                    proxy->SetFixedOneWayDelay(MilliSeconds(100));
                    proxy->Install(kCellId,
                                   gnbApp,
                                   mme.mmeApp,
                                   NrNtnS1apDelayProxy::DelayProviderCallback());

                    std::vector<std::vector<uint8_t>> heapSpray;

                    if (dropBeforeTraffic)
                    {
                        // Drop proxy before Simulator::Run(), mirroring NrNtnScenarioResult
                        // leaving scope immediately after scenario setup.
                        proxy = nullptr;
                        if (!quarantine.destroyed)
                        {
                            quarantine.Release();
                            _exit(20);
                        }
                        ChurnSmallHeapSlots(heapSpray);

                        Simulator::Schedule(MilliSeconds(10), [gnbApp, &mme]() {
                            gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi1, kRnti1);
                            if (mme.attaches.size() != 1u ||
                                mme.attaches[0].at != MilliSeconds(10))
                            {
                                _exit(21);
                            }
                        });
                        Simulator::Schedule(MilliSeconds(20), [&mme]() {
                            SendCreateSessionResponse(mme, kImsi1, 1, 2001);
                            SendModifyFlowResponse(mme, kImsi1);
                        });
                        Simulator::Schedule(MilliSeconds(25), [&rrcUser]() {
                            if (rrcUser.icsRecords.size() != 1u ||
                                rrcUser.icsRecords[0].at >= MilliSeconds(21) ||
                                rrcUser.psrAckRecords.size() != 1u ||
                                rrcUser.psrAckRecords[0].at >= MilliSeconds(21))
                            {
                                _exit(22);
                            }
                        });
                        Simulator::Schedule(MilliSeconds(30), [&mme, &rrcUser]() {
                            mme.mmeApp->CancelLocation(kImsi1);
                            if (rrcUser.releaseCmdRecords.size() != 1u ||
                                rrcUser.releaseCmdRecords[0].imsi != kImsi1 ||
                                rrcUser.releaseCmdRecords[0].at != MilliSeconds(30))
                            {
                                _exit(23);
                            }
                        });

                        Simulator::Stop(MilliSeconds(150));
                        Simulator::Run();
                    }
                    else
                    {
                        // Proxied UL message completes at t = 100 ms; proxy is dropped at 120 ms
                        // without calling Dispose().
                        Simulator::Schedule(MilliSeconds(0), [gnbApp]() {
                            gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi1, kRnti1);
                        });
                        Simulator::Schedule(
                            MilliSeconds(120),
                            [&proxy, &quarantine, &heapSpray, &mme]() {
                                if (mme.attaches.size() != 1u ||
                                    mme.attaches[0].at != MilliSeconds(100))
                                {
                                    _exit(24);
                                }
                                proxy = nullptr;
                                if (!quarantine.destroyed)
                                {
                                    _exit(25);
                                }
                                ChurnSmallHeapSlots(heapSpray);
                            });
                        Simulator::Schedule(MilliSeconds(150), [gnbApp, &mme]() {
                            gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi2, kRnti2);
                            if (mme.attaches.size() != 2u ||
                                mme.attaches.back().imsi != kImsi2 ||
                                mme.attaches.back().at != MilliSeconds(150))
                            {
                                _exit(26);
                            }
                        });
                        Simulator::Schedule(MilliSeconds(160), [&mme, &rrcUser]() {
                            mme.mmeApp->CancelLocation(kImsi1);
                            mme.mmeApp->CancelLocation(kImsi2);
                            if (rrcUser.releaseCmdRecords.size() != 2u ||
                                rrcUser.releaseCmdRecords[0].at != MilliSeconds(160) ||
                                rrcUser.releaseCmdRecords[1].at != MilliSeconds(160))
                            {
                                _exit(27);
                            }
                        });

                        Simulator::Stop(MilliSeconds(250));
                        Simulator::Run();
                    }

                    if (!quarantine.IsPoisonIntact())
                    {
                        quarantine.Release();
                        _exit(28);
                    }
                    quarantine.Release();
                },
                &outcome);

            NS_TEST_EXPECT_MSG_EQ(
                ok,
                true,
                "~NrNtnS1apDelayProxy() (dropBeforeTraffic="
                    << dropBeforeTraffic
                    << ") must destroy cleanly and restore real SAP pointers on gnbApp and "
                       "mmeApp without heap UAF ("
                    << outcome << ")");
        }
#endif
    }

    /**
     * @brief Sub-test 3: Disposing peer mmeApp while UL S1-AP messages (InitialUeMessage,
     *        PathSwitchRequest, ErabReleaseIndication, UeContextReleaseComplete) are in flight
     *        must prevent scheduled delivery lambdas from dereferencing freed m_realMmeSap.
     */
    void VerifyPeerMmeDisposeGuardsInFlightUplinkDeliveries()
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
        std::string outcome;
        const bool ok = RunsWithoutCrash(
            []() {
                Config::Reset();
                constexpr uint16_t kCellId = 1;
                constexpr uint64_t kImsi0 = 301;
                constexpr uint64_t kImsi1 = 302;
                constexpr uint16_t kRnti0 = 31;
                constexpr uint16_t kRnti1 = 32;

                S1apLifetimeRecordingS1SapUser rrcUser;
                S1apLifetimeTestGuard guard;
                MmeS11Bundle mme;
                BuildMmeS11Bundle(guard, mme, "10.10.3.0", {kImsi0, kImsi1});
                Ptr<NrEpcGnbApplication> gnbApp =
                    BuildGnbApp(guard, rrcUser, kCellId, Ipv4Address("10.20.0.3"), mme.mmeApp);

                Ptr<NrNtnS1apDelayProxy> proxy = CreateObject<NrNtnS1apDelayProxy>();
                proxy->SetFixedOneWayDelay(MilliSeconds(0));
                proxy->Install(kCellId,
                               gnbApp,
                               mme.mmeApp,
                               NrNtnS1apDelayProxy::DelayProviderCallback());
                guard.proxies.push_back(proxy);

                std::vector<std::vector<uint8_t>> heapSpray;

                // Establish active UE context for kImsi0 at t = 0 ms.
                Simulator::Schedule(MilliSeconds(0), [gnbApp]() {
                    gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi0, kRnti0);
                });

                // Switch to 100 ms delay and enqueue all UL S1-AP message paths.
                Simulator::Schedule(MilliSeconds(10), [proxy, gnbApp, &mme]() {
                    if (mme.attaches.size() != 1u)
                    {
                        _exit(30);
                    }
                    mme.attaches.clear();
                    mme.sgwGtpcRx.clear();
                    proxy->SetFixedOneWayDelay(MilliSeconds(100));
                    const uint32_t ulBefore = proxy->GetUplinkS1apCount();

                    gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi1, kRnti1);

                    NrEpcGnbS1SapProvider::PathSwitchRequestParameters psr{};
                    psr.rnti = kRnti0;
                    psr.cellId = kCellId;
                    psr.mmeUeS1Id = static_cast<uint32_t>(kImsi0);
                    psr.flowsToBeSwitched.push_back({1, 3001});
                    gnbApp->GetS1SapProvider()->PathSwitchRequest(psr);

                    gnbApp->GetS1SapProvider()->DoSendReleaseIndication(kImsi0, kRnti0, 1);

                    // Triggers gnbApp -> m_s1apSapMme->UeContextReleaseComplete through proxy.
                    gnbApp->GetS1apSapGnb()->UeContextReleaseCommand(kImsi0, kRnti0);

                    if (proxy->GetUplinkS1apCount() != ulBefore + 4u)
                    {
                        _exit(31);
                    }
                });

                // Dispose peer mmeApp while all four UL deliveries are still in flight.
                Simulator::Schedule(MilliSeconds(50), [&mme, &heapSpray]() {
                    mme.mmeApp->Dispose();
                    ChurnSmallHeapSlots(heapSpray);
                });

                // After t = 110 ms, none of the four UL lambdas may dereference m_realMmeSap.
                Simulator::Schedule(MilliSeconds(200), [proxy, &mme]() {
                    if (!mme.attaches.empty())
                    {
                        _exit(32);
                    }
                    if (!mme.sgwGtpcRx.empty())
                    {
                        _exit(33);
                    }
                    // Disposing proxy after peer mmeApp disposal must also remain safe.
                    proxy->Dispose();
                });

                Simulator::Stop(MilliSeconds(250));
                Simulator::Run();
            },
            &outcome);

        NS_TEST_EXPECT_MSG_EQ(
            ok,
            true,
            "Scheduled UL S1-AP delivery lambdas must not dereference cached m_realMmeSap "
            "after peer mmeApp disposal ("
                << outcome << ")");
#endif
    }

    /**
     * @brief Sub-test 4: Disposing peer gnbApp while DL S1-AP messages
     *        (InitialContextSetupRequest, PathSwitchRequestAcknowledge, UeContextReleaseCommand)
     *        are in flight must prevent scheduled delivery lambdas from dereferencing freed
     *        m_realGnbSap.
     */
    void VerifyPeerGnbDisposeGuardsInFlightDownlinkDeliveries()
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
        std::string outcome;
        const bool ok = RunsWithoutCrash(
            []() {
                Config::Reset();
                constexpr uint16_t kCellId = 1;
                constexpr uint64_t kImsi0 = 401;
                constexpr uint16_t kRnti0 = 41;

                S1apLifetimeRecordingS1SapUser rrcUser;
                S1apLifetimeTestGuard guard;
                MmeS11Bundle mme;
                BuildMmeS11Bundle(guard, mme, "10.10.4.0", {kImsi0});
                Ptr<NrEpcGnbApplication> gnbApp =
                    BuildGnbApp(guard, rrcUser, kCellId, Ipv4Address("10.20.0.4"), mme.mmeApp);

                Ptr<NrNtnS1apDelayProxy> proxy = CreateObject<NrNtnS1apDelayProxy>();
                proxy->SetFixedOneWayDelay(MilliSeconds(0));
                proxy->Install(kCellId,
                               gnbApp,
                               mme.mmeApp,
                               NrNtnS1apDelayProxy::DelayProviderCallback());
                guard.proxies.push_back(proxy);

                std::vector<std::vector<uint8_t>> heapSpray;

                // Establish active UE context at both gnbApp and mmeApp at t = 0 ms.
                Simulator::Schedule(MilliSeconds(0), [gnbApp]() {
                    gnbApp->GetS1SapProvider()->InitialUeMessage(kImsi0, kRnti0);
                });

                // Queue InitialContextSetupRequest and PathSwitchRequestAcknowledge in flight.
                Simulator::Schedule(MilliSeconds(10), [proxy, &mme]() {
                    if (mme.attaches.size() != 1u)
                    {
                        _exit(40);
                    }
                    proxy->SetFixedOneWayDelay(MilliSeconds(100));
                    SendCreateSessionResponse(mme, kImsi0, 1, 4001);
                    SendModifyFlowResponse(mme, kImsi0);
                });

                // Queue UeContextReleaseCommand after the S11-triggered DL messages are queued.
                Simulator::Schedule(MilliSeconds(15), [&mme]() {
                    mme.mmeApp->CancelLocation(kImsi0);
                });

                Simulator::Schedule(MilliSeconds(20), [proxy]() {
                    if (proxy->GetDownlinkS1apCount() != 3u)
                    {
                        _exit(41);
                    }
                });

                // Dispose peer gnbApp while all three DL deliveries are still in flight.
                Simulator::Schedule(MilliSeconds(50), [gnbApp, &heapSpray]() {
                    gnbApp->Dispose();
                    ChurnSmallHeapSlots(heapSpray);
                });

                // After t = 115 ms, none of the three DL lambdas may dereference m_realGnbSap.
                Simulator::Schedule(MilliSeconds(200), [proxy, &rrcUser]() {
                    if (!rrcUser.icsRecords.empty() || !rrcUser.drbRecords.empty() ||
                        !rrcUser.psrAckRecords.empty() || !rrcUser.releaseCmdRecords.empty())
                    {
                        _exit(42);
                    }
                    // Disposing proxy after peer gnbApp disposal must also remain safe.
                    proxy->Dispose();
                });

                Simulator::Stop(MilliSeconds(250));
                Simulator::Run();
            },
            &outcome);

        NS_TEST_EXPECT_MSG_EQ(
            ok,
            true,
            "Scheduled DL S1-AP delivery lambdas must not dereference cached m_realGnbSap "
            "after peer gnbApp disposal ("
                << outcome << ")");
#endif
    }

    /**
     * @brief Sub-test 5: Multiple NrNtnS1apDelayProxy instances sharing a single MME
     *        (multi-satellite regenerative NTN) must install without aggregation conflicts,
     *        restore one gNB independently on proxy disposal without disrupting the sibling
     *        proxy, and safely guard all remaining proxies if the shared MME is disposed.
     */
    void VerifyMultiProxySharedMmeLifecycle()
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
        std::string outcome;
        const bool ok = RunsWithoutCrash(
            []() {
                Config::Reset();
                constexpr uint16_t kCell1 = 1;
                constexpr uint16_t kCell2 = 2;
                constexpr uint64_t kImsi1 = 501;
                constexpr uint64_t kImsi2 = 502;
                constexpr uint64_t kImsi3 = 503;

                S1apLifetimeRecordingS1SapUser rrcUser1;
                S1apLifetimeRecordingS1SapUser rrcUser2;
                S1apLifetimeTestGuard guard;
                MmeS11Bundle mme;
                BuildMmeS11Bundle(guard, mme, "10.10.5.0", {kImsi1, kImsi2, kImsi3});
                Ptr<NrEpcGnbApplication> gnb1 =
                    BuildGnbApp(guard, rrcUser1, kCell1, Ipv4Address("10.20.0.11"), mme.mmeApp);
                Ptr<NrEpcGnbApplication> gnb2 =
                    BuildGnbApp(guard, rrcUser2, kCell2, Ipv4Address("10.20.0.12"), mme.mmeApp);

                Ptr<NrNtnS1apDelayProxy> proxy1 = CreateObject<NrNtnS1apDelayProxy>();
                proxy1->SetFixedOneWayDelay(MilliSeconds(50));
                proxy1->Install(kCell1,
                                gnb1,
                                mme.mmeApp,
                                NrNtnS1apDelayProxy::DelayProviderCallback());
                guard.proxies.push_back(proxy1);

                Ptr<NrNtnS1apDelayProxy> proxy2 = CreateObject<NrNtnS1apDelayProxy>();
                proxy2->SetFixedOneWayDelay(MilliSeconds(80));
                proxy2->Install(kCell2,
                                gnb2,
                                mme.mmeApp,
                                NrNtnS1apDelayProxy::DelayProviderCallback());
                guard.proxies.push_back(proxy2);

                std::vector<std::vector<uint8_t>> heapSpray;

                // Dispose proxy1 only: cell 1 must fall back to 0 ms direct SAPs while cell 2
                // keeps 80 ms proxied delay through proxy2.
                Simulator::Schedule(MilliSeconds(10), [proxy1, &heapSpray]() {
                    proxy1->Dispose();
                    ChurnSmallHeapSlots(heapSpray);
                });
                Simulator::Schedule(MilliSeconds(20), [gnb1, gnb2, &mme, &rrcUser1]() {
                    gnb1->GetS1SapProvider()->InitialUeMessage(kImsi1, 51);
                    if (mme.attaches.size() != 1u || mme.attaches[0].imsi != kImsi1 ||
                        mme.attaches[0].at != MilliSeconds(20))
                    {
                        _exit(50);
                    }
                    mme.mmeApp->CancelLocation(kImsi1);
                    if (rrcUser1.releaseCmdRecords.size() != 1u ||
                        rrcUser1.releaseCmdRecords[0].at != MilliSeconds(20))
                    {
                        _exit(51);
                    }
                    // Cell 2 UL must still be delayed by 80 ms via proxy2 (arrives at 100 ms).
                    gnb2->GetS1SapProvider()->InitialUeMessage(kImsi2, 52);
                    if (mme.attaches.size() != 1u)
                    {
                        _exit(52);
                    }
                });
                Simulator::Schedule(MilliSeconds(110), [&mme]() {
                    if (mme.attaches.size() != 2u || mme.attaches[1].imsi != kImsi2 ||
                        mme.attaches[1].at != MilliSeconds(100))
                    {
                        _exit(53);
                    }
                    mme.mmeApp->CancelLocation(kImsi2);
                });
                Simulator::Schedule(MilliSeconds(200), [gnb2, &mme, &rrcUser2]() {
                    if (rrcUser2.releaseCmdRecords.size() != 1u ||
                        rrcUser2.releaseCmdRecords[0].imsi != kImsi2 ||
                        rrcUser2.releaseCmdRecords[0].at != MilliSeconds(190))
                    {
                        _exit(54);
                    }
                    mme.attaches.clear();
                    gnb2->GetS1SapProvider()->InitialUeMessage(kImsi3, 53);
                });

                // Dispose shared MME while proxy2 has an in-flight UL message due at 280 ms.
                Simulator::Schedule(MilliSeconds(230), [&mme, &heapSpray]() {
                    mme.mmeApp->Dispose();
                    ChurnSmallHeapSlots(heapSpray);
                });
                Simulator::Schedule(MilliSeconds(320), [proxy2, &mme]() {
                    if (!mme.attaches.empty())
                    {
                        _exit(55);
                    }
                    proxy2->Dispose();
                });

                Simulator::Stop(MilliSeconds(350));
                Simulator::Run();
            },
            &outcome);

        NS_TEST_EXPECT_MSG_EQ(
            ok,
            true,
            "Multiple NrNtnS1apDelayProxy instances sharing one MME must install, dispose "
            "independently, and guard shared MME disposal safely ("
                << outcome << ")");
#endif
    }

    /**
     * @brief Sub-test 6: Re-calling Install() on an active proxy (onto different peers, onto the
     *        same peers, or onto the same MME with a different cellId/gNB) must cancel in-flight
     *        events and restore prior peers' real SAPs before deleting the old proxy SAPs.
     */
    void VerifyReinstallCancelsInFlightAndDetachesPriorPeers()
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
        // Part A: Re-Install onto a completely different (gnbApp2, mmeApp2) peer pair.
        {
            std::string outcome;
            const bool ok = RunsWithoutCrash(
                []() {
                    Config::Reset();
                    constexpr uint16_t kCell1 = 1;
                    constexpr uint16_t kCell2 = 2;
                    constexpr uint64_t kImsi1a = 601;
                    constexpr uint64_t kImsi1b = 602;
                    constexpr uint64_t kImsi1c = 603;
                    constexpr uint64_t kImsi2 = 604;

                    S1apLifetimeRecordingS1SapUser rrcUser1;
                    S1apLifetimeRecordingS1SapUser rrcUser2;
                    S1apLifetimeTestGuard guard;
                    MmeS11Bundle mme1;
                    MmeS11Bundle mme2;
                    BuildMmeS11Bundle(guard, mme1, "10.10.6.0", {kImsi1a, kImsi1b, kImsi1c});
                    BuildMmeS11Bundle(guard, mme2, "10.10.7.0", {kImsi1b, kImsi2});
                    Ptr<NrEpcGnbApplication> gnb1 = BuildGnbApp(guard,
                                                                rrcUser1,
                                                                kCell1,
                                                                Ipv4Address("10.20.0.21"),
                                                                mme1.mmeApp);
                    Ptr<NrEpcGnbApplication> gnb2 = BuildGnbApp(guard,
                                                                rrcUser2,
                                                                kCell2,
                                                                Ipv4Address("10.20.0.22"),
                                                                mme2.mmeApp);

                    Ptr<NrNtnS1apDelayProxy> proxy = CreateObject<NrNtnS1apDelayProxy>();
                    proxy->SetFixedOneWayDelay(MilliSeconds(0));
                    proxy->Install(kCell1,
                                   gnb1,
                                   mme1.mmeApp,
                                   NrNtnS1apDelayProxy::DelayProviderCallback());
                    guard.proxies.push_back(proxy);

                    std::vector<std::vector<uint8_t>> heapSpray;

                    // Pre-attach kImsi1a on pair 1 so CancelLocation can trigger DL on pair 1.
                    Simulator::Schedule(MilliSeconds(0), [gnb1]() {
                        gnb1->GetS1SapProvider()->InitialUeMessage(kImsi1a, 61);
                    });

                    // Put both UL and DL messages in flight on pair 1 (due at t = 110 ms).
                    Simulator::Schedule(MilliSeconds(10), [proxy, gnb1, &mme1]() {
                        if (mme1.attaches.size() != 1u)
                        {
                            _exit(60);
                        }
                        mme1.attaches.clear();
                        proxy->SetFixedOneWayDelay(MilliSeconds(100));
                        gnb1->GetS1SapProvider()->InitialUeMessage(kImsi1b, 62);
                        mme1.mmeApp->CancelLocation(kImsi1a);
                    });

                    // Re-Install onto pair 2 while pair 1 messages are still in flight.
                    Simulator::Schedule(MilliSeconds(40), [proxy, gnb2, &mme2, &heapSpray]() {
                        proxy->SetFixedOneWayDelay(MilliSeconds(60));
                        proxy->Install(kCell2,
                                       gnb2,
                                       mme2.mmeApp,
                                       NrNtnS1apDelayProxy::DelayProviderCallback());
                        ChurnSmallHeapSlots(heapSpray);
                    });

                    // Past t = 110 ms: pair 1's cancelled in-flight messages must not hit pair 1
                    // or leak into pair 2.
                    Simulator::Schedule(MilliSeconds(150),
                                        [&mme1, &mme2, &rrcUser1, &rrcUser2]() {
                                            if (!mme1.attaches.empty() || !mme2.attaches.empty())
                                            {
                                                _exit(61);
                                            }
                                            if (!rrcUser1.releaseCmdRecords.empty() ||
                                                !rrcUser2.releaseCmdRecords.empty())
                                            {
                                                _exit(62);
                                            }
                                        });

                    // Prior pair 1 must have restored real SAPs (direct 0 ms UL and DL, no UAF).
                    Simulator::Schedule(MilliSeconds(160), [gnb1, &mme1, &rrcUser1]() {
                        gnb1->GetS1SapProvider()->InitialUeMessage(kImsi1c, 63);
                        if (mme1.attaches.size() != 1u || mme1.attaches[0].imsi != kImsi1c ||
                            mme1.attaches[0].at != MilliSeconds(160))
                        {
                            _exit(63);
                        }
                        mme1.mmeApp->CancelLocation(kImsi1c);
                        if (rrcUser1.releaseCmdRecords.size() != 1u ||
                            rrcUser1.releaseCmdRecords[0].imsi != kImsi1c ||
                            rrcUser1.releaseCmdRecords[0].at != MilliSeconds(160))
                        {
                            _exit(64);
                        }
                    });

                    // New pair 2 must be proxied with 60 ms UL and DL delay.
                    Simulator::Schedule(MilliSeconds(180), [gnb2, &mme2]() {
                        gnb2->GetS1SapProvider()->InitialUeMessage(kImsi2, 64);
                        if (!mme2.attaches.empty())
                        {
                            _exit(65);
                        }
                    });
                    Simulator::Schedule(MilliSeconds(250), [&mme2]() {
                        if (mme2.attaches.size() != 1u || mme2.attaches[0].imsi != kImsi2 ||
                            mme2.attaches[0].at != MilliSeconds(240))
                        {
                            _exit(66);
                        }
                        mme2.mmeApp->CancelLocation(kImsi2);
                    });
                    Simulator::Schedule(MilliSeconds(330), [&rrcUser2]() {
                        if (rrcUser2.releaseCmdRecords.size() != 1u ||
                            rrcUser2.releaseCmdRecords[0].imsi != kImsi2 ||
                            rrcUser2.releaseCmdRecords[0].at != MilliSeconds(310))
                        {
                            _exit(67);
                        }
                    });

                    Simulator::Stop(MilliSeconds(360));
                    Simulator::Run();
                },
                &outcome);

            NS_TEST_EXPECT_MSG_EQ(
                ok,
                true,
                "Re-calling Install() onto different peers must cancel prior in-flight events "
                "and restore prior peers' real SAPs without heap UAF ("
                    << outcome << ")");
        }

        // Part B: Re-Install onto the same peers, then onto the same MME with a different cellId.
        {
            std::string outcome;
            const bool ok = RunsWithoutCrash(
                []() {
                    Config::Reset();
                    constexpr uint16_t kCell1 = 1;
                    constexpr uint16_t kCell2 = 2;
                    constexpr uint64_t kImsi1 = 701;
                    constexpr uint64_t kImsi2 = 702;
                    constexpr uint64_t kImsi3 = 703;
                    constexpr uint64_t kImsi4 = 704;

                    S1apLifetimeRecordingS1SapUser rrcUser1;
                    S1apLifetimeRecordingS1SapUser rrcUser2;
                    S1apLifetimeTestGuard guard;
                    MmeS11Bundle mme;
                    BuildMmeS11Bundle(guard, mme, "10.10.8.0", {kImsi1, kImsi2, kImsi3, kImsi4});
                    Ptr<NrEpcGnbApplication> gnb1 = BuildGnbApp(guard,
                                                                rrcUser1,
                                                                kCell1,
                                                                Ipv4Address("10.20.0.31"),
                                                                mme.mmeApp);
                    Ptr<NrEpcGnbApplication> gnb2 = BuildGnbApp(guard,
                                                                rrcUser2,
                                                                kCell2,
                                                                Ipv4Address("10.20.0.32"),
                                                                mme.mmeApp);

                    Ptr<NrNtnS1apDelayProxy> proxy = CreateObject<NrNtnS1apDelayProxy>();
                    proxy->SetFixedOneWayDelay(MilliSeconds(100));
                    proxy->Install(kCell1,
                                   gnb1,
                                   mme.mmeApp,
                                   NrNtnS1apDelayProxy::DelayProviderCallback());
                    guard.proxies.push_back(proxy);

                    std::vector<std::vector<uint8_t>> heapSpray;
                    Time cbDelay = MilliSeconds(30);

                    // Put kImsi1 in flight on (kCell1, gnb1, mme), due at t = 100 ms.
                    Simulator::Schedule(MilliSeconds(0), [gnb1]() {
                        gnb1->GetS1SapProvider()->InitialUeMessage(kImsi1, 71);
                    });

                    // Re-Install onto the SAME (kCell1, gnb1, mme) with a 30 ms callback.
                    Simulator::Schedule(MilliSeconds(40),
                                        [proxy, gnb1, &mme, &cbDelay, &heapSpray]() {
                                            proxy->Install(
                                                kCell1,
                                                gnb1,
                                                mme.mmeApp,
                                                MakeBoundCallback(
                                                    +[](Time* d) -> Time { return *d; },
                                                    &cbDelay));
                                            ChurnSmallHeapSlots(heapSpray);
                                        });

                    // Verify kImsi1 was cancelled and new traffic uses the 30 ms callback.
                    Simulator::Schedule(MilliSeconds(150), [&mme]() {
                        if (!mme.attaches.empty())
                        {
                            _exit(70);
                        }
                    });
                    Simulator::Schedule(MilliSeconds(160), [gnb1]() {
                        gnb1->GetS1SapProvider()->InitialUeMessage(kImsi2, 72);
                    });
                    Simulator::Schedule(MilliSeconds(200), [&mme]() {
                        if (mme.attaches.size() != 1u || mme.attaches[0].imsi != kImsi2 ||
                            mme.attaches[0].at != MilliSeconds(190))
                        {
                            _exit(71);
                        }
                        mme.mmeApp->CancelLocation(kImsi2);
                    });
                    Simulator::Schedule(MilliSeconds(240), [&rrcUser1]() {
                        if (rrcUser1.releaseCmdRecords.size() != 1u ||
                            rrcUser1.releaseCmdRecords[0].imsi != kImsi2 ||
                            rrcUser1.releaseCmdRecords[0].at != MilliSeconds(230))
                        {
                            _exit(72);
                        }
                    });

                    // Re-Install onto SAME mme with DIFFERENT (kCell2, gnb2) and 40 ms delay.
                    Simulator::Schedule(MilliSeconds(280),
                                        [proxy, gnb2, &mme, &cbDelay, &heapSpray]() {
                                            cbDelay = MilliSeconds(40);
                                            proxy->Install(
                                                kCell2,
                                                gnb2,
                                                mme.mmeApp,
                                                MakeBoundCallback(
                                                    +[](Time* d) -> Time { return *d; },
                                                    &cbDelay));
                                            ChurnSmallHeapSlots(heapSpray);
                                        });

                    // Prior cell 1 on the shared MME must now use direct 0 ms SAPs without UAF.
                    Simulator::Schedule(MilliSeconds(290), [gnb1, &mme, &rrcUser1]() {
                        gnb1->GetS1SapProvider()->InitialUeMessage(kImsi3, 73);
                        if (mme.attaches.size() != 2u || mme.attaches.back().imsi != kImsi3 ||
                            mme.attaches.back().at != MilliSeconds(290))
                        {
                            _exit(73);
                        }
                        mme.mmeApp->CancelLocation(kImsi3);
                        if (rrcUser1.releaseCmdRecords.size() != 2u ||
                            rrcUser1.releaseCmdRecords.back().imsi != kImsi3 ||
                            rrcUser1.releaseCmdRecords.back().at != MilliSeconds(290))
                        {
                            _exit(74);
                        }
                    });

                    // New cell 2 must be proxied with 40 ms UL and DL delay.
                    Simulator::Schedule(MilliSeconds(300), [gnb2]() {
                        gnb2->GetS1SapProvider()->InitialUeMessage(kImsi4, 74);
                    });
                    Simulator::Schedule(MilliSeconds(350), [&mme]() {
                        if (mme.attaches.size() != 3u || mme.attaches.back().imsi != kImsi4 ||
                            mme.attaches.back().at != MilliSeconds(340))
                        {
                            _exit(75);
                        }
                        mme.mmeApp->CancelLocation(kImsi4);
                    });
                    Simulator::Schedule(MilliSeconds(400), [&rrcUser2]() {
                        if (rrcUser2.releaseCmdRecords.size() != 1u ||
                            rrcUser2.releaseCmdRecords[0].imsi != kImsi4 ||
                            rrcUser2.releaseCmdRecords[0].at != MilliSeconds(390))
                        {
                            _exit(76);
                        }
                    });

                    Simulator::Stop(MilliSeconds(430));
                    Simulator::Run();
                },
                &outcome);

            NS_TEST_EXPECT_MSG_EQ(
                ok,
                true,
                "Re-calling Install() onto the same peers or onto the same MME with a new "
                "cellId must cancel in-flight events and restore the old cell's real SAP "
                "without heap UAF ("
                    << outcome << ")");
        }
#endif
    }

    void DoRun() override
    {
        VerifyDoDisposeRestoresRealSapsUplinkAndDownlink();
        VerifyDestructorRestoresRealSapsWithoutDispose();
        VerifyPeerMmeDisposeGuardsInFlightUplinkDeliveries();
        VerifyPeerGnbDisposeGuardsInFlightDownlinkDeliveries();
        VerifyMultiProxySharedMmeLifecycle();
        VerifyReinstallCancelsInFlightAndDetachesPriorPeers();
    }
};

/**
 * @ingroup nr-test
 * @brief Verify NrNtnHelper::InstallScenario() honors explicit m_islSatsPerPlane from
 *        SetEnableIsl(bool, numPlanes, satsPerPlane) and prevents AerospaceIslTopology::
 *        BuildWalkerMesh() aborts when nSats is not divisible by numPlanes or when the
 *        requested Walker grid exceeds nSats (3GPP TR 38.821 Sec. 5.2).
 */
class NrNtnHelperIslWalkerTopologyTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnHelperIslWalkerTopologyTestCase()
        : TestCase("NrNtnHelper honors m_islSatsPerPlane and prevents BuildWalkerMesh abort")
    {
    }

  private:
    /**
     * @brief RAII guard destroying ns-3 simulator state and resetting Config defaults on exit.
     */
    struct IslWalkerCleanupGuard
    {
        /**
         * @brief Destroy simulator state and restore Config defaults.
         */
        ~IslWalkerCleanupGuard()
        {
            Simulator::Destroy();
            Config::Reset();
        }
    };

    /**
     * @brief Canonical undirected ISL edge key for exact Walker topology comparison.
     */
    struct IslEdgeKey
    {
        uint32_t satA{0};         ///< Lower satellite node index
        uint32_t satB{0};         ///< Higher satellite node index
        bool isInterPlane{false}; ///< True for inter-plane link, false for intra-plane link

        /**
         * @brief Strict weak ordering for std::set membership checks.
         *
         * @param other Edge key to compare against.
         * @return True if this edge orders before @p other.
         */
        bool operator<(const IslEdgeKey& other) const
        {
            if (satA != other.satA)
            {
                return satA < other.satA;
            }
            if (satB != other.satB)
            {
                return satB < other.satB;
            }
            return isInterPlane < other.isInterPlane;
        }

        /**
         * @brief Equality operator for comparing expected and actual edge sets.
         *
         * @param other Edge key to compare against.
         * @return True if endpoints and link classification match.
         */
        bool operator==(const IslEdgeKey& other) const
        {
            return satA == other.satA && satB == other.satB && isInterPlane == other.isInterPlane;
        }
    };

    /**
     * @brief Compute the exact undirected ISL edge set generated by
     *        AerospaceIslTopology::BuildWalkerMesh(numPlanes, satsPerPlane, false).
     *
     * @param numPlanes Number of Walker orbital planes.
     * @param satsPerPlane Number of satellites per orbital plane.
     * @return Expected canonical edge set.
     */
    static std::set<IslEdgeKey> ExpectedWalkerEdges(uint32_t numPlanes, uint32_t satsPerPlane)
    {
        std::set<IslEdgeKey> expected;
        for (uint32_t p = 0; p < numPlanes; ++p)
        {
            for (uint32_t s = 0; s < satsPerPlane; ++s)
            {
                const uint32_t idx = p * satsPerPlane + s;
                if (satsPerPlane > 1)
                {
                    const uint32_t nextInPlane = p * satsPerPlane + ((s + 1) % satsPerPlane);
                    if (s + 1 < satsPerPlane || satsPerPlane > 2)
                    {
                        expected.insert(
                            {std::min(idx, nextInPlane), std::max(idx, nextInPlane), false});
                    }
                }
                if (p + 1 < numPlanes)
                {
                    const uint32_t adjPlane = (p + 1) * satsPerPlane + s;
                    expected.insert({std::min(idx, adjPlane), std::max(idx, adjPlane), true});
                }
            }
        }
        return expected;
    }

    /**
     * @brief Verify every ISL link agrees with the satellites' SGP4 orbital plane assignment.
     *
     * Intra-plane links must connect satellites sharing RAAN with distinct mean anomaly;
     * inter-plane links must connect satellites in distinct RAAN planes with matching mean anomaly.
     *
     * @param tag Diagnostic prefix identifying the sub-test case.
     * @param satNodes Satellite node container.
     * @param islTopology Built ISL topology to validate.
     * @param err Stream collecting any failure diagnostics.
     */
    static void CheckLinksMatchSgp4Planes(const std::string& tag,
                                          const NodeContainer& satNodes,
                                          Ptr<const AerospaceIslTopology> islTopology,
                                          std::ostringstream& err)
    {
        constexpr double kAngleTolRad = 1e-6;
        for (const auto& link : islTopology->GetLinks())
        {
            if (link.satA >= satNodes.GetN() || link.satB >= satNodes.GetN() ||
                link.satA == link.satB)
            {
                err << tag << "invalid ISL endpoints (" << link.satA << ", " << link.satB
                    << ") for nSats=" << satNodes.GetN() << "; ";
                continue;
            }
            Ptr<AerospaceSgp4MobilityModel> mobA = DynamicCast<AerospaceSgp4MobilityModel>(
                satNodes.Get(link.satA)->GetObject<MobilityModel>());
            Ptr<AerospaceSgp4MobilityModel> mobB = DynamicCast<AerospaceSgp4MobilityModel>(
                satNodes.Get(link.satB)->GetObject<MobilityModel>());
            if (!mobA || !mobB)
            {
                err << tag << "expected AerospaceSgp4MobilityModel on ISL endpoints (" << link.satA
                    << ", " << link.satB << "); ";
                continue;
            }
            const auto& elemA = mobA->GetOrbitalElements();
            const auto& elemB = mobB->GetOrbitalElements();
            const double raanDiff = std::abs(elemA.raanRad - elemB.raanRad);
            const double anomDiff = std::abs(elemA.meanAnomalyRad - elemB.meanAnomalyRad);
            if (link.isInterPlane)
            {
                if (raanDiff <= kAngleTolRad)
                {
                    err << tag << "inter-plane ISL (" << link.satA << ", " << link.satB
                        << ") connects satellites with identical RAAN (" << elemA.raanRad
                        << " rad); ";
                }
                if (anomDiff > kAngleTolRad)
                {
                    err << tag << "inter-plane ISL (" << link.satA << ", " << link.satB
                        << ") connects mismatched anomaly slots (" << elemA.meanAnomalyRad
                        << " vs " << elemB.meanAnomalyRad << " rad); ";
                }
            }
            else
            {
                if (raanDiff > kAngleTolRad)
                {
                    err << tag << "intra-plane ISL (" << link.satA << ", " << link.satB
                        << ") connects satellites in different RAAN planes (" << elemA.raanRad
                        << " vs " << elemB.raanRad << " rad); ";
                }
                if (anomDiff <= kAngleTolRad)
                {
                    err << tag << "intra-plane ISL (" << link.satA << ", " << link.satB
                        << ") connects satellites with identical mean anomaly ("
                        << elemA.meanAnomalyRad << " rad); ";
                }
            }
        }
    }

    /**
     * @brief Validate that @p islTopology matches the exact Walker mesh for
     *        (@p expectedPlanes x @p expectedSatsPerPlane), all mesh links are active, SGP4 planes
     *        match link classifications, and satellites outside the mesh remain unlinked.
     *
     * @param tag Diagnostic prefix identifying the sub-test case.
     * @param satNodes Satellite node container.
     * @param islTopology Installed ISL topology.
     * @param expectedPlanes Expected Walker plane count.
     * @param expectedSatsPerPlane Expected Walker satellites per plane.
     * @param err Stream collecting any failure diagnostics.
     */
    static void CheckExactWalkerMesh(const std::string& tag,
                                     const NodeContainer& satNodes,
                                     Ptr<const AerospaceIslTopology> islTopology,
                                     uint32_t expectedPlanes,
                                     uint32_t expectedSatsPerPlane,
                                     std::ostringstream& err)
    {
        if (!islTopology)
        {
            err << tag << "res.islTopology must be non-null; ";
            return;
        }

        const auto expectedEdges = ExpectedWalkerEdges(expectedPlanes, expectedSatsPerPlane);
        const auto& links = islTopology->GetLinks();
        if (links.size() != expectedEdges.size())
        {
            err << tag << "expected " << expectedEdges.size() << " ISL links for Walker("
                << expectedPlanes << "x" << expectedSatsPerPlane << "), got " << links.size()
                << "; ";
        }

        std::set<IslEdgeKey> actualEdges;
        uint32_t activeCount = 0;
        for (const auto& link : links)
        {
            if (link.satA >= satNodes.GetN() || link.satB >= satNodes.GetN() ||
                link.satA == link.satB)
            {
                err << tag << "invalid ISL endpoints (" << link.satA << ", " << link.satB << "); ";
                continue;
            }
            actualEdges.insert(
                {std::min(link.satA, link.satB), std::max(link.satA, link.satB), link.isInterPlane});
            if (link.isActive)
            {
                ++activeCount;
            }
            if (link.lastRangeM <= 0.0 || link.lastDelay <= Time(0))
            {
                err << tag << "ISL (" << link.satA << ", " << link.satB
                    << ") has non-positive range/delay; ";
            }
        }

        if (actualEdges != expectedEdges)
        {
            err << tag << "ISL edge set mismatch for Walker(" << expectedPlanes << "x"
                << expectedSatsPerPlane << "); ";
        }
        if (islTopology->GetActiveLinkCount() != expectedEdges.size() ||
            activeCount != expectedEdges.size())
        {
            err << tag << "expected " << expectedEdges.size() << " active ISL links, got "
                << islTopology->GetActiveLinkCount() << "; ";
        }

        CheckLinksMatchSgp4Planes(tag, satNodes, islTopology, err);

        const uint32_t meshSats = expectedPlanes * expectedSatsPerPlane;
        if (meshSats > 1)
        {
            const auto path = islTopology->ComputeShortestPath(0, meshSats - 1);
            if (!path.reachable || path.hops.size() < 2 || path.totalDelay <= Time(0))
            {
                err << tag << "expected reachable ISL path from sat 0 to sat " << (meshSats - 1)
                    << "; ";
            }
        }

        for (uint32_t extra = meshSats; extra < satNodes.GetN(); ++extra)
        {
            const auto extraPath = islTopology->ComputeShortestPath(0, extra);
            if (extraPath.reachable)
            {
                err << tag << "satellite " << extra << " outside Walker(" << expectedPlanes << "x"
                    << expectedSatsPerPlane << ") must not be linked into the ISL mesh; ";
            }
        }
    }

    /**
     * @brief Run @p fn inside a forked child process (when POSIX fork is available) so any
     *        NS_ABORT_MSG_IF abort in unfixed code is reported as a clean test failure with
     *        exit code 1 rather than crashing test-runner with SIGABRT.
     *
     * @param tag Failure diagnostic prefix.
     * @param fn Sub-test function writing failure diagnostics to its output stream.
     */
    void RunIsolatedSubtest(const std::string& tag,
                            const std::function<void(std::ostringstream&)>& fn)
    {
#ifdef NR_NTN_S1AP_TEST_HAS_FORK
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
            {
                IslWalkerCleanupGuard guard;
                fn(err);
            }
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
                                  tag << "terminated by signal " << WTERMSIG(status)
                                      << " (NrNtnHelper::InstallScenario must honor "
                                         "m_islSatsPerPlane and clamp Walker dimensions without "
                                         "triggering BuildWalkerMesh NS_ABORT_MSG_IF)");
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
        {
            IslWalkerCleanupGuard guard;
            fn(err);
        }
        NS_TEST_EXPECT_MSG_EQ(err.str().empty(), true, tag << err.str());
#endif
    }

    /**
     * @brief Install a LEO-600 regenerative scenario with ISL configured via SetEnableIsl().
     *
     * @param nSats Number of satellite nodes to create.
     * @param reqPlanes Planes argument passed to SetEnableIsl().
     * @param reqSatsPerPlane Satellites-per-plane argument passed to SetEnableIsl().
     * @param attachUes Whether InstallScenario() attaches UEs.
     * @return Scenario result bundle.
     */
    static NrNtnScenarioResult InstallIslScenario(uint32_t nSats,
                                                  uint32_t reqPlanes,
                                                  uint32_t reqSatsPerPlane,
                                                  bool attachUes)
    {
        Config::Reset();
        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(nSats);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetEnableIsl(true, reqPlanes, reqSatsPerPlane);

        return helper->InstallScenario(satNodes, ueNodes, NodeContainer(), attachUes);
    }

    /**
     * @brief Sub-test 1: Non-divisible nSats % nPlanes != 0 with explicit feasible
     *        m_islSatsPerPlane (nPlanes * m_islSatsPerPlane <= nSats) must neither abort in
     *        BuildWalkerMesh() nor ignore m_islSatsPerPlane.
     */
    void VerifyNonDivisibleFeasibleExplicitSatsPerPlaneDoesNotAbort()
    {
        // Case 1A: 3 satellites, SetEnableIsl(true, 2, 1) -> exact 2x1 Walker mesh (1 inter link).
        RunIsolatedSubtest("[NonDivisible-3sats-2x1] ", [](std::ostringstream& err) {
            NrNtnScenarioResult res = InstallIslScenario(3, 2, 1, true);
            CheckExactWalkerMesh("[NonDivisible-3sats-2x1] ",
                                 res.satNodes,
                                 res.islTopology,
                                 2,
                                 1,
                                 err);
        });

        // Case 1B: 5 satellites, SetEnableIsl(true, 2, 2) -> exact 2x2 Walker mesh (4 links).
        RunIsolatedSubtest("[NonDivisible-5sats-2x2] ", [](std::ostringstream& err) {
            NrNtnScenarioResult res = InstallIslScenario(5, 2, 2, false);
            CheckExactWalkerMesh("[NonDivisible-5sats-2x2] ",
                                 res.satNodes,
                                 res.islTopology,
                                 2,
                                 2,
                                 err);
            if (res.islTopology)
            {
                const auto path03 = res.islTopology->ComputeShortestPath(0, 3);
                if (!path03.reachable || path03.hops.size() != 3u)
                {
                    err << "[NonDivisible-5sats-2x2] expected 2-hop (3-node) path 0->3 across "
                           "2x2 Walker mesh; ";
                }
            }
        });
    }

    /**
     * @brief Sub-test 2: Oversized Walker grid requests (m_islPlanes * m_islSatsPerPlane > nSats),
     *        both when nSats % nPlanes != 0 and when divisible, must clamp safely without
     *        aborting in AerospaceIslTopology::BuildWalkerMesh().
     */
    void VerifyOversizedWalkerRequestClampsWithoutAbort()
    {
        struct OversizedCase
        {
            const char* tag;
            uint32_t nSats;
            uint32_t reqPlanes;
            uint32_t reqSatsPerPlane;
            uint32_t minExpectedLinks;
            uint32_t reachableDstSat;
        };

        const OversizedCase cases[] = {
            {"[Oversized-3sats-2x2] ", 3, 2, 2, 1, 1},
            {"[Oversized-5sats-2x3] ", 5, 2, 3, 3, 1},
            {"[Oversized-5sats-3x2] ", 5, 3, 2, 2, 2},
            {"[Oversized-4sats-2x4] ", 4, 2, 4, 4, 3},
        };

        for (const auto& c : cases)
        {
            RunIsolatedSubtest(c.tag, [c](std::ostringstream& err) {
                NrNtnScenarioResult res =
                    InstallIslScenario(c.nSats, c.reqPlanes, c.reqSatsPerPlane, false);
                if (!res.islTopology)
                {
                    err << c.tag << "res.islTopology must be non-null after clamping; ";
                    return;
                }
                const auto& links = res.islTopology->GetLinks();
                if (links.size() < c.minExpectedLinks)
                {
                    err << c.tag << "expected at least " << c.minExpectedLinks
                        << " clamped ISL links, got " << links.size() << "; ";
                }
                if (res.islTopology->GetActiveLinkCount() < c.minExpectedLinks)
                {
                    err << c.tag << "expected at least " << c.minExpectedLinks
                        << " active ISL links, got " << res.islTopology->GetActiveLinkCount()
                        << "; ";
                }
                CheckLinksMatchSgp4Planes(c.tag, res.satNodes, res.islTopology, err);

                const auto path = res.islTopology->ComputeShortestPath(0, c.reachableDstSat);
                if (!path.reachable || path.hops.size() < 2 || path.totalDelay <= Time(0))
                {
                    err << c.tag << "expected reachable clamped ISL path 0->" << c.reachableDstSat
                        << "; ";
                }
            });
        }
    }

    /**
     * @brief Sub-test 3: Even when nSats is divisible by numPlanes, an explicit
     *        m_islSatsPerPlane smaller than nSats / numPlanes must be honored by both SGP4
     *        Walker orbit placement and AerospaceIslTopology::BuildWalkerMesh().
     */
    void VerifyDivisibleExplicitSmallerSatsPerPlaneIsHonored()
    {
        // Case 3A: 6 satellites, SetEnableIsl(true, 2, 2) (6 % 2 == 0, explicit 2 < 6/2 = 3).
        {
            IslWalkerCleanupGuard guard;
            NrNtnScenarioResult res = InstallIslScenario(6, 2, 2, true);
            std::ostringstream err;
            CheckExactWalkerMesh("[Divisible-6sats-2x2] ",
                                 res.satNodes,
                                 res.islTopology,
                                 2,
                                 2,
                                 err);
            NS_TEST_EXPECT_MSG_EQ(err.str().empty(), true, err.str());
        }

        // Case 3B: 4 satellites, SetEnableIsl(true, 2, 1) (4 % 2 == 0, explicit 1 < 4/2 = 2).
        {
            IslWalkerCleanupGuard guard;
            NrNtnScenarioResult res = InstallIslScenario(4, 2, 1, false);
            std::ostringstream err;
            CheckExactWalkerMesh("[Divisible-4sats-2x1] ",
                                 res.satNodes,
                                 res.islTopology,
                                 2,
                                 1,
                                 err);
            NS_TEST_EXPECT_MSG_EQ(err.str().empty(), true, err.str());
        }

        // Case 3C: 4 satellites, SetEnableIsl(true, 1, 2) (4 % 1 == 0, explicit 2 < 4/1 = 4).
        {
            IslWalkerCleanupGuard guard;
            NrNtnScenarioResult res = InstallIslScenario(4, 1, 2, false);
            std::ostringstream err;
            CheckExactWalkerMesh("[Divisible-4sats-1x2] ",
                                 res.satNodes,
                                 res.islTopology,
                                 1,
                                 2,
                                 err);
            NS_TEST_EXPECT_MSG_EQ(err.str().empty(), true, err.str());
        }
    }

    /**
     * @brief Sub-test 4: Exact Walker grid (numPlanes * satsPerPlane == nSats) continues to
     *        produce the full Walker mesh across all satellites.
     */
    void VerifyExactWalkerGridPreserved()
    {
        IslWalkerCleanupGuard guard;
        NrNtnScenarioResult res = InstallIslScenario(6, 2, 3, false);
        std::ostringstream err;
        CheckExactWalkerMesh("[Exact-6sats-2x3] ", res.satNodes, res.islTopology, 2, 3, err);
        NS_TEST_EXPECT_MSG_EQ(err.str().empty(), true, err.str());
    }

    /**
     * @brief Sub-test 5: Pre-installed satellite SGP4 mobility models are preserved while
     *        honoring explicit m_islSatsPerPlane on a non-divisible constellation (5 sats, 2x2).
     */
    void VerifyPreInstalledMobilityWithNonDivisibleSubgrid()
    {
        RunIsolatedSubtest("[PreInstalled-5sats-2x2] ", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::ResetNextStreamIndex();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(5);
            std::vector<Ptr<AerospaceSgp4MobilityModel>> originalMobs;
            originalMobs.reserve(5);
            for (uint32_t i = 0; i < 5; ++i)
            {
                Ptr<AerospaceSgp4MobilityModel> mob = CreateObject<AerospaceSgp4MobilityModel>();
                const uint32_t planeIdx = i / 2;
                const uint32_t slotIdx = i % 2;
                mob->SetCircularOrbit(600.0, 53.0, planeIdx * 20.0, slotIdx * 12.0);
                satNodes.Get(i)->AggregateObject(mob);
                originalMobs.push_back(mob);
            }

            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
            helper->SetEnableIsl(true, 2, 2);

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);

            for (uint32_t i = 0; i < 5; ++i)
            {
                if (satNodes.Get(i)->GetObject<MobilityModel>() != originalMobs[i])
                {
                    err << "[PreInstalled-5sats-2x2] pre-installed mobility overwritten on sat "
                        << i << "; ";
                }
            }
            CheckExactWalkerMesh("[PreInstalled-5sats-2x2] ",
                                 res.satNodes,
                                 res.islTopology,
                                 2,
                                 2,
                                 err);
        });
    }

    /**
     * @brief Sub-test 6: Default ISL-disabled multi-satellite scenarios keep all satellites
     *        spaced along plane 0 (unaffected by default m_islSatsPerPlane=1), and single-sat
     *        ISL-enabled scenarios skip mesh construction cleanly.
     */
    void VerifyDisabledIslAndSingleSatDefaults()
    {
        // Case 6A: ISL disabled with 3 satellites must space all 3 satellites in plane 0.
        {
            IslWalkerCleanupGuard guard;
            Config::Reset();
            RngSeedManager::ResetNextStreamIndex();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(3);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            NS_TEST_EXPECT_MSG_EQ(res.islTopology,
                                  nullptr,
                                  "ISL-disabled scenario must not construct AerospaceIslTopology");

            for (uint32_t i = 0; i < 3; ++i)
            {
                Ptr<AerospaceSgp4MobilityModel> mobI = DynamicCast<AerospaceSgp4MobilityModel>(
                    satNodes.Get(i)->GetObject<MobilityModel>());
                NS_TEST_ASSERT_MSG_NE(mobI,
                                      nullptr,
                                      "ISL-disabled scenario must install SGP4 mobility");
                NS_TEST_EXPECT_MSG_EQ_TOL(mobI->GetOrbitalElements().raanRad,
                                          0.0,
                                          1e-6,
                                          "ISL-disabled satellites must remain in plane 0");
                for (uint32_t j = i + 1; j < 3; ++j)
                {
                    Ptr<AerospaceSgp4MobilityModel> mobJ = DynamicCast<AerospaceSgp4MobilityModel>(
                        satNodes.Get(j)->GetObject<MobilityModel>());
                    NS_TEST_ASSERT_MSG_NE(mobJ, nullptr, "Expected SGP4 mobility on sat " << j);
                    const double anomDiff = std::abs(mobI->GetOrbitalElements().meanAnomalyRad -
                                                     mobJ->GetOrbitalElements().meanAnomalyRad);
                    NS_TEST_EXPECT_MSG_GT(
                        anomDiff,
                        1e-3,
                        "ISL-disabled satellites must retain distinct in-plane mean anomalies");
                }
            }
        }

        // Case 6B: ISL enabled with a single satellite must not abort and leaves islTopology null.
        {
            IslWalkerCleanupGuard guard;
            NrNtnScenarioResult res = InstallIslScenario(1, 2, 2, false);
            NS_TEST_EXPECT_MSG_EQ(res.islTopology,
                                  nullptr,
                                  "Single-satellite scenario must not construct an ISL mesh");
        }
    }

    void DoRun() override
    {
        VerifyNonDivisibleFeasibleExplicitSatsPerPlaneDoesNotAbort();
        VerifyOversizedWalkerRequestClampsWithoutAbort();
        VerifyDivisibleExplicitSmallerSatsPerPlaneIsHonored();
        VerifyExactWalkerGridPreserved();
        VerifyPreInstalledMobilityWithNonDivisibleSubgrid();
        VerifyDisabledIslAndSingleSatDefaults();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TR 38.821 Sec. 5.1 / Sec. 6.2.1 and TS 38.213 Sec. 4.1 / Sec. 4.2
 *        transparent bent-pipe Feeder-Link Switchover invariants in
 *        NrNtnTransparentRelay::SwitchGateway():
 *        (1) Force immediate SIB19 broadcast on NrGnbPhy (instead of waiting up to full
 *            m_sib19Periodicity) so UEs converge rapidly to GW2's taCommon and maintain UL
 *            delivery before the next periodic SIB19 window, without spamming subsequent slots;
 *        (2) Update CellSpecificKoffset on all gNB PHYs (DL and UL BWPs, scaled by each BWP's
 *            slot period across numerologies) and propagate the updated K_offset in SIB19 when
 *            switching to a farther gateway whose 2-hop RTT exceeds initial K_offset;
 *        (3) Flush NrNtnTimingAdvance retarded delay history on in-place SwitchGateway() so
 *            GetRetardedOneWayDelay() never linearly interpolates across the GW1/GW2 step and
 *            post-switchover DL slots stay aligned in both upward and downward switchovers;
 *        (4) Verify all three fixes jointly on an orbiting SGP4 LEO-600 transparent link with
 *            live bidirectional UL and DL traffic across mid-period SwitchGateway().
 */
class NrNtnTransparentSwitchGatewaySyncKoffsetHistoryTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnTransparentSwitchGatewaySyncKoffsetHistoryTestCase()
        : TestCase("Transparent SwitchGateway immediate SIB19 broadcast, CellSpecificKoffset "
                   "update, and retarded delay history flush")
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
     * Captured SIB19 control message event at gNB TX or UE RX.
     */
    struct Sib19Event
    {
        Time time;                                    ///< Event simulation timestamp
        SfnSf sfn;                                    ///< PHY SfnSf at event time
        NrRrcSap::SystemInformationBlockType19 sib19; ///< SIB19 payload
    };

    /**
     * Captured MIB reception event at UE DL PHY.
     */
    struct MibRxEvent
    {
        Time time; ///< UE RX simulation timestamp
        SfnSf sfn; ///< UE DL PHY current SfnSf at RX time
    };

    /**
     * Live transparent 2-hop single-satellite / single-UE cell rig.
     */
    struct TransparentCellRig
    {
        NodeContainer satNodes;                               ///< Satellite node container
        NodeContainer ueNodes;                                ///< UE node container
        Ptr<MobilityModel> satMob;                            ///< Satellite mobility model
        Ptr<GeocentricEcefMobilityModel> ueMob;               ///< UE mobility model
        Ptr<GeocentricEcefMobilityModel> gw1Mob;              ///< Initial gateway mobility model
        Ptr<GeocentricEcefMobilityModel> gw2Mob;              ///< Target gateway mobility model
        Ptr<AerospaceTwoHopPropagationDelayModel> twoHopDelay; ///< 2-hop delay model
        Ptr<AerospaceFeederLinkController> feederCtrl;        ///< Feeder-link RF controller
        Ptr<NrNtnTransparentRelay> relay;                     ///< Transparent relay manager
        Ptr<NrNtnTimingAdvance> ueTa;                         ///< UE NTN timing advance manager
        Ptr<NrGnbNetDevice> gnbDev;                           ///< gNB device
        Ptr<NrUeNetDevice> ueDev;                             ///< UE device
        Ptr<NrPointToPointEpcHelper> epcHelper;               ///< EPC helper
        Ptr<IdealBeamformingHelper> bfHelper;                 ///< Beamforming helper
        Ptr<NrHelper> nrHelper;                               ///< NR helper
        Ptr<Node> remoteHost;                                 ///< Remote host node
        Ipv4Address remoteHostAddr;                           ///< Remote host IPv4 address
        Ipv4InterfaceContainer ueIp;                          ///< UE IPv4 interface container
        Ptr<PacketSink> ulSink;                               ///< Remote-host UL UDP sink
        Ptr<PacketSink> dlSink;                               ///< UE DL UDP sink
    };

    /**
     * Record transmitted or received SIB19 control messages.
     *
     * @param out Destination event vector.
     * @param sfn PHY slot index.
     * @param cellId Cell identifier.
     * @param rnti Control RNTI.
     * @param bwpId Bandwidth part identifier.
     * @param msg Control message pointer.
     */
    static void RecordSib19Msg(std::vector<Sib19Event>* out,
                               SfnSf sfn,
                               uint16_t cellId,
                               uint16_t rnti,
                               uint8_t bwpId,
                               Ptr<const NrControlMessage> msg)
    {
        (void)cellId;
        (void)rnti;
        (void)bwpId;
        if (!msg || msg->GetMessageType() != NrControlMessage::SIB19)
        {
            return;
        }
        Ptr<const NrSib19Message> sib19Msg = DynamicCast<const NrSib19Message>(msg);
        if (sib19Msg)
        {
            out->push_back({Simulator::Now(), sfn, sib19Msg->GetSib19()});
        }
    }

    /**
     * Record received MIB control messages on UE DL PHY.
     *
     * @param out Destination MIB reception event vector.
     * @param sfn UE DL PHY active SfnSf at reception time.
     * @param cellId Cell identifier.
     * @param rnti UE RNTI.
     * @param bwpId Bandwidth part identifier.
     * @param msg Control message pointer.
     */
    static void RecordUeMibMsg(std::vector<MibRxEvent>* out,
                               SfnSf sfn,
                               uint16_t cellId,
                               uint16_t rnti,
                               uint8_t bwpId,
                               Ptr<const NrControlMessage> msg)
    {
        (void)cellId;
        (void)rnti;
        (void)bwpId;
        if (msg && msg->GetMessageType() == NrControlMessage::MIB)
        {
            out->push_back({Simulator::Now(), sfn});
        }
    }

    /**
     * Build a live FDD transparent 2-hop LEO-600 cell with two terrestrial gateways.
     *
     * @param useSgp4Orbit True for orbiting SGP4 LEO-600 satellite; false for static LEO-600.
     * @param gw1LonOffsetDeg Initial gateway longitude offset from sub-satellite point [deg].
     * @param gw2LonOffsetDeg Target gateway longitude offset from sub-satellite point [deg].
     * @param numerology Active NR subcarrier spacing numerology mu for DL and UL BWPs.
     * @param initialKoffsetSlots Initial CellSpecificKoffset configured on both gNB PHYs [slots].
     * @param sib19Periodicity Configured SIB19 refresh/broadcast periodicity.
     * @param stopTime Simulation stop time for UDP client/sink windows.
     * @param installTraffic True to install bidirectional UL and DL UDP flows.
     * @return Populated TransparentCellRig.
     */
    static TransparentCellRig BuildTransparentCell(bool useSgp4Orbit,
                                                   double gw1LonOffsetDeg,
                                                   double gw2LonOffsetDeg,
                                                   uint8_t numerology,
                                                   uint32_t initialKoffsetSlots,
                                                   Time sib19Periodicity,
                                                   Time stopTime,
                                                   bool installTraffic)
    {
        Config::Reset();
        RngSeedManager::ResetNextStreamIndex();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        TransparentCellRig rig;
        rig.satNodes.Create(1);
        Vector satGeo(0.0, 0.0, 600000.0);
        if (useSgp4Orbit)
        {
            Ptr<AerospaceSgp4MobilityModel> sgp4 = CreateObject<AerospaceSgp4MobilityModel>();
            sgp4->SetCircularOrbit(600.0, 53.0, 0.0, 0.0);
            rig.satNodes.Get(0)->AggregateObject(sgp4);
            satGeo = sgp4->GetGeographicPosition();
            rig.satMob = sgp4;
        }
        else
        {
            Ptr<GeocentricEcefMobilityModel> staticSat =
                CreateObject<GeocentricEcefMobilityModel>();
            staticSat->SetGeographicPosition(satGeo);
            rig.satNodes.Get(0)->AggregateObject(staticSat);
            rig.satMob = staticSat;
        }

        rig.ueNodes.Create(1);
        rig.ueMob = CreateObject<GeocentricEcefMobilityModel>();
        rig.ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        rig.ueNodes.Get(0)->AggregateObject(rig.ueMob);

        rig.gw1Mob = CreateObject<GeocentricEcefMobilityModel>();
        rig.gw1Mob->SetGeographicPosition(Vector(satGeo.x, satGeo.y + gw1LonOffsetDeg, 0.0));

        rig.gw2Mob = CreateObject<GeocentricEcefMobilityModel>();
        rig.gw2Mob->SetGeographicPosition(Vector(satGeo.x, satGeo.y + gw2LonOffsetDeg, 0.0));

        rig.twoHopDelay = CreateObject<AerospaceTwoHopPropagationDelayModel>();
        rig.twoHopDelay->SetTransponderProcessingDelay(MicroSeconds(20));
        rig.twoHopDelay->SetGatewayForSatellite(rig.satMob, rig.gw1Mob);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.0e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.9e9, 10e6, 1));

        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        chHelper->SetPropagationDelayModel(rig.twoHopDelay);
        chHelper->AssignChannelsToBands({bandDl, bandUl});
        auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

        rig.epcHelper = CreateObject<NrPointToPointEpcHelper>();
        rig.epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        rig.bfHelper = CreateObject<IdealBeamformingHelper>();
        rig.bfHelper->SetAttribute("BeamformingMethod",
                                   TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset", TimeValue(Seconds(1)));

        rig.nrHelper = CreateObject<NrHelper>();
        rig.nrHelper->SetEpcHelper(rig.epcHelper);
        rig.nrHelper->SetBeamformingHelper(rig.bfHelper);
        rig.nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        rig.nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        // HarqTimeoutSlots = 0 automatically honors dynamic CellSpecificKoffset updates.
        rig.nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(0));
        rig.nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        rig.nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(80));
        rig.nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));

        rig.nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
        rig.nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
        rig.nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
        rig.nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));
        rig.nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
        rig.nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        rig.nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        rig.nrHelper->SetUeAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));

        auto gnbDevs = rig.nrHelper->InstallGnbDevice(rig.satNodes, allBwps);
        auto ueDevs = rig.nrHelper->InstallUeDevice(rig.ueNodes, allBwps);

        rig.gnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        rig.ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        rig.gnbDev->GetPhy(0)->SetAttribute("Numerology", UintegerValue(numerology));
        rig.gnbDev->GetPhy(0)->SetAttribute("Pattern",
                                            StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        rig.gnbDev->GetPhy(0)->SetAttribute("CellSpecificKoffset",
                                            UintegerValue(initialKoffsetSlots));
        rig.gnbDev->GetPhy(0)->SetTxPower(46.0);

        rig.gnbDev->GetPhy(1)->SetAttribute("Numerology", UintegerValue(numerology));
        rig.gnbDev->GetPhy(1)->SetAttribute("Pattern",
                                            StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        rig.gnbDev->GetPhy(1)->SetAttribute("CellSpecificKoffset",
                                            UintegerValue(initialKoffsetSlots));

        for (uint32_t cc = 0; cc < rig.gnbDev->GetCcMapSize(); ++cc)
        {
            rig.gnbDev->GetPhy(cc)->GetSpectrumPhy()->SetAttribute(
                "MaxTaResidualTolerance",
                TimeValue(MicroSeconds(50)));
        }

        rig.ueDev->GetPhy(0)->SetTxPower(45.0);
        rig.ueDev->GetPhy(1)->SetTxPower(45.0);

        rig.feederCtrl = CreateObject<AerospaceFeederLinkController>();
        rig.feederCtrl->SetAttribute("CarrierFrequencyHz", DoubleValue(30.0e9));

        rig.relay = CreateObject<NrNtnTransparentRelay>();
        rig.relay->Configure(rig.gnbDev, rig.satMob, rig.gw1Mob, rig.twoHopDelay, rig.feederCtrl);
        rig.relay->AttachUeDevice(rig.ueDev);
        rig.relay->Start(sib19Periodicity);

        rig.ueTa = CreateObject<NrNtnTimingAdvance>();
        rig.ueTa->SetUeMobility(rig.ueMob);
        rig.ueTa->SetSatelliteMobility(rig.satMob);
        rig.ueTa->SetPropagationDelayModel(rig.twoHopDelay);
        rig.ueDev->GetPhy(0)->SetNtnTimingAdvance(rig.ueTa);
        rig.ueDev->GetPhy(1)->SetNtnTimingAdvance(rig.ueTa);

        auto [remoteHost, remoteHostAddr] =
            rig.epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
        rig.remoteHost = remoteHost;
        rig.remoteHostAddr = remoteHostAddr;

        InternetStackHelper internet;
        internet.Install(rig.ueNodes);
        rig.ueIp = rig.epcHelper->AssignUeIpv4Address(ueDevs);
        rig.nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        if (installTraffic)
        {
            const uint16_t dlPort = 9710;
            const uint16_t ulPort = 9711;
            PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), dlPort));
            PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                          InetSocketAddress(Ipv4Address::GetAny(), ulPort));
            auto dlSinkApps = dlSinkHelper.Install(rig.ueNodes.Get(0));
            auto ulSinkApps = ulSinkHelper.Install(rig.remoteHost);
            dlSinkApps.Start(MilliSeconds(50));
            dlSinkApps.Stop(stopTime);
            ulSinkApps.Start(MilliSeconds(50));
            ulSinkApps.Stop(stopTime);
            rig.dlSink = DynamicCast<PacketSink>(dlSinkApps.Get(0));
            rig.ulSink = DynamicCast<PacketSink>(ulSinkApps.Get(0));

            UdpClientHelper dlClient(rig.ueIp.GetAddress(0), dlPort);
            dlClient.SetAttribute("MaxPackets", UintegerValue(2000));
            dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
            dlClient.SetAttribute("PacketSize", UintegerValue(200));
            auto dlClientApps = dlClient.Install(rig.remoteHost);
            dlClientApps.Start(MilliSeconds(100));
            dlClientApps.Stop(stopTime - MilliSeconds(10));

            UdpClientHelper ulClient(rig.remoteHostAddr, ulPort);
            ulClient.SetAttribute("MaxPackets", UintegerValue(2000));
            ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(3)));
            ulClient.SetAttribute("PacketSize", UintegerValue(200));
            auto ulClientApps = ulClient.Install(rig.ueNodes.Get(0));
            ulClientApps.Start(MilliSeconds(100));
            ulClientApps.Stop(stopTime - MilliSeconds(10));
        }

        return rig;
    }

    /**
     * Sub-test 1: Mid-period SwitchGateway() must force immediate SIB19 broadcast carrying GW2's
     * taCommon without waiting for m_sib19Periodicity, without spamming subsequent slots, so the
     * UE converges to GW2's taCommon and resumes UL delivery well before the next periodic window.
     */
    void VerifyImmediateSib19BroadcastAndUlRecovery()
    {
        std::vector<Sib19Event> gnbTxSib19s;
        std::vector<Sib19Event> ueRxSib19s;
        Time commonTaGw1 = Seconds(0);
        Time commonTaGw2 = Seconds(0);
        Time tpGw2 = Seconds(0);
        double ueTaCommonAt200ms = 0.0;
        Time ueResidualTaAt200ms = Seconds(0);
        uint64_t ulRxBeforeSwitch = 0;
        uint64_t ulRxAt210ms = 0;
        uint64_t ulRxAt310ms = 0;

        const Time sib19Period = MilliSeconds(160);
        const Time switchTime = MilliSeconds(175) - MicroSeconds(100);
        const Time stopTime = MilliSeconds(350);

        // K_offset = 24 covers both GW1 (~8 ms RTT) and GW2 (~12.7 ms RTT), isolating bug (1).
        TransparentCellRig rig =
            BuildTransparentCell(false, 0.0, 10.0, 0, 24, sib19Period, stopTime, true);
        SimDestroyGuard simGuard;

        rig.gnbDev->GetPhy(0)->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordSib19Msg, &gnbTxSib19s));
        rig.ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordSib19Msg, &ueRxSib19s));

        commonTaGw1 = rig.relay->GetCurrentCommonTa();

        Simulator::Schedule(switchTime, [&rig, &commonTaGw2, &tpGw2, &ulRxBeforeSwitch]() {
            ulRxBeforeSwitch = rig.ulSink->GetTotalRx();
            rig.relay->SwitchGateway(rig.gw2Mob);
            commonTaGw2 = rig.relay->GetCurrentCommonTa();
            tpGw2 = rig.twoHopDelay->GetDelay(rig.satMob, rig.ueMob);
        });

        Simulator::Schedule(MilliSeconds(200), [&rig, &ueTaCommonAt200ms, &ueResidualTaAt200ms]() {
            ueTaCommonAt200ms = rig.ueTa->GetTaCommonInfo().taCommonSec;
            ueResidualTaAt200ms = rig.ueTa->GetResidualTaError(Simulator::Now());
        });

        Simulator::Schedule(MilliSeconds(210), [&rig, &ulRxAt210ms]() {
            ulRxAt210ms = rig.ulSink->GetTotalRx();
        });

        Simulator::Schedule(MilliSeconds(310), [&rig, &ulRxAt310ms]() {
            ulRxAt310ms = rig.ulSink->GetTotalRx();
        });

        Simulator::Stop(stopTime);
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT(commonTaGw2,
                              commonTaGw1 + MilliSeconds(2),
                              "Sub-test 1 precondition: GW2 common TA must exceed GW1 by > 2 ms");
        NS_TEST_ASSERT_MSG_GT(ulRxBeforeSwitch,
                              1000u,
                              "Sub-test 1 precondition: pre-switchover UL UDP must flow on GW1");

        // Locate first gNB SIB19 TX at or after switchTime.
        const Sib19Event* firstPostTx = nullptr;
        uint32_t spamCount = 0;
        for (const auto& ev : gnbTxSib19s)
        {
            if (ev.time >= switchTime)
            {
                if (!firstPostTx)
                {
                    firstPostTx = &ev;
                }
                else if (ev.time <= firstPostTx->time + MilliSeconds(100))
                {
                    ++spamCount;
                }
            }
        }
        NS_TEST_ASSERT_MSG_NE(
            firstPostTx,
            nullptr,
            "Sub-test 1: gNB must transmit SIB19 after mid-period SwitchGateway()");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            firstPostTx->time,
            switchTime + MilliSeconds(2),
            "Sub-test 1: SwitchGateway() must force immediate SIB19 broadcast within <= 2 ms "
            "instead of waiting up to full m_sib19Periodicity (160 ms); got delay "
                << (firstPostTx->time - switchTime).As(Time::MS));
        NS_TEST_EXPECT_MSG_EQ_TOL(
            firstPostTx->sib19.taCommonSec,
            commonTaGw2.GetSeconds(),
            1e-6,
            "Sub-test 1: immediate post-switchover SIB19 must carry GW2 taCommonSec");
        NS_TEST_EXPECT_MSG_EQ(
            spamCount,
            0u,
            "Sub-test 1: forced SIB19 flag must reset after broadcast (no per-slot SIB19 flood)");

        // Locate first UE SIB19 RX after switchTime carrying GW2 taCommon.
        const Sib19Event* firstPostRx = nullptr;
        for (const auto& ev : ueRxSib19s)
        {
            if (ev.time >= switchTime &&
                std::abs(ev.sib19.taCommonSec - commonTaGw2.GetSeconds()) < 1e-5)
            {
                firstPostRx = &ev;
                break;
            }
        }
        NS_TEST_EXPECT_MSG_NE(
            firstPostRx,
            nullptr,
            "Sub-test 1: UE must receive immediate post-switchover SIB19 with GW2 taCommon");
        if (firstPostRx)
        {
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                firstPostRx->time,
                switchTime + tpGw2 + MilliSeconds(3),
                "Sub-test 1: UE must receive immediate GW2 SIB19 within 1-way Tp_GW2 + 3 ms "
                "(got delay "
                    << (firstPostRx->time - switchTime).As(Time::MS) << ")");
        }

        // At t = 200 ms (120 ms BEFORE the old 320 ms periodic broadcast), UE must already have
        // GW2's taCommon and near-zero residual TA error.
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueTaCommonAt200ms,
            commonTaGw2.GetSeconds(),
            1e-6,
            "Sub-test 1: UE taCommon at t = 200 ms (120 ms before old periodic SIB19) must match "
            "GW2");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            std::abs(ueResidualTaAt200ms.GetMicroSeconds()),
            5,
            "Sub-test 1: UE residual TA error at t = 200 ms must collapse to <= 5 us (got "
                << ueResidualTaAt200ms.As(Time::US) << ")");

        // Live UL delivery during [210 ms, 310 ms] (strictly BEFORE old 320 ms periodic window).
        const uint64_t ulRxPrePeriodic =
            (ulRxAt310ms >= ulRxAt210ms) ? (ulRxAt310ms - ulRxAt210ms) : 0;
        NS_TEST_EXPECT_MSG_GT(
            ulRxPrePeriodic,
            2000u,
            "Sub-test 1: live UL UDP must succeed during [210, 310] ms before the old 320 ms "
            "periodic SIB19 window (stale GW1 taCommon causes 100% UL loss)");
    }

    /**
     * Sub-test 2: Switching to a farther gateway whose 2-hop RTT exceeds initial
     * CellSpecificKoffset must dynamically update CellSpecificKoffset on all gNB PHYs (DL and UL
     * BWPs, scaled by each BWP's slot period) and broadcast the updated K_offset in SIB19 so UL
     * traffic does not suffer permanent 100% failure.
     *
     * @param numerology NR numerology mu (0 -> 1 ms slots, 1 -> 0.5 ms slots).
     * @param initialKoffsetSlots Tight GW1-sized initial K_offset [slots] (< GW2 RTT).
     */
    void VerifyKoffsetUpdateOnFartherGatewaySwitchover(uint8_t numerology,
                                                       uint32_t initialKoffsetSlots)
    {
        std::vector<Sib19Event> gnbTxSib19s;
        uint32_t kOffsetDlAfter = 0;
        uint32_t kOffsetUlAfter = 0;
        Time rttGw1 = Seconds(0);
        Time rttGw2 = Seconds(0);
        Time dlSlotPeriod = Seconds(0);
        Time ulSlotPeriod = Seconds(0);
        uint64_t ulRxPreSwitch = 0;
        uint64_t ulRxAt350ms = 0;
        uint64_t dlRxAt350ms = 0;

        const Time switchTime = MilliSeconds(220) - MicroSeconds(100);
        const Time stopTime = MilliSeconds(650);

        // GW1 at nadir (RTT ~ 8.05 ms) -> GW2 at lon +15 deg (elev ~11.1 deg, RTT ~ 16.27 ms).
        TransparentCellRig rig = BuildTransparentCell(false,
                                                      0.0,
                                                      15.0,
                                                      numerology,
                                                      initialKoffsetSlots,
                                                      MilliSeconds(40),
                                                      stopTime,
                                                      true);
        SimDestroyGuard simGuard;

        rig.gnbDev->GetPhy(0)->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordSib19Msg, &gnbTxSib19s));

        rttGw1 = rig.twoHopDelay->GetDelay(rig.satMob, rig.ueMob) * 2;
        dlSlotPeriod = rig.gnbDev->GetPhy(0)->GetSlotPeriod();
        ulSlotPeriod = rig.gnbDev->GetPhy(1)->GetSlotPeriod();

        Simulator::Schedule(
            switchTime,
            [&rig, &kOffsetDlAfter, &kOffsetUlAfter, &rttGw2, &ulRxPreSwitch]() {
                ulRxPreSwitch = rig.ulSink->GetTotalRx();
                rig.relay->SwitchGateway(rig.gw2Mob);
                kOffsetDlAfter = rig.gnbDev->GetPhy(0)->GetCellSpecificKoffset();
                kOffsetUlAfter = rig.gnbDev->GetPhy(1)->GetCellSpecificKoffset();
                rttGw2 = rig.twoHopDelay->GetDelay(rig.satMob, rig.ueMob) * 2;
            });

        Simulator::Schedule(MilliSeconds(350), [&rig, &ulRxAt350ms, &dlRxAt350ms]() {
            ulRxAt350ms = rig.ulSink->GetTotalRx();
            dlRxAt350ms = rig.dlSink->GetTotalRx();
        });

        Simulator::Stop(stopTime);
        Simulator::Run();

        const uint64_t ulRxFinal = rig.ulSink->GetTotalRx();
        const uint64_t dlRxFinal = rig.dlSink->GetTotalRx();
        const uint32_t minReqDl = static_cast<uint32_t>(
            std::ceil(rttGw2.GetSeconds() / dlSlotPeriod.GetSeconds()));
        const uint32_t minReqUl = static_cast<uint32_t>(
            std::ceil(rttGw2.GetSeconds() / ulSlotPeriod.GetSeconds()));

        NS_TEST_ASSERT_MSG_LT(
            rttGw1,
            ulSlotPeriod * (initialKoffsetSlots + rig.gnbDev->GetPhy(1)->GetN2Delay()),
            "Sub-test 2 (mu=" << +numerology << ") precondition: initial K2 must cover GW1 RTT");
        NS_TEST_ASSERT_MSG_GT(
            rttGw2,
            ulSlotPeriod * (initialKoffsetSlots + rig.gnbDev->GetPhy(1)->GetN2Delay()),
            "Sub-test 2 (mu=" << +numerology
                              << ") precondition: GW2 RTT must exceed initial K2");
        NS_TEST_ASSERT_MSG_GT(
            ulRxPreSwitch,
            1000u,
            "Sub-test 2 (mu=" << +numerology
                              << ") precondition: pre-switchover UL UDP must flow on GW1");

        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            kOffsetDlAfter,
            minReqDl,
            "Sub-test 2 (mu=" << +numerology
                              << "): SwitchGateway() must raise DL PHY CellSpecificKoffset to "
                                 "cover GW2 2-hop RTT ("
                              << minReqDl << " slots); got " << kOffsetDlAfter);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            kOffsetUlAfter,
            minReqUl,
            "Sub-test 2 (mu=" << +numerology
                              << "): SwitchGateway() must raise UL PHY CellSpecificKoffset to "
                                 "cover GW2 2-hop RTT ("
                              << minReqUl << " slots); got " << kOffsetUlAfter);

        const Sib19Event* firstPostTx = nullptr;
        for (const auto& ev : gnbTxSib19s)
        {
            if (ev.time >= switchTime)
            {
                firstPostTx = &ev;
                break;
            }
        }
        NS_TEST_ASSERT_MSG_NE(
            firstPostTx,
            nullptr,
            "Sub-test 2 (mu=" << +numerology << "): post-switchover SIB19 must be broadcast");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            firstPostTx->sib19.cellSpecificKoffsetSlots,
            minReqDl,
            "Sub-test 2 (mu=" << +numerology
                              << "): post-switchover SIB19 cellSpecificKoffsetSlots must reflect "
                                 "updated GW2 K_offset");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            rig.ueDev->GetPhy(0)->GetLastSib19().cellSpecificKoffsetSlots,
            minReqDl,
            "Sub-test 2 (mu=" << +numerology
                              << "): UE last received SIB19 must carry updated GW2 K_offset");

        const uint64_t ulRxPostSteady =
            (ulRxFinal >= ulRxAt350ms) ? (ulRxFinal - ulRxAt350ms) : 0;
        const uint64_t dlRxPostSteady =
            (dlRxFinal >= dlRxAt350ms) ? (dlRxFinal - dlRxAt350ms) : 0;
        NS_TEST_EXPECT_MSG_GT(
            ulRxPostSteady,
            3000u,
            "Sub-test 2 (mu=" << +numerology
                              << "): steady-state post-switchover UL UDP [350, 650] ms must "
                                 "succeed after switching to farther GW2 (stale K_offset causes "
                                 "permanent 100% UL failure)");
        NS_TEST_EXPECT_MSG_GT(
            dlRxPostSteady,
            3000u,
            "Sub-test 2 (mu=" << +numerology
                              << "): steady-state post-switchover DL UDP [350, 650] ms must "
                                 "succeed after switching to farther GW2");
    }

    /**
     * Sub-test 3: In-place SwitchGateway() must flush NrNtnTimingAdvance retarded delay history
     * so GetRetardedOneWayDelay() never linearly interpolates between GW1 and GW2 delays across
     * the step, keeping post-switchover UE DL slots aligned to t_tx + Tp_new in both upward
     * (GW1 -> GW2) and downward (GW2 -> GW1) gateway switchovers.
     */
    void VerifyRetardedDelayHistoryFlushAndDlSlotAlignment()
    {
        std::vector<MibRxEvent> ueMibRxs;
        std::vector<Sib19Event> ueSib19Rxs;
        Time tpGw1 = Seconds(0);
        Time tpGw2 = Seconds(0);
        Time retardedTpAt250 = Seconds(0);
        Time retardedTpAt350 = Seconds(0);
        uint64_t sfnBefore250 = 0;
        uint64_t sfnAfter250 = 0;
        uint64_t sfnBefore350 = 0;
        uint64_t sfnAfter350 = 0;

        // GW1 at lon +4.0 deg -> Tp_GW1 ~ 4.554 ms (~0.55 ms fractional offset).
        // GW2 at lon +13.2 deg -> Tp_GW2 ~ 7.509 ms (~0.51 ms fractional offset).
        // Both switchovers at 249.9 ms (GW1 -> GW2) and 349.9 ms (GW2 -> GW1) place the first
        // post-switchover DL slot (250 and 350, carrying MIB + immediate SIB19) halfway between
        // the UE's pre-switchover and post-switchover StartSlot samples (~0.5 * |delta_T_feeder|
        // interpolation error if m_delayHistory is not flushed).
        const Time sw1Time = MilliSeconds(250) - MicroSeconds(100);
        const Time sw2Time = MilliSeconds(350) - MicroSeconds(100);
        const Time stopTime = MilliSeconds(390);

        TransparentCellRig rig =
            BuildTransparentCell(false, 4.0, 13.2, 0, 24, MilliSeconds(160), stopTime, false);
        SimDestroyGuard simGuard;

        rig.ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordUeMibMsg, &ueMibRxs));
        rig.ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordSib19Msg, &ueSib19Rxs));

        tpGw1 = rig.twoHopDelay->GetDelay(rig.satMob, rig.ueMob);
        // Probe exact static GW2 2-hop one-way delay via a temporary switch before t = 0.
        rig.twoHopDelay->SwitchGateway(rig.satMob, rig.gw2Mob);
        tpGw2 = rig.twoHopDelay->GetDelay(rig.satMob, rig.ueMob);
        rig.twoHopDelay->SwitchGateway(rig.satMob, rig.gw1Mob);

        const Time arr250 = MilliSeconds(250) + tpGw2;
        const Time arr350 = MilliSeconds(350) + tpGw1;

        Simulator::Schedule(sw1Time, [&rig]() { rig.relay->SwitchGateway(rig.gw2Mob); });

        Simulator::Schedule(arr250 - MicroSeconds(50), [&rig, &sfnBefore250]() {
            sfnBefore250 = rig.ueDev->GetPhy(0)->GetCurrentSfnSf().Normalize();
        });
        Simulator::Schedule(arr250 + MicroSeconds(50), [&rig, &sfnAfter250, &retardedTpAt250]() {
            sfnAfter250 = rig.ueDev->GetPhy(0)->GetCurrentSfnSf().Normalize();
            retardedTpAt250 = rig.ueTa->GetRetardedOneWayDelay(MilliSeconds(250));
        });

        Simulator::Schedule(sw2Time, [&rig]() { rig.relay->SwitchGateway(rig.gw1Mob); });

        Simulator::Schedule(arr350 - MicroSeconds(50), [&rig, &sfnBefore350]() {
            sfnBefore350 = rig.ueDev->GetPhy(0)->GetCurrentSfnSf().Normalize();
        });
        Simulator::Schedule(arr350 + MicroSeconds(50), [&rig, &sfnAfter350, &retardedTpAt350]() {
            sfnAfter350 = rig.ueDev->GetPhy(0)->GetCurrentSfnSf().Normalize();
            retardedTpAt350 = rig.ueTa->GetRetardedOneWayDelay(MilliSeconds(350));
        });

        Simulator::Stop(stopTime);
        Simulator::Run();

        const Time deltaTp = (tpGw2 > tpGw1) ? (tpGw2 - tpGw1) : (tpGw1 - tpGw2);
        NS_TEST_ASSERT_MSG_GT(
            deltaTp,
            MilliSeconds(2),
            "Sub-test 3 precondition: |Tp_GW2 - Tp_GW1| must exceed 2 ms");

        // Upward switchover GW1 -> GW2 (slot 250): no GW1/GW2 linear interpolation.
        const Time err250 = (retardedTpAt250 > tpGw2) ? (retardedTpAt250 - tpGw2)
                                                      : (tpGw2 - retardedTpAt250);
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            err250,
            MicroSeconds(5),
            "Sub-test 3 (GW1->GW2): GetRetardedOneWayDelay(250 ms) must match Tp_GW2 ("
                << tpGw2.As(Time::US) << ") without cross-step interpolation; got "
                << retardedTpAt250.As(Time::US) << " (err=" << err250.As(Time::US) << ")");
        NS_TEST_EXPECT_MSG_EQ(
            sfnBefore250,
            249u,
            "Sub-test 3 (GW1->GW2): UE DL slot 250 must not start prematurely before "
            "250 ms + Tp_GW2 (cross-step interpolation starts slot 250 ~1.5 ms early)");
        NS_TEST_EXPECT_MSG_EQ(
            sfnAfter250,
            250u,
            "Sub-test 3 (GW1->GW2): UE DL PHY must be in slot 250 right after 250 ms + Tp_GW2");

        // Downward switchover GW2 -> GW1 (slot 350): no GW2/GW1 linear interpolation.
        const Time err350 = (retardedTpAt350 > tpGw1) ? (retardedTpAt350 - tpGw1)
                                                      : (tpGw1 - retardedTpAt350);
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            err350,
            MicroSeconds(5),
            "Sub-test 3 (GW2->GW1): GetRetardedOneWayDelay(350 ms) must match Tp_GW1 ("
                << tpGw1.As(Time::US) << ") without cross-step interpolation; got "
                << retardedTpAt350.As(Time::US) << " (err=" << err350.As(Time::US) << ")");
        NS_TEST_EXPECT_MSG_EQ(
            sfnBefore350,
            349u,
            "Sub-test 3 (GW2->GW1): UE DL PHY must still be in slot 349 before 350 ms + Tp_GW1");
        NS_TEST_EXPECT_MSG_EQ(
            sfnAfter350,
            350u,
            "Sub-test 3 (GW2->GW1): UE DL slot 350 must align to 350 ms + Tp_GW1 (cross-step "
            "interpolation delays slot 350 ~1.5 ms late)");

        // Verify gNB slot 250 and slot 350 MIBs arrive during UE DL slot 250 and 350.
        bool matchedMib250 = false;
        bool matchedMib350 = false;
        for (const auto& mib : ueMibRxs)
        {
            if (mib.time >= arr250 && mib.time <= arr250 + MicroSeconds(200) &&
                mib.sfn.Normalize() == 250u)
            {
                matchedMib250 = true;
            }
            if (mib.time >= arr350 && mib.time <= arr350 + MicroSeconds(200) &&
                mib.sfn.Normalize() == 350u)
            {
                matchedMib350 = true;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(
            matchedMib250,
            true,
            "Sub-test 3 (GW1->GW2): gNB slot 250 MIB must be received while UE DL slot == 250");
        NS_TEST_EXPECT_MSG_EQ(
            matchedMib350,
            true,
            "Sub-test 3 (GW2->GW1): gNB slot 350 MIB must be received while UE DL slot == 350");

        // Verify the immediate post-switchover SIB19 broadcasts also arrive on aligned slots.
        bool matchedSib19At250 = false;
        bool matchedSib19At350 = false;
        for (const auto& sib : ueSib19Rxs)
        {
            if (sib.time >= arr250 && sib.time <= arr250 + MicroSeconds(200) &&
                sib.sfn.Normalize() == 250u)
            {
                matchedSib19At250 = true;
            }
            if (sib.time >= arr350 && sib.time <= arr350 + MicroSeconds(200) &&
                sib.sfn.Normalize() == 350u)
            {
                matchedSib19At350 = true;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(
            matchedSib19At250,
            true,
            "Sub-test 3 (GW1->GW2): immediate slot 250 SIB19 must arrive on aligned UE slot 250");
        NS_TEST_EXPECT_MSG_EQ(
            matchedSib19At350,
            true,
            "Sub-test 3 (GW2->GW1): immediate slot 350 SIB19 must arrive on aligned UE slot 350");
    }

    /**
     * Sub-test 4: Combined end-to-end verification on an orbiting SGP4 LEO-600 transparent link
     * exercising immediate SIB19 update, dynamic CellSpecificKoffset enlargement, and retarded
     * delay history flush jointly under active bidirectional UL/DL traffic.
     */
    void VerifyOrbitingSgp4CombinedSwitchover()
    {
        std::vector<Sib19Event> gnbTxSib19s;
        uint32_t kOffsetDlAfter = 0;
        uint32_t kOffsetUlAfter = 0;
        Time commonTaGw2 = Seconds(0);
        Time tpGw2AtSwitch = Seconds(0);
        Time rttGw2AtSwitch = Seconds(0);
        Time retardedTpAt180 = Seconds(0);
        double ueTaCommonAt210ms = 0.0;
        Time ueResidualTaAt210ms = Seconds(0);
        uint64_t ulRxBeforeSwitch = 0;
        uint64_t ulRxAt220ms = 0;
        uint64_t ulRxAt310ms = 0;
        uint64_t ulRxAt350ms = 0;
        uint64_t dlRxAt220ms = 0;

        const Time sib19Period = MilliSeconds(160);
        const Time switchTime = MilliSeconds(180) - MicroSeconds(100);
        const Time stopTime = MilliSeconds(620);

        // Moving SGP4 LEO-600 satellite, GW1 at lon +4.0 deg (Tp ~ 4.55 ms, RTT ~ 9.1 ms,
        // initial K_offset = 10 -> K2 = 12 ms > 9.1 ms) -> GW2 at lon +15 deg (RTT ~ 16.3 ms >
        // initial K2 = 12 ms), long SIB19 periodicity = 160 ms.
        TransparentCellRig rig =
            BuildTransparentCell(true, 4.0, 15.0, 0, 10, sib19Period, stopTime, true);
        SimDestroyGuard simGuard;

        rig.gnbDev->GetPhy(0)->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(&RecordSib19Msg, &gnbTxSib19s));

        const Time dlSlotPeriod = rig.gnbDev->GetPhy(0)->GetSlotPeriod();
        const Time ulSlotPeriod = rig.gnbDev->GetPhy(1)->GetSlotPeriod();

        Simulator::Schedule(
            switchTime,
            [&rig,
             &kOffsetDlAfter,
             &kOffsetUlAfter,
             &commonTaGw2,
             &tpGw2AtSwitch,
             &rttGw2AtSwitch,
             &ulRxBeforeSwitch,
             &retardedTpAt180]() {
                ulRxBeforeSwitch = rig.ulSink->GetTotalRx();
                rig.relay->SwitchGateway(rig.gw2Mob);
                kOffsetDlAfter = rig.gnbDev->GetPhy(0)->GetCellSpecificKoffset();
                kOffsetUlAfter = rig.gnbDev->GetPhy(1)->GetCellSpecificKoffset();
                commonTaGw2 = rig.relay->GetCurrentCommonTa();
                tpGw2AtSwitch = rig.twoHopDelay->GetDelay(rig.satMob, rig.ueMob);
                rttGw2AtSwitch = tpGw2AtSwitch * 2;
                Simulator::Schedule(tpGw2AtSwitch + MicroSeconds(150),
                                    [&rig, &retardedTpAt180]() {
                                        retardedTpAt180 =
                                            rig.ueTa->GetRetardedOneWayDelay(MilliSeconds(180));
                                    });
            });

        Simulator::Schedule(MilliSeconds(210), [&rig, &ueTaCommonAt210ms, &ueResidualTaAt210ms]() {
            ueTaCommonAt210ms = rig.ueTa->GetTaCommonInfo().taCommonSec;
            ueResidualTaAt210ms = rig.ueTa->GetResidualTaError(Simulator::Now());
        });
        Simulator::Schedule(MilliSeconds(220), [&rig, &ulRxAt220ms, &dlRxAt220ms]() {
            ulRxAt220ms = rig.ulSink->GetTotalRx();
            dlRxAt220ms = rig.dlSink->GetTotalRx();
        });
        Simulator::Schedule(MilliSeconds(310), [&rig, &ulRxAt310ms]() {
            ulRxAt310ms = rig.ulSink->GetTotalRx();
        });
        Simulator::Schedule(MilliSeconds(350), [&rig, &ulRxAt350ms]() {
            ulRxAt350ms = rig.ulSink->GetTotalRx();
        });

        Simulator::Stop(stopTime);
        Simulator::Run();

        const uint64_t ulRxFinal = rig.ulSink->GetTotalRx();
        const uint64_t dlRxFinal = rig.dlSink->GetTotalRx();
        const uint32_t minReqDl = static_cast<uint32_t>(
            std::ceil(rttGw2AtSwitch.GetSeconds() / dlSlotPeriod.GetSeconds()));
        const uint32_t minReqUl = static_cast<uint32_t>(
            std::ceil(rttGw2AtSwitch.GetSeconds() / ulSlotPeriod.GetSeconds()));

        NS_TEST_ASSERT_MSG_GT(ulRxBeforeSwitch,
                              1000u,
                              "Sub-test 4 precondition: pre-switchover UL UDP must flow on GW1");

        // (1) Immediate SIB19 broadcast within <= 2 ms of switchover.
        const Sib19Event* firstPostTx = nullptr;
        for (const auto& ev : gnbTxSib19s)
        {
            if (ev.time >= switchTime)
            {
                firstPostTx = &ev;
                break;
            }
        }
        NS_TEST_ASSERT_MSG_NE(firstPostTx, nullptr, "Sub-test 4: post-switchover SIB19 required");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            firstPostTx->time,
            switchTime + MilliSeconds(2),
            "Sub-test 4: SGP4 SwitchGateway() must force immediate SIB19 broadcast within <= 2 ms");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            firstPostTx->sib19.taCommonSec,
            commonTaGw2.GetSeconds(),
            5e-5,
            "Sub-test 4: immediate SIB19 taCommonSec must track moving SGP4 GW2 delay");

        // (2) Dynamic K_offset update on both DL and UL PHYs + SIB19.
        NS_TEST_EXPECT_MSG_GT_OR_EQ(kOffsetDlAfter,
                                    minReqDl,
                                    "Sub-test 4: DL PHY CellSpecificKoffset must cover GW2 RTT");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(kOffsetUlAfter,
                                    minReqUl,
                                    "Sub-test 4: UL PHY CellSpecificKoffset must cover GW2 RTT");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            firstPostTx->sib19.cellSpecificKoffsetSlots,
            minReqDl,
            "Sub-test 4: immediate SIB19 cellSpecificKoffsetSlots must reflect updated K_offset");

        // (3) Retarded delay history flush (no GW1/GW2 cross-step interpolation).
        const Time retardedErr = (retardedTpAt180 > tpGw2AtSwitch)
                                     ? (retardedTpAt180 - tpGw2AtSwitch)
                                     : (tpGw2AtSwitch - retardedTpAt180);
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            retardedErr,
            MicroSeconds(50),
            "Sub-test 4: GetRetardedOneWayDelay(180 ms) must track GW2 delay without cross-step "
            "interpolation (got err="
                << retardedErr.As(Time::US) << ")");

        // Rapid UE TA convergence and bidirectional UL/DL delivery before & after old 320 ms
        // periodic boundary.
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueTaCommonAt210ms,
            commonTaGw2.GetSeconds(),
            1e-4,
            "Sub-test 4: UE taCommon at t = 210 ms must already reflect GW2");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            std::abs(ueResidualTaAt210ms.GetMicroSeconds()),
            50,
            "Sub-test 4: UE residual TA error at t = 210 ms must stay <= 50 us");

        const uint64_t ulRxPrePeriodic =
            (ulRxAt310ms >= ulRxAt220ms) ? (ulRxAt310ms - ulRxAt220ms) : 0;
        const uint64_t ulRxPostSteady =
            (ulRxFinal >= ulRxAt350ms) ? (ulRxFinal - ulRxAt350ms) : 0;
        const uint64_t dlRxPost =
            (dlRxFinal >= dlRxAt220ms) ? (dlRxFinal - dlRxAt220ms) : 0;

        NS_TEST_EXPECT_MSG_GT(
            ulRxPrePeriodic,
            1000u,
            "Sub-test 4: SGP4 UL UDP must resume during [220, 310] ms before old 320 ms periodic "
            "SIB19");
        NS_TEST_EXPECT_MSG_GT(
            ulRxPostSteady,
            3000u,
            "Sub-test 4: SGP4 steady-state UL UDP [350, 620] ms must flow on farther GW2");
        NS_TEST_EXPECT_MSG_GT(
            dlRxPost,
            3000u,
            "Sub-test 4: SGP4 post-switchover DL UDP [220, 620] ms must flow on farther GW2");
    }

    void DoRun() override
    {
        VerifyImmediateSib19BroadcastAndUlRecovery();
        VerifyKoffsetUpdateOnFartherGatewaySwitchover(0, 10);
        VerifyKoffsetUpdateOnFartherGatewaySwitchover(1, 19);
        VerifyRetardedDelayHistoryFlushAndDlSlotAlignment();
        VerifyOrbitingSgp4CombinedSwitchover();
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
        AddTestCase(new NrNtnTransparentMimoCsiCascadeTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnEpcGnbUpdateS1uEndpointTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHelperChannelChainIsolationTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnMultiSatTransparentFeederSnrTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHelperS1uKoffsetSrb1HoConfigTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnTransparentFeederRlmRlfAndSrsTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnS1apDelayedResponseStaleContextTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnKpiCollectorLifecycleAndThroughputTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHelperChoDopplerRlcPdcpWiringTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnS1apDelayProxyLifetimeSafetyTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHelperIslWalkerTopologyTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnTransparentSwitchGatewaySyncKoffsetHistoryTestCase(),
                    Duration::QUICK);
    }
};

static NrNtnPayloadArchitectureTestSuite g_nrNtnPayloadArchitectureTestSuite;

} // namespace
