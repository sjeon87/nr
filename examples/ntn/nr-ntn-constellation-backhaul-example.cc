// SPDX-License-Identifier: GPL-2.0-only

/**
 * @file nr-ntn-constellation-backhaul-example.cc
 * @brief Multi-plane SGP4 Walker LEO constellation + ISL mesh + Ka-band Backhaul NR NTN example.
 *
 * Demonstrates:
 *  - Multi-plane Walker-Delta SGP4 LEO constellation (--numPlanes x --satsPerPlane)
 *  - Dynamic optical ISL mesh (intra-plane + polar-aware inter-plane) with Dijkstra shortest-path
 *  - High-gain 1.2 m dual-circular Ka-band Backhaul terminal preset
 *  - Regenerative Full gNB (S1-AP feeder delay proxy) vs Regenerative Split CU/DU (F1-C/F1-U DDDS)
 *  - Time-series KPI & optional CSV export (--csvFile)
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/nr-ntn-helper.h"

#include <iostream>
#include <string>

using namespace ns3;

int
main(int argc, char* argv[])
{
    uint32_t numPlanes = 2;
    uint32_t satsPerPlane = 3;
    double altitudeKm = 600.0;
    std::string payloadStr = "split-du"; // regenerative | split-du
    double simTimeSec = 1.0;
    std::string csvFile = "";

    CommandLine cmd(__FILE__);
    cmd.AddValue("numPlanes", "Number of Walker orbital planes", numPlanes);
    cmd.AddValue("satsPerPlane", "Satellites per orbital plane", satsPerPlane);
    cmd.AddValue("altitudeKm", "Constellation altitude [km]", altitudeKm);
    cmd.AddValue("payload", "Payload mode: regenerative or split-du", payloadStr);
    cmd.AddValue("simTime", "Simulation duration [s]", simTimeSec);
    cmd.AddValue("csvFile", "Optional path to write NTN KPI CSV trace", csvFile);
    cmd.Parse(argc, argv);

    const uint32_t totalSats = numPlanes * satsPerPlane;
    const aerospace::AerospacePayloadType payload = (payloadStr == "regenerative")
                                            ? aerospace::AerospacePayloadType::REGENERATIVE_FULL_GNB
                                            : aerospace::AerospacePayloadType::REGENERATIVE_DU;

    NodeContainer satNodes;
    satNodes.Create(totalSats);
    NodeContainer ueNodes;
    ueNodes.Create(1);

    NrNtnOrbitPreset orbit = NrNtnTerminalPresets::GetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
    orbit.altitudeKm = altitudeKm;

    Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
    ntnHelper->SetOrbitPreset(orbit);
    ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
    ntnHelper->SetPayloadType(payload);
    ntnHelper->SetEnableIsl(true, numPlanes, satsPerPlane);

    NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);

    // Query multi-hop optical ISL shortest path across the constellation
    AerospaceIslTopology::PathResult islPath;
    if (res.islTopology && totalSats > 1)
    {
        islPath = res.islTopology->ComputeShortestPath(0, totalSats - 1);
    }

    const Time trafficStart = Seconds(0.25);
    const Time trafficStop = Seconds(std::max(0.45, simTimeSec - 0.05));

    uint16_t port = 9200;
    PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), port));
    auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
    sinkApps.Start(Seconds(0.05));
    sinkApps.Stop(Seconds(simTimeSec));

    UdpClientHelper client(res.ueIpIfaces.GetAddress(0), port);
    client.SetAttribute("MaxPackets", UintegerValue(500));
    client.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
    client.SetAttribute("PacketSize", UintegerValue(1000));
    auto clientApps = client.Install(res.remoteHost);
    clientApps.Start(trafficStart);
    clientApps.Stop(trafficStop);

    res.kpiCollector->RegisterDlPacketSink(0, DynamicCast<PacketSink>(sinkApps.Get(0)));
    res.kpiCollector->Start(MilliSeconds(100), trafficStop - trafficStart);

    Simulator::Stop(Seconds(simTimeSec));
    Simulator::Run();

    const NrNtnKpiSummary sum = res.kpiCollector->GetSummary();
    std::cout << "=== NR NTN Constellation Backhaul Summary ===\n"
              << "  Constellation    : " << numPlanes << " planes x " << satsPerPlane
              << " sats (" << totalSats << " total) @ " << altitudeKm << " km\n"
              << "  Payload          : " << aerospace::ToString(payload) << "\n"
              << "  ISL Path 0->" << (totalSats - 1) << " : "
              << (islPath.reachable ? "REACHABLE" : "UNREACHABLE") << " (" << islPath.hops.size()
              << " nodes, " << islPath.totalDelay.GetSeconds() * 1000.0 << " ms)\n"
              << "  Mean Elevation   : " << sum.meanElevationDeg << " deg\n"
              << "  Mean RTT         : " << sum.meanRttMs << " ms\n"
              << "  Total DL Rx      : " << sum.totalDlRxBytes << " bytes ("
              << sum.dlThroughputMbps << " Mbps)\n";

    if (!res.f1SplitManagers.empty() && res.f1SplitManagers[0]->GetF1CProxy())
    {
        auto f1c = res.f1SplitManagers[0]->GetF1CProxy();
        auto f1uList = res.f1SplitManagers[0]->GetF1UProxies();
        std::cout << "  F1-C Msgs (UL/DL): " << f1c->GetUlF1cMessageCount() << " / "
                  << f1c->GetDlF1cMessageCount()
                  << " (feeder delay " << f1c->GetLastObservedDelay().GetSeconds() * 1000.0
                  << " ms)\n";
        if (!f1uList.empty())
        {
            auto st = f1uList[0]->GetStats();
            std::cout << "  F1-U DL Pkts/DDDS: " << st.dlPackets << " pkts, " << st.dddsReportsSent
                      << " DDDS reports\n";
        }
    }

    if (!csvFile.empty())
    {
        res.kpiCollector->WriteCsv(csvFile);
        std::cout << "  KPI CSV written  : " << csvFile << "\n";
    }

    Simulator::Destroy();
    return 0;
}
