// SPDX-License-Identifier: GPL-2.0-only

/**
 * @file nr-ntn-leo-handheld-example.cc
 * @brief 3GPP Rel-17/18 LEO 600 km S-band Direct-to-Cell Handheld NR NTN example.
 *
 * Demonstrates:
 *  - Self-contained SGP4 LEO satellite mobility (600 km, 53 deg inclination)
 *  - FR1 S-band (2.0/1.9 GHz) 10 MHz paired FDD or Half-Duplex FDD (--hdFdd=true)
 *  - Transparent bent-pipe 2-hop vs Regenerative Full gNB vs Regenerative Split DU (--payload)
 *  - Optional ITU-R P.2109 Building Entry Loss (--indoorBel=true)
 *  - Real speed-of-light propagation delay + SIB19 + open/closed-loop TA + K_offset
 *  - Time-series KPI reporting & optional CSV export (--csvFile)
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
    std::string payloadStr = "transparent"; // transparent | regenerative | split-du
    bool hdFdd = false;
    bool indoorBel = false;
    uint32_t nUes = 2;
    double simTimeSec = 1.0;
    double altitudeKm = 600.0;
    std::string csvFile = "";

    CommandLine cmd(__FILE__);
    cmd.AddValue("payload", "Payload mode: transparent, regenerative, split-du", payloadStr);
    cmd.AddValue("hdFdd", "Enable Half-Duplex FDD scheduling for Handheld UEs", hdFdd);
    cmd.AddValue("indoorBel", "Enable ITU-R P.2109 Building Entry Loss", indoorBel);
    cmd.AddValue("nUes", "Number of Handheld UEs", nUes);
    cmd.AddValue("altitudeKm", "LEO orbital altitude [km]", altitudeKm);
    cmd.AddValue("simTime", "Simulation duration [s]", simTimeSec);
    cmd.AddValue("csvFile", "Optional path to write NTN KPI CSV trace", csvFile);
    cmd.Parse(argc, argv);

    aerospace::AerospacePayloadType payload = aerospace::AerospacePayloadType::TRANSPARENT;
    if (payloadStr == "regenerative")
    {
        payload = aerospace::AerospacePayloadType::REGENERATIVE_FULL_GNB;
    }
    else if (payloadStr == "split-du")
    {
        payload = aerospace::AerospacePayloadType::REGENERATIVE_DU;
    }

    NodeContainer satNodes;
    satNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(nUes);

    NrNtnOrbitPreset orbit = NrNtnTerminalPresets::GetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
    orbit.altitudeKm = altitudeKm;

    Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
    ntnHelper->SetOrbitPreset(orbit);
    ntnHelper->SetTerminalPreset(hdFdd ? NrNtnTerminalPresetId::HANDHELD_SBAND_HDFDD
                                       : NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
    ntnHelper->SetPayloadType(payload);
    ntnHelper->SetBuildingEntryLossEnabled(indoorBel, false);
    ntnHelper->SetExtraLinkMarginDb(10.0);

    NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);

    // Install DL UDP flow per Handheld UE
    const Time trafficStart = Seconds(0.25);
    const Time trafficStop = Seconds(std::max(0.4, simTimeSec - 0.05));
    for (uint32_t u = 0; u < nUes; ++u)
    {
        uint16_t port = 9000 + u;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(u));
        sinkApps.Start(Seconds(0.05));
        sinkApps.Stop(Seconds(simTimeSec));

        UdpClientHelper client(res.ueIpIfaces.GetAddress(u), port);
        client.SetAttribute("MaxPackets", UintegerValue(500));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        client.SetAttribute("PacketSize", UintegerValue(300));
        auto clientApps = client.Install(res.remoteHost);
        clientApps.Start(trafficStart);
        clientApps.Stop(trafficStop);

        res.kpiCollector->RegisterDlPacketSink(u, DynamicCast<PacketSink>(sinkApps.Get(0)));
    }

    res.kpiCollector->Start(MilliSeconds(100), trafficStop - trafficStart);

    Simulator::Stop(Seconds(simTimeSec));
    Simulator::Run();

    const NrNtnKpiSummary sum = res.kpiCollector->GetSummary();
    std::cout << "=== NR NTN LEO Handheld Summary ===\n"
              << "  Payload          : " << aerospace::ToString(payload) << "\n"
              << "  Duplex           : " << (hdFdd ? "HD-FDD" : "Full-Duplex FDD") << "\n"
              << "  Orbit Altitude   : " << altitudeKm << " km\n"
              << "  K_offset         : " << res.kOffsetSlots << " slots\n"
              << "  Mean Elevation   : " << sum.meanElevationDeg << " deg\n"
              << "  Mean RTT         : " << sum.meanRttMs << " ms\n"
              << "  Max |TA Resid|   : " << sum.maxAbsTaResidualUs << " us\n"
              << "  Total DL Rx      : " << sum.totalDlRxBytes << " bytes ("
              << sum.dlThroughputMbps << " Mbps)\n";

    if (!csvFile.empty())
    {
        res.kpiCollector->WriteCsv(csvFile);
        std::cout << "  KPI CSV written  : " << csvFile << "\n";
    }

    Simulator::Destroy();
    return 0;
}
