// SPDX-License-Identifier: GPL-2.0-only

/**
 * @file nr-ntn-meo-geo-vsat-example.cc
 * @brief 3GPP Rel-17/18 MEO (10,000 km) & GEO (35,786 km) Ka-band VSAT NR NTN example.
 *
 * Demonstrates:
 *  - Deep-space SDP4 orbital propagation for MEO (10,000 km) & GEO (35,786 km)
 *  - Ka-band (20/30 GHz) 50 MHz, mu=2 (60 kHz SCS), 0.6 m CircularAperture RHCP VSAT
 *  - ITU-R P.618 rain attenuation (--rainRateMmHr)
 *  - Rel-17 HARQ feedback disabling (--disableHarq=true) & 18-bit NR NTN RLC AM + 18-bit PDCP
 *  - Transparent bent-pipe vs Regenerative Full gNB comparison (--payload)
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
    std::string orbitStr = "geo";          // meo | geo
    std::string payloadStr = "regenerative"; // transparent | regenerative
    bool disableHarq = true;
    double rainRateMmHr = 10.0;
    double simTimeSec = 2.0;
    std::string csvFile = "";

    CommandLine cmd(__FILE__);
    cmd.AddValue("orbit", "Orbit preset: meo (10,000 km) or geo (35,786 km)", orbitStr);
    cmd.AddValue("payload", "Payload mode: transparent or regenerative", payloadStr);
    cmd.AddValue("disableHarq", "Enable Rel-17 HARQ feedback disabling", disableHarq);
    cmd.AddValue("rainRateMmHr", "ITU-R P.618 rain rate [mm/hr]", rainRateMmHr);
    cmd.AddValue("simTime", "Simulation duration [s]", simTimeSec);
    cmd.AddValue("csvFile", "Optional path to write NTN KPI CSV trace", csvFile);
    cmd.Parse(argc, argv);

    const bool isGeo = (orbitStr != "meo");
    const aerospace::AerospacePayloadType payload = (payloadStr == "transparent")
                                            ? aerospace::AerospacePayloadType::TRANSPARENT
                                            : aerospace::AerospacePayloadType::REGENERATIVE_FULL_GNB;

    NodeContainer satNodes;
    satNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(1);

    Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
    ntnHelper->SetOrbitPreset(isGeo ? NrNtnOrbitPresetId::GEO_35786
                                    : NrNtnOrbitPresetId::MEO_10000);
    ntnHelper->SetTerminalPreset(isGeo ? NrNtnTerminalPresetId::VSAT_KABAND_GEO
                                       : NrNtnTerminalPresetId::VSAT_KABAND_MEO);
    ntnHelper->SetPayloadType(payload);
    ntnHelper->SetDisableHarqFeedback(disableHarq);
    ntnHelper->SetRainRateMmHr(rainRateMmHr);

    NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);

    const Time trafficStart = isGeo ? Seconds(1.1) : Seconds(0.5);
    const Time trafficStop = Seconds(std::max(trafficStart.GetSeconds() + 0.3, simTimeSec - 0.1));

    uint16_t port = 9100;
    PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), port));
    auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
    sinkApps.Start(Seconds(0.1));
    sinkApps.Stop(Seconds(simTimeSec));

    UdpClientHelper client(res.ueIpIfaces.GetAddress(0), port);
    client.SetAttribute("MaxPackets", UintegerValue(500));
    client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
    client.SetAttribute("PacketSize", UintegerValue(800));
    auto clientApps = client.Install(res.remoteHost);
    clientApps.Start(trafficStart);
    clientApps.Stop(trafficStop);

    res.kpiCollector->RegisterDlPacketSink(0, DynamicCast<PacketSink>(sinkApps.Get(0)));
    res.kpiCollector->Start(MilliSeconds(200), trafficStop - trafficStart);

    Simulator::Stop(Seconds(simTimeSec));
    Simulator::Run();

    const NrNtnKpiSummary sum = res.kpiCollector->GetSummary();
    std::cout << "=== NR NTN MEO/GEO Ka-band VSAT Summary ===\n"
              << "  Orbit            : " << res.orbitPreset.name << " ("
              << res.orbitPreset.altitudeKm << " km)\n"
              << "  Payload          : " << aerospace::ToString(payload) << "\n"
              << "  HARQ Feedback    : " << (disableHarq ? "DISABLED (Rel-17)" : "ENABLED") << "\n"
              << "  Rain Rate        : " << rainRateMmHr << " mm/hr\n"
              << "  K_offset         : " << res.kOffsetSlots << " slots\n"
              << "  Mean Slant Range : " << sum.meanSlantRangeKm << " km\n"
              << "  Mean RTT         : " << sum.meanRttMs << " ms\n"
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
