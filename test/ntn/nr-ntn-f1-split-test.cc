// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/nr-ntn-f1-split.h"
#include "ns3/nr-ntn-helper.h"
#include "ns3/nr-ntn-kpi-collector.h"
#include "ns3/nr-ntn-terminal-presets.h"
#include "ns3/nr-pdcp-header.h"
#include "ns3/nr-pdcp.h"
#include "ns3/nr-rlc-sap.h"
#include "ns3/nr-rlc.h"
#include "ns3/aerospace-sgp4-mobility-model.h"
#include "ns3/test.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <vector>

using namespace ns3;

namespace
{

/**
 * @brief Lightweight mock satellite DU RLC to unit-test F1-U DDDS flow control and Intra-CU
 *        Inter-DU handover while verifying real NrPdcp SN continuity.
 */
class MockDuRlc : public NrRlc
{
  public:
    MockDuRlc() = default;

    void DoTransmitPdcpPdu(Ptr<Packet> p) override
    {
        ++rxCount;
        rxBytes += p->GetSize();
        Ptr<Packet> copy = p->Copy();
        NrPdcpHeader hdr;
        hdr.SetSnFieldLength(18);
        copy->RemoveHeader(hdr);
        receivedSns.push_back(hdr.GetSequenceNumber());
        rxTimes.push_back(Simulator::Now());
    }

    void DeliverUlToPdcp(Ptr<Packet> p)
    {
        if (m_rlcSapUser)
        {
            m_rlcSapUser->ReceivePdcpPdu(p);
        }
    }

    void DoNotifyTxOpportunity(NrMacSapUser::TxOpportunityParameters /*txOpParams*/) override
    {
    }

    void DoNotifyHarqDeliveryFailure() override
    {
    }

    void DoReceivePdu(NrMacSapUser::ReceivePduParameters /*rxPduParams*/) override
    {
    }

    uint32_t rxCount{0};
    uint64_t rxBytes{0};
    std::vector<uint32_t> receivedSns;
    std::vector<Time> rxTimes;
};

/**
 * @brief Mock PDCP SAP User capturing UL SDUs delivered to ground CU.
 */
class MockCuPdcpSapUser : public NrPdcpSapUser
{
  public:
    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        ++ulCount;
        ulBytes += params.pdcpSdu ? params.pdcpSdu->GetSize() : 0;
    }

    uint32_t ulCount{0};
    uint64_t ulBytes{0};
};

// -----------------------------------------------------------------------------
// Case 1: Regenerative Split CU/DU (F1-U DDDS Flow Control, Intra-CU Inter-DU HO, Live F1-C/F1-U)
// -----------------------------------------------------------------------------
class NrNtnF1SplitTestCase : public TestCase
{
  public:
    NrNtnF1SplitTestCase()
        : TestCase("Regenerative Split CU-DU F1-C and F1-U delay, TS 38.425 DDDS flow control, "
                   "and Intra-CU Inter-DU handover")
    {
    }

  private:
    void DoRun() override
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        // --- Part A: F1-U DDDS flow control + Intra-CU Inter-DU Handover unit check ---
        Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
        cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
        cuPdcp->SetRnti(1);
        cuPdcp->SetLcId(3);
        MockCuPdcpSapUser cuUser;
        cuPdcp->SetNrPdcpSapUser(&cuUser);

        Ptr<MockDuRlc> du1Rlc = CreateObject<MockDuRlc>();
        Ptr<MockDuRlc> du2Rlc = CreateObject<MockDuRlc>();

        Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
        f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
        f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(3000));
        f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2000));
        f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
        f1u->SetFixedOneWayDelay(MilliSeconds(6));
        f1u->AttachToBearer(cuPdcp, du1Rlc);

        // Burst 6 x 1000 B PDCP SDUs at t=10 ms -> exceeds 3000 B DU desired buffer -> triggers DDDS
        Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
            for (int i = 0; i < 6; ++i)
            {
                NrPdcpSapProvider::TransmitPdcpSduParameters p;
                p.pdcpSdu = Create<Packet>(1000);
                p.rnti = 1;
                p.lcid = 3;
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            }
        });

        // At t=120 ms, perform Intra-CU Inter-DU Handover from Satellite DU1 to Satellite DU2
        uint32_t txSnBeforeHo = 0;
        Simulator::Schedule(MilliSeconds(120), [f1u, cuPdcp, du2Rlc, &txSnBeforeHo]() {
            txSnBeforeHo = cuPdcp->GetStatus().txSn;
            f1u->SetFixedOneWayDelay(MilliSeconds(9));
            f1u->SwitchDuBearer(du2Rlc, NrNtnF1UProxy::DelayProviderCallback(), 7, 3);

            // Send 3 more SDUs through the exact same CU NrPdcp to Satellite DU2
            for (int i = 0; i < 3; ++i)
            {
                NrPdcpSapProvider::TransmitPdcpSduParameters p;
                p.pdcpSdu = Create<Packet>(1000);
                p.rnti = 7;
                p.lcid = 3;
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            }
        });

        // Also test UL F1-U delay (DU2 -> CU) at t=150 ms
        Simulator::Schedule(MilliSeconds(150), [du2Rlc]() {
            Ptr<Packet> ulPdu = Create<Packet>(500);
            NrPdcpHeader hdr;
            hdr.SetSnFieldLength(18);
            hdr.SetDcBit(NrPdcpHeader::DATA_PDU);
            hdr.SetSequenceNumber(0);
            ulPdu->AddHeader(hdr);
            du2Rlc->DeliverUlToPdcp(ulPdu);
        });

        Simulator::Stop(MilliSeconds(250));
        Simulator::Run();

        const auto stats = f1u->GetStats();
        NS_TEST_ASSERT_MSG_EQ(du1Rlc->rxCount,
                              6,
                              "All 6 pre-HO PDCP PDUs must drain to DU1 after DDDS credit grants");
        NS_TEST_ASSERT_MSG_GT(stats.dddsStallEvents,
                              0,
                              "Burst exceeding DuDesiredBufferBytes must trigger DDDS pacing");
        NS_TEST_ASSERT_MSG_GT(stats.dddsReportsSent,
                              0,
                              "Satellite DU must emit periodic DDDS reports");
        NS_TEST_ASSERT_MSG_EQ(stats.duSwitchCount,
                              1,
                              "Intra-CU Inter-DU handover count must be 1");
        NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxCount,
                              3,
                              "All 3 post-HO PDCP PDUs must reach target satellite DU2");
        NS_TEST_ASSERT_MSG_EQ(txSnBeforeHo, 6, "CU PDCP TX SN before DU switch must be 6");
        NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns.front(),
                              6,
                              "Intra-CU Inter-DU HO must preserve continuous PDCP SN (6, 7, 8)");
        NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns.back(),
                              8,
                              "Post-HO PDCP SNs must increment monotonically without reset");
        // First DU1 PDU sent at 10 ms with 6 ms feeder delay -> arrives at 16 ms
        NS_TEST_ASSERT_MSG_EQ(du1Rlc->rxTimes.front(),
                              MilliSeconds(16),
                              "F1-U DL packet must incur exact 6 ms feeder propagation delay");
        // First DU2 PDU sent at 120 ms with 9 ms feeder delay -> arrives at 129 ms
        NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxTimes.front(),
                              MilliSeconds(129),
                              "Post-HO F1-U DL packet must incur new 9 ms DU2 feeder delay");
        NS_TEST_ASSERT_MSG_EQ(cuUser.ulCount,
                              1,
                              "UL PDCP PDU from DU2 must reach ground CU over F1-U");

        Simulator::Destroy();

        // --- Part B: Live End-to-End Regenerative Split DU via NrNtnHelper ---
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
        ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
        ntnHelper->SetPayloadType(aerospace::AerospacePayloadType::REGENERATIVE_DU);
        ntnHelper->SetUseIdealRrc(false);

        NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
        NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                              1,
                              "REGENERATIVE_DU must install NrNtnF1SplitManager on satellite");

        uint16_t port = 9100;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.05));
        sinkApps.Stop(Seconds(0.8));

        UdpClientHelper client(res.ueIpIfaces.GetAddress(0), port);
        client.SetAttribute("MaxPackets", UintegerValue(40));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        client.SetAttribute("PacketSize", UintegerValue(500));
        auto clientApps = client.Install(res.remoteHost);
        clientApps.Start(Seconds(0.25));
        clientApps.Stop(Seconds(0.75));

        Simulator::Stop(Seconds(0.8));
        Simulator::Run();

        const uint64_t rxBytes = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        auto f1c = res.f1SplitManagers[0]->GetF1CProxy();
        auto f1uList = res.f1SplitManagers[0]->GetF1UProxies();

        NS_TEST_ASSERT_MSG_GT(rxBytes, 5000, "Split CU/DU LEO Backhaul must deliver >5 kB DL");
        NS_TEST_ASSERT_MSG_NE(f1c, nullptr, "F1-C proxy must be active");
        NS_TEST_ASSERT_MSG_GT(f1c->GetUlF1cMessageCount(),
                              0,
                              "F1-C proxy must intercept UL RRC Message Transfers");
        NS_TEST_ASSERT_MSG_GT(f1c->GetDlF1cMessageCount(),
                              0,
                              "F1-C proxy must intercept DL RRC Message Transfers");
        NS_TEST_ASSERT_MSG_GT(f1c->GetLastObservedDelay(),
                              MilliSeconds(1),
                              "F1-C feeder delay must reflect physical 600 km slant range (~2 ms)");
        NS_TEST_ASSERT_MSG_GT(f1uList.size(),
                              0,
                              "NrNtnF1SplitManager must automatically wrap active DRBs with F1-U");
        NS_TEST_ASSERT_MSG_GT(f1uList[0]->GetStats().dlPackets,
                              0,
                              "F1-U proxy must intercept live DL PDCP PDUs");

        Simulator::Destroy();
    }
};

// -----------------------------------------------------------------------------
// Case 2: NrNtnTerminalPresets + NrNtnHelper + NrNtnKpiCollector (LEO Handheld & GEO VSAT)
// -----------------------------------------------------------------------------
class NrNtnHelperPresetsKpiTestCase : public TestCase
{
  public:
    NrNtnHelperPresetsKpiTestCase()
        : TestCase("NrNtnTerminalPresets, NrNtnHelper, and NrNtnKpiCollector across LEO Handheld "
                   "and GEO VSAT")
    {
    }

  private:
    void DoRun() override
    {
        // --- A. Verify preset parameters & dish gain / slant range math ---
        const double dish06Gain = NrNtnTerminalPresets::ComputeDishGainDb(0.6, 20.0e9, 0.65);
        NS_TEST_ASSERT_MSG_EQ_TOL(dish06Gain,
                                  40.1,
                                  1.0,
                                  "0.6 m Ka-band VSAT dish gain must be ~40 dBi");
        const double leoMaxRangeKm =
            NrNtnTerminalPresets::ComputeMaxSlantRangeM(600.0, 10.0) / 1000.0;
        NS_TEST_ASSERT_MSG_EQ_TOL(leoMaxRangeKm,
                                  1932.0,
                                  20.0,
                                  "LEO 600 km max slant range at 10 deg elevation must be ~1932 km");

        // --- B. LEO 600 km S-band Handheld (Transparent) + KPI CSV export ---
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer leoSat;
        leoSat.Create(1);
        NodeContainer leoUe;
        leoUe.Create(1);

        Ptr<NrNtnHelper> leoHelper = CreateObject<NrNtnHelper>();
        leoHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        leoHelper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        leoHelper->SetPayloadType(aerospace::AerospacePayloadType::TRANSPARENT);
        leoHelper->SetExtraLinkMarginDb(10.0);

        NrNtnScenarioResult leoRes = leoHelper->InstallScenario(leoSat, leoUe);

        uint16_t port = 9200;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto leoSink = sinkHelper.Install(leoUe.Get(0));
        leoSink.Start(Seconds(0.05));
        leoSink.Stop(Seconds(0.8));

        UdpClientHelper leoClient(leoRes.ueIpIfaces.GetAddress(0), port);
        leoClient.SetAttribute("MaxPackets", UintegerValue(40));
        leoClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        leoClient.SetAttribute("PacketSize", UintegerValue(300));
        auto leoClientApps = leoClient.Install(leoRes.remoteHost);
        leoClientApps.Start(Seconds(0.25));
        leoClientApps.Stop(Seconds(0.75));

        leoRes.kpiCollector->RegisterDlPacketSink(0, DynamicCast<PacketSink>(leoSink.Get(0)));
        leoRes.kpiCollector->Start(MilliSeconds(100), Seconds(0.5));

        Simulator::Stop(Seconds(0.8));
        Simulator::Run();

        const NrNtnKpiSummary leoSum = leoRes.kpiCollector->GetSummary();
        NS_TEST_ASSERT_MSG_GT(leoSum.sampleCount, 4, "KPI collector must gather time-series samples");
        NS_TEST_ASSERT_MSG_GT(leoSum.meanElevationDeg, 80.0, "Nadir LEO UE elevation must be >80 deg");
        // Transparent 600 km 2-hop RTT ~ 4 * 600 km / c = ~8.0 ms
        NS_TEST_ASSERT_MSG_EQ_TOL(leoSum.meanRttMs,
                                  8.0,
                                  1.5,
                                  "Transparent 600 km 2-hop RTT must be ~8 ms");
        NS_TEST_ASSERT_MSG_GT(leoSum.totalDlRxBytes, 3000, "LEO Handheld DL must deliver >3 kB");
        NS_TEST_ASSERT_MSG_LT(leoSum.maxAbsTaResidualUs,
                              200.0,
                              "Open-loop TA residual must remain well below 200 us");

        const std::string tmpCsv = "/tmp/nr-ntn-phase5-test-kpi.csv";
        NS_TEST_ASSERT_MSG_EQ(leoRes.kpiCollector->WriteCsv(tmpCsv),
                              true,
                              "KPI CSV export must succeed");
        std::ifstream csvIn(tmpCsv);
        std::string header;
        std::getline(csvIn, header);
        NS_TEST_ASSERT_MSG_NE(header.find("slant_range_km"),
                              std::string::npos,
                              "CSV header must contain slant_range_km column");
        csvIn.close();
        std::remove(tmpCsv.c_str());

        Simulator::Destroy();

        // --- C. GEO 35,786 km Ka-band VSAT (Regenerative, Rel-17 HARQ-disabled + 18-bit RLC) ---
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer geoSat;
        geoSat.Create(1);
        NodeContainer geoUe;
        geoUe.Create(1);

        Ptr<NrNtnHelper> geoHelper = CreateObject<NrNtnHelper>();
        geoHelper->SetOrbitPreset(NrNtnOrbitPresetId::GEO_35786);
        geoHelper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_GEO);
        geoHelper->SetPayloadType(aerospace::AerospacePayloadType::REGENERATIVE_FULL_GNB);
        geoHelper->SetRainRateMmHr(10.0);

        NrNtnScenarioResult geoRes = geoHelper->InstallScenario(geoSat, geoUe);

        PacketSinkHelper geoSinkHelper("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), port));
        auto geoSink = geoSinkHelper.Install(geoUe.Get(0));
        geoSink.Start(Seconds(0.1));
        geoSink.Stop(Seconds(2.0));

        UdpClientHelper geoClient(geoRes.ueIpIfaces.GetAddress(0), port);
        geoClient.SetAttribute("MaxPackets", UintegerValue(40));
        geoClient.SetAttribute("Interval", TimeValue(MilliSeconds(15)));
        geoClient.SetAttribute("PacketSize", UintegerValue(500));
        auto geoClientApps = geoClient.Install(geoRes.remoteHost);
        geoClientApps.Start(Seconds(1.1));
        geoClientApps.Stop(Seconds(1.8));

        geoRes.kpiCollector->RegisterDlPacketSink(0, DynamicCast<PacketSink>(geoSink.Get(0)));
        geoRes.kpiCollector->Start(MilliSeconds(250), Seconds(0.7));

        Simulator::Stop(Seconds(2.0));
        Simulator::Run();

        const NrNtnKpiSummary geoSum = geoRes.kpiCollector->GetSummary();
        // GEO 1-hop Regenerative RTT ~ 2 * 35786 km / c = ~238.7 ms
        NS_TEST_ASSERT_MSG_EQ_TOL(geoSum.meanRttMs,
                                  238.7,
                                  10.0,
                                  "GEO Regenerative 1-hop RTT must be ~239 ms");
        NS_TEST_ASSERT_MSG_GT(geoSum.totalDlRxBytes,
                              5000,
                              "GEO Ka-band VSAT (HARQ-disabled + 18-bit RLC) must deliver >5 kB");

        Simulator::Destroy();
    }
};

class NrNtnF1SplitTestSuite : public TestSuite
{
  public:
    NrNtnF1SplitTestSuite()
        : TestSuite("nr-ntn-f1-split", Type::SYSTEM)
    {
        AddTestCase(new NrNtnF1SplitTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHelperPresetsKpiTestCase(), Duration::QUICK);
    }
};

static NrNtnF1SplitTestSuite g_nrNtnF1SplitTestSuite;

} // namespace
