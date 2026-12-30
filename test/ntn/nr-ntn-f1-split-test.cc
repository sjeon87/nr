// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/aerospace-satellite-attitude.h"
#include "ns3/aerospace-sgp4-mobility-model.h"
#include "ns3/applications-module.h"
#include "ns3/bandwidth-part-gnb.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/nr-epc-mme-application.h"
#include "ns3/nr-epc-ue-nas.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-mac-sap.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-no-op-component-carrier-manager.h"
#include "ns3/nr-ntn-f1-split.h"
#include "ns3/nr-ntn-helper.h"
#include "ns3/nr-ntn-kpi-collector.h"
#include "ns3/nr-ntn-rlc-am.h"
#include "ns3/nr-ntn-terminal-presets.h"
#include "ns3/nr-pdcp-header.h"
#include "ns3/nr-pdcp-tag.h"
#include "ns3/nr-pdcp.h"
#include "ns3/nr-qos-flow-tag.h"
#include "ns3/nr-radio-bearer-info.h"
#include "ns3/nr-rlc-am-header.h"
#include "ns3/nr-rlc-am.h"
#include "ns3/nr-rlc-header.h"
#include "ns3/nr-rlc-sap.h"
#include "ns3/nr-rlc-tag.h"
#include "ns3/nr-rlc-um.h"
#include "ns3/nr-rlc.h"
#include "ns3/nr-rrc-header.h"
#include "ns3/nr-rrc-protocol-ideal.h"
#include "ns3/nr-rrc-protocol-real-gnb.h"
#include "ns3/nr-rrc-protocol-real-ue.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/test.h"
#include "ns3/uniform-planar-array.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/wait.h>
#include <unistd.h>
#define NR_NTN_F1_SPLIT_TEST_HAS_FORK 1
#endif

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
        ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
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
        leoHelper->SetPayloadType(NrNtnPayloadType::TRANSPARENT);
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
        geoHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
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

/**
 * @ingroup tests
 * @brief Return a constant F1-U one-way delay for bound DelayProviderCallback tests.
 *
 * @param delay Configured one-way propagation delay.
 * @return The configured delay.
 */
Time
ConstantF1DelayProvider(Time delay)
{
    return delay;
}

/**
 * @ingroup tests
 * @brief Create a deterministic payload packet filled with a single marker byte.
 *
 * Marker bytes with bits 6 and 7 clear (e.g. 0x11..0x3F) ensure that any raw
 * unencapsulated SDU cannot accidentally deserialize as a DATA NrPdcpHeader.
 *
 * @param size Payload size in bytes.
 * @param marker Fill byte written across the entire payload.
 * @return Newly allocated Packet containing @p size copies of @p marker.
 */
Ptr<Packet>
CreateMarkedSdu(uint32_t size, uint8_t marker)
{
    std::vector<uint8_t> buf(size, marker);
    return Create<Packet>(buf.data(), size);
}

/**
 * @ingroup tests
 * @brief Mock satellite DU RLC capturing RNTI/LCID, PDCP header metadata,
 *        payload integrity, arrival times, and optionally forwarding to a UE NrPdcp.
 */
class InspectingMockDuRlc : public NrRlc
{
  public:
    /**
     * @brief Custom NrRlcSapProvider recording TransmitPdcpPduParameters metadata.
     */
    class SapProvider : public NrRlcSapProvider
    {
      public:
        /**
         * Constructor.
         *
         * @param owner Owning InspectingMockDuRlc instance.
         */
        explicit SapProvider(InspectingMockDuRlc* owner)
            : m_owner(owner)
        {
        }

        void TransmitPdcpPdu(TransmitPdcpPduParameters params) override
        {
            m_owner->OnTransmitPdcpPdu(params);
        }

      private:
        InspectingMockDuRlc* m_owner; ///< Owning mock DU RLC
    };

    /**
     * Constructor.
     *
     * @param snFieldLength Expected PDCP SN length in bits (12 or 18).
     */
    explicit InspectingMockDuRlc(uint8_t snFieldLength = 18)
        : m_snFieldLength(snFieldLength)
    {
        delete m_rlcSapProvider;
        m_rlcSapProvider = new SapProvider(this);
    }

    void DoDispose() override
    {
        m_forwardToUePdcp = nullptr;
        m_forwardFilter = nullptr;
        lastReceivedPdu = nullptr;
        NrRlc::DoDispose();
    }

    /**
     * Query the currently bound NrRlcSapUser pointer for SAP lifecycle verification.
     *
     * @return Current lower-to-upper RLC SAP user pointer (may be nullptr).
     */
    NrRlcSapUser* GetRlcSapUser() const
    {
        return m_rlcSapUser;
    }

    /**
     * Simulate an UL PDCP PDU delivery to the currently bound NrRlcSapUser.
     *
     * @param p Received UL PDCP PDU packet.
     */
    void DeliverUlToPdcp(Ptr<Packet> p)
    {
        if (m_rlcSapUser)
        {
            m_rlcSapUser->ReceivePdcpPdu(p);
        }
    }

    /**
     * Simulate an AM RLC lower-layer TX delivery confirmation to the currently bound NrRlcSapUser.
     *
     * @param pdcpPdu Copy of the acknowledged PDCP PDU.
     */
    void EmitTxPduDelivered(Ptr<const Packet> pdcpPdu)
    {
        if (m_rlcSapUser)
        {
            m_rlcSapUser->NotifyTxPduDelivered(pdcpPdu);
        }
    }

    /**
     * Configure optional air-link forwarding to a peer UE NrPdcp entity.
     *
     * @param uePdcp Peer UE NrPdcp receiver.
     * @param filter Optional predicate selecting which PDCP SNs reach the UE.
     */
    void SetUePdcpForwarding(Ptr<NrPdcp> uePdcp,
                             std::function<bool(uint32_t)> filter = nullptr)
    {
        m_forwardToUePdcp = uePdcp;
        m_forwardFilter = std::move(filter);
    }

    /**
     * Record SAP metadata and parse the incoming PDCP PDU safely.
     *
     * @param params RLC SAP TX parameters.
     */
    void OnTransmitPdcpPdu(NrRlcSapProvider::TransmitPdcpPduParameters params)
    {
        receivedRntis.push_back(params.rnti);
        receivedLcids.push_back(params.lcid);
        DoTransmitPdcpPdu(params.pdcpPdu);
    }

    void DoTransmitPdcpPdu(Ptr<Packet> p) override
    {
        ++rxCount;
        rxTimes.push_back(Simulator::Now());
        if (!p)
        {
            receivedPduSizes.push_back(0);
            receivedDcBits.push_back(0);
            receivedSnLengths.push_back(0);
            receivedSns.push_back(std::numeric_limits<uint32_t>::max());
            receivedPayloadSizes.push_back(0);
            receivedFirstPayloadBytes.push_back(0);
            return;
        }

        const uint32_t pduSize = p->GetSize();
        rxBytes += pduSize;
        lastReceivedPdu = p->Copy();
        receivedPduSizes.push_back(pduSize);

        const uint32_t minHdrBytes = (m_snFieldLength >= 18) ? 3U : 2U;
        uint8_t firstByte = 0;
        if (pduSize > 0)
        {
            p->CopyData(&firstByte, 1);
        }

        // Guard against NrPdcpHeader::Deserialize NS_ASSERT(m_dcBit == DATA_PDU) on raw SDUs.
        if (pduSize < minHdrBytes || ((firstByte & 0x80U) == 0))
        {
            receivedDcBits.push_back(0);
            receivedSnLengths.push_back(0);
            receivedSns.push_back(std::numeric_limits<uint32_t>::max());
            receivedPayloadSizes.push_back(pduSize);
            receivedFirstPayloadBytes.push_back(firstByte);
            return;
        }

        Ptr<Packet> copy = p->Copy();
        NrPdcpHeader hdr;
        hdr.SetSnFieldLength(m_snFieldLength);
        copy->RemoveHeader(hdr);

        const uint32_t sn = hdr.GetSequenceNumber();
        receivedDcBits.push_back(hdr.GetDcBit());
        receivedSnLengths.push_back(hdr.GetSnFieldLength());
        receivedSns.push_back(sn);
        receivedPayloadSizes.push_back(copy->GetSize());

        uint8_t payloadByte = 0;
        if (copy->GetSize() > 0)
        {
            copy->CopyData(&payloadByte, 1);
        }
        receivedFirstPayloadBytes.push_back(payloadByte);

        if (m_forwardToUePdcp && (!m_forwardFilter || m_forwardFilter(sn)))
        {
            m_forwardToUePdcp->GetNrRlcSapUser()->ReceivePdcpPdu(p->Copy());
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

    uint32_t rxCount{0};                            ///< Total PDUs received
    uint64_t rxBytes{0};                            ///< Total PDU bytes received
    std::vector<uint16_t> receivedRntis;            ///< RNTI per received PDU
    std::vector<uint8_t> receivedLcids;             ///< LCID per received PDU
    std::vector<uint32_t> receivedPduSizes;         ///< Total PDU size including header
    std::vector<uint8_t> receivedDcBits;            ///< Deserialized PDCP D/C bit
    std::vector<uint8_t> receivedSnLengths;         ///< Deserialized PDCP SN length
    std::vector<uint32_t> receivedSns;              ///< Deserialized PDCP SN
    std::vector<uint32_t> receivedPayloadSizes;     ///< Payload size after PDCP header removal
    std::vector<uint8_t> receivedFirstPayloadBytes; ///< First byte of payload
    std::vector<Time> rxTimes;                      ///< Reception timestamps
    Ptr<Packet> lastReceivedPdu;                    ///< Copy of most recently received PDU

  private:
    uint8_t m_snFieldLength{18};                   ///< Expected SN length in bits
    Ptr<NrPdcp> m_forwardToUePdcp;                 ///< Optional peer UE PDCP entity
    std::function<bool(uint32_t)> m_forwardFilter; ///< Optional SN filter for air-link loss
};

/**
 * @ingroup tests
 * @brief Mock UE PDCP SAP User recording delivered SDUs and payload markers.
 */
class RecordingUePdcpSapUser : public NrPdcpSapUser
{
  public:
    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        if (!params.pdcpSdu)
        {
            return;
        }
        deliveredSizes.push_back(params.pdcpSdu->GetSize());
        uint8_t marker = 0;
        if (params.pdcpSdu->GetSize() > 0)
        {
            params.pdcpSdu->CopyData(&marker, 1);
        }
        deliveredMarkers.push_back(marker);
    }

    std::vector<uint32_t> deliveredSizes;   ///< Sizes of delivered SDUs
    std::vector<uint8_t> deliveredMarkers;  ///< First payload byte of each delivered SDU
};

/**
 * @ingroup tests
 * @brief RAII guard disposing F1-U proxy, RLC mocks, and PDCP entities before stack mocks unwind.
 */
struct F1UProxyTestCleanupGuard
{
    Ptr<NrNtnF1UProxy>& f1u;            ///< F1-U proxy under test
    Ptr<NrPdcp>& cuPdcp;                ///< Ground CU PDCP entity
    Ptr<NrPdcp>& uePdcp;                ///< Optional peer UE PDCP entity
    Ptr<InspectingMockDuRlc>& du1Rlc;   ///< Source satellite DU RLC mock
    Ptr<InspectingMockDuRlc>& du2Rlc;   ///< Target satellite DU RLC mock

    /**
     * Detach raw SAP pointers, dispose ns-3 objects, and destroy Simulator state cleanly.
     */
    ~F1UProxyTestCleanupGuard()
    {
        if (cuPdcp)
        {
            cuPdcp->SetNrPdcpSapUser(nullptr);
            cuPdcp->SetNrRlcSapProvider(nullptr);
        }
        if (uePdcp)
        {
            uePdcp->SetNrPdcpSapUser(nullptr);
        }
        if (du1Rlc)
        {
            du1Rlc->SetNrRlcSapUser(nullptr);
        }
        if (du2Rlc)
        {
            du2Rlc->SetNrRlcSapUser(nullptr);
        }
        if (f1u)
        {
            f1u->Dispose();
            f1u = nullptr;
        }
        if (du1Rlc)
        {
            du1Rlc->Dispose();
            du1Rlc = nullptr;
        }
        if (du2Rlc)
        {
            du2Rlc->Dispose();
            du2Rlc = nullptr;
        }
        if (cuPdcp)
        {
            cuPdcp->Dispose();
            cuPdcp = nullptr;
        }
        if (uePdcp)
        {
            uePdcp->Dispose();
            uePdcp = nullptr;
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.425 / TS 38.323 lossless Intra-CU Inter-DU handover forwarding of
 *        buffered unacknowledged TX SDUs in NrNtnF1UProxy::SwitchDuBearer().
 */
class NrNtnF1UProxyBufferedTxSduForwardingTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1UProxyBufferedTxSduForwardingTestCase()
        : TestCase("NrNtnF1UProxy::SwitchDuBearer forwards buffered unacknowledged TX SDUs to "
                   "new DU RLC with preserved PDCP SNs, target RNTI and LCID, DiscardTimer "
                   "filtering, 12-bit and 18-bit headers, and DDDS pacing")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case 1A: 18-bit SN lossless forwarding + real UE NrPdcp RX reordering ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            RecordingUePdcpSapUser ueUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(500)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
            uePdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(100)));
            uePdcp->SetRnti(1);
            uePdcp->SetLcId(3);
            uePdcp->SetNrPdcpSapUser(&ueUser);

            // Simulate air-link loss on DU1: only SN 0 reaches UE; SN 1 and SN 2 are lost on DU1.
            du1Rlc->SetUePdcpForwarding(uePdcp, [](uint32_t sn) { return sn == 0; });
            du2Rlc->SetUePdcpForwarding(uePdcp);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(10000));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(10000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(6));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                const uint32_t sizes[3] = {101, 102, 103};
                const uint8_t markers[3] = {0x11, 0x12, 0x13};
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p;
                    p.pdcpSdu = CreateMarkedSdu(sizes[i], markers[i]);
                    p.rnti = 1;
                    p.lcid = 3;
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            uint32_t bufferedBeforeSwitch = 0;
            uint32_t txSnBeforeSwitch = 0;
            uint32_t txSnRightAfterSwitch = 0;
            Simulator::Schedule(
                MilliSeconds(50),
                [f1u,
                 cuPdcp,
                 du2Rlc,
                 &bufferedBeforeSwitch,
                 &txSnBeforeSwitch,
                 &txSnRightAfterSwitch]() {
                    bufferedBeforeSwitch = cuPdcp->GetBufferedTxSdus().size();
                    txSnBeforeSwitch = cuPdcp->GetStatus().txSn;
                    f1u->SwitchDuBearer(
                        du2Rlc,
                        MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(9)),
                        7,
                        4);
                    txSnRightAfterSwitch = cuPdcp->GetStatus().txSn;
                });

            Simulator::Schedule(MilliSeconds(55), [cuPdcp]() {
                cuPdcp->SetRnti(7);
                cuPdcp->SetLcId(4);
                const uint32_t sizes[2] = {104, 105};
                const uint8_t markers[2] = {0x14, 0x15};
                for (uint32_t i = 0; i < 2; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p;
                    p.pdcpSdu = CreateMarkedSdu(sizes[i], markers[i]);
                    p.rnti = 7;
                    p.lcid = 4;
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Stop(MilliSeconds(200));
            Simulator::Run();

            const auto stats = f1u->GetStats();
            NS_TEST_ASSERT_MSG_EQ(bufferedBeforeSwitch,
                                  3,
                                  "CU PDCP must hold 3 unacknowledged TX SDUs before DU switch");
            NS_TEST_ASSERT_MSG_EQ(txSnBeforeSwitch,
                                  3,
                                  "CU PDCP txSn before DU switch must be 3");
            NS_TEST_ASSERT_MSG_EQ(
                txSnRightAfterSwitch,
                3,
                "SwitchDuBearer must preserve CU PDCP txSn without resetting or incrementing");
            NS_TEST_ASSERT_MSG_EQ(cuPdcp->GetStatus().txSn,
                                  5,
                                  "Post-HO PDCP TX SN must advance to 5 after 2 new SDUs");
            NS_TEST_ASSERT_MSG_EQ(du1Rlc->rxCount,
                                  3,
                                  "Source DU1 RLC must receive only the 3 pre-HO PDUs");
            NS_TEST_ASSERT_MSG_EQ(stats.duSwitchCount,
                                  1,
                                  "DU switch count must be 1");
            NS_TEST_ASSERT_MSG_EQ(stats.forwardedTxSduCount,
                                  3,
                                  "All 3 buffered unacknowledged TX SDUs must be counted");
            NS_TEST_ASSERT_MSG_EQ(
                du2Rlc->rxCount,
                5,
                "Target DU2 RLC must receive 3 forwarded TX SDUs plus 2 post-HO PDUs");

            const uint32_t expSizes[5] = {101, 102, 103, 104, 105};
            const uint8_t expMarkers[5] = {0x11, 0x12, 0x13, 0x14, 0x15};
            if (du2Rlc->receivedSns.size() == 5)
            {
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_ASSERT_MSG_EQ(
                        du2Rlc->receivedDcBits[i],
                        NrPdcpHeader::DATA_PDU,
                        "Forwarded and post-HO packets must carry valid DATA header");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSnLengths[i],
                                          18,
                                          "18-bit PDCP SN header length must be preserved");
                    NS_TEST_ASSERT_MSG_EQ(
                        du2Rlc->receivedSns[i],
                        i,
                        "Forwarded PDUs must preserve original SNs 0..2 followed by "
                        "post-HO SNs 3..4");
                    NS_TEST_ASSERT_MSG_EQ(
                        du2Rlc->receivedRntis[i],
                        7,
                        "Target DU2 RNTI must be set on forwarded and post-HO PDUs");
                    NS_TEST_ASSERT_MSG_EQ(
                        du2Rlc->receivedLcids[i],
                        4,
                        "Target DU2 LCID must be set on forwarded and post-HO PDUs");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedPayloadSizes[i],
                                          expSizes[i],
                                          "Forwarded SDU payload size must match original SDU");
                    NS_TEST_ASSERT_MSG_EQ(
                        du2Rlc->receivedFirstPayloadBytes[i],
                        expMarkers[i],
                        "Forwarded SDU payload content must match original SDU");
                }
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NS_TEST_ASSERT_MSG_EQ(
                        du2Rlc->rxTimes[i],
                        MilliSeconds(59),
                        "Forwarded TX SDUs must incur new DU2 F1-U propagation delay (50 + 9 ms)");
                }
                for (uint32_t i = 3; i < 5; ++i)
                {
                    NS_TEST_ASSERT_MSG_EQ(
                        du2Rlc->rxTimes[i],
                        MilliSeconds(64),
                        "Post-HO PDCP PDUs must incur new DU2 F1-U propagation delay (55 + 9 ms)");
                }
            }

            // End-to-end UE PDCP lossless recovery & duplicate suppression check
            NS_TEST_ASSERT_MSG_EQ(
                ueUser.deliveredSizes.size(),
                5,
                "UE PDCP must deliver all 5 unique SDUs in-order with SN 0 duplicate suppressed");
            if (ueUser.deliveredSizes.size() == 5)
            {
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_ASSERT_MSG_EQ(ueUser.deliveredSizes[i],
                                          expSizes[i],
                                          "UE PDCP delivered SDU size mismatch");
                    NS_TEST_ASSERT_MSG_EQ(ueUser.deliveredMarkers[i],
                                          expMarkers[i],
                                          "UE PDCP delivered SDU payload mismatch");
                }
            }
        }

        // --- Sub-case 1B: Partial DiscardTimer expiry before SwitchDuBearer ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(100)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(10000));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // SN 0 and SN 1 sent at t=10 ms -> expire at t=110 ms
            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p0{CreateMarkedSdu(301, 0x21), 1, 3};
                NrPdcpSapProvider::TransmitPdcpSduParameters p1{CreateMarkedSdu(302, 0x22), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p0);
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p1);
            });

            // SN 2 and SN 3 sent at t=80 ms -> valid until t=180 ms
            Simulator::Schedule(MilliSeconds(80), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p2{CreateMarkedSdu(303, 0x23), 1, 3};
                NrPdcpSapProvider::TransmitPdcpSduParameters p3{CreateMarkedSdu(304, 0x24), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p2);
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p3);
            });

            // Switch at t=130 ms: only SN 2 and SN 3 remain buffered
            Simulator::Schedule(MilliSeconds(130), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(
                    du2Rlc,
                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                    20,
                    6);
            });

            Simulator::Stop(MilliSeconds(200));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(f1u->GetStats().forwardedTxSduCount,
                                  2,
                                  "Only the 2 non-expired TX SDUs must be forwarded");
            NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxCount,
                                  2,
                                  "Target DU2 RLC must receive only the 2 non-expired TX SDUs");
            if (du2Rlc->receivedSns.size() == 2)
            {
                NS_TEST_ASSERT_MSG_EQ(
                    du2Rlc->receivedSns[0],
                    2,
                    "First non-expired forwarded SDU must preserve original SN 2");
                NS_TEST_ASSERT_MSG_EQ(
                    du2Rlc->receivedSns[1],
                    3,
                    "Second non-expired forwarded SDU must preserve original SN 3");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedPayloadSizes[0], 303, "SN 2 payload size");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedPayloadSizes[1], 304, "SN 3 payload size");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[0], 0x23, "SN 2 marker");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[1], 0x24, "SN 3 marker");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedRntis[0], 20, "Target RNTI for SN 2");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedLcids[0], 6, "Target LCID for SN 2");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxTimes[0],
                                      MilliSeconds(135),
                                      "Forwarded SN 2 must arrive after 5 ms DU2 feeder delay");
            }
        }

        // --- Sub-case 1C: 12-bit PDCP SN header compatibility ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            RecordingUePdcpSapUser ueUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(12);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(12);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(200)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
            uePdcp->SetRnti(33);
            uePdcp->SetLcId(5);
            uePdcp->SetNrPdcpSapUser(&ueUser);

            du2Rlc->SetUePdcpForwarding(uePdcp);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(10000));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p0{CreateMarkedSdu(150, 0x31), 1, 3};
                NrPdcpSapProvider::TransmitPdcpSduParameters p1{CreateMarkedSdu(151, 0x32), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p0);
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p1);
            });

            Simulator::Schedule(MilliSeconds(40), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(
                    du2Rlc,
                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(7)),
                    33,
                    5);
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxCount,
                                  2,
                                  "12-bit PDCP bearer must forward both buffered TX SDUs");
            if (du2Rlc->receivedSns.size() == 2)
            {
                NS_TEST_ASSERT_MSG_EQ(
                    du2Rlc->receivedSnLengths[0],
                    12,
                    "12-bit SN header format must be preserved (2-byte header)");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedPduSizes[0],
                                      152,
                                      "12-bit PDCP PDU size must be SDU + 2 bytes");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedPduSizes[1],
                                      153,
                                      "12-bit PDCP PDU size must be SDU + 2 bytes");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns[0], 0, "12-bit SN 0 preserved");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns[1], 1, "12-bit SN 1 preserved");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedRntis[0], 33, "Target RNTI for 12-bit bearer");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedLcids[0], 5, "Target LCID for 12-bit bearer");
            }
            NS_TEST_ASSERT_MSG_EQ(ueUser.deliveredSizes.size(),
                                  2,
                                  "12-bit UE PDCP must decode both forwarded PDUs cleanly");
            if (ueUser.deliveredSizes.size() == 2)
            {
                NS_TEST_ASSERT_MSG_EQ(ueUser.deliveredSizes[0], 150, "12-bit SDU 0 size");
                NS_TEST_ASSERT_MSG_EQ(ueUser.deliveredSizes[1], 151, "12-bit SDU 1 size");
                NS_TEST_ASSERT_MSG_EQ(ueUser.deliveredMarkers[0], 0x31, "12-bit SDU 0 marker");
                NS_TEST_ASSERT_MSG_EQ(ueUser.deliveredMarkers[1], 0x32, "12-bit SDU 1 marker");
            }
        }

        // --- Sub-case 1D: DDDS pacing resumes after idle gap when forwarded SDUs exceed budget ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(500)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(2500));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(4));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Burst 4 x 1000 B SDUs at t=20 ms -> drains to DU1 and DDDS loop stops once idle
            Simulator::Schedule(MilliSeconds(20), [cuPdcp]() {
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x11 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Switch after idle period at t=120 ms: 4 forwarded SDUs (~4012 B) exceed 2500 B budget
            Simulator::Schedule(MilliSeconds(120), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(
                    du2Rlc,
                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                    15,
                    3);
            });

            Simulator::Stop(MilliSeconds(250));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(du1Rlc->rxCount,
                                  4,
                                  "All 4 pre-HO PDUs must have drained to DU1 before switch");
            NS_TEST_ASSERT_MSG_EQ(
                du2Rlc->rxCount,
                4,
                "All 4 forwarded SDUs must drain to DU2 via restarted DDDS pacing after idle gap");
            NS_TEST_ASSERT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0,
                                  "CU pacing queue must drain completely on DU2");
            if (du2Rlc->receivedSns.size() == 4)
            {
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxTimes.front(),
                                      MilliSeconds(125),
                                      "First forwarded wave must arrive at DU2 after 5 ms delay");
                NS_TEST_ASSERT_MSG_GT(
                    du2Rlc->rxTimes.back(),
                    MilliSeconds(125),
                    "Forwarded SDUs exceeding DuDesiredBufferBytes must be paced by DDDS reports");
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns[i],
                                          i,
                                          "DDDS-paced forwarded SDUs must preserve SN order 0..3");
                }
            }
        }
    }
};

/**
 * @ingroup tests
 * @brief Verify NrNtnF1UProxy::SwitchDuBearer() cancels pending DeliverToDuRlc events targeting
 *        the old DU RLC (both direct and DDDS-flushed) and deduplicates CU pacing queue entries
 *        against CU PDCP buffered TX SDUs.
 */
class NrNtnF1UProxyInFlightSwitchCancellationTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1UProxyInFlightSwitchCancellationTestCase()
        : TestCase("NrNtnF1UProxy::SwitchDuBearer cancels pending DeliverToDuRlc events to old "
                   "DU RLC and deduplicates pacing queue with buffered TX SDUs")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case 2A: Cancel pending direct DeliverToDuRlc events (DiscardTimer > 0) ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(500)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(10000));
            f1u->SetFixedOneWayDelay(MilliSeconds(30));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Scheduled to arrive at DU1 at t=40 ms
            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                const uint32_t sizes[3] = {201, 202, 203};
                const uint8_t markers[3] = {0x11, 0x12, 0x13};
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(sizes[i], markers[i]),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Switch before t=40 ms arrival -> stale DU1 DeliverToDuRlc events must be cancelled
            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(
                    du2Rlc,
                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(8)),
                    9,
                    5);
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(
                du1Rlc->rxCount,
                0,
                "Pending DeliverToDuRlc events scheduled for old DU1 must not fire after switch");
            NS_TEST_ASSERT_MSG_EQ(f1u->GetStats().forwardedTxSduCount,
                                  3,
                                  "All 3 in-flight unacknowledged TX SDUs must be forwarded");
            NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxCount,
                                  3,
                                  "Target DU2 RLC must receive all 3 forwarded TX SDUs");
            const uint32_t expSizes[3] = {201, 202, 203};
            const uint8_t expMarkers[3] = {0x11, 0x12, 0x13};
            if (du2Rlc->receivedSns.size() == 3)
            {
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns[i], i, "Preserved SN on DU2");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedRntis[i], 9, "Target RNTI on DU2");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedLcids[i], 5, "Target LCID on DU2");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedPayloadSizes[i],
                                          expSizes[i],
                                          "Payload size on DU2");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[i],
                                          expMarkers[i],
                                          "Payload marker on DU2");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxTimes[i],
                                          MilliSeconds(28),
                                          "Forwarded SDUs must arrive at DU2 after 8 ms delay");
                }
            }
        }

        // --- Sub-case 2B: Cancel pending DeliverToDuRlc with DiscardTimer=0 and DDDS disabled ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(30));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Scheduled to arrive at DU1 at t=40 ms
            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p0{CreateMarkedSdu(1000, 0x11), 1, 3};
                NrPdcpSapProvider::TransmitPdcpSduParameters p1{CreateMarkedSdu(1000, 0x12), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p0);
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p1);
            });

            // Switch at t=20 ms (new DU2 delay = 25 ms)
            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(
                    du2Rlc,
                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(25)),
                    11,
                    3);
            });

            // Send post-HO SN 2 at t=22 ms -> scheduled on DU2 for t=47 ms (1003 B in-flight)
            Simulator::Schedule(MilliSeconds(22), [cuPdcp]() {
                cuPdcp->SetRnti(11);
                cuPdcp->SetLcId(3);
                NrPdcpSapProvider::TransmitPdcpSduParameters p2{CreateMarkedSdu(1000, 0x13), 11, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p2);
            });

            // Sample DU2 in-flight bytes at t=42 ms (after stale 40 ms DU1 event, before 47 ms DU2)
            uint32_t inFlightAt42Ms = 0;
            Simulator::Schedule(MilliSeconds(42), [&inFlightAt42Ms, f1u]() {
                inFlightAt42Ms = f1u->GetDuInFlightBytes();
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(
                du1Rlc->rxCount,
                0,
                "Stale DeliverToDuRlc events must not fire on old DU1 even when DiscardTimer=0");
            NS_TEST_ASSERT_MSG_GT_OR_EQ(
                inFlightAt42Ms,
                1003U,
                "Cancelled DU1 DeliverToDuRlc events must not decrement new DU2 in-flight bytes");
            bool foundPostHoSn2 = false;
            for (size_t i = 0; i < du2Rlc->receivedSns.size(); ++i)
            {
                if (du2Rlc->receivedSns[i] == 2)
                {
                    foundPostHoSn2 = true;
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxTimes[i],
                                          MilliSeconds(47),
                                          "Post-HO SN 2 must arrive at DU2 at 22 + 25 ms");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedRntis[i], 11, "Post-HO RNTI");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedLcids[i], 3, "Post-HO LCID");
                }
            }
            NS_TEST_ASSERT_MSG_EQ(foundPostHoSn2,
                                  true,
                                  "Post-HO SN 2 must be delivered to target DU2 RLC");
        }

        // --- Sub-case 2C-i: Cancel DeliverToDuRlc scheduled by FlushCuPacingQueue ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(500)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(1500));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(1500));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(20));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // At t=5 ms: SN 0 scheduled directly for t=25 ms; SN 1 queued in m_cuPacingQueue.
            // At t=10 ms: DDDS feedback drains credit and schedules FlushCuPacingQueue for t=30 ms.
            // At t=30 ms: FlushCuPacingQueue schedules DeliverToDuRlc(SN 1, du1Rlc) for t=50 ms.
            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p0{CreateMarkedSdu(1000, 0x21), 1, 3};
                NrPdcpSapProvider::TransmitPdcpSduParameters p1{CreateMarkedSdu(1000, 0x22), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p0);
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p1);
            });

            // Switch at t=35 ms (after SN 0 arrived at 25 ms, before flushed SN 1 arrives at 50 ms)
            Simulator::Schedule(MilliSeconds(35), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(
                    du2Rlc,
                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(6)),
                    14,
                    4);
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(
                du1Rlc->rxCount,
                1,
                "DeliverToDuRlc scheduled by FlushCuPacingQueue for DU1 must be cancelled");
            NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxCount,
                                  2,
                                  "Both unacknowledged SDUs (SN 0 and SN 1) must reach DU2");
            if (du2Rlc->receivedSns.size() == 2)
            {
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns[0], 0, "Forwarded SN 0 on DU2");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns[1], 1, "Forwarded SN 1 on DU2");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[0], 0x21, "SN 0 marker");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[1], 0x22, "SN 1 marker");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedRntis[0], 14, "Target RNTI on DU2");
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedLcids[0], 4, "Target LCID on DU2");
            }
        }

        // --- Sub-case 2C-ii: Deduplication between m_cuPacingQueue and GetBufferedTxSdus() ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(500)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(2500));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(20));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // At t=12 ms: SN 0 & 1 are scheduled in-flight to DU1 (t=32 ms); SN 2 & 3 wait in
            // m_cuPacingQueue; all 4 are buffered in CU NrPdcp.
            Simulator::Schedule(MilliSeconds(12), [cuPdcp]() {
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000 + i, static_cast<uint8_t>(0x31 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Switch at t=15 ms (before t=32 ms delivery to DU1)
            Simulator::Schedule(MilliSeconds(15), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(
                    du2Rlc,
                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(6)),
                    12,
                    4);
            });

            Simulator::Stop(MilliSeconds(200));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(
                du1Rlc->rxCount,
                0,
                "In-flight SN 0 and SN 1 to old DU1 must be cancelled on SwitchDuBearer");
            NS_TEST_ASSERT_MSG_EQ(
                du2Rlc->rxCount,
                4,
                "DU2 must receive SN 0..3 exactly once without duplicating pacing-queue entries");
            NS_TEST_ASSERT_MSG_GT_OR_EQ(
                f1u->GetStats().forwardedTxSduCount,
                2U,
                "Forwarded TX SDU counter must reflect in-flight SDUs recovered on DU2");
            NS_TEST_ASSERT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0,
                                  "CU pacing queue must drain completely on DU2");
            if (du2Rlc->receivedSns.size() == 4)
            {
                NS_TEST_ASSERT_MSG_EQ(du2Rlc->rxTimes.front(),
                                      MilliSeconds(21),
                                      "First forwarded wave must arrive at DU2 after 6 ms delay");
                NS_TEST_ASSERT_MSG_GT(
                    du2Rlc->rxTimes.back(),
                    MilliSeconds(21),
                    "Merged forwarded + queued SDUs must respect DU2 DDDS desired buffer budget");

                for (uint32_t i = 0; i < 4; ++i)
                {
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedSns[i],
                                          i,
                                          "DU2 must receive SN 0..3 in ascending PDCP SN order");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedPayloadSizes[i],
                                          1000 + i,
                                          "DU2 payload size must match original SDU");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[i],
                                          static_cast<uint8_t>(0x31 + i),
                                          "DU2 payload marker must match original SDU");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedRntis[i], 12, "Target RNTI on DU2");
                    NS_TEST_ASSERT_MSG_EQ(du2Rlc->receivedLcids[i], 4, "Target LCID on DU2");
                }
            }
        }
    }
};

/**
 * @brief Time-varying F1-C delay provider simulating an approaching LEO satellite whose one-way
 *        feeder delay shrinks from 15 ms (t <= 50 ms) to 5 ms (t > 50 ms).
 *
 * @return Simulated F1-C one-way propagation delay at the current simulation time.
 */
Time
ShrinkingF1DelayProvider()
{
    return (Simulator::Now() <= MilliSeconds(50)) ? MilliSeconds(15) : MilliSeconds(5);
}

/**
 * @ingroup tests
 * @brief Spy NrGnbRrcSapUser tracking DU UE context lifetime, DL RRC ordering, and post-dispose
 *        callbacks without dereferencing removed UE entries.
 */
class RecordingGnbRrcSapUser : public NrGnbRrcSapUser
{
  public:
    void SetupUe(uint16_t rnti, SetupUeParameters /*params*/) override
    {
        ++m_orderSeq;
        if (markDisposed)
        {
            ++callbacksAfterDispose;
            return;
        }
        activeRntis.insert(rnti);
        ++setupCount;
        setupCountByRnti[rnti]++;
    }

    void RemoveUe(uint16_t rnti) override
    {
        ++m_orderSeq;
        if (markDisposed)
        {
            ++callbacksAfterDispose;
            return;
        }
        ++removeCount;
        removeTime = Simulator::Now();
        removeOrder = m_orderSeq;
        activeRntis.erase(rnti);
    }

    void SendSystemInformation(uint16_t /*cellId*/, SystemInformation /*msg*/) override
    {
        ++m_orderSeq;
        if (markDisposed)
        {
            ++callbacksAfterDispose;
            return;
        }
        ++sysInfoCount;
    }

    void SendRrcConnectionSetup(uint16_t rnti, RrcConnectionSetup /*msg*/) override
    {
        RecordUeDlMessage(rnti, setupDlCount);
    }

    void SendRrcConnectionReconfiguration(uint16_t rnti,
                                          RrcConnectionReconfiguration /*msg*/) override
    {
        RecordUeDlMessage(rnti, reconfDlCount);
    }

    void SendRrcConnectionReestablishment(uint16_t rnti,
                                          RrcConnectionReestablishment /*msg*/) override
    {
        RecordUeDlMessage(rnti, reestDlCount);
    }

    void SendRrcConnectionReestablishmentReject(uint16_t rnti,
                                                RrcConnectionReestablishmentReject /*msg*/) override
    {
        RecordUeDlMessage(rnti, reestRejectDlCount);
    }

    void SendRrcConnectionRelease(uint16_t rnti, RrcConnectionRelease /*msg*/) override
    {
        ++m_orderSeq;
        if (markDisposed)
        {
            ++callbacksAfterDispose;
            return;
        }
        ++releaseCount;
        releaseTime = Simulator::Now();
        releaseOrder = m_orderSeq;
        if (activeRntis.find(rnti) == activeRntis.end())
        {
            ++dlAfterRemoveCount;
        }
        if (setupCountByRnti[rnti] >= 2)
        {
            ++releasesAfterSecondSetup;
        }
    }

    void SendRrcConnectionReject(uint16_t rnti, RrcConnectionReject /*msg*/) override
    {
        RecordUeDlMessage(rnti, rejectDlCount);
    }

    Ptr<Packet> EncodeHandoverPreparationInformation(HandoverPreparationInfo /*msg*/) override
    {
        return Create<Packet>();
    }

    HandoverPreparationInfo DecodeHandoverPreparationInformation(Ptr<Packet> /*p*/) override
    {
        return HandoverPreparationInfo{};
    }

    Ptr<Packet> EncodeHandoverCommand(RrcConnectionReconfiguration /*msg*/) override
    {
        return Create<Packet>();
    }

    RrcConnectionReconfiguration DecodeHandoverCommand(Ptr<Packet> /*p*/) override
    {
        return RrcConnectionReconfiguration{};
    }

    std::set<uint16_t> activeRntis;            ///< RNTIs currently active at the DU
    std::map<uint16_t, uint32_t> setupCountByRnti; ///< SetupUe invocations per RNTI
    uint32_t setupCount{0};                    ///< Total SetupUe calls
    uint32_t removeCount{0};                   ///< Total RemoveUe calls
    uint32_t sysInfoCount{0};                  ///< Total SendSystemInformation calls
    uint32_t setupDlCount{0};                  ///< Total SendRrcConnectionSetup calls
    uint32_t reconfDlCount{0};                 ///< Total SendRrcConnectionReconfiguration calls
    uint32_t reestDlCount{0};                  ///< Total SendRrcConnectionReestablishment calls
    uint32_t reestRejectDlCount{0};            ///< Total SendRrcConnectionReestablishmentReject calls
    uint32_t releaseCount{0};                  ///< Total SendRrcConnectionRelease calls
    uint32_t rejectDlCount{0};                 ///< Total SendRrcConnectionReject calls
    uint32_t dlAfterRemoveCount{0};            ///< UE DL RRC calls received after RemoveUe
    uint32_t releasesAfterSecondSetup{0};      ///< Stale release calls delivered after RNTI reuse
    uint32_t callbacksAfterDispose{0};         ///< Callbacks received after proxy DoDispose
    bool markDisposed{false};                  ///< Set true once proxy Dispose() is called
    Time releaseTime{Seconds(0)};              ///< Timestamp of last SendRrcConnectionRelease
    Time removeTime{Seconds(0)};               ///< Timestamp of last RemoveUe
    uint64_t releaseOrder{0};                  ///< Sequence number of last SendRrcConnectionRelease
    uint64_t removeOrder{0};                   ///< Sequence number of last RemoveUe

  private:
    /**
     * Record a UE-associated DL RRC message and flag delivery after DU context removal.
     *
     * @param rnti Target UE C-RNTI.
     * @param counter Per-message counter to increment.
     */
    void RecordUeDlMessage(uint16_t rnti, uint32_t& counter)
    {
        ++m_orderSeq;
        if (markDisposed)
        {
            ++callbacksAfterDispose;
            return;
        }
        ++counter;
        if (activeRntis.find(rnti) == activeRntis.end())
        {
            ++dlAfterRemoveCount;
        }
    }

    uint64_t m_orderSeq{0}; ///< Monotonic callback order counter
};

/**
 * @ingroup tests
 * @brief RAII cleanup guard detaching SAP pointers and disposing F1-C proxy unit-test objects
 *        before stack-allocated spy mocks unwind.
 */
struct F1CProxyUnitCleanupGuard
{
    Ptr<NrNtnF1CProxy>& f1c;             ///< F1-C proxy under test
    Ptr<NrGnbNetDevice>& gnbDev;         ///< Lightweight gNB device container
    Ptr<NrGnbRrc>& gnbRrc;               ///< Lightweight gNB RRC instance
    Ptr<nr::NrGnbRrcProtocolReal>& proto; ///< Aggregated RRC protocol instance

    /**
     * Detach raw SAPs, dispose objects, and destroy Simulator state cleanly.
     */
    ~F1CProxyUnitCleanupGuard()
    {
        if (f1c)
        {
            f1c->SetDelayProvider(NrNtnF1CProxy::DelayProviderCallback());
            f1c->Dispose();
            f1c = nullptr;
        }
        if (proto)
        {
            proto->SetNrGnbRrcSapProvider(nullptr);
            proto = nullptr;
        }
        if (gnbRrc)
        {
            gnbRrc->SetNrGnbRrcSapUser(nullptr);
        }
        if (gnbDev)
        {
            gnbDev->Dispose();
            gnbDev = nullptr;
        }
        gnbRrc = nullptr;
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.473 Sec. 8.3.3 & Sec. 8.4.1 F1-C RemoveUe ordering against delayed
 *        DL RRC message transfers, shrinking feeder delay FIFO ordering, RNTI reuse safety, and
 *        DoDispose() EventId cancellation.
 */
class NrNtnF1CProxyRemoveUeOrderingAndDisposeTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1CProxyRemoveUeOrderingAndDisposeTestCase()
        : TestCase("NrNtnF1CProxy RemoveUe ordering with delayed DL RRC transfers, shrinking "
                   "feeder delay, RNTI reuse, and DoDispose EventId cancellation")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case 1A: SendRrcConnectionRelease followed synchronously by RemoveUe ---
        {
            Config::Reset();
            RecordingGnbRrcSapUser spy;
            Ptr<NrGnbNetDevice> gnbDev = CreateObject<NrGnbNetDevice>();
            Ptr<NrGnbRrc> gnbRrc = CreateObject<NrGnbRrc>();
            Ptr<nr::NrGnbRrcProtocolReal> proto = CreateObject<nr::NrGnbRrcProtocolReal>();
            Ptr<NrNtnF1CProxy> f1c = CreateObject<NrNtnF1CProxy>();
            F1CProxyUnitCleanupGuard guard{f1c, gnbDev, gnbRrc, proto};

            gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                                 PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));
            gnbRrc->AggregateObject(proto);
            gnbRrc->SetNrGnbRrcSapUser(&spy);
            gnbDev->SetRrc(gnbRrc);

            f1c->SetFixedOneWayDelay(MilliSeconds(10));
            NS_TEST_ASSERT_MSG_EQ(f1c->Install(gnbDev),
                                  true,
                                  "NrNtnF1CProxy::Install must succeed with NrGnbRrcProtocolReal");

            Simulator::Schedule(MilliSeconds(20), [f1c]() {
                NrGnbRrcSapUser::SetupUeParameters params{};
                f1c->SetupUe(1, params);
            });
            Simulator::Schedule(MilliSeconds(50), [f1c]() {
                NrRrcSap::RrcConnectionRelease relMsg{};
                relMsg.rrcTransactionIdentifier = 1;
                f1c->SendRrcConnectionRelease(1, relMsg);
                f1c->RemoveUe(1);
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(spy.releaseCount,
                                  1U,
                                  "[1A] SendRrcConnectionRelease must reach DU once");
            NS_TEST_EXPECT_MSG_EQ(spy.removeCount,
                                  1U,
                                  "[1A] RemoveUe must tear down DU UE context once");
            NS_TEST_EXPECT_MSG_EQ(spy.releaseTime,
                                  MilliSeconds(60),
                                  "[1A] SendRrcConnectionRelease must incur 10 ms F1-C delay");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spy.removeTime,
                MilliSeconds(60),
                "[1A] RemoveUe must not tear down DU UE context before F1-C feeder delay");
            NS_TEST_EXPECT_MSG_LT(
                spy.releaseOrder,
                spy.removeOrder,
                "[1A] SendRrcConnectionRelease must be delivered to DU strictly before RemoveUe");
            NS_TEST_EXPECT_MSG_EQ(
                spy.dlAfterRemoveCount,
                0U,
                "[1A] SendRrcConnectionRelease must observe active DU UE context");
            NS_TEST_EXPECT_MSG_EQ(spy.activeRntis.empty(),
                                  true,
                                  "[1A] DU UE context must be removed after release delivery");
        }

        // --- Sub-case 1B: Shrinking dynamic F1-C delay (approaching LEO: 15 ms -> 5 ms) ---
        {
            Config::Reset();
            RecordingGnbRrcSapUser spy;
            Ptr<NrGnbNetDevice> gnbDev = CreateObject<NrGnbNetDevice>();
            Ptr<NrGnbRrc> gnbRrc = CreateObject<NrGnbRrc>();
            Ptr<nr::NrGnbRrcProtocolReal> proto = CreateObject<nr::NrGnbRrcProtocolReal>();
            Ptr<NrNtnF1CProxy> f1c = CreateObject<NrNtnF1CProxy>();
            F1CProxyUnitCleanupGuard guard{f1c, gnbDev, gnbRrc, proto};

            gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                                 PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));
            gnbRrc->AggregateObject(proto);
            gnbRrc->SetNrGnbRrcSapUser(&spy);
            gnbDev->SetRrc(gnbRrc);

            NS_TEST_ASSERT_MSG_EQ(
                f1c->Install(gnbDev, MakeCallback(&ShrinkingF1DelayProvider)),
                true,
                "NrNtnF1CProxy::Install with dynamic delay provider must succeed");

            Simulator::Schedule(MilliSeconds(20), [f1c]() {
                NrGnbRrcSapUser::SetupUeParameters params{};
                f1c->SetupUe(1, params);
            });
            Simulator::Schedule(MilliSeconds(50), [f1c]() {
                NrRrcSap::RrcConnectionRelease relMsg{};
                relMsg.rrcTransactionIdentifier = 2;
                f1c->SendRrcConnectionRelease(1, relMsg);
            });
            Simulator::Schedule(MilliSeconds(51), [f1c]() { f1c->RemoveUe(1); });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(spy.releaseCount, 1U, "[1B] Release must reach DU once");
            NS_TEST_EXPECT_MSG_EQ(spy.removeCount, 1U, "[1B] RemoveUe must reach DU once");
            NS_TEST_EXPECT_MSG_EQ(spy.releaseTime,
                                  MilliSeconds(65),
                                  "[1B] Release must arrive at 50 + 15 ms");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spy.removeTime,
                MilliSeconds(65),
                "[1B] RemoveUe must not overtake earlier in-flight release when delay shrinks");
            NS_TEST_EXPECT_MSG_LT(
                spy.releaseOrder,
                spy.removeOrder,
                "[1B] Release must execute before RemoveUe even under shrinking delay");
            NS_TEST_EXPECT_MSG_EQ(spy.dlAfterRemoveCount,
                                  0U,
                                  "[1B] Release must not arrive after RemoveUe");
            NS_TEST_EXPECT_MSG_EQ(spy.activeRntis.empty(),
                                  true,
                                  "[1B] DU UE context must be torn down after release");
        }

        // --- Sub-case 1C: In-flight Setup/Reconf/Reject/Reest/ReestReject on RemoveUe ---
        {
            Config::Reset();
            RecordingGnbRrcSapUser spy;
            Ptr<NrGnbNetDevice> gnbDev = CreateObject<NrGnbNetDevice>();
            Ptr<NrGnbRrc> gnbRrc = CreateObject<NrGnbRrc>();
            Ptr<nr::NrGnbRrcProtocolReal> proto = CreateObject<nr::NrGnbRrcProtocolReal>();
            Ptr<NrNtnF1CProxy> f1c = CreateObject<NrNtnF1CProxy>();
            F1CProxyUnitCleanupGuard guard{f1c, gnbDev, gnbRrc, proto};

            gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                                 PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));
            gnbRrc->AggregateObject(proto);
            gnbRrc->SetNrGnbRrcSapUser(&spy);
            gnbDev->SetRrc(gnbRrc);

            f1c->SetFixedOneWayDelay(MilliSeconds(20));
            NS_TEST_ASSERT_MSG_EQ(f1c->Install(gnbDev), true, "F1-C proxy install must succeed");

            Simulator::Schedule(MilliSeconds(10), [f1c]() {
                NrGnbRrcSapUser::SetupUeParameters params{};
                f1c->SetupUe(2, params);
            });
            Simulator::Schedule(MilliSeconds(20), [f1c]() {
                f1c->SendRrcConnectionSetup(2, NrRrcSap::RrcConnectionSetup{});
                f1c->SendRrcConnectionReconfiguration(2, NrRrcSap::RrcConnectionReconfiguration{});
                f1c->SendRrcConnectionReject(2, NrRrcSap::RrcConnectionReject{});
                f1c->SendRrcConnectionReestablishment(2, NrRrcSap::RrcConnectionReestablishment{});
                f1c->SendRrcConnectionReestablishmentReject(
                    2,
                    NrRrcSap::RrcConnectionReestablishmentReject{});
            });
            Simulator::Schedule(MilliSeconds(25), [f1c]() { f1c->RemoveUe(2); });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                spy.dlAfterRemoveCount,
                0U,
                "[1C] No in-flight Setup/Reconfiguration/Reject/Reestablishment message may be "
                "delivered to DU after RemoveUe tears down the UE context");
            NS_TEST_EXPECT_MSG_EQ(spy.removeCount, 1U, "[1C] RemoveUe must clean up DU context");
            NS_TEST_EXPECT_MSG_EQ(spy.activeRntis.empty(),
                                  true,
                                  "[1C] DU UE context must be empty after removal");
        }

        // --- Sub-case 1D: Same-RNTI reuse while old release/RemoveUe is still in flight ---
        {
            Config::Reset();
            RecordingGnbRrcSapUser spy;
            Ptr<NrGnbNetDevice> gnbDev = CreateObject<NrGnbNetDevice>();
            Ptr<NrGnbRrc> gnbRrc = CreateObject<NrGnbRrc>();
            Ptr<nr::NrGnbRrcProtocolReal> proto = CreateObject<nr::NrGnbRrcProtocolReal>();
            Ptr<NrNtnF1CProxy> f1c = CreateObject<NrNtnF1CProxy>();
            F1CProxyUnitCleanupGuard guard{f1c, gnbDev, gnbRrc, proto};

            gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                                 PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));
            gnbRrc->AggregateObject(proto);
            gnbRrc->SetNrGnbRrcSapUser(&spy);
            gnbDev->SetRrc(gnbRrc);

            f1c->SetFixedOneWayDelay(MilliSeconds(20));
            NS_TEST_ASSERT_MSG_EQ(f1c->Install(gnbDev), true, "F1-C proxy install must succeed");

            Simulator::Schedule(MilliSeconds(10), [f1c]() {
                f1c->SetupUe(3, NrGnbRrcSapUser::SetupUeParameters{});
            });
            Simulator::Schedule(MilliSeconds(20), [f1c]() {
                NrRrcSap::RrcConnectionRelease relMsg{};
                relMsg.rrcTransactionIdentifier = 1;
                f1c->SendRrcConnectionRelease(3, relMsg);
                f1c->RemoveUe(3);
            });
            Simulator::Schedule(MilliSeconds(25), [f1c]() {
                f1c->SetupUe(3, NrGnbRrcSapUser::SetupUeParameters{});
            });

            Simulator::Stop(MilliSeconds(80));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                spy.activeRntis.count(3),
                1U,
                "[1D] Stale delayed RemoveUe must not tear down a newly SetupUe-allocated RNTI");
            NS_TEST_EXPECT_MSG_EQ(
                spy.releasesAfterSecondSetup,
                0U,
                "[1D] Stale in-flight RrcConnectionRelease must not hit a reused RNTI");
            NS_TEST_EXPECT_MSG_EQ(spy.dlAfterRemoveCount,
                                  0U,
                                  "[1D] No DL RRC message may be delivered after RemoveUe");
        }

        // --- Sub-case 1E: DoDispose() cancels all pending DL F1-C EventIds ---
        {
            Config::Reset();
            RecordingGnbRrcSapUser spy;
            Ptr<NrGnbNetDevice> gnbDev = CreateObject<NrGnbNetDevice>();
            Ptr<NrGnbRrc> gnbRrc = CreateObject<NrGnbRrc>();
            Ptr<nr::NrGnbRrcProtocolReal> proto = CreateObject<nr::NrGnbRrcProtocolReal>();
            Ptr<NrNtnF1CProxy> f1c = CreateObject<NrNtnF1CProxy>();
            F1CProxyUnitCleanupGuard guard{f1c, gnbDev, gnbRrc, proto};

            gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                                 PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));
            gnbRrc->AggregateObject(proto);
            gnbRrc->SetNrGnbRrcSapUser(&spy);
            gnbDev->SetRrc(gnbRrc);

            f1c->SetFixedOneWayDelay(MilliSeconds(20));
            NS_TEST_ASSERT_MSG_EQ(f1c->Install(gnbDev), true, "F1-C proxy install must succeed");

            Simulator::Schedule(MilliSeconds(10), [f1c]() {
                f1c->SetupUe(4, NrGnbRrcSapUser::SetupUeParameters{});
                f1c->SendSystemInformation(1, NrRrcSap::SystemInformation{});
                f1c->SendRrcConnectionSetup(4, NrRrcSap::RrcConnectionSetup{});
                f1c->SendRrcConnectionReconfiguration(4, NrRrcSap::RrcConnectionReconfiguration{});
                f1c->SendRrcConnectionReestablishment(4, NrRrcSap::RrcConnectionReestablishment{});
                f1c->SendRrcConnectionReestablishmentReject(
                    4,
                    NrRrcSap::RrcConnectionReestablishmentReject{});
                f1c->SendRrcConnectionRelease(4, NrRrcSap::RrcConnectionRelease{});
                f1c->SendRrcConnectionReject(4, NrRrcSap::RrcConnectionReject{});
                f1c->RemoveUe(4);
            });
            Simulator::Schedule(MilliSeconds(15), [f1c, &spy]() {
                f1c->Dispose();
                spy.markDisposed = true;
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                spy.callbacksAfterDispose,
                0U,
                "[1E] NrNtnF1CProxy::DoDispose() must cancel all pending DL F1-C EventIds");
        }
    }
};

/**
 * @ingroup tests
 * @brief Trace observer capturing UE/gNB establishment, release timing, and UL measurement report
 *        delivery for live REGENERATIVE_DU F1-C tests.
 */
struct F1CReleaseLiveObserver
{
    Ptr<NrNtnF1CProxy> f1cProxy; ///< Active satellite F1-C proxy
    Ptr<NrGnbRrc> gnbRrc;        ///< Satellite gNB RRC
    Ptr<NrUeRrc> ueRrc;          ///< Ground UE RRC
    Ptr<NrEpcUeNas> ueNas;       ///< Ground UE NAS

    bool ueEstablished{false};           ///< True once UE ConnectionEstablished trace fires
    bool gnbEstablished{false};          ///< True once gNB ConnectionEstablished trace fires
    uint16_t attachedRnti{0};            ///< Assigned C-RNTI on gNB
    Time ueEstablishedTime{Seconds(0)};  ///< Timestamp of UE ConnectionEstablished
    Time gnbEstablishedTime{Seconds(0)}; ///< Timestamp of gNB ConnectionEstablished
    Time feederDelayAtUeEst{Seconds(0)}; ///< Feeder one-way delay sampled at UE establishment

    bool releaseTriggered{false};        ///< True once SendRrcConnectionRelease was triggered
    bool ueConnectedAtTrigger{false};    ///< True if UE was CONNECTED_NORMALLY at trigger time
    Time triggerTime{Seconds(0)};        ///< Timestamp when gNB initiated UE release
    Time feederDelayAtRelease{Seconds(0)}; ///< Feeder one-way delay sampled at release trigger
    uint64_t ulCountBeforeRelease{0};    ///< F1-C UL count right before release trigger
    uint64_t dlCountBeforeRelease{0};    ///< F1-C DL count right before release trigger

    bool ueReceivedRelease{false}; ///< True when UE entered RLF_CONNECTION_RELEASE after trigger
    Time ueReleaseTime{Seconds(0)}; ///< Timestamp when UE received RrcConnectionRelease

    bool postReleaseSampled{false}; ///< True once post-release state snapshot was captured
    NrUeRrc::State ueStateAfterRelease{NrUeRrc::CONNECTED_NORMALLY}; ///< UE RRC state post-release
    NrEpcUeNas::State ueNasStateAfterRelease{NrEpcUeNas::ACTIVE};    ///< UE NAS state post-release
    bool gnbHasUeAfterRelease{true}; ///< Whether gNB still holds UeManager post-release

    bool disposeTriggered{false};         ///< True once proxy Dispose() was invoked in UL test
    uint32_t measReportsAfterDispose{0};  ///< UL measurement reports arriving after proxy Dispose
    bool gnbHasUeAfterDisposeCheck{false}; ///< Whether gNB kept UE after disposed UL remove request

    /**
     * Record UE ConnectionEstablished trace timestamp and current feeder delay.
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Assigned C-RNTI.
     */
    void OnUeConnectionEstablished(uint64_t /*imsi*/, uint16_t /*cellId*/, uint16_t /*rnti*/)
    {
        if (!ueEstablished)
        {
            ueEstablished = true;
            ueEstablishedTime = Simulator::Now();
            if (f1cProxy)
            {
                feederDelayAtUeEst = f1cProxy->GetCurrentOneWayDelay();
            }
        }
    }

    /**
     * Record gNB ConnectionEstablished trace and schedule a UE release check 50 ms later.
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Assigned C-RNTI.
     */
    void OnGnbConnectionEstablishedScheduleRelease(uint64_t /*imsi*/,
                                                   uint16_t /*cellId*/,
                                                   uint16_t rnti)
    {
        if (!gnbEstablished)
        {
            gnbEstablished = true;
            attachedRnti = rnti;
            gnbEstablishedTime = Simulator::Now();
            Simulator::Schedule(MilliSeconds(50), &F1CReleaseLiveObserver::TriggerUeRelease, this);
        }
    }

    /**
     * Record gNB ConnectionEstablished trace and schedule the UL DoDispose() cancellation test.
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Assigned C-RNTI.
     */
    void OnGnbConnectionEstablishedScheduleUlDispose(uint64_t /*imsi*/,
                                                     uint16_t /*cellId*/,
                                                     uint16_t rnti)
    {
        if (!gnbEstablished)
        {
            gnbEstablished = true;
            attachedRnti = rnti;
            gnbEstablishedTime = Simulator::Now();
            Simulator::Schedule(MilliSeconds(50),
                                &F1CReleaseLiveObserver::EnqueuePendingUlThenDispose,
                                this);
        }
    }

    /**
     * Record UE RLF_CONNECTION_RELEASE triggered by RrcConnectionRelease reception.
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti UE C-RNTI.
     * @param oldState Previous UE RRC state.
     * @param cause RLF cause string token.
     * @param t310ElapsedMs Elapsed T310 duration in ms.
     * @param msSinceLastHoSuccess Elapsed time since last HO in ms.
     */
    void OnUeRlfCause(uint64_t /*imsi*/,
                      uint16_t /*cellId*/,
                      uint16_t /*rnti*/,
                      uint16_t /*oldState*/,
                      std::string cause,
                      int64_t /*t310ElapsedMs*/,
                      int64_t /*msSinceLastHoSuccess*/)
    {
        if (releaseTriggered && !ueReceivedRelease && cause == "CONNECTION_RELEASE")
        {
            ueReceivedRelease = true;
            ueReleaseTime = Simulator::Now();
        }
    }

    /**
     * Record UL measurement reports reaching NrGnbRrc after F1-C proxy disposal.
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti UE C-RNTI.
     * @param msg Received measurement report.
     */
    void OnGnbRecvMeasurementReport(uint64_t /*imsi*/,
                                    uint16_t /*cellId*/,
                                    uint16_t /*rnti*/,
                                    NrRrcSap::MeasurementReport /*msg*/)
    {
        if (disposeTriggered)
        {
            ++measReportsAfterDispose;
        }
    }

    /**
     * Trigger gNB-initiated UE release via NrUeManager::SendRrcConnectionRelease().
     */
    void TriggerUeRelease()
    {
        if (!gnbRrc || !ueRrc || !f1cProxy || !gnbRrc->HasUeManager(attachedRnti))
        {
            return;
        }
        releaseTriggered = true;
        triggerTime = Simulator::Now();
        ueConnectedAtTrigger = (ueRrc->GetState() == NrUeRrc::CONNECTED_NORMALLY);
        feederDelayAtRelease = f1cProxy->GetCurrentOneWayDelay();
        ulCountBeforeRelease = f1cProxy->GetUlF1cMessageCount();
        dlCountBeforeRelease = f1cProxy->GetDlF1cMessageCount();

        gnbRrc->GetUeManager(attachedRnti)->SendRrcConnectionRelease();
        Simulator::Schedule(MilliSeconds(80), &F1CReleaseLiveObserver::SamplePostRelease, this);
    }

    /**
     * Snapshot UE RRC, UE NAS, and gNB UE context state after release propagation.
     */
    void SamplePostRelease()
    {
        postReleaseSampled = true;
        if (ueRrc)
        {
            ueStateAfterRelease = ueRrc->GetState();
        }
        if (ueNas)
        {
            ueNasStateAfterRelease = ueNas->GetState();
        }
        if (gnbRrc)
        {
            gnbHasUeAfterRelease = gnbRrc->HasUeManager(attachedRnti);
        }
    }

    /**
     * Enqueue delayed UL F1-C messages on the active proxy and dispose it before delivery.
     */
    void EnqueuePendingUlThenDispose()
    {
        if (!f1cProxy || !gnbRrc || !gnbRrc->HasUeManager(attachedRnti))
        {
            return;
        }
        f1cProxy->SetDelayProvider(MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(40)));
        NrRrcSap::MeasurementReport mr{};
        mr.measResults.measId = 1;
        mr.measResults.haveMeasResultNeighCells = false;
        f1cProxy->RecvMeasurementReport(attachedRnti, mr);
        f1cProxy->RecvIdealUeContextRemoveRequest(attachedRnti);

        Simulator::Schedule(MilliSeconds(10), &F1CReleaseLiveObserver::DisposeProxy, this);
        Simulator::Schedule(MilliSeconds(60), &F1CReleaseLiveObserver::SamplePostDispose, this);
    }

    /**
     * Dispose the F1-C proxy while UL events remain pending in Simulator.
     */
    void DisposeProxy()
    {
        disposeTriggered = true;
        if (f1cProxy)
        {
            f1cProxy->Dispose();
        }
    }

    /**
     * Verify whether pending UL events bypassed DoDispose() cancellation.
     */
    void SamplePostDispose()
    {
        if (gnbRrc)
        {
            gnbHasUeAfterDisposeCheck = gnbRrc->HasUeManager(attachedRnti);
        }
    }
};

/**
 * @ingroup tests
 * @brief RAII guard releasing observer smart pointers and destroying Simulator state before the
 *        stack-allocated observer unwinds.
 */
struct F1CLiveCleanupGuard
{
    F1CReleaseLiveObserver& obs; ///< Observer holding live ns-3 pointers

    /**
     * Dispose F1-C proxy, release observer pointers, and destroy Simulator state cleanly.
     */
    ~F1CLiveCleanupGuard()
    {
        if (obs.f1cProxy)
        {
            obs.f1cProxy->Dispose();
            obs.f1cProxy = nullptr;
        }
        obs.gnbRrc = nullptr;
        obs.ueRrc = nullptr;
        obs.ueNas = nullptr;
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify end-to-end REGENERATIVE_DU UE release under Real RRC (NrNtnHelper default) and
 *        UL F1-C EventId cancellation on NrNtnF1CProxy::DoDispose().
 */
class NrNtnF1CProxyUeReleaseRealRrcTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1CProxyUeReleaseRealRrcTestCase()
        : TestCase("REGENERATIVE_DU Real RRC UE release delivers RrcConnectionRelease across F1-C "
                   "before RemoveUe teardown and DoDispose cancels pending UL EventIds")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case 2A: Live REGENERATIVE_DU Real RRC UE release ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1CReleaseLiveObserver obs;
            F1CLiveCleanupGuard simGuard{obs};

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
            ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
            ntnHelper->SetUseIdealRrc(false);

            NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
            NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                                  1U,
                                  "[2A] REGENERATIVE_DU must install NrNtnF1SplitManager");

            Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
            obs.f1cProxy = res.f1SplitManagers[0]->GetF1CProxy();
            obs.gnbRrc = gnbDev->GetRrc();
            obs.ueRrc = ueDev->GetRrc();
            obs.ueNas = ueDev->GetNas();

            NS_TEST_ASSERT_MSG_NE(obs.f1cProxy, nullptr, "[2A] F1-C proxy must be installed");
            obs.gnbRrc->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeCallback(&F1CReleaseLiveObserver::OnGnbConnectionEstablishedScheduleRelease,
                             &obs));
            obs.ueRrc->TraceConnectWithoutContext(
                "RadioLinkFailureCause",
                MakeCallback(&F1CReleaseLiveObserver::OnUeRlfCause, &obs));

            Simulator::Stop(Seconds(0.8));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(obs.gnbEstablished,
                                  true,
                                  "[2A] Real RRC UE must complete initial attach in REGENERATIVE_DU");
            NS_TEST_EXPECT_MSG_EQ(obs.releaseTriggered,
                                  true,
                                  "[2A] UE release trigger must execute");
            NS_TEST_EXPECT_MSG_EQ(obs.ueConnectedAtTrigger,
                                  true,
                                  "[2A] UE must be in CONNECTED_NORMALLY before release");
            NS_TEST_EXPECT_MSG_GT(obs.feederDelayAtRelease,
                                  MilliSeconds(1),
                                  "[2A] LEO 600 km F1-C feeder delay must exceed 1 ms");
            NS_TEST_EXPECT_MSG_GT(obs.f1cProxy->GetDlF1cMessageCount(),
                                  obs.dlCountBeforeRelease,
                                  "[2A] SendRrcConnectionRelease must traverse F1-C proxy");
            NS_TEST_EXPECT_MSG_EQ(
                obs.ueReceivedRelease,
                true,
                "[2A] Real RRC UE must receive RrcConnectionRelease instead of dropping or "
                "crashing after synchronous RemoveUe");
            if (obs.ueReceivedRelease)
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    obs.ueReleaseTime,
                    obs.triggerTime + obs.feederDelayAtRelease,
                    "[2A] UE RrcConnectionRelease reception must incur F1-C feeder delay");
            }
            NS_TEST_EXPECT_MSG_EQ(obs.postReleaseSampled,
                                  true,
                                  "[2A] Post-release state snapshot must execute");
            NS_TEST_EXPECT_MSG_NE(obs.ueStateAfterRelease,
                                  NrUeRrc::CONNECTED_NORMALLY,
                                  "[2A] Real RRC UE must not remain stranded in CONNECTED_NORMALLY");
            NS_TEST_EXPECT_MSG_EQ(obs.ueNasStateAfterRelease,
                                  NrEpcUeNas::OFF,
                                  "[2A] UE NAS must transition to OFF on connection release");
            NS_TEST_EXPECT_MSG_EQ(obs.gnbHasUeAfterRelease,
                                  false,
                                  "[2A] gNB must remove UE context after release");
        }

        // --- Sub-case 2B: NrNtnF1CProxy::DoDispose() cancels pending UL F1-C EventIds ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1CReleaseLiveObserver obs;
            F1CLiveCleanupGuard simGuard{obs};

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
            ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
            ntnHelper->SetUseIdealRrc(false);

            NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
            NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                                  1U,
                                  "[2B] REGENERATIVE_DU must install NrNtnF1SplitManager");

            Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            obs.f1cProxy = res.f1SplitManagers[0]->GetF1CProxy();
            obs.gnbRrc = gnbDev->GetRrc();

            NS_TEST_ASSERT_MSG_NE(obs.f1cProxy, nullptr, "[2B] F1-C proxy must be installed");
            obs.gnbRrc->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeCallback(&F1CReleaseLiveObserver::OnGnbConnectionEstablishedScheduleUlDispose,
                             &obs));
            obs.gnbRrc->TraceConnectWithoutContext(
                "RecvMeasurementReport",
                MakeCallback(&F1CReleaseLiveObserver::OnGnbRecvMeasurementReport, &obs));

            Simulator::Stop(Seconds(0.8));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(obs.gnbEstablished,
                                  true,
                                  "[2B] UE must establish RRC connection before UL dispose check");
            NS_TEST_EXPECT_MSG_EQ(obs.disposeTriggered,
                                  true,
                                  "[2B] F1-C proxy Dispose() must have been invoked");
            NS_TEST_EXPECT_MSG_EQ(
                obs.measReportsAfterDispose,
                0U,
                "[2B] Pending UL RecvMeasurementReport must be cancelled by DoDispose()");
            NS_TEST_EXPECT_MSG_EQ(
                obs.gnbHasUeAfterDisposeCheck,
                true,
                "[2B] Pending UL RecvIdealUeContextRemoveRequest must be cancelled by DoDispose()");
        }
    }
};

/**
 * @ingroup tests
 * @brief Verify Ideal RRC mode in REGENERATIVE_DU routes all UL RRC messages through
 *        NrNtnF1CProxy with F1-C feeder delay and delivers RrcConnectionRelease before RemoveUe.
 */
class NrNtnF1CProxyIdealRrcUlAndReleaseTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1CProxyIdealRrcUlAndReleaseTestCase()
        : TestCase("REGENERATIVE_DU Ideal RRC routes UL RRC messages through NrNtnF1CProxy with "
                   "feeder delay and delivers RrcConnectionRelease before DU RemoveUe")
    {
    }

  private:
    void DoRun() override
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        F1CReleaseLiveObserver obs;
        F1CLiveCleanupGuard simGuard{obs};

        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
        ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
        ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
        ntnHelper->SetUseIdealRrc(true);

        NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
        NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                              1U,
                              "[Ideal] REGENERATIVE_DU must install NrNtnF1SplitManager");

        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
        obs.f1cProxy = res.f1SplitManagers[0]->GetF1CProxy();
        obs.gnbRrc = gnbDev->GetRrc();
        obs.ueRrc = ueDev->GetRrc();
        obs.ueNas = ueDev->GetNas();

        NS_TEST_ASSERT_MSG_NE(obs.f1cProxy, nullptr, "[Ideal] F1-C proxy must be installed");
        obs.ueRrc->TraceConnectWithoutContext(
            "ConnectionEstablished",
            MakeCallback(&F1CReleaseLiveObserver::OnUeConnectionEstablished, &obs));
        obs.gnbRrc->TraceConnectWithoutContext(
            "ConnectionEstablished",
            MakeCallback(&F1CReleaseLiveObserver::OnGnbConnectionEstablishedScheduleRelease, &obs));
        obs.ueRrc->TraceConnectWithoutContext(
            "RadioLinkFailureCause",
            MakeCallback(&F1CReleaseLiveObserver::OnUeRlfCause, &obs));

        Simulator::Stop(Seconds(0.8));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(obs.ueEstablished,
                              true,
                              "[Ideal] UE must complete RRC connection setup");
        NS_TEST_EXPECT_MSG_EQ(obs.gnbEstablished,
                              true,
                              "[Ideal] gNB must receive RrcConnectionSetupCompleted");
        NS_TEST_EXPECT_MSG_GT(obs.feederDelayAtUeEst,
                              MilliSeconds(1),
                              "[Ideal] LEO 600 km feeder delay must exceed 1 ms");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            obs.ulCountBeforeRelease,
            3U,
            "[Ideal] NrUeRrcProtocolIdeal must route UL RRC messages (Request, SetupCompleted, "
            "ReconfigurationCompleted) through NrNtnF1CProxy instead of bypassing it");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            obs.gnbEstablishedTime,
            obs.ueEstablishedTime + obs.feederDelayAtUeEst,
            "[Ideal] UL RrcConnectionSetupCompleted must incur F1-C feeder delay, not 0 ms bypass");
        NS_TEST_EXPECT_MSG_GT(obs.f1cProxy->GetDlF1cMessageCount(),
                              obs.dlCountBeforeRelease,
                              "[Ideal] SendRrcConnectionRelease must traverse F1-C proxy");
        NS_TEST_EXPECT_MSG_EQ(
            obs.ueReceivedRelease,
            true,
            "[Ideal] Ideal RRC UE must receive RrcConnectionRelease rather than dropping it");
        if (obs.ueReceivedRelease)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                obs.ueReleaseTime,
                obs.triggerTime + obs.feederDelayAtRelease,
                "[Ideal] Ideal RRC release must incur F1-C feeder delay");
        }
        NS_TEST_EXPECT_MSG_GT(
            obs.f1cProxy->GetUlF1cMessageCount(),
            obs.ulCountBeforeRelease,
            "[Ideal] UE IdealUeContextRemoveRequest after release must traverse NrNtnF1CProxy");
        NS_TEST_EXPECT_MSG_EQ(obs.postReleaseSampled,
                              true,
                              "[Ideal] Post-release state snapshot must execute");
        NS_TEST_EXPECT_MSG_NE(obs.ueStateAfterRelease,
                              NrUeRrc::CONNECTED_NORMALLY,
                              "[Ideal] Ideal RRC UE must not remain stranded in CONNECTED_NORMALLY");
        NS_TEST_EXPECT_MSG_EQ(obs.ueNasStateAfterRelease,
                              NrEpcUeNas::OFF,
                              "[Ideal] Ideal RRC UE NAS must transition to OFF after release");
        NS_TEST_EXPECT_MSG_EQ(obs.gnbHasUeAfterRelease,
                              false,
                              "[Ideal] gNB must remove UE context after release");
    }
};

/**
 * @brief Step-decreasing F1-C delay provider returning @p initialDelay up to @p switchTime and
 *        @p reducedDelay strictly after @p switchTime (approaching LEO satellite).
 *
 * @param switchTime Simulation timestamp after which the delay drops.
 * @param initialDelay One-way F1-C delay at or before @p switchTime.
 * @param reducedDelay One-way F1-C delay strictly after @p switchTime.
 * @return Active F1-C one-way delay at the current simulation time.
 */
Time
StepShrinkingF1DelayProvider(Time switchTime, Time initialDelay, Time reducedDelay)
{
    return (Simulator::Now() <= switchTime) ? initialDelay : reducedDelay;
}

/**
 * @brief Inject a real UL SRB1 MeasurementReport PDCP PDU into a UE manager's DU SRB1 PDCP
 *        entity so it traverses NrGnbRrcProtocolReal::DoReceivePdcpSdu -> NrNtnF1CProxy.
 *
 * @param gnbRrc Serving gNB-CU RRC holding the active NrUeManager.
 * @param rnti Active UE C-RNTI.
 * @param measId Measurement ID to embed in the report.
 * @return True if the SRB1 PDCP PDU was injected; false if the UE or SRB1 is unavailable.
 */
bool
InjectRealSrb1UlMeasurementReport(Ptr<NrGnbRrc> gnbRrc, uint16_t rnti, uint8_t measId)
{
    if (!gnbRrc || !gnbRrc->HasUeManager(rnti))
    {
        return false;
    }
    Ptr<NrUeManager> ueMgr = gnbRrc->GetUeManager(rnti);
    if (!ueMgr)
    {
        return false;
    }
    PointerValue srb1Val;
    ueMgr->GetAttribute("Srb1", srb1Val);
    Ptr<NrSignalingRadioBearerInfo> srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>();
    if (!srb1 || !srb1->m_pdcp)
    {
        return false;
    }

    NrRrcSap::MeasurementReport mr{};
    mr.measResults.measId = measId;
    mr.measResults.measResultPCell.rsrpResult = 45;
    mr.measResults.measResultPCell.rsrqResult = 20;
    mr.measResults.haveMeasResultNeighCells = false;
    mr.measResults.haveMeasResultServFreqList = false;

    NrMeasurementReportHeader mrHdr;
    mrHdr.SetMessage(mr);

    Ptr<Packet> pdu = Create<Packet>();
    pdu->AddHeader(mrHdr);

    NrPdcpHeader pdcpHdr;
    pdcpHdr.SetSnFieldLength(srb1->m_pdcp->GetSnFieldLength());
    pdcpHdr.SetDcBit(NrPdcpHeader::DATA_PDU);
    pdcpHdr.SetSequenceNumber(srb1->m_pdcp->GetStatus().rxSn);
    pdu->AddHeader(pdcpHdr);

    srb1->m_pdcp->GetNrRlcSapUser()->ReceivePdcpPdu(pdu);
    return true;
}

/**
 * @ingroup tests
 * @brief Observer tracking UL SRB1 MeasurementReport, Ideal UL context-remove, and Ideal UL
 *        BWP-switch delivery order and timing under Real RRC (UseIdealRrc=false).
 */
struct RealRrcIdealUlObserver
{
    static constexpr uint8_t kTestMeasId = 7; ///< Dedicated measurement ID for SRB1 probes

    Ptr<NrNtnF1CProxy> f1cProxy;             ///< Active F1-C proxy (null in non-split fallback)
    Ptr<NrGnbRrc> gnbRrc;                    ///< gNB-CU RRC entity
    Ptr<nr::NrGnbRrcProtocolReal> gnbProto;  ///< gNB-DU Real RRC protocol entity
    Ptr<NrUeRrc> ueRrc;                      ///< UE RRC entity
    Ptr<nr::UeRrcProtocolReal> ueProto;      ///< UE Real RRC protocol entity

    bool gnbEstablished{false};              ///< True once gNB ConnectionEstablished fires
    uint16_t attachedRnti{0};                ///< Assigned UE C-RNTI
    uint64_t orderSeq{0};                    ///< Monotonic CU event sequence counter

    bool srb1Injected{false};                ///< True once real SRB1 MR PDU was injected
    Time srb1InjectTime{Seconds(0)};         ///< Timestamp when SRB1 MR entered DU
    Time idealUlSendTime{Seconds(0)};        ///< Timestamp when UE sent Ideal UL RRC message
    uint64_t ulCountBefore{0};               ///< F1-C UL count before test messages
    uint64_t ulCountAfterSrb1{0};            ///< F1-C UL count right after SRB1 MR injection
    uint64_t ulCountMidFlight{0};            ///< F1-C UL count sampled mid-flight
    uint64_t ulCountBeforeDispose{0};        ///< F1-C UL count sampled right before Dispose()

    uint32_t measReportCount{0};             ///< Count of test SRB1 MRs delivered to CU
    Time measReportTime{Seconds(0)};         ///< CU delivery timestamp of test SRB1 MR
    uint64_t measReportOrder{0};             ///< CU order sequence of test SRB1 MR
    bool hasUeDuringMeasReport{false};       ///< Whether CU held UeManager when MR arrived
    uint8_t primaryBwpAtMeasReport{255};     ///< CU primary BWP observed when MR arrived

    uint32_t gnbReleaseCount{0};             ///< Count of CU NotifyConnectionRelease traces
    Time gnbReleaseTime{Seconds(0)};         ///< CU timestamp of NotifyConnectionRelease
    uint64_t gnbReleaseOrder{0};             ///< CU order sequence of NotifyConnectionRelease

    bool midFlightSampled{false};            ///< True once mid-flight probe ran
    bool gnbHasUeMidFlight{false};           ///< CU HasUeManager(rnti) mid-flight
    uint32_t releaseCountMidFlight{0};       ///< CU release count mid-flight
    uint8_t initialPrimaryBwp{0};            ///< UE primary BWP before switch indication
    uint8_t targetPrimaryBwp{1};             ///< Target primary BWP sent by UE
    uint8_t primaryBwpMidFlight{255};        ///< CU primary BWP sampled mid-flight
    uint8_t primaryBwpFinal{255};            ///< CU primary BWP sampled after F1-C delay

    bool finalSampled{false};                ///< True once post-delivery probe ran
    bool gnbHasUeFinal{true};                ///< CU HasUeManager(rnti) at final probe
    bool disposeTriggered{false};            ///< True once Dispose() ran in D1
    uint8_t primaryBwpAfterFallback{255};    ///< CU primary BWP after fallback switch in D2

    /**
     * Record test SRB1 MeasurementReport arrival on gNB-CU.
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti UE C-RNTI.
     * @param msg Received measurement report.
     */
    void OnGnbRecvMeasurementReport(uint64_t /*imsi*/,
                                    uint16_t /*cellId*/,
                                    uint16_t rnti,
                                    NrRrcSap::MeasurementReport msg)
    {
        if (!srb1Injected || rnti != attachedRnti || msg.measResults.measId != kTestMeasId)
        {
            return;
        }
        ++orderSeq;
        ++measReportCount;
        measReportTime = Simulator::Now();
        measReportOrder = orderSeq;
        hasUeDuringMeasReport = (gnbRrc != nullptr && gnbRrc->HasUeManager(rnti));
        if (hasUeDuringMeasReport)
        {
            primaryBwpAtMeasReport = gnbRrc->GetUeManager(rnti)->GetPrimaryBwp();
        }
    }

    /**
     * Record UE context release on gNB-CU.
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Released UE C-RNTI.
     */
    void OnGnbNotifyConnectionRelease(uint64_t /*imsi*/, uint16_t /*cellId*/, uint16_t rnti)
    {
        if (!gnbEstablished || rnti != attachedRnti)
        {
            return;
        }
        ++orderSeq;
        ++gnbReleaseCount;
        gnbReleaseTime = Simulator::Now();
        gnbReleaseOrder = orderSeq;
    }

    /**
     * Schedule sub-case A (constant 25 ms F1-C delay: SRB1 MR followed by RLF context remove).
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Assigned UE C-RNTI.
     */
    void OnEstRunSubcaseA(uint64_t /*imsi*/, uint16_t /*cellId*/, uint16_t rnti)
    {
        if (gnbEstablished)
        {
            return;
        }
        gnbEstablished = true;
        attachedRnti = rnti;
        Simulator::Schedule(MilliSeconds(100), &RealRrcIdealUlObserver::StartSubcaseA, this);
    }

    /**
     * Execute sub-case A after initial attach and reconfiguration settle.
     */
    void StartSubcaseA()
    {
        if (!f1cProxy || !gnbRrc || !ueRrc || !gnbRrc->HasUeManager(attachedRnti))
        {
            return;
        }
        f1cProxy->SetDelayProvider(MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(25)));
        ulCountBefore = f1cProxy->GetUlF1cMessageCount();
        srb1InjectTime = Simulator::Now();
        srb1Injected = InjectRealSrb1UlMeasurementReport(gnbRrc, attachedRnti, kTestMeasId);
        ulCountAfterSrb1 = f1cProxy->GetUlF1cMessageCount();

        Simulator::Schedule(MilliSeconds(5), [this]() {
            idealUlSendTime = Simulator::Now();
            ueRrc->ForceRadioLinkFailure();
        });
        Simulator::Schedule(MilliSeconds(15), [this]() {
            midFlightSampled = true;
            ulCountMidFlight = f1cProxy->GetUlF1cMessageCount();
            gnbHasUeMidFlight = gnbRrc->HasUeManager(attachedRnti);
            releaseCountMidFlight = gnbReleaseCount;
        });
        Simulator::Schedule(MilliSeconds(45), [this]() {
            finalSampled = true;
            gnbHasUeFinal = gnbRrc->HasUeManager(attachedRnti);
        });
    }

    /**
     * Schedule sub-case B (shrinking 30 ms -> 10 ms F1-C delay: SRB1 MR followed by RLF remove).
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Assigned UE C-RNTI.
     */
    void OnEstRunSubcaseB(uint64_t /*imsi*/, uint16_t /*cellId*/, uint16_t rnti)
    {
        if (gnbEstablished)
        {
            return;
        }
        gnbEstablished = true;
        attachedRnti = rnti;
        Simulator::Schedule(MilliSeconds(100), &RealRrcIdealUlObserver::StartSubcaseB, this);
    }

    /**
     * Execute sub-case B under shrinking dynamic F1-C feeder delay.
     */
    void StartSubcaseB()
    {
        if (!f1cProxy || !gnbRrc || !ueRrc || !gnbRrc->HasUeManager(attachedRnti))
        {
            return;
        }
        srb1InjectTime = Simulator::Now();
        f1cProxy->SetDelayProvider(MakeBoundCallback(&StepShrinkingF1DelayProvider,
                                                     srb1InjectTime + MilliSeconds(1),
                                                     MilliSeconds(30),
                                                     MilliSeconds(10)));
        ulCountBefore = f1cProxy->GetUlF1cMessageCount();
        srb1Injected = InjectRealSrb1UlMeasurementReport(gnbRrc, attachedRnti, kTestMeasId);
        ulCountAfterSrb1 = f1cProxy->GetUlF1cMessageCount();

        Simulator::Schedule(MilliSeconds(2), [this]() {
            idealUlSendTime = Simulator::Now();
            ueRrc->ForceRadioLinkFailure();
        });
        Simulator::Schedule(MilliSeconds(20), [this]() {
            midFlightSampled = true;
            ulCountMidFlight = f1cProxy->GetUlF1cMessageCount();
            gnbHasUeMidFlight = gnbRrc->HasUeManager(attachedRnti);
            releaseCountMidFlight = gnbReleaseCount;
        });
        Simulator::Schedule(MilliSeconds(45), [this]() {
            finalSampled = true;
            gnbHasUeFinal = gnbRrc->HasUeManager(attachedRnti);
        });
    }

    /**
     * Schedule sub-case C (shrinking 30 ms -> 10 ms F1-C delay: SRB1 MR followed by BWP switch).
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Assigned UE C-RNTI.
     */
    void OnEstRunSubcaseC(uint64_t /*imsi*/, uint16_t /*cellId*/, uint16_t rnti)
    {
        if (gnbEstablished)
        {
            return;
        }
        gnbEstablished = true;
        attachedRnti = rnti;
        Simulator::Schedule(MilliSeconds(100), &RealRrcIdealUlObserver::StartSubcaseC, this);
    }

    /**
     * Execute sub-case C verifying DoSendIdealBwpSwitchIndication routing and FIFO ordering.
     */
    void StartSubcaseC()
    {
        if (!f1cProxy || !gnbRrc || !ueProto || !gnbRrc->HasUeManager(attachedRnti))
        {
            return;
        }
        initialPrimaryBwp = gnbRrc->GetUeManager(attachedRnti)->GetPrimaryBwp();
        targetPrimaryBwp = (initialPrimaryBwp == 0) ? 1 : 0;

        srb1InjectTime = Simulator::Now();
        f1cProxy->SetDelayProvider(MakeBoundCallback(&StepShrinkingF1DelayProvider,
                                                     srb1InjectTime + MilliSeconds(1),
                                                     MilliSeconds(30),
                                                     MilliSeconds(10)));
        ulCountBefore = f1cProxy->GetUlF1cMessageCount();
        srb1Injected = InjectRealSrb1UlMeasurementReport(gnbRrc, attachedRnti, kTestMeasId);
        ulCountAfterSrb1 = f1cProxy->GetUlF1cMessageCount();

        Simulator::Schedule(MilliSeconds(2), [this]() {
            idealUlSendTime = Simulator::Now();
            ueProto->GetNrUeRrcSapUser()->SendIdealBwpSwitchIndication(attachedRnti,
                                                                       targetPrimaryBwp);
        });
        Simulator::Schedule(MilliSeconds(20), [this]() {
            midFlightSampled = true;
            ulCountMidFlight = f1cProxy->GetUlF1cMessageCount();
            if (gnbRrc->HasUeManager(attachedRnti))
            {
                primaryBwpMidFlight = gnbRrc->GetUeManager(attachedRnti)->GetPrimaryBwp();
            }
        });
        Simulator::Schedule(MilliSeconds(40), [this]() {
            finalSampled = true;
            if (gnbRrc->HasUeManager(attachedRnti))
            {
                primaryBwpFinal = gnbRrc->GetUeManager(attachedRnti)->GetPrimaryBwp();
            }
        });
    }

    /**
     * Schedule sub-case D1 (NrNtnF1CProxy::DoDispose cancels in-flight Ideal UL messages).
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Assigned UE C-RNTI.
     */
    void OnEstRunSubcaseD1(uint64_t /*imsi*/, uint16_t /*cellId*/, uint16_t rnti)
    {
        if (gnbEstablished)
        {
            return;
        }
        gnbEstablished = true;
        attachedRnti = rnti;
        Simulator::Schedule(MilliSeconds(100), &RealRrcIdealUlObserver::StartSubcaseD1, this);
    }

    /**
     * Execute sub-case D1 disposing NrNtnF1CProxy while both Ideal UL indications are in flight.
     */
    void StartSubcaseD1()
    {
        if (!f1cProxy || !gnbRrc || !ueRrc || !ueProto || !gnbRrc->HasUeManager(attachedRnti))
        {
            return;
        }
        initialPrimaryBwp = gnbRrc->GetUeManager(attachedRnti)->GetPrimaryBwp();
        targetPrimaryBwp = (initialPrimaryBwp == 0) ? 1 : 0;

        f1cProxy->SetDelayProvider(MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(40)));
        ulCountBefore = f1cProxy->GetUlF1cMessageCount();
        ueProto->GetNrUeRrcSapUser()->SendIdealBwpSwitchIndication(attachedRnti, targetPrimaryBwp);
        ueRrc->ForceRadioLinkFailure();

        Simulator::Schedule(MilliSeconds(10), [this]() {
            ulCountBeforeDispose = f1cProxy->GetUlF1cMessageCount();
            disposeTriggered = true;
            f1cProxy->Dispose();
        });
        Simulator::Schedule(MilliSeconds(60), [this]() {
            finalSampled = true;
            gnbHasUeFinal = gnbRrc->HasUeManager(attachedRnti);
            if (gnbHasUeFinal)
            {
                primaryBwpFinal = gnbRrc->GetUeManager(attachedRnti)->GetPrimaryBwp();
            }
        });
    }

    /**
     * Schedule sub-case D2 (non-split fallback when NrGnbRrcProtocolReal provider is null).
     *
     * @param imsi UE IMSI.
     * @param cellId Serving cell ID.
     * @param rnti Assigned UE C-RNTI.
     */
    void OnEstRunSubcaseD2(uint64_t /*imsi*/, uint16_t /*cellId*/, uint16_t rnti)
    {
        if (gnbEstablished)
        {
            return;
        }
        gnbEstablished = true;
        attachedRnti = rnti;
        Simulator::Schedule(MilliSeconds(100), &RealRrcIdealUlObserver::StartSubcaseD2, this);
    }

    /**
     * Execute sub-case D2 verifying fallback to NrGnbRrc SAP provider when protocol provider is
     * null.
     */
    void StartSubcaseD2()
    {
        if (!gnbRrc || !gnbProto || !ueRrc || !ueProto || !gnbRrc->HasUeManager(attachedRnti))
        {
            return;
        }
        initialPrimaryBwp = gnbRrc->GetUeManager(attachedRnti)->GetPrimaryBwp();
        targetPrimaryBwp = (initialPrimaryBwp == 0) ? 1 : 0;

        gnbProto->SetNrGnbRrcSapProvider(nullptr);
        ueProto->GetNrUeRrcSapUser()->SendIdealBwpSwitchIndication(attachedRnti, targetPrimaryBwp);

        Simulator::Schedule(MilliSeconds(2), [this]() {
            if (gnbRrc->HasUeManager(attachedRnti))
            {
                primaryBwpAfterFallback = gnbRrc->GetUeManager(attachedRnti)->GetPrimaryBwp();
            }
            ueRrc->ForceRadioLinkFailure();
        });
        Simulator::Schedule(MilliSeconds(5), [this]() {
            gnbProto->SetNrGnbRrcSapProvider(gnbRrc->GetNrGnbRrcSapProvider());
            finalSampled = true;
            gnbHasUeFinal = gnbRrc->HasUeManager(attachedRnti);
        });
    }
};

/**
 * @ingroup tests
 * @brief RAII cleanup guard disposing F1-C proxy and destroying Simulator state before
 *        RealRrcIdealUlObserver unwinds.
 */
struct RealRrcIdealUlCleanupGuard
{
    RealRrcIdealUlObserver& obs; ///< Observer holding live ns-3 smart pointers

    /**
     * Detach dynamic delay callback, dispose proxy, clear smart pointers, and destroy simulator.
     */
    ~RealRrcIdealUlCleanupGuard()
    {
        if (obs.f1cProxy)
        {
            obs.f1cProxy->SetDelayProvider(NrNtnF1CProxy::DelayProviderCallback());
            obs.f1cProxy->Dispose();
            obs.f1cProxy = nullptr;
        }
        obs.gnbProto = nullptr;
        obs.gnbRrc = nullptr;
        obs.ueProto = nullptr;
        obs.ueRrc = nullptr;
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.473 Sec. 8.3.3 & Sec. 8.4.1 F1-C routing for UeRrcProtocolReal Ideal
 *        UL RRC messages (DoSendIdealUeContextRemoveRequest and DoSendIdealBwpSwitchIndication)
 *        in REGENERATIVE_DU Real RRC mode (UseIdealRrc=false).
 */
class NrNtnF1CProxyRealRrcIdealUlRoutingTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1CProxyRealRrcIdealUlRoutingTestCase()
        : TestCase("REGENERATIVE_DU Real RRC routes UeRrcProtocolReal Ideal UL messages "
                   "(ContextRemove and BwpSwitch) through NrNtnF1CProxy in UL FIFO order")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case A: Constant 25 ms F1-C delay; SRB1 MR + RLF IdealUeContextRemoveRequest ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            RealRrcIdealUlObserver obs;
            RealRrcIdealUlCleanupGuard simGuard{obs};

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
            ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
            ntnHelper->SetUseIdealRrc(false);

            NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
            NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                                  1U,
                                  "[A] REGENERATIVE_DU must install NrNtnF1SplitManager");

            Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
            obs.f1cProxy = res.f1SplitManagers[0]->GetF1CProxy();
            obs.gnbRrc = gnbDev->GetRrc();
            obs.gnbProto = obs.gnbRrc->GetObject<nr::NrGnbRrcProtocolReal>();
            obs.ueRrc = ueDev->GetRrc();
            obs.ueProto = obs.ueRrc->GetObject<nr::UeRrcProtocolReal>();

            NS_TEST_ASSERT_MSG_NE(obs.f1cProxy, nullptr, "[A] F1-C proxy must be installed");
            NS_TEST_ASSERT_MSG_NE(obs.gnbProto,
                                  nullptr,
                                  "[A] Real RRC gNB must aggregate NrGnbRrcProtocolReal");
            NS_TEST_ASSERT_MSG_NE(obs.ueProto,
                                  nullptr,
                                  "[A] Real RRC UE must aggregate UeRrcProtocolReal");

            obs.gnbRrc->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeCallback(&RealRrcIdealUlObserver::OnEstRunSubcaseA, &obs));
            obs.gnbRrc->TraceConnectWithoutContext(
                "RecvMeasurementReport",
                MakeCallback(&RealRrcIdealUlObserver::OnGnbRecvMeasurementReport, &obs));
            obs.gnbRrc->TraceConnectWithoutContext(
                "NotifyConnectionRelease",
                MakeCallback(&RealRrcIdealUlObserver::OnGnbNotifyConnectionRelease, &obs));

            Simulator::Stop(Seconds(0.8));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(obs.gnbEstablished,
                                  true,
                                  "[A] Real RRC UE must establish connection in REGENERATIVE_DU");
            NS_TEST_ASSERT_MSG_EQ(obs.srb1Injected,
                                  true,
                                  "[A] Real UL SRB1 MeasurementReport PDU must inject cleanly");
            NS_TEST_ASSERT_MSG_EQ(obs.ulCountAfterSrb1,
                                  obs.ulCountBefore + 1,
                                  "[A] SRB1 MeasurementReport must enqueue onto NrNtnF1CProxy");
            NS_TEST_ASSERT_MSG_EQ(obs.midFlightSampled, true, "[A] Mid-flight probe must execute");
            NS_TEST_ASSERT_MSG_EQ(obs.finalSampled, true, "[A] Final probe must execute");

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                obs.ulCountMidFlight,
                obs.ulCountAfterSrb1 + 1,
                "[A] UeRrcProtocolReal::DoSendIdealUeContextRemoveRequest must traverse "
                "NrNtnF1CProxy instead of bypassing directly to NrGnbRrc");
            NS_TEST_EXPECT_MSG_EQ(
                obs.gnbHasUeMidFlight,
                true,
                "[A] gNB-CU must retain UE context while IdealUeContextRemoveRequest is in "
                "flight across the 25 ms F1-C feeder delay");
            NS_TEST_EXPECT_MSG_EQ(
                obs.releaseCountMidFlight,
                0U,
                "[A] CU UE context release must not execute before F1-C feeder delay elapses");
            NS_TEST_EXPECT_MSG_EQ(
                obs.measReportCount,
                1U,
                "[A] Earlier queued UL SRB1 MeasurementReport must reach gNB-CU instead of being "
                "dropped by premature CU context teardown");
            NS_TEST_EXPECT_MSG_EQ(obs.hasUeDuringMeasReport,
                                  true,
                                  "[A] CU UE context must still exist when earlier SRB1 MR arrives");
            if (obs.measReportCount > 0)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.measReportTime,
                                      obs.srb1InjectTime + MilliSeconds(25),
                                      "[A] SRB1 MeasurementReport must arrive after 25 ms delay");
            }
            NS_TEST_EXPECT_MSG_EQ(obs.gnbReleaseCount,
                                  1U,
                                  "[A] Delayed IdealUeContextRemoveRequest must tear down CU once");
            if (obs.gnbReleaseCount > 0)
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    obs.gnbReleaseTime,
                    obs.idealUlSendTime + MilliSeconds(25),
                    "[A] IdealUeContextRemoveRequest must incur 25 ms F1-C feeder delay");
            }
            if (obs.measReportCount > 0 && obs.gnbReleaseCount > 0)
            {
                NS_TEST_EXPECT_MSG_LT(
                    obs.measReportOrder,
                    obs.gnbReleaseOrder,
                    "[A] Earlier UL SRB1 MeasurementReport must execute on CU strictly before "
                    "IdealUeContextRemoveRequest");
            }
            NS_TEST_EXPECT_MSG_EQ(obs.gnbHasUeFinal,
                                  false,
                                  "[A] gNB-CU must remove UE context after F1-C delivery");
        }

        // --- Sub-case B: Shrinking 30 ms -> 10 ms F1-C delay; per-RNTI UL FIFO ordering ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            RealRrcIdealUlObserver obs;
            RealRrcIdealUlCleanupGuard simGuard{obs};

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
            ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
            ntnHelper->SetUseIdealRrc(false);

            NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
            NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                                  1U,
                                  "[B] REGENERATIVE_DU must install NrNtnF1SplitManager");

            Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
            obs.f1cProxy = res.f1SplitManagers[0]->GetF1CProxy();
            obs.gnbRrc = gnbDev->GetRrc();
            obs.gnbProto = obs.gnbRrc->GetObject<nr::NrGnbRrcProtocolReal>();
            obs.ueRrc = ueDev->GetRrc();
            obs.ueProto = obs.ueRrc->GetObject<nr::UeRrcProtocolReal>();

            NS_TEST_ASSERT_MSG_NE(obs.f1cProxy, nullptr, "[B] F1-C proxy must be installed");
            obs.gnbRrc->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeCallback(&RealRrcIdealUlObserver::OnEstRunSubcaseB, &obs));
            obs.gnbRrc->TraceConnectWithoutContext(
                "RecvMeasurementReport",
                MakeCallback(&RealRrcIdealUlObserver::OnGnbRecvMeasurementReport, &obs));
            obs.gnbRrc->TraceConnectWithoutContext(
                "NotifyConnectionRelease",
                MakeCallback(&RealRrcIdealUlObserver::OnGnbNotifyConnectionRelease, &obs));

            Simulator::Stop(Seconds(0.8));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(obs.gnbEstablished, true, "[B] UE must attach in Real RRC mode");
            NS_TEST_ASSERT_MSG_EQ(obs.srb1Injected, true, "[B] SRB1 MR PDU must inject cleanly");
            NS_TEST_ASSERT_MSG_EQ(obs.midFlightSampled, true, "[B] Mid-flight probe must execute");
            NS_TEST_ASSERT_MSG_EQ(obs.finalSampled, true, "[B] Final probe must execute");

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                obs.ulCountMidFlight,
                obs.ulCountAfterSrb1 + 1,
                "[B] IdealUeContextRemoveRequest under shrinking delay must traverse NrNtnF1CProxy");
            NS_TEST_EXPECT_MSG_EQ(
                obs.gnbHasUeMidFlight,
                true,
                "[B] CU must retain UE context at t0+20 ms behind earlier 30 ms SRB1 MR");
            NS_TEST_EXPECT_MSG_EQ(obs.measReportCount,
                                  1U,
                                  "[B] Earlier UL SRB1 MR must not be dropped under shrinking delay");
            if (obs.measReportCount > 0)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.measReportTime,
                                      obs.srb1InjectTime + MilliSeconds(30),
                                      "[B] SRB1 MR must arrive at t0 + 30 ms");
            }
            NS_TEST_EXPECT_MSG_EQ(obs.gnbReleaseCount,
                                  1U,
                                  "[B] IdealUeContextRemoveRequest must release CU context once");
            if (obs.gnbReleaseCount > 0)
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    obs.gnbReleaseTime,
                    obs.srb1InjectTime + MilliSeconds(30),
                    "[B] F1-C UL FIFO must hold IdealUeContextRemoveRequest until >= t0 + 30 ms");
            }
            if (obs.measReportCount > 0 && obs.gnbReleaseCount > 0)
            {
                NS_TEST_EXPECT_MSG_LT(
                    obs.measReportOrder,
                    obs.gnbReleaseOrder,
                    "[B] SRB1 MeasurementReport must execute strictly before "
                    "IdealUeContextRemoveRequest even under shrinking F1-C delay");
            }
            NS_TEST_EXPECT_MSG_EQ(obs.gnbHasUeFinal,
                                  false,
                                  "[B] CU UE context must be removed after ordered F1-C delivery");
        }

        // --- Sub-case C: DoSendIdealBwpSwitchIndication routed & ordered behind SRB1 MR ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            RealRrcIdealUlObserver obs;
            RealRrcIdealUlCleanupGuard simGuard{obs};

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
            ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
            ntnHelper->SetUseIdealRrc(false);

            NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
            NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                                  1U,
                                  "[C] REGENERATIVE_DU must install NrNtnF1SplitManager");

            Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
            obs.f1cProxy = res.f1SplitManagers[0]->GetF1CProxy();
            obs.gnbRrc = gnbDev->GetRrc();
            obs.gnbProto = obs.gnbRrc->GetObject<nr::NrGnbRrcProtocolReal>();
            obs.ueRrc = ueDev->GetRrc();
            obs.ueProto = obs.ueRrc->GetObject<nr::UeRrcProtocolReal>();

            NS_TEST_ASSERT_MSG_NE(obs.f1cProxy, nullptr, "[C] F1-C proxy must be installed");
            obs.gnbRrc->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeCallback(&RealRrcIdealUlObserver::OnEstRunSubcaseC, &obs));
            obs.gnbRrc->TraceConnectWithoutContext(
                "RecvMeasurementReport",
                MakeCallback(&RealRrcIdealUlObserver::OnGnbRecvMeasurementReport, &obs));

            Simulator::Stop(Seconds(0.8));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(obs.gnbEstablished, true, "[C] UE must attach in Real RRC mode");
            NS_TEST_ASSERT_MSG_EQ(obs.srb1Injected, true, "[C] SRB1 MR PDU must inject cleanly");
            NS_TEST_ASSERT_MSG_EQ(obs.midFlightSampled, true, "[C] Mid-flight probe must execute");
            NS_TEST_ASSERT_MSG_EQ(obs.finalSampled, true, "[C] Final probe must execute");

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                obs.ulCountMidFlight,
                obs.ulCountAfterSrb1 + 1,
                "[C] UeRrcProtocolReal::DoSendIdealBwpSwitchIndication must traverse "
                "NrNtnF1CProxy instead of bypassing directly to NrGnbRrc");
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(obs.primaryBwpMidFlight),
                static_cast<uint32_t>(obs.initialPrimaryBwp),
                "[C] CU primary BWP must not mutate before F1-C feeder delay elapses");
            NS_TEST_EXPECT_MSG_EQ(obs.measReportCount,
                                  1U,
                                  "[C] Earlier UL SRB1 MeasurementReport must reach gNB-CU");
            if (obs.measReportCount > 0)
            {
                NS_TEST_EXPECT_MSG_EQ(obs.measReportTime,
                                      obs.srb1InjectTime + MilliSeconds(30),
                                      "[C] SRB1 MR must arrive at t0 + 30 ms");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(obs.primaryBwpAtMeasReport),
                    static_cast<uint32_t>(obs.initialPrimaryBwp),
                    "[C] BWP switch indication must not overtake earlier UL SRB1 MR on gNB-CU");
            }
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(obs.primaryBwpFinal),
                static_cast<uint32_t>(obs.targetPrimaryBwp),
                "[C] CU primary BWP must update to target BWP once proxied indication arrives");
        }

        // --- Sub-case D1: NrNtnF1CProxy::DoDispose cancels in-flight Real RRC Ideal UL msgs ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            RealRrcIdealUlObserver obs;
            RealRrcIdealUlCleanupGuard simGuard{obs};

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
            ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
            ntnHelper->SetUseIdealRrc(false);

            NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
            NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                                  1U,
                                  "[D1] REGENERATIVE_DU must install NrNtnF1SplitManager");

            Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
            obs.f1cProxy = res.f1SplitManagers[0]->GetF1CProxy();
            obs.gnbRrc = gnbDev->GetRrc();
            obs.gnbProto = obs.gnbRrc->GetObject<nr::NrGnbRrcProtocolReal>();
            obs.ueRrc = ueDev->GetRrc();
            obs.ueProto = obs.ueRrc->GetObject<nr::UeRrcProtocolReal>();

            NS_TEST_ASSERT_MSG_NE(obs.f1cProxy, nullptr, "[D1] F1-C proxy must be installed");
            obs.gnbRrc->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeCallback(&RealRrcIdealUlObserver::OnEstRunSubcaseD1, &obs));

            Simulator::Stop(Seconds(0.8));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(obs.gnbEstablished, true, "[D1] UE must attach before dispose");
            NS_TEST_ASSERT_MSG_EQ(obs.disposeTriggered, true, "[D1] Proxy Dispose() must execute");
            NS_TEST_ASSERT_MSG_EQ(obs.finalSampled, true, "[D1] Post-dispose probe must execute");

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                obs.ulCountBeforeDispose,
                obs.ulCountBefore + 2,
                "[D1] Both Ideal BWP switch and Ideal UE context remove must enter NrNtnF1CProxy");
            NS_TEST_EXPECT_MSG_EQ(
                obs.gnbHasUeFinal,
                true,
                "[D1] NrNtnF1CProxy::DoDispose() must cancel in-flight UeRrcProtocolReal "
                "IdealUeContextRemoveRequest");
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(obs.primaryBwpFinal),
                static_cast<uint32_t>(obs.initialPrimaryBwp),
                "[D1] NrNtnF1CProxy::DoDispose() must cancel in-flight UeRrcProtocolReal "
                "IdealBwpSwitchIndication");
        }

        // --- Sub-case D2: Non-split fallback when NrGnbRrcProtocolReal provider is null ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            RealRrcIdealUlObserver obs;
            RealRrcIdealUlCleanupGuard simGuard{obs};

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
            ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
            ntnHelper->SetUseIdealRrc(false);

            NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes);
            NS_TEST_ASSERT_MSG_EQ(res.f1SplitManagers.size(),
                                  0U,
                                  "[D2] REGENERATIVE_FULL_GNB must not install F1-C split manager");

            Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));
            obs.gnbRrc = gnbDev->GetRrc();
            obs.gnbProto = obs.gnbRrc->GetObject<nr::NrGnbRrcProtocolReal>();
            obs.ueRrc = ueDev->GetRrc();
            obs.ueProto = obs.ueRrc->GetObject<nr::UeRrcProtocolReal>();

            NS_TEST_ASSERT_MSG_NE(obs.gnbProto, nullptr, "[D2] Real gNB protocol must exist");
            NS_TEST_ASSERT_MSG_NE(obs.ueProto, nullptr, "[D2] Real UE protocol must exist");
            obs.gnbRrc->TraceConnectWithoutContext(
                "ConnectionEstablished",
                MakeCallback(&RealRrcIdealUlObserver::OnEstRunSubcaseD2, &obs));

            Simulator::Stop(Seconds(0.8));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(obs.gnbEstablished, true, "[D2] UE must attach cleanly");
            NS_TEST_ASSERT_MSG_EQ(obs.finalSampled, true, "[D2] Fallback probe must execute");

            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(obs.primaryBwpAfterFallback),
                static_cast<uint32_t>(obs.targetPrimaryBwp),
                "[D2] UeRrcProtocolReal must fall back to NrGnbRrc provider when protocol "
                "provider is null (BWP switch)");
            NS_TEST_EXPECT_MSG_EQ(
                obs.gnbHasUeFinal,
                false,
                "[D2] UeRrcProtocolReal must fall back to NrGnbRrc provider when protocol "
                "provider is null (UE context remove)");
        }
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.425 Sec. 5.4.2 / Sec. 5.5.2.1 DDDS flow-control liveness and causal
 *        credit release in NrNtnF1UProxy:
 *        - Sub-cases 1A-1C: DDDS timer restarts on normal TX after idle startup, idle pause, and
 *          idle SwitchDuBearer() without monotonic m_inFlightDlBytes growth or spurious stalls.
 *        - Sub-cases 2A-2D: DDDS credit is released causally upon CU reception at t + feedbackDelay
 *          (OnDddsFlushEvent) without non-causal TX, GEO/MEO pacing-queue burst-dumping, phantom
 *          over-crediting across traffic waves, or SwitchDuBearer() pending-credit leaks.
 */
class NrNtnF1UProxyDddsLivenessAndCausalCreditTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1UProxyDddsLivenessAndCausalCreditTestCase()
        : TestCase("NrNtnF1UProxy restarts DDDS timer after idle pauses and releases DU credit "
                   "causally at t + feedbackDelay without GEO or MEO burst-dumping")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case 1A: Idle startup before spaced sub-capacity traffic ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc;
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(3000));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Allow initial idle startup (35 ms > 3 * DddsReportInterval) so the idle DDDS tick
            // fires with m_inFlightDlBytes == 0. Then send 6 x 1000 B SDUs spaced 30 ms apart
            // (offered load 33.4 kB/s << 200 kB/s DU drain rate, total 6018 B > 3000 B budget).
            for (uint32_t i = 0; i < 6; ++i)
            {
                Simulator::Schedule(MilliSeconds(35 + 30 * i), [cuPdcp, i]() {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x11 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                });
            }

            uint32_t inFlightBeforePdu1 = 0;
            uint64_t reportsBeforePdu1 = 0;
            Simulator::Schedule(MilliSeconds(64),
                                [f1u, &inFlightBeforePdu1, &reportsBeforePdu1]() {
                                    inFlightBeforePdu1 = f1u->GetDuInFlightBytes();
                                    reportsBeforePdu1 = f1u->GetStats().dddsReportsSent;
                                });

            uint32_t inFlightBeforePdu2 = 0;
            uint64_t reportsBeforePdu2 = 0;
            Simulator::Schedule(MilliSeconds(94),
                                [f1u, &inFlightBeforePdu2, &reportsBeforePdu2]() {
                                    inFlightBeforePdu2 = f1u->GetDuInFlightBytes();
                                    reportsBeforePdu2 = f1u->GetStats().dddsReportsSent;
                                });

            Simulator::Stop(MilliSeconds(250));
            Simulator::Run();

            const auto stats = f1u->GetStats();
            NS_TEST_EXPECT_MSG_EQ(
                inFlightBeforePdu1,
                0U,
                "[1A] Normal TX after idle startup must restart DDDS and drain PDU 0 credit");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                reportsBeforePdu1,
                1U,
                "[1A] dddsReportsSent must advance after normal TX resumes from idle startup");
            NS_TEST_EXPECT_MSG_EQ(
                inFlightBeforePdu2,
                0U,
                "[1A] m_inFlightDlBytes must not climb monotonically across spaced PDUs");
            NS_TEST_EXPECT_MSG_GT(
                reportsBeforePdu2,
                reportsBeforePdu1,
                "[1A] DDDS reporting must keep firing for subsequent spaced PDUs");
            NS_TEST_EXPECT_MSG_EQ(
                stats.dddsStallEvents,
                0U,
                "[1A] Spaced sub-capacity traffic after idle startup must not trigger spurious "
                "DDDS stalls");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                stats.dddsReportsSent,
                6U,
                "[1A] Each spaced PDU must be drained by at least one DDDS feedback report");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetDuInFlightBytes(),
                                  0U,
                                  "[1A] DU in-flight bytes must drain to 0 after traffic ends");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0U,
                                  "[1A] CU pacing queue must remain empty");
            NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxCount,
                                  6U,
                                  "[1A] All 6 spaced PDUs must reach satellite DU RLC");
            if (du1Rlc->rxTimes.size() == 6U)
            {
                for (uint32_t i = 0; i < 6; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du1Rlc->receivedSns[i], i, "[1A] PDCP SN continuity");
                    NS_TEST_EXPECT_MSG_EQ(
                        du1Rlc->rxTimes[i],
                        MilliSeconds(35 + 30 * i + 5),
                        "[1A] Spaced sub-capacity PDU must incur only 5 ms feeder delay without "
                        "spurious DDDS stall");
                }
            }
        }

        // --- Sub-case 1B: Idle pause between an initial stalled burst and sub-capacity traffic ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc;
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(3000));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Episode 1 at t=5 ms: 4 x 1000 B burst intentionally stalls and then drains cleanly.
            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x21 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Capture quiescent state after an idle pause (t=149 ms).
            uint64_t stallsAfterEp1 = 0;
            uint64_t reportsAfterEp1 = 0;
            uint32_t inFlightAtIdle = 0;
            Simulator::Schedule(MilliSeconds(149),
                                [f1u, &stallsAfterEp1, &reportsAfterEp1, &inFlightAtIdle]() {
                                    const auto st = f1u->GetStats();
                                    stallsAfterEp1 = st.dddsStallEvents;
                                    reportsAfterEp1 = st.dddsReportsSent;
                                    inFlightAtIdle = f1u->GetDuInFlightBytes();
                                });

            // Episode 2 starting at t=150 ms: 5 x 1000 B SDUs spaced 30 ms apart (total 5015 B).
            for (uint32_t k = 0; k < 5; ++k)
            {
                Simulator::Schedule(MilliSeconds(150 + 30 * k), [cuPdcp, k]() {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x31 + k)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                });
            }

            uint32_t inFlightBeforeEp2Pdu2 = 0;
            uint64_t reportsBeforeEp2Pdu2 = 0;
            Simulator::Schedule(MilliSeconds(209),
                                [f1u, &inFlightBeforeEp2Pdu2, &reportsBeforeEp2Pdu2]() {
                                    inFlightBeforeEp2Pdu2 = f1u->GetDuInFlightBytes();
                                    reportsBeforeEp2Pdu2 = f1u->GetStats().dddsReportsSent;
                                });

            Simulator::Stop(MilliSeconds(350));
            Simulator::Run();

            const auto stats = f1u->GetStats();
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                stallsAfterEp1,
                2U,
                "[1B] Episode 1 burst exceeding budget must trigger stalls");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(reportsAfterEp1,
                                        2U,
                                        "[1B] Episode 1 must emit DDDS feedback reports");
            NS_TEST_EXPECT_MSG_EQ(inFlightAtIdle,
                                  0U,
                                  "[1B] Episode 1 must drain completely before idle pause ends");
            NS_TEST_EXPECT_MSG_EQ(
                inFlightBeforeEp2Pdu2,
                0U,
                "[1B] Normal TX after idle pause must restart DDDS and drain in-flight credit");
            NS_TEST_EXPECT_MSG_GT(
                reportsBeforeEp2Pdu2,
                reportsAfterEp1,
                "[1B] dddsReportsSent must advance during Episode 2 after idle pause");
            NS_TEST_EXPECT_MSG_EQ(
                stats.dddsStallEvents,
                stallsAfterEp1,
                "[1B] Episode 2 sub-capacity traffic after idle pause must cause zero new stalls");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                stats.dddsReportsSent,
                reportsAfterEp1 + 5U,
                "[1B] All 5 spaced Episode 2 PDUs must be drained by DDDS reports");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetDuInFlightBytes(),
                                  0U,
                                  "[1B] Final DU in-flight bytes must be 0");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0U,
                                  "[1B] Final CU pacing queue bytes must be 0");
            NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxCount,
                                  9U,
                                  "[1B] All 9 PDUs across both episodes must reach DU RLC");
            if (du1Rlc->rxTimes.size() == 9U)
            {
                for (uint32_t k = 0; k < 5; ++k)
                {
                    NS_TEST_EXPECT_MSG_EQ(du1Rlc->receivedSns[4 + k],
                                          4U + k,
                                          "[1B] Episode 2 PDCP SN continuity");
                    NS_TEST_EXPECT_MSG_EQ(
                        du1Rlc->rxTimes[4 + k],
                        MilliSeconds(150 + 30 * k + 5),
                        "[1B] Episode 2 spaced PDU must incur only 5 ms feeder delay without "
                        "spurious stall");
                }
            }
        }

        // --- Sub-case 1C: Idle SwitchDuBearer() cancels DDDS timer; normal TX on DU2 restarts ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(3000));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Switch bearer while idle at t=25 ms (m_inFlightDlBytes == 0, empty pacing queue).
            Simulator::Schedule(MilliSeconds(25), [f1u, cuPdcp, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                                    7,
                                    3);
                cuPdcp->SetRnti(7);
                cuPdcp->SetLcId(3);
            });

            // Send 5 x 1000 B SDUs spaced 30 ms apart on DU2 (total 5015 B > 3000 B budget).
            for (uint32_t i = 0; i < 5; ++i)
            {
                Simulator::Schedule(MilliSeconds(35 + 30 * i), [cuPdcp, i]() {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x41 + i)),
                        7,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                });
            }

            uint32_t inFlightBeforePdu1 = 0;
            uint64_t reportsBeforePdu1 = 0;
            Simulator::Schedule(MilliSeconds(64),
                                [f1u, &inFlightBeforePdu1, &reportsBeforePdu1]() {
                                    inFlightBeforePdu1 = f1u->GetDuInFlightBytes();
                                    reportsBeforePdu1 = f1u->GetStats().dddsReportsSent;
                                });

            Simulator::Stop(MilliSeconds(230));
            Simulator::Run();

            const auto stats = f1u->GetStats();
            NS_TEST_EXPECT_MSG_EQ(
                inFlightBeforePdu1,
                0U,
                "[1C] Normal TX on DU2 after idle SwitchDuBearer must re-arm DDDS timer");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                reportsBeforePdu1,
                1U,
                "[1C] DU2 must emit DDDS feedback after idle SwitchDuBearer");
            NS_TEST_EXPECT_MSG_EQ(
                stats.dddsStallEvents,
                0U,
                "[1C] Spaced sub-capacity traffic on DU2 after idle switch must not stall");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(stats.dddsReportsSent,
                                        5U,
                                        "[1C] All 5 spaced DU2 PDUs must be drained by DDDS");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetDuInFlightBytes(),
                                  0U,
                                  "[1C] Final DU2 in-flight bytes must be 0");
            NS_TEST_EXPECT_MSG_EQ(du2Rlc->rxCount,
                                  5U,
                                  "[1C] All 5 spaced PDUs must reach target DU2 RLC");
            if (du2Rlc->rxTimes.size() == 5U)
            {
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->rxTimes[i],
                                          MilliSeconds(35 + 30 * i + 5),
                                          "[1C] DU2 spaced PDU must incur only 5 ms feeder delay");
                }
            }
        }
        // --- Sub-case 2A: No non-causal credit release or TX before GEO DDDS arrival ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc;
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            // GEO one-way feeder delay = 120 ms; DddsReportInterval = 10 ms.
            // First DDDS report at t=10 ms cannot arrive at CU before t=130 ms.
            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(2500));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(120));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // At t=5 ms: send SN 0 and SN 1 (2 x 1003 B = 2006 B <= 2500 B).
            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 2; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x11 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // At t=25 ms (after t=10/20 ms DDDS ticks, 105 ms before earliest CU DDDS arrival):
            // sample DU in-flight bytes and submit SN 2 (2006 + 1003 = 3009 B > 2500 B).
            uint32_t inFlightAt25Ms = 0;
            Simulator::Schedule(MilliSeconds(25), [f1u, cuPdcp, &inFlightAt25Ms]() {
                inFlightAt25Ms = f1u->GetDuInFlightBytes();
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(1000, 0x13), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            });

            uint32_t cuQueuedAt26Ms = 0;
            uint64_t stallsAt26Ms = 0;
            Simulator::Schedule(MilliSeconds(26), [f1u, &cuQueuedAt26Ms, &stallsAt26Ms]() {
                cuQueuedAt26Ms = f1u->GetCuPacingQueueBytes();
                stallsAt26Ms = f1u->GetStats().dddsStallEvents;
            });

            // At t=120 ms (still < 130 ms earliest DDDS arrival): credit must still be unreleased.
            uint32_t inFlightAt120Ms = 0;
            uint32_t cuQueuedAt120Ms = 0;
            Simulator::Schedule(MilliSeconds(120), [f1u, &inFlightAt120Ms, &cuQueuedAt120Ms]() {
                inFlightAt120Ms = f1u->GetDuInFlightBytes();
                cuQueuedAt120Ms = f1u->GetCuPacingQueueBytes();
            });

            Simulator::Stop(MilliSeconds(700));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                inFlightAt25Ms,
                2006U,
                "[2A] m_inFlightDlBytes must not decrement at t=10/20 ms before DDDS reaches CU");
            NS_TEST_EXPECT_MSG_EQ(
                stallsAt26Ms,
                1U,
                "[2A] SN 2 arriving before DDDS reaches CU must stall in CU pacing queue");
            NS_TEST_EXPECT_MSG_EQ(cuQueuedAt26Ms,
                                  1003U,
                                  "[2A] SN 2 (1003 B) must be queued at CU while awaiting DDDS");
            NS_TEST_EXPECT_MSG_EQ(
                inFlightAt120Ms,
                2006U,
                "[2A] DU credit must remain unreleased until t + feedbackDelay (130 ms)");
            NS_TEST_EXPECT_MSG_EQ(
                cuQueuedAt120Ms,
                1003U,
                "[2A] SN 2 must remain in CU pacing queue prior to DDDS arrival at CU");
            NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxCount,
                                  3U,
                                  "[2A] All 3 PDUs must eventually reach satellite DU RLC");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0U,
                                  "[2A] CU pacing queue must drain completely");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetDuInFlightBytes(),
                                  0U,
                                  "[2A] DU in-flight bytes must drain to 0");
            if (du1Rlc->rxTimes.size() == 3U)
            {
                NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxTimes[0],
                                      MilliSeconds(125),
                                      "[2A] SN 0 must arrive at DU at 5 + 120 ms");
                NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxTimes[1],
                                      MilliSeconds(125),
                                      "[2A] SN 1 must arrive at DU at 5 + 120 ms");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    du1Rlc->rxTimes[2],
                    MilliSeconds(250),
                    "[2A] SN 2 cannot arrive at DU before earliest causal DDDS arrival "
                    "(10 + 120 ms) plus DL feeder delay (120 ms) = 250 ms");
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du1Rlc->receivedSns[i], i, "[2A] PDCP SN order 0..2");
                }
            }
        }

        // --- Sub-case 2B: No pacing-queue burst-dumping on first GEO DDDS report arrival ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc;
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            // GEO delay = 120 ms (12 DDDS intervals in flight).
            // Initial wave: 4 x 1003 B = 4012 B (988 B unused headroom).
            // Each 1000 B DDDS report opens 988 + 1000 = 1988 B < 2 * 1003 B, so at most 1 queued
            // PDU may be released per DDDS report arrival (no burst-dumping 4 PDUs at t=130 ms).
            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(5000));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(1000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->AttachToBearer(cuPdcp,
                                du1Rlc,
                                MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(120)));

            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 10; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x20 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Sample CU pacing queue 1 ms after earliest possible first DDDS arrival (t=130 ms).
            uint32_t cuQueuedAt131Ms = 0;
            Simulator::Schedule(MilliSeconds(131),
                                [f1u, &cuQueuedAt131Ms]() {
                                    cuQueuedAt131Ms = f1u->GetCuPacingQueueBytes();
                                });

            Simulator::Stop(MilliSeconds(1000));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                cuQueuedAt131Ms,
                5U * 1003U,
                "[2B] First 1000 B DDDS arrival at t=130 ms may release at most 1 queued PDU "
                "(>= 5015 B must remain queued), not burst-dump 4 PDUs");
            NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxCount,
                                  10U,
                                  "[2B] All 10 PDUs must drain to satellite DU RLC");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0U,
                                  "[2B] CU pacing queue must drain completely");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetDuInFlightBytes(),
                                  0U,
                                  "[2B] DU in-flight bytes must drain to 0");
            if (du1Rlc->rxTimes.size() == 10U)
            {
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxTimes[i],
                                          MilliSeconds(125),
                                          "[2B] Initial wave SN 0..3 must arrive at 5 + 120 ms");
                }
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    du1Rlc->rxTimes[4],
                    MilliSeconds(250),
                    "[2B] First paced PDU (SN 4) cannot arrive before 10 + 120 + 120 ms");
                for (uint32_t i = 4; i < 9; ++i)
                {
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(
                        du1Rlc->rxTimes[i + 1] - du1Rlc->rxTimes[i],
                        MilliSeconds(10),
                        "[2B] Consecutive paced PDUs must be separated by at least one "
                        "DddsReportInterval (10 ms) rather than burst-dumped together");
                }
                for (uint32_t i = 0; i < 10; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du1Rlc->receivedSns[i], i, "[2B] PDCP SN order 0..9");
                }
            }
        }

        // --- Sub-case 2C: No phantom over-crediting from earlier wave under MEO delay (60 ms) ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc;
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            // MEO one-way feeder delay = 60 ms (6 DDDS intervals in flight).
            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(2500));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(1000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(60));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Wave 1 at t=5 ms: single 1003 B PDU. DU must not fabricate > 1003 B of credit while
            // waiting 60 ms for DDDS #1/#2 to reach CU.
            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(1000, 0x30), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            });

            // Wave 2 at t=85 ms: 4 x 1000 B burst (SN 1..4). SN 3 and SN 4 must stall and cannot
            // be prematurely flushed by phantom credits generated during Wave 1.
            Simulator::Schedule(MilliSeconds(85), [cuPdcp]() {
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x31 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Stop(MilliSeconds(600));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxCount,
                                  5U,
                                  "[2C] All 5 PDUs across Wave 1 and Wave 2 must reach DU RLC");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0U,
                                  "[2C] CU pacing queue must drain completely");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetDuInFlightBytes(),
                                  0U,
                                  "[2C] DU in-flight bytes must drain to 0");
            if (du1Rlc->rxTimes.size() == 5U)
            {
                NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxTimes[0],
                                      MilliSeconds(65),
                                      "[2C] Wave 1 SN 0 must arrive at 5 + 60 ms");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    du1Rlc->rxTimes[3],
                    MilliSeconds(205),
                    "[2C] Wave 2 SN 3 must not be flushed early by phantom Wave 1 DDDS credits "
                    "(earliest causal arrival >= 85 + 60 + 60 ms)");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    du1Rlc->rxTimes[4] - du1Rlc->rxTimes[3],
                    MilliSeconds(10),
                    "[2C] Wave 2 SN 3 and SN 4 must be paced across distinct DDDS reports");
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du1Rlc->receivedSns[i], i, "[2C] PDCP SN order 0..4");
                }
            }
        }

        // --- Sub-case 2D: SwitchDuBearer while DDDS reports with pending credit are in flight ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(500)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(2500));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(1000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(60));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // At t=5 ms: 4 x 1000 B burst -> SN 0..1 in-flight to DU1, SN 2..3 queued.
            // DU1 emits DDDS #1 (t=10 ms) and DDDS #2 (t=20 ms), still in flight at t=25 ms.
            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000, static_cast<uint8_t>(0x51 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Switch at t=25 ms while DU1 DDDS reports (due t=70/80 ms) are still in flight.
            Simulator::Schedule(MilliSeconds(25), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(20)),
                                    9,
                                    4);
            });

            Simulator::Stop(MilliSeconds(300));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du1Rlc->rxCount,
                0U,
                "[2D] Pending DU1 DeliverToDuRlc events must be cancelled on SwitchDuBearer");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                4U,
                "[2D] All 4 forwarded SDUs must drain to DU2 without deadlocking from stale "
                "pending DDDS credit accounting");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0U,
                                  "[2D] DU2 CU pacing queue must drain completely");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetDuInFlightBytes(),
                                  0U,
                                  "[2D] DU2 in-flight bytes must drain to 0");
            if (du2Rlc->rxTimes.size() == 4U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->rxTimes[0],
                                      MilliSeconds(45),
                                      "[2D] Forwarded SN 0 must arrive at DU2 at 25 + 20 ms");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->rxTimes[1],
                                      MilliSeconds(45),
                                      "[2D] Forwarded SN 1 must arrive at DU2 at 25 + 20 ms");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    du2Rlc->rxTimes[2],
                    MilliSeconds(75),
                    "[2D] Forwarded SN 2 must wait for DU2 causal DDDS cycle "
                    "(25 + 10 + 20 + 20 ms = 75 ms)");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    du2Rlc->rxTimes[3] - du2Rlc->rxTimes[2],
                    MilliSeconds(10),
                    "[2D] Forwarded SN 2 and SN 3 must be causally paced on DU2");
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[i], i, "[2D] DU2 SN order 0..3");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedRntis[i], 9U, "[2D] DU2 target RNTI");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedLcids[i], 4U, "[2D] DU2 target LCID");
                }
            }
        }
    }
};

/**
 * @ingroup tests
 * @brief Thin NrPdcp subclass exposing the bound NrRlcSapProvider pointer for SAP lifecycle tests.
 */
class InspectableNrPdcp : public NrPdcp
{
  public:
    /**
     * Query the currently bound lower-layer NrRlcSapProvider pointer.
     *
     * @return Current RLC SAP provider pointer (may be nullptr).
     */
    NrRlcSapProvider* GetRlcSapProvider() const
    {
        return m_rlcSapProvider;
    }
};

/**
 * @ingroup tests
 * @brief Generic RAII scope guard executing a cleanup callback before stack mocks unwind.
 */
class ScopedLambdaCleanupGuard
{
  public:
    /**
     * Constructor.
     *
     * @param fn Cleanup callback executed on destruction.
     */
    explicit ScopedLambdaCleanupGuard(std::function<void()> fn)
        : m_fn(std::move(fn))
    {
    }

    ~ScopedLambdaCleanupGuard()
    {
        if (m_fn)
        {
            m_fn();
        }
    }

  private:
    std::function<void()> m_fn; ///< Deferred cleanup action
};

/**
 * @ingroup tests
 * @brief Loopback NrMacSapProvider connecting real AM RLC entities (NrNtnRlcAm / NrRlcAm) with
 *        configurable propagation delay, air-link drop toggle, and safe event cancellation.
 */
class F1AmLoopbackMacSapProvider : public NrMacSapProvider
{
  public:
    /**
     * Cancel all scheduled in-flight MAC PDU deliveries before teardown.
     */
    void CancelPending()
    {
        for (auto& ev : m_pendingEvents)
        {
            if (ev.IsPending())
            {
                Simulator::Cancel(ev);
            }
        }
        m_pendingEvents.clear();
    }

    void TransmitPdu(TransmitPduParameters params) override
    {
        ++txCount;
        if (dropAll || !peer || !params.pdu)
        {
            return;
        }
        NrMacSapUser* target = peer;
        NrMacSapUser::ReceivePduParameters rxParams(params.pdu->Copy(), params.rnti, params.lcid);
        EventId ev = Simulator::Schedule(delay, [target, rxParams]() {
            if (target)
            {
                target->ReceivePdu(rxParams);
            }
        });
        m_pendingEvents.push_back(ev);
    }

    void BufferStatusReport(BufferStatusReportParameters /*params*/) override
    {
        ++bsrCount;
    }

    NrMacSapUser* peer{nullptr};         ///< Peer MAC SAP user receiving transmitted PDUs
    Time delay{MilliSeconds(5)};         ///< Simulated air-link one-way delay
    bool dropAll{false};                 ///< When true, drop all transmitted air-link PDUs
    uint32_t txCount{0};                 ///< Total MAC TransmitPdu invocations
    uint32_t bsrCount{0};                ///< Total MAC BSR reports received

  private:
    std::vector<EventId> m_pendingEvents; ///< Scheduled delivery events for clean teardown
};

/**
 * @ingroup tests
 * @brief Direct NrRlcSapProvider capturing emitted PDCP PDUs for standalone NrPdcp unit checks.
 */
class CapturingDirectRlcSapProvider : public NrRlcSapProvider
{
  public:
    void TransmitPdcpPdu(TransmitPdcpPduParameters params) override
    {
        if (params.pdcpPdu)
        {
            txPdus.push_back(params.pdcpPdu->Copy());
        }
    }

    std::vector<Ptr<Packet>> txPdus; ///< Copies of transmitted PDCP PDUs in TX order
};

/**
 * @ingroup tests
 * @brief Build a serialized legacy 10-bit NrRlcAm STATUS PDU carrying @p ackSn and @p nacks.
 *
 * @param ackSn STATUS PDU ACK_SN field.
 * @param nacks List of NACKed RLC sequence numbers.
 * @return Serialized STATUS PDU packet with NrRlcTag attached.
 */
Ptr<Packet>
MakeLegacyRlcAmStatusPdu(uint16_t ackSn, const std::vector<int>& nacks)
{
    NrRlcAmHeader hdr;
    hdr.SetControlPdu(NrRlcAmHeader::STATUS_PDU);
    hdr.SetAckSn(nr::SequenceNumber10(ackSn));
    for (int n : nacks)
    {
        hdr.PushNack(n);
    }
    Ptr<Packet> pkt = Create<Packet>();
    pkt->AddHeader(hdr);
    NrRlcTag tag(Simulator::Now());
    pkt->AddByteTag(tag, 1, hdr.GetSerializedSize());
    return pkt;
}

/**
 * @ingroup tests
 * @brief Create a deterministic SDU encoding a leading 1-byte phase tag and 4-byte sequence ID.
 *
 * The leading tag byte must stay below 0x80 so an unencapsulated SDU cannot look like a PDCP
 * DATA PDU header (bit 7 = 1).
 *
 * @param seq Monotonic application sequence ID encoded in bytes 1..4 (big-endian).
 * @param tag Leading phase tag byte (< 0x80) written to byte 0 and trailing fill bytes.
 * @param size Total SDU payload size in bytes (must be >= 5).
 * @return Newly allocated tagged SDU packet.
 */
Ptr<Packet>
CreateTaggedSeqSdu(uint32_t seq, uint8_t tag, uint32_t size = 32)
{
    const uint32_t actualSize = std::max(size, 5U);
    std::vector<uint8_t> buf(actualSize, tag);
    buf[0] = tag;
    buf[1] = static_cast<uint8_t>((seq >> 24) & 0xFFU);
    buf[2] = static_cast<uint8_t>((seq >> 16) & 0xFFU);
    buf[3] = static_cast<uint8_t>((seq >> 8) & 0xFFU);
    buf[4] = static_cast<uint8_t>(seq & 0xFFU);
    return Create<Packet>(buf.data(), actualSize);
}

/**
 * @ingroup tests
 * @brief Decoded record of a delivered tagged SDU observed at a UE NrPdcpSapUser.
 */
struct TaggedSeqRecord
{
    uint32_t size{0}; ///< Delivered SDU size in bytes
    uint8_t tag{0};   ///< Leading phase tag byte
    uint32_t seq{0};  ///< Decoded 32-bit monotonic sequence ID
};

/**
 * @ingroup tests
 * @brief UE NrPdcpSapUser recording decoded (tag, seq, size) records for every delivered SDU.
 */
class RecordingTaggedPdcpSapUser : public NrPdcpSapUser
{
  public:
    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        if (!params.pdcpSdu)
        {
            return;
        }
        TaggedSeqRecord rec{};
        rec.size = params.pdcpSdu->GetSize();
        if (rec.size >= 5U)
        {
            uint8_t buf[5] = {0, 0, 0, 0, 0};
            params.pdcpSdu->CopyData(buf, 5U);
            rec.tag = buf[0];
            rec.seq = (static_cast<uint32_t>(buf[1]) << 24) |
                      (static_cast<uint32_t>(buf[2]) << 16) |
                      (static_cast<uint32_t>(buf[3]) << 8) | static_cast<uint32_t>(buf[4]);
        }
        records.push_back(rec);
    }

    std::vector<TaggedSeqRecord> records; ///< Delivered SDUs in arrival order
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.401 Sec. 8.2.1.1, TS 38.425 Sec. 5.5.2.1, and TS 38.323 Sec. 5.1.2 /
 *        5.2.2.1 fixes across NrNtnF1UProxy::SwitchDuBearer(), NrNtnF1UProxy::DoDispose(),
 *        NrNtnF1UProxy::NotifyTxPduDelivered(), and NrPdcp TX buffer management:
 *        - Part 1 (1A-1D): In-flight CU->DU PDCP PDU salvage across SwitchDuBearer() (even with
 *          DiscardTimer=0, DDDS pacing queue merge, and chained switches) and SAP pointer cleanup
 *          on SwitchDuBearer() and DoDispose().
 *        - Part 2 (2A-2D): AM RLC NotifyTxPduDelivered() forwarding through NrNtnF1UProxy for
 *          both NrNtnRlcAm and legacy NrRlcAm, plus NrPdcp::m_txSduBuffer pruning (in-order,
 *          out-of-order, and DiscardTimer expiry).
 *        - Part 3 (3A-3C): NrPdcp half-modulus (mod/2) TX buffer bound preventing ancient SN
 *          retransmission, UE RX window aliasing, stale duplicate delivery on t-Reordering expiry,
 *          and ~mod/2 post-HO HFN/SN desync (12-bit natural, 18-bit sparse, and full-stack AM).
 */
class NrNtnF1UProxySwitchDuRecoveryAckAndWindowTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1UProxySwitchDuRecoveryAckAndWindowTestCase()
        : TestCase("NrNtnF1UProxy preserves in-flight PDUs, cleans up SAP pointers, forwards AM "
                   "ACK confirmations, and enforces NrPdcp half-modulus TX window")
    {
    }

  private:
    /**
     * Part 1 (Sub-cases 1A-1D): In-flight CU->DU PDU recovery and SAP lifecycle cleanup.
     */
    void RunInFlightRecoveryAndSapCleanup()
    {
        // --- Sub-case 1A: DiscardTimer=0, DDDS disabled, in-flight CU->DU1 PDUs salvaged ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            RecordingUePdcpSapUser ueUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
            uePdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(100)));
            uePdcp->SetRnti(9);
            uePdcp->SetLcId(5);
            uePdcp->SetNrPdcpSapUser(&ueUser);
            du2Rlc->SetUePdcpForwarding(uePdcp);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(30));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // At t=10 ms: SN 0..2 are in flight on CU->DU1 F1-U link (due at DU1 at t=40 ms).
            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                const uint32_t sizes[3] = {201, 202, 203};
                const uint8_t markers[3] = {0x11, 0x12, 0x13};
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(sizes[i], markers[i]),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // At t=20 ms: switch DU before t=40 ms DU1 delivery; new DU2 delay = 8 ms.
            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(8)),
                                    9,
                                    5);
            });

            // At t=22 ms: transmit 2 post-HO SDUs (SN 3..4) on DU2 (due at DU2 at t=30 ms).
            Simulator::Schedule(MilliSeconds(22), [cuPdcp]() {
                cuPdcp->SetRnti(9);
                cuPdcp->SetLcId(5);
                const uint32_t sizes[2] = {204, 205};
                const uint8_t markers[2] = {0x14, 0x15};
                for (uint32_t i = 0; i < 2; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(sizes[i], markers[i]),
                        9,
                        5};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du1Rlc->rxCount,
                0U,
                "[1A] Pending DeliverToDuRlc events to old DU1 must be cancelled on switch");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                5U,
                "[1A] Target DU2 must receive all 3 salvaged in-flight PDUs (SN 0..2) plus 2 "
                "post-HO PDUs (SN 3..4) even when DiscardTimer=0");
            NS_TEST_EXPECT_MSG_EQ(
                f1u->GetDuInFlightBytes(),
                0U,
                "[1A] DU2 in-flight byte counter must return to 0 after delivery completes");

            const uint32_t expSizes[5] = {201, 202, 203, 204, 205};
            const uint8_t expMarkers[5] = {0x11, 0x12, 0x13, 0x14, 0x15};
            if (du2Rlc->receivedSns.size() == 5U)
            {
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[i],
                                          i,
                                          "[1A] Salvaged + post-HO PDUs must arrive in SN order");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedRntis[i],
                                          9U,
                                          "[1A] Salvaged PDU RNTI must be retargeted to DU2");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedLcids[i],
                                          5U,
                                          "[1A] Salvaged PDU LCID must be retargeted to DU2");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedPayloadSizes[i],
                                          expSizes[i],
                                          "[1A] Salvaged PDU payload size mismatch");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[i],
                                          expMarkers[i],
                                          "[1A] Salvaged PDU payload content mismatch");
                }
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        du2Rlc->rxTimes[i],
                        MilliSeconds(28),
                        "[1A] Salvaged in-flight PDUs must arrive at DU2 at 20 + 8 ms");
                }
                for (uint32_t i = 3; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        du2Rlc->rxTimes[i],
                        MilliSeconds(30),
                        "[1A] Post-HO PDUs must arrive at DU2 at 22 + 8 ms");
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                ueUser.deliveredSizes.size(),
                5U,
                "[1A] Peer UE NrPdcp must deliver all 5 SDUs with zero loss across DU switch");
            if (ueUser.deliveredSizes.size() == 5U)
            {
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(ueUser.deliveredSizes[i], expSizes[i], "[1A] UE size");
                    NS_TEST_EXPECT_MSG_EQ(ueUser.deliveredMarkers[i],
                                          expMarkers[i],
                                          "[1A] UE marker");
                }
            }
        }

        // --- Sub-case 1B: DiscardTimer=0, DDDS enabled, in-flight + pacing queue merged ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp;
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(2500));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2000));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(20));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // At t=12 ms: SN 0..1 fit in 2500 B budget (in-flight to DU1, due t=32 ms);
            // SN 2..3 wait in m_cuPacingQueue. DiscardTimer=0 leaves m_txSduBuffer empty.
            Simulator::Schedule(MilliSeconds(12), [cuPdcp]() {
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000 + i, static_cast<uint8_t>(0x21 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Switch at t=15 ms before t=32 ms DU1 arrival.
            Simulator::Schedule(MilliSeconds(15), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(6)),
                                    12,
                                    4);
            });

            Simulator::Stop(MilliSeconds(200));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du1Rlc->rxCount,
                0U,
                "[1B] In-flight SN 0..1 to old DU1 must be cancelled on SwitchDuBearer");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                4U,
                "[1B] DU2 must receive both salvaged in-flight SN 0..1 and queued SN 2..3");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetCuPacingQueueBytes(),
                                  0U,
                                  "[1B] CU pacing queue must drain completely on DU2");
            NS_TEST_EXPECT_MSG_EQ(f1u->GetDuInFlightBytes(),
                                  0U,
                                  "[1B] DU2 in-flight bytes must drain to 0");
            if (du2Rlc->receivedSns.size() == 4U)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    du2Rlc->rxTimes.front(),
                    MilliSeconds(21),
                    "[1B] First wave (salvaged SN 0..1) must arrive at DU2 at 15 + 6 ms");
                NS_TEST_EXPECT_MSG_GT(
                    du2Rlc->rxTimes.back(),
                    MilliSeconds(21),
                    "[1B] Merged salvaged + queued PDUs must respect DU2 DDDS pacing budget");
                for (uint32_t i = 0; i < 4; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        du2Rlc->receivedSns[i],
                        i,
                        "[1B] Salvaged in-flight SN 0..1 must precede queued SN 2..3");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedPayloadSizes[i],
                                          1000 + i,
                                          "[1B] Payload size mismatch");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[i],
                                          static_cast<uint8_t>(0x21 + i),
                                          "[1B] Payload marker mismatch");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedRntis[i], 12U, "[1B] Target RNTI");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedLcids[i], 4U, "[1B] Target LCID");
                }
            }
        }

        // --- Sub-case 1C: Chained SwitchDuBearer (DU1 -> DU2 -> DU3) while PDUs stay in flight ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du3Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            ScopedLambdaCleanupGuard cleanup([&]() {
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                }
                for (auto* rlc : {&du1Rlc, &du2Rlc, &du3Rlc})
                {
                    if (*rlc)
                    {
                        (*rlc)->SetNrRlcSapUser(nullptr);
                    }
                }
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                for (auto* rlc : {&du1Rlc, &du2Rlc, &du3Rlc})
                {
                    if (*rlc)
                    {
                        (*rlc)->Dispose();
                        *rlc = nullptr;
                    }
                }
                if (cuPdcp)
                {
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(30));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // At t=10 ms: SN 0..2 scheduled for DU1 at t=40 ms.
            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(120 + i, static_cast<uint8_t>(0x31 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // At t=20 ms: switch DU1 -> DU2 (delay 30 ms, due t=50 ms).
            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(30)),
                                    22,
                                    4);
            });

            // At t=30 ms: switch DU2 -> DU3 while still in flight (delay 7 ms, due t=37 ms).
            Simulator::Schedule(MilliSeconds(30), [f1u, du3Rlc]() {
                f1u->SwitchDuBearer(du3Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(7)),
                                    33,
                                    5);
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(du1Rlc->rxCount, 0U, "[1C] DU1 must receive 0 cancelled PDUs");
            NS_TEST_EXPECT_MSG_EQ(du2Rlc->rxCount, 0U, "[1C] DU2 must receive 0 cancelled PDUs");
            NS_TEST_EXPECT_MSG_EQ(
                du3Rlc->rxCount,
                3U,
                "[1C] DU3 must receive all 3 PDUs salvaged across chained DU switches");
            if (du3Rlc->receivedSns.size() == 3U)
            {
                for (uint32_t i = 0; i < 3; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du3Rlc->receivedSns[i], i, "[1C] DU3 SN order 0..2");
                    NS_TEST_EXPECT_MSG_EQ(du3Rlc->receivedRntis[i], 33U, "[1C] DU3 target RNTI");
                    NS_TEST_EXPECT_MSG_EQ(du3Rlc->receivedLcids[i], 5U, "[1C] DU3 target LCID");
                    NS_TEST_EXPECT_MSG_EQ(du3Rlc->rxTimes[i],
                                          MilliSeconds(37),
                                          "[1C] DU3 arrival at 30 + 7 ms");
                }
            }
        }

        // --- Sub-case 1D: SAP pointer cleanup in SwitchDuBearer() and DoDispose() ---
        {
            // Part 1D-i: SwitchDuBearer() detaches old DU1 SAP user; DoDispose() detaches active
            // DU2 and CU PDCP SAP pointers.
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<InspectableNrPdcp> cuPdcp = CreateObject<InspectableNrPdcp>();
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                }
                if (du1Rlc)
                {
                    du1Rlc->SetNrRlcSapUser(nullptr);
                }
                if (du2Rlc)
                {
                    du2Rlc->SetNrRlcSapUser(nullptr);
                }
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (du1Rlc)
                {
                    du1Rlc->Dispose();
                    du1Rlc = nullptr;
                }
                if (du2Rlc)
                {
                    du2Rlc->Dispose();
                    du2Rlc = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(5)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(2));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            const NrRlcSapUser* f1uAsUser = static_cast<NrRlcSapUser*>(PeekPointer(f1u));
            const NrRlcSapProvider* f1uAsProv = static_cast<NrRlcSapProvider*>(PeekPointer(f1u));

            NS_TEST_EXPECT_MSG_EQ(du1Rlc->GetRlcSapUser(),
                                  f1uAsUser,
                                  "[1D] AttachToBearer must bind DU1 NrRlcSapUser to F1-U proxy");
            NS_TEST_EXPECT_MSG_EQ(
                cuPdcp->GetRlcSapProvider(),
                f1uAsProv,
                "[1D] AttachToBearer must bind CU PDCP NrRlcSapProvider to F1-U proxy");

            // Send SN 0 on DU1 (delivered to DU1 at t=7 ms).
            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(100, 0x11), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            });

            NrRlcSapUser* du1SapAfterSwitch = nullptr;
            NrRlcSapUser* du2SapAfterSwitch = nullptr;
            NrRlcSapProvider* cuSapAfterSwitch = nullptr;
            Simulator::Schedule(MilliSeconds(15), [&]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(2)),
                                    7,
                                    4);
                du1SapAfterSwitch = du1Rlc->GetRlcSapUser();
                du2SapAfterSwitch = du2Rlc->GetRlcSapUser();
                cuSapAfterSwitch = cuPdcp->GetRlcSapProvider();
            });

            // At t=20 ms: old DU1 attempts late UL delivery and late AM ACK after switch.
            Simulator::Schedule(MilliSeconds(20), [&]() {
                Ptr<Packet> lateUl = CreateMarkedSdu(80, 0x22);
                NrPdcpHeader hdr;
                hdr.SetSnFieldLength(18);
                hdr.SetDcBit(NrPdcpHeader::DATA_PDU);
                hdr.SetSequenceNumber(0);
                lateUl->AddHeader(hdr);
                du1Rlc->DeliverUlToPdcp(lateUl);
                if (du1Rlc->lastReceivedPdu)
                {
                    du1Rlc->EmitTxPduDelivered(du1Rlc->lastReceivedPdu);
                }
            });

            uint32_t ulCountAfterOldDuAttempt = 999U;
            uint64_t f1uUlAfterOldDuAttempt = 999U;
            std::size_t bufferedAfterOldDuAck = 999U;
            Simulator::Schedule(MilliSeconds(30), [&]() {
                ulCountAfterOldDuAttempt = cuUser.ulCount;
                f1uUlAfterOldDuAttempt = f1u->GetStats().ulPackets;
                bufferedAfterOldDuAck = cuPdcp->GetBufferedTxSdus().size();
            });

            // At t=35 ms: active DU2 delivers UL PDU and AM ACK.
            Simulator::Schedule(MilliSeconds(35), [&]() {
                Ptr<Packet> activeUl = CreateMarkedSdu(80, 0x33);
                NrPdcpHeader hdr;
                hdr.SetSnFieldLength(18);
                hdr.SetDcBit(NrPdcpHeader::DATA_PDU);
                hdr.SetSequenceNumber(0);
                activeUl->AddHeader(hdr);
                du2Rlc->DeliverUlToPdcp(activeUl);
                if (du2Rlc->lastReceivedPdu)
                {
                    du2Rlc->EmitTxPduDelivered(du2Rlc->lastReceivedPdu);
                }
            });

            uint32_t ulCountAfterNewDu = 0U;
            std::size_t bufferedAfterNewDuAck = 999U;
            Simulator::Schedule(MilliSeconds(45), [&]() {
                ulCountAfterNewDu = cuUser.ulCount;
                bufferedAfterNewDuAck = cuPdcp->GetBufferedTxSdus().size();
            });

            // At t=50 ms: queue a DL PDU and immediately dispose f1u before delivery fires.
            NrRlcSapUser* du2SapAfterDispose = nullptr;
            NrRlcSapProvider* cuSapAfterDispose = nullptr;
            uint32_t du2RxAtDispose = 0U;
            Simulator::Schedule(MilliSeconds(50), [&]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(90, 0x44), 7, 4};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                du2RxAtDispose = du2Rlc->rxCount;
                f1u->Dispose();
                du2SapAfterDispose = du2Rlc->GetRlcSapUser();
                cuSapAfterDispose = cuPdcp->GetRlcSapProvider();
            });

            Simulator::Stop(MilliSeconds(80));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du1SapAfterSwitch,
                static_cast<NrRlcSapUser*>(nullptr),
                "[1D] SwitchDuBearer must clear m_rlcSapUser on the detached old DU1 RLC");
            NS_TEST_EXPECT_MSG_EQ(du2SapAfterSwitch,
                                  f1uAsUser,
                                  "[1D] SwitchDuBearer must bind new DU2 NrRlcSapUser to proxy");
            NS_TEST_EXPECT_MSG_EQ(cuSapAfterSwitch,
                                  f1uAsProv,
                                  "[1D] SwitchDuBearer must keep CU PDCP bound to proxy");
            NS_TEST_EXPECT_MSG_EQ(
                ulCountAfterOldDuAttempt,
                0U,
                "[1D] Detached old DU1 must not deliver late UL PDUs to CU PDCP");
            NS_TEST_EXPECT_MSG_EQ(
                f1uUlAfterOldDuAttempt,
                0U,
                "[1D] Detached old DU1 must not invoke F1-U proxy ReceivePdcpPdu");
            NS_TEST_EXPECT_MSG_EQ(
                bufferedAfterOldDuAck,
                1U,
                "[1D] Detached old DU1 must not spuriously ACK CU PDCP SDUs");
            NS_TEST_EXPECT_MSG_EQ(ulCountAfterNewDu,
                                  1U,
                                  "[1D] Active DU2 must deliver UL PDUs to CU PDCP");
            NS_TEST_EXPECT_MSG_EQ(
                bufferedAfterNewDuAck,
                0U,
                "[1D] Active DU2 AM delivery confirmation must prune CU PDCP TX buffer");

            const bool du2DetachedOnDispose =
                (du2SapAfterDispose == nullptr) ||
                (du2SapAfterDispose == cuPdcp->GetNrRlcSapUser());
            const bool cuDetachedOnDispose =
                (cuSapAfterDispose == nullptr) ||
                (cuSapAfterDispose == du2Rlc->GetNrRlcSapProvider());
            NS_TEST_EXPECT_MSG_NE(
                du2SapAfterDispose,
                f1uAsUser,
                "[1D] DoDispose must not leave active DU RLC pointing to disposed F1-U proxy");
            NS_TEST_EXPECT_MSG_EQ(
                du2DetachedOnDispose,
                true,
                "[1D] DoDispose must restore or clear DU RLC NrRlcSapUser pointer");
            NS_TEST_EXPECT_MSG_NE(
                cuSapAfterDispose,
                f1uAsProv,
                "[1D] DoDispose must not leave CU NrPdcp pointing to disposed F1-U proxy");
            NS_TEST_EXPECT_MSG_EQ(
                cuDetachedOnDispose,
                true,
                "[1D] DoDispose must restore or clear CU NrPdcp NrRlcSapProvider pointer");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                du2RxAtDispose,
                "[1D] Pending DL F1-U deliveries cancelled on DoDispose must not fire later");
        }
    }

    /**
     * Part 2 (Sub-cases 2A-2D): AM RLC NotifyTxPduDelivered() forwarding and NrPdcp TX buffer
     * pruning.
     */
    void RunAmDeliveryConfirmationPruning()
    {
        // --- Sub-case 2A: Real NrNtnRlcAm (18-bit) -> NrNtnF1UProxy -> NrPdcp pruning ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            F1AmLoopbackMacSapProvider ueMac;
            MockCuPdcpSapUser cuUser;
            RecordingTaggedPdcpSapUser ueUser;

            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> du2Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                ueMac.CancelPending();
                du1Mac.peer = nullptr;
                du2Mac.peer = nullptr;
                ueMac.peer = nullptr;
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (uePdcp)
                {
                    uePdcp->SetNrPdcpSapUser(nullptr);
                    uePdcp->SetNrRlcSapProvider(nullptr);
                    uePdcp->Dispose();
                    uePdcp = nullptr;
                }
                for (auto* rlc : {&du1Rlc, &ueRlc, &du2Rlc})
                {
                    if (*rlc)
                    {
                        (*rlc)->SetNrMacSapProvider(nullptr);
                        (*rlc)->SetNrRlcSapUser(nullptr);
                        (*rlc)->Dispose();
                        *rlc = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(5)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
            uePdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(100)));
            uePdcp->SetRnti(1);
            uePdcp->SetLcId(3);
            uePdcp->SetNrPdcpSapUser(&ueUser);

            for (Ptr<NrNtnRlcAm> rlc : {du1Rlc, ueRlc, du2Rlc})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(600)));
                rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(100)));
                rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
                rlc->SetAttribute("PollPdu", UintegerValue(16));
                rlc->SetAttribute("PollByte", UintegerValue(1000000));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            ueRlc->SetRnti(1);
            du2Rlc->SetRnti(7);

            du1Mac.peer = ueRlc->GetNrMacSapUser();
            du2Mac.peer = ueRlc->GetNrMacSapUser();
            ueMac.peer = du1Rlc->GetNrMacSapUser();
            du1Mac.delay = MilliSeconds(5);
            du2Mac.delay = MilliSeconds(5);
            ueMac.delay = MilliSeconds(5);

            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);
            ueRlc->SetNrMacSapProvider(&ueMac);
            ueRlc->SetNrRlcSapUser(uePdcp->GetNrRlcSapUser());

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            constexpr uint32_t kAckedSdus = 10U;
            constexpr uint32_t kUnackedSdus = 3U;

            // Phase 1: Deliver 10 SDUs over DU1 and acknowledge all 10 via UE AM STATUS PDU.
            Simulator::Schedule(MilliSeconds(1), [cuPdcp]() {
                for (uint32_t i = 0; i < kAckedSdus; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(i, 0x11, 32),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(8), [du1Rlc]() {
                for (uint32_t i = 0; i < kAckedSdus; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                    du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            // UE emits STATUS PDU (ACK_SN=10) at t=20 ms -> arrives at DU1 at t=25 ms ->
            // reaches CU PDCP by t=30 ms (even with 5 ms F1-U feedback delay).
            Simulator::Schedule(MilliSeconds(20), [ueRlc]() {
                NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                ueRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            });

            uint32_t du1TxAckAt50Ms = 0U;
            std::size_t bufferedSdusAt50Ms = 999U;
            std::size_t bufferedPdusAt50Ms = 999U;
            Simulator::Schedule(MilliSeconds(50), [&]() {
                du1TxAckAt50Ms = du1Rlc->GetTxNextAck();
                bufferedSdusAt50Ms = cuPdcp->GetBufferedTxSdus().size();
                bufferedPdusAt50Ms = cuPdcp->GetBufferedTxPdus().size();
                du1Mac.dropAll = true;
            });

            // Phase 2: Send 3 SDUs (SN 10..12) lost on DU1 air link, then SwitchDuBearer to DU2.
            Simulator::Schedule(MilliSeconds(52), [cuPdcp]() {
                for (uint32_t i = 0; i < kUnackedSdus; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kAckedSdus + i, 0x22, 32),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(60), [du1Rlc]() {
                for (uint32_t i = 0; i < kUnackedSdus; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                    du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            Simulator::Schedule(MilliSeconds(65), [&]() {
                ueMac.peer = du2Rlc->GetNrMacSapUser();
                f1u->SwitchDuBearer(du2Rlc, NrNtnF1UProxy::DelayProviderCallback(), 7, 3);
                cuPdcp->SetRnti(7);
            });

            Simulator::Schedule(MilliSeconds(75), [du2Rlc]() {
                for (uint32_t i = 0; i < kAckedSdus + kUnackedSdus; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 7, 3};
                    du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du1TxAckAt50Ms,
                kAckedSdus,
                "[2A] Precondition: DU1 NrNtnRlcAm must receive STATUS ACK for all 10 SDUs");
            NS_TEST_EXPECT_MSG_EQ(
                bufferedSdusAt50Ms,
                0U,
                "[2A] AM delivery confirmations from DU1 NrNtnRlcAm must pass through "
                "NrNtnF1UProxy and prune NrPdcp::m_txSduBuffer well before DiscardTimer");
            NS_TEST_EXPECT_MSG_EQ(
                bufferedPdusAt50Ms,
                0U,
                "[2A] GetBufferedTxPdus() must be empty once all 10 SDUs are AM-acknowledged");
            NS_TEST_EXPECT_MSG_EQ(
                f1u->GetStats().forwardedTxSduCount,
                kUnackedSdus,
                "[2A] SwitchDuBearer must forward only the 3 unacked SDUs, not the 10 ACKed SDUs");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->GetTxNext(),
                kUnackedSdus,
                "[2A] Target DU2 NrNtnRlcAm must transmit only the 3 unacked SDUs (SN 10..12)");
            NS_TEST_EXPECT_MSG_EQ(ueUser.records.size(),
                                  kAckedSdus + kUnackedSdus,
                                  "[2A] UE NrPdcp must deliver all 13 unique SDUs in order");
            if (ueUser.records.size() == kAckedSdus + kUnackedSdus)
            {
                for (uint32_t i = 0; i < kAckedSdus + kUnackedSdus; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(ueUser.records[i].seq, i, "[2A] UE SDU seq order");
                }
            }
        }

        // --- Sub-case 2B: Real legacy NrRlcAm (10-bit) -> NrNtnF1UProxy -> NrPdcp pruning ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcAm> du1Rlc = CreateObject<NrRlcAm>();
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(12);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du1Mac.peer = nullptr;
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (du1Rlc)
                {
                    du1Rlc->SetNrMacSapProvider(nullptr);
                    du1Rlc->SetNrRlcSapUser(nullptr);
                    du1Rlc->Dispose();
                    du1Rlc = nullptr;
                }
                if (du2Rlc)
                {
                    du2Rlc->SetNrRlcSapUser(nullptr);
                    du2Rlc->Dispose();
                    du2Rlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(5)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            du1Rlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            du1Rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(500)));
            du1Rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
            du1Rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(20)));
            du1Rlc->SetRnti(1);
            du1Rlc->SetLcId(3);
            du1Rlc->SetNrMacSapProvider(&du1Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Transmit 5 SDUs one-by-one so each maps 1:1 to NrRlcAm RLC SN 0..4.
            for (uint32_t i = 0; i < 5U; ++i)
            {
                Simulator::Schedule(MilliSeconds(1 + 10 * i), [cuPdcp, i]() {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(40, static_cast<uint8_t>(0x30 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                });
                Simulator::Schedule(MilliSeconds(7 + 10 * i), [du1Rlc]() {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                    du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                });
            }

            // At t=55 ms: STATUS PDU (ACK_SN=3, no NACKs) confirms RLC SN 0..2 (PDCP SN 0..2).
            Simulator::Schedule(MilliSeconds(55), [du1Rlc]() {
                du1Rlc->GetNrMacSapUser()->ReceivePdu({MakeLegacyRlcAmStatusPdu(3, {}), 1, 3});
            });

            std::size_t bufferedSdusBeforeSwitch = 999U;
            std::vector<uint32_t> bufferedSnsBeforeSwitch;
            Simulator::Schedule(MilliSeconds(75), [&]() {
                bufferedSdusBeforeSwitch = cuPdcp->GetBufferedTxSdus().size();
                for (const auto& entry : cuPdcp->GetBufferedTxPdus())
                {
                    bufferedSnsBeforeSwitch.push_back(entry.sn);
                }
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                                    7,
                                    4);
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                bufferedSdusBeforeSwitch,
                2U,
                "[2B] Legacy NrRlcAm STATUS ACK(3) via NrNtnF1UProxy must prune PDCP SN 0..2 "
                "leaving only SN 3..4");
            NS_TEST_EXPECT_MSG_EQ(bufferedSnsBeforeSwitch.size(),
                                  2U,
                                  "[2B] GetBufferedTxPdus() must return only 2 unacked PDUs");
            if (bufferedSnsBeforeSwitch.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(bufferedSnsBeforeSwitch[0], 3U, "[2B] First unacked SN 3");
                NS_TEST_EXPECT_MSG_EQ(bufferedSnsBeforeSwitch[1], 4U, "[2B] Second unacked SN 4");
            }
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                2U,
                "[2B] SwitchDuBearer must forward only unacked PDCP SN 3..4 to target DU2");
            if (du2Rlc->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[0], 3U, "[2B] DU2 forwarded SN 3");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[1], 4U, "[2B] DU2 forwarded SN 4");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedRntis[0], 7U, "[2B] DU2 target RNTI");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedLcids[0], 4U, "[2B] DU2 target LCID");
            }
        }

        // --- Sub-case 2C: SetAmDrb(true) + DiscardTimer=0 behind NrNtnF1UProxy + NrNtnRlcAm ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du1Mac.peer = nullptr;
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (du1Rlc)
                {
                    du1Rlc->SetNrMacSapProvider(nullptr);
                    du1Rlc->SetNrRlcSapUser(nullptr);
                    du1Rlc->Dispose();
                    du1Rlc = nullptr;
                }
                if (du2Rlc)
                {
                    du2Rlc->SetNrRlcSapUser(nullptr);
                    du2Rlc->Dispose();
                    du2Rlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            du1Rlc->SetAttribute("SnFieldLength", UintegerValue(18));
            du1Rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(500)));
            du1Rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(100)));
            du1Rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
            du1Rlc->SetRnti(1);
            du1Rlc->SetLcId(3);
            du1Rlc->SetNrMacSapProvider(&du1Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(1), [cuPdcp]() {
                for (uint32_t i = 0; i < 5U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(40, static_cast<uint8_t>(0x40 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(8), [du1Rlc]() {
                for (uint32_t i = 0; i < 5U; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                    du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            // At t=15 ms: synthetic NrNtnRlcAm STATUS PDU (ACK_SN=3) confirms SN 0..2.
            Simulator::Schedule(MilliSeconds(15), [du1Rlc]() {
                NrNtnRlcAmHeader hdr;
                hdr.SetControlPdu(true);
                hdr.SetAckSn(3);
                Ptr<Packet> statusPkt = Create<Packet>();
                statusPkt->AddHeader(hdr);
                NrRlcTag tag(Simulator::Now());
                statusPkt->AddByteTag(tag);
                du1Rlc->GetNrMacSapUser()->ReceivePdu({statusPkt, 1, 3});
            });

            // At t=35 ms (after F1-U feedback delay): switch to DU2 (recovers unconfirmed AM
            // SDUs SN 3..4 even under DiscardTimer=0). At t=45 ms: sample DU2 deliveries from
            // SwitchDuBearer(), then invoke ReestablishAmDrb() to verify it also retransmits
            // only the still-unconfirmed SN 3..4.
            uint32_t du2CountAfterSwitch = 0U;
            std::vector<uint32_t> du2SnsAfterSwitch;
            Simulator::Schedule(MilliSeconds(35), [f1u, cuPdcp, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                                    9,
                                    3);
                cuPdcp->SetRnti(9);
            });

            Simulator::Schedule(MilliSeconds(45), [&]() {
                du2CountAfterSwitch = du2Rlc->rxCount;
                du2SnsAfterSwitch = du2Rlc->receivedSns;
                cuPdcp->ReestablishAmDrb();
            });

            Simulator::Stop(MilliSeconds(80));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du2CountAfterSwitch,
                2U,
                "[2C] NrNtnF1UProxy must deliver AM ACKs to NrPdcp::m_amUnconfirmedTxSdus and "
                "SwitchDuBearer() must recover only unconfirmed SN 3..4 under DiscardTimer=0");
            if (du2SnsAfterSwitch.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2SnsAfterSwitch[0], 3U, "[2C] SwitchDuBearer SN 3");
                NS_TEST_EXPECT_MSG_EQ(du2SnsAfterSwitch[1], 4U, "[2C] SwitchDuBearer SN 4");
            }
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                4U,
                "[2C] Subsequent ReestablishAmDrb() must retransmit only still-unconfirmed "
                "SN 3..4 (never ACKed SN 0..2)");
            if (du2Rlc->receivedSns.size() == 4U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[2], 3U, "[2C] Retransmitted SN 3");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[3], 4U, "[2C] Retransmitted SN 4");
            }
        }

        // --- Sub-case 2D: Direct NrPdcp::DoNotifyTxPduDelivered() pruning + DiscardTimer ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            CapturingDirectRlcSapProvider directRlc;
            Ptr<NrPdcp> pdcp = CreateObject<NrPdcp>();
            ScopedLambdaCleanupGuard cleanup([&]() {
                if (pdcp)
                {
                    pdcp->SetNrPdcpSapUser(nullptr);
                    pdcp->SetNrRlcSapProvider(nullptr);
                    pdcp->Dispose();
                    pdcp = nullptr;
                }
                Simulator::Destroy();
            });

            pdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            pdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(200)));
            pdcp->SetRnti(1);
            pdcp->SetLcId(3);
            pdcp->SetNrPdcpSapUser(&cuUser);
            pdcp->SetNrRlcSapProvider(&directRlc);

            // Transmit SN 0..4 at t=10 ms (expire at t=210 ms).
            Simulator::Schedule(MilliSeconds(10), [pdcp]() {
                for (uint32_t i = 0; i < 5U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(100 + i, static_cast<uint8_t>(0x10 + i)),
                        1,
                        3};
                    pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            std::vector<uint32_t> snsAfterInOrderAck;
            std::size_t sduCountAfterInOrderAck = 999U;
            Simulator::Schedule(MilliSeconds(20), [&]() {
                if (directRlc.txPdus.size() >= 2U)
                {
                    pdcp->GetNrRlcSapUser()->NotifyTxPduDelivered(directRlc.txPdus[0]);
                    pdcp->GetNrRlcSapUser()->NotifyTxPduDelivered(directRlc.txPdus[1]);
                }
                sduCountAfterInOrderAck = pdcp->GetBufferedTxSdus().size();
                for (const auto& e : pdcp->GetBufferedTxPdus())
                {
                    snsAfterInOrderAck.push_back(e.sn);
                }
            });

            // Out-of-order ACK for SN 3 at t=30 ms while SN 2 is still unacked.
            bool sn2PresentAfterOooAck = false;
            bool sn0Or1PresentAfterOooAck = true;
            Simulator::Schedule(MilliSeconds(30), [&]() {
                if (directRlc.txPdus.size() >= 4U)
                {
                    pdcp->GetNrRlcSapUser()->NotifyTxPduDelivered(directRlc.txPdus[3]);
                }
                sn0Or1PresentAfterOooAck = false;
                for (const auto& e : pdcp->GetBufferedTxPdus())
                {
                    if (e.sn == 2U)
                    {
                        sn2PresentAfterOooAck = true;
                    }
                    if (e.sn == 0U || e.sn == 1U)
                    {
                        sn0Or1PresentAfterOooAck = true;
                    }
                }
            });

            // Subsequent ACK for SN 2 at t=40 ms -> SN 2 and previously ACKed SN 3 are both gone.
            std::vector<uint32_t> snsAfterGapFilled;
            std::size_t sduCountAfterGapFilled = 999U;
            Simulator::Schedule(MilliSeconds(40), [&]() {
                if (directRlc.txPdus.size() >= 3U)
                {
                    pdcp->GetNrRlcSapUser()->NotifyTxPduDelivered(directRlc.txPdus[2]);
                }
                sduCountAfterGapFilled = pdcp->GetBufferedTxSdus().size();
                for (const auto& e : pdcp->GetBufferedTxPdus())
                {
                    snsAfterGapFilled.push_back(e.sn);
                }
            });

            // Transmit SN 5 at t=100 ms (expires at t=300 ms, after SN 4 expires at t=210 ms).
            Simulator::Schedule(MilliSeconds(100), [pdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(105, 0x15), 1, 3};
                pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            });

            std::vector<uint32_t> snsAt220Ms;
            Simulator::Schedule(MilliSeconds(220), [&]() {
                for (const auto& e : pdcp->GetBufferedTxPdus())
                {
                    snsAt220Ms.push_back(e.sn);
                }
            });

            std::size_t sduCountAt320Ms = 999U;
            std::size_t pduCountAt320Ms = 999U;
            Simulator::Schedule(MilliSeconds(320), [&]() {
                sduCountAt320Ms = pdcp->GetBufferedTxSdus().size();
                pduCountAt320Ms = pdcp->GetBufferedTxPdus().size();
            });

            Simulator::Stop(MilliSeconds(350));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                sduCountAfterInOrderAck,
                3U,
                "[2D] In-order AM ACK for SN 0..1 must prune m_txSduBuffer even when "
                "m_isAmDrb=false");
            NS_TEST_EXPECT_MSG_EQ(snsAfterInOrderAck.size(),
                                  3U,
                                  "[2D] Only SN 2..4 must remain after ACK(0, 1)");
            if (snsAfterInOrderAck.size() == 3U)
            {
                NS_TEST_EXPECT_MSG_EQ(snsAfterInOrderAck[0], 2U, "[2D] Remaining SN 2");
                NS_TEST_EXPECT_MSG_EQ(snsAfterInOrderAck[1], 3U, "[2D] Remaining SN 3");
                NS_TEST_EXPECT_MSG_EQ(snsAfterInOrderAck[2], 4U, "[2D] Remaining SN 4");
            }
            NS_TEST_EXPECT_MSG_EQ(sn2PresentAfterOooAck,
                                  true,
                                  "[2D] Unacked SN 2 must remain buffered after out-of-order "
                                  "ACK(3)");
            NS_TEST_EXPECT_MSG_EQ(sn0Or1PresentAfterOooAck,
                                  false,
                                  "[2D] Already-ACKed SN 0..1 must remain pruned");
            NS_TEST_EXPECT_MSG_EQ(
                sduCountAfterGapFilled,
                1U,
                "[2D] Filling the ACK gap at SN 2 must leave only unacked SN 4 in m_txSduBuffer");
            NS_TEST_EXPECT_MSG_EQ(snsAfterGapFilled.size(), 1U, "[2D] Only SN 4 must remain");
            if (snsAfterGapFilled.size() == 1U)
            {
                NS_TEST_EXPECT_MSG_EQ(snsAfterGapFilled[0], 4U, "[2D] Sole remaining SN 4");
            }
            NS_TEST_EXPECT_MSG_EQ(
                snsAt220Ms.size(),
                1U,
                "[2D] DiscardTimer expiry of SN 4 at t=210 ms must leave fresh SN 5 intact");
            if (snsAt220Ms.size() == 1U)
            {
                NS_TEST_EXPECT_MSG_EQ(snsAt220Ms[0], 5U, "[2D] Only fresh SN 5 remains at 220 ms");
            }
            NS_TEST_EXPECT_MSG_EQ(sduCountAt320Ms,
                                  0U,
                                  "[2D] Subsequent DiscardTimer expiry of SN 5 at t=300 ms must "
                                  "empty m_txSduBuffer");
            NS_TEST_EXPECT_MSG_EQ(pduCountAt320Ms,
                                  0U,
                                  "[2D] GetBufferedTxPdus() must be empty at t=320 ms");
        }
    }

    /**
     * Part 3 (Sub-cases 3A-3C): Half-modulus TX buffer window enforcement preventing SN window
     * aliasing and UE HFN/SN desynchronization across SwitchDuBearer().
     */
    void RunTxBufferWindowAliasing()
    {
        // --- Sub-case 3A: Natural 12-bit SN (> mod/2 packets within DiscardTimer, no AM ACKs) ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            constexpr uint32_t kMod = 4096U;
            constexpr uint32_t kHalfMod = kMod / 2U;
            constexpr uint32_t kPreHoTotal = 2500U;
            constexpr uint32_t kLostTail = 3U;
            constexpr uint32_t kPreHoDelivered = kPreHoTotal - kLostTail; // 2497
            constexpr uint32_t kPostHoBeforeTimer = 5U;
            constexpr uint32_t kPostHoAfterTimer = 20U;
            constexpr uint32_t kTotalUnique =
                kPreHoTotal + kPostHoBeforeTimer + kPostHoAfterTimer; // 2525
            constexpr uint8_t kTagPreDelivered = 0x11;
            constexpr uint8_t kTagPreLost = 0x22;
            constexpr uint8_t kTagPostFresh = 0x33;

            MockCuPdcpSapUser cuUser;
            RecordingTaggedPdcpSapUser ueUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(12);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(12);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(5)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
            uePdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(50)));
            uePdcp->SetRnti(1);
            uePdcp->SetLcId(3);
            uePdcp->SetNrPdcpSapUser(&ueUser);

            // DU1 delivers SN 0..2496 to UE and drops SN 2497..2499 right before handover.
            du1Rlc->SetUePdcpForwarding(uePdcp, [](uint32_t sn) { return sn < kPreHoDelivered; });
            du2Rlc->SetUePdcpForwarding(uePdcp);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(2));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // At t=10 ms: transmit 2500 (> 2048) SDUs within DiscardTimer=5s (no AM ACKs).
            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                for (uint32_t seq = 0; seq < kPreHoTotal; ++seq)
                {
                    const uint8_t tag = (seq < kPreHoDelivered) ? kTagPreDelivered : kTagPreLost;
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(seq, tag, 24),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // At t=20 ms: inspect TX buffer window bound and switch DU1 -> DU2.
            std::size_t bufferedPduCountBeforeSwitch = 0U;
            std::size_t bufferedSduCountBeforeSwitch = 0U;
            uint32_t ancientAliasingInBuffer = 0U;
            bool tailLostPresentInBuffer = false;
            Simulator::Schedule(MilliSeconds(20), [&]() {
                auto pdus = cuPdcp->GetBufferedTxPdus();
                bufferedPduCountBeforeSwitch = pdus.size();
                bufferedSduCountBeforeSwitch = cuPdcp->GetBufferedTxSdus().size();

                uint32_t tailMatches = 0U;
                for (const auto& entry : pdus)
                {
                    const uint32_t distBehind = (kPreHoTotal + kMod - (entry.sn % kMod)) % kMod;
                    if (distBehind == 0U || distBehind > kHalfMod)
                    {
                        ++ancientAliasingInBuffer;
                    }
                    if (entry.sn >= kPreHoDelivered && entry.sn < kPreHoTotal)
                    {
                        ++tailMatches;
                    }
                }
                tailLostPresentInBuffer = (tailMatches == kLostTail);

                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(2)),
                                    7,
                                    4);
                cuPdcp->SetRnti(7);
                cuPdcp->SetLcId(4);
            });

            // At t=30 ms: transmit 5 post-HO SDUs (SN 2500..2504).
            Simulator::Schedule(MilliSeconds(30), [cuPdcp]() {
                for (uint32_t i = 0; i < kPostHoBeforeTimer; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kPreHoTotal + i, kTagPostFresh, 24),
                        7,
                        4};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // At t=100 ms (past 50 ms UE ReorderingTimer that would fire at t=72 ms on buggy code):
            // sample UE delivered count and RX_DELIV.
            std::size_t ueDeliveredAt100Ms = 0U;
            uint32_t ueRxSnAt100Ms = 0U;
            Simulator::Schedule(MilliSeconds(100), [&]() {
                ueDeliveredAt100Ms = ueUser.records.size();
                ueRxSnAt100Ms = uePdcp->GetStatus().rxSn;
            });

            // At t=110 ms: transmit 20 genuine post-HO SDUs (SN 2505..2524).
            Simulator::Schedule(MilliSeconds(110), [cuPdcp]() {
                for (uint32_t i = 0; i < kPostHoAfterTimer; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kPreHoTotal + kPostHoBeforeTimer + i,
                                           kTagPostFresh,
                                           24),
                        7,
                        4};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Stop(MilliSeconds(200));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                bufferedPduCountBeforeSwitch,
                kHalfMod,
                "[3A] GetBufferedTxPdus() must never exceed the PDCP half-modulus window "
                "(mod/2 = 2048)");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                bufferedSduCountBeforeSwitch,
                kHalfMod,
                "[3A] GetBufferedTxSdus() must never exceed the PDCP half-modulus window "
                "(mod/2 = 2048)");
            NS_TEST_EXPECT_MSG_EQ(
                ancientAliasingInBuffer,
                0U,
                "[3A] Ancient SNs with SnDist(TX_NEXT, sn) > mod/2 (SN 0..451) must not be "
                "returned by GetBufferedTxPdus()");
            NS_TEST_EXPECT_MSG_EQ(
                tailLostPresentInBuffer,
                true,
                "[3A] Genuinely lost recent SDUs (SN 2497..2499) must remain buffered for "
                "recovery");

            uint32_t ancientAliasingOnDu2 = 0U;
            for (uint32_t sn : du2Rlc->receivedSns)
            {
                if (sn < (kPreHoTotal - kHalfMod))
                {
                    ++ancientAliasingOnDu2;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                ancientAliasingOnDu2,
                0U,
                "[3A] SwitchDuBearer must never retransmit ancient SNs (0..451) into DU2");

            NS_TEST_EXPECT_MSG_EQ(
                ueDeliveredAt100Ms,
                kPreHoTotal + kPostHoBeforeTimer,
                "[3A] UE t-Reordering expiry must NOT deliver stale ancient duplicates");
            NS_TEST_EXPECT_MSG_EQ(
                ueRxSnAt100Ms,
                kPreHoTotal + kPostHoBeforeTimer,
                "[3A] UE RX_DELIV must remain at 2505 and NOT jump past wraparound on "
                "t-Reordering expiry");
            NS_TEST_EXPECT_MSG_EQ(
                ueUser.records.size(),
                kTotalUnique,
                "[3A] All 20 post-t-Reordering genuine post-HO SDUs must be delivered with zero "
                "blackout or HFN desync");
            NS_TEST_EXPECT_MSG_EQ(uePdcp->GetStatus().rxSn,
                                  kTotalUnique,
                                  "[3A] Final UE RX_DELIV must equal 2525");

            if (ueUser.records.size() == kTotalUnique)
            {
                uint32_t seqMismatchCount = 0U;
                uint32_t tagMismatchCount = 0U;
                for (uint32_t i = 0; i < kTotalUnique; ++i)
                {
                    if (ueUser.records[i].seq != i)
                    {
                        ++seqMismatchCount;
                    }
                    const uint8_t expectedTag =
                        (i < kPreHoDelivered)
                            ? kTagPreDelivered
                            : ((i < kPreHoTotal) ? kTagPreLost : kTagPostFresh);
                    if (ueUser.records[i].tag != expectedTag)
                    {
                        ++tagMismatchCount;
                    }
                }
                NS_TEST_EXPECT_MSG_EQ(
                    seqMismatchCount,
                    0U,
                    "[3A] UE must deliver exact monotonic sequence 0..2524 with zero duplicates");
                NS_TEST_EXPECT_MSG_EQ(
                    tagMismatchCount,
                    0U,
                    "[3A] Every delivered SDU must match its expected pre-HO/lost/post-HO tag");
            }
        }

        // --- Sub-case 3B: Sparse 18-bit SN cross-window eviction & SwitchDuBearer guard ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            constexpr uint32_t kJumpSn = 200000U;
            constexpr uint8_t kTagAncient = 0x11;
            constexpr uint8_t kTagUnacked = 0x22;
            constexpr uint8_t kTagFresh = 0x33;

            MockCuPdcpSapUser cuUser;
            RecordingTaggedPdcpSapUser ueUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            F1UProxyTestCleanupGuard guard{f1u, cuPdcp, uePdcp, du1Rlc, du2Rlc};

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(5)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
            uePdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(50)));
            uePdcp->SetRnti(15);
            uePdcp->SetLcId(4);
            uePdcp->SetNrPdcpSapUser(&ueUser);

            du2Rlc->SetUePdcpForwarding(uePdcp);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(2));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Seed 3 ancient HFN-0 SDUs at SN 0..2, jump TX/RX past half-modulus (131072), then
            // send 3 unreceived SDUs at SN 200000..200002 (dropped on DU1).
            Simulator::Schedule(MilliSeconds(5), [cuPdcp, uePdcp]() {
                for (uint32_t i = 0; i < 3U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(i, kTagAncient, 24),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
                cuPdcp->SetStatus(NrPdcp::Status{kJumpSn, 0U});
                uePdcp->SetStatus(NrPdcp::Status{0U, kJumpSn});
                for (uint32_t i = 0; i < 3U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kJumpSn + i, kTagUnacked, 24),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            std::vector<uint32_t> bufferedSnsBeforeSwitch;
            Simulator::Schedule(MilliSeconds(20), [&]() {
                for (const auto& entry : cuPdcp->GetBufferedTxPdus())
                {
                    bufferedSnsBeforeSwitch.push_back(entry.sn);
                }
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(2)),
                                    15,
                                    4);
                cuPdcp->SetRnti(15);
                cuPdcp->SetLcId(4);
            });

            // Wait past 50 ms UE ReorderingTimer before sending 5 fresh post-HO SDUs.
            Simulator::Schedule(MilliSeconds(100), [cuPdcp]() {
                for (uint32_t i = 0; i < 5U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kJumpSn + 3U + i, kTagFresh, 24),
                        15,
                        4};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Stop(MilliSeconds(160));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                bufferedSnsBeforeSwitch.size(),
                3U,
                "[3B] 18-bit GetBufferedTxPdus() must exclude ancient SN 0..2 with "
                "SnDist > 131072");
            if (bufferedSnsBeforeSwitch.size() == 3U)
            {
                for (uint32_t i = 0; i < 3U; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(bufferedSnsBeforeSwitch[i],
                                          kJumpSn + i,
                                          "[3B] Buffered SN must be 200000..200002");
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                8U,
                "[3B] DU2 must receive only 3 recovered + 5 fresh SDUs (zero ancient SN 0..2)");
            NS_TEST_EXPECT_MSG_EQ(
                ueUser.records.size(),
                8U,
                "[3B] UE must deliver exactly 8 SDUs with zero stale ancient HFN-0 duplicates");
            NS_TEST_EXPECT_MSG_EQ(uePdcp->GetStatus().rxSn,
                                  kJumpSn + 8U,
                                  "[3B] UE RX_DELIV must advance cleanly to 200008");
            if (ueUser.records.size() == 8U)
            {
                for (uint32_t i = 0; i < 8U; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(ueUser.records[i].seq,
                                          kJumpSn + i,
                                          "[3B] UE delivered 18-bit seq order");
                    NS_TEST_EXPECT_MSG_EQ(
                        static_cast<uint32_t>(ueUser.records[i].tag),
                        static_cast<uint32_t>((i < 3U) ? kTagUnacked : kTagFresh),
                        "[3B] UE delivered 18-bit tag must never contain ancient 0x11");
                }
            }
        }

        // --- Sub-case 3C: Combined full-stack AM RLC + F1-U in-flight + >mod/2 SDUs ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            constexpr uint32_t kPreHoAcked = 2500U;
            constexpr uint32_t kInFlightOnSwitch = 2U;
            constexpr uint32_t kPostHoFresh = 10U;
            constexpr uint32_t kTotalExpected = kPreHoAcked + kInFlightOnSwitch + kPostHoFresh;

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            F1AmLoopbackMacSapProvider ueMac;
            MockCuPdcpSapUser cuUser;
            RecordingTaggedPdcpSapUser ueUser;

            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> du2Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                ueMac.CancelPending();
                du1Mac.peer = nullptr;
                du2Mac.peer = nullptr;
                ueMac.peer = nullptr;
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (uePdcp)
                {
                    uePdcp->SetNrPdcpSapUser(nullptr);
                    uePdcp->SetNrRlcSapProvider(nullptr);
                    uePdcp->Dispose();
                    uePdcp = nullptr;
                }
                for (auto* rlc : {&du1Rlc, &ueRlc, &du2Rlc})
                {
                    if (*rlc)
                    {
                        (*rlc)->SetNrMacSapProvider(nullptr);
                        (*rlc)->SetNrRlcSapUser(nullptr);
                        (*rlc)->Dispose();
                        *rlc = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(5)));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
            uePdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(50)));
            uePdcp->SetRnti(1);
            uePdcp->SetLcId(3);
            uePdcp->SetNrPdcpSapUser(&ueUser);

            for (Ptr<NrNtnRlcAm> rlc : {du1Rlc, ueRlc, du2Rlc})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(600)));
                rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(100)));
                rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
                rlc->SetAttribute("PollPdu", UintegerValue(256));
                rlc->SetAttribute("PollByte", UintegerValue(1000000));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            ueRlc->SetRnti(1);
            du2Rlc->SetRnti(7);

            du1Mac.peer = ueRlc->GetNrMacSapUser();
            du2Mac.peer = ueRlc->GetNrMacSapUser();
            ueMac.peer = du1Rlc->GetNrMacSapUser();
            du1Mac.delay = MilliSeconds(5);
            du2Mac.delay = MilliSeconds(5);
            ueMac.delay = MilliSeconds(5);

            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);
            ueRlc->SetNrMacSapProvider(&ueMac);
            ueRlc->SetNrRlcSapUser(uePdcp->GetNrRlcSapUser());

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Phase 1: Deliver and AM-ACK 2500 (> 2048) 12-bit PDCP SDUs over DU1.
            Simulator::Schedule(MilliSeconds(1), [cuPdcp]() {
                for (uint32_t seq = 0; seq < kPreHoAcked; ++seq)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(seq, 0x11, 24),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(7), [du1Rlc]() {
                for (uint32_t i = 0; i < kPreHoAcked; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                    du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            Simulator::Schedule(MilliSeconds(20), [ueRlc]() {
                NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                ueRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            });

            uint32_t du1TxAckBeforeSwitch = 0U;
            std::size_t bufferedBeforeInFlight = 999U;
            Simulator::Schedule(MilliSeconds(50), [&]() {
                du1TxAckBeforeSwitch = du1Rlc->GetTxNextAck();
                bufferedBeforeInFlight = cuPdcp->GetBufferedTxSdus().size();
            });

            // Phase 2: Send 2 SDUs (2500..2501) in flight on CU->DU1 F1-U link (due t=57 ms),
            // then SwitchDuBearer() at t=54 ms before they reach DU1.
            Simulator::Schedule(MilliSeconds(52), [cuPdcp]() {
                for (uint32_t i = 0; i < kInFlightOnSwitch; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kPreHoAcked + i, 0x22, 24),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(54), [&]() {
                ueMac.peer = du2Rlc->GetNrMacSapUser();
                f1u->SwitchDuBearer(du2Rlc, NrNtnF1UProxy::DelayProviderCallback(), 7, 3);
                cuPdcp->SetRnti(7);
            });

            Simulator::Schedule(MilliSeconds(62), [du2Rlc]() {
                for (uint32_t i = 0; i < kInFlightOnSwitch; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 7, 3};
                    du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            // Phase 3: Wait past 50 ms UE t-Reordering, then send 10 genuine post-HO SDUs.
            std::size_t ueDeliveredAt145Ms = 0U;
            uint32_t ueRxSnAt145Ms = 0U;
            Simulator::Schedule(MilliSeconds(145), [&]() {
                ueDeliveredAt145Ms = ueUser.records.size();
                ueRxSnAt145Ms = uePdcp->GetStatus().rxSn;
            });

            Simulator::Schedule(MilliSeconds(150), [cuPdcp]() {
                for (uint32_t i = 0; i < kPostHoFresh; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kPreHoAcked + kInFlightOnSwitch + i, 0x33, 24),
                        7,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(158), [du2Rlc]() {
                for (uint32_t i = 0; i < kPostHoFresh; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 7, 3};
                    du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            Simulator::Schedule(MilliSeconds(170), [ueRlc]() {
                NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                ueRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            });

            Simulator::Stop(MilliSeconds(210));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du1TxAckBeforeSwitch,
                kPreHoAcked,
                "[3C] Precondition: DU1 NrNtnRlcAm must ACK all 2500 pre-HO SDUs");
            NS_TEST_EXPECT_MSG_EQ(
                bufferedBeforeInFlight,
                0U,
                "[3C] All 2500 AM-acknowledged SDUs must be pruned from CU NrPdcp TX buffer");
            NS_TEST_EXPECT_MSG_EQ(
                du1Rlc->GetTxNext(),
                kPreHoAcked,
                "[3C] Cancelled in-flight SDUs 2500..2501 must never reach old DU1");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->GetTxNext(),
                kInFlightOnSwitch + kPostHoFresh,
                "[3C] DU2 must transmit exactly 2 salvaged in-flight + 10 post-HO SDUs");
            NS_TEST_EXPECT_MSG_EQ(
                ueDeliveredAt145Ms,
                kPreHoAcked + kInFlightOnSwitch,
                "[3C] Zero stale duplicates may be delivered after UE t-Reordering window");
            NS_TEST_EXPECT_MSG_EQ(
                ueRxSnAt145Ms,
                kPreHoAcked + kInFlightOnSwitch,
                "[3C] UE RX_DELIV must remain synchronized at 2502 after t-Reordering window");
            NS_TEST_EXPECT_MSG_EQ(
                ueUser.records.size(),
                kTotalExpected,
                "[3C] UE NrPdcp must deliver all 2512 unique SDUs across DU switch");
            NS_TEST_EXPECT_MSG_EQ(uePdcp->GetStatus().rxSn,
                                  kTotalExpected,
                                  "[3C] Final UE RX_DELIV must equal 2512");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->GetTxNextAck(),
                kInFlightOnSwitch + kPostHoFresh,
                "[3C] DU2 NrNtnRlcAm must receive STATUS ACK for all 12 post-switch SDUs");
        }
    }

    void DoRun() override
    {
        RunInFlightRecoveryAndSapCleanup();
        RunAmDeliveryConfirmationPruning();
        RunTxBufferWindowAliasing();
    }
};

/**
 * @ingroup tests
 * @brief Build a complete UL RLC-AM Data PDU encapsulating a single DATA PDCP PDU.
 *
 * @param rlcSn 10-bit RLC-AM sequence number.
 * @param pdcpSn 12-bit PDCP sequence number.
 * @param sduBytes Payload size in bytes.
 * @return Packet ready for NrMacSapUser::ReceivePdu().
 */
Ptr<Packet>
CreateUlRlcAmPduWithPdcp(uint16_t rlcSn, uint32_t pdcpSn, uint32_t sduBytes)
{
    Ptr<Packet> p = CreateMarkedSdu(sduBytes, 0x2A);
    NrPdcpHeader pdcpHdr;
    pdcpHdr.SetDcBit(NrPdcpHeader::DATA_PDU);
    pdcpHdr.SetSequenceNumber(pdcpSn);
    p->AddHeader(pdcpHdr);
    NrPdcpTag pdcpTag(Simulator::Now());
    p->AddByteTag(pdcpTag, 1, pdcpHdr.GetSerializedSize());

    NrRlcAmHeader rlcHdr;
    rlcHdr.SetDataPdu();
    rlcHdr.SetResegmentationFlag(NrRlcAmHeader::PDU);
    rlcHdr.SetPollingBit(NrRlcAmHeader::STATUS_REPORT_NOT_REQUESTED);
    rlcHdr.SetLastSegmentFlag(NrRlcAmHeader::LAST_PDU_SEGMENT);
    rlcHdr.SetSegmentOffset(0);
    rlcHdr.SetFramingInfo(NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE);
    rlcHdr.SetSequenceNumber(nr::SequenceNumber10(rlcSn));
    rlcHdr.PushExtensionBit(NrRlcAmHeader::DATA_FIELD_FOLLOWS);
    p->AddHeader(rlcHdr);
    NrRlcTag rlcTag(Simulator::Now());
    p->AddByteTag(rlcTag, 1, rlcHdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Spy NrMacSapProvider mirroring BwpManagerGnb::m_ueInfo UE lifecycle checks without
 *        aborting, recording stale BSRs for removed UEs or post-dispose deliveries cleanly.
 */
class F1MgrSpyMacSapProvider : public NrMacSapProvider
{
  public:
    /**
     * Record a PDU transmission request (unused in these BSR-focused checks).
     *
     * @param params MAC TX PDU parameters.
     */
    void TransmitPdu(TransmitPduParameters /*params*/) override
    {
    }

    /**
     * Record an RLC BufferStatusReport and flag any BSR targeting a removed UE or fired after
     * F1 split manager disposal.
     *
     * @param params Buffer status report parameters.
     */
    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        if (markDisposed && params.lcid > 2)
        {
            ++bsrAfterDispose;
            return;
        }
        if (params.lcid <= 2)
        {
            return;
        }
        if (activeRntis.find(params.rnti) == activeRntis.end())
        {
            ++bsrForRemovedUeCount;
            return;
        }
        ++bsrForActiveUeCount;
        bsrTimesByRnti[params.rnti].push_back(Simulator::Now());
    }

    std::set<uint16_t> activeRntis;                  ///< RNTIs currently registered in BWP/MAC
    std::map<uint16_t, std::vector<Time>> bsrTimesByRnti; ///< Active DRB BSR arrival timestamps
    uint32_t bsrForActiveUeCount{0};                 ///< Active-UE DRB BSR count
    uint32_t bsrForRemovedUeCount{0};                ///< Stale DRB BSRs after RemoveUe (Bwp crash)
    uint32_t bsrAfterDispose{0};                     ///< DRB BSRs observed after manager Dispose()
    bool markDisposed{false};                        ///< Set true once manager is disposed
};

/**
 * @ingroup tests
 * @brief Spy NrPdcpSapUser safely intercepting UL PDCP SDUs that would otherwise dereference
 *        a freed NrUeManager after RemoveUe().
 */
class F1MgrSpyPdcpSapUser : public NrPdcpSapUser
{
  public:
    /**
     * Constructor binding the active RNTI set maintained by the MAC/CCM spy.
     *
     * @param active Pointer to the active RNTI set.
     */
    explicit F1MgrSpyPdcpSapUser(const std::set<uint16_t>* active)
        : m_activeRntis(active)
    {
    }

    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        if (markDisposed)
        {
            ++ulAfterDispose;
            return;
        }
        if (m_activeRntis && m_activeRntis->find(params.rnti) == m_activeRntis->end())
        {
            ++ulForRemovedUeCount;
            return;
        }
        ++ulForActiveUeCount;
        ulTimesByRnti[params.rnti].push_back(Simulator::Now());
    }

    std::map<uint16_t, std::vector<Time>> ulTimesByRnti; ///< Active UL PDCP SDU arrival times
    uint32_t ulForActiveUeCount{0};                      ///< Active-UE UL SDU count
    uint32_t ulForRemovedUeCount{0};                     ///< Stale UL SDUs after RemoveUe (UAF)
    uint32_t ulAfterDispose{0};                          ///< UL SDUs observed after manager Dispose
    bool markDisposed{false};                            ///< Set true once manager is disposed

  private:
    const std::set<uint16_t>* m_activeRntis{nullptr}; ///< Active RNTIs on the gNB
};

/**
 * @ingroup tests
 * @brief Minimal NrGnbCmacSapProvider stub for unit-testing NrGnbRrc with NrNtnF1SplitManager.
 */
class F1MgrStubCmacSapProvider : public NrGnbCmacSapProvider
{
  public:
    void ConfigureMac(uint16_t /*ulBandwidth*/, uint16_t /*dlBandwidth*/) override
    {
    }

    void AddUe(uint16_t /*rnti*/) override
    {
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    void AddLc(LcInfo /*lcinfo*/, NrMacSapUser* /*msu*/) override
    {
    }

    void ReconfigureLc(LcInfo /*lcinfo*/) override
    {
    }

    void ReleaseLc(uint16_t /*rnti*/, uint8_t /*lcid*/) override
    {
    }

    void UeUpdateConfigurationReq(UeConfig /*params*/) override
    {
    }

    RachConfig GetRachConfig() override
    {
        RachConfig cfg{};
        cfg.numberOfRaPreambles = 50;
        cfg.preambleTransMax = 50;
        cfg.raResponseWindowSize = 3;
        cfg.connEstFailCount = 1;
        return cfg;
    }

    AllocateNcRaPreambleReturnValue AllocateNcRaPreamble(uint16_t /*rnti*/) override
    {
        AllocateNcRaPreambleReturnValue ret{};
        ret.valid = true;
        ret.raPreambleId = 55;
        ret.raPrachMaskIndex = 0;
        return ret;
    }

    bool IsMaxSrsReached() const override
    {
        return false;
    }
};

/**
 * @ingroup tests
 * @brief Minimal NrGnbCphySapProvider stub for unit-testing NrGnbRrc with NrNtnF1SplitManager.
 */
class F1MgrStubCphySapProvider : public NrGnbCphySapProvider
{
  public:
    void SetCellId(uint16_t /*cellId*/) override
    {
    }

    void SetBandwidth(uint16_t /*ulBandwidth*/, uint16_t /*dlBandwidth*/) override
    {
    }

    void SetArfcn(uint32_t /*arfcn*/) override
    {
    }

    void AddUe(uint16_t /*rnti*/) override
    {
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    void SetPa(uint16_t /*rnti*/, double /*pa*/) override
    {
    }

    void SetTransmissionMode(uint16_t /*rnti*/, uint8_t /*txMode*/) override
    {
    }

    void SetSrsConfigurationIndex(uint16_t /*rnti*/, uint16_t /*srsCi*/) override
    {
    }

    void SetMasterInformationBlock(NrRrcSap::MasterInformationBlock /*mib*/) override
    {
    }

    void SetSystemInformationBlockType1(NrRrcSap::SystemInformationBlockType1 /*sib1*/) override
    {
    }

    int8_t GetReferenceSignalPower() override
    {
        return 0;
    }
};

/**
 * @ingroup tests
 * @brief Minimal NrCcmRrcSapProvider stub synchronizing active RNTIs into F1MgrSpyMacSapProvider.
 */
class F1MgrSpyCcmRrcSapProvider : public NrCcmRrcSapProvider
{
  public:
    /**
     * Constructor.
     *
     * @param macSpy Companion MAC spy whose activeRntis set mirrors CCM UE membership.
     */
    explicit F1MgrSpyCcmRrcSapProvider(F1MgrSpyMacSapProvider* macSpy)
        : m_macSpy(macSpy)
    {
    }

    void ReportUeMeas(uint16_t /*rnti*/, NrRrcSap::MeasResults /*measResults*/) override
    {
    }

    void AddUe(uint16_t rnti, uint8_t /*state*/) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeRntis.insert(rnti);
        }
    }

    void AddLc(NrGnbCmacSapProvider::LcInfo /*lcInfo*/, NrMacSapUser* /*msu*/) override
    {
    }

    void RemoveUe(uint16_t rnti) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeRntis.erase(rnti);
        }
    }

    std::vector<LcsConfig> SetupDataRadioBearer(NrQosFlow flow,
                                                uint8_t /*qfi*/,
                                                uint16_t rnti,
                                                uint8_t lcid,
                                                uint8_t lcGroup,
                                                NrMacSapUser* msu) override
    {
        LcsConfig cfg{};
        cfg.componentCarrierId = 0;
        cfg.lc.rnti = rnti;
        cfg.lc.lcId = lcid;
        cfg.lc.lcGroup = lcGroup;
        cfg.lc.fiveQi = flow.fiveQi;
        cfg.lc.resourceType = flow.GetResourceType();
        cfg.msu = msu;
        return {cfg};
    }

    std::vector<uint8_t> ReleaseDataRadioBearer(uint16_t /*rnti*/, uint8_t /*lcid*/) override
    {
        return {0};
    }

    NrMacSapUser* ConfigureSignalBearer(NrGnbCmacSapProvider::LcInfo /*lcInfo*/,
                                        NrMacSapUser* rlcMacSapUser) override
    {
        return rlcMacSapUser;
    }

    void RegisterSignalBearer(uint16_t /*rnti*/,
                              uint8_t /*lcid*/,
                              NrMacSapUser* /*rlcMacSapUser*/) override
    {
    }

  private:
    F1MgrSpyMacSapProvider* m_macSpy{nullptr}; ///< Companion MAC spy tracking active RNTIs
};

/**
 * @ingroup tests
 * @brief Minimal NrEpcGnbS1SapProvider stub recording S1 signaling from NrGnbRrc.
 */
class F1MgrSpyS1SapProvider : public NrEpcGnbS1SapProvider
{
  public:
    void InitialUeMessage(uint64_t /*imsi*/, uint16_t /*rnti*/) override
    {
        ++initialUeCount;
    }

    void DoSendReleaseIndication(uint64_t /*imsi*/, uint16_t /*rnti*/, uint8_t /*qfi*/) override
    {
    }

    void PathSwitchRequest(PathSwitchRequestParameters params) override
    {
        ++pathSwitchRequestCount;
        lastPathSwitchRnti = params.rnti;
    }

    void UeContextRelease(uint16_t /*rnti*/) override
    {
        ++ueContextReleaseCount;
    }

    uint32_t initialUeCount{0};         ///< InitialUeMessage invocations
    uint32_t pathSwitchRequestCount{0}; ///< PathSwitchRequest invocations
    uint16_t lastPathSwitchRnti{0};     ///< RNTI from latest PathSwitchRequest
    uint32_t ueContextReleaseCount{0};  ///< UeContextRelease invocations
};

/**
 * @ingroup tests
 * @brief Minimal NrEpcX2SapProvider stub capturing target RNTI allocated on X2 HandoverRequest.
 */
class F1MgrSpyX2SapProvider : public NrEpcX2SapProvider
{
  public:
    void SendHandoverRequest(HandoverRequestParams /*params*/) override
    {
    }

    void SendHandoverRequestAck(HandoverRequestAckParams params) override
    {
        ++hoReqAckCount;
        lastNewGnbUeX2apId = params.newGnbUeX2apId;
    }

    void SendHandoverPreparationFailure(HandoverPreparationFailureParams /*params*/) override
    {
    }

    void SendSnStatusTransfer(SnStatusTransferParams /*params*/) override
    {
    }

    void SendUeContextRelease(UeContextReleaseParams /*params*/) override
    {
        ++x2UeContextReleaseCount;
    }

    void SendLoadInformation(LoadInformationParams /*params*/) override
    {
    }

    void SendResourceStatusUpdate(ResourceStatusUpdateParams /*params*/) override
    {
    }

    void SendUeData(UeDataParams /*params*/) override
    {
    }

    void SendHandoverCancel(HandoverCancelParams /*params*/) override
    {
    }

    uint32_t hoReqAckCount{0};           ///< HandoverRequestAck count
    uint16_t lastNewGnbUeX2apId{0};      ///< Target RNTI assigned in last HO request ack
    uint32_t x2UeContextReleaseCount{0}; ///< X2 UeContextRelease count
};

/**
 * @ingroup tests
 * @brief MapScheduler wrapper observing non-cancelled event executions in a time window so tests
 *        can verify DoDispose() cancels pending 5 ms AttachNewBearers events and disconnects
 *        raw-this RRC trace callbacks without triggering UAF in TDD Red.
 */
class F1MgrInspectingMapScheduler : public MapScheduler
{
  public:
    /**
     * Register TypeId for Simulator::SetScheduler().
     *
     * @return TypeId of F1MgrInspectingMapScheduler.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::NrNtnF1SplitTestInspectingMapScheduler")
                                .SetParent<MapScheduler>()
                                .AddConstructor<F1MgrInspectingMapScheduler>();
        return tid;
    }

    Scheduler::Event RemoveNext() override
    {
        Scheduler::Event ev = MapScheduler::RemoveNext();
        if (s_windowActive && ev.impl && !ev.impl->IsCancelled())
        {
            const uint64_t ts = ev.key.m_ts;
            if (ts > s_windowStartTs && ts < s_windowEndTs)
            {
                ++s_nonCancelledInWindow;
            }
        }
        return ev;
    }

    /**
     * Reset all static observation state between test cases.
     */
    static void Reset()
    {
        s_windowActive = false;
        s_windowStartTs = 0;
        s_windowEndTs = 0;
        s_nonCancelledInWindow = 0;
    }

    /**
     * Arm observation of non-cancelled event executions strictly inside (start, end).
     *
     * @param start Exclusive lower timestamp bound.
     * @param end Exclusive upper timestamp bound.
     */
    static void ArmWindow(Time start, Time end)
    {
        s_windowStartTs = static_cast<uint64_t>(start.GetTimeStep());
        s_windowEndTs = static_cast<uint64_t>(end.GetTimeStep());
        s_nonCancelledInWindow = 0;
        s_windowActive = true;
    }

    /**
     * Return number of non-cancelled events popped inside the armed window.
     *
     * @return Count of non-cancelled events executed in (start, end).
     */
    static uint32_t GetNonCancelledInWindow()
    {
        return s_nonCancelledInWindow;
    }

  private:
    static bool s_windowActive;            ///< True while event window monitoring is active
    static uint64_t s_windowStartTs;       ///< Exclusive lower timestamp bound in ticks
    static uint64_t s_windowEndTs;         ///< Exclusive upper timestamp bound in ticks
    static uint32_t s_nonCancelledInWindow; ///< Count of non-cancelled events executed in window
};

bool F1MgrInspectingMapScheduler::s_windowActive = false;
uint64_t F1MgrInspectingMapScheduler::s_windowStartTs = 0;
uint64_t F1MgrInspectingMapScheduler::s_windowEndTs = 0;
uint32_t F1MgrInspectingMapScheduler::s_nonCancelledInWindow = 0;

/**
 * @ingroup tests
 * @brief Lightweight real-NrGnbRrc + spy-SAP unit harness with RAII cleanup for deterministic
 *        testing of NrNtnF1SplitManager lifecycle, HO-in, RNTI > 256, and RNTI reuse.
 */
struct F1SplitManagerUnitHarness
{
    F1MgrSpyMacSapProvider macSpy;             ///< MAC SAP spy tracking active RNTIs and BSRs
    F1MgrSpyPdcpSapUser pdcpSpy{&macSpy.activeRntis}; ///< PDCP SAP spy preventing UAF on Red
    F1MgrStubCmacSapProvider cmacStub;         ///< CMAC SAP stub
    F1MgrStubCphySapProvider cphyStub;         ///< CPHY SAP stub
    F1MgrSpyCcmRrcSapProvider ccmSpy{&macSpy}; ///< CCM SAP spy syncing UE membership to macSpy
    F1MgrSpyS1SapProvider s1Spy;               ///< S1 SAP spy
    F1MgrSpyX2SapProvider x2Spy;               ///< X2 SAP spy
    RecordingGnbRrcSapUser rrcUserSpy;         ///< RRC SAP User spy

    Ptr<NrGnbNetDevice> gnbDev;          ///< gNB device under test
    Ptr<NrGnbRrc> gnbRrc;                ///< Real gNB RRC under test
    Ptr<nr::NrGnbRrcProtocolReal> proto; ///< Aggregated RRC protocol instance
    Ptr<BandwidthPartGnb> bwp;           ///< Single BWP providing cellId/PHY/MAC metadata
    Ptr<NrNtnF1SplitManager> f1Mgr;      ///< F1 split manager under test
    Ptr<NrNtnF1CProxy> heldF1c;          ///< Optional retained F1-C proxy handle for dispose checks
    Ptr<NrNtnF1UProxy> heldF1u;          ///< Optional retained F1-U proxy handle for dispose checks

    uint32_t nextTeid{100};  ///< Monotonic S1-U TEID counter
    uint16_t nextX2apId{1};  ///< Monotonic X2AP ID counter

    /**
     * Initialize real NrGnbNetDevice, NrGnbRrc, single BWP, and NrNtnF1SplitManager.
     *
     * @param f1Delay One-way F1-C/F1-U propagation delay to configure on the manager.
     * @param useInspectingScheduler If true, install F1MgrInspectingMapScheduler before creating
     *        simulation objects.
     */
    void Init(Time f1Delay, bool useInspectingScheduler = false)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);
        F1MgrInspectingMapScheduler::Reset();

        if (useInspectingScheduler)
        {
            ObjectFactory schedFactory;
            schedFactory.SetTypeId(F1MgrInspectingMapScheduler::GetTypeId());
            Simulator::SetScheduler(schedFactory);
        }

        Config::SetDefault("ns3::NrRlcAm::BufferStatusReportTimer", TimeValue(MilliSeconds(10)));

        gnbDev = CreateObject<NrGnbNetDevice>();
        gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                             PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));

        gnbRrc = CreateObject<NrGnbRrc>();
        gnbRrc->GetNrCcmRrcSapUser()->SetNumberOfComponentCarriers(1);
        gnbRrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
        gnbRrc->SetAttribute("EnableRachLessHandover", BooleanValue(true));

        proto = CreateObject<nr::NrGnbRrcProtocolReal>();
        gnbRrc->AggregateObject(proto);

        gnbRrc->SetNrGnbCmacSapProvider(&cmacStub, 0);
        gnbRrc->SetNrGnbCphySapProvider(&cphyStub, 0);
        gnbRrc->SetNrCcmRrcSapProvider(&ccmSpy);
        gnbRrc->SetNrMacSapProvider(&macSpy);
        gnbRrc->SetS1SapProvider(&s1Spy);
        gnbRrc->SetEpcX2SapProvider(&x2Spy);
        gnbRrc->SetNrGnbRrcSapUser(&rrcUserSpy);

        bwp = CreateObject<BandwidthPartGnb>();
        bwp->SetCellId(1);
        bwp->SetBwpId(0);
        Ptr<NrGnbPhy> phy = CreateObject<NrGnbPhy>();
        Ptr<NrGnbMac> mac = CreateObject<NrGnbMac>();
        Ptr<NrMacSchedulerTdmaRR> sched = CreateObject<NrMacSchedulerTdmaRR>();
        phy->SetPhySapUser(mac->GetPhySapUser());
        mac->SetNrMacSchedSapProvider(sched->GetMacSchedSapProvider());
        sched->SetMacSchedSapUser(mac->GetNrMacSchedSapUser());
        bwp->SetPhy(phy);
        bwp->SetMac(mac);
        bwp->SetNrMacScheduler(sched);
        std::map<uint8_t, Ptr<BandwidthPartGnb>> ccMap;
        ccMap[0] = bwp;
        gnbRrc->ConfigureCarriers(ccMap);

        gnbDev->SetRrc(gnbRrc);

        f1Mgr = CreateObject<NrNtnF1SplitManager>();
        f1Mgr->SetFixedOneWayDelay(f1Delay);
        f1Mgr->Install(gnbDev);
    }

    /**
     * Perform initial RRC attach and establish @p numDrbs AM Data Radio Bearers for a UE.
     *
     * @param imsi UE IMSI.
     * @param numDrbs Number of DRBs to establish (1 or 2; uses QFI 1 and QFI 3).
     * @param bindSpyPdcpUser If true, bind pdcpSpy as NrPdcpSapUser on each created DRB.
     * @return Assigned C-RNTI.
     */
    uint16_t AttachUeWithDrbs(uint64_t imsi, uint8_t numDrbs, bool bindSpyPdcpUser = true)
    {
        const uint16_t rnti = gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();

        NrRrcSap::RrcConnectionRequest req{};
        req.ueIdentity = imsi;
        gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);

        NrRrcSap::RrcConnectionSetupCompleted setupComp{};
        setupComp.rrcTransactionIdentifier = 0;
        gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti, setupComp);

        Simulator::ScheduleNow([this, rnti, numDrbs, bindSpyPdcpUser]() {
            NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ctxReq{};
            ctxReq.rnti = rnti;
            gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ctxReq);

            const uint8_t qfis[2] = {1, 3};
            for (uint8_t i = 0; i < numDrbs && i < 2; ++i)
            {
                NrEpcGnbS1SapUser::DataRadioBearerSetupRequestParameters drbReq{};
                drbReq.rnti = rnti;
                drbReq.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                drbReq.qfi = qfis[i];
                drbReq.gtpTeid = nextTeid++;
                drbReq.transportLayerAddress = Ipv4Address("10.0.0.1");
                gnbRrc->GetS1SapUser()->DataRadioBearerSetupRequest(drbReq);
            }

            for (uint8_t i = 0; i < numDrbs && i < 2; ++i)
            {
                NrRrcSap::RrcConnectionReconfigurationCompleted reconfComp{};
                reconfComp.rrcTransactionIdentifier = 0;
                gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(
                    rnti,
                    reconfComp);
            }

            if (bindSpyPdcpUser)
            {
                Simulator::ScheduleNow([this, rnti]() {
                    Ptr<NrUeManager> ueMgr = gnbRrc->GetUeManager(rnti);
                    if (!ueMgr)
                    {
                        return;
                    }
                    for (const auto& [drbId, drbInfo] : ueMgr->GetDrbMap())
                    {
                        if (drbInfo && drbInfo->m_pdcp)
                        {
                            drbInfo->m_pdcp->SetNrPdcpSapUser(&pdcpSpy);
                        }
                    }
                });
            }
        });
        return rnti;
    }

    /**
     * Perform X2 handover-in of a UE with @p numDrbs AM DRBs without firing ConnectionEstablished
     * or ConnectionReconfiguration, ending with HandoverEndOk.
     *
     * @param imsi UE IMSI.
     * @param numDrbs Number of DRBs to admit (1 or 2; uses QFI 1 and QFI 3).
     * @param bindSpyPdcpUser If true, bind pdcpSpy as NrPdcpSapUser on each admitted DRB.
     * @return Target C-RNTI assigned by NrGnbRrc.
     */
    uint16_t HandoverInUeWithDrbs(uint64_t imsi, uint8_t numDrbs, bool bindSpyPdcpUser = true)
    {
        const uint8_t qfis[2] = {1, 3};
        const uint16_t oldX2apId = nextX2apId++;

        NrEpcX2SapUser::HandoverRequestParams hoReq{};
        hoReq.oldGnbUeX2apId = oldX2apId;
        hoReq.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
        hoReq.sourceCellId = 99;
        hoReq.targetCellId = 1;
        hoReq.mmeUeS1apId = imsi;

        for (uint8_t i = 0; i < numDrbs && i < 2; ++i)
        {
            NrEpcX2Sap::ErabToBeSetupItem item{};
            item.erabId = qfis[i];
            item.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
            item.dlForwarding = false;
            item.transportLayerAddress = Ipv4Address("10.0.0.1");
            item.gtpTeid = nextTeid++;
            hoReq.bearers.push_back(item);
        }

        gnbRrc->GetEpcX2SapUser()->RecvHandoverRequest(hoReq);
        const uint16_t targetRnti = x2Spy.lastNewGnbUeX2apId;

        NrEpcX2SapUser::SnStatusTransferParams snParams{};
        snParams.oldGnbUeX2apId = oldX2apId;
        snParams.newGnbUeX2apId = targetRnti;
        snParams.sourceCellId = 99;
        snParams.targetCellId = 1;
        for (uint8_t i = 0; i < numDrbs && i < 2; ++i)
        {
            NrEpcX2Sap::ErabsSubjectToStatusTransferItem st{};
            st.erabId = qfis[i];
            st.dlPdcpSn = 0;
            st.ulPdcpSn = 0;
            snParams.erabsSubjectToStatusTransferList.push_back(st);
        }
        gnbRrc->GetEpcX2SapUser()->RecvSnStatusTransfer(snParams);

        NrRrcSap::RrcConnectionReconfigurationCompleted hoComp{};
        hoComp.rrcTransactionIdentifier = 0;
        gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(targetRnti,
                                                                                   hoComp);

        Simulator::ScheduleNow([this, targetRnti, bindSpyPdcpUser]() {
            NrEpcGnbS1SapUser::PathSwitchRequestAcknowledgeParameters ack{};
            ack.rnti = targetRnti;
            gnbRrc->GetS1SapUser()->PathSwitchRequestAcknowledge(ack);

            Ptr<NrUeManager> ueMgr = gnbRrc->GetUeManager(targetRnti);
            if (bindSpyPdcpUser && ueMgr)
            {
                for (const auto& [drbId, drbInfo] : ueMgr->GetDrbMap())
                {
                    if (drbInfo && drbInfo->m_pdcp)
                    {
                        drbInfo->m_pdcp->SetNrPdcpSapUser(&pdcpSpy);
                    }
                }
            }
        });
        return targetRnti;
    }

    /**
     * Synchronously release a UE context on NrGnbRrc (firing NotifyConnectionRelease immediately).
     *
     * @param rnti C-RNTI of the UE to release.
     */
    void ReleaseUeSync(uint16_t rnti)
    {
        if (Ptr<NrUeManager> ueMgr = gnbRrc->GetUeManager(rnti))
        {
            ueMgr->SendRrcConnectionRelease();
        }
    }

    /**
     * Advance NrGnbRrc::m_lastAllocatedRnti by @p count allocate-and-release cycles.
     *
     * @param count Number of dummy RNTI allocations to consume and immediately remove.
     */
    void AdvanceRntiAllocator(uint32_t count)
    {
        for (uint32_t i = 0; i < count; ++i)
        {
            const uint16_t tmp = gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
            ReleaseUeSync(tmp);
        }
    }

    /**
     * Dispose all ns-3 objects and destroy Simulator state before stack spies unwind.
     */
    ~F1SplitManagerUnitHarness()
    {
        F1MgrInspectingMapScheduler::Reset();
        if (heldF1u)
        {
            heldF1u->Dispose();
            heldF1u = nullptr;
        }
        if (heldF1c)
        {
            heldF1c->Dispose();
            heldF1c = nullptr;
        }
        if (f1Mgr)
        {
            for (auto& p : f1Mgr->GetF1UProxies())
            {
                if (p)
                {
                    p->Dispose();
                }
            }
            if (auto f1c = f1Mgr->GetF1CProxy())
            {
                f1c->Dispose();
            }
            f1Mgr->Dispose();
            f1Mgr = nullptr;
        }
        if (gnbRrc)
        {
            for (const auto& [rnti, ueMgr] : gnbRrc->GetUeMap())
            {
                if (!ueMgr)
                {
                    continue;
                }
                for (const auto& [drbId, drbInfo] : ueMgr->GetDrbMap())
                {
                    if (drbInfo && drbInfo->m_pdcp)
                    {
                        drbInfo->m_pdcp->SetNrPdcpSapUser(nullptr);
                    }
                    if (drbInfo && drbInfo->m_rlc)
                    {
                        drbInfo->m_rlc->SetNrMacSapProvider(nullptr);
                    }
                }
            }
            gnbRrc->SetNrGnbRrcSapUser(nullptr);
            gnbRrc->SetNrMacSapProvider(nullptr);
            gnbRrc->SetNrCcmRrcSapProvider(nullptr);
            gnbRrc->SetS1SapProvider(nullptr);
            gnbRrc->SetEpcX2SapProvider(nullptr);
        }
        if (proto)
        {
            proto->SetNrGnbRrcSapProvider(nullptr);
            proto = nullptr;
        }
        if (bwp)
        {
            if (auto sched = bwp->GetScheduler())
            {
                sched->Dispose();
            }
            if (auto phy = bwp->GetPhy())
            {
                phy->Dispose();
            }
            if (auto mac = bwp->GetMac())
            {
                mac->Dispose();
            }
            bwp->Dispose();
            bwp = nullptr;
        }
        if (gnbDev)
        {
            gnbDev->Dispose();
            gnbDev = nullptr;
        }
        gnbRrc = nullptr;
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.473 Sec. 8.3.3 / TS 38.425 Sec. 5 UE release cleanup in
 *        NrNtnF1SplitManager: detaching and disposing F1-U proxies on NotifyConnectionRelease,
 *        preventing stale DL DeliverToDuRlc / RLC periodic BSR and UL DeliverToCuPdcp UAF,
 *        releasing strong Ptr<NrPdcp>/Ptr<NrRlc>, and preventing RNTI-reuse F1-U bypass.
 */
class NrNtnF1SplitManagerUeReleaseAndReuseTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1SplitManagerUeReleaseAndReuseTestCase()
        : TestCase("NrNtnF1SplitManager detaches and disposes F1-U proxies on UE release, "
                   "prevents stale BSR and UL deliveries, drops bearer refs, and handles RNTI reuse")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case 1A: Multi-DRB UE release cancels in-flight DL, BSR timer, and UL UAF ---
        {
            F1SplitManagerUnitHarness h;
            h.Init(MilliSeconds(20));

            uint16_t rntiA = 0;
            uint16_t rntiB = 0;
            uint32_t proxiesBeforeRelease = 0;
            uint32_t activeBsrBeforeRelease = 0;
            uint32_t proxiesAfterRelease = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rntiA = h.AttachUeWithDrbs(1001, 2, true);
                rntiB = h.AttachUeWithDrbs(1002, 1, true);
            });

            // At t=20 ms: push DL SDU on UE A DRB 3 -> reaches DU RLC at t=40 ms, arming BSR timer.
            Simulator::Schedule(MilliSeconds(20), [&]() {
                proxiesBeforeRelease = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                auto drbMap = h.gnbRrc->GetUeManager(rntiA)->GetDrbMap();
                Ptr<NrDataRadioBearerInfo> drb3 = drbMap.at(3);
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(200, 0x11),
                                                               rntiA,
                                                               drb3->m_logicalChannelIdentity};
                drb3->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            });

            // At t=55 ms: enqueue in-flight DL (t=75 ms) and UL (t=75 ms) right before release.
            Simulator::Schedule(MilliSeconds(55), [&]() {
                activeBsrBeforeRelease = h.macSpy.bsrForActiveUeCount;
                auto drbMap = h.gnbRrc->GetUeManager(rntiA)->GetDrbMap();
                Ptr<NrDataRadioBearerInfo> drb3 = drbMap.at(3);

                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(200, 0x12),
                                                               rntiA,
                                                               drb3->m_logicalChannelIdentity};
                drb3->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);

                NrMacSapUser::ReceivePduParameters rx{};
                rx.p = CreateUlRlcAmPduWithPdcp(0, 0, 120);
                rx.rnti = rntiA;
                rx.lcid = drb3->m_logicalChannelIdentity;
                drb3->m_rlc->GetNrMacSapUser()->ReceivePdu(rx);
            });

            // At t=60 ms: release UE A (RemoveUe -> NotifyConnectionRelease); UE B stays active.
            Simulator::Schedule(MilliSeconds(60), [&]() {
                h.gnbRrc->GetUeManager(rntiA)->SendRrcConnectionRelease();
                proxiesAfterRelease = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
            });

            // At t=65 ms: verify sibling UE B still flows through its F1-U proxy with 20 ms delay.
            Simulator::Schedule(MilliSeconds(65), [&]() {
                auto drbMap = h.gnbRrc->GetUeManager(rntiB)->GetDrbMap();
                Ptr<NrDataRadioBearerInfo> drb3 = drbMap.at(3);
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(180, 0x22),
                                                               rntiB,
                                                               drb3->m_logicalChannelIdentity};
                drb3->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            });

            Simulator::Stop(MilliSeconds(130));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(proxiesBeforeRelease,
                                  3U,
                                  "[1A] Precondition: 2 DRBs on UE A + 1 DRB on UE B must have "
                                  "3 F1-U proxies");
            NS_TEST_EXPECT_MSG_GT(activeBsrBeforeRelease,
                                  0U,
                                  "[1A] Precondition: UE A DU RLC BSR must be active pre-release");
            NS_TEST_EXPECT_MSG_EQ(proxiesAfterRelease,
                                  1U,
                                  "[1A] Releasing UE A must detach and erase both of UE A's F1-U "
                                  "proxies while retaining sibling UE B's proxy");
            NS_TEST_EXPECT_MSG_EQ(
                h.macSpy.bsrForRemovedUeCount,
                0U,
                "[1A] No in-flight DL DeliverToDuRlc or orphaned RLC periodic BSR timer may "
                "report buffer status for a released RNTI (would crash BwpManagerGnb::GetBwpIndex)");
            NS_TEST_EXPECT_MSG_EQ(
                h.pdcpSpy.ulForRemovedUeCount,
                0U,
                "[1A] No in-flight UL DeliverToCuPdcp may deliver PDCP SDUs after UE release "
                "(would UAF freed NrUeManager::DoReceivePdcpSdu)");
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.bsrTimesByRnti[rntiB].empty(),
                                  false,
                                  "[1A] Sibling UE B must still receive DL delivery after UE A "
                                  "release");
            if (!h.macSpy.bsrTimesByRnti[rntiB].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    h.macSpy.bsrTimesByRnti[rntiB].front(),
                    MilliSeconds(85),
                    "[1A] Sibling UE B DL PDU must still incur 20 ms F1-U delay (65 + 20 ms)");
            }
        }

        // --- Sub-case 1B: Strong Ptr<NrPdcp>/Ptr<NrRlc> released immediately on UE release ---
        {
            F1SplitManagerUnitHarness h;
            h.Init(MilliSeconds(10));

            uint16_t rnti = 0;
            uint32_t proxiesBeforeRelease = 0;
            uint32_t pdcpRefBefore = 0;
            uint32_t rlcRefBefore = 0;
            uint32_t proxiesAfterRelease = 0;
            uint32_t pdcpRefAfter = 0;
            uint32_t rlcRefAfter = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rnti = h.AttachUeWithDrbs(2001, 1, true);
            });

            Simulator::Schedule(MilliSeconds(15), [&]() {
                proxiesBeforeRelease = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                Ptr<NrDataRadioBearerInfo> drb3 = h.gnbRrc->GetUeManager(rnti)->GetDrbMap().at(3);
                Ptr<NrPdcp> obsPdcp = drb3->m_pdcp;
                Ptr<NrRlc> obsRlc = drb3->m_rlc;
                drb3 = nullptr;

                pdcpRefBefore = obsPdcp->GetReferenceCount();
                rlcRefBefore = obsRlc->GetReferenceCount();

                h.ReleaseUeSync(rnti);

                proxiesAfterRelease = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                pdcpRefAfter = obsPdcp->GetReferenceCount();
                rlcRefAfter = obsRlc->GetReferenceCount();

                obsPdcp->SetNrPdcpSapUser(nullptr);
                obsRlc->SetNrMacSapProvider(nullptr);
            });

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(proxiesBeforeRelease,
                                  1U,
                                  "[1B] Precondition: attached UE must have 1 F1-U proxy");
            NS_TEST_EXPECT_MSG_EQ(pdcpRefBefore,
                                  3U,
                                  "[1B] Precondition: NrPdcp refcount (test + drbInfo + F1U)");
            NS_TEST_EXPECT_MSG_EQ(rlcRefBefore,
                                  3U,
                                  "[1B] Precondition: NrRlc refcount (test + drbInfo + F1U)");
            NS_TEST_EXPECT_MSG_EQ(proxiesAfterRelease,
                                  0U,
                                  "[1B] UE release must clear F1-U proxy entry from manager");
            NS_TEST_EXPECT_MSG_EQ(
                pdcpRefAfter,
                1U,
                "[1B] Disposed F1-U proxy must release strong Ptr<NrPdcp> on UE release");
            NS_TEST_EXPECT_MSG_EQ(
                rlcRefAfter,
                1U,
                "[1B] Disposed F1-U proxy must release strong Ptr<NrRlc> on UE release");
        }

        // --- Sub-case 1C: RNTI wrap-around reuse + max 16-bit RNTI (65535) ---
        {
            F1SplitManagerUnitHarness h;
            h.Init(MilliSeconds(15));

            uint16_t rnti1 = 0;
            uint32_t proxiesUe1 = 0;
            Ptr<NrNtnF1UProxy> firstProxy;
            uint32_t proxiesAfterUe1Release = 0;
            uint16_t rntiMax = 0;
            uint32_t proxiesAt65535 = 0;
            uint32_t proxiesAfter65535Release = 0;
            uint16_t rntiReused = 0;
            std::vector<Ptr<NrNtnF1UProxy>> reusedProxies;

            // UE 1 acquires RNTI 1, DRB 3 -> key (1 << 8) | 3.
            Simulator::Schedule(MilliSeconds(5), [&]() {
                rnti1 = h.AttachUeWithDrbs(3001, 1, true);
            });

            // Release UE 1, advance 16-bit RNTI allocator to 65534, then attach max RNTI 65535.
            Simulator::Schedule(MilliSeconds(15), [&]() {
                auto initialProxies = h.f1Mgr->GetF1UProxies();
                proxiesUe1 = static_cast<uint32_t>(initialProxies.size());
                if (!initialProxies.empty())
                {
                    firstProxy = initialProxies[0];
                }
                initialProxies.clear();

                h.ReleaseUeSync(rnti1);
                proxiesAfterUe1Release = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());

                h.AdvanceRntiAllocator(65533);
                rntiMax = h.AttachUeWithDrbs(3002, 1, true);
            });

            // Send DL traffic on max RNTI 65535 to prove it traverses F1-U with 15 ms delay.
            Simulator::Schedule(MilliSeconds(22), [&]() {
                proxiesAt65535 = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                Ptr<NrDataRadioBearerInfo> drb3 =
                    h.gnbRrc->GetUeManager(rntiMax)->GetDrbMap().at(3);
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(190, 0x32),
                                                               rntiMax,
                                                               drb3->m_logicalChannelIdentity};
                drb3->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            });

            // Release max RNTI 65535, then wrap around to RNTI 1 with DRB 3.
            Simulator::Schedule(MilliSeconds(42), [&]() {
                h.ReleaseUeSync(rntiMax);
                proxiesAfter65535Release = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());

                rntiReused = h.AttachUeWithDrbs(3003, 1, true);
            });

            // Verify both DL and UL traffic on reused (RNTI 1, DRB 3) traverse F1-U with 15 ms
            // delay instead of bypassing F1-U at 0 ms.
            Simulator::Schedule(MilliSeconds(52), [&]() {
                reusedProxies = h.f1Mgr->GetF1UProxies();
                h.macSpy.bsrTimesByRnti[rntiReused].clear();
                h.pdcpSpy.ulTimesByRnti[rntiReused].clear();

                Ptr<NrDataRadioBearerInfo> drb3 =
                    h.gnbRrc->GetUeManager(rntiReused)->GetDrbMap().at(3);
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(200, 0x33),
                                                               rntiReused,
                                                               drb3->m_logicalChannelIdentity};
                drb3->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);

                NrMacSapUser::ReceivePduParameters rx{};
                rx.p = CreateUlRlcAmPduWithPdcp(0, 0, 120);
                rx.rnti = rntiReused;
                rx.lcid = drb3->m_logicalChannelIdentity;
                drb3->m_rlc->GetNrMacSapUser()->ReceivePdu(rx);
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rnti1, 1U, "[1C] First allocated RNTI must be 1");
            NS_TEST_EXPECT_MSG_EQ(proxiesUe1,
                                  1U,
                                  "[1C] Precondition: RNTI 1 DRB 3 must have F1-U proxy");
            NS_TEST_EXPECT_MSG_EQ(proxiesAfterUe1Release,
                                  0U,
                                  "[1C] Releasing RNTI 1 must remove stale (1, 3) proxy entry");
            NS_TEST_ASSERT_MSG_EQ(rntiMax, 65535U, "[1C] Allocator must reach max RNTI 65535");
            NS_TEST_EXPECT_MSG_EQ(
                proxiesAt65535,
                1U,
                "[1C] AttachNewBearers must attach F1-U proxy for max 16-bit RNTI 65535");
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.bsrTimesByRnti[rntiMax].empty(),
                                  false,
                                  "[1C] RNTI 65535 DL packet must reach DU RLC");
            if (!h.macSpy.bsrTimesByRnti[rntiMax].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    h.macSpy.bsrTimesByRnti[rntiMax].front(),
                    MilliSeconds(37),
                    "[1C] RNTI 65535 DL packet must incur 15 ms F1-U delay (22 + 15 ms)");
            }
            NS_TEST_EXPECT_MSG_EQ(proxiesAfter65535Release,
                                  0U,
                                  "[1C] Releasing RNTI 65535 must remove its F1-U proxy");
            NS_TEST_ASSERT_MSG_EQ(rntiReused,
                                  1U,
                                  "[1C] Wrapped allocator must reuse RNTI 1 after release");
            NS_TEST_EXPECT_MSG_EQ(reusedProxies.size(),
                                  1U,
                                  "[1C] Reused (RNTI 1, DRB 3) must have an active F1-U proxy");
            if (reusedProxies.size() == 1U)
            {
                NS_TEST_EXPECT_MSG_NE(
                    PeekPointer(reusedProxies[0]),
                    PeekPointer(firstProxy),
                    "[1C] Reused (RNTI 1, DRB 3) must attach a fresh F1-U proxy rather than "
                    "hitting the stale released proxy");
            }
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.bsrTimesByRnti[rntiReused].empty(),
                                  false,
                                  "[1C] Reused UE DL packet must reach DU RLC");
            if (!h.macSpy.bsrTimesByRnti[rntiReused].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    h.macSpy.bsrTimesByRnti[rntiReused].front(),
                    MilliSeconds(67),
                    "[1C] Reused (RNTI 1, DRB 3) DL must incur 15 ms F1-U delay (not 0 ms bypass)");
            }
            NS_TEST_EXPECT_MSG_EQ(h.pdcpSpy.ulTimesByRnti[rntiReused].empty(),
                                  false,
                                  "[1C] Reused UE UL packet must reach CU PDCP");
            if (!h.pdcpSpy.ulTimesByRnti[rntiReused].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    h.pdcpSpy.ulTimesByRnti[rntiReused].front(),
                    MilliSeconds(67),
                    "[1C] Reused (RNTI 1, DRB 3) UL must incur 15 ms F1-U delay (not 0 ms bypass)");
            }
            if (reusedProxies.size() == 1U)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    reusedProxies[0]->GetStats().dlPackets,
                    1U,
                    "[1C] Fresh F1-U proxy on reused RNTI 1 must count DL packet");
                NS_TEST_EXPECT_MSG_EQ(
                    reusedProxies[0]->GetStats().ulPackets,
                    1U,
                    "[1C] Fresh F1-U proxy on reused RNTI 1 must count UL packet");
            }
            reusedProxies.clear();
            firstProxy = nullptr;
        }
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.401 Sec. 8.2 / TS 38.473 HO/CHO-in F1-U attachment via HandoverEndOk,
 *        RNTI > 256 support in AttachNewBearers(), and live 2-satellite REGENERATIVE_DU handover.
 */
class NrNtnF1SplitManagerHandoverInAndHighRntiTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1SplitManagerHandoverInAndHighRntiTestCase()
        : TestCase("NrNtnF1SplitManager attaches F1-U proxies on HandoverEndOk for HO-in UEs, "
                   "handles RNTI > 256, and migrates proxies in live REGENERATIVE_DU handover")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case 2A: Deterministic X2 HO-in triggers F1-U attachment via HandoverEndOk ---
        {
            F1SplitManagerUnitHarness h;
            h.Init(MilliSeconds(12));

            uint16_t hoRnti = 0;
            Simulator::Schedule(MilliSeconds(5), [&]() {
                // Handover-in with 2 DRBs (DRB 3 / QFI 1 and DRB 5 / QFI 3).
                // Neither ConnectionEstablished nor ConnectionReconfiguration fires on target gNB.
                hoRnti = h.HandoverInUeWithDrbs(4001, 2, true);
            });

            Simulator::Schedule(MilliSeconds(20), [&]() {
                auto drbMap = h.gnbRrc->GetUeManager(hoRnti)->GetDrbMap();
                for (const auto& [drbId, drbInfo] : drbMap)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(150, 0x41),
                                                                   hoRnti,
                                                                   drbInfo->m_logicalChannelIdentity};
                    drbInfo->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);

                    NrMacSapUser::ReceivePduParameters rx{};
                    rx.p = CreateUlRlcAmPduWithPdcp(0, 0, 100);
                    rx.rnti = hoRnti;
                    rx.lcid = drbInfo->m_logicalChannelIdentity;
                    drbInfo->m_rlc->GetNrMacSapUser()->ReceivePdu(rx);
                }
            });

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();

            auto proxies = h.f1Mgr->GetF1UProxies();
            NS_TEST_EXPECT_MSG_EQ(
                proxies.size(),
                2U,
                "[2A] Target gNB HandoverEndOk must attach F1-U proxies to all HO-in DRBs");
            uint64_t totalDl = 0;
            uint64_t totalUl = 0;
            for (const auto& p : proxies)
            {
                totalDl += p->GetStats().dlPackets;
                totalUl += p->GetStats().ulPackets;
            }
            NS_TEST_EXPECT_MSG_EQ(totalDl,
                                  2U,
                                  "[2A] Both HO-in DRB DL packets must traverse F1-U proxies");
            NS_TEST_EXPECT_MSG_EQ(totalUl,
                                  2U,
                                  "[2A] Both HO-in DRB UL packets must traverse F1-U proxies");
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.bsrTimesByRnti[hoRnti].empty(),
                                  false,
                                  "[2A] HO-in DL traffic must reach DU RLC");
            if (!h.macSpy.bsrTimesByRnti[hoRnti].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    h.macSpy.bsrTimesByRnti[hoRnti].front(),
                    MilliSeconds(32),
                    "[2A] HO-in DL packet must incur 12 ms F1-U delay (20 + 12 ms)");
            }
            NS_TEST_EXPECT_MSG_EQ(h.pdcpSpy.ulTimesByRnti[hoRnti].empty(),
                                  false,
                                  "[2A] HO-in UL traffic must reach CU PDCP");
            if (!h.pdcpSpy.ulTimesByRnti[hoRnti].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    h.pdcpSpy.ulTimesByRnti[hoRnti].front(),
                    MilliSeconds(32),
                    "[2A] HO-in UL packet must incur 12 ms F1-U delay (20 + 12 ms)");
            }
        }

        // --- Sub-case 2B: RNTI > 256 (RNTI 257 initial attach + RNTI 258 HO-in + release) ---
        {
            F1SplitManagerUnitHarness h;
            h.Init(MilliSeconds(12));

            h.AdvanceRntiAllocator(256);

            uint16_t rnti257 = 0;
            uint16_t rnti258 = 0;
            uint32_t proxiesWithBoth = 0;
            uint32_t proxiesAfterFirstRelease = 0;
            uint32_t proxiesAfterBothReleased = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rnti257 = h.AttachUeWithDrbs(5001, 1, true);
                rnti258 = h.HandoverInUeWithDrbs(5002, 1, true);
            });

            Simulator::Schedule(MilliSeconds(20), [&]() {
                proxiesWithBoth = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                for (uint16_t r : {rnti257, rnti258})
                {
                    Ptr<NrDataRadioBearerInfo> drb3 =
                        h.gnbRrc->GetUeManager(r)->GetDrbMap().at(3);
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(160, 0x51),
                                                                   r,
                                                                   drb3->m_logicalChannelIdentity};
                    drb3->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(50), [&]() {
                h.ReleaseUeSync(rnti257);
                proxiesAfterFirstRelease = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                h.ReleaseUeSync(rnti258);
                proxiesAfterBothReleased = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
            });

            Simulator::Stop(MilliSeconds(80));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rnti257, 257U, "[2B] Initial-attach UE must receive RNTI 257");
            NS_TEST_ASSERT_MSG_EQ(rnti258, 258U, "[2B] Handover-in UE must receive RNTI 258");
            NS_TEST_EXPECT_MSG_EQ(
                proxiesWithBoth,
                2U,
                "[2B] AttachNewBearers must discover RNTIs > 256 (both RNTI 257 and RNTI 258)");
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.bsrTimesByRnti[rnti257].empty(),
                                  false,
                                  "[2B] RNTI 257 DL traffic must reach DU RLC");
            if (!h.macSpy.bsrTimesByRnti[rnti257].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    h.macSpy.bsrTimesByRnti[rnti257].front(),
                    MilliSeconds(32),
                    "[2B] RNTI 257 DL packet must incur 12 ms F1-U delay (not 0 ms bypass)");
            }
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.bsrTimesByRnti[rnti258].empty(),
                                  false,
                                  "[2B] RNTI 258 HO-in DL traffic must reach DU RLC");
            if (!h.macSpy.bsrTimesByRnti[rnti258].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    h.macSpy.bsrTimesByRnti[rnti258].front(),
                    MilliSeconds(32),
                    "[2B] RNTI 258 HO-in DL packet must incur 12 ms F1-U delay (not 0 ms bypass)");
            }
            NS_TEST_EXPECT_MSG_EQ(proxiesAfterFirstRelease,
                                  1U,
                                  "[2B] Releasing RNTI 257 must remove only RNTI 257's proxy");
            NS_TEST_EXPECT_MSG_EQ(proxiesAfterBothReleased,
                                  0U,
                                  "[2B] Releasing RNTI 258 must remove RNTI 258's proxy");
            NS_TEST_EXPECT_MSG_EQ(h.macSpy.bsrForRemovedUeCount,
                                  0U,
                                  "[2B] Released RNTIs > 256 must not emit stale BSRs");
        }

        // --- Sub-case 2C: Live 2-satellite REGENERATIVE_DU handover (source cleanup + target
        // HandoverEndOk F1-U attachment + live post-HO DL interception) ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            struct LiveHoSimGuard
            {
                ~LiveHoSimGuard()
                {
                    Simulator::Destroy();
                }
            } simGuard;

            NodeContainer satNodes;
            satNodes.Create(2);
            Ptr<GeocentricEcefMobilityModel> sat0Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
            satNodes.Get(0)->AggregateObject(sat0Mob);
            Ptr<GeocentricEcefMobilityModel> sat1Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            sat1Mob->SetGeographicPosition(Vector(0.0, 0.05, 600000.0));
            satNodes.Get(1)->AggregateObject(sat1Mob);

            NodeContainer ueNodes;
            ueNodes.Create(1);
            Ptr<GeocentricEcefMobilityModel> ue0Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            ueNodes.Get(0)->AggregateObject(ue0Mob);

            NodeContainer gwNodes;
            gwNodes.Create(1);
            Ptr<GeocentricEcefMobilityModel> gw0Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            gwNodes.Get(0)->AggregateObject(gw0Mob);

            Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
            ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::BACKHAUL_KABAND_GW);
            ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_DU);
            ntnHelper->SetUseIdealRrc(true);

            NrNtnScenarioResult res = ntnHelper->InstallScenario(satNodes, ueNodes, gwNodes, true);
            res.nrHelper->AddX2Interface(satNodes);

            NS_TEST_ASSERT_MSG_EQ(
                res.f1SplitManagers.size(),
                2U,
                "[2C] 2-satellite REGENERATIVE_DU must install 2 NrNtnF1SplitManagers");

            Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
            Ptr<NrUeNetDevice> ue0 = DynamicCast<NrUeNetDevice>(res.ueDevs.Get(0));

            uint32_t hoEndOkCount = 0;
            uint16_t hoTargetCellId = 0;
            uint32_t tgtProxiesAtHandoverEndOk = 0;
            bool gnb1HoEndOkFired = false;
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
                    +[](bool* fired,
                        uint32_t* cntOut,
                        Ptr<NrNtnF1SplitManager> tgtMgr,
                        uint64_t,
                        uint16_t,
                        uint16_t) {
                        *fired = true;
                        Simulator::ScheduleNow([cntOut, tgtMgr]() {
                            *cntOut = static_cast<uint32_t>(tgtMgr->GetF1UProxies().size());
                        });
                    },
                    &gnb1HoEndOkFired,
                    &tgtProxiesAtHandoverEndOk,
                    res.f1SplitManagers[1]));

            uint32_t srcProxiesPreHo = 0;
            uint32_t tgtProxiesPreHo = 0;
            Simulator::Schedule(MilliSeconds(300), [&]() {
                srcProxiesPreHo =
                    static_cast<uint32_t>(res.f1SplitManagers[0]->GetF1UProxies().size());
                tgtProxiesPreHo =
                    static_cast<uint32_t>(res.f1SplitManagers[1]->GetF1UProxies().size());
            });

            res.nrHelper->HandoverRequest(MilliSeconds(350), ue0, gnb0, gnb1);

            // Start DL traffic after HO so post-HO data verifies target Sat 1 F1-U proxy
            // interception without triggering pre-HO source BSR abort in TDD Red.
            const uint16_t port = 9480;
            PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), port));
            auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
            sinkApps.Start(Seconds(0.05));
            sinkApps.Stop(Seconds(0.95));

            UdpClientHelper client(res.ueIpIfaces.GetAddress(0), port);
            client.SetAttribute("MaxPackets", UintegerValue(30));
            client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            client.SetAttribute("PacketSize", UintegerValue(400));
            auto clientApps = client.Install(res.remoteHost);
            clientApps.Start(Seconds(0.55));
            clientApps.Stop(Seconds(0.90));

            Simulator::Stop(Seconds(0.95));
            Simulator::Run();

            const uint64_t rxBytes = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
            auto srcProxiesPostHo = res.f1SplitManagers[0]->GetF1UProxies();
            auto tgtProxiesPostHo = res.f1SplitManagers[1]->GetF1UProxies();
            uint64_t tgtDlPackets = 0;
            for (const auto& p : tgtProxiesPostHo)
            {
                tgtDlPackets += p->GetStats().dlPackets;
            }

            NS_TEST_EXPECT_MSG_EQ(hoEndOkCount,
                                  1U,
                                  "[2C] UE must complete live handover to target Sat 1");
            NS_TEST_EXPECT_MSG_EQ(hoTargetCellId,
                                  gnb1->GetCellId(),
                                  "[2C] Handover target cell ID must match Sat 1");
            NS_TEST_EXPECT_MSG_GT(srcProxiesPreHo,
                                  0U,
                                  "[2C] Precondition: source Sat 0 must have F1-U proxy pre-HO");
            NS_TEST_EXPECT_MSG_EQ(tgtProxiesPreHo,
                                  0U,
                                  "[2C] Precondition: target Sat 1 must have 0 F1-U proxies pre-HO");
            NS_TEST_EXPECT_MSG_EQ(
                srcProxiesPostHo.size(),
                0U,
                "[2C] Source Sat 0 must detach and dispose F1-U proxy after HO UE context release");
            NS_TEST_EXPECT_MSG_EQ(
                gnb1HoEndOkFired,
                true,
                "[2C] Target Sat 1 gNB RRC must fire HandoverEndOk");
            NS_TEST_EXPECT_MSG_GT(
                tgtProxiesAtHandoverEndOk,
                0U,
                "[2C] Target Sat 1 must attach F1-U proxy immediately upon HandoverEndOk");
            NS_TEST_EXPECT_MSG_GT(
                tgtProxiesPostHo.size(),
                0U,
                "[2C] Target Sat 1 must retain F1-U proxy for HO-in UE");
            NS_TEST_EXPECT_MSG_GT(rxBytes,
                                  2000U,
                                  "[2C] Post-HO DL UDP traffic must reach UE via target Sat 1");
            NS_TEST_EXPECT_MSG_GT(
                tgtDlPackets,
                0U,
                "[2C] Target Sat 1 F1-U proxy must intercept live post-HO DL PDCP PDUs");
        }
    }
};

/**
 * @ingroup tests
 * @brief Verify NrNtnF1SplitManager::DoDispose() and destructor cleanup: disposing m_f1cProxy and
 *        m_f1uProxies (cancelling pending F1-C/F1-U/DDDS events and dropping bearer references),
 *        cancelling pending 5 ms AttachNewBearers events, and disconnecting raw-this RRC trace
 *        callbacks.
 */
class NrNtnF1SplitManagerDisposeAndDestructorTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1SplitManagerDisposeAndDestructorTestCase()
        : TestCase("NrNtnF1SplitManager DoDispose and destructor disconnect RRC traces, cancel "
                   "pending 5 ms AttachNewBearers events, and dispose F1-C and F1-U proxies")
    {
    }

  private:
    void DoRun() override
    {
        // --- Sub-case 3A: DoDispose() disposes m_f1cProxy and m_f1uProxies even with retained
        // external Ptr handles ---
        {
            F1SplitManagerUnitHarness h;
            h.Init(MilliSeconds(20));

            uint16_t rnti = 0;
            uint32_t pdcpRefAfterDispose = 0;
            uint32_t rlcRefAfterDispose = 0;
            bool f1cNullAfterDispose = false;
            bool f1uEmptyAfterDispose = false;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rnti = h.AttachUeWithDrbs(6001, 1, true);
            });

            // At t=20 ms: hold external Ptr to F1-C and F1-U proxies and enqueue pending DL/UL
            // F1-C and F1-U deliveries scheduled for t=40 ms.
            Simulator::Schedule(MilliSeconds(20), [&]() {
                h.heldF1c = h.f1Mgr->GetF1CProxy();
                auto proxies = h.f1Mgr->GetF1UProxies();
                NS_TEST_ASSERT_MSG_EQ(proxies.size(),
                                      1U,
                                      "[3A] Precondition: UE must have 1 F1-U proxy");
                h.heldF1u = proxies[0];

                h.heldF1c->SendSystemInformation(1, NrRrcSap::SystemInformation{});

                Ptr<NrDataRadioBearerInfo> drb3 = h.gnbRrc->GetUeManager(rnti)->GetDrbMap().at(3);
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(180, 0x61),
                                                               rnti,
                                                               drb3->m_logicalChannelIdentity};
                drb3->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);

                NrMacSapUser::ReceivePduParameters rx{};
                rx.p = CreateUlRlcAmPduWithPdcp(0, 0, 100);
                rx.rnti = rnti;
                rx.lcid = drb3->m_logicalChannelIdentity;
                drb3->m_rlc->GetNrMacSapUser()->ReceivePdu(rx);
            });

            // At t=30 ms: dispose NrNtnF1SplitManager while external Ptr handles remain alive
            // and t=40 ms F1-C/F1-U deliveries are still in flight.
            Simulator::Schedule(MilliSeconds(30), [&]() {
                h.f1Mgr->Dispose();
                h.rrcUserSpy.markDisposed = true;
                h.macSpy.markDisposed = true;
                h.pdcpSpy.markDisposed = true;

                f1cNullAfterDispose = (h.f1Mgr->GetF1CProxy() == nullptr);
                f1uEmptyAfterDispose = h.f1Mgr->GetF1UProxies().empty();
            });

            // Sample bearer refcounts at t=55 ms after cancelled t=40 ms events have been popped.
            Simulator::Schedule(MilliSeconds(55), [&]() {
                Ptr<NrDataRadioBearerInfo> drb3 = h.gnbRrc->GetUeManager(rnti)->GetDrbMap().at(3);
                pdcpRefAfterDispose = drb3->m_pdcp->GetReferenceCount();
                rlcRefAfterDispose = drb3->m_rlc->GetReferenceCount();
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(f1cNullAfterDispose,
                                  true,
                                  "[3A] DoDispose() must clear m_f1cProxy");
            NS_TEST_EXPECT_MSG_EQ(f1uEmptyAfterDispose,
                                  true,
                                  "[3A] DoDispose() must clear m_f1uProxies");
            NS_TEST_EXPECT_MSG_EQ(
                h.rrcUserSpy.callbacksAfterDispose,
                0U,
                "[3A] DoDispose() must dispose m_f1cProxy and cancel its pending F1-C events");
            NS_TEST_EXPECT_MSG_EQ(
                h.macSpy.bsrAfterDispose,
                0U,
                "[3A] DoDispose() must dispose m_f1uProxies and cancel pending DL deliveries");
            NS_TEST_EXPECT_MSG_EQ(
                h.pdcpSpy.ulAfterDispose,
                0U,
                "[3A] DoDispose() must dispose m_f1uProxies and cancel pending UL deliveries");
            NS_TEST_EXPECT_MSG_EQ(
                pdcpRefAfterDispose,
                1U,
                "[3A] Disposed m_f1uProxies must release strong Ptr<NrPdcp> even if externally held");
            NS_TEST_EXPECT_MSG_EQ(
                rlcRefAfterDispose,
                1U,
                "[3A] Disposed m_f1uProxies must release strong Ptr<NrRlc> even if externally held");
        }

        // --- Sub-case 3B: DoDispose() cancels pending 5 ms AttachNewBearers events and
        // disconnects raw-this RRC trace callbacks ---
        {
            F1SplitManagerUnitHarness h;
            h.Init(MilliSeconds(10), true);

            uint16_t rnti1 = 0;
            uint32_t pendingAttachEventsExecuted = 0;
            uint32_t postDisposeTraceEventsExecuted = 0;

            // At t=10 ms: trigger ConnectionEstablished (schedules 5 ms AttachNewBearers at 15 ms).
            Simulator::Schedule(MilliSeconds(10), [&]() {
                rnti1 = h.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 7001;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti1, req);
                NrRrcSap::RrcConnectionSetupCompleted setupComp{};
                setupComp.rrcTransactionIdentifier = 0;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti1,
                                                                                    setupComp);
            });

            // At t=11 ms: establish DRB and complete ConnectionReconfiguration (schedules a second
            // overlapping 5 ms AttachNewBearers at 16 ms).
            Simulator::Schedule(MilliSeconds(11), [&]() {
                NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ctxReq{};
                ctxReq.rnti = rnti1;
                h.gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ctxReq);

                NrEpcGnbS1SapUser::DataRadioBearerSetupRequestParameters drbReq{};
                drbReq.rnti = rnti1;
                drbReq.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                drbReq.qfi = 1;
                drbReq.gtpTeid = h.nextTeid++;
                drbReq.transportLayerAddress = Ipv4Address("10.0.0.1");
                h.gnbRrc->GetS1SapUser()->DataRadioBearerSetupRequest(drbReq);

                NrRrcSap::RrcConnectionReconfigurationCompleted reconfComp{};
                reconfComp.rrcTransactionIdentifier = 0;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(
                    rnti1,
                    reconfComp);
            });

            // At t=12 ms: dispose f1Mgr while both 5 ms AttachNewBearers events (15 ms, 16 ms) are
            // pending. Keep f1Mgr alive via Ptr so Red fails cleanly instead of UAF.
            Simulator::Schedule(MilliSeconds(12), [&]() {
                h.heldF1c = h.f1Mgr->GetF1CProxy();
                h.f1Mgr->Dispose();
                // Isolate 5 ms AttachNewBearers events from any un-disposed F1-C events on Red.
                if (h.heldF1c)
                {
                    h.heldF1c->Dispose();
                }
                F1MgrInspectingMapScheduler::ArmWindow(MilliSeconds(12), MilliSeconds(20));
            });

            // At t=20 ms: snapshot uncancelled 5 ms AttachNewBearers events in (12 ms, 20 ms).
            Simulator::Schedule(MilliSeconds(20), [&]() {
                pendingAttachEventsExecuted =
                    F1MgrInspectingMapScheduler::GetNonCancelledInWindow();
                F1MgrInspectingMapScheduler::Reset();
            });

            // At t=25 ms: fire ConnectionEstablished, ConnectionReconfiguration, and HandoverEndOk
            // on gnbRrc AFTER f1Mgr->Dispose(); release rnti2 at t=26 ms (NotifyConnectionRelease)
            // and arm the observation window (26 ms, 35 ms) to catch any spurious 30 ms attach
            // event scheduled by a still-connected trace callback.
            uint16_t rnti2 = 0;
            Simulator::Schedule(MilliSeconds(25), [&]() {
                rnti2 = h.AttachUeWithDrbs(7002, 1, true);
                h.HandoverInUeWithDrbs(7003, 1, true);
            });

            Simulator::Schedule(MilliSeconds(26), [&]() {
                h.ReleaseUeSync(rnti2);
                F1MgrInspectingMapScheduler::ArmWindow(MilliSeconds(26), MilliSeconds(35));
            });

            Simulator::Schedule(MilliSeconds(35), [&]() {
                postDisposeTraceEventsExecuted =
                    F1MgrInspectingMapScheduler::GetNonCancelledInWindow();
                F1MgrInspectingMapScheduler::Reset();
            });

            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                pendingAttachEventsExecuted,
                0U,
                "[3B] DoDispose() must cancel all pending 5 ms AttachNewBearers events "
                "(both ConnectionEstablished and ConnectionReconfiguration timers)");
            NS_TEST_EXPECT_MSG_EQ(
                postDisposeTraceEventsExecuted,
                0U,
                "[3B] DoDispose() must disconnect raw-this RRC trace callbacks so later RRC "
                "traces do not invoke OnConnectionEstablished or schedule 5 ms attach events");
            NS_TEST_EXPECT_MSG_EQ(
                h.f1Mgr->GetF1UProxies().empty(),
                true,
                "[3B] Disposed manager must not attach F1-U proxies on later RRC traces");
        }

        // --- Sub-case 3C: Destructor (~NrNtnF1SplitManager via last Ptr drop without Dispose())
        // disposes m_f1cProxy and m_f1uProxies cleanly ---
        {
            F1SplitManagerUnitHarness h;
            h.Init(MilliSeconds(20));

            uint16_t rnti = 0;
            uint32_t pdcpRefAfterDestroy = 0;
            uint32_t rlcRefAfterDestroy = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rnti = h.AttachUeWithDrbs(8001, 1, true);
            });

            // Wait until t=20 ms (after initial 5 ms attach event has already run so Red has no
            // dangling 5 ms event UAF), then enqueue delayed F1-C and F1-U deliveries for t=40 ms.
            Simulator::Schedule(MilliSeconds(20), [&]() {
                h.heldF1c = h.f1Mgr->GetF1CProxy();
                auto proxies = h.f1Mgr->GetF1UProxies();
                NS_TEST_ASSERT_MSG_EQ(proxies.size(),
                                      1U,
                                      "[3C] Precondition: UE must have 1 F1-U proxy");
                h.heldF1u = proxies[0];

                h.heldF1c->SendSystemInformation(1, NrRrcSap::SystemInformation{});

                Ptr<NrDataRadioBearerInfo> drb3 = h.gnbRrc->GetUeManager(rnti)->GetDrbMap().at(3);
                NrPdcpSapProvider::TransmitPdcpSduParameters p{CreateMarkedSdu(180, 0x71),
                                                               rnti,
                                                               drb3->m_logicalChannelIdentity};
                drb3->m_pdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);

                NrMacSapUser::ReceivePduParameters rx{};
                rx.p = CreateUlRlcAmPduWithPdcp(0, 0, 100);
                rx.rnti = rnti;
                rx.lcid = drb3->m_logicalChannelIdentity;
                drb3->m_rlc->GetNrMacSapUser()->ReceivePdu(rx);
            });

            // At t=30 ms: drop last Ptr<NrNtnF1SplitManager> without calling Dispose() explicitly.
            Simulator::Schedule(MilliSeconds(30), [&]() {
                h.f1Mgr = nullptr;
                h.rrcUserSpy.markDisposed = true;
                h.macSpy.markDisposed = true;
                h.pdcpSpy.markDisposed = true;
            });

            // Sample bearer refcounts at t=55 ms after cancelled t=40 ms events have been popped.
            Simulator::Schedule(MilliSeconds(55), [&]() {
                Ptr<NrDataRadioBearerInfo> drb3 = h.gnbRrc->GetUeManager(rnti)->GetDrbMap().at(3);
                pdcpRefAfterDestroy = drb3->m_pdcp->GetReferenceCount();
                rlcRefAfterDestroy = drb3->m_rlc->GetReferenceCount();
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                h.rrcUserSpy.callbacksAfterDispose,
                0U,
                "[3C] Destructor must dispose m_f1cProxy and cancel its pending F1-C events");
            NS_TEST_EXPECT_MSG_EQ(
                h.macSpy.bsrAfterDispose,
                0U,
                "[3C] Destructor must dispose m_f1uProxies and cancel pending DL deliveries");
            NS_TEST_EXPECT_MSG_EQ(
                h.pdcpSpy.ulAfterDispose,
                0U,
                "[3C] Destructor must dispose m_f1uProxies and cancel pending UL deliveries");
            NS_TEST_EXPECT_MSG_EQ(
                pdcpRefAfterDestroy,
                1U,
                "[3C] Destructor must release strong Ptr<NrPdcp> held by m_f1uProxies");
            NS_TEST_EXPECT_MSG_EQ(
                rlcRefAfterDestroy,
                1U,
                "[3C] Destructor must release strong Ptr<NrRlc> held by m_f1uProxies");
        }
    }
};

/**
 * @ingroup tests
 * @brief InspectingMockDuRlc extension retaining copies of every received PDCP PDU so tests can
 *        trigger out-of-order lower-layer AM delivery confirmations for arbitrary PDCP SNs.
 */
class AmAckCapableMockDuRlc : public InspectingMockDuRlc
{
  public:
    /**
     * Constructor.
     *
     * @param snFieldLength Expected PDCP SN length in bits (12 or 18).
     */
    explicit AmAckCapableMockDuRlc(uint8_t snFieldLength = 18)
        : InspectingMockDuRlc(snFieldLength)
    {
    }

    void DoDispose() override
    {
        capturedPdus.clear();
        InspectingMockDuRlc::DoDispose();
    }

    void DoTransmitPdcpPdu(Ptr<Packet> p) override
    {
        if (p)
        {
            capturedPdus.push_back(p->Copy());
        }
        InspectingMockDuRlc::DoTransmitPdcpPdu(p);
    }

    std::vector<Ptr<Packet>> capturedPdus; ///< Copies of every received PDCP PDU in arrival order
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.323 Sec. 5.1.2 and TS 38.401 Sec. 8.2.1.1 AM DRB retransmission and
 *        F1-U Intra-CU Inter-DU handover recovery:
 *        - Part 1 (1A-1C): NrPdcp::ReestablishAmDrb() must skip already-confirmed SDUs pinned
 *          behind an unconfirmed SDU, preserve their confirmed status across repeated
 *          re-establishments, avoid duplicate delivery when EnableReordering=false, prevent target
 *          RLC TX buffer overflow from dropping genuinely unconfirmed SDUs, and scale cleanly in
 *          18-bit NTN mode and across SN wrap-around.
 *        - Part 2 (2A-2D): NrNtnF1UProxy::SwitchDuBearer() must recover unacknowledged AM DRB
 *          SDUs from m_amUnconfirmedTxSdus even under default DiscardTimer=0 once already
 *          delivered to the source DU, skip out-of-order confirmed AM SDUs, deduplicate across
 *          in-flight salvage / DDDS pacing queue / DiscardTimer buffer, support chained DU
 *          switches, and respect DiscardTimer expiry, SN wrap-around, and half-modulus bounds.
 */
class NrPdcpAmReestablishAndF1UAmRecoveryTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrPdcpAmReestablishAndF1UAmRecoveryTestCase()
        : TestCase("NrPdcp::ReestablishAmDrb skips confirmed AM SDUs and "
                   "NrNtnF1UProxy::SwitchDuBearer recovers m_amUnconfirmedTxSdus")
    {
    }

  private:
    /**
     * Part 1 (Sub-cases 1A-1C): NrPdcp::ReestablishAmDrb() skips confirmed SDUs pinned behind
     * unconfirmed entries.
     */
    void RunReestablishAmDrbSkipsConfirmedSdus()
    {
        // --- Sub-case 1A: Direct NrPdcp::ReestablishAmDrb() (12-bit & 18-bit), repeated calls,
        // EnableReordering=false duplicate check, and confirmed-flag preservation ---
        for (uint8_t snBits : {uint8_t{12}, uint8_t{18}})
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            const std::string tag =
                std::string("[1A-") + std::to_string(snBits) + "b] ";

            MockCuPdcpSapUser txUser;
            RecordingTaggedPdcpSapUser rxUser;
            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();
            Ptr<AmAckCapableMockDuRlc> srcRlc = CreateObject<AmAckCapableMockDuRlc>(snBits);
            Ptr<InspectingMockDuRlc> tgtRlc1 = CreateObject<InspectingMockDuRlc>(snBits);
            Ptr<InspectingMockDuRlc> tgtRlc2 = CreateObject<InspectingMockDuRlc>(snBits);
            Ptr<InspectingMockDuRlc> tgtRlc3 = CreateObject<InspectingMockDuRlc>(snBits);

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (txPdcp)
                {
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (rxPdcp)
                {
                    rxPdcp->SetNrPdcpSapUser(nullptr);
                    rxPdcp->SetNrRlcSapProvider(nullptr);
                    rxPdcp->Dispose();
                    rxPdcp = nullptr;
                }
                if (srcRlc)
                {
                    srcRlc->SetNrRlcSapUser(nullptr);
                    srcRlc->Dispose();
                    srcRlc = nullptr;
                }
                for (auto* rlc : {&tgtRlc1, &tgtRlc2, &tgtRlc3})
                {
                    if (*rlc)
                    {
                        (*rlc)->SetNrRlcSapUser(nullptr);
                        (*rlc)->Dispose();
                        *rlc = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(snBits));
            txPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            txPdcp->SetAmDrb(true);
            txPdcp->SetRnti(1);
            txPdcp->SetLcId(3);
            txPdcp->SetNrPdcpSapUser(&txUser);
            txPdcp->SetNrRlcSapProvider(srcRlc->GetNrRlcSapProvider());
            srcRlc->SetNrRlcSapUser(txPdcp->GetNrRlcSapUser());

            // Peer RX PDCP with EnableReordering=false (exposes duplicate retransmissions).
            rxPdcp->SetAttribute("SnFieldLength", UintegerValue(snBits));
            rxPdcp->SetAttribute("EnableReordering", BooleanValue(false));
            rxPdcp->SetRnti(1);
            rxPdcp->SetLcId(3);
            rxPdcp->SetNrPdcpSapUser(&rxUser);

            // Source delivers confirmed SNs {0, 2, 3, 4, 6} to peer; SNs {1, 5, 7} are lost.
            srcRlc->SetUePdcpForwarding(rxPdcp, [](uint32_t sn) {
                return sn != 1U && sn != 5U && sn != 7U;
            });
            tgtRlc1->SetUePdcpForwarding(rxPdcp);

            for (uint32_t i = 0; i < 8U; ++i)
            {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{
                    CreateTaggedSeqSdu(i, 0x11, 40U + i),
                    1,
                    3};
                txPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            }

            NS_TEST_ASSERT_MSG_EQ(srcRlc->capturedPdus.size(),
                                  8U,
                                  tag + "Precondition: source RLC must capture all 8 PDUs");

            // Confirm SN 0 (pops front) and out-of-order SN 2, 3, 4, 6 behind unconfirmed SN 1.
            for (uint32_t ackIdx : {0U, 2U, 3U, 4U, 6U})
            {
                srcRlc->EmitTxPduDelivered(srcRlc->capturedPdus[ackIdx]);
            }

            // 1st ReestablishAmDrb() into tgtRlc1 (forwarding to EnableReordering=false rxPdcp).
            txPdcp->SetNrRlcSapProvider(tgtRlc1->GetNrRlcSapProvider());
            tgtRlc1->SetNrRlcSapUser(txPdcp->GetNrRlcSapUser());
            txPdcp->ReestablishAmDrb();

            // 2nd ReestablishAmDrb() into tgtRlc2 (consecutive HO/CHO before SN 1 is confirmed):
            // already-confirmed SN 2, 3, 4, 6 must NOT have been reset to confirmed=false.
            txPdcp->SetNrRlcSapProvider(tgtRlc2->GetNrRlcSapProvider());
            tgtRlc2->SetNrRlcSapUser(txPdcp->GetNrRlcSapUser());
            txPdcp->ReestablishAmDrb();

            // Confirm SN 1 (fills front gap): SN 1 and preserved confirmed SN 2..4 must all pop,
            // leaving only unconfirmed SN 5 and SN 7 for a 3rd ReestablishAmDrb().
            tgtRlc2->EmitTxPduDelivered(srcRlc->capturedPdus[1]);
            txPdcp->SetNrRlcSapProvider(tgtRlc3->GetNrRlcSapProvider());
            tgtRlc3->SetNrRlcSapUser(txPdcp->GetNrRlcSapUser());
            txPdcp->ReestablishAmDrb();

            NS_TEST_EXPECT_MSG_EQ(txPdcp->GetStatus().txSn,
                                  8U,
                                  tag + "ReestablishAmDrb must preserve TX_NEXT=8");
            NS_TEST_EXPECT_MSG_EQ(
                tgtRlc1->rxCount,
                3U,
                tag + "1st ReestablishAmDrb must retransmit only unconfirmed SN {1, 5, 7}, "
                      "skipping confirmed SN {2, 3, 4, 6} pinned behind SN 1");
            if (tgtRlc1->receivedSns.size() == 3U)
            {
                NS_TEST_EXPECT_MSG_EQ(tgtRlc1->receivedSns[0], 1U, tag + "1st retx SN 1");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc1->receivedSns[1], 5U, tag + "1st retx SN 5");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc1->receivedSns[2], 7U, tag + "1st retx SN 7");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc1->receivedPayloadSizes[0], 41U, tag + "SN 1 size");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc1->receivedPayloadSizes[1], 45U, tag + "SN 5 size");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc1->receivedPayloadSizes[2], 47U, tag + "SN 7 size");
            }

            // Peer RX PDCP (EnableReordering=false) must receive all 8 unique SDUs with 0 dups.
            NS_TEST_EXPECT_MSG_EQ(
                rxUser.records.size(),
                8U,
                tag + "Peer PDCP (EnableReordering=false) must receive 8 unique SDUs with zero "
                      "duplicate deliveries of already-confirmed SNs");
            std::map<uint32_t, uint32_t> rxSeqCounts;
            for (const auto& rec : rxUser.records)
            {
                ++rxSeqCounts[rec.seq];
            }
            for (uint32_t seq = 0; seq < 8U; ++seq)
            {
                NS_TEST_EXPECT_MSG_EQ(rxSeqCounts[seq],
                                      1U,
                                      tag + "Seq " << seq << " must be delivered exactly once");
            }

            NS_TEST_EXPECT_MSG_EQ(
                tgtRlc2->rxCount,
                3U,
                tag + "2nd ReestablishAmDrb must still skip confirmed SN {2, 3, 4, 6} without "
                      "overwriting entry.confirmed = false");
            if (tgtRlc2->receivedSns.size() == 3U)
            {
                NS_TEST_EXPECT_MSG_EQ(tgtRlc2->receivedSns[0], 1U, tag + "2nd retx SN 1");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc2->receivedSns[1], 5U, tag + "2nd retx SN 5");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc2->receivedSns[2], 7U, tag + "2nd retx SN 7");
            }

            NS_TEST_EXPECT_MSG_EQ(
                tgtRlc3->rxCount,
                2U,
                tag + "After confirming SN 1, preserved confirmed SN 2..4 must pop so 3rd "
                      "ReestablishAmDrb retransmits only SN {5, 7}");
            if (tgtRlc3->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(tgtRlc3->receivedSns[0], 5U, tag + "3rd retx SN 5");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc3->receivedSns[1], 7U, tag + "3rd retx SN 7");
            }
        }

        // --- Sub-case 1B: Real 18-bit NrNtnRlcAm STATUS PDU (ACK_SN=19, NACK=0) followed by
        // ReestablishAmDrb() into a capacity-constrained target NrNtnRlcAm (MaxTxBufferSize) ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            constexpr uint32_t kTotalSdus = 20U;
            constexpr uint32_t kSduBytes = 1000U;
            constexpr uint32_t kTargetMaxTxBufBytes = 5000U; // Fits 2 unconfirmed (2006 B), not 20

            F1AmLoopbackMacSapProvider srcMac;
            F1AmLoopbackMacSapProvider tgtMac;
            F1AmLoopbackMacSapProvider ueMac;
            MockCuPdcpSapUser txUser;
            RecordingTaggedPdcpSapUser ueUser;

            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<NrNtnRlcAm> srcRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> tgtRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                srcMac.CancelPending();
                tgtMac.CancelPending();
                ueMac.CancelPending();
                srcMac.peer = nullptr;
                tgtMac.peer = nullptr;
                ueMac.peer = nullptr;
                if (txPdcp)
                {
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (uePdcp)
                {
                    uePdcp->SetNrPdcpSapUser(nullptr);
                    uePdcp->SetNrRlcSapProvider(nullptr);
                    uePdcp->Dispose();
                    uePdcp = nullptr;
                }
                for (auto* rlc : {&srcRlc, &tgtRlc, &ueRlc})
                {
                    if (*rlc)
                    {
                        (*rlc)->SetNrMacSapProvider(nullptr);
                        (*rlc)->SetNrRlcSapUser(nullptr);
                        (*rlc)->Dispose();
                        *rlc = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            txPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            txPdcp->SetAmDrb(true);
            txPdcp->SetRnti(1);
            txPdcp->SetLcId(3);
            txPdcp->SetNrPdcpSapUser(&txUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(false));
            uePdcp->SetRnti(7);
            uePdcp->SetLcId(3);
            uePdcp->SetNrPdcpSapUser(&ueUser);

            for (Ptr<NrNtnRlcAm> rlc : {srcRlc, tgtRlc, ueRlc})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(600)));
                rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(100)));
                rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
                rlc->SetAttribute("PollPdu", UintegerValue(64));
                rlc->SetAttribute("PollByte", UintegerValue(1000000));
                rlc->SetLcId(3);
            }
            srcRlc->SetRnti(1);
            tgtRlc->SetRnti(7);
            tgtRlc->SetAttribute("MaxTxBufferSize", UintegerValue(kTargetMaxTxBufBytes));
            ueRlc->SetRnti(7);

            srcRlc->SetNrMacSapProvider(&srcMac);
            tgtMac.peer = ueRlc->GetNrMacSapUser();
            tgtMac.delay = MilliSeconds(2);
            tgtRlc->SetNrMacSapProvider(&tgtMac);
            ueRlc->SetNrMacSapProvider(&ueMac);
            ueRlc->SetNrRlcSapUser(uePdcp->GetNrRlcSapUser());

            txPdcp->SetNrRlcSapProvider(srcRlc->GetNrRlcSapProvider());
            srcRlc->SetNrRlcSapUser(txPdcp->GetNrRlcSapUser());

            // Phase 1: Transmit 20 x 1000 B SDUs over source NrNtnRlcAm (RLC SN 0..19).
            Simulator::Schedule(MilliSeconds(1), [txPdcp]() {
                for (uint32_t i = 0; i < kTotalSdus; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(i, 0x22, kSduBytes),
                        1,
                        3};
                    txPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(5), [srcRlc]() {
                for (uint32_t i = 0; i < kTotalSdus; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{1024, 0, 0, 0, 1, 3};
                    srcRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            // Phase 2: Source NrNtnRlcAm receives STATUS PDU (ACK_SN=19, NACK=0), confirming
            // SN 1..18 while SN 0 (NACKed) and SN 19 (unacked tail) remain unconfirmed.
            Simulator::Schedule(MilliSeconds(10), [srcRlc]() {
                NrNtnRlcAmHeader hdr;
                hdr.SetControlPdu(true);
                hdr.SetAckSn(19);
                hdr.PushNack(0);
                Ptr<Packet> statusPkt = Create<Packet>();
                statusPkt->AddHeader(hdr);
                NrRlcTag tag(Simulator::Now());
                statusPkt->AddByteTag(tag);
                srcRlc->GetNrMacSapUser()->ReceivePdu({statusPkt, 1, 3});
            });

            // Phase 3: Handover to capacity-constrained target NrNtnRlcAm and ReestablishAmDrb().
            Simulator::Schedule(MilliSeconds(15), [txPdcp, srcRlc, tgtRlc]() {
                srcRlc->SetNrRlcSapUser(nullptr);
                txPdcp->SetRnti(7);
                txPdcp->SetNrRlcSapProvider(tgtRlc->GetNrRlcSapProvider());
                tgtRlc->SetNrRlcSapUser(txPdcp->GetNrRlcSapUser());
                txPdcp->ReestablishAmDrb();
            });

            Simulator::Schedule(MilliSeconds(20), [tgtRlc]() {
                for (uint32_t i = 0; i < kTotalSdus; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{1024, 0, 0, 0, 7, 3};
                    tgtRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                tgtRlc->GetTxNext(),
                2U,
                "[1B] ReestablishAmDrb must submit only unconfirmed SN 0 and SN 19 to target "
                "NrNtnRlcAm without replaying confirmed SN 1..18 and overflowing MaxTxBufferSize");
            NS_TEST_EXPECT_MSG_EQ(
                ueUser.records.size(),
                2U,
                "[1B] Target NrNtnRlcAm must deliver only SN 0 and SN 19 (zero confirmed "
                "duplicates and zero buffer-overflow drop of genuinely unconfirmed SN 19)");
            if (ueUser.records.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(ueUser.records[0].seq, 0U, "[1B] Delivered unconfirmed SN 0");
                NS_TEST_EXPECT_MSG_EQ(
                    ueUser.records[1].seq,
                    19U,
                    "[1B] Genuinely unconfirmed tail SN 19 must survive without TX buffer overflow");
            }
        }

        // --- Sub-case 1C: Large-scale 18-bit NTN mode + 12-bit SN wrap-around ---
        {
            // 1C-i: 18-bit NTN mode with 3,000 confirmed SDUs pinned behind unconfirmed SN 0.
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            constexpr uint32_t kConfirmedRun = 3000U;
            constexpr uint32_t kTotal18b = kConfirmedRun + 2U; // SN 0 + SN 1..3000 + SN 3001

            MockCuPdcpSapUser txUser;
            CapturingDirectRlcSapProvider srcRlc;
            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> tgtRlc = CreateObject<InspectingMockDuRlc>(18);

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (txPdcp)
                {
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (tgtRlc)
                {
                    tgtRlc->SetNrRlcSapUser(nullptr);
                    tgtRlc->Dispose();
                    tgtRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            txPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            txPdcp->SetAmDrb(true);
            txPdcp->SetRnti(1);
            txPdcp->SetLcId(3);
            txPdcp->SetNrPdcpSapUser(&txUser);
            txPdcp->SetNrRlcSapProvider(&srcRlc);

            for (uint32_t i = 0; i < kTotal18b; ++i)
            {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{
                    CreateTaggedSeqSdu(i, 0x33, 24),
                    1,
                    3};
                txPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            }

            // Confirm all 3,000 middle SDUs (SN 1..3000) while SN 0 and SN 3001 stay unconfirmed.
            for (uint32_t i = 1U; i <= kConfirmedRun; ++i)
            {
                txPdcp->GetNrRlcSapUser()->NotifyTxPduDelivered(srcRlc.txPdus[i]);
            }

            txPdcp->SetNrRlcSapProvider(tgtRlc->GetNrRlcSapProvider());
            tgtRlc->SetNrRlcSapUser(txPdcp->GetNrRlcSapUser());
            txPdcp->ReestablishAmDrb();

            NS_TEST_EXPECT_MSG_EQ(
                tgtRlc->rxCount,
                2U,
                "[1C-18b] 18-bit ReestablishAmDrb must skip all 3,000 pinned confirmed SDUs "
                "and retransmit only SN 0 and SN 3001");
            if (tgtRlc->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(tgtRlc->receivedSns[0], 0U, "[1C-18b] Retx SN 0");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc->receivedSns[1], 3001U, "[1C-18b] Retx SN 3001");
            }
        }
        {
            // 1C-ii: 12-bit SN wrap-around (SN 4094..2) with confirmed SN {4095, 0, 1}.
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser txUser;
            CapturingDirectRlcSapProvider srcRlc;
            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> tgtRlc = CreateObject<InspectingMockDuRlc>(12);

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (txPdcp)
                {
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (tgtRlc)
                {
                    tgtRlc->SetNrRlcSapUser(nullptr);
                    tgtRlc->Dispose();
                    tgtRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            txPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            txPdcp->SetAmDrb(true);
            txPdcp->SetRnti(1);
            txPdcp->SetLcId(3);
            txPdcp->SetNrPdcpSapUser(&txUser);
            txPdcp->SetNrRlcSapProvider(&srcRlc);
            txPdcp->SetStatus(NrPdcp::Status{4094U, 0U});

            // Transmit SNs 4094, 4095, 0, 1, 2.
            for (uint32_t i = 0; i < 5U; ++i)
            {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{
                    CreateMarkedSdu(50U + i, static_cast<uint8_t>(0x21 + i)),
                    1,
                    3};
                txPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            }

            // Confirm SN 4095 (idx 1), SN 0 (idx 2), SN 1 (idx 3) pinned behind unconfirmed 4094.
            for (uint32_t idx : {1U, 2U, 3U})
            {
                txPdcp->GetNrRlcSapUser()->NotifyTxPduDelivered(srcRlc.txPdus[idx]);
            }

            txPdcp->SetNrRlcSapProvider(tgtRlc->GetNrRlcSapProvider());
            tgtRlc->SetNrRlcSapUser(txPdcp->GetNrRlcSapUser());
            txPdcp->ReestablishAmDrb();

            NS_TEST_EXPECT_MSG_EQ(
                tgtRlc->rxCount,
                2U,
                "[1C-wrap] ReestablishAmDrb across 12-bit wrap-around must retransmit only "
                "unconfirmed SN 4094 and SN 2");
            if (tgtRlc->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(tgtRlc->receivedSns[0], 4094U, "[1C-wrap] First retx SN");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc->receivedSns[1], 2U, "[1C-wrap] Second retx SN");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc->receivedFirstPayloadBytes[0],
                                      0x21U,
                                      "[1C-wrap] SN 4094 payload marker");
                NS_TEST_EXPECT_MSG_EQ(tgtRlc->receivedFirstPayloadBytes[1],
                                      0x25U,
                                      "[1C-wrap] SN 2 payload marker");
            }
        }
    }

    /**
     * Part 2 (Sub-cases 2A-2D): NrNtnF1UProxy::SwitchDuBearer() recovers unacknowledged AM DRB
     * SDUs from NrPdcp::m_amUnconfirmedTxSdus even under default DiscardTimer == 0.
     */
    void RunF1USwitchDuBearerRecoversAmUnconfirmedSdus()
    {
        // --- Sub-case 2A: End-to-end 18-bit NrNtnRlcAm + NrNtnF1UProxy + default DiscardTimer=0
        // with unacknowledged AM SDUs already delivered to source DU1 (not in-flight on F1-U) ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            constexpr uint32_t kAckedPreHo = 5U;
            constexpr uint32_t kUnackedAtDu1 = 4U;
            constexpr uint32_t kPostHoFresh = 2U;
            constexpr uint32_t kTotalExpected = kAckedPreHo + kUnackedAtDu1 + kPostHoFresh;

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            F1AmLoopbackMacSapProvider ueMac;
            MockCuPdcpSapUser cuUser;
            RecordingTaggedPdcpSapUser ueUser;

            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
            Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> du2Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                ueMac.CancelPending();
                du1Mac.peer = nullptr;
                du2Mac.peer = nullptr;
                ueMac.peer = nullptr;
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (uePdcp)
                {
                    uePdcp->SetNrPdcpSapUser(nullptr);
                    uePdcp->SetNrRlcSapProvider(nullptr);
                    uePdcp->Dispose();
                    uePdcp = nullptr;
                }
                for (auto* rlc : {&du1Rlc, &ueRlc, &du2Rlc})
                {
                    if (*rlc)
                    {
                        (*rlc)->SetNrMacSapProvider(nullptr);
                        (*rlc)->SetNrRlcSapUser(nullptr);
                        (*rlc)->Dispose();
                        *rlc = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            // Default DiscardTimer == 0 (m_txSduBuffer stays empty) + AM DRB enabled.
            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            uePdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
            uePdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(100)));
            uePdcp->SetRnti(1);
            uePdcp->SetLcId(3);
            uePdcp->SetNrPdcpSapUser(&ueUser);

            for (Ptr<NrNtnRlcAm> rlc : {du1Rlc, ueRlc, du2Rlc})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(600)));
                rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(100)));
                rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
                rlc->SetAttribute("PollPdu", UintegerValue(16));
                rlc->SetAttribute("PollByte", UintegerValue(1000000));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            ueRlc->SetRnti(1);
            du2Rlc->SetRnti(7);

            du1Mac.peer = ueRlc->GetNrMacSapUser();
            du2Mac.peer = ueRlc->GetNrMacSapUser();
            ueMac.peer = du1Rlc->GetNrMacSapUser();
            du1Mac.delay = MilliSeconds(5);
            du2Mac.delay = MilliSeconds(5);
            ueMac.delay = MilliSeconds(5);

            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);
            ueRlc->SetNrMacSapProvider(&ueMac);
            ueRlc->SetNrRlcSapUser(uePdcp->GetNrRlcSapUser());

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Phase 1: Deliver and AM-ACK SN 0..4 over DU1.
            Simulator::Schedule(MilliSeconds(1), [cuPdcp]() {
                for (uint32_t i = 0; i < kAckedPreHo; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(i, 0x11, 32),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(8), [du1Rlc]() {
                for (uint32_t i = 0; i < kAckedPreHo; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                    du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            Simulator::Schedule(MilliSeconds(20), [ueRlc]() {
                NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                ueRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            });

            // Phase 2: Drop DU1 air link; send SN 5..8 at t=40 ms so they ALREADY ARRIVE at DU1
            // at t=45 ms (not in-flight on F1-U) and are lost on the air link before switch.
            uint32_t du1TxAckAt38Ms = 0U;
            Simulator::Schedule(MilliSeconds(38), [&]() {
                du1TxAckAt38Ms = du1Rlc->GetTxNextAck();
                du1Mac.dropAll = true;
            });

            Simulator::Schedule(MilliSeconds(40), [cuPdcp]() {
                for (uint32_t i = 0; i < kUnackedAtDu1; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kAckedPreHo + i, 0x22, 32),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(48), [du1Rlc]() {
                for (uint32_t i = 0; i < kUnackedAtDu1; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 1, 3};
                    du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            // Phase 3: Intra-CU Inter-DU handover at t=60 ms (WITHOUT calling ReestablishAmDrb).
            uint32_t du1TxNextAtSwitch = 0U;
            Simulator::Schedule(MilliSeconds(60), [&]() {
                du1TxNextAtSwitch = du1Rlc->GetTxNext();
                ueMac.peer = du2Rlc->GetNrMacSapUser();
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                                    7,
                                    3);
                cuPdcp->SetRnti(7);
            });

            Simulator::Schedule(MilliSeconds(65), [cuPdcp]() {
                for (uint32_t i = 0; i < kPostHoFresh; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateTaggedSeqSdu(kAckedPreHo + kUnackedAtDu1 + i, 0x33, 32),
                        7,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(75), [du2Rlc]() {
                for (uint32_t i = 0; i < kTotalExpected; ++i)
                {
                    NrMacSapUser::TxOpportunityParameters opp{64, 0, 0, 0, 7, 3};
                    du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                }
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du1TxAckAt38Ms,
                kAckedPreHo,
                "[2A-18b] Precondition: DU1 must ACK all 5 pre-HO SDUs before air drop");
            NS_TEST_EXPECT_MSG_EQ(
                du1TxNextAtSwitch,
                kAckedPreHo + kUnackedAtDu1,
                "[2A-18b] Precondition: SN 5..8 must already be delivered to DU1 before switch");
            NS_TEST_EXPECT_MSG_EQ(
                f1u->GetStats().forwardedTxSduCount,
                kUnackedAtDu1,
                "[2A-18b] SwitchDuBearer must recover all 4 unacknowledged AM SDUs (SN 5..8) "
                "from m_amUnconfirmedTxSdus even when DiscardTimer=0");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->GetTxNext(),
                kUnackedAtDu1 + kPostHoFresh,
                "[2A-18b] Target DU2 must transmit 4 recovered AM SDUs + 2 post-HO SDUs");
            NS_TEST_EXPECT_MSG_EQ(cuPdcp->GetStatus().txSn,
                                  kTotalExpected,
                                  "[2A-18b] CU PDCP TX_NEXT must advance monotonically to 11");
            NS_TEST_EXPECT_MSG_EQ(
                ueUser.records.size(),
                kTotalExpected,
                "[2A-18b] UE NrPdcp must receive all 11 unique SDUs with zero loss across "
                "Intra-CU Inter-DU handover under DiscardTimer=0");
            if (ueUser.records.size() == kTotalExpected)
            {
                for (uint32_t i = 0; i < kTotalExpected; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(ueUser.records[i].seq, i, "[2A-18b] UE seq order");
                    const uint8_t expTag =
                        (i < kAckedPreHo) ? 0x11 : ((i < kAckedPreHo + kUnackedAtDu1) ? 0x22 : 0x33);
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.records[i].tag),
                                          static_cast<uint32_t>(expTag),
                                          "[2A-18b] UE phase tag");
                }
            }
        }
        {
            // 2A-12b: 12-bit SN header compatibility with SetAmDrb(true) and DiscardTimer=0.
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<AmAckCapableMockDuRlc> du1Rlc = CreateObject<AmAckCapableMockDuRlc>(12);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(12);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (du1Rlc)
                {
                    du1Rlc->SetNrRlcSapUser(nullptr);
                    du1Rlc->Dispose();
                    du1Rlc = nullptr;
                }
                if (du2Rlc)
                {
                    du2Rlc->SetNrRlcSapUser(nullptr);
                    du2Rlc->Dispose();
                    du2Rlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(4));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 3U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(120U + i, static_cast<uint8_t>(0x31 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Confirm SN 0 at t=12 ms (arrives CU at t=16 ms); SN 1..2 remain unconfirmed at DU1.
            Simulator::Schedule(MilliSeconds(12), [du1Rlc]() {
                if (!du1Rlc->capturedPdus.empty())
                {
                    du1Rlc->EmitTxPduDelivered(du1Rlc->capturedPdus[0]);
                }
            });

            Simulator::Schedule(MilliSeconds(25), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(6)),
                                    19,
                                    5);
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                2U,
                "[2A-12b] 12-bit AM DRB SwitchDuBearer under DiscardTimer=0 must recover SN 1..2");
            if (du2Rlc->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSnLengths[0], 12U, "[2A-12b] 12-bit header");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedPduSizes[0], 123U, "[2A-12b] 2B hdr + 121B");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedPduSizes[1], 124U, "[2A-12b] 2B hdr + 122B");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[0], 1U, "[2A-12b] Recovered SN 1");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[1], 2U, "[2A-12b] Recovered SN 2");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[0], 0x32U, "[2A-12b] SN 1");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[1], 0x33U, "[2A-12b] SN 2");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedRntis[0], 19U, "[2A-12b] Target RNTI");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedLcids[0], 5U, "[2A-12b] Target LCID");
            }
        }

        // --- Sub-case 2B: SwitchDuBearer() with DiscardTimer=0 + SetAmDrb(true) + out-of-order
        // confirmed AM SDUs pinned behind an unconfirmed SDU ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<AmAckCapableMockDuRlc> du1Rlc = CreateObject<AmAckCapableMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (du1Rlc)
                {
                    du1Rlc->SetNrRlcSapUser(nullptr);
                    du1Rlc->Dispose();
                    du1Rlc = nullptr;
                }
                if (du2Rlc)
                {
                    du2Rlc->SetNrRlcSapUser(nullptr);
                    du2Rlc->Dispose();
                    du2Rlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(5));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Send SN 0..5 at t=5 ms -> all 6 arrive at DU1 at t=10 ms.
            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 6U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(100U + i, static_cast<uint8_t>(0x11 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // At t=15 ms: confirm SN 0, 2, 3, 5 out-of-order (arrives CU at t=20 ms);
            // SN 1 and SN 4 stay unconfirmed, pinning confirmed SN 2, 3, 5 in m_amUnconfirmedTxSdus.
            Simulator::Schedule(MilliSeconds(15), [du1Rlc]() {
                if (du1Rlc->capturedPdus.size() == 6U)
                {
                    for (uint32_t idx : {0U, 2U, 3U, 5U})
                    {
                        du1Rlc->EmitTxPduDelivered(du1Rlc->capturedPdus[idx]);
                    }
                }
            });

            // At t=30 ms: SwitchDuBearer must forward ONLY unconfirmed SN 1 and SN 4.
            Simulator::Schedule(MilliSeconds(30), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                                    15,
                                    4);
            });

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                f1u->GetStats().forwardedTxSduCount,
                2U,
                "[2B] SwitchDuBearer must count only the 2 genuinely unconfirmed AM SDUs");
            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                2U,
                "[2B] SwitchDuBearer must recover SN {1, 4} and skip confirmed SN {2, 3, 5} "
                "pinned behind SN 1");
            if (du2Rlc->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[0], 1U, "[2B] Recovered SN 1");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[1], 4U, "[2B] Recovered SN 4");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedPayloadSizes[0], 101U, "[2B] SN 1 size");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedPayloadSizes[1], 104U, "[2B] SN 4 size");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[0], 0x12U, "[2B] SN 1 tag");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[1], 0x15U, "[2B] SN 4 tag");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedRntis[0], 15U, "[2B] Target RNTI");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedLcids[0], 4U, "[2B] Target LCID");
            }
        }

        // --- Sub-case 2C: Deduplication across m_amUnconfirmedTxSdus + salvagedInFlight +
        // m_cuPacingQueue under DiscardTimer=0 + DDDS enabled, plus chained DU1 -> DU2 -> DU3 ---
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<AmAckCapableMockDuRlc> du1Rlc = CreateObject<AmAckCapableMockDuRlc>(18);
            Ptr<AmAckCapableMockDuRlc> du2Rlc = CreateObject<AmAckCapableMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du3Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (du1Rlc)
                {
                    du1Rlc->SetNrRlcSapUser(nullptr);
                    du1Rlc->Dispose();
                    du1Rlc = nullptr;
                }
                if (du2Rlc)
                {
                    du2Rlc->SetNrRlcSapUser(nullptr);
                    du2Rlc->Dispose();
                    du2Rlc = nullptr;
                }
                if (du3Rlc)
                {
                    du3Rlc->SetNrRlcSapUser(nullptr);
                    du3Rlc->Dispose();
                    du3Rlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(true));
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(2500));
            f1u->SetAttribute("DuDrainBytesPerReport", UintegerValue(2500));
            f1u->SetAttribute("DddsReportInterval", TimeValue(MilliSeconds(10)));
            f1u->SetFixedOneWayDelay(MilliSeconds(15));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Wave 1 (t=5 ms): SN 0 and SN 1 arrive at DU1 at t=20 ms.
            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 2U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000U, static_cast<uint8_t>(0x21 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // At t=22 ms: DU1 confirms SN 0 only (reaches CU at t=37 ms); SN 1 stays unconfirmed.
            Simulator::Schedule(MilliSeconds(22), [du1Rlc]() {
                if (!du1Rlc->capturedPdus.empty())
                {
                    du1Rlc->EmitTxPduDelivered(du1Rlc->capturedPdus[0]);
                }
            });

            // Wave 2 (t=40 ms, after DDDS credit cleared at t=25 ms): SN 2..3 are in flight on
            // CU->DU1 (due t=55 ms) and SN 4 is queued in m_cuPacingQueue.
            Simulator::Schedule(MilliSeconds(40), [cuPdcp]() {
                for (uint32_t i = 2U; i < 5U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(1000U, static_cast<uint8_t>(0x21 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Switch 1 (DU1 -> DU2) at t=45 ms: merges SN 1 (m_amUnconfirmedTxSdus only),
            // SN 2..3 (in-flight + m_amUnconfirmedTxSdus), SN 4 (pacing queue + AM unconfirmed).
            uint32_t du1CountAtSwitch1 = 0U;
            uint32_t pacingBytesAtSwitch1 = 0U;
            Simulator::Schedule(MilliSeconds(45), [&]() {
                du1CountAtSwitch1 = du1Rlc->rxCount;
                pacingBytesAtSwitch1 = f1u->GetCuPacingQueueBytes();
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                                    22,
                                    4);
            });

            // At t=90 ms (after DDDS drains SN 1..4 to DU2): DU2 confirms SN 1 and SN 2 only
            // (reaches CU at t=95 ms); SN 3 and SN 4 remain unconfirmed on DU2.
            uint32_t du2CountBeforeSwitch2 = 0U;
            std::vector<uint32_t> du2SnsBeforeSwitch2;
            Simulator::Schedule(MilliSeconds(90), [&]() {
                du2CountBeforeSwitch2 = du2Rlc->rxCount;
                du2SnsBeforeSwitch2 = du2Rlc->receivedSns;
                if (du2Rlc->capturedPdus.size() >= 2U)
                {
                    du2Rlc->EmitTxPduDelivered(du2Rlc->capturedPdus[0]);
                    du2Rlc->EmitTxPduDelivered(du2Rlc->capturedPdus[1]);
                }
            });

            // Switch 2 (DU2 -> DU3) at t=110 ms: must recover remaining unconfirmed SN 3..4.
            Simulator::Schedule(MilliSeconds(110), [f1u, du3Rlc]() {
                f1u->SwitchDuBearer(du3Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(5)),
                                    33,
                                    5);
            });

            Simulator::Stop(MilliSeconds(160));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du1CountAtSwitch1,
                2U,
                "[2C] Precondition: only Wave 1 (SN 0..1) reached DU1 before Switch 1");
            NS_TEST_EXPECT_MSG_EQ(
                du1Rlc->rxCount,
                2U,
                "[2C] Cancelled in-flight Wave 2 (SN 2..3) must never reach old DU1");
            NS_TEST_EXPECT_MSG_GT(
                pacingBytesAtSwitch1,
                0U,
                "[2C] Precondition: SN 4 must be waiting in m_cuPacingQueue at Switch 1");
            NS_TEST_EXPECT_MSG_EQ(
                du2CountBeforeSwitch2,
                4U,
                "[2C] Switch 1 must deliver SN 1..4 exactly once to DU2 with zero duplicates "
                "across m_amUnconfirmedTxSdus, salvaged in-flight, and m_cuPacingQueue");
            if (du2SnsBeforeSwitch2.size() == 4U)
            {
                for (uint32_t i = 0; i < 4U; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(du2SnsBeforeSwitch2[i],
                                          1U + i,
                                          "[2C] DU2 ascending SN order 1..4");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedFirstPayloadBytes[i],
                                          static_cast<uint8_t>(0x22 + i),
                                          "[2C] DU2 payload marker");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedRntis[i], 22U, "[2C] DU2 RNTI");
                    NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedLcids[i], 4U, "[2C] DU2 LCID");
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                du3Rlc->rxCount,
                2U,
                "[2C] Chained Switch 2 (DU2 -> DU3) must still recover unconfirmed SN 3..4 "
                "(Switch 1 must not discard m_amUnconfirmedTxSdus before DU2 confirms)");
            if (du3Rlc->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(du3Rlc->receivedSns[0], 3U, "[2C] DU3 recovered SN 3");
                NS_TEST_EXPECT_MSG_EQ(du3Rlc->receivedSns[1], 4U, "[2C] DU3 recovered SN 4");
                NS_TEST_EXPECT_MSG_EQ(du3Rlc->receivedRntis[0], 33U, "[2C] DU3 RNTI");
                NS_TEST_EXPECT_MSG_EQ(du3Rlc->receivedLcids[0], 5U, "[2C] DU3 LCID");
            }
        }

        // --- Sub-case 2D: Boundary guards for SwitchDuBearer() AM recovery (DiscardTimer > 0
        // expiry & dedup, 12-bit wrap-around, and 18-bit half-modulus eviction) ---
        {
            // 2D-i: SetAmDrb(true) + DiscardTimer=100 ms: skip confirmed & expired, dedup buffers.
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<AmAckCapableMockDuRlc> du1Rlc = CreateObject<AmAckCapableMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du3Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (du1Rlc)
                {
                    du1Rlc->SetNrRlcSapUser(nullptr);
                    du1Rlc->Dispose();
                    du1Rlc = nullptr;
                }
                for (auto* rlc : {&du2Rlc, &du3Rlc})
                {
                    if (*rlc)
                    {
                        (*rlc)->SetNrRlcSapUser(nullptr);
                        (*rlc)->Dispose();
                        *rlc = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(100)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(4));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // SN 0..1 sent at t=10 ms (expire at t=110 ms).
            Simulator::Schedule(MilliSeconds(10), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p0{CreateMarkedSdu(80, 0x11), 1, 3};
                NrPdcpSapProvider::TransmitPdcpSduParameters p1{CreateMarkedSdu(81, 0x12), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p0);
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p1);
            });

            // Confirm SN 1 out-of-order at t=20 ms (arrives CU at t=24 ms) while SN 0 stays unacked.
            Simulator::Schedule(MilliSeconds(20), [du1Rlc]() {
                if (du1Rlc->capturedPdus.size() >= 2U)
                {
                    du1Rlc->EmitTxPduDelivered(du1Rlc->capturedPdus[1]);
                }
            });

            // SN 2 sent at t=70 ms (expires at t=170 ms) -> arrives DU1 at t=74 ms.
            Simulator::Schedule(MilliSeconds(70), [cuPdcp]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters p2{CreateMarkedSdu(82, 0x13), 1, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p2);
            });

            // Switch 1 at t=85 ms (before t=110 ms expiry): must recover SN 0 and SN 2 once each,
            // skipping confirmed SN 1 (no duplication between m_txSduBuffer & AM deque).
            Simulator::Schedule(MilliSeconds(85), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(4)),
                                    10,
                                    3);
            });

            // Switch 2 at t=125 ms (after SN 0 expired at t=110 ms): must recover ONLY SN 2.
            Simulator::Schedule(MilliSeconds(125), [f1u, du3Rlc]() {
                f1u->SwitchDuBearer(du3Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(4)),
                                    11,
                                    3);
            });

            Simulator::Stop(MilliSeconds(160));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                2U,
                "[2D-i] Pre-expiry SwitchDuBearer with DiscardTimer>0 + SetAmDrb(true) must "
                "recover only unconfirmed SN {0, 2} with zero buffer duplication");
            if (du2Rlc->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[0], 0U, "[2D-i] DU2 SN 0");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[1], 2U, "[2D-i] DU2 SN 2");
            }
            NS_TEST_EXPECT_MSG_EQ(
                du3Rlc->rxCount,
                1U,
                "[2D-i] Post-expiry SwitchDuBearer must omit expired SN 0 and recover only SN 2");
            if (du3Rlc->receivedSns.size() == 1U)
            {
                NS_TEST_EXPECT_MSG_EQ(du3Rlc->receivedSns[0], 2U, "[2D-i] DU3 SN 2");
            }
        }
        {
            // 2D-ii: 12-bit SN wrap-around (4094..2) under DiscardTimer=0 + SetAmDrb(true).
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<AmAckCapableMockDuRlc> du1Rlc = CreateObject<AmAckCapableMockDuRlc>(12);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(12);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (du1Rlc)
                {
                    du1Rlc->SetNrRlcSapUser(nullptr);
                    du1Rlc->Dispose();
                    du1Rlc = nullptr;
                }
                if (du2Rlc)
                {
                    du2Rlc->SetNrRlcSapUser(nullptr);
                    du2Rlc->Dispose();
                    du2Rlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);
            cuPdcp->SetStatus(NrPdcp::Status{4094U, 0U});

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(4));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 5U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(60U + i, static_cast<uint8_t>(0x31 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            // Confirm SN 4095 (idx 1) and SN 1 (idx 3); leave SN 4094, 0, 2 unconfirmed.
            Simulator::Schedule(MilliSeconds(15), [du1Rlc]() {
                if (du1Rlc->capturedPdus.size() == 5U)
                {
                    du1Rlc->EmitTxPduDelivered(du1Rlc->capturedPdus[1]);
                    du1Rlc->EmitTxPduDelivered(du1Rlc->capturedPdus[3]);
                }
            });

            Simulator::Schedule(MilliSeconds(30), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(4)),
                                    25,
                                    4);
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                3U,
                "[2D-ii] 12-bit wrap-around SwitchDuBearer must recover unconfirmed SN {4094, 0, 2}");
            if (du2Rlc->receivedSns.size() == 3U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[0], 4094U, "[2D-ii] Wrap SN 4094");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[1], 0U, "[2D-ii] Wrap SN 0");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[2], 2U, "[2D-ii] Wrap SN 2");
            }
        }
        {
            // 2D-iii: 18-bit half-modulus eviction guard under DiscardTimer=0 + SetAmDrb(true).
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            constexpr uint32_t kJumpSn = 200000U;
            MockCuPdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<InspectingMockDuRlc> du1Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<InspectingMockDuRlc> du2Rlc = CreateObject<InspectingMockDuRlc>(18);
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (auto* rlc : {&du1Rlc, &du2Rlc})
                {
                    if (*rlc)
                    {
                        (*rlc)->SetNrRlcSapUser(nullptr);
                        (*rlc)->Dispose();
                        *rlc = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetAttribute("DiscardTimer", TimeValue(Seconds(0)));
            cuPdcp->SetAmDrb(true);
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(4));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(5), [cuPdcp]() {
                for (uint32_t i = 0; i < 3U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(50, 0x11),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
                cuPdcp->SetStatus(NrPdcp::Status{kJumpSn, 0U});
                for (uint32_t i = 0; i < 2U; ++i)
                {
                    NrPdcpSapProvider::TransmitPdcpSduParameters p{
                        CreateMarkedSdu(60U + i, static_cast<uint8_t>(0x21 + i)),
                        1,
                        3};
                    cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
                }
            });

            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(4)),
                                    17,
                                    4);
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                du2Rlc->rxCount,
                2U,
                "[2D-iii] 18-bit AM SwitchDuBearer must exclude ancient SN 0..2 outside half-mod "
                "and recover only SN 200000..200001");
            if (du2Rlc->receivedSns.size() == 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[0], kJumpSn, "[2D-iii] SN 200000");
                NS_TEST_EXPECT_MSG_EQ(du2Rlc->receivedSns[1], kJumpSn + 1U, "[2D-iii] SN 200001");
            }
        }
    }

    void DoRun() override
    {
        RunReestablishAmDrbSkipsConfirmedSdus();
        RunF1USwitchDuBearerRecoversAmUnconfirmedSdus();
    }
};

/**
 * @ingroup tests
 * @brief Recorded MME Attach trace event for multi-EPC isolation verification.
 */
struct MmeAttachEvent
{
    uint64_t imsi{0};     ///< Attached UE IMSI
    uint16_t cellId{0};   ///< Serving cell ID
    bool roaming{false};  ///< True if UE attached as roaming subscriber
};

/**
 * @ingroup tests
 * @brief Append an MME Attach trace notification to an observation log.
 *
 * @param log Destination event vector.
 * @param imsi UE IMSI.
 * @param cellId Serving cell ID.
 * @param roaming Roaming indicator.
 */
void
RecordMmeAttachEvent(std::vector<MmeAttachEvent>* log,
                     uint64_t imsi,
                     uint16_t cellId,
                     bool roaming)
{
    if (log)
    {
        log->push_back(MmeAttachEvent{imsi, cellId, roaming});
    }
}

/**
 * @ingroup tests
 * @brief Check whether an MME Attach log contains an entry for a given IMSI and optional cell ID.
 *
 * @param log MME Attach event log.
 * @param imsi Expected UE IMSI.
 * @param cellId Expected serving cell ID (0 to match any cell ID).
 * @return True if a matching Attach record exists.
 */
bool
HasMmeAttachForImsi(const std::vector<MmeAttachEvent>& log, uint64_t imsi, uint16_t cellId = 0)
{
    for (const auto& ev : log)
    {
        if (ev.imsi == imsi && (cellId == 0 || ev.cellId == cellId))
        {
            return true;
        }
    }
    return false;
}

/**
 * @ingroup tests
 * @brief Reconstruct a UniformPlanarArray GCS boresight unit vector from its bearing and downtilt.
 *
 * Matches 3GPP TR 38.901 Eq. 7.1-4 and AerospaceSatelliteAttitude::ComputeGcsPointingAngles().
 *
 * @param upa UniformPlanarArray whose boresight direction is queried.
 * @return Unit boresight vector in ECEF GCS coordinates.
 */
Vector
GetUpaBoresightEcef(Ptr<const UniformPlanarArray> upa)
{
    const double alpha = upa->GetAlpha();
    const double beta = upa->GetBeta();
    return Vector(std::cos(alpha) * std::cos(beta),
                  std::sin(alpha) * std::cos(beta),
                  -std::sin(beta));
}

/**
 * @ingroup tests
 * @brief Compute off-boresight pointing angle [deg] of a satellite gNB CC toward a target ECEF.
 *
 * @param gnb Satellite gNB NetDevice.
 * @param cc Component carrier index.
 * @param targetEcef Target position in ECEF [m].
 * @return Off-boresight angle in degrees, or 180.0 if mobility/antenna is missing.
 */
double
ComputeGnbOffBoresightDeg(Ptr<NrGnbNetDevice> gnb, uint32_t cc, const Vector& targetEcef)
{
    if (!gnb || !gnb->GetNode() || cc >= gnb->GetCcMapSize() || !gnb->GetPhy(cc) ||
        !gnb->GetPhy(cc)->GetSpectrumPhy())
    {
        return 180.0;
    }
    Ptr<MobilityModel> satMob = gnb->GetNode()->GetObject<MobilityModel>();
    Ptr<UniformPlanarArray> upa =
        DynamicCast<UniformPlanarArray>(gnb->GetPhy(cc)->GetSpectrumPhy()->GetAntenna());
    if (!satMob || !upa)
    {
        return 180.0;
    }
    const Vector satPos = aerospace::GetEcefPosition(satMob);
    const Vector boresight = GetUpaBoresightEcef(upa);
    return AerospaceSatelliteAttitude::ComputeOffBoresightAngleRad(satPos, boresight, targetEcef) *
           (180.0 / M_PI);
}

/**
 * @ingroup tests
 * @brief Verify two NrNtnHelper defects (3GPP TS 38.413 and 3GPP TR 38.821 Sec. 6.1.1):
 *        (1) InstallScenario() must bind REGENERATIVE_FULL_GNB S1-AP delay proxies to
 *            res.epcHelper->GetMmeApplication() rather than scanning global NodeList::Begin(),
 *            preventing m_gnbInfoMap[1] overwrite and Network 2 blackout in multi-EPC scenarios
 *            (TN+NTN coexistence [1A] and multi-constellation NTN+NTN [1B]);
 *        (2) PointAntennasLoop() must steer each satellite's directional dish toward its own
 *            served/visible UEs rather than a single global ueCentroid across all UEs, preventing
 *            ~45 deg off-boresight sidelobe blackout in multi-satellite Ka-band constellations
 *            (horizon-separated [2A], mutually visible overlapping [2B], and pre-attach,
 *            multi-UE centroid, idle-satellite visible-UE fallback, and dynamic tracking [2C]).
 */
class NrNtnHelperMultiEpcMmeAndPerSatPointingTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnHelperMultiEpcMmeAndPerSatPointingTestCase()
        : TestCase("NrNtnHelper REGENERATIVE_FULL_GNB multi-EPC MME binding and PointAntennasLoop "
                   "per-satellite served and visible UE dish pointing")
    {
    }

  private:
    /**
     * @brief Sub-test 1A: Terrestrial NR (EPC #1, MME #1) coexisting with REGENERATIVE_FULL_GNB
     *        NTN (EPC #2, MME #2). Both networks must attach on their own MME and deliver
     *        bidirectional DL and UL UDP traffic.
     */
    void RunTnNtnCoexistenceTest()
    {
        // Declare trace logs before the RAII cleanup guard so Simulator::Destroy() tears down
        // all MME trace sources before these vectors go out of scope.
        std::vector<MmeAttachEvent> tnAttaches;
        std::vector<MmeAttachEvent> ntnAttaches;

        ScopedLambdaCleanupGuard cleanup([]() {
            Simulator::Destroy();
            Config::Reset();
        });

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);
        Config::SetDefault("ns3::ThreeGppPropagationLossModel::ShadowingEnabled",
                           BooleanValue(false));

        // --- Network 1: Terrestrial NR (EPC #1, UeIpv4Network = 7.0.0.0, MME #1 first) ---
        NodeContainer tnGnbNodes;
        tnGnbNodes.Create(1);
        NodeContainer tnUeNodes;
        tnUeNodes.Create(1);

        Ptr<ConstantPositionMobilityModel> tnGnbMob =
            CreateObject<ConstantPositionMobilityModel>();
        tnGnbMob->SetPosition(Vector(0.0, 0.0, 10.0));
        tnGnbNodes.Get(0)->AggregateObject(tnGnbMob);

        Ptr<ConstantPositionMobilityModel> tnUeMob =
            CreateObject<ConstantPositionMobilityModel>();
        tnUeMob->SetPosition(Vector(50.0, 0.0, 1.5));
        tnUeNodes.Get(0)->AggregateObject(tnUeMob);

        Ptr<NrPointToPointEpcHelper> tnEpc = CreateObject<NrPointToPointEpcHelper>();
        auto [tnRemoteHost, tnRemoteHostAddr] =
            tnEpc->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));

        Ptr<IdealBeamformingHelper> tnBf = CreateObject<IdealBeamformingHelper>();
        tnBf->SetAttribute("BeamformingMethod",
                           TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> tnNrHelper = CreateObject<NrHelper>();
        tnNrHelper->SetEpcHelper(tnEpc);
        tnNrHelper->SetBeamformingHelper(tnBf);
        tnNrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        tnNrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        tnNrHelper->SetGnbPhyAttribute("TxPower", DoubleValue(40.0));

        auto tnBwps = tnNrHelper->CreateBandwidthParts({{3.5e9, 10.0e6, 1}}, "UMa", "LOS");
        NetDeviceContainer tnGnbDevs = tnNrHelper->InstallGnbDevice(tnGnbNodes, tnBwps.second);
        NetDeviceContainer tnUeDevs = tnNrHelper->InstallUeDevice(tnUeNodes, tnBwps.second);

        InternetStackHelper tnInternet;
        tnInternet.Install(tnUeNodes);
        Ipv4InterfaceContainer tnUeIfaces = tnEpc->AssignUeIpv4Address(tnUeDevs);
        tnNrHelper->AttachToGnb(tnUeDevs.Get(0), tnGnbDevs.Get(0));

        Ptr<NrGnbNetDevice> tnGnb = DynamicCast<NrGnbNetDevice>(tnGnbDevs.Get(0));
        Ptr<NrUeNetDevice> tnUe = DynamicCast<NrUeNetDevice>(tnUeDevs.Get(0));
        Ptr<NrEpcMmeApplication> tnMme = tnEpc->GetMmeApplication();
        NS_TEST_ASSERT_MSG_NE(tnGnb, nullptr, "[1A] TN gNB device must exist");
        NS_TEST_ASSERT_MSG_NE(tnUe, nullptr, "[1A] TN UE device must exist");
        NS_TEST_ASSERT_MSG_NE(tnMme, nullptr, "[1A] TN MME application must exist");
        NS_TEST_ASSERT_MSG_EQ(tnGnb->GetCellId(),
                              1U,
                              "[1A] TN gNB must hold cellId 1 in Network 1 MME");

        // --- Network 2: REGENERATIVE_FULL_GNB NTN (EPC #2, UeIpv4Network = 8.0.0.0, MME #2) ---
        NodeContainer satNodes;
        satNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
        satMob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(satMob);

        NodeContainer ntnUeNodes;
        ntnUeNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> ntnUeMob = CreateObject<GeocentricEcefMobilityModel>();
        ntnUeMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ntnUeNodes.Get(0)->AggregateObject(ntnUeMob);

        NodeContainer gwNodes;
        gwNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
        gwMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gwMob);

        Config::SetDefault("ns3::NrNoBackhaulEpcHelper::UeIpv4Network",
                           Ipv4AddressValue("8.0.0.0"));
        Ptr<NrNtnHelper> ntnHelper = CreateObject<NrNtnHelper>();
        ntnHelper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        ntnHelper->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        ntnHelper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        ntnHelper->SetExtraLinkMarginDb(10.0);
        ntnHelper->SetUseIdealRrc(false);

        NrNtnScenarioResult ntnRes =
            ntnHelper->InstallScenario(satNodes, ntnUeNodes, gwNodes, true);
        Config::SetDefault("ns3::NrNoBackhaulEpcHelper::UeIpv4Network",
                           Ipv4AddressValue("7.0.0.0"));

        Ptr<NrGnbNetDevice> ntnGnb = DynamicCast<NrGnbNetDevice>(ntnRes.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ntnUe = DynamicCast<NrUeNetDevice>(ntnRes.ueDevs.Get(0));
        Ptr<NrEpcMmeApplication> ntnMme = ntnRes.epcHelper->GetMmeApplication();
        NS_TEST_ASSERT_MSG_NE(ntnGnb, nullptr, "[1A] NTN gNB device must exist");
        NS_TEST_ASSERT_MSG_NE(ntnUe, nullptr, "[1A] NTN UE device must exist");
        NS_TEST_ASSERT_MSG_NE(ntnMme, nullptr, "[1A] NTN MME application must exist");
        NS_TEST_ASSERT_MSG_NE(ntnMme, tnMme, "[1A] TN and NTN EPCs must have distinct MMEs");
        NS_TEST_ASSERT_MSG_EQ(ntnGnb->GetCellId(),
                              1U,
                              "[1A] NTN gNB uses cellId 1 (colliding with TN m_gnbInfoMap[1] if "
                              "misbound)");
        NS_TEST_ASSERT_MSG_EQ(ntnRes.s1apProxies.size(),
                              1U,
                              "[1A] REGENERATIVE_FULL_GNB must install 1 S1-AP delay proxy");

        tnMme->TraceConnectWithoutContext("Attach",
                                          MakeBoundCallback(&RecordMmeAttachEvent, &tnAttaches));
        ntnMme->TraceConnectWithoutContext("Attach",
                                           MakeBoundCallback(&RecordMmeAttachEvent, &ntnAttaches));

        // Bidirectional DL + UL UDP traffic on Network 1 (TN) and Network 2 (NTN)
        constexpr uint16_t kTnDlPort = 9601;
        constexpr uint16_t kTnUlPort = 9602;
        constexpr uint16_t kNtnDlPort = 9611;
        constexpr uint16_t kNtnUlPort = 9612;

        PacketSinkHelper tnDlSinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), kTnDlPort));
        PacketSinkHelper tnUlSinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), kTnUlPort));
        PacketSinkHelper ntnDlSinkHelper("ns3::UdpSocketFactory",
                                         InetSocketAddress(Ipv4Address::GetAny(), kNtnDlPort));
        PacketSinkHelper ntnUlSinkHelper("ns3::UdpSocketFactory",
                                         InetSocketAddress(Ipv4Address::GetAny(), kNtnUlPort));

        ApplicationContainer tnDlSink = tnDlSinkHelper.Install(tnUeNodes.Get(0));
        ApplicationContainer tnUlSink = tnUlSinkHelper.Install(tnRemoteHost);
        ApplicationContainer ntnDlSink = ntnDlSinkHelper.Install(ntnUeNodes.Get(0));
        ApplicationContainer ntnUlSink = ntnUlSinkHelper.Install(ntnRes.remoteHost);
        for (auto* apps : {&tnDlSink, &tnUlSink, &ntnDlSink, &ntnUlSink})
        {
            apps->Start(Seconds(0.05));
            apps->Stop(Seconds(0.95));
        }

        auto installClient = [](Ptr<Node> src, Ipv4Address dstAddr, uint16_t port) {
            UdpClientHelper client(dstAddr, port);
            client.SetAttribute("MaxPackets", UintegerValue(30));
            client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            client.SetAttribute("PacketSize", UintegerValue(300));
            ApplicationContainer apps = client.Install(src);
            apps.Start(Seconds(0.30));
            apps.Stop(Seconds(0.85));
        };
        installClient(tnRemoteHost, tnUeIfaces.GetAddress(0), kTnDlPort);
        installClient(tnUeNodes.Get(0), tnRemoteHostAddr, kTnUlPort);
        installClient(ntnRes.remoteHost, ntnRes.ueIpIfaces.GetAddress(0), kNtnDlPort);
        installClient(ntnUeNodes.Get(0), ntnRes.remoteHostAddr, kNtnUlPort);

        Simulator::Stop(Seconds(0.95));
        Simulator::Run();

        const uint64_t tnUeImsi = tnUe->GetImsi();
        const uint64_t ntnUeImsi = ntnUe->GetImsi();
        const uint64_t tnDlRx = DynamicCast<PacketSink>(tnDlSink.Get(0))->GetTotalRx();
        const uint64_t tnUlRx = DynamicCast<PacketSink>(tnUlSink.Get(0))->GetTotalRx();
        const uint64_t ntnDlRx = DynamicCast<PacketSink>(ntnDlSink.Get(0))->GetTotalRx();
        const uint64_t ntnUlRx = DynamicCast<PacketSink>(ntnUlSink.Get(0))->GetTotalRx();
        Ptr<NrNtnS1apDelayProxy> ntnProxy = ntnRes.s1apProxies[0];

        NS_TEST_EXPECT_MSG_EQ(
            HasMmeAttachForImsi(tnAttaches, tnUeImsi, tnGnb->GetCellId()),
            true,
            "[1A] Network 1 (TN) MME must attach TN UE on TN gNB cellId 1");
        NS_TEST_EXPECT_MSG_EQ(
            HasMmeAttachForImsi(tnAttaches, ntnUeImsi),
            false,
            "[1A] Network 1 (TN) MME must never receive Attach for Network 2 (NTN) UE");
        NS_TEST_EXPECT_MSG_EQ(
            HasMmeAttachForImsi(ntnAttaches, ntnUeImsi, ntnGnb->GetCellId()),
            true,
            "[1A] Network 2 (NTN) MME must attach NTN UE on NTN gNB cellId 1");
        NS_TEST_EXPECT_MSG_EQ(
            HasMmeAttachForImsi(ntnAttaches, tnUeImsi),
            false,
            "[1A] Network 2 (NTN) MME must never receive Attach for Network 1 (TN) UE");
        NS_TEST_EXPECT_MSG_GT(
            ntnProxy->GetUplinkS1apCount(),
            0U,
            "[1A] NTN S1-AP delay proxy must forward uplink S1-AP messages to NTN MME");
        NS_TEST_EXPECT_MSG_GT(
            ntnProxy->GetDownlinkS1apCount(),
            0U,
            "[1A] NTN S1-AP delay proxy must forward downlink S1-AP responses from NTN MME");
        NS_TEST_EXPECT_MSG_GT(
            ntnProxy->GetLastObservedDelay(),
            MilliSeconds(1),
            "[1A] NTN S1-AP proxy must observe physical 600 km feeder one-way delay (~2 ms)");
        NS_TEST_EXPECT_MSG_GT(
            tnDlRx,
            1500U,
            "[1A] Network 1 (TN) DL connectivity must not be broken by Network 2 S1-AP proxy");
        NS_TEST_EXPECT_MSG_GT(
            tnUlRx,
            1500U,
            "[1A] Network 1 (TN) UL connectivity must not be broken by Network 2 S1-AP proxy");
        NS_TEST_EXPECT_MSG_GT(
            ntnDlRx,
            1500U,
            "[1A] Network 2 (NTN) REGENERATIVE_FULL_GNB UE must achieve DL connectivity");
        NS_TEST_EXPECT_MSG_GT(
            ntnUlRx,
            1500U,
            "[1A] Network 2 (NTN) REGENERATIVE_FULL_GNB UE must achieve UL connectivity");
    }

    /**
     * @brief Sub-test 1B: Multi-constellation coexistence with two independent
     *        REGENERATIVE_FULL_GNB NrNtnHelper networks (EPC #1 and EPC #2). Both constellations
     *        must bind their S1-AP delay proxies to their own MME and deliver DL + UL traffic.
     */
    void RunMultiConstellationNtnTest()
    {
        std::vector<MmeAttachEvent> mme1Attaches;
        std::vector<MmeAttachEvent> mme2Attaches;

        ScopedLambdaCleanupGuard cleanup([]() {
            Simulator::Destroy();
            Config::Reset();
        });

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        auto buildConstellationNodes = [](double lonDeg) {
            NodeContainer sats;
            sats.Create(1);
            Ptr<GeocentricEcefMobilityModel> satMob = CreateObject<GeocentricEcefMobilityModel>();
            satMob->SetGeographicPosition(Vector(0.0, lonDeg, 600000.0));
            sats.Get(0)->AggregateObject(satMob);

            NodeContainer ues;
            ues.Create(1);
            Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
            ueMob->SetGeographicPosition(Vector(0.0, lonDeg, 0.0));
            ues.Get(0)->AggregateObject(ueMob);

            NodeContainer gws;
            gws.Create(1);
            Ptr<GeocentricEcefMobilityModel> gwMob = CreateObject<GeocentricEcefMobilityModel>();
            gwMob->SetGeographicPosition(Vector(0.0, lonDeg, 0.0));
            gws.Get(0)->AggregateObject(gwMob);

            return std::make_tuple(sats, ues, gws);
        };

        auto [sat1, ue1, gw1] = buildConstellationNodes(0.0);
        auto [sat2, ue2, gw2] = buildConstellationNodes(40.0);

        Config::SetDefault("ns3::NrNoBackhaulEpcHelper::UeIpv4Network",
                           Ipv4AddressValue("7.0.0.0"));
        Ptr<NrNtnHelper> helper1 = CreateObject<NrNtnHelper>();
        helper1->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper1->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper1->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper1->SetExtraLinkMarginDb(10.0);
        helper1->SetUseIdealRrc(false);
        NrNtnScenarioResult res1 = helper1->InstallScenario(sat1, ue1, gw1, true);

        Config::SetDefault("ns3::NrNoBackhaulEpcHelper::UeIpv4Network",
                           Ipv4AddressValue("8.0.0.0"));
        Ptr<NrNtnHelper> helper2 = CreateObject<NrNtnHelper>();
        helper2->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper2->SetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        helper2->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper2->SetExtraLinkMarginDb(10.0);
        helper2->SetUseIdealRrc(false);
        NrNtnScenarioResult res2 = helper2->InstallScenario(sat2, ue2, gw2, true);
        Config::SetDefault("ns3::NrNoBackhaulEpcHelper::UeIpv4Network",
                           Ipv4AddressValue("7.0.0.0"));

        Ptr<NrEpcMmeApplication> mme1 = res1.epcHelper->GetMmeApplication();
        Ptr<NrEpcMmeApplication> mme2 = res2.epcHelper->GetMmeApplication();
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res1.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb2 = DynamicCast<NrGnbNetDevice>(res2.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev1 = DynamicCast<NrUeNetDevice>(res1.ueDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev2 = DynamicCast<NrUeNetDevice>(res2.ueDevs.Get(0));

        NS_TEST_ASSERT_MSG_NE(mme1, nullptr, "[1B] Constellation 1 MME must exist");
        NS_TEST_ASSERT_MSG_NE(mme2, nullptr, "[1B] Constellation 2 MME must exist");
        NS_TEST_ASSERT_MSG_NE(mme1, mme2, "[1B] Constellations must have distinct MMEs");
        NS_TEST_ASSERT_MSG_EQ(res1.s1apProxies.size(),
                              1U,
                              "[1B] Constellation 1 must install 1 S1-AP delay proxy");
        NS_TEST_ASSERT_MSG_EQ(res2.s1apProxies.size(),
                              1U,
                              "[1B] Constellation 2 must install 1 S1-AP delay proxy");
        NS_TEST_ASSERT_MSG_EQ(gnb1->GetCellId(), 1U, "[1B] Constellation 1 gNB has cellId 1");
        NS_TEST_ASSERT_MSG_EQ(gnb2->GetCellId(), 1U, "[1B] Constellation 2 gNB has cellId 1");

        mme1->TraceConnectWithoutContext("Attach",
                                         MakeBoundCallback(&RecordMmeAttachEvent, &mme1Attaches));
        mme2->TraceConnectWithoutContext("Attach",
                                         MakeBoundCallback(&RecordMmeAttachEvent, &mme2Attaches));

        constexpr uint16_t kC1DlPort = 9621;
        constexpr uint16_t kC1UlPort = 9622;
        constexpr uint16_t kC2DlPort = 9631;
        constexpr uint16_t kC2UlPort = 9632;

        PacketSinkHelper c1DlSinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), kC1DlPort));
        PacketSinkHelper c1UlSinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), kC1UlPort));
        PacketSinkHelper c2DlSinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), kC2DlPort));
        PacketSinkHelper c2UlSinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), kC2UlPort));

        ApplicationContainer c1DlSink = c1DlSinkHelper.Install(ue1.Get(0));
        ApplicationContainer c1UlSink = c1UlSinkHelper.Install(res1.remoteHost);
        ApplicationContainer c2DlSink = c2DlSinkHelper.Install(ue2.Get(0));
        ApplicationContainer c2UlSink = c2UlSinkHelper.Install(res2.remoteHost);
        for (auto* apps : {&c1DlSink, &c1UlSink, &c2DlSink, &c2UlSink})
        {
            apps->Start(Seconds(0.05));
            apps->Stop(Seconds(0.95));
        }

        auto installClient = [](Ptr<Node> src, Ipv4Address dstAddr, uint16_t port) {
            UdpClientHelper client(dstAddr, port);
            client.SetAttribute("MaxPackets", UintegerValue(30));
            client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            client.SetAttribute("PacketSize", UintegerValue(300));
            ApplicationContainer apps = client.Install(src);
            apps.Start(Seconds(0.30));
            apps.Stop(Seconds(0.85));
        };
        installClient(res1.remoteHost, res1.ueIpIfaces.GetAddress(0), kC1DlPort);
        installClient(ue1.Get(0), res1.remoteHostAddr, kC1UlPort);
        installClient(res2.remoteHost, res2.ueIpIfaces.GetAddress(0), kC2DlPort);
        installClient(ue2.Get(0), res2.remoteHostAddr, kC2UlPort);

        Simulator::Stop(Seconds(0.95));
        Simulator::Run();

        const uint64_t imsi1 = ueDev1->GetImsi();
        const uint64_t imsi2 = ueDev2->GetImsi();
        const uint64_t c1DlRx = DynamicCast<PacketSink>(c1DlSink.Get(0))->GetTotalRx();
        const uint64_t c1UlRx = DynamicCast<PacketSink>(c1UlSink.Get(0))->GetTotalRx();
        const uint64_t c2DlRx = DynamicCast<PacketSink>(c2DlSink.Get(0))->GetTotalRx();
        const uint64_t c2UlRx = DynamicCast<PacketSink>(c2UlSink.Get(0))->GetTotalRx();

        NS_TEST_EXPECT_MSG_EQ(HasMmeAttachForImsi(mme1Attaches, imsi1, gnb1->GetCellId()),
                              true,
                              "[1B] Constellation 1 MME must attach Constellation 1 UE");
        NS_TEST_EXPECT_MSG_EQ(HasMmeAttachForImsi(mme1Attaches, imsi2),
                              false,
                              "[1B] Constellation 1 MME must not attach Constellation 2 UE");
        NS_TEST_EXPECT_MSG_EQ(HasMmeAttachForImsi(mme2Attaches, imsi2, gnb2->GetCellId()),
                              true,
                              "[1B] Constellation 2 MME must attach Constellation 2 UE");
        NS_TEST_EXPECT_MSG_EQ(HasMmeAttachForImsi(mme2Attaches, imsi1),
                              false,
                              "[1B] Constellation 2 MME must not attach Constellation 1 UE");
        NS_TEST_EXPECT_MSG_GT(
            res1.s1apProxies[0]->GetUplinkS1apCount(),
            0U,
            "[1B] Constellation 1 S1-AP proxy must forward UL messages to MME 1");
        NS_TEST_EXPECT_MSG_GT(
            res1.s1apProxies[0]->GetDownlinkS1apCount(),
            0U,
            "[1B] Constellation 1 S1-AP proxy must still receive DL responses from MME 1 "
            "(m_gnbInfoMap[1] must not be overwritten by Constellation 2)");
        NS_TEST_EXPECT_MSG_GT(
            res2.s1apProxies[0]->GetUplinkS1apCount(),
            0U,
            "[1B] Constellation 2 S1-AP proxy must forward UL messages to MME 2");
        NS_TEST_EXPECT_MSG_GT(
            res2.s1apProxies[0]->GetDownlinkS1apCount(),
            0U,
            "[1B] Constellation 2 S1-AP proxy must receive DL responses from MME 2");
        NS_TEST_EXPECT_MSG_GT(c1DlRx,
                              1500U,
                              "[1B] Constellation 1 UE must preserve DL connectivity");
        NS_TEST_EXPECT_MSG_GT(c1UlRx,
                              1500U,
                              "[1B] Constellation 1 UE must preserve UL connectivity");
        NS_TEST_EXPECT_MSG_GT(c2DlRx,
                              1500U,
                              "[1B] Constellation 2 UE must achieve DL connectivity");
        NS_TEST_EXPECT_MSG_GT(c2UlRx,
                              1500U,
                              "[1B] Constellation 2 UE must achieve UL connectivity");
    }

    /**
     * @brief Run a 2-satellite, 2-UE Ka-band VSAT constellation at @p satSeparationDeg longitude
     *        spacing, asserting per-satellite boresight accuracy on both DL and UL CCs as well as
     *        live bidirectional DL and UL UDP delivery for both UEs.
     *
     * @param tag Diagnostic prefix for test assertions.
     * @param satSeparationDeg Longitude separation [deg] between Sat 0 / UE 0 and Sat 1 / UE 1.
     * @param expectMutualVisibility True if each UE must also be visible (>= 10 deg elev) to the
     *        non-serving satellite.
     */
    void RunTwoSatKaBandConstellationTest(const std::string& tag,
                                          double satSeparationDeg,
                                          bool expectMutualVisibility)
    {
        ScopedLambdaCleanupGuard cleanup([]() {
            Simulator::Destroy();
            Config::Reset();
        });

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> sat0Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(0)->AggregateObject(sat0Mob);

        Ptr<GeocentricEcefMobilityModel> sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
        sat1Mob->SetGeographicPosition(Vector(0.0, satSeparationDeg, 600000.0));
        satNodes.Get(1)->AggregateObject(sat1Mob);

        NodeContainer ueNodes;
        ueNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> ue0Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(ue0Mob);

        Ptr<GeocentricEcefMobilityModel> ue1Mob = CreateObject<GeocentricEcefMobilityModel>();
        ue1Mob->SetGeographicPosition(Vector(0.0, satSeparationDeg, 0.0));
        ueNodes.Get(1)->AggregateObject(ue1Mob);

        NodeContainer gwNodes;
        gwNodes.Create(2);
        Ptr<GeocentricEcefMobilityModel> gw0Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        gwNodes.Get(0)->AggregateObject(gw0Mob);

        Ptr<GeocentricEcefMobilityModel> gw1Mob = CreateObject<GeocentricEcefMobilityModel>();
        gw1Mob->SetGeographicPosition(Vector(0.0, satSeparationDeg, 0.0));
        gwNodes.Get(1)->AggregateObject(gw1Mob);

        const Vector ue0Ecef = aerospace::GetEcefPosition(ue0Mob);
        const Vector ue1Ecef = aerospace::GetEcefPosition(ue1Mob);
        const Vector sat0Ecef = aerospace::GetEcefPosition(sat0Mob);
        const Vector sat1Ecef = aerospace::GetEcefPosition(sat1Mob);
        const double crossElDeg =
            AerospaceSatelliteAttitude::ComputeElevationAngleDeg(ue0Ecef, sat1Ecef);
        if (expectMutualVisibility)
        {
            NS_TEST_ASSERT_MSG_GT(
                crossElDeg,
                15.0,
                tag << " Overlapping constellation requires both UEs mutually visible (>15 deg)");
        }
        else
        {
            NS_TEST_ASSERT_MSG_LT(
                crossElDeg,
                0.0,
                tag << " Horizon-separated constellation requires cross-satellite elev < 0 deg");
        }

        // Verify the global centroid would indeed cause large off-boresight pointing loss
        const Vector globalCentroid(0.5 * (ue0Ecef.x + ue1Ecef.x),
                                    0.5 * (ue0Ecef.y + ue1Ecef.y),
                                    0.5 * (ue0Ecef.z + ue1Ecef.z));
        const Vector toGlobalCentroid(globalCentroid.x - sat0Ecef.x,
                                      globalCentroid.y - sat0Ecef.y,
                                      globalCentroid.z - sat0Ecef.z);
        const double globalCentroidErrDeg =
            AerospaceSatelliteAttitude::ComputeOffBoresightAngleRad(sat0Ecef,
                                                                    toGlobalCentroid,
                                                                    ue0Ecef) *
            (180.0 / M_PI);
        NS_TEST_ASSERT_MSG_GT(
            globalCentroidErrDeg,
            40.0,
            tag << " Geometry must expose >40 deg off-boresight error under global ueCentroid");

        Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
        helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
        helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_LEO);
        helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
        helper->SetExtraLinkMarginDb(0.0);
        helper->SetUseIdealRrc(false);
        helper->SetAntennaTrackingInterval(MilliSeconds(100));

        NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);

        Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
        Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
        NS_TEST_ASSERT_MSG_NE(gnb0, nullptr, tag << " Sat 0 gNB must exist");
        NS_TEST_ASSERT_MSG_NE(gnb1, nullptr, tag << " Sat 1 gNB must exist");
        NS_TEST_ASSERT_MSG_EQ(gnb0->GetCcMapSize(), 2U, tag << " Sat 0 must have DL+UL CCs");
        NS_TEST_ASSERT_MSG_EQ(gnb1->GetCcMapSize(), 2U, tag << " Sat 1 must have DL+UL CCs");

        // Verify immediate per-satellite boresight pointing at t = 0 on both DL (CC 0) & UL (CC 1)
        for (uint32_t cc = 0; cc < 2U; ++cc)
        {
            const double err0 = ComputeGnbOffBoresightDeg(gnb0, cc, ue0Ecef);
            const double err1 = ComputeGnbOffBoresightDeg(gnb1, cc, ue1Ecef);
            NS_TEST_EXPECT_MSG_LT(err0,
                                  1.0,
                                  tag << " t=0 Sat 0 CC " << cc
                                      << " must point toward its served UE 0 (<1 deg, got "
                                      << err0 << " deg)");
            NS_TEST_EXPECT_MSG_LT(err1,
                                  1.0,
                                  tag << " t=0 Sat 1 CC " << cc
                                      << " must point toward its served UE 1 (<1 deg, got "
                                      << err1 << " deg)");
        }

        // Bidirectional Ka-band DL + UL UDP traffic for both UE 0 and UE 1
        constexpr uint16_t kUe0DlPort = 9640;
        constexpr uint16_t kUe1DlPort = 9641;
        constexpr uint16_t kUe0UlPort = 9642;
        constexpr uint16_t kUe1UlPort = 9643;

        PacketSinkHelper dl0SinkHelper("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), kUe0DlPort));
        PacketSinkHelper dl1SinkHelper("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), kUe1DlPort));
        PacketSinkHelper ul0SinkHelper("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), kUe0UlPort));
        PacketSinkHelper ul1SinkHelper("ns3::UdpSocketFactory",
                                       InetSocketAddress(Ipv4Address::GetAny(), kUe1UlPort));

        ApplicationContainer dl0Sink = dl0SinkHelper.Install(ueNodes.Get(0));
        ApplicationContainer dl1Sink = dl1SinkHelper.Install(ueNodes.Get(1));
        ApplicationContainer ul0Sink = ul0SinkHelper.Install(res.remoteHost);
        ApplicationContainer ul1Sink = ul1SinkHelper.Install(res.remoteHost);
        for (auto* apps : {&dl0Sink, &dl1Sink, &ul0Sink, &ul1Sink})
        {
            apps->Start(Seconds(0.05));
            apps->Stop(Seconds(0.95));
        }

        auto installClient = [](Ptr<Node> src, Ipv4Address dstAddr, uint16_t port) {
            UdpClientHelper client(dstAddr, port);
            client.SetAttribute("MaxPackets", UintegerValue(30));
            client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
            client.SetAttribute("PacketSize", UintegerValue(300));
            ApplicationContainer apps = client.Install(src);
            apps.Start(Seconds(0.30));
            apps.Stop(Seconds(0.80));
        };
        installClient(res.remoteHost, res.ueIpIfaces.GetAddress(0), kUe0DlPort);
        installClient(res.remoteHost, res.ueIpIfaces.GetAddress(1), kUe1DlPort);
        installClient(ueNodes.Get(0), res.remoteHostAddr, kUe0UlPort);
        installClient(ueNodes.Get(1), res.remoteHostAddr, kUe1UlPort);

        Simulator::Stop(Seconds(0.95));
        Simulator::Run();

        // Verify boresight pointing remains locked per-satellite after periodic tracking ticks
        for (uint32_t cc = 0; cc < 2U; ++cc)
        {
            const double err0 = ComputeGnbOffBoresightDeg(gnb0, cc, ue0Ecef);
            const double err1 = ComputeGnbOffBoresightDeg(gnb1, cc, ue1Ecef);
            NS_TEST_EXPECT_MSG_LT(err0,
                                  1.0,
                                  tag << " Post-tracking Sat 0 CC " << cc
                                      << " must stay aimed at served UE 0 (<1 deg, got " << err0
                                      << " deg)");
            NS_TEST_EXPECT_MSG_LT(err1,
                                  1.0,
                                  tag << " Post-tracking Sat 1 CC " << cc
                                      << " must stay aimed at served UE 1 (<1 deg, got " << err1
                                      << " deg)");
        }

        const uint64_t ue0DlRx = DynamicCast<PacketSink>(dl0Sink.Get(0))->GetTotalRx();
        const uint64_t ue1DlRx = DynamicCast<PacketSink>(dl1Sink.Get(0))->GetTotalRx();
        const uint64_t ue0UlRx = DynamicCast<PacketSink>(ul0Sink.Get(0))->GetTotalRx();
        const uint64_t ue1UlRx = DynamicCast<PacketSink>(ul1Sink.Get(0))->GetTotalRx();

        NS_TEST_EXPECT_MSG_GT(
            ue0DlRx,
            1500U,
            tag << " Ka-band Sat 0 must deliver live DL traffic to UE 0 without sidelobe blackout");
        NS_TEST_EXPECT_MSG_GT(
            ue0UlRx,
            1500U,
            tag << " Ka-band Sat 0 must receive live UL traffic from UE 0 without sidelobe "
                   "blackout");
        NS_TEST_EXPECT_MSG_GT(
            ue1DlRx,
            1500U,
            tag << " Ka-band Sat 1 must deliver live DL traffic to UE 1 without sidelobe blackout");
        NS_TEST_EXPECT_MSG_GT(
            ue1UlRx,
            1500U,
            tag << " Ka-band Sat 1 must receive live UL traffic from UE 1 without sidelobe "
                   "blackout");
    }

    /**
     * @brief Sub-test 2C: Verify pre-attach (attachUes = false) pointing, multi-UE per-satellite
     *        centroiding, idle-satellite visible-UE fallback, and periodic dynamic re-tracking.
     */
    void RunMultiUeFallbackAndDynamicTrackingTest()
    {
        // Part i: Pre-attach (attachUes = false, servingCellId == 0) overlapping 2-sat setup
        {
            ScopedLambdaCleanupGuard cleanup([]() {
                Simulator::Destroy();
                Config::Reset();
            });

            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(2);
            Ptr<GeocentricEcefMobilityModel> sat0Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
            satNodes.Get(0)->AggregateObject(sat0Mob);
            Ptr<GeocentricEcefMobilityModel> sat1Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            sat1Mob->SetGeographicPosition(Vector(0.0, 11.0, 600000.0));
            satNodes.Get(1)->AggregateObject(sat1Mob);

            NodeContainer ueNodes;
            ueNodes.Create(2);
            Ptr<GeocentricEcefMobilityModel> ue0Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            ue0Mob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
            ueNodes.Get(0)->AggregateObject(ue0Mob);
            Ptr<GeocentricEcefMobilityModel> ue1Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            ue1Mob->SetGeographicPosition(Vector(0.0, 11.0, 0.0));
            ueNodes.Get(1)->AggregateObject(ue1Mob);

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_LEO);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);

            NrNtnScenarioResult res =
                helper->InstallScenario(satNodes, ueNodes, NodeContainer(), false);
            Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
            const Vector ue0Ecef = aerospace::GetEcefPosition(ue0Mob);
            const Vector ue1Ecef = aerospace::GetEcefPosition(ue1Mob);

            for (uint32_t cc = 0; cc < 2U; ++cc)
            {
                NS_TEST_EXPECT_MSG_LT(
                    ComputeGnbOffBoresightDeg(gnb0, cc, ue0Ecef),
                    1.0,
                    "[2C-i] Pre-attach Sat 0 CC " << cc
                                                  << " must point toward highest-elevation UE 0");
                NS_TEST_EXPECT_MSG_LT(
                    ComputeGnbOffBoresightDeg(gnb1, cc, ue1Ecef),
                    1.0,
                    "[2C-i] Pre-attach Sat 1 CC " << cc
                                                  << " must point toward highest-elevation UE 1");
            }
        }

        // Part ii: 3-sat, 3-UE multi-UE centroid + idle-sat visible-UE fallback + dynamic tracking
        {
            ScopedLambdaCleanupGuard cleanup([]() {
                Simulator::Destroy();
                Config::Reset();
            });

            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            NodeContainer satNodes;
            satNodes.Create(3);
            Ptr<GeocentricEcefMobilityModel> sat0Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            sat0Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
            satNodes.Get(0)->AggregateObject(sat0Mob);

            Ptr<GeocentricEcefMobilityModel> sat1Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            sat1Mob->SetGeographicPosition(Vector(0.0, 26.0, 600000.0));
            satNodes.Get(1)->AggregateObject(sat1Mob);

            // Sat 2 is an idle neighbor (0 served UEs): UE 1 is visible (~28.7 deg elev),
            // whereas UE 0a/0b are below horizon (< 0 deg elev).
            Ptr<GeocentricEcefMobilityModel> sat2Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            sat2Mob->SetGeographicPosition(Vector(0.0, 34.0, 600000.0));
            satNodes.Get(2)->AggregateObject(sat2Mob);

            NodeContainer ueNodes;
            ueNodes.Create(3);
            Ptr<GeocentricEcefMobilityModel> ue0aMob =
                CreateObject<GeocentricEcefMobilityModel>();
            ue0aMob->SetGeographicPosition(Vector(0.05, 0.0, 0.0));
            ueNodes.Get(0)->AggregateObject(ue0aMob);

            Ptr<GeocentricEcefMobilityModel> ue0bMob =
                CreateObject<GeocentricEcefMobilityModel>();
            ue0bMob->SetGeographicPosition(Vector(-0.05, 0.0, 0.0));
            ueNodes.Get(1)->AggregateObject(ue0bMob);

            Ptr<GeocentricEcefMobilityModel> ue1Mob =
                CreateObject<GeocentricEcefMobilityModel>();
            ue1Mob->SetGeographicPosition(Vector(0.0, 26.0, 0.0));
            ueNodes.Get(2)->AggregateObject(ue1Mob);

            NodeContainer gwNodes;
            gwNodes.Create(3);
            const double gwLons[3] = {0.0, 26.0, 34.0};
            for (uint32_t g = 0; g < 3U; ++g)
            {
                Ptr<GeocentricEcefMobilityModel> gwMob =
                    CreateObject<GeocentricEcefMobilityModel>();
                gwMob->SetGeographicPosition(Vector(0.0, gwLons[g], 0.0));
                gwNodes.Get(g)->AggregateObject(gwMob);
            }

            Ptr<NrNtnHelper> helper = CreateObject<NrNtnHelper>();
            helper->SetOrbitPreset(NrNtnOrbitPresetId::LEO_600);
            helper->SetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_LEO);
            helper->SetPayloadType(NrNtnPayloadType::REGENERATIVE_FULL_GNB);
            helper->SetAntennaTrackingInterval(MilliSeconds(50));

            NrNtnScenarioResult res = helper->InstallScenario(satNodes, ueNodes, gwNodes, true);
            Ptr<NrGnbNetDevice> gnb0 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(0));
            Ptr<NrGnbNetDevice> gnb1 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(1));
            Ptr<NrGnbNetDevice> gnb2 = DynamicCast<NrGnbNetDevice>(res.gnbDevs.Get(2));

            const Vector ue0aEcef = aerospace::GetEcefPosition(ue0aMob);
            const Vector ue0bEcef = aerospace::GetEcefPosition(ue0bMob);
            const Vector sat0ServedCentroid(0.5 * (ue0aEcef.x + ue0bEcef.x),
                                            0.5 * (ue0aEcef.y + ue0bEcef.y),
                                            0.5 * (ue0aEcef.z + ue0bEcef.z));
            const Vector ue1InitEcef = aerospace::GetEcefPosition(ue1Mob);

            for (uint32_t cc = 0; cc < 2U; ++cc)
            {
                NS_TEST_EXPECT_MSG_LT(
                    ComputeGnbOffBoresightDeg(gnb0, cc, sat0ServedCentroid),
                    0.5,
                    "[2C-ii] t=0 Sat 0 CC " << cc
                                            << " must aim at centroid of its two served UEs");
                NS_TEST_EXPECT_MSG_LT(
                    ComputeGnbOffBoresightDeg(gnb1, cc, ue1InitEcef),
                    0.5,
                    "[2C-ii] t=0 Sat 1 CC " << cc << " must aim at its served UE 1");
                NS_TEST_EXPECT_MSG_LT(
                    ComputeGnbOffBoresightDeg(gnb2, cc, ue1InitEcef),
                    1.0,
                    "[2C-ii] t=0 idle Sat 2 CC " << cc
                                                 << " must fall back to its visible UE 1");
            }

            // Move UE 1 north by 1.5 deg (~167 km, ~15.5 deg angle shift at 600 km) while keeping
            // it served by Sat 1 (~74 deg elev) and visible to Sat 2 (~28 deg elev).
            Simulator::Schedule(MilliSeconds(120), [ue1Mob]() {
                ue1Mob->SetGeographicPosition(Vector(1.5, 26.0, 0.0));
            });

            Simulator::Stop(MilliSeconds(230));
            Simulator::Run();

            const Vector ue1MovedEcef = aerospace::GetEcefPosition(ue1Mob);
            for (uint32_t cc = 0; cc < 2U; ++cc)
            {
                NS_TEST_EXPECT_MSG_LT(
                    ComputeGnbOffBoresightDeg(gnb0, cc, sat0ServedCentroid),
                    0.5,
                    "[2C-ii] t=230ms Sat 0 CC " << cc
                                                << " must remain aimed at its served UEs "
                                                   "(unaffected by UE 1 motion)");
                NS_TEST_EXPECT_MSG_LT(
                    ComputeGnbOffBoresightDeg(gnb1, cc, ue1MovedEcef),
                    1.0,
                    "[2C-ii] t=230ms Sat 1 CC " << cc
                                                << " must dynamically re-track moved served UE 1");
                NS_TEST_EXPECT_MSG_LT(
                    ComputeGnbOffBoresightDeg(gnb2, cc, ue1MovedEcef),
                    1.0,
                    "[2C-ii] t=230ms idle Sat 2 CC " << cc
                                                     << " must dynamically re-track visible UE 1");
            }
        }
    }

    void DoRun() override
    {
        RunTnNtnCoexistenceTest();
        RunMultiConstellationNtnTest();
        RunTwoSatKaBandConstellationTest("[2A]", 26.0, false);
        RunTwoSatKaBandConstellationTest("[2B]", 11.0, true);
        RunMultiUeFallbackAndDynamicTrackingTest();
    }
};

/**
 * @ingroup tests
 * @brief Lightweight NrGnbNetDevice subclass skipping full PHY/MAC ConfigureCell() during
 *        Node::Initialize() so isolated F1-C / RRC protocol lifecycle tests can register
 *        gNB devices in NodeList without spectrum channels.
 */
class F1cLifecycleStubGnbNetDevice : public NrGnbNetDevice
{
  public:
    /**
     * @brief Get the TypeId.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::NrNtnF1cLifecycleStubGnbNetDevice")
                                .SetParent<NrGnbNetDevice>()
                                .AddConstructor<F1cLifecycleStubGnbNetDevice>();
        return tid;
    }

  protected:
    void DoInitialize() override
    {
    }
};

/**
 * @ingroup tests
 * @brief Minimal NrUeCphySapProvider stub for isolated F1-C / Ideal-Real RRC lifecycle tests.
 */
class F1cLifecycleStubUeCphySapProvider : public NrUeCphySapProvider
{
  public:
    /**
     * @brief Construct stub CPHY provider tuned to @p arfcn.
     *
     * @param arfcn Carrier ARFCN owned by this UE BWP.
     */
    explicit F1cLifecycleStubUeCphySapProvider(uint32_t arfcn = 100)
        : m_arfcn(arfcn)
    {
    }

    void Reset() override
    {
    }

    void StartCellSearch(uint32_t arfcn) override
    {
        m_arfcn = arfcn;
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
 * @brief Minimal NrUeCmacSapProvider stub for isolated F1-C / Ideal-Real RRC lifecycle tests.
 */
class F1cLifecycleStubUeCmacSapProvider : public NrUeCmacSapProvider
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
 * @brief Minimal NrUeCcmRrcSapProvider stub for isolated F1-C / Ideal-Real RRC lifecycle tests.
 */
class F1cLifecycleStubUeCcmRrcSapProvider : public NrUeCcmRrcSapProvider
{
  public:
    std::vector<LcsConfig> AddLc(uint8_t lcId,
                                 NrUeCmacSapProvider::LogicalChannelConfig lcConfig,
                                 NrMacSapUser* msu) override
    {
        LcsConfig cfg{};
        cfg.componentCarrierId = 0;
        cfg.lcConfig = lcConfig;
        cfg.msu = msu;
        (void)lcId;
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
 * @brief Minimal NrMacSapProvider stub for UE RLC bearers in isolated F1-C lifecycle tests.
 */
class F1cLifecycleStubUeMacSapProvider : public NrMacSapProvider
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
 * @brief Recording NrAsSapUser spy tracking UE NAS connection success, failure, and release.
 */
class F1cLifecycleSpyAsSapUser : public NrAsSapUser
{
  public:
    void NotifyConnectionSuccessful() override
    {
        ++connectionSuccessfulCount;
    }

    void NotifyConnectionFailed() override
    {
        ++connectionFailedCount;
    }

    void NotifyConnectionReleased() override
    {
        ++connectionReleasedCount;
    }

    void DeactivateQosFlow(uint8_t) override
    {
    }

    void RecvData(Ptr<Packet>, uint8_t) override
    {
    }

    uint32_t connectionSuccessfulCount{0}; ///< Total NotifyConnectionSuccessful callbacks
    uint32_t connectionFailedCount{0};     ///< Total NotifyConnectionFailed callbacks
    uint32_t connectionReleasedCount{0};   ///< Total NotifyConnectionReleased callbacks
};

/**
 * @ingroup tests
 * @brief Recording NrUeRrcSapProvider spy capturing DL RRC messages delivered by
 *        NrGnbRrcProtocolIdeal without invoking NrUeRrc state assertions.
 */
class F1cLifecycleSpyUeRrcSapProvider : public NrUeRrcSapProvider
{
  public:
    void CompleteSetup(CompleteSetupParameters) override
    {
        ++completeSetupCount;
    }

    void RecvSystemInformation(SystemInformation) override
    {
        ++sysInfoCount;
    }

    void RecvRrcConnectionSetup(RrcConnectionSetup msg) override
    {
        ++setupCount;
        lastSetupTid = msg.rrcTransactionIdentifier;
        lastSetupTime = Simulator::Now();
    }

    void RecvRrcConnectionReconfiguration(RrcConnectionReconfiguration) override
    {
        ++reconfCount;
    }

    void RecvRrcConnectionReestablishment(RrcConnectionReestablishment msg) override
    {
        ++reestCount;
        lastReestTid = msg.rrcTransactionIdentifier;
        lastReestTime = Simulator::Now();
    }

    void RecvRrcConnectionReestablishmentReject(RrcConnectionReestablishmentReject) override
    {
        ++reestRejectCount;
        lastReestRejectTime = Simulator::Now();
    }

    void RecvRrcConnectionRelease(RrcConnectionRelease) override
    {
        ++releaseCount;
    }

    void RecvRrcConnectionReject(RrcConnectionReject msg) override
    {
        ++rejectCount;
        lastRejectWaitTime = msg.waitTime;
        lastRejectTime = Simulator::Now();
    }

    /**
     * @brief Reset all recorded DL message counts and timestamps.
     */
    void ResetCounts()
    {
        completeSetupCount = 0;
        sysInfoCount = 0;
        setupCount = 0;
        reconfCount = 0;
        reestCount = 0;
        reestRejectCount = 0;
        releaseCount = 0;
        rejectCount = 0;
        lastSetupTid = 0;
        lastReestTid = 0;
        lastRejectWaitTime = 0;
        lastSetupTime = Seconds(0);
        lastReestTime = Seconds(0);
        lastReestRejectTime = Seconds(0);
        lastRejectTime = Seconds(0);
    }

    uint32_t completeSetupCount{0};      ///< CompleteSetup calls
    uint32_t sysInfoCount{0};            ///< RecvSystemInformation calls
    uint32_t setupCount{0};              ///< RecvRrcConnectionSetup calls
    uint32_t reconfCount{0};             ///< RecvRrcConnectionReconfiguration calls
    uint32_t reestCount{0};              ///< RecvRrcConnectionReestablishment calls
    uint32_t reestRejectCount{0};        ///< RecvRrcConnectionReestablishmentReject calls
    uint32_t releaseCount{0};            ///< RecvRrcConnectionRelease calls
    uint32_t rejectCount{0};             ///< RecvRrcConnectionReject calls
    uint8_t lastSetupTid{0};             ///< Transaction ID of last RrcConnectionSetup
    uint8_t lastReestTid{0};             ///< Transaction ID of last RrcConnectionReestablishment
    uint8_t lastRejectWaitTime{0};       ///< Wait time of last RrcConnectionReject
    Time lastSetupTime{Seconds(0)};      ///< Delivery time of last RrcConnectionSetup
    Time lastReestTime{Seconds(0)};      ///< Delivery time of last RrcConnectionReestablishment
    Time lastReestRejectTime{Seconds(0)};///< Delivery time of last ReestablishmentReject
    Time lastRejectTime{Seconds(0)};     ///< Delivery time of last RrcConnectionReject
};

/**
 * @ingroup tests
 * @brief Lightweight RAII harness hosting one or two real NrGnbRrc gNBs (Ideal or Real RRC) in
 *        NodeList plus a real NrUeRrc (Ideal or Real RRC) and optional NrNtnF1CProxy /
 *        NrNtnF1SplitManager instances.
 */
struct F1cLifecycleRrcHarness
{
    static constexpr uint32_t kDefaultArfcn = 100U; ///< Default carrier ARFCN

    /**
     * @brief Per-gNB state with heap-pinned SAP spies so vector growth never invalidates pointers.
     */
    struct GnbSlot
    {
        F1MgrSpyMacSapProvider macSpy;             ///< MAC SAP spy
        F1MgrStubCmacSapProvider cmacStub;         ///< CMAC SAP stub
        F1MgrStubCphySapProvider cphyStub;         ///< CPHY SAP stub
        F1MgrSpyCcmRrcSapProvider ccmSpy{&macSpy}; ///< CCM SAP spy
        F1MgrSpyX2SapProvider x2Spy;               ///< X2 SAP stub

        uint16_t cellId{1};                           ///< Serving cell ID
        bool isIdeal{true};                           ///< True for Ideal RRC, false for Real RRC
        Ptr<Node> node;                               ///< gNB Node registered in NodeList
        Ptr<F1cLifecycleStubGnbNetDevice> gnbDev;     ///< gNB NetDevice in NodeList
        Ptr<NrGnbRrc> gnbRrc;                         ///< Real NrGnbRrc instance
        Ptr<BandwidthPartGnb> bwp;                    ///< Single BWP carrying cellId metadata
        Ptr<NrGnbRrcProtocolIdeal> protoIdeal;        ///< Aggregated Ideal protocol (if isIdeal)
        Ptr<nr::NrGnbRrcProtocolReal> protoReal;      ///< Aggregated Real protocol (if !isIdeal)
        Ptr<NrNtnF1CProxy> keptF1c;                   ///< Retained F1-C handle (Red-safe dispose)
        Ptr<NrNtnF1CProxy> secondF1c;                 ///< Optional replacement F1-C proxy
        Ptr<NrNtnF1SplitManager> f1Mgr;               ///< Optional F1 split manager

        uint32_t connEstCount{0};                     ///< gNB ConnectionEstablished trace count
        Time lastConnEstTime{Seconds(0)};             ///< Last gNB ConnectionEstablished time
        uint32_t reconfCompCount{0};                  ///< RxRrcConnectionReconfigurationCompleted
        Time lastReconfCompTime{Seconds(0)};          ///< Last ReconfigurationCompleted time
        uint32_t measReportCount{0};                  ///< gNB RecvMeasurementReport trace count
        Time lastMeasReportTime{Seconds(0)};          ///< Last RecvMeasurementReport time
        uint32_t releaseCount{0};                     ///< gNB NotifyConnectionRelease trace count
        Time lastReleaseTime{Seconds(0)};             ///< Last NotifyConnectionRelease time
    };

    // Stack-allocated UE SAP spies/stubs declared BEFORE ns-3 Ptr members.
    F1cLifecycleStubUeCphySapProvider ueCphyStub{kDefaultArfcn}; ///< UE CPHY SAP stub
    F1cLifecycleStubUeCmacSapProvider ueCmacStub;                ///< UE CMAC SAP stub
    F1cLifecycleStubUeCcmRrcSapProvider ueCcmStub;               ///< UE CCM SAP stub
    F1cLifecycleStubUeMacSapProvider ueMacStub;                  ///< UE MAC SAP stub
    F1cLifecycleSpyAsSapUser ueAsSpy;                            ///< UE AS SAP spy
    F1cLifecycleSpyUeRrcSapProvider ueSapSpy;                    ///< Primary DL UE RRC SAP spy
    F1cLifecycleSpyUeRrcSapProvider ueSapSpyAlt;                 ///< Secondary DL UE RRC SAP spy

    std::vector<std::unique_ptr<GnbSlot>> gnbs;     ///< Managed gNB slots
    Ptr<NrUeRrc> ueRrc;                             ///< Real NrUeRrc instance
    Ptr<NrUeRrcProtocolIdeal> ueProtoIdeal;         ///< Aggregated UE Ideal protocol
    Ptr<nr::UeRrcProtocolReal> ueProtoReal;         ///< Aggregated UE Real protocol
    uint32_t ueConnEstCount{0};                     ///< UE ConnectionEstablished trace count
    Time lastUeConnEstTime{Seconds(0)};             ///< Last UE ConnectionEstablished time

    /**
     * @brief Reset global ns-3 simulation and RNG state before building test objects.
     */
    void ResetEnv()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);
    }

    /**
     * @brief Create and register a gNB with cell ID @p cellId in NodeList.
     *
     * @param cellId Cell identifier to assign to both NrGnbNetDevice and BWP.
     * @param useIdealRrc True for NrGnbRrcProtocolIdeal, false for NrGnbRrcProtocolReal.
     * @return Reference to the newly created GnbSlot.
     */
    GnbSlot& AddGnb(uint16_t cellId, bool useIdealRrc)
    {
        auto slot = std::make_unique<GnbSlot>();
        slot->cellId = cellId;
        slot->isIdeal = useIdealRrc;
        slot->node = CreateObject<Node>();
        slot->gnbDev = CreateObject<F1cLifecycleStubGnbNetDevice>();
        slot->gnbDev->SetCellId(cellId);
        slot->gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                                   PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));

        slot->gnbRrc = CreateObject<NrGnbRrc>();
        slot->gnbRrc->GetNrCcmRrcSapUser()->SetNumberOfComponentCarriers(1);
        slot->gnbRrc->SetAttribute("UseRrcReestablishment", BooleanValue(true));
        slot->gnbRrc->SetAttribute("ConnectionRequestTimeoutDuration", TimeValue(MilliSeconds(500)));
        slot->gnbRrc->SetAttribute("ConnectionSetupTimeoutDuration", TimeValue(MilliSeconds(500)));
        slot->gnbRrc->SetNrGnbCmacSapProvider(&slot->cmacStub, 0);
        slot->gnbRrc->SetNrGnbCphySapProvider(&slot->cphyStub, 0);
        slot->gnbRrc->SetNrCcmRrcSapProvider(&slot->ccmSpy);
        slot->gnbRrc->SetNrMacSapProvider(&slot->macSpy);
        slot->gnbRrc->SetEpcX2SapProvider(&slot->x2Spy);

        slot->bwp = CreateObject<BandwidthPartGnb>();
        slot->bwp->SetCellId(cellId);
        slot->bwp->SetBwpId(0);
        Ptr<NrGnbPhy> phy = CreateObject<NrGnbPhy>();
        Ptr<NrGnbMac> mac = CreateObject<NrGnbMac>();
        Ptr<NrMacSchedulerTdmaRR> sched = CreateObject<NrMacSchedulerTdmaRR>();
        phy->SetPhySapUser(mac->GetPhySapUser());
        mac->SetNrMacSchedSapProvider(sched->GetMacSchedSapProvider());
        sched->SetMacSchedSapUser(mac->GetNrMacSchedSapUser());
        slot->bwp->SetPhy(phy);
        slot->bwp->SetMac(mac);
        slot->bwp->SetNrMacScheduler(sched);
        std::map<uint8_t, Ptr<BandwidthPartGnb>> ccMap;
        ccMap[0] = slot->bwp;
        slot->gnbRrc->ConfigureCarriers(ccMap);

        if (useIdealRrc)
        {
            slot->protoIdeal = CreateObject<NrGnbRrcProtocolIdeal>();
            slot->protoIdeal->SetNrGnbRrcSapProvider(slot->gnbRrc->GetNrGnbRrcSapProvider());
            slot->gnbRrc->SetNrGnbRrcSapUser(slot->protoIdeal->GetNrGnbRrcSapUser());
            slot->gnbRrc->AggregateObject(slot->protoIdeal);
        }
        else
        {
            slot->protoReal = CreateObject<nr::NrGnbRrcProtocolReal>();
            slot->protoReal->SetCellId(cellId);
            slot->protoReal->SetNrGnbRrcSapProvider(slot->gnbRrc->GetNrGnbRrcSapProvider());
            slot->gnbRrc->SetNrGnbRrcSapUser(slot->protoReal->GetNrGnbRrcSapUser());
            slot->gnbRrc->AggregateObject(slot->protoReal);
        }

        slot->gnbDev->SetRrc(slot->gnbRrc);
        slot->node->AddDevice(slot->gnbDev);

        GnbSlot* rawSlot = slot.get();
        slot->gnbRrc->TraceConnectWithoutContext(
            "ConnectionEstablished",
            MakeBoundCallback(
                +[](GnbSlot* s, uint64_t, uint16_t, uint16_t) {
                    ++s->connEstCount;
                    s->lastConnEstTime = Simulator::Now();
                },
                rawSlot));
        slot->gnbRrc->TraceConnectWithoutContext(
            "RxRrcConnectionReconfigurationCompleted",
            MakeBoundCallback(
                +[](GnbSlot* s, uint16_t) {
                    ++s->reconfCompCount;
                    s->lastReconfCompTime = Simulator::Now();
                },
                rawSlot));
        slot->gnbRrc->TraceConnectWithoutContext(
            "RecvMeasurementReport",
            MakeBoundCallback(
                +[](GnbSlot* s, uint64_t, uint16_t, uint16_t, NrRrcSap::MeasurementReport) {
                    ++s->measReportCount;
                    s->lastMeasReportTime = Simulator::Now();
                },
                rawSlot));
        slot->gnbRrc->TraceConnectWithoutContext(
            "NotifyConnectionRelease",
            MakeBoundCallback(
                +[](GnbSlot* s, uint64_t, uint16_t, uint16_t) {
                    ++s->releaseCount;
                    s->lastReleaseTime = Simulator::Now();
                },
                rawSlot));

        gnbs.push_back(std::move(slot));
        return *gnbs.back();
    }

    /**
     * @brief Create and wire a real NrUeRrc with NrUeRrcProtocolIdeal or UeRrcProtocolReal.
     *
     * @param useIdealRrc True for NrUeRrcProtocolIdeal, false for UeRrcProtocolReal.
     * @param useSpyUeSapProvider If true, route protocol DL callbacks into ueSapSpy instead of
     *        NrUeRrc's internal SAP provider (avoids NrUeRrc state asserts in UL-focused checks).
     * @param t300 Value for NrUeRrc::T300.
     */
    void InitUe(bool useIdealRrc, bool useSpyUeSapProvider, Time t300 = MilliSeconds(100))
    {
        ueRrc = CreateObject<NrUeRrc>();
        ueRrc->SetUseRlcSm(false);
        ueRrc->SetAttribute("T300", TimeValue(t300));
        ueRrc->GetNrCcmRrcSapUser()->SetNumberOfComponentCarriers(1);
        ueRrc->InitializeSap();
        ueRrc->SetNrCcmRrcSapProvider(&ueCcmStub);
        ueRrc->SetNrMacSapProvider(&ueMacStub);
        ueRrc->SetNrUeCphySapProvider(&ueCphyStub, 0);
        ueRrc->SetNrUeCmacSapProvider(&ueCmacStub, 0);
        ueRrc->SetAsSapUser(&ueAsSpy);
        ueRrc->SetImsi(1);

        NrUeRrcSapProvider* dlSap = useSpyUeSapProvider
                                        ? static_cast<NrUeRrcSapProvider*>(&ueSapSpy)
                                        : ueRrc->GetNrUeRrcSapProvider();

        if (useIdealRrc)
        {
            ueProtoIdeal = CreateObject<NrUeRrcProtocolIdeal>();
            ueProtoIdeal->SetUeRrc(ueRrc);
            ueProtoIdeal->SetNrUeRrcSapProvider(dlSap);
            ueRrc->SetNrUeRrcSapUser(ueProtoIdeal->GetNrUeRrcSapUser());
            ueRrc->AggregateObject(ueProtoIdeal);
        }
        else
        {
            ueProtoReal = CreateObject<nr::UeRrcProtocolReal>();
            ueProtoReal->SetUeRrc(ueRrc);
            ueProtoReal->SetNrUeRrcSapProvider(dlSap);
            ueRrc->SetNrUeRrcSapUser(ueProtoReal->GetNrUeRrcSapUser());
            ueRrc->AggregateObject(ueProtoReal);
        }

        ueRrc->InitializeSrb0();
        ueRrc->TraceConnectWithoutContext(
            "ConnectionEstablished",
            MakeBoundCallback(
                +[](uint32_t* cnt, Time* tOut, uint64_t, uint16_t, uint16_t) {
                    ++(*cnt);
                    *tOut = Simulator::Now();
                },
                &ueConnEstCount,
                &lastUeConnEstTime));
    }

    /**
     * @brief Build a valid SIB2 SystemInformation message for cell @p cellId.
     *
     * @param cellId Originating cell ID.
     * @param connEstFailCount T300 expiry retry threshold before RLF_CONNECTION_TIMEOUT.
     * @return Populated SystemInformation message.
     */
    static NrRrcSap::SystemInformation MakeSib2(uint16_t cellId, uint8_t connEstFailCount = 3)
    {
        NrRrcSap::SystemInformation si{};
        si.cellId = cellId;
        si.haveSib2 = true;
        si.sib2.freqInfo.ulCarrierFreq = kDefaultArfcn;
        si.sib2.freqInfo.ulBandwidth = 25;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.preambleInfo.numberOfRaPreambles = 50;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.preambleTransMax = 10;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.raResponseWindowSize =
            10;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.txFailParam.connEstFailCount =
            connEstFailCount;
        si.sib2.radioResourceConfigCommon.pdschConfigCommon.referenceSignalPower = 20;
        return si;
    }

    /**
     * @brief Build a minimal RrcConnectionSetup message configuring SRB1.
     *
     * @param tid RRC transaction identifier.
     * @return Populated RrcConnectionSetup message.
     */
    static NrRrcSap::RrcConnectionSetup MakeSrb1Setup(uint8_t tid = 0)
    {
        NrRrcSap::RrcConnectionSetup setup{};
        setup.rrcTransactionIdentifier = tid;
        NrRrcSap::SrbToAddMod srb1{};
        srb1.srbIdentity = 1;
        srb1.logicalChannelConfig.priority = 1;
        srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
        srb1.logicalChannelConfig.prioritizedBitRateKbps = 100;
        srb1.logicalChannelConfig.bucketSizeDurationMs = 100;
        srb1.logicalChannelConfig.logicalChannelGroup = 0;
        setup.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);
        return setup;
    }

    /**
     * @brief Camp the UE on @p cellId, assign @p rnti, and optionally trigger RACH completion
     *        (which transitions to IDLE_CONNECTING and sends RrcConnectionRequest).
     *
     * @param cellId Target cell ID to camp on.
     * @param rnti Temporary C-RNTI assigned to the UE.
     * @param triggerConnReq If true, call NotifyRandomAccessSuccessful().
     * @param connEstFailCount SIB2 connEstFailCount value.
     */
    void CampAndAssignRnti(uint16_t cellId,
                           uint16_t rnti,
                           bool triggerConnReq,
                           uint8_t connEstFailCount = 3)
    {
        if (ueRrc->GetState() != NrUeRrc::IDLE_START &&
            ueRrc->GetState() != NrUeRrc::IDLE_CELL_SEARCH)
        {
            ueRrc->GetAsSapProvider()->StartCellSelection();
        }
        ueRrc->GetAsSapProvider()->ForceCampedOnGnb(cellId, kDefaultArfcn);
        ueRrc->GetAsSapProvider()->Connect();

        NrRrcSap::MasterInformationBlock mib{};
        mib.dlBandwidth = 25;
        mib.numerology = 0;
        ueRrc->GetNrUeCphySapUser(0)->RecvMasterInformationBlock(cellId, kDefaultArfcn, mib);
        ueRrc->GetNrUeRrcSapProvider()->RecvSystemInformation(MakeSib2(cellId, connEstFailCount));
        ueRrc->GetNrUeCmacSapUser(0)->SetTemporaryCellRnti(rnti);
        if (triggerConnReq)
        {
            // RecvSystemInformation schedules DoRecvSystemInformation via ScheduleNow;
            // queue RACH completion right behind it so m_state is IDLE_RANDOM_ACCESS.
            Simulator::ScheduleNow([this, rnti]() {
                ueRrc->GetNrUeCmacSapUser(0)->SetTemporaryCellRnti(rnti);
                ueRrc->GetNrUeCmacSapUser(0)->NotifyRandomAccessSuccessful();
            });
        }
    }

    /**
     * @brief Retry random access on the already-camped cell after T300 expiry with a new RNTI.
     *
     * @param cellId Currently camped cell ID.
     * @param newRnti New temporary C-RNTI allocated for the retry.
     * @param connEstFailCount SIB2 connEstFailCount value.
     */
    void RetryOnCampedCell(uint16_t cellId, uint16_t newRnti, uint8_t connEstFailCount = 3)
    {
        ueRrc->GetAsSapProvider()->Connect();
        ueRrc->GetNrUeRrcSapProvider()->RecvSystemInformation(MakeSib2(cellId, connEstFailCount));
        Simulator::ScheduleNow([this, newRnti]() {
            ueRrc->GetNrUeCmacSapUser(0)->SetTemporaryCellRnti(newRnti);
            ueRrc->GetNrUeCmacSapUser(0)->NotifyRandomAccessSuccessful();
        });
    }

    /**
     * @brief Dispose all ns-3 objects and destroy Simulator state cleanly before stack spies
     *        unwind.
     */
    ~F1cLifecycleRrcHarness()
    {
        for (auto& slot : gnbs)
        {
            if (slot->f1Mgr)
            {
                slot->f1Mgr->Dispose();
                slot->f1Mgr = nullptr;
            }
            if (slot->secondF1c)
            {
                slot->secondF1c->Dispose();
                slot->secondF1c = nullptr;
            }
            if (slot->keptF1c)
            {
                slot->keptF1c->Dispose();
                slot->keptF1c = nullptr;
            }
        }
        if (ueProtoIdeal)
        {
            ueProtoIdeal->SetNrUeRrcSapProvider(nullptr);
            ueProtoIdeal->SetUeRrc(nullptr);
            ueProtoIdeal = nullptr;
        }
        if (ueProtoReal)
        {
            ueProtoReal->SetNrUeRrcSapProvider(nullptr);
            ueProtoReal->SetUeRrc(nullptr);
            ueProtoReal = nullptr;
        }
        if (ueRrc)
        {
            ueRrc->SetNrUeRrcSapUser(nullptr);
            ueRrc->SetAsSapUser(nullptr);
            ueRrc->SetNrCcmRrcSapProvider(nullptr);
            ueRrc->SetNrMacSapProvider(nullptr);
            ueRrc->SetNrUeCphySapProvider(nullptr, 0);
            ueRrc->SetNrUeCmacSapProvider(nullptr, 0);
            ueRrc->Dispose();
            ueRrc = nullptr;
        }
        for (auto& slot : gnbs)
        {
            if (slot->protoIdeal)
            {
                slot->protoIdeal->SetNrGnbRrcSapProvider(nullptr);
                slot->protoIdeal = nullptr;
            }
            if (slot->protoReal)
            {
                slot->protoReal->SetNrGnbRrcSapProvider(nullptr);
                slot->protoReal = nullptr;
            }
            if (slot->gnbRrc)
            {
                slot->gnbRrc->SetNrGnbRrcSapUser(nullptr);
                slot->gnbRrc->SetNrMacSapProvider(nullptr);
                slot->gnbRrc->SetNrCcmRrcSapProvider(nullptr);
                slot->gnbRrc->SetS1SapProvider(nullptr);
                slot->gnbRrc->SetEpcX2SapProvider(nullptr);
                slot->gnbRrc->SetNrGnbCmacSapProvider(nullptr, 0);
                slot->gnbRrc->SetNrGnbCphySapProvider(nullptr, 0);
            }
            if (slot->bwp)
            {
                if (auto sched = slot->bwp->GetScheduler())
                {
                    sched->Dispose();
                }
                if (auto phy = slot->bwp->GetPhy())
                {
                    phy->Dispose();
                }
                if (auto mac = slot->bwp->GetMac())
                {
                    mac->Dispose();
                }
                slot->bwp->Dispose();
                slot->bwp = nullptr;
            }
            if (slot->gnbDev)
            {
                slot->gnbDev->Dispose();
                slot->gnbDev = nullptr;
            }
            slot->gnbRrc = nullptr;
            slot->node = nullptr;
        }
        gnbs.clear();
        Simulator::Destroy();
        Config::Reset();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.473 Sec. 8.4.2 and TS 38.331 Sec. 5.3.3.4 / Sec. 5.3.3.5 lifecycle
 *        safety across NrUeRrcProtocolIdeal, UeRrcProtocolReal, NrNtnF1CProxy, and
 *        NrGnbRrcProtocolIdeal:
 *        - Part 1 (Sub-cases 1A-1D): NrUeRrcProtocolIdeal late-installed F1-C routing,
 *          post-dispose and proxy-replacement recovery, and same-timestamp Simulator::Schedule(0)
 *          raw-SAP races across all 8 UL methods in NrUeRrcProtocolIdeal and both Ideal UL
 *          methods in UeRrcProtocolReal (including ForceRadioLinkFailure).
 *        - Part 2 (Sub-cases 2A-2D): Null/map guards, send-time and delivery-time
 *          IsUeAttachedToGnb() guards across NrGnbRrcProtocolIdeal Setup, Reestablishment,
 *          ReestablishmentReject, and Reject, plus realistic 20 ms F1-C delay T300 expiry and
 *          retry scenarios on same-cell new RNTI and cross-cell identical RNTI.
 */
class NrNtnF1CProxySapUafAndIdealSetupGuardsTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNtnF1CProxySapUafAndIdealSetupGuardsTestCase()
        : TestCase("NrNtnF1CProxy UE RRC SAP lifecycle resolution and NrGnbRrcProtocolIdeal "
                   "Setup, Reject, and Reestablishment stale and null guards")
    {
    }

  private:
    /**
     * @brief Sub-case 1A: Late-installed NrNtnF1CProxy must intercept all 4 previously uncached
     *        UL RRC methods in NrUeRrcProtocolIdeal.
     */
    void RunIdealLateInstallF1cTest()
    {
        F1cLifecycleRrcHarness h;
        h.ResetEnv();
        auto& gnb = h.AddGnb(1, true);
        h.InitUe(true, true);

        const uint16_t rnti = gnb.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
        h.CampAndAssignRnti(1, rnti, false);

        // t=5 ms: Send RrcConnectionRequest BEFORE F1-C install (caches direct provider on Red).
        Simulator::Schedule(MilliSeconds(5), [&]() {
            NrRrcSap::RrcConnectionRequest req{};
            req.ueIdentity = 1;
            h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionRequest(req);
        });

        // t=15 ms: Install NrNtnF1CProxy late (15 ms one-way F1-C delay).
        NrUeManager::State stateBeforeInstall = NrUeManager::INITIAL_RANDOM_ACCESS;
        Simulator::Schedule(MilliSeconds(15), [&]() {
            stateBeforeInstall = gnb.gnbRrc->GetUeManager(rnti)->GetState();
            gnb.keptF1c = CreateObject<NrNtnF1CProxy>();
            gnb.keptF1c->SetFixedOneWayDelay(MilliSeconds(15));
            NS_TEST_ASSERT_MSG_EQ(gnb.keptF1c->Install(gnb.gnbDev),
                                  true,
                                  "[1A] Late NrNtnF1CProxy::Install must succeed");
        });

        // t=20 ms: Send RrcConnectionSetupCompleted -> must traverse F1-C (arrives CU at 35 ms).
        Simulator::Schedule(MilliSeconds(20), [&]() {
            NrRrcSap::RrcConnectionSetupCompleted msg{};
            msg.rrcTransactionIdentifier = 0;
            h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionSetupCompleted(msg);
        });

        uint64_t ulCountAfterSetupComp = 0;
        NrUeManager::State stateMidSetupComp = NrUeManager::INITIAL_RANDOM_ACCESS;
        Simulator::Schedule(MilliSeconds(25), [&]() {
            ulCountAfterSetupComp = gnb.keptF1c->GetUlF1cMessageCount();
            stateMidSetupComp = gnb.gnbRrc->GetUeManager(rnti)->GetState();
        });

        // t=50 ms: Send MeasurementReport -> must traverse F1-C (arrives CU at 65 ms).
        Simulator::Schedule(MilliSeconds(50), [&]() {
            NrRrcSap::MeasurementReport mr{};
            mr.measResults.measId = 1;
            mr.measResults.haveMeasResultNeighCells = false;
            h.ueProtoIdeal->GetNrUeRrcSapUser()->SendMeasurementReport(mr);
        });

        uint64_t ulCountAfterMeasReport = 0;
        uint32_t measCountMidFlight = 0;
        Simulator::Schedule(MilliSeconds(55), [&]() {
            ulCountAfterMeasReport = gnb.keptF1c->GetUlF1cMessageCount();
            measCountMidFlight = gnb.measReportCount;
        });

        // t=80 ms: Send RrcConnectionReestablishmentRequest -> must traverse F1-C (95 ms).
        Simulator::Schedule(MilliSeconds(80), [&]() {
            NrRrcSap::RrcConnectionReestablishmentRequest req{};
            req.ueIdentity.cRnti = rnti;
            req.ueIdentity.physCellId = 1;
            h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReestablishmentRequest(req);
        });

        uint64_t ulCountAfterReestReq = 0;
        NrUeManager::State stateMidReestReq = NrUeManager::INITIAL_RANDOM_ACCESS;
        NrUeManager::State stateAfterReestReq = NrUeManager::INITIAL_RANDOM_ACCESS;
        Simulator::Schedule(MilliSeconds(85), [&]() {
            ulCountAfterReestReq = gnb.keptF1c->GetUlF1cMessageCount();
            stateMidReestReq = gnb.gnbRrc->GetUeManager(rnti)->GetState();
        });
        Simulator::Schedule(MilliSeconds(100), [&]() {
            stateAfterReestReq = gnb.gnbRrc->GetUeManager(rnti)->GetState();
        });

        // t=120 ms: Send RrcConnectionReestablishmentComplete -> must traverse F1-C (135 ms).
        Simulator::Schedule(MilliSeconds(120), [&]() {
            NrRrcSap::RrcConnectionReestablishmentComplete comp{};
            comp.rrcTransactionIdentifier = 0;
            h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReestablishmentComplete(comp);
        });

        uint64_t ulCountAfterReestComp = 0;
        NrUeManager::State stateMidReestComp = NrUeManager::INITIAL_RANDOM_ACCESS;
        NrUeManager::State stateAfterReestComp = NrUeManager::INITIAL_RANDOM_ACCESS;
        Simulator::Schedule(MilliSeconds(125), [&]() {
            ulCountAfterReestComp = gnb.keptF1c->GetUlF1cMessageCount();
            stateMidReestComp = gnb.gnbRrc->GetUeManager(rnti)->GetState();
        });
        Simulator::Schedule(MilliSeconds(140), [&]() {
            stateAfterReestComp = gnb.gnbRrc->GetUeManager(rnti)->GetState();
        });

        Simulator::Stop(MilliSeconds(160));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(
            stateBeforeInstall,
            NrUeManager::CONNECTION_SETUP,
            "[1A] Precondition: initial RrcConnectionRequest must enter CONNECTION_SETUP");
        NS_TEST_EXPECT_MSG_EQ(
            ulCountAfterSetupComp,
            1U,
            "[1A] DoSendRrcConnectionSetupCompleted must route through late-installed F1-C");
        NS_TEST_EXPECT_MSG_EQ(
            stateMidSetupComp,
            NrUeManager::CONNECTION_SETUP,
            "[1A] RrcConnectionSetupCompleted must not bypass F1-C delay at 0 ms");
        NS_TEST_EXPECT_MSG_EQ(gnb.connEstCount,
                              1U,
                              "[1A] RrcConnectionSetupCompleted must reach gNB CU");
        NS_TEST_EXPECT_MSG_EQ(
            gnb.lastConnEstTime,
            MilliSeconds(35),
            "[1A] RrcConnectionSetupCompleted must incur 15 ms late-installed F1-C delay");

        NS_TEST_EXPECT_MSG_EQ(
            ulCountAfterMeasReport,
            2U,
            "[1A] DoSendMeasurementReport must route through late-installed F1-C");
        NS_TEST_EXPECT_MSG_EQ(measCountMidFlight,
                              0U,
                              "[1A] MeasurementReport must not bypass F1-C delay at 0 ms");
        NS_TEST_EXPECT_MSG_EQ(gnb.measReportCount, 1U, "[1A] MeasurementReport must reach gNB CU");
        NS_TEST_EXPECT_MSG_EQ(
            gnb.lastMeasReportTime,
            MilliSeconds(65),
            "[1A] MeasurementReport must incur 15 ms late-installed F1-C delay");

        NS_TEST_EXPECT_MSG_EQ(
            ulCountAfterReestReq,
            3U,
            "[1A] DoSendRrcConnectionReestablishmentRequest must route through late F1-C");
        NS_TEST_EXPECT_MSG_EQ(
            stateMidReestReq,
            NrUeManager::CONNECTED_NORMALLY,
            "[1A] RrcConnectionReestablishmentRequest must not bypass F1-C delay at 0 ms");
        NS_TEST_EXPECT_MSG_EQ(
            stateAfterReestReq,
            NrUeManager::CONNECTION_REESTABLISHMENT,
            "[1A] RrcConnectionReestablishmentRequest must reach gNB CU after 15 ms delay");

        NS_TEST_EXPECT_MSG_EQ(
            ulCountAfterReestComp,
            4U,
            "[1A] DoSendRrcConnectionReestablishmentComplete must route through late F1-C");
        NS_TEST_EXPECT_MSG_EQ(
            stateMidReestComp,
            NrUeManager::CONNECTION_REESTABLISHMENT,
            "[1A] RrcConnectionReestablishmentComplete must not bypass F1-C delay at 0 ms");
        NS_TEST_EXPECT_MSG_EQ(
            stateAfterReestComp,
            NrUeManager::CONNECTED_NORMALLY,
            "[1A] RrcConnectionReestablishmentComplete must reach gNB CU after 15 ms delay");
    }

    /**
     * @brief Sub-case 1B: After NrNtnF1SplitManager / NrNtnF1CProxy disposal (or replacement by
     *        a second proxy) while simulation continues, NrUeRrcProtocolIdeal must deliver all 4
     *        UL RRC methods through the restored live provider (or new proxy) instead of dropping
     *        into the disposed proxy or UAFing a destroyed proxy.
     */
    void RunIdealPostDisposeAndReplacementTest()
    {
        // Part i: NrNtnF1SplitManager::Dispose() restores direct NrGnbRrc (Red-safe keptF1c).
        bool postDisposePassed = false;
        {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb = h.AddGnb(1, true);
            h.InitUe(true, true);

            gnb.f1Mgr = CreateObject<NrNtnF1SplitManager>();
            gnb.f1Mgr->SetFixedOneWayDelay(MilliSeconds(15));
            NS_TEST_ASSERT_MSG_EQ(gnb.f1Mgr->Install(gnb.gnbDev),
                                  true,
                                  "[1B-i] NrNtnF1SplitManager::Install must succeed");
            gnb.keptF1c = gnb.f1Mgr->GetF1CProxy();
            NS_TEST_ASSERT_MSG_NE(gnb.keptF1c, nullptr, "[1B-i] F1-C proxy must exist");

            const uint16_t rnti = gnb.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
            h.CampAndAssignRnti(1, rnti, false);

            // t=5 ms: Initial RrcConnectionRequest caches keptF1c on unpatched code.
            Simulator::Schedule(MilliSeconds(5), [&]() {
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 1;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionRequest(req);
            });

            // t=40 ms: Dispose NrNtnF1SplitManager (restores NrGnbRrcProtocolIdeal to direct RRC).
            uint64_t ulCountAtDispose = 0;
            uint32_t refCountAfterDispose = 0;
            Simulator::Schedule(MilliSeconds(40), [&]() {
                ulCountAtDispose = gnb.keptF1c->GetUlF1cMessageCount();
                gnb.f1Mgr->Dispose();
                refCountAfterDispose = gnb.keptF1c->GetReferenceCount();
            });

            // t=50..80 ms: Send all 4 previously-uncached UL methods after F1 manager disposal.
            Simulator::Schedule(MilliSeconds(50), [&]() {
                NrRrcSap::RrcConnectionSetupCompleted msg{};
                msg.rrcTransactionIdentifier = 0;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionSetupCompleted(msg);
            });
            Simulator::Schedule(MilliSeconds(60), [&]() {
                NrRrcSap::MeasurementReport mr{};
                mr.measResults.measId = 2;
                mr.measResults.haveMeasResultNeighCells = false;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendMeasurementReport(mr);
            });
            NrUeManager::State stateAfterReestReq = NrUeManager::INITIAL_RANDOM_ACCESS;
            Simulator::Schedule(MilliSeconds(70), [&]() {
                NrRrcSap::RrcConnectionReestablishmentRequest req{};
                req.ueIdentity.cRnti = rnti;
                req.ueIdentity.physCellId = 1;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReestablishmentRequest(req);
            });
            Simulator::Schedule(MilliSeconds(75), [&]() {
                if (gnb.gnbRrc->HasUeManager(rnti))
                {
                    stateAfterReestReq = gnb.gnbRrc->GetUeManager(rnti)->GetState();
                }
            });
            NrUeManager::State stateAfterReestComp = NrUeManager::INITIAL_RANDOM_ACCESS;
            Simulator::Schedule(MilliSeconds(80), [&]() {
                NrRrcSap::RrcConnectionReestablishmentComplete comp{};
                comp.rrcTransactionIdentifier = 0;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReestablishmentComplete(comp);
            });
            Simulator::Schedule(MilliSeconds(85), [&]() {
                if (gnb.gnbRrc->HasUeManager(rnti))
                {
                    stateAfterReestComp = gnb.gnbRrc->GetUeManager(rnti)->GetState();
                }
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                refCountAfterDispose,
                1U,
                "[1B-i] Neither UE protocol nor manager may retain a refcount on disposed F1-C");
            NS_TEST_EXPECT_MSG_EQ(
                gnb.keptF1c->GetUlF1cMessageCount(),
                ulCountAtDispose,
                "[1B-i] Disposed NrNtnF1CProxy must not receive post-dispose UL calls");
            NS_TEST_EXPECT_MSG_EQ(
                gnb.connEstCount,
                1U,
                "[1B-i] DoSendRrcConnectionSetupCompleted must reach restored NrGnbRrc instead "
                "of silently dropping into disposed NrNtnF1CProxy");
            NS_TEST_EXPECT_MSG_EQ(
                gnb.measReportCount,
                1U,
                "[1B-i] DoSendMeasurementReport must reach restored NrGnbRrc instead of silently "
                "dropping into disposed NrNtnF1CProxy");
            NS_TEST_EXPECT_MSG_EQ(
                stateAfterReestReq,
                NrUeManager::CONNECTION_REESTABLISHMENT,
                "[1B-i] DoSendRrcConnectionReestablishmentRequest must reach restored NrGnbRrc");
            NS_TEST_EXPECT_MSG_EQ(
                stateAfterReestComp,
                NrUeManager::CONNECTED_NORMALLY,
                "[1B-i] DoSendRrcConnectionReestablishmentComplete must reach restored NrGnbRrc");

            postDisposePassed = (refCountAfterDispose == 1U) && (gnb.connEstCount == 1U) &&
                                (gnb.measReportCount == 1U) &&
                                (stateAfterReestReq == NrUeManager::CONNECTION_REESTABLISHMENT) &&
                                (stateAfterReestComp == NrUeManager::CONNECTED_NORMALLY);
        }

        // Part ii: Dispose first F1-C proxy and install a replacement F1-C proxy (20 ms delay).
        {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb = h.AddGnb(1, true);
            h.InitUe(true, true);

            gnb.keptF1c = CreateObject<NrNtnF1CProxy>();
            gnb.keptF1c->SetFixedOneWayDelay(MilliSeconds(10));
            NS_TEST_ASSERT_MSG_EQ(gnb.keptF1c->Install(gnb.gnbDev),
                                  true,
                                  "[1B-ii] First F1-C proxy install must succeed");

            const uint16_t rnti = gnb.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
            h.CampAndAssignRnti(1, rnti, false);

            Simulator::Schedule(MilliSeconds(5), [&]() {
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 1;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionRequest(req);
            });

            // t=30 ms: Dispose first proxy and install a replacement F1-C proxy with 20 ms delay.
            Simulator::Schedule(MilliSeconds(30), [&]() {
                gnb.keptF1c->Dispose();
                gnb.secondF1c = CreateObject<NrNtnF1CProxy>();
                gnb.secondF1c->SetFixedOneWayDelay(MilliSeconds(20));
                NS_TEST_ASSERT_MSG_EQ(gnb.secondF1c->Install(gnb.gnbDev),
                                      true,
                                      "[1B-ii] Replacement F1-C proxy install must succeed");
            });

            Simulator::Schedule(MilliSeconds(40), [&]() {
                NrRrcSap::RrcConnectionSetupCompleted msg{};
                msg.rrcTransactionIdentifier = 0;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionSetupCompleted(msg);
            });
            Simulator::Schedule(MilliSeconds(70), [&]() {
                NrRrcSap::MeasurementReport mr{};
                mr.measResults.measId = 3;
                mr.measResults.haveMeasResultNeighCells = false;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendMeasurementReport(mr);
            });
            Simulator::Schedule(MilliSeconds(100), [&]() {
                NrRrcSap::RrcConnectionReestablishmentRequest req{};
                req.ueIdentity.cRnti = rnti;
                req.ueIdentity.physCellId = 1;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReestablishmentRequest(req);
            });
            Simulator::Schedule(MilliSeconds(130), [&]() {
                NrRrcSap::RrcConnectionReestablishmentComplete comp{};
                comp.rrcTransactionIdentifier = 0;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReestablishmentComplete(comp);
            });

            Simulator::Stop(MilliSeconds(170));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                gnb.secondF1c->GetUlF1cMessageCount(),
                4U,
                "[1B-ii] All 4 UL RRC methods must traverse replacement F1-C proxy");
            NS_TEST_EXPECT_MSG_EQ(
                gnb.lastConnEstTime,
                MilliSeconds(60),
                "[1B-ii] SetupCompleted must incur replacement proxy 20 ms delay (40 + 20 ms)");
            NS_TEST_EXPECT_MSG_EQ(
                gnb.lastMeasReportTime,
                MilliSeconds(90),
                "[1B-ii] MeasurementReport must incur replacement proxy 20 ms delay (70 + 20 ms)");
            const NrUeManager::State finalState =
                gnb.gnbRrc->HasUeManager(rnti) ? gnb.gnbRrc->GetUeManager(rnti)->GetState()
                                               : NrUeManager::INITIAL_RANDOM_ACCESS;
            NS_TEST_EXPECT_MSG_EQ(
                finalState,
                NrUeManager::CONNECTED_NORMALLY,
                "[1B-ii] Reestablishment Request/Complete must complete via replacement proxy");
        }

        // Part iii: Actual destruction (~NrNtnF1CProxy freeing heap memory with zero retained Ptr).
        // Executed only after Part i passes so TDD Red exits cleanly without heap-UAF SIGSEGV.
        if (postDisposePassed)
        {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb = h.AddGnb(1, true);
            h.InitUe(true, true);

            gnb.f1Mgr = CreateObject<NrNtnF1SplitManager>();
            gnb.f1Mgr->SetFixedOneWayDelay(MilliSeconds(10));
            NS_TEST_ASSERT_MSG_EQ(gnb.f1Mgr->Install(gnb.gnbDev),
                                  true,
                                  "[1B-iii] Manager install must succeed");

            const uint16_t rnti = gnb.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
            h.CampAndAssignRnti(1, rnti, false);

            Simulator::Schedule(MilliSeconds(5), [&]() {
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 1;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionRequest(req);
            });
            // Destroy manager and F1-C proxy completely (refcount drops to 0, heap freed).
            Simulator::Schedule(MilliSeconds(30), [&]() {
                gnb.f1Mgr->Dispose();
                gnb.f1Mgr = nullptr;
            });
            Simulator::Schedule(MilliSeconds(40), [&]() {
                NrRrcSap::RrcConnectionSetupCompleted msg{};
                msg.rrcTransactionIdentifier = 0;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionSetupCompleted(msg);
            });
            Simulator::Schedule(MilliSeconds(50), [&]() {
                NrRrcSap::MeasurementReport mr{};
                mr.measResults.measId = 4;
                mr.measResults.haveMeasResultNeighCells = false;
                h.ueProtoIdeal->GetNrUeRrcSapUser()->SendMeasurementReport(mr);
            });

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(gnb.connEstCount,
                                  1U,
                                  "[1B-iii] SetupCompleted after full proxy destruction must reach "
                                  "restored NrGnbRrc without UAF");
            NS_TEST_EXPECT_MSG_EQ(gnb.measReportCount,
                                  1U,
                                  "[1B-iii] MeasurementReport after full proxy destruction must "
                                  "reach restored NrGnbRrc without UAF");
        }
    }

    /**
     * @brief Sub-case 1C: Same-timestamp Simulator::Schedule(0, ...) raw-SAP race across all 8
     *        UL methods of NrUeRrcProtocolIdeal when NrNtnF1CProxy::Dispose() runs immediately
     *        after Send*() before the 0-delay delivery event executes.
     */
    void RunIdealSameTimestampScheduledRawSapRaceTest()
    {
        enum class IdealUlOp : uint8_t
        {
            CONN_REQ,
            SETUP_COMP,
            RECONF_COMP,
            REEST_REQ,
            REEST_COMP,
            MEAS_REPORT,
            BWP_SWITCH,
            UE_CTX_REMOVE,
            FORCE_RLF_REMOVE
        };

        auto runSingleOp = [this](IdealUlOp op, const std::string& label, bool destroyProxy) -> bool {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb = h.AddGnb(1, true);
            const bool useSpyUeSap = (op != IdealUlOp::FORCE_RLF_REMOVE);
            h.InitUe(true, useSpyUeSap);

            const uint16_t rnti = gnb.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();

            if (op == IdealUlOp::FORCE_RLF_REMOVE)
            {
                // Run normal Ideal RRC handshake at t=0 so both UE and gNB reach CONNECTED_NORMALLY.
                h.CampAndAssignRnti(1, rnti, true);
            }
            else
            {
                h.CampAndAssignRnti(1, rnti, false);
                // Bind UE SAP spy on NrGnbRrcProtocolIdeal so precondition gNB responses
                // (SendRrcConnectionSetup / SendRrcConnectionReestablishment) never hit null SAP.
                gnb.protoIdeal->SetUeRrcSapProvider(rnti, &h.ueSapSpy);
                gnb.protoIdeal->SetUeRrc(rnti, h.ueRrc);

                // Advance gNB state to the precondition required by each UL operation before
                // installing F1-C so the test isolates the target Send*() + same-timestamp Dispose().
                if (op != IdealUlOp::CONN_REQ)
                {
                    NrRrcSap::RrcConnectionRequest req{};
                    req.ueIdentity = 1;
                    gnb.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);
                }
                if (op != IdealUlOp::CONN_REQ && op != IdealUlOp::SETUP_COMP)
                {
                    NrRrcSap::RrcConnectionSetupCompleted setupComp{};
                    setupComp.rrcTransactionIdentifier = 0;
                    gnb.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(
                        rnti,
                        setupComp);
                }
                if (op == IdealUlOp::REEST_COMP)
                {
                    NrRrcSap::RrcConnectionReestablishmentRequest reestReq{};
                    reestReq.ueIdentity.cRnti = rnti;
                    reestReq.ueIdentity.physCellId = 1;
                    gnb.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReestablishmentRequest(
                        rnti,
                        reestReq);
                }
            }

            // Flush any precondition 0-delay events before arming the race at t=20 ms.
            Simulator::Schedule(MilliSeconds(10), [&]() {
                // Re-sync gNB counters after precondition setup.
                gnb.connEstCount = 0;
                gnb.reconfCompCount = 0;
                gnb.measReportCount = 0;
                gnb.releaseCount = 0;

                gnb.keptF1c = CreateObject<NrNtnF1CProxy>();
                gnb.keptF1c->SetFixedOneWayDelay(MilliSeconds(20));
                NS_TEST_ASSERT_MSG_EQ(gnb.keptF1c->Install(gnb.gnbDev),
                                      true,
                                      label + " F1-C install must succeed");
                // Prime NrUeRrcProtocolIdeal's cached pointer with keptF1c via SetGnbRrcSapProvider
                // on operations that do not call it themselves (tests both cache and Schedule(0)).
                if (op == IdealUlOp::SETUP_COMP || op == IdealUlOp::REEST_REQ ||
                    op == IdealUlOp::REEST_COMP || op == IdealUlOp::MEAS_REPORT)
                {
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendIdealBwpSwitchIndication(rnti, 0);
                }
            });

            uint64_t ulCountBeforeRace = 0;
            uint32_t refCountAfterDispose = 0;
            Simulator::Schedule(MilliSeconds(20), [&]() {
                ulCountBeforeRace = gnb.keptF1c->GetUlF1cMessageCount();

                switch (op)
                {
                case IdealUlOp::CONN_REQ: {
                    NrRrcSap::RrcConnectionRequest req{};
                    req.ueIdentity = 1;
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionRequest(req);
                }
                break;
                case IdealUlOp::SETUP_COMP: {
                    NrRrcSap::RrcConnectionSetupCompleted msg{};
                    msg.rrcTransactionIdentifier = 0;
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionSetupCompleted(msg);
                }
                break;
                case IdealUlOp::RECONF_COMP: {
                    NrRrcSap::RrcConnectionReconfigurationCompleted msg{};
                    msg.rrcTransactionIdentifier = 0;
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReconfigurationCompleted(
                        msg);
                }
                break;
                case IdealUlOp::REEST_REQ: {
                    NrRrcSap::RrcConnectionReestablishmentRequest msg{};
                    msg.ueIdentity.cRnti = rnti;
                    msg.ueIdentity.physCellId = 1;
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReestablishmentRequest(
                        msg);
                }
                break;
                case IdealUlOp::REEST_COMP: {
                    NrRrcSap::RrcConnectionReestablishmentComplete msg{};
                    msg.rrcTransactionIdentifier = 0;
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendRrcConnectionReestablishmentComplete(
                        msg);
                }
                break;
                case IdealUlOp::MEAS_REPORT: {
                    NrRrcSap::MeasurementReport mr{};
                    mr.measResults.measId = 5;
                    mr.measResults.haveMeasResultNeighCells = false;
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendMeasurementReport(mr);
                }
                break;
                case IdealUlOp::BWP_SWITCH:
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendIdealBwpSwitchIndication(rnti, 1);
                    break;
                case IdealUlOp::UE_CTX_REMOVE:
                    h.ueProtoIdeal->GetNrUeRrcSapUser()->SendIdealUeContextRemoveRequest(rnti);
                    break;
                case IdealUlOp::FORCE_RLF_REMOVE:
                    h.ueRrc->ForceRadioLinkFailure();
                    break;
                }

                // Dispose (and optionally destroy) F1-C proxy BEFORE the 0-delay event fires!
                gnb.keptF1c->Dispose();
                if (destroyProxy)
                {
                    gnb.keptF1c = nullptr;
                    refCountAfterDispose = 0U;
                }
                else
                {
                    refCountAfterDispose = gnb.keptF1c->GetReferenceCount();
                }
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            bool ok = true;
            if (!destroyProxy)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    refCountAfterDispose,
                    1U,
                    label + " Scheduled 0-delay event must not retain refcount on disposed F1-C");
                NS_TEST_EXPECT_MSG_EQ(
                    gnb.keptF1c->GetUlF1cMessageCount(),
                    ulCountBeforeRace,
                    label + " Scheduled 0-delay event must not invoke disposed NrNtnF1CProxy");
                ok = ok && (refCountAfterDispose == 1U) &&
                     (gnb.keptF1c->GetUlF1cMessageCount() == ulCountBeforeRace);
            }

            switch (op)
            {
            case IdealUlOp::CONN_REQ: {
                const auto st = gnb.gnbRrc->HasUeManager(rnti)
                                    ? gnb.gnbRrc->GetUeManager(rnti)->GetState()
                                    : NrUeManager::INITIAL_RANDOM_ACCESS;
                NS_TEST_EXPECT_MSG_EQ(
                    st,
                    NrUeManager::CONNECTION_SETUP,
                    label + " Scheduled RrcConnectionRequest must deliver to restored NrGnbRrc");
                ok = ok && (st == NrUeManager::CONNECTION_SETUP);
            }
            break;
            case IdealUlOp::SETUP_COMP:
                NS_TEST_EXPECT_MSG_EQ(
                    gnb.connEstCount,
                    1U,
                    label + " Scheduled RrcConnectionSetupCompleted must deliver to restored gNB");
                ok = ok && (gnb.connEstCount == 1U);
                break;
            case IdealUlOp::RECONF_COMP:
                NS_TEST_EXPECT_MSG_EQ(
                    gnb.reconfCompCount,
                    1U,
                    label + " Scheduled ReconfigurationCompleted must deliver to restored gNB");
                ok = ok && (gnb.reconfCompCount == 1U);
                break;
            case IdealUlOp::REEST_REQ: {
                const auto st = gnb.gnbRrc->HasUeManager(rnti)
                                    ? gnb.gnbRrc->GetUeManager(rnti)->GetState()
                                    : NrUeManager::INITIAL_RANDOM_ACCESS;
                NS_TEST_EXPECT_MSG_EQ(
                    st,
                    NrUeManager::CONNECTION_REESTABLISHMENT,
                    label + " Scheduled ReestablishmentRequest must deliver to restored gNB");
                ok = ok && (st == NrUeManager::CONNECTION_REESTABLISHMENT);
            }
            break;
            case IdealUlOp::REEST_COMP: {
                const auto st = gnb.gnbRrc->HasUeManager(rnti)
                                    ? gnb.gnbRrc->GetUeManager(rnti)->GetState()
                                    : NrUeManager::INITIAL_RANDOM_ACCESS;
                NS_TEST_EXPECT_MSG_EQ(
                    st,
                    NrUeManager::CONNECTED_NORMALLY,
                    label + " Scheduled ReestablishmentComplete must deliver to restored gNB");
                ok = ok && (st == NrUeManager::CONNECTED_NORMALLY);
            }
            break;
            case IdealUlOp::MEAS_REPORT:
                NS_TEST_EXPECT_MSG_EQ(
                    gnb.measReportCount,
                    1U,
                    label + " Scheduled MeasurementReport must deliver to restored gNB");
                ok = ok && (gnb.measReportCount == 1U);
                break;
            case IdealUlOp::BWP_SWITCH: {
                const uint8_t bwp = gnb.gnbRrc->HasUeManager(rnti)
                                        ? gnb.gnbRrc->GetUeManager(rnti)->GetPrimaryBwp()
                                        : 255U;
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(bwp),
                    1U,
                    label + " Scheduled IdealBwpSwitchIndication must deliver to restored gNB");
                ok = ok && (bwp == 1U);
            }
            break;
            case IdealUlOp::UE_CTX_REMOVE:
            case IdealUlOp::FORCE_RLF_REMOVE: {
                const bool hasUe = gnb.gnbRrc->HasUeManager(rnti);
                NS_TEST_EXPECT_MSG_EQ(
                    hasUe,
                    false,
                    label + " Scheduled IdealUeContextRemoveRequest must deliver to restored gNB");
                ok = ok && (!hasUe);
            }
            break;
            }
            return ok;
        };

        const std::vector<std::pair<IdealUlOp, std::string>> ops = {
            {IdealUlOp::CONN_REQ, "[1C-ConnReq]"},
            {IdealUlOp::SETUP_COMP, "[1C-SetupComp]"},
            {IdealUlOp::RECONF_COMP, "[1C-ReconfComp]"},
            {IdealUlOp::REEST_REQ, "[1C-ReestReq]"},
            {IdealUlOp::REEST_COMP, "[1C-ReestComp]"},
            {IdealUlOp::MEAS_REPORT, "[1C-MeasReport]"},
            {IdealUlOp::BWP_SWITCH, "[1C-BwpSwitch]"},
            {IdealUlOp::UE_CTX_REMOVE, "[1C-CtxRemove]"},
            {IdealUlOp::FORCE_RLF_REMOVE, "[1C-ForceRlfRemove]"},
        };

        bool allSafePassed = true;
        for (const auto& [op, label] : ops)
        {
            if (!runSingleOp(op, label, false))
            {
                allSafePassed = false;
            }
        }

        // Only destroy the proxy (refcount 0) after Red-safe disposed tests pass (avoids Red UAF).
        if (allSafePassed)
        {
            runSingleOp(IdealUlOp::MEAS_REPORT, "[1C-Destroy-MeasReport]", true);
            runSingleOp(IdealUlOp::BWP_SWITCH, "[1C-Destroy-BwpSwitch]", true);
            runSingleOp(IdealUlOp::FORCE_RLF_REMOVE, "[1C-Destroy-ForceRlfRemove]", true);
        }
    }

    /**
     * @brief Sub-case 1D: Same-timestamp Simulator::Schedule(0, ...) raw-SAP race on both Ideal
     *        UL methods of UeRrcProtocolReal (DoSendIdealBwpSwitchIndication and
     *        DoSendIdealUeContextRemoveRequest, plus ForceRadioLinkFailure) when
     *        NrNtnF1CProxy::Dispose() runs immediately before the 0-delay event fires.
     */
    void RunRealUeSameTimestampScheduledRawSapRaceTest()
    {
        enum class RealIdealUlOp : uint8_t
        {
            BWP_SWITCH,
            UE_CTX_REMOVE,
            FORCE_RLF_REMOVE
        };

        auto runSingleOp =
            [this](RealIdealUlOp op, const std::string& label, bool destroyProxy) -> bool {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb = h.AddGnb(1, false);
            h.InitUe(false, false);

            const uint16_t rnti = gnb.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
            h.CampAndAssignRnti(1, rnti, op == RealIdealUlOp::FORCE_RLF_REMOVE);

            // Establish gNB UE manager in CONNECTED_NORMALLY before testing the Ideal UL race.
            NrRrcSap::RrcConnectionRequest req{};
            req.ueIdentity = 1;
            gnb.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);
            NrRrcSap::RrcConnectionSetupCompleted setupComp{};
            setupComp.rrcTransactionIdentifier = 0;
            gnb.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti, setupComp);

            if (op == RealIdealUlOp::FORCE_RLF_REMOVE)
            {
                Simulator::Schedule(MilliSeconds(2), [&]() {
                    h.ueRrc->GetNrUeRrcSapProvider()->RecvRrcConnectionSetup(
                        F1cLifecycleRrcHarness::MakeSrb1Setup(0));
                });
            }

            Simulator::Schedule(MilliSeconds(10), [&]() {
                gnb.keptF1c = CreateObject<NrNtnF1CProxy>();
                gnb.keptF1c->SetFixedOneWayDelay(MilliSeconds(20));
                NS_TEST_ASSERT_MSG_EQ(gnb.keptF1c->Install(gnb.gnbDev),
                                      true,
                                      label + " F1-C install on Real RRC gNB must succeed");
            });

            uint64_t ulCountBeforeRace = 0;
            uint32_t refCountAfterDispose = 0;
            Simulator::Schedule(MilliSeconds(20), [&]() {
                ulCountBeforeRace = gnb.keptF1c->GetUlF1cMessageCount();
                switch (op)
                {
                case RealIdealUlOp::BWP_SWITCH:
                    h.ueProtoReal->GetNrUeRrcSapUser()->SendIdealBwpSwitchIndication(rnti, 1);
                    break;
                case RealIdealUlOp::UE_CTX_REMOVE:
                    h.ueProtoReal->GetNrUeRrcSapUser()->SendIdealUeContextRemoveRequest(rnti);
                    break;
                case RealIdealUlOp::FORCE_RLF_REMOVE:
                    h.ueRrc->ForceRadioLinkFailure();
                    break;
                }

                gnb.keptF1c->Dispose();
                if (destroyProxy)
                {
                    gnb.keptF1c = nullptr;
                    refCountAfterDispose = 0U;
                }
                else
                {
                    refCountAfterDispose = gnb.keptF1c->GetReferenceCount();
                }
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            bool ok = true;
            if (!destroyProxy)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    refCountAfterDispose,
                    1U,
                    label + " Scheduled 0-delay event must not retain refcount on disposed F1-C");
                NS_TEST_EXPECT_MSG_EQ(
                    gnb.keptF1c->GetUlF1cMessageCount(),
                    ulCountBeforeRace,
                    label + " Scheduled 0-delay event must not invoke disposed NrNtnF1CProxy");
                ok = ok && (refCountAfterDispose == 1U) &&
                     (gnb.keptF1c->GetUlF1cMessageCount() == ulCountBeforeRace);
            }

            if (op == RealIdealUlOp::BWP_SWITCH)
            {
                const uint8_t bwp = gnb.gnbRrc->GetUeManager(rnti)->GetPrimaryBwp();
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(bwp),
                    1U,
                    label + " UeRrcProtocolReal IdealBwpSwitchIndication must deliver to restored "
                            "NrGnbRrc instead of dropping into disposed F1-C proxy");
                ok = ok && (bwp == 1U);
            }
            else
            {
                const bool hasUe = gnb.gnbRrc->HasUeManager(rnti);
                NS_TEST_EXPECT_MSG_EQ(
                    hasUe,
                    false,
                    label + " UeRrcProtocolReal IdealUeContextRemoveRequest must deliver to "
                            "restored NrGnbRrc instead of dropping into disposed F1-C proxy");
                ok = ok && (!hasUe);
            }
            return ok;
        };

        const bool bwpOk = runSingleOp(RealIdealUlOp::BWP_SWITCH, "[1D-BwpSwitch]", false);
        const bool rmOk = runSingleOp(RealIdealUlOp::UE_CTX_REMOVE, "[1D-CtxRemove]", false);
        const bool rlfOk = runSingleOp(RealIdealUlOp::FORCE_RLF_REMOVE, "[1D-ForceRlf]", false);

        if (bwpOk && rmOk && rlfOk)
        {
            runSingleOp(RealIdealUlOp::BWP_SWITCH, "[1D-Destroy-BwpSwitch]", true);
            runSingleOp(RealIdealUlOp::FORCE_RLF_REMOVE, "[1D-Destroy-ForceRlf]", true);
        }
    }

    /**
     * @brief Invoke one of the 4 guarded Ideal DL RRC methods by index (0..3).
     *
     * @param sapUser Target NrGnbRrcSapUser (NrGnbRrcProtocolIdeal).
     * @param kind Method selector: 0=Setup, 1=Reestablishment, 2=ReestablishmentReject, 3=Reject.
     * @param rnti Target UE C-RNTI.
     */
    static void SendGuardedDlMessage(NrGnbRrcSapUser* sapUser, uint8_t kind, uint16_t rnti)
    {
        switch (kind)
        {
        case 0: {
            NrRrcSap::RrcConnectionSetup msg{};
            msg.rrcTransactionIdentifier = 2;
            sapUser->SendRrcConnectionSetup(rnti, msg);
        }
        break;
        case 1: {
            NrRrcSap::RrcConnectionReestablishment msg{};
            msg.rrcTransactionIdentifier = 2;
            sapUser->SendRrcConnectionReestablishment(rnti, msg);
        }
        break;
        case 2: {
            NrRrcSap::RrcConnectionReestablishmentReject msg{};
            sapUser->SendRrcConnectionReestablishmentReject(rnti, msg);
        }
        break;
        case 3: {
            NrRrcSap::RrcConnectionReject msg{};
            msg.waitTime = 3;
            sapUser->SendRrcConnectionReject(rnti, msg);
        }
        break;
        default:
            break;
        }
    }

    /**
     * @brief Sub-case 2A: Null-SAP guard (Red-safe via Simulator::IsFinished()) and
     *        unknown/removed-RNTI map guard across all 4 methods.
     */
    void RunNullAndUnknownRntiGuardTest()
    {
        const char* kNames[4] = {"DoSendRrcConnectionSetup",
                                 "DoSendRrcConnectionReestablishment",
                                 "DoSendRrcConnectionReestablishmentReject",
                                 "DoSendRrcConnectionReject"};

        bool allNullGuarded = true;
        for (uint8_t kind = 0; kind < 4U; ++kind)
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            Ptr<NrGnbRrcProtocolIdeal> protoIdeal = CreateObject<NrGnbRrcProtocolIdeal>();
            ScopedLambdaCleanupGuard cleanup([&]() {
                if (protoIdeal)
                {
                    protoIdeal->Dispose();
                    protoIdeal = nullptr;
                }
                Simulator::Destroy();
                Config::Reset();
            });

            NrGnbRrcSapUser* sapUser = protoIdeal->GetNrGnbRrcSapUser();

            // SetupUe creates m_gnbRrcSapProviderMap[50] = nullptr without SetUeRrcSapProvider.
            sapUser->SetupUe(50, NrGnbRrcSapUser::SetupUeParameters{});
            NS_TEST_ASSERT_MSG_EQ(Simulator::IsFinished(),
                                  true,
                                  "[2A] Simulator must be empty before null-SAP probe");

            SendGuardedDlMessage(sapUser, kind, 50);
            const bool scheduledOnNullSap = !Simulator::IsFinished();
            NS_TEST_EXPECT_MSG_EQ(
                scheduledOnNullSap,
                false,
                "[2A] " << kNames[kind]
                        << " must drop null UE SAP provider instead of scheduling nullptr deref");
            if (scheduledOnNullSap)
            {
                allNullGuarded = false;
            }
            else
            {
                Simulator::Run();
            }
        }

        // Only probe unknown and removed RNTIs once null-SAP is guarded so TDD Red exits cleanly
        // with exit code 1 rather than aborting inside GetUeRrcSapProvider()'s NS_ASSERT_MSG.
        if (allNullGuarded)
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1cLifecycleSpyUeRrcSapProvider ueSapSpy;
            Ptr<NrGnbRrcProtocolIdeal> protoIdeal = CreateObject<NrGnbRrcProtocolIdeal>();
            ScopedLambdaCleanupGuard cleanup([&]() {
                if (protoIdeal)
                {
                    protoIdeal->Dispose();
                    protoIdeal = nullptr;
                }
                Simulator::Destroy();
                Config::Reset();
            });

            NrGnbRrcSapUser* sapUser = protoIdeal->GetNrGnbRrcSapUser();

            // Unknown RNTI (never added to m_gnbRrcSapProviderMap).
            for (uint8_t kind = 0; kind < 4U; ++kind)
            {
                SendGuardedDlMessage(sapUser, kind, 999);
                NS_TEST_EXPECT_MSG_EQ(
                    Simulator::IsFinished(),
                    true,
                    "[2A-unknown] " << kNames[kind] << " must drop unknown RNTI cleanly");
            }

            // Removed RNTI (SetupUe -> SetUeRrcSapProvider -> RemoveUe).
            sapUser->SetupUe(51, NrGnbRrcSapUser::SetupUeParameters{});
            protoIdeal->SetUeRrcSapProvider(51, &ueSapSpy);
            sapUser->RemoveUe(51);
            for (uint8_t kind = 0; kind < 4U; ++kind)
            {
                SendGuardedDlMessage(sapUser, kind, 51);
                NS_TEST_EXPECT_MSG_EQ(
                    Simulator::IsFinished(),
                    true,
                    "[2A-removed] " << kNames[kind] << " must drop removed RNTI cleanly");
            }

            Simulator::Run();
            NS_TEST_EXPECT_MSG_EQ(ueSapSpy.setupCount, 0U, "[2A] Removed RNTI Setup dropped");
            NS_TEST_EXPECT_MSG_EQ(ueSapSpy.reestCount, 0U, "[2A] Removed RNTI Reest dropped");
            NS_TEST_EXPECT_MSG_EQ(ueSapSpy.reestRejectCount,
                                  0U,
                                  "[2A] Removed RNTI ReestReject dropped");
            NS_TEST_EXPECT_MSG_EQ(ueSapSpy.rejectCount, 0U, "[2A] Removed RNTI Reject dropped");
        }
    }

    /**
     * @brief Sub-case 2B: Send-time IsUeAttachedToGnb() guard on all 4 methods:
     *        (i) positive control on attached UE, (ii) same-cell RNTI mismatch, and
     *        (iii) cross-cell move with identical RNTI.
     */
    void RunSendTimeAttachmentGuardTest()
    {
        F1cLifecycleRrcHarness h;
        h.ResetEnv();
        auto& gnb1 = h.AddGnb(1, true);
        h.AddGnb(2, true);
        h.InitUe(true, true);

        NrGnbRrcSapUser* sapUser1 = gnb1.protoIdeal->GetNrGnbRrcSapUser();

        // Register stale RNTI 11 on Cell 1 pointing to ueSapSpy and ueRrc.
        h.CampAndAssignRnti(1, 11, false);
        sapUser1->SetupUe(11, NrGnbRrcSapUser::SetupUeParameters{});
        gnb1.protoIdeal->SetUeRrcSapProvider(11, &h.ueSapSpy);
        gnb1.protoIdeal->SetUeRrc(11, h.ueRrc);

        uint32_t posSetup = 0;
        uint32_t posReest = 0;
        uint32_t posReestRej = 0;
        uint32_t posReject = 0;

        uint32_t newRntiSetup = 0;
        uint32_t newRntiReest = 0;
        uint32_t newRntiReestRej = 0;
        uint32_t newRntiReject = 0;

        uint32_t newCellSetup = 0;
        uint32_t newCellReest = 0;
        uint32_t newCellReestRej = 0;
        uint32_t newCellReject = 0;

        // Part i (t=5 ms): Positive control - UE is attached to Cell 1 with RNTI 11.
        Simulator::Schedule(MilliSeconds(5), [&]() {
            for (uint8_t kind = 0; kind < 4U; ++kind)
            {
                SendGuardedDlMessage(sapUser1, kind, 11);
            }
        });
        Simulator::Schedule(MilliSeconds(10), [&]() {
            posSetup = h.ueSapSpy.setupCount;
            posReest = h.ueSapSpy.reestCount;
            posReestRej = h.ueSapSpy.reestRejectCount;
            posReject = h.ueSapSpy.rejectCount;
            h.ueSapSpy.ResetCounts();

            // Part ii: UE stays on Cell 1 but retried with a NEW RNTI 12.
            h.ueRrc->GetNrUeCmacSapUser(0)->SetTemporaryCellRnti(12);
            for (uint8_t kind = 0; kind < 4U; ++kind)
            {
                SendGuardedDlMessage(sapUser1, kind, 11);
            }
        });
        Simulator::Schedule(MilliSeconds(15), [&]() {
            newRntiSetup = h.ueSapSpy.setupCount;
            newRntiReest = h.ueSapSpy.reestCount;
            newRntiReestRej = h.ueSapSpy.reestRejectCount;
            newRntiReject = h.ueSapSpy.rejectCount;
            h.ueSapSpy.ResetCounts();

            // Part iii: UE moved to Cell 2 EVEN WITH THE SAME RNTI 11.
            h.CampAndAssignRnti(2, 11, false);
            for (uint8_t kind = 0; kind < 4U; ++kind)
            {
                SendGuardedDlMessage(sapUser1, kind, 11);
            }
        });
        Simulator::Schedule(MilliSeconds(20), [&]() {
            newCellSetup = h.ueSapSpy.setupCount;
            newCellReest = h.ueSapSpy.reestCount;
            newCellReestRej = h.ueSapSpy.reestRejectCount;
            newCellReject = h.ueSapSpy.rejectCount;
        });

        Simulator::Stop(MilliSeconds(25));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(posSetup, 1U, "[2B-pos] Attached UE must receive Setup");
        NS_TEST_EXPECT_MSG_EQ(posReest, 1U, "[2B-pos] Attached UE must receive Reestablishment");
        NS_TEST_EXPECT_MSG_EQ(posReestRej,
                              1U,
                              "[2B-pos] Attached UE must receive ReestablishmentReject");
        NS_TEST_EXPECT_MSG_EQ(posReject, 1U, "[2B-pos] Attached UE must receive Reject");

        NS_TEST_EXPECT_MSG_EQ(newRntiSetup,
                              0U,
                              "[2B-newRnti] Stale Setup for old RNTI 11 must be dropped when UE "
                              "has moved to new RNTI 12");
        NS_TEST_EXPECT_MSG_EQ(newRntiReest,
                              0U,
                              "[2B-newRnti] Stale Reestablishment for old RNTI 11 must be dropped");
        NS_TEST_EXPECT_MSG_EQ(newRntiReestRej,
                              0U,
                              "[2B-newRnti] Stale ReestablishmentReject for old RNTI 11 must be "
                              "dropped");
        NS_TEST_EXPECT_MSG_EQ(newRntiReject,
                              0U,
                              "[2B-newRnti] Stale Reject for old RNTI 11 must be dropped when UE "
                              "has moved to new RNTI 12");

        NS_TEST_EXPECT_MSG_EQ(newCellSetup,
                              0U,
                              "[2B-newCell] Stale Setup from Cell 1 must be dropped when UE moved "
                              "to Cell 2 (even with identical RNTI 11)");
        NS_TEST_EXPECT_MSG_EQ(newCellReest,
                              0U,
                              "[2B-newCell] Stale Reestablishment from Cell 1 must be dropped");
        NS_TEST_EXPECT_MSG_EQ(newCellReestRej,
                              0U,
                              "[2B-newCell] Stale ReestablishmentReject from Cell 1 must be "
                              "dropped");
        NS_TEST_EXPECT_MSG_EQ(newCellReject,
                              0U,
                              "[2B-newCell] Stale Reject from Cell 1 must be dropped when UE moved "
                              "to Cell 2");
    }

    /**
     * @brief Sub-case 2C: Same-timestamp delivery-time guards on all 4 methods when RemoveUe(),
     *        RNTI reassignment to a different UE SAP, or UE RNTI change occurs after Send*()
     *        schedules the 0-delay event and before delivery runs.
     */
    void RunDeliveryTimeSameTimestampGuardTest()
    {
        // Part i: RemoveUe(11) right after Send*() at the same timestamp.
        {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb = h.AddGnb(1, true);
            h.InitUe(true, true);

            NrGnbRrcSapUser* sapUser = gnb.protoIdeal->GetNrGnbRrcSapUser();
            h.CampAndAssignRnti(1, 11, false);
            sapUser->SetupUe(11, NrGnbRrcSapUser::SetupUeParameters{});
            gnb.protoIdeal->SetUeRrcSapProvider(11, &h.ueSapSpy);
            gnb.protoIdeal->SetUeRrc(11, h.ueRrc);

            Simulator::Schedule(MilliSeconds(10), [&]() {
                for (uint8_t kind = 0; kind < 4U; ++kind)
                {
                    SendGuardedDlMessage(sapUser, kind, 11);
                }
                sapUser->RemoveUe(11);
            });

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                h.ueSapSpy.setupCount,
                0U,
                "[2C-i] Scheduled Setup must be dropped at delivery time after RemoveUe");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueSapSpy.reestCount,
                0U,
                "[2C-i] Scheduled Reestablishment must be dropped at delivery time after RemoveUe");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueSapSpy.reestRejectCount,
                0U,
                "[2C-i] Scheduled ReestReject must be dropped at delivery time after RemoveUe");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueSapSpy.rejectCount,
                0U,
                "[2C-i] Scheduled Reject must be dropped at delivery time after RemoveUe");
        }

        // Part ii: RNTI 11 removed and reassigned to a different UE SAP before 0-delay delivery.
        {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb = h.AddGnb(1, true);
            h.InitUe(true, true);

            NrGnbRrcSapUser* sapUser = gnb.protoIdeal->GetNrGnbRrcSapUser();
            h.CampAndAssignRnti(1, 11, false);
            sapUser->SetupUe(11, NrGnbRrcSapUser::SetupUeParameters{});
            gnb.protoIdeal->SetUeRrcSapProvider(11, &h.ueSapSpy);
            gnb.protoIdeal->SetUeRrc(11, h.ueRrc);

            Simulator::Schedule(MilliSeconds(10), [&]() {
                for (uint8_t kind = 0; kind < 4U; ++kind)
                {
                    SendGuardedDlMessage(sapUser, kind, 11);
                }
                sapUser->RemoveUe(11);
                sapUser->SetupUe(11, NrGnbRrcSapUser::SetupUeParameters{});
                gnb.protoIdeal->SetUeRrcSapProvider(11, &h.ueSapSpyAlt);
            });

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(h.ueSapSpy.setupCount + h.ueSapSpy.reestCount +
                                      h.ueSapSpy.reestRejectCount + h.ueSapSpy.rejectCount,
                                  0U,
                                  "[2C-ii] Old UE SAP must not receive messages after RNTI reuse");
            NS_TEST_EXPECT_MSG_EQ(h.ueSapSpyAlt.setupCount + h.ueSapSpyAlt.reestCount +
                                      h.ueSapSpyAlt.reestRejectCount + h.ueSapSpyAlt.rejectCount,
                                  0U,
                                  "[2C-ii] New UE SAP must not receive stale messages from old UE");
        }

        // Part iii: UE switches to new RNTI 12 at the same timestamp before 0-delay delivery.
        {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb = h.AddGnb(1, true);
            h.InitUe(true, true);

            NrGnbRrcSapUser* sapUser = gnb.protoIdeal->GetNrGnbRrcSapUser();
            h.CampAndAssignRnti(1, 11, false);
            sapUser->SetupUe(11, NrGnbRrcSapUser::SetupUeParameters{});
            gnb.protoIdeal->SetUeRrcSapProvider(11, &h.ueSapSpy);
            gnb.protoIdeal->SetUeRrc(11, h.ueRrc);

            Simulator::Schedule(MilliSeconds(10), [&]() {
                for (uint8_t kind = 0; kind < 4U; ++kind)
                {
                    SendGuardedDlMessage(sapUser, kind, 11);
                }
                h.ueRrc->GetNrUeCmacSapUser(0)->SetTemporaryCellRnti(12);
            });

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                h.ueSapSpy.setupCount,
                0U,
                "[2C-iii] Scheduled Setup must be dropped at delivery time after UE RNTI change");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueSapSpy.reestCount,
                0U,
                "[2C-iii] Scheduled Reestablishment must be dropped after UE RNTI change");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueSapSpy.reestRejectCount,
                0U,
                "[2C-iii] Scheduled ReestReject must be dropped after UE RNTI change");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueSapSpy.rejectCount,
                0U,
                "[2C-iii] Scheduled Reject must be dropped at delivery time after UE RNTI change");
        }
    }

    /**
     * @brief Sub-case 2D: Realistic 80 ms one-way F1-C delay (160 ms RTT) + real NrUeRrc T300
     *        (100 ms) expiry and retry in IDLE_CONNECTING (3GPP TS 38.331 Sec. 5.3.3.4 & 5.3.3.5):
     *        - Part i: Stale delayed RrcConnectionReject(oldRnti) must not abort the UE's new
     *          IDLE_CONNECTING attach on the same cell with newRnti.
     *        - Part ii: Stale delayed RrcConnectionSetup(oldRnti=1) from Cell 1 must not
     *          prematurely complete the UE's IDLE_CONNECTING attach on Cell 2 with the same
     *          RNTI 1 before Cell 2's own RrcConnectionSetup arrives.
     */
    void RunF1cDelayedT300RetryScenarioTest()
    {
        // Part i: Stale RrcConnectionReject under 80 ms F1-C delay (same cell, new RNTI).
        {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb1 = h.AddGnb(1, true);
            gnb1.gnbRrc->SetAttribute("AdmitRrcConnectionRequest", BooleanValue(false));
            gnb1.gnbRrc->SetAttribute("ConnectionRejectedTimeoutDuration",
                                      TimeValue(MilliSeconds(500)));
            gnb1.keptF1c = CreateObject<NrNtnF1CProxy>();
            gnb1.keptF1c->SetFixedOneWayDelay(MilliSeconds(80));
            NS_TEST_ASSERT_MSG_EQ(gnb1.keptF1c->Install(gnb1.gnbDev),
                                  true,
                                  "[2D-i] F1-C install on Cell 1 must succeed");

            // Use real NrUeRrc DL SAP provider and minimum 3GPP T300=100 ms (< 160 ms F1-C RTT).
            h.InitUe(true, false, MilliSeconds(100));

            uint16_t rnti1 = 0;
            uint16_t rnti2 = 0;
            uint32_t connFailAfterT300 = 0;
            NrUeRrc::State stateAt180Ms = NrUeRrc::IDLE_START;
            uint32_t connFailAt180Ms = 0;

            // t=10 ms: Attempt 1 on (Cell 1, rnti1=1); Reject leaves CU at t=90 ms -> DU at 170 ms.
            Simulator::Schedule(MilliSeconds(10), [&]() {
                rnti1 = gnb1.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
                h.CampAndAssignRnti(1, rnti1, true, 3);
            });

            // t=110 ms: T300 expires (UE -> IDLE_CAMPED_NORMALLY, connFailed == 1).
            // t=120 ms: Allow admission and retry on Cell 1 with new RNTI rnti2=2 (T300=300 ms).
            // Attempt 2 Request arrives CU at t=200 ms -> Setup arrives DU/UE at t=280 ms.
            Simulator::Schedule(MilliSeconds(120), [&]() {
                connFailAfterT300 = h.ueAsSpy.connectionFailedCount;
                gnb1.gnbRrc->SetAttribute("AdmitRrcConnectionRequest", BooleanValue(true));
                h.ueRrc->SetAttribute("T300", TimeValue(MilliSeconds(300)));
                rnti2 = gnb1.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
                h.RetryOnCampedCell(1, rnti2, 3);
            });

            // t=180 ms: After stale Reject(rnti1) hit DU at t=170 ms, before Setup(rnti2) at 280 ms.
            Simulator::Schedule(MilliSeconds(180), [&]() {
                stateAt180Ms = h.ueRrc->GetState();
                connFailAt180Ms = h.ueAsSpy.connectionFailedCount;
            });

            Simulator::Stop(MilliSeconds(400));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_NE(rnti1, rnti2, "[2D-i] Retry must allocate a distinct RNTI");
            NS_TEST_ASSERT_MSG_EQ(connFailAfterT300,
                                  1U,
                                  "[2D-i] Precondition: T300 must expire once before retry");
            NS_TEST_EXPECT_MSG_EQ(
                stateAt180Ms,
                NrUeRrc::IDLE_CONNECTING,
                "[2D-i] Stale F1-C RrcConnectionReject(oldRnti) arriving at t=170 ms must be "
                "dropped and must not abort the UE's new IDLE_CONNECTING attempt on newRnti");
            NS_TEST_EXPECT_MSG_EQ(
                connFailAt180Ms,
                connFailAfterT300,
                "[2D-i] Stale RrcConnectionReject must not fire NotifyConnectionFailed on retry");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueRrc->GetState(),
                NrUeRrc::CONNECTED_NORMALLY,
                "[2D-i] UE retry on newRnti must complete attach to CONNECTED_NORMALLY");
            NS_TEST_EXPECT_MSG_EQ(h.ueAsSpy.connectionSuccessfulCount,
                                  1U,
                                  "[2D-i] UE NAS must observe successful attach on newRnti");
            NS_TEST_EXPECT_MSG_EQ(gnb1.connEstCount,
                                  1U,
                                  "[2D-i] Cell 1 CU must complete attach for newRnti");
        }

        // Part ii: Stale RrcConnectionSetup under 80 ms F1-C delay (cross-cell retry to Cell 2
        // with identical RNTI 1).
        {
            F1cLifecycleRrcHarness h;
            h.ResetEnv();
            auto& gnb1 = h.AddGnb(1, true);
            auto& gnb2 = h.AddGnb(2, true);
            gnb1.gnbRrc->SetAttribute("ConnectionSetupTimeoutDuration",
                                      TimeValue(MilliSeconds(220)));

            gnb1.keptF1c = CreateObject<NrNtnF1CProxy>();
            gnb1.keptF1c->SetFixedOneWayDelay(MilliSeconds(80));
            NS_TEST_ASSERT_MSG_EQ(gnb1.keptF1c->Install(gnb1.gnbDev),
                                  true,
                                  "[2D-ii] F1-C install on Cell 1 must succeed");

            gnb2.keptF1c = CreateObject<NrNtnF1CProxy>();
            gnb2.keptF1c->SetFixedOneWayDelay(MilliSeconds(80));
            NS_TEST_ASSERT_MSG_EQ(gnb2.keptF1c->Install(gnb2.gnbDev),
                                  true,
                                  "[2D-ii] F1-C install on Cell 2 must succeed");

            // Use real NrUeRrc DL SAP provider and minimum 3GPP T300=100 ms (< 160 ms F1-C RTT).
            h.InitUe(true, false, MilliSeconds(100));

            uint16_t rntiCell1 = 0;
            uint16_t rntiCell2 = 0;
            uint32_t connRelAfterT300 = 0;
            NrUeRrc::State stateAt180Ms = NrUeRrc::IDLE_START;
            uint32_t ueEstAt180Ms = 0;
            uint64_t cell2UlAt180Ms = 0;

            // t=10 ms: Attempt 1 on (Cell 1, rnti=1) with connEstFailCount=1 so T300 expiry
            // triggers RLF_CONNECTION_TIMEOUT -> cell reselection to Cell 2.
            // Cell 1 CU sends RrcConnectionSetup(1) at t=90 ms -> arrives Cell 1 DU at t=170 ms.
            Simulator::Schedule(MilliSeconds(10), [&]() {
                rntiCell1 = gnb1.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
                h.CampAndAssignRnti(1, rntiCell1, true, 1);
            });

            // t=110 ms: T300 expires -> CONNECTED_PHY_PROBLEM + NotifyConnectionReleased.
            // t=120 ms: Disconnect() -> reselect Cell 2 with identical RNTI 1 (T300=300 ms).
            // Cell 2 Request reaches CU at t=200 ms -> legitimate Setup arrives UE at t=280 ms.
            Simulator::Schedule(MilliSeconds(120), [&]() {
                connRelAfterT300 = h.ueAsSpy.connectionReleasedCount;
                h.ueRrc->GetAsSapProvider()->Disconnect();
                h.ueRrc->SetAttribute("T300", TimeValue(MilliSeconds(300)));
                rntiCell2 = gnb2.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
                h.CampAndAssignRnti(2, rntiCell2, true, 3);
            });

            // t=180 ms: After Cell 1's stale Setup(1) hit Cell 1 DU at t=170 ms, before Cell 2's
            // legitimate Setup(1) arrives at t=280 ms.
            Simulator::Schedule(MilliSeconds(180), [&]() {
                stateAt180Ms = h.ueRrc->GetState();
                ueEstAt180Ms = h.ueConnEstCount;
                cell2UlAt180Ms = gnb2.keptF1c->GetUlF1cMessageCount();
            });

            // Run past t=390 ms so Cell 1's ConnectionSetupTimeout release is also checked safe.
            Simulator::Stop(MilliSeconds(450));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(
                rntiCell1,
                rntiCell2,
                "[2D-ii] Both cells allocate RNTI 1 to verify cellId check in IsUeAttachedToGnb");
            NS_TEST_ASSERT_MSG_EQ(connRelAfterT300,
                                  1U,
                                  "[2D-ii] Precondition: T300 expiry must trigger connection release");
            NS_TEST_EXPECT_MSG_EQ(
                stateAt180Ms,
                NrUeRrc::IDLE_CONNECTING,
                "[2D-ii] Stale Cell 1 RrcConnectionSetup(1) arriving at t=170 ms must be dropped "
                "and must not prematurely transition Cell 2 IDLE_CONNECTING UE to CONNECTED");
            NS_TEST_EXPECT_MSG_EQ(
                ueEstAt180Ms,
                0U,
                "[2D-ii] UE must not fire ConnectionEstablished before Cell 2 Setup at t=280 ms");
            NS_TEST_EXPECT_MSG_EQ(
                cell2UlAt180Ms,
                1U,
                "[2D-ii] UE must not emit premature RrcConnectionSetupCompleted onto Cell 2");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueConnEstCount,
                1U,
                "[2D-ii] UE must establish connection once upon Cell 2 legitimate Setup");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                h.lastUeConnEstTime,
                MilliSeconds(280),
                "[2D-ii] UE ConnectionEstablished must occur at/after Cell 2 Setup (t=280 ms)");
            NS_TEST_EXPECT_MSG_EQ(gnb2.connEstCount,
                                  1U,
                                  "[2D-ii] Cell 2 CU must complete connection setup cleanly");
            NS_TEST_EXPECT_MSG_EQ(
                h.ueRrc->GetState(),
                NrUeRrc::CONNECTED_NORMALLY,
                "[2D-ii] UE must remain CONNECTED_NORMALLY on Cell 2 even after Cell 1 timeout");
            NS_TEST_EXPECT_MSG_EQ(h.ueRrc->GetCellId(),
                                  2U,
                                  "[2D-ii] UE must remain served by Cell 2");
        }
    }

    void DoRun() override
    {
        RunIdealLateInstallF1cTest();
        RunIdealPostDisposeAndReplacementTest();
        RunIdealSameTimestampScheduledRawSapRaceTest();
        RunRealUeSameTimestampScheduledRawSapRaceTest();
        RunNullAndUnknownRntiGuardTest();
        RunSendTimeAttachmentGuardTest();
        RunDeliveryTimeSameTimestampGuardTest();
        RunF1cDelayedT300RetryScenarioTest();
    }
};

/**
 * @ingroup tests
 * @brief Build a DATA PDCP PDU encapsulating a deterministic marked SDU for UL RLC tests.
 *
 * @param pdcpSn PDCP sequence number.
 * @param snFieldLength Configured PDCP SN field length in bits (12 or 18).
 * @param sduBytes Inner SDU payload length in bytes.
 * @param marker Deterministic fill byte for payload integrity verification.
 * @return Serialized PDCP DATA PDU with NrPdcpTag attached to the header bytes.
 */
Ptr<Packet>
CreateUlPdcpDataPduForNullSapTest(uint32_t pdcpSn,
                                  uint8_t snFieldLength,
                                  uint32_t sduBytes,
                                  uint8_t marker)
{
    Ptr<Packet> p = CreateMarkedSdu(sduBytes, marker);
    NrPdcpHeader pdcpHdr;
    pdcpHdr.SetSnFieldLength(snFieldLength);
    pdcpHdr.SetDcBit(NrPdcpHeader::DATA_PDU);
    pdcpHdr.SetSequenceNumber(pdcpSn);
    p->AddHeader(pdcpHdr);
    NrPdcpTag pdcpTag(Simulator::Now());
    p->AddByteTag(pdcpTag, 1, pdcpHdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Build a valid 10-bit UL NrRlcUm UMD PDU carrying one or more data fields.
 *
 * @param rlcSn 10-bit UM RLC sequence number.
 * @param framingInfo 2-bit Framing Info field (NrRlcHeader::FramingInfoByte_t).
 * @param dataFields Ordered list of SDU/segment payloads (must be non-empty).
 * @param txEntityId Optional peer RLC entity epoch identifier (0 bypasses epoch filtering).
 * @return Serialized UMD PDU with NrRlcTag attached to the RLC header bytes.
 */
Ptr<Packet>
CreateUlRlcUmPduForNullSapTest(uint16_t rlcSn,
                               uint8_t framingInfo,
                               const std::vector<Ptr<Packet>>& dataFields,
                               uint32_t txEntityId = 0)
{
    NrRlcHeader rlcHdr;
    rlcHdr.SetSequenceNumber(nr::SequenceNumber10(rlcSn));
    rlcHdr.SetFramingInfo(framingInfo);

    Ptr<Packet> p = Create<Packet>();
    for (std::size_t i = 0; i < dataFields.size(); ++i)
    {
        Ptr<Packet> fieldCopy = dataFields[i]->Copy();
        if (i + 1 < dataFields.size())
        {
            rlcHdr.PushExtensionBit(NrRlcHeader::E_LI_FIELDS_FOLLOWS);
            rlcHdr.PushLengthIndicator(static_cast<uint16_t>(fieldCopy->GetSize()));
        }
        else
        {
            rlcHdr.PushExtensionBit(NrRlcHeader::DATA_FIELD_FOLLOWS);
        }
        if (p->GetSize() == 0)
        {
            p = fieldCopy;
        }
        else
        {
            p->AddAtEnd(fieldCopy);
        }
    }

    p->AddHeader(rlcHdr);
    NrRlcTag rlcTag(Simulator::Now());
    rlcTag.SetTxEntityId(txEntityId);
    p->AddByteTag(rlcTag, 1, rlcHdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Build a valid 10-bit legacy NrRlcAm AMD DATA PDU carrying a single data field.
 *
 * @param rlcSn 10-bit AM RLC sequence number.
 * @param framingInfo 2-bit Framing Info field (NrRlcAmHeader::FramingInfoByte_t).
 * @param payload SDU or SDU segment payload.
 * @param txEntityId Optional peer RLC entity epoch identifier (0 bypasses epoch filtering).
 * @return Serialized AMD DATA PDU with NrRlcTag attached strictly to the RLC header bytes.
 */
Ptr<Packet>
CreateUlRlcAmDataPduForNullSapTest(uint16_t rlcSn,
                                   uint8_t framingInfo,
                                   Ptr<Packet> payload,
                                   uint32_t txEntityId = 0)
{
    NrRlcAmHeader rlcHdr;
    rlcHdr.SetDataPdu();
    rlcHdr.SetResegmentationFlag(NrRlcAmHeader::PDU);
    rlcHdr.SetPollingBit(NrRlcAmHeader::STATUS_REPORT_NOT_REQUESTED);
    rlcHdr.SetLastSegmentFlag(NrRlcAmHeader::LAST_PDU_SEGMENT);
    rlcHdr.SetSegmentOffset(0);
    rlcHdr.SetFramingInfo(framingInfo);
    rlcHdr.SetSequenceNumber(nr::SequenceNumber10(rlcSn));
    rlcHdr.PushExtensionBit(NrRlcAmHeader::DATA_FIELD_FOLLOWS);

    Ptr<Packet> p = payload->Copy();
    p->AddHeader(rlcHdr);
    NrRlcTag rlcTag(Simulator::Now());
    rlcTag.SetTxEntityId(txEntityId);
    p->AddByteTag(rlcTag, 1, rlcHdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Build a complete 18-bit NrNtnRlcAm UL DATA PDU carrying a single complete SDU.
 *
 * @param rlcSn 18-bit NR NTN RLC AM sequence number.
 * @param payload Complete SDU payload (typically a serialized PDCP DATA PDU).
 * @return Serialized NrNtnRlcAm DATA PDU with NrRlcTag attached to the header bytes.
 */
Ptr<Packet>
CreateUlNtnRlcAmDataPduForNullSapTest(uint32_t rlcSn, Ptr<Packet> payload)
{
    NrNtnRlcAmHeader hdr;
    hdr.SetDataPdu(true);
    hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_COMPLETE);
    hdr.SetSequenceNumber(rlcSn);
    hdr.SetPollingBit(false);

    Ptr<Packet> p = payload->Copy();
    p->AddHeader(hdr);
    NrRlcTag rlcTag(Simulator::Now());
    p->AddByteTag(rlcTag, 1, hdr.GetSerializedSize());
    return p;
}

/**
 * @ingroup tests
 * @brief Lightweight NrRlcSapUser sink recording delivered SDUs and AM delivery confirmations.
 */
class NullSapGuardRecordingRlcSapUser : public NrRlcSapUser
{
  public:
    void ReceivePdcpPdu(Ptr<Packet> p) override
    {
        if (!p)
        {
            return;
        }
        sizes.push_back(p->GetSize());
        uint8_t firstByte = 0;
        if (p->GetSize() > 0)
        {
            p->CopyData(&firstByte, 1);
        }
        firstBytes.push_back(firstByte);
    }

    void NotifyTxPduDelivered(Ptr<const Packet> /*pdcpPdu*/) override
    {
        ++txAckCount;
    }

    std::vector<uint32_t> sizes;      ///< Sizes of delivered PDCP PDUs
    std::vector<uint8_t> firstBytes;  ///< Leading payload byte of each delivered PDCP PDU
    uint32_t txAckCount{0};           ///< Count of AM TX delivery confirmation callbacks
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.401 Sec. 8.2.1 and TS 38.425 Sec. 5.4 null-m_rlcSapUser guards in
 *        NrRlc::DeliverPdcpPdu() and NrRlcUm::DeliverOutOfOrder() / DeliverSegmentedSdu()
 *        whenever NrNtnF1UProxy::SwitchDuBearer(), AttachToBearer(), or DetachFromBearer()
 *        detaches a live DU RLC by calling SetNrRlcSapUser(nullptr) while MAC/PHY UL arrivals
 *        (across 5-120 ms NTN UL propagation delay) or active t-Reordering timers fire on DU1.
 *
 * Each crash-prone sub-case runs inside an isolated forked child process (on POSIX) so any
 * unguarded null-pointer SIGSEGV fails cleanly with exit code 1 rather than crashing test-runner.
 */
class NrNtnF1UProxyNullRlcSapUserGuardTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1UProxyNullRlcSapUserGuardTestCase()
        : TestCase("NrRlc and NrRlcUm guard null m_rlcSapUser after NrNtnF1UProxy "
                   "SwitchDuBearer, AttachToBearer re-bind, and DetachFromBearer")
    {
    }

  private:
    /**
     * @brief Append a formatted diagnostic error message when @p cond is false.
     *
     * @param err Output diagnostic stream.
     * @param cond Condition expected to be true.
     * @param msg Failure description appended when @p cond is false.
     */
    static void CheckCond(std::ostringstream& err, bool cond, const std::string& msg)
    {
        if (!cond)
        {
            if (err.tellp() > 0)
            {
                err << "; ";
            }
            err << msg;
        }
    }

    /**
     * @brief Run @p fn in an isolated child process (when POSIX fork is available) so a null
     *        m_rlcSapUser SIGSEGV in unfixed code is captured as a clean test failure (exit 1).
     *
     * @param tag Sub-case label prefix for failure diagnostics.
     * @param fn Sub-case body appending functional failure descriptions to its stream.
     */
    void RunIsolatedSubtest(const std::string& tag,
                            const std::function<void(std::ostringstream&)>& fn)
    {
#ifdef NR_NTN_F1_SPLIT_TEST_HAS_FORK
        std::cout.flush();
        std::cerr.flush();
        std::clog.flush();
        std::fflush(nullptr);

        int pipeFd[2] = {-1, -1};
        if (pipe(pipeFd) != 0)
        {
            NS_TEST_EXPECT_MSG_EQ(false, true, tag << " pipe() failed before isolated sub-test");
            return;
        }

        const pid_t pid = fork();
        if (pid < 0)
        {
            close(pipeFd[0]);
            close(pipeFd[1]);
            NS_TEST_EXPECT_MSG_EQ(false, true, tag << " fork() failed for isolated sub-test");
            return;
        }

        if (pid == 0)
        {
            close(pipeFd[0]);
            std::ostringstream err;
            {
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
                NS_TEST_EXPECT_MSG_EQ(false, true, tag << " waitpid() failed");
                return;
            }
        }

        if (WIFSIGNALED(status))
        {
            NS_TEST_EXPECT_MSG_EQ(false,
                                  true,
                                  tag << " crashed with signal " << WTERMSIG(status)
                                      << " (null m_rlcSapUser must be guarded in NrRlc/NrRlcUm)");
            return;
        }
        if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
        {
            NS_TEST_EXPECT_MSG_EQ(false,
                                  true,
                                  tag << " "
                                      << (childMsg.empty() ? "sub-test exited with non-zero status"
                                                           : childMsg));
        }
#else
        std::ostringstream err;
        fn(err);
        NS_TEST_EXPECT_MSG_EQ(err.str().empty(), true, tag << " " << err.str());
#endif
    }

    /**
     * @brief Sub-case 1A: SwitchDuBearer() detaches source NrRlcUm (OutOfOrderDelivery=false);
     *        in-flight UL UMD PDUs (gap-fill, in-order, out-of-window eviction) arriving across
     *        NTN UL propagation delay must not SIGSEGV in NrRlc::DeliverPdcpPdu() and must not
     *        leak stale UL PDUs to ground CU PDCP, while target DU2 continues delivering UL/DL.
     */
    void RunSwitchDuUmInOrderInFlightTest()
    {
        RunIsolatedSubtest("[1A-SwitchDu-UmInOrder]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> du1Rlc = CreateObject<NrRlcUm>();
            Ptr<NrRlcUm> du2Rlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcUm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            for (Ptr<NrRlcUm> rlc : {du1Rlc, du2Rlc})
            {
                rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(false));
                rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(40)));
                rlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            du2Rlc->SetRnti(7);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Pre-HO: SN=0 delivers cleanly to CU PDCP; SN=2 buffers and arms t-Reordering.
            Simulator::Schedule(MilliSeconds(5), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(0, 18, 60, 0x11)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(20), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    2,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(2, 18, 61, 0x12)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            // Intra-CU Inter-DU handover at t=30 ms detaches du1Rlc (SetNrRlcSapUser(nullptr)).
            Simulator::Schedule(MilliSeconds(30), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(12)),
                                    7,
                                    3);
            });

            // Post-HO in-flight UL PDUs arrive at detached DU1 across 25-40 ms NTN UL delay:
            // gap-fill SN=1, in-order SN=3, then buffered SN=5 evicted by out-of-window SN=517.
            Simulator::Schedule(MilliSeconds(50), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    1,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(1, 18, 62, 0x13)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(55), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    3,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(3, 18, 63, 0x14)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(65), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    5,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(5, 18, 64, 0x15)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(70), [du1Rlc]() {
                // VR(UH)=6 -> window is [518, 6); SN=517 advances VR(UH)=518, evicting SN=5.
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    517,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(6, 18, 65, 0x16)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            // Post-HO active UL and DL traffic on target satellite DU2.
            Simulator::Schedule(MilliSeconds(80), [du2Rlc, cuPdcp]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(1, 18, 70, 0x21)});
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});

                NrPdcpSapProvider::TransmitPdcpSduParameters dlP{CreateMarkedSdu(50, 0x22), 7, 3};
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(dlP);
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 2U,
                      "Expected exactly 2 UL F1-U packets (pre-HO DU1 + post-HO DU2), got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 2U,
                      "Expected 2 UL SDUs at CU PDCP, got " +
                          std::to_string(cuUser.deliveredSizes.size()));
            if (cuUser.deliveredSizes.size() == 2U)
            {
                CheckCond(err,
                          cuUser.deliveredSizes[0] == 60U && cuUser.deliveredMarkers[0] == 0x11,
                          "Pre-HO DU1 UL SDU mismatch");
                CheckCond(err,
                          cuUser.deliveredSizes[1] == 70U && cuUser.deliveredMarkers[1] == 0x21,
                          "Post-HO DU2 UL SDU mismatch");
            }
            CheckCond(err, du2Mac.bsrCount > 0U, "Target DU2 must accept post-HO DL PDCP PDUs");
        });
    }

    /**
     * @brief Sub-case 1B: Active t-Reordering timer expiry on detached NrRlcUm after
     *        SwitchDuBearer() (with no further UL PDUs arriving on DU1) must not SIGSEGV in
     *        ExpireReorderingTimer() -> ReassembleAndDeliver() -> NrRlc::DeliverPdcpPdu().
     */
    void RunSwitchDuUmReorderingTimerExpiryTest()
    {
        RunIsolatedSubtest("[1B-SwitchDu-UmReorderingTimer]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> du1Rlc = CreateObject<NrRlcUm>();
            Ptr<NrRlcUm> du2Rlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcUm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            for (Ptr<NrRlcUm> rlc : {du1Rlc, du2Rlc})
            {
                rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(false));
                rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(35)));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            du2Rlc->SetRnti(7);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Pre-HO SN=0 delivers; out-of-order SN=2 arms t-Reordering to fire at t=55 ms.
            Simulator::Schedule(MilliSeconds(5), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(0, 18, 50, 0x31)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(20), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    2,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(2, 18, 51, 0x32)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            // Handover at t=30 ms; DU1 t-Reordering fires unattended at t=55 ms.
            Simulator::Schedule(MilliSeconds(30), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(10)),
                                    7,
                                    3);
            });

            // Active DU2 delivers UL PDU at t=65 ms (after DU1 timer expiry).
            Simulator::Schedule(MilliSeconds(65), [du2Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(1, 18, 52, 0x33)});
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 2U,
                      "Expected 2 UL F1-U packets (no stale DU1 timer flush), got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 2U,
                      "Expected 2 UL SDUs at CU PDCP, got " +
                          std::to_string(cuUser.deliveredSizes.size()));
            if (cuUser.deliveredSizes.size() == 2U)
            {
                CheckCond(err,
                          cuUser.deliveredSizes[0] == 50U && cuUser.deliveredMarkers[0] == 0x31,
                          "Pre-HO DU1 SDU mismatch");
                CheckCond(err,
                          cuUser.deliveredSizes[1] == 52U && cuUser.deliveredMarkers[1] == 0x33,
                          "Post-HO DU2 SDU mismatch");
            }
        });
    }

    /**
     * @brief Sub-case 1C: NrRlcUm (OutOfOrderDelivery=true) hitting DeliverOutOfOrder()
     *        (nr-rlc-um.cc:897) on detached DU1 after SwitchDuBearer() for both single complete
     *        SDUs and concatenated multi-SDU PDUs arriving across NTN UL propagation delay.
     */
    void RunSwitchDuUmOooCompleteTest()
    {
        RunIsolatedSubtest("[1C-SwitchDu-UmOooComplete]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> du1Rlc = CreateObject<NrRlcUm>();
            Ptr<NrRlcUm> du2Rlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcUm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            for (Ptr<NrRlcUm> rlc : {du1Rlc, du2Rlc})
            {
                rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(true));
                rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(40)));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            du2Rlc->SetRnti(7);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(5), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(0, 18, 55, 0x41)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(10)),
                                    7,
                                    3);
            });

            // Post-HO in-flight out-of-order complete SDU and concatenated 2-SDU PDU on DU1.
            Simulator::Schedule(MilliSeconds(45), [du1Rlc]() {
                Ptr<Packet> singlePdu = CreateUlRlcUmPduForNullSapTest(
                    2,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(2, 18, 58, 0x42)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({singlePdu, 1, 3});

                Ptr<Packet> concatPdu = CreateUlRlcUmPduForNullSapTest(
                    3,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(3, 18, 40, 0x43),
                     CreateUlPdcpDataPduForNullSapTest(4, 18, 42, 0x44)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({concatPdu, 1, 3});
            });

            // Active DU2 delivers UL PDU at t=60 ms.
            Simulator::Schedule(MilliSeconds(60), [du2Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(1, 18, 56, 0x45)});
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 2U,
                      "Expected 2 UL F1-U packets (no stale DU1 OOO delivery), got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 2U,
                      "Expected 2 UL SDUs at CU PDCP, got " +
                          std::to_string(cuUser.deliveredSizes.size()));
            if (cuUser.deliveredSizes.size() == 2U)
            {
                CheckCond(err,
                          cuUser.deliveredSizes[0] == 55U && cuUser.deliveredMarkers[0] == 0x41,
                          "Pre-HO DU1 OOO SDU mismatch");
                CheckCond(err,
                          cuUser.deliveredSizes[1] == 56U && cuUser.deliveredMarkers[1] == 0x45,
                          "Post-HO DU2 OOO SDU mismatch");
            }
        });
    }

    /**
     * @brief Sub-case 1D: NrRlcUm (OutOfOrderDelivery=true) hitting DeliverSegmentedSdu()
     *        (nr-rlc-um.cc:986) on detached DU1 after SwitchDuBearer() across cross-switch
     *        2-segment completion, post-switch reverse-order 2-segment completion, and
     *        3-segment (FIRST + MIDDLE + LAST) completion.
     */
    void RunSwitchDuUmOooSegmentedTest()
    {
        RunIsolatedSubtest("[1D-SwitchDu-UmOooSegmented]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> du1Rlc = CreateObject<NrRlcUm>();
            Ptr<NrRlcUm> du2Rlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcUm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            for (Ptr<NrRlcUm> rlc : {du1Rlc, du2Rlc})
            {
                rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(true));
                rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(40)));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            du2Rlc->SetRnti(7);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Pre-HO precondition: segmented UL SDU across SN=0 + SN=1 reaches CU PDCP intact.
            Simulator::Schedule(MilliSeconds(5), [du1Rlc]() {
                Ptr<Packet> fullPdcp = CreateUlPdcpDataPduForNullSapTest(0, 18, 64, 0x51);
                Ptr<Packet> seg0 = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                    {fullPdcp->CreateFragment(0, 30)});
                Ptr<Packet> seg1 = CreateUlRlcUmPduForNullSapTest(
                    1,
                    NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {fullPdcp->CreateFragment(30, fullPdcp->GetSize() - 30)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({seg0, 1, 3});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({seg1, 1, 3});
            });

            // Pre-HO first segment SN=2 buffered on DU1 before handover.
            Ptr<Packet> crossSwitchPdcp = CreateUlPdcpDataPduForNullSapTest(2, 18, 60, 0x52);
            Simulator::Schedule(MilliSeconds(15), [du1Rlc, crossSwitchPdcp]() {
                Ptr<Packet> segFirst = CreateUlRlcUmPduForNullSapTest(
                    2,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                    {crossSwitchPdcp->CreateFragment(0, 28)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segFirst, 1, 3});
            });

            // Intra-CU Inter-DU handover at t=20 ms.
            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(10)),
                                    7,
                                    3);
            });

            // Post-HO (t=35 ms): completing segment SN=3 arrives on detached DU1.
            Simulator::Schedule(MilliSeconds(35), [du1Rlc, crossSwitchPdcp]() {
                Ptr<Packet> segLast = CreateUlRlcUmPduForNullSapTest(
                    3,
                    NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {crossSwitchPdcp->CreateFragment(28, crossSwitchPdcp->GetSize() - 28)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segLast, 1, 3});
            });

            // Post-HO (t=45..50 ms): reverse-order 2-segment in-flight SDU (SN=5 LAST, SN=4 FIRST)
            // guarantees DeliverSegmentedSdu() line 986 executes even if DU1 was re-established.
            Ptr<Packet> revPdcp = CreateUlPdcpDataPduForNullSapTest(3, 18, 62, 0x53);
            Simulator::Schedule(MilliSeconds(45), [du1Rlc, revPdcp]() {
                Ptr<Packet> segLast = CreateUlRlcUmPduForNullSapTest(
                    5,
                    NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {revPdcp->CreateFragment(32, revPdcp->GetSize() - 32)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segLast, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(50), [du1Rlc, revPdcp]() {
                Ptr<Packet> segFirst = CreateUlRlcUmPduForNullSapTest(
                    4,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                    {revPdcp->CreateFragment(0, 32)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segFirst, 1, 3});
            });

            // Post-HO (t=55..59 ms): 3-segment SDU (SN=6 FIRST, SN=8 LAST, SN=7 MIDDLE).
            Ptr<Packet> triPdcp = CreateUlPdcpDataPduForNullSapTest(4, 18, 64, 0x54);
            Simulator::Schedule(MilliSeconds(55), [du1Rlc, triPdcp]() {
                Ptr<Packet> segFirst = CreateUlRlcUmPduForNullSapTest(
                    6,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                    {triPdcp->CreateFragment(0, 20)});
                Ptr<Packet> segLast = CreateUlRlcUmPduForNullSapTest(
                    8,
                    NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {triPdcp->CreateFragment(40, triPdcp->GetSize() - 40)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segFirst, 1, 3});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segLast, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(59), [du1Rlc, triPdcp]() {
                Ptr<Packet> segMid = CreateUlRlcUmPduForNullSapTest(
                    7,
                    NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                    {triPdcp->CreateFragment(20, 20)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segMid, 1, 3});
            });

            // Active target DU2 delivers segmented UL SDU across SN=0 + SN=1 at t=70 ms.
            Simulator::Schedule(MilliSeconds(70), [du2Rlc]() {
                Ptr<Packet> targetPdcp = CreateUlPdcpDataPduForNullSapTest(1, 18, 66, 0x55);
                Ptr<Packet> seg0 = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                    {targetPdcp->CreateFragment(0, 31)});
                Ptr<Packet> seg1 = CreateUlRlcUmPduForNullSapTest(
                    1,
                    NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {targetPdcp->CreateFragment(31, targetPdcp->GetSize() - 31)});
                du2Rlc->GetNrMacSapUser()->ReceivePdu({seg0, 7, 3});
                du2Rlc->GetNrMacSapUser()->ReceivePdu({seg1, 7, 3});
            });

            Simulator::Stop(MilliSeconds(130));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 2U,
                      "Expected 2 UL F1-U packets (no stale DU1 segmented delivery), got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 2U,
                      "Expected 2 UL SDUs at CU PDCP, got " +
                          std::to_string(cuUser.deliveredSizes.size()));
            if (cuUser.deliveredSizes.size() == 2U)
            {
                CheckCond(err,
                          cuUser.deliveredSizes[0] == 64U && cuUser.deliveredMarkers[0] == 0x51,
                          "Pre-HO DU1 segmented SDU mismatch");
                CheckCond(err,
                          cuUser.deliveredSizes[1] == 66U && cuUser.deliveredMarkers[1] == 0x55,
                          "Post-HO DU2 segmented SDU mismatch");
            }
        });
    }

    /**
     * @brief Sub-case 1E: Legacy 10-bit NrRlcAm across SwitchDuBearer() verifying both
     *        (i) active UL bearer with buffered out-of-order AMD PDU + reordering timer expiry +
     *        in-flight gap-fill / segmented AMD DATA PDUs + late STATUS PDU, and
     *        (ii) first in-flight UL AMD DATA PDU SN=0 arriving after SwitchDuBearer().
     */
    void RunSwitchDuLegacyRlcAmTest()
    {
        // Part i: Active UL bearer with out-of-order gap-fill, segmented SDU, timer, and STATUS.
        RunIsolatedSubtest("[1E-i-SwitchDu-LegacyRlcAm-Active]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcAm> du1Rlc = CreateObject<NrRlcAm>();
            Ptr<NrRlcAm> du2Rlc = CreateObject<NrRlcAm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcAm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            for (Ptr<NrRlcAm> rlc : {du1Rlc, du2Rlc})
            {
                rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(30)));
                rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(500)));
                rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(20)));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            du2Rlc->SetRnti(7);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            // Pre-HO: SN=0 delivers; SN=2 buffers and arms NrRlcAm t-Reordering (expires 45 ms).
            Simulator::Schedule(MilliSeconds(5), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcAmDataPduForNullSapTest(
                    0,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(0, 12, 48, 0x61));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(15), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcAmDataPduForNullSapTest(
                    2,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(2, 12, 49, 0x62));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            // Handover at t=20 ms.
            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(10)),
                                    7,
                                    3);
            });

            // Post-HO (t=55 ms, after t-Reordering expiry at 45 ms): gap-fill SN=1 completes
            // SN=1 and buffered SN=2; segmented SN=3+4 and late STATUS PDU also arrive on DU1.
            Simulator::Schedule(MilliSeconds(55), [du1Rlc]() {
                Ptr<Packet> gapPdu = CreateUlRlcAmDataPduForNullSapTest(
                    1,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(1, 12, 47, 0x63));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({gapPdu, 1, 3});

                Ptr<Packet> segPdcp = CreateUlPdcpDataPduForNullSapTest(3, 12, 52, 0x64);
                Ptr<Packet> segFirst = CreateUlRlcAmDataPduForNullSapTest(
                    3,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::NO_LAST_BYTE,
                    segPdcp->CreateFragment(0, 24));
                Ptr<Packet> segLast = CreateUlRlcAmDataPduForNullSapTest(
                    4,
                    NrRlcAmHeader::NO_FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    segPdcp->CreateFragment(24, segPdcp->GetSize() - 24));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segFirst, 1, 3});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({segLast, 1, 3});

                du1Rlc->GetNrMacSapUser()->ReceivePdu({MakeLegacyRlcAmStatusPdu(0, {}), 1, 3});
            });

            // Active DU2 delivers UL AMD DATA PDU at t=75 ms.
            Simulator::Schedule(MilliSeconds(75), [du2Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcAmDataPduForNullSapTest(
                    0,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(1, 12, 50, 0x65));
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});
            });

            Simulator::Stop(MilliSeconds(130));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 2U,
                      "Expected 2 UL F1-U packets, got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 2U,
                      "Expected 2 UL SDUs at CU PDCP, got " +
                          std::to_string(cuUser.deliveredSizes.size()));
            if (cuUser.deliveredSizes.size() == 2U)
            {
                CheckCond(err,
                          cuUser.deliveredSizes[0] == 48U && cuUser.deliveredMarkers[0] == 0x61,
                          "Pre-HO DU1 AM SDU mismatch");
                CheckCond(err,
                          cuUser.deliveredSizes[1] == 50U && cuUser.deliveredMarkers[1] == 0x65,
                          "Post-HO DU2 AM SDU mismatch");
            }
        });

        // Part ii: First in-flight UL AMD DATA PDU SN=0 arrives at detached DU1 across 60 ms
        // NTN UL propagation delay (guaranteed to hit NrRlc::DeliverPdcpPdu even if DU1 was
        // re-established during SwitchDuBearer).
        RunIsolatedSubtest("[1E-ii-SwitchDu-LegacyRlcAm-Sn0]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcAm> du1Rlc = CreateObject<NrRlcAm>();
            Ptr<NrRlcAm> du2Rlc = CreateObject<NrRlcAm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcAm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            du1Rlc->SetRnti(1);
            du1Rlc->SetLcId(3);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetRnti(7);
            du2Rlc->SetLcId(3);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(10)),
                                    7,
                                    3);
            });

            // In-flight UL AMD DATA PDU SN=0 (transmitted at t=10 ms, 60 ms UL propagation delay).
            Simulator::Schedule(MilliSeconds(70), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcAmDataPduForNullSapTest(
                    0,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(0, 12, 46, 0x66));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            // Active DU2 delivers UL AMD DATA PDU SN=0 at t=80 ms.
            Simulator::Schedule(MilliSeconds(80), [du2Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcAmDataPduForNullSapTest(
                    0,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(0, 12, 51, 0x67));
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});
            });

            Simulator::Stop(MilliSeconds(130));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 1U,
                      "Expected 1 UL F1-U packet (only DU2), got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 1U && cuUser.deliveredSizes[0] == 51U &&
                          cuUser.deliveredMarkers[0] == 0x67,
                      "Only active DU2 UL SDU must reach CU PDCP");
        });
    }

    /**
     * @brief Sub-case 1F: Parity check confirming NrNtnRlcAm (18-bit) continues to handle
     *        in-flight UL DATA PDUs and ReassemblyTimer expiry cleanly after SwitchDuBearer().
     */
    void RunSwitchDuNtnRlcAmParityTest()
    {
        RunIsolatedSubtest("[1F-SwitchDu-NtnRlcAmParity]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> du2Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrNtnRlcAm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            for (Ptr<NrNtnRlcAm> rlc : {du1Rlc, du2Rlc})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(30)));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            du2Rlc->SetRnti(7);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(5), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlNtnRlcAmDataPduForNullSapTest(
                    0,
                    CreateUlPdcpDataPduForNullSapTest(0, 18, 44, 0x6A));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });
            Simulator::Schedule(MilliSeconds(10), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlNtnRlcAmDataPduForNullSapTest(
                    2,
                    CreateUlPdcpDataPduForNullSapTest(2, 18, 45, 0x6B));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            Simulator::Schedule(MilliSeconds(20), [f1u, du2Rlc]() {
                f1u->SwitchDuBearer(du2Rlc,
                                    MakeBoundCallback(&ConstantF1DelayProvider, MilliSeconds(10)),
                                    7,
                                    3);
            });

            // ReassemblyTimer expires at t=40 ms; in-flight gap-fill SN=1 arrives at t=50 ms.
            Simulator::Schedule(MilliSeconds(50), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlNtnRlcAmDataPduForNullSapTest(
                    1,
                    CreateUlPdcpDataPduForNullSapTest(1, 18, 46, 0x6C));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            Simulator::Schedule(MilliSeconds(65), [du2Rlc]() {
                Ptr<Packet> pdu = CreateUlNtnRlcAmDataPduForNullSapTest(
                    0,
                    CreateUlPdcpDataPduForNullSapTest(1, 18, 48, 0x6D));
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 2U,
                      "Expected 2 UL F1-U packets for NrNtnRlcAm parity, got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 2U && cuUser.deliveredSizes[0] == 44U &&
                          cuUser.deliveredMarkers[0] == 0x6A && cuUser.deliveredSizes[1] == 48U &&
                          cuUser.deliveredMarkers[1] == 0x6D,
                      "NrNtnRlcAm parity delivered SDU mismatch");
        });
    }

    /**
     * @brief Group 2 (Sub-cases 2A-2C): NrNtnF1UProxy::AttachToBearer() re-binding to a new DU
     *        RLC (nr-ntn-f1-split.cc:191-193) calls m_duRlc->SetNrRlcSapUser(nullptr) on old DU1.
     *        Verify zero SIGSEGV across NrRlcUm (in-order + t-Reordering), NrRlcUm (OOO complete
     *        + segmented), and legacy NrRlcAm while new DU2 delivers UL cleanly.
     */
    void RunAttachToBearerRebindNullSapTests()
    {
        // Sub-case 2A: NrRlcUm (OutOfOrderDelivery=false) in-flight UL + t-Reordering expiry.
        RunIsolatedSubtest("[2A-AttachRebind-UmInOrder]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> du1Rlc = CreateObject<NrRlcUm>();
            Ptr<NrRlcUm> du2Rlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcUm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            for (Ptr<NrRlcUm> rlc : {du1Rlc, du2Rlc})
            {
                rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(false));
                rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(30)));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            du2Rlc->SetRnti(7);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(8));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(5), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(0, 18, 40, 0x71)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });
            // Buffer out-of-order SN=2 to arm t-Reordering before AttachToBearer re-bind.
            Simulator::Schedule(MilliSeconds(15), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    2,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(2, 18, 41, 0x72)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            // Re-bind proxy via AttachToBearer(cuPdcp, du2Rlc) -> detaches du1Rlc to nullptr.
            Simulator::Schedule(MilliSeconds(25), [f1u, cuPdcp, du2Rlc]() {
                f1u->AttachToBearer(cuPdcp, du2Rlc);
            });

            // t-Reordering expires at t=45 ms; in-flight SN=3 also arrives at t=55 ms on DU1.
            Simulator::Schedule(MilliSeconds(55), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    3,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(3, 18, 42, 0x73)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            // Active DU2 delivers UL PDU at t=65 ms.
            Simulator::Schedule(MilliSeconds(65), [du2Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(1, 18, 43, 0x74)});
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 2U,
                      "Expected 2 UL F1-U packets after AttachToBearer re-bind, got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 2U && cuUser.deliveredSizes[0] == 40U &&
                          cuUser.deliveredMarkers[0] == 0x71 && cuUser.deliveredSizes[1] == 43U &&
                          cuUser.deliveredMarkers[1] == 0x74,
                      "AttachToBearer re-bind UM in-order delivered SDU mismatch");
        });

        // Sub-case 2B: NrRlcUm (OutOfOrderDelivery=true) complete + segmented UL after re-bind.
        RunIsolatedSubtest("[2B-AttachRebind-UmOoo]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> du1Rlc = CreateObject<NrRlcUm>();
            Ptr<NrRlcUm> du2Rlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcUm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            for (Ptr<NrRlcUm> rlc : {du1Rlc, du2Rlc})
            {
                rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(true));
                rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(40)));
                rlc->SetLcId(3);
            }
            du1Rlc->SetRnti(1);
            du2Rlc->SetRnti(7);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(8));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(15), [f1u, cuPdcp, du2Rlc]() {
                f1u->AttachToBearer(cuPdcp, du2Rlc);
            });

            // Post-rebind on detached DU1: complete SDU (line 897) + 2-segment SDU (line 986).
            Simulator::Schedule(MilliSeconds(35), [du1Rlc]() {
                Ptr<Packet> completePdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(0, 18, 44, 0x75)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({completePdu, 1, 3});

                Ptr<Packet> segPdcp = CreateUlPdcpDataPduForNullSapTest(1, 18, 54, 0x76);
                Ptr<Packet> seg0 = CreateUlRlcUmPduForNullSapTest(
                    1,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                    {segPdcp->CreateFragment(0, 26)});
                Ptr<Packet> seg1 = CreateUlRlcUmPduForNullSapTest(
                    2,
                    NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {segPdcp->CreateFragment(26, segPdcp->GetSize() - 26)});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({seg0, 1, 3});
                du1Rlc->GetNrMacSapUser()->ReceivePdu({seg1, 1, 3});
            });

            Simulator::Schedule(MilliSeconds(50), [du2Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(0, 18, 49, 0x77)});
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 1U,
                      "Expected 1 UL F1-U packet (only DU2), got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 1U && cuUser.deliveredSizes[0] == 49U &&
                          cuUser.deliveredMarkers[0] == 0x77,
                      "Only active DU2 UL SDU must reach CU PDCP");
        });

        // Sub-case 2C: Legacy NrRlcAm detached via AttachToBearer(cuPdcp, du2Rlc).
        RunIsolatedSubtest("[2C-AttachRebind-LegacyRlcAm]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider du1Mac;
            F1AmLoopbackMacSapProvider du2Mac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcAm> du1Rlc = CreateObject<NrRlcAm>();
            Ptr<NrRlcAm> du2Rlc = CreateObject<NrRlcAm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                du1Mac.CancelPending();
                du2Mac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                for (Ptr<NrRlcAm>* rlcPtr : {&du1Rlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            du1Rlc->SetRnti(1);
            du1Rlc->SetLcId(3);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetRnti(7);
            du2Rlc->SetLcId(3);
            du2Rlc->SetNrMacSapProvider(&du2Mac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(8));
            f1u->AttachToBearer(cuPdcp, du1Rlc);

            Simulator::Schedule(MilliSeconds(15), [f1u, cuPdcp, du2Rlc]() {
                f1u->AttachToBearer(cuPdcp, du2Rlc);
            });

            // In-flight UL AMD DATA PDU SN=0 arrives at detached DU1.
            Simulator::Schedule(MilliSeconds(40), [du1Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcAmDataPduForNullSapTest(
                    0,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(0, 12, 45, 0x78));
                du1Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            Simulator::Schedule(MilliSeconds(55), [du2Rlc]() {
                Ptr<Packet> pdu = CreateUlRlcAmDataPduForNullSapTest(
                    0,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(0, 12, 47, 0x79));
                du2Rlc->GetNrMacSapUser()->ReceivePdu({pdu, 7, 3});
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            CheckCond(err,
                      f1u->GetStats().ulPackets == 1U,
                      "Expected 1 UL F1-U packet (only DU2), got " +
                          std::to_string(f1u->GetStats().ulPackets));
            CheckCond(err,
                      cuUser.deliveredSizes.size() == 1U && cuUser.deliveredSizes[0] == 47U &&
                          cuUser.deliveredMarkers[0] == 0x79,
                      "Only active DU2 AM UL SDU must reach CU PDCP");
        });
    }

    /**
     * @brief Group 3 (Sub-cases 3A-3D): NrNtnF1UProxy::DetachFromBearer() (nr-ntn-f1-split.cc:
     *        147-150) via DoDispose() and ~NrNtnF1UProxy() when CU NrPdcp is already disposed
     *        (!IsCuPdcpAlive()), setting duRlc->SetNrRlcSapUser(nullptr) on a live DU RLC; plus
     *        a positive control verifying healthy detach restores m_realCuPdcpUser cleanly.
     */
    void RunDetachFromBearerNullSapTests()
    {
        // Sub-case 3A: cuPdcp->Dispose() then f1u->Dispose() -> NrRlcUm (in-order + timer).
        RunIsolatedSubtest("[3A-DetachDispose-UmInOrder]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider duMac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> duRlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                duMac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (duRlc)
                {
                    duRlc->SetNrMacSapProvider(nullptr);
                    duRlc->SetNrRlcSapUser(nullptr);
                    duRlc->Dispose();
                    duRlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            duRlc->SetAttribute("OutOfOrderDelivery", BooleanValue(false));
            duRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(30)));
            duRlc->SetRnti(1);
            duRlc->SetLcId(3);
            duRlc->SetNrMacSapProvider(&duMac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, duRlc);

            // Buffer out-of-order SN=1 to arm t-Reordering before teardown.
            Simulator::Schedule(MilliSeconds(10), [duRlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    1,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(1, 18, 40, 0x81)});
                duRlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            // CU PDCP disposes before F1-U proxy -> DetachFromBearer sets duRlc sapUser=nullptr.
            Simulator::Schedule(MilliSeconds(20), [&]() {
                cuPdcp->SetNrPdcpSapUser(nullptr);
                cuPdcp->Dispose();
                f1u->Dispose();
            });

            // t-Reordering expires at t=40 ms; late in-flight SN=2 arrives at t=60 ms.
            Simulator::Schedule(MilliSeconds(60), [duRlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    2,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(2, 18, 42, 0x82)});
                duRlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            Simulator::Stop(MilliSeconds(110));
            Simulator::Run();

            CheckCond(err,
                      cuUser.deliveredSizes.empty(),
                      "No UL SDU must be delivered to disposed CU PDCP");
        });

        // Sub-case 3B: cuPdcp->Dispose() then ~NrNtnF1UProxy() (destructor without DoDispose)
        // on NrRlcUm (OutOfOrderDelivery=true) hitting both line 897 and line 986.
        RunIsolatedSubtest("[3B-DetachDestructor-UmOoo]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider duMac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> duRlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                duMac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (duRlc)
                {
                    duRlc->SetNrMacSapProvider(nullptr);
                    duRlc->SetNrRlcSapUser(nullptr);
                    duRlc->Dispose();
                    duRlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            duRlc->SetAttribute("OutOfOrderDelivery", BooleanValue(true));
            duRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(40)));
            duRlc->SetRnti(1);
            duRlc->SetLcId(3);
            duRlc->SetNrMacSapProvider(&duMac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, duRlc);

            // Destroy f1u via refcount drop after cuPdcp->Dispose() -> ~NrNtnF1UProxy() calls
            // DetachFromBearer() which sets duRlc->SetNrRlcSapUser(nullptr).
            Simulator::Schedule(MilliSeconds(15), [&]() {
                cuPdcp->SetNrPdcpSapUser(nullptr);
                cuPdcp->Dispose();
                f1u = nullptr;
            });

            // In-flight complete PDU (line 897) and 2-segment PDU (line 986) arrive at t=35 ms.
            Simulator::Schedule(MilliSeconds(35), [duRlc]() {
                Ptr<Packet> completePdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(0, 18, 44, 0x83)});
                duRlc->GetNrMacSapUser()->ReceivePdu({completePdu, 1, 3});

                Ptr<Packet> segPdcp = CreateUlPdcpDataPduForNullSapTest(1, 18, 52, 0x84);
                Ptr<Packet> seg0 = CreateUlRlcUmPduForNullSapTest(
                    1,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                    {segPdcp->CreateFragment(0, 25)});
                Ptr<Packet> seg1 = CreateUlRlcUmPduForNullSapTest(
                    2,
                    NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {segPdcp->CreateFragment(25, segPdcp->GetSize() - 25)});
                duRlc->GetNrMacSapUser()->ReceivePdu({seg0, 1, 3});
                duRlc->GetNrMacSapUser()->ReceivePdu({seg1, 1, 3});
            });

            Simulator::Stop(MilliSeconds(90));
            Simulator::Run();

            CheckCond(err,
                      cuUser.deliveredSizes.empty(),
                      "No UL SDU must be delivered after CU PDCP disposal and proxy destruction");
        });

        // Sub-case 3C: cuPdcp->Dispose() then f1u->Dispose() on legacy NrRlcAm.
        RunIsolatedSubtest("[3C-DetachDispose-LegacyRlcAm]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider duMac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcAm> duRlc = CreateObject<NrRlcAm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                duMac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (duRlc)
                {
                    duRlc->SetNrMacSapProvider(nullptr);
                    duRlc->SetNrRlcSapUser(nullptr);
                    duRlc->Dispose();
                    duRlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(12));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            duRlc->SetRnti(1);
            duRlc->SetLcId(3);
            duRlc->SetNrMacSapProvider(&duMac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, duRlc);

            Simulator::Schedule(MilliSeconds(15), [&]() {
                cuPdcp->SetNrPdcpSapUser(nullptr);
                cuPdcp->Dispose();
                f1u->Dispose();
            });

            // In-flight UL AMD DATA PDU SN=0 arrives after DetachFromBearer().
            Simulator::Schedule(MilliSeconds(40), [duRlc]() {
                Ptr<Packet> pdu = CreateUlRlcAmDataPduForNullSapTest(
                    0,
                    NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                    CreateUlPdcpDataPduForNullSapTest(0, 12, 46, 0x85));
                duRlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            Simulator::Stop(MilliSeconds(90));
            Simulator::Run();

            CheckCond(err,
                      cuUser.deliveredSizes.empty(),
                      "No UL SDU must be delivered to disposed CU PDCP");
        });

        // Sub-case 3D (positive control): Healthy DetachFromBearer() when BOTH cuPdcp and duRlc
        // are alive restores m_realCuPdcpUser so subsequent UL PDUs still reach CU PDCP directly.
        RunIsolatedSubtest("[3D-HealthyDetach-RestoresSap]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider duMac;
            RecordingUePdcpSapUser cuUser;
            Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
            Ptr<NrRlcUm> duRlc = CreateObject<NrRlcUm>();
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                duMac.CancelPending();
                if (f1u)
                {
                    f1u->Dispose();
                    f1u = nullptr;
                }
                if (cuPdcp)
                {
                    cuPdcp->SetNrPdcpSapUser(nullptr);
                    cuPdcp->SetNrRlcSapProvider(nullptr);
                    cuPdcp->Dispose();
                    cuPdcp = nullptr;
                }
                if (duRlc)
                {
                    duRlc->SetNrMacSapProvider(nullptr);
                    duRlc->SetNrRlcSapUser(nullptr);
                    duRlc->Dispose();
                    duRlc = nullptr;
                }
                Simulator::Destroy();
            });

            cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
            cuPdcp->SetRnti(1);
            cuPdcp->SetLcId(3);
            cuPdcp->SetNrPdcpSapUser(&cuUser);

            duRlc->SetAttribute("OutOfOrderDelivery", BooleanValue(false));
            duRlc->SetRnti(1);
            duRlc->SetLcId(3);
            duRlc->SetNrMacSapProvider(&duMac);

            f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
            f1u->SetFixedOneWayDelay(MilliSeconds(10));
            f1u->AttachToBearer(cuPdcp, duRlc);

            Simulator::Schedule(MilliSeconds(15), [f1u]() { f1u->Dispose(); });

            Simulator::Schedule(MilliSeconds(25), [duRlc]() {
                Ptr<Packet> pdu = CreateUlRlcUmPduForNullSapTest(
                    0,
                    NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                    {CreateUlPdcpDataPduForNullSapTest(0, 18, 53, 0x86)});
                duRlc->GetNrMacSapUser()->ReceivePdu({pdu, 1, 3});
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            CheckCond(err,
                      cuUser.deliveredSizes.size() == 1U && cuUser.deliveredSizes[0] == 53U &&
                          cuUser.deliveredMarkers[0] == 0x86,
                      "Healthy DetachFromBearer must restore direct DU RLC -> CU PDCP UL delivery");
        });
    }

    /**
     * @brief Group 4 (Sub-cases 4A-4C): Direct unit contract for NrRlcUm (in-order & OOO) and
     *        NrRlcAm with SetNrRlcSapUser(nullptr), followed by re-attaching a valid NrRlcSapUser
     *        sink to confirm state-machine consistency and byte-exact subsequent SDU delivery.
     */
    void RunDirectNullSapAndReattachContractTests()
    {
        // Sub-case 4A: Direct NrRlcUm (OutOfOrderDelivery=false) + re-attachment.
        RunIsolatedSubtest("[4A-DirectNullSap-UmInOrder]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider mac;
            NullSapGuardRecordingRlcSapUser sink;
            Ptr<NrRlcUm> rlc = CreateObject<NrRlcUm>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                mac.CancelPending();
                if (rlc)
                {
                    rlc->SetNrMacSapProvider(nullptr);
                    rlc->SetNrRlcSapUser(nullptr);
                    rlc->Dispose();
                    rlc = nullptr;
                }
                Simulator::Destroy();
            });

            rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(false));
            rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(20)));
            rlc->SetRnti(1);
            rlc->SetLcId(3);
            rlc->SetNrMacSapProvider(&mac);
            rlc->SetNrRlcSapUser(nullptr);

            // In-order complete (SN=0), segmented (SN=1+2), and timer-flushed out-of-order (SN=4).
            Simulator::Schedule(MilliSeconds(5), [rlc]() {
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         0,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {CreateMarkedSdu(30, 0x11)}),
                     1,
                     3});
                Ptr<Packet> segSdu = CreateMarkedSdu(40, 0x12);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         1,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                         {segSdu->CreateFragment(0, 18)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         2,
                         NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {segSdu->CreateFragment(18, 22)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         4,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {CreateMarkedSdu(32, 0x13)}),
                     1,
                     3});
            });

            // At t=35 ms (after t-Reordering flushed SN=4 -> VR(UR)=5, VR(UH)=5):
            // buffer SN=6 then advance window with SN=518 -> ReassembleOutsideWindow evicts SN=6.
            Simulator::Schedule(MilliSeconds(35), [rlc]() {
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         6,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {CreateMarkedSdu(34, 0x14)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         518,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {CreateMarkedSdu(36, 0x15)}),
                     1,
                     3});
            });

            // At t=65 ms (after t-Reordering flushed SN=518 -> VR(UR)=519, VR(UH)=519):
            // re-attach valid sink and deliver SN=519.
            Simulator::Schedule(MilliSeconds(65), [rlc, &sink]() {
                rlc->SetNrRlcSapUser(&sink);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         519,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {CreateMarkedSdu(44, 0x77)}),
                     1,
                     3});
            });

            Simulator::Stop(MilliSeconds(90));
            Simulator::Run();

            CheckCond(err,
                      sink.sizes.size() == 1U && sink.sizes[0] == 44U && sink.firstBytes[0] == 0x77,
                      "NrRlcUm (in-order) must deliver SN=519 cleanly after re-attaching sapUser");
        });

        // Sub-case 4B: Direct NrRlcUm (OutOfOrderDelivery=true) + re-attachment.
        RunIsolatedSubtest("[4B-DirectNullSap-UmOoo]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider mac;
            NullSapGuardRecordingRlcSapUser sink;
            Ptr<NrRlcUm> rlc = CreateObject<NrRlcUm>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                mac.CancelPending();
                if (rlc)
                {
                    rlc->SetNrMacSapProvider(nullptr);
                    rlc->SetNrRlcSapUser(nullptr);
                    rlc->Dispose();
                    rlc = nullptr;
                }
                Simulator::Destroy();
            });

            rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(true));
            rlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(40)));
            rlc->SetRnti(1);
            rlc->SetLcId(3);
            rlc->SetNrMacSapProvider(&mac);
            rlc->SetNrRlcSapUser(nullptr);

            Simulator::Schedule(MilliSeconds(5), [rlc]() {
                // SN=0 complete (line 897), SN=1 concatenated 2 SDUs (line 897).
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         0,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {CreateMarkedSdu(28, 0x21)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         1,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {CreateMarkedSdu(20, 0x22), CreateMarkedSdu(22, 0x23)}),
                     1,
                     3});

                // SN=2+3 forward 2-segment (line 986).
                Ptr<Packet> fwdSdu = CreateMarkedSdu(40, 0x24);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         2,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                         {fwdSdu->CreateFragment(0, 19)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         3,
                         NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {fwdSdu->CreateFragment(19, 21)}),
                     1,
                     3});

                // SN=5 then SN=4 reverse 2-segment (line 986).
                Ptr<Packet> revSdu = CreateMarkedSdu(42, 0x25);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         5,
                         NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {revSdu->CreateFragment(20, 22)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         4,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                         {revSdu->CreateFragment(0, 20)}),
                     1,
                     3});

                // SN=6 FIRST, SN=8 LAST, SN=7 MIDDLE 3-segment chain (line 986).
                Ptr<Packet> triSdu = CreateMarkedSdu(48, 0x26);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         6,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                         {triSdu->CreateFragment(0, 16)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         8,
                         NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {triSdu->CreateFragment(32, 16)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         7,
                         NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                         {triSdu->CreateFragment(16, 16)}),
                     1,
                     3});
            });

            // Re-attach valid sink and deliver complete SN=9 + segmented SN=10+11.
            Simulator::Schedule(MilliSeconds(20), [rlc, &sink]() {
                rlc->SetNrRlcSapUser(&sink);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         9,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {CreateMarkedSdu(40, 0x88)}),
                     1,
                     3});
                Ptr<Packet> postSeg = CreateMarkedSdu(50, 0x89);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         10,
                         NrRlcHeader::FIRST_BYTE | NrRlcHeader::NO_LAST_BYTE,
                         {postSeg->CreateFragment(0, 20)}),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcUmPduForNullSapTest(
                         11,
                         NrRlcHeader::NO_FIRST_BYTE | NrRlcHeader::LAST_BYTE,
                         {postSeg->CreateFragment(20, 30)}),
                     1,
                     3});
            });

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();

            CheckCond(err,
                      sink.sizes.size() == 2U && sink.sizes[0] == 40U &&
                          sink.firstBytes[0] == 0x88 && sink.sizes[1] == 50U &&
                          sink.firstBytes[1] == 0x89,
                      "NrRlcUm (OOO) must deliver complete and segmented SDUs after re-attach");
        });

        // Sub-case 4C: Direct legacy NrRlcAm + re-attachment.
        RunIsolatedSubtest("[4C-DirectNullSap-LegacyRlcAm]", [](std::ostringstream& err) {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            F1AmLoopbackMacSapProvider mac;
            NullSapGuardRecordingRlcSapUser sink;
            Ptr<NrRlcAm> rlc = CreateObject<NrRlcAm>();

            ScopedLambdaCleanupGuard cleanup([&]() {
                mac.CancelPending();
                if (rlc)
                {
                    rlc->SetNrMacSapProvider(nullptr);
                    rlc->SetNrRlcSapUser(nullptr);
                    rlc->Dispose();
                    rlc = nullptr;
                }
                Simulator::Destroy();
            });

            rlc->SetRnti(1);
            rlc->SetLcId(3);
            rlc->SetNrMacSapProvider(&mac);
            rlc->SetNrRlcSapUser(nullptr);

            Simulator::Schedule(MilliSeconds(5), [rlc]() {
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcAmDataPduForNullSapTest(
                         0,
                         NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                         CreateMarkedSdu(30, 0x31)),
                     1,
                     3});
                Ptr<Packet> segSdu = CreateMarkedSdu(38, 0x32);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcAmDataPduForNullSapTest(
                         1,
                         NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::NO_LAST_BYTE,
                         segSdu->CreateFragment(0, 17)),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcAmDataPduForNullSapTest(
                         2,
                         NrRlcAmHeader::NO_FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                         segSdu->CreateFragment(17, 21)),
                     1,
                     3});
                // Out-of-order SN=4 then gap-fill SN=3.
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcAmDataPduForNullSapTest(
                         4,
                         NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                         CreateMarkedSdu(34, 0x34)),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcAmDataPduForNullSapTest(
                         3,
                         NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                         CreateMarkedSdu(33, 0x33)),
                     1,
                     3});
                rlc->GetNrMacSapUser()->ReceivePdu({MakeLegacyRlcAmStatusPdu(0, {}), 1, 3});
            });

            Simulator::Schedule(MilliSeconds(20), [rlc, &sink]() {
                rlc->SetNrRlcSapUser(&sink);
                rlc->GetNrMacSapUser()->ReceivePdu(
                    {CreateUlRlcAmDataPduForNullSapTest(
                         5,
                         NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE,
                         CreateMarkedSdu(45, 0x99)),
                     1,
                     3});
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            CheckCond(err,
                      sink.sizes.size() == 1U && sink.sizes[0] == 45U && sink.firstBytes[0] == 0x99,
                      "NrRlcAm must deliver SN=5 cleanly after re-attaching sapUser");
        });
    }

    void DoRun() override
    {
        RunSwitchDuUmInOrderInFlightTest();
        RunSwitchDuUmReorderingTimerExpiryTest();
        RunSwitchDuUmOooCompleteTest();
        RunSwitchDuUmOooSegmentedTest();
        RunSwitchDuLegacyRlcAmTest();
        RunSwitchDuNtnRlcAmParityTest();
        RunAttachToBearerRebindNullSapTests();
        RunDetachFromBearerNullSapTests();
        RunDirectNullSapAndReattachContractTests();
    }
};

/**
 * @ingroup tests
 * @brief Per-(RNTI, LCID) MAC SAP spy recording non-zero BufferStatusReport timestamps across
 *        SRB0, SRB1, and DRB logical channels without aborting on removed UEs.
 */
class SyncDrbPerLcidMacSpy : public NrMacSapProvider
{
  public:
    void TransmitPdu(TransmitPduParameters /*params*/) override
    {
    }

    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        if (params.txQueueSize == 0 && params.retxQueueSize == 0 && params.statusPduSize == 0)
        {
            return;
        }
        if (activeRntis.find(params.rnti) == activeRntis.end())
        {
            ++bsrForRemovedUeCount;
            return;
        }
        bsrTimesByKey[{params.rnti, params.lcid}].push_back(Simulator::Now());
    }

    std::set<uint16_t> activeRntis; ///< Active UE RNTIs synced from CCM
    std::map<std::pair<uint16_t, uint8_t>, std::vector<Time>>
        bsrTimesByKey;              ///< Non-zero BSR arrival timestamps keyed by (rnti, lcid)
    uint32_t bsrForRemovedUeCount{0}; ///< Stale BSRs targeting removed RNTIs
};

/**
 * @ingroup tests
 * @brief Per-(RNTI, LCID) PDCP SAP user spy recording UL PDCP SDU delivery timestamps.
 */
class SyncDrbPerLcidPdcpSpy : public NrPdcpSapUser
{
  public:
    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        ulTimesByKey[{params.rnti, params.lcid}].push_back(Simulator::Now());
    }

    std::map<std::pair<uint16_t, uint8_t>, std::vector<Time>>
        ulTimesByKey; ///< UL SDU arrival timestamps keyed by (rnti, lcid)
};

/**
 * @ingroup tests
 * @brief CMAC SAP stub returning ASN.1-valid RACH parameters for Real RRC header encoding.
 */
class SyncDrbCmacStub : public NrGnbCmacSapProvider
{
  public:
    void ConfigureMac(uint16_t /*ulBandwidth*/, uint16_t /*dlBandwidth*/) override
    {
    }

    void AddUe(uint16_t /*rnti*/) override
    {
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    void AddLc(LcInfo /*lcinfo*/, NrMacSapUser* /*msu*/) override
    {
    }

    void ReconfigureLc(LcInfo /*lcinfo*/) override
    {
    }

    void ReleaseLc(uint16_t /*rnti*/, uint8_t /*lcid*/) override
    {
    }

    void UeUpdateConfigurationReq(UeConfig /*params*/) override
    {
    }

    RachConfig GetRachConfig() override
    {
        RachConfig cfg{};
        cfg.numberOfRaPreambles = 52;
        cfg.preambleTransMax = 50;
        cfg.raResponseWindowSize = 3;
        cfg.connEstFailCount = 1;
        return cfg;
    }

    AllocateNcRaPreambleReturnValue AllocateNcRaPreamble(uint16_t /*rnti*/) override
    {
        AllocateNcRaPreambleReturnValue ret{};
        ret.valid = true;
        ret.raPreambleId = 55;
        ret.raPrachMaskIndex = 0;
        return ret;
    }

    bool IsMaxSrsReached() const override
    {
        return false;
    }
};

/**
 * @ingroup tests
 * @brief CCM SAP spy syncing UE lifecycle membership to SyncDrbPerLcidMacSpy.
 */
class SyncDrbCcmSpy : public NrCcmRrcSapProvider
{
  public:
    /**
     * Constructor.
     *
     * @param macSpy Companion MAC spy tracking active RNTIs.
     */
    explicit SyncDrbCcmSpy(SyncDrbPerLcidMacSpy* macSpy)
        : m_macSpy(macSpy)
    {
    }

    void ReportUeMeas(uint16_t /*rnti*/, NrRrcSap::MeasResults /*measResults*/) override
    {
    }

    void AddUe(uint16_t rnti, uint8_t /*state*/) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeRntis.insert(rnti);
        }
    }

    void AddLc(NrGnbCmacSapProvider::LcInfo /*lcInfo*/, NrMacSapUser* /*msu*/) override
    {
    }

    void RemoveUe(uint16_t rnti) override
    {
        if (m_macSpy)
        {
            m_macSpy->activeRntis.erase(rnti);
        }
    }

    std::vector<LcsConfig> SetupDataRadioBearer(NrQosFlow flow,
                                                uint8_t /*qfi*/,
                                                uint16_t rnti,
                                                uint8_t lcid,
                                                uint8_t lcGroup,
                                                NrMacSapUser* msu) override
    {
        LcsConfig cfg{};
        cfg.componentCarrierId = 0;
        cfg.lc.rnti = rnti;
        cfg.lc.lcId = lcid;
        cfg.lc.lcGroup = lcGroup;
        cfg.lc.fiveQi = flow.fiveQi;
        cfg.lc.resourceType = flow.GetResourceType();
        cfg.msu = msu;
        return {cfg};
    }

    std::vector<uint8_t> ReleaseDataRadioBearer(uint16_t /*rnti*/, uint8_t /*lcid*/) override
    {
        return {0};
    }

    NrMacSapUser* ConfigureSignalBearer(NrGnbCmacSapProvider::LcInfo /*lcInfo*/,
                                        NrMacSapUser* rlcMacSapUser) override
    {
        return rlcMacSapUser;
    }

    void RegisterSignalBearer(uint16_t /*rnti*/,
                              uint8_t /*lcid*/,
                              NrMacSapUser* /*rlcMacSapUser*/) override
    {
    }

  private:
    SyncDrbPerLcidMacSpy* m_macSpy{nullptr}; ///< Companion MAC spy tracking active RNTIs
};

/**
 * @ingroup tests
 * @brief X2 SAP spy recording HandoverRequest, HandoverRequestAck, and HandoverCancel counts.
 */
class SyncDrbX2Spy : public NrEpcX2SapProvider
{
  public:
    void SendHandoverRequest(HandoverRequestParams /*params*/) override
    {
        ++hoReqCount;
    }

    void SendHandoverRequestAck(HandoverRequestAckParams params) override
    {
        ++hoReqAckCount;
        lastNewGnbUeX2apId = params.newGnbUeX2apId;
    }

    void SendHandoverPreparationFailure(HandoverPreparationFailureParams /*params*/) override
    {
    }

    void SendSnStatusTransfer(SnStatusTransferParams /*params*/) override
    {
        ++snStatusCount;
    }

    void SendUeContextRelease(UeContextReleaseParams /*params*/) override
    {
    }

    void SendLoadInformation(LoadInformationParams /*params*/) override
    {
    }

    void SendResourceStatusUpdate(ResourceStatusUpdateParams /*params*/) override
    {
    }

    void SendUeData(UeDataParams /*params*/) override
    {
    }

    void SendHandoverCancel(HandoverCancelParams /*params*/) override
    {
        ++hoCancelCount;
    }

    uint32_t hoReqCount{0};          ///< HandoverRequest count
    uint32_t hoReqAckCount{0};       ///< HandoverRequestAck count
    uint32_t snStatusCount{0};       ///< SnStatusTransfer count
    uint32_t hoCancelCount{0};       ///< HandoverCancel count
    uint16_t lastNewGnbUeX2apId{0};  ///< Latest allocated target RNTI
};

/**
 * @ingroup tests
 * @brief RAII unit harness hosting real NrGnbNetDevice, NrGnbRrc, NrGnbRrcProtocolReal, and
 *        NrNtnF1SplitManager for synchronous DrbCreated and F1-C RRCSetup cancellation tests.
 */
struct SyncDrbF1UnitHarness
{
    SyncDrbPerLcidMacSpy macSpy;           ///< Per-(RNTI, LCID) MAC BSR spy
    SyncDrbPerLcidPdcpSpy pdcpSpy;         ///< Per-(RNTI, LCID) UL PDCP SDU spy
    SyncDrbCmacStub cmacStub;              ///< ASN.1-valid CMAC stub
    F1MgrStubCphySapProvider cphyStub;     ///< CPHY stub
    SyncDrbCcmSpy ccmSpy{&macSpy};         ///< CCM spy
    F1MgrSpyS1SapProvider s1Spy;           ///< S1 SAP spy
    SyncDrbX2Spy x2Spy;                    ///< X2 SAP spy
    RecordingGnbRrcSapUser rrcUserSpy;     ///< Optional spy RRC SAP user when not using real RRC

    Ptr<NrGnbNetDevice> gnbDev;            ///< gNB device under test
    Ptr<NrGnbRrc> gnbRrc;                  ///< Real gNB RRC under test
    Ptr<nr::NrGnbRrcProtocolReal> proto;   ///< Aggregated real gNB RRC protocol
    Ptr<BandwidthPartGnb> bwp;             ///< Configured single BWP (cellId=1, FR1 10 MHz)
    Ptr<NrNtnF1SplitManager> f1Mgr;        ///< F1 split manager under test

    uint32_t nextTeid{500};                ///< Monotonic S1-U TEID allocator

    /**
     * @brief Initialize standalone real NrGnbRrc and optionally install NrNtnF1SplitManager.
     *
     * @param f1Delay Configured F1-C and F1-U one-way feeder delay.
     * @param duDesiredBufferBytes DDDS DU desired buffer budget [bytes] for created F1-U proxies.
     * @param dddsInterval DDDS feedback report interval for created F1-U proxies.
     * @param useRealRrcProtocol If true, bind real NrGnbRrcProtocolReal (SRB0/SRB1 PDCP+RLC-AM);
     *        otherwise bind RecordingGnbRrcSapUser.
     * @param installF1Mgr If true, install NrNtnF1SplitManager immediately during Init().
     */
    void Init(Time f1Delay,
              uint32_t duDesiredBufferBytes = 262144,
              Time dddsInterval = MilliSeconds(10),
              bool useRealRrcProtocol = false,
              bool installF1Mgr = true)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        gnbDev = CreateObject<NrGnbNetDevice>();
        gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                             PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));

        gnbRrc = CreateObject<NrGnbRrc>();
        gnbRrc->GetNrCcmRrcSapUser()->SetNumberOfComponentCarriers(1);
        gnbRrc->SetAttribute("QosFlowToRlcMapping", EnumValue(NrGnbRrc::RLC_AM_ALWAYS));
        gnbRrc->SetAttribute("EnableRachLessHandover", BooleanValue(true));

        proto = CreateObject<nr::NrGnbRrcProtocolReal>();
        gnbRrc->AggregateObject(proto);

        gnbRrc->SetNrGnbCmacSapProvider(&cmacStub, 0);
        gnbRrc->SetNrGnbCphySapProvider(&cphyStub, 0);
        gnbRrc->SetNrCcmRrcSapProvider(&ccmSpy);
        gnbRrc->SetNrMacSapProvider(&macSpy);
        gnbRrc->SetS1SapProvider(&s1Spy);
        gnbRrc->SetEpcX2SapProvider(&x2Spy);
        if (useRealRrcProtocol)
        {
            gnbRrc->SetNrGnbRrcSapUser(proto->GetNrGnbRrcSapUser());
            proto->SetNrGnbRrcSapProvider(gnbRrc->GetNrGnbRrcSapProvider());
        }
        else
        {
            gnbRrc->SetNrGnbRrcSapUser(&rrcUserSpy);
        }

        bwp = CreateObject<BandwidthPartGnb>();
        bwp->SetCellId(1);
        bwp->SetBwpId(0);
        bwp->SetDlBandwidth(100);
        bwp->SetUlBandwidth(100);
        bwp->SetArfcn(422000);
        Ptr<NrGnbPhy> phy = CreateObject<NrGnbPhy>();
        Ptr<NrGnbMac> mac = CreateObject<NrGnbMac>();
        Ptr<NrMacSchedulerTdmaRR> sched = CreateObject<NrMacSchedulerTdmaRR>();
        phy->SetPhySapUser(mac->GetPhySapUser());
        mac->SetNrMacSchedSapProvider(sched->GetMacSchedSapProvider());
        sched->SetMacSchedSapUser(mac->GetNrMacSchedSapUser());
        bwp->SetPhy(phy);
        bwp->SetMac(mac);
        bwp->SetNrMacScheduler(sched);
        std::map<uint8_t, Ptr<BandwidthPartGnb>> ccMap;
        ccMap[0] = bwp;
        gnbRrc->ConfigureCarriers(ccMap);
        gnbRrc->ConfigureCell(ccMap);

        gnbDev->SetRrc(gnbRrc);

        if (installF1Mgr)
        {
            InstallManager(f1Delay, duDesiredBufferBytes, dddsInterval);
        }
    }

    /**
     * @brief Create and install NrNtnF1SplitManager on @ref gnbDev with the requested parameters.
     *
     * @param f1Delay Configured F1-C and F1-U one-way feeder delay.
     * @param duDesiredBufferBytes DDDS DU desired buffer budget [bytes].
     * @param dddsInterval DDDS feedback report interval.
     * @return True if Install() succeeded.
     */
    bool InstallManager(Time f1Delay,
                        uint32_t duDesiredBufferBytes = 262144,
                        Time dddsInterval = MilliSeconds(10))
    {
        f1Mgr = CreateObject<NrNtnF1SplitManager>();
        f1Mgr->SetAttribute("DuDesiredBufferBytes", UintegerValue(duDesiredBufferBytes));
        f1Mgr->SetAttribute("DddsReportInterval", TimeValue(dddsInterval));
        f1Mgr->SetFixedOneWayDelay(f1Delay);
        return f1Mgr->Install(gnbDev);
    }

    /**
     * @brief Issue DataRadioBearerSetupRequest for (@p rnti, @p qfi).
     *
     * @param rnti Target UE C-RNTI.
     * @param qfi 5G QoS Flow Identifier (1 or 3..30).
     */
    void SetupDrb(uint16_t rnti, uint8_t qfi)
    {
        NrEpcGnbS1SapUser::DataRadioBearerSetupRequestParameters drbReq{};
        drbReq.rnti = rnti;
        drbReq.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
        drbReq.qfi = qfi;
        drbReq.gtpTeid = nextTeid++;
        drbReq.transportLayerAddress = Ipv4Address("10.0.0.1");
        gnbRrc->GetS1SapUser()->DataRadioBearerSetupRequest(drbReq);
    }

    /**
     * @brief Send a DL data packet through NrGnbRrc::SendData() tagged with (@p rnti, @p qfi).
     *
     * @param rnti Target UE C-RNTI.
     * @param qfi Target QoS Flow Identifier.
     * @param sizeBytes Payload size in bytes.
     * @param marker Deterministic fill byte.
     */
    void SendDlPacket(uint16_t rnti, uint8_t qfi, uint32_t sizeBytes, uint8_t marker)
    {
        Ptr<Packet> pkt = CreateMarkedSdu(sizeBytes, marker);
        NrQosFlowTag tag(rnti, qfi);
        pkt->AddPacketTag(tag);
        gnbRrc->SendData(pkt);
    }

    /**
     * @brief Bind @ref pdcpSpy as NrPdcpSapUser on a specific DRB so UL arrival times are recorded.
     *
     * @param rnti Target UE C-RNTI.
     * @param drbId Target DRB identity.
     */
    void BindUlSpyOnDrb(uint16_t rnti, uint8_t drbId)
    {
        Ptr<NrUeManager> ueMgr = gnbRrc->GetUeManager(rnti);
        if (!ueMgr)
        {
            return;
        }
        const auto& drbMap = ueMgr->GetDrbMap();
        auto it = drbMap.find(drbId);
        if (it != drbMap.end() && it->second && it->second->m_pdcp)
        {
            it->second->m_pdcp->SetNrPdcpSapUser(&pdcpSpy);
        }
    }

    /**
     * @brief Find the F1-U proxy matching a specific (@p rnti, @p drbId) bearer pair.
     *
     * @param rnti Target UE C-RNTI.
     * @param drbId Target DRB identity.
     * @return Matching NrNtnF1UProxy, or nullptr if no proxy is attached to that DRB.
     */
    Ptr<NrNtnF1UProxy> FindProxyForDrb(uint16_t rnti, uint8_t drbId) const
    {
        if (!f1Mgr || !gnbRrc || !gnbRrc->HasUeManager(rnti))
        {
            return nullptr;
        }
        Ptr<NrUeManager> ueMgr = gnbRrc->GetUeManager(rnti);
        const auto& drbMap = ueMgr->GetDrbMap();
        auto it = drbMap.find(drbId);
        if (it == drbMap.end() || !it->second)
        {
            return nullptr;
        }
        for (const auto& proxy : f1Mgr->GetF1UProxies())
        {
            if (proxy && proxy->MatchesBearer(it->second->m_pdcp, it->second->m_rlc))
            {
                return proxy;
            }
        }
        return nullptr;
    }

    /**
     * @brief Attach a UE through RRC Connection Setup, default DRB 3 (QFI 1), Initial Context
     *        Setup, and RRC Reconfiguration Complete using ScheduleNow sequencing to match
     *        MemberNrGnbRrcSapProvider's asynchronous dispatch.
     *
     * @param imsi UE International Mobile Subscriber Identity.
     * @return Assigned UE C-RNTI.
     */
    uint16_t AttachUeConnectedWithDefaultDrb(uint64_t imsi)
    {
        const uint16_t rnti = gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();

        NrRrcSap::RrcConnectionRequest req{};
        req.ueIdentity = imsi;
        gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);

        NrRrcSap::RrcConnectionSetupCompleted sc{};
        sc.rrcTransactionIdentifier = 0;
        gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti, sc);

        Simulator::ScheduleNow([this, rnti]() {
            SetupDrb(rnti, 1);
            NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ctx{};
            ctx.rnti = rnti;
            gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ctx);

            NrRrcSap::RrcConnectionReconfigurationCompleted rc{};
            rc.rrcTransactionIdentifier = 0;
            gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionReconfigurationCompleted(rnti, rc);
        });
        return rnti;
    }

    /**
     * @brief Dispose all ns-3 objects and destroy Simulator before stack spies unwind.
     */
    ~SyncDrbF1UnitHarness()
    {
        if (f1Mgr)
        {
            for (auto& p : f1Mgr->GetF1UProxies())
            {
                if (p)
                {
                    p->Dispose();
                }
            }
            if (auto f1c = f1Mgr->GetF1CProxy())
            {
                f1c->Dispose();
            }
            f1Mgr->Dispose();
            f1Mgr = nullptr;
        }
        if (gnbRrc)
        {
            for (const auto& [rnti, ueMgr] : gnbRrc->GetUeMap())
            {
                if (!ueMgr)
                {
                    continue;
                }
                for (const auto& [drbId, drbInfo] : ueMgr->GetDrbMap())
                {
                    if (drbInfo && drbInfo->m_pdcp)
                    {
                        drbInfo->m_pdcp->SetNrPdcpSapUser(nullptr);
                    }
                    if (drbInfo && drbInfo->m_rlc)
                    {
                        drbInfo->m_rlc->SetNrMacSapProvider(nullptr);
                    }
                }
                PointerValue srb1Val;
                ueMgr->GetAttribute("Srb1", srb1Val);
                if (auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>())
                {
                    if (srb1->m_rlc)
                    {
                        srb1->m_rlc->SetNrMacSapProvider(nullptr);
                    }
                }
                if (auto srb0 = ueMgr->GetSrb0())
                {
                    if (srb0->m_rlc)
                    {
                        srb0->m_rlc->SetNrMacSapProvider(nullptr);
                    }
                }
            }
            gnbRrc->SetNrGnbRrcSapUser(nullptr);
            gnbRrc->SetNrMacSapProvider(nullptr);
            gnbRrc->SetNrCcmRrcSapProvider(nullptr);
            gnbRrc->SetS1SapProvider(nullptr);
            gnbRrc->SetEpcX2SapProvider(nullptr);
        }
        if (proto)
        {
            proto->SetNrGnbRrcSapProvider(nullptr);
            proto = nullptr;
        }
        if (bwp)
        {
            if (auto sched = bwp->GetScheduler())
            {
                sched->Dispose();
            }
            if (auto phy = bwp->GetPhy())
            {
                phy->Dispose();
            }
            if (auto mac = bwp->GetMac())
            {
                mac->Dispose();
            }
            bwp->Dispose();
            bwp = nullptr;
        }
        if (gnbDev)
        {
            gnbDev->Dispose();
            gnbDev = nullptr;
        }
        gnbRrc = nullptr;
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Detailed ordered DL RRC spy capturing message type, RNTI, transaction ID, handover flag,
 *        and delivery timestamp for NrNtnF1CProxy::SendRrcConnectionSetup cancellation tests.
 */
class OrderTrackingGnbRrcSapUser : public NrGnbRrcSapUser
{
  public:
    enum class MsgKind
    {
        SETUP,
        RECONFIGURATION,
        REESTABLISHMENT,
        REESTABLISHMENT_REJECT,
        RELEASE,
        REJECT
    };

    struct Record
    {
        MsgKind kind;
        uint16_t rnti{0};
        Time time{Seconds(0)};
        uint8_t txId{0};
        bool hasMobilityControlInfo{false};
    };

    void SetupUe(uint16_t /*rnti*/, SetupUeParameters /*params*/) override
    {
    }

    void RemoveUe(uint16_t /*rnti*/) override
    {
    }

    void SendSystemInformation(uint16_t /*cellId*/, SystemInformation /*msg*/) override
    {
    }

    void SendRrcConnectionSetup(uint16_t rnti, RrcConnectionSetup msg) override
    {
        records.push_back(
            {MsgKind::SETUP, rnti, Simulator::Now(), msg.rrcTransactionIdentifier, false});
    }

    void SendRrcConnectionReconfiguration(uint16_t rnti, RrcConnectionReconfiguration msg) override
    {
        records.push_back({MsgKind::RECONFIGURATION,
                           rnti,
                           Simulator::Now(),
                           msg.rrcTransactionIdentifier,
                           msg.haveMobilityControlInfo});
    }

    void SendRrcConnectionReestablishment(uint16_t rnti, RrcConnectionReestablishment msg) override
    {
        records.push_back({MsgKind::REESTABLISHMENT,
                           rnti,
                           Simulator::Now(),
                           msg.rrcTransactionIdentifier,
                           false});
    }

    void SendRrcConnectionReestablishmentReject(uint16_t rnti,
                                                RrcConnectionReestablishmentReject /*msg*/) override
    {
        records.push_back({MsgKind::REESTABLISHMENT_REJECT, rnti, Simulator::Now(), 0, false});
    }

    void SendRrcConnectionRelease(uint16_t rnti, RrcConnectionRelease msg) override
    {
        records.push_back(
            {MsgKind::RELEASE, rnti, Simulator::Now(), msg.rrcTransactionIdentifier, false});
    }

    void SendRrcConnectionReject(uint16_t rnti, RrcConnectionReject /*msg*/) override
    {
        records.push_back({MsgKind::REJECT, rnti, Simulator::Now(), 0, false});
    }

    Ptr<Packet> EncodeHandoverPreparationInformation(HandoverPreparationInfo /*msg*/) override
    {
        return Create<Packet>(16);
    }

    HandoverPreparationInfo DecodeHandoverPreparationInformation(Ptr<Packet> /*p*/) override
    {
        return HandoverPreparationInfo{};
    }

    Ptr<Packet> EncodeHandoverCommand(RrcConnectionReconfiguration /*msg*/) override
    {
        return Create<Packet>(16);
    }

    RrcConnectionReconfiguration DecodeHandoverCommand(Ptr<Packet> /*p*/) override
    {
        return RrcConnectionReconfiguration{};
    }

    std::vector<Record> records; ///< Chronological log of all DL RRC messages delivered to DU
};

/**
 * @ingroup tests
 * @brief Build a valid ASN.1-serializable Handover Command RrcConnectionReconfiguration message
 *        for Real RRC (NrGnbRrcProtocolReal) handover tests.
 *
 * @param targetCellId Target physical cell ID.
 * @param newRnti Target UE C-RNTI assigned in MobilityControlInfo.
 * @return Populated RrcConnectionReconfiguration with haveMobilityControlInfo=true.
 */
NrRrcSap::RrcConnectionReconfiguration
BuildRealRrcHandoverCommand(uint16_t targetCellId, uint16_t newRnti)
{
    NrRrcSap::RrcConnectionReconfiguration hoCmd{};
    hoCmd.rrcTransactionIdentifier = 1;
    hoCmd.haveMeasConfig = false;
    hoCmd.haveRadioResourceConfigDedicated = false;
    hoCmd.haveNonCriticalExtension = false;
    hoCmd.haveMobilityControlInfo = true;
    hoCmd.mobilityControlInfo.targetPhysCellId = targetCellId;
    hoCmd.mobilityControlInfo.haveCarrierFreq = false;
    hoCmd.mobilityControlInfo.haveCarrierBandwidth = false;
    hoCmd.mobilityControlInfo.newUeIdentity = newRnti;
    hoCmd.mobilityControlInfo.haveRachConfigDedicated = true;
    hoCmd.mobilityControlInfo.rachConfigDedicated.raPreambleIndex = 55;
    hoCmd.mobilityControlInfo.rachConfigDedicated.raPrachMaskIndex = 0;
    hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.preambleInfo
        .numberOfRaPreambles = 52;
    hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
        .preambleTransMax = 50;
    hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
        .raResponseWindowSize = 3;
    hoCmd.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.txFailParam
        .connEstFailCount = 1;
    return hoCmd;
}

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.401 Sec. 8.1, TS 38.473 Sec. 8.3.1 / 8.4.1, and TS 38.331 Sec. 5.3.3.4
 *        CU-DU bearer and signaling lifecycle invariants:
 *        - Part 1 (1A-1D): NrNtnF1SplitManager hooks NrUeManager::DrbCreated synchronously across
 *          sub-5 ms S11-S5 CreateSessionResponse ([2 us, 5 ms]), slow S11+S5 RTT > 5 ms with GEO
 *          delay, dynamic dedicated DRB setup on connected UEs, late Install() on pre-existing
 *          UEs, synchronous HO-in preparation, post-ResetContextForFreshConnection() DRB
 *          recreation, and clean disconnection on UE release, DoDispose(), and destructor.
 *        - Part 2 (2A-2D): NrNtnF1CProxy::SendRrcConnectionSetup() cancels all stale pending
 *          non-release DL RRC events in m_ueDlState[rnti] (e.g., aborted Handover Command or
 *          DRB-release reconfiguration during ResetContextForFreshConnection()) without poisoning
 *          freshly reset SRB1 PDCP/RLC-AM at SN=0 or disturbing sibling UEs.
 */
class NrNtnF1SplitSyncDrbAndSetupCancelTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnF1SplitSyncDrbAndSetupCancelTestCase()
        : TestCase("NrNtnF1SplitManager synchronous DrbCreated hook and NrNtnF1CProxy "
                   "SendRrcConnectionSetup stale DL RRC cancellation")
    {
    }

  private:
    /**
     * @brief Part 1: Verify synchronous DRB F1-U attachment via NrUeManager::DrbCreated.
     */
    void RunSyncDrbCreatedTests()
    {
        // --- Sub-case 1A: Async S11/S5 CreateSessionResponse in [2 us, 5 ms] window ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(20), 2048, MilliSeconds(10), false, true);

            uint16_t rnti = 0;
            uint32_t proxiesAtConnEst = 99;
            uint32_t proxiesAtDrbCreate = 0;
            uint32_t dlBsrImmediate = 99;
            uint32_t ulSduImmediate = 99;
            uint32_t dlBsrMidWindow = 99;
            uint32_t ulSduMidWindow = 99;
            uint64_t dddsStallsMidWindow = 0;
            uint32_t cuQueueBytesMidWindow = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rnti = h.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 10001;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);

                NrRrcSap::RrcConnectionSetupCompleted setupComp{};
                setupComp.rrcTransactionIdentifier = 0;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti,
                                                                                    setupComp);
                Simulator::ScheduleNow([&]() {
                    proxiesAtConnEst = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                });
            });

            // 10 us after ConnectionEstablished (strictly inside [2 us, 5 ms], before any legacy
            // 5 ms timer and with no RRCReconfigurationComplete): S11/S5 creates DRB 3.
            const Time drbCreateTime = MilliSeconds(5) + MicroSeconds(10);
            Simulator::Schedule(drbCreateTime, [&]() {
                h.SetupDrb(rnti, 1);
                NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ctxReq{};
                ctxReq.rnti = rnti;
                h.gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ctxReq);

                proxiesAtDrbCreate = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                h.BindUlSpyOnDrb(rnti, 3);

                // Send 4 x 1000 B DL burst (exceeds 2048 B DuDesiredBufferBytes -> triggers DDDS)
                // and 1 UL RLC-AM PDU immediately at DRB creation time.
                for (uint8_t i = 0; i < 4; ++i)
                {
                    h.SendDlPacket(rnti, 1, 1000, static_cast<uint8_t>(0x10 + i));
                }
                Ptr<NrDataRadioBearerInfo> drb3 = h.gnbRrc->GetUeManager(rnti)->GetDrbMap().at(3);
                NrMacSapUser::ReceivePduParameters rx{};
                rx.p = CreateUlRlcAmPduWithPdcp(0, 0, 120);
                rx.rnti = rnti;
                rx.lcid = drb3->m_logicalChannelIdentity;
                drb3->m_rlc->GetNrMacSapUser()->ReceivePdu(rx);

                dlBsrImmediate =
                    static_cast<uint32_t>(h.macSpy.bsrTimesByKey[{rnti, 3}].size());
                ulSduImmediate =
                    static_cast<uint32_t>(h.pdcpSpy.ulTimesByKey[{rnti, 3}].size());
            });

            // 500 us after ConnectionEstablished (still < 5 ms, before 25.010 ms F1-U arrival).
            Simulator::Schedule(MilliSeconds(5) + MicroSeconds(500), [&]() {
                dlBsrMidWindow =
                    static_cast<uint32_t>(h.macSpy.bsrTimesByKey[{rnti, 3}].size());
                ulSduMidWindow =
                    static_cast<uint32_t>(h.pdcpSpy.ulTimesByKey[{rnti, 3}].size());
                if (Ptr<NrNtnF1UProxy> proxy = h.FindProxyForDrb(rnti, 3))
                {
                    dddsStallsMidWindow = proxy->GetStats().dddsStallEvents;
                    cuQueueBytesMidWindow = proxy->GetCuPacingQueueBytes();
                }
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            Ptr<NrNtnF1UProxy> proxy = h.FindProxyForDrb(rnti, 3);
            NS_TEST_EXPECT_MSG_EQ(
                proxiesAtConnEst,
                0U,
                "[1A] Precondition: no DRBs exist yet when OnConnectionEstablished runs");
            NS_TEST_EXPECT_MSG_EQ(
                proxiesAtDrbCreate,
                1U,
                "[1A] NrNtnF1SplitManager must synchronously attach F1-U proxy when "
                "NrUeManager::DrbCreated fires in [2 us, 5 ms] S11/S5 window");
            NS_TEST_EXPECT_MSG_EQ(
                dlBsrImmediate,
                0U,
                "[1A] DL packets arriving immediately after DRB creation must not bypass F1-U "
                "at 0 ms");
            NS_TEST_EXPECT_MSG_EQ(
                dlBsrMidWindow,
                0U,
                "[1A] DL packets in [2 us, 5 ms] window must remain in flight over 20 ms F1-U");
            NS_TEST_EXPECT_MSG_EQ(
                ulSduImmediate,
                0U,
                "[1A] UL packet arriving immediately after DRB creation must not bypass F1-U");
            NS_TEST_EXPECT_MSG_EQ(
                ulSduMidWindow,
                0U,
                "[1A] UL packet in [2 us, 5 ms] window must remain in flight over 20 ms F1-U");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dddsStallsMidWindow,
                2U,
                "[1A] 4 x 1000 B burst > 2048 B DU budget must trigger TS 38.425 DDDS stalling "
                "immediately in [2 us, 5 ms] window");
            NS_TEST_EXPECT_MSG_GT(
                cuQueueBytesMidWindow,
                0U,
                "[1A] Excess DL PDUs in [2 us, 5 ms] window must queue in CU DDDS pacing buffer");
            const auto& dlTimes = h.macSpy.bsrTimesByKey[{rnti, 3}];
            NS_TEST_EXPECT_MSG_EQ(dlTimes.empty(),
                                  false,
                                  "[1A] DL burst must reach DU RLC after F1-U delay");
            if (!dlTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    dlTimes.front(),
                    drbCreateTime + MilliSeconds(20),
                    "[1A] First DL PDU must incur exact 20 ms F1-U delay (not 0 ms bypass)");
            }
            const auto& ulTimes = h.pdcpSpy.ulTimesByKey[{rnti, 3}];
            NS_TEST_EXPECT_MSG_EQ(ulTimes.empty(),
                                  false,
                                  "[1A] UL packet must reach CU PDCP after F1-U delay");
            if (!ulTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    ulTimes.front(),
                    drbCreateTime + MilliSeconds(20),
                    "[1A] UL PDU must incur exact 20 ms F1-U delay (not 0 ms bypass)");
            }
            NS_TEST_EXPECT_MSG_NE(proxy, nullptr, "[1A] F1-U proxy must be bound to DRB 3");
            if (proxy)
            {
                const auto stats = proxy->GetStats();
                NS_TEST_EXPECT_MSG_EQ(stats.dlPackets,
                                      4U,
                                      "[1A] All 4 DL packets must traverse the F1-U proxy");
                NS_TEST_EXPECT_MSG_EQ(stats.ulPackets,
                                      1U,
                                      "[1A] UL packet must traverse the F1-U proxy");
                NS_TEST_EXPECT_MSG_GT(stats.dddsReportsSent,
                                      0U,
                                      "[1A] DU must emit DDDS reports to drain paced DL burst");
                NS_TEST_EXPECT_MSG_EQ(proxy->GetCuPacingQueueBytes(),
                                      0U,
                                      "[1A] CU DDDS pacing queue must drain cleanly");
            }
        }

        // --- Sub-case 1B: S11+S5 RTT > 5 ms (20 ms) with GEO 125 ms delay, no ReconfComplete ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(125), 2048, MilliSeconds(20), false, true);

            uint16_t rnti = 0;
            uint32_t proxiesAtDrbCreate = 0;
            uint32_t dlBsrAt100Ms = 99;
            uint32_t ulSduAt100Ms = 99;
            uint64_t dddsStallsAt100Ms = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rnti = h.gnbRrc->GetNrGnbCmacSapUser()->AllocateTemporaryCellRnti();
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 10002;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);

                NrRrcSap::RrcConnectionSetupCompleted setupComp{};
                setupComp.rrcTransactionIdentifier = 0;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti,
                                                                                    setupComp);
            });

            // t = 25 ms (S11+S5 RTT = 20 ms > 5 ms): legacy 5 ms timer already expired at 10 ms.
            // RRCReconfigurationComplete will not return for >500 ms in GEO.
            Simulator::Schedule(MilliSeconds(25), [&]() {
                h.SetupDrb(rnti, 1);
                NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ctxReq{};
                ctxReq.rnti = rnti;
                h.gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ctxReq);

                proxiesAtDrbCreate = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                h.BindUlSpyOnDrb(rnti, 3);
            });

            Simulator::Schedule(MilliSeconds(30), [&]() {
                for (uint8_t i = 0; i < 4; ++i)
                {
                    h.SendDlPacket(rnti, 1, 1000, static_cast<uint8_t>(0x20 + i));
                }
                Ptr<NrDataRadioBearerInfo> drb3 = h.gnbRrc->GetUeManager(rnti)->GetDrbMap().at(3);
                NrMacSapUser::ReceivePduParameters rx{};
                rx.p = CreateUlRlcAmPduWithPdcp(0, 0, 120);
                rx.rnti = rnti;
                rx.lcid = drb3->m_logicalChannelIdentity;
                drb3->m_rlc->GetNrMacSapUser()->ReceivePdu(rx);
            });

            // Sample at t = 100 ms (70 ms after send, 55 ms before GEO 125 ms F1-U arrival).
            Simulator::Schedule(MilliSeconds(100), [&]() {
                dlBsrAt100Ms = static_cast<uint32_t>(h.macSpy.bsrTimesByKey[{rnti, 3}].size());
                ulSduAt100Ms = static_cast<uint32_t>(h.pdcpSpy.ulTimesByKey[{rnti, 3}].size());
                if (Ptr<NrNtnF1UProxy> proxy = h.FindProxyForDrb(rnti, 3))
                {
                    dddsStallsAt100Ms = proxy->GetStats().dddsStallEvents;
                }
            });

            Simulator::Stop(MilliSeconds(550));
            Simulator::Run();

            Ptr<NrNtnF1UProxy> proxy = h.FindProxyForDrb(rnti, 3);
            NS_TEST_EXPECT_MSG_EQ(
                proxiesAtDrbCreate,
                1U,
                "[1B] S11+S5 RTT > 5 ms must still attach F1-U proxy synchronously at DrbCreated "
                "without waiting >500 ms for GEO RRCReconfigurationComplete");
            NS_TEST_EXPECT_MSG_EQ(
                dlBsrAt100Ms,
                0U,
                "[1B] DL traffic sent after S11+S5 RTT > 5 ms must not bypass GEO F1-U at 0 ms");
            NS_TEST_EXPECT_MSG_EQ(
                ulSduAt100Ms,
                0U,
                "[1B] UL traffic sent after S11+S5 RTT > 5 ms must not bypass GEO F1-U at 0 ms");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dddsStallsAt100Ms,
                2U,
                "[1B] GEO DL burst must trigger TS 38.425 DDDS stalling prior to "
                "RRCReconfigurationComplete");
            const auto& dlTimes = h.macSpy.bsrTimesByKey[{rnti, 3}];
            NS_TEST_EXPECT_MSG_EQ(dlTimes.empty(),
                                  false,
                                  "[1B] DL traffic must arrive at DU RLC after GEO F1-U delay");
            if (!dlTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    dlTimes.front(),
                    MilliSeconds(155),
                    "[1B] First DL PDU must incur exact 125 ms GEO F1-U delay (30 + 125 ms)");
            }
            const auto& ulTimes = h.pdcpSpy.ulTimesByKey[{rnti, 3}];
            NS_TEST_EXPECT_MSG_EQ(ulTimes.empty(),
                                  false,
                                  "[1B] UL traffic must arrive at CU PDCP after GEO F1-U delay");
            if (!ulTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    ulTimes.front(),
                    MilliSeconds(155),
                    "[1B] UL PDU must incur exact 125 ms GEO F1-U delay (30 + 125 ms)");
            }
            NS_TEST_EXPECT_MSG_NE(proxy, nullptr, "[1B] F1-U proxy must be bound to DRB 3");
            if (proxy)
            {
                const auto stats = proxy->GetStats();
                NS_TEST_EXPECT_MSG_EQ(stats.dlPackets,
                                      4U,
                                      "[1B] 100% of DL traffic must traverse F1-U proxy");
                NS_TEST_EXPECT_MSG_EQ(stats.ulPackets,
                                      1U,
                                      "[1B] 100% of UL traffic must traverse F1-U proxy");
                NS_TEST_EXPECT_MSG_GT(stats.dddsReportsSent,
                                      0U,
                                      "[1B] DDDS credit reports must drain stalled GEO DL burst");
                NS_TEST_EXPECT_MSG_EQ(proxy->GetCuPacingQueueBytes(),
                                      0U,
                                      "[1B] CU DDDS pacing queue must drain cleanly");
            }
        }

        // --- Sub-case 1C: Dynamic dedicated DRB (QFI 3 -> DRB 5) on CONNECTED_NORMALLY UE ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(125), 2048, MilliSeconds(20), false, true);

            uint16_t rnti = 0;
            uint32_t proxiesBeforeDedicated = 0;
            NrUeManager::State stateBeforeDedicated = NrUeManager::INITIAL_RANDOM_ACCESS;
            uint32_t proxiesAtDedicatedCreate = 0;
            uint32_t dlBsrLcid5At120Ms = 99;
            uint32_t ulSduLcid5At120Ms = 99;
            uint64_t dedDddsStallsAt120Ms = 0;

            // Complete initial attach with default DRB 3 (QFI 1) -> CONNECTED_NORMALLY.
            Simulator::Schedule(MilliSeconds(5),
                                [&]() { rnti = h.AttachUeConnectedWithDefaultDrb(10003); });

            // At t = 60 ms: dynamically establish dedicated DRB 5 (QFI 3) on connected UE.
            // Neither ConnectionEstablished nor RRCReconfigurationComplete fires yet.
            Simulator::Schedule(MilliSeconds(60), [&]() {
                stateBeforeDedicated = h.gnbRrc->GetUeManager(rnti)->GetState();
                proxiesBeforeDedicated = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());

                h.SetupDrb(rnti, 3);
                proxiesAtDedicatedCreate = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                h.BindUlSpyOnDrb(rnti, 5);
            });

            Simulator::Schedule(MilliSeconds(65), [&]() {
                for (uint8_t i = 0; i < 4; ++i)
                {
                    h.SendDlPacket(rnti, 3, 1000, static_cast<uint8_t>(0x30 + i));
                }
                Ptr<NrDataRadioBearerInfo> drb5 = h.gnbRrc->GetUeManager(rnti)->GetDrbMap().at(5);
                NrMacSapUser::ReceivePduParameters rx{};
                rx.p = CreateUlRlcAmPduWithPdcp(0, 0, 120);
                rx.rnti = rnti;
                rx.lcid = drb5->m_logicalChannelIdentity;
                drb5->m_rlc->GetNrMacSapUser()->ReceivePdu(rx);
            });

            Simulator::Schedule(MilliSeconds(120), [&]() {
                dlBsrLcid5At120Ms =
                    static_cast<uint32_t>(h.macSpy.bsrTimesByKey[{rnti, 5}].size());
                ulSduLcid5At120Ms =
                    static_cast<uint32_t>(h.pdcpSpy.ulTimesByKey[{rnti, 5}].size());
                if (Ptr<NrNtnF1UProxy> dedProxy = h.FindProxyForDrb(rnti, 5))
                {
                    dedDddsStallsAt120Ms = dedProxy->GetStats().dddsStallEvents;
                }
            });

            Simulator::Stop(MilliSeconds(600));
            Simulator::Run();

            Ptr<NrNtnF1UProxy> dedProxy = h.FindProxyForDrb(rnti, 5);
            NS_TEST_EXPECT_MSG_EQ(
                stateBeforeDedicated,
                NrUeManager::CONNECTED_NORMALLY,
                "[1C] Precondition: UE must be in CONNECTED_NORMALLY before dedicated DRB setup");
            NS_TEST_EXPECT_MSG_EQ(
                proxiesBeforeDedicated,
                1U,
                "[1C] Precondition: default DRB 3 must already have 1 F1-U proxy");
            NS_TEST_EXPECT_MSG_EQ(
                proxiesAtDedicatedCreate,
                2U,
                "[1C] Dynamic dedicated DRB setup on connected UE must attach second F1-U proxy "
                "synchronously at DrbCreated without waiting for RRCReconfigurationComplete");
            NS_TEST_EXPECT_MSG_EQ(
                dlBsrLcid5At120Ms,
                0U,
                "[1C] Dedicated DRB 5 DL traffic must not bypass GEO F1-U at 0 ms");
            NS_TEST_EXPECT_MSG_EQ(
                ulSduLcid5At120Ms,
                0U,
                "[1C] Dedicated DRB 5 UL traffic must not bypass GEO F1-U at 0 ms");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dedDddsStallsAt120Ms,
                2U,
                "[1C] Dedicated DRB 5 DL burst must enforce TS 38.425 DDDS stalling");
            const auto& dlTimes = h.macSpy.bsrTimesByKey[{rnti, 5}];
            NS_TEST_EXPECT_MSG_EQ(dlTimes.empty(),
                                  false,
                                  "[1C] Dedicated DRB 5 DL must reach DU RLC after F1-U delay");
            if (!dlTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    dlTimes.front(),
                    MilliSeconds(190),
                    "[1C] Dedicated DRB 5 DL must incur exact 125 ms F1-U delay (65 + 125 ms)");
            }
            const auto& ulTimes = h.pdcpSpy.ulTimesByKey[{rnti, 5}];
            NS_TEST_EXPECT_MSG_EQ(ulTimes.empty(),
                                  false,
                                  "[1C] Dedicated DRB 5 UL must reach CU PDCP after F1-U delay");
            if (!ulTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    ulTimes.front(),
                    MilliSeconds(190),
                    "[1C] Dedicated DRB 5 UL must incur exact 125 ms F1-U delay (65 + 125 ms)");
            }
            NS_TEST_EXPECT_MSG_NE(dedProxy, nullptr, "[1C] F1-U proxy must be bound to DRB 5");
            if (dedProxy)
            {
                const auto stats = dedProxy->GetStats();
                NS_TEST_EXPECT_MSG_EQ(stats.dlPackets,
                                      4U,
                                      "[1C] All 4 dedicated DRB DL packets must traverse F1-U");
                NS_TEST_EXPECT_MSG_EQ(stats.ulPackets,
                                      1U,
                                      "[1C] Dedicated DRB UL packet must traverse F1-U");
                NS_TEST_EXPECT_MSG_GT(stats.dddsReportsSent,
                                      0U,
                                      "[1C] Dedicated DRB DDDS reports must drain stalled burst");
            }
        }

        // --- Sub-case 1D-i: Late Install() on pre-existing UE + subsequent dedicated DRB ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(20), 262144, MilliSeconds(10), false, false);

            uint16_t rnti = 0;
            uint32_t proxiesAfterLateInstall = 0;
            uint32_t proxiesAfterDedicated = 0;

            // Attach UE with DRB 3 BEFORE NrNtnF1SplitManager::Install() is called.
            Simulator::Schedule(MilliSeconds(5),
                                [&]() { rnti = h.AttachUeConnectedWithDefaultDrb(10004); });

            // Late-install manager while UE already exists, then dynamically add DRB 5.
            Simulator::Schedule(MilliSeconds(15), [&]() {
                NS_TEST_ASSERT_MSG_EQ(h.InstallManager(MilliSeconds(20)),
                                      true,
                                      "[1D-i] Late NrNtnF1SplitManager::Install must succeed");
                proxiesAfterLateInstall = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());

                h.SetupDrb(rnti, 3);
                proxiesAfterDedicated = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                h.SendDlPacket(rnti, 3, 200, 0x44);
            });

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(proxiesAfterLateInstall,
                                  1U,
                                  "[1D-i] Late Install() must wrap pre-existing DRB 3");
            NS_TEST_EXPECT_MSG_EQ(
                proxiesAfterDedicated,
                2U,
                "[1D-i] Late Install() must hook DrbCreated on pre-existing NrUeManagers so "
                "later dedicated DRB 5 attaches synchronously");
            const auto& dlTimes = h.macSpy.bsrTimesByKey[{rnti, 5}];
            NS_TEST_EXPECT_MSG_EQ(dlTimes.empty(),
                                  false,
                                  "[1D-i] Dedicated DRB 5 DL must reach DU RLC");
            if (!dlTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    dlTimes.front(),
                    MilliSeconds(35),
                    "[1D-i] Dedicated DRB 5 DL must incur 20 ms F1-U delay (15 + 20 ms)");
            }
        }

        // --- Sub-case 1D-ii: Synchronous DrbCreated during DoRecvHandoverRequest() ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(15), 262144, MilliSeconds(10), false, true);

            uint32_t proxiesSyncAfterHoReq = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                NrEpcX2SapUser::HandoverRequestParams hoReq{};
                hoReq.oldGnbUeX2apId = 1;
                hoReq.cause = NrEpcX2Sap::HandoverDesirableForRadioReason;
                hoReq.sourceCellId = 99;
                hoReq.targetCellId = 1;
                hoReq.mmeUeS1apId = 10005;
                for (uint8_t qfi : {static_cast<uint8_t>(1), static_cast<uint8_t>(3)})
                {
                    NrEpcX2Sap::ErabToBeSetupItem item{};
                    item.erabId = qfi;
                    item.erabLevelQosParameters = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                    item.dlForwarding = false;
                    item.transportLayerAddress = Ipv4Address("10.0.0.1");
                    item.gtpTeid = h.nextTeid++;
                    hoReq.bearers.push_back(item);
                }

                h.gnbRrc->GetEpcX2SapUser()->RecvHandoverRequest(hoReq);
                // Sample synchronously BEFORE any 0-delay simulator event runs.
                proxiesSyncAfterHoReq = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
            });

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                proxiesSyncAfterHoReq,
                2U,
                "[1D-ii] DoRecvHandoverRequest() must synchronously attach F1-U proxies to all "
                "admitted HO-in DRBs via DrbCreated without waiting for a deferred 0 ns event");
        }

        // --- Sub-case 1D-iii: Post-ResetContextForFreshConnection DRB recreation (RTT > 5 ms) ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(20), 262144, MilliSeconds(10), false, true);

            uint16_t rnti = 0;
            Ptr<NrNtnF1UProxy> firstProxy;
            Ptr<NrNtnF1UProxy> recreatedProxy;
            uint32_t proxiesAtRecreatedDrb = 0;
            bool recreatedMatchesNewBearer = false;

            // Initial attach with DRB 3 -> CONNECTED_NORMALLY.
            Simulator::Schedule(MilliSeconds(5),
                                [&]() { rnti = h.AttachUeConnectedWithDefaultDrb(10006); });

            // Reconnect on same RNTI via ResetContextForFreshConnection() (no RemoveUe/AddUe).
            Simulator::Schedule(MilliSeconds(20), [&]() {
                firstProxy = h.FindProxyForDrb(rnti, 3);
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 10006;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);

                NrRrcSap::RrcConnectionSetupCompleted setupComp{};
                setupComp.rrcTransactionIdentifier = 1;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti,
                                                                                    setupComp);
            });

            // 15 ms later (> 5 ms S11+S5 RTT, no RRCReconfigurationComplete): recreate DRB 3.
            Simulator::Schedule(MilliSeconds(35), [&]() {
                h.macSpy.bsrTimesByKey.clear();
                h.SetupDrb(rnti, 1);
                NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ctxReq{};
                ctxReq.rnti = rnti;
                h.gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ctxReq);

                proxiesAtRecreatedDrb = static_cast<uint32_t>(h.f1Mgr->GetF1UProxies().size());
                recreatedProxy = h.FindProxyForDrb(rnti, 3);
                recreatedMatchesNewBearer = (recreatedProxy != nullptr);
                h.SendDlPacket(rnti, 1, 200, 0x55);
            });

            Simulator::Stop(MilliSeconds(80));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_NE(firstProxy, nullptr, "[1D-iii] Precondition: initial proxy");
            NS_TEST_EXPECT_MSG_EQ(
                proxiesAtRecreatedDrb,
                1U,
                "[1D-iii] Recreated DRB 3 after ResetContextForFreshConnection must have 1 active "
                "F1-U proxy immediately (pruning stale proxy)");
            NS_TEST_EXPECT_MSG_EQ(
                recreatedMatchesNewBearer,
                true,
                "[1D-iii] Active F1-U proxy must bind to recreated DRB 3 PDCP/RLC pair");
            if (firstProxy && recreatedProxy)
            {
                NS_TEST_EXPECT_MSG_NE(
                    PeekPointer(recreatedProxy),
                    PeekPointer(firstProxy),
                    "[1D-iii] Recreated DRB 3 must receive a fresh F1-U proxy instance");
            }
            const auto& dlTimes = h.macSpy.bsrTimesByKey[{rnti, 3}];
            NS_TEST_EXPECT_MSG_EQ(dlTimes.empty(),
                                  false,
                                  "[1D-iii] Post-reconnect DL packet must reach DU RLC");
            if (!dlTimes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    dlTimes.front(),
                    MilliSeconds(55),
                    "[1D-iii] Post-reconnect DL packet must incur 20 ms F1-U delay (35 + 20 ms)");
            }
            firstProxy = nullptr;
            recreatedProxy = nullptr;
        }

        // --- Sub-case 1D-iv: Clean DrbCreated disconnect on UE release, DoDispose, destructor ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(10), 262144, MilliSeconds(10), false, true);

            uint16_t rnti1 = 0;
            uint16_t rnti2 = 0;
            uint32_t ue1RefCountAfterRelease = 99;
            bool emptyAfterDisposeDrb = false;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rnti1 = h.AttachUeConnectedWithDefaultDrb(10101);
                rnti2 = h.AttachUeConnectedWithDefaultDrb(10102);
            });

            // Release UE 1: verify manager drops any NrUeManager reference cleanly.
            Simulator::Schedule(MilliSeconds(20), [&]() {
                Ptr<NrUeManager> obsUe1 = h.gnbRrc->GetUeManager(rnti1);
                obsUe1->SendRrcConnectionRelease();
                ue1RefCountAfterRelease = obsUe1->GetReferenceCount();
                obsUe1 = nullptr;
            });

            // Dispose manager, then fire DrbCreated on still-connected UE 2.
            Simulator::Schedule(MilliSeconds(30), [&]() {
                h.f1Mgr->Dispose();
                h.SetupDrb(rnti2, 3);
                emptyAfterDisposeDrb = h.f1Mgr->GetF1UProxies().empty();
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                ue1RefCountAfterRelease,
                1U,
                "[1D-iv] Releasing a UE must disconnect DrbCreated and release any held "
                "Ptr<NrUeManager>");
            NS_TEST_EXPECT_MSG_EQ(
                emptyAfterDisposeDrb,
                true,
                "[1D-iv] Disposed NrNtnF1SplitManager must not attach proxies when DrbCreated "
                "fires on surviving UEs");
        }

        // Destructor (~NrNtnF1SplitManager without Dispose()) must disconnect DrbCreated cleanly.
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(10), 262144, MilliSeconds(10), false, true);

            uint16_t rnti = 0;
            bool drb5CreatedAfterDestroy = false;

            Simulator::Schedule(MilliSeconds(5),
                                [&]() { rnti = h.AttachUeConnectedWithDefaultDrb(10201); });

            // Drop last Ptr<NrNtnF1SplitManager> after initial messages settle, then fire
            // DrbCreated on the surviving NrUeManager (must not UAF freed manager).
            Simulator::Schedule(MilliSeconds(30), [&]() {
                h.f1Mgr = nullptr;
                h.SetupDrb(rnti, 3);
                drb5CreatedAfterDestroy =
                    (h.gnbRrc->GetUeManager(rnti)->GetDrbMap().count(5) == 1U);
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                drb5CreatedAfterDestroy,
                true,
                "[1D-iv] Destroying NrNtnF1SplitManager without Dispose() must disconnect "
                "DrbCreated cleanly so subsequent DRB creation does not UAF");
        }
    }

    /**
     * @brief Part 2: Verify NrNtnF1CProxy::SendRrcConnectionSetup() stale DL RRC cancellation.
     */
    void RunCancelStaleDlOnSetupTests()
    {
        // --- Sub-case 2A: Direct NrNtnF1CProxy unit check (all non-release DL types + sibling) ---
        {
            Config::Reset();
            OrderTrackingGnbRrcSapUser spy;
            Ptr<NrGnbNetDevice> gnbDev = CreateObject<NrGnbNetDevice>();
            Ptr<NrGnbRrc> gnbRrc = CreateObject<NrGnbRrc>();
            Ptr<nr::NrGnbRrcProtocolReal> proto = CreateObject<nr::NrGnbRrcProtocolReal>();
            Ptr<NrNtnF1CProxy> f1c = CreateObject<NrNtnF1CProxy>();
            F1CProxyUnitCleanupGuard guard{f1c, gnbDev, gnbRrc, proto};

            gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                                 PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));
            gnbRrc->AggregateObject(proto);
            gnbRrc->SetNrGnbRrcSapUser(&spy);
            gnbDev->SetRrc(gnbRrc);

            f1c->SetFixedOneWayDelay(MilliSeconds(20));
            NS_TEST_ASSERT_MSG_EQ(f1c->Install(gnbDev),
                                  true,
                                  "[2A] NrNtnF1CProxy::Install must succeed");

            Simulator::Schedule(MilliSeconds(10), [f1c]() {
                f1c->SetupUe(1, NrGnbRrcSapUser::SetupUeParameters{});
                f1c->SetupUe(2, NrGnbRrcSapUser::SetupUeParameters{});
            });

            // At t = 20 ms: enqueue stale non-release DL events on RNTI 1 (due at 40 ms) plus a
            // legitimate DL reconfiguration on sibling RNTI 2 (due at 40 ms).
            Simulator::Schedule(MilliSeconds(20), [f1c]() {
                NrRrcSap::RrcConnectionSetup staleSetup{};
                staleSetup.rrcTransactionIdentifier = 0;
                f1c->SendRrcConnectionSetup(1, staleSetup);

                NrRrcSap::RrcConnectionReconfiguration hoCmd{};
                hoCmd.rrcTransactionIdentifier = 1;
                hoCmd.haveMobilityControlInfo = true;
                hoCmd.mobilityControlInfo.targetPhysCellId = 99;
                f1c->SendRrcConnectionReconfiguration(1, hoCmd);

                NrRrcSap::RrcConnectionReestablishment reest{};
                reest.rrcTransactionIdentifier = 1;
                f1c->SendRrcConnectionReestablishment(1, reest);
                f1c->SendRrcConnectionReestablishmentReject(
                    1,
                    NrRrcSap::RrcConnectionReestablishmentReject{});
                f1c->SendRrcConnectionReject(1, NrRrcSap::RrcConnectionReject{});

                NrRrcSap::RrcConnectionReconfiguration siblingReconf{};
                siblingReconf.rrcTransactionIdentifier = 2;
                siblingReconf.haveMobilityControlInfo = false;
                f1c->SendRrcConnectionReconfiguration(2, siblingReconf);
            });

            // At t = 25 ms (T + dt < T + d): reconnect on RNTI 1 sends fresh RrcConnectionSetup
            // without RemoveUe()/SetupUe(). Must cancel all pending non-release DL events on 1.
            Simulator::Schedule(MilliSeconds(25), [f1c]() {
                NrRrcSap::RrcConnectionSetup freshSetup{};
                freshSetup.rrcTransactionIdentifier = 2;
                f1c->SendRrcConnectionSetup(1, freshSetup);
            });

            // At t = 30 ms: legitimate post-reconnect reconfiguration for RNTI 1 (due at 50 ms).
            Simulator::Schedule(MilliSeconds(30), [f1c]() {
                NrRrcSap::RrcConnectionReconfiguration newReconf{};
                newReconf.rrcTransactionIdentifier = 3;
                newReconf.haveMobilityControlInfo = false;
                f1c->SendRrcConnectionReconfiguration(1, newReconf);
            });

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            std::vector<OrderTrackingGnbRrcSapUser::Record> rnti1Recs;
            std::vector<OrderTrackingGnbRrcSapUser::Record> rnti2Recs;
            for (const auto& rec : spy.records)
            {
                if (rec.rnti == 1)
                {
                    rnti1Recs.push_back(rec);
                }
                else if (rec.rnti == 2)
                {
                    rnti2Recs.push_back(rec);
                }
            }

            NS_TEST_EXPECT_MSG_EQ(
                rnti1Recs.size(),
                2U,
                "[2A] SendRrcConnectionSetup must cancel all 5 stale pre-setup non-release DL "
                "messages on RNTI 1, delivering only fresh Setup and post-setup Reconfiguration");
            if (rnti1Recs.size() >= 1U)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rnti1Recs[0].kind == OrderTrackingGnbRrcSapUser::MsgKind::SETUP,
                    true,
                    "[2A] First delivered DL RRC message on RNTI 1 must be fresh Setup, not a "
                    "stale Reconfiguration/HO Command");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rnti1Recs[0].txId),
                                      2U,
                                      "[2A] Delivered Setup must be the fresh txId=2 message");
                NS_TEST_EXPECT_MSG_EQ(rnti1Recs[0].time,
                                      MilliSeconds(45),
                                      "[2A] Fresh Setup must deliver at 25 + 20 ms");
            }
            if (rnti1Recs.size() >= 2U)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rnti1Recs[1].kind == OrderTrackingGnbRrcSapUser::MsgKind::RECONFIGURATION,
                    true,
                    "[2A] Second delivered DL RRC message on RNTI 1 must be post-setup Reconf");
                NS_TEST_EXPECT_MSG_EQ(
                    rnti1Recs[1].hasMobilityControlInfo,
                    false,
                    "[2A] Post-setup Reconfiguration must not be the aborted HO Command");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rnti1Recs[1].txId),
                                      3U,
                                      "[2A] Post-setup Reconfiguration must carry txId=3");
                NS_TEST_EXPECT_MSG_EQ(rnti1Recs[1].time,
                                      MilliSeconds(50),
                                      "[2A] Post-setup Reconfiguration must deliver at 30 + 20 ms");
            }

            NS_TEST_EXPECT_MSG_EQ(
                rnti2Recs.size(),
                1U,
                "[2A] Cancelling RNTI 1 stale DL events must not cancel sibling RNTI 2 messages");
            if (rnti2Recs.size() == 1U)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rnti2Recs[0].kind == OrderTrackingGnbRrcSapUser::MsgKind::RECONFIGURATION,
                    true,
                    "[2A] Sibling RNTI 2 Reconfiguration must deliver normally");
                NS_TEST_EXPECT_MSG_EQ(rnti2Recs[0].time,
                                      MilliSeconds(40),
                                      "[2A] Sibling RNTI 2 Reconfiguration must arrive at 40 ms");
            }
        }

        // --- Sub-case 2B: Real NrGnbRrc + ResetContextForFreshConnection (HANDOVER_LEAVING) +
        // Real NrGnbRrcProtocolReal SRB1 PDCP/RLC-AM ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(20), 262144, MilliSeconds(10), true, true);

            uint16_t rnti = 0;
            uint32_t srb1TxSnPreHo = 99;
            NrUeManager::State stateAfterHoAck = NrUeManager::INITIAL_RANDOM_ACCESS;
            NrUeManager::State stateAfterReconnect = NrUeManager::INITIAL_RANDOM_ACCESS;
            uint32_t srb1TxSnAtReset = 99;
            uint32_t srb1TxSnAt72Ms = 99;
            uint32_t srb1BsrAt72Ms = 99;
            uint32_t srb0BsrAt72Ms = 99;
            uint32_t srb1TxSnAt78Ms = 99;
            uint32_t srb1BsrAt78Ms = 99;
            std::vector<Time> srb0BsrAt78Ms;
            uint32_t srb1TxSnAfterNewAttach = 99;

            auto getSrb1Pdcp = [&]() -> Ptr<NrPdcp> {
                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(rnti);
                if (!ueMgr)
                {
                    return nullptr;
                }
                PointerValue srb1Val;
                ueMgr->GetAttribute("Srb1", srb1Val);
                Ptr<NrSignalingRadioBearerInfo> srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>();
                return srb1 ? srb1->m_pdcp : nullptr;
            };

            // t = 5 ms: initial attach with DRB 3 -> CONNECTED_NORMALLY; initial Setup and
            // Reconfiguration drain across 20 ms F1-C at t = 25 ms.
            Simulator::Schedule(MilliSeconds(5),
                                [&]() { rnti = h.AttachUeConnectedWithDefaultDrb(20001); });

            // t = 50 ms: initiate HO and receive HandoverRequestAck -> CU sends Handover Command
            // over F1-C (due at DU SRB1 at T + d = 70 ms) and enters HANDOVER_LEAVING.
            Simulator::Schedule(MilliSeconds(50), [&]() {
                srb1TxSnPreHo = getSrb1Pdcp()->GetStatus().txSn;

                h.gnbRrc->SendHandoverRequest(rnti, 2);

                NrRrcSap::RrcConnectionReconfiguration hoCmd = BuildRealRrcHandoverCommand(2, 55);
                Ptr<Packet> encodedHo =
                    h.proto->GetNrGnbRrcSapUser()->EncodeHandoverCommand(hoCmd);

                NrEpcX2SapUser::HandoverRequestAckParams ack{};
                ack.oldGnbUeX2apId = rnti;
                ack.newGnbUeX2apId = 55;
                ack.sourceCellId = 1;
                ack.targetCellId = 2;
                ack.admittedBearers.push_back({1});
                ack.rrcContext = encodedHo;
                h.gnbRrc->GetEpcX2SapUser()->RecvHandoverRequestAck(ack);

                stateAfterHoAck = h.gnbRrc->GetUeManager(rnti)->GetState();
            });

            // t = 55 ms (T + dt, dt = 5 ms < d = 20 ms): UE reconnects on existing C-RNTI ->
            // ResetContextForFreshConnection() re-establishes SRB1 in-place (SN=0) without
            // RemoveUe()/SetupUe(), then sends RrcConnectionSetup (due at DU SRB0 at 75 ms).
            Simulator::Schedule(MilliSeconds(55), [&]() {
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 20001;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);

                Simulator::ScheduleNow([&]() {
                    stateAfterReconnect = h.gnbRrc->GetUeManager(rnti)->GetState();
                    srb1TxSnAtReset = getSrb1Pdcp()->GetStatus().txSn;
                    h.macSpy.bsrTimesByKey.clear();
                });
            });

            // t = 72 ms: strictly after aborted HO Command's scheduled 70 ms arrival, before
            // RrcConnectionSetup arrives on SRB0 at 75 ms.
            Simulator::Schedule(MilliSeconds(72), [&]() {
                srb1TxSnAt72Ms = getSrb1Pdcp()->GetStatus().txSn;
                srb1BsrAt72Ms = static_cast<uint32_t>(h.macSpy.bsrTimesByKey[{rnti, 1}].size());
                srb0BsrAt72Ms = static_cast<uint32_t>(h.macSpy.bsrTimesByKey[{rnti, 0}].size());
            });

            // t = 78 ms: after fresh RrcConnectionSetup delivered on SRB0 at 75 ms.
            Simulator::Schedule(MilliSeconds(78), [&]() {
                srb1TxSnAt78Ms = getSrb1Pdcp()->GetStatus().txSn;
                srb1BsrAt78Ms = static_cast<uint32_t>(h.macSpy.bsrTimesByKey[{rnti, 1}].size());
                srb0BsrAt78Ms = h.macSpy.bsrTimesByKey[{rnti, 0}];
            });

            // t = 80 ms: complete fresh connection setup -> legitimate new reconfiguration arrives
            // on DU SRB1 at 100 ms (80 + 20 ms) taking PDCP SN=0 cleanly.
            Simulator::Schedule(MilliSeconds(80), [&]() {
                NrRrcSap::RrcConnectionSetupCompleted sc{};
                sc.rrcTransactionIdentifier = 1;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionSetupCompleted(rnti, sc);

                Simulator::ScheduleNow([&]() {
                    h.SetupDrb(rnti, 1);
                    NrEpcGnbS1SapUser::InitialContextSetupRequestParameters ctx{};
                    ctx.rnti = rnti;
                    h.gnbRrc->GetS1SapUser()->InitialContextSetupRequest(ctx);
                });
            });

            Simulator::Schedule(MilliSeconds(110), [&]() {
                srb1TxSnAfterNewAttach = getSrb1Pdcp()->GetStatus().txSn;
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                srb1TxSnPreHo,
                1U,
                "[2B] Precondition: initial reconfiguration must have advanced SRB1 txSn to 1");
            NS_TEST_EXPECT_MSG_EQ(
                stateAfterHoAck,
                NrUeManager::HANDOVER_LEAVING,
                "[2B] Precondition: HandoverRequestAck must enter HANDOVER_LEAVING");
            NS_TEST_EXPECT_MSG_EQ(
                stateAfterReconnect,
                NrUeManager::CONNECTION_SETUP,
                "[2B] Precondition: ResetContextForFreshConnection must enter CONNECTION_SETUP");
            NS_TEST_EXPECT_MSG_EQ(
                srb1TxSnAtReset,
                0U,
                "[2B] Precondition: ResetContextForFreshConnection must reset SRB1 PDCP txSn=0");
            NS_TEST_EXPECT_MSG_EQ(
                h.x2Spy.hoCancelCount,
                1U,
                "[2B] Precondition: ResetContextForFreshConnection must send X2 HandoverCancel");
            NS_TEST_EXPECT_MSG_EQ(
                srb1TxSnAt72Ms,
                0U,
                "[2B] Aborted Handover Command scheduled for T+d (70 ms) must be cancelled by "
                "SendRrcConnectionSetup and must NOT be injected into freshly reset SRB1 at SN=0");
            NS_TEST_EXPECT_MSG_EQ(
                srb1BsrAt72Ms,
                0U,
                "[2B] No aborted Handover Command may enqueue a DU SRB1 RLC-AM BSR at 70 ms "
                "before RrcConnectionSetup arrives at 75 ms");
            NS_TEST_EXPECT_MSG_EQ(
                srb0BsrAt72Ms,
                0U,
                "[2B] Fresh RrcConnectionSetup must not arrive on SRB0 before 75 ms");
            NS_TEST_EXPECT_MSG_EQ(
                srb0BsrAt78Ms.size(),
                1U,
                "[2B] Fresh RrcConnectionSetup must deliver on DU SRB0 at 75 ms");
            if (!srb0BsrAt78Ms.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    srb0BsrAt78Ms.front(),
                    MilliSeconds(75),
                    "[2B] Fresh RrcConnectionSetup must arrive on SRB0 at T+dt+d (75 ms)");
            }
            NS_TEST_EXPECT_MSG_EQ(
                srb1TxSnAt78Ms,
                0U,
                "[2B] SRB1 PDCP txSn must remain 0 after RrcConnectionSetup delivery");
            NS_TEST_EXPECT_MSG_EQ(
                srb1BsrAt78Ms,
                0U,
                "[2B] SRB1 RLC-AM must remain clean after RrcConnectionSetup delivery");
            NS_TEST_EXPECT_MSG_EQ(
                srb1TxSnAfterNewAttach,
                1U,
                "[2B] Only the new connection's legitimate RrcConnectionReconfiguration may "
                "consume SRB1 PDCP SN=0");
            const auto& postSrb1Bsrs = h.macSpy.bsrTimesByKey[{rnti, 1}];
            NS_TEST_EXPECT_MSG_EQ(
                postSrb1Bsrs.empty(),
                false,
                "[2B] Legitimate post-reconnect RrcConnectionReconfiguration must reach DU SRB1");
            if (!postSrb1Bsrs.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    postSrb1Bsrs.front(),
                    MilliSeconds(100),
                    "[2B] First post-reconnect SRB1 transmission must be the legitimate new "
                    "reconfiguration at 100 ms, never the aborted HO Command at 70 ms");
            }
        }

        // --- Sub-case 2C: Real NrGnbRrc + ResetContextForFreshConnection (CONNECTED_NORMALLY) +
        // Real NrGnbRrcProtocolReal SRB1 PDCP/RLC-AM ---
        {
            SyncDrbF1UnitHarness h;
            h.Init(MilliSeconds(20), 262144, MilliSeconds(10), true, true);

            uint16_t rnti = 0;
            NrUeManager::State stateAfterReleaseQosFlow = NrUeManager::INITIAL_RANDOM_ACCESS;
            uint32_t srb1TxSnAt72Ms = 99;
            uint32_t srb1BsrAt72Ms = 99;
            uint32_t srb1TxSnAt78Ms = 99;
            std::vector<Time> srb0BsrAt78Ms;

            auto getSrb1Pdcp = [&]() -> Ptr<NrPdcp> {
                Ptr<NrUeManager> ueMgr = h.gnbRrc->GetUeManager(rnti);
                if (!ueMgr)
                {
                    return nullptr;
                }
                PointerValue srb1Val;
                ueMgr->GetAttribute("Srb1", srb1Val);
                Ptr<NrSignalingRadioBearerInfo> srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>();
                return srb1 ? srb1->m_pdcp : nullptr;
            };

            Simulator::Schedule(MilliSeconds(5),
                                [&]() { rnti = h.AttachUeConnectedWithDefaultDrb(20002); });

            // t = 50 ms: release DRB 3 while staying in CONNECTED_NORMALLY -> emits in-flight
            // RrcConnectionReconfiguration (drbToReleaseList) scheduled for T + d = 70 ms.
            Simulator::Schedule(MilliSeconds(50), [&]() {
                h.gnbRrc->DoSendReleaseQosFlow(20002, rnti, 1);
                stateAfterReleaseQosFlow = h.gnbRrc->GetUeManager(rnti)->GetState();
            });

            // t = 55 ms: UE reconnects on same RNTI from CONNECTED_NORMALLY ->
            // ResetContextForFreshConnection() resets SRB1 to SN=0 and calls SendRrcConnectionSetup
            // (due at 75 ms).
            Simulator::Schedule(MilliSeconds(55), [&]() {
                NrRrcSap::RrcConnectionRequest req{};
                req.ueIdentity = 20002;
                h.gnbRrc->GetNrGnbRrcSapProvider()->RecvRrcConnectionRequest(rnti, req);
                Simulator::ScheduleNow([&]() { h.macSpy.bsrTimesByKey.clear(); });
            });

            Simulator::Schedule(MilliSeconds(72), [&]() {
                srb1TxSnAt72Ms = getSrb1Pdcp()->GetStatus().txSn;
                srb1BsrAt72Ms = static_cast<uint32_t>(h.macSpy.bsrTimesByKey[{rnti, 1}].size());
            });

            Simulator::Schedule(MilliSeconds(78), [&]() {
                srb1TxSnAt78Ms = getSrb1Pdcp()->GetStatus().txSn;
                srb0BsrAt78Ms = h.macSpy.bsrTimesByKey[{rnti, 0}];
            });

            Simulator::Stop(MilliSeconds(90));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                stateAfterReleaseQosFlow,
                NrUeManager::CONNECTED_NORMALLY,
                "[2C] Precondition: DoSendReleaseQosFlow keeps UE in CONNECTED_NORMALLY");
            NS_TEST_EXPECT_MSG_EQ(
                srb1TxSnAt72Ms,
                0U,
                "[2C] Stale DRB-release RrcConnectionReconfiguration from CONNECTED_NORMALLY "
                "must be cancelled on SendRrcConnectionSetup instead of poisoning reset SRB1");
            NS_TEST_EXPECT_MSG_EQ(
                srb1BsrAt72Ms,
                0U,
                "[2C] No stale SRB1 BSR may fire at 70 ms from cancelled reconfiguration");
            NS_TEST_EXPECT_MSG_EQ(
                srb1TxSnAt78Ms,
                0U,
                "[2C] SRB1 PDCP txSn must stay 0 after fresh RrcConnectionSetup at 75 ms");
            NS_TEST_EXPECT_MSG_EQ(
                srb0BsrAt78Ms.size(),
                1U,
                "[2C] Fresh RrcConnectionSetup must deliver cleanly on SRB0 at 75 ms");
            if (!srb0BsrAt78Ms.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    srb0BsrAt78Ms.front(),
                    MilliSeconds(75),
                    "[2C] Fresh RrcConnectionSetup must arrive on SRB0 at 75 ms");
            }
        }

        // --- Sub-case 2D: Shrinking dynamic F1-C delay (30 ms -> 10 ms) on reconnect ---
        {
            Config::Reset();
            OrderTrackingGnbRrcSapUser spy;
            Ptr<NrGnbNetDevice> gnbDev = CreateObject<NrGnbNetDevice>();
            Ptr<NrGnbRrc> gnbRrc = CreateObject<NrGnbRrc>();
            Ptr<nr::NrGnbRrcProtocolReal> proto = CreateObject<nr::NrGnbRrcProtocolReal>();
            Ptr<NrNtnF1CProxy> f1c = CreateObject<NrNtnF1CProxy>();
            F1CProxyUnitCleanupGuard guard{f1c, gnbDev, gnbRrc, proto};

            gnbDev->SetAttribute("NrGnbComponentCarrierManager",
                                 PointerValue(CreateObject<NrNoOpComponentCarrierManager>()));
            gnbRrc->AggregateObject(proto);
            gnbRrc->SetNrGnbRrcSapUser(&spy);
            gnbDev->SetRrc(gnbRrc);

            NS_TEST_ASSERT_MSG_EQ(
                f1c->Install(gnbDev,
                             MakeBoundCallback(&StepShrinkingF1DelayProvider,
                                               MilliSeconds(51),
                                               MilliSeconds(30),
                                               MilliSeconds(10))),
                true,
                "[2D] NrNtnF1CProxy::Install with shrinking delay provider must succeed");

            Simulator::Schedule(MilliSeconds(10), [f1c]() {
                f1c->SetupUe(1, NrGnbRrcSapUser::SetupUeParameters{});
            });
            Simulator::Schedule(MilliSeconds(50), [f1c]() {
                NrRrcSap::RrcConnectionReconfiguration hoCmd{};
                hoCmd.rrcTransactionIdentifier = 1;
                hoCmd.haveMobilityControlInfo = true;
                hoCmd.mobilityControlInfo.targetPhysCellId = 2;
                f1c->SendRrcConnectionReconfiguration(1, hoCmd);
            });
            Simulator::Schedule(MilliSeconds(55), [f1c]() {
                NrRrcSap::RrcConnectionSetup freshSetup{};
                freshSetup.rrcTransactionIdentifier = 2;
                f1c->SendRrcConnectionSetup(1, freshSetup);
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                spy.records.size(),
                1U,
                "[2D] Shrinking F1-C delay reconnect must cancel stale HO Command and deliver "
                "only fresh RrcConnectionSetup");
            if (spy.records.size() == 1U)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    spy.records[0].kind == OrderTrackingGnbRrcSapUser::MsgKind::SETUP,
                    true,
                    "[2D] Only delivered message must be fresh RrcConnectionSetup");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spy.records[0].txId),
                                      2U,
                                      "[2D] Delivered Setup must carry txId=2");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    spy.records[0].time,
                    MilliSeconds(65),
                    "[2D] Fresh Setup must incur at least the 10 ms F1-C delay (55 + 10 ms)");
            }
        }
    }

    void DoRun() override
    {
        RunSyncDrbCreatedTests();
        RunCancelStaleDlOnSetupTests();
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
        AddTestCase(new NrNtnF1UProxyBufferedTxSduForwardingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1UProxyInFlightSwitchCancellationTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1CProxyRemoveUeOrderingAndDisposeTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1CProxyUeReleaseRealRrcTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1CProxyIdealRrcUlAndReleaseTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1UProxyDddsLivenessAndCausalCreditTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1UProxySwitchDuRecoveryAckAndWindowTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1CProxyRealRrcIdealUlRoutingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1SplitManagerUeReleaseAndReuseTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1SplitManagerHandoverInAndHighRntiTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1SplitManagerDisposeAndDestructorTestCase(), Duration::QUICK);
        AddTestCase(new NrPdcpAmReestablishAndF1UAmRecoveryTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHelperMultiEpcMmeAndPerSatPointingTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1CProxySapUafAndIdealSetupGuardsTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1UProxyNullRlcSapUserGuardTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnF1SplitSyncDrbAndSetupCancelTestCase(), Duration::QUICK);
    }
};

static NrNtnF1SplitTestSuite g_nrNtnF1SplitTestSuite;

} // namespace
