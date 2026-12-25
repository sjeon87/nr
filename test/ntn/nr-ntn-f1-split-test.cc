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
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <limits>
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
        NrRlc::DoDispose();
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
    }
};

static NrNtnF1SplitTestSuite g_nrNtnF1SplitTestSuite;

} // namespace
