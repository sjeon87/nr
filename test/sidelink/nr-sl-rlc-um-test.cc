// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

#include "nr-sl-rlc-um-test.h"

#include "../nr-rlc-test-utils.h"
#include "nr-sl-test-mock-objects.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/nr-rlc-header.h"
#include "ns3/nr-rlc-tag.h"
#include "ns3/nr-sl-rlc-um.h"
#include "ns3/packet.h"
#include "ns3/simulator.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlRlcUmTest");

NrSlRlcUmTestSuite::NrSlRlcUmTestSuite()
    : TestSuite("nr-sl-rlc-um", Type::UNIT)
{
    AddTestCase(new NrSlRlcUmOneSduTestCase("One SDU, one PDU"), TestCase::Duration::QUICK);
    AddTestCase(new NrSlRlcUmPdbTestCase("Discard Timer and PDB Enforcement"),
                TestCase::Duration::QUICK);
    AddTestCase(new NrSlRlcUmRxTestCase("Receive path delivery modes"), TestCase::Duration::QUICK);
    AddTestCase(new NrSlRlcUmBsrTestCase("Buffer status report header size"),
                TestCase::Duration::QUICK);
}

static NrSlRlcUmTestSuite nrRlcUmTestSuite;

NrSlRlcUmTestCase::NrSlRlcUmTestCase(std::string name)
    : TestCase(name)
{
}

void
NrSlRlcUmTestCase::DoSetup()
{
    // Create transmission PDCP test entity
    m_txPdcp = CreateObject<NrSlTestPdcp>();

    // Create transmission RLC entity
    m_txRlc = CreateObject<NrSlRlcUm>();
    m_txRlc->SetRnti(10);
    m_txRlc->SetLcId(5);

    // Create transmission MAC test entity
    m_txMac = CreateObject<NrSlTestMac>();

    // Connect SAPs: PDCP (TX) <-> RLC (Tx) <-> MAC (Tx)
    m_txPdcp->SetNrSlRlcSapProvider(m_txRlc->GetNrSlRlcSapProvider());
    m_txRlc->SetNrSlRlcSapUser(m_txPdcp->GetNrSlRlcSapUser());

    m_txRlc->SetNrSlMacSapProvider(m_txMac->GetNrSlMacSapProvider());
    m_txMac->SetNrSlMacSapUser(m_txRlc->GetNrSlMacSapUser());
}

void
NrSlRlcUmTestCase::CheckDataReceived(Time time, std::string shouldReceived, std::string assertMsg)
{
    Simulator::Schedule(time,
                        &NrSlRlcUmTestCase::DoCheckDataReceived,
                        this,
                        shouldReceived,
                        assertMsg);
}

void
NrSlRlcUmTestCase::DoCheckDataReceived(std::string shouldReceived, std::string assertMsg)
{
    NS_TEST_ASSERT_MSG_EQ(shouldReceived, m_txMac->GetDataReceived(), assertMsg);
}

/**
 * One SDU, One PDU
 */
NrSlRlcUmOneSduTestCase::NrSlRlcUmOneSduTestCase(std::string name)
    : NrSlRlcUmTestCase(name)
{
}

void
NrSlRlcUmOneSduTestCase::DoRun()
{
    // PDCP entity sends data
    m_txPdcp->SendData(Seconds(0.100), "ABCDEFGHIJKLMNOPQRSTUVWXYZ");

    // MAC entity sends TxOpp to RLC entity
    m_txMac->SendTxOpportunity(Seconds(0.150), 28);
    CheckDataReceived(Seconds(0.200), "ABCDEFGHIJKLMNOPQRSTUVWXYZ", "SDU is not OK");

    Simulator::Run();
    Simulator::Destroy();
}

/**
 * Discard Timer and PDB Enforcement
 */
NrSlRlcUmPdbTestCase::NrSlRlcUmPdbTestCase(std::string name)
    : NrSlRlcUmTestCase(name)
{
}

void
NrSlRlcUmPdbTestCase::DoRun()
{
    m_txRlc->SetPacketDelayBudgetMs(40);
    m_txRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(true));
    m_txRlc->TraceConnectWithoutContext("TxDrop",
                                        MakeCallback(&NrSlRlcUmPdbTestCase::TxDropCallback, this));

    // PDCP entity sends data
    m_txPdcp->SendData(Seconds(0.100), "ABCDEFGHIJKLM");
    m_txPdcp->SendData(Seconds(0.150), "NOPQRSTUVWXYZ");

    // MAC entity sends TxOpp to RLC entity
    m_txMac->SendTxOpportunity(Seconds(0.175), 30);
    CheckDataReceived(Seconds(0.200), "NOPQRSTUVWXYZ", "SDU is not OK");

    Simulator::Run();
    Simulator::Destroy();

    NS_TEST_ASSERT_MSG_EQ(m_pktDrop, true, "No packet was dropped");
}

void
NrSlRlcUmPdbTestCase::TxDropCallback(Ptr<const Packet> p)
{
    NS_TEST_ASSERT_MSG_EQ(m_pktDrop, false, "More than one packet has been dropped");

    m_pktDrop = true;
}

/**
 * Receive path delivery modes
 */
namespace
{
/// Payload size of the SDU with SN 0; the size of any other SDU is this plus its SN
const uint32_t SL_RLC_TEST_BASE_SDU_SIZE = 100;

/// MAC SAP provider capturing every PDU handed down by a transmitting RLC entity
class NrSlRlcTestCaptureMac : public NrSlMacSapProvider
{
  public:
    void TransmitNrSlRlcPdu(const NrSlRlcPduParameters& params) override
    {
        m_pdus.push_back(params.pdu);
    }

    void ReportNrSlBufferStatus(const NrSlReportBufferStatusParameters& params) override
    {
        m_txQueueSize = params.txQueueSize;
    }

    std::vector<Ptr<Packet>> m_pdus; ///< captured PDUs in transmission order
    uint32_t m_txQueueSize{0};       ///< transmit queue size of the last buffer status report
};
} // namespace

NrSlRlcUmRxTestCase::NrSlRlcUmRxTestCase(std::string name)
    : TestCase(name)
{
}

Ptr<NrSlRlc>
NrSlRlcUmRxTestCase::CreateRlc(bool outOfOrder)
{
    m_delivered.clear();
    m_deliveredSdus.clear();
    Ptr<NrSlRlcUm> rlc = CreateObject<NrSlRlcUm>();
    rlc->SetAttribute("OutOfOrderDelivery", BooleanValue(outOfOrder));
    rlc->SetRlcChannelType(NrSlRlc::STCH);
    rlc->SetNrSlRlcSapUser(&m_sapUser);
    return rlc;
}

void
NrSlRlcUmRxTestCase::ReceivePdu(Ptr<NrSlRlc> rlc, uint16_t sn)
{
    NrRlcHeader header;
    header.SetSequenceNumber(nr::SequenceNumber10(sn));
    header.PushExtensionBit(NrRlcHeader::DATA_FIELD_FOLLOWS);
    header.SetFramingInfo(NrRlcHeader::FIRST_BYTE | NrRlcHeader::LAST_BYTE);

    Ptr<Packet> pdu = Create<Packet>(SL_RLC_TEST_BASE_SDU_SIZE + sn);
    pdu->AddHeader(header);
    NrRlcTag tag(Simulator::Now());
    pdu->AddByteTag(tag);

    ReceiveCapturedPdu(rlc, pdu);
}

void
NrSlRlcUmRxTestCase::ReceiveCapturedPdu(Ptr<NrSlRlc> rlc, Ptr<Packet> pdu)
{
    rlc->GetNrSlMacSapUser()->ReceiveNrSlRlcPdu(
        NrSlMacSapUser::NrSlReceiveRlcPduParameters(pdu->Copy(), 10, 5, 1, 2));
}

void
NrSlRlcUmRxTestCase::DoReceiveNrSlPdcpPdu(Ptr<Packet> p)
{
    m_delivered +=
        (m_delivered.empty() ? "" : " ") + std::to_string(p->GetSize() - SL_RLC_TEST_BASE_SDU_SIZE);
    m_deliveredSdus.push_back(p);
}

void
NrSlRlcUmRxTestCase::VerifyDeliveredOnce(const std::vector<std::pair<uint8_t, uint32_t>>& expected,
                                         const std::string& label)
{
    NS_TEST_ASSERT_MSG_EQ(m_deliveredSdus.size(),
                          expected.size(),
                          label << ": number of delivered SDUs");
    for (const auto& [fill, size] : expected)
    {
        const auto delivered =
            std::count_if(m_deliveredSdus.begin(),
                          m_deliveredSdus.end(),
                          [fill, size](const auto& sdu) { return IsUniformSdu(sdu, fill, size); });
        NS_TEST_ASSERT_MSG_EQ(delivered,
                              1,
                              label << ": SDU '" << (char)fill << "' (" << size
                                    << " bytes) must be delivered once, byte-exact");
    }
}

void
NrSlRlcUmRxTestCase::TestOutOfOrderLatePdu()
{
    Ptr<NrSlRlc> rlc = CreateRlc(true);

    ReceivePdu(rlc, 0);
    ReceivePdu(rlc, 2);
    ReceivePdu(rlc, 3);
    ReceivePdu(rlc, 4);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 2 3 4", "PDUs after a hole must not wait for it");

    ReceivePdu(rlc, 3);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 2 3 4", "A duplicate must not be delivered");

    ReceivePdu(rlc, 1);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 2 3 4 1", "A late PDU must be delivered immediately");

    ReceivePdu(rlc, 5);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 2 3 4 1 5", "The next new PDU must not wait");

    Simulator::Run();
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 2 3 4 1 5", "Nothing may remain for t-Reordering");
    Simulator::Destroy();
}

void
NrSlRlcUmRxTestCase::TestOutOfOrderExpiry()
{
    Ptr<NrSlRlc> rlc = CreateRlc(true);

    ReceivePdu(rlc, 0);
    ReceivePdu(rlc, 2);
    ReceivePdu(rlc, 3);
    Simulator::Run();
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 2 3", "t-Reordering must not deliver again");

    ReceivePdu(rlc, 1);
    ReceivePdu(rlc, 3);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 2 3", "SNs below VR(UR) must be discarded");

    ReceivePdu(rlc, 4);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 2 3 4", "The next new PDU must be delivered");
    Simulator::Destroy();
}

void
NrSlRlcUmRxTestCase::TestOutOfOrderWrap()
{
    Ptr<NrSlRlc> rlc = CreateRlc(true);

    ReceivePdu(rlc, 1022);
    ReceivePdu(rlc, 0);
    ReceivePdu(rlc, 1);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1022 0 1", "PDUs after a hole must not wait for it");

    ReceivePdu(rlc, 1023);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1022 0 1 1023", "A late PDU must be delivered immediately");

    ReceivePdu(rlc, 0);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1022 0 1 1023", "A duplicate must not be delivered");

    ReceivePdu(rlc, 2);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1022 0 1 1023 2", "The next new PDU must not wait");

    Simulator::Run();
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1022 0 1 1023 2", "Nothing may remain for t-Reordering");
    Simulator::Destroy();
}

void
NrSlRlcUmRxTestCase::TestInOrder()
{
    Ptr<NrSlRlc> rlc = CreateRlc(false);

    ReceivePdu(rlc, 0);
    ReceivePdu(rlc, 2);
    ReceivePdu(rlc, 3);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0", "PDUs after a hole must wait for it");

    ReceivePdu(rlc, 1);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 1 2 3", "Filling the hole must release the PDUs");

    ReceivePdu(rlc, 5);
    ReceivePdu(rlc, 6);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 1 2 3", "PDUs after a new hole must wait for it");

    Simulator::Run();
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "0 1 2 3 5 6", "t-Reordering expiry must release the PDUs");
    Simulator::Destroy();
}

void
NrSlRlcUmRxTestCase::TestInOrderWrap()
{
    Ptr<NrSlRlc> rlc = CreateRlc(false);

    ReceivePdu(rlc, 1022);
    ReceivePdu(rlc, 0);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1022", "A PDU after a hole must wait for it");

    ReceivePdu(rlc, 1023);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1022 1023 0", "VR(UR) must advance across the wrap");
    Simulator::Destroy();
}

void
NrSlRlcUmRxTestCase::TestInOrderWindowSlideAcrossWrap()
{
    Ptr<NrSlRlc> rlc = CreateRlc(false);

    ReceivePdu(rlc, 1000);
    ReceivePdu(rlc, 1002);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1000", "A PDU after a hole must wait for it");

    // The window becomes [1003, 490], so SN 1002 falls outside it although SN 490
    // has the lower buffer key
    ReceivePdu(rlc, 490);
    NS_TEST_ASSERT_MSG_EQ(m_delivered, "1000 1002", "The SN outside the window must be delivered");

    Simulator::Run();
    NS_TEST_ASSERT_MSG_EQ(m_delivered,
                          "1000 1002 490",
                          "t-Reordering expiry must release the last PDU");
    Simulator::Destroy();
}

void
NrSlRlcUmRxTestCase::TestOutOfOrderDataIntegrity()
{
    // 'C' spans at least three 40-byte PDUs, so that a PDU carries a middle segment only.
    const std::vector<NrRlcSduSpec> txSdus =
        {{'A', 45}, {'B', 52}, {'C', 150}, {'D', 66}, {'E', 73}, {'F', 80}};

    Ptr<NrSlRlcUm> txRlc = CreateObject<NrSlRlcUm>();
    NrSlRlcTestCaptureMac capture;
    txRlc->SetNrSlMacSapProvider(&capture);
    for (const auto& [fill, size] : txSdus)
    {
        txRlc->GetNrSlRlcSapProvider()->TransmitNrSlPdcpPdu(
            NrSlRlcSapProvider::NrSlTransmitPdcpPduParameters(MakeUniformSdu(fill, size),
                                                              0,
                                                              0,
                                                              0,
                                                              0));
    }
    for (uint32_t i = 0; i < 20; i++)
    {
        txRlc->GetNrSlMacSapUser()->NotifyNrSlTxOpportunity(
            NrSlMacSapUser::NrSlTxOpportunityParameters(40, 0, 0, 0, 0, 0, 0, 0));
    }
    txRlc->Dispose();
    const std::vector<Ptr<Packet>>& pdus = capture.m_pdus;
    NS_TEST_ASSERT_MSG_GT(pdus.size(), 4U, "The SDUs must be segmented across several PDUs");

    // The first PDU received sets VR(UR), so every scenario delivers SN 0 first: a lower SN
    // arriving after a higher one is a later PDU, not a reordered one.

    // Scenario 1: after the first PDU, every PDU arrives in reverse SN order. Each SDU is
    // delivered as soon as its last segment arrives, without waiting for t-Reordering.
    {
        Ptr<NrSlRlcUm> rxRlc = DynamicCast<NrSlRlcUm>(CreateRlc(true));
        ReceiveCapturedPdu(rxRlc, pdus.front());
        for (auto it = pdus.rbegin(); it != pdus.rend() - 1; ++it)
        {
            ReceiveCapturedPdu(rxRlc, *it);
        }
        VerifyDeliveredOnce(txSdus, "reverse order, before t-Reordering");
        Simulator::Run();
        VerifyDeliveredOnce(txSdus, "reverse order");
        NS_TEST_ASSERT_MSG_EQ(rxRlc->m_outOfOrderSegments.size(),
                              0,
                              "reverse order: no segment may be left held");
    }

    // Scenario 2: two adjacent PDUs swapped, as a HARQ retransmission overtaken by the
    // next transport block.
    {
        Ptr<NrSlRlcUm> rxRlc = DynamicCast<NrSlRlcUm>(CreateRlc(true));
        std::vector<Ptr<Packet>> reordered = pdus;
        std::swap(reordered.at(2), reordered.at(3));
        for (const auto& pdu : reordered)
        {
            ReceiveCapturedPdu(rxRlc, pdu);
        }
        VerifyDeliveredOnce(txSdus, "swapped, before t-Reordering");
        Simulator::Run();
        VerifyDeliveredOnce(txSdus, "swapped");
    }

    // Scenario 3: the PDU carrying only a middle segment of 'C' is lost. 'C' must never be
    // delivered, every other SDU must be, and the held segments of 'C' must be discarded
    // once t-Reordering gives the lost PDU up.
    {
        uint32_t lostIndex = pdus.size();
        for (uint32_t i = 1; i + 1 < pdus.size(); i++)
        {
            std::set<uint8_t> fills = FillsInPdu<NrRlcHeader>(pdus.at(i));
            if (fills.size() == 1 && fills.count('C') == 1 &&
                FillsInPdu<NrRlcHeader>(pdus.at(i - 1)).count('C') == 1 &&
                FillsInPdu<NrRlcHeader>(pdus.at(i + 1)).count('C') == 1)
            {
                lostIndex = i;
                break;
            }
        }
        NS_TEST_ASSERT_MSG_LT(lostIndex, pdus.size(), "A PDU must carry a middle segment of 'C'");
        std::vector<NrRlcSduSpec> expected;
        for (const auto& sdu : txSdus)
        {
            if (sdu.first != 'C')
            {
                expected.push_back(sdu);
            }
        }

        Ptr<NrSlRlcUm> rxRlc = DynamicCast<NrSlRlcUm>(CreateRlc(true));
        ReceiveCapturedPdu(rxRlc, pdus.front());
        for (uint32_t i = pdus.size() - 1; i > 0; i--)
        {
            if (i != lostIndex)
            {
                ReceiveCapturedPdu(rxRlc, pdus.at(i));
            }
        }
        Simulator::Run();
        VerifyDeliveredOnce(expected, "middle segment lost");
        NS_TEST_ASSERT_MSG_EQ(rxRlc->m_outOfOrderSegments.size(),
                              0,
                              "The segments of an SDU that cannot complete must be discarded");
    }

    // Scenario 4: a PDU is duplicated after its SDUs were delivered; nothing may be
    // delivered twice.
    {
        Ptr<NrSlRlcUm> rxRlc = DynamicCast<NrSlRlcUm>(CreateRlc(true));
        for (const auto& pdu : pdus)
        {
            ReceiveCapturedPdu(rxRlc, pdu);
        }
        ReceiveCapturedPdu(rxRlc, pdus.at(3));
        Simulator::Run();
        VerifyDeliveredOnce(txSdus, "duplicated PDU");
    }

    Simulator::Destroy();
}

void
NrSlRlcUmRxTestCase::DoRun()
{
    TestOutOfOrderLatePdu();
    TestOutOfOrderExpiry();
    TestOutOfOrderWrap();
    TestInOrder();
    TestInOrderWrap();
    TestInOrderWindowSlideAcrossWrap();
    TestOutOfOrderDataIntegrity();
}

NrSlRlcUmBsrTestCase::NrSlRlcUmBsrTestCase(std::string name)
    : TestCase(name)
{
}

void
NrSlRlcUmBsrTestCase::RunScenario(const std::vector<uint32_t>& sduSizes,
                                  uint32_t expectedHeader,
                                  const std::vector<uint32_t>& opportunities,
                                  const std::vector<uint32_t>& expectedPduSizes)
{
    Ptr<NrSlRlcUm> txRlc = CreateObject<NrSlRlcUm>();
    NrSlRlcTestCaptureMac capture;
    txRlc->SetNrSlMacSapProvider(&capture);
    uint32_t dataSize = 0;
    for (auto size : sduSizes)
    {
        txRlc->GetNrSlRlcSapProvider()->TransmitNrSlPdcpPdu(
            NrSlRlcSapProvider::NrSlTransmitPdcpPduParameters(MakeUniformSdu('A', size),
                                                              0,
                                                              0,
                                                              0,
                                                              0));
        dataSize += size;
    }
    NS_TEST_ASSERT_MSG_EQ(capture.m_txQueueSize,
                          dataSize + expectedHeader,
                          "Wrong buffer status report for " << sduSizes.size() << " SDUs");

    // A final opportunity after the listed ones must find the buffer empty
    std::vector<uint32_t> offered = opportunities;
    offered.push_back(opportunities.back());
    for (auto bytes : offered)
    {
        txRlc->GetNrSlMacSapUser()->NotifyNrSlTxOpportunity(
            NrSlMacSapUser::NrSlTxOpportunityParameters(bytes, 0, 0, 0, 0, 0, 0, 0));
    }
    NS_TEST_ASSERT_MSG_EQ(capture.m_pdus.size(),
                          expectedPduSizes.size(),
                          "Wrong number of PDUs for " << sduSizes.size() << " SDUs");
    for (std::size_t i = 0; i < capture.m_pdus.size() && i < expectedPduSizes.size(); i++)
    {
        NS_TEST_ASSERT_MSG_EQ(capture.m_pdus[i]->GetSize(),
                              expectedPduSizes[i],
                              "Wrong size of PDU " << i);
    }
    txRlc->Dispose();
    Simulator::Destroy();
}

void
NrSlRlcUmBsrTestCase::DoRun()
{
    // Header: 2-byte fixed part plus E/LI fields of 2, 1, 2, 1... bytes
    RunScenario({100}, 2, {102}, {102});
    RunScenario({100, 100, 100}, 5, {305}, {305});
    RunScenario({100, 100, 100, 100, 100}, 8, {508}, {508});
    // An SDU above 2047 bytes ends its PDU; the next SDU needs a new fixed header
    RunScenario({100, 2100, 100}, 6, {2204, 102}, {2204, 102});
    // A 1-byte last SDU needs one spare byte, or the packing leaves it behind
    RunScenario({100, 100, 1}, 6, {207}, {206});
}
