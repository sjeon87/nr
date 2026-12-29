/*
 * Copyright (c) 2011-2018 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Authors:
 *   Nicola Baldo <nbaldo@cttc.es>
 *   Manuel Requena <manuel.requena@cttc.es>
 */

/**
 * @ingroup test
 * @file nr-test-qos-rule-classifier.cc
 *
 * @brief Unit test suite `nr-qos-rule-classifier` for NrQosRuleClassifier, NrQosRule, and
 * NrHelper::ActivateDedicatedQosFlow(NetDeviceContainer). Each classifier case builds a UDP
 * packet with a crafted IPv4 or IPv4-mapped IPv6 header (source/destination address, ports and
 * TOS/traffic class) and classifies it, in a given direction, against classifiers populated with
 * QoS rules whose packet filters combine address masks/prefixes, port ranges and TOS values. It
 * asserts that Classify() returns the expected rule identifier for matching packets and no value
 * (nullopt) when no rule should match. The same rule configurations are exercised with both IPv4
 * and IPv4-mapped IPv6 addressing. Further cases check NrQosRule::Remove() and verify that
 * NrHelper::ActivateDedicatedQosFlow(NetDeviceContainer) activates dedicated QoS flows and BWP
 * routing across all UEs in the container rather than returning after UE 0.
 */

#include "ns3/boolean.h"
#include "ns3/bwp-manager-gnb.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/double.h"
#include "ns3/iana-ieee802-numbers.h"
#include "ns3/iana-internet-protocol-numbers.h"
#include "ns3/ideal-beamforming-algorithm.h"
#include "ns3/ideal-beamforming-helper.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv6-header.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/log.h"
#include "ns3/mobility-helper.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-epc-helper.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-pdcp.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-qos-flow.h"
#include "ns3/nr-qos-rule-classifier.h"
#include "ns3/nr-radio-bearer-info.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/packet.h"
#include "ns3/pointer.h"
#include "ns3/rng-seed-manager.h"
#include "ns3/simulator.h"
#include "ns3/tcp-header.h"
#include "ns3/test.h"
#include "ns3/udp-client-server-helper.h"
#include "ns3/udp-header.h"
#include "ns3/udp-server.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <iomanip>
#include <map>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrTestQosRuleClassifier");

/**
 * @ingroup nr-test
 *
 * @brief Test case to check the functionality of the QoS rule Classifier. Test
 * consist of defining different QoS rule configurations, i.e. direction, ports,
 * address, and it is checking if the clasiffication of UDP packets is
 * done correctly.
 */
class NrQosRuleClassifierTestCase : public TestCase
{
  public:
    /**
     * Constructor
     *
     * @param c the QoS rule classifier
     * @param d the QoS rule direction
     * @param sa the source address (in IPv4 format)
     * @param da the destination address (in IPv4 format)
     * @param sp the source port
     * @param dp the destination port
     * @param tos the TOS
     * @param ruleId the QoS rule ID
     * @param useIpv6 use IPv6 or IPv4 addresses. If set, addresses will be used as IPv4 mapped
     * addresses
     */
    NrQosRuleClassifierTestCase(Ptr<NrQosRuleClassifier> c,
                                NrQosRule::Direction d,
                                std::string sa,
                                std::string da,
                                uint16_t sp,
                                uint16_t dp,
                                uint8_t tos,
                                uint32_t ruleId,
                                bool useIpv6);

    ~NrQosRuleClassifierTestCase() override;

  private:
    Ptr<NrQosRuleClassifier> m_c; ///< the QoS rule classifier
    NrQosRule::Direction m_d;     ///< the QoS rule direction
    uint8_t m_ruleId;             ///< the QoS rule ID
    bool m_useIpv6;               ///< use IPv4 or IPv6 header/addresses
    Ipv4Header m_ipHeader;        ///< the IPv4 header
    Ipv6Header m_ipv6Header;      ///< the IPv6 header
    UdpHeader m_udpHeader;        ///< the UDP header
    TcpHeader m_tcpHeader;        ///< the TCP header

    /**
     * Build name string
     * @param c the QoS rule classifier
     * @param d the QoS rule direction
     * @param sa the source address
     * @param da the destination address
     * @param sp the source port
     * @param dp the destination port
     * @param tos the TOS
     * @param ruleId the QoS rule ID
     * @param useIpv6 use IPv6 or IPv4 addresses. If set, addresses will be used as IPv4
     * mapped addresses
     * @returns the name string
     */
    static std::string BuildNameString(Ptr<NrQosRuleClassifier> c,
                                       NrQosRule::Direction d,
                                       std::string sa,
                                       std::string da,
                                       uint16_t sp,
                                       uint16_t dp,
                                       uint8_t tos,
                                       uint32_t ruleId,
                                       bool useIpv6);

    void DoRun() override;
};

NrQosRuleClassifierTestCase::NrQosRuleClassifierTestCase(Ptr<NrQosRuleClassifier> c,
                                                         NrQosRule::Direction d,
                                                         std::string sa,
                                                         std::string da,
                                                         uint16_t sp,
                                                         uint16_t dp,
                                                         uint8_t tos,
                                                         uint32_t ruleId,
                                                         bool useIpv6)
    : TestCase(BuildNameString(c, d, sa, da, sp, dp, tos, ruleId, useIpv6)),
      m_c(c),
      m_d(d),
      m_ruleId(ruleId),
      m_useIpv6(useIpv6)
{
    NS_LOG_FUNCTION(this << c << d << sa << da << sp << dp << tos << ruleId << useIpv6);

    if (m_useIpv6)
    {
        m_ipv6Header.SetSource(Ipv6Address::MakeIpv4MappedAddress(Ipv4Address(sa.c_str())));
        m_ipv6Header.SetDestination(Ipv6Address::MakeIpv4MappedAddress(Ipv4Address(da.c_str())));
        m_ipv6Header.SetTrafficClass(tos);
        m_ipv6Header.SetPayloadLength(8); // Full UDP header
        m_ipv6Header.SetNextHeader(iana::internetprotocolnumbers::UDP);
    }
    else
    {
        m_ipHeader.SetSource(Ipv4Address(sa.c_str()));
        m_ipHeader.SetDestination(Ipv4Address(da.c_str()));
        m_ipHeader.SetTos(tos);
        m_ipHeader.SetPayloadSize(8); // Full UDP header
        m_ipHeader.SetProtocol(iana::internetprotocolnumbers::UDP);
    }

    m_udpHeader.SetSourcePort(sp);
    m_udpHeader.SetDestinationPort(dp);
}

NrQosRuleClassifierTestCase::~NrQosRuleClassifierTestCase()
{
}

std::string
NrQosRuleClassifierTestCase::BuildNameString(Ptr<NrQosRuleClassifier> c,
                                             NrQosRule::Direction d,
                                             std::string sa,
                                             std::string da,
                                             uint16_t sp,
                                             uint16_t dp,
                                             uint8_t tos,
                                             uint32_t ruleId,
                                             bool useIpv6)
{
    std::ostringstream oss;
    oss << c << "  d = " << d;
    if (useIpv6)
    {
        oss << ", sa = " << Ipv6Address::MakeIpv4MappedAddress(Ipv4Address(sa.c_str()))
            << ", da = " << Ipv6Address::MakeIpv4MappedAddress(Ipv4Address(da.c_str()));
    }
    else
    {
        oss << ", sa = " << sa << ", da = " << da;
    }
    oss << ", sp = " << sp << ", dp = " << dp << ", tos = 0x" << std::hex << (int)tos
        << " --> ruleId = " << ruleId;
    return oss.str();
}

void
NrQosRuleClassifierTestCase::DoRun()
{
    ns3::PacketMetadata::Enable();

    Ptr<Packet> udpPacket = Create<Packet>();
    udpPacket->AddHeader(m_udpHeader);
    if (m_useIpv6)
    {
        udpPacket->AddHeader(m_ipv6Header);
    }
    else
    {
        udpPacket->AddHeader(m_ipHeader);
    }
    NS_LOG_LOGIC(this << *udpPacket);
    auto obtainedRuleId =
        m_c->Classify(udpPacket,
                      m_d,
                      m_useIpv6 ? iana::ieee802numbers::IPV6 : iana::ieee802numbers::IPV4);

    // Special case: m_ruleId == 0 means we expect no match (std::nullopt)
    if (m_ruleId == 0)
    {
        NS_TEST_ASSERT_MSG_EQ(obtainedRuleId.has_value(),
                              false,
                              "classification should return nullopt for no match");
    }
    else
    {
        NS_TEST_ASSERT_MSG_EQ(obtainedRuleId.has_value(),
                              true,
                              "classification should return a value");
        NS_TEST_ASSERT_MSG_EQ(+obtainedRuleId.value(),
                              +m_ruleId,
                              "bad classification of UDP packet");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief Test case to check NrQosRule::Remove(). Two packet filters are added
 * to a QoS rule and removed one at a time, checking the return value of
 * Remove() and the remaining packet filters after each step, including the
 * removal of a filter that is not present and removal from an empty rule.
 */
class NrQosRuleRemoveTestCase : public TestCase
{
  public:
    NrQosRuleRemoveTestCase();

  private:
    void DoRun() override;
};

NrQosRuleRemoveTestCase::NrQosRuleRemoveTestCase()
    : TestCase("NrQosRule packet filter removal")
{
}

void
NrQosRuleRemoveTestCase::DoRun()
{
    NrQosRule::PacketFilter f1;
    f1.remotePortStart = 1000;
    f1.remotePortEnd = 1000;
    NrQosRule::PacketFilter f2;
    f2.remotePortStart = 2000;
    f2.remotePortEnd = 2000;

    Ptr<NrQosRule> rule = Create<NrQosRule>();
    rule->Add(f1);
    rule->Add(f2);
    NS_TEST_ASSERT_MSG_EQ(rule->GetPacketFilters().size(), 2, "expected two packet filters");

    NS_TEST_ASSERT_MSG_EQ(rule->Remove(f1), true, "removal of f1 should succeed");
    NS_TEST_ASSERT_MSG_EQ(rule->GetPacketFilters().size(), 1, "expected one packet filter");
    NS_TEST_ASSERT_MSG_EQ((rule->GetPacketFilters().front() == f2),
                          true,
                          "remaining packet filter should be f2");

    NS_TEST_ASSERT_MSG_EQ(rule->Remove(f1), false, "f1 is no longer present");
    NS_TEST_ASSERT_MSG_EQ(rule->GetPacketFilters().size(), 1, "expected one packet filter");

    NS_TEST_ASSERT_MSG_EQ(rule->Remove(f2), true, "removal of f2 should succeed");
    NS_TEST_ASSERT_MSG_EQ(rule->GetPacketFilters().empty(), true, "expected no packet filters");
    NS_TEST_ASSERT_MSG_EQ(rule->Remove(f2), false, "removal from an empty rule should fail");

    // The filter count is decremented on removal, so a new filter gets id 0
    NS_TEST_ASSERT_MSG_EQ(+rule->Add(f1), 0, "packet filter id should restart at 0");
}

namespace
{

/**
 * @ingroup nr-test
 *
 * @brief Minimal NrEpcHelper stub that records every ActivateQosFlow invocation.
 */
class RecordingNrEpcHelper : public NrEpcHelper
{
  public:
    /**
     * @brief Captured arguments and allocated QFI for one ActivateQosFlow call.
     */
    struct ActivationRecord
    {
        Ptr<NetDevice> ueDevice;                     ///< UE NetDevice passed to EPC
        uint64_t imsi{0};                            ///< UE IMSI passed to EPC
        NrQosFlow flow;                              ///< QoS flow parameters
        std::list<NrQosRule::PacketFilter> filters;  ///< Snapshot of rule packet filters
        uint8_t precedence{0};                       ///< Snapshot of rule precedence
        uint8_t assignedQfi{0};                      ///< QFI returned for this activation
    };

    /**
     * @brief Return all recorded ActivateQosFlow invocations.
     * @return Const reference to the recorded activations.
     */
    const std::vector<ActivationRecord>& GetRecords() const
    {
        return m_records;
    }

    /**
     * @brief Clear recorded activations while preserving per-UE QFI counters.
     */
    void ClearRecords()
    {
        m_records.clear();
    }

    void AddGnb(Ptr<Node> /* gnbNode */,
                Ptr<NetDevice> /* nrGnbNetDevice */,
                uint16_t /* cellId */) override
    {
    }

    void AddUe(Ptr<NetDevice> /* ueNrDevice */, uint64_t /* imsi */) override
    {
    }

    void AddX2Interface(Ptr<Node> /* gnbNode1 */, Ptr<Node> /* gnbNode2 */) override
    {
    }

    void AddS1Interface(Ptr<Node> /* gnb */,
                        Ipv4Address /* gnbAddress */,
                        Ipv4Address /* sgwAddress */,
                        uint16_t /* cellId */) override
    {
    }

    uint8_t ActivateQosFlow(Ptr<NetDevice> ueNrDevice,
                            uint64_t imsi,
                            Ptr<NrQosRule> rule,
                            NrQosFlow flow) override
    {
        // Match NrEpcMmeApplication QFI numbering: QFI 1 is default, QFI 2 is sidelink,
        // so dedicated QoS flows start at QFI 3 per UE.
        uint8_t& nextQfi = m_nextQfiByImsi[imsi];
        if (nextQfi == 0)
        {
            nextQfi = 3;
        }
        else
        {
            ++nextQfi;
        }

        ActivationRecord rec;
        rec.ueDevice = ueNrDevice;
        rec.imsi = imsi;
        rec.flow = flow;
        if (rule)
        {
            rec.filters = rule->GetPacketFilters();
            rec.precedence = rule->GetPrecedence();
        }
        rec.assignedQfi = nextQfi;
        m_records.push_back(rec);
        return nextQfi;
    }

    Ptr<Node> GetSgwNode() const override
    {
        return nullptr;
    }

    Ptr<Node> GetPgwNode() const override
    {
        return nullptr;
    }

    Ipv4InterfaceContainer AssignUeIpv4Address(NetDeviceContainer /* ueDevices */) override
    {
        return {};
    }

    Ipv6InterfaceContainer AssignUeIpv6Address(NetDeviceContainer /* ueDevices */) override
    {
        return {};
    }

    Ipv4Address GetUeDefaultGatewayAddress() override
    {
        return Ipv4Address::GetZero();
    }

    Ipv6Address GetUeDefaultGatewayAddress6() override
    {
        return Ipv6Address::GetZero();
    }

    int64_t AssignStreams(int64_t /* stream */) override
    {
        return 0;
    }

    std::pair<Ptr<Node>, Ipv4Address> SetupRemoteHost(std::optional<std::string> /* dataRate */,
                                                      std::optional<uint16_t> /* mtu */,
                                                      std::optional<Time> /* delay */) override
    {
        return {nullptr, Ipv4Address::GetZero()};
    }

    std::pair<Ptr<Node>, Ipv6Address> SetupRemoteHost6(std::optional<std::string> /* dataRate */,
                                                       std::optional<uint16_t> /* mtu */,
                                                       std::optional<Time> /* delay */) override
    {
        return {nullptr, Ipv6Address::GetZero()};
    }

  private:
    std::vector<ActivationRecord> m_records; ///< Recorded ActivateQosFlow calls
    std::map<uint64_t, uint8_t> m_nextQfiByImsi; ///< Last allocated QFI per IMSI
};

/**
 * @brief Summary of an active Data Radio Bearer observed on the gNB for a UE.
 */
struct MultiUeDrbSummary
{
    uint8_t qfi{0};      ///< QoS Flow Identifier
    uint8_t fiveQi{0};   ///< 5QI value
    uint8_t lcid{0};     ///< Logical Channel ID
    uint8_t bwpIndex{0}; ///< BWP index selected by BwpManagerGnb
};

/**
 * @brief Trace accumulator for the multi-UE dedicated QoS flow BWP test.
 */
struct MultiUeDedicatedFlowTraceState
{
    Time trafficWindowStart;                                       ///< Start of UDP traffic window
    std::map<uint64_t, std::vector<uint8_t>> ueRrcDrbLcidsByImsi;  ///< UE RRC DRB LCIDs per IMSI
    std::map<uint32_t, uint16_t> rntiByUeIdx;                      ///< Assigned RNTI per UE index
    std::map<uint32_t, std::vector<MultiUeDrbSummary>> gnbDrbsByUe; ///< gNB DRBs per UE index
    std::map<uint16_t, std::map<uint8_t, uint32_t>> dlPdcpTxByRntiQfi; ///< DL PDCP TX count
    std::map<uint16_t, std::map<uint8_t, uint32_t>> ulPdcpRxByRntiQfi; ///< UL PDCP RX count
    std::map<uint16_t, std::map<uint8_t, uint32_t>> dlSchedByRntiBwp;  ///< DL MAC grants per BWP
    std::map<uint16_t, std::map<uint8_t, uint32_t>> ulSchedByRntiBwp;  ///< UL MAC grants per BWP
};

/**
 * @brief Record a UE RRC DrbCreated event.
 *
 * @param state Trace state accumulator.
 * @param imsi UE IMSI.
 * @param cellId Serving cell ID.
 * @param rnti UE RNTI.
 * @param lcid Created logical channel ID.
 */
void
OnMultiUeDrbCreated(MultiUeDedicatedFlowTraceState* state,
                    uint64_t imsi,
                    uint16_t /* cellId */,
                    uint16_t /* rnti */,
                    uint8_t lcid)
{
    state->ueRrcDrbLcidsByImsi[imsi].push_back(lcid);
}

/**
 * @brief Record a gNB PDCP DL TxPDU event keyed by RNTI and QFI.
 *
 * @param state Trace state accumulator.
 * @param qfi QoS Flow Identifier of the DRB.
 * @param rnti UE RNTI.
 * @param lcid Logical channel ID.
 * @param size PDU size in bytes.
 */
void
OnMultiUeGnbPdcpTxPdu(MultiUeDedicatedFlowTraceState* state,
                      uint8_t qfi,
                      uint16_t rnti,
                      uint8_t /* lcid */,
                      uint32_t /* size */)
{
    if (Simulator::Now() >= state->trafficWindowStart)
    {
        state->dlPdcpTxByRntiQfi[rnti][qfi]++;
    }
}

/**
 * @brief Record a gNB PDCP UL RxPDU event keyed by RNTI and QFI.
 *
 * @param state Trace state accumulator.
 * @param qfi QoS Flow Identifier of the DRB.
 * @param rnti UE RNTI.
 * @param lcid Logical channel ID.
 * @param size PDU size in bytes.
 * @param delay PDU delay in nanoseconds.
 */
void
OnMultiUeGnbPdcpRxPdu(MultiUeDedicatedFlowTraceState* state,
                      uint8_t qfi,
                      uint16_t rnti,
                      uint8_t /* lcid */,
                      uint32_t /* size */,
                      uint64_t /* delay */)
{
    if (Simulator::Now() >= state->trafficWindowStart)
    {
        state->ulPdcpRxByRntiQfi[rnti][qfi]++;
    }
}

/**
 * @brief Record a gNB MAC DL scheduling grant during the traffic window.
 *
 * @param state Trace state accumulator.
 * @param info Scheduling callback info containing RNTI and BWP ID.
 */
void
OnMultiUeGnbDlScheduling(MultiUeDedicatedFlowTraceState* state, NrSchedulingCallbackInfo info)
{
    if (Simulator::Now() >= state->trafficWindowStart)
    {
        state->dlSchedByRntiBwp[info.m_rnti][info.m_bwpId]++;
    }
}

/**
 * @brief Record a gNB MAC UL scheduling grant during the traffic window.
 *
 * @param state Trace state accumulator.
 * @param info Scheduling callback info containing RNTI and BWP ID.
 */
void
OnMultiUeGnbUlScheduling(MultiUeDedicatedFlowTraceState* state, NrSchedulingCallbackInfo info)
{
    if (Simulator::Now() >= state->trafficWindowStart)
    {
        state->ulSchedByRntiBwp[info.m_rnti][info.m_bwpId]++;
    }
}

/**
 * @brief Inspect gNB DRBs and attach PDCP traces for all UEs after RRC connection setup.
 *
 * @param state Trace state accumulator.
 * @param gnbDev gNB NetDevice.
 * @param ueDevs Container of UE NetDevices.
 */
void
InspectGnbDrbsAndConnectPdcp(MultiUeDedicatedFlowTraceState* state,
                             Ptr<NrGnbNetDevice> gnbDev,
                             NetDeviceContainer ueDevs)
{
    Ptr<NrGnbRrc> gnbRrc = gnbDev->GetRrc();
    Ptr<BwpManagerGnb> bwpMgr = gnbDev->GetBwpManager();
    for (uint32_t u = 0; u < ueDevs.GetN(); ++u)
    {
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(u));
        uint16_t rnti = ueDev->GetRrc()->GetRnti();
        state->rntiByUeIdx[u] = rnti;
        if (rnti == 0 || !gnbRrc->HasUeManager(rnti))
        {
            continue;
        }
        Ptr<NrUeManager> ueMgr = gnbRrc->GetUeManager(rnti);
        for (const auto& [drbId, drbInfo] : ueMgr->GetDrbMap())
        {
            MultiUeDrbSummary summary;
            summary.qfi = drbInfo->m_qosFlowIdentity;
            summary.fiveQi = static_cast<uint8_t>(drbInfo->m_qosFlow.fiveQi);
            summary.lcid = drbInfo->m_logicalChannelIdentity;
            summary.bwpIndex = bwpMgr->PeekBwpIndex(rnti, summary.lcid);
            state->gnbDrbsByUe[u].push_back(summary);

            if (drbInfo->m_pdcp)
            {
                drbInfo->m_pdcp->TraceConnectWithoutContext(
                    "TxPDU",
                    MakeBoundCallback(&OnMultiUeGnbPdcpTxPdu, state, summary.qfi));
                drbInfo->m_pdcp->TraceConnectWithoutContext(
                    "RxPDU",
                    MakeBoundCallback(&OnMultiUeGnbPdcpRxPdu, state, summary.qfi));
            }
        }
    }
}

} // namespace

/**
 * @ingroup nr-test
 *
 * @brief Unit test verifying NrHelper::ActivateDedicatedQosFlow(NetDeviceContainer) invokes
 * EPC ActivateQosFlow for every UE in the container (3GPP TS 23.501 Sec. 5.7), rather than
 * returning on the first iteration and skipping UEs 1..N-1.
 */
class NrHelperActivateDedicatedQosFlowContainerTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrHelperActivateDedicatedQosFlowContainerTestCase();

  private:
    void DoRun() override;
};

NrHelperActivateDedicatedQosFlowContainerTestCase::
    NrHelperActivateDedicatedQosFlowContainerTestCase()
    : TestCase("NrHelper::ActivateDedicatedQosFlow(NetDeviceContainer) activates all UEs")
{
}

void
NrHelperActivateDedicatedQosFlowContainerTestCase::DoRun()
{
    struct CleanupGuard
    {
        Ptr<NrHelper> nrHelper;
        Ptr<RecordingNrEpcHelper> epcHelper;
        std::vector<Ptr<NrUeNetDevice>> ueDevices;

        ~CleanupGuard()
        {
            for (auto& dev : ueDevices)
            {
                if (dev)
                {
                    dev->Dispose();
                    dev = nullptr;
                }
            }
            if (nrHelper)
            {
                nrHelper->Dispose();
                nrHelper = nullptr;
            }
            if (epcHelper)
            {
                epcHelper->Dispose();
                epcHelper = nullptr;
            }
            Simulator::Destroy();
        }
    } guard;

    guard.nrHelper = CreateObject<NrHelper>();
    guard.epcHelper = CreateObject<RecordingNrEpcHelper>();
    guard.nrHelper->SetEpcHelper(guard.epcHelper);

    NrGbrQosInformation voiceGbr;
    voiceGbr.gbrDl = 64000;
    voiceGbr.gbrUl = 64000;
    voiceGbr.mbrDl = 128000;
    voiceGbr.mbrUl = 128000;
    NrQosFlow voiceFlow(NrQosFlow::GBR_CONV_VOICE, voiceGbr);

    Ptr<NrQosRule> voiceRule = Create<NrQosRule>();
    NrQosRule::PacketFilter voiceFilter;
    voiceFilter.localPortStart = 5000;
    voiceFilter.localPortEnd = 5000;
    voiceRule->Add(voiceFilter);
    voiceRule->SetPrecedence(10);

    // 1. Empty NetDeviceContainer must return 0 without calling EPC.
    uint8_t emptyQfi =
        guard.nrHelper->ActivateDedicatedQosFlow(NetDeviceContainer(), voiceFlow, voiceRule);
    NS_TEST_ASSERT_MSG_EQ(+emptyQfi, 0, "Empty NetDeviceContainer must return QFI 0");
    NS_TEST_ASSERT_MSG_EQ(guard.epcHelper->GetRecords().size(),
                          0,
                          "Empty NetDeviceContainer must not invoke ActivateQosFlow");

    // 2. Single-UE NetDeviceContainer must activate UE 0 and return its QFI.
    Ptr<NrUeNetDevice> singleUe = CreateObject<NrUeNetDevice>();
    singleUe->SetImsi(100);
    guard.ueDevices.push_back(singleUe);

    uint8_t singleQfi =
        guard.nrHelper->ActivateDedicatedQosFlow(NetDeviceContainer(singleUe),
                                                 voiceFlow,
                                                 voiceRule);
    NS_TEST_ASSERT_MSG_EQ(+singleQfi, 3, "Single-UE container must return allocated QFI 3");
    NS_TEST_ASSERT_MSG_EQ(guard.epcHelper->GetRecords().size(),
                          1,
                          "Single-UE container must invoke ActivateQosFlow exactly once");
    if (guard.epcHelper->GetRecords().size() == 1)
    {
        NS_TEST_ASSERT_MSG_EQ(guard.epcHelper->GetRecords()[0].ueDevice,
                              Ptr<NetDevice>(singleUe),
                              "Single-UE container must pass UE 0 device to EPC");
        NS_TEST_ASSERT_MSG_EQ(guard.epcHelper->GetRecords()[0].imsi,
                              100,
                              "Single-UE container must pass UE 0 IMSI to EPC");
    }

    // 3. Multi-UE NetDeviceContainer (4 UEs) must activate every UE 0..3, not only UE 0.
    guard.epcHelper->ClearRecords();
    constexpr uint32_t numUes = 4;
    NetDeviceContainer multiUeDevs;
    for (uint32_t u = 0; u < numUes; ++u)
    {
        Ptr<NrUeNetDevice> dev = CreateObject<NrUeNetDevice>();
        dev->SetImsi(201 + u);
        guard.ueDevices.push_back(dev);
        multiUeDevs.Add(dev);
    }

    uint8_t multiQfi =
        guard.nrHelper->ActivateDedicatedQosFlow(multiUeDevs, voiceFlow, voiceRule);
    const auto& firstPass = guard.epcHelper->GetRecords();
    NS_TEST_ASSERT_MSG_EQ(firstPass.size(),
                          numUes,
                          "ActivateDedicatedQosFlow(NetDeviceContainer) must activate all UEs "
                          "in the container, not return after UE 0");
    NS_TEST_ASSERT_MSG_EQ(+multiQfi, 3, "Returned QFI must match allocated dedicated QFI 3");

    for (uint32_t u = 0; u < std::min<size_t>(firstPass.size(), numUes); ++u)
    {
        NS_TEST_EXPECT_MSG_EQ(firstPass[u].ueDevice,
                              multiUeDevs.Get(u),
                              "Activation " << u << " must target UE " << u);
        NS_TEST_EXPECT_MSG_EQ(firstPass[u].imsi,
                              201 + u,
                              "Activation " << u << " must pass IMSI of UE " << u);
        NS_TEST_EXPECT_MSG_EQ(+firstPass[u].flow.fiveQi,
                              +NrQosFlow::GBR_CONV_VOICE,
                              "Activation " << u << " must preserve 5QI");
        NS_TEST_EXPECT_MSG_EQ(firstPass[u].flow.gbrQosInfo.gbrDl,
                              voiceGbr.gbrDl,
                              "Activation " << u << " must preserve GBR DL");
        NS_TEST_EXPECT_MSG_EQ(firstPass[u].flow.gbrQosInfo.mbrDl,
                              voiceGbr.mbrDl,
                              "Activation " << u << " must preserve MBR DL");
        NS_TEST_EXPECT_MSG_EQ((firstPass[u].filters == voiceRule->GetPacketFilters()),
                              true,
                              "Activation " << u << " must preserve QoS rule packet filters");
        NS_TEST_EXPECT_MSG_EQ(+firstPass[u].precedence,
                              +voiceRule->GetPrecedence(),
                              "Activation " << u << " must preserve QoS rule precedence");
        NS_TEST_EXPECT_MSG_EQ(+firstPass[u].assignedQfi,
                              3,
                              "UE " << u << " must receive dedicated QFI 3");
    }

    // 4. A second dedicated QoS flow on the same container must activate QFI 4 on all 4 UEs.
    guard.epcHelper->ClearRecords();
    NrQosFlow lowLatFlow(NrQosFlow::NGBR_LOW_LAT_EMBB);
    Ptr<NrQosRule> lowLatRule = Create<NrQosRule>();
    NrQosRule::PacketFilter lowLatFilter;
    lowLatFilter.remotePortStart = 6000;
    lowLatFilter.remotePortEnd = 6000;
    lowLatRule->Add(lowLatFilter);
    lowLatRule->SetPrecedence(20);

    uint8_t secondQfi =
        guard.nrHelper->ActivateDedicatedQosFlow(multiUeDevs, lowLatFlow, lowLatRule);
    const auto& secondPass = guard.epcHelper->GetRecords();
    NS_TEST_ASSERT_MSG_EQ(secondPass.size(),
                          numUes,
                          "Second ActivateDedicatedQosFlow(NetDeviceContainer) must activate all "
                          "UEs");
    NS_TEST_ASSERT_MSG_EQ(+secondQfi, 4, "Second dedicated QoS flow must return QFI 4");
    for (uint32_t u = 0; u < std::min<size_t>(secondPass.size(), numUes); ++u)
    {
        NS_TEST_EXPECT_MSG_EQ(secondPass[u].ueDevice,
                              multiUeDevs.Get(u),
                              "Second-flow activation " << u << " must target UE " << u);
        NS_TEST_EXPECT_MSG_EQ(secondPass[u].imsi,
                              201 + u,
                              "Second-flow activation " << u << " must pass IMSI of UE " << u);
        NS_TEST_EXPECT_MSG_EQ(+secondPass[u].flow.fiveQi,
                              +NrQosFlow::NGBR_LOW_LAT_EMBB,
                              "Second-flow activation " << u << " must preserve 5QI");
        NS_TEST_EXPECT_MSG_EQ((secondPass[u].filters == lowLatRule->GetPacketFilters()),
                              true,
                              "Second-flow activation " << u << " must preserve packet filters");
        NS_TEST_EXPECT_MSG_EQ(+secondPass[u].assignedQfi,
                              4,
                              "UE " << u << " must receive dedicated QFI 4");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief End-to-end multi-UE, two-BWP test verifying that
 * NrHelper::ActivateDedicatedQosFlow(NetDeviceContainer) establishes the dedicated DRB and routes
 * matching DL and UL traffic onto the dedicated bearer and BWP 1 (rather than falling back to the
 * default bearer on BWP 0) for all UEs 0..N-1 (3GPP TS 23.501 Sec. 5.7).
 */
class NrHelperActivateDedicatedQosFlowMultiUeBwpTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrHelperActivateDedicatedQosFlowMultiUeBwpTestCase();

  private:
    void DoRun() override;
};

NrHelperActivateDedicatedQosFlowMultiUeBwpTestCase::
    NrHelperActivateDedicatedQosFlowMultiUeBwpTestCase()
    : TestCase("NrHelper::ActivateDedicatedQosFlow(NetDeviceContainer) multi-UE bearer and BWP "
               "routing")
{
}

void
NrHelperActivateDedicatedQosFlowMultiUeBwpTestCase::DoRun()
{
    constexpr uint32_t numUes = 3;
    constexpr uint16_t dlDedicatedPort = 1234;
    constexpr uint16_t ulDedicatedPort = 2345;
    const Time inspectTime = Seconds(0.12);
    const Time trafficStart = Seconds(0.15);
    const Time trafficStop = Seconds(0.28);
    const Time simStop = Seconds(0.35);

    // Declared before CleanupGuard so it outlives Simulator::Destroy() on any early return.
    MultiUeDedicatedFlowTraceState traceState;
    traceState.trafficWindowStart = trafficStart;

    struct CleanupGuard
    {
        uint32_t originalSeed{RngSeedManager::GetSeed()};
        uint64_t originalRun{RngSeedManager::GetRun()};
        Ptr<NrHelper> nrHelper;
        Ptr<NrPointToPointEpcHelper> epcHelper;

        ~CleanupGuard()
        {
            if (nrHelper)
            {
                nrHelper->Dispose();
                nrHelper = nullptr;
            }
            if (epcHelper)
            {
                epcHelper->Dispose();
                epcHelper = nullptr;
            }
            Simulator::Destroy();
            RngSeedManager::SetSeed(originalSeed);
            RngSeedManager::SetRun(originalRun);
        }
    } guard;

    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);

    NodeContainer gnbNodes;
    gnbNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);

    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    Ptr<ListPositionAllocator> gnbPos = CreateObject<ListPositionAllocator>();
    gnbPos->Add(Vector(0.0, 0.0, 10.0));
    mobility.SetPositionAllocator(gnbPos);
    mobility.Install(gnbNodes);

    Ptr<ListPositionAllocator> uePos = CreateObject<ListPositionAllocator>();
    uePos->Add(Vector(10.0, 0.0, 1.5));
    uePos->Add(Vector(0.0, 10.0, 1.5));
    uePos->Add(Vector(-10.0, 0.0, 1.5));
    mobility.SetPositionAllocator(uePos);
    mobility.Install(ueNodes);

    guard.epcHelper = CreateObject<NrPointToPointEpcHelper>();
    Ptr<IdealBeamformingHelper> beamformingHelper = CreateObject<IdealBeamformingHelper>();
    beamformingHelper->SetAttribute("BeamformingMethod",
                                    TypeIdValue(DirectPathBeamforming::GetTypeId()));

    guard.nrHelper = CreateObject<NrHelper>();
    guard.nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
    guard.nrHelper->SetBeamformingHelper(beamformingHelper);
    guard.nrHelper->SetEpcHelper(guard.epcHelper);

    guard.nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(1));
    guard.nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
    guard.nrHelper->SetUeAntennaAttribute("AntennaElement",
                                          PointerValue(CreateObject<IsotropicAntennaModel>()));
    guard.nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(2));
    guard.nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(2));
    guard.nrHelper->SetGnbAntennaAttribute("AntennaElement",
                                           PointerValue(CreateObject<IsotropicAntennaModel>()));

    // Map default bearer (NGBR_VIDEO_TCP_DEFAULT) to BWP 0 and dedicated voice bearer to BWP 1.
    guard.nrHelper->SetGnbBwpManagerAlgorithmAttribute("NGBR_VIDEO_TCP_DEFAULT", UintegerValue(0));
    guard.nrHelper->SetGnbBwpManagerAlgorithmAttribute("GBR_CONV_VOICE", UintegerValue(1));
    guard.nrHelper->SetUeBwpManagerAlgorithmAttribute("NGBR_VIDEO_TCP_DEFAULT", UintegerValue(0));
    guard.nrHelper->SetUeBwpManagerAlgorithmAttribute("GBR_CONV_VOICE", UintegerValue(1));

    Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigureFactories("UMi", "LOS", "ThreeGpp");
    channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));

    CcBwpCreator ccBwpCreator;
    CcBwpCreator::SimpleOperationBandConf bandConf(28.0e9, 40.0e6, 1);
    bandConf.m_numBwp = 2;
    OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(bandConf);
    channelHelper->AssignChannelsToBands({band});
    BandwidthPartInfoPtrVector allBwps = CcBwpCreator::GetAllBwps({band});

    NetDeviceContainer gnbNetDevs = guard.nrHelper->InstallGnbDevice(gnbNodes, allBwps);
    NetDeviceContainer ueNetDevs = guard.nrHelper->InstallUeDevice(ueNodes, allBwps);

    for (uint8_t bwp = 0; bwp < 2; ++bwp)
    {
        NrHelper::GetGnbPhy(gnbNetDevs.Get(0), bwp)->SetAttribute("Numerology", UintegerValue(0));
        NrHelper::GetGnbPhy(gnbNetDevs.Get(0), bwp)->SetAttribute("TxPower", DoubleValue(30.0));
        for (uint32_t u = 0; u < numUes; ++u)
        {
            NrHelper::GetUePhy(ueNetDevs.Get(u), bwp)->SetAttribute("TxPower", DoubleValue(23.0));
        }
    }

    auto [remoteHost, remoteHostAddr] =
        guard.epcHelper->SetupRemoteHost("100Gb/s", 1500, MilliSeconds(1));

    InternetStackHelper internet;
    internet.SetIpv6StackInstall(false);
    internet.Install(ueNodes);
    Ipv4InterfaceContainer ueIpIfaces = guard.epcHelper->AssignUeIpv4Address(ueNetDevs);

    // Hook UE RRC DrbCreated traces before attachment and activation.
    for (uint32_t u = 0; u < numUes; ++u)
    {
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueNetDevs.Get(u));
        ueDev->GetRrc()->TraceConnectWithoutContext(
            "DrbCreated",
            MakeBoundCallback(&OnMultiUeDrbCreated, &traceState));
    }

    Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(gnbNetDevs.Get(0));
    for (uint8_t bwp = 0; bwp < 2; ++bwp)
    {
        gnbDev->GetMac(bwp)->TraceConnectWithoutContext(
            "DlScheduling",
            MakeBoundCallback(&OnMultiUeGnbDlScheduling, &traceState));
        gnbDev->GetMac(bwp)->TraceConnectWithoutContext(
            "UlScheduling",
            MakeBoundCallback(&OnMultiUeGnbUlScheduling, &traceState));
    }

    guard.nrHelper->AttachToClosestGnb(ueNetDevs, gnbNetDevs);

    // Activate one dedicated QoS flow across the entire UE NetDeviceContainer.
    Ptr<NrQosRule> dedicatedRule = Create<NrQosRule>();
    NrQosRule::PacketFilter dlFilter;
    dlFilter.direction = NrQosRule::DOWNLINK;
    dlFilter.localPortStart = dlDedicatedPort;
    dlFilter.localPortEnd = dlDedicatedPort;
    dedicatedRule->Add(dlFilter);

    NrQosRule::PacketFilter ulFilter;
    ulFilter.direction = NrQosRule::UPLINK;
    ulFilter.remotePortStart = ulDedicatedPort;
    ulFilter.remotePortEnd = ulDedicatedPort;
    dedicatedRule->Add(ulFilter);

    NrQosFlow dedicatedFlow(NrQosFlow::GBR_CONV_VOICE);
    uint8_t dedicatedQfi =
        guard.nrHelper->ActivateDedicatedQosFlow(ueNetDevs, dedicatedFlow, dedicatedRule);
    NS_TEST_ASSERT_MSG_EQ(+dedicatedQfi,
                          3,
                          "ActivateDedicatedQosFlow(NetDeviceContainer) must return QFI 3");

    // Configure matching DL and UL UDP flows for every UE.
    ApplicationContainer dlServerApps;
    ApplicationContainer dlClientApps;
    ApplicationContainer ulServerApps;
    ApplicationContainer ulClientApps;

    UdpServerHelper ulServerHelper(ulDedicatedPort);
    ulServerApps.Add(ulServerHelper.Install(remoteHost));

    for (uint32_t u = 0; u < numUes; ++u)
    {
        UdpServerHelper dlServerHelper(dlDedicatedPort);
        dlServerApps.Add(dlServerHelper.Install(ueNodes.Get(u)));

        UdpClientHelper dlClient(ueIpIfaces.GetAddress(u), dlDedicatedPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(10));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        dlClient.SetAttribute("PacketSize", UintegerValue(100));
        dlClientApps.Add(dlClient.Install(remoteHost));

        UdpClientHelper ulClient(remoteHostAddr, ulDedicatedPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(10));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        ulClient.SetAttribute("PacketSize", UintegerValue(100));
        ulClientApps.Add(ulClient.Install(ueNodes.Get(u)));
    }

    dlServerApps.Start(Seconds(0.05));
    dlServerApps.Stop(simStop);
    ulServerApps.Start(Seconds(0.05));
    ulServerApps.Stop(simStop);
    dlClientApps.Start(trafficStart);
    dlClientApps.Stop(trafficStop);
    ulClientApps.Start(trafficStart);
    ulClientApps.Stop(trafficStop);

    NodeContainer remoteHostContainer;
    remoteHostContainer.Add(remoteHost);
    guard.nrHelper->AssignStreams({.assignEpc = true,
                                   .remoteHostNodes = remoteHostContainer,
                                   .ueNodes = ueNodes,
                                   .gnbDevs = gnbNetDevs,
                                   .ueDevs = ueNetDevs});

    Simulator::Schedule(inspectTime,
                        &InspectGnbDrbsAndConnectPdcp,
                        &traceState,
                        gnbDev,
                        ueNetDevs);

    Simulator::Stop(simStop);
    Simulator::Run();

    for (uint32_t u = 0; u < numUes; ++u)
    {
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueNetDevs.Get(u));
        uint64_t imsi = ueDev->GetImsi();
        uint16_t rnti = traceState.rntiByUeIdx[u];

        NS_TEST_EXPECT_MSG_NE(rnti, 0, "UE " << u << " must be connected with a non-zero RNTI");

        Ptr<UdpServer> dlServer = DynamicCast<UdpServer>(dlServerApps.Get(u));
        NS_TEST_EXPECT_MSG_GT(dlServer->GetReceived(),
                              0,
                              "UE " << u << " must receive downlink UDP packets");

        NS_TEST_EXPECT_MSG_EQ(traceState.ueRrcDrbLcidsByImsi[imsi].size(),
                              2,
                              "UE " << u
                                    << " RRC must create both default and dedicated DRBs");

        const auto& gnbDrbs = traceState.gnbDrbsByUe[u];
        NS_TEST_EXPECT_MSG_EQ(gnbDrbs.size(),
                              2,
                              "gNB RRC must establish both default and dedicated DRBs for UE "
                                  << u);

        bool hasDefaultDrbOnBwp0 = false;
        bool hasDedicatedDrbOnBwp1 = false;
        for (const auto& drb : gnbDrbs)
        {
            if (drb.qfi == 1 &&
                drb.fiveQi == static_cast<uint8_t>(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT) &&
                drb.bwpIndex == 0)
            {
                hasDefaultDrbOnBwp0 = true;
            }
            if (drb.qfi == dedicatedQfi &&
                drb.fiveQi == static_cast<uint8_t>(NrQosFlow::GBR_CONV_VOICE) &&
                drb.bwpIndex == 1)
            {
                hasDedicatedDrbOnBwp1 = true;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(hasDefaultDrbOnBwp0,
                              true,
                              "UE " << u << " must have default QFI 1 DRB mapped to BWP 0");
        NS_TEST_EXPECT_MSG_EQ(hasDedicatedDrbOnBwp1,
                              true,
                              "UE " << u << " must have dedicated QFI 3 GBR_CONV_VOICE DRB mapped "
                                    << "to BWP 1");

        // Verify matching DL and UL traffic actually uses dedicated QFI 3 rather than falling
        // back to default QFI 1.
        uint32_t dlDedicatedPkts = traceState.dlPdcpTxByRntiQfi[rnti][dedicatedQfi];
        uint32_t dlDefaultPkts = traceState.dlPdcpTxByRntiQfi[rnti][1];
        NS_TEST_EXPECT_MSG_GT(dlDedicatedPkts,
                              0,
                              "UE " << u << " DL dedicated-port traffic must traverse QFI 3 DRB");
        NS_TEST_EXPECT_MSG_EQ(dlDefaultPkts,
                              0,
                              "UE " << u
                                    << " DL dedicated-port traffic must not fall back to default "
                                    << "QFI 1 DRB");

        uint32_t ulDedicatedPkts = traceState.ulPdcpRxByRntiQfi[rnti][dedicatedQfi];
        uint32_t ulDefaultPkts = traceState.ulPdcpRxByRntiQfi[rnti][1];
        NS_TEST_EXPECT_MSG_GT(ulDedicatedPkts,
                              0,
                              "UE " << u << " UL dedicated-port traffic must traverse QFI 3 DRB");
        NS_TEST_EXPECT_MSG_EQ(ulDefaultPkts,
                              0,
                              "UE " << u
                                    << " UL dedicated-port traffic must not fall back to default "
                                    << "QFI 1 DRB");

        // Verify gNB MAC schedules dedicated traffic on BWP 1, not BWP 0.
        uint32_t dlBwp1Grants = traceState.dlSchedByRntiBwp[rnti][1];
        uint32_t dlBwp0Grants = traceState.dlSchedByRntiBwp[rnti][0];
        NS_TEST_EXPECT_MSG_GT(dlBwp1Grants,
                              0,
                              "UE " << u << " DL dedicated traffic must be scheduled on BWP 1");
        NS_TEST_EXPECT_MSG_EQ(dlBwp0Grants,
                              0,
                              "UE " << u
                                    << " DL dedicated traffic must not fall back to BWP 0");

        uint32_t ulBwp1Grants = traceState.ulSchedByRntiBwp[rnti][1];
        uint32_t ulBwp0Grants = traceState.ulSchedByRntiBwp[rnti][0];
        NS_TEST_EXPECT_MSG_GT(ulBwp1Grants,
                              0,
                              "UE " << u << " UL dedicated traffic must be scheduled on BWP 1");
        NS_TEST_EXPECT_MSG_EQ(ulBwp0Grants,
                              0,
                              "UE " << u
                                    << " UL dedicated traffic must not fall back to BWP 0");
    }

    Ptr<UdpServer> ulServer = DynamicCast<UdpServer>(ulServerApps.Get(0));
    NS_TEST_EXPECT_MSG_GT_OR_EQ(ulServer->GetReceived(),
                                numUes,
                                "Remote host must receive uplink UDP packets from all UEs");
}

/**
 * @ingroup nr-test
 *
 * @brief QoS Rule Classifier Test Suite
 */
class NrQosRuleClassifierTestSuite : public TestSuite
{
  public:
    NrQosRuleClassifierTestSuite();
};

/**
 * @ingroup nr-test
 * Static variable for test initialization
 */
static NrQosRuleClassifierTestSuite g_nrQosRuleClassifierTestSuite;

NrQosRuleClassifierTestSuite::NrQosRuleClassifierTestSuite()
    : TestSuite("nr-qos-rule-classifier", Type::UNIT)
{
    NS_LOG_FUNCTION(this);

    /////////////////////////////////////////////////////////////////////////////////
    // Same testcases using IPv4 and IPv6 addresses
    // IPv6 addresses are IPv4 mapped addresses, i.e. 1.2.3.4 -> 0::ffff:1.2.3.4
    // Currently, we use the format '0::ffff:0102:0304' because
    // the format '0::ffff:1.2.3.4' is not supported by the Ipv6Address class
    /////////////////////////////////////////////////////////////////////////////////

    for (bool useIpv6 : {false, true})
    {
        //////////////////////////
        // check some rule matches
        //////////////////////////

        Ptr<NrQosRuleClassifier> c1 = Create<NrQosRuleClassifier>();

        Ptr<NrQosRule> rule1_1 = Create<NrQosRule>();

        NrQosRule::PacketFilter pf1_1_1;
        if (useIpv6)
        {
            pf1_1_1.remoteIpv6Address.Set("0::ffff:0100:0000");
            pf1_1_1.remoteIpv6Prefix = Ipv6Prefix(96 + 8);
            pf1_1_1.localIpv6Address.Set("0::ffff:0200:0000");
            pf1_1_1.localIpv6Prefix = Ipv6Prefix(96 + 8);
        }
        else
        {
            pf1_1_1.remoteAddress.Set("1.0.0.0");
            pf1_1_1.remoteMask.Set(0xff000000);
            pf1_1_1.localAddress.Set("2.0.0.0");
            pf1_1_1.localMask.Set(0xff000000);
        }
        rule1_1->Add(pf1_1_1);

        NrQosRule::PacketFilter pf1_1_2;
        if (useIpv6)
        {
            pf1_1_2.remoteIpv6Address.Set("0::ffff:0303:0300");
            pf1_1_2.remoteIpv6Prefix = Ipv6Prefix(96 + 24);
            pf1_1_2.localIpv6Address.Set("0::ffff:0404:0400");
            pf1_1_2.localIpv6Prefix = Ipv6Prefix(96 + 24);
        }
        else
        {
            pf1_1_2.remoteAddress.Set("3.3.3.0");
            pf1_1_2.remoteMask.Set(0xffffff00);
            pf1_1_2.localAddress.Set("4.4.4.0");
            pf1_1_2.localMask.Set(0xffffff00);
        }
        rule1_1->Add(pf1_1_2);

        rule1_1->SetPrecedence(1);
        c1->Add(rule1_1, 1);

        Ptr<NrQosRule> rule1_2 = Create<NrQosRule>();

        NrQosRule::PacketFilter pf1_2_1;
        pf1_2_1.remotePortStart = 1024;
        pf1_2_1.remotePortEnd = 1035;
        rule1_2->Add(pf1_2_1);

        NrQosRule::PacketFilter pf1_2_2;
        pf1_2_2.localPortStart = 3456;
        pf1_2_2.localPortEnd = 3489;
        rule1_2->Add(pf1_2_2);

        NrQosRule::PacketFilter pf1_2_3;
        pf1_2_3.localPortStart = 7895;
        pf1_2_3.localPortEnd = 7895;
        rule1_2->Add(pf1_2_3);

        NrQosRule::PacketFilter pf1_2_4;
        pf1_2_4.remotePortStart = 5897;
        pf1_2_4.remotePortEnd = 5897;
        rule1_2->Add(pf1_2_4);

        rule1_2->SetPrecedence(2);
        c1->Add(rule1_2, 2);

        // --------------------------------classifier----direction-------src_addr---dst_addr--src_port--dst_port--ToS--rule_id

        // test IP addresses
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "2.2.3.4",
                                                    "1.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "2.2.3.4",
                                                    "1.0.0.0",
                                                    2,
                                                    123,
                                                    5,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "6.2.3.4",
                                                    "1.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "3.3.3.4",
                                                    "4.4.4.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "3.3.4.4",
                                                    "4.4.4.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "3.3.3.4",
                                                    "4.4.2.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        // test remote port
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1024,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1025,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1035,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1024,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1025,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1035,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        // test local port
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3456,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3457,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3489,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    3456,
                                                    6,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    3461,
                                                    3461,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    9,
                                                    3489,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    9,
                                                    7895,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    7895,
                                                    10,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    9,
                                                    5897,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c1,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    5897,
                                                    10,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        ///////////////////////////
        // check default rule
        ///////////////////////////

        Ptr<NrQosRuleClassifier> c2 = Create<NrQosRuleClassifier>();
        c2->Add(NrQosRule::Default(), 1);

        // --------------------------------classifier---direction--------src_addr---dst_addr--src_port--dst_port--ToS--rule
        // id

        // test IP addresses
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "2.2.3.4",
                                                    "1.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "2.2.3.4",
                                                    "1.0.0.0",
                                                    2,
                                                    123,
                                                    5,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "6.2.3.4",
                                                    "1.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::DOWNLINK,
                                                    "3.3.3.4",
                                                    "4.4.4.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::DOWNLINK,
                                                    "3.3.4.4",
                                                    "4.4.4.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "3.3.3.4",
                                                    "4.4.2.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        // test remote port
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1024,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1025,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1035,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1024,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1025,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1035,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        // test local port
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3456,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3457,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3489,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    3456,
                                                    6,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    3461,
                                                    3461,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c2,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    9,
                                                    3489,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        ///////////////////////////////////////////
        // check default rule plus dedicated ones
        ///////////////////////////////////////////

        Ptr<NrQosRuleClassifier> c3 = Create<NrQosRuleClassifier>();
        c3->Add(NrQosRule::Default(), 1);

        // Create separate rule instances for c3 with same packet filters as rule1_1 and rule1_2
        Ptr<NrQosRule> rule3_1 = Create<NrQosRule>();
        if (useIpv6)
        {
            NrQosRule::PacketFilter pf3_1_1;
            pf3_1_1.remoteIpv6Address.Set("0::ffff:0100:0000");
            pf3_1_1.remoteIpv6Prefix = Ipv6Prefix(96 + 8);
            pf3_1_1.localIpv6Address.Set("0::ffff:0200:0000");
            pf3_1_1.localIpv6Prefix = Ipv6Prefix(96 + 8);
            rule3_1->Add(pf3_1_1);

            NrQosRule::PacketFilter pf3_1_2;
            pf3_1_2.remoteIpv6Address.Set("0::ffff:0303:0300");
            pf3_1_2.remoteIpv6Prefix = Ipv6Prefix(96 + 24);
            pf3_1_2.localIpv6Address.Set("0::ffff:0404:0400");
            pf3_1_2.localIpv6Prefix = Ipv6Prefix(96 + 24);
            rule3_1->Add(pf3_1_2);
        }
        else
        {
            NrQosRule::PacketFilter pf3_1_1;
            pf3_1_1.remoteAddress.Set("1.0.0.0");
            pf3_1_1.remoteMask.Set(0xff000000);
            pf3_1_1.localAddress.Set("2.0.0.0");
            pf3_1_1.localMask.Set(0xff000000);
            rule3_1->Add(pf3_1_1);

            NrQosRule::PacketFilter pf3_1_2;
            pf3_1_2.remoteAddress.Set("3.3.3.0");
            pf3_1_2.remoteMask.Set(0xffffff00);
            pf3_1_2.localAddress.Set("4.4.4.0");
            pf3_1_2.localMask.Set(0xffffff00);
            rule3_1->Add(pf3_1_2);
        }
        rule3_1->SetPrecedence(1);
        c3->Add(rule3_1, 2);

        Ptr<NrQosRule> rule3_2 = Create<NrQosRule>();
        NrQosRule::PacketFilter pf3_2_1;
        pf3_2_1.remotePortStart = 1024;
        pf3_2_1.remotePortEnd = 1035;
        rule3_2->Add(pf3_2_1);

        NrQosRule::PacketFilter pf3_2_2;
        pf3_2_2.localPortStart = 3456;
        pf3_2_2.localPortEnd = 3489;
        rule3_2->Add(pf3_2_2);

        NrQosRule::PacketFilter pf3_2_3;
        pf3_2_3.localPortStart = 7895;
        pf3_2_3.localPortEnd = 7895;
        rule3_2->Add(pf3_2_3);

        NrQosRule::PacketFilter pf3_2_4;
        pf3_2_4.remotePortStart = 5897;
        pf3_2_4.remotePortEnd = 5897;
        rule3_2->Add(pf3_2_4);
        rule3_2->SetPrecedence(2);
        c3->Add(rule3_2, 3);

        // --------------------------------classifier---direction--------src_addr---dst_addr---src_port--dst_port--ToS--rule_id

        // test IP addresses
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "2.2.3.4",
                                                    "1.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "2.2.3.4",
                                                    "1.0.0.0",
                                                    2,
                                                    123,
                                                    5,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "6.2.3.4",
                                                    "1.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::DOWNLINK,
                                                    "3.3.3.4",
                                                    "4.4.4.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::DOWNLINK,
                                                    "3.3.4.4",
                                                    "4.4.4.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "3.3.3.4",
                                                    "4.4.2.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        // test remote port
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1024,
                                                    0,
                                                    3,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1025,
                                                    0,
                                                    3,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1035,
                                                    0,
                                                    3,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1234,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1024,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1025,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    1035,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        // test local port
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3456,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3457,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    4,
                                                    3489,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    3456,
                                                    6,
                                                    0,
                                                    3,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    3461,
                                                    3461,
                                                    0,
                                                    3,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c3,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    9,
                                                    3489,
                                                    0,
                                                    3,
                                                    useIpv6),
                    TestCase::Duration::QUICK);

        ///////////////////////////////////////////
        // check two rules with different ports
        ///////////////////////////////////////////

        Ptr<NrQosRuleClassifier> c4 = Create<NrQosRuleClassifier>();
        Ptr<NrQosRule> rule4_1 = Create<NrQosRule>();
        rule4_1->Add(pf1_2_3);
        rule4_1->SetPrecedence(1);
        c4->Add(rule4_1, 1);
        Ptr<NrQosRule> rule4_2 = Create<NrQosRule>();
        rule4_2->Add(pf1_2_4);
        rule4_2->SetPrecedence(2);
        c4->Add(rule4_2, 2);
        AddTestCase(new NrQosRuleClassifierTestCase(c4,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    9,
                                                    3489,
                                                    0,
                                                    0,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c4,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    9,
                                                    7895,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c4,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    7895,
                                                    10,
                                                    0,
                                                    1,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c4,
                                                    NrQosRule::UPLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    9,
                                                    5897,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrQosRuleClassifierTestCase(c4,
                                                    NrQosRule::DOWNLINK,
                                                    "9.1.1.1",
                                                    "8.1.1.1",
                                                    5897,
                                                    10,
                                                    0,
                                                    2,
                                                    useIpv6),
                    TestCase::Duration::QUICK);
    }

    AddTestCase(new NrQosRuleRemoveTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrHelperActivateDedicatedQosFlowMultiUeBwpTestCase(),
                TestCase::Duration::QUICK);
    AddTestCase(new NrHelperActivateDedicatedQosFlowContainerTestCase(), TestCase::Duration::QUICK);
}
