// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

/**
 * @file nr-sl-epc-ue-nas-test.cc
 * @ingroup test
 *
 * Unit tests of NrSlEpcUeNas sidelink bearer and packet filter management.
 * The tests drive the NAS through its service-layer and AS SAPs, with a mock
 * RRC that assigns logical channel IDs, and check that generic destination
 * packet filters (as maintained by a routing protocol via
 * AddDestinationToPacketFilters and RemoveDestinationFromPacketFilters) are
 * confined to default bearers, and that packets are classified to the correct
 * bearer after bearers are deactivated and reactivated or a destination moves
 * to a different next hop, and by QoS rule precedence (including multicast
 * packets), and that a connected UE sends
 * packets without a sidelink bearer on the uplink.
 */

#include "ns3/iana-ieee802-numbers.h"
#include "ns3/iana-internet-protocol-numbers.h"
#include "ns3/ipv4-address.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv6-address.h"
#include "ns3/ipv6-header.h"
#include "ns3/nr-as-sap.h"
#include "ns3/nr-qos-flow.h"
#include "ns3/nr-qos-rule.h"
#include "ns3/nr-sl-as-sap.h"
#include "ns3/nr-sl-epc-ue-nas.h"
#include "ns3/nr-sl-qos-rule.h"
#include "ns3/packet.h"
#include "ns3/simulator.h"
#include "ns3/test.h"
#include "ns3/udp-header.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace ns3
{
namespace test
{

/**
 * @ingroup test
 *
 * Mock RRC for NrSlEpcUeNas tests.  Bearer activation requests are granted
 * synchronously with an increasing logical channel ID, and transmitted data
 * packets are recorded.
 */
class NrSlEpcUeNasTestRrc : public NrSlAsSapProvider
{
  public:
    /**
     * Constructor
     *
     * @param nas The NAS under test
     */
    NrSlEpcUeNasTestRrc(Ptr<NrSlEpcUeNas> nas)
        : m_nas(nas)
    {
    }

    void ActivateNrSlRadioBearer(bool isTransmit,
                                 bool isReceive,
                                 const SidelinkInfo& slInfo) override
    {
        m_activateCount++;
        SidelinkInfo granted = slInfo;
        granted.m_lcId = m_nextLcId++;
        m_nas->GetNrSlAsSapUser()->NotifyNrSlRadioBearerActivated(granted);
    }

    void DeleteNrSlRadioBearer(bool isTransmit, bool isReceive, const SidelinkInfo& slInfo) override
    {
        m_nas->GetNrSlAsSapUser()->NotifyNrSlRadioBearerRemoved(slInfo);
    }

    void SendSidelinkData(Ptr<Packet> packet, uint32_t dstL2Id, uint8_t lcId) override
    {
        m_sendCount++;
        m_lastDstL2Id = dstL2Id;
        m_lastLcId = lcId;
        m_sent.emplace_back(dstL2Id, lcId);
    }

    Ptr<NrSlEpcUeNas> m_nas;     ///< The NAS under test
    uint32_t m_activateCount{0}; ///< Number of bearer activation requests received
    uint8_t m_nextLcId{5};       ///< Next logical channel ID to grant
    uint32_t m_sendCount{0};     ///< Number of data packets received
    uint32_t m_lastDstL2Id{0};   ///< Destination L2 ID of the last data packet
    uint8_t m_lastLcId{0};       ///< Logical channel ID of the last data packet
    std::vector<std::pair<uint32_t, uint8_t>>
        m_sent; ///< Destination L2 ID and logical channel ID of each data packet
};

/**
 * @ingroup test
 *
 * Mock Uu access stratum for NrSlEpcUeNas tests.  Uplink data packets are
 * recorded; the other requests are ignored.
 */
class NrSlEpcUeNasTestUuAs : public NrAsSapProvider
{
  public:
    void SetCsgWhiteList(uint32_t csgId) override
    {
    }

    void StartCellSelection(uint32_t arfcn) override
    {
    }

    void StartCellSelection() override
    {
    }

    void ForceCampedOnGnb(uint16_t cellId, uint32_t arfcn) override
    {
    }

    void Connect() override
    {
    }

    void SendData(Ptr<Packet> packet, uint8_t qfi) override
    {
        m_sendCount++;
        m_lastQfi = qfi;
    }

    void Disconnect() override
    {
    }

    uint32_t m_sendCount{0}; ///< Number of uplink data packets received
    uint8_t m_lastQfi{0};    ///< QFI of the last uplink data packet
};

/**
 * Build an IPv4 UDP packet for classification by NrSlEpcUeNas::Send
 *
 * @param dest The IPv4 destination address
 * @param port The UDP destination port
 * @return The packet
 */
static Ptr<Packet>
BuildPacket(Ipv4Address dest, uint16_t port)
{
    Ptr<Packet> packet = Create<Packet>(100);
    UdpHeader udpHeader;
    udpHeader.SetDestinationPort(port);
    packet->AddHeader(udpHeader);
    Ipv4Header ipv4Header;
    ipv4Header.SetSource(Ipv4Address("10.0.0.100"));
    ipv4Header.SetDestination(dest);
    ipv4Header.SetProtocol(iana::internetprotocolnumbers::UDP);
    ipv4Header.SetPayloadSize(packet->GetSize());
    ipv4Header.SetTtl(64);
    packet->AddHeader(ipv4Header);
    return packet;
}

/**
 * Build an IPv6 UDP packet for classification by NrSlEpcUeNas::Send
 *
 * @param dest The IPv6 destination address
 * @param port The UDP destination port
 * @return The packet
 */
static Ptr<Packet>
BuildPacket(Ipv6Address dest, uint16_t port)
{
    Ptr<Packet> packet = Create<Packet>(100);
    UdpHeader udpHeader;
    udpHeader.SetDestinationPort(port);
    packet->AddHeader(udpHeader);
    Ipv6Header ipv6Header;
    ipv6Header.SetSource(Ipv6Address("7777:f00d::1"));
    ipv6Header.SetDestination(dest);
    ipv6Header.SetNextHeader(iana::internetprotocolnumbers::UDP);
    ipv6Header.SetPayloadLength(packet->GetSize());
    ipv6Header.SetHopLimit(64);
    packet->AddHeader(ipv6Header);
    return packet;
}

/**
 * Build a default bearer QoS rule with a multicast packet filter, as created by
 * NrSlL3ManetService::ActivateDirectLinkDataRadioBearer
 *
 * @param slInfo The SidelinkInfo for the bearer
 * @return The QoS rule
 */
static Ptr<NrSlQosRule>
BuildDefaultBearerRule(const SidelinkInfo& slInfo)
{
    auto rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, slInfo);
    rule->m_isDefaultBearer = true;
    NrQosRule::PacketFilter f;
    f.remoteAddress = Ipv4Address("224.0.0.0");
    f.remoteMask = Ipv4Mask("/4");
    rule->Add(f);
    return rule;
}

/**
 * @ingroup test
 *
 * Test that generic destination packet filters are added to and removed from
 * default bearers only, that custom bearers keep their own packet filters
 * across deactivation, and that deactivated bearers are reused upon
 * reactivation.
 */
class NrSlEpcUeNasPacketFilterTestCase : public TestCase
{
  public:
    NrSlEpcUeNasPacketFilterTestCase()
        : TestCase("Generic destination filters are confined to the default bearer")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlEpcUeNasPacketFilterTestCase::DoRun()
{
    auto nas = CreateObject<NrSlEpcUeNas>();
    NrSlEpcUeNasTestRrc rrc(nas);
    nas->SetNrSlAsSapProvider(&rrc);
    auto svc = nas->GetNrSlUeSvcNasSapProvider();

    SidelinkInfo slInfo;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_srcL2Id = 1;
    slInfo.m_dstL2Id = 2;

    // Default bearer toward the next hop, and custom bearers for two
    // destinations routed through it
    auto defaultRule = BuildDefaultBearerRule(slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(defaultRule);
    auto ruleA = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.1"),
                                     8000,
                                     slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(ruleA);
    auto ruleB = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.2"),
                                     8000,
                                     slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(ruleB);
    NS_TEST_ASSERT_MSG_EQ(rrc.m_activateCount, 3, "Three bearers should have been activated");

    bool changed = nas->AddDestinationToPacketFilters(99, Ipv4Address("10.0.0.1"));
    NS_TEST_ASSERT_MSG_EQ(changed,
                          false,
                          "No filter should be added when there is no default bearer toward the "
                          "L2 ID");
    changed = nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.1"));
    NS_TEST_ASSERT_MSG_EQ(changed, true, "Filter for 10.0.0.1 should be added");
    changed = nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.2"));
    NS_TEST_ASSERT_MSG_EQ(changed, true, "Filter for 10.0.0.2 should be added");
    NS_TEST_ASSERT_MSG_EQ(defaultRule->GetPacketFilters().size(),
                          3,
                          "Default bearer should hold the multicast and two generic filters");
    NS_TEST_ASSERT_MSG_EQ(ruleA->GetPacketFilters().size(),
                          1,
                          "Custom bearer A should not receive generic filters");
    NS_TEST_ASSERT_MSG_EQ(ruleB->GetPacketFilters().size(),
                          1,
                          "Custom bearer B should not receive generic filters");

    // Remove the route to A; its custom bearer is deactivated before the
    // filter removal, mirroring NrSlL3ManetService::OlsrRemoveRoute
    auto copyA = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.1"),
                                     8000,
                                     slInfo);
    svc->DeactivateSvcNrSlDataRadioBearer(copyA);
    changed = nas->RemoveDestinationFromPacketFilters(2, Ipv4Address("10.0.0.1"));
    NS_TEST_ASSERT_MSG_EQ(changed, true, "Filter for 10.0.0.1 should be removed");
    NS_TEST_ASSERT_MSG_EQ(defaultRule->GetPacketFilters().size(),
                          2,
                          "Generic filter for 10.0.0.1 should be removed from the default bearer");
    NS_TEST_ASSERT_MSG_EQ(ruleA->GetPacketFilters().size(),
                          1,
                          "Inactive custom bearer A should keep its own filter");

    // The route to A returns; the deactivated bearer should be reused
    svc->ActivateSvcNrSlDataRadioBearer(copyA);
    NS_TEST_ASSERT_MSG_EQ(rrc.m_activateCount, 3, "Reactivation should reuse the inactive bearer");
    changed = nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.1"));
    NS_TEST_ASSERT_MSG_EQ(changed, true, "Filter for 10.0.0.1 should be added again");
    NS_TEST_ASSERT_MSG_EQ(defaultRule->GetPacketFilters().size(),
                          3,
                          "Default bearer should hold the multicast and two generic filters");
    NS_TEST_ASSERT_MSG_EQ(ruleA->GetPacketFilters().size(),
                          1,
                          "Reactivated custom bearer A should keep only its own filter");

    // Custom bearer whose only filter takes the same form as a generic
    // destination filter (address only, all ports)
    auto ruleC =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, Ipv4Address("10.0.0.3"), slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(ruleC);
    NS_TEST_ASSERT_MSG_EQ(rrc.m_activateCount, 4, "Custom bearer C should have been activated");
    nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.3"));
    NS_TEST_ASSERT_MSG_EQ(defaultRule->GetPacketFilters().size(),
                          4,
                          "Default bearer should hold a generic filter for 10.0.0.3");

    auto copyC =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, Ipv4Address("10.0.0.3"), slInfo);
    svc->DeactivateSvcNrSlDataRadioBearer(copyC);

    // A repeated deactivation request matches no active custom bearer; it
    // must not park the default bearer even though the default bearer holds
    // an identical generic filter for 10.0.0.3
    svc->DeactivateSvcNrSlDataRadioBearer(copyC);
    changed = nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.4"));
    NS_TEST_ASSERT_MSG_EQ(changed, true, "Default bearer should still be active");
    NS_TEST_ASSERT_MSG_EQ(defaultRule->GetPacketFilters().size(),
                          5,
                          "Default bearer should hold a generic filter for 10.0.0.4");
    nas->RemoveDestinationFromPacketFilters(2, Ipv4Address("10.0.0.4"));

    changed = nas->RemoveDestinationFromPacketFilters(2, Ipv4Address("10.0.0.3"));
    NS_TEST_ASSERT_MSG_EQ(changed, true, "Filter for 10.0.0.3 should be removed");
    NS_TEST_ASSERT_MSG_EQ(ruleC->GetPacketFilters().size(),
                          1,
                          "Inactive custom bearer C should keep its address-only filter");

    svc->ActivateSvcNrSlDataRadioBearer(copyC);
    NS_TEST_ASSERT_MSG_EQ(rrc.m_activateCount, 4, "Reactivation should reuse the inactive bearer");

    nas->Dispose();
    Simulator::Destroy();
}

/**
 * @ingroup test
 *
 * Test that packets are classified to the bearer with the correct logical
 * channel after a custom bearer is deactivated and reactivated, and to the
 * bearer toward the correct next hop after a destination moves to a
 * different next hop.
 */
class NrSlEpcUeNasBearerSelectionTestCase : public TestCase
{
  public:
    NrSlEpcUeNasBearerSelectionTestCase()
        : TestCase("Packets are classified to the correct bearer after bearer churn")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlEpcUeNasBearerSelectionTestCase::DoRun()
{
    auto nas = CreateObject<NrSlEpcUeNas>();
    NrSlEpcUeNasTestRrc rrc(nas);
    nas->SetNrSlAsSapProvider(&rrc);
    auto svc = nas->GetNrSlUeSvcNasSapProvider();

    SidelinkInfo slInfo;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_srcL2Id = 1;
    slInfo.m_dstL2Id = 2;

    // Default bearer (LC ID 5) and custom bearers for destinations A
    // (LC ID 6) and B (LC ID 7), all toward next hop L2 ID 2
    auto defaultRule = BuildDefaultBearerRule(slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(defaultRule);
    auto ruleA = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.1"),
                                     8000,
                                     slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(ruleA);
    auto ruleB = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.2"),
                                     8000,
                                     slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(ruleB);
    nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.1"));
    nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.2"));

    bool sent = nas->Send(BuildPacket(Ipv4Address("10.0.0.2"), 8000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(sent, true, "Packet to B on port 8000 should be sent");
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId, 7, "Packet to B on port 8000 should use B's LC");
    nas->Send(BuildPacket(Ipv4Address("10.0.0.2"), 9000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId,
                          5,
                          "Packet to B on another port should use the default bearer's LC");
    nas->Send(BuildPacket(Ipv4Address("10.0.0.1"), 8000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId, 6, "Packet to A on port 8000 should use A's LC");

    // Remove and re-add the route to A; its bearer is deactivated,
    // reactivated, and moved back to the front of the active bearer list
    auto copyA = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.1"),
                                     8000,
                                     slInfo);
    svc->DeactivateSvcNrSlDataRadioBearer(copyA);
    nas->RemoveDestinationFromPacketFilters(2, Ipv4Address("10.0.0.1"));
    svc->ActivateSvcNrSlDataRadioBearer(copyA);
    nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.1"));

    // Regression check: before generic filters were confined to the default
    // bearer, A's bearer retained a generic filter for B and, being at the
    // front of the list, would carry B's traffic on A's LC
    nas->Send(BuildPacket(Ipv4Address("10.0.0.2"), 8000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId,
                          7,
                          "Packet to B on port 8000 should use B's LC after A's reactivation");
    nas->Send(BuildPacket(Ipv4Address("10.0.0.2"), 9000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId,
                          5,
                          "Packet to B on another port should use the default bearer's LC after "
                          "A's reactivation");
    nas->Send(BuildPacket(Ipv4Address("10.0.0.1"), 8000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId, 6, "Packet to A on port 8000 should use A's LC");

    // Destination D is first routed through next hop L2 ID 2, then moves to
    // next hop L2 ID 3 (default bearer with LC ID 8)
    SidelinkInfo slInfo2 = slInfo;
    slInfo2.m_dstL2Id = 3;
    auto defaultRule2 = BuildDefaultBearerRule(slInfo2);
    svc->ActivateSvcNrSlDataRadioBearer(defaultRule2);
    nas->AddDestinationToPacketFilters(2, Ipv4Address("10.0.0.9"));
    nas->Send(BuildPacket(Ipv4Address("10.0.0.9"), 5000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(rrc.m_lastDstL2Id, 2, "Packet to D should go to next hop L2 ID 2");
    nas->RemoveDestinationFromPacketFilters(2, Ipv4Address("10.0.0.9"));
    nas->AddDestinationToPacketFilters(3, Ipv4Address("10.0.0.9"));
    nas->Send(BuildPacket(Ipv4Address("10.0.0.9"), 5000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(rrc.m_lastDstL2Id,
                          3,
                          "Packet to D should go to next hop L2 ID 3 after the route change");
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId,
                          8,
                          "Packet to D should use the LC of the default bearer toward L2 ID 3");

    // A destination with no packet filter should not be sent
    uint32_t sendCount = rrc.m_sendCount;
    sent = nas->Send(BuildPacket(Ipv4Address("10.0.0.99"), 5000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(sent, false, "Packet to an unknown destination should not be sent");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sendCount,
                          sendCount,
                          "Packet to an unknown destination should not reach the RRC");

    nas->Dispose();
    Simulator::Destroy();
}

/**
 * @ingroup test
 *
 * Test that the bearer with the lowest QoS rule precedence value is selected
 * regardless of the order of bearer activation, and that a multicast packet
 * is sent once to each matching destination L2 ID.
 */
class NrSlEpcUeNasPrecedenceTestCase : public TestCase
{
  public:
    NrSlEpcUeNasPrecedenceTestCase()
        : TestCase("Bearers are selected by QoS rule precedence, once per destination")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlEpcUeNasPrecedenceTestCase::DoRun()
{
    auto nas = CreateObject<NrSlEpcUeNas>();
    NrSlEpcUeNasTestRrc rrc(nas);
    nas->SetNrSlAsSapProvider(&rrc);
    auto svc = nas->GetNrSlUeSvcNasSapProvider();

    SidelinkInfo ucInfo;
    ucInfo.m_castType = SidelinkInfo::CastType::Unicast;
    ucInfo.m_srcL2Id = 1;
    ucInfo.m_dstL2Id = 2;

    // Port bearer (LC ID 5) activated before the address bearer (LC ID 6)
    auto portRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                        Ipv4Address("10.0.0.1"),
                                        9004,
                                        ucInfo);
    portRule->SetPrecedence(64);
    svc->ActivateSvcNrSlDataRadioBearer(portRule);
    auto addressRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, Ipv4Address("10.0.0.1"), ucInfo);
    svc->ActivateSvcNrSlDataRadioBearer(addressRule);

    nas->Send(BuildPacket(Ipv4Address("10.0.0.1"), 9004), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId,
                          5,
                          "Packet on port 9004 should use the lower-precedence port bearer's LC");
    nas->Send(BuildPacket(Ipv4Address("10.0.0.1"), 5060), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId,
                          6,
                          "Packet on another port should use the address bearer's LC");

    // Groupcast bearers to destination L2 ID 255: port bearer (LC ID 7)
    // and address bearer (LC ID 8); default bearer with a multicast packet
    // filter toward destination L2 ID 3 (LC ID 9)
    SidelinkInfo gcInfo;
    gcInfo.m_castType = SidelinkInfo::CastType::Groupcast;
    gcInfo.m_srcL2Id = 1;
    gcInfo.m_dstL2Id = 255;
    auto gcPortRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                          Ipv4Address("225.0.0.0"),
                                          9009,
                                          gcInfo);
    gcPortRule->SetPrecedence(64);
    svc->ActivateSvcNrSlDataRadioBearer(gcPortRule);
    auto gcAddressRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, Ipv4Address("225.0.0.0"), gcInfo);
    svc->ActivateSvcNrSlDataRadioBearer(gcAddressRule);
    SidelinkInfo ucInfo3 = ucInfo;
    ucInfo3.m_dstL2Id = 3;
    svc->ActivateSvcNrSlDataRadioBearer(BuildDefaultBearerRule(ucInfo3));

    rrc.m_sent.clear();
    nas->Send(BuildPacket(Ipv4Address("225.0.0.0"), 9009), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sent.size(),
                          2,
                          "Multicast packet should be sent once per destination");
    NS_TEST_ASSERT_MSG_EQ((std::count(rrc.m_sent.begin(),
                                      rrc.m_sent.end(),
                                      std::make_pair(uint32_t{255}, uint8_t{7}))),
                          1,
                          "Multicast packet on port 9009 should use the port bearer toward 255");
    NS_TEST_ASSERT_MSG_EQ(
        (std::count(rrc.m_sent.begin(), rrc.m_sent.end(), std::make_pair(uint32_t{3}, uint8_t{9}))),
        1,
        "Multicast packet should also use the default bearer toward 3");
    rrc.m_sent.clear();
    nas->Send(BuildPacket(Ipv4Address("225.0.0.0"), 11008), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sent.size(),
                          2,
                          "Multicast packet should be sent once per destination");
    NS_TEST_ASSERT_MSG_EQ(
        (std::count(rrc.m_sent.begin(),
                    rrc.m_sent.end(),
                    std::make_pair(uint32_t{255}, uint8_t{8}))),
        1,
        "Multicast packet on another port should use the address bearer toward 255");

    nas->Dispose();
    Simulator::Destroy();
}

/**
 * @ingroup test
 *
 * Test that a connected UE (such as a UE-to-Network relay UE) sends a packet
 * without a matching sidelink bearer on the uplink, and a packet with one on
 * the sidelink, and that a UE that is not connected sends only on the
 * sidelink.
 */
class NrSlEpcUeNasUplinkTestCase : public TestCase
{
  public:
    NrSlEpcUeNasUplinkTestCase()
        : TestCase("Packets without a sidelink bearer use the uplink when connected")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlEpcUeNasUplinkTestCase::DoRun()
{
    auto nas = CreateObject<NrSlEpcUeNas>();
    NrSlEpcUeNasTestRrc rrc(nas);
    nas->SetNrSlAsSapProvider(&rrc);
    NrSlEpcUeNasTestUuAs uuAs;
    nas->SetAsSapProvider(&uuAs);
    auto svc = nas->GetNrSlUeSvcNasSapProvider();

    SidelinkInfo slInfo;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_srcL2Id = 1;
    slInfo.m_dstL2Id = 2;
    svc->ActivateSvcNrSlDataRadioBearer(
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, Ipv4Address("10.0.0.1"), slInfo));

    auto rule = NrQosRule::Default();
    rule->SetQfi(1);
    nas->ActivateQosFlow(NrQosFlow(), rule);

    bool sent = nas->Send(BuildPacket(Ipv4Address("1.0.0.2"), 11007), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(sent,
                          false,
                          "Packet without a sidelink bearer should not be sent when not connected");
    NS_TEST_ASSERT_MSG_EQ(uuAs.m_sendCount, 0, "No packet should reach the uplink");

    nas->GetAsSapUser()->NotifyConnectionSuccessful();

    sent = nas->Send(BuildPacket(Ipv4Address("10.0.0.1"), 9000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(sent, true, "Packet with a sidelink bearer should be sent");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sendCount, 1, "Packet should be sent on the sidelink");
    NS_TEST_ASSERT_MSG_EQ(uuAs.m_sendCount, 0, "Packet should not be sent on the uplink");

    sent = nas->Send(BuildPacket(Ipv4Address("1.0.0.2"), 11007), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(sent, true, "Packet without a sidelink bearer should be sent");
    NS_TEST_ASSERT_MSG_EQ(uuAs.m_sendCount, 1, "Packet should be sent on the uplink");
    NS_TEST_ASSERT_MSG_EQ(+uuAs.m_lastQfi, 1, "Packet should use the QoS flow's QFI");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sendCount, 1, "Packet should not be sent on the sidelink");

    nas->Dispose();
    Simulator::Destroy();
}

/**
 * @ingroup test
 *
 * Test that NrSlEpcUeNas::DeleteNrSlBearer() with a QoS rule equal to an
 * activated one removes only that bearer, and that deletion through the
 * service SAP with logical channel ID 0 removes all bearers to the destination.
 */
class NrSlEpcUeNasDeleteBearerTestCase : public TestCase
{
  public:
    NrSlEpcUeNasDeleteBearerTestCase()
        : TestCase("Deleting a bearer removes only the matching bearer")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlEpcUeNasDeleteBearerTestCase::DoRun()
{
    auto nas = CreateObject<NrSlEpcUeNas>();
    NrSlEpcUeNasTestRrc rrc(nas);
    nas->SetNrSlAsSapProvider(&rrc);
    NrSlEpcUeNasTestUuAs uuAs;
    nas->SetAsSapProvider(&uuAs);
    auto svc = nas->GetNrSlUeSvcNasSapProvider();

    SidelinkInfo slInfo;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_srcL2Id = 1;
    slInfo.m_dstL2Id = 2;

    // Two bearers to the same destination: port 8000 (LC ID 5) and 8001 (LC ID 6)
    auto ruleA = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.1"),
                                     8000,
                                     slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(ruleA);
    auto ruleB = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.1"),
                                     8001,
                                     slInfo);
    svc->ActivateSvcNrSlDataRadioBearer(ruleB);
    NS_TEST_ASSERT_MSG_EQ(+ruleA->GetSidelinkInfo().m_lcId, 5, "First bearer LC ID");
    NS_TEST_ASSERT_MSG_EQ(+ruleB->GetSidelinkInfo().m_lcId, 6, "Second bearer LC ID");

    // An equal QoS rule, as the helper activates a copy of the user's QoS rule
    auto copyA = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                     Ipv4Address("10.0.0.1"),
                                     8000,
                                     slInfo);
    nas->DeleteNrSlBearer(copyA);
    bool sent = nas->Send(BuildPacket(Ipv4Address("10.0.0.1"), 8000), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(sent, false, "Packet for the deleted bearer should not be sent");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sendCount, 0, "No packet should reach the sidelink");
    sent = nas->Send(BuildPacket(Ipv4Address("10.0.0.1"), 8001), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(sent, true, "Packet for the remaining bearer should be sent");
    NS_TEST_ASSERT_MSG_EQ(+rrc.m_lastLcId, 6, "Packet should use the remaining bearer's LC");

    // A QoS rule with LC ID 0 through the service SAP deletes all bearers to the destination
    auto allRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, Ipv4Address("10.0.0.1"), slInfo);
    svc->DeleteSvcNrSlDataRadioBearer(allRule);
    sent = nas->Send(BuildPacket(Ipv4Address("10.0.0.1"), 8001), iana::ieee802numbers::IPV4);
    NS_TEST_ASSERT_MSG_EQ(sent, false, "No bearer to the destination should remain");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sendCount, 1, "No further packet should reach the sidelink");

    nas->Dispose();
    Simulator::Destroy();
}

/**
 * @ingroup test
 *
 * Test that an IPv6 unicast QoS rule matches only its own remote address, so that
 * a UE with unicast bearers toward two peers in the same /64 sends each
 * packet only toward the peer it is addressed to.
 */
class NrSlEpcUeNasIpv6UnicastTestCase : public TestCase
{
  public:
    NrSlEpcUeNasIpv6UnicastTestCase()
        : TestCase("IPv6 unicast QoS rules match a single remote address")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlEpcUeNasIpv6UnicastTestCase::DoRun()
{
    auto nas = CreateObject<NrSlEpcUeNas>();
    NrSlEpcUeNasTestRrc rrc(nas);
    nas->SetNrSlAsSapProvider(&rrc);
    auto svc = nas->GetNrSlUeSvcNasSapProvider();

    SidelinkInfo infoB;
    infoB.m_castType = SidelinkInfo::CastType::Unicast;
    infoB.m_srcL2Id = 1;
    infoB.m_dstL2Id = 2;
    SidelinkInfo infoC = infoB;
    infoC.m_dstL2Id = 3;

    svc->ActivateSvcNrSlDataRadioBearer(
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, Ipv6Address("7777:f00d::2"), infoB));
    svc->ActivateSvcNrSlDataRadioBearer(Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                                            Ipv6Address("7777:f00d::3"),
                                                            8000,
                                                            infoC));
    NS_TEST_ASSERT_MSG_EQ(rrc.m_activateCount, 2, "Two bearers should have been activated");

    bool sent =
        nas->Send(BuildPacket(Ipv6Address("7777:f00d::2"), 8000), iana::ieee802numbers::IPV6);
    NS_TEST_ASSERT_MSG_EQ(sent, true, "Packet to B should be sent");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sendCount, 1, "Packet to B should be sent on one bearer only");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_lastDstL2Id, 2, "Packet to B should be sent toward B's L2 ID");

    sent = nas->Send(BuildPacket(Ipv6Address("7777:f00d::3"), 8000), iana::ieee802numbers::IPV6);
    NS_TEST_ASSERT_MSG_EQ(sent, true, "Packet to C should be sent");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sendCount, 2, "Packet to C should be sent on one bearer only");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_lastDstL2Id, 3, "Packet to C should be sent toward C's L2 ID");

    sent = nas->Send(BuildPacket(Ipv6Address("7777:f00d::4"), 8000), iana::ieee802numbers::IPV6);
    NS_TEST_ASSERT_MSG_EQ(sent, false, "Packet to a host without a bearer should not be sent");
    NS_TEST_ASSERT_MSG_EQ(rrc.m_sendCount, 2, "No packet should be sent toward B or C");

    nas->Dispose();
    Simulator::Destroy();
}

/**
 * @ingroup test
 *
 * Test suite for NrSlEpcUeNas bearer and packet filter management
 */
class NrSlEpcUeNasTestSuite : public TestSuite
{
  public:
    NrSlEpcUeNasTestSuite()
        : TestSuite("nr-sl-epc-ue-nas", Type::UNIT)
    {
        AddTestCase(new NrSlEpcUeNasPacketFilterTestCase, Duration::QUICK);
        AddTestCase(new NrSlEpcUeNasBearerSelectionTestCase, Duration::QUICK);
        AddTestCase(new NrSlEpcUeNasPrecedenceTestCase, Duration::QUICK);
        AddTestCase(new NrSlEpcUeNasUplinkTestCase, Duration::QUICK);
        AddTestCase(new NrSlEpcUeNasDeleteBearerTestCase, Duration::QUICK);
        AddTestCase(new NrSlEpcUeNasIpv6UnicastTestCase, Duration::QUICK);
    }
};

static NrSlEpcUeNasTestSuite g_nrSlEpcUeNasTestSuite; //!< NrSlEpcUeNas test suite

} // namespace test
} // namespace ns3
