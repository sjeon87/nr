// Copyright (c) 2011 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software
//
// Author: Nicola Baldo <nbaldo@cttc.es>

#include "nr-sl-epc-ue-nas.h"

#include "ns3/iana-ieee802-numbers.h"
#include "ns3/iana-internet-protocol-numbers.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv6-header.h"
#include "ns3/nr-qos-rule.h"
#include "ns3/tcp-header.h"
#include "ns3/udp-header.h"

#include <algorithm>
#include <vector>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlEpcUeNas");

NS_OBJECT_ENSURE_REGISTERED(NrSlEpcUeNas);

NrSlEpcUeNas::NrSlEpcUeNas()
{
    NS_LOG_FUNCTION(this);
    m_nrSlAsSapUser = new MemberNrSlAsSapUser<NrSlEpcUeNas>(this);
    m_nrSlUeSvcNasSapProvider = new MemberNrSlUeSvcNasSapProvider<NrSlEpcUeNas>(this);
}

void
NrSlEpcUeNas::DoDispose()
{
    NS_LOG_FUNCTION(this);
    delete m_nrSlAsSapUser;
    delete m_nrSlUeSvcNasSapProvider;
    NrEpcUeNas::DoDispose();
}

TypeId
NrSlEpcUeNas::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrSlEpcUeNas")
                            .SetParent<NrEpcUeNas>()
                            .SetGroupName("Nr")
                            .AddConstructor<NrSlEpcUeNas>();
    return tid;
}

bool
NrSlEpcUeNas::Send(Ptr<Packet> packet, uint16_t protocolNumber)
{
    NS_LOG_FUNCTION(this << packet << protocolNumber);
    if (m_state == OFF || m_state == ACTIVE)
    {
        // Check if there is any sidelink bearer for the destination
        Ptr<Packet> pCopy = packet->Copy();
        if (protocolNumber == iana::ieee802numbers::IPV4)
        {
            Ipv4Header ipv4Header;
            pCopy->RemoveHeader(ipv4Header);
            uint16_t remotePort = GetDestinationPort(pCopy, ipv4Header);
            if (SendToMatchingBearers(packet, ipv4Header.GetDestination(), remotePort))
            {
                return true;
            }
        }
        if (protocolNumber == iana::ieee802numbers::IPV6)
        {
            Ipv6Header ipv6Header;
            pCopy->RemoveHeader(ipv6Header);
            uint16_t remotePort = GetDestinationPort(pCopy, ipv6Header.GetNextHeader());
            if (SendToMatchingBearers(packet, ipv6Header.GetDestination(), remotePort))
            {
                return true;
            }
        }
    }
    if (m_state == ACTIVE)
    {
        // No sidelink bearer matched; send on the uplink
        return NrEpcUeNas::Send(packet, protocolNumber);
    }
    // TODO:  Add drop trace?
    NS_LOG_WARN("Sidelink bearer not found, discarding packet (state = " << m_state << ")");
    return false;
}

uint16_t
NrSlEpcUeNas::GetDestinationPort(Ptr<Packet> packet, uint8_t protocol)
{
    if (protocol == iana::internetprotocolnumbers::UDP)
    {
        UdpHeader udpHeader;
        packet->RemoveHeader(udpHeader);
        return udpHeader.GetDestinationPort();
    }
    if (protocol == iana::internetprotocolnumbers::TCP)
    {
        TcpHeader tcpHeader;
        packet->RemoveHeader(tcpHeader);
        return tcpHeader.GetDestinationPort();
    }
    return 0;
}

uint16_t
NrSlEpcUeNas::GetDestinationPort(Ptr<Packet> packet, const Ipv4Header& ipv4Header)
{
    if (ipv4Header.GetFragmentOffset() != 0)
    {
        return 0;
    }
    return GetDestinationPort(packet, ipv4Header.GetProtocol());
}

bool
NrSlEpcUeNas::IsPreferredBearer(Ptr<const NrSlQosRule> candidate, Ptr<const NrSlQosRule> current)
{
    bool candidateOnLcIdZero = (candidate->GetSidelinkInfo().m_lcId == 0);
    bool currentOnLcIdZero = (current->GetSidelinkInfo().m_lcId == 0);
    if (candidateOnLcIdZero != currentOnLcIdZero)
    {
        return currentOnLcIdZero;
    }
    return candidate->GetPrecedence() < current->GetPrecedence();
}

template <typename Address>
bool
NrSlEpcUeNas::SendToMatchingBearers(Ptr<Packet> packet, Address destination, uint16_t remotePort)
{
    // A multicast packet is replicated across destination L2 IDs (e.g., the
    // unicast links of L3 MANET routing), but within one destination L2 ID
    // only the preferred bearer carries it
    std::vector<Ptr<NrSlQosRule>> selected;
    for (const auto& rule : m_slBearersActivatedList)
    {
        const auto& slInfo = rule->GetSidelinkInfo();
        if (!rule->Matches(destination, remotePort))
        {
            NS_LOG_DEBUG("Did not find matching QoS rule for "
                         << destination << ":" << remotePort << " bearer dstL2Id "
                         << slInfo.m_dstL2Id << " LC ID " << +slInfo.m_lcId);
            continue;
        }
        auto it = selected.begin();
        if (destination.IsMulticast())
        {
            it = std::find_if(selected.begin(), selected.end(), [&slInfo](const auto& s) {
                return s->GetSidelinkInfo().m_dstL2Id == slInfo.m_dstL2Id;
            });
        }
        if (it == selected.end())
        {
            selected.push_back(rule);
        }
        else if (IsPreferredBearer(rule, *it))
        {
            *it = rule;
        }
    }
    for (const auto& rule : selected)
    {
        const auto& slInfo = rule->GetSidelinkInfo();
        NS_LOG_INFO("Found matching QoS rule for " << destination << ":" << remotePort
                                                   << " with dstL2Id " << slInfo.m_dstL2Id
                                                   << " LC ID " << +slInfo.m_lcId);
        m_nrSlAsSapProvider->SendSidelinkData(packet->Copy(), slInfo.m_dstL2Id, slInfo.m_lcId);
    }
    bool found = !selected.empty();
    if (found)
    {
        NS_LOG_DEBUG("Copied packet to " << selected.size() << " matching bearers");
    }
    return found;
}

void
NrSlEpcUeNas::SetNrSlAsSapProvider(NrSlAsSapProvider* s)
{
    NS_LOG_FUNCTION(this << s);
    m_nrSlAsSapProvider = s;
}

NrSlAsSapUser*
NrSlEpcUeNas::GetNrSlAsSapUser()
{
    return m_nrSlAsSapUser;
}

NrSlUeSvcNasSapProvider*
NrSlEpcUeNas::GetNrSlUeSvcNasSapProvider()
{
    return m_nrSlUeSvcNasSapProvider;
}

void
NrSlEpcUeNas::SetNrSlUeSvcNasSapUser(NrSlUeSvcNasSapUser* s)
{
    NS_LOG_FUNCTION(this);
    m_nrSlUeSvcNasSapUser = s;
}

void
NrSlEpcUeNas::ActivateNrSlBearer(Ptr<NrSlQosRule> rule)
{
    NS_LOG_FUNCTION(this << rule->GetSidelinkInfo().m_lcId << rule->GetSidelinkInfo().m_dynamic);
    // regardless of the state we need to request RRC to setup the bearer
    // for in coverage case, it will trigger communication with the gNodeb
    // for out of coverage, it will trigger the use of preconfiguration
    NS_ASSERT_MSG(m_nrSlAsSapProvider,
                  "NrSlAsSapProvider not set; was the UE installed with NrSlHelper?");
    m_pendingSlBearersList.push_back(rule);
    m_nrSlAsSapProvider->ActivateNrSlRadioBearer(rule->IsTransmit(),
                                                 rule->IsReceive(),
                                                 rule->GetSidelinkInfo());
    NS_LOG_DEBUG("Activating NR SL bearer to " << rule->GetSidelinkInfo().m_dstL2Id << " LCID "
                                               << +rule->GetSidelinkInfo().m_lcId);
}

void
NrSlEpcUeNas::DoNotifyNrSlRadioBearerActivated(const struct SidelinkInfo& slInfo)
{
    NS_LOG_FUNCTION(this << slInfo.m_dstL2Id << +slInfo.m_lcId);

    auto it = m_pendingSlBearersList.begin();
    while (it != m_pendingSlBearersList.end())
    {
        if ((*it)->GetSidelinkInfo().m_dstL2Id == slInfo.m_dstL2Id)
        {
            // Found sidelink
            NS_LOG_LOGIC("Found pending SL bearer for dstL2Id " << slInfo.m_dstL2Id << " lcId "
                                                                << +slInfo.m_lcId);
            for (const auto& pfIt : (*it)->GetPacketFilters())
            {
                NS_LOG_LOGIC("SL bearer packet filter: " << pfIt);
            }
            (*it)->SetSidelinkInfoLcId(slInfo.m_lcId);

            // Only keep in the NAS bearers used for packet sending
            if ((*it)->IsTransmit())
            {
                m_slBearersActivatedList.push_front(*it);
                NS_LOG_DEBUG("SL TX bearer activated");
            }
            else
            {
                NS_LOG_DEBUG("SL bearer activated");
            }
            if (m_nrSlUeSvcNasSapUser)
            {
                m_nrSlUeSvcNasSapUser->NotifySvcNrSlDataRadioBearerActivated(slInfo.m_dstL2Id);
            }
            it = m_pendingSlBearersList.erase(it);
        }
        else
        {
            it++;
        }
    }
}

void
NrSlEpcUeNas::DeleteNrSlBearer(Ptr<NrSlQosRule> rule)
{
    NS_LOG_FUNCTION(this << rule);

    if (!rule->IsTransmit())
    {
        // Receive-only bearers are not kept in the NAS; the RRC removes the
        // destination from the MAC receive list
        m_nrSlAsSapProvider->DeleteNrSlRadioBearer(false, true, rule->GetSidelinkInfo());
        return;
    }

    // The helper activates a copy of the QoS rule, so the bearer (and its LC ID)
    // is found by matching, as for deactivation
    auto matches = [this, &rule](const Ptr<NrSlQosRule>& candidate) {
        return candidate->GetSidelinkInfo().m_dstL2Id == rule->GetSidelinkInfo().m_dstL2Id &&
               candidate->IsDefaultBearer() == rule->IsDefaultBearer() &&
               CheckQosRuleFilterMatch(candidate, rule);
    };
    auto it =
        std::find_if(m_slBearersActivatedList.begin(), m_slBearersActivatedList.end(), matches);
    if (it == m_slBearersActivatedList.end())
    {
        it = std::find_if(m_slBearersInactiveList.begin(), m_slBearersInactiveList.end(), matches);
        if (it == m_slBearersInactiveList.end())
        {
            NS_LOG_WARN("Could not find bearer to delete");
            return;
        }
    }
    const Ptr<NrSlQosRule> found = *it;
    NS_LOG_INFO("Deleting bearer with LCID " << +found->GetSidelinkInfo().m_lcId);
    m_nrSlAsSapProvider->DeleteNrSlRadioBearer(found->IsTransmit(),
                                               found->IsReceive(),
                                               found->GetSidelinkInfo());
}

void
NrSlEpcUeNas::DoNotifyNrSlRadioBearerRemoved(const struct SidelinkInfo& slInfo)
{
    NS_LOG_FUNCTION(this << slInfo.m_dstL2Id << +slInfo.m_lcId);

    // A non-zero LCID selects one bearer; zero selects all bearers of the destination
    auto isRemoved = [this, &slInfo](const Ptr<NrSlQosRule>& rule) {
        const auto& info = rule->GetSidelinkInfo();
        if (info.m_dstL2Id != slInfo.m_dstL2Id ||
            (slInfo.m_lcId != 0 && info.m_lcId != slInfo.m_lcId))
        {
            return false;
        }
        if (m_nrSlUeSvcNasSapUser != nullptr)
        {
            m_nrSlUeSvcNasSapUser->NotifySvcNrSlDataRadioBearerRemoved(slInfo.m_dstL2Id);
        }
        return true;
    };
    std::erase_if(m_slBearersActivatedList, isRemoved);
    std::erase_if(m_slBearersInactiveList, isRemoved);
}

void
NrSlEpcUeNas::DoActivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule)
{
    NS_LOG_FUNCTION(this << rule);

    // Move to active if inactive
    auto it = m_slBearersInactiveList.begin();
    while (it != m_slBearersInactiveList.end())
    {
        if (((*it)->GetSidelinkInfo().m_dstL2Id == rule->GetSidelinkInfo().m_dstL2Id) &&
            CheckQosRuleFilterMatch(*it, rule))
        {
            m_slBearersActivatedList.push_front(*it);
            m_slBearersInactiveList.erase(it);
            return;
        }
        it++;
    }

    // Activate it otherwise
    m_pendingSlBearersList.push_back(rule);
    m_nrSlAsSapProvider->ActivateNrSlRadioBearer(rule->IsTransmit(),
                                                 rule->IsReceive(),
                                                 rule->GetSidelinkInfo());
}

void
NrSlEpcUeNas::DoDeactivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule)
{
    NS_LOG_FUNCTION(this << rule);

    // Move to inactive.  A bearer may only be deactivated by a QoS rule of the
    // same kind (default or custom), so that a custom QoS rule whose filter takes
    // the same form as a generic destination filter cannot deactivate the
    // default bearer
    auto it = m_slBearersActivatedList.begin();
    while (it != m_slBearersActivatedList.end())
    {
        if (((*it)->GetSidelinkInfo().m_dstL2Id == rule->GetSidelinkInfo().m_dstL2Id) &&
            ((*it)->IsDefaultBearer() == rule->IsDefaultBearer()) &&
            CheckQosRuleFilterMatch(*it, rule))
        {
            NS_LOG_INFO("Deactivating bearer with LCID " << +(*it)->GetSidelinkInfo().m_lcId);
            m_slBearersInactiveList.push_back(*it);
            m_slBearersActivatedList.erase(it);
            return;
        }
        it++;
    }
    NS_LOG_WARN("Could not find bearer to deactivate");
}

bool
NrSlEpcUeNas::CheckQosRuleFilterMatch(Ptr<NrSlQosRule> rule1, Ptr<NrSlQosRule> rule2)
{
    NS_LOG_FUNCTION(this << rule1 << rule2);

    const auto& filters1 = rule1->GetPacketFilters();
    const auto& filters2 = rule2->GetPacketFilters();

    for (const auto& pf1 : filters1)
    {
        for (const auto& pf2 : filters2)
        {
            if (pf1 == pf2)
            {
                NS_LOG_INFO("Found exact matching packet filter:" << pf2);
                return true;
            }
        }
    }
    return false;
}

void
NrSlEpcUeNas::DoDeleteSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule)
{
    NS_LOG_FUNCTION(this << rule);
    m_nrSlAsSapProvider->DeleteNrSlRadioBearer(rule->IsTransmit(),
                                               rule->IsReceive(),
                                               rule->GetSidelinkInfo());
}

bool
NrSlEpcUeNas::AddDestinationToPacketFilters(uint32_t dstL2Id, const Ipv4Address& dest)
{
    NS_LOG_FUNCTION(this << dstL2Id << dest);
    bool found = false;
    bool defaultBearerFound = false;
    // Generic destination filters are confined to the default bearer so that
    // custom bearers keep only the specific filters they were created with
    for (const auto& it : m_slBearersActivatedList)
    {
        if (it->GetSidelinkInfo().m_dstL2Id == dstL2Id && it->IsDefaultBearer())
        {
            defaultBearerFound = true;
            NS_LOG_DEBUG("Found QoS rule for bearer to next hop L2 ID "
                         << dstL2Id << " LC ID " << +it->GetSidelinkInfo().m_lcId << "; add "
                         << dest << " to packet filter");
            bool foundInBearer = false;
            for (auto& itPf : it->GetPacketFilters())
            {
                if (itPf.remoteAddress == dest)
                {
                    NS_LOG_DEBUG("Found existing PacketFilter entry for "
                                 << dest << " to next hop L2Id " << dstL2Id);
                    foundInBearer = true;
                    found = true;
                }
            }
            if (!foundInBearer)
            {
                NS_LOG_INFO("Adding new PacketFilter entry towards "
                            << dest << " to QoS rule for the bearer with dstL2Id "
                            << it->GetSidelinkInfo().m_dstL2Id << " LC ID "
                            << +it->GetSidelinkInfo().m_lcId);
                NrQosRule::PacketFilter f;
                f.remoteAddress = dest;
                f.remoteMask = Ipv4Mask("255.255.255.255");
                it->Add(f);
            }
        }
    }
    if (!defaultBearerFound)
    {
        NS_LOG_WARN("No active default bearer toward dstL2Id " << dstL2Id << "; packet filter for "
                                                               << dest << " not added");
    }
    return defaultBearerFound && !found;
}

bool
NrSlEpcUeNas::RemoveDestinationFromPacketFilters(uint32_t dstL2Id, const Ipv4Address& dest)
{
    NS_LOG_FUNCTION(this << dstL2Id << dest);

    NrQosRule::PacketFilter f;
    f.remoteAddress = dest;
    f.remoteMask = Ipv4Mask("255.255.255.255");
    bool found = false;
    // Only default bearers hold generic destination filters; skipping custom
    // bearers here also protects a custom bearer whose own filter happens to
    // take the same form as the generic filter
    for (const auto& it : m_slBearersActivatedList)
    {
        if (it->GetSidelinkInfo().m_dstL2Id == dstL2Id && it->IsDefaultBearer())
        {
            for (auto& itPf : it->GetPacketFilters())
            {
                if (itPf.remoteAddress == dest)
                {
                    NS_LOG_INFO("Removing PacketFilter entry towards "
                                << dest << " from QoS rule for the active bearer to dstL2Id "
                                << it->GetSidelinkInfo().m_dstL2Id << " LC ID "
                                << +it->GetSidelinkInfo().m_lcId);
                    found = it->Remove(f) || found;
                }
            }
        }
    }
    for (const auto& it : m_slBearersInactiveList)
    {
        if (it->GetSidelinkInfo().m_dstL2Id == dstL2Id && it->IsDefaultBearer())
        {
            for (auto& itPf : it->GetPacketFilters())
            {
                if (itPf.remoteAddress == dest)
                {
                    NS_LOG_INFO("Removing PacketFilter entry towards "
                                << dest << " from QoS rule for the inactive bearer to dstL2Id "
                                << it->GetSidelinkInfo().m_dstL2Id << " LC ID "
                                << +it->GetSidelinkInfo().m_lcId);
                    found = it->Remove(f) || found;
                }
            }
        }
    }
    if (!found)
    {
        NS_LOG_DEBUG("Didn't find existing PacketFilter entry for " << dest << " to next hop L2 ID "
                                                                    << dstL2Id);
    }
    return found;
}

} // namespace ns3
