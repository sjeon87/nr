// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

#include "nr-sl-qos-rule.h"

#include "ns3/abort.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlQosRule");

NrSlQosRule::NrSlQosRule(BearerType bearerType, const struct SidelinkInfo& slInfo)
    : m_bearerType(bearerType),
      m_sidelinkInfo(slInfo)
{
    NS_LOG_FUNCTION(this);
    m_maxFilters = 255;
    NS_LOG_DEBUG("Adding SL QoS rule to destination L2 ID " << slInfo.m_dstL2Id);
    NS_ASSERT_MSG((slInfo.m_dstL2Id & 0xFF000000) == 0, "Destination L2 id must be 24 bits");
}

NrSlQosRule::NrSlQosRule(BearerType bearerType,
                         Ipv4Address remoteAddr,
                         const struct SidelinkInfo& slInfo)
    : NrSlQosRule(bearerType, slInfo)
{
    NS_LOG_DEBUG("SL QoS rule remote address " << remoteAddr);
    Add(RemoteFilter(remoteAddr));
}

NrSlQosRule::NrSlQosRule(BearerType bearerType,
                         Ipv6Address remoteAddr,
                         const struct SidelinkInfo& slInfo)
    : NrSlQosRule(bearerType, slInfo)
{
    NS_LOG_DEBUG("SL QoS rule remote address " << remoteAddr);
    Add(RemoteFilter(remoteAddr));
}

NrSlQosRule::NrSlQosRule(BearerType bearerType,
                         Ipv4Address remoteAddr,
                         uint16_t remotePort,
                         const struct SidelinkInfo& slInfo)
    : NrSlQosRule(bearerType, slInfo)
{
    NS_LOG_DEBUG("SL QoS rule remote address " << remoteAddr << " port " << remotePort);
    PacketFilter f = RemoteFilter(remoteAddr);
    f.remotePortStart = remotePort;
    f.remotePortEnd = remotePort;
    Add(f);
}

NrSlQosRule::NrSlQosRule(BearerType bearerType,
                         Ipv6Address remoteAddr,
                         uint16_t remotePort,
                         const struct SidelinkInfo& slInfo)
    : NrSlQosRule(bearerType, slInfo)
{
    NS_LOG_DEBUG("SL QoS rule remote address " << remoteAddr << " port " << remotePort);
    PacketFilter f = RemoteFilter(remoteAddr);
    f.remotePortStart = remotePort;
    f.remotePortEnd = remotePort;
    Add(f);
}

NrQosRule::PacketFilter
NrSlQosRule::RemoteFilter(Ipv4Address remoteAddr)
{
    PacketFilter f;
    f.remoteAddress = remoteAddr;
    f.remoteMask = Ipv4Mask("255.255.255.255");
    return f;
}

NrQosRule::PacketFilter
NrSlQosRule::RemoteFilter(Ipv6Address remoteAddr)
{
    PacketFilter f;
    f.remoteIpv6Address = remoteAddr;
    f.remoteIpv6Prefix = Ipv6Prefix(128);
    return f;
}

NrSlQosRule::NrSlQosRule(Ptr<NrSlQosRule> rule)
    : NrQosRule(*rule),
      m_bearerType(rule->m_bearerType),
      m_sidelinkInfo(rule->m_sidelinkInfo),
      m_isDefaultBearer(rule->m_isDefaultBearer)
{
    NS_LOG_FUNCTION(this << rule);
}

NrSlQosRule::~NrSlQosRule()
{
    NS_LOG_FUNCTION(this);
}

bool
NrSlQosRule::Matches(Ipv4Address ra) const
{
    NS_LOG_FUNCTION(this << ra);
    return NrQosRule::Matches(Direction::BIDIRECTIONAL, ra, Ipv4Address(), 0, 0, 0);
}

bool
NrSlQosRule::Matches(Ipv6Address ra) const
{
    NS_LOG_FUNCTION(this << ra);
    return NrQosRule::Matches(Direction::BIDIRECTIONAL, ra, Ipv6Address(), 0, 0, 0);
}

bool
NrSlQosRule::Matches(Ipv6Address ra, uint16_t rp)
{
    NS_LOG_FUNCTION(this << ra << rp);
    return NrQosRule::Matches(Direction::BIDIRECTIONAL, ra, Ipv6Address(), rp, 0, 0);
}

bool
NrSlQosRule::Matches(Ipv4Address ra, uint16_t rp)
{
    NS_LOG_FUNCTION(this << ra << rp);
    return NrQosRule::Matches(Direction::BIDIRECTIONAL, ra, Ipv4Address(), rp, 0, 0);
}

struct SidelinkInfo
NrSlQosRule::GetSidelinkInfo() const
{
    return m_sidelinkInfo;
}

void
NrSlQosRule::SetSidelinkInfoLcId(uint8_t lcId)
{
    m_sidelinkInfo.m_lcId = lcId;
}

bool
NrSlQosRule::IsReceive() const
{
    // receiving if RECEIVE or BIDIRECTIONAL
    NS_ASSERT_MSG(m_bearerType != NrSlQosRule::BearerType::INVALID, "Invalid QoS rule direction");
    return m_bearerType != NrSlQosRule::BearerType::TRANSMIT;
}

bool
NrSlQosRule::IsTransmit() const
{
    // transmitting if TRANSMIT or BIDIRECTIONAL
    NS_ASSERT_MSG(m_bearerType != NrSlQosRule::BearerType::INVALID, "Invalid QoS rule direction");
    return m_bearerType != NrSlQosRule::BearerType::RECEIVE;
}

bool
NrSlQosRule::IsUnicast() const
{
    NS_ASSERT_MSG(m_sidelinkInfo.m_castType != SidelinkInfo::CastType::Invalid,
                  "Invalid QoS rule communication type");
    return (m_sidelinkInfo.m_castType == SidelinkInfo::CastType::Unicast);
}

bool
NrSlQosRule::IsDefaultBearer() const
{
    return m_isDefaultBearer;
}

bool
operator==(const SidelinkInfo a, const SidelinkInfo b)
{
    return (a.m_castType == b.m_castType && a.m_srcL2Id == b.m_srcL2Id &&
            a.m_dstL2Id == b.m_dstL2Id && a.m_harqEnabled == b.m_harqEnabled &&
            a.m_pdb == b.m_pdb && a.m_dynamic == b.m_dynamic && a.m_rri == b.m_rri &&
            a.m_lcId == b.m_lcId && a.m_priority == b.m_priority);
}

} // namespace ns3
