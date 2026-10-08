// Copyright (c) 2011 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#include "nr-sl-radio-bearer-info.h"

#include "nr-sl-pdcp.h"

#include "ns3/log.h"
#include "ns3/nr-rlc.h"
#include "ns3/object.h"
#include "ns3/pointer.h"
#include "ns3/uinteger.h"

#include <string>

namespace ns3
{

namespace
{

/**
 * Add the attributes shared by the sidelink radio bearer info classes.
 *
 * @tparam T the radio bearer info class
 * @param tid the TypeId of T
 * @param kind the bearer kind used in the attribute descriptions
 * @return tid with the attributes added
 */
template <typename T>
TypeId
AddSlRadioBearerAttributes(TypeId tid, const std::string& kind)
{
    return tid
        .AddAttribute("DestinationL2Id",
                      "The destination L2 identifier of this " + kind + " radio bearer",
                      TypeId::ATTR_GET, // allow only getting it.
                      UintegerValue(0), // unused (attribute is read-only)
                      MakeUintegerAccessor(&T::m_destinationL2Id),
                      MakeUintegerChecker<uint32_t>())
        .AddAttribute("logicalChannelIdentity",
                      "The id of the Logical Channel corresponding to this " + kind +
                          " radio bearer",
                      TypeId::ATTR_GET, // allow only getting it.
                      UintegerValue(0), // unused (attribute is read-only)
                      MakeUintegerAccessor(&T::m_logicalChannelIdentity),
                      MakeUintegerChecker<uint8_t>())
        .AddAttribute("NrRlc",
                      "RLC instance of the radio bearer.",
                      PointerValue(),
                      MakePointerAccessor(&NrRadioBearerInfo::m_rlc),
                      MakePointerChecker<NrRlc>())
        .AddAttribute("NrPdcp",
                      "Sidelink PDCP instance of the radio bearer.",
                      PointerValue(),
                      MakePointerAccessor(&NrRadioBearerInfo::m_pdcp),
                      MakePointerChecker<NrSlPdcp>());
}

} // namespace

NS_OBJECT_ENSURE_REGISTERED(NrSlDataRadioBearerInfo);

TypeId
NrSlDataRadioBearerInfo::GetTypeId()
{
    static TypeId tid = AddSlRadioBearerAttributes<NrSlDataRadioBearerInfo>(
        TypeId("ns3::NrSlDataRadioBearerInfo")
            .SetParent<NrRadioBearerInfo>()
            .AddConstructor<NrSlDataRadioBearerInfo>(),
        "data");
    return tid;
}

NS_OBJECT_ENSURE_REGISTERED(NrSlSignallingRadioBearerInfo);

TypeId
NrSlSignallingRadioBearerInfo::GetTypeId()
{
    static TypeId tid = AddSlRadioBearerAttributes<NrSlSignallingRadioBearerInfo>(
        TypeId("ns3::NrSlSignallingRadioBearerInfo")
            .SetParent<NrRadioBearerInfo>()
            .AddConstructor<NrSlSignallingRadioBearerInfo>(),
        "signalling");
    return tid;
}

NS_OBJECT_ENSURE_REGISTERED(NrSlDiscoveryRadioBearerInfo);

TypeId
NrSlDiscoveryRadioBearerInfo::GetTypeId()
{
    static TypeId tid = AddSlRadioBearerAttributes<NrSlDiscoveryRadioBearerInfo>(
        TypeId("ns3::NrSlDiscoveryRadioBearerInfo")
            .SetParent<NrRadioBearerInfo>()
            .AddConstructor<NrSlDiscoveryRadioBearerInfo>(),
        "discovery");
    return tid;
}

} // namespace ns3
