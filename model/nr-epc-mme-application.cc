// Copyright (c) 2017-2018 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only
//
// Author: Manuel Requena <manuel.requena@cttc.es>

#include "nr-epc-mme-application.h"

#include "nr-epc-gtpc-header.h"
#include "nr-qos-rule.h"

#include "ns3/abort.h"
#include "ns3/log.h"

#include <map>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrEpcMmeApplication");

NS_OBJECT_ENSURE_REGISTERED(NrEpcMmeApplication);

NrEpcMmeApplication::NrEpcMmeApplication()
    : m_gtpcUdpPort(2123) // fixed by the standard
{
    NS_LOG_FUNCTION(this);
    m_s1apSapMme = new NrMemberEpcS1apSapMme<NrEpcMmeApplication>(this);
}

NrEpcMmeApplication::~NrEpcMmeApplication()
{
    NS_LOG_FUNCTION(this);
}

void
NrEpcMmeApplication::DoDispose()
{
    NS_LOG_FUNCTION(this);
    delete m_s1apSapMme;
    // the roaming partners refer to each other
    m_roamingPartners.clear();
    m_ueAttachCallback = MakeNullCallback<Ipv4Address, uint64_t, NrEpcMmeApplication*>();
    m_externalCancelLocationCallback = MakeNullCallback<void, uint64_t>();
    Application::DoDispose();
}

TypeId
NrEpcMmeApplication::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrEpcMmeApplication")
            .SetParent<Object>()
            .SetGroupName("Nr")
            .AddConstructor<NrEpcMmeApplication>()
            .AddTraceSource("Attach",
                            "A UE attaches through a gNB of the network of the MME",
                            MakeTraceSourceAccessor(&NrEpcMmeApplication::m_attachTrace),
                            "ns3::NrEpcMmeApplication::AttachTracedCallback")
            .AddTraceSource("CancelLocation",
                            "The session of a UE is deleted, since another network "
                            "serves it",
                            MakeTraceSourceAccessor(&NrEpcMmeApplication::m_cancelLocationTrace),
                            "ns3::NrEpcMmeApplication::ImsiTracedCallback");
    return tid;
}

NrEpcS1apSapMme*
NrEpcMmeApplication::GetS1apSapMme()
{
    return m_s1apSapMme;
}

void
NrEpcMmeApplication::AddSgw(Ipv4Address sgwS11Addr,
                            Ipv4Address mmeS11Addr,
                            Ptr<Socket> mmeS11Socket)
{
    NS_LOG_FUNCTION(this << sgwS11Addr << mmeS11Addr << mmeS11Socket);
    m_sgwS11Addr = sgwS11Addr;
    m_mmeS11Addr = mmeS11Addr;
    m_s11Socket = mmeS11Socket;
    m_s11Socket->SetRecvCallback(MakeCallback(&NrEpcMmeApplication::RecvFromS11Socket, this));
}

void
NrEpcMmeApplication::AddGnb(uint16_t gci, Ipv4Address gnbS1uAddr, NrEpcS1apSapGnb* gnbS1apSap)
{
    NS_LOG_FUNCTION(this << gci << gnbS1uAddr << gnbS1apSap);
    Ptr<GnbInfo> gnbInfo = Create<GnbInfo>();
    gnbInfo->gci = gci;
    gnbInfo->s1uAddr = gnbS1uAddr;
    gnbInfo->s1apSapGnb = gnbS1apSap;
    m_gnbInfoMap[gci] = gnbInfo;
}

void
NrEpcMmeApplication::AddUe(uint64_t imsi)
{
    NS_LOG_FUNCTION(this << imsi);
    Ptr<NrUeInfo> ueInfo = Create<NrUeInfo>();
    ueInfo->imsi = imsi;
    ueInfo->mmeUeS1Id = imsi;
    ueInfo->gnbUeS1Id = 0;
    ueInfo->cellId = 0;
    ueInfo->flowCounter = 0;
    m_ueInfoMap[imsi] = ueInfo;
}

uint8_t
NrEpcMmeApplication::AddFlow(uint64_t imsi, Ptr<NrQosRule> rule, NrQosFlow flow)
{
    NS_LOG_FUNCTION(this << imsi);
    auto it = m_ueInfoMap.find(imsi);
    NS_ASSERT_MSG(it != m_ueInfoMap.end(), "could not find any UE with IMSI " << imsi);
    NS_ASSERT_MSG(it->second->flowCounter < 64,
                  "too many flows already! " << it->second->flowCounter);
    NS_ABORT_MSG_IF(rule->GetPduSessionType() == NrPduSessionType::ETHERNET,
                    "Ethernet PDU sessions are not modeled yet");
    FlowInfo flowInfo;
    // Assign QFI: QFI 1 for default flow, then QFI 3+ for dedicated flows (QFI 2 is reserved for
    // sidelink)
    uint8_t qfi = ++(it->second->flowCounter);
    if (qfi == 2)
    {
        NS_LOG_INFO("MME IMSI " << imsi << " QFI 2 assignment skipped (reserved for sidelink)");
        qfi = ++(it->second->flowCounter);
    }
    flowInfo.qfi = qfi;
    flowInfo.rule = rule;
    flowInfo.flow = flow;
    it->second->flowsToBeActivated.push_back(flowInfo);
    NS_LOG_INFO("MME IMSI " << imsi << " added flow with QFI " << (uint32_t)flowInfo.qfi);
    return flowInfo.qfi;
}

void
NrEpcMmeApplication::AddRoamingPartner(Ptr<NrEpcMmeApplication> partner)
{
    NS_LOG_FUNCTION(this << partner);
    NS_ASSERT_MSG(partner != this, "An MME is not its own roaming partner");
    m_roamingPartners.push_back(partner);
}

void
NrEpcMmeApplication::SetUeAttachCallback(Callback<Ipv4Address, uint64_t, NrEpcMmeApplication*> cb)
{
    m_ueAttachCallback = cb;
}

std::optional<std::list<NrEpcMmeApplication::FlowInfo>>
NrEpcMmeApplication::UpdateLocation(uint64_t imsi, NrEpcMmeApplication* mme)
{
    NS_LOG_FUNCTION(this << imsi << mme);
    auto it = m_ueInfoMap.find(imsi);
    if (it == m_ueInfoMap.end() || it->second->home)
    {
        // not a subscriber of this network
        return std::nullopt;
    }
    SetServingMme(it->second, mme);
    return it->second->flowsToBeActivated;
}

void
NrEpcMmeApplication::SetServingMme(Ptr<NrUeInfo> ueInfo, NrEpcMmeApplication* mme)
{
    if (ueInfo->servingMme && ueInfo->servingMme != mme)
    {
        ueInfo->servingMme->CancelLocation(ueInfo->imsi);
    }
    if (ueInfo->servingExternal)
    {
        NS_LOG_INFO("IMSI " << ueInfo->imsi << " no longer served by an external network");
        ueInfo->servingExternal = false;
        if (!m_externalCancelLocationCallback.IsNull())
        {
            m_externalCancelLocationCallback(ueInfo->imsi);
        }
    }
    ueInfo->servingMme = mme;
}

bool
NrEpcMmeApplication::ExternalUpdateLocation(uint64_t imsi)
{
    NS_LOG_FUNCTION(this << imsi);
    auto it = m_ueInfoMap.find(imsi);
    if (it == m_ueInfoMap.end() || it->second->home)
    {
        return false;
    }
    NS_LOG_INFO("IMSI " << imsi << " served by an external network");
    if (it->second->servingMme)
    {
        it->second->servingMme->CancelLocation(imsi);
    }
    it->second->servingMme = nullptr;
    it->second->servingExternal = true;
    return true;
}

void
NrEpcMmeApplication::SetExternalCancelLocationCallback(Callback<void, uint64_t> cb)
{
    m_externalCancelLocationCallback = cb;
}

void
NrEpcMmeApplication::CancelLocation(uint64_t imsi)
{
    NS_LOG_FUNCTION(this << imsi);
    auto it = m_ueInfoMap.find(imsi);
    if (it == m_ueInfoMap.end() || it->second->cellId == 0)
    {
        return;
    }
    NS_LOG_INFO("IMSI " << imsi << " is served by another network: its session is deleted");
    // Clear the active serving association before issuing S1-AP UE Context Release Command so
    // any synchronous E-RAB Release Indication from the released gNB is ignored rather than
    // triggering a spurious DeleteFlowCommand alongside DeleteSessionRequest.
    const uint16_t cellId = it->second->cellId;
    const uint16_t gnbUeS1Id = it->second->gnbUeS1Id;
    const uint64_t mmeUeS1Id = it->second->mmeUeS1Id;
    it->second->cellId = 0;
    it->second->gnbUeS1Id = 0;
    // the gNB releases the UE context (S1-AP UE Context Release Command)
    auto gnbIt = m_gnbInfoMap.find(cellId);
    if (gnbIt != m_gnbInfoMap.end())
    {
        gnbIt->second->s1apSapGnb->UeContextReleaseCommand(mmeUeS1Id, gnbUeS1Id);
    }
    m_cancelLocationTrace(imsi);
    NrGtpcDeleteSessionRequestMessage msg;
    msg.SetTeid(imsi);
    msg.ComputeMessageLength();
    Ptr<Packet> packet = Create<Packet>();
    packet->AddHeader(msg);
    NS_LOG_DEBUG("Send DeleteSessionRequest to SGW " << m_sgwS11Addr);
    m_s11Socket->SendTo(packet, 0, InetSocketAddress(m_sgwS11Addr, m_gtpcUdpPort));
}

// S1-AP SAP MME forwarded methods

void
NrEpcMmeApplication::DoInitialUeMessage(uint64_t mmeUeS1Id,
                                        uint16_t gnbUeS1Id,
                                        uint64_t imsi,
                                        uint16_t gci)
{
    NS_LOG_FUNCTION(this << mmeUeS1Id << gnbUeS1Id << imsi << gci);
    auto it = m_ueInfoMap.find(imsi);
    if (it == m_ueInfoMap.end() || it->second->home)
    {
        // a UE of another network: its home network, if a roaming partner, provides its
        // subscription
        std::optional<std::list<FlowInfo>> flows;
        NrEpcMmeApplication* home = nullptr;
        for (const auto& partner : m_roamingPartners)
        {
            flows = partner->UpdateLocation(imsi, this);
            if (flows)
            {
                home = PeekPointer(partner);
                break;
            }
        }
        if (!flows)
        {
            NS_LOG_WARN("IMSI " << imsi << " is not a subscriber of this network or of a partner");
            return;
        }
        if (it == m_ueInfoMap.end())
        {
            AddUe(imsi);
            it = m_ueInfoMap.find(imsi);
        }
        it->second->home = home;
        it->second->flowsToBeActivated = *flows;
        NS_LOG_INFO("IMSI " << imsi << " attaches as a roaming UE");
    }
    else
    {
        // a subscriber of this network, which releases its session in the previous network
        SetServingMme(it->second, this);
    }
    it->second->cellId = gci;
    it->second->gnbUeS1Id = gnbUeS1Id;
    // the PGW of the network of the MME, or of the home network with home-routed roaming
    Ipv4Address pgwAddress;
    if (!m_ueAttachCallback.IsNull())
    {
        pgwAddress = m_ueAttachCallback(imsi, it->second->home);
    }
    m_attachTrace(imsi, gci, it->second->home != nullptr);

    NrGtpcCreateSessionRequestMessage msg;
    msg.SetImsi(imsi);
    msg.SetUliEcgi(gci);
    msg.SetPgwAddress(pgwAddress);

    NrGtpcHeader::Fteid_t mmeS11Fteid;
    mmeS11Fteid.interfaceType = NrGtpcHeader::S11_MME_GTPC;
    mmeS11Fteid.teid = imsi;
    mmeS11Fteid.addr = m_mmeS11Addr;
    msg.SetSenderCpFteid(mmeS11Fteid); // S11 MME GTP-C F-TEID

    std::list<NrGtpcCreateSessionRequestMessage::FlowContextToBeCreated> flowContexts;
    for (auto bit = it->second->flowsToBeActivated.begin();
         bit != it->second->flowsToBeActivated.end();
         ++bit)
    {
        NrGtpcCreateSessionRequestMessage::FlowContextToBeCreated flowContext{};
        flowContext.qfi = bit->qfi;
        flowContext.rule = bit->rule;
        flowContext.flow = bit->flow;
        flowContexts.push_back(flowContext);
    }
    NS_LOG_DEBUG("FlowContextToBeCreated size = " << flowContexts.size());
    msg.SetFlowContextsToBeCreated(flowContexts);

    msg.SetTeid(0);
    msg.ComputeMessageLength();

    Ptr<Packet> packet = Create<Packet>();
    packet->AddHeader(msg);
    NS_LOG_DEBUG("Send CreateSessionRequest to SGW " << m_sgwS11Addr);
    m_s11Socket->SendTo(packet, 0, InetSocketAddress(m_sgwS11Addr, m_gtpcUdpPort));
}

void
NrEpcMmeApplication::DoInitialContextSetupResponse(
    uint64_t mmeUeS1Id,
    uint16_t gnbUeS1Id,
    std::list<NrEpcS1apSapMme::ErabSetupItem> erabSetupList)
{
    NS_LOG_FUNCTION(this << mmeUeS1Id << gnbUeS1Id);
    NS_FATAL_ERROR("unimplemented");
}

void
NrEpcMmeApplication::DoPathSwitchRequest(
    uint64_t gnbUeS1Id,
    uint64_t mmeUeS1Id,
    uint16_t gci,
    std::list<NrEpcS1apSapMme::ErabSwitchedInDownlinkItem> erabToBeSwitchedInDownlinkList)
{
    NS_LOG_FUNCTION(this << mmeUeS1Id << gnbUeS1Id << gci);
    uint64_t imsi = mmeUeS1Id;
    auto it = m_ueInfoMap.find(imsi);
    NS_ASSERT_MSG(it != m_ueInfoMap.end(), "could not find any UE with IMSI " << imsi);
    NS_LOG_INFO("IMSI " << imsi << " old gNB: " << it->second->cellId << ", new gNB: " << gci);
    it->second->cellId = gci;
    it->second->gnbUeS1Id = gnbUeS1Id;

    NrGtpcModifyFlowRequestMessage msg;
    msg.SetImsi(imsi);
    msg.SetUliEcgi(gci);

    std::list<NrGtpcModifyFlowRequestMessage::FlowContextToBeModified> flowContexts;
    for (auto& erab : erabToBeSwitchedInDownlinkList)
    {
        NS_LOG_DEBUG("erabId " << erab.erabId << " gNB " << erab.gnbTransportLayerAddress
                               << " TEID " << erab.gnbTeid);

        NrGtpcModifyFlowRequestMessage::FlowContextToBeModified flowContext;
        flowContext.qfi = erab.erabId;
        flowContext.fteid.interfaceType = NrGtpcHeader::S1U_GNB_GTPU;
        flowContext.fteid.addr = erab.gnbTransportLayerAddress;
        flowContext.fteid.teid = erab.gnbTeid;
        flowContexts.push_back(flowContext);
    }
    msg.SetFlowContextsToBeModified(flowContexts);
    msg.SetTeid(imsi);
    msg.ComputeMessageLength();

    Ptr<Packet> packet = Create<Packet>();
    packet->AddHeader(msg);
    NS_LOG_DEBUG("Send ModifyFlowRequest to SGW " << m_sgwS11Addr);
    m_s11Socket->SendTo(packet, 0, InetSocketAddress(m_sgwS11Addr, m_gtpcUdpPort));
}

void
NrEpcMmeApplication::DoErabReleaseIndication(
    uint64_t mmeUeS1Id,
    uint16_t gnbUeS1Id,
    std::list<NrEpcS1apSapMme::ErabToBeReleasedIndication> erabToBeReleaseIndication)
{
    NS_LOG_FUNCTION(this << mmeUeS1Id << gnbUeS1Id);
    uint64_t imsi = mmeUeS1Id;
    auto it = m_ueInfoMap.find(imsi);
    NS_ASSERT_MSG(it != m_ueInfoMap.end(), "could not find any UE with IMSI " << imsi);

    Ptr<NrUeInfo> ueInfo = it->second;
    // 3GPP TS 38.413 Sec. 8.2.4 / TS 36.413 Sec. 8.2.3.2: validate UE-associated S1-AP
    // E-RAB Release Indication unconditionally against the UE's active serving association
    // so stale post-handover, pre-path-switch, or cancelled contexts cannot tear down active flows.
    if (ueInfo->cellId == 0 || gnbUeS1Id != ueInfo->gnbUeS1Id)
    {
        NS_LOG_INFO("Ignoring E-RAB Release Indication for IMSI "
                    << imsi << " gnbUeS1Id " << gnbUeS1Id << " (active serving cellId "
                    << ueInfo->cellId << " gnbUeS1Id " << ueInfo->gnbUeS1Id << ")");
        return;
    }

    NrEpcS1apSapGnb* servingGnbSap = nullptr;
    if (auto servGnbIt = m_gnbInfoMap.find(ueInfo->cellId); servGnbIt != m_gnbInfoMap.end())
    {
        servingGnbSap = servGnbIt->second->s1apSapGnb;
    }

    std::list<NrGtpcDeleteFlowCommandMessage::FlowContext> flowContexts;
    for (auto& erab : erabToBeReleaseIndication)
    {
        if (erab.cellId != 0)
        {
            bool sameGnb = (erab.cellId == ueInfo->cellId);
            if (!sameGnb && servingGnbSap != nullptr)
            {
                if (auto origGnbIt = m_gnbInfoMap.find(erab.cellId);
                    origGnbIt != m_gnbInfoMap.end())
                {
                    sameGnb = (origGnbIt->second->s1apSapGnb == servingGnbSap);
                }
            }
            if (!sameGnb)
            {
                NS_LOG_INFO("Ignoring stale E-RAB Release Indication for IMSI "
                            << imsi << " QFI " << static_cast<uint16_t>(erab.erabId)
                            << " from cellId " << erab.cellId << " gnbUeS1Id " << gnbUeS1Id
                            << " (active serving cellId " << ueInfo->cellId << " gnbUeS1Id "
                            << ueInfo->gnbUeS1Id << ")");
                continue;
            }
        }
        NS_LOG_DEBUG("erabId " << (uint16_t)erab.erabId);
        NrGtpcDeleteFlowCommandMessage::FlowContext flowContext;
        flowContext.m_qfi = erab.erabId;
        flowContexts.push_back(flowContext);
    }

    if (flowContexts.empty())
    {
        return;
    }

    NrGtpcDeleteFlowCommandMessage msg;
    msg.SetFlowContexts(flowContexts);
    msg.SetTeid(imsi);
    msg.ComputeMessageLength();

    Ptr<Packet> packet = Create<Packet>();
    packet->AddHeader(msg);
    NS_LOG_DEBUG("Send DeleteFlowCommand to SGW " << m_sgwS11Addr);
    m_s11Socket->SendTo(packet, 0, InetSocketAddress(m_sgwS11Addr, m_gtpcUdpPort));
}

void
NrEpcMmeApplication::RecvFromS11Socket(Ptr<Socket> socket)
{
    NS_LOG_FUNCTION(this << socket);
    NS_ASSERT(socket == m_s11Socket);
    Ptr<Packet> packet = socket->Recv();
    NrGtpcHeader header;
    packet->PeekHeader(header);
    uint16_t msgType = header.GetMessageType();

    switch (msgType)
    {
    case NrGtpcHeader::CreateSessionResponse:
        DoRecvCreateSessionResponse(header, packet);
        break;

    case NrGtpcHeader::ModifyFlowResponse:
        DoRecvModifyFlowResponse(header, packet);
        break;

    case NrGtpcHeader::DeleteFlowRequest:
        DoRecvDeleteFlowRequest(header, packet);
        break;

    case NrGtpcHeader::DeleteSessionResponse:
        DoRecvDeleteSessionResponse(header, packet);
        break;

    default:
        NS_FATAL_ERROR("GTP-C message not supported");
        break;
    }
}

void
NrEpcMmeApplication::DoRecvCreateSessionResponse(NrGtpcHeader& header, Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << header);
    uint64_t imsi = header.GetTeid();
    NS_LOG_DEBUG("TEID/IMSI " << imsi);
    auto it = m_ueInfoMap.find(imsi);
    NS_ASSERT_MSG(it != m_ueInfoMap.end(), "could not find any UE with IMSI " << imsi);
    uint16_t cellId = it->second->cellId;
    uint16_t gnbUeS1Id = it->second->gnbUeS1Id;
    uint64_t mmeUeS1Id = it->second->mmeUeS1Id;
    NS_LOG_DEBUG("cellId " << cellId << " mmeUeS1Id " << mmeUeS1Id << " gnbUeS1Id " << gnbUeS1Id);
    auto jt = m_gnbInfoMap.find(cellId);
    NS_ASSERT_MSG(jt != m_gnbInfoMap.end(), "could not find any gNB with CellId " << cellId);

    NrGtpcCreateSessionResponseMessage msg;
    packet->RemoveHeader(msg);

    std::list<NrEpcS1apSapGnb::ErabToBeSetupItem> erabToBeSetupList;
    std::list<NrGtpcCreateSessionResponseMessage::FlowContextCreated> flowContexts =
        msg.GetFlowContextsCreated();
    NS_LOG_DEBUG("FlowContextsCreated size = " << flowContexts.size());
    for (auto& flowContext : flowContexts)
    {
        NrEpcS1apSapGnb::ErabToBeSetupItem erab;
        erab.erabId = flowContext.qfi;
        erab.erabLevelQosParameters = flowContext.flow;
        erab.transportLayerAddress = flowContext.fteid.addr; // SGW S1U address
        erab.sgwTeid = flowContext.fteid.teid;
        NS_LOG_DEBUG("SGW " << erab.transportLayerAddress << " TEID " << erab.sgwTeid);
        erabToBeSetupList.push_back(erab);
    }

    NS_LOG_DEBUG("Send InitialContextSetupRequest to gNB " << jt->second->s1apSapGnb);
    jt->second->s1apSapGnb->InitialContextSetupRequest(mmeUeS1Id, gnbUeS1Id, erabToBeSetupList);
}

void
NrEpcMmeApplication::DoRecvModifyFlowResponse(NrGtpcHeader& header, Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << header);
    NrGtpcModifyFlowResponseMessage msg;
    packet->RemoveHeader(msg);
    NS_ASSERT(msg.GetCause() == NrGtpcModifyFlowResponseMessage::REQUEST_ACCEPTED);

    uint64_t imsi = header.GetTeid();
    NS_LOG_DEBUG("TEID/IMSI " << imsi);
    auto it = m_ueInfoMap.find(imsi);
    NS_ASSERT_MSG(it != m_ueInfoMap.end(), "could not find any UE with IMSI " << imsi);
    uint16_t cellId = it->second->cellId;
    uint16_t gnbUeS1Id = it->second->gnbUeS1Id;
    uint64_t mmeUeS1Id = it->second->mmeUeS1Id;
    NS_LOG_DEBUG("cellId " << cellId << " mmeUeS1Id " << mmeUeS1Id << " gnbUeS1Id " << gnbUeS1Id);
    std::list<NrEpcS1apSapGnb::ErabSwitchedInUplinkItem>
        erabToBeSwitchedInUplinkList; // unused for now
    auto jt = m_gnbInfoMap.find(cellId);
    NS_ASSERT_MSG(jt != m_gnbInfoMap.end(), "could not find any gNB with CellId " << cellId);

    NS_LOG_DEBUG("Send PathSwitchRequestAcknowledge to gNB " << jt->second->s1apSapGnb);
    jt->second->s1apSapGnb->PathSwitchRequestAcknowledge(gnbUeS1Id,
                                                         mmeUeS1Id,
                                                         cellId,
                                                         erabToBeSwitchedInUplinkList);
}

void
NrEpcMmeApplication::DoRecvDeleteFlowRequest(NrGtpcHeader& header, Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << header);
    uint64_t imsi = header.GetTeid();
    NS_LOG_DEBUG("TEID/IMSI " << imsi);
    auto it = m_ueInfoMap.find(imsi);
    NS_ASSERT_MSG(it != m_ueInfoMap.end(), "could not find any UE with IMSI " << imsi);

    NrGtpcDeleteFlowRequestMessage msg;
    packet->RemoveHeader(msg);

    // If the UE no longer has an active serving cell (e.g., CancelLocation() already deleted the
    // session while this DeleteFlowRequest was in flight over S11/S5), ignore the stale request:
    // flowsToBeActivated must stay intact for future re-attach or roaming UpdateLocation(), and
    // no stale DeleteFlowResponse should be forwarded through SGW after session deletion.
    if (it->second->cellId == 0)
    {
        NS_LOG_INFO("Ignoring stale DeleteFlowRequest for IMSI " << imsi
                                                                 << " (no active serving cell)");
        return;
    }

    NrGtpcDeleteFlowResponseMessage msgOut;

    std::list<uint8_t> qfis;
    for (auto& qfi : msg.GetQosFlowIds())
    {
        qfis.push_back(qfi);
    }
    msgOut.SetQosFlowIds(qfis);
    msgOut.SetTeid(imsi);
    msgOut.ComputeMessageLength();

    Ptr<Packet> packetOut = Create<Packet>();
    packetOut->AddHeader(msgOut);
    NS_LOG_DEBUG("Send DeleteFlowResponse to SGW " << m_sgwS11Addr);
    m_s11Socket->SendTo(packetOut, 0, InetSocketAddress(m_sgwS11Addr, m_gtpcUdpPort));
}

void
NrEpcMmeApplication::DoUeContextReleaseComplete(uint64_t mmeUeS1Id, uint16_t gnbUeS1Id)
{
    NS_LOG_FUNCTION(this << mmeUeS1Id << gnbUeS1Id);
    NS_LOG_INFO("UE context of IMSI " << mmeUeS1Id << " released by its gNB");
}

void
NrEpcMmeApplication::DoRecvDeleteSessionResponse(NrGtpcHeader& header, Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << header);
    NrGtpcDeleteSessionResponseMessage msg;
    packet->RemoveHeader(msg);
    NS_LOG_INFO("Session of IMSI " << header.GetTeid() << " deleted, cause " << +msg.GetCause());
}

} // namespace ns3
