// Copyright (c) 2012 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only
//
// Authors: Nicola Baldo <nbaldo@cttc.es>
//          Lluis Parcerisa <lparcerisa@cttc.cat>

#include "nr-rrc-protocol-real-gnb.h"

#include "nr-gnb-net-device.h"
#include "nr-gnb-rrc.h"
#include "nr-rrc-header.h"
#include "nr-ue-net-device.h"
#include "nr-ue-rrc.h"
#include "ntn/nr-ntn-common.h"

#include "ns3/boolean.h"
#include "ns3/fatal-error.h"
#include "ns3/log.h"
#include "ns3/mobility-model.h"
#include "ns3/node-list.h"
#include "ns3/node.h"
#include "ns3/nstime.h"
#include "ns3/simulator.h"
#include "ns3/vector.h"

namespace ns3
{
namespace nr
{

NS_LOG_COMPONENT_DEFINE("NrRrcProtocolRealGnb");

/// RRC real message delay
const Time RRC_REAL_MSG_DELAY = MilliSeconds(0);

NS_OBJECT_ENSURE_REGISTERED(NrGnbRrcProtocolReal);

NrGnbRrcProtocolReal::NrGnbRrcProtocolReal()
    : m_rnti(0),
      m_cellId(0),
      m_gnbRrcSapProvider(nullptr)
{
    NS_LOG_FUNCTION(this);
    m_gnbRrcSapUser = new MemberNrGnbRrcSapUser<NrGnbRrcProtocolReal>(this);
}

NrGnbRrcProtocolReal::~NrGnbRrcProtocolReal()
{
    NS_LOG_FUNCTION(this);
}

void
NrGnbRrcProtocolReal::DoDispose()
{
    NS_LOG_FUNCTION(this);
    delete m_gnbRrcSapUser;
    m_gnbRrcSapUser = nullptr;
    for (auto it = m_completeSetupUeParametersMap.begin();
         it != m_completeSetupUeParametersMap.end();
         ++it)
    {
        delete it->second.srb0SapUser;
        delete it->second.srb1SapUser;
    }
    m_completeSetupUeParametersMap.clear();
    m_gnbRrcSapProviderMap.clear();
    m_ueRrcMap.clear();
    m_setupUeParametersMap.clear();
    Object::DoDispose();
}

TypeId
NrGnbRrcProtocolReal::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrGnbRrcProtocolReal")
                            .SetParent<Object>()
                            .SetGroupName("Nr")
                            .AddConstructor<NrGnbRrcProtocolReal>()
                            .AddAttribute("UseRealAirDelayForSib2",
                                          "If true, deliver SIB2 with physical propagation delay "
                                          "d(gNB, UE)/c instead of 0 ms bypass (NTN realistic mode).",
                                          BooleanValue(false),
                                          MakeBooleanAccessor(
                                              &NrGnbRrcProtocolReal::m_useRealAirDelayForSib2),
                                          MakeBooleanChecker());
    return tid;
}

void
NrGnbRrcProtocolReal::SetNrGnbRrcSapProvider(NrGnbRrcSapProvider* p)
{
    m_gnbRrcSapProvider = p;
}

NrGnbRrcSapProvider*
NrGnbRrcProtocolReal::GetNrGnbRrcSapProvider() const
{
    return m_gnbRrcSapProvider;
}

NrGnbRrcSapUser*
NrGnbRrcProtocolReal::GetNrGnbRrcSapUser()
{
    return m_gnbRrcSapUser;
}

void
NrGnbRrcProtocolReal::SetCellId(uint16_t cellId)
{
    m_cellId = cellId;
}

NrUeRrcSapProvider*
NrGnbRrcProtocolReal::GetUeRrcSapProvider(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    auto it = m_gnbRrcSapProviderMap.find(rnti);
    NS_ASSERT_MSG(it != m_gnbRrcSapProviderMap.end(), "could not find RNTI = " << rnti);
    return it->second;
}

void
NrGnbRrcProtocolReal::SetUeRrcSapProvider(uint16_t rnti, NrUeRrcSapProvider* p)
{
    NS_LOG_FUNCTION(this << rnti);
    auto it = m_gnbRrcSapProviderMap.find(rnti);
    if (it == m_gnbRrcSapProviderMap.end())
    {
        NS_LOG_WARN("NrGnbRrcProtocolReal::SetUeRrcSapProvider: RNTI "
                    << rnti
                    << " not found (UE context already removed, "
                       "likely due to HandoverJoiningTimeout race). Dropping.");
        return;
    }
    if (p == nullptr || (it->second != nullptr && it->second != p))
    {
        m_ueRrcMap.erase(rnti);
    }
    it->second = p;
}

void
NrGnbRrcProtocolReal::SetUeRrc(uint16_t rnti, Ptr<NrUeRrc> ueRrc)
{
    NS_LOG_FUNCTION(this << rnti << ueRrc);
    auto it = m_gnbRrcSapProviderMap.find(rnti);
    if (it == m_gnbRrcSapProviderMap.end())
    {
        NS_LOG_WARN("NrGnbRrcProtocolReal::SetUeRrc: RNTI "
                    << rnti << " not found (UE context already removed). Dropping.");
        return;
    }
    m_ueRrcMap[rnti] = ueRrc;
}

Ptr<NrUeRrc>
NrGnbRrcProtocolReal::FindUeRrcBySap(NrUeRrcSapProvider* ueSap) const
{
    if (ueSap == nullptr)
    {
        return nullptr;
    }
    for (auto i = NodeList::Begin(); i != NodeList::End(); ++i)
    {
        Ptr<Node> node = *i;
        uint32_t nDevs = node->GetNDevices();
        for (uint32_t j = 0; j < nDevs; ++j)
        {
            Ptr<NrUeNetDevice> ueDev = node->GetDevice(j)->GetObject<NrUeNetDevice>();
            if (ueDev && ueDev->GetRrc() && ueDev->GetRrc()->GetNrUeRrcSapProvider() == ueSap)
            {
                return ueDev->GetRrc();
            }
        }
    }
    return nullptr;
}

bool
NrGnbRrcProtocolReal::IsUeAttachedToGnb(uint16_t rnti, Ptr<NrUeRrc> ueRrc) const
{
    if (!ueRrc)
    {
        return true;
    }
    Ptr<NrGnbRrc> gnbRrc = GetObject<NrGnbRrc>();
    if (!gnbRrc)
    {
        return true;
    }
    return gnbRrc->HasCellId(ueRrc->GetCellId()) && ueRrc->GetRnti() == rnti;
}

void
NrGnbRrcProtocolReal::DeliverSystemInformation(uint16_t cellId,
                                               Ptr<NrUeRrc> ueRrc,
                                               NrRrcSap::SystemInformation msg)
{
    NS_LOG_FUNCTION(this << cellId << ueRrc);
    if (m_gnbRrcSapUser == nullptr || !ueRrc)
    {
        return;
    }
    if (ueRrc->GetCellId() != cellId)
    {
        NS_LOG_INFO("NrGnbRrcProtocolReal: dropping stale SystemInformation from cell "
                    << cellId << " for UE IMSI " << ueRrc->GetImsi() << " (now on cell "
                    << ueRrc->GetCellId() << ")");
        return;
    }
    NrUeRrcSapProvider* ueSap = ueRrc->GetNrUeRrcSapProvider();
    if (ueSap == nullptr)
    {
        return;
    }
    ueSap->RecvSystemInformation(msg);
}

void
NrGnbRrcProtocolReal::DeliverRrcConnectionRelease(uint16_t rnti,
                                                  NrUeRrcSapProvider* ueSap,
                                                  Ptr<NrUeRrc> ueRrc,
                                                  NrRrcSap::RrcConnectionRelease msg)
{
    NS_LOG_FUNCTION(this << rnti);
    if (ueSap == nullptr || m_gnbRrcSapUser == nullptr)
    {
        return;
    }
    if (!IsUeAttachedToGnb(rnti, ueRrc))
    {
        NS_LOG_WARN("NrGnbRrcProtocolReal: dropping stale RrcConnectionRelease for RNTI "
                    << rnti << " (UE now on cell " << ueRrc->GetCellId() << ", RNTI "
                    << ueRrc->GetRnti() << ")");
        return;
    }
    ueSap->RecvRrcConnectionRelease(msg);
}

void
NrGnbRrcProtocolReal::DoSetupUe(uint16_t rnti, NrGnbRrcSapUser::SetupUeParameters params)
{
    NS_LOG_FUNCTION(this << rnti);

    // // walk list of all nodes to get the peer UE RRC SAP Provider
    // Ptr<NrUeRrc> ueRrc;
    // NodeList::Iterator listEnd = NodeList::End ();
    // bool found = false;
    // for (NodeList::Iterator i = NodeList::Begin (); (i != listEnd) && (found == false); i++)
    //   {
    //     Ptr<Node> node = *i;
    //     int nDevs = node->GetNDevices ();
    //     for (int j = 0; j < nDevs; j++)
    //       {
    //         Ptr<NrUeNetDevice> ueDev = node->GetDevice (j)->GetObject <NrUeNetDevice> ();
    //         if (!ueDev)
    //           {
    //             continue;
    //           }
    //         else
    //           {
    //             ueRrc = ueDev->GetRrc ();
    //             if ((ueRrc->GetRnti () == rnti) && (ueRrc->GetCellId () == m_cellId))
    //               {
    //              found = true;
    //              break;
    //               }
    //           }
    //       }
    //   }
    // NS_ASSERT_MSG (found , " Unable to find UE with RNTI=" << rnti << " cellId=" << m_cellId);
    // m_gnbRrcSapProviderMap[rnti] = ueRrc->GetNrUeRrcSapProvider ();

    // just create empty entry, the UeRrcSapProvider will be set by the
    // ue upon connection request or connection reconfiguration
    // completed
    m_gnbRrcSapProviderMap[rnti] = nullptr;
    m_ueRrcMap.erase(rnti);

    // Store SetupUeParameters
    m_setupUeParametersMap[rnti] = params;

    NrGnbRrcSapProvider::CompleteSetupUeParameters completeSetupUeParameters;
    auto csupIt = m_completeSetupUeParametersMap.find(rnti);
    if (csupIt == m_completeSetupUeParametersMap.end())
    {
        // Create NrRlcSapUser, NrPdcpSapUser
        NrRlcSapUser* srb0SapUser = new RealProtocolRlcSapUser(this, rnti);
        NrPdcpSapUser* srb1SapUser = new NrPdcpSpecificNrPdcpSapUser<NrGnbRrcProtocolReal>(this);
        completeSetupUeParameters.srb0SapUser = srb0SapUser;
        completeSetupUeParameters.srb1SapUser = srb1SapUser;
        // Store NrRlcSapUser, NrPdcpSapUser
        m_completeSetupUeParametersMap[rnti] = completeSetupUeParameters;
    }
    else
    {
        completeSetupUeParameters = csupIt->second;
    }
    m_gnbRrcSapProvider->CompleteSetupUe(rnti, completeSetupUeParameters);
}

void
NrGnbRrcProtocolReal::DoRemoveUe(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    auto it = m_completeSetupUeParametersMap.find(rnti);
    NS_ASSERT(it != m_completeSetupUeParametersMap.end());
    delete it->second.srb0SapUser;
    delete it->second.srb1SapUser;
    m_completeSetupUeParametersMap.erase(it);
    m_gnbRrcSapProviderMap.erase(rnti);
    m_ueRrcMap.erase(rnti);
    m_setupUeParametersMap.erase(rnti);
}

void
NrGnbRrcProtocolReal::DoSendSystemInformation(uint16_t cellId, NrRrcSap::SystemInformation msg)
{
    NS_LOG_FUNCTION(this << cellId);

    if (msg.cellId == 0)
    {
        msg.cellId = cellId;
    }

    Ptr<MobilityModel> gnbMob;
    if (m_useRealAirDelayForSib2)
    {
        for (auto gi = NodeList::Begin(); gi != NodeList::End() && !gnbMob; ++gi)
        {
            Ptr<Node> gNode = *gi;
            for (uint32_t gj = 0; gj < gNode->GetNDevices(); ++gj)
            {
                Ptr<NrGnbNetDevice> gnbDev = gNode->GetDevice(gj)->GetObject<NrGnbNetDevice>();
                if (gnbDev && (gnbDev->GetCellId() == cellId ||
                               (gnbDev->GetRrc() && gnbDev->GetRrc()->HasCellId(cellId))))
                {
                    gnbMob = gNode->GetObject<MobilityModel>();
                    break;
                }
            }
        }
    }

    // walk list of all nodes to get UEs with this cellId
    for (auto i = NodeList::Begin(); i != NodeList::End(); ++i)
    {
        Ptr<Node> node = *i;
        int nDevs = node->GetNDevices();
        for (int j = 0; j < nDevs; ++j)
        {
            Ptr<NrUeNetDevice> ueDev = node->GetDevice(j)->GetObject<NrUeNetDevice>();
            if (ueDev)
            {
                Ptr<NrUeRrc> ueRrc = ueDev->GetRrc();
                if (!ueRrc)
                {
                    continue;
                }
                NS_LOG_LOGIC("considering UE IMSI " << ueDev->GetImsi() << " that has cellId "
                                                    << ueRrc->GetCellId());
                if (ueRrc->GetCellId() == cellId)
                {
                    Time delay = RRC_REAL_MSG_DELAY;
                    if (m_useRealAirDelayForSib2 && gnbMob)
                    {
                        Ptr<MobilityModel> ueMob = node->GetObject<MobilityModel>();
                        if (ueMob)
                        {
                            // Compute distance in ECEF so mixed ENU/ECEF mobility models
                            // (e.g., SGP4/LEO satellite with GeocentricConstantPosition UE)
                            // yield true physical propagation delay (3GPP TR 38.821 Sec. 6.2.1).
                            const double distanceM =
                                CalculateDistance(nr_ntn::GetEcefPosition(gnbMob),
                                                  nr_ntn::GetEcefPosition(ueMob));
                            delay = Seconds(distanceM / nr_ntn::SPEED_OF_LIGHT_MPS);
                        }
                    }
                    NS_LOG_LOGIC("sending SI to IMSI " << ueDev->GetImsi() << " with delay "
                                                       << delay);

                    Simulator::ScheduleWithContext(node->GetId(),
                                                   delay,
                                                   &NrGnbRrcProtocolReal::DeliverSystemInformation,
                                                   Ptr<NrGnbRrcProtocolReal>(this),
                                                   cellId,
                                                   ueRrc,
                                                   msg);
                }
            }
        }
    }
}

void
NrGnbRrcProtocolReal::DoSendRrcConnectionSetup(uint16_t rnti, NrRrcSap::RrcConnectionSetup msg)
{
    NS_LOG_FUNCTION(this << rnti);
    Ptr<Packet> packet = Create<Packet>();

    NrRrcConnectionSetupHeader rrcConnectionSetupHeader{};
    rrcConnectionSetupHeader.SetMessage(msg);

    packet->AddHeader(rrcConnectionSetupHeader);

    NrRlcSapProvider::TransmitPdcpPduParameters transmitPdcpPduParameters{};
    transmitPdcpPduParameters.pdcpPdu = packet;
    transmitPdcpPduParameters.rnti = rnti;
    transmitPdcpPduParameters.lcid = 0;

    m_setupUeParametersMap.at(rnti).srb0SapProvider->TransmitPdcpPdu(transmitPdcpPduParameters);
}

void
NrGnbRrcProtocolReal::DoSendRrcConnectionReject(uint16_t rnti, NrRrcSap::RrcConnectionReject msg)
{
    NS_LOG_FUNCTION(this);
    Ptr<Packet> packet = Create<Packet>();

    NrRrcConnectionRejectHeader rrcConnectionRejectHeader;
    rrcConnectionRejectHeader.SetMessage(msg);

    packet->AddHeader(rrcConnectionRejectHeader);

    NrRlcSapProvider::TransmitPdcpPduParameters transmitPdcpPduParameters;
    transmitPdcpPduParameters.pdcpPdu = packet;
    transmitPdcpPduParameters.rnti = rnti;
    transmitPdcpPduParameters.lcid = 0;

    m_setupUeParametersMap[rnti].srb0SapProvider->TransmitPdcpPdu(transmitPdcpPduParameters);
}

void
NrGnbRrcProtocolReal::DoSendRrcConnectionReconfiguration(uint16_t rnti,
                                                         NrRrcSap::RrcConnectionReconfiguration msg)
{
    NS_LOG_FUNCTION(this << rnti);

    Ptr<Packet> packet = Create<Packet>();

    NrRrcConnectionReconfigurationHeader rrcConnectionReconfigurationHeader{};
    rrcConnectionReconfigurationHeader.SetMessage(msg);

    packet->AddHeader(rrcConnectionReconfigurationHeader);

    NrPdcpSapProvider::TransmitPdcpSduParameters transmitPdcpSduParameters{};
    transmitPdcpSduParameters.pdcpSdu = packet;
    transmitPdcpSduParameters.rnti = rnti;
    transmitPdcpSduParameters.lcid = 1;

    m_setupUeParametersMap[rnti].srb1SapProvider->TransmitPdcpSdu(transmitPdcpSduParameters);
}

void
NrGnbRrcProtocolReal::DoSendRrcConnectionReestablishment(uint16_t rnti,
                                                         NrRrcSap::RrcConnectionReestablishment msg)
{
    NS_LOG_FUNCTION(this);
    Ptr<Packet> packet = Create<Packet>();

    NrRrcConnectionReestablishmentHeader rrcConnectionReestablishmentHeader;
    rrcConnectionReestablishmentHeader.SetMessage(msg);

    packet->AddHeader(rrcConnectionReestablishmentHeader);

    NrRlcSapProvider::TransmitPdcpPduParameters transmitPdcpPduParameters;
    transmitPdcpPduParameters.pdcpPdu = packet;
    transmitPdcpPduParameters.rnti = rnti;
    transmitPdcpPduParameters.lcid = 0;

    m_setupUeParametersMap[rnti].srb0SapProvider->TransmitPdcpPdu(transmitPdcpPduParameters);
}

void
NrGnbRrcProtocolReal::DoSendRrcConnectionReestablishmentReject(
    uint16_t rnti,
    NrRrcSap::RrcConnectionReestablishmentReject msg)
{
    NS_LOG_FUNCTION(this);
    Ptr<Packet> packet = Create<Packet>();

    NrRrcConnectionReestablishmentRejectHeader rrcConnectionReestablishmentRejectHeader;
    rrcConnectionReestablishmentRejectHeader.SetMessage(msg);

    packet->AddHeader(rrcConnectionReestablishmentRejectHeader);

    NrRlcSapProvider::TransmitPdcpPduParameters transmitPdcpPduParameters;
    transmitPdcpPduParameters.pdcpPdu = packet;
    transmitPdcpPduParameters.rnti = rnti;
    transmitPdcpPduParameters.lcid = 0;

    m_setupUeParametersMap[rnti].srb0SapProvider->TransmitPdcpPdu(transmitPdcpPduParameters);
}

void
NrGnbRrcProtocolReal::DoSendRrcConnectionRelease(uint16_t rnti, NrRrcSap::RrcConnectionRelease msg)
{
    // The code below is commented so RRC connection release can be sent in an ideal way
    /*
    Ptr<Packet> packet = Create<Packet> ();

    NrRrcConnectionReleaseHeader rrcConnectionReleaseHeader;
    rrcConnectionReleaseHeader.SetMessage (msg);

    packet->AddHeader (rrcConnectionReleaseHeader);

    NrPdcpSapProvider::TransmitPdcpSduParameters transmitPdcpSduParameters;
    transmitPdcpSduParameters.pdcpSdu = packet;
    transmitPdcpSduParameters.rnti = rnti;
    transmitPdcpSduParameters.lcid = 1;

    m_setupUeParametersMap[rnti].srb1SapProvider->TransmitPdcpSdu (transmitPdcpSduParameters);
    */
    /**
     * Send RRC connection release in an ideal way to ensure UE goes
     * to idle mode during handover failure and connection setup timeout.
     * Implemented to avoid unnecessary triggering of assert msgs due to reception of
     * msgs (SRS CQI reports) from UE after UE context is deleted at gNB.
     * Guard against unknown/null UE SAP (e.g., HANDOVER_JOINING) and stale releases
     * after CHO/HO or same-cell RNTI reuse (3GPP TS 38.331 Sec. 5.3.8.3,
     * TS 38.300 Sec. 9.2.3.4).
     */
    NS_LOG_FUNCTION(this << rnti);
    auto sapIt = m_gnbRrcSapProviderMap.find(rnti);
    if (sapIt == m_gnbRrcSapProviderMap.end() || sapIt->second == nullptr)
    {
        NS_LOG_WARN("NrGnbRrcProtocolReal::DoSendRrcConnectionRelease: unknown or null SAP "
                    "provider for RNTI "
                    << rnti << "; dropping");
        return;
    }
    Ptr<NrUeRrc> ueRrc;
    auto ueIt = m_ueRrcMap.find(rnti);
    if (ueIt != m_ueRrcMap.end())
    {
        ueRrc = ueIt->second;
    }
    if (!ueRrc)
    {
        ueRrc = FindUeRrcBySap(sapIt->second);
    }
    if (!IsUeAttachedToGnb(rnti, ueRrc))
    {
        NS_LOG_WARN("NrGnbRrcProtocolReal::DoSendRrcConnectionRelease: dropping stale message "
                    "for RNTI "
                    << rnti << " (UE now on cell " << ueRrc->GetCellId() << ", RNTI "
                    << ueRrc->GetRnti() << ")");
        return;
    }
    Simulator::Schedule(RRC_REAL_MSG_DELAY,
                        &NrGnbRrcProtocolReal::DeliverRrcConnectionRelease,
                        this,
                        rnti,
                        sapIt->second,
                        ueRrc,
                        msg);
}

void
NrGnbRrcProtocolReal::DoReceivePdcpPdu(uint16_t rnti, Ptr<Packet> p)
{
    NS_LOG_FUNCTION(this << rnti);
    // Get type of message received
    NrRrcUlCcchMessage rrcUlCcchMessage;
    p->PeekHeader(rrcUlCcchMessage);

    // Declare possible headers to receive
    NrRrcConnectionReestablishmentRequestHeader rrcConnectionReestablishmentRequestHeader;
    NrRrcConnectionRequestHeader rrcConnectionRequestHeader;

    // Deserialize packet and call member recv function with appropriate structure
    switch (rrcUlCcchMessage.GetMessageType())
    {
    case 0:
        p->RemoveHeader(rrcConnectionReestablishmentRequestHeader);
        NrRrcSap::RrcConnectionReestablishmentRequest rrcConnectionReestablishmentRequestMsg;
        rrcConnectionReestablishmentRequestMsg =
            rrcConnectionReestablishmentRequestHeader.GetMessage();
        m_gnbRrcSapProvider->RecvRrcConnectionReestablishmentRequest(
            rnti,
            rrcConnectionReestablishmentRequestMsg);
        break;
    case 1:
        p->RemoveHeader(rrcConnectionRequestHeader);
        NrRrcSap::RrcConnectionRequest rrcConnectionRequestMsg;
        rrcConnectionRequestMsg = rrcConnectionRequestHeader.GetMessage();
        m_gnbRrcSapProvider->RecvRrcConnectionRequest(rnti, rrcConnectionRequestMsg);
        break;
    }
}

void
NrGnbRrcProtocolReal::DoReceivePdcpSdu(NrPdcpSapUser::ReceivePdcpSduParameters params)
{
    NS_LOG_FUNCTION(this << params.rnti << params.lcid);
    // Get type of message received
    NrRrcUlDcchMessage rrcUlDcchMessage{};
    params.pdcpSdu->PeekHeader(rrcUlDcchMessage);

    // Declare possible headers to receive
    NrMeasurementReportHeader measurementReportHeader{};
    NrRrcConnectionReconfigurationCompleteHeader rrcConnectionReconfigurationCompleteHeader{};
    NrRrcConnectionReestablishmentCompleteHeader rrcConnectionReestablishmentCompleteHeader{};
    NrRrcConnectionSetupCompleteHeader rrcConnectionSetupCompleteHeader{};

    // Declare possible messages to receive
    NrRrcSap::MeasurementReport measurementReportMsg{};
    NrRrcSap::RrcConnectionReconfigurationCompleted rrcConnectionReconfigurationCompleteMsg{};
    NrRrcSap::RrcConnectionReestablishmentComplete rrcConnectionReestablishmentCompleteMsg{};
    NrRrcSap::RrcConnectionSetupCompleted rrcConnectionSetupCompletedMsg{};

    // Deserialize packet and call member recv function with appropriate structure
    switch (rrcUlDcchMessage.GetMessageType())
    {
    case 1:
        params.pdcpSdu->RemoveHeader(measurementReportHeader);
        measurementReportMsg = measurementReportHeader.GetMessage();
        m_gnbRrcSapProvider->RecvMeasurementReport(params.rnti, measurementReportMsg);
        break;
    case 2:
        params.pdcpSdu->RemoveHeader(rrcConnectionReconfigurationCompleteHeader);
        rrcConnectionReconfigurationCompleteMsg =
            rrcConnectionReconfigurationCompleteHeader.GetMessage();
        m_gnbRrcSapProvider->RecvRrcConnectionReconfigurationCompleted(
            params.rnti,
            rrcConnectionReconfigurationCompleteMsg);
        break;
    case 3:
        params.pdcpSdu->RemoveHeader(rrcConnectionReestablishmentCompleteHeader);
        rrcConnectionReestablishmentCompleteMsg =
            rrcConnectionReestablishmentCompleteHeader.GetMessage();
        m_gnbRrcSapProvider->RecvRrcConnectionReestablishmentComplete(
            params.rnti,
            rrcConnectionReestablishmentCompleteMsg);
        break;
    case 4:
        params.pdcpSdu->RemoveHeader(rrcConnectionSetupCompleteHeader);
        rrcConnectionSetupCompletedMsg = rrcConnectionSetupCompleteHeader.GetMessage();
        m_gnbRrcSapProvider->RecvRrcConnectionSetupCompleted(params.rnti,
                                                             rrcConnectionSetupCompletedMsg);
        break;
    }
}

Ptr<Packet>
NrGnbRrcProtocolReal::DoEncodeHandoverPreparationInformation(NrRrcSap::HandoverPreparationInfo msg)
{
    NS_LOG_FUNCTION(this);
    NrHandoverPreparationInfoHeader h;
    h.SetMessage(msg);

    Ptr<Packet> p = Create<Packet>();
    p->AddHeader(h);
    return p;
}

NrRrcSap::HandoverPreparationInfo
NrGnbRrcProtocolReal::DoDecodeHandoverPreparationInformation(Ptr<Packet> p)
{
    NS_LOG_FUNCTION(this);
    NrHandoverPreparationInfoHeader h;
    p->RemoveHeader(h);
    NrRrcSap::HandoverPreparationInfo msg = h.GetMessage();
    return msg;
}

Ptr<Packet>
NrGnbRrcProtocolReal::DoEncodeHandoverCommand(NrRrcSap::RrcConnectionReconfiguration msg)
{
    NS_LOG_FUNCTION(this);
    NrRrcConnectionReconfigurationHeader h;
    h.SetMessage(msg);
    Ptr<Packet> p = Create<Packet>();
    p->AddHeader(h);
    return p;
}

NrRrcSap::RrcConnectionReconfiguration
NrGnbRrcProtocolReal::DoDecodeHandoverCommand(Ptr<Packet> p)
{
    NS_LOG_FUNCTION(this);
    NrRrcConnectionReconfigurationHeader h;
    p->RemoveHeader(h);
    NrRrcSap::RrcConnectionReconfiguration msg = h.GetMessage();
    return msg;
}

//////////////////////////////////////////////////////

RealProtocolRlcSapUser::RealProtocolRlcSapUser(NrGnbRrcProtocolReal* pdcp, uint16_t rnti)
    : m_pdcp(pdcp),
      m_rnti(rnti)
{
}

RealProtocolRlcSapUser::RealProtocolRlcSapUser()
{
}

void
RealProtocolRlcSapUser::ReceivePdcpPdu(Ptr<Packet> p)
{
    m_pdcp->DoReceivePdcpPdu(m_rnti, p);
}

} // namespace nr
} // namespace ns3
