// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-rrc-protocol-ideal.h"

#include "nr-gnb-net-device.h"
#include "nr-gnb-rrc.h"
#include "nr-ue-net-device.h"
#include "nr-ue-rrc.h"

#include "ns3/fatal-error.h"
#include "ns3/log.h"
#include "ns3/node-list.h"
#include "ns3/node.h"
#include "ns3/nstime.h"
#include "ns3/simulator.h"

NS_LOG_COMPONENT_DEFINE("NrRrcProtocolIdeal");

namespace ns3
{

static const Time RRC_IDEAL_MSG_DELAY = MilliSeconds(0);

NS_OBJECT_ENSURE_REGISTERED(NrUeRrcProtocolIdeal);

NrUeRrcProtocolIdeal::NrUeRrcProtocolIdeal()
    : m_ueRrcSapProvider(nullptr),
      m_gnbRrcSapProvider(nullptr)
{
    m_ueRrcSapUser = new MemberNrUeRrcSapUser<NrUeRrcProtocolIdeal>(this);
}

NrUeRrcProtocolIdeal::~NrUeRrcProtocolIdeal()
{
}

void
NrUeRrcProtocolIdeal::DoDispose()
{
    NS_LOG_FUNCTION(this);
    delete m_ueRrcSapUser;
    m_rrc = nullptr;
}

TypeId
NrUeRrcProtocolIdeal::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrUeRrcProtocolIdeal")
                            .SetParent<Object>()
                            .AddConstructor<NrUeRrcProtocolIdeal>();
    return tid;
}

void
NrUeRrcProtocolIdeal::SetNrUeRrcSapProvider(NrUeRrcSapProvider* p)
{
    m_ueRrcSapProvider = p;
}

NrUeRrcSapUser*
NrUeRrcProtocolIdeal::GetNrUeRrcSapUser()
{
    return m_ueRrcSapUser;
}

void
NrUeRrcProtocolIdeal::SetUeRrc(Ptr<NrUeRrc> rrc)
{
    m_rrc = rrc;
}

void
NrUeRrcProtocolIdeal::DoSetup(NrUeRrcSapUser::SetupParameters params)
{
    NS_LOG_FUNCTION(this);
    // We don't care about SRB0/SRB1 since we use ideal RRC messages.
}

void
NrUeRrcProtocolIdeal::DoSendRrcConnectionRequest(NrRrcSap::RrcConnectionRequest msg)
{
    // initialize the RNTI and get the GnbNrRrcSapProvider for the
    // gNB we are currently attached to
    m_rnti = m_rrc->GetRnti();
    SetGnbRrcSapProvider();

    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcSapProvider::RecvRrcConnectionRequest,
                        m_gnbRrcSapProvider,
                        m_rnti,
                        msg);
}

void
NrUeRrcProtocolIdeal::DoSendRrcConnectionSetupCompleted(NrRrcSap::RrcConnectionSetupCompleted msg)
{
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcSapProvider::RecvRrcConnectionSetupCompleted,
                        m_gnbRrcSapProvider,
                        m_rnti,
                        msg);
}

void
NrUeRrcProtocolIdeal::DoSendRrcConnectionReconfigurationCompleted(
    NrRrcSap::RrcConnectionReconfigurationCompleted msg)
{
    // re-initialize the RNTI and get the GnbNrRrcSapProvider for the
    // gNB we are currently attached to
    m_rnti = m_rrc->GetRnti();
    SetGnbRrcSapProvider();

    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcSapProvider::RecvRrcConnectionReconfigurationCompleted,
                        m_gnbRrcSapProvider,
                        m_rnti,
                        msg);
}

void
NrUeRrcProtocolIdeal::DoSendRrcConnectionReestablishmentRequest(
    NrRrcSap::RrcConnectionReestablishmentRequest msg)
{
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcSapProvider::RecvRrcConnectionReestablishmentRequest,
                        m_gnbRrcSapProvider,
                        m_rnti,
                        msg);
}

void
NrUeRrcProtocolIdeal::DoSendRrcConnectionReestablishmentComplete(
    NrRrcSap::RrcConnectionReestablishmentComplete msg)
{
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcSapProvider::RecvRrcConnectionReestablishmentComplete,
                        m_gnbRrcSapProvider,
                        m_rnti,
                        msg);
}

void
NrUeRrcProtocolIdeal::DoSendMeasurementReport(NrRrcSap::MeasurementReport msg)
{
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcSapProvider::RecvMeasurementReport,
                        m_gnbRrcSapProvider,
                        m_rnti,
                        msg);
}

void
NrUeRrcProtocolIdeal::DoSendIdealUeContextRemoveRequest(uint16_t rnti)
{
    NS_LOG_FUNCTION(this);

    uint16_t cellId = m_rrc->GetCellId();
    // re-initialize the RNTI and get the GnbNrRrcSapProvider for the
    // gNB we are currently attached to or attempting random access to
    // a target gNB
    m_rnti = m_rrc->GetRnti();

    NS_LOG_DEBUG("RNTI " << rnti << " sending UE context remove request to cell id " << cellId);
    NS_ABORT_MSG_IF(m_rnti != rnti, "RNTI mismatch");

    SetGnbRrcSapProvider(); // the provider has to be reset since the cell might have changed due to
    // handover
    // ideally informing gNB
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcSapProvider::RecvIdealUeContextRemoveRequest,
                        m_gnbRrcSapProvider,
                        m_rnti);
}

void
NrUeRrcProtocolIdeal::DoSendIdealBwpSwitchIndication(uint16_t rnti, uint8_t bwpId)
{
    NS_LOG_FUNCTION(this << rnti << +bwpId);

    m_rnti = m_rrc->GetRnti();
    NS_ABORT_MSG_IF(m_rnti != rnti, "RNTI mismatch");

    // Resolve the gNB RRC SAP provider for the cell we are currently attached
    // to (same-cell switch: the cell does not change, but keep the pattern
    // consistent with the other ideal indications).
    SetGnbRrcSapProvider();
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcSapProvider::RecvIdealBwpSwitchIndication,
                        m_gnbRrcSapProvider,
                        m_rnti,
                        bwpId);
}

void
NrUeRrcProtocolIdeal::SetGnbRrcSapProvider()
{
    uint16_t cellId = m_rrc->GetCellId();

    // walk list of all nodes to get the peer gNB
    Ptr<NrGnbNetDevice> gnbDev;
    auto listEnd = NodeList::End();
    bool found = false;
    for (auto i = NodeList::Begin(); (i != listEnd) && (!found); ++i)
    {
        Ptr<Node> node = *i;
        int nDevs = node->GetNDevices();
        for (int j = 0; (j < nDevs) && (!found); j++)
        {
            gnbDev = node->GetDevice(j)->GetObject<NrGnbNetDevice>();
            if (gnbDev != nullptr && gnbDev->GetCellId() == cellId)
            {
                found = true;
                break;
            }
        }
    }
    NS_ASSERT_MSG(found, " Unable to find gNB with CellID =" << cellId);
    Ptr<NrGnbRrcProtocolIdeal> gnbRrcProtocolIdeal =
        gnbDev->GetRrc()->GetObject<NrGnbRrcProtocolIdeal>();
    NS_ASSERT_MSG(gnbRrcProtocolIdeal != nullptr,
                  "Unable to find NrGnbRrcProtocolIdeal on gNB with CellID = " << cellId);
    m_gnbRrcSapProvider = gnbRrcProtocolIdeal->GetNrGnbRrcSapProvider();
    if (m_gnbRrcSapProvider == nullptr)
    {
        m_gnbRrcSapProvider = gnbDev->GetRrc()->GetNrGnbRrcSapProvider();
    }
    gnbRrcProtocolIdeal->SetUeRrcSapProvider(m_rnti, m_ueRrcSapProvider);
    gnbRrcProtocolIdeal->SetUeRrc(m_rnti, m_rrc);
}

NS_OBJECT_ENSURE_REGISTERED(NrGnbRrcProtocolIdeal);

NrGnbRrcProtocolIdeal::NrGnbRrcProtocolIdeal()
    : m_gnbRrcSapProvider(nullptr)
{
    NS_LOG_FUNCTION(this);
    m_gnbRrcSapUser = new MemberNrGnbRrcSapUser<NrGnbRrcProtocolIdeal>(this);
}

NrGnbRrcProtocolIdeal::~NrGnbRrcProtocolIdeal()
{
    NS_LOG_FUNCTION(this);
}

void
NrGnbRrcProtocolIdeal::DoDispose()
{
    NS_LOG_FUNCTION(this);
    delete m_gnbRrcSapUser;
    m_gnbRrcSapUser = nullptr;
    m_gnbRrcSapProviderMap.clear();
    m_ueRrcMap.clear();
}

TypeId
NrGnbRrcProtocolIdeal::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrGnbRrcProtocolIdeal")
                            .SetParent<Object>()
                            .AddConstructor<NrGnbRrcProtocolIdeal>();
    return tid;
}

void
NrGnbRrcProtocolIdeal::SetNrGnbRrcSapProvider(NrGnbRrcSapProvider* p)
{
    m_gnbRrcSapProvider = p;
}

NrGnbRrcSapProvider*
NrGnbRrcProtocolIdeal::GetNrGnbRrcSapProvider() const
{
    return m_gnbRrcSapProvider;
}

NrGnbRrcSapUser*
NrGnbRrcProtocolIdeal::GetNrGnbRrcSapUser()
{
    return m_gnbRrcSapUser;
}

NrUeRrcSapProvider*
NrGnbRrcProtocolIdeal::GetUeRrcSapProvider(uint16_t rnti)
{
    std::map<uint16_t, NrUeRrcSapProvider*>::const_iterator it;
    it = m_gnbRrcSapProviderMap.find(rnti);
    NS_ASSERT_MSG(it != m_gnbRrcSapProviderMap.end(), "could not find RNTI = " << rnti);
    return it->second;
}

void
NrGnbRrcProtocolIdeal::SetUeRrcSapProvider(uint16_t rnti, NrUeRrcSapProvider* p)
{
    std::map<uint16_t, NrUeRrcSapProvider*>::iterator it;
    it = m_gnbRrcSapProviderMap.find(rnti);
    if (it == m_gnbRrcSapProviderMap.end())
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal::SetUeRrcSapProvider: RNTI "
                    << rnti
                    << " not found (UE context already removed, "
                       "likely due to HandoverJoiningTimeout race). Dropping.");
        return;
    }
    it->second = p;
}

void
NrGnbRrcProtocolIdeal::SetUeRrc(uint16_t rnti, Ptr<NrUeRrc> ueRrc)
{
    auto it = m_gnbRrcSapProviderMap.find(rnti);
    if (it == m_gnbRrcSapProviderMap.end())
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal::SetUeRrc: RNTI "
                    << rnti << " not found (UE context already removed). Dropping.");
        return;
    }
    m_ueRrcMap[rnti] = ueRrc;
}

bool
NrGnbRrcProtocolIdeal::IsUeAttachedToGnb(uint16_t rnti, Ptr<NrUeRrc> ueRrc) const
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
NrGnbRrcProtocolIdeal::DeliverSystemInformation(uint16_t cellId,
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
        NS_LOG_INFO("NrGnbRrcProtocolIdeal: dropping stale SystemInformation from cell "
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
NrGnbRrcProtocolIdeal::DeliverRrcConnectionReconfiguration(
    uint16_t rnti,
    NrUeRrcSapProvider* ueSap,
    Ptr<NrUeRrc> ueRrc,
    NrRrcSap::RrcConnectionReconfiguration msg)
{
    auto sapIt = m_gnbRrcSapProviderMap.find(rnti);
    if (sapIt == m_gnbRrcSapProviderMap.end() || sapIt->second != ueSap || ueSap == nullptr)
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal: dropping stale RrcConnectionReconfiguration for "
                    "removed RNTI "
                    << rnti);
        return;
    }
    if (!IsUeAttachedToGnb(rnti, ueRrc))
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal: dropping stale RrcConnectionReconfiguration for RNTI "
                    << rnti << " (UE now on cell " << ueRrc->GetCellId() << ", RNTI "
                    << ueRrc->GetRnti() << ")");
        return;
    }
    ueSap->RecvRrcConnectionReconfiguration(msg);
}

void
NrGnbRrcProtocolIdeal::DeliverRrcConnectionRelease(uint16_t rnti,
                                                   NrUeRrcSapProvider* ueSap,
                                                   Ptr<NrUeRrc> ueRrc,
                                                   NrRrcSap::RrcConnectionRelease msg)
{
    if (ueSap == nullptr)
    {
        return;
    }
    if (!IsUeAttachedToGnb(rnti, ueRrc))
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal: dropping stale RrcConnectionRelease for RNTI "
                    << rnti << " (UE now on cell " << ueRrc->GetCellId() << ", RNTI "
                    << ueRrc->GetRnti() << ")");
        return;
    }
    ueSap->RecvRrcConnectionRelease(msg);
}

void
NrGnbRrcProtocolIdeal::DoSetupUe(uint16_t rnti, NrGnbRrcSapUser::SetupUeParameters params)
{
    NS_LOG_FUNCTION(this << rnti);
    m_gnbRrcSapProviderMap[rnti] = nullptr;
    m_ueRrcMap.erase(rnti);
}

void
NrGnbRrcProtocolIdeal::DoRemoveUe(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_gnbRrcSapProviderMap.erase(rnti);
    m_ueRrcMap.erase(rnti);
}

void
NrGnbRrcProtocolIdeal::DoSendSystemInformation(uint16_t cellId, NrRrcSap::SystemInformation msg)
{
    NS_LOG_FUNCTION(this << cellId);
    if (msg.cellId == 0)
    {
        msg.cellId = cellId;
    }
    // walk list of all nodes to get UEs with this cellId
    for (auto i = NodeList::Begin(); i != NodeList::End(); ++i)
    {
        Ptr<Node> node = *i;
        int nDevs = node->GetNDevices();
        for (int j = 0; j < nDevs; ++j)
        {
            Ptr<NrUeNetDevice> nrUeDev = node->GetDevice(j)->GetObject<NrUeNetDevice>();
            if (nrUeDev)
            {
                Ptr<NrUeRrc> ueRrc = nrUeDev->GetRrc();
                if (!ueRrc)
                {
                    continue;
                }
                NS_LOG_LOGIC("considering UE IMSI " << nrUeDev->GetImsi() << " that has cellId "
                                                    << ueRrc->GetCellId());
                if (ueRrc->GetCellId() == cellId)
                {
                    NS_LOG_LOGIC("sending SI to IMSI " << nrUeDev->GetImsi());
                    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                                        &NrGnbRrcProtocolIdeal::DeliverSystemInformation,
                                        Ptr<NrGnbRrcProtocolIdeal>(this),
                                        cellId,
                                        ueRrc,
                                        msg);
                }
            }
        }
    }
}

void
NrGnbRrcProtocolIdeal::DoSendRrcConnectionSetup(uint16_t rnti, NrRrcSap::RrcConnectionSetup msg)
{
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrUeRrcSapProvider::RecvRrcConnectionSetup,
                        GetUeRrcSapProvider(rnti),
                        msg);
}

void
NrGnbRrcProtocolIdeal::DoSendRrcConnectionReconfiguration(
    uint16_t rnti,
    NrRrcSap::RrcConnectionReconfiguration msg)
{
    auto sapIt = m_gnbRrcSapProviderMap.find(rnti);
    if (sapIt == m_gnbRrcSapProviderMap.end() || sapIt->second == nullptr)
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal::DoSendRrcConnectionReconfiguration: unknown or null "
                    "SAP provider for RNTI "
                    << rnti << "; dropping");
        return;
    }
    Ptr<NrUeRrc> ueRrc;
    auto ueIt = m_ueRrcMap.find(rnti);
    if (ueIt != m_ueRrcMap.end())
    {
        ueRrc = ueIt->second;
    }
    if (!IsUeAttachedToGnb(rnti, ueRrc))
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal::DoSendRrcConnectionReconfiguration: dropping stale "
                    "message for RNTI "
                    << rnti << " (UE now on cell " << ueRrc->GetCellId() << ", RNTI "
                    << ueRrc->GetRnti() << ")");
        return;
    }
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcProtocolIdeal::DeliverRrcConnectionReconfiguration,
                        this,
                        rnti,
                        sapIt->second,
                        ueRrc,
                        msg);
}

void
NrGnbRrcProtocolIdeal::DoSendRrcConnectionReestablishment(
    uint16_t rnti,
    NrRrcSap::RrcConnectionReestablishment msg)
{
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrUeRrcSapProvider::RecvRrcConnectionReestablishment,
                        GetUeRrcSapProvider(rnti),
                        msg);
}

void
NrGnbRrcProtocolIdeal::DoSendRrcConnectionReestablishmentReject(
    uint16_t rnti,
    NrRrcSap::RrcConnectionReestablishmentReject msg)
{
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrUeRrcSapProvider::RecvRrcConnectionReestablishmentReject,
                        GetUeRrcSapProvider(rnti),
                        msg);
}

void
NrGnbRrcProtocolIdeal::DoSendRrcConnectionRelease(uint16_t rnti, NrRrcSap::RrcConnectionRelease msg)
{
    auto sapIt = m_gnbRrcSapProviderMap.find(rnti);
    if (sapIt == m_gnbRrcSapProviderMap.end() || sapIt->second == nullptr)
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal::DoSendRrcConnectionRelease: unknown or null SAP "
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
    if (!IsUeAttachedToGnb(rnti, ueRrc))
    {
        NS_LOG_WARN("NrGnbRrcProtocolIdeal::DoSendRrcConnectionRelease: dropping stale message "
                    "for RNTI "
                    << rnti << " (UE now on cell " << ueRrc->GetCellId() << ", RNTI "
                    << ueRrc->GetRnti() << ")");
        return;
    }
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrGnbRrcProtocolIdeal::DeliverRrcConnectionRelease,
                        this,
                        rnti,
                        sapIt->second,
                        ueRrc,
                        msg);
}

void
NrGnbRrcProtocolIdeal::DoSendRrcConnectionReject(uint16_t rnti, NrRrcSap::RrcConnectionReject msg)
{
    Simulator::Schedule(RRC_IDEAL_MSG_DELAY,
                        &NrUeRrcSapProvider::RecvRrcConnectionReject,
                        GetUeRrcSapProvider(rnti),
                        msg);
}

/*
 * The purpose of NrGnbRrcProtocolIdeal is to avoid encoding
 * messages. In order to do so, we need to have some form of encoding for
 * inter-node RRC messages like HandoverPreparationInfo and HandoverCommand. Doing so
 * directly is not practical (these messages includes a lot of
 * information elements, so encoding all of them would defeat the
 * purpose of NrGnbRrcProtocolIdeal. The workaround is to store the
 * actual message in a global map, so that then we can just encode the
 * key in a header and send that between gNBs over X2.
 *
 */

static std::map<uint32_t, NrRrcSap::HandoverPreparationInfo> g_handoverPreparationInfoMsgMap;
static uint32_t g_handoverPreparationInfoMsgIdCounter = 0;

/*
 * This header encodes the map key discussed above. We keep this
 * private since it should not be used outside this file.
 *
 */
class NrIdealHandoverPreparationInfoHeader : public Header
{
  public:
    uint32_t GetMsgId() const;
    void SetMsgId(uint32_t id);
    static TypeId GetTypeId();
    TypeId GetInstanceTypeId() const override;
    void Print(std::ostream& os) const override;
    uint32_t GetSerializedSize() const override;
    void Serialize(Buffer::Iterator start) const override;
    uint32_t Deserialize(Buffer::Iterator start) override;

  private:
    uint32_t m_msgId;
};

uint32_t
NrIdealHandoverPreparationInfoHeader::GetMsgId() const
{
    return m_msgId;
}

void
NrIdealHandoverPreparationInfoHeader::SetMsgId(uint32_t id)
{
    m_msgId = id;
}

TypeId
NrIdealHandoverPreparationInfoHeader::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrIdealHandoverPreparationInfoHeader")
                            .SetParent<Header>()
                            .AddConstructor<NrIdealHandoverPreparationInfoHeader>();
    return tid;
}

TypeId
NrIdealHandoverPreparationInfoHeader::GetInstanceTypeId() const
{
    return GetTypeId();
}

void
NrIdealHandoverPreparationInfoHeader::Print(std::ostream& os) const
{
    os << " msgId=" << m_msgId;
}

uint32_t
NrIdealHandoverPreparationInfoHeader::GetSerializedSize() const
{
    return 4;
}

void
NrIdealHandoverPreparationInfoHeader::Serialize(Buffer::Iterator start) const
{
    start.WriteU32(m_msgId);
}

uint32_t
NrIdealHandoverPreparationInfoHeader::Deserialize(Buffer::Iterator start)
{
    m_msgId = start.ReadU32();
    return GetSerializedSize();
}

Ptr<Packet>
NrGnbRrcProtocolIdeal::DoEncodeHandoverPreparationInformation(NrRrcSap::HandoverPreparationInfo msg)
{
    uint32_t msgId = ++g_handoverPreparationInfoMsgIdCounter;
    NS_ASSERT_MSG(g_handoverPreparationInfoMsgMap.find(msgId) ==
                      g_handoverPreparationInfoMsgMap.end(),
                  "msgId " << msgId << " already in use");
    NS_LOG_INFO(" encoding msgId = " << msgId);
    g_handoverPreparationInfoMsgMap.insert(
        std::pair<uint32_t, NrRrcSap::HandoverPreparationInfo>(msgId, msg));
    NrIdealHandoverPreparationInfoHeader h;
    h.SetMsgId(msgId);
    Ptr<Packet> p = Create<Packet>();
    p->AddHeader(h);
    return p;
}

NrRrcSap::HandoverPreparationInfo
NrGnbRrcProtocolIdeal::DoDecodeHandoverPreparationInformation(Ptr<Packet> p)
{
    NrIdealHandoverPreparationInfoHeader h;
    p->RemoveHeader(h);
    uint32_t msgId = h.GetMsgId();
    NS_LOG_INFO(" decoding msgId = " << msgId);
    auto it = g_handoverPreparationInfoMsgMap.find(msgId);
    NS_ASSERT_MSG(it != g_handoverPreparationInfoMsgMap.end(), "msgId " << msgId << " not found");
    NrRrcSap::HandoverPreparationInfo msg = it->second;
    g_handoverPreparationInfoMsgMap.erase(it);
    return msg;
}

static std::map<uint32_t, NrRrcSap::RrcConnectionReconfiguration> g_handoverCommandMsgMap;
static uint32_t g_handoverCommandMsgIdCounter = 0;

/*
 * This header encodes the map key discussed above. We keep this
 * private since it should not be used outside this file.
 *
 */
class NrIdealHandoverCommandHeader : public Header
{
  public:
    uint32_t GetMsgId() const;
    void SetMsgId(uint32_t id);
    static TypeId GetTypeId();
    TypeId GetInstanceTypeId() const override;
    void Print(std::ostream& os) const override;
    uint32_t GetSerializedSize() const override;
    void Serialize(Buffer::Iterator start) const override;
    uint32_t Deserialize(Buffer::Iterator start) override;

  private:
    uint32_t m_msgId;
};

uint32_t
NrIdealHandoverCommandHeader::GetMsgId() const
{
    return m_msgId;
}

void
NrIdealHandoverCommandHeader::SetMsgId(uint32_t id)
{
    m_msgId = id;
}

TypeId
NrIdealHandoverCommandHeader::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrIdealHandoverCommandHeader")
                            .SetParent<Header>()
                            .AddConstructor<NrIdealHandoverCommandHeader>();
    return tid;
}

TypeId
NrIdealHandoverCommandHeader::GetInstanceTypeId() const
{
    return GetTypeId();
}

void
NrIdealHandoverCommandHeader::Print(std::ostream& os) const
{
    os << " msgId=" << m_msgId;
}

uint32_t
NrIdealHandoverCommandHeader::GetSerializedSize() const
{
    return 4;
}

void
NrIdealHandoverCommandHeader::Serialize(Buffer::Iterator start) const
{
    start.WriteU32(m_msgId);
}

uint32_t
NrIdealHandoverCommandHeader::Deserialize(Buffer::Iterator start)
{
    m_msgId = start.ReadU32();
    return GetSerializedSize();
}

Ptr<Packet>
NrGnbRrcProtocolIdeal::DoEncodeHandoverCommand(NrRrcSap::RrcConnectionReconfiguration msg)
{
    uint32_t msgId = ++g_handoverCommandMsgIdCounter;
    NS_ASSERT_MSG(g_handoverCommandMsgMap.find(msgId) == g_handoverCommandMsgMap.end(),
                  "msgId " << msgId << " already in use");
    NS_LOG_INFO(" encoding msgId = " << msgId);
    g_handoverCommandMsgMap.insert(
        std::pair<uint32_t, NrRrcSap::RrcConnectionReconfiguration>(msgId, msg));
    NrIdealHandoverCommandHeader h;
    h.SetMsgId(msgId);
    Ptr<Packet> p = Create<Packet>();
    p->AddHeader(h);
    return p;
}

NrRrcSap::RrcConnectionReconfiguration
NrGnbRrcProtocolIdeal::DoDecodeHandoverCommand(Ptr<Packet> p)
{
    NrIdealHandoverCommandHeader h;
    p->RemoveHeader(h);
    uint32_t msgId = h.GetMsgId();
    NS_LOG_INFO(" decoding msgId = " << msgId);
    auto it = g_handoverCommandMsgMap.find(msgId);
    NS_ASSERT_MSG(it != g_handoverCommandMsgMap.end(), "msgId " << msgId << " not found");
    NrRrcSap::RrcConnectionReconfiguration msg = it->second;
    g_handoverCommandMsgMap.erase(it);
    return msg;
}

} // namespace ns3
