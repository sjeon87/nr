// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-f1-split.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-radio-bearer-info.h"
#include "ns3/nr-rrc-protocol-ideal.h"
#include "ns3/nr-rrc-protocol-real-gnb.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnF1Split");

// =============================================================================
// NrNtnF1UProxy
// =============================================================================

NS_OBJECT_ENSURE_REGISTERED(NrNtnF1UProxy);

TypeId
NrNtnF1UProxy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrNtnF1UProxy")
            .SetParent<Object>()
            .SetGroupName("Nr")
            .AddConstructor<NrNtnF1UProxy>()
            .AddAttribute("EnableDddsFlowControl",
                          "Enable 3GPP TS 38.425 DDDS credit-based DL flow control on F1-U.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NrNtnF1UProxy::m_enableDddsFlowControl),
                          MakeBooleanChecker())
            .AddAttribute("DuDesiredBufferBytes",
                          "Desired gNB-DU RLC buffer budget [bytes] advertised in DDDS.",
                          UintegerValue(262144),
                          MakeUintegerAccessor(&NrNtnF1UProxy::m_duDesiredBufferBytes),
                          MakeUintegerChecker<uint32_t>(1024))
            .AddAttribute("DuDrainBytesPerReport",
                          "Bytes drained by DU air interface per DDDS reporting interval.",
                          UintegerValue(65536),
                          MakeUintegerAccessor(&NrNtnF1UProxy::m_duDrainBytesPerReport),
                          MakeUintegerChecker<uint32_t>(512))
            .AddAttribute("DddsReportInterval",
                          "Periodicity of DU -> CU DDDS feedback reports.",
                          TimeValue(MilliSeconds(10)),
                          MakeTimeAccessor(&NrNtnF1UProxy::m_dddsReportInterval),
                          MakeTimeChecker());
    return tid;
}

NrNtnF1UProxy::NrNtnF1UProxy() = default;

NrNtnF1UProxy::~NrNtnF1UProxy()
{
    if (m_dddsEvent.IsPending())
    {
        Simulator::Cancel(m_dddsEvent);
    }
}

void
NrNtnF1UProxy::DoDispose()
{
    if (m_dddsEvent.IsPending())
    {
        Simulator::Cancel(m_dddsEvent);
    }
    m_cuPdcp = nullptr;
    m_duRlc = nullptr;
    m_realDuRlcProvider = nullptr;
    m_realCuPdcpUser = nullptr;
    m_cuPacingQueue.clear();
    Object::DoDispose();
}

void
NrNtnF1UProxy::AttachToBearer(Ptr<NrPdcp> cuPdcp,
                              Ptr<NrRlc> duRlc,
                              DelayProviderCallback delayCb)
{
    NS_ABORT_MSG_IF(!cuPdcp || !duRlc, "NrNtnF1UProxy requires non-null NrPdcp and NrRlc");
    m_cuPdcp = cuPdcp;
    m_duRlc = duRlc;
    if (!delayCb.IsNull())
    {
        m_delayCb = delayCb;
    }

    m_realDuRlcProvider = m_duRlc->GetNrRlcSapProvider();
    m_realCuPdcpUser = m_cuPdcp->GetNrRlcSapUser();

    m_cuPdcp->SetNrRlcSapProvider(this);
    m_duRlc->SetNrRlcSapUser(this);

    if (m_enableDddsFlowControl && !m_dddsEvent.IsPending() && m_dddsReportInterval > Time(0))
    {
        ScheduleNextDdds();
    }
}

void
NrNtnF1UProxy::SetFixedOneWayDelay(Time delay)
{
    m_fixedDelay = delay;
}

void
NrNtnF1UProxy::SetDelayProvider(DelayProviderCallback delayCb)
{
    m_delayCb = delayCb;
}

Time
NrNtnF1UProxy::GetCurrentOneWayDelay() const
{
    if (!m_delayCb.IsNull())
    {
        Time d = m_delayCb();
        return d.IsNegative() ? Seconds(0) : d;
    }
    return m_fixedDelay;
}

void
NrNtnF1UProxy::TransmitPdcpPdu(TransmitPdcpPduParameters params)
{
    if (!params.pdcpPdu || !m_duRlc)
    {
        return;
    }
    const uint32_t pktSize = params.pdcpPdu->GetSize();
    ++m_stats.dlPackets;
    m_stats.dlBytes += pktSize;

    if (m_enableDddsFlowControl && (m_inFlightDlBytes + pktSize > m_duDesiredBufferBytes))
    {
        ++m_stats.dddsStallEvents;
        m_cuPacingQueue.push_back(params);
        m_cuQueuedBytes += pktSize;
        if (!m_dddsEvent.IsPending() && m_dddsReportInterval > Time(0))
        {
            ScheduleNextDdds();
        }
        return;
    }

    const Time d = GetCurrentOneWayDelay();
    m_stats.lastOneWayDelay = d;
    m_inFlightDlBytes += pktSize;
    Ptr<NrRlc> targetRlc = m_duRlc;
    Simulator::Schedule(d, &NrNtnF1UProxy::DeliverToDuRlc, this, params, targetRlc);
}

void
NrNtnF1UProxy::DeliverToDuRlc(TransmitPdcpPduParameters params, Ptr<NrRlc> targetRlc)
{
    if (!targetRlc || !targetRlc->GetNrRlcSapProvider())
    {
        return;
    }
    if (!m_enableDddsFlowControl && params.pdcpPdu)
    {
        const uint32_t sz = params.pdcpPdu->GetSize();
        m_inFlightDlBytes = (m_inFlightDlBytes > sz) ? (m_inFlightDlBytes - sz) : 0;
    }
    targetRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(params);
}

void
NrNtnF1UProxy::ReceivePdcpPdu(Ptr<Packet> p)
{
    if (!p || !m_realCuPdcpUser)
    {
        return;
    }
    ++m_stats.ulPackets;
    m_stats.ulBytes += p->GetSize();
    const Time d = GetCurrentOneWayDelay();
    m_stats.lastOneWayDelay = d;
    Simulator::Schedule(d, &NrNtnF1UProxy::DeliverToCuPdcp, this, p);
}

void
NrNtnF1UProxy::DeliverToCuPdcp(Ptr<Packet> p)
{
    if (m_realCuPdcpUser)
    {
        m_realCuPdcpUser->ReceivePdcpPdu(p);
    }
}

void
NrNtnF1UProxy::ScheduleNextDdds()
{
    m_dddsEvent = Simulator::Schedule(m_dddsReportInterval, &NrNtnF1UProxy::SendDddsFeedback, this);
}

void
NrNtnF1UProxy::SendDddsFeedback()
{
    if (m_inFlightDlBytes == 0 && m_cuPacingQueue.empty())
    {
        return;
    }
    ++m_stats.dddsReportsSent;
    // Simulate DU air-interface draining up to m_duDrainBytesPerReport and reporting DDDS to CU
    const uint32_t drained = std::min(m_inFlightDlBytes, m_duDrainBytesPerReport);
    m_inFlightDlBytes -= drained;

    const Time feedbackDelay = GetCurrentOneWayDelay();
    Simulator::Schedule(feedbackDelay, &NrNtnF1UProxy::FlushCuPacingQueue, this);

    if (m_inFlightDlBytes > 0 || !m_cuPacingQueue.empty())
    {
        ScheduleNextDdds();
    }
}

void
NrNtnF1UProxy::FlushCuPacingQueue()
{
    if (!m_duRlc)
    {
        return;
    }
    const Time d = GetCurrentOneWayDelay();
    m_stats.lastOneWayDelay = d;

    while (!m_cuPacingQueue.empty())
    {
        const TransmitPdcpPduParameters& front = m_cuPacingQueue.front();
        const uint32_t sz = front.pdcpPdu ? front.pdcpPdu->GetSize() : 0;
        if (m_enableDddsFlowControl && (m_inFlightDlBytes + sz > m_duDesiredBufferBytes) &&
            m_inFlightDlBytes > 0)
        {
            break;
        }
        TransmitPdcpPduParameters item = front;
        m_cuPacingQueue.pop_front();
        m_cuQueuedBytes = (m_cuQueuedBytes > sz) ? (m_cuQueuedBytes - sz) : 0;
        m_inFlightDlBytes += sz;
        Ptr<NrRlc> targetRlc = m_duRlc;
        Simulator::Schedule(d, &NrNtnF1UProxy::DeliverToDuRlc, this, item, targetRlc);
    }
}

void
NrNtnF1UProxy::SwitchDuBearer(Ptr<NrRlc> newDuRlc,
                              DelayProviderCallback newDelayCb,
                              uint16_t rnti,
                              uint8_t lcid)
{
    NS_ABORT_MSG_IF(!newDuRlc, "SwitchDuBearer requires non-null target satellite DU RLC");
    NS_LOG_INFO("Intra-CU Inter-DU Handover at " << Simulator::Now()
                                                 << " preserving CU PDCP SNs");
    m_duRlc = newDuRlc;
    m_realDuRlcProvider = m_duRlc->GetNrRlcSapProvider();
    m_duRlc->SetNrRlcSapUser(this);
    if (!newDelayCb.IsNull())
    {
        m_delayCb = newDelayCb;
    }
    ++m_stats.duSwitchCount;

    // Reset DU in-flight accounting for the fresh target DU buffer
    m_inFlightDlBytes = 0;

    // Retarget any queued packets in the CU pacing queue to the new DU's RNTI/LCID
    for (auto& queued : m_cuPacingQueue)
    {
        queued.rnti = rnti;
        queued.lcid = lcid;
    }

    // Forward any unacknowledged buffered TX SDUs stored at CU NrPdcp without resetting PDCP SNs
    if (m_cuPdcp)
    {
        auto buffered = m_cuPdcp->GetBufferedTxSdus();
        m_stats.forwardedTxSduCount += buffered.size();
    }

    FlushCuPacingQueue();
}

NrNtnF1UProxy::Stats
NrNtnF1UProxy::GetStats() const
{
    return m_stats;
}

uint32_t
NrNtnF1UProxy::GetCuPacingQueueBytes() const
{
    return m_cuQueuedBytes;
}

uint32_t
NrNtnF1UProxy::GetDuInFlightBytes() const
{
    return m_inFlightDlBytes;
}

// =============================================================================
// NrNtnF1CProxy
// =============================================================================

NS_OBJECT_ENSURE_REGISTERED(NrNtnF1CProxy);

TypeId
NrNtnF1CProxy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrNtnF1CProxy")
            .SetParent<Object>()
            .SetGroupName("Nr")
            .AddConstructor<NrNtnF1CProxy>()
            .AddAttribute("FixedOneWayDelay",
                          "Fallback fixed one-way F1-C feeder delay when no callback is bound.",
                          TimeValue(MilliSeconds(4)),
                          MakeTimeAccessor(&NrNtnF1CProxy::m_fixedDelay),
                          MakeTimeChecker());
    return tid;
}

NrNtnF1CProxy::NrNtnF1CProxy() = default;

NrNtnF1CProxy::~NrNtnF1CProxy() = default;

void
NrNtnF1CProxy::DoDispose()
{
    m_realProvider = nullptr;
    m_realUser = nullptr;
    Object::DoDispose();
}

bool
NrNtnF1CProxy::Install(Ptr<NrGnbNetDevice> gnbDev, DelayProviderCallback delayCb)
{
    if (!gnbDev || !gnbDev->GetRrc())
    {
        return false;
    }
    if (!delayCb.IsNull())
    {
        m_delayCb = delayCb;
    }

    Ptr<NrGnbRrc> rrc = gnbDev->GetRrc();
    m_realProvider = rrc->GetNrGnbRrcSapProvider();
    m_realUser = rrc->GetNrGnbRrcSapUser();

    if (auto realProto = rrc->GetObject<nr::NrGnbRrcProtocolReal>())
    {
        realProto->SetNrGnbRrcSapProvider(this);
        rrc->SetNrGnbRrcSapUser(this);
        return true;
    }
    if (auto idealProto = rrc->GetObject<NrGnbRrcProtocolIdeal>())
    {
        idealProto->SetNrGnbRrcSapProvider(this);
        rrc->SetNrGnbRrcSapUser(this);
        return true;
    }
    return false;
}

void
NrNtnF1CProxy::SetFixedOneWayDelay(Time delay)
{
    m_fixedDelay = delay;
}

void
NrNtnF1CProxy::SetDelayProvider(DelayProviderCallback delayCb)
{
    m_delayCb = delayCb;
}

Time
NrNtnF1CProxy::GetCurrentOneWayDelay() const
{
    if (!m_delayCb.IsNull())
    {
        Time d = m_delayCb();
        return d.IsNegative() ? Seconds(0) : d;
    }
    return m_fixedDelay;
}

Time
NrNtnF1CProxy::QueryDelay()
{
    m_lastDelay = GetCurrentOneWayDelay();
    return m_lastDelay;
}

uint64_t
NrNtnF1CProxy::GetUlF1cMessageCount() const
{
    return m_ulCount;
}

uint64_t
NrNtnF1CProxy::GetDlF1cMessageCount() const
{
    return m_dlCount;
}

Time
NrNtnF1CProxy::GetLastObservedDelay() const
{
    return m_lastDelay;
}

// --- UL RRC MESSAGE TRANSFER (DU -> CU) ---

void
NrNtnF1CProxy::CompleteSetupUe(uint16_t rnti, CompleteSetupUeParameters params)
{
    // Synchronous local setup callback (keeps SRB0/SRB1 pointers initialized immediately)
    if (m_realProvider)
    {
        m_realProvider->CompleteSetupUe(rnti, params);
    }
}

void
NrNtnF1CProxy::RecvRrcConnectionRequest(uint16_t rnti, RrcConnectionRequest msg)
{
    ++m_ulCount;
    const Time d = QueryDelay();
    NrGnbRrcSapProvider* target = m_realProvider;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->RecvRrcConnectionRequest(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::RecvRrcConnectionSetupCompleted(uint16_t rnti, RrcConnectionSetupCompleted msg)
{
    ++m_ulCount;
    const Time d = QueryDelay();
    NrGnbRrcSapProvider* target = m_realProvider;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->RecvRrcConnectionSetupCompleted(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::RecvRrcConnectionReconfigurationCompleted(
    uint16_t rnti,
    RrcConnectionReconfigurationCompleted msg)
{
    ++m_ulCount;
    const Time d = QueryDelay();
    NrGnbRrcSapProvider* target = m_realProvider;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->RecvRrcConnectionReconfigurationCompleted(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::RecvRrcConnectionReestablishmentRequest(uint16_t rnti,
                                                       RrcConnectionReestablishmentRequest msg)
{
    ++m_ulCount;
    const Time d = QueryDelay();
    NrGnbRrcSapProvider* target = m_realProvider;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->RecvRrcConnectionReestablishmentRequest(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::RecvRrcConnectionReestablishmentComplete(uint16_t rnti,
                                                        RrcConnectionReestablishmentComplete msg)
{
    ++m_ulCount;
    const Time d = QueryDelay();
    NrGnbRrcSapProvider* target = m_realProvider;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->RecvRrcConnectionReestablishmentComplete(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::RecvMeasurementReport(uint16_t rnti, MeasurementReport msg)
{
    ++m_ulCount;
    const Time d = QueryDelay();
    NrGnbRrcSapProvider* target = m_realProvider;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->RecvMeasurementReport(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::RecvIdealUeContextRemoveRequest(uint16_t rnti)
{
    ++m_ulCount;
    const Time d = QueryDelay();
    NrGnbRrcSapProvider* target = m_realProvider;
    Simulator::Schedule(d, [target, rnti]() {
        if (target)
        {
            target->RecvIdealUeContextRemoveRequest(rnti);
        }
    });
}

void
NrNtnF1CProxy::RecvIdealBwpSwitchIndication(uint16_t rnti, uint8_t bwpId)
{
    ++m_ulCount;
    const Time d = QueryDelay();
    NrGnbRrcSapProvider* target = m_realProvider;
    Simulator::Schedule(d, [target, rnti, bwpId]() {
        if (target)
        {
            target->RecvIdealBwpSwitchIndication(rnti, bwpId);
        }
    });
}

// --- DL RRC MESSAGE TRANSFER (CU -> DU) ---

void
NrNtnF1CProxy::SetupUe(uint16_t rnti, SetupUeParameters params)
{
    // Synchronous UE context setup so DU has SRB SAP bindings before DL RRC arrives
    if (m_realUser)
    {
        m_realUser->SetupUe(rnti, params);
    }
}

void
NrNtnF1CProxy::RemoveUe(uint16_t rnti)
{
    if (m_realUser)
    {
        m_realUser->RemoveUe(rnti);
    }
}

void
NrNtnF1CProxy::SendSystemInformation(uint16_t cellId, SystemInformation msg)
{
    ++m_dlCount;
    const Time d = QueryDelay();
    NrGnbRrcSapUser* target = m_realUser;
    Simulator::Schedule(d, [target, cellId, msg]() {
        if (target)
        {
            target->SendSystemInformation(cellId, msg);
        }
    });
}

void
NrNtnF1CProxy::SendRrcConnectionSetup(uint16_t rnti, RrcConnectionSetup msg)
{
    ++m_dlCount;
    const Time d = QueryDelay();
    NrGnbRrcSapUser* target = m_realUser;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->SendRrcConnectionSetup(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::SendRrcConnectionReconfiguration(uint16_t rnti, RrcConnectionReconfiguration msg)
{
    ++m_dlCount;
    const Time d = QueryDelay();
    NrGnbRrcSapUser* target = m_realUser;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->SendRrcConnectionReconfiguration(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::SendRrcConnectionReestablishment(uint16_t rnti, RrcConnectionReestablishment msg)
{
    ++m_dlCount;
    const Time d = QueryDelay();
    NrGnbRrcSapUser* target = m_realUser;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->SendRrcConnectionReestablishment(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::SendRrcConnectionReestablishmentReject(uint16_t rnti,
                                                      RrcConnectionReestablishmentReject msg)
{
    ++m_dlCount;
    const Time d = QueryDelay();
    NrGnbRrcSapUser* target = m_realUser;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->SendRrcConnectionReestablishmentReject(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::SendRrcConnectionRelease(uint16_t rnti, RrcConnectionRelease msg)
{
    ++m_dlCount;
    const Time d = QueryDelay();
    NrGnbRrcSapUser* target = m_realUser;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->SendRrcConnectionRelease(rnti, msg);
        }
    });
}

void
NrNtnF1CProxy::SendRrcConnectionReject(uint16_t rnti, RrcConnectionReject msg)
{
    ++m_dlCount;
    const Time d = QueryDelay();
    NrGnbRrcSapUser* target = m_realUser;
    Simulator::Schedule(d, [target, rnti, msg]() {
        if (target)
        {
            target->SendRrcConnectionReject(rnti, msg);
        }
    });
}

Ptr<Packet>
NrNtnF1CProxy::EncodeHandoverPreparationInformation(HandoverPreparationInfo msg)
{
    return m_realUser ? m_realUser->EncodeHandoverPreparationInformation(msg) : nullptr;
}

NrRrcSap::HandoverPreparationInfo
NrNtnF1CProxy::DecodeHandoverPreparationInformation(Ptr<Packet> p)
{
    return m_realUser ? m_realUser->DecodeHandoverPreparationInformation(p)
                      : HandoverPreparationInfo{};
}

Ptr<Packet>
NrNtnF1CProxy::EncodeHandoverCommand(RrcConnectionReconfiguration msg)
{
    return m_realUser ? m_realUser->EncodeHandoverCommand(msg) : nullptr;
}

NrRrcSap::RrcConnectionReconfiguration
NrNtnF1CProxy::DecodeHandoverCommand(Ptr<Packet> p)
{
    return m_realUser ? m_realUser->DecodeHandoverCommand(p) : RrcConnectionReconfiguration{};
}

// =============================================================================
// NrNtnF1SplitManager
// =============================================================================

NS_OBJECT_ENSURE_REGISTERED(NrNtnF1SplitManager);

TypeId
NrNtnF1SplitManager::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrNtnF1SplitManager")
            .SetParent<Object>()
            .SetGroupName("Nr")
            .AddConstructor<NrNtnF1SplitManager>()
            .AddAttribute("FixedOneWayDelay",
                          "Fallback fixed one-way F1 feeder delay when no callback is provided.",
                          TimeValue(MilliSeconds(4)),
                          MakeTimeAccessor(&NrNtnF1SplitManager::m_fixedDelay),
                          MakeTimeChecker())
            .AddAttribute("DuDesiredBufferBytes",
                          "Desired gNB-DU RLC buffer budget [bytes] for created F1-U proxies.",
                          UintegerValue(262144),
                          MakeUintegerAccessor(&NrNtnF1SplitManager::m_duDesiredBufferBytes),
                          MakeUintegerChecker<uint32_t>(1024))
            .AddAttribute("DddsReportInterval",
                          "DDDS report interval for created F1-U proxies.",
                          TimeValue(MilliSeconds(10)),
                          MakeTimeAccessor(&NrNtnF1SplitManager::m_dddsInterval),
                          MakeTimeChecker());
    return tid;
}

NrNtnF1SplitManager::NrNtnF1SplitManager() = default;

NrNtnF1SplitManager::~NrNtnF1SplitManager() = default;

void
NrNtnF1SplitManager::DoDispose()
{
    m_gnbDev = nullptr;
    m_f1cProxy = nullptr;
    m_f1uProxies.clear();
    Object::DoDispose();
}

bool
NrNtnF1SplitManager::Install(Ptr<NrGnbNetDevice> gnbDev, DelayProviderCallback delayCb)
{
    if (!gnbDev || !gnbDev->GetRrc())
    {
        return false;
    }
    m_gnbDev = gnbDev;
    if (!delayCb.IsNull())
    {
        m_delayCb = delayCb;
    }

    m_f1cProxy = CreateObject<NrNtnF1CProxy>();
    m_f1cProxy->SetFixedOneWayDelay(m_fixedDelay);
    const bool ok = m_f1cProxy->Install(gnbDev, m_delayCb);

    gnbDev->GetRrc()->TraceConnectWithoutContext(
        "ConnectionEstablished",
        MakeCallback(&NrNtnF1SplitManager::OnConnectionEstablished, this));
    gnbDev->GetRrc()->TraceConnectWithoutContext(
        "ConnectionReconfiguration",
        MakeCallback(&NrNtnF1SplitManager::OnConnectionEstablished, this));
    return ok;
}

void
NrNtnF1SplitManager::SetFixedOneWayDelay(Time delay)
{
    m_fixedDelay = delay;
    if (m_f1cProxy)
    {
        m_f1cProxy->SetFixedOneWayDelay(delay);
    }
    for (auto& [key, proxy] : m_f1uProxies)
    {
        proxy->SetFixedOneWayDelay(delay);
    }
}

void
NrNtnF1SplitManager::SetDelayProvider(DelayProviderCallback delayCb)
{
    m_delayCb = delayCb;
    if (m_f1cProxy)
    {
        m_f1cProxy->SetDelayProvider(delayCb);
    }
    for (auto& [key, proxy] : m_f1uProxies)
    {
        proxy->SetDelayProvider(delayCb);
    }
}

void
NrNtnF1SplitManager::OnConnectionEstablished(uint64_t /*imsi*/,
                                             uint16_t /*cellId*/,
                                             uint16_t /*rnti*/)
{
    // Attach F1-U proxies right after RRC finishes creating DRBs (schedule slightly after initial
    // context setup completes as well)
    AttachNewBearers();
    Simulator::Schedule(MilliSeconds(5), &NrNtnF1SplitManager::AttachNewBearers, this);
}

void
NrNtnF1SplitManager::AttachNewBearers()
{
    if (!m_gnbDev || !m_gnbDev->GetRrc())
    {
        return;
    }
    Ptr<NrGnbRrc> rrc = m_gnbDev->GetRrc();
    // Iterate possible active RNTIs via UeMap attribute lookup or safe HasUeManager scan
    for (uint16_t rnti = 1; rnti <= 256; ++rnti)
    {
        if (!rrc->HasUeManager(rnti))
        {
            continue;
        }
        Ptr<NrUeManager> ueMgr = rrc->GetUeManager(rnti);
        if (!ueMgr)
        {
            continue;
        }
        for (const auto& [drbId, drbInfo] : ueMgr->GetDrbMap())
        {
            if (!drbInfo || !drbInfo->m_pdcp || !drbInfo->m_rlc)
            {
                continue;
            }
            const uint32_t key = (static_cast<uint32_t>(rnti) << 8) | drbId;
            if (m_f1uProxies.find(key) != m_f1uProxies.end())
            {
                continue;
            }
            Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();
            f1u->SetAttribute("DuDesiredBufferBytes", UintegerValue(m_duDesiredBufferBytes));
            f1u->SetAttribute("DddsReportInterval", TimeValue(m_dddsInterval));
            f1u->SetFixedOneWayDelay(m_fixedDelay);
            f1u->AttachToBearer(drbInfo->m_pdcp, drbInfo->m_rlc, m_delayCb);
            m_f1uProxies[key] = f1u;
        }
    }
}

Ptr<NrNtnF1CProxy>
NrNtnF1SplitManager::GetF1CProxy() const
{
    return m_f1cProxy;
}

std::vector<Ptr<NrNtnF1UProxy>>
NrNtnF1SplitManager::GetF1UProxies() const
{
    std::vector<Ptr<NrNtnF1UProxy>> out;
    out.reserve(m_f1uProxies.size());
    for (const auto& [key, proxy] : m_f1uProxies)
    {
        out.push_back(proxy);
    }
    return out;
}

} // namespace ns3
