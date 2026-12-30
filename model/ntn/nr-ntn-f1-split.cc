// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-f1-split.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-ntn-rlc-am.h"
#include "ns3/nr-pdcp-header.h"
#include "ns3/nr-radio-bearer-info.h"
#include "ns3/nr-rlc-am.h"
#include "ns3/nr-rrc-protocol-ideal.h"
#include "ns3/nr-rrc-protocol-real-gnb.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <set>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnF1Split");

namespace
{

/**
 * @brief Safely extract the PDCP sequence number from a DATA PDCP PDU.
 *
 * @param pdcpPdu Candidate PDCP PDU packet.
 * @param snFieldLength Configured PDCP SN length in bits (12 or 18).
 * @param snOut Extracted PDCP sequence number on success.
 * @return True if @p pdcpPdu starts with a valid DATA NrPdcpHeader.
 */
bool
TryExtractPdcpSn(Ptr<const Packet> pdcpPdu, uint8_t snFieldLength, uint32_t& snOut)
{
    if (!pdcpPdu || pdcpPdu->GetSize() < 2U)
    {
        return false;
    }
    uint8_t firstByte = 0;
    pdcpPdu->CopyData(&firstByte, 1);
    if ((firstByte & 0x80U) == 0)
    {
        return false;
    }
    const uint32_t minHdrBytes = ((snFieldLength >= 18) || ((firstByte & 0x40U) != 0)) ? 3U : 2U;
    if (pdcpPdu->GetSize() < minHdrBytes)
    {
        return false;
    }
    Ptr<Packet> copy = pdcpPdu->Copy();
    NrPdcpHeader hdr;
    hdr.SetSnFieldLength(snFieldLength);
    copy->RemoveHeader(hdr);
    snOut = hdr.GetSequenceNumber();
    return true;
}

/**
 * @brief Check whether an NrRlc entity implements AM RLC (legacy NrRlcAm or NrNtnRlcAm).
 *
 * @param rlc Candidate lower-layer RLC entity.
 * @return True if @p rlc is an NrRlcAm or NrNtnRlcAm instance.
 */
bool
IsAmRlcEntity(Ptr<NrRlc> rlc)
{
    return rlc &&
           (rlc->GetObject<NrRlcAm>() != nullptr || rlc->GetObject<NrNtnRlcAm>() != nullptr);
}

} // namespace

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
    m_disposed = true;
    CancelPendingDddsEvents();
    CancelPendingDuDeliveries();
    CancelPendingCuDeliveries();
    CancelPendingTxAckDeliveries();
    DetachFromBearer();
}

bool
NrNtnF1UProxy::IsCuPdcpAlive() const
{
    return m_cuPdcp && m_cuPdcp->GetNrRlcSapUser() != nullptr;
}

bool
NrNtnF1UProxy::IsDuRlcAlive() const
{
    return m_duRlc && m_duRlc->GetNrRlcSapProvider() != nullptr;
}

void
NrNtnF1UProxy::DetachFromBearer()
{
    const bool cuPdcpAlive = IsCuPdcpAlive();
    const bool duRlcAlive = IsDuRlcAlive();
    if (m_cuPdcp)
    {
        m_cuPdcp->SetNrRlcSapProvider((cuPdcpAlive && duRlcAlive) ? m_realDuRlcProvider : nullptr);
    }
    if (m_duRlc)
    {
        if (cuPdcpAlive && duRlcAlive)
        {
            m_duRlc->SetNrRlcSapUser(m_realCuPdcpUser);
        }
        else
        {
            m_duRlc->SetNrRlcSapUser(nullptr);
            if (duRlcAlive)
            {
                // Stop active RX reordering/reassembly timers and discard buffered RX PDUs on
                // the detached DU RLC without emitting a MAC BSR (3GPP TS 38.401 Sec. 8.2.1).
                m_duRlc->ReestablishRxSide();
            }
        }
    }
    m_cuPdcp = nullptr;
    m_duRlc = nullptr;
    m_realDuRlcProvider = nullptr;
    m_realCuPdcpUser = nullptr;
}

void
NrNtnF1UProxy::DoDispose()
{
    m_disposed = true;
    ++m_duBindingGeneration;
    CancelPendingDddsEvents();
    CancelPendingDuDeliveries();
    CancelPendingCuDeliveries();
    CancelPendingTxAckDeliveries();
    DetachFromBearer();
    m_cuPacingQueue.clear();
    m_cuQueuedBytes = 0;
    m_inFlightDlBytes = 0;
    Object::DoDispose();
}

bool
NrNtnF1UProxy::MatchesBearer(Ptr<NrPdcp> cuPdcp, Ptr<NrRlc> duRlc) const
{
    return (m_cuPdcp == cuPdcp) && (m_duRlc == duRlc);
}

void
NrNtnF1UProxy::AttachToBearer(Ptr<NrPdcp> cuPdcp,
                              Ptr<NrRlc> duRlc,
                              DelayProviderCallback delayCb)
{
    NS_ABORT_MSG_IF(!cuPdcp || !duRlc, "NrNtnF1UProxy requires non-null NrPdcp and NrRlc");
    if (m_disposed || !cuPdcp->GetNrRlcSapUser() || !duRlc->GetNrRlcSapProvider())
    {
        return;
    }
    const bool duChanged = (m_duRlc && m_duRlc != duRlc);
    const bool cuChanged = (m_cuPdcp && m_cuPdcp != cuPdcp);
    if (duChanged || cuChanged)
    {
        CancelPendingDuDeliveries();
        CancelPendingDddsEvents();
        m_inFlightDlBytes = 0;
    }
    if (duChanged)
    {
        const bool oldDuAlive = IsDuRlcAlive();
        m_duRlc->SetNrRlcSapUser(nullptr);
        if (oldDuAlive)
        {
            m_duRlc->ReestablishRxSide();
        }
    }
    if (cuChanged)
    {
        CancelPendingCuDeliveries();
        CancelPendingTxAckDeliveries();
        m_cuPacingQueue.clear();
        m_cuQueuedBytes = 0;
        m_cuPdcp->SetNrRlcSapProvider(nullptr);
    }
    if (duChanged || cuChanged || !m_duRlc || !m_cuPdcp)
    {
        ++m_duBindingGeneration;
    }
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

    // F1-U strictly carries DRBs (3GPP TS 38.401 / TS 38.425): ensure CU AM PDCP retains
    // unconfirmed TX SDUs for lossless DU-switch recovery even when DiscardTimer == 0.
    if (!m_cuPdcp->IsAmDrb() && IsAmRlcEntity(m_duRlc))
    {
        m_cuPdcp->SetAmDrb(true);
    }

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
    if (m_disposed || !params.pdcpPdu || !IsDuRlcAlive())
    {
        return;
    }
    const uint32_t pktSize = params.pdcpPdu->GetSize();
    ++m_stats.dlPackets;
    m_stats.dlBytes += pktSize;

    if (m_enableDddsFlowControl &&
        (!m_cuPacingQueue.empty() || (m_inFlightDlBytes + pktSize > m_duDesiredBufferBytes)))
    {
        ++m_stats.dddsStallEvents;
        m_cuPacingQueue.push_back(params);
        m_cuQueuedBytes += pktSize;
        if (!m_dddsEvent.IsPending() && m_dddsReportInterval > Time(0) &&
            (m_inFlightDlBytes > m_pendingDddsCreditBytes ||
             (m_inFlightDlBytes == 0 && m_pendingFlushEvents.empty())))
        {
            ScheduleNextDdds();
        }
        return;
    }

    const Time d = GetCurrentOneWayDelay();
    m_stats.lastOneWayDelay = d;
    m_inFlightDlBytes += pktSize;
    ScheduleDeliverToDuRlc(d, params);

    if (m_enableDddsFlowControl && !m_dddsEvent.IsPending() && m_dddsReportInterval > Time(0) &&
        m_inFlightDlBytes > m_pendingDddsCreditBytes)
    {
        ScheduleNextDdds();
    }
}

void
NrNtnF1UProxy::ScheduleDeliverToDuRlc(Time delay, TransmitPdcpPduParameters params)
{
    const uint64_t deliveryId = ++m_nextDeliveryId;
    const uint64_t duBindingGeneration = m_duBindingGeneration;
    EventId ev = Simulator::Schedule(delay,
                                     &NrNtnF1UProxy::DeliverToDuRlc,
                                     this,
                                     params,
                                     duBindingGeneration,
                                     deliveryId);
    m_pendingDuDeliveries.emplace(deliveryId, PendingDuDelivery{ev, std::move(params)});
}

void
NrNtnF1UProxy::DeliverToDuRlc(TransmitPdcpPduParameters params,
                              uint64_t duBindingGeneration,
                              uint64_t deliveryId)
{
    m_pendingDuDeliveries.erase(deliveryId);
    if (m_disposed || duBindingGeneration != m_duBindingGeneration || !IsDuRlcAlive())
    {
        return;
    }
    if (!m_enableDddsFlowControl && params.pdcpPdu)
    {
        const uint32_t sz = params.pdcpPdu->GetSize();
        m_inFlightDlBytes = (m_inFlightDlBytes > sz) ? (m_inFlightDlBytes - sz) : 0;
    }
    m_duRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(params);
}

void
NrNtnF1UProxy::ReceivePdcpPdu(Ptr<Packet> p)
{
    if (m_disposed || !p || !m_realCuPdcpUser || !IsCuPdcpAlive())
    {
        return;
    }
    ++m_stats.ulPackets;
    m_stats.ulBytes += p->GetSize();
    const Time d = GetCurrentOneWayDelay();
    m_stats.lastOneWayDelay = d;
    ScheduleDeliverToCuPdcp(d, p);
}

void
NrNtnF1UProxy::NotifyTxPduDelivered(Ptr<const Packet> pdcpPdu)
{
    if (m_disposed || !pdcpPdu || !m_realCuPdcpUser || !IsCuPdcpAlive())
    {
        return;
    }
    const Time d = GetCurrentOneWayDelay();
    ScheduleDeliverTxPduDeliveredToCuPdcp(d, pdcpPdu->Copy());
}

void
NrNtnF1UProxy::ScheduleDeliverToCuPdcp(Time delay, Ptr<Packet> p)
{
    const uint64_t deliveryId = ++m_nextCuDeliveryId;
    EventId ev = Simulator::Schedule(delay, &NrNtnF1UProxy::DeliverToCuPdcp, this, p, deliveryId);
    m_pendingCuDeliveries.emplace(deliveryId, ev);
}

void
NrNtnF1UProxy::DeliverToCuPdcp(Ptr<Packet> p, uint64_t deliveryId)
{
    m_pendingCuDeliveries.erase(deliveryId);
    if (!m_disposed && m_realCuPdcpUser && IsCuPdcpAlive())
    {
        m_cuPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(p);
    }
}

void
NrNtnF1UProxy::ScheduleDeliverTxPduDeliveredToCuPdcp(Time delay, Ptr<const Packet> pdcpPdu)
{
    const uint64_t deliveryId = ++m_nextTxAckDeliveryId;
    EventId ev = Simulator::Schedule(delay,
                                     &NrNtnF1UProxy::DeliverTxPduDeliveredToCuPdcp,
                                     this,
                                     pdcpPdu,
                                     deliveryId);
    m_pendingTxAckDeliveries.emplace(deliveryId, ev);
}

void
NrNtnF1UProxy::DeliverTxPduDeliveredToCuPdcp(Ptr<const Packet> pdcpPdu, uint64_t deliveryId)
{
    m_pendingTxAckDeliveries.erase(deliveryId);
    if (!m_disposed && m_realCuPdcpUser && pdcpPdu && IsCuPdcpAlive())
    {
        m_cuPdcp->GetNrRlcSapUser()->NotifyTxPduDelivered(pdcpPdu);
    }
}

void
NrNtnF1UProxy::ScheduleDddsFlush(Time delay, uint32_t drainedBytes)
{
    const uint64_t flushId = ++m_nextFlushId;
    m_pendingDddsCreditBytes += drainedBytes;
    EventId ev = Simulator::Schedule(delay,
                                     &NrNtnF1UProxy::OnDddsFlushEvent,
                                     this,
                                     flushId,
                                     drainedBytes);
    m_pendingFlushEvents.emplace(flushId, ev);
}

void
NrNtnF1UProxy::OnDddsFlushEvent(uint64_t flushId, uint32_t drainedBytes)
{
    m_pendingFlushEvents.erase(flushId);
    if (m_disposed)
    {
        return;
    }
    m_pendingDddsCreditBytes = (m_pendingDddsCreditBytes > drainedBytes)
                                   ? (m_pendingDddsCreditBytes - drainedBytes)
                                   : 0;
    m_inFlightDlBytes =
        (m_inFlightDlBytes > drainedBytes) ? (m_inFlightDlBytes - drainedBytes) : 0;
    FlushCuPacingQueue();
}

std::vector<NrRlcSapProvider::TransmitPdcpPduParameters>
NrNtnF1UProxy::CancelPendingDuDeliveries()
{
    std::vector<TransmitPdcpPduParameters> salvaged;
    auto pending = std::move(m_pendingDuDeliveries);
    m_pendingDuDeliveries.clear();
    salvaged.reserve(pending.size());
    for (auto& [id, entry] : pending)
    {
        if (entry.event.IsPending())
        {
            Simulator::Cancel(entry.event);
            if (entry.params.pdcpPdu)
            {
                salvaged.push_back(std::move(entry.params));
            }
        }
    }
    return salvaged;
}

void
NrNtnF1UProxy::CancelPendingDddsEvents()
{
    if (m_dddsEvent.IsPending())
    {
        Simulator::Cancel(m_dddsEvent);
    }
    auto pendingFlushes = std::move(m_pendingFlushEvents);
    m_pendingFlushEvents.clear();
    m_pendingDddsCreditBytes = 0;
    for (auto& [id, ev] : pendingFlushes)
    {
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
}

void
NrNtnF1UProxy::CancelPendingCuDeliveries()
{
    auto pending = std::move(m_pendingCuDeliveries);
    m_pendingCuDeliveries.clear();
    for (auto& [id, ev] : pending)
    {
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
}

void
NrNtnF1UProxy::CancelPendingTxAckDeliveries()
{
    auto pending = std::move(m_pendingTxAckDeliveries);
    m_pendingTxAckDeliveries.clear();
    for (auto& [id, ev] : pending)
    {
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
}

void
NrNtnF1UProxy::ScheduleNextDdds()
{
    if (m_disposed)
    {
        return;
    }
    m_dddsEvent = Simulator::Schedule(m_dddsReportInterval, &NrNtnF1UProxy::SendDddsFeedback, this);
}

void
NrNtnF1UProxy::SendDddsFeedback()
{
    if (m_disposed || !m_enableDddsFlowControl || !IsDuRlcAlive())
    {
        return;
    }
    const uint32_t uncreditedInFlightBytes =
        (m_inFlightDlBytes > m_pendingDddsCreditBytes)
            ? (m_inFlightDlBytes - m_pendingDddsCreditBytes)
            : 0;
    if (uncreditedInFlightBytes == 0)
    {
        if (m_inFlightDlBytes == 0 && !m_cuPacingQueue.empty() && m_pendingFlushEvents.empty())
        {
            ++m_stats.dddsReportsSent;
            const Time feedbackDelay = GetCurrentOneWayDelay();
            ScheduleDddsFlush(feedbackDelay, 0);
        }
        return;
    }
    ++m_stats.dddsReportsSent;
    // Model TS 38.425 DDDS credit generation at DU; CU applies the credit upon arrival at
    // t + feedbackDelay in OnDddsFlushEvent.
    const uint32_t drained = std::min(uncreditedInFlightBytes, m_duDrainBytesPerReport);

    const Time feedbackDelay = GetCurrentOneWayDelay();
    ScheduleDddsFlush(feedbackDelay, drained);

    if (m_inFlightDlBytes > m_pendingDddsCreditBytes && m_dddsReportInterval > Time(0))
    {
        ScheduleNextDdds();
    }
}

void
NrNtnF1UProxy::FlushCuPacingQueue()
{
    if (m_disposed || !IsDuRlcAlive())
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
        ScheduleDeliverToDuRlc(d, item);
    }

    if (m_enableDddsFlowControl && !m_dddsEvent.IsPending() && m_dddsReportInterval > Time(0) &&
        m_inFlightDlBytes > m_pendingDddsCreditBytes)
    {
        ScheduleNextDdds();
    }
}

void
NrNtnF1UProxy::SwitchDuBearer(Ptr<NrRlc> newDuRlc,
                              DelayProviderCallback newDelayCb,
                              uint16_t rnti,
                              uint8_t lcid)
{
    NS_ABORT_MSG_IF(!newDuRlc, "SwitchDuBearer requires non-null target satellite DU RLC");
    if (m_disposed || !newDuRlc->GetNrRlcSapProvider())
    {
        return;
    }
    NS_LOG_INFO("Intra-CU Inter-DU Handover at " << Simulator::Now()
                                                 << " preserving CU PDCP SNs");

    // Cancel stale source-DU deliveries (salvaging in-flight CU -> DU PDCP PDUs) and DDDS
    // feedback events before detaching the previous DU RLC and binding the target DU.
    ++m_duBindingGeneration;
    auto salvagedInFlight = CancelPendingDuDeliveries();
    CancelPendingDddsEvents();

    if (m_duRlc && m_duRlc != newDuRlc)
    {
        const bool oldDuAlive = IsDuRlcAlive();
        m_duRlc->SetNrRlcSapUser(nullptr);
        if (oldDuAlive)
        {
            // Stop active source-DU RX reordering/reassembly timers and clear buffered RX state
            // on inter-DU switch while avoiding BSR emission on a potentially released DU MAC
            // (3GPP TS 38.401 Sec. 8.2.1 / TS 38.425 Sec. 5.4).
            m_duRlc->ReestablishRxSide();
        }
    }

    m_duRlc = newDuRlc;
    m_realDuRlcProvider = m_duRlc->GetNrRlcSapProvider();
    m_duRlc->SetNrRlcSapUser(this);
    if (m_cuPdcp && !m_cuPdcp->IsAmDrb() && IsAmRlcEntity(m_duRlc))
    {
        m_cuPdcp->SetAmDrb(true);
    }
    if (!newDelayCb.IsNull())
    {
        m_delayCb = newDelayCb;
    }
    ++m_stats.duSwitchCount;

    // Reset DU in-flight accounting for the fresh target DU buffer.
    m_inFlightDlBytes = 0;

    // Retarget salvaged in-flight PDUs and existing CU pacing queue entries, then merge with
    // buffered unacknowledged TX SDUs from CU NrPdcp without resetting PDCP SNs, duplicating
    // queued entries, or forwarding stale SNs outside the half-modulus PDCP window.
    std::deque<TransmitPdcpPduParameters> existingQueue;
    existingQueue.swap(m_cuPacingQueue);
    m_cuQueuedBytes = 0;

    const uint8_t snFieldLength = m_cuPdcp ? m_cuPdcp->GetSnFieldLength() : 12U;
    const uint32_t snMod = (snFieldLength >= 18) ? 262144U : 4096U;
    const uint32_t halfMod = snMod / 2U;
    const uint32_t txNextSn = m_cuPdcp ? m_cuPdcp->GetStatus().txSn : 0U;

    auto computeAge = [txNextSn, snMod](uint32_t sn) -> uint32_t {
        const uint32_t distBehind = (txNextSn + snMod - (sn % snMod)) % snMod;
        return (distBehind == 0) ? snMod : distBehind;
    };

    struct QueuedEntry
    {
        uint32_t ageFromTxNext;
        TransmitPdcpPduParameters params;
    };

    std::vector<QueuedEntry> mergedWithSn;
    std::vector<TransmitPdcpPduParameters> fallbackWithoutSn;
    std::set<uint32_t> queuedSns;

    for (auto& salvaged : salvagedInFlight)
    {
        if (!salvaged.pdcpPdu)
        {
            continue;
        }
        salvaged.rnti = rnti;
        salvaged.lcid = lcid;

        uint32_t sn = 0;
        if (m_cuPdcp && TryExtractPdcpSn(salvaged.pdcpPdu, snFieldLength, sn))
        {
            const uint32_t age = computeAge(sn);
            if (age <= halfMod && queuedSns.insert(sn).second)
            {
                mergedWithSn.push_back(QueuedEntry{age, std::move(salvaged)});
                ++m_stats.forwardedTxSduCount;
            }
        }
        else
        {
            fallbackWithoutSn.push_back(std::move(salvaged));
            ++m_stats.forwardedTxSduCount;
        }
    }

    for (auto& queued : existingQueue)
    {
        if (!queued.pdcpPdu)
        {
            continue;
        }
        queued.rnti = rnti;
        queued.lcid = lcid;

        uint32_t sn = 0;
        if (m_cuPdcp && TryExtractPdcpSn(queued.pdcpPdu, snFieldLength, sn))
        {
            const uint32_t age = computeAge(sn);
            if (age <= halfMod && queuedSns.insert(sn).second)
            {
                mergedWithSn.push_back(QueuedEntry{age, std::move(queued)});
            }
        }
        else
        {
            fallbackWithoutSn.push_back(std::move(queued));
        }
    }

    if (m_cuPdcp)
    {
        auto bufferedPdus = m_cuPdcp->GetBufferedTxPdus();
        for (const auto& entry : bufferedPdus)
        {
            if (!entry.pdcpPdu)
            {
                continue;
            }
            const uint32_t sn = entry.sn % snMod;
            const uint32_t age = computeAge(sn);
            if (age > halfMod)
            {
                continue;
            }
            if (!queuedSns.insert(sn).second)
            {
                continue;
            }
            TransmitPdcpPduParameters fwdParams;
            fwdParams.pdcpPdu = entry.pdcpPdu;
            fwdParams.rnti = rnti;
            fwdParams.lcid = lcid;
            mergedWithSn.push_back(QueuedEntry{age, std::move(fwdParams)});
            ++m_stats.forwardedTxSduCount;
        }
    }

    // Order oldest-first (ascending PDCP SN order, safe across SN modulus wrap-around).
    std::stable_sort(mergedWithSn.begin(),
                     mergedWithSn.end(),
                     [](const QueuedEntry& a, const QueuedEntry& b) {
                         return a.ageFromTxNext > b.ageFromTxNext;
                     });

    for (auto& item : mergedWithSn)
    {
        m_cuQueuedBytes += item.params.pdcpPdu->GetSize();
        m_cuPacingQueue.push_back(std::move(item.params));
    }
    for (auto& item : fallbackWithoutSn)
    {
        m_cuQueuedBytes += item.pdcpPdu->GetSize();
        m_cuPacingQueue.push_back(std::move(item));
    }

    FlushCuPacingQueue();

    if (m_enableDddsFlowControl && !m_dddsEvent.IsPending() && m_dddsReportInterval > Time(0) &&
        (m_inFlightDlBytes > 0 || !m_cuPacingQueue.empty()))
    {
        ScheduleNextDdds();
    }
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

NrNtnF1CProxy::~NrNtnF1CProxy()
{
    m_disposed = true;
    CancelAllPendingEvents();
    DetachFromRrc();
}

bool
NrNtnF1CProxy::IsRrcAlive() const
{
    return m_rrc && m_rrc->GetNrGnbRrcSapProvider() != nullptr &&
           ((m_realProto && m_realProto->GetNrGnbRrcSapUser() != nullptr) ||
            (m_idealProto && m_idealProto->GetNrGnbRrcSapUser() != nullptr));
}

void
NrNtnF1CProxy::DetachFromRrc()
{
    const bool rrcAlive = (m_rrc && m_rrc->GetNrGnbRrcSapProvider() != nullptr);
    const bool realProtoAlive = (m_realProto && m_realProto->GetNrGnbRrcSapUser() != nullptr);
    const bool idealProtoAlive = (m_idealProto && m_idealProto->GetNrGnbRrcSapUser() != nullptr);
    const bool protoAlive = realProtoAlive || idealProtoAlive;

    if (m_rrc && m_rrc->GetNrGnbRrcSapUser() == this)
    {
        m_rrc->SetNrGnbRrcSapUser((rrcAlive && protoAlive) ? m_realUser : nullptr);
    }
    if (m_realProto && m_realProto->GetNrGnbRrcSapProvider() == this)
    {
        m_realProto->SetNrGnbRrcSapProvider((realProtoAlive && rrcAlive) ? m_realProvider
                                                                         : nullptr);
    }
    if (m_idealProto && m_idealProto->GetNrGnbRrcSapProvider() == this)
    {
        m_idealProto->SetNrGnbRrcSapProvider((idealProtoAlive && rrcAlive) ? m_realProvider
                                                                           : nullptr);
    }

    m_rrc = nullptr;
    m_realProto = nullptr;
    m_idealProto = nullptr;
    m_realProvider = nullptr;
    m_realUser = nullptr;
}

void
NrNtnF1CProxy::DoDispose()
{
    m_disposed = true;
    CancelAllPendingEvents();
    DetachFromRrc();
    Object::DoDispose();
}

void
NrNtnF1CProxy::CancelEvent(uint64_t eventId)
{
    auto it = m_pendingEvents.find(eventId);
    if (it != m_pendingEvents.end())
    {
        EventId ev = it->second;
        m_pendingEvents.erase(it);
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
}

void
NrNtnF1CProxy::CancelAllPendingEvents()
{
    auto pending = std::move(m_pendingEvents);
    m_pendingEvents.clear();
    m_ueDlState.clear();
    m_pendingUlEventsByRnti.clear();
    m_lastUlDeliveryTime.clear();
    m_releasedRntis.clear();
    for (auto& [id, ev] : pending)
    {
        if (ev.IsPending())
        {
            Simulator::Cancel(ev);
        }
    }
}

void
NrNtnF1CProxy::CancelUePendingNonReleaseDlEvents(UeDlContextState& state)
{
    auto nonReleaseIds = std::move(state.pendingNonReleaseEventIds);
    state.pendingNonReleaseEventIds.clear();
    for (uint64_t eventId : nonReleaseIds)
    {
        CancelEvent(eventId);
    }
}

void
NrNtnF1CProxy::CancelUeAllPendingDlEvents(UeDlContextState& state)
{
    CancelUePendingNonReleaseDlEvents(state);
    auto releaseIds = std::move(state.pendingReleaseEventIds);
    state.pendingReleaseEventIds.clear();
    for (uint64_t eventId : releaseIds)
    {
        CancelEvent(eventId);
    }
    if (state.removePending)
    {
        const uint64_t removeId = state.removeEventId;
        state.removePending = false;
        state.removeEventId = 0;
        CancelEvent(removeId);
    }
}

void
NrNtnF1CProxy::CancelUePendingUlEvents(uint16_t rnti)
{
    auto it = m_pendingUlEventsByRnti.find(rnti);
    if (it != m_pendingUlEventsByRnti.end())
    {
        auto ulIds = std::move(it->second);
        m_pendingUlEventsByRnti.erase(it);
        for (uint64_t eventId : ulIds)
        {
            CancelEvent(eventId);
        }
    }
    m_lastUlDeliveryTime.erase(rnti);
}

void
NrNtnF1CProxy::ScheduleUlTransfer(uint16_t rnti,
                                  bool requiresActiveContext,
                                  std::function<void(NrGnbRrcSapProvider*)> fn)
{
    if (m_disposed || !m_realProvider || !IsRrcAlive())
    {
        return;
    }
    if (requiresActiveContext && m_releasedRntis.find(rnti) != m_releasedRntis.end())
    {
        NS_LOG_WARN("NrNtnF1CProxy: dropping UL RRC message for RNTI "
                    << rnti << " because CU UE context has already been removed");
        return;
    }
    ++m_ulCount;
    const Time now = Simulator::Now();
    const Time d = QueryDelay();
    Time deliveryTime = now + d;
    auto& lastUl = m_lastUlDeliveryTime[rnti];
    if (deliveryTime < lastUl)
    {
        deliveryTime = lastUl;
    }
    lastUl = deliveryTime;
    const Time scheduleDelay = deliveryTime - now;

    const uint64_t eventId = ++m_nextEventId;
    EventId ev = Simulator::Schedule(scheduleDelay,
                                     &NrNtnF1CProxy::ExecuteUlTransfer,
                                     this,
                                     rnti,
                                     eventId,
                                     std::move(fn));
    m_pendingEvents.emplace(eventId, ev);
    m_pendingUlEventsByRnti[rnti].insert(eventId);
}

void
NrNtnF1CProxy::ExecuteUlTransfer(uint16_t rnti,
                                 uint64_t eventId,
                                 std::function<void(NrGnbRrcSapProvider*)> fn)
{
    m_pendingEvents.erase(eventId);
    auto ulIt = m_pendingUlEventsByRnti.find(rnti);
    if (ulIt != m_pendingUlEventsByRnti.end())
    {
        ulIt->second.erase(eventId);
        if (ulIt->second.empty())
        {
            m_pendingUlEventsByRnti.erase(ulIt);
        }
    }
    if (m_disposed || !m_realProvider || !IsRrcAlive())
    {
        return;
    }
    fn(m_realProvider);
}

void
NrNtnF1CProxy::ExecuteCellDlTransfer(uint64_t eventId, std::function<void(NrGnbRrcSapUser*)> fn)
{
    m_pendingEvents.erase(eventId);
    if (m_disposed || !m_realUser || !IsRrcAlive())
    {
        return;
    }
    fn(m_realUser);
}

void
NrNtnF1CProxy::ScheduleUeDlTransfer(uint16_t rnti,
                                    bool isRelease,
                                    std::function<void(NrGnbRrcSapUser*)> fn,
                                    bool cancelPendingNonRelease)
{
    if (m_disposed || !m_realUser || !IsRrcAlive())
    {
        return;
    }
    if (m_releasedRntis.find(rnti) != m_releasedRntis.end())
    {
        NS_LOG_WARN("NrNtnF1CProxy: dropping DL RRC message for RNTI "
                    << rnti << " because UE context release is already pending or completed");
        return;
    }
    auto& state = m_ueDlState[rnti];
    if (cancelPendingNonRelease)
    {
        CancelUePendingNonReleaseDlEvents(state);
        state.lastDlDeliveryTime =
            state.pendingReleaseEventIds.empty() ? Seconds(0) : state.lastReleaseDeliveryTime;
    }

    ++m_dlCount;
    const Time now = Simulator::Now();
    const Time d = QueryDelay();
    Time deliveryTime = now + d;
    if (deliveryTime < state.lastDlDeliveryTime)
    {
        deliveryTime = state.lastDlDeliveryTime;
    }
    state.lastDlDeliveryTime = deliveryTime;
    if (isRelease && deliveryTime > state.lastReleaseDeliveryTime)
    {
        state.lastReleaseDeliveryTime = deliveryTime;
    }
    const Time scheduleDelay = deliveryTime - now;

    const uint64_t eventId = ++m_nextEventId;
    if (isRelease)
    {
        state.pendingReleaseEventIds.insert(eventId);
    }
    else
    {
        state.pendingNonReleaseEventIds.insert(eventId);
    }

    EventId ev = Simulator::Schedule(scheduleDelay,
                                     &NrNtnF1CProxy::ExecuteUeDlTransfer,
                                     this,
                                     rnti,
                                     eventId,
                                     isRelease,
                                     std::move(fn));
    m_pendingEvents.emplace(eventId, ev);
}

void
NrNtnF1CProxy::ExecuteUeDlTransfer(uint16_t rnti,
                                   uint64_t eventId,
                                   bool isRelease,
                                   std::function<void(NrGnbRrcSapUser*)> fn)
{
    m_pendingEvents.erase(eventId);
    auto stateIt = m_ueDlState.find(rnti);
    if (stateIt != m_ueDlState.end())
    {
        if (isRelease)
        {
            stateIt->second.pendingReleaseEventIds.erase(eventId);
        }
        else
        {
            stateIt->second.pendingNonReleaseEventIds.erase(eventId);
        }
    }
    if (m_disposed || !m_realUser || !IsRrcAlive())
    {
        return;
    }
    fn(m_realUser);
}

void
NrNtnF1CProxy::ExecuteRemoveUe(uint16_t rnti, uint64_t eventId)
{
    m_pendingEvents.erase(eventId);
    auto stateIt = m_ueDlState.find(rnti);
    if (stateIt == m_ueDlState.end() || !stateIt->second.removePending ||
        stateIt->second.removeEventId != eventId)
    {
        return;
    }
    m_ueDlState.erase(stateIt);
    if (m_disposed || !m_realUser || !IsRrcAlive())
    {
        return;
    }
    m_realUser->RemoveUe(rnti);
}

bool
NrNtnF1CProxy::Install(Ptr<NrGnbNetDevice> gnbDev, DelayProviderCallback delayCb)
{
    if (m_disposed || !gnbDev || !gnbDev->GetRrc())
    {
        return false;
    }

    if (m_rrc || m_realProto || m_idealProto)
    {
        CancelAllPendingEvents();
        DetachFromRrc();
    }

    if (!delayCb.IsNull())
    {
        m_delayCb = delayCb;
    }

    Ptr<NrGnbRrc> rrc = gnbDev->GetRrc();
    NrGnbRrcSapProvider* realProvider = rrc->GetNrGnbRrcSapProvider();
    NrGnbRrcSapUser* realUser = rrc->GetNrGnbRrcSapUser();
    if (realProvider == nullptr || realUser == nullptr)
    {
        return false;
    }

    if (auto realProto = rrc->GetObject<nr::NrGnbRrcProtocolReal>())
    {
        if (realProto->GetNrGnbRrcSapUser() == nullptr)
        {
            return false;
        }
        m_rrc = rrc;
        m_realProto = realProto;
        m_realProvider = realProvider;
        m_realUser = realUser;
        realProto->SetNrGnbRrcSapProvider(this);
        rrc->SetNrGnbRrcSapUser(this);
        return true;
    }
    if (auto idealProto = rrc->GetObject<NrGnbRrcProtocolIdeal>())
    {
        if (idealProto->GetNrGnbRrcSapUser() == nullptr)
        {
            return false;
        }
        m_rrc = rrc;
        m_idealProto = idealProto;
        m_realProvider = realProvider;
        m_realUser = realUser;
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
    if (!m_disposed && m_realProvider && IsRrcAlive())
    {
        m_realProvider->CompleteSetupUe(rnti, params);
    }
}

void
NrNtnF1CProxy::RecvRrcConnectionRequest(uint16_t rnti, RrcConnectionRequest msg)
{
    ScheduleUlTransfer(rnti, true, [rnti, msg](NrGnbRrcSapProvider* target) {
        target->RecvRrcConnectionRequest(rnti, msg);
    });
}

void
NrNtnF1CProxy::RecvRrcConnectionSetupCompleted(uint16_t rnti, RrcConnectionSetupCompleted msg)
{
    ScheduleUlTransfer(rnti, true, [rnti, msg](NrGnbRrcSapProvider* target) {
        target->RecvRrcConnectionSetupCompleted(rnti, msg);
    });
}

void
NrNtnF1CProxy::RecvRrcConnectionReconfigurationCompleted(
    uint16_t rnti,
    RrcConnectionReconfigurationCompleted msg)
{
    ScheduleUlTransfer(rnti, true, [rnti, msg](NrGnbRrcSapProvider* target) {
        target->RecvRrcConnectionReconfigurationCompleted(rnti, msg);
    });
}

void
NrNtnF1CProxy::RecvRrcConnectionReestablishmentRequest(uint16_t rnti,
                                                       RrcConnectionReestablishmentRequest msg)
{
    ScheduleUlTransfer(rnti, true, [rnti, msg](NrGnbRrcSapProvider* target) {
        target->RecvRrcConnectionReestablishmentRequest(rnti, msg);
    });
}

void
NrNtnF1CProxy::RecvRrcConnectionReestablishmentComplete(uint16_t rnti,
                                                        RrcConnectionReestablishmentComplete msg)
{
    ScheduleUlTransfer(rnti, true, [rnti, msg](NrGnbRrcSapProvider* target) {
        target->RecvRrcConnectionReestablishmentComplete(rnti, msg);
    });
}

void
NrNtnF1CProxy::RecvMeasurementReport(uint16_t rnti, MeasurementReport msg)
{
    ScheduleUlTransfer(rnti, true, [rnti, msg](NrGnbRrcSapProvider* target) {
        target->RecvMeasurementReport(rnti, msg);
    });
}

void
NrNtnF1CProxy::RecvIdealUeContextRemoveRequest(uint16_t rnti)
{
    ScheduleUlTransfer(rnti, false, [rnti](NrGnbRrcSapProvider* target) {
        target->RecvIdealUeContextRemoveRequest(rnti);
    });
}

void
NrNtnF1CProxy::RecvIdealBwpSwitchIndication(uint16_t rnti, uint8_t bwpId)
{
    ScheduleUlTransfer(rnti, true, [rnti, bwpId](NrGnbRrcSapProvider* target) {
        target->RecvIdealBwpSwitchIndication(rnti, bwpId);
    });
}

// --- DL RRC MESSAGE TRANSFER (CU -> DU) ---

void
NrNtnF1CProxy::SetupUe(uint16_t rnti, SetupUeParameters params)
{
    if (m_disposed || !m_realUser || !IsRrcAlive())
    {
        return;
    }

    // Re-open this RNTI for the newly allocated UE context and cancel any stale in-flight UL
    // transfers (including a previous UE's delayed RecvIdealUeContextRemoveRequest) before
    // binding the new context (3GPP TS 38.473 Sec. 8.3.3).
    m_releasedRntis.erase(rnti);
    CancelUePendingUlEvents(rnti);

    bool flushOldRemove = false;
    auto stateIt = m_ueDlState.find(rnti);
    if (stateIt != m_ueDlState.end())
    {
        flushOldRemove = stateIt->second.removePending;
        CancelUeAllPendingDlEvents(stateIt->second);
        m_ueDlState.erase(stateIt);
    }

    if (flushOldRemove)
    {
        // Same RNTI was reallocated before the previous UE's delayed F1-C UE CONTEXT RELEASE
        // COMMAND reached the DU; tear down the stale DU context before binding the new UE.
        m_realUser->RemoveUe(rnti);
    }

    // Synchronous UE context setup so DU has SRB SAP bindings before DL RRC arrives
    m_realUser->SetupUe(rnti, params);
}

void
NrNtnF1CProxy::RemoveUe(uint16_t rnti)
{
    if (m_disposed || !m_realUser || !IsRrcAlive())
    {
        return;
    }

    // CU NrGnbRrc::RemoveUe() has already erased m_ueMap[rnti] synchronously; mark this RNTI
    // released and cancel all in-flight UL F1-C transfers so none fire into a removed
    // NrUeManager at t + d.
    m_releasedRntis.insert(rnti);
    CancelUePendingUlEvents(rnti);

    auto& state = m_ueDlState[rnti];
    if (state.removePending)
    {
        NS_LOG_WARN("NrNtnF1CProxy::RemoveUe: removal already pending for RNTI " << rnti);
        return;
    }

    // Cancel in-flight non-release DL RRC messages whose SRB0/SRB1 bearers CU has already torn
    // down, while preserving any in-flight RRCRelease ahead of UE CONTEXT RELEASE COMMAND
    // (3GPP TS 38.473 Sec. 8.3.3 and Sec. 8.4.1).
    CancelUePendingNonReleaseDlEvents(state);

    ++m_dlCount;
    const Time now = Simulator::Now();
    const Time d = QueryDelay();
    Time deliveryTime = now + d;
    if (!state.pendingReleaseEventIds.empty() && deliveryTime < state.lastReleaseDeliveryTime)
    {
        deliveryTime = state.lastReleaseDeliveryTime;
    }
    state.lastDlDeliveryTime = deliveryTime;
    state.removePending = true;
    const Time scheduleDelay = deliveryTime - now;

    const uint64_t eventId = ++m_nextEventId;
    state.removeEventId = eventId;
    EventId ev = Simulator::Schedule(scheduleDelay,
                                     &NrNtnF1CProxy::ExecuteRemoveUe,
                                     this,
                                     rnti,
                                     eventId);
    m_pendingEvents.emplace(eventId, ev);
}

void
NrNtnF1CProxy::SendSystemInformation(uint16_t cellId, SystemInformation msg)
{
    if (m_disposed || !m_realUser || !IsRrcAlive())
    {
        return;
    }
    ++m_dlCount;
    const Time d = QueryDelay();
    const uint64_t eventId = ++m_nextEventId;
    EventId ev = Simulator::Schedule(d,
                                     &NrNtnF1CProxy::ExecuteCellDlTransfer,
                                     this,
                                     eventId,
                                     [cellId, msg](NrGnbRrcSapUser* target) {
                                         target->SendSystemInformation(cellId, msg);
                                     });
    m_pendingEvents.emplace(eventId, ev);
}

void
NrNtnF1CProxy::SendRrcConnectionSetup(uint16_t rnti, RrcConnectionSetup msg)
{
    // 3GPP TS 38.331 Sec. 5.3.3.4 / TS 38.473 Sec. 8.4.1: when a UE reconnects on an existing
    // C-RNTI via ResetContextForFreshConnection(), CU re-establishes SRB1 PDCP/RLC-AM in-place
    // without RemoveUe()/SetupUe() before sending RRCSetup on SRB0. Cancel pending non-release
    // DL RRC events so an aborted Handover Command or reconfiguration cannot deliver ahead of
    // RRCSetup and poison the freshly reset SRB1 at SN=0.
    ScheduleUeDlTransfer(
        rnti,
        false,
        [rnti, msg](NrGnbRrcSapUser* target) { target->SendRrcConnectionSetup(rnti, msg); },
        true);
}

void
NrNtnF1CProxy::SendRrcConnectionReconfiguration(uint16_t rnti, RrcConnectionReconfiguration msg)
{
    ScheduleUeDlTransfer(rnti, false, [rnti, msg](NrGnbRrcSapUser* target) {
        target->SendRrcConnectionReconfiguration(rnti, msg);
    });
}

void
NrNtnF1CProxy::SendRrcConnectionReestablishment(uint16_t rnti, RrcConnectionReestablishment msg)
{
    ScheduleUeDlTransfer(rnti, false, [rnti, msg](NrGnbRrcSapUser* target) {
        target->SendRrcConnectionReestablishment(rnti, msg);
    });
}

void
NrNtnF1CProxy::SendRrcConnectionReestablishmentReject(uint16_t rnti,
                                                      RrcConnectionReestablishmentReject msg)
{
    ScheduleUeDlTransfer(rnti, false, [rnti, msg](NrGnbRrcSapUser* target) {
        target->SendRrcConnectionReestablishmentReject(rnti, msg);
    });
}

void
NrNtnF1CProxy::SendRrcConnectionRelease(uint16_t rnti, RrcConnectionRelease msg)
{
    ScheduleUeDlTransfer(rnti, true, [rnti, msg](NrGnbRrcSapUser* target) {
        target->SendRrcConnectionRelease(rnti, msg);
    });
}

void
NrNtnF1CProxy::SendRrcConnectionReject(uint16_t rnti, RrcConnectionReject msg)
{
    ScheduleUeDlTransfer(
        rnti,
        false,
        [rnti, msg](NrGnbRrcSapUser* target) { target->SendRrcConnectionReject(rnti, msg); },
        true);
}

Ptr<Packet>
NrNtnF1CProxy::EncodeHandoverPreparationInformation(HandoverPreparationInfo msg)
{
    return (!m_disposed && m_realUser && IsRrcAlive())
               ? m_realUser->EncodeHandoverPreparationInformation(msg)
               : nullptr;
}

NrRrcSap::HandoverPreparationInfo
NrNtnF1CProxy::DecodeHandoverPreparationInformation(Ptr<Packet> p)
{
    return (!m_disposed && m_realUser && IsRrcAlive())
               ? m_realUser->DecodeHandoverPreparationInformation(p)
               : HandoverPreparationInfo{};
}

Ptr<Packet>
NrNtnF1CProxy::EncodeHandoverCommand(RrcConnectionReconfiguration msg)
{
    return (!m_disposed && m_realUser && IsRrcAlive()) ? m_realUser->EncodeHandoverCommand(msg)
                                                       : nullptr;
}

NrRrcSap::RrcConnectionReconfiguration
NrNtnF1CProxy::DecodeHandoverCommand(Ptr<Packet> p)
{
    return (!m_disposed && m_realUser && IsRrcAlive()) ? m_realUser->DecodeHandoverCommand(p)
                                                       : RrcConnectionReconfiguration{};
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

NrNtnF1SplitManager::~NrNtnF1SplitManager()
{
    m_disposed = true;
    Cleanup();
}

void
NrNtnF1SplitManager::DoDispose()
{
    m_disposed = true;
    Cleanup();
    Object::DoDispose();
}

void
NrNtnF1SplitManager::Cleanup()
{
    DisconnectUeDrbTraces();
    DisconnectRrcTraces();

    auto proxies = std::move(m_f1uProxies);
    m_f1uProxies.clear();
    for (auto& [key, proxy] : proxies)
    {
        if (proxy)
        {
            proxy->Dispose();
        }
    }

    Ptr<NrNtnF1CProxy> f1c = m_f1cProxy;
    m_f1cProxy = nullptr;
    if (f1c)
    {
        f1c->Dispose();
    }

    m_gnbDev = nullptr;
}

void
NrNtnF1SplitManager::HookUeManagerDrbCreated(uint16_t rnti, Ptr<NrUeManager> ueMgr)
{
    if (m_disposed || !ueMgr)
    {
        return;
    }
    auto it = m_hookedUeManagers.find(rnti);
    if (it != m_hookedUeManagers.end())
    {
        if (it->second == ueMgr)
        {
            return;
        }
        Ptr<NrUeManager> prevUe = it->second;
        m_hookedUeManagers.erase(it);
        if (prevUe)
        {
            prevUe->TraceDisconnectWithoutContext(
                "DrbCreated",
                MakeCallback(&NrNtnF1SplitManager::OnDrbCreated, this));
        }
    }
    ueMgr->TraceConnectWithoutContext("DrbCreated",
                                      MakeCallback(&NrNtnF1SplitManager::OnDrbCreated, this));
    m_hookedUeManagers[rnti] = ueMgr;
}

void
NrNtnF1SplitManager::UnhookUeManagerDrbCreated(uint16_t rnti)
{
    auto it = m_hookedUeManagers.find(rnti);
    if (it != m_hookedUeManagers.end())
    {
        Ptr<NrUeManager> ueMgr = it->second;
        m_hookedUeManagers.erase(it);
        if (ueMgr)
        {
            ueMgr->TraceDisconnectWithoutContext(
                "DrbCreated",
                MakeCallback(&NrNtnF1SplitManager::OnDrbCreated, this));
        }
    }
}

void
NrNtnF1SplitManager::DisconnectUeDrbTraces()
{
    auto hooked = std::move(m_hookedUeManagers);
    m_hookedUeManagers.clear();
    for (auto& [rnti, ueMgr] : hooked)
    {
        if (ueMgr)
        {
            ueMgr->TraceDisconnectWithoutContext(
                "DrbCreated",
                MakeCallback(&NrNtnF1SplitManager::OnDrbCreated, this));
        }
    }
}

void
NrNtnF1SplitManager::DisconnectRrcTraces()
{
    if (m_tracesConnected && m_rrc)
    {
        m_rrc->TraceDisconnectWithoutContext(
            "NewUeContext",
            MakeCallback(&NrNtnF1SplitManager::OnNewUeContext, this));
        m_rrc->TraceDisconnectWithoutContext(
            "ConnectionEstablished",
            MakeCallback(&NrNtnF1SplitManager::OnConnectionEstablished, this));
        m_rrc->TraceDisconnectWithoutContext(
            "ConnectionReconfiguration",
            MakeCallback(&NrNtnF1SplitManager::OnConnectionEstablished, this));
        m_rrc->TraceDisconnectWithoutContext(
            "RxRrcConnectionReconfigurationCompleted",
            MakeCallback(&NrNtnF1SplitManager::OnRxRrcConnectionReconfigurationCompleted, this));
        m_rrc->TraceDisconnectWithoutContext(
            "HandoverEndOk",
            MakeCallback(&NrNtnF1SplitManager::OnConnectionEstablished, this));
        m_rrc->TraceDisconnectWithoutContext(
            "NotifyConnectionRelease",
            MakeCallback(&NrNtnF1SplitManager::OnConnectionRelease, this));
    }
    m_tracesConnected = false;
    m_rrc = nullptr;
}

void
NrNtnF1SplitManager::DetachBearersForUe(uint16_t rnti)
{
    const uint32_t lowKey = static_cast<uint32_t>(rnti) << 8;
    const uint32_t highKey = (static_cast<uint32_t>(rnti) + 1U) << 8;

    std::vector<Ptr<NrNtnF1UProxy>> toDispose;
    auto it = m_f1uProxies.lower_bound(lowKey);
    while (it != m_f1uProxies.end() && it->first < highKey)
    {
        if (it->second)
        {
            toDispose.push_back(it->second);
        }
        it = m_f1uProxies.erase(it);
    }

    for (auto& proxy : toDispose)
    {
        proxy->Dispose();
    }
}

bool
NrNtnF1SplitManager::Install(Ptr<NrGnbNetDevice> gnbDev, DelayProviderCallback delayCb)
{
    if (m_disposed || !gnbDev || !gnbDev->GetRrc())
    {
        return false;
    }

    if (m_gnbDev || m_rrc || m_f1cProxy || !m_f1uProxies.empty() || !m_hookedUeManagers.empty())
    {
        Cleanup();
    }

    m_gnbDev = gnbDev;
    m_rrc = gnbDev->GetRrc();
    if (!delayCb.IsNull())
    {
        m_delayCb = delayCb;
    }

    m_f1cProxy = CreateObject<NrNtnF1CProxy>();
    m_f1cProxy->SetFixedOneWayDelay(m_fixedDelay);
    const bool ok = m_f1cProxy->Install(gnbDev, m_delayCb);

    m_rrc->TraceConnectWithoutContext(
        "NewUeContext",
        MakeCallback(&NrNtnF1SplitManager::OnNewUeContext, this));
    m_rrc->TraceConnectWithoutContext(
        "ConnectionEstablished",
        MakeCallback(&NrNtnF1SplitManager::OnConnectionEstablished, this));
    m_rrc->TraceConnectWithoutContext(
        "ConnectionReconfiguration",
        MakeCallback(&NrNtnF1SplitManager::OnConnectionEstablished, this));
    m_rrc->TraceConnectWithoutContext(
        "RxRrcConnectionReconfigurationCompleted",
        MakeCallback(&NrNtnF1SplitManager::OnRxRrcConnectionReconfigurationCompleted, this));
    m_rrc->TraceConnectWithoutContext(
        "HandoverEndOk",
        MakeCallback(&NrNtnF1SplitManager::OnConnectionEstablished, this));
    m_rrc->TraceConnectWithoutContext(
        "NotifyConnectionRelease",
        MakeCallback(&NrNtnF1SplitManager::OnConnectionRelease, this));
    m_tracesConnected = true;

    AttachNewBearers();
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
        if (proxy)
        {
            proxy->SetFixedOneWayDelay(delay);
        }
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
        if (proxy)
        {
            proxy->SetDelayProvider(delayCb);
        }
    }
}

void
NrNtnF1SplitManager::OnNewUeContext(uint16_t /*cellId*/, uint16_t rnti)
{
    if (m_disposed || !m_rrc || rnti == 0 || !m_rrc->HasUeManager(rnti))
    {
        return;
    }
    HookUeManagerDrbCreated(rnti, m_rrc->GetUeManager(rnti));
}

void
NrNtnF1SplitManager::OnDrbCreated(uint64_t /*imsi*/,
                                  uint16_t /*cellId*/,
                                  uint16_t /*rnti*/,
                                  uint8_t /*lcid*/)
{
    if (m_disposed)
    {
        return;
    }
    AttachNewBearers();
}

void
NrNtnF1SplitManager::OnRxRrcConnectionReconfigurationCompleted(uint16_t /*rnti*/)
{
    if (m_disposed)
    {
        return;
    }
    AttachNewBearers();
}

void
NrNtnF1SplitManager::OnConnectionEstablished(uint64_t /*imsi*/,
                                             uint16_t /*cellId*/,
                                             uint16_t /*rnti*/)
{
    if (m_disposed)
    {
        return;
    }
    AttachNewBearers();
}

void
NrNtnF1SplitManager::OnConnectionRelease(uint64_t /*imsi*/, uint16_t /*cellId*/, uint16_t rnti)
{
    if (m_disposed)
    {
        return;
    }
    UnhookUeManagerDrbCreated(rnti);
    DetachBearersForUe(rnti);
}

void
NrNtnF1SplitManager::AttachNewBearers()
{
    if (m_disposed || !m_gnbDev || !m_gnbDev->GetRrc())
    {
        return;
    }
    Ptr<NrGnbRrc> rrc = m_gnbDev->GetRrc();
    const auto ueMap = rrc->GetUeMap();

    // Prune DrbCreated hooks for UEs no longer present in ueMap or replaced on the same RNTI.
    for (auto it = m_hookedUeManagers.begin(); it != m_hookedUeManagers.end();)
    {
        auto ueIt = ueMap.find(it->first);
        if (ueIt == ueMap.end() || ueIt->second != it->second)
        {
            Ptr<NrUeManager> staleUe = it->second;
            it = m_hookedUeManagers.erase(it);
            if (staleUe)
            {
                staleUe->TraceDisconnectWithoutContext(
                    "DrbCreated",
                    MakeCallback(&NrNtnF1SplitManager::OnDrbCreated, this));
            }
        }
        else
        {
            ++it;
        }
    }

    // Prune stale proxies for released UEs, released DRBs, or recreated bearer instances.
    std::vector<Ptr<NrNtnF1UProxy>> staleProxies;
    for (auto it = m_f1uProxies.begin(); it != m_f1uProxies.end();)
    {
        const uint16_t rnti = static_cast<uint16_t>(it->first >> 8);
        const uint8_t drbId = static_cast<uint8_t>(it->first & 0xFFU);
        bool stillValid = false;
        auto ueIt = ueMap.find(rnti);
        if (ueIt != ueMap.end() && ueIt->second && it->second)
        {
            const auto& drbMap = ueIt->second->GetDrbMap();
            auto drbIt = drbMap.find(drbId);
            if (drbIt != drbMap.end() && drbIt->second && drbIt->second->m_pdcp &&
                drbIt->second->m_rlc && drbIt->second->m_pdcp->GetNrRlcSapUser() != nullptr &&
                drbIt->second->m_rlc->GetNrRlcSapProvider() != nullptr &&
                it->second->MatchesBearer(drbIt->second->m_pdcp, drbIt->second->m_rlc))
            {
                stillValid = true;
            }
        }
        if (!stillValid)
        {
            if (it->second)
            {
                staleProxies.push_back(it->second);
            }
            it = m_f1uProxies.erase(it);
        }
        else
        {
            ++it;
        }
    }
    for (auto& proxy : staleProxies)
    {
        proxy->Dispose();
    }

    for (const auto& [rnti, ueMgr] : ueMap)
    {
        if (!ueMgr)
        {
            continue;
        }
        HookUeManagerDrbCreated(rnti, ueMgr);
        for (const auto& [drbId, drbInfo] : ueMgr->GetDrbMap())
        {
            if (!drbInfo || !drbInfo->m_pdcp || !drbInfo->m_rlc ||
                drbInfo->m_pdcp->GetNrRlcSapUser() == nullptr ||
                drbInfo->m_rlc->GetNrRlcSapProvider() == nullptr)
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
