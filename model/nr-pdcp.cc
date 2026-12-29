// Copyright (c) 2011-2012 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only
//
// Author: Manuel Requena <manuel.requena@cttc.es>

#include "nr-pdcp.h"

#include "nr-pdcp-header.h"
#include "nr-pdcp-sap.h"
#include "nr-pdcp-tag.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <unordered_set>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrPdcp");

/// NrPdcpSpecificNrRlcSapUser class
class NrPdcpSpecificNrRlcSapUser : public NrRlcSapUser
{
  public:
    /**
     * Constructor
     *
     * @param pdcp PDCP
     */
    NrPdcpSpecificNrRlcSapUser(NrPdcp* pdcp);

    // Interface provided to lower RLC entity (implemented from NrRlcSapUser)
    void ReceivePdcpPdu(Ptr<Packet> p) override;
    void NotifyTxPduDelivered(Ptr<const Packet> pdcpPdu) override;

  private:
    NrPdcpSpecificNrRlcSapUser();
    NrPdcp* m_pdcp; ///< the PDCP
};

NrPdcpSpecificNrRlcSapUser::NrPdcpSpecificNrRlcSapUser(NrPdcp* pdcp)
    : m_pdcp(pdcp)
{
}

NrPdcpSpecificNrRlcSapUser::NrPdcpSpecificNrRlcSapUser()
{
}

void
NrPdcpSpecificNrRlcSapUser::ReceivePdcpPdu(Ptr<Packet> p)
{
    m_pdcp->DoReceivePdu(p);
}

void
NrPdcpSpecificNrRlcSapUser::NotifyTxPduDelivered(Ptr<const Packet> pdcpPdu)
{
    m_pdcp->DoNotifyTxPduDelivered(pdcpPdu);
}

///////////////////////////////////////

NS_OBJECT_ENSURE_REGISTERED(NrPdcp);

NrPdcp::NrPdcp()
    : m_pdcpSapUser(nullptr),
      m_rlcSapProvider(nullptr),
      m_rnti(0),
      m_lcid(0),
      m_txSequenceNumber(0),
      m_rxSequenceNumber(0)
{
    NS_LOG_FUNCTION(this);
    m_pdcpSapProvider = new NrPdcpSpecificNrPdcpSapProvider<NrPdcp>(this);
    m_rlcSapUser = new NrPdcpSpecificNrRlcSapUser(this);
}

NrPdcp::~NrPdcp()
{
    NS_LOG_FUNCTION(this);
}

TypeId
NrPdcp::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrPdcp")
            .SetParent<Object>()
            .SetGroupName("Nr")
            .AddAttribute("SnFieldLength",
                          "PDCP SN field length in bits: 12 (legacy) or 18 (NR TS 38.323 NTN).",
                          UintegerValue(12),
                          MakeUintegerAccessor(&NrPdcp::m_snFieldLength),
                          MakeUintegerChecker<uint8_t>(12, 18))
            .AddAttribute("DiscardTimer",
                          "PDCP SDU discardTimer (0 disables; extended up to 10s for NTN).",
                          TimeValue(Seconds(0)),
                          MakeTimeAccessor(&NrPdcp::m_discardTimer),
                          MakeTimeChecker(Time(0), Seconds(10)))
            .AddAttribute("EnableReordering",
                          "Enable 3GPP TS 38.323 PDCP RX reordering buffer and duplicate detection.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrPdcp::m_enableReordering),
                          MakeBooleanChecker())
            .AddAttribute("ReorderingTimer",
                          "PDCP t-Reordering timer when EnableReordering is true (up to 10s NTN).",
                          TimeValue(MilliSeconds(100)),
                          MakeTimeAccessor(&NrPdcp::m_reorderingTimerVal),
                          MakeTimeChecker(Time(0), Seconds(10)))
            .AddTraceSource("TxPDU",
                            "PDU transmission notified to the RLC.",
                            MakeTraceSourceAccessor(&NrPdcp::m_txPdu),
                            "ns3::NrPdcp::PduTxTracedCallback")
            .AddTraceSource("RxPDU",
                            "PDU received.",
                            MakeTraceSourceAccessor(&NrPdcp::m_rxPdu),
                            "ns3::NrPdcp::PduRxTracedCallback");
    return tid;
}

void
NrPdcp::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_reorderingTimer.Cancel();
    m_txDiscardTimer.Cancel();
    m_rxReorderingBuffer.clear();
    m_txSduBuffer.clear();
    m_txSduIndex.clear();
    m_amUnconfirmedTxSdus.clear();
    m_preSyncRxPdus.clear();
    m_awaitingSnStatusTransfer = false;
    delete (m_pdcpSapProvider);
    m_pdcpSapProvider = nullptr;
    delete (m_rlcSapUser);
    m_rlcSapUser = nullptr;
}

uint32_t
NrPdcp::GetSnModulus() const
{
    return (m_snFieldLength >= 18) ? 262144U : 4096U;
}

uint32_t
NrPdcp::SnDist(uint32_t a, uint32_t base) const
{
    const uint32_t mod = GetSnModulus();
    return (a + mod - base) % mod;
}

std::vector<Ptr<Packet>>
NrPdcp::GetBufferedTxSdus() const
{
    std::vector<Ptr<Packet>> res;
    if (m_txSduBuffer.empty() && (!m_isAmDrb || m_amUnconfirmedTxSdus.empty()))
    {
        return res;
    }

    const Time now = Simulator::Now();
    const uint32_t mod = GetSnModulus();
    const uint32_t halfMod = mod / 2U;

    struct OrderedSdu
    {
        uint32_t ageFromTxNext;
        Ptr<Packet> sdu;
    };

    std::vector<OrderedSdu> ordered;
    ordered.reserve(m_txSduBuffer.size());
    std::unordered_set<uint32_t> seenSns;

    for (const auto& entry : m_txSduBuffer)
    {
        if (!entry.sdu)
        {
            continue;
        }
        if (!m_discardTimer.IsZero() && (now - entry.arrivalTime >= m_discardTimer))
        {
            continue;
        }
        const uint32_t sn = entry.sn % mod;
        const uint32_t dist = SnDist(m_txSequenceNumber, sn);
        if (dist == 0U || dist > halfMod)
        {
            continue;
        }
        if (seenSns.insert(sn).second)
        {
            ordered.push_back(OrderedSdu{dist, entry.sdu});
        }
    }

    if (m_isAmDrb)
    {
        for (const auto& entry : m_amUnconfirmedTxSdus)
        {
            if (entry.confirmed || !entry.sdu)
            {
                continue;
            }
            if (!m_discardTimer.IsZero() && (now - entry.arrivalTime >= m_discardTimer))
            {
                continue;
            }
            const uint32_t sn = entry.sn % mod;
            const uint32_t dist = SnDist(m_txSequenceNumber, sn);
            if (dist == 0U || dist > halfMod)
            {
                continue;
            }
            if (seenSns.insert(sn).second)
            {
                ordered.push_back(OrderedSdu{dist, entry.sdu});
            }
        }
    }

    std::sort(ordered.begin(), ordered.end(), [](const OrderedSdu& a, const OrderedSdu& b) {
        return a.ageFromTxNext > b.ageFromTxNext;
    });

    res.reserve(ordered.size());
    for (const auto& item : ordered)
    {
        res.push_back(item.sdu->Copy());
    }
    return res;
}

uint8_t
NrPdcp::GetSnFieldLength() const
{
    return m_snFieldLength;
}

std::vector<NrPdcp::BufferedTxPdu>
NrPdcp::GetBufferedTxPdus() const
{
    std::vector<BufferedTxPdu> res;
    if (m_txSduBuffer.empty() && (!m_isAmDrb || m_amUnconfirmedTxSdus.empty()))
    {
        return res;
    }

    const Time now = Simulator::Now();
    const uint32_t mod = GetSnModulus();
    const uint32_t halfMod = mod / 2U;

    struct OrderedEntry
    {
        uint32_t ageFromTxNext;
        uint32_t sn;
        Ptr<Packet> sdu;
        Time arrivalTime;
    };

    std::vector<OrderedEntry> ordered;
    ordered.reserve(m_txSduBuffer.size());
    std::unordered_set<uint32_t> seenSns;

    for (const auto& entry : m_txSduBuffer)
    {
        if (!entry.sdu)
        {
            continue;
        }
        if (!m_discardTimer.IsZero() && (now - entry.arrivalTime >= m_discardTimer))
        {
            continue;
        }
        // Restrict to half-modulus window (1 <= dist <= mod/2) so retransmitted SNs cannot alias
        // into the peer RX reordering window [RX_DELIV, RX_DELIV + mod/2) (TS 38.323 Sec. 5.2.2.1).
        const uint32_t sn = entry.sn % mod;
        const uint32_t distBehind = SnDist(m_txSequenceNumber, sn);
        if (distBehind == 0U || distBehind > halfMod)
        {
            continue;
        }
        if (seenSns.insert(sn).second)
        {
            ordered.push_back(OrderedEntry{distBehind, entry.sn, entry.sdu, entry.arrivalTime});
        }
    }

    if (m_isAmDrb)
    {
        for (const auto& entry : m_amUnconfirmedTxSdus)
        {
            if (entry.confirmed || !entry.sdu)
            {
                continue;
            }
            if (!m_discardTimer.IsZero() && (now - entry.arrivalTime >= m_discardTimer))
            {
                continue;
            }
            const uint32_t sn = entry.sn % mod;
            const uint32_t distBehind = SnDist(m_txSequenceNumber, sn);
            if (distBehind == 0U || distBehind > halfMod)
            {
                continue;
            }
            if (seenSns.insert(sn).second)
            {
                ordered.push_back(OrderedEntry{distBehind, entry.sn, entry.sdu, entry.arrivalTime});
            }
        }
    }

    std::sort(ordered.begin(), ordered.end(), [](const OrderedEntry& a, const OrderedEntry& b) {
        return a.ageFromTxNext > b.ageFromTxNext;
    });

    res.reserve(ordered.size());
    for (const auto& item : ordered)
    {
        Ptr<Packet> pdu = item.sdu->Copy();
        NrPdcpHeader pdcpHeader;
        pdcpHeader.SetSnFieldLength(m_snFieldLength);
        pdcpHeader.SetDcBit(NrPdcpHeader::DATA_PDU);
        pdcpHeader.SetSequenceNumber(item.sn);
        pdu->AddHeader(pdcpHeader);

        NrPdcpTag pdcpTag(item.arrivalTime);
        pdu->AddByteTag(pdcpTag, 1, pdcpHeader.GetSerializedSize());

        res.push_back(BufferedTxPdu{item.sn, pdu});
    }
    return res;
}

void
NrPdcp::ClearBufferedTxSdus()
{
    m_txDiscardTimer.Cancel();
    m_txSduBuffer.clear();
    m_txSduIndex.clear();
    m_amUnconfirmedTxSdus.clear();
}

void
NrPdcp::Reestablish()
{
    NS_LOG_FUNCTION(this << m_rnti << static_cast<uint32_t>(m_lcid));

    // 3GPP TS 38.323 Sec. 5.1.2: stop and reset t-Reordering, discard stored SDUs/PDUs,
    // and reset TX_NEXT, RX_NEXT, and RX_DELIV to initial values.
    m_reorderingTimer.Cancel();
    m_txDiscardTimer.Cancel();
    m_rxReorderingBuffer.clear();
    m_txSduBuffer.clear();
    m_txSduIndex.clear();
    m_amUnconfirmedTxSdus.clear();
    m_preSyncRxPdus.clear();
    m_awaitingSnStatusTransfer = false;
    m_txSequenceNumber = 0;
    m_rxSequenceNumber = 0;
    m_rxDeliv = 0;
    m_rxNext = 0;
    m_rxReord = 0;
    m_discardedSduCount = 0;
}

void
NrPdcp::SetAmDrb(bool isAmDrb)
{
    NS_LOG_FUNCTION(this << isAmDrb);
    m_isAmDrb = isAmDrb;
    if (!m_isAmDrb)
    {
        m_amUnconfirmedTxSdus.clear();
    }
}

bool
NrPdcp::IsAmDrb() const
{
    return m_isAmDrb;
}

void
NrPdcp::EvictStaleAmUnconfirmedTxSdus()
{
    const uint32_t mod = GetSnModulus();
    const uint32_t halfMod = mod / 2U;
    const Time now = Simulator::Now();

    while (!m_amUnconfirmedTxSdus.empty())
    {
        const auto& front = m_amUnconfirmedTxSdus.front();
        const uint32_t dist = SnDist(m_txSequenceNumber, front.sn % mod);
        const bool expired =
            !m_discardTimer.IsZero() && (now - front.arrivalTime >= m_discardTimer);
        if (front.confirmed || expired || dist == 0U || dist > halfMod ||
            m_amUnconfirmedTxSdus.size() > halfMod)
        {
            m_amUnconfirmedTxSdus.pop_front();
        }
        else
        {
            break;
        }
    }
}

void
NrPdcp::ReestablishAmDrb()
{
    NS_LOG_FUNCTION(this << m_rnti << static_cast<uint32_t>(m_lcid));

    // 3GPP TS 38.323 Sec. 5.1.2: for AM DRBs, maintain TX_NEXT, RX_NEXT, and RX_DELIV,
    // evict stale/confirmed/expired entries outside the active half-modulus window, and
    // retransmit unconfirmed PDCP SDUs in ascending SN order using their original SNs.
    EvictStaleAmUnconfirmedTxSdus();
    if (!m_rlcSapProvider)
    {
        return;
    }

    const Time now = Simulator::Now();
    const uint32_t mod = GetSnModulus();
    const uint32_t halfMod = mod / 2U;

    std::vector<BufferedTxPdu> toRetransmit;
    for (const auto& entry : m_amUnconfirmedTxSdus)
    {
        if (entry.confirmed || !entry.sdu)
        {
            continue;
        }
        if (!m_discardTimer.IsZero() && (now - entry.arrivalTime >= m_discardTimer))
        {
            continue;
        }
        const uint32_t distBehind = SnDist(m_txSequenceNumber, entry.sn % mod);
        if (distBehind == 0U || distBehind > halfMod)
        {
            continue;
        }

        Ptr<Packet> pdu = entry.sdu->Copy();
        NrPdcpHeader pdcpHeader;
        pdcpHeader.SetSnFieldLength(m_snFieldLength);
        pdcpHeader.SetDcBit(NrPdcpHeader::DATA_PDU);
        pdcpHeader.SetSequenceNumber(entry.sn);
        pdu->AddHeader(pdcpHeader);

        NrPdcpTag pdcpTag(entry.arrivalTime);
        pdu->AddByteTag(pdcpTag, 1, pdcpHeader.GetSerializedSize());

        toRetransmit.push_back(BufferedTxPdu{entry.sn, pdu});
    }

    for (auto& item : toRetransmit)
    {
        if (!m_rlcSapProvider)
        {
            break;
        }

        m_txPdu(m_rnti, m_lcid, item.pdcpPdu->GetSize());

        NrRlcSapProvider::TransmitPdcpPduParameters txParams;
        txParams.rnti = m_rnti;
        txParams.lcid = m_lcid;
        txParams.pdcpPdu = item.pdcpPdu;

        NS_LOG_INFO("Retransmitting unconfirmed AM PDCP PDU SN=" << item.sn);
        m_rlcSapProvider->TransmitPdcpPdu(txParams);
    }
}

void
NrPdcp::SetAwaitingSnStatusTransfer(bool awaiting)
{
    NS_LOG_FUNCTION(this << awaiting);
    m_awaitingSnStatusTransfer = awaiting;
    if (!m_awaitingSnStatusTransfer)
    {
        ReplayPreSyncRxPdus();
    }
}

void
NrPdcp::ReplayPreSyncRxPdus()
{
    if (m_preSyncRxPdus.empty())
    {
        return;
    }
    auto pending = std::move(m_preSyncRxPdus);
    m_preSyncRxPdus.clear();
    for (auto& pdu : pending)
    {
        if (pdu)
        {
            DoReceivePdu(pdu);
        }
    }
}

void
NrPdcp::PruneExpiredTxSdus()
{
    if (m_discardTimer.IsZero())
    {
        return;
    }
    const Time now = Simulator::Now();
    while (!m_txSduBuffer.empty())
    {
        if (now - m_txSduBuffer.front().arrivalTime >= m_discardTimer)
        {
            ++m_discardedSduCount;
            m_txSduIndex.erase(m_txSduBuffer.front().sn);
            m_txSduBuffer.pop_front();
        }
        else
        {
            break;
        }
    }
    if (m_txSduBuffer.empty())
    {
        m_txDiscardTimer.Cancel();
    }
}

void
NrPdcp::OnTxDiscardTimerExpiry()
{
    PruneExpiredTxSdus();
    if (m_isAmDrb)
    {
        EvictStaleAmUnconfirmedTxSdus();
    }
    ScheduleNextTxDiscardTimer();
}

void
NrPdcp::ScheduleNextTxDiscardTimer()
{
    if (m_discardTimer.IsZero() || m_txSduBuffer.empty())
    {
        m_txDiscardTimer.Cancel();
        return;
    }
    if (m_txDiscardTimer.IsPending())
    {
        return;
    }
    const Time now = Simulator::Now();
    const Time expiry = m_txSduBuffer.front().arrivalTime + m_discardTimer;
    const Time delay = (expiry > now) ? (expiry - now) : Time(0);
    m_txDiscardTimer = Simulator::Schedule(delay, &NrPdcp::OnTxDiscardTimerExpiry, this);
}

void
NrPdcp::EvictStaleTxSdus()
{
    const uint32_t mod = GetSnModulus();
    const uint32_t halfMod = mod / 2U;
    const Time now = Simulator::Now();

    while (!m_txSduBuffer.empty())
    {
        const auto& front = m_txSduBuffer.front();
        const bool expired =
            !m_discardTimer.IsZero() && (now - front.arrivalTime >= m_discardTimer);
        const uint32_t dist = SnDist(m_txSequenceNumber, front.sn % mod);
        const bool outOfWindow =
            (dist == 0U) || (dist > halfMod) || (m_txSduBuffer.size() > halfMod);
        if (!expired && !outOfWindow)
        {
            break;
        }
        if (expired)
        {
            ++m_discardedSduCount;
        }
        m_txSduIndex.erase(front.sn);
        m_txSduBuffer.pop_front();
    }

    if (m_txSduBuffer.empty())
    {
        m_txDiscardTimer.Cancel();
    }
}

void
NrPdcp::DeliverContiguousRxBuffer()
{
    const uint32_t mod = GetSnModulus();
    while (true)
    {
        auto it = m_rxReorderingBuffer.find(m_rxDeliv);
        if (it == m_rxReorderingBuffer.end())
        {
            break;
        }
        NrPdcpSapUser::ReceivePdcpSduParameters params;
        params.pdcpSdu = it->second;
        params.rnti = m_rnti;
        params.lcid = m_lcid;
        m_pdcpSapUser->ReceivePdcpSdu(params);
        m_rxReorderingBuffer.erase(it);
        m_rxDeliv = (m_rxDeliv + 1) % mod;
    }
    m_rxSequenceNumber = m_rxDeliv;
}

void
NrPdcp::ExpireReorderingTimer()
{
    NS_LOG_FUNCTION(this);
    const uint32_t mod = GetSnModulus();
    // Deliver all buffered SDUs with SN < RX_REORD, then advance RX_DELIV past any contiguous run
    while (m_rxDeliv != m_rxReord)
    {
        auto it = m_rxReorderingBuffer.find(m_rxDeliv);
        if (it != m_rxReorderingBuffer.end())
        {
            NrPdcpSapUser::ReceivePdcpSduParameters params;
            params.pdcpSdu = it->second;
            params.rnti = m_rnti;
            params.lcid = m_lcid;
            m_pdcpSapUser->ReceivePdcpSdu(params);
            m_rxReorderingBuffer.erase(it);
        }
        m_rxDeliv = (m_rxDeliv + 1) % mod;
    }
    DeliverContiguousRxBuffer();
    if (m_rxDeliv != m_rxNext)
    {
        m_rxReord = m_rxNext;
        m_reorderingTimer =
            Simulator::Schedule(m_reorderingTimerVal, &NrPdcp::ExpireReorderingTimer, this);
    }
}

void
NrPdcp::SetRnti(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << (uint32_t)rnti);
    m_rnti = rnti;
}

void
NrPdcp::SetLcId(uint8_t lcId)
{
    NS_LOG_FUNCTION(this << (uint32_t)lcId);
    m_lcid = lcId;
}

void
NrPdcp::SetNrPdcpSapUser(NrPdcpSapUser* s)
{
    NS_LOG_FUNCTION(this << s);
    m_pdcpSapUser = s;
}

NrPdcpSapProvider*
NrPdcp::GetNrPdcpSapProvider()
{
    NS_LOG_FUNCTION(this);
    return m_pdcpSapProvider;
}

void
NrPdcp::SetNrRlcSapProvider(NrRlcSapProvider* s)
{
    NS_LOG_FUNCTION(this << s);
    m_rlcSapProvider = s;
}

NrRlcSapUser*
NrPdcp::GetNrRlcSapUser()
{
    NS_LOG_FUNCTION(this);
    return m_rlcSapUser;
}

NrPdcp::Status
NrPdcp::GetStatus() const
{
    Status s;
    s.txSn = m_txSequenceNumber;
    s.rxSn = m_rxSequenceNumber;
    return s;
}

void
NrPdcp::SetStatus(Status s)
{
    NS_LOG_FUNCTION(this << s.txSn << s.rxSn);
    const uint32_t mod = GetSnModulus();
    const uint32_t halfMod = mod / 2U;
    m_txSequenceNumber = s.txSn % mod;
    m_rxSequenceNumber = s.rxSn % mod;
    m_rxDeliv = m_rxSequenceNumber;
    m_rxNext = m_rxSequenceNumber;
    m_rxReord = m_rxSequenceNumber;
    m_reorderingTimer.Cancel();
    m_rxReorderingBuffer.clear();

    for (auto it = m_txSduBuffer.begin(); it != m_txSduBuffer.end();)
    {
        const uint32_t dist = SnDist(m_txSequenceNumber, it->sn % mod);
        if (dist == 0U || dist > halfMod)
        {
            m_txSduIndex.erase(it->sn);
            it = m_txSduBuffer.erase(it);
        }
        else
        {
            ++it;
        }
    }
    if (m_txSduBuffer.empty())
    {
        m_txDiscardTimer.Cancel();
    }
    if (m_isAmDrb)
    {
        EvictStaleAmUnconfirmedTxSdus();
        m_amUnconfirmedTxSdus.erase(
            std::remove_if(m_amUnconfirmedTxSdus.begin(),
                           m_amUnconfirmedTxSdus.end(),
                           [this, mod, halfMod](const AmUnconfirmedTxSdu& entry) {
                               const uint32_t dist = SnDist(m_txSequenceNumber, entry.sn % mod);
                               return dist == 0U || dist > halfMod;
                           }),
            m_amUnconfirmedTxSdus.end());
    }

    m_awaitingSnStatusTransfer = false;
    ReplayPreSyncRxPdus();
}

////////////////////////////////////////

void
NrPdcp::DoTransmitPdcpSdu(NrPdcpSapProvider::TransmitPdcpSduParameters params)
{
    NS_LOG_FUNCTION(this << m_rnti << static_cast<uint16_t>(m_lcid) << params.pdcpSdu->GetSize());
    PruneExpiredTxSdus();
    Ptr<Packet> p = params.pdcpSdu;

    // Sender timestamp
    const Time now = Simulator::Now();
    NrPdcpTag pdcpTag(now);

    if (m_isAmDrb)
    {
        EvictStaleAmUnconfirmedTxSdus();
    }

    const uint32_t mod = GetSnModulus();
    const uint32_t assignedSn = m_txSequenceNumber;

    NrPdcpHeader pdcpHeader;
    pdcpHeader.SetSnFieldLength(m_snFieldLength);
    pdcpHeader.SetSequenceNumber(assignedSn);

    m_txSequenceNumber = (m_txSequenceNumber + 1) % mod;

    if (!m_discardTimer.IsZero())
    {
        auto existingIt = m_txSduIndex.find(assignedSn);
        if (existingIt != m_txSduIndex.end())
        {
            m_txSduBuffer.erase(existingIt->second);
            m_txSduIndex.erase(existingIt);
        }
        m_txSduBuffer.push_back(BufferedTxSdu{assignedSn, p->Copy(), now});
        m_txSduIndex[assignedSn] = std::prev(m_txSduBuffer.end());
        EvictStaleTxSdus();
        ScheduleNextTxDiscardTimer();
    }

    if (m_isAmDrb)
    {
        m_amUnconfirmedTxSdus.push_back(AmUnconfirmedTxSdu{assignedSn, p->Copy(), now, false});
        EvictStaleAmUnconfirmedTxSdus();
    }

    pdcpHeader.SetDcBit(NrPdcpHeader::DATA_PDU);
    p->AddHeader(pdcpHeader);
    p->AddByteTag(pdcpTag, 1, pdcpHeader.GetSerializedSize());

    m_txPdu(m_rnti, m_lcid, p->GetSize());

    NrRlcSapProvider::TransmitPdcpPduParameters txParams;
    txParams.rnti = m_rnti;
    txParams.lcid = m_lcid;
    txParams.pdcpPdu = p;

    NS_LOG_INFO("Transmitting PDCP PDU with header: " << pdcpHeader);
    if (m_rlcSapProvider)
    {
        m_rlcSapProvider->TransmitPdcpPdu(txParams);
    }
}

void
NrPdcp::DoNotifyTxPduDelivered(Ptr<const Packet> pdcpPdu)
{
    NS_LOG_FUNCTION(this << m_rnti << static_cast<uint32_t>(m_lcid));
    if (!pdcpPdu || (m_txSduBuffer.empty() && (!m_isAmDrb || m_amUnconfirmedTxSdus.empty())))
    {
        return;
    }
    if (pdcpPdu->GetSize() < 2U)
    {
        return;
    }
    uint8_t firstByte = 0;
    pdcpPdu->CopyData(&firstByte, 1);
    if ((firstByte & 0x80U) == 0)
    {
        return;
    }
    const uint32_t minHdrBytes = ((m_snFieldLength >= 18) || ((firstByte & 0x40U) != 0)) ? 3U : 2U;
    if (pdcpPdu->GetSize() < minHdrBytes)
    {
        return;
    }

    NrPdcpHeader hdr;
    hdr.SetSnFieldLength(m_snFieldLength);
    pdcpPdu->PeekHeader(hdr);
    if (hdr.GetDcBit() != NrPdcpHeader::DATA_PDU)
    {
        return;
    }

    const uint32_t ackedSn = hdr.GetSequenceNumber();

    auto txIt = m_txSduIndex.find(ackedSn);
    if (txIt != m_txSduIndex.end())
    {
        m_txSduBuffer.erase(txIt->second);
        m_txSduIndex.erase(txIt);
        if (m_txSduBuffer.empty())
        {
            m_txDiscardTimer.Cancel();
        }
    }

    if (m_isAmDrb && !m_amUnconfirmedTxSdus.empty())
    {
        const uint32_t mod = GetSnModulus();
        const uint32_t ackedModSn = ackedSn % mod;
        const uint32_t offset = SnDist(ackedModSn, m_amUnconfirmedTxSdus.front().sn % mod);
        if (offset < m_amUnconfirmedTxSdus.size() &&
            (m_amUnconfirmedTxSdus[offset].sn % mod) == ackedModSn)
        {
            m_amUnconfirmedTxSdus[offset].confirmed = true;
            m_amUnconfirmedTxSdus[offset].sdu = nullptr;
        }
        else
        {
            for (auto& entry : m_amUnconfirmedTxSdus)
            {
                if ((entry.sn % mod) == ackedModSn)
                {
                    entry.confirmed = true;
                    entry.sdu = nullptr;
                    break;
                }
            }
        }
        while (!m_amUnconfirmedTxSdus.empty() && m_amUnconfirmedTxSdus.front().confirmed)
        {
            m_amUnconfirmedTxSdus.pop_front();
        }
    }
}

void
NrPdcp::DoReceivePdu(Ptr<Packet> p)
{
    NS_LOG_FUNCTION(this << m_rnti << (uint32_t)m_lcid << p->GetSize());

    if (m_awaitingSnStatusTransfer)
    {
        NS_LOG_LOGIC("Buffering RX PDCP PDU while awaiting X2 SN STATUS TRANSFER");
        m_preSyncRxPdus.push_back(p);
        return;
    }

    // Receiver timestamp
    NrPdcpTag pdcpTag;
    Time delay;
    p->FindFirstMatchingByteTag(pdcpTag);
    delay = Simulator::Now() - pdcpTag.GetSenderTimestamp();
    m_rxPdu(m_rnti, m_lcid, p->GetSize(), delay.GetNanoSeconds());

    NrPdcpHeader pdcpHeader;
    pdcpHeader.SetSnFieldLength(m_snFieldLength);
    p->RemoveHeader(pdcpHeader);
    NS_LOG_LOGIC("PDCP header: " << pdcpHeader);

    const uint32_t sn = pdcpHeader.GetSequenceNumber();
    const uint32_t mod = GetSnModulus();

    if (!m_enableReordering)
    {
        m_rxSequenceNumber = (sn + 1) % mod;
        NrPdcpSapUser::ReceivePdcpSduParameters params;
        params.pdcpSdu = p;
        params.rnti = m_rnti;
        params.lcid = m_lcid;
        m_pdcpSapUser->ReceivePdcpSdu(params);
        return;
    }

    // 3GPP TS 38.323 Sec. 5.2.2.1 PDCP RX reordering & duplicate detection
    const uint32_t windowSize = mod / 2U;
    const uint32_t dist = SnDist(sn, m_rxDeliv);
    if (dist >= windowSize || m_rxReorderingBuffer.count(sn) > 0)
    {
        NS_LOG_DEBUG("Dropping duplicate/stale PDCP PDU SN=" << sn);
        return;
    }

    m_rxReorderingBuffer[sn] = p;
    const uint32_t nextAfterSn = (sn + 1) % mod;
    if (SnDist(nextAfterSn, m_rxDeliv) > SnDist(m_rxNext, m_rxDeliv))
    {
        m_rxNext = nextAfterSn;
    }

    if (sn == m_rxDeliv)
    {
        DeliverContiguousRxBuffer();
    }

    if (m_reorderingTimer.IsPending() && SnDist(m_rxDeliv, m_rxReord) < windowSize)
    {
        // RX_DELIV >= RX_REORD: stop t-Reordering
        m_reorderingTimer.Cancel();
    }
    if (!m_reorderingTimer.IsPending() && m_rxDeliv != m_rxNext)
    {
        m_rxReord = m_rxNext;
        m_reorderingTimer =
            Simulator::Schedule(m_reorderingTimerVal, &NrPdcp::ExpireReorderingTimer, this);
    }
}

} // namespace ns3
