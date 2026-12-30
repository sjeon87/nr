// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-rlc-am.h"

#include "ns3/log.h"
#include "ns3/nr-rlc-tag.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <limits>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnRlcAm");

NS_OBJECT_ENSURE_REGISTERED(NrNtnRlcAmHeader);
NS_OBJECT_ENSURE_REGISTERED(NrNtnRlcAm);

namespace
{
/// Maximum single MAC SDU payload representable by a 16-bit L field (3GPP TS 38.321 Sec. 6.2.1).
constexpr uint32_t MAX_MAC_SUBPDU_PAYLOAD_BYTES = 65535U;

/**
 * Compute the 3GPP TS 38.321 Sec. 6.2.1 variable-size MAC subheader overhead (R/F/LCID/L)
 * for an RLC PDU of @p rlcPduBytes bytes (matches NrMacHeaderVs::GetSerializedSize()).
 *
 * @param rlcPduBytes Serialized RLC PDU size in bytes.
 * @return MAC subheader size in bytes (2 for <= 127 B, 3 for > 127 B).
 */
constexpr uint32_t
MacSubheaderBytesForRlcPdu(uint32_t rlcPduBytes)
{
    return (rlcPduBytes > 127U) ? 3U : 2U;
}

/**
 * Compute the largest RLC PDU size that fits within @p remainingMacBytes of MAC TB room
 * including its 3GPP TS 38.321 Sec. 6.2.1 variable-size MAC subheader.
 *
 * @param remainingMacBytes Remaining MAC transport block bytes available (subheader included).
 * @return Maximum RLC PDU size in bytes (0 if no valid subPDU fits).
 */
constexpr uint32_t
MaxRlcPduSizeForMacRoom(uint32_t remainingMacBytes)
{
    if (remainingMacBytes <= 2U)
    {
        return 0U;
    }
    if (remainingMacBytes <= 129U)
    {
        return remainingMacBytes - 2U;
    }
    if (remainingMacBytes == 130U)
    {
        return 127U;
    }
    return std::min<uint32_t>(remainingMacBytes - 3U, MAX_MAC_SUBPDU_PAYLOAD_BYTES);
}

/**
 * Compute the 3GPP TS 38.322 Sec. 5.5 header-inclusive RLC data volume in bytes
 * for a queued retransmission entry.
 *
 * @param sduSize Total SDU payload size in bytes.
 * @param retxOffset Next byte offset to retransmit (0 for unsegmented, > 0 when SO is required).
 * @param is18BitSn True for 18-bit SN (4 B base / 6 B SO header), false for 12-bit SN (3 B / 5 B).
 * @return Remaining payload plus RLC AM DATA PDU header bytes, or 0 if no bytes remain.
 */
constexpr uint32_t
RetxPduBytesForEntry(uint32_t sduSize, uint32_t retxOffset, bool is18BitSn)
{
    if (sduSize <= retxOffset)
    {
        return 0U;
    }
    const uint32_t remLen = sduSize - retxOffset;
    const uint32_t baseHdr = is18BitSn ? 4U : 3U;
    const uint32_t hdrOverhead = baseHdr + ((retxOffset == 0U) ? 0U : 2U);
    return remLen + hdrOverhead;
}

/**
 * Compute the 3GPP TS 38.322 Sec. 5.5 header-inclusive RLC TX data volume in bytes
 * for pending initial transmissions.
 *
 * Each queued SDU incurs a base RLC AM DATA PDU header (4 B for 18-bit SN, 3 B for
 * 12-bit SN); if the head SDU is partially transmitted (offset > 0), its remaining
 * segment incurs an additional 2 B SO field.
 *
 * @param txPayloadBytes Total untransmitted SDU payload bytes across the TX queue.
 * @param txSduCount Number of pending SDUs in the TX queue.
 * @param frontSegmented True when the head SDU has offset > 0 and requires an SO field.
 * @param is18BitSn True for 18-bit SN (4 B base / 6 B SO header), false for 12-bit SN (3 B / 5 B).
 * @return Header-inclusive TX queue volume in bytes, saturated to uint32_t max.
 */
constexpr uint32_t
TxQueueBsrBytes(uint32_t txPayloadBytes,
                std::size_t txSduCount,
                bool frontSegmented,
                bool is18BitSn)
{
    if (txPayloadBytes == 0U || txSduCount == 0U)
    {
        return 0U;
    }
    const uint64_t baseHdr = is18BitSn ? 4ULL : 3ULL;
    const uint64_t soHdr = frontSegmented ? 2ULL : 0ULL;
    const uint64_t total = static_cast<uint64_t>(txPayloadBytes) +
                           static_cast<uint64_t>(txSduCount) * baseHdr + soHdr;
    return static_cast<uint32_t>(
        std::min<uint64_t>(total, std::numeric_limits<uint32_t>::max()));
}
} // namespace

TypeId
NrNtnRlcAmHeader::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrNtnRlcAmHeader")
                            .SetParent<Header>()
                            .SetGroupName("Nr")
                            .AddConstructor<NrNtnRlcAmHeader>();
    return tid;
}

TypeId
NrNtnRlcAmHeader::GetInstanceTypeId() const
{
    return GetTypeId();
}

void
NrNtnRlcAmHeader::SetDataPdu(bool is18BitSn)
{
    m_isData = true;
    m_is18BitSn = is18BitSn;
}

void
NrNtnRlcAmHeader::SetControlPdu(bool is18BitSn)
{
    m_isData = false;
    m_is18BitSn = is18BitSn;
}

bool
NrNtnRlcAmHeader::IsDataPdu() const
{
    return m_isData;
}

bool
NrNtnRlcAmHeader::Is18BitSn() const
{
    return m_is18BitSn;
}

void
NrNtnRlcAmHeader::SetPollingBit(bool p)
{
    m_poll = p;
}

bool
NrNtnRlcAmHeader::GetPollingBit() const
{
    return m_poll;
}

void
NrNtnRlcAmHeader::SetSegmentationInfo(SegmentationInfo si)
{
    m_si = si;
}

NrNtnRlcAmHeader::SegmentationInfo
NrNtnRlcAmHeader::GetSegmentationInfo() const
{
    return m_si;
}

void
NrNtnRlcAmHeader::SetSequenceNumber(uint32_t sn)
{
    m_sn = sn & (m_is18BitSn ? 0x3FFFFU : 0xFFFU);
}

uint32_t
NrNtnRlcAmHeader::GetSequenceNumber() const
{
    return m_sn;
}

void
NrNtnRlcAmHeader::SetSegmentOffset(uint16_t so)
{
    m_so = so;
}

uint16_t
NrNtnRlcAmHeader::GetSegmentOffset() const
{
    return m_so;
}

void
NrNtnRlcAmHeader::SetAckSn(uint32_t ackSn)
{
    m_ackSn = ackSn & (m_is18BitSn ? 0x3FFFFU : 0xFFFU);
}

uint32_t
NrNtnRlcAmHeader::GetAckSn() const
{
    return m_ackSn;
}

void
NrNtnRlcAmHeader::PushNack(uint32_t nackSn)
{
    m_nacks.push_back(nackSn & (m_is18BitSn ? 0x3FFFFU : 0xFFFU));
}

const std::vector<uint32_t>&
NrNtnRlcAmHeader::GetNacks() const
{
    return m_nacks;
}

void
NrNtnRlcAmHeader::Print(std::ostream& os) const
{
    if (m_isData)
    {
        os << "NTN-RLC-AM DATA(" << (m_is18BitSn ? 18 : 12) << "b) P=" << m_poll
           << " SI=" << static_cast<uint32_t>(m_si) << " SN=" << m_sn << " SO=" << m_so;
    }
    else
    {
        os << "NTN-RLC-AM STATUS(" << (m_is18BitSn ? 18 : 12) << "b) ACK_SN=" << m_ackSn
           << " NACKs=" << m_nacks.size();
    }
}

uint32_t
NrNtnRlcAmHeader::GetSerializedSize() const
{
    if (m_isData)
    {
        // 1B flags (D/C, P, SI, SN-width) + 3B SN (18-bit) or 2B SN (12-bit) + optional 2B SO
        const uint32_t base = m_is18BitSn ? 4 : 3;
        const bool hasSo = (m_si == SI_LAST || m_si == SI_MIDDLE);
        return base + (hasSo ? 2 : 0);
    }
    // Control PDU: 1B flags + 3B ACK_SN + 2B NACK count + 3B per NACK
    return 6 + static_cast<uint32_t>(m_nacks.size()) * 3;
}

void
NrNtnRlcAmHeader::Serialize(Buffer::Iterator start) const
{
    Buffer::Iterator i = start;
    if (m_isData)
    {
        const uint8_t flags = (1U << 7) | (static_cast<uint8_t>(m_poll) << 6) |
                              ((static_cast<uint8_t>(m_si) & 0x03U) << 4) |
                              (static_cast<uint8_t>(m_is18BitSn) << 3);
        i.WriteU8(flags);
        if (m_is18BitSn)
        {
            i.WriteU8((m_sn >> 16) & 0x03U);
            i.WriteU8((m_sn >> 8) & 0xFFU);
            i.WriteU8(m_sn & 0xFFU);
        }
        else
        {
            i.WriteU8((m_sn >> 8) & 0x0FU);
            i.WriteU8(m_sn & 0xFFU);
        }
        if (m_si == SI_LAST || m_si == SI_MIDDLE)
        {
            i.WriteHtonU16(m_so);
        }
    }
    else
    {
        const uint8_t flags = (static_cast<uint8_t>(m_is18BitSn) << 3);
        i.WriteU8(flags);
        i.WriteU8((m_ackSn >> 16) & 0x03U);
        i.WriteU8((m_ackSn >> 8) & 0xFFU);
        i.WriteU8(m_ackSn & 0xFFU);
        i.WriteHtonU16(static_cast<uint16_t>(m_nacks.size()));
        for (uint32_t nack : m_nacks)
        {
            i.WriteU8((nack >> 16) & 0x03U);
            i.WriteU8((nack >> 8) & 0xFFU);
            i.WriteU8(nack & 0xFFU);
        }
    }
}

uint32_t
NrNtnRlcAmHeader::Deserialize(Buffer::Iterator start)
{
    Buffer::Iterator i = start;
    const uint8_t flags = i.ReadU8();
    m_isData = ((flags & 0x80U) != 0);
    m_is18BitSn = ((flags & 0x08U) != 0);
    m_nacks.clear();
    m_so = 0;

    if (m_isData)
    {
        m_poll = ((flags & 0x40U) != 0);
        m_si = static_cast<SegmentationInfo>((flags >> 4) & 0x03U);
        if (m_is18BitSn)
        {
            uint32_t b0 = i.ReadU8();
            uint32_t b1 = i.ReadU8();
            uint32_t b2 = i.ReadU8();
            m_sn = ((b0 & 0x03U) << 16) | (b1 << 8) | b2;
        }
        else
        {
            uint32_t b0 = i.ReadU8();
            uint32_t b1 = i.ReadU8();
            m_sn = ((b0 & 0x0FU) << 8) | b1;
        }
        if (m_si == SI_LAST || m_si == SI_MIDDLE)
        {
            m_so = i.ReadNtohU16();
        }
    }
    else
    {
        uint32_t a0 = i.ReadU8();
        uint32_t a1 = i.ReadU8();
        uint32_t a2 = i.ReadU8();
        m_ackSn = ((a0 & 0x03U) << 16) | (a1 << 8) | a2;
        uint16_t count = i.ReadNtohU16();
        m_nacks.reserve(count);
        for (uint16_t k = 0; k < count; ++k)
        {
            uint32_t n0 = i.ReadU8();
            uint32_t n1 = i.ReadU8();
            uint32_t n2 = i.ReadU8();
            m_nacks.push_back(((n0 & 0x03U) << 16) | (n1 << 8) | n2);
        }
    }
    return GetSerializedSize();
}

// =========================================================================

TypeId
NrNtnRlcAm::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrNtnRlcAm")
            .SetParent<NrRlc>()
            .SetGroupName("Nr")
            .AddConstructor<NrNtnRlcAm>()
            .AddAttribute("SnFieldLength",
                          "NR TS 38.322 RLC AM sequence number bit length (12 or 18).",
                          UintegerValue(18),
                          MakeUintegerAccessor(&NrNtnRlcAm::m_snFieldLength),
                          MakeUintegerChecker<uint8_t>(12, 18))
            .AddAttribute("MaxTxBufferSize",
                          "Maximum TX buffer size in bytes (default 4 MB for high-BDP NTN).",
                          UintegerValue(4 * 1024 * 1024),
                          MakeUintegerAccessor(&NrNtnRlcAm::m_maxTxBufferSize),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("PollRetransmitTimer",
                          "t-PollRetransmit timer (must exceed NTN RTT; default 600 ms).",
                          TimeValue(MilliSeconds(600)),
                          MakeTimeAccessor(&NrNtnRlcAm::m_pollRetransmitTimerVal),
                          MakeTimeChecker())
            .AddAttribute("ReassemblyTimer",
                          "t-Reassembly timer (default 200 ms).",
                          TimeValue(MilliSeconds(200)),
                          MakeTimeAccessor(&NrNtnRlcAm::m_reassemblyTimerVal),
                          MakeTimeChecker())
            .AddAttribute("StatusProhibitTimer",
                          "t-StatusProhibit timer (default 50 ms).",
                          TimeValue(MilliSeconds(50)),
                          MakeTimeAccessor(&NrNtnRlcAm::m_statusProhibitTimerVal),
                          MakeTimeChecker())
            .AddAttribute("BufferStatusReportTimer",
                          "Periodic BSR timer while TX/RETX/STATUS pending.",
                          TimeValue(MilliSeconds(20)),
                          MakeTimeAccessor(&NrNtnRlcAm::m_bsrTimerVal),
                          MakeTimeChecker())
            .AddAttribute("PollPdu",
                          "pollPDU threshold before setting P bit.",
                          UintegerValue(16),
                          MakeUintegerAccessor(&NrNtnRlcAm::m_pollPdu),
                          MakeUintegerChecker<uint32_t>(1))
            .AddAttribute("PollByte",
                          "pollByte threshold before setting P bit.",
                          UintegerValue(25000),
                          MakeUintegerAccessor(&NrNtnRlcAm::m_pollByte),
                          MakeUintegerChecker<uint32_t>(1))
            .AddAttribute("MaxRetxThreshold",
                          "maxRetxThreshold before declaring RLC max-retx failure.",
                          UintegerValue(8),
                          MakeUintegerAccessor(&NrNtnRlcAm::m_maxRetxThreshold),
                          MakeUintegerChecker<uint32_t>(1));
    return tid;
}

NrNtnRlcAm::NrNtnRlcAm()
{
    NS_LOG_FUNCTION(this);
}

NrNtnRlcAm::~NrNtnRlcAm()
{
    NS_LOG_FUNCTION(this);
}

void
NrNtnRlcAm::DoDispose()
{
    m_pollRetransmitTimer.Cancel();
    m_reassemblyTimer.Cancel();
    m_statusProhibitTimer.Cancel();
    m_bsrTimer.Cancel();
    m_maxRetxReachedEvent.Cancel();
    m_txQueue.clear();
    m_txQueueBytes = 0;
    m_txedMap.clear();
    m_retxSnQueue.clear();
    m_retxBytes = 0;
    m_rxMap.clear();
    m_pollRetransmitPending = false;
    m_statusTriggered = false;
    m_maxRetxReachedNotified = false;
    NrRlc::DoDispose();
}

uint32_t
NrNtnRlcAm::GetSnModulus() const
{
    return (m_snFieldLength >= 18) ? 262144U : 4096U;
}

uint32_t
NrNtnRlcAm::GetWindowSize() const
{
    return GetSnModulus() / 2U;
}

uint32_t
NrNtnRlcAm::GetTxNext() const
{
    return m_txNext;
}

uint32_t
NrNtnRlcAm::GetTxNextAck() const
{
    return m_txNextAck;
}

uint32_t
NrNtnRlcAm::SnDist(uint32_t a, uint32_t base) const
{
    const uint32_t mod = GetSnModulus();
    return (a + mod - base) % mod;
}

bool
NrNtnRlcAm::SnLessThan(uint32_t a, uint32_t b, uint32_t base) const
{
    return SnDist(a, base) < SnDist(b, base);
}

void
NrNtnRlcAm::DoTransmitPdcpPdu(Ptr<Packet> p)
{
    NS_LOG_FUNCTION(this << p->GetSize());
    if (m_txQueueBytes + p->GetSize() > m_maxTxBufferSize)
    {
        NS_LOG_WARN("NrNtnRlcAm TX buffer full; dropping SDU of " << p->GetSize() << " B");
        return;
    }
    m_txQueue.push_back(PendingSdu{p, Simulator::Now(), 0});
    m_txQueueBytes += p->GetSize();
    SendBufferStatusReport();
    if (!m_bsrTimer.IsPending())
    {
        m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
    }
}

void
NrNtnRlcAm::SendBufferStatusReport()
{
    if (!m_macSapProvider)
    {
        return;
    }
    const bool is18 = (m_snFieldLength >= 18);
    const bool frontSegmented = (!m_txQueue.empty() && m_txQueue.front().offset > 0U);
    NrMacSapProvider::BufferStatusReportParameters r{};
    r.rnti = m_rnti;
    r.lcid = m_lcid;
    // Include RLC AM DATA PDU header overhead per queued SDU (and SO header when the
    // head SDU is partially transmitted) per 3GPP TS 38.322 Sec. 5.5.
    r.txQueueSize = TxQueueBsrBytes(m_txQueueBytes, m_txQueue.size(), frontSegmented, is18);
    r.txQueueHolDelay = m_txQueue.empty()
                            ? 0
                            : static_cast<uint16_t>(
                                  (Simulator::Now() - m_txQueue.front().arrivalTime).GetMilliSeconds());
    // Exclude unacked in-flight m_txedMap from retxQueueSize (no phantom BSR under long NTN RTT),
    // while including RLC AM header overhead for queued retransmissions (3GPP TS 38.322 Sec. 5.5).
    r.retxQueueSize = m_retxBytes;
    r.retxQueueHolDelay = 0;

    uint16_t statusPduSize = 0U;
    if (m_statusTriggered && !m_statusProhibitTimer.IsPending())
    {
        // TS 38.322 Sec. 5.5: estimate the exact STATUS PDU size (6 B fixed header + 3 B per
        // missing or incomplete SDU in [RX_Next, RX_Highest_Status)).
        const uint32_t span = SnDist(m_rxHighestStatus, m_rxNext);
        uint32_t completeInRange = 0U;
        if (span > 0U)
        {
            if (m_rxNext < m_rxHighestStatus)
            {
                for (auto it = m_rxMap.lower_bound(m_rxNext);
                     it != m_rxMap.end() && it->first < m_rxHighestStatus;
                     ++it)
                {
                    if (it->second.complete)
                    {
                        ++completeInRange;
                    }
                }
            }
            else
            {
                for (auto it = m_rxMap.lower_bound(m_rxNext); it != m_rxMap.end(); ++it)
                {
                    if (it->second.complete)
                    {
                        ++completeInRange;
                    }
                }
                for (auto it = m_rxMap.begin();
                     it != m_rxMap.end() && it->first < m_rxHighestStatus;
                     ++it)
                {
                    if (it->second.complete)
                    {
                        ++completeInRange;
                    }
                }
            }
        }
        const uint32_t missingCount = (span >= completeInRange) ? (span - completeInRange) : 0U;
        const uint32_t cappedNacks = std::min<uint32_t>(missingCount, 0xFFFFU);
        const uint64_t exactBytes = 6ULL + static_cast<uint64_t>(cappedNacks) * 3ULL;
        statusPduSize = static_cast<uint16_t>(
            std::min<uint64_t>(exactBytes, std::numeric_limits<uint16_t>::max()));
    }
    r.statusPduSize = statusPduSize;

    m_macSapProvider->BufferStatusReport(r);
}

uint32_t
NrNtnRlcAm::SendStatusPdu(uint32_t maxBytes,
                          const NrMacSapUser::TxOpportunityParameters& txOpParams)
{
    if (!m_macSapProvider)
    {
        return 0;
    }

    NrNtnRlcAmHeader hdr;
    hdr.SetControlPdu(m_snFieldLength >= 18);
    if (hdr.GetSerializedSize() > maxBytes)
    {
        return 0;
    }

    const uint32_t mod = GetSnModulus();
    uint32_t sn = m_rxNext;
    // TS 38.322 Sec. 5.3.4 and 6.2.3.14: report missing SDUs in [RX_Next, RX_Highest_Status)
    // while NACKs fit, and set ACK_SN to the next not-received SDU not reported as missing.
    while (sn != m_rxHighestStatus)
    {
        auto it = m_rxMap.find(sn);
        const bool isComplete = (it != m_rxMap.end() && it->second.complete);
        if (!isComplete)
        {
            if (hdr.GetSerializedSize() + 3 > maxBytes || hdr.GetNacks().size() >= 0xFFFFU)
            {
                break;
            }
            hdr.PushNack(sn);
        }
        sn = (sn + 1) % mod;
    }

    // TS 38.322 Sec. 5.3.4: when missing SDUs exist in [RX_Next, RX_Highest_Status) but maxBytes
    // cannot fit even one NACK (6-8 B), do not emit a zero-progress 0-NACK ACK_SN=RX_Next STATUS
    // PDU that would clear m_statusTriggered and arm t-StatusProhibit while suppressing NACKs.
    if (sn != m_rxHighestStatus && sn == m_rxNext && hdr.GetNacks().empty())
    {
        return 0;
    }

    hdr.SetAckSn(sn);

    Ptr<Packet> pkt = Create<Packet>();
    pkt->AddHeader(hdr);
    NrRlcTag rlcTag(Simulator::Now());
    rlcTag.SetTxEntityId(m_rlcEntityId);
    pkt->AddByteTag(rlcTag, 1, hdr.GetSerializedSize());

    // Capture RLC PDU size before MAC prepends its variable-size subheader in-place.
    const uint32_t pduBytes = pkt->GetSize();
    m_statusTriggered = false;
    m_statusProhibitTimer.Cancel();
    m_statusProhibitTimer =
        Simulator::Schedule(m_statusProhibitTimerVal, &NrNtnRlcAm::ExpireStatusProhibitTimer, this);

    NrMacSapProvider::TransmitPduParameters macTx{};
    macTx.pdu = pkt;
    macTx.rnti = m_rnti;
    macTx.lcid = m_lcid;
    macTx.layer = txOpParams.layer;
    macTx.harqProcessId = txOpParams.harqId;
    macTx.componentCarrierId = txOpParams.componentCarrierId;
    m_txPdu(m_rnti, m_lcid, pduBytes);
    m_macSapProvider->TransmitPdu(macTx);

    return pduBytes;
}

void
NrNtnRlcAm::DoNotifyTxOpportunity(NrMacSapUser::TxOpportunityParameters txOpParams)
{
    NS_LOG_FUNCTION(this << txOpParams.bytes);

    if (!m_macSapProvider || txOpParams.bytes == 0)
    {
        return;
    }

    // Track remaining MAC TB room (RLC PDU + per-subPDU TS 38.321 Sec. 6.2.1 NrMacHeaderVs).
    // MAC allocates txOpParams.bytes plus one variable-size subheader; bounding cumulative
    // (pdu_i + macHdr(pdu_i)) by txOpParams.bytes + macHdr(txOpParams.bytes) ensures neither
    // the MAC TB budget nor txOpParams.bytes is exceeded across multiple subPDUs.
    const uint32_t initMacHdr = MacSubheaderBytesForRlcPdu(txOpParams.bytes);
    uint32_t remainingMacBytes =
        (txOpParams.bytes <= std::numeric_limits<uint32_t>::max() - initMacHdr)
            ? (txOpParams.bytes + initMacHdr)
            : std::numeric_limits<uint32_t>::max();

    bool transmittedAny = false;
    bool scheduleMaxRetxCallback = false;

    // 1. Highest priority (3GPP TS 38.322 Sec. 5.2.3.1): STATUS PDU.
    // Continue packing RETX and NEW DATA PDUs into any remaining TB room.
    if (m_statusTriggered && !m_statusProhibitTimer.IsPending())
    {
        const uint32_t maxStatusBytes = MaxRlcPduSizeForMacRoom(remainingMacBytes);
        if (maxStatusBytes >= 6)
        {
            const uint32_t sentBytes = SendStatusPdu(maxStatusBytes, txOpParams);
            if (sentBytes > 0)
            {
                const uint32_t macUsed = sentBytes + MacSubheaderBytesForRlcPdu(sentBytes);
                remainingMacBytes =
                    (remainingMacBytes >= macUsed) ? (remainingMacBytes - macUsed) : 0;
                transmittedAny = true;
            }
        }
    }

    const bool is18 = (m_snFieldLength >= 18);

    // 2. Second priority (3GPP TS 38.322 Sec. 5.2.3.1): Retransmissions with byte-level
    // re-segmentation when the remaining TB room is smaller than the remaining SDU size.
    while (!m_retxSnQueue.empty() && m_macSapProvider)
    {
        uint32_t sn = m_retxSnQueue.front();
        auto it = m_txedMap.find(sn);
        if (it == m_txedMap.end())
        {
            m_retxSnQueue.pop_front();
            continue;
        }
        SentPdu& entry = it->second;
        const uint32_t totalLen = entry.sdu->GetSize();
        const uint32_t remLen = (totalLen > entry.retxOffset) ? (totalLen - entry.retxOffset) : 0;
        if (remLen == 0)
        {
            entry.inRetxQueue = false;
            m_retxSnQueue.pop_front();
            continue;
        }

        const uint32_t maxRlcPdu = MaxRlcPduSizeForMacRoom(remainingMacBytes);
        const bool isFirstSeg = (entry.retxOffset == 0);
        const uint32_t hdrOverhead = (is18 ? 4 : 3) + (isFirstSeg ? 0 : 2);
        if (maxRlcPdu <= hdrOverhead)
        {
            break;
        }
        const uint32_t segLen = std::min(remLen, maxRlcPdu - hdrOverhead);
        const bool isLastSeg = (entry.retxOffset + segLen >= totalLen);

        NrNtnRlcAmHeader hdr;
        hdr.SetDataPdu(is18);
        hdr.SetSequenceNumber(sn);
        if (isFirstSeg && isLastSeg)
        {
            hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_COMPLETE);
        }
        else if (isFirstSeg)
        {
            hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_FIRST);
        }
        else if (isLastSeg)
        {
            hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_LAST);
            hdr.SetSegmentOffset(static_cast<uint16_t>(entry.retxOffset));
        }
        else
        {
            hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_MIDDLE);
            hdr.SetSegmentOffset(static_cast<uint16_t>(entry.retxOffset));
        }

        const uint32_t oldRetxBytes = RetxPduBytesForEntry(totalLen, entry.retxOffset, is18);
        Ptr<Packet> seg = entry.sdu->CreateFragment(entry.retxOffset, segLen);
        entry.retxOffset += segLen;
        m_retxBytes = (m_retxBytes >= oldRetxBytes) ? (m_retxBytes - oldRetxBytes) : 0;

        if (isLastSeg)
        {
            entry.retxOffset = 0;
            entry.inRetxQueue = false;
            entry.retxCount++;
            m_retxSnQueue.pop_front();
            if (entry.retxCount >= m_maxRetxThreshold)
            {
                NS_LOG_WARN("NrNtnRlcAm reached maxRetxThreshold on SN=" << sn);
                if (!m_maxRetxReachedNotified && !m_maxRetxReachedCallback.IsNull())
                {
                    m_maxRetxReachedNotified = true;
                    scheduleMaxRetxCallback = true;
                }
            }
        }
        else
        {
            m_retxBytes += RetxPduBytesForEntry(totalLen, entry.retxOffset, is18);
        }

        // TS 38.322 Sec. 5.3.3.2 and 5.3.3.4: include a poll when buffers become empty,
        // when no new SDU can be transmitted (window stall), or after t-PollRetransmit expiry.
        const bool windowFull = (SnDist(m_txNext, m_txNextAck) >= GetWindowSize());
        const bool setPoll =
            (isLastSeg && m_retxSnQueue.empty() && (m_txQueue.empty() || windowFull)) ||
            m_pollRetransmitPending;
        hdr.SetPollingBit(setPoll);
        if (setPoll)
        {
            m_pollRetransmitPending = false;
            m_pduWithoutPoll = 0;
            m_byteWithoutPoll = 0;
            const bool partialFront = (!m_txQueue.empty() && m_txQueue.front().offset > 0);
            m_pollSn = partialFront ? m_txNext : ((m_txNext + GetSnModulus() - 1) % GetSnModulus());
            m_pollRetransmitTimer.Cancel();
            m_pollRetransmitTimer = Simulator::Schedule(m_pollRetransmitTimerVal,
                                                        &NrNtnRlcAm::ExpirePollRetransmitTimer,
                                                        this);
        }

        seg->AddHeader(hdr);
        NrRlcTag rlcTag(Simulator::Now());
        rlcTag.SetTxEntityId(m_rlcEntityId);
        seg->AddByteTag(rlcTag, 1, hdr.GetSerializedSize());

        const uint32_t pduBytes = seg->GetSize();
        NrMacSapProvider::TransmitPduParameters macTx{};
        macTx.pdu = seg;
        macTx.rnti = m_rnti;
        macTx.lcid = m_lcid;
        macTx.layer = txOpParams.layer;
        macTx.harqProcessId = txOpParams.harqId;
        macTx.componentCarrierId = txOpParams.componentCarrierId;
        m_txPdu(m_rnti, m_lcid, pduBytes);
        m_macSapProvider->TransmitPdu(macTx);

        const uint32_t macUsed = pduBytes + MacSubheaderBytesForRlcPdu(pduBytes);
        remainingMacBytes = (remainingMacBytes >= macUsed) ? (remainingMacBytes - macUsed) : 0;
        transmittedAny = true;
    }

    // 3. Third priority (3GPP TS 38.322 Sec. 5.2.3.1): New transmissions (only after the
    // retransmission queue is drained, respecting the 12/18-bit TX window).
    while (m_retxSnQueue.empty() && !m_txQueue.empty() && m_macSapProvider)
    {
        const uint32_t inFlight = SnDist(m_txNext, m_txNextAck);
        if (inFlight >= GetWindowSize())
        {
            NS_LOG_DEBUG("NrNtnRlcAm TX window stalled (inFlight=" << inFlight << ")");
            break;
        }

        PendingSdu& front = m_txQueue.front();
        const uint32_t totalLen = front.pdu->GetSize();
        if (totalLen <= front.offset)
        {
            m_txQueue.pop_front();
            continue;
        }

        const uint32_t maxRlcPdu = MaxRlcPduSizeForMacRoom(remainingMacBytes);
        const uint32_t remLen = totalLen - front.offset;
        const bool isFirstSeg = (front.offset == 0);
        const uint32_t hdrOverhead = (is18 ? 4 : 3) + (isFirstSeg ? 0 : 2);
        if (maxRlcPdu <= hdrOverhead)
        {
            break;
        }
        const uint32_t segLen = std::min(remLen, maxRlcPdu - hdrOverhead);
        const bool isLastSeg = (front.offset + segLen >= totalLen);

        const uint32_t sn = m_txNext;
        NrNtnRlcAmHeader hdr;
        hdr.SetDataPdu(is18);
        hdr.SetSequenceNumber(sn);
        if (isFirstSeg && isLastSeg)
        {
            hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_COMPLETE);
        }
        else if (isFirstSeg)
        {
            hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_FIRST);
        }
        else if (isLastSeg)
        {
            hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_LAST);
            hdr.SetSegmentOffset(static_cast<uint16_t>(front.offset));
        }
        else
        {
            hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_MIDDLE);
            hdr.SetSegmentOffset(static_cast<uint16_t>(front.offset));
        }

        Ptr<Packet> seg = front.pdu->CreateFragment(front.offset, segLen);
        front.offset += segLen;
        m_txQueueBytes = (m_txQueueBytes >= segLen) ? (m_txQueueBytes - segLen) : 0;

        if (isLastSeg)
        {
            SentPdu sent{};
            sent.sdu = front.pdu->Copy();
            sent.waitingSince = front.arrivalTime;
            m_txedMap[sn] = sent;
            m_txNext = (m_txNext + 1) % GetSnModulus();
            m_txQueue.pop_front();
        }

        m_pduWithoutPoll++;
        m_byteWithoutPoll += segLen;
        const bool windowFull = (SnDist(m_txNext, m_txNextAck) >= GetWindowSize());
        const bool setPoll = (m_pduWithoutPoll >= m_pollPdu) ||
                             (m_byteWithoutPoll >= m_pollByte) ||
                             (m_txQueue.empty() && m_retxSnQueue.empty()) || windowFull ||
                             m_pollRetransmitPending;
        hdr.SetPollingBit(setPoll);
        if (setPoll)
        {
            m_pollRetransmitPending = false;
            m_pduWithoutPoll = 0;
            m_byteWithoutPoll = 0;
            const bool partialFront = (!m_txQueue.empty() && m_txQueue.front().offset > 0);
            m_pollSn = partialFront ? m_txNext : ((m_txNext + GetSnModulus() - 1) % GetSnModulus());
            m_pollRetransmitTimer.Cancel();
            m_pollRetransmitTimer = Simulator::Schedule(m_pollRetransmitTimerVal,
                                                        &NrNtnRlcAm::ExpirePollRetransmitTimer,
                                                        this);
        }

        seg->AddHeader(hdr);
        NrRlcTag rlcTag(Simulator::Now());
        rlcTag.SetTxEntityId(m_rlcEntityId);
        seg->AddByteTag(rlcTag, 1, hdr.GetSerializedSize());

        const uint32_t pduBytes = seg->GetSize();
        NrMacSapProvider::TransmitPduParameters macTx{};
        macTx.pdu = seg;
        macTx.rnti = m_rnti;
        macTx.lcid = m_lcid;
        macTx.layer = txOpParams.layer;
        macTx.harqProcessId = txOpParams.harqId;
        macTx.componentCarrierId = txOpParams.componentCarrierId;
        m_txPdu(m_rnti, m_lcid, pduBytes);
        m_macSapProvider->TransmitPdu(macTx);

        const uint32_t macUsed = pduBytes + MacSubheaderBytesForRlcPdu(pduBytes);
        remainingMacBytes = (remainingMacBytes >= macUsed) ? (remainingMacBytes - macUsed) : 0;
        transmittedAny = true;
    }

    const bool hasPendingBuffer = (m_txQueueBytes > 0 || m_retxBytes > 0 ||
                                   (m_statusTriggered && !m_statusProhibitTimer.IsPending()));
    if (transmittedAny || hasPendingBuffer)
    {
        // TS 38.321 Sec. 5.4.5 / TS 38.322 Sec. 5.5: report updated buffer volume after
        // transmission, or restore un-transmitted volume synchronously on zero-progress
        // TxOpportunities (e.g., sub-9 B STATUS room or TX window stall).
        SendBufferStatusReport();
        if (hasPendingBuffer && !m_bsrTimer.IsPending())
        {
            m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
        }
    }

    if (scheduleMaxRetxCallback)
    {
        // TS 38.331 Sec. 5.3.10.3 / TS 38.322 Sec. 5.3.2: defer the upper-layer
        // max-retx indication via ScheduleNow so retransmission assembly, MAC
        // TransmitPdu/BSR, and UE MAC UL-DCI dispatch complete before RLF teardown.
        m_maxRetxReachedEvent = Simulator::ScheduleNow(&NrNtnRlcAm::NotifyMaxRetxReached, this);
    }
}

void
NrNtnRlcAm::DoNotifyHarqDeliveryFailure()
{
    NS_LOG_FUNCTION(this);
}

void
NrNtnRlcAm::ProcessStatusPdu(const NrNtnRlcAmHeader& hdr)
{
    const uint32_t ackSn = hdr.GetAckSn();
    const uint32_t mod = GetSnModulus();
    const uint32_t oldTxNextAck = m_txNextAck;

    // Validate ackSn lies within [m_txNextAck, m_txNext]
    const uint32_t ackDist = SnDist(ackSn, oldTxNextAck);
    if (ackDist > SnDist(m_txNext, oldTxNextAck))
    {
        return;
    }

    std::map<uint32_t, bool> nacked;
    for (uint32_t nackSn : hdr.GetNacks())
    {
        nacked[nackSn] = true;
    }

    // Acknowledge all SNs in [m_txNextAck, ackSn) that are not NACKed
    const bool is18 = (m_snFieldLength >= 18);
    const bool hadRetx = (!m_retxSnQueue.empty() || m_retxBytes > 0U);
    bool erasedAny = false;
    std::vector<Ptr<Packet>> ackedSdus;
    uint32_t sn = oldTxNextAck;
    while (sn != ackSn)
    {
        auto it = m_txedMap.find(sn);
        if (nacked.count(sn) > 0)
        {
            if (it != m_txedMap.end() && !it->second.inRetxQueue)
            {
                it->second.inRetxQueue = true;
                it->second.retxOffset = 0;
                m_retxSnQueue.push_back(sn);
                const uint32_t sduSize = it->second.sdu ? it->second.sdu->GetSize() : 0U;
                m_retxBytes += RetxPduBytesForEntry(sduSize, 0U, is18);
            }
        }
        else if (it != m_txedMap.end())
        {
            if (it->second.inRetxQueue)
            {
                const uint32_t sduSize = it->second.sdu ? it->second.sdu->GetSize() : 0U;
                const uint32_t queuedBytes =
                    RetxPduBytesForEntry(sduSize, it->second.retxOffset, is18);
                m_retxBytes = (m_retxBytes >= queuedBytes) ? (m_retxBytes - queuedBytes) : 0;
            }
            if (it->second.sdu)
            {
                ackedSdus.push_back(it->second.sdu);
            }
            m_txedMap.erase(it);
            erasedAny = true;
        }
        sn = (sn + 1) % mod;
    }

    if (erasedAny && !m_retxSnQueue.empty())
    {
        m_retxSnQueue.erase(
            std::remove_if(m_retxSnQueue.begin(),
                           m_retxSnQueue.end(),
                           [this](uint32_t queuedSn) {
                               return m_txedMap.find(queuedSn) == m_txedMap.end();
                           }),
            m_retxSnQueue.end());
    }
    if (m_retxSnQueue.empty())
    {
        m_retxBytes = 0U;
    }

    // TS 38.322 Sec. 5.2.3.1.1: advance TX_Next_Ack to the smallest unacked SN in
    // [TX_Next_Ack, TX_Next].
    while (m_txNextAck != m_txNext && m_txedMap.find(m_txNextAck) == m_txedMap.end())
    {
        m_txNextAck = (m_txNextAck + 1) % mod;
    }

    // TS 38.322 Sec. 5.3.3.3: stop and reset t-PollRetransmit if the STATUS PDU
    // positively or negatively acknowledges POLL_SN, or if all unacked PDUs are acked.
    const bool pollSnCovered =
        (SnDist(m_pollSn, oldTxNextAck) < ackDist) ||
        (SnDist(m_txNextAck, m_pollSn) > 0 && SnDist(m_txNextAck, m_pollSn) <= GetWindowSize());
    if (pollSnCovered || m_txNextAck == m_txNext)
    {
        m_pollRetransmitTimer.Cancel();
        m_pollRetransmitPending = false;
    }

    const bool retxDrained = hadRetx && m_retxSnQueue.empty();
    const bool hasPendingBuffer = (m_txQueueBytes > 0 || m_retxBytes > 0 ||
                                   (m_statusTriggered && !m_statusProhibitTimer.IsPending()));
    if (!m_retxSnQueue.empty() || (m_txNextAck != oldTxNextAck && !m_txQueue.empty()) ||
        retxDrained)
    {
        // TS 38.322 Sec. 5.2.3.1.1 & 5.5 / TS 38.321 Sec. 5.4.5: report updated buffer volume,
        // including an explicit zero BSR when a positive STATUS ACK drains the RETX queue to 0,
        // so MAC/scheduler drops stale RETX occupancy instead of scheduling phantom grants.
        SendBufferStatusReport();
        if (hasPendingBuffer)
        {
            if (!m_bsrTimer.IsPending())
            {
                m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
            }
        }
        else
        {
            m_bsrTimer.Cancel();
        }
    }

    if (m_rlcSapUser != nullptr)
    {
        for (const auto& sdu : ackedSdus)
        {
            m_rlcSapUser->NotifyTxPduDelivered(sdu);
        }
    }
}

void
NrNtnRlcAm::DeliverContiguousRxSdus()
{
    const uint32_t mod = GetSnModulus();
    while (true)
    {
        auto it = m_rxMap.find(m_rxNext);
        if (it == m_rxMap.end() || !it->second.complete)
        {
            break;
        }
        if (m_rlcSapUser && it->second.assembledSdu)
        {
            m_rlcSapUser->ReceivePdcpPdu(it->second.assembledSdu);
        }
        m_rxMap.erase(it);
        m_rxNext = (m_rxNext + 1) % mod;
    }
}

void
NrNtnRlcAm::DoReceivePdu(NrMacSapUser::ReceivePduParameters rxPduParams)
{
    NS_LOG_FUNCTION(this << m_rnti << static_cast<uint32_t>(m_lcid) << rxPduParams.p->GetSize());

    Ptr<Packet> p = rxPduParams.p;
    NrRlcTag rlcTag;
    Time delay(0);
    if (p->FindFirstMatchingByteTag(rlcTag))
    {
        // Discard old-epoch PDUs and re-establish the RX side on peer epoch change
        // (3GPP TS 38.322 Sec. 5.1.2).
        if (!AcceptPduFromPeerEntity(rlcTag.GetTxEntityId()))
        {
            return;
        }
        delay = Simulator::Now() - rlcTag.GetSenderTimestamp();
    }
    m_rxPdu(m_rnti, m_lcid, p->GetSize(), delay.GetNanoSeconds());

    NrNtnRlcAmHeader hdr;
    p->RemoveHeader(hdr);

    if (!hdr.IsDataPdu())
    {
        ProcessStatusPdu(hdr);
        return;
    }

    const uint32_t sn = hdr.GetSequenceNumber();
    const uint32_t dist = SnDist(sn, m_rxNext);
    if (dist >= GetWindowSize())
    {
        // Duplicate or outside RX window: trigger status if polled
        if (hdr.GetPollingBit())
        {
            m_statusTriggered = true;
            if (!m_statusProhibitTimer.IsPending())
            {
                SendBufferStatusReport();
                if (!m_bsrTimer.IsPending())
                {
                    m_bsrTimer =
                        Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
                }
            }
        }
        return;
    }

    const uint32_t oldRxNext = m_rxNext;
    const uint32_t oldRxHighestStatus = m_rxHighestStatus;
    RxAssemblyEntry& entry = m_rxMap[sn];
    const bool wasComplete = entry.complete;
    if (!entry.complete)
    {
        if (hdr.GetSegmentationInfo() == NrNtnRlcAmHeader::SI_COMPLETE)
        {
            entry.assembledSdu = p->Copy();
            entry.complete = true;
            entry.segments.clear();
        }
        else
        {
            const uint16_t so = (hdr.GetSegmentationInfo() == NrNtnRlcAmHeader::SI_FIRST)
                                    ? 0
                                    : hdr.GetSegmentOffset();
            auto segIt = entry.segments.find(so);
            if (segIt == entry.segments.end() || p->GetSize() > segIt->second->GetSize())
            {
                entry.segments[so] = p->Copy();
            }
            if (hdr.GetSegmentationInfo() == NrNtnRlcAmHeader::SI_LAST)
            {
                entry.hasLast = true;
                entry.expectedTotalBytes = static_cast<uint32_t>(so) + p->GetSize();
            }
            if (entry.hasLast)
            {
                // Merge byte segments in offset order, trimming overlaps produced by
                // re-segmentation across differing grant sizes (TS 38.322 Sec. 5.2.3.2.2).
                uint32_t cursor = 0;
                Ptr<Packet> assembled = Create<Packet>();
                bool contiguous = true;
                for (const auto& [off, segPkt] : entry.segments)
                {
                    const uint32_t segSize = segPkt->GetSize();
                    if (off > cursor)
                    {
                        contiguous = false;
                        break;
                    }
                    const uint32_t segEnd = static_cast<uint32_t>(off) + segSize;
                    if (segEnd <= cursor)
                    {
                        continue;
                    }
                    const uint32_t skip = cursor - static_cast<uint32_t>(off);
                    if (skip == 0)
                    {
                        assembled->AddAtEnd(segPkt->Copy());
                    }
                    else
                    {
                        assembled->AddAtEnd(segPkt->CreateFragment(skip, segSize - skip));
                    }
                    cursor = segEnd;
                }
                if (contiguous && cursor == entry.expectedTotalBytes)
                {
                    entry.assembledSdu = assembled;
                    entry.complete = true;
                    entry.segments.clear();
                }
            }
        }
    }

    const bool becameComplete = (!wasComplete && entry.complete);

    const uint32_t mod = GetSnModulus();
    const uint32_t nextAfterSn = (sn + 1) % mod;
    if (SnDist(nextAfterSn, m_rxNext) > SnDist(m_rxNextHighest, m_rxNext))
    {
        m_rxNextHighest = nextAfterSn;
    }

    // TS 38.322 Sec. 5.2.3.2.3: advance RX_Highest_Status when its SDU becomes complete
    // (must run before DeliverContiguousRxSdus erases delivered entries from m_rxMap).
    if (entry.complete && sn == m_rxHighestStatus)
    {
        while (m_rxHighestStatus != m_rxNextHighest)
        {
            auto it = m_rxMap.find(m_rxHighestStatus);
            if (it == m_rxMap.end() || !it->second.complete)
            {
                break;
            }
            m_rxHighestStatus = (m_rxHighestStatus + 1) % mod;
        }
    }

    DeliverContiguousRxSdus();

    // Manage t-Reassembly (TS 38.322 Sec. 5.2.3.2.3)
    if (m_reassemblyTimer.IsPending())
    {
        const uint32_t trigDist = SnDist(m_rxNextStatusTrigger, m_rxNext);
        if (trigDist == 0 || trigDist > GetWindowSize())
        {
            m_reassemblyTimer.Cancel();
        }
    }
    if (!m_reassemblyTimer.IsPending() && m_rxNextHighest != m_rxNext)
    {
        m_rxNextStatusTrigger = m_rxNextHighest;
        m_reassemblyTimer =
            Simulator::Schedule(m_reassemblyTimerVal, &NrNtnRlcAm::ExpireReassemblyTimer, this);
    }

    if (hdr.GetPollingBit())
    {
        m_statusTriggered = true;
        if (!m_statusProhibitTimer.IsPending())
        {
            SendBufferStatusReport();
            if (!m_bsrTimer.IsPending())
            {
                m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
            }
        }
    }
    else if (m_statusTriggered && !m_statusProhibitTimer.IsPending() && becameComplete &&
             (m_rxNext != oldRxNext || m_rxHighestStatus != oldRxHighestStatus ||
              SnDist(sn, oldRxNext) < SnDist(oldRxHighestStatus, oldRxNext)))
    {
        SendBufferStatusReport();
        if (!m_bsrTimer.IsPending())
        {
            m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
        }
    }
}

void
NrNtnRlcAm::Reestablish()
{
    NS_LOG_FUNCTION(this << m_rnti << static_cast<uint32_t>(m_lcid));

    m_pollRetransmitTimer.Cancel();
    m_bsrTimer.Cancel();
    m_maxRetxReachedEvent.Cancel();

    m_txQueue.clear();
    m_txQueueBytes = 0;
    m_txedMap.clear();
    m_retxSnQueue.clear();
    m_retxBytes = 0;

    m_txNextAck = 0;
    m_txNext = 0;
    m_pollSn = 0;
    m_pduWithoutPoll = 0;
    m_byteWithoutPoll = 0;
    m_pollRetransmitPending = false;
    m_maxRetxReachedNotified = false;

    m_statusTriggered = false;
    ReestablishRxSide();
    ResetEntityEpoch();
    SendBufferStatusReport();
}

void
NrNtnRlcAm::ReestablishRxSide()
{
    NS_LOG_FUNCTION(this << m_rnti << static_cast<uint32_t>(m_lcid));

    const bool hadPendingStatus = (m_statusTriggered && !m_statusProhibitTimer.IsPending());
    m_rxMap.clear();
    m_rxNext = 0;
    m_rxHighestStatus = 0;
    m_rxNextHighest = 0;
    m_rxNextStatusTrigger = 0;
    m_statusTriggered = false;
    m_reassemblyTimer.Cancel();
    m_statusProhibitTimer.Cancel();

    if (hadPendingStatus)
    {
        SendBufferStatusReport();
    }
}

void
NrNtnRlcAm::ExpirePollRetransmitTimer()
{
    NS_LOG_FUNCTION(this);
    if (m_txNextAck == m_txNext)
    {
        return;
    }

    // TS 38.322 Sec. 5.3.3.4: include a poll in the next transmitted AMD PDU.
    m_pollRetransmitPending = true;

    // TS 38.322 Sec. 5.3.3.4: if both transmission and retransmission buffers are empty,
    // or if no new RLC SDU can be transmitted due to window stalling, consider an
    // unacknowledged RLC SDU for retransmission.
    const bool buffersEmpty = m_txQueue.empty() && m_retxSnQueue.empty();
    const bool windowStalled = (SnDist(m_txNext, m_txNextAck) >= GetWindowSize());
    if ((buffersEmpty || windowStalled) && m_retxSnQueue.empty())
    {
        auto it = m_txedMap.find(m_txNextAck);
        if (it == m_txedMap.end())
        {
            const uint32_t lastSn = (m_txNext + GetSnModulus() - 1) % GetSnModulus();
            it = m_txedMap.find(lastSn);
            if (it == m_txedMap.end() && !m_txedMap.empty())
            {
                it = m_txedMap.begin();
            }
        }
        if (it != m_txedMap.end() && !it->second.inRetxQueue)
        {
            it->second.inRetxQueue = true;
            it->second.retxOffset = 0;
            m_retxSnQueue.push_back(it->first);
            const uint32_t sduSize = it->second.sdu ? it->second.sdu->GetSize() : 0U;
            m_retxBytes += RetxPduBytesForEntry(sduSize, 0U, m_snFieldLength >= 18);
        }
    }

    SendBufferStatusReport();
    if (!m_bsrTimer.IsPending() &&
        (m_txQueueBytes > 0 || m_retxBytes > 0 ||
         (m_statusTriggered && !m_statusProhibitTimer.IsPending())))
    {
        m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
    }
}

void
NrNtnRlcAm::ExpireReassemblyTimer()
{
    NS_LOG_FUNCTION(this);
    const uint32_t mod = GetSnModulus();

    // TS 38.322 Sec. 5.2.3.2.4: update RX_Highest_Status to the SN of the first RLC SDU
    // with SN >= RX_Next_Status_Trigger for which not all bytes have been received.
    const uint32_t trigDist = SnDist(m_rxNextStatusTrigger, m_rxNext);
    const uint32_t highestStatusDist = SnDist(m_rxHighestStatus, m_rxNext);
    const uint32_t nextHighestDist = SnDist(m_rxNextHighest, m_rxNext);
    if (trigDist <= nextHighestDist && trigDist > highestStatusDist)
    {
        m_rxHighestStatus = m_rxNextStatusTrigger;
    }
    while (m_rxHighestStatus != m_rxNextHighest)
    {
        auto it = m_rxMap.find(m_rxHighestStatus);
        if (it == m_rxMap.end() || !it->second.complete)
        {
            break;
        }
        m_rxHighestStatus = (m_rxHighestStatus + 1) % mod;
    }

    m_statusTriggered = true;
    if (!m_statusProhibitTimer.IsPending())
    {
        SendBufferStatusReport();
        if (!m_bsrTimer.IsPending())
        {
            m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
        }
    }

    if (SnDist(m_rxNextHighest, m_rxNext) > SnDist(m_rxHighestStatus, m_rxNext))
    {
        m_rxNextStatusTrigger = m_rxNextHighest;
        m_reassemblyTimer =
            Simulator::Schedule(m_reassemblyTimerVal, &NrNtnRlcAm::ExpireReassemblyTimer, this);
    }
}

void
NrNtnRlcAm::ExpireStatusProhibitTimer()
{
    NS_LOG_FUNCTION(this);
    if (m_statusTriggered)
    {
        SendBufferStatusReport();
        if (!m_bsrTimer.IsPending())
        {
            m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
        }
    }
}

void
NrNtnRlcAm::ExpireBsrTimer()
{
    if (m_txQueueBytes > 0 || m_retxBytes > 0 ||
        (m_statusTriggered && !m_statusProhibitTimer.IsPending()))
    {
        SendBufferStatusReport();
        m_bsrTimer = Simulator::Schedule(m_bsrTimerVal, &NrNtnRlcAm::ExpireBsrTimer, this);
    }
}

void
NrNtnRlcAm::NotifyMaxRetxReached()
{
    NS_LOG_FUNCTION(this);
    if (!m_maxRetxReachedCallback.IsNull())
    {
        // Copy the callback to the stack before invoking it because the target
        // (e.g. RLF teardown) may dispose and destroy this RLC entity synchronously.
        Callback<void> cb = m_maxRetxReachedCallback;
        cb();
    }
}

} // namespace ns3
