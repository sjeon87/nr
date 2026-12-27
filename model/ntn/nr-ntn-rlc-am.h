// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_RLC_AM_H
#define NR_NTN_RLC_AM_H

#include "ns3/event-id.h"
#include "ns3/header.h"
#include "ns3/nr-export.h"
#include "ns3/nr-rlc.h"
#include "ns3/nstime.h"

#include <cstdint>
#include <deque>
#include <map>
#include <vector>

namespace ns3
{

/**
 * @ingroup nr
 * @brief 3GPP TS 38.322 NR RLC AM Header supporting 12-bit and 18-bit Sequence Numbers
 *        with byte-level segmentation / re-segmentation (SO field) and STATUS NACK lists.
 */
class NR_EXPORT NrNtnRlcAmHeader : public Header
{
  public:
    enum FrameType : uint8_t
    {
        CONTROL_PDU = 0,
        DATA_PDU = 1
    };

    enum SegmentationInfo : uint8_t
    {
        SI_COMPLETE = 0, //!< Complete RLC SDU
        SI_FIRST = 1,    //!< First segment of an RLC SDU
        SI_LAST = 2,     //!< Last segment of an RLC SDU
        SI_MIDDLE = 3    //!< Middle segment of an RLC SDU
    };

    NrNtnRlcAmHeader() = default;
    ~NrNtnRlcAmHeader() override = default;

    static TypeId GetTypeId();
    TypeId GetInstanceTypeId() const override;
    void Print(std::ostream& os) const override;
    uint32_t GetSerializedSize() const override;
    void Serialize(Buffer::Iterator start) const override;
    uint32_t Deserialize(Buffer::Iterator start) override;

    void SetDataPdu(bool is18BitSn);
    void SetControlPdu(bool is18BitSn);
    bool IsDataPdu() const;
    bool Is18BitSn() const;

    void SetPollingBit(bool p);
    bool GetPollingBit() const;

    void SetSegmentationInfo(SegmentationInfo si);
    SegmentationInfo GetSegmentationInfo() const;

    void SetSequenceNumber(uint32_t sn);
    uint32_t GetSequenceNumber() const;

    void SetSegmentOffset(uint16_t so);
    uint16_t GetSegmentOffset() const;

    void SetAckSn(uint32_t ackSn);
    uint32_t GetAckSn() const;

    void PushNack(uint32_t nackSn);
    const std::vector<uint32_t>& GetNacks() const;

  private:
    bool m_isData{true};
    bool m_is18BitSn{true};
    bool m_poll{false};
    SegmentationInfo m_si{SI_COMPLETE};
    uint32_t m_sn{0};
    uint16_t m_so{0};
    uint32_t m_ackSn{0};
    std::vector<uint32_t> m_nacks;
};

/**
 * @ingroup nr
 * @brief 3GPP TS 38.322 NR RLC Acknowledged Mode (AM) tailored for high-BDP NTN (LEO/MEO/GEO).
 *
 * Key capabilities beyond legacy LTE 10-bit NrRlcAm:
 *  - 12-bit (window 2,048) and 18-bit (window 131,072) sequence numbers using sparse storage
 *    so GEO 100+ Mbps links (and HARQ-disabled mode) never stall on window wrap.
 *  - Configurable PollPdu, PollByte, MaxRetxThreshold, PollRetransmitTimer, ReorderingTimer
 *    (t-Reassembly), StatusProhibitTimer, and multi-MB MaxTxBufferSize.
 *  - Full PDU segmentation and re-segmentation (SO field) when UL/DL grants shrink at low elevation.
 *  - No phantom BSR (excludes unacked in-flight txedBuffer from retxQueueSize).
 */
class NR_EXPORT NrNtnRlcAm : public NrRlc
{
  public:
    static TypeId GetTypeId();

    NrNtnRlcAm();
    ~NrNtnRlcAm() override;
    void DoDispose() override;

    // NrRlcSapProvider
    void DoTransmitPdcpPdu(Ptr<Packet> p) override;

    // NrMacSapUser
    void DoNotifyTxOpportunity(NrMacSapUser::TxOpportunityParameters txOpParams) override;
    void DoNotifyHarqDeliveryFailure() override;
    void DoReceivePdu(NrMacSapUser::ReceivePduParameters rxPduParams) override;

    void Reestablish() override;
    void ReestablishRxSide() override;

    uint32_t GetWindowSize() const;
    uint32_t GetSnModulus() const;
    uint32_t GetTxNext() const;
    uint32_t GetTxNextAck() const;

  private:
    struct PendingSdu
    {
        Ptr<Packet> pdu;
        Time arrivalTime;
        uint32_t offset{0}; //!< Next byte offset to segment from this SDU
    };

    struct SentPdu
    {
        Ptr<Packet> sdu;        //!< Full SDU payload associated with this SN
        Time waitingSince;
        uint32_t retxCount{0};
        uint32_t retxOffset{0}; //!< Byte offset for re-segmentation when grant < remaining
        bool inRetxQueue{false};
    };

    struct RxAssemblyEntry
    {
        std::map<uint16_t, Ptr<Packet>> segments; //!< Segment offset -> bytes
        bool hasLast{false};
        uint32_t expectedTotalBytes{0};
        bool complete{false};
        Ptr<Packet> assembledSdu;
    };

    bool SnLessThan(uint32_t a, uint32_t b, uint32_t base) const;
    uint32_t SnDist(uint32_t a, uint32_t base) const;
    void SendBufferStatusReport();

    /**
     * Build and transmit a 3GPP TS 38.322 STATUS PDU fitting within @p maxBytes.
     *
     * @param maxBytes Maximum serialized RLC STATUS PDU size in bytes.
     * @param txOpParams Transmission opportunity parameters from MAC.
     * @return Serialized RLC STATUS PDU size in bytes, or 0 if not transmitted.
     */
    uint32_t SendStatusPdu(uint32_t maxBytes,
                           const NrMacSapUser::TxOpportunityParameters& txOpParams);

    void ProcessStatusPdu(const NrNtnRlcAmHeader& hdr);
    void DeliverContiguousRxSdus();
    void ExpirePollRetransmitTimer();
    void ExpireReassemblyTimer();
    void ExpireStatusProhibitTimer();
    void ExpireBsrTimer();

    /**
     * @brief Invoke the max-retransmission callback outside DoNotifyTxOpportunity().
     */
    void NotifyMaxRetxReached();

    uint8_t m_snFieldLength{18};      //!< 12 or 18 bits (TS 38.322)
    uint32_t m_maxTxBufferSize{4 * 1024 * 1024}; //!< Default 4 MB for high-BDP NTN
    Time m_pollRetransmitTimerVal{MilliSeconds(600)};
    Time m_reassemblyTimerVal{MilliSeconds(200)};
    Time m_statusProhibitTimerVal{MilliSeconds(50)};
    Time m_bsrTimerVal{MilliSeconds(20)};
    uint32_t m_pollPdu{16};
    uint32_t m_pollByte{25000};
    uint32_t m_maxRetxThreshold{8};

    std::deque<PendingSdu> m_txQueue;
    uint32_t m_txQueueBytes{0};

    std::map<uint32_t, SentPdu> m_txedMap; //!< Unacked PDUs keyed by SN
    std::deque<uint32_t> m_retxSnQueue;    //!< SNs awaiting retransmission
    uint32_t m_retxBytes{0};

    std::map<uint32_t, RxAssemblyEntry> m_rxMap; //!< Out-of-order / partial RX SDUs keyed by SN

    uint32_t m_txNextAck{0}; //!< TX_Next_Ack (VT(A))
    uint32_t m_txNext{0};    //!< TX_Next (VT(S))
    uint32_t m_pollSn{0};
    uint32_t m_pduWithoutPoll{0};
    uint32_t m_byteWithoutPoll{0};
    bool m_pollRetransmitPending{false}; ///< Poll pending due to t-PollRetransmit expiry

    uint32_t m_rxNext{0};              //!< RX_Next (VR(R))
    uint32_t m_rxHighestStatus{0};     ///< RX_Highest_Status (VR(MS))
    uint32_t m_rxNextHighest{0};       //!< RX_Next_Highest (VR(H))
    uint32_t m_rxNextStatusTrigger{0}; //!< RX_Next_Status_Trigger (VR(X))
    bool m_statusTriggered{false};

    EventId m_pollRetransmitTimer;
    EventId m_reassemblyTimer;
    EventId m_statusProhibitTimer;
    EventId m_bsrTimer;
    /// Set once maxRetxThreshold has been reached so the RLF indication fires at most once
    /// per RLC entity until re-establishment.
    bool m_maxRetxReachedNotified{false};
    EventId m_maxRetxReachedEvent; ///< Deferred max-retx RLF indication event
};

} // namespace ns3

#endif // NR_NTN_RLC_AM_H
