// Copyright (c) 2011 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only
//
// Author: Manuel Requena <manuel.requena@cttc.es>

#ifndef NR_RLC_AM_H
#define NR_RLC_AM_H

#include "nr-rlc-sequence-number.h"
#include "nr-rlc.h"

#include "ns3/event-id.h"
#include "ns3/nr-export.h"

#include <map>
#include <vector>

namespace ns3
{

/**
 * LTE RLC Acknowledged Mode (AM), see 3GPP TS 36.322
 */
class NR_EXPORT NrRlcAm : public NrRlc
{
  public:
    NrRlcAm();
    ~NrRlcAm() override;
    /**
     * @brief Get the type ID.
     * @return the object TypeId
     */
    static TypeId GetTypeId();
    void DoDispose() override;

    /**
     * RLC SAP
     *
     * @param p packet
     */
    void DoTransmitPdcpPdu(Ptr<Packet> p) override;

    /**
     * MAC SAP
     *
     * @param txOpParams the NrMacSapUser::TxOpportunityParameters
     */
    void DoNotifyTxOpportunity(NrMacSapUser::TxOpportunityParameters txOpParams) override;
    /**
     * Notify HARQ delivery failure
     */
    void DoNotifyHarqDeliveryFailure() override;
    void DoReceivePdu(NrMacSapUser::ReceivePduParameters rxPduParams) override;

    /**
     * @brief Re-establish this AM RLC entity (3GPP TS 38.322 Sec. 5.1.2).
     *
     * Cancels all TX/RX timers, clears TX/retx/txed/RX buffers, resets all TX and RX
     * sequence number state variables to 0, resets the peer entity ID, bumps the local
     * entity ID, and reports a zeroed BSR to MAC for this LCID.
     */
    void Reestablish() override;

  private:
    /**
     * This method will schedule a timeout at WaitReplyTimeout interval
     * in the future, unless a timer is already running for the cache,
     * in which case this method does nothing.
     */
    void ExpireReorderingTimer();
    /// Expire poll retransmitter
    void ExpirePollRetransmitTimer();
    /// Expire BSR timer
    void ExpireBsrTimer();

    /**
     * method called when the T_status_prohibit timer expires
     *
     */
    void ExpireStatusProhibitTimer();

    /**
     * method called when the T_status_prohibit timer expires
     *
     * @param seqNumber nr::SequenceNumber10
     * @returns true is inside receiving window
     */
    bool IsInsideReceivingWindow(nr::SequenceNumber10 seqNumber);
    //
    //   void ReassembleOutsideWindow ();
    //   void ReassembleSnLessThan (uint16_t seqNumber);
    //

    void ReestablishRxSide() override;

    /**
     * Reassemble and deliver
     *
     * @param packet the packet
     */
    void ReassembleAndDeliver(Ptr<Packet> packet);

    /**
     * Buffer status report
     */
    void DoTransmitBufferStatusReport();

    /**
     * @brief Invoke the max-retransmission callback outside DoNotifyTxOpportunity().
     */
    void NotifyMaxRetxReached();

  private:
    /// Grant the STATUS PDU robustness test access to private transmit window state
    friend class NrRlcAmStaleStatusTestCase;
    /// Grant the reassembly resynchronisation regression test access to private reassembly state
    friend class NrRlcAmReassemblyResyncTestCase;

    /**
     * @brief Store an incoming (from layer above us) PDU, waiting to transmit it
     */
    struct NR_EXPORT TxPdu
    {
        /**
         * @brief TxPdu default constructor
         * @param pdu the PDU
         * @param time the arrival time
         * @param sduId monotonic SDU identifier for AM delivery confirmation
         */
        TxPdu(const Ptr<Packet>& pdu, const Time& time, uint64_t sduId = 0)
            : m_pdu(pdu),
              m_waitingSince(time),
              m_sduId(sduId)
        {
        }

        TxPdu() = delete;

        Ptr<Packet> m_pdu;   ///< PDU
        Time m_waitingSince; ///< Layer arrival time
        uint64_t m_sduId{0}; ///< Monotonic RLC SDU identifier
    };

    std::vector<TxPdu> m_txonBuffer; ///< Transmission buffer

    /// RetxPdu structure
    struct NR_EXPORT RetxPdu
    {
        Ptr<Packet> m_pdu;    ///< PDU
        uint16_t m_retxCount; ///< retransmit count
        Time m_waitingSince;  ///< Layer arrival time
    };

    std::vector<RetxPdu> m_txedBuffer; ///< Buffer for transmitted and retransmitted PDUs
                                       ///< that have not been acked but are not considered
                                       ///< for retransmission
    std::vector<RetxPdu> m_retxBuffer; ///< Buffer for PDUs considered for retransmission

    uint32_t m_maxTxBufferSize; ///< maximum transmission buffer size
    uint32_t m_txonBufferSize;  ///< transmit on buffer size
    uint32_t m_retxBufferSize;  ///< retransmit buffer size
    uint32_t m_txedBufferSize;  ///< transmit ed buffer size

    bool m_statusPduRequested;      ///< status PDU requested
    uint32_t m_statusPduBufferSize; ///< status PDU buffer size

    /// PduBuffer structure
    struct NR_EXPORT PduBuffer
    {
        nr::SequenceNumber10 m_seqNumber;      ///< sequence number
        std::list<Ptr<Packet>> m_byteSegments; ///< byte segments

        bool m_pduComplete; ///< PDU complete?
    };

    std::map<uint16_t, PduBuffer> m_rxonBuffer; ///< Reception buffer

    // SDU reassembly
    std::list<Ptr<Packet>> m_sdusBuffer; ///< List of SDUs in a packet (PDU)

    /**
     * State variables. See section 7.1 in TS 36.322
     */
    // Transmitting side
    nr::SequenceNumber10 m_vtA;    ///< VT(A)
    nr::SequenceNumber10 m_vtMs;   ///< VT(MS)
    nr::SequenceNumber10 m_vtS;    ///< VT(S)
    nr::SequenceNumber10 m_pollSn; ///< POLL_SN

    // Receiving side
    nr::SequenceNumber10 m_vrR;  ///< VR(R)
    nr::SequenceNumber10 m_vrMr; ///< VR(MR)
    nr::SequenceNumber10 m_vrX;  ///< VR(X)
    nr::SequenceNumber10 m_vrMs; ///< VR(MS)
    nr::SequenceNumber10 m_vrH;  ///< VR(H)

    /**
     * Counters. See section 7.1 in TS 36.322
     */
    uint32_t m_pduWithoutPoll;  ///< PDU without poll
    uint32_t m_byteWithoutPoll; ///< byte without poll

    /**
     * Constants. See section 7.2 in TS 36.322
     */
    uint16_t m_windowSize;

    /**
     * Timers. See section 7.3 in TS 36.322
     */
    EventId m_pollRetransmitTimer;   ///< poll retransmit timer
    Time m_pollRetransmitTimerValue; ///< poll retransmit time value
    EventId m_reorderingTimer;       ///< reordering timer
    Time m_reorderingTimerValue;     ///< reordering timer value
    EventId m_statusProhibitTimer;   ///< status prohibit timer
    Time m_statusProhibitTimerValue; ///< status prohibit timer value
    EventId m_bsrTimer;              ///< BSR timer
    Time m_bsrTimerValue;            ///< BSR timer value

    /**
     * Configurable parameters. See section 7.4 in TS 36.322
     */
    uint16_t m_maxRetxThreshold; ///< \todo How these parameters are configured???
    uint16_t m_pollPdu;          ///< poll PDU
    uint16_t m_pollByte;         ///< poll byte

    /// Set once the maxRetxThreshold has been reached and the RLF callback scheduled,
    /// so the radio-link-failure indication is raised at most once per RLC entity.
    bool m_maxRetxReachedNotified{false};
    EventId m_maxRetxReachedEvent; ///< Deferred max-retx RLF indication event

    bool m_txOpportunityForRetxAlwaysBigEnough; ///< transmit opportunity for retransmit?
    bool m_pollRetransmitTimerJustExpired;      ///< poll retransmit timer just expired?

    /**
     * SDU Reassembling state
     */
    enum ReassemblingState_t
    {
        NONE = 0,
        WAITING_S0_FULL = 1,
        WAITING_SI_SF = 2
    };

    ReassemblingState_t m_reassemblingState; ///< reassembling state
    Ptr<Packet> m_keepS0;                    ///< keep S0

    /**
     * @brief Tracks lower-layer positive acknowledgement of a transmitted RLC SDU
     *        (3GPP TS 38.322 Sec. 5.2.3.1.1) across one or more AMD PDUs.
     */
    struct PendingSduAck
    {
        Ptr<Packet> sdu;              ///< Copy of original PDCP PDU submitted to RLC
        uint32_t unackedRlcPduCount;  ///< Number of in-flight AMD PDUs carrying bytes of this SDU
        bool fullySegmented;          ///< True once the final byte of this SDU entered an AMD PDU
    };

    uint64_t m_nextSduId{0};                           ///< Monotonic RLC SDU identifier counter
    std::map<uint64_t, PendingSduAck> m_pendingSduAcks; ///< Pending SDU ACK tracking keyed by sduId
    std::vector<std::vector<uint64_t>> m_rlcSnSduIds;  ///< SDU IDs carried in each AMD PDU SN

    /**
     * Expected Sequence Number
     */
    nr::SequenceNumber10 m_expectedSeqNumber;
};

} // namespace ns3

#endif // NR_RLC_AM_H
