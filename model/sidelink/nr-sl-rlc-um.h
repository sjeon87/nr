// Copyright (c) 2011 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only
//
// Author: Manuel Requena <manuel.requena@cttc.es>
// Modified by: CTTC for NR Sidelink

#ifndef NR_SL_RLC_UM_H
#define NR_SL_RLC_UM_H

#include "nr-sl-rlc.h"

#include "ns3/event-id.h"
#include "ns3/nr-export.h"
#include "ns3/nr-rlc-sequence-number.h"

#include <deque>
#include <map>

class NrSlRlcUmRxTestCase;

namespace ns3
{

/**
 * LTE RLC Unacknowledged Mode (UM), see 3GPP TS 36.322
 */
class NR_EXPORT NrSlRlcUm : public NrSlRlc
{
  public:
    NrSlRlcUm();
    ~NrSlRlcUm() override;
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
    void DoNotifyHarqDeliveryFailure() override;
    void DoReceivePdu(NrMacSapUser::ReceivePduParameters rxPduParams) override;

  private:
    /**
     * Is inside reordering window function
     *
     * @param seqNumber the sequence number
     * @returns true if inside the window
     */
    bool IsInsideReorderingWindow(nr::SequenceNumber10 seqNumber);

    /// Grant the receive path test access to the held segments
    friend class ::NrSlRlcUmRxTestCase;

    uint32_t m_maxTxBufferSize;           ///< maximum transmit buffer status
    TracedValue<uint32_t> m_txBufferSize; ///< transmit buffer size

    /**
     * @brief Store an incoming (from layer above us) PDU, waiting to transmit it
     */
    struct NR_EXPORT TxPdu
    {
        /**
         * @brief TxPdu default constructor
         * @param pdu the PDU
         * @param time the arrival time
         */
        TxPdu(const Ptr<Packet>& pdu, const Time& time)
            : m_pdu(pdu),
              m_waitingSince(time)
        {
        }

        TxPdu() = delete;

        Ptr<Packet> m_pdu;   ///< PDU
        Time m_waitingSince; ///< Layer arrival time
    };

    std::deque<TxPdu> m_txBuffer;               ///< Transmission buffer
    std::map<uint16_t, Ptr<Packet>> m_rxBuffer; ///< Reception buffer

    std::list<Ptr<Packet>> m_sdusBuffer; ///< List of SDUs in a packet

    /// Segments of SDUs split across PDUs, held by out-of-order delivery until complete
    struct OutOfOrderSegments
    {
        Ptr<Packet> m_head; ///< First data field, continuing the SDU of the previous SN, or null
        Ptr<Packet> m_tail; ///< Last data field, continued by the next SN, or null (the same
                            ///< packet as m_head for a PDU carrying only a middle segment)
    };

    std::map<uint16_t, OutOfOrderSegments> m_outOfOrderSegments; ///< Held segments, by SN

    /**
     * State variables. See section 7.1 in TS 36.322
     */
    nr::SequenceNumber10 m_sequenceNumber; ///< VT(US)

    nr::SequenceNumber10 m_vrUr; ///< VR(UR)
    nr::SequenceNumber10 m_vrUx; ///< VR(UX)
    nr::SequenceNumber10 m_vrUh; ///< VR(UH)

    /**
     * Constants. See section 7.2 in TS 36.322
     */
    uint16_t m_windowSize; ///< windows size

    /**
     * Timers. See section 7.3 in TS 36.322
     */
    Time m_reorderingTimerValue;        ///< reordering timer value
    EventId m_reorderingTimer;          ///< reordering timer
    EventId m_bsrTimer;                 ///< BSR timer
    bool m_enablePdcpDiscarding{false}; //!< whether to use the PDCP discarding (perform discarding
                                        //!< at the moment of passing the PDCP SDU to RLC)
    uint32_t m_discardTimerMs{0};       //!< the discard timer value in milliseconds
    bool m_outOfOrderDelivery{true};    //!< whether to deliver RLC SDUs without reordering timer
    double m_discardTimerScale{1};      //!< scale multiplier for discard or PDB timeout value

    /**
     * Reassembling state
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
     * Expected Sequence Number
     */
    nr::SequenceNumber10 m_expectedSeqNumber;

    bool m_firstPduRxed; ///< Indicates if the first PDU has already been received.

    // NR Sidelink
  protected:
    /**
     * @brief Send a NR Sidelink PDCP PDU to the RLC for transmission
     *
     * This method is to be called when upper PDCP entity has a NR Sidelink PDCP
     * PDU ready to send
     *
     * @param params the NrSlTransmitPdcpPduParameters
     */
    void DoTransmitNrSlPdcpPdu(
        const NrSlRlcSapProvider::NrSlTransmitPdcpPduParameters& params) override;
    /**
     * @brief Called by the MAC to notify the RLC that the scheduler granted a
     * transmission opportunity to this RLC instance.
     *
     * @param txOpParams the NrSlTxOpportunityParameters
     */
    void DoNotifyNrSlTxOpportunity(
        const NrSlMacSapUser::NrSlTxOpportunityParameters& txOpParams) override;
    /**
     * @brief Called by the MAC to notify the RLC of the reception of a new PDU
     *
     * @param rxPduParams the NrSlReceiveRlcPduParameters
     */
    void DoReceiveNrSlRlcPdu(NrSlMacSapUser::NrSlReceiveRlcPduParameters rxPduParams) override;

  private:
    /**
     * @brief Expire NR Sidelink reordering timer
     */
    void ExpireNrSlReorderingTimer();
    /**
     * @brief Expire NR SL BSR timer
     */
    void ExpireNrSlBsrTimer();
    /**
     * @brief Do Report NR SL buffer status
     */
    void DoReportNrSlBufferStatus();
    /**
     * @brief Estimate the RLC header bytes needed to send the transmission buffer
     *
     * Follows the packing of DoNotifyNrSlTxOpportunity as if one transmission
     * opportunity took the whole buffer: a 2-byte fixed header per PDU and a
     * 12-bit E/LI field (pairs packed into 3 bytes) for every SDU followed by
     * another in the same PDU.  An SDU larger than 2047 bytes cannot carry a
     * length indicator, so it ends its PDU.  Headers of additional PDUs that
     * result from splitting the buffer across transport blocks are not included.
     *
     * @return the estimated header size in bytes
     */
    uint32_t EstimateTxHeaderSize() const;

    /**
     * @brief NR Sidelink Reassemble outside window
     */
    void NrSlReassembleOutsideWindow();

    /**
     * Out-of-order delivery (rlc-OutOfOrderDelivery): deliver the complete SDUs of a PDU just
     * placed in the reception buffer, and the segmented SDUs it completes together with the
     * segments held from other PDUs, then leave a null entry (tombstone) in the reception buffer.
     *
     * The tombstone keeps the PDU counted as received for the state variables and the duplicate
     * detection of the reordering window, which then only advances over it.
     *
     * @param seqNumber the SN of the PDU just placed in the reception buffer
     */
    void NrSlDeliverOutOfOrder(nr::SequenceNumber10 seqNumber);

    /**
     * Out-of-order delivery: deliver the SDU segmented across the boundary between the PDUs
     * with SN = boundary - 1 and SN = boundary, if all its segments are held.
     *
     * @param boundary the SN of the PDU whose first data field continues the SDU
     */
    void NrSlDeliverSegmentedSdu(uint16_t boundary);

    /**
     * Out-of-order delivery: discard the held segments that can no longer be completed, i.e.
     * whose neighbouring PDU was received without the matching segment, or was given up by the
     * reordering window (behind VR(UR) without having been received).
     */
    void NrSlDiscardIncompleteSegments();

    /**
     * @brief NR Sidelink Reassemble SN interval function
     *
     * @param lowSeqNumber the low sequence number
     * @param highSeqNumber the high sequence number
     */
    void NrSlReassembleSnInterval(nr::SequenceNumber10 lowSeqNumber,
                                  nr::SequenceNumber10 highSeqNumber);

    /**
     * Reassemble and deliver function
     *
     * @param packet the packet
     */
    void NrSlReassembleAndDeliver(Ptr<Packet> packet);
};

} // namespace ns3

#endif // NR_SL_RLC_UM_H
