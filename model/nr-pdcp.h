// Copyright (c) 2011-2012 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only
//
// Author: Manuel Requena <manuel.requena@cttc.es>

#ifndef NR_PDCP_H
#define NR_PDCP_H

#include "nr-pdcp-sap.h"
#include "nr-rlc-sap.h"

#include "ns3/event-id.h"
#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/trace-source-accessor.h"
#include "ns3/traced-value.h"

#include <deque>
#include <list>
#include <map>
#include <unordered_map>
#include <vector>

namespace ns3
{

/**
 * LTE PDCP entity, see 3GPP TS 36.323
 */
class NR_EXPORT NrPdcp : public Object // SimpleRefCount<NrPdcp>
{
    /// allow NrPdcpSpecificNrRlcSapUser class friend access
    friend class NrPdcpSpecificNrRlcSapUser;
    /// allow NrPdcpSpecificNrPdcpSapProvider<NrPdcp> class friend access
    friend class NrPdcpSpecificNrPdcpSapProvider<NrPdcp>;

  public:
    NrPdcp();
    ~NrPdcp() override;
    /**
     * @brief Get the type ID.
     * @return the object TypeId
     */
    static TypeId GetTypeId();
    void DoDispose() override;

    /**
     *
     *
     * @param rnti
     */
    void SetRnti(uint16_t rnti);

    /**
     *
     *
     * @param lcId
     */
    void SetLcId(uint8_t lcId);

    /**
     *
     *
     * @param s the PDCP SAP user to be used by this NR_PDCP
     */
    void SetNrPdcpSapUser(NrPdcpSapUser* s);

    /**
     *
     *
     * @return the PDCP SAP Provider interface offered to the RRC by this NR_PDCP
     */
    NrPdcpSapProvider* GetNrPdcpSapProvider();

    /**
     *
     *
     * @param s the RLC SAP Provider to be used by this NR_PDCP
     */
    void SetNrRlcSapProvider(NrRlcSapProvider* s);

    /**
     *
     *
     * @return the RLC SAP User interface offered to the RLC by this NR_PDCP
     */
    NrRlcSapUser* GetNrRlcSapUser();

    /// maximum legacy 12-bit PDCP SN modulus
    static const uint16_t MAX_PDCP_SN = 4096;

    /**
     * Status variables of the PDCP
     */
    struct NR_EXPORT Status
    {
        uint32_t txSn; ///< TX sequence number
        uint32_t rxSn; ///< RX sequence number
    };

    /**
     * @brief Buffered unacknowledged TX PDCP PDU with its original PDCP sequence number.
     */
    struct NR_EXPORT BufferedTxPdu
    {
        uint32_t sn;         ///< Original assigned PDCP sequence number
        Ptr<Packet> pdcpPdu; ///< Encapsulated PDCP DATA PDU with original SN and timestamp tag
    };

    /**
     * @brief Retrieve buffered unacknowledged TX SDUs (for lossless handover forwarding).
     *
     * @return Vector of non-expired buffered TX SDUs.
     */
    std::vector<Ptr<Packet>> GetBufferedTxSdus() const;

    /**
     * @brief Retrieve non-expired buffered unacknowledged TX SDUs encapsulated as PDCP DATA PDUs
     *        with their original PDCP SNs in ascending transmission order.
     *
     * Does not modify @c m_txSequenceNumber or the retained TX SDU buffer.
     *
     * @return Vector of buffered PDCP DATA PDUs ordered oldest-first.
     */
    std::vector<BufferedTxPdu> GetBufferedTxPdus() const;

    /**
     * @brief Get the configured PDCP SN field length in bits (12 or 18).
     *
     * @return SN field length in bits.
     */
    uint8_t GetSnFieldLength() const;

    /**
     * @brief Clear buffered TX SDUs after confirmed delivery or handover completion.
     */
    void ClearBufferedTxSdus();

    /**
     * @brief Re-establish this PDCP entity (3GPP TS 38.323 Sec. 5.1.2).
     *
     * Cancels the reordering timer, discards all buffered TX SDUs and out-of-order
     * RX SDUs, and resets TX/RX sequence numbers and reordering window state
     * variables to 0.
     */
    void Reestablish();

    /**
     * @brief Configure whether this PDCP entity serves an AM DRB.
     *
     * When true, transmitted PDCP SDUs are retained in #m_amUnconfirmedTxSdus until
     * confirmed by lower-layer AM RLC acknowledgements so they can be retransmitted
     * upon PDCP re-establishment (3GPP TS 38.323 Sec. 5.1.2).
     *
     * @param isAmDrb True for AM DRB, false for SRB or UM DRB.
     */
    void SetAmDrb(bool isAmDrb);

    /**
     * @brief Query whether this PDCP entity serves an AM DRB.
     *
     * @return True if configured as an AM DRB PDCP entity.
     */
    bool IsAmDrb() const;

    /**
     * @brief Perform AM DRB PDCP re-establishment (3GPP TS 38.323 Sec. 5.1.2).
     *
     * Preserves TX_NEXT, RX_NEXT, RX_DELIV, and the RX reordering state, evicts
     * stale/confirmed/expired entries outside the active half-modulus window from
     * #m_amUnconfirmedTxSdus, and retransmits remaining unconfirmed PDCP SDUs to
     * the new lower-layer RLC in ascending SN order using their original SNs.
     */
    void ReestablishAmDrb();

    /**
     * @brief Defer or resume RX PDCP PDU processing while awaiting X2 SN STATUS TRANSFER.
     *
     * Used on handover and CHO target gNBs so immediate post-HO/CHO UL PDCP PDUs arriving
     * before source SN synchronization are buffered instead of being dropped as duplicates
     * against SN=0. Clearing this flag replays buffered PDUs in arrival order.
     *
     * @param awaiting True to buffer incoming RX PDUs until SN synchronization;
     *                 false to resume immediately and replay buffered PDUs.
     */
    void SetAwaitingSnStatusTransfer(bool awaiting);

    /**
     *
     * @return the current status of the PDCP
     */
    Status GetStatus() const;

    /**
     * Set the status of the PDCP
     *
     * @param s
     */
    void SetStatus(Status s);

    /**
     * TracedCallback for PDU transmission event.
     *
     * @param [in] rnti The C-RNTI identifying the UE.
     * @param [in] lcid The logical channel id corresponding to
     *             the sending RLC instance.
     * @param [in] size Packet size.
     */
    typedef void (*PduTxTracedCallback)(uint16_t rnti, uint8_t lcid, uint32_t size);

    /**
     * TracedCallback signature for PDU receive event.
     *
     * @param [in] rnti The C-RNTI identifying the UE.
     * @param [in] lcid The logical channel id corresponding to
     *             the sending RLC instance.
     * @param [in] size Packet size.
     * @param [in] delay Delay since packet sent, in ns..
     */
    typedef void (*PduRxTracedCallback)(const uint16_t rnti,
                                        const uint8_t lcid,
                                        const uint32_t size,
                                        const uint64_t delay);

  protected:
    /**
     * Interface provided to upper RRC entity
     *
     * @param params the TransmitPdcpSduParameters
     */
    virtual void DoTransmitPdcpSdu(NrPdcpSapProvider::TransmitPdcpSduParameters params);

    NrPdcpSapUser* m_pdcpSapUser;         ///< PDCP SAP user
    NrPdcpSapProvider* m_pdcpSapProvider; ///< PDCP SAP provider

    /**
     * Interface provided to lower RLC entity
     *
     * @param p packet
     */
    virtual void DoReceivePdu(Ptr<Packet> p);

    /**
     * Interface provided to lower AM RLC entity to confirm lower-layer SDU delivery
     * (3GPP TS 38.322 Sec. 5.2.3.1.1 / TS 38.323 Sec. 5.1.2).
     *
     * @param pdcpPdu Copy of the acknowledged PDCP PDU.
     */
    virtual void DoNotifyTxPduDelivered(Ptr<const Packet> pdcpPdu);

    NrRlcSapUser* m_rlcSapUser;         ///< RLC SAP user
    NrRlcSapProvider* m_rlcSapProvider; ///< RLC SAP provider

    uint16_t m_rnti; ///< RNTI
    uint8_t m_lcid;  ///< LCID

    /**
     * Used to inform of a PDU delivery to the RLC SAP provider.
     * The parameters are RNTI, LCID and bytes delivered
     */
    TracedCallback<uint16_t, uint8_t, uint32_t> m_txPdu;
    /**
     * Used to inform of a PDU reception from the RLC SAP user.
     * The parameters are RNTI, LCID, bytes delivered and delivery delay in nanoseconds.
     */
    TracedCallback<uint16_t, uint8_t, uint32_t, uint64_t> m_rxPdu;

    /**
     * State variables. See section 7.1 in TS 38.323
     */
    uint32_t m_txSequenceNumber;
    /**
     * State variables. See section 7.1 in TS 38.323
     */
    uint32_t m_rxSequenceNumber;

  private:
    uint32_t GetSnModulus() const;
    uint32_t SnDist(uint32_t a, uint32_t base) const;
    void DeliverContiguousRxBuffer();
    void ExpireReorderingTimer();
    void PruneExpiredTxSdus();
    /**
     * @brief Handle expiry of #m_txDiscardTimer by pruning expired front entries from
     *        #m_txSduBuffer and re-arming the timer for the next oldest buffered TX SDU.
     */
    void OnTxDiscardTimerExpiry();
    /**
     * @brief Arm #m_txDiscardTimer for the front entry of #m_txSduBuffer if not already pending.
     */
    void ScheduleNextTxDiscardTimer();
    /**
     * @brief Evict expired or out-of-window entries (distance behind #m_txSequenceNumber equal to
     *        0 or exceeding half the SN modulus) from the front of #m_txSduBuffer.
     */
    void EvictStaleTxSdus();
    /**
     * @brief Evict confirmed, discardTimer-expired, or cross-HFN stale entries from the
     *        front of #m_amUnconfirmedTxSdus whose SN distance behind #m_txSequenceNumber
     *        exceeds half the SN modulus.
     */
    void EvictStaleAmUnconfirmedTxSdus();
    /**
     * @brief Replay buffered #m_preSyncRxPdus through DoReceivePdu() once SN synchronization
     *        completes.
     */
    void ReplayPreSyncRxPdus();

    uint8_t m_snFieldLength{12};               //!< 12-bit (legacy) or 18-bit (NR TS 38.323)
    Time m_discardTimer{Seconds(0)};           //!< PDCP discardTimer (0 = disabled)
    bool m_enableReordering{false};            //!< Enable TS 38.323 RX reordering & duplicate check
    Time m_reorderingTimerVal{MilliSeconds(100)}; //!< t-Reordering (NTN up to 3000+ ms)
    uint32_t m_rxDeliv{0};                     //!< RX_DELIV
    uint32_t m_rxNext{0};                      //!< RX_NEXT
    uint32_t m_rxReord{0};                     //!< RX_REORD
    std::map<uint32_t, Ptr<Packet>> m_rxReorderingBuffer; //!< Out-of-order RX PDCP SDUs
    EventId m_reorderingTimer;

    struct BufferedTxSdu
    {
        uint32_t sn{0};  ///< Assigned PDCP sequence number
        Ptr<Packet> sdu; ///< Copy of raw PDCP SDU payload
        Time arrivalTime; ///< SDU arrival timestamp
    };
    std::list<BufferedTxSdu>
        m_txSduBuffer; //!< Retained unacked TX SDUs in FIFO transmission order
    std::unordered_map<uint32_t, std::list<BufferedTxSdu>::iterator>
        m_txSduIndex;         //!< O(1) SN lookup into #m_txSduBuffer
    EventId m_txDiscardTimer; //!< Next DiscardTimer expiry event for front of #m_txSduBuffer
    uint32_t m_discardedSduCount{0}; //!< Counter of PDCP SDUs dropped by DiscardTimer

    /**
     * @brief Unconfirmed AM DRB TX SDU retained for 3GPP TS 38.323 Sec. 5.1.2 retransmission.
     */
    struct AmUnconfirmedTxSdu
    {
        uint32_t sn{0};      ///< Assigned PDCP sequence number
        Ptr<Packet> sdu;     ///< Copy of raw PDCP SDU payload
        Time arrivalTime;    ///< SDU arrival timestamp
        bool confirmed{false}; ///< True once lower-layer AM RLC positively ACKed this PDU
    };

    bool m_isAmDrb{false}; ///< True when this PDCP entity belongs to an AM DRB
    std::deque<AmUnconfirmedTxSdu>
        m_amUnconfirmedTxSdus; ///< Unconfirmed AM DRB TX SDUs in ascending transmission order
    bool m_awaitingSnStatusTransfer{
        false}; ///< True while handover/CHO target awaits X2 SN STATUS TRANSFER
    std::deque<Ptr<Packet>>
        m_preSyncRxPdus; ///< RX PDCP PDUs buffered prior to X2 SN STATUS TRANSFER sync
};

} // namespace ns3

#endif // NR_PDCP_H
