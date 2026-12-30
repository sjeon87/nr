// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_F1_SPLIT_H
#define NR_NTN_F1_SPLIT_H

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/nr-export.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-pdcp.h"
#include "ns3/nr-rlc-sap.h"
#include "ns3/nr-rlc.h"
#include "ns3/nr-rrc-sap.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/packet.h"
#include "ns3/ptr.h"

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <set>
#include <vector>

namespace ns3
{

class NrGnbRrc;
class NrGnbRrcProtocolIdeal;
class NrUeManager;

namespace nr
{
class NrGnbRrcProtocolReal;
}

/**
 * @ingroup nr
 * @brief 3GPP TS 38.425 / Option 2 Regenerative Split F1-U Proxy (gNB-CU on ground <-> gNB-DU on
 *        satellite).
 *
 * Inserted transparently between an active bearer's NrPdcp (at ground gNB-CU) and NrRlc (at
 * satellite gNB-DU) via NrRlcSapProvider / NrRlcSapUser:
 *  - Applies live one-way feeder-link propagation delay (queryable via DelayProviderCallback) on
 *    both DL (CU -> DU) and UL (DU -> CU) PDCP PDUs.
 *  - Models TS 38.425 Downlink Data Delivery Status (DDDS) credit-based flow control so the
 *    ground CU paces DL PDCP PDUs according to the satellite DU's desired buffer size.
 *  - Supports Intra-CU Inter-DU Handover (`SwitchDuBearer`), migrating the bearer to a new
 *    satellite DU's RLC while keeping the exact same ground CU NrPdcp entity (monotonic PDCP SNs,
 *    no Core Network S1/NG Path Switch).
 */
class NR_EXPORT NrNtnF1UProxy : public Object, public NrRlcSapProvider, public NrRlcSapUser
{
  public:
    using DelayProviderCallback = Callback<Time>;

    struct Stats
    {
        uint64_t dlPackets{0};
        uint64_t ulPackets{0};
        uint64_t dlBytes{0};
        uint64_t ulBytes{0};
        uint64_t dddsReportsSent{0};
        uint64_t dddsStallEvents{0};
        uint32_t duSwitchCount{0};
        uint64_t forwardedTxSduCount{0};
        Time lastOneWayDelay{Seconds(0)};
    };

    static TypeId GetTypeId();

    NrNtnF1UProxy();
    ~NrNtnF1UProxy() override;
    void DoDispose() override;

    /**
     * @brief Attach this F1-U proxy between a CU NrPdcp and a DU NrRlc.
     */
    void AttachToBearer(Ptr<NrPdcp> cuPdcp,
                        Ptr<NrRlc> duRlc,
                        DelayProviderCallback delayCb = DelayProviderCallback());

    /**
     * @brief Check whether this F1-U proxy is currently bound to the specified PDCP and RLC pair.
     *
     * @param cuPdcp Ground CU PDCP entity to match.
     * @param duRlc Satellite DU RLC entity to match.
     * @return True if both @p cuPdcp and @p duRlc match the currently attached bearer entities.
     */
    bool MatchesBearer(Ptr<NrPdcp> cuPdcp, Ptr<NrRlc> duRlc) const;

    /**
     * @brief Set fallback fixed one-way F1-U feeder delay when no callback is provided.
     */
    void SetFixedOneWayDelay(Time delay);

    /**
     * @brief Update dynamic delay provider callback (e.g., feeder/ISL controller).
     */
    void SetDelayProvider(DelayProviderCallback delayCb);

    /**
     * @brief Perform Intra-CU Inter-DU Handover to a new satellite DU's RLC entity while
     *        preserving the existing ground CU NrPdcp entity and SN state.
     * @param newDuRlc RLC entity on target satellite gNB-DU
     * @param newDelayCb Optional updated feeder delay callback for the new satellite DU
     * @param rnti Target RNTI on the new DU
     * @param lcid Logical channel ID on the new DU
     */
    void SwitchDuBearer(Ptr<NrRlc> newDuRlc,
                        DelayProviderCallback newDelayCb,
                        uint16_t rnti,
                        uint8_t lcid);

    /**
     * @brief Query current live F1-U one-way delay.
     */
    Time GetCurrentOneWayDelay() const;

    /**
     * @brief Return accumulated F1-U / DDDS / DU-switch statistics.
     */
    Stats GetStats() const;

    /**
     * @brief Return bytes currently queued in CU pacing buffer waiting for DDDS credit.
     */
    uint32_t GetCuPacingQueueBytes() const;

    /**
     * @brief Return bytes currently tracked as in-flight / buffered at satellite DU.
     */
    uint32_t GetDuInFlightBytes() const;

    // NrRlcSapProvider (CU PDCP -> DU RLC)
    void TransmitPdcpPdu(TransmitPdcpPduParameters params) override;

    // NrRlcSapUser (DU RLC -> CU PDCP)
    void ReceivePdcpPdu(Ptr<Packet> p) override;
    void NotifyTxPduDelivered(Ptr<const Packet> pdcpPdu) override;

  private:
    /**
     * @brief Pending CU -> DU DL delivery event with its in-flight PDCP PDU parameters.
     */
    struct PendingDuDelivery
    {
        EventId event;                    ///< Scheduled DeliverToDuRlc simulator event
        TransmitPdcpPduParameters params; ///< In-flight PDCP PDU parameters
    };

    /**
     * @brief Schedule delayed DL F1-U delivery to a satellite DU RLC and track its event ID.
     *
     * @param delay One-way F1-U propagation delay.
     * @param params RLC SAP transmission parameters.
     */
    void ScheduleDeliverToDuRlc(Time delay, TransmitPdcpPduParameters params);

    /**
     * @brief Deliver a scheduled DL PDCP PDU to the active satellite DU RLC.
     *
     * @param params RLC SAP transmission parameters.
     * @param duBindingGeneration DU binding generation active when the delivery was scheduled.
     * @param deliveryId Tracking identifier for this scheduled event.
     */
    void DeliverToDuRlc(TransmitPdcpPduParameters params,
                        uint64_t duBindingGeneration,
                        uint64_t deliveryId);

    /**
     * @brief Schedule delayed UL F1-U delivery to the ground CU PDCP and track its event ID.
     *
     * @param delay One-way F1-U propagation delay.
     * @param p Received UL PDCP PDU.
     */
    void ScheduleDeliverToCuPdcp(Time delay, Ptr<Packet> p);

    /**
     * @brief Deliver a scheduled UL PDCP PDU to the ground CU PDCP.
     *
     * @param p Received UL PDCP PDU.
     * @param deliveryId Tracking identifier for this scheduled event.
     */
    void DeliverToCuPdcp(Ptr<Packet> p, uint64_t deliveryId);

    /**
     * @brief Schedule delayed DU -> CU AM TX delivery confirmation to the ground CU PDCP.
     *
     * @param delay One-way F1-U feedback propagation delay.
     * @param pdcpPdu Copy of the acknowledged PDCP PDU.
     */
    void ScheduleDeliverTxPduDeliveredToCuPdcp(Time delay, Ptr<const Packet> pdcpPdu);

    /**
     * @brief Forward a scheduled AM TX delivery confirmation to the ground CU PDCP.
     *
     * @param pdcpPdu Copy of the acknowledged PDCP PDU.
     * @param deliveryId Tracking identifier for this scheduled confirmation event.
     */
    void DeliverTxPduDeliveredToCuPdcp(Ptr<const Packet> pdcpPdu, uint64_t deliveryId);

    /**
     * @brief Schedule a delayed CU DDDS credit release and pacing queue flush.
     *
     * @param delay One-way F1-U feedback propagation delay.
     * @param drainedBytes DU buffer drain credit [bytes] carried by this DDDS report.
     */
    void ScheduleDddsFlush(Time delay, uint32_t drainedBytes);

    /**
     * @brief Apply DU drain credit and flush the CU pacing queue when a DDDS report arrives at CU.
     *
     * @param flushId Tracking identifier for this flush event.
     * @param drainedBytes DU buffer drain credit [bytes] carried by this DDDS report.
     */
    void OnDddsFlushEvent(uint64_t flushId, uint32_t drainedBytes);

    /**
     * @brief Cancel all pending DL DeliverToDuRlc events targeting the previous DU RLC and
     *        return their salvaged in-flight transmission parameters in scheduling order.
     *
     * @return Salvaged in-flight DL TransmitPdcpPduParameters in chronological order.
     */
    std::vector<TransmitPdcpPduParameters> CancelPendingDuDeliveries();

    /**
     * @brief Cancel pending DDDS periodic timer and in-flight DDDS flush events.
     */
    void CancelPendingDddsEvents();

    /**
     * @brief Cancel all pending UL DeliverToCuPdcp events.
     */
    void CancelPendingCuDeliveries();

    /**
     * @brief Cancel all pending DU -> CU AM TX delivery confirmation events.
     */
    void CancelPendingTxAckDeliveries();

    /**
     * @brief Check whether the bound CU NrPdcp entity is non-null and not yet disposed.
     *
     * @return True if @ref m_cuPdcp is alive with a valid NrRlcSapUser.
     */
    bool IsCuPdcpAlive() const;

    /**
     * @brief Check whether the bound DU NrRlc entity is non-null and not yet disposed.
     *
     * @return True if @ref m_duRlc is alive with a valid NrRlcSapProvider.
     */
    bool IsDuRlcAlive() const;

    /**
     * @brief Restore or clear SAP pointers on bound CU NrPdcp and DU NrRlc entities and release
     *        bearer smart pointers.
     */
    void DetachFromBearer();

    void FlushCuPacingQueue();
    void SendDddsFeedback();
    void ScheduleNextDdds();

    Ptr<NrPdcp> m_cuPdcp;
    Ptr<NrRlc> m_duRlc;
    NrRlcSapProvider* m_realDuRlcProvider{nullptr};
    NrRlcSapUser* m_realCuPdcpUser{nullptr};

    DelayProviderCallback m_delayCb;
    Time m_fixedDelay{MilliSeconds(4)};

    // TS 38.425 DDDS Flow Control
    bool m_enableDddsFlowControl{true};
    uint32_t m_duDesiredBufferBytes{262144}; //!< Desired DU buffer budget [bytes] (default 256 kB)
    uint32_t m_duDrainBytesPerReport{65536}; //!< DU drain credit granted per DDDS report [bytes]
    Time m_dddsReportInterval{MilliSeconds(10)};
    uint32_t m_inFlightDlBytes{0};
    uint32_t m_pendingDddsCreditBytes{0}; ///< DU drain credit in flight in pending DDDS reports
    uint32_t m_cuQueuedBytes{0};
    std::deque<TransmitPdcpPduParameters> m_cuPacingQueue;
    EventId m_dddsEvent;
    bool m_disposed{false};                           ///< True once DoDispose() has executed
    uint64_t m_duBindingGeneration{0};                ///< Generation counter for bound DU RLC
    uint64_t m_nextDeliveryId{0};                     ///< Monotonic ID for DL DU delivery events
    std::map<uint64_t, PendingDuDelivery>
        m_pendingDuDeliveries;                        ///< Pending DL DeliverToDuRlc events & PDUs
    uint64_t m_nextFlushId{0};                        ///< Monotonic ID for DDDS flush events
    std::map<uint64_t, EventId> m_pendingFlushEvents; ///< Pending DDDS FlushCuPacingQueue events
    uint64_t m_nextCuDeliveryId{0};                   ///< Monotonic ID for UL CU delivery events
    std::map<uint64_t, EventId> m_pendingCuDeliveries; ///< Pending UL DeliverToCuPdcp events
    uint64_t m_nextTxAckDeliveryId{0};                ///< Monotonic ID for AM TX ACK events
    std::map<uint64_t, EventId>
        m_pendingTxAckDeliveries; ///< Pending DU -> CU NotifyTxPduDelivered events

    Stats m_stats{};
};

/**
 * @ingroup nr
 * @brief 3GPP TS 38.473 F1-C Control Plane Delay Proxy (gNB-CU <-> gNB-DU RRC message transfer).
 *
 * Wraps the NrGnbRrcSapProvider (UL RRC MESSAGE TRANSFER: DU -> CU) and NrGnbRrcSapUser
 * (DL RRC MESSAGE TRANSFER: CU -> DU) between NrGnbRrc (ground CU) and NrGnbRrcProtocolReal/Ideal
 * (satellite DU air-interface transport), injecting live feeder propagation delay into F1-C
 * signaling without altering NR air-interface protocol semantics.
 */
class NR_EXPORT NrNtnF1CProxy : public Object, public NrGnbRrcSapProvider, public NrGnbRrcSapUser
{
  public:
    using DelayProviderCallback = Callback<Time>;

    static TypeId GetTypeId();

    NrNtnF1CProxy();
    ~NrNtnF1CProxy() override;
    void DoDispose() override;

    /**
     * @brief Install F1-C proxy on a gNB device (between its NrGnbRrc and RRC protocol entity).
     */
    bool Install(Ptr<NrGnbNetDevice> gnbDev,
                 DelayProviderCallback delayCb = DelayProviderCallback());

    void SetFixedOneWayDelay(Time delay);
    void SetDelayProvider(DelayProviderCallback delayCb);

    Time GetCurrentOneWayDelay() const;
    uint64_t GetUlF1cMessageCount() const;
    uint64_t GetDlF1cMessageCount() const;
    Time GetLastObservedDelay() const;

    // NrGnbRrcSapProvider (DU -> CU: UL RRC MESSAGE TRANSFER)
    void CompleteSetupUe(uint16_t rnti, CompleteSetupUeParameters params) override;
    void RecvRrcConnectionRequest(uint16_t rnti, RrcConnectionRequest msg) override;
    void RecvRrcConnectionSetupCompleted(uint16_t rnti, RrcConnectionSetupCompleted msg) override;
    void RecvRrcConnectionReconfigurationCompleted(
        uint16_t rnti,
        RrcConnectionReconfigurationCompleted msg) override;
    void RecvRrcConnectionReestablishmentRequest(uint16_t rnti,
                                                 RrcConnectionReestablishmentRequest msg) override;
    void RecvRrcConnectionReestablishmentComplete(
        uint16_t rnti,
        RrcConnectionReestablishmentComplete msg) override;
    void RecvMeasurementReport(uint16_t rnti, MeasurementReport msg) override;
    void RecvIdealUeContextRemoveRequest(uint16_t rnti) override;
    void RecvIdealBwpSwitchIndication(uint16_t rnti, uint8_t bwpId) override;

    // NrGnbRrcSapUser (CU -> DU: DL RRC MESSAGE TRANSFER)
    void SetupUe(uint16_t rnti, SetupUeParameters params) override;
    void RemoveUe(uint16_t rnti) override;
    void SendSystemInformation(uint16_t cellId, SystemInformation msg) override;
    void SendRrcConnectionSetup(uint16_t rnti, RrcConnectionSetup msg) override;
    void SendRrcConnectionReconfiguration(uint16_t rnti, RrcConnectionReconfiguration msg) override;
    void SendRrcConnectionReestablishment(uint16_t rnti, RrcConnectionReestablishment msg) override;
    void SendRrcConnectionReestablishmentReject(uint16_t rnti,
                                                RrcConnectionReestablishmentReject msg) override;
    void SendRrcConnectionRelease(uint16_t rnti, RrcConnectionRelease msg) override;
    void SendRrcConnectionReject(uint16_t rnti, RrcConnectionReject msg) override;
    Ptr<Packet> EncodeHandoverPreparationInformation(HandoverPreparationInfo msg) override;
    HandoverPreparationInfo DecodeHandoverPreparationInformation(Ptr<Packet> p) override;
    Ptr<Packet> EncodeHandoverCommand(RrcConnectionReconfiguration msg) override;
    RrcConnectionReconfiguration DecodeHandoverCommand(Ptr<Packet> p) override;

  private:
    /**
     * Per-UE DL F1-C ordering and pending event tracking state.
     */
    struct UeDlContextState
    {
        Time lastDlDeliveryTime{Seconds(0)};          ///< Latest scheduled DL delivery timestamp
        Time lastReleaseDeliveryTime{Seconds(0)};     ///< Latest scheduled RRCRelease timestamp
        bool removePending{false};                    ///< True while UE CONTEXT RELEASE is pending
        uint64_t removeEventId{0};                    ///< Tracking ID of pending RemoveUe event
        std::set<uint64_t> pendingNonReleaseEventIds; ///< Pending non-release DL RRC event IDs
        std::set<uint64_t> pendingReleaseEventIds;    ///< Pending RRCRelease DL event IDs
    };

    Time QueryDelay();

    /**
     * Cancel and remove a single tracked F1-C simulator event.
     *
     * @param eventId Monotonic tracking identifier of the scheduled event.
     */
    void CancelEvent(uint64_t eventId);

    /**
     * Cancel all pending UL and DL F1-C simulator events and clear tracking state.
     */
    void CancelAllPendingEvents();

    /**
     * Cancel all pending non-release DL RRC events for a UE context.
     *
     * @param state Per-UE DL F1-C tracking state.
     */
    void CancelUePendingNonReleaseDlEvents(UeDlContextState& state);

    /**
     * Cancel all pending DL events (non-release, release, and RemoveUe) for a UE context.
     *
     * @param state Per-UE DL F1-C tracking state.
     */
    void CancelUeAllPendingDlEvents(UeDlContextState& state);

    /**
     * Cancel all pending UL F1-C events for a UE context and clear its UL FIFO timestamp.
     *
     * @param rnti Target UE C-RNTI.
     */
    void CancelUePendingUlEvents(uint16_t rnti);

    /**
     * Schedule an ordered UL F1-C transfer (DU -> CU) and track its EventId per RNTI.
     *
     * @param rnti UE C-RNTI associated with the UL signaling message.
     * @param requiresActiveContext True if CU NrGnbRrc requires an active UE context for @p rnti;
     *        transfers arriving after RemoveUe() and before SetupUe() are dropped when true.
     * @param fn Callback invoking the target NrGnbRrcSapProvider method.
     */
    void ScheduleUlTransfer(uint16_t rnti,
                            bool requiresActiveContext,
                            std::function<void(NrGnbRrcSapProvider*)> fn);

    /**
     * Execute a scheduled UL F1-C transfer if the proxy has not been disposed.
     *
     * @param rnti UE C-RNTI associated with the UL signaling message.
     * @param eventId Tracking identifier for this event.
     * @param fn Callback invoking the target NrGnbRrcSapProvider method.
     */
    void ExecuteUlTransfer(uint16_t rnti,
                           uint64_t eventId,
                           std::function<void(NrGnbRrcSapProvider*)> fn);

    /**
     * Execute a scheduled cell-wide DL F1-C transfer if the proxy has not been disposed.
     *
     * @param eventId Tracking identifier for this event.
     * @param fn Callback invoking the target NrGnbRrcSapUser method.
     */
    void ExecuteCellDlTransfer(uint64_t eventId, std::function<void(NrGnbRrcSapUser*)> fn);

    /**
     * Schedule an ordered UE-associated DL F1-C transfer (CU -> DU) and track its EventId.
     *
     * @param rnti Target UE C-RNTI.
     * @param isRelease True for RrcConnectionRelease; false for all other UE DL RRC transfers.
     * @param fn Callback invoking the target NrGnbRrcSapUser method.
     * @param cancelPendingNonRelease True for fresh-connection SRB0 responses (RRCSetup /
     *        RRCReject) to cancel stale in-flight non-release DL RRC messages from a superseded
     *        connection context before scheduling this transfer (3GPP TS 38.331 Sec. 5.3.3.4 /
     *        TS 38.473 Sec. 8.4.1).
     */
    void ScheduleUeDlTransfer(uint16_t rnti,
                              bool isRelease,
                              std::function<void(NrGnbRrcSapUser*)> fn,
                              bool cancelPendingNonRelease = false);

    /**
     * Execute a scheduled UE-associated DL F1-C transfer if the proxy has not been disposed.
     *
     * @param rnti Target UE C-RNTI.
     * @param eventId Tracking identifier for this event.
     * @param isRelease True for RrcConnectionRelease; false for all other UE DL RRC transfers.
     * @param fn Callback invoking the target NrGnbRrcSapUser method.
     */
    void ExecuteUeDlTransfer(uint16_t rnti,
                             uint64_t eventId,
                             bool isRelease,
                             std::function<void(NrGnbRrcSapUser*)> fn);

    /**
     * Check whether the installed gNB RRC protocol aggregate is still alive (not disposed).
     *
     * @return True if the aggregated RRC protocol entity still owns a live NrGnbRrcSapUser.
     */
    bool IsRrcAlive() const;

    /**
     * Restore original SAP pointers on the gNB RRC and its aggregated protocol entity (or clear
     * them to nullptr if already disposed) and release held smart pointers.
     */
    void DetachFromRrc();

    /**
     * Execute a scheduled F1-C UE CONTEXT RELEASE COMMAND (DU RemoveUe) for @p rnti.
     *
     * @param rnti Target UE C-RNTI.
     * @param eventId Tracking identifier for this RemoveUe event.
     */
    void ExecuteRemoveUe(uint16_t rnti, uint64_t eventId);

    Ptr<NrGnbRrc> m_rrc;                         ///< Installed gNB RRC entity
    Ptr<nr::NrGnbRrcProtocolReal> m_realProto;   ///< Aggregated real gNB RRC protocol (if active)
    Ptr<NrGnbRrcProtocolIdeal> m_idealProto;     ///< Aggregated ideal gNB RRC protocol (if active)
    NrGnbRrcSapProvider* m_realProvider{nullptr};
    NrGnbRrcSapUser* m_realUser{nullptr};
    DelayProviderCallback m_delayCb;
    Time m_fixedDelay{MilliSeconds(4)};

    uint64_t m_ulCount{0};
    uint64_t m_dlCount{0};
    Time m_lastDelay{Seconds(0)};
    bool m_disposed{false};                           ///< True once DoDispose() has executed
    uint64_t m_nextEventId{0};                        ///< Monotonic ID for pending F1-C events
    std::map<uint64_t, EventId> m_pendingEvents;      ///< All pending UL and DL F1-C events
    std::map<uint16_t, UeDlContextState> m_ueDlState; ///< Per-RNTI DL F1-C ordering state
    std::map<uint16_t, std::set<uint64_t>>
        m_pendingUlEventsByRnti;                   ///< Pending UL F1-C event IDs per RNTI
    std::map<uint16_t, Time> m_lastUlDeliveryTime; ///< Per-RNTI latest UL delivery timestamp
    std::set<uint16_t> m_releasedRntis;            ///< RNTIs removed at CU awaiting SetupUe()
};

/**
 * @ingroup nr
 * @brief Coordinates Regenerative Split CU/DU (Option 2) on a satellite NrGnbNetDevice:
 *        installs F1-C delay proxy and automatically attaches F1-U DDDS proxies to every
 *        established Data Radio Bearer.
 */
class NR_EXPORT NrNtnF1SplitManager : public Object
{
  public:
    using DelayProviderCallback = Callback<Time>;

    static TypeId GetTypeId();

    NrNtnF1SplitManager();
    ~NrNtnF1SplitManager() override;
    void DoDispose() override;

    /**
     * @brief Configure and activate F1-C + automatic F1-U interception on @p gnbDev.
     */
    bool Install(Ptr<NrGnbNetDevice> gnbDev,
                 DelayProviderCallback delayCb = DelayProviderCallback());

    void SetFixedOneWayDelay(Time delay);
    void SetDelayProvider(DelayProviderCallback delayCb);

    /**
     * @brief Scan all active UEs/DRBs on the managed gNB and attach F1-U proxies to any new DRBs.
     */
    void AttachNewBearers();

    Ptr<NrNtnF1CProxy> GetF1CProxy() const;
    std::vector<Ptr<NrNtnF1UProxy>> GetF1UProxies() const;

  private:
    /**
     * @brief Handle NrGnbRrc::NewUeContext by hooking NrUeManager::DrbCreated on the newly
     *        created UE context so every initial-attach, dynamic dedicated, and HO/CHO target DRB
     *        receives an F1-U proxy synchronously upon creation (3GPP TS 38.401 Sec. 8.1 /
     *        TS 38.473 Sec. 8.3.1).
     *
     * @param cellId Serving cell identifier.
     * @param rnti Newly allocated UE C-RNTI.
     */
    void OnNewUeContext(uint16_t cellId, uint16_t rnti);

    /**
     * @brief Handle NrUeManager::DrbCreated synchronously inside
     *        NrUeManager::SetupDataRadioBearer() so newly created DRBs immediately route DL/UL
     *        traffic and TS 38.425 DDDS flow control through F1-U without polling timers.
     *
     * @param imsi UE International Mobile Subscriber Identity.
     * @param cellId Serving cell identifier.
     * @param rnti UE C-RNTI.
     * @param lcid Logical channel identifier of the created DRB.
     */
    void OnDrbCreated(uint64_t imsi, uint16_t cellId, uint16_t rnti, uint8_t lcid);

    /**
     * @brief Handle NrGnbRrc::RxRrcConnectionReconfigurationCompleted synchronously before
     *        NrUeManager processes DrainPacketBuffer() or reconfiguration completion, ensuring
     *        HO/CHO forwarded DL traffic traverses F1-U and released DRBs are pruned.
     *
     * @param rnti UE C-RNTI whose RRCReconfigurationComplete was received.
     */
    void OnRxRrcConnectionReconfigurationCompleted(uint16_t rnti);

    /**
     * @brief Handle RRC bearer-lifecycle traces (ConnectionEstablished,
     *        ConnectionReconfiguration, and HandoverEndOk) by reconciling active DRBs and pruning
     *        stale F1-U proxies synchronously.
     *
     * @param imsi UE International Mobile Subscriber Identity.
     * @param cellId Serving cell identifier.
     * @param rnti UE C-RNTI.
     */
    void OnConnectionEstablished(uint64_t imsi, uint16_t cellId, uint16_t rnti);

    /**
     * @brief Handle NrGnbRrc::NotifyConnectionRelease by disconnecting NrUeManager::DrbCreated
     *        and detaching/disposing all F1-U proxies owned by the departing UE
     *        (3GPP TS 38.473 Sec. 8.3.3).
     *
     * @param imsi Departing UE International Mobile Subscriber Identity.
     * @param cellId Serving cell identifier.
     * @param rnti Departing UE C-RNTI.
     */
    void OnConnectionRelease(uint64_t imsi, uint16_t cellId, uint16_t rnti);

    /**
     * @brief Connect NrUeManager::DrbCreated for @p ueMgr if not already hooked.
     *
     * @param rnti UE C-RNTI owning @p ueMgr.
     * @param ueMgr Active NrUeManager instance to observe.
     */
    void HookUeManagerDrbCreated(uint16_t rnti, Ptr<NrUeManager> ueMgr);

    /**
     * @brief Disconnect NrUeManager::DrbCreated and drop the held NrUeManager reference for
     *        @p rnti.
     *
     * @param rnti Target UE C-RNTI.
     */
    void UnhookUeManagerDrbCreated(uint16_t rnti);

    /**
     * @brief Disconnect all hooked NrUeManager::DrbCreated callbacks and release held references.
     */
    void DisconnectUeDrbTraces();

    /**
     * @brief Disconnect all raw-this RRC trace callbacks from the managed NrGnbRrc.
     */
    void DisconnectRrcTraces();

    /**
     * @brief Detach and dispose all F1-U proxies associated with @p rnti.
     *
     * @param rnti Target UE C-RNTI whose F1-U proxies are released.
     */
    void DetachBearersForUe(uint16_t rnti);

    /**
     * @brief Release all trace hooks and owned F1-C/F1-U proxies.
     */
    void Cleanup();

    Ptr<NrGnbNetDevice> m_gnbDev;            ///< Managed satellite gNB net device
    Ptr<NrGnbRrc> m_rrc;                     ///< Managed gNB RRC with connected trace callbacks
    Ptr<NrNtnF1CProxy> m_f1cProxy;           ///< Installed F1-C control-plane delay proxy
    DelayProviderCallback m_delayCb;         ///< Optional dynamic one-way feeder delay provider
    Time m_fixedDelay{MilliSeconds(4)};      ///< Fallback fixed one-way feeder delay
    uint32_t m_duDesiredBufferBytes{262144}; ///< Desired DU RLC buffer budget for F1-U proxies
    Time m_dddsInterval{MilliSeconds(10)};   ///< DDDS reporting periodicity for F1-U proxies
    bool m_disposed{false};                  ///< True once DoDispose() or destructor ran
    bool m_tracesConnected{false};           ///< True while RRC trace callbacks are connected
    std::map<uint16_t, Ptr<NrUeManager>>
        m_hookedUeManagers; ///< Active NrUeManagers hooked on DrbCreated, keyed by RNTI

    /// Active F1-U proxies keyed by (static_cast<uint32_t>(rnti) << 8) | drbId
    std::map<uint32_t, Ptr<NrNtnF1UProxy>> m_f1uProxies;
};

} // namespace ns3

#endif // NR_NTN_F1_SPLIT_H
