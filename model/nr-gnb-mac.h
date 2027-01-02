// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_GNB_MAC_H
#define NR_GNB_MAC_H

#include "nr-ccm-mac-sap.h"
#include "nr-gnb-cmac-sap.h"
#include "nr-mac-pdu-info.h"
#include "nr-mac-sap.h"
#include "nr-mac-sched-sap.h"
#include "nr-mac-scheduler.h"
#include "nr-phy-mac-common.h"
#include "nr-phy-sap.h"

#include "ns3/nr-export.h"
#include "ns3/traced-callback.h"

#include <deque>
#include <memory>

namespace ns3
{

class NrControlMessage;
class NrRarMessage;
class BeamId;

/**
 * @ingroup gnb-mac
 * @brief The MAC class for the gnb
 *
 * @section gnb_mac_general General information
 *
 * @todo fill gnb-mac general information doxygen part
 *
 * @section gnb_mac_configuration Configuration
 *
 * The user can configure the class using the method NrHelper::SetGnbMacAttribute(),
 * or by directly calling `SetAttribute` on the MAC pointer. The list of
 * attributes is reported below, in the Attributes section.
 *
 * @section gnb_mac_trace CTRL Traces for CTRL messages
 *
 * The class has two attributes that signals to the eventual listener the
 * transmission or the reception of CTRL messages. One is GnbMacRxedCtrlMsgsTrace,
 * and the other is GnbMacTxedCtrlMsgsTrace. For what regards the UE, you will
 * find more information in the NrUePhy class documentation.
 */
class NR_EXPORT NrGnbMac : public Object
{
    friend class NrGnbMacMemberGnbCmacSapProvider;
    friend class NrMacGnbMemberPhySapUser;
    friend class NrMacMemberMacCschedSapUser;
    friend class NrMacMemberMacSchedSapUser;
    friend class GnbMacMemberNrMacSapProvider<NrGnbMac>;
    friend class MemberNrCcmMacSapProvider<NrGnbMac>;

  public:
    /**
     * @brief Get the TypeId
     * @return the TypeId
     */
    static TypeId GetTypeId();
    /**
     * @brief NrGnbMac constructor
     */
    NrGnbMac();
    /**
     * @brief ~NrGnbMac
     */
    ~NrGnbMac() override;

    /**
     * @brief Sets the number of RBs per RBG. Currently it can be
     * configured by the user, while in the future it will be configured
     * by the RRC based on the type of configuration and the bandwidth.
     * @param rbgSize Number of RBs per RBG
     */
    void SetNumRbPerRbg(uint32_t rbgSize);

    /**
     * @return The number of resource blocks per resource block group.
     * This function will be called through SAP interfaces by PHY and scheduler,
     * to obtain this information from MAC.
     * Note that this functions can be named without "Do" prefix,
     * since it does not change the state of the object and can be exposed to
     * everyone, not only through SAP.
     *
     */
    uint32_t GetNumRbPerRbg() const;

    /**
     * @brief Sets the number of HARQ processes
     * @param numHarqProcess the maximum number of harq processes
     */
    void SetNumHarqProcess(uint8_t numHarqProcess);

    /**
     * @return number of HARQ processes
     */
    uint8_t GetNumHarqProcess() const;

    /**
     * @brief Retrieve the number of DL ctrl symbols configured in the scheduler
     * @return the number of DL ctrl symbols
     */
    virtual uint8_t GetDlCtrlSyms() const;

    /**
     * @brief Retrieve the number of UL ctrl symbols configured in the scheduler
     * @return the number of UL ctrl symbols
     */
    virtual uint8_t GetUlCtrlSyms() const;

    virtual bool IsHarqReTxEnable() const;

    /**
     * @brief Perform DL scheduling decision for the indicated slot
     * @param sfnSf the slot to fill with scheduling decisions
     * @param type TDD slot type
     *
     * The MAC should perform its operations (including the scheduler) for DL.
     * Please note that what is decided in this slot will reach the air later
     * (depending on the L1L2CTRL latency parameter).
     */
    virtual void DoSlotDlIndication(const SfnSf& sfnSf, LteNrTddSlotType type);

    /**
     * @brief Perform UL scheduling decision for the indicated slot
     * @param sfnSf the slot to fill with scheduling decisions
     * @param type TDD slot type
     *
     * The MAC should perform its operations (including the scheduler) for UL.
     * Please note that what is decided in this slot will reach the air later
     * (depending on the L1L2CTRL latency and the UL Sched delay (K2) parameters).
     */
    virtual void DoSlotUlIndication(const SfnSf& sfnSf, LteNrTddSlotType type);

    /**
     * @brief Forward UL slot relocation from PHY to the MAC scheduler when CellSpecificKoffset
     *        increases mid-simulation.
     *
     * @param oldSfn Original scheduled UL slot SfnSf.
     * @param newSfn Destination UL slot SfnSf.
     * @param keepOldUlCtrl True if @p oldSfn remains a DL-capable TDD slot whose upcoming
     *                      ScheduleDl() must still reserve UL CTRL symbols at @p oldSfn.
     * @return True if scheduler bookkeeping migrated cleanly, false to decline migration.
     */
    virtual bool DoRelocateUlSlotAllocation(const SfnSf& oldSfn,
                                            const SfnSf& newSfn,
                                            bool keepOldUlCtrl);

    /**
     * @brief Set the current sfn
     * @param sfn Current sfn
     */
    virtual void SetCurrentSfn(const SfnSf& sfn);

    void SetForwardUpCallback(Callback<void, Ptr<Packet>> cb);

    NrGnbPhySapUser* GetPhySapUser();
    void SetPhySapProvider(NrPhySapProvider* ptr);

    NrMacSchedSapUser* GetNrMacSchedSapUser();
    void SetNrMacSchedSapProvider(NrMacSchedSapProvider* ptr);

    NrMacCschedSapUser* GetNrMacCschedSapUser();
    void SetNrMacCschedSapProvider(NrMacCschedSapProvider* ptr);

    NrMacSapProvider* GetMacSapProvider();
    NrGnbCmacSapProvider* GetGnbCmacSapProvider();

    void SetGnbCmacSapUser(NrGnbCmacSapUser* s);

    /**
     * @brief Get the gNB-ComponentCarrierManager SAP User
     * @return a pointer to the SAP User of the ComponentCarrierManager
     */
    NrCcmMacSapProvider* GetNrCcmMacSapProvider();

    /**
     * @brief Set the ComponentCarrierManager SAP user
     * @param s a pointer to the ComponentCarrierManager provider
     */
    void SetNrCcmMacSapUser(NrCcmMacSapUser* s);

    /**
     * @brief A Beam for a user has changed
     * @param beamId new beam ID
     * @param rnti 16-bit C-RNTI of the user
     */
    void BeamChangeReport(BeamId beamId, uint16_t rnti);

    /**
     * @brief Send a 3GPP MAC CE (LCID 61) 6-bit Timing Advance Command to a UE over DL CTRL.
     */
    void SendTimingAdvanceCommand(uint16_t rnti, uint8_t taCommand6Bit);

    /**
     * @brief Configure optional 12-bit RAR TA command injection (fixed value or per-RNTI callback).
     */
    typedef Callback<uint16_t, uint16_t> RarTaCommandCallback;
    void SetRarTaCommandCallback(RarTaCommandCallback cb);
    void SetFixedRarTaCommand(uint16_t ta12Bit, bool enable = true);

    /**
     * @brief Chronological record of a gNB-issued closed-loop TA command (RAR or MAC CE)
     *        for causal matching against arriving NTN_TA_REPORT messages.
     */
    struct NR_EXPORT ClosedLoopTaCommandRecord
    {
        Time txTime{Seconds(0)};        ///< Earliest gNB DL on-air transmission start time
        Time txEndTime{Seconds(0)};     ///< Earliest gNB DL CTRL on-air transmission end time
        double closedLoopAfterSec{0.0}; ///< Authoritative UE N_TA [s] after applying this command
    };

    /**
     * @brief Per-UE timing advance state maintained across paired BWPs of a gNB cell.
     */
    struct NR_EXPORT UeTaEntry
    {
        bool hasReport{false};           ///< True once an over-the-air NTN_TA_REPORT arrived
        Time reportedTa{Seconds(0)};     ///< Latest UE-reported total timing advance
        double taCommonAtReportSec{0.0}; ///< SIB19 common TA [s] when report was recorded
        double closedLoopDeltaSec{0.0};  ///< Unacknowledged closed-loop TA delta since report [s]
        bool hasRarTa{false};            ///< True if gNB issued a 12-bit RAR TA command
        double rarTaSec{0.0};            ///< Latest 12-bit RAR TA command value [s]
        double closedLoopTotalSec{0.0};  ///< Authoritative gNB-commanded UE N_TA [s]
        double closedLoopAtReportSec{
            0.0}; ///< Commanded UE N_TA [s] causally reflected in latest report
        std::deque<ClosedLoopTaCommandRecord>
            pendingTaCommands; ///< Commands not yet causally retired by an NTN_TA_REPORT
    };

    /**
     * @brief Shared gNB-cell timing advance table visible to paired DL and UL BWP MACs.
     */
    using UeTaMap = std::unordered_map<uint16_t, UeTaEntry>;

    /**
     * @brief Attach a shared per-cell timing advance map across paired BWPs of a gNB.
     *
     * @param taMap Shared timing advance table pointer.
     */
    void SetSharedUeTaMap(std::shared_ptr<UeTaMap> taMap);

    /**
     * @brief Retrieve the shared per-cell timing advance map.
     *
     * @return Shared timing advance table pointer.
     */
    std::shared_ptr<UeTaMap> GetSharedUeTaMap() const;

    /**
     * @brief Retrieve the latest NTN TA report received from a UE (Seconds(0) if none),
     *        adjusted for subsequent SIB19 common TA drift and gNB closed-loop TA commands.
     *
     * @param rnti UE RNTI.
     * @return Effective UE-reported timing advance, or Seconds(0) if unreported.
     */
    Time GetUeReportedTa(uint16_t rnti) const;

    /**
     * @brief Check whether an over-the-air NTN TA report has been received for a UE.
     *
     * @param rnti UE RNTI.
     * @return True if at least one NTN_TA_REPORT has been received for rnti.
     */
    bool HasUeReportedTa(uint16_t rnti) const;

    /**
     * @brief Retrieve effective gNB-known timing advance for scheduling a UE.
     *
     * Prefers over-the-air UE-reported TA (with SIB19 common TA drift and closed-loop
     * RAR/MAC-CE updates), falling back to gNB cell-side reference TA only prior to the
     * first NTN_TA_REPORT during initial random access.
     *
     * @param rnti UE RNTI.
     * @return Effective gNB-known timing advance for rnti.
     */
    Time GetEffectiveUeTimingAdvance(uint16_t rnti) const;

    /**
     * @brief Get the configured RACH RAR response window size in slots.
     *
     * @return RAR response window size in slots.
     */
    uint8_t GetRaResponseWindowSize() const;

    /**
     * TracedCallback signature for DL and UL data scheduling events.
     *
     * @param [in] frame Frame number
     * @param [in] subframe Subframe number
     * @param [in] slotNum Slot number
     * @param [in] symStart Symbol start
     * @param [in] numSym Number of symbols
     * @param [in] tbSize The TB size
     * @param [in] mcs MCS
     * @param [in] rnti RNTI
     * @param [in] bwpId BandWidth Part id
     * ...
     */
    typedef void (*SchedulingTracedCallback)(uint32_t frameNum,
                                             uint32_t subframeNum,
                                             uint32_t slotNum,
                                             uint8_t symStart,
                                             uint8_t numSym,
                                             uint32_t tbSize,
                                             uint32_t mcs,
                                             uint32_t rnti,
                                             uint8_t bwpId);

    /**
     * TracedCallback signature for SR scheduling events.
     *
     * @param [in] rnti The C-RNTI identifying the UE.
     * @param [in] bwpId The component carrier ID of this MAC.
     */
    typedef void (*SrTracedCallback)(const uint8_t bwpId, const uint16_t rnti);

    /**
     *  TracedCallback signature for Gnb Mac Received Control Messages.
     *
     * @param [in] imsi
     * @param [in] frame Frame number.
     * @param [in] subframe Subframe number.
     * @param [in] slot number.
     * @param [in] VarTti
     * @param [in] cellId
     * @param [in] rnti
     * @param [in] bwpId
     * @param [in] pointer to msg to get the msg type
     */
    typedef void (*RxedGnbMacCtrlMsgsTracedCallback)(const uint64_t imsi,
                                                     const SfnSf sfn,
                                                     const uint16_t cellId,
                                                     const uint16_t rnti,
                                                     const uint8_t bwpId,
                                                     Ptr<NrControlMessage>);

    /**
     *  TracedCallback signature for Gnb Mac Transmitted Control Messages.
     *
     * @param [in] imsi
     * @param [in] frame Frame number.
     * @param [in] subframe Subframe number.
     * @param [in] slot number.
     * @param [in] VarTti
     * @param [in] cellId
     * @param [in] rnti
     * @param [in] bwpId
     * @param [in] pointer to msg to get the msg type
     */
    typedef void (*TxedGnbMacCtrlMsgsTracedCallback)(const uint64_t imsi,
                                                     const SfnSf sfn,
                                                     const uint16_t cellId,
                                                     const uint16_t rnti,
                                                     const uint8_t bwpId,
                                                     Ptr<NrControlMessage>);

  protected:
    /**
     * @brief DoDispose method inherited from Object
     */
    void DoDispose() override;
    /**
     * @brief Get the bwp id of this MAC
     * @return the bwp id
     */
    uint16_t GetBwpId() const;

    /**
     * @brief Get the cell id of this MAC
     * @return the cell id
     */
    uint16_t GetCellId() const;

    /**
     * @brief Get a DCI for the DL CTRL symbol
     * @return a DL CTRL allocation
     */
    std::shared_ptr<DciInfoElementTdma> GetDlCtrlDci() const;

    /**
     * @brief Get a DCI for the UL CTRL symbol
     * @return a UL CTRL allocation
     */
    std::shared_ptr<DciInfoElementTdma> GetUlCtrlDci() const;

  private:
    void ReceiveRachPreamble(uint32_t raId);
    void DoReceiveRachPreamble(uint32_t raId);
    void ReceiveBsrMessage(MacCeElement bsr);
    void DoReportMacCeToScheduler(nr::MacCeListElement_s bsr);
    /**
     * @brief Called by CCM to inform us that we are the addressee of a SR.
     * @param rnti RNTI that requested to be scheduled
     */
    void DoReportSrToScheduler(uint16_t rnti);
    void DoReceivePhyPdu(Ptr<Packet> p);
    void DoReceiveControlMessage(Ptr<NrControlMessage> msg);
    virtual void DoSchedConfigIndication(NrMacSchedSapUser::SchedConfigIndParameters ind);
    // forwarded from NrMacSapProvider
    void DoTransmitPdu(NrMacSapProvider::TransmitPduParameters);
    void DoTransmitBufferStatusReport(NrMacSapProvider::BufferStatusReportParameters);
    void DoUlCqiReport(NrMacSchedSapProvider::SchedUlCqiInfoReqParameters ulcqi);
    // forwarded from NrMacCchedSapUser
    void DoCschedCellConfigCnf(NrMacCschedSapUser::CschedCellConfigCnfParameters params);
    void DoCschedUeConfigCnf(NrMacCschedSapUser::CschedUeConfigCnfParameters params);
    void DoCschedLcConfigCnf(NrMacCschedSapUser::CschedLcConfigCnfParameters params);
    void DoCschedLcReleaseCnf(NrMacCschedSapUser::CschedLcReleaseCnfParameters params);
    void DoCschedUeReleaseCnf(NrMacCschedSapUser::CschedUeReleaseCnfParameters params);
    void DoCschedUeConfigUpdateInd(NrMacCschedSapUser::CschedUeConfigUpdateIndParameters params);
    void DoCschedCellConfigUpdateInd(
        NrMacCschedSapUser::CschedCellConfigUpdateIndParameters params);
    // forwarded from NrGnbCmacSapProvider
    void DoConfigureMac(uint16_t ulBandwidth, uint16_t dlBandwidth);
    void DoAddUe(uint16_t rnti);
    void DoRemoveUe(uint16_t rnti);
    void DoAddLc(NrGnbCmacSapProvider::LcInfo lcinfo, NrMacSapUser* msu);
    void DoReconfigureLc(NrGnbCmacSapProvider::LcInfo lcinfo);
    void DoReleaseLc(uint16_t rnti, uint8_t lcid);
    void UeUpdateConfigurationReq(NrGnbCmacSapProvider::UeConfig params);
    NrGnbCmacSapProvider::RachConfig DoGetRachConfig();
    NrGnbCmacSapProvider::AllocateNcRaPreambleReturnValue DoAllocateNcRaPreamble(uint16_t rnti);

    /**
     * @brief Process the newly received DL HARQ feedback
     * @param params the DL HARQ feedback
     */
    void DoDlHarqFeedback(const DlHarqInfo& params);
    /**
     * @brief Process the newly received UL HARQ feedback
     * @param params the UL HARQ feedback
     */
    void DoUlHarqFeedback(const UlHarqInfo& params);

    /**
     * @brief Create RAR elements and set DCI,
     * RA preamble to the RAR elements to be sent by
     * PHY through RAR control message
     * @param slotAllocInfo Allocations that come from scheduler
     *
     * Removes matched entries from m_rapIdRntiMap.
     */
    void DoBuildRarList(SlotAllocInfo& slotAllocInfo);

    /**
     * @brief Clean up RAPID-to-RNTI state for a deferred RACH request that expired past
     *        ra-ResponseWindow.
     *
     * @param rnti Expired RACH RNTI.
     */
    void DoNotifyRachExpired(uint16_t rnti);

  private:
    bool HasMsg3Allocations(const SlotAllocInfo& slotInfo);

    struct NR_EXPORT NrDlHarqProcessInfo
    {
        Ptr<PacketBurst> m_pktBurst;
        // maintain list of LCs contained in this TB
        // used to signal HARQ failure to RLC handlers
        std::vector<uint8_t> m_lcidList;
        uint64_t m_tbGenId{0}; ///< Monotonic TB generation ID of the buffered TB (0 = untagged)
    };

    typedef std::vector<NrDlHarqProcessInfo> NrDlHarqProcessesBuffer_t;

    NrMacSapProvider* m_macSapProvider;
    NrGnbCmacSapProvider* m_cmacSapProvider;
    NrGnbCmacSapUser* m_cmacSapUser;
    NrPhySapProvider* m_phySapProvider{nullptr};
    NrGnbPhySapUser* m_phySapUser;

    NrMacSchedSapProvider* m_macSchedSapProvider;
    NrMacSchedSapUser* m_macSchedSapUser;
    NrMacCschedSapProvider* m_macCschedSapProvider;
    NrMacCschedSapUser* m_macCschedSapUser;

    // Sap For ComponentCarrierManager 'Uplink case'
    NrCcmMacSapProvider* m_ccmMacSapProvider; ///< CCM MAC SAP provider
    NrCcmMacSapUser* m_ccmMacSapUser;         ///< CCM MAC SAP user

    uint32_t m_numRbPerRbg{0}; //!< number of resource blocks within the channel bandwidth

    uint8_t m_numHarqProcess{20}; //!< number of HARQ processes

    std::unordered_map<uint32_t, struct NrMacPduInfo> m_macPduMap;

    Callback<void, Ptr<Packet>> m_forwardUpCallback;

    std::vector<DlCqiInfo> m_dlCqiReceived;
    std::vector<NrMacSchedSapProvider::SchedUlCqiInfoReqParameters> m_ulCqiReceived;
    std::vector<MacCeElement> m_ulCeReceived; // CE received (BSR up to now)

    // start of RACH related member variables
    uint8_t m_numberOfRaPreambles;  ///< number of RA preambles
    uint8_t m_preambleTransMax;     ///< preamble transmit maximum
    uint8_t m_raResponseWindowSize; ///< RA response window size
    uint8_t m_connEstFailCount;     ///< the counter value for T300 timer expiration

    /**
     * info associated with a preamble allocated for non-contention based RA
     *
     */
    struct NR_EXPORT NcRaPreambleInfo
    {
        uint16_t rnti;   ///< rnti previously allocated for this non-contention based RA procedure
        Time expiryTime; ///< value the expiration time of this allocation (so that stale preambles
                         ///< can be reused)
    };

    /**
     * map storing as key the random access preamble IDs allocated for
     * non-contention based access, and as value the associated info
     *
     */
    std::map<uint8_t, NcRaPreambleInfo> m_allocatedNcRaPreambleMap;
    std::map<uint8_t, uint32_t> m_receivedRachPreambleCount;
    // end of RACH related member variables

    std::unordered_map<uint16_t, std::unordered_map<uint8_t, NrMacSapUser*>> m_rlcAttached;

    std::vector<DlHarqInfo> m_dlHarqInfoReceived; // DL HARQ feedback received
    std::vector<UlHarqInfo> m_ulHarqInfoReceived; // UL HARQ feedback received
    std::unordered_map<uint16_t, NrDlHarqProcessesBuffer_t>
        m_miDlHarqProcessesPackets; // Packet under transmission of the DL HARQ process

    TracedCallback<NrSchedulingCallbackInfo> m_dlScheduling;
    TracedCallback<NrSchedulingCallbackInfo> m_ulScheduling;

    std::list<uint16_t> m_srRntiList; //!< List of RNTI that requested a SR

    std::unordered_map<uint16_t, uint32_t> m_rapIdRntiMap; //!< RAPID RNTI map
    std::unordered_map<uint16_t, uint16_t>
        m_msg3CrntiAliasMap; ///< Msg3 T-C-RNTI to active C-RNTI map (C-RNTI MAC CE)

    TracedCallback<uint8_t, uint16_t> m_srCallback; //!< Callback invoked when a UE requested a SR

    uint16_t m_bandwidthInRbg{0}; //!< BW in RBG. Set by RRC through ConfigureMac

    SfnSf m_currentSlot;          ///< Current on-air SfnSf reported by PHY
    bool m_hasCurrentSlot{false}; ///< True once SetCurrentSfn() has initialized m_currentSlot

    /**
     * Trace information regarding gNB MAC Received Control Messages
     * Frame number, Subframe number, slot, VarTtti, nodeId, rnti,
     * bwpId, pointer to message in order to get the msg type
     */
    TracedCallback<uint64_t, SfnSf, uint16_t, uint16_t, uint8_t, Ptr<const NrControlMessage>>
        m_macRxedCtrlMsgsTrace;

    /**
     * Trace information regarding gNB MAC Transmitted Control Messages
     * IMSI, Frame number, Subframe number, slot, VarTtti, nodeId, rnti,
     * bwpId, pointer to message in order to get the msg type
     */
    TracedCallback<uint64_t, SfnSf, uint16_t, uint16_t, uint8_t, Ptr<const NrControlMessage>>
        m_macTxedCtrlMsgsTrace;

    /**
     * Trace DL HARQ info list elements.
     */
    TracedCallback<const DlHarqInfo&> m_dlHarqFeedback;

    void ProcessRaPreambles(const SfnSf& sfnSf);
    void SetNumberOfRaPreambles(uint8_t numberOfRaPreambles);
    void SetPreambleTransMax(uint8_t preambleTransMax);
    void SetRaResponseWindowSize(uint8_t raResponseWindowSize);
    void SetConnEstFailCount(uint8_t connEstFailCount);

    /**
     * @brief Commit closed-loop TA tracking and dispatch a 6-bit MAC CE TA_CMD to PHY.
     *
     * @param rnti Target UE RNTI.
     * @param taCommand6Bit 6-bit MAC CE TA command index (0..63).
     * @param targetTxSfn Optional exact on-air DL slot for HD-FDD slot-pinned transmission.
     */
    void DispatchTimingAdvanceCommand(uint16_t rnti,
                                      uint8_t taCommand6Bit,
                                      const SfnSf* targetTxSfn);

    /**
     * @brief Attempt to schedule and reserve pending HD-FDD TA_CMD messages on @p dlCtrlSfn.
     *
     * @param dlCtrlSfn Candidate on-air DL CTRL slot SfnSf.
     */
    void FlushPendingHdFddTaCommands(const SfnSf& dlCtrlSfn);

    /**
     * @brief Deferred HD-FDD 6-bit MAC CE TA command awaiting a conflict-free DL CTRL slot.
     */
    struct PendingTaCommand
    {
        uint16_t rnti{0};          ///< Target UE RNTI
        uint8_t taCommand6Bit{31}; ///< 6-bit MAC CE TA command index (0..63)
    };

    RarTaCommandCallback m_rarTaCommandCallback;
    uint16_t m_fixedRarTaCommand{0};
    bool m_hasFixedRarTaCommand{false};
    std::shared_ptr<UeTaMap> m_sharedUeTaMap; ///< Per-cell shared UE TA table across paired BWPs
    std::deque<PendingTaCommand>
        m_pendingHdFddTaCmds; ///< HD-FDD TA_CMDs awaiting conflict-free DL CTRL slots
};

} // namespace ns3

#endif /* NR_GNB_MAC_H */
