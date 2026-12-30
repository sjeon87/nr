// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_UE_PHY_H
#define NR_UE_PHY_H

#include "nr-amc.h"
#include "nr-harq-phy.h"
#include "nr-phy-sap.h"
#include "nr-phy.h"
#include "nr-pm-search.h"
#include "nr-ue-cphy-sap.h"

#include "ns3/nr-export.h"
#include "ns3/traced-callback.h"

#include <deque>
#include <memory>
#include <utility>

namespace ns3
{

extern const Time NR_DEFAULT_PMI_INTERVAL_WB; // Wideband PMI update interval
extern const Time NR_DEFAULT_PMI_INTERVAL_SB; // Subband PMI update interval

class NrChAccessManager;
class BeamManager;
class BeamId;
class NrUePowerControl;
class NrNtnTimingAdvance;

/**
 * @ingroup ue-phy
 * @brief The UE PHY class
 *
 * This class represents the PHY in the User Equipment. Much of the processing
 * and scheduling is done inside the gNb, so the user is a mere "executor"
 * of the decision of the base station.
 *
 * The slot processing is the same as the gnb phy, working as a state machine
 * in which the processing is done at the beginning of the slot.
 *
 * @section ue_phy_conf Configuration
 *
 * The attributes of this class (described in the section Attributes) can be
 * configured through a direct call to `SetAttribute` or, before the PHY creation,
 * with the helper method NrHelper::SetUePhyAttribute().
 *
 * @section ue_phy_attach Attachment to a GNB
 *
 * In theory, much of the configuration should pass through RRC, and through
 * messages that come from the gNb. However, we still are not at this level,
 * and we have to rely on direct calls to configure the same values between
 * the gnb and the ue. At this moment, the call that the helper has to perform
 * are in NrHelper::AttachToGnb().
 *
 * To initialize the class, you must call also SetSpectrumPhy() and StartEventLoop().
 * Usually, this is taken care inside the helper.
 *
 * @see NrPhy::SetSpectrumPhy()
 * @see NrPhy::StartEventLoop()
 */
class NR_EXPORT NrUePhy : public NrPhy
{
    friend class UeMemberNrUePhySapProvider;
    friend class MemberNrUeCphySapProvider<NrUePhy>;
    friend class NrHelper;

  public:
    /**
     * @brief Get the object TypeId
     * @return the object type id
     */
    static TypeId GetTypeId();

    /**
     * @brief NrUePhy default constructor.
     */
    NrUePhy();

    /**
     * @brief ~NrUePhy
     */
    ~NrUePhy() override;

    /**
     * @brief Retrieve the pointer for the C PHY SAP provider (AKA the PHY interface towards the
     * RRC) \return the C PHY SAP pointer
     */
    NrUeCphySapProvider* GetUeCphySapProvider() __attribute__((warn_unused_result));

    /**
     * @brief Install ue C PHY SAP user (AKA the PHY interface towards the RRC)
     * @param s the C PHY SAP user pointer to install
     */
    void SetUeCphySapUser(NrUeCphySapUser* s);

    /**
     * @brief Install the PHY sap user (AKA the UE MAC)
     *
     * @param ptr the PHY SAP user pointer to install
     */
    void SetPhySapUser(NrUePhySapUser* ptr);

    /*
     * @brief Enable or disable uplink power control
     * @param enable parameter that enables or disables power control
     */
    void SetEnableUplinkPowerControl(bool enable);
    /**
     * @brief Set alpha parameter for the calculation of the CSI interference covariance matrix
     * moving average
     * @param alpha the alpha parameter for the computation of the moving average
     */
    void SetAlphaCovMat(double alpha);
    /**
     * @return the alpha parameter used for the computation of the CSI interference covariance
     * matrix moving average
     */
    double GetAlphaCovMat() const;
    /**
     * @brief Sets CSI-IM duration in the number of OFDM symbols, if enabled
     * @param csiImDuration the duration of CSI-IM if enabled, see NrHelper
     */
    void SetCsiImDuration(uint8_t csiImDuration);
    /**
     * @return The duration of CSI-IM
     */
    uint8_t GetCsiImDuration() const;
    /**
     * @brief Set the transmission power for the UE
     *
     * Please note that there is also an attribute ("NrUePhy::TxPower")
     * @param pow power
     */
    void SetTxPower(double pow);

    /**
     * @brief Retrieve the TX power of the UE
     *
     * Please note that there is also an attribute ("NrGnbPhy::TxPower")
     * @return the TX power of the UE
     */
    double GetTxPower() const override;

    /**
     * @brief Returns the latest measured RSRP value
     * Called by NrUePowerControl.
     */
    double GetRsrp() const;

    /**
     * @brief Set number of Qout evaluation subframes
     *
     * The number passed to this method should be multiple
     * of 10. This number specifies the total number of consecutive
     * subframes, which corresponds to the Qout evaluation period.
     *
     * @param numSubframes the number of subframes
     */
    void SetNumQoutEvalSf(uint16_t numSubframes);
    /**
     * @brief Set number of Qin evaluation subframes
     *
     * The number passed to this method should be multiple
     * of 10. This number specifies the total number of consecutive
     * subframes, which corresponds to the Qin evaluation period.
     *
     * @param numSubframes the number of subframes
     */
    void SetNumQinEvalSf(uint16_t numSubframes);
    /**
     * @brief Get number of Qout evaluation subframes
     *
     * The number returned by this method specifies the
     * total number of consecutive subframes, which corresponds
     * to the Qout evaluation period.
     *
     * @return the number of consecutive subframes used for Qout evaluation
     */
    uint16_t GetNumQoutEvalSf() const;
    /**
     * @brief Get number of Qin evaluation subframes
     *
     * The number returned by this method specifies the
     * total number of consecutive subframes, which corresponds
     * to the Qin evaluation period.
     *
     * @return the number of consecutive subframes used for Qin evaluation
     */
    uint16_t GetNumQinEvalSf() const;

    /**
     * @brief Get NR uplink power control entity
     *
     * @return ptr pointer to NR uplink power control entity
     */
    Ptr<NrUePowerControl> GetUplinkPowerControl() const;

    /**
     * @brief Allow configuration of uplink power control algorithm.
     * E.g. necessary in FDD, when measurements are received in
     * downlink BWP, but they are used in uplink BWP
     * NOTE: This way of configuring is a temporal solution until
     * BWP manager has this function implemented for UL PC, FFR,
     * algorithm and similar algorithms, in which is needed to have
     * a pair of DL and UL BWPs. In future this function will be called
     * only by a friend class.
     * @param pc Pointer to NrUePowerControl
     */
    void SetUplinkPowerControl(Ptr<NrUePowerControl> pc);

    /**
     * @brief Register the UE to a certain Gnb
     *
     * Install the configuration parameters in the UE.
     *
     * @param bwpId the bwp id to which this PHY is attaching to
     *
     *
     */
    void RegisterToGnb(uint16_t cellId) override;

    /**
     * @brief Set the AMC pointer from the GNB
     * @param amc The DL AMC of the GNB. This will be used to create the DL CQI
     * that will be sent to the GNB.
     *
     * This function will be soon deprecated, hopefully with some values that
     * comes from RRC. For the moment, it is called by the helper at the
     * registration time.
     *
     */
    void SetDlAmc(const Ptr<const NrAmc>& amc);

    /**
     * @brief Set the number of UL CTRL symbols
     * @param ulCtrlSyms value
     *
     * This function will be soon deprecated, hopefully with a value that
     * comes from RRC. For the moment, it is called by the helper at the
     * registration time.
     */
    void SetUlCtrlSyms(uint8_t ulCtrlSyms);

    /**
     * @brief Retrieve the number of UL CTRL symbols configured on this UE PHY.
     *
     * @return Number of UL CTRL symbols per slot.
     */
    uint8_t GetUlCtrlSyms() const;

    /**
     * @brief Set the number of DL CTRL symbols
     * @param dlCtrlSyms value
     *
     * This function will be soon deprecated, hopefully with a value that
     * comes from RRC. For the moment, it is called by the helper at the
     * registration time.
     */
    void SetDlCtrlSyms(uint8_t dlCtrlSyms);

    /**
     * @brief Retrieve the number of DL CTRL symbols configured on this UE PHY.
     *
     * @return Number of DL CTRL symbols per slot.
     */
    uint8_t GetDlCtrlSyms() const;

    /**
     * @brief Function that sets the number of RBs per RBG.
     * This function will be soon deprecated, as soon as all the functions at
     * gNb PHY, MAC and UE PHY that work with DCI bitmask start
     * to work on level of RBs instead of RBGs.
     * This function is configured by helper
     *
     * @param numRbPerRbg Number of RBs per RBG
     */
    void SetNumRbPerRbg(uint32_t numRbPerRbg);

    /**
     * @brief Set the UE pattern.
     *
     * Temporary.
     * @param pattern The UE pattern
     */
    void SetPattern(const std::string& pattern);

    /**
     * @brief Receive a list of CTRL messages
     *
     * Connected by the helper to a callback of the spectrum.
     *
     * @param msg Message
     */
    void PhyCtrlMessagesReceived(const Ptr<NrControlMessage>& msg);

    /**
     * @brief Receive a PHY data packet
     *
     * Connected by the helper to a callback of the spectrum.
     *
     * @param p Received packet
     */
    void PhyDataPacketReceived(const Ptr<Packet>& p);

    /**
     * @brief Generate a DL CQI report
     *
     * Connected by the helper to a callback in corresponding ChunkProcessor
     *
     * @param sinr the SINR
     */
    void GenerateDlCqiReport(const SpectrumValue& sinr);

    /**
     * @brief Get the current RNTI of the user
     *
     * @return the current RNTI of the user
     */
    uint16_t GetRnti() const __attribute__((warn_unused_result));

    /**
     * @brief Get the HARQ feedback (on the transmission) from
     * NrSpectrumPhy and send it through ideal PUCCH to gNB
     *
     * Connected by the helper to a spectrum phy callback
     *
     * @param m the HARQ feedback
     */
    void EnqueueDlHarqFeedback(const DlHarqInfo& m);

    /**
     * @brief Send a DL HARQ feedback, unless the PHY left the cell of the
     * transmission (its RNTI changed) since the transmission was received
     * @param msg the DL HARQ feedback message
     */
    void SendDlHarqFeedback(Ptr<NrDlHarqFeedbackMessage> msg);

    /**
     *  TracedCallback signature for DL CTRL SINR trace callback
     *
     * @param [in] cellId
     * @param [in] rnti
     * @param [in] sinr
     * @param [in] bwpId
     */
    typedef void (*DlCtrlSinrTracedCallback)(uint16_t, uint16_t, double, uint16_t);

    /**
     *  TracedCallback signature for DL DATA SINR trace callback
     *
     * @param [in] cellId
     * @param [in] rnti
     * @param [in] sinr Linear SINR (not dB), averaged over the allocated RBs
     * @param [in] bwpId
     */
    typedef void (*DlDataSinrTracedCallback)(uint16_t, uint16_t, double, uint16_t);

    /**
     *  TracedCallback signature for CqiFeedback trace callback
     *
     * @param [in] rnti
     * @param [in] CQI
     * @param [in] MCS
     * @param [in] RI (rank indicator)
     */
    typedef void (*CqiFeedbackTracedCallback)(uint16_t, uint8_t, uint8_t, uint8_t);

    /**
     *  TracedCallback signature for Ue Phy Received Control Messages.
     *
     * @param [in] sfnSf Frame, subframe, slot number, numerology object
     * @param [in] nodeId
     * @param [in] rnti
     * @param [in] bwpId
     * @param [in] ptr pointer to msg to get the msg type
     */
    typedef void (*RxedUePhyCtrlMsgsTracedCallback)(const SfnSf sfnSf,
                                                    const uint16_t nodeId,
                                                    const uint16_t rnti,
                                                    const uint8_t bwpId,
                                                    Ptr<NrControlMessage> ptr);

    /**
     *  TracedCallback signature for Ue Phy Transmitted Control Messages.
     *
     * @param [in] sfnSf Frame, subframe, slot number, numerology object
     * @param [in] nodeId
     * @param [in] rnti
     * @param [in] bwpId
     * @param [in] ptr pointer to msg to get the msg type
     */
    typedef void (*TxedUePhyCtrlMsgsTracedCallback)(const SfnSf sfnSf,
                                                    const uint16_t nodeId,
                                                    const uint16_t rnti,
                                                    const uint8_t bwpId,
                                                    Ptr<NrControlMessage>);

    /**
     *  TracedCallback signature for Ue Phy DL DCI reception.
     *
     * @param [in] frame Frame number.
     * @param [in] subframe Subframe number.
     * @param [in] slot number.
     * @param [in] VarTti
     * @param [in] nodeId
     * @param [in] rnti
     * @param [in] bwpId
     * @param [in] harq ID
     * @param [in] K1 Delay
     */
    typedef void (*RxedUePhyDlDciTracedCallback)(const SfnSf sfnSf,
                                                 const uint16_t nodeId,
                                                 const uint16_t rnti,
                                                 const uint8_t bwpId,
                                                 uint8_t harqId,
                                                 uint32_t K1Delay);

    /**
     *  TracedCallback signature for Ue Phy DL HARQ Feedback transmission.
     *
     * @param [in] frame Frame number.
     * @param [in] subframe Subframe number.
     * @param [in] slot number.
     * @param [in] VarTti
     * @param [in] nodeId
     * @param [in] rnti
     * @param [in] bwpId
     * @param [in] harq ID
     * @param [in] K1 Delay
     */
    typedef void (*TxedUePhyHarqFeedbackTracedCallback)(const SfnSf sfnSf,
                                                        const uint16_t nodeId,
                                                        const uint16_t rnti,
                                                        const uint8_t bwpId,
                                                        uint8_t harqId,
                                                        uint32_t K1Delay);

    /**
     * @brief Set the channel access manager interface for this instance of the PHY
     * @param cam the pointer to the interface
     */
    void SetCam(const Ptr<NrChAccessManager>& cam);

    const SfnSf& GetCurrentSfnSf() const override;

    // From nr phy. Not used in the UE
    BeamId GetBeamId(uint16_t rnti) const override;

    /**
     * @brief Start the ue Event Loop
     *
     * As parameters, there are the initial values for some variables.
     *
     * @param nodeId the UE nodeId
     * @param frame Frame
     * @param subframe SubF.
     * @param slot Slot
     */
    void ScheduleStartEventLoop(uint32_t nodeId,
                                uint16_t frame,
                                uint8_t subframe,
                                uint16_t slot) override;

    /**
     * @brief Attach an NTN Timing Advance & propagation-delay synchronization manager.
     * When non-null, DL BWPs synchronize their slot timeline to t_gNB + T_p(t) and FDD UL BWPs
     * advance their slot timeline by T_TA(t) so UL frames arrive aligned at gNB slot boundaries.
     */
    void SetNtnTimingAdvance(Ptr<NrNtnTimingAdvance> ntnTa);
    Ptr<NrNtnTimingAdvance> GetNtnTimingAdvance() const;
    Time GetNtnRaWindowOffset() const override;

    /**
     * @brief Immediately resynchronize the UE PHY slot event loop onto the active NTN timeline
     *        after a target-cell handover or timing-reference jump
     *        (3GPP TS 38.331 Sec. 5.3.5.5.2, TS 38.211 Sec. 4.3.1).
     *
     * Cancels any stale pending slot/VarTti events from the abandoned timeline, aligns
     * m_currentSlot and m_lastSlotStart to the target NTN timeline, and schedules the next
     * target-timeline slot boundary via ScheduleNtnStartSlot().
     */
    void ResyncNtnSlotTimeline();

    /**
     * @brief Retrieve the most recently received 3GPP Rel-17 NTN SIB19 broadcast.
     */
    bool HasSib19() const;
    NrRrcSap::SystemInformationBlockType19 GetLastSib19() const;
    uint32_t GetSib19RxCount() const;

    /**
     * @brief Transmit a 3GPP Rel-17 NTN Timing Advance Report over UL control channel.
     */
    void SendNtnTaReport();

    /**
     * @brief Shared UE-local Half-Duplex FDD (HD-FDD) RF transceiver state across paired BWPs.
     *
     * Tracks recent UL TX and DL RX wall-clock intervals on the UE's single RF front-end
     * so paired DL and UL BWP PHYs enforce mutual exclusion and Rx<->Tx switching guard
     * (3GPP TS 38.213 Sec. 11.1, TR 38.821 Sec. 7.3.1.2).
     */
    struct NR_EXPORT HdFddUeRfState
    {
        std::deque<std::pair<Time, Time>> recentUlTx; ///< Recent UL TX intervals [start, end]
        std::deque<std::pair<Time, Time>> recentDlRx; ///< Recent DL RX intervals [start, end]
    };

    /**
     * @brief Enable or disable UE-side Half-Duplex FDD (HD-FDD) RF mutual exclusion.
     *
     * @param enable True to enforce HD-FDD half-duplex RX/TX mutual exclusion and guard.
     */
    void SetHalfDuplexFdd(bool enable);

    /**
     * @brief Query whether UE-side Half-Duplex FDD (HD-FDD) mode is enabled.
     *
     * @return True if HD-FDD is enabled on this UE PHY.
     */
    bool IsHalfDuplexFdd() const;

    /**
     * @brief Configure UE-side HD-FDD Rx<->Tx RF switching guard duration.
     *
     * @param guard Switching guard duration (default 25 us per TS 38.213 Sec. 11.1).
     */
    void SetHdFddSwitchGuard(Time guard);

    /**
     * @brief Retrieve UE-side HD-FDD Rx<->Tx RF switching guard duration.
     *
     * @return Switching guard duration.
     */
    Time GetHdFddSwitchGuard() const;

    /**
     * @brief Attach a shared UE RF state across all BWP PHYs of the same NrUeNetDevice.
     *
     * @param state Shared HD-FDD RF state pointer.
     */
    void SetHdFddRfState(std::shared_ptr<HdFddUeRfState> state);

    /**
     * @brief Record a UE UL transmission window [start, end] in the shared HD-FDD RF state.
     *
     * @param start UL TX start time in UE wall-clock time.
     * @param end UL TX end time in UE wall-clock time.
     */
    void RecordHdFddUlTx(Time start, Time end);

    /**
     * @brief Record a UE DL reception window [start, end] in the shared HD-FDD RF state.
     *
     * @param start DL RX start time in UE wall-clock time.
     * @param end DL RX end time in UE wall-clock time.
     */
    void RecordHdFddDlRx(Time start, Time end);

    /**
     * @brief Check whether a candidate DL RX window conflicts with recent or scheduled UL TX
     *        within the HD-FDD switching guard.
     *
     * @param rxStart Candidate DL RX start time.
     * @param rxEnd Candidate DL RX end time.
     * @return True if the UE RF front-end is in UL TX or Tx-to-Rx switching guard.
     */
    bool HasHdFddUlTxConflict(Time rxStart, Time rxEnd) const;

    /**
     * @brief Check whether a candidate UL TX window conflicts with active, recent, or scheduled
     *        DL RX (including broadcast MIB/SIB1/SIB19) within the HD-FDD switching guard.
     *
     * @param txStart Candidate UL TX start time.
     * @param txEnd Candidate UL TX end time.
     * @return True if transmitting would overlap or violate switching guard with DL RX.
     */
    bool HasHdFddDlRxConflict(Time txStart, Time txEnd) const;

    /**
     * @brief Check whether a DL control message is relevant to this UE (broadcast or addressed
     *        to this UE's RNTI / active RACH preamble).
     *
     * @param msg Received DL control message.
     * @return True if this UE monitors/decodes msg.
     */
    bool IsDlCtrlMsgRelevantForHdFdd(const Ptr<const NrControlMessage>& msg) const;

    /**
     * @brief Check whether this UE has a decoded DL DATA allocation scheduled for its active
     *        C-RNTI (in-flight, in the current slot, or queued for a future K0 > 0 slot).
     *
     * @return True if this UE has a scheduled DL DATA allocation.
     */
    bool HasScheduledDlData() const;

    /**
     * @brief Check whether this UE has a decoded DL DATA allocation in the current slot
     *        (either queued in m_currSlotAllocInfo or popped and in-flight).
     *
     * @return True if this UE has a scheduled DL DATA allocation in the current slot.
     */
    bool HasScheduledDlDataInCurrentSlot() const;

    /**
     * @brief Called when rsReceivedPower is fired
     * @param power the power received
     */
    void ReportRsReceivedPower(const SpectrumValue& power);

    /**
     * @brief Called when DlCtrlSinr is fired
     * @param sinr the sinr PSD
     */
    void ReportDlCtrlSinr(const SpectrumValue& sinr);

    /**
     * @brief Compute the CQI based on the SINR
     *
     * The function was implemented to assist mainly the NrSpectrumPhy class
     * to include the CQI in RxPacketTraceUe trace.
     *
     * @param sinr the sinr PSD
     * @return The CQI
     */
    uint8_t ComputeCqi(const SpectrumValue& sinr);

    /**
     * @brief Receive PSS and calculate RSRQ in dBm
     *
     * @param cellId the cell ID
     * @param p PSS list
     */
    void ReceivePss(uint16_t cellId, const Ptr<SpectrumValue>& p);

    /**
     * @brief TracedCallback signature for power trace source
     *
     * It depends on the TxPower configured attribute, and the number of
     * RB allocated.
     *
     * @param [in] sfnSf Slot number
     * @param [in] v Power Spectral Density
     * @param [in] time Time for which this power is set
     * @param [in] rnti RNTI of the UE
     * @param [in] imsi IMSI of the UE
     * @param [in] bwpId Reference BWP ID
     * @param [in] cellId Reference Cell ID
     */
    typedef void (*PowerSpectralDensityTracedCallback)(const SfnSf& sfnSf,
                                                       Ptr<const SpectrumValue> v,
                                                       const Time& time,
                                                       uint16_t rnti,
                                                       uint64_t imsi,
                                                       uint16_t bwpId,
                                                       uint16_t cellId);

    /// @brief Report the SINR value in the RSRP and SINR trace.
    /// In OSS code, this functionality is piggy-backed onto GenerateDlCqiReport.
    /// The RSRP is unknown and reported as 0.0, like in OSS code.
    /// @param sinr the SINR
    void ReportRsrpSinrTrace(const SpectrumValue& sinr);

    /**
     * TracedCallback signature for cell RSRP and RSRQ.
     *
     * @param [in] rnti
     * @param [in] cellId
     * @param [in] rsrp
     * @param [in] rsrq
     * @param [in] isServingCell
     * @param [in] componentCarrierId
     */
    typedef void (*RsrpRsrqTracedCallback)(uint16_t rnti,
                                           uint16_t cellId,
                                           double rsrp,
                                           double rsrq,
                                           bool isServingCell,
                                           uint8_t componentCarrierId);

    /// @brief Generate DL CQI, PMI, and RI (channel quality precoding matrix and rank indicators)
    /// @param cqiMimoFeedbackSignal a vector of parameters of the received signals and interference
    /// @param pmiUpdateParams struct that defines if WB/SB PMIs need to be updated
    void GenerateDlCqiReportMimo(const NrMimoSignal& cqiMimoFeedbackSignal,
                                 NrPmSearch::PmiUpdate pmiUpdateParams);

    /**
     * @return The type of the CSI feedback
     */
    uint8_t GetCsiFeedbackType() const;
    /// @brief A callback function that is called from NrMimoChunkProcessor
    /// when CSI-RS is being received. It stores the CSI-RS signal information
    /// @param csiRsSignal the structure that represents the CSI-RS signal
    void CsiRsReceived(const std::vector<MimoSignalChunk>& csiRsSignal);
    /**
     * @brief Function that will be called in the case that CSI-RS is received, but CSI-IM is
     * disabled and there is no PDSCH in the same slot, so this function will trigger CQI feedback
     * generation based on the CSI-RS and the averaged covariance matrix if available,
     * otherwise the CQI will be based only on CSI-RS that does not include any interference
     * information.
     */
    void GenerateCsiRsCqi();
    /**
     * @brief Calculates the moving average of the interference covariance matrix.
     * @param avgIntCovMat the past average of the interference covariance matrix
     * @param newCovMat the new interference covariance matrix
     */
    void CalcAvgIntCovMat(NrCovMat* avgIntCovMat, const NrCovMat& newCovMat) const;
    /**
     * @brief Function is called when CSI-IM finishes, and this function triggers the update of the
     * interference covariance matrix by using the spectrum channel matrix information from the last
     * CSI-RS, and the interference information from this CSI-IM signal.
     * @param csiImSignalChunks Chunks of the interference signals measured during the CSI-IM period
     */
    void CsiImEnded(const std::vector<MimoSignalChunk>& csiImSignalChunks);
    /**
     * @brief Function is called when PDSCH is received by the UE. It contains
     * the channel and interference information of all the PDSCH signals of own gNB
     * that occurred during the duration of the UE's PDSCH signal.
     * @param pdschMimoChunks Chunks of the signals received by this UE from its cell, containing
     * not only its own signals, but also towards other UEs of the same cell. This function triggers
     * the generation of the CQI feedback if there was CSI-RS in the current slot, or in the case
     * that CSI-RS is disabled, so CQI feedback is only based on PDSCH.
     */
    void PdschMimoReceived(const std::vector<MimoSignalChunk>& pdschMimoChunks);
    /**
     * @brief Function is called in different possible scenarios to generate CQI information.
     * For example, this function is called upon PDSCH reception, or upon CSI-IM period. It could be
     * also triggered when CSI-RS ends, in the case that CSI-IM is disabled and PDSCH is not
     * expected in the current slot. This function triggers the generation of the CQI feedback for
     * both cases: SU-MIMO, and "SISO" (MIMO feedback is disabled, no spatial multiplexing).
     * @param csiFeedbackSignal Contains the spectrum channel matrix and the interference covariance
     * matrix that are used to generate the CQI feedback.
     * @param pmiUpdateParams struct that defines if WB/SB PMIs need to be updated
     */
    void TriggerDlCqiGeneration(const NrMimoSignal& csiFeedbackSignal,
                                NrPmSearch::PmiUpdate pmiUpdateParams);
    /// @brief Check if updates to wideband and/or subband PMI are necessary.
    /// This function is used to limit the frequency of PMI updates because computational complexity
    /// of PMI feedback can be very high, and because PMI feedback requires PUSCH/PUCCH resources.
    NrPmSearch::PmiUpdate CheckUpdatePmi();

    /// @brief Set the precoding matrix search engine
    /// @param pmSearch the PM search engine
    void SetPmSearch(Ptr<NrPmSearch> pmSearch);

    /// @brief Get the precoding matrix search engine
    Ptr<NrPmSearch> GetPmSearch() const;

    /**
     * @brief Set a "genie" callback that replaces measured neighbor RSRPs
     * with externally computed values.
     *
     * When set, the next ReportUeMeasurements() invocation drops every
     * non-serving entry from the PSS-derived measurement map and
     * repopulates the neighbors from the callback's return value (a map of
     * NR cell id to RSRP in dB, same convention as PopulateRsrps in
     * NrInitialAssociation). The serving cell entry is left untouched so
     * that A3 sees the same RSRP that the locked-beam spectrum path
     * delivers to the SINR / RLF pipeline. The genie reference scale is
     * anchored to PSS by shifting every neighbor by (PSS_serving - genie_serving),
     * preserving the genie-computed relative deltas between cells while
     * keeping the serving anchor consistent with the real signal magnitude.
     *
     * The override is skipped for the current reporting period if the
     * PSS map has no serving-cell entry or the callback returns none for
     * it (no anchor available).
     *
     * Intended as a debugging cheat to isolate the handover-decision
     * pipeline from beam-management issues (e.g. when neighbor
     * measurements arrive on a beam locked to the serving cell).
     *
     * @param cb the genie RSRP callback (returns map cellId -> RSRP dB).
     */
    void SetGenieRsrpCallback(Callback<std::map<uint16_t, double>> cb);

    /**
     * @brief Assign a fixed random variable stream number to the random variables
     * used by this model. Returns the number of streams (possibly zero) that
     * have been assigned.
     *
     * @param stream first stream index to use
     * @return the number of stream indices assigned by this model
     */
    int64_t AssignStreams(int64_t stream);

  protected:
    /**
     * @brief DoDispose method inherited from Object
     */
    void DoDispose() override;

    /**
     * Assign a fixed random variable stream number to the random variables used by this model.
     * The base implementation assigns no streams.
     *
     * Subclasses that override this method are expected to chain up to
     * their parent's implementation and then set their own streams
     *
     * @param stream first stream index to use
     * @return the number of stream indices assigned by this model
     */
    virtual int64_t DoAssignStreams(int64_t stream);
    /**
     * Returns the number of RBs per RBG
     * @return the number of RBs per RBG
     */
    uint32_t GetNumRbPerRbg() const override;

    /**
     * @brief Set current SfnSf
     * @param currentSfnSf the current SfnSf
     */
    void SetCurrentSfnSf(const SfnSf& currentSfnSf);

    /**
     * @brief Set last slot start
     * @param startTime the last slot start time
     */
    void SetLastSlotStart(Time startTime);

    /**
     * @brief Get Time of last slot start
     * @return the time of last slot start
     */
    Time GetLastSlotStart() const;

    /**
     * @brief Get pointer to PhySapUser
     * @return Pointer to PhySapUser
     */
    NrUePhySapUser* GetPhySapUser() const;

    /**
     * @brief Set the Tx power spectral density based on the RB index vector
     * @param mask vector of the index of the RB (in SpectrumValue array)
     * in which there is a transmission
     * @param numSym number of symbols of the transmission
     */
    void SetSubChannelsForTransmission(const std::vector<int>& mask, uint32_t numSym);

    /**
     * @brief Set the given Tx power spectral density and report it
     * @param txPsd the Tx power spectral density
     * @param numSym number of symbols of the transmission
     */
    void ApplyTxPowerSpectralDensity(Ptr<SpectrumValue> txPsd, uint32_t numSym);

    /**
     * @brief Finish the StartSlot processing
     *
     * Update the current slot object, insert DL/UL CTRL allocations
     * depending on the TDD pattern, and schedule the next StartVarTti
     *
     * @param s the slot number
     * @param nrAllocationExists whether an NR allocation exists for the slot
     */
    void FinishSlotProcessing(const SfnSf& s, bool nrAllocationExists);

  private:
    /**
     * @brief Layer-1 filtering of RSRP measurements and reporting to the RRC entity.
     * For the moment we don't report to RRC but the function is prepared to be
     * extended once RRC is ported.
     *
     * Initially executed at +0.200s, and then repeatedly executed with
     * periodicity as indicated by the *UeMeasFilterPeriod* attribute.
     */
    void ReportUeMeasurements();

    /**
     * @brief A function called by NrHelper to configure in NrUePhy what is the CSI feedback type.
     * @param csiFeedbackType CSI feedback type that is configured by NrHelper
     */
    void SetCsiFeedbackType(uint8_t csiFeedbackType);

    /**
     * @brief Compute the AvgSinr (copied from NrUePhy)
     * @param sinr the SINR
     * @return the average on all the RB
     */
    static double ComputeAvgSinr(const SpectrumValue& sinr);

    void StartEventLoop(uint16_t frame, uint8_t subframe, uint16_t slot);

    /**
     * @brief Channel access granted, invoked after the LBT
     *
     * @param time Time of the grant
     */
    void ChannelAccessGranted(const Time& time);

    /**
     * @brief Channel access denied
     */
    void ChannelAccessDenied();

    /**
     * @brief RequestAccess
     */
    void RequestAccess();

    /**
     * @brief Forward the received RAR to the MAC
     * @param rarMsg RAR message
     */
    void DoReceiveRar(Ptr<NrRarMessage> rarMsg);
    /**
     * @brief Create a DlCqiFeedback message
     * @param sinr the SINR value
     * @return a CTRL message with the CQI feedback
     */
    Ptr<NrDlCqiMessage> CreateDlCqiFeedbackMessage(const SpectrumValue& sinr)
        __attribute__((warn_unused_result));
    /**
     * @brief Receive DL CTRL and return the duration of the transmission
     * @param dci the current DCI
     * @return the duration of the DL CTRL interval
     */
    Time DlCtrl(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));
    /**
     * @brief Transmit UL CTRL and return the duration of the transmission
     * @param dci the current DCI
     * @return the duration of the UL CTRL interval
     */
    Time UlCtrl(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));
    /**
     * @brief Transmit UL SRS and return the duration of the transmission
     * @param dci the current DCI
     * @return the duration of the UL SRS interval
     */
    Time UlSrs(const std::shared_ptr<DciInfoElementTdma>& dci);
    /**
     * @brief Receive DL data and return the duration of the transmission
     * @param dci the current DCI
     * @return the duration of the DL data interval
     */
    Time DlData(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));

    /**
     * @brief Transmit UL data and return the duration of the transmission
     * @param dci the current DCI
     * @return the duration of the UL data interval
     */
    Time UlData(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));

    /**
     * @brief Try to perform an lbt before UL CTRL
     *
     * This function should be called after we receive the DL_DCI for the slot,
     * and then checks if we can re-use the channel through shared MCOT. Otherwise,
     * schedule an LBT before the transmission of the UL CTRL.
     */
    void TryToPerformLbt();

    /**
     * @brief Start the slot processing
     * @param s the slot number
     */
    virtual void StartSlot(const SfnSf& s);

    /**
     * @brief Start the processing of a variable TTI
     * @param dci the DCI of the variable TTI
     *
     * This time can be a DL CTRL, a DL data, a UL data, or UL CTRL, with
     * any number of symbols (limited to the number of symbols per slot).
     *
     * At the end of processing, schedule the method EndVarTtti that will finish
     * the processing of the variable tti allocation.
     *
     * @see DlCtrl
     * @see UlCtrl
     * @see DlData
     * @see UlData
     */
    void StartVarTti(const std::shared_ptr<DciInfoElementTdma>& dci);

    /**
     * @brief End the processing of a variable tti
     * @param lastDci the DCI of the variable TTI that has just passed
     *
     * The end of the variable tti indicates that the allocation has been
     * transmitted/received. Depending on the variable tti left, the method
     * will schedule another var tti (StartVarTti()) or will wait until the
     * end of the slot (EndSlot()).
     *
     * @see StartVarTti
     * @see EndSlot
     */
    void EndVarTti(const std::shared_ptr<DciInfoElementTdma>& dci);

    /**
     * @brief Send ctrl msgs considering L1L2CtrlLatency
     * @param msg The ctrl msg to be sent
     */
    void DoSendControlMessage(Ptr<NrControlMessage> msg);
    /**
     * @brief Send ctrl msgs without considering L1L2CtrlLatency
     * @param msg The ctrl msg to be sent
     */
    void DoSendControlMessageNow(Ptr<NrControlMessage> msg);

    /**
     * @brief Trace a received DL or UL DCI, and record its time if it schedules data of the UE
     * @param msg the control message with the DCI
     * @param dci the DCI
     * @return whether the DCI is for this UE: it has the RNTI of the UE, or none
     */
    bool ReceiveDci(const Ptr<NrControlMessage>& msg, const DciInfoElementTdma& dci);

    /**
     * @brief Process a received data Dci
     * @param ulSfnSf The slot to which the Dci refers to
     * @param dciInfoElem the DCI
     */
    void ProcessDataDci(const SfnSf& ulSfnSf,
                        const std::shared_ptr<DciInfoElementTdma>& dciInfoElem);

    /**
     * @brief Process a received SRS Dci
     * @param ulSfnSf The slot to which the Dci refers to
     * @param dciInfoElem the DCI
     */
    void ProcessSrsDci(const SfnSf& ulSfnSf,
                       const std::shared_ptr<DciInfoElementTdma>& dciInfoElem);

    /**
     * @brief Transmit to the spectrum phy the data stored in pb
     *
     * @param pb Data to transmit
     * @param duration period of transmission
     * @param ctrlMsg Control messages
     */
    void SendDataChannels(const Ptr<PacketBurst>& pb,
                          const std::list<Ptr<NrControlMessage>>& ctrlMsg,
                          const std::shared_ptr<DciInfoElementTdma>& dci,
                          const Time& duration);
    /**
     * @brief Transmit the control channel
     *
     * @param duration the duration of transmission
     *
     * Call the NrSpectrumPhy class, indicating the control message to transmit.
     */
    void SendCtrlChannels(Time duration);

    /**
     * @brief Discard the CSI-RS channel and the averaged interference covariance, which
     *        belong to the serving cell and bandwidth they were measured with.
     */
    void ResetCsiMeasurements();

    // SAP methods
    virtual void DoReset();
    /**
     * @brief Flush the UE PHY HARQ soft-combining buffers, decoded flags, stored NDI toggle
     *        states, K1 feedback mapping, and queued non-CTRL slot allocations for the active
     *        RNTI (3GPP TS 38.321 Sec. 5.12).
     */
    void DoResetHarq();
    void DoStartCellSearch(uint16_t arfcn);
    void DoSynchronizeWithGnb(uint16_t cellId);
    void DoSynchronizeWithGnb(uint16_t cellId, uint16_t arfcn);
    void DoSetPa(double pa);
    /**
     * @param rsrpFilterCoefficient value. Determines the strength of
     * smoothing effect induced by layer 3 filtering of RSRP
     * used for uplink power control in all attached UE.
     * If equals to 0, no layer 3 filtering is applicable.
     */
    void DoSetRsrpFilterCoefficient(uint8_t rsrpFilterCoefficient);

    /**
     * @brief It is called to set an initial bandwidth
     * that will be used until bandwidth is being configured
     */
    void DoSetInitialBandwidth();
    /**
     *
     * Get cell ID
     * @returns cell ID
     */
    uint16_t DoGetCellId() const;
    /**
     * @brief Function that is called by RRC SAP.
     * TODO This function and its name can be updated once NR RRC SAP is implemented
     */
    void DoSetDlBandwidth(uint16_t ulBandwidth);
    /**
     * @brief Function that is called by RRC SAP.
     * TODO This function and its name can be updated once NR RRC SAP is implemented
     */
    void DoConfigureUplink(uint16_t arfcn, uint8_t ulBandwidth);
    void DoConfigureReferenceSignalPower(int8_t referenceSignalPower);
    void DoSetRnti(uint16_t rnti);
    void DoSetTransmissionMode(uint8_t txMode);
    void DoSetSrsConfigurationIndex(uint16_t srcCi);
    /**
     * @brief Reset Phy after radio link failure function
     *
     * It resets the physical layer parameters of the
     * UE after RLF.
     *
     */
    void DoResetPhyAfterRlf();
    /**
     * @brief Reset radio link failure parameters
     *
     * Upon receiving N311 in Sync indications from the UE
     * PHY, the UE RRC instructs the UE PHY to reset the
     * RLF parameters so, it can start RLF detection again.
     *
     */
    void DoResetRlfParams();

    void InitializeRlfParams();

    void RlfDetection(double sinrDb);

    /**
     * @brief Start in Sync detection function
     *
     * When T310 timer is started, it indicates that physical layer
     * problems are detected at the UE and the recovery process is
     * started by checking if the radio frames are in-sync for N311
     * consecutive times.
     *
     */
    void DoStartInSyncDetection();

    /**
     * @brief Start monitoring the radio link, see
     * NrUeCphySapProvider::StartRadioLinkMonitoring()
     */
    void DoStartRadioLinkMonitoring();

    /**
     * @brief Stop monitoring the radio link, see
     * NrUeCphySapProvider::StopRadioLinkMonitoring()
     */
    void DoStopRadioLinkMonitoring();

    /**
     * @brief Get the time of the last DCI addressed to the UE, see
     * NrUeCphySapProvider::GetLastDciTime()
     * @return the time of the last DL or UL DCI with the RNTI of the UE
     */
    Time DoGetLastDciTime() const;

    /**
     * @brief Set IMSI
     *
     * @param imsi the IMSI of the UE
     */
    void DoSetImsi(uint64_t imsi);

    /**
     * @brief Push proper DL CTRL/UL CTRL symbols in the current slot allocation
     * @param currentSfnSf The current sfnSf
     *
     * The symbols are inserted based on the current TDD pattern; if no pattern
     * is known (e.g., we are in the first slot, and the SIB has not reached
     * yet the UE) it is automatically inserted a DL CTRL symbol.
     */
    void PushCtrlAllocations(const SfnSf currentSfnSf);

    /**
     * @brief Inserts the received DCI for the current slot allocation
     * @param dci The DCI description of the current slot
     */
    void InsertAllocation(const std::shared_ptr<DciInfoElementTdma>& dci);

    /**
     * @brief Inserts the received DCI for a future slot allocation
     * @param dci The DCI description of the future slot
     */
    void InsertFutureAllocation(const SfnSf& sfnSf, const std::shared_ptr<DciInfoElementTdma>& dci);

    /**
     * @brief Send the Rach Preamble
     *
     * The RACH PREAMBLE is sent ASAP, without applying any delay,
     * since it is sent in the PRACH channel
     *
     * @param PreambleId preamble ID
     * @param Rnti RNTI
     */
    void SendRachPreamble(uint32_t PreambleId, uint32_t Rnti) override;

    /**
     * @brief Clear active RACH preamble state (reset m_raPreambleId to 255) on
     *        ra-ResponseWindow expiry or MAC reset (3GPP TS 38.321 Sec. 5.1.4 / Sec. 5.12).
     */
    void ClearRachPreamble() override;

    /**
     * @brief Query whether the attached UE MAC ra-ResponseWindow is currently open
     *        (3GPP TS 38.321 Sec. 5.1.4).
     *
     * @return True if no MAC SAP user is attached or the MAC reports an active
     *         ra-ResponseWindow.
     */
    bool IsRaResponseWindowOpen() const;

    /**
     * @brief Process received RAR UL grants
     *
     * Process RAR UL grants received after sending a RACH preamble
     *
     * @param rarMsg RAR UL grant
     */
    void ProcessRar(const Ptr<NrRarMessage>& rarMsg);

    NrUePhySapUser* m_phySapUser{nullptr};             //!< SAP pointer
    NrUeCphySapProvider* m_ueCphySapProvider{nullptr}; //!< SAP pointer
    NrUeCphySapUser* m_ueCphySapUser{nullptr};         //!< SAP pointer

    bool m_enableUplinkPowerControl{
        false};                           //!< Flag that indicates whether power control is enabled
    Ptr<NrUePowerControl> m_powerControl; //!< UE power control entity

    Ptr<const NrAmc> m_amc; //!< AMC model used to compute the CQI feedback

    Ptr<NrPmSearch> m_pmSearch{nullptr}; ///< The precoding matrix search engine

    Time m_sbPmiLastUpdate{};                               ///< Time of last wideband PMI update
    Time m_wbPmiLastUpdate{};                               ///< Time of last subband PMI update
    Time m_wbPmiUpdateInterval{NR_DEFAULT_PMI_INTERVAL_WB}; ///< Interval of wideband PMI updates
    Time m_sbPmiUpdateInterval{NR_DEFAULT_PMI_INTERVAL_SB}; ///< Interval of subband PMI updates

    Time m_wbCqiLast;
    Time m_lastSlotStart; //!< Time of the last slot start

    bool m_ulConfigured{false};     //!< Flag to indicate if RRC configured the UL
    bool m_receptionEnabled{false}; //!< Flag to indicate if we are currently receiving data
    uint16_t m_rnti{0};             //!< Current RNTI of the user
    uint32_t m_currTbs{0}; //!< Current TBS of the receiving DL data (used to compute the feedback)
    uint64_t m_imsi{0};    ///< The IMSI of the UE
    std::unordered_map<uint8_t, uint32_t>
        m_harqIdToK1Map; //!< Map that holds the K1 delay for each Harq process id

    int64_t m_numRbPerRbg{
        -1}; //!< number of resource blocks within the channel bandwidth, this parameter is
             //!< configured by MAC through phy SAP provider interface

    SfnSf m_currentSlot;
    bool m_hasStartedSlot{false};    ///< True once m_currentSlot has been initialized
    bool m_eventLoopStarted{false};  ///< True once StartEventLoop() has started the slot loop
    uint64_t m_resetGeneration{0};   ///< Monotonic counter incremented on DoReset()
    EventId m_startSlotEvent;        ///< Pending StartSlot() or ScheduleNtnStartSlot() event
    EventId m_startVarTtiEvent;      ///< Pending StartVarTti() event in the current slot
    EventId m_endVarTtiEvent;        ///< Pending EndVarTti() event in the current slot
    EventId m_sendDataChannelsEvent; ///< Pending 1-ns deferred SendDataChannels() event
    Ptr<NrNtnTimingAdvance> m_ntnTa; //!< Optional 3GPP Rel-17 NTN TA/sync manager
    NrRrcSap::SystemInformationBlockType19 m_lastSib19{}; //!< Latest received SIB19
    bool m_hasSib19{false};                               //!< True after first SIB19 received
    uint32_t m_sib19RxCount{0};                           //!< Count of SIB19 receptions
    Time m_lastSib19RxTime{Time::Min()};                  ///< Wall-clock end of latest SIB19 RX
    Time m_sib19PeriodEst{Seconds(0)};                    ///< Estimated SIB19 periodicity
    Time m_ntnTaReportPeriod{MilliSeconds(100)};          ///< Periodic NTN TA report interval
    Time m_ntnTaReportThreshold{MicroSeconds(1)};         ///< TA drift trigger threshold
    Time m_lastReportedTa{Seconds(0)};                    ///< Last TA value sent in NTN_TA_REPORT
    Time m_lastTaReportTime{Time::Min()};                 ///< Last time NTN_TA_REPORT was queued
    bool m_hasReportedTa{false};                          ///< True after first NTN_TA_REPORT
    bool m_halfDuplexFdd{false};                          ///< Enable UE-side HD-FDD RF exclusion
    Time m_hdFddSwitchGuard{MicroSeconds(25)};            ///< UE HD-FDD Rx<->Tx switching guard
    std::shared_ptr<HdFddUeRfState> m_hdFddRfState;       ///< Shared RF state across UE BWPs
    bool m_hasDeferredUlCtrlMsgs{
        false}; ///< True when autonomous UL CTRL messages were deferred from a prior slot
    std::shared_ptr<DciInfoElementTdma>
        m_inFlightVarTti; ///< Popped VarTti DCI awaiting or executing StartVarTti..EndVarTti
    void ApplySib19ToAllBwps(const NrRrcSap::SystemInformationBlockType19& sib19);
    /**
     * @brief Resolve active UL BWP subcarrier spacing numerology mu_UL for TA command scaling
     *        (3GPP TS 38.213 Sec. 4.2).
     *
     * @return Active UL BWP numerology index mu_UL.
     */
    uint16_t GetActiveUlNumerology() const;
    void ApplyRarTaToAllBwps(uint16_t taCommand12Bit);
    void ApplyMacCeTaToAllBwps(uint8_t taCommand6Bit);
    /**
     * @brief Compute the 3GPP TS 38.211 Sec. 4.3.2 normal OFDM cyclic prefix duration for the
     *        active numerology.
     *
     * @return Normal cyclic prefix duration (4687.5 / 2^mu ns).
     */
    Time GetNormalCpDuration() const;
    /**
     * @brief Compute the ideal 3GPP NTN wall-clock start timestamp for @p sfn at time @p now.
     *
     * Uses T_p(now) - T_TA(now) for FDD UL-only BWPs and retarded T_p(t_tx) for DL/TDD BWPs
     * (3GPP TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2), or n * T_slot when NTN TA is disabled.
     *
     * @param sfn Target slot SfnSf.
     * @param now Evaluation simulation time.
     * @return Ideal NTN slot start timestamp.
     */
    Time GetNtnTargetSlotStart(const SfnSf& sfn, Time now) const;
    /**
     * @brief Bound a VarTti duration so it does not overrun the contracting NTN next-slot
     *        boundary (3GPP TS 38.211 Sec. 4.3.1, TS 38.213 Sec. 4.2, TS 38.133 Sec. 7.1A).
     *
     * @param nominalDuration Nominal VarTti duration (m_numSym * GetSymbolPeriod()).
     * @return Duration capped to the remaining time before the ideal next NTN slot start.
     */
    Time BoundVarTtiDurationToNtnSlot(Time nominalDuration) const;
    /**
     * @brief Compute the earliest target-timeline slot starting at or after @p now on the active
     *        NTN timeline (clamped at slot 0 when @p now precedes the timeline offset).
     *
     * @param now Evaluation simulation time.
     * @return Earliest target-timeline SfnSf starting at or after @p now.
     */
    SfnSf ComputeNextNtnSlot(Time now) const;
    /**
     * @brief Align m_currentSlot, m_lastSlotStart, m_hasStartedSlot, and m_currSlotAllocInfo
     *        to the active target-timeline slot preceding (or equal to) @p nextSlot during a
     *        multi-slot NTN resynchronization.
     *
     * @param nextSlot Next scheduled target-timeline SfnSf.
     * @param nextStart Target wall-clock start timestamp of @p nextSlot.
     * @param now Current simulation time.
     */
    void AlignActiveSlotStateToNtnTarget(const SfnSf& nextSlot, Time nextStart, Time now);
    /**
     * @brief Guarded DL HARQ feedback dispatch dropping feedback queued before a PHY reset.
     *
     * @param msg Scheduled DL HARQ feedback message.
     * @param resetGeneration Reset generation captured when feedback was queued.
     */
    void SendScheduledDlHarqFeedback(Ptr<NrDlHarqFeedbackMessage> msg, uint64_t resetGeneration);
    /**
     * @brief Schedule StartSlot() for @p targetSlot on the active NTN timeline, resynchronizing
     *        bidirectionally on multi-slot timeline jumps and refining multi-slot waits so
     *        moving-satellite delay drift stays bounded.
     *
     * @param targetSlot Target SfnSf to start.
     */
    void ScheduleNtnStartSlot(SfnSf targetSlot);
    /**
     * @brief Filter pending UL CTRL messages per 3GPP TS 38.213 Sec. 9.2.3, dropping fixed-timing
     *        UCI (such as DL_HARQ) and retaining deduplicated autonomous messages for deferral.
     *
     * @param reason Human-readable reason logged for dropped or deferred control messages.
     */
    void DeferAutonomousUlCtrlMsgs(const std::string& reason);
    /**
     * @brief Trigger automatic 3GPP Rel-17 NTN TA reporting on periodic or drift criteria.
     */
    void MaybeSendAutoNtnTaReport();
    /**
     * @brief Retrieve paired DL-only BWP PHY on the same NrUeNetDevice, if present.
     *
     * @return Paired DL NrUePhy pointer, or nullptr.
     */
    Ptr<const NrUePhy> GetPairedDlPhy() const;
    /**
     * @brief Retrieve paired UL-only BWP PHY on the same NrUeNetDevice, if present.
     *
     * @return Paired UL NrUePhy pointer, or nullptr.
     */
    Ptr<const NrUePhy> GetPairedUlPhy() const;
    /**
     * @brief Deduplicate deferred autonomous UL CTRL messages (SR, DL_CQI, NTN_TA_REPORT)
     *        while preserving all DL_HARQ and RACH_PREAMBLE messages.
     */
    void DeduplicatePendingUlCtrlMsgs();

    /**
     * @brief Status of the channel for the PHY
     */
    enum ChannelStatus
    {
        NONE,      //!< The PHY doesn't know the channel status
        REQUESTED, //!< The PHY requested channel access
        GRANTED    //!< The PHY has the channel, it can transmit
    };

    ChannelStatus m_channelStatus{NONE}; //!< The channel status
    Ptr<NrChAccessManager> m_cam;        //!< Channel Access Manager
    Time m_lbtThresholdForCtrl;          //!< Threshold for LBT before the UL CTRL
    bool m_tryToPerformLbt{false};       //!< Boolean value set in DlCtrl() method
    EventId m_lbtEvent;
    uint8_t m_dlCtrlSyms{1}; //!< Number of CTRL symbols in DL
    uint8_t m_ulCtrlSyms{1}; //!< Number of CTRL symbols in UL

    double m_rsrp{0}; //!< The latest measured RSRP value

    /// Summary results of measuring a specific cell. Used for layer-1 filtering.
    struct NR_EXPORT UeMeasurementsElement
    {
        double rsrpSum; //!< Sum of RSRP sample values in linear unit.
        // The counters must be wide enough for a full filtering period: PSS
        // arrives with every DL CTRL slot (e.g. every 0.5 ms at mu=1), i.e.
        // hundreds of samples per cell per period. A uint8_t counter wraps and
        // corrupts the average (this silently disabled handovers).
        uint32_t rsrpNum; //!< Number of RSRP samples.
        // For the moment rsrq is not supported so set to 0
        double rsrqSum;   //!< Sum of RSRQ sample values in linear unit.
        uint32_t rsrqNum; //!< Number of RSRQ samples.
    };

    /**
     * Store measurement results during the last layer-1 filtering period.
     * Indexed by the physical cell ID where the measurements come from.
     */
    std::map<uint16_t, UeMeasurementsElement> m_ueMeasurementsMap;
    /**
     * Optional genie RSRP override. When non-null, ReportUeMeasurements
     * replaces m_ueMeasurementsMap with the values returned by this
     * callback before reporting to RRC. See SetGenieRsrpCallback.
     */
    Callback<std::map<uint16_t, double>> m_genieRsrpCallback;
    /**
     * The `UeMeasurementsFilterPeriod` attribute. Time period for reporting UE
     * measurements, i.e., the length of layer-1 filtering (default 200 ms).
     */
    Time m_ueMeasurementsFilterPeriod;

    NrMimoSignal m_csiRsMimoSignal;               //!< CSI-RS signal
    Time m_lastCsiRsMimoSignalTime{Seconds(0.0)}; //!< Time when the last CSI-RS signal is received
    NrCovMat m_avgIntCovMat;                      //!< Averaged interference covariance matrix
    double m_alphaCovMat = {0.1};                 //!< Moving average alpha parameter
    uint8_t m_csiImDuration = {1}; //!< Duration of CSI-IM is enabled, see NrHelper for enabling it
    /**
     * The `DlDataSinr` trace source (DlDataSinrTracedCallback): effective DL data SINR used for
     * CQI/CSI feedback, reported as a linear ratio (not dB) averaged over the allocated RBs.
     * Exports cell ID, RNTI, SINR and BWP id.
     */
    TracedCallback<uint16_t, uint16_t, double, uint16_t> m_dlDataSinrTrace;
    /**
     * The `DlCtrlSinr` trace source (DlCtrlSinrTracedCallback). Trace information regarding
     * average SINR (see TS 36.214). Exporting cell ID, RNTI, SINR and BWP id.
     */
    TracedCallback<uint16_t, uint16_t, double, uint16_t> m_dlCtrlSinrTrace;
    TracedCallback<uint64_t, uint64_t> m_reportUlTbSize; //!< Report the UL TBS
    TracedCallback<uint64_t, uint64_t> m_reportDlTbSize; //!< Report the DL TBS
    TracedCallback<const SfnSf&,
                   Ptr<const SpectrumValue>,
                   const Time&,
                   uint16_t,
                   uint64_t,
                   uint16_t,
                   uint16_t>
        m_reportPowerSpectralDensity; //!< Report the Tx power

    /**
     * The `CqiFeedbackTrace` trace source (CqiFeedbackTracedCallback). Trace
     * information regarding the MIMO feedback, including RNTI, CQI, MCS and RI.
     */
    TracedCallback<uint16_t, uint8_t, uint8_t, uint8_t> m_cqiFeedbackTrace;

    /**
     * Trace information regarding RSRP
     * Exporting cell ID, IMSI, RNTI, RSRP and BWP id
     */
    TracedCallback<uint16_t, uint16_t, uint16_t, double, uint8_t> m_reportRsrpTrace;

    /**
     * Trace information regarding Ue PHY Received Control Messages
     * Frame number, Subframe number, slot, VarTtti, nodeId, rnti, bwpId,
     * pointer to message in order to get the msg type
     */
    TracedCallback<SfnSf, uint16_t, uint16_t, uint8_t, Ptr<const NrControlMessage>>
        m_phyRxedCtrlMsgsTrace;

    /**
     * Trace information regarding Ue PHY Transmitted Control Messages
     * Frame number, Subframe number, slot, VarTtti, nodeId, rnti, bwpId,
     * pointer to message in order to get the msg type
     */
    TracedCallback<SfnSf, uint16_t, uint16_t, uint8_t, Ptr<const NrControlMessage>>
        m_phyTxedCtrlMsgsTrace;

    /**
     * Trace information regarding Ue PHY Rxed DL DCI Messages
     * Frame number, Subframe number, slot, VarTtti, nodeId,
     * rnti, bwpId, Harq ID, K1 delay
     */
    TracedCallback<SfnSf, uint16_t, uint16_t, uint8_t, uint8_t, uint32_t> m_phyUeRxedDlDciTrace;

    /**
     * Trace information regarding Ue PHY Txed Harq Feedback
     * Frame number, Subframe number, slot, VarTtti, nodeId,
     * rnti, bwpId, Harq ID, K1 delay
     */
    TracedCallback<SfnSf, uint16_t, uint16_t, uint8_t, uint8_t, uint32_t>
        m_phyUeTxedHarqFeedbackTrace;

    /**
     * The `ReportUeMeasurements` trace source. Contains trace information
     * regarding RSRP and RSRQ measured from a specific cell (see TS 36.214).
     * Exporting RNTI, the ID of the measured cell, RSRP (in dBm), RSRQ (in dB),
     * and whether the cell is the serving cell. Moreover it report the m_componentCarrierId.
     */
    TracedCallback<uint16_t, uint16_t, double, double, bool, uint8_t> m_reportUeMeasurements;

    bool m_isConnected; //!< Flag indicating PHY is connected

    // Inherited
    void NotifyConnectionSuccessful() override;
    /**
     * The 'Qin' attribute.
     * corresponds to 2% block error rate of a hypothetical PDCCH transmission
     * taking into account the PCFICH errors.
     */
    double m_qIn;

    /**
     * The 'Qout' attribute.
     * corresponds to 2% block error rate of a hypothetical PDCCH transmission
     * taking into account the PCFICH errors.
     */
    double m_qOut;

    uint16_t m_numOfQoutEvalSf; ///< the downlink radio link quality is estimated over this period
    ///< for detecting out-of-syncs
    uint16_t m_numOfQinEvalSf; ///< the downlink radio link quality is estimated over this period
    ///< for detecting in-syncs
    bool m_downlinkInSync; ///< when set, DL SINR evaluation for out-of-sync indications is
    ///< conducted.
    uint16_t m_numOfSubframes; ///< count the number of subframes for which the downlink radio link
    ///< quality is estimated
    uint16_t m_numOfFrames; ///< count the number of frames for which the downlink radio link
    ///< quality is estimated
    double m_sinrDbFrame;            ///< the average SINR per radio frame
    SpectrumValue m_ctrlSinrForRlf;  ///< the CTRL SINR used for RLF detection
    bool m_enableRlfDetection;       ///< Flag to enable/disable RLF detection
    bool m_monitorsRadioLink{false}; ///< Whether this PHY monitors the radio link, see
                                     ///< NrUeCphySapProvider::StartRadioLinkMonitoring()
    Time m_lastDciTime;              ///< Time of the last DCI with the RNTI of the UE
    uint8_t m_csiFeedbackType;       ///< CSI feedback type configured by NrHelper
};

} // namespace ns3

#endif /* NR_UE_PHY_H */
