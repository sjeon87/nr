// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_GNB_PHY_H
#define NR_GNB_PHY_H

#include "ideal-beamforming-algorithm.h"
#include "nr-control-messages.h"
#include "nr-fh-phy-sap.h"
#include "nr-gnb-cphy-sap.h"
#include "nr-harq-phy.h"
#include "nr-mimo-chunk-processor.h"
#include "nr-phy-sap.h"
#include "nr-phy.h"

#include "ns3/nr-export.h"

#include <functional>

namespace ns3
{

class PacketBurst;
class NrNetDevice;
class NrUePhy;
class NrGnbMac;
class NrChAccessManager;
class BeamManager;
class NrFhPhySapUser;
class NrFhPhySapProvider;
class UniformRandomVariable;

/**
 * @ingroup gnb-phy
 * @brief Ensure strict weak ordering of UE devices by IMSI.
 */
struct NrUeNetDeviceByImsi
{
    /**
     * Compare two UE devices by IMSI.
     *
     * @param a First UE device.
     * @param b Second UE device.
     * @return true if the IMSI of a is lower than the IMSI of b.
     */
    bool operator()(const Ptr<NrUeNetDevice>& a, const Ptr<NrUeNetDevice>& b) const;
};

/**
 *
 * @ingroup gnb-phy
 *
 * @brief The gNb physical layer
 *
 * This class represent the gNb physical layer, and is the main class for
 * what regards the gNb. It has different features, that spans from the
 * spectrum transmission (delegated to the NrSpectrumPhy class), the
 * slot timings and settings (including numerology, pattern...), and the
 * channel access in unlicensed spectrum.
 *
 * @section gnb_phy_spectrum Spectrum transmission
 *
 * The PHY has a pointer to NrSpectrumPhy class, which is the entry point
 * in the spectrum transmission domain, and the connection point with the channel.
 * The PHY has an attribute, TxPower, that is responsible of the transmission
 * power of the node. The selection of the RB where that power is set is done
 * by the MAC during the scheduling phase, generating a DCI that will be used
 * as a reference.
 *
 * The transmission of control message is fictitious; the scheduler will reserve
 * symbols in which the transmission will be done, but the list of the messages
 * will be passed to the UE without any interference or error model applied.
 *
 * @section gnb_phy_timings Slot Timings, and event processing
 *
 * The node works as a state-machine where all the processing is done at the
 * beginning of the slot boundary. The slot duration is dictated by the
 * selected numerology and the number of symbols per slot. At the beginning
 * of the slot (StartSlot()) the PHY will check the channel status, and (if
 * applicable) will call the MAC for its processing, through the SAP interface.
 * The MAC will pass the allocations that it has generated, and the PHY will
 * transmit on the air the allocations that are planned for this slot.
 *
 * We model the processing times of the layer through a parameter called
 * L1L2CtrlLatency. This latency, set to 2, indicates that a DL allocation done by
 * MAC will require two slot before going in the air. For this reason, MAC always
 * work "in the future".
 *
 * @section gnb_phy_unlicensed Unlicensed access
 *
 * The PHY is prepared to postpone its processing if the channel access manager
 * (an interface specified in the NrChAccessManager class) indicates that
 * the channel is busy, hence not available for the transmission.
 *
 * @section gnb_phy_conf Configuration
 *
 * The initialization of the class in done through NrHelper; the user
 * can interact with it through the various attribute that are present, trying
 * to avoid using direct function calls. The attributes can be changed by
 * a direct call to `SetAttribute` on the pointer of the PHY, or (before the PHY
 * creation) through the helper method NrHelper::SetGnbPhyAttribute().
 *
 *
 * @see NrPhy::SetSpectrumPhy
 * @see NrPhy::StartEventLoop
 * @see NrPhy::StartSlot
 */
class NR_EXPORT NrGnbPhy : public NrPhy
{
    friend class MemberNrGnbCphySapProvider<NrGnbPhy>;
    friend class NrMemberPhySapProvider;
    friend class NrHelper;

  public:
    /**
     * @brief CSI-RS model to be used
     */
    enum CsiRsModel
    {
        CSI_RS_PER_UE,  //!< CSI-RS per UE periodically
        CSI_RS_PER_BEAM //!< CSI-RS per beam periodically
    };

    /**
     * @brief Get Type id
     * @return the type id of the NrGnbPhy
     */
    static TypeId GetTypeId();

    /**
     * @brief NrGnbPhy constructor. Please use the other one.
     */
    NrGnbPhy();

    /**
     * @brief ~NrGnbPhy
     */
    ~NrGnbPhy() override;

    /**
     * @brief Set the C PHY SAP user
     * @param s the C PHY SAP user
     */
    void SetGnbCphySapUser(NrGnbCphySapUser* s);
    /**
     * @brief Get the C PHY SAP provider
     * @return the C PHY SAP provider pointer
     */
    NrGnbCphySapProvider* GetGnbCphySapProvider();

    // FH Control SAPs
    void SetNrFhPhySapProvider(NrFhPhySapProvider* s);
    NrFhPhySapUser* GetNrFhPhySapUser();

    /**
     * \brief: Set the minimum processing delay (in slots)
     * to decode DL DCI and decode DL data. It is not defined in NR specs.
     * It defaults to 0 slots.
     */
    void SetN0Delay(uint32_t delay);

    /**
     * \brief: Set the minimum processing delay (in slots)
     * to decode DL Data and send Harq feedback.
     *
     * It is defined in TS 38.214 Table 5.3-1 and Table 5.3-2 for UE
     * capabilities 1 and UE capability 2, respectively, and depends on the
     * numerology. In the specs it is defined in multiples of OFDM symbols, but
     * we define it in multiples of slots, since then it is used to compute
     * flexible K1 timing that is measured in slots. For UE Capability 1,
     * it can take 1 or 2 slots. For UE Capability 2, it is not
     * larger than 1 slot.
     * @param delay the N1 delay
     */
    void SetN1Delay(uint32_t delay);

    /**
     * \brief: Set the minimum processing delay (in slots)
     * to decode UL DCI and prepare UL data.
     *
     * It is defined in TS 38.214 Table 6.4-1 and Table 6.4-2 for UE
     * capabilities 1 and UE capability 2, respectively, and depends on the
     * numerology. In the specs it is defined in multiples of OFDM symbols, but
     * we define it in multiples of slots, since then it is used to compute
     * flexible K2 timing that is measured in slots. For UE Capability 1,
     * it can take 1, 2 or 3 slots. For UE Capability 2, it is not
     * larger than 1 slot.
     * @param delay the N2 delay
     */
    void SetN2Delay(uint32_t delay);

    /**
     * \brief: Get the minimum processing delay (in slots)
     * to decode DL DCI and decode DL Data
     */
    uint32_t GetN0Delay() const;

    /**
     * \brief: Get the minimum processing delay (in slots)
     * to decode DL Data and send Harq feedback
     */
    uint32_t GetN1Delay() const;

    /**
     * \brief: Get the minimum processing delay (in slots)
     * to decode UL DCI and prepare UL data
     */
    uint32_t GetN2Delay() const;

    /**
     * @brief Set 3GPP Rel-17 NTN cell-specific K_offset (in slots at current numerology).
     */
    void SetCellSpecificKoffset(uint32_t kOffsetSlots);
    uint32_t GetCellSpecificKoffset() const;

    /**
     * @brief Set 3GPP Rel-17 NTN K_mac (in slots at current numerology).
     */
    void SetKmac(uint32_t kMacSlots);
    uint32_t GetKmac() const;

    /**
     * @brief Configure cell-wide fixed timing advance offset N_TA_offset in Tc units
     *        (3GPP TS 38.213 Sec. 4.2, TS 38.133 Table 7.1.2-2, TS 38.331 n-TimingAdvanceOffset).
     *
     * @param nTaOffsetTc Fixed timing advance offset in Tc units (e.g., 0, 13792, 25600, 39936).
     */
    void SetNTaOffsetTc(uint32_t nTaOffsetTc);

    /**
     * @brief Get configured cell-wide fixed timing advance offset N_TA_offset in Tc units.
     *
     * @return Configured N_TA_offset in Tc units.
     */
    uint32_t GetNTaOffsetTc() const;

    /**
     * @brief Get effective cell-wide UL timing advance offset N_TA_offset * Tc.
     *
     * Returns the explicitly configured cell offset (including explicit 0 / n0 per TS 38.331)
     * when configured on this PHY or inherited from the primary gNB PHY, or infers a single
     * cell-wide offset from registered NTN UEs carrying NrNtnTimingAdvance when left in
     * auto-infer mode.
     *
     * @return Cell-wide N_TA_offset * Tc duration.
     */
    Time GetCellUlTaOffset() const;

    /**
     * @brief Check whether NTaOffsetTc was explicitly configured on this gNB PHY.
     *
     * @return True if SetNTaOffsetTc() or NTaOffsetTc attribute was explicitly set, false if in
     *         auto-infer mode.
     */
    bool HasExplicitNTaOffset() const;

    Time GetUeTimingAdvance(uint16_t rnti) const override;
    Time GetCellCommonTa() const override;
    uint16_t GetUlNumerology() const override;
    Time GetNextCtrlMsgTxTime() const override;
    Time GetDlCtrlDuration() const override;
    void EnqueueCtrlMessageForSlot(const Ptr<NrControlMessage>& m, const SfnSf& txSfn) override;
    bool IsBroadcastDlCtrlSlot(const SfnSf& dlSfn) const override;
    uint32_t GetDlCqiCtrlLatency() const override;
    uint32_t GetDlK0Delay(const SfnSf& dlSfn) const override;
    uint32_t GetDlK1Delay(const SfnSf& dlSfn) const override;
    uint32_t GetUlK2Delay(const SfnSf& ulSfn) const override;

    /**
     * @brief Get the BeamId for the selected user
     * @param rnti the selected UE
     * @return the beam id of the UE
     */
    BeamId GetBeamId(uint16_t rnti) const override;

    /**
     * @brief Get the PHY of a UE on the carrier of this PHY
     *
     * The bandwidth part indices of the gNB and of the UE are independent: a UE with
     * bandwidth parts on several carriers, as for an inter-frequency handover, can have
     * this carrier at another index. The UE PHY is the one whose bandwidth part has the
     * ARFCN of this PHY's bandwidth part.
     *
     * @param ueDev the UE
     * @return the UE PHY on the carrier of this PHY
     */
    Ptr<NrUePhy> GetUePhy(const Ptr<const NrUeNetDevice>& ueDev) const;

    /**
     * @brief Set the channel access manager interface for this instance of the PHY
     * @param s the pointer to the interface
     */
    void SetCam(const Ptr<NrChAccessManager>& s);

    /**
     * @brief Get the channel access manager for the PHY
     * @return the CAM of the PHY
     */
    Ptr<NrChAccessManager> GetCam() const;

    /**
     * @brief Set the transmission power for the UE
     *
     * Please note that there is also an attribute ("NrUePhy::TxPower")
     * @param pow power
     */
    void SetTxPower(double pow);

    /**
     * @brief Retrieve the TX power of the gNB
     *
     * Please note that there is also an attribute ("NrUePhy::TxPower")
     * @return the TX power of the gNB
     */
    double GetTxPower() const override;

    /**
     * @brief Set the Tx power spectral density based on the RB index vector
     * @param rbIndexVector vector of the index of the RB (in SpectrumValue array)
     * in which there is a transmission for the current allocation (towards a specific UE)
     * @param nTotalAllocRbs total number of RBs which are occupied for any transmission/allocation
     * (includes allocations towards other UEs in OFDMA DL)
     */
    void SetSubChannels(const std::vector<int>& rbIndexVector, size_t nTotalAllocRbs);

    /**
     * @brief Add the UE to the list of this gnb UEs.
     *
     * Usually called by the helper when a UE register to this gnb.
     * @param imsi IMSI of the device
     * @param ueDevice Device
     * @return
     */
    bool RegisterUe(uint64_t imsi, const Ptr<NrUeNetDevice>& ueDevice);

    /**
     * @brief Remove the UE from the list of this gnb UEs, and stop its CSI-RS.
     *
     * Usually called by the helper when a UE connects to another gnb.
     * Unknown IMSIs are ignored.
     * @param imsi IMSI of the device
     */
    void DeregisterUe(uint64_t imsi);

    /**
     * @brief Get the UE net devices currently registered with this gNB PHY.
     *
     * @return Const reference to the registered UE net device list.
     */
    const std::vector<Ptr<NrUeNetDevice>>& GetRegisteredUeDevices() const;

    /**
     * Assign CSI-RS offset of a user
     * @param ueDevice the user device for which will be assign an offset value
     */
    void AssignCsiRsOffset(const Ptr<NrUeNetDevice>& ueDevice);

    /**
     * @brief Receive a PHY data packet
     *
     * Connected by the helper to a callback of the spectrum.
     *
     * @param p Received packet
     */
    void PhyDataPacketReceived(const Ptr<Packet>& p);

    /**
     * @brief Generate a PUSCH CQI report
     *
     * Connected by the helper to a callback in the SISO data chunk processor
     * when the channel does not support MIMO
     *
     * @param sinr the SINR
     */
    void GenerateDataCqiReport(const SpectrumValue& sinr);

    /**
     * @brief Generate a PUSCH CQI report from the post-MMSE MIMO SINR
     *
     * Connected by the helper to a callback in the MIMO data chunk processor, so
     * that UL link adaptation sees the SINR used to decode the transport blocks,
     * including the receive combining gain of multi-port gNBs. For each UE received
     * in this cell, the SINR is averaged over the duration of the reception and, if
     * more than one layer was received, over the layers in dB.
     *
     * @param mimoChunks the MIMO SINR chunks of the reception
     */
    void GenerateMimoDataCqiReport(const std::vector<MimoSinrChunk>& mimoChunks);

    /**
     * @brief Receive a list of CTRL messages
     *
     * Connected by the helper to a callback of the spectrum.
     *
     * @param msg the message
     */
    void PhyCtrlMessagesReceived(const Ptr<NrControlMessage>& msg);

    /**
     * @brief Get the power of the gnb
     * @return the power
     */
    int8_t DoGetReferenceSignalPower() const;

    /**
     * @brief Install the PHY SAP user (which is in this case the MAC)
     *
     * @param ptr the PHY SAP user pointer to install
     */
    void SetPhySapUser(NrGnbPhySapUser* ptr);

    /**
     * @brief Get the HARQ feedback from NrSpectrumPhy
     * and forward it to the scheduler
     *
     * Connected by the helper to a spectrum phy callback
     *
     * @param mes the HARQ feedback
     */
    void ReportUlHarqFeedback(const UlHarqInfo& mes);

    /**
     * @brief Set the pattern that the gnb will utilize.
     *
     * @param pattern A string containing slot types separated by the character '|'.
     *
     * For example, a valid pattern would be "DL|DL|UL|UL|DL|DL|UL|UL|". The slot
     * types allowed are:
     *
     * - "DL" for downlink only
     * - "UL" for uplink only
     * - "F" for flexible (dl and ul)
     * - "S" for special slot (LTE-compatibility)
     */
    void SetPattern(const std::string& pattern);

    /**
     * @brief Retrieve the currently installed pattern
     * @return the installed pattern
     */
    std::string GetPattern() const;

    /**
     * @brief Set the CSI-RS model
     * @param csiRsModel to be used
     */
    void SetCsiRsModel(enum CsiRsModel csiRsModel);

    /**
     * @brief Gets the CSI-RS model in use
     */
    enum CsiRsModel GetCsiRsModel() const;

    /**
     * Set CSI-RS periodicity
     * @param csiRsPeriodicity the periodicity to be set for CSI-RS
     */
    void SetCsiRsPeriodicity(uint16_t csiRsPeriodicity);

    /**
     * @brief Retrieve CSI-RS periodicity
     * @return the configured CSI-RS periodicity
     */
    uint16_t GetCsiRsPeriodicity() const;

    /**
     * @brief Set this PHY as primary
     *
     * A primary PHY will send MIB and SIB1. By default, a PHY is "non-primary".
     */
    void SetPrimary();

    /**
     * @brief Check whether this PHY is marked as the primary PHY of the gNB.
     *
     * @return True if this PHY is primary, false otherwise.
     */
    bool IsPrimary() const;

    /**
     * @brief Start the ue Event Loop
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
     *  TracedCallback signature for Received Control Messages.
     *
     * @param [in] frame Frame number.
     * @param [in] subframe Subframe number.
     * @param [in] slot number.
     * @param [in] VarTti
     * @param [in] nodeId
     * @param [in] rnti
     * @param [in] bwpId
     * @param [in] pointer to msg to get the msg type
     */
    typedef void (*RxedGnbPhyCtrlMsgsTracedCallback)(const SfnSf sfn,
                                                     const uint16_t nodeId,
                                                     const uint16_t rnti,
                                                     const uint8_t bwpId,
                                                     Ptr<NrControlMessage>);

    /**
     *  TracedCallback signature for Transmitted Control Messages.
     *
     * @param [in] frame Frame number.
     * @param [in] subframe Subframe number.
     * @param [in] slot number.
     * @param [in] VarTti
     * @param [in] nodeId
     * @param [in] rnti
     * @param [in] bwpId
     * @param [in] pointer to msg to get the msg type
     */
    typedef void (*TxedGnbPhyCtrlMsgsTracedCallback)(const SfnSf sfn,
                                                     const uint16_t nodeId,
                                                     const uint16_t rnti,
                                                     const uint8_t bwpId,
                                                     Ptr<NrControlMessage>);

    /**
     * @brief TracedCallback signature for slot statistics
     *
     * @param [in] sfnSf Slot number
     * @param [in] scheduledUe The number of scheduled UE in the slot
     * @param [in] usedReg Used Resource Element Group (1 sym x 1 RB)
     * @param [in] usedSym Used symbols
     * @param [in] availableRb Available RBs
     * @param [in] availableSym Available symbols
     * @param [in] bwpId BWP ID
     * @param [in] cellId Cell ID
     */
    typedef void (*SlotStatsTracedCallback)(const SfnSf& sfnSf,
                                            uint32_t scheduledUe,
                                            uint32_t usedReg,
                                            uint32_t usedSym,
                                            uint32_t availableRb,
                                            uint32_t availableSym,
                                            uint16_t bwpId,
                                            uint16_t cellId);

    /**
     * @brief TracedCallback signature for RB statistics
     *
     * @param [in] sfnSf Slot number
     * @param [in] sym Symbol
     * @param [in] rbMap RB Map, in the spectrum format (vector of indexes of the active RB)
     * @param [in] bwpId BWP ID
     * @param [in] cellId Cell ID
     */
    typedef void (*RBStatsTracedCallback)(const SfnSf& sfnSf,
                                          uint8_t sym,
                                          const std::vector<int>& rbMap,
                                          uint16_t bwpId,
                                          uint16_t cellId);

    /**
     * @brief Retrieve the number of RB per RBG
     * @return the number of RB per RBG
     *
     * The method will ask the MAC for the value. Don't store it as it may change.
     */
    uint32_t GetNumRbPerRbg() const override;

    const SfnSf& GetCurrentSfnSf() const override;

    /**
     * @brief Enqueue an outgoing DL control message for transmission.
     *
     * If a message is routed to this DL-capable PHY at its current slot
     * boundary after StartSlot() has already finished without scheduling a
     * DL CTRL VarTTI, acquire channel access if needed and schedule DL CTRL
     * in the current slot so the message is not delayed to the next slot.
     *
     * @param msg Control message to encode and transmit.
     */
    void EncodeCtrlMsg(const Ptr<NrControlMessage>& msg) override;

    /**
     * TODO change to private and add documentation
     */
    void ChangeBeamformingVector(Ptr<NrNetDevice> dev);
    /**
     * TODO change to private and add documentation
     */
    void ChangeToQuasiOmniBeamformingVector();

    /**
     * @brief Get the number of antenna ports configured in the PHY.
     * @return the number of antenna ports
     */
    uint16_t GetNumAntennaPorts() const;

    /**
     * @brief Configure 3GPP Rel-17 NTN SIB19 broadcast parameters on this cell.
     */
    void SetSib19(const NrRrcSap::SystemInformationBlockType19& sib19);
    NrRrcSap::SystemInformationBlockType19 GetSib19() const;

    /**
     * @brief Build a fresh non-mutating snapshot of this cell's current SIB19 parameters
     *        at Simulator::Now() (invoking any configured ephemeris provider callback or
     *        auto-updating ephemeris and re-centering the quadratic common-TA polynomial
     *        when auto-update is enabled).
     *
     * @return Current SIB19 snapshot without mutating cached m_sib19 or broadcast timing.
     */
    NrRrcSap::SystemInformationBlockType19 GetCurrentSib19() const;

    bool HasSib19() const;
    void SetSib19Periodicity(Time periodicity);
    /**
     * @brief Request an immediate SIB19 broadcast on the next DL-capable subframe boundary.
     *
     * Forces QueueSib19() on the next eligible StartSlot() without waiting for
     * m_sib19Periodicity to elapse (e.g., on transparent feeder-link gateway switchover per
     * 3GPP TR 38.821 Sec. 5.1 and Sec. 6.2.1). The pending flag resets automatically once
     * QueueSib19() transmits so subsequent broadcasts resume at m_sib19Periodicity.
     */
    void RequestImmediateSib19Broadcast();
    void SetAutoUpdateSib19Ephemeris(bool enable);
    typedef Callback<void, NrRrcSap::SystemInformationBlockType19&> Sib19ProviderCallback;
    void SetSib19EphemerisProvider(Sib19ProviderCallback cb);

  protected:
    /**
     * @brief DoDispose method inherited from Object
     */
    void DoDispose() override;

    /**
     * @brief Mark attribute construction complete so subsequent SetNTaOffsetTc(0) calls
     *        distinguish explicit n0 configuration from default construction.
     */
    void NotifyConstructionCompleted() override;

    /**
     * @brief Returns a boolean indicating whether the current allocation can
     *        fit in the available FH bandwidth.
     *
     * @param bwpId the BWP ID
     * @param mcs the allocated MCS
     * @param nRegs the number of allocated REGs (1 REG = 1 RB (12 subcarriers) x 1 symbol)
     * @param dlRank the DL rank (number of MIMO layers)
     * @param numSym number of allocated symbols
     *
     * @return true if the current allocation can fit, false if not
     */
    bool DoesFhAllocationFit(uint16_t bwpId,
                             uint32_t mcs,
                             uint32_t nRegs,
                             uint8_t dlRank,
                             uint8_t numSym) const;

    // FFR SAPs
    NrFhPhySapUser* m_nrFhPhySapUser{nullptr};         //!< FH Control SAP user
    NrFhPhySapProvider* m_nrFhPhySapProvider{nullptr}; //!< FH Control SAP provider

  private:
    /**
     * @brief Whether to enable CSI-RS, called from the NrHelper during the creation of the gNB,
     * in function CreateGnbPhy if CSI-RS flag is being set in the NrHelper configuration
     */
    void EnableCsiRs();
    /**
     * @brief Set the current slot pattern (better to call it only once..)
     * @param pattern the pattern
     *
     * It does not support dynamic change of pattern during the simulation
     */
    void SetTddPattern(const std::vector<LteNrTddSlotType>& pattern);

    /**
     * @brief Start the slot processing.
     * @param startSlot slot number
     *
     * The method will look at the channel status, and if applicable, will start
     * the MAC processing. If the channel is available, it will start the real
     * slot processing in the method DoStartSlot().
     *
     * @see DoStartSlot
     */
    void StartSlot(const SfnSf& startSlot);

    /**
     * @brief End the slot processing
     *
     * It will close the slot processing, calling then StartSlot for the next
     * slot that is coming.
     *
     * @see StartSlot
     */
    void EndSlot();

    /**
     * @brief Hook invoked after PushBackSlotAllocInfo() inserts or merges an allocation.
     *
     * @param sfn Slot index of the inserted or merged SlotAllocInfo.
     */
    void OnSlotAllocInfoPushed(const SfnSf& sfn) override;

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
    void EndVarTti(const std::shared_ptr<DciInfoElementTdma>& lastDci);

    /**
     * @brief Transmit to the spectrum phy the data stored in pb
     *
     * @param pb Data to transmit
     * @param varTtiPeriod period of transmission
     * @param dci DCI of the transmission
     */
    void SendDataChannels(const Ptr<PacketBurst>& pb,
                          const Time& varTtiPeriod,
                          const std::shared_ptr<DciInfoElementTdma>& dci);

    /**
     * @brief Transmit the control channel
     *
     * @param varTtiPeriod the period of transmission
     *
     * Call the NrSpectrumPhy class, indicating the control message to transmit.
     */
    void SendCtrlChannels(const Time& varTtiPeriod);

    /**
     * @brief Create a list of messages that contains the DCI to send in the slot specified
     * @param sfn Slot from which take all the DCI
     * @return a list of DCI
     */
    std::list<Ptr<NrControlMessage>> RetrieveMsgsFromDCIs(const SfnSf& sfn)
        __attribute__((warn_unused_result));

    /**
     * @brief Channel access granted, invoked after the LBT
     *
     * @param time Time of the grant
     */
    void ChannelAccessGranted(const Time& time);

    /**
     * @brief Channel access lost, the grant has expired or the LBT denied the access
     */
    void ChannelAccessLost();

    /**
     * @brief Function that checks whether it is time to transmit CSI-RS
     * according to the configured model and configured periodicity
     *@param currentOffset current CSI-RS offset
     * @return a boolean indicator that tells whether it is time to transmit the CSI-RS
     */
    bool TimeToTransmitCsiRs(uint16_t currentOffset) const;

    /**
     * @brief Transmit CSI-RS towards a specific UE
     * @param ueDev the UE towards which CSI-RS is being transmitted
     */
    void TransmitCsiRsPerUe(Ptr<NrUeNetDevice> ueDev);

    /**
     * Schedules CSI-RS transmission events
     * @param varTtti the duration of CTRL varTti that will be used for transmitting
     * the CSI-RS signals
     * @param currentOffset current CSI-RS offset
     * @return the duration of the CTRL varTti that is left after transmitting all CSI-RS signals
     */
    Time ScheduleCsiRs(Time varTti, uint16_t currentOffset);

    /**
     * @brief Transmit DL CTRL and return the time at which the transmission will end
     * @param dci the current DCI
     * @return the time at which the transmission of DL CTRL will end
     *
     * The method will get the messages to transmit, and call SendCtrlChannels.
     *
     * @see SendCtrlChannels
     */
    Time DlCtrl(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));
    /**
     * @brief Receive UL CTRL and return the time at which the transmission will end
     * @param dci the current DCI
     * @return the time at which the reception of UL CTRL will end
     *
     * The method will put the PHY in the listening mode, to get any control message
     * sent by the UEs.
     */
    Time UlCtrl(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));

    /**
     * @brief Transmit DL data and return the time at which the transmission will end
     * @param varTtiInfo the current varTti
     * @return the time at which the transmission of DL data will end
     *
     * The method will get the data to transmit, and call SendDataChannels.
     *
     * @see SendDataChannels
     */
    Time DlData(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));

    /**
     * @brief Receive UL data and return the time at which the transmission will end
     * @param dci the current DCI
     * @return the time at which the reception of UL data will end
     *
     * The method will put the PHY in listening mode, to get any data sent by
     * the UEs.
     */
    Time UlData(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));

    /**
     * @brief Start the processing of an uplink variable TTI shifted earlier by cell-wide
     *        N_TA_offset * Tc (3GPP TS 38.213 Sec. 4.2, TS 38.133 Table 7.1.2-2).
     *
     * @param dci Uplink DCI of the variable TTI.
     * @param targetSfn Target UL slot index to stamp on ExpectedTb and UL CQI.
     * @param dlRefTime Unshifted DL slot/symbol reference timestamp.
     * @param appliedTaOffset Cell-wide N_TA_offset * Tc applied when scheduling this VarTTI.
     */
    void StartUlVarTti(const std::shared_ptr<DciInfoElementTdma>& dci,
                       const SfnSf& targetSfn,
                       Time dlRefTime,
                       Time appliedTaOffset);

    /**
     * @brief Receive UL data for explicit @p targetSfn and timing reference.
     *
     * @param dci Uplink DATA or MSG3 DCI.
     * @param targetSfn Target UL slot index to stamp on ExpectedTb.
     * @param dlRefTime Unshifted DL slot/symbol reference timestamp.
     * @param appliedTaOffset Cell-wide N_TA_offset * Tc applied when arming ExpectedTb.
     * @return Duration of the UL data VarTTI.
     */
    Time UlDataWithTiming(const std::shared_ptr<DciInfoElementTdma>& dci,
                          const SfnSf& targetSfn,
                          Time dlRefTime,
                          Time appliedTaOffset) __attribute__((warn_unused_result));

    /**
     * @brief Safely resolve the UE PHY operating on this gNB PHY's ARFCN, or nullptr if absent.
     *
     * @param ueDev Registered UE net device.
     * @return Matching NrUePhy pointer, or nullptr.
     */
    Ptr<NrUePhy> TryGetUePhyForCarrier(const Ptr<const NrUeNetDevice>& ueDev) const;

    /**
     * @brief Schedule pre-slot UL VarTTIs for upcoming future slots whose N_TA_offset-shifted
     *        reception start falls before their unshifted DL slot boundary and within the current
     *        slot window.
     */
    void SchedulePreSlotUlAllocations();

    /**
     * @brief Cancel still-pending pre-slot UL VarTTIs and reschedule them under the current
     *        cell-wide N_TA_offset when this PHY's slot loop is active.
     */
    void RefreshPreSlotUlAllocations();

    /**
     * @brief Check whether @p dci for @p targetSfn was already pre-scheduled before StartSlot.
     *
     * @param targetSfn Target UL slot index.
     * @param dci Uplink DCI pointer.
     * @return True if already tracked in m_preScheduledUlVarTtis.
     */
    bool IsPreScheduledUlVarTti(const SfnSf& targetSfn,
                                const std::shared_ptr<DciInfoElementTdma>& dci) const;

    /**
     * @brief Prune consumed pre-scheduled UL tracking entries for slots <= m_currentSlot without
     *        cancelling already-scheduled events.
     */
    void PrunePreScheduledUlVarTtis();

    /**
     * @brief Cancel all pending pre-scheduled UL VarTTI events and clear tracking state.
     */
    void CancelPreScheduledUlVarTtis();

    /**
     * @brief Cancel pending (not yet executed) pre-scheduled UL VarTTI events and erase them while
     *        retaining already-executed entries until StartSlot consumes them.
     */
    void CancelPendingPreScheduledUlVarTtis();

    /**
     * @brief Cancel and remove pre-scheduled UL VarTTI events targeting @p rnti.
     *
     * @param rnti Removed UE RNTI.
     */
    void CancelPreScheduledUlVarTtisForRnti(uint16_t rnti);

    /**
     * @brief Cancel and remove pending pre-scheduled UL VarTTI events targeting @p targetSfn.
     *
     * @param targetSfn Migrated UL slot index.
     */
    void CancelPreScheduledUlVarTtisForSlot(const SfnSf& targetSfn);

    /**
     * @brief Receive UL SRS and return the time at which the transmission will end
     * @param dci the current DCI
     * @return the time at which the reception of UL data will end
     *
     * The method will put the PHY in listening mode, to get any data sent by
     * the UEs. This data would be a CTRL message (e.g., a SRS)
     */
    Time UlSrs(const std::shared_ptr<DciInfoElementTdma>& dci) __attribute__((warn_unused_result));

    /**
     * @brief Queue a MIB message, to be sent (hopefully) in this slot
     *
     * Only "primary" PHY will send the message.
     */
    void QueueMib();
    /**
     * @brief Queue a SIB message, to be sent (hopefully) in this slot
     *
     * Only "primary" PHY will send the message.
     */
    void QueueSib();

    /**
     * @brief Check whether a slot type can carry DL control transmission.
     * @param slotType slot type from the TDD pattern
     * @return true for DL/S/F, false for UL
     */
    bool IsDlCapableSlot(LteNrTddSlotType slotType) const;

    /**
     * @brief Emit a PUSCH UL CQI report stamped with the given slot and starting symbol.
     *
     * @param sinr Per-RB SINR values to report.
     * @param sfn Slot index of the PUSCH allocation.
     * @param symStart Starting OFDM symbol index of the PUSCH allocation.
     */
    void EmitDataCqiReport(const SpectrumValue& sinr, const SfnSf& sfn, uint8_t symStart);

    /**
     * @brief Check whether any slot-pinned control messages are queued for @p sfn.
     *
     * @param sfn Candidate on-air slot SfnSf.
     * @return True if at least one control message is scheduled for @p sfn.
     */
    bool HasScheduledCtrlMsgs(const SfnSf& sfn) const;

    /**
     * @brief Return the UL K2 delay list to dispatch in @p slot.
     *
     * Prefers the exact per-slot K2 list recorded when CallMacForSlotIndication() generated
     * allocations for @p slot so mid-simulation CellSpecificKoffset or N2Delay updates drain
     * already-generated UL allocations without shifting them out of sync with the scheduler.
     * Falls back to m_toSendUl for startup slots preceding the first MAC indication.
     *
     * @param slot On-air DCI slot SfnSf.
     * @return Copy of the K2 delay list for @p slot.
     */
    std::vector<uint32_t> GetToSendUlForSlot(const SfnSf& slot) const;

    /**
     * @brief Return the primary DL PHY belonging to this gNB device (or this PHY if standalone).
     *
     * @return Primary gNB PHY pointer.
     */
    Ptr<const NrGnbPhy> GetPrimaryGnbPhy() const;

    /**
     * @brief Return the DL-capable PHY that transmits outgoing control messages for this BWP.
     *
     * Returns this PHY when it has DL slots; otherwise resolves the output-linked DL PHY from
     * BwpManagerGnb (falling back to the primary or first DL-capable PHY).
     *
     * @return Paired DL-capable gNB PHY pointer.
     */
    Ptr<const NrGnbPhy> GetPairedDlGnbPhy() const;

    /**
     * @brief Effectively start the slot, as we have the channel.
     *
     * For each variable TTI, schedule a call to StartVarTti.
     *
     * @see StartVarTti.
     */
    void DoStartSlot();

    void GenerateAllocationStatistics(const SlotAllocInfo& allocInfo) const;

    // NrGnbCphySapProvider forwarded methods
    void DoSetBandwidth(uint16_t ulBandwidth, uint16_t dlBandwidth);
    void DoAddUe(uint16_t rnti);
    void DoRemoveUe(uint16_t rnti);
    void DoSetPa(uint16_t rnti, double pa);
    void DoSetTransmissionMode(uint16_t rnti, uint8_t txMode);
    void DoSetSrsConfigurationIndex(uint16_t rnti, uint16_t srcCi);
    void DoSetMasterInformationBlock(NrRrcSap::MasterInformationBlock mib);
    void DoSetSystemInformationBlockType1(NrRrcSap::SystemInformationBlockType1 sib1);

    /**
     * @brief Store the RBG allocation in the symStart, rbg map.
     * @param map the MAP
     * @param dci DCI
     *
     */
    void StoreRBGAllocation(std::unordered_map<uint8_t, std::vector<bool>>* map,
                            const std::shared_ptr<DciInfoElementTdma>& dci) const;

    /**
     * @brief Generate the generate/send DCI structures from a pattern
     * @param pattern The pattern to analyze
     * @param toSendDl The structure toSendDl to fill
     * @param toSendUl The structure toSendUl to fill
     * @param generateDl The structure generateDl to fill
     * @param generateUl The structure generateUl to fill
     * @param dlHarqfbPosition The structure dlHarqfbPosition to fill
     * @param n0 N0 parameter
     * @param n2 N2 parameter
     * @param n1 N1 parameter
     * @param l1l2CtrlLatency L1L2CtrlLatency of the system
     */
    static void GenerateStructuresFromPattern(const std::vector<LteNrTddSlotType>& pattern,
                                              std::map<uint32_t, std::vector<uint32_t>>* toSendDl,
                                              std::map<uint32_t, std::vector<uint32_t>>* toSendUl,
                                              std::map<uint32_t, std::vector<uint32_t>>* generateDl,
                                              std::map<uint32_t, std::vector<uint32_t>>* generateUl,
                                              std::map<uint32_t, uint32_t>* dlHarqfbPosition,
                                              uint32_t n0,
                                              uint32_t n2,
                                              uint32_t n1,
                                              uint32_t l1l2CtrlLatency);

    /**
     * @brief Call MAC for retrieve the slot indication. Currently calls UL and DL.
     * @param currentSlot Current slot
     */
    void CallMacForSlotIndication(const SfnSf& currentSlot);

    /**
     * @brief Retrieve a DCI list for the allocation passed as parameter
     * @param alloc The allocation we are searching in
     * @param format The format of the DCI (UL or DL)
     * @param kDelay The K0 or K2 delay
     * @return A list of control messages that can be sent
     *
     * PS: This function ignores CTRL allocations.
     */
    std::list<Ptr<NrControlMessage>> RetrieveDciFromAllocation(
        const SlotAllocInfo& alloc,
        const DciInfoElementTdma::DciFormat& format,
        uint32_t kDelay,
        uint32_t k1Delay);

    /**
     * @brief Insert a fake DL allocation in the allocation list
     * @param sfnSf The sfnSf to which we need a fake allocation
     *
     * Usually called at the beginning of the simulation to fill
     * the slot allocation queue until the generation take place
     */
    void PushDlAllocation(const SfnSf& sfnSf) const;

    /**
     * @brief Insert a fake UL allocation in the allocation list
     * @param sfnSf The sfnSf to which we need a fake allocation
     *
     * Usually called at the beginning of the simulation to fill
     * the slot allocation queue until the generation take place
     */
    void PushUlAllocation(const SfnSf& sfnSf) const;

    /**
     * @brief Start the processing event loop
     * @param frame Frame number
     * @param subframe Subframe number
     * @param slot Slot number
     */
    void StartEventLoop(uint16_t frame, uint8_t subframe, uint16_t slot);

    /**
     * @brief See if the channel should be released at the end of the slot
     *
     * If the channel has to be released, then m_channelStatus will be
     * TO_LOSE.
     */
    void DoCheckOrReleaseChannel();

    /**
     * @brief Check the control messages, and route them to the NetDevice
     *
     * For FDD, we route the CTRL messages to the netdevice (maybe we are in a
     * UL bwp, and our ctrl messages have to be sent from the DL bwp).
     */
    void RetrievePrepareEncodeCtrlMsgs();

    /**
     * @brief Ensure m_currSlotAllocInfo contains a DL CTRL VarTTI allocation.
     *
     * Prepends a DL CTRL allocation at symbol 0 when none is present, updating
     * m_numSymAlloc and m_type (NONE -> DL, UL -> BOTH).
     *
     * @return The existing or newly inserted DL CTRL DCI.
     */
    std::shared_ptr<DciInfoElementTdma> EnsureDlCtrlAllocation();

    /**
     * @brief Prepare the RBG power distribution map for the allocations.
     *
     * @param allocations scheduler allocation for this slot.
     */
    void PrepareRbgAllocationMap(const std::deque<VarTtiAllocInfo>& allocations);
    /**
     * @brief Handle the FH dropping, i.e., the channel access manager has
     *        indicated that the channel is not available.
     *
     * The method will set the channel status to TO_LOSE, and will schedule
     * a call to DoCheckOrReleaseChannel() at the end of the slot.
     */
    void HandleFhDropping();

    /**
     * @brief Prepare and schedule all the events needed for the current slot.
     */
    void FillTheEvent();

    /**
     * @brief Assign PHY and spectrumPhy random streams.
     */
    int64_t AssignStreams(int64_t stream);

  private:
    NrGnbPhySapUser* m_phySapUser{nullptr}; //!< MAC SAP user pointer, MAC is user of services of
                                            //!< PHY, implements e.g. ReceiveRachPreamble
    NrGnbCphySapProvider* m_gnbCphySapProvider{
        nullptr}; //!< PHY SAP provider pointer, PHY provides control services to RRC, RRC can call
    //!< e.g SetBandwidth
    NrGnbCphySapUser* m_gnbCphySapUser{
        nullptr}; //!< PHY CSAP user pointer, RRC can receive control information by PHY, currently
    //!< configured but not used

    std::set<uint64_t> m_ueAttached;             //!< Set of attached UE (by IMSI)
    std::set<uint16_t> m_ueAttachedRnti;         //!< Set of attached UE (by RNTI)
    bool m_ueRntiRegistryActive{false};          ///< True once DoAddUe() has been invoked
    std::vector<Ptr<NrUeNetDevice>> m_deviceMap; //!< Vector of UE devices

    NrRrcSap::SystemInformationBlockType1 m_sib1; //!< SIB1 message
    NrRrcSap::SystemInformationBlockType19 m_sib19{}; //!< 3GPP Rel-17 NTN SIB19 message
    bool m_hasSib19{false};                           //!< True when SIB19 broadcasting is enabled
    bool m_autoUpdateSib19Ephemeris{true};            //!< Auto-refresh position/velocity from mobility
    Time m_sib19Periodicity{MilliSeconds(80)};        //!< SIB19 broadcast interval
    Time m_lastSib19TxTime{Time::Min()};              //!< Last time SIB19 was broadcast
    Sib19ProviderCallback m_sib19ProviderCallback;    //!< Optional custom SIB19 updater
    void QueueSib19();                                //!< Enqueue wireless SIB19 broadcast
    Time m_lastSlotStart;                         //!< Time at which the last slot started
    SfnSf m_lastStartedSlot;                      ///< Slot most recently started by StartSlot()
    bool m_hasStartedSlot{false};                 ///< True once StartSlot has initialized m_currentSlot
    bool m_startSlotFinished{false}; ///< True once StartSlot has completed for the current slot
    bool m_sib19EvaluatedInLastStartedSlot{
        false}; ///< True once StartSlot() evaluated SIB19 eligibility for m_lastStartedSlot
    bool m_ctrlMsgsPoppedInLastStartedSlot{
        false}; ///< True once ctrl msgs were popped for m_lastStartedSlot
    bool m_dlCtrlScheduledInCurrentSlot{
        false}; ///< True once a DL CTRL VarTTI has been scheduled in the current slot
    bool m_statsGeneratedInCurrentSlot{
        false}; ///< True once allocation stats have been emitted for the current slot
    uint8_t m_currSymStart{0}; //!< Symbol at which the current allocation started
    std::unordered_map<uint8_t, std::vector<bool>>
        m_rbgAllocationPerSym; //!< RBG allocation in each sym
    std::unordered_map<uint8_t, std::vector<bool>>
        m_rbgAllocationPerSymDataStat; //!< RBG allocation in each sym, for statistics (UL and DL
    //!< included, only data)

    TracedCallback<uint64_t, SpectrumValue&, SpectrumValue&> m_ulSinrTrace; //!< SINR trace

    /**
     * Trace information regarding Received Control Messages
     * Frame number, Subframe number, slot, VarTtti, nodeId, rnti,
     * bwpId, pointer to message in order to get the msg type
     */
    TracedCallback<SfnSf, uint16_t, uint16_t, uint8_t, Ptr<const NrControlMessage>>
        m_phyRxedCtrlMsgsTrace;

    /**
     * Trace information regarding Transmitted Control Messages
     * Frame number, Subframe number, slot, VarTtti, nodeId, rnti,
     * bwpId, pointer to message in order to get the msg type
     */
    TracedCallback<SfnSf, uint16_t, uint16_t, uint8_t, Ptr<const NrControlMessage>>
        m_phyTxedCtrlMsgsTrace;

    /**
     * @brief Trace information for the ctrl slot statistics
     */
    TracedCallback<const SfnSf&,
                   uint32_t,
                   uint32_t,
                   uint32_t,
                   uint32_t,
                   uint32_t,
                   uint16_t,
                   uint16_t>
        m_phySlotCtrlStats;
    /**
     * @brief Trace information for the data slot statistics
     */
    TracedCallback<const SfnSf&,
                   uint32_t,
                   uint32_t,
                   uint32_t,
                   uint32_t,
                   uint32_t,
                   uint16_t,
                   uint16_t>
        m_phySlotDataStats;

    TracedCallback<const SfnSf&, uint8_t, const std::vector<int>&, uint16_t, uint16_t>
        m_rbStatistics;

    std::map<uint32_t, std::vector<uint32_t>>
        m_toSendDl; //!< Map that indicates, for each slot, what DL DCI we have to send
    std::map<uint32_t, std::vector<uint32_t>>
        m_toSendUl; //!< Map that indicates, for each slot, what UL DCI we have to send
    std::map<uint32_t, std::vector<uint32_t>>
        m_generateUl; //!< Map that indicates, for each slot, what UL DCI we have to generate
    std::map<uint32_t, std::vector<uint32_t>>
        m_generateDl; //!< Map that indicates, for each slot, what DL DCI we have to generate

    std::map<uint64_t, std::list<Ptr<NrControlMessage>>>
        m_scheduledCtrlMsgs; ///< Slot-pinned control messages keyed by normalized SfnSf index

    std::map<uint64_t, std::vector<uint32_t>>
        m_pendingToSendUlByDciSlot; ///< Exact K2 delays scheduled by CallMacForSlotIndication()
                                    ///< for each upcoming DCI slot (keyed by normalized SfnSf)
    std::set<uint64_t>
        m_scheduledUlTargetSlots; ///< Normalized UL target slots already scheduled by MAC
    std::set<uint64_t>
        m_scheduledDlTargetSlots; ///< Normalized DL target slots already scheduled by MAC

    std::map<uint32_t, uint32_t> m_dlHarqfbPosition; //!< Map that indicates, for each DL slot,
                                                     //!< where the UE has to send the Harq Feedback

    /**
     * @brief Status of the channel for the PHY
     */
    enum ChannelStatus
    {
        NONE,      //!< The PHY doesn't know the channel status
        REQUESTED, //!< The PHY requested channel access
        GRANTED,   //!< The PHY has the channel, it can transmit
        TO_LOSE    //!< The PHY channel is granted, but it will be lost at the end of the slot
    };

    ChannelStatus m_channelStatus{NONE}; //!< The channel status
    EventId m_channelLostTimer; //!< Timer that, when expires, indicates that the channel is lost

    Ptr<NrChAccessManager> m_cam; //!< Channel Access Manager

    friend class NrPatternTestCase;

    uint32_t m_n0Delay{0}; //!< minimum processing delay (in slots) needed to decode DL DCI and
                           //!< decode DL data (UE side)
    uint32_t m_n1Delay{
        0}; //!< minimum processing delay (in slots) from the end of DL Data reception to the
    //!< earliest possible start of the corresponding ACK/NACK transmission (UE side)
    uint32_t m_n2Delay{0}; //!< minimum processing delay (in slots) needed to decode UL DCI and
                           //!< prepare UL data
    uint32_t m_cellSpecificKoffset{0}; //!< 3GPP Rel-17 NTN cell-specific K_offset [slots]
    uint32_t m_kMac{0};                //!< 3GPP Rel-17 NTN K_mac [slots] (UE side)
    uint32_t m_nTaOffsetTc{0};         ///< Cell-wide N_TA_offset in Tc units (TS 38.213 Sec. 4.2)
    bool m_constructionCompleted{false}; ///< True after ObjectBase::ConstructSelf() completes
    bool m_hasExplicitNTaOffset{false};  ///< True when NTaOffsetTc was explicitly configured

    /**
     * Tracking record for an uplink VarTTI pre-scheduled ahead of its DL slot boundary due to
     * cell-wide N_TA_offset.
     */
    struct PreScheduledUlVarTti
    {
        SfnSf targetSfn;                         ///< Target UL slot index
        std::shared_ptr<DciInfoElementTdma> dci; ///< Pre-scheduled UL DCI
        EventId eventId;                         ///< Scheduled StartUlVarTti event ID
    };

    std::vector<PreScheduledUlVarTti>
        m_preScheduledUlVarTtis; ///< Active pre-slot N_TA_offset-shifted UL VarTTI events

    SfnSf m_currentSlot;      //!< The current slot number
    bool m_isPrimary{false};    //!< Is this PHY a primary phy?
    bool m_pendingMib{false};   //!< Whether MIB transmission is deferred to a DL-capable slot
    bool m_pendingSib{false};   //!< Whether SIB1 transmission is deferred to a DL-capable slot
    bool m_pendingSib19{false}; ///< Whether an immediate SIB19 broadcast has been requested

    bool m_enableCsiRs{false}; //!< Whether to enable or disable CSI-RS signalling
    CsiRsModel m_csiRsModel{CsiRsModel::CSI_RS_PER_UE}; //!< The CSI-RS model to be used
    uint16_t m_csiRsPeriodicity{10};                    //!< Default CSI-RS periodicity
    std::map<uint16_t, std::set<Ptr<NrUeNetDevice>, NrUeNetDeviceByImsi>>
        m_csiRsOffsetToUes; //!< Offset to UE map, ordered by IMSI for deterministic iteration

    Time m_lastBfChange; //!< Saves the timestamp when the beamforming vector changes.

    //!< Flag meant for test if RACH preamble discarding during handover
    bool m_testDropRachPreambles{false};

    mutable Ptr<UniformRandomVariable>
        m_fhRng; //!< Random distribution for fronthaul management shuffling
};

} // namespace ns3

#endif /* NR_GNB_PHY_H */
