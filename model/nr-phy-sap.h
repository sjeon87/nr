// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_PHY_SAP_H
#define NR_PHY_SAP_H

#include "beam-id.h"
#include "nr-control-messages.h"
#include "nr-mac-sched-sap.h"
#include "nr-phy-mac-common.h"

#include "ns3/nr-export.h"
#include "ns3/packet-burst.h"
#include "ns3/simulator.h"

#include <limits>
#include <type_traits>
#include <utility>

namespace ns3
{

class NrControlMessage;

/**
 * @ingroup gnb-phy
 * @ingroup gnb-mac
 * @ingroup ue-phy
 * @ingroup ue-mac
 *
 * @brief SAP interface between the MAC and the PHY
 *
 * The API between the MAC and the PHY classes, for UE and GNB, is defined in
 * this class. The direction is from the MAC to the PHY (i.e., the MAC will
 * have a pointer of this class, that points to a valid instance of the PHY).
 *
 * As a general rule, no caching is allowed for the values returned by any
 * Get* method, because those values can change dynamically.
 */
class NR_EXPORT NrPhySapProvider
{
  public:
    /**
     * @brief ~NrPhySapProvider
     */
    virtual ~NrPhySapProvider() = default;

    /**
     * @brief Send a Mac PDU
     * @param p PDU
     * @param sfn SFN
     * @param symStart symbol inside the SFN
     * @param rnti the RNTI of the receiving or transmitting UE, to map PDU to each UE's PHY signal
     *
     * The MAC sends to the PHY a MAC PDU, represented by the packet p. The PDU
     * MUST have a NrRadioBearerTag and a NrMacPduHeader.
     */
    virtual void SendMacPdu(const Ptr<Packet>& p,
                            const SfnSf& sfn,
                            uint8_t symStart,
                            uint16_t rnti) = 0;

    /**
     * @brief Send a control message
     * @param msg the message to send
     *
     * The MAC sends to the PHY a control message. The PHY will take care of
     * considering the MAC-TO-PHY delay.
     */
    virtual void SendControlMessage(Ptr<NrControlMessage> msg) = 0;

    /**
     * @brief Send the RACH preamble
     * @param PreambleId the ID of the preamble
     * @param Rnti the RNTI
     */
    virtual void SendRachPreamble(uint8_t PreambleId, uint8_t Rnti) = 0;

    /**
     * @brief Clear any active RACH preamble state in PHY (e.g., on ra-ResponseWindow expiry
     *        or MAC reset, 3GPP TS 38.321 Sec. 5.1.4 / Sec. 5.12).
     */
    virtual void ClearRachPreamble()
    {
    }

    /**
     * @brief Set a SlotAllocInfo inside the PHY allocations
     * @param slotAllocInfo the allocation
     *
     * Called by the MAC to install in the PHY the allocation that has been
     * prepared.
     */
    virtual void SetSlotAllocInfo(const SlotAllocInfo& slotAllocInfo) = 0;

    /**
     * @brief Notify PHY about the successful RRC connection
     * establishment.
     */
    virtual void NotifyConnectionSuccessful() = 0;

    /**
     * @brief Get the beam ID from the RNTI specified. Not in any standard.
     * @param rnti 8-bit RNTI of the user (legacy virtual hook)
     * @return Beam ID of the user
     *
     * Legacy 8-bit virtual hook retained for compatibility with existing
     * NrPhySapProvider subclasses. Callers passing a 16-bit C-RNTI resolve to
     * GetBeamId(uint16_t), which dispatches via DoGetBeamId(uint16_t) without
     * truncating RNTIs >= 256.
     */
    virtual BeamId GetBeamId(uint8_t rnti) const = 0;

    /**
     * @brief Get the beam ID from a 16-bit C-RNTI without 8-bit truncation.
     * @param rnti 16-bit RNTI of the user (3GPP TS 38.321 Table 7.1-1)
     * @return Beam ID of the user, or BeamId(0, 0) if rnti is 0 or not found
     */
    BeamId GetBeamId(uint16_t rnti) const
    {
        return DoGetBeamId(rnti);
    }

    /**
     * @brief Disambiguate other integral RNTI arguments (e.g., int literals) to 16-bit lookup.
     * @tparam T Integral type other than bool, uint8_t, and uint16_t
     * @param rnti Integral RNTI value
     * @return Beam ID of the user, or BeamId(0, 0) if out of uint16_t range
     */
    template <typename T>
        requires(std::is_integral_v<T> && !std::is_same_v<T, bool> && !std::is_same_v<T, uint8_t> &&
                 !std::is_same_v<T, uint16_t>)
    BeamId GetBeamId(T rnti) const
    {
        if (!std::in_range<uint16_t>(rnti))
        {
            return BeamId(0, 0);
        }
        return DoGetBeamId(static_cast<uint16_t>(rnti));
    }

    /**
     * @brief Retrieve the spectrum model used by the PHY layer.
     * @return the SpectrumModel
     *
     * It is used to calculate the CQI. In the future, this method may be removed
     * if the CQI calculation is done in the PHY layer, just reporting to MAC
     * its value.
     */
    virtual Ptr<const SpectrumModel> GetSpectrumModel() = 0;

    /**
     * @brief Retrieve the bandwidth part id
     * @return The Bwp id of the PHY
     */
    virtual uint16_t GetBwpId() const = 0;

    /**
     * @brief Retrieve the cell id
     * @return The cell id of the PHY
     */
    virtual uint16_t GetCellId() const = 0;

    /**
     * @brief Retrieve the number of symbols in one slot
     * @return the number of symbols in one slot (it is an attribute in the PHY,
     * so it can be changed dynamically -- don't store the value)
     */
    virtual uint32_t GetSymbolsPerSlot() const = 0;

    /**
     * @brief Retrieve the slot period
     * @return the slot period (don't store the value as it depends on the numerology)
     */
    virtual Time GetSlotPeriod() const = 0;

    /**
     * @brief Retrieve NTN RACH response window start offset (e.g., total TA / RTT).
     * Returns Time(0) for terrestrial operation.
     */
    virtual Time GetNtnRaWindowOffset() const
    {
        return Time(0);
    }

    /**
     * @brief Retrieve the gNB cell-side reference timing advance fallback.
     *
     * @param rnti UE RNTI.
     * @return Cell-side reference timing advance (Time(0) for terrestrial cells).
     */
    virtual Time GetUeTimingAdvance([[maybe_unused]] uint16_t rnti) const
    {
        return Time(0);
    }

    /**
     * @brief Retrieve the cell common timing advance from SIB19 ta-Info.
     *
     * @return Current evaluated SIB19 common timing advance (Time(0) if unset).
     */
    virtual Time GetCellCommonTa() const
    {
        return Time(0);
    }

    /**
     * @brief Retrieve the configured NR subcarrier spacing numerology mu.
     *
     * @return Numerology index mu (0 by default).
     */
    virtual uint16_t GetNumerology() const
    {
        return 0;
    }

    /**
     * @brief Retrieve the active UL BWP subcarrier spacing numerology mu_UL for TA command
     *        scaling (3GPP TS 38.213 Sec. 4.2).
     *
     * @return Active UL BWP numerology index mu_UL (defaults to GetNumerology()).
     */
    virtual uint16_t GetUlNumerology() const
    {
        return GetNumerology();
    }

    /**
     * @brief Retrieve the L1-to-L2 control latency in slots.
     *
     * @return L1-L2 control latency in slots (default 2).
     */
    virtual uint32_t GetL1L2CtrlLatency() const
    {
        return 2;
    }

    /**
     * @brief Check whether this PHY carries at least one DL-capable slot in its TDD/FDD pattern.
     *
     * @return True if DL transmissions are supported on this PHY.
     */
    virtual bool HasDlSlot() const
    {
        return true;
    }

    /**
     * @brief Estimate the earliest on-air transmission timestamp for a control message enqueued
     *        now via SendControlMessage().
     *
     * @return Earliest on-air transmission timestamp.
     */
    virtual Time GetNextCtrlMsgTxTime() const
    {
        return Simulator::Now() + GetSlotPeriod() * GetL1L2CtrlLatency();
    }

    /**
     * @brief Retrieve the DL CTRL air duration of the transmitting DL PHY.
     *
     * @return DL CTRL duration (Time(0) by default).
     */
    virtual Time GetDlCtrlDuration() const
    {
        return Time(0);
    }

    /**
     * @brief Enqueue a control message for transmission in a specific future on-air slot.
     *
     * Defaults to SendControlMessage() on PHYs or mocks without exact-slot dispatch.
     *
     * @param msg Control message to transmit.
     * @param txSfn Target on-air slot SfnSf.
     */
    virtual void SendControlMessageForSlot(Ptr<NrControlMessage> msg,
                                           [[maybe_unused]] const SfnSf& txSfn)
    {
        SendControlMessage(msg);
    }

    /**
     * @brief Check whether a DL slot carries primary cell broadcast DL CTRL (MIB/SIB1/SIB19).
     *
     * @param dlSfn Candidate DL slot.
     * @return True if broadcast DL CTRL is transmitted in dlSfn.
     */
    virtual bool IsBroadcastDlCtrlSlot([[maybe_unused]] const SfnSf& dlSfn) const
    {
        return false;
    }

    /**
     * @brief Retrieve the DL slot latency before UE-generated DL CQI reaches UL CTRL.
     *
     * @return DL CQI control latency in slots (0 if disabled or unknown).
     */
    virtual uint32_t GetDlCqiCtrlLatency() const
    {
        return 0;
    }

    /**
     * @brief Retrieve the DL DCI-to-PDSCH K0 delay in slots for a target DL slot.
     *
     * @param dlSfn Target DL slot.
     * @return K0 delay in slots.
     */
    virtual uint32_t GetDlK0Delay([[maybe_unused]] const SfnSf& dlSfn) const
    {
        return 0;
    }

    /**
     * @brief Retrieve the PDSCH-to-HARQ-ACK K1 delay in slots for a target DL slot.
     *
     * @param dlSfn Target DL slot.
     * @return K1 delay in slots.
     */
    virtual uint32_t GetDlK1Delay([[maybe_unused]] const SfnSf& dlSfn) const
    {
        return 0;
    }

    /**
     * @brief Retrieve the UL DCI-to-PUSCH/SRS/MSG3 K2 delay in slots for a target UL slot.
     *
     * @param ulSfn Target UL slot.
     * @return K2 delay in slots.
     */
    virtual uint32_t GetUlK2Delay([[maybe_unused]] const SfnSf& ulSfn) const
    {
        return 0;
    }

    /**
     * @brief Retrieve the number of resource blocks
     * @return Get the number of resource blocks configured
     */
    virtual uint32_t GetRbNum() const = 0;

    virtual void RegisterToGnb(uint16_t cellId) = 0;

    virtual uint32_t GetArfcn() const = 0;

  protected:
    /**
     * @brief Virtual hook for 16-bit C-RNTI beam lookup.
     * @param rnti 16-bit RNTI of the user (3GPP TS 38.321 Table 7.1-1)
     * @return Beam ID of the user, or BeamId(0, 0) if rnti is 0 or > 255 on legacy subclasses
     */
    virtual BeamId DoGetBeamId(uint16_t rnti) const
    {
        if (rnti == 0 || rnti > std::numeric_limits<uint8_t>::max())
        {
            return BeamId(0, 0);
        }
        return GetBeamId(static_cast<uint8_t>(rnti));
    }
};

/**
 * @brief SAP interface between the gNB PHY and the gNB MAC
 * @ingroup gnb-phy
 * @ingroup gnb-mac
 *
 * This SAP is normally used so that PHY can send to MAC indications
 * and providing to MAC some information. The relationship between MAC and PHY
 * is that PHY is service provider to MAC, and MAC is user.
 * Exceptionally, PHY can also request some information from MAC through this
 * interface, such as GetNumRbPerRbg.
 *
 * As a general rule, no caching is allowed for the values returned by any
 * Get* method, because those values can change dynamically.
 */
class NR_EXPORT NrGnbPhySapUser
{
  public:
    /**
     * @brief ~NrGnbPhySapUser
     */
    virtual ~NrGnbPhySapUser() = default;

    /**
     * @brief Notify the MAC of the reception of a new PHY-PDU
     *
     * @param p
     */
    virtual void ReceivePhyPdu(Ptr<Packet> p) = 0;

    /**
     * @brief Receive SendNrControlMessage (PDCCH map, CQI feedbacks) using the ideal control
     * channel \param msg the Ideal Control Message to receive
     */
    virtual void ReceiveControlMessage(Ptr<NrControlMessage> msg) = 0;

    /**
     * @brief Set the current Sfn. The state machine has advanced by one slot
     * @param sfn The current sfn
     */
    virtual void SetCurrentSfn(const SfnSf& sfn) = 0;

    /**
     * @brief Trigger MAC layer to generate a DL slot for the SfnSf indicated
     * @param sfn Slot to fill with DL scheduling decisions
     * @param slotType Slot type requested (DL, S, F)
     */
    virtual void SlotDlIndication(const SfnSf& sfn, LteNrTddSlotType slotType) = 0;

    /**
     * @brief Trigger MAC layer to generate an UL slot for the SfnSf indicated
     * @param sfn Slot to fill with UL scheduling decisions
     * @param slotType Slot type requested (UL, S, F)
     */
    virtual void SlotUlIndication(const SfnSf& sfn, LteNrTddSlotType slotType) = 0;

    /**
     * @brief Relocate scheduler UL slot bookkeeping from @p oldSfn to @p newSfn when PHY shifts
     *        unsent UL allocations due to a mid-simulation CellSpecificKoffset enlargement.
     *
     * Defaults to returning true for mock SAP users without a scheduler.
     *
     * @param oldSfn Original scheduled UL slot SfnSf.
     * @param newSfn Destination UL slot SfnSf.
     * @param keepOldUlCtrl True if @p oldSfn remains a DL-capable TDD slot whose upcoming
     *                      ScheduleDl() must still reserve UL CTRL symbols at @p oldSfn.
     * @return True if the relocation succeeded (or no scheduler state prevented it), false to
     *         reject migration and keep the allocation at @p oldSfn.
     */
    virtual bool RelocateUlSlotAllocation([[maybe_unused]] const SfnSf& oldSfn,
                                          [[maybe_unused]] const SfnSf& newSfn,
                                          [[maybe_unused]] bool keepOldUlCtrl)
    {
        return true;
    }

    // We do a DL and then manually add an UL CTRL if it's an S slot.
    // virtual void SlotSIndication (const SfnSf &sfn) = 0;
    // We do UL and then DL to model an F slot.
    // virtual void SlotFIndication (const SfnSf &sfn) = 0;

    /**
     * @brief Returns to MAC level the UL-CQI evaluated
     * @param ulcqi the UL-CQI (see FF MAC API 4.3.29)
     */
    virtual void UlCqiReport(NrMacSchedSapProvider::SchedUlCqiInfoReqParameters ulcqi) = 0;

    /**
     * @brief Notify the reception of a RACH preamble on the PRACH
     *
     * @param raId the ID of the preamble
     */
    virtual void ReceiveRachPreamble(uint32_t raId) = 0;

    /**
     * @brief Notify the HARQ on the UL transmission status
     *
     * @param params Params
     */
    virtual void UlHarqFeedback(UlHarqInfo params) = 0;

    /**
     * @brief Called by the PHY to notify MAC that beam has changed. Not in any standard
     * @param beamId the new beam ID
     * @param rnti 8-bit RNTI of the user (legacy virtual hook)
     *
     * Legacy 8-bit virtual hook retained for compatibility with existing
     * NrGnbPhySapUser subclasses. Callers passing a 16-bit C-RNTI resolve to
     * BeamChangeReport(BeamId, uint16_t), which dispatches via
     * DoBeamChangeReport(BeamId, uint16_t) without truncating RNTIs >= 256.
     */
    virtual void BeamChangeReport(BeamId beamId, uint8_t rnti) = 0;

    /**
     * @brief Called by the PHY to notify MAC that a UE's beam has changed (16-bit C-RNTI).
     * @param beamId the new beam ID
     * @param rnti 16-bit C-RNTI of the user (3GPP TS 38.321 Table 7.1-1)
     */
    void BeamChangeReport(BeamId beamId, uint16_t rnti)
    {
        DoBeamChangeReport(beamId, rnti);
    }

    /**
     * @brief Disambiguate other integral RNTI arguments (e.g., int literals) to 16-bit dispatch.
     * @tparam T Integral type other than bool, uint8_t, and uint16_t
     * @param beamId the new beam ID
     * @param rnti Integral RNTI value
     */
    template <typename T>
        requires(std::is_integral_v<T> && !std::is_same_v<T, bool> && !std::is_same_v<T, uint8_t> &&
                 !std::is_same_v<T, uint16_t>)
    void BeamChangeReport(BeamId beamId, T rnti)
    {
        if (!std::in_range<uint16_t>(rnti))
        {
            return;
        }
        DoBeamChangeReport(beamId, static_cast<uint16_t>(rnti));
    }

    /**
     * @brief PHY requests information from MAC.
     * While MAC normally act as user of PHY services, in this case
     * exceptionally MAC provides information/service to PHY.
     * @return number of resource block per resource block group
     */
    virtual uint32_t GetNumRbPerRbg() const = 0;

    /**
     * @brief Retrieve a dci for a DL CTRL allocation
     * @return a pointer to a dci that contains a DL CTRL allocation
     */
    virtual std::shared_ptr<DciInfoElementTdma> GetDlCtrlDci() const = 0;

    /**
     * @brief Retrieve a dci for a UL CTRL allocation
     * @return a pointer to a dci that contains a UL CTRL allocation
     */
    virtual std::shared_ptr<DciInfoElementTdma> GetUlCtrlDci() const = 0;

    /**
     * @brief Retrieve the DL CTRL symbols
     * @return the DL CTRL symbols
     */
    virtual uint8_t GetDlCtrlSymbols() const = 0;

  protected:
    /**
     * @brief Virtual hook for 16-bit C-RNTI beam change notifications.
     * @param beamId the new beam ID
     * @param rnti 16-bit C-RNTI of the user (3GPP TS 38.321 Table 7.1-1)
     */
    virtual void DoBeamChangeReport(BeamId beamId, uint16_t rnti)
    {
        if (rnti == 0 || rnti > std::numeric_limits<uint8_t>::max())
        {
            return;
        }
        BeamChangeReport(beamId, static_cast<uint8_t>(rnti));
    }
};

/**
 * @brief SAP interface between the UE PHY and the UE MAC
 *
 * @ingroup ue-phy
 * @ingroup ue-mac
 *
 * This interface specify the interaction between the UE PHY (that will use
 * this interface) and the UE MAC, that will answer.
 */
class NR_EXPORT NrUePhySapUser
{
  public:
    /**
     * @brief ~NrUePhySapUser
     */
    virtual ~NrUePhySapUser()
    {
    }

    /**
     * @brief Notify the MAC of the reception of a new PHY-PDU
     *
     * @param p
     */
    virtual void ReceivePhyPdu(Ptr<Packet> p) = 0;

    /**
     * @brief Receive SendNrControlMessage (PDCCH map, CQI feedbacks) using the ideal control
     * channel \param msg the Ideal Control Message to receive
     */
    virtual void ReceiveControlMessage(Ptr<NrControlMessage> msg) = 0;

    /**
     * @brief Trigger the indication of a new slot for the MAC
     * @param s SfnSf
     */
    virtual void SlotIndication(SfnSf s) = 0;

    /**
     * @brief Retrieve the number of HARQ processes configured
     * @return the number of the configured HARQ processes.
     */
    virtual uint8_t GetNumHarqProcess() const = 0;

    /**
     * @brief Check whether the UE MAC ra-ResponseWindow is currently open
     *        (3GPP TS 38.321 Sec. 5.1.4).
     *
     * Defaults to true so standalone PHY unit-test SAP mocks driving SendRachPreamble()
     * directly without an NrUeMac continue to accept RARs.
     *
     * @return True if RAR reception is currently permitted.
     */
    virtual bool IsRaResponseWindowOpen() const
    {
        return true;
    }
};

} // namespace ns3

#endif /* NR_PHY_SAP_H */
