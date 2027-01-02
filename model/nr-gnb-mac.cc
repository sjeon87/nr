// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#define NS_LOG_APPEND_CONTEXT                                                                      \
    do                                                                                             \
    {                                                                                              \
        std::clog << " [ CellId " << GetCellId() << ", bwpId " << GetBwpId() << "] ";              \
    } while (false);

#include "nr-gnb-mac.h"

#include "beam-id.h"
#include "nr-common.h"
#include "nr-control-messages.h"
#include "nr-mac-header-fs-ul.h"
#include "nr-mac-header-vs.h"
#include "nr-mac-pdu-info.h"
#include "nr-mac-sched-sap.h"
#include "nr-mac-scheduler.h"
#include "nr-mac-short-bsr-ce.h"
#include "nr-phy-mac-common.h"
#include "nr-radio-bearer-tag.h"
#include "ntn/nr-ntn-timing-advance.h"

#include "ns3/log.h"
#include "ns3/spectrum-model.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <unordered_set>

namespace ns3
{
NS_LOG_COMPONENT_DEFINE("NrGnbMac");

NS_OBJECT_ENSURE_REGISTERED(NrGnbMac);

// //////////////////////////////////////
// member SAP forwarders
// //////////////////////////////////////

class NrGnbMacMemberGnbCmacSapProvider : public NrGnbCmacSapProvider
{
  public:
    NrGnbMacMemberGnbCmacSapProvider(NrGnbMac* mac);

    // inherited from NrGnbCmacSapProvider
    void ConfigureMac(uint16_t ulBandwidth, uint16_t dlBandwidth) override;
    void AddUe(uint16_t rnti) override;
    void RemoveUe(uint16_t rnti) override;
    void AddLc(LcInfo lcinfo, NrMacSapUser* msu) override;
    void ReconfigureLc(LcInfo lcinfo) override;
    void ReleaseLc(uint16_t rnti, uint8_t lcid) override;
    void UeUpdateConfigurationReq(UeConfig params) override;
    RachConfig GetRachConfig() override;
    AllocateNcRaPreambleReturnValue AllocateNcRaPreamble(uint16_t rnti) override;
    bool IsMaxSrsReached() const override;

  private:
    NrGnbMac* m_mac;
};

NrGnbMacMemberGnbCmacSapProvider::NrGnbMacMemberGnbCmacSapProvider(NrGnbMac* mac)
    : m_mac(mac)
{
}

void
NrGnbMacMemberGnbCmacSapProvider::ConfigureMac(uint16_t ulBandwidth, uint16_t dlBandwidth)
{
    m_mac->DoConfigureMac(ulBandwidth, dlBandwidth);
}

void
NrGnbMacMemberGnbCmacSapProvider::AddUe(uint16_t rnti)
{
    m_mac->DoAddUe(rnti);
}

void
NrGnbMacMemberGnbCmacSapProvider::RemoveUe(uint16_t rnti)
{
    m_mac->DoRemoveUe(rnti);
}

void
NrGnbMacMemberGnbCmacSapProvider::AddLc(LcInfo lcinfo, NrMacSapUser* msu)
{
    m_mac->DoAddLc(lcinfo, msu);
}

void
NrGnbMacMemberGnbCmacSapProvider::ReconfigureLc(LcInfo lcinfo)
{
    m_mac->DoReconfigureLc(lcinfo);
}

void
NrGnbMacMemberGnbCmacSapProvider::ReleaseLc(uint16_t rnti, uint8_t lcid)
{
    m_mac->DoReleaseLc(rnti, lcid);
}

void
NrGnbMacMemberGnbCmacSapProvider::UeUpdateConfigurationReq(UeConfig params)
{
    m_mac->UeUpdateConfigurationReq(params);
}

NrGnbCmacSapProvider::RachConfig
NrGnbMacMemberGnbCmacSapProvider::GetRachConfig()
{
    return m_mac->DoGetRachConfig();
}

NrGnbCmacSapProvider::AllocateNcRaPreambleReturnValue
NrGnbMacMemberGnbCmacSapProvider::AllocateNcRaPreamble(uint16_t rnti)
{
    return m_mac->DoAllocateNcRaPreamble(rnti);
}

bool
NrGnbMacMemberGnbCmacSapProvider::IsMaxSrsReached() const
{
    return m_mac->m_macSchedSapProvider->IsMaxSrsReached();
}

// SAP interface between gNB PHY AND MAC
// PHY is provider and MAC is user of its service following OSI model.
// However, PHY may request some information from MAC.
class NrMacGnbMemberPhySapUser : public NrGnbPhySapUser
{
  public:
    NrMacGnbMemberPhySapUser(NrGnbMac* mac);

    void ReceivePhyPdu(Ptr<Packet> p) override;

    void ReceiveControlMessage(Ptr<NrControlMessage> msg) override;

    void SlotDlIndication(const SfnSf&, LteNrTddSlotType) override;

    void SlotUlIndication(const SfnSf&, LteNrTddSlotType) override;

    bool RelocateUlSlotAllocation(const SfnSf& oldSfn,
                                  const SfnSf& newSfn,
                                  bool keepOldUlCtrl) override;

    void SetCurrentSfn(const SfnSf&) override;

    void UlCqiReport(NrMacSchedSapProvider::SchedUlCqiInfoReqParameters cqi) override;

    void ReceiveRachPreamble(uint32_t raId) override;

    void UlHarqFeedback(UlHarqInfo params) override;

    using NrGnbPhySapUser::BeamChangeReport;
    void BeamChangeReport(BeamId beamId, uint8_t rnti) override;

    uint32_t GetNumRbPerRbg() const override;

    std::shared_ptr<DciInfoElementTdma> GetDlCtrlDci() const override;
    std::shared_ptr<DciInfoElementTdma> GetUlCtrlDci() const override;

    uint8_t GetDlCtrlSymbols() const override;

  protected:
    void DoBeamChangeReport(BeamId beamId, uint16_t rnti) override;

  private:
    NrGnbMac* m_mac;
};

NrMacGnbMemberPhySapUser::NrMacGnbMemberPhySapUser(NrGnbMac* mac)
    : m_mac(mac)
{
}

void
NrMacGnbMemberPhySapUser::ReceivePhyPdu(Ptr<Packet> p)
{
    m_mac->DoReceivePhyPdu(p);
}

void
NrMacGnbMemberPhySapUser::ReceiveControlMessage(Ptr<NrControlMessage> msg)
{
    m_mac->DoReceiveControlMessage(msg);
}

void
NrMacGnbMemberPhySapUser::SlotDlIndication(const SfnSf& sfn, LteNrTddSlotType type)
{
    m_mac->DoSlotDlIndication(sfn, type);
}

void
NrMacGnbMemberPhySapUser::SlotUlIndication(const SfnSf& sfn, LteNrTddSlotType type)
{
    m_mac->DoSlotUlIndication(sfn, type);
}

bool
NrMacGnbMemberPhySapUser::RelocateUlSlotAllocation(const SfnSf& oldSfn,
                                                   const SfnSf& newSfn,
                                                   bool keepOldUlCtrl)
{
    return m_mac->DoRelocateUlSlotAllocation(oldSfn, newSfn, keepOldUlCtrl);
}

void
NrMacGnbMemberPhySapUser::SetCurrentSfn(const SfnSf& sfn)
{
    m_mac->SetCurrentSfn(sfn);
}

void
NrMacGnbMemberPhySapUser::UlCqiReport(NrMacSchedSapProvider::SchedUlCqiInfoReqParameters ulcqi)
{
    m_mac->DoUlCqiReport(ulcqi);
}

void
NrMacGnbMemberPhySapUser::ReceiveRachPreamble(uint32_t raId)
{
    m_mac->ReceiveRachPreamble(raId);
}

void
NrMacGnbMemberPhySapUser::UlHarqFeedback(UlHarqInfo params)
{
    m_mac->DoUlHarqFeedback(params);
}

void
NrMacGnbMemberPhySapUser::BeamChangeReport(BeamId beamId, uint8_t rnti)
{
    m_mac->BeamChangeReport(beamId, static_cast<uint16_t>(rnti));
}

void
NrMacGnbMemberPhySapUser::DoBeamChangeReport(BeamId beamId, uint16_t rnti)
{
    m_mac->BeamChangeReport(beamId, rnti);
}

uint32_t
NrMacGnbMemberPhySapUser::GetNumRbPerRbg() const
{
    return m_mac->GetNumRbPerRbg();
}

std::shared_ptr<DciInfoElementTdma>
NrMacGnbMemberPhySapUser::GetDlCtrlDci() const
{
    return m_mac->GetDlCtrlDci();
}

std::shared_ptr<DciInfoElementTdma>
NrMacGnbMemberPhySapUser::GetUlCtrlDci() const
{
    return m_mac->GetUlCtrlDci();
}

uint8_t
NrMacGnbMemberPhySapUser::GetDlCtrlSymbols() const
{
    return m_mac->GetDlCtrlSyms();
}

// MAC Sched

class NrMacMemberMacSchedSapUser : public NrMacSchedSapUser
{
  public:
    NrMacMemberMacSchedSapUser(NrGnbMac* mac);
    void SchedConfigInd(const struct SchedConfigIndParameters& params) override;
    Ptr<const SpectrumModel> GetSpectrumModel() const override;
    uint32_t GetNumRbPerRbg() const override;
    uint8_t GetNumHarqProcess() const override;
    uint16_t GetBwpId() const override;
    uint16_t GetCellId() const override;
    uint32_t GetSymbolsPerSlot() const override;
    Time GetSlotPeriod() const override;
    void BuildRarList(SlotAllocInfo& slotAllocInfo) override;
    Time GetUeTimingAdvance(uint16_t rnti) const override;
    uint32_t GetDlK0Delay(const SfnSf& dlSfn) const override;
    uint32_t GetDlK1Delay(const SfnSf& dlSfn) const override;
    uint32_t GetUlK2Delay(const SfnSf& ulSfn) const override;
    std::optional<SfnSf> GetCurrentSfn() const override;
    uint32_t GetL1L2CtrlLatency() const override;
    bool IsBroadcastDlCtrlSlot(const SfnSf& dlSfn) const override;
    uint32_t GetDlCqiCtrlLatency() const override;
    uint8_t GetRaResponseWindowSize() const override;
    void NotifyRachExpired(uint16_t rnti) override;

  private:
    NrGnbMac* m_mac;
};

NrMacMemberMacSchedSapUser::NrMacMemberMacSchedSapUser(NrGnbMac* mac)
    : m_mac(mac)
{
    //  Some blank spaces
}

void
NrMacMemberMacSchedSapUser::SchedConfigInd(const struct SchedConfigIndParameters& params)
{
    m_mac->DoSchedConfigIndication(params);
}

Ptr<const SpectrumModel>
NrMacMemberMacSchedSapUser::GetSpectrumModel() const
{
    return m_mac->m_phySapProvider
        ->GetSpectrumModel(); //  MAC forwards the call from scheduler to PHY; i.e. this function
                              //  connects two providers of MAC: scheduler and PHY
}

uint32_t
NrMacMemberMacSchedSapUser::GetNumRbPerRbg() const
{
    return m_mac->GetNumRbPerRbg();
}

uint8_t
NrMacMemberMacSchedSapUser::GetNumHarqProcess() const
{
    return m_mac->GetNumHarqProcess();
}

uint16_t
NrMacMemberMacSchedSapUser::GetBwpId() const
{
    return m_mac->GetBwpId();
}

uint16_t
NrMacMemberMacSchedSapUser::GetCellId() const
{
    return m_mac->GetCellId();
}

uint32_t
NrMacMemberMacSchedSapUser::GetSymbolsPerSlot() const
{
    return m_mac->m_phySapProvider->GetSymbolsPerSlot();
}

Time
NrMacMemberMacSchedSapUser::GetSlotPeriod() const
{
    return m_mac->m_phySapProvider->GetSlotPeriod();
}

void
NrMacMemberMacSchedSapUser::BuildRarList(ns3::SlotAllocInfo& slotAllocInfo)
{
    m_mac->DoBuildRarList(slotAllocInfo);
}

Time
NrMacMemberMacSchedSapUser::GetUeTimingAdvance(uint16_t rnti) const
{
    return m_mac->GetEffectiveUeTimingAdvance(rnti);
}

uint32_t
NrMacMemberMacSchedSapUser::GetDlK0Delay(const SfnSf& dlSfn) const
{
    return m_mac->m_phySapProvider ? m_mac->m_phySapProvider->GetDlK0Delay(dlSfn) : 0;
}

uint32_t
NrMacMemberMacSchedSapUser::GetDlK1Delay(const SfnSf& dlSfn) const
{
    return m_mac->m_phySapProvider ? m_mac->m_phySapProvider->GetDlK1Delay(dlSfn) : 0;
}

uint32_t
NrMacMemberMacSchedSapUser::GetUlK2Delay(const SfnSf& ulSfn) const
{
    return m_mac->m_phySapProvider ? m_mac->m_phySapProvider->GetUlK2Delay(ulSfn) : 0;
}

std::optional<SfnSf>
NrMacMemberMacSchedSapUser::GetCurrentSfn() const
{
    return m_mac->m_hasCurrentSlot ? std::optional<SfnSf>(m_mac->m_currentSlot) : std::nullopt;
}

uint32_t
NrMacMemberMacSchedSapUser::GetL1L2CtrlLatency() const
{
    return m_mac->m_phySapProvider ? m_mac->m_phySapProvider->GetL1L2CtrlLatency() : 2;
}

bool
NrMacMemberMacSchedSapUser::IsBroadcastDlCtrlSlot(const SfnSf& dlSfn) const
{
    return m_mac->m_phySapProvider ? m_mac->m_phySapProvider->IsBroadcastDlCtrlSlot(dlSfn) : false;
}

uint32_t
NrMacMemberMacSchedSapUser::GetDlCqiCtrlLatency() const
{
    return m_mac->m_phySapProvider ? m_mac->m_phySapProvider->GetDlCqiCtrlLatency() : 0;
}

uint8_t
NrMacMemberMacSchedSapUser::GetRaResponseWindowSize() const
{
    return m_mac->GetRaResponseWindowSize();
}

void
NrMacMemberMacSchedSapUser::NotifyRachExpired(uint16_t rnti)
{
    m_mac->DoNotifyRachExpired(rnti);
}

class NrMacMemberMacCschedSapUser : public NrMacCschedSapUser
{
  public:
    NrMacMemberMacCschedSapUser(NrGnbMac* mac);

    void CschedCellConfigCnf(
        const struct NrMacCschedSapUser::CschedCellConfigCnfParameters& params) override;
    void CschedUeConfigCnf(
        const struct NrMacCschedSapUser::CschedUeConfigCnfParameters& params) override;
    void CschedLcConfigCnf(
        const struct NrMacCschedSapUser::CschedLcConfigCnfParameters& params) override;
    void CschedLcReleaseCnf(
        const struct NrMacCschedSapUser::CschedLcReleaseCnfParameters& params) override;
    void CschedUeReleaseCnf(
        const struct NrMacCschedSapUser::CschedUeReleaseCnfParameters& params) override;
    void CschedUeConfigUpdateInd(
        const struct NrMacCschedSapUser::CschedUeConfigUpdateIndParameters& params) override;
    void CschedCellConfigUpdateInd(
        const struct NrMacCschedSapUser::CschedCellConfigUpdateIndParameters& params) override;

  private:
    NrGnbMac* m_mac;
};

NrMacMemberMacCschedSapUser::NrMacMemberMacCschedSapUser(NrGnbMac* mac)
    : m_mac(mac)
{
}

void
NrMacMemberMacCschedSapUser::CschedCellConfigCnf(const struct CschedCellConfigCnfParameters& params)
{
    m_mac->DoCschedCellConfigCnf(params);
}

void
NrMacMemberMacCschedSapUser::CschedUeConfigCnf(const struct CschedUeConfigCnfParameters& params)
{
    m_mac->DoCschedUeConfigCnf(params);
}

void
NrMacMemberMacCschedSapUser::CschedLcConfigCnf(const struct CschedLcConfigCnfParameters& params)
{
    m_mac->DoCschedLcConfigCnf(params);
}

void
NrMacMemberMacCschedSapUser::CschedLcReleaseCnf(const struct CschedLcReleaseCnfParameters& params)
{
    m_mac->DoCschedLcReleaseCnf(params);
}

void
NrMacMemberMacCschedSapUser::CschedUeReleaseCnf(const struct CschedUeReleaseCnfParameters& params)
{
    m_mac->DoCschedUeReleaseCnf(params);
}

void
NrMacMemberMacCschedSapUser::CschedUeConfigUpdateInd(
    const struct CschedUeConfigUpdateIndParameters& params)
{
    m_mac->DoCschedUeConfigUpdateInd(params);
}

void
NrMacMemberMacCschedSapUser::CschedCellConfigUpdateInd(
    const struct CschedCellConfigUpdateIndParameters& params)
{
    m_mac->DoCschedCellConfigUpdateInd(params);
}

TypeId
NrGnbMac::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrGnbMac")
            .SetParent<Object>()
            .AddConstructor<NrGnbMac>()
            .AddAttribute(
                "NumHarqProcess",
                "Number of concurrent stop-and-wait Hybrid ARQ processes per user",
                UintegerValue(16),
                MakeUintegerAccessor(&NrGnbMac::SetNumHarqProcess, &NrGnbMac::GetNumHarqProcess),
                MakeUintegerChecker<uint8_t>())
            .AddTraceSource("DlScheduling",
                            "Information regarding DL scheduling.",
                            MakeTraceSourceAccessor(&NrGnbMac::m_dlScheduling),
                            "ns3::NrGnbMac::DlSchedulingTracedCallback")
            .AddTraceSource("UlScheduling",
                            "Information regarding UL scheduling.",
                            MakeTraceSourceAccessor(&NrGnbMac::m_ulScheduling),
                            "ns3::NrGnbMac::UlSchedulingTracedCallback")
            .AddTraceSource("SrReq",
                            "Information regarding received scheduling request.",
                            MakeTraceSourceAccessor(&NrGnbMac::m_srCallback),
                            "ns3::NrGnbMac::SrTracedCallback")
            .AddTraceSource("GnbMacRxedCtrlMsgsTrace",
                            "Gnb MAC Rxed Control Messages Traces.",
                            MakeTraceSourceAccessor(&NrGnbMac::m_macRxedCtrlMsgsTrace),
                            "ns3::NrMacRxTrace::RxedGnbMacCtrlMsgsTracedCallback")
            .AddTraceSource("GnbMacTxedCtrlMsgsTrace",
                            "Gnb MAC Txed Control Messages Traces.",
                            MakeTraceSourceAccessor(&NrGnbMac::m_macTxedCtrlMsgsTrace),
                            "ns3::NrMacRxTrace::TxedGnbMacCtrlMsgsTracedCallback")
            .AddTraceSource("DlHarqFeedback",
                            "Harq feedback.",
                            MakeTraceSourceAccessor(&NrGnbMac::m_dlHarqFeedback),
                            "ns3::NrGnbMac::DlHarqFeedbackTracedCallback")
            .AddAttribute("NumberOfRaPreambles",
                          "How many random access preambles are available for the contention based "
                          "RACH process",
                          UintegerValue(52),
                          MakeUintegerAccessor(&NrGnbMac::SetNumberOfRaPreambles),
                          MakeUintegerChecker<uint8_t>(4, 64))
            .AddAttribute("PreambleTransMax",
                          "Maximum number of random access preamble transmissions",
                          UintegerValue(50),
                          MakeUintegerAccessor(&NrGnbMac::SetPreambleTransMax),
                          MakeUintegerChecker<uint8_t>(3, 200))
            .AddAttribute(
                "RaResponseWindowSize",
                "Length of the window for the reception of the random access response (RAR) in "
                "slots (NR TS 38.331 sl1..sl80).",
                UintegerValue(3),
                MakeUintegerAccessor(&NrGnbMac::SetRaResponseWindowSize),
                MakeUintegerChecker<uint8_t>(1, 80))
            .AddAttribute("ConnEstFailCount",
                          "How many time T300 timer can expire on the same cell",
                          UintegerValue(1),
                          MakeUintegerAccessor(&NrGnbMac::SetConnEstFailCount),
                          MakeUintegerChecker<uint8_t>(1, 4));
    return tid;
}

NrGnbMac::NrGnbMac()
    : Object()
{
    NS_LOG_FUNCTION(this);
    m_sharedUeTaMap = std::make_shared<UeTaMap>();
    m_cmacSapProvider = new NrGnbMacMemberGnbCmacSapProvider(this);
    m_macSapProvider = new GnbMacMemberNrMacSapProvider<NrGnbMac>(this);
    m_phySapUser = new NrMacGnbMemberPhySapUser(this);
    m_macSchedSapUser = new NrMacMemberMacSchedSapUser(this);
    m_macCschedSapUser = new NrMacMemberMacCschedSapUser(this);
    m_ccmMacSapProvider = new MemberNrCcmMacSapProvider<NrGnbMac>(this);
}

NrGnbMac::~NrGnbMac()
{
}

void
NrGnbMac::DoDispose()
{
    m_dlCqiReceived.clear();
    m_ulCqiReceived.clear();
    m_ulCeReceived.clear();
    m_msg3CrntiAliasMap.clear();
    m_miDlHarqProcessesPackets.clear();
    m_pendingHdFddTaCmds.clear();
    delete m_macSapProvider;
    delete m_cmacSapProvider;
    delete m_macSchedSapUser;
    delete m_macCschedSapUser;
    delete m_phySapUser;
    delete m_ccmMacSapProvider;
}

void
NrGnbMac::SetNumberOfRaPreambles(uint8_t numberOfRaPreambles)
{
    m_numberOfRaPreambles = numberOfRaPreambles;
}

void
NrGnbMac::SetPreambleTransMax(uint8_t preambleTransMax)
{
    m_preambleTransMax = preambleTransMax;
}

void
NrGnbMac::SetRaResponseWindowSize(uint8_t raResponseWindowSize)
{
    m_raResponseWindowSize = raResponseWindowSize;
}

uint8_t
NrGnbMac::GetRaResponseWindowSize() const
{
    return m_raResponseWindowSize;
}

void
NrGnbMac::SetConnEstFailCount(uint8_t connEstFailCount)
{
    m_connEstFailCount = connEstFailCount;
}

void
NrGnbMac::DispatchTimingAdvanceCommand(uint16_t rnti,
                                       uint8_t taCommand6Bit,
                                       const SfnSf* targetTxSfn)
{
    NS_LOG_FUNCTION(this << rnti << +taCommand6Bit);
    NS_ABORT_MSG_IF(!m_phySapProvider, "PHY SAP provider not set on NrGnbMac");
    const uint16_t muUl = m_phySapProvider->GetUlNumerology();
    if (muUl <= 6 && m_sharedUeTaMap)
    {
        const double stepSec = NrNtnTimingAdvance::GetTaCommandStepSec(static_cast<uint8_t>(muUl));
        const int32_t signedDelta = static_cast<int32_t>(taCommand6Bit & 0x3Fu) - 31;
        const double deltaSec = static_cast<double>(signedDelta) * stepSec;
        Time txTime = m_phySapProvider->GetNextCtrlMsgTxTime();
        if (targetTxSfn)
        {
            const Time slotPeriod = m_phySapProvider->GetSlotPeriod();
            if (!slotPeriod.IsZero())
            {
                txTime = std::max(Simulator::Now(), slotPeriod * targetTxSfn->Normalize());
            }
        }
        const Time dlCtrlDur = m_phySapProvider->GetDlCtrlDuration();
        Time txEndTime = txTime + dlCtrlDur;
        auto& entry = (*m_sharedUeTaMap)[rnti];
        if (!entry.pendingTaCommands.empty() && txTime < entry.pendingTaCommands.back().txTime)
        {
            txTime = entry.pendingTaCommands.back().txTime;
            txEndTime = std::max(txEndTime, entry.pendingTaCommands.back().txEndTime);
        }
        entry.closedLoopTotalSec += deltaSec;
        entry.closedLoopDeltaSec = entry.closedLoopTotalSec - entry.closedLoopAtReportSec;
        entry.pendingTaCommands.push_back({txTime, txEndTime, entry.closedLoopTotalSec});
    }
    Ptr<NrTaCommandMessage> msg = Create<NrTaCommandMessage>();
    msg->SetRnti(rnti);
    msg->SetTaCommand(taCommand6Bit);
    msg->SetSourceBwpArfcn(m_phySapProvider->GetArfcn());
    m_macTxedCtrlMsgsTrace(0, m_currentSlot, GetCellId(), rnti, GetBwpId(), msg);
    if (targetTxSfn)
    {
        m_phySapProvider->SendControlMessageForSlot(msg, *targetTxSfn);
    }
    else
    {
        m_phySapProvider->SendControlMessage(msg);
    }
}

void
NrGnbMac::FlushPendingHdFddTaCommands(const SfnSf& dlCtrlSfn)
{
    NS_LOG_FUNCTION(this << dlCtrlSfn);
    if (m_pendingHdFddTaCmds.empty() || !m_phySapProvider)
    {
        return;
    }
    const uint16_t muUl = m_phySapProvider->GetUlNumerology();
    const double stepSec =
        (muUl <= 6) ? NrNtnTimingAdvance::GetTaCommandStepSec(static_cast<uint8_t>(muUl)) : 0.0;
    std::unordered_set<uint16_t> blockedRntis;
    std::unordered_map<uint16_t, double> cumulativePosDeltaSec;
    std::deque<PendingTaCommand> remaining;
    while (!m_pendingHdFddTaCmds.empty())
    {
        const PendingTaCommand cmd = m_pendingHdFddTaCmds.front();
        m_pendingHdFddTaCmds.pop_front();
        if (blockedRntis.contains(cmd.rnti))
        {
            remaining.push_back(cmd);
            continue;
        }
        const int32_t signedDelta = static_cast<int32_t>(cmd.taCommand6Bit & 0x3Fu) - 31;
        const double deltaSec = static_cast<double>(signedDelta) * stepSec;
        const double candidatePosShiftSec =
            cumulativePosDeltaSec[cmd.rnti] + std::max(0.0, deltaSec);
        if (m_macSchedSapProvider &&
            !m_macSchedSapProvider->TryReserveHdFddDlCtrlSlot(cmd.rnti,
                                                              dlCtrlSfn,
                                                              candidatePosShiftSec))
        {
            blockedRntis.insert(cmd.rnti);
            remaining.push_back(cmd);
            continue;
        }
        cumulativePosDeltaSec[cmd.rnti] = candidatePosShiftSec;
        DispatchTimingAdvanceCommand(cmd.rnti, cmd.taCommand6Bit, &dlCtrlSfn);
    }
    m_pendingHdFddTaCmds = std::move(remaining);
}

void
NrGnbMac::SendTimingAdvanceCommand(uint16_t rnti, uint8_t taCommand6Bit)
{
    NS_LOG_FUNCTION(this << rnti << +taCommand6Bit);
    NS_ABORT_MSG_IF(!m_phySapProvider, "PHY SAP provider not set on NrGnbMac");
    if (m_macSchedSapProvider && m_macSchedSapProvider->IsUeHalfDuplexFdd(rnti) &&
        m_phySapProvider->HasDlSlot())
    {
        m_pendingHdFddTaCmds.push_back({rnti, taCommand6Bit});
        return;
    }
    DispatchTimingAdvanceCommand(rnti, taCommand6Bit, nullptr);
}

void
NrGnbMac::SetRarTaCommandCallback(RarTaCommandCallback cb)
{
    m_rarTaCommandCallback = cb;
}

void
NrGnbMac::SetFixedRarTaCommand(uint16_t ta12Bit, bool enable)
{
    m_fixedRarTaCommand = ta12Bit;
    m_hasFixedRarTaCommand = enable;
}

void
NrGnbMac::SetSharedUeTaMap(std::shared_ptr<UeTaMap> taMap)
{
    if (!taMap)
    {
        return;
    }
    if (m_sharedUeTaMap && m_sharedUeTaMap != taMap)
    {
        for (const auto& [rnti, entry] : *m_sharedUeTaMap)
        {
            taMap->try_emplace(rnti, entry);
        }
    }
    m_sharedUeTaMap = std::move(taMap);
}

std::shared_ptr<NrGnbMac::UeTaMap>
NrGnbMac::GetSharedUeTaMap() const
{
    return m_sharedUeTaMap;
}

Time
NrGnbMac::GetUeReportedTa(uint16_t rnti) const
{
    if (!m_sharedUeTaMap)
    {
        return Seconds(0);
    }
    auto it = m_sharedUeTaMap->find(rnti);
    if (it == m_sharedUeTaMap->end() || !it->second.hasReport)
    {
        return Seconds(0);
    }
    const auto& entry = it->second;
    const double curCommonSec =
        m_phySapProvider ? m_phySapProvider->GetCellCommonTa().GetSeconds()
                         : entry.taCommonAtReportSec;
    const double effSec = entry.reportedTa.GetSeconds() +
                          (curCommonSec - entry.taCommonAtReportSec) + entry.closedLoopDeltaSec;
    return Seconds(std::max(0.0, effSec));
}

bool
NrGnbMac::HasUeReportedTa(uint16_t rnti) const
{
    if (!m_sharedUeTaMap)
    {
        return false;
    }
    auto it = m_sharedUeTaMap->find(rnti);
    return it != m_sharedUeTaMap->end() && it->second.hasReport;
}

Time
NrGnbMac::GetEffectiveUeTimingAdvance(uint16_t rnti) const
{
    // Prefer over-the-air UE-reported TA (TS 38.321 Sec. 5.4.8 / 6.1.3.52) adjusted for
    // subsequent SIB19 common TA drift and gNB closed-loop RAR/MAC-CE commands.
    if (HasUeReportedTa(rnti))
    {
        return GetUeReportedTa(rnti);
    }

    // Prior to the UE's first NTN_TA_REPORT (initial RACH / Msg3), use gNB-local cell
    // reference TA plus authoritative gNB-commanded closed-loop N_TA (RAR overwrite / MAC CE).
    double totalSec =
        m_phySapProvider ? m_phySapProvider->GetUeTimingAdvance(rnti).GetSeconds() : 0.0;
    if (m_sharedUeTaMap)
    {
        if (auto it = m_sharedUeTaMap->find(rnti); it != m_sharedUeTaMap->end())
        {
            totalSec += it->second.closedLoopTotalSec;
        }
    }
    return Seconds(std::max(0.0, totalSec));
}

void
NrGnbMac::SetNumRbPerRbg(uint32_t rbgSize)
{
    NS_ABORT_MSG_IF(m_numRbPerRbg != 0, "This attribute can not be reconfigured");
    m_numRbPerRbg = rbgSize;
}

uint32_t
NrGnbMac::GetNumRbPerRbg() const
{
    return m_numRbPerRbg;
}

void
NrGnbMac::SetNumHarqProcess(uint8_t numHarqProcess)
{
    m_numHarqProcess = numHarqProcess;
}

/**
 * @return number of HARQ processes
 */
uint8_t
NrGnbMac::GetNumHarqProcess() const
{
    return m_numHarqProcess;
}

uint8_t
NrGnbMac::GetDlCtrlSyms() const
{
    return m_macSchedSapProvider ? m_macSchedSapProvider->GetDlCtrlSyms() : 0;
}

uint8_t
NrGnbMac::GetUlCtrlSyms() const
{
    return m_macSchedSapProvider ? m_macSchedSapProvider->GetUlCtrlSyms() : 0;
}

bool
NrGnbMac::IsHarqReTxEnable() const
{
    return m_macSchedSapProvider->IsHarqReTxEnable();
}

void
NrGnbMac::ReceiveRachPreamble(uint32_t raId)
{
    NS_LOG_FUNCTION(this);
    Ptr<NrRachPreambleMessage> rachMsg = Create<NrRachPreambleMessage>();
    rachMsg->SetSourceBwpArfcn(m_phySapProvider->GetArfcn());
    rachMsg->SetRapId(raId);
    m_macRxedCtrlMsgsTrace(0, m_currentSlot, GetCellId(), raId, GetBwpId(), rachMsg);

    ++m_receivedRachPreambleCount[raId];
}

NrMacSapProvider*
NrGnbMac::GetMacSapProvider()
{
    return m_macSapProvider;
}

NrGnbCmacSapProvider*
NrGnbMac::GetGnbCmacSapProvider()
{
    return m_cmacSapProvider;
}

void
NrGnbMac::SetGnbCmacSapUser(NrGnbCmacSapUser* s)
{
    m_cmacSapUser = s;
}

void
NrGnbMac::SetNrCcmMacSapUser(NrCcmMacSapUser* s)
{
    m_ccmMacSapUser = s;
}

NrCcmMacSapProvider*
NrGnbMac::GetNrCcmMacSapProvider()
{
    NS_LOG_FUNCTION(this);
    return m_ccmMacSapProvider;
}

void
NrGnbMac::SetCurrentSfn(const SfnSf& sfnSf)
{
    NS_LOG_FUNCTION(this);
    m_currentSlot = sfnSf;
    m_hasCurrentSlot = true;
}

void
NrGnbMac::DoSlotDlIndication(const SfnSf& sfnSf, LteNrTddSlotType type)
{
    NS_LOG_FUNCTION(this);
    NS_LOG_LOGIC("Perform things on DL, slot on the air: " << sfnSf);

    if (!m_pendingHdFddTaCmds.empty())
    {
        SfnSf dlCtrlSfn = sfnSf;
        if (m_phySapProvider)
        {
            const uint32_t k0 = m_phySapProvider->GetDlK0Delay(sfnSf);
            if (k0 > 0 && sfnSf.Normalize() >= k0)
            {
                const uint64_t ctrlIdx = sfnSf.Normalize() - k0;
                const uint8_t mu = sfnSf.GetNumerology();
                const uint64_t slotsPerSubframe = 1ULL << mu;
                const uint64_t slotsPerFrame = SfnSf::GetSubframesPerFrame() * slotsPerSubframe;
                dlCtrlSfn =
                    SfnSf(static_cast<uint32_t>(ctrlIdx / slotsPerFrame),
                          static_cast<uint8_t>((ctrlIdx % slotsPerFrame) / slotsPerSubframe),
                          static_cast<uint16_t>(ctrlIdx % slotsPerSubframe),
                          mu);
            }
        }
        FlushPendingHdFddTaCommands(dlCtrlSfn);
    }

    // --- DOWNLINK ---
    // Send Dl-CQI info to the scheduler    if(m_dlCqiReceived.size () > 0)
    {
        NrMacSchedSapProvider::SchedDlCqiInfoReqParameters dlCqiInfoReq;
        dlCqiInfoReq.m_sfnsf = sfnSf;

        // todo: find better way to clear pending CQI removed after user is removed from cell
        std::erase_if(m_dlCqiReceived, [this](auto& dlCqiInfo) {
            const auto disconnected = m_rlcAttached.find(dlCqiInfo.m_rnti) == m_rlcAttached.end();
            NS_LOG_INFO("Removed stale CQI feedback of RNTI "
                        << dlCqiInfo.m_rnti << "? " << (disconnected ? "Yes" : "No") << ".");
            return disconnected;
        });

        dlCqiInfoReq.m_cqiList.insert(dlCqiInfoReq.m_cqiList.begin(),
                                      m_dlCqiReceived.begin(),
                                      m_dlCqiReceived.end());
        m_dlCqiReceived.erase(m_dlCqiReceived.begin(), m_dlCqiReceived.end());

        m_macSchedSapProvider->SchedDlCqiInfoReq(dlCqiInfoReq);

        for (const auto& v : dlCqiInfoReq.m_cqiList)
        {
            Ptr<NrDlCqiMessage> msg = Create<NrDlCqiMessage>();
            msg->SetDlCqi(v);
            m_macRxedCtrlMsgsTrace(0, m_currentSlot, GetCellId(), v.m_rnti, GetBwpId(), msg);
        }
    }

    NrMacSchedSapProvider::SchedDlTriggerReqParameters dlParams;

    dlParams.m_slotType = type;
    dlParams.m_snfSf = sfnSf;

    // Forward DL HARQ feedbacks collected during last subframe TTI
    if (!m_dlHarqInfoReceived.empty())
    {
        dlParams.m_dlHarqInfoList = m_dlHarqInfoReceived;
        // empty local buffer
        m_dlHarqInfoReceived.clear();

        for (const auto& v : dlParams.m_dlHarqInfoList)
        {
            Ptr<NrDlHarqFeedbackMessage> msg = Create<NrDlHarqFeedbackMessage>();
            msg->SetDlHarqFeedback(v);
            m_macRxedCtrlMsgsTrace(0, m_currentSlot, GetCellId(), v.m_rnti, GetBwpId(), msg);
        }
    }

    if (m_phySapProvider && m_macCschedSapProvider)
    {
        for (const auto& ue : m_rlcAttached)
        {
            NrMacCschedSapProvider::CschedUeConfigReqParameters params{};
            params.m_rnti = ue.first;
            params.m_beamId = m_phySapProvider->GetBeamId(ue.first);
            params.m_transmissionMode = 0; // set to default value (SISO) for avoiding random
                                           // initialization (valgrind error)
            m_macCschedSapProvider->CschedUeConfigReq(params);
        }
    }

    m_macSchedSapProvider->SchedDlTriggerReq(dlParams);
}

void
NrGnbMac::ProcessRaPreambles(const SfnSf& sfnSf)
{
    NS_LOG_FUNCTION(this);

    // process received RACH preambles and notify the scheduler
    NrMacSchedSapProvider::SchedDlRachInfoReqParameters rachInfoReqParams;

    for (auto it = m_receivedRachPreambleCount.begin(); it != m_receivedRachPreambleCount.end();
         ++it)
    {
        NS_LOG_INFO(this << " preambleId " << static_cast<uint32_t>(it->first) << ": " << it->second
                         << " received");
        NS_ASSERT(it->second != 0);
        if (it->second > 1)
        {
            NS_LOG_INFO("preambleId " << static_cast<uint32_t>(it->first) << ": collision"
                                      << " at: " << Simulator::Now().As(Time::MS));
            // in case of collision we assume that no preamble is
            // successfully received, hence no RAR is sent
        }
        else
        {
            uint16_t rnti;
            auto jt = m_allocatedNcRaPreambleMap.find(it->first);
            if (jt != m_allocatedNcRaPreambleMap.end())
            {
                rnti = jt->second.rnti;
                NS_LOG_INFO("preambleId previously allocated for NC based RA, RNTI ="
                            << static_cast<uint32_t>(rnti) << ", sending RAR"
                            << " at: " << Simulator::Now().As(Time::MS));
            }
            else
            {
                rnti = m_cmacSapUser->AllocateTemporaryCellRnti();
                NS_LOG_INFO("preambleId " << static_cast<uint32_t>(it->first)
                                          << ": allocated T-C-RNTI " << static_cast<uint32_t>(rnti)
                                          << ", sending RAR "
                                          << " at: " << Simulator::Now().As(Time::MS));
            }

            NS_LOG_INFO("Informing MAC scheduler of the RACH preamble for "
                        << static_cast<uint16_t>(it->first) << " in slot " << sfnSf);
            nr::RachListElement_s rachLe;
            rachLe.m_rnti = rnti;
            rachLe.m_estimatedSize = 144; // to be confirmed
            rachInfoReqParams.m_rachList.push_back(rachLe);
            m_rapIdRntiMap[rnti] = it->first;
        }
    }

    m_receivedRachPreambleCount.clear();
    m_macSchedSapProvider->SchedDlRachInfoReq(rachInfoReqParams);
}

void
NrGnbMac::DoSlotUlIndication(const SfnSf& sfnSf, LteNrTddSlotType type)
{
    NS_LOG_FUNCTION(this);
    NS_LOG_LOGIC("Perform things on UL, slot on the air: " << sfnSf);

    if (!m_receivedRachPreambleCount.empty())
    {
        ProcessRaPreambles(sfnSf);
    }

    // --- UPLINK ---
    // Send UL-CQI info to the scheduler
    for (auto& i : m_ulCqiReceived)
    {
        // m_ulCqiReceived.at (i).m_sfnSf = ((0x3FF & frameNum) << 16) | ((0xFF & subframeNum) << 8)
        // | (0xFF & varTtiNum);
        m_macSchedSapProvider->SchedUlCqiInfoReq(i);
    }
    m_ulCqiReceived.clear();

    // Send SR info to the scheduler
    {
        NrMacSchedSapProvider::SchedUlSrInfoReqParameters params;
        params.m_snfSf = m_currentSlot;
        params.m_srList.insert(params.m_srList.begin(), m_srRntiList.begin(), m_srRntiList.end());
        m_srRntiList.clear();

        m_macSchedSapProvider->SchedUlSrInfoReq(params);

        for (const auto& v : params.m_srList)
        {
            Ptr<NrSRMessage> msg = Create<NrSRMessage>();
            msg->SetRNTI(v);
            m_macRxedCtrlMsgsTrace(0, m_currentSlot, GetCellId(), v, GetBwpId(), msg);
        }
    }

    // Send UL BSR reports to the scheduler
    if (!m_ulCeReceived.empty())
    {
        NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters ulMacReq;
        ulMacReq.m_sfnSf = sfnSf;
        ulMacReq.m_macCeList.insert(ulMacReq.m_macCeList.begin(),
                                    m_ulCeReceived.begin(),
                                    m_ulCeReceived.end());
        m_ulCeReceived.erase(m_ulCeReceived.begin(), m_ulCeReceived.end());
        m_macSchedSapProvider->SchedUlMacCtrlInfoReq(ulMacReq);

        for (const auto& v : ulMacReq.m_macCeList)
        {
            if (v.m_macCeType == MacCeElement::BSR)
            {
                Ptr<NrBsrMessage> msg = Create<NrBsrMessage>();
                msg->SetBsr(v);
                m_macRxedCtrlMsgsTrace(0, m_currentSlot, GetCellId(), v.m_rnti, GetBwpId(), msg);
            }
        }
    }

    NrMacSchedSapProvider::SchedUlTriggerReqParameters ulParams;

    ulParams.m_snfSf = sfnSf;
    ulParams.m_slotType = type;

    // Forward UL HARQ feebacks collected during last TTI
    if (!m_ulHarqInfoReceived.empty())
    {
        ulParams.m_ulHarqInfoList = m_ulHarqInfoReceived;
        // empty local buffer
        m_ulHarqInfoReceived.clear();
    }

    // Refresh each attached UE's beam before UL scheduling; on FDD UL-only BWPs,
    // DoSlotDlIndication() does not run to update m_beamId after RAR or mobility.
    if (m_phySapProvider && m_macCschedSapProvider)
    {
        for (const auto& ue : m_rlcAttached)
        {
            NrMacCschedSapProvider::CschedUeConfigReqParameters params{};
            params.m_rnti = ue.first;
            params.m_beamId = m_phySapProvider->GetBeamId(ue.first);
            params.m_transmissionMode = 0;
            m_macCschedSapProvider->CschedUeConfigReq(params);
        }
    }

    m_macSchedSapProvider->SchedUlTriggerReq(ulParams);
}

bool
NrGnbMac::DoRelocateUlSlotAllocation(const SfnSf& oldSfn, const SfnSf& newSfn, bool keepOldUlCtrl)
{
    NS_LOG_FUNCTION(this << oldSfn << newSfn << keepOldUlCtrl);
    if (!m_macSchedSapProvider)
    {
        return true;
    }
    return m_macSchedSapProvider->RelocateUlSlotAllocation(oldSfn, newSfn, keepOldUlCtrl);
}

void
NrGnbMac::SetForwardUpCallback(Callback<void, Ptr<Packet>> cb)
{
    m_forwardUpCallback = cb;
}

void
NrGnbMac::ReceiveBsrMessage(MacCeElement bsr)
{
    NS_LOG_FUNCTION(this);
    // in order to use existing SAP interfaces we need to convert MacCeElement to
    // nr::MacCeListElement_s

    nr::MacCeListElement_s mcle;
    mcle.m_rnti = bsr.m_rnti;
    mcle.m_macCeValue.m_bufferStatus = bsr.m_macCeValue.m_bufferStatus;
    mcle.m_macCeValue.m_crnti = bsr.m_macCeValue.m_crnti;
    mcle.m_macCeValue.m_phr = bsr.m_macCeValue.m_phr;
    mcle.m_macCeValue.m_bufferStatus = bsr.m_macCeValue.m_bufferStatus;

    if (bsr.m_macCeType == MacCeElement::BSR)
    {
        mcle.m_macCeType = nr::MacCeListElement_s::BSR;
    }
    else if (bsr.m_macCeType == MacCeElement::CRNTI)
    {
        mcle.m_macCeType = nr::MacCeListElement_s::CRNTI;
    }
    else if (bsr.m_macCeType == MacCeElement::PHR)
    {
        mcle.m_macCeType = nr::MacCeListElement_s::PHR;
    }

    m_ccmMacSapUser->UlReceiveMacCe(mcle, GetBwpId());
}

void
NrGnbMac::DoReportMacCeToScheduler(nr::MacCeListElement_s bsr)
{
    NS_LOG_FUNCTION(this);
    NS_LOG_DEBUG(this << " bsr Size " << (uint16_t)m_ulCeReceived.size());
    uint32_t size = 0;

    // send to NrCcmMacSapUser
    // convert nr::MacCeListElement_s to MacCeElement

    MacCeElement mce;
    mce.m_rnti = bsr.m_rnti;
    mce.m_macCeValue.m_bufferStatus = bsr.m_macCeValue.m_bufferStatus;
    mce.m_macCeValue.m_crnti = bsr.m_macCeValue.m_crnti;
    mce.m_macCeValue.m_phr = bsr.m_macCeValue.m_phr;
    mce.m_macCeValue.m_bufferStatus = bsr.m_macCeValue.m_bufferStatus;

    if (bsr.m_macCeType == nr::MacCeListElement_s::BSR)
    {
        mce.m_macCeType = MacCeElement::BSR;
    }
    else if (bsr.m_macCeType == nr::MacCeListElement_s::CRNTI)
    {
        mce.m_macCeType = MacCeElement::CRNTI;
    }
    else if (bsr.m_macCeType == nr::MacCeListElement_s::PHR)
    {
        mce.m_macCeType = MacCeElement::PHR;
    }

    for (const auto& v : bsr.m_macCeValue.m_bufferStatus)
    {
        size += v;
    }

    m_ulCeReceived.push_back(
        mce); // this to called when NrUlCcmSapProvider::ReportMacCeToScheduler is called
    NS_LOG_DEBUG(" Reported by UE " << static_cast<uint32_t>(bsr.m_rnti) << " size " << size
                                    << " bsr vectorize after push_back "
                                    << static_cast<uint32_t>(m_ulCeReceived.size()));
}

void
NrGnbMac::DoReportSrToScheduler(uint16_t rnti)
{
    NS_LOG_FUNCTION(this);
    auto it = std::find(m_srRntiList.begin(), m_srRntiList.end(), rnti);
    if (it == m_srRntiList.end())
    {
        m_srRntiList.push_back(rnti);
    }
    m_srCallback(GetBwpId(), rnti);
}

void
NrGnbMac::DoReceivePhyPdu(Ptr<Packet> p)
{
    NS_LOG_FUNCTION(this);

    NrRadioBearerTag tag;
    p->RemovePacketTag(tag);

    uint16_t rnti = tag.GetRnti();
    auto rntiIt = m_rlcAttached.find(rnti);

    if (rntiIt == m_rlcAttached.end())
    {
        NS_LOG_DEBUG("Could not find RNTI: " << rnti
                                             << ", probably a buffered PDU of disconnected UE");
        return;
    }

    // Try to peek whatever header; in the first byte there will be the LC ID.
    NrMacHeaderFsUl header;
    p->PeekHeader(header);

    // 3GPP TS 38.321 Sec. 5.1.4 / Sec. 5.1.5 / Sec. 6.1.3.2: a C-RNTI MAC CE (LCID 58) inside
    // Msg3 identifies the UE's active C-RNTI when Msg3 was scheduled under a Temporary C-RNTI.
    // Record the mapping so accompanying sub-PDUs (such as SHORT_BSR) are attributed to the
    // active C-RNTI context rather than the unattached INITIAL_RANDOM_ACCESS context.
    if (header.GetLcId() == NrMacHeaderFsUl::C_RNTI)
    {
        NrMacHeaderFsUl crntiHeader;
        p->RemoveHeader(crntiHeader);
        if (p->GetSize() < 2)
        {
            NS_LOG_WARN("Discarding truncated C-RNTI MAC CE from RNTI " << rnti);
            return;
        }
        uint8_t crntiBytes[2] = {0, 0};
        p->CopyData(crntiBytes, sizeof(crntiBytes));
        const uint16_t activeCrnti = static_cast<uint16_t>(
            (static_cast<uint16_t>(crntiBytes[0]) << 8) | static_cast<uint16_t>(crntiBytes[1]));
        if (activeCrnti != 0 && m_rlcAttached.find(activeCrnti) != m_rlcAttached.end())
        {
            NS_LOG_INFO("Received C-RNTI MAC CE on T-C-RNTI "
                        << rnti << " identifying active C-RNTI " << activeCrnti);
            m_msg3CrntiAliasMap[rnti] = activeCrnti;

            // 3GPP TS 38.321 Sec. 5.1.5: report C-RNTI MAC CE to the scheduler so it issues a
            // contention-resolution / bootstrap new-TX UL grant to activeCrnti even if Msg3
            // carried an all-zero BSR, post-deduction zero BSR, or could not fit SHORT_BSR.
            MacCeElement crntiCe;
            crntiCe.m_macCeType = MacCeElement::CRNTI;
            crntiCe.m_rnti = activeCrnti;
            crntiCe.m_macCeValue.m_crnti = activeCrnti;
            if (m_ccmMacSapUser)
            {
                ReceiveBsrMessage(crntiCe);
            }
            else
            {
                m_ulCeReceived.push_back(crntiCe);
            }

            if (rnti != activeCrnti && m_cmacSapUser)
            {
                m_cmacSapUser->NotifyTemporaryCellRntiResolved(rnti, activeCrnti);
            }
        }
        else
        {
            NS_LOG_WARN("Ignoring C-RNTI MAC CE on T-C-RNTI "
                        << rnti << " referencing unknown active C-RNTI " << activeCrnti);
        }
        return;
    }

    if (auto aliasIt = m_msg3CrntiAliasMap.find(rnti); aliasIt != m_msg3CrntiAliasMap.end())
    {
        auto activeIt = m_rlcAttached.find(aliasIt->second);
        if (activeIt != m_rlcAttached.end())
        {
            rnti = aliasIt->second;
            rntiIt = activeIt;
        }
        else
        {
            m_msg3CrntiAliasMap.erase(aliasIt);
        }
    }

    // Based on LC ID, we know if it is a CE or simply data.
    if (header.GetLcId() == NrMacHeaderFsUl::SHORT_BSR)
    {
        NrMacShortBsrCe bsrHeader;
        p->RemoveHeader(bsrHeader); // Really remove the header this time

        // Convert our custom header into the structure that the scheduler expects:
        MacCeElement bsr;

        bsr.m_macCeType = MacCeElement::BSR;
        bsr.m_rnti = rnti;
        bsr.m_macCeValue.m_bufferStatus.resize(4);
        bsr.m_macCeValue.m_bufferStatus[0] = bsrHeader.m_bufferSizeLevel_0;
        bsr.m_macCeValue.m_bufferStatus[1] = bsrHeader.m_bufferSizeLevel_1;
        bsr.m_macCeValue.m_bufferStatus[2] = bsrHeader.m_bufferSizeLevel_2;
        bsr.m_macCeValue.m_bufferStatus[3] = bsrHeader.m_bufferSizeLevel_3;

        ReceiveBsrMessage(bsr); // Here it will be converted again, but our job is done.
        return;
    }

    // Ok, we know it is data, so let's extract and pass to RLC.

    NrMacHeaderVs macHeader;
    p->RemoveHeader(macHeader);

    auto lcidIt = rntiIt->second.find(macHeader.GetLcId());
    if (lcidIt == rntiIt->second.end())
    {
        NS_LOG_DEBUG("Discarding PDU addressed to non-existent LCID " << macHeader.GetLcId());
        return;
    }

    NrMacSapUser::ReceivePduParameters rxParams;
    rxParams.p = p;
    rxParams.lcid = macHeader.GetLcId();
    rxParams.rnti = rnti;

    if (rxParams.p->GetSize())
    {
        (*lcidIt).second->ReceivePdu(rxParams);
    }
}

NrGnbPhySapUser*
NrGnbMac::GetPhySapUser()
{
    return m_phySapUser;
}

void
NrGnbMac::SetPhySapProvider(NrPhySapProvider* ptr)
{
    m_phySapProvider = ptr;
}

NrMacSchedSapUser*
NrGnbMac::GetNrMacSchedSapUser()
{
    return m_macSchedSapUser;
}

void
NrGnbMac::SetNrMacSchedSapProvider(NrMacSchedSapProvider* ptr)
{
    m_macSchedSapProvider = ptr;
}

NrMacCschedSapUser*
NrGnbMac::GetNrMacCschedSapUser()
{
    return m_macCschedSapUser;
}

void
NrGnbMac::SetNrMacCschedSapProvider(NrMacCschedSapProvider* ptr)
{
    m_macCschedSapProvider = ptr;
}

void
NrGnbMac::DoUlCqiReport(NrMacSchedSapProvider::SchedUlCqiInfoReqParameters ulcqi)
{
    if (ulcqi.m_ulCqi.m_type == UlCqiInfo::PUSCH)
    {
        NS_LOG_DEBUG(this << " gNB rxed an PUSCH UL-CQI");
    }
    else if (ulcqi.m_ulCqi.m_type == UlCqiInfo::SRS)
    {
        NS_LOG_DEBUG(this << " gNB rxed an SRS UL-CQI");
    }
    NS_LOG_INFO("*** UL CQI report SINR "
                << nr::FfConverter::fpS11dot3toDouble(ulcqi.m_ulCqi.m_sinr[0])
                << " slot: " << m_currentSlot);

    // NS_ASSERT (ulcqi.m_sfnSf.m_varTtiNum != 0); Now UL data can be the first TTI..
    m_ulCqiReceived.push_back(ulcqi);
}

void
NrGnbMac::DoReceiveControlMessage(Ptr<NrControlMessage> msg)
{
    NS_LOG_FUNCTION(this << msg);

    switch (msg->GetMessageType())
    {
    case (NrControlMessage::SR): {
        // Report it to the CCM. Then he will call the right MAC
        Ptr<NrSRMessage> sr = DynamicCast<NrSRMessage>(msg);
        m_ccmMacSapUser->UlReceiveSr(sr->GetRNTI(), GetBwpId());
        break;
    }
    case (NrControlMessage::DL_CQI): {
        Ptr<NrDlCqiMessage> cqi = DynamicCast<NrDlCqiMessage>(msg);
        DlCqiInfo cqiElement = cqi->GetDlCqi();
        NS_ASSERT(cqiElement.m_rnti != 0);
        m_dlCqiReceived.push_back(cqiElement);
        break;
    }
    case (NrControlMessage::DL_HARQ): {
        Ptr<NrDlHarqFeedbackMessage> dlharq = DynamicCast<NrDlHarqFeedbackMessage>(msg);
        DoDlHarqFeedback(dlharq->GetDlHarqFeedback());
        break;
    }
    case (NrControlMessage::NTN_TA_REPORT): {
        Ptr<NrNtnTaReportMessage> taReport = DynamicCast<NrNtnTaReportMessage>(msg);
        if (m_sharedUeTaMap)
        {
            const uint16_t rnti = taReport->GetRnti();
            const Time now = Simulator::Now();
            const Time reportedTa = taReport->GetReportedTa();
            const double curCommonSec =
                m_phySapProvider ? m_phySapProvider->GetCellCommonTa().GetSeconds() : 0.0;
            const double cellRefSec =
                m_phySapProvider ? m_phySapProvider->GetUeTimingAdvance(rnti).GetSeconds() : 0.0;
            Time ulCtrlDur = Time(0);
            if (m_phySapProvider && m_macSchedSapProvider)
            {
                const uint32_t symsPerSlot = m_phySapProvider->GetSymbolsPerSlot();
                const uint8_t ulCtrlSyms = GetUlCtrlSyms();
                if (symsPerSlot > 0 && ulCtrlSyms > 0 &&
                    !m_phySapProvider->GetSlotPeriod().IsZero())
                {
                    ulCtrlDur = (m_phySapProvider->GetSlotPeriod() / symsPerSlot) * ulCtrlSyms;
                }
            }
            auto& entry = (*m_sharedUeTaMap)[rnti];
            // Causally retire only commands whose DL CTRL end plus open-loop propagation RTT
            // (2*Tp, stripped of closed-loop N_TA) plus UL CTRL air duration could have been
            // reflected in this report (3GPP TS 38.213 Sec. 4.2).
            const bool hadPriorReport = entry.hasReport;
            const double priorOpenLoopRttSec =
                hadPriorReport
                    ? std::max(0.0,
                               entry.reportedTa.GetSeconds() - entry.closedLoopAtReportSec +
                                   (curCommonSec - entry.taCommonAtReportSec))
                    : 0.0;
            while (!entry.pendingTaCommands.empty())
            {
                const auto& cmd = entry.pendingTaCommands.front();
                const double openLoopRttSec =
                    hadPriorReport
                        ? priorOpenLoopRttSec
                        : std::max(
                              {0.0, cellRefSec, reportedTa.GetSeconds() - cmd.closedLoopAfterSec});
                const Time rawAckTime = cmd.txEndTime + Seconds(openLoopRttSec) + ulCtrlDur;
                const Time earliestAckTime =
                    (rawAckTime > NanoSeconds(2)) ? (rawAckTime - NanoSeconds(2)) : Time(0);
                if (now >= earliestAckTime)
                {
                    entry.closedLoopAtReportSec = cmd.closedLoopAfterSec;
                    entry.pendingTaCommands.pop_front();
                }
                else
                {
                    break;
                }
            }
            entry.hasReport = true;
            entry.reportedTa = reportedTa;
            entry.taCommonAtReportSec = curCommonSec;
            entry.closedLoopDeltaSec = entry.closedLoopTotalSec - entry.closedLoopAtReportSec;
        }
        NS_LOG_INFO("Received NTN TA Report from RNTI "
                    << taReport->GetRnti() << " TA=" << taReport->GetReportedTa().As(Time::MS));
        break;
    }
    default:
        NS_LOG_WARN("Control message not supported/expected " << msg->GetMessageType());
    }
}

void
NrGnbMac::DoUlHarqFeedback(const UlHarqInfo& params)
{
    NS_LOG_FUNCTION(this);
    m_ulHarqInfoReceived.push_back(params);
}

void
NrGnbMac::DoDlHarqFeedback(const DlHarqInfo& params)
{
    NS_LOG_FUNCTION(this);
    // Update HARQ buffer
    auto it = m_miDlHarqProcessesPackets.find(params.m_rnti);
    NS_ASSERT(it != m_miDlHarqProcessesPackets.end());

    auto& harqProc = (*it).second.at(params.m_harqProcessId);
    if (params.m_tbGenId != 0 && harqProc.m_tbGenId != 0 && params.m_tbGenId != harqProc.m_tbGenId)
    {
        NS_LOG_INFO("Ignoring stale DL HARQ feedback for UE RNTI "
                    << params.m_rnti << " HARQ Process ID "
                    << static_cast<uint16_t>(params.m_harqProcessId) << " (feedback tbGenId="
                    << params.m_tbGenId << " != active tbGenId=" << harqProc.m_tbGenId << ")");
        return;
    }

    if (params.m_harqStatus == DlHarqInfo::ACK)
    {
        // discard buffer
        Ptr<PacketBurst> emptyBuf = CreateObject<PacketBurst>();
        harqProc.m_pktBurst = emptyBuf;
        NS_LOG_DEBUG(this << " HARQ-ACK UE RNTI" << params.m_rnti << " HARQ Process ID "
                          << (uint16_t)params.m_harqProcessId);
    }
    else if (params.m_harqStatus == DlHarqInfo::NACK)
    {
        NS_LOG_DEBUG(this << " HARQ-NACK UE RNTI" << params.m_rnti << " HARQ Process ID "
                          << (uint16_t)params.m_harqProcessId);
    }
    else
    {
        NS_FATAL_ERROR(" HARQ functionality not implemented");
    }

    /* trace for HARQ feedback*/
    m_dlHarqFeedback(params);

    m_dlHarqInfoReceived.push_back(params);
}

void
NrGnbMac::DoTransmitBufferStatusReport(NrMacSapProvider::BufferStatusReportParameters params)
{
    NS_LOG_FUNCTION(this);
    NrMacSchedSapProvider::SchedDlRlcBufferReqParameters schedParams;
    schedParams.m_logicalChannelIdentity = params.lcid;
    schedParams.m_rlcRetransmissionHolDelay = params.retxQueueHolDelay;
    schedParams.m_rlcRetransmissionQueueSize = params.retxQueueSize;
    schedParams.m_rlcStatusPduSize = params.statusPduSize;
    schedParams.m_rlcTransmissionQueueHolDelay = params.txQueueHolDelay;
    schedParams.m_rlcTransmissionQueueSize = params.txQueueSize;
    schedParams.m_rnti = params.rnti;

    NS_LOG_INFO("Reporting RLC buffer status update to MAC Scheduler for RNTI="
                << params.rnti << ", LCID=" << (uint32_t)params.lcid << ", Transmission Queue Size="
                << params.txQueueSize << ", Transmission Queue HOL Delay=" << params.txQueueHolDelay
                << ", Retransmission Queue Size=" << params.retxQueueSize
                << ", Retransmission Queue HOL delay=" << params.retxQueueHolDelay
                << ", PDU Size=" << params.statusPduSize);

    m_macSchedSapProvider->SchedDlRlcBufferReq(schedParams);
}

// forwarded from NrMacSapProvider
void
NrGnbMac::DoTransmitPdu(NrMacSapProvider::TransmitPduParameters params)
{
    // TB UID passed back along with RLC data as HARQ process ID
    uint32_t tbMapKey = ((params.rnti & 0xFFFF) << 8) | (params.harqProcessId & 0xFF);
    auto harqIt = m_miDlHarqProcessesPackets.find(params.rnti);
    auto it = m_macPduMap.find(tbMapKey);

    if (it == m_macPduMap.end())
    {
        NS_FATAL_ERROR("No MAC PDU storage element found for this TB UID/RNTI");
    }

    NrMacHeaderVs header;
    header.SetLcId(params.lcid);
    header.SetSize(params.pdu->GetSize());

    params.pdu->AddHeader(header);

    NrRadioBearerTag bearerTag(params.rnti, params.lcid, 0);
    params.pdu->AddPacketTag(bearerTag);

    harqIt->second.at(params.harqProcessId).m_pktBurst->AddPacket(params.pdu);

    it->second.m_used += params.pdu->GetSize();
    NS_ASSERT_MSG(it->second.m_dci->m_tbSize >= it->second.m_used,
                  "DCI OF " << it->second.m_dci->m_tbSize << " total used " << it->second.m_used);

    NS_LOG_INFO("Sending MAC PDU to PHY Layer");
    m_phySapProvider->SendMacPdu(params.pdu,
                                 it->second.m_sfnSf,
                                 it->second.m_dci->m_symStart,
                                 params.rnti);
}

void
NrGnbMac::DoBuildRarList(SlotAllocInfo& slotAllocInfo)
{
    NS_LOG_FUNCTION(this);

    if (!HasMsg3Allocations(slotAllocInfo))
    {
        return;
    }

    for (const auto& varTti : slotAllocInfo.m_varTtiAllocInfo)
    {
        if (varTti.m_dci->m_type == DciInfoElementTdma::MSG3)
        {
            NrBuildRarListElement_s rarElement;
            rarElement.ulMsg3Dci = varTti.m_dci;
            // set RA preamble ID
            auto itRaPreambleId = m_rapIdRntiMap.find(rarElement.ulMsg3Dci->m_rnti);
            NS_ABORT_IF(itRaPreambleId == m_rapIdRntiMap.end());
            NS_LOG_INFO("In slot " << m_currentSlot
                                   << " gNB MAC pass to PHY the RAR message for RNTI "
                                   << rarElement.ulMsg3Dci->m_rnti << " RA preamble ID "
                                   << itRaPreambleId->second << " at:" << Simulator::Now());
            rarElement.raPreambleId = itRaPreambleId->second; //!< set RA preamble ID
            if (!m_rarTaCommandCallback.IsNull())
            {
                rarElement.timingAdvanceCommand =
                    m_rarTaCommandCallback(rarElement.ulMsg3Dci->m_rnti);
                rarElement.hasTimingAdvanceCommand = true;
            }
            else if (m_hasFixedRarTaCommand)
            {
                rarElement.timingAdvanceCommand = m_fixedRarTaCommand;
                rarElement.hasTimingAdvanceCommand = true;
            }
            if (rarElement.hasTimingAdvanceCommand && m_sharedUeTaMap)
            {
                const uint16_t muUl = m_phySapProvider ? m_phySapProvider->GetUlNumerology() : 0;
                if (muUl <= 6)
                {
                    const uint16_t taIndex = std::min<uint16_t>(
                        rarElement.timingAdvanceCommand,
                        NrNtnTimingAdvance::MAX_RAR_TA_COMMAND);
                    const double stepSec =
                        NrNtnTimingAdvance::GetTaCommandStepSec(static_cast<uint8_t>(muUl));
                    const double rarTaSec = static_cast<double>(taIndex) * stepSec;
                    Time txTime = m_phySapProvider ? m_phySapProvider->GetNextCtrlMsgTxTime()
                                                   : Simulator::Now();
                    const Time dlCtrlDur =
                        m_phySapProvider ? m_phySapProvider->GetDlCtrlDuration() : Time(0);
                    Time txEndTime = txTime + dlCtrlDur;
                    auto& entry = (*m_sharedUeTaMap)[rarElement.ulMsg3Dci->m_rnti];
                    if (!entry.pendingTaCommands.empty() &&
                        txTime < entry.pendingTaCommands.back().txTime)
                    {
                        txTime = entry.pendingTaCommands.back().txTime;
                        txEndTime = std::max(txEndTime, entry.pendingTaCommands.back().txEndTime);
                    }
                    entry.hasRarTa = true;
                    entry.rarTaSec = rarTaSec;
                    // Per TS 38.213 Sec. 4.2, ApplyRarTaCommand() overwrites N_TA = rarTaSec,
                    // wiping any prior RAR and MAC CE closed-loop TA deltas.
                    entry.closedLoopTotalSec = rarTaSec;
                    entry.closedLoopDeltaSec =
                        entry.closedLoopTotalSec - entry.closedLoopAtReportSec;
                    entry.pendingTaCommands.push_back(
                        {txTime, txEndTime, entry.closedLoopTotalSec});
                }
            }
            // K2 will be set by phy
            slotAllocInfo.m_buildRarList.push_back(rarElement);
            m_rapIdRntiMap.erase(itRaPreambleId);
        }
    }

    if (!slotAllocInfo.m_buildRarList.empty())
    {
        NS_LOG_DEBUG("Sending RAR message to UE.");
    }
    else
    {
        NS_LOG_DEBUG("No RAR messages to be sent.");
    }
}

void
NrGnbMac::DoNotifyRachExpired(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_rapIdRntiMap.erase(rnti);
}

bool
NrGnbMac::HasMsg3Allocations(const SlotAllocInfo& slotInfo)
{
    for (const auto& varTti : slotInfo.m_varTtiAllocInfo)
    {
        if (varTti.m_dci->m_type == DciInfoElementTdma::MSG3)
        {
            return true;
        }
    }
    return false;
}

void
NrGnbMac::DoSchedConfigIndication(NrMacSchedSapUser::SchedConfigIndParameters ind)
{
    NS_ASSERT(ind.m_sfnSf.GetNumerology() == m_currentSlot.GetNumerology());
    std::stable_sort(ind.m_slotAllocInfo.m_varTtiAllocInfo.begin(),
                     ind.m_slotAllocInfo.m_varTtiAllocInfo.end());

    if (ind.m_slotAllocInfo.ContainsDataAllocation())
    {
        NS_LOG_INFO("New scheduled allocation: " << ind.m_slotAllocInfo);
    }
    m_phySapProvider->SetSlotAllocInfo(ind.m_slotAllocInfo);

    for (auto& varTtiAllocInfo : ind.m_slotAllocInfo.m_varTtiAllocInfo)
    {
        if (varTtiAllocInfo.m_dci->m_type != DciInfoElementTdma::CTRL &&
            varTtiAllocInfo.m_dci->m_format == DciInfoElementTdma::DL)
        {
            uint16_t rnti = varTtiAllocInfo.m_dci->m_rnti;
            auto rntiIt = m_rlcAttached.find(rnti);
            NS_ABORT_MSG_IF(rntiIt == m_rlcAttached.end(),
                            "Scheduled UE " << rnti << " not attached");

            // Call RLC entities to generate RLC PDUs
            auto dciElem = varTtiAllocInfo.m_dci;
            uint8_t harqId = dciElem->m_harqProcess;

            if (ind.m_slotAllocInfo.ContainsDataAllocation())
            {
                NS_LOG_INFO("New scheduled data TX in DL for HARQ Process ID: "
                            << (uint32_t)harqId << ", Var. TTI from symbol "
                            << (uint32_t)varTtiAllocInfo.m_dci->m_symStart << " to "
                            << (uint32_t)varTtiAllocInfo.m_dci->m_symStart +
                                   (uint32_t)varTtiAllocInfo.m_dci->m_numSym
                            << ". "
                            << " TB of size " << varTtiAllocInfo.m_dci->m_tbSize << " with MCS "
                            << varTtiAllocInfo.m_dci->m_mcs);
            }

            // update Harq Processes
            if (dciElem->m_ndi == 1)
            {
                NS_ASSERT(dciElem->m_format == DciInfoElementTdma::DL);
                std::vector<RlcPduInfo>& rlcPduInfo = varTtiAllocInfo.m_rlcPduInfo;
                NS_ASSERT(!rlcPduInfo.empty());
                NrMacPduInfo macPduInfo(ind.m_sfnSf, dciElem);
                // insert into MAC PDU map
                uint32_t tbMapKey = ((rnti & 0xFFFF) << 8) | (harqId & 0xFF);
                std::pair<std::unordered_map<uint32_t, struct NrMacPduInfo>::iterator, bool>
                    mapRet = m_macPduMap.insert(
                        std::pair<uint32_t, struct NrMacPduInfo>(tbMapKey, macPduInfo));
                if (!mapRet.second)
                {
                    NS_FATAL_ERROR("MAC PDU map element exists");
                }

                // new data -> force emptying correspondent harq pkt buffer
                auto harqIt = m_miDlHarqProcessesPackets.find(rnti);
                NS_ASSERT(harqIt != m_miDlHarqProcessesPackets.end());
                Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
                harqIt->second.at(harqId).m_pktBurst = pb;
                harqIt->second.at(harqId).m_lcidList.clear();
                harqIt->second.at(harqId).m_tbGenId = dciElem->m_tbGenId;

                auto pduMapIt = mapRet.first;
                // for each LC j
                for (auto& j : rlcPduInfo)
                {
                    NS_ASSERT_MSG(rntiIt != m_rlcAttached.end(), "could not find RNTI" << rnti);
                    auto lcidIt = rntiIt->second.find(j.m_lcid);
                    NS_ASSERT_MSG(lcidIt != rntiIt->second.end(),
                                  "could not find LCID" << std::to_string(j.m_lcid));
                    NS_LOG_INFO("Notifying RLC of TX opportunity for HARQ Process ID "
                                << (unsigned int)harqId << " LC ID " << std::to_string(+j.m_lcid)
                                << (unsigned int)j.m_size);

                    (*lcidIt).second->NotifyTxOpportunity(
                        NrMacSapUser::TxOpportunityParameters((j.m_size),
                                                              0,
                                                              harqId,
                                                              GetBwpId(),
                                                              rnti,
                                                              j.m_lcid));
                    harqIt->second.at(harqId).m_lcidList.push_back(j.m_lcid);
                }

                m_macPduMap.erase(pduMapIt); // delete map entry
            }
            else
            {
                NS_LOG_INFO("DL retransmission");
                if (dciElem->m_tbSize > 0)
                {
                    auto it = m_miDlHarqProcessesPackets.find(rnti);
                    NS_ASSERT(it != m_miDlHarqProcessesPackets.end());
                    Ptr<PacketBurst> pb = it->second.at(harqId).m_pktBurst;
                    for (auto j = pb->Begin(); j != pb->End(); ++j)
                    {
                        Ptr<Packet> pkt = (*j)->Copy();
                        m_phySapProvider->SendMacPdu(pkt,
                                                     ind.m_sfnSf,
                                                     dciElem->m_symStart,
                                                     dciElem->m_rnti);
                    }
                }
            }

            NrSchedulingCallbackInfo traceInfo;
            traceInfo.m_frameNum = ind.m_sfnSf.GetFrame();
            traceInfo.m_subframeNum = ind.m_sfnSf.GetSubframe();
            traceInfo.m_slotNum = ind.m_sfnSf.GetSlot();
            traceInfo.m_symStart = dciElem->m_symStart;
            traceInfo.m_numSym = dciElem->m_numSym;
            traceInfo.m_tbSize = dciElem->m_tbSize;
            traceInfo.m_mcs = dciElem->m_mcs;
            traceInfo.m_rnti = dciElem->m_rnti;
            traceInfo.m_bwpId = GetBwpId();
            traceInfo.m_ndi = dciElem->m_ndi;
            traceInfo.m_rv = dciElem->m_rv;
            traceInfo.m_harqId = dciElem->m_harqProcess;
            m_dlScheduling(traceInfo);
        }
        else if (varTtiAllocInfo.m_dci->m_type != DciInfoElementTdma::CTRL &&
                 varTtiAllocInfo.m_dci->m_type != DciInfoElementTdma::SRS &&
                 varTtiAllocInfo.m_dci->m_format == DciInfoElementTdma::UL)
        {
            // UL scheduling info trace
            //  Call RLC entities to generate RLC PDUs
            auto dciElem = varTtiAllocInfo.m_dci;
            NrSchedulingCallbackInfo traceInfo;
            traceInfo.m_frameNum = ind.m_sfnSf.GetFrame();
            traceInfo.m_subframeNum = ind.m_sfnSf.GetSubframe();
            traceInfo.m_slotNum = ind.m_sfnSf.GetSlot();
            traceInfo.m_symStart = dciElem->m_symStart;
            traceInfo.m_numSym = dciElem->m_numSym;
            traceInfo.m_tbSize = dciElem->m_tbSize;
            traceInfo.m_mcs = dciElem->m_mcs;
            traceInfo.m_rnti = dciElem->m_rnti;
            traceInfo.m_bwpId = GetBwpId();
            traceInfo.m_ndi = dciElem->m_ndi;
            traceInfo.m_rv = dciElem->m_rv;
            traceInfo.m_harqId = dciElem->m_harqProcess;
            m_ulScheduling(traceInfo);
        }
    }
}

// ////////////////////////////////////////////
// CMAC SAP
// ////////////////////////////////////////////

void
NrGnbMac::DoConfigureMac(uint16_t ulBandwidth, uint16_t dlBandwidth)
{
    NS_LOG_FUNCTION(this);

    // The bandwidth arrived in Hz. We need to know it in number of RB, and then
    // consider how many RB are inside a single RBG.
    uint16_t bw_in_rb = m_phySapProvider->GetRbNum();
    uint8_t numRbsPerRbg = GetNumRbPerRbg();
    if (numRbsPerRbg == 0)
    {
        SetNumRbPerRbg(nr::NumRbsPerRbg(bw_in_rb));
        numRbsPerRbg = GetNumRbPerRbg();
    }
    // todo: Account for last RBG with less than numRbsPerRbg.
    // uint16_t bw_in_rbg = (bw_in_rb + numRbsPerRbg - 1) / numRbsPerRbg;
    // We cannot do that now because we do not handle bandwidths that are not aligned with the RBG
    // size elsewhere in the code. So we end up discarding the last RBs here.
    uint16_t bw_in_rbg = bw_in_rb / numRbsPerRbg;
    m_bandwidthInRbg = bw_in_rbg;

    NS_LOG_DEBUG("Mac configured. Attributes:"
                 << std::endl
                 << "\t NumRbPerRbg: " << m_numRbPerRbg << std::endl
                 << "\t HarqReTxEnabled: " << m_macSchedSapProvider->IsHarqReTxEnable() << std::endl
                 << "\t NumHarqProcess: " << +m_numHarqProcess << std::endl
                 << "Physical properties: " << std::endl
                 << "\t Bandwidth provided: " << ulBandwidth * 1000 * 100 << " Hz" << std::endl
                 << "\t that corresponds to " << bw_in_rbg << " RBG, as we have "
                 << m_phySapProvider->GetRbNum() << " RB and " << GetNumRbPerRbg()
                 << " RB per RBG");

    NrMacCschedSapProvider::CschedCellConfigReqParameters params;

    params.m_ulBandwidth = m_bandwidthInRbg;
    params.m_dlBandwidth = m_bandwidthInRbg;

    m_macCschedSapProvider->CschedCellConfigReq(params);
}

void
NrGnbMac::BeamChangeReport(BeamId beamId, uint16_t rnti)
{
    NS_LOG_FUNCTION(this << " beamId=" << beamId << " rnti=" << rnti);
    if (rnti == 0 || !m_macCschedSapProvider || m_rlcAttached.find(rnti) == m_rlcAttached.end())
    {
        return;
    }

    NrMacCschedSapProvider::CschedUeConfigReqParameters params{};
    params.m_rnti = rnti;
    params.m_beamId = beamId;
    params.m_transmissionMode =
        0; // set to default value (SISO) for avoiding random initialization (valgrind error)
    m_macCschedSapProvider->CschedUeConfigReq(params);
}

uint16_t
NrGnbMac::GetBwpId() const
{
    if (m_phySapProvider)
    {
        return m_phySapProvider->GetBwpId();
    }
    else
    {
        return UINT16_MAX;
    }
}

uint16_t
NrGnbMac::GetCellId() const
{
    if (m_phySapProvider)
    {
        return m_phySapProvider->GetCellId();
    }
    else
    {
        return UINT16_MAX;
    }
}

std::shared_ptr<DciInfoElementTdma>
NrGnbMac::GetDlCtrlDci() const
{
    NS_LOG_FUNCTION(this);

    auto bwInRbg = m_phySapProvider->GetRbNum() / GetNumRbPerRbg();
    NS_ASSERT(bwInRbg > 0);
    std::vector<bool> rbgBitmask(bwInRbg, true);

    return std::make_shared<DciInfoElementTdma>(0,
                                                m_macSchedSapProvider->GetDlCtrlSyms(),
                                                DciInfoElementTdma::DL,
                                                DciInfoElementTdma::CTRL,
                                                rbgBitmask);
}

std::shared_ptr<DciInfoElementTdma>
NrGnbMac::GetUlCtrlDci() const
{
    NS_LOG_FUNCTION(this);

    NS_ASSERT(m_bandwidthInRbg > 0);
    std::vector<bool> rbgBitmask(m_bandwidthInRbg, true);

    return std::make_shared<DciInfoElementTdma>(0,
                                                m_macSchedSapProvider->GetUlCtrlSyms(),
                                                DciInfoElementTdma::UL,
                                                DciInfoElementTdma::CTRL,
                                                rbgBitmask);
}

void
NrGnbMac::DoAddUe(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << " rnti=" << rnti);
    std::unordered_map<uint8_t, NrMacSapUser*> empty;
    std::pair<std::unordered_map<uint16_t, std::unordered_map<uint8_t, NrMacSapUser*>>::iterator,
              bool>
        ret = m_rlcAttached.insert(
            std::pair<uint16_t, std::unordered_map<uint8_t, NrMacSapUser*>>(rnti, empty));
    NS_ASSERT_MSG(ret.second, "element already present, RNTI already existed");
    m_msg3CrntiAliasMap.erase(rnti);

    NrMacCschedSapProvider::CschedUeConfigReqParameters params{};
    params.m_rnti = rnti;
    params.m_beamId = m_phySapProvider->GetBeamId(rnti);
    params.m_transmissionMode =
        0; // set to default value (SISO) for avoiding random initialization (valgrind error)
    m_macCschedSapProvider->CschedUeConfigReq(params);

    // Create DL transmission HARQ buffers
    NrDlHarqProcessesBuffer_t buf;
    uint16_t harqNum = GetNumHarqProcess();
    buf.resize(harqNum);
    for (uint16_t i = 0; i < harqNum; i++)
    {
        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        buf.at(i).m_pktBurst = pb;
    }
    m_miDlHarqProcessesPackets.insert(std::pair<uint16_t, NrDlHarqProcessesBuffer_t>(rnti, buf));
}

void
NrGnbMac::DoRemoveUe(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << " rnti=" << rnti);
    NrMacCschedSapProvider::CschedUeReleaseReqParameters params;
    params.m_rnti = rnti;
    m_macCschedSapProvider->CschedUeReleaseReq(params);
    m_miDlHarqProcessesPackets.erase(rnti);
    m_rlcAttached.erase(rnti);
    m_rapIdRntiMap.erase(rnti);
    m_msg3CrntiAliasMap.erase(rnti);
    std::erase_if(m_msg3CrntiAliasMap,
                  [rnti](const auto& entry) { return entry.second == rnti; });
    if (m_sharedUeTaMap)
    {
        m_sharedUeTaMap->erase(rnti);
    }
    std::erase_if(m_pendingHdFddTaCmds,
                  [rnti](const PendingTaCommand& cmd) { return cmd.rnti == rnti; });
    std::erase(m_srRntiList, rnti);
    std::erase_if(m_ulCeReceived,
                  [rnti](auto& macCeElement) { return macCeElement.m_rnti == rnti; });

    // remove unprocessed preamble received for RACH during handover
    auto jt = m_allocatedNcRaPreambleMap.begin();
    while (jt != m_allocatedNcRaPreambleMap.end())
    {
        if (jt->second.rnti == rnti)
        {
            auto it = m_receivedRachPreambleCount.find(jt->first);
            if (it != m_receivedRachPreambleCount.end())
            {
                m_receivedRachPreambleCount.erase(it->first);
            }
            jt = m_allocatedNcRaPreambleMap.erase(jt);
        }
        else
        {
            ++jt;
        }
    }
}

void
NrGnbMac::DoAddLc(NrGnbCmacSapProvider::LcInfo lcinfo, NrMacSapUser* msu)
{
    NS_LOG_FUNCTION(this);

    auto rntiIt = m_rlcAttached.find(lcinfo.rnti);
    NS_ASSERT_MSG(rntiIt != m_rlcAttached.end(), "RNTI not found");
    auto lcidIt = rntiIt->second.find(lcinfo.lcId);
    if (lcidIt == rntiIt->second.end())
    {
        rntiIt->second.insert(std::pair<uint8_t, NrMacSapUser*>(lcinfo.lcId, msu));
    }
    else
    {
        NS_LOG_ERROR("LC already exists");
    }

    struct NrMacCschedSapProvider::CschedLcConfigReqParameters params{};
    params.m_rnti = lcinfo.rnti;
    params.m_reconfigureFlag = false;

    struct nr::LogicalChannelConfigListElement_s lccle{};
    lccle.m_logicalChannelIdentity = lcinfo.lcId;
    lccle.m_logicalChannelGroup = lcinfo.lcGroup;
    lccle.m_direction = nr::LogicalChannelConfigListElement_s::DIR_BOTH;
    lccle.m_fiveQi = lcinfo.fiveQi;
    lccle.m_eRabMaximulBitrateUl = lcinfo.mbrUl;
    lccle.m_eRabMaximulBitrateDl = lcinfo.mbrDl;
    lccle.m_eRabGuaranteedBitrateUl = lcinfo.gbrUl;
    lccle.m_eRabGuaranteedBitrateDl = lcinfo.gbrDl;

    lccle.m_qosBearerType =
        static_cast<nr::LogicalChannelConfigListElement_s::QosBearerType_e>(lcinfo.resourceType);

    params.m_logicalChannelConfigList.push_back(lccle);

    m_macCschedSapProvider->CschedLcConfigReq(params);
}

void
NrGnbMac::DoReconfigureLc(NrGnbCmacSapProvider::LcInfo lcinfo)
{
    NS_FATAL_ERROR("not implemented");
}

void
NrGnbMac::DoReleaseLc(uint16_t rnti, uint8_t lcid)
{
    // Find user based on rnti and then erase lcid stored against the same
    auto rntiIt = m_rlcAttached.find(rnti);
    rntiIt->second.erase(lcid);

    struct NrMacCschedSapProvider::CschedLcReleaseReqParameters params;
    params.m_rnti = rnti;
    params.m_logicalChannelIdentity.push_back(lcid);
    m_macCschedSapProvider->CschedLcReleaseReq(params);
}

void
NrGnbMac::UeUpdateConfigurationReq(NrGnbCmacSapProvider::UeConfig params)
{
    NS_LOG_FUNCTION(this);
    // propagates to scheduler
    NrMacCschedSapProvider::CschedUeConfigReqParameters req{};
    req.m_rnti = params.m_rnti;
    req.m_transmissionMode = params.m_transmissionMode;
    req.m_beamId = m_phySapProvider->GetBeamId(params.m_rnti);
    req.m_reconfigureFlag = true;
    m_macCschedSapProvider->CschedUeConfigReq(req);

    // Register the UE with the gNB MAC if not already registered.
    // This is essential for the gNB MAC to be able to deliver Msg3
    // (RRC Connection Request) to the correct RLC instance.
    if (m_rlcAttached.find(params.m_rnti) == m_rlcAttached.end())
    {
        DoAddUe(params.m_rnti);
    }
}

NrGnbCmacSapProvider::RachConfig
NrGnbMac::DoGetRachConfig()
{
    NS_LOG_FUNCTION(this);
    struct NrGnbCmacSapProvider::RachConfig rc;
    rc.numberOfRaPreambles = m_numberOfRaPreambles;
    rc.preambleTransMax = m_preambleTransMax;
    rc.raResponseWindowSize = m_raResponseWindowSize;
    rc.connEstFailCount = m_connEstFailCount;
    return rc;
}

NrGnbCmacSapProvider::AllocateNcRaPreambleReturnValue
NrGnbMac::DoAllocateNcRaPreamble(uint16_t rnti)
{
    bool found = false;
    uint8_t preambleId;
    for (preambleId = m_numberOfRaPreambles; preambleId < 64; ++preambleId)
    {
        auto it = m_allocatedNcRaPreambleMap.find(preambleId);
        /**
         * Allocate preamble only if its free. The non-contention preamble
         * assigned to UE during handover or PDCCH order is valid only until the
         * time duration of the “expiryTime” of the preamble is reached. This
         * timer value is only maintained at the gNB and the UE has no way of
         * knowing if this timer has expired. If the UE tries to send the preamble
         * again after the expiryTime and the preamble is re-assigned to another
         * UE, it results in errors. This has been solved by re-assigning the
         * preamble to another UE only if it is not being used (An UE can be using
         * the preamble even after the expiryTime duration).
         */
        const bool isFree =
            (it == m_allocatedNcRaPreambleMap.end()) ||
            m_cmacSapUser->IsRandomAccessCompleted(it->second.rnti);
        if (isFree)
        {
            found = true;
            NcRaPreambleInfo preambleInfo;
            uint32_t expiryIntervalMs =
                (uint32_t)m_preambleTransMax * ((uint32_t)m_raResponseWindowSize + 5);

            preambleInfo.expiryTime = Simulator::Now() + MilliSeconds(expiryIntervalMs);
            preambleInfo.rnti = rnti;
            NS_LOG_INFO("allocated preamble for NC based RA: preamble "
                        << preambleId << ", RNTI " << preambleInfo.rnti << ", exiryTime "
                        << preambleInfo.expiryTime);
            m_allocatedNcRaPreambleMap[preambleId] =
                preambleInfo; // create if not exist, update otherwise
            break;
        }
    }
    NrGnbCmacSapProvider::AllocateNcRaPreambleReturnValue ret;
    if (found)
    {
        ret.valid = true;
        ret.raPreambleId = preambleId;
        ret.raPrachMaskIndex = 0;
    }
    else
    {
        ret.valid = false;
        ret.raPreambleId = 0;
        ret.raPrachMaskIndex = 0;
    }
    return ret;
}

// ////////////////////////////////////////////
// CSCHED SAP
// ////////////////////////////////////////////

void
NrGnbMac::DoCschedCellConfigCnf(NrMacCschedSapUser::CschedCellConfigCnfParameters params)
{
    NS_LOG_FUNCTION(this);
}

void
NrGnbMac::DoCschedUeConfigCnf(NrMacCschedSapUser::CschedUeConfigCnfParameters params)
{
    NS_LOG_FUNCTION(this);
}

void
NrGnbMac::DoCschedLcConfigCnf(NrMacCschedSapUser::CschedLcConfigCnfParameters params)
{
    NS_LOG_FUNCTION(this);
    // Call the CSCHED primitive
    // m_cschedSap->LcConfigCompleted();
}

void
NrGnbMac::DoCschedLcReleaseCnf(NrMacCschedSapUser::CschedLcReleaseCnfParameters params)
{
    NS_LOG_FUNCTION(this);
}

void
NrGnbMac::DoCschedUeReleaseCnf(NrMacCschedSapUser::CschedUeReleaseCnfParameters params)
{
    NS_LOG_FUNCTION(this);
}

void
NrGnbMac::DoCschedUeConfigUpdateInd(NrMacCschedSapUser::CschedUeConfigUpdateIndParameters params)
{
    NS_LOG_FUNCTION(this);
    // propagates to RRC
    NrGnbCmacSapUser::UeConfig ueConfigUpdate;
    ueConfigUpdate.m_rnti = params.m_rnti;
    ueConfigUpdate.m_transmissionMode = params.m_transmissionMode;
    m_cmacSapUser->RrcConfigurationUpdateInd(ueConfigUpdate);
}

void
NrGnbMac::DoCschedCellConfigUpdateInd(
    NrMacCschedSapUser::CschedCellConfigUpdateIndParameters params)
{
    NS_LOG_FUNCTION(this);
}

} // namespace ns3
