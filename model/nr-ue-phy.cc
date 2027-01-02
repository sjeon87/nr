// Copyright (c) 2011 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
// Copyright (c) 2015 NYU WIRELESS, Tandon School of Engineering, New York University
// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#define NS_LOG_APPEND_CONTEXT                                                                      \
    do                                                                                             \
    {                                                                                              \
        std::clog << " [ CellId " << GetCellId() << ", bwpId " << GetBwpId() << "] ";              \
    } while (false);

#include "nr-ue-phy.h"

#include "beam-manager.h"
#include "bwp-manager-ue.h"
#include "nr-ch-access-manager.h"
#include "nr-radio-bearer-tag.h"
#include "nr-ue-net-device.h"
#include "nr-ue-power-control.h"
#include "ntn/nr-ntn-timing-advance.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/log.h"
#include "ns3/node.h"
#include "ns3/pointer.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <cfloat>

namespace ns3
{

namespace
{

/**
 * Construct an SfnSf from a normalized non-negative slot index and numerology.
 *
 * @param slotIndex Normalized slot index (>= 0).
 * @param numerology NR subcarrier spacing numerology.
 * @return Constructed SfnSf.
 */
SfnSf
SfnSfFromIndex(uint64_t slotIndex, uint8_t numerology)
{
    const uint64_t slotsPerSubframe = 1ULL << numerology;
    const uint64_t slotsPerFrame = SfnSf::GetSubframesPerFrame() * slotsPerSubframe;
    const uint32_t frameNum = static_cast<uint32_t>(slotIndex / slotsPerFrame);
    const uint64_t rem = slotIndex % slotsPerFrame;
    const uint8_t sfNum = static_cast<uint8_t>(rem / slotsPerSubframe);
    const uint8_t slotNum = static_cast<uint8_t>(rem % slotsPerSubframe);
    return SfnSf(frameNum, sfNum, slotNum, numerology);
}

} // namespace

const Time NR_DEFAULT_PMI_INTERVAL_WB{MilliSeconds(10)}; // Wideband PMI update interval
const Time NR_DEFAULT_PMI_INTERVAL_SB{MilliSeconds(2)};  // Subband PMI update interval

NS_LOG_COMPONENT_DEFINE("NrUePhy");
NS_OBJECT_ENSURE_REGISTERED(NrUePhy);

NrUePhy::NrUePhy()
{
    NS_LOG_FUNCTION(this);
    m_wbCqiLast = Simulator::Now();
    m_hdFddRfState = std::make_shared<HdFddUeRfState>();
    m_ueCphySapProvider = new MemberNrUeCphySapProvider<NrUePhy>(this);
    m_powerControl = CreateObject<NrUePowerControl>(this);
    m_isConnected = false;
    Simulator::Schedule(m_ueMeasurementsFilterPeriod, &NrUePhy::ReportUeMeasurements, this);
}

NrUePhy::~NrUePhy()
{
    NS_LOG_FUNCTION(this);
}

void
NrUePhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_startSlotEvent.Cancel();
    m_startVarTtiEvent.Cancel();
    m_endVarTtiEvent.Cancel();
    m_lbtEvent.Cancel();
    m_sendDataChannelsEvent.Cancel();
    delete m_ueCphySapProvider;
    if (m_powerControl)
    {
        m_powerControl->Dispose();
        m_powerControl = nullptr;
    }
    if (m_cam)
    {
        m_cam->Dispose();
        m_cam = nullptr;
    }
    NrPhy::DoDispose();
}

TypeId
NrUePhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrUePhy")
            .SetParent<NrPhy>()
            .AddConstructor<NrUePhy>()
            .AddAttribute("TxPower",
                          "Transmission power in dBm",
                          DoubleValue(2.0),
                          MakeDoubleAccessor(&NrUePhy::m_txPower),
                          MakeDoubleChecker<double>())
            .AddAttribute(
                "NoiseFigure",
                "Loss (dB) in the Signal-to-Noise-Ratio due to non-idealities in the receiver."
                " According to Wikipedia (http://en.wikipedia.org/wiki/Noise_figure), this is "
                "\"the difference in decibels (dB) between"
                " the noise output of the actual receiver to the noise output of an "
                " ideal receiver with the same overall gain and bandwidth when the receivers "
                " are connected to sources at the standard noise temperature T0.\" "
                "In this model, we consider T0 = 290K.",
                DoubleValue(5.0), // nr code from NYU and UniPd assumed in the code the value of
                                  // 5dB, that is why we configure the default value to that
                MakeDoubleAccessor(&NrPhy::SetNoiseFigure, &NrPhy::GetNoiseFigure),
                MakeDoubleChecker<double>())
            .AddAttribute(
                "PowerAllocationType",
                "Defines the type of the power allocation. Currently are supported "
                "two types: \"UniformPowerAllocBw\", which is a uniform power allocation over all "
                "bandwidth (over all RBs), and \"UniformPowerAllocBw\", which is a uniform "
                "power allocation over used (active) RBs. By default is set a uniform power "
                "allocation over used RBs .",
                EnumValue(NrSpectrumValueHelper::UNIFORM_POWER_ALLOCATION_USED),
                MakeEnumAccessor<NrSpectrumValueHelper::PowerAllocationType>(
                    &NrPhy::SetPowerAllocationType,
                    &NrPhy::GetPowerAllocationType),
                MakeEnumChecker(NrSpectrumValueHelper::UNIFORM_POWER_ALLOCATION_BW,
                                "UniformPowerAllocBw",
                                NrSpectrumValueHelper::UNIFORM_POWER_ALLOCATION_USED,
                                "UniformPowerAllocUsed"))
            .AddAttribute("SpectrumPhy",
                          "The SpectrumPhy associated to this NrPhy",
                          TypeId::ATTR_GET,
                          PointerValue(),
                          MakePointerAccessor(&NrPhy::GetSpectrumPhy),
                          MakePointerChecker<NrSpectrumPhy>())
            .AddAttribute("LBTThresholdForCtrl",
                          "After a DL/UL transmission, if we have less than this value to send the "
                          "UL CTRL, we consider the channel as granted",
                          TimeValue(MicroSeconds(25)),
                          MakeTimeAccessor(&NrUePhy::m_lbtThresholdForCtrl),
                          MakeTimeChecker())
            .AddAttribute("TbDecodeLatency",
                          "Transport block decode latency",
                          TimeValue(MicroSeconds(100)),
                          MakeTimeAccessor(&NrPhy::SetTbDecodeLatency, &NrPhy::GetTbDecodeLatency),
                          MakeTimeChecker())
            .AddAttribute("EnableUplinkPowerControl",
                          "If true, Uplink Power Control will be enabled.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrUePhy::SetEnableUplinkPowerControl),
                          MakeBooleanChecker())
            .AddAttribute("WbPmiUpdateInterval",
                          "Wideband PMI update interval",
                          TimeValue(NR_DEFAULT_PMI_INTERVAL_WB),
                          MakeTimeAccessor(&NrUePhy::m_wbPmiUpdateInterval),
                          MakeTimeChecker())
            .AddAttribute("SbPmiUpdateInterval",
                          "Subband PMI update interval",
                          TimeValue(NR_DEFAULT_PMI_INTERVAL_SB),
                          MakeTimeAccessor(&NrUePhy::m_sbPmiUpdateInterval),
                          MakeTimeChecker())
            .AddAttribute("AlphaCovMat",
                          "The alpha parameter for the calculation of the interference covariance "
                          "matrix moving average",
                          DoubleValue(1),
                          MakeDoubleAccessor(&NrUePhy::SetAlphaCovMat, &NrUePhy::GetAlphaCovMat),
                          MakeDoubleChecker<double>(0.0, 1))
            .AddAttribute(
                "CsiImDuration",
                "CSI-IM duration in the number of OFDM symbols",
                UintegerValue(1),
                MakeUintegerAccessor(&NrUePhy::SetCsiImDuration, &NrUePhy::GetCsiImDuration),
                MakeUintegerChecker<uint8_t>(1, 12))
            // The reported value is NrUePhy::ComputeAvgSinr(): a linear SINR (apply 10*log10() for
            // dB) averaged over the RBs of the received PDSCH. Fired only in SISO CQI feedback
            // configurations (CsiFeedbackFlags = CQI_PDSCH_SISO, or a channel without a
            // phased-array loss model): the value is the per-RB C/(I+N) computed by NrInterference
            // (noise included), emitted at the end of each PDSCH data reception, and feeds the SISO
            // wideband CQI. MIMO CSI feedback configurations do not fire this trace; see
            // CqiFeedbackTrace.
            .AddTraceSource("DlDataSinr",
                            "Effective DL data SINR used for CQI/CSI feedback, reported as a "
                            "linear ratio (not dB) averaged over the allocated RBs.",
                            MakeTraceSourceAccessor(&NrUePhy::m_dlDataSinrTrace),
                            "ns3::NrUePhy::DlDataSinrTracedCallback")
            .AddTraceSource("DlCtrlSinr",
                            "Report the SINR computed for DL CTRL",
                            MakeTraceSourceAccessor(&NrUePhy::m_dlCtrlSinrTrace),
                            "ns3::NrUePhy::DlCtrlSinrTracedCallback")
            .AddAttribute("UeMeasurementsFilterPeriod",
                          "Time period for reporting UE measurements, i.e., the"
                          "length of layer-1 filtering.",
                          TimeValue(MilliSeconds(200)),
                          MakeTimeAccessor(&NrUePhy::m_ueMeasurementsFilterPeriod),
                          MakeTimeChecker())
            .AddTraceSource("ReportUplinkTbSize",
                            "Report allocated uplink TB size for trace.",
                            MakeTraceSourceAccessor(&NrUePhy::m_reportUlTbSize),
                            "ns3::UlTbSize::TracedCallback")
            .AddTraceSource("ReportDownlinkTbSize",
                            "Report allocated downlink TB size for trace.",
                            MakeTraceSourceAccessor(&NrUePhy::m_reportDlTbSize),
                            "ns3::DlTbSize::TracedCallback")
            .AddTraceSource("ReportRsrp",
                            "RSRP statistics.",
                            MakeTraceSourceAccessor(&NrUePhy::m_reportRsrpTrace),
                            "ns3::CurrentRsrp::TracedCallback")
            .AddTraceSource("UePhyRxedCtrlMsgsTrace",
                            "Ue PHY Control Messages Traces.",
                            MakeTraceSourceAccessor(&NrUePhy::m_phyRxedCtrlMsgsTrace),
                            "ns3::NrPhyRxTrace::RxedUePhyCtrlMsgsTracedCallback")
            .AddTraceSource("UePhyTxedCtrlMsgsTrace",
                            "Ue PHY Control Messages Traces.",
                            MakeTraceSourceAccessor(&NrUePhy::m_phyTxedCtrlMsgsTrace),
                            "ns3::NrPhyRxTrace::TxedUePhyCtrlMsgsTracedCallback")
            .AddTraceSource("UePhyRxedDlDciTrace",
                            "Ue PHY DL DCI Traces.",
                            MakeTraceSourceAccessor(&NrUePhy::m_phyUeRxedDlDciTrace),
                            "ns3::NrPhyRxTrace::RxedUePhyDlDciTracedCallback")
            .AddTraceSource("UePhyTxedHarqFeedbackTrace",
                            "Ue PHY DL HARQ Feedback Traces.",
                            MakeTraceSourceAccessor(&NrUePhy::m_phyUeTxedHarqFeedbackTrace),
                            "ns3::NrPhyRxTrace::TxedUePhyHarqFeedbackTracedCallback")
            .AddTraceSource("ReportPowerSpectralDensity",
                            "Power Spectral Density data.",
                            MakeTraceSourceAccessor(&NrUePhy::m_reportPowerSpectralDensity),
                            "ns3::NrUePhy::PowerSpectralDensityTracedCallback")
            .AddTraceSource("CqiFeedbackTrace",
                            "Mimo CQI feedback traces containing RNTI, WB CQI, MCS, and RI ",
                            MakeTraceSourceAccessor(&NrUePhy::m_cqiFeedbackTrace),
                            "ns3::NrUePhy::CqiFeedbackTracedCallback")
            .AddTraceSource("ReportUeMeasurements",
                            "Report UE measurements RSRP (dBm) and RSRQ (dB).",
                            MakeTraceSourceAccessor(&NrUePhy::m_reportUeMeasurements),
                            "ns3::NrUePhy::RsrpRsrqTracedCallback")
            .AddAttribute("Qout",
                          "corresponds to 10% block error rate of a hypothetical PDCCH transmission"
                          "taking into account the PCFICH errors with transmission parameters."
                          "see 3GPP TS 36.213 4.2.1 and TS 36.133 7.6",
                          DoubleValue(-5),
                          MakeDoubleAccessor(&NrUePhy::m_qOut),
                          MakeDoubleChecker<double>())
            .AddAttribute("Qin",
                          "corresponds to 2% block error rate of a hypothetical PDCCH transmission"
                          "taking into account the PCFICH errors with transmission parameters."
                          "see 3GPP TS 36.213 4.2.1 and TS 36.133 7.6",
                          DoubleValue(-3.9),
                          MakeDoubleAccessor(&NrUePhy::m_qIn),
                          MakeDoubleChecker<double>())
            .AddAttribute(
                "NumQoutEvalSf",
                "This specifies the total number of consecutive subframes"
                "which corresponds to the Qout evaluation period",
                UintegerValue(200), // see 3GPP 3GPP TS 36.133 7.6.2.1
                MakeUintegerAccessor(&NrUePhy::SetNumQoutEvalSf, &NrUePhy::GetNumQoutEvalSf),
                MakeUintegerChecker<uint16_t>())
            .AddAttribute(
                "NumQinEvalSf",
                "This specifies the total number of consecutive subframes"
                "which corresponds to the Qin evaluation period",
                UintegerValue(100), // see 3GPP 3GPP TS 36.133 7.6.2.1
                MakeUintegerAccessor(&NrUePhy::SetNumQinEvalSf, &NrUePhy::GetNumQinEvalSf),
                MakeUintegerChecker<uint16_t>())
            .AddAttribute("EnableRlfDetection",
                          "If true, RLF detection will be enabled.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NrUePhy::m_enableRlfDetection),
                          MakeBooleanChecker())
            .AddAttribute("HalfDuplexFdd",
                          "If true, enforce Half-Duplex FDD (HD-FDD) RF mutual exclusion and "
                          "switching guard across paired DL and UL BWPs (TS 38.213 Sec. 11.1).",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrUePhy::SetHalfDuplexFdd,
                                              &NrUePhy::IsHalfDuplexFdd),
                          MakeBooleanChecker())
            .AddAttribute("HdFddSwitchGuard",
                          "UE-side Rx<->Tx RF switching guard duration for Half-Duplex FDD.",
                          TimeValue(MicroSeconds(25)),
                          MakeTimeAccessor(&NrUePhy::SetHdFddSwitchGuard,
                                           &NrUePhy::GetHdFddSwitchGuard),
                          MakeTimeChecker(Time(0)))
            .AddAttribute("NtnTaReportPeriod",
                          "Periodic interval for automatic 3GPP Rel-17 NTN TA reporting "
                          "(TS 38.321 Sec. 5.4.8; Time(0) disables periodic reports).",
                          TimeValue(MilliSeconds(100)),
                          MakeTimeAccessor(&NrUePhy::m_ntnTaReportPeriod),
                          MakeTimeChecker(Time(0)))
            .AddAttribute("NtnTaReportThreshold",
                          "TA drift threshold triggering an immediate 3GPP Rel-17 NTN TA report.",
                          TimeValue(MicroSeconds(1)),
                          MakeTimeAccessor(&NrUePhy::m_ntnTaReportThreshold),
                          MakeTimeChecker(Time(0)));
    return tid;
}

void
NrUePhy::ChannelAccessGranted([[maybe_unused]] const Time& time)
{
    NS_LOG_FUNCTION(this);
    // That will be granted only till the end of the slot
    m_channelStatus = GRANTED;
}

void
NrUePhy::ChannelAccessDenied()
{
    NS_LOG_FUNCTION(this);
    m_channelStatus = NONE;
}

void
NrUePhy::SetUeCphySapUser(NrUeCphySapUser* s)
{
    NS_LOG_FUNCTION(this);
    m_ueCphySapUser = s;
}

NrUeCphySapProvider*
NrUePhy::GetUeCphySapProvider()
{
    NS_LOG_FUNCTION(this);
    return (m_ueCphySapProvider);
}

void
NrUePhy::SetEnableUplinkPowerControl(bool enable)
{
    m_enableUplinkPowerControl = enable;
}

void
NrUePhy::SetAlphaCovMat(double alpha)
{
    m_alphaCovMat = alpha;
}

double
NrUePhy::GetAlphaCovMat() const
{
    return m_alphaCovMat;
}

void
NrUePhy::SetCsiImDuration(uint8_t csiImDuration)
{
    m_csiImDuration = csiImDuration;
}

uint8_t
NrUePhy::GetCsiImDuration() const
{
    return m_csiImDuration;
}

void
NrUePhy::SetTxPower(double pow)
{
    m_txPower = pow;
    m_powerControl->SetTxPower(pow);
}

double
NrUePhy::GetTxPower() const
{
    return m_txPower;
}

double
NrUePhy::GetRsrp() const
{
    return m_rsrp;
}

void
NrUePhy::SetNumQoutEvalSf(uint16_t numSubframes)
{
    NS_LOG_FUNCTION(this << numSubframes);
    NS_ABORT_MSG_IF(numSubframes % 10 != 0,
                    "Number of subframes used for Qout "
                    "evaluation must be multiple of 10");
    m_numOfQoutEvalSf = numSubframes;
}

void
NrUePhy::SetNumQinEvalSf(uint16_t numSubframes)
{
    NS_LOG_FUNCTION(this << numSubframes);
    NS_ABORT_MSG_IF(numSubframes % 10 != 0,
                    "Number of subframes used for Qin "
                    "evaluation must be multiple of 10");
    m_numOfQinEvalSf = numSubframes;
}

uint16_t
NrUePhy::GetNumQoutEvalSf() const
{
    return m_numOfQoutEvalSf;
}

uint16_t
NrUePhy::GetNumQinEvalSf() const
{
    return m_numOfQinEvalSf;
}

Ptr<NrUePowerControl>
NrUePhy::GetUplinkPowerControl() const
{
    NS_LOG_FUNCTION(this);
    return m_powerControl;
}

void
NrUePhy::SetUplinkPowerControl(Ptr<NrUePowerControl> pc)
{
    m_powerControl = pc;
}

void
NrUePhy::SetDlAmc(const Ptr<const NrAmc>& amc)
{
    m_amc = amc;

    if (m_pmSearch)
    {
        m_pmSearch->SetAmc(amc);
    }
}

void
NrUePhy::SetSubChannelsForTransmission(const std::vector<int>& mask, uint32_t numSym)
{
    ApplyTxPowerSpectralDensity(GetTxPowerSpectralDensity(mask), numSym);
}

void
NrUePhy::ApplyTxPowerSpectralDensity(Ptr<SpectrumValue> txPsd, uint32_t numSym)
{
    NS_ASSERT(txPsd);

    m_reportPowerSpectralDensity(m_currentSlot,
                                 txPsd,
                                 numSym * GetSymbolPeriod(),
                                 m_rnti,
                                 m_imsi,
                                 GetBwpId(),
                                 GetCellId());
    m_spectrumPhy->SetTxPowerSpectralDensity(txPsd);
}

void
NrUePhy::DoSendControlMessage(Ptr<NrControlMessage> msg)
{
    NS_LOG_FUNCTION(this << msg);
    EnqueueCtrlMessage(msg);
}

void
NrUePhy::DoSendControlMessageNow(Ptr<NrControlMessage> msg)
{
    NS_LOG_FUNCTION(this << msg);
    EnqueueCtrlMsgNow(msg);
}

void
NrUePhy::ProcessDataDci(const SfnSf& ulSfnSf,
                        const std::shared_ptr<DciInfoElementTdma>& dciInfoElem)
{
    NS_LOG_FUNCTION(this);

    NS_LOG_DEBUG("UE" << m_rnti << " UL-DCI received for slot " << ulSfnSf << " symStart "
                      << static_cast<uint32_t>(dciInfoElem->m_symStart) << " numSym "
                      << static_cast<uint32_t>(dciInfoElem->m_numSym) << " tbs "
                      << dciInfoElem->m_tbSize << " harqId "
                      << static_cast<uint32_t>(dciInfoElem->m_harqProcess));

    if (ulSfnSf == m_currentSlot)
    {
        InsertAllocation(dciInfoElem);
    }
    else
    {
        InsertFutureAllocation(ulSfnSf, dciInfoElem);
    }
}

void
NrUePhy::SendRachPreamble(uint32_t PreambleId, uint32_t Rnti)
{
    NS_LOG_FUNCTION(this << PreambleId);
    m_raPreambleId = PreambleId;
    Ptr<NrRachPreambleMessage> msg = Create<NrRachPreambleMessage>();
    msg->SetSourceBwpArfcn(DoGetArfcn());
    msg->SetRapId(PreambleId);
    EnqueueCtrlMsgNow(msg);
}

void
NrUePhy::ClearRachPreamble()
{
    NS_LOG_FUNCTION(this);
    m_raPreambleId = 255;
}

bool
NrUePhy::IsRaResponseWindowOpen() const
{
    return !m_phySapUser || m_phySapUser->IsRaResponseWindowOpen();
}

void
NrUePhy::ProcessSrsDci(const SfnSf& ulSfnSf, const std::shared_ptr<DciInfoElementTdma>& dciInfoElem)
{
    NS_LOG_FUNCTION(this);
    // Instruct PHY for transmitting the SRS
    if (ulSfnSf == m_currentSlot)
    {
        InsertAllocation(dciInfoElem);
    }
    else
    {
        InsertFutureAllocation(ulSfnSf, dciInfoElem);
    }
}

void
NrUePhy::RegisterToGnb(uint16_t cellId)
{
    NS_LOG_FUNCTION(this);

    if (GetCellId() != cellId)
    {
        m_receptionEnabled = false;
        m_sendDataChannelsEvent.Cancel();
        if (m_spectrumPhy)
        {
            m_spectrumPhy->AbortActiveRxTx();
        }
    }
    InitializeMessageList();
    DoSetCellId(cellId);
}

void
NrUePhy::SetUlCtrlSyms(uint8_t ulCtrlSyms)
{
    m_ulCtrlSyms = ulCtrlSyms;
}

uint8_t
NrUePhy::GetUlCtrlSyms() const
{
    return m_ulCtrlSyms;
}

void
NrUePhy::SetDlCtrlSyms(uint8_t dlCtrlSyms)
{
    m_dlCtrlSyms = dlCtrlSyms;
}

uint8_t
NrUePhy::GetDlCtrlSyms() const
{
    return m_dlCtrlSyms;
}

void
NrUePhy::SetNumRbPerRbg(uint32_t numRbPerRbg)
{
    m_numRbPerRbg = numRbPerRbg;
}

void
NrUePhy::SetPattern(const std::string& pattern)
{
    NS_LOG_FUNCTION(this);

    static std::unordered_map<std::string, LteNrTddSlotType> lookupTable = {
        {"DL", LteNrTddSlotType::DL},
        {"UL", LteNrTddSlotType::UL},
        {"S", LteNrTddSlotType::S},
        {"F", LteNrTddSlotType::F},
    };

    std::vector<LteNrTddSlotType> vector;
    std::stringstream ss(pattern);
    std::string token;
    std::vector<std::string> extracted;

    while (std::getline(ss, token, '|'))
    {
        extracted.push_back(token);
    }

    vector.reserve(extracted.size());
    for (const auto& v : extracted)
    {
        vector.push_back(lookupTable[v]);
    }

    m_tddPattern = vector;
    // Check if pure UL BWP
    const auto ulSlots = std::count(m_tddPattern.begin(), m_tddPattern.end(), LteNrTddSlotType::UL);
    if (static_cast<size_t>(ulSlots) == m_tddPattern.size())
    {
        // In case Downlink CSI feedback is enabled, disable it
        m_csiFeedbackType = 0;
    }
}

uint32_t
NrUePhy::GetNumRbPerRbg() const
{
    return m_numRbPerRbg;
}

void
NrUePhy::SetCurrentSfnSf(const SfnSf& currentSfnSf)
{
    m_currentSlot = currentSfnSf;
    m_hasStartedSlot = true;
}

void
NrUePhy::SetLastSlotStart(Time startTime)
{
    m_lastSlotStart = startTime;
}

Time
NrUePhy::GetLastSlotStart() const
{
    return m_lastSlotStart;
}

NrUePhySapUser*
NrUePhy::GetPhySapUser() const
{
    return m_phySapUser;
}

double
NrUePhy::ComputeAvgSinr(const SpectrumValue& sinr)
{
    // averaged SINR among RBs
    double sum = 0.0;
    uint16_t rbNum = 0;
    Values::const_iterator it;

    for (it = sinr.ConstValuesBegin(); it != sinr.ConstValuesEnd(); it++)
    {
        sum += (*it);
        rbNum++;
    }

    double avrgSinr = (rbNum > 0) ? (sum / rbNum) : DBL_MAX;

    return avrgSinr;
}

void
NrUePhy::InsertAllocation(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    if (m_halfDuplexFdd && dci && dci->m_format == DciInfoElementTdma::DL &&
        dci->m_type == DciInfoElementTdma::DATA && !GetSymbolPeriod().IsZero())
    {
        const Time rxStart = m_lastSlotStart + GetSymbolPeriod() * dci->m_symStart;
        const Time rxEnd = rxStart + GetSymbolPeriod() * dci->m_numSym;
        if (!HasHdFddUlTxConflict(rxStart, rxEnd))
        {
            RecordHdFddDlRx(rxStart, rxEnd);
        }
    }

    VarTtiAllocInfo varTtiInfo(dci);
    m_currSlotAllocInfo.m_varTtiAllocInfo.push_back(varTtiInfo);
    std::stable_sort(m_currSlotAllocInfo.m_varTtiAllocInfo.begin(),
                     m_currSlotAllocInfo.m_varTtiAllocInfo.end());
}

void
NrUePhy::InsertFutureAllocation(const SfnSf& sfnSf, const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    VarTtiAllocInfo varTtiInfo(dci);
    if (SlotAllocInfoExists(sfnSf))
    {
        auto& ulSlot = PeekSlotAllocInfo(sfnSf);
        ulSlot.m_varTtiAllocInfo.push_back(varTtiInfo);
        std::stable_sort(ulSlot.m_varTtiAllocInfo.begin(), ulSlot.m_varTtiAllocInfo.end());
    }
    else
    {
        SlotAllocInfo slotAllocInfo = SlotAllocInfo(sfnSf);
        slotAllocInfo.m_varTtiAllocInfo.push_back(varTtiInfo);
        PushBackSlotAllocInfo(slotAllocInfo);
    }
}

bool
NrUePhy::ReceiveDci(const Ptr<NrControlMessage>& msg, const DciInfoElementTdma& dci)
{
    NS_LOG_FUNCTION(this);

    m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), m_rnti, GetBwpId(), msg);

    if (dci.m_rnti != 0 && dci.m_rnti != m_rnti)
    {
        return false;
    }
    // A DL assignment or an UL grant, as for the bwp-InactivityTimer of TS 38.321:
    // not an allocation of SRS
    if (dci.m_rnti == m_rnti && dci.m_type == DciInfoElementTdma::DATA)
    {
        m_lastDciTime = Simulator::Now();
    }
    return true;
}

void
NrUePhy::PhyCtrlMessagesReceived(const Ptr<NrControlMessage>& msg)
{
    NS_LOG_FUNCTION(this);

    if (m_halfDuplexFdd && msg)
    {
        Ptr<const NrUePhy> dlPhy = HasDlSlot() ? Ptr<const NrUePhy>(this) : GetPairedDlPhy();
        const Time rawDlCtrlDur = dlPhy ? (dlPhy->GetSymbolPeriod() * dlPhy->GetDlCtrlSyms())
                                        : (GetSymbolPeriod() * m_dlCtrlSyms);
        const Time dlCtrlDur =
            (rawDlCtrlDur > NanoSeconds(1)) ? (rawDlCtrlDur - NanoSeconds(1)) : Time(0);
        const Time rxEnd = Simulator::Now();
        const Time rxStart = (rxEnd > dlCtrlDur) ? (rxEnd - dlCtrlDur) : Time(0);
        if (HasHdFddUlTxConflict(rxStart, rxEnd))
        {
            NS_LOG_DEBUG("HD-FDD UE" << m_rnti
                                     << " RF switch in UL TX/guard; ignoring DL CTRL msg "
                                     << msg->GetMessageType());
            return;
        }
        if (IsDlCtrlMsgRelevantForHdFdd(msg))
        {
            RecordHdFddDlRx(rxStart, rxEnd);
        }
    }

    if (msg->GetMessageType() == NrControlMessage::DL_DCI)
    {
        auto dciMsg = DynamicCast<NrDlDciMessage>(msg);
        auto dciInfoElem = dciMsg->GetDciInfoElement();

        if (!ReceiveDci(msg, *dciInfoElem))
        {
            return; // DCI not for me
        }

        SfnSf dciSfn = m_currentSlot;
        uint32_t k0Delay = dciMsg->GetKDelay();
        dciSfn.Add(k0Delay);

        NS_LOG_DEBUG("UE" << m_rnti << " DL-DCI received for slot " << dciSfn << " symStart "
                          << static_cast<uint32_t>(dciInfoElem->m_symStart) << " numSym "
                          << static_cast<uint32_t>(dciInfoElem->m_numSym) << " tbs "
                          << dciInfoElem->m_tbSize << " harqId "
                          << static_cast<uint32_t>(dciInfoElem->m_harqProcess));

        /* BIG ASSUMPTION: We assume that K0 is always 0 */

        auto it = m_harqIdToK1Map.find(dciInfoElem->m_harqProcess);
        if (it != m_harqIdToK1Map.end())
        {
            m_harqIdToK1Map.erase(m_harqIdToK1Map.find(dciInfoElem->m_harqProcess));
        }

        m_harqIdToK1Map.insert(std::make_pair(dciInfoElem->m_harqProcess, dciMsg->GetK1Delay()));

        m_phyUeRxedDlDciTrace(m_currentSlot,
                              GetCellId(),
                              m_rnti,
                              GetBwpId(),
                              dciInfoElem->m_harqProcess,
                              dciMsg->GetK1Delay());

        if (k0Delay == 0)
        {
            const bool dlCtrlInFlight =
                m_inFlightVarTti && m_inFlightVarTti->m_type == DciInfoElementTdma::CTRL &&
                m_inFlightVarTti->m_format == DciInfoElementTdma::DL &&
                (m_startVarTtiEvent.IsPending() || m_endVarTtiEvent.IsPending());
            if ((m_hasStartedSlot || m_ntnTa) &&
                (!dlCtrlInFlight ||
                 (m_currSlotAllocInfo.m_varTtiAllocInfo.empty() &&
                  Simulator::Now() >= m_lastSlotStart + GetSymbolPeriod() * m_dlCtrlSyms)))
            {
                // EndVarTti(dlCtrl) already completed (e.g. non-zero propagation delay on a
                // terrestrial non-TA link, approaching-satellite Doppler drift, or no VarTti loop
                // active in a partial post-resync slot): invoke DlData directly so AddExpectedTb
                // is never missed.
                [[maybe_unused]] Time dur = DlData(dciInfoElem);
            }
            else
            {
                InsertAllocation(dciInfoElem);
            }
        }
        else
        {
            ProcessDataDci(dciSfn, dciInfoElem);
        }

        m_phySapUser->ReceiveControlMessage(msg);

        if (m_enableUplinkPowerControl)
        {
            m_powerControl->ReportTpcPusch(dciInfoElem->m_tpc);
            m_powerControl->ReportTpcPucch(dciInfoElem->m_tpc);
        }
    }
    else if (msg->GetMessageType() == NrControlMessage::UL_DCI)
    {
        auto dciMsg = DynamicCast<NrUlDciMessage>(msg);
        auto dciInfoElem = dciMsg->GetDciInfoElement();

        if (!ReceiveDci(msg, *dciInfoElem))
        {
            return; // DCI not for me
        }

        SfnSf ulSfnSf = msg->HasRxSfnSf() ? msg->GetRxSfnSf() : m_currentSlot;
        uint32_t k2Delay = dciMsg->GetKDelay();
        ulSfnSf.Add(k2Delay);

        if (dciInfoElem->m_type == DciInfoElementTdma::DATA)
        {
            ProcessDataDci(ulSfnSf, dciInfoElem);
            m_phySapUser->ReceiveControlMessage(msg);
        }
        else if (dciInfoElem->m_type == DciInfoElementTdma::SRS)
        {
            ProcessSrsDci(ulSfnSf, dciInfoElem);
            // Do not pass the DCI to MAC
        }
    }
    else if (msg->GetMessageType() == NrControlMessage::MIB)
    {
        NS_LOG_DEBUG("received MIB");
        Ptr<NrMibMessage> msg2 = DynamicCast<NrMibMessage>(msg);
        m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), m_rnti, GetBwpId(), msg);
        m_ueCphySapUser->RecvMasterInformationBlock(GetCellId(), DoGetArfcn(), msg2->GetMib());
    }
    else if (msg->GetMessageType() == NrControlMessage::SIB1)
    {
        Ptr<NrSib1Message> msg2 = DynamicCast<NrSib1Message>(msg);
        m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), m_rnti, GetBwpId(), msg);
        m_ueCphySapUser->RecvSystemInformationBlockType1(
            msg2->GetSib1().cellAccessRelatedInfo.cellIdentity,
            DoGetArfcn(),
            msg2->GetSib1());
    }
    else if (msg->GetMessageType() == NrControlMessage::SIB19)
    {
        Ptr<NrSib19Message> sib19Msg = DynamicCast<NrSib19Message>(msg);
        m_lastSib19 = sib19Msg->GetSib19();
        m_hasSib19 = true;
        ++m_sib19RxCount;
        const Time now = Simulator::Now();
        if (m_lastSib19RxTime != Time::Min() && now > m_lastSib19RxTime)
        {
            m_sib19PeriodEst = now - m_lastSib19RxTime;
        }
        m_lastSib19RxTime = now;
        m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), m_rnti, GetBwpId(), msg);
        ApplySib19ToAllBwps(m_lastSib19);
    }
    else if (msg->GetMessageType() == NrControlMessage::TA_CMD)
    {
        Ptr<NrTaCommandMessage> taMsg = DynamicCast<NrTaCommandMessage>(msg);
        if (taMsg->GetRnti() == m_rnti)
        {
            m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), m_rnti, GetBwpId(), msg);
            ApplyMacCeTaToAllBwps(taMsg->GetTaCommand());
        }
    }
    else if (msg->GetMessageType() == NrControlMessage::RAR)
    {
        Ptr<NrRarMessage> rarMsg = DynamicCast<NrRarMessage>(msg);

        ProcessRar(rarMsg);
    }
    else
    {
        NS_LOG_INFO("Message type not recognized " << msg->GetMessageType());
        m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), m_rnti, GetBwpId(), msg);
        m_phySapUser->ReceiveControlMessage(msg);
    }
}

void
NrUePhy::ProcessRar(const Ptr<NrRarMessage>& rarMsg)
{
    NS_LOG_FUNCTION(this);
    if (m_raPreambleId == 255)
    {
        NS_LOG_DEBUG("Skipping RAR, no active RA preamble (m_raPreambleId == 255).");
        return;
    }
    if (!IsRaResponseWindowOpen())
    {
        NS_LOG_DEBUG("Skipping RAR in slot "
                     << m_currentSlot
                     << ", ra-ResponseWindow is not open (preserving m_raPreambleId: "
                     << m_raPreambleId << ")");
        return;
    }
    bool myRar = false;
    {
        for (auto it = rarMsg->RarListBegin(); it != rarMsg->RarListEnd(); ++it)
        {
            NS_LOG_INFO("Received RAR in slot" << m_currentSlot << " with RA preamble ID: "
                                               << std::to_string(it->rarPayload.raPreambleId));
            if (it->rarPayload.raPreambleId == m_raPreambleId)
            {
                NS_LOG_INFO("Received RAR with RA preamble ID:" << +it->rarPayload.raPreambleId
                                                                << " current RA preamble ID is :"
                                                                << m_raPreambleId);
                // insert allocation
                SfnSf ulSfnSf = rarMsg->HasRxSfnSf() ? rarMsg->GetRxSfnSf() : m_currentSlot;
                uint32_t k2Delay = it->rarPayload.k2Delay;
                ulSfnSf.Add(k2Delay);
                NS_LOG_DEBUG("Insert RAR UL DCI allocation for " << ulSfnSf);
                ProcessDataDci(ulSfnSf, (*it).rarPayload.ulMsg3Dci);
                if (it->rarPayload.hasTimingAdvanceCommand)
                {
                    ApplyRarTaToAllBwps(it->rarPayload.timingAdvanceCommand);
                }
                myRar = true;
                // reset RACH variables with out of range values before notifying MAC
                m_raPreambleId = 255;
                // notify MAC and above about transmission opportunity
                if (m_phySapUser)
                {
                    m_phySapUser->ReceiveControlMessage(rarMsg);
                }
                // fire CTRL msg trace
                m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), m_rnti, GetBwpId(), rarMsg);
                break;
            }
        }
        if (!myRar)
        {
            NS_LOG_DEBUG("Skipping RAR, does not contain preamble ID."
                         << "\n My preamble id: " << std::to_string(m_raPreambleId) << " found:");
            for (auto it = rarMsg->RarListBegin(); it != rarMsg->RarListEnd(); ++it)
            {
                NS_LOG_DEBUG("rapId: " << std::to_string(it->rapId));
            }
        }
    }
}

void
NrUePhy::TryToPerformLbt()
{
    NS_LOG_FUNCTION(this);
    uint8_t ulCtrlSymStart = 0;
    uint8_t ulCtrlNumSym = 0;

    for (const auto& alloc : m_currSlotAllocInfo.m_varTtiAllocInfo)
    {
        if (alloc.m_dci->m_type == DciInfoElementTdma::CTRL &&
            alloc.m_dci->m_format == DciInfoElementTdma::UL)
        {
            ulCtrlSymStart = alloc.m_dci->m_symStart;
            ulCtrlNumSym = alloc.m_dci->m_numSym;
            break;
        }
    }

    if (ulCtrlNumSym != 0)
    {
        // We have an UL CTRL symbol scheduled and we have to transmit CTRLs..
        // .. so we check that we have at least 25 us between the latest DCI,
        // or we have to schedule an LBT event.

        Time limit = m_lastSlotStart + GetSlotPeriod() -
                     ((GetSymbolsPerSlot() - ulCtrlSymStart) * GetSymbolPeriod()) -
                     m_lbtThresholdForCtrl;

        for (const auto& alloc : m_currSlotAllocInfo.m_varTtiAllocInfo)
        {
            int64_t symbolPeriod = GetSymbolPeriod().GetMicroSeconds();
            int64_t dciEndsAt = m_lastSlotStart.GetMicroSeconds() +
                                ((alloc.m_dci->m_numSym + alloc.m_dci->m_symStart) * symbolPeriod);

            if (alloc.m_dci->m_type != DciInfoElementTdma::DATA &&
                alloc.m_dci->m_type != DciInfoElementTdma::MSG3)
            {
                continue;
            }

            if (limit.GetMicroSeconds() < dciEndsAt)
            {
                NS_LOG_INFO("This data DCI ends at "
                            << MicroSeconds(dciEndsAt)
                            << " which is inside the LBT shared COT (the limit is " << limit
                            << "). No need for LBT");
                m_lbtEvent.Cancel(); // Forget any LBT we previously set, because of the new
                // DCI information
                m_channelStatus = GRANTED;
            }
            else
            {
                NS_LOG_INFO("This data DCI starts at "
                            << +alloc.m_dci->m_symStart << " for " << +alloc.m_dci->m_numSym
                            << " ends at " << MicroSeconds(dciEndsAt)
                            << " which is outside the LBT shared COT (the limit is " << limit
                            << ").");
            }
        }
        if (m_channelStatus != GRANTED)
        {
            Time sched = m_lastSlotStart - Simulator::Now() + (GetSymbolPeriod() * ulCtrlSymStart) -
                         MicroSeconds(25);
            NS_LOG_DEBUG("Scheduling an LBT for sending the UL CTRL at "
                         << Simulator::Now() + sched);
            m_lbtEvent.Cancel();
            m_lbtEvent = Simulator::Schedule(sched, &NrUePhy::RequestAccess, this);
        }
        else
        {
            NS_LOG_DEBUG("Not scheduling LBT: the UE has a channel status that is GRANTED");
        }
    }
    else
    {
        NS_LOG_DEBUG("Not scheduling LBT; the UE has no UL CTRL symbols available");
    }
}

void
NrUePhy::RequestAccess()
{
    NS_LOG_FUNCTION(this);
    NS_LOG_DEBUG("Request access because we have to transmit UL CTRL");
    m_cam->RequestAccess(); // This will put the m_channelStatus to granted when
                            // the channel will be granted.
}

void
NrUePhy::PushCtrlAllocations(const SfnSf currentSfnSf)
{
    NS_LOG_FUNCTION(this);

    // The UE does not know anything from the GNB yet, so listen on the default
    // bandwidth.
    std::vector<bool> rbgBitmask(GetRbNum(), true);

    // The UE still doesn't know the TDD pattern, so just add a DL CTRL
    if (m_tddPattern.empty())
    {
        NS_LOG_INFO("TDD Pattern unknown, insert DL CTRL at the beginning of the slot");
        VarTtiAllocInfo dlCtrlSlot(std::make_shared<DciInfoElementTdma>(0,
                                                                        m_dlCtrlSyms,
                                                                        DciInfoElementTdma::DL,
                                                                        DciInfoElementTdma::CTRL,
                                                                        rbgBitmask));
        m_currSlotAllocInfo.m_varTtiAllocInfo.push_front(dlCtrlSlot);
        return;
    }

    uint64_t currentSlotN = currentSfnSf.Normalize() % m_tddPattern.size();
    const auto overlapsRange = [this](uint8_t start, uint8_t numSym) {
        const uint8_t end = start + numSym;
        return std::any_of(m_currSlotAllocInfo.m_varTtiAllocInfo.begin(),
                           m_currSlotAllocInfo.m_varTtiAllocInfo.end(),
                           [start, end](const auto& alloc) {
                               const uint8_t allocStart = alloc.m_dci->m_symStart;
                               const uint8_t allocEnd = allocStart + alloc.m_dci->m_numSym;
                               return allocStart < end && start < allocEnd;
                           });
    };

    if (m_tddPattern[currentSlotN] < LteNrTddSlotType::UL)
    {
        if (!overlapsRange(0, m_dlCtrlSyms))
        {
            NS_LOG_DEBUG("The current TDD pattern indicates that we are in a "
                         << m_tddPattern[currentSlotN]
                         << " slot, so insert DL CTRL at the beginning of the slot");
            VarTtiAllocInfo dlCtrlSlot(
                std::make_shared<DciInfoElementTdma>(0,
                                                     m_dlCtrlSyms,
                                                     DciInfoElementTdma::DL,
                                                     DciInfoElementTdma::CTRL,
                                                     rbgBitmask));
            m_currSlotAllocInfo.m_varTtiAllocInfo.push_front(dlCtrlSlot);
        }
        else
        {
            NS_LOG_WARN("Skipping DL CTRL insertion because the reserved DL CTRL symbols are "
                        "already occupied");
        }
    }
    if (m_tddPattern[currentSlotN] > LteNrTddSlotType::DL)
    {
        const uint8_t ulCtrlStart = GetSymbolsPerSlot() - m_ulCtrlSyms;
        if (!overlapsRange(ulCtrlStart, m_ulCtrlSyms))
        {
            NS_LOG_DEBUG("The current TDD pattern indicates that we are in a "
                         << m_tddPattern[currentSlotN]
                         << " slot, so insert UL CTRL at the end of the slot");
            VarTtiAllocInfo ulCtrlSlot(
                std::make_shared<DciInfoElementTdma>(ulCtrlStart,
                                                     m_ulCtrlSyms,
                                                     DciInfoElementTdma::UL,
                                                     DciInfoElementTdma::CTRL,
                                                     rbgBitmask));
            m_currSlotAllocInfo.m_varTtiAllocInfo.push_back(ulCtrlSlot);
        }
        else
        {
            NS_LOG_WARN("Skipping UL CTRL insertion because the reserved UL CTRL symbols are "
                        "already occupied");
        }
    }
}

void
NrUePhy::StartSlot(const SfnSf& s)
{
    NS_LOG_FUNCTION(this);
    m_startSlotEvent = EventId();
    m_inFlightVarTti.reset();

    if (GetNumerology() != s.GetNumerology())
    {
        // The active PHY numerology changed (e.g. the UE re-tuned to a cell on a
        // different numerology during cell (re)selection or an inter-frequency
        // handover). The in-flight slot 's' belongs to the abandoned numerology
        // timeline, so its frame/subframe/slot indices are meaningless here.
        // Drop the stale allocations and re-stamp the slot machine onto the new
        // numerology so that the event loop keeps running instead of stalling
        // forever (which would silently kill the UE PHY, e.g. preventing RACH
        // preambles from ever being transmitted on the target cell).
        NS_LOG_INFO("Numerology changed from " << s.GetNumerology() << " to " << GetNumerology()
                                               << ", restarting slot loop on the new numerology.");
        PurgeStaleSlotAllocInfo();

        // Rebuild a slot index consistent with the new numerology and active
        // NTN dual-timeline offset (t_slot(n) = n * T_slot + timelineOffset,
        // per 3GPP TS 38.211 Sec. 4.3.1 and TS 38.213 Sec. 4.2), clamping to
        // slot 0 at timelineOffset when now <= timelineOffset.
        const Time now = Simulator::Now();
        const Time slotPeriod = GetSlotPeriod();
        if (m_ntnTa)
        {
            m_ntnTa->RecordOneWayDelaySample();
            const SfnSf restartSlot = ComputeNextNtnSlot(now);
            const Time restartStart = GetNtnTargetSlotStart(restartSlot, now);
            AlignActiveSlotStateToNtnTarget(restartSlot, restartStart, now);
            ScheduleNtnStartSlot(restartSlot);
        }
        else
        {
            uint64_t nextSlotIndex = 0;
            if (now > Time(0))
            {
                const int64_t slotSteps = slotPeriod.GetTimeStep();
                NS_ASSERT(slotSteps > 0);
                const int64_t elapsedSteps = now.GetTimeStep();
                nextSlotIndex = static_cast<uint64_t>((elapsedSteps - 1) / slotSteps) + 1;
            }
            const SfnSf restartSlot =
                SfnSfFromIndex(nextSlotIndex, static_cast<uint8_t>(GetNumerology()));
            const Time targetStart = slotPeriod * nextSlotIndex;
            const Time delay = (targetStart > now) ? (targetStart - now) : Time(0);
            m_startSlotEvent = Simulator::Schedule(delay, &NrUePhy::StartSlot, this, restartSlot);
        }
        return;
    }
    if (m_ntnTa)
    {
        m_ntnTa->RecordOneWayDelaySample();
        const Time now = Simulator::Now();
        const Time slotPeriod = GetSlotPeriod();
        if (!slotPeriod.IsZero())
        {
            const Time targetStart = GetNtnTargetSlotStart(s, now);
            if (targetStart + slotPeriod <= now || targetStart >= now + slotPeriod)
            {
                // The NTN timeline offset jumped by >= 1 slot after this StartSlot was
                // scheduled (e.g., same-numerology satellite HO or transparent gateway
                // switchover). Resynchronize bidirectionally before emitting SlotIndication.
                const SfnSf resyncSlot = ComputeNextNtnSlot(now);
                const Time resyncStart = GetNtnTargetSlotStart(resyncSlot, now);
                AlignActiveSlotStateToNtnTarget(resyncSlot, resyncStart, now);
                ScheduleNtnStartSlot(resyncSlot);
                return;
            }
        }
    }
    m_currentSlot = s;
    m_lastSlotStart = Simulator::Now();
    m_hasStartedSlot = true;

    // Call MAC before doing anything in PHY
    m_phySapUser->SlotIndication(m_currentSlot); // trigger mac

    if (m_ntnTa && m_rnti > 0 && HasUlSlot())
    {
        MaybeSendAutoNtnTaReport();
    }

    // update the current slot object, and insert DL/UL CTRL allocations depending on the TDD
    // pattern
    bool nrAllocationExists = SlotAllocInfoExists(m_currentSlot);
    FinishSlotProcessing(s, nrAllocationExists);
}

void
NrUePhy::FinishSlotProcessing(const SfnSf& s, bool nrAllocationExists)
{
    NS_LOG_FUNCTION(this << s);
    if (nrAllocationExists)
    {
        m_currSlotAllocInfo = RetrieveSlotAllocInfo(m_currentSlot);
    }
    else
    {
        m_currSlotAllocInfo = SlotAllocInfo(m_currentSlot);
    }

    PushCtrlAllocations(m_currentSlot);
    NS_ASSERT(m_currSlotAllocInfo.m_sfnSf == m_currentSlot);

    NS_LOG_DEBUG("UE " << m_rnti << " start slot " << m_currSlotAllocInfo.m_sfnSf
                       << " composed by the following allocations, total "
                       << m_currSlotAllocInfo.m_varTtiAllocInfo.size());
    for (const auto& alloc : m_currSlotAllocInfo.m_varTtiAllocInfo)
    {
        std::string direction;
        std::string type;

        if (alloc.m_dci->m_format == DciInfoElementTdma::UL)
        {
            direction = "UL";
        }
        else
        {
            direction = "DL";
        }

        switch (alloc.m_dci->m_type)
        {
        case DciInfoElementTdma::VarTtiType::SRS:
            type = "SRS";
            NS_LOG_DEBUG("Allocation from sym "
                         << static_cast<uint32_t>(alloc.m_dci->m_symStart) << " to sym "
                         << static_cast<uint32_t>(alloc.m_dci->m_numSym + alloc.m_dci->m_symStart)
                         << " direction " << direction << " type " << type);
            break;
        case DciInfoElementTdma::VarTtiType::DATA:
            type = "DATA";
            NS_LOG_INFO("Allocation from sym "
                        << static_cast<uint32_t>(alloc.m_dci->m_symStart) << " to sym "
                        << static_cast<uint32_t>(alloc.m_dci->m_numSym + alloc.m_dci->m_symStart)
                        << " direction " << direction << " type " << type);
            break;
        case DciInfoElementTdma::VarTtiType::CTRL:
            type = "CTRL";
            NS_LOG_DEBUG("Allocation from sym "
                         << static_cast<uint32_t>(alloc.m_dci->m_symStart) << " to sym "
                         << static_cast<uint32_t>(alloc.m_dci->m_numSym + alloc.m_dci->m_symStart)
                         << " direction " << direction << " type " << type);
            break;
        case DciInfoElementTdma::VarTtiType::MSG3:
            type = "MSG3";
            NS_LOG_DEBUG("Allocation from sym "
                         << static_cast<uint32_t>(alloc.m_dci->m_symStart) << " to sym "
                         << static_cast<uint32_t>(alloc.m_dci->m_numSym + alloc.m_dci->m_symStart)
                         << " direction " << direction << " type " << type);
            break;
        default:
            NS_LOG_ERROR("Unknown type DciInfoElementTdma::VarTtiType " << alloc.m_dci->m_type);
        }
    }

    TryToPerformLbt();

    VarTtiAllocInfo allocation = m_currSlotAllocInfo.m_varTtiAllocInfo.front();
    m_currSlotAllocInfo.m_varTtiAllocInfo.pop_front();
    m_inFlightVarTti = allocation.m_dci;

    Time nextVarTtiStart =
        BoundVarTtiDurationToNtnSlot(GetSymbolPeriod() * allocation.m_dci->m_symStart);

    auto ctrlMsgs = PopCurrentSlotCtrlMsgs();
    if (m_netDevice)
    {
        DynamicCast<NrUeNetDevice>(m_netDevice)->RouteOutgoingCtrlMsgs(ctrlMsgs, GetBwpId());
    }
    else
    {
        // No netDevice (that could happen in tests) so just redirect them to us
        for (const auto& msg : ctrlMsgs)
        {
            EncodeCtrlMsg(msg);
        }
    }

    m_startVarTtiEvent =
        Simulator::Schedule(nextVarTtiStart, &NrUePhy::StartVarTti, this, allocation.m_dci);
}

Time
NrUePhy::DlCtrl(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    Time varTtiDuration = BoundVarTtiDurationToNtnSlot(GetSymbolPeriod() * dci->m_numSym);

    NS_LOG_DEBUG("UE" << m_rnti
                      << " RXing DL CTRL frame for"
                         " symbols "
                      << +dci->m_symStart << "-" << +(dci->m_symStart + dci->m_numSym - 1)
                      << "\t start " << Simulator::Now() << " end "
                      << (Simulator::Now() + varTtiDuration));
    if (!m_lastSlotStart.IsZero())
    {
        m_tryToPerformLbt = true;
    }

    m_spectrumPhy->AddExpectedDlCtrlEnd(Simulator::Now() + varTtiDuration);

    return varTtiDuration;
}

Time
NrUePhy::UlSrs(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    const Time nominalDuration = GetSymbolPeriod() * dci->m_numSym;
    const Time varTtiDuration = BoundVarTtiDurationToNtnSlot(nominalDuration);
    const Time truncation =
        (nominalDuration > varTtiDuration) ? (nominalDuration - varTtiDuration) : Time(0);

    if (varTtiDuration <= NanoSeconds(1) || truncation > GetNormalCpDuration())
    {
        NS_LOG_WARN("UE" << m_rnti << " skipping UL SRS in slot " << m_currentSlot
                         << " because NTN slot-boundary truncation (" << truncation.As(Time::US)
                         << ") exceeds normal OFDM CP");
        if (m_inFlightVarTti == dci)
        {
            m_inFlightVarTti.reset();
        }
        ChannelAccessDenied();
        return varTtiDuration;
    }

    if (m_halfDuplexFdd)
    {
        const Time txStart = Simulator::Now();
        const Time txEnd = txStart + varTtiDuration - NanoSeconds(1);
        if (HasHdFddDlRxConflict(txStart, txEnd))
        {
            NS_LOG_WARN("HD-FDD UE" << m_rnti << " dropping UL SRS in slot " << m_currentSlot
                                    << " due to DL RX or switching guard conflict");
            if (m_inFlightVarTti == dci)
            {
                m_inFlightVarTti.reset();
            }
            ChannelAccessDenied();
            return varTtiDuration;
        }
        RecordHdFddUlTx(txStart, txEnd);
    }

    std::vector<int> channelRbs(GetRbNum());
    std::iota(channelRbs.begin(), channelRbs.end(), 0);

    if (m_enableUplinkPowerControl)
    {
        m_txPower = m_powerControl->GetSrsTxPower(channelRbs.size());
    }
    SetSubChannelsForTransmission(channelRbs, dci->m_numSym);

    std::list<Ptr<NrControlMessage>> srsMsg;
    Ptr<NrSrsMessage> srs = Create<NrSrsMessage>();
    srs->SetSourceBwpArfcn(DoGetArfcn());
    srsMsg.emplace_back(srs);

    m_phyTxedCtrlMsgsTrace(m_currentSlot, GetCellId(), dci->m_rnti, GetBwpId(), *srsMsg.begin());
    m_spectrumPhy->StartTxUlControlFrames(srsMsg, varTtiDuration - NanoSeconds(1.0));

    NS_LOG_DEBUG("UE" << m_rnti << " TXing UL SRS frame for symbols " << +dci->m_symStart << "-"
                      << +(dci->m_symStart + dci->m_numSym - 1) << "\t start " << Simulator::Now()
                      << " end " << (Simulator::Now() + varTtiDuration - NanoSeconds(1.0)));

    ChannelAccessDenied(); // Reset the channel status
    return varTtiDuration;
}

Time
NrUePhy::UlCtrl(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    const Time nominalDuration = GetSymbolPeriod() * dci->m_numSym;
    const Time varTtiDuration = BoundVarTtiDurationToNtnSlot(nominalDuration);
    const Time truncation =
        (nominalDuration > varTtiDuration) ? (nominalDuration - varTtiDuration) : Time(0);

    if (m_ctrlMsgs.empty())
    {
        NS_LOG_DEBUG("UE" << m_rnti << " reserved space for UL CTRL frame for symbols "
                          << +dci->m_symStart << "-" << +(dci->m_symStart + dci->m_numSym - 1)
                          << "\t start " << Simulator::Now() << " end "
                          << (Simulator::Now() + varTtiDuration - NanoSeconds(1.0))
                          << " but no data to transmit");
        m_lbtEvent.Cancel();
        m_cam->Cancel();
        // The grant covers this slot only; left GRANTED, the next slot
        // requests no access and an SRS there leaves its UL CTRL unsent
        ChannelAccessDenied();
        return varTtiDuration;
    }
    else if (varTtiDuration <= NanoSeconds(1) || truncation > GetNormalCpDuration())
    {
        DeferAutonomousUlCtrlMsgs("NTN slot-boundary truncation");
        if (m_inFlightVarTti == dci)
        {
            m_inFlightVarTti.reset();
        }
        m_lbtEvent.Cancel();
        m_cam->Cancel();
        ChannelAccessDenied();
        return varTtiDuration;
    }
    else if (m_channelStatus != GRANTED)
    {
        NS_LOG_INFO("UE" << m_rnti << " has to transmit CTRL but channel not granted");
        m_cam->Cancel();
        return varTtiDuration;
    }

    if (m_halfDuplexFdd)
    {
        const Time txStart = Simulator::Now();
        const Time txEnd = txStart + varTtiDuration - NanoSeconds(1);
        if (HasHdFddDlRxConflict(txStart, txEnd))
        {
            DeferAutonomousUlCtrlMsgs("HD-FDD DL RX or switching guard conflict");
            if (m_inFlightVarTti == dci)
            {
                m_inFlightVarTti.reset();
            }
            m_cam->Cancel();
            ChannelAccessDenied();
            return varTtiDuration;
        }
        RecordHdFddUlTx(txStart, txEnd);
    }

    if (m_halfDuplexFdd || m_hasDeferredUlCtrlMsgs)
    {
        DeduplicatePendingUlCtrlMsgs();
        m_hasDeferredUlCtrlMsgs = false;
    }

    // Refresh any queued NTN_TA_REPORT with instantaneous TA at UL CTRL transmission time so
    // full-duplex and HD-FDD UEs reflect mid-slot TA_CMD/RAR updates instead of stale snapshots.
    if (m_ntnTa)
    {
        const Time now = Simulator::Now();
        bool refreshedTaReport = false;
        Time curTa = Time(0);
        for (auto& msg : m_ctrlMsgs)
        {
            if (msg && msg->GetMessageType() == NrControlMessage::NTN_TA_REPORT)
            {
                if (!refreshedTaReport)
                {
                    curTa = m_ntnTa->GetTotalTa(now);
                    refreshedTaReport = true;
                }
                DynamicCast<NrNtnTaReportMessage>(msg)->SetReportedTa(curTa);
                m_lastReportedTa = curTa;
                m_lastTaReportTime = now;
                m_hasReportedTa = true;
            }
        }
    }

    for (const auto& msg : m_ctrlMsgs)
    {
        m_phyTxedCtrlMsgsTrace(m_currentSlot, GetCellId(), dci->m_rnti, GetBwpId(), msg);

        if (msg->GetMessageType() == NrControlMessage::DL_HARQ)
        {
            Ptr<NrDlHarqFeedbackMessage> harqMsg = DynamicCast<NrDlHarqFeedbackMessage>(msg);
            uint8_t harqId = harqMsg->GetDlHarqFeedback().m_harqProcessId;

            auto it = m_harqIdToK1Map.find(harqId);
            if (it != m_harqIdToK1Map.end())
            {
                m_phyUeTxedHarqFeedbackTrace(m_currentSlot,
                                             GetCellId(),
                                             m_rnti,
                                             GetBwpId(),
                                             static_cast<uint32_t>(harqId),
                                             it->second);
            }
        }
    }

    std::vector<int> channelRbs(GetRbNum());
    std::iota(channelRbs.begin(), channelRbs.end(), 0);

    if (m_enableUplinkPowerControl)
    {
        m_txPower = m_powerControl->GetPucchTxPower(channelRbs.size());
    }
    SetSubChannelsForTransmission(channelRbs, dci->m_numSym);

    NS_LOG_DEBUG("UE" << m_rnti << " TXing UL CTRL frame for symbols " << +dci->m_symStart << "-"
                      << +(dci->m_symStart + dci->m_numSym - 1) << "\t start " << Simulator::Now()
                      << " end " << (Simulator::Now() + varTtiDuration - NanoSeconds(1.0)));

    SendCtrlChannels(varTtiDuration - NanoSeconds(1.0));

    ChannelAccessDenied(); // Reset the channel status
    return varTtiDuration;
}

Time
NrUePhy::DlData(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    Time varTtiDuration = BoundVarTtiDurationToNtnSlot(GetSymbolPeriod() * dci->m_numSym);

    if (GetRbNum() / GetNumRbPerRbg() != dci->m_rbgBitmask.size())
    {
        NS_LOG_DEBUG("Mismatching number of RBGs and RBG bitmask");
        return varTtiDuration;
    }

    if (dci->m_rnti != m_rnti)
    {
        NS_LOG_DEBUG("Transmission scheduled before the UE disconnected");
        return varTtiDuration;
    }

    // 3GPP TS 38.321 Sec. 5.3.2.2: evaluate DL DCI NDI upon scheduled PDSCH execution (before
    // HD-FDD suppression can skip AddExpectedTb()) so cross-slot K0 >= 1 assignments do not
    // flush an earlier TB's soft-combining buffer or decoded state while it is still queued.
    if (m_spectrumPhy && dci->m_type == DciInfoElementTdma::DATA && dci->m_rnti != 0)
    {
        m_spectrumPhy->NotifyDlDciNdi(dci->m_rnti,
                                      dci->m_harqProcess,
                                      dci->m_hasNdiToggle,
                                      dci->m_ndiToggle,
                                      dci->m_ndi);
    }

    if (m_halfDuplexFdd)
    {
        const Time schedStart = m_lastSlotStart + GetSymbolPeriod() * dci->m_symStart;
        const Time rxStart = std::max(Simulator::Now(), schedStart);
        const Time rxEnd = rxStart + varTtiDuration;
        if (HasHdFddUlTxConflict(rxStart, rxEnd))
        {
            NS_LOG_DEBUG("HD-FDD UE" << m_rnti << " suppressing DL DATA in slot " << m_currentSlot
                                     << " due to UL TX or switching guard conflict");
            if (m_inFlightVarTti == dci)
            {
                m_inFlightVarTti.reset();
            }
            return varTtiDuration;
        }
        RecordHdFddDlRx(rxStart, rxEnd);
    }

    m_receptionEnabled = true;
    NS_ASSERT(dci->m_rnti == m_rnti);
    m_spectrumPhy->AddExpectedTb({dci->m_ndi,
                                  dci->m_tbSize,
                                  dci->m_mcs,
                                  dci->m_rank,
                                  dci->m_rnti,
                                  FromRBGBitmaskToRBAssignment(dci->m_rbgBitmask),
                                  dci->m_harqProcess,
                                  dci->m_rv,
                                  true,
                                  dci->m_symStart,
                                  dci->m_numSym,
                                  m_currentSlot,
                                  dci->m_harqFeedbackDisabled,
                                  dci->m_hasNdiToggle,
                                  dci->m_ndiToggle,
                                  dci->m_tbGenId});
    m_reportDlTbSize(m_netDevice->GetObject<NrUeNetDevice>()->GetImsi(), dci->m_tbSize);
    NS_LOG_INFO("UE" << m_rnti << " RXing DL DATA frame for symbols " << +dci->m_symStart << "-"
                     << +(dci->m_symStart + dci->m_numSym - 1) << " num of rbg assigned: "
                     << FromRBGBitmaskToRBAssignment(dci->m_rbgBitmask).size()
                     << ". RX will take place for " << varTtiDuration);

    return varTtiDuration;
}

Time
NrUePhy::UlData(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);
    const Time nominalDuration = GetSymbolPeriod() * dci->m_numSym;
    const Time varTtiDuration = BoundVarTtiDurationToNtnSlot(nominalDuration);
    const Time truncation =
        (nominalDuration > varTtiDuration) ? (nominalDuration - varTtiDuration) : Time(0);

    if (GetRbNum() / GetNumRbPerRbg() != dci->m_rbgBitmask.size())
    {
        return varTtiDuration;
    }
    if (varTtiDuration <= NanoSeconds(2) || truncation > GetNormalCpDuration())
    {
        NS_LOG_WARN("UE" << m_rnti << " skipping UL "
                         << (dci->m_type == DciInfoElementTdma::MSG3 ? "MSG3" : "DATA")
                         << " in slot " << m_currentSlot
                         << " because NTN slot-boundary truncation (" << truncation.As(Time::US)
                         << ") exceeds normal OFDM CP");
        if (m_currentSlot.GetNumerology() == GetNumerology())
        {
            // Drain any queued MAC PDU so it does not leak in NrPhy::m_packetBurstMap.
            GetPacketBurst(m_currentSlot, dci->m_symStart, dci->m_rnti);
        }
        if (m_inFlightVarTti == dci)
        {
            m_inFlightVarTti.reset();
        }
        return varTtiDuration;
    }
    std::list<Ptr<NrControlMessage>> ctrlMsg;
    Ptr<PacketBurst> pktBurst = GetPacketBurst(m_currentSlot, dci->m_symStart, dci->m_rnti);
    if (pktBurst && pktBurst->GetNPackets() > 0)
    {
        std::list<Ptr<Packet>> pkts = pktBurst->GetPackets();
        NrRadioBearerTag bearerTag;
        if (!pkts.front()->PeekPacketTag(bearerTag))
        {
            NS_FATAL_ERROR("No radio bearer tag");
        }
    }
    else
    {
        // put an error, as something is wrong. The UE should not be scheduled
        // if there is no data for him...
        if (dci->m_type == DciInfoElementTdma::MSG3)
        {
            NS_LOG_WARN("Not sending MSG3. Probably in RRC IDEAL mode.");
            return varTtiDuration;
        }
        else
        {
            NS_LOG_WARN("UE " << dci->m_rnti << " was scheduled but has nothing to transmit");
            return varTtiDuration;
        }
    }

    if (m_halfDuplexFdd)
    {
        const Time txStart = Simulator::Now() + NanoSeconds(1);
        const Time txEnd = Simulator::Now() + varTtiDuration - NanoSeconds(1);
        if (HasHdFddDlRxConflict(txStart, txEnd))
        {
            NS_LOG_WARN("HD-FDD UE" << m_rnti << " dropping UL "
                                    << (dci->m_type == DciInfoElementTdma::MSG3 ? "MSG3" : "DATA")
                                    << " in slot " << m_currentSlot
                                    << " due to DL RX or switching guard conflict");
            if (m_inFlightVarTti == dci)
            {
                m_inFlightVarTti.reset();
            }
            return varTtiDuration;
        }
        RecordHdFddUlTx(txStart, txEnd);
    }

    if (m_enableUplinkPowerControl)
    {
        m_txPower = m_powerControl->GetPuschTxPower(
            (FromRBGBitmaskToRBAssignment(dci->m_rbgBitmask)).size());
    }
    SetSubChannelsForTransmission(FromRBGBitmaskToRBAssignment(dci->m_rbgBitmask), dci->m_numSym);
    m_reportUlTbSize(m_netDevice->GetObject<NrUeNetDevice>()->GetImsi(), dci->m_tbSize);

    NS_LOG_DEBUG("UE" << m_rnti << " TXing UL DATA frame for"
                      << " symbols " << +dci->m_symStart << "-"
                      << +(dci->m_symStart + dci->m_numSym - 1) << "\t start " << Simulator::Now()
                      << " end " << (Simulator::Now() + varTtiDuration));

    m_sendDataChannelsEvent = Simulator::Schedule(NanoSeconds(1.0),
                                                  &NrUePhy::SendDataChannels,
                                                  this,
                                                  pktBurst,
                                                  ctrlMsg,
                                                  dci,
                                                  varTtiDuration - NanoSeconds(2.0));
    return varTtiDuration;
}

void
NrUePhy::StartVarTti(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);
    m_startVarTtiEvent = EventId();
    Time varTtiDuration;

    m_currTbs = dci->m_tbSize;
    m_receptionEnabled = false;

    if (dci->m_type == DciInfoElementTdma::CTRL && dci->m_format == DciInfoElementTdma::DL)
    {
        varTtiDuration = DlCtrl(dci);
    }
    else if (dci->m_type == DciInfoElementTdma::CTRL && dci->m_format == DciInfoElementTdma::UL)
    {
        varTtiDuration = UlCtrl(dci);
    }
    else if (m_inFlightVarTti != dci)
    {
        // Allocation was invalidated by DoReset() or DoResetHarq() while awaiting StartVarTti.
        varTtiDuration = BoundVarTtiDurationToNtnSlot(GetSymbolPeriod() * dci->m_numSym);
    }
    else if (dci->m_type == DciInfoElementTdma::SRS && dci->m_format == DciInfoElementTdma::UL)
    {
        varTtiDuration = UlSrs(dci);
    }
    else if (dci->m_type == DciInfoElementTdma::DATA && dci->m_format == DciInfoElementTdma::DL)
    {
        varTtiDuration = DlData(dci);
    }
    else if ((dci->m_type == DciInfoElementTdma::DATA || dci->m_type == DciInfoElementTdma::MSG3) &&
             dci->m_format == DciInfoElementTdma::UL)
    {
        varTtiDuration = UlData(dci);
    }

    m_endVarTtiEvent = Simulator::Schedule(varTtiDuration, &NrUePhy::EndVarTti, this, dci);
}

void
NrUePhy::EndVarTti(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);
    m_endVarTtiEvent = EventId();
    NS_LOG_DEBUG("DCI started at symbol "
                 << static_cast<uint32_t>(dci->m_symStart) << " which lasted for "
                 << static_cast<uint32_t>(dci->m_numSym) << " symbols finished");

    if (m_tryToPerformLbt)
    {
        TryToPerformLbt();
        m_tryToPerformLbt = false;
    }

    if (m_currSlotAllocInfo.m_varTtiAllocInfo.empty())
    {
        m_inFlightVarTti.reset();
        // end of slot: compute nextSlot without prematurely mutating m_currentSlot while still
        // inside the current slot (StartSlot updates m_currentSlot when the next slot begins).
        SfnSf nextSlot = m_currentSlot;
        nextSlot.Add(1);

        if (m_currentSlot.GetNumerology() != GetNumerology())
        {
            // Numerology changed mid-slot: avoid mixing GetSlotPeriod() of the new numerology
            // with nextSlot.Normalize() of the abandoned numerology, and immediately trigger
            // StartSlot() to restart on the new numerology timeline.
            m_startSlotEvent = Simulator::Schedule(Time(0), &NrUePhy::StartSlot, this, nextSlot);
        }
        else if (m_ntnTa)
        {
            ScheduleNtnStartSlot(nextSlot);
        }
        else
        {
            // During an inter-frequency / inter-numerology handover the UE re-tunes
            // to a different BWP PHY. The slot period (which is numerology-dependent)
            // and the m_lastSlotStart reference belong to the abandoned timeline, so
            // the next-slot start can resolve to a time in the past. Clamp such a
            // stale boundary to the current instant so the slot machine keeps
            // running on the target BWP instead of asserting; StartSlot() detects
            // the numerology change and cleanly re-stamps the loop from there.
            Time delay = m_lastSlotStart + GetSlotPeriod() - Simulator::Now();
            if (delay.IsStrictlyNegative())
            {
                NS_LOG_WARN("Clamping next-slot start "
                            << delay << " in the past to now, due to a BWP/numerology switch");
                delay = Time(0);
            }
            m_startSlotEvent = Simulator::Schedule(delay, &NrUePhy::StartSlot, this, nextSlot);
        }
    }
    else
    {
        VarTtiAllocInfo allocation = m_currSlotAllocInfo.m_varTtiAllocInfo.front();
        m_currSlotAllocInfo.m_varTtiAllocInfo.pop_front();
        m_inFlightVarTti = allocation.m_dci;

        Time nextVarTtiStart = GetSymbolPeriod() * allocation.m_dci->m_symStart;
        Time nextVarTtiTime = nextVarTtiStart + m_lastSlotStart;
        Time delay = nextVarTtiTime - Simulator::Now();

        // During an inter-frequency handover the UE re-tunes to a different BWP
        // PHY, whose m_lastSlotStart timeline is re-stamped by StartSlot(). A
        // VarTti that was in flight on the abandoned timeline can then resolve
        // to a start time slightly in the past, yielding a small negative delay.
        // Clamp such a stale allocation to the current instant so that it is
        // still processed (keeping the data plane alive across the handover)
        // without scheduling an event in the past.
        if (delay.IsStrictlyNegative())
        {
            NS_LOG_WARN("Clamping VarTti scheduled "
                        << delay << " in the past to now, due to a BWP/numerology switch");
            delay = Time(0);
        }
        delay = BoundVarTtiDurationToNtnSlot(delay);

        m_startVarTtiEvent =
            Simulator::Schedule(delay, &NrUePhy::StartVarTti, this, allocation.m_dci);
    }

    m_receptionEnabled = false;
}

void
NrUePhy::PhyDataPacketReceived(const Ptr<Packet>& p)
{
    Simulator::ScheduleWithContext(m_netDevice->GetNode()->GetId(),
                                   GetTbDecodeLatency(),
                                   &NrUePhySapUser::ReceivePhyPdu,
                                   m_phySapUser,
                                   p);
    // m_phySapUser->ReceivePhyPdu (p);
}

void
NrUePhy::SendDataChannels(const Ptr<PacketBurst>& pb,
                          const std::list<Ptr<NrControlMessage>>& ctrlMsg,
                          const std::shared_ptr<DciInfoElementTdma>& dci,
                          const Time& duration)
{
    m_sendDataChannelsEvent = EventId();
    if (pb->GetNPackets() > 0)
    {
        NrRadioBearerTag tag;
        if (!pb->GetPackets().front()->PeekPacketTag(tag))
        {
            NS_FATAL_ERROR("No radio bearer tag");
        }
    }

    m_spectrumPhy->StartTxDataFrames(pb, ctrlMsg, dci, duration);
}

void
NrUePhy::SendCtrlChannels(Time duration)
{
    m_spectrumPhy->StartTxUlControlFrames(m_ctrlMsgs, duration);
    m_ctrlMsgs.clear();
}

Ptr<NrDlCqiMessage>
NrUePhy::CreateDlCqiFeedbackMessage(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this);
    // Create DL CQI CTRL message
    Ptr<NrDlCqiMessage> msg = Create<NrDlCqiMessage>();
    msg->SetSourceBwpArfcn(DoGetArfcn());
    DlCqiInfo dlcqi;

    dlcqi.m_rnti = m_rnti;
    dlcqi.m_cqiType = DlCqiInfo::WB;

    std::vector<int> cqi;
    dlcqi.m_wbCqi = m_amc->CreateCqiFeedbackSiso(sinr, dlcqi.m_mcs);
    msg->SetDlCqi(dlcqi);

    m_cqiFeedbackTrace(m_rnti, dlcqi.m_wbCqi, dlcqi.m_mcs, 1);
    return msg;
}

void
NrUePhy::GenerateDlCqiReport(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this);
    // Allow SISO CQI generation while an armed DL TB is still completing RX_DATA in SpectrumPhy
    // even if EndVarTti already cleared m_receptionEnabled (e.g., sub-slot Doppler expansion).
    const bool hasActiveDlTb =
        m_receptionEnabled || (m_spectrumPhy && m_spectrumPhy->HasExpectedDlTb(m_rnti));
    if (m_ulConfigured && (m_rnti > 0) && hasActiveDlTb)
    {
        m_dlDataSinrTrace(GetCellId(), m_rnti, ComputeAvgSinr(sinr), GetBwpId());

        if (Simulator::Now() > m_wbCqiLast)
        {
            Ptr<NrDlCqiMessage> msg = CreateDlCqiFeedbackMessage(sinr);

            if (msg)
            {
                DoSendControlMessage(msg);
            }
        }
    }
}

void
NrUePhy::EnqueueDlHarqFeedback(const DlHarqInfo& m)
{
    NS_LOG_FUNCTION(this);
    // get the feedback from NrSpectrumPhy and send it through ideal PUCCH to gNB
    Ptr<NrDlHarqFeedbackMessage> msg = Create<NrDlHarqFeedbackMessage>();
    msg->SetSourceBwpArfcn(DoGetArfcn());
    msg->SetDlHarqFeedback(m);

    auto k1It = m_harqIdToK1Map.find(m.m_harqProcessId);
    const SfnSf dlSfn = (m.m_hasSfn && m.m_sfn.GetNumerology() == GetNumerology())
                            ? m.m_sfn
                            : m_currentSlot;

    NS_LOG_DEBUG("ReceiveNrDlHarqFeedback" << " Harq Process " << static_cast<uint32_t>(k1It->first)
                                           << " K1: " << k1It->second << " Frame " << dlSfn);

    Time event;
    if (m_ntnTa)
    {
        const SfnSf targetUlSlot = dlSfn.GetFutureSfnSf(k1It->second);
        const Time now = Simulator::Now();
        const Time ulOffset = m_ntnTa->GetTrueOneWayDelay() - m_ntnTa->GetTotalTa(now);
        // Schedule cleanly after paired UL BWP StartSlot(targetUlSlot) and before UlCtrl so
        // sub-microsecond UL offset drift over K1 cannot shift HARQ feedback out of targetUlSlot.
        const Time slotMargin =
            std::max(NanoSeconds(1), std::min(GetSymbolPeriod() / 4, MicroSeconds(2)));
        event = (GetSlotPeriod() * targetUlSlot.Normalize()) + ulOffset + slotMargin;
    }
    else
    {
        uint64_t remainingK1 = k1It->second;
        if (m_currentSlot.GetNumerology() == GetNumerology() && dlSfn < m_currentSlot)
        {
            const uint64_t slotLag = m_currentSlot.Normalize() - dlSfn.Normalize();
            remainingK1 = (k1It->second > slotLag) ? (k1It->second - slotLag) : 0;
        }
        event = m_lastSlotStart + (GetSlotPeriod() * remainingK1);
    }
    const uint64_t resetGen = m_resetGeneration;
    if (event <= Simulator::Now())
    {
        Simulator::ScheduleNow(&NrUePhy::SendScheduledDlHarqFeedback, this, msg, resetGen);
    }
    else
    {
        Simulator::Schedule(event - Simulator::Now(),
                            &NrUePhy::SendScheduledDlHarqFeedback,
                            this,
                            msg,
                            resetGen);
    }
}

void
NrUePhy::SendScheduledDlHarqFeedback(Ptr<NrDlHarqFeedbackMessage> msg, uint64_t resetGeneration)
{
    NS_LOG_FUNCTION(this << resetGeneration);
    if (resetGeneration != m_resetGeneration)
    {
        NS_LOG_INFO("HARQ feedback of RNTI " << msg->GetDlHarqFeedback().m_rnti
                                             << " dropped: PHY was reset after DL reception");
        return;
    }
    SendDlHarqFeedback(msg);
}

void
NrUePhy::SendDlHarqFeedback(Ptr<NrDlHarqFeedbackMessage> msg)
{
    NS_LOG_FUNCTION(this);
    // The PHY may have left the cell of the transmission since it was received
    if (msg->GetDlHarqFeedback().m_rnti != m_rnti)
    {
        NS_LOG_INFO("HARQ feedback of RNTI " << msg->GetDlHarqFeedback().m_rnti
                                             << " dropped: the PHY has RNTI " << m_rnti);
        return;
    }
    if (m_ntnTa && m_netDevice)
    {
        std::list<Ptr<NrControlMessage>> ctrlList{msg};
        DynamicCast<NrUeNetDevice>(m_netDevice)->RouteOutgoingCtrlMsgs(ctrlList, GetBwpId());
        return;
    }
    DoSendControlMessageNow(msg);
}

void
NrUePhy::SetNtnTimingAdvance(Ptr<NrNtnTimingAdvance> ntnTa)
{
    m_ntnTa = ntnTa;
}

Ptr<NrNtnTimingAdvance>
NrUePhy::GetNtnTimingAdvance() const
{
    return m_ntnTa;
}

Time
NrUePhy::GetNtnRaWindowOffset() const
{
    if (!m_ntnTa)
    {
        return Time(0);
    }
    return m_ntnTa->GetTotalTa(Simulator::Now());
}

void
NrUePhy::SetCam(const Ptr<NrChAccessManager>& cam)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(cam != nullptr);
    m_cam = cam;
    m_cam->SetAccessGrantedCallback(
        std::bind(&NrUePhy::ChannelAccessGranted, this, std::placeholders::_1));
    m_cam->SetAccessDeniedCallback(std::bind(&NrUePhy::ChannelAccessDenied, this));
}

const SfnSf&
NrUePhy::GetCurrentSfnSf() const
{
    return m_currentSlot;
}

uint16_t
NrUePhy::GetRnti() const
{
    return m_rnti;
}

void
NrUePhy::DoResetHarq()
{
    NS_LOG_FUNCTION(this);
    ++m_resetGeneration;
    m_harqIdToK1Map.clear();
    m_sendDataChannelsEvent.Cancel();
    m_packetBurstMap.clear();
    m_receptionEnabled = false;
    if (m_rnti != 0)
    {
        ClearRntiSlotAllocInfo(m_rnti);
        std::erase_if(m_currSlotAllocInfo.m_varTtiAllocInfo, [this](const VarTtiAllocInfo& alloc) {
            return alloc.m_dci && alloc.m_dci->m_type != DciInfoElementTdma::CTRL &&
                   alloc.m_dci->m_rnti == m_rnti;
        });
        if (m_inFlightVarTti && m_inFlightVarTti->m_type != DciInfoElementTdma::CTRL &&
            m_inFlightVarTti->m_rnti == m_rnti)
        {
            m_inFlightVarTti.reset();
        }
    }
    if (m_spectrumPhy)
    {
        m_spectrumPhy->ResetHarq();
    }
}

void
NrUePhy::DoReset()
{
    NS_LOG_FUNCTION(this);
    DoResetHarq();
    m_raPreambleId = 255; // value out of range
    m_isConnected = false;
    m_monitorsRadioLink = false;
    m_hasReportedTa = false;
    m_lastReportedTa = Seconds(0);
    m_lastTaReportTime = Time::Min();
    m_hasSib19 = false;
    m_lastSib19 = NrRrcSap::SystemInformationBlockType19{};
    m_lastSib19RxTime = Time::Min();
    m_sib19PeriodEst = Seconds(0);
    m_inFlightVarTti.reset();
    m_hasDeferredUlCtrlMsgs = false;
    m_sendDataChannelsEvent.Cancel();
    if (m_hdFddRfState)
    {
        m_hdFddRfState->recentUlTx.clear();
        m_hdFddRfState->recentDlRx.clear();
    }
    ResetCsiMeasurements();
    if (m_rnti != 0)
    {
        ClearRntiSlotAllocInfo(m_rnti);
    }
    PurgeStaleSlotAllocInfo();
    m_packetBurstMap.clear();
    m_ctrlMsgs.clear();
    // The PHY leaves its cell: it has no RNTI until the RRC gives it one
    // again, so the DCIs that cell still sends to the UE are ignored, and the
    // control messages queued for the slots ahead (e.g. HARQ feedback) are
    // dropped. Their UL carrier may no longer be the one of this PHY.
    m_rnti = 0;
    if (m_spectrumPhy)
    {
        m_spectrumPhy->SetRnti(0);
    }
    InitializeMessageList();
}

void
NrUePhy::ResetCsiMeasurements()
{
    NS_LOG_FUNCTION(this);
    m_csiRsMimoSignal = {};
    m_avgIntCovMat = {};
}

void
NrUePhy::DoStartCellSearch(uint16_t arfcn)
{
    NS_LOG_FUNCTION(this << arfcn);
    InitializeMessageList();
    DoSetInitialBandwidth();
}

void
NrUePhy::DoSynchronizeWithGnb(uint16_t cellId, uint16_t arfcn)
{
    NS_LOG_FUNCTION(this << cellId << arfcn);
    DoSynchronizeWithGnb(cellId);
}

void
NrUePhy::DoSetPa(double pa)
{
    NS_LOG_FUNCTION(this << pa);
}

void
NrUePhy::DoSetRsrpFilterCoefficient(uint8_t rsrpFilterCoefficient)
{
    NS_LOG_FUNCTION(this << +rsrpFilterCoefficient);
}

void
NrUePhy::DoSynchronizeWithGnb(uint16_t cellId)
{
    NS_LOG_FUNCTION(this << cellId);
    if (GetCellId() != cellId)
    {
        m_receptionEnabled = false;
        m_sendDataChannelsEvent.Cancel();
        if (m_spectrumPhy)
        {
            m_spectrumPhy->AbortActiveRxTx();
        }
    }
    DoSetCellId(cellId);
    ResetCsiMeasurements();
    DoSetInitialBandwidth();
}

BeamId
NrUePhy::GetBeamId([[maybe_unused]] uint16_t rnti) const
{
    NS_LOG_FUNCTION(this);
    // That's a bad specification: the UE PHY doesn't know anything about its beam id.
    NS_FATAL_ERROR("ERROR");
}

void
NrUePhy::ScheduleStartEventLoop(uint32_t nodeId, uint16_t frame, uint8_t subframe, uint16_t slot)
{
    NS_LOG_FUNCTION(this);
    Simulator::ScheduleWithContext(nodeId,
                                   MilliSeconds(0),
                                   &NrUePhy::StartEventLoop,
                                   this,
                                   frame,
                                   subframe,
                                   slot);
}

void
NrUePhy::ReportRsReceivedPower(const SpectrumValue& rsReceivedPower)
{
    NS_LOG_FUNCTION(this << rsReceivedPower);
    m_rsrp = 10 * log10(Integral(rsReceivedPower)) + 30;
    NS_LOG_DEBUG("RSRP value updated: " << m_rsrp << " dBm");

    if (m_enableUplinkPowerControl)
    {
        m_powerControl->SetLoggingInfo(GetCellId(), m_rnti);
        m_powerControl->SetRsrp(m_rsrp);
    }
}

void
NrUePhy::ReceivePss(uint16_t cellId, const Ptr<SpectrumValue>& p)
{
    NS_LOG_FUNCTION(this);

    double sum = 0.0;
    uint16_t nRB = 0;

    uint32_t subcarrierSpacing;
    subcarrierSpacing = 15000 * static_cast<uint32_t>(std::pow(2, GetNumerology()));

    Values::const_iterator itPi;
    for (itPi = p->ConstValuesBegin(); itPi != p->ConstValuesEnd(); itPi++)
    {
        // convert PSD [W/Hz] to linear power [W] for the single RE
        double powerTxW = (*itPi) * subcarrierSpacing;
        sum += powerTxW;
        nRB++;
    }

    // Instantaneous RSRP in linear mW per RE. A zero-power sample (e.g. a fully
    // nulled beamforming cross-link) carries no detectable PSS: skip it rather
    // than store it, since its dB value (-inf) would poison every average and
    // Layer-3 filter it enters downstream.
    double rsrp = 1000.0 * (sum / static_cast<double>(nRB));
    if (rsrp <= 0.0)
    {
        return;
    }

    NS_LOG_DEBUG("RSRP value updated: " << 10 * log10(rsrp) << " dBm"
                                        << " for Cell Id: " << cellId << " RNTI: " << m_rnti);

    // store RSRP measurements
    auto itMeasMap = m_ueMeasurementsMap.find(cellId);
    if (itMeasMap == m_ueMeasurementsMap.end())
    {
        // insert new entry
        UeMeasurementsElement newEl;
        newEl.rsrpSum = rsrp;
        newEl.rsrpNum = 1;
        newEl.rsrqSum = 0;
        newEl.rsrqNum = 0;

        NS_LOG_DEBUG("New RSRP entry for Cell Id: " << cellId << " RNTI: " << m_rnti
                                                    << " RSRP: " << newEl.rsrpSum << " mW"
                                                    << " number of entries: " << +newEl.rsrpNum);

        m_ueMeasurementsMap.insert(std::pair<uint16_t, UeMeasurementsElement>(cellId, newEl));
    }
    else
    {
        (*itMeasMap).second.rsrpSum += rsrp;
        (*itMeasMap).second.rsrpNum++;

        NS_LOG_DEBUG("Update RSRP entry for Cell Id: "
                     << cellId << " RNTI: " << m_rnti
                     << " RSRP Sum: " << (*itMeasMap).second.rsrpSum << " mW"
                     << " number of entries: " << +((*itMeasMap).second.rsrpNum));
    }
}

void
NrUePhy::SetGenieRsrpCallback(Callback<std::map<uint16_t, double>> cb)
{
    NS_LOG_FUNCTION(this);
    m_genieRsrpCallback = cb;
}

void
NrUePhy::ReportUeMeasurements()
{
    NS_LOG_FUNCTION(this);

    if (!m_genieRsrpCallback.IsNull())
    {
        // Keep the PSS-measured serving cell entry intact (it reflects the
        // locked-beam signal that drives SINR / RLF), and replace neighbor
        // entries with genie best-beam estimates. The genie values are in
        // a different absolute reference than PSS-derived dBm (see
        // NrInitialAssociation::ComputeMaxRsrp), so anchor the scale
        // by computing an offset between PSS-serving and genie-serving and
        // shifting all reported neighbors by that offset. This preserves
        // the genie-computed relative deltas between cells while keeping
        // A3's serving anchor consistent with the real signal magnitude.
        const uint16_t servingCellId = GetCellId();
        auto genie = m_genieRsrpCallback();
        auto servingIt = m_ueMeasurementsMap.find(servingCellId);
        auto genieServingIt = genie.find(servingCellId);
        if (servingIt != m_ueMeasurementsMap.end() && genieServingIt != genie.end() &&
            servingIt->second.rsrpNum > 0)
        {
            const double pssServingRsrp =
                10 *
                log10(servingIt->second.rsrpSum / static_cast<double>(servingIt->second.rsrpNum));
            const double offset = pssServingRsrp - genieServingIt->second;
            for (auto it = m_ueMeasurementsMap.begin(); it != m_ueMeasurementsMap.end();)
            {
                if (it->first != servingCellId)
                {
                    it = m_ueMeasurementsMap.erase(it);
                }
                else
                {
                    ++it;
                }
            }
            for (const auto& kv : genie)
            {
                if (kv.first == servingCellId)
                {
                    continue;
                }
                UeMeasurementsElement el;
                el.rsrpSum = std::pow(10.0, (kv.second + offset) / 10.0); // dBm -> linear mW
                el.rsrpNum = 1;
                el.rsrqSum = 0;
                el.rsrqNum = 0;
                m_ueMeasurementsMap[kv.first] = el;
            }
        }
    }

    NrUeCphySapUser::UeMeasurementsParameters ret{};

    // Carrier RSSI (per resource element, linear W) used to derive a real RSRQ below:
    // the total received power = sum of every measured cell's RS power plus thermal noise.
    // RSRP measures one cell's signal; RSSI captures the inter-cell interference + noise, so
    // RSRQ = RSRP/RSSI is the interference-aware quality the RSRP-only measurement lacked.
    double rssiPerReLin = 0.0;
    const auto scsHz = static_cast<double>(GetSubcarrierSpacing());
    if (scsHz > 0.0)
    {
        // thermal noise per subcarrier: kB*T (=-174 dBm/Hz at 290 K) * SCS * noise figure
        constexpr double kBT = 1.38064852e-23 * 290.0; // W/Hz
        rssiPerReLin += kBT * scsHz * std::pow(10.0, GetNoiseFigure() / 10.0);
    }
    for (const auto& kv : m_ueMeasurementsMap)
    {
        if (kv.second.rsrpNum > 0)
        {
            // rsrpSum is linear mW; convert the average to W
            rssiPerReLin += kv.second.rsrpSum / static_cast<double>(kv.second.rsrpNum) / 1000.0;
        }
    }

    std::map<uint16_t, UeMeasurementsElement>::iterator it;
    for (it = m_ueMeasurementsMap.begin(); it != m_ueMeasurementsMap.end(); it++)
    {
        double avg_rsrp;
        double avg_rsrq = 0;
        if ((*it).second.rsrpNum != 0)
        {
            // Samples are accumulated in linear power so that occasional
            // deep-null sidelobe samples (PSS received while the gNB's analog
            // beam points at another UE) do not dominate the average the way
            // they would in a dB-domain mean.
            avg_rsrp = 10 * log10((*it).second.rsrpSum / static_cast<double>((*it).second.rsrpNum));
            // RSRQ = SUBCARRIERS_PER_RB * RSRP / RSSI (per RE): this cell's RS power relative
            // to the total received power (all cells + noise). Interference-aware -- a strong
            // cell in a crowded/interfered zone scores low. (Previously hardcoded to 0 dB.)
            if (rssiPerReLin > 0.0)
            {
                const double rsrpLin = std::pow(10.0, (avg_rsrp - 30.0) / 10.0);
                avg_rsrq = 10.0 * std::log10(rsrpLin / (NrSpectrumValueHelper::SUBCARRIERS_PER_RB *
                                                        rssiPerReLin));
            }
        }
        else
        {
            NS_LOG_WARN(" RSRP nSamples is zero!");
            avg_rsrp = 0;
        }

        NS_LOG_DEBUG(" Report UE Measurements for CellId "
                     << (*it).first << " Reporting UE " << m_rnti << " Av. RSRP " << avg_rsrp
                     << " (nSamples " << +((*it).second.rsrpNum) << ")"
                     << " BwpID " << GetBwpId());

        m_reportRsrpTrace(GetCellId(), m_imsi, m_rnti, avg_rsrp, GetBwpId());

        NrUeCphySapUser::UeMeasurementsElement newEl;
        newEl.m_cellId = (*it).first;
        newEl.m_rsrp = avg_rsrp;
        newEl.m_rsrq = avg_rsrq; // interference-aware RSRQ (RSRP/RSSI), computed above
        ret.m_ueMeasurementsList.push_back(newEl);
        ret.m_componentCarrierId = GetBwpId();

        m_reportUeMeasurements(m_rnti,
                               (*it).first,
                               avg_rsrp,
                               avg_rsrq,
                               (*it).first == GetCellId(),
                               ret.m_componentCarrierId);
    }

    // report to RRC
    if (m_ueCphySapUser)
    {
        m_ueCphySapUser->ReportUeMeasurements(ret);
    }

    m_ueMeasurementsMap.clear();
    Simulator::Schedule(m_ueMeasurementsFilterPeriod, &NrUePhy::ReportUeMeasurements, this);
}

void
NrUePhy::SetCsiFeedbackType(uint8_t csiFeedbackType)
{
    m_csiFeedbackType = csiFeedbackType;
}

void
NrUePhy::ReportDlCtrlSinr(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this);
    uint32_t rbUsed = 0;
    double sinrSum = 0.0;

    for (uint32_t i = 0; i < sinr.GetValuesN(); i++)
    {
        double currentSinr = sinr.ValuesAt(i);
        if (currentSinr != 0)
        {
            rbUsed++;
            sinrSum += currentSinr;
        }
    }

    NS_ASSERT(rbUsed);
    m_ctrlSinrForRlf = sinr;
    m_dlCtrlSinrTrace(GetCellId(), m_rnti, sinrSum / rbUsed, GetBwpId());

    // trigger RLF detection only when this PHY monitors the radio link of an
    // active RRC connection and RLF detection attribute is set to true
    if (m_monitorsRadioLink && m_enableRlfDetection)
    {
        RlfDetection(10 * log10(ComputeAvgSinr(m_ctrlSinrForRlf)));
    }
}

uint8_t
NrUePhy::ComputeCqi(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this);
    uint8_t mcs; // it is initialized by AMC in the following call
    uint8_t wbCqi = m_amc->CreateCqiFeedbackSiso(sinr, mcs);
    return wbCqi;
}

void
NrUePhy::StartEventLoop(uint16_t frame, uint8_t subframe, uint16_t slot)
{
    NS_LOG_FUNCTION(this);

    if (GetChannelBandwidth() == 0)
    {
        NS_LOG_INFO("Initial bandwidth not set, configuring the default one for Cell ID: "
                    << GetCellId() << ", RNTI: " << GetRnti() << ", BWP ID: " << GetBwpId());
        if (GetSubcarrierSpacing() == 0)
        {
            NS_LOG_INFO("No numerology was set, assuming numerology 0 for Cell ID: "
                        << GetCellId() << ", RNTI: " << GetRnti() << ", BWP ID: " << GetBwpId());
            SetNumerology(0);
        }
        DoSetInitialBandwidth();
    }

    NS_LOG_INFO("PHY starting. Configuration: "
                << std::endl
                << "\t TxPower: " << m_txPower << " dBm" << std::endl
                << "\t NoiseFigure: " << m_noiseFigure << std::endl
                << "\t TbDecodeLatency: " << GetTbDecodeLatency().GetMicroSeconds() << " us "
                << std::endl
                << "\t Numerology: " << GetNumerology() << std::endl
                << "\t SymbolsPerSlot: " << GetSymbolsPerSlot() << std::endl
                << "\t Pattern: " << NrPhy::GetPattern(m_tddPattern) << std::endl
                << "Attached to physical channel: " << std::endl
                << "\t Channel bandwidth: " << GetChannelBandwidth() << " Hz" << std::endl
                << "\t Channel central freq: " << GetCentralFrequency() << " Hz" << std::endl
                << "\t Num. RB: " << GetRbNum());
    m_eventLoopStarted = true;
    SfnSf startSlot(frame, subframe, slot, GetNumerology());
    if (m_ntnTa)
    {
        const Time now = Simulator::Now();
        m_ntnTa->RecordOneWayDelaySample();
        Time targetStart = GetNtnTargetSlotStart(startSlot, now);
        while (targetStart < now)
        {
            startSlot.Add(1);
            targetStart = GetNtnTargetSlotStart(startSlot, now);
        }
        ScheduleNtnStartSlot(startSlot);
        return;
    }
    StartSlot(startSlot);
}

void
NrUePhy::DoSetInitialBandwidth()
{
    NS_LOG_FUNCTION(this);
    // configure initial bandwidth to 6 RBs, numerology 0
    double initialBandwidthHz =
        6 * GetSubcarrierSpacing() * NrSpectrumValueHelper::SUBCARRIERS_PER_RB;
    // divided by 100*1000 because the parameter should be in 100KHz
    uint16_t initialBandwidthIn100KHz = ceil(initialBandwidthHz / (100 * 1000));
    // account for overhead that will be reduced when determining real BW
    uint16_t initialBandwidthWithOverhead = initialBandwidthIn100KHz / (1 - GetRbOverhead());

    NS_ABORT_MSG_IF(initialBandwidthWithOverhead == 0,
                    " Initial bandwidth could not be set. Parameters provided are: "
                    "\n dlBandwidthInRBNum = "
                        << 6 << "\n m_subcarrierSpacing = " << GetSubcarrierSpacing()
                        << "\n NrSpectrumValueHelper::SUBCARRIERS_PER_RB  = "
                        << (unsigned)NrSpectrumValueHelper::SUBCARRIERS_PER_RB
                        << "\n m_rbOh = " << GetRbOverhead());

    DoSetDlBandwidth(initialBandwidthWithOverhead);
}

uint16_t
NrUePhy::DoGetCellId() const
{
    return GetCellId();
}

void
NrUePhy::DoSetDlBandwidth(uint16_t dlBandwidth)
{
    NS_LOG_FUNCTION(this << +dlBandwidth);

    const auto rbNum = GetRbNum();
    SetChannelBandwidth(dlBandwidth);
    if (GetRbNum() != rbNum)
    {
        ResetCsiMeasurements();
    }

    NS_LOG_DEBUG("PHY reconfiguring. Result: "
                 << std::endl
                 << "\t TxPower: " << m_txPower << " dBm" << std::endl
                 << "\t NoiseFigure: " << m_noiseFigure << std::endl
                 << "\t TbDecodeLatency: " << GetTbDecodeLatency().GetMicroSeconds() << " us "
                 << std::endl
                 << "\t Numerology: " << GetNumerology() << std::endl
                 << "\t SymbolsPerSlot: " << GetSymbolsPerSlot() << std::endl
                 << "\t Pattern: " << NrPhy::GetPattern(m_tddPattern) << std::endl
                 << "Attached to physical channel: " << std::endl
                 << "\t Channel bandwidth: " << GetChannelBandwidth() << " Hz" << std::endl
                 << "\t Channel central freq: " << GetCentralFrequency() << " Hz" << std::endl
                 << "\t Num. RB: " << GetRbNum());
}

void
NrUePhy::DoConfigureUplink(uint16_t arfcn, uint8_t ulBandwidth)
{
    NS_LOG_FUNCTION(this << arfcn << +ulBandwidth);
    // Ignore this; should be equal to dlBandwidth
    m_ulConfigured = true;
}

void
NrUePhy::DoConfigureReferenceSignalPower(int8_t referenceSignalPower)
{
    NS_LOG_FUNCTION(this << referenceSignalPower);
    m_powerControl->ConfigureReferenceSignalPower(referenceSignalPower);
}

void
NrUePhy::DoSetRnti(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    if (m_spectrumPhy)
    {
        m_spectrumPhy->SetRnti(rnti);
    }
    m_rnti = rnti;
    if (m_rnti > 0 && m_ntnTa && HasUlSlot())
    {
        SendNtnTaReport();
    }
}

void
NrUePhy::DoSetTransmissionMode(uint8_t txMode)
{
    NS_LOG_FUNCTION(this << +txMode);
}

void
NrUePhy::DoSetSrsConfigurationIndex(uint16_t srcCi)
{
    NS_LOG_FUNCTION(this << srcCi);
}

void
NrUePhy::SetPhySapUser(NrUePhySapUser* ptr)
{
    m_phySapUser = ptr;
}

void
NrUePhy::NotifyConnectionSuccessful()
{
    m_isConnected = true;
    // Initialize the parameters for radio link failure detection
    InitializeRlfParams();
    if (m_rnti > 0 && m_ntnTa && HasUlSlot())
    {
        SendNtnTaReport();
    }
}

void
NrUePhy::DoResetPhyAfterRlf()
{
    NS_LOG_FUNCTION(this);
    ClearRntiSlotAllocInfo(m_rnti);
    DoSetCellId(0);
    DoReset();
}

void
NrUePhy::DoResetRlfParams()
{
    NS_LOG_FUNCTION(this);
    InitializeRlfParams();
}

void
NrUePhy::DoStartInSyncDetection()
{
    NS_LOG_FUNCTION(this);
    // indicates that the downlink radio link quality has to be monitored for in-sync indications
    m_downlinkInSync = false;
}

void
NrUePhy::DoStartRadioLinkMonitoring()
{
    NS_LOG_FUNCTION(this);
    m_monitorsRadioLink = true;
    InitializeRlfParams();
}

Time
NrUePhy::DoGetLastDciTime() const
{
    return m_lastDciTime;
}

void
NrUePhy::DoStopRadioLinkMonitoring()
{
    NS_LOG_FUNCTION(this);
    m_monitorsRadioLink = false;
}

void
NrUePhy::InitializeRlfParams()
{
    NS_LOG_FUNCTION(this);
    m_numOfSubframes = 0;
    m_sinrDbFrame = 0;
    m_numOfFrames = 0;
    m_downlinkInSync = true;
}

void
NrUePhy::RlfDetection(double sinrDb)
{
    NS_LOG_FUNCTION(this << sinrDb);
    m_sinrDbFrame += sinrDb;
    m_numOfSubframes++;
    NS_LOG_LOGIC("No of Subframes: " << m_numOfSubframes
                                     << " UE synchronized: " << m_downlinkInSync);
    // check for out_of_sync indications first when UE is both DL and UL synchronized
    // m_downlinkInSync=true indicates that the evaluation is for out-of-sync indications
    if (m_downlinkInSync && m_numOfSubframes == 10)
    {
        /**
         * For every frame, if the downlink radio link quality(avg SINR)
         * is less than the threshold Qout, then the frame cannot be decoded
         */
        if ((m_sinrDbFrame / m_numOfSubframes) < m_qOut)
        {
            m_numOfFrames++; // increment the counter if a frame cannot be decoded
            NS_LOG_LOGIC("No of Frames which cannot be decoded: " << m_numOfFrames);
        }
        else
        {
            /**
             * If the downlink radio link quality(avg SINR) is greater
             * than the threshold Qout, then the frame counter is reset
             * since only consecutive frames should be considered.
             */
            NS_LOG_INFO("Resetting frame counter at phy. Current value = " << m_numOfFrames);
            m_numOfFrames = 0;
            // Also reset the sync indicator counter at RRC
            m_ueCphySapUser->ResetSyncIndicationCounter();
        }
        m_numOfSubframes = 0;
        m_sinrDbFrame = 0;
    }
    /**
     * Once the number of consecutive frames which cannot be decoded equals
     * the Qout evaluation period (i.e 200ms), then an out-of-sync indication
     * is sent to the RRC layer
     */
    if (m_downlinkInSync && (m_numOfFrames * 10) == m_numOfQoutEvalSf)
    {
        NS_LOG_LOGIC("At " << Simulator::Now().As(Time::MS)
                           << " ms UE PHY sending out of sync indication to UE RRC layer");
        m_ueCphySapUser->NotifyOutOfSync();
        m_numOfFrames = 0;
    }
    // check for in_sync indications when T310 timer is started
    // m_downlinkInSync=false indicates that the evaluation is for in-sync indications
    if (!m_downlinkInSync && m_numOfSubframes == 10)
    {
        /**
         * For every frame, if the downlink radio link quality(avg SINR)
         * is greater than the threshold Qin, then the frame can be
         * successfully decoded.
         */
        if ((m_sinrDbFrame / m_numOfSubframes) > m_qIn)
        {
            m_numOfFrames++; // increment the counter if a frame can be decoded
            NS_LOG_LOGIC("No of Frames successfully decoded: " << m_numOfFrames);
        }
        else
        {
            /**
             * If the downlink radio link quality(avg SINR) is less
             * than the threshold Qin, then the frame counter is reset
             * since only consecutive frames should be considered
             */
            m_numOfFrames = 0;
            // Also reset the sync indicator counter at RRC
            m_ueCphySapUser->ResetSyncIndicationCounter();
        }
        m_numOfSubframes = 0;
        m_sinrDbFrame = 0;
    }
    /**
     * Once the number of consecutive frames which can be decoded equals the Qin evaluation period
     * (i.e 100ms), then an in-sync indication is sent to the RRC layer
     */
    if (!m_downlinkInSync && (m_numOfFrames * 10) == m_numOfQinEvalSf)
    {
        NS_LOG_LOGIC("At " << Simulator::Now().As(Time::MS)
                           << " ms UE PHY sending in sync indication to UE RRC layer");
        m_ueCphySapUser->NotifyInSync();
        m_numOfFrames = 0;
    }
}

void
NrUePhy::DoSetImsi(uint64_t imsi)
{
    NS_LOG_FUNCTION(this);
    m_imsi = imsi;
}

void
NrUePhy::GenerateDlCqiReportMimo(const NrMimoSignal& rxSignal,
                                 NrPmSearch::PmiUpdate pmiUpdateParams)
{
    NS_LOG_FUNCTION(this);
    // Adopted from NrUePhy::GenerateDlCqiReport: CQI feedback requires properly configured UE
    if (!m_ulConfigured || (m_rnti == 0))
    {
        return;
    }

    // Create DL CQI message for CQI, PMI, and RI. PMI values are updated only if specified by
    // pmiUpdateParams, otherwise assume same PMI values as during last CQI feedback
    auto cqi = m_pmSearch->CreateCqiFeedbackMimo(rxSignal, pmiUpdateParams);
    auto dlcqi = DlCqiInfo{
        .m_rnti = m_rnti,
        .m_ri = cqi.m_rank,
        .m_cqiType = cqi.m_cqiType,
        .m_wbCqi = cqi.m_wbCqi,
        .m_wbPmi = cqi.m_wbPmi,
        .m_sbCqis = cqi.m_sbCqis,
        .m_sbPmis = cqi.m_sbPmis,
        .m_mcs = cqi.m_mcs,
        .m_optPrecMat = cqi.m_optPrecMat,
    };

    m_cqiFeedbackTrace(m_rnti, cqi.m_wbCqi, cqi.m_mcs, cqi.m_rank);

    auto msg = Create<NrDlCqiMessage>();
    msg->SetSourceBwpArfcn(DoGetArfcn());
    msg->SetDlCqi(dlcqi);

    DoSendControlMessage(msg);
}

uint8_t
NrUePhy::GetCsiFeedbackType() const
{
    return m_csiFeedbackType;
}

void
NrUePhy::CsiRsReceived(const std::vector<MimoSignalChunk>& csiRsMimoSignal)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(csiRsMimoSignal.size() == 1);
    m_csiRsMimoSignal = NrMimoSignal(csiRsMimoSignal);
    m_lastCsiRsMimoSignalTime = Simulator::Now();
}

void
NrUePhy::GenerateCsiRsCqi()
{
    NS_LOG_FUNCTION(this);

    if (!m_isConnected)
    {
        NS_LOG_DEBUG("UE is disconnected, so not transmitting any CSI feedback.");
        return;
    }
    if (m_csiRsMimoSignal.m_chanMat.GetSize() == 0)
    {
        NS_LOG_DEBUG("The CSI-RS was discarded by a cell or bandwidth change.");
        return;
    }
    NrMimoSignal csiFeedbackSignal = m_csiRsMimoSignal;
    // if there is some old interference information use it,
    // otherwise, just use the plain CSI-RS signal for the CQI feedback
    // (i.e., no interference information). This may happen before any
    // PDSCH for this UE is scheduled, and CSI-IM is disabled.
    if (m_avgIntCovMat.GetSize() != 0)
    {
        csiFeedbackSignal.m_covMat = m_avgIntCovMat;
    }
    TriggerDlCqiGeneration(csiFeedbackSignal, NrPmSearch::PmiUpdate(true, true));
}

void
NrUePhy::CsiImEnded(const std::vector<MimoSignalChunk>& csiImSignalChunks)
{
    NS_LOG_FUNCTION(this);

    if (!m_isConnected)
    {
        NS_LOG_DEBUG("UE is disconnected, so not transmitting any CSI feedback.");
        return;
    }

    // Combine multiple CSI-IM signal chunks into a single channel,
    // and interference covariance
    auto csiFeedbackSignal = NrMimoSignal(csiImSignalChunks);
    CalcAvgIntCovMat(&m_avgIntCovMat, csiFeedbackSignal.m_covMat);
    // CSI-IM does not have RX spectrum channel matrix, because it only contains the interference
    // hence the channel spectrum matrix to be used is from CSI-RS signal
    if (m_csiRsMimoSignal.m_chanMat.GetSize() == 0)
    {
        NS_LOG_DEBUG("The CSI-RS of this CSI-IM was discarded by a cell or bandwidth change.");
        return;
    }
    if (m_alphaCovMat != 1)
    {
        csiFeedbackSignal.m_covMat = m_avgIntCovMat;
    }
    csiFeedbackSignal.m_chanMat = m_csiRsMimoSignal.m_chanMat;
    csiFeedbackSignal.m_feederSnrLinear = m_csiRsMimoSignal.m_feederSnrLinear;
    csiFeedbackSignal.m_residualCfoHz = m_csiRsMimoSignal.m_residualCfoHz;
    csiFeedbackSignal.m_subcarrierSpacingHz = m_csiRsMimoSignal.m_subcarrierSpacingHz;
    TriggerDlCqiGeneration(csiFeedbackSignal, NrPmSearch::PmiUpdate(true, true));
}

void
NrUePhy::PdschMimoReceived(const std::vector<MimoSignalChunk>& pdschMimoChunks)
{
    NS_LOG_FUNCTION(this);

    if (!m_isConnected)
    {
        NS_LOG_DEBUG("UE is disconnected, so not transmitting any CSI feedback.");
        return;
    }

    // Combine multiple signal chunks into a single channel matrix and interference covariance
    auto csiFeedbackSignal = NrMimoSignal(pdschMimoChunks);
    // if alpha != 1, calculate the interference covariance moving average
    CalcAvgIntCovMat(&m_avgIntCovMat, csiFeedbackSignal.m_covMat);
    if (m_alphaCovMat != 1)
    {
        csiFeedbackSignal.m_covMat = m_avgIntCovMat;
    }
    // if CSI-RS enabled, use the spectrum channel matrix from CSI-RS signal, once the UE
    // received a CSI-RS since it connected to the cell
    if ((m_csiFeedbackType & CQI_CSI_RS) && m_csiRsMimoSignal.m_chanMat.GetSize() != 0)
    {
        csiFeedbackSignal.m_chanMat = m_csiRsMimoSignal.m_chanMat;
    }

    // CSI-RS slot, or PDSCH only based CQI feedback
    // Determine if an update to wideband or subband PMI is needed and possible
    auto pmiUpdateParams = CheckUpdatePmi();
    TriggerDlCqiGeneration(csiFeedbackSignal, pmiUpdateParams);
}

void
NrUePhy::TriggerDlCqiGeneration(const NrMimoSignal& csiFeedbackSignal,
                                NrPmSearch::PmiUpdate pmiUpdateParams)
{
    NS_LOG_FUNCTION(this);
    if (m_pmSearch)
    {
        GenerateDlCqiReportMimo(csiFeedbackSignal, pmiUpdateParams);
    }
    else
    {
        // Interference whitening: normalize the signal such that interference + noise covariance
        // matrix is the identity matrix
        auto intfNormChanMat = csiFeedbackSignal.CalcIntfNormChannel();
        // Create a dummy precoding matrix
        ComplexMatrixArray precMat = ComplexMatrixArray(
            csiFeedbackSignal.m_chanMat.GetNumCols(),
            csiFeedbackSignal.m_chanMat.GetNumRows(),
            csiFeedbackSignal.m_chanMat.GetNumPages(),
            std::valarray<std::complex<double>>(std::complex<double>(1.0, 0.0),
                                                csiFeedbackSignal.m_chanMat.GetSize()));

        NrSinrMatrix sinrMatrix = intfNormChanMat.ComputeSinrForPrecoding(precMat);
        GenerateDlCqiReport(sinrMatrix.GetVectorizedSpecVal());
    }
}

void
NrUePhy::CalcAvgIntCovMat(NrCovMat* avgIntCovMat, const NrCovMat& newCovMat) const
{
    NS_LOG_FUNCTION(this);
    if (avgIntCovMat->GetSize() == 0)
    {
        *avgIntCovMat = ComplexMatrixArray(newCovMat.GetNumRows(),
                                           newCovMat.GetNumCols(),
                                           newCovMat.GetNumPages());
    }

    *avgIntCovMat = newCovMat * std::complex<double>{m_alphaCovMat, 0.0} +
                    *avgIntCovMat * std::complex<double>{1 - m_alphaCovMat, 0.0};
}

NrPmSearch::PmiUpdate
NrUePhy::CheckUpdatePmi()
{
    // This implementation only checks if sufficient time has passed since the last update.
    // TODO: Improve following logic that defines when to update wideband and/or
    // subband PMIs for two-stage codebooks. The algorithm must allow managing the computational
    // complexity of PMI updates, and take into account availability of PUCCH/PUSCH resources for
    // sending PMI.
    auto pmiUpdate = NrPmSearch::PmiUpdate{};
    auto now = Simulator::Now();
    if (now > m_wbPmiLastUpdate + m_wbPmiUpdateInterval)
    {
        pmiUpdate.updateWb = true;
        m_wbPmiLastUpdate = now;
    }
    if (now > m_sbPmiLastUpdate + m_sbPmiUpdateInterval)
    {
        pmiUpdate.updateSb = true;
        m_sbPmiLastUpdate = now;
    }
    return pmiUpdate;
}

void
NrUePhy::SetPmSearch(Ptr<NrPmSearch> pmSearch)
{
    m_pmSearch = pmSearch;
    NS_ASSERT(m_amc);
    m_pmSearch->SetAmc(m_amc);
}

Ptr<NrPmSearch>
NrUePhy::GetPmSearch() const
{
    return m_pmSearch;
}

int64_t
NrUePhy::AssignStreams(int64_t stream)
{
    return DoAssignStreams(stream);
}

int64_t
NrUePhy::DoAssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    return 0;
}

bool
NrUePhy::HasSib19() const
{
    return m_hasSib19;
}

NrRrcSap::SystemInformationBlockType19
NrUePhy::GetLastSib19() const
{
    return m_lastSib19;
}

uint32_t
NrUePhy::GetSib19RxCount() const
{
    return m_sib19RxCount;
}

void
NrUePhy::ApplySib19ToAllBwps(const NrRrcSap::SystemInformationBlockType19& sib19)
{
    NrNtnEphemerisState eph;
    eph.positionEcef = sib19.satPositionEcef;
    eph.velocityEcef = sib19.satVelocityEcef;
    eph.epochTime = sib19.epochTime;
    eph.validityDuration = sib19.ntnUlSyncValidityDuration;

    NrNtnTaCommonInfo taInfo;
    taInfo.taCommonSec = sib19.taCommonSec;
    taInfo.taCommonDriftSecPerSec = sib19.taCommonDriftSecPerSec;
    taInfo.taCommonDriftVariant = sib19.taCommonDriftVariantSecPerSec2;
    taInfo.epochTime = sib19.epochTime;

    std::set<NrNtnTimingAdvance*> updated;
    if (m_ntnTa)
    {
        m_ntnTa->SetEphemeris(eph);
        m_ntnTa->SetTaCommonInfo(taInfo);
        updated.insert(PeekPointer(m_ntnTa));
    }
    if (Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(m_netDevice))
    {
        for (uint32_t i = 0; i < ueDev->GetCcMapSize(); ++i)
        {
            Ptr<NrUePhy> peerPhy = ueDev->GetPhy(i);
            if (!peerPhy)
            {
                continue;
            }
            Ptr<NrNtnTimingAdvance> peerTa = peerPhy->GetNtnTimingAdvance();
            if (peerTa && updated.insert(PeekPointer(peerTa)).second)
            {
                peerTa->SetEphemeris(eph);
                peerTa->SetTaCommonInfo(taInfo);
            }
            if (peerTa && peerPhy->m_startSlotEvent.IsPending() &&
                !peerPhy->m_startVarTtiEvent.IsPending() && !peerPhy->m_endVarTtiEvent.IsPending() &&
                !peerPhy->GetSlotPeriod().IsZero() &&
                Simulator::GetDelayLeft(peerPhy->m_startSlotEvent) > peerPhy->GetSlotPeriod())
            {
                peerPhy->ResyncNtnSlotTimeline();
            }
        }
    }
}

uint16_t
NrUePhy::GetActiveUlNumerology() const
{
    if (HasUlSlot())
    {
        return GetNumerology();
    }
    if (Ptr<const NrUeNetDevice> ueDev = DynamicCast<const NrUeNetDevice>(m_netDevice))
    {
        if (Ptr<BwpManagerUe> bwpMgr = ueDev->GetBwpManager())
        {
            const uint32_t pairedBwp = bwpMgr->GetOutputLink(GetBwpId());
            if (pairedBwp != GetBwpId() && pairedBwp < ueDev->GetCcMapSize())
            {
                Ptr<NrUePhy> outPhy = ueDev->GetPhy(static_cast<uint8_t>(pairedBwp));
                if (outPhy && outPhy->HasUlSlot())
                {
                    return outPhy->GetNumerology();
                }
            }
        }
        bool foundUl = false;
        uint16_t maxUlMu = 0;
        for (uint32_t i = 0; i < ueDev->GetCcMapSize(); ++i)
        {
            Ptr<NrUePhy> peerPhy = ueDev->GetPhy(static_cast<uint8_t>(i));
            if (peerPhy && peerPhy->HasUlSlot())
            {
                const uint16_t ulMu = peerPhy->GetNumerology();
                maxUlMu = foundUl ? std::max(maxUlMu, ulMu) : ulMu;
                foundUl = true;
            }
        }
        if (foundUl)
        {
            return maxUlMu;
        }
    }
    if (Ptr<const NrUePhy> ulPhy = GetPairedUlPhy())
    {
        return ulPhy->GetNumerology();
    }
    return GetNumerology();
}

void
NrUePhy::ApplyRarTaToAllBwps(uint16_t taCommand12Bit)
{
    const uint8_t ulMu = static_cast<uint8_t>(GetActiveUlNumerology());
    std::set<NrNtnTimingAdvance*> updated;
    if (m_ntnTa)
    {
        m_ntnTa->ApplyRarTaCommand(taCommand12Bit, ulMu);
        updated.insert(PeekPointer(m_ntnTa));
    }
    if (Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(m_netDevice))
    {
        for (uint32_t i = 0; i < ueDev->GetCcMapSize(); ++i)
        {
            Ptr<NrUePhy> peerPhy = ueDev->GetPhy(i);
            if (!peerPhy)
            {
                continue;
            }
            Ptr<NrNtnTimingAdvance> peerTa = peerPhy->GetNtnTimingAdvance();
            if (peerTa && updated.insert(PeekPointer(peerTa)).second)
            {
                peerTa->ApplyRarTaCommand(taCommand12Bit, ulMu);
            }
        }
    }
}

void
NrUePhy::ApplyMacCeTaToAllBwps(uint8_t taCommand6Bit)
{
    const uint8_t ulMu = static_cast<uint8_t>(GetActiveUlNumerology());
    std::set<NrNtnTimingAdvance*> updated;
    if (m_ntnTa)
    {
        m_ntnTa->ApplyMacCeTaCommand(taCommand6Bit, ulMu);
        updated.insert(PeekPointer(m_ntnTa));
    }
    if (Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(m_netDevice))
    {
        for (uint32_t i = 0; i < ueDev->GetCcMapSize(); ++i)
        {
            Ptr<NrUePhy> peerPhy = ueDev->GetPhy(i);
            if (!peerPhy)
            {
                continue;
            }
            Ptr<NrNtnTimingAdvance> peerTa = peerPhy->GetNtnTimingAdvance();
            if (peerTa && updated.insert(PeekPointer(peerTa)).second)
            {
                peerTa->ApplyMacCeTaCommand(taCommand6Bit, ulMu);
            }
        }
    }
}

void
NrUePhy::SendNtnTaReport()
{
    NS_LOG_FUNCTION(this);
    if (!m_ntnTa || m_rnti == 0)
    {
        return;
    }

    Ptr<NrUePhy> targetUlPhy = nullptr;
    if (HasUlSlot())
    {
        targetUlPhy = this;
    }
    else if (Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(m_netDevice))
    {
        for (uint32_t i = 0; i < ueDev->GetCcMapSize(); ++i)
        {
            Ptr<NrUePhy> ulPhy = ueDev->GetPhy(i);
            if (ulPhy && ulPhy->HasUlSlot())
            {
                targetUlPhy = ulPhy;
                break;
            }
        }
    }
    if (!targetUlPhy)
    {
        return;
    }

    const Time now = Simulator::Now();
    const Time reportedTa = m_ntnTa->GetTotalTa(now);
    targetUlPhy->m_lastReportedTa = reportedTa;
    targetUlPhy->m_lastTaReportTime = now;
    targetUlPhy->m_hasReportedTa = true;

    for (auto& existing : targetUlPhy->m_ctrlMsgs)
    {
        if (existing && existing->GetMessageType() == NrControlMessage::NTN_TA_REPORT)
        {
            auto existingReport = DynamicCast<NrNtnTaReportMessage>(existing);
            existingReport->SetRnti(m_rnti);
            existingReport->SetReportedTa(reportedTa);
            return;
        }
    }

    Ptr<NrNtnTaReportMessage> msg = Create<NrNtnTaReportMessage>();
    msg->SetRnti(m_rnti);
    msg->SetReportedTa(reportedTa);
    msg->SetSourceBwpArfcn(targetUlPhy->DoGetArfcn());
    targetUlPhy->EncodeCtrlMsg(msg);
}

Time
NrUePhy::GetNormalCpDuration() const
{
    // 3GPP TS 38.211 Sec. 4.3.2: normal OFDM cyclic prefix duration
    // N_CP,l^mu * Tc = 144 * 64 * 2^(-mu) / (480e3 * 4096) s = 4687.5 / 2^mu ns.
    const uint16_t mu = std::min<uint16_t>(GetNumerology(), 6);
    return Seconds(144.0 / (2048.0 * 15000.0 * static_cast<double>(1U << mu)));
}

Time
NrUePhy::GetNtnTargetSlotStart(const SfnSf& sfn, Time now) const
{
    const Time tTx = GetSlotPeriod() * sfn.Normalize();
    if (!m_ntnTa)
    {
        return tTx;
    }
    const bool isUlOnlyFdd = HasUlSlot() && !HasDlSlot();
    if (isUlOnlyFdd)
    {
        const Time tp = m_ntnTa->GetTrueOneWayDelay();
        return tTx + (tp - m_ntnTa->GetTotalTa(now));
    }
    // MultiModelSpectrumChannel::StartTx() evaluates propagation delay at gNB TX time
    // t_tx = N * T_slot; evaluate retarded Tp(t_tx) so DL slots align to physical
    // arrival without advancing StartSlot(N+1) ahead of slot N's EndRxData.
    return tTx + m_ntnTa->GetRetardedOneWayDelay(tTx);
}

Time
NrUePhy::BoundVarTtiDurationToNtnSlot(Time nominalDuration) const
{
    if (!m_ntnTa || m_currentSlot.GetNumerology() != GetNumerology() || GetSlotPeriod().IsZero())
    {
        return nominalDuration;
    }

    const Time now = Simulator::Now();
    SfnSf nextSlot = m_currentSlot;
    nextSlot.Add(1);
    const Time nextSlotTarget = GetNtnTargetSlotStart(nextSlot, now);
    const Time remaining = (nextSlotTarget > now) ? (nextSlotTarget - now) : Time(0);
    return std::min(nominalDuration, remaining);
}

SfnSf
NrUePhy::ComputeNextNtnSlot(Time now) const
{
    const Time slotPeriod = GetSlotPeriod();
    const uint8_t mu = static_cast<uint8_t>(GetNumerology());
    const bool isUlOnlyFdd = HasUlSlot() && !HasDlSlot();
    const Time tp = m_ntnTa->GetTrueOneWayDelay();
    const Time timelineOffset = isUlOnlyFdd ? (tp - m_ntnTa->GetTotalTa(now)) : tp;

    uint64_t nextSlotIndex = 0;
    const Time elapsed = now - timelineOffset;
    if (elapsed > Time(0))
    {
        const int64_t slotSteps = slotPeriod.GetTimeStep();
        NS_ASSERT(slotSteps > 0);
        const int64_t elapsedSteps = elapsed.GetTimeStep();
        nextSlotIndex = static_cast<uint64_t>((elapsedSteps - 1) / slotSteps) + 1;
    }

    SfnSf nextSlot = SfnSfFromIndex(nextSlotIndex, mu);
    Time targetStart = GetNtnTargetSlotStart(nextSlot, now);
    while (targetStart < now)
    {
        ++nextSlotIndex;
        nextSlot = SfnSfFromIndex(nextSlotIndex, mu);
        targetStart = GetNtnTargetSlotStart(nextSlot, now);
    }
    while (nextSlotIndex > 0)
    {
        const SfnSf prevSlot = SfnSfFromIndex(nextSlotIndex - 1, mu);
        if (GetNtnTargetSlotStart(prevSlot, now) < now)
        {
            break;
        }
        --nextSlotIndex;
        nextSlot = prevSlot;
    }
    return nextSlot;
}

void
NrUePhy::AlignActiveSlotStateToNtnTarget(const SfnSf& nextSlot, Time nextStart, Time now)
{
    const uint64_t nextIdx = nextSlot.Normalize();
    if (nextStart <= now)
    {
        m_currentSlot = nextSlot;
        m_lastSlotStart = nextStart;
        m_hasStartedSlot = true;
    }
    else if (nextIdx > 0)
    {
        const SfnSf activeSlot = SfnSfFromIndex(nextIdx - 1, nextSlot.GetNumerology());
        m_currentSlot = activeSlot;
        m_lastSlotStart = GetNtnTargetSlotStart(activeSlot, now);
        m_hasStartedSlot = true;
    }
    else
    {
        m_currentSlot = nextSlot;
        m_lastSlotStart = Time(0);
        m_hasStartedSlot = false;
    }
    m_currSlotAllocInfo.m_sfnSf = m_currentSlot;
    m_currSlotAllocInfo.m_varTtiAllocInfo.clear();
}

void
NrUePhy::ResyncNtnSlotTimeline()
{
    NS_LOG_FUNCTION(this);
    if (!m_ntnTa || !m_eventLoopStarted || GetSlotPeriod().IsZero())
    {
        return;
    }

    m_startSlotEvent.Cancel();
    m_startVarTtiEvent.Cancel();
    m_endVarTtiEvent.Cancel();
    m_lbtEvent.Cancel();
    m_sendDataChannelsEvent.Cancel();
    if (m_cam)
    {
        m_cam->Cancel();
    }
    ChannelAccessDenied();
    m_inFlightVarTti.reset();
    m_currSlotAllocInfo.m_varTtiAllocInfo.clear();
    m_receptionEnabled = false;
    m_tryToPerformLbt = false;
    if (m_spectrumPhy)
    {
        m_spectrumPhy->AbortActiveRxTx();
    }
    PurgeStaleSlotAllocInfo();

    const Time now = Simulator::Now();
    m_ntnTa->RecordOneWayDelaySample();
    const SfnSf nextSlot = ComputeNextNtnSlot(now);
    const Time nextStart = GetNtnTargetSlotStart(nextSlot, now);
    AlignActiveSlotStateToNtnTarget(nextSlot, nextStart, now);

    ScheduleNtnStartSlot(nextSlot);
}

void
NrUePhy::ScheduleNtnStartSlot(SfnSf targetSlot)
{
    NS_LOG_FUNCTION(this << targetSlot);
    m_startSlotEvent.Cancel();
    if (!m_ntnTa || targetSlot.GetNumerology() != GetNumerology() || GetSlotPeriod().IsZero())
    {
        m_startSlotEvent = Simulator::Schedule(Time(0), &NrUePhy::StartSlot, this, targetSlot);
        return;
    }

    const Time now = Simulator::Now();
    const Time slotPeriod = GetSlotPeriod();
    const uint8_t mu = targetSlot.GetNumerology();
    m_ntnTa->RecordOneWayDelaySample();

    Time targetStart = GetNtnTargetSlotStart(targetSlot, now);

    // Anchor backward-jump detection to targetSlot's unperturbed expected start time rather than
    // now: on DL-only BWPs and TDD DL slots without DL DATA, EndVarTti(DlCtrl) fires at
    // m_lastSlotStart + m_dlCtrlSyms * T_sym (up to 13/14 of a slot early), so comparing against
    // now + slotPeriod would spuriously rewind N+1 -> N on sub-slot upward steps >= m_dlCtrlSyms.
    Time expectedStart = now;
    if (m_hasStartedSlot && m_currentSlot.GetNumerology() == mu &&
        targetSlot == m_currentSlot.GetFutureSfnSf(1))
    {
        expectedStart = std::max(now, m_lastSlotStart + slotPeriod);
    }

    // Resynchronize bidirectionally whenever targetSlot lags or leads the active NTN timeline
    // by at least one full slot (e.g., satellite handover, transparent gateway switchover,
    // SIB19 taCommon step, or multi-slot RAR TA command). Converge to the earliest target slot
    // with targetStart >= now so non-integer forward jumps never start an already-elapsed slot
    // late with corrupted m_lastSlotStart, and clamp cleanly to slot 0 when now < timelineOffset.
    // Sub-slot approaching/receding Doppler drift and sub-slot TA steps stay outside these
    // guards and preserve strictly monotonic +1 progression.
    if (targetStart + slotPeriod <= now || targetStart >= expectedStart + slotPeriod)
    {
        targetSlot = ComputeNextNtnSlot(now);
        targetStart = GetNtnTargetSlotStart(targetSlot, now);
        AlignActiveSlotStateToNtnTarget(targetSlot, targetStart, now);
    }

    const Time delay = (targetStart > now) ? (targetStart - now) : Time(0);
    if (delay > slotPeriod)
    {
        // Re-evaluate closer to the boundary so multi-slot waits (such as initial DL T_p
        // acquisition or early t_HO < Tp_B wait at slot 0) track moving-satellite delay drift.
        const Time margin = std::max(slotPeriod / 2, delay / 100);
        const Time step = (delay > margin) ? (delay - margin) : (delay / 2);
        if (step.IsStrictlyPositive())
        {
            m_startSlotEvent =
                Simulator::Schedule(step, &NrUePhy::ScheduleNtnStartSlot, this, targetSlot);
            return;
        }
    }
    m_startSlotEvent = Simulator::Schedule(delay, &NrUePhy::StartSlot, this, targetSlot);
}

void
NrUePhy::DeferAutonomousUlCtrlMsgs(const std::string& reason)
{
    // Per 3GPP TS 38.213 Sec. 9.2.3 and Sec. 11.1, only autonomous UL CTRL messages
    // may be deferred to a later UL slot; fixed-timing UCI (e.g., DL_HARQ at n + K1)
    // cannot be deferred to an unscheduled slot and is dropped with a warning.
    std::list<Ptr<NrControlMessage>> deferredMsgs;
    for (const auto& msg : m_ctrlMsgs)
    {
        if (!msg)
        {
            continue;
        }
        const auto msgType = msg->GetMessageType();
        if (msgType == NrControlMessage::SR || msgType == NrControlMessage::DL_CQI ||
            msgType == NrControlMessage::NTN_TA_REPORT ||
            msgType == NrControlMessage::RACH_PREAMBLE)
        {
            deferredMsgs.push_back(msg);
        }
        else
        {
            NS_LOG_WARN("UE" << m_rnti << " dropping fixed-timing UL CTRL msg type " << msgType
                             << " in slot " << m_currentSlot << " due to " << reason);
        }
    }
    m_ctrlMsgs = std::move(deferredMsgs);
    DeduplicatePendingUlCtrlMsgs();
    m_hasDeferredUlCtrlMsgs = !m_ctrlMsgs.empty();
    NS_LOG_DEBUG("UE" << m_rnti << " deferring " << m_ctrlMsgs.size()
                      << " autonomous UL CTRL msg(s) from slot " << m_currentSlot << " due to "
                      << reason);
}

void
NrUePhy::MaybeSendAutoNtnTaReport()
{
    if (!m_ntnTa || m_rnti == 0 || !HasUlSlot())
    {
        return;
    }
    const Time now = Simulator::Now();
    const Time curTa = m_ntnTa->GetTotalTa(now);
    const Time diff =
        (curTa >= m_lastReportedTa) ? (curTa - m_lastReportedTa) : (m_lastReportedTa - curTa);
    const bool driftTriggered = !m_hasReportedTa || (diff >= m_ntnTaReportThreshold);
    const bool periodTriggered =
        (m_ntnTaReportPeriod > Time(0)) &&
        (m_lastTaReportTime == Time::Min() || (now - m_lastTaReportTime >= m_ntnTaReportPeriod));
    if (driftTriggered || periodTriggered)
    {
        SendNtnTaReport();
    }
}

void
NrUePhy::SetHalfDuplexFdd(bool enable)
{
    m_halfDuplexFdd = enable;
}

bool
NrUePhy::IsHalfDuplexFdd() const
{
    return m_halfDuplexFdd;
}

void
NrUePhy::SetHdFddSwitchGuard(Time guard)
{
    m_hdFddSwitchGuard = guard;
}

Time
NrUePhy::GetHdFddSwitchGuard() const
{
    return m_hdFddSwitchGuard;
}

void
NrUePhy::SetHdFddRfState(std::shared_ptr<HdFddUeRfState> state)
{
    if (state)
    {
        m_hdFddRfState = std::move(state);
    }
}

Ptr<const NrUePhy>
NrUePhy::GetPairedDlPhy() const
{
    if (Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(m_netDevice))
    {
        for (uint32_t i = 0; i < ueDev->GetCcMapSize(); ++i)
        {
            Ptr<NrUePhy> phy = ueDev->GetPhy(i);
            if (phy && PeekPointer(phy) != this && phy->HasDlSlot())
            {
                return phy;
            }
        }
    }
    return nullptr;
}

Ptr<const NrUePhy>
NrUePhy::GetPairedUlPhy() const
{
    if (Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(m_netDevice))
    {
        for (uint32_t i = 0; i < ueDev->GetCcMapSize(); ++i)
        {
            Ptr<NrUePhy> phy = ueDev->GetPhy(i);
            if (phy && PeekPointer(phy) != this && phy->HasUlSlot())
            {
                return phy;
            }
        }
    }
    return nullptr;
}

void
NrUePhy::RecordHdFddUlTx(Time start, Time end)
{
    if (!m_hdFddRfState || end <= start)
    {
        return;
    }
    for (const auto& [s, e] : m_hdFddRfState->recentUlTx)
    {
        if (s == start && e == end)
        {
            return;
        }
    }
    m_hdFddRfState->recentUlTx.emplace_back(start, end);
    while (m_hdFddRfState->recentUlTx.size() > 32)
    {
        m_hdFddRfState->recentUlTx.pop_front();
    }
}

void
NrUePhy::RecordHdFddDlRx(Time start, Time end)
{
    if (!m_hdFddRfState || end <= start)
    {
        return;
    }
    for (const auto& [s, e] : m_hdFddRfState->recentDlRx)
    {
        if (s == start && e == end)
        {
            return;
        }
    }
    m_hdFddRfState->recentDlRx.emplace_back(start, end);
    while (m_hdFddRfState->recentDlRx.size() > 32)
    {
        m_hdFddRfState->recentDlRx.pop_front();
    }
}

bool
NrUePhy::HasHdFddUlTxConflict(Time rxStart, Time rxEnd) const
{
    if (!m_halfDuplexFdd || !m_hdFddRfState)
    {
        return false;
    }
    for (const auto& [txStart, txEnd] : m_hdFddRfState->recentUlTx)
    {
        if (rxStart - m_hdFddSwitchGuard < txEnd && txStart - m_hdFddSwitchGuard < rxEnd)
        {
            return true;
        }
    }
    return false;
}

bool
NrUePhy::HasHdFddDlRxConflict(Time txStart, Time txEnd) const
{
    if (!m_halfDuplexFdd || !m_hdFddRfState)
    {
        return false;
    }
    for (const auto& [rxStart, rxEnd] : m_hdFddRfState->recentDlRx)
    {
        if (txStart - m_hdFddSwitchGuard < rxEnd && rxStart - m_hdFddSwitchGuard < txEnd)
        {
            return true;
        }
    }

    Ptr<const NrUePhy> dlPhy = HasDlSlot() ? Ptr<const NrUePhy>(this) : GetPairedDlPhy();
    if (!dlPhy || !dlPhy->m_hasStartedSlot || dlPhy->GetSlotPeriod().IsZero() ||
        dlPhy->GetSymbolPeriod().IsZero())
    {
        return false;
    }

    const Time dlSlotPeriod = dlPhy->GetSlotPeriod();
    const Time dlSymPeriod = dlPhy->GetSymbolPeriod();

    auto conflictsWithDlData = [&](const std::shared_ptr<DciInfoElementTdma>& dci, Time slotStart) {
        if (!dci || dci->m_format != DciInfoElementTdma::DL ||
            dci->m_type != DciInfoElementTdma::DATA || dci->m_rnti != dlPhy->m_rnti)
        {
            return false;
        }
        const Time rxStart = slotStart + dlSymPeriod * dci->m_symStart;
        const Time rxEnd = rxStart + dlSymPeriod * dci->m_numSym;
        return txStart - m_hdFddSwitchGuard < rxEnd && rxStart - m_hdFddSwitchGuard < txEnd;
    };

    // Check popped/in-flight and queued scheduled DL DATA in current DL slot.
    if (conflictsWithDlData(dlPhy->m_inFlightVarTti, dlPhy->m_lastSlotStart))
    {
        return true;
    }
    for (const auto& alloc : dlPhy->m_currSlotAllocInfo.m_varTtiAllocInfo)
    {
        if (conflictsWithDlData(alloc.m_dci, dlPhy->m_lastSlotStart))
        {
            return true;
        }
    }

    // Check future K0 > 0 scheduled DL DATA on paired DL PHY.
    const uint64_t curDlIdx = dlPhy->m_currentSlot.Normalize();
    for (const auto& futSlot : dlPhy->GetSlotAllocInfoList())
    {
        if (futSlot.m_sfnSf.GetNumerology() != dlPhy->m_currentSlot.GetNumerology())
        {
            continue;
        }
        const uint64_t futIdx = futSlot.m_sfnSf.Normalize();
        if (futIdx < curDlIdx)
        {
            continue;
        }
        const uint64_t delta = futIdx - curDlIdx;
        if (delta > 64)
        {
            continue;
        }
        const Time futSlotStart = dlPhy->m_lastSlotStart + dlSlotPeriod * delta;
        for (const auto& alloc : futSlot.m_varTtiAllocInfo)
        {
            if (conflictsWithDlData(alloc.m_dci, futSlotStart))
            {
                return true;
            }
        }
    }

    // Check known upcoming broadcast DL CTRL (MIB at sf 0 slot 0, SIB1 at sf 5 slot 0, SIB19).
    if (dlPhy->m_dlCtrlSyms > 0)
    {
        const Time dlCtrlDur = dlSymPeriod * dlPhy->m_dlCtrlSyms;
        for (uint32_t offset = 0; offset <= 2; ++offset)
        {
            SfnSf dSfn = dlPhy->m_currentSlot;
            dSfn.Add(offset);
            if (dSfn.GetSlot() != 0)
            {
                continue;
            }
            bool isBroadcast = (dSfn.GetSubframe() == 0 || dSfn.GetSubframe() == 5);
            const Time dlCtrlStart = dlPhy->m_lastSlotStart + dlSlotPeriod * offset;
            if (!isBroadcast && dlPhy->m_hasSib19 && dlPhy->m_sib19PeriodEst > Time(0) &&
                dlPhy->m_lastSib19RxTime != Time::Min())
            {
                const Time lastSib19Start = (dlPhy->m_lastSib19RxTime > dlCtrlDur)
                                                ? (dlPhy->m_lastSib19RxTime - dlCtrlDur)
                                                : Time(0);
                if (dlCtrlStart >= lastSib19Start)
                {
                    const int64_t dtNs = (dlCtrlStart - lastSib19Start).GetNanoSeconds();
                    const int64_t perNs = dlPhy->m_sib19PeriodEst.GetNanoSeconds();
                    const int64_t remNs = dtNs % perNs;
                    const int64_t tolNs = (dlSlotPeriod / 2).GetNanoSeconds();
                    if (remNs <= tolNs || (perNs - remNs) <= tolNs)
                    {
                        isBroadcast = true;
                    }
                }
            }
            if (isBroadcast)
            {
                const Time dlCtrlEnd = dlCtrlStart + dlCtrlDur;
                if (txStart - m_hdFddSwitchGuard < dlCtrlEnd &&
                    dlCtrlStart - m_hdFddSwitchGuard < txEnd)
                {
                    return true;
                }
            }
        }
    }

    return false;
}

bool
NrUePhy::IsDlCtrlMsgRelevantForHdFdd(const Ptr<const NrControlMessage>& msg) const
{
    if (!msg)
    {
        return false;
    }
    switch (msg->GetMessageType())
    {
    case NrControlMessage::MIB:
    case NrControlMessage::SIB1:
    case NrControlMessage::SIB19:
        return true;
    case NrControlMessage::DL_DCI: {
        auto d = ConstCast<NrDlDciMessage>(DynamicCast<const NrDlDciMessage>(msg));
        return d && d->GetDciInfoElement() &&
               (d->GetDciInfoElement()->m_rnti == 0 ||
                (m_rnti > 0 && d->GetDciInfoElement()->m_rnti == m_rnti));
    }
    case NrControlMessage::UL_DCI: {
        auto d = ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
        return d && d->GetDciInfoElement() &&
               (d->GetDciInfoElement()->m_rnti == 0 ||
                (m_rnti > 0 && d->GetDciInfoElement()->m_rnti == m_rnti));
    }
    case NrControlMessage::TA_CMD: {
        auto t = ConstCast<NrTaCommandMessage>(DynamicCast<const NrTaCommandMessage>(msg));
        return t && m_rnti > 0 && t->GetRnti() == m_rnti;
    }
    case NrControlMessage::RAR: {
        Ptr<const NrUePhy> ulPhy = HasUlSlot() ? Ptr<const NrUePhy>(this) : GetPairedUlPhy();
        const NrUePhy* raPhy = ulPhy ? PeekPointer(ulPhy) : this;
        const uint32_t activePreamble = raPhy->m_raPreambleId;
        if (activePreamble == 255 || !raPhy->IsRaResponseWindowOpen())
        {
            return false;
        }
        auto r = ConstCast<NrRarMessage>(DynamicCast<const NrRarMessage>(msg));
        if (!r)
        {
            return false;
        }
        for (auto it = r->RarListBegin(); it != r->RarListEnd(); ++it)
        {
            if (it->rarPayload.raPreambleId == activePreamble)
            {
                return true;
            }
        }
        return false;
    }
    default:
        return false;
    }
}

bool
NrUePhy::HasScheduledDlDataInCurrentSlot() const
{
    auto isScheduledDlData = [this](const std::shared_ptr<DciInfoElementTdma>& dci) {
        return dci && dci->m_format == DciInfoElementTdma::DL &&
               dci->m_type == DciInfoElementTdma::DATA && dci->m_rnti == m_rnti;
    };
    if (isScheduledDlData(m_inFlightVarTti))
    {
        return true;
    }
    for (const auto& alloc : m_currSlotAllocInfo.m_varTtiAllocInfo)
    {
        if (isScheduledDlData(alloc.m_dci))
        {
            return true;
        }
    }
    return false;
}

bool
NrUePhy::HasScheduledDlData() const
{
    if (HasScheduledDlDataInCurrentSlot())
    {
        return true;
    }
    for (const auto& slotAlloc : GetSlotAllocInfoList())
    {
        for (const auto& alloc : slotAlloc.m_varTtiAllocInfo)
        {
            if (alloc.m_dci && alloc.m_dci->m_format == DciInfoElementTdma::DL &&
                alloc.m_dci->m_type == DciInfoElementTdma::DATA && alloc.m_dci->m_rnti == m_rnti)
            {
                return true;
            }
        }
    }
    return false;
}

void
NrUePhy::DeduplicatePendingUlCtrlMsgs()
{
    if (m_ctrlMsgs.size() <= 1)
    {
        return;
    }
    Ptr<NrControlMessage> latestCqi;
    Ptr<NrControlMessage> latestTaReport;
    bool seenSr = false;
    std::list<Ptr<NrControlMessage>> deduped;
    for (const auto& msg : m_ctrlMsgs)
    {
        if (!msg)
        {
            continue;
        }
        switch (msg->GetMessageType())
        {
        case NrControlMessage::DL_CQI:
            latestCqi = msg;
            break;
        case NrControlMessage::NTN_TA_REPORT:
            latestTaReport = msg;
            break;
        case NrControlMessage::SR:
            if (!seenSr)
            {
                seenSr = true;
                deduped.push_back(msg);
            }
            break;
        default:
            deduped.push_back(msg);
            break;
        }
    }
    if (latestCqi)
    {
        deduped.push_back(latestCqi);
    }
    if (latestTaReport)
    {
        deduped.push_back(latestTaReport);
    }
    m_ctrlMsgs = std::move(deduped);
}

} // namespace ns3
