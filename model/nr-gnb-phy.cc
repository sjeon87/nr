// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#define NS_LOG_APPEND_CONTEXT                                                                      \
    do                                                                                             \
    {                                                                                              \
        std::clog << " [ CellId " << GetCellId() << ", bwpId " << GetBwpId() << "] ";              \
    } while (false);

#include "nr-gnb-phy.h"

#include "bandwidth-part-ue.h"
#include "beam-manager.h"
#include "bwp-manager-gnb.h"
#include "nr-ch-access-manager.h"
#include "nr-gnb-net-device.h"
#include "nr-net-device.h"
#include "nr-ue-net-device.h"
#include "nr-ue-phy.h"
#include "ntn/nr-ntn-common.h"
#include "ntn/nr-ntn-timing-advance.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/geographic-positions.h"
#include "ns3/log.h"
#include "ns3/node-list.h"
#include "ns3/node.h"
#include "ns3/object-vector.h"
#include "ns3/pointer.h"
#include "ns3/shuffle.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrGnbPhy");

NS_OBJECT_ENSURE_REGISTERED(NrGnbPhy);

NrGnbPhy::NrGnbPhy()
    : m_n0Delay(0),
      m_n1Delay(4)
{
    NS_LOG_FUNCTION(this);
    m_gnbCphySapProvider = new MemberNrGnbCphySapProvider<NrGnbPhy>(this);
    m_nrFhPhySapUser = new MemberNrFhPhySapUser<NrGnbPhy>(this);
    m_fhRng = CreateObject<UniformRandomVariable>();
}

NrGnbPhy::~NrGnbPhy()
{
}

void
NrGnbPhy::NotifyConstructionCompleted()
{
    NrPhy::NotifyConstructionCompleted();
    m_constructionCompleted = true;
}

void
NrGnbPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    CancelPreScheduledUlVarTtis();
    m_scheduledCtrlMsgs.clear();
    m_pendingToSendUlByDciSlot.clear();
    m_scheduledUlTargetSlots.clear();
    m_scheduledDlTargetSlots.clear();
    m_hasStartedSlot = false;
    m_startSlotFinished = false;
    m_sib19EvaluatedInLastStartedSlot = false;
    m_ctrlMsgsPoppedInLastStartedSlot = false;
    m_pendingSib19 = false;
    delete m_gnbCphySapProvider;
    delete m_nrFhPhySapUser;
    m_nrFhPhySapUser = nullptr;
    m_nrFhPhySapProvider = nullptr;
    NrPhy::DoDispose();
}

void
NrGnbPhy::EnableCsiRs()
{
    m_enableCsiRs = true;
}

TypeId
NrGnbPhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrGnbPhy")
            .SetParent<NrPhy>()
            .AddConstructor<NrGnbPhy>()
            .AddAttribute("TxPower",
                          "Transmission power in dBm",
                          DoubleValue(4.0),
                          MakeDoubleAccessor(&NrGnbPhy::SetTxPower, &NrGnbPhy::GetTxPower),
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
                DoubleValue(5.0),
                MakeDoubleAccessor(&NrPhy::SetNoiseFigure, &NrPhy::GetNoiseFigure),
                MakeDoubleChecker<double>())
            .AddAttribute(
                "PowerAllocationType",
                "Defines the type of the power allocation. Currently are supported "
                "two types: \"UniformPowerAllocBw\", which is a uniform power allocation over all "
                "bandwidth (over all RBs), and \"UniformPowerAllocUsed\", which is a uniform "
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
                          "The downlink NrSpectrumPhy associated to this NrPhy",
                          TypeId::ATTR_GET,
                          PointerValue(),
                          MakePointerAccessor(&NrPhy::GetSpectrumPhy),
                          MakePointerChecker<NrSpectrumPhy>())
            .AddTraceSource("UlSinrTrace",
                            "UL SINR statistics.",
                            MakeTraceSourceAccessor(&NrGnbPhy::m_ulSinrTrace),
                            "ns3::UlSinr::TracedCallback")
            .AddTraceSource("GnbPhyRxedCtrlMsgsTrace",
                            "Gnb PHY Rxed Control Messages Traces.",
                            MakeTraceSourceAccessor(&NrGnbPhy::m_phyRxedCtrlMsgsTrace),
                            "ns3::NrPhyRxTrace::RxedGnbPhyCtrlMsgsTracedCallback")
            .AddTraceSource("GnbPhyTxedCtrlMsgsTrace",
                            "Gnb PHY Txed Control Messages Traces.",
                            MakeTraceSourceAccessor(&NrGnbPhy::m_phyTxedCtrlMsgsTrace),
                            "ns3::NrPhyRxTrace::TxedGnbPhyCtrlMsgsTracedCallback")
            .AddAttribute("N0Delay",
                          "Minimum processing delay needed to decode DL DCI and decode DL data",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrGnbPhy::SetN0Delay, &NrGnbPhy::GetN0Delay),
                          MakeUintegerChecker<uint32_t>(0, 16))
            .AddAttribute("N1Delay",
                          "Minimum processing delay (UE side) from the end of DL Data reception to "
                          "the earliest possible start of the corresponding ACK/NACK transmission",
                          UintegerValue(2),
                          MakeUintegerAccessor(&NrGnbPhy::SetN1Delay, &NrGnbPhy::GetN1Delay),
                          MakeUintegerChecker<uint32_t>(0, 16384))
            .AddAttribute("N2Delay",
                          "Minimum processing delay needed to decode UL DCI and prepare UL data",
                          UintegerValue(2),
                          MakeUintegerAccessor(&NrGnbPhy::SetN2Delay, &NrGnbPhy::GetN2Delay),
                          MakeUintegerChecker<uint32_t>(0, 16384))
            .AddAttribute("CellSpecificKoffset",
                          "3GPP Rel-17 NTN cell-specific K_offset in slots at the BWP numerology "
                          "(added to K2 UL grant / RAR / K1 HARQ timelines; 0 = terrestrial).",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrGnbPhy::SetCellSpecificKoffset,
                                               &NrGnbPhy::GetCellSpecificKoffset),
                          MakeUintegerChecker<uint32_t>(0, 16384))
            .AddAttribute("Kmac",
                          "3GPP Rel-17 NTN K_mac in slots at the BWP numerology (0 = terrestrial).",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrGnbPhy::SetKmac, &NrGnbPhy::GetKmac),
                          MakeUintegerChecker<uint32_t>(0, 16384))
            .AddAttribute("NTaOffsetTc",
                          "Cell-wide fixed timing advance offset N_TA_offset in Tc units "
                          "(3GPP TS 38.213 Sec. 4.2 / TS 38.133 Table 7.1.2-2; "
                          "e.g., 0, 13792, 25600, 39936; default auto-infers from registered "
                          "NTN UEs until explicitly configured).",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrGnbPhy::SetNTaOffsetTc,
                                               &NrGnbPhy::GetNTaOffsetTc),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("TbDecodeLatency",
                          "Transport block decode latency",
                          TimeValue(MicroSeconds(100)),
                          MakeTimeAccessor(&NrPhy::SetTbDecodeLatency, &NrPhy::GetTbDecodeLatency),
                          MakeTimeChecker())
            .AddAttribute("Numerology",
                          "The 3GPP numerology to be used",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrPhy::SetNumerology, &NrPhy::GetNumerology),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute(
                "SymbolsPerSlot",
                "Number of symbols in one slot",
                UintegerValue(14),
                MakeUintegerAccessor(&NrPhy::SetSymbolsPerSlot, &NrPhy::GetSymbolsPerSlot),
                MakeUintegerChecker<uint16_t>())
            .AddAttribute("Pattern",
                          "The slot pattern",
                          StringValue("F|F|F|F|F|F|F|F|F|F|"),
                          MakeStringAccessor(&NrGnbPhy::SetPattern, &NrGnbPhy::GetPattern),
                          MakeStringChecker())
            .AddAttribute(
                "CsiRsModel",
                "Defines the type of the CSI-RS model to use. Currently the user can select "
                "either: CsiRsPerUe or CsiRsPerBeam. CsiRsPerUe means that CSI-RS signals will be "
                "transmitted towards a specific "
                "UE periodically. CsiRsPerBeam means that the CSI-RS will be transmitted using a "
                "predefined set of beams.",
                EnumValue(NrGnbPhy::CSI_RS_PER_UE),
                MakeEnumAccessor<NrGnbPhy::CsiRsModel>(&NrGnbPhy::SetCsiRsModel,
                                                       &NrGnbPhy::GetCsiRsModel),
                MakeEnumChecker(NrGnbPhy::CSI_RS_PER_UE,
                                "CsiRsPerUe",
                                NrGnbPhy::CSI_RS_PER_BEAM,
                                "CsiRsPerBeam"))
            .AddAttribute("CsiRsPeriodicity",
                          "Default CSI periodicity in the number of slots",
                          UintegerValue(10),
                          MakeUintegerAccessor(&NrGnbPhy::SetCsiRsPeriodicity,
                                               &NrGnbPhy::GetCsiRsPeriodicity),
                          MakeUintegerChecker<uint16_t>())
            .AddTraceSource("SlotDataStats",
                            "Data statistics for the current slot: SfnSf, active UE, used RE, "
                            "used symbols, available RBs, available symbols, bwp ID, cell ID",
                            MakeTraceSourceAccessor(&NrGnbPhy::m_phySlotDataStats),
                            "ns3::NrGnbPhy::SlotStatsTracedCallback")
            .AddTraceSource("SlotCtrlStats",
                            "Ctrl statistics for the current slot: SfnSf, active UE, used RE, "
                            "used symbols, available RBs, available symbols, bwp ID, cell ID",
                            MakeTraceSourceAccessor(&NrGnbPhy::m_phySlotCtrlStats),
                            "ns3::NrGnbPhy::SlotStatsTracedCallback")
            .AddTraceSource(
                "RBDataStats",
                "Resource Block used for data: SfnSf, symbol, RB PHY map, bwp ID, cell ID",
                MakeTraceSourceAccessor(&NrGnbPhy::m_rbStatistics),
                "ns3::NrGnbPhy::RBStatsTracedCallback")
            .AddAttribute("TestDropRachPreambles",
                          "Attribute is meant to emulate control channel loss of RACH preambles",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrGnbPhy::m_testDropRachPreambles),
                          MakeBooleanChecker());

    return tid;
}

uint32_t
NrGnbPhy::GetNumRbPerRbg() const
{
    return m_phySapUser->GetNumRbPerRbg();
}

const SfnSf&
NrGnbPhy::GetCurrentSfnSf() const
{
    return m_currentSlot;
}

/**
 * @brief An intelligent way to calculate the modulo
 * @param n Number
 * @param m Modulo
 * @return n+=m until n < 0
 */
static uint32_t
modulo(int n, uint32_t m)
{
    if (n >= 0)
    {
        return static_cast<uint32_t>(n) % m;
    }
    else
    {
        while (n < 0)
        {
            n += m;
        }
        return static_cast<uint32_t>(n);
    }
}

/**
 * @brief Return the slot in which the DL HARQ Feedback should be sent, according to the parameter
 * N1 \param pattern The TDD pattern \param pos The position of the data inside the pattern for
 * which we want to find where the feedback should be sent \param n1 The N1 parameter \return k1
 * (after how many slots the DL HARQ Feedback should be sent)
 *
 * Please note that for the LTE TDD case, although the calculation follows the
 * logic of Table 10.1-1 of TS 36.213, some configurations are simplified in order
 * to avoid having a table from where we take the K1 values. In particular, for
 * configurations 3, 4 and 6 (starting form 0), the specification splits the
 * HARQ feedbacks among all UL subframes in an equal (as much as possible) manner.
 * This tactic is omitted in this implementation.
 */
static int32_t
ReturnHarqSlot(const std::vector<LteNrTddSlotType>& pattern, uint32_t pos, uint32_t n1)
{
    auto k1 = static_cast<int32_t>(n1);

    uint32_t index = modulo(static_cast<int>(pos) + k1, static_cast<uint32_t>(pattern.size()));

    while (pattern[index] < LteNrTddSlotType::S)
    {
        k1++;
        index = modulo(static_cast<int>(pos) + k1, static_cast<uint32_t>(pattern.size()));
        NS_ASSERT(index < pattern.size());
    }

    return k1;
}

struct DciKPair
{
    uint32_t indexDci{0};
    uint32_t k{0};
};

/**
 * @brief Return the slot in which the DCI should be send, according to the parameter n,
 * along with the number of slots required to add to the current slot to get the slot of DCI (k0/k2)
 * @param pattern The TDD pattern
 * @param pos The position inside the pattern for which we want to check where the DCI should be
 * sent \param n The N parameter (equal to N0 or N2, depending if it is DL or UL) \return The slot
 * position in which the DCI for the position specified should be sent and the k0/k2
 */
static DciKPair
ReturnDciSlot(const std::vector<LteNrTddSlotType>& pattern, uint32_t pos, uint32_t n)
{
    DciKPair ret;
    ret.k = n;
    ret.indexDci = modulo(static_cast<int>(pos) - static_cast<int>(ret.k),
                          static_cast<uint32_t>(pattern.size()));

    while (pattern[ret.indexDci] > LteNrTddSlotType::F)
    {
        ret.k++;
        ret.indexDci = modulo(static_cast<int>(pos) - static_cast<int>(ret.k),
                              static_cast<uint32_t>(pattern.size()));
        NS_ASSERT(ret.indexDci < pattern.size());
    }

    return ret;
}

/**
 * @brief Generates the map tosendDl/Ul that holds the information of the DCI Slot and the
 * corresponding k0/k2 value, and the generateDl/Ul that includes the L1L2CtrlLatency.
 * @param pattern The TDD pattern, the pattern to analyze
 * @param toSend The structure toSendDl/tosendUl to fill
 * @param generate The structure generateDl/generateUl to fill
 * @param pos The position inside the pattern for which we want to check where the DCI should be
 * sent \param n The N parameter (equal to N0 or N2, depending if it is DL or UL) \param
 * l1l2CtrlLatency L1L2CtrlLatency of the system
 */
static void
GenerateDciMaps(const std::vector<LteNrTddSlotType>& pattern,
                std::map<uint32_t, std::vector<uint32_t>>* toSend,
                std::map<uint32_t, std::vector<uint32_t>>* generate,
                uint32_t pos,
                uint32_t n,
                uint32_t l1l2CtrlLatency)
{
    auto dciSlot = ReturnDciSlot(pattern, pos, n);
    uint32_t indexGen =
        modulo(static_cast<int>(dciSlot.indexDci) - static_cast<int>(l1l2CtrlLatency),
               static_cast<uint32_t>(pattern.size()));
    uint32_t kWithCtrlLatency = static_cast<uint32_t>(dciSlot.k) + l1l2CtrlLatency;

    (*toSend)[dciSlot.indexDci].push_back(static_cast<uint32_t>(dciSlot.k));
    (*generate)[indexGen].push_back(kWithCtrlLatency);
}

void
NrGnbPhy::GenerateStructuresFromPattern(const std::vector<LteNrTddSlotType>& pattern,
                                        std::map<uint32_t, std::vector<uint32_t>>* toSendDl,
                                        std::map<uint32_t, std::vector<uint32_t>>* toSendUl,
                                        std::map<uint32_t, std::vector<uint32_t>>* generateDl,
                                        std::map<uint32_t, std::vector<uint32_t>>* generateUl,
                                        std::map<uint32_t, uint32_t>* dlHarqfbPosition,
                                        uint32_t n0,
                                        uint32_t n2,
                                        uint32_t n1,
                                        uint32_t l1l2CtrlLatency)
{
    const auto n = static_cast<uint32_t>(pattern.size());

    // Create a pattern that is all F.
    std::vector<LteNrTddSlotType> fddGenerationPattern;
    fddGenerationPattern.resize(pattern.size(), LteNrTddSlotType::F);

    /* if we have to generate structs for a TDD pattern, then use the input pattern.
     * Otherwise, pass to the gen functions a pattern which is all F (therefore, the
     * the function will think that they will be able to transmit or
     * receive things following n0, n1, n2, that is what happen in FDD, just in
     * another band..
     */

    const std::vector<LteNrTddSlotType>* generationPattern;

    if (IsTdd(pattern))
    {
        generationPattern = &pattern;
    }
    else
    {
        generationPattern = &fddGenerationPattern;
    }

    for (uint32_t i = 0; i < n; i++)
    {
        if ((*generationPattern)[i] == LteNrTddSlotType::UL)
        {
            GenerateDciMaps(*generationPattern, toSendUl, generateUl, i, n2, l1l2CtrlLatency);
        }
        else if ((*generationPattern)[i] == LteNrTddSlotType::DL ||
                 (*generationPattern)[i] == LteNrTddSlotType::S)
        {
            GenerateDciMaps(*generationPattern, toSendDl, generateDl, i, n0, l1l2CtrlLatency);

            int32_t k1 = ReturnHarqSlot(*generationPattern, i, n1);
            (*dlHarqfbPosition).insert(std::make_pair(i, k1));
        }
        else if ((*generationPattern)[i] == LteNrTddSlotType::F)
        {
            GenerateDciMaps(*generationPattern, toSendDl, generateDl, i, n0, l1l2CtrlLatency);
            GenerateDciMaps(*generationPattern, toSendUl, generateUl, i, n2, l1l2CtrlLatency);

            int32_t k1 = ReturnHarqSlot(*generationPattern, i, n1);
            (*dlHarqfbPosition).insert(std::make_pair(i, k1));
        }
    }

    /*
     * Now, if the input pattern is for FDD, remove the elements in the
     * opposite generate* structures: in the end, we don't want to generate DL
     * for a FDD-UL band, right?
     *
     * But.. maintain the toSend structures, as they will be used to send
     * feedback or other messages, like DCI.
     */

    if (!IsTdd(pattern))
    {
        if (HasUlSlot(pattern))
        {
            generateDl->clear();
            toSendDl->clear();
        }
        else
        {
            generateUl->clear();
            toSendUl->clear();
        }
    }

    for (auto& list : (*generateUl))
    {
        std::stable_sort(list.second.begin(), list.second.end());
    }

    for (auto& list : (*generateDl))
    {
        std::stable_sort(list.second.begin(), list.second.end());
    }
}

void
NrGnbPhy::PushDlAllocation(const SfnSf& sfnSf) const
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(m_phySapUser);

    auto dci = m_phySapUser->GetDlCtrlDci();
    NS_ASSERT_MSG(dci->m_numSym <= 14,
                  "Invalid number of symbols: " << dci->m_numSym << " symbols. ");

    VarTtiAllocInfo dlCtrlVarTti(dci);

    SlotAllocInfo slotAllocInfo = SlotAllocInfo(sfnSf);

    slotAllocInfo.m_numSymAlloc = dlCtrlVarTti.m_dci->m_numSym;
    slotAllocInfo.m_type = SlotAllocInfo::DL;
    slotAllocInfo.m_varTtiAllocInfo.emplace_back(dlCtrlVarTti);

    m_phySapProvider->SetSlotAllocInfo(slotAllocInfo);
}

void
NrGnbPhy::PushUlAllocation(const SfnSf& sfnSf) const
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(m_phySapUser);

    auto dci = m_phySapUser->GetUlCtrlDci();
    NS_ASSERT_MSG(dci->m_numSym <= 14,
                  "Invalid number of symbols: " << dci->m_numSym << " symbols. ");
    VarTtiAllocInfo ulCtrlVarTti(dci);

    SlotAllocInfo slotAllocInfo = SlotAllocInfo(sfnSf);

    slotAllocInfo.m_numSymAlloc = ulCtrlVarTti.m_dci->m_numSym;
    slotAllocInfo.m_type = SlotAllocInfo::UL;
    slotAllocInfo.m_varTtiAllocInfo.emplace_back(ulCtrlVarTti);

    m_phySapProvider->SetSlotAllocInfo(slotAllocInfo);
}

void
NrGnbPhy::SetTddPattern(const std::vector<LteNrTddSlotType>& pattern)
{
    NS_LOG_FUNCTION(this);

    std::stringstream ss;

    for (const auto& v : pattern)
    {
        ss << v << "|";
    }
    NS_LOG_INFO("Set pattern : " << ss.str());

    m_tddPattern = pattern;

    m_generateDl.clear();
    m_generateUl.clear();
    m_toSendDl.clear();
    m_toSendUl.clear();
    m_dlHarqfbPosition.clear();

    GenerateStructuresFromPattern(pattern,
                                  &m_toSendDl,
                                  &m_toSendUl,
                                  &m_generateDl,
                                  &m_generateUl,
                                  &m_dlHarqfbPosition,
                                  GetN0Delay(),
                                  GetN2Delay() + m_cellSpecificKoffset,
                                  GetN1Delay() + m_cellSpecificKoffset,
                                  GetL1L2CtrlLatency());
}

void
NrGnbPhy::ScheduleStartEventLoop(uint32_t nodeId, uint16_t frame, uint8_t subframe, uint16_t slot)
{
    NS_LOG_FUNCTION(this);
    Simulator::ScheduleWithContext(nodeId,
                                   MilliSeconds(0),
                                   &NrGnbPhy::StartEventLoop,
                                   this,
                                   frame,
                                   subframe,
                                   slot);
}

void
NrGnbPhy::StartEventLoop(uint16_t frame, uint8_t subframe, uint16_t slot)
{
    NS_LOG_FUNCTION(this);
    NS_LOG_DEBUG("PHY starting. Configuration: "
                 << std::endl
                 << "\t TxPower: " << m_txPower << " dBm" << std::endl
                 << "\t NoiseFigure: " << m_noiseFigure << std::endl
                 << "\t N0: " << m_n0Delay << std::endl
                 << "\t N1: " << m_n1Delay << std::endl
                 << "\t N2: " << m_n2Delay << std::endl
                 << "\t TbDecodeLatency: " << GetTbDecodeLatency().GetMicroSeconds() << " us "
                 << std::endl
                 << "\t Numerology: " << GetNumerology() << std::endl
                 << "\t SymbolsPerSlot: " << GetSymbolsPerSlot() << std::endl
                 << "\t Pattern: " << GetPattern() << std::endl
                 << "Attached to physical channel: " << std::endl
                 << "\t Channel bandwidth: " << GetChannelBandwidth() << " Hz" << std::endl
                 << "\t Channel central freq: " << GetCentralFrequency() << " Hz" << std::endl
                 << "\t Num. RB: " << GetRbNum());
    SfnSf startSlot(frame, subframe, slot, GetNumerology());
    CancelPreScheduledUlVarTtis();
    m_pendingToSendUlByDciSlot.clear();
    m_scheduledUlTargetSlots.clear();
    m_scheduledDlTargetSlots.clear();
    m_hasStartedSlot = false;
    m_startSlotFinished = false;
    m_sib19EvaluatedInLastStartedSlot = false;
    m_ctrlMsgsPoppedInLastStartedSlot = false;
    InitializeMessageList();
    StartSlot(startSlot);
}

void
NrGnbPhy::SetGnbCphySapUser(NrGnbCphySapUser* s)
{
    NS_LOG_FUNCTION(this);
    m_gnbCphySapUser = s;
}

NrGnbCphySapProvider*
NrGnbPhy::GetGnbCphySapProvider()
{
    NS_LOG_FUNCTION(this);
    return m_gnbCphySapProvider;
}

void
NrGnbPhy::SetNrFhPhySapProvider(NrFhPhySapProvider* s)
{
    m_nrFhPhySapProvider = s;
}

NrFhPhySapUser*
NrGnbPhy::GetNrFhPhySapUser()
{
    return m_nrFhPhySapUser;
}

uint32_t
NrGnbPhy::GetN0Delay() const
{
    return m_n0Delay;
}

uint32_t
NrGnbPhy::GetN1Delay() const
{
    return m_n1Delay;
}

uint32_t
NrGnbPhy::GetN2Delay() const
{
    return m_n2Delay;
}

void
NrGnbPhy::SetN0Delay(uint32_t delay)
{
    m_n0Delay = delay;
    SetTddPattern(m_tddPattern); // Update the generate/send structures
}

void
NrGnbPhy::SetN1Delay(uint32_t delay)
{
    m_n1Delay = delay;
    SetTddPattern(m_tddPattern); // Update the generate/send structures
}

void
NrGnbPhy::SetN2Delay(uint32_t delay)
{
    m_n2Delay = delay;
    SetTddPattern(m_tddPattern); // Update the generate/send structures
}

void
NrGnbPhy::SetCellSpecificKoffset(uint32_t kOffsetSlots)
{
    if (m_cellSpecificKoffset == kOffsetSlots)
    {
        return;
    }
    const uint32_t oldKoffset = m_cellSpecificKoffset;
    m_cellSpecificKoffset = kOffsetSlots;
    if (!m_tddPattern.empty())
    {
        SetTddPattern(m_tddPattern);
    }

    // When CellSpecificKoffset increases mid-simulation, attempt to migrate already-generated
    // unsent UL allocations tracked in m_pendingToSendUlByDciSlot from dciSlot + oldK2 to a
    // matching-type free slot dciSlot + newK2 while keeping NrMacSchedulerNs3::m_ulAllocationMap
    // synchronized. Any grant that cannot safely migrate (e.g., mixed TDD slot-type mismatch or
    // remapped DCI position) stays intact at oldTarget and drains via m_pendingToSendUlByDciSlot.
    if (!m_hasStartedSlot || kOffsetSlots <= oldKoffset || m_tddPattern.empty() || !HasUlSlot() ||
        m_pendingToSendUlByDciSlot.empty())
    {
        return;
    }

    const auto patternSize = static_cast<uint32_t>(m_tddPattern.size());
    const bool isTdd = IsTdd(m_tddPattern);
    const auto mu = static_cast<uint8_t>(GetNumerology());
    const uint64_t slotsPerSubframe = 1ULL << mu;
    const uint64_t slotsPerFrame = SfnSf::GetSubframesPerFrame() * slotsPerSubframe;

    auto sfnFromIndex = [mu, slotsPerSubframe, slotsPerFrame](uint64_t idx) {
        return SfnSf(static_cast<uint32_t>(idx / slotsPerFrame),
                     static_cast<uint8_t>((idx % slotsPerFrame) / slotsPerSubframe),
                     static_cast<uint16_t>(idx % slotsPerSubframe),
                     mu);
    };

    auto refreshSlotMeta = [](SlotAllocInfo& alloc) {
        std::stable_sort(alloc.m_varTtiAllocInfo.begin(), alloc.m_varTtiAllocInfo.end());
        alloc.m_numSymAlloc = alloc.GetAllocInfoNumSymbols();
        bool hasDl = false;
        bool hasUl = false;
        for (const auto& v : alloc.m_varTtiAllocInfo)
        {
            if (v.m_dci->m_format == DciInfoElementTdma::DL)
            {
                hasDl = true;
            }
            else if (v.m_dci->m_format == DciInfoElementTdma::UL)
            {
                hasUl = true;
            }
        }
        alloc.m_type = (hasDl && hasUl) ? SlotAllocInfo::BOTH
                       : hasDl          ? SlotAllocInfo::DL
                       : hasUl          ? SlotAllocInfo::UL
                                        : SlotAllocInfo::NONE;
    };

    // Track all UL target slots still referenced by any unsent DCI slot so no migration can
    // alias another pending DCI slot's target and emit duplicate UL DCIs.
    std::set<uint64_t> activePendingTargets;
    for (const auto& [dciSlotIdx, k2List] : m_pendingToSendUlByDciSlot)
    {
        for (const uint32_t k2 : k2List)
        {
            activePendingTargets.insert(dciSlotIdx + k2);
        }
    }

    // Iterate from largest pending dciSlot down so small K_offset increments (e.g., +1 slot)
    // vacate later slots before earlier grants migrate into them.
    for (auto dciIt = m_pendingToSendUlByDciSlot.rbegin();
         dciIt != m_pendingToSendUlByDciSlot.rend();
         ++dciIt)
    {
        const uint64_t dciSlotIdx = dciIt->first;
        const SfnSf dciSlot = sfnFromIndex(dciSlotIdx);
        const auto dciPos = static_cast<uint32_t>(dciSlotIdx % patternSize);
        auto newIt = m_toSendUl.find(dciPos);

        auto& pendingK2s = dciIt->second;
        std::vector<bool> newK2Claimed;
        if (newIt != m_toSendUl.end())
        {
            newK2Claimed.assign(newIt->second.size(), false);
            for (size_t newIdx = 0; newIdx < newIt->second.size(); ++newIdx)
            {
                if (std::find(pendingK2s.begin(), pendingK2s.end(), newIt->second[newIdx]) !=
                    pendingK2s.end())
                {
                    newK2Claimed[newIdx] = true;
                }
            }
        }

        for (size_t idx = pendingK2s.size(); idx-- > 0;)
        {
            const uint32_t oldK2 = pendingK2s[idx];
            if (oldK2 == 0 && dciSlotIdx == m_lastStartedSlot.Normalize())
            {
                continue;
            }
            SfnSf oldTarget = dciSlot;
            oldTarget.Add(oldK2);
            const uint64_t oldTargetIdx = oldTarget.Normalize();
            if (!SlotAllocInfoExists(oldTarget))
            {
                pendingK2s.erase(pendingK2s.begin() + static_cast<std::ptrdiff_t>(idx));
                activePendingTargets.erase(oldTargetIdx);
                continue;
            }

            SlotAllocInfo& oldAlloc = PeekSlotAllocInfo(oldTarget);
            std::deque<VarTtiAllocInfo> ulGrantsToMove;
            std::deque<VarTtiAllocInfo> ulCtrlsToCopy;
            std::deque<VarTtiAllocInfo> keptInOld;
            for (const auto& varTti : oldAlloc.m_varTtiAllocInfo)
            {
                if (varTti.m_dci->m_format == DciInfoElementTdma::UL)
                {
                    if (varTti.m_dci->m_type == DciInfoElementTdma::CTRL)
                    {
                        ulCtrlsToCopy.push_back(varTti);
                        keptInOld.push_back(varTti);
                    }
                    else
                    {
                        ulGrantsToMove.push_back(varTti);
                    }
                }
                else
                {
                    keptInOld.push_back(varTti);
                }
            }
            if (ulGrantsToMove.empty() && oldAlloc.m_buildRarList.empty())
            {
                pendingK2s.erase(pendingK2s.begin() + static_cast<std::ptrdiff_t>(idx));
                activePendingTargets.erase(oldTargetIdx);
                continue;
            }

            if (newIt == m_toSendUl.end() || newIt->second.empty())
            {
                continue;
            }

            const LteNrTddSlotType oldType = m_tddPattern[oldTargetIdx % patternSize];

            // Require exact TDD slot-type equality so pure-UL 13-symbol grants never move into
            // F slots (or vice versa), and require the destination slot to hold at most UL CTRL.
            size_t chosenNewIdx = newIt->second.size();
            for (size_t candIdx = newIt->second.size(); candIdx-- > 0;)
            {
                if (newK2Claimed[candIdx])
                {
                    continue;
                }
                const uint32_t candK2 = newIt->second[candIdx];
                if (candK2 <= oldK2)
                {
                    continue;
                }
                SfnSf candTarget = dciSlot;
                candTarget.Add(candK2);
                const uint64_t candTargetIdx = candTarget.Normalize();
                if (activePendingTargets.contains(candTargetIdx) ||
                    m_tddPattern[candTargetIdx % patternSize] != oldType ||
                    m_scheduledDlTargetSlots.contains(candTargetIdx))
                {
                    continue;
                }
                if (SlotAllocInfoExists(candTarget))
                {
                    const SlotAllocInfo& dstAlloc = PeekSlotAllocInfo(candTarget);
                    bool onlyUlCtrl = dstAlloc.m_buildRarList.empty();
                    for (const auto& v : dstAlloc.m_varTtiAllocInfo)
                    {
                        if (v.m_dci->m_format != DciInfoElementTdma::UL ||
                            v.m_dci->m_type != DciInfoElementTdma::CTRL)
                        {
                            onlyUlCtrl = false;
                            break;
                        }
                    }
                    if (!onlyUlCtrl)
                    {
                        continue;
                    }
                }
                chosenNewIdx = candIdx;
                break;
            }

            if (chosenNewIdx >= newIt->second.size())
            {
                continue;
            }

            const uint32_t newK2 = newIt->second[chosenNewIdx];
            SfnSf newTarget = dciSlot;
            newTarget.Add(newK2);
            const uint64_t newTargetIdx = newTarget.Normalize();

            // Preserve UL CTRL symbol reservation in NrMacSchedulerNs3::m_ulAllocationMap at
            // oldTarget when oldTarget is a DL-capable TDD slot whose ScheduleDl() has not yet
            // run, so ScheduleDl(oldTarget) never allocates DL DATA over keptInOld's UL CTRL.
            const bool keepOldUlCtrlInSched = isTdd && IsDlCapableSlot(oldType) &&
                                              !m_scheduledDlTargetSlots.contains(oldTargetIdx) &&
                                              !ulCtrlsToCopy.empty();

            if (m_phySapUser &&
                !m_phySapUser->RelocateUlSlotAllocation(oldTarget, newTarget, keepOldUlCtrlInSched))
            {
                continue;
            }

            newK2Claimed[chosenNewIdx] = true;
            activePendingTargets.erase(oldTargetIdx);
            activePendingTargets.insert(newTargetIdx);
            pendingK2s[idx] = newK2;
            m_scheduledUlTargetSlots.insert(newTargetIdx);
            CancelPreScheduledUlVarTtisForSlot(oldTarget);

            if (SlotAllocInfoExists(newTarget))
            {
                SlotAllocInfo& dstAlloc = PeekSlotAllocInfo(newTarget);
                bool dstHasUlCtrl = false;
                for (const auto& v : dstAlloc.m_varTtiAllocInfo)
                {
                    if (v.m_dci->m_format == DciInfoElementTdma::UL &&
                        v.m_dci->m_type == DciInfoElementTdma::CTRL)
                    {
                        dstHasUlCtrl = true;
                        break;
                    }
                }
                for (const auto& v : ulGrantsToMove)
                {
                    dstAlloc.m_varTtiAllocInfo.push_back(v);
                }
                if (!dstHasUlCtrl)
                {
                    for (const auto& v : ulCtrlsToCopy)
                    {
                        dstAlloc.m_varTtiAllocInfo.push_back(v);
                    }
                }
                dstAlloc.m_buildRarList.insert(dstAlloc.m_buildRarList.end(),
                                               oldAlloc.m_buildRarList.begin(),
                                               oldAlloc.m_buildRarList.end());
                oldAlloc.m_buildRarList.clear();
                oldAlloc.m_varTtiAllocInfo = std::move(keptInOld);
                refreshSlotMeta(dstAlloc);
                if (oldAlloc.m_varTtiAllocInfo.empty())
                {
                    RetrieveSlotAllocInfo(oldTarget);
                }
                else
                {
                    refreshSlotMeta(oldAlloc);
                }
            }
            else
            {
                SlotAllocInfo movedUl(newTarget);
                for (const auto& v : ulGrantsToMove)
                {
                    movedUl.m_varTtiAllocInfo.push_back(v);
                }
                for (const auto& v : ulCtrlsToCopy)
                {
                    movedUl.m_varTtiAllocInfo.push_back(v);
                }
                movedUl.m_buildRarList = std::move(oldAlloc.m_buildRarList);
                oldAlloc.m_buildRarList.clear();
                oldAlloc.m_varTtiAllocInfo = std::move(keptInOld);
                refreshSlotMeta(movedUl);
                if (oldAlloc.m_varTtiAllocInfo.empty())
                {
                    RetrieveSlotAllocInfo(oldTarget);
                }
                else
                {
                    refreshSlotMeta(oldAlloc);
                }
                PushBackSlotAllocInfo(movedUl);
            }
        }
    }

    if (m_hasStartedSlot && m_startSlotFinished)
    {
        SchedulePreSlotUlAllocations();
    }
}

uint32_t
NrGnbPhy::GetCellSpecificKoffset() const
{
    return m_cellSpecificKoffset;
}

void
NrGnbPhy::SetKmac(uint32_t kMacSlots)
{
    m_kMac = kMacSlots;
}

uint32_t
NrGnbPhy::GetKmac() const
{
    return m_kMac;
}

void
NrGnbPhy::SetNTaOffsetTc(uint32_t nTaOffsetTc)
{
    NS_LOG_FUNCTION(this << nTaOffsetTc);
    const bool explicitCall = m_constructionCompleted || (nTaOffsetTc > 0);
    const bool changed =
        (m_nTaOffsetTc != nTaOffsetTc) || (explicitCall && !m_hasExplicitNTaOffset);
    m_nTaOffsetTc = nTaOffsetTc;
    if (explicitCall)
    {
        m_hasExplicitNTaOffset = true;
    }
    if (!changed)
    {
        return;
    }

    RefreshPreSlotUlAllocations();
    if (m_isPrimary || PeekPointer(GetPrimaryGnbPhy()) == this)
    {
        if (auto gnbDev = DynamicCast<NrGnbNetDevice>(m_netDevice))
        {
            for (uint32_t cc = 0; cc < gnbDev->GetCcMapSize(); ++cc)
            {
                Ptr<NrGnbPhy> siblingPhy = gnbDev->GetPhy(static_cast<uint8_t>(cc));
                if (siblingPhy && PeekPointer(siblingPhy) != this &&
                    !siblingPhy->m_hasExplicitNTaOffset)
                {
                    siblingPhy->RefreshPreSlotUlAllocations();
                }
            }
        }
    }
}

uint32_t
NrGnbPhy::GetNTaOffsetTc() const
{
    return m_nTaOffsetTc;
}

bool
NrGnbPhy::HasExplicitNTaOffset() const
{
    return m_hasExplicitNTaOffset;
}

Ptr<NrUePhy>
NrGnbPhy::TryGetUePhyForCarrier(const Ptr<const NrUeNetDevice>& ueDev) const
{
    if (!ueDev)
    {
        return nullptr;
    }
    const uint32_t arfcn = DoGetArfcn();
    const auto ccMap = const_cast<NrUeNetDevice*>(PeekPointer(ueDev))->GetCcMap();
    for (const auto& [bwpId, bwp] : ccMap)
    {
        if (bwp && bwp->GetArfcn() == arfcn)
        {
            return bwp->GetPhy();
        }
    }
    return nullptr;
}

Time
NrGnbPhy::GetCellUlTaOffset() const
{
    if (m_hasExplicitNTaOffset)
    {
        return NrNtnTimingAdvance::TaOffsetFromTc(m_nTaOffsetTc);
    }
    if (Ptr<const NrGnbPhy> primary = GetPrimaryGnbPhy();
        primary && PeekPointer(primary) != this && primary->m_hasExplicitNTaOffset)
    {
        return NrNtnTimingAdvance::TaOffsetFromTc(primary->m_nTaOffsetTc);
    }

    // Auto-infer a single cell-wide N_TA_offset from registered NTN UEs when NTaOffsetTc was not
    // explicitly configured on NrGnbPhy (3GPP TS 38.213 Sec. 4.2, TS 38.133 Table 7.1.2-2).
    bool foundNtnUe = false;
    uint32_t inferredOffsetTc = 0;
    for (const auto& ueDev : m_deviceMap)
    {
        if (Ptr<NrUePhy> uePhy = TryGetUePhyForCarrier(ueDev))
        {
            if (Ptr<NrNtnTimingAdvance> ta = uePhy->GetNtnTimingAdvance())
            {
                const uint32_t ueOffsetTc = ta->GetNTaOffsetTc();
                if (!foundNtnUe)
                {
                    inferredOffsetTc = ueOffsetTc;
                    foundNtnUe = true;
                }
                else if (ueOffsetTc != inferredOffsetTc)
                {
                    NS_LOG_WARN("Conflicting UE NTaOffsetTc ("
                                << ueOffsetTc << " Tc) vs cell-wide inferred N_TA_offset ("
                                << inferredOffsetTc
                                << " Tc); enforcing single cell-wide N_TA_offset");
                }
            }
        }
    }
    return foundNtnUe ? NrNtnTimingAdvance::TaOffsetFromTc(inferredOffsetTc) : Time(0);
}

void
NrGnbPhy::RefreshPreSlotUlAllocations()
{
    if (m_hasStartedSlot && m_startSlotFinished)
    {
        CancelPendingPreScheduledUlVarTtis();
        SchedulePreSlotUlAllocations();
    }
}

void
NrGnbPhy::OnSlotAllocInfoPushed([[maybe_unused]] const SfnSf& sfn)
{
    if (m_hasStartedSlot && m_startSlotFinished)
    {
        SchedulePreSlotUlAllocations();
    }
}

bool
NrGnbPhy::IsPreScheduledUlVarTti(const SfnSf& targetSfn,
                                 const std::shared_ptr<DciInfoElementTdma>& dci) const
{
    for (const auto& entry : m_preScheduledUlVarTtis)
    {
        if (entry.targetSfn == targetSfn && entry.dci == dci)
        {
            return true;
        }
    }
    return false;
}

void
NrGnbPhy::PrunePreScheduledUlVarTtis()
{
    if (m_preScheduledUlVarTtis.empty() || !m_hasStartedSlot)
    {
        return;
    }
    const uint64_t curSlotIdx = m_currentSlot.Normalize();
    const uint16_t curMu = GetNumerology();
    m_preScheduledUlVarTtis.erase(
        std::remove_if(m_preScheduledUlVarTtis.begin(),
                       m_preScheduledUlVarTtis.end(),
                       [curSlotIdx, curMu](const PreScheduledUlVarTti& entry) {
                           return entry.targetSfn.GetNumerology() != curMu ||
                                  entry.targetSfn.Normalize() <= curSlotIdx;
                       }),
        m_preScheduledUlVarTtis.end());
}

void
NrGnbPhy::CancelPreScheduledUlVarTtis()
{
    for (auto& entry : m_preScheduledUlVarTtis)
    {
        if (entry.eventId.IsPending())
        {
            Simulator::Cancel(entry.eventId);
        }
    }
    m_preScheduledUlVarTtis.clear();
}

void
NrGnbPhy::CancelPendingPreScheduledUlVarTtis()
{
    m_preScheduledUlVarTtis.erase(
        std::remove_if(m_preScheduledUlVarTtis.begin(),
                       m_preScheduledUlVarTtis.end(),
                       [](PreScheduledUlVarTti& entry) {
                           if (entry.eventId.IsPending())
                           {
                               Simulator::Cancel(entry.eventId);
                               return true;
                           }
                           return false;
                       }),
        m_preScheduledUlVarTtis.end());
}

void
NrGnbPhy::CancelPreScheduledUlVarTtisForRnti(uint16_t rnti)
{
    m_preScheduledUlVarTtis.erase(
        std::remove_if(m_preScheduledUlVarTtis.begin(),
                       m_preScheduledUlVarTtis.end(),
                       [rnti](PreScheduledUlVarTti& entry) {
                           if (entry.dci && entry.dci->m_rnti == rnti)
                           {
                               if (entry.eventId.IsPending())
                               {
                                   Simulator::Cancel(entry.eventId);
                               }
                               return true;
                           }
                           return false;
                       }),
        m_preScheduledUlVarTtis.end());
}

void
NrGnbPhy::CancelPreScheduledUlVarTtisForSlot(const SfnSf& targetSfn)
{
    m_preScheduledUlVarTtis.erase(
        std::remove_if(m_preScheduledUlVarTtis.begin(),
                       m_preScheduledUlVarTtis.end(),
                       [&targetSfn](PreScheduledUlVarTti& entry) {
                           if (entry.targetSfn == targetSfn && entry.eventId.IsPending())
                           {
                               Simulator::Cancel(entry.eventId);
                               return true;
                           }
                           return false;
                       }),
        m_preScheduledUlVarTtis.end());
}

void
NrGnbPhy::SchedulePreSlotUlAllocations()
{
    NS_LOG_FUNCTION(this);
    if (!m_hasStartedSlot || !HasUlSlot() || GetSlotPeriod().IsZero())
    {
        return;
    }

    const uint16_t curMu = GetNumerology();
    if (m_lastStartedSlot.GetNumerology() != curMu)
    {
        return;
    }

    const Time taOffset = GetCellUlTaOffset();
    if (!taOffset.IsStrictlyPositive())
    {
        return;
    }

    const Time now = Simulator::Now();
    const Time slotPeriod = GetSlotPeriod();
    const Time symPeriod = GetSymbolPeriod();
    const Time nextSlotStart = m_lastSlotStart + slotPeriod;
    const uint64_t anchorSlotIdx = m_lastStartedSlot.Normalize();

    for (const auto& alloc : GetSlotAllocInfoList())
    {
        if (alloc.m_sfnSf.GetNumerology() != curMu)
        {
            continue;
        }
        const uint64_t allocSlotIdx = alloc.m_sfnSf.Normalize();
        if (allocSlotIdx <= anchorSlotIdx)
        {
            continue;
        }
        const Time allocSlotStart = m_lastSlotStart + slotPeriod * (allocSlotIdx - anchorSlotIdx);

        for (const auto& varTti : alloc.m_varTtiAllocInfo)
        {
            if (!varTti.m_dci || varTti.m_dci->m_format != DciInfoElementTdma::UL)
            {
                continue;
            }
            const Time dlRefTime = allocSlotStart + symPeriod * varTti.m_dci->m_symStart;
            const Time shiftedStart = (dlRefTime > taOffset) ? (dlRefTime - taOffset) : Time(0);
            if (shiftedStart >= allocSlotStart || shiftedStart >= nextSlotStart)
            {
                continue;
            }
            if (IsPreScheduledUlVarTti(alloc.m_sfnSf, varTti.m_dci))
            {
                continue;
            }

            const Time delay = (shiftedStart > now) ? (shiftedStart - now) : Time(0);
            EventId ev = Simulator::Schedule(delay,
                                             &NrGnbPhy::StartUlVarTti,
                                             this,
                                             varTti.m_dci,
                                             alloc.m_sfnSf,
                                             dlRefTime,
                                             taOffset);
            m_preScheduledUlVarTtis.push_back(
                PreScheduledUlVarTti{alloc.m_sfnSf, varTti.m_dci, ev});
            NS_LOG_INFO("Pre-scheduled UL allocation "
                        << *(varTti.m_dci) << " for slot " << alloc.m_sfnSf << " with delay "
                        << delay.As(Time::US) << " (N_TA_offset=" << taOffset.As(Time::US) << ")");
        }
    }
}

Ptr<const NrGnbPhy>
NrGnbPhy::GetPrimaryGnbPhy() const
{
    if (m_isPrimary || !m_netDevice)
    {
        return this;
    }
    if (auto gnbDev = DynamicCast<NrGnbNetDevice>(m_netDevice))
    {
        for (uint32_t cc = 0; cc < gnbDev->GetCcMapSize(); ++cc)
        {
            Ptr<NrGnbPhy> phy = gnbDev->GetPhy(cc);
            if (phy && phy->m_isPrimary)
            {
                return phy;
            }
        }
        if (gnbDev->GetCcMapSize() > 0)
        {
            return gnbDev->GetPhy(0);
        }
    }
    return this;
}

Time
NrGnbPhy::GetCellCommonTa() const
{
    Ptr<const NrGnbPhy> primary = GetPrimaryGnbPhy();
    if (!primary || !primary->m_hasSib19)
    {
        return Time(0);
    }
    NrNtnTaCommonInfo info;
    info.taCommonSec = primary->m_sib19.taCommonSec;
    info.taCommonDriftSecPerSec = primary->m_sib19.taCommonDriftSecPerSec;
    info.taCommonDriftVariant = primary->m_sib19.taCommonDriftVariantSecPerSec2;
    info.epochTime = primary->m_sib19.epochTime;
    return Seconds(info.Evaluate(Simulator::Now()));
}

Time
NrGnbPhy::GetUeTimingAdvance([[maybe_unused]] uint16_t rnti) const
{
    // Pure gNB-side cell reference TA fallback used only before a UE's first
    // over-the-air NTN_TA_REPORT arrives (TS 38.321 Sec. 5.4.8 / 6.1.3.52).
    Ptr<const NrGnbPhy> primary = GetPrimaryGnbPhy();
    const bool isNtnCell = (m_cellSpecificKoffset > 0) ||
                           (primary && (primary->m_hasSib19 || primary->m_cellSpecificKoffset > 0));
    if (!isNtnCell)
    {
        return Time(0);
    }

    double taSec = GetCellCommonTa().GetSeconds();

    Vector satPos(0.0, 0.0, 0.0);
    if (m_spectrumPhy && m_spectrumPhy->GetMobility())
    {
        satPos = nr_ntn::GetEcefPosition(m_spectrumPhy->GetMobility());
    }
    else if (primary && primary->m_hasSib19)
    {
        satPos = primary->m_sib19.satPositionEcef;
    }

    double altM = 0.0;
    if (satPos.GetLength() > 6.0e6)
    {
        altM = std::max(
            0.0,
            GeographicPositions::CartesianToGeographicCoordinates(satPos,
                                                                  GeographicPositions::WGS84)
                .z);
    }
    else if (satPos.z > 0.0)
    {
        altM = satPos.z;
    }

    taSec += (2.0 * altM) / nr_ntn::SPEED_OF_LIGHT_MPS;
    return Seconds(std::max(0.0, taSec));
}

uint16_t
NrGnbPhy::GetUlNumerology() const
{
    if (HasUlSlot())
    {
        return GetNumerology();
    }
    if (auto gnbDev = DynamicCast<NrGnbNetDevice>(m_netDevice))
    {
        bool foundPaired = false;
        uint16_t maxPairedMu = 0;
        if (auto bwpMgr = gnbDev->GetBwpManager())
        {
            for (const auto& [sourceBwp, outputBwp] : bwpMgr->GetOutputLinks())
            {
                if (outputBwp != GetBwpId() || sourceBwp >= gnbDev->GetCcMapSize())
                {
                    continue;
                }
                Ptr<NrGnbPhy> ulPhy = gnbDev->GetPhy(static_cast<uint8_t>(sourceBwp));
                if (ulPhy && ulPhy->HasUlSlot())
                {
                    const uint16_t ulMu = ulPhy->GetNumerology();
                    maxPairedMu = foundPaired ? std::max(maxPairedMu, ulMu) : ulMu;
                    foundPaired = true;
                }
            }
        }
        if (foundPaired)
        {
            return maxPairedMu;
        }

        bool foundAnyUl = false;
        uint16_t maxUlMu = 0;
        for (uint32_t cc = 0; cc < gnbDev->GetCcMapSize(); ++cc)
        {
            Ptr<NrGnbPhy> ulPhy = gnbDev->GetPhy(static_cast<uint8_t>(cc));
            if (ulPhy && ulPhy->HasUlSlot())
            {
                const uint16_t ulMu = ulPhy->GetNumerology();
                maxUlMu = foundAnyUl ? std::max(maxUlMu, ulMu) : ulMu;
                foundAnyUl = true;
            }
        }
        if (foundAnyUl)
        {
            return maxUlMu;
        }
    }
    return GetNumerology();
}

Ptr<const NrGnbPhy>
NrGnbPhy::GetPairedDlGnbPhy() const
{
    if (HasDlSlot())
    {
        return this;
    }
    if (auto gnbDev = DynamicCast<NrGnbNetDevice>(m_netDevice))
    {
        if (auto bwpMgr = gnbDev->GetBwpManager())
        {
            const auto& links = bwpMgr->GetOutputLinks();
            if (auto it = links.find(GetBwpId());
                it != links.end() && it->second < gnbDev->GetCcMapSize())
            {
                Ptr<NrGnbPhy> dlPhy = gnbDev->GetPhy(static_cast<uint8_t>(it->second));
                if (dlPhy && dlPhy->HasDlSlot())
                {
                    return dlPhy;
                }
            }
        }
        Ptr<const NrGnbPhy> primary = GetPrimaryGnbPhy();
        if (primary && primary->HasDlSlot())
        {
            return primary;
        }
        for (uint32_t cc = 0; cc < gnbDev->GetCcMapSize(); ++cc)
        {
            Ptr<NrGnbPhy> dlPhy = gnbDev->GetPhy(static_cast<uint8_t>(cc));
            if (dlPhy && dlPhy->HasDlSlot())
            {
                return dlPhy;
            }
        }
    }
    return this;
}

Time
NrGnbPhy::GetNextCtrlMsgTxTime() const
{
    const Time slotPeriod = GetSlotPeriod();
    const uint32_t l1l2 = GetL1L2CtrlLatency();
    Time txTime = Simulator::Now() + slotPeriod * l1l2;
    if (m_hasStartedSlot && !slotPeriod.IsZero())
    {
        const bool currentSlotAlreadyPopped =
            m_startSlotFinished || m_ctrlMsgsPoppedInLastStartedSlot;
        const uint32_t offsetSlots = currentSlotAlreadyPopped ? (l1l2 + 1) : l1l2;
        txTime = m_lastSlotStart + slotPeriod * offsetSlots;
    }
    if (!HasDlSlot())
    {
        // Outgoing control messages (e.g., RAR) generated on a UL-only BWP are routed to the
        // paired DL PHY, which defers mid-slot arrivals to the next DL slot start boundary.
        Ptr<const NrGnbPhy> dlPhy = GetPairedDlGnbPhy();
        if (dlPhy && PeekPointer(dlPhy) != this && !dlPhy->GetSlotPeriod().IsZero())
        {
            const Time dlSlotPeriod = dlPhy->GetSlotPeriod();
            const Time dlAnchor = dlPhy->m_hasStartedSlot ? dlPhy->m_lastSlotStart : Time(0);
            const int64_t slotSteps = dlSlotPeriod.GetTimeStep();
            const int64_t relSteps = (txTime - dlAnchor).GetTimeStep();
            if (relSteps >= 0)
            {
                const int64_t k = (relSteps + slotSteps - 1) / slotSteps;
                txTime = dlAnchor + Time(k * slotSteps);
            }
        }
    }
    return txTime;
}

Time
NrGnbPhy::GetDlCtrlDuration() const
{
    Ptr<const NrGnbPhy> dlPhy = GetPairedDlGnbPhy();
    if (!dlPhy || !dlPhy->m_phySapUser || dlPhy->GetSymbolPeriod().IsZero())
    {
        return Time(0);
    }
    return dlPhy->GetSymbolPeriod() * dlPhy->m_phySapUser->GetDlCtrlSymbols();
}

void
NrGnbPhy::EnqueueCtrlMessageForSlot(const Ptr<NrControlMessage>& m, const SfnSf& txSfn)
{
    NS_LOG_FUNCTION(this << txSfn);
    if (!m)
    {
        return;
    }
    if (m_hasStartedSlot && m_currentSlot.GetNumerology() == txSfn.GetNumerology() &&
        txSfn.Normalize() < m_currentSlot.Normalize())
    {
        NS_LOG_WARN("Dropping slot-pinned control message targeting past slot "
                    << txSfn << " (current slot " << m_currentSlot << ")");
        return;
    }
    m_scheduledCtrlMsgs[txSfn.Normalize()].push_back(m);
}

bool
NrGnbPhy::HasScheduledCtrlMsgs(const SfnSf& sfn) const
{
    auto it = m_scheduledCtrlMsgs.find(sfn.Normalize());
    return it != m_scheduledCtrlMsgs.end() && !it->second.empty();
}

std::vector<uint32_t>
NrGnbPhy::GetToSendUlForSlot(const SfnSf& slot) const
{
    if (auto it = m_pendingToSendUlByDciSlot.find(slot.Normalize());
        it != m_pendingToSendUlByDciSlot.end())
    {
        return it->second;
    }
    if (m_tddPattern.empty())
    {
        return {};
    }
    const auto slotN = static_cast<uint32_t>(slot.Normalize() % m_tddPattern.size());
    if (auto it = m_toSendUl.find(slotN); it != m_toSendUl.end())
    {
        return it->second;
    }
    return {};
}

bool
NrGnbPhy::IsBroadcastDlCtrlSlot(const SfnSf& dlSfn) const
{
    Ptr<const NrGnbPhy> primary = GetPrimaryGnbPhy();
    if (!primary || !primary->m_isPrimary)
    {
        return false;
    }
    if (dlSfn.GetSlot() != 0)
    {
        return false;
    }
    if (!primary->m_tddPattern.empty())
    {
        const uint64_t pos = dlSfn.Normalize() % primary->m_tddPattern.size();
        if (!primary->IsDlCapableSlot(primary->m_tddPattern[pos]))
        {
            return false;
        }
    }
    // Primary DL PHY transmits MIB at subframe 0 slot 0 and SIB1 at subframe 5 slot 0.
    if (dlSfn.GetSubframe() == 0 || dlSfn.GetSubframe() == 5)
    {
        return true;
    }
    if (primary->m_hasSib19)
    {
        const Time slotPeriod = primary->GetSlotPeriod();
        if (slotPeriod.IsZero())
        {
            return false;
        }
        if (primary->m_sib19Periodicity <= MilliSeconds(1))
        {
            return true;
        }
        const int64_t sfNs = MilliSeconds(1).GetNanoSeconds();
        const int64_t perNs = primary->m_sib19Periodicity.GetNanoSeconds();
        const int64_t effPeriodNs = ((perNs + sfNs - 1) / sfNs) * sfNs;
        // SfnSf::m_frameNum is a monotonic 32-bit frame counter (GetSfn() wraps modulo 1024),
        // so Normalize() does not wrap at 10.24 s; derive dlTimeNs directly from slot index.
        int64_t dlTimeNs = 0;
        if (primary->m_hasStartedSlot &&
            primary->m_lastStartedSlot.GetNumerology() == dlSfn.GetNumerology())
        {
            const int64_t slotDelta = static_cast<int64_t>(dlSfn.Normalize()) -
                                      static_cast<int64_t>(primary->m_lastStartedSlot.Normalize());
            dlTimeNs =
                primary->m_lastSlotStart.GetNanoSeconds() + slotDelta * slotPeriod.GetNanoSeconds();
        }
        else
        {
            dlTimeNs = (slotPeriod * dlSfn.Normalize()).GetNanoSeconds();
        }
        int64_t anchorNs = (primary->m_lastSib19TxTime == Time::Min())
                               ? 0
                               : primary->m_lastSib19TxTime.GetNanoSeconds();
        if (primary->m_pendingSib19)
        {
            SfnSf cand = primary->m_hasStartedSlot
                             ? primary->m_lastStartedSlot
                             : SfnSf(0, 0, 0, static_cast<uint8_t>(primary->GetNumerology()));
            if (primary->m_hasStartedSlot && primary->m_sib19EvaluatedInLastStartedSlot)
            {
                cand.Add(1);
            }
            const uint32_t slotsPerSubframe = 1U << cand.GetNumerology();
            const uint32_t patternLen =
                std::max<uint32_t>(1, static_cast<uint32_t>(primary->m_tddPattern.size()));
            const uint32_t maxSearchSlots = patternLen * slotsPerSubframe + slotsPerSubframe;
            for (uint32_t step = 0; step < maxSearchSlots; ++step)
            {
                if (cand.GetSlot() == 0 &&
                    (primary->m_tddPattern.empty() ||
                     primary->IsDlCapableSlot(
                         primary->m_tddPattern[cand.Normalize() % primary->m_tddPattern.size()])))
                {
                    break;
                }
                cand.Add(1);
            }
            if (primary->m_hasStartedSlot &&
                primary->m_lastStartedSlot.GetNumerology() == cand.GetNumerology())
            {
                const int64_t candDelta =
                    static_cast<int64_t>(cand.Normalize()) -
                    static_cast<int64_t>(primary->m_lastStartedSlot.Normalize());
                anchorNs = primary->m_lastSlotStart.GetNanoSeconds() +
                           candDelta * slotPeriod.GetNanoSeconds();
            }
            else
            {
                anchorNs = (slotPeriod * cand.Normalize()).GetNanoSeconds();
            }
        }
        const int64_t deltaNs = dlTimeNs - anchorNs;
        if (deltaNs >= 0 && (deltaNs % effPeriodNs) == 0)
        {
            return true;
        }
    }
    return false;
}

uint32_t
NrGnbPhy::GetDlCqiCtrlLatency() const
{
    return GetL1L2CtrlLatency() + 1;
}

uint32_t
NrGnbPhy::GetDlK0Delay(const SfnSf& dlSfn) const
{
    if (m_tddPattern.empty())
    {
        return m_n0Delay;
    }
    const auto patternSize = static_cast<uint32_t>(m_tddPattern.size());
    const auto targetPos = static_cast<uint32_t>(dlSfn.Normalize() % patternSize);
    for (const auto& [dciPos, k0List] : m_toSendDl)
    {
        for (const uint32_t k0 : k0List)
        {
            if ((dciPos + k0) % patternSize == targetPos)
            {
                return k0;
            }
        }
    }
    return m_n0Delay;
}

uint32_t
NrGnbPhy::GetDlK1Delay(const SfnSf& dlSfn) const
{
    if (m_tddPattern.empty() || m_dlHarqfbPosition.empty())
    {
        return m_n1Delay + m_cellSpecificKoffset;
    }
    const auto patternSize = static_cast<uint32_t>(m_tddPattern.size());
    const uint32_t k0 = GetDlK0Delay(dlSfn);
    const uint64_t dlIdx = dlSfn.Normalize();
    const uint64_t dciIdx = (dlIdx >= k0) ? (dlIdx - k0) : 0;
    const auto dciPos = static_cast<uint32_t>(dciIdx % patternSize);
    if (auto it = m_dlHarqfbPosition.find(dciPos); it != m_dlHarqfbPosition.end())
    {
        return it->second;
    }
    return m_n1Delay + m_cellSpecificKoffset;
}

uint32_t
NrGnbPhy::GetUlK2Delay(const SfnSf& ulSfn) const
{
    if (m_tddPattern.empty())
    {
        return m_n2Delay + m_cellSpecificKoffset;
    }
    const auto patternSize = static_cast<uint32_t>(m_tddPattern.size());
    const auto targetPos = static_cast<uint32_t>(ulSfn.Normalize() % patternSize);
    for (const auto& [dciPos, k2List] : m_toSendUl)
    {
        for (const uint32_t k2 : k2List)
        {
            if ((dciPos + k2) % patternSize == targetPos)
            {
                return k2;
            }
        }
    }
    return m_n2Delay + m_cellSpecificKoffset;
}

bool
NrGnbPhy::DoesFhAllocationFit(uint16_t bwpId,
                              uint32_t mcs,
                              uint32_t nRegs,
                              uint8_t dlRank,
                              uint8_t numSym) const
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(m_nrFhPhySapProvider);
    return m_nrFhPhySapProvider->DoesAllocationFit(bwpId, mcs, nRegs, dlRank, numSym);
}

BeamId
NrGnbPhy::GetBeamId(uint16_t rnti) const
{
    NS_LOG_FUNCTION(this);

    for (const auto& i : m_deviceMap)
    {
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(i);
        uint64_t ueRnti = GetUePhy(ueDev)->GetRnti();

        if (ueRnti == rnti && DynamicCast<UniformPlanarArray>(m_spectrumPhy->GetAntenna()))
        {
            NS_ASSERT(m_spectrumPhy->GetBeamManager());
            return m_spectrumPhy->GetBeamManager()->GetBeamId(i);
        }
    }
    return BeamId(0, 0);
}

Ptr<NrUePhy>
NrGnbPhy::GetUePhy(const Ptr<const NrUeNetDevice>& ueDev) const
{
    return ueDev->GetPhy(ueDev->GetArfcnBwpId(DoGetArfcn()));
}

void
NrGnbPhy::SetCam(const Ptr<NrChAccessManager>& cam)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(cam != nullptr);
    m_cam = cam;
    m_cam->SetAccessGrantedCallback(
        std::bind(&NrGnbPhy::ChannelAccessGranted, this, std::placeholders::_1));
    m_cam->SetAccessDeniedCallback(std::bind(&NrGnbPhy::ChannelAccessLost, this));
}

Ptr<NrChAccessManager>
NrGnbPhy::GetCam() const
{
    NS_LOG_FUNCTION(this);
    return m_cam;
}

void
NrGnbPhy::SetTxPower(double pow)
{
    m_txPower = pow;
}

double
NrGnbPhy::GetTxPower() const
{
    return m_txPower;
}

void
NrGnbPhy::SetSubChannels(const std::vector<int>& rbIndexVector, size_t nTotalAllocRbs)
{
    Ptr<SpectrumValue> txPsd = GetTxPowerSpectralDensity(rbIndexVector);
    NS_ASSERT(txPsd);

    // In case of UNIFORM_POWER_ALLOCATION_USED, the txPsd created by GetTxPowerSpectralDensity
    // assumed that the transmit power would be split only among RBs allocated to this signal/UE.
    // This assumption is false when there are concurrent transmissions on other RBs to other UEs
    // (OFDMA DL). To correct this, use the combined number of used RBs to scale down txPsd.
    if (GetPowerAllocationType() == NrSpectrumValueHelper::UNIFORM_POWER_ALLOCATION_USED)
    {
        auto scaling = double(rbIndexVector.size()) / double(nTotalAllocRbs);
        for (auto it = txPsd->ValuesBegin(); it != txPsd->ValuesEnd(); it++)
        {
            *it *= scaling;
        }
    }
    else
    {
        // UNIFORM_POWER_ALLOCATION_BW: no scaling required
    }

    m_spectrumPhy->SetTxPowerSpectralDensity(txPsd);
}

void
NrGnbPhy::QueueMib()
{
    NS_LOG_FUNCTION(this);
    NrRrcSap::MasterInformationBlock mib;
    mib.numerology = GetNumerology();
    mib.dlBandwidth = GetChannelBandwidth() / (1000 * 100);
    mib.systemFrameNumber = m_currentSlot.GetSfn();
    Ptr<NrMibMessage> mibMsg = Create<NrMibMessage>();
    mibMsg->SetSourceBwpArfcn(DoGetArfcn());
    mibMsg->SetMib(mib);
    EnqueueCtrlMsgNow(mibMsg);
}

void
NrGnbPhy::QueueSib()
{
    NS_LOG_FUNCTION(this);
    Ptr<NrSib1Message> msg = Create<NrSib1Message>();
    msg->SetSib1(m_sib1);
    msg->SetSourceBwpArfcn(DoGetArfcn());
    EnqueueCtrlMsgNow(msg);
}

void
NrGnbPhy::SetSib19(const NrRrcSap::SystemInformationBlockType19& sib19)
{
    m_sib19 = sib19;
    m_hasSib19 = true;
}

NrRrcSap::SystemInformationBlockType19
NrGnbPhy::GetSib19() const
{
    return m_sib19;
}

NrRrcSap::SystemInformationBlockType19
NrGnbPhy::GetCurrentSib19() const
{
    NS_LOG_FUNCTION(this);
    const Time now = Simulator::Now();
    NrRrcSap::SystemInformationBlockType19 sib19 = m_sib19;
    sib19.cellSpecificKoffsetSlots = m_cellSpecificKoffset;
    sib19.kMacSlots = m_kMac;
    if (!m_sib19ProviderCallback.IsNull())
    {
        m_sib19ProviderCallback(sib19);
    }
    else if (m_autoUpdateSib19Ephemeris && m_spectrumPhy && m_spectrumPhy->GetMobility())
    {
        const double dt = (now - sib19.epochTime).GetSeconds();
        if (dt != 0.0)
        {
            // TS 38.331 Sec. 6.3.1 (TA-Info-r17) / TS 38.213 Sec. 4.2:
            // Re-center the quadratic common-TA polynomial from sib19.epochTime to now.
            NrNtnTaCommonInfo taInfo;
            taInfo.taCommonSec = sib19.taCommonSec;
            taInfo.taCommonDriftSecPerSec = sib19.taCommonDriftSecPerSec;
            taInfo.taCommonDriftVariant = sib19.taCommonDriftVariantSecPerSec2;
            taInfo.epochTime = sib19.epochTime;
            sib19.taCommonSec = taInfo.Evaluate(now);
            sib19.taCommonDriftSecPerSec += sib19.taCommonDriftVariantSecPerSec2 * dt;
        }
        Ptr<MobilityModel> mob = m_spectrumPhy->GetMobility();
        sib19.satPositionEcef = nr_ntn::GetEcefPosition(mob);
        sib19.satVelocityEcef = mob->GetVelocity();
        sib19.epochTime = now;
    }
    return sib19;
}

bool
NrGnbPhy::HasSib19() const
{
    return m_hasSib19;
}

void
NrGnbPhy::SetSib19Periodicity(Time periodicity)
{
    m_sib19Periodicity = periodicity;
}

void
NrGnbPhy::RequestImmediateSib19Broadcast()
{
    NS_LOG_FUNCTION(this);
    if (m_hasSib19)
    {
        m_pendingSib19 = true;
    }
}

void
NrGnbPhy::SetAutoUpdateSib19Ephemeris(bool enable)
{
    m_autoUpdateSib19Ephemeris = enable;
}

void
NrGnbPhy::SetSib19EphemerisProvider(Sib19ProviderCallback cb)
{
    m_sib19ProviderCallback = cb;
}

void
NrGnbPhy::QueueSib19()
{
    NS_LOG_FUNCTION(this);
    const Time now = Simulator::Now();
    NrRrcSap::SystemInformationBlockType19 sib19 = GetCurrentSib19();
    m_sib19 = sib19;
    Ptr<NrSib19Message> msg = Create<NrSib19Message>();
    msg->SetSib19(sib19);
    msg->SetSourceBwpArfcn(DoGetArfcn());
    EnqueueCtrlMsgNow(msg);
    m_lastSib19TxTime = now;
    m_pendingSib19 = false;
}

bool
NrGnbPhy::IsDlCapableSlot(LteNrTddSlotType slotType) const
{
    return slotType != LteNrTddSlotType::UL;
}

void
NrGnbPhy::CallMacForSlotIndication(const SfnSf& currentSlot)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(!m_generateDl.empty() || !m_generateUl.empty());

    m_phySapUser->SetCurrentSfn(currentSlot);

    const uint64_t curSlotIdx = currentSlot.Normalize();
    const uint32_t l1l2 = GetL1L2CtrlLatency();

    while (!m_pendingToSendUlByDciSlot.empty() &&
           m_pendingToSendUlByDciSlot.begin()->first < curSlotIdx)
    {
        m_pendingToSendUlByDciSlot.erase(m_pendingToSendUlByDciSlot.begin());
    }
    while (!m_scheduledUlTargetSlots.empty() && *m_scheduledUlTargetSlots.begin() < curSlotIdx)
    {
        m_scheduledUlTargetSlots.erase(m_scheduledUlTargetSlots.begin());
    }
    while (!m_scheduledDlTargetSlots.empty() && *m_scheduledDlTargetSlots.begin() < curSlotIdx)
    {
        m_scheduledDlTargetSlots.erase(m_scheduledDlTargetSlots.begin());
    }

    const auto currentSlotN = static_cast<uint32_t>(curSlotIdx % m_tddPattern.size());
    const bool isTdd = IsTdd(m_tddPattern);

    // Snapshot generation vectors before calling into MAC so re-entrant trace callbacks
    // invoking SetCellSpecificKoffset() cannot invalidate iterators mid-loop.
    std::vector<uint32_t> ulGenList;
    if (auto it = m_generateUl.find(currentSlotN); it != m_generateUl.end())
    {
        ulGenList = it->second;
    }
    std::vector<uint32_t> dlGenList;
    if (auto it = m_generateDl.find(currentSlotN); it != m_generateDl.end())
    {
        dlGenList = it->second;
    }

    NS_LOG_DEBUG("Start Slot " << currentSlot << ". In position " << currentSlotN
                               << " there is a slot of type " << m_tddPattern[currentSlotN]);

    SfnSf dciSlot = currentSlot;
    dciSlot.Add(l1l2);
    const uint64_t dciSlotIdx = dciSlot.Normalize();
    m_pendingToSendUlByDciSlot[dciSlotIdx].clear();

    for (const auto& k2WithLatency : ulGenList)
    {
        SfnSf targetSlot = currentSlot;
        targetSlot.Add(k2WithLatency);
        const uint64_t targetIdx = targetSlot.Normalize();

        // Skip UL generation if a prior larger K_offset already scheduled UL for targetSlot
        // (or if DL was already scheduled on this TDD slot) to prevent double allocations.
        if (m_scheduledUlTargetSlots.contains(targetIdx) ||
            (isTdd && m_scheduledDlTargetSlots.contains(targetIdx)))
        {
            NS_LOG_DEBUG(" in slot " << currentSlot << " skipping UL for already-scheduled "
                                     << targetSlot);
            continue;
        }

        const uint64_t pos = targetIdx % m_tddPattern.size();
        const LteNrTddSlotType targetType = m_tddPattern[pos];
        m_scheduledUlTargetSlots.insert(targetIdx);
        if (k2WithLatency >= l1l2)
        {
            m_pendingToSendUlByDciSlot[dciSlotIdx].push_back(k2WithLatency - l1l2);
        }

        NS_LOG_DEBUG(" in slot " << currentSlot << " generate UL for " << targetSlot
                                 << " which is of type " << targetType);

        m_phySapUser->SlotUlIndication(targetSlot, targetType);
    }

    for (const auto& k0WithLatency : dlGenList)
    {
        SfnSf targetSlot = currentSlot;
        targetSlot.Add(k0WithLatency);
        const uint64_t targetIdx = targetSlot.Normalize();
        const uint64_t pos = targetIdx % m_tddPattern.size();
        const LteNrTddSlotType targetType = m_tddPattern[pos];
        m_scheduledDlTargetSlots.insert(targetIdx);

        NS_LOG_DEBUG(" in slot " << currentSlot << " generate DL for " << targetSlot
                                 << " which is of type " << targetType);

        m_phySapUser->SlotDlIndication(targetSlot, targetType);
    }
}

void
NrGnbPhy::StartSlot(const SfnSf& startSlot)
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT(m_channelStatus != TO_LOSE);

    m_currentSlot = startSlot;
    m_lastStartedSlot = startSlot;
    m_lastSlotStart = Simulator::Now();
    m_hasStartedSlot = true;
    m_startSlotFinished = false;
    m_sib19EvaluatedInLastStartedSlot = false;
    m_ctrlMsgsPoppedInLastStartedSlot = false;
    m_dlCtrlScheduledInCurrentSlot = false;
    m_statsGeneratedInCurrentSlot = false;

    struct StartSlotFinishGuard
    {
        bool& flag;

        ~StartSlotFinishGuard()
        {
            flag = true;
        }
    } startSlotFinishGuard{m_startSlotFinished};

    Simulator::Schedule(GetSlotPeriod(), &NrGnbPhy::EndSlot, this);

    // update the current slot allocation; if empty (e.g., at the beginning of simu)
    // then insert a dummy allocation, without anything.
    if (SlotAllocInfoExists(m_currentSlot))
    {
        m_currSlotAllocInfo = RetrieveSlotAllocInfo(m_currentSlot);
    }
    else
    {
        NS_LOG_WARN("No allocation for the current slot. Using an empty one");
        m_currSlotAllocInfo = SlotAllocInfo(m_currentSlot);
    }

    if (m_isPrimary)
    {
        if (m_currentSlot.GetSlot() == 0)
        {
            if (m_currentSlot.GetSubframe() == 0) // send MIB at the beginning of each frame
            {
                m_pendingMib = true;
            }
            else if (m_currentSlot.GetSubframe() == 5) // send SIB at beginning of second half-frame
            {
                m_pendingSib = true;
            }

            const bool sib19Due =
                m_hasSib19 &&
                (m_pendingSib19 || m_lastSib19TxTime == Time::Min() ||
                 (Simulator::Now() - m_lastSib19TxTime >= m_sib19Periodicity));
            const bool hasPendingSystemInfo = m_pendingMib || m_pendingSib || sib19Due;
            const bool canSendSystemInfo =
                hasPendingSystemInfo && IsDlCapableSlot(GetCurrentSlotType());
            if (canSendSystemInfo)
            {
                EnsureDlCtrlAllocation();

                if (m_pendingMib)
                {
                    QueueMib();
                    m_pendingMib = false;
                }
                if (m_pendingSib)
                {
                    QueueSib();
                    m_pendingSib = false;
                }
                if (sib19Due)
                {
                    QueueSib19();
                }
            }
        }
    }
    m_sib19EvaluatedInLastStartedSlot = true;

    if (!m_ctrlMsgs.empty() && IsDlCapableSlot(GetCurrentSlotType()) &&
        !m_currSlotAllocInfo.ContainsDlCtrlAllocation())
    {
        EnsureDlCtrlAllocation();
    }

    if (m_channelStatus == GRANTED)
    {
        NS_LOG_INFO("Channel granted");
        CallMacForSlotIndication(m_currentSlot);
        DoStartSlot();
    }
    else
    {
        bool hasFutureDci = false;
        const uint64_t currentSlotN = m_currentSlot.Normalize() % m_tddPattern.size();
        if (auto dlIt = m_toSendDl.find(currentSlotN); dlIt != m_toSendDl.end())
        {
            for (const auto& k0delay : dlIt->second)
            {
                if (k0delay == 0)
                {
                    continue;
                }
                SfnSf dlSfn = m_currentSlot;
                dlSfn.Add(k0delay);
                if (SlotAllocInfoExists(dlSfn))
                {
                    const SlotAllocInfo& dlSlot = PeekSlotAllocInfo(dlSfn);
                    if (dlSlot.ContainsDataAllocation())
                    {
                        hasFutureDci = true;
                        break;
                    }
                }
            }
        }
        if (!hasFutureDci)
        {
            for (const auto& k2delay : GetToSendUlForSlot(m_currentSlot))
            {
                if (k2delay == 0)
                {
                    continue;
                }
                SfnSf ulSfn = m_currentSlot;
                ulSfn.Add(k2delay);
                if (SlotAllocInfoExists(ulSfn))
                {
                    SlotAllocInfo& ulSlot = PeekSlotAllocInfo(ulSfn);
                    if (ulSlot.ContainsDataAllocation() || ulSlot.ContainsUlCtrlAllocation() ||
                        ulSlot.ContainsUlMsg3Allocation() || !ulSlot.m_buildRarList.empty())
                    {
                        hasFutureDci = true;
                        break;
                    }
                }
            }
        }
        // If there is a DL CTRL, try to obtain the channel to transmit it;
        // because, even if right now there isn't any message, maybe they
        // will come from another BWP.
        if (m_currSlotAllocInfo.ContainsDataAllocation() ||
            m_currSlotAllocInfo.ContainsDlCtrlAllocation() ||
            m_currSlotAllocInfo.ContainsUlMsg3Allocation() || hasFutureDci ||
            !IsCtrlMsgListEmpty() || HasScheduledCtrlMsgs(m_currentSlot))
        {
            // Request the channel access
            if (m_channelStatus == NONE)
            {
                NS_LOG_INFO("Channel not granted, request the channel");
                m_channelStatus = REQUESTED; // This goes always before RequestAccess()
                m_cam->RequestAccess();
                if (m_channelStatus == GRANTED)
                {
                    // Repetition but we can have a CAM that gives the channel
                    // instantaneously
                    NS_LOG_INFO("Channel granted; asking MAC for SlotIndication for the future and "
                                "then start the slot");
                    CallMacForSlotIndication(m_currentSlot);
                    DoStartSlot();
                    PrunePreScheduledUlVarTtis();
                    SchedulePreSlotUlAllocations();
                    return; // Exit without calling anything else
                }
            }
            // If the channel was not granted, queue back the allocation,
            // without calling the MAC for a new slot
            CancelPendingPreScheduledUlVarTtis();
            auto slotAllocCopy = m_currSlotAllocInfo;
            auto newSfnSf = slotAllocCopy.m_sfnSf;
            newSfnSf.Add(1);
            NS_LOG_INFO("Queueing allocation in front for " << newSfnSf);
            if (m_currSlotAllocInfo.ContainsDataAllocation())
            {
                NS_LOG_INFO("Reason: Current slot allocation has data");
            }
            else
            {
                NS_LOG_INFO("Reason: CTRL message list is not empty");
            }

            PushFrontSlotAllocInfo(newSfnSf, slotAllocCopy);
            const uint64_t curSlotIdx = m_currentSlot.Normalize();
            if (!m_pendingToSendUlByDciSlot.empty())
            {
                std::map<uint64_t, std::vector<uint32_t>> shifted;
                for (auto& [slotIdx, k2List] : m_pendingToSendUlByDciSlot)
                {
                    if (slotIdx >= curSlotIdx)
                    {
                        shifted.emplace(slotIdx + 1, std::move(k2List));
                    }
                }
                m_pendingToSendUlByDciSlot = std::move(shifted);
            }
            if (!m_scheduledUlTargetSlots.empty())
            {
                std::set<uint64_t> shifted;
                for (uint64_t slotIdx : m_scheduledUlTargetSlots)
                {
                    if (slotIdx >= curSlotIdx)
                    {
                        shifted.insert(slotIdx + 1);
                    }
                }
                m_scheduledUlTargetSlots = std::move(shifted);
            }
            if (!m_scheduledDlTargetSlots.empty())
            {
                std::set<uint64_t> shifted;
                for (uint64_t slotIdx : m_scheduledDlTargetSlots)
                {
                    if (slotIdx >= curSlotIdx)
                    {
                        shifted.insert(slotIdx + 1);
                    }
                }
                m_scheduledDlTargetSlots = std::move(shifted);
            }
        }
        else
        {
            // It's an empty slot; ask the MAC for a new one (maybe a new data will arrive..)
            // and just let the current one go away
            NS_LOG_INFO("Empty slot, but asking MAC for SlotIndication for the future, maybe there "
                        "will be data");
            const uint64_t curSlotIdx = m_currentSlot.Normalize();
            while (!m_pendingToSendUlByDciSlot.empty() &&
                   m_pendingToSendUlByDciSlot.begin()->first <= curSlotIdx)
            {
                m_pendingToSendUlByDciSlot.erase(m_pendingToSendUlByDciSlot.begin());
            }
            CallMacForSlotIndication(m_currentSlot);
        }
        // If we have the UL CTRL, then schedule it (we are listening, so
        // we don't need the channel.

        if (!m_currSlotAllocInfo.m_varTtiAllocInfo.empty())
        {
            const Time taOffset = GetCellUlTaOffset();
            for (const auto& alloc : m_currSlotAllocInfo.m_varTtiAllocInfo)
            {
                if (alloc.m_dci->m_type == DciInfoElementTdma::CTRL &&
                    alloc.m_dci->m_format == DciInfoElementTdma::UL)
                {
                    if (!IsPreScheduledUlVarTti(m_currentSlot, alloc.m_dci))
                    {
                        const Time nominalOffset = GetSymbolPeriod() * alloc.m_dci->m_symStart;
                        const Time start =
                            (nominalOffset > taOffset) ? (nominalOffset - taOffset) : Time(0);
                        NS_LOG_INFO("Schedule UL CTRL at " << start);
                        Simulator::Schedule(start, &NrGnbPhy::UlCtrl, this, alloc.m_dci);
                    }
                }
                else if (alloc.m_dci->m_type == DciInfoElementTdma::SRS &&
                         alloc.m_dci->m_format == DciInfoElementTdma::UL)
                {
                    if (!IsPreScheduledUlVarTti(m_currentSlot, alloc.m_dci))
                    {
                        const Time nominalOffset = GetSymbolPeriod() * alloc.m_dci->m_symStart;
                        const Time start =
                            (nominalOffset > taOffset) ? (nominalOffset - taOffset) : Time(0);
                        NS_LOG_INFO("Schedule UL SRS at " << start);
                        Simulator::Schedule(start, &NrGnbPhy::UlSrs, this, alloc.m_dci);
                    }
                }
            }
        }
    }

    PrunePreScheduledUlVarTtis();
    SchedulePreSlotUlAllocations();
}

void
NrGnbPhy::DoCheckOrReleaseChannel()
{
    NS_LOG_FUNCTION(this);

    NS_ASSERT(m_channelStatus == GRANTED);
    // The channel is granted, we have to check if we maintain it for the next
    // slot or we have to release it.

    // Assuming the scheduler assign contiguous symbol
    uint8_t lastDlSymbol = 0;
    for (auto& dci : m_currSlotAllocInfo.m_varTtiAllocInfo)
    {
        if (dci.m_dci->m_type == DciInfoElementTdma::DATA &&
            dci.m_dci->m_format == DciInfoElementTdma::DL)
        {
            lastDlSymbol =
                std::max(lastDlSymbol,
                         static_cast<uint8_t>(dci.m_dci->m_symStart + dci.m_dci->m_numSym));
        }
    }

    Time lastDataTime = GetSymbolPeriod() * lastDlSymbol;

    if (GetSlotPeriod() - lastDataTime > MicroSeconds(25))
    {
        NS_LOG_LOGIC("Last symbol of data: " << +lastDlSymbol
                                             << ", to the end of slot we still have "
                                             << (GetSlotPeriod() - lastDataTime).GetMicroSeconds()
                                             << " us, so we're going to lose the channel");
        m_channelStatus = TO_LOSE;
    }
    else
    {
        NS_LOG_LOGIC("Last symbol of data: " << +lastDlSymbol
                                             << ", to the end of slot we still have "
                                             << (GetSlotPeriod() - lastDataTime).GetMicroSeconds()
                                             << " us, so we're NOT going to lose the channel");
    }
}

std::shared_ptr<DciInfoElementTdma>
NrGnbPhy::EnsureDlCtrlAllocation()
{
    NS_LOG_FUNCTION(this);
    for (const auto& alloc : m_currSlotAllocInfo.m_varTtiAllocInfo)
    {
        if (alloc.m_dci->m_type == DciInfoElementTdma::CTRL &&
            alloc.m_dci->m_format == DciInfoElementTdma::DL)
        {
            return alloc.m_dci;
        }
    }

    auto dlCtrlDci = m_phySapUser->GetDlCtrlDci();
    VarTtiAllocInfo dlCtrlSlot(dlCtrlDci);
    m_currSlotAllocInfo.m_varTtiAllocInfo.push_front(dlCtrlSlot);
    m_currSlotAllocInfo.m_numSymAlloc = m_currSlotAllocInfo.GetAllocInfoNumSymbols();
    if (m_currSlotAllocInfo.m_type == SlotAllocInfo::NONE)
    {
        m_currSlotAllocInfo.m_type = SlotAllocInfo::DL;
    }
    else if (m_currSlotAllocInfo.m_type == SlotAllocInfo::UL)
    {
        m_currSlotAllocInfo.m_type = SlotAllocInfo::BOTH;
    }
    NS_ASSERT_MSG(m_currSlotAllocInfo.m_numSymAlloc <= GetSymbolsPerSlot(),
                  "Invalid number of symbols: " << m_currSlotAllocInfo.m_numSymAlloc
                                                << " symbols. ");
    return dlCtrlDci;
}

void
NrGnbPhy::EncodeCtrlMsg(const Ptr<NrControlMessage>& msg)
{
    NS_LOG_FUNCTION(this);
    NrPhy::EncodeCtrlMsg(msg);

    // Wake up a DL-capable PHY when another BWP routes a control message here
    // at the current slot boundary after StartSlot() already finished without
    // scheduling DL CTRL (e.g., DL-before-UL BWP order on empty startup slots
    // or TDD F slots carrying only UL allocations).
    if (!m_hasStartedSlot || !m_startSlotFinished || m_lastSlotStart != Simulator::Now() ||
        m_dlCtrlScheduledInCurrentSlot || !IsDlCapableSlot(GetCurrentSlotType()) ||
        m_phySapUser == nullptr)
    {
        return;
    }

    if (m_channelStatus == NONE)
    {
        if (m_cam == nullptr)
        {
            return;
        }
        NS_LOG_INFO("Channel not granted for routed DL CTRL, request the channel");
        m_channelStatus = REQUESTED;
        m_cam->RequestAccess();
        if (m_channelStatus == GRANTED)
        {
            DoCheckOrReleaseChannel();
        }
    }

    if (m_channelStatus != GRANTED && m_channelStatus != TO_LOSE)
    {
        return;
    }

    std::shared_ptr<DciInfoElementTdma> dlCtrlDci;
    if (!m_statsGeneratedInCurrentSlot)
    {
        dlCtrlDci = EnsureDlCtrlAllocation();
        GenerateAllocationStatistics(m_currSlotAllocInfo);
        m_statsGeneratedInCurrentSlot = true;
        m_currSlotAllocInfo.m_varTtiAllocInfo.clear();
    }
    else
    {
        dlCtrlDci = m_phySapUser->GetDlCtrlDci();
    }

    m_dlCtrlScheduledInCurrentSlot = true;
    const Time varTtiStart = GetSymbolPeriod() * dlCtrlDci->m_symStart;
    Simulator::Schedule(varTtiStart, &NrGnbPhy::StartVarTti, this, dlCtrlDci);
    NS_LOG_INFO("Scheduled late-routed DL CTRL allocation " << *dlCtrlDci << " at " << varTtiStart);
}

void
NrGnbPhy::RetrievePrepareEncodeCtrlMsgs()
{
    NS_LOG_FUNCTION(this);
    // Keep the order in which the messages were produced (queued messages
    // such as MIB and SIB1 first, then DL and UL DCIs); sorting Ptr lists
    // orders them by heap address, which differs from run to run
    auto ctrlMsgs = PopCurrentSlotCtrlMsgs();
    m_ctrlMsgsPoppedInLastStartedSlot = true;
    const uint64_t curSlotIdx = m_currentSlot.Normalize();
    while (!m_scheduledCtrlMsgs.empty() && m_scheduledCtrlMsgs.begin()->first < curSlotIdx)
    {
        m_scheduledCtrlMsgs.erase(m_scheduledCtrlMsgs.begin());
    }
    if (auto schedIt = m_scheduledCtrlMsgs.find(curSlotIdx); schedIt != m_scheduledCtrlMsgs.end())
    {
        ctrlMsgs.splice(ctrlMsgs.end(), schedIt->second);
        m_scheduledCtrlMsgs.erase(schedIt);
    }
    ctrlMsgs.splice(ctrlMsgs.end(), RetrieveMsgsFromDCIs(m_currentSlot));

    if (m_netDevice != nullptr)
    {
        DynamicCast<NrGnbNetDevice>(m_netDevice)->RouteOutgoingCtrlMsgs(ctrlMsgs, GetBwpId());
    }
    else
    {
        // No netDevice (that could happen in tests) so just redirect them to us
        for (const auto& msg : ctrlMsgs)
        {
            EncodeCtrlMsg(msg);
        }
    }
}

void
NrGnbPhy::GenerateAllocationStatistics(const SlotAllocInfo& allocInfo) const
{
    NS_LOG_FUNCTION(this);
    std::unordered_set<uint16_t> activeUe;
    uint32_t availRb = GetRbNum();
    uint32_t dataReg = 0;
    uint32_t ctrlReg = 0;
    uint32_t dataSym = 0;
    uint32_t ctrlSym = 0;

    for (const auto& allocation : allocInfo.m_varTtiAllocInfo)
    {
        uint32_t rbg = std::count(allocation.m_dci->m_rbgBitmask.begin(),
                                  allocation.m_dci->m_rbgBitmask.end(),
                                  1);

        // First: Store the RNTI of the UE in the active list
        if (allocation.m_dci->m_rnti != 0)
        {
            activeUe.insert(allocation.m_dci->m_rnti);
        }

        auto rbgUsed = (rbg * GetNumRbPerRbg()) * allocation.m_dci->m_numSym;
        if (allocation.m_dci->m_type == DciInfoElementTdma::DATA ||
            allocation.m_dci->m_type == DciInfoElementTdma::MSG3)
        {
            dataReg += rbgUsed;
        }
        else
        {
            ctrlReg += rbgUsed;
        }
    }
    const auto nSymUsed = allocInfo.GetAllocInfoNumSymbols();
    ctrlSym = allocInfo.GetAllocInfoNumSymbols(DciInfoElementTdma::VarTtiType::CTRL);
    dataSym = allocInfo.GetAllocInfoNumSymbols(DciInfoElementTdma::VarTtiType::DATA |
                                               DciInfoElementTdma::VarTtiType::MSG3);

    NS_ASSERT_MSG(nSymUsed == allocInfo.m_numSymAlloc,
                  "Allocated " << +allocInfo.m_numSymAlloc << " but only " << +nSymUsed
                               << " written in stats");

    m_phySlotDataStats(allocInfo.m_sfnSf,
                       activeUe.size(),
                       dataReg,
                       dataSym,
                       availRb,
                       GetSymbolsPerSlot() - ctrlSym,
                       GetBwpId(),
                       GetCellId());
    m_phySlotCtrlStats(allocInfo.m_sfnSf,
                       activeUe.size(),
                       ctrlReg,
                       ctrlSym,
                       availRb,
                       GetSymbolsPerSlot() - dataSym,
                       GetBwpId(),
                       GetCellId());
}

void
NrGnbPhy::DoStartSlot()
{
    NS_LOG_FUNCTION(this);
    // This assert has to be re-evaluated for NR-U.
    // We can have messages before we weren't able to tx them before.
    // Messages encoded at this very instant are fine: another BWP's PHY may have
    // just routed them here (e.g., a RAR from the UL carrier of an FDD cell,
    // whose slot boundary coincides with this one), and they will be transmitted
    // during the slot that is starting. Only messages older than a slot indicate
    // that a previous slot failed to transmit them.
    NS_ASSERT(m_ctrlMsgs.empty() || m_ctrlMsgsEncodedAt >= Simulator::Now() - GetSlotPeriod());

    uint64_t currentSlotN = m_currentSlot.Normalize() % m_tddPattern.size();

    NS_LOG_DEBUG("Start Slot " << m_currentSlot << " of type " << m_tddPattern[currentSlotN]);
    NS_ASSERT_MSG(m_currSlotAllocInfo.m_numSymAlloc <= 14,
                  "Invalid number of symbols: " << m_currSlotAllocInfo.m_numSymAlloc
                                                << " symbols. ");

    // Check channel release and dispatch control messages (e.g., RAR, UL DCI,
    // SRS DCI targeting future slots at currentSlot + K2) even when the
    // current slot has no VarTTI allocations of its own.
    DoCheckOrReleaseChannel();

    RetrievePrepareEncodeCtrlMsgs();

    if (!m_ctrlMsgs.empty() && IsDlCapableSlot(GetCurrentSlotType()) &&
        !m_currSlotAllocInfo.ContainsDlCtrlAllocation())
    {
        EnsureDlCtrlAllocation();
    }

    GenerateAllocationStatistics(m_currSlotAllocInfo);
    m_statsGeneratedInCurrentSlot = true;

    if (m_currSlotAllocInfo.m_varTtiAllocInfo.empty())
    {
        return;
    }

    NS_LOG_DEBUG("Allocations of the current slot: " << std::endl << m_currSlotAllocInfo);

    PrepareRbgAllocationMap(m_currSlotAllocInfo.m_varTtiAllocInfo);

    if (m_nrFhPhySapProvider &&
        m_nrFhPhySapProvider->GetFhControlMethod() == NrFhControl::FhControlMethod::Dropping)
    {
        HandleFhDropping();
    }

    FillTheEvent();
}

void
NrGnbPhy::PrepareRbgAllocationMap(const std::deque<VarTtiAllocInfo>& allocations)
{
    NS_LOG_FUNCTION(this);

    // Start with a clean RBG allocation bitmask
    m_rbgAllocationPerSym.clear();

    // Create RBG map to know where to put power in DL
    for (const auto& allocation : allocations)
    {
        if (allocation.m_dci->m_type != DciInfoElementTdma::CTRL)
        {
            if (allocation.m_dci->m_format == DciInfoElementTdma::DL)
            {
                // In m_rbgAllocationPerSym, store only the DL RBG set to 1:
                // these will used to put power
                StoreRBGAllocation(&m_rbgAllocationPerSym, allocation.m_dci);
            }

            // For statistics, store UL/DL allocations
            StoreRBGAllocation(&m_rbgAllocationPerSymDataStat, allocation.m_dci);
        }
    }

    for (const auto& s : m_rbgAllocationPerSymDataStat)
    {
        auto& rbgAllocation = s.second;
        m_rbStatistics(m_currentSlot,
                       s.first,
                       FromRBGBitmaskToRBAssignment(rbgAllocation),
                       GetBwpId(),
                       GetCellId());
    }

    m_rbgAllocationPerSymDataStat.clear();
}

void
NrGnbPhy::HandleFhDropping()
{
    NS_LOG_FUNCTION(this);
    NS_LOG_DEBUG("Dropping FH control messages that do not fit in the available FH BW");
    std::vector<size_t> indexesToDelete;
    std::vector<size_t> shuffledIndexes(m_currSlotAllocInfo.m_varTtiAllocInfo.size());
    std::iota(shuffledIndexes.begin(), shuffledIndexes.end(), 0); // Fill with 0, 1, …, n-1
    // Shuffle the indexes to randomize the order of processing
    Shuffle(shuffledIndexes.begin(), shuffledIndexes.end(), m_fhRng);
    // Example usage: Access elements using shuffled indexes
    for (size_t index : shuffledIndexes)
    {
        std::shared_ptr<DciInfoElementTdma> dci =
            m_currSlotAllocInfo.m_varTtiAllocInfo[index].m_dci; // Access by shuffled index

        NS_ASSERT(dci != nullptr);
        if (dci->m_type == DciInfoElementTdma::DATA && dci->m_format == DciInfoElementTdma::DL)
        {
            NS_LOG_DEBUG("Checking DCI " << *dci << " for FH allocation fit");
            // Check if the DCI allocation fits in the FH BW
            // If it does not fit, mark it for deletion
            // If it fits, update traces based on dropped data
            long rbgAssigned = std::count(dci->m_rbgBitmask.begin(), dci->m_rbgBitmask.end(), 1);

            if (DoesFhAllocationFit(GetBwpId(),
                                    dci->m_mcs,
                                    rbgAssigned * dci->m_numSym,
                                    dci->m_rank,
                                    dci->m_numSym) == 0)
            {
                NS_LOG_DEBUG("Dropping DCI " << *dci << " because it does not fit in FH BW");
                indexesToDelete.push_back(index); // Add index to the list
            }
            else
            {
                m_nrFhPhySapProvider->UpdateTracesBasedOnDroppedData(GetBwpId(),
                                                                     dci->m_mcs,
                                                                     rbgAssigned,
                                                                     dci->m_numSym,
                                                                     dci->m_rank);
            }
        }
        else
        {
            NS_LOG_DEBUG("Skipping non-DL CTRL DCI " << *dci);
            continue; // Skip non-DL CTRL DCIs
        }
    }

    // Sort indexesToDelete in ascending order
    std::stable_sort(indexesToDelete.begin(), indexesToDelete.end());

    // Delete elements in reverse order to avoid invalidating indexes
    for (auto it = indexesToDelete.rbegin(); it != indexesToDelete.rend(); ++it)
    {
        m_currSlotAllocInfo.m_varTtiAllocInfo.erase(m_currSlotAllocInfo.m_varTtiAllocInfo.begin() +
                                                    *it);
    }
}

void
NrGnbPhy::FillTheEvent()
{
    NS_LOG_FUNCTION(this);

    const Time cellTaOffset = GetCellUlTaOffset();
    uint8_t lastSymStart = 0;
    for (const auto& allocation : m_currSlotAllocInfo.m_varTtiAllocInfo)
    {
        NS_ASSERT(lastSymStart <= allocation.m_dci->m_symStart);

        if (allocation.m_dci->m_type == DciInfoElementTdma::CTRL &&
            allocation.m_dci->m_format == DciInfoElementTdma::DL)
        {
            m_dlCtrlScheduledInCurrentSlot = true;
        }

        const Time nominalOffset = GetSymbolPeriod() * allocation.m_dci->m_symStart;
        if (allocation.m_dci->m_format == DciInfoElementTdma::UL)
        {
            if (IsPreScheduledUlVarTti(m_currentSlot, allocation.m_dci))
            {
                NS_LOG_INFO("Skipping already pre-scheduled UL allocation "
                            << *(allocation.m_dci) << " for slot " << m_currentSlot);
            }
            else
            {
                const Time dlRefTime = m_lastSlotStart + nominalOffset;
                const Time varTtiStart =
                    (nominalOffset > cellTaOffset) ? (nominalOffset - cellTaOffset) : Time(0);
                Simulator::Schedule(varTtiStart,
                                    &NrGnbPhy::StartUlVarTti,
                                    this,
                                    allocation.m_dci,
                                    m_currentSlot,
                                    dlRefTime,
                                    cellTaOffset);
                NS_LOG_INFO("Scheduled UL allocation "
                            << *(allocation.m_dci) << " at " << varTtiStart
                            << " (N_TA_offset=" << cellTaOffset.As(Time::US) << ")");
            }
        }
        else
        {
            Simulator::Schedule(nominalOffset, &NrGnbPhy::StartVarTti, this, allocation.m_dci);
            NS_LOG_INFO("Scheduled allocation " << *(allocation.m_dci) << " at " << nominalOffset);
        }
        lastSymStart = allocation.m_dci->m_symStart;
    }

    m_currSlotAllocInfo.m_varTtiAllocInfo.clear();
}

void
NrGnbPhy::StoreRBGAllocation(std::unordered_map<uint8_t, std::vector<bool>>* map,
                             const std::shared_ptr<DciInfoElementTdma>& dci) const
{
    NS_LOG_FUNCTION(this);

    auto itAlloc = map->find(dci->m_symStart);
    if (itAlloc == map->end())
    {
        itAlloc = map->insert(std::make_pair(dci->m_symStart, dci->m_rbgBitmask)).first;
    }
    else
    {
        auto& existingRBGBitmask = itAlloc->second;
        NS_ASSERT(existingRBGBitmask.size() == dci->m_rbgBitmask.size());
        for (uint32_t i = 0; i < existingRBGBitmask.size(); ++i)
        {
            existingRBGBitmask.at(i) = existingRBGBitmask.at(i) || dci->m_rbgBitmask.at(i);
        }
    }
}

std::list<Ptr<NrControlMessage>>
NrGnbPhy::RetrieveDciFromAllocation(const SlotAllocInfo& alloc,
                                    const DciInfoElementTdma::DciFormat& format,
                                    uint32_t kDelay,
                                    uint32_t k1Delay)
{
    NS_LOG_FUNCTION(this);
    std::list<Ptr<NrControlMessage>> ctrlMsgs;

    if (!alloc.m_buildRarList.empty())
    {
        Ptr<NrRarMessage> ulMsg3DciMsg = Create<NrRarMessage>();
        ulMsg3DciMsg->SetRaRnti(1); // todo: set proper RA-RNTI
        for (const auto& rarIt : alloc.m_buildRarList)
        {
            NrRarMessage::Rar rar{};
            // RA preamble and RNTI should be set before by MAC/scheduler
            NS_ASSERT(rarIt.raPreambleId != 255);
            rar.rarPayload = rarIt;
            rar.rarPayload.k2Delay = kDelay;
            ulMsg3DciMsg->AddRar(rar);

            NS_LOG_INFO("In slot " << m_currentSlot << " PHY retrieves the RAR message for RNTI "
                                   << rar.rarPayload.ulMsg3Dci->m_rnti << " RA preamble Id "
                                   << +rar.rarPayload.raPreambleId << " at:" << Simulator::Now()
                                   << " for slot:" << alloc.m_sfnSf << " kDelay:" << kDelay
                                   << "k1Delay:" << k1Delay);
            ulMsg3DciMsg->SetSourceBwpArfcn(DoGetArfcn());
        }
        if (format == DciInfoElementTdma::UL)
        {
            ctrlMsgs.emplace_back(ulMsg3DciMsg);
        }
    }

    for (const auto& dlAlloc : alloc.m_varTtiAllocInfo)
    {
        if (dlAlloc.m_dci->m_type != DciInfoElementTdma::CTRL &&
            dlAlloc.m_dci->m_type != DciInfoElementTdma::MSG3 // we are sending MSG3 grant via RAR
                                                              // message, we cannot also send UL DCI
            && dlAlloc.m_dci->m_format == format)
        {
            auto& dciElem = dlAlloc.m_dci;
            NS_ASSERT(dciElem->m_format == format);
            NS_ASSERT_MSG(dciElem->m_symStart + dciElem->m_numSym <= GetSymbolsPerSlot(),
                          "symStart: " << static_cast<uint32_t>(dciElem->m_symStart)
                                       << " numSym: " << static_cast<uint32_t>(dciElem->m_numSym)
                                       << " symPerSlot: "
                                       << static_cast<uint32_t>(GetSymbolsPerSlot()));

            NS_LOG_INFO("Send DCI to RNTI " << dciElem->m_rnti << " from sym "
                                            << +dciElem->m_symStart << " to "
                                            << +dciElem->m_symStart + dciElem->m_numSym);

            Ptr<NrControlMessage> msg;

            if (dciElem->m_format == DciInfoElementTdma::DL)
            {
                Ptr<NrDlDciMessage> dciMsg = Create<NrDlDciMessage>(dciElem);

                dciMsg->SetSourceBwpArfcn(DoGetArfcn());
                dciMsg->SetKDelay(kDelay);
                dciMsg->SetK1Delay(k1Delay);
                msg = dciMsg;
            }
            else
            {
                Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(dciElem);

                dciMsg->SetSourceBwpArfcn(DoGetArfcn());
                dciMsg->SetKDelay(kDelay);
                msg = dciMsg;
            }

            ctrlMsgs.push_back(msg);
        }
    }
    return ctrlMsgs;
}

std::list<Ptr<NrControlMessage>>
NrGnbPhy::RetrieveMsgsFromDCIs(const SfnSf& currentSlot)
{
    std::list<Ptr<NrControlMessage>> ctrlMsgs;
    const uint64_t curSlotIdx = currentSlot.Normalize();
    const auto currentSlotN = static_cast<uint32_t>(curSlotIdx % m_tddPattern.size());

    uint32_t k1delay = 0;
    if (auto k1It = m_dlHarqfbPosition.find(currentSlotN); k1It != m_dlHarqfbPosition.end())
    {
        k1delay = k1It->second;
    }

    std::vector<uint32_t> dlK0Delays;
    if (auto dlIt = m_toSendDl.find(currentSlotN); dlIt != m_toSendDl.end())
    {
        dlK0Delays = dlIt->second;
    }

    const std::vector<uint32_t> ulK2Delays = GetToSendUlForSlot(currentSlot);

    // TODO: copy paste :(
    for (const auto& k0delay : dlK0Delays)
    {
        SfnSf targetSlot = currentSlot;

        targetSlot.Add(k0delay);

        if (targetSlot == currentSlot)
        {
            NS_LOG_DEBUG(" in slot " << currentSlot << " send DL DCI for the same slot");

            ctrlMsgs.splice(ctrlMsgs.end(),
                            RetrieveDciFromAllocation(m_currSlotAllocInfo,
                                                      DciInfoElementTdma::DL,
                                                      k0delay,
                                                      k1delay));
        }
        else if (SlotAllocInfoExists(targetSlot))
        {
            NS_LOG_DEBUG(" in slot " << currentSlot << " send DL DCI for " << targetSlot);

            ctrlMsgs.splice(ctrlMsgs.end(),
                            RetrieveDciFromAllocation(PeekSlotAllocInfo(targetSlot),
                                                      DciInfoElementTdma::DL,
                                                      k0delay,
                                                      k1delay));
        }
        else
        {
            NS_LOG_DEBUG("No allocation found for slot " << targetSlot);
        }
    }

    for (const auto& k2delay : ulK2Delays)
    {
        SfnSf targetSlot = currentSlot;

        targetSlot.Add(k2delay);

        if (targetSlot == currentSlot)
        {
            NS_LOG_DEBUG(" in slot " << currentSlot << " send UL DCI for the same slot");

            ctrlMsgs.splice(ctrlMsgs.end(),
                            RetrieveDciFromAllocation(m_currSlotAllocInfo,
                                                      DciInfoElementTdma::UL,
                                                      k2delay,
                                                      k1delay));
        }
        else if (SlotAllocInfoExists(targetSlot))
        {
            NS_LOG_DEBUG(" in slot " << currentSlot << " send UL DCI for " << targetSlot);

            ctrlMsgs.splice(ctrlMsgs.end(),
                            RetrieveDciFromAllocation(PeekSlotAllocInfo(targetSlot),
                                                      DciInfoElementTdma::UL,
                                                      k2delay,
                                                      k1delay));
        }
        else
        {
            NS_LOG_DEBUG("No allocation found for slot " << targetSlot);
        }
    }

    while (!m_pendingToSendUlByDciSlot.empty() &&
           m_pendingToSendUlByDciSlot.begin()->first <= curSlotIdx)
    {
        m_pendingToSendUlByDciSlot.erase(m_pendingToSendUlByDciSlot.begin());
    }

    return ctrlMsgs;
}

Time
NrGnbPhy::DlCtrl(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    NS_LOG_DEBUG("Starting DL CTRL TTI at symbol " << +m_currSymStart << " to "
                                                   << +m_currSymStart + dci->m_numSym);

    // TX control period
    Time varTtiPeriod = GetSymbolPeriod() * dci->m_numSym;

    bool transmitCsiRs = false;
    if (m_enableCsiRs)
    {
        // Check whether it is time to transmit CSI-RS
        uint16_t currentCsiRsOffset = m_currentSlot.Normalize() % m_csiRsPeriodicity;
        if (TimeToTransmitCsiRs(currentCsiRsOffset))
        {
            varTtiPeriod = ScheduleCsiRs(varTtiPeriod, currentCsiRsOffset);
            transmitCsiRs = true;
        }
    }

    // The function that is filling m_ctrlMsgs is NrPhy::encodeCtrlMsgs
    if (!m_ctrlMsgs.empty() || transmitCsiRs)
    {
        NS_LOG_DEBUG("gNB TXing DL CTRL with "
                     << m_ctrlMsgs.size() << " msgs, frame " << m_currentSlot << " symbols "
                     << static_cast<uint32_t>(dci->m_symStart) << "-"
                     << static_cast<uint32_t>(dci->m_symStart + dci->m_numSym - 1) << " start "
                     << Simulator::Now() << " end "
                     << Simulator::Now() + varTtiPeriod - NanoSeconds(1.0));
        for (auto& m_ctrlMsg : m_ctrlMsgs)
        {
            Ptr<NrControlMessage> msg = m_ctrlMsg;
            m_phyTxedCtrlMsgsTrace(m_currentSlot, GetCellId(), dci->m_rnti, GetBwpId(), msg);
        }

        SendCtrlChannels(varTtiPeriod -
                         NanoSeconds(1.0)); // -1 ns ensures control ends before data period
    }
    else
    {
        NS_LOG_DEBUG("No messages to send, skipping");
    }

    return varTtiPeriod;
}

bool
NrGnbPhy::TimeToTransmitCsiRs(uint16_t currentOffset) const
{
    if (!m_csiRsOffsetToUes.contains(currentOffset))
    {
        return false;
    }
    else
    {
        return !m_csiRsOffsetToUes.at(currentOffset).empty();
    }
}

void
NrGnbPhy::TransmitCsiRsPerUe(Ptr<NrUeNetDevice> ueDev)
{
    NS_LOG_FUNCTION(this);
    uint64_t rnti = GetUePhy(ueDev)->GetRnti();
    if (rnti == 0)
    {
        // The UE is registered at attachment, but it has no RNTI until it connects
        NS_LOG_DEBUG("Skipping CSI-RS towards UE with IMSI " << ueDev->GetImsi()
                                                             << ", which has no RNTI yet");
        return;
    }
    ChangeBeamformingVector(ueDev);

    NS_LOG_DEBUG("Transmitting CSI-RS towards UE with IMSI : " << ueDev->GetImsi() << " at slot:"
                                                               << +m_currentSlot.Normalize());
    m_spectrumPhy->StartTxCsiRs(rnti, 0);
}

Time
NrGnbPhy::ScheduleCsiRs(Time ctrlVarTti, uint16_t currentOffset)
{
    NS_ASSERT_MSG(!m_spectrumPhy->IsTransmitting(),
                  "Should have finished transmission of CTRL already.");

    if (m_csiRsModel == CSI_RS_PER_UE)
    {
        // CSI-RS is the duration of 1 nanosecond plus we want a
        // 1 nanosecond pause between the independent CSI-RS transmissions
        ctrlVarTti -= m_deviceMap.size() * NanoSeconds(2);

        uint16_t ueCounter = 0;
        for (auto& i : m_csiRsOffsetToUes.at(currentOffset))
        {
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(i);
            Simulator::Schedule(ctrlVarTti + NanoSeconds(2.0) * ueCounter,
                                &NrGnbPhy::TransmitCsiRsPerUe,
                                this,
                                ueDev);

            ueCounter++;
        }
    }
    return ctrlVarTti;
}

Time
NrGnbPhy::UlCtrl(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    NS_LOG_DEBUG("Starting UL CTRL TTI at symbol " << +m_currSymStart << " to "
                                                   << +m_currSymStart + dci->m_numSym);

    Time varTtiPeriod = GetSymbolPeriod() * dci->m_numSym;

    NS_LOG_DEBUG("gNB RXng UL CTRL frame "
                 << m_currentSlot << " symbols " << static_cast<uint32_t>(dci->m_symStart) << "-"
                 << static_cast<uint32_t>(dci->m_symStart + dci->m_numSym - 1) << " start "
                 << Simulator::Now() << " end " << Simulator::Now() + varTtiPeriod);
    return varTtiPeriod;
}

Time
NrGnbPhy::DlData(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);
    NS_LOG_DEBUG("Starting DL DATA TTI at symbol " << +m_currSymStart << " to "
                                                   << +m_currSymStart + dci->m_numSym << " for "
                                                   << +dci->m_rnti);

    Time varTtiPeriod = GetSymbolPeriod() * dci->m_numSym;

    Ptr<PacketBurst> pktBurst = GetPacketBurst(m_currentSlot, dci->m_symStart, dci->m_rnti);

    if (!pktBurst || pktBurst->GetNPackets() == 0)
    {
        // sometimes the UE will be scheduled when no data is queued.
        // In this case, don't send anything, don't put power... do nothing!
        return varTtiPeriod;
    }

    NS_LOG_INFO("gNB TXing DL DATA frame "
                << m_currentSlot << " symbols " << static_cast<uint32_t>(dci->m_symStart) << "-"
                << static_cast<uint32_t>(dci->m_symStart + dci->m_numSym - 1) << " start "
                << Simulator::Now() + NanoSeconds(1) << " end "
                << Simulator::Now() + varTtiPeriod - NanoSeconds(2.0));

    Simulator::Schedule(NanoSeconds(1.0),
                        &NrGnbPhy::SendDataChannels,
                        this,
                        pktBurst,
                        varTtiPeriod - NanoSeconds(2.0),
                        dci);

    return varTtiPeriod;
}

Time
NrGnbPhy::UlData(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    const Time taOffset = GetCellUlTaOffset();
    const Time dlRefTime = m_lastSlotStart + GetSymbolPeriod() * dci->m_symStart;
    return UlDataWithTiming(dci, m_currentSlot, dlRefTime, taOffset);
}

Time
NrGnbPhy::UlDataWithTiming(const std::shared_ptr<DciInfoElementTdma>& dci,
                           const SfnSf& targetSfn,
                           Time dlRefTime,
                           Time appliedTaOffset)
{
    NS_LOG_FUNCTION(this << targetSfn << dlRefTime << appliedTaOffset);

    NS_LOG_DEBUG("Starting UL DATA TTI for slot " << targetSfn << " at symbol " << +dci->m_symStart
                                                  << " to " << +dci->m_symStart + dci->m_numSym);

    Time varTtiPeriod = GetSymbolPeriod() * dci->m_numSym;

    if (dci->m_type != DciInfoElementTdma::MSG3 && m_ueRntiRegistryActive &&
        m_ueAttachedRnti.find(dci->m_rnti) == m_ueAttachedRnti.end())
    {
        NS_LOG_INFO("Ignoring UL DATA allocation for unattached/removed RNTI " << dci->m_rnti);
        return varTtiPeriod;
    }

    m_spectrumPhy->AddExpectedTbWithTimingRef(
        {dci->m_ndi,
         dci->m_tbSize,
         dci->m_mcs,
         dci->m_rank,
         dci->m_rnti,
         FromRBGBitmaskToRBAssignment(dci->m_rbgBitmask),
         dci->m_harqProcess,
         dci->m_rv,
         false,
         dci->m_symStart,
         dci->m_numSym,
         targetSfn,
         dci->m_harqFeedbackDisabled,
         dci->m_hasNdiToggle,
         dci->m_ndiToggle,
         dci->m_tbGenId},
        dlRefTime,
        appliedTaOffset);

    if (!m_spectrumPhy->IsTransmitting())
    {
        bool found = false;
        for (auto& i : m_deviceMap)
        {
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(i);
            Ptr<NrUePhy> uePhy = TryGetUePhyForCarrier(ueDev);
            if (uePhy && dci->m_rnti != 0 && dci->m_rnti == uePhy->GetRnti())
            {
                // Even if we change the beamforming vector, we hope that the scheduler
                // has scheduled UEs within the same beam (and, therefore, have the same
                // beamforming vector)
                // Beamforming vector should be available only when the node has a UPA antenna
                // device
                if (DynamicCast<UniformPlanarArray>(m_spectrumPhy->GetAntenna()))
                {
                    ChangeBeamformingVector(i); // assume the control signal is omni
                }
                found = true;
                break;
            }
        }
        // In case UE was not attached via NrHelper::AttachToGnb(),
        // assume quasi omni beamforming until we have the opportunity to scan for a beam
        if (!found)
        {
            ChangeBeamformingVector(nullptr);
        }
    }

    NS_LOG_INFO("GNB RXing UL DATA frame "
                << targetSfn << " symbols " << static_cast<uint32_t>(dci->m_symStart) << "-"
                << static_cast<uint32_t>(dci->m_symStart + dci->m_numSym - 1) << " start "
                << Simulator::Now() << " end " << Simulator::Now() + varTtiPeriod);
    return varTtiPeriod;
}

void
NrGnbPhy::StartUlVarTti(const std::shared_ptr<DciInfoElementTdma>& dci,
                        const SfnSf& targetSfn,
                        Time dlRefTime,
                        Time appliedTaOffset)
{
    NS_LOG_FUNCTION(this << targetSfn << dlRefTime << appliedTaOffset);
    NS_ASSERT(dci && dci->m_format == DciInfoElementTdma::UL);

    if (DynamicCast<UniformPlanarArray>(m_spectrumPhy->GetAntenna()) &&
        !m_spectrumPhy->IsTransmitting())
    {
        ChangeToQuasiOmniBeamformingVector(); // assume the control signal is omni
    }

    if (targetSfn == m_currentSlot)
    {
        m_currSymStart = dci->m_symStart;
    }

    Time varTtiPeriod;
    if (dci->m_type == DciInfoElementTdma::CTRL)
    {
        varTtiPeriod = UlCtrl(dci);
    }
    else if (dci->m_type == DciInfoElementTdma::DATA || dci->m_type == DciInfoElementTdma::MSG3)
    {
        varTtiPeriod = UlDataWithTiming(dci, targetSfn, dlRefTime, appliedTaOffset);
    }
    else if (dci->m_type == DciInfoElementTdma::SRS)
    {
        varTtiPeriod = UlSrs(dci);
    }

    Simulator::Schedule(varTtiPeriod, &NrGnbPhy::EndVarTti, this, dci);
}

void
NrGnbPhy::ChangeBeamformingVector(Ptr<NrNetDevice> dev)
{
    auto beamManager = m_spectrumPhy->GetBeamManager();
    if (beamManager)
    {
        beamManager->ChangeBeamformingVector(dev);
    }
}

void
NrGnbPhy::ChangeToQuasiOmniBeamformingVector()
{
    auto beamManager = m_spectrumPhy->GetBeamManager();
    if (beamManager)
    {
        beamManager->ChangeToQuasiOmniBeamformingVector();
    }
}

Time
NrGnbPhy::UlSrs(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);

    NS_LOG_DEBUG("Starting UL SRS TTI at symbol " << +m_currSymStart << " to "
                                                  << +m_currSymStart + dci->m_numSym);

    Time varTtiPeriod = GetSymbolPeriod() * dci->m_numSym;

    m_spectrumPhy->AddExpectedSrsRnti(dci->m_rnti);

    if (!m_spectrumPhy->IsTransmitting())
    {
        bool found = false;

        // if yes, and the rnti for the current SRS is not found in the list,
        // the code will not abort
        for (auto& i : m_deviceMap)
        {
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(i);
            Ptr<NrUePhy> uePhy = TryGetUePhyForCarrier(ueDev);
            if (uePhy && dci->m_rnti != 0 && dci->m_rnti == uePhy->GetRnti())
            {
                // Even if we change the beamforming vector, we hope that the scheduler
                // has scheduled UEs within the same beam (and, therefore, have the same
                // beamforming vector)
                // Beamforming vector should be available only when the node has a UPA antenna
                // device
                if (DynamicCast<UniformPlanarArray>(m_spectrumPhy->GetAntenna()))
                {
                    ChangeBeamformingVector(i); // assume the control signal is omni
                }
                found = true;
                break;
            }
        }

        // In case UE was not attached via NrHelper::AttachToGnb(),
        // assume quasi omni beamforming until we have the opportunity to scan for a beam
        if (!found)
        {
            ChangeBeamformingVector(nullptr);
            NS_LOG_WARN("The UE for which is scheduled this SRS does not have yet initialized "
                        "RNTI. RAR message was not received yet.");
        }
    }

    NS_LOG_INFO("GNB RXing UL SRS frame "
                << m_currentSlot << " symbols " << static_cast<uint32_t>(dci->m_symStart) << "-"
                << static_cast<uint32_t>(dci->m_symStart + dci->m_numSym - 1) << " start "
                << Simulator::Now() << " end " << Simulator::Now() + varTtiPeriod);
    return varTtiPeriod;
}

void
NrGnbPhy::StartVarTti(const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);
    if (DynamicCast<UniformPlanarArray>(m_spectrumPhy->GetAntenna()))
    {
        ChangeToQuasiOmniBeamformingVector(); // assume the control signal is omni
    }
    m_currSymStart = dci->m_symStart;

    Time varTtiPeriod;

    if (dci->m_type == DciInfoElementTdma::CTRL)
    {
        if (dci->m_format == DciInfoElementTdma::DL)
        {
            varTtiPeriod = DlCtrl(dci);
        }
        else if (dci->m_format == DciInfoElementTdma::UL)
        {
            varTtiPeriod = UlCtrl(dci);
        }
    }
    else if (dci->m_type == DciInfoElementTdma::DATA || dci->m_type == DciInfoElementTdma::MSG3)
    {
        if (dci->m_format == DciInfoElementTdma::DL)
        {
            varTtiPeriod = DlData(dci);
        }
        else if (dci->m_format == DciInfoElementTdma::UL)
        {
            varTtiPeriod = UlData(dci);
        }
    }
    else if (dci->m_type == DciInfoElementTdma::SRS)
    {
        NS_ASSERT(dci->m_format == DciInfoElementTdma::UL);
        varTtiPeriod = UlSrs(dci);
    }

    Simulator::Schedule(varTtiPeriod, &NrGnbPhy::EndVarTti, this, dci);
}

void
NrGnbPhy::EndVarTti(const std::shared_ptr<DciInfoElementTdma>& lastDci)
{
    NS_LOG_FUNCTION(this << Simulator::Now().GetSeconds());

    NS_LOG_DEBUG("DCI started at symbol "
                 << static_cast<uint32_t>(lastDci->m_symStart) << " which lasted for "
                 << static_cast<uint32_t>(lastDci->m_numSym) << " symbols finished");
}

void
NrGnbPhy::EndSlot()
{
    NS_LOG_FUNCTION(this);

    Time slotStart = m_lastSlotStart + GetSlotPeriod() - Simulator::Now();

    if (m_channelStatus == TO_LOSE)
    {
        NS_LOG_INFO("Release the channel because we did not have any data to maintain the grant");
        m_channelStatus = NONE;
        m_channelLostTimer.Cancel();
    }

    NS_LOG_DEBUG("Slot started at " << m_lastSlotStart << " ended");

    if (m_nrFhPhySapProvider)
    {
        NS_LOG_DEBUG("End slot notified from PHY"); // TODO: Add active UEs nad BWPs?
        m_nrFhPhySapProvider->NotifyEndSlot(GetBwpId(), m_currentSlot);
    }

    m_currentSlot.Add(1);
    Simulator::Schedule(slotStart, &NrGnbPhy::StartSlot, this, m_currentSlot);
}

void
NrGnbPhy::SendDataChannels(const Ptr<PacketBurst>& pb,
                           const Time& varTtiPeriod,
                           const std::shared_ptr<DciInfoElementTdma>& dci)
{
    NS_LOG_FUNCTION(this);
    // update beamforming vectors (currently supports 1 user only)

    // In each time instance, there can only be a single BF vector. Only update BF vectors once
    // unless time has changed
    if (Simulator::Now() > m_lastBfChange)
    {
        NS_ASSERT_MSG(!m_spectrumPhy->IsTransmitting(),
                      "Cannot change analog BF after TX has started");
        m_lastBfChange = Simulator::Now();
        bool found = false;
        for (auto& i : m_deviceMap)
        {
            Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(i);
            uint64_t ueRnti = GetUePhy(ueDev)->GetRnti();
            if (dci->m_rnti == ueRnti)
            {
                if (DynamicCast<UniformPlanarArray>(m_spectrumPhy->GetAntenna()))
                {
                    ChangeBeamformingVector(i);
                }

                found = true;
                break;
            }
        }
        // In case UE was not attached via NrHelper::AttachToGnb(),
        // assume quasi omni beamforming until we have the opportunity to scan for a beam
        if (!found)
        {
            ChangeBeamformingVector(nullptr);
        }
    }

    // in the map we stored the RBG allocated by the MAC for this symbol.
    // If the transmission last n symbol (n > 1 && n < 12) the SetSubChannels
    // doesn't need to be called again. In fact, SendDataChannels will be
    // invoked only when the symStart changes.
    NS_ASSERT(m_rbgAllocationPerSym.find(dci->m_symStart) != m_rbgAllocationPerSym.end());
    auto nTotalAllocRbs =
        FromRBGBitmaskToRBAssignment(m_rbgAllocationPerSym.at(dci->m_symStart)).size();
    SetSubChannels(FromRBGBitmaskToRBAssignment(dci->m_rbgBitmask), nTotalAllocRbs);

    std::list<Ptr<NrControlMessage>> ctrlMsgs;
    m_spectrumPhy->StartTxDataFrames(pb, ctrlMsgs, dci, varTtiPeriod);
}

void
NrGnbPhy::SendCtrlChannels(const Time& varTtiPeriod)
{
    NS_LOG_FUNCTION(this << "Send Ctrl");

    std::vector<int> fullBwRb(GetRbNum());
    // The first time set the right values for the phy
    for (uint32_t i = 0; i < fullBwRb.size(); ++i)
    {
        fullBwRb[i] = static_cast<int>(i);
    }

    // Transmit power for the current signal is distributed over the full bandwidth. This is the
    // only signal, so the bandwidth occupied by all concurrent transmissions is also the full
    // bandwidth.
    SetSubChannels(fullBwRb, fullBwRb.size());

    m_spectrumPhy->StartTxDlControlFrames(m_ctrlMsgs, varTtiPeriod);
    m_ctrlMsgs.clear();
}

bool
NrUeNetDeviceByImsi::operator()(const Ptr<NrUeNetDevice>& a, const Ptr<NrUeNetDevice>& b) const
{
    return a->GetImsi() < b->GetImsi();
}

void
NrGnbPhy::AssignCsiRsOffset(const Ptr<NrUeNetDevice>& ueDevice)
{
    NS_LOG_FUNCTION(this);

    if (m_csiRsOffsetToUes.empty())
    {
        NS_ABORT_MSG_UNLESS(m_csiRsPeriodicity % m_tddPattern.size() == 0,
                            "CSI-RS periodicity should be a multiply of TDD pattern size");
        // how many patterns falls into the CSI periodicity
        uint8_t repetitions = m_csiRsPeriodicity / m_tddPattern.size();

        for (uint8_t round = 0; round < repetitions; ++round)
        {
            // count available slots for the CSI-RS
            for (size_t index = 0; index < m_tddPattern.size(); index++)
            {
                if (m_tddPattern[index] != LteNrTddSlotType::UL)
                {
                    m_csiRsOffsetToUes[m_tddPattern.size() * round + index] =
                        std::set<Ptr<NrUeNetDevice>, NrUeNetDeviceByImsi>();
                }
            }
        }
    }

    size_t lastAssignedOffset = m_csiRsOffsetToUes.begin()->second.size();

    // searching for the next available offset value
    for (auto& i : m_csiRsOffsetToUes)
    {
        if (i.second.size() < lastAssignedOffset)
        {
            i.second.emplace(ueDevice);
            NS_LOG_DEBUG("Assigning CSI-RS offset for UE with IMSI: " << ueDevice->GetImsi());
            return;
        }
        lastAssignedOffset = i.second.size();
    }
    // we are here because all the offset have the same number of users assigned so
    // the new user starts from the first offset value
    NS_LOG_DEBUG("Assigning CSI-RS offset for UE with IMSI: " << ueDevice->GetImsi());
    m_csiRsOffsetToUes.begin()->second.emplace(ueDevice);
}

bool
NrGnbPhy::RegisterUe(uint64_t imsi, const Ptr<NrUeNetDevice>& ueDevice)
{
    NS_LOG_FUNCTION(this << imsi);
    std::set<uint64_t>::iterator it;
    it = m_ueAttached.find(imsi);

    if (it == m_ueAttached.end())
    {
        m_ueAttached.insert(imsi);
        m_deviceMap.push_back(ueDevice);

        if (m_enableCsiRs && HasDlSlot(m_tddPattern))
        {
            AssignCsiRsOffset(ueDevice);
        }
        if (m_hasStartedSlot && m_startSlotFinished)
        {
            SchedulePreSlotUlAllocations();
        }
        return (true);
    }
    else
    {
        NS_LOG_ERROR("Programming error...UE already attached");
        return (false);
    }
}

void
NrGnbPhy::DeregisterUe(uint64_t imsi)
{
    NS_LOG_FUNCTION(this << imsi);
    if (m_ueAttached.erase(imsi) == 0)
    {
        return;
    }
    auto it = std::find_if(m_deviceMap.begin(), m_deviceMap.end(), [imsi](const auto& ueDevice) {
        return ueDevice->GetImsi() == imsi;
    });
    NS_ASSERT_MSG(it != m_deviceMap.end(), "Registered UE without a device");
    for (auto& [offset, ues] : m_csiRsOffsetToUes)
    {
        ues.erase(*it);
    }
    m_deviceMap.erase(it);
    if (!m_hasExplicitNTaOffset)
    {
        RefreshPreSlotUlAllocations();
    }
}

void
NrGnbPhy::PhyDataPacketReceived(const Ptr<Packet>& p)
{
    Simulator::ScheduleWithContext(m_netDevice->GetNode()->GetId(),
                                   GetTbDecodeLatency(),
                                   &NrGnbPhySapUser::ReceivePhyPdu,
                                   m_phySapUser,
                                   p);
}

void
NrGnbPhy::EmitDataCqiReport(const SpectrumValue& sinr, const SfnSf& sfn, uint8_t symStart)
{
    NS_LOG_FUNCTION(this << sinr << sfn << +symStart);

    NrMacSchedSapProvider::SchedUlCqiInfoReqParameters ulcqi;
    ulcqi.m_ulCqi.m_type = UlCqiInfo::PUSCH;
    for (auto it = sinr.ConstValuesBegin(); it != sinr.ConstValuesEnd(); ++it)
    {
        //   double sinrdb = 10 * std::log10 ((*it));
        //       NS_LOG_INFO ("ULCQI RB " << i << " value " << sinrdb);
        // convert from double to fixed point notaltion Sxxxxxxxxxxx.xxx
        //   int16_t sinrFp = nr::FfConverter::double2fpS11dot3 (sinrdb);
        ulcqi.m_ulCqi.m_sinr.push_back(
            *it); // will be processed by NrMacSchedulerCQIManagement::UlSBCQIReported, it will
                  // look into a map of assignment
    }

    // here we use the start symbol index of the var tti in place of the var tti index because
    // the absolute UL var tti index is not known to the scheduler when m_allocationMap gets
    // populated
    ulcqi.m_sfnSf = sfn;
    ulcqi.m_symStart = symStart;
    SpectrumValue newSinr = sinr;
    m_ulSinrTrace(0, newSinr, newSinr);
    m_phySapUser->UlCqiReport(ulcqi);
}

void
NrGnbPhy::GenerateDataCqiReport(const SpectrumValue& sinr)
{
    NS_LOG_FUNCTION(this << sinr);

    if (m_spectrumPhy && m_spectrumPhy->IsEvaluatingEndRxData())
    {
        const auto timingGroups = m_spectrumPhy->GetActiveUlRxTimingGroups();
        if (timingGroups.empty())
        {
            NS_LOG_INFO("Suppressing UL CQI report for unmatched UL DATA reception without "
                        "a bound ExpectedTb");
            return;
        }

        const auto numRbs = sinr.GetValuesN();
        for (const auto& group : timingGroups)
        {
            SpectrumValue maskedSinr(sinr.GetSpectrumModel());
            if (!group.rbBitmap.empty())
            {
                for (int rb : group.rbBitmap)
                {
                    if (rb >= 0 && static_cast<std::size_t>(rb) < numRbs)
                    {
                        maskedSinr[rb] = sinr[rb];
                    }
                }
            }
            else
            {
                maskedSinr = sinr;
            }
            EmitDataCqiReport(maskedSinr, group.sfn, group.symStart);
        }
        return;
    }

    EmitDataCqiReport(sinr, m_currentSlot, m_currSymStart);
}

void
NrGnbPhy::GenerateMimoDataCqiReport(const std::vector<MimoSinrChunk>& mimoChunks)
{
    NS_LOG_FUNCTION(this);

    const bool evaluatingEndRxData = m_spectrumPhy && m_spectrumPhy->IsEvaluatingEndRxData();
    std::vector<NrSpectrumPhy::ActiveUlRxTimingGroup> timingGroups;
    std::unordered_set<uint16_t> boundRntis;
    if (evaluatingEndRxData)
    {
        timingGroups = m_spectrumPhy->GetActiveUlRxTimingGroups();
        if (timingGroups.empty())
        {
            NS_LOG_INFO("Suppressing MIMO UL CQI report for unmatched UL DATA reception without "
                        "a bound ExpectedTb");
            return;
        }
        for (const auto& group : timingGroups)
        {
            for (const auto& [rnti, rbBitmap] : group.rntiRbBitmaps)
            {
                boundRntis.insert(rnti);
            }
        }
    }

    const auto spectrumModel = m_spectrumPhy->GetRxSpectrumModel();
    const auto numRbs = spectrumModel->GetNumBands();

    // Per UE: SINR of each RB integrated over time, and the total duration
    std::map<uint16_t, std::pair<std::vector<double>, double>> perUe;
    for (const auto& chunk : mimoChunks)
    {
        if (chunk.cellId != GetCellId())
        {
            continue;
        }
        if (evaluatingEndRxData && !boundRntis.contains(chunk.rnti))
        {
            continue;
        }
        const auto& mat = chunk.mimoSinr;
        NS_ASSERT(mat.GetNumRbs() == numRbs);
        const auto rank = mat.GetRank();
        const auto dur = chunk.dur.GetSeconds();
        if (rank == 0 || dur <= 0.0)
        {
            continue;
        }
        auto& [sinrTime, totalDur] = perUe[chunk.rnti];
        sinrTime.resize(numRbs, 0.0);
        for (std::size_t rb = 0; rb < numRbs; ++rb)
        {
            // All layers share one MCS: use their geometric mean. Keep zero-SINR/unallocated
            // RBs strictly at 0.0 rather than clamping up to a positive floor.
            bool allLayersPositive = true;
            double logSum = 0.0;
            for (uint8_t layer = 0; layer < rank; ++layer)
            {
                const double layerSinr = mat(layer, rb);
                if (layerSinr <= 0.0)
                {
                    allLayersPositive = false;
                    break;
                }
                logSum += std::log(layerSinr);
            }
            if (allLayersPositive)
            {
                sinrTime[rb] += std::exp(logSum / rank) * dur;
            }
        }
        totalDur += dur;
    }

    if (!evaluatingEndRxData)
    {
        SpectrumValue sinr(spectrumModel);
        // A UE has no SINR on the RBs it was not allocated, and UL RBs are not shared, so the
        // per-RB maximum gives each UE's SINR on its own allocation
        for (const auto& [rnti, ue] : perUe)
        {
            const auto& [sinrTime, totalDur] = ue;
            if (totalDur <= 0.0)
            {
                continue;
            }
            for (std::size_t rb = 0; rb < numRbs; ++rb)
            {
                sinr[rb] = std::max(sinr[rb], sinrTime[rb] / totalDur);
            }
        }
        EmitDataCqiReport(sinr, m_currentSlot, m_currSymStart);
        return;
    }

    for (const auto& group : timingGroups)
    {
        SpectrumValue groupSinr(spectrumModel);
        bool hasValidUeChunk = false;
        for (const auto& [rnti, ueRbBitmap] : group.rntiRbBitmaps)
        {
            auto ueIt = perUe.find(rnti);
            if (ueIt == perUe.end())
            {
                continue;
            }
            const auto& [sinrTime, totalDur] = ueIt->second;
            if (totalDur <= 0.0)
            {
                continue;
            }
            hasValidUeChunk = true;
            if (!ueRbBitmap.empty())
            {
                for (int rb : ueRbBitmap)
                {
                    if (rb >= 0 && static_cast<std::size_t>(rb) < numRbs)
                    {
                        groupSinr[rb] = std::max(groupSinr[rb], sinrTime[rb] / totalDur);
                    }
                }
            }
            else
            {
                for (std::size_t rb = 0; rb < numRbs; ++rb)
                {
                    groupSinr[rb] = std::max(groupSinr[rb], sinrTime[rb] / totalDur);
                }
            }
        }
        if (!hasValidUeChunk)
        {
            NS_LOG_INFO("Suppressing MIMO UL CQI report for timing group ("
                        << group.sfn << ", symStart=" << +group.symStart
                        << ") with no positive-duration bound chunks");
            continue;
        }
        EmitDataCqiReport(groupSinr, group.sfn, group.symStart);
    }
}

void
NrGnbPhy::PhyCtrlMessagesReceived(const Ptr<NrControlMessage>& msg)
{
    NS_LOG_FUNCTION(this);

    if (msg->GetMessageType() == NrControlMessage::DL_CQI)
    {
        Ptr<NrDlCqiMessage> dlcqi = DynamicCast<NrDlCqiMessage>(msg);
        DlCqiInfo dlcqiLE = dlcqi->GetDlCqi();
        m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), dlcqiLE.m_rnti, GetBwpId(), msg);

        NS_LOG_INFO("Received DL_CQI for RNTI: " << dlcqiLE.m_rnti << " in slot " << m_currentSlot);

        m_phySapUser->ReceiveControlMessage(msg);
    }
    else if (msg->GetMessageType() == NrControlMessage::RACH_PREAMBLE)
    {
        NS_LOG_INFO("received RACH_PREAMBLE");

        Ptr<NrRachPreambleMessage> rachPreamble = DynamicCast<NrRachPreambleMessage>(msg);
        m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), 0, GetBwpId(), msg);
        NS_LOG_INFO("Received RACH Preamble in slot " << m_currentSlot);
        if (m_testDropRachPreambles)
        {
            NS_LOG_WARN("FOR TEST ONLY: Dropped RACH Preamble " << rachPreamble->GetRapId()
                                                                << " in slot " << m_currentSlot);
        }
        else
        {
            m_phySapUser->ReceiveRachPreamble(rachPreamble->GetRapId());
        }
    }
    else if (msg->GetMessageType() == NrControlMessage::DL_HARQ)
    {
        Ptr<NrDlHarqFeedbackMessage> dlharqMsg = DynamicCast<NrDlHarqFeedbackMessage>(msg);
        DlHarqInfo dlharq = dlharqMsg->GetDlHarqFeedback();
        if (m_ueAttachedRnti.find(dlharq.m_rnti) != m_ueAttachedRnti.end())
        {
            m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), dlharq.m_rnti, GetBwpId(), msg);

            NS_LOG_INFO("Received DL_HARQ for RNTI: " << dlharq.m_rnti << " in slot "
                                                      << m_currentSlot);
            m_phySapUser->ReceiveControlMessage(msg);
        }
    }
    else
    {
        m_phyRxedCtrlMsgsTrace(m_currentSlot, GetCellId(), 0, GetBwpId(), msg);
        m_phySapUser->ReceiveControlMessage(msg);
    }
}

////////////////////////////////////////////////////////////
/////////                     sap                 /////////
///////////////////////////////////////////////////////////

void
NrGnbPhy::DoSetBandwidth(uint16_t ulBandwidth, uint16_t dlBandwidth)
{
    NS_LOG_FUNCTION(this << +ulBandwidth << +dlBandwidth);
    NS_ASSERT(ulBandwidth == dlBandwidth);
    SetChannelBandwidth(dlBandwidth);
}

void
NrGnbPhy::DoAddUe(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_ueRntiRegistryActive = true;
    auto it = m_ueAttachedRnti.find(rnti);
    if (it == m_ueAttachedRnti.end())
    {
        m_ueAttachedRnti.insert(rnti);
        if (m_spectrumPhy)
        {
            m_spectrumPhy->ResetHarqForRnti(rnti);
        }
    }
}

void
NrGnbPhy::DoRemoveUe(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);

    auto it = m_ueAttachedRnti.find(rnti);
    if (it != m_ueAttachedRnti.end())
    {
        m_ueAttachedRnti.erase(it);
        CancelPreScheduledUlVarTtisForRnti(rnti);
        ClearRntiSlotAllocInfo(rnti);
        if (m_spectrumPhy)
        {
            m_spectrumPhy->ResetHarqForRnti(rnti);
        }
    }
    else
    {
        NS_FATAL_ERROR("Impossible to remove UE, not attached!");
    }
}

void
NrGnbPhy::DoSetPa(uint16_t rnti, double pa)
{
    NS_LOG_FUNCTION(this << rnti << pa);
}

void
NrGnbPhy::DoSetTransmissionMode(uint16_t rnti, uint8_t txMode)
{
    NS_LOG_FUNCTION(this << rnti << +txMode);
    // UL supports only SISO MODE
}

void
NrGnbPhy::DoSetSrsConfigurationIndex(uint16_t rnti, uint16_t srcCi)
{
    NS_LOG_FUNCTION(this << rnti << srcCi);
}

void
NrGnbPhy::DoSetMasterInformationBlock([[maybe_unused]] NrRrcSap::MasterInformationBlock mib)
{
    NS_LOG_FUNCTION(this);
}

void
NrGnbPhy::DoSetSystemInformationBlockType1(NrRrcSap::SystemInformationBlockType1 sib1)
{
    NS_LOG_FUNCTION(this);
    m_sib1 = sib1;
}

int8_t
NrGnbPhy::DoGetReferenceSignalPower() const
{
    NS_LOG_FUNCTION(this);
    return static_cast<int8_t>(m_txPower);
}

void
NrGnbPhy::SetPhySapUser(NrGnbPhySapUser* ptr)
{
    m_phySapUser = ptr;
}

void
NrGnbPhy::ReportUlHarqFeedback(const UlHarqInfo& mes)
{
    NS_LOG_FUNCTION(this);
    // forward to scheduler
    if (m_ueAttachedRnti.find(mes.m_rnti) != m_ueAttachedRnti.end())
    {
        NS_LOG_INFO("Received UL HARQ feedback " << mes.IsReceivedOk()
                                                 << " and forwarding to the scheduler");
        m_phySapUser->UlHarqFeedback(mes);
    }
}

void
NrGnbPhy::SetPattern(const std::string& pattern)
{
    NS_LOG_FUNCTION(this);
    SetTddPattern(ParsePattern(pattern));
}

std::string
NrGnbPhy::GetPattern() const
{
    return NrPhy::GetPattern(m_tddPattern);
}

void
NrGnbPhy::SetPrimary()
{
    NS_LOG_FUNCTION(this);
    m_isPrimary = true;
}

bool
NrGnbPhy::IsPrimary() const
{
    return m_isPrimary;
}

const std::vector<Ptr<NrUeNetDevice>>&
NrGnbPhy::GetRegisteredUeDevices() const
{
    return m_deviceMap;
}

void
NrGnbPhy::SetCsiRsModel(enum NrGnbPhy::CsiRsModel csiRsModel)
{
    m_csiRsModel = csiRsModel;
}

enum NrGnbPhy::CsiRsModel
NrGnbPhy::GetCsiRsModel() const
{
    return m_csiRsModel;
}

void
NrGnbPhy::SetCsiRsPeriodicity(uint16_t csiRsPeriodicity)
{
    m_csiRsPeriodicity = csiRsPeriodicity;
}

uint16_t
NrGnbPhy::GetCsiRsPeriodicity() const
{
    return m_csiRsPeriodicity;
}

void
NrGnbPhy::ChannelAccessGranted(const Time& time)
{
    NS_LOG_FUNCTION(this);

    if (time < GetSlotPeriod())
    {
        NS_LOG_INFO("Channel granted for less than the slot time. Ignoring the grant.");
        m_channelStatus = NONE;
        return;
    }

    m_channelStatus = GRANTED;

    Time toNextSlot = m_lastSlotStart + GetSlotPeriod() - Simulator::Now();
    Time grant = time - toNextSlot;
    int64_t slotGranted = grant.GetNanoSeconds() / GetSlotPeriod().GetNanoSeconds();

    NS_LOG_INFO("Channel access granted for " << time << ", which corresponds to " << slotGranted
                                              << " slot in which each slot is " << GetSlotPeriod()
                                              << ". We lost " << toNextSlot);
    NS_ASSERT(!m_channelLostTimer.IsPending());

    if (slotGranted < 1)
    {
        slotGranted = 1;
    }
    m_channelLostTimer = Simulator::Schedule(GetSlotPeriod() * slotGranted - NanoSeconds(1),
                                             &NrGnbPhy::ChannelAccessLost,
                                             this);
}

void
NrGnbPhy::ChannelAccessLost()
{
    NS_LOG_FUNCTION(this);
    NS_LOG_INFO("Channel access lost");
    m_channelStatus = NONE;
}

int64_t
NrGnbPhy::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    int64_t assigned = GetSpectrumPhy()->AssignStreams(stream);
    m_fhRng->SetStream(stream + assigned);
    return assigned + 1;
}

uint16_t
NrGnbPhy::GetNumAntennaPorts() const
{
    auto gnbAnt = DynamicCast<NrGnbNetDevice>(m_netDevice)
                      ->GetPhy(0)
                      ->GetSpectrumPhy()
                      ->GetAntenna()
                      ->GetObject<PhasedArrayModel>();

    if (gnbAnt == nullptr)
    {
        return 1;
    }

    return gnbAnt->GetNumPorts();
}

} // namespace ns3
