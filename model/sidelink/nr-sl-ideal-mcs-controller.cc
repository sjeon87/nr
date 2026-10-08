// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-ideal-mcs-controller.h"

#include "nr-sl-spectrum-phy.h"
#include "nr-sl-ue-mac-harq.h"
#include "nr-sl-ue-mac-scheduler-default.h"

#include "ns3/boolean.h"
#include "ns3/callback.h"
#include "ns3/double.h"
#include "ns3/node.h"
#include "ns3/nstime.h"
#include "ns3/pointer.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlIdealMcsController");

NS_OBJECT_ENSURE_REGISTERED(NrSlIdealMcsController);

TypeId
NrSlIdealMcsController::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrSlIdealMcsController")
            .SetParent<NrSlMcsController>()
            .AddConstructor<NrSlIdealMcsController>()
            .SetGroupName("nr")
            .AddAttribute("Margin",
                          "A margin (in dB) subtracted from the SINR "
                          "before computing the block error rate",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&NrSlIdealMcsController::m_sinrMargin),
                          MakeDoubleChecker<double>())
            .AddAttribute("TargetBler",
                          "The highest allowed block error rate for the calculated MCS",
                          DoubleValue(0.1),
                          MakeDoubleAccessor(&NrSlIdealMcsController::m_tblerTarget),
                          MakeDoubleChecker<double>())
            .AddAttribute("HarqAwareTarget",
                          "If true, the TargetBler applies to the post-HARQ effective "
                          "BLER of up to maxNumTx soft-combined transmissions using "
                          "the RV sequence {0, 2, 3, 1}.  If false (default), the "
                          "target applies to first-transmission BLER only.  When "
                          "DynamicNumTx is false and HarqAwareTarget is true, the "
                          "predictor accumulates the joint failure probability "
                          "across maxNumTx transmissions before evaluating the "
                          "target.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrSlIdealMcsController::m_harqAwareTarget),
                          MakeBooleanChecker())
            .AddAttribute("DynamicNumTx",
                          "If true, the controller selects the announced SCI-1A "
                          "numTx within the caller's allocation width, walking "
                          "numTx from 1 to maxNumTx and choosing the smallest "
                          "value whose highest safe MCS delivers the requested "
                          "TB size.  If false (default), the controller returns "
                          "the pool's configured maxNumTx.  HarqAwareTarget "
                          "controls whether each numTx query uses soft-combined "
                          "prediction or first-tx BLER.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrSlIdealMcsController::m_dynamicNumTx),
                          MakeBooleanChecker())
            .AddAttribute("FilterWindowSize",
                          "Number of most recent SINR samples retained per destination; "
                          "the channel-quality estimate is the sample with the highest "
                          "width-normalized quality within this window",
                          UintegerValue(5),
                          MakeUintegerAccessor(&NrSlIdealMcsController::m_filterWindowSize),
                          MakeUintegerChecker<uint32_t>(1))
            .AddAttribute("StalenessTime",
                          "If no SINR sample has been received for a destination within "
                          "this time, the destination reverts to the no-history behavior "
                          "(MCS 0 from both selection entry points).  The default is "
                          "based on an assumption that the ProSe keep-alive period "
                          "(T5084) is shorter than this, so that an established link "
                          "with working keep-alives does not go stale.",
                          TimeValue(Seconds(10)),
                          MakeTimeAccessor(&NrSlIdealMcsController::m_stalenessTime),
                          MakeTimeChecker())
            .AddAttribute("MaximumL2Id",
                          "The highest destination L2 ID value to control",
                          UintegerValue(200),
                          MakeUintegerAccessor(&NrSlIdealMcsController::m_maximumL2Id),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("AdaptiveGroupcastMcs",
                          "Select the groupcast MCS as the minimum MCS supported by all stored "
                          "unicast-link measurements",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrSlIdealMcsController::m_adaptiveGroupcastMcs),
                          MakeBooleanChecker())
            .AddAttribute("GroupcastL2Id",
                          "Destination L2 ID for which adaptive groupcast MCS selection applies",
                          UintegerValue(254),
                          MakeUintegerAccessor(&NrSlIdealMcsController::m_groupcastL2Id),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("GroupcastTargetBler",
                          "The highest allowed effective block error rate when calculating the "
                          "adaptive groupcast MCS",
                          DoubleValue(0.1),
                          MakeDoubleAccessor(&NrSlIdealMcsController::m_groupcastTblerTarget),
                          MakeDoubleChecker<double>(0.0, 1.0))
            .AddAttribute("GroupcastStalenessTime",
                          "Measurements of a unicast destination whose newest SINR sample is "
                          "older than this time are excluded from the adaptive groupcast MCS "
                          "selection.  Per-destination samples are refreshed only by unicast "
                          "transmissions to that destination, so the default does not exclude "
                          "any measurement.",
                          TimeValue(Time::Max()),
                          MakeTimeAccessor(&NrSlIdealMcsController::m_groupcastStalenessTime),
                          MakeTimeChecker())
            .AddTraceSource("TrialResult",
                            "The outcome of a HARQ feedback trial.",
                            MakeTraceSourceAccessor(&NrSlIdealMcsController::m_trialResultTrace),
                            "ns3::NrSlIdealMcsController::TrialResultCallback");
    return tid;
}

NrSlIdealMcsController::NrSlIdealMcsController()
{
    NS_LOG_FUNCTION(this);
}

void
NrSlIdealMcsController::DoSetNrSlUeMacScheduler(Ptr<NrSlUeMacSchedulerDefault> scheduler)
{
    NS_LOG_FUNCTION(this << scheduler);
    m_srcL2Id = scheduler->GetMac()->GetImsi(); // Helper sets srcL2Id to the IMSI
    m_srcRnti = scheduler->GetMac()->GetRnti();
    NS_LOG_DEBUG("Source L2 Id set to " << m_srcL2Id << " RNTI " << m_srcRnti);
    Simulator::ScheduleWithContext(m_srcL2Id,
                                   Seconds(0),
                                   &NrSlIdealMcsController::ConfigureTraces,
                                   this);
    PointerValue nrSlUeMacHarqPtr;
    m_mac->GetAttribute("NrSlUeMacHarq", nrSlUeMacHarqPtr);
    DynamicCast<NrSlUeMacHarq>(nrSlUeMacHarqPtr.GetObject())
        ->TraceConnectWithoutContext(
            "HarqFeedbackReceived",
            MakeCallback(&NrSlIdealMcsController::NotifyHarqFeedbackReceived, this));
}

void
NrSlIdealMcsController::NotifyHarqFeedbackReceived(const SlHarqInfo& slHarqInfo)
{
    NS_LOG_FUNCTION(this << slHarqInfo);
    m_trialResultTrace(slHarqInfo.m_mcs, slHarqInfo.m_dstL2Id, slHarqInfo.IsReceivedOk());
}

void
NrSlIdealMcsController::ConfigureTraces()
{
    NS_LOG_FUNCTION(this);
    for (const auto& [node, ueSpectrumPhy] : GetNrSlSpectrumPhys())
    {
        bool found =
            ueSpectrumPhy->TraceConnect("RxPsschTraceUe",
                                        std::to_string(node->GetId()),
                                        MakeCallback(&NrSlIdealMcsController::NotifyRxPssch, this));
        NS_ASSERT(found);
        found =
            ueSpectrumPhy->TraceConnect("RxPscchTraceUe",
                                        std::to_string(node->GetId()),
                                        MakeCallback(&NrSlIdealMcsController::NotifyRxPscch, this));
        NS_ASSERT(found);
        if (node->GetId() == m_srcL2Id)
        {
            m_slErrorModel = ueSpectrumPhy->GetSlErrorModel();
        }
    }
    NS_ASSERT_MSG(m_slErrorModel, "Error model not found");
}

GrantParams
NrSlIdealMcsController::DoGetGrantParams(uint32_t dstL2Id,
                                         SidelinkInfo::CastType castType,
                                         uint32_t numRbs,
                                         uint32_t tbSize)
{
    NS_LOG_FUNCTION(this << dstL2Id << numRbs << tbSize);
    uint8_t maxNumTx = m_mac->GetSlMaxTxTransNumPssch();
    if (m_adaptiveGroupcastMcs && dstL2Id == m_groupcastL2Id)
    {
        NS_ASSERT_MSG(castType == SidelinkInfo::CastType::Groupcast ||
                          castType == SidelinkInfo::CastType::GroupcastNegativeOnly,
                      "Destination " << dstL2Id << " matches GroupcastL2Id but the cast type is "
                                     << static_cast<int>(castType));
        auto slotInfo = CreateSlotInfo();
        auto lSubch = NumSubchannels(numRbs, slotInfo.slSubchannelSize);

        if (!m_dynamicNumTx)
        {
            uint8_t numAttempts = m_harqAwareTarget ? maxNumTx : 1;
            auto selection = GetGroupcastMcsAtWidth(lSubch, numAttempts, slotInfo);
            if (!selection.mcs.has_value())
            {
                NS_LOG_INFO("No MCS for groupcast destination " << dstL2Id << "; returning MCS 0");
                return {uint8_t{0}, maxNumTx, std::nullopt};
            }
            return {selection.mcs, maxNumTx, selection.feasibleTbSize};
        }

        McsSelection selection;
        for (uint8_t numTx = 1; numTx <= maxNumTx; numTx++)
        {
            uint8_t numAttempts = m_harqAwareTarget ? numTx : 1;
            selection = GetGroupcastMcsAtWidth(lSubch, numAttempts, slotInfo);
            if (selection.mcs.has_value() && selection.feasibleTbSize.value() >= tbSize)
            {
                return {selection.mcs, numTx, selection.feasibleTbSize};
            }
        }
        if (!selection.mcs.has_value())
        {
            NS_LOG_INFO("No MCS for groupcast destination " << dstL2Id << "; returning MCS 0");
            return {uint8_t{0}, maxNumTx, std::nullopt};
        }
        return {selection.mcs, maxNumTx, selection.feasibleTbSize};
    }
    if (dstL2Id > m_maximumL2Id)
    {
        NS_LOG_DEBUG("Destination " << dstL2Id << " above MaximumL2Id; returning MCS 0");
        return {uint8_t{0}, maxNumTx, std::nullopt};
    }
    const auto entry = GetTraceEntry(dstL2Id);
    if (!entry.has_value())
    {
        NS_LOG_INFO("No recent history for destination " << dstL2Id << "; returning MCS 0");
        return {uint8_t{0}, maxNumTx, std::nullopt};
    }

    auto slotInfo = CreateSlotInfo();
    uint16_t subChSize = slotInfo.slSubchannelSize;
    auto lSubch = NumSubchannels(numRbs, subChSize);
    double evalSnrDb =
        SnrAtWidth(entry.value(), static_cast<uint32_t>(lSubch) * subChSize) - m_sinrMargin;

    if (!m_dynamicNumTx)
    {
        // Predict the effective BLER at the exact width.  When
        // HarqAwareTarget is set, the target applies to maxNumTx
        // soft-combined transmissions; otherwise to first-tx BLER.
        uint8_t numAttempts = m_harqAwareTarget ? maxNumTx : 1;
        auto sel = HighestSafeMcsAtWidth(evalSnrDb,
                                         lSubch,
                                         numAttempts,
                                         slotInfo,
                                         m_slErrorModel,
                                         m_tblerTarget);
        NS_LOG_INFO("Returning MCS " << (sel.mcs.has_value() ? +sel.mcs.value() : -1)
                                     << " for dstL2Id " << dstL2Id << " at " << lSubch
                                     << " subchannels (observed " << entry->rbsUsed << " RBs, SNR "
                                     << entry->sinrDb << " dB)");
        if (!sel.mcs.has_value())
        {
            return {};
        }
        return {sel.mcs, maxNumTx, sel.feasibleTbSize};
    }

    // The width is fixed by the caller, so select numTx within it: walk
    // numTx upward and pick the smallest value whose highest safe MCS
    // delivers a TB of at least tbSize.  If no numTx reaches tbSize,
    // return the selection at maxNumTx (the most soft combining), whose
    // deliverable TB is then the largest feasible one.  When
    // HarqAwareTarget is clear the prediction is first-tx BLER for every
    // numTx, so the walk yields the same MCS at each step.
    McsSelection sel;
    for (uint8_t numTx = 1; numTx <= maxNumTx; numTx++)
    {
        uint8_t numAttempts = m_harqAwareTarget ? numTx : 1;
        sel = HighestSafeMcsAtWidth(evalSnrDb,
                                    lSubch,
                                    numAttempts,
                                    slotInfo,
                                    m_slErrorModel,
                                    m_tblerTarget);
        if (sel.mcs.has_value() && sel.feasibleTbSize.value() >= tbSize)
        {
            NS_LOG_INFO("Returning MCS " << +sel.mcs.value() << " numTx " << +numTx
                                         << " for dstL2Id " << dstL2Id << " tbSize " << tbSize
                                         << " at " << lSubch << " subchannels");
            return {sel.mcs, numTx, sel.feasibleTbSize};
        }
    }
    NS_LOG_INFO("Returning MCS " << (sel.mcs.has_value() ? +sel.mcs.value() : -1) << " numTx "
                                 << +maxNumTx << " for dstL2Id " << dstL2Id << " tbSize " << tbSize
                                 << " at " << lSubch << " subchannels (largest feasible TB "
                                 << (sel.feasibleTbSize.has_value()
                                         ? std::to_string(sel.feasibleTbSize.value())
                                         : "nullopt")
                                 << ")");
    if (!sel.mcs.has_value())
    {
        return {};
    }
    return {sel.mcs, maxNumTx, sel.feasibleTbSize};
}

McsSelection
NrSlIdealMcsController::DoConfirmGrantMcs(uint32_t dstL2Id,
                                          SidelinkInfo::CastType castType,
                                          uint32_t numRbs,
                                          uint8_t numTx)
{
    NS_LOG_FUNCTION(this << dstL2Id << numRbs << +numTx);
    if (m_adaptiveGroupcastMcs && dstL2Id == m_groupcastL2Id)
    {
        NS_ASSERT_MSG(castType == SidelinkInfo::CastType::Groupcast ||
                          castType == SidelinkInfo::CastType::GroupcastNegativeOnly,
                      "Destination " << dstL2Id << " matches GroupcastL2Id but the cast type is "
                                     << static_cast<int>(castType));
        auto slotInfo = CreateSlotInfo();
        auto lSubch = NumSubchannels(numRbs, slotInfo.slSubchannelSize);
        uint8_t numAttempts = m_harqAwareTarget ? numTx : 1;
        auto selection = GetGroupcastMcsAtWidth(lSubch, numAttempts, slotInfo);
        if (!selection.mcs.has_value())
        {
            NS_LOG_INFO("No MCS for groupcast destination " << dstL2Id << "; confirming MCS 0");
            return {uint8_t{0}, std::nullopt};
        }
        return selection;
    }
    if (dstL2Id > m_maximumL2Id)
    {
        NS_LOG_DEBUG("Destination " << dstL2Id << " above MaximumL2Id; returning MCS 0");
        return {uint8_t{0}, std::nullopt};
    }
    const auto entry = GetTraceEntry(dstL2Id);
    if (!entry.has_value())
    {
        NS_LOG_INFO("No recent history for destination " << dstL2Id << "; returning MCS 0");
        return {uint8_t{0}, std::nullopt};
    }

    auto slotInfo = CreateSlotInfo();
    uint16_t subChSize = slotInfo.slSubchannelSize;
    auto lSubch = NumSubchannels(numRbs, subChSize);
    double snrDb = SnrAtWidth(entry.value(), static_cast<uint32_t>(lSubch) * subChSize);
    // Both the width and the per-TB transmission count are fixed by the
    // grant, so the prediction soft-combines exactly numTx transmissions
    // (first-tx BLER when HarqAwareTarget is clear).
    uint8_t numAttempts = m_harqAwareTarget ? numTx : 1;
    auto sel = HighestSafeMcsAtWidth(snrDb - m_sinrMargin,
                                     lSubch,
                                     numAttempts,
                                     slotInfo,
                                     m_slErrorModel,
                                     m_tblerTarget);
    NS_LOG_INFO("Confirming MCS " << (sel.mcs.has_value() ? +sel.mcs.value() : -1)
                                  << " for dstL2Id " << dstL2Id << " at " << lSubch
                                  << " subchannels, numTx " << +numTx << " (observed "
                                  << entry->rbsUsed << " RBs, SNR " << entry->sinrDb << " dB)");
    return sel;
}

std::optional<uint16_t>
NrSlIdealMcsController::DoGetMinSubchannels(uint32_t dstL2Id, uint32_t tbSize)
{
    NS_LOG_FUNCTION(this << dstL2Id << tbSize);
    if (!m_mac || !m_slErrorModel)
    {
        return std::nullopt;
    }
    if (dstL2Id > m_maximumL2Id)
    {
        NS_LOG_DEBUG("Destination " << dstL2Id << " above MaximumL2Id; no prediction");
        return std::nullopt;
    }
    const auto entry = GetTraceEntry(dstL2Id);
    if (!entry.has_value())
    {
        NS_LOG_DEBUG("No recent history for destination " << dstL2Id << "; no feasible width");
        return std::nullopt;
    }
    auto slotInfo = CreateSlotInfo();
    uint16_t subChSize = slotInfo.slSubchannelSize;
    // The query is not tied to a grant, so evaluate at the most soft
    // combining the pool allows: maxNumTx attempts when HarqAwareTarget
    // is set, first-tx BLER otherwise (mirroring DoGetGrantParams()).
    uint8_t maxNumTx = m_mac->GetSlMaxTxTransNumPssch();
    uint8_t numAttempts = m_harqAwareTarget ? maxNumTx : 1;
    for (uint16_t lSubch = 1; lSubch <= m_mac->GetTotalSubCh(); lSubch++)
    {
        double snrDb = SnrAtWidth(entry.value(), static_cast<uint32_t>(lSubch) * subChSize);
        auto sel = HighestSafeMcsAtWidth(snrDb - m_sinrMargin,
                                         lSubch,
                                         numAttempts,
                                         slotInfo,
                                         m_slErrorModel,
                                         m_tblerTarget);
        if (sel.feasibleTbSize.has_value() && sel.feasibleTbSize.value() >= tbSize)
        {
            NS_LOG_DEBUG("Minimum width for dstL2Id " << dstL2Id << " tbSize " << tbSize << " is "
                                                      << lSubch << " subchannels (MCS "
                                                      << +sel.mcs.value() << ")");
            return lSubch;
        }
    }
    NS_LOG_DEBUG("No width delivers tbSize " << tbSize << " to dstL2Id " << dstL2Id);
    return std::nullopt;
}

double
NrSlIdealMcsController::SnrAtWidth(const TraceEntry& entry, uint32_t numRbs)
{
    // The observed SNR was measured over rbsUsed RBs; total transmit power
    // is constant, so an allocation with fewer RBs concentrates the power
    // and raises the per-RB SNR, one with more RBs lowers it.
    double snrDb = entry.sinrDb;
    if (numRbs != entry.rbsUsed)
    {
        snrDb += 10.0 * std::log10(static_cast<double>(entry.rbsUsed) / numRbs);
    }
    return snrDb;
}

McsSelection
NrSlIdealMcsController::GetGroupcastMcsAtWidth(uint16_t lSubch,
                                               uint8_t numAttempts,
                                               const NrSlCommResourcePool::SlotInfo& slotInfo) const
{
    NS_LOG_FUNCTION(this << lSubch << +numAttempts);
    constexpr uint8_t MCS_TABLE = 1;
    uint32_t candidateRbs = static_cast<uint32_t>(lSubch) * slotInfo.slSubchannelSize;
    std::optional<uint8_t> groupcastMcs;
    uint32_t nLinks = 0;

    for (const auto& [peerL2Id, samples] : m_traceMap)
    {
        if (peerL2Id > m_maximumL2Id || peerL2Id == m_groupcastL2Id)
        {
            continue;
        }
        if (samples.empty())
        {
            NS_ASSERT_MSG(false, "Empty SINR history stored in m_traceMap");
            return {};
        }
        if (Now() - samples.back().time > m_groupcastStalenessTime)
        {
            NS_LOG_DEBUG("Excluding stale measurement for destination " << peerL2Id);
            continue;
        }

        // Use the same width-normalized sample selection as GetTraceEntry(),
        // with GroupcastStalenessTime in place of StalenessTime.
        nLinks++;
        double snrDb = SnrAtWidth(BestSample(samples), candidateRbs);
        auto selection = HighestSafeMcsAtWidth(snrDb - m_sinrMargin,
                                               lSubch,
                                               numAttempts,
                                               slotInfo,
                                               m_slErrorModel,
                                               m_groupcastTblerTarget);
        if (!selection.mcs.has_value())
        {
            NS_LOG_INFO("No feasible MCS for measured unicast destination "
                        << peerL2Id << "; no groupcast MCS");
            return {};
        }
        if (!groupcastMcs.has_value() || selection.mcs.value() < groupcastMcs.value())
        {
            groupcastMcs = selection.mcs;
        }
    }

    if (!groupcastMcs.has_value())
    {
        NS_LOG_INFO("No unicast measurements available; no common groupcast MCS");
        return {};
    }

    uint32_t feasibleTbSize = m_mac->GetTxPool()->GetTransportBlockSize(slotInfo,
                                                                        groupcastMcs.value(),
                                                                        lSubch,
                                                                        MCS_TABLE);
    NS_LOG_INFO("Returning groupcast MCS " << +groupcastMcs.value() << " from " << nLinks
                                           << " unicast-link measurements");
    return {groupcastMcs, feasibleTbSize};
}

void
NrSlIdealMcsController::Flush(const uint32_t dstL2Id)
{
    NS_LOG_FUNCTION(this << dstL2Id);
    m_traceMap.erase(dstL2Id);
}

std::optional<uint8_t>
NrSlIdealMcsController::BinarySearch(Ptr<const NrSlErrorModel> errorModel,
                                     const uint16_t numerology,
                                     const uint8_t rv,
                                     const double snrDb,
                                     const double targetBler,
                                     const uint32_t tbSize,
                                     const uint32_t numRbs)
{
    NS_LOG_FUNCTION(+numerology << +rv << snrDb << targetBler << tbSize << numRbs);
    auto tbler =
        errorModel->GetTbler(0, static_cast<uint8_t>(numerology), rv, snrDb, tbSize, numRbs, {});
    if (tbler > targetBler)
    {
        NS_LOG_DEBUG("No MCS meets target " << targetBler << " for SINR(dB) " << snrDb
                                            << " TB(bytes) " << tbSize << " numerology "
                                            << +numerology << " TBLER " << tbler);
        return std::nullopt;
    }
    tbler =
        errorModel->GetTbler(28, static_cast<uint8_t>(numerology), rv, snrDb, tbSize, numRbs, {});
    if (tbler <= targetBler)
    {
        NS_LOG_DEBUG("Highest MCS meets target "
                     << targetBler << "; MCS 28 selected for SINR(dB) " << snrDb << " TB(bytes) "
                     << tbSize << " numerology " << +numerology << " TBLER " << tbler);
        return 28u;
    }
    // Binary search through the remaining MCS values
    uint8_t bestMcs{0};
    double bestTbler{0};
    uint8_t low{0};
    uint8_t high{27};
    while (low <= high)
    {
        uint8_t mid = low + (high - low) / 2;
        tbler =
            errorModel
                ->GetTbler(mid, static_cast<uint8_t>(numerology), rv, snrDb, tbSize, numRbs, {});
        if (tbler <= targetBler)
        {
            bestMcs = mid;
            bestTbler = tbler;
            low = mid + 1;
        }
        else
        {
            high = mid - 1;
        }
    }
    NS_LOG_DEBUG("MCS " << +bestMcs << " has BLER " << bestTbler << " below threshold "
                        << targetBler << " for SINR(dB) " << snrDb << " TB(bytes) " << tbSize
                        << " numerology " << +numerology);
    return bestMcs;
}

void
NrSlIdealMcsController::NotifyRxPssch(std::string context, SlRxDataPacketTraceParams traceParams)
{
    NS_LOG_FUNCTION(this << context);
    double snrDb = 10 * std::log10(traceParams.m_sinr);
    // Store the sub-band SNR as observed.  The SNR correction for the candidate
    // number of RBs is applied later in DoGetGrantParams(), because the correction
    // depends on how many RBs the candidate transmission would use.  The
    // filtering of the samples (windowed maximum on width-normalized quality)
    // is applied at lookup time in GetTraceEntry().
    if (traceParams.m_srcL2Id == m_srcL2Id)
    {
        const uint32_t rbsUsed = traceParams.m_rbAssignedNum;
        auto& samples = m_traceMap[traceParams.m_dstL2Id];
        samples.push_back(TraceEntry{.time = Now(), .sinrDb = snrDb, .rbsUsed = rbsUsed});
        while (samples.size() > m_filterWindowSize)
        {
            samples.pop_front();
        }
        NS_LOG_DEBUG("Controller " << m_srcL2Id << " recorded sample for " << traceParams.m_dstL2Id
                                   << " of sub-band snrDb: " << snrDb << " dB, rbsUsed: " << rbsUsed
                                   << " (" << samples.size() << " samples in window)");
    }
}

std::optional<NrSlIdealMcsController::TraceEntry>
NrSlIdealMcsController::GetTraceEntry(uint32_t dstL2Id) const
{
    NS_LOG_FUNCTION(this << dstL2Id);
    auto it = m_traceMap.find(dstL2Id);
    if (it == m_traceMap.end() || it->second.empty())
    {
        return std::nullopt;
    }
    if (Now() - it->second.back().time > m_stalenessTime)
    {
        NS_LOG_DEBUG("Newest sample for destination "
                     << dstL2Id << " is stale (" << (Now() - it->second.back().time).As(Time::S)
                     << " old)");
        return std::nullopt;
    }
    return BestSample(it->second);
}

const NrSlIdealMcsController::TraceEntry&
NrSlIdealMcsController::BestSample(const std::deque<TraceEntry>& samples)
{
    // Under contention, individual RX SINR samples are pulled down by
    // collision interference.  Select the sample with the highest
    // channel-quality measure that is invariant to the observed grant width:
    //   quality = sinrDb + 10 * log10(rbsUsed)
    // Total TX power is held constant and spread across the assigned RBs, so
    // a wide-grant sample reads ~10*log10(rbsUsed) lower sub-band SNR than a
    // narrow-grant sample of the same physical channel; comparing the
    // normalized quantity prevents a wide-grant sample from displacing a
    // narrow-grant sample on the same channel.  Restricting the maximum to
    // the FilterWindowSize most recent samples bounds the age of the
    // estimate, so the controller can track a fading link downward once the
    // pre-fade samples age out of the window.
    const TraceEntry* best = nullptr;
    double bestQuality = 0;
    for (const auto& entry : samples)
    {
        double quality = entry.sinrDb + 10.0 * std::log10(static_cast<double>(entry.rbsUsed));
        if (!best || quality > bestQuality)
        {
            best = &entry;
            bestQuality = quality;
        }
    }
    return *best;
}

void
NrSlIdealMcsController::NotifyRxPscch(std::string context, SlRxCtrlPacketTraceParams traceParams)
{
    NS_LOG_FUNCTION(this << context);
    // Non-collision PSCCH decode failures for our own transmissions are
    // logged but do not invalidate the per-destination SNR history: the
    // windowed maximum in GetTraceEntry() is the single source of truth
    // for channel quality and rides out interference-corrupted samples on
    // its own.
    if (traceParams.m_corrupt && !traceParams.m_rbCollision && traceParams.m_txRnti == m_srcRnti)
    {
        NS_LOG_DEBUG("PSCCH decode failure (non-collision) for RNTI "
                     << m_srcRnti << " to dstL2Id " << traceParams.m_dstL2Id
                     << "; preserving cached SNR history");
    }
}

void
NrSlIdealMcsController::DoDispose()
{
    NS_LOG_FUNCTION(this);
    NrSlMcsController::DoDispose();
}

int64_t
NrSlIdealMcsController::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    return NrSlMcsController::AssignStreams(stream);
}

bool
NrSlIdealMcsController::HasGetMinSubchannels() const
{
    return true;
}

} // namespace ns3
