// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-olla-mcs-controller.h"

#include "nr-sl-epa-error-model.h"
#include "nr-sl-spectrum-phy.h"
#include "nr-sl-ue-mac-scheduler-default.h"

#include "ns3/boolean.h"
#include "ns3/callback.h"
#include "ns3/double.h"
#include "ns3/fatal-error.h"
#include "ns3/node.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/pointer.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlOllaMcsController");

NS_OBJECT_ENSURE_REGISTERED(NrSlOllaMcsController);

TypeId
NrSlOllaMcsController::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrSlOllaMcsController")
            .SetParent<NrSlMcsController>()
            .AddConstructor<NrSlOllaMcsController>()
            .SetGroupName("nr")
            .AddAttribute("TargetBler",
                          "The block error rate this controller will attempt to center the MCS on",
                          DoubleValue(0.1),
                          MakeDoubleAccessor(&NrSlOllaMcsController::m_targetBler),
                          MakeDoubleChecker<double>())
            .AddAttribute("ErrorModel",
                          "Error model used by the controller to predict BLER when "
                          "selecting an MCS.  If not set, an NrSlEpaErrorModel is "
                          "created.",
                          PointerValue(),
                          MakePointerAccessor(&NrSlOllaMcsController::m_slErrorModel),
                          MakePointerChecker<NrSlErrorModel>())
            .AddAttribute("PenaltyStep",
                          "Amount to reduce the estimated SINR when a NACK is received.  "
                          "The ACK step is derived from this value",
                          DoubleValue(1.0),
                          MakeDoubleAccessor(&NrSlOllaMcsController::GetNackPenaltyStep,
                                             &NrSlOllaMcsController::SetNackPenaltyStep),
                          MakeDoubleChecker<double>())
            .AddAttribute("MinSinrDelta",
                          "Lower bound (clamping value) on the OLLA offset delta (dB).",
                          DoubleValue(-15.0),
                          MakeDoubleAccessor(&NrSlOllaMcsController::m_minSinrOffsetDelta),
                          MakeDoubleChecker<double>())
            .AddAttribute("MaxSinrDelta",
                          "Upper bound (clamping value) on the OLLA offset delta (dB).",
                          DoubleValue(15.0),
                          MakeDoubleAccessor(&NrSlOllaMcsController::m_maxSinrOffsetDelta),
                          MakeDoubleChecker<double>())
            .AddAttribute("RxPsschDelay",
                          "Sets the delay between `NotifyRxPssch()` being called and the results "
                          "being persisted. Converted to Milliseconds",
                          StringValue("ns3::ConstantRandomVariable[Constant=4]"),
                          MakePointerAccessor(&NrSlOllaMcsController::m_rxPsschDelay),
                          MakePointerChecker<RandomVariableStream>())
            .AddAttribute("CqiPeriod",
                          "Period (in milliseconds) between CQI report updates. "
                          "A value of 0 means every SINR sample is used immediately "
                          "(no gating). Typical periodic CQI values are 20-40 ms "
                          "(TS 38.331 CSI-ReportConfig periodicities).",
                          StringValue("ns3::ConstantRandomVariable[Constant=100]"),
                          MakePointerAccessor(&NrSlOllaMcsController::m_cqiPeriod),
                          MakePointerChecker<RandomVariableStream>())
            .AddTraceSource("TrialResult",
                            "The outcome of a HARQ feedback trial.",
                            MakeTraceSourceAccessor(&NrSlOllaMcsController::m_trialResultTrace),
                            "ns3::NrSlOllaMcsController::TrialResultCallback")
            .AddTraceSource("SinrEstimate",
                            "Reports the SINR estimate used for MCS selection",
                            MakeTraceSourceAccessor(&NrSlOllaMcsController::m_sinrEstimateTrace),
                            "ns3::NrSlOllaMcsController::SinrEstimateTracedCallback")
            .AddAttribute("MaximumL2Id",
                          "The highest destination L2 ID value to control",
                          UintegerValue(200u),
                          MakeUintegerAccessor(&NrSlOllaMcsController::m_maximumL2Id),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("EnableClamping",
                          "When true, stop adjusting the SINR offset when the selected "
                          "MCS is already at the minimum (0) or maximum (28) boundary",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NrSlOllaMcsController::m_enableClamping),
                          MakeBooleanChecker())
            .AddAttribute("MedianFilterSize",
                          "Length of the per-destination ring buffer of raw SINR "
                          "samples over which the receiver-side filter (max) is "
                          "evaluated.  A value of 1 disables filtering (the most "
                          "recent raw sample is used as-is).",
                          UintegerValue(5),
                          MakeUintegerAccessor(&NrSlOllaMcsController::m_medianFilterSize),
                          MakeUintegerChecker<uint32_t>(1))
            .AddAttribute("StalenessTime",
                          "If no SINR sample has been received for a destination within "
                          "this time, the destination reverts to the no-history behavior "
                          "(MCS 0 from both selection entry points).  The default is "
                          "based on an assumption that the ProSe keep-alive period "
                          "(T5084) is shorter than this, so that an established link "
                          "with working keep-alives does not go stale.",
                          TimeValue(Seconds(10)),
                          MakeTimeAccessor(&NrSlOllaMcsController::m_stalenessTime),
                          MakeTimeChecker())
            .AddAttribute("HarqAwareTarget",
                          "If true, the TargetBler applies to the post-HARQ effective "
                          "BLER of up to maxNumTx soft-combined transmissions using "
                          "the RV sequence {0, 2, 3, 1}.  When DynamicNumTx is false, "
                          "the predictor accumulates the joint failure probability "
                          "across maxNumTx transmissions before evaluating the "
                          "target.  The OLLA offset adapter is also driven from "
                          "per-TB-completion feedback (HarqTbCompletion), so the "
                          "predictor and the closed-loop offset share the same "
                          "definition of TargetBler.  If false (default), the target "
                          "applies to first-transmission BLER and the offset is "
                          "driven by per-tx HARQ feedback.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrSlOllaMcsController::m_harqAwareTarget),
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
                          MakeBooleanAccessor(&NrSlOllaMcsController::m_dynamicNumTx),
                          MakeBooleanChecker())
            .AddAttribute("OffsetRecoveryDelay",
                          "How long the controller must have continuously returned an "
                          "empty MCS selection for a destination before the OLLA "
                          "offset begins to decay toward zero.  The delay gives a "
                          "fresh CQI sample the chance to restore feasibility before "
                          "the offset itself is changed.",
                          TimeValue(MilliSeconds(200)),
                          MakeTimeAccessor(&NrSlOllaMcsController::m_offsetRecoveryDelay),
                          MakeTimeChecker())
            .AddAttribute("OffsetDecayRate",
                          "Rate, in dB per second, at which the OLLA offset moves "
                          "toward zero during offset recovery.  A value of 0 disables "
                          "recovery.",
                          DoubleValue(2.0),
                          MakeDoubleAccessor(&NrSlOllaMcsController::m_offsetDecayRate),
                          MakeDoubleChecker<double>(0.0));
    return tid;
}

NrSlOllaMcsController::NrSlOllaMcsController()
{
    NS_LOG_FUNCTION(this);
}

NrSlOllaMcsController::~NrSlOllaMcsController()
{
    NS_LOG_FUNCTION(this);
    for (auto& [_, events] : m_saveSinrEvents)
    {
        for (auto& event : events)
        {
            Simulator::Cancel(event);
        }
    }
    m_saveSinrEvents.clear();
    for (auto& [_, event] : m_cqiUpdateEvents)
    {
        Simulator::Cancel(event);
    }
    m_cqiUpdateEvents.clear();
}

void
NrSlOllaMcsController::DoSetNrSlUeMacScheduler(Ptr<NrSlUeMacSchedulerDefault> scheduler)
{
    NS_LOG_FUNCTION(this << scheduler);
    m_srcL2Id = scheduler->GetMac()->GetImsi(); // Helper sets srcL2Id to the IMSI
    NS_LOG_DEBUG("Source L2 Id set to " << m_srcL2Id);
    Simulator::ScheduleWithContext(m_srcL2Id,
                                   Seconds(0),
                                   &NrSlOllaMcsController::ConfigureTraces,
                                   this);
}

std::optional<NrSlOllaMcsController::SinrEstimate>
NrSlOllaMcsController::GetSinrEstimate(uint32_t dstL2Id)
{
    NS_LOG_FUNCTION(this << dstL2Id);
    const auto& it = m_filteredSinrTraces.find(dstL2Id);
    if (it == m_filteredSinrTraces.end())
    {
        NS_LOG_INFO("No history for destination " << dstL2Id << "; returning MCS 0");
        return std::nullopt;
    }
    // Age is measured on the last reported reception (m_sinrTraces); the
    // filtered entry's timestamp is refreshed by the periodic CQI update
    // even when no new samples arrive.
    const auto rawIt = m_sinrTraces.find(dstL2Id);
    if (rawIt != m_sinrTraces.end() && Now() - rawIt->second.receivedAt > m_stalenessTime)
    {
        NS_LOG_INFO("Stale channel estimate for destination "
                    << dstL2Id << " (last sample at " << rawIt->second.receivedAt.As(Time::S)
                    << "); returning MCS 0");
        return std::nullopt;
    }

    SinrEstimate estimate;
    // filteredSinrDb is the wideband SINR (normalized to full band occupancy),
    // computed as the max over the destination's raw-sample ring buffer.
    estimate.filteredSinrDb = it->second.sinrDb;

    ApplyOffsetRecovery(dstL2Id);
    if (const auto& deltaIt = m_sinrDeltas.find(dstL2Id); deltaIt != m_sinrDeltas.end())
    {
        estimate.sinrOffsetDelta = deltaIt->second.sinrOffsetDelta;
    }

    // Base SINR estimate is the wideband filtered SINR plus the OLLA offset.
    // Offset drift is bounded (clamped) upon update in RxHarqFeedback; the
    // channel estimate itself passes through unmodified.
    estimate.baseEstimate = estimate.filteredSinrDb + estimate.sinrOffsetDelta;

    // Look up the unfiltered wideband SINR (latest channel observation,
    // not gated by CqiPeriod)
    const auto unfilteredSinrDb =
        (rawIt != m_sinrTraces.end()) ? rawIt->second.sinrDb : estimate.filteredSinrDb;

    // All traced values are in the wideband reference frame (full band occupancy)
    NS_LOG_INFO("SINR estimate for dstL2Id " << dstL2Id << ": filtered " << estimate.filteredSinrDb
                                             << " dB, offset " << estimate.sinrOffsetDelta
                                             << " dB, estimate " << estimate.baseEstimate << " dB");
    m_sinrEstimateTrace(dstL2Id,
                        unfilteredSinrDb,
                        estimate.filteredSinrDb,
                        estimate.sinrOffsetDelta,
                        estimate.baseEstimate);

    NS_ASSERT_MSG(m_slErrorModel, "Error: ErrorModel is not set");
    return estimate;
}

double
NrSlOllaMcsController::SubBandSinr(double widebandSinrDb, uint16_t lSubch, uint16_t subChSize) const
{
    uint32_t candidateRbs = static_cast<uint32_t>(lSubch) * subChSize;
    // Pool-RB count is a pool-config constant; query the MAC at use time.
    const auto poolRbs = static_cast<uint32_t>(m_mac->GetTotalSubCh() * subChSize);
    // sub-band SINR = wideband SINR + 10*log10(poolRBs / candidateRBs)
    // This matches the PHY receiver, which measures SINR over the RBs
    // actually used by the transmission.
    return widebandSinrDb + 10.0 * std::log10(static_cast<double>(poolRbs) / candidateRbs);
}

GrantParams
NrSlOllaMcsController::DoGetGrantParams(uint32_t dstL2Id,
                                        [[maybe_unused]] SidelinkInfo::CastType castType,
                                        uint32_t numRbs,
                                        uint32_t tbSize)
{
    NS_LOG_FUNCTION(this << dstL2Id << numRbs << tbSize);
    uint8_t maxNumTx = m_mac->GetSlMaxTxTransNumPssch();
    if (dstL2Id > m_maximumL2Id)
    {
        NS_LOG_DEBUG("Destination " << dstL2Id << " above MaximumL2Id; returning MCS 0");
        return {uint8_t{0}, maxNumTx, std::nullopt};
    }
    const auto estimate = GetSinrEstimate(dstL2Id);
    if (!estimate.has_value())
    {
        return {uint8_t{0}, maxNumTx, std::nullopt};
    }
    const auto filteredSinrDb = estimate->filteredSinrDb;
    const auto sinrOffsetDelta = estimate->sinrOffsetDelta;

    auto slotInfo = CreateSlotInfo();
    uint16_t subChSize = slotInfo.slSubchannelSize;
    auto lSubch = NumSubchannels(numRbs, subChSize);
    double subBandSnrDb = SubBandSinr(estimate->baseEstimate, lSubch, subChSize);

    std::optional<uint8_t> bestMcs;
    std::optional<uint8_t> bestNumTx;
    std::optional<uint32_t> feasibleTbSize;
    if (!m_dynamicNumTx)
    {
        // Predict the effective BLER at the exact width.  When
        // HarqAwareTarget is set, the target applies to maxNumTx
        // soft-combined transmissions; otherwise to first-tx BLER.
        uint8_t numAttempts = m_harqAwareTarget ? maxNumTx : 1;
        auto sel = HighestSafeMcsAtWidth(subBandSnrDb,
                                         lSubch,
                                         numAttempts,
                                         slotInfo,
                                         m_slErrorModel,
                                         m_targetBler);
        bestMcs = sel.mcs;
        feasibleTbSize = sel.feasibleTbSize;
        if (bestMcs.has_value())
        {
            bestNumTx = maxNumTx;
        }
    }
    else
    {
        // The width is fixed by the caller, so select numTx within it:
        // walk numTx upward and pick the smallest value whose highest
        // safe MCS delivers a TB of at least tbSize.  If no numTx
        // reaches tbSize, return the selection at maxNumTx (the most
        // soft combining), whose deliverable TB is then the largest
        // feasible one.  When HarqAwareTarget is clear the prediction is
        // first-tx BLER for every numTx, so the walk yields the same MCS
        // at each step.
        for (uint8_t numTx = 1; numTx <= maxNumTx; numTx++)
        {
            uint8_t numAttempts = m_harqAwareTarget ? numTx : 1;
            auto sel = HighestSafeMcsAtWidth(subBandSnrDb,
                                             lSubch,
                                             numAttempts,
                                             slotInfo,
                                             m_slErrorModel,
                                             m_targetBler);
            bestMcs = sel.mcs;
            feasibleTbSize = sel.feasibleTbSize;
            if (bestMcs.has_value())
            {
                bestNumTx = numTx;
            }
            if (bestMcs.has_value() && feasibleTbSize.value() >= tbSize)
            {
                break;
            }
        }
    }

    if (bestMcs)
    {
        NS_LOG_INFO("Returning MCS " << +bestMcs.value() << " numTx "
                                     << (bestNumTx.has_value() ? +bestNumTx.value() : -1)
                                     << " to dstL2Id " << dstL2Id << " for SINR "
                                     << filteredSinrDb);
        m_scheduler->SetMcs(dstL2Id, bestMcs.value());
    }
    else
    {
        NS_LOG_INFO("No MCS meets target; setting MCS 0 for dstL2Id " << dstL2Id << " for SINR "
                                                                      << filteredSinrDb);
        m_scheduler->SetMcs(dstL2Id, 0u);
    }
    NS_LOG_DEBUG("decision: tbSize=" << tbSize << " numRbs=" << numRbs
                                     << " offset=" << sinrOffsetDelta
                                     << " mcs=" << (bestMcs ? +bestMcs.value() : 0) << " numTx="
                                     << (bestNumTx.has_value() ? +bestNumTx.value() : 0));
    TrackSelectionOutcome(dstL2Id, bestMcs.has_value());
    return {bestMcs, bestNumTx, feasibleTbSize};
}

McsSelection
NrSlOllaMcsController::DoConfirmGrantMcs(uint32_t dstL2Id,
                                         [[maybe_unused]] SidelinkInfo::CastType castType,
                                         uint32_t numRbs,
                                         uint8_t numTx)
{
    NS_LOG_FUNCTION(this << dstL2Id << numRbs << +numTx);
    if (dstL2Id > m_maximumL2Id)
    {
        NS_LOG_DEBUG("Destination " << dstL2Id << " above MaximumL2Id; returning MCS 0");
        return {uint8_t{0}, std::nullopt};
    }
    const auto estimate = GetSinrEstimate(dstL2Id);
    if (!estimate.has_value())
    {
        return {uint8_t{0}, std::nullopt};
    }

    auto slotInfo = CreateSlotInfo();
    uint16_t subChSize = slotInfo.slSubchannelSize;
    auto lSubch = NumSubchannels(numRbs, subChSize);
    double subBandSnrDb = SubBandSinr(estimate->baseEstimate, lSubch, subChSize);

    // Both the width and the per-TB transmission count are fixed by the
    // grant, so the prediction soft-combines exactly numTx transmissions
    // (first-tx BLER when HarqAwareTarget is clear).
    uint8_t numAttempts = m_harqAwareTarget ? numTx : 1;
    auto sel = HighestSafeMcsAtWidth(subBandSnrDb,
                                     lSubch,
                                     numAttempts,
                                     slotInfo,
                                     m_slErrorModel,
                                     m_targetBler);
    NS_LOG_INFO("Confirming MCS " << (sel.mcs.has_value() ? +sel.mcs.value() : -1)
                                  << " for dstL2Id " << dstL2Id << " at " << lSubch
                                  << " subchannels, numTx " << +numTx << " (estimate "
                                  << estimate->baseEstimate << " dB, offset "
                                  << estimate->sinrOffsetDelta << " dB)");
    TrackSelectionOutcome(dstL2Id, sel.mcs.has_value());
    return sel;
}

std::optional<uint16_t>
NrSlOllaMcsController::DoGetMinSubchannels(uint32_t dstL2Id, uint32_t tbSize)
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
    const auto& it = m_filteredSinrTraces.find(dstL2Id);
    if (it == m_filteredSinrTraces.end())
    {
        NS_LOG_DEBUG("No history for destination " << dstL2Id << "; no feasible width");
        return std::nullopt;
    }
    const auto rawIt = m_sinrTraces.find(dstL2Id);
    if (rawIt != m_sinrTraces.end() && Now() - rawIt->second.receivedAt > m_stalenessTime)
    {
        NS_LOG_DEBUG("Stale channel estimate for destination " << dstL2Id << "; no feasible width");
        return std::nullopt;
    }

    const auto filteredSinrDb = it->second.sinrDb;
    // Read the offset as the selection entry points would see it after
    // ApplyOffsetRecovery(), but without writing the decayed value back:
    // this query must not mutate the offset-recovery state.
    auto sinrOffsetDelta{0.0};
    if (const auto& deltaIt = m_sinrDeltas.find(dstL2Id); deltaIt != m_sinrDeltas.end())
    {
        const auto& entry = deltaIt->second;
        sinrOffsetDelta = entry.sinrOffsetDelta;
        if (entry.nulloptSince.has_value() && m_offsetDecayRate > 0.0)
        {
            sinrOffsetDelta = DecayedOffset(entry.sinrOffsetDelta,
                                            entry.nulloptSince.value() + m_offsetRecoveryDelay,
                                            entry.updatedAt,
                                            Simulator::Now(),
                                            m_offsetDecayRate);
        }
    }
    const auto baseEstimate = filteredSinrDb + sinrOffsetDelta;

    auto slotInfo = CreateSlotInfo();
    uint16_t subChSize = slotInfo.slSubchannelSize;
    // The query is not tied to a grant, so evaluate at the most soft
    // combining the pool allows: maxNumTx attempts when HarqAwareTarget
    // is set, first-tx BLER otherwise (mirroring DoGetGrantParams()).
    uint8_t maxNumTx = m_mac->GetSlMaxTxTransNumPssch();
    uint8_t numAttempts = m_harqAwareTarget ? maxNumTx : 1;
    for (uint16_t lSubch = 1; lSubch <= m_mac->GetTotalSubCh(); lSubch++)
    {
        double subBandSnrDb = SubBandSinr(baseEstimate, lSubch, subChSize);
        auto sel = HighestSafeMcsAtWidth(subBandSnrDb,
                                         lSubch,
                                         numAttempts,
                                         slotInfo,
                                         m_slErrorModel,
                                         m_targetBler);
        if (sel.feasibleTbSize.has_value() && sel.feasibleTbSize.value() >= tbSize)
        {
            NS_LOG_DEBUG("Minimum width for dstL2Id " << dstL2Id << " tbSize " << tbSize << " is "
                                                      << lSubch << " subchannels (MCS "
                                                      << +sel.mcs.value() << ", estimate "
                                                      << baseEstimate << " dB)");
            return lSubch;
        }
    }
    NS_LOG_DEBUG("No width delivers tbSize " << tbSize << " to dstL2Id " << dstL2Id);
    return std::nullopt;
}

void
NrSlOllaMcsController::ConfigureTraces()
{
    NS_LOG_FUNCTION(this);

    for (const auto& [node, ueSpectrumPhy] : GetNrSlSpectrumPhys())
    {
        const auto found =
            ueSpectrumPhy->TraceConnect("RxPsschTraceUe",
                                        std::to_string(node->GetId()),
                                        MakeCallback(&NrSlOllaMcsController::NotifyRxPssch, this));
        NS_ASSERT(found);
    }

    PointerValue harqValue{};
    m_scheduler->GetMac()->GetAttribute("NrSlUeMacHarq", harqValue);
    auto harq = harqValue.Get<NrSlUeMacHarq>();
    // Match the offset adapter's feedback signal to the predictor's BLER target.
    // HarqAwareTarget=1 means the predictor's TargetBler is post-HARQ effective
    // BLER, so the offset must be driven by per-TB-completion outcomes
    // (HarqTbCompletion, fired once when the chain ends in ACK or maxNumTx).
    // HarqAwareTarget=0 keeps the per-tx HARQ feedback (HarqFeedbackReceived,
    // fired on every PSFCH event), which matches a first-tx BLER target.
    const std::string traceName = m_harqAwareTarget ? "HarqTbCompletion" : "HarqFeedbackReceived";
    harq->TraceConnectWithoutContext(traceName,
                                     MakeCallback(&NrSlOllaMcsController::RxHarqFeedback, this));
}

void
NrSlOllaMcsController::SaveSinr(const L2Id destination, const SinrTraceEntry entry)
{
    NS_LOG_FUNCTION(this << destination << entry.receivedAt << entry.sinrDb);

    const auto [_, isNew] = m_sinrTraces.insert_or_assign(destination, entry);

    if (isNew)
    {
        NS_LOG_DEBUG("Controller " << m_srcL2Id << " inserted new entry for " << destination
                                   << " of wideband snrDb: " << entry.sinrDb << " dB");
    }
    else
    {
        NS_LOG_DEBUG("Controller " << m_srcL2Id << " updated entry for " << destination
                                   << " to wideband snrDb: " << entry.sinrDb << " dB");
    }

    // Every raw sample feeds the receiver-side filter input buffer.
    // This upstream stage (max over the buffer) suppresses collision-
    // driven SINR drops before any CQI estimate is exported.
    auto& buffer = m_sinrBuffer[destination];
    buffer.push_back(entry.sinrDb);
    while (buffer.size() > m_medianFilterSize)
    {
        buffer.pop_front();
    }

    auto cqiPeriodMs = m_cqiPeriod->GetValue();
    if (cqiPeriodMs == 0.0)
    {
        // No gating; the CQI estimate is recomputed and emitted on
        // every raw sample
        EmitFilteredSinr(destination);
        NS_LOG_DEBUG("CQI gating disabled; filtered SINR updated immediately for " << destination);
    }
    else if (isNew)
    {
        // First sample for this destination; emit immediately and start
        // the periodic CQI update cycle
        EmitFilteredSinr(destination);
        auto delay = MilliSeconds(static_cast<int64_t>(m_cqiPeriod->GetValue()));
        m_cqiUpdateEvents[destination] =
            Simulator::Schedule(delay,
                                &NrSlOllaMcsController::UpdateFilteredSinr,
                                this,
                                destination);
        NS_LOG_INFO("First SINR for destination " << destination << ": " << entry.sinrDb
                                                  << " dB; CQI update scheduled in " << delay);
    }
    // Otherwise, the periodic timer is already running and will sample
    // the current filter output into m_filteredSinrTraces on its next firing
}

void
NrSlOllaMcsController::UpdateFilteredSinr(const L2Id destination)
{
    NS_LOG_FUNCTION(this << destination);
    auto bufIt = m_sinrBuffer.find(destination);
    if (bufIt == m_sinrBuffer.end() || bufIt->second.empty())
    {
        NS_LOG_DEBUG("No SINR samples for destination " << destination << "; skipping CQI update");
        return;
    }
    std::optional<double> prevFiltered;
    if (auto prevIt = m_filteredSinrTraces.find(destination); prevIt != m_filteredSinrTraces.end())
    {
        prevFiltered = prevIt->second.sinrDb;
    }
    EmitFilteredSinr(destination);
    const double newFiltered = m_filteredSinrTraces.at(destination).sinrDb;
    if (!prevFiltered.has_value() || *prevFiltered != newFiltered)
    {
        NS_LOG_INFO("CQI update for destination " << destination << ": filtered SINR changed to "
                                                  << newFiltered << " dB");
    }
    else
    {
        NS_LOG_DEBUG("CQI update for destination " << destination << ": filtered SINR unchanged at "
                                                   << newFiltered << " dB");
    }
    // Schedule the next CQI update
    auto delay = MilliSeconds(static_cast<int64_t>(m_cqiPeriod->GetValue()));
    m_cqiUpdateEvents[destination] =
        Simulator::Schedule(delay, &NrSlOllaMcsController::UpdateFilteredSinr, this, destination);
}

void
NrSlOllaMcsController::EmitFilteredSinr(const L2Id destination)
{
    NS_LOG_FUNCTION(this << destination);
    auto& buffer = m_sinrBuffer.at(destination);
    NS_ASSERT(!buffer.empty());
    const double filtered = Max(buffer);
    NS_LOG_INFO("Filtered SINR for destination " << destination << " = " << filtered
                                                 << " dB (max over " << buffer.size()
                                                 << " raw sample(s))");
    m_filteredSinrTraces.insert_or_assign(destination, FilteredSinrEntry{Now(), filtered});
}

double
NrSlOllaMcsController::Max(const std::deque<double>& buffer)
{
    NS_ASSERT(!buffer.empty());
    return *std::max_element(buffer.begin(), buffer.end());
}

double
NrSlOllaMcsController::GetTargetBler() const
{
    NS_LOG_FUNCTION(this);
    return m_targetBler;
}

void
NrSlOllaMcsController::SetTargetBler(const double tbler)
{
    NS_LOG_FUNCTION(this << tbler);
    NS_ABORT_MSG_IF(
        tbler == 1.0,
        "Error, Target BLER may not be `1.0` in `NrSlOllaMcsController::SetTargetBler`");
    m_targetBler = tbler;
}

double
NrSlOllaMcsController::GetNackPenaltyStep() const
{
    NS_LOG_FUNCTION(this);
    return m_nackPenaltyStep;
}

void
NrSlOllaMcsController::SetNackPenaltyStep(const double nackPenalty)
{
    NS_LOG_FUNCTION(this << nackPenalty);

    m_nackPenaltyStep = nackPenalty;
    m_ackStep = m_targetBler / (1.0 - m_targetBler) * nackPenalty;
    NS_LOG_INFO("`m_ackStep` calculated to be: " << m_ackStep);
}

double
NrSlOllaMcsController::GetAckStep() const
{
    NS_LOG_FUNCTION(this);
    return m_ackStep;
}

std::optional<double>
NrSlOllaMcsController::GetLastSinr(const uint32_t l2Id) const
{
    const auto& entry = m_sinrTraces.find(l2Id);
    if (entry == m_sinrTraces.end())
    {
        return {};
    }

    return {entry->second.sinrDb};
}

void
NrSlOllaMcsController::Flush(const uint32_t dstL2Id)
{
    NS_LOG_FUNCTION(this << dstL2Id);
    m_sinrTraces.erase(dstL2Id);
    m_filteredSinrTraces.erase(dstL2Id);
    m_sinrBuffer.erase(dstL2Id);
    m_sinrDeltas.erase(dstL2Id);
    auto saveSinrIt = m_saveSinrEvents.find(dstL2Id);
    if (saveSinrIt != m_saveSinrEvents.end())
    {
        for (auto& event : saveSinrIt->second)
        {
            Simulator::Cancel(event);
        }
        m_saveSinrEvents.erase(saveSinrIt);
        NS_LOG_DEBUG("Cancelled pending SaveSinr events for destination " << dstL2Id);
    }
    auto cqiIt = m_cqiUpdateEvents.find(dstL2Id);
    if (cqiIt != m_cqiUpdateEvents.end())
    {
        Simulator::Cancel(cqiIt->second);
        m_cqiUpdateEvents.erase(cqiIt);
        NS_LOG_DEBUG("Cancelled pending CQI update for destination " << dstL2Id);
    }
}

void
NrSlOllaMcsController::NotifyRxPssch(const std::string context,
                                     const SlRxDataPacketTraceParams traceParams)
{
    NS_LOG_FUNCTION(this << context);

    if (traceParams.m_srcL2Id != m_srcL2Id)
    {
        return;
    }

    // The received SINR is a sub-band measurement over the RBs actually used
    // by this transmission.  Normalize it to wideband (full band occupancy) by
    // subtracting the power concentration factor.  All stored and traced SINR
    // values use this wideband reference, which is the allocation-independent
    // channel quality -- analogous to the single SINR in idealized models.
    // De-normalization to the sub-band SINR for a specific candidate MCS
    // allocation is performed later in DoGetGrantParams().
    auto subBandSnrDb = 10.0 * std::log10(traceParams.m_sinr);
    const auto resourceBlocksUsed = static_cast<double>(traceParams.m_rbAssignedNum);
    const auto poolRbs = static_cast<uint32_t>(m_mac->GetTotalSubCh() * m_mac->GetNrSlSubChSize());
    const auto resourceBlocksInPool = static_cast<double>(poolRbs);
    // Wideband SINR = sub-band SINR - 10*log10(poolRBs / usedRBs)
    // This removes the power concentration gain from using fewer RBs than
    // the full pool, yielding the SINR that would be observed if the
    // transmission occupied the entire pool bandwidth.
    auto widebandSnrDb = subBandSnrDb;
    if (resourceBlocksUsed < resourceBlocksInPool)
    {
        widebandSnrDb -= 10.0 * std::log10(resourceBlocksInPool / resourceBlocksUsed);
    }

    const auto delay = MilliSeconds(m_rxPsschDelay->GetInteger());
    NS_LOG_DEBUG("Scheduling `SaveSinr` in delay: " << delay << " wideband SINR: " << widebandSnrDb
                                                    << " dB (sub-band: " << subBandSnrDb << " dB"
                                                    << ", RBs: " << resourceBlocksUsed << "/"
                                                    << resourceBlocksInPool << ")");
    auto eventId = Simulator::Schedule(
        delay,
        &NrSlOllaMcsController::SaveSinr,
        this,
        traceParams.m_dstL2Id,
        SinrTraceEntry{.receivedAt = Now(), .sinrDb = widebandSnrDb, .poolRbs = poolRbs});
    // Track the event and remove any expired events for this destination
    auto& events = m_saveSinrEvents[traceParams.m_dstL2Id];
    events.erase(std::remove_if(events.begin(),
                                events.end(),
                                [](const EventId& e) { return e.IsExpired(); }),
                 events.end());
    events.push_back(eventId);
}

double
NrSlOllaMcsController::DecayedOffset(double offset,
                                     Time decayStartAt,
                                     Time lastWrittenAt,
                                     Time now,
                                     double decayRate)
{
    Time start = std::max(decayStartAt, lastWrittenAt);
    if (now <= start || decayRate <= 0.0 || offset == 0.0)
    {
        return offset;
    }
    double amount = decayRate * (now - start).GetSeconds();
    if (offset > 0.0)
    {
        return std::max(0.0, offset - amount);
    }
    return std::min(0.0, offset + amount);
}

void
NrSlOllaMcsController::ApplyOffsetRecovery(uint32_t dstL2Id)
{
    auto deltaIt = m_sinrDeltas.find(dstL2Id);
    if (deltaIt == m_sinrDeltas.end())
    {
        return;
    }
    auto& entry = deltaIt->second;
    if (!entry.nulloptSince.has_value() || m_offsetDecayRate <= 0.0)
    {
        return;
    }
    Time decayStartAt = entry.nulloptSince.value() + m_offsetRecoveryDelay;
    double decayed = DecayedOffset(entry.sinrOffsetDelta,
                                   decayStartAt,
                                   entry.updatedAt,
                                   Simulator::Now(),
                                   m_offsetDecayRate);
    if (decayed != entry.sinrOffsetDelta)
    {
        NS_LOG_INFO("Offset recovery for dstL2Id " << dstL2Id << ": offset decayed from "
                                                   << entry.sinrOffsetDelta << " dB to " << decayed
                                                   << " dB");
        entry.sinrOffsetDelta = decayed;
        entry.updatedAt = Simulator::Now();
    }
}

void
NrSlOllaMcsController::TrackSelectionOutcome(uint32_t dstL2Id, bool mcsReturned)
{
    auto deltaIt = m_sinrDeltas.find(dstL2Id);
    if (deltaIt == m_sinrDeltas.end())
    {
        return;
    }
    auto& entry = deltaIt->second;
    if (mcsReturned)
    {
        if (entry.nulloptSince.has_value())
        {
            NS_LOG_DEBUG("Empty-selection streak for dstL2Id " << dstL2Id << " cleared");
            entry.nulloptSince.reset();
        }
    }
    else if (!entry.nulloptSince.has_value())
    {
        entry.nulloptSince = Simulator::Now();
        NS_LOG_DEBUG("Empty-selection streak for dstL2Id " << dstL2Id << " started at "
                                                           << Simulator::Now().As(Time::S));
    }
}

void
NrSlOllaMcsController::RxHarqFeedback(const SlHarqInfo& harqInfo)
{
    NS_LOG_FUNCTION(this << harqInfo);
    m_trialResultTrace(harqInfo.m_mcs, harqInfo.m_dstL2Id, harqInfo.IsReceivedOk());
    const auto status = harqInfo.m_harqStatus;

    auto deltaIt = m_sinrDeltas.find(harqInfo.m_dstL2Id);
    if (deltaIt == m_sinrDeltas.end())
    {
        deltaIt = m_sinrDeltas.emplace(harqInfo.m_dstL2Id, SinrDeltaEntry{}).first;
    }

    auto& entry = deltaIt->second;
    // Feedback has resumed for this destination, so end any empty-selection
    // streak before deciding whether the offset itself changes
    entry.nulloptSince.reset();
    auto& sinrOffsetDelta = entry.sinrOffsetDelta;

    switch (status)
    {
    case SlHarqInfo::ACK:
        // If clamping is enabled and we are already at the upper limit,
        // ignore the ACK to prevent unbounded offset growth
        if (m_enableClamping && harqInfo.m_mcs >= 28u && sinrOffsetDelta >= 0.0)
        {
            NS_LOG_DEBUG("ACK received, but we are already estimating MCS 28, ignoring");
            return;
        }
        sinrOffsetDelta += m_ackStep;
        break;
    case SlHarqInfo::NACK:
    case SlHarqInfo::TIMEOUT:
        // Same as ACK but for the lower bound
        if (m_enableClamping && harqInfo.m_mcs == 0u && sinrOffsetDelta <= 0.0)
        {
            NS_LOG_DEBUG("NACK received, but we're already estimating MCS 0, ignoring");
            return;
        }
        sinrOffsetDelta -= m_nackPenaltyStep;
        break;
    case SlHarqInfo::UNSET:
        NS_FATAL_ERROR("Error: received SlHarqInfo::UNSET (uninitialized)");
    }
    sinrOffsetDelta = std::clamp(sinrOffsetDelta, m_minSinrOffsetDelta, m_maxSinrOffsetDelta);
    entry.updatedAt = Simulator::Now();
}

void
NrSlOllaMcsController::NotifyConstructionCompleted()
{
    NS_LOG_FUNCTION(this);
    if (!m_slErrorModel)
    {
        m_slErrorModel = CreateObject<NrSlEpaErrorModel>();
    }
    NrSlMcsController::NotifyConstructionCompleted();
}

void
NrSlOllaMcsController::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_slErrorModel = nullptr;
    NrSlMcsController::DoDispose();
}

bool
NrSlOllaMcsController::HasGetMinSubchannels() const
{
    return true;
}

int64_t
NrSlOllaMcsController::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    auto baseStreamsUsed = NrSlMcsController::AssignStreams(stream);
    m_rxPsschDelay->SetStream(stream + baseStreamsUsed);
    m_cqiPeriod->SetStream(stream + baseStreamsUsed + 1);
    return baseStreamsUsed + 2;
}

} // namespace ns3
