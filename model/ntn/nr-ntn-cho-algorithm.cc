// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-cho-algorithm.h"

#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnChoAlgorithm");
NS_OBJECT_ENSURE_REGISTERED(NrNtnChoAlgorithm);

namespace
{

/**
 * @brief EnumValue subclass for ChoTriggerMode that returns false from DeserializeFromString()
 *        on unknown strings instead of aborting via NS_ASSERT in EnumChecker::GetValue().
 */
class SafeChoTriggerModeValue : public EnumValue<NrNtnChoAlgorithm::ChoTriggerMode>
{
  public:
    using EnumValue<NrNtnChoAlgorithm::ChoTriggerMode>::EnumValue;

    bool DeserializeFromString(std::string value, Ptr<const AttributeChecker> checker) override
    {
        if (value == "CondEventT1")
        {
            Set(NrNtnChoAlgorithm::COND_EVENT_T1);
            return true;
        }
        if (value == "CondEventD1")
        {
            Set(NrNtnChoAlgorithm::COND_EVENT_D1);
            return true;
        }
        if (value == "HybridA3Ntn")
        {
            Set(NrNtnChoAlgorithm::HYBRID_A3_NTN);
            return true;
        }
        return false;
    }
};

/**
 * @brief EnumChecker subclass returning SafeChoTriggerModeValue from Create() so
 *        SetAttributeFailSafe("TriggerMode", StringValue(...)) rejects unknown modes cleanly.
 */
class SafeChoTriggerModeChecker : public EnumChecker<NrNtnChoAlgorithm::ChoTriggerMode>
{
  public:
    Ptr<AttributeValue> Create() const override
    {
        return ns3::Create<SafeChoTriggerModeValue>();
    }
};

Ptr<const AttributeChecker>
MakeChoTriggerModeChecker()
{
    Ptr<SafeChoTriggerModeChecker> checker = Create<SafeChoTriggerModeChecker>();
    checker->AddDefault(NrNtnChoAlgorithm::COND_EVENT_T1, "CondEventT1");
    checker->Add(NrNtnChoAlgorithm::COND_EVENT_D1, "CondEventD1");
    checker->Add(NrNtnChoAlgorithm::HYBRID_A3_NTN, "HybridA3Ntn");
    return checker;
}

/**
 * @brief EnumValue subclass for HybridNtnEventType that returns false from
 *        DeserializeFromString() on unknown strings instead of aborting via NS_ASSERT.
 */
class SafeHybridNtnEventValue : public EnumValue<NrNtnChoAlgorithm::HybridNtnEventType>
{
  public:
    using EnumValue<NrNtnChoAlgorithm::HybridNtnEventType>::EnumValue;

    bool DeserializeFromString(std::string value, Ptr<const AttributeChecker> checker) override
    {
        if (value == "Auto")
        {
            Set(NrNtnChoAlgorithm::HYBRID_NTN_AUTO);
            return true;
        }
        if (value == "CondEventT1")
        {
            Set(NrNtnChoAlgorithm::HYBRID_NTN_T1);
            return true;
        }
        if (value == "CondEventD1")
        {
            Set(NrNtnChoAlgorithm::HYBRID_NTN_D1);
            return true;
        }
        return false;
    }
};

/**
 * @brief EnumChecker subclass returning SafeHybridNtnEventValue from Create().
 */
class SafeHybridNtnEventChecker : public EnumChecker<NrNtnChoAlgorithm::HybridNtnEventType>
{
  public:
    Ptr<AttributeValue> Create() const override
    {
        return ns3::Create<SafeHybridNtnEventValue>();
    }
};

Ptr<const AttributeChecker>
MakeHybridNtnEventChecker()
{
    Ptr<SafeHybridNtnEventChecker> checker = Create<SafeHybridNtnEventChecker>();
    checker->AddDefault(NrNtnChoAlgorithm::HYBRID_NTN_AUTO, "Auto");
    checker->Add(NrNtnChoAlgorithm::HYBRID_NTN_T1, "CondEventT1");
    checker->Add(NrNtnChoAlgorithm::HYBRID_NTN_D1, "CondEventD1");
    return checker;
}

} // namespace

TypeId
NrNtnChoAlgorithm::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrNtnChoAlgorithm")
            .SetParent<NrHandoverAlgorithm>()
            .SetGroupName("Nr")
            .AddConstructor<NrNtnChoAlgorithm>()
            .AddAttribute("TriggerMode",
                          "3GPP Rel-17/18 NTN CHO trigger mode (CondEventT1, CondEventD1, "
                          "HybridA3Ntn).",
                          EnumValue(COND_EVENT_T1),
                          MakeEnumAccessor<ChoTriggerMode>(&NrNtnChoAlgorithm::m_triggerMode),
                          MakeChoTriggerModeChecker())
            .AddAttribute("HybridNtnEvent",
                          "Single NTN condition paired with CondEventA3 in HybridA3Ntn mode "
                          "(Auto, CondEventT1, CondEventD1) per TS 38.331 Sec. 6.3.2 SIZE (1..2).",
                          EnumValue(HYBRID_NTN_AUTO),
                          MakeEnumAccessor<HybridNtnEventType>(&NrNtnChoAlgorithm::m_hybridNtnEvent),
                          MakeHybridNtnEventChecker())
            .AddAttribute("T1LeadTime",
                          "CondEventT1 lead time prior to serving cell tService stop "
                          "(t1-Threshold = tServiceStop - T1LeadTime).",
                          TimeValue(MilliSeconds(200)),
                          MakeTimeAccessor(&NrNtnChoAlgorithm::m_t1LeadTime),
                          MakeTimeChecker(Seconds(0)))
            .AddAttribute("T1Duration",
                          "CondEventT1 validity duration (3GPP TS 38.331 duration-r17).",
                          TimeValue(MilliSeconds(200)),
                          MakeTimeAccessor(&NrNtnChoAlgorithm::m_t1Duration),
                          MakeTimeChecker(NanoSeconds(1)))
            .AddAttribute("D1ServingThresholdM",
                          "CondEventD1 serving distance threshold [m] "
                          "(distanceThreshFromReference1-r17).",
                          DoubleValue(250000.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_d1ServingMaxM),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("D1TargetThresholdM",
                          "CondEventD1 target distance threshold [m] "
                          "(distanceThreshFromReference2-r17).",
                          DoubleValue(220000.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_d1TargetMaxM),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("D1HysteresisLocationM",
                          "CondEventD1 location hysteresis [m] "
                          "(3GPP TS 38.331 hysteresisLocation-r17).",
                          DoubleValue(10000.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_d1HysteresisLocationM),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("D1TimeToTrigger",
                          "CondEventD1 time-to-trigger duration (3GPP TS 38.331 Sec. 5.5.4.18).",
                          TimeValue(MilliSeconds(160)),
                          MakeTimeAccessor(&NrNtnChoAlgorithm::m_d1TimeToTrigger),
                          MakeTimeChecker(Seconds(0)))
            .AddAttribute("A3HysteresisDb",
                          "CondEventA3 RSRP hysteresis [dB] for HybridA3Ntn mode "
                          "(3GPP TS 38.331 Sec. 5.5.4.4).",
                          DoubleValue(2.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_a3HysteresisDb),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("A3OffsetDb",
                          "CondEventA3 RSRP offset [dB] for HybridA3Ntn mode.",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_a3OffsetDb),
                          MakeDoubleChecker<double>())
            .AddAttribute("A3TimeToTrigger",
                          "CondEventA3 time-to-trigger duration for HybridA3Ntn mode.",
                          TimeValue(MilliSeconds(40)),
                          MakeTimeAccessor(&NrNtnChoAlgorithm::m_a3TimeToTrigger),
                          MakeTimeChecker(Seconds(0)));
    return tid;
}

NrNtnChoAlgorithm::NrNtnChoAlgorithm()
{
    m_handoverManagementSapProvider =
        new MemberNrHandoverManagementSapProvider<NrNtnChoAlgorithm>(this);
}

NrNtnChoAlgorithm::~NrNtnChoAlgorithm() = default;

void
NrNtnChoAlgorithm::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    NrHandoverAlgorithm::DoInitialize();
}

void
NrNtnChoAlgorithm::DoDispose()
{
    StopEvaluation();
    delete m_handoverManagementSapProvider;
    m_handoverManagementSapProvider = nullptr;
    m_neighborCells.clear();
    m_triggeredTargetByRnti.clear();
    NrHandoverAlgorithm::DoDispose();
}

void
NrNtnChoAlgorithm::SetNrHandoverManagementSapUser(NrHandoverManagementSapUser* s)
{
    m_handoverManagementSapUser = s;
}

NrHandoverManagementSapProvider*
NrNtnChoAlgorithm::GetNrHandoverManagementSapProvider()
{
    return m_handoverManagementSapProvider;
}

void
NrNtnChoAlgorithm::RegisterServingCell(const CellNtnContext& ctx)
{
    NS_LOG_FUNCTION(this << ctx.cellId);
    m_servingCell = ctx;
}

void
NrNtnChoAlgorithm::RegisterNeighborCell(const CellNtnContext& ctx)
{
    NS_LOG_FUNCTION(this << ctx.cellId);
    m_neighborCells[ctx.cellId] = ctx;
}

void
NrNtnChoAlgorithm::StartEvaluation(Time period)
{
    m_evalPeriod = period;
    StopEvaluation();
    EvaluateAllUes();
    if (m_evalPeriod > Time(0))
    {
        m_evalEvent = Simulator::Schedule(m_evalPeriod, &NrNtnChoAlgorithm::PeriodicEvaluate, this);
    }
}

void
NrNtnChoAlgorithm::StopEvaluation()
{
    if (m_evalEvent.IsPending())
    {
        Simulator::Cancel(m_evalEvent);
    }
}

void
NrNtnChoAlgorithm::PeriodicEvaluate()
{
    EvaluateAllUes();
    if (m_evalPeriod > Time(0))
    {
        m_evalEvent = Simulator::Schedule(m_evalPeriod, &NrNtnChoAlgorithm::PeriodicEvaluate, this);
    }
}

std::vector<NrHandoverManagementSapUser::ChoCandidateConfig>
NrNtnChoAlgorithm::BuildCandidateConfigs() const
{
    std::vector<NrHandoverManagementSapUser::ChoCandidateConfig> candidates;
    if (m_neighborCells.empty())
    {
        return candidates;
    }

    auto makeT1Config = [this]() -> NrRrcSap::CondTriggerConfig {
        NrRrcSap::CondTriggerConfig cfg{};
        cfg.eventType = NrRrcSap::CondTriggerConfig::COND_EVENT_T1;
        cfg.t1Threshold = (m_servingCell.tServiceStop > m_t1LeadTime)
                              ? (m_servingCell.tServiceStop - m_t1LeadTime)
                              : Time(0);
        cfg.t1Duration = m_t1Duration;
        return cfg;
    };

    auto makeD1Config = [this](const CellNtnContext& nCtx) -> NrRrcSap::CondTriggerConfig {
        NrRrcSap::CondTriggerConfig cfg{};
        cfg.eventType = NrRrcSap::CondTriggerConfig::COND_EVENT_D1;
        cfg.referenceLocation1Ecef = m_servingCell.referenceLocationEcef;
        cfg.referenceLocation2Ecef = nCtx.referenceLocationEcef;
        cfg.distanceThresh1M = m_d1ServingMaxM;
        cfg.distanceThresh2M = m_d1TargetMaxM;
        cfg.hysteresisLocationM = m_d1HysteresisLocationM;
        cfg.timeToTrigger = m_d1TimeToTrigger;
        return cfg;
    };

    for (const auto& [cid, nCtx] : m_neighborCells)
    {
        if (cid == 0 || cid == m_servingCell.cellId)
        {
            continue;
        }

        NrHandoverManagementSapUser::ChoCandidateConfig cand{};
        cand.targetCellId = cid;

        switch (m_triggerMode)
        {
        case COND_EVENT_T1: {
            if (m_servingCell.tServiceStop <= Time(0) || m_t1Duration <= Time(0))
            {
                continue;
            }
            cand.condExecutionCond.push_back(makeT1Config());
            break;
        }

        case COND_EVENT_D1: {
            cand.condExecutionCond.push_back(makeD1Config(nCtx));
            break;
        }

        case HYBRID_A3_NTN: {
            // 3GPP TS 38.331 Sec. 5.3.5.13.4 & Sec. 6.3.2: condExecutionCond carries at most
            // two conditions (SIZE (1..2)), pairing CondEventA3 with a single NTN condition
            // (CondEventT1 or CondEventD1) evaluated with logical AND at the UE.
            NrRrcSap::CondTriggerConfig a3Cfg{};
            a3Cfg.eventType = NrRrcSap::CondTriggerConfig::COND_EVENT_A3;
            a3Cfg.a3OffsetDb = m_a3OffsetDb;
            a3Cfg.a3HysteresisDb = m_a3HysteresisDb;
            a3Cfg.timeToTrigger = m_a3TimeToTrigger;
            cand.condExecutionCond.push_back(a3Cfg);

            const bool hasT1 = (m_servingCell.tServiceStop > Time(0) && m_t1Duration > Time(0));
            const bool hasD1 = (m_servingCell.referenceLocationEcef.GetLength() > 0.0 &&
                                nCtx.referenceLocationEcef.GetLength() > 0.0);

            bool addedNtnCond = false;
            switch (m_hybridNtnEvent)
            {
            case HYBRID_NTN_T1:
                if (hasT1)
                {
                    cand.condExecutionCond.push_back(makeT1Config());
                    addedNtnCond = true;
                }
                break;
            case HYBRID_NTN_D1:
                if (hasD1)
                {
                    cand.condExecutionCond.push_back(makeD1Config(nCtx));
                    addedNtnCond = true;
                }
                break;
            case HYBRID_NTN_AUTO:
                if (hasT1)
                {
                    cand.condExecutionCond.push_back(makeT1Config());
                    addedNtnCond = true;
                }
                else if (hasD1)
                {
                    cand.condExecutionCond.push_back(makeD1Config(nCtx));
                    addedNtnCond = true;
                }
                break;
            }
            if (!addedNtnCond)
            {
                NS_LOG_WARN("HYBRID_A3_NTN candidate cell "
                            << cid << " skipped: requested NTN condition is not configured");
                continue;
            }
            break;
        }
        }

        if (!cand.condExecutionCond.empty())
        {
            NS_ASSERT_MSG(cand.condExecutionCond.size() <= NrRrcSap::MaxCondExecutionCond,
                          "TS 38.331 Sec. 6.3.2 limits condExecutionCond to SIZE (1..2)");
            candidates.push_back(std::move(cand));
        }
    }

    return candidates;
}

void
NrNtnChoAlgorithm::PrepareUe(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    if (!m_handoverManagementSapUser || m_neighborCells.empty())
    {
        return;
    }

    std::vector<NrHandoverManagementSapUser::ChoCandidateConfig> allCandidates =
        BuildCandidateConfigs();

    std::vector<NrHandoverManagementSapUser::ChoCandidateConfig> allowedCandidates;
    allowedCandidates.reserve(allCandidates.size());
    for (auto& cand : allCandidates)
    {
        if (!m_handoverManagementSapUser->IsHandoverRestricted(rnti, cand.targetCellId))
        {
            allowedCandidates.push_back(std::move(cand));
        }
    }

    // Forward even an empty candidate list so gNB RRC cancels previously prepared CHO
    // targets via X2 HANDOVER CANCEL (TS 38.423 Sec. 8.2.4) and removes them on the UE
    // via condReconfigToRemoveList (TS 38.331 Sec. 5.3.5.13.3).
    m_handoverManagementSapUser->PrepareConditionalHandover(rnti, allowedCandidates);
}

void
NrNtnChoAlgorithm::EvaluateAllUes()
{
    NS_LOG_FUNCTION(this);
    if (!m_handoverManagementSapUser || m_neighborCells.empty())
    {
        return;
    }

    const std::vector<uint16_t> rntis = m_handoverManagementSapUser->GetConnectedUeRntis();
    for (uint16_t rnti : rntis)
    {
        PrepareUe(rnti);
    }
}

void
NrNtnChoAlgorithm::DoNotifyUeConnected(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    PrepareUe(rnti);
}

void
NrNtnChoAlgorithm::DoNotifyChoCompleted(uint16_t rnti, uint16_t targetCellId)
{
    NS_LOG_FUNCTION(this << rnti << targetCellId);
    m_triggeredTargetByRnti[rnti] = targetCellId;
    ++m_hoTriggeredCount;
}

void
NrNtnChoAlgorithm::DoReportUeMeas(uint16_t rnti, NrRrcSap::MeasResults measResults)
{
    NS_LOG_FUNCTION(this << rnti << static_cast<uint16_t>(measResults.measId));
    if (!m_handoverManagementSapUser)
    {
        return;
    }

    // Per 3GPP TS 38.300 Sec. 9.2.3.4 / TS 38.331 Sec. 5.3.5.13, CHO execution criteria
    // (including CondEventA3 hysteresis m_a3HysteresisDb) are evaluated autonomously at the UE.
    // The source gNB never issues reactive TriggerHandover() on measurement reports and only
    // ensures CHO candidate pre-preparation is up to date.
    PrepareUe(rnti);
}

uint32_t
NrNtnChoAlgorithm::GetTriggeredHandoverCount() const
{
    return m_hoTriggeredCount;
}

std::map<uint16_t, uint16_t>
NrNtnChoAlgorithm::GetTriggeredTargets() const
{
    return m_triggeredTargetByRnti;
}

} // namespace ns3
