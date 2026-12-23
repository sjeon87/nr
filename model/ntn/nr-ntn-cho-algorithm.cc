// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-cho-algorithm.h"

#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/log.h"
#include "ns3/aerospace-common.h"
#include "ns3/aerospace-satellite-attitude.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnChoAlgorithm");
NS_OBJECT_ENSURE_REGISTERED(NrNtnChoAlgorithm);

TypeId
NrNtnChoAlgorithm::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrNtnChoAlgorithm")
            .SetParent<NrHandoverAlgorithm>()
            .SetGroupName("Nr")
            .AddConstructor<NrNtnChoAlgorithm>()
            .AddAttribute("TriggerMode",
                          "3GPP Rel-17/18 NTN CHO trigger mode (Elevation, CondEventT1, "
                          "CondEventD1, HybridA3Ntn).",
                          EnumValue(COND_EVENT_ELEVATION),
                          MakeEnumAccessor<ChoTriggerMode>(&NrNtnChoAlgorithm::m_triggerMode),
                          MakeEnumChecker(COND_EVENT_ELEVATION,
                                          "Elevation",
                                          COND_EVENT_T1,
                                          "CondEventT1",
                                          COND_EVENT_D1,
                                          "CondEventD1",
                                          HYBRID_A3_NTN,
                                          "HybridA3Ntn"))
            .AddAttribute("MinServingElevationDeg",
                          "Elevation threshold [deg] below which serving satellite triggers CHO.",
                          DoubleValue(20.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_minServingElevDeg),
                          MakeDoubleChecker<double>(-10.0, 90.0))
            .AddAttribute("MinTargetElevationDeg",
                          "Minimum elevation [deg] required on candidate target satellite.",
                          DoubleValue(25.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_minTargetElevDeg),
                          MakeDoubleChecker<double>(0.0, 90.0))
            .AddAttribute("ElevationHysteresisDeg",
                          "Elevation advantage [deg] candidate must hold over serving satellite.",
                          DoubleValue(3.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_elevHysteresisDeg),
                          MakeDoubleChecker<double>(0.0, 45.0))
            .AddAttribute("T1LeadTime",
                          "CondEventT1 execution lead time prior to serving cell tService stop.",
                          TimeValue(MilliSeconds(200)),
                          MakeTimeAccessor(&NrNtnChoAlgorithm::m_t1LeadTime),
                          MakeTimeChecker())
            .AddAttribute("D1ServingThresholdM",
                          "CondEventD1 leave distance [m] from serving reference location.",
                          DoubleValue(250000.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_d1ServingMaxM),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("D1TargetThresholdM",
                          "CondEventD1 enter distance [m] to target reference location.",
                          DoubleValue(220000.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_d1TargetMaxM),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("A3HysteresisDb",
                          "RSRP hysteresis [dB] for HybridA3Ntn mode.",
                          DoubleValue(2.0),
                          MakeDoubleAccessor(&NrNtnChoAlgorithm::m_a3HysteresisDb),
                          MakeDoubleChecker<double>(0.0));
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
    if (m_handoverManagementSapUser && m_triggerMode == HYBRID_A3_NTN)
    {
        NrRrcSap::ReportConfigEutra reportConfig;
        reportConfig.eventId = NrRrcSap::ReportConfigEutra::EVENT_A3;
        reportConfig.a3Offset = 0;
        reportConfig.hysteresis = static_cast<uint8_t>(std::round(m_a3HysteresisDb * 2.0));
        reportConfig.timeToTrigger = 40;
        reportConfig.reportOnLeave = false;
        reportConfig.triggerQuantity = NrRrcSap::ReportConfigEutra::RSRP;
        reportConfig.reportInterval = NrRrcSap::ReportConfigEutra::MS240;
        m_handoverManagementSapUser->AddUeMeasReportConfigForHandover(reportConfig);
    }
    NrHandoverAlgorithm::DoInitialize();
}

void
NrNtnChoAlgorithm::DoDispose()
{
    StopEvaluation();
    delete m_handoverManagementSapProvider;
    m_handoverManagementSapProvider = nullptr;
    m_neighborCells.clear();
    m_ueMobilities.clear();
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
    m_servingCell = ctx;
}

void
NrNtnChoAlgorithm::RegisterNeighborCell(const CellNtnContext& ctx)
{
    m_neighborCells[ctx.cellId] = ctx;
}

void
NrNtnChoAlgorithm::RegisterUeMobility(uint16_t rnti, Ptr<const MobilityModel> ueMob)
{
    m_ueMobilities[rnti] = ueMob;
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

bool
NrNtnChoAlgorithm::EvaluateUeCho(uint16_t rnti, uint16_t& chosenTargetCellId) const
{
    if (m_triggeredRntis.contains(rnti) || m_neighborCells.empty())
    {
        return false;
    }
    auto ueIt = m_ueMobilities.find(rnti);
    if (ueIt == m_ueMobilities.end() || !ueIt->second)
    {
        return false;
    }
    const Vector uePos = aerospace::GetEcefPosition(ueIt->second);
    const Time now = Simulator::Now();

    switch (m_triggerMode)
    {
    case COND_EVENT_T1: {
        if (m_servingCell.tServiceStop <= Time(0))
        {
            return false;
        }
        if (now + m_t1LeadTime < m_servingCell.tServiceStop)
        {
            return false;
        }
        // Select candidate neighbor with highest elevation (or longest remaining tService)
        double bestScore = -1e9;
        uint16_t bestCell = 0;
        for (const auto& [cid, nCtx] : m_neighborCells)
        {
            double score = 0.0;
            if (nCtx.satMob)
            {
                score = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
                    uePos,
                    aerospace::GetEcefPosition(nCtx.satMob));
            }
            if (score > bestScore)
            {
                bestScore = score;
                bestCell = cid;
            }
        }
        if (bestCell != 0)
        {
            chosenTargetCellId = bestCell;
            return true;
        }
        return false;
    }

    case COND_EVENT_D1: {
        const double dServ = CalculateDistance(uePos, m_servingCell.referenceLocationEcef);
        if (dServ <= m_d1ServingMaxM)
        {
            return false;
        }
        double bestDist = m_d1TargetMaxM;
        uint16_t bestCell = 0;
        for (const auto& [cid, nCtx] : m_neighborCells)
        {
            const double dTarget = CalculateDistance(uePos, nCtx.referenceLocationEcef);
            if (dTarget < bestDist)
            {
                bestDist = dTarget;
                bestCell = cid;
            }
        }
        if (bestCell != 0)
        {
            chosenTargetCellId = bestCell;
            return true;
        }
        return false;
    }

    case COND_EVENT_ELEVATION:
    case HYBRID_A3_NTN: {
        if (!m_servingCell.satMob)
        {
            return false;
        }
        const double servElev = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
            uePos,
            aerospace::GetEcefPosition(m_servingCell.satMob));
        if (servElev >= m_minServingElevDeg)
        {
            return false;
        }
        double bestElev = std::max(m_minTargetElevDeg, servElev + m_elevHysteresisDeg);
        uint16_t bestCell = 0;
        for (const auto& [cid, nCtx] : m_neighborCells)
        {
            if (!nCtx.satMob)
            {
                continue;
            }
            const double candElev = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
                uePos,
                aerospace::GetEcefPosition(nCtx.satMob));
            if (candElev > bestElev)
            {
                bestElev = candElev;
                bestCell = cid;
            }
        }
        if (bestCell != 0)
        {
            chosenTargetCellId = bestCell;
            return true;
        }
        return false;
    }
    }
    return false;
}

void
NrNtnChoAlgorithm::EvaluateAllUes()
{
    if (!m_handoverManagementSapUser)
    {
        return;
    }
    for (const auto& [rnti, ueMob] : m_ueMobilities)
    {
        uint16_t targetCellId = 0;
        if (EvaluateUeCho(rnti, targetCellId))
        {
            m_triggeredRntis.insert(rnti);
            m_triggeredTargetByRnti[rnti] = targetCellId;
            ++m_hoTriggeredCount;
            NS_LOG_INFO("NTN CHO triggered for RNTI " << rnti << " -> target cellId "
                                                      << targetCellId << " at "
                                                      << Simulator::Now());
            m_handoverManagementSapUser->TriggerHandover(rnti, targetCellId);
        }
    }
}

void
NrNtnChoAlgorithm::DoReportUeMeas(uint16_t rnti, NrRrcSap::MeasResults measResults)
{
    if (m_triggeredRntis.contains(rnti) || !m_handoverManagementSapUser)
    {
        return;
    }
    if (m_triggerMode == HYBRID_A3_NTN && measResults.haveMeasResultNeighCells)
    {
        uint16_t bestCell = 0;
        uint8_t bestRsrp = measResults.measResultPCell.rsrpResult;
        for (const auto& neigh : measResults.measResultListEutra)
        {
            if (neigh.haveRsrpResult && neigh.rsrpResult > bestRsrp)
            {
                bestRsrp = neigh.rsrpResult;
                bestCell = neigh.physCellId;
            }
        }
        if (bestCell != 0)
        {
            // Verify target satellite is geometrically visible if registered
            bool visible = true;
            auto nIt = m_neighborCells.find(bestCell);
            auto uIt = m_ueMobilities.find(rnti);
            if (nIt != m_neighborCells.end() && nIt->second.satMob &&
                uIt != m_ueMobilities.end() && uIt->second)
            {
                const double el = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(
                    aerospace::GetEcefPosition(uIt->second),
                    aerospace::GetEcefPosition(nIt->second.satMob));
                visible = (el >= m_minTargetElevDeg);
            }
            if (visible)
            {
                m_triggeredRntis.insert(rnti);
                m_triggeredTargetByRnti[rnti] = bestCell;
                ++m_hoTriggeredCount;
                m_handoverManagementSapUser->TriggerHandover(rnti, bestCell);
                return;
            }
        }
    }

    uint16_t targetCellId = 0;
    if (EvaluateUeCho(rnti, targetCellId))
    {
        m_triggeredRntis.insert(rnti);
        m_triggeredTargetByRnti[rnti] = targetCellId;
        ++m_hoTriggeredCount;
        m_handoverManagementSapUser->TriggerHandover(rnti, targetCellId);
    }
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
