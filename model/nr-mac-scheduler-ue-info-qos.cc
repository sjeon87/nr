// Copyright (c) 2022 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-mac-scheduler-ue-info-qos.h"

#include "ns3/log.h"

#include <limits>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrMacSchedulerUeInfoQos");

void
NrMacSchedulerUeInfoQos::UpdateDlQosMetric(const NrMacSchedulerNs3::FTResources& totAssigned,
                                           double timeWindow)
{
    NS_LOG_FUNCTION(this);

    NrMacSchedulerUeInfo::UpdateDlMetric();
    m_currTputDl =
        (totAssigned.m_sym > 0) ? (static_cast<double>(m_dlTbSize) / totAssigned.m_sym) : 0.0;
    m_avgTputDl = ((1.0 - (1.0 / static_cast<double>(timeWindow))) * m_lastAvgTputDl) +
                  ((1.0 / timeWindow) * m_currTputDl);

    NS_LOG_DEBUG("Update DL QoS Metric for UE "
                 << m_rnti << " DL TBS: " << m_dlTbSize << " Updated currTputDl " << m_currTputDl
                 << " avgTputDl " << m_avgTputDl << " over n. of syms: " << +totAssigned.m_sym
                 << ", last Avg TH Dl " << m_lastAvgTputDl << " total sym assigned "
                 << static_cast<uint32_t>(totAssigned.m_sym)
                 << " updated DL metric: " << m_potentialTputDl / std::max(1E-9, m_avgTputDl));
}

void
NrMacSchedulerUeInfoQos::UpdateUlQosMetric(const NrMacSchedulerNs3::FTResources& totAssigned,
                                           double timeWindow)
{
    NS_LOG_FUNCTION(this);

    NrMacSchedulerUeInfo::UpdateUlMetric();

    m_currTputUl =
        (totAssigned.m_sym > 0) ? (static_cast<double>(m_ulTbSize) / totAssigned.m_sym) : 0.0;
    m_avgTputUl = ((1.0 - (1.0 / static_cast<double>(timeWindow))) * m_lastAvgTputUl) +
                  ((1.0 / timeWindow) * m_currTputUl);

    NS_LOG_DEBUG("Update UL QoS Metric for UE "
                 << m_rnti << " UL TBS: " << m_ulTbSize << " Updated currTputUl " << m_currTputUl
                 << " avgTputUl " << m_avgTputUl << " over n. of syms: " << +totAssigned.m_sym
                 << ", last Avg TH Ul " << m_lastAvgTputUl << " total sym assigned "
                 << static_cast<uint32_t>(totAssigned.m_sym)
                 << " updated UL metric: " << m_potentialTputUl / std::max(1E-9, m_avgTputUl));
}

void
NrMacSchedulerUeInfoQos::CalculatePotentialTPutDl(
    const NrMacSchedulerNs3::FTResources& assignableInIteration)
{
    NS_LOG_FUNCTION(this);

    if (assignableInIteration.m_sym == 0)
    {
        m_potentialTputDl = 0.0;
        return;
    }

    uint32_t rbsAssignable = assignableInIteration.m_rbg * GetNumRbPerRbg();
    uint32_t payloadSize = m_dlAmc->GetPayloadSize(GetDlMcs(), m_dlRank, rbsAssignable);
    if (payloadSize > 0)
    {
        m_potentialTputDl = static_cast<double>(payloadSize) / assignableInIteration.m_sym;
    }
    else if (rbsAssignable > 0)
    {
        // Avoid integer byte flooring collapsing small low-MCS allocations (e.g., MCS 0
        // with <= 3 PRBs) to 0 bytes/symbol.
        constexpr uint32_t kSmallAllocScale = 120;
        const uint32_t scaledRbs =
            (rbsAssignable <= std::numeric_limits<uint32_t>::max() / kSmallAllocScale)
                ? (rbsAssignable * kSmallAllocScale)
                : std::numeric_limits<uint32_t>::max();
        const uint32_t scaledPayload = m_dlAmc->GetPayloadSize(GetDlMcs(), m_dlRank, scaledRbs);
        m_potentialTputDl = static_cast<double>(scaledPayload) /
                            (static_cast<double>(kSmallAllocScale) * assignableInIteration.m_sym);
    }
    else
    {
        m_potentialTputDl = 0.0;
    }

    NS_LOG_INFO("UE " << m_rnti << " potentialTputDl " << m_potentialTputDl << " lastAvgThDl "
                      << m_lastAvgTputDl << " DL PF metric (partial part of QoS metric): "
                      << m_potentialTputDl / std::max(1E-9, m_avgTputDl));
}

void
NrMacSchedulerUeInfoQos::CalculatePotentialTPutUl(
    const NrMacSchedulerNs3::FTResources& assignableInIteration)
{
    NS_LOG_FUNCTION(this);

    if (assignableInIteration.m_sym == 0)
    {
        m_potentialTputUl = 0.0;
        return;
    }

    uint32_t rbsAssignable = assignableInIteration.m_rbg * GetNumRbPerRbg();
    uint32_t payloadSize = m_ulAmc->GetPayloadSize(m_ulMcs, m_ulRank, rbsAssignable);
    if (payloadSize > 0)
    {
        m_potentialTputUl = static_cast<double>(payloadSize) / assignableInIteration.m_sym;
    }
    else if (rbsAssignable > 0)
    {
        constexpr uint32_t kSmallAllocScale = 120;
        const uint32_t scaledRbs =
            (rbsAssignable <= std::numeric_limits<uint32_t>::max() / kSmallAllocScale)
                ? (rbsAssignable * kSmallAllocScale)
                : std::numeric_limits<uint32_t>::max();
        const uint32_t scaledPayload = m_ulAmc->GetPayloadSize(m_ulMcs, m_ulRank, scaledRbs);
        m_potentialTputUl = static_cast<double>(scaledPayload) /
                            (static_cast<double>(kSmallAllocScale) * assignableInIteration.m_sym);
    }
    else
    {
        m_potentialTputUl = 0.0;
    }

    NS_LOG_INFO("UE " << m_rnti << " potentialTputUl " << m_potentialTputUl << " lastAvgThUl "
                      << m_lastAvgTputUl << " UL PF metric (partial part of QoS metric): "
                      << m_potentialTputUl / std::max(1E-9, m_avgTputUl));
}

} // namespace ns3
