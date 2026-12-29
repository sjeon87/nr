// Copyright (c) 2023 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-mac-scheduler-lc-qos.h"

#include "nr-phy-mac-common.h"

#include "ns3/log.h"

#include <algorithm>
#include <cstdint>
#include <map>
#include <utility>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrMacSchedulerLcQos");
NS_OBJECT_ENSURE_REGISTERED(NrMacSchedulerLcQos);

NrMacSchedulerLcQos::NrMacSchedulerLcQos()
    : NrMacSchedulerLcAlgorithm()
{
    NS_LOG_FUNCTION(this);
}

NrMacSchedulerLcQos::~NrMacSchedulerLcQos()
{
}

TypeId
NrMacSchedulerLcQos::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrMacSchedulerLcQos")
                            .SetParent<NrMacSchedulerLcAlgorithm>()
                            .AddConstructor<NrMacSchedulerLcQos>();
    return tid;
}

std::vector<NrMacSchedulerLcAlgorithm::Assignation>
NrMacSchedulerLcQos::DoAssignBytesToDlLC(const std::unordered_map<uint8_t, LCGPtr>& ueLCG,
                                         uint32_t tbs,
                                         Time slotPeriod) const
{
    NS_LOG_FUNCTION(this);

    std::vector<NrMacSchedulerLcAlgorithm::Assignation> ret;

    NS_LOG_INFO("To distribute: " << tbs << " bytes over " << ueLCG.size() << " LCG"
                                  << " in Qos manner");

    if (tbs == 0)
    {
        return ret;
    }

    const double slotSeconds = std::max(0.0, slotPeriod.GetSeconds());
    auto gbrBytesForSlot = [slotSeconds](uint64_t gbrBitrateDl) -> uint32_t {
        const double bytesPerSlot = slotSeconds * (static_cast<double>(gbrBitrateDl) / 8.0);
        if (bytesPerSlot >= static_cast<double>(UINT32_MAX))
        {
            return UINT32_MAX;
        }
        return static_cast<uint32_t>(bytesPerSlot);
    };

    uint32_t bytesLeftToBeAssigned = tbs;
    uint64_t sumErabGuaranteedBytesPerSlot = 0;

    std::vector<std::pair<uint8_t, uint8_t>> gbrActiveLCs;
    std::vector<std::pair<uint8_t, uint8_t>> restActiveLCs;
    std::map<std::pair<uint8_t, uint8_t>, uint32_t> assignedBytesByLc;

    for (const auto& [lcgId, lcgPtr] : ueLCG)
    {
        std::vector<uint8_t> ueActiveLCs = lcgPtr->GetActiveLCIds();
        for (const auto lcId : ueActiveLCs)
        {
            // Control LCs (SRB0/SRB1) are handled by AssignControlBytes() prior to data LCs.
            if (lcId == 0 || lcId == 1)
            {
                continue;
            }
            const auto& lc = lcgPtr->GetLC(lcId);
            if ((lc->m_resourceType == nr::LogicalChannelConfigListElement_s::QBT_DGBR ||
                 lc->m_resourceType == nr::LogicalChannelConfigListElement_s::QBT_GBR) &&
                lc->m_eRabGuaranteedBitrateDl != UINT64_MAX)
            {
                gbrActiveLCs.emplace_back(lcgId, lcId);
                sumErabGuaranteedBytesPerSlot +=
                    std::min(gbrBytesForSlot(lc->m_eRabGuaranteedBitrateDl), lc->GetTotalSize());
            }
            restActiveLCs.emplace_back(lcgId, lcId);
        }
    }

    std::sort(gbrActiveLCs.begin(), gbrActiveLCs.end());
    std::sort(restActiveLCs.begin(), restActiveLCs.end());

    if (gbrActiveLCs.size() > 1 && sumErabGuaranteedBytesPerSlot > tbs)
    {
        const uint32_t bytesPerLcGbr =
            bytesLeftToBeAssigned / static_cast<uint32_t>(gbrActiveLCs.size());
        for (const auto& lcKey : gbrActiveLCs)
        {
            assignedBytesByLc[lcKey] += bytesPerLcGbr;
        }
        bytesLeftToBeAssigned = 0;
    }
    else if (!gbrActiveLCs.empty())
    {
        for (const auto& lcKey : gbrActiveLCs)
        {
            const auto& lc = ueLCG.at(lcKey.first)->GetLC(lcKey.second);
            NS_ASSERT_MSG(lc->m_eRabGuaranteedBitrateDl != UINT64_MAX,
                          "LC is not guaranteed bit rate!");

            const uint32_t bytes =
                std::min(gbrBytesForSlot(lc->m_eRabGuaranteedBitrateDl), lc->GetTotalSize());
            const uint32_t bytesAssigned = std::min(bytes, bytesLeftToBeAssigned);

            assignedBytesByLc[lcKey] += bytesAssigned;

            NS_ASSERT(bytesLeftToBeAssigned >= bytesAssigned);
            bytesLeftToBeAssigned -= bytesAssigned;
        }
    }

    if (!restActiveLCs.empty() && bytesLeftToBeAssigned > 0)
    {
        const uint32_t bytesPerLc =
            bytesLeftToBeAssigned / static_cast<uint32_t>(restActiveLCs.size());
        for (const auto& lcKey : restActiveLCs)
        {
            assignedBytesByLc[lcKey] += bytesPerLc;
        }
    }

    for (const auto& [lcKey, assignedBytes] : assignedBytesByLc)
    {
        if (assignedBytes > 0)
        {
            NS_LOG_DEBUG("LCG : " << +lcKey.first << " LC : " << +lcKey.second
                                  << " bytes: " << assignedBytes);
            ret.emplace_back(lcKey.first, lcKey.second, assignedBytes);
        }
    }

    return ret;
}

std::vector<NrMacSchedulerLcAlgorithm::Assignation>
NrMacSchedulerLcQos::DoAssignBytesToUlLC(const std::unordered_map<uint8_t, LCGPtr>& ueLCG,
                                         uint32_t tbs) const
{
    NS_LOG_FUNCTION(this);

    std::vector<NrMacSchedulerLcAlgorithm::Assignation> ret;

    if (tbs == 0)
    {
        return ret;
    }

    std::vector<std::pair<uint8_t, uint8_t>> activeLcs;
    for (const auto& [lcgId, lcgPtr] : ueLCG)
    {
        std::vector<uint8_t> lcs = lcgPtr->GetLCId();
        for (const auto& lcId : lcs)
        {
            // Control LCs (SRB0/SRB1) are handled by AssignControlBytes() prior to data LCs.
            if (lcId == 0 || lcId == 1)
            {
                continue;
            }
            if (lcgPtr->GetTotalSizeOfLC(lcId) > 0)
            {
                activeLcs.emplace_back(lcgId, lcId);
            }
        }
    }

    if (activeLcs.empty())
    {
        return ret;
    }

    std::sort(activeLcs.begin(), activeLcs.end());

    const uint32_t amountPerLC = tbs / static_cast<uint32_t>(activeLcs.size());
    NS_LOG_INFO("Total LC: " << activeLcs.size() << " each one will receive " << amountPerLC
                             << " bytes");

    for (const auto& [lcgId, lcId] : activeLcs)
    {
        NS_LOG_INFO("Assigned to LCID " << static_cast<uint32_t>(lcId) << " inside LCG "
                                        << static_cast<uint32_t>(lcgId) << " an amount of "
                                        << amountPerLC << " B");
        ret.emplace_back(lcgId, lcId, amountPerLC);
    }

    return ret;
}

} // namespace ns3
