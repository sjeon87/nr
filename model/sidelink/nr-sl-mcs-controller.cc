// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-mcs-controller.h"

#include "nr-sl-bwp-lookup.h"
#include "nr-sl-spectrum-phy.h"
#include "nr-sl-ue-mac-scheduler-default.h"
#include "nr-sl-ue-mac.h"
#include "nr-sl-ue-phy.h"

#include "ns3/log.h"
#include "ns3/node-list.h"
#include "ns3/node.h"
#include "ns3/nr-mcs-tables.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/object.h"
#include "ns3/pointer.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlMcsController");

NS_OBJECT_ENSURE_REGISTERED(NrSlMcsController);

TypeId
NrSlMcsController::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrSlMcsController")
            .SetParent<Object>()
            .SetGroupName("nr")
            .AddTraceSource("GrantSelection",
                            "Report on the outcome of a GetGrantParams() call",
                            MakeTraceSourceAccessor(&NrSlMcsController::m_grantSelectionTrace),
                            "ns3::NrSlMcsController::GrantSelectionCallback")
            .AddTraceSource("McsConfirmation",
                            "Report on the outcome of a ConfirmGrantMcs() call",
                            MakeTraceSourceAccessor(&NrSlMcsController::m_mcsConfirmationTrace),
                            "ns3::NrSlMcsController::McsConfirmationCallback");
    return tid;
}

NrSlMcsController::NrSlMcsController()
{
    NS_LOG_FUNCTION(this);
}

void
NrSlMcsController::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_mac = nullptr;
    m_scheduler = nullptr;
    Object::DoDispose();
}

int64_t
NrSlMcsController::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    return 0;
}

void
NrSlMcsController::SetNrSlUeMac(Ptr<NrSlUeMac> mac)
{
    NS_LOG_FUNCTION(this << mac);
    m_mac = mac;
}

void
NrSlMcsController::SetNrSlUeMacScheduler(Ptr<NrSlUeMacSchedulerDefault> scheduler)
{
    NS_LOG_FUNCTION(this << scheduler);
    m_scheduler = scheduler;
    DoSetNrSlUeMacScheduler(scheduler);
}

void
NrSlMcsController::SetNumerology(uint16_t numerology)
{
    NS_LOG_FUNCTION(this << numerology);
    m_numerology = numerology;
}

GrantParams
NrSlMcsController::GetGrantParams(uint32_t dstL2Id,
                                  SidelinkInfo::CastType castType,
                                  uint32_t numRbs,
                                  uint32_t tbSize)
{
    NS_LOG_FUNCTION(this << dstL2Id << numRbs << tbSize);
    if (!m_numerology.has_value())
    {
        NS_ASSERT_MSG(m_mac, "NrSlUeMac not set; call SetNumerology() or SetNrSlUeMac() first");
        m_numerology = m_mac->GetNumerology();
        NS_LOG_DEBUG("Numerology set to " << m_numerology.value());
    }
    auto params = DoGetGrantParams(dstL2Id, castType, numRbs, tbSize);
    if (params.mcs.has_value())
    {
        NS_LOG_INFO("MCS " << +params.mcs.value() << " selected for dstL2Id " << dstL2Id << " at "
                           << numRbs << " RBs");
    }
    else
    {
        NS_LOG_INFO("No MCS value for dstL2Id " << dstL2Id << " at " << numRbs << " RBs");
    }
    m_grantSelectionTrace(params, dstL2Id, castType, numRbs, tbSize);
    return params;
}

McsSelection
NrSlMcsController::ConfirmGrantMcs(uint32_t dstL2Id,
                                   SidelinkInfo::CastType castType,
                                   uint32_t numRbs,
                                   uint8_t numTx)
{
    NS_LOG_FUNCTION(this << dstL2Id << numRbs << +numTx);
    if (!m_numerology.has_value())
    {
        NS_ASSERT_MSG(m_mac, "NrSlUeMac not set; call SetNumerology() or SetNrSlUeMac() first");
        m_numerology = m_mac->GetNumerology();
        NS_LOG_DEBUG("Numerology set to " << m_numerology.value());
    }
    auto selection = DoConfirmGrantMcs(dstL2Id, castType, numRbs, numTx);
    if (selection.mcs.has_value())
    {
        NS_LOG_INFO("MCS " << +selection.mcs.value() << " confirmed for dstL2Id " << dstL2Id
                           << " at " << numRbs << " RBs, numTx " << +numTx);
    }
    else
    {
        NS_LOG_INFO("No MCS value for dstL2Id " << dstL2Id << " at " << numRbs << " RBs, numTx "
                                                << +numTx);
    }
    m_mcsConfirmationTrace(selection, dstL2Id, castType, numRbs, numTx);
    return selection;
}

std::optional<uint16_t>
NrSlMcsController::GetMinSubchannels(uint32_t dstL2Id, uint32_t tbSize)
{
    NS_LOG_FUNCTION(this << dstL2Id << tbSize);
    if (!m_numerology.has_value())
    {
        NS_ASSERT_MSG(m_mac, "NrSlUeMac not set; call SetNumerology() or SetNrSlUeMac() first");
        m_numerology = m_mac->GetNumerology();
        NS_LOG_DEBUG("Numerology set to " << m_numerology.value());
    }
    return DoGetMinSubchannels(dstL2Id, tbSize);
}

std::optional<uint16_t>
NrSlMcsController::DoGetMinSubchannels(uint32_t dstL2Id, uint32_t tbSize)
{
    NS_LOG_FUNCTION(this << dstL2Id << tbSize);
    return std::nullopt;
}

bool
NrSlMcsController::HasGetMinSubchannels() const
{
    return false;
}

void
NrSlMcsController::Flush(uint32_t dstL2Id)
{
    NS_LOG_FUNCTION(this << dstL2Id);
}

void
NrSlMcsController::DoSetNrSlUeMacScheduler(Ptr<NrSlUeMacSchedulerDefault> scheduler)
{
    NS_LOG_FUNCTION(this << scheduler);
    ; // Default no-op
}

NrSlCommResourcePool::SlotInfo
NrSlMcsController::CreateSlotInfo() const
{
    const auto pool = m_mac->GetTxPool();
    const auto bwpId = m_mac->GetBwpId();
    const auto poolId = m_mac->GetSlActivePoolId();
    bool hasPsfch = m_mac->GetPsfchPeriod() > 0;
    return NrSlCommResourcePool::SlotInfo{pool->GetNumSlPscchRbs(bwpId, poolId),
                                          pool->GetPscchSymStart(bwpId, poolId),
                                          pool->GetPscchSymLength(bwpId, poolId),
                                          pool->GetPsschSymStart(bwpId, poolId),
                                          pool->GetPsschSymLength(bwpId, poolId, hasPsfch),
                                          hasPsfch,
                                          pool->GetSlSubChSize(bwpId, poolId),
                                          pool->GetMaxNumPerReserve(bwpId, poolId),
                                          0,
                                          0};
}

uint16_t
NrSlMcsController::NumSubchannels(uint32_t numRbs, uint16_t subChSize)
{
    auto lSubch = static_cast<uint16_t>(numRbs / subChSize);
    NS_ASSERT_MSG(lSubch > 0, "Allocation width " << numRbs << " RBs is below one subchannel");
    return lSubch;
}

McsSelection
NrSlMcsController::HighestSafeMcsAtWidth(double snrDb,
                                         uint16_t lSubch,
                                         uint8_t numAttempts,
                                         const NrSlCommResourcePool::SlotInfo& slotInfo,
                                         Ptr<const NrSlErrorModel> errorModel,
                                         double targetBler) const
{
    NS_LOG_FUNCTION(this << snrDb << lSubch << numAttempts << targetBler);
    constexpr uint8_t MCS_TABLE = 1;
    auto pool = m_mac->GetTxPool();
    uint32_t candidateRbs = static_cast<uint32_t>(lSubch) * slotInfo.slSubchannelSize;
    uint8_t maxMcs = NrMcsTables::GetMaxMcs(MCS_TABLE);
    static const std::vector<uint8_t> rvSeq{0, 2, 3, 1};
    McsSelection best;
    for (uint8_t mcs = 0; mcs <= maxMcs; mcs++)
    {
        uint32_t deliverableTbSize = pool->GetTransportBlockSize(slotInfo, mcs, lSubch, MCS_TABLE);
        // Each conditional TBLER is conditioned on all prior attempts having
        // failed, so the running product telescopes to the joint probability
        // that every attempt fails to decode.
        double effBler = 1.0;
        NrErrorModel::NrErrorModelHistory history;
        for (uint8_t i = 0; i < numAttempts; i++)
        {
            uint8_t rvK = rvSeq[i % rvSeq.size()];
            double conditionalTbler =
                errorModel->GetTbler(mcs,
                                     static_cast<uint8_t>(m_numerology.value()),
                                     rvK,
                                     snrDb,
                                     deliverableTbSize,
                                     candidateRbs,
                                     history);
            effBler *= conditionalTbler;
            history.emplace_back(Create<NrSlErrorModelOutput>(conditionalTbler, snrDb, rvK));
        }
        NS_LOG_DEBUG("MCS " << +mcs << ": " << lSubch << " subCh, " << candidateRbs << " RBs, TB "
                            << deliverableTbSize << " B, SNR " << snrDb << " dB, effBler "
                            << effBler);
        if (effBler <= targetBler)
        {
            best.mcs = mcs;
            best.feasibleTbSize = deliverableTbSize;
        }
    }
    return best;
}

std::vector<std::pair<Ptr<Node>, Ptr<NrSlSpectrumPhy>>>
NrSlMcsController::GetNrSlSpectrumPhys() const
{
    NS_ASSERT_MSG(m_scheduler, "The scheduler must be set first");
    const double slCenterFrequency = m_scheduler->GetMac()->GetSlCenterFrequency();
    std::vector<std::pair<Ptr<Node>, Ptr<NrSlSpectrumPhy>>> phys;
    for (auto i = NodeList::Begin(); i != NodeList::End(); i++)
    {
        Ptr<Node> node = *i;
        for (uint32_t j = 0; j < node->GetNDevices(); j++)
        {
            Ptr<NrUeNetDevice> ueDevice = node->GetDevice(j)->GetObject<NrUeNetDevice>();
            if (!ueDevice)
            {
                continue;
            }
            auto uePhy = NrSlBwpLookup::GetNrSlUePhy(ueDevice, slCenterFrequency);
            if (!uePhy)
            {
                continue;
            }
            auto ueSpectrumPhy = uePhy->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
            NS_ASSERT(ueSpectrumPhy);
            phys.emplace_back(node, ueSpectrumPhy);
        }
    }
    return phys;
}

} // namespace ns3
