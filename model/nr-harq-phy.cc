// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-harq-phy.h"

#include "ns3/assert.h"
#include "ns3/log.h"

NS_LOG_COMPONENT_DEFINE("NrHarqPhy");

namespace ns3
{

NrHarqPhy::~NrHarqPhy()
{
    NS_LOG_FUNCTION(this);
    ClearAllHarqBuffers();
}

const NrErrorModel::NrErrorModelHistory&
NrHarqPhy::GetHarqProcessInfoDl(uint16_t rnti, uint8_t harqProcId)
{
    NS_LOG_FUNCTION(this);
    return GetHarqProcessInfo(&m_dlHistory, rnti, harqProcId);
}

const NrErrorModel::NrErrorModelHistory&
NrHarqPhy::GetHarqProcessInfoUl(uint16_t rnti, uint8_t harqProcId)
{
    NS_LOG_FUNCTION(this);
    return GetHarqProcessInfo(&m_ulHistory, rnti, harqProcId);
}

void
NrHarqPhy::UpdateDlHarqProcessStatus(uint16_t rnti,
                                     uint8_t harqProcId,
                                     const Ptr<NrErrorModelOutput>& output)
{
    NS_LOG_FUNCTION(this);
    UpdateHarqProcessStatus(&m_dlHistory, rnti, harqProcId, output);
}

void
NrHarqPhy::ResetDlHarqProcessStatus(uint16_t rnti, uint8_t id)
{
    NS_LOG_FUNCTION(this);
    ResetHarqProcessStatus(&m_dlHistory, rnti, id);
}

void
NrHarqPhy::UpdateUlHarqProcessStatus(uint16_t rnti,
                                     uint8_t harqProcId,
                                     const Ptr<NrErrorModelOutput>& output)
{
    NS_LOG_FUNCTION(this);
    UpdateHarqProcessStatus(&m_ulHistory, rnti, harqProcId, output);
}

void
NrHarqPhy::ResetUlHarqProcessStatus(uint16_t rnti, uint8_t id)
{
    NS_LOG_FUNCTION(this);
    ResetHarqProcessStatus(&m_ulHistory, rnti, id);
}

void
NrHarqPhy::IndicateHarqProcessDecoded(bool dl, uint16_t rnti, uint8_t harqProcId)
{
    NS_LOG_FUNCTION(this << dl << rnti << +harqProcId);
    auto& decodedMap = dl ? m_dlDecoded : m_ulDecoded;
    decodedMap[rnti].insert(harqProcId);
}

void
NrHarqPhy::ResetHarqProcessDecoded(bool dl, uint16_t rnti, uint8_t harqProcId)
{
    NS_LOG_FUNCTION(this << dl << rnti << +harqProcId);
    auto& decodedMap = dl ? m_dlDecoded : m_ulDecoded;
    if (auto it = decodedMap.find(rnti); it != decodedMap.end())
    {
        it->second.erase(harqProcId);
    }
}

bool
NrHarqPhy::IsHarqProcessDecoded(bool dl, uint16_t rnti, uint8_t harqProcId) const
{
    NS_LOG_FUNCTION(this << dl << rnti << +harqProcId);
    const auto& decodedMap = dl ? m_dlDecoded : m_ulDecoded;
    auto it = decodedMap.find(rnti);
    return it != decodedMap.end() && it->second.find(harqProcId) != it->second.end();
}

bool
NrHarqPhy::IsNdiToggled(bool dl, uint16_t rnti, uint8_t harqProcId, uint8_t ndiToggle) const
{
    NS_LOG_FUNCTION(this << dl << rnti << +harqProcId << +ndiToggle);
    const auto& lastNdiMap = dl ? m_dlLastNdi : m_ulLastNdi;
    auto rntiIt = lastNdiMap.find(rnti);
    if (rntiIt == lastNdiMap.end())
    {
        return true;
    }
    auto procIt = rntiIt->second.find(harqProcId);
    if (procIt == rntiIt->second.end())
    {
        return true;
    }
    return procIt->second != static_cast<uint8_t>(ndiToggle & 1u);
}

void
NrHarqPhy::UpdateHarqProcessNdi(bool dl, uint16_t rnti, uint8_t harqProcId, uint8_t ndiToggle)
{
    NS_LOG_FUNCTION(this << dl << rnti << +harqProcId << +ndiToggle);
    auto& lastNdiMap = dl ? m_dlLastNdi : m_ulLastNdi;
    lastNdiMap[rnti][harqProcId] = static_cast<uint8_t>(ndiToggle & 1u);
}

void
NrHarqPhy::ResetHarqProcessNdi(bool dl, uint16_t rnti, uint8_t harqProcId)
{
    NS_LOG_FUNCTION(this << dl << rnti << +harqProcId);
    auto& lastNdiMap = dl ? m_dlLastNdi : m_ulLastNdi;
    if (auto it = lastNdiMap.find(rnti); it != lastNdiMap.end())
    {
        it->second.erase(harqProcId);
    }
}

bool
NrHarqPhy::IsNewTransmission(bool dl,
                             uint16_t rnti,
                             uint8_t harqProcId,
                             bool hasNdiToggle,
                             uint8_t ndiToggle,
                             uint8_t legacyNdi) const
{
    NS_LOG_FUNCTION(this << dl << rnti << +harqProcId << hasNdiToggle << +ndiToggle << +legacyNdi);
    if (hasNdiToggle)
    {
        return IsNdiToggled(dl, rnti, harqProcId, ndiToggle);
    }
    return legacyNdi == 1;
}

void
NrHarqPhy::ResetHarqProcessForNewTx(bool dl,
                                    uint16_t rnti,
                                    uint8_t harqProcId,
                                    bool hasNdiToggle,
                                    uint8_t ndiToggle)
{
    NS_LOG_FUNCTION(this << dl << rnti << +harqProcId << hasNdiToggle << +ndiToggle);
    if (dl)
    {
        ResetDlHarqProcessStatus(rnti, harqProcId);
    }
    else
    {
        ResetUlHarqProcessStatus(rnti, harqProcId);
    }
    ResetHarqProcessDecoded(dl, rnti, harqProcId);
    if (hasNdiToggle)
    {
        UpdateHarqProcessNdi(dl, rnti, harqProcId, ndiToggle);
    }
    else
    {
        ResetHarqProcessNdi(dl, rnti, harqProcId);
    }
}

void
NrHarqPhy::ClearAllHarqBuffers()
{
    NS_LOG_FUNCTION(this);
    m_dlHistory.clear();
    m_ulHistory.clear();
    m_dlDecoded.clear();
    m_ulDecoded.clear();
    m_dlLastNdi.clear();
    m_ulLastNdi.clear();
}

void
NrHarqPhy::ClearHarqBuffersForRnti(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    ClearDlHarqBuffer(rnti);
    ClearUlHarqBuffer(rnti);
}

void
NrHarqPhy::ClearDlHarqBuffer(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_dlHistory.erase(rnti);
    m_dlDecoded.erase(rnti);
    m_dlLastNdi.erase(rnti);
}

void
NrHarqPhy::ClearUlHarqBuffer(uint16_t rnti)
{
    NS_LOG_FUNCTION(this << rnti);
    m_ulHistory.erase(rnti);
    m_ulDecoded.erase(rnti);
    m_ulLastNdi.erase(rnti);
}

NrHarqPhy::HistoryMap::iterator
NrHarqPhy::GetHistoryMapOf(NrHarqPhy::HistoryMap* map, uint16_t rnti) const
{
    auto it = map->find(rnti);
    if (it == map->end())
    {
        auto ret = map->insert(std::make_pair(rnti, ProcIdHistoryMap()));
        NS_ASSERT(ret.second);

        it = ret.first;
    }

    return it;
}

NrHarqPhy::ProcIdHistoryMap::iterator
NrHarqPhy::GetProcIdHistoryMapOf(NrHarqPhy::ProcIdHistoryMap* map, uint16_t procId) const
{
    auto it = map->find(procId);
    if (it == map->end())
    {
        auto ret = map->insert(std::make_pair(procId, NrErrorModel::NrErrorModelHistory()));
        NS_ASSERT(ret.second);

        it = ret.first;
    }

    return it;
}

void
NrHarqPhy::ResetHarqProcessStatus(NrHarqPhy::HistoryMap* map,
                                  uint16_t rnti,
                                  uint8_t harqProcId) const
{
    NS_LOG_FUNCTION(this);

    auto historyMap = GetHistoryMapOf(map, rnti);

    ProcIdHistoryMap* procIdMap = &(historyMap->second);

    GetProcIdHistoryMapOf(procIdMap, harqProcId)->second.clear();
}

void
NrHarqPhy::UpdateHarqProcessStatus(NrHarqPhy::HistoryMap* map,
                                   uint16_t rnti,
                                   uint8_t harqProcId,
                                   const Ptr<NrErrorModelOutput>& output) const
{
    NS_LOG_FUNCTION(this);

    auto historyMap = GetHistoryMapOf(map, rnti);

    ProcIdHistoryMap* procIdMap = &(historyMap->second);

    GetProcIdHistoryMapOf(procIdMap, harqProcId)->second.emplace_back(output);
}

const NrErrorModel::NrErrorModelHistory&
NrHarqPhy::GetHarqProcessInfo(NrHarqPhy::HistoryMap* map, uint16_t rnti, uint8_t harqProcId) const
{
    auto historyMap = GetHistoryMapOf(map, rnti);

    ProcIdHistoryMap* procIdMap = &(historyMap->second);

    return GetProcIdHistoryMapOf(procIdMap, harqProcId)->second;
}

} // namespace ns3
