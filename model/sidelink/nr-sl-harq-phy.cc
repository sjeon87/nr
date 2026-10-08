// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#include "nr-sl-harq-phy.h"

#include "ns3/assert.h"
#include "ns3/log.h"

NS_LOG_COMPONENT_DEFINE("NrSlHarqPhy");

namespace ns3
{

NrSlHarqPhy::~NrSlHarqPhy()
{
    NS_LOG_FUNCTION(this);
    m_slProcesses.clear();
}

bool
NrSlHarqPhy::IsNewTb(uint16_t rnti, uint16_t dstId, uint8_t harqId, uint8_t ndi, bool announced)
    const
{
    NS_LOG_FUNCTION(this << rnti << dstId << harqId << ndi << announced);
    auto it = m_slProcesses.find({rnti, dstId, harqId});
    return it == m_slProcesses.end() || !it->second.lastNdi.has_value() ||
           it->second.lastNdi.value() != ndi || !announced;
}

void
NrSlHarqPhy::StartNewTb(uint16_t rnti, uint16_t dstId, uint8_t harqId, uint8_t ndi)
{
    NS_LOG_FUNCTION(this << rnti << dstId << harqId << ndi);
    auto& state = m_slProcesses[{rnti, dstId, harqId}];
    state.history.clear();
    state.decoded = false;
    state.lastNdi = ndi;
}

const NrErrorModel::NrErrorModelHistory&
NrSlHarqPhy::GetHarqProcessInfoSl(uint16_t rnti, uint16_t dstId, uint8_t harqId)
{
    NS_LOG_FUNCTION(this << rnti << dstId << harqId);
    return m_slProcesses[{rnti, dstId, harqId}].history;
}

void
NrSlHarqPhy::UpdateSlDataHarqProcessStatus(uint16_t rnti,
                                           uint16_t dstId,
                                           uint8_t harqId,
                                           const Ptr<NrErrorModelOutput>& output)
{
    NS_LOG_FUNCTION(this << rnti << dstId << harqId);
    m_slProcesses[{rnti, dstId, harqId}].history.emplace_back(output);
}

void
NrSlHarqPhy::ResetSlDataHarqProcessStatus(uint16_t rnti, uint16_t dstId, uint8_t harqId)
{
    NS_LOG_FUNCTION(this << rnti << dstId << harqId);
    m_slProcesses[{rnti, dstId, harqId}].history.clear();
}

void
NrSlHarqPhy::IndicatePrevDecoded(uint16_t rnti, uint16_t dstId, uint8_t harqId)
{
    NS_LOG_FUNCTION(this << rnti << dstId << harqId);
    m_slProcesses[{rnti, dstId, harqId}].decoded = true;
}

bool
NrSlHarqPhy::IsPrevDecoded(uint16_t rnti, uint16_t dstId, uint8_t harqId) const
{
    NS_LOG_FUNCTION(this << rnti << dstId << harqId);
    auto it = m_slProcesses.find({rnti, dstId, harqId});
    return it != m_slProcesses.end() && it->second.decoded;
}

} // namespace ns3
