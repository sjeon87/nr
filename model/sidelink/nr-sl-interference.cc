// Copyright (c) 2020 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

/*
 * Author: Nicola Baldo <nbaldo@cttc.es>
 * This NrSlInterference, authored by NIST
 * is derived from LteInterference originally authored by Nicola Baldo <nbaldo@cttc.es>.
 */

#include "nr-sl-interference.h"

#include "nr-sl-chunk-processor.h"

#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlInterference");

NrSlInterference::NrSlInterference()
{
    NS_LOG_FUNCTION(this);
}

NrSlInterference::~NrSlInterference()
{
    NS_LOG_FUNCTION(this);
}

void
NrSlInterference::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_slRsPowerChunkProcessorList.clear();
    m_slSinrChunkProcessorList.clear();
    m_slInterfChunkProcessorList.clear();
    m_rxSignals.clear();
    NrInterferenceBase::DoDispose();
}

TypeId
NrSlInterference::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrSlInterference").SetParent<NrInterferenceBase>().SetGroupName("Nr");
    return tid;
}

bool
NrSlInterference::StartRx(Ptr<const SpectrumValue> rxPsd)
{
    NS_LOG_FUNCTION(this << *rxPsd);
    const bool init = !m_receiving;

    if (init)
    {
        NS_LOG_LOGIC("first signal");
        m_rxSignals.clear();
        m_receiving = true;
    }
    else
    {
        NS_LOG_LOGIC("additional signal (Nb simultaneous Rx = " << m_rxSignals.size() << ")");
        // receiving multiple simultaneous signals, make sure they are synchronized
        NS_ASSERT(m_lastChangeTime == Now());
    }

    m_rxSignals.emplace_back(rxPsd->Copy());
    m_lastChangeTime = Now();

    for (const auto& processor : m_slRsPowerChunkProcessorList)
    {
        processor->Start(init);
    }
    for (const auto& processor : m_slInterfChunkProcessorList)
    {
        processor->Start(init);
    }
    for (const auto& processor : m_slSinrChunkProcessorList)
    {
        processor->Start(init);
    }
    return true;
}

void
NrSlInterference::EndRx()
{
    NS_LOG_FUNCTION(this);
    const bool wasReceiving = m_receiving;
    NrInterferenceBase::EndRx();
    if (!wasReceiving)
    {
        return;
    }
    for (const auto& processor : m_slRsPowerChunkProcessorList)
    {
        processor->End();
    }
    for (const auto& processor : m_slInterfChunkProcessorList)
    {
        processor->End();
    }
    for (const auto& processor : m_slSinrChunkProcessorList)
    {
        processor->End();
    }
}

void
NrSlInterference::ConditionallyEvaluateChunk()
{
    NS_LOG_FUNCTION(this);
    NS_LOG_DEBUG(this << " receiving " << m_receiving << " now " << Now() << " last "
                      << m_lastChangeTime);
    if (!m_receiving || Now() <= m_lastChangeTime)
    {
        return;
    }

    RebuildAllSignals();
    const Time duration = Now() - m_lastChangeTime;
    for (std::size_t index = 0; index < m_rxSignals.size(); ++index)
    {
        const SpectrumValue& rxSignal = *m_rxSignals[index];
        NS_LOG_LOGIC(this << " signal = " << rxSignal << " allSignals = " << *m_allSignals
                          << " noise = " << *m_noise);

        const SpectrumValue interf = (*m_allSignals) - rxSignal + (*m_noise);
        const SpectrumValue sinr = rxSignal / interf;
        for (const auto& processor : m_slSinrChunkProcessorList)
        {
            processor->EvaluateChunk(index, sinr, duration);
        }
        for (const auto& processor : m_slInterfChunkProcessorList)
        {
            processor->EvaluateChunk(index, interf, duration);
        }
        for (const auto& processor : m_slRsPowerChunkProcessorList)
        {
            processor->EvaluateChunk(index, rxSignal, duration);
        }
    }
    m_lastChangeTime = Now();
}

void
NrSlInterference::AddRsPowerChunkProcessor(Ptr<NrSlChunkProcessor> p)
{
    NS_LOG_FUNCTION(this << p);
    m_slRsPowerChunkProcessorList.push_back(p);
}

void
NrSlInterference::AddSinrChunkProcessor(Ptr<NrSlChunkProcessor> p)
{
    NS_LOG_FUNCTION(this << p);
    m_slSinrChunkProcessorList.push_back(p);
}

void
NrSlInterference::AddInterferenceChunkProcessor(Ptr<NrSlChunkProcessor> p)
{
    NS_LOG_FUNCTION(this << p);
    m_slInterfChunkProcessorList.push_back(p);
}

} // namespace ns3
