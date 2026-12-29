// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-interference.h"

#include "nr-mimo-chunk-processor.h"
#include "nr-spectrum-signal-parameters.h"

#include "ns3/log.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <cmath>
#include <complex>

NS_LOG_COMPONENT_DEFINE("NrInterference");

namespace ns3
{

namespace
{

/**
 * Extracted NTN SINR penalty parameters for a received NR spectrum signal.
 */
struct NtnSignalPenaltyParams
{
    double residualCfoHz{0.0};       ///< Residual NTN Doppler CFO [Hz] (0 = none)
    double subcarrierSpacingHz{0.0}; ///< Subcarrier spacing [Hz] for OFDM ICI
    double feederSnrLinear{0.0};     ///< Transparent payload feeder SNR (linear, 0 = inf)

    /**
     * @return True if either residual Doppler ICI or feeder SNR cascade applies.
     */
    bool HasPenalty() const
    {
        return (residualCfoHz != 0.0 && subcarrierSpacingHz > 0.0) || (feederSnrLinear > 0.0);
    }
};

/**
 * Extract NTN residual Doppler and transparent feeder-link SNR parameters from any NR signal.
 *
 * @param signal Received spectrum signal parameters.
 * @return Extracted NTN penalty parameters (all zero for non-NR or unpenalized signals).
 */
NtnSignalPenaltyParams
ExtractNtnSignalPenaltyParams(const Ptr<const SpectrumSignalParameters>& signal)
{
    if (auto data = DynamicCast<const NrSpectrumSignalParametersDataFrame>(signal))
    {
        return {data->residualCfoHz, data->subcarrierSpacingHz, data->feederSnrLinear};
    }
    if (auto dlCtrl = DynamicCast<const NrSpectrumSignalParametersDlCtrlFrame>(signal))
    {
        return {dlCtrl->residualCfoHz, dlCtrl->subcarrierSpacingHz, dlCtrl->feederSnrLinear};
    }
    if (auto ulCtrl = DynamicCast<const NrSpectrumSignalParametersUlCtrlFrame>(signal))
    {
        return {ulCtrl->residualCfoHz, ulCtrl->subcarrierSpacingHz, ulCtrl->feederSnrLinear};
    }
    if (auto csiRs = DynamicCast<const NrSpectrumSignalParametersCsiRs>(signal))
    {
        return {csiRs->residualCfoHz, csiRs->subcarrierSpacingHz, csiRs->feederSnrLinear};
    }
    return {};
}

/**
 * Apply NTN residual Doppler ICI and transparent feeder-link SNR cascade across a SISO
 * SNR/SINR spectrum for the active desired receive signals.
 *
 * @param spectrum Per-RB linear SNR or SINR spectrum to update in place.
 * @param rxSignals Desired signals contributing to @p spectrum.
 */
void
ApplyNtnPenaltiesToSpectrumValue(SpectrumValue& spectrum,
                                 const std::vector<Ptr<const SpectrumSignalParameters>>& rxSignals)
{
    if (rxSignals.empty())
    {
        return;
    }
    if (rxSignals.size() == 1)
    {
        const NtnSignalPenaltyParams ntn = ExtractNtnSignalPenaltyParams(rxSignals.front());
        if (!ntn.HasPenalty())
        {
            return;
        }
        for (auto valIt = spectrum.ValuesBegin(); valIt != spectrum.ValuesEnd(); ++valIt)
        {
            *valIt = NrIntfNormChanMat::ApplyNtnSinrPenalties(*valIt,
                                                             ntn.residualCfoHz,
                                                             ntn.subcarrierSpacingHz,
                                                             ntn.feederSnrLinear);
        }
        return;
    }

    const size_t numBands = spectrum.GetValuesN();
    for (const auto& rxSig : rxSignals)
    {
        const NtnSignalPenaltyParams ntn = ExtractNtnSignalPenaltyParams(rxSig);
        if (!ntn.HasPenalty() || !rxSig->psd || rxSig->psd->GetValuesN() != numBands)
        {
            continue;
        }
        auto valIt = spectrum.ValuesBegin();
        auto psdIt = rxSig->psd->ConstValuesBegin();
        for (; valIt != spectrum.ValuesEnd(); ++valIt, ++psdIt)
        {
            if (*psdIt > 0.0)
            {
                *valIt = NrIntfNormChanMat::ApplyNtnSinrPenalties(*valIt,
                                                                 ntn.residualCfoHz,
                                                                 ntn.subcarrierSpacingHz,
                                                                 ntn.feederSnrLinear);
            }
        }
    }
}

} // namespace

NrInterference::NrInterference()
    : NrInterferenceBase(),
      m_firstPower(0.0)
{
    NS_LOG_FUNCTION(this);
}

NrInterference::~NrInterference()
{
    NS_LOG_FUNCTION(this);
}

void
NrInterference::DoDispose()
{
    NS_LOG_FUNCTION(this);

    for (auto& entry : m_pendingMimoSignals)
    {
        if (entry.subtractEvent.IsPending())
        {
            Simulator::Cancel(entry.subtractEvent);
        }
    }
    m_pendingMimoSignals.clear();
    m_mimoChunkProcessors.clear();
    m_rxSignalsMimo.clear();
    m_rxWindowSignalsMimo.clear();
    m_allSignalsMimo.clear();
    m_usingMimoRx = false;

    NrInterferenceBase::DoDispose();
}

TypeId
NrInterference::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrInterference")
            .SetParent<Object>()
            .AddTraceSource("SnrPerProcessedChunk",
                            "Snr per processed chunk.",
                            MakeTraceSourceAccessor(&NrInterference::m_snrPerProcessedChunk),
                            "ns3::SnrPerProcessedChunk::TracedCallback")
            .AddTraceSource("RssiPerProcessedChunk",
                            "Rssi per processed chunk.",
                            MakeTraceSourceAccessor(&NrInterference::m_rssiPerProcessedChunk),
                            "ns3::RssiPerProcessedChunk::TracedCallback");
    return tid;
}

void
NrInterference::AddSignal(Ptr<const SpectrumValue> spd, Time duration)
{
    NS_LOG_FUNCTION(this << *spd << duration);

    // Integrate over our receive bandwidth.
    // Note that differently from wifi, we do not need to pass the
    // signal through the filter. This is because
    // before receiving the signal already passed through the
    // spectrum converter, thus we will consider only the power over the
    // spectrum that corresponds to the spectrum of the receiver.
    // Also, differently from wifi we do not account here for the antenna gain,
    // since this is already taken into account by the spectrum channel.
    double rxPowerW = Integral(*spd);
    // We are creating two events, one that adds the rxPowerW, and
    // another that subtracts the rxPowerW at the endTime.
    // These events will be used to determine if the channel is busy and
    // for how long.
    AppendEvent(Simulator::Now(), Simulator::Now() + duration, rxPowerW);

    NrInterferenceBase::AddSignal(spd, duration);
}

void
NrInterference::SetNoisePowerSpectralDensity(Ptr<const SpectrumValue> noisePsd)
{
    NS_LOG_FUNCTION(this << *noisePsd);
    NrInterferenceBase::SetNoisePowerSpectralDensity(noisePsd);
    for (auto& entry : m_pendingMimoSignals)
    {
        if (entry.subtractEvent.IsPending())
        {
            Simulator::Cancel(entry.subtractEvent);
        }
    }
    m_pendingMimoSignals.clear();
    m_allSignalsMimo.clear();
    m_rxSignalsMimo.clear();
    m_rxWindowSignalsMimo.clear();
    m_usingMimoRx = false;
    m_rxSignal = nullptr;
    for (auto& cp : m_mimoChunkProcessors)
    {
        cp->Start();
    }
    EraseEvents();
}

void
NrInterference::EndRx()
{
    NS_LOG_FUNCTION(this);
    if (!m_receiving)
    {
        NS_LOG_INFO("EndRx was already evaluated or RX was aborted");
    }
    else
    {
        SpectrumValue snr = (*m_rxSignal) / (*m_noise);
        ApplyNtnPenaltiesToSpectrumValue(snr, m_rxWindowSignalsMimo);
        double avgSnr = Sum(snr) / (snr.GetSpectrumModel()->GetNumBands());
        m_snrPerProcessedChunk(avgSnr);

        NrInterference::ConditionallyEvaluateChunk();

        m_receiving = false;
        m_usingMimoRx = false;
        m_rxSignalsMimo.clear();
        m_rxWindowSignalsMimo.clear();
        for (auto& it : m_rsPowerChunkProcessorList)
        {
            it->End();
        }
        for (auto& it : m_interfChunkProcessorList)
        {
            it->End();
        }
        for (auto& it : m_sinrChunkProcessorList)
        {
            it->End();
        }

        for (auto& cp : m_mimoChunkProcessors)
        {
            cp->End();
        }
    }
}

void
NrInterference::AbortRx()
{
    NS_LOG_FUNCTION(this);
    NrInterferenceBase::AbortRx();
    m_usingMimoRx = false;
    m_rxSignalsMimo.clear();
    m_rxWindowSignalsMimo.clear();
    for (auto& cp : m_mimoChunkProcessors)
    {
        cp->Start();
    }
}

void
NrInterference::ConditionallyEvaluateChunk()
{
    NS_LOG_FUNCTION(this);
    if (m_receiving)
    {
        NS_LOG_DEBUG(this << " Receiving");
    }
    NS_LOG_DEBUG(this << " now " << Now() << " last " << m_lastChangeTime);
    if (m_receiving && (Now() > m_lastChangeTime))
    {
        // Rebuild the sum of all signals from the live-signal list: the
        // running sum can carry a permanent negative bias (absorption by a
        // saturating signal) or NaN (an infinite signal) from expired signals.
        RebuildAllSignals();

        // When receiving via StartRxMimo, build the active desired-signal PSD from signals still
        // live in m_rxSignalsMimo so that staggered multi-UE signal expirations neither yield
        // negative SISO interference nor erase m_rxSignal before EndRx()'s SNR trace.
        Ptr<const SpectrumValue> activeRxSignal = m_rxSignal;
        if (m_usingMimoRx)
        {
            if (m_rxSignalsMimo.empty())
            {
                m_lastChangeTime = Now();
                return;
            }
            Ptr<SpectrumValue> liveRx = Create<SpectrumValue>(m_noise->GetSpectrumModel());
            for (const auto& rxSig : m_rxSignalsMimo)
            {
                (*liveRx) += *(rxSig->psd);
            }
            activeRxSignal = liveRx;
        }

        NS_LOG_LOGIC(this << " signal = " << *activeRxSignal << " allSignals = " << *m_allSignals
                          << " noise = " << *m_noise);
        SpectrumValue interf = (*m_allSignals) - (*activeRxSignal) + (*m_noise);
        SpectrumValue sinr = (*activeRxSignal) / interf;

        // Apply NTN residual Doppler ICI & transparent feeder-link SNR cascade on SISO SINR
        ApplyNtnPenaltiesToSpectrumValue(sinr, m_rxSignalsMimo);

        double rbWidth = (*activeRxSignal).GetSpectrumModel()->Begin()->fh -
                         (*activeRxSignal).GetSpectrumModel()->Begin()->fl;
        double rssidBm = 10 * log10(Sum((*m_noise + *m_allSignals) * rbWidth) * 1000);
        m_rssiPerProcessedChunk(rssidBm);

        NS_LOG_DEBUG("All signals: " << (*m_allSignals)[0] << ", rxSignal:" << (*activeRxSignal)[0]
                                     << " , noise:" << (*m_noise)[0]);

        Time duration = Now() - m_lastChangeTime;
        for (auto& it : m_rsPowerChunkProcessorList)
        {
            it->EvaluateChunk(*activeRxSignal, duration);
        }
        for (auto& it : m_sinrChunkProcessorList)
        {
            it->EvaluateChunk(sinr, duration);
        }

        if (!m_rxSignalsMimo.empty())
        {
            for (auto& cp : m_mimoChunkProcessors)
            {
                // Covariance matrix of noise plus out-of-cell interference
                auto outOfCellInterfCov = CalcOutOfCellInterfCov();

                // Compute the MIMO SINR separately for each received signal.
                for (auto& rxSignal : m_rxSignalsMimo)
                {
                    // Use the UE's RNTI and the cell it belongs to in order to distinguish multiple
                    // received signals. The cell is needed because RNTIs are per-cell values that
                    // are reused, so the RNTI on its own does not identify the signal.
                    auto nrRxSignal =
                        DynamicCast<const NrSpectrumSignalParametersDataFrame>(rxSignal);
                    uint16_t rnti = nrRxSignal ? nrRxSignal->rnti : 0;
                    uint16_t cellId = nrRxSignal ? nrRxSignal->cellId : 0;
                    const NtnSignalPenaltyParams ntn = ExtractNtnSignalPenaltyParams(rxSignal);

                    // MimoSinrChunk is used to store SINR and compute TBLER of the data
                    // transmission
                    auto sinrMatrix = ComputeSinr(outOfCellInterfCov, rxSignal);
                    if (ntn.HasPenalty())
                    {
                        for (size_t r = 0; r < sinrMatrix.GetNumRows(); ++r)
                        {
                            for (size_t c = 0; c < sinrMatrix.GetNumCols(); ++c)
                            {
                                sinrMatrix(r, c) = NrIntfNormChanMat::ApplyNtnSinrPenalties(
                                    sinrMatrix(r, c),
                                    ntn.residualCfoHz,
                                    ntn.subcarrierSpacingHz,
                                    ntn.feederSnrLinear);
                            }
                        }
                    }
                    MimoSinrChunk mimoSinr{sinrMatrix, rnti, cellId, duration};
                    cp->EvaluateChunk(mimoSinr);

                    // MimoSignalChunk is used to compute PMI feedback.
                    auto& chanSpct = *(rxSignal->spectrumChannelMatrix);
                    MimoSignalChunk mimoSignal{chanSpct,
                                               outOfCellInterfCov,
                                               rnti,
                                               cellId,
                                               duration,
                                               ntn.residualCfoHz,
                                               ntn.subcarrierSpacingHz,
                                               ntn.feederSnrLinear};
                    cp->EvaluateChunk(mimoSignal);
                }
            }
        }
        m_lastChangeTime = Now();
    }
}

/****************************************************************
 *       Class which records SNIR change events for a
 *       short period of time.
 ****************************************************************/

NrInterference::NiChange::NiChange(Time time, double delta)
    : m_time(time),
      m_delta(delta)
{
}

Time
NrInterference::NiChange::GetTime() const
{
    return m_time;
}

double
NrInterference::NiChange::GetDelta() const
{
    return m_delta;
}

bool
NrInterference::NiChange::operator<(const NrInterference::NiChange& o) const
{
    return (m_time < o.m_time);
}

bool
NrInterference::IsChannelBusyNow(double energyW)
{
    double detectedPowerW = Integral(*m_allSignals);
    double powerDbm = 10 * log10(detectedPowerW * 1000);

    NS_LOG_INFO("IsChannelBusyNow detected power is: "
                << powerDbm << "  detectedPowerW: " << detectedPowerW << " length spectrum: "
                << (*m_allSignals).GetValuesN() << " thresholdW:" << energyW);

    if (detectedPowerW > energyW)
    {
        NS_LOG_INFO("Channel is BUSY.");
        return true;
    }
    else
    {
        NS_LOG_INFO("Channel is IDLE.");
        return false;
    }
}

Time
NrInterference::GetEnergyDuration(double energyW)
{
    if (!IsChannelBusyNow(energyW))
    {
        return Seconds(0);
    }

    Time now = Simulator::Now();
    double noiseInterferenceW = 0.0;
    Time end = now;
    noiseInterferenceW = m_firstPower;

    NS_LOG_INFO("First power: " << m_firstPower);

    for (const auto& i : m_niChanges)
    {
        noiseInterferenceW += i.GetDelta();
        end = i.GetTime();
        NS_LOG_INFO("Delta: " << i.GetDelta() << "time: " << i.GetTime());
        if (end < now)
        {
            continue;
        }
        if (noiseInterferenceW < energyW)
        {
            break;
        }
    }

    NS_LOG_INFO("Future power dBm:" << 10 * log10(noiseInterferenceW * 1000)
                                    << " W:" << noiseInterferenceW
                                    << " and energy threshold in W is: " << energyW);

    if (end > now)
    {
        NS_LOG_INFO("Channel BUSY until." << end);
    }
    else
    {
        NS_LOG_INFO("Channel IDLE.");
    }

    return end > now ? end - now : MicroSeconds(0);
}

void
NrInterference::EraseEvents()
{
    m_niChanges.clear();
    m_firstPower = 0.0;
}

NrInterference::NiChanges::iterator
NrInterference::GetPosition(Time moment)
{
    return std::upper_bound(m_niChanges.begin(), m_niChanges.end(), NiChange(moment, 0));
}

void
NrInterference::AddNiChangeEvent(NiChange change)
{
    m_niChanges.insert(GetPosition(change.GetTime()), change);
}

void
NrInterference::AppendEvent(Time startTime, Time endTime, double rxPowerW)
{
    Time now = Simulator::Now();

    if (!m_receiving)
    {
        auto nowIterator = GetPosition(now);
        // We empty the list until the current moment. To do so we
        // first we sum all the energies until the current moment
        // and save it in m_firstPower.
        for (auto i = m_niChanges.begin(); i != nowIterator; i++)
        {
            m_firstPower += i->GetDelta();
        }
        // then we remove all the events up to the current moment
        m_niChanges.erase(m_niChanges.begin(), nowIterator);
        // we create an event that represents the new energy
        m_niChanges.insert(m_niChanges.begin(), NiChange(startTime, rxPowerW));
    }
    else
    {
        // for the startTime create the event that adds the energy
        AddNiChangeEvent(NiChange(startTime, rxPowerW));
    }

    // for the endTime create event that will subtract energy
    AddNiChangeEvent(NiChange(endTime, -rxPowerW));
}

void
NrInterference::AddSignalMimo(Ptr<const SpectrumSignalParameters> params, const Time& duration)
{
    NS_LOG_FUNCTION(this << *params->psd << duration);
    auto rxPowerW = Integral(*params->psd);

    NS_LOG_FUNCTION(this << *params->psd << duration);
    NrInterferenceBase::DoAddSignal(params->psd);
    m_allSignalsMimo.push_back(params);
    // Update signal ID to match signal ID in NrInterferenceBase
    if (++m_lastSignalId == m_lastSignalIdBeforeReset)
    {
        m_lastSignalIdBeforeReset += NR_LTE_SIGNALID_INCR;
    }
    const Time now = Simulator::Now();
    const Time endTime = now + duration;
    EventId subtractEvent = Simulator::Schedule(duration,
                                                &NrInterference::DoSubtractSignalMimo,
                                                this,
                                                params,
                                                m_lastSignalId);
    m_pendingMimoSignals.push_back(
        PendingMimoSignal{params, subtractEvent, m_lastSignalId, endTime, rxPowerW});

    AppendEvent(now, endTime, rxPowerW);
}

void
NrInterference::StartRxMimo(Ptr<const SpectrumSignalParameters> params)
{
    auto rxPsd = params->psd;
    if (std::find(m_allSignalsMimo.begin(), m_allSignalsMimo.end(), params) ==
        m_allSignalsMimo.end())
    {
        NS_LOG_WARN("Ignoring StartRxMimo for signal already absent from m_allSignalsMimo");
        return;
    }

    if (!m_receiving)
    {
        // This must be the first receive signal, clear any lingering previous signals
        // and reset MIMO chunk processors only at the start of a new reception window.
        m_rxSignalsMimo.clear();
        m_rxWindowSignalsMimo.clear();
        for (auto& cp : m_mimoChunkProcessors)
        {
            // Clear the list of stored chunks
            cp->Start();
        }
    }
    else
    {
        // A deferred simultaneous signal may join RX without a fresh DoAddSignal at Now();
        // evaluate any pending chunk up to Now() before extending m_rxSignal.
        ConditionallyEvaluateChunk();
    }

    if (NrInterferenceBase::StartRx(rxPsd))
    {
        m_usingMimoRx = true;
        m_rxSignalsMimo.push_back(params);
        m_rxWindowSignalsMimo.push_back(params);
    }
    else
    {
        // Rejected overlapping signal: keep it out of the receive-signal list
        // so it has no SINR chunk of its own (its TB fails decoding against an
        // all-zero SINR) and, since it remains in m_allSignalsMimo, it is
        // added to the out-of-cell interference covariance for the signals
        // that are being received.
        NS_LOG_WARN("Overlapping signal accounted as interference");
    }
}

void
NrInterference::DoSubtractSignalMimo(Ptr<const SpectrumSignalParameters> params, uint32_t signalId)
{
    NS_LOG_FUNCTION(this << params << signalId);
    auto pendingIt = std::find_if(m_pendingMimoSignals.begin(),
                                  m_pendingMimoSignals.end(),
                                  [&params, signalId](const PendingMimoSignal& entry) {
                                      return entry.params == params && entry.signalId == signalId;
                                  });
    if (pendingIt != m_pendingMimoSignals.end())
    {
        m_pendingMimoSignals.erase(pendingIt);
    }

    int32_t deltaSignalId = static_cast<int32_t>(signalId - m_lastSignalIdBeforeReset);
    if (deltaSignalId <= 0)
    {
        NS_LOG_INFO("ignoring MIMO signal scheduled for subtraction before last reset");
        return;
    }

    DoSubtractSignal(params->psd, signalId);
    auto numSignals = m_allSignalsMimo.size();
    // In many instances the signal subtracted is the last signal. Check first for speedup.
    if (!m_allSignalsMimo.empty() && m_allSignalsMimo.back() == params)
    {
        m_allSignalsMimo.pop_back();
    }
    else
    {
        m_allSignalsMimo.erase(
            std::remove_if(m_allSignalsMimo.begin(),
                           m_allSignalsMimo.end(),
                           [params](Ptr<const SpectrumSignalParameters> p) { return p == params; }),
            m_allSignalsMimo.end());
    }
    NS_ASSERT_MSG(m_allSignalsMimo.size() == (numSignals - 1),
                  "MIMO signal was not found for removal");

    m_rxSignalsMimo.erase(std::remove(m_rxSignalsMimo.begin(), m_rxSignalsMimo.end(), params),
                          m_rxSignalsMimo.end());
}

void
NrInterference::EndSignalMimoEarly(Ptr<const SpectrumSignalParameters> params)
{
    NS_LOG_FUNCTION(this << params);
    auto pendingIt = std::find_if(
        m_pendingMimoSignals.begin(),
        m_pendingMimoSignals.end(),
        [&params](const PendingMimoSignal& entry) { return entry.params == params; });
    if (pendingIt == m_pendingMimoSignals.end())
    {
        return;
    }

    PendingMimoSignal entry = *pendingIt;
    m_pendingMimoSignals.erase(pendingIt);

    if (entry.subtractEvent.IsPending())
    {
        Simulator::Cancel(entry.subtractEvent);
    }

    // Shift the negative energy-change step from the uncompressed endTime to Simulator::Now()
    // so CCA energy detection reflects the physically contracted signal end.
    const Time now = Simulator::Now();
    if (entry.endTime > now)
    {
        auto niIt = std::find_if(m_niChanges.begin(),
                                 m_niChanges.end(),
                                 [&entry](const NiChange& change) {
                                     return change.GetTime() == entry.endTime &&
                                            change.GetDelta() == -entry.rxPowerW;
                                 });
        if (niIt != m_niChanges.end())
        {
            m_niChanges.erase(niIt);
            AddNiChangeEvent(NiChange(now, -entry.rxPowerW));
        }
    }

    DoSubtractSignalMimo(entry.params, entry.signalId);
}

void
NrInterference::AddMimoChunkProcessor(Ptr<NrMimoChunkProcessor> cp)
{
    NS_LOG_FUNCTION(this << cp);
    m_mimoChunkProcessors.push_back(cp);
}

bool
NrInterference::IsChunkProcessorSet()
{
    return (!m_mimoChunkProcessors.empty());
}

NrCovMat
NrInterference::CalcOutOfCellInterfCov() const
{
    // Extract dimensions from first receive signal. Interference signals have equal dimensions
    NS_ASSERT_MSG(!(m_rxSignalsMimo.empty()), "At least one receive signal is required");
    const auto& firstSignal = m_rxSignalsMimo[0];
    NS_ASSERT_MSG(firstSignal->spectrumChannelMatrix, "signal must have a channel matrix");
    auto nRbs = firstSignal->spectrumChannelMatrix->GetNumPages();
    auto nRxPorts = firstSignal->spectrumChannelMatrix->GetNumRows();

    // Create white noise covariance matrix
    auto allSignalsNoiseCov = NrCovMat{ComplexMatrixArray(nRxPorts, nRxPorts, nRbs)};
    for (size_t iRb = 0; iRb < nRbs; iRb++)
    {
        for (size_t iRxPort = 0; iRxPort < nRxPorts; iRxPort++)
        {
            allSignalsNoiseCov(iRxPort, iRxPort, iRb) = m_noise->ValuesAt(iRb);
        }
    }

    // Add all external interference signals to the covariance matrix
    for (const auto& intfSignal : m_allSignalsMimo)
    {
        if (std::find(m_rxSignalsMimo.begin(), m_rxSignalsMimo.end(), intfSignal) !=
            m_rxSignalsMimo.end())
        {
            // This is one of the signals in the current cell
            continue;
        }

        AddInterference(allSignalsNoiseCov, intfSignal);
    }
    return allSignalsNoiseCov;
}

NrCovMat
NrInterference::CalcCurrInterfCov(Ptr<const SpectrumSignalParameters> rxSignal,
                                  const NrCovMat& outOfCellInterfCov) const
{
    // Add also the potential interfering signals intended for this device but belonging to other
    // transmissions. This is required for a gNB receiving MU-MIMO UL signals from multiple UEs
    auto interfNoiseCov = outOfCellInterfCov;
    for (auto& otherSignal : m_rxSignalsMimo)
    {
        if (otherSignal == rxSignal)
        {
            continue; // this is the current receive signal of interest, do not add to interference
        }
        NS_ASSERT_MSG((std::find(m_allSignalsMimo.begin(), m_allSignalsMimo.end(), otherSignal) !=
                       m_allSignalsMimo.end()),
                      "RX signal already deleted from m_allSignalsMimo");

        AddInterference(interfNoiseCov, otherSignal);
    }
    return interfNoiseCov;
}

void
NrInterference::AddInterference(NrCovMat& covMat, Ptr<const SpectrumSignalParameters> signal) const
{
    const auto& chanSpct = *(signal->spectrumChannelMatrix);
    if (signal->precodingMatrix)
    {
        auto& precMats = *(signal->precodingMatrix);
        NS_ASSERT_MSG((precMats.GetNumPages() > 0) && (chanSpct.GetNumPages() > 0),
                      "precMats and channel cannot be empty");
        NS_ASSERT_MSG(precMats.GetNumPages() == chanSpct.GetNumPages(),
                      "dim mismatch " << precMats.GetNumPages() << " vs "
                                      << chanSpct.GetNumPages());
        covMat.AddInterferenceSignal(chanSpct * precMats);
    }
    else
    {
        // Every port of the channel matrix carries the full transmit power spectral density,
        // and precoders are normalized to the total transmit power. Without precoding, the
        // transmit power is split evenly across the transmit ports.
        const auto nTxPorts = chanSpct.GetNumCols();
        if (nTxPorts > 1)
        {
            covMat.AddInterferenceSignal(chanSpct *
                                         std::complex<double>{1.0 / std::sqrt(nTxPorts), 0.0});
        }
        else
        {
            covMat.AddInterferenceSignal(chanSpct);
        }
    }
}

NrSinrMatrix
NrInterference::ComputeSinr(NrCovMat& outOfCellInterfCov,
                            Ptr<const SpectrumSignalParameters> rxSignal) const
{
    // Calculate the interference+noise (I+N) covariance matrix for this signal,
    // including interference from other RX signals
    auto interfNoiseCov = CalcCurrInterfCov(rxSignal, outOfCellInterfCov);

    // Interference whitening: normalize the signal such that interference + noise covariance matrix
    // is the identity matrix
    const auto& chanSpct = *(rxSignal->spectrumChannelMatrix);
    auto intfNormChanMat = interfNoiseCov.CalcIntfNormChannel(chanSpct);

    // Get the precoding matrix or create a dummy precoding matrix
    ComplexMatrixArray precMat;
    if (rxSignal->precodingMatrix)
    {
        precMat = *(rxSignal->precodingMatrix);
    }
    else
    {
        precMat = ComplexMatrixArray{chanSpct.GetNumCols(), 1, chanSpct.GetNumPages()};
        for (size_t p = 0; p < chanSpct.GetNumPages(); p++)
        {
            precMat(0, 0, p) = 1.0;
        }
    }

    return intfNormChanMat.ComputeSinrForPrecoding(precMat);
}

} // namespace ns3
