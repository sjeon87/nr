// Copyright (c) 2024 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-mimo-signal.h"

#include <algorithm>
#include <cmath>
#include <complex>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrMimoSignal");

NrMimoSignal::NrMimoSignal(const std::vector<MimoSignalChunk>& mimoChunks)
{
    NS_ASSERT_MSG(!mimoChunks.empty(), "mimoChunks cannot be empty");
    m_chanMat = ConsolidateChanSpctMimo(mimoChunks);
    m_covMat = ComputeAvgCovMatMimo(mimoChunks);

    double totDur = 0.0;
    double weightedInvFeeder = 0.0;
    double weightedAbsCfo = 0.0;
    double cfoDur = 0.0;
    double scsHz = 0.0;
    for (const auto& chunk : mimoChunks)
    {
        const double dur = chunk.dur.GetDouble();
        totDur += dur;
        if (chunk.feederSnrLinear > 0.0)
        {
            weightedInvFeeder += dur / chunk.feederSnrLinear;
        }
        if (chunk.subcarrierSpacingHz > 0.0)
        {
            if (scsHz <= 0.0)
            {
                scsHz = chunk.subcarrierSpacingHz;
            }
            if (chunk.residualCfoHz != 0.0)
            {
                weightedAbsCfo += dur * std::abs(chunk.residualCfoHz);
                cfoDur += dur;
            }
        }
    }
    if (totDur > 0.0 && weightedInvFeeder > 0.0)
    {
        m_feederSnrLinear = totDur / weightedInvFeeder;
    }
    if (totDur > 0.0 && scsHz > 0.0 && cfoDur > 0.0)
    {
        m_subcarrierSpacingHz = scsHz;
        m_residualCfoHz = weightedAbsCfo / totDur;
    }
}

bool
NrMimoSignal::HasNtnPenalties() const
{
    return (m_feederSnrLinear > 0.0) || (m_residualCfoHz != 0.0 && m_subcarrierSpacingHz > 0.0);
}

void
NrMimoSignal::ApplyNtnCascade()
{
    if (!HasNtnPenalties())
    {
        return;
    }
    if (m_chanMat.GetSize() == 0 || m_covMat.GetSize() == 0)
    {
        m_residualCfoHz = 0.0;
        m_subcarrierSpacingHz = 0.0;
        m_feederSnrLinear = 0.0;
        return;
    }

    double alpha = 1.0;
    if (m_residualCfoHz != 0.0 && m_subcarrierSpacingHz > 0.0)
    {
        const double eps = std::abs(m_residualCfoHz) / m_subcarrierSpacingHz;
        if (eps > 1e-12)
        {
            const double x = M_PI * eps;
            const double sinc = std::sin(x) / x;
            alpha = std::clamp(sinc * sinc, 0.0, 1.0);
        }
    }

    // Transparent bent-pipe feeder-link noise re-radiated through H plus residual Doppler ICI:
    // H_eff = sqrt(alpha) * H, R_eff = R_0 + ((1 - alpha) + alpha / SNR_feeder) * H * H^H.
    const double noiseScale =
        (1.0 - alpha) + ((m_feederSnrLinear > 0.0) ? (alpha / m_feederSnrLinear) : 0.0);
    if (noiseScale > 0.0)
    {
        m_covMat.AddInterferenceSignal(m_chanMat *
                                       std::complex<double>{std::sqrt(noiseScale), 0.0});
    }
    if (alpha < 1.0)
    {
        m_chanMat = m_chanMat * std::complex<double>{std::sqrt(alpha), 0.0};
    }

    m_residualCfoHz = 0.0;
    m_subcarrierSpacingHz = 0.0;
    m_feederSnrLinear = 0.0;
}

ComplexMatrixArray
NrMimoSignal::ConsolidateChanSpctMimo(const std::vector<MimoSignalChunk>& mimoChunks)
{
    NS_ASSERT(!mimoChunks.empty());

    // Create a consolidated chanSpct that combines all non-zero pages of the different chanSpcts.
    auto chanSpct = mimoChunks[0].chanSpct;
    for (const auto& chunk : mimoChunks)
    {
        for (auto iRb = size_t{0}; iRb < chunk.chanSpct.GetNumPages(); iRb++)
        {
            if (chunk.chanSpct(0, 0, iRb) == 0.0)
            {
                continue;
            }
            // Replace the sub-matrix/page of this RB with the non-zero page from other chunk
            for (size_t i = 0; i < chanSpct.GetNumRows(); i++)
            {
                for (size_t j = 0; j < chanSpct.GetNumCols(); j++)
                {
                    chanSpct(i, j, iRb) = chunk.chanSpct(i, j, iRb);
                }
            }
        }
    }
    return chanSpct;
}

NrCovMat
NrMimoSignal::ComputeAvgCovMatMimo(const std::vector<MimoSignalChunk>& mimoChunks)
{
    NS_ASSERT(!mimoChunks.empty());
    auto nRx = mimoChunks[0].interfNoiseCov.GetNumRows();
    auto avgMat =
        NrCovMat{ComplexMatrixArray{nRx, nRx, mimoChunks[0].interfNoiseCov.GetNumPages()}};
    auto totDur = double{0.0};
    for (const auto& chunk : mimoChunks)
    {
        avgMat += chunk.interfNoiseCov * std::complex<double>{chunk.dur.GetDouble()};
        totDur += chunk.dur.GetDouble();
    }
    return avgMat * std::complex<double>{1.0 / totDur};
}

} // namespace ns3
