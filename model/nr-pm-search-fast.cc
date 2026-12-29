// Copyright (c) 2024 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-pm-search-fast.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <vector>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrPmSearchFast");
NS_OBJECT_ENSURE_REGISTERED(NrPmSearchFast);

namespace
{

/**
 * @brief Compute linear-SNR MMSE sum capacity from an effective correlation matrix W^H * C * W.
 *
 * Evaluates sum_l log2(1 + SINR_l) where SINR_l = 1 / [(I + W^H * C * W)^{-1}]_{l,l} - 1,
 * using lower-triangular Cholesky factorization of the strictly Hermitian positive-definite
 * matrix A = I + W^H * C * W.
 *
 * @param effCorr Single-page rank x rank effective correlation matrix W^H * C * W.
 * @return Linear-SNR MMSE sum capacity in bits/s/Hz.
 */
double
ComputeMmseCapacityFromCorr(const ComplexMatrixArray& effCorr)
{
    const size_t rank = effCorr.GetNumRows();
    NS_ASSERT_MSG(rank == effCorr.GetNumCols(),
                  "Effective correlation matrix must be square (rank x rank)");
    NS_ASSERT_MSG(effCorr.GetNumPages() == 1,
                  "Effective correlation matrix must have a single wideband page");
    if (rank == 0)
    {
        return 0.0;
    }

    // Factor A = I + W^H * C * W = L * L^H with positive real diagonal on L
    std::vector<std::complex<double>> lower(rank * rank, {0.0, 0.0});
    for (size_t j = 0; j < rank; ++j)
    {
        double diag = 1.0 + std::max(0.0, std::real(effCorr(j, j, 0)));
        for (size_t k = 0; k < j; ++k)
        {
            diag -= std::norm(lower[j * rank + k]);
        }
        const double ljj = std::sqrt(std::max(diag, std::numeric_limits<double>::epsilon()));
        lower[j * rank + j] = {ljj, 0.0};

        for (size_t i = j + 1; i < rank; ++i)
        {
            std::complex<double> sum = 0.5 * (effCorr(i, j, 0) + std::conj(effCorr(j, i, 0)));
            for (size_t k = 0; k < j; ++k)
            {
                sum -= lower[i * rank + k] * std::conj(lower[j * rank + k]);
            }
            lower[i * rank + j] = sum / ljj;
        }
    }

    // Solve L * X = I column-by-column; (A^{-1})_{c,c} = (X^H * X)_{c,c} = sum_{i>=c} |X_{i,c}|^2
    double capacity = 0.0;
    std::vector<std::complex<double>> x(rank);
    for (size_t c = 0; c < rank; ++c)
    {
        const double lcc = std::real(lower[c * rank + c]);
        x[c] = {1.0 / lcc, 0.0};
        double mseDiag = std::norm(x[c]);
        for (size_t i = c + 1; i < rank; ++i)
        {
            std::complex<double> sum{0.0, 0.0};
            for (size_t k = c; k < i; ++k)
            {
                sum += lower[i * rank + k] * x[k];
            }
            const double lii = std::real(lower[i * rank + i]);
            x[i] = -sum / lii;
            mseDiag += std::norm(x[i]);
        }
        const double sinr = std::max(0.0, 1.0 / mseDiag - 1.0);
        capacity += std::log2(1.0 + sinr);
    }
    return capacity;
}

} // namespace

TypeId
NrPmSearchFast::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrPmSearchFast").SetParent<NrPmSearchFull>().AddConstructor<NrPmSearchFast>();
    return tid;
}

NrPmSearchFast::NrPmSearchFast()
    : NrPmSearchFull() {

      };

size_t
NrPmSearchFast::GetWidebandI1(Ptr<const NrCbTypeOne> cb, const ComplexMatrixArray& Cavg) const
{
    // Instead of calculating all subband i2s to find the best wideband i1,
    // we instead calculate the best wideband i1, then search for subband i2s.
    // Cavg is the wideband average channel correlation (1/N_sb) * sum(H^H * H), so evaluate
    // linear-SNR MMSE capacity directly on W^H * Cavg * W.
    NS_ASSERT_MSG(Cavg.GetNumRows() == Cavg.GetNumCols(),
                  "Wideband channel correlation matrix must be square");
    NS_ASSERT_MSG(Cavg.GetNumPages() == 1,
                  "Wideband channel correlation matrix must have a single page");
    auto numI1 = cb->GetNumI1();
    auto numI2 = cb->GetNumI2();
    size_t maxI1 = 0;
    double maxCap = -1.0;
    for (auto i1 = size_t{0}; i1 < numI1; i1++)
    {
        for (auto i2 = size_t{0}; i2 < numI2; i2++)
        {
            auto basePrecMat = cb->GetBasePrecMat(i1, i2);
            auto effCorr = basePrecMat.HermitianTranspose() * Cavg * basePrecMat;
            auto cap = ComputeMmseCapacityFromCorr(effCorr);
            if (cap > maxCap)
            {
                maxI1 = i1;
                maxCap = cap;
            }
        }
    }
    return maxI1;
}

PmCqiInfo
NrPmSearchFast::CreateCqiFeedbackMimo(const NrMimoSignal& rxSignalRb, PmiUpdate pmiUpdate)
{
    NS_LOG_FUNCTION(this);

    // Extract parameters from received signal
    auto nRows = rxSignalRb.m_chanMat.GetNumRows();
    auto nCols = rxSignalRb.m_chanMat.GetNumCols();
    NS_ASSERT_MSG(nRows == m_nRxPorts, "Channel mat has {} rows but UE has {} ports");
    NS_ASSERT_MSG(nCols == m_nGnbPorts, "Channel mat has {} cols but gNB has {} ports");

    // Compute the interference-normalized channel matrix
    auto rbNormChanMat = rxSignalRb.CalcIntfNormChannel();

    // Compute downsampled channel per subband
    auto sbNormChanMat = SubbandDownsampling(rbNormChanMat);

    // In case it is time to update the PMI, do it
    // A reinitialized search has no precoding to refine, while the PHY update timers keep running.
    if (pmiUpdate.updateWb || !m_rankParams[m_periodMaxRank].precParams)
    {
        // Compute the channel correlation for each band (C = H^h * H)
        auto C = NrIntfNormChanMat(sbNormChanMat.HermitianTranspose() * sbNormChanMat);

        // Select the maximum rank
        m_periodMaxRank = SelectRank(C);

        // Compute the channel average over bands
        auto Cavg = C.GetWidebandChannel();

        // Find the optimal wideband PMI i1
        auto maxI1 = GetWidebandI1(m_rankParams[m_periodMaxRank].cb, Cavg);

        // Find optimal PMI i2
        m_rankParams[m_periodMaxRank].precParams =
            FindOptSubbandPrecoding(sbNormChanMat, maxI1, m_periodMaxRank);
    }
    else if (pmiUpdate.updateSb)
    {
        // Recompute the best subband precoding (W2) for previously found W1 and store results
        auto& optPrec = m_rankParams[m_periodMaxRank].precParams;
        NS_ASSERT(optPrec);
        auto wbPmi = optPrec->wbPmi;
        optPrec = FindOptSubbandPrecoding(sbNormChanMat, wbPmi, m_periodMaxRank);
    }
    // Return corresponding CQI/PMI to optimal rank
    return CreateCqiForRank(m_periodMaxRank, rbNormChanMat);
}

} // namespace ns3
