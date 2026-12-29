// Copyright (c) 2024 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "nr-mimo-matrices.h"

#include "ns3/matrix-array.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunknown-pragmas"
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#pragma GCC diagnostic ignored "-Wclass-memaccess"
#pragma GCC diagnostic ignored "-Wunused-variable"
#endif
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#endif
#include <Eigen/Dense>
#include <Eigen/SVD>
#if defined(__clang__)
#pragma clang diagnostic pop
#endif
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif

namespace ns3
{

template <class T>
using EigenMatrix = Eigen::Map<Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic>>;
template <class T>
using ConstEigenMatrix = Eigen::Map<const Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic>>;

NrIntfNormChanMat
NrCovMat::CalcIntfNormChannelMimo(const ComplexMatrixArray& chanMat) const
{
    auto res = NrIntfNormChanMat{
        ComplexMatrixArray{chanMat.GetNumRows(), chanMat.GetNumCols(), chanMat.GetNumPages()}};
    for (size_t iRb = 0; iRb < chanMat.GetNumPages(); iRb++)
    {
        ConstEigenMatrix<std::complex<double>> covMatEigen(GetPagePtr(iRb),
                                                           GetNumRows(),
                                                           GetNumCols());
        ConstEigenMatrix<std::complex<double>> chanMatEigen(chanMat.GetPagePtr(iRb),
                                                            chanMat.GetNumRows(),
                                                            chanMat.GetNumCols());
        EigenMatrix<std::complex<double>> resEigen(res.GetPagePtr(iRb),
                                                   res.GetNumRows(),
                                                   res.GetNumCols());
        auto covMat = covMatEigen.selfadjointView<Eigen::Upper>();
        resEigen = covMat.llt().matrixL().solve(chanMatEigen);
    }
    return res;
}

ComplexMatrixArray
NrIntfNormChanMat::ComputeMseMimo(const ComplexMatrixArray& precMats) const
{
    auto nDims = precMats.GetNumCols();
    auto identity = Eigen::MatrixXcd::Identity(nDims, nDims);
    auto res = ComplexMatrixArray{nDims, nDims, precMats.GetNumPages()};
    auto chanPrec = (*this) * precMats;
    auto chanCov = chanPrec.HermitianTranspose() * chanPrec;
    for (size_t iRb = 0; iRb < res.GetNumPages(); iRb++)
    {
        ConstEigenMatrix<std::complex<double>> chanCovEigen(chanCov.GetPagePtr(iRb),
                                                            chanCov.GetNumRows(),
                                                            chanCov.GetNumCols());
        EigenMatrix<std::complex<double>> resEigen(res.GetPagePtr(iRb),
                                                   res.GetNumRows(),
                                                   res.GetNumCols());
        Eigen::MatrixXcd temp = chanCovEigen + identity;
        resEigen = temp.selfadjointView<Eigen::Lower>().llt().solve(identity);
    }
    return res;
}

uint8_t
NrIntfNormChanMat::GetSasaokaWidebandRank() const
{
    NS_ASSERT_MSG(m_numRows == m_numCols,
                  "GetSasaokaWidebandRank requires a square correlation matrix");
    // Found via linear regression using scikitlearn by comparing outputs against full search
    constexpr std::array<double, 4> coeffs{0., 1.84181129, 0.11705455, 1.39847256};
    const size_t maxRank = std::min<size_t>({m_numCols, m_numRows, coeffs.size()});
    if (m_numPages == 0 || maxRank == 0)
    {
        return 1;
    }

    // Extract eigenvalues for each subband and sort them in descending order
    std::vector<std::vector<double>> subbandRankEigenval(m_numPages);
    for (std::size_t subband = 0; subband < m_numPages; subband++)
    {
        ConstEigenMatrix<std::complex<double>> HEigen(this->GetPagePtr(subband),
                                                      this->GetNumRows(),
                                                      this->GetNumCols());
        auto eigenvalues = HEigen.eigenvalues();

        subbandRankEigenval[subband].resize(eigenvalues.size());
        for (Eigen::Index i = 0; i < eigenvalues.size(); i++)
        {
            subbandRankEigenval[subband][i] = std::abs(eigenvalues.coeff(i));
        }
        std::sort(subbandRankEigenval[subband].begin(),
                  subbandRankEigenval[subband].end(),
                  std::greater<double>());
    }
    // Calculate capacity increment for each rank up to the calibrated coefficient limit
    std::vector<double> rankCapacityIncrease(maxRank, 0.0);
    for (size_t rank = 1; rank <= maxRank; rank++)
    {
        double cap = 0.0;
        for (std::size_t subband = 0; subband < m_numPages; subband++)
        {
            cap += std::log2(1.0 + subbandRankEigenval[subband][rank - 1] / rank);
        }
        rankCapacityIncrease[rank - 1] = cap / static_cast<double>(m_numPages);
    }
    if (rankCapacityIncrease[0] <= 0.0)
    {
        return 1;
    }
    // Check if higher than threshold obtained by a calibrated function alpha(rank)
    double rankD = 1.0;
    for (size_t rank = 1; rank <= maxRank; rank++)
    {
        rankD += (rankCapacityIncrease[rank - 1] / rankCapacityIncrease[0]) * coeffs[rank - 1];
    }
    const auto roundedRank = static_cast<size_t>(std::lround(rankD));
    return static_cast<uint8_t>(std::clamp<size_t>(roundedRank, 1, maxRank));
}

uint8_t
NrIntfNormChanMat::GetWaterfillingWidebandRank(uint8_t maxRank, double thr) const
{
    NS_ASSERT_MSG(maxRank >= 1, "maxRank should be equal or greater to 1");
    NS_ASSERT_MSG(m_numRows == m_numCols,
                  "GetWaterfillingWidebandRank requires a square correlation matrix");
    if (m_numPages == 0 || m_numRows == 0)
    {
        return 1;
    }
    if (thr <= 0.0)
    {
        thr = std::numeric_limits<double>::epsilon();
    }

    // Compute and sort eigenvalues in descending order
    ConstEigenMatrix<std::complex<double>> HEigen(this->GetPagePtr(0),
                                                  this->GetNumRows(),
                                                  this->GetNumCols());
    auto eigenvalues = HEigen.eigenvalues();
    std::vector<double> sortedEigenvals(eigenvalues.size());
    for (Eigen::Index i = 0; i < eigenvalues.size(); i++)
    {
        sortedEigenvals[i] = std::abs(eigenvalues(i));
    }
    std::sort(sortedEigenvals.begin(), sortedEigenvals.end(), std::greater<double>());

    const uint8_t effectiveMaxRank =
        static_cast<uint8_t>(std::min<size_t>(maxRank, sortedEigenvals.size()));
    uint8_t bestRank = 1;
    double bestRankCapacity = 0.0;
    for (uint8_t rankI = 1; rankI <= effectiveMaxRank; rankI++)
    {
        double capacity = 0.0;
        for (uint8_t stream = 0; stream < rankI; stream++)
        {
            capacity += std::log2(1.0 + sortedEigenvals[stream] / rankI / thr);
        }
        if (capacity > bestRankCapacity)
        {
            bestRank = rankI;
            bestRankCapacity = capacity;
        }
    }
    return bestRank;
}

uint8_t
NrIntfNormChanMat::GetEigenWidebandRank(double thr) const
{
    if (thr == 0.0)
    {
        thr = std::numeric_limits<double>::epsilon();
    }

    // Compute the rank via SVD decomposition
    ConstEigenMatrix<std::complex<double>> HEigen(this->GetPagePtr(0),
                                                  this->GetNumRows(),
                                                  this->GetNumCols());

    auto svd = HEigen.jacobiSvd();

    // Set value threshold to limit rank search
    svd.setThreshold(thr);
    return svd.rank();
}

std::vector<uint8_t>
NrIntfNormChanMat::GetEigenSubbandRanks(double thr) const
{
    std::vector<uint8_t> ranks;
    for (size_t iRb = 0; iRb < this->GetNumPages(); iRb++)
    {
        // Compute the rank via SVD decomposition
        ConstEigenMatrix<std::complex<double>> HEigen(this->GetPagePtr(iRb),
                                                      this->GetNumRows(),
                                                      this->GetNumCols());
        auto svd = HEigen.jacobiSvd();

        // Set value threshold to limit rank search
        svd.setThreshold(thr);
        ranks.push_back(svd.rank());
    }
    return ranks;
}

ComplexMatrixArray
NrIntfNormChanMat::ExtractOptimalPrecodingMatrices(uint8_t rank) const
{
    NS_ASSERT_MSG(rank > 0, "Rank should be greater than 0");
    NS_ASSERT_MSG(rank <= m_numCols, "Rank should not exceed number of transmit ports");
    // Normalize columns by 1/sqrt(rank) so trace(W^H * W) = 1 per 3GPP TS 38.211 Sec. 6.3.1.5
    const double normFactor = 1.0 / std::sqrt(static_cast<double>(rank));
    ComplexMatrixArray optPrecoders(this->GetNumCols(), rank, this->GetNumPages());
    for (size_t iRb = 0; iRb < m_numPages; iRb++)
    {
        ConstEigenMatrix<std::complex<double>> H(this->GetPagePtr(iRb),
                                                 this->GetNumRows(),
                                                 this->GetNumCols());

#if EIGEN_VERSION_AT_LEAST(5, 0, 0)
        auto svd = H.jacobiSvd<Eigen::ComputeFullV>();
#else
        auto svd = H.jacobiSvd(Eigen::ComputeFullV);
#endif
        auto V = svd.matrixV();
        for (size_t i = 0; i < m_numCols; i++)
        {
            for (size_t j = 0; j < rank; j++)
            {
                optPrecoders(i, j, iRb) = V(i, j) * normFactor;
            }
        }
    }
    return optPrecoders;
}

} // namespace ns3
