// Copyright (c) 2025 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/basic-data-calculators.h"
#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/double.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-flow-classifier.h"
#include "ns3/ipv4-static-routing-helper.h"
#include "ns3/mobility-helper.h"
#include "ns3/nr-amc.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-eesm-ir-t2.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mimo-matrices.h"
#include "ns3/nr-mimo-signal.h"
#include "ns3/nr-pm-search-full.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-qos-flow.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/test.h"
#include "ns3/udp-client-server-helper.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <iostream>
#include <map>
#include <numeric>
#include <string>
#include <vector>

/**
 * @file nr-test-subband.cc
 * @ingroup test
 *
 * @brief Unit testing for sub-band downsampling and upsampling.
 */
namespace ns3
{

std::string
GetSubbandTestCaseName(const std::string& testType,
                       size_t matrixSize,
                       size_t subbandSize,
                       const std::string& technique,
                       bool enforce)
{
    std::stringstream ss;
    ss << testType << ", mat=" << matrixSize << "x" << matrixSize << ", sb=" << subbandSize
       << ", enforceSbSize=" << (enforce ? "yes" : "no") << ", downsamplingTechnique=" << technique;
    return ss.str();
}

class SubbandDimensionsTestCase : public TestCase
{
  public:
    SubbandDimensionsTestCase(NrIntfNormChanMat matrix,
                              size_t sbSize,
                              const std::string& technique,
                              bool enforce)
        : TestCase(GetSubbandTestCaseName("Check dimensions",
                                          matrix.GetNumPages(),
                                          sbSize,
                                          technique,
                                          enforce)),
          m_matrix(matrix),
          m_subbandSize(sbSize),
          m_technique(technique),
          m_enforce(enforce)
    {
    }

  private:
    void DoRun() override;

    NrIntfNormChanMat m_matrix;
    size_t m_subbandSize;
    std::string m_technique;
    bool m_enforce;
};

void
SubbandDimensionsTestCase::DoRun()
{
    size_t prbs = m_matrix.GetNumPages();

    // If sub-band size is bigger than bandwidth, skip nonsensical case
    if (m_subbandSize > prbs)
    {
        return;
    }

    // If enforcing 3GPP sub-band sizes, skip unsupported cases
    if (m_enforce)
    {
        switch (m_subbandSize)
        {
        case 1:
            if (prbs >= 24)
            {
                return;
            }
            break;
        case 4:
            if (prbs < 24 || prbs > 72)
            {
                return;
            }
            break;
        case 8:
            if (prbs < 73 || prbs > 144)
            {
                return;
            }
            break;
        case 16:
            if (prbs < 145 || prbs > 275)
            {
                return;
            }
            break;
        case 32:
            if (prbs < 275)
            {
                return;
            }
            break;
        default:
            // Early exit for non-compliant 3GPP sub-band sizes
            return;
        }
    }

    auto pm = CreateObject<NrPmSearchFull>();
    pm->SetAttribute("SubbandSize", UintegerValue(m_subbandSize));
    pm->SetAttribute("EnforceSubbandSize", BooleanValue(m_enforce));
    pm->SetAttribute("DownsamplingTechnique", StringValue(m_technique));

    // Downsample and check if dimensions match
    // Contents are checked in SubbandContentsTestCase
    auto down = pm->SubbandDownsampling(m_matrix);
    NS_TEST_EXPECT_MSG_EQ(m_matrix.GetNumCols(), down.GetNumCols(), "Cols must match");
    NS_TEST_EXPECT_MSG_EQ(m_matrix.GetNumRows(), down.GetNumRows(), "Rows must match");

    size_t expectedSubbands =
        prbs / m_subbandSize + ((prbs % m_subbandSize && prbs > m_subbandSize) ? 1 : 0);
    NS_TEST_EXPECT_MSG_EQ(expectedSubbands,
                          down.GetNumPages(),
                          "Pages must match after downsampling");

    // Downsample and check if dimensions match
    auto up = pm->SubbandUpsampling(down, prbs);
    NS_TEST_EXPECT_MSG_EQ(m_matrix.GetNumCols(), up.GetNumCols(), "Cols must match");
    NS_TEST_EXPECT_MSG_EQ(m_matrix.GetNumRows(), up.GetNumRows(), "Rows must match");
    NS_TEST_EXPECT_MSG_EQ(prbs, up.GetNumPages(), "Pages must match after upsampling");
}

class SubbandContentsTestCase : public TestCase
{
  public:
    SubbandContentsTestCase(Ptr<NrIntfNormChanMat> input,
                            Ptr<NrIntfNormChanMat> reference,
                            size_t sbSize,
                            const std::string& technique,
                            bool enforce)
        : TestCase(GetSubbandTestCaseName("Check Contents",
                                          input->GetNumPages(),
                                          sbSize,
                                          technique,
                                          enforce)),
          m_input(input),
          m_reference(reference),
          m_sbSize(sbSize),
          m_technique(technique),
          m_enforce(enforce)
    {
    }

  private:
    void DoRun() override;

    Ptr<NrIntfNormChanMat> m_input;
    Ptr<NrIntfNormChanMat> m_reference;
    size_t m_sbSize;
    std::string m_technique;
    bool m_enforce;
};

void
SubbandContentsTestCase::DoRun()
{
    size_t prbs = m_input->GetNumPages();

    auto pm = CreateObject<NrPmSearchFull>();
    pm->SetAttribute("SubbandSize", UintegerValue(m_sbSize));
    pm->SetAttribute("EnforceSubbandSize", BooleanValue(m_enforce));
    pm->SetAttribute("DownsamplingTechnique", StringValue(m_technique));

    // Downsample first
    auto down = pm->SubbandDownsampling(*m_input);
    NS_TEST_EXPECT_MSG_EQ(m_input->GetNumCols(), down.GetNumCols(), "Cols must match");
    NS_TEST_EXPECT_MSG_EQ(m_input->GetNumRows(), down.GetNumRows(), "Rows must match");

    size_t expectedSubbands = prbs / m_sbSize + ((prbs % m_sbSize > 0) && (prbs > m_sbSize));
    NS_TEST_EXPECT_MSG_EQ(expectedSubbands,
                          down.GetNumPages(),
                          "Pages must match after downsampling");

    // Then upsample and check if contents match
    auto up = pm->SubbandUpsampling(down, prbs);
    NS_TEST_EXPECT_MSG_EQ(m_reference->GetNumCols(), up.GetNumCols(), "Cols must match");
    NS_TEST_EXPECT_MSG_EQ(m_reference->GetNumRows(), up.GetNumRows(), "Rows must match");
    NS_TEST_EXPECT_MSG_EQ(prbs, up.GetNumPages(), "Pages must match after upsampling");

    if (m_technique == "RandomPRB")
    {
        // RandomPRB downsampling must be tested separately not for equality with a reference
        // matrix, but range of values from sub-bands
        size_t lastFullSbStart = (prbs / m_sbSize) * m_sbSize;
        for (size_t i = 0; i < up.GetNumPages(); i++)
        {
            auto value = up.Elem(0, 0, i).real();
            auto sb = i / m_sbSize;
            auto lowerBound = sb * m_sbSize;
            auto upperBound = (sb + 1) * m_sbSize; // For full sub-bands
            if (i >= lastFullSbStart)
            {
                upperBound = sb * m_sbSize + prbs % m_sbSize; // For incomplete sub-bands
            }
            NS_TEST_ASSERT_MSG_GT_OR_EQ(value, lowerBound, "Value must be >= lower PRB");
            NS_TEST_ASSERT_MSG_LT(value, upperBound, "Value must be < upper PRB");
        }
        return;
    }

    NS_TEST_EXPECT_MSG_EQ(up, *m_reference, "Upsampled matrix must match reference");
}

std::tuple<size_t, size_t, size_t>
GetNumSbsAndLastSbInfo(size_t prbs, size_t sbSize)
{
    size_t lastSbSize = prbs % sbSize;
    size_t numSbs = prbs / sbSize;
    size_t lastSbStartingPrb = prbs - sbSize;
    if (lastSbSize == 0)
    {
        lastSbSize = sbSize;
    }
    else
    {
        numSbs += 1;
        lastSbStartingPrb = prbs - lastSbSize;
    }
    return std::make_tuple(numSbs, lastSbSize, lastSbStartingPrb);
}

/**
 * @ingroup nr-test
 *
 * @brief Compares a new search that was not asked for a wideband update with a full update of
 * another, for each search algorithm.
 */
class NrPmSearchSubbandUpdateTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     *
     * @param searchType TypeId name of the search algorithm.
     * @param updateSb Whether a subband update is requested.
     */
    NrPmSearchSubbandUpdateTestCase(const std::string& searchType, bool updateSb);

  private:
    void DoRun() override;

    std::string m_searchType; ///< TypeId name of the search algorithm
    bool m_updateSb;          ///< Whether a subband update is requested
};

NrPmSearchSubbandUpdateTestCase::NrPmSearchSubbandUpdateTestCase(const std::string& searchType,
                                                                 bool updateSb)
    : TestCase(searchType + (updateSb ? ": subband-only" : ": no") +
               " update of a new search matches a full update"),
      m_searchType(searchType),
      m_updateSb(updateSb)
{
}

void
NrPmSearchSubbandUpdateTestCase::DoRun()
{
    const size_t nRxPorts = 2;
    const size_t nTxPorts = 2;
    const size_t nRbs = 32;
    const size_t subbandSize = 4;

    NrMimoSignal signal;
    signal.m_chanMat = ComplexMatrixArray(nRxPorts, nTxPorts, nRbs);
    signal.m_covMat = NrCovMat(ComplexMatrixArray(nRxPorts, nRxPorts, nRbs));
    for (size_t rb = 0; rb < nRbs; rb++)
    {
        signal.m_chanMat(0, 0, rb) = {1.0, 0.1 * rb};
        signal.m_chanMat(0, 1, rb) = {0.5, -0.2};
        signal.m_chanMat(1, 0, rb) = {-0.3, 0.4};
        signal.m_chanMat(1, 1, rb) = {0.8, -0.1 * rb};
        signal.m_covMat(0, 0, rb) = 0.01;
        signal.m_covMat(1, 1, rb) = 0.01;
    }

    const auto createSearch = [this]() {
        ObjectFactory factory(m_searchType);
        factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
        auto search = factory.Create<NrPmSearch>();
        search->SetAmc(CreateObject<NrAmc>());
        search->SetGnbParams(false, nTxPorts, 1);
        search->SetUeParams(nRxPorts);
        search->SetSubbandSize(subbandSize);
        search->InitCodebooks();
        return search;
    };

    const auto full = createSearch()->CreateCqiFeedbackMimo(signal, {true, true});
    auto subbandSearch = createSearch();
    const auto fallback = subbandSearch->CreateCqiFeedbackMimo(signal, {false, m_updateSb});

    NS_TEST_EXPECT_MSG_EQ(+fallback.m_rank, +full.m_rank, "Rank should match a full update");
    NS_TEST_EXPECT_MSG_EQ(fallback.m_wbPmi, full.m_wbPmi, "WB PMI should match a full update");
    NS_TEST_EXPECT_MSG_EQ(+fallback.m_wbCqi, +full.m_wbCqi, "WB CQI should match a full update");
    NS_TEST_EXPECT_MSG_EQ((fallback.m_sbPmis == full.m_sbPmis),
                          true,
                          "SB PMIs should match a full update");
    NS_TEST_EXPECT_MSG_GT(+fallback.m_wbCqi, 0, "The channel should support a CQI");
    NS_TEST_EXPECT_MSG_GT(full.m_sbPmis.size(), 0, "A full update should report subband PMIs");

    // Once the precoding exists, a subband-only update keeps working on it
    const auto refined = subbandSearch->CreateCqiFeedbackMimo(signal, {false, m_updateSb});
    NS_TEST_EXPECT_MSG_EQ(refined.m_wbPmi, full.m_wbPmi, "The update should keep the WB PMI");
    NS_TEST_EXPECT_MSG_LT_OR_EQ(refined.m_sbPmis.size(),
                                nRbs / subbandSize,
                                "The update should work on subbands, not RBs");

    Simulator::Destroy();
}

#ifdef PMI_MALEKI
/**
 * @ingroup test
 * Check that NrPmSearchMaleki maps the estimated channel phase to the matching i11 beam.
 */
class NrPmSearchMalekiBeamTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     *
     * @param nRxPorts Number of UE ports.
     */
    NrPmSearchMalekiBeamTestCase(size_t nRxPorts);

  private:
    void DoRun() override;

    size_t m_nRxPorts; ///< Number of UE ports
};

NrPmSearchMalekiBeamTestCase::NrPmSearchMalekiBeamTestCase(size_t nRxPorts)
    : TestCase("ns3::NrPmSearchMaleki: i11 follows the channel phase with " +
               std::to_string(nRxPorts) + " UE ports"),
      m_nRxPorts(nRxPorts)
{
}

void
NrPmSearchMalekiBeamTestCase::DoRun()
{
    const size_t nTxPorts = 4;
    const size_t nRbs = 32;
    const size_t numI11 = 8;

    for (size_t beam = 0; beam < numI11; beam++)
    {
        const double phase = 2 * M_PI * (beam + 0.5) / numI11;

        NrMimoSignal signal;
        signal.m_chanMat = ComplexMatrixArray(m_nRxPorts, nTxPorts, nRbs);
        signal.m_covMat = NrCovMat(ComplexMatrixArray(m_nRxPorts, m_nRxPorts, nRbs));
        for (size_t rb = 0; rb < nRbs; rb++)
        {
            for (size_t rx = 0; rx < m_nRxPorts; rx++)
            {
                signal.m_covMat(rx, rx, rb) = 0.01;
                for (size_t tx = 0; tx < nTxPorts; tx++)
                {
                    signal.m_chanMat(rx, tx, rb) = std::polar(1.0, rx * phase + tx * 0.4);
                }
            }
        }

        ObjectFactory factory("ns3::NrPmSearchMaleki");
        factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
        auto search = factory.Create<NrPmSearch>();
        search->SetAmc(CreateObject<NrAmc>());
        search->SetGnbParams(true, nTxPorts / 2, 1);
        search->SetUeParams(m_nRxPorts);
        search->SetSubbandSize(4);
        search->InitCodebooks();

        const auto feedback = search->CreateCqiFeedbackMimo(signal, {true, true});
        NS_TEST_EXPECT_MSG_EQ(feedback.m_wbPmi % numI11, beam, "Unexpected i11 for the phase");
    }

    Simulator::Destroy();
}
#endif

#ifdef HAVE_EIGEN3
namespace
{

/**
 * @brief RAII helper that destroys the ns-3 Simulator on scope exit.
 */
struct ScopedSimulatorDestroy
{
    /**
     * Destructor that releases simulator state even on early test assertion exit.
     */
    ~ScopedSimulatorDestroy()
    {
        Simulator::Destroy();
    }
};

/**
 * @brief Construct a deterministic interference-normalized channel matrix with known SVD.
 *
 * Uses orthonormal DFT left and right singular vectors so every TX and RX port has
 * non-zero energy across all asymmetric and symmetric array shapes.
 *
 * @param nRx Number of UE receive ports (rows).
 * @param nTx Number of gNB transmit ports (columns).
 * @param singularValues Singular values in descending order.
 * @param nPages Number of RBs or subbands (pages).
 * @return Interference-normalized channel matrix of shape (nRx, nTx, nPages).
 */
NrIntfNormChanMat
BuildDftSingularChannel(size_t nRx,
                        size_t nTx,
                        const std::vector<double>& singularValues,
                        size_t nPages)
{
    ComplexMatrixArray chan(nRx, nTx, nPages);
    const double rxNorm = 1.0 / std::sqrt(static_cast<double>(nRx));
    const double txNorm = 1.0 / std::sqrt(static_cast<double>(nTx));
    const size_t maxK = std::min({nRx, nTx, singularValues.size()});
    for (size_t p = 0; p < nPages; ++p)
    {
        for (size_t r = 0; r < nRx; ++r)
        {
            for (size_t c = 0; c < nTx; ++c)
            {
                std::complex<double> acc{0.0, 0.0};
                for (size_t k = 0; k < maxK; ++k)
                {
                    const double rxPhase =
                        2.0 * M_PI * static_cast<double>(k * r) / static_cast<double>(nRx);
                    const double txPhase =
                        -2.0 * M_PI * static_cast<double>(k * c) / static_cast<double>(nTx);
                    const auto u = std::polar(rxNorm, rxPhase);
                    const auto vConj = std::polar(txNorm, txPhase);
                    acc += singularValues[k] * u * vConj;
                }
                chan(r, c, p) = acc;
            }
        }
    }
    return NrIntfNormChanMat(chan);
}

/**
 * @brief Build an identity-covariance NrMimoSignal from a channel matrix.
 *
 * @param chan Channel matrix of shape (nRx, nTx, nRbs).
 * @return NrMimoSignal with m_covMat = I_nRx so CalcIntfNormChannel() equals chan.
 */
NrMimoSignal
BuildUnitCovSignal(const ComplexMatrixArray& chan)
{
    const size_t nRx = chan.GetNumRows();
    const size_t nRbs = chan.GetNumPages();
    NrMimoSignal signal;
    signal.m_chanMat = chan;
    signal.m_covMat = NrCovMat(ComplexMatrixArray(nRx, nRx, nRbs));
    for (size_t rb = 0; rb < nRbs; ++rb)
    {
        for (size_t rx = 0; rx < nRx; ++rx)
        {
            signal.m_covMat(rx, rx, rb) = {1.0, 0.0};
        }
    }
    return signal;
}

/**
 * @brief Build a diagonal square Hermitian matrix repeated across pages.
 *
 * @param diagVals Diagonal entries for the N x N matrix.
 * @param nPages Number of pages (subbands).
 * @return Square NrIntfNormChanMat of shape (N, N, nPages).
 */
NrIntfNormChanMat
BuildDiagSquareMat(const std::vector<double>& diagVals, size_t nPages)
{
    const size_t n = diagVals.size();
    ComplexMatrixArray mat(n, n, nPages);
    for (size_t p = 0; p < nPages; ++p)
    {
        for (size_t i = 0; i < n; ++i)
        {
            mat(i, i, p) = {diagVals[i], 0.0};
        }
    }
    return NrIntfNormChanMat(mat);
}

} // namespace

/**
 * @ingroup test
 * @brief NrEesmIrT2 instrument that records the RB-map sizes evaluated by MIMO AMC.
 */
class RecordingEesmIrT2 : public NrEesmIrT2
{
  public:
    /**
     * Get the TypeId of RecordingEesmIrT2.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::RecordingEesmIrT2")
                                .SetParent<NrEesmIrT2>()
                                .AddConstructor<RecordingEesmIrT2>();
        return tid;
    }

    /**
     * Record the RB-map size and delegate MIMO BLER evaluation to NrEesmIrT2.
     *
     * @param mimoChunks Vector of MIMO SINR chunks.
     * @param map Active RB indices evaluated for this transport block.
     * @param size Transport block size in bytes.
     * @param mcs Modulation and coding scheme index.
     * @param rank Number of MIMO layers.
     * @param history HARQ retransmission history.
     * @return Error model output from NrEesmIrT2.
     */
    Ptr<NrErrorModelOutput> GetTbDecodificationStatsMimo(
        const std::vector<MimoSinrChunk>& mimoChunks,
        const std::vector<int>& map,
        uint32_t size,
        uint8_t mcs,
        uint8_t rank,
        const NrErrorModelHistory& history) override
    {
        s_observedRbCounts.push_back(map.size());
        return NrEesmIrT2::GetTbDecodificationStatsMimo(mimoChunks, map, size, mcs, rank, history);
    }

    static std::vector<size_t> s_observedRbCounts; ///< Recorded RB-map sizes per call
};

NS_OBJECT_ENSURE_REGISTERED(RecordingEesmIrT2);

std::vector<size_t> RecordingEesmIrT2::s_observedRbCounts{};

/**
 * @ingroup test
 * @brief Verifies SVD precoder dimensions, unit-power normalization, and ideal search on
 * asymmetric MIMO arrays (4T2R, 8T2R, 8T4R, 2T4R) per 3GPP TS 38.211 Sec. 6.3.1.5 and
 * TS 38.214 Sec. 5.2.2.2.
 */
class NrMimoSvdPrecoderAsymmetricTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrMimoSvdPrecoderAsymmetricTestCase()
        : TestCase("MIMO SVD precoder dimensions and ideal search on asymmetric arrays")
    {
    }

  private:
    void DoRun() override;

    /**
     * Verify ExtractOptimalPrecodingMatrices() dimensions, Gram matrix, and SINR.
     *
     * @param nRx Number of receive ports.
     * @param nTx Number of transmit ports.
     * @param singularValues Channel singular values in descending order.
     * @param rank Target transmission rank.
     * @param nPages Number of pages (subbands/RBs).
     */
    void CheckAsymmetricExtraction(size_t nRx,
                                   size_t nTx,
                                   const std::vector<double>& singularValues,
                                   uint8_t rank,
                                   size_t nPages);

    /**
     * Verify NrPmSearchIdeal::CreateCqiFeedbackMimo() on an asymmetric antenna array.
     *
     * @param nRx Number of receive ports.
     * @param isDualPol Whether the gNB array is dual-polarized.
     * @param n1 Number of horizontal gNB ports per polarization.
     * @param n2 Number of vertical gNB ports per polarization.
     * @param singularValues Channel singular values in descending order.
     */
    void CheckIdealSearchAsymmetric(size_t nRx,
                                    bool isDualPol,
                                    size_t n1,
                                    size_t n2,
                                    const std::vector<double>& singularValues);
};

void
NrMimoSvdPrecoderAsymmetricTestCase::CheckAsymmetricExtraction(
    size_t nRx,
    size_t nTx,
    const std::vector<double>& singularValues,
    uint8_t rank,
    size_t nPages)
{
    const auto chan = BuildDftSingularChannel(nRx, nTx, singularValues, nPages);
    const auto prec = chan.ExtractOptimalPrecodingMatrices(rank);

    // Guard before H * W multiplication so dimension mismatches fail cleanly without asserting.
    NS_TEST_ASSERT_MSG_EQ(prec.GetNumRows(),
                          nTx,
                          "Precoder row count must equal nTx, not nRx");
    NS_TEST_ASSERT_MSG_EQ(prec.GetNumCols(), rank, "Precoder column count must equal rank");
    NS_TEST_ASSERT_MSG_EQ(prec.GetNumPages(), nPages, "Precoder page count must match channel");
    if (prec.GetNumRows() != nTx || prec.GetNumCols() != rank || prec.GetNumPages() != nPages)
    {
        return;
    }

    const auto gram = prec.HermitianTranspose() * prec;
    const double expectedDiag = 1.0 / static_cast<double>(rank);
    for (size_t p = 0; p < nPages; ++p)
    {
        double trace = 0.0;
        for (size_t j = 0; j < rank; ++j)
        {
            const auto diag = gram(j, j, p);
            trace += std::real(diag);
            NS_TEST_EXPECT_MSG_EQ_TOL(std::real(diag),
                                      expectedDiag,
                                      1e-9,
                                      "Column squared norm must equal 1/rank");
            NS_TEST_EXPECT_MSG_EQ_TOL(std::imag(diag),
                                      0.0,
                                      1e-9,
                                      "Gram diagonal must be real");
            for (size_t k = 0; k < rank; ++k)
            {
                if (k != j)
                {
                    NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(gram(j, k, p)),
                                              0.0,
                                              1e-9,
                                              "Precoder columns must be orthogonal");
                }
            }
        }
        NS_TEST_EXPECT_MSG_EQ_TOL(trace,
                                  1.0,
                                  1e-9,
                                  "Total TX power trace(W^H * W) must equal 1.0");
    }

    const auto sinr = chan.ComputeSinrForPrecoding(prec);
    NS_TEST_ASSERT_MSG_EQ(+sinr.GetRank(), +rank, "SINR rank must match precoder rank");
    NS_TEST_ASSERT_MSG_EQ(sinr.GetNumRbs(), nPages, "SINR RB count must match channel pages");
    for (size_t p = 0; p < nPages; ++p)
    {
        for (uint8_t layer = 0; layer < rank; ++layer)
        {
            const double expectedSinr =
                (singularValues[layer] * singularValues[layer]) / static_cast<double>(rank);
            NS_TEST_EXPECT_MSG_EQ_TOL(sinr(layer, p),
                                      expectedSinr,
                                      1e-6,
                                      "Layer SINR must equal sigma_k^2 / rank");
        }
    }
}

void
NrMimoSvdPrecoderAsymmetricTestCase::CheckIdealSearchAsymmetric(
    size_t nRx,
    bool isDualPol,
    size_t n1,
    size_t n2,
    const std::vector<double>& singularValues)
{
    const size_t nTx = isDualPol ? (2 * n1 * n2) : (n1 * n2);
    const size_t nRbs = 32;
    const size_t subbandSize = 4;

    const auto chan = BuildDftSingularChannel(nRx, nTx, singularValues, nRbs);
    const auto signal = BuildUnitCovSignal(chan);

    auto amc = CreateObject<NrAmc>();
    amc->SetErrorModelType(NrEesmIrT2::GetTypeId());

    ObjectFactory factory("ns3::NrPmSearchIdeal");
    factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
    auto search = factory.Create<NrPmSearch>();
    search->SetAmc(amc);
    search->SetGnbParams(isDualPol, n1, n2);
    search->SetUeParams(nRx);
    search->SetSubbandSize(subbandSize);
    search->InitCodebooks();

    const auto feedback = search->CreateCqiFeedbackMimo(signal, {true, true});
    const size_t maxRank = std::min(nRx, nTx);
    NS_TEST_ASSERT_MSG_NE(feedback.m_optPrecMat, nullptr, "Optimal precoder must be populated");
    if (!feedback.m_optPrecMat)
    {
        return;
    }
    NS_TEST_EXPECT_MSG_GT(+feedback.m_rank, 0, "Selected rank must be >= 1");
    NS_TEST_EXPECT_MSG_LT_OR_EQ(+feedback.m_rank,
                                maxRank,
                                "Selected rank must be <= min(nRx, nTx)");
    NS_TEST_EXPECT_MSG_GT(+feedback.m_wbCqi, 0, "Strong asymmetric channel must yield CQI > 0");
    NS_TEST_ASSERT_MSG_EQ(feedback.m_optPrecMat->GetNumRows(),
                          nTx,
                          "Ideal search precoder rows must equal nTx");
    NS_TEST_ASSERT_MSG_EQ(feedback.m_optPrecMat->GetNumCols(),
                          static_cast<size_t>(feedback.m_rank),
                          "Ideal search precoder cols must equal selected rank");
    NS_TEST_ASSERT_MSG_EQ(feedback.m_optPrecMat->GetNumPages(),
                          nRbs,
                          "Ideal search precoder pages must equal nRbs");
    if (feedback.m_optPrecMat->GetNumRows() != nTx ||
        feedback.m_optPrecMat->GetNumCols() != static_cast<size_t>(feedback.m_rank) ||
        feedback.m_optPrecMat->GetNumPages() != nRbs)
    {
        return;
    }

    const auto gram = feedback.m_optPrecMat->HermitianTranspose() * (*feedback.m_optPrecMat);
    for (size_t rb = 0; rb < nRbs; ++rb)
    {
        double trace = 0.0;
        for (size_t l = 0; l < feedback.m_rank; ++l)
        {
            trace += std::real(gram(l, l, rb));
        }
        NS_TEST_EXPECT_MSG_EQ_TOL(trace,
                                  1.0,
                                  1e-9,
                                  "Ideal search precoder must keep unit TX power on every RB");
    }
}

void
NrMimoSvdPrecoderAsymmetricTestCase::DoRun()
{
    ScopedSimulatorDestroy cleanup;

    // 4T2R first: fails cleanly on row-count mismatch before nRx > nTx (2T4R) V-matrix OOB.
    CheckAsymmetricExtraction(2, 4, {12.0, 8.0}, 1, 4);
    CheckAsymmetricExtraction(2, 4, {12.0, 8.0}, 2, 4);
    if (IsStatusFailure())
    {
        return;
    }

    // 8T2R, 8T4R, and 2T4R (nRx > nTx where looping i < m_numRows reads OOB on V).
    CheckAsymmetricExtraction(2, 8, {14.0, 9.0}, 1, 4);
    CheckAsymmetricExtraction(2, 8, {14.0, 9.0}, 2, 4);
    CheckAsymmetricExtraction(4, 8, {15.0, 12.0, 9.0, 6.0}, 1, 4);
    CheckAsymmetricExtraction(4, 8, {15.0, 12.0, 9.0, 6.0}, 2, 4);
    CheckAsymmetricExtraction(4, 8, {15.0, 12.0, 9.0, 6.0}, 3, 4);
    CheckAsymmetricExtraction(4, 8, {15.0, 12.0, 9.0, 6.0}, 4, 4);
    CheckAsymmetricExtraction(4, 2, {12.0, 8.0}, 1, 4);
    CheckAsymmetricExtraction(4, 2, {12.0, 8.0}, 2, 4);

    // End-to-end NrPmSearchIdeal on 4T2R, 8T2R, 8T4R, and 2T4R.
    CheckIdealSearchAsymmetric(2, true, 2, 1, {12.0, 10.0});
    CheckIdealSearchAsymmetric(2, true, 4, 1, {12.0, 10.0});
    CheckIdealSearchAsymmetric(4, true, 4, 1, {14.0, 12.0, 10.0, 8.0});
    CheckIdealSearchAsymmetric(4, false, 2, 1, {12.0, 10.0});
}

/**
 * @ingroup test
 * @brief Verifies 1/sqrt(rank) power normalization in ExtractOptimalPrecodingMatrices()
 * on symmetric MIMO channels per 3GPP TS 38.211 Sec. 6.3.1.5 and TS 38.214 Sec. 5.2.2.2.
 */
class NrMimoSvdPrecoderPowerNormTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrMimoSvdPrecoderPowerNormTestCase()
        : TestCase("MIMO SVD precoder enforces unit TX power normalization")
    {
    }

  private:
    void DoRun() override;
};

void
NrMimoSvdPrecoderPowerNormTestCase::DoRun()
{
    ScopedSimulatorDestroy cleanup;

    const size_t nPorts = 4;
    const size_t nPages = 4;
    const std::vector<double> singularValues{12.0, 9.0, 6.0, 4.0};
    const auto chan = BuildDftSingularChannel(nPorts, nPorts, singularValues, nPages);

    for (uint8_t rank = 1; rank <= nPorts; ++rank)
    {
        const auto prec = chan.ExtractOptimalPrecodingMatrices(rank);
        NS_TEST_ASSERT_MSG_EQ(prec.GetNumRows(), nPorts, "Precoder rows must equal nTx");
        NS_TEST_ASSERT_MSG_EQ(prec.GetNumCols(), static_cast<size_t>(rank), "Cols must equal rank");
        if (prec.GetNumRows() != nPorts || prec.GetNumCols() != static_cast<size_t>(rank))
        {
            continue;
        }

        const auto gram = prec.HermitianTranspose() * prec;
        const double expectedDiag = 1.0 / static_cast<double>(rank);
        for (size_t p = 0; p < nPages; ++p)
        {
            double trace = 0.0;
            for (size_t j = 0; j < rank; ++j)
            {
                trace += std::real(gram(j, j, p));
                NS_TEST_EXPECT_MSG_EQ_TOL(std::real(gram(j, j, p)),
                                          expectedDiag,
                                          1e-9,
                                          "Per-layer precoder power must be 1/rank");
                for (size_t k = 0; k < rank; ++k)
                {
                    if (k != j)
                    {
                        NS_TEST_EXPECT_MSG_EQ_TOL(std::abs(gram(j, k, p)),
                                                  0.0,
                                                  1e-9,
                                                  "Precoder layers must be mutually orthogonal");
                    }
                }
            }
            NS_TEST_EXPECT_MSG_EQ_TOL(trace,
                                      1.0,
                                      1e-9,
                                      "trace(W^H * W) must equal 1.0 without rank power boost");
        }

        const auto sinr = chan.ComputeSinrForPrecoding(prec);
        for (size_t p = 0; p < nPages; ++p)
        {
            for (uint8_t l = 0; l < rank; ++l)
            {
                const double expectedSinr =
                    (singularValues[l] * singularValues[l]) / static_cast<double>(rank);
                NS_TEST_EXPECT_MSG_EQ_TOL(sinr(l, p),
                                          expectedSinr,
                                          1e-6,
                                          "Post-MMSE layer SINR must scale by 1/rank");
            }
        }
    }

    // Power conservation check on equal-eigenvalue 2x2 channel: sum of rank-2 layer SINRs
    // equals rank-1 SINR (no +3.01 dB power creation).
    const auto chan2 = BuildDiagSquareMat({10.0, 10.0}, 1);
    const auto sinrR1 = chan2.ComputeSinrForPrecoding(chan2.ExtractOptimalPrecodingMatrices(1));
    const auto sinrR2 = chan2.ComputeSinrForPrecoding(chan2.ExtractOptimalPrecodingMatrices(2));
    NS_TEST_EXPECT_MSG_EQ_TOL(sinrR2(0, 0) + sinrR2(1, 0),
                              sinrR1(0, 0),
                              1e-6,
                              "Total SNR across rank-2 layers must equal rank-1 SNR");

    // End-to-end NrPmSearchIdeal on symmetric 4x4 channel must preserve unit TX power per RB.
    const size_t nRbs = 32;
    const auto chan4Rbs = BuildDftSingularChannel(4, 4, {14.0, 12.0, 10.0, 8.0}, nRbs);
    const auto signal4 = BuildUnitCovSignal(chan4Rbs);
    auto amc = CreateObject<NrAmc>();
    amc->SetErrorModelType(NrEesmIrT2::GetTypeId());
    ObjectFactory factory("ns3::NrPmSearchIdeal");
    factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
    auto search = factory.Create<NrPmSearch>();
    search->SetAmc(amc);
    search->SetGnbParams(true, 2, 1);
    search->SetUeParams(4);
    search->SetSubbandSize(4);
    search->InitCodebooks();
    const auto fb4 = search->CreateCqiFeedbackMimo(signal4, {true, true});
    NS_TEST_ASSERT_MSG_NE(fb4.m_optPrecMat, nullptr, "Optimal precoder must be populated");
    if (fb4.m_optPrecMat)
    {
        const auto gram4 = fb4.m_optPrecMat->HermitianTranspose() * (*fb4.m_optPrecMat);
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            double trace = 0.0;
            for (size_t l = 0; l < fb4.m_rank; ++l)
            {
                trace += std::real(gram4(l, l, rb));
            }
            NS_TEST_EXPECT_MSG_EQ_TOL(trace,
                                      1.0,
                                      1e-9,
                                      "NrPmSearchIdeal 4x4 precoder must preserve unit TX power");
        }
    }
}

/**
 * @ingroup test
 * @brief Verifies NrPmSearchIdeal::CreateCqiFeedbackMimo() evaluates rank selection on
 * PRB-domain SINR without double-subbanding already-downsampled subband SINR.
 */
class NrPmSearchIdealNoDoubleSubbandingTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrPmSearchIdealNoDoubleSubbandingTestCase()
        : TestCase("NrPmSearchIdeal avoids double-subbanding and ranks on full PRB SINR")
    {
    }

  private:
    void DoRun() override;
};

void
NrPmSearchIdealNoDoubleSubbandingTestCase::DoRun()
{
    ScopedSimulatorDestroy cleanup;

    struct ScopedRecorderClear
    {
        ScopedRecorderClear()
        {
            RecordingEesmIrT2::s_observedRbCounts.clear();
        }

        ~ScopedRecorderClear()
        {
            RecordingEesmIrT2::s_observedRbCounts.clear();
        }
    };

    const size_t nRx = 2;
    const size_t nTx = 2;
    const size_t nRbs = 32;
    const size_t subbandSize = 8; // 3GPP TS 38.214 Table 5.2.1.4-2 valid for 24..72 PRBs (4 SBs)

    // Part A: verify AMC/error-model is never called on already-downsampled nSubbands=4 SINR.
    {
        ScopedRecorderClear recorderGuard;
        const auto flatChan = BuildDiagSquareMat({8.0, 6.0}, nRbs);
        const auto signal = BuildUnitCovSignal(flatChan);

        auto amc = CreateObject<NrAmc>();
        amc->SetErrorModelType(RecordingEesmIrT2::GetTypeId());

        ObjectFactory factory("ns3::NrPmSearchIdeal");
        factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
        auto search = factory.Create<NrPmSearch>();
        search->SetAmc(amc);
        search->SetGnbParams(false, nTx, 1);
        search->SetUeParams(nRx);
        search->SetSubbandSize(subbandSize);
        search->InitCodebooks();

        const auto fb = search->CreateCqiFeedbackMimo(signal, {true, true});
        NS_TEST_EXPECT_MSG_GT(+fb.m_wbCqi, 0, "Flat strong channel must support CQI > 0");
        NS_TEST_ASSERT_MSG_GT(RecordingEesmIrT2::s_observedRbCounts.size(),
                              0,
                              "Error model must be invoked during CQI/rank evaluation");

        for (size_t rbCount : RecordingEesmIrT2::s_observedRbCounts)
        {
            const bool isPrbDomain = (rbCount == nRbs) || (rbCount == subbandSize);
            NS_TEST_EXPECT_MSG_EQ(isPrbDomain,
                                  true,
                                  "NrPmSearchIdeal must not pass downsampled nSubbands SINR "
                                  "(rbCount="
                                      << rbCount << ", expected " << subbandSize << " or " << nRbs
                                      << ") into GetMaxMcsParams");
        }
    }

    // Part B: frequency-selective intra-subband channel where PRB 0 of every 8-PRB subband
    // supports rank 2, while the other 7 PRBs per subband are effectively rank 1.
    // Evaluating rank selection on downsampled subband SINR picks rank 2 and collapses CQI to 0,
    // whereas full-PRB evaluation selects rank 1 with high wideband CQI and TB size.
    {
        ComplexMatrixArray selectiveChan(nRx, nTx, nRbs);
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            selectiveChan(0, 0, rb) = {15.0, 0.0};
            selectiveChan(1, 1, rb) = (rb % subbandSize == 0) ? std::complex<double>{14.0, 0.0}
                                                              : std::complex<double>{0.001, 0.0};
        }
        const auto signal = BuildUnitCovSignal(selectiveChan);

        auto amc = CreateObject<NrAmc>();
        amc->SetErrorModelType(NrEesmIrT2::GetTypeId());

        ObjectFactory factory("ns3::NrPmSearchIdeal");
        factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
        factory.Set("DownsamplingTechnique",
                    EnumValue(NrPmSearch::DownsamplingTechnique::FirstPRB));
        auto search = factory.Create<NrPmSearch>();
        search->SetAmc(amc);
        search->SetGnbParams(false, nTx, 1);
        search->SetUeParams(nRx);
        search->SetSubbandSize(subbandSize);
        search->InitCodebooks();

        const auto fb = search->CreateCqiFeedbackMimo(signal, {true, true});
        NS_TEST_EXPECT_MSG_EQ(+fb.m_rank,
                              1,
                              "Full-PRB rank evaluation must select rank 1 when 28/32 PRBs are "
                              "rank-1");
        NS_TEST_EXPECT_MSG_GT(+fb.m_wbCqi,
                              0,
                              "Rank-1 feedback on strong primary eigenmode must achieve CQI > 0");
        NS_TEST_EXPECT_MSG_GT(fb.m_tbSize, 0, "Selected rank-1 TB size must be positive");
    }
}

/**
 * @ingroup test
 * @brief Verifies Sasaoka and WaterFilling wideband rank selection sort eigenvalues in
 * descending order (handling rank-deficient and permuted channels without NaN) and bound
 * Sasaoka regression coefficients safely for >4 TX ports (8, 16, 32 ports).
 */
class NrMimoRankSelectionEigenOrderingAndPortsTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrMimoRankSelectionEigenOrderingAndPortsTestCase()
        : TestCase("Sasaoka and WaterFilling rank selection sort eigenvalues and bound >4 ports")
    {
    }

  private:
    void DoRun() override;
};

void
NrMimoRankSelectionEigenOrderingAndPortsTestCase::DoRun()
{
    ScopedSimulatorDestroy cleanup;

    // 1. Sasaoka rank selection on rank-deficient and permuted 4x4 channels (4 subbands).
    // Unsorted ComplexEigenSolver eigenvalues reversed naively yield 0/0 = NaN -> rank 0.
    const std::vector<std::vector<double>> rank1Perms{
        {100.0, 0.0, 0.0, 0.0},
        {0.0, 100.0, 0.0, 0.0},
        {0.0, 0.0, 100.0, 0.0},
        {0.0, 0.0, 0.0, 100.0},
    };
    for (const auto& diag : rank1Perms)
    {
        const auto corr = BuildDiagSquareMat(diag, 4);
        NS_TEST_EXPECT_MSG_EQ(+corr.GetSasaokaWidebandRank(),
                              1,
                              "Sasaoka must return rank 1 for any permutation of diag(100,0,0,0)");
    }

    // For [100, 10, 0, 0]: cap1 = log2(101) = 6.6582, cap2 = log2(6) = 2.5850,
    // rankD = 1 + (2.5850/6.6582) * 1.84181129 = 1.7151 -> round = 2.
    const std::vector<std::vector<double>> rank2Perms{
        {100.0, 10.0, 0.0, 0.0},
        {0.0, 0.0, 10.0, 100.0},
        {10.0, 0.0, 100.0, 0.0},
    };
    for (const auto& diag : rank2Perms)
    {
        const auto corr = BuildDiagSquareMat(diag, 4);
        NS_TEST_EXPECT_MSG_EQ(+corr.GetSasaokaWidebandRank(),
                              2,
                              "Sasaoka must be invariant to eigenvalue ordering (expected rank 2)");
    }

    // Non-diagonal rank-1 Hermitian C = H^H * H (single nonzero eigenvalue 100).
    ComplexMatrixArray hRank1(4, 4, 2);
    for (size_t p = 0; p < 2; ++p)
    {
        hRank1(0, 0, p) = {6.0, 0.0};
        hRank1(0, 1, p) = {0.0, 8.0};
    }
    const NrIntfNormChanMat cNonDiagRank1(hRank1.HermitianTranspose() * hRank1);
    NS_TEST_EXPECT_MSG_EQ(+cNonDiagRank1.GetSasaokaWidebandRank(),
                          1,
                          "Sasaoka must return rank 1 on non-diagonal rank-1 Hermitian H^H*H");

    // All-zero channel must not divide 0/0 = NaN and return 0 (Sasaoka) or tie-break to maxRank
    // (WaterFilling).
    const auto cZero = BuildDiagSquareMat({0.0, 0.0, 0.0, 0.0}, 2);
    NS_TEST_EXPECT_MSG_EQ(+cZero.GetSasaokaWidebandRank(),
                          1,
                          "Sasaoka must return minimum valid rank 1 on all-zero channel");
    NS_TEST_EXPECT_MSG_EQ(+cZero.GetWaterfillingWidebandRank(4, 1.0),
                          1,
                          "WaterFilling must return minimum valid rank 1 on all-zero channel");

    // 2. WaterFilling rank selection on rank-deficient and permuted channels.
    for (const auto& diag : rank1Perms)
    {
        const auto corr = BuildDiagSquareMat(diag, 1);
        NS_TEST_EXPECT_MSG_EQ(+corr.GetWaterfillingWidebandRank(4, 1.0),
                              1,
                              "WaterFilling must return rank 1 for any permutation of rank-1 C");
    }

    // For [100, 50, 0, 0] with thr=10:
    // r=1: log2(11)=3.459, r=2: log2(6)+log2(3.5)=4.392 (max), r=3: 3.531, r=4: 2.977.
    const std::vector<std::vector<double>> wfRank2Perms{
        {100.0, 50.0, 0.0, 0.0},
        {0.0, 0.0, 50.0, 100.0},
        {50.0, 0.0, 100.0, 0.0},
    };
    for (const auto& diag : wfRank2Perms)
    {
        const auto corr = BuildDiagSquareMat(diag, 1);
        NS_TEST_EXPECT_MSG_EQ(+corr.GetWaterfillingWidebandRank(4, 10.0),
                              2,
                              "WaterFilling must return rank 2 regardless of eigenvalue order");
    }

    NS_TEST_EXPECT_MSG_EQ(+cNonDiagRank1.GetWaterfillingWidebandRank(4, 1.0),
                          1,
                          "WaterFilling must return rank 1 on non-diagonal rank-1 Hermitian H^H*H");

    // 8x8 rank-1 and rank-2 channels for WaterFilling with maxRank = 4.
    const auto wf8Rank1 = BuildDiagSquareMat({100.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 1);
    const auto wf8Rank2 = BuildDiagSquareMat({100.0, 50.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 1);
    NS_TEST_EXPECT_MSG_EQ(+wf8Rank1.GetWaterfillingWidebandRank(4, 1.0),
                          1,
                          "WaterFilling must select rank 1 on 8-port rank-1 correlation matrix");
    NS_TEST_EXPECT_MSG_EQ(+wf8Rank2.GetWaterfillingWidebandRank(4, 10.0),
                          2,
                          "WaterFilling must select rank 2 on 8-port rank-2 correlation matrix");

    // 3. Sasaoka >4 TX ports (8, 16, 32 ports): must bound coefficients at coeffs.size() == 4
    // without stack buffer over-read UB.
    const auto ref4Full = BuildDiagSquareMat({100.0, 100.0, 100.0, 100.0}, 2);
    const uint8_t expectedFullRank = ref4Full.GetSasaokaWidebandRank();
    NS_TEST_EXPECT_MSG_EQ(+expectedFullRank, 4, "4x4 full-rank 100*I_4 must yield Sasaoka rank 4");

    for (size_t nPorts : {size_t{8}, size_t{16}, size_t{32}})
    {
        std::vector<double> diagR1(nPorts, 0.0);
        diagR1[0] = 100.0;
        const auto cR1 = BuildDiagSquareMat(diagR1, 2);
        NS_TEST_EXPECT_MSG_EQ(+cR1.GetSasaokaWidebandRank(),
                              1,
                              "Sasaoka must return rank 1 for " << nPorts << "-port rank-1 matrix");

        std::vector<double> diagR2(nPorts, 0.0);
        diagR2[0] = 100.0;
        diagR2[1] = 10.0;
        const auto cR2 = BuildDiagSquareMat(diagR2, 2);
        NS_TEST_EXPECT_MSG_EQ(+cR2.GetSasaokaWidebandRank(),
                              2,
                              "Sasaoka must return rank 2 for " << nPorts << "-port rank-2 matrix");

        std::vector<double> diagFull(nPorts, 100.0);
        const auto cFull = BuildDiagSquareMat(diagFull, 2);
        NS_TEST_EXPECT_MSG_EQ(+cFull.GetSasaokaWidebandRank(),
                              +expectedFullRank,
                              "Sasaoka must bound coeffs at 4 for " << nPorts << "-port array");
    }

    // End-to-end 8T4R and 16T4R rank-4 channels through NrPmSearchFast(Sasaoka) and
    // NrPmSearchSasaoka (C = H^H * H has 4 eigenvalues = 400 on ports 0,1 and pol-2 ports).
    struct WidePortConfig
    {
        size_t n1;
        size_t n2;
    };
    const std::vector<WidePortConfig> wideConfigs{{4, 1}, {4, 2}}; // 8 ports and 16 ports
    for (const auto& cfg : wideConfigs)
    {
        const size_t nTx = 2 * cfg.n1 * cfg.n2;
        const size_t nRx = 4;
        const size_t nRbs = 24;
        const size_t subbandSize = 4;
        const size_t half = nTx / 2;

        ComplexMatrixArray chan(nRx, nTx, nRbs);
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            chan(0, 0, rb) = {20.0, 0.0};
            chan(1, 1, rb) = {20.0, 0.0};
            chan(2, half, rb) = {20.0, 0.0};
            chan(3, half + 1, rb) = {20.0, 0.0};
        }
        const auto signal = BuildUnitCovSignal(chan);

        for (const std::string& searchType : {"ns3::NrPmSearchFast", "ns3::NrPmSearchSasaoka"})
        {
            auto amc = CreateObject<NrAmc>();
            amc->SetErrorModelType(NrEesmIrT2::GetTypeId());

            ObjectFactory factory(searchType);
            factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
            factory.Set("RankTechnique", EnumValue(NrPmSearch::RankTechnique::Sasaoka));
            factory.Set("RankLimit", UintegerValue(4));
            auto search = factory.Create<NrPmSearch>();
            search->SetAmc(amc);
            search->SetGnbParams(true, cfg.n1, cfg.n2);
            search->SetUeParams(nRx);
            search->SetSubbandSize(subbandSize);
            search->InitCodebooks();

            const auto fb = search->CreateCqiFeedbackMimo(signal, {true, true});
            NS_TEST_EXPECT_MSG_EQ(+fb.m_rank,
                                  4,
                                  searchType << " with " << nTx
                                             << " TX ports must select rank 4 on rank-4 channel");
            NS_TEST_EXPECT_MSG_GT(+fb.m_wbCqi,
                                  0,
                                  searchType << " with " << nTx << " TX ports must yield CQI > 0");
        }
    }
}

/**
 * @ingroup test
 * @brief Verifies NrPmSearchFast::GetWidebandI1() evaluates wideband i1 using linear SNR
 * (H^H * H) rather than squaring it to (H^H * H)^2 via ComputeMseMimo().
 */
class NrPmSearchFastWidebandI1LinearSnrTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrPmSearchFastWidebandI1LinearSnrTestCase()
        : TestCase("NrPmSearchFast wideband i1 uses linear SNR rather than squared Gram matrix")
    {
    }

  private:
    void DoRun() override;
};

void
NrPmSearchFastWidebandI1LinearSnrTestCase::DoRun()
{
    ScopedSimulatorDestroy cleanup;

    const size_t nRbs = 32;
    const size_t subbandSize = 4;

    // Part A: Rank-1 4T2R (N1=2, N2=1, dualPol=true -> 4 TX ports, 8 wideband i1 beams).
    // e_opt = w(i1=2, i2=0) = 0.5 * [1, j, 1, j]^T has lambda_1 = 100.
    // u = (1/sqrt(2)) * [1, -j, 0, 0]^T (orthogonal to e_opt, |w(6, i2)^H * u|^2 = 0.5) has
    // lambda_2 = 160.
    // Linear SNR: w(2,0)^H C w(2,0) = 100 > w(6,i2)^H C w(6,i2) = 80 => optimal i1 == 2.
    // Squared SNR: w(6,i2)^H C^2 w(6,i2) = 0.5 * 160^2 = 12800 > 100^2 = 10000 => buggy i1 == 6.
    {
        const size_t nRx = 2;
        const size_t nTx = 4;
        const std::vector<std::complex<double>> eOptConj{
            {0.5, 0.0},
            {0.0, -0.5},
            {0.5, 0.0},
            {0.0, -0.5},
        };
        const double invSqrt2 = 1.0 / std::sqrt(2.0);
        const std::vector<std::complex<double>> uConj{
            {invSqrt2, 0.0},
            {0.0, invSqrt2},
            {0.0, 0.0},
            {0.0, 0.0},
        };

        ComplexMatrixArray chan(nRx, nTx, nRbs);
        const double s1 = std::sqrt(100.0);
        const double s2 = std::sqrt(160.0);
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            for (size_t c = 0; c < nTx; ++c)
            {
                chan(0, c, rb) = s1 * eOptConj[c];
                chan(1, c, rb) = s2 * uConj[c];
            }
        }
        const auto signal = BuildUnitCovSignal(chan);

        auto createSearch = [&](const std::string& typeName) {
            auto amc = CreateObject<NrAmc>();
            amc->SetErrorModelType(NrEesmIrT2::GetTypeId());
            ObjectFactory factory(typeName);
            factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
            factory.Set("RankLimit", UintegerValue(1));
            auto search = factory.Create<NrPmSearch>();
            search->SetAmc(amc);
            search->SetGnbParams(true, 2, 1);
            search->SetUeParams(nRx);
            search->SetSubbandSize(subbandSize);
            search->InitCodebooks();
            return search;
        };

        const auto fullFb =
            createSearch("ns3::NrPmSearchFull")->CreateCqiFeedbackMimo(signal, {true, true});
        const auto fastFb =
            createSearch("ns3::NrPmSearchFast")->CreateCqiFeedbackMimo(signal, {true, true});

        NS_TEST_EXPECT_MSG_EQ(fullFb.m_wbPmi, 2, "Ground-truth NrPmSearchFull must pick i1=2");
        NS_TEST_EXPECT_MSG_EQ(+fastFb.m_rank, 1, "Rank-1 search must report rank 1");
        NS_TEST_EXPECT_MSG_EQ(fastFb.m_wbPmi,
                              2,
                              "NrPmSearchFast must select i1=2 under linear SNR (not i1=6 from "
                              "squared SNR)");
        NS_TEST_EXPECT_MSG_GT(+fastFb.m_wbCqi, 0, "Selected rank-1 precoder must achieve CQI > 0");
        NS_TEST_ASSERT_MSG_NE(fastFb.m_optPrecMat, nullptr, "Precoding matrix must be returned");
        if (!fastFb.m_optPrecMat)
        {
            return;
        }

        const auto intfNorm = signal.CalcIntfNormChannel();
        const auto sinr = intfNorm.ComputeSinrForPrecoding(*fastFb.m_optPrecMat);
        NS_TEST_EXPECT_MSG_EQ_TOL(sinr(0, 0),
                                  100.0,
                                  1e-6,
                                  "Optimal wideband beam i1=2 must achieve linear SINR 100.0");
    }

    // Part B: Rank-2 4T4R (N1=2, N2=1, dualPol=true -> 4 TX ports, 16 wideband i1 indices).
    // Orthonormal span of i1=2 (k1=0): q0 = 0.5*[1, j, 1, j]^T, q1 = 0.5*[1, j, -1, -j]^T with
    // lambda_0 = lambda_1 = 10. Orthogonal single-pol mode u_half = (1/sqrt(2))*[1, -j, 0, 0]^T
    // with lambda_2 = 17.
    // Linear SNR: i1=2 gives (5, 5) => cap = 2*log2(6) = 5.1699 > i1=10 (5, 4.25) => 4.9773.
    // Squared SNR: i1=10 gives (50, 72.25) => cap = 11.8672 > i1=2 (50, 50) => 11.3449.
    {
        const size_t nRx = 4;
        const size_t nTx = 4;
        const std::vector<std::complex<double>> q0Conj{
            {0.5, 0.0},
            {0.0, -0.5},
            {0.5, 0.0},
            {0.0, -0.5},
        };
        const std::vector<std::complex<double>> q1Conj{
            {0.5, 0.0},
            {0.0, -0.5},
            {-0.5, 0.0},
            {0.0, 0.5},
        };
        const double invSqrt2 = 1.0 / std::sqrt(2.0);
        const std::vector<std::complex<double>> uHalfConj{
            {invSqrt2, 0.0},
            {0.0, invSqrt2},
            {0.0, 0.0},
            {0.0, 0.0},
        };

        ComplexMatrixArray chan(nRx, nTx, nRbs);
        const double sA = std::sqrt(10.0);
        const double sB = std::sqrt(17.0);
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            for (size_t c = 0; c < nTx; ++c)
            {
                chan(0, c, rb) = sA * q0Conj[c];
                chan(1, c, rb) = sA * q1Conj[c];
                chan(2, c, rb) = sB * uHalfConj[c];
            }
        }
        const auto signal = BuildUnitCovSignal(chan);

        auto amc = CreateObject<NrAmc>();
        amc->SetErrorModelType(NrEesmIrT2::GetTypeId());

        ObjectFactory factory("ns3::NrPmSearchFast");
        factory.Set("CodebookType", TypeIdValue(TypeId::LookupByName("ns3::NrCbTypeOneSp")));
        factory.Set("RankLimit", UintegerValue(2));
        factory.Set("RankTechnique", EnumValue(NrPmSearch::RankTechnique::SVD));
        factory.Set("RankThreshold", DoubleValue(0.0));
        auto search = factory.Create<NrPmSearch>();
        search->SetAmc(amc);
        search->SetGnbParams(true, 2, 1);
        search->SetUeParams(nRx);
        search->SetSubbandSize(subbandSize);
        search->InitCodebooks();

        const auto fastFb = search->CreateCqiFeedbackMimo(signal, {true, true});
        NS_TEST_EXPECT_MSG_EQ(+fastFb.m_rank, 2, "Rank-2 search must select rank 2");
        NS_TEST_EXPECT_MSG_EQ(fastFb.m_wbPmi,
                              2,
                              "NrPmSearchFast must select rank-2 i1=2 under linear SNR (not i1=10 "
                              "from squared SNR)");
        NS_TEST_EXPECT_MSG_GT(+fastFb.m_wbCqi, 0, "Selected rank-2 precoder must achieve CQI > 0");
        NS_TEST_ASSERT_MSG_NE(fastFb.m_optPrecMat, nullptr, "Precoding matrix must be returned");
        if (!fastFb.m_optPrecMat)
        {
            return;
        }

        const auto intfNorm = signal.CalcIntfNormChannel();
        const auto sinr = intfNorm.ComputeSinrForPrecoding(*fastFb.m_optPrecMat);
        const double achievedCap =
            std::log2(1.0 + sinr(0, 0)) + std::log2(1.0 + sinr(1, 0));
        const double expectedCap = 2.0 * std::log2(1.0 + 5.0);
        NS_TEST_EXPECT_MSG_EQ_TOL(achievedCap,
                                  expectedCap,
                                  1e-6,
                                  "Optimal rank-2 wideband i1=2 must achieve capacity 2*log2(6)");
    }
}
#endif

class TestSubband : public TestSuite
{
  public:
    TestSubband()
        : TestSuite("nr-test-subband", Type::UNIT)
    {
        for (auto prbs : {1, 5, 10, 25, 32, 56, 114, 128, 225, 250, 256, 264, 300})
        {
            NrIntfNormChanMat mat(ComplexMatrixArray(10, 10, prbs));
            for (auto sbSize : {1, 2, 3, 4, 5, 7, 8, 16, 20, 31, 32})
            {
                for (bool enforce : {false, true})
                {
                    for (const auto* technique : {"FirstPRB", "RandomPRB", "AveragePRB"})
                    {
                        AddTestCase(new SubbandDimensionsTestCase(mat, sbSize, technique, enforce),
                                    Duration::QUICK);
                    }
                }
            }
        }

        // Now we test for contents of downsampling techniques
        for (size_t prbs : {128, 146})
        {
            auto input = Create<NrIntfNormChanMat>(ComplexMatrixArray(2, 2, prbs));
            // Each page will have all elements with same value (number of page)
            for (size_t i = 0; i < prbs; ++i)
            {
                std::fill_n(input->GetPagePtr(i), 4, i);
            }

            // Now we generate the reference matrix for each case
            for (size_t sbSize : {1, 4, 8, 16, 32})
            {
                // FirstPRB
                auto firstRef = Create<NrIntfNormChanMat>(ComplexMatrixArray(2, 2, prbs));
                for (size_t i = 0; i < prbs; ++i)
                {
                    std::fill_n(firstRef->GetPagePtr(i), 4, (i / sbSize) * sbSize);
                }

                AddTestCase(new SubbandContentsTestCase(input, firstRef, sbSize, "FirstPRB", false),
                            Duration::QUICK);

                // AveragePRB
                auto avgRef = Create<NrIntfNormChanMat>(ComplexMatrixArray(2, 2, prbs));
                auto [num, lastSize, lastStart] = GetNumSbsAndLastSbInfo(prbs, sbSize);
                for (size_t i = 0; i < prbs; i += sbSize)
                {
                    auto* ptr = avgRef->GetPagePtr(i);
                    size_t len = (i != lastStart) ? sbSize : lastSize;
                    std::vector<std::complex<double>> vals(len);
                    std::iota(vals.begin(), vals.end(), i);
                    auto avg = std::reduce(vals.begin(), vals.end()) / double(vals.size());
                    std::fill_n(ptr, 4 * len, avg);
                }

                AddTestCase(new SubbandContentsTestCase(input, avgRef, sbSize, "AveragePRB", false),
                            Duration::QUICK);

                // RandomPRB
                // Different from previous, we pass an empty reference matrix
                // On the test, instead of ensuring equality, we check if
                // random PRBs are within the expected range per sub-band
                auto randomRef = Create<NrIntfNormChanMat>(ComplexMatrixArray(2, 2, prbs));
                AddTestCase(
                    new SubbandContentsTestCase(input, randomRef, sbSize, "RandomPRB", false),
                    Duration::QUICK);
            }
        }
        // The PMI searches need the Eigen MIMO matrices
#ifdef HAVE_EIGEN3
        std::vector<std::string> searchTypes{"ns3::NrPmSearchFull",
                                             "ns3::NrPmSearchFast",
                                             "ns3::NrPmSearchIdeal",
                                             "ns3::NrPmSearchSasaoka"};
#ifdef PMI_MALEKI
        searchTypes.emplace_back("ns3::NrPmSearchMaleki");
#endif
        for (const auto& searchType : searchTypes)
        {
            for (bool updateSb : {true, false})
            {
                AddTestCase(new NrPmSearchSubbandUpdateTestCase(searchType, updateSb),
                            Duration::QUICK);
            }
        }
#ifdef PMI_MALEKI
        AddTestCase(new NrPmSearchMalekiBeamTestCase(4), Duration::QUICK);
        AddTestCase(new NrPmSearchMalekiBeamTestCase(2), Duration::QUICK);
#endif
        AddTestCase(new NrMimoSvdPrecoderAsymmetricTestCase(), Duration::QUICK);
        AddTestCase(new NrMimoSvdPrecoderPowerNormTestCase(), Duration::QUICK);
        AddTestCase(new NrPmSearchIdealNoDoubleSubbandingTestCase(), Duration::QUICK);
        AddTestCase(new NrMimoRankSelectionEigenOrderingAndPortsTestCase(), Duration::QUICK);
        AddTestCase(new NrPmSearchFastWidebandI1LinearSnrTestCase(), Duration::QUICK);
#endif
    }
};

static TestSubband g_TestSubband;

} // namespace ns3
