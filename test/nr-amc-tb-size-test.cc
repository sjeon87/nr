/*
 * Copyright (c) 2026 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Gabriel Ferreira <gabrielcarvfer@gmail.com>
 */

/**
 * @ingroup test
 * @file nr-amc-tb-size-test.cc
 *
 * @brief Test suite for the code block segmentation in NrAmc::CalculateTbSize.
 */

#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/nr-amc.h"
#include "ns3/nr-cb-two-port.h"
#include "ns3/nr-eesm-cc-t1.h"
#include "ns3/nr-eesm-ir-t1.h"
#include "ns3/nr-eesm-ir-t2.h"
#include "ns3/nr-error-model.h"
#include "ns3/nr-lte-mi-error-model.h"
#include "ns3/nr-mac-sched-sap.h"
#include "ns3/nr-mac-scheduler-ofdma-rr.h"
#include "ns3/nr-mimo-matrices.h"
#include "ns3/nr-mimo-signal.h"
#include "ns3/nr-pm-search-full.h"
#include "ns3/nr-spectrum-value-helper.h"
#include "ns3/object-factory.h"
#include "ns3/simulator.h"
#include "ns3/string.h"
#include "ns3/test.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>
#include <vector>

using namespace ns3;

/**
 * @ingroup test
 *
 * @brief Check that NrAmc::CalculateTbSize segments the transport block into
 * the number of code blocks mandated by TS 38.212 Section 5.2.2.
 *
 * The number of code blocks is C = ceil(B / (Kcb - L)), a real-valued
 * division. Sweeping MCS and number of PRBs, the transport block size
 * returned by CalculateTbSize() must equal the payload minus one CRC per
 * resulting code block, with C computed in real arithmetic: an integer
 * division truncates the ratio before ceil is applied, undercounting the
 * code blocks whenever the transport block is not an exact multiple of the
 * code block size (e.g. 590 / 480 must give C = 2, not 1).
 */
class NrAmcTbSizeSegmentationTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     * @param errorModelType The TypeId name of the error model to configure.
     */
    explicit NrAmcTbSizeSegmentationTestCase(const std::string& errorModelType)
        : TestCase("TB size code block segmentation (" + errorModelType + ")"),
          m_errorModelType(errorModelType)
    {
    }

  private:
    void DoRun() override;

    std::string m_errorModelType; //!< Error model to test against
};

void
NrAmcTbSizeSegmentationTestCase::DoRun()
{
    // The TB and CB CRC length used by NrAmc, in bytes (24 bits).
    constexpr uint32_t crcLen = 24 / 8;
    constexpr uint8_t rank = 1;

    auto amc = CreateObject<NrAmc>();
    amc->SetErrorModelType(TypeId::LookupByName(m_errorModelType));
    amc->SetDlMode();

    ObjectFactory emFactory;
    emFactory.SetTypeId(TypeId::LookupByName(m_errorModelType));
    auto errorModel = DynamicCast<NrErrorModel>(emFactory.Create());
    NS_TEST_ASSERT_MSG_NE(errorModel, nullptr, "Could not create the error model");

    // Count the segmentation cases in which integer division would truncate
    // the code block ratio, to make sure the sweep actually exercises the
    // TS 38.212 rounding.
    uint32_t truncatingCases = 0;

    for (uint8_t mcs = 0; mcs <= errorModel->GetMaxMcs(); mcs += 4)
    {
        for (uint32_t nprb = 1; nprb <= 275; nprb += 3)
        {
            const uint32_t payload = amc->GetPayloadSize(mcs, rank, nprb);
            const uint32_t cbSize = errorModel->GetMaxCbSize(payload, mcs);

            uint32_t expected = payload;
            if (payload >= crcLen)
            {
                expected = payload - crcLen;
            }
            if (expected > cbSize)
            {
                // TS 38.212 Section 5.2.2: C = ceil(B / (Kcb - L)), computed
                // with a real-valued division.
                const auto c =
                    static_cast<uint32_t>(std::ceil(static_cast<double>(expected) / cbSize));
                expected = payload - c * crcLen;
                if (payload - crcLen != c * cbSize)
                {
                    truncatingCases++;
                }
            }

            NS_TEST_ASSERT_MSG_EQ(amc->CalculateTbSize(mcs, rank, nprb),
                                  expected,
                                  "Wrong TB size for mcs " << +mcs << " nprb " << nprb
                                                           << " (payload " << payload
                                                           << ", CB size " << cbSize << ")");
        }
    }

    NS_TEST_ASSERT_MSG_GT(truncatingCases,
                          0,
                          "The sweep did not exercise any non-integer code block ratio");
}

namespace
{

/**
 * @brief RAII guard that resets ns-3 simulator and default config on scope exit.
 */
struct AmcTestSimGuard
{
    AmcTestSimGuard()
    {
        Config::Reset();
    }

    ~AmcTestSimGuard()
    {
        Simulator::Destroy();
        Config::Reset();
    }
};

/**
 * @brief Minimal Csched SAP user stub for unit-testing OFDMA scheduling with NrAmc CQI.
 */
class AmcTestCschedSapUser : public NrMacCschedSapUser
{
  public:
    void CschedCellConfigCnf(const CschedCellConfigCnfParameters&) override
    {
    }

    void CschedUeConfigCnf(const CschedUeConfigCnfParameters&) override
    {
    }

    void CschedLcConfigCnf(const CschedLcConfigCnfParameters&) override
    {
    }

    void CschedLcReleaseCnf(const CschedLcReleaseCnfParameters&) override
    {
    }

    void CschedUeReleaseCnf(const CschedUeReleaseCnfParameters&) override
    {
    }

    void CschedUeConfigUpdateInd(const CschedUeConfigUpdateIndParameters&) override
    {
    }

    void CschedCellConfigUpdateInd(const CschedCellConfigUpdateIndParameters&) override
    {
    }
};

/**
 * @brief Minimal Sched SAP user stub with 1 RB per RBG for unit-testing OFDMA scheduling.
 */
class AmcTestSchedSapUser : public NrMacSchedSapUser
{
  public:
    void SchedConfigInd(const SchedConfigIndParameters& params) override
    {
        m_capturedSlots.push_back(params.m_slotAllocInfo);
    }

    Ptr<const SpectrumModel> GetSpectrumModel() const override
    {
        return nullptr;
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return 1;
    }

    uint8_t GetNumHarqProcess() const override
    {
        return 16;
    }

    uint16_t GetBwpId() const override
    {
        return 0;
    }

    uint16_t GetCellId() const override
    {
        return 0;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    void BuildRarList(SlotAllocInfo&) override
    {
    }

    /**
     * @brief Access captured slot allocations emitted via SchedConfigInd.
     *
     * @return Const reference to captured SlotAllocInfo entries.
     */
    const std::vector<SlotAllocInfo>& GetCapturedSlots() const
    {
        return m_capturedSlots;
    }

  private:
    std::vector<SlotAllocInfo> m_capturedSlots; ///< Captured scheduling indications
};

/**
 * @brief Create a configured DL NrAmc object using NrAmc::ErrorModel.
 *
 * @param errorModelType TypeId of the NrErrorModel subclass to install.
 * @return Configured NrAmc object.
 */
Ptr<NrAmc>
CreateTestDlAmc(const TypeId& errorModelType)
{
    auto amc = CreateObject<NrAmc>();
    amc->SetDlMode();
    amc->SetAmcModel(NrAmc::ErrorModel);
    amc->SetErrorModelType(errorModelType);
    return amc;
}

/**
 * @brief Create a flat-SINR NrSinrMatrix of dimensions rank x nRbs.
 *
 * @param rank Number of MIMO layers.
 * @param nRbs Number of resource blocks.
 * @param sinrLinear Linear SINR value assigned to every element.
 * @return Constructed NrSinrMatrix.
 */
NrSinrMatrix
CreateFlatSinrMatrix(uint8_t rank, size_t nRbs, double sinrLinear)
{
    NrSinrMatrix mat(rank, nRbs);
    for (uint8_t r = 0; r < rank; ++r)
    {
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            mat(r, rb) = sinrLinear;
        }
    }
    return mat;
}

/**
 * @brief Create a flat-SINR SpectrumValue with nRbs bands.
 *
 * @param nRbs Number of resource blocks.
 * @param sinrLinear Linear SINR value assigned to every RB.
 * @return Constructed SpectrumValue.
 */
SpectrumValue
CreateFlatSinrSpectrumValue(size_t nRbs, double sinrLinear)
{
    auto model = NrSpectrumValueHelper::GetSpectrumModel(nRbs, 2.0e9, 15e3);
    SpectrumValue sinr(model);
    sinr = sinrLinear;
    return sinr;
}

} // namespace

/**
 * @ingroup test
 *
 * @brief Verify NrAmc subband MCS and CQI when nRbs is an exact multiple of subbandSize.
 *
 * Per 3GPP TS 38.214 Sec. 5.2.1.4 and 5.2.2.5, when nRbs % subbandSize == 0 (such as
 * 52 RBs / sb=4 in 10 MHz NR/NTN, 24, 48, 100 RBs / sb=4, 104 RBs / sb=8, or 12 RBs / sb=1),
 * the last subband contains subbandSize PRBs (not 0 PRBs) and must not be zeroed or blackholed.
 */
class NrAmcLastSubbandExactMultipleTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrAmcLastSubbandExactMultipleTestCase()
        : TestCase("NrAmc last subband MCS and CQI on exact-multiple bandwidths (TS 38.214)")
    {
    }

  private:
    void DoRun() override;
};

void
NrAmcLastSubbandExactMultipleTestCase::DoRun()
{
    AmcTestSimGuard simGuard;

    const std::vector<std::pair<size_t, size_t>> configs = {
        {12, 1},
        {24, 4},
        {48, 4},
        {52, 4},
        {100, 4},
        {104, 8},
    };
    const std::vector<TypeId> errorModels = {
        NrEesmIrT1::GetTypeId(),
        NrEesmIrT2::GetTypeId(),
    };
    const double highSinrLin = std::pow(10.0, 20.0 / 10.0);

    for (const auto& emTid : errorModels)
    {
        auto amc = CreateTestDlAmc(emTid);
        for (const auto& [nRbs, sbSize] : configs)
        {
            const size_t expectedSbs = nRbs / sbSize;
            for (uint8_t rank : {uint8_t{1}, uint8_t{2}})
            {
                const auto sinrMat = CreateFlatSinrMatrix(rank, nRbs, highSinrLin);
                const auto sbMcs = amc->GetSbMcs(sbSize, sinrMat);
                const auto params = amc->GetMaxMcsParams(sinrMat, sbSize);

                NS_TEST_ASSERT_MSG_EQ(sbMcs.size(),
                                      expectedSbs,
                                      "Unexpected subband MCS vector size for nRbs="
                                          << nRbs << ", sb=" << sbSize);
                NS_TEST_ASSERT_MSG_EQ(params.sbCqis.size(),
                                      expectedSbs,
                                      "Unexpected subband CQI vector size for nRbs="
                                          << nRbs << ", sb=" << sbSize);
                NS_TEST_EXPECT_MSG_GT(+sbMcs.front(),
                                      0,
                                      "Expected positive MCS on first subband at 20 dB");
                NS_TEST_EXPECT_MSG_EQ(+sbMcs.back(),
                                      +sbMcs.front(),
                                      "Last subband MCS zeroed/mismatched for "
                                          << emTid.GetName() << " nRbs=" << nRbs
                                          << " sb=" << sbSize << " rank=" << +rank);
                NS_TEST_EXPECT_MSG_GT(+params.sbCqis.back(),
                                      0,
                                      "Last subband CQI must not be zero at 20 dB for nRbs="
                                          << nRbs << " sb=" << sbSize);
                NS_TEST_EXPECT_MSG_EQ(+params.sbCqis.back(),
                                      +params.sbCqis.front(),
                                      "Last subband CQI must equal first subband CQI on flat SINR "
                                      "for "
                                          << emTid.GetName() << " nRbs=" << nRbs
                                          << " sb=" << sbSize << " rank=" << +rank);
            }
        }
    }

    // Frequency-selective 52-RB / sb=4 check: moderate SINR on [0, 48), high SINR on last SB [48, 52)
    {
        auto amc = CreateTestDlAmc(NrEesmIrT1::GetTypeId());
        const double modSinrLin = std::pow(10.0, 5.0 / 10.0);
        const double peakSinrLin = std::pow(10.0, 25.0 / 10.0);
        NrSinrMatrix sinrMat(1, 52);
        for (size_t rb = 0; rb < 52; ++rb)
        {
            sinrMat(0, rb) = (rb < 48) ? modSinrLin : peakSinrLin;
        }
        const auto sbMcs = amc->GetSbMcs(4, sinrMat);
        const auto params = amc->GetMaxMcsParams(sinrMat, 4);
        NS_TEST_ASSERT_MSG_EQ(sbMcs.size(), 13u, "Expected 13 subbands for 52 RBs / sb=4");
        NS_TEST_EXPECT_MSG_EQ(+sbMcs.back(),
                              amc->GetMaxMcs(),
                              "Last subband [48, 52) at 25 dB must achieve max MCS");
        NS_TEST_EXPECT_MSG_EQ(+params.sbCqis.back(),
                              15,
                              "Last subband [48, 52) at 25 dB must achieve CQI 15");
        NS_TEST_EXPECT_MSG_GT(+params.sbCqis.back(),
                              +params.sbCqis.front(),
                              "Last subband CQI at 25 dB must exceed 5 dB first subband CQI");
    }

    // End-to-end NrPmSearchFull check with SubbandCqiClamping=false on 52 RBs / sb=4
    {
        const size_t nRbs = 52;
        const size_t sbSize = 4;
        NrMimoSignal signal;
        signal.m_chanMat = ComplexMatrixArray(2, 2, nRbs);
        signal.m_covMat = NrCovMat(ComplexMatrixArray(2, 2, nRbs));
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            signal.m_chanMat(0, 0, rb) = 10.0;
            signal.m_chanMat(1, 1, rb) = 10.0;
            signal.m_covMat(0, 0, rb) = 1.0;
            signal.m_covMat(1, 1, rb) = 1.0;
        }

        ObjectFactory factory("ns3::NrPmSearchFull");
        factory.Set("CodebookType", TypeIdValue(NrCbTwoPort::GetTypeId()));
        factory.Set("SubbandCqiClamping", BooleanValue(false));
        factory.Set("RankLimit", UintegerValue(2));
        auto pmSearch = factory.Create<NrPmSearch>();
        pmSearch->SetAmc(CreateTestDlAmc(NrEesmIrT1::GetTypeId()));
        pmSearch->SetGnbParams(true, 1, 1);
        pmSearch->SetUeParams(2);
        pmSearch->SetSubbandSize(sbSize);
        pmSearch->InitCodebooks();

        const auto fb = pmSearch->CreateCqiFeedbackMimo(signal, {true, true});
        NS_TEST_ASSERT_MSG_EQ(fb.m_sbCqis.size(),
                              13u,
                              "NrPmSearchFull must report 13 subband CQIs for 52 RBs / sb=4");
        NS_TEST_EXPECT_MSG_GT(+fb.m_sbCqis.back(),
                              0,
                              "NrPmSearchFull last subband CQI must not be blackholed when "
                              "SubbandCqiClamping=false");
        NS_TEST_EXPECT_MSG_EQ(+fb.m_sbCqis.back(),
                              +fb.m_sbCqis.front(),
                              "NrPmSearchFull last subband CQI must match first subband on flat "
                              "channel");
        pmSearch->Dispose();
    }
}

/**
 * @ingroup test
 *
 * @brief Verify NrAmc indexes the true trailing PRBs on partial last subbands (nRbs % sb != 0).
 *
 * When nRbs % subbandSize != 0 (e.g., 50 RBs / sb=4 -> last subband [48, 50), 106 RBs / sb=8 ->
 * [104, 106), 25 RBs / sb=4 -> [24, 25)), subband extraction must read PRBs starting at
 * sbIndex * subbandSize, not sbIndex * lastSubbandSize.
 */
class NrAmcPartialLastSubbandIndexingTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrAmcPartialLastSubbandIndexingTestCase()
        : TestCase("NrAmc partial last subband PRB indexing (nRbs mod sb != 0)")
    {
    }

  private:
    void DoRun() override;
};

void
NrAmcPartialLastSubbandIndexingTestCase::DoRun()
{
    AmcTestSimGuard simGuard;

    const double lowSinrLin = std::pow(10.0, -20.0 / 10.0);
    const double highSinrLin = std::pow(10.0, 35.0 / 10.0);

    const std::vector<std::pair<size_t, size_t>> partialConfigs = {
        {50, 4},  // 13 subbands; last SB is [48, 50), buggy index reads [24, 26)
        {106, 8}, // 14 subbands; last SB is [104, 106), buggy index reads [26, 28)
        {25, 4},  // 7 subbands; last SB is [24, 25), buggy index reads [6, 7)
    };

    for (const auto& emTid : {NrEesmIrT1::GetTypeId(), NrEesmIrT2::GetTypeId()})
    {
        auto amc = CreateTestDlAmc(emTid);
        for (const auto& [nRbs, sbSize] : partialConfigs)
        {
            const size_t nSbs = (nRbs + sbSize - 1) / sbSize;
            const size_t lastSbStart = (nSbs - 1) * sbSize;

            // Direction 1: all earlier PRBs (including buggy offset) are -20 dB, last SB is +35 dB
            {
                NrSinrMatrix sinrMat(1, nRbs);
                for (size_t rb = 0; rb < nRbs; ++rb)
                {
                    sinrMat(0, rb) = (rb < lastSbStart) ? lowSinrLin : highSinrLin;
                }
                const auto sbMcs = amc->GetSbMcs(sbSize, sinrMat);
                const auto params = amc->GetMaxMcsParams(sinrMat, sbSize);

                NS_TEST_ASSERT_MSG_EQ(sbMcs.size(), nSbs, "Unexpected subband count");
                NS_TEST_ASSERT_MSG_EQ(params.sbCqis.size(), nSbs, "Unexpected subband CQI count");
                for (size_t sb = 0; sb < nSbs - 1; ++sb)
                {
                    NS_TEST_EXPECT_MSG_EQ(+sbMcs[sb],
                                          0,
                                          "Low-SINR subband " << sb << " must yield MCS 0");
                    NS_TEST_EXPECT_MSG_EQ(+params.sbCqis[sb],
                                          0,
                                          "Low-SINR subband " << sb << " must yield CQI 0");
                }
                NS_TEST_EXPECT_MSG_EQ(+sbMcs.back(),
                                      amc->GetMaxMcs(),
                                      "Partial last subband [" << lastSbStart << ", " << nRbs
                                                               << ") at +35 dB must read trailing "
                                                                  "PRBs and achieve max MCS ("
                                                               << emTid.GetName() << ")");
                NS_TEST_EXPECT_MSG_EQ(+params.sbCqis.back(),
                                      15,
                                      "Partial last subband [" << lastSbStart << ", " << nRbs
                                                               << ") at +35 dB must achieve CQI 15");
            }

            // Direction 2 (mirror): all earlier PRBs are +35 dB, last partial SB is -20 dB
            {
                NrSinrMatrix sinrMat(1, nRbs);
                for (size_t rb = 0; rb < nRbs; ++rb)
                {
                    sinrMat(0, rb) = (rb < lastSbStart) ? highSinrLin : lowSinrLin;
                }
                const auto sbMcs = amc->GetSbMcs(sbSize, sinrMat);
                const auto params = amc->GetMaxMcsParams(sinrMat, sbSize);

                NS_TEST_ASSERT_MSG_EQ(sbMcs.size(), nSbs, "Unexpected subband count");
                NS_TEST_EXPECT_MSG_EQ(+sbMcs.front(),
                                      amc->GetMaxMcs(),
                                      "High-SINR first subband must achieve max MCS");
                NS_TEST_EXPECT_MSG_EQ(+sbMcs.back(),
                                      0,
                                      "Partial last subband [" << lastSbStart << ", " << nRbs
                                                               << ") at -20 dB must reflect low "
                                                                  "SINR, not interior PRBs ("
                                                               << emTid.GetName() << ")");
                NS_TEST_EXPECT_MSG_EQ(+params.sbCqis.back(),
                                      0,
                                      "Partial last subband [" << lastSbStart << ", " << nRbs
                                                               << ") at -20 dB must report CQI 0");
            }
        }
    }

    // Rank-2 partial last subband check (50 RBs / sb=4): layer 1 degraded only on [48, 50)
    {
        auto amc = CreateTestDlAmc(NrEesmIrT1::GetTypeId());
        NrSinrMatrix sinrMat(2, 50);
        for (size_t rb = 0; rb < 50; ++rb)
        {
            sinrMat(0, rb) = highSinrLin;
            sinrMat(1, rb) = (rb < 48) ? highSinrLin : lowSinrLin;
        }
        NrSinrMatrix standaloneLastSb(2, 2);
        for (size_t rb = 0; rb < 2; ++rb)
        {
            standaloneLastSb(0, rb) = highSinrLin;
            standaloneLastSb(1, rb) = lowSinrLin;
        }
        const auto sbMcs = amc->GetSbMcs(4, sinrMat);
        const uint8_t refLastSbMcs = amc->GetMcs(standaloneLastSb);
        NS_TEST_ASSERT_MSG_EQ(sbMcs.size(), 13u, "Expected 13 subbands for 50 RBs / sb=4");
        NS_TEST_ASSERT_MSG_LT(+refLastSbMcs,
                              +sbMcs.front(),
                              "Precondition: degraded layer 1 on [48, 50) must lower MCS");
        NS_TEST_EXPECT_MSG_EQ(+sbMcs.back(),
                              +refLastSbMcs,
                              "Rank-2 partial last subband must copy both layers from [48, 50)");
    }
}

/**
 * @ingroup test
 *
 * @brief Verify subband TBLER evaluation uses the subband PRB count, not wideband PRB count.
 *
 * Per 3GPP TS 38.214 Sec. 5.2.2.5, the CSI reference resource for a subband CQI consists only
 * of the PRBs belonging to that subband. Consequently, evaluating a subband of length k within
 * an nRbs wideband SINR matrix must yield the same MCS and CQI as evaluating a standalone
 * k-PRB matrix with identical per-RB SINR values.
 */
class NrAmcSubbandTbSizePrbCountTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrAmcSubbandTbSizePrbCountTestCase()
        : TestCase("NrAmc subband TB size uses subband PRB count (TS 38.214 Sec. 5.2.2.5)")
    {
    }

  private:
    void DoRun() override;
};

void
NrAmcSubbandTbSizePrbCountTestCase::DoRun()
{
    AmcTestSimGuard simGuard;

    // 1. Full 4-PRB subbands inside a 52-PRB carrier at 3.7 dB:
    //    both NrEesmIrT1 (sb MCS 6 / CQI 5 vs wb MCS 5 / CQI 4) and
    //    NrEesmIrT2 (sb MCS 3 / CQI 3 vs wb MCS 2 / CQI 2) diverge between 4 PRBs and 52 PRBs.
    const double fullSbSinrLin = std::pow(10.0, 3.7 / 10.0);
    for (const auto& emTid : {NrEesmIrT1::GetTypeId(), NrEesmIrT2::GetTypeId()})
    {
        auto amc = CreateTestDlAmc(emTid);
        const auto wbMat = CreateFlatSinrMatrix(1, 52, fullSbSinrLin);
        const auto sbStandalone = CreateFlatSinrMatrix(1, 4, fullSbSinrLin);

        const uint8_t expectedWbMcs = amc->GetMcs(wbMat);
        const uint8_t expectedSbMcs = amc->GetMcs(sbStandalone);
        const auto expectedSbParams = amc->GetMaxMcsParams(sbStandalone, 4);

        NS_TEST_ASSERT_MSG_NE(+expectedWbMcs,
                              +expectedSbMcs,
                              "Precondition failed: 3.7 dB must distinguish 4-PRB vs 52-PRB MCS ("
                                  << emTid.GetName() << ")");

        const auto sbMcs = amc->GetSbMcs(4, wbMat);
        const auto params = amc->GetMaxMcsParams(wbMat, 4);

        NS_TEST_ASSERT_MSG_EQ(sbMcs.size(), 13u, "Expected 13 subbands for 52 RBs / sb=4");
        NS_TEST_ASSERT_MSG_EQ(params.sbCqis.size(), 13u, "Expected 13 subband CQIs");
        NS_TEST_EXPECT_MSG_EQ(+params.mcs,
                              +expectedWbMcs,
                              "Wideband MCS must still use wideband 52-PRB reference resource");
        NS_TEST_EXPECT_MSG_EQ(params.tbSize,
                              amc->CalculateTbSize(expectedWbMcs,
                                                   1,
                                                   52 * NrAmc::NR_AMC_NUM_SYMBOLS_DEFAULT),
                              "Wideband tbSize must use all 52 PRBs");

        for (size_t sb = 0; sb < sbMcs.size(); ++sb)
        {
            NS_TEST_EXPECT_MSG_EQ(+sbMcs[sb],
                                  +expectedSbMcs,
                                  "Subband " << sb << " MCS must use 4 subband PRBs, not 52 "
                                             << "wideband PRBs (" << emTid.GetName() << ")");
            NS_TEST_EXPECT_MSG_EQ(+params.sbCqis[sb],
                                  +expectedSbParams.wbCqi,
                                  "Subband " << sb << " CQI must match standalone 4-PRB CQI ("
                                             << emTid.GetName() << ")");
        }
    }

    // 2. Partial 2-PRB last subband inside a 50-PRB carrier (sb=4) at 2.5 dB:
    //    standalone 2-PRB MCS differs from both 4-PRB and 50-PRB MCS on T1 and T2.
    const double partialSbSinrLin = std::pow(10.0, 2.5 / 10.0);
    for (const auto& emTid : {NrEesmIrT1::GetTypeId(), NrEesmIrT2::GetTypeId()})
    {
        auto amc = CreateTestDlAmc(emTid);
        const auto wbMat50 = CreateFlatSinrMatrix(1, 50, partialSbSinrLin);
        const auto sb4Standalone = CreateFlatSinrMatrix(1, 4, partialSbSinrLin);
        const auto sb2Standalone = CreateFlatSinrMatrix(1, 2, partialSbSinrLin);

        const uint8_t mcs50 = amc->GetMcs(wbMat50);
        const uint8_t mcs4 = amc->GetMcs(sb4Standalone);
        const uint8_t mcs2 = amc->GetMcs(sb2Standalone);

        NS_TEST_ASSERT_MSG_NE(+mcs2,
                              +mcs50,
                              "Precondition failed: 2.5 dB must distinguish 2-PRB vs 50-PRB MCS ("
                                  << emTid.GetName() << ")");
        NS_TEST_ASSERT_MSG_NE(+mcs2,
                              +mcs4,
                              "Precondition failed: 2.5 dB must distinguish 2-PRB vs 4-PRB MCS ("
                                  << emTid.GetName() << ")");

        const auto sbMcs = amc->GetSbMcs(4, wbMat50);
        NS_TEST_ASSERT_MSG_EQ(sbMcs.size(), 13u, "Expected 13 subbands for 50 RBs / sb=4");
        for (size_t sb = 0; sb < 12; ++sb)
        {
            NS_TEST_EXPECT_MSG_EQ(+sbMcs[sb],
                                  +mcs4,
                                  "Full subband " << sb << " must match 4-PRB MCS ("
                                                  << emTid.GetName() << ")");
        }
        NS_TEST_EXPECT_MSG_EQ(+sbMcs.back(),
                              +mcs2,
                              "Partial last subband (2 PRBs) must evaluate TBLER using 2 PRBs, "
                              "not 4 or 50 PRBs ("
                                  << emTid.GetName() << ")");
    }
}

/**
 * @ingroup test
 *
 * @brief Verify SISO and MIMO CQI reporting at the MCS 0 pass/fail boundary (TS 38.214 Sec. 5.2.2.1).
 *
 * When MCS 0 meets target BLER <= 0.1 while MCS 1 fails (BLER > 0.1), both
 * NrAmc::CreateCqiFeedbackSiso() and NrAmc::GetMaxMcsParams() must report the non-zero CQI
 * corresponding to MCS 0 (CQI 2 for Table 1, CQI 1 for Table 2 and NrLteMiErrorModel) rather
 * than CQI 0 ("out of range"). When MCS 0 itself fails (BLER > 0.1), CQI 0 must still be reported.
 */
class NrAmcMcs0BoundaryCqiTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrAmcMcs0BoundaryCqiTestCase()
        : TestCase("NrAmc MCS 0 pass vs out-of-range CQI boundary (TS 38.214 Sec. 5.2.2.1)")
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Verify SISO CreateCqiFeedbackSiso behavior for one error model at MCS 0 pass and fail.
     *
     * @param emTid Error model TypeId.
     * @param mcs0PassSinrLin Linear SINR where MCS 0 passes (BLER <= 0.1) and MCS 1 fails.
     * @param expectedPassCqi Expected non-zero CQI when MCS 0 passes.
     */
    void VerifySisoBoundary(const TypeId& emTid,
                            size_t nRbs,
                            double mcs0PassSinrLin,
                            uint8_t expectedPassCqi);
};

void
NrAmcMcs0BoundaryCqiTestCase::VerifySisoBoundary(const TypeId& emTid,
                                                 size_t nRbs,
                                                 double mcs0PassSinrLin,
                                                 uint8_t expectedPassCqi)
{
    auto amc = CreateTestDlAmc(emTid);
    ObjectFactory emFactory;
    emFactory.SetTypeId(emTid);
    auto em = emFactory.Create<NrErrorModel>();
    NS_TEST_ASSERT_MSG_NE(em, nullptr, "Failed to create error model " << emTid.GetName());

    std::vector<int> rbMap(nRbs);
    std::iota(rbMap.begin(), rbMap.end(), 0);
    const NrErrorModel::NrErrorModelHistory emptyHist;

    // 1. MCS 0 passes (BLER <= 0.1), MCS 1 fails (BLER > 0.1)
    const SpectrumValue passSinr = CreateFlatSinrSpectrumValue(nRbs, mcs0PassSinrLin);
    const double tbler0 =
        em->GetTbDecodificationStats(passSinr, rbMap, amc->CalculateTbSize(0, 1, nRbs), 0, emptyHist)
            ->m_tbler;
    const double tbler1 =
        em->GetTbDecodificationStats(passSinr, rbMap, amc->CalculateTbSize(1, 1, nRbs), 1, emptyHist)
            ->m_tbler;
    NS_TEST_ASSERT_MSG_LT_OR_EQ(tbler0,
                                0.1,
                                "Precondition: MCS 0 must pass (BLER <= 0.1) for "
                                    << emTid.GetName());
    NS_TEST_ASSERT_MSG_GT(tbler1,
                          0.1,
                          "Precondition: MCS 1 must fail (BLER > 0.1) for " << emTid.GetName());

    uint8_t mcs = 255;
    const uint8_t cqi = amc->CreateCqiFeedbackSiso(passSinr, mcs);
    NS_TEST_EXPECT_MSG_EQ(+mcs, 0, "SISO MCS must be 0 when only MCS 0 passes");
    NS_TEST_EXPECT_MSG_EQ(+cqi,
                          +expectedPassCqi,
                          "CreateCqiFeedbackSiso must report non-zero CQI "
                              << +expectedPassCqi << " when MCS 0 passes for " << emTid.GetName());
    NS_TEST_EXPECT_MSG_EQ(+amc->GetMcsFromCqi(cqi),
                          0,
                          "Reported CQI for MCS 0 must map back to MCS 0");

    // 2. Out of range (-20 dB): MCS 0 fails (BLER > 0.1) -> must report CQI 0
    const SpectrumValue failSinr =
        CreateFlatSinrSpectrumValue(nRbs, std::pow(10.0, -20.0 / 10.0));
    const double tbler0Fail =
        em->GetTbDecodificationStats(failSinr, rbMap, amc->CalculateTbSize(0, 1, nRbs), 0, emptyHist)
            ->m_tbler;
    NS_TEST_ASSERT_MSG_GT(tbler0Fail,
                          0.1,
                          "Precondition: MCS 0 must fail at -20 dB for " << emTid.GetName());

    uint8_t failMcs = 255;
    const uint8_t failCqi = amc->CreateCqiFeedbackSiso(failSinr, failMcs);
    NS_TEST_EXPECT_MSG_EQ(+failMcs, 0, "SISO MCS must be 0 when MCS 0 fails");
    NS_TEST_EXPECT_MSG_EQ(+failCqi,
                          0,
                          "CreateCqiFeedbackSiso must report CQI 0 (out of range) when MCS 0 fails "
                          "for "
                              << emTid.GetName());
}

void
NrAmcMcs0BoundaryCqiTestCase::DoRun()
{
    AmcTestSimGuard simGuard;

    // Part A: SISO path (CreateCqiFeedbackSiso) across T1, T2, and NrLteMiErrorModel
    VerifySisoBoundary(NrEesmIrT1::GetTypeId(), 52, std::pow(10.0, -0.25 / 10.0), 2);
    VerifySisoBoundary(NrEesmIrT2::GetTypeId(), 52, 1.0, 1); // 0.0 dB
    VerifySisoBoundary(NrLteMiErrorModel::GetTypeId(), 100, 0.27, 1);

    const double outOfRangeLin = std::pow(10.0, -20.0 / 10.0);

    // Part B: MIMO wideband & subband path (GetMaxMcsParams / GetWbCqiFromMcs) - Table 1
    {
        auto amc = CreateTestDlAmc(NrEesmIrT1::GetTypeId());

        // -0.7 dB: 52-RB wideband passes MCS 0 and fails MCS 1 -> wbCqi == 2
        const auto wbOnlyMat = CreateFlatSinrMatrix(1, 52, std::pow(10.0, -0.7 / 10.0));
        const auto wbOnlyParams = amc->GetMaxMcsParams(wbOnlyMat, 4);
        NS_TEST_EXPECT_MSG_EQ(+wbOnlyParams.mcs, 0, "T1 MIMO wideband MCS must be 0 at -0.7 dB");
        NS_TEST_EXPECT_MSG_EQ(+wbOnlyParams.wbCqi,
                              2,
                              "T1 MIMO wbCqi must be 2 (not 0) when MCS 0 succeeds at -0.7 dB");

        // -0.25 dB: 4-RB subbands pass MCS 0 and fail MCS 1 -> all 13 sbCqis == 2
        const double sbPassSinrLin = std::pow(10.0, -0.25 / 10.0);
        NS_TEST_ASSERT_MSG_EQ(+amc->GetMcs(CreateFlatSinrMatrix(1, 4, sbPassSinrLin)),
                              0,
                              "Precondition: standalone 4-RB T1 matrix at -0.25 dB must yield "
                              "MCS 0");
        const auto sbPassMat = CreateFlatSinrMatrix(1, 52, sbPassSinrLin);
        const auto sbPassMcs = amc->GetSbMcs(4, sbPassMat);
        const auto sbPassParams = amc->GetMaxMcsParams(sbPassMat, 4);
        NS_TEST_ASSERT_MSG_EQ(sbPassParams.sbCqis.size(), 13u, "Expected 13 subbands");
        for (size_t sb = 0; sb < 13; ++sb)
        {
            NS_TEST_EXPECT_MSG_EQ(+sbPassMcs[sb], 0, "T1 4-RB subband MCS must be 0 at -0.25 dB");
            NS_TEST_EXPECT_MSG_EQ(+sbPassParams.sbCqis[sb],
                                  2,
                                  "T1 subband " << sb
                                                << " CQI must be 2 (not 0) when MCS 0 succeeds");
        }

        // -20 dB: out of range -> wbCqi == 0 and all sbCqis == 0
        const auto failMat = CreateFlatSinrMatrix(1, 52, outOfRangeLin);
        const auto failParams = amc->GetMaxMcsParams(failMat, 4);
        NS_TEST_EXPECT_MSG_EQ(+failParams.mcs, 0, "T1 out-of-range MCS must be 0");
        NS_TEST_EXPECT_MSG_EQ(+failParams.wbCqi,
                              0,
                              "T1 out-of-range wbCqi must remain 0 when MCS 0 fails");
        for (size_t sb = 0; sb < failParams.sbCqis.size(); ++sb)
        {
            NS_TEST_EXPECT_MSG_EQ(+failParams.sbCqis[sb],
                                  0,
                                  "T1 out-of-range subband " << sb << " CQI must remain 0");
        }
    }

    // Part C: MIMO wideband & subband path - Table 2 (0.0 dB hits MCS 0 only for 52 RBs and 4 RBs)
    {
        auto amc = CreateTestDlAmc(NrEesmIrT2::GetTypeId());

        const auto passMat = CreateFlatSinrMatrix(1, 52, 1.0); // 0.0 dB
        const auto passParams = amc->GetMaxMcsParams(passMat, 4);
        NS_TEST_EXPECT_MSG_EQ(+passParams.mcs, 0, "T2 MIMO wideband MCS must be 0 at 0.0 dB");
        NS_TEST_EXPECT_MSG_EQ(+passParams.wbCqi,
                              1,
                              "T2 MIMO wbCqi must be 1 (not 0) when MCS 0 succeeds at 0.0 dB");
        NS_TEST_ASSERT_MSG_EQ(passParams.sbCqis.size(), 13u, "Expected 13 subbands");
        for (size_t sb = 0; sb < 13; ++sb)
        {
            NS_TEST_EXPECT_MSG_EQ(+passParams.sbCqis[sb],
                                  1,
                                  "T2 subband " << sb
                                                << " CQI must be 1 (not 0) when MCS 0 succeeds");
        }

        // Mixed subbands on 52 RBs / sb=4:
        // SB 0: -20 dB (out of range -> CQI 0)
        // SB 1 & SB 12 (last): 0.0 dB (MCS 0 succeeds -> CQI 1)
        // SB 2..11: +35 dB (high SINR -> CQI 15)
        NrSinrMatrix mixedMat(1, 52);
        const double highSinrLin = std::pow(10.0, 35.0 / 10.0);
        for (size_t rb = 0; rb < 52; ++rb)
        {
            if (rb < 4)
            {
                mixedMat(0, rb) = outOfRangeLin;
            }
            else if (rb < 8 || rb >= 48)
            {
                mixedMat(0, rb) = 1.0;
            }
            else
            {
                mixedMat(0, rb) = highSinrLin;
            }
        }
        const auto mixedParams = amc->GetMaxMcsParams(mixedMat, 4);
        NS_TEST_ASSERT_MSG_EQ(mixedParams.sbCqis.size(), 13u, "Expected 13 subbands");
        NS_TEST_EXPECT_MSG_EQ(+mixedParams.sbCqis[0],
                              0,
                              "Out-of-range subband 0 must report CQI 0");
        NS_TEST_EXPECT_MSG_EQ(+mixedParams.sbCqis[1],
                              1,
                              "MCS-0-passing subband 1 must report CQI 1");
        NS_TEST_EXPECT_MSG_EQ(+mixedParams.sbCqis[2],
                              15,
                              "High-SINR subband 2 must report CQI 15");
        NS_TEST_EXPECT_MSG_EQ(+mixedParams.sbCqis[12],
                              1,
                              "MCS-0-passing last subband 12 must report CQI 1");

        // All-zero SINR matrix must remain CQI 0 (out of range)
        const NrSinrMatrix zeroMat(1, 52);
        const auto zeroParams = amc->GetMaxMcsParams(zeroMat, 4);
        NS_TEST_EXPECT_MSG_EQ(+zeroParams.wbCqi, 0, "All-zero SINR matrix must report wbCqi 0");
        for (size_t sb = 0; sb < zeroParams.sbCqis.size(); ++sb)
        {
            NS_TEST_EXPECT_MSG_EQ(+zeroParams.sbCqis[sb],
                                  0,
                                  "All-zero SINR matrix subband " << sb << " must report CQI 0");
        }
    }
}

/**
 * @ingroup test
 *
 * @brief Verify downstream OFDMA scheduling and NrPmSearchFull rank-2 search do not regress.
 *
 * Covers:
 * 1) A cell-edge OFDMA UE where MCS 0 succeeds must receive non-zero subband CQI and be
 *    scheduled (not starved by NrMacSchedulerOfdma skipping cqi == 0 RBGs).
 * 2) When SubbandCqiClamping=false and only the last subband [48, 52) is clean, OFDMA must
 *    schedule the last subband rather than blackholing it.
 * 3) When Rank 1 succeeds at MCS 0 (and fails MCS 1) while Rank 2 yields larger TB size,
 *    NrPmSearchFull must not abort at Rank 1 due to a spurious wbCqi == 0.
 */
class NrAmcCellEdgeOfdmaAndRank2TestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrAmcCellEdgeOfdmaAndRank2TestCase()
        : TestCase("NrAmc prevents cell-edge OFDMA starvation, last-SB blackhole, and rank-2 abort")
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Run one deterministic OFDMA DL scheduling slot with the given CQI feedback.
     *
     * @param dlAmc DL AMC instance to install in the scheduler.
     * @param nRbgs Number of RBGs (1 RB per RBG).
     * @param wbCqi Wideband CQI reported by the UE.
     * @param sbCqis Subband CQI vector reported by the UE.
     * @param rank MIMO rank reported by the UE.
     * @return Pair of (allocated TB size in bytes, sorted set of allocated RBG indices).
     */
    static std::pair<uint32_t, std::set<uint16_t>> RunOfdmaSlot(const Ptr<NrAmc>& dlAmc,
                                                                uint16_t nRbgs,
                                                                uint8_t wbCqi,
                                                                const std::vector<uint8_t>& sbCqis,
                                                                uint8_t rank);
};

std::pair<uint32_t, std::set<uint16_t>>
NrAmcCellEdgeOfdmaAndRank2TestCase::RunOfdmaSlot(const Ptr<NrAmc>& dlAmc,
                                                 uint16_t nRbgs,
                                                 uint8_t wbCqi,
                                                 const std::vector<uint8_t>& sbCqis,
                                                 uint8_t rank)
{
    Config::SetDefault("ns3::NrMacSchedulerNs3::McsCsiSource", StringValue("AVG_MCS"));

    AmcTestCschedSapUser cSchedSapUser;
    AmcTestSchedSapUser schedSapUser;
    Ptr<NrMacSchedulerNs3> scheduler = CreateObject<NrMacSchedulerOfdmaRR>();

    struct SchedCleanupGuard
    {
        Ptr<NrMacSchedulerNs3>& sched;

        ~SchedCleanupGuard()
        {
            if (sched)
            {
                sched->SetMacCschedSapUser(nullptr);
                sched->SetMacSchedSapUser(nullptr);
                sched->Dispose();
                sched = nullptr;
            }
        }
    } cleanup{scheduler};

    scheduler->SetAttribute("FixedMcsDl", BooleanValue(false));
    scheduler->SetAttribute("DlCtrlSymbols", UintegerValue(1));
    scheduler->SetAttribute("UlCtrlSymbols", UintegerValue(1));
    scheduler->SetMacCschedSapUser(&cSchedSapUser);
    scheduler->SetMacSchedSapUser(&schedSapUser);

    NrMacCschedSapProvider::CschedCellConfigReqParameters cellCfg{};
    cellCfg.m_dlBandwidth = nRbgs;
    cellCfg.m_ulBandwidth = nRbgs;
    scheduler->DoCschedCellConfigReq(cellCfg);
    scheduler->InstallDlAmc(dlAmc);
    scheduler->InstallUlAmc(CreateObject<NrAmc>());
    scheduler->AssignStreams(1);

    constexpr uint16_t rnti = 1000;
    NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
    ueCfg.m_rnti = rnti;
    ueCfg.m_beamId = BeamId(0, 120.0);
    scheduler->DoCschedUeConfigReq(ueCfg);

    NrMacCschedSapProvider::CschedLcConfigReqParameters lcCfg{};
    lcCfg.m_rnti = rnti;
    lcCfg.m_reconfigureFlag = false;
    nr::LogicalChannelConfigListElement_s lc{};
    lc.m_direction = nr::LogicalChannelConfigListElement_s::Direction_e::DIR_BOTH;
    lc.m_qosBearerType = nr::LogicalChannelConfigListElement_s::QosBearerType_e::QBT_NON_GBR;
    lc.m_fiveQi = 9;
    lc.m_logicalChannelGroup = 3;
    lc.m_logicalChannelIdentity = 3;
    lcCfg.m_logicalChannelConfigList.push_back(lc);
    scheduler->DoCschedLcConfigReq(lcCfg);

    NrMacSchedSapProvider::SchedDlRlcBufferReqParameters bufReq{};
    bufReq.m_rnti = rnti;
    bufReq.m_logicalChannelIdentity = 3;
    bufReq.m_rlcTransmissionQueueSize = 10000;
    scheduler->DoSchedDlRlcBufferReq(bufReq);

    DlCqiInfo cqiInfo{};
    cqiInfo.m_rnti = rnti;
    cqiInfo.m_ri = rank;
    cqiInfo.m_wbCqi = wbCqi;
    cqiInfo.m_sbCqis = sbCqis;
    NrMacSchedSapProvider::SchedDlCqiInfoReqParameters cqiReq{};
    cqiReq.m_cqiList.push_back(cqiInfo);
    scheduler->DoSchedDlCqiInfoReq(cqiReq);

    NrMacSchedSapProvider::SchedDlTriggerReqParameters dlTrigger{};
    dlTrigger.m_snfSf = SfnSf(0, 0, 0, 0);
    dlTrigger.m_slotType = LteNrTddSlotType::DL;
    scheduler->DoSchedDlTriggerReq(dlTrigger);

    uint32_t tbSize = 0;
    std::set<uint16_t> scheduledRbgs;
    for (const auto& slot : schedSapUser.GetCapturedSlots())
    {
        for (const auto& varTti : slot.m_varTtiAllocInfo)
        {
            if (varTti.m_dci && varTti.m_dci->m_type == DciInfoElementTdma::DATA &&
                varTti.m_dci->m_format == DciInfoElementTdma::DL && varTti.m_dci->m_rnti == rnti)
            {
                tbSize += varTti.m_dci->m_tbSize;
                for (size_t rbg = 0; rbg < varTti.m_dci->m_rbgBitmask.size(); ++rbg)
                {
                    if (varTti.m_dci->m_rbgBitmask[rbg] != 0)
                    {
                        scheduledRbgs.insert(static_cast<uint16_t>(rbg));
                    }
                }
            }
        }
    }
    return {tbSize, scheduledRbgs};
}

void
NrAmcCellEdgeOfdmaAndRank2TestCase::DoRun()
{
    AmcTestSimGuard simGuard;

    // 1. Cell-edge OFDMA UE at 0.0 dB (T2 MCS 0 succeeds, MCS 1 fails): must not be starved
    {
        auto amc = CreateTestDlAmc(NrEesmIrT2::GetTypeId());
        const auto sinrMat = CreateFlatSinrMatrix(1, 52, 1.0); // 0.0 dB
        const auto params = amc->GetMaxMcsParams(sinrMat, 4);

        const auto [tbSize, scheduledRbgs] =
            RunOfdmaSlot(amc, 52, params.wbCqi, params.sbCqis, 1);

        NS_TEST_EXPECT_MSG_GT(+params.wbCqi, 0, "Cell-edge MCS-0-passing UE must get wbCqi > 0");
        NS_TEST_EXPECT_MSG_EQ(scheduledRbgs.empty(),
                              false,
                              "Cell-edge OFDMA UE must not be starved when MCS 0 succeeds");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(tbSize,
                                    10u,
                                    "Cell-edge OFDMA UE must get a schedulable TB size (>= 10 B)");
    }

    // 2. Last subband [48, 52) clean (+25 dB), [0, 48) interfered (-20 dB), SubbandCqiClamping=false
    {
        const size_t nRbs = 52;
        const double lowAmp = std::pow(10.0, -20.0 / 20.0);
        const double highAmp = std::pow(10.0, 25.0 / 20.0);
        NrMimoSignal signal;
        signal.m_chanMat = ComplexMatrixArray(2, 2, nRbs);
        signal.m_covMat = NrCovMat(ComplexMatrixArray(2, 2, nRbs));
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            const double amp = (rb < 48) ? lowAmp : highAmp;
            signal.m_chanMat(0, 0, rb) = amp;
            signal.m_chanMat(1, 1, rb) = amp;
            signal.m_covMat(0, 0, rb) = 1.0;
            signal.m_covMat(1, 1, rb) = 1.0;
        }

        auto amc = CreateTestDlAmc(NrEesmIrT1::GetTypeId());
        ObjectFactory factory("ns3::NrPmSearchFull");
        factory.Set("CodebookType", TypeIdValue(NrCbTwoPort::GetTypeId()));
        factory.Set("SubbandCqiClamping", BooleanValue(false));
        factory.Set("RankLimit", UintegerValue(1));
        auto pmSearch = factory.Create<NrPmSearch>();
        pmSearch->SetAmc(amc);
        pmSearch->SetGnbParams(true, 1, 1);
        pmSearch->SetUeParams(2);
        pmSearch->SetSubbandSize(4);
        pmSearch->InitCodebooks();

        const auto fb = pmSearch->CreateCqiFeedbackMimo(signal, {true, true});
        pmSearch->Dispose();

        NS_TEST_ASSERT_MSG_EQ(fb.m_sbCqis.size(), 13u, "Expected 13 subbands");
        NS_TEST_EXPECT_MSG_EQ(+fb.m_sbCqis.back(),
                              15,
                              "Clean last subband [48, 52) must report CQI 15");

        const auto [tbSize, scheduledRbgs] =
            RunOfdmaSlot(amc, 52, fb.m_wbCqi, fb.m_sbCqis, fb.m_rank);

        NS_TEST_EXPECT_MSG_EQ(scheduledRbgs.empty(),
                              false,
                              "OFDMA must allocate clean last subband [48, 52) rather than "
                              "blackholing it");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(tbSize,
                                    10u,
                                    "Allocation on clean last subband must yield TB size >= 10 B");
        for (uint16_t rbg : scheduledRbgs)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(rbg,
                                        48u,
                                        "OFDMA must steer allocation to clean last subband [48, 52)");
        }
    }

    // 3. NrPmSearchFull MIMO rank-2 search must not prematurely abort when Rank 1 passes MCS 0:
    //    On rb % 4 == 0 (FirstPRB downsampling), beam [1, 1]/sqrt(2) has gain g_a = 1.0 (0.0 dB)
    //    and orthogonal beam [1, -1]/sqrt(2) has g_b0 = 0.5, so Rank 1 picks i2=0 on all subbands
    //    and experiences flat 0.0 dB (T2 MCS 0 passes, MCS 1 fails). On rb % 4 != 0, the orthogonal
    //    beam has g_b1 = 10.0, so Rank 2 achieves higher EESM SINR and > 2x TB size.
    {
        const size_t nRbs = 52;
        const double invSqrt2 = 1.0 / std::sqrt(2.0);
        const double gA = 1.0;
        const double gB0 = 0.5;
        const double gB1 = 10.0;

        NrMimoSignal signal;
        signal.m_chanMat = ComplexMatrixArray(2, 2, nRbs);
        signal.m_covMat = NrCovMat(ComplexMatrixArray(2, 2, nRbs));
        for (size_t rb = 0; rb < nRbs; ++rb)
        {
            const double gB = (rb % 4 == 0) ? gB0 : gB1;
            signal.m_chanMat(0, 0, rb) = gA * invSqrt2;
            signal.m_chanMat(0, 1, rb) = gA * invSqrt2;
            signal.m_chanMat(1, 0, rb) = gB * invSqrt2;
            signal.m_chanMat(1, 1, rb) = -gB * invSqrt2;
            signal.m_covMat(0, 0, rb) = 1.0;
            signal.m_covMat(1, 1, rb) = 1.0;
        }

        auto amc = CreateTestDlAmc(NrEesmIrT2::GetTypeId());

        auto makeSearch = [&amc](uint8_t rankLimit) {
            ObjectFactory factory("ns3::NrPmSearchFull");
            factory.Set("CodebookType", TypeIdValue(NrCbTwoPort::GetTypeId()));
            factory.Set("DownsamplingTechnique", StringValue("FirstPRB"));
            factory.Set("SubbandCqiClamping", BooleanValue(false));
            factory.Set("RankLimit", UintegerValue(rankLimit));
            auto search = factory.Create<NrPmSearch>();
            search->SetAmc(amc);
            search->SetGnbParams(true, 1, 1);
            search->SetUeParams(2);
            search->SetSubbandSize(4);
            search->InitCodebooks();
            return search;
        };

        auto rank1Search = makeSearch(1);
        const auto rank1Fb = rank1Search->CreateCqiFeedbackMimo(signal, {true, true});
        rank1Search->Dispose();

        NS_TEST_EXPECT_MSG_EQ(+rank1Fb.m_rank, 1, "Rank-1 search must report rank 1");
        NS_TEST_EXPECT_MSG_EQ(+rank1Fb.m_mcs,
                              0,
                              "Precondition: Rank 1 must land on MCS 0 at 0.0 dB");
        NS_TEST_EXPECT_MSG_EQ(+rank1Fb.m_wbCqi,
                              1,
                              "Rank 1 with passing MCS 0 must report wbCqi == 1 (not 0)");

        auto rank2Search = makeSearch(2);
        const auto fullFb = rank2Search->CreateCqiFeedbackMimo(signal, {true, true});
        rank2Search->Dispose();

        NS_TEST_EXPECT_MSG_EQ(+fullFb.m_rank,
                              2,
                              "NrPmSearchFull must evaluate and select Rank 2 instead of "
                              "prematurely aborting when Rank 1 passes MCS 0");
        NS_TEST_EXPECT_MSG_GT(+fullFb.m_wbCqi,
                              0,
                              "Selected Rank-2 feedback must report positive wbCqi");
        NS_TEST_EXPECT_MSG_GT(fullFb.m_tbSize,
                              rank1Fb.m_tbSize,
                              "Selected Rank-2 TB size must strictly exceed Rank-1 TB size");
    }
}

/**
 * @ingroup test
 *
 * @brief Test suite for the code block segmentation in NrAmc::CalculateTbSize.
 */
class NrAmcTbSizeTestSuite : public TestSuite
{
  public:
    NrAmcTbSizeTestSuite()
        : TestSuite("nr-amc-tb-size", Type::UNIT)
    {
        AddTestCase(new NrAmcTbSizeSegmentationTestCase("ns3::NrEesmIrT1"),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrAmcTbSizeSegmentationTestCase("ns3::NrEesmIrT2"),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrAmcTbSizeSegmentationTestCase("ns3::NrEesmCcT1"),
                    TestCase::Duration::QUICK);
        AddTestCase(new NrAmcLastSubbandExactMultipleTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NrAmcPartialLastSubbandIndexingTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NrAmcSubbandTbSizePrbCountTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NrAmcMcs0BoundaryCqiTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NrAmcCellEdgeOfdmaAndRank2TestCase(), TestCase::Duration::QUICK);
    }
};

/// Static variable for test initialization
static NrAmcTbSizeTestSuite g_nrAmcTbSizeTestSuite;
