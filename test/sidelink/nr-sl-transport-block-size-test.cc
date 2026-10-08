// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

/**
 * @file nr-sl-transport-block-size-test.cc
 * @ingroup test
 *
 * Test case for NrSlCommResourcePool transport block size calculations.
 * Validates GetTransportBlockSize() and GetMinSubchannels() against expected values
 * derived from TS 38.214 Section 8.1.3.2.
 */

#include "nr-sl-verification-test-utils.h"

#include "ns3/log.h"
#include "ns3/nr-mcs-tables.h"
#include "ns3/nr-sl-comm-resource-pool.h"
#include "ns3/nr-sl-rrc-sap.h"
#include "ns3/test.h"

#include <array>
#include <sstream>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlTransportBlockSizeTest");

/**
 * Test case for NrSlCommResourcePool::GetTransportBlockSize()
 */
class NrSlTransportBlockSizeTest : public TestCase
{
  public:
    NrSlTransportBlockSizeTest();

  private:
    void DoRun() override;

    /**
     * Create a typical SlotInfo for testing
     * @param numPscchRbs Number of PSCCH RBs
     * @param pscchSymbols Number of PSCCH symbols
     * @param psschSymbols Number of PSSCH symbols that follow PSCCH
     * @param subchannelSize Subchannel size in RBs
     * @param hasPsfch Whether slot has PSFCH
     * @return SlotInfo with the specified parameters
     */
    NrSlCommResourcePool::SlotInfo CreateSlotInfo(uint16_t numPscchRbs,
                                                  uint16_t pscchSymbols,
                                                  uint16_t psschSymbols,
                                                  uint16_t subchannelSize,
                                                  bool hasPsfch = false);
};

NrSlTransportBlockSizeTest::NrSlTransportBlockSizeTest()
    : TestCase("Check NrSlCommResourcePool TBS calculations")
{
}

NrSlCommResourcePool::SlotInfo
NrSlTransportBlockSizeTest::CreateSlotInfo(uint16_t numPscchRbs,
                                           uint16_t pscchSymbols,
                                           uint16_t psschSymbols,
                                           uint16_t subchannelSize,
                                           bool hasPsfch)
{
    // SlotInfo constructor:
    // numSlPscchRbs, slPscchSymStart, slPscchSymLength,
    // slPsschSymStart, slPsschSymLength, slHasPsfch,
    // slSubchannelSize, slMaxNumPerReserve, absSlotIndex, slotOffset
    return NrSlCommResourcePool::SlotInfo(numPscchRbs,    // numSlPscchRbs
                                          0,              // slPscchSymStart
                                          pscchSymbols,   // slPscchSymLength
                                          pscchSymbols,   // slPsschSymStart
                                          psschSymbols,   // slPsschSymLength
                                          hasPsfch,       // slHasPsfch
                                          subchannelSize, // slSubchannelSize
                                          2,              // slMaxNumPerReserve
                                          0,              // absSlotIndex
                                          0);             // slotOffset
}

void
NrSlTransportBlockSizeTest::DoRun()
{
    // Create resource pool for TBS calculations
    auto pool = CreateObject<NrSlCommResourcePool>();

    // Test configuration matching NIST Sidelink LLS reference implementation:
    // - 10 PRBs per subchannel
    // - 2 symbols for PSCCH, 10 PRBs for PSCCH
    // - 12 symbols for PSSCH (SL symbols = 14 minus 2 for AGC/guard), of which
    //   the resource pool reports the 11 that follow the first PSCCH symbol
    constexpr uint16_t subchannelSize = 10;
    constexpr uint16_t numPscchRbs = 10;
    constexpr uint16_t pscchSymbols = 2;
    constexpr uint16_t psschSymbols = 11;
    constexpr uint8_t mcsTable = 1;

    auto slotInfo = CreateSlotInfo(numPscchRbs, pscchSymbols, psschSymbols, subchannelSize);

    struct TestVector
    {
        uint16_t nSubchannels;
        uint32_t expectedTbs;
    };

    std::vector<TestVector> mcs0Tests = {
        {1, 23},  // 1 subchannel (10 PRBs)
        {2, 63},  // 2 subchannels (20 PRBs)
        {3, 101}, // 3 subchannels (30 PRBs)
        {4, 141}, // 4 subchannels (40 PRBs)
        {5, 185}, // 5 subchannels (50 PRBs)
    };

    NS_LOG_INFO("Testing GetTransportBlockSize for MCS 0");
    for (const auto& test : mcs0Tests)
    {
        uint32_t tbs = pool->GetTransportBlockSize(slotInfo, 0, test.nSubchannels, mcsTable);
        NS_LOG_INFO("  " << test.nSubchannels << " subchannels: TBS = " << tbs
                         << " bytes (expected " << test.expectedTbs << ")");
        std::ostringstream msg;
        msg << "TBS mismatch for MCS 0, " << test.nSubchannels << " subchannels";
        NS_TEST_EXPECT_MSG_EQ(tbs, test.expectedTbs, msg.str());
    }

    // Test vectors for MCS 14 without PSFCH
    std::vector<TestVector> mcs14Tests = {
        {1, 277},  // 1 subchannel (10 PRBs)
        {2, 624},  // 2 subchannels (20 PRBs)
        {3, 992},  // 3 subchannels (30 PRBs)
        {4, 1345}, // 4 subchannels (40 PRBs)
        {5, 1697}, // 5 subchannels (50 PRBs)
    };

    NS_LOG_INFO("Testing GetTransportBlockSize for MCS 14");
    for (const auto& test : mcs14Tests)
    {
        uint32_t tbs = pool->GetTransportBlockSize(slotInfo, 14, test.nSubchannels, mcsTable);
        NS_LOG_INFO("  " << test.nSubchannels << " subchannels: TBS = " << tbs
                         << " bytes (expected " << test.expectedTbs << ")");
        std::ostringstream msg;
        msg << "TBS mismatch for MCS 14, " << test.nSubchannels << " subchannels";
        NS_TEST_EXPECT_MSG_EQ(tbs, test.expectedTbs, msg.str());
    }

    // Test vectors for MCS 28 without PSFCH
    std::vector<TestVector> mcs28Tests = {
        {1, 720},  // 1 subchannel (10 PRBs)
        {2, 1633}, // 2 subchannels (20 PRBs)
        {3, 2562}, // 3 subchannels (30 PRBs)
        {4, 3457}, // 4 subchannels (40 PRBs)
        {5, 4352}, // 5 subchannels (50 PRBs)
    };

    NS_LOG_INFO("Testing GetTransportBlockSize for MCS 28");
    for (const auto& test : mcs28Tests)
    {
        uint32_t tbs = pool->GetTransportBlockSize(slotInfo, 28, test.nSubchannels, mcsTable);
        NS_LOG_INFO("  " << test.nSubchannels << " subchannels: TBS = " << tbs
                         << " bytes (expected " << test.expectedTbs << ")");
        std::ostringstream msg;
        msg << "TBS mismatch for MCS 28, " << test.nSubchannels << " subchannels";
        NS_TEST_EXPECT_MSG_EQ(tbs, test.expectedTbs, msg.str());
    }

    // Create SlotInfo for PSFCH scenarios (PSFCH takes 3 symbols from PSSCH)
    constexpr uint16_t psschSymbolsWithPsfch = 8;
    auto slotInfoPsfch =
        CreateSlotInfo(numPscchRbs, pscchSymbols, psschSymbolsWithPsfch, subchannelSize, true);

    std::vector<TestVector> mcs0TestsWithPsfch = {
        {1, 12},  // 1 subchannel (10 PRBs)
        {2, 40},  // 2 subchannels (20 PRBs)
        {3, 69},  // 3 subchannels (30 PRBs)
        {4, 101}, // 4 subchannels (40 PRBs)
        {5, 129}, // 5 subchannels (50 PRBs)
    };

    NS_LOG_INFO("Testing GetTransportBlockSize for MCS 0 with PSFCH");
    for (const auto& test : mcs0TestsWithPsfch)
    {
        uint32_t tbs = pool->GetTransportBlockSize(slotInfoPsfch, 0, test.nSubchannels, mcsTable);
        NS_LOG_INFO("  " << test.nSubchannels << " subchannels: TBS = " << tbs
                         << " bytes (expected " << test.expectedTbs << ")");
        std::ostringstream msg;
        msg << "TBS mismatch for MCS 0 with PSFCH, " << test.nSubchannels << " subchannels";
        NS_TEST_EXPECT_MSG_EQ(tbs, test.expectedTbs, msg.str());
    }

    std::vector<TestVector> mcs14TestsWithPsfch = {
        {1, 177},  // 1 subchannel (10 PRBs)
        {2, 437},  // 2 subchannels (20 PRBs)
        {3, 688},  // 3 subchannels (30 PRBs)
        {4, 960},  // 4 subchannels (40 PRBs)
        {5, 1217}, // 5 subchannels (50 PRBs)
    };

    NS_LOG_INFO("Testing GetTransportBlockSize for MCS 14 with PSFCH");
    for (const auto& test : mcs14TestsWithPsfch)
    {
        uint32_t tbs = pool->GetTransportBlockSize(slotInfoPsfch, 14, test.nSubchannels, mcsTable);
        NS_LOG_INFO("  " << test.nSubchannels << " subchannels: TBS = " << tbs
                         << " bytes (expected " << test.expectedTbs << ")");
        std::ostringstream msg;
        msg << "TBS mismatch for MCS 14 with PSFCH, " << test.nSubchannels << " subchannels";
        NS_TEST_EXPECT_MSG_EQ(tbs, test.expectedTbs, msg.str());
    }

    std::vector<TestVector> mcs28TestsWithPsfch = {
        {1, 478},  // 1 subchannel (10 PRBs)
        {2, 1153}, // 2 subchannels (20 PRBs)
        {3, 1793}, // 3 subchannels (30 PRBs)
        {4, 2496}, // 4 subchannels (40 PRBs)
        {5, 3138}, // 5 subchannels (50 PRBs)
    };

    NS_LOG_INFO("Testing GetTransportBlockSize for MCS 28 with PSFCH");
    for (const auto& test : mcs28TestsWithPsfch)
    {
        uint32_t tbs = pool->GetTransportBlockSize(slotInfoPsfch, 28, test.nSubchannels, mcsTable);
        NS_LOG_INFO("  " << test.nSubchannels << " subchannels: TBS = " << tbs
                         << " bytes (expected " << test.expectedTbs << ")");
        std::ostringstream msg;
        msg << "TBS mismatch for MCS 28 with PSFCH, " << test.nSubchannels << " subchannels";
        NS_TEST_EXPECT_MSG_EQ(tbs, test.expectedTbs, msg.str());
    }

    // Test that TBS increases with MCS within the same modulation order.
    // At modulation order transitions (e.g., QPSK to 16QAM at MCS 9->10),
    // TBS can decrease because the code rate drops and the MCS-dependent
    // N_RE_SCI2 increases (TS 38.212 Section 8.4.4).
    NS_LOG_INFO("Testing TBS increases with MCS within same modulation order");
    uint32_t prevTbs = 0;
    uint8_t prevQm = 0;
    const uint16_t sampleSubchannels = 3; // arbitrary subchannel length
    for (uint8_t mcs = 0; mcs <= 28; ++mcs)
    {
        uint32_t tbs = pool->GetTransportBlockSize(slotInfo, mcs, sampleSubchannels, mcsTable);
        uint8_t Qm = NrMcsTables::GetModulationOrder(mcs, mcsTable);
        if (Qm == prevQm)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(tbs, prevTbs, "TBS should increase with MCS");
        }
        prevTbs = tbs;
        prevQm = Qm;
    }

    NS_LOG_INFO("Testing that TBS increases with the number of subchannels");
    prevTbs = 0;
    const uint16_t sampleMcs = 14; // arbitrary MCS
    for (uint16_t nSubch = 1; nSubch <= 5; nSubch++)
    {
        uint32_t tbs = pool->GetTransportBlockSize(slotInfo, sampleMcs, nSubch, mcsTable);
        NS_TEST_EXPECT_MSG_GT(tbs, prevTbs, "TBS should increase with subchannels");
        prevTbs = tbs;
    }

    // Other slot structures.  The expected values are calculated from TS 38.214
    // Section 8.1.3.2, with N_symb^sh = sl-LengthSymbols - 2 whatever the
    // PSCCH length, under the fixed assumptions of GetTransportBlockSize().
    struct SlotStructureVector
    {
        uint16_t slLengthSymbols;              // sl-LengthSymbols
        uint16_t pscchSymbols;                 // sl-TimeResourcePSCCH
        bool hasPsfch;                         // whether the slot has PSFCH
        uint8_t mcs;                           // MCS index
        std::array<uint32_t, 3> expectedTbs{}; // for 1, 3 and 5 subchannels
    };

    std::vector<SlotStructureVector> slotStructureTests = {
        {14, 1, false, 0, {26, 106, 185}},
        {14, 1, false, 14, {309, 1024, 1729}},
        {14, 1, false, 28, {800, 2625, 4482}},
        {14, 1, true, 0, {16, 72, 129}},
        {14, 1, true, 14, {217, 720, 1249}},
        {14, 1, true, 28, {560, 1889, 3201}},
        {14, 3, false, 0, {19, 101, 177}},
        {14, 3, false, 14, {253, 960, 1665}},
        {14, 3, false, 28, {640, 2496, 4352}},
        {14, 3, true, 0, {9, 66, 123}},
        {14, 3, true, 14, {145, 656, 1185}},
        {14, 3, true, 28, {388, 1729, 3072}},
    };

    NS_LOG_INFO("Testing GetTransportBlockSize for other slot structures");
    const std::array<uint16_t, 3> subchannelCounts{1, 3, 5};
    for (const auto& test : slotStructureTests)
    {
        // One symbol is a guard, and PSFCH takes three more
        uint16_t psschSyms = test.slLengthSymbols - test.pscchSymbols - 1 - (test.hasPsfch ? 3 : 0);
        auto info = CreateSlotInfo(numPscchRbs,
                                   test.pscchSymbols,
                                   psschSyms,
                                   subchannelSize,
                                   test.hasPsfch);
        for (std::size_t i = 0; i < subchannelCounts.size(); i++)
        {
            uint32_t tbs =
                pool->GetTransportBlockSize(info, test.mcs, subchannelCounts[i], mcsTable);
            std::ostringstream msg;
            msg << "TBS mismatch for sl-LengthSymbols " << test.slLengthSymbols << ", "
                << test.pscchSymbols << " PSCCH symbols, PSFCH " << test.hasPsfch << ", MCS "
                << +test.mcs << ", " << subchannelCounts[i] << " subchannels";
            NS_TEST_EXPECT_MSG_EQ(tbs, test.expectedTbs[i], msg.str());
        }
    }

    NS_LOG_INFO("Testing GetTransportBlockSize for short slots");
    // sl-LengthSymbols 9 with PSFCH and a 1-symbol PSCCH: the SCI overhead
    // exceeds the resource elements of one subchannel
    auto noCapacitySlot = CreateSlotInfo(numPscchRbs, 1, 4, subchannelSize, true);
    NS_TEST_EXPECT_MSG_EQ(pool->GetTransportBlockSize(noCapacitySlot, 0, 1, mcsTable),
                          0,
                          "TBS should be zero when no resource elements remain for data");
    // sl-LengthSymbols 12 with PSFCH and a 2-symbol PSCCH: N_info is about 46,
    // below the 64 at which the quantization step of TS 38.214 Section 5.1.3.2
    // stops being limited to its minimum
    auto smallNInfoSlot = CreateSlotInfo(numPscchRbs, 2, 6, subchannelSize, true);
    NS_TEST_EXPECT_MSG_EQ(pool->GetTransportBlockSize(smallNInfoSlot, 0, 1, mcsTable),
                          5,
                          "TBS mismatch for N_info below 64");

    NS_LOG_INFO("Testing GetMinSubchannels");
    auto result = pool->GetMinSubchannels(slotInfo,
                                          0 /* MCS */,
                                          50 /* tbSize */,
                                          5 /* maxSubchannels */,
                                          mcsTable);
    NS_TEST_EXPECT_MSG_EQ(result.has_value(), true, "Should find subchannels for 50 bytes");
    if (result.has_value())
    {
        NS_LOG_INFO("  Min subchannels for 50 bytes at MCS 0: " << result.value());
        // For MCS 0, 50 bytes requires 2 subchannels (TBS = 63) since 1 subchannel only handles
        // 23 bytes
        NS_TEST_EXPECT_MSG_EQ(result.value(), 2, "50 bytes requires 2 subchannels at MCS 0");
    }

    // Test GetMinSubchannels returns nullopt when requested TB size can't be satisfied
    auto resultLarge = pool->GetMinSubchannels(slotInfo, 0, 10000, 5, mcsTable);
    NS_TEST_EXPECT_MSG_EQ(resultLarge.has_value(),
                          false,
                          "Should return nullopt for TB size that cannot be handled");
}

/**
 * @ingroup nr-test
 *
 * Test case for the slot structure reported by NrSlCommResourcePool
 *
 * Checks the positions and lengths of PSCCH, PSSCH and PSFCH for a sidelink
 * region that does not start at symbol 0 and is shorter than the slot, with a
 * PSCCH of more than one symbol, and checks that the transmit opportunities of
 * the pool have the same structure.
 */
class NrSlSlotStructureTest : public TestCase
{
  public:
    NrSlSlotStructureTest();

  private:
    void DoRun() override;
};

NrSlSlotStructureTest::NrSlSlotStructureTest()
    : TestCase("Check NrSlCommResourcePool slot structure")
{
}

void
NrSlSlotStructureTest::DoRun()
{
    // Sidelink symbols 1 to 11: PSCCH in 1-2, PSSCH in 3-10, guard in 11.
    // In a slot with PSFCH: PSSCH in 3-7, gap in 8, AGC in 9, PSFCH in 10.
    SlVerPoolConfig config;
    config.pscchSymbols = 2;
    config.startSymbol = 1;
    config.lengthSymbols = 11;
    config.psfchPeriod = 2;
    auto pool = CreateSlVerPool(config);

    NS_TEST_EXPECT_MSG_EQ(pool->GetPscchSymStart(0, 0), 1, "PSCCH start");
    NS_TEST_EXPECT_MSG_EQ(pool->GetPscchSymLength(0, 0), 2, "PSCCH length");
    NS_TEST_EXPECT_MSG_EQ(pool->GetPsschSymStart(0, 0), 3, "PSSCH start");
    NS_TEST_EXPECT_MSG_EQ(pool->GetPsschSymLength(0, 0, false), 8, "PSSCH length without PSFCH");
    NS_TEST_EXPECT_MSG_EQ(pool->GetPsschSymLength(0, 0, true), 5, "PSSCH length with PSFCH");
    NS_TEST_EXPECT_MSG_EQ(pool->GetPsfchSymStart(0), 10, "PSFCH symbol");

    uint32_t slotsWithPsfch = 0;
    auto opportunities = pool->GetNrSlCommOpportunities(1000, 0, 0, 0, 2, 33);
    NS_TEST_ASSERT_MSG_EQ(opportunities.size(), 32, "Every slot of the window is in the pool");
    for (const auto& slot : opportunities)
    {
        bool hasPsfch = pool->SlotHasPsfch(slot.absSlotIndex, 0, 0);
        slotsWithPsfch += hasPsfch ? 1 : 0;
        NS_TEST_EXPECT_MSG_EQ(slot.slHasPsfch, hasPsfch, "PSFCH status of the slot");
        NS_TEST_EXPECT_MSG_EQ(slot.slPscchSymStart, 1, "PSCCH start of the slot");
        NS_TEST_EXPECT_MSG_EQ(slot.slPscchSymLength, 2, "PSCCH length of the slot");
        NS_TEST_EXPECT_MSG_EQ(slot.slPsschSymStart, 3, "PSSCH start of the slot");
        NS_TEST_EXPECT_MSG_EQ(slot.slPsschSymLength, hasPsfch ? 5 : 8, "PSSCH length of the slot");
    }
    NS_TEST_EXPECT_MSG_EQ(slotsWithPsfch, 16, "PSFCH is in every second slot");

    // The default structure: 14 sidelink symbols from symbol 0, 1-symbol PSCCH
    auto defaultPool = CreateSlVerPool(SlVerPoolConfig());
    NS_TEST_EXPECT_MSG_EQ(defaultPool->GetPsschSymLength(0, 0, false), 12, "Default PSSCH length");
    NS_TEST_EXPECT_MSG_EQ(defaultPool->GetPsschSymLength(0, 0, true),
                          9,
                          "Default PSSCH length with PSFCH");
    NS_TEST_EXPECT_MSG_EQ(defaultPool->GetPsfchSymStart(0), 12, "Default PSFCH symbol");

    // Every sl-StartSymbol value (TS 38.331), with 7 sidelink symbols
    for (uint16_t start = 0; start <= 7; start++)
    {
        NS_TEST_EXPECT_MSG_EQ(
            NrSlRrcSap::GetSlStartSymbolValue(NrSlRrcSap::GetSlStartSymbolEnum(start)),
            start,
            "sl-StartSymbol " << start << " does not convert back");
        SlVerPoolConfig startConfig;
        startConfig.startSymbol = start;
        startConfig.lengthSymbols = 7;
        auto startPool = CreateSlVerPool(startConfig);
        NS_TEST_EXPECT_MSG_EQ(startPool->GetPscchSymStart(0, 0),
                              start,
                              "PSCCH start for sl-StartSymbol " << start);
    }
}

/**
 * Test suite for NR Sidelink TBS calculations
 */
class NrSlTbsTestSuite : public TestSuite
{
  public:
    NrSlTbsTestSuite();
};

NrSlTbsTestSuite::NrSlTbsTestSuite()
    : TestSuite("nr-sl-transport-block-size", Type::UNIT)
{
    AddTestCase(new NrSlTransportBlockSizeTest, TestCase::Duration::QUICK);
    AddTestCase(new NrSlSlotStructureTest, TestCase::Duration::QUICK);
}

/**
 * Static variable for test initialization
 */
static NrSlTbsTestSuite s_nrSlTbsTestSuite;
