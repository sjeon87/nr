// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-verification-test-utils.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/nr-sl-comm-resource-pool.h"
#include "ns3/nr-sl-trace-helper.h"
#include "ns3/nr-sl-ue-mac.h"
#include "ns3/test.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <bitset>
#include <fstream>
#include <iterator>
#include <limits>
#include <list>
#include <set>
#include <string>
#include <utility>
#include <vector>

/**
 * @file
 * @ingroup nr-test
 *
 * Verification tests of the NR sidelink sensing-based selection of candidate
 * resources (TS 38.214 Sec. 8.1.4) against the 3GPP specifications; other
 * mechanisms have their own nr-sl-<mechanism>-verification suites.
 * Each test case is named by a label SL_VER.<group>.<slug>, and the comment of
 * its class describes the rule that it checks.  Each sub-case of a test case
 * writes a trace file named after its label, from which its results can be
 * plotted.
 */

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlSensingVerificationTest");

/**
 * @ingroup nr-test
 *
 * @brief Scenario for a verification test of the sensing-based selection of
 * candidate resources (TS 38.214 Sec. 8.1.4), as performed by
 * NrSlUeMac::GetCandidateResourcesPrivate()
 *
 * Numerology 0 is used, so a slot lasts 1 ms and a duration in ms equals a
 * number of slots.  Slots are normalized slot numbers, and the selection is
 * triggered in slot n = 1000.  By default, the TDD pattern has only UL slots
 * and the sidelink bitmap is all ones, so that every slot is in the pool; the
 * pool has three subchannels, a 100 ms sensing window, and the reservation
 * period list {0, 20, 100} ms; and the RSRP thresholds are -128 dBm.  The
 * members can be changed before calling Run().
 */
class SlVerSensingScenario
{
  public:
    static constexpr uint64_t N = 1000; //!< Slot n in which the selection is triggered

    /**
     * @brief Add the SCI of a sensed transmission
     * @param slot Slot in which the SCI was received
     * @param start Starting subchannel of the transmission
     * @param length Number of subchannels of the transmission
     * @param rsvpMs Resource reservation period (ms), 0 if none
     * @param prio Priority indicated in the SCI
     * @param rsrpDbm Measured RSRP (dBm)
     * @param gapReTx1 Gap (slots) to the first announced retransmission, 255 if none
     * @param startReTx1 Starting subchannel of the first retransmission
     * @param gapReTx2 Gap (slots) to the second announced retransmission, 255 if none
     * @param startReTx2 Starting subchannel of the second retransmission
     */
    void AddSci(uint64_t slot,
                uint8_t start,
                uint8_t length,
                uint16_t rsvpMs,
                uint8_t prio,
                double rsrpDbm,
                uint8_t gapReTx1 = std::numeric_limits<uint8_t>::max(),
                uint8_t startReTx1 = std::numeric_limits<uint8_t>::max(),
                uint8_t gapReTx2 = std::numeric_limits<uint8_t>::max(),
                uint8_t startReTx2 = std::numeric_limits<uint8_t>::max());

    /**
     * @brief Add a slot of the transmit history
     * @param slot Slot in which this UE transmitted
     */
    void AddTx(uint64_t slot);

    /**
     * @brief Run the selection of candidate resources in slot n
     * @return The report of the SensingAlgorithm trace source
     */
    NrSlUeMac::SensingTraceReport Run() const;

    /**
     * @brief Call NrSlUeMac::GetTproc0Slots()
     * @param tproc0 Value of the Tproc0 attribute
     * @param numerology The numerology
     * @return T_proc,0 in slots
     */
    static uint8_t GetTproc0Slots(uint8_t tproc0, uint16_t numerology);

    /**
     * @brief Call NrSlUeMac::RemoveOldSensingData()
     * @param slot Current slot
     * @param sensingWindow Sensing window (slots)
     * @param sensingData Sensing data to update
     */
    static void RemoveOldSensingData(uint64_t slot,
                                     uint16_t sensingWindow,
                                     std::list<SensingData>& sensingData);

    /**
     * @brief Call NrSlUeMac::RemoveOldTransmitHistory()
     * @param slot Current slot
     * @param sensingWindow Sensing window (slots)
     * @param history Transmit history to update
     */
    static void RemoveOldTransmitHistory(uint64_t slot,
                                         uint16_t sensingWindow,
                                         std::list<SfnSf>& history);

    std::vector<std::bitset<1>> m_bitmap{std::vector<std::bitset<1>>(10, 1)}; //!< SL bitmap
    uint16_t m_subchannels{3};                                    //!< Subchannels in the pool
    std::list<uint16_t> m_reservePeriodsMs{0, 20, 100};           //!< sl-ResourceReservePeriodList
    std::vector<int> m_thresholdsDbm{std::vector<int>(64, -128)}; //!< sl-Thres-RSRP-List
    uint8_t m_t1{2};                                              //!< T1 (slots)
    uint16_t m_t2{20};                                            //!< T2 (slots)
    uint8_t m_tproc0{1};                                          //!< T_proc,0 (slots)
    uint8_t m_resourcePercentage{20};                             //!< X (percent)
    uint8_t m_priority{1};                                        //!< prio_TX
    uint16_t m_lSubch{1};                                         //!< L_subCH
    uint16_t m_pRsvpTxMs{0};                                      //!< P_rsvp_TX (ms)
    uint16_t m_cResel{0};                                         //!< C_resel
    uint16_t m_pdbMs{0};                                          //!< PDB (ms); 0 is unset

    /**
     * @brief Create the resource pool from the members
     * @return The resource pool
     */
    Ptr<NrSlCommResourcePool> CreatePool() const;

  private:
    std::list<SensingData> m_sensingData; //!< Sensed SCIs
    std::list<SfnSf> m_transmitHistory;   //!< Transmit history
};

void
SlVerSensingScenario::AddSci(uint64_t slot,
                             uint8_t start,
                             uint8_t length,
                             uint16_t rsvpMs,
                             uint8_t prio,
                             double rsrpDbm,
                             uint8_t gapReTx1,
                             uint8_t startReTx1,
                             uint8_t gapReTx2,
                             uint8_t startReTx2)
{
    m_sensingData.emplace_back(ToSfnSf(slot),
                               rsvpMs,
                               length,
                               start,
                               prio,
                               rsrpDbm,
                               gapReTx1,
                               startReTx1,
                               gapReTx2,
                               startReTx2);
}

void
SlVerSensingScenario::AddTx(uint64_t slot)
{
    m_transmitHistory.push_back(ToSfnSf(slot));
}

Ptr<NrSlCommResourcePool>
SlVerSensingScenario::CreatePool() const
{
    SlVerPoolConfig config;
    config.bitmap = m_bitmap;
    config.subchannels = m_subchannels;
    config.reservePeriodsMs = m_reservePeriodsMs;
    config.thresholdsDbm = m_thresholdsDbm;
    return CreateSlVerPool(config);
}

NrSlUeMac::SensingTraceReport
SlVerSensingScenario::Run() const
{
    auto mac = CreateObject<NrSlUeMac>();
    mac->SetAttribute("EnableSensing", BooleanValue(true));
    mac->SetAttribute("T1", UintegerValue(m_t1));
    mac->SetAttribute("T2", UintegerValue(m_t2));
    mac->SetAttribute("Tproc0", UintegerValue(m_tproc0));
    mac->SetAttribute("ResourcePercentage", UintegerValue(m_resourcePercentage));
    NrSlUeMac::SensingTraceReport report;
    mac->TraceConnectWithoutContext(
        "SensingAlgorithm",
        Callback<void, const NrSlUeMac::SensingTraceReport&>(
            [&report](const NrSlUeMac::SensingTraceReport& r) { report = r; }));

    // The MAC keeps both lists ordered from the oldest entry
    auto sensingData = m_sensingData;
    sensingData.sort([](const SensingData& a, const SensingData& b) {
        return a.sfn.Normalize() < b.sfn.Normalize();
    });
    auto history = m_transmitHistory;
    history.sort([](const SfnSf& a, const SfnSf& b) { return a.Normalize() < b.Normalize(); });

    NrSlUeMac::NrSlTransmissionParams params{m_priority,
                                             MilliSeconds(m_pdbMs),
                                             m_lSubch,
                                             MilliSeconds(m_pRsvpTxMs),
                                             m_cResel};
    NrSlUeMac::NrSlSelectionParams selectionParams;
    mac->GetCandidateResourcesPrivate(ToSfnSf(N),
                                      params,
                                      selectionParams,
                                      CreatePool(),
                                      MilliSeconds(1),
                                      0,
                                      0,
                                      0,
                                      static_cast<uint8_t>(m_subchannels),
                                      sensingData,
                                      history);
    mac->Dispose();
    return report;
}

uint8_t
SlVerSensingScenario::GetTproc0Slots(uint8_t tproc0, uint16_t numerology)
{
    auto mac = CreateObject<NrSlUeMac>();
    mac->SetAttribute("Tproc0", UintegerValue(tproc0));
    const auto slots = mac->GetTproc0Slots(numerology);
    mac->Dispose();
    return slots;
}

void
SlVerSensingScenario::RemoveOldSensingData(uint64_t slot,
                                           uint16_t sensingWindow,
                                           std::list<SensingData>& sensingData)
{
    auto mac = CreateObject<NrSlUeMac>();
    mac->RemoveOldSensingData(ToSfnSf(slot), sensingWindow, sensingData, 0);
    mac->Dispose();
}

void
SlVerSensingScenario::RemoveOldTransmitHistory(uint64_t slot,
                                               uint16_t sensingWindow,
                                               std::list<SfnSf>& history)
{
    auto mac = CreateObject<NrSlUeMac>();
    mac->RemoveOldTransmitHistory(ToSfnSf(slot), sensingWindow, history, 0);
    mac->Dispose();
}

/**
 * @brief Return the (slot, starting subchannel) pairs of a list of resources
 * @param resources The resources
 * @return The set of (slot, starting subchannel) pairs
 */
std::set<std::pair<uint64_t, uint8_t>>
ToSlotStarts(const std::list<SlResourceInfo>& resources)
{
    std::set<std::pair<uint64_t, uint8_t>> slotStarts;
    for (const auto& it : resources)
    {
        slotStarts.emplace(it.sfn.Normalize(), it.slSubchannelStart);
    }
    return slotStarts;
}

/**
 * @brief Return the (slot, starting subchannel) pairs of every starting
 * subchannel in a set of slots
 * @param slots The slots
 * @param numStarts Number of starting subchannels in a slot
 * @return The set of (slot, starting subchannel) pairs
 */
std::set<std::pair<uint64_t, uint8_t>>
WholeSlots(const std::set<uint64_t>& slots, uint8_t numStarts)
{
    std::set<std::pair<uint64_t, uint8_t>> slotStarts;
    for (auto slot : slots)
    {
        for (uint8_t start = 0; start < numStarts; start++)
        {
            slotStarts.emplace(slot, start);
        }
    }
    return slotStarts;
}

/**
 * @ingroup nr-test
 *
 * @brief Base class of the sensing verification test cases
 */
class SlVerSensingTestCase : public SlVerTestCase
{
  public:
    using SlVerTestCase::SlVerTestCase;

  protected:
    /**
     * @brief Write a sensing trace file for one sub-case of the test
     *
     * The file is written in the test's temporary directory and named after
     * the label, e.g. sl-ver-step6-q-rule-a.dat for SL_VER.step6.q-rule.a.
     *
     * @param label Label of the sub-case
     * @param report Sensing report to write
     * @param hints Additional header fields, e.g. plot ranges
     */
    void WriteSensingTrace(const std::string& label,
                           const NrSlUeMac::SensingTraceReport& report,
                           const std::vector<std::pair<std::string, std::string>>& hints = {});

    /**
     * @brief Check that the returned candidates are the initial candidates
     * of step 4 except the given ones
     * @param report Sensing report
     * @param excluded (slot, starting subchannel) pairs of the excluded candidates
     * @param label Label of the sub-case, for the failure messages
     */
    void CheckExcluded(const NrSlUeMac::SensingTraceReport& report,
                       const std::set<std::pair<uint64_t, uint8_t>>& excluded,
                       const std::string& label);
};

void
SlVerSensingTestCase::CheckExcluded(const NrSlUeMac::SensingTraceReport& report,
                                    const std::set<std::pair<uint64_t, uint8_t>>& excluded,
                                    const std::string& label)
{
    auto initial = ToSlotStarts(report.m_initialCandidates);
    for (const auto& it : excluded)
    {
        NS_TEST_ASSERT_MSG_EQ(initial.contains(it),
                              true,
                              label << ": (" << it.first << ", " << +it.second
                                    << ") is not an initial candidate");
    }
    std::set<std::pair<uint64_t, uint8_t>> expected;
    std::set_difference(initial.begin(),
                        initial.end(),
                        excluded.begin(),
                        excluded.end(),
                        std::inserter(expected, expected.end()));
    auto returned = ToSlotStarts(report.m_candidates);
    NS_TEST_ASSERT_MSG_EQ(returned.size(),
                          expected.size(),
                          label << ": unexpected number of returned candidates");
    NS_TEST_ASSERT_MSG_EQ((returned == expected), true, label << ": unexpected candidates");
}

void
SlVerSensingTestCase::WriteSensingTrace(
    const std::string& label,
    const NrSlUeMac::SensingTraceReport& report,
    const std::vector<std::pair<std::string, std::string>>& hints)
{
    std::ofstream os(CreateTempDirFilename(FileName(label) + ".dat"));
    std::vector<std::pair<std::string, std::string>> fields{{"label", label}};
    fields.insert(fields.end(), hints.begin(), hints.end());
    NrSlTraceHelper::WriteSensingTrace(os, report, fields);
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.window.selection-window: the candidate single-slot resources
 * of step 4 are the L_subCH contiguous subchannels at every starting
 * subchannel in every pool slot of [n + T1, n + T2]
 */
class SlVerWindowSelectionWindowTest : public SlVerSensingTestCase
{
  public:
    SlVerWindowSelectionWindowTest()
        : SlVerSensingTestCase("SL_VER.window.selection-window")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerWindowSelectionWindowTest::DoRun()
{
    // Pool slots are those with (slot mod 10) in 0..4
    SlVerSensingScenario scenario;
    scenario.m_bitmap = {1, 1, 1, 1, 1, 0, 0, 0, 0, 0};
    const std::set<uint64_t> poolSlots{1002, 1003, 1004, 1010, 1011, 1012, 1013, 1014, 1020};

    // Case A: L_subCH = 1, so each slot holds candidates starting at subchannels 0, 1 and 2
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.window.selection-window.a", report);
    std::set<std::pair<uint64_t, uint8_t>> expected;
    for (auto slot : poolSlots)
    {
        for (uint8_t start = 0; start < 3; start++)
        {
            expected.emplace(slot, start);
        }
    }
    NS_TEST_ASSERT_MSG_EQ(report.m_candidates.size(), 27, "Expected 9 pool slots x 3 starts");
    NS_TEST_ASSERT_MSG_EQ((ToSlotStarts(report.m_candidates) == expected),
                          true,
                          "Unexpected candidate resources for L_subCH = 1");
    for (const auto& it : report.m_candidates)
    {
        NS_TEST_ASSERT_MSG_EQ(+it.slSubchannelLength, 1, "Unexpected candidate length");
    }

    // Case B: L_subCH = 2, so each slot holds candidates starting at subchannels 0 and 1
    scenario.m_lSubch = 2;
    report = scenario.Run();
    WriteSensingTrace("SL_VER.window.selection-window.b", report);
    expected.clear();
    for (auto slot : poolSlots)
    {
        for (uint8_t start = 0; start < 2; start++)
        {
            expected.emplace(slot, start);
        }
    }
    NS_TEST_ASSERT_MSG_EQ(report.m_candidates.size(), 18, "Expected 9 pool slots x 2 starts");
    NS_TEST_ASSERT_MSG_EQ((ToSlotStarts(report.m_candidates) == expected),
                          true,
                          "Unexpected candidate resources for L_subCH = 2");
    for (const auto& it : report.m_candidates)
    {
        NS_TEST_ASSERT_MSG_EQ(+it.slSubchannelLength, 2, "Unexpected candidate length");
    }

    // T2 is the T2 attribute bounded below by T2min (5 slots) and above by
    // the packet delay budget; a PDB below T2min sets T2 to the PDB
    // (TS 38.214 Sec. 8.1.4).  Case C: PDB of 3 ms below T2min
    scenario.m_bitmap = std::vector<std::bitset<1>>(10, 1);
    scenario.m_lSubch = 1;
    scenario.m_pdbMs = 3;
    report = scenario.Run();
    WriteSensingTrace("SL_VER.window.selection-window.c", report);
    NS_TEST_ASSERT_MSG_EQ(report.m_t2, 3, "T2 must be the PDB when the PDB is below T2min");
    NS_TEST_ASSERT_MSG_EQ(report.m_candidates.back().sfn.Normalize(),
                          SlVerSensingScenario::N + 3,
                          "Last candidate slot must be n + PDB");

    // Case D: T2 attribute of 4 slots below T2min, PDB of 30 ms
    scenario.m_t2 = 4;
    scenario.m_pdbMs = 30;
    report = scenario.Run();
    WriteSensingTrace("SL_VER.window.selection-window.d", report);
    NS_TEST_ASSERT_MSG_EQ(report.m_t2, 5, "T2 must be raised to T2min");
    NS_TEST_ASSERT_MSG_EQ(report.m_candidates.back().sfn.Normalize(),
                          SlVerSensingScenario::N + 5,
                          "Last candidate slot must be n + T2min");

    // Case E: T2 attribute of 20 slots, PDB of 10 ms
    scenario.m_t2 = 20;
    scenario.m_pdbMs = 10;
    report = scenario.Run();
    WriteSensingTrace("SL_VER.window.selection-window.e", report);
    NS_TEST_ASSERT_MSG_EQ(report.m_t2, 10, "T2 must be bounded by the PDB");
    NS_TEST_ASSERT_MSG_EQ(report.m_candidates.back().sfn.Normalize(),
                          SlVerSensingScenario::N + 10,
                          "Last candidate slot must be n + PDB");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.window.sensing-window: only SCIs received in the sensing
 * window [n - T0, n - T_proc,0) are used, and sensing data and transmit
 * history are kept for T0 slots
 */
class SlVerWindowSensingWindowTest : public SlVerSensingTestCase
{
  public:
    SlVerWindowSensingWindowTest()
        : SlVerSensingTestCase("SL_VER.window.sensing-window")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerWindowSensingWindowTest::DoRun()
{
    // Case A: with T_proc,0 = 1, the SCI received in slot n - 1 = 999 is not
    // used, so the retransmission it announces in slot 1004 does not exclude
    // the candidate there; the SCI received in slot 998 is used, so the
    // retransmission it announces in slot 1006 does
    SlVerSensingScenario scenario;
    scenario.AddSci(998, 0, 1, 0, 1, -90, 8, 0);
    scenario.AddSci(999, 0, 1, 0, 1, -90, 5, 0);
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.window.sensing-window.a",
                      report,
                      {{"sensingXmin", "980"}, {"xmin", "1000"}, {"xmax", "1021"}});
    NS_TEST_ASSERT_MSG_EQ(report.m_sensingData.size(), 1, "The SCI of slot 999 should be unused");
    auto candidates = ToSlotStarts(report.m_candidates);
    NS_TEST_ASSERT_MSG_EQ(candidates.contains({1006, 0}), false, "(1006, 0) should be excluded");
    NS_TEST_ASSERT_MSG_EQ(candidates.contains({1004, 0}), true, "(1004, 0) should be kept");
    NS_TEST_ASSERT_MSG_EQ(report.m_candidates.size(), 56, "Only (1006, 0) should be excluded");

    // Case B: an entry is removed once it is older than T0 = 100 slots; the
    // entry received in slot n - T0 = 900 is the oldest kept
    std::list<SensingData> sensingData;
    sensingData.emplace_back(ToSfnSf(899), 0, 1, 0, 1, -90, 255, 255, 255, 255);
    sensingData.emplace_back(ToSfnSf(900), 0, 1, 0, 1, -90, 255, 255, 255, 255);
    SlVerSensingScenario::RemoveOldSensingData(1000, 100, sensingData);
    NS_TEST_ASSERT_MSG_EQ(sensingData.size(), 1, "Only the SCI of slot 899 should be removed");
    NS_TEST_ASSERT_MSG_EQ(sensingData.front().sfn.Normalize(), 900, "Slot 900 should be kept");
    std::list<SfnSf> history{ToSfnSf(899), ToSfnSf(900)};
    SlVerSensingScenario::RemoveOldTransmitHistory(1000, 100, history);
    NS_TEST_ASSERT_MSG_EQ(history.size(), 1, "Only the transmission of slot 899 should be removed");
    NS_TEST_ASSERT_MSG_EQ(history.front().Normalize(), 900, "Slot 900 should be kept");

    // Case C: in slot 50, earlier than T0, nothing is old enough to be removed
    sensingData.clear();
    sensingData.emplace_back(ToSfnSf(0), 0, 1, 0, 1, -90, 255, 255, 255, 255);
    SlVerSensingScenario::RemoveOldSensingData(50, 100, sensingData);
    NS_TEST_ASSERT_MSG_EQ(sensingData.size(), 1, "The SCI of slot 0 should be kept");
    history = {ToSfnSf(0)};
    SlVerSensingScenario::RemoveOldTransmitHistory(50, 100, history);
    NS_TEST_ASSERT_MSG_EQ(history.size(), 1, "The transmission of slot 0 should be kept");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.window.tproc0-table: T_proc,0 is by default the value of TS 38.214
 * Table 8.1.4-1 for the numerology, and otherwise the configured value
 */
class SlVerWindowTproc0TableTest : public SlVerSensingTestCase
{
  public:
    SlVerWindowTproc0TableTest()
        : SlVerSensingTestCase("SL_VER.window.tproc0-table")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerWindowTproc0TableTest::DoRun()
{
    constexpr uint8_t FROM_TABLE = 255;

    // Case A: the value of the table for each numerology
    const std::vector<int> table{1, 1, 2, 4};
    for (std::size_t numerology = 0; numerology < table.size(); numerology++)
    {
        NS_TEST_ASSERT_MSG_EQ(+SlVerSensingScenario::GetTproc0Slots(FROM_TABLE, numerology),
                              table[numerology],
                              "Case A: unexpected value at numerology " << numerology);
    }

    // Case B: a configured value, including 0, applies at each numerology
    for (std::size_t numerology = 0; numerology < table.size(); numerology++)
    {
        for (const int configured : {0, 1, 5})
        {
            NS_TEST_ASSERT_MSG_EQ(+SlVerSensingScenario::GetTproc0Slots(configured, numerology),
                                  configured,
                                  "Case B: unexpected value at numerology " << numerology);
        }
    }

    // Case C: the value in use trims the sensing data.  With the table value of 1 at
    // numerology 0, the SCI of slot 999 is not used; with 0, it is
    SlVerSensingScenario scenario;
    scenario.AddSci(998, 0, 1, 0, 1, -90);
    scenario.AddSci(999, 0, 1, 0, 1, -90);
    scenario.m_tproc0 = FROM_TABLE;
    auto report = scenario.Run();
    NS_TEST_ASSERT_MSG_EQ(+report.m_tProc0, 1, "Case C: the report should have the table value");
    NS_TEST_ASSERT_MSG_EQ(report.m_sensingData.size(), 1, "Case C: only slot 998 should be used");
    scenario.m_tproc0 = 0;
    report = scenario.Run();
    NS_TEST_ASSERT_MSG_EQ(+report.m_tProc0, 0, "Case C: the report should have the value 0");
    NS_TEST_ASSERT_MSG_EQ(report.m_sensingData.size(), 2, "Case C: both slots should be used");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.config.resv-period-slots: a reservation period converts to an exact
 * number of slots at each numerology
 */
class SlVerConfigResvPeriodSlotsTest : public SlVerSensingTestCase
{
  public:
    SlVerConfigResvPeriodSlotsTest()
        : SlVerSensingTestCase("SL_VER.config.resv-period-slots")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerConfigResvPeriodSlotsTest::DoRun()
{
    const auto pool = SlVerSensingScenario().CreatePool();
    for (uint16_t numerology = 0; numerology <= 3; numerology++)
    {
        const Time slotLength = MicroSeconds(1000 >> numerology);
        // 350, 700 and 950 ms are not exact as a floating-point number of slots
        for (const uint32_t periodMs : {100, 350, 700, 950})
        {
            const uint32_t slots =
                pool->GetResvPeriodInSlots(0, 0, MilliSeconds(periodMs), slotLength);
            NS_TEST_ASSERT_MSG_EQ(slots,
                                  periodMs << numerology,
                                  "Unexpected slots for " << periodMs << " ms at numerology "
                                                          << numerology);
        }
    }
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.config.thres-rsrp-ie: the RSRP thresholds Th(p_i, p_j) of
 * step 3 are entry p_i + (p_j - 1) * 8 of sl-Thres-RSRP-List, whose values
 * are encoded as in the SL-Thres-RSRP IE
 */
class SlVerConfigThresRsrpIeTest : public SlVerSensingTestCase
{
  public:
    SlVerConfigThresRsrpIeTest()
        : SlVerSensingTestCase("SL_VER.config.thres-rsrp-ie")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerConfigThresRsrpIeTest::DoRun()
{
    // Case A: IE value n encodes -128 + (n - 1) * 2 dBm, for the finite values 1..65
    for (int dbm = -128; dbm <= 0; dbm += 2)
    {
        auto ie = NrSlRrcSap::GetSlThresRsrpFromValue(dbm);
        NS_TEST_ASSERT_MSG_EQ(+ie.value, (dbm + 128) / 2 + 1, "Unexpected IE value for " << dbm);
        NS_TEST_ASSERT_MSG_EQ(NrSlRrcSap::GetSlThresRsrpValue(ie),
                              dbm,
                              "Unexpected threshold for IE value " << +ie.value);
    }

    // Case B: with entry k (0-based) of the list set to -128 + 2k dBm, each
    // threshold identifies the entry it was taken from
    SlVerSensingScenario scenario;
    for (int k = 0; k < 64; k++)
    {
        scenario.m_thresholdsDbm[k] = -128 + 2 * k;
    }
    auto pool = scenario.CreatePool();
    std::ofstream os(CreateTempDirFilename(FileName("SL_VER.config.thres-rsrp-ie") + ".csv"));
    os << "prio_RX";
    for (uint8_t prioTx = 1; prioTx <= 8; prioTx++)
    {
        os << ",prio_TX " << +prioTx;
    }
    os << "\n";
    for (uint8_t prioRx = 1; prioRx <= 8; prioRx++)
    {
        os << +prioRx;
        for (uint8_t prioTx = 1; prioTx <= 8; prioTx++)
        {
            int threshold = pool->GetSlThresRsrp(0, 0, prioRx, prioTx);
            os << "," << threshold;
            int entry = prioRx + (prioTx - 1) * 8; // 1-based, as in TS 38.214
            NS_TEST_ASSERT_MSG_EQ(threshold,
                                  -128 + 2 * (entry - 1),
                                  "Unexpected Th(" << +prioRx << ", " << +prioTx << ")");
        }
        os << "\n";
    }

    // Case C: priority 0 is treated as priority 1
    NS_TEST_ASSERT_MSG_EQ(pool->GetSlThresRsrp(0, 0, 0, 3),
                          pool->GetSlThresRsrp(0, 0, 1, 3),
                          "prio_RX 0 should be treated as 1");
    NS_TEST_ASSERT_MSG_EQ(pool->GetSlThresRsrp(0, 0, 3, 0),
                          pool->GetSlThresRsrp(0, 0, 3, 1),
                          "prio_TX 0 should be treated as 1");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step5.half-duplex: step 5 excludes the whole slots whose
 * reservations would collide with the projections, over the periods of
 * sl-ResourceReservePeriodList, of the slots in which the UE transmitted
 */
class SlVerStep5HalfDuplexTest : public SlVerSensingTestCase
{
  public:
    SlVerStep5HalfDuplexTest()
        : SlVerSensingTestCase("SL_VER.step5.half-duplex")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerStep5HalfDuplexTest::DoRun()
{
    // Case A: dynamic grant.  The transmission of slot 910 projects to 1010
    // (P = 100) and 930 (P = 20, in the past); that of slot 995 projects to
    // 1015 (P = 20) and 1095 (P = 100, after the window)
    SlVerSensingScenario scenario;
    scenario.AddTx(910);
    scenario.AddTx(995);
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.step5.half-duplex.a", report);
    CheckExcluded(report, WholeSlots({1010, 1015}, 3), "Case A");

    // Case B: SPS grant with P_rsvp_TX = 30 ms and C_resel = 3.  The
    // transmission of slot 965 projects to 995 (P = 30, in the past) and 1065
    // (P = 100), which is the third reservation of a candidate in slot 1005
    SlVerSensingScenario sps;
    sps.m_reservePeriodsMs = {0, 30, 100};
    sps.m_pRsvpTxMs = 30;
    sps.m_cResel = 3;
    sps.AddTx(965);
    report = sps.Run();
    WriteSensingTrace("SL_VER.step5.half-duplex.b", report, {{"xmax", "1070"}});
    CheckExcluded(report, WholeSlots({1005}, 3), "Case B");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step5.fallback: if fewer than X * M_total candidates remain
 * after step 5, step 5a restores the initial set
 */
class SlVerStep5FallbackTest : public SlVerSensingTestCase
{
  public:
    SlVerStep5FallbackTest()
        : SlVerSensingTestCase("SL_VER.step5.fallback")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerStep5FallbackTest::DoRun()
{
    // Case A: transmissions in slots 990 to 998 project (P = 20) to 1010 to
    // 1018, which leaves 30 candidates, at least X * M_total = 11.4
    SlVerSensingScenario scenario;
    std::set<uint64_t> excludedSlots;
    for (uint64_t slot = 990; slot <= 998; slot++)
    {
        scenario.AddTx(slot);
        excludedSlots.insert(slot + 20);
    }
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.step5.fallback.a", report);
    NS_TEST_ASSERT_MSG_EQ(report.m_step5aReset, false, "Step 5a should not restore S_A");
    CheckExcluded(report, WholeSlots(excludedSlots, 3), "Case A");

    // Case B: transmissions in slots 982 to 998 project to 1002 to 1018,
    // which would leave 6 candidates, fewer than 11.4
    SlVerSensingScenario dense;
    for (uint64_t slot = 982; slot <= 998; slot++)
    {
        dense.AddTx(slot);
    }
    report = dense.Run();
    WriteSensingTrace("SL_VER.step5.fallback.b", report);
    NS_TEST_ASSERT_MSG_EQ(report.m_candidatesAfterStep5.size(),
                          6,
                          "Step 5 should leave the slots 1019 and 1020");
    NS_TEST_ASSERT_MSG_EQ(report.m_step5aReset, true, "Step 5a should restore S_A");
    CheckExcluded(report, {}, "Case B");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step6.periodic-projection: step 6 excludes the candidates
 * that overlap, in time and frequency, the next reservation of a sensed SCI
 * with a reservation period
 */
class SlVerStep6PeriodicProjectionTest : public SlVerSensingTestCase
{
  public:
    SlVerStep6PeriodicProjectionTest()
        : SlVerSensingTestCase("SL_VER.step6.periodic-projection")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerStep6PeriodicProjectionTest::DoRun()
{
    // The SCI of slot 910 reserves subchannel 0 of slot 1010, and the SCI of
    // slot 915 subchannels 1 and 2 of slot 1015
    SlVerSensingScenario scenario;
    scenario.AddSci(910, 0, 1, 100, 1, -90);
    scenario.AddSci(915, 1, 2, 100, 1, -90);
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.step6.periodic-projection", report);
    CheckExcluded(report, {{1010, 0}, {1015, 1}, {1015, 2}}, "Periodic projection");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step6.retx-gaps: step 6 excludes the candidates that overlap
 * the retransmissions announced by a sensed SCI, for the SCI itself and for
 * its projections
 */
class SlVerStep6RetxGapsTest : public SlVerSensingTestCase
{
  public:
    SlVerStep6RetxGapsTest()
        : SlVerSensingTestCase("SL_VER.step6.retx-gaps")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerStep6RetxGapsTest::DoRun()
{
    // Case A: the SCI of slot 990, without reservation period, announces
    // retransmissions on subchannel 1 of slot 1005 and subchannel 2 of slot 1015
    SlVerSensingScenario scenario;
    scenario.AddSci(990, 0, 1, 0, 1, -90, 15, 1, 25, 2);
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.step6.retx-gaps.a", report, {{"sensingXmin", "950"}});
    CheckExcluded(report, {{1005, 1}, {1015, 2}}, "Case A");

    // Case B: the SCI of slot 985, with a period of 20 ms, announces a
    // retransmission 10 slots later.  The retransmission of the SCI itself
    // (slot 995) is in the past; its projection to slot 1005 announces a
    // retransmission in slot 1015
    SlVerSensingScenario periodic;
    periodic.AddSci(985, 0, 1, 20, 1, -90, 10, 0);
    report = periodic.Run();
    WriteSensingTrace("SL_VER.step6.retx-gaps.b", report, {{"sensingXmin", "950"}});
    CheckExcluded(report, {{1005, 0}, {1015, 0}}, "Case B");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step6.q-rule: a sensed SCI is projected over Q periods,
 * with Q = ceil(T_scal / P_rsvp_RX) only if P_rsvp_RX < T_scal and
 * n' - m <= P'_rsvp_RX, and Q = 1 otherwise
 */
class SlVerStep6QRuleTest : public SlVerSensingTestCase
{
  public:
    SlVerStep6QRuleTest()
        : SlVerSensingTestCase("SL_VER.step6.q-rule")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerStep6QRuleTest::DoRun()
{
    // With T2 = 40, T_scal = 40 ms, so a period of 20 ms is shorter than T_scal

    // Case A: the SCI of slot 975 is older than its period (n' - m = 25 > 20),
    // so Q = 1, and its only projection (slot 995) is in the past
    SlVerSensingScenario scenario;
    scenario.m_t2 = 40;
    scenario.AddSci(975, 0, 1, 20, 1, -90);
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.step6.q-rule.a", report);
    NS_TEST_ASSERT_MSG_EQ(report.m_initialCandidates.size(), 117, "Expected 39 slots x 3 starts");
    CheckExcluded(report, {}, "Case A");

    // Case B: for the SCI of slot 990, n' - m = 10 <= 20, so Q = 2, and it is
    // projected to slots 1010 and 1030
    SlVerSensingScenario recent;
    recent.m_t2 = 40;
    recent.AddSci(990, 0, 1, 20, 1, -90);
    report = recent.Run();
    WriteSensingTrace("SL_VER.step6.q-rule.b", report);
    CheckExcluded(report, {{1010, 0}, {1030, 0}}, "Case B");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step6.c-resel: step 6 excludes a candidate if any of its
 * reservations y + j * P'_rsvp_TX, j = 0..C_resel - 1, overlaps a projection
 * of a sensed SCI; for a dynamic grant only j = 0 is checked
 */
class SlVerStep6CReselTest : public SlVerSensingTestCase
{
  public:
    SlVerStep6CReselTest()
        : SlVerSensingTestCase("SL_VER.step6.c-resel")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerStep6CReselTest::DoRun()
{
    // The SCI of slot 945 (period 100 ms) reserves subchannel 0 of slot 1045,
    // after the selection window
    SlVerSensingScenario scenario;
    scenario.m_pRsvpTxMs = 20;
    scenario.AddSci(945, 0, 1, 100, 1, -90);

    // Case A: C_resel = 0, so only the candidates themselves are checked
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.step6.c-resel.a", report, {{"xmax", "1050"}});
    CheckExcluded(report, {}, "Case A");

    // Case B: C_resel = 3, so the third reservation of the candidate in slot
    // 1005 (1005 + 2 * 20 = 1045) overlaps
    scenario.m_cResel = 3;
    report = scenario.Run();
    WriteSensingTrace("SL_VER.step6.c-resel.b", report, {{"xmax", "1050"}});
    CheckExcluded(report, {{1005, 0}}, "Case B");

    // Case C: C_resel = 2, so the check stops before that third reservation
    scenario.m_cResel = 2;
    report = scenario.Run();
    CheckExcluded(report, {}, "Case C");

    // Case D: the SCI of slot 995 (period 10 ms, Q = 3) reserves all subchannels of
    // slots 1005, 1015 and 1025, which both reservations of the candidates of slot
    // 1005 overlap.  Excluding these candidates must not affect those of slot 1006
    SlVerSensingScenario periodic;
    periodic.m_reservePeriodsMs = {0, 10, 20, 100};
    periodic.m_t2 = 21;
    periodic.m_pRsvpTxMs = 20;
    periodic.m_cResel = 2;
    periodic.AddSci(995, 0, 3, 10, 1, -90);
    report = periodic.Run();
    CheckExcluded(report,
                  {{1005, 0}, {1005, 1}, {1005, 2}, {1015, 0}, {1015, 1}, {1015, 2}},
                  "Case D");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step6.slot-busy: step 6 marks a candidate if a sensed reservation
 * above the threshold is in its slot, on other subchannels
 */
class SlVerStep6SlotBusyTest : public SlVerSensingTestCase
{
  public:
    SlVerStep6SlotBusyTest()
        : SlVerSensingTestCase("SL_VER.step6.slot-busy")
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Check the candidates that are excluded and those that are marked
     * @param report The report of the selection
     * @param excluded The candidates that must be excluded
     * @param busy The candidates that must be returned and marked
     * @param label Label of the sub-case, for the failure messages
     */
    void CheckBusy(const NrSlUeMac::SensingTraceReport& report,
                   const std::set<std::pair<uint64_t, uint8_t>>& excluded,
                   const std::set<std::pair<uint64_t, uint8_t>>& busy,
                   const std::string& label);
};

void
SlVerStep6SlotBusyTest::CheckBusy(const NrSlUeMac::SensingTraceReport& report,
                                  const std::set<std::pair<uint64_t, uint8_t>>& excluded,
                                  const std::set<std::pair<uint64_t, uint8_t>>& busy,
                                  const std::string& label)
{
    CheckExcluded(report, excluded, label);
    std::set<std::pair<uint64_t, uint8_t>> marked;
    for (const auto& candidate : report.m_candidates)
    {
        if (candidate.GetSlotBusy())
        {
            marked.emplace(candidate.sfn.Normalize(), candidate.slSubchannelStart);
        }
    }
    NS_TEST_ASSERT_MSG_EQ((marked == busy), true, label << ": unexpected marked candidates");
}

void
SlVerStep6SlotBusyTest::DoRun()
{
    // Case A: the SCI of slot 910 reserves subchannel 0 of slot 1010
    {
        SlVerSensingScenario scenario;
        scenario.AddSci(910, 0, 1, 100, 1, -90);
        CheckBusy(scenario.Run(), {{1010, 0}}, {{1010, 1}, {1010, 2}}, "Case A");
    }
    // Case B: the same SCI, below the threshold of -128 dBm
    {
        SlVerSensingScenario scenario;
        scenario.AddSci(910, 0, 1, 100, 1, -130);
        CheckBusy(scenario.Run(), {}, {}, "Case B");
    }
    // Case C: the SCI of slot 945 reserves subchannel 0 of slot 1045, which the third
    // reservation of the candidates of slot 1005 reaches
    {
        SlVerSensingScenario scenario;
        scenario.m_pRsvpTxMs = 20;
        scenario.m_cResel = 3;
        scenario.AddSci(945, 0, 1, 100, 1, -90);
        CheckBusy(scenario.Run(), {{1005, 0}}, {{1005, 1}, {1005, 2}}, "Case C");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step6.priority-thresholds: step 6 compares the RSRP of a
 * sensed SCI with the threshold Th(prio_RX, prio_TX) of the priority of the
 * SCI and the priority of the transmission
 */
class SlVerStep6PriorityThresholdsTest : public SlVerSensingTestCase
{
  public:
    SlVerStep6PriorityThresholdsTest()
        : SlVerSensingTestCase("SL_VER.step6.priority-thresholds")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerStep6PriorityThresholdsTest::DoRun()
{
    // Two SCIs of -90 dBm: one of priority 1, reserving slot 1008, and one of
    // priority 5, reserving slot 1012.  The 0-based index of Th(p_i, p_j) in
    // the list is (p_i - 1) + (p_j - 1) * 8
    SlVerSensingScenario scenario;
    scenario.m_thresholdsDbm[0 + 1 * 8] = -100; // Th(1, 2)
    scenario.m_thresholdsDbm[4 + 1 * 8] = -80;  // Th(5, 2)
    scenario.m_thresholdsDbm[0 + 2 * 8] = -80;  // Th(1, 3)
    scenario.m_thresholdsDbm[4 + 2 * 8] = -100; // Th(5, 3)
    scenario.AddSci(908, 0, 1, 100, 1, -90);
    scenario.AddSci(912, 0, 1, 100, 5, -90);

    // Case A: prio_TX = 2, so only the SCI of priority 1 is above its threshold
    scenario.m_priority = 2;
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.step6.priority-thresholds.a", report);
    CheckExcluded(report, {{1008, 0}}, "Case A");

    // Case B: prio_TX = 3, so only the SCI of priority 5 is above its threshold
    scenario.m_priority = 3;
    report = scenario.Run();
    WriteSensingTrace("SL_VER.step6.priority-thresholds.b", report);
    CheckExcluded(report, {{1012, 0}}, "Case B");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.step7.threshold-increase: while fewer than X * M_total
 * candidates remain after step 6, every threshold is increased by 3 dB and
 * step 6 is repeated, without an upper limit on the thresholds
 */
class SlVerStep7ThresholdIncreaseTest : public SlVerSensingTestCase
{
  public:
    SlVerStep7ThresholdIncreaseTest()
        : SlVerSensingTestCase("SL_VER.step7.threshold-increase")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerStep7ThresholdIncreaseTest::DoRun()
{
    // Case A: the SCIs of slots 902 to 920 reserve all subchannels of slots
    // 1002 to 1020, with an RSRP rising from -100 to -82 dBm.  At least 12
    // candidates (4 slots) are needed, which a threshold of -128 + 3k dBm
    // first allows for k = 11 (-95 dBm), keeping the 6 slots 1002 to 1007
    SlVerSensingScenario scenario;
    for (uint64_t slot = 902; slot <= 920; slot++)
    {
        scenario.AddSci(slot, 0, 3, 100, 1, -100.0 + static_cast<double>(slot - 902));
    }
    auto report = scenario.Run();
    WriteSensingTrace("SL_VER.step7.threshold-increase.a", report);
    NS_TEST_ASSERT_MSG_EQ(report.m_candidatesAfterFirstPass.size(),
                          0,
                          "The first pass should exclude every candidate");
    NS_TEST_ASSERT_MSG_EQ(report.m_rsrpThresholdIncrease, 33, "Expected an increase of 33 dB");
    std::set<uint64_t> excludedSlots;
    for (uint64_t slot = 1008; slot <= 1020; slot++)
    {
        excludedSlots.insert(slot);
    }
    CheckExcluded(report, WholeSlots(excludedSlots, 3), "Case A");

    // Case B: with thresholds of 0 dBm, SCIs of +5 dBm in every slot are kept
    // only once the thresholds exceed 0 dBm, at +6 dBm
    SlVerSensingScenario strong;
    strong.m_thresholdsDbm = std::vector<int>(64, 0);
    for (uint64_t slot = 902; slot <= 920; slot++)
    {
        strong.AddSci(slot, 0, 3, 100, 1, 5);
    }
    report = strong.Run();
    WriteSensingTrace("SL_VER.step7.threshold-increase.b", report);
    NS_TEST_ASSERT_MSG_EQ(report.m_rsrpThresholdIncrease, 6, "Expected an increase of 6 dB");
    CheckExcluded(report, {}, "Case B");
}

/**
 * @ingroup nr-test
 *
 * @brief Test suite of the verification tests of the sensing-based selection of candidate
 * resources (TS 38.214 Sec. 8.1.4)
 */
class NrSlSensingVerificationTestSuite : public TestSuite
{
  public:
    NrSlSensingVerificationTestSuite()
        : TestSuite("nr-sl-sensing-verification", Type::UNIT)
    {
        AddTestCase(new SlVerWindowSelectionWindowTest, Duration::QUICK);
        AddTestCase(new SlVerWindowSensingWindowTest, Duration::QUICK);
        AddTestCase(new SlVerWindowTproc0TableTest, Duration::QUICK);
        AddTestCase(new SlVerConfigResvPeriodSlotsTest, Duration::QUICK);
        AddTestCase(new SlVerConfigThresRsrpIeTest, Duration::QUICK);
        AddTestCase(new SlVerStep5HalfDuplexTest, Duration::QUICK);
        AddTestCase(new SlVerStep5FallbackTest, Duration::QUICK);
        AddTestCase(new SlVerStep6PeriodicProjectionTest, Duration::QUICK);
        AddTestCase(new SlVerStep6RetxGapsTest, Duration::QUICK);
        AddTestCase(new SlVerStep6QRuleTest, Duration::QUICK);
        AddTestCase(new SlVerStep6CReselTest, Duration::QUICK);
        AddTestCase(new SlVerStep6SlotBusyTest, Duration::QUICK);
        AddTestCase(new SlVerStep6PriorityThresholdsTest, Duration::QUICK);
        AddTestCase(new SlVerStep7ThresholdIncreaseTest, Duration::QUICK);
    }
};

static NrSlSensingVerificationTestSuite
    nrSlSensingVerificationTestSuite; //!< NR sidelink sensing verification suite
