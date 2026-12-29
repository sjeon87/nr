// Copyright (c) 2025 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/config.h"
#include "ns3/nr-mac-sched-sap.h"
#include "ns3/nr-mac-scheduler-lc-alg.h"
#include "ns3/nr-mac-scheduler-lc-qos.h"
#include "ns3/nr-mac-scheduler-lcg.h"
#include "ns3/nr-qos-flow.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/object-factory.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <algorithm>
#include <cstdint>
#include <map>
#include <unordered_map>
#include <utility>
#include <vector>

/**
 * @file nr-test-sched-lc.cc
 * @ingroup test
 *
 * @brief Unit tests for NR MAC logical channel schedulers (NrMacSchedulerLcRR and
 * NrMacSchedulerLcQos) and NrMacSchedulerLCG buffer accounting.
 */
namespace ns3
{

using LCG = std::unordered_map<uint8_t, LCGPtr>;

class NrTestMacSchedLcRr : public TestCase
{
  public:
    /**
     * @brief Constructor for NrTestMacSchedLcRr.
     *
     * Initializes the test case with the given description, logical channel scheduler type,
     * an allocation map of logical channel groups (LCGs), transport block size (TBS),
     * and the expected assigned bytes for each logical channel group.
     *
     * @param isDl True for downlink, false for uplink
     * @param description The description of the test case.
     * @param lcType The type identifier for the logical channel scheduler implementation tested.
     * @param lcgToAllocate A vector representing the LCGs and their associated byte allocations,
     *                      given as pairs containing the LCG ID and its bytes.
     * @param tbs The transport block size (TBS) to be allocated for scheduling.
     * @param assignedBytes A vector containing expected assigned byte allocations per LCG,
     *                      given as pairs of LCG ID and byte count.
     *
     * The constructor performs the following:
     * - Initializes the base TestCase class with the given description.
     * - Stores the specified transport block size and expected assigned bytes.
     * - Configures the logical channel (LC) scheduler factory with the given lcType.
     * - Constructs logical channel group (LCG) structures and logical channels within each LCG
     * using the provided allocation map.
     * - Updates the LCGs with their respective byte sizes for scheduling purposes.
     */
    NrTestMacSchedLcRr(bool isDl,
                       const std::string description,
                       const std::string lcType,
                       std::vector<std::pair<uint8_t, uint32_t>> lcgToAllocate,
                       uint32_t tbs,
                       std::vector<std::pair<uint8_t, uint32_t>> assignedBytes)
        : TestCase(description),
          m_tbSize(tbs),
          m_expectedAssignedBytes(assignedBytes),
          m_isDl(isDl)
    {
        // Set factory of LC scheduler to tested type
        m_lcFactory.SetTypeId(TypeId::LookupByName(lcType));
        // Build LCG structure from vector of pairs
        for (auto [lcgId, lcgBytes] : lcgToAllocate)
        {
            auto lcgEntry = std::make_unique<NrMacSchedulerLCG>(lcgId);
            m_lcg.emplace(lcgId, std::move(lcgEntry));
            nr::LogicalChannelConfigListElement_s config{.m_fiveQi = 5};
            auto lcEntry = std::make_unique<NrMacSchedulerLC>(config);
            // Limit the test check to DATA logical channels only.
            // CTRL logical channels are handled by priority,
            // and the logical channel assignment logic does not apply to them.
            lcEntry->m_id = lcgId;
            m_lcg.at(lcgId)->Insert(std::move(lcEntry));
            NrMacSchedSapProvider::SchedDlRlcBufferReqParameters params{};
            params.m_logicalChannelIdentity = lcgId;
            params.m_rlcTransmissionQueueSize = lcgBytes;
            m_lcg.at(lcgId)->UpdateInfo(params);
        }
    }

  protected:
    void DoRun() override;
    ObjectFactory m_lcFactory;
    LCG m_lcg;
    uint32_t m_tbSize;
    std::vector<std::pair<uint8_t, uint32_t>> m_expectedAssignedBytes;
    bool m_isDl;
};

void
NrTestMacSchedLcRr::DoRun()
{
    auto schedLc = DynamicCast<NrMacSchedulerLcAlgorithm>(m_lcFactory.Create());

    // Call DL/UL assign bytes functions
    std::vector<NrMacSchedulerLcAlgorithm::Assignation> assignedBytes;
    if (m_isDl)
    {
        assignedBytes = schedLc->AssignBytesToDlLC(m_lcg, m_tbSize, MilliSeconds(0));
    }
    else
    {
        assignedBytes = schedLc->AssignBytesToUlLC(m_lcg, m_tbSize);
    }

    // Check if both allocate the expected number of bytes per LCG
    uint32_t totalAssignedBytes = 0;
    for (auto [lcgId, lcgBytes] : m_expectedAssignedBytes)
    {
        auto lcgAssigned = std::find_if(assignedBytes.begin(),
                                        assignedBytes.end(),
                                        [lcg = lcgId](auto& entry) { return entry.m_lcg == lcg; });
        if (lcgAssigned != assignedBytes.end())
        {
            NS_TEST_ASSERT_MSG_EQ(lcgAssigned->m_bytes,
                                  lcgBytes,
                                  "Expected " << lcgBytes << " bytes assigned for LCG " << +lcgId);
            totalAssignedBytes += lcgAssigned->m_bytes;
        }
        else if (lcgBytes != 0)
        {
            NS_TEST_ASSERT_MSG_EQ(false, true, "Expected LCG " << +lcgId << " to be assigned");
        }
    }

    uint32_t expectedTotalAssignedBytes = 0;
    for (const auto& [lcgId, lcgBytes] : m_expectedAssignedBytes)
    {
        expectedTotalAssignedBytes += lcgBytes;
    }
    NS_TEST_ASSERT_MSG_EQ(totalAssignedBytes,
                          expectedTotalAssignedBytes,
                          "Expected " << expectedTotalAssignedBytes
                                      << " bytes to be assigned in total");

    if (m_tbSize == 0)
    {
        NS_TEST_ASSERT_MSG_EQ(totalAssignedBytes, 0, "Expected no LCGs to be assigned");
    }
}

namespace
{

/**
 * @brief RAII guard ensuring Simulator::Destroy() runs on every exit path.
 */
struct ScopedSimulatorCleanup
{
    /**
     * @brief Destroy simulator state upon scope exit.
     */
    ~ScopedSimulatorCleanup()
    {
        Simulator::Destroy();
    }
};

/**
 * @brief Logical channel descriptor for building QoS scheduler test LCG maps.
 */
struct QosLcSpec
{
    uint8_t lcgId{0};                    ///< Logical channel group ID
    uint8_t lcId{0};                     ///< Logical channel ID
    NrQosFlow::FiveQi fiveQi{NrQosFlow::NGBR_VIDEO_TCP_DEFAULT}; ///< 5QI of the flow
    uint64_t gbrDlBps{UINT64_MAX};       ///< DL guaranteed bit rate in bit/s (UINT64_MAX if NGBR)
    uint32_t txQueueBytes{0};            ///< Pending RLC transmission queue size in bytes
    uint32_t retxQueueBytes{0};          ///< Pending RLC retransmission queue size in bytes
    uint16_t statusPduBytes{0};          ///< Pending RLC status PDU size in bytes
};

/**
 * @brief Construct an LCG map populated from a list of logical channel descriptors.
 *
 * @param specs Logical channel descriptors to insert.
 * @return Populated LCG map indexed by LCG ID.
 */
LCG
BuildQosLcgMap(const std::vector<QosLcSpec>& specs)
{
    LCG lcgMap;
    for (const auto& spec : specs)
    {
        if (lcgMap.find(spec.lcgId) == lcgMap.end())
        {
            lcgMap.emplace(spec.lcgId, std::make_unique<NrMacSchedulerLCG>(spec.lcgId));
        }

        nr::LogicalChannelConfigListElement_s config{};
        config.m_logicalChannelIdentity = spec.lcId;
        config.m_logicalChannelGroup = spec.lcgId;
        config.m_fiveQi = static_cast<uint8_t>(spec.fiveQi);
        config.m_eRabGuaranteedBitrateDl = spec.gbrDlBps;

        auto lc = std::make_unique<NrMacSchedulerLC>(config);
        lcgMap.at(spec.lcgId)->Insert(std::move(lc));

        NrMacSchedSapProvider::SchedDlRlcBufferReqParameters params{};
        params.m_logicalChannelIdentity = spec.lcId;
        params.m_rlcTransmissionQueueSize = spec.txQueueBytes;
        params.m_rlcRetransmissionQueueSize = spec.retxQueueBytes;
        params.m_rlcStatusPduSize = spec.statusPduBytes;
        lcgMap.at(spec.lcgId)->UpdateInfo(params);
    }
    return lcgMap;
}

} // namespace

/**
 * @ingroup test
 * @brief Regression test for NrMacSchedulerLcQos and NrMacSchedulerLCG::AssignedData.
 *
 * Covers 3GPP TS 38.321 Sec. 5.4.3.1 and 3GPP TS 23.501 Sec. 5.7.2 across three sub-bugs:
 * (1) NrMacSchedulerLcQos::DoAssignBytesToDlLC() bytes/sec vs bytes/slot unit mismatch starving
 *     non-GBR LCs when >= 2 GBR/DC-GBR LCs are active across numerologies (1 ms to 125 us slots).
 * (2) Hardcoded LCG ID 1 for GBR LCs in NrMacSchedulerLcQos::DoAssignBytesToDlLC(), duplicating
 *     allocations and causing out-of-range m_dlLCG.at(1) lookups when GBR LCs reside in LCG != 1.
 * (3) Unsigned underflow in NrMacSchedulerLCG::AssignedData() when size < rlcOverhead (3..4 B
 *     MAC sub-PDU for DRB or 3..6 B for DL SRB1), silently zeroing the pending RLC TX queue.
 */
class NrTestMacSchedLcQosAndLcgCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrTestMacSchedLcQosAndLcgCase()
        : TestCase("LcQos DL GBR slot-unit conversion, non-1 LCG preservation, and LCG "
                   "AssignedData underflow guard")
    {
    }

  private:
    /**
     * @brief Validate assignation LCG/LC ownership and uniqueness, and collect per-LCID results.
     *
     * @param tag Scenario label for failure diagnostics.
     * @param lcgMap LCG map passed to the LC scheduler.
     * @param assignations Output vector returned by AssignBytesToDlLC.
     * @param tbs Transport block size in bytes.
     * @param resultsByLc Output map from LCID to (LCG ID, assigned bytes).
     * @return True if all structural invariants hold.
     */
    bool ValidateAssignations(
        const std::string& tag,
        const LCG& lcgMap,
        const std::vector<NrMacSchedulerLcAlgorithm::Assignation>& assignations,
        uint32_t tbs,
        std::map<uint8_t, std::pair<uint8_t, uint32_t>>& resultsByLc)
    {
        resultsByLc.clear();
        uint32_t totalBytes = 0;
        bool valid = true;

        for (const auto& entry : assignations)
        {
            auto [it, inserted] = resultsByLc.emplace(entry.m_lcId,
                                                      std::make_pair(entry.m_lcg, entry.m_bytes));
            NS_TEST_EXPECT_MSG_EQ(inserted,
                                  true,
                                  tag << "Duplicate assignation emitted for LCID " << +entry.m_lcId
                                      << " (first LCG " << +it->second.first << ", duplicate LCG "
                                      << +entry.m_lcg << ")");
            if (!inserted)
            {
                valid = false;
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(entry.m_bytes,
                                        MAC_SUBHEADER_SIZE,
                                        tag << "Assigned bytes must be >= MAC_SUBHEADER_SIZE");
            totalBytes += entry.m_bytes;

            auto itLcg = lcgMap.find(entry.m_lcg);
            NS_TEST_EXPECT_MSG_EQ((itLcg != lcgMap.end()),
                                  true,
                                  tag << "Assignation references non-existent LCG "
                                      << +entry.m_lcg << " for LCID " << +entry.m_lcId);
            if (itLcg == lcgMap.end())
            {
                valid = false;
                continue;
            }
            const bool containsLc = itLcg->second->Contains(entry.m_lcId);
            NS_TEST_EXPECT_MSG_EQ(containsLc,
                                  true,
                                  tag << "LCG " << +entry.m_lcg << " does not own LCID "
                                      << +entry.m_lcId);
            if (!containsLc)
            {
                valid = false;
            }
        }

        NS_TEST_EXPECT_MSG_LT_OR_EQ(totalBytes,
                                    tbs,
                                    tag << "Total assigned bytes must not exceed TBS");
        return valid;
    }

    /**
     * @brief Validate assignations and apply them to LCG::AssignedData like NrMacSchedulerNs3.
     *
     * @param tag Scenario label for failure diagnostics.
     * @param lcgMap Mutable LCG map to verify and apply AssignedData to.
     * @param assignations Output vector returned by AssignBytesToDlLC.
     * @param tbs Transport block size in bytes.
     * @param resultsByLc Output map from LCID to (LCG ID, assigned bytes).
     * @return True if all structural checks succeeded and AssignedData was safely applied.
     */
    bool VerifyAndApplyAssignations(
        const std::string& tag,
        LCG& lcgMap,
        const std::vector<NrMacSchedulerLcAlgorithm::Assignation>& assignations,
        uint32_t tbs,
        std::map<uint8_t, std::pair<uint8_t, uint32_t>>& resultsByLc)
    {
        if (!ValidateAssignations(tag, lcgMap, assignations, tbs, resultsByLc))
        {
            return false;
        }

        for (const auto& entry : assignations)
        {
            const uint32_t before = lcgMap.at(entry.m_lcg)->GetTotalSizeOfLC(entry.m_lcId);
            const uint32_t rlcBytes = entry.m_bytes - MAC_SUBHEADER_SIZE;
            lcgMap.at(entry.m_lcg)->AssignedData(entry.m_lcId, rlcBytes, "DL");
            const uint32_t after = lcgMap.at(entry.m_lcg)->GetTotalSizeOfLC(entry.m_lcId);
            NS_TEST_EXPECT_MSG_LT(after,
                                  before,
                                  tag << "AssignedData must drain buffer for LCID "
                                      << +entry.m_lcId << " in LCG " << +entry.m_lcg);
        }
        return true;
    }

    /**
     * @brief Verify sub-bug (1): GBR sum uses per-slot bytes scaled by slotPeriod.GetSeconds().
     *
     * @param schedLc QoS logical channel scheduler instance under test.
     */
    void VerifyGbrPerSlotUnitConversion(Ptr<NrMacSchedulerLcAlgorithm> schedLc)
    {
        // Scenario A: Numerology 0 (1 ms slot, 1000 slots/s).
        // Two GBR/DC-GBR LCs at 800 kbps each (100 B/slot each, 200 B/slot total) + one non-GBR
        // LC with TBS = 500 B. Leftover = 300 B, so non-GBR must receive at least 100 B (not 0 B).
        {
            const std::string tag = "[SlotUnit-1ms-800kbps] ";
            LCG lcgMap = BuildQosLcgMap({
                {1, 3, NrQosFlow::GBR_CONV_VOICE, 800000, 2000, 0, 0},
                {1, 4, NrQosFlow::DGBR_DISCRETE_AUT_SMALL, 800000, 2000, 0, 0},
                {2, 5, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 2000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, 500, MilliSeconds(1));
            std::map<uint8_t, std::pair<uint8_t, uint32_t>> byLc;
            if (ValidateAssignations(tag, lcgMap, assigned, 500, byLc))
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[3].second,
                    100u,
                    tag << "GBR LC 3 must receive at least its 100 B/slot GBR");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[4].second,
                    100u,
                    tag << "DC-GBR LC 4 must receive at least its 100 B/slot GBR");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[5].second,
                    100u,
                    tag << "Non-GBR LC 5 must not be starved when per-slot GBR "
                           "(200 B) < TBS (500 B)");
            }
        }

        // Scenario B: Low-bitrate voice GBR (160 kbps total > ~80 kbps starvation cliff) at 1 ms.
        // Two 80 kbps GBR LCs (10 B/slot each, 20 B/slot total) + one non-GBR LC with TBS = 200 B.
        // Leftover = 180 B, RR share over 3 active LCs = 60 B.
        {
            const std::string tag = "[SlotUnit-1ms-80kbps] ";
            LCG lcgMap = BuildQosLcgMap({
                {1, 3, NrQosFlow::GBR_CONV_VOICE, 80000, 1000, 0, 0},
                {1, 4, NrQosFlow::GBR_CONV_VOICE, 80000, 1000, 0, 0},
                {2, 5, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 1000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, 200, MilliSeconds(1));
            std::map<uint8_t, std::pair<uint8_t, uint32_t>> byLc;
            if (ValidateAssignations(tag, lcgMap, assigned, 200, byLc))
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[3].second,
                    10u,
                    tag << "GBR LC 3 must receive at least its 10 B/slot GBR");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[4].second,
                    10u,
                    tag << "GBR LC 4 must receive at least its 10 B/slot GBR");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[5].second,
                    60u,
                    tag << "Non-GBR LC 5 must not be starved at 160 kbps total "
                           "GBR (20 B/slot < 200 B TBS)");
            }
        }

        // Scenario C: Numerology 3 (125 us slot, 8000 slots/s).
        // Two 6.4 Mbps GBR/DC-GBR LCs -> 800,000 B/s = 100 B per 125 us slot each (200 B total).
        // With TBS = 500 B, leftover = 300 B. Any missing slotPeriod factor OR hardcoded 1 ms
        // divisor would compute >= 1600 B >= 500 B and starve non-GBR LC 5.
        {
            const std::string tag = "[SlotUnit-125us-6.4Mbps] ";
            LCG lcgMap = BuildQosLcgMap({
                {1, 3, NrQosFlow::GBR_CONV_VOICE, 6400000, 2000, 0, 0},
                {1, 4, NrQosFlow::DGBR_DISCRETE_AUT_SMALL, 6400000, 2000, 0, 0},
                {2, 5, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 2000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, 500, MicroSeconds(125));
            std::map<uint8_t, std::pair<uint8_t, uint32_t>> byLc;
            if (ValidateAssignations(tag, lcgMap, assigned, 500, byLc))
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[3].second,
                    100u,
                    tag << "GBR LC 3 must receive at least 100 B/slot at 125 us");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[4].second,
                    100u,
                    tag << "DC-GBR LC 4 must receive at least 100 B/slot at 125 us");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    byLc[5].second,
                    100u,
                    tag << "Non-GBR LC 5 must not be starved at 125 us slot "
                           "(200 B/slot GBR < 500 B TBS)");
            }
        }

        // Scenario D: True per-slot GBR saturation with the same 6.4 Mbps LCs at 1 ms slot.
        // Total GBR per 1 ms slot = 1600 B >= TBS (500 B), so all 500 B go to the two GBR LCs.
        {
            const std::string tag = "[SlotUnit-1ms-Saturated] ";
            LCG lcgMap = BuildQosLcgMap({
                {1, 3, NrQosFlow::GBR_CONV_VOICE, 6400000, 2000, 0, 0},
                {1, 4, NrQosFlow::DGBR_DISCRETE_AUT_SMALL, 6400000, 2000, 0, 0},
                {2, 5, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 2000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, 500, MilliSeconds(1));
            std::map<uint8_t, std::pair<uint8_t, uint32_t>> byLc;
            if (ValidateAssignations(tag, lcgMap, assigned, 500, byLc))
            {
                NS_TEST_EXPECT_MSG_EQ(byLc[3].second,
                                      250u,
                                      tag << "Saturated GBR LC 3 must receive half of TBS");
                NS_TEST_EXPECT_MSG_EQ(byLc[4].second,
                                      250u,
                                      tag << "Saturated DC-GBR LC 4 must receive half of TBS");
                NS_TEST_EXPECT_MSG_EQ(byLc.count(5),
                                      0u,
                                      tag << "Non-GBR LC 5 must receive 0 B when per-slot GBR "
                                             "(1600 B) >= TBS (500 B)");
            }
        }
    }

    /**
     * @brief Verify sub-bug (2): GBR LCs in any LCG != 1 preserve their true LCG ID without
     *        duplicated assignations or out-of-range m_dlLCG.at(1) lookups.
     *
     * @param schedLc QoS logical channel scheduler instance under test.
     */
    void VerifyNonOneLcgIdPreservation(Ptr<NrMacSchedulerLcAlgorithm> schedLc)
    {
        // Scenario A: Single GBR LC in LCG 2, Non-GBR LC in LCG 3, LCG 1 absent, leftover > 0.
        // Exercises both the leftover-merge check (formerly GetLCGID(lcg) == 1) and final emit
        // (formerly hardcoded LCG 1).
        {
            const std::string tag = "[NonOneLcg-SingleGbr-NoLcg1] ";
            LCG lcgMap = BuildQosLcgMap({
                {2, 4, NrQosFlow::GBR_CONV_VOICE, 800000, 2000, 0, 0},
                {3, 5, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 2000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, 400, MilliSeconds(1));
            std::map<uint8_t, std::pair<uint8_t, uint32_t>> byLc;
            if (VerifyAndApplyAssignations(tag, lcgMap, assigned, 400, byLc))
            {
                NS_TEST_EXPECT_MSG_EQ(byLc.size(), 2u, tag << "Expected exactly 2 unique LCs");
                NS_TEST_EXPECT_MSG_EQ(byLc[4].first, 2u, tag << "GBR LC 4 must keep LCG 2");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(byLc[4].second,
                                            100u,
                                            tag << "GBR LC 4 must meet 100 B GBR");
                NS_TEST_EXPECT_MSG_EQ(byLc[5].first, 3u, tag << "Non-GBR LC 5 must keep LCG 3");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(byLc[5].second,
                                            150u,
                                            tag << "Non-GBR LC 5 must receive leftover bytes");
                NS_TEST_EXPECT_MSG_EQ(byLc[4].second + byLc[5].second,
                                      400u,
                                      tag << "Full TBS must be distributed without loss");
            }
        }

        // Scenario B: Multiple GBR/DC-GBR LCs across LCG 2 (two LCs in same LCG) and LCG 3, while
        // LCG 0 and LCG 1 hold Non-GBR LCs. Non-saturated: total GBR = 300 B < TBS = 800 B.
        {
            const std::string tag = "[NonOneLcg-MultiLcg-Leftover] ";
            LCG lcgMap = BuildQosLcgMap({
                {0, 3, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 2000, 0, 0},
                {1, 4, NrQosFlow::NGBR_LOW_LAT_EMBB, UINT64_MAX, 2000, 0, 0},
                {2, 5, NrQosFlow::GBR_CONV_VOICE, 800000, 2000, 0, 0},
                {2, 6, NrQosFlow::DGBR_DISCRETE_AUT_SMALL, 800000, 2000, 0, 0},
                {3, 7, NrQosFlow::GBR_CONV_VIDEO, 800000, 2000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, 800, MilliSeconds(1));
            std::map<uint8_t, std::pair<uint8_t, uint32_t>> byLc;
            if (VerifyAndApplyAssignations(tag, lcgMap, assigned, 800, byLc))
            {
                NS_TEST_EXPECT_MSG_EQ(byLc.size(), 5u, tag << "Expected exactly 5 unique LCs");
                NS_TEST_EXPECT_MSG_EQ(byLc[3].first, 0u, tag << "Non-GBR LC 3 must keep LCG 0");
                NS_TEST_EXPECT_MSG_EQ(byLc[4].first, 1u, tag << "Non-GBR LC 4 must keep LCG 1");
                NS_TEST_EXPECT_MSG_EQ(byLc[5].first, 2u, tag << "GBR LC 5 must keep LCG 2");
                NS_TEST_EXPECT_MSG_EQ(byLc[6].first, 2u, tag << "DC-GBR LC 6 must keep LCG 2");
                NS_TEST_EXPECT_MSG_EQ(byLc[7].first, 3u, tag << "GBR LC 7 must keep LCG 3");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(byLc[3].second,
                                            100u,
                                            tag << "LC 3 must not be starved");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(byLc[4].second,
                                            100u,
                                            tag << "LC 4 must not be starved");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(byLc[5].second, 100u, tag << "LC 5 must meet GBR");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(byLc[6].second, 100u, tag << "LC 6 must meet GBR");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(byLc[7].second, 100u, tag << "LC 7 must meet GBR");
            }
        }

        // Scenario C: Saturated multi-GBR in LCG 2 and LCG 3 with LCG 1 absent.
        // Total GBR per 1 ms slot = 600 B >= TBS (400 B).
        {
            const std::string tag = "[NonOneLcg-MultiGbr-Saturated] ";
            LCG lcgMap = BuildQosLcgMap({
                {2, 4, NrQosFlow::GBR_CONV_VOICE, 2400000, 2000, 0, 0},
                {3, 5, NrQosFlow::DGBR_DISCRETE_AUT_SMALL, 2400000, 2000, 0, 0},
                {0, 6, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 2000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, 400, MilliSeconds(1));
            std::map<uint8_t, std::pair<uint8_t, uint32_t>> byLc;
            if (VerifyAndApplyAssignations(tag, lcgMap, assigned, 400, byLc))
            {
                NS_TEST_EXPECT_MSG_EQ(byLc.size(),
                                      2u,
                                      tag << "Only the 2 GBR LCs should be served");
                NS_TEST_EXPECT_MSG_EQ(byLc[4].first, 2u, tag << "GBR LC 4 must keep LCG 2");
                NS_TEST_EXPECT_MSG_EQ(byLc[4].second, 200u, tag << "GBR LC 4 must get 200 B");
                NS_TEST_EXPECT_MSG_EQ(byLc[5].first, 3u, tag << "DC-GBR LC 5 must keep LCG 3");
                NS_TEST_EXPECT_MSG_EQ(byLc[5].second, 200u, tag << "DC-GBR LC 5 must get 200 B");
                NS_TEST_EXPECT_MSG_EQ(byLc.count(6), 0u, tag << "Non-GBR LC 6 must get 0 B");
            }
        }
    }

    /**
     * @brief Verify sub-bug (3): NrMacSchedulerLCG::AssignedData guards unsigned underflow when
     *        size < rlcOverhead, both directly and through NrMacSchedulerLcQos small-TBS grants.
     *
     * @param schedLc QoS logical channel scheduler instance under test.
     */
    void VerifyAssignedDataUnsignedUnderflow(Ptr<NrMacSchedulerLcAlgorithm> schedLc)
    {
        // Part A1: Direct AssignedData on DL DRB (LCID 3, rlcOverhead = 2).
        for (uint32_t smallSize : {0u, 1u, 2u})
        {
            LCG lcgMap = BuildQosLcgMap({
                {2, 3, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 1000, 0, 0},
            });
            lcgMap.at(2)->AssignedData(3, smallSize, "DL");
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(2)->GetTotalSizeOfLC(3),
                                  1000u,
                                  "DL DRB AssignedData(size=" << smallSize
                                                              << ") must not underflow and zero "
                                                                 "the 1000 B RLC TX queue");
        }
        {
            LCG lcgMap = BuildQosLcgMap({
                {2, 3, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 1000, 0, 0},
            });
            lcgMap.at(2)->AssignedData(3, 102, "DL");
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(2)->GetTotalSizeOfLC(3),
                                  900u,
                                  "DL DRB AssignedData(102) must drain 100 B payload");
            lcgMap.at(2)->AssignedData(3, 902, "DL");
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(2)->GetTotalSizeOfLC(3),
                                  0u,
                                  "DL DRB AssignedData(902) must drain remaining 900 B to 0");
        }

        // Part A2: Direct AssignedData on DL SRB1 (LCID 1, rlcOverhead = 4).
        for (uint32_t smallSize : {0u, 1u, 2u, 3u, 4u})
        {
            LCG lcgMap = BuildQosLcgMap({
                {0, 1, NrQosFlow::NGBR_IMS, UINT64_MAX, 1000, 0, 0},
            });
            lcgMap.at(0)->AssignedData(1, smallSize, "DL");
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(0)->GetTotalSizeOfLC(1),
                                  1000u,
                                  "DL SRB1 AssignedData(size=" << smallSize
                                                               << ") must not underflow and zero "
                                                                  "the 1000 B RLC TX queue");
        }
        {
            LCG lcgMap = BuildQosLcgMap({
                {0, 1, NrQosFlow::NGBR_IMS, UINT64_MAX, 1000, 0, 0},
            });
            lcgMap.at(0)->AssignedData(1, 104, "DL");
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(0)->GetTotalSizeOfLC(1),
                                  900u,
                                  "DL SRB1 AssignedData(104) must drain 100 B payload");
            lcgMap.at(0)->AssignedData(1, 904, "DL");
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(0)->GetTotalSizeOfLC(1),
                                  0u,
                                  "DL SRB1 AssignedData(904) must drain remaining 900 B to 0");
        }

        // Part A3: Direct AssignedData on UL DRB (LCID 3, rlcOverhead = 2) and UL SRB1 (LCID 1).
        for (uint8_t lcId : {static_cast<uint8_t>(1), static_cast<uint8_t>(3)})
        {
            for (uint32_t smallSize : {0u, 1u, 2u})
            {
                LCG lcgMap = BuildQosLcgMap({
                    {1, lcId, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 1000, 0, 0},
                });
                lcgMap.at(1)->AssignedData(lcId, smallSize, "UL");
                NS_TEST_EXPECT_MSG_EQ(lcgMap.at(1)->GetTotalSizeOfLC(lcId),
                                      1000u,
                                      "UL LCID " << +lcId << " AssignedData(size=" << smallSize
                                                 << ") must not underflow TX queue");
            }
            LCG lcgMap = BuildQosLcgMap({
                {1, lcId, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 1000, 0, 0},
            });
            lcgMap.at(1)->AssignedData(lcId, 102, "UL");
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(1)->GetTotalSizeOfLC(lcId),
                                  900u,
                                  "UL LCID " << +lcId << " AssignedData(102) must drain 100 B");
        }

        // Part A4: Fallthrough from insufficient ReTx queue into TX queue with size < rlcOverhead.
        {
            LCG lcgMap = BuildQosLcgMap({
                {2, 3, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 1000, 500, 0},
            });
            lcgMap.at(2)->AssignedData(3, 1, "DL");
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(2)->GetTotalSizeOfLC(3),
                                  1500u,
                                  "DL DRB AssignedData(1) with pending ReTx+TX must not zero TX "
                                  "queue on fallthrough");
        }

        // Part B: Integrated NrMacSchedulerLcQos + NrMacSchedulerLCG::AssignedData small-TBS path.
        // When LcQos assigns 3..4 B to a DRB or 3..6 B to DL SRB1, subtracting MAC_SUBHEADER_SIZE
        // (3 B) yields size < rlcOverhead; the pending DL RLC buffer must stay intact (1000 B).
        for (uint32_t smallTbs : {3u, 4u})
        {
            LCG lcgMap = BuildQosLcgMap({
                {2, 3, NrQosFlow::NGBR_VIDEO_TCP_DEFAULT, UINT64_MAX, 1000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, smallTbs, MilliSeconds(1));
            for (const auto& entry : assigned)
            {
                const bool hasLcg = (lcgMap.find(entry.m_lcg) != lcgMap.end());
                NS_TEST_EXPECT_MSG_EQ(hasLcg,
                                      true,
                                      "Small-TBS DRB assignation must reference valid LCG");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(entry.m_bytes,
                                            MAC_SUBHEADER_SIZE,
                                            "Assigned bytes must be >= MAC_SUBHEADER_SIZE");
                if (hasLcg && entry.m_bytes >= MAC_SUBHEADER_SIZE)
                {
                    lcgMap.at(entry.m_lcg)->AssignedData(entry.m_lcId,
                                                         entry.m_bytes - MAC_SUBHEADER_SIZE,
                                                         "DL");
                }
            }
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(2)->GetTotalSizeOfLC(3),
                                  1000u,
                                  "LcQos + AssignedData with TBS=" << smallTbs
                                                                   << " B must not wipe DL DRB "
                                                                      "1000 B buffer");
        }

        for (uint32_t smallTbs : {3u, 4u, 5u, 6u})
        {
            LCG lcgMap = BuildQosLcgMap({
                {0, 1, NrQosFlow::NGBR_IMS, UINT64_MAX, 1000, 0, 0},
            });
            auto assigned = schedLc->AssignBytesToDlLC(lcgMap, smallTbs, MilliSeconds(1));
            for (const auto& entry : assigned)
            {
                const bool hasLcg = (lcgMap.find(entry.m_lcg) != lcgMap.end());
                NS_TEST_EXPECT_MSG_EQ(hasLcg,
                                      true,
                                      "Small-TBS SRB1 assignation must reference valid LCG");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(entry.m_bytes,
                                            MAC_SUBHEADER_SIZE,
                                            "Assigned bytes must be >= MAC_SUBHEADER_SIZE");
                if (hasLcg && entry.m_bytes >= MAC_SUBHEADER_SIZE)
                {
                    lcgMap.at(entry.m_lcg)->AssignedData(entry.m_lcId,
                                                         entry.m_bytes - MAC_SUBHEADER_SIZE,
                                                         "DL");
                }
            }
            NS_TEST_EXPECT_MSG_EQ(lcgMap.at(0)->GetTotalSizeOfLC(1),
                                  1000u,
                                  "LcQos + AssignedData with TBS=" << smallTbs
                                                                   << " B must not wipe DL SRB1 "
                                                                      "1000 B buffer");
        }
    }

    void DoRun() override
    {
        ScopedSimulatorCleanup cleanup;
        Ptr<NrMacSchedulerLcAlgorithm> schedLc = CreateObject<NrMacSchedulerLcQos>();

        VerifyGbrPerSlotUnitConversion(schedLc);
        VerifyNonOneLcgIdPreservation(schedLc);
        VerifyAssignedDataUnsignedUnderflow(schedLc);
    }
};

class NrTestSchedLcSuite : public TestSuite
{
  public:
    NrTestSchedLcSuite()
        : TestSuite("nr-test-sched-lc", Type::UNIT)
    {
        bool isDl = true;
        // clang-format off
        // The LC RR scheduler refuses to split a TB into sub-PDUs smaller
        // than 10 bytes (3 MAC subheader + 7 RLC AM data PDU minimum), and
        // it leaves SRB allocation to AssignControlBytes(). Small TBs are
        // deferred to a later slot, and the expected per-LCG byte counts
        // below reflect that round-up: each served data LC gets at least
        // 10 bytes per round before the remainder is poured into the LC
        // that still has data to send.
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (), tbs = 0",                   "ns3::NrMacSchedulerLcRR",{},                        0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (), tbs = 1",                   "ns3::NrMacSchedulerLcRR",{},                        1, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:0B), tbs = 0",               "ns3::NrMacSchedulerLcRR",{{1,0}},                   0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B), tbs = 0",               "ns3::NrMacSchedulerLcRR",{{1,1}},                   0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B), tbs = 1",               "ns3::NrMacSchedulerLcRR",{{1,1}},                   1, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B), tbs = 2",               "ns3::NrMacSchedulerLcRR",{{1,1}},                   2, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:1B), tbs = 0",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:1B), tbs = 1",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            1, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:1B), tbs = 2",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            2, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:1B), tbs = 3",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            3, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:1B), tbs = 4",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            4, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 0",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 1",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     1, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 2",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     2, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 3",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     3, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 4",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     4, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 5",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     5, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 6",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     6, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 7",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     7, {{1,7}}                ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 8",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     8, {{1,8}}                ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:3B), tbs = 9",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     9, {{1,8}}                ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:300B), tbs = 300", "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,300}}, 300, {{1,8}, {2,10}, {3,282}}), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:297B), tbs = 309", "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,297}}, 309, {{1,8}, {2,10}, {3,291}}), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr(!isDl, "LcRR UL flows (1:1B,2:2B,3:300B), tbs = 315", "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,300}}, 315, {{1,8}, {2,10}, {3,297}}), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (), tbs = 0",                   "ns3::NrMacSchedulerLcRR",{},                        0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (), tbs = 1",                   "ns3::NrMacSchedulerLcRR",{},                        1, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:0B), tbs = 0",               "ns3::NrMacSchedulerLcRR",{{1,0}},                   0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B), tbs = 0",               "ns3::NrMacSchedulerLcRR",{{1,1}},                   0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B), tbs = 1",               "ns3::NrMacSchedulerLcRR",{{1,1}},                   1, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B), tbs = 2",               "ns3::NrMacSchedulerLcRR",{{1,1}},                   2, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:1B), tbs = 0",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:1B), tbs = 1",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            1, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:1B), tbs = 2",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            2, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:1B), tbs = 3",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            3, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:1B), tbs = 4",          "ns3::NrMacSchedulerLcRR",{{1,1}, {2,1}},            4, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 0",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     0, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 1",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     1, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 2",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     2, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 3",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     3, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 4",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     4, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 5",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     5, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 6",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     6, {}                     ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 7",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     7, {{1,7}}                ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 8",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     8, {{1,8}}                ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:3B), tbs = 9",     "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,3}},     9, {{1,8}}                ), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:300B), tbs = 300", "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,300}}, 300, {{1,8}, {2,10}, {3,282}}), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:297B), tbs = 309", "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,297}}, 309, {{1,8}, {2,10}, {3,291}}), Duration::QUICK);
        AddTestCase(new NrTestMacSchedLcRr( isDl, "LcRR DL flows (1:1B,2:2B,3:300B), tbs = 313", "ns3::NrMacSchedulerLcRR",{{1,1}, {2,2}, {3,300}}, 313, {{1,8}, {2,10}, {3,295}}), Duration::QUICK);
        // clang-format on
        AddTestCase(new NrTestMacSchedLcQosAndLcgCase(), Duration::QUICK);
    }
};

static NrTestSchedLcSuite nrSchedLcTestSuite; //!< NR LC scheduler test suite

} // namespace ns3
