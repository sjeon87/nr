// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-verification-test-utils.h"

#include "ns3/attribute-container.h"
#include "ns3/boolean.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/data-rate.h"
#include "ns3/double.h"
#include "ns3/inet-socket-address.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-address-helper.h"
#include "ns3/log.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/nr-phy-sap.h"
#include "ns3/nr-sl-helper.h"
#include "ns3/nr-sl-preconfiguration-factory.h"
#include "ns3/nr-sl-qos-rule.h"
#include "ns3/nr-sl-rrc-sap.h"
#include "ns3/nr-sl-trace-helper.h"
#include "ns3/nr-sl-ue-mac-scheduler-default.h"
#include "ns3/nr-sl-ue-mac.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/on-off-helper.h"
#include "ns3/packet-sink-helper.h"
#include "ns3/pointer.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/rng-seed-manager.h"
#include "ns3/simulator.h"
#include "ns3/single-model-spectrum-channel.h"
#include "ns3/string.h"
#include "ns3/test.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <iterator>
#include <list>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

/**
 * @file
 * @ingroup nr-test
 *
 * Verification tests of the NR sidelink selection of resources by the MAC layer
 * (TS 38.321 Sec. 5.22.1) against the 3GPP specifications.  See the description
 * of the labels and trace files in nr-sl-sensing-verification-test.cc.
 */

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlSchedulerVerificationTest");

/// A set of (slot, starting subchannel) pairs
using SlVerSlotStarts = std::set<std::pair<uint64_t, uint8_t>>;

/**
 * @ingroup nr-test
 *
 * @brief A PHY SAP that only reports the BWP id, which is all that the MAC needs
 * for the selection of resources
 */
class SlVerPhySapProvider : public NrPhySapProvider
{
  public:
    void SendMacPdu(const Ptr<Packet>& p,
                    const SfnSf& sfn,
                    uint8_t symStart,
                    uint16_t rnti) override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    void SendControlMessage(Ptr<NrControlMessage> msg) override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    void SendRachPreamble(uint8_t PreambleId, uint8_t Rnti) override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    void SetSlotAllocInfo(const SlotAllocInfo& slotAllocInfo) override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    void NotifyConnectionSuccessful() override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    BeamId GetBeamId(uint8_t rnti) const override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    Ptr<const SpectrumModel> GetSpectrumModel() override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    uint16_t GetBwpId() const override
    {
        return 0;
    }

    uint16_t GetCellId() const override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    Time GetSlotPeriod() const override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    uint32_t GetRbNum() const override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    void RegisterToGnb(uint16_t cellId) override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    uint32_t GetArfcn() const override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }
};

/**
 * @ingroup nr-test
 *
 * @brief A sidelink PHY SAP that only reports the slot period of numerology 0,
 * which is all that the MAC needs to convert a reservation period to slots
 */
class SlVerSlPhySapProvider : public NrSlUePhySapProvider
{
  public:
    uint32_t GetBwInRbs() const override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    void SendPscchMacPdu(Ptr<Packet> p) override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    void SendPsschMacPdu(Ptr<Packet> p, uint32_t dstL2Id) override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    void SetNrSlVarTtiAllocInfo(const SfnSf& sfn, const NrSlVarTtiAllocInfo& varTtiInfo) override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }

    uint16_t GetNumerology() const override
    {
        return 0;
    }

    double GetCentralFrequency() const override
    {
        NS_FATAL_ERROR("Not used by the verification tests");
    }
};

/**
 * @ingroup nr-test
 *
 * @brief Scenario for a verification test of the selection of resources by the
 * MAC layer, as performed by NrSlUeMacSchedulerDefault
 *
 * The scenario holds a MAC with a resource pool and no PHY, and a scheduler bound
 * to it, whose private methods it calls directly.  No simulation events are
 * executed.  Slots are normalized slot numbers of numerology 0, and the selection
 * is triggered in slot n = 1000.  This class is a friend of NrSlUeMac and of
 * NrSlUeMacSchedulerDefault.
 */
class SlVerSchedulerScenario
{
  public:
    static constexpr uint64_t N = 1000; //!< Slot n in which the selection is triggered

    /**
     * @brief Constructor
     * @param config Configuration of the resource pool
     */
    explicit SlVerSchedulerScenario(const SlVerPoolConfig& config = SlVerPoolConfig());

    /**
     * @brief Create a candidate resource
     * @param slot Slot of the resource
     * @param start Starting subchannel of the resource
     * @return The candidate resource, of one subchannel
     */
    SlResourceInfo Candidate(uint64_t slot, uint8_t start = 0) const;

    /**
     * @brief Create a candidate resource on each subchannel of a range of slots
     * @param first First slot
     * @param last Last slot
     * @return The candidate resources
     */
    std::list<SlResourceInfo> Candidates(uint64_t first, uint64_t last) const;

    /**
     * @brief Create a candidate resource on subchannel 0 of each of the given slots
     * @param slots The slots
     * @return The candidate resources
     */
    std::list<SlResourceInfo> CandidatesAt(const std::vector<uint64_t>& slots) const;

    /**
     * @brief Call NrSlUeMacSchedulerDefault::GetRandomReselectionCounter()
     * @param rri The resource reservation interval
     * @return The counter
     */
    uint8_t DrawReselCounter(Time rri) const;

    /**
     * @brief Call NrSlUeMacSchedulerDefault::MakeSpsReselectionDecisions()
     */
    void MakeSpsDecisions();

    /**
     * @brief Call NrSlUeMacSchedulerDefault::FilterTxOpportunities() in slot n
     * @param candidates The candidate resources
     * @param rri The resource reservation interval
     * @param cResel C_resel
     * @return The candidate resources that were not removed
     */
    std::list<SlResourceInfo> Filter(const std::list<SlResourceInfo>& candidates,
                                     Time rri,
                                     uint16_t cResel);

    /**
     * @brief Call NrSlUeMacSchedulerDefault::SelectResourcesForBlindRetransmissions()
     * @param candidates The candidate resources
     * @param numTx Maximum number of transmissions
     * @return The selected resources
     */
    std::list<SlResourceInfo> SelectBlind(const std::list<SlResourceInfo>& candidates,
                                          uint8_t numTx);

    /**
     * @brief Call NrSlUeMacSchedulerDefault::SelectResourcesWithConstraint()
     * @param candidates The candidate resources
     * @param harqEnabled Whether HARQ retransmission resources are selected
     * @param numTx Maximum number of transmissions
     * @return The selected resources
     */
    std::list<SlResourceInfo> SelectConstrained(const std::list<SlResourceInfo>& candidates,
                                                bool harqEnabled,
                                                uint8_t numTx);

    /**
     * @brief Call NrSlUeMacSchedulerDefault::DoNrSlAllocation() for a destination
     * with HARQ enabled
     * @param candidates The candidate resources
     * @param numTx Number of transmissions
     * @return The slot allocations of the grant
     */
    std::set<SlGrantResource> Allocate(const std::list<SlResourceInfo>& candidates, uint8_t numTx);

    /**
     * @brief Set the probability of keeping the resources of an SPS grant
     * @param probability sl-ProbResourceKeep
     */
    void SetProbResourceKeep(double probability);

    /**
     * @brief Set the WholeSlotExclusion attribute of the scheduler
     * @param exclude The value of the attribute
     */
    void SetWholeSlotExclusion(bool exclude);

    /**
     * @brief Add a resource of a published grant
     * @param slot Slot of the resource
     * @param start Starting subchannel of the resource
     * @param length Number of subchannels of the resource
     */
    void AddPublished(uint64_t slot, uint8_t start, uint8_t length);

    /**
     * @brief Add an unpublished grant
     * @param dst Destination of the grant
     * @param resources (slot, starting subchannel, number of subchannels) of its resources
     */
    void AddUnpublished(uint32_t dst,
                        const std::vector<std::tuple<uint64_t, uint8_t, uint8_t>>& resources);

    /**
     * @brief Add an SPS or dynamic grant whose reselection counter is the given one,
     * and that has not yet decided to keep or reselect its resources
     * @param dst Destination of the grant
     * @param counter The value of the reselection counter
     * @param isDynamic Whether the grant is dynamic
     */
    void AddGrantForDecision(uint32_t dst, uint8_t counter, bool isDynamic = false);

    /**
     * @brief Call NrSlUeMacSchedulerDefault::AddSpsPeriod() in slot n, on a grant of
     * one resource per period, in slot n and subchannel 0
     *
     * The scenario has no HARQ process, so the method must refuse the period before
     * it renews the timer of the process.
     *
     * @param cResel C_resel of the grant
     * @param added Number of periods already added to the grant
     * @param skippedSlot Slot of the skipped period
     * @param rri The resource reservation interval
     * @return Whether the period was added
     */
    bool TryAddSpsPeriod(uint16_t cResel, uint16_t added, uint64_t skippedSlot, Time rri);

    /**
     * @brief Call NrSlUeMacSchedulerDefault::CreateSpsPeriodSlots() on a grant of
     * one resource per period
     *
     * @param baseSlot Slot of the resource in the base period
     * @param basePsschSymLength PSSCH length of the resource in the base period
     * @param offset Offset of the period to create, in slots
     * @return The resource of the created period
     */
    SlGrantResource CreateSpsPeriodSlot(uint64_t baseSlot,
                                        uint16_t basePsschSymLength,
                                        uint64_t offset) const;

    /**
     * @brief Get the resource pool of the scenario
     * @return The resource pool
     */
    Ptr<const NrSlCommResourcePool> GetPool() const;

    /**
     * @brief Return the decision of the first grant of a destination
     * @param dst Destination of the grant
     * @return The decision of the grant
     */
    NrSlUeMacScheduler::GrantInfo::SpsDecision GetDecision(uint32_t dst) const;

    /**
     * @brief Make the first grant of a destination undecided, as in a new cycle
     * @param dst Destination of the grant
     */
    void ResetDecision(uint32_t dst);

    /**
     * @brief Return the number of notifications of the GrantReused trace source
     * @return The number of notifications
     */
    uint32_t GetGrantsReused() const;

    /**
     * @brief Write a scheduling trace with NrSlTraceHelper::WriteSchedulingTrace()
     * @param os The output stream
     * @param label Label of the sub-case
     * @param t2 T2 (slots)
     * @param candidates The set S_A
     * @param offered The candidates offered to the grant
     * @param selected The selected resources, which must not be empty
     * @param rri The resource reservation interval
     * @param cResel C_resel
     * @param harqEnabled Whether the grant uses HARQ
     */
    void WriteTrace(std::ostream& os,
                    const std::string& label,
                    uint16_t t2,
                    const std::list<SlResourceInfo>& candidates,
                    const std::list<SlResourceInfo>& offered,
                    const std::list<SlResourceInfo>& selected,
                    Time rri,
                    uint16_t cResel,
                    bool harqEnabled) const;

  private:
    SlVerPoolConfig m_config;                   //!< Configuration of the resource pool
    SlVerPhySapProvider m_phySapProvider;       //!< PHY SAP of the MAC; outlives the MAC
    SlVerSlPhySapProvider m_slPhySapProvider;   //!< Sidelink PHY SAP of the MAC; outlives the MAC
    Ptr<NrSlUeMac> m_mac;                       //!< The MAC
    Ptr<NrSlUeMacSchedulerDefault> m_scheduler; //!< The scheduler
    uint32_t m_grantsReused{0};                 //!< Notifications of GrantReused
};

SlVerSchedulerScenario::SlVerSchedulerScenario(const SlVerPoolConfig& config)
    : m_config(config)
{
    m_mac = CreateObject<NrSlUeMac>();
    m_mac->SetPhySapProvider(&m_phySapProvider);
    m_mac->SetNrSlUePhySapProvider(&m_slPhySapProvider);
    m_mac->m_slTxPool = CreateSlVerPool(config);
    m_mac->SetSlActivePoolId(0);
    m_scheduler = CreateObject<NrSlUeMacSchedulerDefault>();
    m_scheduler->SetNrSlUeMac(m_mac);
    m_scheduler->AssignStreams(1);
    m_scheduler->TraceConnectWithoutContext(
        "GrantReused",
        Callback<void, double, double>([this](double, double) { m_grantsReused++; }));
}

SlResourceInfo
SlVerSchedulerScenario::Candidate(uint64_t slot, uint8_t start) const
{
    return SlResourceInfo(10,
                          0,
                          2,
                          2,
                          10,
                          10,
                          m_config.maxNumPerReserve,
                          static_cast<uint8_t>(m_config.psfchPeriod),
                          static_cast<uint8_t>(m_config.minTimeGapPsfch),
                          2,
                          ToSfnSf(slot),
                          start,
                          1);
}

std::list<SlResourceInfo>
SlVerSchedulerScenario::Candidates(uint64_t first, uint64_t last) const
{
    std::list<SlResourceInfo> candidates;
    for (uint64_t slot = first; slot <= last; slot++)
    {
        for (uint16_t start = 0; start < m_config.subchannels; start++)
        {
            candidates.push_back(Candidate(slot, start));
        }
    }
    return candidates;
}

std::list<SlResourceInfo>
SlVerSchedulerScenario::CandidatesAt(const std::vector<uint64_t>& slots) const
{
    std::list<SlResourceInfo> candidates;
    for (const auto slot : slots)
    {
        candidates.push_back(Candidate(slot));
    }
    return candidates;
}

uint8_t
SlVerSchedulerScenario::DrawReselCounter(Time rri) const
{
    return m_scheduler->GetRandomReselectionCounter(rri);
}

void
SlVerSchedulerScenario::MakeSpsDecisions()
{
    m_scheduler->MakeSpsReselectionDecisions();
}

std::list<SlResourceInfo>
SlVerSchedulerScenario::Filter(const std::list<SlResourceInfo>& candidates,
                               Time rri,
                               uint16_t cResel)
{
    return m_scheduler->FilterTxOpportunities(ToSfnSf(N), candidates, rri, cResel);
}

std::list<SlResourceInfo>
SlVerSchedulerScenario::SelectBlind(const std::list<SlResourceInfo>& candidates, uint8_t numTx)
{
    return m_scheduler->SelectResourcesForBlindRetransmissions(candidates, numTx);
}

std::list<SlResourceInfo>
SlVerSchedulerScenario::SelectConstrained(const std::list<SlResourceInfo>& candidates,
                                          bool harqEnabled,
                                          uint8_t numTx)
{
    return m_scheduler->SelectResourcesWithConstraint(candidates, harqEnabled, numTx);
}

std::set<SlGrantResource>
SlVerSchedulerScenario::Allocate(const std::list<SlResourceInfo>& candidates, uint8_t numTx)
{
    AllocationInfo allocationInfo;
    allocationInfo.m_harqEnabled = true;
    allocationInfo.m_selectedNumTx = numTx;
    std::set<SlGrantResource> slotAllocList;
    m_scheduler->DoNrSlAllocation(candidates,
                                  std::make_shared<NrSlUeMacSchedulerDstInfo>(2),
                                  slotAllocList,
                                  allocationInfo);
    return slotAllocList;
}

void
SlVerSchedulerScenario::SetProbResourceKeep(double probability)
{
    m_mac->m_slProbResourceKeep = probability;
}

void
SlVerSchedulerScenario::SetWholeSlotExclusion(bool exclude)
{
    m_scheduler->SetAttribute("WholeSlotExclusion", BooleanValue(exclude));
}

void
SlVerSchedulerScenario::AddPublished(uint64_t slot, uint8_t start, uint8_t length)
{
    SlGrantResource resource;
    resource.sfn = ToSfnSf(slot);
    resource.slPsschSubChStart = start;
    resource.slPsschSubChLength = length;
    m_scheduler->m_publishedGrants.push_back(resource);
}

void
SlVerSchedulerScenario::AddUnpublished(
    uint32_t dst,
    const std::vector<std::tuple<uint64_t, uint8_t, uint8_t>>& resources)
{
    NrSlUeMacScheduler::GrantInfo grant;
    for (const auto& [slot, start, length] : resources)
    {
        SlGrantResource resource;
        resource.sfn = ToSfnSf(slot);
        resource.dstL2Id = dst;
        resource.ndi = 1;
        resource.slPsschSubChStart = start;
        resource.slPsschSubChLength = length;
        grant.slotAllocations.insert(resource);
    }
    m_scheduler->m_grantInfo[dst].push_back(grant);
}

void
SlVerSchedulerScenario::AddGrantForDecision(uint32_t dst, uint8_t counter, bool isDynamic)
{
    NrSlUeMacScheduler::GrantInfo grant;
    grant.isDynamic = isDynamic;
    grant.slResoReselCounter = counter;
    grant.rri = MilliSeconds(100);
    m_scheduler->m_grantInfo[dst].push_back(grant);
}

bool
SlVerSchedulerScenario::TryAddSpsPeriod(uint16_t cResel,
                                        uint16_t added,
                                        uint64_t skippedSlot,
                                        Time rri)
{
    NrSlUeMacScheduler::GrantInfo grant;
    grant.cReselCounter = cResel;
    grant.addedPeriods = added;
    grant.rri = rri;
    SlGrantResource base;
    base.sfn = ToSfnSf(N);
    base.ndi = 1;
    base.slPsschSubChStart = 0;
    base.slPsschSubChLength = 1;
    grant.baseSlotPattern.insert(base);
    return m_scheduler->AddSpsPeriod(ToSfnSf(N), ToSfnSf(skippedSlot), grant);
}

SlGrantResource
SlVerSchedulerScenario::CreateSpsPeriodSlot(uint64_t baseSlot,
                                            uint16_t basePsschSymLength,
                                            uint64_t offset) const
{
    NrSlUeMacScheduler::GrantInfo grant;
    SlGrantResource base;
    base.sfn = ToSfnSf(baseSlot);
    base.ndi = 1;
    base.slPsschSubChStart = 0;
    base.slPsschSubChLength = 1;
    base.slPsschSymLength = basePsschSymLength;
    grant.baseSlotPattern.insert(base);
    return m_scheduler->CreateSpsPeriodSlots(grant, offset).front();
}

Ptr<const NrSlCommResourcePool>
SlVerSchedulerScenario::GetPool() const
{
    return m_mac->m_slTxPool;
}

NrSlUeMacScheduler::GrantInfo::SpsDecision
SlVerSchedulerScenario::GetDecision(uint32_t dst) const
{
    return m_scheduler->m_grantInfo.at(dst).front().spsDecision;
}

void
SlVerSchedulerScenario::ResetDecision(uint32_t dst)
{
    auto& grant = m_scheduler->m_grantInfo.at(dst).front();
    grant.spsDecision = NrSlUeMacScheduler::GrantInfo::SpsDecision::UNDECIDED;
    grant.rri = MilliSeconds(100);
}

uint32_t
SlVerSchedulerScenario::GetGrantsReused() const
{
    return m_grantsReused;
}

void
SlVerSchedulerScenario::WriteTrace(std::ostream& os,
                                   const std::string& label,
                                   uint16_t t2,
                                   const std::list<SlResourceInfo>& candidates,
                                   const std::list<SlResourceInfo>& offered,
                                   const std::list<SlResourceInfo>& selected,
                                   Time rri,
                                   uint16_t cResel,
                                   bool harqEnabled) const
{
    NrSlUeMacSchedulerDefault::SchedulingReport report;
    report.m_sfn = ToSfnSf(N);
    report.m_subchannels = m_config.subchannels;
    report.m_psfchPeriod = m_config.psfchPeriod;
    report.m_t1 = 2;
    report.m_t2 = t2;
    report.m_transmissionParams = NrSlUeMac::NrSlTransmissionParams(1, Seconds(0), 1, rri, cResel);
    report.m_candidates = candidates;
    report.m_filteredCandidates = offered;
    report.m_publishedGrants = m_scheduler->m_publishedGrants;
    report.m_unpublishedGrants = m_scheduler->m_grantInfo;
    report.m_grant.isDynamic = rri.IsZero();
    report.m_grant.harqEnabled = harqEnabled;
    report.m_grant.nSelected = static_cast<uint8_t>(selected.size());
    uint8_t ndi = 1;
    for (const auto& it : selected)
    {
        SlGrantResource resource;
        resource.sfn = it.sfn;
        resource.dstL2Id = 1;
        resource.ndi = ndi;
        resource.slPsschSubChStart = it.slSubchannelStart;
        resource.slPsschSubChLength = it.slSubchannelLength;
        report.m_grant.slotAllocations.insert(resource);
        ndi = 0;
    }
    NrSlTraceHelper::WriteSchedulingTrace(os, report, {{"label", label}});
}

/**
 * @ingroup nr-test
 *
 * @brief Return the (slot, starting subchannel) pairs of a list of resources
 * @param resources The resources
 * @return The set of (slot, starting subchannel) pairs
 */
static SlVerSlotStarts
SlotStartsOf(const std::list<SlResourceInfo>& resources)
{
    SlVerSlotStarts slotStarts;
    for (const auto& it : resources)
    {
        slotStarts.emplace(it.sfn.Normalize(), it.slSubchannelStart);
    }
    return slotStarts;
}

/**
 * @ingroup nr-test
 *
 * @brief Return the slots of a list of resources sorted by slot
 * @param resources The resources
 * @return The slots
 */
static std::vector<uint64_t>
SlotsOf(const std::list<SlResourceInfo>& resources)
{
    std::vector<uint64_t> slots;
    for (const auto& it : resources)
    {
        slots.push_back(it.sfn.Normalize());
    }
    return slots;
}

/**
 * @ingroup nr-test
 *
 * @brief Base class of the scheduler verification test cases
 *
 * The tests are statistical, so the seed and the run are fixed while a test
 * case runs; the scenario fixes the streams.
 */
class SlVerSchedulerTestCase : public SlVerTestCase
{
  public:
    using SlVerTestCase::SlVerTestCase;

  protected:
    /**
     * @brief Open a file for one sub-case of the test in the test's temporary directory
     * @param label Label of the sub-case
     * @param extension Extension of the file
     * @return The output stream
     */
    std::ofstream OpenFile(const std::string& label, const std::string& extension);

  private:
    void DoSetup() override;
    void DoTeardown() override;

    uint32_t m_seed{0}; //!< Seed to restore
    uint64_t m_run{0};  //!< Run to restore
};

std::ofstream
SlVerSchedulerTestCase::OpenFile(const std::string& label, const std::string& extension)
{
    return std::ofstream(CreateTempDirFilename(FileName(label) + extension));
}

void
SlVerSchedulerTestCase::DoSetup()
{
    m_seed = RngSeedManager::GetSeed();
    m_run = RngSeedManager::GetRun();
    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);
}

void
SlVerSchedulerTestCase::DoTeardown()
{
    RngSeedManager::SetSeed(m_seed);
    RngSeedManager::SetRun(m_run);
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.resel-counter: the reselection counter is drawn from the
 * range of TS 38.321 Sec. 5.22.1.1 for the resource reservation interval
 */
class SlVerSchedReselCounterTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedReselCounterTest()
        : SlVerSchedulerTestCase("SL_VER.sched.resel-counter")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSchedReselCounterTest::DoRun()
{
    /// Range of the counter for a resource reservation interval
    struct Range
    {
        int64_t rriMs; //!< P_rsvp_TX (ms)
        uint8_t min;   //!< Smallest value in the specification
        uint8_t max;   //!< Largest value in the specification
    };

    const std::vector<Range> ranges{{20, 25, 75},
                                    {30, 20, 60},
                                    {40, 15, 45},
                                    {50, 10, 30},
                                    {60, 10, 30},
                                    {90, 10, 30},
                                    {100, 5, 15},
                                    {250, 5, 15},
                                    {650, 5, 15},
                                    {1000, 5, 15}};
    SlVerSchedulerScenario scenario;
    auto os = OpenFile("SL_VER.sched.resel-counter", ".csv");
    os << "P_rsvp_TX (ms),Minimum in spec,Maximum in spec,Minimum drawn,Maximum drawn,"
          "Distinct values drawn\n";
    for (const auto& range : ranges)
    {
        std::set<uint8_t> drawn;
        for (uint32_t i = 0; i < 10000; i++)
        {
            drawn.insert(scenario.DrawReselCounter(MilliSeconds(range.rriMs)));
        }
        const auto minDrawn = *drawn.begin();
        const auto maxDrawn = *drawn.rbegin();
        os << range.rriMs << "," << +range.min << "," << +range.max << "," << +minDrawn << ","
           << +maxDrawn << "," << drawn.size() << "\n";
        NS_TEST_ASSERT_MSG_EQ(+minDrawn, +range.min, "Minimum for " << range.rriMs << " ms");
        NS_TEST_ASSERT_MSG_EQ(+maxDrawn, +range.max, "Maximum for " << range.rriMs << " ms");
        NS_TEST_ASSERT_MSG_EQ(drawn.size(),
                              static_cast<size_t>(range.max - range.min + 1),
                              "A value was not drawn for " << range.rriMs << " ms");
    }

    // Every sl-ResourceReservePeriod value converts to the RRC enumeration and back
    std::vector<uint16_t> periods{0};
    for (uint16_t period = 10; period < 100; period += 10)
    {
        periods.push_back(period);
    }
    for (uint16_t period = 100; period <= 1000; period += 50)
    {
        periods.push_back(period);
    }
    for (const auto period : periods)
    {
        NS_TEST_ASSERT_MSG_EQ(
            NrSlRrcSap::GetSlResoResvPrdValue(NrSlRrcSap::GetSlResoResvPrdEnum(period)),
            period,
            "Resource reservation period " << period << " ms does not convert back");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.prob-resource-keep: the decision to keep the resources of
 * an SPS grant is drawn once per reselection cycle, with probability
 * sl-ProbResourceKeep
 */
class SlVerSchedProbResourceKeepTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedProbResourceKeepTest()
        : SlVerSchedulerTestCase("SL_VER.sched.prob-resource-keep")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSchedProbResourceKeepTest::DoRun()
{
    using SpsDecision = NrSlUeMacScheduler::GrantInfo::SpsDecision;
    constexpr uint32_t DST = 1;

    // Case A: one decision over many slots.  With p = 1 and p = 0 the decision
    // is known, and with p = 0.5 a second draw would be likely to change it.
    for (const double p : {1.0, 0.0, 0.5})
    {
        SlVerSchedulerScenario scenario;
        scenario.SetProbResourceKeep(p);
        scenario.AddGrantForDecision(DST, 1);
        scenario.MakeSpsDecisions();
        const auto decision = scenario.GetDecision(DST);
        for (uint32_t slot = 1; slot < 100; slot++)
        {
            scenario.MakeSpsDecisions();
            NS_TEST_ASSERT_MSG_EQ((scenario.GetDecision(DST) == decision),
                                  true,
                                  "Case A: the decision changed with p = " << p);
        }
        NS_TEST_ASSERT_MSG_EQ((decision != SpsDecision::UNDECIDED),
                              true,
                              "Case A: no decision was taken with p = " << p);
        NS_TEST_ASSERT_MSG_EQ(scenario.GetGrantsReused(),
                              (decision == SpsDecision::KEEP ? 1U : 0U),
                              "Case A: wrong number of GrantReused with p = " << p);
        if (p == 1.0)
        {
            NS_TEST_ASSERT_MSG_EQ((decision == SpsDecision::KEEP), true, "Case A: p = 1");
        }
        else if (p == 0.0)
        {
            NS_TEST_ASSERT_MSG_EQ((decision == SpsDecision::RESELECT), true, "Case A: p = 0");
        }
    }

    // Case A: no decision before the counter reaches 1, or for a dynamic grant
    SlVerSchedulerScenario undecided;
    undecided.SetProbResourceKeep(0.5);
    undecided.AddGrantForDecision(DST, 2);
    undecided.AddGrantForDecision(DST + 1, 1, true);
    undecided.MakeSpsDecisions();
    NS_TEST_ASSERT_MSG_EQ((undecided.GetDecision(DST) == SpsDecision::UNDECIDED),
                          true,
                          "Case A: decision with the counter at 2");
    NS_TEST_ASSERT_MSG_EQ((undecided.GetDecision(DST + 1) == SpsDecision::UNDECIDED),
                          true,
                          "Case A: decision for a dynamic grant");

    // Case B: ratio of cycles that keep the resources
    constexpr uint32_t CYCLES = 10000;
    auto os = OpenFile("SL_VER.sched.prob-resource-keep", ".csv");
    os << "sl-ProbResourceKeep,Cycles,Cycles that keep,Ratio\n";
    for (const double p : {0.0, 0.5, 0.8, 1.0})
    {
        SlVerSchedulerScenario scenario;
        scenario.SetProbResourceKeep(p);
        scenario.AddGrantForDecision(DST, 1);
        uint32_t kept = 0;
        for (uint32_t cycle = 0; cycle < CYCLES; cycle++)
        {
            scenario.ResetDecision(DST);
            scenario.MakeSpsDecisions();
            kept += scenario.GetDecision(DST) == SpsDecision::KEEP;
        }
        const double ratio = static_cast<double>(kept) / CYCLES;
        os << p << "," << CYCLES << "," << kept << "," << ratio << "\n";
        NS_TEST_ASSERT_MSG_EQ(scenario.GetGrantsReused(), kept, "Case B: GrantReused");
        if (p == 0.0 || p == 1.0)
        {
            NS_TEST_ASSERT_MSG_EQ(ratio, p, "Case B: ratio must be exact");
        }
        else
        {
            NS_TEST_ASSERT_MSG_EQ_TOL(ratio, p, 0.02, "Case B: ratio");
        }
    }
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.own-grant-filter: candidates that overlap a published or
 * unpublished own grant, directly or in one of their SPS repetitions, are removed
 */
class SlVerSchedOwnGrantFilterTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedOwnGrantFilterTest()
        : SlVerSchedulerTestCase("SL_VER.sched.own-grant-filter")
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Run one sub-case of the test
     * @param label Label of the sub-case
     * @param published Whether the grant is published (otherwise, unpublished)
     * @param removedSps Candidates that an SPS grant with C_resel = 3 removes
     * @param removedTwoPeriods Candidates that an SPS grant with C_resel = 2 removes
     * @param removedDynamic Candidates that a dynamic grant removes
     */
    void RunCase(const std::string& label,
                 bool published,
                 const SlVerSlotStarts& removedSps,
                 const SlVerSlotStarts& removedTwoPeriods,
                 const SlVerSlotStarts& removedDynamic);

    /**
     * @brief Check that the filter removed exactly the given candidates
     * @param candidates The candidates before the filter
     * @param filtered The candidates after the filter
     * @param removed The candidates that must have been removed
     * @param label Label of the sub-case, for the failure messages
     */
    void CheckRemoved(const std::list<SlResourceInfo>& candidates,
                      const std::list<SlResourceInfo>& filtered,
                      const SlVerSlotStarts& removed,
                      const std::string& label);
};

void
SlVerSchedOwnGrantFilterTest::CheckRemoved(const std::list<SlResourceInfo>& candidates,
                                           const std::list<SlResourceInfo>& filtered,
                                           const SlVerSlotStarts& removed,
                                           const std::string& label)
{
    auto before = SlotStartsOf(candidates);
    SlVerSlotStarts expected;
    std::set_difference(before.begin(),
                        before.end(),
                        removed.begin(),
                        removed.end(),
                        std::inserter(expected, expected.end()));
    NS_TEST_ASSERT_MSG_EQ(expected.size() + removed.size(),
                          before.size(),
                          label << ": a resource to remove is not a candidate");
    NS_TEST_ASSERT_MSG_EQ((SlotStartsOf(filtered) == expected),
                          true,
                          label << ": unexpected candidates after the filter");
}

void
SlVerSchedOwnGrantFilterTest::RunCase(const std::string& label,
                                      bool published,
                                      const SlVerSlotStarts& removedSps,
                                      const SlVerSlotStarts& removedTwoPeriods,
                                      const SlVerSlotStarts& removedDynamic)
{
    constexpr uint16_t T2 = 47;
    const Time rri = MilliSeconds(20);
    constexpr uint16_t C_RESEL = 3;

    SlVerSchedulerScenario scenario;
    if (published)
    {
        scenario.AddPublished(1010, 1, 2);
        scenario.AddPublished(1025, 1, 1);
        scenario.AddPublished(1047, 0, 1);
    }
    else
    {
        scenario.AddUnpublished(2, {{1012, 2, 1}, {1035, 2, 1}, {1047, 0, 1}});
    }
    auto candidates = scenario.Candidates(1002, 1000 + T2);

    auto filtered = scenario.Filter(candidates, rri, C_RESEL);
    CheckRemoved(candidates, filtered, removedSps, label + " (SPS)");
    CheckRemoved(candidates,
                 scenario.Filter(candidates, rri, 2),
                 removedTwoPeriods,
                 label + " (SPS, C_resel = 2)");
    CheckRemoved(candidates,
                 scenario.Filter(candidates, Seconds(0), 0),
                 removedDynamic,
                 label + " (dynamic)");

    auto selected = scenario.SelectConstrained(filtered, false, 1);
    NS_TEST_ASSERT_MSG_EQ(selected.size(), 1, label << ": a resource must be selected");
    auto os = OpenFile(label, ".dat");
    scenario.WriteTrace(os, label, T2, candidates, filtered, selected, rri, C_RESEL, false);
}

void
SlVerSchedOwnGrantFilterTest::DoRun()
{
    const auto wholeSlots = [](const std::vector<uint64_t>& slots) {
        SlVerSlotStarts slotStarts;
        for (const auto slot : slots)
        {
            for (uint8_t start = 0; start < 3; start++)
            {
                slotStarts.emplace(slot, start);
            }
        }
        return slotStarts;
    };

    RunCase("SL_VER.sched.own-grant-filter.a",
            true,
            wholeSlots({1005, 1007, 1010, 1025, 1027, 1047}),
            wholeSlots({1005, 1010, 1025, 1027, 1047}),
            wholeSlots({1010, 1025, 1047}));
    RunCase("SL_VER.sched.own-grant-filter.b",
            false,
            wholeSlots({1007, 1012, 1015, 1027, 1035, 1047}),
            wholeSlots({1012, 1015, 1027, 1035, 1047}),
            wholeSlots({1012, 1035, 1047}));
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.sps-pssch-length: the PSSCH length of each period of an
 * SPS grant follows the slot structure of the resource pool
 */
class SlVerSchedSpsPsschLengthTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedSpsPsschLengthTest()
        : SlVerSchedulerTestCase("SL_VER.sched.sps-pssch-length")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSchedSpsPsschLengthTest::DoRun()
{
    SlVerPoolConfig config;
    config.pscchSymbols = 2;
    config.startSymbol = 1;
    config.lengthSymbols = 11;
    config.psfchPeriod = 2;
    SlVerSchedulerScenario scenario(config);
    auto pool = scenario.GetPool();

    // Of the 11 sidelink symbols, 2 are for PSCCH and 1 is a guard
    const uint16_t lengthWithoutPsfch = 8;
    const uint16_t lengthWithPsfch = 5;
    const uint64_t baseSlot = SlVerSchedulerScenario::N;
    bool baseHasPsfch = pool->SlotHasPsfch(baseSlot, 0, 0);

    for (uint64_t offset : {20, 21})
    {
        bool hasPsfch = pool->SlotHasPsfch(baseSlot + offset, 0, 0);
        NS_TEST_ASSERT_MSG_EQ(hasPsfch,
                              (offset == 20) ? baseHasPsfch : !baseHasPsfch,
                              "PSFCH is in every second slot");
        auto resource =
            scenario.CreateSpsPeriodSlot(baseSlot,
                                         baseHasPsfch ? lengthWithPsfch : lengthWithoutPsfch,
                                         offset);
        NS_TEST_EXPECT_MSG_EQ(resource.sfn.Normalize(), baseSlot + offset, "Slot of the period");
        NS_TEST_EXPECT_MSG_EQ(resource.slHasPsfch, hasPsfch, "PSFCH status of the slot");
        NS_TEST_EXPECT_MSG_EQ(resource.slPsschSymLength,
                              hasPsfch ? lengthWithPsfch : lengthWithoutPsfch,
                              "PSSCH length for an offset of " << offset << " slots");
        // PSSCH is followed by the gap before PSFCH, or by the guard symbol
        NS_TEST_EXPECT_MSG_EQ(pool->GetPsschSymStart(0, 0) + resource.slPsschSymLength,
                              hasPsfch ? pool->GetPsfchSymStart(0) - 2
                                       : pool->GetPsfchSymStart(0) + 1,
                              "First symbol after PSSCH");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.whole-slot-exclusion: the candidates marked as being in a busy
 * slot are removed only if the WholeSlotExclusion attribute is true
 */
class SlVerSchedWholeSlotExclusionTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedWholeSlotExclusionTest()
        : SlVerSchedulerTestCase("SL_VER.sched.whole-slot-exclusion")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSchedWholeSlotExclusionTest::DoRun()
{
    const SlVerSlotStarts busy{{1010, 1}, {1010, 2}};
    SlVerSchedulerScenario scenario;
    auto candidates = scenario.Candidates(1002, 1047);
    for (auto& candidate : candidates)
    {
        candidate.SetSlotBusy(
            busy.contains(std::make_pair(candidate.sfn.Normalize(), candidate.slSubchannelStart)));
    }
    const auto all = SlotStartsOf(candidates);

    NS_TEST_ASSERT_MSG_EQ((SlotStartsOf(scenario.Filter(candidates, Seconds(0), 0)) == all),
                          true,
                          "Case A: no candidate should be removed");

    scenario.SetWholeSlotExclusion(true);
    SlVerSlotStarts expected;
    std::set_difference(all.begin(),
                        all.end(),
                        busy.begin(),
                        busy.end(),
                        std::inserter(expected, expected.end()));
    NS_TEST_ASSERT_MSG_EQ((SlotStartsOf(scenario.Filter(candidates, Seconds(0), 0)) == expected),
                          true,
                          "Case B: only the marked candidates should be removed");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.blind-retx: blind retransmissions select at random as many
 * resources as allowed, in distinct slots
 */
class SlVerSchedBlindRetxTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedBlindRetxTest()
        : SlVerSchedulerTestCase("SL_VER.sched.blind-retx")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSchedBlindRetxTest::DoRun()
{
    constexpr uint8_t NUM_TX = 3;
    const Time noRri = Seconds(0);

    // Case A: more distinct slots than transmissions
    {
        SlVerSchedulerScenario scenario;
        auto candidates = scenario.Candidates(1002, 1011);
        std::list<SlResourceInfo> selected;
        for (uint32_t trial = 0; trial < 1000; trial++)
        {
            selected = scenario.SelectBlind(candidates, NUM_TX);
            NS_TEST_ASSERT_MSG_EQ(selected.size(), NUM_TX, "Case A: number of resources");
            auto slots = SlotsOf(selected);
            NS_TEST_ASSERT_MSG_EQ(
                std::adjacent_find(slots.begin(),
                                   slots.end(),
                                   [](uint64_t a, uint64_t b) { return a >= b; }) == slots.end(),
                true,
                "Case A: slots must be distinct and sorted");
        }
        auto os = OpenFile("SL_VER.sched.blind-retx.a", ".dat");
        scenario.WriteTrace(os,
                            "SL_VER.sched.blind-retx.a",
                            20,
                            candidates,
                            candidates,
                            selected,
                            noRri,
                            0,
                            true);
    }

    // Case B: fewer distinct slots than transmissions, with both more resources
    // than transmissions (three subchannels) and fewer (one subchannel)
    {
        SlVerSchedulerScenario scenario;
        auto candidates = scenario.Candidates(1002, 1003);
        const std::vector<uint64_t> bothSlots{1002, 1003};
        std::list<SlResourceInfo> selected;
        for (uint32_t trial = 0; trial < 1000; trial++)
        {
            selected = scenario.SelectBlind(candidates, NUM_TX);
            NS_TEST_ASSERT_MSG_EQ((SlotsOf(selected) == bothSlots),
                                  true,
                                  "Case B: must select both slots (three subchannels)");
        }
        NS_TEST_ASSERT_MSG_EQ(
            (SlotsOf(scenario.SelectBlind(scenario.CandidatesAt(bothSlots), NUM_TX)) == bothSlots),
            true,
            "Case B: must select both slots (one subchannel)");
        auto os = OpenFile("SL_VER.sched.blind-retx.b", ".dat");
        scenario.WriteTrace(os,
                            "SL_VER.sched.blind-retx.b",
                            20,
                            candidates,
                            candidates,
                            selected,
                            noRri,
                            0,
                            true);
    }

    // Case C: uniform selection of a single transmission.  The list returned for
    // several transmissions is sorted, so its first resource is not uniform.
    {
        constexpr uint32_t TRIALS = 10000;
        SlVerSchedulerScenario scenario;
        std::vector<uint64_t> slots;
        for (uint64_t slot = 1002; slot < 1012; slot++)
        {
            slots.push_back(slot);
        }
        auto candidates = scenario.CandidatesAt(slots);
        std::map<uint64_t, uint32_t> counts;
        for (uint32_t trial = 0; trial < TRIALS; trial++)
        {
            counts[scenario.SelectBlind(candidates, 1).front().sfn.Normalize()]++;
        }
        auto os = OpenFile("SL_VER.sched.blind-retx.c", ".csv");
        os << "Slot,Trials that select it,Ratio\n";
        for (const auto slot : slots)
        {
            const double ratio = static_cast<double>(counts[slot]) / TRIALS;
            os << slot << "," << counts[slot] << "," << ratio << "\n";
            NS_TEST_ASSERT_MSG_EQ_TOL(ratio, 0.1, 0.012, "Case C: ratio of slot " << slot);
        }
    }
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.harq-gap: with PSFCH, any two selected resources are
 * separated by the minimum time gap
 */
class SlVerSchedHarqGapTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedHarqGapTest()
        : SlVerSchedulerTestCase("SL_VER.sched.harq-gap")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSchedHarqGapTest::DoRun()
{
    constexpr uint8_t NUM_TX = 3;
    constexpr uint16_t T2 = 33;

    SlVerPoolConfig config;
    config.psfchPeriod = 4;
    config.minTimeGapPsfch = 3;
    SlVerSchedulerScenario scenario(config);

    // With every slot in the pool, the model places PSFCH in the slots with
    // slot % 4 == 3.  The gap runs to the first of them at least 3 slots later,
    // plus the 2 slots of MinTimeGapProcessing.
    const auto earliestRetx = [](uint64_t slot) {
        uint64_t psfchSlot = slot + 3;
        while (psfchSlot % 4 != 3)
        {
            psfchSlot++;
        }
        return psfchSlot + 2;
    };

    // Case A: every pair of the selected resources satisfies the gap
    auto candidates = scenario.Candidates(1002, 1000 + T2);
    std::list<SlResourceInfo> selected;
    std::list<SlResourceInfo> traced;
    for (uint32_t trial = 0; trial < 1000; trial++)
    {
        selected = scenario.SelectConstrained(candidates, true, NUM_TX);
        NS_TEST_ASSERT_MSG_GT(selected.size(), 0, "Case A: at least one resource");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(selected.size(), NUM_TX, "Case A: at most numTx resources");
        const auto slots = SlotsOf(selected);
        for (size_t i = 0; i < slots.size(); i++)
        {
            for (size_t j = i + 1; j < slots.size(); j++)
            {
                NS_TEST_ASSERT_MSG_GT_OR_EQ(slots[j],
                                            earliestRetx(slots[i]),
                                            "Case A: gap between " << slots[i] << " and "
                                                                   << slots[j]);
            }
        }
        if (selected.size() == NUM_TX)
        {
            traced = selected;
        }
    }
    NS_TEST_ASSERT_MSG_EQ(traced.size(), NUM_TX, "Case A: numTx resources must be reachable");
    auto os = OpenFile("SL_VER.sched.harq-gap.a", ".dat");
    scenario.WriteTrace(os,
                        "SL_VER.sched.harq-gap.a",
                        T2,
                        candidates,
                        candidates,
                        traced,
                        Seconds(0),
                        0,
                        true);

    for (uint32_t trial = 0; trial < 100; trial++)
    {
        // Case B: HARQ disabled
        NS_TEST_ASSERT_MSG_EQ(scenario.SelectConstrained(candidates, false, NUM_TX).size(),
                              1,
                              "Case B: exactly one resource without HARQ");
        // Case C: the two slots are exactly at the minimum gap
        NS_TEST_ASSERT_MSG_EQ(
            scenario.SelectConstrained(scenario.CandidatesAt({1002, 1009}), true, NUM_TX).size(),
            2,
            "Case C: both resources must be selected");
        // Case D: the two slots are one slot below the minimum gap
        NS_TEST_ASSERT_MSG_EQ(
            scenario.SelectConstrained(scenario.CandidatesAt({1002, 1008}), true, NUM_TX).size(),
            1,
            "Case D: only one resource can be selected");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.reservation-window: the selected resources can be indicated
 * by a prior SCI: each one is within 31 slots of the pool of the preceding one
 */
class SlVerSchedReservationWindowTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedReservationWindowTest()
        : SlVerSchedulerTestCase("SL_VER.sched.reservation-window")
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Create the pool configuration of a selection function: PSFCH is
     * disabled for blind retransmissions, and otherwise configured with a small
     * gap, so that the reservation window is what limits the selection
     * @param blind Whether the blind selection is used
     * @return The configuration
     */
    static SlVerPoolConfig PoolConfig(bool blind);

    /**
     * @brief Call one of the selection functions
     * @param scenario The scenario
     * @param blind Whether the blind selection is used
     * @param candidates The candidate resources
     * @return The selected resources, for up to three transmissions
     */
    static std::list<SlResourceInfo> Select(SlVerSchedulerScenario& scenario,
                                            bool blind,
                                            const std::list<SlResourceInfo>& candidates);

    /**
     * @brief Check the condition of the reservation window
     * @param selected The selected resources
     * @param slotsPerPoolSlot Physical slots per slot of the pool, which must be constant
     * @param label Label of the sub-case, for the failure messages
     */
    void CheckWindow(const std::list<SlResourceInfo>& selected,
                     uint64_t slotsPerPoolSlot,
                     const std::string& label);

    /// Case A: a selection window wider than the reservation window
    void RunCaseA();
    /// Case B: the distance is counted in slots of the pool
    void RunCaseB();
    /// Case C: only the distance to the preceding resource limits the selection
    void RunCaseC();
};

SlVerPoolConfig
SlVerSchedReservationWindowTest::PoolConfig(bool blind)
{
    SlVerPoolConfig config;
    config.psfchPeriod = blind ? 0 : 1;
    config.minTimeGapPsfch = 2;
    return config;
}

std::list<SlResourceInfo>
SlVerSchedReservationWindowTest::Select(SlVerSchedulerScenario& scenario,
                                        bool blind,
                                        const std::list<SlResourceInfo>& candidates)
{
    return blind ? scenario.SelectBlind(candidates, 3)
                 : scenario.SelectConstrained(candidates, true, 3);
}

void
SlVerSchedReservationWindowTest::CheckWindow(const std::list<SlResourceInfo>& selected,
                                             uint64_t slotsPerPoolSlot,
                                             const std::string& label)
{
    const auto slots = SlotsOf(selected);
    for (size_t i = 1; i < slots.size(); i++)
    {
        NS_TEST_ASSERT_MSG_LT_OR_EQ((slots[i] - slots[i - 1]) / slotsPerPoolSlot,
                                    31,
                                    label << ": distance to the preceding resource");
    }
}

void
SlVerSchedReservationWindowTest::RunCaseA()
{
    constexpr uint16_t T2 = 40;
    for (const bool blind : {true, false})
    {
        SlVerSchedulerScenario scenario(PoolConfig(blind));
        auto candidates = scenario.Candidates(1002, 1000 + T2);
        std::list<SlResourceInfo> traced;
        for (uint32_t trial = 0; trial < 1000; trial++)
        {
            auto selected = Select(scenario, blind, candidates);
            NS_TEST_ASSERT_MSG_GT(selected.size(), 0, "Case A: at least one resource");
            CheckWindow(selected, 1, "Case A");
            if (selected.size() == 3)
            {
                traced = selected;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(traced.size(), 3, "Case A: three resources must be reachable");
        if (!blind)
        {
            auto os = OpenFile("SL_VER.sched.reservation-window.a", ".dat");
            scenario.WriteTrace(os,
                                "SL_VER.sched.reservation-window.a",
                                T2,
                                candidates,
                                candidates,
                                traced,
                                Seconds(0),
                                0,
                                true);
        }
    }
}

void
SlVerSchedReservationWindowTest::RunCaseB()
{
    for (const bool blind : {true, false})
    {
        auto config = PoolConfig(blind);
        config.bitmap = {1, 0, 1, 0, 1, 0, 1, 0, 1, 0};
        SlVerSchedulerScenario scenario(config);
        const std::vector<uint64_t> inside{1002, 1064};
        auto insideCandidates = scenario.CandidatesAt(inside);
        auto outsideCandidates = scenario.CandidatesAt({1002, 1066});
        std::list<SlResourceInfo> selected;
        for (uint32_t trial = 0; trial < 100; trial++)
        {
            selected = Select(scenario, blind, insideCandidates);
            NS_TEST_ASSERT_MSG_EQ((SlotsOf(selected) == inside),
                                  true,
                                  "Case B: 31 slots of the pool must be accepted");
            NS_TEST_ASSERT_MSG_EQ(Select(scenario, blind, outsideCandidates).size(),
                                  1,
                                  "Case B: 32 slots of the pool must be rejected");
        }
        if (!blind)
        {
            auto os = OpenFile("SL_VER.sched.reservation-window.b", ".dat");
            scenario.WriteTrace(os,
                                "SL_VER.sched.reservation-window.b",
                                64,
                                insideCandidates,
                                insideCandidates,
                                selected,
                                Seconds(0),
                                0,
                                true);
        }
    }
}

void
SlVerSchedReservationWindowTest::RunCaseC()
{
    const std::vector<uint64_t> chain{1002, 1030, 1058};
    for (const bool blind : {true, false})
    {
        // Each resource is 28 slots after the preceding one, so the chain can be
        // selected whatever sl-MaxNumPerReserve is, although it spans 56 slots.
        // It is not selected if the outer two resources are drawn first, because
        // they are too far apart without the middle one.
        for (const uint16_t maxPerSci : {2, 3})
        {
            auto config = PoolConfig(blind);
            config.maxNumPerReserve = maxPerSci;
            SlVerSchedulerScenario scenario(config);
            auto candidates = scenario.CandidatesAt(chain);
            std::list<SlResourceInfo> traced;
            for (uint32_t trial = 0; trial < 100; trial++)
            {
                auto selected = Select(scenario, blind, candidates);
                NS_TEST_ASSERT_MSG_GT_OR_EQ(selected.size(),
                                            2,
                                            "Case C: the chain must select at least two "
                                            "resources");
                CheckWindow(selected, 1, "Case C");
                if (selected.size() == 3)
                {
                    traced = selected;
                }
            }
            NS_TEST_ASSERT_MSG_EQ((SlotsOf(traced) == chain),
                                  true,
                                  "Case C: the chain must be selectable with M = " << maxPerSci);
            if (!blind && maxPerSci == 3)
            {
                auto os = OpenFile("SL_VER.sched.reservation-window.c", ".dat");
                scenario.WriteTrace(os,
                                    "SL_VER.sched.reservation-window.c",
                                    58,
                                    candidates,
                                    candidates,
                                    traced,
                                    Seconds(0),
                                    0,
                                    true);
            }
        }

        // The third resource is 35 slots after the second
        for (const uint16_t maxPerSci : {2, 3})
        {
            auto config = PoolConfig(blind);
            config.maxNumPerReserve = maxPerSci;
            SlVerSchedulerScenario scenario(config);
            auto candidates = scenario.CandidatesAt({1002, 1030, 1065});
            for (uint32_t trial = 0; trial < 100; trial++)
            {
                auto selected = Select(scenario, blind, candidates);
                NS_TEST_ASSERT_MSG_GT(selected.size(), 0, "Case C: at least one resource");
                NS_TEST_ASSERT_MSG_LT_OR_EQ(selected.size(),
                                            2,
                                            "Case C: the third resource is too far from the "
                                            "second");
                CheckWindow(selected, 1, "Case C");
            }
        }
    }
}

void
SlVerSchedReservationWindowTest::DoRun()
{
    RunCaseA();
    RunCaseB();
    RunCaseC();
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.sci-indication: every transmission of a grant carries an
 * SCI format 1-A, which indicates its own resource and the following resources,
 * up to sl-MaxNumPerReserve in all, that are within 31 slots of the pool
 */
class SlVerSchedSciIndicationTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedSciIndicationTest()
        : SlVerSchedulerTestCase("SL_VER.sched.sci-indication")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSchedSciIndicationTest::DoRun()
{
    struct SciIndicationCase
    {
        std::string label;                 //!< Label of the case
        uint16_t maxPerSci;                //!< sl-MaxNumPerReserve
        std::vector<uint64_t> slots;       //!< Slots of the resources
        std::vector<uint8_t> numIndicated; //!< Expected number of indicated resources
    };

    const std::vector<SciIndicationCase> cases{
        {"A", 3, {1002, 1010, 1020}, {3, 2, 1}},
        {"B", 3, {1002, 1030, 1058}, {2, 2, 1}},
        {"C", 2, {1002, 1010, 1020}, {2, 2, 1}},
    };

    auto os = OpenFile("SL_VER.sched.sci-indication", ".csv");
    os << "Case,sl-MaxNumPerReserve,Slot,Resources indicated,Expected\n";
    for (const auto& c : cases)
    {
        SlVerPoolConfig config;
        config.maxNumPerReserve = c.maxPerSci;
        SlVerSchedulerScenario scenario(config);
        // With as many candidates as transmissions, the blind selection takes
        // all of them, so the allocation is deterministic
        auto allocations = scenario.Allocate(scenario.CandidatesAt(c.slots), c.slots.size());
        NS_TEST_ASSERT_MSG_EQ(allocations.size(),
                              c.slots.size(),
                              "Case " << c.label << ": every candidate must be selected");
        std::size_t i = 0;
        for (const auto& alloc : allocations)
        {
            os << c.label << "," << c.maxPerSci << "," << alloc.sfn.Normalize() << ","
               << +alloc.slotNumInd << "," << +c.numIndicated[i] << "\n";
            NS_TEST_ASSERT_MSG_EQ(alloc.sfn.Normalize(),
                                  c.slots[i],
                                  "Case " << c.label << ": slot of resource " << i);
            NS_TEST_ASSERT_MSG_EQ(+alloc.slotNumInd,
                                  +c.numIndicated[i],
                                  "Case " << c.label << ": resources indicated by the SCI "
                                          << "of the resource in slot " << c.slots[i]);
            i++;
        }
    }
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.sched.sps-period-limit: a period is not added to an SPS grant
 * beyond C_resel, or if it would overlap an own grant
 */
class SlVerSchedSpsPeriodLimitTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSchedSpsPeriodLimitTest()
        : SlVerSchedulerTestCase("SL_VER.sched.sps-period-limit")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSchedSpsPeriodLimitTest::DoRun()
{
    const uint64_t skipped = SlVerSchedulerScenario::N + 10;
    const uint64_t nextPeriod = skipped + 100;
    const Time rri = MilliSeconds(100);
    {
        // A counter of 5 periods and 45 added periods use all of C_resel = 50
        SlVerSchedulerScenario scenario;
        NS_TEST_EXPECT_MSG_EQ(scenario.TryAddSpsPeriod(50, 45, skipped, rri),
                              false,
                              "Case A: the period exceeds C_resel");
    }
    {
        SlVerSchedulerScenario scenario;
        scenario.AddPublished(nextPeriod, 0, 1);
        NS_TEST_EXPECT_MSG_EQ(scenario.TryAddSpsPeriod(50, 0, skipped, rri),
                              false,
                              "Case B: the period overlaps a published grant");
    }
    {
        SlVerSchedulerScenario scenario;
        scenario.AddUnpublished(1, {{nextPeriod, 0, 1}});
        NS_TEST_EXPECT_MSG_EQ(scenario.TryAddSpsPeriod(50, 0, skipped, rri),
                              false,
                              "Case C: the period overlaps an unpublished grant");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief A full-stack network of co-located UEs, for the system-level tests
 *
 * Numerology 0 is used, so that a slot lasts 1 ms, and each subchannel has 10 RBs.
 * PSFCH is not configured, the probability of keeping resources is 0, and the MCS
 * is fixed.  The UE with index i has the address 7.0.0.(i + 1) and the destination
 * L2 ID i + 1.
 */
class SlVerSystemScenario
{
  public:
    /// Configuration of the network
    struct Config
    {
        uint32_t ues{2};                                  //!< Number of UEs
        bool sensing{false};                              //!< EnableSensing attribute
        double bandwidthHz{10e6};                         //!< Bandwidth, which sets the subchannels
        uint16_t t2{33};                                  //!< T2 (slots)
        std::list<uint16_t> reservePeriodsMs{0, 20, 100}; //!< sl-ResourceReservePeriodList
    };

    /// A flow of packets of 100 bytes
    struct Flow
    {
        uint32_t src;      //!< Index of the sender
        uint32_t dst;      //!< Index of the receiver
        bool dynamic;      //!< Whether the flow uses dynamic grants
        bool blindRetx;    //!< Whether the flow uses blind retransmissions
        Time rri;          //!< The resource reservation interval
        Time interval;     //!< Interval between packets while the flow is on
        Time start;        //!< Start time of the flow
        double onSeconds;  //!< Duration of the on periods (s); 0 if the flow is always on
        double offSeconds; //!< Duration of the off periods (s)
    };

    /**
     * @brief Constructor
     * @param config Configuration of the network
     */
    explicit SlVerSystemScenario(const Config& config);

    /**
     * @brief Add a flow
     * @param flow The flow
     */
    void AddFlow(const Flow& flow);

    /**
     * @brief Return the scheduler of a UE
     * @param ue Index of the UE
     * @return The scheduler
     */
    Ptr<NrSlUeMacSchedulerDefault> GetScheduler(uint32_t ue) const;

    /**
     * @brief Run the simulation and destroy the simulator
     * @param stop The stop time
     */
    void Run(Time stop);

  private:
    Ptr<NrSlHelper> m_helper;     //!< The sidelink helper
    NodeContainer m_nodes;        //!< The nodes
    NetDeviceContainer m_devices; //!< The devices
    uint16_t m_nextPort{8000};    //!< UDP port of the next flow
};

SlVerSystemScenario::SlVerSystemScenario(const Config& config)
{
    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto loss = CreateObject<FriisPropagationLossModel>();
    loss->SetAttribute("Frequency", DoubleValue(793e6));
    channel->AddPropagationLossModel(loss);

    m_nodes.Create(config.ues);
    for (uint32_t i = 0; i < config.ues; i++)
    {
        auto mobility = CreateObject<ConstantPositionMobilityModel>();
        mobility->SetPosition(Vector(0, 10.0 * i, 0));
        m_nodes.Get(i)->AggregateObject(mobility);
    }

    m_helper = CreateObject<NrSlHelper>();
    m_helper->SetPc5PhyAttribute("TxPower", DoubleValue(23));
    m_helper->SetPc5MacAttribute("EnableSensing", BooleanValue(config.sensing));
    m_helper->SetPc5MacAttribute("T1", UintegerValue(2));
    m_helper->SetPc5MacAttribute("T2", UintegerValue(config.t2));
    m_helper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    m_helper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(14));
    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("ResourceReservePeriodList",
                              AttributeContainerValue<UintegerValue>(config.reservePeriodsMs));
    m_devices =
        m_helper->InstallPc5UeDevice(m_nodes, channel, 793e6, config.bandwidthHz, slPreconfig);

    InternetStackHelper internet;
    internet.Install(m_nodes);
    Ipv4AddressHelper addresses;
    addresses.SetBase("7.0.0.0", "255.0.0.0");
    addresses.Assign(m_devices);
    m_helper->AssignStreams(m_devices, 1000);
    internet.AssignStreams(m_nodes, 2000);
}

void
SlVerSystemScenario::AddFlow(const Flow& flow)
{
    constexpr uint32_t PACKET_SIZE = 100;
    const uint16_t port = m_nextPort++;
    const Ipv4Address destination(Ipv4Address("7.0.0.0").Get() + flow.dst + 1);

    SidelinkInfo info;
    info.m_harqEnabled = flow.blindRetx;
    info.m_pdb = flow.rri;
    info.m_dynamic = flow.dynamic;
    info.m_dstL2Id = flow.dst + 1;
    info.m_castType = SidelinkInfo::CastType::Unicast;
    info.m_priority = 1;
    info.m_rri = flow.rri;
    m_helper->ActivateNrSlBearer(
        Seconds(1),
        NetDeviceContainer(m_devices.Get(flow.src)),
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, port, info));
    m_helper->ActivateNrSlBearer(
        Seconds(1),
        NetDeviceContainer(m_devices.Get(flow.dst)),
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, port, info));

    OnOffHelper client("ns3::UdpSocketFactory", InetSocketAddress(destination, port));
    client.SetConstantRate(
        DataRate(static_cast<uint64_t>(PACKET_SIZE * 8 / flow.interval.GetSeconds())),
        PACKET_SIZE);
    if (flow.onSeconds > 0)
    {
        client.SetAttribute("OnTime",
                            StringValue("ns3::ConstantRandomVariable[Constant=" +
                                        std::to_string(flow.onSeconds) + "]"));
        client.SetAttribute("OffTime",
                            StringValue("ns3::ConstantRandomVariable[Constant=" +
                                        std::to_string(flow.offSeconds) + "]"));
    }
    client.Install(m_nodes.Get(flow.src)).Start(flow.start);
    PacketSinkHelper sink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), port));
    sink.Install(m_nodes.Get(flow.dst)).Start(flow.start);
}

Ptr<NrSlUeMacSchedulerDefault>
SlVerSystemScenario::GetScheduler(uint32_t ue) const
{
    return NrSlHelper::GetSlScheduler(m_devices.Get(ue))->GetObject<NrSlUeMacSchedulerDefault>();
}

void
SlVerSystemScenario::Run(Time stop)
{
    Simulator::Stop(stop);
    Simulator::Run();
    Simulator::Destroy();
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.system.no-own-overlap: no resource of a new grant overlaps an own
 * grant, and no published resources of a UE overlap
 */
class SlVerSystemNoOwnOverlapTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSystemNoOwnOverlapTest()
        : SlVerSchedulerTestCase("SL_VER.system.no-own-overlap")
    {
    }

  private:
    void DoRun() override;
};

void
SlVerSystemNoOwnOverlapTest::DoRun()
{
    SlVerSystemScenario::Config config;
    config.ues = 3;
    SlVerSystemScenario scenario(config);
    const Time rri = MilliSeconds(20);
    scenario.AddFlow({0, 1, false, true, rri, rri, Seconds(2), 1.5, 0.3});
    scenario.AddFlow({0, 2, true, true, rri, MilliSeconds(11), Seconds(2), 0, 0});

    const auto overlap = [](const SlGrantResource& a, const SlGrantResource& b) {
        return a.sfn == b.sfn;
    };

    uint32_t reports = 0;
    uint32_t reportsWithRemoval = 0;
    uint32_t reportsWithAddedPeriods = 0;
    uint32_t reportOverlaps = 0;
    uint32_t published = 0;
    uint32_t publishedOverlaps = 0;
    std::map<uint64_t, std::vector<SlGrantResource>> onAir;

    auto scheduler = scenario.GetScheduler(0);
    scheduler->TraceConnectWithoutContext(
        "SchedulingReport",
        Callback<void, const NrSlUeMacSchedulerDefault::SchedulingReport&>(
            [&](const NrSlUeMacSchedulerDefault::SchedulingReport& report) {
                reports++;
                reportsWithRemoval +=
                    report.m_filteredCandidates.size() < report.m_candidates.size() ? 1 : 0;
                bool added = false;
                for (const auto& [dst, grants] : report.m_unpublishedGrants)
                {
                    for (const auto& grant : grants)
                    {
                        added = added || grant.addedPeriods > 0;
                    }
                }
                reportsWithAddedPeriods += added ? 1 : 0;
                for (const auto& resource : report.m_grant.slotAllocations)
                {
                    for (const auto& other : report.m_publishedGrants)
                    {
                        reportOverlaps += overlap(resource, other) ? 1 : 0;
                    }
                    for (const auto& [dst, grants] : report.m_unpublishedGrants)
                    {
                        for (const auto& grant : grants)
                        {
                            for (const auto& other : grant.slotAllocations)
                            {
                                reportOverlaps += overlap(resource, other) ? 1 : 0;
                            }
                        }
                    }
                }
            }));
    scheduler->TraceConnectWithoutContext("GrantPublished",
                                          Callback<void, const NrSlUeMac::NrSlGrant&, uint16_t>(
                                              [&](const NrSlUeMac::NrSlGrant& grant, uint16_t) {
                                                  for (const auto& resource : grant.slotAllocations)
                                                  {
                                                      auto& inSlot =
                                                          onAir[resource.sfn.Normalize()];
                                                      for (const auto& other : inSlot)
                                                      {
                                                          publishedOverlaps +=
                                                              overlap(resource, other) ? 1 : 0;
                                                      }
                                                      inSlot.push_back(resource);
                                                      published++;
                                                  }
                                              }));

    scenario.Run(Seconds(12));

    auto os = OpenFile("SL_VER.system.no-own-overlap", ".csv");
    os << "New grants,New grants with removed candidates,"
          "New grants while a period was added,Overlaps with new grants,Published resources,"
          "Overlaps of published resources\n";
    os << reports << "," << reportsWithRemoval << "," << reportsWithAddedPeriods << ","
       << reportOverlaps << "," << published << "," << publishedOverlaps << "\n";
    NS_TEST_EXPECT_MSG_EQ(reportOverlaps, 0, "A new grant overlaps an own grant");
    NS_TEST_EXPECT_MSG_EQ(publishedOverlaps, 0, "Published resources overlap");
    NS_TEST_EXPECT_MSG_GT(reports, 100, "Too few grants");
    NS_TEST_EXPECT_MSG_GT(reportsWithRemoval, 100, "The filter was not exercised");
    NS_TEST_EXPECT_MSG_GT(reportsWithAddedPeriods, 0, "No period was added");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.system.sps-separation: with sensing, the SPS grants of two UEs use
 * different resources, and they often overlap without sensing
 */
class SlVerSystemSpsSeparationTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSystemSpsSeparationTest()
        : SlVerSchedulerTestCase("SL_VER.system.sps-separation")
    {
    }

  private:
    /// Slots used by the two UEs after the first reselection cycle
    struct Result
    {
        size_t slotsA;  //!< Slots of the first UE
        size_t slotsB;  //!< Slots of the second UE
        size_t overlap; //!< Slots used by both UEs

        /**
         * @brief Return the fraction of the transmissions that overlap
         * @return The fraction
         */
        double Fraction() const
        {
            return 2.0 * overlap / (slotsA + slotsB);
        }
    };

    void DoRun() override;
    /**
     * @brief Run one trial
     * @param sensing Whether sensing is enabled
     * @return The slots used by the two UEs
     */
    Result RunTrial(bool sensing);
};

SlVerSystemSpsSeparationTest::Result
SlVerSystemSpsSeparationTest::RunTrial(bool sensing)
{
    SlVerSystemScenario::Config config;
    config.sensing = sensing;
    // One subchannel, so that UEs in the same slot use the same resource
    config.bandwidthHz = 2e6;
    config.t2 = 6;
    config.reservePeriodsMs = {0, 100};
    SlVerSystemScenario scenario(config);
    const Time rri = MilliSeconds(100);
    // The same start time aligns the selection windows of the two UEs
    scenario.AddFlow({0, 1, false, false, rri, rri, Seconds(2), 0, 0});
    scenario.AddFlow({1, 0, false, false, rri, rri, Seconds(2), 0, 0});

    std::array<std::set<uint64_t>, 2> slots;
    uint32_t subchannelErrors = 0;
    for (uint32_t ue = 0; ue < 2; ue++)
    {
        auto scheduler = scenario.GetScheduler(ue);
        scheduler->TraceConnectWithoutContext(
            "SchedulingReport",
            Callback<void, const NrSlUeMacSchedulerDefault::SchedulingReport&>(
                [&subchannelErrors](const NrSlUeMacSchedulerDefault::SchedulingReport& report) {
                    subchannelErrors += report.m_subchannels != 1 ? 1 : 0;
                }));
        scheduler->TraceConnectWithoutContext(
            "GrantPublished",
            Callback<void, const NrSlUeMac::NrSlGrant&, uint16_t>(
                [&slots, ue](const NrSlUeMac::NrSlGrant& grant, uint16_t) {
                    // The first cycle lasts at most 15 periods, or 1.5 s
                    if (Simulator::Now() >= Seconds(4))
                    {
                        for (const auto& resource : grant.slotAllocations)
                        {
                            slots[ue].insert(resource.sfn.Normalize());
                        }
                    }
                }));
    }
    scenario.Run(Seconds(62));

    NS_TEST_EXPECT_MSG_EQ(subchannelErrors, 0, "The pool should have one subchannel");
    std::vector<uint64_t> common;
    std::set_intersection(slots[0].begin(),
                          slots[0].end(),
                          slots[1].begin(),
                          slots[1].end(),
                          std::back_inserter(common));
    return {slots[0].size(), slots[1].size(), common.size()};
}

void
SlVerSystemSpsSeparationTest::DoRun()
{
    const auto none = RunTrial(false);
    const auto sensed = RunTrial(true);
    auto os = OpenFile("SL_VER.system.sps-separation", ".csv");
    os << "Sensing,Slots of UE 0,Slots of UE 1,Slots used by both,Fraction of overlap\n";
    os << "false," << none.slotsA << "," << none.slotsB << "," << none.overlap << ","
       << none.Fraction() << "\n";
    os << "true," << sensed.slotsA << "," << sensed.slotsB << "," << sensed.overlap << ","
       << sensed.Fraction() << "\n";
    NS_TEST_EXPECT_MSG_GT(none.slotsA, 100, "Too few transmissions without sensing");
    NS_TEST_EXPECT_MSG_GT(sensed.slotsA, 100, "Too few transmissions with sensing");
    NS_TEST_EXPECT_MSG_GT(none.Fraction(), 0.10, "The baseline should overlap");
    NS_TEST_EXPECT_MSG_LT(sensed.Fraction(), 0.05, "Sensing should separate the UEs");
}

/**
 * @ingroup nr-test
 *
 * @brief SL_VER.system.counter-decrement: the reselection counter of an SPS grant
 * decrements only in periods with data, and an unused grant ends after one second
 */
class SlVerSystemCounterDecrementTest : public SlVerSchedulerTestCase
{
  public:
    SlVerSystemCounterDecrementTest()
        : SlVerSchedulerTestCase("SL_VER.system.counter-decrement")
    {
    }

  private:
    /// Reselection cycle of a grant
    struct Cycle
    {
        uint8_t created{0};     //!< Counter at the creation of the grant
        uint8_t lastCounter{0}; //!< Counter at the last publication
        uint32_t published{0};  //!< Number of periods published
        uint32_t wrongSteps{0}; //!< Publications where the counter did not fall by 1
        uint32_t gaps{0};       //!< Gaps between consecutive published periods
        uint64_t lastSlot{0};   //!< New-data slot of the last publication
        Time lastPublication;   //!< Time of the last publication
        Time end{Seconds(-1)};  //!< Time at which the grant ended, if it did
    };

    void DoRun() override;
    /**
     * @brief Run one sub-case
     * @param os The stream of the table
     * @param label Label of the sub-case
     * @param offSeconds Duration of the off periods of the traffic (s)
     * @param longGaps Whether the gaps are longer than one second
     */
    void RunCase(std::ostream& os, const std::string& label, double offSeconds, bool longGaps);
    /**
     * @brief Record the publication of a period
     * @param grant The published grant
     */
    void NotifyPublished(const NrSlUeMac::NrSlGrant& grant);
    /// Record the grants that ended, every millisecond
    void Poll();

    /// HARQ ID and allocation time, which identify a cycle
    using CycleKey = std::pair<uint8_t, int64_t>;

    Ptr<NrSlUeMacSchedulerDefault> m_scheduler; //!< Scheduler of the sender
    std::map<CycleKey, Cycle> m_cycles;         //!< The cycles
};

void
SlVerSystemCounterDecrementTest::NotifyPublished(const NrSlUeMac::NrSlGrant& grant)
{
    // This trace source fires before the counter of the period is decremented
    const auto unpublished = m_scheduler->GetUnpublishedGrants();
    const auto first = grant.slotAllocations.begin();
    const auto grants = unpublished.find(first->dstL2Id);
    if (grants == unpublished.end())
    {
        return;
    }
    for (const auto& live : grants->second)
    {
        if (live.harqId != grant.harqId)
        {
            continue;
        }
        auto& cycle = m_cycles[{live.harqId, live.allocationTime.GetTimeStep()}];
        const uint64_t slot = first->sfn.Normalize();
        if (cycle.published > 0)
        {
            cycle.wrongSteps += live.slResoReselCounter + 1 != cycle.lastCounter ? 1 : 0;
            cycle.gaps += slot - cycle.lastSlot > 100 ? 1 : 0;
        }
        cycle.lastCounter = live.slResoReselCounter;
        cycle.lastSlot = slot;
        cycle.lastPublication = Simulator::Now();
        cycle.published++;
    }
}

void
SlVerSystemCounterDecrementTest::Poll()
{
    std::set<CycleKey> live;
    for (const auto& [dst, grants] : m_scheduler->GetUnpublishedGrants())
    {
        for (const auto& grant : grants)
        {
            live.emplace(grant.harqId, grant.allocationTime.GetTimeStep());
        }
    }
    for (auto& [key, cycle] : m_cycles)
    {
        if (cycle.published > 0 && cycle.end.IsNegative() && live.count(key) == 0)
        {
            cycle.end = Simulator::Now();
        }
    }
    Simulator::Schedule(MilliSeconds(1), &SlVerSystemCounterDecrementTest::Poll, this);
}

void
SlVerSystemCounterDecrementTest::RunCase(std::ostream& os,
                                         const std::string& label,
                                         double offSeconds,
                                         bool longGaps)
{
    m_cycles.clear();
    SlVerSystemScenario scenario(SlVerSystemScenario::Config{});
    const Time rri = MilliSeconds(100);
    // At most 4 packets in an on period, below the smallest counter of 5
    scenario.AddFlow({0, 1, false, false, rri, rri, Seconds(2), 0.35, offSeconds});

    m_scheduler = scenario.GetScheduler(0);
    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        Callback<void, const NrSlUeMacScheduler::GrantInfo&, uint16_t>(
            [this](const NrSlUeMacScheduler::GrantInfo& grant, uint16_t) {
                m_cycles[{grant.harqId, grant.allocationTime.GetTimeStep()}].created =
                    grant.slResoReselCounter;
            }));
    m_scheduler->TraceConnectWithoutContext(
        "GrantPublished",
        Callback<void, const NrSlUeMac::NrSlGrant&, uint16_t>(
            [this](const NrSlUeMac::NrSlGrant& grant, uint16_t) { NotifyPublished(grant); }));
    Simulator::Schedule(MilliSeconds(1), &SlVerSystemCounterDecrementTest::Poll, this);

    scenario.Run(Seconds(22));
    m_scheduler = nullptr;

    uint32_t finished = 0;
    uint32_t published = 0;
    uint32_t wrongSteps = 0;
    uint32_t gaps = 0;
    Time shortestIdle = Seconds(1000);
    Time longestIdle;
    for (const auto& [key, cycle] : m_cycles)
    {
        published += cycle.published;
        wrongSteps += cycle.wrongSteps;
        gaps += cycle.gaps;
        if (cycle.end.IsNegative())
        {
            continue;
        }
        finished++;
        const Time idle = cycle.end - cycle.lastPublication;
        shortestIdle = std::min(shortestIdle, idle);
        longestIdle = std::max(longestIdle, idle);
        if (longGaps)
        {
            NS_TEST_EXPECT_MSG_LT(cycle.published,
                                  static_cast<uint32_t>(cycle.created),
                                  label << ": the grant should end before its counter does");
        }
        else
        {
            NS_TEST_EXPECT_MSG_EQ(cycle.published,
                                  static_cast<uint32_t>(cycle.created),
                                  label << ": the grant should end when its counter does");
        }
    }
    os << (longGaps ? "long" : "short") << "," << finished << "," << published << "," << gaps << ","
       << wrongSteps << "," << longestIdle.GetMilliSeconds() << "\n";
    NS_TEST_EXPECT_MSG_GT(finished, 2, label << ": too few finished grants");
    NS_TEST_EXPECT_MSG_EQ(wrongSteps, 0, label << ": the counter did not fall by 1");
    if (longGaps)
    {
        // The skipped periods are 100 ms apart, starting from the last publication
        NS_TEST_EXPECT_MSG_GT_OR_EQ(shortestIdle,
                                    MilliSeconds(1000),
                                    label << ": the grant ended before one second");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(longestIdle,
                                    MilliSeconds(1102),
                                    label << ": the grant ended long after one second");
    }
    else
    {
        NS_TEST_EXPECT_MSG_GT(gaps, 4, label << ": too few gaps");
    }
}

void
SlVerSystemCounterDecrementTest::DoRun()
{
    auto os = OpenFile("SL_VER.system.counter-decrement", ".csv");
    os << "Gaps,Finished grants,Periods published,Gaps in a cycle,"
          "Times the counter did not fall by 1,Longest time from the last publication (ms)\n";
    RunCase(os, "SL_VER.system.counter-decrement.a", 0.45, false);
    RunCase(os, "SL_VER.system.counter-decrement.b", 3.0, true);
}

/**
 * @ingroup nr-test
 *
 * @brief Test suite of the verification of the NR sidelink selection of resources
 * by the MAC layer
 */
class NrSlSchedulerVerificationTestSuite : public TestSuite
{
  public:
    NrSlSchedulerVerificationTestSuite()
        : TestSuite("nr-sl-scheduler-verification", Type::UNIT)
    {
        AddTestCase(new SlVerSchedReselCounterTest, Duration::QUICK);
        AddTestCase(new SlVerSchedProbResourceKeepTest, Duration::QUICK);
        AddTestCase(new SlVerSchedOwnGrantFilterTest, Duration::QUICK);
        AddTestCase(new SlVerSchedWholeSlotExclusionTest, Duration::QUICK);
        AddTestCase(new SlVerSchedBlindRetxTest, Duration::QUICK);
        AddTestCase(new SlVerSchedHarqGapTest, Duration::QUICK);
        AddTestCase(new SlVerSchedReservationWindowTest, Duration::QUICK);
        AddTestCase(new SlVerSchedSciIndicationTest, Duration::QUICK);
        AddTestCase(new SlVerSchedSpsPeriodLimitTest, Duration::QUICK);
        AddTestCase(new SlVerSchedSpsPsschLengthTest, Duration::QUICK);
        AddTestCase(new SlVerSystemNoOwnOverlapTest, Duration::QUICK);
        AddTestCase(new SlVerSystemSpsSeparationTest, Duration::QUICK);
        AddTestCase(new SlVerSystemCounterDecrementTest, Duration::QUICK);
    }
};

static NrSlSchedulerVerificationTestSuite
    nrSlSchedulerVerificationTestSuite; //!< NR sidelink scheduler verification suite
