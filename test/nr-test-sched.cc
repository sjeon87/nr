// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/nr-amc.h"
#include "ns3/nr-mac-sched-sap.h"
#include "ns3/nr-mac-scheduler-ns3.h"
#include "ns3/nr-mac-short-bsr-ce.h"
#include "ns3/object-factory.h"
#include "ns3/simulator.h"
#include "ns3/test.h"
#include "ns3/uinteger.h"

#include <sstream>
#include <vector>

/**
 * @file nr-test-sched.cc
 * @ingroup test
 *
 * @brief The class is a stub for a future, unit-testing component for the various
 * kind of schedulers. The idea is to check what is happening to the scheduling
 * part following a black-box approach: passing inputs, and then see what
 * is the output, and if it is like we would expect. The reference API is the
 * FF API, and we should check what happens, for example, when adding or
 * removing users, when a CQI is passed, etc.
 */
namespace ns3
{

/**
 * @ingroup test
 * @brief The TestCschedSapUser class
 *
 * This class doesn't do absolutely nothing. Thank you for the attention.
 */
class TestCschedSapUser : public NrMacCschedSapUser
{
  public:
    TestCschedSapUser()
        : NrMacCschedSapUser()
    {
    }

    void CschedCellConfigCnf(
        [[maybe_unused]] const struct CschedCellConfigCnfParameters& params) override
    {
    }

    void CschedUeConfigCnf(
        [[maybe_unused]] const struct CschedUeConfigCnfParameters& params) override
    {
    }

    void CschedLcConfigCnf(
        [[maybe_unused]] const struct CschedLcConfigCnfParameters& params) override
    {
    }

    void CschedLcReleaseCnf(
        [[maybe_unused]] const struct CschedLcReleaseCnfParameters& params) override
    {
    }

    void CschedUeReleaseCnf(
        [[maybe_unused]] const struct CschedUeReleaseCnfParameters& params) override
    {
    }

    void CschedUeConfigUpdateInd(
        [[maybe_unused]] const struct CschedUeConfigUpdateIndParameters& params) override
    {
    }

    void CschedCellConfigUpdateInd(
        [[maybe_unused]] const struct CschedCellConfigUpdateIndParameters& params) override
    {
    }
};

class TestSchedSapUser;

/**
 * @brief TestSched testcase
 */
class NrSchedGeneralTestCase : public TestCase
{
  public:
    /**
     * @brief Create NrSchedGeneralTestCase
     * @param scheduler Scheduler to test
     * @param name Name of the test
     */
    NrSchedGeneralTestCase(const std::string& scheduler, const std::string& name)
        : TestCase(name),
          m_scheduler(scheduler)
    {
    }

    /**
     * @brief Destroy the object instance
     */
    ~NrSchedGeneralTestCase() override
    {
    }

    void SchedConfigInd(const struct NrMacSchedSapUser::SchedConfigIndParameters& params);

  protected:
    void TestSAPInterface(const Ptr<NrMacScheduler>& sched);
    void TestAddingRemovingUsersNoData(const Ptr<NrMacSchedulerNs3>& sched);
    void TestSchedNewData(const Ptr<NrMacSchedulerNs3>& sched);
    void TestSchedNewDlData(const Ptr<NrMacSchedulerNs3>& sched);
    void TestSchedNewUlData(const Ptr<NrMacSchedulerNs3>& sched);
    void TestSchedNewDlUlData(const Ptr<NrMacSchedulerNs3>& sched);

  protected:
    void AddOneUser(uint16_t rnti, const Ptr<NrMacSchedulerNs3>& sched);
    void TestingRemovingUsers(const Ptr<NrMacSchedulerNs3>& sched);
    void TestingAddingUsers(const Ptr<NrMacSchedulerNs3>& sched);
    void LcConfigFor(uint16_t rnti, uint32_t bytes, const Ptr<NrMacSchedulerNs3>& sched);

  private:
    void DoRun() override;

    std::string m_scheduler{}; //!< Type of the scheduler
    TestCschedSapUser* m_cSchedSapUser{nullptr};
    TestSchedSapUser* m_schedSapUser{nullptr};
};

class TestSchedSapUser : public NrMacSchedSapUser
{
  public:
    TestSchedSapUser(NrSchedGeneralTestCase* testCase)
        : NrMacSchedSapUser(),
          m_testCase(testCase)
    {
    }

    void SchedConfigInd(const struct SchedConfigIndParameters& params) override
    {
        m_testCase->SchedConfigInd(params);
    }

    // For the rest, setup some hard-coded values; for the moment, there is
    // no need to have real values here.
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
        return 20;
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

    void BuildRarList(SlotAllocInfo& allocInfo) override
    {
    }

  private:
    NrSchedGeneralTestCase* m_testCase;
};

void
NrSchedGeneralTestCase::TestSAPInterface(const Ptr<NrMacScheduler>& sched)
{
    NS_ABORT_IF(sched->GetMacSchedSapProvider() == nullptr);
    NS_ABORT_IF(sched->GetMacCschedSapProvider() == nullptr);
    sched->SetMacCschedSapUser(m_cSchedSapUser);
    sched->SetMacSchedSapUser(m_schedSapUser);
}

void
NrSchedGeneralTestCase::SchedConfigInd(
    [[maybe_unused]] const struct NrMacSchedSapUser::SchedConfigIndParameters& params)
{
}

void
NrSchedGeneralTestCase::AddOneUser(uint16_t rnti, const Ptr<NrMacSchedulerNs3>& sched)
{
    NrMacCschedSapProvider::CschedUeConfigReqParameters params;
    params.m_rnti = rnti;
    params.m_beamId = BeamId(8, 120.0);
    sched->DoCschedUeConfigReq(params);
}

void
NrSchedGeneralTestCase::TestingAddingUsers(const Ptr<NrMacSchedulerNs3>& sched)
{
    for (uint16_t i = 0; i < 80; ++i)
    {
        AddOneUser(i, sched);
        NS_TEST_ASSERT_MSG_EQ(sched->m_ueMap.size(),
                              static_cast<uint32_t>(i + 1),
                              "UE not saved in the map");
    }
}

void
NrSchedGeneralTestCase::TestingRemovingUsers(const Ptr<NrMacSchedulerNs3>& sched)
{
    for (uint16_t i = 80; i > 0; --i)
    {
        NrMacCschedSapProvider::CschedUeReleaseReqParameters params;
        params.m_rnti = i - 1;
        sched->DoCschedUeReleaseReq(params);
        NS_TEST_ASSERT_MSG_EQ(sched->m_ueMap.size(),
                              static_cast<uint32_t>(i - 1),
                              "UE released from the map. Map size " << sched->m_ueMap.size()
                                                                    << " counter " << i);
    }
}

void
NrSchedGeneralTestCase::TestAddingRemovingUsersNoData(const Ptr<NrMacSchedulerNs3>& sched)
{
    NS_TEST_ASSERT_MSG_EQ(sched->m_ueMap.size(), 0, "some UE are in the map");
    TestingAddingUsers(sched);
    TestingRemovingUsers(sched);
    NS_TEST_ASSERT_MSG_EQ(sched->m_ueMap.size(),
                          0,
                          sched->m_ueMap.size() << " UEs are still in the map");
}

void
NrSchedGeneralTestCase::TestSchedNewData(const Ptr<NrMacSchedulerNs3>& sched)
{
    TestSchedNewDlData(sched);
    TestSchedNewUlData(sched);
    TestSchedNewDlUlData(sched);
}

void
NrSchedGeneralTestCase::LcConfigFor(uint16_t rnti,
                                    uint32_t bytes,
                                    const Ptr<NrMacSchedulerNs3>& sched)
{
    NrMacCschedSapProvider::CschedLcConfigReqParameters params;
    nr::LogicalChannelConfigListElement_s lc;
    params.m_rnti = rnti;
    params.m_reconfigureFlag = false;
    params.m_logicalChannelConfigList.emplace_back(lc);

    sched->DoCschedLcConfigReq(params);
}

void
NrSchedGeneralTestCase::TestSchedNewDlData(const Ptr<NrMacSchedulerNs3>& sched)
{
    // Add 80 users
    TestingAddingUsers(sched);
}

void
NrSchedGeneralTestCase::TestSchedNewUlData(const Ptr<NrMacSchedulerNs3>& sched)
{
}

void
NrSchedGeneralTestCase::TestSchedNewDlUlData(const Ptr<NrMacSchedulerNs3>& sched)
{
}

void
NrSchedGeneralTestCase::DoRun()
{
    m_cSchedSapUser = new TestCschedSapUser();
    m_schedSapUser = new TestSchedSapUser(this);

    ObjectFactory factory;
    factory.SetTypeId(m_scheduler);
    Ptr<NrMacSchedulerNs3> sched = DynamicCast<NrMacSchedulerNs3>(factory.Create());
    NS_ABORT_MSG_IF(sched == nullptr, "Can't create a NrMacSchedulerNs3 from type " + m_scheduler);

    TestSAPInterface(sched);
    TestAddingRemovingUsersNoData(sched);
    TestSchedNewData(sched);

    delete m_cSchedSapUser;
    delete m_schedSapUser;
    Simulator::Destroy();
}

namespace
{

/**
 * @brief Mock NrMacSchedSapUser that captures SlotAllocInfo outputs and exposes configurable
 *        symbols per slot.
 */
class UlCtrlTestSchedSapUser : public NrMacSchedSapUser
{
  public:
    /**
     * @brief Constructor.
     *
     * @param symbolsPerSlot Number of OFDM symbols per slot (14 normal CP, 12 extended CP).
     */
    explicit UlCtrlTestSchedSapUser(uint32_t symbolsPerSlot = 14)
        : m_symbolsPerSlot(symbolsPerSlot)
    {
    }

    void SchedConfigInd(const struct SchedConfigIndParameters& params) override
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
        return 20;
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
        return m_symbolsPerSlot;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    void BuildRarList([[maybe_unused]] SlotAllocInfo& allocInfo) override
    {
    }

    /**
     * @brief Update symbols per slot reported to the scheduler.
     *
     * @param symbolsPerSlot Number of OFDM symbols per slot.
     */
    void SetSymbolsPerSlot(uint32_t symbolsPerSlot)
    {
        m_symbolsPerSlot = symbolsPerSlot;
    }

    /**
     * @brief Clear all captured slot allocations.
     */
    void ClearCaptured()
    {
        m_capturedSlots.clear();
    }

    /**
     * @brief Access captured slot allocations.
     *
     * @return Reference to captured SlotAllocInfo vector.
     */
    const std::vector<SlotAllocInfo>& GetCaptured() const
    {
        return m_capturedSlots;
    }

  private:
    uint32_t m_symbolsPerSlot{14};              ///< Symbols per slot reported to scheduler
    std::vector<SlotAllocInfo> m_capturedSlots; ///< Captured scheduling indications
};

/**
 * @brief RAII guard that temporarily overrides NrMacSchedulerSrsDefault::StartingPeriodicity.
 */
struct SrsPeriodicityGuard
{
    /**
     * @brief Set SRS starting periodicity for deterministic SRS scheduling.
     *
     * @param periodicity Standard SRS periodicity in slots.
     */
    explicit SrsPeriodicityGuard(uint32_t periodicity)
    {
        Config::SetDefault("ns3::NrMacSchedulerSrsDefault::StartingPeriodicity",
                           UintegerValue(periodicity));
    }

    /**
     * @brief Restore default SRS starting periodicity (80 slots).
     */
    ~SrsPeriodicityGuard()
    {
        Config::SetDefault("ns3::NrMacSchedulerSrsDefault::StartingPeriodicity", UintegerValue(80));
    }
};

/**
 * @brief RAII scheduler fixture that disposes the scheduler and destroys the simulator before
 *        stack-allocated mock SAP users go out of scope.
 */
struct UlCtrlSchedFixture
{
    TestCschedSapUser cschedSapUser;     ///< Mock CSCHED SAP user
    UlCtrlTestSchedSapUser schedSapUser; ///< Mock SCHED SAP user capturing allocations
    Ptr<NrMacSchedulerNs3> sched;        ///< Scheduler instance under test

    /**
     * @brief Dispose scheduler and clean up simulator state safely before member teardown.
     */
    ~UlCtrlSchedFixture()
    {
        if (sched)
        {
            sched->SetMacSchedSapUser(nullptr);
            sched->SetMacCschedSapUser(nullptr);
            sched->Dispose();
            sched = nullptr;
        }
        Simulator::Destroy();
    }

    /**
     * @brief Initialize the scheduler instance with deterministic cell/MCS/CTRL settings.
     *
     * @param schedType TypeId name of the scheduler to instantiate.
     * @param symbolsPerSlot Number of OFDM symbols per slot.
     * @param dlCtrlSyms Number of DL CTRL symbols.
     * @param ulCtrlSyms Number of UL CTRL symbols.
     * @param enableSrs Whether SRS transmission is enabled in UL and F slots.
     */
    void Init(const std::string& schedType,
              uint32_t symbolsPerSlot,
              uint8_t dlCtrlSyms,
              uint8_t ulCtrlSyms,
              bool enableSrs)
    {
        schedSapUser.SetSymbolsPerSlot(symbolsPerSlot);
        schedSapUser.ClearCaptured();

        ObjectFactory factory;
        factory.SetTypeId(schedType);
        sched = DynamicCast<NrMacSchedulerNs3>(factory.Create());
        NS_ABORT_MSG_IF(sched == nullptr, "Cannot create NrMacSchedulerNs3 from " + schedType);

        sched->SetAttribute("FixedMcsDl", BooleanValue(true));
        sched->SetAttribute("StartingMcsDl", UintegerValue(10));
        sched->SetAttribute("FixedMcsUl", BooleanValue(true));
        sched->SetAttribute("StartingMcsUl", UintegerValue(10));
        sched->SetAttribute("DlCtrlSymbols", UintegerValue(dlCtrlSyms));
        sched->SetAttribute("UlCtrlSymbols", UintegerValue(ulCtrlSyms));
        sched->SetAttribute("SrsSymbols", UintegerValue(1));
        sched->SetAttribute("EnableSrsInUlSlots", BooleanValue(enableSrs));
        sched->SetAttribute("EnableSrsInFSlots", BooleanValue(enableSrs));

        sched->InstallDlAmc(CreateObject<NrAmc>());
        sched->InstallUlAmc(CreateObject<NrAmc>());
        sched->SetMacCschedSapUser(&cschedSapUser);
        sched->SetMacSchedSapUser(&schedSapUser);

        NrMacCschedSapProvider::CschedCellConfigReqParameters cellConfig{};
        cellConfig.m_dlBandwidth = 10;
        cellConfig.m_ulBandwidth = 10;
        sched->DoCschedCellConfigReq(cellConfig);
        sched->AssignStreams(1);
    }

    /**
     * @brief Attach one UE and configure bidirectional logical channels for LCG 0..3.
     *
     * @param rnti RNTI of the UE to attach.
     */
    void AddUeWithLc(uint16_t rnti)
    {
        NrMacCschedSapProvider::CschedUeConfigReqParameters ueConfig{};
        ueConfig.m_rnti = rnti;
        ueConfig.m_beamId = BeamId(0, 120.0);
        sched->DoCschedUeConfigReq(ueConfig);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcParams{};
        lcParams.m_rnti = rnti;
        lcParams.m_reconfigureFlag = false;
        nr::LogicalChannelConfigListElement_s lc{};
        lc.m_direction = nr::LogicalChannelConfigListElement_s::DIR_BOTH;
        lc.m_qosBearerType = nr::LogicalChannelConfigListElement_s::QBT_NON_GBR;
        lc.m_fiveQi = 9;
        for (uint8_t i = 0; i < 4; ++i)
        {
            lc.m_logicalChannelGroup = i;
            lc.m_logicalChannelIdentity = i;
            lcParams.m_logicalChannelConfigList.emplace_back(lc);
        }
        sched->DoCschedLcConfigReq(lcParams);
    }

    /**
     * @brief Report DL RLC queue bytes for the specified UE on LCID 0.
     *
     * @param rnti Target UE RNTI.
     * @param bytes Pending DL queue size in bytes.
     */
    void EnqueueDlData(uint16_t rnti, uint32_t bytes)
    {
        NrMacSchedSapProvider::SchedDlRlcBufferReqParameters bufReq{};
        bufReq.m_rnti = rnti;
        bufReq.m_logicalChannelIdentity = 0;
        bufReq.m_rlcTransmissionQueueSize = bytes;
        sched->DoSchedDlRlcBufferReq(bufReq);
    }

    /**
     * @brief Report UL BSR for the specified UE on LCG 0.
     *
     * @param rnti Target UE RNTI.
     * @param bsrLevel Short BSR buffer level in [0..31].
     */
    void EnqueueUlBsr(uint16_t rnti, uint8_t bsrLevel)
    {
        NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters bsrParams{};
        MacCeElement bsr{};
        bsr.m_rnti = rnti;
        bsr.m_macCeType = MacCeElement::BSR;
        bsr.m_macCeValue.m_bufferStatus = {bsrLevel, 0, 0, 0};
        bsrParams.m_macCeList.push_back(bsr);
        sched->DoSchedUlMacCtrlInfoReq(bsrParams);
    }
};

} // namespace

/**
 * @ingroup test
 * @brief Verify 3GPP TS 38.211 Sec. 6.3.2 UL CTRL symbol placement for S, F, and UL slots.
 *
 * Checks that NrMacSchedulerNs3::ScheduleDl() (S slots) and ScheduleUl() (F and UL slots)
 * place UL CTRL across [GetSymbolsPerSlot() - m_ulCtrlSymbols, GetSymbolsPerSlot()) without
 * out-of-bounds symbol indices or aborts in DoScheduleUl() / ResourceAssignmentMatrix when
 * UlCtrlSymbols >= 2 (e.g., 2-symbol PUCCH Format 0/2 and 3/4-symbol UL CTRL), and without
 * overlapping DL CTRL, DL DATA, UL DATA, or UL SRS allocations.
 */
class NrSchedUlCtrlSymbolsTestCase : public TestCase
{
  public:
    /**
     * @brief Construct test case for a specific scheduler TypeId.
     *
     * @param scheduler TypeId name of the scheduler to test.
     * @param name Human-readable test case name.
     */
    NrSchedUlCtrlSymbolsTestCase(const std::string& scheduler, const std::string& name)
        : TestCase(name),
          m_scheduler(scheduler)
    {
    }

  private:
    /**
     * @brief Validate symbol bounds, UL/DL CTRL placement, and non-overlap in a SlotAllocInfo.
     *
     * @param slot Slot allocation to inspect.
     * @param symbolsPerSlot Configured symbols per slot (12 or 14).
     * @param expectedDlCtrlSyms Expected DL CTRL symbol count starting at symbol 0.
     * @param expectedUlCtrlSyms Expected UL CTRL symbol count ending at symbolsPerSlot.
     * @param expectDlData True if at least one DL DATA symbol must be present.
     * @param expectUlData True if at least one UL DATA symbol must be present.
     * @param expectSrs True if at least one UL SRS symbol must be present.
     * @param ctx Diagnostic label describing the sub-scenario.
     */
    void VerifySlotAlloc(const SlotAllocInfo& slot,
                         uint32_t symbolsPerSlot,
                         uint8_t expectedDlCtrlSyms,
                         uint8_t expectedUlCtrlSyms,
                         bool expectDlData,
                         bool expectUlData,
                         bool expectSrs,
                         const std::string& ctx);

    /**
     * @brief Run an S-slot ScheduleDl check and validate UL CTRL, DL CTRL, and DL DATA layout.
     *
     * @param symbolsPerSlot Symbols per slot (12 or 14).
     * @param dlCtrlSyms Number of DL CTRL symbols.
     * @param ulCtrlSyms Number of UL CTRL symbols.
     * @param withDlData True to enqueue DL traffic and require DL DATA scheduling.
     */
    void CheckSSlot(uint32_t symbolsPerSlot,
                    uint8_t dlCtrlSyms,
                    uint8_t ulCtrlSyms,
                    bool withDlData);

    /**
     * @brief Run a UL-slot ScheduleUl check and validate UL CTRL, UL DATA, and optional SRS layout.
     *
     * @param symbolsPerSlot Symbols per slot (12 or 14).
     * @param ulCtrlSyms Number of UL CTRL symbols.
     * @param withUlData True to enqueue UL BSR and require UL DATA scheduling.
     * @param withSrs True to enable SRS and verify SRS + UL DATA + UL CTRL non-overlap.
     */
    void CheckUlSlot(uint32_t symbolsPerSlot, uint8_t ulCtrlSyms, bool withUlData, bool withSrs);

    /**
     * @brief Run paired ScheduleUl + ScheduleDl checks on an F slot and validate merged layout.
     *
     * @param symbolsPerSlot Symbols per slot (12 or 14).
     * @param dlCtrlSyms Number of DL CTRL symbols.
     * @param ulCtrlSyms Number of UL CTRL symbols.
     * @param withUlData True to enqueue UL BSR on the F slot before DL scheduling.
     */
    void CheckFSlot(uint32_t symbolsPerSlot,
                    uint8_t dlCtrlSyms,
                    uint8_t ulCtrlSyms,
                    bool withUlData);

    void DoRun() override;

    std::string m_scheduler; ///< Scheduler TypeId name
};

void
NrSchedUlCtrlSymbolsTestCase::VerifySlotAlloc(const SlotAllocInfo& slot,
                                              uint32_t symbolsPerSlot,
                                              uint8_t expectedDlCtrlSyms,
                                              uint8_t expectedUlCtrlSyms,
                                              bool expectDlData,
                                              bool expectUlData,
                                              bool expectSrs,
                                              const std::string& ctx)
{
    std::vector<uint32_t> dlCtrlCount(symbolsPerSlot, 0);
    std::vector<uint32_t> ulCtrlCount(symbolsPerSlot, 0);
    std::vector<uint32_t> dlDataCount(symbolsPerSlot, 0);
    std::vector<uint32_t> ulDataCount(symbolsPerSlot, 0);
    std::vector<uint32_t> srsCount(symbolsPerSlot, 0);

    uint32_t minUlCtrlSym = symbolsPerSlot;
    uint32_t maxUlCtrlEnd = 0;
    uint32_t ulCtrlDciCount = 0;
    uint32_t dlDataSymTotal = 0;
    uint32_t ulDataSymTotal = 0;
    uint32_t srsSymTotal = 0;
    bool allInBounds = true;

    for (const auto& alloc : slot.m_varTtiAllocInfo)
    {
        NS_TEST_ASSERT_MSG_NE(alloc.m_dci, nullptr, ctx << ": null DCI element");
        if (!alloc.m_dci)
        {
            allInBounds = false;
            continue;
        }
        const auto& dci = alloc.m_dci;
        NS_TEST_ASSERT_MSG_GT(dci->m_numSym, 0, ctx << ": zero-symbol DCI");

        const uint32_t symStart = dci->m_symStart;
        const uint32_t symEnd = symStart + dci->m_numSym;
        NS_TEST_ASSERT_MSG_LT_OR_EQ(symEnd,
                                    symbolsPerSlot,
                                    ctx << ": DCI symbols [" << symStart << ", " << symEnd
                                        << ") exceed symbolsPerSlot=" << symbolsPerSlot);
        if (symEnd > symbolsPerSlot)
        {
            allInBounds = false;
        }

        const uint32_t clampedEnd = std::min(symEnd, symbolsPerSlot);
        for (uint32_t s = symStart; s < clampedEnd; ++s)
        {
            if (dci->m_type == DciInfoElementTdma::CTRL && dci->m_format == DciInfoElementTdma::DL)
            {
                dlCtrlCount[s]++;
            }
            else if (dci->m_type == DciInfoElementTdma::CTRL &&
                     dci->m_format == DciInfoElementTdma::UL)
            {
                ulCtrlCount[s]++;
            }
            else if (dci->m_type == DciInfoElementTdma::DATA &&
                     dci->m_format == DciInfoElementTdma::DL)
            {
                dlDataCount[s]++;
            }
            else if (dci->m_type == DciInfoElementTdma::DATA &&
                     dci->m_format == DciInfoElementTdma::UL)
            {
                ulDataCount[s]++;
            }
            else if (dci->m_type == DciInfoElementTdma::SRS &&
                     dci->m_format == DciInfoElementTdma::UL)
            {
                srsCount[s]++;
            }
        }

        if (dci->m_type == DciInfoElementTdma::CTRL && dci->m_format == DciInfoElementTdma::UL)
        {
            minUlCtrlSym = std::min(minUlCtrlSym, symStart);
            maxUlCtrlEnd = std::max(maxUlCtrlEnd, symEnd);
            ulCtrlDciCount++;
        }
        else if (dci->m_type == DciInfoElementTdma::DATA && dci->m_format == DciInfoElementTdma::DL)
        {
            dlDataSymTotal += dci->m_numSym;
        }
        else if (dci->m_type == DciInfoElementTdma::DATA && dci->m_format == DciInfoElementTdma::UL)
        {
            ulDataSymTotal += dci->m_numSym;
        }
        else if (dci->m_type == DciInfoElementTdma::SRS && dci->m_format == DciInfoElementTdma::UL)
        {
            srsSymTotal += dci->m_numSym;
        }
    }

    const uint32_t expectedUlCtrlStart = symbolsPerSlot - expectedUlCtrlSyms;
    if (expectedUlCtrlSyms > 0)
    {
        NS_TEST_ASSERT_MSG_GT(ulCtrlDciCount, 0u, ctx << ": missing UL CTRL allocation");
        NS_TEST_ASSERT_MSG_EQ(minUlCtrlSym,
                              expectedUlCtrlStart,
                              ctx << ": UL CTRL must start at GetSymbolsPerSlot() - UlCtrlSymbols");
        NS_TEST_ASSERT_MSG_EQ(maxUlCtrlEnd,
                              symbolsPerSlot,
                              ctx << ": UL CTRL must end at GetSymbolsPerSlot()");
    }
    else
    {
        NS_TEST_ASSERT_MSG_EQ(ulCtrlDciCount, 0u, ctx << ": unexpected UL CTRL allocation");
    }

    for (uint32_t s = 0; s < symbolsPerSlot; ++s)
    {
        const uint32_t wantUlCtrl = (s >= expectedUlCtrlStart) ? 1u : 0u;
        const uint32_t wantDlCtrl = (s < expectedDlCtrlSyms) ? 1u : 0u;
        NS_TEST_ASSERT_MSG_EQ(ulCtrlCount[s],
                              wantUlCtrl,
                              ctx << ": wrong UL CTRL coverage at symbol " << s);
        NS_TEST_ASSERT_MSG_EQ(dlCtrlCount[s],
                              wantDlCtrl,
                              ctx << ": wrong DL CTRL coverage at symbol " << s);

        const uint32_t totalKinds =
            dlCtrlCount[s] + dlDataCount[s] + ulDataCount[s] + srsCount[s] + ulCtrlCount[s];
        NS_TEST_ASSERT_MSG_LT_OR_EQ(totalKinds,
                                    1u,
                                    ctx << ": overlapping allocations at symbol " << s);
    }

    if (expectDlData)
    {
        NS_TEST_ASSERT_MSG_GT(dlDataSymTotal, 0u, ctx << ": expected DL DATA allocation");
    }
    if (expectUlData)
    {
        NS_TEST_ASSERT_MSG_GT(ulDataSymTotal, 0u, ctx << ": expected UL DATA allocation");
    }
    if (expectSrs)
    {
        NS_TEST_ASSERT_MSG_GT(srsSymTotal, 0u, ctx << ": expected UL SRS allocation");
    }

    NS_TEST_ASSERT_MSG_LT_OR_EQ(slot.m_numSymAlloc,
                                symbolsPerSlot,
                                ctx << ": m_numSymAlloc exceeds symbolsPerSlot");
    if (allInBounds)
    {
        NS_TEST_ASSERT_MSG_EQ(slot.m_numSymAlloc,
                              static_cast<uint32_t>(slot.GetAllocInfoNumSymbols()),
                              ctx << ": m_numSymAlloc disagrees with allocated symbols");
    }
}

void
NrSchedUlCtrlSymbolsTestCase::CheckSSlot(uint32_t symbolsPerSlot,
                                         uint8_t dlCtrlSyms,
                                         uint8_t ulCtrlSyms,
                                         bool withDlData)
{
    UlCtrlSchedFixture fx;
    fx.Init(m_scheduler, symbolsPerSlot, dlCtrlSyms, ulCtrlSyms, false);
    NS_TEST_ASSERT_MSG_EQ(fx.sched->GetUlCtrlSyms(),
                          ulCtrlSyms,
                          "UlCtrlSymbols attribute did not propagate to GetUlCtrlSyms()");
    if (withDlData)
    {
        fx.AddUeWithLc(1);
        fx.EnqueueDlData(1, 100000);
    }

    NrMacSchedSapProvider::SchedDlTriggerReqParameters dlTrigger{};
    dlTrigger.m_snfSf = SfnSf(0, 0, 0, 0);
    dlTrigger.m_slotType = LteNrTddSlotType::S;
    fx.sched->DoSchedDlTriggerReq(dlTrigger);

    NS_TEST_ASSERT_MSG_EQ(fx.schedSapUser.GetCaptured().size(),
                          1u,
                          "Expected one SchedConfigInd for S slot");

    std::ostringstream oss;
    oss << m_scheduler << " S-slot (symPerSlot=" << symbolsPerSlot << ", dlCtrl=" << +dlCtrlSyms
        << ", ulCtrl=" << +ulCtrlSyms << ", dlData=" << withDlData << ")";
    VerifySlotAlloc(fx.schedSapUser.GetCaptured().back(),
                    symbolsPerSlot,
                    dlCtrlSyms,
                    ulCtrlSyms,
                    withDlData,
                    false,
                    false,
                    oss.str());
    if (IsStatusFailure())
    {
        return;
    }

    if (withDlData)
    {
        const uint32_t expectedDataSyms = symbolsPerSlot - dlCtrlSyms - ulCtrlSyms;
        NS_TEST_ASSERT_MSG_EQ(
            static_cast<uint32_t>(fx.schedSapUser.GetCaptured().back().GetAllocInfoNumSymbols(
                DciInfoElementTdma::DATA)),
            expectedDataSyms,
            oss.str() << ": DL DATA must fill [dlCtrl, symbolsPerSlot - ulCtrl)");
    }
}

void
NrSchedUlCtrlSymbolsTestCase::CheckUlSlot(uint32_t symbolsPerSlot,
                                          uint8_t ulCtrlSyms,
                                          bool withUlData,
                                          bool withSrs)
{
    SrsPeriodicityGuard srsGuard(withSrs ? 2u : 80u);
    UlCtrlSchedFixture fx;
    fx.Init(m_scheduler, symbolsPerSlot, 1, ulCtrlSyms, withSrs);
    NS_TEST_ASSERT_MSG_EQ(fx.sched->GetUlCtrlSyms(),
                          ulCtrlSyms,
                          "UlCtrlSymbols attribute did not propagate to GetUlCtrlSyms()");

    const uint8_t largeBsrLevel = NrMacShortBsrCe::FromBytesToLevel(100000);
    if (withUlData || withSrs)
    {
        fx.AddUeWithLc(1);
    }
    if (withSrs && withUlData)
    {
        // A UE scheduled for SRS in a slot is excluded from UL DATA in that same slot, so attach
        // a second UE to verify SRS + UL DATA + UL CTRL coexistence in the same slot.
        fx.AddUeWithLc(2);
    }

    const uint32_t numSlots = withSrs ? 2u : 1u;
    bool sawSrsSlot = false;
    for (uint32_t slotIdx = 0; slotIdx < numSlots; ++slotIdx)
    {
        fx.schedSapUser.ClearCaptured();
        if (withUlData)
        {
            fx.EnqueueUlBsr(1, largeBsrLevel);
            if (withSrs)
            {
                fx.EnqueueUlBsr(2, largeBsrLevel);
            }
        }

        NrMacSchedSapProvider::SchedUlTriggerReqParameters ulTrigger{};
        ulTrigger.m_snfSf = SfnSf(0, 0, 0, 0);
        ulTrigger.m_snfSf.Add(slotIdx);
        ulTrigger.m_slotType = LteNrTddSlotType::UL;
        fx.sched->DoSchedUlTriggerReq(ulTrigger);

        NS_TEST_ASSERT_MSG_EQ(fx.schedSapUser.GetCaptured().size(),
                              1u,
                              "Expected one SchedConfigInd for UL slot");
        const auto& alloc = fx.schedSapUser.GetCaptured().back();

        std::ostringstream oss;
        oss << m_scheduler << " UL-slot#" << slotIdx << " (symPerSlot=" << symbolsPerSlot
            << ", ulCtrl=" << +ulCtrlSyms << ", ulData=" << withUlData << ", srs=" << withSrs
            << ")";
        VerifySlotAlloc(alloc, symbolsPerSlot, 0, ulCtrlSyms, false, withUlData, false, oss.str());
        if (IsStatusFailure())
        {
            return;
        }

        const uint32_t srsSyms = alloc.GetAllocInfoNumSymbols(DciInfoElementTdma::SRS);
        if (srsSyms > 0)
        {
            sawSrsSlot = true;
            for (const auto& v : alloc.m_varTtiAllocInfo)
            {
                if (v.m_dci->m_type == DciInfoElementTdma::SRS)
                {
                    NS_TEST_ASSERT_MSG_LT_OR_EQ(
                        static_cast<uint32_t>(v.m_dci->m_symStart + v.m_dci->m_numSym),
                        symbolsPerSlot - ulCtrlSyms,
                        oss.str() << ": SRS must sit strictly below UL CTRL");
                    NS_TEST_ASSERT_MSG_EQ(
                        static_cast<uint32_t>(v.m_dci->m_symStart),
                        symbolsPerSlot - ulCtrlSyms - 1u,
                        oss.str() << ": 1-symbol SRS must sit immediately below UL CTRL");
                }
            }
        }

        if (withUlData)
        {
            const uint32_t expectedDataSyms = symbolsPerSlot - ulCtrlSyms - srsSyms;
            NS_TEST_ASSERT_MSG_EQ(
                static_cast<uint32_t>(alloc.GetAllocInfoNumSymbols(DciInfoElementTdma::DATA)),
                expectedDataSyms,
                oss.str() << ": UL DATA must fill [0, symbolsPerSlot - ulCtrl - srs)");
        }
    }

    if (withSrs)
    {
        NS_TEST_ASSERT_MSG_EQ(sawSrsSlot,
                              true,
                              m_scheduler << ": expected SRS to trigger within 2 UL slots");
    }
}

void
NrSchedUlCtrlSymbolsTestCase::CheckFSlot(uint32_t symbolsPerSlot,
                                         uint8_t dlCtrlSyms,
                                         uint8_t ulCtrlSyms,
                                         bool withUlData)
{
    UlCtrlSchedFixture fx;
    fx.Init(m_scheduler, symbolsPerSlot, dlCtrlSyms, ulCtrlSyms, false);
    fx.AddUeWithLc(1);

    const uint8_t largeBsrLevel = NrMacShortBsrCe::FromBytesToLevel(100000);
    if (withUlData)
    {
        fx.EnqueueUlBsr(1, largeBsrLevel);
    }

    const SfnSf sfn(0, 0, 0, 0);
    NrMacSchedSapProvider::SchedUlTriggerReqParameters ulTrigger{};
    ulTrigger.m_snfSf = sfn;
    ulTrigger.m_slotType = LteNrTddSlotType::F;
    fx.sched->DoSchedUlTriggerReq(ulTrigger);

    NS_TEST_ASSERT_MSG_EQ(fx.schedSapUser.GetCaptured().size(),
                          1u,
                          "Expected one UL SchedConfigInd for F slot");
    const SlotAllocInfo ulSlotAlloc = fx.schedSapUser.GetCaptured().back();

    std::ostringstream ulOss;
    ulOss << m_scheduler << " F-slot UL phase (symPerSlot=" << symbolsPerSlot
          << ", dlCtrl=" << +dlCtrlSyms << ", ulCtrl=" << +ulCtrlSyms << ", ulData=" << withUlData
          << ")";
    VerifySlotAlloc(ulSlotAlloc,
                    symbolsPerSlot,
                    0,
                    ulCtrlSyms,
                    false,
                    withUlData,
                    false,
                    ulOss.str());
    if (IsStatusFailure())
    {
        return;
    }

    // Now schedule the DL phase of the same F slot with active DL traffic.
    fx.schedSapUser.ClearCaptured();
    fx.EnqueueDlData(1, 100000);
    NrMacSchedSapProvider::SchedDlTriggerReqParameters dlTrigger{};
    dlTrigger.m_snfSf = sfn;
    dlTrigger.m_slotType = LteNrTddSlotType::F;
    fx.sched->DoSchedDlTriggerReq(dlTrigger);

    NS_TEST_ASSERT_MSG_EQ(fx.schedSapUser.GetCaptured().size(),
                          1u,
                          "Expected one DL SchedConfigInd for F slot");
    const SlotAllocInfo dlSlotAlloc = fx.schedSapUser.GetCaptured().back();

    std::ostringstream dlOss;
    dlOss << m_scheduler << " F-slot DL phase (symPerSlot=" << symbolsPerSlot
          << ", dlCtrl=" << +dlCtrlSyms << ", ulCtrl=" << +ulCtrlSyms << ", ulData=" << withUlData
          << ")";
    VerifySlotAlloc(dlSlotAlloc,
                    symbolsPerSlot,
                    dlCtrlSyms,
                    0,
                    !withUlData,
                    false,
                    false,
                    dlOss.str());
    if (IsStatusFailure())
    {
        return;
    }

    // Merge UL and DL phases just like NrGnbPhy::SetSlotAllocInfo() does and verify full-slot
    // non-overlap across [0, symbolsPerSlot).
    SlotAllocInfo merged = ulSlotAlloc;
    merged.Merge(dlSlotAlloc);

    std::ostringstream mergedOss;
    mergedOss << m_scheduler << " F-slot merged (symPerSlot=" << symbolsPerSlot
              << ", dlCtrl=" << +dlCtrlSyms << ", ulCtrl=" << +ulCtrlSyms
              << ", ulData=" << withUlData << ")";
    VerifySlotAlloc(merged,
                    symbolsPerSlot,
                    dlCtrlSyms,
                    ulCtrlSyms,
                    !withUlData,
                    withUlData,
                    false,
                    mergedOss.str());
    if (IsStatusFailure())
    {
        return;
    }
    NS_TEST_ASSERT_MSG_EQ(merged.m_numSymAlloc,
                          symbolsPerSlot,
                          mergedOss.str() << ": saturated F slot should utilize all slot symbols");
}

void
NrSchedUlCtrlSymbolsTestCase::DoRun()
{
    // 1. Regression baseline: 1-symbol UL CTRL (PUCCH Format 0/2 single-symbol) across S, UL
    //    (idle, data, data+SRS), and F slots (paired ScheduleUl + ScheduleDl + Merge).
    CheckSSlot(14, 1, 1, false);
    if (IsStatusFailure())
    {
        return;
    }
    CheckSSlot(14, 1, 1, true);
    if (IsStatusFailure())
    {
        return;
    }
    CheckUlSlot(14, 1, false, false);
    if (IsStatusFailure())
    {
        return;
    }
    CheckUlSlot(14, 1, true, false);
    if (IsStatusFailure())
    {
        return;
    }
    CheckUlSlot(14, 1, true, true);
    if (IsStatusFailure())
    {
        return;
    }
    CheckFSlot(14, 1, 1, false);
    if (IsStatusFailure())
    {
        return;
    }
    CheckFSlot(14, 1, 1, true);
    if (IsStatusFailure())
    {
        return;
    }

    // 2. Extended CP (12 symbols/slot, TS 38.211 Table 4.3.2-2) S-slot with 2-symbol UL CTRL:
    //    executed before 14-symbol UlCtrlSymbols >= 2 cases so the unfixed GetSymbolsPerSlot() - 1
    //    bug fails cleanly via test assertion (exit code 1) instead of aborting in
    //    ResourceAssignmentMatrix.
    CheckSSlot(12, 1, 2, true);
    if (IsStatusFailure())
    {
        return;
    }

    // 3. Normal CP (14 symbols/slot, TS 38.211 Table 4.3.2-1) S slots for UlCtrlSymbols = 2..4
    //    (2-symbol short PUCCH Format 0/2 and 3/4-symbol multi-symbol UL CTRL), both idle and
    //    with saturated DL data, plus 2-symbol DL CTRL + 2-symbol UL CTRL.
    for (uint8_t ulCtrl : {2, 3, 4})
    {
        CheckSSlot(14, 1, ulCtrl, false);
        if (IsStatusFailure())
        {
            return;
        }
        CheckSSlot(14, 1, ulCtrl, true);
        if (IsStatusFailure())
        {
            return;
        }
    }
    CheckSSlot(14, 2, 2, true);
    if (IsStatusFailure())
    {
        return;
    }

    // 4. Normal CP (14 symbols/slot) UL slots via ScheduleUl() for UlCtrlSymbols = 2..4
    //    (idle, saturated UL data, and UL data + SRS with 2-symbol UL CTRL).
    for (uint8_t ulCtrl : {2, 3, 4})
    {
        CheckUlSlot(14, ulCtrl, false, false);
        if (IsStatusFailure())
        {
            return;
        }
        CheckUlSlot(14, ulCtrl, true, false);
        if (IsStatusFailure())
        {
            return;
        }
    }
    CheckUlSlot(14, 2, true, true);
    if (IsStatusFailure())
    {
        return;
    }

    // 5. Normal CP (14 symbols/slot) F slots via paired ScheduleUl() + ScheduleDl() and
    //    SlotAllocInfo::Merge() for UlCtrlSymbols = 2..4 and (DlCtrl=2, UlCtrl=2).
    for (uint8_t ulCtrl : {2, 3, 4})
    {
        CheckFSlot(14, 1, ulCtrl, false);
        if (IsStatusFailure())
        {
            return;
        }
        CheckFSlot(14, 1, ulCtrl, true);
        if (IsStatusFailure())
        {
            return;
        }
    }
    CheckFSlot(14, 2, 2, false);
    if (IsStatusFailure())
    {
        return;
    }
    CheckFSlot(14, 2, 2, true);
    if (IsStatusFailure())
    {
        return;
    }

    // 6. Extended CP (12 symbols/slot) UL and F slots with 2-symbol UL CTRL to ensure
    //    ScheduleUl() uses GetSymbolsPerSlot() - m_ulCtrlSymbols rather than hardcoded 14.
    CheckUlSlot(12, 2, true, false);
    if (IsStatusFailure())
    {
        return;
    }
    CheckFSlot(12, 1, 2, false);
    if (IsStatusFailure())
    {
        return;
    }
    CheckFSlot(12, 1, 2, true);
}

class NrTestSchedSuite : public TestSuite
{
  public:
    NrTestSchedSuite()
        : TestSuite("nr-test-sched", Type::SYSTEM)
    {
        AddTestCase(new NrSchedGeneralTestCase("ns3::NrMacSchedulerTdmaRR", "TdmaRR test"),
                    Duration::QUICK);
        AddTestCase(new NrSchedGeneralTestCase("ns3::NrMacSchedulerTdmaPF", "TdmaPF test"),
                    Duration::QUICK);
        AddTestCase(new NrSchedGeneralTestCase("ns3::NrMacSchedulerOfdmaRR", "OfdmaRR test"),
                    Duration::QUICK);
        AddTestCase(new NrSchedGeneralTestCase("ns3::NrMacSchedulerOfdmaPF", "OfdmaPF test"),
                    Duration::QUICK);
        AddTestCase(new NrSchedUlCtrlSymbolsTestCase("ns3::NrMacSchedulerTdmaRR",
                                                     "TdmaRR UL CTRL symbol placement test"),
                    Duration::QUICK);
        AddTestCase(new NrSchedUlCtrlSymbolsTestCase("ns3::NrMacSchedulerOfdmaRR",
                                                     "OfdmaRR UL CTRL symbol placement test"),
                    Duration::QUICK);
    }
};

static NrTestSchedSuite nrSchedTestSuite; //!< Nr scheduler test suite

} // namespace ns3
