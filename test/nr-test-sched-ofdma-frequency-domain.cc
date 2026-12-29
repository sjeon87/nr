// Copyright (c) 2025 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/matrix-array.h"
#include "ns3/nr-eesm-ir-t1.h"
#include "ns3/nr-eesm-ir-t2.h"
#include "ns3/nr-lte-mi-error-model.h"
#include "ns3/nr-mac-sched-sap.h"
#include "ns3/nr-mac-scheduler-cqi-management.h"
#include "ns3/nr-mac-scheduler-ofdma-pf.h"
#include "ns3/nr-mac-scheduler-ofdma-qos.h"
#include "ns3/nr-mac-scheduler-ofdma-rr.h"
#include "ns3/nr-mac-scheduler-ofdma.h"
#include "ns3/nr-mac-scheduler-ue-info-pf.h"
#include "ns3/nr-mac-scheduler-ue-info-qos.h"
#include "ns3/nr-mac-short-bsr-ce.h"
#include "ns3/object-factory.h"
#include "ns3/simulator.h"
#include "ns3/string.h"
#include "ns3/test.h"
#include "ns3/type-id.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <iterator>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/wait.h>
#include <unistd.h>
#define NR_OFDMA_SCHED_TEST_HAS_FORK 1
#endif

/**
 * @file nr-test-sched-ofdma-frequency-domain.cc
 * @ingroup test
 *
 * @brief The class tests OFDMA frequency-domain schedulers
 */
namespace ns3
{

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

class TestSchedSymPerBeamSapUser : public NrMacSchedSapUser
{
  public:
    TestSchedSymPerBeamSapUser()
        : NrMacSchedSapUser()
    {
    }

    void SchedConfigInd(const struct SchedConfigIndParameters& params) override
    {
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
};

/**
 * @brief TestSched testcase
 */
class NrSchedOfdmaMcsTestCase : public TestCase
{
  public:
    static std::string GetTestName(std::string mcsCsiSource, std::vector<uint8_t> sbCqis)
    {
        std::stringstream ss;
        ss << "Scheduling with McsCsiSource=" << mcsCsiSource << " and sbCqis=[";
        for (auto cqi : sbCqis)
        {
            ss << std::to_string(cqi) << ",";
        }
        ss << "]";
        return ss.str();
    }

    /**
     * @brief Create NrSchedOfdmaMcsTestCase
     * @param scheduler Scheduler to test
     * @param name Name of the test
     */
    NrSchedOfdmaMcsTestCase(std::string mcsCsiSource,
                            uint32_t tbs,
                            std::set<uint16_t> scheduledRbgSet,
                            std::vector<uint8_t> sbCqis)
        : TestCase(GetTestName(mcsCsiSource, sbCqis)),
          m_mcsCsiSource(mcsCsiSource),
          m_expectedTbSize(tbs),
          m_scheduledRbgSet(scheduledRbgSet),
          m_sbCqis(sbCqis)
    {
    }

  protected:
    void AddOneUser(uint16_t rnti, uint16_t sector, const Ptr<NrMacSchedulerNs3>& sched);
    void LcConfig(uint16_t rnti, uint64_t bytes, const Ptr<NrMacSchedulerNs3>& sched);
    void SetUserData(uint16_t rnti, uint64_t bytes, const Ptr<NrMacSchedulerNs3>& sched);

  private:
    void DoRun() override;
    std::string m_mcsCsiSource{};
    uint32_t m_expectedTbSize{};
    std::set<uint16_t> m_scheduledRbgSet{};
    std::vector<uint8_t> m_sbCqis{};
};

void
NrSchedOfdmaMcsTestCase::AddOneUser(uint16_t rnti,
                                    uint16_t sector,
                                    const Ptr<NrMacSchedulerNs3>& sched)
{
    NrMacCschedSapProvider::CschedUeConfigReqParameters params;
    params.m_rnti = rnti;
    params.m_beamId = BeamId(sector, 120.0);
    sched->DoCschedUeConfigReq(params);
}

void
NrSchedOfdmaMcsTestCase::LcConfig(uint16_t rnti,
                                  uint64_t bytes,
                                  const Ptr<NrMacSchedulerNs3>& sched)
{
    // Create standard LCGs and LCs
    NrMacCschedSapProvider::CschedLcConfigReqParameters params;
    nr::LogicalChannelConfigListElement_s lc;
    params.m_rnti = rnti;
    params.m_reconfigureFlag = false;
    lc.m_direction = nr::LogicalChannelConfigListElement_s::Direction_e::DIR_BOTH;
    lc.m_qosBearerType = nr::LogicalChannelConfigListElement_s::QosBearerType_e::QBT_NON_GBR;
    lc.m_fiveQi = 9;
    for (size_t i = 0; i < 4; i++)
    {
        lc.m_logicalChannelGroup = i;
        lc.m_logicalChannelIdentity = i;
        params.m_logicalChannelConfigList.emplace_back(lc);
    }
    sched->DoCschedLcConfigReq(params);
    SetUserData(rnti, bytes, sched);

    // Set CQI
    struct DlCqiInfo cqiInfo;
    cqiInfo.m_rnti = rnti;
    cqiInfo.m_wbCqi = std::accumulate(m_sbCqis.begin(), m_sbCqis.end(), 0) / m_sbCqis.size();
    cqiInfo.m_sbCqis = m_sbCqis;
    NrMacSchedSapProvider::SchedDlCqiInfoReqParameters schedDlCqiInfoReqParameters{};
    schedDlCqiInfoReqParameters.m_cqiList.push_back(cqiInfo);
    sched->DoSchedDlCqiInfoReq(schedDlCqiInfoReqParameters);
}

void
NrSchedOfdmaMcsTestCase::SetUserData(uint16_t rnti,
                                     uint64_t bytes,
                                     const Ptr<NrMacSchedulerNs3>& sched)
{
    // Notify scheduler of DL data in LC3 buffer
    NrMacSchedSapProvider::SchedDlRlcBufferReqParameters paramsData{};
    paramsData.m_rnti = rnti;
    paramsData.m_logicalChannelIdentity = 3;
    paramsData.m_rlcRetransmissionQueueSize = 0;
    paramsData.m_rlcTransmissionQueueSize = bytes;
    sched->DoSchedDlRlcBufferReq(paramsData);
}

void
NrSchedOfdmaMcsTestCase::DoRun()
{
    Config::SetDefault("ns3::NrPmSearch::SubbandSize", UintegerValue(1));
    Config::SetDefault("ns3::NrMacSchedulerNs3::McsCsiSource", StringValue(m_mcsCsiSource));
    Ptr<NrMacSchedulerOfdma> scheduler = CreateObject<NrMacSchedulerOfdmaRR>();

    // Create and configure SAPs
    NrMacCschedSapUser* cSchedSapUser = new TestCschedSapUser();
    NrMacSchedSapUser* schedSapUser = new TestSchedSymPerBeamSapUser();
    scheduler->SetMacCschedSapUser(cSchedSapUser);
    scheduler->SetMacSchedSapUser(schedSapUser);

    // Configure bandwidth in RBGs
    NrMacCschedSapProvider::CschedCellConfigReqParameters cellConfigReqParameters{};
    cellConfigReqParameters.m_dlBandwidth = 10;
    cellConfigReqParameters.m_ulBandwidth = 10;
    scheduler->DoCschedCellConfigReq(cellConfigReqParameters);

    // Create and configure dlAmc
    Ptr<NrAmc> dlAmc = CreateObject<NrAmc>();
    scheduler->InstallDlAmc(dlAmc);

    // Active UE and beam map
    NrMacSchedulerNs3::ActiveUeMap activeDl;
    NrMacSchedulerNs3::BeamSymbolMap beamSymbolMap;

    // Create RNTI 1000, beam in sector 0, with 10000 bytes of fake data, with WBCQI 9
    AddOneUser(1000, 0, scheduler);
    LcConfig(1000, 10000, scheduler);

    // Schedule (all symbols should go to that beam)
    activeDl.clear();
    auto symAvail = 12;
    scheduler->ComputeActiveUe(&activeDl,
                               &NrMacSchedulerUeInfo::GetDlLCG,
                               &NrMacSchedulerUeInfo::GetDlHarqVector,
                               "DL");
    // Let scheduler schedule RBGs, based on different
    // MCS approximations from WB or sub-band CQI
    auto scheduled = scheduler->AssignDLRBG(symAvail, activeDl);

    // Check if the expected TB size was assigned
    const auto ueInfo = activeDl.begin()->second.front().first;
    NS_TEST_EXPECT_MSG_EQ(ueInfo->m_dlTbSize, m_expectedTbSize, "Wrong TB size");

    // Check if expected RBGs were scheduled
    std::set<uint16_t> scheduledRbgSet(ueInfo->m_dlRBG.begin(), ueInfo->m_dlRBG.end());

    auto computeDifference = [](const std::set<uint16_t>& a, const std::set<uint16_t>& b) {
        std::set<uint16_t> diff;
        std::set_difference(a.begin(),
                            a.end(),
                            b.begin(),
                            b.end(),
                            std::inserter(diff, diff.begin()));
        return diff;
    };

    std::stringstream ss;
    auto missing = computeDifference(m_scheduledRbgSet, scheduledRbgSet);
    auto unexpected = computeDifference(scheduledRbgSet, m_scheduledRbgSet);

    if (!unexpected.empty())
    {
        ss << "Unexpected RBGs scheduled:";
        for (uint16_t rbg : unexpected)
        {
            ss << " " << rbg;
        }
        ss << ".";
    }

    if (!missing.empty())
    {
        ss << "Expected RBGs missing:";
        for (uint16_t rbg : missing)
        {
            ss << " " << rbg;
        }
        ss << ".";
    }

    NS_TEST_EXPECT_MSG_EQ(unexpected.empty() && missing.empty(), true, ss.str());

    delete schedSapUser;
    delete cSchedSapUser;
    Simulator::Destroy();
}

/**
 * @brief Probe subclass of NrMacSchedulerOfdmaPF that records created UE info pointers.
 */
class NrSchedOfdmaDivProbePf : public NrMacSchedulerOfdmaPF
{
  public:
    /**
     * @brief Get the TypeId of NrSchedOfdmaDivProbePf.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::NrSchedOfdmaDivProbePf")
                                .SetParent<NrMacSchedulerOfdmaPF>()
                                .AddConstructor<NrSchedOfdmaDivProbePf>();
        return tid;
    }

    /**
     * @brief Retrieve the recorded PF UE representation for an RNTI.
     *
     * @param rnti UE RNTI.
     * @return Shared pointer to NrMacSchedulerUeInfoPF, or nullptr if unknown.
     */
    std::shared_ptr<NrMacSchedulerUeInfoPF> GetUeInfo(uint16_t rnti) const
    {
        auto it = m_ueInfos.find(rnti);
        return (it != m_ueInfos.end()) ? it->second : nullptr;
    }

  protected:
    std::shared_ptr<NrMacSchedulerUeInfo> CreateUeRepresentation(
        const NrMacCschedSapProvider::CschedUeConfigReqParameters& params) const override
    {
        auto ue = NrMacSchedulerOfdmaPF::CreateUeRepresentation(params);
        m_ueInfos[params.m_rnti] = std::dynamic_pointer_cast<NrMacSchedulerUeInfoPF>(ue);
        return ue;
    }

    void DoDispose() override
    {
        m_ueInfos.clear();
        NrMacSchedulerOfdmaPF::DoDispose();
    }

  private:
    mutable std::unordered_map<uint16_t, std::shared_ptr<NrMacSchedulerUeInfoPF>>
        m_ueInfos; ///< Recorded PF UE info map keyed by RNTI
};

NS_OBJECT_ENSURE_REGISTERED(NrSchedOfdmaDivProbePf);

/**
 * @brief Probe subclass of NrMacSchedulerOfdmaQos that records created UE info pointers.
 */
class NrSchedOfdmaDivProbeQos : public NrMacSchedulerOfdmaQos
{
  public:
    /**
     * @brief Get the TypeId of NrSchedOfdmaDivProbeQos.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::NrSchedOfdmaDivProbeQos")
                                .SetParent<NrMacSchedulerOfdmaQos>()
                                .AddConstructor<NrSchedOfdmaDivProbeQos>();
        return tid;
    }

    /**
     * @brief Retrieve the recorded QoS UE representation for an RNTI.
     *
     * @param rnti UE RNTI.
     * @return Shared pointer to NrMacSchedulerUeInfoQos, or nullptr if unknown.
     */
    std::shared_ptr<NrMacSchedulerUeInfoQos> GetUeInfo(uint16_t rnti) const
    {
        auto it = m_ueInfos.find(rnti);
        return (it != m_ueInfos.end()) ? it->second : nullptr;
    }

  protected:
    std::shared_ptr<NrMacSchedulerUeInfo> CreateUeRepresentation(
        const NrMacCschedSapProvider::CschedUeConfigReqParameters& params) const override
    {
        auto ue = NrMacSchedulerOfdmaQos::CreateUeRepresentation(params);
        m_ueInfos[params.m_rnti] = std::dynamic_pointer_cast<NrMacSchedulerUeInfoQos>(ue);
        return ue;
    }

    void DoDispose() override
    {
        m_ueInfos.clear();
        NrMacSchedulerOfdmaQos::DoDispose();
    }

  private:
    mutable std::unordered_map<uint16_t, std::shared_ptr<NrMacSchedulerUeInfoQos>>
        m_ueInfos; ///< Recorded QoS UE info map keyed by RNTI
};

NS_OBJECT_ENSURE_REGISTERED(NrSchedOfdmaDivProbeQos);

namespace
{

/**
 * @brief Run @p fn in a forked child process (on POSIX) so NS_ASSERT_MSG aborts are
 *        reported as clean test failures instead of aborting test-runner.
 *
 * @param fn Test body taking a failure-detail output string and returning true on pass.
 * @param outcome Human-readable termination summary populated on return.
 * @return True if @p fn completed without crashing and returned true.
 */
bool
RunIsolatedOfdmaCheck(const std::function<bool(std::string*)>& fn, std::string* outcome)
{
#ifdef NR_OFDMA_SCHED_TEST_HAS_FORK
    std::cout.flush();
    std::cerr.flush();
    std::clog.flush();
    std::fflush(nullptr);
    int pipeFd[2] = {-1, -1};
    if (pipe(pipeFd) != 0)
    {
        *outcome = "pipe failed";
        return false;
    }
    const pid_t pid = fork();
    if (pid < 0)
    {
        close(pipeFd[0]);
        close(pipeFd[1]);
        *outcome = "fork failed";
        return false;
    }
    if (pid == 0)
    {
        close(pipeFd[0]);
        std::string childErr;
        const bool ok = fn(&childErr);
        if (!ok && !childErr.empty())
        {
            [[maybe_unused]] const ssize_t written =
                write(pipeFd[1], childErr.data(), childErr.size());
        }
        close(pipeFd[1]);
        _exit(ok ? 0 : 2);
    }
    close(pipeFd[1]);
    std::string childMsg;
    char buf[256];
    ssize_t nRead = 0;
    while ((nRead = read(pipeFd[0], buf, sizeof(buf))) > 0)
    {
        childMsg.append(buf, static_cast<std::size_t>(nRead));
    }
    close(pipeFd[0]);

    int status = 0;
    if (waitpid(pid, &status, 0) != pid)
    {
        *outcome = "waitpid failed";
        return false;
    }
    std::ostringstream oss;
    if (WIFEXITED(status))
    {
        if (WEXITSTATUS(status) == 0)
        {
            *outcome = "ok";
            return true;
        }
        oss << "exited with status " << WEXITSTATUS(status);
        if (!childMsg.empty())
        {
            oss << ": " << childMsg;
        }
        *outcome = oss.str();
        return false;
    }
    if (WIFSIGNALED(status))
    {
        oss << "terminated by signal " << WTERMSIG(status);
    }
    else
    {
        oss << "terminated abnormally";
    }
    *outcome = oss.str();
    return false;
#else
    std::string err;
    const bool ok = fn(&err);
    *outcome = ok ? "ok" : (err.empty() ? "check returned false" : err);
    return ok;
#endif
}

/**
 * @brief Configurable mock NrMacSchedSapUser that records emitted slot allocations.
 */
class OfdmaDivMockSchedSapUser : public NrMacSchedSapUser
{
  public:
    /**
     * @brief Constructor.
     *
     * @param numRbPerRbg Number of RBs per RBG.
     * @param symbolsPerSlot Total OFDM symbols per slot.
     */
    OfdmaDivMockSchedSapUser(uint32_t numRbPerRbg, uint32_t symbolsPerSlot)
        : m_numRbPerRbg(numRbPerRbg),
          m_symbolsPerSlot(symbolsPerSlot)
    {
    }

    /**
     * @brief Update the number of OFDM symbols per slot reported to the scheduler.
     *
     * @param symbolsPerSlot New symbols per slot value.
     */
    void SetSymbolsPerSlot(uint32_t symbolsPerSlot)
    {
        m_symbolsPerSlot = symbolsPerSlot;
    }

    /**
     * @brief Clear recorded slot allocation history.
     */
    void ClearLastAlloc()
    {
        m_lastSlotAlloc = SlotAllocInfo(SfnSf());
        m_hasAlloc = false;
    }

    /**
     * @brief Return all DATA DCIs of the requested direction from the last SchedConfigInd.
     *
     * @param fmt DCI direction (DL or UL).
     * @return Vector of matching DATA DCI pointers.
     */
    std::vector<std::shared_ptr<DciInfoElementTdma>> GetLastDataDcis(
        DciInfoElementTdma::DciFormat fmt) const
    {
        std::vector<std::shared_ptr<DciInfoElementTdma>> dcis;
        if (!m_hasAlloc)
        {
            return dcis;
        }
        for (const auto& alloc : m_lastSlotAlloc.m_varTtiAllocInfo)
        {
            if (alloc.m_dci && alloc.m_dci->m_type == DciInfoElementTdma::DATA &&
                alloc.m_dci->m_format == fmt)
            {
                dcis.push_back(alloc.m_dci);
            }
        }
        return dcis;
    }

    void SchedConfigInd(const struct SchedConfigIndParameters& params) override
    {
        m_lastSlotAlloc = params.m_slotAllocInfo;
        m_hasAlloc = true;
    }

    Ptr<const SpectrumModel> GetSpectrumModel() const override
    {
        return nullptr;
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return m_numRbPerRbg;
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

    void BuildRarList(SlotAllocInfo& allocInfo) override
    {
    }

  private:
    uint32_t m_numRbPerRbg;                   ///< RBs per RBG reported to the scheduler
    uint32_t m_symbolsPerSlot;                ///< Symbols per slot reported to the scheduler
    SlotAllocInfo m_lastSlotAlloc{SfnSf()};   ///< Last slot allocation received
    bool m_hasAlloc{false};                   ///< Whether SchedConfigInd has been called
};

/**
 * @brief RAII harness owning SAP mocks and a probe OFDMA scheduler so ns-3 objects are
 *        always disposed and destroyed before stack mocks leave scope.
 *
 * @tparam SchedT Probe scheduler class (NrSchedOfdmaDivProbePf or NrSchedOfdmaDivProbeQos).
 */
template <typename SchedT>
struct OfdmaDivRig
{
    TestCschedSapUser cschedUser;          ///< Mock CSCHED SAP user (destroyed after scheduler)
    OfdmaDivMockSchedSapUser schedUser;    ///< Mock SCHED SAP user (destroyed after scheduler)
    Ptr<SchedT> sched;                     ///< OFDMA probe scheduler under test
    Ptr<NrAmc> dlAmc;                      ///< Downlink AMC instance
    Ptr<NrAmc> ulAmc;                      ///< Uplink AMC instance

    /**
     * @brief Construct and configure the OFDMA scheduler harness.
     *
     * @param bwRbgs Cell bandwidth in RBGs (both DL and UL).
     * @param numRbPerRbg Number of RBs per RBG.
     * @param symbolsPerSlot Initial symbols per slot.
     * @param symPerBeamType SymPerBeamType attribute string.
     * @param useEesm True for NrEesmIrT1, false for NrLteMiErrorModel.
     */
    OfdmaDivRig(uint16_t bwRbgs,
                uint32_t numRbPerRbg,
                uint32_t symbolsPerSlot,
                const std::string& symPerBeamType = "LOAD_BASED",
                bool useEesm = true)
        : schedUser(numRbPerRbg, symbolsPerSlot)
    {
        sched = CreateObject<SchedT>();
        sched->SetAttribute("McsCsiSource", StringValue("WIDEBAND_MCS"));
        sched->SetAttribute("SymPerBeamType", StringValue(symPerBeamType));
        sched->SetAttribute("FixedMcsDl", BooleanValue(false));
        sched->SetAttribute("FixedMcsUl", BooleanValue(false));
        sched->SetAttribute("StartingMcsDl", UintegerValue(0));
        sched->SetAttribute("StartingMcsUl", UintegerValue(0));
        sched->SetAttribute("DlCtrlSymbols", UintegerValue(1));
        sched->SetAttribute("UlCtrlSymbols", UintegerValue(1));
        sched->SetAttribute("EnableSrsInUlSlots", BooleanValue(false));
        sched->SetAttribute("EnableSrsInFSlots", BooleanValue(false));
        sched->SetMacCschedSapUser(&cschedUser);
        sched->SetMacSchedSapUser(&schedUser);

        NrMacCschedSapProvider::CschedCellConfigReqParameters cellCfg{};
        cellCfg.m_dlBandwidth = bwRbgs;
        cellCfg.m_ulBandwidth = bwRbgs;
        sched->DoCschedCellConfigReq(cellCfg);

        const TypeId emTid =
            useEesm ? NrEesmIrT1::GetTypeId() : NrLteMiErrorModel::GetTypeId();
        dlAmc = CreateObject<NrAmc>();
        dlAmc->SetAttribute("ErrorModelType", TypeIdValue(emTid));
        ulAmc = CreateObject<NrAmc>();
        ulAmc->SetAttribute("ErrorModelType", TypeIdValue(emTid));
        sched->InstallDlAmc(dlAmc);
        sched->InstallUlAmc(ulAmc);
    }

    /**
     * @brief Dispose the scheduler and destroy simulator state before stack mocks unwind.
     */
    ~OfdmaDivRig()
    {
        if (sched)
        {
            sched->Dispose();
            sched = nullptr;
        }
        dlAmc = nullptr;
        ulAmc = nullptr;
        Simulator::Destroy();
    }

    /**
     * @brief Register a UE on a given beam sector with LC 3 configured for a chosen 5QI.
     *
     * @param rnti UE RNTI.
     * @param sector Beam sector index.
     * @param fiveQi 5QI value for logical channels (default 9).
     */
    void AddUe(uint16_t rnti, uint16_t sector, uint8_t fiveQi = 9)
    {
        NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
        ueCfg.m_rnti = rnti;
        ueCfg.m_beamId = BeamId(sector, 120.0);
        sched->DoCschedUeConfigReq(ueCfg);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcCfg{};
        lcCfg.m_rnti = rnti;
        lcCfg.m_reconfigureFlag = false;
        nr::LogicalChannelConfigListElement_s lc{};
        lc.m_direction = nr::LogicalChannelConfigListElement_s::Direction_e::DIR_BOTH;
        lc.m_fiveQi = fiveQi;
        for (uint8_t i = 0; i < 4; ++i)
        {
            lc.m_logicalChannelGroup = i;
            lc.m_logicalChannelIdentity = i;
            lcCfg.m_logicalChannelConfigList.emplace_back(lc);
        }
        sched->DoCschedLcConfigReq(lcCfg);
    }

    /**
     * @brief Set DL RLC transmission buffer size on LC 3 for a UE.
     *
     * @param rnti UE RNTI.
     * @param bytes Pending transmission queue bytes.
     */
    void SetDlBuffer(uint16_t rnti, uint32_t bytes)
    {
        NrMacSchedSapProvider::SchedDlRlcBufferReqParameters buf{};
        buf.m_rnti = rnti;
        buf.m_logicalChannelIdentity = 3;
        buf.m_rlcTransmissionQueueSize = bytes;
        buf.m_rlcRetransmissionQueueSize = 0;
        buf.m_rlcStatusPduSize = 0;
        sched->DoSchedDlRlcBufferReq(buf);
    }

    /**
     * @brief Report a wideband DL CQI for a UE.
     *
     * @param rnti UE RNTI.
     * @param wbCqi Wideband CQI index (0..15).
     */
    void SetDlCqi(uint16_t rnti, uint8_t wbCqi)
    {
        DlCqiInfo cqi{};
        cqi.m_rnti = rnti;
        cqi.m_wbCqi = wbCqi;
        NrMacSchedSapProvider::SchedDlCqiInfoReqParameters req{};
        req.m_cqiList.push_back(cqi);
        sched->DoSchedDlCqiInfoReq(req);
    }

    /**
     * @brief Set UL BSR buffer occupancy on LCG 3 for a UE.
     *
     * @param rnti UE RNTI.
     * @param bytes Desired pending UL bytes.
     */
    void SetUlBuffer(uint16_t rnti, uint64_t bytes)
    {
        MacCeElement bsr{};
        bsr.m_rnti = rnti;
        bsr.m_macCeType = MacCeElement::BSR;
        bsr.m_macCeValue.m_bufferStatus = {0, 0, 0, NrMacShortBsrCe::FromBytesToLevel(bytes)};
        NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters req{};
        req.m_macCeList.push_back(bsr);
        sched->DoSchedUlMacCtrlInfoReq(req);
    }

    /**
     * @brief Set UL MCS and keep the UL CQI timer alive for a UE.
     *
     * @param rnti UE RNTI.
     * @param mcs Target UL MCS index.
     */
    void SetUlMcs(uint16_t rnti, uint8_t mcs)
    {
        auto ue = sched->GetUeInfo(rnti);
        NS_ABORT_IF(!ue);
        ue->m_ulMcs = mcs;
        ue->m_ulCqi.m_timer = 1000;
    }

    /**
     * @brief Trigger a DL scheduling slot and return emitted DL DATA DCIs.
     *
     * @param slotIndex Monotonic slot counter (numerology 0).
     * @return Vector of DL DATA DCIs produced in this slot.
     */
    std::vector<std::shared_ptr<DciInfoElementTdma>> StepDlSlot(uint32_t slotIndex)
    {
        schedUser.ClearLastAlloc();
        NrMacSchedSapProvider::SchedDlTriggerReqParameters trig{};
        trig.m_snfSf = SfnSf(static_cast<uint16_t>(slotIndex / 10),
                             static_cast<uint8_t>(slotIndex % 10),
                             0,
                             0);
        trig.m_slotType = LteNrTddSlotType::DL;
        sched->DoSchedDlTriggerReq(trig);
        return schedUser.GetLastDataDcis(DciInfoElementTdma::DL);
    }

    /**
     * @brief Trigger a UL scheduling slot and return emitted UL DATA DCIs.
     *
     * @param slotIndex Monotonic slot counter (numerology 0).
     * @return Vector of UL DATA DCIs produced in this slot.
     */
    std::vector<std::shared_ptr<DciInfoElementTdma>> StepUlSlot(uint32_t slotIndex)
    {
        schedUser.ClearLastAlloc();
        NrMacSchedSapProvider::SchedUlTriggerReqParameters trig{};
        trig.m_snfSf = SfnSf(static_cast<uint16_t>(slotIndex / 10),
                             static_cast<uint8_t>(slotIndex % 10),
                             0,
                             0);
        trig.m_slotType = LteNrTddSlotType::UL;
        sched->DoSchedUlTriggerReq(trig);
        return schedUser.GetLastDataDcis(DciInfoElementTdma::UL);
    }
};

/**
 * @brief Verify that all DL throughput metrics on a PF or QoS UE info are finite and non-negative.
 *
 * @tparam UeInfoT NrMacSchedulerUeInfoPF or NrMacSchedulerUeInfoQos.
 * @param ue UE info pointer.
 * @param requirePositiveAvg True to require strictly positive avg and lastAvg throughput.
 * @param errOut Optional diagnostic string populated on failure.
 * @return True if all metric checks pass.
 */
template <typename UeInfoT>
bool
CheckDlMetricsFinite(const std::shared_ptr<UeInfoT>& ue,
                     bool requirePositiveAvg,
                     std::string* errOut)
{
    if (!ue)
    {
        if (errOut)
        {
            *errOut = "null UE info pointer";
        }
        return false;
    }
    const bool finiteOk = std::isfinite(ue->m_potentialTputDl) && ue->m_potentialTputDl >= 0.0 &&
                          std::isfinite(ue->m_currTputDl) && ue->m_currTputDl >= 0.0 &&
                          std::isfinite(ue->m_avgTputDl) && ue->m_avgTputDl >= 0.0 &&
                          std::isfinite(ue->m_lastAvgTputDl) && ue->m_lastAvgTputDl >= 0.0;
    if (!finiteOk)
    {
        if (errOut)
        {
            std::ostringstream oss;
            oss << "RNTI " << ue->m_rnti << " non-finite/negative DL metrics: pot="
                << ue->m_potentialTputDl << " curr=" << ue->m_currTputDl
                << " avg=" << ue->m_avgTputDl << " lastAvg=" << ue->m_lastAvgTputDl;
            *errOut = oss.str();
        }
        return false;
    }
    if (requirePositiveAvg && !(ue->m_avgTputDl > 0.0 && ue->m_lastAvgTputDl > 0.0))
    {
        if (errOut)
        {
            std::ostringstream oss;
            oss << "RNTI " << ue->m_rnti << " expected positive DL avg metrics, got avg="
                << ue->m_avgTputDl << " lastAvg=" << ue->m_lastAvgTputDl;
            *errOut = oss.str();
        }
        return false;
    }
    return true;
}

/**
 * @brief Verify that all UL throughput metrics on a PF or QoS UE info are finite and non-negative.
 *
 * @tparam UeInfoT NrMacSchedulerUeInfoPF or NrMacSchedulerUeInfoQos.
 * @param ue UE info pointer.
 * @param requirePositiveAvg True to require strictly positive avg and lastAvg throughput.
 * @param errOut Optional diagnostic string populated on failure.
 * @return True if all metric checks pass.
 */
template <typename UeInfoT>
bool
CheckUlMetricsFinite(const std::shared_ptr<UeInfoT>& ue,
                     bool requirePositiveAvg,
                     std::string* errOut)
{
    if (!ue)
    {
        if (errOut)
        {
            *errOut = "null UE info pointer";
        }
        return false;
    }
    const bool finiteOk = std::isfinite(ue->m_potentialTputUl) && ue->m_potentialTputUl >= 0.0 &&
                          std::isfinite(ue->m_currTputUl) && ue->m_currTputUl >= 0.0 &&
                          std::isfinite(ue->m_avgTputUl) && ue->m_avgTputUl >= 0.0 &&
                          std::isfinite(ue->m_lastAvgTputUl) && ue->m_lastAvgTputUl >= 0.0;
    if (!finiteOk)
    {
        if (errOut)
        {
            std::ostringstream oss;
            oss << "RNTI " << ue->m_rnti << " non-finite/negative UL metrics: pot="
                << ue->m_potentialTputUl << " curr=" << ue->m_currTputUl
                << " avg=" << ue->m_avgTputUl << " lastAvg=" << ue->m_lastAvgTputUl;
            *errOut = oss.str();
        }
        return false;
    }
    if (requirePositiveAvg && !(ue->m_avgTputUl > 0.0 && ue->m_lastAvgTputUl > 0.0))
    {
        if (errOut)
        {
            std::ostringstream oss;
            oss << "RNTI " << ue->m_rnti << " expected positive UL avg metrics, got avg="
                << ue->m_avgTputUl << " lastAvg=" << ue->m_lastAvgTputUl;
            *errOut = oss.str();
        }
        return false;
    }
    return true;
}

} // namespace

/**
 * @brief Regression test suite case covering all three OFDMA division-by-zero and QoS
 *        zero-weight defects (3GPP TS 38.321 Sec. 5.3, Sec. 5.4):
 *        (1) NrMacSchedulerOfdma::ReapStarvedUeResources() reaping the last allocated UE
 *            (dropping assignedResources.m_rbg and m_sym to 0) and zero-symbol guards in
 *            NrMacSchedulerUeInfoPF and NrMacSchedulerUeInfoQos;
 *        (2) AssignDLRBG() and AssignULRBG() skipping beamSym == 0 beams when active beams
 *            exceed symAvail, preventing permanent NaN poisoning in PF and NS_ASSERT_MSG crash
 *            in QoS;
 *        (3) MCS 0 with beamSym * numRbPerRbg <= 3 where GetPayloadSize() floors to 0,
 *            preventing NS_ASSERT_MSG(weight > 0) crash in NrMacSchedulerOfdmaQos.
 */
class NrSchedOfdmaDivZeroAndQosTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrSchedOfdmaDivZeroAndQosTestCase()
        : TestCase("OFDMA zero-symbol division guards, NaN poisoning prevention, and QoS low-MCS "
                   "safety")
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Run DL last-UE reaping and multi-slot recovery check on a probe scheduler.
     *
     * @tparam SchedT Probe scheduler class.
     * @param errOut Failure description populated when returning false.
     * @return True if all assertions hold.
     */
    template <typename SchedT>
    static bool RunReapDlCheck(std::string* errOut);

    /**
     * @brief Run UL last-UE reaping and multi-slot recovery check on a probe scheduler.
     *
     * @tparam SchedT Probe scheduler class.
     * @param errOut Failure description populated when returning false.
     * @return True if all assertions hold.
     */
    template <typename SchedT>
    static bool RunReapUlCheck(std::string* errOut);

    /**
     * @brief Run DL excess-beams (4 active beams, symAvail == 2) check and multi-slot recovery.
     *
     * @tparam SchedT Probe scheduler class.
     * @param symPerBeamType SymPerBeamType attribute string.
     * @param errOut Failure description populated when returning false.
     * @return True if all assertions hold.
     */
    template <typename SchedT>
    static bool RunZeroBeamSymDlCheck(const std::string& symPerBeamType, std::string* errOut);

    /**
     * @brief Run UL excess-beams (4 active beams, symAvail == 2) check and multi-slot recovery.
     *
     * @tparam SchedT Probe scheduler class.
     * @param symPerBeamType SymPerBeamType attribute string.
     * @param errOut Failure description populated when returning false.
     * @return True if all assertions hold.
     */
    template <typename SchedT>
    static bool RunZeroBeamSymUlCheck(const std::string& symPerBeamType, std::string* errOut);

    /**
     * @brief Execute all Sub-bug (1) checks (ReapStarvedUeResources + direct m_sym==0 guards).
     */
    void RunReapLastUeMetricChecks();

    /**
     * @brief Execute all Sub-bug (2) checks (beamSym==0 across all SymPerBeamType policies).
     */
    void RunZeroBeamSymChecks();

    /**
     * @brief Execute all Sub-bug (3) checks (MCS 0 with beamSym * numRbPerRbg <= 3 in QoS).
     */
    void RunLowMcsSmallAllocQosChecks();
};

template <typename SchedT>
bool
NrSchedOfdmaDivZeroAndQosTestCase::RunReapDlCheck(std::string* errOut)
{
    // 2 RBGs x 12 sym = 24 PRBs at MCS 0 (NrEesmIrT1) -> TBS = 4 < 10 bytes, while
    // 1 RBG x 12 sym = 12 PRBs -> GetPayloadSize = 3 > 0 (isolating ReapStarvedUeResources).
    OfdmaDivRig<SchedT> rig(2, 1, 13, "LOAD_BASED", true);
    rig.AddUe(1, 0, 9);
    rig.AddUe(2, 0, 9);
    rig.SetDlCqi(1, 1);
    rig.SetDlCqi(2, 1);
    rig.SetDlBuffer(1, 10000);
    rig.SetDlBuffer(2, 10000);

    const auto slot0Dcis = rig.StepDlSlot(0);
    if (!slot0Dcis.empty())
    {
        *errOut = "DL Slot 0 expected 0 DCIs when all UEs are starved below min TBS";
        return false;
    }
    for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
    {
        if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, errOut))
        {
            return false;
        }
    }

    // Recovery slots: raise CQI to 15 and add a fresh UE 3 on the same beam.
    // If UE 1 or UE 2 had m_lastAvgTputDl poisoned to NaN, it remains NaN permanently
    // and std::max(1E-9, NaN) == 1E-9 starves UE 3 once UE 3 builds a positive average.
    rig.AddUe(3, 0, 9);
    rig.SetDlCqi(1, 15);
    rig.SetDlCqi(2, 15);
    rig.SetDlCqi(3, 15);

    std::map<uint16_t, uint32_t> dlGrants{{1, 0}, {2, 0}, {3, 0}};
    for (uint32_t slot = 1; slot <= 6; ++slot)
    {
        rig.SetDlBuffer(1, 10000);
        rig.SetDlBuffer(2, 10000);
        rig.SetDlBuffer(3, 10000);
        const auto dcis = rig.StepDlSlot(slot);
        for (const auto& dci : dcis)
        {
            dlGrants[dci->m_rnti]++;
        }
        for (uint16_t rnti : {uint16_t{1}, uint16_t{2}, uint16_t{3}})
        {
            if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, errOut))
            {
                return false;
            }
        }
    }

    for (uint16_t rnti : {uint16_t{1}, uint16_t{2}, uint16_t{3}})
    {
        if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), true, errOut))
        {
            return false;
        }
        if (dlGrants[rnti] < 2)
        {
            std::ostringstream oss;
            oss << "DL recovery RNTI " << rnti << " received only " << dlGrants[rnti]
                << " grants across 6 slots (expected >= 2; poisoned PF sorting?)";
            *errOut = oss.str();
            return false;
        }
    }
    return true;
}

template <typename SchedT>
bool
NrSchedOfdmaDivZeroAndQosTestCase::RunReapUlCheck(std::string* errOut)
{
    // 2 RBGs x 12 sym = 24 PRBs at UL MCS 0 -> TBS = 4 < 12 bytes.
    OfdmaDivRig<SchedT> rig(2, 1, 13, "LOAD_BASED", true);
    rig.AddUe(1, 0, 9);
    rig.AddUe(2, 0, 9);
    rig.SetUlMcs(1, 0);
    rig.SetUlMcs(2, 0);
    rig.SetUlBuffer(1, 10000);
    rig.SetUlBuffer(2, 10000);

    const auto slot0Dcis = rig.StepUlSlot(100);
    if (!slot0Dcis.empty())
    {
        *errOut = "UL Slot 100 expected 0 DCIs when all UEs are starved below min TBS";
        return false;
    }
    for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
    {
        if (!CheckUlMetricsFinite(rig.sched->GetUeInfo(rnti), false, errOut))
        {
            return false;
        }
    }

    // Recovery slots: raise UL MCS to 20 and add fresh UE 3 on the same beam.
    rig.AddUe(3, 0, 9);
    rig.SetUlMcs(1, 20);
    rig.SetUlMcs(2, 20);
    rig.SetUlMcs(3, 20);

    std::map<uint16_t, uint32_t> ulGrants{{1, 0}, {2, 0}, {3, 0}};
    for (uint32_t slot = 101; slot <= 106; ++slot)
    {
        rig.SetUlBuffer(1, 10000);
        rig.SetUlBuffer(2, 10000);
        rig.SetUlBuffer(3, 10000);
        const auto dcis = rig.StepUlSlot(slot);
        for (const auto& dci : dcis)
        {
            ulGrants[dci->m_rnti]++;
        }
        for (uint16_t rnti : {uint16_t{1}, uint16_t{2}, uint16_t{3}})
        {
            if (!CheckUlMetricsFinite(rig.sched->GetUeInfo(rnti), false, errOut))
            {
                return false;
            }
        }
    }

    for (uint16_t rnti : {uint16_t{1}, uint16_t{2}, uint16_t{3}})
    {
        if (!CheckUlMetricsFinite(rig.sched->GetUeInfo(rnti), true, errOut))
        {
            return false;
        }
        if (ulGrants[rnti] < 2)
        {
            std::ostringstream oss;
            oss << "UL recovery RNTI " << rnti << " received only " << ulGrants[rnti]
                << " grants across 6 slots (expected >= 2; poisoned PF sorting?)";
            *errOut = oss.str();
            return false;
        }
    }
    return true;
}

template <typename SchedT>
bool
NrSchedOfdmaDivZeroAndQosTestCase::RunZeroBeamSymDlCheck(const std::string& symPerBeamType,
                                                         std::string* errOut)
{
    constexpr uint16_t numBeams = 4;
    constexpr uint16_t uesPerBeam = 2;
    constexpr uint16_t totalUes = numBeams * uesPerBeam;

    OfdmaDivRig<SchedT> rig(20, 1, 3, symPerBeamType, true);
    std::map<uint16_t, uint16_t> rntiToSector;
    for (uint16_t sector = 0; sector < numBeams; ++sector)
    {
        for (uint16_t k = 0; k < uesPerBeam; ++k)
        {
            const uint16_t rnti = static_cast<uint16_t>(sector * uesPerBeam + k + 1);
            const uint8_t fiveQi = (k == 0) ? 1 : 9;
            rig.AddUe(rnti, sector, fiveQi);
            rig.SetDlCqi(rnti, 15);
            rig.SetDlBuffer(rnti, 10000);
            rntiToSector[rnti] = sector;
        }
    }

    const auto slot0Dcis = rig.StepDlSlot(0);
    if (slot0Dcis.empty())
    {
        *errOut = symPerBeamType + " DL Slot 0 expected at least 1 DCI on active beams";
        return false;
    }
    std::set<uint16_t> servedSectors;
    for (const auto& dci : slot0Dcis)
    {
        servedSectors.insert(rntiToSector.at(dci->m_rnti));
    }
    if (servedSectors.size() > 2)
    {
        *errOut = symPerBeamType + " DL Slot 0 served more than symAvail=2 beams";
        return false;
    }
    for (uint16_t rnti = 1; rnti <= totalUes; ++rnti)
    {
        if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, errOut))
        {
            *errOut = symPerBeamType + " DL Slot 0: " + *errOut;
            return false;
        }
    }

    // Subsequent slots with 12 available DL symbols: all 4 beams and all 8 UEs must recover.
    rig.schedUser.SetSymbolsPerSlot(13);
    std::map<uint16_t, uint32_t> dlGrants;
    for (uint32_t slot = 1; slot <= 4; ++slot)
    {
        for (uint16_t rnti = 1; rnti <= totalUes; ++rnti)
        {
            rig.SetDlBuffer(rnti, 10000);
        }
        const auto dcis = rig.StepDlSlot(slot);
        for (const auto& dci : dcis)
        {
            dlGrants[dci->m_rnti]++;
        }
    }
    for (uint16_t rnti = 1; rnti <= totalUes; ++rnti)
    {
        if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), true, errOut))
        {
            *errOut = symPerBeamType + " DL recovery: " + *errOut;
            return false;
        }
        if (dlGrants[rnti] == 0)
        {
            std::ostringstream oss;
            oss << symPerBeamType << " DL recovery RNTI " << rnti << " received 0 grants";
            *errOut = oss.str();
            return false;
        }
    }
    return true;
}

template <typename SchedT>
bool
NrSchedOfdmaDivZeroAndQosTestCase::RunZeroBeamSymUlCheck(const std::string& symPerBeamType,
                                                         std::string* errOut)
{
    constexpr uint16_t numBeams = 4;
    constexpr uint16_t uesPerBeam = 2;
    constexpr uint16_t totalUes = numBeams * uesPerBeam;

    OfdmaDivRig<SchedT> rig(20, 1, 3, symPerBeamType, true);
    std::map<uint16_t, uint16_t> rntiToSector;
    for (uint16_t sector = 0; sector < numBeams; ++sector)
    {
        for (uint16_t k = 0; k < uesPerBeam; ++k)
        {
            const uint16_t rnti = static_cast<uint16_t>(sector * uesPerBeam + k + 1);
            const uint8_t fiveQi = (k == 0) ? 1 : 9;
            rig.AddUe(rnti, sector, fiveQi);
            rig.SetDlCqi(rnti, 15);
            rig.SetUlMcs(rnti, 28);
            rig.SetUlBuffer(rnti, 10000);
            rntiToSector[rnti] = sector;
        }
    }

    const auto slot0Dcis = rig.StepUlSlot(100);
    if (slot0Dcis.empty())
    {
        *errOut = symPerBeamType + " UL Slot 100 expected at least 1 DCI on active beams";
        return false;
    }
    std::set<uint16_t> servedSectors;
    for (const auto& dci : slot0Dcis)
    {
        servedSectors.insert(rntiToSector.at(dci->m_rnti));
    }
    if (servedSectors.size() > 2)
    {
        *errOut = symPerBeamType + " UL Slot 100 served more than symAvail=2 beams";
        return false;
    }
    for (uint16_t rnti = 1; rnti <= totalUes; ++rnti)
    {
        if (!CheckUlMetricsFinite(rig.sched->GetUeInfo(rnti), false, errOut))
        {
            *errOut = symPerBeamType + " UL Slot 100: " + *errOut;
            return false;
        }
    }

    // Subsequent slots with 12 available UL symbols: all 4 beams and all 8 UEs must recover.
    rig.schedUser.SetSymbolsPerSlot(13);
    std::map<uint16_t, uint32_t> ulGrants;
    for (uint32_t slot = 101; slot <= 104; ++slot)
    {
        for (uint16_t rnti = 1; rnti <= totalUes; ++rnti)
        {
            rig.SetUlBuffer(rnti, 10000);
        }
        const auto dcis = rig.StepUlSlot(slot);
        for (const auto& dci : dcis)
        {
            ulGrants[dci->m_rnti]++;
        }
    }
    for (uint16_t rnti = 1; rnti <= totalUes; ++rnti)
    {
        if (!CheckUlMetricsFinite(rig.sched->GetUeInfo(rnti), true, errOut))
        {
            *errOut = symPerBeamType + " UL recovery: " + *errOut;
            return false;
        }
        if (ulGrants[rnti] == 0)
        {
            std::ostringstream oss;
            oss << symPerBeamType << " UL recovery RNTI " << rnti << " received 0 grants";
            *errOut = oss.str();
            return false;
        }
    }
    return true;
}

void
NrSchedOfdmaDivZeroAndQosTestCase::RunReapLastUeMetricChecks()
{
    std::string pfDlErr;
    const bool pfDlOk = RunReapDlCheck<NrSchedOfdmaDivProbePf>(&pfDlErr);
    NS_TEST_EXPECT_MSG_EQ(pfDlOk, true, "OFDMA-PF DL last-UE reap check failed: " << pfDlErr);

    std::string pfUlErr;
    const bool pfUlOk = RunReapUlCheck<NrSchedOfdmaDivProbePf>(&pfUlErr);
    NS_TEST_EXPECT_MSG_EQ(pfUlOk, true, "OFDMA-PF UL last-UE reap check failed: " << pfUlErr);

    std::string qosDlOutcome;
    const bool qosDlOk = RunIsolatedOfdmaCheck(
        [](std::string* err) { return RunReapDlCheck<NrSchedOfdmaDivProbeQos>(err); },
        &qosDlOutcome);
    NS_TEST_EXPECT_MSG_EQ(qosDlOk,
                          true,
                          "OFDMA-QoS DL last-UE reap check failed: " << qosDlOutcome);

    std::string qosUlOutcome;
    const bool qosUlOk = RunIsolatedOfdmaCheck(
        [](std::string* err) { return RunReapUlCheck<NrSchedOfdmaDivProbeQos>(err); },
        &qosUlOutcome);
    NS_TEST_EXPECT_MSG_EQ(qosUlOk,
                          true,
                          "OFDMA-QoS UL last-UE reap check failed: " << qosUlOutcome);

    // Direct unit checks for m_sym == 0 guards in NrMacSchedulerUeInfoPF and UeInfoQos.
    Ptr<NrAmc> amc = CreateObject<NrAmc>();
    amc->SetAttribute("ErrorModelType", TypeIdValue(NrEesmIrT1::GetTypeId()));
    amc->SetDlMode();

    auto rbPerRbgFn = []() -> uint32_t { return 1; };
    const NrMacSchedulerNs3::FTResources zeroRes(0, 0);

    NrMacSchedulerUeInfoPF pfUe(1.0F, 1, BeamId(0, 120.0), rbPerRbgFn);
    pfUe.m_dlAmc = amc;
    pfUe.m_ulAmc = amc;
    pfUe.m_dlMcs = 10;
    pfUe.m_ulMcs = 10;
    pfUe.m_lastAvgTputDl = 50.0;
    pfUe.m_avgTputDl = 50.0;
    pfUe.m_lastAvgTputUl = 50.0;
    pfUe.m_avgTputUl = 50.0;

    pfUe.UpdateDlPFMetric(zeroRes, 99.0);
    NS_TEST_EXPECT_MSG_EQ(std::isfinite(pfUe.m_currTputDl) && pfUe.m_currTputDl >= 0.0,
                          true,
                          "PF UpdateDlPFMetric(m_sym=0) must yield finite non-negative currTputDl");
    NS_TEST_EXPECT_MSG_EQ(std::isfinite(pfUe.m_avgTputDl) && pfUe.m_avgTputDl >= 0.0,
                          true,
                          "PF UpdateDlPFMetric(m_sym=0) must yield finite non-negative avgTputDl");

    pfUe.UpdateUlPFMetric(zeroRes, 99.0);
    NS_TEST_EXPECT_MSG_EQ(std::isfinite(pfUe.m_currTputUl) && pfUe.m_currTputUl >= 0.0,
                          true,
                          "PF UpdateUlPFMetric(m_sym=0) must yield finite non-negative currTputUl");
    NS_TEST_EXPECT_MSG_EQ(std::isfinite(pfUe.m_avgTputUl) && pfUe.m_avgTputUl >= 0.0,
                          true,
                          "PF UpdateUlPFMetric(m_sym=0) must yield finite non-negative avgTputUl");

    pfUe.CalculatePotentialTPutDl(zeroRes);
    NS_TEST_EXPECT_MSG_EQ(std::isfinite(pfUe.m_potentialTputDl) && pfUe.m_potentialTputDl >= 0.0,
                          true,
                          "PF CalculatePotentialTPutDl(m_sym=0) must be finite and non-negative");

    pfUe.CalculatePotentialTPutUl(zeroRes);
    NS_TEST_EXPECT_MSG_EQ(std::isfinite(pfUe.m_potentialTputUl) && pfUe.m_potentialTputUl >= 0.0,
                          true,
                          "PF CalculatePotentialTPutUl(m_sym=0) must be finite and non-negative");

    NrMacSchedulerUeInfoQos qosUe(1.0F, 2, BeamId(0, 120.0), rbPerRbgFn);
    qosUe.m_dlAmc = amc;
    qosUe.m_ulAmc = amc;
    qosUe.m_dlMcs = 10;
    qosUe.m_ulMcs = 10;
    qosUe.m_lastAvgTputDl = 50.0;
    qosUe.m_avgTputDl = 50.0;
    qosUe.m_lastAvgTputUl = 50.0;
    qosUe.m_avgTputUl = 50.0;

    qosUe.UpdateDlQosMetric(zeroRes, 99.0);
    NS_TEST_EXPECT_MSG_EQ(
        std::isfinite(qosUe.m_currTputDl) && qosUe.m_currTputDl >= 0.0,
        true,
        "QoS UpdateDlQosMetric(m_sym=0) must yield finite non-negative currTputDl");
    NS_TEST_EXPECT_MSG_EQ(
        std::isfinite(qosUe.m_avgTputDl) && qosUe.m_avgTputDl >= 0.0,
        true,
        "QoS UpdateDlQosMetric(m_sym=0) must yield finite non-negative avgTputDl");

    qosUe.UpdateUlQosMetric(zeroRes, 99.0);
    NS_TEST_EXPECT_MSG_EQ(
        std::isfinite(qosUe.m_currTputUl) && qosUe.m_currTputUl >= 0.0,
        true,
        "QoS UpdateUlQosMetric(m_sym=0) must yield finite non-negative currTputUl");
    NS_TEST_EXPECT_MSG_EQ(
        std::isfinite(qosUe.m_avgTputUl) && qosUe.m_avgTputUl >= 0.0,
        true,
        "QoS UpdateUlQosMetric(m_sym=0) must yield finite non-negative avgTputUl");

    qosUe.CalculatePotentialTPutDl(zeroRes);
    NS_TEST_EXPECT_MSG_EQ(
        std::isfinite(qosUe.m_potentialTputDl) && qosUe.m_potentialTputDl >= 0.0,
        true,
        "QoS CalculatePotentialTPutDl(m_sym=0) must be finite and non-negative");

    qosUe.CalculatePotentialTPutUl(zeroRes);
    NS_TEST_EXPECT_MSG_EQ(
        std::isfinite(qosUe.m_potentialTputUl) && qosUe.m_potentialTputUl >= 0.0,
        true,
        "QoS CalculatePotentialTPutUl(m_sym=0) must be finite and non-negative");

    Simulator::Destroy();
}

void
NrSchedOfdmaDivZeroAndQosTestCase::RunZeroBeamSymChecks()
{
    const std::vector<std::string> policies = {"LOAD_BASED", "ROUND_ROBIN", "PROPORTIONAL_FAIR"};

    for (const auto& policy : policies)
    {
        std::string pfDlErr;
        const bool pfDlOk = RunZeroBeamSymDlCheck<NrSchedOfdmaDivProbePf>(policy, &pfDlErr);
        NS_TEST_EXPECT_MSG_EQ(pfDlOk,
                              true,
                              "OFDMA-PF DL beamSym==0 (" << policy << ") failed: " << pfDlErr);

        std::string pfUlErr;
        const bool pfUlOk = RunZeroBeamSymUlCheck<NrSchedOfdmaDivProbePf>(policy, &pfUlErr);
        NS_TEST_EXPECT_MSG_EQ(pfUlOk,
                              true,
                              "OFDMA-PF UL beamSym==0 (" << policy << ") failed: " << pfUlErr);

        std::string qosDlOutcome;
        const bool qosDlOk = RunIsolatedOfdmaCheck(
            [&policy](std::string* err) {
                return RunZeroBeamSymDlCheck<NrSchedOfdmaDivProbeQos>(policy, err);
            },
            &qosDlOutcome);
        NS_TEST_EXPECT_MSG_EQ(qosDlOk,
                              true,
                              "OFDMA-QoS DL beamSym==0 (" << policy << ") failed: "
                                                          << qosDlOutcome);

        std::string qosUlOutcome;
        const bool qosUlOk = RunIsolatedOfdmaCheck(
            [&policy](std::string* err) {
                return RunZeroBeamSymUlCheck<NrSchedOfdmaDivProbeQos>(policy, err);
            },
            &qosUlOutcome);
        NS_TEST_EXPECT_MSG_EQ(qosUlOk,
                              true,
                              "OFDMA-QoS UL beamSym==0 (" << policy << ") failed: "
                                                          << qosUlOutcome);
    }

    // Verify pre-existing positive m_lastAvgTputDl remains finite across a beamSym == 0 slot.
    {
        OfdmaDivRig<NrSchedOfdmaDivProbePf> rig(10, 1, 13, "LOAD_BASED", true);
        for (uint16_t sector = 0; sector < 4; ++sector)
        {
            for (uint16_t k = 0; k < 2; ++k)
            {
                const uint16_t rnti = static_cast<uint16_t>(sector * 2 + k + 1);
                rig.AddUe(rnti, sector, 9);
                rig.SetDlCqi(rnti, 15);
                rig.SetDlBuffer(rnti, 10000);
            }
        }
        rig.StepDlSlot(0);
        for (uint16_t rnti = 1; rnti <= 8; ++rnti)
        {
            std::string err;
            NS_TEST_EXPECT_MSG_EQ(CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), true, &err),
                                  true,
                                  "Pre-existing positive avg check Slot 0: " << err);
        }

        rig.schedUser.SetSymbolsPerSlot(3);
        for (uint16_t rnti = 1; rnti <= 8; ++rnti)
        {
            rig.SetDlBuffer(rnti, 10000);
        }
        rig.StepDlSlot(1);
        for (uint16_t rnti = 1; rnti <= 8; ++rnti)
        {
            std::string err;
            NS_TEST_EXPECT_MSG_EQ(CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, &err),
                                  true,
                                  "Pre-existing positive avg check Slot 1 (beamSym==0): " << err);
        }
    }
}

void
NrSchedOfdmaDivZeroAndQosTestCase::RunLowMcsSmallAllocQosChecks()
{
    struct SmallAllocCase
    {
        uint32_t beamSym;
        uint32_t numRbPerRbg;
        uint16_t bwRbgs;
        bool useEesm;
        std::string label;
    };

    const std::vector<SmallAllocCase> cases = {
        {1, 1, 50, true, "EESM beamSym=1 numRbPerRbg=1"},
        {2, 1, 30, true, "EESM beamSym=2 numRbPerRbg=1"},
        {3, 1, 20, true, "EESM beamSym=3 numRbPerRbg=1"},
        {1, 2, 30, true, "EESM beamSym=1 numRbPerRbg=2"},
        {1, 3, 20, true, "EESM beamSym=1 numRbPerRbg=3"},
        {1, 1, 65, false, "LteMi beamSym=1 numRbPerRbg=1"},
    };

    // Part A: Sweep all beamSym * numRbPerRbg <= 3 combinations on NrMacSchedulerOfdmaQos.
    for (const auto& cfg : cases)
    {
        std::string outcome;
        const bool ok = RunIsolatedOfdmaCheck(
            [&cfg](std::string* err) {
                OfdmaDivRig<NrSchedOfdmaDivProbeQos> rig(cfg.bwRbgs,
                                                         cfg.numRbPerRbg,
                                                         cfg.beamSym + 1,
                                                         "LOAD_BASED",
                                                         cfg.useEesm);
                rig.sched->SetAttribute("FixedMcsDl", BooleanValue(true));
                rig.sched->SetAttribute("StartingMcsDl", UintegerValue(0));
                rig.AddUe(1, 0, 9);
                rig.AddUe(2, 0, 9);
                rig.SetDlBuffer(1, 10000);
                rig.SetDlBuffer(2, 10000);

                const auto slot0Dcis = rig.StepDlSlot(0);
                if (slot0Dcis.empty())
                {
                    *err = "expected at least 1 valid DL DATA DCI (TBS >= 10) in Slot 0";
                    return false;
                }
                for (const auto& dci : slot0Dcis)
                {
                    if (dci->m_tbSize < 10)
                    {
                        *err = "issued DL DATA DCI with TBS < 10";
                        return false;
                    }
                }
                for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
                {
                    if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, err))
                    {
                        return false;
                    }
                }

                // Second slot verifies multi-slot stability after MCS 0 small-allocation slot.
                rig.SetDlBuffer(1, 10000);
                rig.SetDlBuffer(2, 10000);
                const auto slot1Dcis = rig.StepDlSlot(1);
                if (slot1Dcis.empty())
                {
                    *err = "expected at least 1 valid DL DATA DCI in Slot 1";
                    return false;
                }
                for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
                {
                    if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, err))
                    {
                        return false;
                    }
                }
                return true;
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "OFDMA-QoS MCS 0 (" << cfg.label << ") failed: " << outcome);
    }

    // Part B: Mixed MCS (MCS 0 UE + MCS 28 UE) on same beam with beamSym * numRbPerRbg == 3.
    {
        std::string outcome;
        const bool ok = RunIsolatedOfdmaCheck(
            [](std::string* err) {
                OfdmaDivRig<NrSchedOfdmaDivProbeQos> rig(10, 1, 4, "LOAD_BASED", true);
                rig.AddUe(1, 0, 9);
                rig.AddUe(2, 0, 9);
                rig.SetDlCqi(1, 1);  // MCS 0
                rig.SetDlCqi(2, 15); // MCS 28
                rig.SetDlBuffer(1, 10000);
                rig.SetDlBuffer(2, 10000);

                const auto dcis = rig.StepDlSlot(0);
                bool ue2Scheduled = false;
                for (const auto& dci : dcis)
                {
                    if (dci->m_rnti == 2 && dci->m_tbSize >= 10)
                    {
                        ue2Scheduled = true;
                    }
                }
                if (!ue2Scheduled)
                {
                    *err = "high-MCS UE 2 was not scheduled alongside MCS 0 UE 1";
                    return false;
                }
                for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
                {
                    if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, err))
                    {
                        return false;
                    }
                }
                return true;
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "OFDMA-QoS mixed MCS 0 + MCS 28 check failed: " << outcome);
    }

    // Part C: Multiple 5QI classes (DGBR 5QI 82, GBR 5QI 1, Non-GBR 5QI 9) at MCS 0 with
    // beamSym * numRbPerRbg == 1, checking both scheduling and direct CalculateDlWeight /
    // CompareUeWeightsDl strict-weak-ordering safety.
    {
        std::string outcome;
        const bool ok = RunIsolatedOfdmaCheck(
            [](std::string* err) {
                OfdmaDivRig<NrSchedOfdmaDivProbeQos> rig(50, 1, 2, "LOAD_BASED", true);
                rig.sched->SetAttribute("FixedMcsDl", BooleanValue(true));
                rig.sched->SetAttribute("StartingMcsDl", UintegerValue(0));
                rig.AddUe(1, 0, 82); // QBT_DGBR
                rig.AddUe(2, 0, 1);  // QBT_GBR
                rig.AddUe(3, 0, 9);  // QBT_NON_GBR
                rig.SetDlBuffer(1, 10000);
                rig.SetDlBuffer(2, 10000);
                rig.SetDlBuffer(3, 10000);

                const auto dcis = rig.StepDlSlot(0);
                if (dcis.empty())
                {
                    *err = "expected at least 1 valid DL DATA DCI across 5QI 82/1/9 UEs";
                    return false;
                }
                for (uint16_t rnti : {uint16_t{1}, uint16_t{2}, uint16_t{3}})
                {
                    if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, err))
                    {
                        return false;
                    }
                }

                // Direct CalculateDlWeight and CompareUeWeightsDl checks at MCS 0, 1 PRB.
                rig.SetDlBuffer(1, 10000);
                rig.SetDlBuffer(2, 10000);
                rig.SetDlBuffer(3, 10000);
                std::vector<NrMacSchedulerNs3::UePtrAndBufferReq> pairs;
                for (uint16_t rnti : {uint16_t{1}, uint16_t{2}, uint16_t{3}})
                {
                    auto ue = rig.sched->GetUeInfo(rnti);
                    ue->CalculatePotentialTPutDl(NrMacSchedulerNs3::FTResources(1, 1));
                    pairs.emplace_back(ue, 10000);
                }
                for (const auto& p : pairs)
                {
                    const double w = NrMacSchedulerUeInfoQos::CalculateDlWeight(p);
                    if (!std::isfinite(w) || w < 0.0)
                    {
                        std::ostringstream oss;
                        oss << "CalculateDlWeight returned non-finite or negative value: " << w;
                        *err = oss.str();
                        return false;
                    }
                    if (NrMacSchedulerUeInfoQos::CompareUeWeightsDl(p, p))
                    {
                        *err = "CompareUeWeightsDl violated irreflexivity";
                        return false;
                    }
                }
                for (std::size_t i = 0; i < pairs.size(); ++i)
                {
                    for (std::size_t j = i + 1; j < pairs.size(); ++j)
                    {
                        const bool ij =
                            NrMacSchedulerUeInfoQos::CompareUeWeightsDl(pairs[i], pairs[j]);
                        const bool ji =
                            NrMacSchedulerUeInfoQos::CompareUeWeightsDl(pairs[j], pairs[i]);
                        if (ij && ji)
                        {
                            *err = "CompareUeWeightsDl violated asymmetry";
                            return false;
                        }
                    }
                }
                return true;
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "OFDMA-QoS multi-5QI (82/1/9) MCS 0 check failed: " << outcome);
    }

    // Part D: Combined MCS 0 small allocation (beamSym * numRbPerRbg == 1) + last-UE reaping
    // (bw = 2 RBGs -> total TBS < 10) + recovery on both PF and QoS.
    {
        OfdmaDivRig<NrSchedOfdmaDivProbePf> rig(2, 1, 2, "LOAD_BASED", true);
        rig.AddUe(1, 0, 9);
        rig.AddUe(2, 0, 9);
        rig.SetDlCqi(1, 1);
        rig.SetDlCqi(2, 1);
        rig.SetDlBuffer(1, 10000);
        rig.SetDlBuffer(2, 10000);
        const auto slot0Dcis = rig.StepDlSlot(0);
        NS_TEST_EXPECT_MSG_EQ(slot0Dcis.empty(),
                              true,
                              "Combined MCS 0 + small BW PF Slot 0 expected 0 DCIs");
        for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
        {
            std::string err;
            NS_TEST_EXPECT_MSG_EQ(CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, &err),
                                  true,
                                  "Combined PF Slot 0: " << err);
        }
        rig.schedUser.SetSymbolsPerSlot(13);
        rig.SetDlCqi(1, 15);
        rig.SetDlCqi(2, 15);
        rig.SetDlBuffer(1, 10000);
        rig.SetDlBuffer(2, 10000);
        const auto slot1Dcis = rig.StepDlSlot(1);
        NS_TEST_EXPECT_MSG_EQ(slot1Dcis.size(),
                              2U,
                              "Combined PF Slot 1 recovery expected 2 DL DATA DCIs");
        for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
        {
            std::string err;
            NS_TEST_EXPECT_MSG_EQ(CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), true, &err),
                                  true,
                                  "Combined PF Slot 1 recovery: " << err);
        }
    }
    {
        std::string outcome;
        const bool ok = RunIsolatedOfdmaCheck(
            [](std::string* err) {
                OfdmaDivRig<NrSchedOfdmaDivProbeQos> rig(2, 1, 2, "LOAD_BASED", true);
                rig.AddUe(1, 0, 9);
                rig.AddUe(2, 0, 9);
                rig.SetDlCqi(1, 1);
                rig.SetDlCqi(2, 1);
                rig.SetDlBuffer(1, 10000);
                rig.SetDlBuffer(2, 10000);
                const auto slot0Dcis = rig.StepDlSlot(0);
                if (!slot0Dcis.empty())
                {
                    *err = "Combined QoS Slot 0 expected 0 DCIs";
                    return false;
                }
                for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
                {
                    if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), false, err))
                    {
                        return false;
                    }
                }
                rig.schedUser.SetSymbolsPerSlot(13);
                rig.SetDlCqi(1, 15);
                rig.SetDlCqi(2, 15);
                rig.SetDlBuffer(1, 10000);
                rig.SetDlBuffer(2, 10000);
                const auto slot1Dcis = rig.StepDlSlot(1);
                if (slot1Dcis.size() != 2)
                {
                    *err = "Combined QoS Slot 1 recovery expected 2 DL DATA DCIs";
                    return false;
                }
                for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
                {
                    if (!CheckDlMetricsFinite(rig.sched->GetUeInfo(rnti), true, err))
                    {
                        return false;
                    }
                }
                return true;
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "Combined MCS 0 small-alloc + reaping QoS check failed: " << outcome);
    }

    // Part E: UL OFDMA-QoS at MCS 0 with beamSym * numRbPerRbg == 1 and sufficient BW.
    {
        std::string outcome;
        const bool ok = RunIsolatedOfdmaCheck(
            [](std::string* err) {
                OfdmaDivRig<NrSchedOfdmaDivProbeQos> rig(55, 1, 2, "LOAD_BASED", true);
                rig.AddUe(1, 0, 9);
                rig.AddUe(2, 0, 9);
                rig.SetUlMcs(1, 0);
                rig.SetUlMcs(2, 0);
                rig.SetUlBuffer(1, 10000);
                rig.SetUlBuffer(2, 10000);
                const auto dcis = rig.StepUlSlot(100);
                if (dcis.empty())
                {
                    *err = "UL QoS MCS 0 expected at least 1 valid UL DATA DCI (TBS >= 12)";
                    return false;
                }
                for (uint16_t rnti : {uint16_t{1}, uint16_t{2}})
                {
                    if (!CheckUlMetricsFinite(rig.sched->GetUeInfo(rnti), false, err))
                    {
                        return false;
                    }
                }
                return true;
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok, true, "UL OFDMA-QoS MCS 0 check failed: " << outcome);
    }
}

void
NrSchedOfdmaDivZeroAndQosTestCase::DoRun()
{
    RunReapLastUeMetricChecks();
    RunZeroBeamSymChecks();
    RunLowMcsSmallAllocQosChecks();
}

namespace
{

/**
 * @brief RAII helper owning a standalone NrAmc, NrMacSchedulerCQIManagement, and
 *        NrMacSchedulerUeInfo for direct DlCqiReported / GetDlMcs testing.
 */
struct DirectDlCqiAvgSinrRig
{
    Ptr<NrAmc> amc;                        ///< DL AMC instance under test
    NrMacSchedulerCQIManagement cqiMgmt;   ///< CQI management unit under test
    std::shared_ptr<NrMacSchedulerUeInfo> ueInfo; ///< Scheduler UE representation

    /**
     * @brief Construct the direct CQI test rig for a given error model and CSI source.
     *
     * @param errorModelTid Error model TypeId (e.g., NrEesmIrT1 or NrEesmIrT2).
     * @param csiSource MCS CSI source mode configured on the UE representation.
     */
    DirectDlCqiAvgSinrRig(const TypeId& errorModelTid,
                          NrMacSchedulerUeInfo::McsCsiSource csiSource =
                              NrMacSchedulerUeInfo::McsCsiSource::AVG_SINR)
    {
        amc = CreateObject<NrAmc>();
        amc->SetAttribute("ErrorModelType", TypeIdValue(errorModelTid));
        amc->SetDlMode();

        cqiMgmt.InstallGetBwpIdFn([]() -> uint16_t { return 0; });
        cqiMgmt.InstallGetCellIdFn([]() -> uint16_t { return 1; });
        cqiMgmt.InstallGetStartMcsDlFn([]() -> uint8_t { return 0; });
        cqiMgmt.InstallGetNrAmcDlFn([this]() -> Ptr<const NrAmc> { return amc; });

        ueInfo = std::make_shared<NrMacSchedulerUeInfo>(
            1,
            BeamId(0, 120.0),
            []() -> uint32_t { return 1; });
        ueInfo->m_dlAmc = amc;
        ueInfo->m_mcsCsiSource = csiSource;
    }

    /**
     * @brief Dispose ns-3 objects and reset simulator state cleanly.
     */
    ~DirectDlCqiAvgSinrRig()
    {
        if (ueInfo)
        {
            ueInfo->m_dlAmc = nullptr;
            ueInfo->m_dlPrecMats = nullptr;
            ueInfo.reset();
        }
        if (amc)
        {
            amc->Dispose();
            amc = nullptr;
        }
        Simulator::Destroy();
    }

    /**
     * @brief Assign consecutive RBGs [0, count) to the UE for GetDlMcs() evaluation.
     *
     * @param count Number of allocated RBGs.
     */
    void AllocateRbgs(uint16_t count)
    {
        ueInfo->m_dlRBG.clear();
        ueInfo->m_dlRBG.reserve(count);
        for (uint16_t rbg = 0; rbg < count; ++rbg)
        {
            ueInfo->m_dlRBG.push_back(rbg);
        }
    }
};

} // namespace

/**
 * @brief Regression test verifying 3GPP TS 38.214 Sec. 5.2.2.1 per-layer subband SINR
 *        handling in NrMacSchedulerCQIManagement::DlCqiReported(), rank invariance of
 *        NrMacSchedulerUeInfo::GetDlMcs() under McsCsiSource::AVG_SINR, and safe handling
 *        of default/unset or zero DlCqiInfo::m_ri.
 */
class NrSchedDlCqiAvgSinrRankTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrSchedDlCqiAvgSinrRankTestCase()
        : TestCase("DL CQI AVG_SINR per-layer rank invariance and unset RI safety")
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Verify DlCqiInfo::m_ri defaults to rank 1 rather than 0.
     */
    void RunDefaultRiChecks();

    /**
     * @brief Verify DlCqiReported() stores per-layer SINR without dividing by m_ri and
     *        GetDlMcs() under AVG_SINR is invariant across ranks 1..4 on flat and
     *        frequency-selective channels (MCS Table 1 and Table 2).
     */
    void RunDirectRankInvarianceChecks();

    /**
     * @brief Verify unset (default) and explicit zero m_ri with non-empty m_sbCqis
     *        (including CQI 0) never divide by zero, never store inf/NaN, and never
     *        assert in NrAmc::GetMcsFromSpectralEfficiency().
     */
    void RunUnsetAndZeroRiSafetyChecks();

    /**
     * @brief Verify full OFDMA scheduler DL DCI MCS and TB size under McsCsiSource::AVG_SINR
     *        across MIMO ranks 1, 2, 4 and with default/unset DlCqiInfo::m_ri.
     */
    void RunSchedulerEndToEndAvgSinrChecks();
};

void
NrSchedDlCqiAvgSinrRankTestCase::RunDefaultRiChecks()
{
    const DlCqiInfo defaultCqi{};
    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(defaultCqi.m_ri),
                          1U,
                          "DlCqiInfo::m_ri must default to rank 1 (not 0) per TS 38.214");
}

void
NrSchedDlCqiAvgSinrRankTestCase::RunDirectRankInvarianceChecks()
{
    // Part A: Flat channel CQI 12 on MCS Table 1 (NrEesmIrT1) across ranks 1..4, both with
    //         and without a precoding matrix. Per TS 38.214 Sec. 5.2.2.1, CQI spectral
    //         efficiency is already per-layer, so stored SINR and AVG_SINR MCS must remain
    //         rank-invariant (MCS 22, not MCS 18 at rank 2 or MCS 14 at rank 4).
    for (bool withPrecMat : {true, false})
    {
        for (uint8_t rank : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{4}})
        {
            DirectDlCqiAvgSinrRig rig(NrEesmIrT1::GetTypeId());
            const std::vector<uint8_t> sbCqis = {12, 12, 12, 12};
            const double expectedSinr =
                rig.amc->GetSinrFromSpectralEfficiency(rig.amc->GetSpectralEfficiencyForCqi(12));

            DlCqiInfo info{};
            info.m_rnti = 1;
            info.m_ri = rank;
            info.m_cqiType = DlCqiInfo::SB;
            info.m_wbCqi = 12;
            info.m_sbCqis = sbCqis;
            if (withPrecMat)
            {
                info.m_optPrecMat = Create<const ComplexMatrixArray>(4, rank, 4);
            }

            rig.cqiMgmt.DlCqiReported(info, rig.ueInfo, 100, 28, 4);
            rig.AllocateRbgs(4);

            NS_TEST_ASSERT_MSG_EQ(rig.ueInfo->m_dlSbMcsInfo.size(),
                                  sbCqis.size(),
                                  "Expected one SbMcsInfo entry per subband");
            if (withPrecMat)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rig.ueInfo->m_dlRank),
                                      static_cast<uint32_t>(rank),
                                      "m_dlRank must match reported m_ri when precoding matrix "
                                      "is present");
            }
            for (std::size_t sb = 0; sb < sbCqis.size(); ++sb)
            {
                const float storedSinr = rig.ueInfo->m_dlSbMcsInfo[sb].sinr;
                NS_TEST_EXPECT_MSG_EQ(std::isfinite(storedSinr),
                                      true,
                                      "Stored subband SINR must be finite at rank " << +rank);
                NS_TEST_EXPECT_MSG_EQ_TOL(static_cast<double>(storedSinr),
                                          expectedSinr,
                                          1e-4 * expectedSinr,
                                          "Stored subband SINR must be per-layer (not divided by "
                                          "m_ri="
                                              << +rank << ", withPrecMat=" << withPrecMat << ")");
            }

            const uint8_t mcs = rig.ueInfo->GetDlMcs();
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(mcs),
                                  22U,
                                  "Flat CQI 12 AVG_SINR MCS on Table 1 must stay 22 at rank "
                                      << +rank << " (withPrecMat=" << withPrecMat << ")");
        }
    }

    // Part B: Frequency-selective subbands on Table 1 ({8, 14, 8, 14} -> AVG_SINR MCS 23,
    //         distinct from AVG_MCS 19 and AVG_SPEC_EFF 20) and Table 2 ({6, 13, 6, 13} ->
    //         AVG_SINR MCS 19) across ranks 1..4.
    /**
     * @brief Frequency-selective subband CQI scenario parameters.
     */
    struct SelectiveCase
    {
        TypeId errorModelTid;        ///< Error model TypeId for DL AMC
        std::vector<uint8_t> sbCqis; ///< Per-subband CQI values
        int8_t maxDlMcs;             ///< Maximum DL MCS for the selected MCS table
        uint8_t expectedAvgSinrMcs;  ///< Expected rank-invariant AVG_SINR MCS
        const char* label;           ///< Human-readable case label
    };

    const std::vector<SelectiveCase> selectiveCases = {
        {NrEesmIrT1::GetTypeId(), {8, 14, 8, 14}, 28, 23, "Table1 {8,14,8,14}"},
        {NrEesmIrT2::GetTypeId(), {6, 13, 6, 13}, 27, 19, "Table2 {6,13,6,13}"},
    };

    for (const auto& tc : selectiveCases)
    {
        for (uint8_t rank : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{4}})
        {
            DirectDlCqiAvgSinrRig rig(tc.errorModelTid);
            DlCqiInfo info{};
            info.m_rnti = 1;
            info.m_ri = rank;
            info.m_cqiType = DlCqiInfo::SB;
            info.m_wbCqi = tc.sbCqis.front();
            info.m_sbCqis = tc.sbCqis;
            info.m_optPrecMat = Create<const ComplexMatrixArray>(4, rank, tc.sbCqis.size());

            rig.cqiMgmt.DlCqiReported(info,
                                      rig.ueInfo,
                                      100,
                                      tc.maxDlMcs,
                                      static_cast<uint16_t>(tc.sbCqis.size()));
            rig.AllocateRbgs(static_cast<uint16_t>(tc.sbCqis.size()));

            for (std::size_t sb = 0; sb < tc.sbCqis.size(); ++sb)
            {
                const double expectedSinr = rig.amc->GetSinrFromSpectralEfficiency(
                    rig.amc->GetSpectralEfficiencyForCqi(tc.sbCqis[sb]));
                NS_TEST_EXPECT_MSG_EQ_TOL(static_cast<double>(rig.ueInfo->m_dlSbMcsInfo[sb].sinr),
                                          expectedSinr,
                                          1e-4 * expectedSinr,
                                          tc.label << " sb=" << sb << " rank=" << +rank
                                                   << " must store per-layer SINR");
            }

            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rig.ueInfo->GetDlMcs()),
                                  static_cast<uint32_t>(tc.expectedAvgSinrMcs),
                                  tc.label << " AVG_SINR MCS must be rank-invariant at rank "
                                           << +rank);
        }
    }

    // Sanity check: AVG_MCS and AVG_SPEC_EFF on Table 1 {8, 14, 8, 14} at rank 4 remain distinct
    // from AVG_SINR (19 and 20 vs 23).
    {
        DirectDlCqiAvgSinrRig rig(NrEesmIrT1::GetTypeId(),
                                  NrMacSchedulerUeInfo::McsCsiSource::AVG_MCS);
        DlCqiInfo info{};
        info.m_rnti = 1;
        info.m_ri = 4;
        info.m_cqiType = DlCqiInfo::SB;
        info.m_wbCqi = 11;
        info.m_sbCqis = {8, 14, 8, 14};
        info.m_optPrecMat = Create<const ComplexMatrixArray>(4, 4, 4);
        rig.cqiMgmt.DlCqiReported(info, rig.ueInfo, 100, 28, 4);
        rig.AllocateRbgs(4);

        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rig.ueInfo->GetDlMcs()),
                              19U,
                              "AVG_MCS for Table 1 {8,14,8,14} at rank 4 expected 19");
        rig.ueInfo->m_mcsCsiSource = NrMacSchedulerUeInfo::McsCsiSource::AVG_SPEC_EFF;
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rig.ueInfo->GetDlMcs()),
                              20U,
                              "AVG_SPEC_EFF for Table 1 {8,14,8,14} at rank 4 expected 20");
    }
}

void
NrSchedDlCqiAvgSinrRankTestCase::RunUnsetAndZeroRiSafetyChecks()
{
    /**
     * @brief Unset or explicit zero RI test scenario parameters.
     */
    struct RiCase
    {
        bool setExplicitZero;        ///< True to explicitly assign m_ri = 0; false leaves default
        std::vector<uint8_t> sbCqis; ///< Per-subband CQI values
        uint8_t expectedMcs;         ///< Expected AVG_SINR MCS
        const char* label;           ///< Human-readable case label
    };

    const std::vector<RiCase> cases = {
        {false, {12, 12, 12, 12}, 22, "unset m_ri with CQI 12"},
        {false, {0, 0, 0, 0}, 0, "unset m_ri with CQI 0"},
        {false, {0, 12, 0, 12}, 18, "unset m_ri with mixed {0,12,0,12}"},
        {true, {12, 12, 12, 12}, 22, "explicit m_ri=0 with CQI 12"},
        {true, {0, 0, 0, 0}, 0, "explicit m_ri=0 with CQI 0"},
        {true, {0, 12, 0, 12}, 18, "explicit m_ri=0 with mixed {0,12,0,12}"},
    };

    for (const auto& tc : cases)
    {
        std::string outcome;
        const bool ok = RunIsolatedOfdmaCheck(
            [&tc](std::string* err) {
                DirectDlCqiAvgSinrRig rig(NrEesmIrT1::GetTypeId());
                DlCqiInfo info{};
                info.m_rnti = 1;
                if (tc.setExplicitZero)
                {
                    info.m_ri = 0;
                }
                info.m_cqiType = DlCqiInfo::SB;
                info.m_wbCqi = tc.sbCqis.back();
                info.m_sbCqis = tc.sbCqis;

                rig.cqiMgmt.DlCqiReported(info,
                                          rig.ueInfo,
                                          100,
                                          28,
                                          static_cast<uint16_t>(tc.sbCqis.size()));
                rig.AllocateRbgs(static_cast<uint16_t>(tc.sbCqis.size()));

                const uint8_t mcs = rig.ueInfo->GetDlMcs();
                if (mcs != tc.expectedMcs)
                {
                    std::ostringstream oss;
                    oss << "GetDlMcs()=" << +mcs << " expected=" << +tc.expectedMcs;
                    *err = oss.str();
                    return false;
                }
                if (rig.ueInfo->m_dlSbMcsInfo.size() != tc.sbCqis.size())
                {
                    *err = "unexpected m_dlSbMcsInfo size";
                    return false;
                }
                for (std::size_t sb = 0; sb < tc.sbCqis.size(); ++sb)
                {
                    const float storedSinr = rig.ueInfo->m_dlSbMcsInfo[sb].sinr;
                    const double expectedSinr = rig.amc->GetSinrFromSpectralEfficiency(
                        rig.amc->GetSpectralEfficiencyForCqi(tc.sbCqis[sb]));
                    const double tol = std::max(1e-6, 1e-4 * expectedSinr);
                    if (!std::isfinite(storedSinr) ||
                        std::fabs(static_cast<double>(storedSinr) - expectedSinr) > tol)
                    {
                        std::ostringstream oss;
                        oss << "sb=" << sb << " stored sinr=" << storedSinr
                            << " expected=" << expectedSinr;
                        *err = oss.str();
                        return false;
                    }
                }
                return true;
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "AVG_SINR safety check failed (" << tc.label << "): " << outcome);
    }
}

void
NrSchedDlCqiAvgSinrRankTestCase::RunSchedulerEndToEndAvgSinrChecks()
{
    static constexpr uint16_t kBwRbgs = 10;
    static constexpr uint32_t kNumRbPerRbg = 1;
    static constexpr uint32_t kSymbolsPerSlot = 14;
    static constexpr uint32_t kDlBufferBytes = 200000;
    static constexpr uint8_t kFlatCqi = 12;
    static constexpr uint8_t kExpectedMcs = 22;

    // Part A: Full OFDMA-PF scheduling with McsCsiSource=AVG_SINR at ranks 1, 2, 4.
    std::map<uint8_t, uint32_t> tbSizeByRank;
    for (uint8_t rank : {uint8_t{1}, uint8_t{2}, uint8_t{4}})
    {
        OfdmaDivRig<NrSchedOfdmaDivProbePf> rig(kBwRbgs,
                                                kNumRbPerRbg,
                                                kSymbolsPerSlot,
                                                "LOAD_BASED",
                                                true);
        rig.sched->SetAttribute("McsCsiSource", StringValue("AVG_SINR"));
        rig.AddUe(1, 0, 9);
        rig.SetDlBuffer(1, kDlBufferBytes);

        DlCqiInfo cqi{};
        cqi.m_rnti = 1;
        cqi.m_ri = rank;
        cqi.m_cqiType = DlCqiInfo::SB;
        cqi.m_wbCqi = kFlatCqi;
        cqi.m_sbCqis = std::vector<uint8_t>(kBwRbgs, kFlatCqi);
        cqi.m_optPrecMat = Create<const ComplexMatrixArray>(4, rank, kBwRbgs);
        NrMacSchedSapProvider::SchedDlCqiInfoReqParameters req{};
        req.m_cqiList.push_back(cqi);
        rig.sched->DoSchedDlCqiInfoReq(req);

        const auto dcis = rig.StepDlSlot(0);
        NS_TEST_ASSERT_MSG_EQ(dcis.size(),
                              1U,
                              "Expected 1 DL DATA DCI for single UE at rank " << +rank);
        const auto& dci = dcis.front();
        const uint32_t numAllocatedRbgs = static_cast<uint32_t>(
            std::count(dci->m_rbgBitmask.begin(), dci->m_rbgBitmask.end(), 1));
        const uint32_t expectedTbSize =
            rig.dlAmc->CalculateTbSize(kExpectedMcs,
                                       rank,
                                       numAllocatedRbgs * kNumRbPerRbg * dci->m_numSym);

        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dci->m_rank),
                              static_cast<uint32_t>(rank),
                              "Emitted DL DCI rank mismatch");
        NS_TEST_EXPECT_MSG_EQ(numAllocatedRbgs,
                              static_cast<uint32_t>(kBwRbgs),
                              "Expected all RBGs allocated for saturated UE at rank " << +rank);
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dci->m_mcs),
                              static_cast<uint32_t>(kExpectedMcs),
                              "Scheduled AVG_SINR DL DCI MCS must stay 22 at rank " << +rank);
        NS_TEST_EXPECT_MSG_EQ(dci->m_tbSize,
                              expectedTbSize,
                              "Scheduled AVG_SINR DL TB size collapsed at rank " << +rank);

        auto ue = rig.sched->GetUeInfo(1);
        NS_TEST_ASSERT_MSG_NE(ue, nullptr, "Probe scheduler must expose UE info");
        const double expectedSinr = rig.dlAmc->GetSinrFromSpectralEfficiency(
            rig.dlAmc->GetSpectralEfficiencyForCqi(kFlatCqi));
        for (std::size_t sb = 0; sb < ue->m_dlSbMcsInfo.size(); ++sb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(static_cast<double>(ue->m_dlSbMcsInfo[sb].sinr),
                                      expectedSinr,
                                      1e-4 * expectedSinr,
                                      "UE m_dlSbMcsInfo SINR must be per-layer at rank " << +rank);
        }

        tbSizeByRank[rank] = dci->m_tbSize;
    }

    NS_TEST_EXPECT_MSG_GT(tbSizeByRank[4],
                          3U * tbSizeByRank[1],
                          "Rank-4 AVG_SINR TB size must scale near 4x rank-1 (no -6 dB collapse)");

    // Part B: Unset DlCqiInfo::m_ri through full OFDMA-PF scheduler with AVG_SINR.
    {
        OfdmaDivRig<NrSchedOfdmaDivProbePf> rig(kBwRbgs,
                                                kNumRbPerRbg,
                                                kSymbolsPerSlot,
                                                "LOAD_BASED",
                                                true);
        rig.sched->SetAttribute("McsCsiSource", StringValue("AVG_SINR"));
        rig.AddUe(1, 0, 9);
        rig.SetDlBuffer(1, kDlBufferBytes);

        DlCqiInfo cqi{};
        cqi.m_rnti = 1;
        cqi.m_cqiType = DlCqiInfo::SB;
        cqi.m_wbCqi = kFlatCqi;
        cqi.m_sbCqis = std::vector<uint8_t>(kBwRbgs, kFlatCqi);
        NrMacSchedSapProvider::SchedDlCqiInfoReqParameters req{};
        req.m_cqiList.push_back(cqi);
        rig.sched->DoSchedDlCqiInfoReq(req);

        const auto dcis = rig.StepDlSlot(0);
        NS_TEST_ASSERT_MSG_EQ(dcis.size(),
                              1U,
                              "Expected 1 DL DATA DCI with unset m_ri and flat CQI 12");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dcis.front()->m_mcs),
                              static_cast<uint32_t>(kExpectedMcs),
                              "Unset m_ri must not produce +inf SINR / max MCS in AVG_SINR");
        NS_TEST_EXPECT_MSG_EQ(dcis.front()->m_tbSize,
                              tbSizeByRank[1],
                              "Unset m_ri must match rank-1 TB size in AVG_SINR");
    }

    // Part C: Unset DlCqiInfo::m_ri with all-zero subband CQIs through OFDMA-PF scheduler
    //         must store finite 0.0 SINR and must not assert in GetDlMcs().
    {
        std::string outcome;
        const bool ok = RunIsolatedOfdmaCheck(
            [](std::string* err) {
                OfdmaDivRig<NrSchedOfdmaDivProbePf> rig(kBwRbgs,
                                                        kNumRbPerRbg,
                                                        kSymbolsPerSlot,
                                                        "LOAD_BASED",
                                                        true);
                rig.sched->SetAttribute("McsCsiSource", StringValue("AVG_SINR"));
                rig.AddUe(1, 0, 9);
                rig.SetDlBuffer(1, kDlBufferBytes);

                DlCqiInfo cqi{};
                cqi.m_rnti = 1;
                cqi.m_cqiType = DlCqiInfo::SB;
                cqi.m_wbCqi = 0;
                cqi.m_sbCqis = std::vector<uint8_t>(kBwRbgs, 0);
                NrMacSchedSapProvider::SchedDlCqiInfoReqParameters req{};
                req.m_cqiList.push_back(cqi);
                rig.sched->DoSchedDlCqiInfoReq(req);

                const auto dcis = rig.StepDlSlot(0);
                if (!dcis.empty())
                {
                    *err = "expected 0 DL DATA DCIs when all subband CQIs are 0";
                    return false;
                }
                auto ue = rig.sched->GetUeInfo(1);
                if (!ue || ue->m_dlSbMcsInfo.size() != kBwRbgs)
                {
                    *err = "missing UE m_dlSbMcsInfo for CQI 0 report";
                    return false;
                }
                ue->m_dlRBG = {0};
                const uint8_t mcs = ue->GetDlMcs();
                if (mcs != 0)
                {
                    *err = "expected MCS 0 for CQI 0 with unset m_ri";
                    return false;
                }
                for (std::size_t sb = 0; sb < ue->m_dlSbMcsInfo.size(); ++sb)
                {
                    if (!std::isfinite(ue->m_dlSbMcsInfo[sb].sinr) ||
                        std::fabs(ue->m_dlSbMcsInfo[sb].sinr) > 1e-6f)
                    {
                        *err = "non-finite or non-zero SINR stored for CQI 0 with unset m_ri";
                        return false;
                    }
                }
                return true;
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(ok,
                              true,
                              "OFDMA-PF AVG_SINR CQI 0 with unset m_ri failed: " << outcome);
    }
}

void
NrSchedDlCqiAvgSinrRankTestCase::DoRun()
{
    RunDefaultRiChecks();
    RunDirectRankInvarianceChecks();
    RunUnsetAndZeroRiSafetyChecks();
    RunSchedulerEndToEndAvgSinrChecks();
}

class NrTestSchedOfdmaFrequencyDomainSuite : public TestSuite
{
  public:
    NrTestSchedOfdmaFrequencyDomainSuite()
        : TestSuite("nr-test-sched-ofdma-frequency-domain", Type::UNIT)
    {
        AddTestCase(new NrSchedOfdmaMcsTestCase("WIDEBAND_MCS",
                                                313,
                                                {0, 1, 2, 3, 4, 5, 6, 7, 8, 9},
                                                {4, 5, 6, 7, 8, 9, 10, 11, 12, 13}),
                    Duration::QUICK);
        AddTestCase(new NrSchedOfdmaMcsTestCase("AVG_MCS",
                                                353,
                                                {1, 2, 3, 4, 5, 6, 7, 8, 9},
                                                {4, 5, 6, 7, 8, 9, 10, 11, 12, 13}),
                    Duration::QUICK);
        AddTestCase(new NrSchedOfdmaMcsTestCase("AVG_SPEC_EFF",
                                                353,
                                                {1, 2, 3, 4, 5, 6, 7, 8, 9},
                                                {4, 5, 6, 7, 8, 9, 10, 11, 12, 13}),
                    Duration::QUICK);
        AddTestCase(new NrSchedOfdmaMcsTestCase("WIDEBAND_MCS",
                                                195,
                                                {0, 1, 2, 3, 4, 5, 6, 7, 8, 9},
                                                {15, 15, 15, 1, 1, 1, 15, 1, 1, 1}),
                    Duration::QUICK);
        AddTestCase(new NrSchedOfdmaMcsTestCase("AVG_MCS",
                                                361,
                                                {0, 1, 2, 6},
                                                {15, 15, 15, 1, 1, 1, 15, 1, 1, 1}),
                    Duration::QUICK);
        // clang-format off
        AddTestCase(
            new NrSchedOfdmaMcsTestCase("AVG_MCS",
                                                179,
                                                {0, 1},
                                                {15, 15, 1, 1, 1, 1, 1, 1, 1, 1}),
                    Duration::QUICK);
        AddTestCase(
            new NrSchedOfdmaMcsTestCase("AVG_MCS",
                                                88,
                                                {0},
                                                {15, 1, 1, 1, 1, 1, 1, 1, 1, 1}),
                    Duration::QUICK);
        // clang-format on
        AddTestCase(new NrSchedOfdmaMcsTestCase("AVG_MCS",
                                                30,
                                                {0, 1, 2, 3, 4, 5, 6, 7, 8, 9},
                                                {8, 1, 1, 1, 1, 1, 1, 1, 1, 1}),
                    Duration::QUICK);
        AddTestCase(new NrSchedOfdmaDivZeroAndQosTestCase(), Duration::QUICK);
        AddTestCase(new NrSchedDlCqiAvgSinrRankTestCase(), Duration::QUICK);
    }
};

/// Test suite to test OFDMA frequency-domain resource scheduling
static NrTestSchedOfdmaFrequencyDomainSuite nrSchedOfdmaFrequencyDomainTestSuite;

} // namespace ns3
