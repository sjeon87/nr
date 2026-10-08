// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#include "ns3/antenna-module.h"
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/nr-module.h"
#include "ns3/propagation-module.h"
#include "ns3/spectrum-module.h"
#include "ns3/test.h"

#include <algorithm>
#include <array>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

/**
 * @file
 * @ingroup nr-test
 *
 * Tests of the default sidelink scheduler (NrSlUeMacSchedulerDefault) when
 * multiple logical channels (LCs) with different traffic profiles are
 * configured on one transmitting UE.  The scenario is based on
 * nr-sl-multi-lc-example.cc: two out-of-coverage UEs 20 m apart, where UE 0
 * sends three CBR flows to UE 1, each flow mapped to its own sidelink data
 * radio bearer (LCIDs 5, 6 and 7 in activation order, per destination).
 *
 * The checks are made on the grants reported by the scheduler's
 * 'GrantCreated' trace source and on application-level delivery, and are
 * expressed as scheduling properties (grant type, LC multiplexing,
 * destination, number of slots, slot spacing, SCI 1-A placement and SPS
 * periodicity) rather than as exact slot numbers or delay values.
 */

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlMultiLcSchedulerTest");

namespace
{

constexpr uint32_t DST_L2_UNICAST = 2;                 ///< Unicast destination (IMSI 2)
constexpr uint32_t DST_L2_GROUPCAST = 254;             ///< Groupcast destination L2 ID
constexpr uint32_t DST_L2_BROADCAST = 255;             ///< Broadcast destination L2 ID
constexpr uint16_t T1 = 2;                             ///< Selection window start, in slots
constexpr uint16_t T2 = 33;                            ///< Selection window end, in slots
constexpr uint16_t MAX_NUM_PER_RESERVE = 3;            ///< Resource pool sl-MaxNumPerReserve
constexpr uint16_t MIN_TIME_GAP_PSFCH = 3;             ///< Resource pool sl-MinTimeGapPsfch
constexpr uint8_t MAX_TX_TRANS_NUM_PSSCH = 5;          ///< sl-MaxTxTransNumPSSCH
constexpr double DATA_RATE_KBPS = 16;                  ///< Per-flow application data rate
const Time BEARER_ACTIVATION_TIME = MilliSeconds(100); ///< Bearer and traffic start time
const Time DRAIN_TIME = MilliSeconds(50); ///< Extra time after traffic stops for delivery

/**
 * Traffic profile of one flow.
 */
struct FlowConfig
{
    bool dynamic{true};                 ///< Dynamic (true) or SPS (false) scheduling
    uint32_t dstL2Id{DST_L2_GROUPCAST}; ///< Destination L2 ID (also selects the cast type)
    uint8_t priority{1};                ///< LC priority
    Time rri{MilliSeconds(20)};         ///< Resource reservation interval
};

/**
 * Configuration of one scenario run.
 */
struct ScenarioConfig
{
    std::array<FlowConfig, 3> flows;     ///< Profiles of the three flows
    bool prioToSps{false};               ///< Scheduler attribute PriorityToSps
    bool harqEnabled{true};              ///< HARQ enabled on all flows
    uint16_t psfchPeriod{4};             ///< PSFCH period in slots (0 means no PSFCH)
    Time trafficTime{MilliSeconds(410)}; ///< Duration of the application traffic
    uint32_t rngRun{1};                  ///< Run number for the random number generator
};

/**
 * Expected properties of the first grant created by the transmitting UE.
 */
struct FirstGrantExpectation
{
    bool isDynamic;          ///< Expected grant type
    bool harqEnabled;        ///< Expected grant HARQ flag
    uint32_t dstL2Id;        ///< Expected destination L2 ID
    std::set<uint8_t> lcids; ///< Expected set of LCIDs multiplexed in the grant
};

/**
 * Get the cast type implied by a destination L2 ID in this scenario.
 *
 * @param dstL2Id destination L2 ID
 * @return the cast type
 */
SidelinkInfo::CastType
GetCastType(uint32_t dstL2Id)
{
    if (dstL2Id == DST_L2_BROADCAST)
    {
        return SidelinkInfo::CastType::Broadcast;
    }
    if (dstL2Id == DST_L2_GROUPCAST)
    {
        return SidelinkInfo::CastType::GroupcastNegativeOnly;
    }
    return SidelinkInfo::CastType::Unicast;
}

/**
 * Get the packet size in bytes that supports the flow data rate at the given RRI.
 *
 * @param rri the resource reservation interval
 * @return the packet size in bytes
 */
uint32_t
GetPacketSize(Time rri)
{
    return static_cast<uint32_t>(DATA_RATE_KBPS * 1000 * rri.GetSeconds() / 8);
}

/**
 * Get the set of LCIDs carried in a grant (taken from its first slot).
 *
 * @param grant the grant
 * @return the set of LCIDs
 */
std::set<uint8_t>
GetLcids(const NrSlUeMacScheduler::GrantInfo& grant)
{
    std::set<uint8_t> lcids;
    if (!grant.slotAllocations.empty())
    {
        for (const auto& pdu : grant.slotAllocations.begin()->slRlcPduInfo)
        {
            lcids.insert(pdu.lcid);
        }
    }
    return lcids;
}

/**
 * Get the destination L2 ID of a grant (taken from its first slot).
 *
 * @param grant the grant
 * @return the destination L2 ID
 */
uint32_t
GetDstL2Id(const NrSlUeMacScheduler::GrantInfo& grant)
{
    return grant.slotAllocations.empty() ? 0 : grant.slotAllocations.begin()->dstL2Id;
}

/**
 * Format a set of LCIDs for logging, e.g. "{5,6,7}".
 *
 * @param lcids the set of LCIDs
 * @return the formatted string
 */
std::string
FormatLcids(const std::set<uint8_t>& lcids)
{
    std::ostringstream oss;
    oss << "{";
    for (auto it = lcids.begin(); it != lcids.end(); ++it)
    {
        oss << (it == lcids.begin() ? "" : ",") << +*it;
    }
    oss << "}";
    return oss.str();
}

} // namespace

/**
 * @ingroup nr-test
 *
 * Base class that builds and runs the multi-LC scenario and checks the
 * properties that every grant must satisfy.
 */
class NrSlMultiLcTestCaseBase : public TestCase
{
  public:
    /**
     * Constructor.
     *
     * @param name test case name
     */
    NrSlMultiLcTestCaseBase(std::string name);

  protected:
    /**
     * A grant reported by the 'GrantCreated' trace source, with the slot in
     * which it was created.
     */
    struct GrantRecord
    {
        NrSlUeMacScheduler::GrantInfo grant; ///< The grant
        uint64_t creationSlot;               ///< Normalized slot number at creation time
    };

    void DoSetup() override;
    void DoTeardown() override;

    /**
     * Build the scenario for a configuration and schedule the end of the
     * simulation.  Results of any previous run are cleared.
     *
     * @param config scenario configuration
     */
    void BuildScenario(const ScenarioConfig& config);

    /**
     * Check that every transmitted packet was received, that the number of
     * transmitted packets matches the configured traffic, and that the mean
     * delay is within a loose bound.
     */
    void CheckDelivery();

    /**
     * Check the properties that every grant must satisfy: uniform payload
     * and destination in every slot, first reservation period within the
     * selection window, SCI 1-A placement, PSFCH time gap between
     * transmissions when HARQ feedback is used, and SPS periodicity.
     *
     * @param record the grant record to check
     */
    void CheckGrant(const GrantRecord& record);

    /**
     * Check the number of transmissions per reservation period of every
     * grant.  Without HARQ, every grant has one transmission.  With blind
     * retransmissions (no PSFCH), every grant has sl-MaxTxTransNumPSSCH
     * transmissions.  With HARQ feedback, the number of transmissions that
     * satisfy the PSFCH time gap depends on the random resource selection,
     * so every grant has between one and sl-MaxTxTransNumPSSCH
     * transmissions, and at least one grant of the run has a retransmission.
     */
    void CheckSlotCounts();

    ScenarioConfig m_config;                  ///< Configuration of the current run
    std::vector<GrantRecord> m_grants;        ///< Grants created by UE 0, in creation order
    NetDeviceContainer m_ueNetDev;            ///< UE 0 (transmitter) and UE 1 (receiver)
    std::vector<Ptr<NrSlQosRule>> m_qosRules; ///< QoS rule of each flow, as passed to the helper
    std::map<uint16_t, uint32_t> m_txPerPort; ///< Transmitted packets per UDP port
    std::map<uint16_t, uint32_t> m_rxPerPort; ///< Received packets per UDP port

  private:
    /**
     * Trace sink for application transmissions.
     *
     * @param p the packet
     * @param srcAddrs the source address
     * @param dstAddrs the destination address
     * @param header the SeqTsSize header
     */
    void TxTrace(Ptr<const Packet> p,
                 const Address& srcAddrs,
                 const Address& dstAddrs,
                 const SeqTsSizeHeader& header);

    /**
     * Trace sink for application receptions.
     *
     * @param p the packet
     * @param srcAddrs the source address
     * @param dstAddrs the destination address
     * @param header the SeqTsSize header
     */
    void RxTrace(Ptr<const Packet> p,
                 const Address& srcAddrs,
                 const Address& dstAddrs,
                 const SeqTsSizeHeader& header);

    /**
     * Trace sink for grant creation.
     *
     * @param grant the grant created
     * @param psfchPeriod the PSFCH period (slots)
     */
    void GrantCreatedTrace(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);

    Ptr<NrSlHelper> m_nrSlHelper;                            ///< Sidelink helper
    std::map<std::pair<uint16_t, uint32_t>, Time> m_txTimes; ///< Pending (port, seq) -> Tx time
    uint32_t m_txPackets{0};                                 ///< Transmitted packets
    uint32_t m_rxPackets{0};                                 ///< Received packets
    uint32_t m_rxUnmatched{0}; ///< Received packets with no matching transmission
    Time m_delaySum;           ///< Sum of packet delays
    uint32_t m_originalRun{1}; ///< Run number to restore at teardown
};

NrSlMultiLcTestCaseBase::NrSlMultiLcTestCaseBase(std::string name)
    : TestCase(name)
{
}

void
NrSlMultiLcTestCaseBase::DoSetup()
{
    NS_LOG_FUNCTION(this << GetName());
    m_originalRun = RngSeedManager::GetRun();
}

void
NrSlMultiLcTestCaseBase::DoTeardown()
{
    NS_LOG_FUNCTION(this << GetName());
    Simulator::Destroy();
    m_nrSlHelper = nullptr;
    m_ueNetDev = NetDeviceContainer();
    m_qosRules.clear();
    RngSeedManager::SetRun(m_originalRun);
}

void
NrSlMultiLcTestCaseBase::TxTrace(Ptr<const Packet> p,
                                 const Address& srcAddrs,
                                 const Address& dstAddrs,
                                 const SeqTsSizeHeader& header)
{
    m_txPackets++;
    auto port = InetSocketAddress::ConvertFrom(dstAddrs).GetPort();
    m_txPerPort[port]++;
    NS_LOG_LOGIC("Tx port " << port << " seq " << header.GetSeq() << " size " << p->GetSize());
    m_txTimes[{port, header.GetSeq()}] = Simulator::Now();
}

void
NrSlMultiLcTestCaseBase::RxTrace(Ptr<const Packet> p,
                                 const Address& srcAddrs,
                                 const Address& dstAddrs,
                                 const SeqTsSizeHeader& header)
{
    m_rxPackets++;
    auto port = InetSocketAddress::ConvertFrom(dstAddrs).GetPort();
    m_rxPerPort[port]++;
    auto it = m_txTimes.find({port, header.GetSeq()});
    if (it == m_txTimes.end())
    {
        NS_LOG_WARN("Rx port " << port << " seq " << header.GetSeq() << " has no matching Tx");
        m_rxUnmatched++;
        return;
    }
    NS_LOG_LOGIC("Rx port " << port << " seq " << header.GetSeq() << " delay "
                            << (Simulator::Now() - it->second).As(Time::MS));
    m_delaySum += Simulator::Now() - it->second;
    m_txTimes.erase(it);
}

void
NrSlMultiLcTestCaseBase::GrantCreatedTrace(const NrSlUeMacScheduler::GrantInfo& grant,
                                           uint16_t psfchPeriod)
{
    uint64_t creationSlot = 0;
    if (!grant.slotAllocations.empty())
    {
        auto numerology = grant.slotAllocations.begin()->sfn.GetNumerology();
        creationSlot = Simulator::Now().GetMicroSeconds() / (1000 >> numerology);
    }
    NS_LOG_INFO("Grant " << m_grants.size() << " created in slot " << creationSlot << ": "
                         << (grant.isDynamic ? "dynamic" : "SPS") << " harqId " << +grant.harqId
                         << (grant.harqEnabled ? " harq" : " no-harq") << " dst "
                         << GetDstL2Id(grant) << " LCIDs " << FormatLcids(GetLcids(grant))
                         << " slots " << grant.slotAllocations.size() << " nSelected "
                         << +grant.nSelected << " cResel " << grant.cReselCounter << " slResoResel "
                         << +grant.slResoReselCounter << " rri " << grant.rri.As(Time::MS)
                         << " psfchPeriod " << psfchPeriod);
    for (const auto& slot : grant.slotAllocations)
    {
        std::ostringstream payload;
        for (const auto& pdu : slot.slRlcPduInfo)
        {
            payload << " (LCID " << +pdu.lcid << " size " << pdu.size << ")";
        }
        NS_LOG_DEBUG("  slot " << slot.sfn.Normalize() << " subch " << slot.slPsschSubChStart << ":"
                               << slot.slPsschSubChLength << " dst " << slot.dstL2Id
                               << " slotNumInd " << +slot.slotNumInd << payload.str());
    }
    m_grants.push_back({grant, creationSlot});
}

void
NrSlMultiLcTestCaseBase::BuildScenario(const ScenarioConfig& config)
{
    NS_LOG_FUNCTION(this);
    m_config = config;
    m_grants.clear();
    m_qosRules.clear();
    m_txPerPort.clear();
    m_rxPerPort.clear();
    m_txTimes.clear();
    m_txPackets = 0;
    m_rxPackets = 0;
    m_rxUnmatched = 0;
    m_delaySum = Seconds(0);

    RngSeedManager::SetRun(config.rngRun);
    NS_LOG_INFO("Scenario: RngRun " << config.rngRun << " prioToSps " << config.prioToSps
                                    << " harqEnabled " << config.harqEnabled << " psfchPeriod "
                                    << config.psfchPeriod << " trafficTime "
                                    << config.trafficTime.As(Time::MS));
    for (std::size_t f = 0; f < config.flows.size(); f++)
    {
        NS_LOG_INFO("  flow " << f + 1 << ": " << (config.flows[f].dynamic ? "dynamic" : "SPS")
                              << " dst " << config.flows[f].dstL2Id << " priority "
                              << +config.flows[f].priority << " rri "
                              << config.flows[f].rri.As(Time::MS) << " packet size "
                              << GetPacketSize(config.flows[f].rri));
    }

    uint16_t interUeDistance = 20; // meters
    uint16_t numerologyBwpSl = 2;
    double centralFrequencyBandSl = 5.89e9;
    double bandwidthBandSl = 40e6; // Hz
    double txPower = 23;           // dBm
    Time stopTime = BEARER_ACTIVATION_TIME + config.trafficTime;

    NodeContainer ueNodes;
    ueNodes.Create(2);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    auto positionAllocUe = CreateObject<ListPositionAllocator>();
    for (uint32_t i = 0; i < ueNodes.GetN(); i++)
    {
        positionAllocUe->Add(Vector(interUeDistance * i, 0.0, 1.5));
    }
    mobility.SetPositionAllocator(positionAllocUe);
    mobility.Install(ueNodes);

    m_nrSlHelper = CreateObject<NrSlHelper>();

    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto lossModel = CreateObject<ThreeGppV2vUrbanPropagationLossModel>();
    lossModel->SetAttribute("ShadowingEnabled", BooleanValue(false));
    lossModel->SetChannelConditionModel(CreateObject<AlwaysLosChannelConditionModel>());
    lossModel->SetFrequency(centralFrequencyBandSl);
    channel->AddPropagationLossModel(lossModel);

    m_nrSlHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());

    m_nrSlHelper->SetPc5PhyAttribute("TxPower", DoubleValue(txPower));

    m_nrSlHelper->SetPc5MacAttribute("EnableSensing", BooleanValue(false));
    m_nrSlHelper->SetPc5MacAttribute("T1", UintegerValue(T1));
    m_nrSlHelper->SetPc5MacAttribute("T2", UintegerValue(T2));
    m_nrSlHelper->SetPc5MacAttribute("ActivePoolId", UintegerValue(0));

    m_nrSlHelper->SetUeBwpManagerTypeId(TypeId::LookupByName("ns3::NrSlBwpManagerUe"));

    m_nrSlHelper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    m_nrSlHelper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(14));
    m_nrSlHelper->SetSlSchedulerAttribute("PriorityToSps", BooleanValue(config.prioToSps));

    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("Numerology", UintegerValue(numerologyBwpSl));
    slPreconfig->SetAttribute("TddPattern", StringValue("DL|DL|DL|F|UL|UL|UL|UL|UL|UL|"));
    slPreconfig->SetAttribute("TimeResource", StringValue("111111000111"));
    slPreconfig->SetAttribute("SubchannelSize", UintegerValue(50));
    slPreconfig->SetAttribute("MaxNumPerReserve", UintegerValue(MAX_NUM_PER_RESERVE));
    slPreconfig->SetAttribute("PsfchPeriod", UintegerValue(config.psfchPeriod));
    slPreconfig->SetAttribute("MinTimeGapPsfch", UintegerValue(MIN_TIME_GAP_PSFCH));
    slPreconfig->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
    slPreconfig->SetAttribute("MaxTxTransNumPssch", UintegerValue(MAX_TX_TRANS_NUM_PSSCH));

    NetDeviceContainer ueNetDev = m_nrSlHelper->InstallPc5UeDevice(ueNodes,
                                                                   channel,
                                                                   centralFrequencyBandSl,
                                                                   bandwidthBandSl,
                                                                   slPreconfig);
    m_ueNetDev = ueNetDev;

    m_nrSlHelper->AssignStreams(ueNetDev, 1000);

    InternetStackHelper internet;
    internet.Install(ueNodes);
    internet.AssignStreams(ueNodes, 2000);

    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(ueNetDev);
    Ipv4Address unicastAddress = ueIpIface.GetAddress(1);
    Ipv4Address groupAddress("225.0.0.0");

    Ipv4StaticRoutingHelper ipv4RoutingHelper;
    for (auto i = ueIpIface.Begin(); i != ueIpIface.End(); ++i)
    {
        const auto [ipv4, index] = *i;
        ipv4RoutingHelper.GetStaticRouting(ipv4)->SetDefaultMulticastRoute(index);
    }

    std::string dataRateString = std::to_string(DATA_RATE_KBPS) + "kb/s";
    ApplicationContainer clientApps;
    ApplicationContainer serverApps;
    for (std::size_t f = 0; f < config.flows.size(); f++)
    {
        const auto& flow = config.flows[f];
        auto port = static_cast<uint16_t>(8001 + f);

        SidelinkInfo slInfo;
        slInfo.m_pdb = Seconds(0);
        slInfo.m_dynamic = flow.dynamic;
        slInfo.m_dstL2Id = flow.dstL2Id;
        slInfo.m_castType = GetCastType(flow.dstL2Id);
        // Broadcast has no HARQ feedback, only blind retransmissions
        slInfo.m_harqEnabled =
            config.harqEnabled &&
            (slInfo.m_castType != SidelinkInfo::CastType::Broadcast || config.psfchPeriod == 0);
        slInfo.m_priority = flow.priority;
        slInfo.m_rri = flow.rri;

        Ipv4Address remote =
            (slInfo.m_castType == SidelinkInfo::CastType::Unicast) ? unicastAddress : groupAddress;
        auto rule =
            Create<NrSlQosRule>(NrSlQosRule::BearerType::BIDIRECTIONAL, remote, port, slInfo);
        m_nrSlHelper->ActivateNrSlBearer(BEARER_ACTIVATION_TIME, ueNetDev, rule);
        m_qosRules.push_back(rule);

        OnOffHelper client("ns3::UdpSocketFactory", InetSocketAddress(remote, port));
        client.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
        client.SetConstantRate(DataRate(dataRateString), GetPacketSize(flow.rri));
        clientApps.Add(client.Install(ueNodes.Get(0)));

        PacketSinkHelper sink("ns3::UdpSocketFactory",
                              InetSocketAddress(Ipv4Address::GetAny(), port));
        sink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
        serverApps.Add(sink.Install(ueNodes.Get(1)));
    }
    clientApps.Start(BEARER_ACTIVATION_TIME);
    clientApps.Stop(stopTime);
    serverApps.Start(BEARER_ACTIVATION_TIME);

    for (uint32_t i = 0; i < clientApps.GetN(); i++)
    {
        clientApps.Get(i)->TraceConnectWithoutContext(
            "TxWithSeqTsSize",
            MakeCallback(&NrSlMultiLcTestCaseBase::TxTrace, this));
    }
    for (uint32_t i = 0; i < serverApps.GetN(); i++)
    {
        serverApps.Get(i)->TraceConnectWithoutContext(
            "RxWithSeqTsSize",
            MakeCallback(&NrSlMultiLcTestCaseBase::RxTrace, this));
    }

    NrSlHelper::GetSlScheduler(ueNetDev.Get(0))
        ->TraceConnectWithoutContext(
            "GrantCreated",
            MakeCallback(&NrSlMultiLcTestCaseBase::GrantCreatedTrace, this));

    Simulator::Stop(stopTime + DRAIN_TIME);
}

void
NrSlMultiLcTestCaseBase::CheckDelivery()
{
    uint32_t expectedTx = 0;
    for (const auto& flow : m_config.flows)
    {
        // OnOffApplication sends its first packet one interval (the RRI) after start
        expectedTx += m_config.trafficTime.GetMilliSeconds() / flow.rri.GetMilliSeconds();
    }
    NS_LOG_INFO("Delivery: Tx " << m_txPackets << " (expected " << expectedTx << ") Rx "
                                << m_rxPackets << " unmatched " << m_rxUnmatched << " mean delay "
                                << (m_rxPackets ? (m_delaySum / m_rxPackets).As(Time::MS)
                                                : Time(0).As(Time::MS)));
    for (const auto& [key, txTime] : m_txTimes)
    {
        NS_LOG_DEBUG("  not received: port " << key.first << " seq " << key.second << " Tx at "
                                             << txTime.As(Time::S));
    }
    NS_TEST_ASSERT_MSG_EQ(m_txPackets, expectedTx, "Unexpected number of transmitted packets");
    NS_TEST_ASSERT_MSG_EQ(m_rxUnmatched, 0, "Received packets with no matching transmission");
    NS_TEST_ASSERT_MSG_EQ(m_rxPackets, m_txPackets, "Not all transmitted packets were received");
    Time meanDelay = m_delaySum / m_rxPackets;
    NS_TEST_ASSERT_MSG_LT(meanDelay, MilliSeconds(10), "Mean packet delay is too large");
}

void
NrSlMultiLcTestCaseBase::CheckGrant(const GrantRecord& record)
{
    NS_LOG_FUNCTION(this << record.creationSlot);
    const auto& grant = record.grant;
    NS_TEST_ASSERT_MSG_EQ(grant.slotAllocations.empty(), false, "Grant has no slots");
    std::vector<SlGrantResource> slots(grant.slotAllocations.begin(), grant.slotAllocations.end());

    // Every slot carries the same destination and the same LC payload
    const auto& firstSlot = slots.front();
    NS_TEST_ASSERT_MSG_EQ(firstSlot.slRlcPduInfo.empty(), false, "Grant carries no LC data");
    for (const auto& slot : slots)
    {
        NS_TEST_ASSERT_MSG_EQ(slot.dstL2Id, firstSlot.dstL2Id, "Destination differs across slots");
        NS_TEST_ASSERT_MSG_EQ(slot.slRlcPduInfo.size(),
                              firstSlot.slRlcPduInfo.size(),
                              "Number of LCs differs across slots");
        for (std::size_t i = 0; i < slot.slRlcPduInfo.size(); i++)
        {
            NS_TEST_ASSERT_MSG_EQ(+slot.slRlcPduInfo[i].lcid,
                                  +firstSlot.slRlcPduInfo[i].lcid,
                                  "LCID differs across slots");
            NS_TEST_ASSERT_MSG_EQ(slot.slRlcPduInfo[i].size,
                                  firstSlot.slRlcPduInfo[i].size,
                                  "LC payload size differs across slots");
        }
    }

    std::size_t perPeriod = grant.isDynamic ? slots.size() : grant.nSelected;
    NS_TEST_ASSERT_MSG_GT(perPeriod, 0, "No slots selected per reservation period");
    if (!grant.isDynamic)
    {
        NS_TEST_ASSERT_MSG_EQ(slots.size(),
                              perPeriod * grant.slResoReselCounter,
                              "SPS grant size does not match nSelected * slResoReselCounter");
    }
    std::size_t numPeriods = slots.size() / perPeriod;
    auto numerology = firstSlot.sfn.GetNumerology();
    uint64_t rriSlots = grant.rri.GetMilliSeconds() << numerology;
    bool psfchGap = grant.harqEnabled && m_config.psfchPeriod > 0;
    NS_LOG_DEBUG("Check grant created in slot "
                 << record.creationSlot << ": first slot " << firstSlot.sfn.Normalize()
                 << " slots per period " << perPeriod << " periods " << numPeriods << " RRI slots "
                 << rriSlots << " PSFCH gap check " << psfchGap);

    for (std::size_t p = 0; p < numPeriods; p++)
    {
        std::size_t base = p * perPeriod;
        uint64_t span = slots[base + perPeriod - 1].sfn.Normalize() - slots[base].sfn.Normalize();
        NS_TEST_ASSERT_MSG_LT_OR_EQ(span,
                                    static_cast<uint64_t>(T2 - T1),
                                    "Reservation period spans more than the selection window");
        for (std::size_t j = 0; j < perPeriod; j++)
        {
            const auto& slot = slots[base + j];
            uint64_t slotNum = slot.sfn.Normalize();
            // Every transmission carries an SCI 1-A.  A period spans at most
            // T2 - T1 = 31 slots, so the SCI indicates all following transmissions
            // of the period, up to MAX_NUM_PER_RESERVE in all
            auto expectedInd = std::min<std::size_t>(MAX_NUM_PER_RESERVE, perPeriod - j);
            NS_TEST_ASSERT_MSG_EQ(static_cast<std::size_t>(slot.slotNumInd),
                                  expectedInd,
                                  "Unexpected number of slots indicated by SCI 1-A");
            if (psfchGap && j > 0)
            {
                NS_TEST_ASSERT_MSG_GT_OR_EQ(slotNum - slots[base + j - 1].sfn.Normalize(),
                                            static_cast<uint64_t>(MIN_TIME_GAP_PSFCH),
                                            "Transmissions closer than MinTimeGapPsfch");
            }
            if (p > 0)
            {
                NS_TEST_ASSERT_MSG_EQ(slotNum - slots[base - perPeriod + j].sfn.Normalize(),
                                      rriSlots,
                                      "SPS reservations are not spaced by the RRI");
            }
        }
    }
    NS_TEST_ASSERT_MSG_GT_OR_EQ(firstSlot.sfn.Normalize(),
                                record.creationSlot + T1,
                                "First transmission before the selection window start");
}

void
NrSlMultiLcTestCaseBase::CheckSlotCounts()
{
    NS_LOG_FUNCTION(this);
    std::size_t minSlots = 1;
    std::size_t maxSlots = MAX_TX_TRANS_NUM_PSSCH;
    bool requireRetx = false;
    if (!m_config.harqEnabled)
    {
        maxSlots = 1;
    }
    else if (m_config.psfchPeriod == 0)
    {
        minSlots = MAX_TX_TRANS_NUM_PSSCH;
    }
    else
    {
        requireRetx = true;
    }

    std::map<std::size_t, uint32_t> countBySlots;
    for (const auto& record : m_grants)
    {
        const auto& grant = record.grant;
        std::size_t numSlots = grant.isDynamic ? grant.slotAllocations.size() : grant.nSelected;
        countBySlots[numSlots]++;
        NS_TEST_ASSERT_MSG_GT_OR_EQ(numSlots, minSlots, "Too few transmissions in a grant");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(numSlots, maxSlots, "Too many transmissions in a grant");
    }
    std::ostringstream oss;
    for (const auto& [numSlots, count] : countBySlots)
    {
        oss << " " << numSlots << ":" << count;
    }
    NS_LOG_INFO("Grants by transmissions per period (slots:grants):"
                << oss.str() << "; allowed " << minSlots << "-" << maxSlots
                << (requireRetx ? ", at least one retransmission required" : ""));
    if (requireRetx)
    {
        NS_TEST_ASSERT_MSG_EQ((countBySlots.rbegin()->first > 1),
                              true,
                              "No grant includes a retransmission");
    }
}

/**
 * @ingroup nr-test
 *
 * Run the scenario once and check delivery, the invariants of every grant,
 * and the expected properties of the first grant created.
 */
class NrSlMultiLcGrantTestCase : public NrSlMultiLcTestCaseBase
{
  public:
    /**
     * Constructor.
     *
     * @param name test case name
     * @param config scenario configuration
     * @param expected expected properties of the first grant
     * @param laterGrantLcids if non-empty, a later grant must carry exactly these LCIDs
     * @param isolatedLcid if set, no grant may carry this LCID together with another LCID
     */
    NrSlMultiLcGrantTestCase(std::string name,
                             const ScenarioConfig& config,
                             const FirstGrantExpectation& expected,
                             std::set<uint8_t> laterGrantLcids = {},
                             std::optional<uint8_t> isolatedLcid = std::nullopt);

  private:
    void DoSetup() override;
    void DoRun() override;

    ScenarioConfig m_scenario;             ///< Scenario configuration
    FirstGrantExpectation m_expected;      ///< Expected first grant properties
    std::set<uint8_t> m_laterGrantLcids;   ///< LCIDs expected together in a later grant
    std::optional<uint8_t> m_isolatedLcid; ///< LCID never multiplexed with another LCID
};

NrSlMultiLcGrantTestCase::NrSlMultiLcGrantTestCase(std::string name,
                                                   const ScenarioConfig& config,
                                                   const FirstGrantExpectation& expected,
                                                   std::set<uint8_t> laterGrantLcids,
                                                   std::optional<uint8_t> isolatedLcid)
    : NrSlMultiLcTestCaseBase(name),
      m_scenario(config),
      m_expected(expected),
      m_laterGrantLcids(laterGrantLcids),
      m_isolatedLcid(isolatedLcid)
{
}

void
NrSlMultiLcGrantTestCase::DoSetup()
{
    NrSlMultiLcTestCaseBase::DoSetup();
    BuildScenario(m_scenario);
}

void
NrSlMultiLcGrantTestCase::DoRun()
{
    NS_LOG_FUNCTION(this << GetName());
    Simulator::Run();
    NS_LOG_INFO("Simulation ended at " << Simulator::Now().As(Time::S) << " with "
                                       << m_grants.size() << " grants created");

    CheckDelivery();
    NS_TEST_ASSERT_MSG_EQ(m_grants.empty(), false, "No grant was created");
    for (const auto& record : m_grants)
    {
        CheckGrant(record);
    }
    CheckSlotCounts();

    const auto& first = m_grants.front().grant;
    NS_LOG_INFO(
        "First grant: " << (first.isDynamic ? "dynamic" : "SPS")
                        << (first.harqEnabled ? " harq" : " no-harq") << " slots "
                        << (first.isDynamic ? first.slotAllocations.size() : first.nSelected)
                        << " dst " << GetDstL2Id(first) << " LCIDs " << FormatLcids(GetLcids(first))
                        << "; expected " << (m_expected.isDynamic ? "dynamic" : "SPS")
                        << (m_expected.harqEnabled ? " harq" : " no-harq") << " dst "
                        << m_expected.dstL2Id << " LCIDs " << FormatLcids(m_expected.lcids));
    NS_TEST_ASSERT_MSG_EQ(first.isDynamic, m_expected.isDynamic, "Unexpected first grant type");
    NS_TEST_ASSERT_MSG_EQ(first.harqEnabled,
                          m_expected.harqEnabled,
                          "Unexpected first grant HARQ flag");
    NS_TEST_ASSERT_MSG_EQ(GetDstL2Id(first),
                          m_expected.dstL2Id,
                          "Unexpected first grant destination");
    NS_TEST_ASSERT_MSG_EQ((GetLcids(first) == m_expected.lcids),
                          true,
                          "Unexpected set of LCIDs in the first grant");

    if (!m_laterGrantLcids.empty())
    {
        auto it = std::find_if(m_grants.begin() + 1, m_grants.end(), [this](const auto& record) {
            return GetLcids(record.grant) == m_laterGrantLcids;
        });
        NS_TEST_ASSERT_MSG_EQ((it != m_grants.end()),
                              true,
                              "No later grant carries the expected set of LCIDs");
    }
    if (m_isolatedLcid.has_value())
    {
        for (const auto& record : m_grants)
        {
            auto lcids = GetLcids(record.grant);
            NS_TEST_ASSERT_MSG_EQ((lcids.count(*m_isolatedLcid) > 0 && lcids.size() > 1),
                                  false,
                                  "LCID " << +*m_isolatedLcid << " multiplexed with another LCID");
        }
    }
}

/**
 * @ingroup nr-test
 *
 * Check that a priority tie between LCs of different destinations is broken
 * randomly.  Flows to the unicast (2) and groupcast (254) destinations have
 * equal priority, above that of the broadcast (255) flow.  Over several
 * runs, the first grant must never go to the broadcast destination, and each
 * of the two tied destinations must be selected first at least once.
 */
class NrSlMultiLcTieBreakTestCase : public NrSlMultiLcTestCaseBase
{
  public:
    /**
     * Constructor.
     *
     * @param numRuns number of runs (RngRun 1 to numRuns)
     */
    NrSlMultiLcTieBreakTestCase(uint32_t numRuns);

  private:
    void DoRun() override;

    uint32_t m_numRuns; ///< Number of runs
};

NrSlMultiLcTieBreakTestCase::NrSlMultiLcTieBreakTestCase(uint32_t numRuns)
    : NrSlMultiLcTestCaseBase("Random tie-break between equal-priority destinations"),
      m_numRuns(numRuns)
{
}

void
NrSlMultiLcTieBreakTestCase::DoRun()
{
    NS_LOG_FUNCTION(this << GetName());
    ScenarioConfig config;
    config.flows[0].dstL2Id = DST_L2_UNICAST;
    config.flows[0].priority = 1;
    config.flows[1].dstL2Id = DST_L2_GROUPCAST;
    config.flows[1].priority = 1;
    config.flows[2].dstL2Id = DST_L2_BROADCAST;
    config.flows[2].priority = 2;
    config.trafficTime = MilliSeconds(50);

    std::map<uint32_t, uint32_t> firstDstCount;
    for (uint32_t run = 1; run <= m_numRuns; run++)
    {
        config.rngRun = run;
        BuildScenario(config);
        Simulator::Run();
        NS_TEST_ASSERT_MSG_EQ(m_grants.empty(), false, "No grant was created in run " << run);
        CheckGrant(m_grants.front());
        NS_LOG_INFO("Run " << run << ": first grant dst " << GetDstL2Id(m_grants.front().grant)
                           << " LCIDs " << FormatLcids(GetLcids(m_grants.front().grant)));
        firstDstCount[GetDstL2Id(m_grants.front().grant)]++;
        Simulator::Destroy();
    }
    NS_LOG_INFO("First-grant destination counts over "
                << m_numRuns << " runs: unicast " << firstDstCount[DST_L2_UNICAST] << " groupcast "
                << firstDstCount[DST_L2_GROUPCAST] << " broadcast "
                << firstDstCount[DST_L2_BROADCAST]);
    NS_TEST_ASSERT_MSG_EQ(firstDstCount[DST_L2_BROADCAST],
                          0,
                          "Lower-priority broadcast flow was scheduled first");
    NS_TEST_ASSERT_MSG_GT(firstDstCount[DST_L2_UNICAST],
                          0,
                          "Unicast flow was never scheduled first");
    NS_TEST_ASSERT_MSG_GT(firstDstCount[DST_L2_GROUPCAST],
                          0,
                          "Groupcast flow was never scheduled first");
}

/**
 * @ingroup nr-test
 *
 * Check that deleting one of several bearers to a destination removes only
 * that bearer.  The three flows of the default scenario go to the groupcast
 * destination on LCIDs 5, 6 and 7.  Partway through the traffic, the bearer
 * of the first flow is deleted on the transmitting UE with
 * NrSlEpcUeNas::DeleteNrSlBearer(), given a QoS rule equal to the one passed to
 * the helper.  No grant created after the deletion may carry LCID 5, no
 * packet of the first flow may be received after the deletion, and the other
 * two flows must deliver every packet.
 */
class NrSlMultiLcDeleteBearerTestCase : public NrSlMultiLcTestCaseBase
{
  public:
    NrSlMultiLcDeleteBearerTestCase();

  private:
    void DoRun() override;

    /**
     * Delete the bearer of the first flow on the transmitting UE, and record
     * the grant and reception counts at the time of the deletion.
     */
    void DeleteFirstBearer();

    std::size_t m_grantsAtDelete{0}; ///< Number of grants created before the deletion
    uint32_t m_rxAtDelete{0};        ///< First-flow packets received before the deletion
};

NrSlMultiLcDeleteBearerTestCase::NrSlMultiLcDeleteBearerTestCase()
    : NrSlMultiLcTestCaseBase("Delete one of several bearers to a destination")
{
}

void
NrSlMultiLcDeleteBearerTestCase::DeleteFirstBearer()
{
    NS_LOG_FUNCTION(this);
    m_grantsAtDelete = m_grants.size();
    m_rxAtDelete = m_rxPerPort[8001];
    auto nas = m_ueNetDev.Get(0)->GetObject<NrUeNetDevice>()->GetNas()->GetObject<NrSlEpcUeNas>();
    nas->DeleteNrSlBearer(Create<NrSlQosRule>(m_qosRules.front()));
}

void
NrSlMultiLcDeleteBearerTestCase::DoRun()
{
    NS_LOG_FUNCTION(this << GetName());
    ScenarioConfig config;
    BuildScenario(config);
    // Packets are generated every 20 ms from BEARER_ACTIVATION_TIME + 20 ms; the
    // deletion falls midway between two, after the last grant of the earlier
    // packet (at most T2 = 33 slots, 8.25 ms) has ended
    const Time deleteTime = BEARER_ACTIVATION_TIME + MilliSeconds(210);
    Simulator::ScheduleWithContext(m_ueNetDev.Get(0)->GetNode()->GetId(),
                                   deleteTime,
                                   &NrSlMultiLcDeleteBearerTestCase::DeleteFirstBearer,
                                   this);
    Simulator::Run();

    NS_TEST_ASSERT_MSG_GT(m_rxAtDelete, 0, "First flow delivered nothing before the deletion");
    NS_TEST_ASSERT_MSG_EQ(m_rxPerPort[8001],
                          m_rxAtDelete,
                          "First flow packets were received after the deletion");
    for (uint16_t port : {8002, 8003})
    {
        NS_TEST_ASSERT_MSG_GT(m_txPerPort[port], 0, "No packet sent on port " << port);
        NS_TEST_ASSERT_MSG_EQ(m_rxPerPort[port],
                              m_txPerPort[port],
                              "Not all packets received on port " << port);
    }
    NS_TEST_ASSERT_MSG_LT(m_grantsAtDelete, m_grants.size(), "No grant after the deletion");
    for (std::size_t i = m_grantsAtDelete; i < m_grants.size(); i++)
    {
        NS_TEST_ASSERT_MSG_EQ(GetLcids(m_grants[i].grant).count(5),
                              0,
                              "Grant created after the deletion carries LCID 5");
    }
}

/**
 * @ingroup nr-test
 *
 * Test suite for multi-LC scheduling by the default sidelink scheduler.
 */
class NrSlMultiLcSchedulerTestSuite : public TestSuite
{
  public:
    NrSlMultiLcSchedulerTestSuite();
};

NrSlMultiLcSchedulerTestSuite::NrSlMultiLcSchedulerTestSuite()
    : TestSuite("nr-sl-scheduler-multi-lc", Type::SYSTEM)
{
    const std::set<uint8_t> allLcids{5, 6, 7};

    // Dynamic grants, groupcast, HARQ feedback: all three LCs share a grant,
    // with retransmissions spaced by MinTimeGapPsfch
    ScenarioConfig dynHarq;
    AddTestCase(new NrSlMultiLcGrantTestCase("Dynamic groupcast with HARQ feedback",
                                             dynHarq,
                                             {true, true, DST_L2_GROUPCAST, allLcids}),
                Duration::QUICK);

    // HARQ disabled: all three LCs share a grant, with a single transmission
    ScenarioConfig dynNoHarq;
    dynNoHarq.harqEnabled = false;
    AddTestCase(new NrSlMultiLcGrantTestCase("Dynamic groupcast without HARQ",
                                             dynNoHarq,
                                             {true, false, DST_L2_GROUPCAST, allLcids}),
                Duration::QUICK);

    // No PSFCH: blind retransmissions, and all sl-MaxTxTransNumPSSCH
    // transmissions fit in the selection window
    ScenarioConfig dynBlind;
    dynBlind.psfchPeriod = 0;
    AddTestCase(new NrSlMultiLcGrantTestCase("Dynamic groupcast with blind retransmissions",
                                             dynBlind,
                                             {true, false, DST_L2_GROUPCAST, allLcids}),
                Duration::QUICK);

    // Flows 1 and 2 dynamic, flow 3 SPS, equal priority: without
    // PriorityToSps the dynamic LCs are scheduled first
    ScenarioConfig prioDyn;
    prioDyn.flows[2].dynamic = false;
    AddTestCase(new NrSlMultiLcGrantTestCase("Priority tie without PriorityToSps",
                                             prioDyn,
                                             {true, true, DST_L2_GROUPCAST, {5, 6}}),
                Duration::QUICK);

    // Same as above with PriorityToSps: the SPS LC is scheduled first
    ScenarioConfig prioSps = prioDyn;
    prioSps.prioToSps = true;
    AddTestCase(new NrSlMultiLcGrantTestCase("Priority tie with PriorityToSps",
                                             prioSps,
                                             {false, true, DST_L2_GROUPCAST, {7}}),
                Duration::QUICK);

    // Unicast, groupcast and broadcast flows (one LC per destination), with
    // the broadcast flow at the highest priority
    ScenarioConfig prioBcast;
    prioBcast.flows[0].dstL2Id = DST_L2_UNICAST;
    prioBcast.flows[0].priority = 3;
    prioBcast.flows[1].dstL2Id = DST_L2_GROUPCAST;
    prioBcast.flows[1].priority = 2;
    prioBcast.flows[2].dstL2Id = DST_L2_BROADCAST;
    prioBcast.flows[2].priority = 1;
    AddTestCase(new NrSlMultiLcGrantTestCase("Highest-priority destination first",
                                             prioBcast,
                                             {true, false, DST_L2_BROADCAST, {5}}),
                Duration::QUICK);

    AddTestCase(new NrSlMultiLcTieBreakTestCase(16), Duration::QUICK);
    AddTestCase(new NrSlMultiLcDeleteBearerTestCase, Duration::QUICK);

    // All SPS, with flow 2 at a smaller RRI: LCs 5 and 7 (RRI 100 ms) may
    // share a grant, but LC 6 (RRI 50 ms) may not; flow 2's packets arrive
    // first, so its grant is the first created
    ScenarioConfig rri;
    for (auto& flow : rri.flows)
    {
        flow.dynamic = false;
        flow.rri = MilliSeconds(100);
    }
    rri.flows[1].rri = MilliSeconds(50);
    AddTestCase(new NrSlMultiLcGrantTestCase("SPS with non-uniform RRI",
                                             rri,
                                             {false, true, DST_L2_GROUPCAST, {6}},
                                             {5, 7},
                                             6),
                Duration::QUICK);
}

static NrSlMultiLcSchedulerTestSuite
    g_nrSlMultiLcSchedulerTestSuite; //!< Multi-LC scheduler test suite
