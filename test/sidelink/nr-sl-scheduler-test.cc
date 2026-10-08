// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/data-rate.h"
#include "ns3/double.h"
#include "ns3/integer.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-address-helper.h"
#include "ns3/log.h"
#include "ns3/mobility-model.h"
#include "ns3/node.h"
#include "ns3/nr-rrc-sap.h"
#include "ns3/nr-sl-comm-resource-pool.h"
#include "ns3/nr-sl-helper.h"
#include "ns3/nr-sl-ideal-mcs-controller.h"
#include "ns3/nr-sl-mcs-controller.h"
#include "ns3/nr-sl-preconfiguration-factory.h"
#include "ns3/nr-sl-qos-rule.h"
#include "ns3/nr-sl-radio-bearer-info.h"
#include "ns3/nr-sl-rlc-um.h"
#include "ns3/nr-sl-spectrum-phy.h"
#include "ns3/nr-sl-static-error-model.h"
#include "ns3/nr-sl-ue-mac-harq.h"
#include "ns3/nr-sl-ue-mac-scheduler-default.h"
#include "ns3/nr-sl-ue-mac.h"
#include "ns3/nr-sl-ue-rrc.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nstime.h"
#include "ns3/on-off-helper.h"
#include "ns3/packet-sink-helper.h"
#include "ns3/packet-sink.h"
#include "ns3/pointer.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/random-variable-stream.h"
#include "ns3/rng-seed-manager.h"
#include "ns3/seq-ts-header.h"
#include "ns3/seq-ts-size-header.h"
#include "ns3/single-model-spectrum-channel.h"
#include "ns3/string.h"
#include "ns3/test.h"
#include "ns3/udp-client.h"
#include "ns3/udp-server.h"
#include "ns3/uinteger.h"

#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlSchedulerTest");

/**
 * This test file can be used for defining tests of the NR SL schedulers
 * See also nr-sl-multi-lc-scheduler-test.cc which is a test of
 * multi-LC scheduling behavior.
 *
 * The test design is to use a base class, NrSlSchedulerTestCase, to provide
 * a simple two-node setup, and then to use subclasses to define traffic
 * and tests of the scheduler behavior
 */
class NrSlSchedulerTestCase : public TestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerTestCase
     * @param name Name of the test
     */
    NrSlSchedulerTestCase(const std::string& name)
        : TestCase(name)
    {
    }

  protected:
    Ptr<NrUeNetDevice> m_senderDevice;          //!<  Sender net device
    Ptr<NrUeNetDevice> m_receiverDevice;        //!< Receiver net device
    Ptr<NrSlHelper> m_nrSlHelper;               //!< NR SL helper
    Ptr<NrSlUeMacSchedulerDefault> m_scheduler; //!< Pointer to sender-side scheduler
    double m_slProbResourceKeep{0.0}; //!< Probability of keeping SPS resources at reselection
    uint16_t m_maxNumPerReserve{3};   //!< Maximum PSSCH resources per SCI (2 or 3)
    uint8_t m_maxSlHarqProcesses{16}; //!< Total HARQ process pool size
    uint8_t m_maxSlHarqProcessesMultiplePdu{4}; //!< HARQ processes reserved for SPS grants
    uint16_t m_psfchPeriod{0};                  //!< PSFCH period (0 disables HARQ feedback)
    uint8_t m_slMaxTxTransNumPssch{5};          //!< Maximum number of PSSCH transmissions
    uint8_t m_t1{2};                            //!< Start of the selection window (T1, slots)

  private:
    void DoSetup() override;
    void DoTeardown() override;

    uint32_t m_rngSeedCache{1}; //!< Cached value of RngSeed
    uint64_t m_rngRunCache{1};  //!< Cached value of RngRun
};

void
NrSlSchedulerTestCase::DoSetup()
{
    NS_LOG_FUNCTION(this);

    // Lock down the RngSeed and RngRun values for this test; cache previous values
    m_rngSeedCache = RngSeedManager::GetSeed();
    m_rngRunCache = RngSeedManager::GetRun();
    Config::SetGlobal("RngSeed", UintegerValue(1));
    Config::SetGlobal("RngRun", UintegerValue(1));

    // This configuration is intended to be as simple as possible to get two SL nodes
    // configured on a channel, without transmission impairments
    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto lossModel = CreateObject<FriisPropagationLossModel>();
    lossModel->GetObject<FriisPropagationLossModel>()->SetAttribute("Frequency",
                                                                    DoubleValue(793e6));
    channel->AddPropagationLossModel(lossModel);

    auto senderNode = CreateObject<Node>();
    auto receiverNode = CreateObject<Node>();
    NodeContainer nodes;
    nodes.Add(senderNode);
    nodes.Add(receiverNode);

    auto senderMobility = CreateObject<ConstantPositionMobilityModel>();
    senderMobility->SetPosition(Vector(0, 0, 0));
    senderNode->AggregateObject(senderMobility);
    auto receiverMobility = CreateObject<ConstantPositionMobilityModel>();
    receiverMobility->SetPosition(Vector(0, 10, 0));
    receiverNode->AggregateObject(receiverMobility);

    m_nrSlHelper = CreateObject<NrSlHelper>();
    m_nrSlHelper->SetPc5MacAttribute("MaxSidelinkProcess", UintegerValue(m_maxSlHarqProcesses));
    m_nrSlHelper->SetPc5MacAttribute("MaxSidelinkProcessMultiplePdu",
                                     UintegerValue(m_maxSlHarqProcessesMultiplePdu));
    m_nrSlHelper->SetPc5MacAttribute("EnableSensing", BooleanValue(false));
    m_nrSlHelper->SetPc5MacAttribute("T1", UintegerValue(m_t1));
    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
    slPreconfig->SetAttribute("ProbResourceKeep", DoubleValue(m_slProbResourceKeep));
    slPreconfig->SetAttribute("MaxNumPerReserve", UintegerValue(m_maxNumPerReserve));
    slPreconfig->SetAttribute("PsfchPeriod", UintegerValue(m_psfchPeriod));
    slPreconfig->SetAttribute("MaxTxTransNumPssch", UintegerValue(m_slMaxTxTransNumPssch));
    auto netDev = m_nrSlHelper->InstallPc5UeDevice(nodes, channel, 793e6, 10e6, slPreconfig);
    m_senderDevice = netDev.Get(0)->GetObject<NrUeNetDevice>();
    m_receiverDevice = netDev.Get(1)->GetObject<NrUeNetDevice>();
    NS_ASSERT_MSG(m_senderDevice && m_receiverDevice, "Downcast failed");

    // Configure internet
    InternetStackHelper internet;
    internet.Install(nodes);
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(netDev);

    // Assign m_scheduler
    m_scheduler =
        NrSlHelper::GetSlScheduler(m_senderDevice)->GetObject<NrSlUeMacSchedulerDefault>();
    // Set MCS to 0 for small TB sizes
    m_scheduler->SetAttribute("DefaultMcs", UintegerValue(0));

    // Assign some stream numbers to random variables used
    int64_t streamBase(1000);
    [[maybe_unused]] int64_t streamsUsed(0);
    streamsUsed = m_nrSlHelper->AssignStreams(netDev, streamBase);
    streamBase = 2000;
    streamsUsed = internet.AssignStreams(nodes, streamBase);
}

void
NrSlSchedulerTestCase::DoTeardown()
{
    NS_LOG_FUNCTION(this);
    // Restore the seed and run number that were in effect before this test
    Config::SetGlobal("RngSeed", UintegerValue(m_rngSeedCache));
    Config::SetGlobal("RngRun", UintegerValue(m_rngRunCache));
}

/**
 * This test case creates a test flow of ten packets, one per second,
 * starting around time 4 s.   The test checks that the MCS for
 * a destination can be configured to a non-default value even
 * before there is any traffic for that destination, and the test
 * also checks that the MCS for a destination can be changed
 * during the flow.
 */
class NrSlSchedulerMcsConfigTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerMcsConfigTestCase
     * @param name Name of the test
     */
    NrSlSchedulerMcsConfigTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    /**
     * MCS of a PSSCH reception and its time
     */
    struct TimeSeriesData
    {
        Time t;      //!< Reception time
        uint8_t mcs; //!< MCS of the reception
    };

    void DoRun() override;
    /**
     * Trace sink for PSSCH receptions; records the time and MCS
     * @param params the PSSCH reception trace parameters
     */
    void NotifySlPsschRx(SlRxDataPacketTraceParams params);
    /**
     * Configure the MCS for the receiver's destination L2 ID
     * @param mcs the MCS
     */
    void ChangeMcs(uint8_t mcs);
    /**
     * Check that the receptions in a time window used a given MCS
     * @param start the window start
     * @param stop the window stop
     * @param mcs the expected MCS
     */
    void CheckMcs(Time start, Time stop, uint8_t mcs);
    std::vector<TimeSeriesData> m_received; //!< Received PSSCH times and MCS values
};

void
NrSlSchedulerMcsConfigTestCase::ChangeMcs(uint8_t mcs)
{
    NS_LOG_FUNCTION(this << mcs);
    m_scheduler->SetMcs(2, mcs); // dstL2Id of receiver is 2
}

void
NrSlSchedulerMcsConfigTestCase::CheckMcs(Time start, Time stop, uint8_t mcs)
{
    NS_LOG_FUNCTION(this << start.As(Time::S) << stop.As(Time::S) << mcs);
    for (const auto& [timestamp, rxMcs] : m_received)
    {
        if (timestamp < start)
        {
            continue;
        }
        if (timestamp > stop)
        {
            break;
        }
        NS_LOG_DEBUG("Checking timestamp " << timestamp.As(Time::S) << " received MCS " << +rxMcs
                                           << " against expected MCS " << +mcs);
        NS_TEST_ASSERT_MSG_EQ(+mcs, +rxMcs, "MCS received " << +rxMcs << " not " << +mcs);
    }
}

void
NrSlSchedulerMcsConfigTestCase::NotifySlPsschRx(SlRxDataPacketTraceParams params)
{
    NS_LOG_FUNCTION(this);
    NS_LOG_DEBUG("DstL2Id " << params.m_dstL2Id << " mcs " << +params.m_mcs);
    TimeSeriesData d{Now(), params.m_mcs};
    m_received.push_back(d);
}

void
NrSlSchedulerMcsConfigTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    // Configure a small amount (10 packets) of user traffic
    uint32_t maxPackets{10};
    Time udpStart(Seconds(2));
    Time udpPacketInterval = Seconds(1);
    Time udpStop(Seconds(2) + maxPackets * udpPacketInterval + Seconds(1));
    uint32_t udpPacketSize(200);
    uint16_t udpPort(8000);

    // Set up the logical channel properties: dynamic grants, no HARQ
    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(20);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(20);

    // Configure and activate bearers
    Ipv4Address destination("7.0.0.2");
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_receiverDevice), rxRule);

    // Send 10 packets at a rate of a packet every second
    Address remoteAddress = InetSocketAddress(destination, udpPort);
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(maxPackets * udpPacketSize));
    DataRate dataRate{static_cast<uint64_t>(udpPacketSize * 8 / udpPacketInterval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    auto uniformRv = CreateObject<UniformRandomVariable>();
    uniformRv->SetAttribute("Max", DoubleValue(0.1)); // 100 ms
    uniformRv->SetStream(3000);
    clientApps.StartWithJitter(udpStart, uniformRv);
    clientApps.Stop(udpStop);
    ApplicationContainer serverApps;
    Address localAddress = InetSocketAddress(Ipv4Address::GetAny(), udpPort);
    PacketSinkHelper sidelinkSink("ns3::UdpSocketFactory", localAddress);
    sidelinkSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    serverApps = sidelinkSink.Install(m_receiverDevice->GetNode());
    serverApps.Start(udpStart);

    // Hook the receive NrSlSpectrumPhy PSCCH trace which provides the TB MCS
    auto rxSpectrumPhy =
        m_receiverDevice->GetPhy(0)->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
    rxSpectrumPhy->TraceConnectWithoutContext(
        "RxPsschTraceUe",
        MakeCallback(&NrSlSchedulerMcsConfigTestCase::NotifySlPsschRx, this));

    // Change the MCS from default of 0 to 1 at time 0.  This means that all initial data packets
    // should have an MCS of 1 (packets sent at times 2, 3, 4, 5, 6, 7).  At time 7.5 seconds,
    // change the MCS to 2 for the rest of the simulation.
    Simulator::ScheduleWithContext(0,
                                   Seconds(0),
                                   &NrSlSchedulerMcsConfigTestCase::ChangeMcs,
                                   this,
                                   1);
    Simulator::ScheduleWithContext(0,
                                   Seconds(7.5),
                                   &NrSlSchedulerMcsConfigTestCase::ChangeMcs,
                                   this,
                                   2);

    Simulator::Stop(udpStop);
    Simulator::Run();

    // Check that between times 0 and 7.5 s, only MCS 1 was received
    CheckMcs(Seconds(0), Seconds(7.5), 1);
    // Check that between times 7.5 and 13 s, only MCS 2 was received
    CheckMcs(Seconds(10), Seconds(13), 2);
    Simulator::Destroy();
}

/**
 * This test case verifies that when a packet is larger than the maximum TB size
 * at the configured MCS, multiple grants (for multiple TBs) are created at the
 * same scheduling trigger time.
 *
 * At MCS 0 with the default subchannel configuration, a 300-byte UDP payload
 * should require two TBs (a single TB in this configuration can accommodate
 * a 148-byte UDP payload, fitting within a 183 byte RLC PDU).
 */
class NrSlSchedulerMultipleTbTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerMultipleTbTestCase
     * @param name Name of the test
     */
    NrSlSchedulerMultipleTbTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for the scheduling report
     * @param report the scheduling report
     */
    void NotifySchedulingReport(const NrSlUeMacSchedulerDefault::SchedulingReport& report);

    /**
     * Structure to record scheduling events
     */
    struct SchedulingEvent
    {
        SfnSf sfn;              //!< Scheduling trigger time
        uint8_t harqId;         //!< HARQ ID assigned
        uint16_t lSubch;        //!< Number of subchannels
        uint32_t numCandidates; //!< Number of candidate resources
    };

    std::vector<SchedulingEvent> m_events; //!< Recorded scheduling events
};

void
NrSlSchedulerMultipleTbTestCase::NotifySchedulingReport(
    const NrSlUeMacSchedulerDefault::SchedulingReport& report)
{
    const auto& grant = report.m_grant;
    NS_LOG_FUNCTION(this << report.m_sfn << +grant.harqId);
    if (grant.isDynamic)
    {
        SchedulingEvent event;
        event.sfn = report.m_sfn;
        event.harqId = grant.harqId;
        event.lSubch = report.m_transmissionParams.m_lSubch;
        event.numCandidates = report.m_filteredCandidates.size();
        m_events.push_back(event);
        NS_LOG_DEBUG("Scheduling event at " << report.m_sfn << " HARQ ID " << +grant.harqId
                                            << " lSubch " << event.lSubch << " candidates "
                                            << event.numCandidates);
    }
}

void
NrSlSchedulerMultipleTbTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    // Configure traffic with a packet size larger than TB size at MCS 0
    // At MCS 0 and 5 subchannels with HARQ and PSFCH disabled, the TB size
    // is 185 bytes, so a 300-byte UDP payload should require 2 TBs
    Time udpStart(Seconds(3));
    Time udpStop(Seconds(5));
    uint32_t udpPacketSize(300);
    uint16_t udpPort(8000);

    // Set up the logical channel properties: dynamic grants, no HARQ
    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);
    Ipv4Address destination("7.0.0.2");
    Address remoteAddress = InetSocketAddress(destination, udpPort);
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    // Send a single packet
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(udpPacketSize));
    sidelinkClient.SetAttribute("DataRate", DataRateValue(DataRate("1Mbps")));
    sidelinkClient.SetAttribute("PacketSize", UintegerValue(udpPacketSize));
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    clientApps.Start(udpStart);
    clientApps.Stop(udpStop);

    // Hook the SchedulingReport trace
    m_scheduler->TraceConnectWithoutContext(
        "SchedulingReport",
        MakeCallback(&NrSlSchedulerMultipleTbTestCase::NotifySchedulingReport, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    // Verify that we received scheduling events (assert since we cannot continue without events)
    NS_TEST_ASSERT_MSG_GT(m_events.size(), 0, "Expected at least one scheduling event");

    // Group events by trigger time (SfnSf)
    std::map<uint64_t, std::vector<SchedulingEvent>> eventsByTrigger;
    for (const auto& event : m_events)
    {
        eventsByTrigger[event.sfn.Normalize()].push_back(event);
    }
    NS_TEST_EXPECT_MSG_EQ(eventsByTrigger.size(),
                          1,
                          "Expected all scheduling to occur in the same slot");
    NS_TEST_EXPECT_MSG_EQ(m_events.size(), 2, "Expected two dynamic grants");

    // Check that candidate resources decreased between grants
    NS_TEST_EXPECT_MSG_LT(m_events[1].numCandidates,
                          m_events[0].numCandidates,
                          "Expected candidate resources to decrease after first grant");

    Simulator::Destroy();
}

/**
 * This test case verifies the CalculateNumTbNeeded() logic by sending
 * a packet that fits in a single TB and verifying only one grant is created.
 *
 * At MCS 0, five subchannels, and 12 symbols of PSSCH, TB size is 185 bytes.
 */
class NrSlSchedulerNumTbCalculationTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    NrSlSchedulerNumTbCalculationTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for grant creation
     * @param grant the grant created
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);

    uint32_t m_grantCount{0}; //!< Number of grants created
};

void
NrSlSchedulerNumTbCalculationTestCase::NotifyGrantCreated(
    const NrSlUeMacScheduler::GrantInfo& grant,
    [[maybe_unused]] uint16_t psfchPeriod)
{
    NS_LOG_FUNCTION(this);
    NS_LOG_DEBUG("Grant created at " << grant.allocationTime << " HARQ ID " << +grant.harqId
                                     << " TX slot " << grant.slotAllocations.begin()->sfn
                                     << " dynamic: " << grant.isDynamic);
    if (grant.isDynamic)
    {
        m_grantCount++;
    }
}

void
NrSlSchedulerNumTbCalculationTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time udpStart(Seconds(3));
    Time udpStop(Seconds(5));
    // Test case: 148-byte packet should expand to 183-byte RLC PDU, fitting exactly within
    // one 185-byte TB (that allows for 2 bytes MAC subheader overhead).
    // 148 byte UDP payload becomes 176 byte IP datagram: 8 bytes (UDP) + 20 bytes (IP)
    // 176 byte IP packet becomes 183 byte RLC PDU: 5 bytes PDCP header + 2 bytes RLC header
    uint32_t udpPacketSize(148);
    uint16_t udpPort(8000);

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);
    Ipv4Address destination("7.0.0.2");
    Address remoteAddress = InetSocketAddress(destination, udpPort);
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(udpPacketSize));
    sidelinkClient.SetAttribute("DataRate", DataRateValue(DataRate("1Mbps")));
    sidelinkClient.SetAttribute("PacketSize", UintegerValue(udpPacketSize));
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    clientApps.Start(udpStart);
    clientApps.Stop(udpStop);

    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        MakeCallback(&NrSlSchedulerNumTbCalculationTestCase::NotifyGrantCreated, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    NS_TEST_EXPECT_MSG_EQ(m_grantCount, 1, "Expected 1 grant for 185-byte TB at MCS 0");

    Simulator::Destroy();
}

/**
 * This test case verifies that when a very large packet requires more TBs than
 * available HARQ process IDs, the scheduler:
 * 1. Creates exactly 16 grants (all available HARQ IDs) at the first opportunity
 * 2. Creates additional grants one-by-one as HARQ processes free up
 *
 * At MCS 0 with TB size 185 bytes (payload 183 bytes), a 4000-byte packet
 * needs approximately 23 TBs. The buffer includes protocol overhead:
 * - UDP header: 8 bytes
 * - IP header: 20 bytes
 * - PDCP header: 5 bytes
 * - RLC header: 2 bytes
 * Total: approx. 4037 bytes RLC SDU, requiring ceil(4037/183) = 23 TBs.
 *
 * With 16 HARQ IDs available, the first trigger creates 16 grants, and the
 * remaining 7 are created as HARQ processes expire (one per slot when HARQ
 * retransmissions are disabled). Each grant uses all subchannels, so there
 * can be at most one grant per slot.
 */
class NrSlSchedulerHarqExhaustionTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    NrSlSchedulerHarqExhaustionTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for grant creation
     * @param grant the grant created
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);

    /**
     * Record of a grant creation
     */
    struct GrantCreatedEvent
    {
        Time allocationTime;    //!< Time the grant was created
        uint8_t harqId;         //!< HARQ process ID of the grant
        SfnSf transmissionSlot; //!< First transmission slot for this grant
    };

    std::vector<GrantCreatedEvent> m_createdEvents; //!< Grant creation records
};

void
NrSlSchedulerHarqExhaustionTestCase::NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant,
                                                        [[maybe_unused]] uint16_t psfchPeriod)
{
    if (grant.isDynamic)
    {
        GrantCreatedEvent event;
        event.allocationTime = grant.allocationTime;
        event.harqId = grant.harqId;
        // Get the first (and typically only) transmission slot for this grant
        NS_ASSERT_MSG(!grant.slotAllocations.empty(), "Grant has no slot allocations");
        event.transmissionSlot = grant.slotAllocations.begin()->sfn;
        m_createdEvents.push_back(event);
        NS_LOG_DEBUG("Grant created at " << grant.allocationTime << " HARQ ID " << +grant.harqId
                                         << " TX slot " << event.transmissionSlot);
    }
}

void
NrSlSchedulerHarqExhaustionTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    // Send a 4000-byte UDP payload in one packet that requires 23 TBs at MCS 0
    // With 16 HARQ IDs available, the first batch creates 16 grants, then 7 more later
    Time udpStart(Seconds(3));
    Time udpStop(Seconds(6));
    uint32_t udpPacketSize(4000);
    uint16_t udpPort(8000);

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false; // Disable HARQ retransmissions
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);
    Ipv4Address destination("7.0.0.2");
    Address remoteAddress = InetSocketAddress(destination, udpPort);
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(udpPacketSize));
    sidelinkClient.SetAttribute("DataRate", DataRateValue(DataRate("1Mbps")));
    sidelinkClient.SetAttribute("PacketSize", UintegerValue(udpPacketSize));
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    clientApps.Start(udpStart);
    clientApps.Stop(udpStop);

    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        MakeCallback(&NrSlSchedulerHarqExhaustionTestCase::NotifyGrantCreated, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    // Verify that grants were created
    NS_TEST_ASSERT_MSG_GT(m_createdEvents.size(), 0, "Expected at least one grant created");

    // Group created grants by allocation time
    std::map<Time, std::vector<GrantCreatedEvent>> eventsByAllocationTime;
    for (const auto& event : m_createdEvents)
    {
        eventsByAllocationTime[event.allocationTime].push_back(event);
    }

    // The first allocation time should have exactly 16 grants (using all HARQ process IDs).
    // The initial allocation computes ceil(4035/183) = 23 TBs.  After initially
    // allocated HARQ IDs are freed, and the scheduler subtracts already allocated
    // capacity, the additional grants account for per-segment RLC header overhead,
    // ensuring enough capacity to drain the buffer without an extra grant.
    constexpr uint32_t maxHarqIds = 16;
    constexpr uint32_t expectedTotalGrants = 23;
    constexpr uint32_t expectedLaterGrants = expectedTotalGrants - maxHarqIds;

    auto firstBatch = eventsByAllocationTime.begin();
    Time firstBatchTime = firstBatch->first;
    NS_TEST_EXPECT_MSG_EQ(firstBatch->second.size(),
                          maxHarqIds,
                          "First trigger should create exactly 16 grants");
    NS_LOG_INFO("First batch at " << firstBatchTime << " created " << firstBatch->second.size()
                                  << " grants");

    // Verify that all grants have unique transmission slots.
    // Since each TB occupies all subchannels, there can be at most one grant per slot.
    std::set<uint64_t> uniqueTransmissionSlots;
    for (const auto& event : m_createdEvents)
    {
        uint64_t slotNormalized = event.transmissionSlot.Normalize();
        NS_LOG_DEBUG("Grant HARQ ID " << +event.harqId << " uses TX slot " << slotNormalized);
        uniqueTransmissionSlots.insert(slotNormalized);
    }
    NS_TEST_EXPECT_MSG_EQ(uniqueTransmissionSlots.size(),
                          m_createdEvents.size(),
                          "All grants must have unique transmission slots");

    // Count grants and verify timing
    uint32_t totalGrants = 0;
    uint32_t laterGrants = 0;
    std::set<Time> laterAllocationTimes;

    for (const auto& [allocTime, events] : eventsByAllocationTime)
    {
        totalGrants += events.size();
        if (allocTime > firstBatchTime)
        {
            laterGrants += events.size();
            laterAllocationTimes.insert(allocTime);
            NS_LOG_INFO("Later grant(s) at " << allocTime << ": " << events.size() << " grant(s)");
        }
    }

    // Verify total grants matches expected
    NS_TEST_EXPECT_MSG_EQ(totalGrants,
                          expectedTotalGrants,
                          "Should create 23 total grants for single packet with 4000-byte payload");

    // Verify the number of later grants
    NS_TEST_EXPECT_MSG_EQ(laterGrants,
                          expectedLaterGrants,
                          "Should create 7 grants after HARQ processes become available");

    // Since each grant uses a unique slot and HARQ processes are freed one slot
    // after transmission, HARQ IDs should free up one at a time (staggered).
    // Therefore, each later grant should be created at a different allocation time.
    NS_TEST_EXPECT_MSG_EQ(laterAllocationTimes.size(),
                          expectedLaterGrants,
                          "Each later grant should have a unique allocation time "
                          "(HARQ IDs free up one per slot)");

    NS_LOG_INFO("Test completed: " << totalGrants << " grants across "
                                   << eventsByAllocationTime.size() << " allocation times");
    Simulator::Destroy();
}

/**
 * This test case checks baseline SPS grant behavior by sending 100
 * packets at 20 ms intervals on an SPS logical channel and confirming
 * that all packets are received with end-to-end latency under 20 ms.
 * Resources are reselected at three times.
 *
 * The test uses a 40-byte UDP payload (RLC PDU approx. 75 bytes), within
 * the single TB capacity at MCS 0 (183 bytes).  With an RRI of 20 ms
 * matching the packet interval, the test checks that no grant
 * opportunities are missed by looking at end-to-end latency.
 */
class NrSlSchedulerSpsTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    NrSlSchedulerSpsTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for packet reception at the PacketSink
     * @param p the packet
     * @param from the source address
     * @param to the destination address
     * @param header the SeqTsSize header
     */
    void ReceivePacket(Ptr<const Packet> p,
                       const Address& from,
                       const Address& to,
                       const SeqTsSizeHeader& header);

    uint32_t m_rxCount{0};           //!< Packets received
    Time m_maxLatency{Seconds(0)};   //!< Maximum end-to-end latency
    uint32_t m_latencyViolations{0}; //!< Packets received with latency of 20 ms or more
};

void
NrSlSchedulerSpsTestCase::ReceivePacket([[maybe_unused]] Ptr<const Packet> p,
                                        [[maybe_unused]] const Address& from,
                                        [[maybe_unused]] const Address& to,
                                        const SeqTsSizeHeader& header)
{
    NS_LOG_FUNCTION(this << p);
    m_rxCount++;
    Time latency = Simulator::Now() - header.GetTs();
    if (latency > m_maxLatency)
    {
        m_maxLatency = latency;
    }
    NS_LOG_INFO("Rx packet seq=" << header.GetSeq() << " latency=" << latency.As(Time::MS));
    if (latency >= MilliSeconds(20))
    {
        m_latencyViolations++;
        NS_LOG_INFO("Latency violation: seq=" << header.GetSeq()
                                              << " latency=" << latency.As(Time::MS));
    }
}

void
NrSlSchedulerSpsTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time udpStart(Seconds(3));
    Time udpStop(Seconds(7));
    uint32_t udpPacketSize(40);
    uint16_t udpPort(8000);
    uint32_t numPackets(100);
    Time packetInterval(MilliSeconds(20));

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(20);
    slInfo.m_dynamic = false;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(20);
    Ipv4Address destination("7.0.0.2");
    Address remoteAddress = InetSocketAddress(destination, udpPort);
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    // Sender: 1000 packets of 40 bytes at 20 ms intervals
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(numPackets * udpPacketSize));
    DataRate dataRate{static_cast<uint64_t>(udpPacketSize * 8 / packetInterval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    clientApps.Start(udpStart);
    clientApps.Stop(udpStop);

    // Receiver: PacketSink with SeqTsSize header for latency measurement
    Address localAddress = InetSocketAddress(Ipv4Address::GetAny(), udpPort);
    PacketSinkHelper sidelinkSink("ns3::UdpSocketFactory", localAddress);
    sidelinkSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    ApplicationContainer serverApps = sidelinkSink.Install(m_receiverDevice->GetNode());
    serverApps.Start(udpStart);

    serverApps.Get(0)->TraceConnectWithoutContext(
        "RxWithSeqTsSize",
        MakeCallback(&NrSlSchedulerSpsTestCase::ReceivePacket, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    NS_LOG_INFO("SPS baseline test: received "
                << m_rxCount << " of " << numPackets << " packets, max latency "
                << m_maxLatency.As(Time::MS) << ", violations " << m_latencyViolations);

    NS_TEST_EXPECT_MSG_EQ(m_rxCount,
                          numPackets,
                          "Expected " << numPackets << " packets but received " << m_rxCount);
    NS_TEST_EXPECT_MSG_EQ(m_latencyViolations,
                          0,
                          "Expected 0 latency violations but got "
                              << m_latencyViolations << " (max latency "
                              << m_maxLatency.As(Time::MS) << ")");

    Simulator::Destroy();
}

/**
 * This test case is a clone of NrSlSchedulerSpsTestCase that adds
 * instrumentation for the scheduling offset histogram (number of slots
 * past T1 that the actual TB transmission occurs) and will eventually
 * be extended with jittered packet arrivals to test supplemental
 * dynamic grant generation.
 */
class NrSlSchedulerSpsJitterTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     * @param packetSize the UDP packet size
     * @param expectSupplemental whether to expect supplemental dynamic grants
     * @param mcs the MCS to use
     */
    NrSlSchedulerSpsJitterTestCase(const std::string& name,
                                   uint32_t packetSize,
                                   bool expectSupplemental,
                                   uint8_t mcs = 0)
        : NrSlSchedulerTestCase(name),
          m_packetSize(packetSize),
          m_expectSupplemental(expectSupplemental),
          m_mcs(mcs)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for packet reception at the UdpServer
     * @param p the packet
     */
    void ReceivePacket(Ptr<const Packet> p);
    /**
     * Change the UdpClient packet interval
     * @param newInterval the new interval
     */
    void ChangeInterval(Time newInterval);
    /**
     * Trace sink for the scheduling report
     * @param report the scheduling report
     */
    void NotifySchedulingReport(const NrSlUeMacSchedulerDefault::SchedulingReport& report);

    uint32_t m_packetSize{40};            //!< UDP packet size
    bool m_expectSupplemental{false};     //!< Whether to expect supplemental dynamic grants
    uint8_t m_mcs{0};                     //!< MCS to use
    Ptr<UdpClient> m_udpClient;           //!< Sender app (held for later jitter injection)
    uint32_t m_rxCount{0};                //!< Packets received
    Time m_maxLatency{Seconds(0)};        //!< Maximum end-to-end latency
    uint32_t m_latencyViolations{0};      //!< Packets received with latency of 20 ms or more
    uint32_t m_supplementalGrantCount{0}; //!< Count of supplemental dynamic grants observed
    std::map<int64_t, uint32_t> m_txOffsetHistogram; //!< Histogram: slots past T1 -> count
};

void
NrSlSchedulerSpsJitterTestCase::ReceivePacket(Ptr<const Packet> p)
{
    SeqTsHeader seqTs;
    p->PeekHeader(seqTs);
    m_rxCount++;
    Time latency = Simulator::Now() - seqTs.GetTs();
    if (latency > m_maxLatency)
    {
        m_maxLatency = latency;
    }
    NS_LOG_DEBUG("Rx packet seq=" << seqTs.GetSeq() << " latency=" << latency.As(Time::MS));
    if (latency >= MilliSeconds(20))
    {
        m_latencyViolations++;
        NS_LOG_INFO("Latency violation: seq=" << seqTs.GetSeq()
                                              << " latency=" << latency.As(Time::MS));
    }
}

void
NrSlSchedulerSpsJitterTestCase::ChangeInterval(Time newInterval)
{
    NS_LOG_INFO("Changing UdpClient interval to " << newInterval.As(Time::MS));
    m_udpClient->SetAttribute("Interval", TimeValue(newInterval));
}

void
NrSlSchedulerSpsJitterTestCase::NotifySchedulingReport(
    const NrSlUeMacSchedulerDefault::SchedulingReport& report)
{
    const auto& grant = report.m_grant;
    if (grant.isDynamic)
    {
        m_supplementalGrantCount++;
        NS_LOG_INFO("Supplemental dynamic grant detected, HARQ ID " << +grant.harqId);
        return;
    }
    if (grant.slotAllocations.empty())
    {
        return;
    }
    // Find the first NDI slot (ndi == 1)
    for (const auto& slot : grant.slotAllocations)
    {
        if (slot.ndi == 1)
        {
            auto txSlot = static_cast<int64_t>(slot.sfn.Normalize());
            int64_t earliestSlot = static_cast<int64_t>(report.m_sfn.Normalize()) + report.m_t1;
            int64_t offset = txSlot - earliestSlot;
            m_txOffsetHistogram[offset]++;
            NS_LOG_INFO("SPS grant: scheduling sfn=" << report.m_sfn << " T1=" << +report.m_t1
                                                     << " first TX sfn=" << slot.sfn
                                                     << " offset=" << offset << " slots past T1");
            break;
        }
    }
}

void
NrSlSchedulerSpsJitterTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    // Set a specific stream to achieve a certain scheduling outcome
    m_scheduler->AssignStreams(60);

    if (m_mcs > 0)
    {
        m_scheduler->SetMcs(2, m_mcs);
    }

    Time udpStart(Seconds(3));
    Time udpStop(Seconds(3.25));
    uint32_t udpPacketSize(m_packetSize);
    uint16_t udpPort(8000);
    uint32_t numPackets(10);
    Time packetInterval(MilliSeconds(20));

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(20);
    slInfo.m_dynamic = false;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(20);
    Ipv4Address destination("7.0.0.2");
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    // Sender: UdpClient sends packets at 20 ms intervals
    // UdpClient prepends a SeqTsHeader (12 bytes) to each packet
    m_udpClient = CreateObject<UdpClient>();
    m_udpClient->SetAttribute("Remote", AddressValue(InetSocketAddress(destination, udpPort)));
    m_udpClient->SetAttribute("MaxPackets", UintegerValue(numPackets));
    m_udpClient->SetAttribute("Interval", TimeValue(packetInterval));
    m_udpClient->SetAttribute("PacketSize", UintegerValue(udpPacketSize));
    m_senderDevice->GetNode()->AddApplication(m_udpClient);
    m_udpClient->SetStartTime(udpStart);
    m_udpClient->SetStopTime(udpStop);

    // Receiver: UdpServer listens on the same port
    auto udpServer = CreateObject<UdpServer>();
    udpServer->SetAttribute("Port", UintegerValue(udpPort));
    m_receiverDevice->GetNode()->AddApplication(udpServer);
    udpServer->SetStartTime(udpStart);
    udpServer->SetStopTime(udpStop);

    udpServer->TraceConnectWithoutContext(
        "RxWithoutAddress",
        MakeCallback(&NrSlSchedulerSpsJitterTestCase::ReceivePacket, this));

    m_scheduler->TraceConnectWithoutContext(
        "SchedulingReport",
        MakeCallback(&NrSlSchedulerSpsJitterTestCase::NotifySchedulingReport, this));

    // Delay one packet by 10ms to force a missed SPS TX opportunity.
    //
    // Packets sent starting at sequence number 0 at 3.000s, at 20ms intervals
    // The SPS grant transmission slot is set up to
    // The second SPS grant (offset=7, T1=2) has TX slots at 3.989, 4.009, 4.029, ...
    // and publication (T1=2ms before TX) at 3.987, 4.007, 4.027, ...
    //
    // Three interval changes create a delay-then-compensate pattern:
    //   t=3.055: interval=30ms -> seq 4 delayed to 3.060 + 0.030 = 3.090 (10ms late)
    //   t=3.085: interval=10ms -> seq 5 accelerated to 3.090 + 0.010 -> corrected to 4.000
    //   t=3.095: interval=20ms -> seq 6 is scheduled at  at 4.020+20 = 4.040 (normal)
    //
    // Effect on TX slots:
    // - TX 4.009 (pub 4.007): seq 50 not yet in buffer (arrives 4.010) -> LOST TX
    // - TX 4.029 (pub 4.027): seq 50 (4.010) and seq 51 (4.020) both in buffer,
    //   both fit in one TB (2*75 < 183 bytes), both transmitted
    // - seq 50 latency: 4.029 + prop - 4.010 ~= 20ms (violation)
    // - seq 51 latency: 4.029 + prop - 4.020 ~= 10ms (normal)
    // - seq 52 onward: back to normal 10ms latency
    Simulator::Schedule(Seconds(3.055),
                        &NrSlSchedulerSpsJitterTestCase::ChangeInterval,
                        this,
                        MilliSeconds(30));
    Simulator::Schedule(Seconds(3.085),
                        &NrSlSchedulerSpsJitterTestCase::ChangeInterval,
                        this,
                        MilliSeconds(10));
    Simulator::Schedule(Seconds(3.095),
                        &NrSlSchedulerSpsJitterTestCase::ChangeInterval,
                        this,
                        MilliSeconds(20));

    Simulator::Stop(udpStop);
    Simulator::Run();

    // Log the TX offset histogram
    NS_LOG_INFO("SPS TX offset histogram (slots past T1):");
    for (const auto& [offset, count] : m_txOffsetHistogram)
    {
        NS_LOG_INFO("  offset=" << offset << " slots: " << count << " grants");
    }

    NS_LOG_INFO("SPS jitter test: received "
                << m_rxCount << " of " << numPackets << " packets, max latency "
                << m_maxLatency.As(Time::MS) << ", violations " << m_latencyViolations);

    NS_TEST_EXPECT_MSG_EQ(m_rxCount,
                          numPackets,
                          "Expected " << numPackets << " packets but received " << m_rxCount);
    NS_TEST_EXPECT_MSG_EQ(m_latencyViolations,
                          0,
                          "Expected 0 latency violations (supplemental grant should clear "
                          "backlog) but got "
                              << m_latencyViolations << " (max latency "
                              << m_maxLatency.As(Time::MS) << ")");

    if (m_expectSupplemental)
    {
        NS_TEST_EXPECT_MSG_EQ(m_supplementalGrantCount,
                              1u,
                              "Expected 1 supplemental dynamic grant but got "
                                  << m_supplementalGrantCount);
    }
    else
    {
        NS_TEST_EXPECT_MSG_EQ(m_supplementalGrantCount,
                              0u,
                              "Expected no supplemental grants (TB capacity should absorb "
                              "backlog) but got "
                                  << m_supplementalGrantCount);
    }

    Simulator::Destroy();
}

/**
 * This test case verifies that TB expansion at grant publication time
 * allows a dynamic grant to carry more data than the original buffer
 * that triggered it.
 *
 * A 20-byte UdpClient packet (which includes the 12-byte SeqTsHeader)
 * expands to a 53-byte RLC SDU (20 + 8 UDP + 20 IP + 5 PDCP), producing
 * a 55-byte buffer status (53 + 2 estimated RLC header).  At MCS 14, the
 * scheduler fits this in 1 subchannel (TB 253 bytes, payload 251 bytes).
 * Two packets are sent 2 ms apart so that the first packet triggers a
 * grant sized for 55 bytes before the second packet arrives.  The second
 * packet arrives before the first grant publishes (T1=2 slots), and
 * triggers a second grant for the excess.  At publication of the first
 * grant, TB expansion gives the full 251-byte payload to the RLC, which
 * dequeues both packets (110 bytes total).  The test asserts that both
 * packets are received at the receiver before the second dynamic grant is
 * published, proving that the first grant carried both packets via TB
 * expansion.
 */
class NrSlSchedulerDynamicTbExpansionTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    NrSlSchedulerDynamicTbExpansionTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for grant creation
     * @param grant the grant created
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);
    /**
     * Trace sink for grant publication
     * @param grant the grant published
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantPublished(const NrSlUeMac::NrSlGrant& grant, uint16_t psfchPeriod);
    /**
     * Trace sink for packet reception at the UdpServer
     * @param p the packet
     */
    void ReceivePacket(Ptr<const Packet> p);

    uint32_t m_grantCount{0};             //!< Dynamic grants created (via GrantCreated)
    uint32_t m_publishCount{0};           //!< Grants published (via GrantPublished)
    uint32_t m_rxCount{0};                //!< Packets received (via UdpServer Rx)
    uint32_t m_rxCountAtSecondPublish{0}; //!< Rx count when second grant publishes
};

void
NrSlSchedulerDynamicTbExpansionTestCase::NotifyGrantCreated(
    const NrSlUeMacScheduler::GrantInfo& grant,
    [[maybe_unused]] uint16_t psfchPeriod)
{
    if (grant.isDynamic)
    {
        m_grantCount++;
        NS_LOG_INFO("Dynamic grant " << m_grantCount << " created at " << grant.allocationTime
                                     << " HARQ ID " << +grant.harqId);
    }
}

void
NrSlSchedulerDynamicTbExpansionTestCase::NotifyGrantPublished(
    [[maybe_unused]] const NrSlUeMac::NrSlGrant& grant,
    [[maybe_unused]] uint16_t psfchPeriod)
{
    m_publishCount++;
    NS_LOG_INFO("Grant published (count " << m_publishCount << ") HARQ ID " << +grant.harqId
                                          << " at " << Now().As(Time::MS)
                                          << ", rxCount=" << m_rxCount);
    if (m_publishCount == 2)
    {
        m_rxCountAtSecondPublish = m_rxCount;
    }
}

void
NrSlSchedulerDynamicTbExpansionTestCase::ReceivePacket(Ptr<const Packet> p)
{
    m_rxCount++;
    NS_LOG_INFO("Packet " << m_rxCount << " received at " << Now().As(Time::MS)
                          << " size=" << p->GetSize());
}

void
NrSlSchedulerDynamicTbExpansionTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    // Set MCS to 14 for dstL2Id=2 (receiver).  At MCS 14 with 1 subchannel,
    // TB size is 253 bytes (payload 251 bytes), which is large enough to
    // hold two 20-byte packets (110 bytes total) after TB expansion.
    m_scheduler->SetMcs(2, 14);

    Time udpStart(Seconds(3));
    Time udpStop(Seconds(3.1));
    uint32_t udpPacketSize(20);
    uint16_t udpPort(8000);

    // Set up the logical channel properties: dynamic grants, no HARQ
    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);
    Ipv4Address destination("7.0.0.2");
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    // Send two packets 2 ms apart.  The 2 ms gap ensures that the first
    // packet triggers a grant (at the next 1 ms slot boundary) before the
    // second packet arrives.  The second packet arrives before the first
    // grant publishes (publication is at least T1=2 slots after scheduling).
    auto client = CreateObject<UdpClient>();
    client->SetAttribute("Remote", AddressValue(InetSocketAddress(destination, udpPort)));
    client->SetAttribute("MaxPackets", UintegerValue(2));
    client->SetAttribute("Interval", TimeValue(MilliSeconds(2)));
    client->SetAttribute("PacketSize", UintegerValue(udpPacketSize));
    m_senderDevice->GetNode()->AddApplication(client);
    client->SetStartTime(udpStart);
    client->SetStopTime(udpStop);

    // Receiver
    auto udpServer = CreateObject<UdpServer>();
    udpServer->SetAttribute("Port", UintegerValue(udpPort));
    m_receiverDevice->GetNode()->AddApplication(udpServer);
    udpServer->SetStartTime(udpStart);
    udpServer->SetStopTime(udpStop);

    udpServer->TraceConnectWithoutContext(
        "RxWithoutAddress",
        MakeCallback(&NrSlSchedulerDynamicTbExpansionTestCase::ReceivePacket, this));

    // Connect scheduler traces
    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        MakeCallback(&NrSlSchedulerDynamicTbExpansionTestCase::NotifyGrantCreated, this));
    m_scheduler->TraceConnectWithoutContext(
        "GrantPublished",
        MakeCallback(&NrSlSchedulerDynamicTbExpansionTestCase::NotifyGrantPublished, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    NS_LOG_INFO("Dynamic TB expansion test: "
                << m_grantCount << " grants created, " << m_publishCount << " published, "
                << m_rxCount << " packets received, "
                << "rxCountAtSecondPublish=" << m_rxCountAtSecondPublish);

    NS_TEST_EXPECT_MSG_EQ(m_grantCount,
                          2,
                          "Expected 2 dynamic grants (one per scheduling trigger)");
    NS_TEST_EXPECT_MSG_EQ(m_rxCount, 2, "Expected both packets received");
    NS_TEST_EXPECT_MSG_EQ(m_rxCountAtSecondPublish,
                          2,
                          "Expected both packets received before second grant published "
                          "(TB expansion should drain both in first grant)");

    Simulator::Destroy();
}

/**
 * This test case verifies that, for dynamic grants, data already allocated
 * to existing grants is subtracted once from the buffer of logical channels
 * with different priorities to one destination.
 *
 * Two dynamic logical channels to one destination have priorities 1 and 2.
 * A 100-byte packet on each channel triggers a first grant carrying both.
 * One slot later, a 40-byte packet on each channel arrives before the first
 * grant is published (T1 = 2 slots).  The new data is smaller than the data
 * already allocated to each channel, so subtracting the allocation of both
 * channels once per priority level would leave nothing to schedule.  The
 * test asserts that a second dynamic grant is created before the first one
 * is published, and that all packets are received.
 */
class NrSlSchedulerDynamicMultiPriorityTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    NrSlSchedulerDynamicMultiPriorityTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for grant creation
     * @param grant the grant created
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);
    /**
     * Trace sink for grant publication
     * @param grant the grant published
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantPublished(const NrSlUeMac::NrSlGrant& grant, uint16_t psfchPeriod);
    /**
     * Trace sink for packet reception at a UdpServer
     * @param p the packet
     */
    void ReceivePacket(Ptr<const Packet> p);

    uint32_t m_grantCount{0};               //!< Dynamic grants created
    uint32_t m_publishCount{0};             //!< Grants published
    uint32_t m_grantsBeforeFirstPublish{0}; //!< Dynamic grants created before first publication
    uint32_t m_rxCount{0};                  //!< Packets received
};

void
NrSlSchedulerDynamicMultiPriorityTestCase::NotifyGrantCreated(
    const NrSlUeMacScheduler::GrantInfo& grant,
    [[maybe_unused]] uint16_t psfchPeriod)
{
    if (grant.isDynamic)
    {
        m_grantCount++;
        if (m_publishCount == 0)
        {
            m_grantsBeforeFirstPublish++;
        }
        NS_LOG_INFO("Dynamic grant " << m_grantCount << " created at " << Now().As(Time::MS)
                                     << " HARQ ID " << +grant.harqId << " TB size "
                                     << grant.tbSize);
    }
}

void
NrSlSchedulerDynamicMultiPriorityTestCase::NotifyGrantPublished(
    [[maybe_unused]] const NrSlUeMac::NrSlGrant& grant,
    [[maybe_unused]] uint16_t psfchPeriod)
{
    m_publishCount++;
    NS_LOG_INFO("Grant published (count " << m_publishCount << ") HARQ ID " << +grant.harqId
                                          << " at " << Now().As(Time::MS));
}

void
NrSlSchedulerDynamicMultiPriorityTestCase::ReceivePacket(Ptr<const Packet> p)
{
    m_rxCount++;
    NS_LOG_INFO("Packet " << m_rxCount << " received at " << Now().As(Time::MS)
                          << " size=" << p->GetSize());
}

void
NrSlSchedulerDynamicMultiPriorityTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    m_scheduler->SetMcs(2, 14);

    // Off the slot boundary, so that each burst is scheduled at the next slot
    Time firstBurst(Seconds(3) + MicroSeconds(200));
    Time secondBurst(firstBurst + MilliSeconds(1));
    Time udpStop(Seconds(3.1));
    Ipv4Address destination("7.0.0.2");
    const std::vector<uint16_t> ports = {8000, 8001};
    const std::vector<uint8_t> priorities = {1, 2};

    for (std::size_t i = 0; i < ports.size(); i++)
    {
        SidelinkInfo slInfo;
        slInfo.m_harqEnabled = false;
        slInfo.m_pdb = MilliSeconds(100);
        slInfo.m_dynamic = true;
        slInfo.m_dstL2Id = 2;
        slInfo.m_castType = SidelinkInfo::CastType::Unicast;
        slInfo.m_priority = priorities[i];
        slInfo.m_rri = MilliSeconds(100);
        auto txRule =
            Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, ports[i], slInfo);
        auto rxRule =
            Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, ports[i], slInfo);
        m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
        m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

        for (const auto& [start, size] :
             std::vector<std::pair<Time, uint32_t>>{{firstBurst, 100}, {secondBurst, 40}})
        {
            auto client = CreateObject<UdpClient>();
            client->SetAttribute("Remote", AddressValue(InetSocketAddress(destination, ports[i])));
            client->SetAttribute("MaxPackets", UintegerValue(1));
            client->SetAttribute("PacketSize", UintegerValue(size));
            m_senderDevice->GetNode()->AddApplication(client);
            client->SetStartTime(start);
            client->SetStopTime(udpStop);
        }

        auto udpServer = CreateObject<UdpServer>();
        udpServer->SetAttribute("Port", UintegerValue(ports[i]));
        m_receiverDevice->GetNode()->AddApplication(udpServer);
        udpServer->SetStartTime(firstBurst);
        udpServer->SetStopTime(udpStop);
        udpServer->TraceConnectWithoutContext(
            "RxWithoutAddress",
            MakeCallback(&NrSlSchedulerDynamicMultiPriorityTestCase::ReceivePacket, this));
    }

    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        MakeCallback(&NrSlSchedulerDynamicMultiPriorityTestCase::NotifyGrantCreated, this));
    m_scheduler->TraceConnectWithoutContext(
        "GrantPublished",
        MakeCallback(&NrSlSchedulerDynamicMultiPriorityTestCase::NotifyGrantPublished, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    NS_TEST_EXPECT_MSG_EQ(m_grantsBeforeFirstPublish,
                          2,
                          "Expected a second dynamic grant for the second burst before the "
                          "first grant is published");
    NS_TEST_EXPECT_MSG_EQ(m_rxCount, 4, "Expected all packets received");

    Simulator::Destroy();
}

/**
 * This test case verifies that the scheduler correctly estimates the number of
 * TBs needed when the RLC must segment SDUs across TB boundaries.
 *
 * The RLC buffer status includes an estimated 2-byte header per SDU. However,
 * when the RLC packs multiple SDUs into one PDU, additional Length Indicator
 * (LI) overhead is incurred that is not reflected in the buffer estimate.
 * This can cause the scheduler to underestimate the number of TBs needed,
 * leaving stray bytes in the RLC buffer.
 *
 * Setup: Three SDUs of 100, 100, and 160 bytes (UDP packet sizes 67, 67, 127).
 * Buffer status = (100 + 100 + 160) + 2 * 3 = 366 bytes.
 * At MCS 0 with TB size 185, capacity per TB = 183, so ceil(366 / 183) = 2 TBs.
 * But the LI overhead when packing the first SDU and part of the second SDU into TB1
 * causes the third SDU to not fully fit in TB2, leaving 2 stray bytes that require a 3rd TB.
 */
class NrSlSchedulerRlcSegmentationTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    NrSlSchedulerRlcSegmentationTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Connect to the TxBufferSize trace of the sender's RLC UM entity
     */
    void ConnectRlcTrace();
    /**
     * Trace sink for grant creation
     * @param grant the grant created
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);
    /**
     * Trace sink for the RLC TX buffer size
     * @param oldVal the previous buffer size
     * @param newVal the new buffer size
     */
    void NotifyTxBufferSize(uint32_t oldVal, uint32_t newVal);

    uint32_t m_grantCount{0};         //!< Number of dynamic grants created
    uint32_t m_lastTxBufferSize{0};   //!< Last observed RLC TX buffer size
    uint32_t m_strayBytesObserved{0}; //!< Non-zero buffer size after transmission started
};

void
NrSlSchedulerRlcSegmentationTestCase::NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant,
                                                         [[maybe_unused]] uint16_t psfchPeriod)
{
    if (grant.isDynamic)
    {
        m_grantCount++;
        NS_LOG_INFO("Grant " << m_grantCount << " created at " << grant.allocationTime
                             << " HARQ ID " << +grant.harqId);
    }
}

void
NrSlSchedulerRlcSegmentationTestCase::NotifyTxBufferSize(uint32_t oldVal, uint32_t newVal)
{
    NS_LOG_INFO("RLC TxBufferSize: " << oldVal << " -> " << newVal);
    m_lastTxBufferSize = newVal;
    // Track the case where the buffer decreased but did not reach zero
    if (oldVal > newVal && newVal > 0 && newVal < 10)
    {
        m_strayBytesObserved = newVal;
    }
}

void
NrSlSchedulerRlcSegmentationTestCase::ConnectRlcTrace()
{
    NS_LOG_FUNCTION(this);
    auto rrc = m_senderDevice->GetRrc()->GetObject<NrSlUeRrc>();
    NS_TEST_ASSERT_MSG_NE(rrc, nullptr, "Failed to get NrSlUeRrc from sender device");
    auto bearers = rrc->GetAllSidelinkTxDataRadioBearers(2);
    NS_TEST_ASSERT_MSG_GT(bearers.size(), 0, "No TX bearers found for dstL2Id=2");
    auto rlc = bearers.begin()->second->m_rlc->GetObject<NrSlRlcUm>();
    NS_TEST_ASSERT_MSG_NE(rlc, nullptr, "Failed to get NrSlRlcUm from bearer");
    rlc->TraceConnectWithoutContext(
        "TxBufferSize",
        MakeCallback(&NrSlSchedulerRlcSegmentationTestCase::NotifyTxBufferSize, this));
    NS_LOG_INFO("Connected to RLC TxBufferSize trace");
}

void
NrSlSchedulerRlcSegmentationTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time udpStart(Seconds(3));
    Time udpStop(Seconds(3.1));
    uint16_t udpPort(8000);

    // SDU sizes: 100, 100, 160 bytes (UDP packet size + 33 bytes overhead = RLC SDU)
    // Buffer status: (100 + 100 + 160) + 2 * 3 = 366 = 183 * 2; scheduler estimates 2 TBs
    uint32_t smallPacketSize(67);  // 100-byte RLC SDU
    uint32_t largePacketSize(127); // 160-byte RLC SDU

    // Set up the logical channel properties: dynamic grants, no HARQ
    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);
    Ipv4Address destination("7.0.0.2");
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    // Client 1: sends two small packets at 10 ns apart
    auto client1 = CreateObject<UdpClient>();
    client1->SetAttribute("Remote", AddressValue(InetSocketAddress(destination, udpPort)));
    client1->SetAttribute("MaxPackets", UintegerValue(2));
    client1->SetAttribute("Interval", TimeValue(NanoSeconds(10)));
    client1->SetAttribute("PacketSize", UintegerValue(smallPacketSize));
    m_senderDevice->GetNode()->AddApplication(client1);
    client1->SetStartTime(udpStart);
    client1->SetStopTime(udpStop);

    // Client 2: sends one large packet at the same time
    auto client2 = CreateObject<UdpClient>();
    client2->SetAttribute("Remote", AddressValue(InetSocketAddress(destination, udpPort)));
    client2->SetAttribute("MaxPackets", UintegerValue(1));
    client2->SetAttribute("Interval", TimeValue(Seconds(1)));
    client2->SetAttribute("PacketSize", UintegerValue(largePacketSize));
    m_senderDevice->GetNode()->AddApplication(client2);
    client2->SetStartTime(udpStart);
    client2->SetStopTime(udpStop);

    // Connect to the GrantCreated trace
    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        MakeCallback(&NrSlSchedulerRlcSegmentationTestCase::NotifyGrantCreated, this));

    // Schedule RLC trace connection after bearer activation but before packets
    Simulator::Schedule(Seconds(2.5), &NrSlSchedulerRlcSegmentationTestCase::ConnectRlcTrace, this);

    Simulator::Stop(udpStop);
    Simulator::Run();

    NS_LOG_INFO("RLC segmentation test: " << m_grantCount << " grants created, "
                                          << "stray bytes observed: " << m_strayBytesObserved
                                          << ", final buffer: " << m_lastTxBufferSize);

    // The scheduler accounts for per-segment RLC header overhead when multiple
    // TBs are needed, so ceil(366/181) = 3 TBs are allocated upfront.  This
    // avoids stray bytes that would otherwise require an extra grant via the
    // BSR timer.
    NS_TEST_EXPECT_MSG_EQ(m_grantCount,
                          3,
                          "Expected 3 grants for 366-byte buffer (3 TBs at 181 effective bytes) "
                          "but got "
                              << m_grantCount << " (stray bytes: " << m_strayBytesObserved << ")");

    Simulator::Destroy();
}

/**
 * This test case verifies SPS grant reselection behavior by running SPS
 * traffic long enough for the reselection counter to expire multiple times.
 *
 * It tracks SPS grant creations via the GrantCreated trace.  The initial
 * grant creation accounts for one event.  Each reselection (counter reaches
 * zero with a RESELECT decision) erases the old grant and triggers a
 * new resource selection, producing another GrantCreated event.  In the
 * "keep" case, the grant is repopulated with resources without a new GrantCreated.
 *
 * The test is parameterized by slProbResourceKeep:
 * - SlProbResourceKeep = 0.0: always reselect
 * - SlProbResourceKeep = 0.8: usually keep
 *
 * and by the packet interval.  With an interval longer than the RRI, data
 * arrives after the next period of a kept grant has started, and the kept
 * resources must continue from a later period.
 *
 * Every grant is checked to be published exactly T1 slots before its first
 * slot, for different values of T1.  Publishing later leaves less time than
 * T1 to prepare the transmission, and publishing earlier leaves out data that
 * arrives in the meantime.
 */
class NrSlSchedulerSpsReselectionTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     * @param probResourceKeep the value of SlProbResourceKeep (0 or 0.8)
     * @param packetInterval the interval between packets
     * @param t1 the start of the selection window (T1, slots)
     */
    NrSlSchedulerSpsReselectionTestCase(const std::string& name,
                                        double probResourceKeep,
                                        Time packetInterval,
                                        uint8_t t1 = 2)
        : NrSlSchedulerTestCase(name),
          m_packetInterval(packetInterval)
    {
        m_t1 = t1;
        if (probResourceKeep > 0)
        {
            NS_TEST_EXPECT_MSG_EQ(probResourceKeep, 0.8, "Only the values 0 and 0.8 are supported");
            m_slProbResourceKeep = probResourceKeep;
        }
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for grant creation
     * @param grant the grant created
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);
    /**
     * Trace sink for SPS grant reuse (resource keep)
     * @param slProbResourceKeep the configured SlProbResourceKeep
     * @param randomVariate the random variate drawn
     */
    void NotifyGrantReused(double slProbResourceKeep, double randomVariate);
    /**
     * Trace sink for grant publication
     * @param grant the grant published
     * @param psfchPeriod the PSFCH period (slots)
     */
    void NotifyGrantPublished(const NrSlUeMac::NrSlGrant& grant, uint16_t psfchPeriod);

    Time m_packetInterval;              //!< Interval between packets
    uint32_t m_spsGrantCreatedCount{0}; //!< Number of SPS GrantCreated events
    uint32_t m_spsGrantReusedCount{0};  //!< Number of SPS GrantReused events
    uint32_t m_spsNdiPublishCount{0};   //!< Number of SPS NDI publications
};

void
NrSlSchedulerSpsReselectionTestCase::NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant,
                                                        [[maybe_unused]] uint16_t psfchPeriod)
{
    if (!grant.isDynamic)
    {
        m_spsGrantCreatedCount++;
        NS_LOG_INFO("SPS grant created (count "
                    << m_spsGrantCreatedCount << ") at " << grant.allocationTime.As(Time::S)
                    << " HARQ ID " << +grant.harqId << " counter " << +grant.slResoReselCounter);
    }
}

void
NrSlSchedulerSpsReselectionTestCase::NotifyGrantReused(double slProbResourceKeep,
                                                       double randomVariate)
{
    m_spsGrantReusedCount++;
    NS_LOG_INFO("SPS grant reused count incremented to " << m_spsGrantCreatedCount
                                                         << " from probability " << randomVariate);
    NS_TEST_EXPECT_MSG_LT_OR_EQ(randomVariate,
                                m_slProbResourceKeep,
                                "Expected the random variate to be <= the Sl-ProbResourceKeep");
}

void
NrSlSchedulerSpsReselectionTestCase::NotifyGrantPublished(const NrSlUeMac::NrSlGrant& grant,
                                                          [[maybe_unused]] uint16_t psfchPeriod)
{
    // Count NDI publications (ndi == 1 in first slot).
    // This test only creates SPS traffic, so all publications are SPS.
    if (!grant.slotAllocations.empty() && grant.slotAllocations.begin()->ndi == 1)
    {
        m_spsNdiPublishCount++;
    }
    if (!grant.slotAllocations.empty())
    {
        auto currentSlot = m_senderDevice->GetPhy(0)->GetCurrentSfnSf().Normalize();
        NS_TEST_EXPECT_MSG_EQ(grant.slotAllocations.begin()->sfn.Normalize(),
                              currentSlot + m_t1,
                              "Grant not published T1 slots before its first slot");
    }
}

void
NrSlSchedulerSpsReselectionTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    // Use RRI 100ms so counter range is [5, 15], giving reselection
    // after 5-15 packets.  Send 50 packets to see multiple cycles.
    uint32_t numPackets = 50;
    Time udpStart(Seconds(3));
    Time udpStop = udpStart + m_packetInterval * numPackets;
    uint32_t udpPacketSize(40);
    uint16_t udpPort(8000);

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = false;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);
    Ipv4Address destination("7.0.0.2");
    Address remoteAddress = InetSocketAddress(destination, udpPort);
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(numPackets * udpPacketSize));
    DataRate dataRate{static_cast<uint64_t>(udpPacketSize * 8 / m_packetInterval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    clientApps.Start(udpStart);
    clientApps.Stop(udpStop);

    // Connect traces
    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        MakeCallback(&NrSlSchedulerSpsReselectionTestCase::NotifyGrantCreated, this));
    m_scheduler->TraceConnectWithoutContext(
        "GrantReused",
        MakeCallback(&NrSlSchedulerSpsReselectionTestCase::NotifyGrantReused, this));
    m_scheduler->TraceConnectWithoutContext(
        "GrantPublished",
        MakeCallback(&NrSlSchedulerSpsReselectionTestCase::NotifyGrantPublished, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    NS_LOG_INFO("SPS reselection test (probKeep=" << m_slProbResourceKeep
                                                  << "): grantCreated=" << m_spsGrantCreatedCount
                                                  << " ndiPublished=" << m_spsNdiPublishCount);

    if (m_slProbResourceKeep == 0.0)
    {
        // With prob=0, always reselect.  Counter range [5,15] with RRI 100 ms means that,
        // during 5 seconds, at least 3 reselection cycles should occur.
        // GrantCreated count = 1 (initial) + number of reselections.
        NS_LOG_DEBUG("Observed " << m_spsGrantCreatedCount
                                 << " SPS grants created with slProbResourceKeep of 0.0");
        NS_TEST_EXPECT_MSG_GT(m_spsGrantCreatedCount,
                              3,
                              "Expected at least 3 reselections (4 grant creations) "
                              "with slProbResourceKeep=0 over 5 seconds");
        NS_TEST_EXPECT_MSG_EQ(m_spsGrantReusedCount, 0, "Expected no grants to be reused");
    }
    else
    {
        // With the value 0.8, most cycles should keep.  The number of GrantCreated
        // events should be less than with slProbResourceKeep = 0, but at least the initial one.
        // With NDI publications continuing through keep cycles, there should
        // be more publications than grant creations.
        NS_LOG_DEBUG("Observed " << m_spsGrantCreatedCount
                                 << " SPS grants created with slProbResourceKeep of 0.8");
        NS_TEST_EXPECT_MSG_GT(m_spsGrantCreatedCount,
                              0,
                              "Expected at least the initial SPS grant creation");
        NS_LOG_DEBUG("Observed " << m_spsNdiPublishCount << " NDIs published");
        NS_TEST_EXPECT_MSG_GT(m_spsNdiPublishCount,
                              m_spsGrantCreatedCount,
                              "Expected more NDI publications than grant creations "
                              "(keep cycles should produce publications without new grants)");
        if (m_packetInterval <= slInfo.m_rri)
        {
            NS_TEST_EXPECT_MSG_GT(m_spsGrantReusedCount,
                                  m_spsGrantCreatedCount,
                                  "Expected more reused grants than reselected grants");
        }
        else
        {
            NS_TEST_EXPECT_MSG_GT(m_spsGrantReusedCount, 0, "Expected at least one reused grant");
        }
    }

    Simulator::Destroy();
}

/**
 * Test case for HARQ process ID lifecycle during SPS reselection.
 *
 * Verifies that HARQ process IDs are correctly managed across the SPS grant
 * lifecycle, including keep/reselect decisions and premature grant exhaustion
 * due to missing data. The test is parameterized by:
 * - Probability of resource keep (0.0 vs 0.8)
 * - Transmission mode (see TxMode)
 * - Number of packets (50 for normal flow, 3 for premature exhaustion)
 *
 * Every SPS grant is also checked to select the number of resources per
 * reservation period that the transmission mode calls for.
 */
class NrSlSchedulerHarqLifecycleTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Transmission mode of the TBs of the flow
     */
    enum class TxMode
    {
        SINGLE,  //!< HARQ disabled; each TB is transmitted once
        BLIND,   //!< HARQ enabled, PSFCH not configured; blind retransmissions
        FEEDBACK //!< HARQ enabled, PSFCH configured; retransmissions on NACK
    };

    /**
     * Constructor.
     *
     * @param name Test case name.
     * @param probResourceKeep Probability of keeping SPS resources at reselection.
     * @param txMode Transmission mode.
     * @param numPackets Number of packets to generate.
     */
    NrSlSchedulerHarqLifecycleTestCase(const std::string& name,
                                       double probResourceKeep,
                                       TxMode txMode,
                                       uint32_t numPackets);

  private:
    void DoRun() override;

    /**
     * Callback for HARQ Allocate trace.
     *
     * @param harqId The allocated HARQ process ID.
     * @param dstL2Id The destination L2 ID.
     * @param multiplePdu Whether this is a multiple-PDU (SPS) allocation.
     * @param timeout The HARQ timer timeout value.
     * @param available Number of HARQ IDs still available.
     */
    void NotifyHarqAllocate(uint8_t harqId,
                            uint32_t dstL2Id,
                            bool multiplePdu,
                            Time timeout,
                            std::size_t available);

    /**
     * Callback for HARQ Deallocate trace.
     *
     * @param harqId The deallocated HARQ process ID.
     * @param available Number of HARQ IDs still available.
     */
    void NotifyHarqDeallocate(uint8_t harqId, std::size_t available);

    /**
     * Callback for HARQ Timeout trace.
     *
     * @param harqId The HARQ process ID that timed out.
     */
    void NotifyHarqTimeout(uint8_t harqId);

    /**
     * Callback for scheduler GrantCreated trace.
     *
     * @param grant The created grant.
     * @param psfchPeriod The PSFCH period.
     */
    void NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);

    /**
     * Callback for scheduler GrantReused trace.
     *
     * @param slProbResourceKeep The configured keep probability.
     * @param randomVariate The random variate that was drawn.
     */
    void NotifyGrantReused(double slProbResourceKeep, double randomVariate);

    /**
     * Callback for scheduler GrantPublished trace.
     *
     * @param grant The published grant.
     * @param psfchPeriod The PSFCH period.
     */
    void NotifyGrantPublished(const NrSlUeMac::NrSlGrant& grant, uint16_t psfchPeriod);

    bool m_harqEnabled;      //!< Whether HARQ is enabled for the destination
    uint8_t m_expectedNumTx; //!< Expected number of resources per reservation period
    uint32_t m_numPackets;   //!< Number of packets to generate

    uint32_t m_spsGrantCreatedCount{0}; //!< Number of SPS GrantCreated events
    uint32_t m_spsGrantReusedCount{0};  //!< Number of SPS GrantReused events
    uint32_t m_spsNdiPublishCount{0};   //!< Number of SPS NDI publications
    uint32_t m_harqAllocateCount{0};    //!< Number of HARQ Allocate events
    uint32_t m_harqDeallocateCount{0};  //!< Number of HARQ Deallocate events
    uint32_t m_harqTimeoutCount{0};     //!< Number of HARQ Timeout events
};

NrSlSchedulerHarqLifecycleTestCase::NrSlSchedulerHarqLifecycleTestCase(const std::string& name,
                                                                       double probResourceKeep,
                                                                       TxMode txMode,
                                                                       uint32_t numPackets)
    : NrSlSchedulerTestCase(name),
      m_harqEnabled(txMode != TxMode::SINGLE),
      m_expectedNumTx(1),
      m_numPackets(numPackets)
{
    if (probResourceKeep > 0)
    {
        NS_TEST_EXPECT_MSG_EQ(probResourceKeep, 0.8, "Only the values 0 and 0.8 are supported");
    }
    m_slProbResourceKeep = probResourceKeep;
    if (txMode != TxMode::SINGLE)
    {
        m_slMaxTxTransNumPssch = 3;
        m_expectedNumTx = 3;
    }
    if (txMode == TxMode::FEEDBACK)
    {
        m_psfchPeriod = 4;
    }
}

void
NrSlSchedulerHarqLifecycleTestCase::NotifyHarqAllocate(uint8_t harqId,
                                                       [[maybe_unused]] uint32_t dstL2Id,
                                                       bool multiplePdu,
                                                       [[maybe_unused]] Time timeout,
                                                       [[maybe_unused]] std::size_t available)
{
    if (multiplePdu)
    {
        m_harqAllocateCount++;
        NS_LOG_INFO("HARQ allocate (SPS): ID " << +harqId << " count " << m_harqAllocateCount);
    }
}

void
NrSlSchedulerHarqLifecycleTestCase::NotifyHarqDeallocate(uint8_t harqId,
                                                         [[maybe_unused]] std::size_t available)
{
    m_harqDeallocateCount++;
    NS_LOG_INFO("HARQ deallocate: ID " << +harqId << " count " << m_harqDeallocateCount);
}

void
NrSlSchedulerHarqLifecycleTestCase::NotifyHarqTimeout(uint8_t harqId)
{
    m_harqTimeoutCount++;
    NS_LOG_INFO("HARQ timeout: ID " << +harqId << " count " << m_harqTimeoutCount);
}

void
NrSlSchedulerHarqLifecycleTestCase::NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant,
                                                       uint16_t psfchPeriod)
{
    NS_TEST_EXPECT_MSG_EQ(psfchPeriod, m_psfchPeriod, "Unexpected PSFCH period");
    if (!grant.isDynamic)
    {
        m_spsGrantCreatedCount++;
        NS_LOG_INFO("SPS grant created (count "
                    << m_spsGrantCreatedCount << ") HARQ ID " << +grant.harqId << " counter "
                    << +grant.slResoReselCounter << " nSelected " << +grant.nSelected);
        NS_TEST_EXPECT_MSG_EQ(+grant.nSelected,
                              +m_expectedNumTx,
                              "Unexpected number of resources per reservation period");
    }
}

void
NrSlSchedulerHarqLifecycleTestCase::NotifyGrantReused([[maybe_unused]] double slProbResourceKeep,
                                                      [[maybe_unused]] double randomVariate)
{
    m_spsGrantReusedCount++;
    NS_LOG_INFO("SPS grant reused (count " << m_spsGrantReusedCount << ")");
}

void
NrSlSchedulerHarqLifecycleTestCase::NotifyGrantPublished(const NrSlUeMac::NrSlGrant& grant,
                                                         [[maybe_unused]] uint16_t psfchPeriod)
{
    if (!grant.slotAllocations.empty() && grant.slotAllocations.begin()->ndi == 1)
    {
        m_spsNdiPublishCount++;
    }
}

void
NrSlSchedulerHarqLifecycleTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time udpStart(Seconds(3));
    Time udpStop(Seconds(8));
    uint32_t udpPacketSize(40);
    uint16_t udpPort(8000);
    Time packetInterval(MilliSeconds(100));

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = m_harqEnabled;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = false;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);
    Ipv4Address destination("7.0.0.2");
    Address remoteAddress = InetSocketAddress(destination, udpPort);
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    // Send packets at 100ms intervals (matching RRI)
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(m_numPackets * udpPacketSize));
    DataRate dataRate{static_cast<uint64_t>(udpPacketSize * 8 / packetInterval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    clientApps.Start(udpStart);
    clientApps.Stop(udpStop);

    // Connect scheduler traces
    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        MakeCallback(&NrSlSchedulerHarqLifecycleTestCase::NotifyGrantCreated, this));
    m_scheduler->TraceConnectWithoutContext(
        "GrantReused",
        MakeCallback(&NrSlSchedulerHarqLifecycleTestCase::NotifyGrantReused, this));
    m_scheduler->TraceConnectWithoutContext(
        "GrantPublished",
        MakeCallback(&NrSlSchedulerHarqLifecycleTestCase::NotifyGrantPublished, this));

    // Connect HARQ traces
    auto senderMac = m_senderDevice->GetMac(0)->GetObject<NrSlUeMac>();
    PointerValue harqPtrValue;
    senderMac->GetAttribute("NrSlUeMacHarq", harqPtrValue);
    auto harq = harqPtrValue.GetObject()->GetObject<NrSlUeMacHarq>();
    NS_ASSERT_MSG(harq, "Failed to get NrSlUeMacHarq from sender MAC");
    harq->TraceConnectWithoutContext(
        "Allocate",
        MakeCallback(&NrSlSchedulerHarqLifecycleTestCase::NotifyHarqAllocate, this));
    harq->TraceConnectWithoutContext(
        "Deallocate",
        MakeCallback(&NrSlSchedulerHarqLifecycleTestCase::NotifyHarqDeallocate, this));
    harq->TraceConnectWithoutContext(
        "Timeout",
        MakeCallback(&NrSlSchedulerHarqLifecycleTestCase::NotifyHarqTimeout, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    NS_LOG_INFO("HARQ lifecycle test: grantCreated="
                << m_spsGrantCreatedCount << " grantReused=" << m_spsGrantReusedCount
                << " ndiPublished=" << m_spsNdiPublishCount << " harqAlloc=" << m_harqAllocateCount
                << " harqDealloc=" << m_harqDeallocateCount
                << " harqTimeout=" << m_harqTimeoutCount);

    if (m_numPackets >= 50)
    {
        // Normal flow: enough packets for complete SPS cycles
        if (m_slProbResourceKeep == 0.8)
        {
            // resource keep scenario; resources should be kept sometimes if the probability is 0.8
            NS_TEST_EXPECT_MSG_GT(m_spsGrantReusedCount,
                                  0,
                                  "Expected at least one grant to be reused (kept)");
            // When resources are kept, the HARQ ID is renewed, not deallocated.
            // There should be fewer deallocations than total grant cycles.
            NS_TEST_EXPECT_MSG_GT(m_spsNdiPublishCount,
                                  m_harqDeallocateCount,
                                  "Expected more NDI publications than HARQ deallocations "
                                  "(keep cycles should not deallocate)");
        }
        else
        {
            // reselect scenario; resources should never be kept
            NS_TEST_EXPECT_MSG_EQ(m_spsGrantReusedCount, 0, "Expected no grants to be reused");
            NS_TEST_EXPECT_MSG_GT(m_spsGrantCreatedCount,
                                  1,
                                  "Expected more than one grant creation (reselections)");
            // Every old grant's HARQ ID should eventually be deallocated
            // (via a shortened timer after reselection)
            NS_TEST_EXPECT_MSG_GT(m_harqDeallocateCount,
                                  0,
                                  "Expected HARQ deallocations from reselection cycles");
        }
    }
    else
    {
        // Unused SPS grant opportunities: fewer packets than reselection counter
        if (m_slProbResourceKeep == 0.8)
        {
            // resources should never be kept despite high probKeep,
            // because the grant was not fully used
            NS_TEST_EXPECT_MSG_EQ(m_spsGrantReusedCount,
                                  0,
                                  "Expected no grants to be reused when packets < counter");
        }
        // grant should be erased, HARQ ID freed
        NS_TEST_EXPECT_MSG_GT(m_harqDeallocateCount,
                              0,
                              "Expected HARQ deallocation after premature grant exhaustion");
        NS_TEST_EXPECT_MSG_LT(m_spsNdiPublishCount,
                              m_numPackets + 1,
                              "Expected NDI publications bounded by packet count");
    }

    Simulator::Destroy();
}

/**
 * @ingroup tests
 *
 * Test case to detect incorrect HARQ process ID deallocation caused by
 * RenewHarqProcessIdTimer() being called on an ID that has already been freed
 * and reallocated to a different grant.
 *
 * This test uses two sidelink nodes and instantiates two SPS flows to different
 * destination L2 IDs.  Unicast is used for one flow and groupcast for the
 * other flow, to separate the handling of the LCs at the scheduler.
 * Flow A (dstL2Id=2) sends a burst of exactly N packets, where N matches the
 * reselection counter drawn from the fixed RNG (seed=1, run=1), so that all
 * N NDI slots are published with data and the counter decrements to 0
 * naturally.  After the last slot, the LC becomes empty; when
 * TxResourceReselectionCheck is called again, it returns early (LC empty),
 * leaving the grant lingering in m_grantInfo with counter==0 and
 * a RESELECT decision.  While the LC remains empty the HARQ timer for
 * Flow A's ID expires naturally, returning that ID to the free pool.
 * Flow B (dstL2Id=240) is continuous and will eventually reselect and
 * acquire Flow A's former HARQ process ID.
 *
 * With RngSeed and RngRun both fixed to 1, the reselection counter is
 * deterministic.  Flow A's HARQ timer expires at t=3.9 s (as confirmed by logs);
 * Flow B reselects (counter=15) at t=3.9 s, and reselects again at t=5.4 s,
 * acquiring Flow A's former HARQ ID.  Flow A's second burst is started at
 * a fixed time of t=5.405 s (5 ms after the process ID assignment event).
 * At that point Flow A's stale grant is still in memory (counter==0,
 * RESELECT decision) but Flow B's timer is live (just allocated).
 *
 * Because the OnOff application operates at 3200 bps with 40-byte packets
 * (one packet per 100 ms), the first BSR from Flow A's second burst reaches
 * the scheduler at t=5.505 s, approximately 105 ms after Flow B allocated
 * HARQ ID 1.  TxResourceReselectionCheck then triggers the RESELECT
 * path for Flow A's stale grant.  Unless the call to RenewHarqProcessIdTimer()
 * is suppressed, the timer renewal will affect Flow B's HARQ process, and will
 * force the incorrect deallocation of flow B's process.  Later, a bug can arise if
 * the NrSlUeMac attempts to access this HARQ process ID.
 *
 * To prevent this behavior, the scheduler should check if Flow A's
 * lastGrantedSlotSfn is in the past before renewing the HARQ process ID timer.
 *
 * This test creates the conditions for this situation to arise in the scheduler,
 * and will assert that no SPS HARQ ID is freed less than 200 ms after its
 * most recent allocation.  The minimum possible SPS timer is
 * rri * (counter_min + 1) = 100 * (5+1) = 600 ms, so any sub-200 ms
 * lifetime unambiguously indicates that RenewHarqProcessIdTimer() was
 * called on an ID belonging to a different grant. However, this test may
 * crash in the model code before reaching this test assert, so this test
 * assert is just a backstop to notify a problem if the model code silently
 * allows this sequence of events to pass.
 *
 * Note: the two flows must use different dstL2Id values so the scheduler
 * creates separate SPS grants for each.  If both share dstL2Id=2 they end up
 * in the same LCG and the same combined grant, which prevents the stale-grant
 * scenario from arising.  Another solution would be to introduce two unicast
 * flows to different nodes, requiring adding and configuring another node.
 */
class NrSlSchedulerHarqIdReuseTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * Constructor.
     *
     * @param name Test case name.
     */
    NrSlSchedulerHarqIdReuseTestCase(const std::string& name);

  private:
    void DoRun() override;

    /**
     * Callback for HARQ Allocate trace.
     *
     * Records the allocation time of every SPS HARQ ID.  Also records
     * the first time Flow B (dstL2Id=240) acquires Flow A's original HARQ ID,
     * which is used post-run to assert that the scenario was actually exercised.
     *
     * @param harqId The allocated HARQ process ID.
     * @param dstL2Id The destination L2 ID.
     * @param multiplePdu Whether this is a multiple-PDU (SPS) allocation.
     * @param timeout The HARQ timer timeout value.
     * @param available Number of HARQ IDs still available.
     */
    void NotifyHarqAllocate(uint8_t harqId,
                            uint32_t dstL2Id,
                            bool multiplePdu,
                            Time timeout,
                            std::size_t available);

    /**
     * Callback for HARQ Timeout trace.
     *
     * @param harqId The HARQ process ID that timed out.
     */
    void NotifyHarqTimeout(uint8_t harqId);

    std::map<uint8_t, Time> m_harqAllocateTime; //!< Time of most recent SPS allocation per ID
    bool m_prematureTimeoutDetected{false};     //!< True if a premature timeout was observed
    uint8_t m_flowAOriginalHarqId{255};         //!< HARQ ID first assigned to Flow A (dstL2Id=2)
    bool m_flowAResumeScheduled{false};         //!< True once Flow B acquired Flow A's former ID
};

NrSlSchedulerHarqIdReuseTestCase::NrSlSchedulerHarqIdReuseTestCase(const std::string& name)
    : NrSlSchedulerTestCase(name)
{
    // Minimal HARQ pool: 2 total, 2 available for SPS -- forces ID reuse
    m_maxSlHarqProcesses = 2;
    m_maxSlHarqProcessesMultiplePdu = 2;
}

void
NrSlSchedulerHarqIdReuseTestCase::NotifyHarqAllocate(uint8_t harqId,
                                                     uint32_t dstL2Id,
                                                     bool multiplePdu,
                                                     [[maybe_unused]] Time timeout,
                                                     [[maybe_unused]] std::size_t available)
{
    if (!multiplePdu)
    {
        return;
    }
    m_harqAllocateTime[harqId] = Simulator::Now();
    NS_LOG_INFO("HARQ SPS allocate ID " << +harqId << " dstL2Id " << dstL2Id << " at "
                                        << Simulator::Now().As(Time::S));

    // Record the HARQ ID that the scheduler first assigns to Flow A (dstL2Id=2).
    if (dstL2Id == 2 && m_flowAOriginalHarqId == 255)
    {
        m_flowAOriginalHarqId = harqId;
        NS_LOG_INFO("Flow A original HARQ ID recorded as " << +harqId);
    }

    // Record the first time Flow B (dstL2Id=240) acquires Flow A's original HARQ
    // ID after the initial setup phase (Now() > 3.5 s).  This is used post-run
    // to assert that the scenario was actually exercised.
    if (dstL2Id == 240 && harqId == m_flowAOriginalHarqId && m_flowAOriginalHarqId != 255 &&
        !m_flowAResumeScheduled && Simulator::Now() > Seconds(3.5))
    {
        m_flowAResumeScheduled = true;
        NS_LOG_INFO("Flow B took Flow A's former ID " << +harqId << " at "
                                                      << Simulator::Now().As(Time::S));
    }
}

void
NrSlSchedulerHarqIdReuseTestCase::NotifyHarqTimeout(uint8_t harqId)
{
    auto it = m_harqAllocateTime.find(harqId);
    if (it != m_harqAllocateTime.end())
    {
        Time elapsed = Simulator::Now() - it->second;
        NS_LOG_INFO("HARQ timeout ID " << +harqId << " elapsed " << elapsed.As(Time::MS));
        // An SPS HARQ timer is always initialized to at least rri * (counter_min + 1).
        // For rri=100 ms and counter drawn from [5,15], the minimum possible timer is
        // 100 * (5+1) = 600 ms.  A timeout sooner than 200 ms therefore indicates that
        // RenewHarqProcessIdTimer() was called on an ID belonging to a different grant.
        if (elapsed < MilliSeconds(200))
        {
            NS_LOG_WARN(
                "Premature HARQ timeout: ID "
                << +harqId << " freed only " << elapsed.As(Time::MS)
                << " after last SPS allocation (expected >= 600 ms = rri * (counter_min + 1))");
            m_prematureTimeoutDetected = true;
        }
    }
}

void
NrSlSchedulerHarqIdReuseTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time simStop(Seconds(9));
    uint32_t udpPacketSize(40);
    uint16_t udpPortA(8000);
    uint16_t udpPortB(8001);
    Time packetInterval(MilliSeconds(100));

    // Flow A: SPS to dstL2Id=2, port 8000.  Sends a burst of 7 packets, then stops.
    // 7 matches the reselection counter drawn by the fixed RNG (seed=1, run=1).
    // Sending exactly counter packets ensures that every NDI slot is published with
    // data so the counter reaches 0 naturally; the LC is then empty and
    // TxResourceReselectionCheck leaves the stale grant (counter==0,
    // RESELECT decision, LC empty).  Flow A resumes at t=5.405 s after
    // Flow B has acquired Flow A's former HARQ ID (see second burst below).
    SidelinkInfo slInfoA;
    slInfoA.m_harqEnabled = false;
    slInfoA.m_pdb = MilliSeconds(100);
    slInfoA.m_dynamic = false;
    slInfoA.m_dstL2Id = 2;
    slInfoA.m_castType = SidelinkInfo::CastType::Unicast;
    slInfoA.m_priority = 1;
    slInfoA.m_rri = MilliSeconds(100);

    // Flow B: groupcast SPS to dstL2Id=240, port 8001.  Sends continuously.
    // Using a distinct dstL2Id forces the scheduler to create a separate SPS
    // grant for Flow B.  If both flows share dstL2Id=2 they end up in the
    // same LCG and the same combined grant, which prevents the stale-grant
    // scenario from arising.
    SidelinkInfo slInfoB;
    slInfoB.m_harqEnabled = false;
    slInfoB.m_pdb = MilliSeconds(100);
    slInfoB.m_dynamic = false;
    slInfoB.m_dstL2Id = 240;
    slInfoB.m_castType = SidelinkInfo::CastType::Groupcast;
    slInfoB.m_priority = 1;
    slInfoB.m_rri = MilliSeconds(100);

    Ipv4Address destination("7.0.0.2");

    // Activate bearers for both flows on both sender and receiver
    auto txRuleA =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPortA, slInfoA);
    auto rxRuleA =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPortA, slInfoA);
    auto txRuleB =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPortB, slInfoB);
    auto rxRuleB =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPortB, slInfoB);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRuleA);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRuleA);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRuleB);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRuleB);

    DataRate dataRate{static_cast<uint64_t>(udpPacketSize * 8 / packetInterval.GetSeconds())};
    Address remoteAddressA = InetSocketAddress(destination, udpPortA);
    Address remoteAddressB = InetSocketAddress(destination, udpPortB);

    // Flow A first burst: 7 packets starting at t=3 s (see comment above)
    OnOffHelper clientA1("ns3::UdpSocketFactory", remoteAddressA);
    clientA1.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    clientA1.SetAttribute("MaxBytes", UintegerValue(7 * udpPacketSize));
    clientA1.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer appsA1 = clientA1.Install(m_senderDevice->GetNode());
    appsA1.Start(Seconds(3.0));
    appsA1.Stop(Seconds(3.8)); // safety stop (7th packet appears in LC at t=3.7 s)

    // Flow A second burst: fixed start at t=5.405 s.
    // With RNG seed=1/run=1 the scheduler draws counter=7 for both flows.  Flow A's
    // HARQ timer expires at t=3.9 s; Flow B reselects (counter=15) at t=3.9 s, timer
    // expires at t=5.4 s, at which point Flow B reselects again and acquires Flow A's
    // former HARQ ID.  Starting Flow A's second burst 5 ms after that (t=5.405 s)
    // ensures data is present in the LC when TxResourceReselectionCheck fires for the
    // stale grant, creating conditions to check for incorrect RenewHarqProcessIdTimer().
    OnOffHelper clientA2("ns3::UdpSocketFactory", remoteAddressA);
    clientA2.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    clientA2.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer appsA2 = clientA2.Install(m_senderDevice->GetNode());
    appsA2.Start(Seconds(5.405));
    appsA2.Stop(simStop);

    // Flow B: continuous sending from t=3 s
    OnOffHelper clientB("ns3::UdpSocketFactory", remoteAddressB);
    clientB.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    clientB.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer appsB = clientB.Install(m_senderDevice->GetNode());
    appsB.Start(Seconds(3.0));
    appsB.Stop(simStop);

    // Connect HARQ traces on the sender MAC
    auto senderMac = m_senderDevice->GetMac(0)->GetObject<NrSlUeMac>();
    PointerValue harqPtrValue;
    senderMac->GetAttribute("NrSlUeMacHarq", harqPtrValue);
    auto harq = harqPtrValue.GetObject()->GetObject<NrSlUeMacHarq>();
    NS_ASSERT_MSG(harq, "Failed to get NrSlUeMacHarq from sender MAC");
    harq->TraceConnectWithoutContext(
        "Allocate",
        MakeCallback(&NrSlSchedulerHarqIdReuseTestCase::NotifyHarqAllocate, this));
    harq->TraceConnectWithoutContext(
        "Timeout",
        MakeCallback(&NrSlSchedulerHarqIdReuseTestCase::NotifyHarqTimeout, this));

    Simulator::Stop(simStop);
    Simulator::Run();

    // Verify that the scenario was actually exercised.  If Flow B never acquired
    // Flow A's former HARQ ID before simStop, the test would pass.
    // Note that the simulator may crash (abort) in the model code before reaching here.
    NS_TEST_EXPECT_MSG_EQ(m_flowAResumeScheduled,
                          true,
                          "Test scenario was not exercised: Flow B never acquired Flow A's "
                          "former HARQ ID before simulation end.  Check RNG seed/run, simStop, "
                          "and that dstL2Id values are distinct and bearers are activated.");

    NS_TEST_EXPECT_MSG_EQ(m_prematureTimeoutDetected,
                          false,
                          "Premature HARQ timeout detected: RenewHarqProcessIdTimer() was "
                          "called on a HARQ ID owned by a different grant, shortening its "
                          "timer and causing the process to be freed while still in use");

    Simulator::Destroy();
}

/**
 * Test the NrSlUeMacSchedulerDefault::ResizeLcDequeueSizes() helper that
 * fits per-LC RLC dequeue sizes to a transport block at SPS grant
 * publication time.  Covers expansion (spare TB capacity given to the
 * first LC), shrink absorbed by the first LC, shrink clamping lower
 * priority LCs (including the case that formerly overflowed the TB and
 * triggered the HARQ TB-size abort), shrink to pure overhead (all
 * LCs removed), and spare capacity given in priority order to LCs whose
 * buffer exceeds their committed size.  Every case also checks the invariant that the resized
 * sizes plus one MAC subheader per remaining LC fit within the TB.
 */
class NrSlSchedulerLcDequeueResizeTestCase : public TestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerLcDequeueResizeTestCase
     * @param name Name of the test
     */
    NrSlSchedulerLcDequeueResizeTestCase(const std::string& name)
        : TestCase(name)
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Run ResizeLcDequeueSizes() on one input and check the result
     * @param tbSize Transport block size in bytes
     * @param committed Committed (lcid, size) entries in priority order
     * @param expected Expected (lcid, size) entries after the resize
     * @param context Description of the case for failure messages
     * @param bufferSizes Current buffer size of each LC, or empty if unknown
     */
    void CheckResize(uint32_t tbSize,
                     const std::vector<SlRlcPduInfo>& committed,
                     const std::vector<SlRlcPduInfo>& expected,
                     const std::string& context,
                     const std::vector<uint32_t>& bufferSizes = {});

    /// MAC subheader size in bytes; matches SUBHEADER_SIZE in the scheduler
    static constexpr uint32_t SUBHEADER_SIZE{2};

    /// Scheduler instance used to call ResizeLcDequeueSizes(); not attached
    /// to a MAC, since the method depends only on its arguments
    Ptr<NrSlUeMacSchedulerDefault> m_resizeScheduler;
};

void
NrSlSchedulerLcDequeueResizeTestCase::CheckResize(uint32_t tbSize,
                                                  const std::vector<SlRlcPduInfo>& committed,
                                                  const std::vector<SlRlcPduInfo>& expected,
                                                  const std::string& context,
                                                  const std::vector<uint32_t>& bufferSizes)
{
    std::vector<SlRlcPduInfo> resized = committed;
    m_resizeScheduler->ResizeLcDequeueSizes(tbSize, SUBHEADER_SIZE, resized, bufferSizes);
    NS_TEST_ASSERT_MSG_EQ(resized.size(), expected.size(), context << ": number of remaining LCs");
    uint32_t totalWithSubheaders = 0;
    for (std::size_t i = 0; i < resized.size(); i++)
    {
        NS_TEST_EXPECT_MSG_EQ(+resized[i].lcid,
                              +expected[i].lcid,
                              context << ": LC id at index " << i);
        NS_TEST_EXPECT_MSG_EQ(resized[i].size,
                              expected[i].size,
                              context << ": size for LC " << +expected[i].lcid);
        totalWithSubheaders += resized[i].size + SUBHEADER_SIZE;
    }
    NS_TEST_EXPECT_MSG_LT_OR_EQ(totalWithSubheaders,
                                tbSize,
                                context << ": sizes plus subheaders must fit within the TB");
}

void
NrSlSchedulerLcDequeueResizeTestCase::DoRun()
{
    m_resizeScheduler = CreateObject<NrSlUeMacSchedulerDefault>();

    // Single LC: always resized to the full TB payload, up or down
    CheckResize(502, {{4, 100}}, {{4, 500}}, "single-LC expand");
    CheckResize(52, {{4, 100}}, {{4, 50}}, "single-LC shrink");

    // Multiple LCs, TB at or above the committed total: lower priority LCs
    // keep their committed sizes; the first LC takes the slack
    CheckResize(154, {{4, 100}, {5, 50}}, {{4, 100}, {5, 50}}, "multi-LC exact fit");
    CheckResize(504, {{4, 100}, {5, 50}}, {{4, 450}, {5, 50}}, "multi-LC expand");
    CheckResize(204, {{4, 100}, {5, 50}}, {{4, 150}, {5, 50}}, "shrink absorbed by first LC");

    // TB below the committed total: the walk grants the first LC its
    // committed size and clamps lower priority LCs
    CheckResize(124, {{4, 100}, {5, 50}}, {{4, 100}, {5, 20}}, "shrink clamping second LC");

    // TB below the other LCs' committed total: the case that formerly
    // delivered more RLC PDU bytes than the TB could hold (HARQ abort);
    // the second LC is zeroed and removed
    CheckResize(44, {{4, 100}, {5, 50}}, {{4, 40}}, "shrink below other LCs' total");

    // Three LCs: the lowest priority LC is zeroed and removed, the middle
    // one is partially clamped
    CheckResize(126, {{4, 100}, {5, 50}, {6, 30}}, {{4, 100}, {5, 20}}, "three LCs, lowest zeroed");

    // TB covers at most the MAC subheaders: no LC can carry a PDU
    CheckResize(4, {{4, 100}, {5, 50}}, {}, "shrink to pure overhead");
    CheckResize(3, {{4, 100}, {5, 50}}, {}, "TB smaller than overhead");

    // Buffer sizes given: spare capacity first serves the LCs whose buffer
    // exceeds their committed size, in priority order, and the rest goes to
    // the first LC
    CheckResize(264,
                {{4, 77}, {5, 87}},
                {{4, 153}, {5, 107}},
                "second LC buffered beyond its committed size",
                {77, 107});
    CheckResize(264,
                {{4, 77}, {5, 87}},
                {{4, 173}, {5, 87}},
                "both LCs buffered beyond the TB capacity",
                {200, 200});
    CheckResize(264,
                {{4, 77}, {5, 87}},
                {{4, 173}, {5, 87}},
                "buffers within the committed sizes",
                {50, 60});
    CheckResize(124,
                {{4, 100}, {5, 50}},
                {{4, 100}, {5, 20}},
                "shrink with buffered data",
                {150, 150});

    m_resizeScheduler->Dispose();
    m_resizeScheduler = nullptr;
}

/**
 * Test the NrSlUeMacSchedulerDefault::McsFitsAllocation() decision applied
 * when an MCS controller requests an MCS change on an SPS grant at
 * publication time.  Table-driven accept/reject cases, including the
 * std::nullopt path (the minimal useful TB fits no subchannel count at the
 * requested MCS), which an unguarded std::optional comparison would accept.
 */
class NrSlSchedulerMcsFitTestCase : public TestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerMcsFitTestCase
     * @param name Name of the test
     */
    NrSlSchedulerMcsFitTestCase(const std::string& name)
        : TestCase(name)
    {
    }

  private:
    void DoRun() override;
};

void
NrSlSchedulerMcsFitTestCase::DoRun()
{
    // Each row: minimum subchannels needed at the requested MCS (nullopt if
    // no subchannel count suffices), subchannels held by the grant, and the
    // expected accept/reject decision
    struct FitCase
    {
        std::optional<uint16_t> minSubchannels; //!< Minimum subchannels needed
        uint16_t allocatedSubchannels;          //!< Subchannels held by the grant
        bool expected;                          //!< Expected decision
    };

    const std::vector<FitCase> fitCases{
        {std::optional<uint16_t>(1), 1, true},
        {std::optional<uint16_t>(1), 2, true},
        {std::optional<uint16_t>(2), 2, true},
        {std::optional<uint16_t>(2), 1, false},
        {std::optional<uint16_t>(5), 4, false},
        {std::nullopt, 1, false},
        {std::nullopt, std::numeric_limits<uint16_t>::max(), false},
    };
    for (const auto& fitCase : fitCases)
    {
        std::string minSubchStr = fitCase.minSubchannels.has_value()
                                      ? std::to_string(fitCase.minSubchannels.value())
                                      : "nullopt";
        NS_TEST_EXPECT_MSG_EQ(
            NrSlUeMacSchedulerDefault::McsFitsAllocation(fitCase.minSubchannels,
                                                         fitCase.allocatedSubchannels),
            fitCase.expected,
            "fit decision for minSubchannels " << minSubchStr << ", allocated "
                                               << fitCase.allocatedSubchannels);
    }
}

/**
 * Stub MCS controller for the head-of-line blocking test.  From both the
 * creation (DoGetGrantParams) and publication (DoConfirmGrantMcs) entry
 * points, reports no feasible selection (all fields std::nullopt) for
 * destination L2 ID 2, and a fixed MCS of 5 for all other destinations,
 * so destination 2 is skipped when slot skipping is enabled.
 */
class NrSlTestStubMcsController : public NrSlMcsController
{
  public:
    /**
     * @brief Get the type id
     * @return the type id of the class
     */
    static TypeId GetTypeId();

  private:
    GrantParams DoGetGrantParams(uint32_t dstL2Id,
                                 SidelinkInfo::CastType castType,
                                 uint32_t numRbs,
                                 uint32_t tbSize) override;
    McsSelection DoConfirmGrantMcs(uint32_t dstL2Id,
                                   SidelinkInfo::CastType castType,
                                   uint32_t numRbs,
                                   uint8_t numTx) override;
};

TypeId
NrSlTestStubMcsController::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrSlTestStubMcsController")
                            .SetParent<NrSlMcsController>()
                            .AddConstructor<NrSlTestStubMcsController>();
    return tid;
}

GrantParams
NrSlTestStubMcsController::DoGetGrantParams(uint32_t dstL2Id,
                                            [[maybe_unused]] SidelinkInfo::CastType castType,
                                            [[maybe_unused]] uint32_t numRbs,
                                            [[maybe_unused]] uint32_t tbSize)
{
    if (dstL2Id == 2)
    {
        return {};
    }
    GrantParams params;
    params.mcs = 5;
    return params;
}

McsSelection
NrSlTestStubMcsController::DoConfirmGrantMcs(uint32_t dstL2Id,
                                             [[maybe_unused]] SidelinkInfo::CastType castType,
                                             [[maybe_unused]] uint32_t numRbs,
                                             [[maybe_unused]] uint8_t numTx)
{
    if (dstL2Id == 2)
    {
        return {};
    }
    McsSelection selection;
    selection.mcs = 5;
    return selection;
}

/**
 * This test case verifies that a destination for which the MCS controller
 * reports no feasible MCS does not block the scheduling of other
 * destinations (cross-destination head-of-line blocking).
 *
 * Two flows are configured on the sender.  Flow A (unicast, dstL2Id=2)
 * has the numerically higher LC priority, so its destination always wins
 * the scheduler's destination selection.  The stub MCS controller reports
 * no feasible grant parameters for destination 2, so with slot skipping
 * enabled (the default), no grant can ever be created for it and its
 * logical channel remains backlogged for the whole run.  Flow B
 * (groupcast, dstL2Id=100) is continuously feasible at a fixed MCS.
 * Both destination L2 IDs are within the range that a deployed MCS
 * controller would manage (at or below the default MaximumL2Id of 200),
 * modeling a destination in a deep fade rather than an out-of-scope one.
 *
 * The test asserts that grants are created and data is delivered for
 * flow B (this fails if the scheduler abandons the scheduling round at
 * the first unservable destination), and that no grant is created for
 * destination 2 (this guards against serving an infeasible destination
 * through an MCS fallback instead of skipping it).
 */
class NrSlSchedulerHolBlockingTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerHolBlockingTestCase
     * @param name Name of the test
     */
    NrSlSchedulerHolBlockingTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;

    /**
     * Callback for HARQ Allocate trace; counts grant creations per destination.
     *
     * @param harqId The allocated HARQ process ID.
     * @param dstL2Id The destination L2 ID.
     * @param multiplePdu Whether this is a multiple-PDU (SPS) allocation.
     * @param timeout The HARQ timer timeout value.
     * @param available Number of HARQ IDs still available.
     */
    void NotifyHarqAllocate(uint8_t harqId,
                            uint32_t dstL2Id,
                            bool multiplePdu,
                            Time timeout,
                            std::size_t available);

    std::map<uint32_t, uint32_t> m_grantCount; //!< Grant creations per destination L2 ID
};

void
NrSlSchedulerHolBlockingTestCase::NotifyHarqAllocate([[maybe_unused]] uint8_t harqId,
                                                     uint32_t dstL2Id,
                                                     [[maybe_unused]] bool multiplePdu,
                                                     [[maybe_unused]] Time timeout,
                                                     [[maybe_unused]] std::size_t available)
{
    m_grantCount[dstL2Id]++;
    NS_LOG_INFO("HARQ allocate for dstL2Id " << dstL2Id << " at " << Simulator::Now().As(Time::S));
}

void
NrSlSchedulerHolBlockingTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time simStop(Seconds(6));
    uint32_t udpPacketSize(40);
    uint16_t udpPortA(8000);
    uint16_t udpPortB(8001);
    Time packetInterval(MilliSeconds(100));

    // Install the stub MCS controller, wired the same way as NrSlHelper
    // wires a configured controller
    auto senderMac = m_senderDevice->GetMac(0)->GetObject<NrSlUeMac>();
    auto controller = CreateObject<NrSlTestStubMcsController>();
    controller->SetNrSlUeMac(senderMac);
    controller->SetNrSlUeMacScheduler(m_scheduler);
    m_scheduler->SetAttribute("McsController", PointerValue(controller));

    // Flow A: unicast to dstL2Id=2, the destination the stub controller
    // reports as infeasible.  Its higher priority (lower value) ensures destination
    // 2 wins the scheduler's destination selection at every trigger.
    SidelinkInfo slInfoA;
    slInfoA.m_harqEnabled = false;
    slInfoA.m_pdb = MilliSeconds(20);
    slInfoA.m_dynamic = true;
    slInfoA.m_dstL2Id = 2;
    slInfoA.m_castType = SidelinkInfo::CastType::Unicast;
    slInfoA.m_priority = 1;
    slInfoA.m_rri = MilliSeconds(20);

    // Flow B: groupcast to dstL2Id=100, feasible at the stub's fixed MCS
    SidelinkInfo slInfoB;
    slInfoB.m_harqEnabled = false;
    slInfoB.m_pdb = MilliSeconds(20);
    slInfoB.m_dynamic = true;
    slInfoB.m_dstL2Id = 100;
    slInfoB.m_castType = SidelinkInfo::CastType::Groupcast;
    slInfoB.m_priority = 2;
    slInfoB.m_rri = MilliSeconds(20);

    Ipv4Address destination("7.0.0.2");
    auto txRuleA =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPortA, slInfoA);
    auto rxRuleA =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPortA, slInfoA);
    auto txRuleB =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPortB, slInfoB);
    auto rxRuleB =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPortB, slInfoB);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_senderDevice), txRuleA);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_receiverDevice), rxRuleA);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_senderDevice), txRuleB);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_receiverDevice), rxRuleB);

    DataRate dataRate{static_cast<uint64_t>(udpPacketSize * 8 / packetInterval.GetSeconds())};
    Address remoteAddressA = InetSocketAddress(destination, udpPortA);
    Address remoteAddressB = InetSocketAddress(destination, udpPortB);

    // Flow A starts first so that destination 2 is backlogged before flow B
    // has data to send
    OnOffHelper clientA("ns3::UdpSocketFactory", remoteAddressA);
    clientA.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    clientA.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer appsA = clientA.Install(m_senderDevice->GetNode());
    appsA.Start(Seconds(2.0));
    appsA.Stop(simStop);

    OnOffHelper clientB("ns3::UdpSocketFactory", remoteAddressB);
    clientB.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    clientB.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer appsB = clientB.Install(m_senderDevice->GetNode());
    appsB.Start(Seconds(2.1));
    appsB.Stop(simStop);

    // Sink for flow B on the receiver, to confirm end-to-end delivery
    Address localAddressB = InetSocketAddress(Ipv4Address::GetAny(), udpPortB);
    PacketSinkHelper sinkHelperB("ns3::UdpSocketFactory", localAddressB);
    sinkHelperB.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    ApplicationContainer sinkAppsB = sinkHelperB.Install(m_receiverDevice->GetNode());
    sinkAppsB.Start(Seconds(2.0));

    // Count grant creations per destination via the HARQ Allocate trace
    PointerValue harqPtrValue;
    senderMac->GetAttribute("NrSlUeMacHarq", harqPtrValue);
    auto harq = harqPtrValue.GetObject()->GetObject<NrSlUeMacHarq>();
    NS_ASSERT_MSG(harq, "Failed to get NrSlUeMacHarq from sender MAC");
    harq->TraceConnectWithoutContext(
        "Allocate",
        MakeCallback(&NrSlSchedulerHolBlockingTestCase::NotifyHarqAllocate, this));

    Simulator::Stop(simStop);
    Simulator::Run();

    NS_TEST_ASSERT_MSG_GT(m_grantCount[100],
                          0U,
                          "No grants were created for feasible destination 100; the "
                          "infeasible destination 2 blocked the scheduling of other "
                          "destinations");
    NS_TEST_EXPECT_MSG_EQ(m_grantCount[2],
                          0U,
                          "Grants were created for destination 2, for which the MCS "
                          "controller reported no feasible MCS");
    auto sinkB = DynamicCast<PacketSink>(sinkAppsB.Get(0));
    NS_TEST_EXPECT_MSG_GT(sinkB->GetTotalRx(), 0U, "No flow B data was delivered to the receiver");

    Simulator::Destroy();
}

/**
 * This test case verifies that SPS logical channels with different resource
 * reservation intervals (RRIs) are not multiplexed in one grant when they also
 * have different priorities.
 *
 * Three SPS flows to one destination have priorities 1, 2 and 3 and RRIs of
 * 100 ms, 50 ms and 50 ms.  Their first packets arrive in the same slot, so all
 * three logical channels need a grant in the same scheduling round.
 */
class NrSlSchedulerSpsRriPriorityTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerSpsRriPriorityTestCase
     * @param name Name of the test
     */
    NrSlSchedulerSpsRriPriorityTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for the scheduling report
     * @param report the scheduling report
     */
    void NotifySchedulingReport(const NrSlUeMacSchedulerDefault::SchedulingReport& report);

    std::map<uint8_t, Time> m_lcRri; //!< Configured RRI of each LC ID
    std::set<uint8_t> m_grantedLcs;  //!< LC IDs for which a grant was created
};

void
NrSlSchedulerSpsRriPriorityTestCase::NotifySchedulingReport(
    const NrSlUeMacSchedulerDefault::SchedulingReport& report)
{
    const auto& grant = report.m_grant;
    if (grant.isDynamic || grant.slotAllocations.empty())
    {
        return;
    }
    for (const auto& pdu : grant.slotAllocations.begin()->slRlcPduInfo)
    {
        NS_LOG_INFO("SPS grant with RRI " << grant.rri.As(Time::MS) << " carries LC " << +pdu.lcid);
        m_grantedLcs.insert(pdu.lcid);
        NS_TEST_EXPECT_MSG_EQ(grant.rri,
                              m_lcRri.at(pdu.lcid),
                              "LC " << +pdu.lcid << " is in a grant with a different RRI");
    }
}

void
NrSlSchedulerSpsRriPriorityTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    const uint32_t dstL2Id = 2;
    const Ipv4Address destination("7.0.0.2");
    const std::vector<Time> rris{MilliSeconds(100), MilliSeconds(50), MilliSeconds(50)};

    // All three logical channels fit in one TB at this MCS
    m_scheduler->SetMcs(dstL2Id, 14);

    for (std::size_t i = 0; i < rris.size(); i++)
    {
        const uint16_t port = 8000 + i;
        SidelinkInfo slInfo;
        slInfo.m_harqEnabled = false;
        slInfo.m_pdb = MilliSeconds(20);
        slInfo.m_dynamic = false;
        slInfo.m_dstL2Id = dstL2Id;
        slInfo.m_castType = SidelinkInfo::CastType::Unicast;
        slInfo.m_priority = i + 1;
        slInfo.m_rri = rris[i];
        auto rule =
            Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, port, slInfo);
        m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), rule);
        m_lcRri[5 + i] = rris[i]; // LC IDs are assigned from 5 in activation order

        auto client = CreateObject<UdpClient>();
        client->SetAttribute("Remote", AddressValue(InetSocketAddress(destination, port)));
        client->SetAttribute("MaxPackets", UintegerValue(4));
        client->SetAttribute("Interval", TimeValue(rris[i]));
        client->SetAttribute("PacketSize", UintegerValue(20));
        m_senderDevice->GetNode()->AddApplication(client);
        // Start away from a slot boundary, so that the packets arrive in the same slot
        client->SetStartTime(MicroSeconds(3000100));
    }

    m_scheduler->TraceConnectWithoutContext(
        "SchedulingReport",
        MakeCallback(&NrSlSchedulerSpsRriPriorityTestCase::NotifySchedulingReport, this));

    Simulator::Stop(Seconds(3.5));
    Simulator::Run();

    NS_TEST_EXPECT_MSG_EQ(m_grantedLcs.size(), rris.size(), "Not all LCs were granted resources");

    Simulator::Destroy();
}

/**
 * This test case verifies that the need for a supplemental dynamic grant at one
 * destination does not affect the grant type of another destination that uses
 * the same logical channel ID.
 *
 * Two SPS flows are configured, to destinations 2 and 100; the logical channel
 * of each has LC ID 5.  Once destination 2 has an SPS grant, a packet larger than
 * that grant can carry arrives for it, in the same slot as the only packet for
 * destination 100.  The excess data of destination 2 must be served with a dynamic
 * grant, and destination 100 with an SPS grant.
 */
class NrSlSchedulerSupplementalDstTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerSupplementalDstTestCase
     * @param name Name of the test
     */
    NrSlSchedulerSupplementalDstTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Trace sink for the scheduling report
     * @param report the scheduling report
     */
    void NotifySchedulingReport(const NrSlUeMacSchedulerDefault::SchedulingReport& report);

    std::map<uint32_t, uint32_t> m_dynamicGrants; //!< Dynamic grants per destination L2 ID
    std::map<uint32_t, uint32_t> m_spsGrants;     //!< SPS grants per destination L2 ID
};

void
NrSlSchedulerSupplementalDstTestCase::NotifySchedulingReport(
    const NrSlUeMacSchedulerDefault::SchedulingReport& report)
{
    const auto& grant = report.m_grant;
    if (grant.slotAllocations.empty())
    {
        return;
    }
    const auto& slot = *grant.slotAllocations.begin();
    NS_LOG_INFO((grant.isDynamic ? "Dynamic" : "SPS") << " grant for destination " << slot.dstL2Id);
    for (const auto& pdu : slot.slRlcPduInfo)
    {
        NS_TEST_EXPECT_MSG_EQ(+pdu.lcid, 5, "Both destinations should use LC ID 5");
    }
    auto& grants = grant.isDynamic ? m_dynamicGrants : m_spsGrants;
    grants[slot.dstL2Id]++;
}

void
NrSlSchedulerSupplementalDstTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    const Ipv4Address destination("7.0.0.2");
    const uint16_t portA = 8000;
    const uint16_t portB = 8001;

    SidelinkInfo slInfoA;
    slInfoA.m_harqEnabled = false;
    slInfoA.m_pdb = MilliSeconds(20);
    slInfoA.m_dynamic = false;
    slInfoA.m_dstL2Id = 2;
    slInfoA.m_castType = SidelinkInfo::CastType::Unicast;
    slInfoA.m_priority = 1;
    slInfoA.m_rri = MilliSeconds(20);

    SidelinkInfo slInfoB = slInfoA;
    slInfoB.m_dstL2Id = 100;
    slInfoB.m_castType = SidelinkInfo::CastType::Groupcast;
    slInfoB.m_priority = 2;

    auto ruleA =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, portA, slInfoA);
    auto ruleB =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, portB, slInfoB);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), ruleA);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), ruleB);

    auto addClient = [this,
                      &destination](uint16_t port, uint32_t size, uint32_t count, Time start) {
        auto client = CreateObject<UdpClient>();
        client->SetAttribute("Remote", AddressValue(InetSocketAddress(destination, port)));
        client->SetAttribute("MaxPackets", UintegerValue(count));
        client->SetAttribute("Interval", TimeValue(MilliSeconds(20)));
        client->SetAttribute("PacketSize", UintegerValue(size));
        m_senderDevice->GetNode()->AddApplication(client);
        client->SetStartTime(start);
    };
    // Start away from a slot boundary, so that the last two packets arrive in the same slot
    addClient(portA, 20, 10, MicroSeconds(3000100));
    addClient(portA, 500, 1, MicroSeconds(3105100));
    addClient(portB, 20, 1, MicroSeconds(3105100));

    m_scheduler->TraceConnectWithoutContext(
        "SchedulingReport",
        MakeCallback(&NrSlSchedulerSupplementalDstTestCase::NotifySchedulingReport, this));

    Simulator::Stop(Seconds(3.3));
    Simulator::Run();

    NS_TEST_EXPECT_MSG_GT(m_spsGrants[2], 0U, "No SPS grant for destination 2");
    NS_TEST_EXPECT_MSG_GT(m_dynamicGrants[2], 0U, "No supplemental grant for destination 2");
    NS_TEST_EXPECT_MSG_GT(m_spsGrants[100], 0U, "No SPS grant for destination 100");
    NS_TEST_EXPECT_MSG_EQ(m_dynamicGrants[100],
                          0U,
                          "The supplemental need of destination 2 was applied to destination 100");

    Simulator::Destroy();
}

/**
 * Stub MCS controller for the blind-retransmission numTx and SPS MCS change
 * tests.  From both the creation (DoGetGrantParams) and publication
 * (DoConfirmGrantMcs) entry points, reports a fixed MCS of 5 for all
 * destinations.  The creation entry point also reports the numTx value
 * configured through SetNumTx(), if one is set.  If a sequence is set with
 * SetConfirmMcsSequence(), the publication entry point reports its values
 * in turn, cyclically, instead of the fixed MCS.
 */
class NrSlTestNumTxStubMcsController : public NrSlMcsController
{
  public:
    /**
     * @brief Get the type id
     * @return the type id of the class
     */
    static TypeId GetTypeId();

    /**
     * @brief Set the numTx value reported with each grant selection
     * @param numTx The numTx value to report, or std::nullopt to report none
     */
    void SetNumTx(std::optional<uint8_t> numTx);

    /**
     * @brief Set the MCS values reported, cyclically, at grant publication
     * @param sequence The MCS values; empty to report the fixed MCS of 5
     */
    void SetConfirmMcsSequence(const std::vector<uint8_t>& sequence);

  private:
    GrantParams DoGetGrantParams(uint32_t dstL2Id,
                                 SidelinkInfo::CastType castType,
                                 uint32_t numRbs,
                                 uint32_t tbSize) override;
    McsSelection DoConfirmGrantMcs(uint32_t dstL2Id,
                                   SidelinkInfo::CastType castType,
                                   uint32_t numRbs,
                                   uint8_t numTx) override;

    std::optional<uint8_t> m_numTx;         //!< numTx reported with each grant selection
    std::vector<uint8_t> m_confirmSequence; //!< MCS values reported at grant publication
    std::size_t m_confirmIndex{0};          //!< Index of the next value in m_confirmSequence
};

TypeId
NrSlTestNumTxStubMcsController::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrSlTestNumTxStubMcsController")
                            .SetParent<NrSlMcsController>()
                            .AddConstructor<NrSlTestNumTxStubMcsController>();
    return tid;
}

void
NrSlTestNumTxStubMcsController::SetNumTx(std::optional<uint8_t> numTx)
{
    m_numTx = numTx;
}

void
NrSlTestNumTxStubMcsController::SetConfirmMcsSequence(const std::vector<uint8_t>& sequence)
{
    m_confirmSequence = sequence;
    m_confirmIndex = 0;
}

GrantParams
NrSlTestNumTxStubMcsController::DoGetGrantParams([[maybe_unused]] uint32_t dstL2Id,
                                                 [[maybe_unused]] SidelinkInfo::CastType castType,
                                                 [[maybe_unused]] uint32_t numRbs,
                                                 [[maybe_unused]] uint32_t tbSize)
{
    GrantParams params;
    params.mcs = 5;
    params.numTx = m_numTx;
    return params;
}

McsSelection
NrSlTestNumTxStubMcsController::DoConfirmGrantMcs([[maybe_unused]] uint32_t dstL2Id,
                                                  [[maybe_unused]] SidelinkInfo::CastType castType,
                                                  [[maybe_unused]] uint32_t numRbs,
                                                  [[maybe_unused]] uint8_t numTx)
{
    McsSelection selection;
    selection.mcs = 5;
    if (!m_confirmSequence.empty())
    {
        selection.mcs = m_confirmSequence[m_confirmIndex];
        m_confirmIndex = (m_confirmIndex + 1) % m_confirmSequence.size();
    }
    return selection;
}

/**
 * This test case verifies that in a blind-retransmission configuration
 * (HARQ enabled, PSFCH period 0), the number of resources the scheduler
 * selects for a grant, and the reservation announced in each slot
 * allocation, follow the MCS controller's numTx selection rather than
 * always using the pool maximum.
 *
 * A single HARQ-enabled dynamic flow is configured, with the stub MCS
 * controller reporting a numTx below the pool maximum of 5.  Every
 * created grant is checked through the scheduler's GrantCreated trace:
 * nSelected and each slot allocation's announcedNumTx must equal the
 * controller's numTx.  A companion configuration with no controller
 * numTx checks that the selection defaults to the pool maximum, which
 * also confirms that the capped configuration had more resources
 * available than the cap.
 */
class NrSlSchedulerBlindNumTxTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerBlindNumTxTestCase
     * @param name Name of the test
     * @param controllerNumTx numTx reported by the stub MCS controller
     * @param expectedNumTx Expected resource count and announced reservation
     */
    NrSlSchedulerBlindNumTxTestCase(const std::string& name,
                                    std::optional<uint8_t> controllerNumTx,
                                    uint8_t expectedNumTx)
        : NrSlSchedulerTestCase(name),
          m_controllerNumTx(controllerNumTx),
          m_expectedNumTx(expectedNumTx)
    {
    }

  private:
    void DoRun() override;

    /**
     * Callback for scheduler GrantCreated trace; checks the selected
     * resource count and announced reservation of every created grant.
     *
     * @param grant The created grant.
     * @param psfchPeriod The PSFCH period.
     */
    void NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant, uint16_t psfchPeriod);

    std::optional<uint8_t> m_controllerNumTx; //!< numTx reported by the stub MCS controller
    uint8_t m_expectedNumTx;                  //!< Expected resource count and reservation
    uint32_t m_grantCount{0};                 //!< Number of GrantCreated events
};

void
NrSlSchedulerBlindNumTxTestCase::NotifyGrantCreated(const NrSlUeMacScheduler::GrantInfo& grant,
                                                    uint16_t psfchPeriod)
{
    m_grantCount++;
    NS_LOG_INFO("Grant created (count " << m_grantCount << ") with nSelected " << +grant.nSelected);
    NS_TEST_EXPECT_MSG_EQ(psfchPeriod, 0, "Test expects a blind-retransmission configuration");
    NS_TEST_EXPECT_MSG_EQ(+grant.nSelected,
                          +m_expectedNumTx,
                          "Selected resource count does not follow the controller numTx");
    for (const auto& alloc : grant.slotAllocations)
    {
        NS_TEST_ASSERT_MSG_EQ(alloc.announcedNumTx.has_value(),
                              true,
                              "Slot allocation carries no announced reservation");
        NS_TEST_EXPECT_MSG_EQ(+alloc.announcedNumTx.value(),
                              +m_expectedNumTx,
                              "Announced reservation does not follow the controller numTx");
    }
}

void
NrSlSchedulerBlindNumTxTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time udpStart(Seconds(3));
    Time udpStop(Seconds(6));
    uint32_t udpPacketSize(40);
    uint16_t udpPort(8000);
    Time packetInterval(MilliSeconds(100));

    // Install the stub MCS controller, wired the same way as NrSlHelper
    // wires a configured controller
    auto senderMac = m_senderDevice->GetMac(0)->GetObject<NrSlUeMac>();
    auto controller = CreateObject<NrSlTestNumTxStubMcsController>();
    controller->SetNumTx(m_controllerNumTx);
    controller->SetNrSlUeMac(senderMac);
    controller->SetNrSlUeMacScheduler(m_scheduler);
    m_scheduler->SetAttribute("McsController", PointerValue(controller));

    // HARQ-enabled dynamic flow; the helper's default PSFCH period of 0
    // places resource selection on the blind-retransmission path
    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = true;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);

    Ipv4Address destination("7.0.0.2");
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    Address remoteAddress = InetSocketAddress(destination, udpPort);
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    DataRate dataRate{static_cast<uint64_t>(udpPacketSize * 8 / packetInterval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    clientApps.Start(udpStart);
    clientApps.Stop(udpStop);

    m_scheduler->TraceConnectWithoutContext(
        "GrantCreated",
        MakeCallback(&NrSlSchedulerBlindNumTxTestCase::NotifyGrantCreated, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    NS_TEST_ASSERT_MSG_GT(m_grantCount, 0U, "No grants were created");

    Simulator::Destroy();
}

/**
 * This test case verifies that the TB size of a published SPS grant
 * always corresponds to the MCS the grant is sent with, when an MCS
 * controller changes the MCS at publication.
 *
 * The stub MCS controller selects MCS 5 at grant creation and alternates
 * MCS 5 and 14 at each publication.  Every published grant's MCS and TB
 * size are recorded; each MCS must always be published with the same TB
 * size, and the TB size at MCS 14 must exceed the one at MCS 5.
 */
class NrSlSchedulerSpsMcsChangeTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerSpsMcsChangeTestCase
     * @param name Name of the test
     */
    NrSlSchedulerSpsMcsChangeTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoRun() override;

    /**
     * Callback for scheduler GrantPublished trace; records the TB size
     * published at each MCS.
     *
     * @param grant The published grant.
     * @param psfchPeriod The PSFCH period.
     */
    void NotifyGrantPublished(const NrSlUeMac::NrSlGrant& grant, uint16_t psfchPeriod);

    std::map<uint8_t, std::set<uint32_t>> m_tbSizesPerMcs; //!< TB sizes published at each MCS
};

void
NrSlSchedulerSpsMcsChangeTestCase::NotifyGrantPublished(const NrSlUeMac::NrSlGrant& grant,
                                                        [[maybe_unused]] uint16_t psfchPeriod)
{
    if (grant.slotAllocations.empty())
    {
        return;
    }
    auto mcs = grant.slotAllocations.begin()->mcs;
    NS_LOG_INFO("Grant published at MCS " << +mcs << " with TB size " << grant.tbSize);
    m_tbSizesPerMcs[mcs].insert(grant.tbSize);
}

void
NrSlSchedulerSpsMcsChangeTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time udpStart(Seconds(3));
    Time udpStop(Seconds(5));
    uint32_t udpPacketSize(40);
    uint16_t udpPort(8000);
    Time packetInterval(MilliSeconds(100));

    auto senderMac = m_senderDevice->GetMac(0)->GetObject<NrSlUeMac>();
    auto controller = CreateObject<NrSlTestNumTxStubMcsController>();
    controller->SetConfirmMcsSequence({5, 14});
    controller->SetNrSlUeMac(senderMac);
    controller->SetNrSlUeMacScheduler(m_scheduler);
    m_scheduler->SetAttribute("McsController", PointerValue(controller));

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = false;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);

    Ipv4Address destination("7.0.0.2");
    auto txRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPort, slInfo);
    auto rxRule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPort, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_senderDevice), txRule);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(2), NetDeviceContainer(m_receiverDevice), rxRule);

    Address remoteAddress = InetSocketAddress(destination, udpPort);
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    DataRate dataRate{static_cast<uint64_t>(udpPacketSize * 8 / packetInterval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, udpPacketSize);
    ApplicationContainer clientApps = sidelinkClient.Install(m_senderDevice->GetNode());
    clientApps.Start(udpStart);
    clientApps.Stop(udpStop);

    m_scheduler->TraceConnectWithoutContext(
        "GrantPublished",
        MakeCallback(&NrSlSchedulerSpsMcsChangeTestCase::NotifyGrantPublished, this));

    Simulator::Stop(udpStop);
    Simulator::Run();

    for (uint8_t mcs : {5, 14})
    {
        auto it = m_tbSizesPerMcs.find(mcs);
        NS_TEST_ASSERT_MSG_EQ((it != m_tbSizesPerMcs.end()),
                              true,
                              "No grant published at MCS " << +mcs);
        NS_TEST_EXPECT_MSG_EQ(it->second.size(),
                              1U,
                              "Grants at MCS " << +mcs << " published with different TB sizes");
    }
    NS_TEST_EXPECT_MSG_GT(*m_tbSizesPerMcs[14].begin(),
                          *m_tbSizesPerMcs[5].begin(),
                          "TB size at MCS 14 not larger than at MCS 5");

    Simulator::Destroy();
}

/**
 * Four-phase system test of SPS grant MCS adaptation.  The Ideal MCS
 * controller drives the MCS of an existing SPS grant up and down at
 * publication time; when the MCS drops below the level whose TB capacity
 * carries the committed payload, the shortfall must be drained by
 * supplemental dynamic grants (catch-up grants) rather than by
 * reselecting the SPS grant.  Completing the run is also a regression
 * check for a multi-LC HARQ transport-block-size abort that was
 * triggered by a large downward MCS swing on a grant carrying two
 * logical channels.
 *
 * Scenario: two nodes, one destination (dstL2Id 2) with two logical
 * channels, HARQ feedback on (PSFCH period 4), static error model,
 * LogDistance exponent-4 propagation.  SNR is forced by scheduled
 * position steps on the sender, reusing the distance-based geometry of
 * the ideal MCS controller test suite (margin 0, target BLER 0.1).
 * The expected MCS values here are lower than that suite's
 * one-subchannel values because the grant's two-subchannel width
 * spreads the transmit power over twice the RBs (about 3 dB lower
 * sub-band SNR).
 *
 * Engineering of the payload floor (TB size values from the PSFCH
 * tables in nr-sl-transport-block-size-test.cc): MinimumSpsGrantSize
 * pins the committed payload at K = 300 bytes, above the per-period
 * arrivals (two 50-byte UDP packets, about 164 bytes of RLC PDUs plus
 * MAC subheaders).  With reception history at 800 m the grant takes
 * L = 2 subchannels: the one-subchannel TB at the selected MCS cannot
 * carry K.  In Phase B the two-subchannel TB still covers the
 * arrivals, so no supplemental grants are needed.  At the Phase C
 * distance the confirmed MCS stays publishable at the grant's width,
 * but its two-subchannel TB falls below the per-period arrivals, so
 * supplemental grants must appear each period.
 *
 * The very first grant is created before any reception history (MCS 0
 * over a wide allocation, published at the MCS confirmed for that
 * width); the first reselection re-fits it to the two-subchannel
 * steady state.  The Phase A window begins after that settling.
 *
 * Phases (sender distance, expected behavior):
 * - A (800 m): SPS grant at MCS 15, no supplemental grants.
 * - B (1000 m): downward McsChange on the EXISTING grant to MCS 10,
 *   TB still covers the arrivals, no supplemental grants.
 * - C (1450 m): MCS drops below the payload floor; supplemental
 *   dynamic grants bridge the shortfall (their one-subchannel MCS also
 *   stays within the Phase C band) until counter-expiry reselection
 *   re-fits the grant to the degraded channel; the run completes
 *   without the HARQ abort.
 * - D (800 m): MCS returns to the Phase A value on the same grant (no
 *   ratchet on recovery); supplemental grants stop.
 *
 * The static error model and the locked RNG make each observed value
 * deterministic.  The Phase C assertion uses an MCS band rather than an
 * exact value so that the test survives error-model curve updates; the
 * SPS grant is reselected at every counter expiry (SlProbResourceKeep 0),
 * so that the first reselection re-fits the initial grant; and the
 * assertion windows leave settling gaps
 * after each position step (the 5-sample filter window flushes
 * pre-step samples over a few hundred milliseconds).
 */
class NrSlSchedulerSpsMcsAdaptationTestCase : public NrSlSchedulerTestCase
{
  public:
    /**
     * @brief Create NrSlSchedulerSpsMcsAdaptationTestCase
     * @param name Name of the test
     */
    NrSlSchedulerSpsMcsAdaptationTestCase(const std::string& name)
        : NrSlSchedulerTestCase(name)
    {
    }

  private:
    void DoSetup() override;
    void DoTeardown() override;
    void DoRun() override;

    /**
     * Callback for the receiver PSSCH reception trace; records per-TB
     * MCS and TB size with a timestamp.
     *
     * @param params The reception trace parameters.
     */
    void NotifySlPsschRx(SlRxDataPacketTraceParams params);

    /**
     * Callback for the scheduler McsChange trace.
     *
     * @param dstL2Id The destination L2 ID.
     * @param oldMcs The old MCS value.
     * @param newMcs The new MCS value.
     */
    void NotifyMcsChange(uint32_t dstL2Id, uint8_t oldMcs, uint8_t newMcs);

    /**
     * Callback for the scheduler SchedulingReport trace; records SPS
     * grant creations and supplemental dynamic grants with timestamps.
     * All logical channels here are SPS, so every dynamic grant is a
     * supplemental (catch-up) grant.
     *
     * @param report The scheduling report.
     */
    void NotifySchedulingReport(const NrSlUeMacSchedulerDefault::SchedulingReport& report);

    /**
     * Callback for the PacketSink Rx traces of both flows; records
     * application-level received bytes with a timestamp.
     *
     * @param packet The received packet.
     * @param from The sender address.
     */
    void NotifySinkRx(Ptr<const Packet> packet, const Address& from);

    /**
     * Move the sender to a new x coordinate (an SNR step).
     *
     * @param x The new x coordinate in meters.
     */
    void MoveSenderTo(double x);

    /**
     * Assert that every PSSCH reception in the window has an MCS within
     * [minMcs, maxMcs], and that the window contains at least one
     * reception (delivery continues in every phase).
     *
     * @param start Window start.
     * @param stop Window stop.
     * @param minMcs Lowest acceptable MCS.
     * @param maxMcs Highest acceptable MCS.
     * @param context Phase description for failure messages.
     */
    void CheckMcsWindow(Time start,
                        Time stop,
                        uint8_t minMcs,
                        uint8_t maxMcs,
                        const std::string& context);

    /**
     * Count timestamps falling within [start, stop].
     *
     * @param events The timestamps.
     * @param start Window start.
     * @param stop Window stop.
     * @return the number of timestamps within the window
     */
    uint32_t CountInWindow(const std::vector<Time>& events, Time start, Time stop) const;

    /**
     * Check for an MCS change of the given direction within [start, stop].
     *
     * @param start Window start.
     * @param stop Window stop.
     * @param downward True to look for a decrease, false for an increase.
     * @return true if a matching MCS change was recorded in the window
     */
    bool HasMcsChange(Time start, Time stop, bool downward) const;

    /**
     * Sum application-level received bytes within [start, stop].
     *
     * @param start Window start.
     * @param stop Window stop.
     * @return the received byte total within the window
     */
    uint64_t SumRxBytes(Time start, Time stop) const;

    /// Record of one PSSCH reception
    struct RxRecord
    {
        Time t;          //!< Reception time
        uint8_t mcs;     //!< MCS of the transport block
        uint32_t tbSize; //!< Transport block size in bytes
    };

    /// Record of one McsChange trace event
    struct McsChangeRecord
    {
        Time t;         //!< Event time
        uint8_t oldMcs; //!< MCS before the change
        uint8_t newMcs; //!< MCS after the change
    };

    /// Record of one application-level reception
    struct SinkRxRecord
    {
        Time t;         //!< Reception time
        uint32_t bytes; //!< Received bytes
    };

    std::vector<RxRecord> m_rxRecords;         //!< PSSCH receptions
    std::vector<McsChangeRecord> m_mcsChanges; //!< McsChange trace events
    std::vector<Time> m_spsCreations;          //!< SPS grant creation times
    std::vector<Time> m_supplementalGrants;    //!< Supplemental dynamic grant times
    std::vector<SinkRxRecord> m_sinkRx;        //!< Application-level receptions
    uint32_t m_seedCache{1};                   //!< Cached value of RngSeed
    uint64_t m_runCache{1};                    //!< Cached value of RngRun

    static constexpr double CENTRAL_FREQUENCY{793e6}; //!< Center frequency in Hz
    /// Phase A and D sender distance in m
    static constexpr double PHASE_A_DISTANCE{800};
    /// Phase B sender distance in m
    static constexpr double PHASE_B_DISTANCE{1000};
    /// Phase C sender distance in m; the grant's width remains publishable
    /// but its TB capacity falls below the per-period arrivals
    static constexpr double PHASE_C_DISTANCE{1450};
    /// Expected MCS at the Phase A distance at the grant's allocation width
    static constexpr uint8_t PHASE_A_MCS{15};
    /// Expected MCS at the Phase B distance at the grant's allocation width
    static constexpr uint8_t PHASE_B_MCS{10};
    static constexpr uint8_t PHASE_C_MAX_MCS{6}; //!< Highest MCS accepted in Phase C
    /// Pins the committed payload K above the per-period arrivals
    static constexpr uint16_t MIN_SPS_GRANT_SIZE{300};
    static constexpr uint32_t UDP_PAYLOAD_SIZE{50}; //!< UDP payload per packet in bytes
};

void
NrSlSchedulerSpsMcsAdaptationTestCase::DoSetup()
{
    NS_LOG_FUNCTION(this);

    // Lock down the RngSeed and RngRun values for this test; cache previous values
    m_seedCache = RngSeedManager::GetSeed();
    m_runCache = RngSeedManager::GetRun();
    Config::SetGlobal("RngSeed", UintegerValue(1));
    Config::SetGlobal("RngRun", UintegerValue(1));

    // Distance-dependent loss so that scheduled position steps move the SNR
    // between engineered MCS operating points.  The exponent-4 LogDistance
    // configuration reproduces the Urban Microcell (UMi) LOS model from
    // WINNER+ B1 used by the ideal MCS controller test suite, whose
    // distance-to-MCS calibration this test reuses.
    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto lossModel = CreateObject<LogDistancePropagationLossModel>();
    double referenceLoss =
        7.56 - 2 * 17.3 * std::log10(1.5) + 2.7 * std::log10(CENTRAL_FREQUENCY / 1e9);
    lossModel->SetAttribute("Exponent", DoubleValue(4));
    lossModel->SetAttribute("ReferenceLoss", DoubleValue(referenceLoss));
    channel->AddPropagationLossModel(lossModel);

    auto senderNode = CreateObject<Node>();
    auto receiverNode = CreateObject<Node>();
    NodeContainer nodes;
    nodes.Add(senderNode);
    nodes.Add(receiverNode);

    auto senderMobility = CreateObject<ConstantPositionMobilityModel>();
    senderMobility->SetPosition(Vector(PHASE_A_DISTANCE, 0, 0));
    senderNode->AggregateObject(senderMobility);
    auto receiverMobility = CreateObject<ConstantPositionMobilityModel>();
    receiverMobility->SetPosition(Vector(0, 0, 0));
    receiverNode->AggregateObject(receiverMobility);

    m_nrSlHelper = CreateObject<NrSlHelper>();
    m_nrSlHelper->SetPc5MacAttribute("MaxSidelinkProcess", UintegerValue(m_maxSlHarqProcesses));
    m_nrSlHelper->SetPc5MacAttribute("MaxSidelinkProcessMultiplePdu",
                                     UintegerValue(m_maxSlHarqProcessesMultiplePdu));
    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
    // Reselect at every counter expiry, so that the first reselection
    // re-fits the initial no-history grant (see class comment)
    slPreconfig->SetAttribute("ProbResourceKeep", DoubleValue(0.0));
    slPreconfig->SetAttribute("MaxNumPerReserve", UintegerValue(m_maxNumPerReserve));
    // HARQ feedback on; the controller under test consumes it
    slPreconfig->SetAttribute("PsfchPeriod", UintegerValue(4));
    // The static error model has sharp SNR thresholds, making the MCS at a
    // given distance deterministic
    m_nrSlHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    // The distance-to-MCS calibration assumes 23 dBm transmit power
    m_nrSlHelper->SetPc5PhyAttribute("TxPower", DoubleValue(23));
    m_nrSlHelper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    m_nrSlHelper->SetSlMcsControllerTypeId(NrSlIdealMcsController::GetTypeId());
    m_nrSlHelper->SetPc5MacAttribute("EnableSensing", BooleanValue(false));
    auto netDev = m_nrSlHelper->InstallPc5UeDevice(nodes, channel, 793e6, 10e6, slPreconfig);
    m_senderDevice = netDev.Get(0)->GetObject<NrUeNetDevice>();
    m_receiverDevice = netDev.Get(1)->GetObject<NrUeNetDevice>();
    NS_ASSERT_MSG(m_senderDevice && m_receiverDevice, "Downcast failed");

    // Configure internet
    InternetStackHelper internet;
    internet.Install(nodes);
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(netDev);

    // Assign m_scheduler
    m_scheduler =
        NrSlHelper::GetSlScheduler(m_senderDevice)->GetObject<NrSlUeMacSchedulerDefault>();

    // Assign some stream numbers to random variables used
    int64_t streamBase(1000);
    [[maybe_unused]] int64_t streamsUsed(0);
    streamsUsed = m_nrSlHelper->AssignStreams(netDev, streamBase);
    streamBase = 2000;
    streamsUsed = internet.AssignStreams(nodes, streamBase);
}

void
NrSlSchedulerSpsMcsAdaptationTestCase::DoTeardown()
{
    NS_LOG_FUNCTION(this);
    // Restore the seed and run number that were in effect before this test
    Config::SetGlobal("RngSeed", UintegerValue(m_seedCache));
    Config::SetGlobal("RngRun", UintegerValue(m_runCache));
}

void
NrSlSchedulerSpsMcsAdaptationTestCase::NotifySlPsschRx(SlRxDataPacketTraceParams params)
{
    m_rxRecords.push_back({Simulator::Now(), params.m_mcs, params.m_tbSize});
    NS_LOG_DEBUG("PSSCH rx at " << Simulator::Now().As(Time::S) << " MCS " << +params.m_mcs
                                << " tbSize " << params.m_tbSize);
}

void
NrSlSchedulerSpsMcsAdaptationTestCase::NotifyMcsChange(uint32_t dstL2Id,
                                                       uint8_t oldMcs,
                                                       uint8_t newMcs)
{
    m_mcsChanges.push_back({Simulator::Now(), oldMcs, newMcs});
    NS_LOG_INFO("McsChange at " << Simulator::Now().As(Time::S) << " dstL2Id " << dstL2Id << " "
                                << +oldMcs << " -> " << +newMcs);
}

void
NrSlSchedulerSpsMcsAdaptationTestCase::NotifySchedulingReport(
    const NrSlUeMacSchedulerDefault::SchedulingReport& report)
{
    if (report.m_grant.isDynamic)
    {
        m_supplementalGrants.push_back(Simulator::Now());
        NS_LOG_INFO("Supplemental grant at " << Simulator::Now().As(Time::S));
    }
    else
    {
        m_spsCreations.push_back(Simulator::Now());
        NS_LOG_INFO("SPS grant creation at " << Simulator::Now().As(Time::S));
    }
}

void
NrSlSchedulerSpsMcsAdaptationTestCase::NotifySinkRx(Ptr<const Packet> packet,
                                                    [[maybe_unused]] const Address& from)
{
    m_sinkRx.push_back({Simulator::Now(), packet->GetSize()});
}

void
NrSlSchedulerSpsMcsAdaptationTestCase::MoveSenderTo(double x)
{
    NS_LOG_INFO("Moving sender to x = " << x << " m at " << Simulator::Now().As(Time::S));
    auto mobility = m_senderDevice->GetNode()->GetObject<MobilityModel>();
    mobility->SetPosition(Vector(x, 0, 0));
}

void
NrSlSchedulerSpsMcsAdaptationTestCase::CheckMcsWindow(Time start,
                                                      Time stop,
                                                      uint8_t minMcs,
                                                      uint8_t maxMcs,
                                                      const std::string& context)
{
    uint32_t count = 0;
    for (const auto& rec : m_rxRecords)
    {
        if (rec.t < start || rec.t > stop)
        {
            continue;
        }
        count++;
        NS_TEST_EXPECT_MSG_EQ((rec.mcs >= minMcs && rec.mcs <= maxMcs),
                              true,
                              context << ": received MCS " << +rec.mcs << " at "
                                      << rec.t.As(Time::S) << " outside [" << +minMcs << ","
                                      << +maxMcs << "]");
    }
    NS_TEST_EXPECT_MSG_GT(count, 0U, context << ": no PSSCH receptions in window");
}

uint32_t
NrSlSchedulerSpsMcsAdaptationTestCase::CountInWindow(const std::vector<Time>& events,
                                                     Time start,
                                                     Time stop) const
{
    uint32_t count = 0;
    for (const auto& t : events)
    {
        if (t >= start && t <= stop)
        {
            count++;
        }
    }
    return count;
}

bool
NrSlSchedulerSpsMcsAdaptationTestCase::HasMcsChange(Time start, Time stop, bool downward) const
{
    for (const auto& rec : m_mcsChanges)
    {
        if (rec.t < start || rec.t > stop)
        {
            continue;
        }
        if (downward ? (rec.newMcs < rec.oldMcs) : (rec.newMcs > rec.oldMcs))
        {
            return true;
        }
    }
    return false;
}

uint64_t
NrSlSchedulerSpsMcsAdaptationTestCase::SumRxBytes(Time start, Time stop) const
{
    uint64_t total = 0;
    for (const auto& rec : m_sinkRx)
    {
        if (rec.t >= start && rec.t <= stop)
        {
            total += rec.bytes;
        }
    }
    return total;
}

void
NrSlSchedulerSpsMcsAdaptationTestCase::DoRun()
{
    NS_LOG_FUNCTION(this);

    Time simStop(Seconds(7));
    uint16_t udpPortA(8000);
    uint16_t udpPortB(8001);
    Time packetInterval(MilliSeconds(100));

    // Pin the committed payload K above the per-period arrivals so that the
    // grant takes L = 2 subchannels once reception history exists (see
    // class comment)
    m_scheduler->SetAttribute("MinimumSpsGrantSize", UintegerValue(MIN_SPS_GRANT_SIZE));

    // Two logical channels to the same destination with identical attributes,
    // so both are served by one SPS grant
    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = true;
    slInfo.m_pdb = MilliSeconds(100);
    slInfo.m_dynamic = false;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(100);

    Ipv4Address destination("7.0.0.2");
    auto txRuleA =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPortA, slInfo);
    auto rxRuleA =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPortA, slInfo);
    auto txRuleB =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, udpPortB, slInfo);
    auto rxRuleB =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, udpPortB, slInfo);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_senderDevice), txRuleA);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_receiverDevice), rxRuleA);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_senderDevice), txRuleB);
    m_nrSlHelper->ActivateNrSlBearer(Seconds(1), NetDeviceContainer(m_receiverDevice), rxRuleB);

    // One 50-byte packet per flow per 100 ms period, aligned with the RRI
    DataRate dataRate{static_cast<uint64_t>(UDP_PAYLOAD_SIZE * 8 / packetInterval.GetSeconds())};
    for (uint16_t port : {udpPortA, udpPortB})
    {
        Address remoteAddress = InetSocketAddress(destination, port);
        OnOffHelper client("ns3::UdpSocketFactory", remoteAddress);
        client.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(false));
        client.SetConstantRate(dataRate, UDP_PAYLOAD_SIZE);
        ApplicationContainer apps = client.Install(m_senderDevice->GetNode());
        apps.Start(Seconds(2.0));
        apps.Stop(Seconds(6.9));

        Address localAddress = InetSocketAddress(Ipv4Address::GetAny(), port);
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory", localAddress);
        sinkHelper.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(false));
        ApplicationContainer sinkApps = sinkHelper.Install(m_receiverDevice->GetNode());
        sinkApps.Start(Seconds(2.0));
        sinkApps.Get(0)->TraceConnectWithoutContext(
            "Rx",
            MakeCallback(&NrSlSchedulerSpsMcsAdaptationTestCase::NotifySinkRx, this));
    }

    // Receiver PSSCH reception trace: per-TB MCS and TB size
    auto rxSpectrumPhy =
        m_receiverDevice->GetPhy(0)->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
    rxSpectrumPhy->TraceConnectWithoutContext(
        "RxPsschTraceUe",
        MakeCallback(&NrSlSchedulerSpsMcsAdaptationTestCase::NotifySlPsschRx, this));

    // Scheduler traces: MCS changes and grant accounting
    m_scheduler->TraceConnectWithoutContext(
        "McsChange",
        MakeCallback(&NrSlSchedulerSpsMcsAdaptationTestCase::NotifyMcsChange, this));
    m_scheduler->TraceConnectWithoutContext(
        "SchedulingReport",
        MakeCallback(&NrSlSchedulerSpsMcsAdaptationTestCase::NotifySchedulingReport, this));

    // SNR steps on the sender position (see class comment for the phases)
    Time stepBTime(Seconds(3.6));
    Time stepCTime(Seconds(4.4));
    Time stepDTime(Seconds(5.7));
    Simulator::Schedule(stepBTime,
                        &NrSlSchedulerSpsMcsAdaptationTestCase::MoveSenderTo,
                        this,
                        PHASE_B_DISTANCE);
    Simulator::Schedule(stepCTime,
                        &NrSlSchedulerSpsMcsAdaptationTestCase::MoveSenderTo,
                        this,
                        PHASE_C_DISTANCE);
    Simulator::Schedule(stepDTime,
                        &NrSlSchedulerSpsMcsAdaptationTestCase::MoveSenderTo,
                        this,
                        PHASE_A_DISTANCE);

    Simulator::Stop(simStop);
    Simulator::Run();

    // Reaching this point without the HARQ TB-size abort is the crash
    // regression check for the multi-LC overflow.

    // Assertion windows leave settling gaps after each position step; the
    // Phase A window additionally starts after the first reselection has
    // re-fit the initial no-history grant to its steady state
    Time aStart(Seconds(2.9));
    Time aStop(Seconds(3.5));
    Time bStart(Seconds(3.9));
    Time bStop(Seconds(4.3));
    Time cStart(Seconds(4.75));
    Time cStop(Seconds(5.6));
    Time dStart(Seconds(6.2));
    Time dStop(Seconds(6.8));

    NS_TEST_ASSERT_MSG_GT(m_spsCreations.size(), 0U, "No SPS grant was created");

    CheckMcsWindow(aStart, aStop, PHASE_A_MCS, PHASE_A_MCS, "Phase A");
    CheckMcsWindow(bStart, bStop, PHASE_B_MCS, PHASE_B_MCS, "Phase B");
    CheckMcsWindow(cStart, cStop, 0, PHASE_C_MAX_MCS, "Phase C");
    CheckMcsWindow(dStart, dStop, PHASE_A_MCS, PHASE_A_MCS, "Phase D");

    // Downward change applied to the EXISTING grant at each step down,
    // and recovery on the same grant (no ratchet) at the step up
    NS_TEST_EXPECT_MSG_EQ(HasMcsChange(Seconds(3.6), Seconds(4.0), true),
                          true,
                          "No downward McsChange at the Phase B step");
    NS_TEST_EXPECT_MSG_EQ(HasMcsChange(Seconds(4.4), Seconds(4.8), true),
                          true,
                          "No downward McsChange at the Phase C step");
    NS_TEST_EXPECT_MSG_EQ(HasMcsChange(Seconds(5.7), Seconds(6.1), false),
                          true,
                          "No upward McsChange at the Phase D step");

    // Supplemental grants appear only in Phase C.  They bridge the
    // shortfall between the Phase C MCS drop and the grant re-fit:
    // counter-expiry reselection re-creates the grant sized for the
    // degraded channel, after which no supplement is needed.  The count
    // therefore starts at the position step rather than at the settled
    // window, and SPS grant creations within Phase C are not asserted
    // against (reselection is the steady-state adaptation).
    NS_TEST_EXPECT_MSG_EQ(CountInWindow(m_supplementalGrants, aStart, aStop),
                          0U,
                          "Unexpected supplemental grants in Phase A");
    NS_TEST_EXPECT_MSG_EQ(CountInWindow(m_supplementalGrants, bStart, bStop),
                          0U,
                          "Unexpected supplemental grants in Phase B");
    NS_TEST_EXPECT_MSG_GT(CountInWindow(m_supplementalGrants, stepCTime, cStop),
                          0U,
                          "No supplemental grants after the Phase C step; catch-up is "
                          "not draining the shortfall below the payload floor");
    NS_TEST_EXPECT_MSG_EQ(CountInWindow(m_supplementalGrants, dStart, dStop),
                          0U,
                          "Supplemental grants did not stop in Phase D");

    // End-to-end delivery, including through the Phase C fade via
    // catch-up grants.  Sent: 2 flows x 50 bytes per 100 ms over
    // [2.0 s, 6.9 s), about 4900 bytes total; the thresholds leave
    // margin for losses in the Phase C fade.
    NS_TEST_EXPECT_MSG_GT(SumRxBytes(Seconds(0), simStop),
                          uint64_t{4000},
                          "Total delivered bytes below expectation");
    NS_TEST_EXPECT_MSG_GT(SumRxBytes(cStart, cStop),
                          uint64_t{400},
                          "Phase C delivered bytes below expectation; catch-up grants "
                          "are not carrying the committed payload");

    Simulator::Destroy();
}

/**
 * @ingroup nr-test
 *
 * @brief Sidelink scheduler test suite
 */
class NrSlSchedulerTestSuite : public TestSuite
{
  public:
    NrSlSchedulerTestSuite()
        : TestSuite("nr-sl-scheduler", Type::SYSTEM)
    {
        AddTestCase(new NrSlSchedulerLcDequeueResizeTestCase(
                        "Check per-LC dequeue size resizing to TB capacity"),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerMcsFitTestCase("Check SPS MCS change fit decision"),
                    Duration::QUICK);
        AddTestCase(
            new NrSlSchedulerMcsConfigTestCase("Check ability to configure MCS during runtime"),
            Duration::QUICK);
        AddTestCase(
            new NrSlSchedulerMultipleTbTestCase("Check multiple TB scheduling for large packets"),
            Duration::QUICK);
        AddTestCase(new NrSlSchedulerNumTbCalculationTestCase("Check number of TBs calculation"),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerHarqExhaustionTestCase("Check HARQ exhaustion handling"),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerSpsTestCase("Check SPS baseline with 100 periodic packets"),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerSpsJitterTestCase(
                        "Check SPS jitter with small packets (supplemental needed)",
                        20,
                        true),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerSpsJitterTestCase(
                        "Check SPS jitter with large packets (supplemental needed)",
                        130,
                        true),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerDynamicTbExpansionTestCase(
                        "Check dynamic grant TB expansion at MCS 14"),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerDynamicMultiPriorityTestCase(
                        "Check dynamic grant buffer with LCs of two priorities"),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerSpsJitterTestCase(
                        "Check SPS jitter at MCS 14 with small packets (no supplemental)",
                        20,
                        false,
                        14),
                    Duration::QUICK);
        // TB size at MCS 14 with 1 subchannel is 309 bytes, but leave 2 bytes overhead for 307.
        // Each packet incurs 33 bytes overhead, so need 2 * (packetSize + 33) > 307 to
        // trigger a supplemental grant.  The minimum size (used below) is 121 bytes.
        AddTestCase(new NrSlSchedulerSpsJitterTestCase(
                        "Check SPS jitter at MCS 14 with large packets (supplemental needed)",
                        121,
                        true,
                        14),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerRlcSegmentationTestCase("Check RLC segmentation stray bytes"),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerSpsReselectionTestCase(
                        "Check SPS reselection with SlProbResourceKeep = 0 (always reselect)",
                        0.0,
                        MilliSeconds(100)),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerSpsReselectionTestCase(
                        "Check SPS reselection with SlProbResourceKeep = 0.8 (mostly keep)",
                        0.8,
                        MilliSeconds(100)),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerSpsReselectionTestCase(
                        "Check SPS keep with packets arriving after the next period",
                        0.8,
                        MilliSeconds(250)),
                    Duration::QUICK);
        // The smallest T1 of the model, and the largest for numerology 0
        for (uint8_t t1 : {1, 3})
        {
            AddTestCase(new NrSlSchedulerSpsReselectionTestCase(
                            "Check SPS grant publication with T1 = " + std::to_string(t1),
                            0.8,
                            MilliSeconds(100),
                            t1),
                        Duration::QUICK);
        }

        // HARQ process ID (lifecycle) test cases

        using TxMode = NrSlSchedulerHarqLifecycleTestCase::TxMode;
        const std::vector<std::pair<TxMode, std::string>> txModes{
            {TxMode::SINGLE, "single tx"},
            {TxMode::BLIND, "blind retx"},
            {TxMode::FEEDBACK, "feedback retx"}};

        // Keep resources, HARQ ID persists across keep cycles
        for (const auto& [txMode, label] : txModes)
        {
            AddTestCase(new NrSlSchedulerHarqLifecycleTestCase("Keep resources (" + label + ")",
                                                               0.8,
                                                               txMode,
                                                               50),
                        Duration::QUICK);
        }
        // Reselect resources at every counter expiry
        for (const auto& [txMode, label] : txModes)
        {
            AddTestCase(new NrSlSchedulerHarqLifecycleTestCase("Reselect resources (" + label + ")",
                                                               0.0,
                                                               txMode,
                                                               50),
                        Duration::QUICK);
        }
        // SPS grant opportunities unused, high probKeep
        for (const auto& [txMode, label] : txModes)
        {
            AddTestCase(
                new NrSlSchedulerHarqLifecycleTestCase("Premature exhaustion (" + label + ")",
                                                       0.8,
                                                       txMode,
                                                       3),
                Duration::QUICK);
        }
        // SPS grant opportunities unused, no data at last slot
        AddTestCase(
            new NrSlSchedulerHarqLifecycleTestCase("No data at last slot", 0.0, TxMode::SINGLE, 3),
            Duration::QUICK);

        // HARQ ID reuse: stale SPS grant corrupts recycled ID timer
        AddTestCase(new NrSlSchedulerHarqIdReuseTestCase(
                        "Check HARQ ID reuse does not corrupt recycled process timer"),
                    Duration::QUICK);

        // Cross-destination head-of-line blocking: a destination with no
        // feasible MCS must not starve other destinations
        AddTestCase(new NrSlSchedulerHolBlockingTestCase(
                        "Check that an infeasible destination does not starve others"),
                    Duration::QUICK);

        // SPS LCs with different priorities and RRIs must not share a grant
        AddTestCase(
            new NrSlSchedulerSpsRriPriorityTestCase("Check SPS RRI filtering across LC priorities"),
            Duration::QUICK);

        // LC IDs are per destination, and so is the need for supplemental grants
        AddTestCase(new NrSlSchedulerSupplementalDstTestCase(
                        "Check supplemental grants are per destination"),
                    Duration::QUICK);

        // Blind retransmissions: resource selection follows the controller numTx
        AddTestCase(new NrSlSchedulerBlindNumTxTestCase(
                        "Check blind retransmissions follow controller numTx",
                        std::optional<uint8_t>(2),
                        2),
                    Duration::QUICK);
        AddTestCase(new NrSlSchedulerBlindNumTxTestCase(
                        "Check blind retransmissions use pool maximum without controller numTx",
                        std::nullopt,
                        5),
                    Duration::QUICK);

        // SPS TB size follows the MCS changed by the controller at publication
        AddTestCase(new NrSlSchedulerSpsMcsChangeTestCase(
                        "Check SPS TB size follows the MCS changed at publication"),
                    Duration::QUICK);

        // Four-phase SPS MCS adaptation system test with the Ideal controller
        AddTestCase(new NrSlSchedulerSpsMcsAdaptationTestCase(
                        "Check SPS MCS adaptation phases with Ideal controller"),
                    Duration::QUICK);
    }
};

static NrSlSchedulerTestSuite nrSlSchedulerTestSuite; //!< NR SL scheduler test suite
