// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "ns3/address.h"
#include "ns3/application-container.h"
#include "ns3/application-helper.h"
#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/data-rate.h"
#include "ns3/double.h"
#include "ns3/inet-socket-address.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-address-helper.h"
#include "ns3/ipv4-address.h"
#include "ns3/log.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/node.h"
#include "ns3/nr-sl-helper.h"
#include "ns3/nr-sl-olla-mcs-controller.h"
#include "ns3/nr-sl-phy-mac-common.h"
#include "ns3/nr-sl-preconfiguration-factory.h"
#include "ns3/nr-sl-qos-rule.h"
#include "ns3/nr-sl-static-error-model.h"
#include "ns3/nr-sl-trace-helper.h"
#include "ns3/nr-sl-ue-mac-scheduler-default.h"
#include "ns3/nr-sl-ue-mac.h"
#include "ns3/nstime.h"
#include "ns3/on-off-helper.h"
#include "ns3/packet-sink-helper.h"
#include "ns3/packet.h"
#include "ns3/pointer.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simulator.h"
#include "ns3/single-model-spectrum-channel.h"
#include "ns3/string.h"
#include "ns3/test.h"
#include "ns3/uinteger.h"
#include "ns3/vector.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlOllaMcsControllerTest");

/**
 * @brief Test of NrSlOllaMcsController::DecayedOffset()
 *
 * Checks the offset recovery arithmetic: no change before the decay
 * start time or at rate 0, linear decay toward zero from either sign,
 * stop at zero, and accumulation from the later of the decay start
 * time and the last offset write time.
 */
class NrSlOllaDecayedOffsetTestCase : public TestCase
{
  public:
    NrSlOllaDecayedOffsetTestCase()
        : TestCase("Check NrSlOllaMcsController::DecayedOffset()")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlOllaDecayedOffsetTestCase::DoRun()
{
    constexpr double TOLERANCE = 1e-9;
    constexpr double RATE = 2.0; // dB per second

    // Before the decay start time, the offset is unchanged
    double offset = NrSlOllaMcsController::DecayedOffset(-10.0,
                                                         Seconds(2), // decayStartAt
                                                         Seconds(0), // lastWrittenAt
                                                         Seconds(1), // now
                                                         RATE);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, -10.0, TOLERANCE, "Offset changed before decay start");

    // At exactly the decay start time, the offset is unchanged
    offset = NrSlOllaMcsController::DecayedOffset(-10.0, Seconds(2), Seconds(0), Seconds(2), RATE);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, -10.0, TOLERANCE, "Offset changed at decay start");

    // Rate 0 leaves the offset unchanged regardless of elapsed time
    offset = NrSlOllaMcsController::DecayedOffset(-10.0, Seconds(2), Seconds(0), Seconds(10), 0.0);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, -10.0, TOLERANCE, "Offset changed at rate 0");

    // Linear decay from a negative offset: 1 s at 2 dB/s
    offset = NrSlOllaMcsController::DecayedOffset(-10.0, Seconds(2), Seconds(0), Seconds(3), RATE);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, -8.0, TOLERANCE, "Negative offset decay incorrect");

    // Decay stops at zero and does not change sign
    offset = NrSlOllaMcsController::DecayedOffset(-1.0, Seconds(2), Seconds(0), Seconds(3), RATE);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, 0.0, TOLERANCE, "Negative offset decayed past zero");

    // Linear decay from a positive offset
    offset = NrSlOllaMcsController::DecayedOffset(3.0, Seconds(2), Seconds(0), Seconds(3), RATE);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, 1.0, TOLERANCE, "Positive offset decay incorrect");

    // Positive decay stops at zero as well
    offset = NrSlOllaMcsController::DecayedOffset(1.0, Seconds(2), Seconds(0), Seconds(3), RATE);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, 0.0, TOLERANCE, "Positive offset decayed past zero");

    // A zero offset stays zero
    offset = NrSlOllaMcsController::DecayedOffset(0.0, Seconds(2), Seconds(0), Seconds(3), RATE);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, 0.0, TOLERANCE, "Zero offset changed");

    // When the offset was last written after the decay start time (an
    // earlier decay application), decay accumulates only from the later
    // write time: 1 s of decay here, not 2 s
    offset = NrSlOllaMcsController::DecayedOffset(-10.0, Seconds(1), Seconds(2), Seconds(3), RATE);
    NS_TEST_ASSERT_MSG_EQ_TOL(offset, -8.0, TOLERANCE, "Decay not accumulated from last write");
}

/**
 * @ingroup tests
 *
 * Base class for OLLA MCS controller system test cases.
 *
 * Provides a two-node scenario patterned on the ideal-controller suite
 * (nr-sl-ideal-mcs-controller-test.cc): LogDistance exponent-4 loss with
 * the WINNER+ B1 reference loss, the static (AWGN) error model on both
 * the channel and the controller's predictor, numerology 0 at 793 MHz
 * with 10 MHz bandwidth, and a unicast flow from node 0 to node 1.  The
 * pool is PSFCH-configured (period 4) with a maximum of one PSSCH
 * transmission per TB, so every transport block is a single transmission
 * followed by one ACK/NACK/TIMEOUT feedback event driving the OLLA
 * offset.
 *
 * With this geometry the one-subchannel (10 RB) SINR at distance d is
 * 128.25 - 40*log10(d) dB: about 24.2 dB at 400 m (MCS 28 comfortably
 * feasible), 12.1 dB at 800 m (near the MCS 19 feasibility boundary at
 * target BLER 0.1), 8.25 dB at 1000 m (near the MCS 14 boundary), and
 * MCS 0 remains feasible down to about -4.4 dB (about 2100 m).
 *
 * Subclasses set the scenario knobs in their constructors, call
 * BuildAndRunScenario() from DoRun(), and assert on the recorded
 * observables: the controller's SinrEstimate and TrialResult traces
 * (merged in callback order), the transmitting MAC's SlPscchScheduling
 * trace, and the receiving PacketSink's Rx trace.
 */
class NrSlOllaSystemTestCase : public TestCase
{
  public:
    /**
     * @brief Create NrSlOllaSystemTestCase
     * @param name Name of the test
     */
    NrSlOllaSystemTestCase(const std::string& name)
        : TestCase(name)
    {
    }

  protected:
    /**
     * One SinrEstimate or TrialResult trace event.  Events are appended
     * in callback order, which is the simulation execution order, so the
     * offset reported by an estimate event reflects exactly the feedback
     * events that precede it in the log.
     */
    struct AdapterEvent
    {
        Time t;          //!< Time of the event
        bool isFeedback; //!< true for a TrialResult event, false for SinrEstimate
        uint8_t mcs;     //!< MCS of the fed-back transmission (feedback events only)
        bool ack;        //!< Feedback outcome (feedback events only)
        double offsetDb; //!< Traced OLLA offset in dB (estimate events only)
    };

    /// One SlPscchScheduling trace event (an announced transmission)
    struct PscchEvent
    {
        Time t;      //!< Time of the announcement
        uint8_t mcs; //!< MCS announced in SCI-1
    };

    /**
     * Build the two-node scenario from the configured knobs, run it to
     * m_simStop, and destroy the simulator.  The recorded observables
     * remain available for post-run checks.
     */
    void BuildAndRunScenario();

    /**
     * Count the PSCCH announcements with a time in [start, stop].
     *
     * @param start Window start
     * @param stop Window stop
     * @return the number of announcements in the window
     */
    uint32_t CountPscch(Time start, Time stop) const;

    /**
     * Check that every PSCCH announcement in [start, stop] carries an
     * MCS within [minMcs, maxMcs], and that the window is non-empty.
     *
     * @param start Window start
     * @param stop Window stop
     * @param minMcs Lowest acceptable MCS
     * @param maxMcs Highest acceptable MCS
     */
    void CheckMcsWindow(Time start, Time stop, uint8_t minMcs, uint8_t maxMcs);

    /**
     * Hook called after the scenario is built and before the simulator
     * runs, so that a subclass can schedule probes against the live
     * controller.  The default implementation does nothing.
     *
     * @param controller the MCS controller under test
     * @param mac the sender-side sidelink MAC
     */
    virtual void OnScenarioBuilt(Ptr<NrSlMcsController> controller [[maybe_unused]],
                                 Ptr<NrSlUeMac> mac [[maybe_unused]])
    {
    }

    // Scenario knobs, set by subclass constructors
    double m_initialDistance{400.0};          //!< Receiver distance at simulation start (m)
    Time m_stepTime;                          //!< When nonzero, the receiver moves at this time
    double m_stepDistance{0.0};               //!< Receiver distance after the position step (m)
    Time m_simStop{Seconds(10)};              //!< Simulation stop time
    Time m_trafficInterval{MilliSeconds(50)}; //!< Interval between application packets
    Time m_gapStart;                          //!< When nonzero, traffic pauses at this time
    Time m_gapStop;                           //!< When traffic pauses, it resumes at this time
    bool m_enableClamping{true};              //!< Value for the EnableClamping attribute
    double m_offsetDecayRate{0.0};            //!< Value for the OffsetDecayRate attribute
    Time m_stalenessTime{Seconds(10)};        //!< Value for the StalenessTime attribute

    // Recorded observables
    std::vector<AdapterEvent> m_adapterLog; //!< Merged SinrEstimate/TrialResult log
    std::vector<PscchEvent> m_pscch;        //!< Announced transmissions
    std::vector<Time> m_rxTimes;            //!< Packet arrival times at the sink

  private:
    /**
     * Trace sink for the controller's SinrEstimate trace.
     *
     * @param dstL2Id the destination L2 ID
     * @param unfilteredSinrDb the unfiltered channel SINR in dB
     * @param filteredSinrDb the filtered channel SINR in dB
     * @param sinrOffsetDb the OLLA offset in dB
     * @param sinrEstimateDb the combined SINR estimate in dB
     */
    void NotifySinrEstimate(uint32_t dstL2Id,
                            double unfilteredSinrDb,
                            double filteredSinrDb,
                            double sinrOffsetDb,
                            double sinrEstimateDb);

    /**
     * Trace sink for the controller's TrialResult trace.
     *
     * @param mcs the MCS used for the transmission
     * @param dstL2Id the destination L2 ID
     * @param success true if the transmission was received successfully
     */
    void NotifyTrialResult(uint8_t mcs, uint32_t dstL2Id, bool success);

    /**
     * Trace sink for the SlPscchScheduling trace on the sender MAC.
     *
     * @param params structure of values used in the PSCCH
     */
    void NotifyPscch(SlPscchUeMacStatParameters params);

    /**
     * Trace sink for the PacketSink Rx trace.
     *
     * @param packet the received packet
     * @param from the sender address
     */
    void NotifyRx(Ptr<const Packet> packet, const Address& from);

    /// Move the receiver to m_stepDistance meters from the sender
    void MoveReceiver();

    Ptr<ConstantPositionMobilityModel> m_receiverMobility; //!< Receiver mobility model
};

void
NrSlOllaSystemTestCase::NotifySinrEstimate([[maybe_unused]] uint32_t dstL2Id,
                                           [[maybe_unused]] double unfilteredSinrDb,
                                           [[maybe_unused]] double filteredSinrDb,
                                           double sinrOffsetDb,
                                           [[maybe_unused]] double sinrEstimateDb)
{
    m_adapterLog.push_back(AdapterEvent{Now(), false, 0, false, sinrOffsetDb});
}

void
NrSlOllaSystemTestCase::NotifyTrialResult(uint8_t mcs,
                                          [[maybe_unused]] uint32_t dstL2Id,
                                          bool success)
{
    m_adapterLog.push_back(AdapterEvent{Now(), true, mcs, success, 0.0});
}

void
NrSlOllaSystemTestCase::NotifyPscch(SlPscchUeMacStatParameters params)
{
    NS_LOG_DEBUG("PSCCH at " << Now().As(Time::S) << " MCS " << +params.mcs);
    m_pscch.push_back(PscchEvent{Now(), params.mcs});
}

void
NrSlOllaSystemTestCase::NotifyRx([[maybe_unused]] Ptr<const Packet> packet,
                                 [[maybe_unused]] const Address& from)
{
    m_rxTimes.push_back(Now());
}

void
NrSlOllaSystemTestCase::MoveReceiver()
{
    NS_LOG_INFO("Moving receiver to " << m_stepDistance << " m at " << Now().As(Time::S));
    m_receiverMobility->SetPosition(Vector(m_stepDistance, 0, 0));
}

uint32_t
NrSlOllaSystemTestCase::CountPscch(Time start, Time stop) const
{
    uint32_t count = 0;
    for (const auto& event : m_pscch)
    {
        if (event.t >= start && event.t <= stop)
        {
            count++;
        }
    }
    return count;
}

void
NrSlOllaSystemTestCase::CheckMcsWindow(Time start, Time stop, uint8_t minMcs, uint8_t maxMcs)
{
    uint32_t count = 0;
    for (const auto& event : m_pscch)
    {
        if (event.t < start || event.t > stop)
        {
            continue;
        }
        count++;
        NS_TEST_ASSERT_MSG_EQ((event.mcs >= minMcs && event.mcs <= maxMcs),
                              true,
                              "MCS " << +event.mcs << " at " << event.t.As(Time::S) << " outside ["
                                     << +minMcs << ", " << +maxMcs << "] in window ("
                                     << start.As(Time::S) << ", " << stop.As(Time::S) << ")");
    }
    NS_TEST_ASSERT_MSG_GT(count,
                          0U,
                          "No PSCCH announcements in window (" << start.As(Time::S) << ", "
                                                               << stop.As(Time::S) << ")");
}

void
NrSlOllaSystemTestCase::BuildAndRunScenario()
{
    NS_LOG_FUNCTION(this);

    // Set every controller default this suite touches, so that cases are
    // independent of each other's Config::SetDefault calls.  The
    // predictor error model must match the channel error model; the
    // helper configures only the channel side.
    Config::SetDefault("ns3::NrSlOllaMcsController::ErrorModel",
                       PointerValue(CreateObject<NrSlStaticErrorModel>()));
    Config::SetDefault("ns3::NrSlOllaMcsController::EnableClamping",
                       BooleanValue(m_enableClamping));
    Config::SetDefault("ns3::NrSlOllaMcsController::OffsetDecayRate",
                       DoubleValue(m_offsetDecayRate));
    Config::SetDefault("ns3::NrSlOllaMcsController::StalenessTime", TimeValue(m_stalenessTime));

    // Traffic parameters; packet size below the RLC segmentation
    // threshold (see the ideal-controller suite)
    uint32_t packetSize = 50;
    Time trafficStartTime(Seconds(2));

    // NR parameters
    uint16_t numerologyBwpSl(0);
    double centralFrequencyBandSl(793e6); // band n14 (793 MHz)
    double bandwidthBandSl(10e6);         // Units of Hz
    double txPower(23);                   // Units of dBm

    // Create channel before nodes; same LogDistance exponent-4
    // representation of the WINNER+ B1 model as the ideal-controller suite
    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto lossModel = CreateObject<LogDistancePropagationLossModel>();
    double referenceLoss =
        7.56 - 2 * 17.3 * std::log10(1.5) + 2.7 * std::log10(centralFrequencyBandSl / 1e9);
    lossModel->SetAttribute("Exponent", DoubleValue(4));
    lossModel->SetAttribute("ReferenceLoss", DoubleValue(referenceLoss));
    channel->AddPropagationLossModel(lossModel);

    NodeContainer nodes;
    auto senderNode = CreateObject<Node>();
    auto senderMobility = CreateObject<ConstantPositionMobilityModel>();
    senderMobility->SetPosition(Vector(0, 0, 0));
    senderNode->AggregateObject(senderMobility);
    nodes.Add(senderNode);
    auto receiverNode = CreateObject<Node>();
    m_receiverMobility = CreateObject<ConstantPositionMobilityModel>();
    m_receiverMobility->SetPosition(Vector(m_initialDistance, 0, 0));
    receiverNode->AggregateObject(m_receiverMobility);
    nodes.Add(receiverNode);

    auto nrHelper = CreateObject<NrSlHelper>();
    nrHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    nrHelper->SetPc5PhyAttribute("TxPower", DoubleValue(txPower));
    nrHelper->SetPc5MacAttribute("EnableSensing", BooleanValue(true));
    nrHelper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    nrHelper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(0));
    nrHelper->SetSlMcsControllerTypeId(NrSlOllaMcsController::GetTypeId());
    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("Numerology", UintegerValue(numerologyBwpSl));
    slPreconfig->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
    // One transmission per TB: each TB produces exactly one feedback event
    slPreconfig->SetAttribute("MaxTxTransNumPssch", UintegerValue(1));
    // PSFCH-configured pool so that HARQ feedback (the OLLA offset input)
    // is available
    slPreconfig->SetAttribute("PsfchPeriod", UintegerValue(4));
    auto netDevices = nrHelper->InstallPc5UeDevice(nodes,
                                                   channel,
                                                   centralFrequencyBandSl,
                                                   bandwidthBandSl,
                                                   slPreconfig);

    InternetStackHelper internet;
    internet.Install(nodes);
    int64_t streamsUsed [[maybe_unused]] = internet.AssignStreams(nodes, 1000);
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ipIfaces = addrHelper.Assign(netDevices);

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = true;
    slInfo.m_pdb = MilliSeconds(20);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;
    slInfo.m_rri = MilliSeconds(20);
    uint16_t port = 8000;
    Ipv4Address destination = ipIfaces.GetAddress(1);
    auto txRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, port, slInfo);
    auto rxRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, port, slInfo);
    nrHelper->ActivateNrSlBearer(trafficStartTime, NetDeviceContainer(netDevices.Get(0)), txRule);
    nrHelper->ActivateNrSlBearer(trafficStartTime, NetDeviceContainer(netDevices.Get(1)), rxRule);

    // Constant-rate traffic to the end of the run; when a gap is
    // configured, a second application resumes the flow after the pause
    Address remoteAddress = InetSocketAddress(destination, port);
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(false));
    DataRate dataRate{static_cast<uint64_t>(packetSize * 8 / m_trafficInterval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, packetSize);
    ApplicationContainer clientApps = sidelinkClient.Install(senderNode);
    clientApps.Start(trafficStartTime);
    if (m_gapStart.IsStrictlyPositive())
    {
        clientApps.Stop(m_gapStart);
        ApplicationContainer resumeApps = sidelinkClient.Install(senderNode);
        resumeApps.Start(m_gapStop);
        resumeApps.Stop(m_simStop);
    }
    else
    {
        clientApps.Stop(m_simStop);
    }
    Address localAddress = InetSocketAddress(Ipv4Address::GetAny(), port);
    PacketSinkHelper sidelinkSink("ns3::UdpSocketFactory", localAddress);
    sidelinkSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(false));
    ApplicationContainer serverApps = sidelinkSink.Install(receiverNode);
    serverApps.Start(trafficStartTime);
    serverApps.Get(0)->TraceConnectWithoutContext(
        "Rx",
        MakeCallback(&NrSlOllaSystemTestCase::NotifyRx, this));

    // Connect the sender-side traces: PSCCH announcements on the MAC,
    // SinrEstimate and TrialResult on the MCS controller
    NrSlTraceHelper traceHelper;
    auto mac = traceHelper.GetNrSlUeMac(nodes.Get(0), centralFrequencyBandSl);
    mac->TraceConnectWithoutContext("SlPscchScheduling",
                                    MakeCallback(&NrSlOllaSystemTestCase::NotifyPscch, this));
    Ptr<NrSlMcsController> controller = NrSlHelper::GetSlMcsController(netDevices.Get(0));
    controller->TraceConnectWithoutContext(
        "SinrEstimate",
        MakeCallback(&NrSlOllaSystemTestCase::NotifySinrEstimate, this));
    controller->TraceConnectWithoutContext(
        "TrialResult",
        MakeCallback(&NrSlOllaSystemTestCase::NotifyTrialResult, this));

    if (m_stepTime.IsStrictlyPositive())
    {
        Simulator::Schedule(m_stepTime, &NrSlOllaSystemTestCase::MoveReceiver, this);
    }

    OnScenarioBuilt(controller, mac);

    streamsUsed = nrHelper->AssignStreams(netDevices, 2000);
    streamsUsed += ApplicationHelper::AssignStreamsToAllApps(nodes, 3000);

    Simulator::Stop(m_simStop);
    Simulator::Run();
    Simulator::Destroy();
}

/**
 * @ingroup tests
 *
 * Checks the OLLA offset adapter end to end by replaying the recorded
 * HARQ feedback sequence through the documented adapter rules and
 * requiring the offset reported by every SinrEstimate trace event to
 * match the replayed value exactly:
 *
 * - an ACK moves the offset up by the derived ack step
 *   PenaltyStep * TargetBler / (1 - TargetBler);
 * - a NACK or TIMEOUT moves it down by PenaltyStep;
 * - with EnableClamping, an ACK at MCS 28 with a non-negative offset and
 *   a NACK at MCS 0 with a non-positive offset leave the offset
 *   unchanged;
 * - the offset is clamped to [MinSinrDelta, MaxSinrDelta] after every
 *   accepted step.
 *
 * OffsetDecayRate is set to 0 so that feedback is the only offset input.
 * Three configurations are registered: 800 m (mixed ACK/NACK feedback
 * around the MCS 19 boundary), 400 m with clamping (ACK-only feedback at
 * MCS 28, so the offset freezes once MCS 28 is selected), and 400 m
 * without clamping (the offset grows on every ACK up to MaxSinrDelta).
 */
class NrSlOllaOffsetAdapterTestCase : public NrSlOllaSystemTestCase
{
  public:
    /**
     * @brief Create NrSlOllaOffsetAdapterTestCase
     * @param name Name of the test
     * @param distance Receiver distance in meters
     * @param enableClamping Value for the EnableClamping attribute
     * @param expectNacks true if the scenario should produce NACK feedback
     * @param expectOffsetGrowth true if the final offset should exceed 5 dB
     *        (the unclamped ACK-only configuration)
     */
    NrSlOllaOffsetAdapterTestCase(const std::string& name,
                                  double distance,
                                  bool enableClamping,
                                  bool expectNacks,
                                  bool expectOffsetGrowth)
        : NrSlOllaSystemTestCase(name),
          m_expectNacks(expectNacks),
          m_expectOffsetGrowth(expectOffsetGrowth)
    {
        m_initialDistance = distance;
        m_enableClamping = enableClamping;
        m_offsetDecayRate = 0.0;
        m_simStop = Seconds(10);
    }

  private:
    void DoRun() override;

    bool m_expectNacks;        //!< Whether the scenario should produce NACKs
    bool m_expectOffsetGrowth; //!< Whether the final offset should exceed 5 dB
};

void
NrSlOllaOffsetAdapterTestCase::DoRun()
{
    BuildAndRunScenario();

    // Default attribute values of the controller under test
    constexpr double TARGET_BLER = 0.1;
    constexpr double PENALTY_STEP = 1.0;
    constexpr double MIN_SINR_DELTA = -15.0;
    constexpr double MAX_SINR_DELTA = 15.0;
    constexpr double TOLERANCE = 1e-9;
    const double ackStep = TARGET_BLER / (1.0 - TARGET_BLER) * PENALTY_STEP;

    double expected = 0.0;
    double lastObserved = 0.0;
    uint32_t ackCount = 0;
    uint32_t nackCount = 0;
    uint32_t estimateCount = 0;
    for (const auto& event : m_adapterLog)
    {
        if (!event.isFeedback)
        {
            estimateCount++;
            lastObserved = event.offsetDb;
            NS_TEST_ASSERT_MSG_EQ_TOL(event.offsetDb,
                                      expected,
                                      TOLERANCE,
                                      "Offset at " << event.t.As(Time::S)
                                                   << " does not match the replayed value");
            continue;
        }
        if (event.ack)
        {
            ackCount++;
            if (m_enableClamping && event.mcs >= 28 && expected >= 0.0)
            {
                continue;
            }
            expected += ackStep;
        }
        else
        {
            nackCount++;
            if (m_enableClamping && event.mcs == 0 && expected <= 0.0)
            {
                continue;
            }
            expected -= PENALTY_STEP;
        }
        expected = std::clamp(expected, MIN_SINR_DELTA, MAX_SINR_DELTA);
    }

    NS_LOG_INFO("Adapter log: " << estimateCount << " estimates, " << ackCount << " ACKs, "
                                << nackCount << " NACKs, final offset " << lastObserved << " dB");
    NS_TEST_ASSERT_MSG_GT(estimateCount, 0U, "No SinrEstimate trace events were recorded");
    NS_TEST_ASSERT_MSG_GT(ackCount, 0U, "No ACK feedback was recorded");
    if (m_expectNacks)
    {
        NS_TEST_ASSERT_MSG_GT(nackCount, 0U, "Expected NACK feedback in this configuration");
    }
    else
    {
        NS_TEST_EXPECT_MSG_EQ(nackCount, 0U, "Expected ACK-only feedback in this configuration");
    }
    if (m_expectOffsetGrowth)
    {
        NS_TEST_EXPECT_MSG_GT(lastObserved, 5.0, "Expected the unclamped offset to grow past 5 dB");
    }
    else if (m_enableClamping && !m_expectNacks)
    {
        // ACK-only with clamping: only the initial no-history MCS 0
        // transmissions move the offset before MCS 28 takes over
        NS_TEST_EXPECT_MSG_LT(lastObserved, 1.0, "Expected the clamped offset to freeze near zero");
    }
    NS_TEST_ASSERT_MSG_GT(m_rxTimes.size(), 0U, "No data was delivered");
}

/**
 * @ingroup tests
 *
 * Checks closed-loop convergence at a fixed distance.  At 800 m the
 * one-subchannel SINR (12.1 dB) sits near the MCS 19 feasibility
 * boundary, so the offset oscillates around its equilibrium where OLLA
 * theory puts the NACK fraction at
 * ackStep / (ackStep + PenaltyStep) = TargetBler.  After a warmup
 * period the measured feedback error rate must lie near the 0.1 target
 * and the announced MCS must stay within a small band.
 */
class NrSlOllaClosedLoopConvergenceTestCase : public NrSlOllaSystemTestCase
{
  public:
    /**
     * @brief Create NrSlOllaClosedLoopConvergenceTestCase
     * @param name Name of the test
     */
    NrSlOllaClosedLoopConvergenceTestCase(const std::string& name)
        : NrSlOllaSystemTestCase(name)
    {
        m_initialDistance = 800;
        m_offsetDecayRate = 2.0; // default configuration; no starvation here
        m_simStop = Seconds(12);
    }

  private:
    void DoRun() override;
};

void
NrSlOllaClosedLoopConvergenceTestCase::DoRun()
{
    BuildAndRunScenario();

    // Post-warmup observation window
    const Time windowStart = Seconds(6);
    const Time windowStop = Seconds(12);

    uint32_t ackCount = 0;
    uint32_t nackCount = 0;
    for (const auto& event : m_adapterLog)
    {
        if (!event.isFeedback || event.t < windowStart || event.t > windowStop)
        {
            continue;
        }
        if (event.ack)
        {
            ackCount++;
        }
        else
        {
            nackCount++;
        }
    }
    uint32_t total = ackCount + nackCount;
    NS_TEST_ASSERT_MSG_GT(total, 50U, "Too few feedback events in the observation window");
    double errorRate = static_cast<double>(nackCount) / total;
    NS_LOG_INFO("Observed error rate " << errorRate << " over " << total << " trials");
    // The equilibrium error rate is TargetBler = 0.1; the bounds allow
    // for the finite sample size of the window
    NS_TEST_EXPECT_MSG_GT(errorRate, 0.04, "Error rate below the convergence band");
    NS_TEST_EXPECT_MSG_LT(errorRate, 0.18, "Error rate above the convergence band");

    // The announced MCS must have stabilized around the MCS 19 boundary
    CheckMcsWindow(windowStart, windowStop, 15, 21);
    NS_TEST_ASSERT_MSG_GT(m_rxTimes.size(), 0U, "No data was delivered");
}

/**
 * @ingroup tests
 *
 * Checks that the selected MCS follows a position-step fade downward
 * within a bounded window.  The receiver starts at 400 m (MCS 28) and
 * moves to 1000 m (one-subchannel SINR 8.25 dB, near the MCS 14
 * boundary) at 5 s.  The channel estimate tracks the drop within a few
 * hundred milliseconds (filter window of 5 samples at the 50 ms traffic
 * cadence, plus the 100 ms CQI gate), during which the interim NACK
 * burst drives the offset a few dB negative; the offset then recovers
 * through ACK feedback and the selection settles in a band around the
 * boundary.
 */
class NrSlOllaFadeResponseTestCase : public NrSlOllaSystemTestCase
{
  public:
    /**
     * @brief Create NrSlOllaFadeResponseTestCase
     * @param name Name of the test
     */
    NrSlOllaFadeResponseTestCase(const std::string& name)
        : NrSlOllaSystemTestCase(name)
    {
        m_initialDistance = 400;
        m_stepTime = Seconds(5);
        m_stepDistance = 1000;
        m_offsetDecayRate = 2.0; // default configuration
        m_simStop = Seconds(10);
    }

  private:
    void DoRun() override;
};

void
NrSlOllaFadeResponseTestCase::DoRun()
{
    BuildAndRunScenario();

    // Before the step: MCS 28 once history is established
    CheckMcsWindow(Seconds(3.5), Seconds(5), 28, 28);
    // After the step and the estimate catch-down: the selection must
    // have come down from 28 and stay down
    CheckMcsWindow(Seconds(5.5), Seconds(10), 0, 20);
    // Late window: settled in a band around the MCS 14 boundary (the
    // equilibrium oscillates across the boundary by design)
    CheckMcsWindow(Seconds(9), Seconds(10), 11, 16);
    // The flow must still be delivering data at the lower MCS
    bool lateDelivery = false;
    for (const auto& t : m_rxTimes)
    {
        if (t >= Seconds(9))
        {
            lateDelivery = true;
            break;
        }
    }
    NS_TEST_EXPECT_MSG_EQ(lateDelivery, true, "No data was delivered after the fade");
}

/**
 * @ingroup tests
 *
 * Checks offset starvation and recovery end to end.  The receiver
 * starts at 400 m and moves at 5 s to 1910 m, where the one-subchannel
 * SINR (about -3 dB) still supports MCS 0 with a zero offset.  During
 * the estimate catch-down the interim NACK/TIMEOUT burst leaves the
 * offset several dB negative, deep enough that no MCS at any width
 * meets the target: the controller returns empty selections, the
 * scheduler skips every slot, and with no transmissions there is no
 * feedback to move the offset again.
 *
 * With OffsetDecayRate = 0 the destination must stay starved for the
 * rest of the run (this demonstrates the deadlock and guards the
 * attribute's disable semantics).  With the default rate of 2 dB/s the
 * offset decays toward zero after OffsetRecoveryDelay and transmissions
 * must resume and be sustained; this exercises the empty-selection
 * streak set/clear logic and the DoConfirmGrantMcs interplay that the
 * DecayedOffset() unit test cannot reach.
 */
class NrSlOllaStarvationRecoveryTestCase : public NrSlOllaSystemTestCase
{
  public:
    /**
     * @brief Create NrSlOllaStarvationRecoveryTestCase
     * @param name Name of the test
     * @param offsetDecayRate Value for the OffsetDecayRate attribute
     */
    NrSlOllaStarvationRecoveryTestCase(const std::string& name, double offsetDecayRate)
        : NrSlOllaSystemTestCase(name)
    {
        m_initialDistance = 400;
        m_stepTime = Seconds(5);
        m_stepDistance = 1910;
        m_offsetDecayRate = offsetDecayRate;
        m_simStop = (offsetDecayRate == 0.0) ? Seconds(12) : Seconds(14);
    }

  private:
    void DoRun() override;
};

void
NrSlOllaStarvationRecoveryTestCase::DoRun()
{
    BuildAndRunScenario();

    // The offset must have been driven several dB negative by the
    // post-step NACK/TIMEOUT burst
    double minOffset = 0.0;
    for (const auto& event : m_adapterLog)
    {
        if (!event.isFeedback)
        {
            minOffset = std::min(minOffset, event.offsetDb);
        }
    }
    NS_LOG_INFO("Minimum observed offset " << minOffset << " dB");
    NS_TEST_ASSERT_MSG_LT(minOffset, -3.0, "Offset was not driven deep enough to starve");

    // In both variants the wedge must have formed shortly after the step:
    // no announced transmissions in a window inside the starved period
    NS_TEST_EXPECT_MSG_EQ(CountPscch(Seconds(6), Seconds(6.8)),
                          0U,
                          "Expected no transmissions while starved");

    if (m_offsetDecayRate == 0.0)
    {
        // Recovery disabled: starved for the rest of the run
        NS_TEST_EXPECT_MSG_EQ(CountPscch(Seconds(7), m_simStop),
                              0U,
                              "Expected the destination to stay starved with OffsetDecayRate 0");
        // The scheduler keeps querying (pending data), so the offset is
        // still being traced, and without feedback or decay it is frozen
        double firstLate = 0.0;
        bool haveLate = false;
        for (const auto& event : m_adapterLog)
        {
            if (event.isFeedback || event.t < Seconds(8))
            {
                continue;
            }
            if (!haveLate)
            {
                firstLate = event.offsetDb;
                haveLate = true;
                continue;
            }
            NS_TEST_ASSERT_MSG_EQ_TOL(event.offsetDb,
                                      firstLate,
                                      1e-9,
                                      "Offset moved after " << event.t.As(Time::S)
                                                            << " with recovery disabled");
        }
        NS_TEST_ASSERT_MSG_EQ(haveLate,
                              true,
                              "Expected the scheduler to keep querying the starved destination");
    }
    else
    {
        // Recovery enabled: transmissions must resume once the decayed
        // offset restores feasibility (bounded by OffsetRecoveryDelay
        // plus the offset gap over the decay rate), and be sustained
        NS_TEST_ASSERT_MSG_GT(CountPscch(Seconds(10), m_simStop),
                              20U,
                              "Expected sustained transmissions after offset recovery");
        // The recovered link must deliver data end to end
        bool lateDelivery = false;
        for (const auto& t : m_rxTimes)
        {
            if (t >= Seconds(10))
            {
                lateDelivery = true;
                break;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(lateDelivery, true, "No data was delivered after recovery");
    }
}

/**
 * @ingroup tests
 *
 * Checks the StalenessTime reversion after a traffic silence.  Traffic
 * runs from 2 s to 4 s at a fixed 800 m, long enough for the controller
 * to select a high MCS from the measured channel, then pauses for
 * longer than StalenessTime and resumes at 15 s.  No SINR samples
 * arrive during the silence (the controller's samples come from the
 * peer's reception of this node's own transmissions), so at resumption
 * the channel estimate is stale and the first announced transmission
 * must carry MCS 0, the no-history behavior.  That transmission
 * produces a fresh sample, and the selection must return to the band
 * around the 800 m feasibility boundary for the rest of the run.
 */
class NrSlOllaStaleEstimateTestCase : public NrSlOllaSystemTestCase
{
  public:
    /**
     * @brief Create NrSlOllaStaleEstimateTestCase
     * @param name Name of the test
     */
    NrSlOllaStaleEstimateTestCase(const std::string& name)
        : NrSlOllaSystemTestCase(name)
    {
        m_initialDistance = 800;
        m_gapStart = Seconds(4);
        m_gapStop = Seconds(15);
        m_offsetDecayRate = 2.0; // default configuration
        m_simStop = Seconds(18);
    }

  private:
    void DoRun() override;
};

void
NrSlOllaStaleEstimateTestCase::DoRun()
{
    BuildAndRunScenario();

    // Before the gap: selections settle in a band around the MCS 19
    // feasibility boundary
    CheckMcsWindow(Seconds(3), Seconds(4), 13, 23);

    // No pending data during the silence, so no transmissions
    NS_TEST_EXPECT_MSG_EQ(CountPscch(Seconds(4.5), Seconds(14.9)),
                          0U,
                          "Expected no transmissions during the traffic gap");

    // The first announcement after the gap must revert to MCS 0
    bool foundFirst = false;
    for (const auto& event : m_pscch)
    {
        if (event.t < m_gapStop)
        {
            continue;
        }
        foundFirst = true;
        NS_TEST_ASSERT_MSG_EQ(+event.mcs,
                              0,
                              "First post-gap announcement at " << event.t.As(Time::S)
                                                                << " did not revert to MCS 0");
        break;
    }
    NS_TEST_ASSERT_MSG_EQ(foundFirst, true, "No announcements after the traffic gap");

    // The MCS 0 transmission refreshes the estimate, so the selection
    // must recover to the boundary band
    CheckMcsWindow(Seconds(16), m_simStop, 13, 23);

    // The recovered link must deliver data end to end
    bool lateDelivery = false;
    for (const auto& t : m_rxTimes)
    {
        if (t >= Seconds(16))
        {
            lateDelivery = true;
            break;
        }
    }
    NS_TEST_EXPECT_MSG_EQ(lateDelivery, true, "No data was delivered after the gap");
}

/**
 * @brief Test of NrSlOllaMcsController::GetMinSubchannels()
 *
 * Probes the minimum-width query near the end of a static 400 m run
 * (a high-MCS, ACK-only operating point): the minimum width for a
 * 50-byte TB is 1, an oversized TB and a destination with no SINR
 * history have no feasible width, and the query is side-effect free —
 * repeated queries return the same value and leave the
 * ConfirmGrantMcs() selection unchanged.
 */
class NrSlOllaMinSubchannelsTestCase : public NrSlOllaSystemTestCase
{
  public:
    /**
     * @brief Create NrSlOllaMinSubchannelsTestCase
     * @param name Name of the test
     */
    NrSlOllaMinSubchannelsTestCase(const std::string& name)
        : NrSlOllaSystemTestCase(name)
    {
        m_initialDistance = 400.0;
    }

  private:
    void DoRun() override
    {
        BuildAndRunScenario();
    }

    void OnScenarioBuilt(Ptr<NrSlMcsController> controller, Ptr<NrSlUeMac> mac) override
    {
        // Probe near the end of the run, after the controller has SINR
        // history and HARQ feedback from the traffic
        Simulator::Schedule(m_simStop - MilliSeconds(100),
                            &NrSlOllaMinSubchannelsTestCase::Probe,
                            this,
                            controller,
                            mac);
    }

    /**
     * Run the GetMinSubchannels() checks against the live controller.
     *
     * @param controller the MCS controller under test
     * @param mac the sender-side sidelink MAC
     */
    void Probe(Ptr<NrSlMcsController> controller, Ptr<NrSlUeMac> mac)
    {
        NS_TEST_ASSERT_MSG_EQ(controller->HasGetMinSubchannels(),
                              true,
                              "NrSlOllaMcsController must implement GetMinSubchannels()");
        uint32_t numRbs = mac->GetNrSlSubChSize();
        auto before = controller->ConfirmGrantMcs(2, SidelinkInfo::CastType::Unicast, numRbs, 1);
        NS_TEST_ASSERT_MSG_EQ(before.mcs.has_value(),
                              true,
                              "Expected an MCS selection at this operating point");

        auto first = controller->GetMinSubchannels(2, 50);
        NS_TEST_ASSERT_MSG_EQ(first.has_value(), true, "Expected a feasible width for 50 B");
        NS_TEST_ASSERT_MSG_EQ(first.value(), 1, "Expected minimum width 1 for 50 B");
        auto second = controller->GetMinSubchannels(2, 50);
        NS_TEST_ASSERT_MSG_EQ(second.has_value(), true, "Expected a repeatable query");
        NS_TEST_ASSERT_MSG_EQ(second.value(),
                              first.value(),
                              "Repeated queries must return the same width");

        auto oversized = controller->GetMinSubchannels(2, 100000);
        NS_TEST_ASSERT_MSG_EQ(oversized.has_value(),
                              false,
                              "No width must qualify for an oversized TB");
        auto unknown = controller->GetMinSubchannels(99, 50);
        NS_TEST_ASSERT_MSG_EQ(unknown.has_value(),
                              false,
                              "A destination with no SINR history must have no feasible width");

        auto after = controller->ConfirmGrantMcs(2, SidelinkInfo::CastType::Unicast, numRbs, 1);
        NS_TEST_ASSERT_MSG_EQ(after.mcs.has_value(),
                              true,
                              "Expected an MCS selection after the queries");
        NS_TEST_ASSERT_MSG_EQ(+after.mcs.value(),
                              +before.mcs.value(),
                              "GetMinSubchannels() must not change the controller state");

        controller->Flush(2);
        auto flushed = controller->GetMinSubchannels(2, 50);
        NS_TEST_ASSERT_MSG_EQ(flushed.has_value(),
                              false,
                              "A flushed destination must have no feasible width");
    }
};

/**
 * @brief Test suite for the OLLA MCS controller
 */
class NrSlOllaMcsControllerTestSuite : public TestSuite
{
  public:
    NrSlOllaMcsControllerTestSuite()
        : TestSuite("nr-sl-olla-mcs-controller", Type::UNIT)
    {
        AddTestCase(new NrSlOllaDecayedOffsetTestCase(), Duration::QUICK);
        AddTestCase(new NrSlOllaOffsetAdapterTestCase(
                        "Check offset adapter steps against replayed feedback at 800 m",
                        800,
                        true,
                        true,
                        false),
                    Duration::QUICK);
        AddTestCase(new NrSlOllaOffsetAdapterTestCase(
                        "Check offset clamping at the MCS 28 boundary at 400 m",
                        400,
                        true,
                        false,
                        false),
                    Duration::QUICK);
        AddTestCase(
            new NrSlOllaOffsetAdapterTestCase("Check offset growth without clamping at 400 m",
                                              400,
                                              false,
                                              false,
                                              true),
            Duration::QUICK);
        AddTestCase(new NrSlOllaClosedLoopConvergenceTestCase(
                        "Check closed-loop convergence near TargetBler at 800 m"),
                    Duration::QUICK);
        AddTestCase(
            new NrSlOllaFadeResponseTestCase("Check MCS follows a position-step fade downward"),
            Duration::QUICK);
        AddTestCase(new NrSlOllaStarvationRecoveryTestCase(
                        "Check starvation persists with OffsetDecayRate 0",
                        0.0),
                    Duration::QUICK);
        AddTestCase(new NrSlOllaStarvationRecoveryTestCase(
                        "Check starvation recovery at the default decay rate",
                        2.0),
                    Duration::QUICK);
        AddTestCase(new NrSlOllaStaleEstimateTestCase(
                        "Check stale-estimate reversion to MCS 0 after a traffic gap"),
                    Duration::QUICK);
        AddTestCase(new NrSlOllaMinSubchannelsTestCase(
                        "Check GetMinSubchannels() width, nullopt, and side-effect freedom"),
                    Duration::QUICK);
    }
};

static NrSlOllaMcsControllerTestSuite g_nrSlOllaMcsControllerTestSuite; //!< Test suite instance
