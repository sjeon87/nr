// Copyright (c) 2026 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

/**
 * @ingroup test
 * @file nr-test-ue-carrier-order.cc
 *
 * @brief Test suite `nr-ue-carrier-order`: a UE with one carrier per frequency (2.8 and
 * 3.5 GHz, in this order) served by single-carrier TDD cells on its second carrier, whose
 * index at the UE (1) differs from its index at the gNB (0). The UE must attach to such a
 * cell, be handed over from it (to a cell of the same frequency and to one of the other
 * frequency, both triggered by its measurement reports), and find it again in a cell search
 * after a radio link failure, each time with its primary downlink and uplink on the carrier
 * of the serving cell.
 */

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/nr-module.h"
#include "ns3/packet-sink-helper.h"
#include "ns3/packet-sink.h"
#include "ns3/point-to-point-module.h"
#include "ns3/udp-client-server-helper.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrUeCarrierOrderTest");

/**
 * @ingroup nr-test
 *
 * @brief Scenario shared by the test cases: two gNBs, each on one of two frequencies, and one UE
 * with a carrier on each frequency and a downlink UDP flow.
 */
class NrUeCarrierOrderTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     *
     * @param name the test case name
     * @param useIdealRrc whether to use the ideal RRC protocol
     */
    NrUeCarrierOrderTestCase(const std::string& name, bool useIdealRrc);

  protected:
    /**
     * Build the scenario. The UE carriers are 0 (2.8 GHz) and 1 (3.5 GHz).
     *
     * @param gnbCarriers the UE carrier index of the frequency of each of the two gNBs
     * @param handoverAlgorithm the TypeId name of the handover algorithm
     * @param attachIndex the index of the gNB the UE attaches to
     * @param uePosition the initial x coordinate of the UE (the first gNB is at 0)
     * @param ueSpeed the speed of the UE along the x axis, in m/s
     * @param gnbDistance the x coordinate of the second gNB, in m
     */
    void CreateScenario(const std::array<uint8_t, 2>& gnbCarriers,
                        const std::string& handoverAlgorithm,
                        uint32_t attachIndex,
                        double uePosition,
                        double ueSpeed,
                        double gnbDistance = 1000);

    /**
     * Run the simulation and restore the global state.
     *
     * @param stopTime the simulation stop time
     */
    void RunScenario(Time stopTime);

    /**
     * Check that the UE is connected to a gNB, with its primary downlink and uplink on its
     * carrier of the frequency of that gNB.
     *
     * @param gnbIndex the index of the gNB expected to serve the UE
     */
    void CheckConnected(uint32_t gnbIndex);

    /**
     * Check that downlink data reached the UE since the previous call (or the start).
     */
    void CheckDataFlowing();

    /**
     * Record a successful handover (trace sink of NrGnbRrc::HandoverEndOk).
     *
     * @param context the trace context
     * @param imsi the IMSI of the UE
     * @param cellId the target cell
     * @param rnti the RNTI of the UE in the target cell
     */
    void HandoverEndOk(std::string context, uint64_t imsi, uint16_t cellId, uint16_t rnti);

    bool m_useIdealRrc;                   ///< whether to use the ideal RRC protocol
    Ptr<NrHelper> m_nrHelper;             ///< the NR helper
    NodeContainer m_gnbNodes;             ///< the gNB nodes
    NetDeviceContainer m_gnbDevices;      ///< the gNB devices
    Ptr<NrUeNetDevice> m_ueDevice;        ///< the UE device
    std::array<uint8_t, 2> m_gnbCarriers; ///< the UE carrier index of each gNB
    Ptr<PacketSink> m_dlSink;             ///< the downlink sink of the UE
    uint64_t m_lastRx{0};                 ///< downlink bytes at the last CheckDataFlowing()
    uint32_t m_handoverEndOk{0};          ///< number of successful handovers
    uint16_t m_handoverTargetCell{0};     ///< target cell of the last handover
    uint32_t m_previousSeed{1};           ///< RNG seed to restore
    uint64_t m_previousRun{1};            ///< RNG run to restore
};

NrUeCarrierOrderTestCase::NrUeCarrierOrderTestCase(const std::string& name, bool useIdealRrc)
    : TestCase(name + (useIdealRrc ? ", ideal RRC" : ", real RRC")),
      m_useIdealRrc(useIdealRrc)
{
}

void
NrUeCarrierOrderTestCase::CreateScenario(const std::array<uint8_t, 2>& gnbCarriers,
                                         const std::string& handoverAlgorithm,
                                         uint32_t attachIndex,
                                         double uePosition,
                                         double ueSpeed,
                                         double gnbDistance)
{
    m_gnbCarriers = gnbCarriers;
    m_previousSeed = RngSeedManager::GetSeed();
    m_previousRun = RngSeedManager::GetRun();
    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);

    Config::SetDefault("ns3::NrGnbPhy::TxPower", DoubleValue(40));
    Config::SetDefault("ns3::NrUePhy::TxPower", DoubleValue(23));
    Config::SetDefault("ns3::NrUePhy::EnableUplinkPowerControl", BooleanValue(false));

    m_nrHelper = CreateObject<NrHelper>();
    Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
    m_nrHelper->SetEpcHelper(epcHelper);
    m_nrHelper->SetAttribute("UseIdealRrc", BooleanValue(m_useIdealRrc));
    m_nrHelper->SetHandoverAlgorithmType(handoverAlgorithm);
    if (handoverAlgorithm == "ns3::NrA3RsrpHandoverAlgorithm")
    {
        m_nrHelper->SetHandoverAlgorithmAttribute("Hysteresis", DoubleValue(1.5));
        m_nrHelper->SetHandoverAlgorithmAttribute("TimeToTrigger", TimeValue(MilliSeconds(64)));
    }

    m_gnbNodes.Create(2);
    NodeContainer ueNodes;
    ueNodes.Create(1);

    Ptr<ListPositionAllocator> gnbPositionAlloc = CreateObject<ListPositionAllocator>();
    gnbPositionAlloc->Add(Vector(0, 0, 0));
    gnbPositionAlloc->Add(Vector(gnbDistance, 0, 0));
    MobilityHelper gnbMobility;
    gnbMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    gnbMobility.SetPositionAllocator(gnbPositionAlloc);
    gnbMobility.Install(m_gnbNodes);

    MobilityHelper ueMobility;
    ueMobility.SetMobilityModel("ns3::ConstantVelocityMobilityModel");
    ueMobility.Install(ueNodes);
    ueNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(uePosition, 0, 0));
    ueNodes.Get(0)->GetObject<ConstantVelocityMobilityModel>()->SetVelocity(Vector(ueSpeed, 0, 0));

    m_nrHelper->SetUeAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());
    m_nrHelper->SetGnbAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());

    Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigurePropagationFactory(FriisPropagationLossModel::GetTypeId());

    CcBwpCreator ccBwpCreator;
    CcBwpCreator::SimpleOperationBandConf bandConf0(2.8e9, 20e6, static_cast<uint8_t>(1));
    OperationBandInfo band0 = ccBwpCreator.CreateOperationBandContiguousCc(bandConf0);
    channelHelper->AssignChannelsToBands({band0});
    CcBwpCreator::SimpleOperationBandConf bandConf1(3.5e9, 20e6, static_cast<uint8_t>(1));
    OperationBandInfo band1 = ccBwpCreator.CreateOperationBandContiguousCc(bandConf1);
    channelHelper->AssignChannelsToBands({band1});
    std::array<BandwidthPartInfoPtrVector, 2> bwps{CcBwpCreator::GetAllBwps({band0}),
                                                   CcBwpCreator::GetAllBwps({band1})};

    for (uint32_t i = 0; i < 2; ++i)
    {
        m_gnbDevices.Add(m_nrHelper->InstallGnbDevice(m_gnbNodes.Get(i), bwps[gnbCarriers[i]]));
    }
    // The UE carriers are in the order of the frequencies, whichever the
    // frequency of the cell it attaches to.
    NetDeviceContainer ueDevices =
        m_nrHelper->InstallUeDevice(ueNodes.Get(0), {bwps[0].front(), bwps[1].front()});
    m_ueDevice = ueDevices.Get(0)->GetObject<NrUeNetDevice>();
    m_nrHelper->AssignStreams({.gnbDevs = m_gnbDevices, .ueDevs = ueDevices});

    if (gnbCarriers[0] != gnbCarriers[1])
    {
        // Each gNB has its UEs measure the frequency of the other
        auto gnb0 = m_gnbDevices.Get(0)->GetObject<NrGnbNetDevice>();
        auto gnb1 = m_gnbDevices.Get(1)->GetObject<NrGnbNetDevice>();
        gnb0->GetRrc()->AddNeighbourMeasFrequency(gnb1->GetBwpArfcn(0), gnb1->GetBwpDlBandwidth(0));
        gnb1->GetRrc()->AddNeighbourMeasFrequency(gnb0->GetBwpArfcn(0), gnb0->GetBwpDlBandwidth(0));
    }

    NodeContainer remoteHostContainer;
    remoteHostContainer.Create(1);
    Ptr<Node> remoteHost = remoteHostContainer.Get(0);
    InternetStackHelper internet;
    internet.Install(remoteHostContainer);
    PointToPointHelper p2ph;
    p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
    p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
    NetDeviceContainer internetDevices = p2ph.Install(epcHelper->GetPgwNode(), remoteHost);
    Ipv4AddressHelper ipv4h;
    ipv4h.SetBase("1.0.0.0", "255.0.0.0");
    ipv4h.Assign(internetDevices);
    Ipv4StaticRoutingHelper ipv4RoutingHelper;
    ipv4RoutingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>())
        ->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);

    internet.Install(ueNodes);
    Ipv4InterfaceContainer ueIpIfaces = epcHelper->AssignUeIpv4Address(ueDevices);

    m_nrHelper->AttachToGnb(m_ueDevice, m_gnbDevices.Get(attachIndex));

    uint16_t dlPort = 10000;
    UdpClientHelper dlClientHelper(ueIpIfaces.GetAddress(0), dlPort);
    dlClientHelper.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
    dlClientHelper.SetAttribute("MaxPackets", UintegerValue(1000000));
    dlClientHelper.SetAttribute("PacketSize", UintegerValue(100));
    ApplicationContainer clientApps = dlClientHelper.Install(remoteHost);
    PacketSinkHelper dlPacketSinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), dlPort));
    ApplicationContainer sinkApps = dlPacketSinkHelper.Install(ueNodes.Get(0));
    m_dlSink = sinkApps.Get(0)->GetObject<PacketSink>();
    clientApps.Start(MilliSeconds(50));
    sinkApps.Start(MilliSeconds(40));

    m_nrHelper->AddX2Interface(m_gnbNodes);

    Config::Connect("/NodeList/*/DeviceList/*/$ns3::NrGnbNetDevice/NrGnbRrc/HandoverEndOk",
                    MakeCallback(&NrUeCarrierOrderTestCase::HandoverEndOk, this));
}

void
NrUeCarrierOrderTestCase::RunScenario(Time stopTime)
{
    Simulator::Stop(stopTime);
    Simulator::Run();
    Simulator::Destroy();

    m_nrHelper = nullptr;
    m_ueDevice = nullptr;
    m_dlSink = nullptr;
    m_gnbDevices = NetDeviceContainer();
    m_gnbNodes = NodeContainer();
    Config::Reset();
    RngSeedManager::SetSeed(m_previousSeed);
    RngSeedManager::SetRun(m_previousRun);
}

void
NrUeCarrierOrderTestCase::CheckConnected(uint32_t gnbIndex)
{
    Ptr<NrUeRrc> ueRrc = m_ueDevice->GetRrc();
    auto gnbDevice = m_gnbDevices.Get(gnbIndex)->GetObject<NrGnbNetDevice>();
    Ptr<NrGnbRrc> gnbRrc = gnbDevice->GetRrc();
    NS_TEST_ASSERT_MSG_EQ(ueRrc->GetState(),
                          NrUeRrc::CONNECTED_NORMALLY,
                          "UE not connected at " << Simulator::Now().As(Time::MS));
    NS_TEST_ASSERT_MSG_EQ(ueRrc->GetCellId(),
                          gnbDevice->GetCellId(),
                          "UE in an unexpected cell at " << Simulator::Now().As(Time::MS));
    NS_TEST_ASSERT_MSG_EQ(gnbRrc->HasUeManager(ueRrc->GetRnti()),
                          true,
                          "no UE context at gNB " << gnbIndex << " at "
                                                  << Simulator::Now().As(Time::MS));
    if (!gnbRrc->HasUeManager(ueRrc->GetRnti()))
    {
        return;
    }
    NS_TEST_ASSERT_MSG_EQ(gnbRrc->GetUeManager(ueRrc->GetRnti())->GetState(),
                          NrUeManager::CONNECTED_NORMALLY,
                          "UE context not connected normally at " << Simulator::Now().As(Time::MS));

    NS_TEST_ASSERT_MSG_EQ(m_ueDevice->GetArfcnBwpId(gnbDevice->GetBwpArfcn(0)),
                          m_gnbCarriers[gnbIndex],
                          "unexpected UE carrier for the frequency of gNB " << gnbIndex);
    NS_TEST_ASSERT_MSG_EQ(ueRrc->GetPrimaryDlIndex(),
                          m_gnbCarriers[gnbIndex],
                          "primary downlink not on the carrier of the serving cell at "
                              << Simulator::Now().As(Time::MS));
    NS_TEST_ASSERT_MSG_EQ(ueRrc->GetPrimaryUlIndex(),
                          m_gnbCarriers[gnbIndex],
                          "primary uplink not on the carrier of the serving cell at "
                              << Simulator::Now().As(Time::MS));
}

void
NrUeCarrierOrderTestCase::CheckDataFlowing()
{
    uint64_t rx = m_dlSink->GetTotalRx();
    // Half of what a flow of 100 bytes per 5 ms delivers in 100 ms
    NS_TEST_ASSERT_MSG_GT_OR_EQ(rx - m_lastRx,
                                1000,
                                "downlink data not flowing before "
                                    << Simulator::Now().As(Time::MS));
    m_lastRx = rx;
}

void
NrUeCarrierOrderTestCase::HandoverEndOk(std::string /* context */,
                                        uint64_t /* imsi */,
                                        uint16_t cellId,
                                        uint16_t /* rnti */)
{
    ++m_handoverEndOk;
    m_handoverTargetCell = cellId;
}

/**
 * @ingroup nr-test
 *
 * @brief Attach on the second UE carrier, then a handover triggered by measurement reports.
 *
 * The UE attaches to a cell on 3.5 GHz, its second carrier, and moves towards the other
 * cell, which is either on the same frequency (the reports that trigger the handover come
 * from measurements of the UE's second carrier only) or on 2.8 GHz, its first carrier.
 */
class NrUeSecondCarrierHandoverTestCase : public NrUeCarrierOrderTestCase
{
  public:
    /**
     * Constructor.
     *
     * @param useIdealRrc whether to use the ideal RRC protocol
     * @param interFrequency whether the target cell is on the other frequency
     */
    NrUeSecondCarrierHandoverTestCase(bool useIdealRrc, bool interFrequency);

  private:
    void DoRun() override;

    bool m_interFrequency; ///< whether the target cell is on the other frequency
};

NrUeSecondCarrierHandoverTestCase::NrUeSecondCarrierHandoverTestCase(bool useIdealRrc,
                                                                     bool interFrequency)
    : NrUeCarrierOrderTestCase(std::string("Attach on the second UE carrier and ") +
                                   (interFrequency ? "inter" : "intra") + "-frequency handover",
                               useIdealRrc),
      m_interFrequency(interFrequency)
{
}

void
NrUeSecondCarrierHandoverTestCase::DoRun()
{
    // From 100 m of the serving gNB to 100 m of the other, in 4 s
    CreateScenario({1, static_cast<uint8_t>(m_interFrequency ? 0 : 1)},
                   "ns3::NrA3RsrpHandoverAlgorithm",
                   0,
                   100,
                   200);

    Simulator::Schedule(MilliSeconds(300), [this]() {
        CheckConnected(0);
        CheckDataFlowing();
    });
    Simulator::Schedule(MilliSeconds(3900), [this]() { m_lastRx = m_dlSink->GetTotalRx(); });
    Simulator::Schedule(MilliSeconds(4000), [this]() {
        NS_TEST_ASSERT_MSG_GT_OR_EQ(m_handoverEndOk, 1, "no handover");
        NS_TEST_ASSERT_MSG_EQ(m_handoverTargetCell,
                              m_gnbDevices.Get(1)->GetObject<NrGnbNetDevice>()->GetCellId(),
                              "unexpected target cell of the last handover");
        CheckConnected(1);
        CheckDataFlowing();
    });

    RunScenario(MilliSeconds(4010));
}

/**
 * @ingroup nr-test
 *
 * @brief Cell searches after radio link failures, between cells on different UE carriers.
 *
 * The UE is attached to a cell on its second carrier, then moved next to the cell on its
 * first carrier and back, twice, with a radio link failure declared after each move (once the
 * measurements of the UE are those of its new position). After
 * each cell search it must connect to the cell next to it, with its random access (hence its
 * primary uplink) on the carrier of that cell.
 *
 * The cells are out of range of each other (500 km): which cell a UE selects when it detects
 * cells on several of its carriers is not what is tested here.
 */
class NrUeCellSearchAcrossCarriersTestCase : public NrUeCarrierOrderTestCase
{
  public:
    /**
     * Constructor.
     *
     * @param useIdealRrc whether to use the ideal RRC protocol
     */
    NrUeCellSearchAcrossCarriersTestCase(bool useIdealRrc);

  private:
    void DoRun() override;
};

NrUeCellSearchAcrossCarriersTestCase::NrUeCellSearchAcrossCarriersTestCase(bool useIdealRrc)
    : NrUeCarrierOrderTestCase("Cell search after a radio link failure, across UE carriers",
                               useIdealRrc)
{
}

void
NrUeCellSearchAcrossCarriersTestCase::DoRun()
{
    // gNB 0 on the first UE carrier, gNB 1 (the one attached to) on the second
    const double gnbDistance = 500e3;
    CreateScenario({0, 1}, "ns3::NrNoOpHandoverAlgorithm", 1, gnbDistance - 50, 0, gnbDistance);

    uint32_t servingIndex = 1;
    for (uint32_t period = 0; period < 5; ++period)
    {
        // At the end of each period of 1 s, the UE is connected to the gNB
        // next to it; it is then moved next to the other one, and 300 ms
        // later, with no measurement of its previous position left, its
        // radio link fails.
        Simulator::Schedule(MilliSeconds(900 + 1000 * period),
                            [this]() { m_lastRx = m_dlSink->GetTotalRx(); });
        Simulator::Schedule(MilliSeconds(1000 + 1000 * period), [=, this]() {
            CheckConnected(servingIndex);
            CheckDataFlowing();
            m_ueDevice->GetNode()->GetObject<MobilityModel>()->SetPosition(
                Vector(servingIndex == 1 ? 50 : gnbDistance - 50, 0, 0));
        });
        Simulator::Schedule(MilliSeconds(1300 + 1000 * period),
                            [this]() { m_ueDevice->GetRrc()->ForceRadioLinkFailure(); });
        servingIndex = 1 - servingIndex;
    }

    RunScenario(MilliSeconds(5010));
    NS_TEST_ASSERT_MSG_EQ(m_handoverEndOk, 0, "unexpected handover");
}

/**
 * @ingroup nr-test
 *
 * @brief Test suite of UEs served on a carrier other than their first one.
 */
class NrUeCarrierOrderTestSuite : public TestSuite
{
  public:
    NrUeCarrierOrderTestSuite();
};

NrUeCarrierOrderTestSuite::NrUeCarrierOrderTestSuite()
    : TestSuite("nr-ue-carrier-order", Type::SYSTEM)
{
    for (bool useIdealRrc : {true, false})
    {
        AddTestCase(new NrUeSecondCarrierHandoverTestCase(useIdealRrc, false), Duration::QUICK);
        AddTestCase(new NrUeSecondCarrierHandoverTestCase(useIdealRrc, true), Duration::QUICK);
        AddTestCase(new NrUeCellSearchAcrossCarriersTestCase(useIdealRrc), Duration::QUICK);
    }
}

/**
 * @ingroup nr-test
 * Static variable for test initialization.
 */
static NrUeCarrierOrderTestSuite g_nrUeCarrierOrderTestSuiteInstance;
