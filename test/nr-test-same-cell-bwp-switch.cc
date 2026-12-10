// Copyright (c) 2026 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

/**
 * @ingroup test
 * @file nr-test-same-cell-bwp-switch.cc
 *
 * @brief Test suite `nr-same-cell-bwp-switch`: intra-cell primary bandwidth-part switching. A
 * single gNB carries two BWPs on different carriers (2.8 and 3.5 GHz) that share one cellId, and
 * a stationary UE configured with both BWPs camps on BWP A while a sustained downlink UDP flow
 * runs. At 1 s the gNB's BWP-A transmit power is dropped so the UE's measured RSRP on BWP B
 * overtakes BWP A. The test asserts that the UE switches its primary DL BWP to B while the
 * serving cellId stays unchanged (no handover), that the gNB tracks the UE's new primary BWP, and
 * that downlink data keeps flowing after the switch; both the ideal and the real RRC protocol are
 * exercised. The UE monitors the radio link on its primary DL BWP: it never gets out of sync while
 * served on BWP B. In a second case, once the UE switched to BWP B, BWP B is dropped so low that
 * the UE gets out of sync; it may switch back to BWP A, which takes over the radio link monitoring
 * while T310 runs, and BWP B is restored before T310 expires: the UE gets in sync again instead of
 * declaring a radio link failure. In a third case, the UE served on BWP B is handed over to a gNB
 * with the same two carriers: it monitors the radio link of the target cell on its primary DL BWP,
 * and no other, so that it gets out of sync only once moved away from the target. When the UE is
 * no longer scheduled on BWP B, the BWP inactivity timer brings it back to BWP A: with the
 * downlink flow stopped, the UE and the gNB go back to BWP A for good, and with the UE moved out
 * of reach, it gets out of sync on BWP A and declares a radio link failure.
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

NS_LOG_COMPONENT_DEFINE("NrSameCellBwpSwitchTest");

/**
 * @ingroup nr-test
 *
 * @brief Same-cell primary-BWP switch test (intra-cell, not a handover).
 *
 * A SINGLE gNB (a single cellId) is configured with TWO bandwidth parts, A and
 * B, on different carrier frequencies (2.8 / 3.5 GHz). In ns-3 NR the two BWPs
 * of one gNB share the SAME cellId and are differentiated by ARFCN alone. A
 * single UE is configured with both BWPs and camps on BWP A, where a sustained
 * downlink flow runs.
 *
 * Mid-simulation the gNB's BWP-A PHY transmit power is dropped, so the UE's
 * per-carrier RSRP for BWP B overtakes BWP A. The UE's RSRP-driven same-cell
 * policy then switches its primary serving BWP A->B WITHOUT changing cell
 * (no handover), notifies the gNB, and the gNB re-points the UE's downlink
 * scheduling to BWP B so data keeps flowing.
 *
 * The test asserts:
 *  - both BWPs share one cellId;
 *  - the UE initially camps on BWP A and is connected to the single cell;
 *  - after the power drop the UE primary DL BWP becomes B;
 *  - the cellId is UNCHANGED (intra-cell, not a handover);
 *  - the gNB learned the UE's new primary BWP (gNB-side tracking);
 *  - downlink data continues to be delivered after the switch.
 *
 * No genie/ideal RSRP measurement is used: the gNB transmits DL control on both
 * BWPs every slot, so the UE's BWP-B PHY measures RSRP_B from the real signal.
 */
class NrSameCellBwpSwitchTestCase : public TestCase
{
  public:
    /// What happens once the UE switched to BWP B
    enum class Variant : uint8_t
    {
        SWITCH,       ///< nothing: the UE stays on BWP B
        LINK_LOSS,    ///< BWP B is dropped below Qout, and restored before T310 expires
        HANDOVER,     ///< the UE is handed over to another gNB, then moved away from it
        FALLBACK,     ///< the downlink flow stops
        OUT_OF_RANGE, ///< the UE is moved away from the gNB
    };

    /**
     * @brief Constructor.
     * @param useIdealRrc whether to use the ideal RRC protocol
     * @param variant what happens once the UE switched to BWP B
     */
    NrSameCellBwpSwitchTestCase(bool useIdealRrc, Variant variant);

  private:
    /**
     * @brief Build the test case name.
     * @param useIdealRrc whether to use the ideal RRC protocol
     * @param variant what happens once the UE switched to BWP B
     * @return the name string
     */
    static std::string BuildNameString(bool useIdealRrc, Variant variant);

    /**
     * @brief Count a completed handover (trace sink of NrUeRrc::HandoverEndOk).
     * @param imsi the IMSI of the UE
     * @param cellId the target cell
     * @param rnti the RNTI of the UE in the target cell
     */
    void HandoverEndOk(uint64_t imsi, uint16_t cellId, uint16_t rnti);

    /**
     * @brief Move the UE out of reach of every gNB.
     * @param ue the UE node
     */
    void MoveUeAway(Ptr<Node> ue);

    /**
     * @brief Check the primary DL BWP of the UE, and the one the gNB tracks for it.
     * @param ueDevice the UE net device
     * @param gnbDevice the gNB net device
     * @param bwp the BWP/CC index expected
     */
    void CheckPrimaryBwp(Ptr<NetDevice> ueDevice, Ptr<NetDevice> gnbDevice, uint16_t bwp);

    /**
     * @brief Count the indications of the UE PHY (trace sink of NrUeRrc::PhySyncDetection).
     * @param imsi the IMSI of the UE
     * @param rnti the RNTI of the UE
     * @param cellId the cell of the UE
     * @param type the indication
     * @param count the number of consecutive indications
     */
    void PhySyncDetection(uint64_t imsi,
                          uint16_t rnti,
                          uint16_t cellId,
                          std::string type,
                          uint8_t count);

    /**
     * @brief Count a radio link failure (trace sink of NrUeRrc::RadioLinkFailure).
     * @param imsi the IMSI of the UE
     * @param cellId the cell of the UE
     * @param rnti the RNTI of the UE
     */
    void RadioLinkFailure(uint64_t imsi, uint16_t cellId, uint16_t rnti);

    void DoRun() override;

    /**
     * @brief Sample the UE primary BWP / cell once RSRP_B should beat RSRP_A.
     *
     * Captured at this instant so the post-switch assertions can compare against
     * the steady state after the gNB BWP-A power has been dropped.
     *
     * @param ueDevice  the UE net device
     * @param gnbDevice the gNB net device
     * @param bwpB      the BWP/CC index of BWP B (expected new primary)
     */
    void SampleAfterDrop(Ptr<NetDevice> ueDevice, Ptr<NetDevice> gnbDevice, uint16_t bwpB);

    bool m_useIdealRrc; ///< whether to use the ideal RRC protocol
    Variant m_variant;  ///< what happens once the UE switched to BWP B
    /// gNB BWP-A TX power that makes RSRP_B overtake RSRP_A (dBm)
    const double m_switchTxPower{1};
    /// gNB BWP-B TX power that puts the UE out of sync on BWP B (dBm)
    const double m_linkLossTxPower{-60};
    /// gNB TX power, to which BWP B is restored (dBm)
    const double m_gnbTxPower{40};
    uint32_t m_outOfSync{0};          ///< out-of-sync indications of the UE
    uint32_t m_inSync{0};             ///< in-sync indications of the UE
    uint32_t m_radioLinkFailures{0};  ///< radio link failures of the UE
    uint32_t m_handovers{0};          ///< completed handovers of the UE
    bool m_movedAway{false};          ///< whether the UE was moved out of reach
    uint32_t m_outOfSyncAfterMove{0}; ///< out-of-sync indications once the UE was moved away
    /// Where the UE is moved, out of reach of every gNB: with the free-space propagation loss
    /// of the test, its SINR is still above Qout 100 km away
    const Vector m_farAway{1000e3, 0, 0};
    Ptr<PacketSink> m_dlSink;       ///< downlink packet sink on the UE
    uint32_t m_rxBeforeDrop{0};     ///< DL bytes delivered before the power drop
    uint32_t m_rxAfterSwitch{0};    ///< DL bytes delivered right after the switch sample
    bool m_sampled{false};          ///< whether SampleAfterDrop already ran
    uint16_t m_uePrimaryAfter{0};   ///< UE primary DL BWP sampled after the drop
    uint16_t m_ueCellAfter{0};      ///< UE serving cellId sampled after the drop
    uint8_t m_gnbPrimaryAfter{255}; ///< gNB-tracked primary BWP sampled after the drop
};

std::string
NrSameCellBwpSwitchTestCase::BuildNameString(bool useIdealRrc, Variant variant)
{
    std::ostringstream oss;
    oss << "Same-cell BWP switch"
        << (variant == Variant::LINK_LOSS      ? ", radio link lost and restored"
            : variant == Variant::HANDOVER     ? ", then handover"
            : variant == Variant::FALLBACK     ? ", then no traffic"
            : variant == Variant::OUT_OF_RANGE ? ", then out of range"
                                               : "")
        << (useIdealRrc ? ", ideal RRC" : ", real RRC");
    return oss.str();
}

NrSameCellBwpSwitchTestCase::NrSameCellBwpSwitchTestCase(bool useIdealRrc, Variant variant)
    : TestCase(BuildNameString(useIdealRrc, variant)),
      m_useIdealRrc(useIdealRrc),
      m_variant(variant)
{
}

void
NrSameCellBwpSwitchTestCase::HandoverEndOk(uint64_t imsi, uint16_t cellId, uint16_t rnti)
{
    NS_LOG_INFO("Handover to cell " << cellId << " at " << Simulator::Now().As(Time::MS));
    ++m_handovers;
}

void
NrSameCellBwpSwitchTestCase::MoveUeAway(Ptr<Node> ue)
{
    ue->GetObject<MobilityModel>()->SetPosition(m_farAway);
    m_movedAway = true;
}

void
NrSameCellBwpSwitchTestCase::CheckPrimaryBwp(Ptr<NetDevice> ueDevice,
                                             Ptr<NetDevice> gnbDevice,
                                             uint16_t bwp)
{
    auto ueRrc = ueDevice->GetObject<NrUeNetDevice>()->GetRrc();
    NS_TEST_ASSERT_MSG_EQ(ueRrc->GetPrimaryDlIndex(),
                          bwp,
                          "unexpected primary DL BWP of the UE at "
                              << Simulator::Now().As(Time::MS));
    auto gnbRrc = gnbDevice->GetObject<NrGnbNetDevice>()->GetRrc();
    NS_TEST_ASSERT_MSG_EQ(+gnbRrc->GetUeManager(ueRrc->GetRnti())->GetPrimaryBwp(),
                          bwp,
                          "unexpected primary BWP of the UE at the gNB at "
                              << Simulator::Now().As(Time::MS));
}

void
NrSameCellBwpSwitchTestCase::PhySyncDetection(uint64_t imsi,
                                              uint16_t rnti,
                                              uint16_t cellId,
                                              std::string type,
                                              uint8_t count)
{
    NS_LOG_INFO("PHY sync detection at " << Simulator::Now().As(Time::MS) << ": " << type);
    if (type == "Notify out of sync")
    {
        ++m_outOfSync;
        m_outOfSyncAfterMove += m_movedAway ? 1 : 0;
    }
    else if (type == "Notify in sync")
    {
        ++m_inSync;
    }
}

void
NrSameCellBwpSwitchTestCase::RadioLinkFailure(uint64_t imsi, uint16_t cellId, uint16_t rnti)
{
    NS_LOG_INFO("Radio link failure at " << Simulator::Now().As(Time::MS));
    ++m_radioLinkFailures;
}

void
NrSameCellBwpSwitchTestCase::SampleAfterDrop(Ptr<NetDevice> ueDevice,
                                             Ptr<NetDevice> gnbDevice,
                                             uint16_t bwpB)
{
    auto nrUeDevice = ueDevice->GetObject<NrUeNetDevice>();
    auto ueRrc = nrUeDevice->GetRrc();
    auto nrGnbDevice = gnbDevice->GetObject<NrGnbNetDevice>();

    m_uePrimaryAfter = ueRrc->GetPrimaryDlIndex();
    m_ueCellAfter = ueRrc->GetCellId();
    m_rxAfterSwitch = m_dlSink ? m_dlSink->GetTotalRx() : 0;

    uint16_t rnti = ueRrc->GetRnti();
    if (nrGnbDevice->GetRrc()->HasUeManager(rnti))
    {
        m_gnbPrimaryAfter = nrGnbDevice->GetRrc()->GetUeManager(rnti)->GetPrimaryBwp();
    }
    m_sampled = true;
    NS_LOG_INFO("Sample after drop: UE primary DL BWP "
                << m_uePrimaryAfter << " cell " << m_ueCellAfter << " gNB-tracked primary "
                << +m_gnbPrimaryAfter << " (expected BWP B " << bwpB << ")");
}

void
NrSameCellBwpSwitchTestCase::DoRun()
{
    uint32_t previousSeed = RngSeedManager::GetSeed();
    uint64_t previousRun = RngSeedManager::GetRun();
    Config::Reset();
    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);

    Config::SetDefault("ns3::NrGnbPhy::TxPower", DoubleValue(m_gnbTxPower));
    Config::SetDefault("ns3::NrUePhy::TxPower", DoubleValue(23));
    Config::SetDefault("ns3::NrUePhy::EnableUplinkPowerControl", BooleanValue(false));
    if (m_variant != Variant::SWITCH)
    {
        // One out-of-sync indication, after two undecodable frames, starts T310;
        // one in-sync indication, after a decodable frame, stops it
        Config::SetDefault("ns3::NrUePhy::NumQoutEvalSf", UintegerValue(20));
        Config::SetDefault("ns3::NrUePhy::NumQinEvalSf", UintegerValue(10));
        Config::SetDefault("ns3::NrUeRrc::N310", UintegerValue(1));
        Config::SetDefault("ns3::NrUeRrc::N311", UintegerValue(1));
        Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(Seconds(1.5)));
    }

    Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
    Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
    nrHelper->SetEpcHelper(epcHelper);
    nrHelper->SetAttribute("UseIdealRrc", BooleanValue(m_useIdealRrc));

    // Single gNB, single UE, both stationary. The UE sits where both BWPs are
    // initially receivable; the switch is induced by changing TX power, not by
    // moving the UE.
    NodeContainer gnbNodes;
    gnbNodes.Create(m_variant == Variant::HANDOVER ? 2 : 1);
    NodeContainer ueNodes;
    ueNodes.Create(1);

    Ptr<ListPositionAllocator> gnbPositionAlloc = CreateObject<ListPositionAllocator>();
    gnbPositionAlloc->Add(Vector(0, 0, 0));
    // The target of the handover, with the same carriers
    gnbPositionAlloc->Add(Vector(1000, 0, 0));
    MobilityHelper gnbMobility;
    gnbMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    gnbMobility.SetPositionAllocator(gnbPositionAlloc);
    gnbMobility.Install(gnbNodes);

    MobilityHelper ueMobility;
    ueMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    ueMobility.Install(ueNodes);
    ueNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(80, 0, 0));

    nrHelper->SetUeAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());
    nrHelper->SetGnbAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());

    Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigurePropagationFactory(FriisPropagationLossModel::GetTypeId());

    CcBwpCreator ccBwpCreator;

    // BWP A on 2.8 GHz and BWP B on 3.5 GHz, BOTH belonging to the SAME gNB.
    // A 5 MHz channel is used (rather than the usual 20 MHz) because a UE served
    // by two BWPs of one cell is configured with the second BWP as a secondary
    // component carrier, whose RRC SCell DL-bandwidth field is serialized as an
    // LTE-style RB-count enum constrained to [11,100]; 5 MHz maps to 50 and 20
    // MHz (200) would trip that pre-existing carrier-aggregation serialization
    // limit (unrelated to BWP switching).
    CcBwpCreator::SimpleOperationBandConf bandConfA(2.8e9, 5e6, static_cast<uint8_t>(1));
    OperationBandInfo bandA = ccBwpCreator.CreateOperationBandContiguousCc(bandConfA);
    channelHelper->AssignChannelsToBands({bandA});
    BandwidthPartInfoPtrVector bwpsA = CcBwpCreator::GetAllBwps({bandA});

    CcBwpCreator::SimpleOperationBandConf bandConfB(3.5e9, 5e6, static_cast<uint8_t>(1));
    OperationBandInfo bandB = ccBwpCreator.CreateOperationBandContiguousCc(bandConfB);
    channelHelper->AssignChannelsToBands({bandB});
    BandwidthPartInfoPtrVector bwpsB = CcBwpCreator::GetAllBwps({bandB});

    // Install ONE gNB device carrying BOTH BWPs (one cellId, two carriers).
    NetDeviceContainer gnbDevices =
        nrHelper->InstallGnbDevice(gnbNodes.Get(0), {bwpsA.front(), bwpsB.front()});

    // The UE is configured with both BWPs so it can listen/measure on both.
    NetDeviceContainer ueDevices =
        nrHelper->InstallUeDevice(ueNodes.Get(0), {bwpsA.front(), bwpsB.front()});

    NetDeviceContainer allGnbDevices(gnbDevices);
    if (m_variant == Variant::HANDOVER)
    {
        allGnbDevices.Add(
            nrHelper->InstallGnbDevice(gnbNodes.Get(1), {bwpsA.front(), bwpsB.front()}));
    }
    for (uint32_t i = 0; i < allGnbDevices.GetN(); ++i)
    {
        NrHelper::GetGnbPhy(allGnbDevices.Get(i), 0)->SetAttribute("Numerology", UintegerValue(0));
        NrHelper::GetGnbPhy(allGnbDevices.Get(i), 1)->SetAttribute("Numerology", UintegerValue(0));
    }

    nrHelper->AssignStreams({.gnbDevs = allGnbDevices, .ueDevs = ueDevices});

    Ptr<NrGnbNetDevice> gnb = gnbDevices.Get(0)->GetObject<NrGnbNetDevice>();
    Ptr<NrUeNetDevice> ue = ueDevices.Get(0)->GetObject<NrUeNetDevice>();
    ue->GetRrc()->TraceConnectWithoutContext(
        "PhySyncDetection",
        MakeCallback(&NrSameCellBwpSwitchTestCase::PhySyncDetection, this));
    ue->GetRrc()->TraceConnectWithoutContext(
        "RadioLinkFailure",
        MakeCallback(&NrSameCellBwpSwitchTestCase::RadioLinkFailure, this));
    ue->GetRrc()->TraceConnectWithoutContext(
        "HandoverEndOk",
        MakeCallback(&NrSameCellBwpSwitchTestCase::HandoverEndOk, this));

    // Resolve the BWP indices for carrier A and carrier B on the UE.
    uint32_t arfcnA = gnb->GetBwpArfcn(0);
    uint32_t arfcnB = gnb->GetBwpArfcn(1);
    uint16_t ueBwpA = ue->GetArfcnBwpId(arfcnA);
    uint16_t ueBwpB = ue->GetArfcnBwpId(arfcnB);

    // Both BWPs must share a single cellId (intra-cell pre-condition).
    NS_TEST_ASSERT_MSG_EQ(gnb->GetCellId(0),
                          gnb->GetCellId(1),
                          "The two BWPs of one gNB must share a single cellId");
    NS_TEST_ASSERT_MSG_NE(arfcnA, arfcnB, "The two BWPs must be on different ARFCNs");

    // Internet / remote host.
    NodeContainer remoteHostContainer;
    remoteHostContainer.Create(1);
    Ptr<Node> remoteHost = remoteHostContainer.Get(0);
    InternetStackHelper internet;
    internet.Install(remoteHostContainer);

    PointToPointHelper p2ph;
    p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
    p2ph.SetDeviceAttribute("Mtu", UintegerValue(1500));
    p2ph.SetChannelAttribute("Delay", TimeValue(Seconds(0.010)));
    Ptr<Node> pgw = epcHelper->GetPgwNode();
    NetDeviceContainer internetDevices = p2ph.Install(pgw, remoteHost);
    Ipv4AddressHelper ipv4h;
    ipv4h.SetBase("1.0.0.0", "255.0.0.0");
    ipv4h.Assign(internetDevices);

    Ipv4StaticRoutingHelper ipv4RoutingHelper;
    Ptr<Ipv4StaticRouting> remoteHostStaticRouting =
        ipv4RoutingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>());
    remoteHostStaticRouting->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);

    internet.Install(ueNodes);
    Ipv4InterfaceContainer ueIpIfaces =
        epcHelper->AssignUeIpv4Address(NetDeviceContainer(ueDevices));

    // Attach the UE to the single gNB. With BWP A the stronger carrier at the
    // start, the UE camps on BWP A.
    nrHelper->AttachToGnb(ueDevices.Get(0), gnbDevices.Get(0));
    if (m_variant == Variant::HANDOVER)
    {
        nrHelper->AddX2Interface(gnbNodes);
        nrHelper->HandoverRequest(Seconds(2.0),
                                  ueDevices.Get(0),
                                  gnbDevices.Get(0),
                                  allGnbDevices.Get(1));
        Simulator::Schedule(Seconds(2.5),
                            &NrSameCellBwpSwitchTestCase::MoveUeAway,
                            this,
                            ueNodes.Get(0));
    }
    if (m_variant == Variant::OUT_OF_RANGE)
    {
        Simulator::Schedule(Seconds(1.5),
                            &NrSameCellBwpSwitchTestCase::MoveUeAway,
                            this,
                            ueNodes.Get(0));
    }

    // Sustained downlink UDP flow.
    uint16_t dlPort = 10000;
    UdpClientHelper dlClientHelper(ueIpIfaces.GetAddress(0), dlPort);
    dlClientHelper.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
    dlClientHelper.SetAttribute("MaxPackets", UintegerValue(1000000));
    dlClientHelper.SetAttribute("PacketSize", UintegerValue(200));
    ApplicationContainer clientApps = dlClientHelper.Install(remoteHost);

    PacketSinkHelper dlPacketSinkHelper("ns3::UdpSocketFactory",
                                        InetSocketAddress(Ipv4Address::GetAny(), dlPort));
    ApplicationContainer sinkApps = dlPacketSinkHelper.Install(ueNodes.Get(0));
    Ptr<PacketSink> dlSink = sinkApps.Get(0)->GetObject<PacketSink>();
    m_dlSink = dlSink;

    NrQosFlow flow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
    Ptr<NrQosRule> rule = Create<NrQosRule>();
    NrQosRule::PacketFilter dlpf;
    dlpf.localPortStart = dlPort;
    dlpf.localPortEnd = dlPort;
    rule->Add(dlpf);
    nrHelper->ActivateDedicatedQosFlow(ueDevices.Get(0), flow, rule);

    clientApps.Start(MilliSeconds(50));
    if (m_variant == Variant::FALLBACK)
    {
        clientApps.Stop(Seconds(1.5));
        // Back to BWP A once the inactivity timer expires, and no switch to BWP B again while
        // the UE is not scheduled (checked more often than the RSRP-driven policy runs)
        const Time checkPeriod = MilliSeconds(50);
        for (Time time = Seconds(2.0); time <= Seconds(3.4); time += checkPeriod)
        {
            Simulator::Schedule(time,
                                &NrSameCellBwpSwitchTestCase::CheckPrimaryBwp,
                                this,
                                ueDevices.Get(0),
                                gnbDevices.Get(0),
                                ueBwpA);
        }
    }
    sinkApps.Start(MilliSeconds(40));

    // Verify the UE initially camps on BWP A and is connected to the single cell.
    Simulator::Schedule(MilliSeconds(200), [&]() {
        Ptr<NrUeRrc> ueRrc = ue->GetRrc();
        NS_TEST_ASSERT_MSG_EQ(ueRrc->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE not connected at start");
        NS_TEST_ASSERT_MSG_EQ(ueRrc->GetPrimaryDlIndex(),
                              ueBwpA,
                              "UE did not initially camp on BWP A");
        NS_TEST_ASSERT_MSG_EQ(ueRrc->GetCellId(),
                              gnb->GetCellId(),
                              "UE not connected to the single cell");
    });

    // Record DL bytes delivered while still on BWP A (data plane up before drop).
    Simulator::Schedule(MilliSeconds(900), [&]() { m_rxBeforeDrop = dlSink->GetTotalRx(); });

    // Drop BWP-A PHY TX power well below BWP B so RSRP_B overtakes RSRP_A and the
    // RSRP-driven policy switches the primary BWP A->B.
    Simulator::Schedule(Seconds(1.0), [&]() {
        NrHelper::GetGnbPhy(gnbDevices.Get(0), 0)->SetTxPower(m_switchTxPower);
        NS_LOG_INFO("Dropped gNB BWP-A TX power; expecting UE to switch A->B");
    });
    // With the radio link lost, BWP B is dropped once the UE switched to it
    // (at 1.2 s), and restored before T310 expires
    const Time linkLoss = Seconds(1.5);
    if (m_variant == Variant::LINK_LOSS)
    {
        Simulator::Schedule(linkLoss,
                            &NrGnbPhy::SetTxPower,
                            NrHelper::GetGnbPhy(gnbDevices.Get(0), 1),
                            m_linkLossTxPower);
        Simulator::Schedule(Seconds(2.2),
                            &NrGnbPhy::SetTxPower,
                            NrHelper::GetGnbPhy(gnbDevices.Get(0), 1),
                            m_gnbTxPower);
    }

    // Sample steady state after RSRP_B has overtaken and the switch settled.
    Simulator::Schedule(m_variant == Variant::SWITCH     ? Seconds(2.5)
                        : m_variant == Variant::HANDOVER ? Seconds(1.9)
                                                         : linkLoss - MilliSeconds(1),
                        &NrSameCellBwpSwitchTestCase::SampleAfterDrop,
                        this,
                        ueDevices.Get(0),
                        gnbDevices.Get(0),
                        ueBwpB);

    Simulator::Stop(m_variant == Variant::SWITCH ? Seconds(3.0) : Seconds(3.5));
    Simulator::Run();

    // Pre-conditions: data plane was up before the drop.
    NS_TEST_ASSERT_MSG_GT(m_rxBeforeDrop, 0, "No downlink data delivered before the power drop");
    NS_TEST_ASSERT_MSG_EQ(m_sampled, true, "Post-drop sample did not run");

    // The UE switched its primary DL BWP A->B.
    NS_TEST_ASSERT_MSG_EQ(m_uePrimaryAfter,
                          ueBwpB,
                          "UE did not switch its primary DL BWP to B after RSRP_B > RSRP_A");

    // Intra-cell: the cellId is unchanged (this is NOT a handover).
    NS_TEST_ASSERT_MSG_EQ(m_ueCellAfter,
                          gnb->GetCellId(),
                          "Cell changed: the switch must be intra-cell, not a handover");

    // The gNB learned the UE's new primary BWP (gNB-side tracking).
    NS_TEST_ASSERT_MSG_EQ(+m_gnbPrimaryAfter,
                          +static_cast<uint8_t>(ueBwpB),
                          "gNB did not track the UE's primary BWP switch to B");

    // Downlink data continuity: the flow keeps delivering bytes after the switch, unless it
    // stops or the UE gets out of reach
    uint32_t rxAtEnd = dlSink->GetTotalRx();
    if (m_variant != Variant::FALLBACK && m_variant != Variant::OUT_OF_RANGE)
    {
        NS_TEST_ASSERT_MSG_GT(rxAtEnd,
                              m_rxAfterSwitch,
                              "No downlink data delivered after the same-cell BWP switch (DL did "
                              "not follow the UE to BWP B)");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(rxAtEnd - m_rxAfterSwitch,
                                    2000,
                                    "Insufficient sustained downlink traffic after the same-cell "
                                    "BWP switch");
    }

    if (m_variant == Variant::SWITCH || m_variant == Variant::FALLBACK)
    {
        NS_TEST_ASSERT_MSG_EQ(m_outOfSync, 0, "UE out of sync with a good radio link");
    }
    if (m_variant == Variant::OUT_OF_RANGE)
    {
        NS_TEST_ASSERT_MSG_GT(m_outOfSync, 0, "UE not out of sync once out of reach");
        NS_TEST_ASSERT_MSG_EQ(m_radioLinkFailures, 1, "no radio link failure once out of reach");
    }
    if (m_variant == Variant::HANDOVER)
    {
        NS_TEST_ASSERT_MSG_EQ(m_handovers, 1, "UE not handed over");
        NS_TEST_ASSERT_MSG_EQ(m_outOfSync - m_outOfSyncAfterMove,
                              0,
                              "UE out of sync before it was moved away");
        NS_TEST_ASSERT_MSG_GT(m_outOfSyncAfterMove,
                              0,
                              "UE not out of sync once moved away from the target cell");
        NS_TEST_ASSERT_MSG_EQ(m_radioLinkFailures, 0, "radio link failure before T310 expired");
    }
    if (m_variant == Variant::LINK_LOSS)
    {
        NS_TEST_ASSERT_MSG_GT(m_outOfSync, 0, "UE not out of sync with BWP B dropped");
        NS_TEST_ASSERT_MSG_GT(m_inSync, 0, "UE not in sync again");
        NS_TEST_ASSERT_MSG_EQ(m_radioLinkFailures,
                              0,
                              "radio link failure although the UE got a good BWP back before "
                              "T310 expired");
        NS_TEST_ASSERT_MSG_EQ(ue->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE not connected at the end");
    }

    Simulator::Destroy();

    Config::Reset();
    RngSeedManager::SetSeed(previousSeed);
    RngSeedManager::SetRun(previousRun);
}

/**
 * @ingroup nr-test
 *
 * @brief NR same-cell BWP switch test suite.
 *
 * Validates an intra-cell primary-BWP switch driven by per-carrier RSRP on a
 * single gNB with two BWPs (one cellId, two carriers), including the gNB-side
 * primary-BWP tracking and downlink data continuity after the switch.
 */
class NrSameCellBwpSwitchTestSuite : public TestSuite
{
  public:
    NrSameCellBwpSwitchTestSuite();
};

NrSameCellBwpSwitchTestSuite::NrSameCellBwpSwitchTestSuite()
    : TestSuite("nr-same-cell-bwp-switch", Type::SYSTEM)
{
    using Variant = NrSameCellBwpSwitchTestCase::Variant;
    for (auto variant : {Variant::SWITCH,
                         Variant::LINK_LOSS,
                         Variant::HANDOVER,
                         Variant::FALLBACK,
                         Variant::OUT_OF_RANGE})
    {
        AddTestCase(new NrSameCellBwpSwitchTestCase(true, variant), Duration::QUICK);
        AddTestCase(new NrSameCellBwpSwitchTestCase(false, variant), Duration::QUICK);
    }
}

/**
 * @ingroup nr-test
 * Static variable for test initialization.
 */
static NrSameCellBwpSwitchTestSuite g_nrSameCellBwpSwitchTestSuiteInstance;
