// Copyright (c) 2026 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

/**
 * @ingroup test
 * @file nr-test-inter-freq-handover.cc
 *
 * @brief Test suite `nr-inter-freq-handover`: connected-mode handover between two gNBs operating
 * on different carrier frequencies (2.8 and 3.5 GHz), optionally with different numerologies. A
 * single UE with one bandwidth part per carrier starts on gNB0 and moves towards gNB1 while a
 * downlink UDP flow runs; each gNB registers the other's ARFCN as a neighbour measurement
 * frequency so the A3-RSRP algorithm can trigger an X2 handover to the cross-frequency cell. The
 * test asserts that at least one handover completes onto the other-ARFCN cell and that downlink
 * data flowed before the handover and keeps flowing (sustained) on the target cell afterwards.
 * All four combinations of ideal/real RRC and same/inter numerology are exercised.
 */

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/nr-module.h"
#include "ns3/nr-rrc-header.h"
#include "ns3/packet-sink-helper.h"
#include "ns3/packet-sink.h"
#include "ns3/point-to-point-module.h"
#include "ns3/udp-client-server-helper.h"

#include <functional>
#include <map>
#include <utility>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrInterFreqHandoverTest");

/**
 * @ingroup nr-test
 *
 * @brief Connected-mode inter-frequency (and inter-numerology) handover test.
 *
 * Two gNBs operate on different carrier frequencies (ARFCNs) and, optionally,
 * different numerologies. A single UE, equipped with one bandwidth part per
 * carrier frequency, starts attached to the first gNB and moves towards the
 * second. The A3-RSRP handover algorithm is expected to detect the stronger
 * neighbour on the other frequency, trigger an X2 handover, and the UE is
 * expected to re-establish on the target cell with data still flowing.
 *
 * This exercises the inter-frequency measurement support: the gNBs register
 * each other's carrier frequency as a neighbour measurement frequency, so the
 * UE measures and reports cross-ARFCN neighbours that can trigger handover.
 */
class NrInterFreqHandoverTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     * @param useIdealRrc whether to use the ideal RRC protocol
     * @param interNumerology whether the two cells use different numerologies
     */
    NrInterFreqHandoverTestCase(bool useIdealRrc, bool interNumerology);

  private:
    /**
     * @brief Build the test case name.
     * @param useIdealRrc whether to use the ideal RRC protocol
     * @param interNumerology whether the two cells use different numerologies
     * @return the name string
     */
    static std::string BuildNameString(bool useIdealRrc, bool interNumerology);

    void DoRun() override;

    /**
     * @brief Record a successful handover reported by a gNB RRC.
     * @param context trace context
     * @param imsi the UE IMSI
     * @param cellId the cell the UE handed over to
     * @param rnti the UE RNTI on the target cell
     */
    void HandoverEndOkGnb(std::string context, uint64_t imsi, uint16_t cellId, uint16_t rnti);

    /**
     * @brief Assert that the UE is connected to the expected gNB.
     * @param ueDevice the UE device
     * @param gnbDevice the expected serving gNB device
     */
    void CheckConnected(Ptr<NetDevice> ueDevice, Ptr<NetDevice> gnbDevice);

    bool m_useIdealRrc;            ///< whether to use the ideal RRC protocol
    bool m_interNumerology;        ///< whether the two cells use different numerologies
    uint16_t m_handoverCount;      ///< number of successful handovers observed
    uint16_t m_handoverTargetCell; ///< cell ID of the last handover target
    Ptr<PacketSink> m_dlSink;      ///< downlink packet sink on the UE
    uint32_t m_rxAtHandover;       ///< downlink bytes received at handover completion
    Time m_handoverTime;           ///< time the handover completed
};

std::string
NrInterFreqHandoverTestCase::BuildNameString(bool useIdealRrc, bool interNumerology)
{
    std::ostringstream oss;
    oss << "Inter-frequency handover"
        << (interNumerology ? " (inter-numerology)" : " (same numerology)")
        << (useIdealRrc ? ", ideal RRC" : ", real RRC");
    return oss.str();
}

NrInterFreqHandoverTestCase::NrInterFreqHandoverTestCase(bool useIdealRrc, bool interNumerology)
    : TestCase(BuildNameString(useIdealRrc, interNumerology)),
      m_useIdealRrc(useIdealRrc),
      m_interNumerology(interNumerology),
      m_handoverCount(0),
      m_handoverTargetCell(0),
      m_dlSink(nullptr),
      m_rxAtHandover(0),
      m_handoverTime(Seconds(0))
{
}

void
NrInterFreqHandoverTestCase::HandoverEndOkGnb(std::string context,
                                              uint64_t imsi,
                                              uint16_t cellId,
                                              uint16_t rnti)
{
    NS_LOG_INFO("HandoverEndOk: IMSI " << imsi << " now on cellId " << cellId << " rnti " << rnti);
    m_handoverCount++;
    m_handoverTargetCell = cellId;
    m_handoverTime = Simulator::Now();
    // Snapshot the downlink bytes delivered right at handover completion so we
    // can later assert that traffic kept flowing on the target cell afterwards.
    if (m_dlSink)
    {
        m_rxAtHandover = m_dlSink->GetTotalRx();
    }
}

void
NrInterFreqHandoverTestCase::DoRun()
{
    uint32_t previousSeed = RngSeedManager::GetSeed();
    uint64_t previousRun = RngSeedManager::GetRun();
    Config::Reset();
    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);

    Config::SetDefault("ns3::NrGnbPhy::TxPower", DoubleValue(40));
    Config::SetDefault("ns3::NrUePhy::TxPower", DoubleValue(23));
    Config::SetDefault("ns3::NrUePhy::EnableUplinkPowerControl", BooleanValue(false));

    Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
    Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
    nrHelper->SetEpcHelper(epcHelper);
    nrHelper->SetAttribute("UseIdealRrc", BooleanValue(m_useIdealRrc));
    nrHelper->SetHandoverAlgorithmType("ns3::NrA3RsrpHandoverAlgorithm");
    nrHelper->SetHandoverAlgorithmAttribute("Hysteresis", DoubleValue(1.5));
    nrHelper->SetHandoverAlgorithmAttribute("TimeToTrigger", TimeValue(MilliSeconds(64)));

    // Topology: two gNBs on the X axis, UE moving from gNB0 towards gNB1.
    NodeContainer gnbNodes;
    gnbNodes.Create(2);
    NodeContainer ueNodes;
    ueNodes.Create(1);

    double gnbDistance = 1000.0;
    Ptr<ListPositionAllocator> gnbPositionAlloc = CreateObject<ListPositionAllocator>();
    gnbPositionAlloc->Add(Vector(0, 0, 0));
    gnbPositionAlloc->Add(Vector(gnbDistance, 0, 0));
    MobilityHelper gnbMobility;
    gnbMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    gnbMobility.SetPositionAllocator(gnbPositionAlloc);
    gnbMobility.Install(gnbNodes);

    MobilityHelper ueMobility;
    ueMobility.SetMobilityModel("ns3::ConstantVelocityMobilityModel");
    ueMobility.Install(ueNodes);
    // Start near gNB0 and move towards gNB1 at a moderate speed, ending the
    // simulation close to (but not past) gNB1 so the UE settles on the target
    // cell after the handover completes.
    ueNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(100, 0, 0));
    ueNodes.Get(0)->GetObject<ConstantVelocityMobilityModel>()->SetVelocity(Vector(700, 0, 0));

    nrHelper->SetUeAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());
    nrHelper->SetGnbAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());

    Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigurePropagationFactory(FriisPropagationLossModel::GetTypeId());

    CcBwpCreator ccBwpCreator;

    // First operation band / carrier frequency for gNB0.
    CcBwpCreator::SimpleOperationBandConf bandConf0(2.8e9, 20e6, static_cast<uint8_t>(1));
    OperationBandInfo band0 = ccBwpCreator.CreateOperationBandContiguousCc(bandConf0);
    channelHelper->AssignChannelsToBands({band0});
    BandwidthPartInfoPtrVector bwps0 = CcBwpCreator::GetAllBwps({band0});

    // Second operation band / carrier frequency for gNB1.
    CcBwpCreator::SimpleOperationBandConf bandConf1(3.5e9, 20e6, static_cast<uint8_t>(1));
    OperationBandInfo band1 = ccBwpCreator.CreateOperationBandContiguousCc(bandConf1);
    channelHelper->AssignChannelsToBands({band1});
    BandwidthPartInfoPtrVector bwps1 = CcBwpCreator::GetAllBwps({band1});

    // Each gNB has a single BWP on its own carrier frequency.
    NetDeviceContainer gnbDevices;
    gnbDevices.Add(nrHelper->InstallGnbDevice(gnbNodes.Get(0), bwps0));
    gnbDevices.Add(nrHelper->InstallGnbDevice(gnbNodes.Get(1), bwps1));

    // The UE is configured with both carrier frequencies so it can measure and
    // re-tune to either of them.
    NetDeviceContainer ueDevices =
        nrHelper->InstallUeDevice(ueNodes.Get(0), {bwps0.front(), bwps1.front()});

    // Configure numerologies. gNB0/UE-BWP0 use numerology 0, gNB1/UE-BWP1 use
    // numerology 1 when testing inter-numerology handover.
    // The UE picks up each cell's numerology from the broadcast MIB, so only
    // the gNB PHY numerology needs to be configured here.
    uint16_t numGnb1 = m_interNumerology ? 1 : 0;
    NrHelper::GetGnbPhy(gnbDevices.Get(0), 0)->SetAttribute("Numerology", UintegerValue(0));
    NrHelper::GetGnbPhy(gnbDevices.Get(1), 0)->SetAttribute("Numerology", UintegerValue(numGnb1));

    nrHelper->AssignStreams({.gnbDevs = gnbDevices, .ueDevs = ueDevices});

    Ptr<NrGnbNetDevice> gnb0 = gnbDevices.Get(0)->GetObject<NrGnbNetDevice>();
    Ptr<NrGnbNetDevice> gnb1 = gnbDevices.Get(1)->GetObject<NrGnbNetDevice>();

    // Register each gNB's frequency as a neighbour measurement frequency on the
    // other gNB, enabling inter-frequency measurement reporting and handover.
    // This must happen before the cell is configured (i.e. before attach).
    uint32_t arfcn0 = gnb0->GetBwpArfcn(0);
    uint32_t arfcn1 = gnb1->GetBwpArfcn(0);
    uint16_t bw0 = gnb0->GetBwpDlBandwidth(0);
    uint16_t bw1 = gnb1->GetBwpDlBandwidth(0);
    gnb0->GetRrc()->AddNeighbourMeasFrequency(arfcn1, bw1);
    gnb1->GetRrc()->AddNeighbourMeasFrequency(arfcn0, bw0);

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

    // Attach the UE to gNB0 at the start.
    nrHelper->AttachToGnb(ueDevices.Get(0), gnbDevices.Get(0));

    // Downlink UDP flow to verify data continuity after handover.
    uint16_t dlPort = 10000;
    UdpClientHelper dlClientHelper(ueIpIfaces.GetAddress(0), dlPort);
    dlClientHelper.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
    dlClientHelper.SetAttribute("MaxPackets", UintegerValue(1000000));
    dlClientHelper.SetAttribute("PacketSize", UintegerValue(100));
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
    sinkApps.Start(MilliSeconds(40));

    nrHelper->AddX2Interface(gnbNodes);

    // Connect to the gNB HandoverEndOk trace to detect successful handovers.
    Config::Connect("/NodeList/*/DeviceList/*/$ns3::NrGnbNetDevice/NrGnbRrc/HandoverEndOk",
                    MakeCallback(&NrInterFreqHandoverTestCase::HandoverEndOkGnb, this));

    // Initially connected to gNB0 (on the first carrier frequency).
    Simulator::Schedule(MilliSeconds(120),
                        &NrInterFreqHandoverTestCase::CheckConnected,
                        this,
                        ueDevices.Get(0),
                        gnbDevices.Get(0));

    // Record the downlink bytes received while still served by gNB0, to confirm
    // the data plane is up before the handover.
    uint32_t rxOnSource = 0;
    Simulator::Schedule(MilliSeconds(800), [&]() { rxOnSource = dlSink->GetTotalRx(); });

    Simulator::Stop(Seconds(5));

    Simulator::Run();

    // The UE measured the neighbour gNB on a different carrier frequency, the
    // A3 event was triggered for that cross-ARFCN neighbour, and an X2 handover
    // onto it completed successfully.
    NS_TEST_ASSERT_MSG_GT_OR_EQ(m_handoverCount,
                                1,
                                "No inter-frequency handover was triggered/completed");
    NS_TEST_ASSERT_MSG_EQ(m_handoverTargetCell,
                          gnb1->GetCellId(),
                          "Handover target is not the inter-frequency neighbour cell");
    NS_TEST_ASSERT_MSG_NE(gnb0->GetBwpArfcn(0),
                          gnb1->GetBwpArfcn(0),
                          "Source and target cells must be on different ARFCNs for this test");

    // Downlink data must have been flowing on the source cell before the
    // inter-frequency handover (proving the end-to-end data plane).
    NS_TEST_ASSERT_MSG_GT(rxOnSource,
                          0,
                          "No downlink data received on the source cell before handover");

    // Data continuity: the downlink flow must keep delivering packets on the
    // target cell for a sustained period after the inter-frequency (inter-BWP)
    // handover completes, not merely complete the control-plane handover.
    //
    // This is asserted for every variant: same- and inter-numerology, under
    // both the ideal and the real RRC protocol. The inter-numerology case
    // requires that the target cell's broadcast PHY configuration (numerology,
    // TDD pattern, control symbols) is carried in the handover command and that
    // the UE does not let a neighbour cell's overheard MIB reset the re-tuned
    // serving BWP, so DL data reception (and hence the DL-CQI feedback the
    // target gNB needs to schedule downlink) recovers on the new numerology.
    uint32_t rxAtEnd = dlSink->GetTotalRx();
    NS_TEST_ASSERT_MSG_GT(rxAtEnd,
                          m_rxAtHandover,
                          "No downlink data delivered on the target cell after the "
                          "inter-frequency handover (data plane did not survive the re-tune)");
    // Require a meaningful amount of post-handover traffic (several packets
    // of 100 bytes each at one packet per 10 ms), demonstrating sustained
    // delivery.
    NS_TEST_ASSERT_MSG_GT_OR_EQ(rxAtEnd - m_rxAtHandover,
                                500,
                                "Insufficient sustained downlink traffic on the target cell "
                                "after the inter-frequency handover");

    Simulator::Destroy();

    Config::Reset();
    RngSeedManager::SetSeed(previousSeed);
    RngSeedManager::SetRun(previousRun);
}

void
NrInterFreqHandoverTestCase::CheckConnected(Ptr<NetDevice> ueDevice, Ptr<NetDevice> gnbDevice)
{
    Ptr<NrUeNetDevice> nrUeDevice = ueDevice->GetObject<NrUeNetDevice>();
    Ptr<NrUeRrc> ueRrc = nrUeDevice->GetRrc();
    NS_TEST_ASSERT_MSG_EQ(ueRrc->GetState(), NrUeRrc::CONNECTED_NORMALLY, "Wrong NrUeRrc state!");

    Ptr<NrGnbNetDevice> nrGnbDevice = gnbDevice->GetObject<NrGnbNetDevice>();
    NS_TEST_ASSERT_MSG_EQ(ueRrc->GetCellId(),
                          nrGnbDevice->GetCellId(),
                          "IMSI " << ueRrc->GetImsi() << " connected to CellId "
                                  << ueRrc->GetCellId() << " instead of expected "
                                  << nrGnbDevice->GetCellId());

    Ptr<NrGnbRrc> gnbRrc = nrGnbDevice->GetRrc();
    uint16_t rnti = ueRrc->GetRnti();
    Ptr<NrUeManager> nrUeManager = gnbRrc->GetUeManager(rnti);
    NS_TEST_ASSERT_MSG_NE(nrUeManager, nullptr, "RNTI " << rnti << " not found in gNB");
    NS_TEST_ASSERT_MSG_EQ(nrUeManager->GetState(),
                          NrUeManager::CONNECTED_NORMALLY,
                          "Wrong NrUeManager state!");

    // The serving DL ARFCN at the UE must match the serving gNB's DL ARFCN.
    uint16_t ueDlBwp = ueRrc->GetPrimaryDlIndex();
    uint32_t ueDlArfcn = nrUeDevice->GetBwpArfcn(ueDlBwp);
    uint16_t gnbDlBwp = nrGnbDevice->GetArfcnBwpId(ueDlArfcn);
    uint32_t gnbDlArfcn = nrGnbDevice->GetBwpArfcn(gnbDlBwp);
    NS_TEST_ASSERT_MSG_EQ(ueDlArfcn, gnbDlArfcn, "inconsistent DlArfcn after (re)connection");
}

namespace
{

/**
 * @brief RAII guard that detaches spies, destroys the simulator, and restores
 *        Config and RNG state on scope exit so test assertion failures exit
 *        cleanly without dangling pointers.
 */
struct InterFreqTestGuard
{
    uint32_t previousSeed{0};           ///< RNG seed captured before test setup
    uint64_t previousRun{0};            ///< RNG run captured before test setup
    std::vector<std::function<void()>> onExit; ///< Callbacks run before Simulator::Destroy

    /**
     * @brief Constructor. Saves RNG state and resets Config to defaults.
     */
    InterFreqTestGuard()
        : previousSeed(RngSeedManager::GetSeed()),
          previousRun(RngSeedManager::GetRun())
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);
    }

    /**
     * @brief Destructor. Runs exit callbacks, destroys simulator, and restores RNG/Config.
     */
    ~InterFreqTestGuard()
    {
        for (auto it = onExit.rbegin(); it != onExit.rend(); ++it)
        {
            (*it)();
        }
        Simulator::Destroy();
        Config::Reset();
        RngSeedManager::SetSeed(previousSeed);
        RngSeedManager::SetRun(previousRun);
    }
};

/**
 * @brief Observing wrapper around a gNB RRC's NrGnbRrcSapUser that captures
 *        MeasConfig payloads and prevents truncated uint8_t bandwidths from
 *        triggering NS_ABORT_MSG_IF inside NrRrcAsn1Header::SerializeSupportedBandwidth().
 */
class MeasConfigSpyGnbRrcSapUser : public NrGnbRrcSapUser
{
  public:
    /**
     * @brief Attach this spy in front of the active NrGnbRrcSapUser on @p gnbRrc.
     *
     * @param gnbRrc gNB RRC instance to observe.
     */
    void Attach(Ptr<NrGnbRrc> gnbRrc)
    {
        Detach();
        if (gnbRrc)
        {
            m_gnbRrc = gnbRrc;
            m_inner = gnbRrc->GetNrGnbRrcSapUser();
            gnbRrc->SetNrGnbRrcSapUser(this);
        }
    }

    /**
     * @brief Restore the original NrGnbRrcSapUser before simulator disposal.
     */
    void Detach()
    {
        if (m_gnbRrc && m_inner)
        {
            m_gnbRrc->SetNrGnbRrcSapUser(m_inner);
        }
        m_gnbRrc = nullptr;
        m_inner = nullptr;
    }

    /**
     * @brief Check whether any MeasObject in @p measConfig has a mismatched
     *        allowedMeasBandwidth relative to @ref expectedBwByArfcn.
     *
     * @param measConfig Measurement configuration to inspect.
     * @return True if any expected ARFCN carries an unexpected allowedMeasBandwidth.
     */
    bool HasBandwidthMismatch(const NrRrcSap::MeasConfig& measConfig) const
    {
        for (const auto& obj : measConfig.measObjectToAddModList)
        {
            auto it = expectedBwByArfcn.find(obj.measObjectEutra.carrierFreq);
            if (it != expectedBwByArfcn.end() &&
                obj.measObjectEutra.allowedMeasBandwidth != it->second)
            {
                return true;
            }
        }
        return false;
    }

    void SetupUe(uint16_t rnti, SetupUeParameters params) override
    {
        m_inner->SetupUe(rnti, params);
    }

    void RemoveUe(uint16_t rnti) override
    {
        m_inner->RemoveUe(rnti);
    }

    void SendSystemInformation(uint16_t cellId, SystemInformation msg) override
    {
        m_inner->SendSystemInformation(cellId, msg);
    }

    void SendRrcConnectionSetup(uint16_t rnti, RrcConnectionSetup msg) override
    {
        m_inner->SendRrcConnectionSetup(rnti, msg);
    }

    void SendRrcConnectionReconfiguration(uint16_t rnti, RrcConnectionReconfiguration msg) override
    {
        if (msg.haveMeasConfig)
        {
            ++measConfigReconfigCount;
            capturedMeasReconfigs.push_back(msg);
            if (HasBandwidthMismatch(msg.measConfig))
            {
                // Stop before NrGnbRrcProtocolReal calls SerializeSupportedBandwidth()
                // so a truncated uint8_t bandwidth fails cleanly via NS_TEST_ASSERT_*
                // rather than terminating the process with NS_ABORT_MSG_IF (SIGABRT).
                blockedTruncatedRealRrc = true;
                Simulator::Stop();
                return;
            }
            ++forwardedMeasReconfigCount;
        }
        m_inner->SendRrcConnectionReconfiguration(rnti, msg);
    }

    void SendRrcConnectionReestablishment(uint16_t rnti, RrcConnectionReestablishment msg) override
    {
        m_inner->SendRrcConnectionReestablishment(rnti, msg);
    }

    void SendRrcConnectionReestablishmentReject(uint16_t rnti,
                                                RrcConnectionReestablishmentReject msg) override
    {
        m_inner->SendRrcConnectionReestablishmentReject(rnti, msg);
    }

    void SendRrcConnectionRelease(uint16_t rnti, RrcConnectionRelease msg) override
    {
        m_inner->SendRrcConnectionRelease(rnti, msg);
    }

    void SendRrcConnectionReject(uint16_t rnti, RrcConnectionReject msg) override
    {
        m_inner->SendRrcConnectionReject(rnti, msg);
    }

    Ptr<Packet> EncodeHandoverPreparationInformation(HandoverPreparationInfo msg) override
    {
        if (HasBandwidthMismatch(msg.asConfig.sourceMeasConfig))
        {
            blockedTruncatedRealRrc = true;
            Simulator::Stop();
            return Create<Packet>();
        }
        ++encodedHoPrepCount;
        return m_inner->EncodeHandoverPreparationInformation(msg);
    }

    HandoverPreparationInfo DecodeHandoverPreparationInformation(Ptr<Packet> p) override
    {
        return m_inner->DecodeHandoverPreparationInformation(p);
    }

    Ptr<Packet> EncodeHandoverCommand(RrcConnectionReconfiguration msg) override
    {
        if (msg.haveMeasConfig)
        {
            capturedHoCmds.push_back(msg);
            if (HasBandwidthMismatch(msg.measConfig))
            {
                blockedTruncatedRealRrc = true;
                Simulator::Stop();
                return Create<Packet>();
            }
            ++encodedHoCmdMeasCount;
        }
        return m_inner->EncodeHandoverCommand(msg);
    }

    RrcConnectionReconfiguration DecodeHandoverCommand(Ptr<Packet> p) override
    {
        return m_inner->DecodeHandoverCommand(p);
    }

    std::map<uint32_t, uint16_t> expectedBwByArfcn; ///< Expected allowedMeasBandwidth (100 kHz)
    uint32_t measConfigReconfigCount{0};            ///< Reconfigs carrying MeasConfig seen
    uint32_t forwardedMeasReconfigCount{0};         ///< MeasConfig reconfigs forwarded to Real RRC
    uint32_t encodedHoPrepCount{0};                 ///< HandoverPreparationInfo encoded count
    uint32_t encodedHoCmdMeasCount{0};              ///< HandoverCommand with MeasConfig count
    bool blockedTruncatedRealRrc{false};            ///< True if a truncated bandwidth was caught
    std::vector<NrRrcSap::RrcConnectionReconfiguration> capturedMeasReconfigs; ///< Captured msgs
    std::vector<NrRrcSap::RrcConnectionReconfiguration> capturedHoCmds;        ///< Captured HO cmds

  private:
    Ptr<NrGnbRrc> m_gnbRrc;             ///< Observed gNB RRC
    NrGnbRrcSapUser* m_inner{nullptr};  ///< Original underlying NrGnbRrcSapUser
};

} // namespace

/**
 * @ingroup nr-test
 *
 * @brief Verify 3GPP TS 38.331 Sec. 6.3.2 wideband neighbour measurement
 *        frequency bandwidth preservation (uint16_t in 100 kHz units) in
 *        NrGnbRrc::AddNeighbourMeasFrequency() under Real RRC.
 *
 * Registers FR1 and FR2 neighbour frequencies spanning 20 MHz through 400 MHz
 * (200, 300, 500, 1000, 2000, and 4000 in 100 kHz units, including Ka-band NTN
 * VSAT 50/100 MHz and FR2 200/400 MHz), plus a duplicate ARFCN registration.
 * Verifies that:
 *   - No value >= 30 MHz (300..4000) is truncated modulo 256 to uint8_t;
 *   - Duplicate ARFCN registration is ignored and preserves the first uint16_t
 *     bandwidth without duplicating MeasObject entries;
 *   - Real RRC RrcConnectionReconfiguration carrying MeasConfig serializes via
 *     NrRrcAsn1Header::SerializeSupportedBandwidth() and is decoded by the UE
 *     without NS_ABORT, bringing the UE to CONNECTED_NORMALLY;
 *   - Direct NrRrcConnectionReconfigurationHeader ASN.1 round-trip recovers
 *     every registered uint16_t allowedMeasBandwidth exactly.
 */
class NrNeighbourMeasFreqWidebandConfigTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrNeighbourMeasFreqWidebandConfigTestCase()
        : TestCase("Neighbour meas frequency wideband uint16_t (30..400 MHz, FR1 and FR2) Real RRC")
    {
    }

  private:
    void DoRun() override;
};

void
NrNeighbourMeasFreqWidebandConfigTestCase::DoRun()
{
    const uint32_t arfcn20Mhz = NrPhy::FrequencyHzToArfcn(2.9e9);
    const uint32_t arfcn30Mhz = NrPhy::FrequencyHzToArfcn(3.5e9);
    const uint32_t arfcn50Mhz = NrPhy::FrequencyHzToArfcn(3.6e9);
    const uint32_t arfcn100Mhz = NrPhy::FrequencyHzToArfcn(20.0e9);
    const uint32_t arfcn200Mhz = NrPhy::FrequencyHzToArfcn(28.0e9);
    const uint32_t arfcn400Mhz = NrPhy::FrequencyHzToArfcn(29.0e9);

    const std::vector<std::pair<uint32_t, uint16_t>> neighbourSpecs = {
        {arfcn20Mhz, 200},
        {arfcn30Mhz, 300},
        {arfcn50Mhz, 500},
        {arfcn100Mhz, 1000},
        {arfcn200Mhz, 2000},
        {arfcn400Mhz, 4000},
    };

    uint32_t servingArfcn = 0;
    uint16_t servingBw = 0;
    uint32_t measConfigReconfigCount = 0;
    uint32_t forwardedMeasReconfigCount = 0;
    bool blockedTruncatedRealRrc = false;
    NrUeRrc::State ueFinalState = NrUeRrc::IDLE_START;
    std::vector<NrRrcSap::RrcConnectionReconfiguration> capturedMeasReconfigs;

    {
        MeasConfigSpyGnbRrcSapUser gnbSpy;
        InterFreqTestGuard guard;
        guard.onExit.push_back([&]() { gnbSpy.Detach(); });

        Config::SetDefault("ns3::NrGnbPhy::TxPower", DoubleValue(40));
        Config::SetDefault("ns3::NrUePhy::TxPower", DoubleValue(23));
        Config::SetDefault("ns3::NrUePhy::EnableUplinkPowerControl", BooleanValue(false));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        nrHelper->SetHandoverAlgorithmType("ns3::NrA3RsrpHandoverAlgorithm");

        NodeContainer gnbNodes;
        gnbNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        Ptr<ListPositionAllocator> posAlloc = CreateObject<ListPositionAllocator>();
        posAlloc->Add(Vector(0.0, 0.0, 0.0));
        posAlloc->Add(Vector(50.0, 0.0, 0.0));
        MobilityHelper mobility;
        mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        mobility.SetPositionAllocator(posAlloc);
        mobility.Install(gnbNodes);
        mobility.Install(ueNodes);

        nrHelper->SetUeAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());
        nrHelper->SetGnbAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());

        Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
        channelHelper->ConfigurePropagationFactory(FriisPropagationLossModel::GetTypeId());

        CcBwpCreator ccBwpCreator;
        CcBwpCreator::SimpleOperationBandConf bandConf(2.8e9, 20e6, static_cast<uint8_t>(1));
        OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(bandConf);
        channelHelper->AssignChannelsToBands({band});
        BandwidthPartInfoPtrVector bwps = CcBwpCreator::GetAllBwps({band});

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(gnbNodes.Get(0), bwps);
        NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNodes.Get(0), bwps);
        NrHelper::GetGnbPhy(gnbDevs.Get(0), 0)->SetAttribute("Numerology", UintegerValue(0));
        nrHelper->AssignStreams({.gnbDevs = gnbDevs, .ueDevs = ueDevs});

        Ptr<NrGnbNetDevice> gnb = gnbDevs.Get(0)->GetObject<NrGnbNetDevice>();
        Ptr<NrUeNetDevice> ue = ueDevs.Get(0)->GetObject<NrUeNetDevice>();
        servingArfcn = gnb->GetBwpArfcn(0);
        servingBw = gnb->GetBwpDlBandwidth(0);

        gnbSpy.expectedBwByArfcn[servingArfcn] = servingBw;
        for (const auto& [arfcn, bw100kHz] : neighbourSpecs)
        {
            gnb->GetRrc()->AddNeighbourMeasFrequency(arfcn, bw100kHz);
            gnbSpy.expectedBwByArfcn[arfcn] = bw100kHz;
        }
        // Duplicate ARFCN with a different bandwidth must be ignored.
        const uint16_t duplicateBw = neighbourSpecs.at(2).second;
        gnb->GetRrc()->AddNeighbourMeasFrequency(arfcn100Mhz, duplicateBw);

        gnbSpy.Attach(gnb->GetRrc());

        InternetStackHelper internet;
        internet.Install(ueNodes);
        epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        Simulator::Schedule(MilliSeconds(450), [&]() { ueFinalState = ue->GetRrc()->GetState(); });

        Simulator::Stop(MilliSeconds(500));
        Simulator::Run();

        measConfigReconfigCount = gnbSpy.measConfigReconfigCount;
        forwardedMeasReconfigCount = gnbSpy.forwardedMeasReconfigCount;
        blockedTruncatedRealRrc = gnbSpy.blockedTruncatedRealRrc;
        capturedMeasReconfigs = std::move(gnbSpy.capturedMeasReconfigs);
    }

    NS_TEST_ASSERT_MSG_GT_OR_EQ(
        measConfigReconfigCount,
        1,
        "Expected gNB to emit at least one RrcConnectionReconfiguration carrying MeasConfig");
    NS_TEST_ASSERT_MSG_EQ(capturedMeasReconfigs.empty(),
                          false,
                          "Expected captured MeasConfig RrcConnectionReconfiguration");

    if (!capturedMeasReconfigs.empty())
    {
        const auto& firstReconfig = capturedMeasReconfigs.front();
        const auto& measObjs = firstReconfig.measConfig.measObjectToAddModList;
        NS_TEST_ASSERT_MSG_EQ(
            measObjs.size(),
            1 + neighbourSpecs.size(),
            "Expected 1 serving + 6 unique neighbour MeasObjects (duplicate ignored)");

        std::map<uint32_t, std::vector<uint16_t>> observedBwsByArfcn;
        for (const auto& obj : measObjs)
        {
            observedBwsByArfcn[obj.measObjectEutra.carrierFreq].push_back(
                obj.measObjectEutra.allowedMeasBandwidth);
        }

        NS_TEST_ASSERT_MSG_EQ(observedBwsByArfcn[servingArfcn].size(),
                              1,
                              "Expected exactly one MeasObject for the serving carrier");
        if (!observedBwsByArfcn[servingArfcn].empty())
        {
            NS_TEST_ASSERT_MSG_EQ(observedBwsByArfcn[servingArfcn].front(),
                                  servingBw,
                                  "Serving carrier allowedMeasBandwidth mismatch");
        }

        for (const auto& [arfcn, expectedBw] : neighbourSpecs)
        {
            NS_TEST_EXPECT_MSG_EQ(observedBwsByArfcn[arfcn].size(),
                                  1,
                                  "Expected exactly one MeasObject for neighbour ARFCN " << arfcn);
            if (!observedBwsByArfcn[arfcn].empty())
            {
                NS_TEST_EXPECT_MSG_EQ(observedBwsByArfcn[arfcn].front(),
                                      expectedBw,
                                      "Neighbour ARFCN " << arfcn
                                                         << " allowedMeasBandwidth must preserve "
                                                            "uint16_t 100 kHz units without "
                                                            "uint8_t modulo-256 truncation");
            }
        }
    }

    NS_TEST_ASSERT_MSG_EQ(
        blockedTruncatedRealRrc,
        false,
        "AddNeighbourMeasFrequency() truncated allowedMeasBandwidth >= 30 MHz, which would cause "
        "NS_ABORT_MSG_IF in NrRrcAsn1Header::SerializeSupportedBandwidth() under Real RRC");
    NS_TEST_ASSERT_MSG_GT_OR_EQ(forwardedMeasReconfigCount,
                                1,
                                "Real RRC must serialize and send MeasConfig reconfiguration");
    NS_TEST_ASSERT_MSG_EQ(ueFinalState,
                          NrUeRrc::CONNECTED_NORMALLY,
                          "UE must decode Real RRC RrcConnectionReconfiguration with wideband "
                          "neighbour MeasObjects and reach CONNECTED_NORMALLY");

    // Verify ASN.1 PER round-trip on the captured RrcConnectionReconfiguration header
    // only when no truncated bandwidth was intercepted (otherwise SerializeSupportedBandwidth()
    // aborts via NS_ABORT_MSG_IF).
    if (!blockedTruncatedRealRrc && !capturedMeasReconfigs.empty())
    {
        NrRrcConnectionReconfigurationHeader txHeader;
        txHeader.SetMessage(capturedMeasReconfigs.front());
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(txHeader);
        NrRrcConnectionReconfigurationHeader rxHeader;
        pkt->RemoveHeader(rxHeader);

        std::map<uint32_t, uint16_t> decodedByArfcn;
        for (const auto& obj : rxHeader.GetMeasConfig().measObjectToAddModList)
        {
            decodedByArfcn[obj.measObjectEutra.carrierFreq] =
                obj.measObjectEutra.allowedMeasBandwidth;
        }
        NS_TEST_ASSERT_MSG_EQ(decodedByArfcn.size(),
                              1 + neighbourSpecs.size(),
                              "Decoded MeasObject count mismatch after ASN.1 round-trip");
        for (const auto& [arfcn, expectedBw] : neighbourSpecs)
        {
            NS_TEST_ASSERT_MSG_EQ(decodedByArfcn.count(arfcn),
                                  1,
                                  "Decoded MeasConfig missing neighbour ARFCN " << arfcn);
            NS_TEST_ASSERT_MSG_EQ(decodedByArfcn[arfcn],
                                  expectedBw,
                                  "Decoded allowedMeasBandwidth mismatch for ARFCN " << arfcn);
        }
    }
}

/**
 * @ingroup nr-test
 *
 * @brief End-to-end Real RRC inter-frequency handover between wideband
 *        50 MHz (500 x 100 kHz) and 100 MHz (1000 x 100 kHz) cells.
 *
 * Mirrors Ka-band NTN VSAT wideband neighbour measurements (50/100 MHz) where
 * uint8_t truncation (500 -> 244, 1000 -> 232) triggers an immediate NS_ABORT
 * in NrRrcAsn1Header::SerializeSupportedBandwidth() on the first Real RRC
 * RrcConnectionReconfiguration carrying MeasConfig. Verifies that both cells
 * preserve uint16_t allowedMeasBandwidth across initial reconfiguration, X2
 * HandoverPreparationInfo, and target HandoverCommand, and that handover and
 * post-handover downlink UDP traffic succeed cleanly under Real RRC.
 */
class NrWidebandInterFreqHandoverRealRrcTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrWidebandInterFreqHandoverRealRrcTestCase()
        : TestCase("Wideband inter-frequency handover (50 MHz and 100 MHz), real RRC")
    {
    }

  private:
    void DoRun() override;
};

void
NrWidebandInterFreqHandoverRealRrcTestCase::DoRun()
{
    uint32_t arfcn0 = 0;
    uint32_t arfcn1 = 0;
    uint16_t bw0 = 0;
    uint16_t bw1 = 0;
    uint16_t gnb1CellId = 0;
    uint16_t handoverCount = 0;
    uint16_t handoverTargetCell = 0;
    uint32_t rxOnSource = 0;
    uint32_t rxAtHandover = 0;
    uint32_t rxAtEnd = 0;
    uint32_t gnb0MeasReconfigCount = 0;
    uint32_t gnb0ForwardedReconfigCount = 0;
    uint32_t gnb0EncodedHoPrepCount = 0;
    uint32_t gnb1EncodedHoCmdMeasCount = 0;
    bool gnb0BlockedTruncated = false;
    bool gnb1BlockedTruncated = false;
    std::vector<NrRrcSap::RrcConnectionReconfiguration> gnb0CapturedReconfigs;
    std::vector<NrRrcSap::RrcConnectionReconfiguration> gnb1CapturedHoCmds;

    {
        struct HandoverTracker
        {
            uint16_t* count;      ///< Pointer to observed handover completion counter
            uint16_t* targetCell; ///< Pointer to observed handover target cell ID
            uint32_t* rxAtHo;     ///< Pointer to observed DL bytes at handover completion
            Ptr<PacketSink> sink; ///< Downlink packet sink on the UE
        };
        HandoverTracker hoTracker{&handoverCount, &handoverTargetCell, &rxAtHandover, nullptr};
        MeasConfigSpyGnbRrcSapUser spy0;
        MeasConfigSpyGnbRrcSapUser spy1;
        InterFreqTestGuard guard;
        guard.onExit.push_back([&]() {
            spy0.Detach();
            spy1.Detach();
            hoTracker.sink = nullptr;
        });

        Config::SetDefault("ns3::NrGnbPhy::TxPower", DoubleValue(40));
        Config::SetDefault("ns3::NrUePhy::TxPower", DoubleValue(23));
        Config::SetDefault("ns3::NrUePhy::EnableUplinkPowerControl", BooleanValue(false));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        nrHelper->SetHandoverAlgorithmType("ns3::NrA3RsrpHandoverAlgorithm");
        nrHelper->SetHandoverAlgorithmAttribute("Hysteresis", DoubleValue(1.5));
        nrHelper->SetHandoverAlgorithmAttribute("TimeToTrigger", TimeValue(MilliSeconds(64)));

        NodeContainer gnbNodes;
        gnbNodes.Create(2);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        Ptr<ListPositionAllocator> gnbPositionAlloc = CreateObject<ListPositionAllocator>();
        gnbPositionAlloc->Add(Vector(0.0, 0.0, 0.0));
        gnbPositionAlloc->Add(Vector(1000.0, 0.0, 0.0));
        MobilityHelper gnbMobility;
        gnbMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        gnbMobility.SetPositionAllocator(gnbPositionAlloc);
        gnbMobility.Install(gnbNodes);

        MobilityHelper ueMobility;
        ueMobility.SetMobilityModel("ns3::ConstantVelocityMobilityModel");
        ueMobility.Install(ueNodes);
        ueNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(100.0, 0.0, 0.0));
        ueNodes.Get(0)->GetObject<ConstantVelocityMobilityModel>()->SetVelocity(
            Vector(180.0, 0.0, 0.0));

        nrHelper->SetUeAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());
        nrHelper->SetGnbAntennaTypeId(IsotropicAntennaModel::GetTypeId().GetName());

        Ptr<NrChannelHelper> channelHelper = CreateObject<NrChannelHelper>();
        channelHelper->ConfigurePropagationFactory(FriisPropagationLossModel::GetTypeId());

        CcBwpCreator ccBwpCreator;

        // gNB0: 2.8 GHz, 50 MHz (500 in 100 kHz units).
        CcBwpCreator::SimpleOperationBandConf bandConf0(2.8e9, 50e6, static_cast<uint8_t>(1));
        OperationBandInfo band0 = ccBwpCreator.CreateOperationBandContiguousCc(bandConf0);
        channelHelper->AssignChannelsToBands({band0});
        BandwidthPartInfoPtrVector bwps0 = CcBwpCreator::GetAllBwps({band0});

        // gNB1: 3.5 GHz, 100 MHz (1000 in 100 kHz units).
        CcBwpCreator::SimpleOperationBandConf bandConf1(3.5e9, 100e6, static_cast<uint8_t>(1));
        OperationBandInfo band1 = ccBwpCreator.CreateOperationBandContiguousCc(bandConf1);
        channelHelper->AssignChannelsToBands({band1});
        BandwidthPartInfoPtrVector bwps1 = CcBwpCreator::GetAllBwps({band1});

        NetDeviceContainer gnbDevices;
        gnbDevices.Add(nrHelper->InstallGnbDevice(gnbNodes.Get(0), bwps0));
        gnbDevices.Add(nrHelper->InstallGnbDevice(gnbNodes.Get(1), bwps1));
        NetDeviceContainer ueDevices =
            nrHelper->InstallUeDevice(ueNodes.Get(0), {bwps0.front(), bwps1.front()});

        NrHelper::GetGnbPhy(gnbDevices.Get(0), 0)->SetAttribute("Numerology", UintegerValue(1));
        NrHelper::GetGnbPhy(gnbDevices.Get(1), 0)->SetAttribute("Numerology", UintegerValue(1));

        nrHelper->AssignStreams({.gnbDevs = gnbDevices, .ueDevs = ueDevices});

        Ptr<NrGnbNetDevice> gnb0 = gnbDevices.Get(0)->GetObject<NrGnbNetDevice>();
        Ptr<NrGnbNetDevice> gnb1 = gnbDevices.Get(1)->GetObject<NrGnbNetDevice>();
        gnb1CellId = gnb1->GetCellId();

        arfcn0 = gnb0->GetBwpArfcn(0);
        arfcn1 = gnb1->GetBwpArfcn(0);
        bw0 = gnb0->GetBwpDlBandwidth(0);
        bw1 = gnb1->GetBwpDlBandwidth(0);
        gnb0->GetRrc()->AddNeighbourMeasFrequency(arfcn1, bw1);
        gnb1->GetRrc()->AddNeighbourMeasFrequency(arfcn0, bw0);

        spy0.expectedBwByArfcn = {{arfcn0, bw0}, {arfcn1, bw1}};
        spy1.expectedBwByArfcn = {{arfcn0, bw0}, {arfcn1, bw1}};
        spy0.Attach(gnb0->GetRrc());
        spy1.Attach(gnb1->GetRrc());

        NodeContainer remoteHostContainer;
        remoteHostContainer.Create(1);
        Ptr<Node> remoteHost = remoteHostContainer.Get(0);
        InternetStackHelper internet;
        internet.Install(remoteHostContainer);

        PointToPointHelper p2ph;
        p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
        p2ph.SetDeviceAttribute("Mtu", UintegerValue(1500));
        p2ph.SetChannelAttribute("Delay", TimeValue(Seconds(0.010)));
        NetDeviceContainer internetDevices = p2ph.Install(epcHelper->GetPgwNode(), remoteHost);
        Ipv4AddressHelper ipv4h;
        ipv4h.SetBase("1.0.0.0", "255.0.0.0");
        ipv4h.Assign(internetDevices);

        Ipv4StaticRoutingHelper ipv4RoutingHelper;
        Ptr<Ipv4StaticRouting> remoteHostStaticRouting =
            ipv4RoutingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>());
        remoteHostStaticRouting->AddNetworkRouteTo(Ipv4Address("7.0.0.0"),
                                                   Ipv4Mask("255.0.0.0"),
                                                   1);

        internet.Install(ueNodes);
        Ipv4InterfaceContainer ueIpIfaces =
            epcHelper->AssignUeIpv4Address(NetDeviceContainer(ueDevices));

        nrHelper->AttachToGnb(ueDevices.Get(0), gnbDevices.Get(0));

        uint16_t dlPort = 10000;
        UdpClientHelper dlClientHelper(ueIpIfaces.GetAddress(0), dlPort);
        dlClientHelper.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        dlClientHelper.SetAttribute("MaxPackets", UintegerValue(1000000));
        dlClientHelper.SetAttribute("PacketSize", UintegerValue(100));
        ApplicationContainer clientApps = dlClientHelper.Install(remoteHost);

        PacketSinkHelper dlPacketSinkHelper("ns3::UdpSocketFactory",
                                            InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        ApplicationContainer sinkApps = dlPacketSinkHelper.Install(ueNodes.Get(0));
        Ptr<PacketSink> dlSink = sinkApps.Get(0)->GetObject<PacketSink>();

        NrQosFlow flow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
        Ptr<NrQosRule> rule = Create<NrQosRule>();
        NrQosRule::PacketFilter dlpf;
        dlpf.localPortStart = dlPort;
        dlpf.localPortEnd = dlPort;
        rule->Add(dlpf);
        nrHelper->ActivateDedicatedQosFlow(ueDevices.Get(0), flow, rule);

        clientApps.Start(MilliSeconds(50));
        sinkApps.Start(MilliSeconds(40));

        nrHelper->AddX2Interface(gnbNodes);

        hoTracker.sink = dlSink;
        auto hoCb = MakeBoundCallback(
            +[](HandoverTracker* tracker, uint64_t /*imsi*/, uint16_t cellId, uint16_t /*rnti*/) {
                ++(*tracker->count);
                *tracker->targetCell = cellId;
                if (tracker->sink)
                {
                    *tracker->rxAtHo = tracker->sink->GetTotalRx();
                }
            },
            &hoTracker);
        gnb0->GetRrc()->TraceConnectWithoutContext("HandoverEndOk", hoCb);
        gnb1->GetRrc()->TraceConnectWithoutContext("HandoverEndOk", hoCb);

        Simulator::Schedule(MilliSeconds(800), [&]() { rxOnSource = dlSink->GetTotalRx(); });

        Simulator::Stop(Seconds(5));
        Simulator::Run();

        rxAtEnd = dlSink->GetTotalRx();
        gnb0MeasReconfigCount = spy0.measConfigReconfigCount;
        gnb0ForwardedReconfigCount = spy0.forwardedMeasReconfigCount;
        gnb0EncodedHoPrepCount = spy0.encodedHoPrepCount;
        gnb1EncodedHoCmdMeasCount = spy1.encodedHoCmdMeasCount;
        gnb0BlockedTruncated = spy0.blockedTruncatedRealRrc;
        gnb1BlockedTruncated = spy1.blockedTruncatedRealRrc;
        gnb0CapturedReconfigs = std::move(spy0.capturedMeasReconfigs);
        gnb1CapturedHoCmds = std::move(spy1.capturedHoCmds);
    }

    NS_TEST_ASSERT_MSG_EQ(bw0, 500, "gNB0 50 MHz BWP must report 500 (100 kHz units)");
    NS_TEST_ASSERT_MSG_EQ(bw1, 1000, "gNB1 100 MHz BWP must report 1000 (100 kHz units)");
    NS_TEST_ASSERT_MSG_NE(arfcn0, arfcn1, "Source and target cells must use different ARFCNs");
    NS_TEST_ASSERT_MSG_GT_OR_EQ(gnb0MeasReconfigCount,
                                1,
                                "gNB0 must emit RrcConnectionReconfiguration carrying MeasConfig");

    uint16_t observedGnb0NeighbourBw = 0;
    bool foundGnb0Neighbour = false;
    if (!gnb0CapturedReconfigs.empty())
    {
        for (const auto& obj : gnb0CapturedReconfigs.front().measConfig.measObjectToAddModList)
        {
            if (obj.measObjectEutra.carrierFreq == arfcn1)
            {
                observedGnb0NeighbourBw = obj.measObjectEutra.allowedMeasBandwidth;
                foundGnb0Neighbour = true;
                break;
            }
        }
    }
    NS_TEST_ASSERT_MSG_EQ(foundGnb0Neighbour,
                          true,
                          "gNB0 MeasConfig must contain neighbour MeasObject for gNB1 ARFCN");
    NS_TEST_ASSERT_MSG_EQ(observedGnb0NeighbourBw,
                          bw1,
                          "gNB0 neighbour allowedMeasBandwidth must be 1000 (100 MHz), not "
                          "truncated modulo 256 (232)");
    NS_TEST_ASSERT_MSG_EQ(
        gnb0BlockedTruncated,
        false,
        "gNB0 Real RRC MeasConfig carried a truncated bandwidth (would NS_ABORT)");
    NS_TEST_ASSERT_MSG_EQ(
        gnb1BlockedTruncated,
        false,
        "gNB1 Real RRC HandoverCommand MeasConfig carried a truncated bandwidth (would NS_ABORT)");
    NS_TEST_ASSERT_MSG_GT_OR_EQ(gnb0ForwardedReconfigCount,
                                1,
                                "gNB0 must forward MeasConfig reconfiguration through Real RRC");
    NS_TEST_ASSERT_MSG_GT_OR_EQ(
        gnb0EncodedHoPrepCount,
        1,
        "gNB0 must encode HandoverPreparationInfo with wideband MeasConfig");
    NS_TEST_ASSERT_MSG_GT_OR_EQ(gnb1EncodedHoCmdMeasCount,
                                1,
                                "gNB1 must encode HandoverCommand with wideband MeasConfig");

    uint16_t observedGnb1NeighbourBw = 0;
    bool foundGnb1Neighbour = false;
    if (!gnb1CapturedHoCmds.empty())
    {
        for (const auto& obj : gnb1CapturedHoCmds.front().measConfig.measObjectToAddModList)
        {
            if (obj.measObjectEutra.carrierFreq == arfcn0)
            {
                observedGnb1NeighbourBw = obj.measObjectEutra.allowedMeasBandwidth;
                foundGnb1Neighbour = true;
                break;
            }
        }
    }
    NS_TEST_ASSERT_MSG_EQ(foundGnb1Neighbour,
                          true,
                          "gNB1 HandoverCommand MeasConfig must contain neighbour gNB0 ARFCN");
    NS_TEST_ASSERT_MSG_EQ(observedGnb1NeighbourBw,
                          bw0,
                          "gNB1 neighbour allowedMeasBandwidth must be 500 (50 MHz), not "
                          "truncated modulo 256 (244)");

    NS_TEST_ASSERT_MSG_GT_OR_EQ(handoverCount,
                                1,
                                "Wideband 50 MHz -> 100 MHz Real RRC inter-frequency handover "
                                "did not complete");
    NS_TEST_ASSERT_MSG_EQ(handoverTargetCell,
                          gnb1CellId,
                          "Handover target must be the 100 MHz neighbour cell");
    NS_TEST_ASSERT_MSG_GT(rxOnSource,
                          0,
                          "No downlink UDP data received on the 50 MHz source cell before HO");
    NS_TEST_ASSERT_MSG_GT(rxAtEnd,
                          rxAtHandover,
                          "No downlink UDP data delivered on the 100 MHz target cell after HO");
    NS_TEST_ASSERT_MSG_GT_OR_EQ(rxAtEnd - rxAtHandover,
                                500,
                                "Insufficient sustained downlink UDP traffic on the 100 MHz "
                                "target cell after Real RRC inter-frequency handover");
}

/**
 * @ingroup nr-test
 *
 * @brief NR inter-frequency handover test suite.
 *
 * Validates connected-mode handover between two cells operating on different
 * carrier frequencies (ARFCNs), including the inter-numerology case, driven by
 * the A3-RSRP handover algorithm, as well as wideband (>= 30 MHz) neighbour
 * measurement frequency preservation under Real RRC.
 */
class NrInterFreqHandoverTestSuite : public TestSuite
{
  public:
    NrInterFreqHandoverTestSuite();
};

NrInterFreqHandoverTestSuite::NrInterFreqHandoverTestSuite()
    : TestSuite("nr-inter-freq-handover", Type::SYSTEM)
{
    // useIdealRrc, interNumerology.
    // Each case drives a measurement-triggered inter-frequency handover and
    // verifies the control-plane handover, the pre-handover data plane, and
    // sustained end-to-end downlink data continuity on the target cell after
    // the inter-BWP re-tune. All four combinations are exercised:
    // same-numerology and inter-numerology, each under both the ideal and the
    // real RRC protocol.
    AddTestCase(new NrInterFreqHandoverTestCase(true, false), Duration::QUICK);
    AddTestCase(new NrInterFreqHandoverTestCase(false, false), Duration::QUICK);
    AddTestCase(new NrInterFreqHandoverTestCase(true, true), Duration::QUICK);
    AddTestCase(new NrInterFreqHandoverTestCase(false, true), Duration::QUICK);
    AddTestCase(new NrNeighbourMeasFreqWidebandConfigTestCase(), Duration::QUICK);
    AddTestCase(new NrWidebandInterFreqHandoverRealRrcTestCase(), Duration::QUICK);
}

/**
 * @ingroup nr-test
 * Static variable for test initialization.
 */
static NrInterFreqHandoverTestSuite g_nrInterFreqHandoverTestSuiteInstance;
