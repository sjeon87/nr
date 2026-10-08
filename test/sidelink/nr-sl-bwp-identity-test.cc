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

#include <functional>
#include <list>
#include <memory>
#include <set>
#include <vector>

/**
 * @file
 * @ingroup nr-test
 *
 * Tests that a sidelink bandwidth part is identified by its frequency and
 * that a sidelink UE is identified by its IMSI-derived identity, independently
 * of the index of the bandwidth part in the UE:
 *
 * - sl-cross-index-interop: a UE with Uu at index 0 and sidelink at index 1
 *   exchanges unicast data with HARQ feedback with a sidelink-only UE
 *   (sidelink at index 0) using one shared preconfiguration.
 * - sl-rx-band-filter: two UE pairs on non-overlapping sidelink bandwidth
 *   parts of one channel do not process each other's PSCCH, PSSCH or PSFCH,
 *   a PSFCH signal whose received PSD is all zero is ignored, and a signal
 *   from a non-NR transmitter is received without error.
 * - sl-rnti-unique: an in-coverage UE whose Uu RNTI equals the IMSI-derived
 *   identity of an out-of-coverage UE still uses its own identity on the
 *   sidelink, and keeps the gNB RNTI on Uu.
 * - sl-uu-pc5-lookups: in the scenario of sl-cross-index-interop, with a
 *   Uu-only UE added, the sidelink MAC and PHY of each UE are found by the
 *   sidelink frequency, and the MCS controller and the scheduler's lookup of
 *   other UEs' grants use the sidelink BWP of each UE.
 */

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlBwpIdentityTest");

namespace
{

constexpr uint16_t SL_NUMEROLOGY = 2;                  ///< Sidelink numerology
constexpr double SL_BANDWIDTH = 40e6;                  ///< Sidelink bandwidth, Hz
constexpr double SL_TX_POWER = 23;                     ///< Sidelink transmit power, dBm
constexpr double INTER_UE_DISTANCE = 20;               ///< Distance between the UEs of a pair, m
constexpr uint32_t PACKET_SIZE = 200;                  ///< Application packet size, bytes
const Time PACKET_INTERVAL = MilliSeconds(20);         ///< Application packet interval
const Time BEARER_ACTIVATION_TIME = MilliSeconds(100); ///< Bearer and traffic start time
const Time TRAFFIC_TIME = MilliSeconds(300);           ///< Duration of the application traffic
const Time DRAIN_TIME = MilliSeconds(50); ///< Extra time after traffic stops for delivery

/**
 * Count a transmitted packet.
 *
 * @param counter the counter to increment
 * @param p the packet
 */
void
CountTx(uint32_t* counter, Ptr<const Packet> p)
{
    (*counter)++;
}

/**
 * Count a received packet.
 *
 * @param counter the counter to increment
 * @param p the packet
 * @param from the sender address
 */
void
CountRx(uint32_t* counter, Ptr<const Packet> p, const Address& from)
{
    (*counter)++;
}

/**
 * Record the transmitter identity of a PSCCH reception.
 *
 * @param txRntis the set to add the identity to
 * @param params the trace parameters
 */
void
RecordPscchRx(std::set<uint16_t>* txRntis, const SlRxCtrlPacketTraceParams params)
{
    txRntis->insert(params.m_txRnti);
}

/**
 * Record the transmitter identity of a PSSCH reception.
 *
 * @param txRntis the set to add the identity to
 * @param params the trace parameters
 */
void
RecordPsschRx(std::set<uint16_t>* txRntis, const SlRxDataPacketTraceParams params)
{
    txRntis->insert(params.m_txRnti);
}

/**
 * Record a received HARQ feedback.
 *
 * @param acks the ACK counter to increment when the feedback is an ACK
 * @param harqInfo the feedback
 */
void
RecordHarqFeedback(uint32_t* acks, const SlHarqInfo& harqInfo)
{
    if (harqInfo.IsReceivedOk())
    {
        (*acks)++;
    }
}

/**
 * Count an SINR estimate of an MCS controller.
 *
 * @param counter the counter to increment
 * @param dstL2Id the destination L2 ID
 * @param unfilteredSinrDb the unfiltered SINR, dB
 * @param filteredSinrDb the filtered SINR, dB
 * @param sinrOffsetDb the SINR offset, dB
 * @param sinrEstimateDb the SINR estimate, dB
 */
void
CountSinrEstimate(uint32_t* counter,
                  uint32_t dstL2Id,
                  double unfilteredSinrDb,
                  double filteredSinrDb,
                  double sinrOffsetDb,
                  double sinrEstimateDb)
{
    (*counter)++;
}

} // namespace

/**
 * @ingroup nr-test
 *
 * Base class with the scenario building blocks shared by the test cases.
 */
class NrSlBwpIdentityTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     *
     * @param name test case name
     */
    NrSlBwpIdentityTestCase(std::string name);

  protected:
    /**
     * Packet counters of one unicast flow.
     */
    struct FlowStats
    {
        uint32_t tx{0}; ///< Transmitted packets
        uint32_t rx{0}; ///< Received packets
    };

    void DoTeardown() override;

    /**
     * Create a bandwidth part description.
     *
     * @param centerFrequency the center frequency, Hz
     * @param bandwidth the bandwidth, Hz
     * @param channel the spectrum channel
     * @return the bandwidth part description
     */
    BandwidthPartInfoPtr MakeBwp(double centerFrequency,
                                 double bandwidth,
                                 Ptr<SpectrumChannel> channel) const;

    /**
     * Create a spectrum channel with the sidelink propagation model.
     *
     * @tparam T the SpectrumChannel subclass to create
     * @param frequency the frequency of the propagation loss model, Hz
     * @return the channel
     */
    template <class T>
    Ptr<SpectrumChannel> MakeSlChannel(double frequency) const;

    /**
     * Apply the sidelink configuration common to all test cases to a new helper.
     *
     * @param helper the sidelink helper
     */
    void ConfigureSlHelper(Ptr<NrSlHelper> helper) const;

    /**
     * Build a sidelink preconfiguration with one carrier and one bandwidth part.
     *
     * @param slCenterFrequency the center frequency of the sidelink bandwidth part, Hz
     * @return the preconfiguration
     */
    NrSlRrcSap::SidelinkPreconfigNr MakePreconfiguration(double slCenterFrequency) const;

    /**
     * Activate a unicast bearer with HARQ feedback between two UEs and install
     * a constant rate flow from the first to the second.
     *
     * @param helper the sidelink helper
     * @param txDev the transmitting UE device
     * @param rxDev the receiving UE device
     * @param rxAddress the IPv4 address of the receiving UE
     * @param port the UDP port of the flow
     * @param stats the counters updated by the flow
     * @param start the bearer activation and traffic start time
     */
    void InstallUnicastFlow(Ptr<NrSlHelper> helper,
                            Ptr<NetDevice> txDev,
                            Ptr<NetDevice> rxDev,
                            Ipv4Address rxAddress,
                            uint16_t port,
                            FlowStats& stats,
                            Time start = BEARER_ACTIVATION_TIME);

    /**
     * Check that a flow transmitted packets and that all of them were received.
     *
     * @param stats the flow counters
     * @param label the flow label for the messages
     */
    void CheckDelivery(const FlowStats& stats, const std::string& label);

    /**
     * Get the sidelink identity of a UE.
     *
     * @param dev the UE device
     * @return the sidelink identity
     */
    static uint16_t GetSlUeIdentity(Ptr<NetDevice> dev);

    /**
     * Get the sidelink spectrum PHY of a UE.
     *
     * @param dev the UE device
     * @param bwpId the index of the sidelink bandwidth part
     * @return the sidelink spectrum PHY
     */
    static Ptr<NrSlSpectrumPhy> GetSlSpectrumPhy(Ptr<NetDevice> dev, uint8_t bwpId);

    /**
     * Get the sidelink HARQ entity of a UE.
     *
     * @param dev the UE device
     * @param bwpId the index of the sidelink bandwidth part
     * @return the sidelink HARQ entity
     */
    static Ptr<NrSlUeMacHarq> GetSlHarq(Ptr<NetDevice> dev, uint8_t bwpId);

    std::vector<BandwidthPartInfoPtr> m_bwps; ///< Bandwidth parts of the scenario
};

NrSlBwpIdentityTestCase::NrSlBwpIdentityTestCase(std::string name)
    : TestCase(name)
{
}

void
NrSlBwpIdentityTestCase::DoTeardown()
{
    Simulator::Destroy();
    m_bwps.clear();
}

BandwidthPartInfoPtr
NrSlBwpIdentityTestCase::MakeBwp(double centerFrequency,
                                 double bandwidth,
                                 Ptr<SpectrumChannel> channel) const
{
    auto bwpInfo = std::make_unique<BandwidthPartInfo>();
    bwpInfo->m_centralFrequency = centerFrequency;
    bwpInfo->m_lowerFrequency = centerFrequency - bandwidth / 2;
    bwpInfo->m_higherFrequency = centerFrequency + bandwidth / 2;
    bwpInfo->m_channelBandwidth = bandwidth;
    bwpInfo->SetChannel(channel);
    return bwpInfo;
}

template <class T>
Ptr<SpectrumChannel>
NrSlBwpIdentityTestCase::MakeSlChannel(double frequency) const
{
    auto channel = CreateObject<T>();
    auto lossModel = CreateObject<ThreeGppV2vUrbanPropagationLossModel>();
    lossModel->SetAttribute("ShadowingEnabled", BooleanValue(false));
    lossModel->SetChannelConditionModel(CreateObject<AlwaysLosChannelConditionModel>());
    lossModel->SetFrequency(frequency);
    channel->AddPropagationLossModel(lossModel);
    return channel;
}

void
NrSlBwpIdentityTestCase::ConfigureSlHelper(Ptr<NrSlHelper> helper) const
{
    helper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    helper->SetPc5PhyAttribute("TxPower", DoubleValue(SL_TX_POWER));
    helper->SetPc5MacAttribute("EnableSensing", BooleanValue(false));
    helper->SetPc5MacAttribute("T1", UintegerValue(2));
    helper->SetPc5MacAttribute("T2", UintegerValue(33));
    helper->SetPc5MacAttribute("ActivePoolId", UintegerValue(0));
    helper->SetUeBwpManagerTypeId(TypeId::LookupByName("ns3::NrSlBwpManagerUe"));
    helper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    helper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(14));
}

NrSlRrcSap::SidelinkPreconfigNr
NrSlBwpIdentityTestCase::MakePreconfiguration(double slCenterFrequency) const
{
    auto factory = CreateObject<NrSlPreconfigurationFactory>();
    factory->SetAttribute("Numerology", UintegerValue(SL_NUMEROLOGY));
    factory->SetAttribute("TddPattern", StringValue("DL|DL|DL|F|UL|UL|UL|UL|UL|UL|"));
    factory->SetAttribute("TimeResource", StringValue("111111000111"));
    factory->SetAttribute("SubchannelSize", UintegerValue(50));
    factory->SetAttribute("PsfchPeriod", UintegerValue(4));
    factory->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
    return factory->Create(slCenterFrequency, SL_BANDWIDTH);
}

void
NrSlBwpIdentityTestCase::InstallUnicastFlow(Ptr<NrSlHelper> helper,
                                            Ptr<NetDevice> txDev,
                                            Ptr<NetDevice> rxDev,
                                            Ipv4Address rxAddress,
                                            uint16_t port,
                                            FlowStats& stats,
                                            Time start)
{
    SidelinkInfo slInfo;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_harqEnabled = true;
    slInfo.m_pdb = Seconds(0);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = DynamicCast<NrUeNetDevice>(rxDev)->GetImsi();
    slInfo.m_priority = 1;
    slInfo.m_rri = PACKET_INTERVAL;
    auto rule =
        Create<NrSlQosRule>(NrSlQosRule::BearerType::BIDIRECTIONAL, rxAddress, port, slInfo);
    helper->ActivateNrSlBearer(start, NetDeviceContainer(txDev, rxDev), rule);

    OnOffHelper client("ns3::UdpSocketFactory", InetSocketAddress(rxAddress, port));
    uint64_t bitsPerSecond = PACKET_SIZE * 8 * 1000 / PACKET_INTERVAL.GetMilliSeconds();
    client.SetConstantRate(DataRate(bitsPerSecond), PACKET_SIZE);
    auto clientApps = client.Install(txDev->GetNode());
    clientApps.Start(start);
    clientApps.Stop(start + TRAFFIC_TIME);
    clientApps.Get(0)->TraceConnectWithoutContext("Tx", MakeBoundCallback(&CountTx, &stats.tx));

    PacketSinkHelper sink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), port));
    auto sinkApps = sink.Install(rxDev->GetNode());
    sinkApps.Start(start);
    sinkApps.Get(0)->TraceConnectWithoutContext("Rx", MakeBoundCallback(&CountRx, &stats.rx));
}

void
NrSlBwpIdentityTestCase::CheckDelivery(const FlowStats& stats, const std::string& label)
{
    NS_LOG_INFO(label << ": Tx " << stats.tx << " Rx " << stats.rx);
    NS_TEST_EXPECT_MSG_GT(stats.tx, 0, label << ": no packets transmitted");
    NS_TEST_EXPECT_MSG_EQ(stats.rx, stats.tx, label << ": not all packets received");
}

uint16_t
NrSlBwpIdentityTestCase::GetSlUeIdentity(Ptr<NetDevice> dev)
{
    auto rrc = DynamicCast<NrSlUeRrc>(DynamicCast<NrUeNetDevice>(dev)->GetRrc());
    NS_ABORT_MSG_IF(!rrc, "UE has no sidelink RRC");
    return rrc->GetSlUeIdentity();
}

Ptr<NrSlSpectrumPhy>
NrSlBwpIdentityTestCase::GetSlSpectrumPhy(Ptr<NetDevice> dev, uint8_t bwpId)
{
    auto phy = DynamicCast<NrUeNetDevice>(dev)->GetPhy(bwpId);
    auto spectrumPhy = DynamicCast<NrSlSpectrumPhy>(phy->GetSpectrumPhy());
    NS_ABORT_MSG_IF(!spectrumPhy, "Bandwidth part " << +bwpId << " has no sidelink spectrum PHY");
    return spectrumPhy;
}

Ptr<NrSlUeMacHarq>
NrSlBwpIdentityTestCase::GetSlHarq(Ptr<NetDevice> dev, uint8_t bwpId)
{
    auto mac = DynamicCast<NrUeNetDevice>(dev)->GetMac(bwpId);
    PointerValue v;
    mac->GetAttribute("NrSlUeMacHarq", v);
    return v.Get<NrSlUeMacHarq>();
}

/**
 * @ingroup nr-test
 *
 * A UE with a Uu bandwidth part at index 0 and a sidelink bandwidth part at
 * index 1 sends unicast data with HARQ feedback to a sidelink-only UE whose
 * sidelink bandwidth part is at index 0.  Both UEs use one preconfiguration.
 * All packets must be delivered and the transmitter must receive HARQ ACKs.
 */
class NrSlCrossIndexInteropTestCase : public NrSlBwpIdentityTestCase
{
  public:
    NrSlCrossIndexInteropTestCase();

  private:
    void DoRun() override;
};

NrSlCrossIndexInteropTestCase::NrSlCrossIndexInteropTestCase()
    : NrSlBwpIdentityTestCase("sl-cross-index-interop")
{
}

void
NrSlCrossIndexInteropTestCase::DoRun()
{
    const double uuFrequency = 3.5e9;
    const double slFrequency = 5.89e9;
    const uint8_t uuPc5SlBwpId = 1;

    NodeContainer uuPc5UeNode;
    uuPc5UeNode.Create(1);
    NodeContainer slOnlyUeNode;
    slOnlyUeNode.Create(1);
    NodeContainer ueNodes(uuPc5UeNode, slOnlyUeNode);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    auto positionAlloc = CreateObject<ListPositionAllocator>();
    positionAlloc->Add(Vector(0, 0, 1.5));
    positionAlloc->Add(Vector(INTER_UE_DISTANCE, 0, 1.5));
    mobility.SetPositionAllocator(positionAlloc);
    mobility.Install(ueNodes);

    // The Uu bandwidth part is not attached to any gNB; it only occupies index 0
    auto uuChannel = CreateObject<SingleModelSpectrumChannel>();
    m_bwps.push_back(MakeBwp(uuFrequency, 20e6, uuChannel));
    auto slChannel = MakeSlChannel<SingleModelSpectrumChannel>(slFrequency);
    m_bwps.push_back(MakeBwp(slFrequency, SL_BANDWIDTH, slChannel));
    BandwidthPartInfoPtrVector uuPc5Bwps(m_bwps.begin(), m_bwps.end());
    BandwidthPartInfoPtrVector slOnlyBwps(m_bwps.begin() + 1, m_bwps.end());

    auto helper = CreateObject<NrSlHelper>();
    ConfigureSlHelper(helper);

    auto preconfig = MakePreconfiguration(slFrequency);
    NetDeviceContainer ueDevs =
        helper->InstallUuPc5UeDevice(uuPc5UeNode, uuPc5Bwps, {uuPc5SlBwpId}, preconfig);
    ueDevs.Add(helper->InstallPc5UeDevice(slOnlyUeNode, slOnlyBwps, preconfig));
    helper->AssignStreams(ueDevs, 1000);

    InternetStackHelper internet;
    internet.Install(ueNodes);
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(ueDevs);

    FlowStats stats;
    InstallUnicastFlow(helper, ueDevs.Get(0), ueDevs.Get(1), ueIpIface.GetAddress(1), 8000, stats);

    uint32_t acks = 0;
    GetSlHarq(ueDevs.Get(0), uuPc5SlBwpId)
        ->TraceConnectWithoutContext("HarqFeedbackReceived",
                                     MakeBoundCallback(&RecordHarqFeedback, &acks));

    Simulator::Stop(BEARER_ACTIVATION_TIME + TRAFFIC_TIME + DRAIN_TIME);
    Simulator::Run();

    CheckDelivery(stats, "Uu+PC5 UE to SL-only UE");
    NS_TEST_EXPECT_MSG_GT(acks, 0, "Uu+PC5 UE received no HARQ ACK from the SL-only UE");
}

/**
 * @ingroup nr-test
 *
 * Two UE pairs use non-overlapping sidelink bandwidth parts of one channel,
 * each pair with its own preconfiguration and a unicast flow with HARQ
 * feedback.  Every UE must process PSCCH, PSSCH and PSFCH from its own pair
 * only, a PSFCH signal whose received PSD is all zero must be ignored, and a
 * signal from a non-NR transmitter must be received without error.
 */
class NrSlRxBandFilterTestCase : public NrSlBwpIdentityTestCase
{
  public:
    NrSlRxBandFilterTestCase();

  private:
    /**
     * Receptions recorded at one UE.
     */
    struct RxRecord
    {
        std::set<uint16_t> pscchTxRntis;   ///< Transmitter identities of received PSCCH
        std::set<uint16_t> psschTxRntis;   ///< Transmitter identities of received PSSCH
        std::set<uint32_t> psfchSenderIds; ///< Node ids of received PSFCH
    };

    void DoRun() override;

    /**
     * Deliver a PSFCH signal with an all-zero received PSD to a sidelink
     * spectrum PHY, as the channel does for a transmission on an overlapping
     * spectrum model that leaves no power in this bandwidth part.
     *
     * @param rxPhy the receiving sidelink spectrum PHY
     * @param txPhy the sidelink spectrum PHY reported as the transmitter
     */
    static void InjectZeroPsdPsfch(Ptr<NrSlSpectrumPhy> rxPhy, Ptr<NrSlSpectrumPhy> txPhy);

    /**
     * Deliver a signal from a non-NR transmitter, with power in every
     * resource block, to a sidelink spectrum PHY.
     *
     * @param rxPhy the receiving sidelink spectrum PHY
     * @param txPhy the non-NR transmitter
     */
    static void InjectNonNrSignal(Ptr<NrSlSpectrumPhy> rxPhy, Ptr<SpectrumPhy> txPhy);
};

NrSlRxBandFilterTestCase::NrSlRxBandFilterTestCase()
    : NrSlBwpIdentityTestCase("sl-rx-band-filter")
{
}

void
NrSlRxBandFilterTestCase::InjectZeroPsdPsfch(Ptr<NrSlSpectrumPhy> rxPhy, Ptr<NrSlSpectrumPhy> txPhy)
{
    SlHarqInfo harqInfo;
    harqInfo.m_harqStatus = SlHarqInfo::ACK;
    auto feedback = Create<NrSlHarqFeedbackMessage>();
    feedback->SetSlHarqFeedback(harqInfo);

    auto params = Create<NrSpectrumSignalParametersSlFeedback>();
    params->psd = Create<SpectrumValue>(rxPhy->GetRxSpectrumModel());
    params->duration = MicroSeconds(18);
    params->txPhy = txPhy;
    params->nodeId = txPhy->GetDevice()->GetNode()->GetId();
    params->feedbackList.push_back(feedback);
    rxPhy->StartRx(params);
}

void
NrSlRxBandFilterTestCase::InjectNonNrSignal(Ptr<NrSlSpectrumPhy> rxPhy, Ptr<SpectrumPhy> txPhy)
{
    auto params = Create<SpectrumSignalParameters>();
    auto psd = Create<SpectrumValue>(rxPhy->GetRxSpectrumModel());
    *psd = 1e-20;
    params->psd = psd;
    params->duration = MicroSeconds(100);
    params->txPhy = txPhy;
    rxPhy->StartRx(params);
}

void
NrSlRxBandFilterTestCase::DoRun()
{
    const std::vector<double> slFrequencies = {5.87e9, 5.91e9};
    const uint8_t slBwpId = 0;
    const Time injectionTime = MilliSeconds(50);

    // Pair p is nodes 2p (transmitter) and 2p + 1 (receiver), 1 km from the other pair
    NodeContainer ueNodes;
    ueNodes.Create(4);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    auto positionAlloc = CreateObject<ListPositionAllocator>();
    for (uint32_t i = 0; i < ueNodes.GetN(); i++)
    {
        positionAlloc->Add(Vector((i % 2) * INTER_UE_DISTANCE, (i / 2) * 1000.0, 1.5));
    }
    mobility.SetPositionAllocator(positionAlloc);
    mobility.Install(ueNodes);

    auto channel = MakeSlChannel<MultiModelSpectrumChannel>(5.89e9);
    for (auto frequency : slFrequencies)
    {
        m_bwps.push_back(MakeBwp(frequency, SL_BANDWIDTH, channel));
    }

    auto helper = CreateObject<NrSlHelper>();
    ConfigureSlHelper(helper);

    NetDeviceContainer ueDevs;
    std::vector<NetDeviceContainer> pairDevs(slFrequencies.size());
    for (std::size_t p = 0; p < slFrequencies.size(); p++)
    {
        NodeContainer pairNodes;
        pairNodes.Add(ueNodes.Get(2 * p));
        pairNodes.Add(ueNodes.Get(2 * p + 1));
        BandwidthPartInfoPtrVector pairBwps(m_bwps.begin() + p, m_bwps.begin() + p + 1);
        pairDevs[p] =
            helper->InstallPc5UeDevice(pairNodes, pairBwps, MakePreconfiguration(slFrequencies[p]));
        ueDevs.Add(pairDevs[p]);
    }
    helper->AssignStreams(ueDevs, 1000);

    InternetStackHelper internet;
    internet.Install(ueNodes);
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(ueDevs);

    std::vector<FlowStats> stats(slFrequencies.size());
    for (std::size_t p = 0; p < slFrequencies.size(); p++)
    {
        InstallUnicastFlow(helper,
                           pairDevs[p].Get(0),
                           pairDevs[p].Get(1),
                           ueIpIface.GetAddress(2 * p + 1),
                           static_cast<uint16_t>(8000 + p),
                           stats[p]);
    }

    // Indexed like ueDevs: pair p is records 2p (transmitter) and 2p + 1 (receiver)
    std::vector<RxRecord> records(ueDevs.GetN());
    for (uint32_t i = 0; i < ueDevs.GetN(); i++)
    {
        auto spectrumPhy = GetSlSpectrumPhy(ueDevs.Get(i), slBwpId);
        spectrumPhy->TraceConnectWithoutContext(
            "RxPscchTraceUe",
            MakeBoundCallback(&RecordPscchRx, &records[i].pscchTxRntis));
        spectrumPhy->TraceConnectWithoutContext(
            "RxPsschTraceUe",
            MakeBoundCallback(&RecordPsschRx, &records[i].psschTxRntis));
        // There is no PSFCH trace: record the senders in front of the PHY callback
        auto slPhy =
            DynamicCast<NrSlUePhy>(DynamicCast<NrUeNetDevice>(ueDevs.Get(i))->GetPhy(slBwpId));
        auto senderIds = &records[i].psfchSenderIds;
        spectrumPhy->SetNrPhyRxSlPsfchCallback(
            [slPhy, senderIds](uint32_t nodeId, SlHarqInfo info) {
                senderIds->insert(nodeId);
                slPhy->PhyPsfchReceived(nodeId, info);
            });
    }

    // A PSFCH from pair 1 that leaves no power in the bandwidth part of pair 0
    Simulator::Schedule(injectionTime,
                        &NrSlRxBandFilterTestCase::InjectZeroPsdPsfch,
                        GetSlSpectrumPhy(pairDevs[0].Get(0), slBwpId),
                        GetSlSpectrumPhy(pairDevs[1].Get(1), slBwpId));
    // A coexisting non-NR transmitter on the bandwidth part of pair 0
    Simulator::Schedule(injectionTime,
                        &NrSlRxBandFilterTestCase::InjectNonNrSignal,
                        GetSlSpectrumPhy(pairDevs[0].Get(1), slBwpId),
                        CreateObject<WaveformGenerator>());

    Simulator::Stop(BEARER_ACTIVATION_TIME + TRAFFIC_TIME + DRAIN_TIME);
    Simulator::Run();

    NS_TEST_EXPECT_MSG_EQ(records[0].psfchSenderIds.count(ueNodes.Get(3)->GetId()),
                          0,
                          "PSFCH signal with all-zero PSD was processed");
    for (std::size_t p = 0; p < slFrequencies.size(); p++)
    {
        CheckDelivery(stats[p], "pair " + std::to_string(p));
        auto txRnti = GetSlUeIdentity(pairDevs[p].Get(0));
        auto rxNodeId = pairDevs[p].Get(1)->GetNode()->GetId();
        const auto& txRecord = records[2 * p];
        const auto& rxRecord = records[2 * p + 1];

        NS_TEST_EXPECT_MSG_EQ(rxRecord.pscchTxRntis.empty(),
                              false,
                              "pair " << p << ": receiver processed no PSCCH");
        NS_TEST_EXPECT_MSG_EQ(rxRecord.psschTxRntis.empty(),
                              false,
                              "pair " << p << ": receiver processed no PSSCH");
        NS_TEST_EXPECT_MSG_EQ(txRecord.psfchSenderIds.empty(),
                              false,
                              "pair " << p << ": transmitter processed no PSFCH");
        for (auto rnti : rxRecord.pscchTxRntis)
        {
            NS_TEST_EXPECT_MSG_EQ(rnti,
                                  txRnti,
                                  "pair " << p << ": PSCCH processed from another pair");
        }
        for (auto rnti : rxRecord.psschTxRntis)
        {
            NS_TEST_EXPECT_MSG_EQ(rnti,
                                  txRnti,
                                  "pair " << p << ": PSSCH processed from another pair");
        }
        for (auto nodeId : txRecord.psfchSenderIds)
        {
            NS_TEST_EXPECT_MSG_EQ(nodeId,
                                  rxNodeId,
                                  "pair " << p << ": PSFCH processed from another pair");
        }
        NS_TEST_EXPECT_MSG_EQ(txRecord.pscchTxRntis.empty() && txRecord.psschTxRntis.empty(),
                              true,
                              "pair " << p << ": transmitter processed PSCCH or PSSCH");
        NS_TEST_EXPECT_MSG_EQ(rxRecord.psfchSenderIds.empty(),
                              true,
                              "pair " << p << ": receiver processed PSFCH");
    }
}

/**
 * @ingroup nr-test
 *
 * An in-coverage UE with Uu at index 0 and sidelink at index 1 is attached to
 * a gNB that assigns it the RNTI equal to the IMSI-derived sidelink identity
 * of an out-of-coverage sidelink-only UE.  After sidelink bearer activation,
 * each UE's sidelink MAC and PHY must carry that UE's own sidelink identity,
 * the two identities must differ, and the Uu MAC and PHY of the in-coverage
 * UE must keep the gNB RNTI.
 */
class NrSlRntiUniqueTestCase : public NrSlBwpIdentityTestCase
{
  public:
    NrSlRntiUniqueTestCase();

  private:
    void DoRun() override;
};

NrSlRntiUniqueTestCase::NrSlRntiUniqueTestCase()
    : NrSlBwpIdentityTestCase("sl-rnti-unique")
{
}

void
NrSlRntiUniqueTestCase::DoRun()
{
    const double slFrequency = 5.89e9;
    const uint8_t uuBwpId = 0;
    const uint8_t inCovSlBwpId = 1;
    const uint8_t oocSlBwpId = 0;
    const Time activationTime = Seconds(1);

    // Node ids give the IMSIs: the out-of-coverage UE gets IMSI 1, and the
    // in-coverage UE, the first to attach, gets RNTI 1 from the gNB
    NodeContainer gnbNode;
    gnbNode.Create(1);
    NodeContainer oocUeNode;
    oocUeNode.Create(1);
    NodeContainer inCovUeNode;
    inCovUeNode.Create(1);
    NodeContainer ueNodes(oocUeNode, inCovUeNode);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    auto positionAlloc = CreateObject<ListPositionAllocator>();
    positionAlloc->Add(Vector(0, 0, 10));
    positionAlloc->Add(Vector(INTER_UE_DISTANCE, 0, 1.5));
    positionAlloc->Add(Vector(0, 0, 1.5));
    mobility.SetPositionAllocator(positionAlloc);
    mobility.Install(gnbNode);
    mobility.Install(ueNodes);

    auto channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigurePropagationFactory(FriisPropagationLossModel::GetTypeId());
    CcBwpCreator ccBwpCreator;
    CcBwpCreator::SimpleOperationBandConf bandConf(2.8e9, 5e6, 1);
    OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(bandConf);
    channelHelper->AssignChannelsToBands({band});
    BandwidthPartInfoPtrVector uuBwps = CcBwpCreator::GetAllBwps({band});

    auto slChannel = MakeSlChannel<SingleModelSpectrumChannel>(slFrequency);
    m_bwps.push_back(MakeBwp(slFrequency, SL_BANDWIDTH, slChannel));
    BandwidthPartInfoPtrVector inCovBwps = {uuBwps.front(), std::ref(m_bwps.front())};
    BandwidthPartInfoPtrVector oocBwps = {std::ref(m_bwps.front())};

    auto helper = CreateObject<NrSlHelper>();
    helper->SetAttribute("UseIdealRrc", BooleanValue(true));
    helper->SetGnbAntennaTypeId("ns3::IsotropicAntennaModel");
    ConfigureSlHelper(helper);

    NetDeviceContainer gnbDevs = helper->InstallGnbDevice(gnbNode, uuBwps);

    auto preconfig = MakePreconfiguration(slFrequency);
    NetDeviceContainer oocDevs = helper->InstallPc5UeDevice(oocUeNode, oocBwps, preconfig);
    NetDeviceContainer inCovDevs =
        helper->InstallUuPc5UeDevice(inCovUeNode, inCovBwps, {inCovSlBwpId}, preconfig);
    NetDeviceContainer ueDevs(oocDevs, inCovDevs);
    helper->AssignStreams(ueDevs, 1000);
    helper->AttachToGnb(inCovDevs.Get(0), gnbDevs.Get(0));

    InternetStackHelper internet;
    internet.Install(ueNodes);
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(ueDevs);

    // The sidelink identity reaches the MAC and PHY at bearer activation
    SidelinkInfo slInfo;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_harqEnabled = true;
    slInfo.m_pdb = Seconds(0);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = DynamicCast<NrUeNetDevice>(oocDevs.Get(0))->GetImsi();
    slInfo.m_priority = 1;
    slInfo.m_rri = PACKET_INTERVAL;
    auto txRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                      ueIpIface.GetAddress(0),
                                      8000,
                                      slInfo);
    helper->ActivateNrSlBearer(activationTime, inCovDevs, txRule);
    auto rxRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE,
                                      ueIpIface.GetAddress(0),
                                      8000,
                                      slInfo);
    helper->ActivateNrSlBearer(activationTime, oocDevs, rxRule);

    Simulator::Stop(activationTime + MilliSeconds(100));
    Simulator::Run();

    auto oocDev = DynamicCast<NrUeNetDevice>(oocDevs.Get(0));
    auto inCovDev = DynamicCast<NrUeNetDevice>(inCovDevs.Get(0));
    uint16_t oocIdentity = GetSlUeIdentity(oocDev);
    uint16_t inCovIdentity = GetSlUeIdentity(inCovDev);
    uint16_t uuRnti = inCovDev->GetRrc()->GetRnti();
    NS_LOG_INFO("Out-of-coverage UE IMSI "
                << oocDev->GetImsi() << " identity " << oocIdentity << "; in-coverage UE IMSI "
                << inCovDev->GetImsi() << " identity " << inCovIdentity << " Uu RNTI " << uuRnti);

    NS_TEST_ASSERT_MSG_EQ(inCovDev->GetRrc()->GetState(),
                          NrUeRrc::CONNECTED_NORMALLY,
                          "In-coverage UE is not connected");
    // The scenario is only meaningful if the Uu RNTI collides with the other identity
    NS_TEST_ASSERT_MSG_EQ(uuRnti, oocIdentity, "Uu RNTI does not equal the other UE's identity");

    NS_TEST_EXPECT_MSG_EQ(oocIdentity,
                          static_cast<uint16_t>(oocDev->GetImsi() & 0xFFFF),
                          "Out-of-coverage identity");
    NS_TEST_EXPECT_MSG_EQ(inCovIdentity,
                          static_cast<uint16_t>(inCovDev->GetImsi() & 0xFFFF),
                          "In-coverage identity");
    NS_TEST_EXPECT_MSG_NE(inCovIdentity, oocIdentity, "Sidelink identities are not unique");

    NS_TEST_EXPECT_MSG_EQ(oocDev->GetMac(oocSlBwpId)->GetRnti(),
                          oocIdentity,
                          "Out-of-coverage SL MAC RNTI");
    NS_TEST_EXPECT_MSG_EQ(oocDev->GetPhy(oocSlBwpId)->GetRnti(),
                          oocIdentity,
                          "Out-of-coverage SL PHY RNTI");
    NS_TEST_EXPECT_MSG_EQ(inCovDev->GetMac(inCovSlBwpId)->GetRnti(),
                          inCovIdentity,
                          "In-coverage SL MAC RNTI");
    NS_TEST_EXPECT_MSG_EQ(inCovDev->GetPhy(inCovSlBwpId)->GetRnti(),
                          inCovIdentity,
                          "In-coverage SL PHY RNTI");
    NS_TEST_EXPECT_MSG_EQ(inCovDev->GetMac(uuBwpId)->GetRnti(), uuRnti, "In-coverage Uu MAC RNTI");
    NS_TEST_EXPECT_MSG_EQ(inCovDev->GetPhy(uuBwpId)->GetRnti(), uuRnti, "In-coverage Uu PHY RNTI");
}

/**
 * @ingroup nr-test
 *
 * An in-coverage (RRC connected) UE with Uu at index 0 and sidelink at index
 * 1 and an out-of-coverage sidelink-only UE exchange unicast data in both
 * directions, each flow on a bidirectional bearer activated on both UEs, so
 * that the in-coverage UE activates receive bearers.  All packets must be
 * delivered in both directions.
 */
class NrSlInCoverageRxBearerTestCase : public NrSlBwpIdentityTestCase
{
  public:
    NrSlInCoverageRxBearerTestCase();

  private:
    void DoRun() override;
};

NrSlInCoverageRxBearerTestCase::NrSlInCoverageRxBearerTestCase()
    : NrSlBwpIdentityTestCase("sl-incoverage-rx-bearer")
{
}

void
NrSlInCoverageRxBearerTestCase::DoRun()
{
    const double slFrequency = 5.89e9;
    const uint8_t inCovSlBwpId = 1;
    const Time activationTime = Seconds(1);

    NodeContainer gnbNode;
    gnbNode.Create(1);
    NodeContainer oocUeNode;
    oocUeNode.Create(1);
    NodeContainer inCovUeNode;
    inCovUeNode.Create(1);
    NodeContainer ueNodes(oocUeNode, inCovUeNode);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    auto positionAlloc = CreateObject<ListPositionAllocator>();
    positionAlloc->Add(Vector(0, 0, 10));
    positionAlloc->Add(Vector(INTER_UE_DISTANCE, 0, 1.5));
    positionAlloc->Add(Vector(0, 0, 1.5));
    mobility.SetPositionAllocator(positionAlloc);
    mobility.Install(gnbNode);
    mobility.Install(ueNodes);

    auto channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigurePropagationFactory(FriisPropagationLossModel::GetTypeId());
    CcBwpCreator ccBwpCreator;
    CcBwpCreator::SimpleOperationBandConf bandConf(2.8e9, 5e6, 1);
    OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(bandConf);
    channelHelper->AssignChannelsToBands({band});
    BandwidthPartInfoPtrVector uuBwps = CcBwpCreator::GetAllBwps({band});

    auto slChannel = MakeSlChannel<SingleModelSpectrumChannel>(slFrequency);
    m_bwps.push_back(MakeBwp(slFrequency, SL_BANDWIDTH, slChannel));
    BandwidthPartInfoPtrVector inCovBwps = {uuBwps.front(), std::ref(m_bwps.front())};
    BandwidthPartInfoPtrVector oocBwps = {std::ref(m_bwps.front())};

    auto helper = CreateObject<NrSlHelper>();
    helper->SetAttribute("UseIdealRrc", BooleanValue(true));
    helper->SetGnbAntennaTypeId("ns3::IsotropicAntennaModel");
    ConfigureSlHelper(helper);

    NetDeviceContainer gnbDevs = helper->InstallGnbDevice(gnbNode, uuBwps);
    auto preconfig = MakePreconfiguration(slFrequency);
    NetDeviceContainer oocDevs = helper->InstallPc5UeDevice(oocUeNode, oocBwps, preconfig);
    NetDeviceContainer inCovDevs =
        helper->InstallUuPc5UeDevice(inCovUeNode, inCovBwps, {inCovSlBwpId}, preconfig);
    NetDeviceContainer ueDevs(oocDevs, inCovDevs);
    helper->AssignStreams(ueDevs, 1000);
    helper->AttachToGnb(inCovDevs.Get(0), gnbDevs.Get(0));

    InternetStackHelper internet;
    internet.Install(ueNodes);
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(ueDevs);

    FlowStats toInCov;
    InstallUnicastFlow(helper,
                       oocDevs.Get(0),
                       inCovDevs.Get(0),
                       ueIpIface.GetAddress(1),
                       8000,
                       toInCov,
                       activationTime);
    // Offset by half a packet interval, more than the 33-slot selection
    // window, so that half-duplex cannot make the UEs miss each other's slots
    FlowStats fromInCov;
    InstallUnicastFlow(helper,
                       inCovDevs.Get(0),
                       oocDevs.Get(0),
                       ueIpIface.GetAddress(0),
                       8001,
                       fromInCov,
                       activationTime + PACKET_INTERVAL / 2);

    Simulator::Stop(activationTime + TRAFFIC_TIME + DRAIN_TIME);
    Simulator::Run();

    NS_TEST_ASSERT_MSG_EQ(DynamicCast<NrUeNetDevice>(inCovDevs.Get(0))->GetRrc()->GetState(),
                          NrUeRrc::CONNECTED_NORMALLY,
                          "In-coverage UE is not connected");
    CheckDelivery(toInCov, "Out-of-coverage UE to in-coverage UE");
    CheckDelivery(fromInCov, "In-coverage UE to out-of-coverage UE");
}

/**
 * @ingroup nr-test
 *
 * The scenario of sl-cross-index-interop, with an OLLA MCS controller and
 * IdealSchedLevel Global on both UEs, and a third, Uu-only UE in the
 * simulation.  NrSlBwpLookup must find the sidelink MAC and PHY of each UE
 * by the sidelink frequency, and none on the Uu-only UE or at the Uu
 * frequency.  The schedulers, which look up the grants of the other UEs, must
 * skip the Uu-only UE; the MCS controller of the Uu+PC5 UE must attach to the
 * sidelink PHY of the sidelink-only UE, so that it obtains SINR estimates;
 * and all packets must be delivered.
 */
class NrSlUuPc5LookupTestCase : public NrSlBwpIdentityTestCase
{
  public:
    NrSlUuPc5LookupTestCase();

  private:
    void DoRun() override;
};

NrSlUuPc5LookupTestCase::NrSlUuPc5LookupTestCase()
    : NrSlBwpIdentityTestCase("sl-uu-pc5-lookups")
{
}

void
NrSlUuPc5LookupTestCase::DoRun()
{
    const double uuFrequency = 3.5e9;
    const double slFrequency = 5.89e9;
    const uint8_t uuPc5SlBwpId = 1;

    // The predictor error model must match the channel error model
    Config::SetDefault("ns3::NrSlOllaMcsController::ErrorModel",
                       PointerValue(CreateObject<NrSlStaticErrorModel>()));

    NodeContainer uuPc5UeNode;
    uuPc5UeNode.Create(1);
    NodeContainer slOnlyUeNode;
    slOnlyUeNode.Create(1);
    NodeContainer uuOnlyUeNode;
    uuOnlyUeNode.Create(1);
    NodeContainer slUeNodes(uuPc5UeNode, slOnlyUeNode);
    NodeContainer allUeNodes(slUeNodes, uuOnlyUeNode);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    auto positionAlloc = CreateObject<ListPositionAllocator>();
    positionAlloc->Add(Vector(0, 0, 1.5));
    positionAlloc->Add(Vector(INTER_UE_DISTANCE, 0, 1.5));
    positionAlloc->Add(Vector(0, INTER_UE_DISTANCE, 1.5));
    mobility.SetPositionAllocator(positionAlloc);
    mobility.Install(allUeNodes);

    // The Uu bandwidth part is not attached to any gNB; it only occupies index 0
    auto uuChannel = CreateObject<SingleModelSpectrumChannel>();
    m_bwps.push_back(MakeBwp(uuFrequency, 20e6, uuChannel));
    auto slChannel = MakeSlChannel<SingleModelSpectrumChannel>(slFrequency);
    m_bwps.push_back(MakeBwp(slFrequency, SL_BANDWIDTH, slChannel));
    BandwidthPartInfoPtrVector uuPc5Bwps(m_bwps.begin(), m_bwps.end());
    BandwidthPartInfoPtrVector slOnlyBwps(m_bwps.begin() + 1, m_bwps.end());
    BandwidthPartInfoPtrVector uuOnlyBwps(m_bwps.begin(), m_bwps.begin() + 1);

    auto helper = CreateObject<NrSlHelper>();
    ConfigureSlHelper(helper);
    helper->SetSlSchedulerAttribute("IdealSchedLevel",
                                    EnumValue(NrSlUeMacSchedulerDefault::IDEAL_SCHED_GLOBAL));
    helper->SetSlMcsControllerTypeId(NrSlOllaMcsController::GetTypeId());

    auto preconfig = MakePreconfiguration(slFrequency);
    NetDeviceContainer ueDevs =
        helper->InstallUuPc5UeDevice(uuPc5UeNode, uuPc5Bwps, {uuPc5SlBwpId}, preconfig);
    ueDevs.Add(helper->InstallPc5UeDevice(slOnlyUeNode, slOnlyBwps, preconfig));

    // A Uu-only UE, with no sidelink MAC or PHY, that is never prepared for sidelink
    auto uuHelper = CreateObject<NrHelper>();
    auto uuOnlyDev =
        DynamicCast<NrUeNetDevice>(uuHelper->InstallUeDevice(uuOnlyUeNode, uuOnlyBwps).Get(0));

    helper->AssignStreams(ueDevs, 1000);

    auto uuPc5Dev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));
    auto slOnlyDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(1));

    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::IsSameSlBwp(slFrequency, slFrequency),
                          true,
                          "A frequency should identify the same sidelink BWP as itself");
    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::IsSameSlBwp(slFrequency, uuFrequency),
                          false,
                          "Different frequencies should identify different sidelink BWPs");
    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::GetNrSlUeMac(uuPc5Dev, slFrequency),
                          uuPc5Dev->GetMac(uuPc5SlBwpId),
                          "Wrong sidelink MAC on the Uu+PC5 UE");
    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::GetNrSlUePhy(uuPc5Dev, slFrequency),
                          uuPc5Dev->GetPhy(uuPc5SlBwpId),
                          "Wrong sidelink PHY on the Uu+PC5 UE");
    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::GetNrSlUeMac(slOnlyDev, slFrequency),
                          slOnlyDev->GetMac(0),
                          "Wrong sidelink MAC on the sidelink-only UE");
    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::GetNrSlUePhy(slOnlyDev, slFrequency),
                          slOnlyDev->GetPhy(0),
                          "Wrong sidelink PHY on the sidelink-only UE");
    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::GetNrSlUeMac(uuPc5Dev, uuFrequency),
                          nullptr,
                          "The Uu BWP of the Uu+PC5 UE should not be found as a sidelink BWP");
    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::GetNrSlUeMac(uuOnlyDev, slFrequency),
                          nullptr,
                          "The Uu-only UE should have no sidelink MAC");
    NS_TEST_EXPECT_MSG_EQ(NrSlBwpLookup::GetNrSlUePhy(uuOnlyDev, slFrequency),
                          nullptr,
                          "The Uu-only UE should have no sidelink PHY");

    InternetStackHelper internet;
    internet.Install(slUeNodes);
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(ueDevs);

    FlowStats stats;
    InstallUnicastFlow(helper, ueDevs.Get(0), ueDevs.Get(1), ueIpIface.GetAddress(1), 8000, stats);

    PointerValue schedulerValue;
    uuPc5Dev->GetMac(uuPc5SlBwpId)->GetAttribute("NrSlUeMacScheduler", schedulerValue);
    PointerValue controllerValue;
    schedulerValue.Get<NrSlUeMacSchedulerDefault>()->GetAttribute("McsController", controllerValue);
    uint32_t sinrEstimates = 0;
    controllerValue.Get<NrSlOllaMcsController>()->TraceConnectWithoutContext(
        "SinrEstimate",
        MakeBoundCallback(&CountSinrEstimate, &sinrEstimates));

    Simulator::Stop(BEARER_ACTIVATION_TIME + TRAFFIC_TIME + DRAIN_TIME);
    Simulator::Run();

    CheckDelivery(stats, "Uu+PC5 UE to SL-only UE");
    NS_TEST_EXPECT_MSG_GT(sinrEstimates,
                          0,
                          "The MCS controller of the Uu+PC5 UE obtained no SINR estimate");
}

/**
 * @ingroup nr-test
 *
 * Test suite for sidelink bandwidth part and UE identity.
 */
class NrSlBwpIdentityTestSuite : public TestSuite
{
  public:
    NrSlBwpIdentityTestSuite();
};

NrSlBwpIdentityTestSuite::NrSlBwpIdentityTestSuite()
    : TestSuite("nr-sl-bwp-identity", Type::SYSTEM)
{
    AddTestCase(new NrSlCrossIndexInteropTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlRxBandFilterTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlRntiUniqueTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlInCoverageRxBearerTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlUuPc5LookupTestCase, TestCase::Duration::QUICK);
}

/// Static variable for test initialization
static NrSlBwpIdentityTestSuite g_nrSlBwpIdentityTestSuite;
