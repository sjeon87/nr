/*
 * Copyright (c) 2011 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Nicola Baldo <nbaldo@cttc.es>
 */

/**
 * @ingroup test
 * @file nr-epc-test-s1u-downlink.cc
 *
 * @brief Test suite for the EPC S1-U downlink data path. Each test case builds an EPC network
 * with NrPointToPointEpcHelper in which the NR radio is replaced by one CSMA LAN per cell: the
 * gNB CSMA device stands in for the NR device and an NrEpcTestRrc stub drives the S1 SAP of the
 * NrEpcGnbApplication. A remote host sends UDP packets to each UE through the PGW and the S1-U
 * GTP-U tunnel, and the test asserts that every UE packet sink receives exactly the configured
 * number of packets times the packet size in bytes. The cases cover one to three gNBs, multiple
 * UEs per gNB, and packet sizes up to 15000 bytes (jumbo frames).
 */

#include "nr-test-entities.h"

#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/csma-helper.h"
#include "ns3/iana-ieee802-numbers.h"
#include "ns3/iana-internet-protocol-numbers.h"
#include "ns3/inet-socket-address.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-address-helper.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv4-l3-protocol.h"
#include "ns3/ipv4-static-routing-helper.h"
#include "ns3/ipv4-static-routing.h"
#include "ns3/log.h"
#include "ns3/mac48-address.h"
#include "ns3/nr-epc-gnb-application.h"
#include "ns3/nr-epc-gtpc-header.h"
#include "ns3/nr-epc-gtpu-header.h"
#include "ns3/nr-epc-mme-application.h"
#include "ns3/nr-epc-pgw-application.h"
#include "ns3/nr-epc-sgw-application.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-qos-flow.h"
#include "ns3/nr-qos-rule.h"
#include "ns3/packet-sink-helper.h"
#include "ns3/packet-sink.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/simulator.h"
#include "ns3/test.h"
#include "ns3/udp-echo-helper.h"
#include "ns3/udp-header.h"
#include "ns3/uinteger.h"
#include "ns3/virtual-net-device.h"

#include <cstdint>
#include <deque>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrEpcTestS1uDownlink");

/**
 * @ingroup nr-test
 *
 * @brief Custom structure for testing UE downlink data
 */
struct NrUeDlTestData
{
    /**
     * Constructor
     *
     * @param n number of packets
     * @param s packet size
     */
    NrUeDlTestData(uint32_t n, uint32_t s);

    uint32_t numPkts; ///< number of packets
    uint32_t pktSize; ///< packet size

    Ptr<PacketSink> serverApp;  ///< Server application
    Ptr<Application> clientApp; ///< Client application
};

NrUeDlTestData::NrUeDlTestData(uint32_t n, uint32_t s)
    : numPkts(n),
      pktSize(s)
{
}

/**
 * @ingroup nr-test
 *
 * @brief Custom structure for testing gNB downlink data, contains
 * the list of data structures for UEs
 */
struct GnbDlTestData
{
    std::vector<NrUeDlTestData> ues; ///< list of data structure for different UEs
};

/**
 * @ingroup nr-test
 *
 * @brief NrEpcS1uDlTestCase class
 */
class NrEpcS1uDlTestCase : public TestCase
{
  public:
    /**
     * Constructor
     *
     * @param name the name of the test case instance
     * @param v list of gNB downlink test data information
     */
    NrEpcS1uDlTestCase(std::string name, std::vector<GnbDlTestData> v);
    ~NrEpcS1uDlTestCase() override;

  private:
    void DoRun() override;
    std::vector<GnbDlTestData> m_gnbDlTestData; ///< gNB DL test data
};

NrEpcS1uDlTestCase::NrEpcS1uDlTestCase(std::string name, std::vector<GnbDlTestData> v)
    : TestCase(name),
      m_gnbDlTestData(v)
{
}

NrEpcS1uDlTestCase::~NrEpcS1uDlTestCase()
{
}

void
NrEpcS1uDlTestCase::DoRun()
{
    Ptr<NrPointToPointEpcHelper> nrEpcHelper = CreateObject<NrPointToPointEpcHelper>();

    // allow jumbo packets
    Config::SetDefault("ns3::CsmaNetDevice::Mtu", UintegerValue(30000));
    Config::SetDefault("ns3::PointToPointNetDevice::Mtu", UintegerValue(30000));
    nrEpcHelper->SetAttribute("S1uLinkMtu", UintegerValue(30000));

    // Create a single RemoteHost
    auto [remoteHost, remoteHostIpv4Address] =
        nrEpcHelper->SetupRemoteHost("100Gb/s", 2500, Seconds(0.000));

    NodeContainer gnbs;
    uint16_t cellIdCounter = 0;
    uint64_t imsiCounter = 0;

    for (auto gnbit = m_gnbDlTestData.begin(); gnbit < m_gnbDlTestData.end(); ++gnbit)
    {
        Ptr<Node> gnb = CreateObject<Node>();
        gnbs.Add(gnb);

        // we test EPC without LTE, hence we use:
        // 1) a CSMA network to simulate the cell
        // 2) a raw socket opened on the CSMA device to simulate the NR socket

        uint16_t cellId = ++cellIdCounter;

        NodeContainer ues;
        ues.Create(gnbit->ues.size());

        NodeContainer cell;
        cell.Add(ues);
        cell.Add(gnb);

        CsmaHelper csmaCell;
        NetDeviceContainer cellDevices = csmaCell.Install(cell);

        // the gNB's CSMA NetDevice acting as an NR NetDevice.
        Ptr<NetDevice> gnbDevice = cellDevices.Get(cellDevices.GetN() - 1);

        // Note that the NrEpcGnbApplication won't care of the actual NetDevice type
        nrEpcHelper->AddGnb(gnb, gnbDevice, cellId);

        // Plug test RRC entity
        Ptr<NrEpcGnbApplication> gnbApp = gnb->GetApplication(0)->GetObject<NrEpcGnbApplication>();
        NS_ASSERT_MSG(gnbApp, "cannot retrieve NrEpcGnbApplication");
        Ptr<NrEpcTestRrc> rrc = CreateObject<NrEpcTestRrc>();
        gnb->AggregateObject(rrc);
        rrc->SetS1SapProvider(gnbApp->GetS1SapProvider());
        gnbApp->SetS1SapUser(rrc->GetS1SapUser());

        // we install the IP stack on UEs only
        InternetStackHelper internet;
        internet.Install(ues);

        // assign IP address to UEs, and install applications
        for (uint32_t u = 0; u < ues.GetN(); ++u)
        {
            Ptr<NetDevice> ueNrDevice = cellDevices.Get(u);
            Ipv4InterfaceContainer ueIpIface =
                nrEpcHelper->AssignUeIpv4Address(NetDeviceContainer(ueNrDevice));

            Ptr<Node> ue = ues.Get(u);

            // disable IP Forwarding on the UE. This is because we use
            // CSMA broadcast MAC addresses for this test. The problem
            // won't happen with a NrUeNetDevice.
            ue->GetObject<Ipv4>()->SetAttribute("IpForward", BooleanValue(false));

            uint16_t port = 1234;
            PacketSinkHelper packetSinkHelper("ns3::UdpSocketFactory",
                                              InetSocketAddress(Ipv4Address::GetAny(), port));
            ApplicationContainer apps = packetSinkHelper.Install(ue);
            apps.Start(Seconds(1.0));
            apps.Stop(Seconds(10.0));
            gnbit->ues[u].serverApp = apps.Get(0)->GetObject<PacketSink>();

            Time interPacketInterval = Seconds(0.01);
            UdpEchoClientHelper client(ueIpIface.GetAddress(0), port);
            client.SetAttribute("MaxPackets", UintegerValue(gnbit->ues[u].numPkts));
            client.SetAttribute("Interval", TimeValue(interPacketInterval));
            client.SetAttribute("PacketSize", UintegerValue(gnbit->ues[u].pktSize));
            apps = client.Install(remoteHost);
            apps.Start(Seconds(2.0));
            apps.Stop(Seconds(10.0));
            gnbit->ues[u].clientApp = apps.Get(0);

            uint64_t imsi = ++imsiCounter;
            nrEpcHelper->AddUe(ueNrDevice, imsi);
            nrEpcHelper->ActivateQosFlow(ueNrDevice,
                                         imsi,
                                         NrQosRule::Default(),
                                         NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT));
            Simulator::Schedule(MilliSeconds(10),
                                &NrEpcGnbS1SapProvider::InitialUeMessage,
                                gnbApp->GetS1SapProvider(),
                                imsi,
                                (uint16_t)imsi);
        }
    }

    Simulator::Run();

    for (auto gnbit = m_gnbDlTestData.begin(); gnbit < m_gnbDlTestData.end(); ++gnbit)
    {
        for (auto ueit = gnbit->ues.begin(); ueit < gnbit->ues.end(); ++ueit)
        {
            NS_TEST_ASSERT_MSG_EQ(ueit->serverApp->GetTotalRx(),
                                  (ueit->numPkts) * (ueit->pktSize),
                                  "wrong total received bytes");
        }
    }

    Simulator::Destroy();
}

namespace
{

constexpr uint16_t kGtpuUdpPort = 2152;        ///< 3GPP TS 29.281 GTP-U UDP port
constexpr uint16_t kGtpcUdpPort = 2123;        ///< 3GPP TS 29.274 GTPv2-C UDP port
constexpr uint32_t kPoisonTeid = 0x5A5A5A5Au;  ///< Distinct poison TEID (1515870810) for UAF test
constexpr uint32_t kUnknownTeid = 99999u;      ///< Never-allocated TEID for unknown-TEID checks

/**
 * @brief Build a minimal IPv4/UDP downlink packet for PGW TUN classification.
 *
 * @param srcAddr Remote host IPv4 source address.
 * @param dstAddr UE IPv4 destination address.
 * @param srcPort Remote UDP source port.
 * @param dstPort UE UDP destination port.
 * @param payloadBytes UDP payload length in bytes.
 * @return Constructed IPv4/UDP packet.
 */
Ptr<Packet>
BuildIpv4UdpPacket(Ipv4Address srcAddr,
                   Ipv4Address dstAddr,
                   uint16_t srcPort,
                   uint16_t dstPort,
                   uint32_t payloadBytes)
{
    Ptr<Packet> packet = Create<Packet>(payloadBytes);
    UdpHeader udp;
    udp.SetSourcePort(srcPort);
    udp.SetDestinationPort(dstPort);
    packet->AddHeader(udp);

    Ipv4Header ip;
    ip.SetSource(srcAddr);
    ip.SetDestination(dstAddr);
    ip.SetProtocol(iana::internetprotocolnumbers::UDP);
    ip.SetPayloadSize(packet->GetSize());
    ip.SetTtl(64);
    packet->AddHeader(ip);
    return packet;
}

/**
 * @brief Create a dedicated downlink/bidirectional QoS rule matching a remote UDP port.
 *
 * @param qfi QoS Flow Identifier.
 * @param precedence Rule precedence (lower value = higher priority).
 * @param remotePort Remote UDP port matched by the filter.
 * @return Configured QoS rule.
 */
Ptr<NrQosRule>
MakeDedicatedPortRule(uint8_t qfi, uint8_t precedence, uint16_t remotePort)
{
    Ptr<NrQosRule> rule = Create<NrQosRule>();
    rule->SetQfi(qfi);
    rule->SetPrecedence(precedence);
    NrQosRule::PacketFilter pf;
    pf.direction = NrQosRule::BIDIRECTIONAL;
    pf.remotePortStart = remotePort;
    pf.remotePortEnd = remotePort;
    rule->Add(pf);
    return rule;
}

/**
 * @brief RAII guard calling Simulator::Destroy() on scope exit.
 */
struct EpcTestSimulatorGuard
{
    /**
     * @brief Destructor destroying the ns-3 simulator state.
     */
    ~EpcTestSimulatorGuard()
    {
        Simulator::Destroy();
    }
};

/**
 * @brief RAII guard detaching test socket callbacks and disposing tracked objects on exit.
 */
struct EpcTestObjectGuard
{
    std::vector<Ptr<Socket>> sockets;   ///< Sockets whose receive callbacks must be cleared
    std::vector<Ptr<Object>> objects;   ///< ns-3 objects to dispose before simulator teardown

    /**
     * @brief Detach socket callbacks and dispose tracked ns-3 objects.
     */
    ~EpcTestObjectGuard()
    {
        for (auto& sock : sockets)
        {
            if (sock)
            {
                sock->SetRecvCallback(MakeNullCallback<void, Ptr<Socket>>());
            }
        }
        for (auto& obj : objects)
        {
            if (obj)
            {
                obj->Dispose();
            }
        }
    }
};

/**
 * @brief Snapshot and restore the enabled LogLevel bitmask of an ns-3 LogComponent.
 */
class ScopedLogComponentState
{
  public:
    /**
     * @brief Enable @p enableLevels on @p componentName while saving its prior state.
     *
     * @param componentName Registered ns-3 LogComponent name.
     * @param enableLevels Bitmask of LogLevel flags to enable.
     */
    ScopedLogComponentState(const std::string& componentName, LogLevel enableLevels)
        : m_component(GetLogComponent(componentName))
    {
        static const LogLevel kAllFlags[] = {
            LOG_ERROR,
            LOG_WARN,
            LOG_DEBUG,
            LOG_INFO,
            LOG_FUNCTION,
            LOG_LOGIC,
            LOG_PREFIX_FUNC,
            LOG_PREFIX_TIME,
            LOG_PREFIX_NODE,
            LOG_PREFIX_LEVEL,
        };
        for (LogLevel flag : kAllFlags)
        {
            if (m_component.IsEnabled(flag))
            {
                m_savedMask |= static_cast<int32_t>(flag);
            }
        }
        m_component.Enable(enableLevels);
    }

    /**
     * @brief Restore the exact prior LogLevel flags on the LogComponent.
     */
    ~ScopedLogComponentState()
    {
        m_component.Disable(LOG_ALL);
        if (m_savedMask != 0)
        {
            m_component.Enable(static_cast<LogLevel>(m_savedMask));
        }
    }

  private:
    LogComponent& m_component; ///< Reference to the managed LogComponent
    int32_t m_savedMask{0};    ///< Prior enabled LogLevel bitmask
};

#ifdef NS3_LOG_ENABLE
/**
 * @brief Shared hook state used by the TimePrinter UAF detector during PGW RemoveFlow.
 */
struct PgwMapReclaimState
{
    bool armed{false};                                  ///< Whether reclamation is active
    bool inHook{false};                                 ///< Reentrancy guard
    uint32_t hookCalls{0};                              ///< Number of armed TimePrinter invocations
    std::deque<std::map<uint8_t, uint32_t>> poisonMaps; ///< Retained maps holding reclaimed nodes
};

PgwMapReclaimState* g_pgwMapReclaimState = nullptr; ///< Active test hook state

/**
 * @brief TimePrinter that reclaims recently freed std::map<uint8_t, uint32_t> nodes with
 *        kPoisonTeid during NS_LOG_INFO prefix formatting (after erase(), before it->second).
 *
 * @param os Log assembly stream.
 */
void
PgwReclaimTimePrinter(std::ostream& os)
{
    os << Simulator::Now().As(Time::S);
    if (g_pgwMapReclaimState && g_pgwMapReclaimState->armed && !g_pgwMapReclaimState->inHook)
    {
        g_pgwMapReclaimState->inHook = true;
        ++g_pgwMapReclaimState->hookCalls;
        auto& poison = g_pgwMapReclaimState->poisonMaps.emplace_back();
        for (uint8_t k = 0; k < 64; ++k)
        {
            poison.emplace(k, kPoisonTeid);
        }
        g_pgwMapReclaimState->inHook = false;
    }
}

/**
 * @brief RAII guard redirecting std::clog and installing PgwReclaimTimePrinter.
 */
class ScopedClogAndTimePrinterGuard
{
  public:
    /**
     * @brief Redirect std::clog into @p sink and optionally install @p reclaimState.
     *
     * @param sink Destination stream capturing emitted ns-3 log lines.
     * @param reclaimState Optional heap-reclamation hook state (nullptr to keep TimePrinter).
     */
    ScopedClogAndTimePrinterGuard(std::ostringstream& sink,
                                  PgwMapReclaimState* reclaimState = nullptr)
        : m_prevClogBuf(std::clog.rdbuf(sink.rdbuf())),
          m_installPrinter(reclaimState != nullptr)
    {
        if (m_installPrinter)
        {
            // Ensure SimulatorImpl exists first so it does not overwrite our TimePrinter later.
            (void)Simulator::Now();
            m_prevPrinter = LogGetTimePrinter();
            g_pgwMapReclaimState = reclaimState;
            LogSetTimePrinter(&PgwReclaimTimePrinter);
        }
    }

    /**
     * @brief Restore std::clog and the previous TimePrinter.
     */
    ~ScopedClogAndTimePrinterGuard()
    {
        std::clog.flush();
        if (m_installPrinter)
        {
            LogSetTimePrinter(m_prevPrinter);
            g_pgwMapReclaimState = nullptr;
        }
        std::clog.rdbuf(m_prevClogBuf);
    }

  private:
    std::streambuf* m_prevClogBuf{nullptr}; ///< Saved std::clog streambuf
    bool m_installPrinter{false};           ///< Whether a custom TimePrinter was installed
    TimePrinter m_prevPrinter{nullptr};     ///< Saved ns-3 TimePrinter
};
#endif // NS3_LOG_ENABLE

/**
 * @brief Recorded DL GTP-U packet observed at a gNB S1-U socket.
 */
struct ObservedS1uGtpuPacket
{
    Time rxTime;                                ///< Simulation time of reception
    uint32_t teid{0};                           ///< GTP-U TEID
    bool hasPduSessionContainer{false};         ///< Whether N3 PDU Session Container is present
    NrGtpuHeader::PduType pduType{};            ///< PDU type in PDU Session Container
    uint8_t qfi{0};                             ///< QFI carried in PDU Session Container
    uint32_t payloadSize{0};                    ///< Decapsulated IP payload size
};

} // namespace

/**
 * @ingroup nr-test
 *
 * @brief Verify 3GPP TS 29.281 Sec. 5.1 and 3GPP TS 23.401 Sec. 5.3.8 SGW/PGW session and flow
 *        teardown safety:
 *        (1) NrEpcSgwApplication does not throw std::out_of_range on in-flight DL GTP-U packets
 *            arriving on S5-U after DoRecvDeleteSessionRequest() over a delayed S5-C/S5-U link;
 *        (2) NrEpcSgwApplication does not insert 0.0.0.0 into m_gnbByTeidMap or call
 *            SendToS1uSocket() toward 0.0.0.0;
 *        (3) Post-DeleteSessionResponse and unknown-TEID DL packets on S5-U are cleanly dropped
 *            (0 S1-U packets forwarded), while sibling UE sessions and re-attachment stay intact;
 *        (4) Full NrPointToPointEpcHelper with S5LinkDelay and MME CancelLocation completes
 *            cleanly under active DL traffic;
 *        (5) NrEpcPgwApplication::NrUeInfo::RemoveFlow() does not dereference an invalidated
 *            std::map iterator after m_teidByFlowIdMap.erase(qfi) under NS_LOG_INFO (heap UAF),
 *            across DeleteFlowResponse (IP, unstructured, and duplicate/missing QFI) and
 *            DeleteSessionRequest -> RemoveFlows().
 */
class NrEpcSgwDeleteSessionAndPgwRemoveFlowTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NrEpcSgwDeleteSessionAndPgwRemoveFlowTestCase()
        : TestCase("SGW in-flight DL GTP-U after DeleteSessionRequest and PGW RemoveFlow UAF")
    {
    }

  private:
    void DoRun() override;

    /**
     * @brief Part A: Isolated MME/SGW/PGW/gNB topology with 50 ms S5 link delay testing
     *        in-flight DL packets during DeleteSessionRequest RTT, post-teardown late/unknown
     *        TEID drops, 0.0.0.0 guard, duplicate delete, sibling isolation, and re-attach.
     */
    void RunDelayedS5ComponentTest();

    /**
     * @brief Part B: End-to-end NrPointToPointEpcHelper test with S5LinkDelay = 50 ms where
     *        MME CancelLocation triggers DeleteSessionRequest while DL UDP traffic is in flight.
     */
    void RunEpcHelperCancelLocationTest();

    /**
     * @brief Part C: PGW NrUeInfo::RemoveFlow() UAF check across DeleteFlowResponse (IP,
     *        unstructured, duplicate/missing QFI) and DeleteSessionRequest -> RemoveFlows().
     */
    void RunPgwRemoveFlowNoUafTest();
};

void
NrEpcSgwDeleteSessionAndPgwRemoveFlowTestCase::RunDelayedS5ComponentTest()
{
    std::vector<ObservedS1uGtpuPacket> gnbRxPackets;
    std::map<uint64_t, std::map<uint8_t, uint32_t>> teidsByImsiAndQfi;
    uint32_t createSessionRespCount = 0;
    uint32_t deleteSessionRespCount = 0;
    uint32_t deleteSessionAcceptedCount = 0;
    uint32_t sgwIpv4TxToZeroCount = 0;
    std::ostringstream sgwLogCapture;

    EpcTestSimulatorGuard simGuard;
    EpcTestObjectGuard objGuard;

    Ptr<Node> mmeNode = CreateObject<Node>();
    Ptr<Node> sgwNode = CreateObject<Node>();
    Ptr<Node> pgwNode = CreateObject<Node>();
    Ptr<Node> gnbNode = CreateObject<Node>();
    objGuard.objects.push_back(mmeNode);
    objGuard.objects.push_back(sgwNode);
    objGuard.objects.push_back(pgwNode);
    objGuard.objects.push_back(gnbNode);

    InternetStackHelper internet;
    internet.Install(mmeNode);
    internet.Install(sgwNode);
    internet.Install(pgwNode);
    internet.Install(gnbNode);

    // S11 link (MME <-> SGW): 1 ms
    PointToPointHelper s11P2p;
    s11P2p.SetDeviceAttribute("DataRate", DataRateValue(DataRate("10Gb/s")));
    s11P2p.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
    NetDeviceContainer s11Devs = s11P2p.Install(mmeNode, sgwNode);

    // S5 link (SGW <-> PGW): 50 ms delay so DL GTP-U packets are in flight after DeleteSessionReq
    PointToPointHelper s5P2p;
    s5P2p.SetDeviceAttribute("DataRate", DataRateValue(DataRate("10Gb/s")));
    s5P2p.SetChannelAttribute("Delay", TimeValue(MilliSeconds(50)));
    NetDeviceContainer s5Devs = s5P2p.Install(sgwNode, pgwNode);

    // S1-U link (SGW <-> gNB): 1 ms
    PointToPointHelper s1uP2p;
    s1uP2p.SetDeviceAttribute("DataRate", DataRateValue(DataRate("10Gb/s")));
    s1uP2p.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
    NetDeviceContainer s1uDevs = s1uP2p.Install(sgwNode, gnbNode);

    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.11.0.0", "255.255.255.252");
    Ipv4InterfaceContainer s11Ifs = ipv4.Assign(s11Devs);
    const Ipv4Address mmeS11Addr = s11Ifs.GetAddress(0);
    const Ipv4Address sgwS11Addr = s11Ifs.GetAddress(1);

    ipv4.SetBase("10.5.0.0", "255.255.255.252");
    Ipv4InterfaceContainer s5Ifs = ipv4.Assign(s5Devs);
    const Ipv4Address sgwS5Addr = s5Ifs.GetAddress(0);
    const Ipv4Address pgwS5Addr = s5Ifs.GetAddress(1);

    ipv4.SetBase("10.1.0.0", "255.255.255.252");
    Ipv4InterfaceContainer s1uIfs = ipv4.Assign(s1uDevs);
    const Ipv4Address sgwS1uAddr = s1uIfs.GetAddress(0);
    const Ipv4Address gnbS1uAddr = s1uIfs.GetAddress(1);

    // Observe all IPv4 packets transmitted by SGW to catch any attempt to route to 0.0.0.0.
    sgwNode->GetObject<Ipv4L3Protocol>()->TraceConnectWithoutContext(
        "Tx",
        Callback<void, Ptr<const Packet>, Ptr<Ipv4>, uint32_t>(
            [&sgwIpv4TxToZeroCount](Ptr<const Packet> pkt, Ptr<Ipv4>, uint32_t) {
                Ipv4Header hdr;
                pkt->PeekHeader(hdr);
                if (hdr.GetDestination() == Ipv4Address("0.0.0.0"))
                {
                    ++sgwIpv4TxToZeroCount;
                }
            }));

    const TypeId udpTid = TypeId::LookupByName("ns3::UdpSocketFactory");

    // SGW sockets and application
    Ptr<Socket> sgwS1uSocket = Socket::CreateSocket(sgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(sgwS1uSocket->Bind(InetSocketAddress(sgwS1uAddr, kGtpuUdpPort)),
                          0,
                          "Failed to bind SGW S1-U socket");
    Ptr<Socket> sgwS5uSocket = Socket::CreateSocket(sgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(sgwS5uSocket->Bind(InetSocketAddress(sgwS5Addr, kGtpuUdpPort)),
                          0,
                          "Failed to bind SGW S5-U socket");
    Ptr<Socket> sgwS5cSocket = Socket::CreateSocket(sgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(sgwS5cSocket->Bind(InetSocketAddress(sgwS5Addr, kGtpcUdpPort)),
                          0,
                          "Failed to bind SGW S5-C socket");
    Ptr<Socket> sgwS11Socket = Socket::CreateSocket(sgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(sgwS11Socket->Bind(InetSocketAddress(sgwS11Addr, kGtpcUdpPort)),
                          0,
                          "Failed to bind SGW S11 socket");

    Ptr<NrEpcSgwApplication> sgwApp =
        CreateObject<NrEpcSgwApplication>(sgwS1uSocket, sgwS5Addr, sgwS5uSocket, sgwS5cSocket);
    sgwNode->AddApplication(sgwApp);
    sgwApp->AddMme(mmeS11Addr, sgwS11Socket);
    sgwApp->AddPgw(pgwS5Addr);
    sgwApp->AddGnb(1, gnbS1uAddr, sgwS1uAddr);

    // PGW TUN device, sockets, and application
    Ptr<VirtualNetDevice> tunDev = CreateObject<VirtualNetDevice>();
    tunDev->SetAddress(Mac48Address::Allocate());
    pgwNode->AddDevice(tunDev);
    Ptr<Socket> pgwS5uSocket = Socket::CreateSocket(pgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(pgwS5uSocket->Bind(InetSocketAddress(pgwS5Addr, kGtpuUdpPort)),
                          0,
                          "Failed to bind PGW S5-U socket");
    Ptr<Socket> pgwS5cSocket = Socket::CreateSocket(pgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(pgwS5cSocket->Bind(InetSocketAddress(pgwS5Addr, kGtpcUdpPort)),
                          0,
                          "Failed to bind PGW S5-C socket");

    Ptr<NrEpcPgwApplication> pgwApp =
        CreateObject<NrEpcPgwApplication>(tunDev, pgwS5Addr, pgwS5uSocket, pgwS5cSocket);
    pgwNode->AddApplication(pgwApp);
    pgwApp->AddSgw(sgwS5Addr);

    const Ipv4Address remoteHostAddr("1.0.0.2");
    const Ipv4Address ue1Addr("7.0.0.2");
    const Ipv4Address ue2Addr("7.0.0.3");
    pgwApp->AddUe(1);
    pgwApp->SetUeAddress(1, ue1Addr);
    pgwApp->AddUe(2);
    pgwApp->SetUeAddress(2, ue2Addr);

    // MME S11 driver socket
    Ptr<Socket> mmeS11Socket = Socket::CreateSocket(mmeNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(mmeS11Socket->Bind(InetSocketAddress(mmeS11Addr, kGtpcUdpPort)),
                          0,
                          "Failed to bind MME S11 socket");
    objGuard.sockets.push_back(mmeS11Socket);
    mmeS11Socket->SetRecvCallback(Callback<void, Ptr<Socket>>([&](Ptr<Socket> sock) {
        while (Ptr<Packet> pkt = sock->Recv())
        {
            NrGtpcHeader hdr;
            pkt->PeekHeader(hdr);
            if (hdr.GetMessageType() == NrGtpcHeader::CreateSessionResponse)
            {
                NrGtpcCreateSessionResponseMessage resp;
                pkt->RemoveHeader(resp);
                ++createSessionRespCount;
                const uint64_t imsi = resp.GetTeid();
                for (const auto& fc : resp.GetFlowContextsCreated())
                {
                    teidsByImsiAndQfi[imsi][fc.qfi] = fc.fteid.teid;
                }
            }
            else if (hdr.GetMessageType() == NrGtpcHeader::DeleteSessionResponse)
            {
                NrGtpcDeleteSessionResponseMessage resp;
                pkt->RemoveHeader(resp);
                ++deleteSessionRespCount;
                if (resp.GetCause() == NrGtpcIes::REQUEST_ACCEPTED)
                {
                    ++deleteSessionAcceptedCount;
                }
            }
        }
    }));

    // gNB S1-U receiver socket recording every DL GTP-U packet forwarded by SGW
    Ptr<Socket> gnbS1uSocket = Socket::CreateSocket(gnbNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(gnbS1uSocket->Bind(InetSocketAddress(gnbS1uAddr, kGtpuUdpPort)),
                          0,
                          "Failed to bind gNB S1-U socket");
    objGuard.sockets.push_back(gnbS1uSocket);
    gnbS1uSocket->SetRecvCallback(Callback<void, Ptr<Socket>>([&](Ptr<Socket> sock) {
        while (Ptr<Packet> pkt = sock->Recv())
        {
            NrGtpuHeader gtpu;
            pkt->RemoveHeader(gtpu);
            ObservedS1uGtpuPacket obs;
            obs.rxTime = Simulator::Now();
            obs.teid = gtpu.GetTeid();
            obs.hasPduSessionContainer = gtpu.HasPduSessionContainer();
            if (obs.hasPduSessionContainer)
            {
                obs.pduType = gtpu.GetPduType();
                obs.qfi = gtpu.GetQfi();
            }
            obs.payloadSize = pkt->GetSize();
            gnbRxPackets.push_back(obs);
        }
    }));

    auto sendCreateSession = [&](uint64_t imsi, bool withDedicatedQfi3) {
        NrGtpcCreateSessionRequestMessage msg;
        msg.SetImsi(imsi);
        msg.SetUliEcgi(1);
        NrGtpcHeader::Fteid_t mmeFteid;
        mmeFteid.interfaceType = NrGtpcHeader::S11_MME_GTPC;
        mmeFteid.teid = static_cast<uint32_t>(imsi);
        mmeFteid.addr = mmeS11Addr;
        msg.SetSenderCpFteid(mmeFteid);

        std::list<NrGtpcCreateSessionRequestMessage::FlowContextToBeCreated> flows;
        NrGtpcCreateSessionRequestMessage::FlowContextToBeCreated defFlow{};
        defFlow.qfi = 1;
        defFlow.rule = NrQosRule::Default();
        defFlow.rule->SetQfi(1);
        defFlow.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
        flows.push_back(defFlow);

        if (withDedicatedQfi3)
        {
            NrGtpcCreateSessionRequestMessage::FlowContextToBeCreated dedFlow{};
            dedFlow.qfi = 3;
            dedFlow.rule = MakeDedicatedPortRule(3, 10, 5000);
            dedFlow.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
            flows.push_back(dedFlow);
        }

        msg.SetFlowContextsToBeCreated(flows);
        msg.SetTeid(0);
        msg.ComputeMessageLength();
        Ptr<Packet> p = Create<Packet>();
        p->AddHeader(msg);
        mmeS11Socket->SendTo(p, 0, InetSocketAddress(sgwS11Addr, kGtpcUdpPort));
    };

    auto sendDeleteSession = [&](uint64_t imsi) {
        NrGtpcDeleteSessionRequestMessage msg;
        msg.SetTeid(static_cast<uint32_t>(imsi));
        msg.ComputeMessageLength();
        Ptr<Packet> p = Create<Packet>();
        p->AddHeader(msg);
        mmeS11Socket->SendTo(p, 0, InetSocketAddress(sgwS11Addr, kGtpcUdpPort));
    };

    auto sendDlViaPgwTun = [&](Ipv4Address dstUeAddr, uint16_t remotePort, uint32_t payloadBytes) {
        Ptr<Packet> pkt =
            BuildIpv4UdpPacket(remoteHostAddr, dstUeAddr, remotePort, 1234, payloadBytes);
        pgwApp->RecvFromTunDevice(pkt, Mac48Address(), Mac48Address(), iana::ieee802numbers::IPV4);
    };

    uint32_t initialUe1Qfi1Teid = 0;
    uint32_t initialUe1Qfi3Teid = 0;
    uint32_t initialUe2Qfi1Teid = 0;
    uint32_t reattachUe1Qfi1Teid = 0;

    // t = 10 ms: Create sessions for IMSI 1 (QFI 1 + dedicated QFI 3) and sibling IMSI 2 (QFI 1).
    Simulator::Schedule(MilliSeconds(10), [&]() {
        sendCreateSession(1, true);
        sendCreateSession(2, false);
    });

    // t = 150 ms: Capture allocated TEIDs and verify baseline DL forwarding on all flows.
    Simulator::Schedule(MilliSeconds(150), [&]() {
        initialUe1Qfi1Teid = teidsByImsiAndQfi[1][1];
        initialUe1Qfi3Teid = teidsByImsiAndQfi[1][3];
        initialUe2Qfi1Teid = teidsByImsiAndQfi[2][1];
        sendDlViaPgwTun(ue1Addr, 4000, 64); // matches default QFI 1
        sendDlViaPgwTun(ue1Addr, 5000, 72); // matches dedicated QFI 3
        sendDlViaPgwTun(ue2Addr, 4000, 80); // matches sibling UE 2 QFI 1
    });

    // t = 300 ms: Launch DL packets for IMSI 1 (both QFI 1 and QFI 3) onto 50 ms S5-U link.
    // They will reach SGW at t = 350 ms, AFTER DeleteSessionRequest reaches SGW at t = 311 ms.
    Simulator::Schedule(MilliSeconds(300), [&]() {
        sendDlViaPgwTun(ue1Addr, 4000, 64);
        sendDlViaPgwTun(ue1Addr, 5000, 72);
    });

    // t = 310 ms: MME sends DeleteSessionRequest for IMSI 1 (reaches SGW at 311 ms, PGW at 361 ms,
    // DeleteSessionResponse returns to SGW at 411 ms and MME at 412 ms).
    Simulator::Schedule(MilliSeconds(310), [&]() { sendDeleteSession(1); });

    // t = 325 ms and 345 ms: PGW has not yet received DeleteSessionRequest (arrives at 361 ms),
    // so PGW continues forwarding DL packets on S5-U for IMSI 1 (arriving at SGW at 375/395 ms).
    // Meanwhile sibling IMSI 2 sends DL traffic that must remain completely unaffected.
    Simulator::Schedule(MilliSeconds(325), [&]() {
        sendDlViaPgwTun(ue1Addr, 4000, 64);
        sendDlViaPgwTun(ue2Addr, 4000, 80);
    });
    Simulator::Schedule(MilliSeconds(345), [&]() {
        sendDlViaPgwTun(ue1Addr, 5000, 72);
        sendDlViaPgwTun(ue2Addr, 4000, 80);
    });

    // t = 450 ms (after DeleteSessionResponse completed at 412 ms):
    // Inject late/stray GTP-U packets directly on S5-U for deleted TEIDs and an unknown TEID,
    // plus a TUN packet to deleted UE 1 and a TUN packet to active sibling UE 2.
    Simulator::Schedule(MilliSeconds(450), [&]() {
        pgwApp->SendToS5uSocket(BuildIpv4UdpPacket(remoteHostAddr, ue1Addr, 4000, 1234, 64),
                                sgwS5Addr,
                                initialUe1Qfi1Teid);
        pgwApp->SendToS5uSocket(BuildIpv4UdpPacket(remoteHostAddr, ue1Addr, 5000, 1234, 72),
                                sgwS5Addr,
                                initialUe1Qfi3Teid);
        pgwApp->SendToS5uSocket(BuildIpv4UdpPacket(remoteHostAddr, ue1Addr, 4000, 1234, 64),
                                sgwS5Addr,
                                kUnknownTeid);
        sendDlViaPgwTun(ue1Addr, 4000, 64);
        sendDlViaPgwTun(ue2Addr, 4000, 80);
    });

    // t = 550 ms: Duplicate DeleteSessionRequest for already-deleted IMSI 1 must stay safe.
    Simulator::Schedule(MilliSeconds(550), [&]() { sendDeleteSession(1); });

    // t = 680 ms: Re-attach IMSI 1 and verify new TEID delivers DL traffic while old TEID drops.
    Simulator::Schedule(MilliSeconds(680), [&]() { sendCreateSession(1, false); });
    Simulator::Schedule(MilliSeconds(820), [&]() {
        reattachUe1Qfi1Teid = teidsByImsiAndQfi[1][1];
        sendDlViaPgwTun(ue1Addr, 4000, 96);
        pgwApp->SendToS5uSocket(BuildIpv4UdpPacket(remoteHostAddr, ue1Addr, 4000, 1234, 64),
                                sgwS5Addr,
                                initialUe1Qfi1Teid);
    });

    bool threwException = false;
    std::string exceptionMsg;
    {
#ifdef NS3_LOG_ENABLE
        ScopedLogComponentState sgwLogState("NrEpcSgwApplication", LOG_FUNCTION);
        ScopedClogAndTimePrinterGuard clogGuard(sgwLogCapture);
#endif
        Simulator::Stop(Seconds(1.0));
        try
        {
            Simulator::Run();
        }
        catch (const std::out_of_range& e)
        {
            threwException = true;
            exceptionMsg = std::string("std::out_of_range: ") + e.what();
        }
        catch (const std::exception& e)
        {
            threwException = true;
            exceptionMsg = std::string("std::exception: ") + e.what();
        }
    }

    NS_TEST_EXPECT_MSG_EQ(threwException,
                          false,
                          "NrEpcSgwApplication must not throw std::out_of_range on in-flight or "
                          "unknown-TEID DL GTP-U packets after DeleteSessionRequest (got: "
                              << exceptionMsg << ")");

#ifdef NS3_LOG_ENABLE
    // If RecvFromS5uSocket still uses m_gnbByTeidMap[teid], it inserts 0.0.0.0 and invokes
    // SendToS1uSocket(..., 0.0.0.0, ...). Verify SendToS1uSocket is never called with 0.0.0.0.
    bool sendToS1uCalledWithZeroAddr = false;
    std::istringstream sgwLogLines(sgwLogCapture.str());
    std::string line;
    while (std::getline(sgwLogLines, line))
    {
        if (line.find("SendToS1uSocket") != std::string::npos &&
            line.find("0.0.0.0") != std::string::npos)
        {
            sendToS1uCalledWithZeroAddr = true;
            break;
        }
    }
    NS_TEST_EXPECT_MSG_EQ(sendToS1uCalledWithZeroAddr,
                          false,
                          "NrEpcSgwApplication::RecvFromS5uSocket must not insert 0.0.0.0 via "
                          "m_gnbByTeidMap[teid] or call SendToS1uSocket toward 0.0.0.0");
#endif

    NS_TEST_EXPECT_MSG_EQ(sgwIpv4TxToZeroCount,
                          0u,
                          "SGW must never transmit a GTP-U packet to 0.0.0.0");

    if (threwException)
    {
        return;
    }

    NS_TEST_EXPECT_MSG_EQ(createSessionRespCount,
                          3u,
                          "Expected 3 CreateSessionResponse messages (UE 1, UE 2, UE 1 re-attach)");
    NS_TEST_EXPECT_MSG_EQ(deleteSessionRespCount,
                          2u,
                          "Expected 2 DeleteSessionResponse messages (initial + duplicate)");
    NS_TEST_EXPECT_MSG_EQ(deleteSessionAcceptedCount,
                          2u,
                          "Expected REQUEST_ACCEPTED on DeleteSessionResponse messages");
    NS_TEST_EXPECT_MSG_NE(initialUe1Qfi1Teid, 0u, "UE 1 QFI 1 TEID must be allocated");
    NS_TEST_EXPECT_MSG_NE(initialUe1Qfi3Teid, 0u, "UE 1 QFI 3 TEID must be allocated");
    NS_TEST_EXPECT_MSG_NE(initialUe2Qfi1Teid, 0u, "UE 2 QFI 1 TEID must be allocated");
    NS_TEST_EXPECT_MSG_NE(reattachUe1Qfi1Teid, 0u, "Re-attached UE 1 TEID must be allocated");
    NS_TEST_EXPECT_MSG_NE(reattachUe1Qfi1Teid,
                          initialUe1Qfi1Teid,
                          "Re-attached UE 1 should receive a fresh TEID");

    uint32_t baselineUe1Qfi1 = 0;
    uint32_t baselineUe1Qfi3 = 0;
    uint32_t postRespDeletedOrUnknown = 0;
    uint32_t siblingUe2Rx = 0;
    uint32_t reattachUe1Rx = 0;

    for (const auto& obs : gnbRxPackets)
    {
        if (obs.rxTime < MilliSeconds(300))
        {
            if (obs.teid == initialUe1Qfi1Teid && obs.hasPduSessionContainer &&
                obs.pduType == NrGtpuHeader::DL_PDU_SESSION_INFORMATION && obs.qfi == 1)
            {
                ++baselineUe1Qfi1;
            }
            else if (obs.teid == initialUe1Qfi3Teid && obs.hasPduSessionContainer &&
                     obs.pduType == NrGtpuHeader::DL_PDU_SESSION_INFORMATION && obs.qfi == 3)
            {
                ++baselineUe1Qfi3;
            }
        }
        if (obs.rxTime >= MilliSeconds(450) &&
            (obs.teid == initialUe1Qfi1Teid || obs.teid == initialUe1Qfi3Teid ||
             obs.teid == kUnknownTeid))
        {
            ++postRespDeletedOrUnknown;
        }
        if (obs.teid == initialUe2Qfi1Teid && obs.hasPduSessionContainer &&
            obs.pduType == NrGtpuHeader::DL_PDU_SESSION_INFORMATION && obs.qfi == 1)
        {
            ++siblingUe2Rx;
        }
        if (obs.rxTime >= MilliSeconds(820) && obs.teid == reattachUe1Qfi1Teid &&
            obs.hasPduSessionContainer &&
            obs.pduType == NrGtpuHeader::DL_PDU_SESSION_INFORMATION && obs.qfi == 1)
        {
            ++reattachUe1Rx;
        }
    }

    NS_TEST_EXPECT_MSG_EQ(baselineUe1Qfi1,
                          1u,
                          "Baseline DL packet for UE 1 QFI 1 must reach gNB with QFI=1");
    NS_TEST_EXPECT_MSG_EQ(baselineUe1Qfi3,
                          1u,
                          "Baseline DL packet for UE 1 QFI 3 must reach gNB with QFI=3");
    NS_TEST_EXPECT_MSG_EQ(postRespDeletedOrUnknown,
                          0u,
                          "Stale deleted TEID and unknown TEID DL GTP-U packets after session "
                          "deletion must be dropped (0 forwarded to S1-U)");
    NS_TEST_EXPECT_MSG_EQ(siblingUe2Rx,
                          4u,
                          "Active sibling UE 2 must receive all 4 DL packets unaffected by UE 1 "
                          "session deletion");
    NS_TEST_EXPECT_MSG_EQ(reattachUe1Rx,
                          1u,
                          "Re-attached UE 1 must receive DL packet on its fresh TEID with QFI=1");
}

void
NrEpcSgwDeleteSessionAndPgwRemoveFlowTestCase::RunEpcHelperCancelLocationTest()
{
    /**
     * @brief Local S1 SAP user forwarding UeContextReleaseCommand to UeContextRelease(rnti),
     *        matching real NrGnbRrc teardown semantics during MME CancelLocation.
     */
    class CancelAwareS1SapUser : public NrEpcGnbS1SapUser
    {
      public:
        /**
         * @brief Bind the gNB S1 SAP provider used for UeContextRelease forwarding.
         *
         * @param provider Pointer to NrEpcGnbApplication's S1 SAP provider.
         */
        void SetProvider(NrEpcGnbS1SapProvider* provider)
        {
            m_provider = provider;
        }

        void InitialContextSetupRequest(InitialContextSetupRequestParameters) override
        {
        }

        void DataRadioBearerSetupRequest(DataRadioBearerSetupRequestParameters) override
        {
        }

        void PathSwitchRequestAcknowledge(PathSwitchRequestAcknowledgeParameters) override
        {
        }

        void UeContextReleaseCommand(uint64_t, uint16_t rnti) override
        {
            if (m_provider)
            {
                m_provider->UeContextRelease(rnti);
            }
        }

      private:
        NrEpcGnbS1SapProvider* m_provider{nullptr}; ///< gNB S1 SAP provider
    };

    // Declare stack S1 SAP user before simGuard so it strictly outlives Simulator::Destroy().
    CancelAwareS1SapUser s1SapUser;
    EpcTestSimulatorGuard simGuard;
    EpcTestObjectGuard epcObjGuard;

    Ptr<NrPointToPointEpcHelper> epcHelper =
        CreateObjectWithAttributes<NrPointToPointEpcHelper>("S5LinkDelay",
                                                            TimeValue(MilliSeconds(50)));
    epcObjGuard.objects.push_back(epcHelper);
    auto [remoteHost, remoteHostIpv4Addr] =
        epcHelper->SetupRemoteHost("100Gb/s", 2500, MilliSeconds(1));
    (void)remoteHostIpv4Addr;

    Ptr<Node> gnb = CreateObject<Node>();
    epcObjGuard.objects.push_back(gnb);
    NodeContainer ues;
    ues.Create(2);

    NodeContainer cell;
    cell.Add(ues);
    cell.Add(gnb);

    CsmaHelper csmaCell;
    NetDeviceContainer cellDevices = csmaCell.Install(cell);
    Ptr<NetDevice> gnbDevice = cellDevices.Get(2);
    epcHelper->AddGnb(gnb, gnbDevice, 1);

    Ptr<NrEpcGnbApplication> gnbApp = gnb->GetApplication(0)->GetObject<NrEpcGnbApplication>();
    NS_TEST_ASSERT_MSG_NE(gnbApp, nullptr, "Cannot retrieve NrEpcGnbApplication");

    s1SapUser.SetProvider(gnbApp->GetS1SapProvider());
    struct DetachS1SapUserGuard
    {
        Ptr<NrEpcGnbApplication> app; ///< gNB EPC application to detach
        ~DetachS1SapUserGuard()
        {
            if (app)
            {
                app->SetS1SapUser(nullptr);
            }
        }
    } detachGuard{gnbApp};
    gnbApp->SetS1SapUser(&s1SapUser);

    InternetStackHelper internet;
    internet.Install(ues);

    constexpr uint16_t kPort = 1234;
    constexpr uint32_t kPktSize = 100;
    constexpr uint32_t kUe2Packets = 50;
    Ptr<PacketSink> ue1Sink;
    Ptr<PacketSink> ue2Sink;

    for (uint32_t u = 0; u < 2; ++u)
    {
        Ptr<NetDevice> ueDev = cellDevices.Get(u);
        Ipv4InterfaceContainer ueIf = epcHelper->AssignUeIpv4Address(NetDeviceContainer(ueDev));
        ues.Get(u)->GetObject<Ipv4>()->SetAttribute("IpForward", BooleanValue(false));

        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), kPort));
        ApplicationContainer sinkApps = sinkHelper.Install(ues.Get(u));
        sinkApps.Start(MilliSeconds(100));
        sinkApps.Stop(Seconds(1.2));
        if (u == 0)
        {
            ue1Sink = sinkApps.Get(0)->GetObject<PacketSink>();
        }
        else
        {
            ue2Sink = sinkApps.Get(0)->GetObject<PacketSink>();
        }

        UdpEchoClientHelper client(ueIf.GetAddress(0), kPort);
        client.SetAttribute("MaxPackets", UintegerValue(kUe2Packets));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        client.SetAttribute("PacketSize", UintegerValue(kPktSize));
        ApplicationContainer clientApps = client.Install(remoteHost);
        clientApps.Start(MilliSeconds(200));
        clientApps.Stop(Seconds(1.0));

        const uint64_t imsi = u + 1;
        epcHelper->AddUe(ueDev, imsi);
        epcHelper->ActivateQosFlow(ueDev,
                                   imsi,
                                   NrQosRule::Default(),
                                   NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT));
        Simulator::Schedule(MilliSeconds(10),
                            &NrEpcGnbS1SapProvider::InitialUeMessage,
                            gnbApp->GetS1SapProvider(),
                            imsi,
                            static_cast<uint16_t>(imsi));
    }

    uint64_t ue1RxAtCancel = 0;
    uint64_t ue1RxAfterDrain = 0;

    // Trigger MME CancelLocation(IMSI 1) while DL packets are actively in flight on the 50 ms S5.
    Simulator::Schedule(MilliSeconds(505), [&]() {
        ue1RxAtCancel = ue1Sink->GetTotalRx();
        epcHelper->GetMmeApplication()->CancelLocation(1);
    });
    Simulator::Schedule(MilliSeconds(520), [&]() { ue1RxAfterDrain = ue1Sink->GetTotalRx(); });

    bool threwException = false;
    std::string exceptionMsg;
    Simulator::Stop(Seconds(1.2));
    try
    {
        Simulator::Run();
    }
    catch (const std::out_of_range& e)
    {
        threwException = true;
        exceptionMsg = std::string("std::out_of_range: ") + e.what();
    }
    catch (const std::exception& e)
    {
        threwException = true;
        exceptionMsg = std::string("std::exception: ") + e.what();
    }

    NS_TEST_EXPECT_MSG_EQ(threwException,
                          false,
                          "NrPointToPointEpcHelper CancelLocation with S5LinkDelay=50 ms and "
                          "in-flight DL traffic must not throw (got: "
                              << exceptionMsg << ")");
    if (threwException)
    {
        return;
    }

    NS_TEST_EXPECT_MSG_GT(ue1RxAtCancel,
                          0u,
                          "UE 1 must receive baseline DL traffic before CancelLocation");
    NS_TEST_EXPECT_MSG_EQ(ue1Sink->GetTotalRx(),
                          ue1RxAfterDrain,
                          "UE 1 must receive no further DL bytes after CancelLocation teardown");
    NS_TEST_EXPECT_MSG_EQ(ue2Sink->GetTotalRx(),
                          kUe2Packets * kPktSize,
                          "Sibling UE 2 must receive all DL bytes across UE 1 CancelLocation");
}

void
NrEpcSgwDeleteSessionAndPgwRemoveFlowTestCase::DoRun()
{
    RunDelayedS5ComponentTest();
    RunEpcHelperCancelLocationTest();
    RunPgwRemoveFlowNoUafTest();
}

void
NrEpcSgwDeleteSessionAndPgwRemoveFlowTestCase::RunPgwRemoveFlowNoUafTest()
{
    std::vector<uint32_t> sgwS5uRxTeids;
    uint32_t createSessionRespCount = 0;
    uint32_t deleteSessionRespCount = 0;
    std::ostringstream pgwLogCapture;

    EpcTestSimulatorGuard simGuard;
    EpcTestObjectGuard objGuard;

    Ptr<Node> sgwNode = CreateObject<Node>();
    Ptr<Node> pgwNode = CreateObject<Node>();
    objGuard.objects.push_back(sgwNode);
    objGuard.objects.push_back(pgwNode);

    InternetStackHelper internet;
    internet.Install(sgwNode);
    internet.Install(pgwNode);

    PointToPointHelper s5P2p;
    s5P2p.SetDeviceAttribute("DataRate", DataRateValue(DataRate("10Gb/s")));
    s5P2p.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
    NetDeviceContainer s5Devs = s5P2p.Install(sgwNode, pgwNode);

    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.50.0.0", "255.255.255.252");
    Ipv4InterfaceContainer s5Ifs = ipv4.Assign(s5Devs);
    const Ipv4Address sgwS5Addr = s5Ifs.GetAddress(0);
    const Ipv4Address pgwS5Addr = s5Ifs.GetAddress(1);

    const TypeId udpTid = TypeId::LookupByName("ns3::UdpSocketFactory");

    Ptr<VirtualNetDevice> tunDev = CreateObject<VirtualNetDevice>();
    tunDev->SetAddress(Mac48Address::Allocate());
    pgwNode->AddDevice(tunDev);

    Ptr<VirtualNetDevice> unstructDev = CreateObject<VirtualNetDevice>();
    unstructDev->SetAddress(Mac48Address::Allocate());
    pgwNode->AddDevice(unstructDev);

    Ptr<Socket> pgwS5uSocket = Socket::CreateSocket(pgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(pgwS5uSocket->Bind(InetSocketAddress(pgwS5Addr, kGtpuUdpPort)),
                          0,
                          "Failed to bind PGW S5-U socket");
    Ptr<Socket> pgwS5cSocket = Socket::CreateSocket(pgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(pgwS5cSocket->Bind(InetSocketAddress(pgwS5Addr, kGtpcUdpPort)),
                          0,
                          "Failed to bind PGW S5-C socket");

    Ptr<NrEpcPgwApplication> pgwApp =
        CreateObject<NrEpcPgwApplication>(tunDev, pgwS5Addr, pgwS5uSocket, pgwS5cSocket);
    pgwNode->AddApplication(pgwApp);
    pgwApp->AddSgw(sgwS5Addr);

    const Ipv4Address remoteHostAddr("1.0.0.2");
    const Ipv4Address ue1Addr("7.0.0.2");
    const Ipv4Address ue2Addr("7.0.0.3");
    constexpr uint16_t kUnstructProto = 0x88b5;

    pgwApp->AddUe(1);
    pgwApp->SetUeAddress(1, ue1Addr);
    pgwApp->AddUnstructuredSession(1, 4, kUnstructProto, unstructDev);
    pgwApp->AddUe(2);
    pgwApp->SetUeAddress(2, ue2Addr);

    // SGW S5-C and S5-U peer sockets
    Ptr<Socket> sgwS5cSocket = Socket::CreateSocket(sgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(sgwS5cSocket->Bind(InetSocketAddress(sgwS5Addr, kGtpcUdpPort)),
                          0,
                          "Failed to bind SGW S5-C socket");
    objGuard.sockets.push_back(sgwS5cSocket);
    sgwS5cSocket->SetRecvCallback(Callback<void, Ptr<Socket>>([&](Ptr<Socket> sock) {
        while (Ptr<Packet> pkt = sock->Recv())
        {
            NrGtpcHeader hdr;
            pkt->PeekHeader(hdr);
            if (hdr.GetMessageType() == NrGtpcHeader::CreateSessionResponse)
            {
                ++createSessionRespCount;
            }
            else if (hdr.GetMessageType() == NrGtpcHeader::DeleteSessionResponse)
            {
                ++deleteSessionRespCount;
            }
        }
    }));

    Ptr<Socket> sgwS5uSocket = Socket::CreateSocket(sgwNode, udpTid);
    NS_TEST_ASSERT_MSG_EQ(sgwS5uSocket->Bind(InetSocketAddress(sgwS5Addr, kGtpuUdpPort)),
                          0,
                          "Failed to bind SGW S5-U socket");
    objGuard.sockets.push_back(sgwS5uSocket);
    sgwS5uSocket->SetRecvCallback(Callback<void, Ptr<Socket>>([&](Ptr<Socket> sock) {
        while (Ptr<Packet> pkt = sock->Recv())
        {
            NrGtpuHeader gtpu;
            pkt->RemoveHeader(gtpu);
            sgwS5uRxTeids.push_back(gtpu.GetTeid());
        }
    }));

    constexpr uint32_t kUe1Qfi1Teid = 101;
    constexpr uint32_t kUe1Qfi3Teid = 102;
    constexpr uint32_t kUe1Qfi4Teid = 103;
    constexpr uint32_t kUe2Qfi1Teid = 201;
    constexpr uint32_t kUe2Qfi3Teid = 202;

    auto sendPgwCreateSession =
        [&](uint64_t imsi,
            const std::vector<std::tuple<uint8_t, uint32_t, Ptr<NrQosRule>>>& specs) {
            NrGtpcCreateSessionRequestMessage msg;
            msg.SetImsi(imsi);
            msg.SetUliEcgi(1);
            NrGtpcHeader::Fteid_t sgwFteid;
            sgwFteid.interfaceType = NrGtpcHeader::S5_SGW_GTPC;
            sgwFteid.teid = static_cast<uint32_t>(imsi);
            sgwFteid.addr = sgwS5Addr;
            msg.SetSenderCpFteid(sgwFteid);

            std::list<NrGtpcCreateSessionRequestMessage::FlowContextToBeCreated> flows;
            for (const auto& [qfi, teid, rule] : specs)
            {
                NrGtpcCreateSessionRequestMessage::FlowContextToBeCreated fc{};
                fc.sgwS5uFteid.interfaceType = NrGtpcHeader::S5_SGW_GTPU;
                fc.sgwS5uFteid.teid = teid;
                fc.sgwS5uFteid.addr = sgwS5Addr;
                fc.qfi = qfi;
                fc.rule = rule;
                fc.flow = NrQosFlow(NrQosFlow::NGBR_VIDEO_TCP_DEFAULT);
                flows.push_back(fc);
            }
            msg.SetFlowContextsToBeCreated(flows);
            msg.SetTeid(0);
            msg.ComputeMessageLength();
            Ptr<Packet> p = Create<Packet>();
            p->AddHeader(msg);
            sgwS5cSocket->SendTo(p, 0, InetSocketAddress(pgwS5Addr, kGtpcUdpPort));
        };

    auto sendPgwDeleteFlowResponse = [&](uint64_t imsi, const std::list<uint8_t>& qfis) {
        NrGtpcDeleteFlowResponseMessage msg;
        msg.SetTeid(static_cast<uint32_t>(imsi));
        msg.SetCause(NrGtpcIes::REQUEST_ACCEPTED);
        msg.SetQosFlowIds(qfis);
        msg.ComputeMessageLength();
        Ptr<Packet> p = Create<Packet>();
        p->AddHeader(msg);
        sgwS5cSocket->SendTo(p, 0, InetSocketAddress(pgwS5Addr, kGtpcUdpPort));
    };

    auto sendPgwDeleteSessionRequest = [&](uint64_t imsi) {
        NrGtpcDeleteSessionRequestMessage msg;
        msg.SetTeid(static_cast<uint32_t>(imsi));
        msg.ComputeMessageLength();
        Ptr<Packet> p = Create<Packet>();
        p->AddHeader(msg);
        sgwS5cSocket->SendTo(p, 0, InetSocketAddress(pgwS5Addr, kGtpcUdpPort));
    };

    // t = 10 ms: Create sessions on PGW for IMSI 1 (default QFI 1, dedicated QFI 3, unstructured
    // QFI 4) and IMSI 2 (default QFI 1, dedicated QFI 3).
    Simulator::Schedule(MilliSeconds(10), [&]() {
        Ptr<NrQosRule> defRule1 = NrQosRule::Default();
        defRule1->SetQfi(1);
        Ptr<NrQosRule> unstructRule = NrQosRule::Unstructured(kUnstructProto);
        unstructRule->SetQfi(4);
        sendPgwCreateSession(1,
                             {
                                 {1, kUe1Qfi1Teid, defRule1},
                                 {3, kUe1Qfi3Teid, MakeDedicatedPortRule(3, 10, 5000)},
                                 {4, kUe1Qfi4Teid, unstructRule},
                             });

        Ptr<NrQosRule> defRule2 = NrQosRule::Default();
        defRule2->SetQfi(1);
        sendPgwCreateSession(2,
                             {
                                 {1, kUe2Qfi1Teid, defRule2},
                                 {3, kUe2Qfi3Teid, MakeDedicatedPortRule(3, 10, 6000)},
                             });
    });

    // t = 30 ms: Verify dedicated QFI 3 classifies to kUe1Qfi3Teid before removal.
    Simulator::Schedule(MilliSeconds(30), [&]() {
        pgwApp->RecvFromTunDevice(BuildIpv4UdpPacket(remoteHostAddr, ue1Addr, 5000, 1234, 48),
                                  Mac48Address(),
                                  Mac48Address(),
                                  iana::ieee802numbers::IPV4);
    });

#ifdef NS3_LOG_ENABLE
    PgwMapReclaimState reclaimState;
#endif

    // t = 50 ms: Arm heap reclamation right before RemoveFlow() calls via DeleteFlowResponse
    // (IP dedicated flow QFI 3, unstructured flow QFI 4, and duplicate non-existent QFI 3).
    Simulator::Schedule(MilliSeconds(50), [&]() {
#ifdef NS3_LOG_ENABLE
        reclaimState.armed = true;
#endif
        sendPgwDeleteFlowResponse(1, {3, 4});
    });
    Simulator::Schedule(MilliSeconds(60), [&]() {
        // Duplicate removal of already-deleted QFI 3 must safely handle it == end().
        sendPgwDeleteFlowResponse(1, {3});
    });

    // t = 70 ms: After QFI 3 removal, port 5000 traffic must fall back to default QFI 1
    // (kUe1Qfi1Teid), and unstructured QFI 4 must not transmit.
    Simulator::Schedule(MilliSeconds(70), [&]() {
#ifdef NS3_LOG_ENABLE
        reclaimState.armed = false;
#endif
        pgwApp->RecvFromTunDevice(BuildIpv4UdpPacket(remoteHostAddr, ue1Addr, 5000, 1234, 48),
                                  Mac48Address(),
                                  Mac48Address(),
                                  iana::ieee802numbers::IPV4);
        pgwApp->RecvFromUnstructuredDevice(1,
                                           4,
                                           Create<Packet>(32),
                                           Mac48Address(),
                                           Mac48Address(),
                                           kUnstructProto);
    });

    // t = 90 ms: Arm heap reclamation for DeleteSessionRequest -> RemoveFlows() -> RemoveFlow()
    // across both IMSI 2 (two flows) and IMSI 1 (remaining default flow).
    Simulator::Schedule(MilliSeconds(90), [&]() {
#ifdef NS3_LOG_ENABLE
        reclaimState.armed = true;
#endif
        sendPgwDeleteSessionRequest(2);
        sendPgwDeleteSessionRequest(1);
    });

    // t = 120 ms: Disarm reclamation and verify all flows are removed (0 S5-U packets sent).
    Simulator::Schedule(MilliSeconds(120), [&]() {
#ifdef NS3_LOG_ENABLE
        reclaimState.armed = false;
#endif
        pgwApp->RecvFromTunDevice(BuildIpv4UdpPacket(remoteHostAddr, ue1Addr, 4000, 1234, 48),
                                  Mac48Address(),
                                  Mac48Address(),
                                  iana::ieee802numbers::IPV4);
        pgwApp->RecvFromTunDevice(BuildIpv4UdpPacket(remoteHostAddr, ue2Addr, 6000, 1234, 48),
                                  Mac48Address(),
                                  Mac48Address(),
                                  iana::ieee802numbers::IPV4);
    });

    {
#ifdef NS3_LOG_ENABLE
        ScopedLogComponentState pgwLogState(
            "NrEpcPgwApplication",
            static_cast<LogLevel>(LOG_LEVEL_INFO | LOG_PREFIX_TIME));
        ScopedClogAndTimePrinterGuard clogGuard(pgwLogCapture, &reclaimState);
#endif
        Simulator::Stop(MilliSeconds(150));
        Simulator::Run();
    }

    NS_TEST_EXPECT_MSG_EQ(createSessionRespCount, 2u, "Expected 2 CreateSessionResponse messages");
    NS_TEST_EXPECT_MSG_EQ(deleteSessionRespCount, 2u, "Expected 2 DeleteSessionResponse messages");
    NS_TEST_EXPECT_MSG_EQ(sgwS5uRxTeids.size(),
                          2u,
                          "Expected exactly 2 S5-U DL packets (before QFI 3 removal + fallback to "
                          "QFI 1; 0 after DeleteSessionRequest)");
    if (sgwS5uRxTeids.size() == 2u)
    {
        NS_TEST_EXPECT_MSG_EQ(sgwS5uRxTeids[0],
                              kUe1Qfi3Teid,
                              "Before QFI 3 removal, port 5000 DL packet must use QFI 3 TEID");
        NS_TEST_EXPECT_MSG_EQ(sgwS5uRxTeids[1],
                              kUe1Qfi1Teid,
                              "After QFI 3 removal, port 5000 DL packet must fall back to QFI 1");
    }

#ifdef NS3_LOG_ENABLE
    NS_TEST_EXPECT_MSG_GT(reclaimState.hookCalls,
                          0u,
                          "TimePrinter heap-reclamation hook must have executed during RemoveFlow");

    const std::string poisonStr = std::to_string(kPoisonTeid);
    const std::string logs = pgwLogCapture.str();
    NS_TEST_EXPECT_MSG_EQ(logs.find(poisonStr) != std::string::npos,
                          false,
                          "NrEpcPgwApplication::NrUeInfo::RemoveFlow dereferenced invalidated "
                          "map iterator after erase() under NS_LOG_INFO (read reclaimed poison "
                          "TEID "
                              << poisonStr << ")");

    // Validate every "Removed entry from TEID: <teid> by flow ID: <qfi>" log line if emitted.
    const std::string prefix = "Removed entry from TEID: ";
    const std::string mid = " by flow ID: ";
    std::vector<std::pair<uint8_t, uint32_t>> loggedRemovals;
    std::istringstream iss(logs);
    std::string line;
    while (std::getline(iss, line))
    {
        const std::size_t pos = line.find(prefix);
        if (pos == std::string::npos)
        {
            continue;
        }
        const std::size_t midPos = line.find(mid, pos + prefix.size());
        if (midPos == std::string::npos)
        {
            continue;
        }
        const uint32_t loggedTeid = static_cast<uint32_t>(
            std::stoul(line.substr(pos + prefix.size(), midPos - (pos + prefix.size()))));
        const uint8_t loggedQfi =
            static_cast<uint8_t>(std::stoul(line.substr(midPos + mid.size())));
        loggedRemovals.emplace_back(loggedQfi, loggedTeid);
    }

    const std::vector<std::pair<uint8_t, uint32_t>> expectedRemovals = {
        {3, kUe1Qfi3Teid},
        {4, kUe1Qfi4Teid},
        {1, kUe2Qfi1Teid},
        {3, kUe2Qfi3Teid},
        {1, kUe1Qfi1Teid},
    };
    if (!loggedRemovals.empty())
    {
        NS_TEST_EXPECT_MSG_EQ(loggedRemovals.size(),
                              expectedRemovals.size(),
                              "Unexpected count of RemoveFlow TEID log lines");
        for (std::size_t idx = 0; idx < std::min(loggedRemovals.size(), expectedRemovals.size());
             ++idx)
        {
            NS_TEST_EXPECT_MSG_EQ(loggedRemovals[idx].first,
                                  expectedRemovals[idx].first,
                                  "Logged QFI mismatch in RemoveFlow at index " << idx);
            NS_TEST_EXPECT_MSG_EQ(loggedRemovals[idx].second,
                                  expectedRemovals[idx].second,
                                  "Logged TEID mismatch in RemoveFlow at index "
                                      << idx
                                      << " (indicates UAF read of invalidated map iterator)");
        }
    }
#endif // NS3_LOG_ENABLE
}

/**
 * Test that the S1-U interface implementation works correctly
 */
class NrEpcS1uDlTestSuite : public TestSuite
{
  public:
    NrEpcS1uDlTestSuite();

} g_NrEpcS1uDlTestSuiteInstance;

NrEpcS1uDlTestSuite::NrEpcS1uDlTestSuite()
    : TestSuite("nr-epc-s1u-downlink", Type::SYSTEM)
{
    std::vector<GnbDlTestData> v1;
    GnbDlTestData e1;
    NrUeDlTestData f1(1, 100);
    e1.ues.push_back(f1);
    v1.push_back(e1);
    AddTestCase(new NrEpcS1uDlTestCase("1 gNB, 1UE", v1), TestCase::Duration::QUICK);

    std::vector<GnbDlTestData> v2;
    GnbDlTestData e2;
    NrUeDlTestData f2_1(1, 100);
    e2.ues.push_back(f2_1);
    NrUeDlTestData f2_2(2, 200);
    e2.ues.push_back(f2_2);
    v2.push_back(e2);
    AddTestCase(new NrEpcS1uDlTestCase("1 gNB, 2UEs", v2), TestCase::Duration::QUICK);

    std::vector<GnbDlTestData> v3;
    v3.push_back(e1);
    v3.push_back(e2);
    AddTestCase(new NrEpcS1uDlTestCase("2 gNBs", v3), TestCase::Duration::QUICK);

    GnbDlTestData e3;
    NrUeDlTestData f3_1(3, 50);
    e3.ues.push_back(f3_1);
    NrUeDlTestData f3_2(5, 1472);
    e3.ues.push_back(f3_2);
    NrUeDlTestData f3_3(1, 1);
    e3.ues.push_back(f3_2);
    std::vector<GnbDlTestData> v4;
    v4.push_back(e3);
    v4.push_back(e1);
    v4.push_back(e2);
    AddTestCase(new NrEpcS1uDlTestCase("3 gNBs", v4), TestCase::Duration::QUICK);

    std::vector<GnbDlTestData> v5;
    GnbDlTestData e5;
    NrUeDlTestData f5(10, 3000);
    e5.ues.push_back(f5);
    v5.push_back(e5);
    AddTestCase(new NrEpcS1uDlTestCase("1 gNB, 10 pkts 3000 bytes each", v5),
                TestCase::Duration::QUICK);

    std::vector<GnbDlTestData> v6;
    GnbDlTestData e6;
    NrUeDlTestData f6(50, 3000);
    e6.ues.push_back(f6);
    v6.push_back(e6);
    AddTestCase(new NrEpcS1uDlTestCase("1 gNB, 50 pkts 3000 bytes each", v6),
                TestCase::Duration::QUICK);

    std::vector<GnbDlTestData> v7;
    GnbDlTestData e7;
    NrUeDlTestData f7(10, 15000);
    e7.ues.push_back(f7);
    v7.push_back(e7);
    AddTestCase(new NrEpcS1uDlTestCase("1 gNB, 10 pkts 15000 bytes each", v7),
                TestCase::Duration::QUICK);

    std::vector<GnbDlTestData> v8;
    GnbDlTestData e8;
    NrUeDlTestData f8(100, 15000);
    e8.ues.push_back(f8);
    v8.push_back(e8);
    AddTestCase(new NrEpcS1uDlTestCase("1 gNB, 100 pkts 15000 bytes each", v8),
                TestCase::Duration::QUICK);

    AddTestCase(new NrEpcSgwDeleteSessionAndPgwRemoveFlowTestCase(), TestCase::Duration::QUICK);
}
