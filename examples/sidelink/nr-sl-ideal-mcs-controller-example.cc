// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

/**
 * @ingroup examples
 * @file nr-sl-ideal-mcs-controller-example.cc
 * @brief A simple example using the NrSlIdealMcsController
 *
 * Two packets are sent using dynamic grants.  Changing the
 * distance changes the received SINR, which changes
 * the MCS selected for the second packet (the first packet has
 * no transmission history to inform the selection).  The number
 * of packets can be increased beyond two.
 *
 * The Urban Microcell (UMi) LOS path loss model from WINNER+ B1
 * model is used.  The fading error model may be static or EPA.
 *
 * The command line arguments are:
 * - distance (in m)
 * - errorModel (static or epa)
 * - maxPackets
 *
 * The observed output is the number of packets sent and received,
 * the distance, the output of the McsChange trace source of the
 * scheduler, and the output of the SCI-1 transmission trace that
 * indicates the last MCS value used in the SCI-1 (second packet)
 *
 * The default distance is appropriate for MCS 0 using the static
 * error model.
 *
 * The example can be run with NS_LOG="NrSlIdealMcsControllerExample"
 * for more information.
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/nr-module.h"
#include "ns3/propagation-module.h"
#include "ns3/spectrum-module.h"

#include <iomanip>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlIdealMcsControllerExample");

double distance;                                          //!< Distance between UEs (m)
std::vector<uint8_t> mcsChanges;                          //!< MCS values from the MCS change trace
std::vector<std::pair<Time, uint8_t>> pscchTransmissions; //!< Time and MCS of each SCI-1

/**
 * Trace sink for MCS changes
 * @param dstL2Id the destination L2 ID
 * @param oldMcs the previous MCS
 * @param newMcs the new MCS
 */
void
McsChange(uint32_t dstL2Id, uint8_t oldMcs, uint8_t newMcs)
{
    if (oldMcs != newMcs)
    {
        NS_LOG_INFO("MCS change from " << +oldMcs << " to " << +newMcs << " towards destination "
                                       << dstL2Id);
    }
    mcsChanges.push_back(newMcs);
}

/**
 * Trace sink for PSCCH scheduling; records the MCS announced in SCI-1
 * @param params the PSCCH scheduling parameters
 */
void
SlPscchScheduling(SlPscchUeMacStatParameters params)
{
    NS_LOG_INFO("MCS announced in SCI-1: " << +params.mcs);
    pscchTransmissions.emplace_back(Now(), params.mcs);
}

/**
 * @brief Create the sidelink traffic applications for one transmitter-receiver pair
 *
 * @param clientDevice the transmitting device
 * @param serverDevice the receiving device
 * @param destination the destination IP address
 * @param port the destination port
 * @param slInfo the sidelink bearer information
 * @param maxPackets the number of packets to send
 * @param packetSize the packet size in bytes
 * @param interval the packet interval
 * @param applicationJitterTime the maximum random application start jitter
 * @param nrSlHelper the sidelink helper
 * @param startTime the bearer activation time
 * @param finalSimTime the time to stop the client application
 * @param streamIndex the random variable stream index to assign
 * @return a tuple of client and server application containers
 */
std::tuple<ApplicationContainer, ApplicationContainer> CreateTraffic(Ptr<NetDevice> clientDevice,
                                                                     Ptr<NetDevice> serverDevice,
                                                                     Ipv4Address destination,
                                                                     uint16_t port,
                                                                     SidelinkInfo slInfo,
                                                                     uint32_t maxPackets,
                                                                     uint32_t packetSize,
                                                                     Time interval,
                                                                     Time applicationJitterTime,
                                                                     Ptr<NrSlHelper> nrSlHelper,
                                                                     Time startTime,
                                                                     Time finalSimTime,
                                                                     int64_t streamIndex);

uint32_t rxByteCounter = 0; //!< Received bytes
uint32_t txByteCounter = 0; //!< Transmitted bytes
uint32_t rxPktCounter = 0;  //!< Received packets
uint32_t txPktCounter = 0;  //!< Transmitted packets

/**
 * @brief Method to listen to the packet sink application trace Rx.
 * @param packet The packet
 * @param from The address of the transmitter
 */
void
ReceivePacket(Ptr<const Packet> packet, const Address& from [[maybe_unused]])
{
    rxByteCounter += packet->GetSize();
    rxPktCounter++;
}

/**
 * @brief Method to listen to the transmitting application trace Tx.
 * @param packet The packet
 */
void
TransmitPacket(Ptr<const Packet> packet)
{
    txByteCounter += packet->GetSize();
    txPktCounter++;
}

int
main(int argc, char* argv[])
{
    // Topology
    double distance(1000); // meters

    // Traffic parameters
    uint32_t packetSize = 50; // bytes. Keep below 57 bytes to avoid RLC segmentation;
                              // account for 20 (IPv4) + 8 (UDP) + 2 (RLC) + 5 (SCI-2A)
                              // = 35 bytes overhead.
    uint16_t maxPackets = 2;

    // The application should start at time 10 seconds or later to allow the routing to converge
    Time trafficStartTime(Seconds(2)); // Time to start the traffic in the application layer
                                       // Actual start time will be at 3 sec

    // NR parameters
    uint16_t numerologyBwpSl(0);          // The numerology to be used in sidelink bandwidth part
    double centralFrequencyBandSl(793e6); // band n14 (793 MHz)
    double bandwidthBandSl(10e6);         // Units of Hz
    double txPower(23);                   // Units of dBm
    std::string errorModelType("static"); // error model type (static or epa)

    int64_t randomStreamIndex(1000);
    int64_t randomStreamIncrement(1000);
    [[maybe_unused]] int64_t streamsUsed(0);

    CommandLine cmd;
    cmd.Usage("Sidelink ideal MCS controller example");
    cmd.AddValue("errorModel", "Loss model type (static or epa)", errorModelType);
    cmd.AddValue("distance", "Distance in meters", distance);
    cmd.AddValue("maxPackets", "Max packets", maxPackets);
    cmd.Parse(argc, argv);

    // Check if the frequency is in the allowed range.
    NS_ABORT_IF(centralFrequencyBandSl > 6e9);

    // Simulation timeline parameters
    Time simTime(trafficStartTime + Seconds(maxPackets + 1));

    // Create channel before nodes
    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto lossModel = CreateObject<LogDistancePropagationLossModel>();
    // Urban Microcell (UMi) LOS model from WINNER+ B1 model, also in NIST LLS
    // The NIST LLS code is:
    // 40 * log10(d_m) + 7.56 - 17.3 * log10(hBS_e) - 17.3 * log10(hMS_e) + 2.7 * log10(f_GHz);
    // We can represent this by the ns-3 LogDistance model by setting the exponent to 4
    // and by setting the ReferenceLoss attribute to the other terms.  The heights are
    // 1.5m.
    //
    // Using this loss model and the static error model:
    // - the distance of 1200m can be used to send at MCS 0
    // - the distance of 800m can be used to send at MCS 14
    // - the distance of 400m can be used to send at MCS 28
    //
    double referenceLoss =
        7.56 - 2 * 17.3 * std::log10(1.5) + 2.7 * std::log10(centralFrequencyBandSl / 1e9);
    lossModel->GetObject<LogDistancePropagationLossModel>()->SetAttribute("Exponent",
                                                                          DoubleValue(4));
    lossModel->GetObject<LogDistancePropagationLossModel>()->SetAttribute(
        "ReferenceLoss",
        DoubleValue(referenceLoss));
    channel->AddPropagationLossModel(lossModel);

    // Node and mobility configuration
    NodeContainer nodes;
    auto node = CreateObject<Node>();
    auto mm = CreateObject<ConstantPositionMobilityModel>();
    mm->SetPosition(Vector(0, 0, 0));
    node->AggregateObject(mm);
    nodes.Add(node);
    node = CreateObject<Node>();
    mm = CreateObject<ConstantPositionMobilityModel>();
    mm->SetPosition(Vector(distance, 0, 0));
    node->AggregateObject(mm);
    nodes.Add(node);

    // Configure NR SL
    auto nrHelper = CreateObject<NrSlHelper>();
    if (errorModelType == "static")
    {
        nrHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    }
    else if (errorModelType == "epa")
    {
        nrHelper->SetSlErrorModelTypeId(NrSlEpaErrorModel::GetTypeId());
    }

    // Configure any attributes for the UE SL configuration and then install to the nodes
    nrHelper->SetPc5PhyAttribute("TxPower", DoubleValue(txPower));
    nrHelper->SetPc5MacAttribute("EnableSensing", BooleanValue(true));
    nrHelper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    nrHelper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(0));
    nrHelper->SetSlMcsControllerTypeId(NrSlIdealMcsController::GetTypeId());

    // Sidelink preconfiguration: the values not set here are the defaults of
    // NrSlPreconfigurationFactory
    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("Numerology", UintegerValue(numerologyBwpSl));
    slPreconfig->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));

    // Add NR SL devices, on a single sidelink bandwidth part, to the nodes
    auto netDevices = nrHelper->InstallPc5UeDevice(nodes,
                                                   channel,
                                                   centralFrequencyBandSl,
                                                   bandwidthBandSl,
                                                   slPreconfig);

    // Configure internet
    InternetStackHelper internet;
    internet.Install(nodes);
    streamsUsed = internet.AssignStreams(nodes, randomStreamIndex);
    randomStreamIndex += randomStreamIncrement;

    // Assign IP address for the UEs
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ipIfaces = addrHelper.Assign(netDevices);

    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = false;
    slInfo.m_pdb = MilliSeconds(20);
    slInfo.m_dynamic = true;
    slInfo.m_dstL2Id = 2;
    slInfo.m_castType = SidelinkInfo::CastType::Unicast;
    slInfo.m_priority = 1;           // this is unused
    slInfo.m_rri = MilliSeconds(20); // this is unused
    uint16_t port = 8000;
    Time trafficInterval = Seconds(1);
    Time applicationJitterTime = Seconds(0);
    auto [clientApps, serverApps] = CreateTraffic(netDevices.Get(0),
                                                  netDevices.Get(1),
                                                  ipIfaces.GetAddress(1),
                                                  port,
                                                  slInfo,
                                                  maxPackets,
                                                  packetSize,
                                                  trafficInterval,
                                                  applicationJitterTime,
                                                  nrHelper,
                                                  trafficStartTime,
                                                  simTime,
                                                  randomStreamIndex);

    // Trace receptions
    std::ostringstream path;
    path << "/NodeList/1/ApplicationList/0/$ns3::PacketSink/Rx";
    Config::ConnectWithoutContext(path.str(), MakeCallback(&ReceivePacket));
    path.str("");
    path << "/NodeList/0/ApplicationList/0/$ns3::OnOffApplication/Tx";
    Config::ConnectWithoutContext(path.str(), MakeCallback(&TransmitPacket));
    path.str("");

    // Trace MCS change
    NrSlTraceHelper traceHelper;
    auto scheduler = traceHelper.GetNrSlUeMacScheduler(nodes.Get(0), centralFrequencyBandSl)
                         ->GetObject<NrSlUeMacSchedulerDefault>();
    scheduler->TraceConnectWithoutContext("McsChange", MakeCallback(&McsChange));
    // Trace the use of the MCS change by the transmitting NrSlUeMac
    auto mac = traceHelper.GetNrSlUeMac(nodes.Get(0), centralFrequencyBandSl);
    mac->TraceConnectWithoutContext("SlPscchScheduling", MakeCallback(&SlPscchScheduling));

    /******************* Set random variable stream numbers **************************/
    randomStreamIndex += randomStreamIncrement;
    streamsUsed = nrHelper->AssignStreams(netDevices, randomStreamIndex);
    randomStreamIndex += randomStreamIncrement;
    streamsUsed += ApplicationHelper::AssignStreamsToAllApps(nodes, randomStreamIndex);
    /******************* End set random variable stream numbers **********************/

    Simulator::Stop(simTime + TimeStep(1));
    Simulator::Run();

    std::cout << "Total Tx packets = " << txPktCounter << std::endl;
    std::cout << "Total Rx packets = " << rxPktCounter << std::endl;
    if (mcsChanges.size() > 1)
    {
        std::cout << "Distance " << distance << " m; final MCS changed to " << +mcsChanges.back()
                  << std::endl;
    }
    else
    {
        std::cout << "Distance " << distance << " m; no MCS changes after initialization"
                  << std::endl;
    }
    NS_ASSERT_MSG(!pscchTransmissions.empty(), "Expected at least one SCI-1");
    const auto& [scheduledTime, mcs] = pscchTransmissions.back();
    std::cout << "Distance " << distance << " m; last MCS value signaled in SCI-1 was MCS " << +mcs
              << " at time " << scheduledTime.As(Time::S) << std::endl;

    Simulator::Destroy();
    return 0;
}

std::tuple<ApplicationContainer, ApplicationContainer>
CreateTraffic(Ptr<NetDevice> clientDevice,
              Ptr<NetDevice> serverDevice,
              Ipv4Address destination,
              uint16_t port,
              SidelinkInfo slInfo,
              uint32_t maxPackets,
              uint32_t packetSize,
              Time interval,
              Time applicationJitterTime,
              Ptr<NrSlHelper> nrSlHelper,
              Time startTime,
              Time finalSimTime,
              int64_t streamIndex)
{
    Ptr<NrSlQosRule> txRule;
    Ptr<NrSlQosRule> rxRule;
    Address remoteAddress = InetSocketAddress(destination, port);
    txRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, port, slInfo);
    rxRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, port, slInfo);
    nrSlHelper->ActivateNrSlBearer(startTime, clientDevice, txRule);
    nrSlHelper->ActivateNrSlBearer(startTime, serverDevice, rxRule);
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(false));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(maxPackets * packetSize));
    // In the future (ns-3.44 or greater) the below two lines can be replaced
    // by OnOffHelper::SetConstantInterval()
    DataRate dataRate{static_cast<uint64_t>(packetSize * 8 / interval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, packetSize);
    ApplicationContainer clientApps = sidelinkClient.Install(clientDevice->GetNode());
    auto uniformRv = CreateObject<UniformRandomVariable>();
    uniformRv->SetAttribute("Max", DoubleValue(applicationJitterTime.GetSeconds()));
    uniformRv->SetStream(streamIndex++);
    clientApps.StartWithJitter(startTime, uniformRv);
    clientApps.Stop(finalSimTime);
    ApplicationContainer serverApps;
    Address localAddress = InetSocketAddress(Ipv4Address::GetAny(), port);
    PacketSinkHelper sidelinkSink("ns3::UdpSocketFactory", localAddress);
    sidelinkSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(false));
    serverApps = sidelinkSink.Install(serverDevice->GetNode());
    serverApps.Start(startTime);
    return std::make_tuple(clientApps, serverApps);
}
