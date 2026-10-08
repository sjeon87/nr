// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

/**
 * @file nr-sl-error-model-sweep.cc
 * @ingroup examples
 *
 * This program measures the sidelink PSSCH transport block error rate (TBLER)
 * of a two-UE system simulation at a configurable receive SNR, for comparison
 * against the link-level simulation (LLS) reference curves stored in
 * `contrib/nr/model/sidelink/error-model-data/`.  It is the system-composition
 * ("level 4") stage of the error model validation described in
 * `contrib/nr/utils/sidelink/README.md`: unlike the lower validation levels,
 * which query the error model API directly, this program exercises the full
 * receive path (blind retransmissions, HARQ history, SCI decoding stages).
 *
 * One transmitter sends a configurable number of 20-byte packets (one packet
 * per transport block; there is no segmentation) over a 10 RB subchannel,
 * using SPS groupcast traffic with PSFCH disabled (blind retransmissions).
 * The channel applies a fixed loss (MatrixPropagationLossModel) computed so
 * that the per-RB data SINR at the receiver equals the `--snrDb` argument.
 * The computation assumes the transmit power is spread over `--occupiedRbs`
 * resource blocks (default 10, one subchannel); if the transport block does
 * not fit in one subchannel at the configured MCS, the scheduler allocates
 * more, and `--occupiedRbs` must be set to the actual allocation (reported
 * in the program output) for the achieved SINR to match the target.  Any
 * small residual offset between this analytic computation and the SINR
 * observed by the receiver can be measured once (the achieved SINR is part
 * of the program output) and corrected via `--snrOffsetDb`.
 *
 * The program prints a single line to standard output:
 *
 *   errorModel mcs numTx numerology disableSci2 targetSnrDb achievedSinrDb
 *   tbSize numRbs txPkts rxPkts txPssch rxEvals tbler
 *
 * where tbler = 1 - rxPkts/txPkts is the residual TBLER after `--numTx`
 * blind transmissions.  The achieved SINR is read from the
 * `SlPsschErrorModelOutcome` trace of `NrSlSpectrumPhy`; the program warns
 * on standard error if it is not constant across receptions.  The transport
 * block size (bytes) and the number of allocated RBs are reported so that
 * each result is self-documenting about its operating point: if the
 * transport block does not fit within one subchannel at the configured MCS,
 * the scheduler allocates additional subchannels, which lowers the per-RB
 * PSD (and thus the achieved SINR) and changes the RB count that the error
 * model sees.
 *
 * When the achieved SINR equals an LLS SNR data point, the measured TBLER
 * will still differ from the LLS recorded value for two reasons:
 *
 * 1. For the EPA error model, the runtime evaluates an erfc fit of the LLS
 *    curve rather than the recorded data points, so the fit residual at
 *    that SNR appears in the comparison.  The static error model
 *    interpolates the recorded data points directly and has no such
 *    residual at the recorded SNR values.
 * 2. Monte Carlo noise: the standard error of the measured TBLER is
 *    sqrt(p * (1 - p) / numPackets), e.g., about +/- 0.0015 at a TBLER of
 *    0.1 with the default 40000 packets.
 *
 * The txPssch column counts the PSSCH transmissions observed at the
 * transmitting PHY.  The LLS comparison assumes that every transport
 * block is transmitted numTx times, so txPssch should equal
 * txPkts * numTx; a shortfall means not all of the configured blind
 * retransmissions were provisioned or used (e.g., transmission
 * sequences clipped at SPS reselection or by the next packet arrival),
 * and the measured TBLER will be pessimistic relative to the LLS curve
 * for reasons unrelated to the error model.  The rxEvals column counts
 * the data error model evaluations at the receiver; receptions of
 * already-decoded transport blocks are not evaluated, so
 * rxEvals <= txPssch, with equality when no transport block decodes
 * before its last transmission (deep failure).  At low SNR, an rxEvals
 * deficit relative to txPssch indicates transmissions that were sent
 * but never reached the error model (a receive-path loss).
 *
 * The SCI-1 (PSCCH) error model is disabled by default because the LLS
 * reference data does not model SCI-1 loss; `--disableSci2ErrorModel`
 * selects between the double-count (false) and single-count (true)
 * compositions of the SCI-2A error probability (see the "Sidelink error
 * model" section of the module documentation).
 *
 * Typical usage, sweeping the SNR values of an LLS reference file:
 *
 * \code{.sh}
 * ./ns3 run nr-sl-error-model-sweep -- --errorModel=static --mcs=0 \
 *     --numTx=2 --numPackets=20000 --snrDb=-4.6
 * @endcode
 */

#include "ns3/antenna-module.h"
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/nr-module.h"
#include "ns3/propagation-module.h"
#include "ns3/spectrum-module.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <tuple>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlErrorModelSweep");

uint32_t g_rxPktCounter = 0;                              //!< Global variable to count RX packets
uint32_t g_txPktCounter = 0;                              //!< Global variable to count TX packets
double g_sinrDbMin = std::numeric_limits<double>::max();  //!< Min observed SINR (dB)
double g_sinrDbMax = -std::numeric_limits<double>::max(); //!< Max observed SINR (dB)
uint32_t g_tbSize = 0;                                    //!< Observed TB size (bytes)
uint32_t g_numRbs = 0;                                    //!< Observed RB allocation size
uint64_t g_txPsschCount = 0;                              //!< Count of PSSCH transmissions
uint64_t g_rxEvalCount = 0;         //!< Count of data error model evaluations at the receiver
uint64_t g_grantCount = 0;          //!< Count of grants created by the scheduler
uint64_t g_grantSlotCount = 0;      //!< Total slots across created grants
uint64_t g_shortGrantCount = 0;     //!< Count of grants with fewer than numTx slots
uint32_t g_expectedGrantSlots = 0;  //!< Expected slots per grant (numTx), set from main()
std::ofstream g_attemptTraceStream; //!< Optional per-attempt trace output stream

/**
 * @brief Trace sink function to count transmitted packets at the application
 *        layer
 *
 * @param p the packet
 * @param srcAddrs the source IP address in the packet
 * @param dstAddrs the destination IP address in the packet
 * @param seqTsSizeHeader the header containing the sequence number of the packet
 */
void
TxPacketTrace(Ptr<const Packet> p,
              const Address& srcAddrs,
              const Address& dstAddrs,
              const SeqTsSizeHeader& seqTsSizeHeader)
{
    g_txPktCounter++;
}

/**
 * @brief Trace sink function to count received packets at the application
 *        layer
 *
 * @param p the packet
 * @param srcAddrs the source IP address in the packet
 * @param dstAddrs the destination IP address in the packet
 * @param seqTsSizeHeader the header containing the sequence number of the packet
 */
void
RxPacketTrace(Ptr<const Packet> p,
              const Address& srcAddrs,
              const Address& dstAddrs,
              const SeqTsSizeHeader& seqTsSizeHeader)
{
    g_rxPktCounter++;
}

/**
 * @brief Trace sink for the SlPsschErrorModelOutcome trace of NrSlSpectrumPhy
 *
 * Records the range of SINR values observed by the receiving PHY's data
 * error model, to report the achieved SINR and check its constancy.
 *
 * @param tbler the transport block error rate
 * @param sinrDb the average SINR (dB)
 * @param tbSize the transport block size
 */
void
TraceSlPsschErrorModelOutcome(double tbler, double sinrDb, uint32_t tbSize)
{
    g_rxEvalCount++;
    g_sinrDbMin = std::min(g_sinrDbMin, sinrDb);
    g_sinrDbMax = std::max(g_sinrDbMax, sinrDb);
}

/**
 * @brief Trace sink for the RxPsschTraceUe trace of NrSlSpectrumPhy
 *
 * Records the transport block size and RB allocation size, to report the
 * operating point of the sweep and check its constancy.
 *
 * @param params the PSSCH reception trace parameters
 */
void
TraceRxPssch(SlRxDataPacketTraceParams params)
{
    if (g_tbSize == 0)
    {
        g_tbSize = params.m_tbSize;
        g_numRbs = params.m_rbAssignedNum;
    }
    else if (g_tbSize != params.m_tbSize || g_numRbs != params.m_rbAssignedNum)
    {
        std::cerr << "Warning: TB size or RB allocation is not constant; observed ("
                  << params.m_tbSize << ", " << params.m_rbAssignedNum << ") after (" << g_tbSize
                  << ", " << g_numRbs << ")" << std::endl;
    }
    if (g_attemptTraceStream.is_open())
    {
        // One record per receiver evaluation of a PSSCH reception; skipped
        // receptions of already-decoded transport blocks produce no record.
        // m_sinr carries a linear value; convert to dB for output.
        g_attemptTraceStream << std::fixed << std::setprecision(6) << params.m_timeMs << " "
                             << params.m_frameNum << " " << +params.m_subframeNum << " "
                             << params.m_slotNum << " " << +params.m_ndi << " " << +params.m_rv
                             << " " << std::defaultfloat << std::setprecision(9) << params.m_tbler
                             << " " << (params.m_corrupt ? 1 : 0) << " " << params.m_tblerSci2
                             << " " << (params.m_sci2Corrupted ? 1 : 0) << " "
                             << std::setprecision(6) << 10 * std::log10(params.m_sinr) << " "
                             << params.m_tbSize << "\n";
    }
}

/**
 * @brief Trace sink for the GrantCreated trace of NrSlUeMacSchedulerDefault
 *
 * Records the number of slots in each created grant, to detect grants
 * that were created with fewer than the configured number of blind
 * transmissions.
 *
 * @param grantInfo the grant information
 * @param psfchPeriod the PSFCH period
 */
void
TraceGrantCreated(const NrSlUeMacScheduler::GrantInfo& grantInfo, uint16_t psfchPeriod)
{
    g_grantCount++;
    g_grantSlotCount += grantInfo.slotAllocations.size();
    if (grantInfo.slotAllocations.size() < g_expectedGrantSlots)
    {
        g_shortGrantCount++;
    }
}

/**
 * @brief Trace sink for the TxPsschTrace trace of NrSlSpectrumPhy
 *
 * Counts PSSCH transmissions, to verify that every transport block is
 * transmitted the configured number of times.
 *
 * @param params the transmitted data frame parameters
 */
void
TraceTxPssch(Ptr<const NrSpectrumSignalParametersSlDataFrame> params)
{
    g_txPsschCount++;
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
 * @param slBearersActivationTime the bearer activation time
 * @param finalSimTime the time to stop the client application
 * @param streamIndex the random variable stream index to assign
 * @return a tuple of client and server application containers
 */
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
              Time slBearersActivationTime,
              Time finalSimTime,
              int64_t streamIndex)
{
    Ptr<NrSlQosRule> txRule;
    Ptr<NrSlQosRule> rxRule;
    Address remoteAddress = InetSocketAddress(destination, port);
    txRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, destination, port, slInfo);
    rxRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, destination, port, slInfo);
    nrSlHelper->ActivateNrSlBearer(slBearersActivationTime, clientDevice, txRule);
    nrSlHelper->ActivateNrSlBearer(slBearersActivationTime, serverDevice, rxRule);
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(maxPackets * packetSize));
    // In the future (ns-3.44 or greater) the below two lines can be replaced
    // by OnOffHelper::SetConstantInterval()
    DataRate dataRate{static_cast<uint64_t>(packetSize * 8 / interval.GetSeconds())};
    sidelinkClient.SetConstantRate(dataRate, packetSize);
    ApplicationContainer clientApps = sidelinkClient.Install(clientDevice->GetNode());
    auto uniformRv = CreateObject<UniformRandomVariable>();
    uniformRv->SetAttribute("Max", DoubleValue(applicationJitterTime.GetSeconds()));
    uniformRv->SetStream(streamIndex++);
    clientApps.StartWithJitter(slBearersActivationTime, uniformRv);
    clientApps.Stop(finalSimTime);
    ApplicationContainer serverApps;
    Address localAddress = InetSocketAddress(Ipv4Address::GetAny(), port);
    PacketSinkHelper sidelinkSink("ns3::UdpSocketFactory", localAddress);
    sidelinkSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    serverApps = sidelinkSink.Install(serverDevice->GetNode());
    serverApps.Start(slBearersActivationTime);
    return std::make_tuple(clientApps, serverApps);
}

int
main(int argc, char* argv[])
{
    // Sweep parameters
    double snrDb = 0.0;
    double snrOffsetDb = 0.0;
    uint16_t mcs = 0;
    uint16_t numTx = 1;
    uint16_t numerology = 0;
    uint32_t numPackets = 40000;
    std::string errorModel{"static"};
    bool disableSci2ErrorModel = false;
    bool ctrlErrorModelEnabled = false;
    bool enableSensing = false;
    bool enableLogging = false;
    std::string attemptTraceFile;

    // Scenario parameters
    int64_t streamIndex = 1000;
    int64_t streamIncrement = 1000;
    Time applicationJitterTime = MilliSeconds(100);
    Time slBearersActivationTime = Seconds(2);
    Time windDownDuration = Seconds(1); // Time for any lingering packets to be received
    uint16_t psfchPeriod = 0;           // No PSFCH; blind retransmissions

    // Traffic parameters: one 20-byte packet (one transport block) every
    // 20 ms.  Dynamic (per-packet) grants are used by default: the
    // transmission slots are selected after each packet arrival, so the
    // full blind retransmission sequence of a transport block cannot be
    // clipped by SPS reservation reselection or by the next arrival.
    bool dynamicGrant = true;
    uint32_t packetSize = 20; // bytes
    Time interval = MilliSeconds(20);
    Time rri = MilliSeconds(20);
    Time pdb = MilliSeconds(20);
    uint32_t priority = 2;

    // NR parameters
    double centralFrequencyBandSl = 5.89e9; // band n47  TDD //Here band is analogous to channel
    double bandwidthBandSl = 40e6;          // Hz
    double txPower = 23;                    // dBm
    double noiseFigureDb = 5;               // dB
    uint32_t subchannelRbs = 10;            // matches the LLS allocation
    uint32_t occupiedRbs = subchannelRbs;   // RBs assumed occupied by the transmission

    CommandLine cmd(__FILE__);
    cmd.Usage("Measure the sidelink PSSCH TBLER at a configured SNR, for comparison\n"
              "against the LLS reference curves in model/sidelink/error-model-data/.\n"
              "\n"
              "Example:\n"
              "  ./ns3 run nr-sl-error-model-sweep -- --mcs=0 --numerology=1 \\\n"
              "      --errorModel=epa --disableSci2ErrorModel=true --occupiedRbs=20 \\\n"
              "      --snrDb=1.404\n"
              "\n"
              "Sample output (the last column is the measured TBLER):\n"
              "  epa 0 1 1 1 1.404 1.4040 66 20 40000 35820 40000 40000 0.104500\n"
              "\n"
              "The output columns are: errorModel mcs numTx numerology disableSci2\n"
              "targetSnrDb achievedSinrDb tbSize numRbs txPkts rxPkts txPssch rxEvals\n"
              "tbler\n");
    cmd.AddValue("snrDb", "Target per-RB data SINR at the receiver (dB)", snrDb);
    cmd.AddValue("snrOffsetDb",
                 "Calibration offset (dB) added to the target SNR when computing "
                 "the channel loss",
                 snrOffsetDb);
    cmd.AddValue("occupiedRbs",
                 "Number of RBs the transmit power is assumed to be spread over "
                 "(set to the actual allocation size reported in the output)",
                 occupiedRbs);
    cmd.AddValue("mcs", "Data MCS", mcs);
    cmd.AddValue("numTx", "Number of blind transmissions per transport block (1-5)", numTx);
    cmd.AddValue("numerology", "Sidelink BWP numerology (0 or 1)", numerology);
    cmd.AddValue("numPackets", "Number of packets (transport blocks) to send", numPackets);
    cmd.AddValue("errorModel", "Error model to use ('static' or 'epa')", errorModel);
    cmd.AddValue("disableSci2ErrorModel",
                 "Treat SCI-2A decoding as always successful (single-count composition)",
                 disableSci2ErrorModel);
    cmd.AddValue("ctrlErrorModelEnabled",
                 "Enable the SCI-1 (PSCCH) error model (not modeled by the LLS data)",
                 ctrlErrorModelEnabled);
    cmd.AddValue("enableSensing",
                 "Enable sensing-based resource selection.  There is only one "
                 "transmitter, so sensing can only remove candidate resources "
                 "(half-duplex exclusions from the UE's own transmissions), which "
                 "can leave the scheduler too few slots for the configured number "
                 "of blind transmissions",
                 enableSensing);
    cmd.AddValue("dynamicGrant",
                 "Use dynamic (per-packet) grants; if false, use SPS grants, whose "
                 "reservation reselection can clip blind retransmission sequences",
                 dynamicGrant);
    cmd.AddValue("enableLogging", "Enable logging", enableLogging);
    cmd.AddValue("attemptTraceFile",
                 "If set, write one line per receiver data error model evaluation "
                 "(from the RxPsschTraceUe trace) to this file, for per-transport-"
                 "block attempt sequence analysis",
                 attemptTraceFile);
    cmd.Parse(argc, argv);

    NS_ABORT_MSG_IF(numTx < 1 || numTx > 5, "numTx must be between 1 and 5");
    NS_ABORT_MSG_IF(numerology > 1, "numerology must be 0 or 1");
    NS_ABORT_MSG_IF(errorModel != "static" && errorModel != "epa",
                    "errorModel must be 'static' or 'epa'");

    if (!attemptTraceFile.empty())
    {
        g_attemptTraceStream.open(attemptTraceFile, std::ofstream::out);
        NS_ABORT_MSG_UNLESS(g_attemptTraceStream.is_open(),
                            "Could not open " << attemptTraceFile << " for writing");
        g_attemptTraceStream << "# timeMs frame subframe slot ndi rv tbler corrupt tblerSci2 "
                                "sci2Corrupt sinrDb tbSize\n";
    }

    if (enableLogging)
    {
        auto debug =
            (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_DEBUG);
        LogComponentEnable("NrSlSpectrumPhy", debug);
    }

    // Traffic duration covers all packets plus the application start jitter
    Time trafficDuration = interval * numPackets + applicationJitterTime;
    Time finalSimTime = slBearersActivationTime + trafficDuration + windDownDuration;

    Config::SetDefault("ns3::NrSlSpectrumPhy::SlCtrlErrorModelEnabled",
                       BooleanValue(ctrlErrorModelEnabled));
    Config::SetDefault("ns3::NrSlSpectrumPhy::DisableSci2ErrorModel",
                       BooleanValue(disableSci2ErrorModel));

    // Create UE nodes
    NodeContainer ueNodeContainer;
    ueNodeContainer.Create(2);

    // Assign position and mobility to the UEs.  The channel loss is fixed
    // (see below), so the positions are arbitrary.
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    Ptr<ListPositionAllocator> listAllocator = CreateObject<ListPositionAllocator>();
    listAllocator->Add(Vector(0.0, 0.0, 0.0));
    listAllocator->Add(Vector(0.0, 10.0, 0.0));
    mobility.SetPositionAllocator(listAllocator);
    mobility.Install(ueNodeContainer);

    // Configure NR module
    auto nrSlHelper = CreateObject<NrSlHelper>();

    // Fixed-loss channel: compute the loss that yields the target per-RB
    // data SINR at the receiver.  The transmit power is spread over the
    // occupied RBs of the transmission (occupiedRbs; one subchannel unless
    // the transport block requires more), and the per-RB SINR is the ratio
    // of the received and noise power spectral densities:
    //
    //   snrDb = txPower - lossDb - 10*log10(occupiedBwHz) - (-174 + noiseFigureDb)
    //
    // Any residual offset between this computation and the SINR observed by
    // the receiving PHY (e.g., due to PSD bookkeeping details) is corrected
    // via the snrOffsetDb argument.
    double rbBandwidthHz = 12 * 15e3 * (1 << numerology);
    double occupiedBwHz = occupiedRbs * rbBandwidthHz;
    double noisePowerDbm = -174.0 + 10 * std::log10(occupiedBwHz) + noiseFigureDb;
    double lossDb = txPower - noisePowerDbm - (snrDb + snrOffsetDb);
    NS_LOG_DEBUG("Configured loss " << lossDb << " dB for target SNR " << snrDb << " dB");

    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto lossModel = CreateObject<MatrixPropagationLossModel>();
    lossModel->SetLoss(ueNodeContainer.Get(0)->GetObject<MobilityModel>(),
                       ueNodeContainer.Get(1)->GetObject<MobilityModel>(),
                       lossDb,
                       true);
    channel->AddPropagationLossModel(lossModel);

    // The sidelink error model is installed in the NrSlSpectrumPhy
    // and needs to be configured separately from the above loss model
    NS_LOG_DEBUG("Configuring " << errorModel << " error model");
    if (errorModel == "static")
    {
        nrSlHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    }
    else
    {
        nrSlHelper->SetSlErrorModelTypeId(NrSlEpaErrorModel::GetTypeId());
    }

    nrSlHelper->SetPc5PhyAttribute("TxPower", DoubleValue(txPower));
    nrSlHelper->SetPc5PhyAttribute("NoiseFigure", DoubleValue(noiseFigureDb));

    // NR Sidelink attribute of UE MAC, which are common for all the UEs
    nrSlHelper->SetPc5MacAttribute("EnableSensing", BooleanValue(enableSensing));
    nrSlHelper->SetPc5MacAttribute("T1", UintegerValue(2));
    nrSlHelper->SetPc5MacAttribute("T2", UintegerValue(33));
    nrSlHelper->SetPc5MacAttribute("ActivePoolId", UintegerValue(0));

    nrSlHelper->SetUeBwpManagerTypeId(TypeId::LookupByName("ns3::NrSlBwpManagerUe"));

    // SL scheduler
    nrSlHelper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    nrSlHelper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(mcs));

    // Sidelink preconfiguration: the values not set here are the defaults of
    // NrSlPreconfigurationFactory
    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("Numerology", UintegerValue(numerology));
    slPreconfig->SetAttribute("TddPattern", StringValue("DL|DL|DL|F|UL|UL|UL|UL|UL|UL|"));
    slPreconfig->SetAttribute("TimeResource", StringValue("111111000111"));
    slPreconfig->SetAttribute("SubchannelSize", UintegerValue(subchannelRbs));
    slPreconfig->SetAttribute("PsfchPeriod", UintegerValue(psfchPeriod));
    slPreconfig->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
    slPreconfig->SetAttribute("MaxTxTransNumPssch", UintegerValue(numTx));

    // Install the UEs on a single sidelink bandwidth part
    NetDeviceContainer ueNetDev = nrSlHelper->InstallPc5UeDevice(ueNodeContainer,
                                                                 channel,
                                                                 centralFrequencyBandSl,
                                                                 bandwidthBandSl,
                                                                 slPreconfig);

    // Fix random streams
    int64_t streamsUsed = nrSlHelper->AssignStreams(ueNetDev, streamIndex);
    streamIndex += streamIncrement;
    NS_LOG_DEBUG("Used " << streamsUsed << " random variable streams in NrSlHelper");

    // Configure internet
    InternetStackHelper internet;
    internet.Install(ueNodeContainer);
    streamsUsed = internet.AssignStreams(ueNodeContainer, streamIndex);
    streamIndex += streamIncrement;
    NS_LOG_DEBUG("Used " << streamsUsed << " random variable streams in InternetStackHelper");

    // Assign IP address for the UEs
    Ipv4AddressHelper addrHelper;
    addrHelper.SetBase("7.0.0.0", "255.0.0.0");
    auto ueIpIface = addrHelper.Assign(ueNetDev);

    // Traffic flow: UE 0 transmits to UE 1 (groupcast, blind mode).
    // Dynamic grants carry no periodic resource reservation (zero RRI).
    // The PDB is kept at the packet interval even for dynamic grants
    // (rather than zero, which would select the full T2 window): the
    // SCI-1 retransmission time gap fields cannot encode gaps larger
    // than 31 slots, so slots selected from a window wider than that
    // can be transmitted but never received, and a window no wider
    // than the packet interval also keeps consecutive packets'
    // selection windows from overlapping.
    SidelinkInfo slInfo;
    slInfo.m_harqEnabled = true;
    slInfo.m_pdb = pdb;
    slInfo.m_dynamic = dynamicGrant;
    slInfo.m_dstL2Id = 1;
    slInfo.m_castType = SidelinkInfo::CastType::Groupcast;
    slInfo.m_priority = priority;
    slInfo.m_rri = dynamicGrant ? MilliSeconds(0) : rri;
    uint16_t port = 9001;
    auto [clientApps, serverApps] = CreateTraffic(ueNetDev.Get(0),
                                                  ueNetDev.Get(1),
                                                  ueIpIface.GetAddress(1),
                                                  port,
                                                  slInfo,
                                                  numPackets,
                                                  packetSize,
                                                  interval,
                                                  applicationJitterTime,
                                                  nrSlHelper,
                                                  slBearersActivationTime,
                                                  finalSimTime,
                                                  streamIndex);

    // Application packet counting
    for (uint32_t ac = 0; ac < clientApps.GetN(); ac++)
    {
        clientApps.Get(ac)->TraceConnectWithoutContext("TxWithSeqTsSize",
                                                       MakeCallback(&TxPacketTrace));
    }
    for (uint32_t ac = 0; ac < serverApps.GetN(); ac++)
    {
        serverApps.Get(ac)->TraceConnectWithoutContext("RxWithSeqTsSize",
                                                       MakeCallback(&RxPacketTrace));
    }

    // Achieved SINR observation on the receiving UE
    auto uePhy = NrSlHelper::GetPc5Phy(ueNetDev.Get(1));
    auto ueSpectrumPhy = uePhy->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
    NS_ASSERT(ueSpectrumPhy);
    bool connected =
        ueSpectrumPhy->TraceConnectWithoutContext("SlPsschErrorModelOutcome",
                                                  MakeCallback(&TraceSlPsschErrorModelOutcome));
    NS_ASSERT(connected);
    connected =
        ueSpectrumPhy->TraceConnectWithoutContext("RxPsschTraceUe", MakeCallback(&TraceRxPssch));
    NS_ASSERT(connected);

    // Transmission counting on the transmitting UE
    auto txPhy = NrSlHelper::GetPc5Phy(ueNetDev.Get(0));
    auto txSpectrumPhy = txPhy->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
    NS_ASSERT(txSpectrumPhy);
    connected =
        txSpectrumPhy->TraceConnectWithoutContext("TxPsschTrace", MakeCallback(&TraceTxPssch));
    NS_ASSERT(connected);

    // Grant-size accounting on the transmitting UE's scheduler
    g_expectedGrantSlots = numTx;
    auto scheduler = NrSlHelper::GetSlScheduler(ueNetDev.Get(0));
    NS_ASSERT(scheduler);
    connected =
        scheduler->TraceConnectWithoutContext("GrantCreated", MakeCallback(&TraceGrantCreated));
    NS_ASSERT(connected);

    Simulator::Stop(finalSimTime);
    Simulator::Run();

    if (g_shortGrantCount)
    {
        std::cerr << "Warning: " << g_shortGrantCount << " of " << g_grantCount
                  << " grants were created with fewer than " << numTx << " slots (average "
                  << static_cast<double>(g_grantSlotCount) / g_grantCount << ")" << std::endl;
    }
    if (g_numRbs != 0 && g_numRbs != occupiedRbs)
    {
        std::cerr << "Warning: occupiedRbs (" << occupiedRbs << ") does not match the actual "
                  << "allocation (" << g_numRbs << "); achieved SINR will be offset by "
                  << 10 * std::log10(static_cast<double>(occupiedRbs) / g_numRbs) << " dB"
                  << std::endl;
    }
    double achievedSinrDb = std::numeric_limits<double>::quiet_NaN();
    if (g_sinrDbMax >= g_sinrDbMin)
    {
        achievedSinrDb = g_sinrDbMin;
        if (g_sinrDbMax - g_sinrDbMin > 0.01)
        {
            std::cerr << "Warning: achieved SINR is not constant; range [" << g_sinrDbMin << ", "
                      << g_sinrDbMax << "] dB" << std::endl;
        }
    }
    double tbler = 1 - static_cast<double>(g_rxPktCounter) / g_txPktCounter;
    std::cout << errorModel << " " << mcs << " " << numTx << " " << numerology << " "
              << (disableSci2ErrorModel ? 1 : 0) << " " << snrDb << " " << std::fixed
              << std::setprecision(4) << achievedSinrDb << " " << g_tbSize << " " << g_numRbs << " "
              << g_txPktCounter << " " << g_rxPktCounter << " " << g_txPsschCount << " "
              << g_rxEvalCount << " " << std::setprecision(6) << tbler << std::endl;

    if (g_attemptTraceStream.is_open())
    {
        g_attemptTraceStream.close();
    }

    Simulator::Destroy();
    return 0;
}
