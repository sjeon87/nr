// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/bwp-manager-gnb.h"
#include "ns3/bwp-manager-ue.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/mobility-module.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-scheduler-ns3.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-ntn-doppler-model.h"
#include "ns3/nr-ntn-rlc-am.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-pdcp-header.h"
#include "ns3/nr-pdcp.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-radio-bearer-tag.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-ue-mac.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/nr-ntn-common.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/test.h"

#include <cmath>
#include <deque>
#include <map>
#include <set>
#include <tuple>
#include <vector>

using namespace ns3;

namespace
{

// Helper to build an FDD NTN scenario with real speed-of-light delay & Real RRC
struct NtnLinkSetup
{
    Ptr<NrPointToPointEpcHelper> epcHelper;
    Ptr<NrHelper> nrHelper;
    NodeContainer gnbNodes;
    NodeContainer ueNodes;
    NetDeviceContainer gnbDevs;
    NetDeviceContainer ueDevs;
    Ipv4InterfaceContainer ueIpIface;
    Ptr<Node> remoteHost;
    Ipv4Address remoteHostAddr;
    Ptr<NrNtnTimingAdvance> ueTa;
};

NtnLinkSetup
BuildFddNtnLink(double satAltM,
                bool isGeo,
                bool disableDlHarqFb,
                bool useNtnRlcAm,
                bool hdFdd,
                Ptr<NrNtnDopplerModel> dopplerModel = nullptr,
                double fixedFeederSnrLinear = 0.0)
{
    NtnLinkSetup s;
    Config::Reset();
    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(1);

    const double dlFreq = 2.0e9;
    const double ulFreq = 1.9e9;
    const double bw = 10e6;
    const uint8_t mu = 0; // 1 ms slot, 15 kHz SCS
    const Time slotPeriod = MilliSeconds(1);

    const double approxRttSec = 2.0 * satAltM / nr_ntn::SPEED_OF_LIGHT_MPS;
    const uint32_t kOffset =
        NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(Seconds(approxRttSec * 1.15), slotPeriod, 4);
    const uint32_t harqTimeout = kOffset + 40;

    Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration", TimeValue(Seconds(3.0)));
    Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration", TimeValue(Seconds(3.0)));
    Config::SetDefault("ns3::NrGnbRrc::QosFlowToRlcMapping",
                       EnumValue(useNtnRlcAm ? NrGnbRrc::RLC_NTN_AM_ALWAYS
                                             : NrGnbRrc::RLC_UM_ALWAYS));
    Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(Seconds(3.0)));
    Config::SetDefault("ns3::NrUeRrc::T310", TimeValue(Seconds(5.0)));
    Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset", TimeValue(Seconds(2.0)));
    Config::SetDefault("ns3::NrUeRrc::UseNtnRlcAm", BooleanValue(useNtnRlcAm));
    Config::SetDefault("ns3::NrGnbMac::RaResponseWindowSize", UintegerValue(64));
    Config::SetDefault("ns3::NrGnbMac::NumHarqProcess", UintegerValue(16));
    Config::SetDefault("ns3::NrUeMac::NumHarqProcess", UintegerValue(16));
    Config::SetDefault("ns3::NrRlcUm::MaxTxBufferSize", UintegerValue(2 * 1024 * 1024));
    Config::SetDefault("ns3::NrNtnRlcAm::MaxTxBufferSize", UintegerValue(4 * 1024 * 1024));
    Config::SetDefault("ns3::NrNtnRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(600)));
    Config::SetDefault("ns3::NrNtnRlcAm::ReassemblyTimer", TimeValue(MilliSeconds(600)));
    Config::SetDefault("ns3::NrNtnRlcAm::StatusProhibitTimer", TimeValue(MilliSeconds(100)));
    Config::SetDefault("ns3::NrSpectrumPhy::MaxTaResidualTolerance", TimeValue(MicroSeconds(50)));
    Config::SetDefault("ns3::NrGnbRrcProtocolReal::UseRealAirDelayForSib2", BooleanValue(true));

    s.epcHelper = CreateObject<NrPointToPointEpcHelper>();
    s.epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
    Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
    bfHelper->SetAttribute("BeamformingMethod",
                           TypeIdValue(DirectPathBeamforming::GetTypeId()));

    s.nrHelper = CreateObject<NrHelper>();
    s.nrHelper->SetEpcHelper(s.epcHelper);
    s.nrHelper->SetBeamformingHelper(bfHelper);
    s.nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
    s.nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());

    s.nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(harqTimeout));
    s.nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
    s.nrHelper->SetSchedulerAttribute("DisableDlHarqFeedback", BooleanValue(disableDlHarqFb));
    s.nrHelper->SetSchedulerAttribute("FixedMcsDl", BooleanValue(true));
    s.nrHelper->SetSchedulerAttribute("StartingMcsDl", UintegerValue(14));
    s.nrHelper->SetSchedulerAttribute("FixedMcsUl", BooleanValue(true));
    s.nrHelper->SetSchedulerAttribute("StartingMcsUl", UintegerValue(10));
    s.nrHelper->SetSchedulerAttribute("AllUesHalfDuplexFdd", BooleanValue(hdFdd));
    s.nrHelper->SetUeMacAttribute("SrProhibitTimer",
                                  TimeValue(Seconds(approxRttSec) + MilliSeconds(20)));

    s.gnbNodes.Create(1);
    s.ueNodes.Create(1);

    Ptr<LeoCircularOrbitMobilityModel> satMob = CreateObject<LeoCircularOrbitMobilityModel>();
    satMob->SetAttribute("Altitude", DoubleValue(satAltM / 1000.0));
    satMob->SetAttribute("Inclination", DoubleValue(isGeo ? 0.0 : 53.0));
    satMob->SetAttribute("Resolution", TimeValue(Seconds(0)));
    satMob->SetAttribute("EarthRotationPeriod", TimeValue(Seconds(nr_ntn::SIDEREAL_DAY_SECONDS)));
    s.gnbNodes.Get(0)->AggregateObject(satMob);
    satMob->SetPosition(Vector(0.0, 0.0, 0.0));

    Vector satGeo = satMob->GetGeographicPosition();
    Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
    ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
    s.ueNodes.Get(0)->AggregateObject(ueMob);

    CcBwpCreator ccBwpCreator;
    CcBwpCreator::SimpleOperationBandConf dlConf(dlFreq, bw, 1);
    CcBwpCreator::SimpleOperationBandConf ulConf(ulFreq, bw, 1);
    OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(dlConf);
    OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(ulConf);

    Ptr<ConstantSpeedPropagationDelayModel> delayModel =
        CreateObject<ConstantSpeedPropagationDelayModel>();
    Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
    chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
    chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
    chHelper->SetPropagationDelayModel(delayModel);
    chHelper->AssignChannelsToBands({bandDl, bandUl});

    BandwidthPartInfoPtrVector allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

    s.nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
    s.nrHelper->SetGnbAntennaAttribute("IsDualPolarized", BooleanValue(true));
    s.nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
    s.nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
    s.nrHelper->SetGnbAntennaAttribute(
        "AntennaElement",
        PointerValue(
            CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));
    s.nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
    s.nrHelper->SetUeAntennaAttribute("IsDualPolarized", BooleanValue(true));
    s.nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
    s.nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
    s.nrHelper->SetUeAntennaAttribute(
        "AntennaElement",
        PointerValue(
            CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));

    s.gnbDevs = s.nrHelper->InstallGnbDevice(s.gnbNodes, allBwps);
    s.ueDevs = s.nrHelper->InstallUeDevice(s.ueNodes, allBwps);

    Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
    Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));

    // Configure paired FDD BWPs: BWP 0 = DL, BWP 1 = UL
    gnbDev->GetPhy(0)->SetAttribute("Numerology", UintegerValue(mu));
    gnbDev->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
    gnbDev->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
    gnbDev->GetPhy(0)->SetTxPower(46.0);
    gnbDev->GetPhy(1)->SetAttribute("Numerology", UintegerValue(mu));
    gnbDev->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
    gnbDev->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
    ueDev->GetPhy(0)->SetTxPower(45.0);
    ueDev->GetPhy(1)->SetTxPower(45.0);

    // Attach shared HD-FDD reservation map across paired DL & UL schedulers
    if (hdFdd)
    {
        auto sharedMap = std::make_shared<NrMacSchedulerNs3::HdFddSlotMap>();
        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(0))
            ->SetHdFddSlotReservationMap(sharedMap);
        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(1))
            ->SetHdFddSlotReservationMap(sharedMap);
    }

    // Attach Doppler model & feeder SNR to DL spectrum PHY if requested
    if (dopplerModel)
    {
        ueDev->GetPhy(0)->GetSpectrumPhy()->SetNtnDopplerModel(dopplerModel);
    }
    if (fixedFeederSnrLinear > 0.0)
    {
        ueDev->GetPhy(0)->GetSpectrumPhy()->SetFixedFeederSnrLinear(fixedFeederSnrLinear);
    }

    // Install NTN Timing Advance on UE DL & UL BWPs
    s.ueTa = CreateObject<NrNtnTimingAdvance>();
    s.ueTa->SetUeMobility(s.ueNodes.Get(0)->GetObject<MobilityModel>());
    s.ueTa->SetSatelliteMobility(s.gnbNodes.Get(0)->GetObject<MobilityModel>());
    s.ueTa->SetPropagationDelayModel(delayModel);
    ueDev->GetPhy(0)->SetNtnTimingAdvance(s.ueTa);
    ueDev->GetPhy(1)->SetNtnTimingAdvance(s.ueTa);

    // Internet + Remote Host
    auto [remoteHost, remoteHostAddr] =
        s.epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
    s.remoteHost = remoteHost;
    s.remoteHostAddr = remoteHostAddr;

    InternetStackHelper internet;
    internet.Install(s.ueNodes);
    s.ueIpIface = s.epcHelper->AssignUeIpv4Address(s.ueDevs);
    s.nrHelper->AttachToGnb(s.ueDevs.Get(0), s.gnbDevs.Get(0));

    return s;
}

// -----------------------------------------------------------------------------
// Case 1: GEO 35,786 km HARQ-enabled vs HARQ-disabled throughput
// -----------------------------------------------------------------------------
class NrNtnGeoHarqDisabledTestCase : public TestCase
{
  public:
    NrNtnGeoHarqDisabledTestCase()
        : TestCase("GEO 35786km HARQ-enabled vs 3GPP Rel-17 HARQ-disabled throughput")
    {
    }

  private:
    uint64_t RunGeoRun(bool disableHarqFb, uint32_t& dlHarqFbCount)
    {
        dlHarqFbCount = 0;
        auto s = BuildFddNtnLink(35786000.0, true, disableHarqFb, false, false);

        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        auto cb = [&dlHarqFbCount](const DlHarqInfo&) { ++dlHarqFbCount; };
        gnbDev->GetMac(0)->TraceConnectWithoutContext(
            "DlHarqFeedback",
            MakeBoundCallback(
                +[](uint32_t* cnt, const DlHarqInfo&) { ++(*cnt); },
                &dlHarqFbCount));
        (void)cb;

        uint16_t dlPort = 5000;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        ApplicationContainer sinkApps = sinkHelper.Install(s.ueNodes.Get(0));
        sinkApps.Start(Seconds(0.1));
        sinkApps.Stop(Seconds(3.5));

        UdpClientHelper client(s.ueIpIface.GetAddress(0), dlPort);
        client.SetAttribute("MaxPackets", UintegerValue(100000));
        client.SetAttribute("Interval", TimeValue(MicroSeconds(500))); // ~16 Mbps offered
        client.SetAttribute("PacketSize", UintegerValue(1000));
        ApplicationContainer clientApps = client.Install(s.remoteHost);
        clientApps.Start(Seconds(1.2));
        clientApps.Stop(Seconds(3.0));

        Simulator::Stop(Seconds(3.5));
        Simulator::Run();

        Ptr<PacketSink> sink = DynamicCast<PacketSink>(sinkApps.Get(0));
        uint64_t rxBytes = sink->GetTotalRx();
        Simulator::Destroy();
        return rxBytes;
    }

    void DoRun() override
    {
        uint32_t harqFbEnabled = 0;
        uint32_t harqFbDisabled = 0;
        uint64_t rxHarqOn = RunGeoRun(false, harqFbEnabled);
        uint64_t rxHarqOff = RunGeoRun(true, harqFbDisabled);

        NS_TEST_ASSERT_MSG_GT(rxHarqOn,
                              0,
                              "GEO HARQ-enabled baseline must still deliver traffic");
        NS_TEST_ASSERT_MSG_GT(rxHarqOff,
                              rxHarqOn * 2,
                              "GEO HARQ-disabled must outperform HARQ-enabled by >2x ("
                                  << rxHarqOff << " vs " << rxHarqOn << " bytes)");
        NS_TEST_ASSERT_MSG_EQ(harqFbDisabled,
                              0,
                              "No DL HARQ feedback may be sent when DisableDlHarqFeedback=true");
        NS_TEST_ASSERT_MSG_GT(harqFbEnabled,
                              0,
                              "DL HARQ feedback must be active when DisableDlHarqFeedback=false");
    }
};

// -----------------------------------------------------------------------------
// Case 2: SIB19 wireless broadcast + RAR/MAC-CE closed-loop TA + NTN TA Report
// -----------------------------------------------------------------------------
class NrNtnSib19AndClosedLoopTaTestCase : public TestCase
{
  public:
    NrNtnSib19AndClosedLoopTaTestCase()
        : TestCase("LEO SIB19 broadcast, closed-loop RAR and MAC-CE TA, and NTN TA Report")
    {
    }

  private:
    void DoRun() override
    {
        auto s = BuildFddNtnLink(600000.0, false, false, false, false);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));

        // Configure SIB19 broadcast with 5 ms common TA
        NrRrcSap::SystemInformationBlockType19 sib19;
        sib19.taCommonSec = 0.005;
        sib19.taCommonDriftSecPerSec = 1e-6;
        sib19.ntnUlSyncValidityDuration = Seconds(60);
        gnbDev->GetPhy(0)->SetSib19(sib19);
        gnbDev->GetPhy(0)->SetSib19Periodicity(MilliSeconds(40));

        // Inject a 12-bit RAR TA command (2048 + 10 -> +10 * 16 * 64 * Tc = +5.2083 us at mu=0)
        gnbDev->GetMac(1)->SetFixedRarTaCommand(2058, true);

        // Schedule a MAC CE LCID 61 TA command (ta6Bit = 41 -> +10 * 16 * 64 * Tc) after RRC attach
        Simulator::Schedule(MilliSeconds(250), [gnbDev, ueDev]() {
            uint16_t rnti = ueDev->GetRrc()->GetRnti();
            if (rnti > 0)
            {
                gnbDev->GetMac(0)->SendTimingAdvanceCommand(rnti, 41);
                ueDev->GetPhy(0)->SendNtnTaReport();
            }
        });

        Simulator::Stop(MilliSeconds(450));
        Simulator::Run();

        const uint16_t rnti = ueDev->GetRrc()->GetRnti();
        NS_TEST_ASSERT_MSG_GT(rnti, 0, "UE must attach to LEO cell");
        NS_TEST_ASSERT_MSG_GT(ueDev->GetPhy(0)->GetSib19RxCount(),
                              0,
                              "UE must receive wireless SIB19 broadcast");
        NS_TEST_ASSERT_MSG_EQ_TOL(s.ueTa->GetTaCommonInfo().taCommonSec,
                                  0.005,
                                  1e-9,
                                  "UE NrNtnTimingAdvance must adopt SIB19 taCommonSec");

        // Total closed-loop shift = RAR(10) + MAC-CE(41-31=10) = 20 units * 16 * 64 * Tc
        const double expectedClosedLoop = 20.0 * 16.0 * 64.0 * NrNtnTimingAdvance::NR_TC_SECONDS;
        const double totalTa = s.ueTa->GetTotalTa(Simulator::Now()).GetSeconds();
        const double ueSpecTa = s.ueTa->GetUeSpecificTa(Simulator::Now()).GetSeconds();
        const double commonTa = s.ueTa->GetCommonTa(Simulator::Now()).GetSeconds();
        NS_TEST_ASSERT_MSG_EQ_TOL(totalTa - ueSpecTa - commonTa,
                                  expectedClosedLoop,
                                  1e-7,
                                  "RAR + MAC-CE closed-loop TA delta must match 3GPP TS 38.213");

        // Verify gNB UL MAC received UE's NTN TA Report
        NS_TEST_ASSERT_MSG_EQ(gnbDev->GetMac(1)->HasUeReportedTa(rnti),
                              true,
                              "gNB UL MAC must receive UE NTN TA Report over UL CTRL");
        NS_TEST_ASSERT_MSG_GT(gnbDev->GetMac(1)->GetUeReportedTa(rnti).GetSeconds(),
                              0.005,
                              "Reported TA must include both service-link and common TA");

        Simulator::Destroy();
    }
};

// -----------------------------------------------------------------------------
// Case 3: Doppler CFO / OFDM ICI & Transparent Feeder SNR Cascade
// -----------------------------------------------------------------------------
class NrNtnDopplerIciAndFeederSnrTestCase : public TestCase
{
  public:
    NrNtnDopplerIciAndFeederSnrTestCase()
        : TestCase("Doppler CFO OFDM ICI SINR penalty and transparent feeder SNR cascade")
    {
    }

  private:
    double MeasureAvgSinrDb(NrNtnDopplerModel::PreCompensationMode mode,
                            double fixedCfoHz,
                            double feederSnrLinear)
    {
        Ptr<NrNtnDopplerModel> doppler = CreateObject<NrNtnDopplerModel>();
        doppler->SetPreCompensationMode(mode);
        doppler->SetCarrierFrequencyHz(2.0e9);
        doppler->SetAttribute("FixedResidualCfoHz", DoubleValue(fixedCfoHz));

        auto s = BuildFddNtnLink(600000.0, false, false, false, false, doppler, feederSnrLinear);

        double sinrSum = 0.0;
        uint32_t sinrCount = 0;
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));
        std::pair<double, uint32_t> stats{0.0, 0};
        ueDev->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](std::pair<double, uint32_t>* acc, RxPacketTraceParams p) {
                    if (p.m_sinr > 0.0)
                    {
                        acc->first += 10.0 * std::log10(p.m_sinr);
                        acc->second++;
                    }
                },
                &stats));

        uint16_t dlPort = 6000;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        ApplicationContainer sinkApps = sinkHelper.Install(s.ueNodes.Get(0));
        sinkApps.Start(Seconds(0.1));
        sinkApps.Stop(Seconds(0.6));

        UdpClientHelper client(s.ueIpIface.GetAddress(0), dlPort);
        client.SetAttribute("MaxPackets", UintegerValue(500));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        client.SetAttribute("PacketSize", UintegerValue(500));
        ApplicationContainer clientApps = client.Install(s.remoteHost);
        clientApps.Start(Seconds(0.2));
        clientApps.Stop(Seconds(0.55));

        Simulator::Stop(Seconds(0.6));
        Simulator::Run();
        sinrSum = stats.first;
        sinrCount = stats.second;
        Simulator::Destroy();

        return (sinrCount > 0) ? (sinrSum / sinrCount) : -999.0;
    }

    void DoRun() override
    {
        // Unit check on radial Doppler: 7500 m/s approaching at 20 GHz -> +500.346 kHz
        const double fd = NrNtnDopplerModel::ComputeRadialDopplerHz(Vector(0, 0, 600e3),
                                                                    Vector(0, 0, -7500.0),
                                                                    Vector(0, 0, 0),
                                                                    Vector(0, 0, 0),
                                                                    20.0e9);
        NS_TEST_ASSERT_MSG_EQ_TOL(fd,
                                  7500.0 / nr_ntn::SPEED_OF_LIGHT_MPS * 20.0e9,
                                  1.0,
                                  "Radial Doppler at 20 GHz approaching 7.5 km/s must match");

        // Unit check on OFDM ICI: eps = 0.25 -> sinc^2(pi/4) = 8/pi^2 = 0.81057
        auto [alpha, ici] = NrNtnDopplerModel::ComputeOfdmIciFactors(3750.0, 15000.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(alpha,
                                  8.0 / (M_PI * M_PI),
                                  1e-4,
                                  "OFDM ICI alpha at eps=0.25 must equal 8/pi^2");
        NS_TEST_ASSERT_MSG_EQ_TOL(alpha + ici, 1.0, 1e-12, "alpha + ici must equal 1");

        // End-to-end PHY/Interference SINR checks
        const double sinrIdeal = MeasureAvgSinrDb(NrNtnDopplerModel::IDEAL, 0.0, 0.0);
        const double sinrWithCfo =
            MeasureAvgSinrDb(NrNtnDopplerModel::EPHEMERIS_GNSS, 4500.0, 0.0); // eps=0.3 -> strong ICI
        const double sinrWithFeeder =
            MeasureAvgSinrDb(NrNtnDopplerModel::IDEAL, 0.0, 10.0); // 10 dB feeder SNR cap

        NS_TEST_ASSERT_MSG_GT(sinrIdeal, 15.0, "Ideal LEO S-band SINR should exceed 15 dB");
        NS_TEST_ASSERT_MSG_LT(sinrWithCfo,
                              sinrIdeal - 5.0,
                              "4.5 kHz residual CFO on 15 kHz SCS must severely degrade SINR ("
                                  << sinrWithCfo << " vs " << sinrIdeal << " dB)");
        NS_TEST_ASSERT_MSG_LT(sinrWithFeeder,
                              10.2,
                              "10 dB transparent feeder SNR must cap cascaded SINR below 10 dB ("
                                  << sinrWithFeeder << " dB)");
    }
};

// -----------------------------------------------------------------------------
// Case 4: 18-bit NrNtnRlcAm (re-segmentation + high BDP) & 18-bit NrPdcp
// -----------------------------------------------------------------------------
class NrNtnRlcAmAndPdcpTestCase : public TestCase
{
  public:
    NrNtnRlcAmAndPdcpTestCase()
        : TestCase("18-bit NrNtnRlcAm re-segmentation high-BDP and 18-bit NrPdcp reordering")
    {
    }

  private:
    class MockMac : public NrMacSapProvider
    {
      public:
        void TransmitPdu(TransmitPduParameters params) override
        {
            if (dropNextData && params.pdu->GetSize() > 10)
            {
                dropNextData = false;
                return;
            }
            if (peer)
            {
                NrMacSapUser::ReceivePduParameters rx;
                rx.p = params.pdu;
                rx.rnti = params.rnti;
                rx.lcid = params.lcid;
                Simulator::Schedule(delay, &NrMacSapUser::ReceivePdu, peer, rx);
            }
        }

        void BufferStatusReport(BufferStatusReportParameters params) override
        {
            lastBsr = params;
        }

        NrMacSapUser* peer{nullptr};
        Time delay{MilliSeconds(240)};
        bool dropNextData{false};
        BufferStatusReportParameters lastBsr{};
    };

    class MockRlcUser : public NrRlcSapUser
    {
      public:
        void ReceivePdcpPdu(Ptr<Packet> p) override
        {
            rxCount++;
            rxBytes += p->GetSize();
        }
        uint32_t rxCount{0};
        uint64_t rxBytes{0};
    };

    class MockPdcpUser : public NrPdcpSapUser
    {
      public:
        void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
        {
            rxSizes.push_back(params.pdcpSdu->GetSize());
        }
        std::vector<uint32_t> rxSizes;
    };

    class MockPdcpRlcProv : public NrRlcSapProvider
    {
      public:
        void TransmitPdcpPdu(TransmitPdcpPduParameters params) override
        {
            txPdus.push_back(params.pdcpPdu);
        }
        std::vector<Ptr<Packet>> txPdus;
    };

    void DoRun() override
    {
        // --- Part A: 18-bit NrNtnRlcAm > 1024 in-flight PDUs + re-segmentation + loss recovery ---
        Config::Reset();
        Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
        txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        txRlc->SetAttribute("MaxTxBufferSize", UintegerValue(4 * 1024 * 1024));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(600)));
        rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
        rxRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(300)));

        MockMac txMac;
        MockMac rxMac;
        MockRlcUser rxUser;
        MockRlcUser txUser;
        txMac.peer = rxRlc->GetNrMacSapUser();
        rxMac.peer = txRlc->GetNrMacSapUser();
        txRlc->SetNrMacSapProvider(&txMac);
        rxRlc->SetNrMacSapProvider(&rxMac);
        txRlc->SetNrRlcSapUser(&txUser);
        rxRlc->SetNrRlcSapUser(&rxUser);
        txRlc->SetRnti(1);
        txRlc->SetLcId(3);
        rxRlc->SetRnti(1);
        rxRlc->SetLcId(3);

        NS_TEST_ASSERT_MSG_EQ(txRlc->GetWindowSize(),
                              131072,
                              "18-bit NR RLC AM window size must be 131072");

        // Enqueue 1200 SDUs (> legacy 10-bit 512 window!) of 200 bytes each
        const uint32_t nSdus = 1200;
        for (uint32_t i = 0; i < nSdus; ++i)
        {
            NrRlcSapProvider::TransmitPdcpPduParameters tp;
            tp.pdcpPdu = Create<Packet>(200);
            tp.rnti = 1;
            tp.lcid = 3;
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(tp);
        }

        // Drop SDU #10 on first TX to exercise NACK + re-segmentation on a smaller grant
        for (uint32_t i = 0; i < nSdus; ++i)
        {
            if (i == 10)
            {
                txMac.dropNextData = true;
            }
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 220;
            opp.rnti = 1;
            opp.lcid = 3;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        }

        // Verify NO phantom BSR: txQueueSize and retxQueueSize must both be 0 while in flight
        NS_TEST_ASSERT_MSG_EQ(txMac.lastBsr.txQueueSize, 0, "txonBuffer must be empty");
        NS_TEST_ASSERT_MSG_EQ(txMac.lastBsr.retxQueueSize,
                              0,
                              "In-flight txedBuffer must NOT cause phantom retxQueueSize BSR");
        NS_TEST_ASSERT_MSG_EQ(txRlc->GetTxNext(), nSdus, "All 1200 SDUs sent without window stall");

        // Grant STATUS PDU on RX side after 1-way 240 ms GEO delay, then small 90-byte grants
        // on TX side to force byte-level re-segmentation of the lost 200-byte SDU #10
        Simulator::Schedule(MilliSeconds(300), [rxRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 128;
            opp.rnti = 1;
            opp.lcid = 3;
            rxRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });
        for (int k = 0; k < 6; ++k)
        {
            Simulator::Schedule(MilliSeconds(600 + k * 20), [txRlc]() {
                NrMacSapUser::TxOpportunityParameters opp{};
                opp.bytes = 90; // Smaller than 200B -> forces re-segmentation with SO!
                opp.rnti = 1;
                opp.lcid = 3;
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            });
        }

        Simulator::Stop(Seconds(1.5));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rxUser.rxCount,
                              nSdus,
                              "All 1200 SDUs must be delivered in-order after re-segmented retx");
        NS_TEST_ASSERT_MSG_EQ(rxUser.rxBytes,
                              nSdus * 200,
                              "Total reassembled payload bytes must match exactly");
        Simulator::Destroy();

        // --- Part B: 18-bit NrPdcp RX reordering, duplicate suppression & DiscardTimer ---
        Config::Reset();
        Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
        Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();
        txPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
        rxPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
        rxPdcp->SetAttribute("EnableReordering", BooleanValue(true));
        rxPdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(100)));
        txPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(200)));

        MockPdcpRlcProv mockRlc;
        MockPdcpUser mockRxUser;
        txPdcp->SetNrRlcSapProvider(&mockRlc);
        rxPdcp->SetNrPdcpSapUser(&mockRxUser);
        txPdcp->SetRnti(1);
        txPdcp->SetLcId(3);
        rxPdcp->SetRnti(1);
        rxPdcp->SetLcId(3);

        // Transmit 3 SDUs of distinct sizes 101, 102, 103
        for (uint32_t sz : {101u, 102u, 103u})
        {
            NrPdcpSapProvider::TransmitPdcpSduParameters p;
            p.pdcpSdu = Create<Packet>(sz);
            p.rnti = 1;
            p.lcid = 3;
            txPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
        }
        NS_TEST_ASSERT_MSG_EQ(mockRlc.txPdus.size(), 3, "3 PDCP PDUs must be generated");
        NS_TEST_ASSERT_MSG_EQ(mockRlc.txPdus[0]->GetSize(),
                              101 + 3,
                              "18-bit NR PDCP header must be 3 bytes");
        NS_TEST_ASSERT_MSG_EQ(txPdcp->GetBufferedTxSdus().size(),
                              3,
                              "TX SDU retention buffer must retain SDUs before DiscardTimer");

        // Deliver out-of-order: SN 2, duplicate SN 2, then SN 0, then SN 1
        rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(mockRlc.txPdus[2]->Copy());
        rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(mockRlc.txPdus[2]->Copy()); // dup
        NS_TEST_ASSERT_MSG_EQ(mockRxUser.rxSizes.size(),
                              0,
                              "SN 2 must be buffered awaiting SN 0 and SN 1");
        rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(mockRlc.txPdus[0]->Copy());
        NS_TEST_ASSERT_MSG_EQ(mockRxUser.rxSizes.size(), 1, "SN 0 delivered immediately");
        rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(mockRlc.txPdus[1]->Copy());
        NS_TEST_ASSERT_MSG_EQ(mockRxUser.rxSizes.size(),
                              3,
                              "SN 1 + buffered SN 2 delivered in-order, duplicate dropped");
        NS_TEST_ASSERT_MSG_EQ(mockRxUser.rxSizes[0], 101, "Order check [0]");
        NS_TEST_ASSERT_MSG_EQ(mockRxUser.rxSizes[1], 102, "Order check [1]");
        NS_TEST_ASSERT_MSG_EQ(mockRxUser.rxSizes[2], 103, "Order check [2]");

        // Advance past DiscardTimer (200 ms) and confirm TX SDU retention expired
        Simulator::Stop(MilliSeconds(300));
        Simulator::Run();
        NS_TEST_ASSERT_MSG_EQ(txPdcp->GetBufferedTxSdus().size(),
                              0,
                              "Buffered TX SDUs must expire when DiscardTimer fires");
        Simulator::Destroy();

        // --- Part C: End-to-end GEO link using RLC_NTN_AM_ALWAYS + UE UseNtnRlcAm ---
        auto s = BuildFddNtnLink(35786000.0, true, true, true, false);
        uint16_t dlPort = 7000;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        ApplicationContainer sinkApps = sinkHelper.Install(s.ueNodes.Get(0));
        sinkApps.Start(Seconds(0.1));
        sinkApps.Stop(Seconds(3.0));

        UdpClientHelper client(s.ueIpIface.GetAddress(0), dlPort);
        client.SetAttribute("MaxPackets", UintegerValue(500));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        client.SetAttribute("PacketSize", UintegerValue(1000));
        ApplicationContainer clientApps = client.Install(s.remoteHost);
        clientApps.Start(Seconds(1.2));
        clientApps.Stop(Seconds(2.4));

        Simulator::Stop(Seconds(3.0));
        Simulator::Run();
        uint64_t geoAmRx = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(geoAmRx,
                              100000,
                              "GEO link with NrNtnRlcAm + HARQ-disabled must deliver >100 kB");
        Simulator::Destroy();
    }
};

// -----------------------------------------------------------------------------
// Case 5: Half-Duplex FDD (HD-FDD) Handheld Mutual Exclusion
// -----------------------------------------------------------------------------
class NrNtnHalfDuplexFddTestCase : public TestCase
{
  public:
    NrNtnHalfDuplexFddTestCase()
        : TestCase("LEO Half-Duplex FDD handheld non-overlapping DL and UL scheduling")
    {
    }

  private:
    void DoRun() override
    {
        auto s = BuildFddNtnLink(600000.0, false, false, false, true);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));

        using SlotRntiKey = std::tuple<uint16_t, uint8_t, uint16_t, uint16_t>;
        std::set<SlotRntiKey> dlSlots;
        std::set<SlotRntiKey> ulSlots;

        gnbDev->GetMac(0)->TraceConnectWithoutContext(
            "DlScheduling",
            MakeBoundCallback(
                +[](std::set<SlotRntiKey>* setPtr, NrSchedulingCallbackInfo info) {
                    setPtr->emplace(info.m_frameNum, info.m_subframeNum, info.m_slotNum, info.m_rnti);
                },
                &dlSlots));
        gnbDev->GetMac(1)->TraceConnectWithoutContext(
            "UlScheduling",
            MakeBoundCallback(
                +[](std::set<SlotRntiKey>* setPtr, NrSchedulingCallbackInfo info) {
                    setPtr->emplace(info.m_frameNum, info.m_subframeNum, info.m_slotNum, info.m_rnti);
                },
                &ulSlots));

        // Simultaneous DL and UL traffic
        uint16_t dlPort = 8000;
        uint16_t ulPort = 8001;
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSink.Install(s.ueNodes.Get(0));
        auto ulSinkApps = ulSink.Install(s.remoteHost);
        dlSinkApps.Start(Seconds(0.1));
        dlSinkApps.Stop(Seconds(0.8));
        ulSinkApps.Start(Seconds(0.1));
        ulSinkApps.Stop(Seconds(0.8));

        UdpClientHelper dlClient(s.ueIpIface.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(500));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        dlClient.SetAttribute("PacketSize", UintegerValue(500));
        auto dlClientApps = dlClient.Install(s.remoteHost);
        dlClientApps.Start(Seconds(0.2));
        dlClientApps.Stop(Seconds(0.7));

        UdpClientHelper ulClient(s.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(500));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        ulClient.SetAttribute("PacketSize", UintegerValue(500));
        auto ulClientApps = ulClient.Install(s.ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.2));
        ulClientApps.Stop(Seconds(0.7));

        Simulator::Stop(Seconds(0.8));
        Simulator::Run();

        uint32_t overlapCount = 0;
        for (const auto& k : dlSlots)
        {
            if (ulSlots.contains(k))
            {
                ++overlapCount;
            }
        }

        uint64_t dlRx = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        uint64_t ulRx = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(dlRx, 0, "HD-FDD UE must receive DL traffic");
        NS_TEST_ASSERT_MSG_GT(ulRx, 0, "HD-FDD UE must transmit UL traffic");
        NS_TEST_ASSERT_MSG_EQ(overlapCount,
                              0,
                              "HD-FDD UE must NEVER be co-scheduled in DL and UL on the same slot");
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Captured RLC AM DATA PDU metadata recorded by RlcAmInspectMac.
 */
struct RlcAmTxDataRecord
{
    Time time;      ///< Transmission timestamp
    uint32_t sn{0}; ///< Data PDU sequence number
    bool poll{false}; ///< Polling bit (P) value
};

/**
 * @ingroup tests
 * @brief Captured RLC AM STATUS PDU metadata recorded by RlcAmInspectMac.
 */
struct RlcAmTxStatusRecord
{
    Time time;                   ///< Transmission timestamp
    uint32_t ackSn{0};           ///< STATUS PDU ACK_SN field
    std::vector<uint32_t> nacks; ///< STATUS PDU NACK_SN list
};

/**
 * @ingroup tests
 * @brief Minimal deterministic MAC SAP provider that inspects RLC AM headers and injects losses.
 */
class RlcAmInspectMac : public NrMacSapProvider
{
  public:
    /**
     * Record and forward (or drop) a transmitted RLC PDU.
     *
     * @param params MAC transmit parameters containing the serialized RLC PDU.
     */
    void TransmitPdu(TransmitPduParameters params) override
    {
        Ptr<Packet> inspect = params.pdu->Copy();
        NrNtnRlcAmHeader hdr;
        inspect->RemoveHeader(hdr);

        if (hdr.IsDataPdu())
        {
            const uint32_t sn = hdr.GetSequenceNumber();
            txDatas.push_back({Simulator::Now(), sn, hdr.GetPollingBit()});
            if (dropOnceDataSns.count(sn) > 0)
            {
                dropOnceDataSns.erase(sn);
                return;
            }
        }
        else
        {
            txStatuses.push_back({Simulator::Now(), hdr.GetAckSn(), hdr.GetNacks()});
            if (dropStatusCount > 0)
            {
                --dropStatusCount;
                ++droppedStatusCount;
                return;
            }
            ++deliveredStatusCount;
        }

        if (peer != nullptr)
        {
            NrMacSapUser::ReceivePduParameters rx{};
            rx.p = params.pdu;
            rx.rnti = params.rnti;
            rx.lcid = params.lcid;
            Simulator::Schedule(delay, &NrMacSapUser::ReceivePdu, peer, rx);
        }
    }

    /**
     * Record the latest buffer status report and peak retransmission queue size.
     *
     * @param params Buffer status report parameters from RLC.
     */
    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        lastBsr = params;
        if (params.retxQueueSize > maxRetxBsrBytes)
        {
            maxRetxBsrBytes = params.retxQueueSize;
        }
    }

    NrMacSapUser* peer{nullptr};                ///< Peer RLC MAC SAP user
    Time delay{MilliSeconds(5)};                ///< One-way propagation delay
    std::set<uint32_t> dropOnceDataSns;         ///< Data SNs to drop once on first transmission
    uint32_t dropStatusCount{0};                ///< Number of upcoming STATUS PDUs to drop
    uint32_t droppedStatusCount{0};             ///< Total STATUS PDUs dropped
    uint32_t deliveredStatusCount{0};           ///< Total STATUS PDUs delivered
    uint32_t maxRetxBsrBytes{0};                ///< Peak retxQueueSize advertised in BSR
    BufferStatusReportParameters lastBsr{};     ///< Most recent BSR parameters
    std::vector<RlcAmTxDataRecord> txDatas;     ///< Captured transmitted DATA PDUs
    std::vector<RlcAmTxStatusRecord> txStatuses; ///< Captured transmitted STATUS PDUs
};

/**
 * @ingroup tests
 * @brief Minimal RLC SAP user that counts delivered SDUs and bytes.
 */
class RlcAmCountUser : public NrRlcSapUser
{
  public:
    /**
     * Count a reassembled SDU delivered to PDCP.
     *
     * @param p Reassembled SDU packet.
     */
    void ReceivePdcpPdu(Ptr<Packet> p) override
    {
        ++rxCount;
        rxBytes += p->GetSize();
    }

    uint32_t rxCount{0};  ///< Number of delivered SDUs
    uint64_t rxBytes{0};  ///< Total delivered SDU payload bytes
};

/**
 * @ingroup tests
 * @brief RAII guard ensuring NrNtnRlcAm objects and Simulator are torn down before stack mocks.
 */
struct RlcAmCleanupGuard
{
    Ptr<NrNtnRlcAm>& txRlc;   ///< Transmitting RLC AM entity reference
    Ptr<NrNtnRlcAm>& rxRlc;   ///< Receiving RLC AM entity reference
    RlcAmInspectMac& txMac;   ///< TX-side mock MAC reference
    RlcAmInspectMac& rxMac;   ///< RX-side mock MAC reference

    /**
     * Dispose RLC entities, clear raw SAP pointers, and destroy Simulator state.
     */
    ~RlcAmCleanupGuard()
    {
        txMac.peer = nullptr;
        rxMac.peer = nullptr;
        if (txRlc)
        {
            txRlc->SetNrMacSapProvider(nullptr);
            txRlc->SetNrRlcSapUser(nullptr);
            txRlc->Dispose();
            txRlc = nullptr;
        }
        if (rxRlc)
        {
            rxRlc->SetNrMacSapProvider(nullptr);
            rxRlc->SetNrRlcSapUser(nullptr);
            rxRlc->Dispose();
            rxRlc = nullptr;
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.322 STATUS PDU ACK_SN (Sec. 5.3.4, 6.2.3.14) and t-PollRetransmit
 *        window-stall recovery (Sec. 5.3.3.4) in NrNtnRlcAm.
 */
class NrNtnRlcAmStatusAndPollRetxTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnRlcAmStatusAndPollRetxTestCase()
        : TestCase("NrNtnRlcAm STATUS PDU ACK_SN and t-PollRetransmit window-stall recovery "
                   "(TS 38.322 Sec. 5.3.4, 5.3.3.4, 6.2.3.14)")
    {
    }

  private:
    /**
     * Verify untruncated STATUS PDU sets ACK_SN past out-of-order received SDUs and triggers
     * immediate NACK retransmission without waiting for t-PollRetransmit.
     */
    void RunUntruncatedStatusAckSn()
    {
        Config::Reset();

        RlcAmInspectMac txMac;
        RlcAmInspectMac rxMac;
        RlcAmCountUser txUser;
        RlcAmCountUser rxUser;

        Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
        RlcAmCleanupGuard cleanup{txRlc, rxRlc, txMac, rxMac};

        txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(10)));
        txRlc->SetAttribute("PollPdu", UintegerValue(64));
        txRlc->SetAttribute("PollByte", UintegerValue(100000));
        rxRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(20)));
        rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));

        txMac.peer = rxRlc->GetNrMacSapUser();
        rxMac.peer = txRlc->GetNrMacSapUser();
        txMac.delay = MilliSeconds(5);
        rxMac.delay = MilliSeconds(5);
        txMac.dropOnceDataSns = {2};

        txRlc->SetNrMacSapProvider(&txMac);
        rxRlc->SetNrMacSapProvider(&rxMac);
        txRlc->SetNrRlcSapUser(&txUser);
        rxRlc->SetNrRlcSapUser(&rxUser);
        txRlc->SetRnti(1);
        txRlc->SetLcId(3);
        rxRlc->SetRnti(1);
        rxRlc->SetLcId(3);

        const uint32_t sduBytes = 100;
        const uint32_t numSdus = 6;
        for (uint32_t i = 0; i < numSdus; ++i)
        {
            NrRlcSapProvider::TransmitPdcpPduParameters tp{};
            tp.pdcpPdu = Create<Packet>(sduBytes);
            tp.rnti = 1;
            tp.lcid = 3;
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(tp);
        }

        for (uint32_t i = 0; i < numSdus; ++i)
        {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 128;
            opp.rnti = 1;
            opp.lcid = 3;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        }

        // Wait past t-Reassembly (20 ms + 5 ms delay) before granting STATUS PDU #1.
        Simulator::Schedule(MilliSeconds(40), [rxRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 64;
            opp.rnti = 1;
            opp.lcid = 3;
            rxRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        // Grant TX opportunity for NACK-triggered retransmission of SN 2.
        Simulator::Schedule(MilliSeconds(55), [txRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 128;
            opp.rnti = 1;
            opp.lcid = 3;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        // Grant RX opportunity for final STATUS PDU after SN 2 recovery.
        Simulator::Schedule(MilliSeconds(70), [rxRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 64;
            opp.rnti = 1;
            opp.lcid = 3;
            rxRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        Simulator::Stop(MilliSeconds(120));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT_OR_EQ(rxMac.txStatuses.size(),
                                    1u,
                                    "RX must transmit at least one STATUS PDU");
        if (!rxMac.txStatuses.empty())
        {
            NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[0].nacks.size(),
                                  1u,
                                  "First STATUS PDU must report exactly one missing SN");
            if (!rxMac.txStatuses[0].nacks.empty())
            {
                NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[0].nacks[0],
                                      2u,
                                      "First STATUS PDU must NACK missing SN 2");
            }
            NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[0].ackSn,
                                  6u,
                                  "STATUS PDU ACK_SN must advance past received SN 3..5 to 6, "
                                  "not stay at RX_Next=2 (TS 38.322 Sec. 5.3.4, 6.2.3.14)");
        }
        NS_TEST_ASSERT_MSG_GT_OR_EQ(txMac.maxRetxBsrBytes,
                                    sduBytes,
                                    "NACK(2) in STATUS PDU must enqueue SN 2 for retransmission "
                                    "before t-PollRetransmit expires");
        NS_TEST_ASSERT_MSG_EQ(rxUser.rxCount,
                              numSdus,
                              "All 6 SDUs must be delivered in order via STATUS NACK recovery");
        NS_TEST_ASSERT_MSG_EQ(rxUser.rxBytes,
                              numSdus * sduBytes,
                              "Delivered payload bytes must equal all 6 SDUs");
        NS_TEST_ASSERT_MSG_EQ(txRlc->GetTxNextAck(),
                              numSdus,
                              "TX_Next_Ack must reach 6 after recovery STATUS PDU");
    }

    /**
     * Verify size-truncated STATUS PDU sets ACK_SN to the next not-received SN not reported as
     * missing, avoiding both under-reporting (RX_Next) and false ACK (RX_Next_Highest).
     */
    void RunTruncatedStatusAckSn()
    {
        Config::Reset();

        RlcAmInspectMac txMac;
        RlcAmInspectMac rxMac;
        RlcAmCountUser txUser;
        RlcAmCountUser rxUser;

        Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
        RlcAmCleanupGuard cleanup{txRlc, rxRlc, txMac, rxMac};

        txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(10)));
        txRlc->SetAttribute("PollPdu", UintegerValue(64));
        txRlc->SetAttribute("PollByte", UintegerValue(100000));
        rxRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(20)));
        rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));

        txMac.peer = rxRlc->GetNrMacSapUser();
        rxMac.peer = txRlc->GetNrMacSapUser();
        txMac.delay = MilliSeconds(5);
        rxMac.delay = MilliSeconds(5);
        txMac.dropOnceDataSns = {1, 3, 5};

        txRlc->SetNrMacSapProvider(&txMac);
        rxRlc->SetNrMacSapProvider(&rxMac);
        txRlc->SetNrRlcSapUser(&txUser);
        rxRlc->SetNrRlcSapUser(&rxUser);
        txRlc->SetRnti(1);
        txRlc->SetLcId(3);
        rxRlc->SetRnti(1);
        rxRlc->SetLcId(3);

        // Compute the exact STATUS PDU grant that fits 2 NACKs (SN 1 and 3) but not SN 5.
        NrNtnRlcAmHeader probeHdr;
        probeHdr.SetControlPdu(true);
        probeHdr.SetAckSn(0);
        probeHdr.PushNack(1);
        probeHdr.PushNack(3);
        const uint32_t twoNackGrantBytes = probeHdr.GetSerializedSize();

        const uint32_t sduBytes = 100;
        const uint32_t numSdus = 8;
        for (uint32_t i = 0; i < numSdus; ++i)
        {
            NrRlcSapProvider::TransmitPdcpPduParameters tp{};
            tp.pdcpPdu = Create<Packet>(sduBytes);
            tp.rnti = 1;
            tp.lcid = 3;
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(tp);
        }

        for (uint32_t i = 0; i < numSdus; ++i)
        {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 128;
            opp.rnti = 1;
            opp.lcid = 3;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        }

        // Wait past two t-Reassembly intervals so RX_Highest_Status reaches 8.
        Simulator::Schedule(MilliSeconds(80), [rxRlc, twoNackGrantBytes]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = twoNackGrantBytes;
            opp.rnti = 1;
            opp.lcid = 3;
            rxRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        // Retransmit NACKed SN 1 and SN 3.
        for (uint32_t k = 0; k < 2; ++k)
        {
            Simulator::Schedule(MilliSeconds(95 + k * 5), [txRlc]() {
                NrMacSapUser::TxOpportunityParameters opp{};
                opp.bytes = 128;
                opp.rnti = 1;
                opp.lcid = 3;
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            });
        }

        // Full STATUS PDU #2 should report remaining missing SN 5 with ACK_SN = 8.
        Simulator::Schedule(MilliSeconds(115), [rxRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 64;
            opp.rnti = 1;
            opp.lcid = 3;
            rxRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        // Retransmit SN 5 (proves SN 5 was NOT falsely acknowledged by STATUS PDU #1).
        Simulator::Schedule(MilliSeconds(130), [txRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 128;
            opp.rnti = 1;
            opp.lcid = 3;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        // Final STATUS PDU #3 acknowledging all 8 SDUs.
        Simulator::Schedule(MilliSeconds(145), [rxRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 64;
            opp.rnti = 1;
            opp.lcid = 3;
            rxRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        Simulator::Stop(MilliSeconds(200));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_GT_OR_EQ(rxMac.txStatuses.size(),
                                    2u,
                                    "RX must transmit truncated and follow-up STATUS PDUs");
        if (rxMac.txStatuses.size() >= 1)
        {
            NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[0].nacks.size(),
                                  2u,
                                  "Truncated STATUS PDU must include exactly 2 NACKs");
            if (rxMac.txStatuses[0].nacks.size() >= 2)
            {
                NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[0].nacks[0], 1u, "First NACK must be SN 1");
                NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[0].nacks[1],
                                      3u,
                                      "Second NACK must be SN 3");
            }
            NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[0].ackSn,
                                  5u,
                                  "Truncated STATUS PDU ACK_SN must equal next unreported missing "
                                  "SN 5 (TS 38.322 Sec. 5.3.4, 6.2.3.14)");
        }
        if (rxMac.txStatuses.size() >= 2)
        {
            NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[1].nacks.size(),
                                  1u,
                                  "Second STATUS PDU must report remaining missing SN 5");
            if (!rxMac.txStatuses[1].nacks.empty())
            {
                NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[1].nacks[0],
                                      5u,
                                      "Remaining NACK must be SN 5");
            }
            NS_TEST_ASSERT_MSG_EQ(rxMac.txStatuses[1].ackSn,
                                  8u,
                                  "Second STATUS PDU ACK_SN must advance to 8");
        }
        NS_TEST_ASSERT_MSG_EQ(rxUser.rxCount,
                              numSdus,
                              "Unreported missing SN 5 must remain buffered at TX and recover");
        NS_TEST_ASSERT_MSG_EQ(rxUser.rxBytes,
                              numSdus * sduBytes,
                              "Delivered payload bytes must equal all 8 SDUs");
        NS_TEST_ASSERT_MSG_EQ(txRlc->GetTxNextAck(),
                              numSdus,
                              "TX_Next_Ack must reach 8 after all missing SDUs recover");
    }

    /**
     * Verify t-PollRetransmit expiry while the TX window is stalled with queued SDUs retransmits
     * an unacknowledged PDU with P=1, restarts t-PollRetransmit, and breaks the deadlock.
     */
    void RunWindowStallPollRetransmit()
    {
        Config::Reset();

        RlcAmInspectMac txMac;
        RlcAmInspectMac rxMac;
        RlcAmCountUser txUser;
        RlcAmCountUser rxUser;

        Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
        RlcAmCleanupGuard cleanup{txRlc, rxRlc, txMac, rxMac};

        txRlc->SetAttribute("SnFieldLength", UintegerValue(12));
        rxRlc->SetAttribute("SnFieldLength", UintegerValue(12));
        txRlc->SetAttribute("MaxTxBufferSize", UintegerValue(4 * 1024 * 1024));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(100)));
        txRlc->SetAttribute("PollPdu", UintegerValue(4096));
        txRlc->SetAttribute("PollByte", UintegerValue(10000000));
        txRlc->SetAttribute("MaxRetxThreshold", UintegerValue(8));
        rxRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(50)));
        rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));

        txMac.peer = rxRlc->GetNrMacSapUser();
        rxMac.peer = txRlc->GetNrMacSapUser();
        txMac.delay = MilliSeconds(10);
        rxMac.delay = MilliSeconds(10);
        // Drop the first two STATUS PDUs to verify both window-stall poll retx and timer restart.
        rxMac.dropStatusCount = 2;

        txRlc->SetNrMacSapProvider(&txMac);
        rxRlc->SetNrMacSapProvider(&rxMac);
        txRlc->SetNrRlcSapUser(&txUser);
        rxRlc->SetNrRlcSapUser(&rxUser);
        txRlc->SetRnti(1);
        txRlc->SetLcId(3);
        rxRlc->SetRnti(1);
        rxRlc->SetLcId(3);

        const uint32_t windowSize = txRlc->GetWindowSize();
        NS_TEST_ASSERT_MSG_EQ(windowSize, 2048u, "12-bit NR RLC AM window size must be 2048");

        const uint32_t sduBytes = 10;
        const uint32_t extraSdus = 2;
        const uint32_t totalSdus = windowSize + extraSdus;
        for (uint32_t i = 0; i < totalSdus; ++i)
        {
            NrRlcSapProvider::TransmitPdcpPduParameters tp{};
            tp.pdcpPdu = Create<Packet>(sduBytes);
            tp.rnti = 1;
            tp.lcid = 3;
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(tp);
        }

        // Fill the entire 12-bit TX window while leaving 2 SDUs queued in m_txQueue.
        for (uint32_t i = 0; i < windowSize + 1; ++i)
        {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 32;
            opp.rnti = 1;
            opp.lcid = 3;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        }

        NS_TEST_ASSERT_MSG_EQ(txRlc->GetTxNext(),
                              windowSize,
                              "TX must stall once 2048 unacknowledged SDUs fill the 12-bit window");
        NS_TEST_ASSERT_MSG_EQ(txRlc->GetTxNextAck(),
                              0u,
                              "TX_Next_Ack must remain 0 before any STATUS PDU arrives");
        NS_TEST_ASSERT_MSG_EQ(txMac.lastBsr.txQueueSize,
                              extraSdus * sduBytes,
                              "TX buffer must remain non-empty while TX window is stalled");
        NS_TEST_ASSERT_MSG_EQ(txMac.txDatas.size(),
                              windowSize,
                              "Exactly one window of DATA PDUs must be sent before stalling");
        if (!txMac.txDatas.empty())
        {
            NS_TEST_ASSERT_MSG_EQ(txMac.txDatas.back().poll,
                                  true,
                                  "Window-filling PDU must set P=1 and start t-PollRetransmit");
        }

        // Provide periodic TX opportunities on both peers across two t-PollRetransmit intervals.
        for (uint32_t tMs = 25; tMs <= 495; tMs += 10)
        {
            Simulator::Schedule(MilliSeconds(tMs), [txRlc, rxRlc]() {
                NrMacSapUser::TxOpportunityParameters opp{};
                opp.bytes = 64;
                opp.rnti = 1;
                opp.lcid = 3;
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            });
        }

        Simulator::Stop(MilliSeconds(500));
        Simulator::Run();

        uint32_t polledRetxAfterExpiry = 0;
        for (const auto& rec : txMac.txDatas)
        {
            if (rec.time >= MilliSeconds(100) && rec.sn < windowSize && rec.poll)
            {
                ++polledRetxAfterExpiry;
            }
        }

        NS_TEST_ASSERT_MSG_GT_OR_EQ(polledRetxAfterExpiry,
                                    2u,
                                    "t-PollRetransmit expiry while window-stalled with queued "
                                    "SDUs must retransmit an unacked PDU with P=1 and restart "
                                    "t-PollRetransmit (TS 38.322 Sec. 5.3.3.4)");
        NS_TEST_ASSERT_MSG_EQ(rxMac.droppedStatusCount,
                              2u,
                              "Both initial STATUS PDUs must be generated and dropped");
        NS_TEST_ASSERT_MSG_EQ(rxUser.rxCount,
                              totalSdus,
                              "TX must recover from window stall and deliver all 2050 SDUs");
        NS_TEST_ASSERT_MSG_EQ(rxUser.rxBytes,
                              totalSdus * sduBytes,
                              "Total delivered bytes must match all 2050 SDUs");
        NS_TEST_ASSERT_MSG_EQ(txRlc->GetTxNext(),
                              totalSdus,
                              "TX_Next must advance past window stall to 2050");
        NS_TEST_ASSERT_MSG_EQ(txRlc->GetTxNextAck(),
                              totalSdus,
                              "TX_Next_Ack must reach 2050 after final STATUS PDU");
    }

    void DoRun() override
    {
        RunUntruncatedStatusAckSn();
        RunTruncatedStatusAckSn();
        RunWindowStallPollRetransmit();
    }
};

class NrNtnPhase2TestSuite : public TestSuite
{
  public:
    NrNtnPhase2TestSuite()
        : TestSuite("nr-ntn-phase2", Type::SYSTEM)
    {
        AddTestCase(new NrNtnGeoHarqDisabledTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnSib19AndClosedLoopTaTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnDopplerIciAndFeederSnrTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRlcAmAndPdcpTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHalfDuplexFddTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRlcAmStatusAndPollRetxTestCase(), Duration::QUICK);
    }
};

static NrNtnPhase2TestSuite g_nrNtnPhase2TestSuite;

} // namespace
