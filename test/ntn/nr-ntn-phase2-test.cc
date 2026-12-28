// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/bandwidth-part-ue.h"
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
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nr-amc.h"
#include "ns3/nr-as-sap.h"
#include "ns3/nr-ch-access-manager.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-chunk-processor.h"
#include "ns3/nr-control-messages.h"
#include "ns3/nr-eesm-cc-t1.h"
#include "ns3/nr-eesm-error-model.h"
#include "ns3/nr-eesm-ir-t1.h"
#include "ns3/nr-epc-ue-nas.h"
#include "ns3/nr-gnb-mac.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-header-vs.h"
#include "ns3/nr-mac-scheduler-ns3.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-mac-short-bsr-ce.h"
#include "ns3/nr-mimo-matrices.h"
#include "ns3/nr-ntn-common.h"
#include "ns3/nr-ntn-doppler-model.h"
#include "ns3/nr-ntn-f1-split.h"
#include "ns3/nr-ntn-rlc-am.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-pdcp-header.h"
#include "ns3/nr-pdcp.h"
#include "ns3/nr-phy-sap.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-radio-bearer-info.h"
#include "ns3/nr-radio-bearer-tag.h"
#include "ns3/nr-rlc-am-header.h"
#include "ns3/nr-rlc-am.h"
#include "ns3/nr-rlc-header.h"
#include "ns3/nr-rlc-tag.h"
#include "ns3/nr-rlc-um.h"
#include "ns3/nr-simple-ue-component-carrier-manager.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-spectrum-signal-parameters.h"
#include "ns3/nr-spectrum-value-helper.h"
#include "ns3/nr-ue-cphy-sap.h"
#include "ns3/nr-ue-mac.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/packet-burst.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/test.h"
#include "ns3/uniform-planar-array.h"

#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <string>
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
                double fixedFeederSnrLinear = 0.0,
                uint8_t numHarqProcesses = 16)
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
    Config::SetDefault("ns3::NrGnbMac::NumHarqProcess", UintegerValue(numHarqProcesses));
    Config::SetDefault("ns3::NrUeMac::NumHarqProcess", UintegerValue(numHarqProcesses));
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
        struct Sib19TestCleanupGuard
        {
            ~Sib19TestCleanupGuard()
            {
                Simulator::Destroy();
            }
        };

        auto s = BuildFddNtnLink(600000.0, false, false, false, false);
        Sib19TestCleanupGuard cleanup;
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));

        // Configure SIB19 broadcast with 5 ms common TA
        NrRrcSap::SystemInformationBlockType19 sib19;
        sib19.taCommonSec = 0.005;
        sib19.taCommonDriftSecPerSec = 1e-6;
        sib19.ntnUlSyncValidityDuration = Seconds(60);
        gnbDev->GetPhy(0)->SetSib19(sib19);
        gnbDev->GetPhy(0)->SetSib19Periodicity(MilliSeconds(40));

        // Inject a 12-bit unsigned RAR TA command (T_A = 10 -> +10 * 16 * 64 * Tc = +5.2083 us)
        gnbDev->GetMac(1)->SetFixedRarTaCommand(10, true);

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
        const NrNtnTaCommonInfo rxTaCommon = s.ueTa->GetTaCommonInfo();
        NS_TEST_ASSERT_MSG_GT(rxTaCommon.epochTime,
                              Seconds(0),
                              "Auto-updated SIB19 epochTime must advance across periodic "
                              "broadcasts");
        const double expectedTaCommonAtEpoch = 0.005 + 1e-6 * rxTaCommon.epochTime.GetSeconds();
        NS_TEST_ASSERT_MSG_EQ_TOL(
            rxTaCommon.taCommonSec,
            expectedTaCommonAtEpoch,
            1e-9,
            "UE NrNtnTimingAdvance must adopt drift-propagated SIB19 taCommonSec at epochTime");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            s.ueTa->GetCommonTa(Simulator::Now()).GetSeconds(),
            0.005 + 1e-6 * Simulator::Now().GetSeconds(),
            2e-9,
            "UE evaluated common TA must preserve cumulative drift from t=0 across SIB19 "
            "refreshes");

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

/**
 * @ingroup tests
 * @brief Recorded UE-side RF activity window (RX or TX) in wall-clock simulation time.
 */
struct HdFddUeInterval
{
    Time start;       ///< Activity start time at UE antenna
    Time end;         ///< Activity end time at UE antenna
    std::string kind; ///< Channel label (DL_DATA, DL_CTRL, UL_DATA, UL_SRS, UL_HARQ)
};

/**
 * @ingroup tests
 * @brief Recorded gNB scheduling event paired with instantaneous UE timing advance.
 */
struct HdFddGnbSlotRecord
{
    uint64_t absSlot{0}; ///< Normalized gNB slot index (SfnSf::Normalize())
    uint16_t rnti{0};    ///< Scheduled UE RNTI
    Time ta;             ///< UE total TA at scheduling time
};

/**
 * @ingroup tests
 * @brief Summary of HD-FDD UE wall-clock conflict and switching-guard audit.
 */
struct HdFddUeAuditResult
{
    uint32_t overlapCount{0};        ///< Number of overlapping RX/TX interval pairs
    uint32_t guardViolationCount{0}; ///< Number of non-overlapping pairs below guard threshold
    Time minGap{Time::Max()};        ///< Minimum observed non-overlapping RX<->TX gap
};

/**
 * @ingroup tests
 * @brief RAII guard ensuring Simulator::Destroy() runs before local trace targets unwind.
 */
struct HdFddSimDestroyGuard
{
    /**
     * Destroy simulator state on scope exit.
     */
    ~HdFddSimDestroyGuard()
    {
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Audit UE wall-clock RX vs TX intervals for HD-FDD overlap and switching guard.
 *
 * Per 3GPP TS 38.213 Sec. 11.1 and TR 38.821 Sec. 7.3.1.2, a half-duplex FDD UE cannot
 * receive and transmit simultaneously and requires a non-zero RF switching guard between
 * DL reception and UL transmission.
 *
 * @param rxIntervals Recorded UE DL reception intervals.
 * @param txIntervals Recorded UE UL transmission intervals.
 * @param minSwitchGuard Minimum required Rx-to-Tx and Tx-to-Rx switching guard duration.
 * @return Audit counters and minimum observed separation gap.
 */
HdFddUeAuditResult
AuditHdFddUeIntervals(const std::vector<HdFddUeInterval>& rxIntervals,
                      const std::vector<HdFddUeInterval>& txIntervals,
                      Time minSwitchGuard)
{
    HdFddUeAuditResult res;
    for (const auto& rx : rxIntervals)
    {
        for (const auto& tx : txIntervals)
        {
            if (rx.start < tx.end && tx.start < rx.end)
            {
                ++res.overlapCount;
            }
            else
            {
                const Time gap = (rx.end <= tx.start) ? (tx.start - rx.end) : (rx.start - tx.end);
                if (gap < res.minGap)
                {
                    res.minGap = gap;
                }
                if (gap < minSwitchGuard)
                {
                    ++res.guardViolationCount;
                }
            }
        }
    }
    return res;
}

/**
 * @ingroup tests
 * @brief Count TA-shifted DL/UL gNB slot collisions where DL slot n overlaps UL slot m at the UE.
 *
 * In NTN FDD, UL slot m is transmitted by the UE T_TA earlier than gNB reception, so DL slot n
 * overlaps UL slot m = n + floor(T_TA / T_slot) (and also n + ceil(T_TA / T_slot) when the
 * fractional TA offset is significant).
 *
 * @param dlRecords Recorded gNB DL scheduling events.
 * @param ulRecords Recorded gNB UL scheduling events.
 * @param slotPeriod Slot duration T_slot.
 * @param floorConflicts Output count of hard collisions at n + floor(T_TA / T_slot).
 * @param ceilConflicts Output count of hard collisions at n + ceil(T_TA / T_slot).
 */
void
CountTaShiftedGnbSlotConflicts(const std::vector<HdFddGnbSlotRecord>& dlRecords,
                               const std::vector<HdFddGnbSlotRecord>& ulRecords,
                               Time slotPeriod,
                               uint32_t& floorConflicts,
                               uint32_t& ceilConflicts)
{
    floorConflicts = 0;
    ceilConflicts = 0;
    std::set<std::pair<uint64_t, uint16_t>> ulSet;
    for (const auto& u : ulRecords)
    {
        ulSet.emplace(u.absSlot, u.rnti);
    }
    const double slotSec = slotPeriod.GetSeconds();
    for (const auto& d : dlRecords)
    {
        const double taSlotsExact = d.ta.GetSeconds() / slotSec;
        const auto taFloor = static_cast<uint64_t>(std::floor(taSlotsExact));
        const auto taCeil = static_cast<uint64_t>(std::ceil(taSlotsExact));
        const double frac = taSlotsExact - static_cast<double>(taFloor);
        if (frac < 0.85 && ulSet.contains({d.absSlot + taFloor, d.rnti}))
        {
            ++floorConflicts;
        }
        if (frac > 0.15 && taCeil > taFloor && ulSet.contains({d.absSlot + taCeil, d.rnti}))
        {
            ++ceilConflicts;
        }
    }
}

/**
 * @ingroup tests
 * @brief Attach UE PHY/SpectrumPhy and gNB MAC traces to capture HD-FDD activity windows.
 *
 * Captures scheduler-controlled UE RX (DL DATA, UE-addressed DL CTRL) and UE TX
 * (UL DATA/MSG3, UL SRS, UL CTRL DL_HARQ) in wall-clock UE time, plus gNB DL/UL slot indices.
 */
struct HdFddTraceCollector
{
    Time auditStart{Seconds(0.18)};               ///< Ignore pre-attach transient before this time
    std::vector<HdFddGnbSlotRecord> dlGnbSlots;   ///< gNB DL data allocations
    std::vector<HdFddGnbSlotRecord> ulGnbSlots;   ///< gNB UL data allocations
    std::vector<HdFddUeInterval> dlDataIntervals; ///< UE DL PDSCH reception windows
    std::vector<HdFddUeInterval> dlCtrlIntervals; ///< UE-addressed DL CTRL (DCI/RAR) RX windows
    std::vector<HdFddUeInterval> ulDataIntervals; ///< UE UL PUSCH/MSG3 transmission windows
    std::vector<HdFddUeInterval> ulSrsIntervals;  ///< UE UL SRS transmission windows
    std::vector<HdFddUeInterval> ulHarqIntervals; ///< UE UL CTRL (DL_HARQ) transmission windows

    /**
     * Connect all gNB MAC and UE PHY/SpectrumPhy traces for a single paired FDD NTN UE.
     *
     * @param gnbDev Serving gNB net device (BWP 0 = DL, BWP 1 = UL).
     * @param ueDev Target UE net device (BWP 0 = DL, BWP 1 = UL).
     * @param ueTa UE NTN timing advance object.
     */
    void Connect(Ptr<NrGnbNetDevice> gnbDev,
                 Ptr<NrUeNetDevice> ueDev,
                 Ptr<NrNtnTimingAdvance> ueTa)
    {
        const uint8_t mu = gnbDev->GetPhy(0)->GetNumerology();
        const Time symPeriod = ueDev->GetPhy(0)->GetSymbolPeriod();
        const uint8_t dlCtrlSyms =
            DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(0))->GetDlCtrlSyms();
        const uint8_t ulCtrlSyms =
            DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(1))->GetUlCtrlSyms();
        const Time dlCtrlDur = symPeriod * dlCtrlSyms - NanoSeconds(1);
        const Time ulCtrlDur = symPeriod * ulCtrlSyms - NanoSeconds(1);
        const Time srsSymDur = symPeriod - NanoSeconds(1);

        gnbDev->GetMac(0)->TraceConnectWithoutContext(
            "DlScheduling",
            MakeBoundCallback(
                +[](HdFddTraceCollector* col,
                    Ptr<NrNtnTimingAdvance> ta,
                    uint8_t numerology,
                    NrSchedulingCallbackInfo info) {
                    if (Simulator::Now() < col->auditStart)
                    {
                        return;
                    }
                    SfnSf sfn(info.m_frameNum, info.m_subframeNum, info.m_slotNum, numerology);
                    col->dlGnbSlots.push_back(
                        {sfn.Normalize(), info.m_rnti, ta->GetTotalTa(Simulator::Now())});
                },
                this,
                ueTa,
                mu));

        gnbDev->GetMac(1)->TraceConnectWithoutContext(
            "UlScheduling",
            MakeBoundCallback(
                +[](HdFddTraceCollector* col,
                    Ptr<NrNtnTimingAdvance> ta,
                    uint8_t numerology,
                    NrSchedulingCallbackInfo info) {
                    if (Simulator::Now() < col->auditStart)
                    {
                        return;
                    }
                    SfnSf sfn(info.m_frameNum, info.m_subframeNum, info.m_slotNum, numerology);
                    col->ulGnbSlots.push_back(
                        {sfn.Normalize(), info.m_rnti, ta->GetTotalTa(Simulator::Now())});
                },
                this,
                ueTa,
                mu));

        ueDev->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxDataTrace",
            MakeBoundCallback(
                +[](HdFddTraceCollector* col,
                    const SfnSf&,
                    Ptr<const SpectrumValue>,
                    const Time& duration,
                    uint16_t,
                    uint16_t) {
                    const Time now = Simulator::Now();
                    if (now < col->auditStart)
                    {
                        return;
                    }
                    col->dlDataIntervals.push_back({now, now + duration, "DL_DATA"});
                },
                this));

        ueDev->GetPhy(1)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "TxDataTrace",
            MakeBoundCallback(
                +[](HdFddTraceCollector* col, Time duration) {
                    const Time now = Simulator::Now();
                    if (now < col->auditStart)
                    {
                        return;
                    }
                    col->ulDataIntervals.push_back({now, now + duration, "UL_DATA"});
                },
                this));

        ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "UePhyRxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](HdFddTraceCollector* col,
                    Time ctrlDur,
                    SfnSf,
                    uint16_t,
                    uint16_t rnti,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    const Time now = Simulator::Now();
                    if (now < col->auditStart || !msg)
                    {
                        return;
                    }
                    bool addressedToUe = false;
                    if (msg->GetMessageType() == NrControlMessage::DL_DCI)
                    {
                        auto dciMsg =
                            ConstCast<NrDlDciMessage>(DynamicCast<const NrDlDciMessage>(msg));
                        addressedToUe = dciMsg && dciMsg->GetDciInfoElement() && rnti > 0 &&
                                        dciMsg->GetDciInfoElement()->m_rnti == rnti;
                    }
                    else if (msg->GetMessageType() == NrControlMessage::UL_DCI)
                    {
                        auto dciMsg =
                            ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
                        addressedToUe = dciMsg && dciMsg->GetDciInfoElement() && rnti > 0 &&
                                        dciMsg->GetDciInfoElement()->m_rnti == rnti;
                    }
                    else if (msg->GetMessageType() == NrControlMessage::RAR)
                    {
                        addressedToUe = true;
                    }
                    if (addressedToUe)
                    {
                        const Time start = (now > ctrlDur) ? (now - ctrlDur) : Time(0);
                        col->dlCtrlIntervals.push_back({start, now, "DL_CTRL"});
                    }
                },
                this,
                dlCtrlDur));

        ueDev->GetPhy(1)->TraceConnectWithoutContext(
            "UePhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](HdFddTraceCollector* col,
                    Time srsDur,
                    Time harqDur,
                    SfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    const Time now = Simulator::Now();
                    if (now < col->auditStart || !msg)
                    {
                        return;
                    }
                    if (msg->GetMessageType() == NrControlMessage::SRS)
                    {
                        col->ulSrsIntervals.push_back({now, now + srsDur, "UL_SRS"});
                    }
                    else if (msg->GetMessageType() == NrControlMessage::DL_HARQ)
                    {
                        col->ulHarqIntervals.push_back({now, now + harqDur, "UL_HARQ"});
                    }
                },
                this,
                srsSymDur,
                ulCtrlDur));
    }

    /**
     * Collect all scheduler-controlled UE RX intervals (DL DATA + UE-addressed DL CTRL).
     *
     * @return Combined RX interval vector.
     */
    std::vector<HdFddUeInterval> GetAllRxIntervals() const
    {
        std::vector<HdFddUeInterval> out = dlDataIntervals;
        out.insert(out.end(), dlCtrlIntervals.begin(), dlCtrlIntervals.end());
        return out;
    }

    /**
     * Collect all scheduler-controlled UE TX intervals (UL DATA/MSG3 + UL SRS + UL CTRL DL_HARQ).
     *
     * @return Combined TX interval vector.
     */
    std::vector<HdFddUeInterval> GetAllTxIntervals() const
    {
        std::vector<HdFddUeInterval> out = ulDataIntervals;
        out.insert(out.end(), ulSrsIntervals.begin(), ulSrsIntervals.end());
        out.insert(out.end(), ulHarqIntervals.begin(), ulHarqIntervals.end());
        return out;
    }
};

// -----------------------------------------------------------------------------
// Case 5: Half-Duplex FDD (HD-FDD) Handheld TA-Shifted UE-Time Mutual Exclusion
// -----------------------------------------------------------------------------
/**
 * @ingroup tests
 * @brief Verify LEO 600 km HD-FDD enforces TA-shifted UE-time non-overlap and switching guard.
 */
class NrNtnHalfDuplexFddTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnHalfDuplexFddTestCase()
        : TestCase("LEO Half-Duplex FDD handheld TA-shifted UE-time non-overlapping DL and UL")
    {
    }

  private:
    void DoRun() override
    {
        HdFddTraceCollector collector;
        HdFddSimDestroyGuard simGuard;

        auto s = BuildFddNtnLink(600000.0, false, false, false, true);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));
        collector.Connect(gnbDev, ueDev, s.ueTa);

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

        const uint64_t dlRx = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(dlRx, 0, "HD-FDD UE must receive DL traffic");
        NS_TEST_ASSERT_MSG_GT(ulRx, 0, "HD-FDD UE must transmit UL traffic");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(collector.dlDataIntervals.size(),
                                    10u,
                                    "HD-FDD UE must record sufficient DL DATA receptions");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(collector.ulDataIntervals.size(),
                                    10u,
                                    "HD-FDD UE must record sufficient UL DATA transmissions");
        NS_TEST_ASSERT_MSG_GT(collector.dlCtrlIntervals.size(),
                              0u,
                              "HD-FDD UE must record UE-addressed DL CTRL receptions");
        NS_TEST_ASSERT_MSG_GT(collector.ulHarqIntervals.size(),
                              0u,
                              "HD-FDD UE must record UL CTRL (DL_HARQ) transmissions");

        uint32_t floorConflicts = 0;
        uint32_t ceilConflicts = 0;
        CountTaShiftedGnbSlotConflicts(collector.dlGnbSlots,
                                       collector.ulGnbSlots,
                                       gnbDev->GetPhy(0)->GetSlotPeriod(),
                                       floorConflicts,
                                       ceilConflicts);
        NS_TEST_ASSERT_MSG_EQ(
            floorConflicts + ceilConflicts,
            0u,
            "HD-FDD UE must never be scheduled in TA-shifted conflicting DL/UL slots "
            "(TS 38.213 Sec. 11.1, TR 38.821 Sec. 7.3.1.2)");

        const auto audit = AuditHdFddUeIntervals(collector.GetAllRxIntervals(),
                                                 collector.GetAllTxIntervals(),
                                                 MicroSeconds(10));
        NS_TEST_ASSERT_MSG_EQ(audit.overlapCount,
                              0u,
                              "HD-FDD UE must never overlap DL RX (DATA/CTRL) and UL TX "
                              "(DATA/CTRL) in UE wall-clock time");
        NS_TEST_ASSERT_MSG_EQ(audit.guardViolationCount,
                              0u,
                              "HD-FDD UE must observe >= 10 us Rx<->Tx switching guard "
                              "(min observed gap="
                                  << audit.minGap.As(Time::US) << ")");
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

/**
 * @ingroup tests
 * @brief Minimal CSCHED SAP user mock for deterministic HD-FDD scheduler unit tests.
 */
class HdFddTestCschedSapUser : public NrMacCschedSapUser
{
  public:
    void CschedCellConfigCnf(const CschedCellConfigCnfParameters&) override
    {
    }

    void CschedUeConfigCnf(const CschedUeConfigCnfParameters&) override
    {
    }

    void CschedLcConfigCnf(const CschedLcConfigCnfParameters&) override
    {
    }

    void CschedLcReleaseCnf(const CschedLcReleaseCnfParameters&) override
    {
    }

    void CschedUeReleaseCnf(const CschedUeReleaseCnfParameters&) override
    {
    }

    void CschedUeConfigUpdateInd(const CschedUeConfigUpdateIndParameters&) override
    {
    }

    void CschedCellConfigUpdateInd(const CschedCellConfigUpdateIndParameters&) override
    {
    }
};

/**
 * @ingroup tests
 * @brief Minimal SCHED SAP user mock capturing scheduling allocations per slot.
 */
class HdFddTestSchedSapUser : public NrMacSchedSapUser
{
  public:
    /**
     * Constructor.
     *
     * @param bwpId Bandwidth part index (0 for DL, 1 for UL).
     * @param cb Callback invoked on each SchedConfigInd.
     */
    HdFddTestSchedSapUser(uint16_t bwpId,
                          std::function<void(const SchedConfigIndParameters&)> cb)
        : m_bwpId(bwpId),
          m_cb(std::move(cb))
    {
    }

    void SchedConfigInd(const SchedConfigIndParameters& params) override
    {
        if (m_cb)
        {
            m_cb(params);
        }
    }

    Ptr<const SpectrumModel> GetSpectrumModel() const override
    {
        return nullptr;
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return 1;
    }

    uint8_t GetNumHarqProcess() const override
    {
        return 16;
    }

    uint16_t GetBwpId() const override
    {
        return m_bwpId;
    }

    uint16_t GetCellId() const override
    {
        return 1;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    void BuildRarList(SlotAllocInfo&) override
    {
    }

  private:
    uint16_t m_bwpId{0};                                          ///< BWP index
    std::function<void(const SchedConfigIndParameters&)> m_cb;    ///< Allocation callback
};

/**
 * @ingroup tests
 * @brief RAII cleanup guard disposing paired schedulers before stack SAP mocks unwind.
 */
struct HdFddPairedSchedCleanupGuard
{
    Ptr<NrMacSchedulerTdmaRR>& dlSched; ///< Paired DL scheduler
    Ptr<NrMacSchedulerTdmaRR>& ulSched; ///< Paired UL scheduler

    /**
     * Dispose both schedulers and destroy simulator events cleanly.
     */
    ~HdFddPairedSchedCleanupGuard()
    {
        if (dlSched)
        {
            dlSched->Dispose();
            dlSched = nullptr;
        }
        if (ulSched)
        {
            ulSched->Dispose();
            ulSched = nullptr;
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Comprehensive HD-FDD conformance tests covering TA-shifted fractional/integer slots,
 *        Rx<->Tx switching guard, SRS, RACH/MSG3, DL/UL CTRL, and HARQ retransmissions.
 */
class NrNtnHdFddTaShiftGuardAndChannelsTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnHdFddTaShiftGuardAndChannelsTestCase()
        : TestCase("HD-FDD TA-shifted integer and fractional slots, switching guard, SRS, RACH "
                   "MSG3, CTRL, and HARQ retx conformance")
    {
    }

  private:
    /**
     * Configure a single UE with LCID 0..3 on a scheduler instance.
     *
     * @param sched Target scheduler.
     * @param rnti UE RNTI.
     */
    static void AttachUeToScheduler(const Ptr<NrMacSchedulerNs3>& sched, uint16_t rnti)
    {
        NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
        ueCfg.m_rnti = rnti;
        ueCfg.m_beamId = BeamId(0, 120.0);
        sched->DoCschedUeConfigReq(ueCfg);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcCfg{};
        lcCfg.m_rnti = rnti;
        lcCfg.m_reconfigureFlag = false;
        nr::LogicalChannelConfigListElement_s lc{};
        lc.m_direction = nr::LogicalChannelConfigListElement_s::Direction_e::DIR_BOTH;
        lc.m_qosBearerType = nr::LogicalChannelConfigListElement_s::QosBearerType_e::QBT_NON_GBR;
        lc.m_fiveQi = 9;
        for (uint8_t i = 0; i < 4; ++i)
        {
            lc.m_logicalChannelGroup = i;
            lc.m_logicalChannelIdentity = i;
            lcCfg.m_logicalChannelConfigList.emplace_back(lc);
        }
        sched->DoCschedLcConfigReq(lcCfg);
    }

    /**
     * Initialize paired FDD DL/UL TDMA RR schedulers sharing an HD-FDD reservation map.
     *
     * @param dlUser DL SCHED SAP user.
     * @param ulUser UL SCHED SAP user.
     * @param dlCuser DL CSCHED SAP user.
     * @param ulCuser UL CSCHED SAP user.
     * @param enableSrs Enable UL SRS scheduling in UL slots.
     * @param disableDlHarqFb Disable DL HARQ feedback on DL scheduler.
     * @return Pair of configured (DL, UL) schedulers.
     */
    static std::pair<Ptr<NrMacSchedulerTdmaRR>, Ptr<NrMacSchedulerTdmaRR>>
    CreatePairedHdFddSchedulers(HdFddTestSchedSapUser* dlUser,
                                HdFddTestSchedSapUser* ulUser,
                                HdFddTestCschedSapUser* dlCuser,
                                HdFddTestCschedSapUser* ulCuser,
                                bool enableSrs,
                                bool disableDlHarqFb)
    {
        Config::Reset();
        if (enableSrs)
        {
            Config::SetDefault("ns3::NrMacSchedulerSrsDefault::StartingPeriodicity",
                               UintegerValue(4));
        }
        auto sharedMap = std::make_shared<NrMacSchedulerNs3::HdFddSlotMap>();

        auto dlSched = CreateObject<NrMacSchedulerTdmaRR>();
        auto ulSched = CreateObject<NrMacSchedulerTdmaRR>();

        for (auto& sched : {dlSched, ulSched})
        {
            sched->SetAttribute("AllUesHalfDuplexFdd", BooleanValue(true));
            sched->SetAttribute("FixedMcsDl", BooleanValue(true));
            sched->SetAttribute("StartingMcsDl", UintegerValue(10));
            sched->SetAttribute("FixedMcsUl", BooleanValue(true));
            sched->SetAttribute("StartingMcsUl", UintegerValue(10));
            sched->SetAttribute("HarqTimeoutSlots", UintegerValue(40));
            sched->SetAttribute("DisableDlHarqFeedback", BooleanValue(disableDlHarqFb));
            sched->SetAttribute("EnableSrsInUlSlots", BooleanValue(enableSrs));
            sched->InstallDlAmc(CreateObject<NrAmc>());
            sched->InstallUlAmc(CreateObject<NrAmc>());
            sched->SetDlCtrlSyms(1);
            sched->SetUlCtrlSyms(1);
            sched->SetHdFddSlotReservationMap(sharedMap);
        }

        dlSched->SetMacSchedSapUser(dlUser);
        dlSched->SetMacCschedSapUser(dlCuser);
        ulSched->SetMacSchedSapUser(ulUser);
        ulSched->SetMacCschedSapUser(ulCuser);

        NrMacCschedSapProvider::CschedCellConfigReqParameters cellCfg{};
        cellCfg.m_dlBandwidth = 10;
        cellCfg.m_ulBandwidth = 10;
        dlSched->DoCschedCellConfigReq(cellCfg);
        ulSched->DoCschedCellConfigReq(cellCfg);

        AttachUeToScheduler(dlSched, 1);
        AttachUeToScheduler(ulSched, 1);
        return {dlSched, ulSched};
    }

    /**
     * Enqueue DL RLC buffer bytes for a UE on the DL scheduler.
     *
     * @param dlSched DL scheduler.
     * @param rnti UE RNTI.
     * @param bytes Queue size in bytes.
     */
    static void EnqueueDlBuffer(const Ptr<NrMacSchedulerNs3>& dlSched,
                                uint16_t rnti,
                                uint32_t bytes)
    {
        NrMacSchedSapProvider::SchedDlRlcBufferReqParameters buf{};
        buf.m_rnti = rnti;
        buf.m_logicalChannelIdentity = 3;
        buf.m_rlcTransmissionQueueSize = bytes;
        dlSched->DoSchedDlRlcBufferReq(buf);
    }

    /**
     * Report UL BSR buffer level for a UE on the UL scheduler.
     *
     * @param ulSched UL scheduler.
     * @param rnti UE RNTI.
     * @param bsrLevel BSR index (0..63) applied to LCG 0.
     */
    static void ReportUlBsr(const Ptr<NrMacSchedulerNs3>& ulSched,
                            uint16_t rnti,
                            uint8_t bsrLevel)
    {
        NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters bsrParams{};
        MacCeElement bsr{};
        bsr.m_rnti = rnti;
        bsr.m_macCeType = MacCeElement::BSR;
        bsr.m_macCeValue.m_bufferStatus = {bsrLevel, 0, 0, 0};
        bsrParams.m_macCeList.push_back(bsr);
        ulSched->DoSchedUlMacCtrlInfoReq(bsrParams);
    }

    /**
     * Verify live NTN HD-FDD at exact ~4.000 ms integer TA with UL SRS enabled.
     */
    void RunIntegerTaWithSrsAndGuard()
    {
        HdFddTraceCollector collector;
        HdFddSimDestroyGuard simGuard;

        // 606.713 km spherical orbit vs WGS84 equator yields ~599.585 km nadir distance -> ~4.000
        // ms RTT (4.000 slots at mu=0), exposing zero-gap Rx<->Tx switching without guard.
        auto s = BuildFddNtnLink(606713.0, false, false, false, true);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));
        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(1))
            ->SetAttribute("EnableSrsInUlSlots", BooleanValue(true));
        collector.Connect(gnbDev, ueDev, s.ueTa);

        uint16_t dlPort = 8100;
        uint16_t ulPort = 8101;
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
        dlClient.SetAttribute("PacketSize", UintegerValue(1000));
        auto dlClientApps = dlClient.Install(s.remoteHost);
        dlClientApps.Start(Seconds(0.2));
        dlClientApps.Stop(Seconds(0.7));

        UdpClientHelper ulClient(s.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(500));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(2)));
        ulClient.SetAttribute("PacketSize", UintegerValue(1000));
        auto ulClientApps = ulClient.Install(s.ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.2));
        ulClientApps.Stop(Seconds(0.7));

        Simulator::Stop(Seconds(0.8));
        Simulator::Run();

        const uint64_t dlRx = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(dlRx, 0, "Integer-TA HD-FDD+SRS link must deliver DL traffic");
        NS_TEST_ASSERT_MSG_GT(ulRx, 0, "Integer-TA HD-FDD+SRS link must deliver UL traffic");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(collector.ulSrsIntervals.size(),
                                    4u,
                                    "EnableSrsInUlSlots=true must generate UL SRS transmissions");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(collector.ulHarqIntervals.size(),
                                    10u,
                                    "DL traffic with HARQ enabled must generate UL HARQ-ACK CTRL");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(collector.dlCtrlIntervals.size(),
                                    10u,
                                    "Traffic must generate UE-addressed DL CTRL (DL/UL DCI)");

        const auto audit = AuditHdFddUeIntervals(collector.GetAllRxIntervals(),
                                                 collector.GetAllTxIntervals(),
                                                 MicroSeconds(10));
        NS_TEST_ASSERT_MSG_EQ(audit.overlapCount,
                              0u,
                              "HD-FDD UE must have zero overlap across DL DATA/CTRL and "
                              "UL DATA/SRS/HARQ-ACK at integer TA");
        NS_TEST_ASSERT_MSG_EQ(audit.guardViolationCount,
                              0u,
                              "HD-FDD UE must maintain >= 10 us Rx<->Tx switching guard at "
                              "integer TA (min gap="
                                  << audit.minGap.As(Time::US) << ")");
    }

    /**
     * Verify live NTN HD-FDD at fractional ~4.50 ms TA (overlaps both floor and ceil UL slots).
     */
    void RunFractionalTaBothSlotsExcluded()
    {
        HdFddTraceCollector collector;
        HdFddSimDestroyGuard simGuard;

        // 682 km spherical orbit vs WGS84 equator yields ~674.9 km nadir distance -> ~4.50 ms
        // RTT (4.50 slots at mu=0), so DL slot n overlaps both UL slot n+4 and UL slot n+5.
        auto s = BuildFddNtnLink(682000.0, false, false, false, true);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));
        collector.Connect(gnbDev, ueDev, s.ueTa);

        const double initTaSlots = s.ueTa->GetTotalTa(Seconds(0.0)).GetSeconds() /
                                   gnbDev->GetPhy(0)->GetSlotPeriod().GetSeconds();
        const double initFrac = initTaSlots - std::floor(initTaSlots);
        NS_TEST_ASSERT_MSG_GT(initFrac,
                              0.25,
                              "Fractional-TA test geometry must have mid-slot fractional TA");
        NS_TEST_ASSERT_MSG_LT(initFrac,
                              0.75,
                              "Fractional-TA test geometry must have mid-slot fractional TA");

        uint16_t dlPort = 8200;
        uint16_t ulPort = 8201;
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

        const uint64_t dlRx = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(dlRx, 0, "Fractional-TA HD-FDD link must deliver DL traffic");
        NS_TEST_ASSERT_MSG_GT(ulRx, 0, "Fractional-TA HD-FDD link must deliver UL traffic");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(collector.dlDataIntervals.size(),
                                    10u,
                                    "Fractional-TA HD-FDD link must schedule >= 10 DL slots");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(collector.ulDataIntervals.size(),
                                    10u,
                                    "Fractional-TA HD-FDD link must schedule >= 10 UL slots");

        uint32_t floorConflicts = 0;
        uint32_t ceilConflicts = 0;
        CountTaShiftedGnbSlotConflicts(collector.dlGnbSlots,
                                       collector.ulGnbSlots,
                                       gnbDev->GetPhy(0)->GetSlotPeriod(),
                                       floorConflicts,
                                       ceilConflicts);
        NS_TEST_ASSERT_MSG_EQ(floorConflicts,
                              0u,
                              "Fractional-TA HD-FDD must exclude UL slot n + floor(T_TA/T_slot)");
        NS_TEST_ASSERT_MSG_EQ(
            ceilConflicts,
            0u,
            "Fractional-TA HD-FDD must also exclude UL slot n + ceil(T_TA/T_slot)");

        const auto audit = AuditHdFddUeIntervals(collector.GetAllRxIntervals(),
                                                 collector.GetAllTxIntervals(),
                                                 MicroSeconds(10));
        NS_TEST_ASSERT_MSG_EQ(audit.overlapCount,
                              0u,
                              "Fractional-TA HD-FDD must have zero UE wall-clock RX/TX overlap");
        NS_TEST_ASSERT_MSG_EQ(audit.guardViolationCount,
                              0u,
                              "Fractional-TA HD-FDD must enforce >= 10 us switching guard "
                              "(min gap="
                                  << audit.minGap.As(Time::US) << ")");
    }

    /**
     * Deterministic unit check: SRS reservation blocks opposite-direction DL, and DL blocks SRS.
     */
    void RunUnitSrsExclusion()
    {
        SlotAllocInfo lastDlAlloc(SfnSf{});
        SlotAllocInfo lastUlAlloc(SfnSf{});
        HdFddTestSchedSapUser dlUser(
            0,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastDlAlloc = p.m_slotAllocInfo;
            });
        HdFddTestSchedSapUser ulUser(
            1,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastUlAlloc = p.m_slotAllocInfo;
            });
        HdFddTestCschedSapUser dlCuser;
        HdFddTestCschedSapUser ulCuser;

        auto [dlSched, ulSched] =
            CreatePairedHdFddSchedulers(&dlUser, &ulUser, &dlCuser, &ulCuser, true, true);
        HdFddPairedSchedCleanupGuard guard{dlSched, ulSched};

        auto hasDci = [](const SlotAllocInfo& info,
                         DciInfoElementTdma::DciFormat fmt,
                         DciInfoElementTdma::VarTtiType type,
                         uint16_t rnti) {
            for (const auto& alloc : info.m_varTtiAllocInfo)
            {
                if (alloc.m_dci && alloc.m_dci->m_format == fmt && alloc.m_dci->m_type == type &&
                    alloc.m_dci->m_rnti == rnti)
                {
                    return true;
                }
            }
            return false;
        };

        // 1. Find the UL slot where UE 1 is allocated SRS (periodicity = 4).
        SfnSf sfn(1, 0, 0, 0);
        bool foundSrs = false;
        for (uint32_t i = 0; i < 4; ++i)
        {
            NrMacSchedSapProvider::SchedUlTriggerReqParameters ulReq{};
            ulReq.m_snfSf = sfn;
            ulReq.m_slotType = LteNrTddSlotType::UL;
            ulSched->DoSchedUlTriggerReq(ulReq);
            if (hasDci(lastUlAlloc, DciInfoElementTdma::UL, DciInfoElementTdma::SRS, 1))
            {
                foundSrs = true;
                break;
            }
            sfn.Add(1);
        }
        NS_TEST_ASSERT_MSG_EQ(foundSrs, true, "UL scheduler must allocate SRS within periodicity");

        // 2. DL data in that exact same slot must be blocked by the UL SRS reservation.
        EnqueueDlBuffer(dlSched, 1, 1000);
        NrMacSchedSapProvider::SchedDlTriggerReqParameters dlReq{};
        dlReq.m_snfSf = sfn;
        dlReq.m_slotType = LteNrTddSlotType::DL;
        dlSched->DoSchedDlTriggerReq(dlReq);
        NS_TEST_ASSERT_MSG_EQ(
            hasDci(lastDlAlloc, DciInfoElementTdma::DL, DciInfoElementTdma::DATA, 1),
            false,
            "HD-FDD DL scheduler must not schedule DL DATA in a slot reserved by UL SRS");

        // 3. Advance 3 non-SRS UL slots, reserve DL on the 4th (next SRS slot), then trigger UL:
        //    SRS must be suppressed on the DL-reserved slot.
        for (uint32_t i = 0; i < 3; ++i)
        {
            sfn.Add(1);
            NrMacSchedSapProvider::SchedUlTriggerReqParameters ulReq{};
            ulReq.m_snfSf = sfn;
            ulReq.m_slotType = LteNrTddSlotType::UL;
            ulSched->DoSchedUlTriggerReq(ulReq);
        }
        sfn.Add(1);
        EnqueueDlBuffer(dlSched, 1, 1000);
        dlReq.m_snfSf = sfn;
        dlSched->DoSchedDlTriggerReq(dlReq);
        NS_TEST_ASSERT_MSG_EQ(
            hasDci(lastDlAlloc, DciInfoElementTdma::DL, DciInfoElementTdma::DATA, 1),
            true,
            "DL DATA must be scheduled in clear slot before UL SRS check");

        NrMacSchedSapProvider::SchedUlTriggerReqParameters ulSrsConflictReq{};
        ulSrsConflictReq.m_snfSf = sfn;
        ulSrsConflictReq.m_slotType = LteNrTddSlotType::UL;
        ulSched->DoSchedUlTriggerReq(ulSrsConflictReq);
        NS_TEST_ASSERT_MSG_EQ(
            hasDci(lastUlAlloc, DciInfoElementTdma::UL, DciInfoElementTdma::SRS, 1),
            false,
            "HD-FDD UL scheduler must suppress SRS in a slot already reserved by DL DATA");
    }

    /**
     * Deterministic unit check: RACH MSG3 respects DL HD-FDD reservation and defers cleanly.
     */
    void RunUnitRachMsg3Exclusion()
    {
        SlotAllocInfo lastDlAlloc(SfnSf{});
        SlotAllocInfo lastUlAlloc(SfnSf{});
        HdFddTestSchedSapUser dlUser(
            0,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastDlAlloc = p.m_slotAllocInfo;
            });
        HdFddTestSchedSapUser ulUser(
            1,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastUlAlloc = p.m_slotAllocInfo;
            });
        HdFddTestCschedSapUser dlCuser;
        HdFddTestCschedSapUser ulCuser;

        auto [dlSched, ulSched] =
            CreatePairedHdFddSchedulers(&dlUser, &ulUser, &dlCuser, &ulCuser, false, true);
        HdFddPairedSchedCleanupGuard guard{dlSched, ulSched};

        auto hasDci = [](const SlotAllocInfo& info,
                         DciInfoElementTdma::DciFormat fmt,
                         DciInfoElementTdma::VarTtiType type,
                         uint16_t rnti) {
            for (const auto& alloc : info.m_varTtiAllocInfo)
            {
                if (alloc.m_dci && alloc.m_dci->m_format == fmt && alloc.m_dci->m_type == type &&
                    alloc.m_dci->m_rnti == rnti)
                {
                    return true;
                }
            }
            return false;
        };

        // 1. Reserve DL DATA for UE 1 in slot 50.
        SfnSf sMsg3(5, 0, 0, 0);
        EnqueueDlBuffer(dlSched, 1, 1000);
        NrMacSchedSapProvider::SchedDlTriggerReqParameters dlReq{};
        dlReq.m_snfSf = sMsg3;
        dlReq.m_slotType = LteNrTddSlotType::DL;
        dlSched->DoSchedDlTriggerReq(dlReq);
        NS_TEST_ASSERT_MSG_EQ(
            hasDci(lastDlAlloc, DciInfoElementTdma::DL, DciInfoElementTdma::DATA, 1),
            true,
            "DL DATA must be scheduled in slot 50 before RACH MSG3 conflict test");

        // 2. Submit RACH MSG3 request for UE 1 and trigger UL in conflicting slot 50.
        NrMacSchedSapProvider::SchedDlRachInfoReqParameters rachParams{};
        nr::RachListElement_s rach{};
        rach.m_rnti = 1;
        rach.m_estimatedSize = 56;
        rachParams.m_rachList.push_back(rach);
        ulSched->DoSchedDlRachInfoReq(rachParams);

        NrMacSchedSapProvider::SchedUlTriggerReqParameters ulReq{};
        ulReq.m_snfSf = sMsg3;
        ulReq.m_slotType = LteNrTddSlotType::UL;
        ulSched->DoSchedUlTriggerReq(ulReq);
        NS_TEST_ASSERT_MSG_EQ(
            hasDci(lastUlAlloc, DciInfoElementTdma::UL, DciInfoElementTdma::MSG3, 1),
            false,
            "HD-FDD UL scheduler must not allocate RACH MSG3 in a DL-reserved slot");

        // 3. Deferred MSG3 must be allocated once a subsequent slot clears the conflict + guard.
        bool deferredScheduled = false;
        SfnSf probe = sMsg3;
        for (uint32_t d = 1; d <= 6 && !deferredScheduled; ++d)
        {
            probe.Add(1);
            ulReq.m_snfSf = probe;
            ulSched->DoSchedUlTriggerReq(ulReq);
            if (hasDci(lastUlAlloc, DciInfoElementTdma::UL, DciInfoElementTdma::MSG3, 1))
            {
                deferredScheduled = true;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(deferredScheduled,
                              true,
                              "Deferred HD-FDD RACH MSG3 must be scheduled once conflict clears");

        // 4. Reverse direction: UL MSG3 allocated in slot 80 must block DL DATA in slot 80.
        SfnSf sRev(8, 0, 0, 0);
        ulSched->DoSchedDlRachInfoReq(rachParams);
        ulReq.m_snfSf = sRev;
        ulSched->DoSchedUlTriggerReq(ulReq);
        NS_TEST_ASSERT_MSG_EQ(
            hasDci(lastUlAlloc, DciInfoElementTdma::UL, DciInfoElementTdma::MSG3, 1),
            true,
            "RACH MSG3 must be allocated in clear slot 80");

        EnqueueDlBuffer(dlSched, 1, 1000);
        dlReq.m_snfSf = sRev;
        dlSched->DoSchedDlTriggerReq(dlReq);
        NS_TEST_ASSERT_MSG_EQ(
            hasDci(lastDlAlloc, DciInfoElementTdma::DL, DciInfoElementTdma::DATA, 1),
            false,
            "HD-FDD DL scheduler must not allocate DL DATA in a slot reserved by UL MSG3");
    }

    /**
     * Deterministic unit check: DL and UL HARQ retransmissions respect HD-FDD exclusions.
     */
    void RunUnitHarqRetxExclusion()
    {
        SlotAllocInfo lastDlAlloc(SfnSf{});
        SlotAllocInfo lastUlAlloc(SfnSf{});
        HdFddTestSchedSapUser dlUser(
            0,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastDlAlloc = p.m_slotAllocInfo;
            });
        HdFddTestSchedSapUser ulUser(
            1,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastUlAlloc = p.m_slotAllocInfo;
            });
        HdFddTestCschedSapUser dlCuser;
        HdFddTestCschedSapUser ulCuser;

        auto [dlSched, ulSched] =
            CreatePairedHdFddSchedulers(&dlUser, &ulUser, &dlCuser, &ulCuser, false, false);
        HdFddPairedSchedCleanupGuard guard{dlSched, ulSched};

        auto findDataDci = [](const SlotAllocInfo& info,
                              DciInfoElementTdma::DciFormat fmt,
                              uint16_t rnti) -> std::shared_ptr<DciInfoElementTdma> {
            for (const auto& alloc : info.m_varTtiAllocInfo)
            {
                if (alloc.m_dci && alloc.m_dci->m_format == fmt &&
                    alloc.m_dci->m_type == DciInfoElementTdma::DATA &&
                    alloc.m_dci->m_rnti == rnti)
                {
                    return alloc.m_dci;
                }
            }
            return nullptr;
        };

        // 1. Schedule initial DL TB at slot 20 to obtain a DL HARQ process ID.
        SfnSf sDlInit(2, 0, 0, 0);
        EnqueueDlBuffer(dlSched, 1, 500);
        NrMacSchedSapProvider::SchedDlTriggerReqParameters dlReq{};
        dlReq.m_snfSf = sDlInit;
        dlReq.m_slotType = LteNrTddSlotType::DL;
        dlSched->DoSchedDlTriggerReq(dlReq);
        auto dlInitDci = findDataDci(lastDlAlloc, DciInfoElementTdma::DL, 1);
        NS_TEST_ASSERT_MSG_NE(dlInitDci, nullptr, "Initial DL TB must be scheduled at slot 20");
        const uint8_t dlHarqId = dlInitDci->m_harqProcess;

        // 2. Reserve UL DATA for UE 1 in slot 40, then deliver DL HARQ NACK on slot 40.
        SfnSf sConflict(4, 0, 0, 0);
        ReportUlBsr(ulSched, 1, 40);
        NrMacSchedSapProvider::SchedUlTriggerReqParameters ulReq{};
        ulReq.m_snfSf = sConflict;
        ulReq.m_slotType = LteNrTddSlotType::UL;
        ulSched->DoSchedUlTriggerReq(ulReq);
        NS_TEST_ASSERT_MSG_NE(findDataDci(lastUlAlloc, DciInfoElementTdma::UL, 1),
                              nullptr,
                              "UL DATA must be scheduled at slot 40");

        DlHarqInfo dlNack{};
        dlNack.m_rnti = 1;
        dlNack.m_harqProcessId = dlHarqId;
        dlNack.m_bwpIndex = 0;
        dlNack.m_harqStatus = DlHarqInfo::NACK;
        dlNack.m_numRetx = 0;

        dlReq.m_snfSf = sConflict;
        dlReq.m_dlHarqInfoList = {dlNack};
        dlSched->DoSchedDlTriggerReq(dlReq);
        NS_TEST_ASSERT_MSG_EQ(
            findDataDci(lastDlAlloc, DciInfoElementTdma::DL, 1),
            nullptr,
            "HD-FDD DL scheduler must not schedule DL HARQ retx in a UL-reserved slot");

        // 3. Deferred DL HARQ retx must be scheduled on a later clear slot.
        bool dlRetxScheduled = false;
        SfnSf probe = sConflict;
        dlReq.m_dlHarqInfoList.clear();
        for (uint32_t d = 1; d <= 8 && !dlRetxScheduled; ++d)
        {
            probe.Add(1);
            dlReq.m_snfSf = probe;
            dlSched->DoSchedDlTriggerReq(dlReq);
            auto dci = findDataDci(lastDlAlloc, DciInfoElementTdma::DL, 1);
            if (dci && dci->m_ndi == 0)
            {
                dlRetxScheduled = true;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(dlRetxScheduled,
                              true,
                              "Deferred HD-FDD DL HARQ retx must be transmitted once slot clears");

        // 4. Schedule initial UL TB at slot 70, reserve DL at slot 90, feed UL HARQ NACK at 90.
        SfnSf sUlInit(7, 0, 0, 0);
        ReportUlBsr(ulSched, 1, 40);
        ulReq.m_snfSf = sUlInit;
        ulReq.m_ulHarqInfoList.clear();
        ulSched->DoSchedUlTriggerReq(ulReq);
        auto ulInitDci = findDataDci(lastUlAlloc, DciInfoElementTdma::UL, 1);
        NS_TEST_ASSERT_MSG_NE(ulInitDci, nullptr, "Initial UL TB must be scheduled at slot 70");
        const uint8_t ulHarqId = ulInitDci->m_harqProcess;

        SfnSf sUlConflict(9, 0, 0, 0);
        EnqueueDlBuffer(dlSched, 1, 500);
        dlReq.m_snfSf = sUlConflict;
        dlReq.m_dlHarqInfoList.clear();
        dlSched->DoSchedDlTriggerReq(dlReq);
        NS_TEST_ASSERT_MSG_NE(findDataDci(lastDlAlloc, DciInfoElementTdma::DL, 1),
                              nullptr,
                              "DL DATA must be scheduled at slot 90");

        UlHarqInfo ulNack{};
        ulNack.m_rnti = 1;
        ulNack.m_harqProcessId = ulHarqId;
        ulNack.m_bwpIndex = 1;
        ulNack.m_receptionStatus = UlHarqInfo::NotOk;
        ulNack.m_numRetx = 0;

        ulReq.m_snfSf = sUlConflict;
        ulReq.m_ulHarqInfoList = {ulNack};
        ulSched->DoSchedUlTriggerReq(ulReq);
        NS_TEST_ASSERT_MSG_EQ(
            findDataDci(lastUlAlloc, DciInfoElementTdma::UL, 1),
            nullptr,
            "HD-FDD UL scheduler must not schedule UL HARQ retx in a DL-reserved slot");

        bool ulRetxScheduled = false;
        probe = sUlConflict;
        ulReq.m_ulHarqInfoList.clear();
        for (uint32_t d = 1; d <= 8 && !ulRetxScheduled; ++d)
        {
            probe.Add(1);
            ulReq.m_snfSf = probe;
            ulSched->DoSchedUlTriggerReq(ulReq);
            auto dci = findDataDci(lastUlAlloc, DciInfoElementTdma::UL, 1);
            if (dci && dci->m_ndi == 0)
            {
                ulRetxScheduled = true;
            }
        }
        NS_TEST_ASSERT_MSG_EQ(ulRetxScheduled,
                              true,
                              "Deferred HD-FDD UL HARQ retx must be transmitted once slot clears");
    }

    /**
     * Deterministic unit check: Rx-to-Tx switching guard between full-slot DL (s) and UL (s+1).
     */
    void RunUnitRxToTxSwitchingGuard()
    {
        SlotAllocInfo lastDlAlloc(SfnSf{});
        SlotAllocInfo lastUlAlloc(SfnSf{});
        HdFddTestSchedSapUser dlUser(
            0,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastDlAlloc = p.m_slotAllocInfo;
            });
        HdFddTestSchedSapUser ulUser(
            1,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastUlAlloc = p.m_slotAllocInfo;
            });
        HdFddTestCschedSapUser dlCuser;
        HdFddTestCschedSapUser ulCuser;

        auto [dlSched, ulSched] =
            CreatePairedHdFddSchedulers(&dlUser, &ulUser, &dlCuser, &ulCuser, false, true);
        HdFddPairedSchedCleanupGuard guard{dlSched, ulSched};

        auto findDataDci = [](const SlotAllocInfo& info,
                              DciInfoElementTdma::DciFormat fmt,
                              uint16_t rnti) -> std::shared_ptr<DciInfoElementTdma> {
            for (const auto& alloc : info.m_varTtiAllocInfo)
            {
                if (alloc.m_dci && alloc.m_dci->m_format == fmt &&
                    alloc.m_dci->m_type == DciInfoElementTdma::DATA &&
                    alloc.m_dci->m_rnti == rnti)
                {
                    return alloc.m_dci;
                }
            }
            return nullptr;
        };

        // Schedule full-slot DL DATA in slot 100 (ending at symbol 13, i.e., symStart+numSym==14).
        SfnSf sDl(10, 0, 0, 0);
        EnqueueDlBuffer(dlSched, 1, 20000);
        NrMacSchedSapProvider::SchedDlTriggerReqParameters dlReq{};
        dlReq.m_snfSf = sDl;
        dlReq.m_slotType = LteNrTddSlotType::DL;
        dlSched->DoSchedDlTriggerReq(dlReq);
        auto dlDci = findDataDci(lastDlAlloc, DciInfoElementTdma::DL, 1);
        NS_TEST_ASSERT_MSG_NE(dlDci, nullptr, "Full-slot DL DATA must be scheduled in slot 100");
        NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(dlDci->m_symStart + dlDci->m_numSym),
                              14u,
                              "DL DATA must reach end of slot 100 (symbol 13)");

        // Trigger heavy UL buffer on immediately adjacent slot 101 (at TA=0, boundary gap is 0 us).
        SfnSf sUlAdj = sDl;
        sUlAdj.Add(1);
        ReportUlBsr(ulSched, 1, 55);
        NrMacSchedSapProvider::SchedUlTriggerReqParameters ulReq{};
        ulReq.m_snfSf = sUlAdj;
        ulReq.m_slotType = LteNrTddSlotType::UL;
        ulSched->DoSchedUlTriggerReq(ulReq);
        auto adjUlDci = findDataDci(lastUlAlloc, DciInfoElementTdma::UL, 1);
        if (adjUlDci)
        {
            NS_TEST_ASSERT_MSG_GT_OR_EQ(
                static_cast<uint32_t>(adjUlDci->m_symStart),
                1u,
                "UL DATA in adjacent slot s+1 after full-slot DL s must leave >= 1 guard symbol "
                "(Rx-to-Tx switching guard, TS 38.213 Sec. 11.1)");
        }
        else
        {
            // Slot-level guard deferred slot 101; verify UL schedules once clear.
            bool ulCleared = false;
            SfnSf probe = sUlAdj;
            for (uint32_t d = 1; d <= 4 && !ulCleared; ++d)
            {
                probe.Add(1);
                ulReq.m_snfSf = probe;
                ulSched->DoSchedUlTriggerReq(ulReq);
                if (findDataDci(lastUlAlloc, DciInfoElementTdma::UL, 1))
                {
                    ulCleared = true;
                }
            }
            NS_TEST_ASSERT_MSG_EQ(ulCleared,
                                  true,
                                  "UL DATA deferred by Rx-to-Tx guard must schedule on clear slot");
        }
    }

    void DoRun() override
    {
        RunUnitSrsExclusion();
        RunUnitRachMsg3Exclusion();
        RunUnitHarqRetxExclusion();
        RunUnitRxToTxSwitchingGuard();
        RunIntegerTaWithSrsAndGuard();
        RunFractionalTaBothSlotsExcluded();
    }
};

/**
 * @ingroup tests
 * @brief Configurable SCHED SAP user mock for deterministic partial HARQ disabling tests.
 */
class PartialHarqTestSchedSapUser : public NrMacSchedSapUser
{
  public:
    /**
     * Constructor.
     *
     * @param bwpId Bandwidth part index (0 for DL, 1 for UL).
     * @param numHarqProcess Number of HARQ processes supported by the MAC entity (e.g., 16 or 32).
     * @param cb Callback invoked on each SchedConfigInd.
     */
    PartialHarqTestSchedSapUser(uint16_t bwpId,
                                uint8_t numHarqProcess,
                                std::function<void(const SchedConfigIndParameters&)> cb)
        : m_bwpId(bwpId),
          m_numHarqProcess(numHarqProcess),
          m_cb(std::move(cb))
    {
    }

    void SchedConfigInd(const SchedConfigIndParameters& params) override
    {
        if (m_cb)
        {
            m_cb(params);
        }
    }

    Ptr<const SpectrumModel> GetSpectrumModel() const override
    {
        return nullptr;
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return 1;
    }

    uint8_t GetNumHarqProcess() const override
    {
        return m_numHarqProcess;
    }

    uint16_t GetBwpId() const override
    {
        return m_bwpId;
    }

    uint16_t GetCellId() const override
    {
        return 1;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    void BuildRarList(SlotAllocInfo&) override
    {
    }

  private:
    uint16_t m_bwpId{0};                                       ///< BWP index
    uint8_t m_numHarqProcess{16};                              ///< Configured HARQ process count
    std::function<void(const SchedConfigIndParameters&)> m_cb; ///< Allocation callback
};

/**
 * @ingroup tests
 * @brief RAII guard ensuring scheduler disposal and Simulator teardown before stack mocks unwind.
 */
struct PartialHarqSchedCleanupGuard
{
    Ptr<NrMacSchedulerTdmaRR>& sched; ///< Scheduler instance under test

    /**
     * Detach SAP pointers, dispose scheduler, and destroy simulator state cleanly.
     */
    ~PartialHarqSchedCleanupGuard()
    {
        if (sched)
        {
            sched->SetMacSchedSapUser(nullptr);
            sched->SetMacCschedSapUser(nullptr);
            sched->Dispose();
            sched = nullptr;
        }
        Simulator::Destroy();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.321 / TS 38.331 partial HARQ feedback disabling never emits
 *        feedback-enabled PIDs or collides with active HARQ processes in DL or UL.
 */
class NrNtnPartialHarqDisablingPidCollisionTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnPartialHarqDisablingPidCollisionTestCase()
        : TestCase("Partial HARQ feedback disabling PID isolation and collision prevention "
                   "(3GPP TS 38.321 Sec. 5.3.2, 5.4.2)")
    {
    }

  private:
    /**
     * Attach a UE with bidirectional LCIDs 0..3 to a scheduler instance.
     *
     * @param sched Target scheduler.
     * @param rnti UE RNTI.
     */
    static void AttachUe(const Ptr<NrMacSchedulerNs3>& sched, uint16_t rnti)
    {
        NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
        ueCfg.m_rnti = rnti;
        ueCfg.m_beamId = BeamId(0, 120.0);
        sched->DoCschedUeConfigReq(ueCfg);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcCfg{};
        lcCfg.m_rnti = rnti;
        lcCfg.m_reconfigureFlag = false;
        nr::LogicalChannelConfigListElement_s lc{};
        lc.m_direction = nr::LogicalChannelConfigListElement_s::Direction_e::DIR_BOTH;
        lc.m_qosBearerType = nr::LogicalChannelConfigListElement_s::QosBearerType_e::QBT_NON_GBR;
        lc.m_fiveQi = 9;
        for (uint8_t i = 0; i < 4; ++i)
        {
            lc.m_logicalChannelGroup = i;
            lc.m_logicalChannelIdentity = i;
            lcCfg.m_logicalChannelConfigList.emplace_back(lc);
        }
        sched->DoCschedLcConfigReq(lcCfg);
    }

    /**
     * Create and initialize a single TDMA RR scheduler for DL or UL HARQ tests.
     *
     * @param schedUser SCHED SAP user mock.
     * @param cschedUser CSCHED SAP user mock.
     * @param disableDlGlobal Value of DisableDlHarqFeedback attribute.
     * @param disableUlGlobal Value of DisableUlHarqFeedback attribute.
     * @param rntis List of UE RNTIs to register on the scheduler.
     * @return Configured scheduler instance.
     */
    static Ptr<NrMacSchedulerTdmaRR> CreateScheduler(PartialHarqTestSchedSapUser* schedUser,
                                                     HdFddTestCschedSapUser* cschedUser,
                                                     bool disableDlGlobal,
                                                     bool disableUlGlobal,
                                                     const std::vector<uint16_t>& rntis)
    {
        Config::Reset();
        auto sched = CreateObject<NrMacSchedulerTdmaRR>();
        sched->SetAttribute("FixedMcsDl", BooleanValue(true));
        sched->SetAttribute("StartingMcsDl", UintegerValue(10));
        sched->SetAttribute("FixedMcsUl", BooleanValue(true));
        sched->SetAttribute("StartingMcsUl", UintegerValue(10));
        sched->SetAttribute("HarqTimeoutSlots", UintegerValue(200));
        sched->SetAttribute("DisableDlHarqFeedback", BooleanValue(disableDlGlobal));
        sched->SetAttribute("DisableUlHarqFeedback", BooleanValue(disableUlGlobal));
        sched->SetAttribute("BlindHarqRetxCount", UintegerValue(0));
        sched->SetAttribute("EnableSrsInUlSlots", BooleanValue(false));
        sched->InstallDlAmc(CreateObject<NrAmc>());
        sched->InstallUlAmc(CreateObject<NrAmc>());
        sched->SetDlCtrlSyms(1);
        sched->SetUlCtrlSyms(1);
        sched->SetMacSchedSapUser(schedUser);
        sched->SetMacCschedSapUser(cschedUser);

        NrMacCschedSapProvider::CschedCellConfigReqParameters cellCfg{};
        cellCfg.m_dlBandwidth = 10;
        cellCfg.m_ulBandwidth = 10;
        sched->DoCschedCellConfigReq(cellCfg);

        for (uint16_t rnti : rntis)
        {
            AttachUe(sched, rnti);
        }
        return sched;
    }

    /**
     * Enqueue DL RLC buffer bytes for a UE.
     *
     * @param sched Target DL scheduler.
     * @param rnti UE RNTI.
     * @param bytes Pending transmission queue bytes.
     */
    static void EnqueueDlBuffer(const Ptr<NrMacSchedulerNs3>& sched, uint16_t rnti, uint32_t bytes)
    {
        NrMacSchedSapProvider::SchedDlRlcBufferReqParameters buf{};
        buf.m_rnti = rnti;
        buf.m_logicalChannelIdentity = 3;
        buf.m_rlcTransmissionQueueSize = bytes;
        sched->DoSchedDlRlcBufferReq(buf);
    }

    /**
     * Report UL BSR level on LCG 0 for a UE.
     *
     * @param sched Target UL scheduler.
     * @param rnti UE RNTI.
     * @param bsrLevel Short BSR level (0..31).
     */
    static void ReportUlBsr(const Ptr<NrMacSchedulerNs3>& sched, uint16_t rnti, uint8_t bsrLevel)
    {
        NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters bsrParams{};
        MacCeElement bsr{};
        bsr.m_rnti = rnti;
        bsr.m_macCeType = MacCeElement::BSR;
        bsr.m_macCeValue.m_bufferStatus = {bsrLevel, 0, 0, 0};
        bsrParams.m_macCeList.push_back(bsr);
        sched->DoSchedUlMacCtrlInfoReq(bsrParams);
    }

    /**
     * Find the DATA DCI for a given direction and RNTI in a SlotAllocInfo.
     *
     * @param info Slot allocation output.
     * @param isDl True for DL DATA, false for UL DATA.
     * @param rnti Target UE RNTI.
     * @return Matching DCI pointer, or nullptr if not allocated.
     */
    static std::shared_ptr<DciInfoElementTdma> FindDataDci(const SlotAllocInfo& info,
                                                           bool isDl,
                                                           uint16_t rnti)
    {
        const auto fmt = isDl ? DciInfoElementTdma::DL : DciInfoElementTdma::UL;
        for (const auto& alloc : info.m_varTtiAllocInfo)
        {
            if (alloc.m_dci && alloc.m_dci->m_format == fmt &&
                alloc.m_dci->m_type == DciInfoElementTdma::DATA && alloc.m_dci->m_rnti == rnti)
            {
                return alloc.m_dci;
            }
        }
        return nullptr;
    }

    /**
     * Trigger one DL or UL scheduling slot with fresh buffer demand for a list of UEs.
     *
     * @param sched Scheduler instance.
     * @param isDl True for DL trigger, false for UL trigger.
     * @param sfn Slot number to schedule.
     * @param rntis UEs to replenish with pending data before triggering.
     * @param dlHarqList Optional DL HARQ feedback list.
     * @param ulHarqList Optional UL HARQ feedback list.
     */
    static void TriggerSlot(const Ptr<NrMacSchedulerNs3>& sched,
                            bool isDl,
                            const SfnSf& sfn,
                            const std::vector<uint16_t>& rntis,
                            const std::vector<DlHarqInfo>& dlHarqList = {},
                            const std::vector<UlHarqInfo>& ulHarqList = {})
    {
        if (isDl)
        {
            for (uint16_t rnti : rntis)
            {
                EnqueueDlBuffer(sched, rnti, 20000);
            }
            NrMacSchedSapProvider::SchedDlTriggerReqParameters req{};
            req.m_snfSf = sfn;
            req.m_slotType = LteNrTddSlotType::DL;
            req.m_dlHarqInfoList = dlHarqList;
            sched->DoSchedDlTriggerReq(req);
        }
        else
        {
            for (uint16_t rnti : rntis)
            {
                ReportUlBsr(sched, rnti, 31);
            }
            NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
            req.m_snfSf = sfn;
            req.m_slotType = LteNrTddSlotType::UL;
            req.m_ulHarqInfoList = ulHarqList;
            sched->DoSchedUlTriggerReq(req);
        }
    }

    /**
     * Run a single-UE partial HARQ feedback disabling sweep for a given direction, HARQ count,
     * and bitmask, verifying mask adherence, zero active-PID collision, and no scheduling stall.
     *
     * @param isDl True for DL scheduler, false for UL scheduler.
     * @param numHarq Number of HARQ processes (e.g., 16 or 32).
     * @param mask Per-UE disabled HARQ bitmask.
     * @param numSlots Number of consecutive slots to schedule without HARQ feedback.
     * @param outEnabledCount Output count of feedback-enabled DCIs observed.
     * @param outDisabledCount Output count of feedback-disabled DCIs observed.
     */
    void RunSingleUePartialMask(bool isDl,
                                uint8_t numHarq,
                                uint32_t mask,
                                uint32_t numSlots,
                                uint32_t& outEnabledCount,
                                uint32_t& outDisabledCount)
    {
        outEnabledCount = 0;
        outDisabledCount = 0;
        const std::string dir = isDl ? "DL" : "UL";

        SlotAllocInfo lastAlloc(SfnSf{});
        PartialHarqTestSchedSapUser schedUser(
            isDl ? 0 : 1,
            numHarq,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastAlloc = p.m_slotAllocInfo;
            });
        HdFddTestCschedSapUser cschedUser;

        auto sched = CreateScheduler(&schedUser, &cschedUser, false, false, {1});
        PartialHarqSchedCleanupGuard guard{sched};

        if (isDl)
        {
            sched->SetUeDlHarqFeedbackDisabledMask(1, mask);
        }
        else
        {
            sched->SetUeUlHarqFeedbackDisabledMask(1, mask);
        }

        std::set<uint8_t> activeEnabledPids;
        uint32_t disabledMaskViolations = 0;
        uint32_t disabledActiveCollisions = 0;
        uint32_t enabledMaskViolations = 0;
        uint32_t enabledActiveCollisions = 0;
        uint32_t pidOutOfRange = 0;
        int firstBadDisabledPid = -1;
        int firstCollisionPid = -1;

        SfnSf sfn(1, 0, 0, 0);
        for (uint32_t slot = 0; slot < numSlots; ++slot)
        {
            TriggerSlot(sched, isDl, sfn, {1});
            auto dci = FindDataDci(lastAlloc, isDl, 1);
            NS_TEST_ASSERT_MSG_NE(dci,
                                  nullptr,
                                  dir << " partial mask 0x" << std::hex << mask << std::dec
                                      << " must not stall at slot " << slot);
            if (!dci)
            {
                return;
            }
            NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(dci->m_ndi),
                                  1u,
                                  dir << " new TB must have NDI=1 at slot " << slot);

            const uint8_t pid = dci->m_harqProcess;
            if (pid >= numHarq)
            {
                ++pidOutOfRange;
            }
            const bool bitDisabled = (pid < 32) && (((mask >> pid) & 1u) != 0u);
            if (dci->m_harqFeedbackDisabled)
            {
                if (!bitDisabled)
                {
                    ++disabledMaskViolations;
                    if (firstBadDisabledPid < 0)
                    {
                        firstBadDisabledPid = pid;
                    }
                }
                if (activeEnabledPids.count(pid) > 0)
                {
                    ++disabledActiveCollisions;
                    if (firstCollisionPid < 0)
                    {
                        firstCollisionPid = pid;
                    }
                }
                ++outDisabledCount;
            }
            else
            {
                if (bitDisabled)
                {
                    ++enabledMaskViolations;
                }
                if (activeEnabledPids.count(pid) > 0)
                {
                    ++enabledActiveCollisions;
                }
                activeEnabledPids.insert(pid);
                ++outEnabledCount;
            }
            sfn.Add(1);
        }

        NS_TEST_ASSERT_MSG_EQ(pidOutOfRange,
                              0u,
                              dir << " HARQ PID must always be < "
                                  << static_cast<uint32_t>(numHarq));
        NS_TEST_ASSERT_MSG_EQ(disabledMaskViolations,
                              0u,
                              dir << " feedback-disabled DCI emitted non-disabled PID (first="
                                  << firstBadDisabledPid << ") for mask 0x" << std::hex << mask
                                  << std::dec << " (TS 38.321)");
        NS_TEST_ASSERT_MSG_EQ(disabledActiveCollisions,
                              0u,
                              dir << " feedback-disabled DCI collided with active feedback-enabled "
                                     "HARQ PID (first="
                                  << firstCollisionPid << ") for mask 0x" << std::hex << mask
                                  << std::dec << " (TS 38.321)");
        NS_TEST_ASSERT_MSG_EQ(enabledMaskViolations,
                              0u,
                              dir << " feedback-enabled DCI used a disabled-masked PID");
        NS_TEST_ASSERT_MSG_EQ(enabledActiveCollisions,
                              0u,
                              dir << " feedback-enabled DCI reused an active HARQ PID");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(
            outDisabledCount,
            numSlots - numHarq,
            dir << " partial mask must continuously schedule feedback-disabled TBs without stall");
    }

    /**
     * STL-order-independent test: activate 4 enabled HARQ processes first, then enable a partial
     * disabled mask (both disjoint and dynamically overlapping an active PID), run continuous
     * traffic without colliding with any active PID, and verify NACK retx and ACK release.
     *
     * @param isDl True for DL scheduler, false for UL scheduler.
     * @param includeActivePidInMask If true, dynamically set mask containing an already-active PID
     *        plus one inactive PID to verify active HARQ processes are never overwritten.
     */
    void RunActiveFirstThenPartialMask(bool isDl, bool includeActivePidInMask)
    {
        const std::string dir = isDl ? "DL" : "UL";
        const uint8_t numHarq = 16;

        SlotAllocInfo lastAlloc(SfnSf{});
        PartialHarqTestSchedSapUser schedUser(
            isDl ? 0 : 1,
            numHarq,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastAlloc = p.m_slotAllocInfo;
            });
        HdFddTestCschedSapUser cschedUser;

        auto sched = CreateScheduler(&schedUser, &cschedUser, false, false, {1});
        PartialHarqSchedCleanupGuard guard{sched};

        // Phase 1: Activate 4 feedback-enabled HARQ processes with mask = 0.
        std::vector<uint8_t> initialActivePids;
        std::set<uint8_t> activeEnabledPids;
        SfnSf sfn(1, 0, 0, 0);
        for (uint32_t i = 0; i < 4; ++i)
        {
            TriggerSlot(sched, isDl, sfn, {1});
            auto dci = FindDataDci(lastAlloc, isDl, 1);
            NS_TEST_ASSERT_MSG_NE(dci, nullptr, dir << " phase 1 must schedule enabled TB");
            if (!dci)
            {
                return;
            }
            NS_TEST_ASSERT_MSG_EQ(dci->m_harqFeedbackDisabled,
                                  false,
                                  dir << " phase 1 TB must have HARQ feedback enabled");
            NS_TEST_ASSERT_MSG_EQ(activeEnabledPids.count(dci->m_harqProcess),
                                  0u,
                                  dir << " phase 1 must allocate distinct enabled PIDs");
            activeEnabledPids.insert(dci->m_harqProcess);
            initialActivePids.push_back(dci->m_harqProcess);
            sfn.Add(1);
        }

        // Choose inactive PIDs strictly outside the 4 already-active processes.
        std::vector<uint8_t> inactivePids;
        for (uint8_t p = 0; p < numHarq; ++p)
        {
            if (activeEnabledPids.count(p) == 0)
            {
                inactivePids.push_back(p);
            }
        }
        NS_TEST_ASSERT_MSG_GT_OR_EQ(inactivePids.size(), 2u, "Need >= 2 inactive HARQ PIDs");
        if (inactivePids.size() < 2)
        {
            return;
        }

        const uint8_t targetRetxPid = initialActivePids.front();
        const uint32_t mask = includeActivePidInMask
                                  ? ((1u << targetRetxPid) | (1u << inactivePids[0]))
                                  : ((1u << inactivePids[0]) | (1u << inactivePids[1]));

        if (isDl)
        {
            sched->SetUeDlHarqFeedbackDisabledMask(1, mask);
        }
        else
        {
            sched->SetUeUlHarqFeedbackDisabledMask(1, mask);
        }

        // Phase 2: Schedule 40 consecutive slots without HARQ feedback; active enabled PIDs must
        // never be overwritten by disabled-feedback transmissions.
        uint32_t disabledCount = 0;
        uint32_t disabledMaskViolations = 0;
        uint32_t disabledActiveCollisions = 0;
        uint32_t enabledMaskViolations = 0;
        uint32_t enabledActiveCollisions = 0;
        int firstBadPid = -1;
        int firstCollisionPid = -1;

        for (uint32_t slot = 0; slot < 40; ++slot)
        {
            TriggerSlot(sched, isDl, sfn, {1});
            auto dci = FindDataDci(lastAlloc, isDl, 1);
            NS_TEST_ASSERT_MSG_NE(dci,
                                  nullptr,
                                  dir << " phase 2 must schedule continuously with partial mask");
            if (!dci)
            {
                return;
            }
            NS_TEST_ASSERT_MSG_LT(static_cast<uint32_t>(dci->m_harqProcess),
                                  static_cast<uint32_t>(numHarq),
                                  dir << " phase 2 HARQ PID out of range");

            const uint8_t pid = dci->m_harqProcess;
            const bool bitDisabled = ((mask >> pid) & 1u) != 0u;
            if (dci->m_harqFeedbackDisabled)
            {
                if (!bitDisabled)
                {
                    ++disabledMaskViolations;
                    if (firstBadPid < 0)
                    {
                        firstBadPid = pid;
                    }
                }
                if (activeEnabledPids.count(pid) > 0)
                {
                    ++disabledActiveCollisions;
                    if (firstCollisionPid < 0)
                    {
                        firstCollisionPid = pid;
                    }
                }
                ++disabledCount;
            }
            else
            {
                if (bitDisabled)
                {
                    ++enabledMaskViolations;
                }
                if (activeEnabledPids.count(pid) > 0)
                {
                    ++enabledActiveCollisions;
                }
                activeEnabledPids.insert(pid);
            }
            sfn.Add(1);
        }

        NS_TEST_ASSERT_MSG_EQ(disabledMaskViolations,
                              0u,
                              dir << " phase 2 disabled DCI emitted non-disabled PID (first="
                                  << firstBadPid << ")");
        NS_TEST_ASSERT_MSG_EQ(disabledActiveCollisions,
                              0u,
                              dir << " phase 2 disabled DCI collided with active HARQ PID (first="
                                  << firstCollisionPid
                                  << ", includeActivePidInMask=" << includeActivePidInMask << ")");
        NS_TEST_ASSERT_MSG_EQ(enabledMaskViolations,
                              0u,
                              dir << " phase 2 enabled DCI used disabled-masked PID");
        NS_TEST_ASSERT_MSG_EQ(enabledActiveCollisions,
                              0u,
                              dir << " phase 2 enabled DCI collided with active PID");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(disabledCount,
                                    24u,
                                    dir << " phase 2 must schedule >= 24 feedback-disabled TBs");

        // Phase 3: Deliver NACK for targetRetxPid and confirm clean retransmission (NDI=0).
        if (isDl)
        {
            DlHarqInfo nack{};
            nack.m_rnti = 1;
            nack.m_harqProcessId = targetRetxPid;
            nack.m_bwpIndex = 0;
            nack.m_harqStatus = DlHarqInfo::NACK;
            nack.m_numRetx = 0;
            TriggerSlot(sched, true, sfn, {1}, {nack}, {});
        }
        else
        {
            UlHarqInfo nack{};
            nack.m_rnti = 1;
            nack.m_harqProcessId = targetRetxPid;
            nack.m_bwpIndex = 1;
            nack.m_receptionStatus = UlHarqInfo::NotOk;
            nack.m_numRetx = 0;
            TriggerSlot(sched, false, sfn, {1}, {}, {nack});
        }
        auto retxDci = FindDataDci(lastAlloc, isDl, 1);
        NS_TEST_ASSERT_MSG_NE(retxDci, nullptr, dir << " NACK must trigger HARQ retransmission");
        if (!retxDci)
        {
            return;
        }
        NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(retxDci->m_ndi),
                              0u,
                              dir << " HARQ retransmission must have NDI=0");
        NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(retxDci->m_harqProcess),
                              static_cast<uint32_t>(targetRetxPid),
                              dir << " HARQ retransmission must preserve active enabled PID");
        NS_TEST_ASSERT_MSG_EQ(retxDci->m_harqFeedbackDisabled,
                              false,
                              dir << " Retransmission of enabled PID must keep feedback enabled");
        sfn.Add(1);

        // Phase 4: Deliver ACK for targetRetxPid and verify clean release.
        if (isDl)
        {
            DlHarqInfo ack{};
            ack.m_rnti = 1;
            ack.m_harqProcessId = targetRetxPid;
            ack.m_bwpIndex = 0;
            ack.m_harqStatus = DlHarqInfo::ACK;
            ack.m_numRetx = 1;
            TriggerSlot(sched, true, sfn, {1}, {ack}, {});
        }
        else
        {
            UlHarqInfo ack{};
            ack.m_rnti = 1;
            ack.m_harqProcessId = targetRetxPid;
            ack.m_bwpIndex = 1;
            ack.m_receptionStatus = UlHarqInfo::Ok;
            ack.m_numRetx = 1;
            TriggerSlot(sched, false, sfn, {1}, {}, {ack});
        }
        activeEnabledPids.erase(targetRetxPid);
        auto postAckDci = FindDataDci(lastAlloc, isDl, 1);
        NS_TEST_ASSERT_MSG_NE(postAckDci, nullptr, dir << " post-ACK slot must schedule cleanly");
        if (!postAckDci)
        {
            return;
        }
        NS_TEST_ASSERT_MSG_EQ(activeEnabledPids.count(postAckDci->m_harqProcess),
                              0u,
                              dir << " post-ACK DCI must not collide with remaining active PIDs");
    }

    /**
     * Verify multi-UE per-UE partial mask isolation on the same scheduler instance.
     *
     * @param isDl True for DL scheduler, false for UL scheduler.
     */
    void RunMultiUePartialMaskIsolation(bool isDl)
    {
        const std::string dir = isDl ? "DL" : "UL";
        const uint8_t numHarq = 16;
        const std::map<uint16_t, uint32_t> masks = {
            {1, 0x000Cu}, // PIDs 2, 3 disabled
            {2, 0x0030u}, // PIDs 4, 5 disabled
            {3, 0x0000u}, // All HARQ processes feedback-enabled
        };

        SlotAllocInfo lastAlloc(SfnSf{});
        PartialHarqTestSchedSapUser schedUser(
            isDl ? 0 : 1,
            numHarq,
            [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastAlloc = p.m_slotAllocInfo;
            });
        HdFddTestCschedSapUser cschedUser;

        auto sched = CreateScheduler(&schedUser, &cschedUser, false, false, {1, 2, 3});
        PartialHarqSchedCleanupGuard guard{sched};

        for (const auto& [rnti, mask] : masks)
        {
            if (isDl)
            {
                sched->SetUeDlHarqFeedbackDisabledMask(rnti, mask);
            }
            else
            {
                sched->SetUeUlHarqFeedbackDisabledMask(rnti, mask);
            }
        }

        std::map<uint16_t, std::set<uint8_t>> activeEnabled;
        std::map<uint16_t, uint32_t> disabledCounts;
        std::map<uint16_t, uint32_t> enabledCounts;
        std::map<uint16_t, uint32_t> maskViolations;
        std::map<uint16_t, uint32_t> activeCollisions;

        SfnSf sfn(1, 0, 0, 0);
        for (uint32_t slot = 0; slot < 40; ++slot)
        {
            TriggerSlot(sched, isDl, sfn, {1, 2, 3});
            for (const auto& [rnti, mask] : masks)
            {
                auto dci = FindDataDci(lastAlloc, isDl, rnti);
                if (!dci)
                {
                    continue;
                }
                const uint8_t pid = dci->m_harqProcess;
                NS_TEST_ASSERT_MSG_LT(static_cast<uint32_t>(pid),
                                      static_cast<uint32_t>(numHarq),
                                      dir << " multi-UE HARQ PID out of range");
                const bool bitDisabled = ((mask >> pid) & 1u) != 0u;
                if (dci->m_harqFeedbackDisabled)
                {
                    if (!bitDisabled)
                    {
                        ++maskViolations[rnti];
                    }
                    if (activeEnabled[rnti].count(pid) > 0)
                    {
                        ++activeCollisions[rnti];
                    }
                    ++disabledCounts[rnti];
                }
                else
                {
                    if (bitDisabled)
                    {
                        ++maskViolations[rnti];
                    }
                    if (activeEnabled[rnti].count(pid) > 0)
                    {
                        ++activeCollisions[rnti];
                    }
                    activeEnabled[rnti].insert(pid);
                    ++enabledCounts[rnti];
                }
            }
            sfn.Add(1);
        }

        for (const auto& [rnti, mask] : masks)
        {
            (void)mask;
            NS_TEST_ASSERT_MSG_EQ(maskViolations[rnti],
                                  0u,
                                  dir << " UE " << rnti
                                      << " DCIs must strictly obey per-UE disabled mask");
            NS_TEST_ASSERT_MSG_EQ(activeCollisions[rnti],
                                  0u,
                                  dir << " UE " << rnti
                                      << " disabled DCIs must never collide with active PIDs");
        }
        NS_TEST_ASSERT_MSG_GT_OR_EQ(disabledCounts[1],
                                    24u,
                                    dir << " UE 1 partial mask must sustain disabled scheduling");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(disabledCounts[2],
                                    24u,
                                    dir << " UE 2 partial mask must sustain disabled scheduling");
        NS_TEST_ASSERT_MSG_EQ(disabledCounts[3],
                              0u,
                              dir << " UE 3 with mask=0 must never emit disabled DCIs");
        NS_TEST_ASSERT_MSG_EQ(enabledCounts[3],
                              static_cast<uint32_t>(numHarq),
                              dir << " UE 3 with mask=0 must fill all 16 enabled HARQ processes");
    }

    /**
     * Verify non-regression of global HARQ feedback disabling across 16 and 32 HARQ processes.
     *
     * @param isDl True for DL scheduler, false for UL scheduler.
     */
    void RunGlobalDisableNonRegression(bool isDl)
    {
        const std::string dir = isDl ? "DL" : "UL";

        for (uint8_t numHarq : {uint8_t{16}, uint8_t{32}})
        {
            SlotAllocInfo lastAlloc(SfnSf{});
            PartialHarqTestSchedSapUser schedUser(
                isDl ? 0 : 1,
                numHarq,
                [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                    lastAlloc = p.m_slotAllocInfo;
                });
            HdFddTestCschedSapUser cschedUser;

            auto sched = CreateScheduler(&schedUser, &cschedUser, isDl, !isDl, {1});
            PartialHarqSchedCleanupGuard guard{sched};

            std::set<uint8_t> observedPids;
            SfnSf sfn(1, 0, 0, 0);
            for (uint32_t slot = 0; slot < static_cast<uint32_t>(numHarq) * 2; ++slot)
            {
                TriggerSlot(sched, isDl, sfn, {1});
                auto dci = FindDataDci(lastAlloc, isDl, 1);
                NS_TEST_ASSERT_MSG_NE(dci, nullptr, dir << " global disable must not stall");
                if (!dci)
                {
                    return;
                }
                NS_TEST_ASSERT_MSG_EQ(dci->m_harqFeedbackDisabled,
                                      true,
                                      dir << " global disable must mark every DCI disabled");
                NS_TEST_ASSERT_MSG_LT(static_cast<uint32_t>(dci->m_harqProcess),
                                      static_cast<uint32_t>(numHarq),
                                      dir << " global disable PID out of range");
                observedPids.insert(dci->m_harqProcess);
                sfn.Add(1);
            }
            NS_TEST_ASSERT_MSG_EQ(observedPids.size(),
                                  static_cast<size_t>(numHarq),
                                  dir << " global disable should rotate across all "
                                      << static_cast<uint32_t>(numHarq) << " HARQ PIDs");
        }
    }

    /**
     * End-to-end MEO 8000 km FDD link test verifying partial DL and UL HARQ feedback disabling
     * over real gNB/UE MAC/PHY/RLC stacks with simultaneous DL and UL traffic.
     */
    void RunE2eMeoPartialHarqMask()
    {
        struct E2eAuditState
        {
            uint32_t mask{0x00F0u};
            std::set<uint8_t> inFlightEnabledDl;
            uint32_t dlEnabledDcis{0};
            uint32_t dlDisabledDcis{0};
            uint32_t ulEnabledDcis{0};
            uint32_t ulDisabledDcis{0};
            uint32_t dlHarqFbCount{0};
            uint32_t dlMaskViolations{0};
            uint32_t ulMaskViolations{0};
            uint32_t dlActiveCollisions{0};
            uint32_t disabledPidFbViolations{0};
        };

        E2eAuditState audit;
        HdFddSimDestroyGuard simGuard;

        // MEO 8000 km (~53 ms RTT > 16 slots): fills enabled HARQ processes and exercises
        // disabled HARQ processes concurrently while enabled TBs remain in flight.
        auto s = BuildFddNtnLink(8000000.0, false, false, false, false);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));

        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(0))
            ->SetUeDlHarqFeedbackDisabledMask(1, audit.mask);
        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(1))
            ->SetUeUlHarqFeedbackDisabledMask(1, audit.mask);

        gnbDev->GetPhy(0)->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](E2eAuditState* st,
                    SfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg)
                    {
                        return;
                    }
                    if (msg->GetMessageType() == NrControlMessage::DL_DCI)
                    {
                        auto dciMsg =
                            ConstCast<NrDlDciMessage>(DynamicCast<const NrDlDciMessage>(msg));
                        auto dci = dciMsg ? dciMsg->GetDciInfoElement() : nullptr;
                        if (!dci || dci->m_rnti != 1 || dci->m_type != DciInfoElementTdma::DATA)
                        {
                            return;
                        }
                        const uint8_t pid = dci->m_harqProcess;
                        const bool bitDisabled = (pid < 32) && (((st->mask >> pid) & 1u) != 0u);
                        if (dci->m_harqFeedbackDisabled)
                        {
                            ++st->dlDisabledDcis;
                            if (!bitDisabled)
                            {
                                ++st->dlMaskViolations;
                            }
                            if (st->inFlightEnabledDl.count(pid) > 0)
                            {
                                ++st->dlActiveCollisions;
                            }
                        }
                        else
                        {
                            ++st->dlEnabledDcis;
                            if (bitDisabled)
                            {
                                ++st->dlMaskViolations;
                            }
                            if (dci->m_ndi == 1)
                            {
                                st->inFlightEnabledDl.insert(pid);
                            }
                        }
                    }
                    else if (msg->GetMessageType() == NrControlMessage::UL_DCI)
                    {
                        auto dciMsg =
                            ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
                        auto dci = dciMsg ? dciMsg->GetDciInfoElement() : nullptr;
                        if (!dci || dci->m_rnti != 1 || dci->m_type != DciInfoElementTdma::DATA)
                        {
                            return;
                        }
                        const uint8_t pid = dci->m_harqProcess;
                        const bool bitDisabled = (pid < 32) && (((st->mask >> pid) & 1u) != 0u);
                        if (dci->m_harqFeedbackDisabled)
                        {
                            ++st->ulDisabledDcis;
                            if (!bitDisabled)
                            {
                                ++st->ulMaskViolations;
                            }
                        }
                        else
                        {
                            ++st->ulEnabledDcis;
                            if (bitDisabled)
                            {
                                ++st->ulMaskViolations;
                            }
                        }
                    }
                },
                &audit));

        gnbDev->GetMac(0)->TraceConnectWithoutContext(
            "DlHarqFeedback",
            MakeBoundCallback(
                +[](E2eAuditState* st, const DlHarqInfo& fb) {
                    if (fb.m_rnti != 1)
                    {
                        return;
                    }
                    ++st->dlHarqFbCount;
                    const uint8_t pid = fb.m_harqProcessId;
                    if (pid < 32 && (((st->mask >> pid) & 1u) != 0u))
                    {
                        ++st->disabledPidFbViolations;
                    }
                    if (fb.IsReceivedOk())
                    {
                        st->inFlightEnabledDl.erase(pid);
                    }
                },
                &audit));

        uint16_t dlPort = 8300;
        uint16_t ulPort = 8301;
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSink.Install(s.ueNodes.Get(0));
        auto ulSinkApps = ulSink.Install(s.remoteHost);
        dlSinkApps.Start(Seconds(0.1));
        dlSinkApps.Stop(Seconds(1.1));
        ulSinkApps.Start(Seconds(0.1));
        ulSinkApps.Stop(Seconds(1.1));

        UdpClientHelper dlClient(s.ueIpIface.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(2000));
        dlClient.SetAttribute("Interval", TimeValue(MicroSeconds(500)));
        dlClient.SetAttribute("PacketSize", UintegerValue(1000));
        auto dlClientApps = dlClient.Install(s.remoteHost);
        dlClientApps.Start(Seconds(0.4));
        dlClientApps.Stop(Seconds(0.9));

        UdpClientHelper ulClient(s.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(2000));
        ulClient.SetAttribute("Interval", TimeValue(MicroSeconds(500)));
        ulClient.SetAttribute("PacketSize", UintegerValue(1000));
        auto ulClientApps = ulClient.Install(s.ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.4));
        ulClientApps.Stop(Seconds(0.9));

        Simulator::Stop(Seconds(1.1));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(ueDev->GetRrc()->GetRnti(),
                              1u,
                              "E2E partial HARQ test UE must attach with RNTI 1");
        NS_TEST_ASSERT_MSG_GT(DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx(),
                              0u,
                              "E2E partial HARQ link must deliver DL UDP traffic");
        NS_TEST_ASSERT_MSG_GT(DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx(),
                              0u,
                              "E2E partial HARQ link must deliver UL UDP traffic");
        NS_TEST_ASSERT_MSG_GT(audit.dlEnabledDcis,
                              0u,
                              "E2E partial DL mask must schedule feedback-enabled DL DCIs");
        NS_TEST_ASSERT_MSG_GT(audit.dlDisabledDcis,
                              0u,
                              "E2E partial DL mask must schedule feedback-disabled DL DCIs");
        NS_TEST_ASSERT_MSG_GT(audit.ulEnabledDcis,
                              0u,
                              "E2E partial UL mask must schedule feedback-enabled UL DCIs");
        NS_TEST_ASSERT_MSG_GT(audit.ulDisabledDcis,
                              0u,
                              "E2E partial UL mask must schedule feedback-disabled UL DCIs");
        NS_TEST_ASSERT_MSG_GT(audit.dlHarqFbCount,
                              0u,
                              "E2E partial DL mask must still receive HARQ feedback for enabled "
                              "PIDs");
        NS_TEST_ASSERT_MSG_EQ(audit.dlMaskViolations,
                              0u,
                              "E2E DL DCIs must strictly match downlinkHARQ-FeedbackDisabled-r17 "
                              "mask");
        NS_TEST_ASSERT_MSG_EQ(audit.ulMaskViolations,
                              0u,
                              "E2E UL DCIs must strictly match uplinkHARQ-Mode-r17 mask");
        NS_TEST_ASSERT_MSG_EQ(audit.dlActiveCollisions,
                              0u,
                              "E2E feedback-disabled DL DCIs must never collide with in-flight "
                              "enabled HARQ PIDs");
        NS_TEST_ASSERT_MSG_EQ(audit.disabledPidFbViolations,
                              0u,
                              "UE must never send DL HARQ feedback for disabled HARQ PIDs");
    }

    void DoRun() override
    {
        for (bool isDl : {true, false})
        {
            const std::string dir = isDl ? "DL" : "UL";

            // 1. Complementary 16-HARQ partial masks guarantee active enabled PIDs regardless of
            //    unordered_map iteration order.
            uint32_t enLower = 0;
            uint32_t disLower = 0;
            uint32_t enUpper = 0;
            uint32_t disUpper = 0;
            RunSingleUePartialMask(isDl, 16, 0x00FFu, 48, enLower, disLower);
            RunSingleUePartialMask(isDl, 16, 0xFF00u, 48, enUpper, disUpper);
            NS_TEST_ASSERT_MSG_GT(enLower + enUpper,
                                  0u,
                                  dir << " complementary 16-HARQ masks must exercise enabled PIDs");

            // 2. Sparse and single-bit 16-HARQ partial masks.
            uint32_t enTmp = 0;
            uint32_t disTmp = 0;
            RunSingleUePartialMask(isDl, 16, (1u << 3) | (1u << 11), 48, enTmp, disTmp);
            RunSingleUePartialMask(isDl, 16, (1u << 5), 48, enTmp, disTmp);

            // 3. Out-of-range high bits above nHarq-1 must be ignored safely.
            RunSingleUePartialMask(isDl, 16, 0xFFFF0008u, 40, enTmp, disTmp);

            // 4. Rel-17 NTN 32-HARQ partial masks including bit 31 (0x80000000).
            uint32_t en32Low = 0;
            uint32_t dis32Low = 0;
            uint32_t en32High = 0;
            uint32_t dis32High = 0;
            RunSingleUePartialMask(isDl, 32, 0x0000FFFFu, 64, en32Low, dis32Low);
            RunSingleUePartialMask(isDl, 32, 0xFFFF0000u, 64, en32High, dis32High);
            NS_TEST_ASSERT_MSG_GT(en32Low + en32High,
                                  0u,
                                  dir << " complementary 32-HARQ masks must exercise enabled PIDs");
            RunSingleUePartialMask(isDl, 32, (1u << 17) | (1u << 31), 64, enTmp, disTmp);

            // 5. Active-first partial mask (disjoint and dynamic-overlap) + NACK retx + ACK.
            RunActiveFirstThenPartialMask(isDl, false);
            RunActiveFirstThenPartialMask(isDl, true);

            // 6. Multi-UE per-UE partial mask isolation.
            RunMultiUePartialMaskIsolation(isDl);

            // 7. Global disable non-regression (16 and 32 HARQ processes).
            RunGlobalDisableNonRegression(isDl);
        }

        // 8. End-to-end MEO 8000 km FDD partial DL & UL HARQ mask check.
        RunE2eMeoPartialHarqMask();
    }
};

/**
 * @ingroup tests
 * @brief SCHED SAP user mock extending PartialHarqTestSchedSapUser with configurable UE TA and
 *        DL K1 delay for HD-FDD partial HARQ feedback disabling consistency tests.
 */
class PartialHarqHdFddSchedSapUser : public PartialHarqTestSchedSapUser
{
  public:
    /**
     * Constructor.
     *
     * @param bwpId Bandwidth part index (0 for DL, 1 for UL).
     * @param numHarqProcess Number of configured HARQ processes.
     * @param ueTa UE timing advance reported to the HD-FDD scheduler.
     * @param dlK1Delay PDSCH-to-HARQ-ACK K1 delay in slots.
     * @param cb Callback invoked on each SchedConfigInd.
     */
    PartialHarqHdFddSchedSapUser(uint16_t bwpId,
                                 uint8_t numHarqProcess,
                                 Time ueTa,
                                 uint32_t dlK1Delay,
                                 std::function<void(const SchedConfigIndParameters&)> cb)
        : PartialHarqTestSchedSapUser(bwpId, numHarqProcess, std::move(cb)),
          m_ueTa(ueTa),
          m_dlK1Delay(dlK1Delay)
    {
    }

    Time GetUeTimingAdvance([[maybe_unused]] uint16_t rnti) const override
    {
        return m_ueTa;
    }

    uint32_t GetDlK1Delay([[maybe_unused]] const SfnSf& dlSfn) const override
    {
        return m_dlK1Delay;
    }

  private:
    Time m_ueTa{Time(0)};    ///< Mock UE timing advance
    uint32_t m_dlK1Delay{0}; ///< Mock DL K1 delay in slots
};

/**
 * @ingroup tests
 * @brief Verify Rel-17 partial HARQ feedback disabling (3GPP TS 38.331
 *        downlinkHARQ-FeedbackDisabled-r17, uplinkHARQ-Mode-r17; TS 38.321 Sec. 5.3.2, 5.4.2.1)
 *        never starves feedback-enabled HARQ processes due to FirstAvailableId() hash order.
 */
class NrNtnPartialHarqFeedbackEnabledStarvationTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnPartialHarqFeedbackEnabledStarvationTestCase()
        : TestCase("Rel-17 partial HARQ feedback disabling zero starvation of enabled HARQ "
                   "processes (3GPP TS 38.331, TS 38.321 Sec. 5.3.2, 5.4.2.1)")
    {
    }

  private:
    /**
     * Specification entry for one partial HARQ disabled-mask starvation sweep.
     */
    struct MaskSweepCase
    {
        const char* label; ///< Descriptive label for diagnostics
        uint8_t numHarq;   ///< Configured HARQ process count (16 or 32)
        uint32_t mask;     ///< Per-UE disabled HARQ bitmask
        uint32_t numSlots; ///< Number of consecutive scheduling slots
    };

    /**
     * Attach a UE with bidirectional LCIDs 0..3 (LCID 1 = SRB1 on LCG 1, LCID 3 = DRB on LCG 3).
     *
     * @param sched Target scheduler.
     * @param rnti UE RNTI.
     */
    static void AttachUe(const Ptr<NrMacSchedulerNs3>& sched, uint16_t rnti)
    {
        NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
        ueCfg.m_rnti = rnti;
        ueCfg.m_beamId = BeamId(0, 120.0);
        sched->DoCschedUeConfigReq(ueCfg);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcCfg{};
        lcCfg.m_rnti = rnti;
        lcCfg.m_reconfigureFlag = false;
        nr::LogicalChannelConfigListElement_s lc{};
        lc.m_direction = nr::LogicalChannelConfigListElement_s::Direction_e::DIR_BOTH;
        lc.m_qosBearerType = nr::LogicalChannelConfigListElement_s::QosBearerType_e::QBT_NON_GBR;
        lc.m_fiveQi = 9;
        for (uint8_t i = 0; i < 4; ++i)
        {
            lc.m_logicalChannelGroup = i;
            lc.m_logicalChannelIdentity = i;
            lcCfg.m_logicalChannelConfigList.emplace_back(lc);
        }
        sched->DoCschedLcConfigReq(lcCfg);
    }

    /**
     * Create and initialize a TDMA RR scheduler for partial HARQ starvation tests.
     *
     * @param schedUser SCHED SAP user mock.
     * @param cschedUser CSCHED SAP user mock.
     * @param blindRetxCount Value of BlindHarqRetxCount attribute.
     * @param hdFdd Enable AllUesHalfDuplexFdd if true.
     * @param hdFddMap Optional shared HD-FDD reservation map.
     * @return Configured scheduler instance with RNTI 1 attached.
     */
    static Ptr<NrMacSchedulerTdmaRR> CreateScheduler(
        NrMacSchedSapUser* schedUser,
        HdFddTestCschedSapUser* cschedUser,
        uint8_t blindRetxCount = 0,
        bool hdFdd = false,
        std::shared_ptr<NrMacSchedulerNs3::HdFddSlotMap> hdFddMap = nullptr)
    {
        Config::Reset();
        auto sched = CreateObject<NrMacSchedulerTdmaRR>();
        sched->SetAttribute("FixedMcsDl", BooleanValue(true));
        sched->SetAttribute("StartingMcsDl", UintegerValue(10));
        sched->SetAttribute("FixedMcsUl", BooleanValue(true));
        sched->SetAttribute("StartingMcsUl", UintegerValue(10));
        sched->SetAttribute("HarqTimeoutSlots", UintegerValue(200));
        sched->SetAttribute("DisableDlHarqFeedback", BooleanValue(false));
        sched->SetAttribute("DisableUlHarqFeedback", BooleanValue(false));
        sched->SetAttribute("BlindHarqRetxCount", UintegerValue(blindRetxCount));
        sched->SetAttribute("EnableSrsInUlSlots", BooleanValue(false));
        sched->SetAttribute("AllUesHalfDuplexFdd", BooleanValue(hdFdd));
        sched->InstallDlAmc(CreateObject<NrAmc>());
        sched->InstallUlAmc(CreateObject<NrAmc>());
        sched->SetDlCtrlSyms(1);
        sched->SetUlCtrlSyms(1);
        if (hdFddMap)
        {
            sched->SetHdFddSlotReservationMap(std::move(hdFddMap));
        }
        sched->SetMacSchedSapUser(schedUser);
        sched->SetMacCschedSapUser(cschedUser);

        NrMacCschedSapProvider::CschedCellConfigReqParameters cellCfg{};
        cellCfg.m_dlBandwidth = 10;
        cellCfg.m_ulBandwidth = 10;
        sched->DoCschedCellConfigReq(cellCfg);

        AttachUe(sched, 1);
        return sched;
    }

    /**
     * Enqueue DL RLC buffer bytes on a specific LCID for RNTI 1.
     *
     * @param sched Target DL scheduler.
     * @param lcId Logical channel identity (e.g., 1 for SRB1, 3 for DRB).
     * @param bytes Pending transmission queue bytes.
     */
    static void EnqueueDlBuffer(const Ptr<NrMacSchedulerNs3>& sched, uint8_t lcId, uint32_t bytes)
    {
        NrMacSchedSapProvider::SchedDlRlcBufferReqParameters buf{};
        buf.m_rnti = 1;
        buf.m_logicalChannelIdentity = lcId;
        buf.m_rlcTransmissionQueueSize = bytes;
        sched->DoSchedDlRlcBufferReq(buf);
    }

    /**
     * Report UL short BSR level on a specific LCG for RNTI 1.
     *
     * @param sched Target UL scheduler.
     * @param lcg Logical channel group (0..3).
     * @param bsrLevel Short BSR level (0..31).
     */
    static void ReportUlBsr(const Ptr<NrMacSchedulerNs3>& sched, uint8_t lcg, uint8_t bsrLevel)
    {
        NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters bsrParams{};
        MacCeElement bsr{};
        bsr.m_rnti = 1;
        bsr.m_macCeType = MacCeElement::BSR;
        bsr.m_macCeValue.m_bufferStatus = {0, 0, 0, 0};
        bsr.m_macCeValue.m_bufferStatus.at(lcg) = bsrLevel;
        bsrParams.m_macCeList.push_back(bsr);
        sched->DoSchedUlMacCtrlInfoReq(bsrParams);
    }

    /**
     * Find the VarTtiAllocInfo entry carrying DATA DCI for RNTI 1 in the given direction.
     *
     * @param info Slot allocation output.
     * @param isDl True for DL DATA, false for UL DATA.
     * @return Pointer to matching VarTtiAllocInfo, or nullptr if absent.
     */
    static const VarTtiAllocInfo* FindDataVarTti(const SlotAllocInfo& info, bool isDl)
    {
        const auto fmt = isDl ? DciInfoElementTdma::DL : DciInfoElementTdma::UL;
        for (const auto& alloc : info.m_varTtiAllocInfo)
        {
            if (alloc.m_dci && alloc.m_dci->m_format == fmt &&
                alloc.m_dci->m_type == DciInfoElementTdma::DATA && alloc.m_dci->m_rnti == 1)
            {
                return &alloc;
            }
        }
        return nullptr;
    }

    /**
     * Trigger one DL or UL scheduling slot with optional buffer replenishment and HARQ feedback.
     *
     * @param sched Scheduler instance.
     * @param isDl True for DL trigger, false for UL trigger.
     * @param sfn Slot number to schedule.
     * @param replenishData If true, replenish DRB (LCID 3 / LCG 0) buffer before triggering.
     * @param dlHarqList Optional DL HARQ feedback list.
     * @param ulHarqList Optional UL HARQ feedback list.
     */
    static void TriggerSlot(const Ptr<NrMacSchedulerNs3>& sched,
                            bool isDl,
                            const SfnSf& sfn,
                            bool replenishData,
                            const std::vector<DlHarqInfo>& dlHarqList = {},
                            const std::vector<UlHarqInfo>& ulHarqList = {})
    {
        if (isDl)
        {
            if (replenishData)
            {
                EnqueueDlBuffer(sched, 3, 20000);
            }
            NrMacSchedSapProvider::SchedDlTriggerReqParameters req{};
            req.m_snfSf = sfn;
            req.m_slotType = LteNrTddSlotType::DL;
            req.m_dlHarqInfoList = dlHarqList;
            sched->DoSchedDlTriggerReq(req);
        }
        else
        {
            if (replenishData)
            {
                ReportUlBsr(sched, 0, 31);
            }
            NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
            req.m_snfSf = sfn;
            req.m_slotType = LteNrTddSlotType::UL;
            req.m_ulHarqInfoList = ulHarqList;
            sched->DoSchedUlTriggerReq(req);
        }
    }

    /**
     * Build a DL or UL HARQ feedback entry for RNTI 1.
     *
     * @param pid HARQ process ID.
     * @param isAck True for ACK/Ok, false for NACK/NotOk.
     * @param numRetx Retransmission counter.
     * @return Populated DlHarqInfo.
     */
    static DlHarqInfo MakeDlFb(uint8_t pid, bool isAck, uint8_t numRetx = 0)
    {
        DlHarqInfo fb{};
        fb.m_rnti = 1;
        fb.m_harqProcessId = pid;
        fb.m_bwpIndex = 0;
        fb.m_harqStatus = isAck ? DlHarqInfo::ACK : DlHarqInfo::NACK;
        fb.m_numRetx = numRetx;
        return fb;
    }

    /**
     * Build a UL HARQ feedback entry for RNTI 1.
     *
     * @param pid HARQ process ID.
     * @param isAck True for Ok, false for NotOk.
     * @param numRetx Retransmission counter.
     * @return Populated UlHarqInfo.
     */
    static UlHarqInfo MakeUlFb(uint8_t pid, bool isAck, uint8_t numRetx = 0)
    {
        UlHarqInfo fb{};
        fb.m_rnti = 1;
        fb.m_harqProcessId = pid;
        fb.m_bwpIndex = 1;
        fb.m_receptionStatus = isAck ? UlHarqInfo::Ok : UlHarqInfo::NotOk;
        fb.m_numRetx = numRetx;
        return fb;
    }

    /**
     * Compute the exact sets of expected feedback-enabled and feedback-disabled HARQ PIDs in
     * [0, numHarq) for a given per-UE disabled bitmask.
     *
     * @param numHarq Configured HARQ process count.
     * @param mask Per-UE disabled HARQ bitmask.
     * @param outEnabled Output set of feedback-enabled PIDs.
     * @param outDisabled Output set of feedback-disabled PIDs.
     */
    static void PartitionMaskPids(uint8_t numHarq,
                                  uint32_t mask,
                                  std::set<uint8_t>& outEnabled,
                                  std::set<uint8_t>& outDisabled)
    {
        outEnabled.clear();
        outDisabled.clear();
        for (uint8_t p = 0; p < numHarq; ++p)
        {
            if ((p < 32) && (((mask >> p) & 1u) != 0u))
            {
                outDisabled.insert(p);
            }
            else
            {
                outEnabled.insert(p);
            }
        }
    }

    /**
     * Sub-test 1: Verify zero starvation across high-half, low-half, mid-range, single-bit,
     * sparse, alternating, and out-of-range-high-bit partial masks for both 32-HARQ and 16-HARQ
     * in DL and UL (BlindHarqRetxCount == 0).
     *
     * @param isDl True for DL scheduler, false for UL scheduler.
     */
    void RunZeroStarvationMaskSweep(bool isDl)
    {
        const std::string dir = isDl ? "DL" : "UL";
        const std::vector<MaskSweepCase> cases = {
            {"32-HARQ high-half 0xFFFF0000 (PIDs 0..15 enabled, 16..31 disabled)",
             32,
             0xFFFF0000u,
             64},
            {"32-HARQ low-half 0x0000FFFF (PIDs 0..15 disabled, 16..31 enabled)",
             32,
             0x0000FFFFu,
             64},
            {"32-HARQ upper-mid 0x00FF0000 (PIDs 16..23 disabled)", 32, 0x00FF0000u, 64},
            {"32-HARQ lower-mid 0x0000FF00 (PIDs 8..15 disabled)", 32, 0x0000FF00u, 64},
            {"32-HARQ single top bit (1<<31)", 32, (1u << 31), 64},
            {"32-HARQ single bottom bit (1<<0)", 32, 1u, 64},
            {"32-HARQ sparse (1<<17)|(1<<31)", 32, (1u << 17) | (1u << 31), 64},
            {"32-HARQ alternating odd disabled 0xAAAAAAAA", 32, 0xAAAAAAAAu, 64},
            {"32-HARQ alternating even disabled 0x55555555", 32, 0x55555555u, 64},
            {"16-HARQ high-half 0xFF00 (PIDs 0..7 enabled, 8..15 disabled)", 16, 0xFF00u, 48},
            {"16-HARQ low-half 0x00FF (PIDs 0..7 disabled, 8..15 enabled)", 16, 0x00FFu, 48},
            {"16-HARQ mid-range 0x00F0 (PIDs 4..7 disabled)", 16, 0x00F0u, 48},
            {"16-HARQ sparse (1<<3)|(1<<11)", 16, (1u << 3) | (1u << 11), 48},
            {"16-HARQ out-of-range upper bits + bit 3 (0xFFFF0008)", 16, 0xFFFF0008u, 48},
        };

        for (const auto& tc : cases)
        {
            std::set<uint8_t> expectedEnabled;
            std::set<uint8_t> expectedDisabled;
            PartitionMaskPids(tc.numHarq, tc.mask, expectedEnabled, expectedDisabled);
            const uint32_t numEnabled = static_cast<uint32_t>(expectedEnabled.size());

            SlotAllocInfo lastAlloc(SfnSf{});
            PartialHarqTestSchedSapUser schedUser(
                isDl ? 0 : 1,
                tc.numHarq,
                [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                    lastAlloc = p.m_slotAllocInfo;
                });
            HdFddTestCschedSapUser cschedUser;
            auto sched = CreateScheduler(&schedUser, &cschedUser, 0, false);
            PartialHarqSchedCleanupGuard guard{sched};

            if (isDl)
            {
                sched->SetUeDlHarqFeedbackDisabledMask(1, tc.mask);
            }
            else
            {
                sched->SetUeUlHarqFeedbackDisabledMask(1, tc.mask);
            }

            std::set<uint8_t> activeEnabledPids;
            std::set<uint8_t> observedDisabledPids;
            uint32_t enabledCount = 0;
            uint32_t disabledCount = 0;
            uint32_t prematureDisabledSlots = 0;
            uint32_t maskViolations = 0;
            uint32_t activeCollisions = 0;
            uint32_t pidOutOfRange = 0;

            SfnSf sfn(1, 0, 0, 0);
            for (uint32_t slot = 0; slot < tc.numSlots; ++slot)
            {
                TriggerSlot(sched, isDl, sfn, true);
                const VarTtiAllocInfo* alloc = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(alloc,
                                      nullptr,
                                      dir << " [" << tc.label << "] stalled at slot " << slot);
                if (!alloc)
                {
                    return;
                }
                const auto& dci = alloc->m_dci;
                NS_TEST_ASSERT_MSG_EQ(static_cast<uint32_t>(dci->m_ndi),
                                      1u,
                                      dir << " [" << tc.label << "] new TB must have NDI=1");

                const uint8_t pid = dci->m_harqProcess;
                if (pid >= tc.numHarq)
                {
                    ++pidOutOfRange;
                }
                const bool bitDisabled = (pid < 32) && (((tc.mask >> pid) & 1u) != 0u);
                if (dci->m_harqFeedbackDisabled)
                {
                    if (slot < numEnabled)
                    {
                        ++prematureDisabledSlots;
                    }
                    if (!bitDisabled)
                    {
                        ++maskViolations;
                    }
                    if (activeEnabledPids.count(pid) > 0)
                    {
                        ++activeCollisions;
                    }
                    observedDisabledPids.insert(pid);
                    ++disabledCount;
                }
                else
                {
                    if (bitDisabled)
                    {
                        ++maskViolations;
                    }
                    if (activeEnabledPids.count(pid) > 0)
                    {
                        ++activeCollisions;
                    }
                    activeEnabledPids.insert(pid);
                    ++enabledCount;
                }
                sfn.Add(1);
            }

            NS_TEST_EXPECT_MSG_EQ(pidOutOfRange,
                                  0u,
                                  dir << " [" << tc.label << "] HARQ PID out of range");
            NS_TEST_EXPECT_MSG_EQ(maskViolations,
                                  0u,
                                  dir << " [" << tc.label
                                      << "] DCI harqFeedbackDisabled must match UE mask");
            NS_TEST_EXPECT_MSG_EQ(activeCollisions,
                                  0u,
                                  dir << " [" << tc.label
                                      << "] DCI must never collide with an active enabled PID");
            NS_TEST_EXPECT_MSG_EQ(
                prematureDisabledSlots,
                0u,
                dir << " [" << tc.label
                    << "] must allocate all idle feedback-enabled HARQ processes before falling "
                       "back to disabled PIDs");
            NS_TEST_EXPECT_MSG_EQ(enabledCount,
                                  numEnabled,
                                  dir << " [" << tc.label
                                      << "] starved feedback-enabled HARQ processes (expected all "
                                      << numEnabled << " enabled PIDs to be allocated)");
            NS_TEST_EXPECT_MSG_EQ(
                activeEnabledPids.size(),
                expectedEnabled.size(),
                dir << " [" << tc.label
                    << "] every single feedback-enabled HARQ PID must be allocated");
            NS_TEST_EXPECT_MSG_EQ(
                (activeEnabledPids == expectedEnabled),
                true,
                dir << " [" << tc.label
                    << "] allocated enabled PID set must exactly match unmasked PIDs");
            NS_TEST_EXPECT_MSG_EQ(
                disabledCount,
                tc.numSlots - numEnabled,
                dir << " [" << tc.label
                    << "] remaining slots after enabled saturation must use disabled PIDs");
            NS_TEST_EXPECT_MSG_EQ(
                (observedDisabledPids == expectedDisabled),
                true,
                dir << " [" << tc.label
                    << "] disabled overflow must rotate across all masked-disabled PIDs");
        }
    }

    /**
     * Sub-test 2: Verify SRB1 RRC signaling (LCID 1) receives HARQ feedback protection on an idle
     * UE under partial masks, and verify that ACKing enabled PIDs after disabled-mode overflow
     * immediately reclaims those exact freed enabled PIDs.
     *
     * @param isDl True for DL scheduler, false for UL scheduler.
     */
    void RunSrb1AndPostAckEnabledReclaim(bool isDl)
    {
        const std::string dir = isDl ? "DL" : "UL";
        const std::vector<uint32_t> masks = {0xFFFF0000u, 0x0000FFFFu, 0x00FF0000u};
        const uint8_t numHarq = 32;

        for (uint32_t mask : masks)
        {
            std::set<uint8_t> expectedEnabled;
            std::set<uint8_t> expectedDisabled;
            PartitionMaskPids(numHarq, mask, expectedEnabled, expectedDisabled);
            const uint32_t numEnabled = static_cast<uint32_t>(expectedEnabled.size());

            // Part A: SRB1 (LCID 1 / LCG 1) on an idle UE must receive a feedback-enabled HARQ
            // process and survive NACK retransmission + ACK release.
            {
                SlotAllocInfo lastAlloc(SfnSf{});
                PartialHarqTestSchedSapUser schedUser(
                    isDl ? 0 : 1,
                    numHarq,
                    [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                        lastAlloc = p.m_slotAllocInfo;
                    });
                HdFddTestCschedSapUser cschedUser;
                auto sched = CreateScheduler(&schedUser, &cschedUser, 0, false);
                PartialHarqSchedCleanupGuard guard{sched};

                if (isDl)
                {
                    sched->SetUeDlHarqFeedbackDisabledMask(1, mask);
                    EnqueueDlBuffer(sched, 1, 64);
                }
                else
                {
                    sched->SetUeUlHarqFeedbackDisabledMask(1, mask);
                    ReportUlBsr(sched, 1, 10);
                }

                SfnSf sfn(1, 0, 0, 0);
                TriggerSlot(sched, isDl, sfn, false);
                const VarTtiAllocInfo* alloc = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(alloc,
                                      nullptr,
                                      dir << " SRB1 mask 0x" << std::hex << mask << std::dec
                                          << " must schedule SRB1 TB");
                if (!alloc)
                {
                    return;
                }
                const auto& dci = alloc->m_dci;
                if (isDl)
                {
                    bool hasSrb1 = false;
                    for (const auto& pdu : alloc->m_rlcPduInfo)
                    {
                        if (pdu.m_lcid == 1)
                        {
                            hasSrb1 = true;
                            break;
                        }
                    }
                    NS_TEST_EXPECT_MSG_EQ(hasSrb1,
                                          true,
                                          "DL SRB1 test allocation must carry LCID 1");
                }
                NS_TEST_EXPECT_MSG_EQ(
                    dci->m_harqFeedbackDisabled,
                    false,
                    dir << " SRB1 RRC signaling must use a feedback-enabled HARQ process for "
                           "mask 0x"
                        << std::hex << mask << std::dec);
                const uint8_t srbPid = dci->m_harqProcess;
                NS_TEST_EXPECT_MSG_EQ(expectedEnabled.count(srbPid),
                                      1u,
                                      dir << " SRB1 PID must be feedback-enabled in mask");
                sfn.Add(1);

                if (!dci->m_harqFeedbackDisabled)
                {
                    // Deliver NACK -> must retransmit SRB1 on the exact same feedback-enabled PID.
                    if (isDl)
                    {
                        TriggerSlot(sched, true, sfn, false, {MakeDlFb(srbPid, false, 0)}, {});
                    }
                    else
                    {
                        TriggerSlot(sched, false, sfn, false, {}, {MakeUlFb(srbPid, false, 0)});
                    }
                    const VarTtiAllocInfo* retxAlloc = FindDataVarTti(lastAlloc, isDl);
                    NS_TEST_ASSERT_MSG_NE(retxAlloc,
                                          nullptr,
                                          dir << " SRB1 NACK must trigger HARQ retransmission");
                    if (!retxAlloc)
                    {
                        return;
                    }
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(retxAlloc->m_dci->m_ndi),
                                          0u,
                                          dir << " SRB1 retransmission must have NDI=0");
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(retxAlloc->m_dci->m_harqProcess),
                                          static_cast<uint32_t>(srbPid),
                                          dir << " SRB1 retransmission must preserve enabled PID");
                    NS_TEST_EXPECT_MSG_EQ(retxAlloc->m_dci->m_harqFeedbackDisabled,
                                          false,
                                          dir << " SRB1 retransmission must keep feedback enabled");
                    sfn.Add(1);

                    // Deliver ACK -> clean release.
                    if (isDl)
                    {
                        TriggerSlot(sched, true, sfn, false, {MakeDlFb(srbPid, true, 1)}, {});
                    }
                    else
                    {
                        TriggerSlot(sched, false, sfn, false, {}, {MakeUlFb(srbPid, true, 1)});
                    }
                }
            }

            // Part B: Saturate all enabled PIDs, overflow into disabled PIDs, then ACK 1 enabled
            // PID and later 2 enabled PIDs simultaneously; verify immediate reclamation.
            {
                SlotAllocInfo lastAlloc(SfnSf{});
                PartialHarqTestSchedSapUser schedUser(
                    isDl ? 0 : 1,
                    numHarq,
                    [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                        lastAlloc = p.m_slotAllocInfo;
                    });
                HdFddTestCschedSapUser cschedUser;
                auto sched = CreateScheduler(&schedUser, &cschedUser, 0, false);
                PartialHarqSchedCleanupGuard guard{sched};

                if (isDl)
                {
                    sched->SetUeDlHarqFeedbackDisabledMask(1, mask);
                }
                else
                {
                    sched->SetUeUlHarqFeedbackDisabledMask(1, mask);
                }

                std::vector<uint8_t> allocatedEnabled;
                uint32_t prematureDisabled = 0;
                SfnSf sfn(1, 0, 0, 0);
                for (uint32_t slot = 0; slot < numEnabled; ++slot)
                {
                    TriggerSlot(sched, isDl, sfn, true);
                    const VarTtiAllocInfo* alloc = FindDataVarTti(lastAlloc, isDl);
                    NS_TEST_ASSERT_MSG_NE(alloc, nullptr, dir << " saturation phase stalled");
                    if (!alloc)
                    {
                        return;
                    }
                    if (alloc->m_dci->m_harqFeedbackDisabled)
                    {
                        ++prematureDisabled;
                    }
                    else
                    {
                        allocatedEnabled.push_back(alloc->m_dci->m_harqProcess);
                    }
                    sfn.Add(1);
                }
                NS_TEST_EXPECT_MSG_EQ(
                    prematureDisabled,
                    0u,
                    dir << " mask 0x" << std::hex << mask << std::dec
                        << " must allocate all enabled PIDs before overflow (post-ACK reclaim)");
                if (allocatedEnabled.size() != numEnabled)
                {
                    continue;
                }

                // Overflow into 8 feedback-disabled slots while all enabled PIDs remain in flight.
                for (uint32_t slot = 0; slot < 8; ++slot)
                {
                    TriggerSlot(sched, isDl, sfn, true);
                    const VarTtiAllocInfo* alloc = FindDataVarTti(lastAlloc, isDl);
                    NS_TEST_ASSERT_MSG_NE(alloc, nullptr, dir << " overflow phase stalled");
                    if (!alloc)
                    {
                        return;
                    }
                    NS_TEST_EXPECT_MSG_EQ(alloc->m_dci->m_harqFeedbackDisabled,
                                          true,
                                          dir << " overflow slot must use feedback-disabled PID");
                    NS_TEST_EXPECT_MSG_EQ(expectedDisabled.count(alloc->m_dci->m_harqProcess),
                                          1u,
                                          dir << " overflow PID must be disabled in mask");
                    sfn.Add(1);
                }

                // ACK a single enabled PID -> must be immediately reclaimed on the same trigger.
                const uint8_t singleAckPid = allocatedEnabled.at(allocatedEnabled.size() / 2);
                if (isDl)
                {
                    TriggerSlot(sched, true, sfn, true, {MakeDlFb(singleAckPid, true, 0)}, {});
                }
                else
                {
                    TriggerSlot(sched, false, sfn, true, {}, {MakeUlFb(singleAckPid, true, 0)});
                }
                const VarTtiAllocInfo* reclaim1 = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(reclaim1, nullptr, dir << " post-ACK slot must schedule");
                if (!reclaim1)
                {
                    return;
                }
                NS_TEST_EXPECT_MSG_EQ(reclaim1->m_dci->m_harqFeedbackDisabled,
                                      false,
                                      dir << " freed enabled PID must be reclaimed after ACK");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(reclaim1->m_dci->m_harqProcess),
                                      static_cast<uint32_t>(singleAckPid),
                                      dir << " sole freed enabled PID must be selected");
                sfn.Add(1);

                // All enabled PIDs are active again -> next slot must return to disabled overflow.
                TriggerSlot(sched, isDl, sfn, true);
                const VarTtiAllocInfo* reOverflow = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(reOverflow, nullptr, dir << " re-overflow slot stalled");
                if (!reOverflow)
                {
                    return;
                }
                NS_TEST_EXPECT_MSG_EQ(reOverflow->m_dci->m_harqFeedbackDisabled,
                                      true,
                                      dir << " full enabled pool must resume disabled overflow");
                sfn.Add(1);

                // ACK two enabled PIDs simultaneously -> next two slots must reclaim both.
                const uint8_t pairPidA = allocatedEnabled.front();
                const uint8_t pairPidB = allocatedEnabled.back();
                const std::set<uint8_t> expectedReclaimed = {pairPidA, pairPidB};
                std::set<uint8_t> actualReclaimed;

                if (isDl)
                {
                    TriggerSlot(sched,
                                true,
                                sfn,
                                true,
                                {MakeDlFb(pairPidA, true, 0), MakeDlFb(pairPidB, true, 0)},
                                {});
                }
                else
                {
                    TriggerSlot(sched,
                                false,
                                sfn,
                                true,
                                {},
                                {MakeUlFb(pairPidA, true, 0), MakeUlFb(pairPidB, true, 0)});
                }
                const VarTtiAllocInfo* pairSlot1 = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(pairSlot1, nullptr, dir << " pair reclaim slot 1 stalled");
                if (!pairSlot1)
                {
                    return;
                }
                NS_TEST_EXPECT_MSG_EQ(pairSlot1->m_dci->m_harqFeedbackDisabled,
                                      false,
                                      dir << " pair reclaim slot 1 must use enabled PID");
                actualReclaimed.insert(pairSlot1->m_dci->m_harqProcess);
                sfn.Add(1);

                TriggerSlot(sched, isDl, sfn, true);
                const VarTtiAllocInfo* pairSlot2 = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(pairSlot2, nullptr, dir << " pair reclaim slot 2 stalled");
                if (!pairSlot2)
                {
                    return;
                }
                NS_TEST_EXPECT_MSG_EQ(pairSlot2->m_dci->m_harqFeedbackDisabled,
                                      false,
                                      dir << " pair reclaim slot 2 must use second enabled PID");
                actualReclaimed.insert(pairSlot2->m_dci->m_harqProcess);
                NS_TEST_EXPECT_MSG_EQ((actualReclaimed == expectedReclaimed),
                                      true,
                                      dir << " both simultaneously ACKed enabled PIDs must be "
                                             "reclaimed");
                sfn.Add(1);

                TriggerSlot(sched, isDl, sfn, true);
                const VarTtiAllocInfo* postPair = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(postPair, nullptr, dir << " post-pair overflow stalled");
                if (!postPair)
                {
                    return;
                }
                NS_TEST_EXPECT_MSG_EQ(postPair->m_dci->m_harqFeedbackDisabled,
                                      true,
                                      dir << " post-pair slot must return to disabled overflow");
            }
        }
    }

    /**
     * Sub-test 3: Verify partial HARQ feedback disabling with BlindHarqRetxCount > 0 still
     * allocates all feedback-enabled HARQ processes first before scheduling blind retransmissions
     * on disabled HARQ processes (DL and UL, 32-HARQ).
     *
     * @param isDl True for DL scheduler, false for UL scheduler.
     */
    void RunPartialMaskWithBlindHarqRetx(bool isDl)
    {
        const std::string dir = isDl ? "DL" : "UL";
        const uint8_t numHarq = 32;
        const uint8_t blindRetxCount = 2;
        const std::vector<uint32_t> masks = {0xFFFF0000u, 0x0000FFFFu, 0x00FF0000u};

        for (uint32_t mask : masks)
        {
            std::set<uint8_t> expectedEnabled;
            std::set<uint8_t> expectedDisabled;
            PartitionMaskPids(numHarq, mask, expectedEnabled, expectedDisabled);
            const uint32_t numEnabled = static_cast<uint32_t>(expectedEnabled.size());

            SlotAllocInfo lastAlloc(SfnSf{});
            PartialHarqTestSchedSapUser schedUser(
                isDl ? 0 : 1,
                numHarq,
                [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                    lastAlloc = p.m_slotAllocInfo;
                });
            HdFddTestCschedSapUser cschedUser;
            auto sched = CreateScheduler(&schedUser, &cschedUser, blindRetxCount, false);
            PartialHarqSchedCleanupGuard guard{sched};

            if (isDl)
            {
                sched->SetUeDlHarqFeedbackDisabledMask(1, mask);
            }
            else
            {
                sched->SetUeUlHarqFeedbackDisabledMask(1, mask);
            }

            // Phase 1: All E feedback-enabled PIDs must be allocated first (no blind retx).
            std::set<uint8_t> activeEnabledPids;
            uint32_t prematureDisabled = 0;
            SfnSf sfn(1, 0, 0, 0);
            for (uint32_t slot = 0; slot < numEnabled; ++slot)
            {
                TriggerSlot(sched, isDl, sfn, true);
                const VarTtiAllocInfo* alloc = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(alloc,
                                      nullptr,
                                      dir << " blind-retx partial mask stalled at slot " << slot);
                if (!alloc)
                {
                    return;
                }
                const auto& dci = alloc->m_dci;
                if (dci->m_harqFeedbackDisabled)
                {
                    ++prematureDisabled;
                }
                else
                {
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(dci->m_ndi),
                                          1u,
                                          dir << " enabled TB must be initial TX (NDI=1)");
                    NS_TEST_EXPECT_MSG_EQ(expectedEnabled.count(dci->m_harqProcess),
                                          1u,
                                          dir << " enabled TB must use an unmasked PID");
                    activeEnabledPids.insert(dci->m_harqProcess);
                }
                sfn.Add(1);
            }
            NS_TEST_EXPECT_MSG_EQ(
                prematureDisabled,
                0u,
                dir << " BlindHarqRetxCount=2 partial mask 0x" << std::hex << mask << std::dec
                    << " must allocate all enabled PIDs before disabled blind-retx PIDs");
            NS_TEST_EXPECT_MSG_EQ((activeEnabledPids == expectedEnabled),
                                  true,
                                  dir << " BlindHarqRetxCount=2 must allocate all enabled PIDs");
            if (activeEnabledPids != expectedEnabled)
            {
                continue;
            }

            // Phase 2: Overflow into a feedback-disabled PID executes 1 initial TX + 2 blind
            // retransmissions on the same disabled PID, then releases it for a fresh disabled TB.
            TriggerSlot(sched, isDl, sfn, true);
            const VarTtiAllocInfo* disInit = FindDataVarTti(lastAlloc, isDl);
            NS_TEST_ASSERT_MSG_NE(disInit, nullptr, dir << " disabled initial TX expected");
            if (!disInit)
            {
                return;
            }
            NS_TEST_EXPECT_MSG_EQ(disInit->m_dci->m_harqFeedbackDisabled,
                                  true,
                                  dir << " post-saturation TB must have feedback disabled");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(disInit->m_dci->m_ndi),
                                  1u,
                                  dir << " disabled overflow TB must start with NDI=1");
            const uint8_t disPid = disInit->m_dci->m_harqProcess;
            NS_TEST_EXPECT_MSG_EQ(expectedDisabled.count(disPid),
                                  1u,
                                  dir << " disabled overflow PID must have mask bit 1");
            NS_TEST_EXPECT_MSG_EQ(activeEnabledPids.count(disPid),
                                  0u,
                                  dir << " disabled blind-retx PID must not collide with active "
                                         "enabled PIDs");
            sfn.Add(1);

            for (uint8_t retx = 1; retx <= blindRetxCount; ++retx)
            {
                TriggerSlot(sched, isDl, sfn, true);
                const VarTtiAllocInfo* blindAlloc = FindDataVarTti(lastAlloc, isDl);
                NS_TEST_ASSERT_MSG_NE(blindAlloc,
                                      nullptr,
                                      dir << " blind retx #" << static_cast<uint32_t>(retx)
                                          << " expected");
                if (!blindAlloc)
                {
                    return;
                }
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(blindAlloc->m_dci->m_ndi),
                                      0u,
                                      dir << " blind retx must have NDI=0");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(blindAlloc->m_dci->m_harqProcess),
                                      static_cast<uint32_t>(disPid),
                                      dir << " blind retx must stay on same disabled PID");
                NS_TEST_EXPECT_MSG_EQ(blindAlloc->m_dci->m_harqFeedbackDisabled,
                                      true,
                                      dir << " blind retx must keep harqFeedbackDisabled=true");
                sfn.Add(1);
            }

            // Next slot after blindRetxCount completes must start a fresh disabled TB (NDI=1).
            TriggerSlot(sched, isDl, sfn, true);
            const VarTtiAllocInfo* nextDis = FindDataVarTti(lastAlloc, isDl);
            NS_TEST_ASSERT_MSG_NE(nextDis, nullptr, dir << " post-blind-retx new TB expected");
            if (!nextDis)
            {
                return;
            }
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(nextDis->m_dci->m_ndi),
                                  1u,
                                  dir << " post-blind-retx TB must start a new TB (NDI=1)");
            NS_TEST_EXPECT_MSG_EQ(nextDis->m_dci->m_harqFeedbackDisabled,
                                  true,
                                  dir << " post-blind-retx TB must remain feedback-disabled");
            NS_TEST_EXPECT_MSG_EQ(expectedDisabled.count(nextDis->m_dci->m_harqProcess),
                                  1u,
                                  dir << " post-blind-retx PID must be disabled in mask");
        }
    }

    /**
     * Sub-test 4: Verify HD-FDD ComputeActiveUe() stays consistent with DoScheduleDlData() under
     * partial DL HARQ disabled masks (both 0xFFFF0000 and 0x0000FFFF).
     */
    void RunHdFddPartialMaskConsistency()
    {
        const uint8_t numHarq = 32;
        for (uint32_t mask : {0xFFFF0000u, 0x0000FFFFu})
        {
            // Case A: Non-conflicting HD-FDD slot (TA = 1 ms, K1 = 4 -> HARQ-ACK at n + 3 != n).
            // Must allocate an idle feedback-enabled PID without starvation.
            {
                SlotAllocInfo lastAlloc(SfnSf{});
                PartialHarqHdFddSchedSapUser schedUser(
                    0,
                    numHarq,
                    MilliSeconds(1),
                    4,
                    [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                        lastAlloc = p.m_slotAllocInfo;
                    });
                HdFddTestCschedSapUser cschedUser;
                auto sharedMap = std::make_shared<NrMacSchedulerNs3::HdFddSlotMap>();
                auto sched = CreateScheduler(&schedUser, &cschedUser, 0, true, sharedMap);
                PartialHarqSchedCleanupGuard guard{sched};

                sched->SetUeDlHarqFeedbackDisabledMask(1, mask);
                TriggerSlot(sched, true, SfnSf(1, 0, 0, 0), true);
                const VarTtiAllocInfo* alloc = FindDataVarTti(lastAlloc, true);
                NS_TEST_ASSERT_MSG_NE(alloc,
                                      nullptr,
                                      "Non-conflicting HD-FDD partial mask 0x"
                                          << std::hex << mask << std::dec << " must schedule DL");
                if (!alloc)
                {
                    return;
                }
                NS_TEST_EXPECT_MSG_EQ(
                    alloc->m_dci->m_harqFeedbackDisabled,
                    false,
                    "Non-conflicting HD-FDD partial mask 0x"
                        << std::hex << mask << std::dec
                        << " must allocate an idle feedback-enabled DL HARQ process");
                const uint8_t pid = alloc->m_dci->m_harqProcess;
                NS_TEST_EXPECT_MSG_EQ(((mask >> pid) & 1u),
                                      0u,
                                      "Non-conflicting HD-FDD DL PID must be unmasked");
            }

            // Case B: Self-conflicting HD-FDD HARQ-ACK slot (TA = 4 ms, K1 = 4 -> HARQ-ACK at
            // n + 4 - 4 == n overlaps PDSCH slot n). ComputeActiveUe() must never admit a
            // feedback-enabled DL DCI whose PUCCH HARQ-ACK self-conflicts with its own PDSCH.
            {
                SlotAllocInfo lastAlloc(SfnSf{});
                PartialHarqHdFddSchedSapUser schedUser(
                    0,
                    numHarq,
                    MilliSeconds(4),
                    4,
                    [&](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                        lastAlloc = p.m_slotAllocInfo;
                    });
                HdFddTestCschedSapUser cschedUser;
                auto sharedMap = std::make_shared<NrMacSchedulerNs3::HdFddSlotMap>();
                auto sched = CreateScheduler(&schedUser, &cschedUser, 0, true, sharedMap);
                PartialHarqSchedCleanupGuard guard{sched};

                sched->SetUeDlHarqFeedbackDisabledMask(1, mask);
                TriggerSlot(sched, true, SfnSf(1, 0, 0, 0), true);
                const VarTtiAllocInfo* alloc = FindDataVarTti(lastAlloc, true);
                if (alloc)
                {
                    NS_TEST_EXPECT_MSG_EQ(
                        alloc->m_dci->m_harqFeedbackDisabled,
                        true,
                        "Self-conflicting HD-FDD slot (TA==K1) with partial mask 0x"
                            << std::hex << mask << std::dec
                            << " must never emit a feedback-enabled DL DCI (ComputeActiveUe vs "
                               "DoScheduleDlData mismatch)");
                }
            }
        }
    }

    /**
     * Sub-test 5: End-to-end Rel-17 32-HARQ MEO 8000 km FDD link with canonical partial mask
     * 0xFFFF0000 (PIDs 0..15 feedback-enabled, PIDs 16..31 feedback-disabled). Verifies SRB1 RRC
     * signaling gets HARQ feedback protection before data starts, all 16 enabled DL and UL HARQ
     * processes are utilized under sustained load without starvation, and overflow to disabled
     * PIDs proceeds without collision or invalid feedback.
     */
    void RunE2e32HarqPartialMaskHighHalf()
    {
        struct E2eAuditState
        {
            uint32_t mask{0xFFFF0000u};
            Time dataStartTime{Seconds(0.4)};
            std::set<uint8_t> inFlightEnabledDl;
            std::set<uint8_t> observedDlEnabledPids;
            std::set<uint8_t> observedUlEnabledPids;
            uint32_t dlEnabledDcisPreData{0};
            uint32_t dlDisabledDcisPreData{0};
            uint32_t ulEnabledDcisPreData{0};
            uint32_t ulDisabledDcisPreData{0};
            uint32_t dlEnabledDcis{0};
            uint32_t dlDisabledDcis{0};
            uint32_t ulEnabledDcis{0};
            uint32_t ulDisabledDcis{0};
            uint32_t dlHarqFbCount{0};
            uint32_t dlMaskViolations{0};
            uint32_t ulMaskViolations{0};
            uint32_t dlActiveCollisions{0};
            uint32_t disabledPidFbViolations{0};
        };

        E2eAuditState audit;
        HdFddSimDestroyGuard simGuard;

        // MEO 8000 km (~53 ms RTT > 32 slots at 1 ms/slot) with Rel-17 32 HARQ processes.
        auto s = BuildFddNtnLink(8000000.0, false, false, false, false, nullptr, 0.0, 32);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));

        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(0))
            ->SetUeDlHarqFeedbackDisabledMask(1, audit.mask);
        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(1))
            ->SetUeUlHarqFeedbackDisabledMask(1, audit.mask);

        gnbDev->GetPhy(0)->TraceConnectWithoutContext(
            "GnbPhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](E2eAuditState* st,
                    SfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (!msg)
                    {
                        return;
                    }
                    const bool preData = Simulator::Now() < st->dataStartTime;
                    if (msg->GetMessageType() == NrControlMessage::DL_DCI)
                    {
                        auto dciMsg =
                            ConstCast<NrDlDciMessage>(DynamicCast<const NrDlDciMessage>(msg));
                        auto dci = dciMsg ? dciMsg->GetDciInfoElement() : nullptr;
                        if (!dci || dci->m_rnti != 1 || dci->m_type != DciInfoElementTdma::DATA)
                        {
                            return;
                        }
                        const uint8_t pid = dci->m_harqProcess;
                        const bool bitDisabled = (pid < 32) && (((st->mask >> pid) & 1u) != 0u);
                        if (dci->m_harqFeedbackDisabled)
                        {
                            ++st->dlDisabledDcis;
                            if (preData)
                            {
                                ++st->dlDisabledDcisPreData;
                            }
                            if (!bitDisabled)
                            {
                                ++st->dlMaskViolations;
                            }
                            if (st->inFlightEnabledDl.count(pid) > 0)
                            {
                                ++st->dlActiveCollisions;
                            }
                        }
                        else
                        {
                            ++st->dlEnabledDcis;
                            if (preData)
                            {
                                ++st->dlEnabledDcisPreData;
                            }
                            st->observedDlEnabledPids.insert(pid);
                            if (bitDisabled)
                            {
                                ++st->dlMaskViolations;
                            }
                            if (dci->m_ndi == 1)
                            {
                                st->inFlightEnabledDl.insert(pid);
                            }
                        }
                    }
                    else if (msg->GetMessageType() == NrControlMessage::UL_DCI)
                    {
                        auto dciMsg =
                            ConstCast<NrUlDciMessage>(DynamicCast<const NrUlDciMessage>(msg));
                        auto dci = dciMsg ? dciMsg->GetDciInfoElement() : nullptr;
                        if (!dci || dci->m_rnti != 1 || dci->m_type != DciInfoElementTdma::DATA)
                        {
                            return;
                        }
                        const uint8_t pid = dci->m_harqProcess;
                        const bool bitDisabled = (pid < 32) && (((st->mask >> pid) & 1u) != 0u);
                        if (dci->m_harqFeedbackDisabled)
                        {
                            ++st->ulDisabledDcis;
                            if (preData)
                            {
                                ++st->ulDisabledDcisPreData;
                            }
                            if (!bitDisabled)
                            {
                                ++st->ulMaskViolations;
                            }
                        }
                        else
                        {
                            ++st->ulEnabledDcis;
                            if (preData)
                            {
                                ++st->ulEnabledDcisPreData;
                            }
                            st->observedUlEnabledPids.insert(pid);
                            if (bitDisabled)
                            {
                                ++st->ulMaskViolations;
                            }
                        }
                    }
                },
                &audit));

        gnbDev->GetMac(0)->TraceConnectWithoutContext(
            "DlHarqFeedback",
            MakeBoundCallback(
                +[](E2eAuditState* st, const DlHarqInfo& fb) {
                    if (fb.m_rnti != 1)
                    {
                        return;
                    }
                    ++st->dlHarqFbCount;
                    const uint8_t pid = fb.m_harqProcessId;
                    if (pid < 32 && (((st->mask >> pid) & 1u) != 0u))
                    {
                        ++st->disabledPidFbViolations;
                    }
                    if (fb.IsReceivedOk())
                    {
                        st->inFlightEnabledDl.erase(pid);
                    }
                },
                &audit));

        uint16_t dlPort = 8310;
        uint16_t ulPort = 8311;
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSink.Install(s.ueNodes.Get(0));
        auto ulSinkApps = ulSink.Install(s.remoteHost);
        dlSinkApps.Start(Seconds(0.1));
        dlSinkApps.Stop(Seconds(1.1));
        ulSinkApps.Start(Seconds(0.1));
        ulSinkApps.Stop(Seconds(1.1));

        UdpClientHelper dlClient(s.ueIpIface.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(2000));
        dlClient.SetAttribute("Interval", TimeValue(MicroSeconds(300)));
        dlClient.SetAttribute("PacketSize", UintegerValue(1400));
        auto dlClientApps = dlClient.Install(s.remoteHost);
        dlClientApps.Start(Seconds(0.4));
        dlClientApps.Stop(Seconds(0.9));

        UdpClientHelper ulClient(s.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(2000));
        ulClient.SetAttribute("Interval", TimeValue(MicroSeconds(300)));
        ulClient.SetAttribute("PacketSize", UintegerValue(1400));
        auto ulClientApps = ulClient.Install(s.ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.4));
        ulClientApps.Stop(Seconds(0.9));

        Simulator::Stop(Seconds(1.1));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(ueDev->GetRrc()->GetRnti(),
                              1u,
                              "E2E 32-HARQ partial mask UE must attach with RNTI 1");
        NS_TEST_EXPECT_MSG_GT(DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx(),
                              0u,
                              "E2E 32-HARQ partial mask link must deliver DL UDP traffic");
        NS_TEST_EXPECT_MSG_GT(DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx(),
                              0u,
                              "E2E 32-HARQ partial mask link must deliver UL UDP traffic");
        NS_TEST_EXPECT_MSG_GT(audit.dlEnabledDcisPreData,
                              0u,
                              "E2E 32-HARQ 0xFFFF0000 must send pre-data RRC/SRB1 DL on "
                              "feedback-enabled HARQ processes");
        NS_TEST_EXPECT_MSG_EQ(audit.dlDisabledDcisPreData,
                              0u,
                              "E2E 32-HARQ 0xFFFF0000 must not push sparse pre-data RRC/SRB1 DL "
                              "onto feedback-disabled HARQ processes");
        NS_TEST_EXPECT_MSG_GT(audit.ulEnabledDcisPreData,
                              0u,
                              "E2E 32-HARQ 0xFFFF0000 must send pre-data RRC/SRB1 UL on "
                              "feedback-enabled HARQ processes");
        NS_TEST_EXPECT_MSG_EQ(audit.ulDisabledDcisPreData,
                              0u,
                              "E2E 32-HARQ 0xFFFF0000 must not push sparse pre-data RRC/SRB1 UL "
                              "onto feedback-disabled HARQ processes");
        NS_TEST_EXPECT_MSG_EQ(audit.observedDlEnabledPids.size(),
                              16u,
                              "E2E 32-HARQ 0xFFFF0000 must utilize all 16 feedback-enabled DL "
                              "HARQ processes (PIDs 0..15) without starvation");
        NS_TEST_EXPECT_MSG_EQ(audit.observedUlEnabledPids.size(),
                              16u,
                              "E2E 32-HARQ 0xFFFF0000 must utilize all 16 feedback-enabled UL "
                              "HARQ processes (PIDs 0..15) without starvation");
        NS_TEST_EXPECT_MSG_GT(audit.dlDisabledDcis,
                              0u,
                              "E2E 32-HARQ 0xFFFF0000 must overflow to feedback-disabled DL PIDs");
        NS_TEST_EXPECT_MSG_GT(audit.ulDisabledDcis,
                              0u,
                              "E2E 32-HARQ 0xFFFF0000 must overflow to feedback-disabled UL PIDs");
        NS_TEST_EXPECT_MSG_GT(audit.dlHarqFbCount,
                              0u,
                              "E2E 32-HARQ 0xFFFF0000 must receive DL HARQ feedback for enabled "
                              "PIDs");
        NS_TEST_EXPECT_MSG_EQ(audit.dlMaskViolations,
                              0u,
                              "E2E 32-HARQ DL DCIs must strictly match mask 0xFFFF0000");
        NS_TEST_EXPECT_MSG_EQ(audit.ulMaskViolations,
                              0u,
                              "E2E 32-HARQ UL DCIs must strictly match mask 0xFFFF0000");
        NS_TEST_EXPECT_MSG_EQ(audit.dlActiveCollisions,
                              0u,
                              "E2E 32-HARQ disabled DL DCIs must never collide with in-flight "
                              "enabled PIDs");
        NS_TEST_EXPECT_MSG_EQ(audit.disabledPidFbViolations,
                              0u,
                              "UE must never send DL HARQ feedback for disabled PIDs 16..31");
    }

    void DoRun() override
    {
        for (bool isDl : {true, false})
        {
            RunZeroStarvationMaskSweep(isDl);
            RunSrb1AndPostAckEnabledReclaim(isDl);
            RunPartialMaskWithBlindHarqRetx(isDl);
        }
        RunHdFddPartialMaskConsistency();
        RunE2e32HarqPartialMaskHighHalf();
    }
};

// -----------------------------------------------------------------------------
// Case 9: Blind HARQ soft combining and duplicate TB suppression (TS 38.321 / 38.214)
// -----------------------------------------------------------------------------

/**
 * Recording wrapper around a concrete NrErrorModel (NrEesmCcT1 or NrEesmIrT1) that logs
 * soft-combining history length, TBLER, and effective SINR on every decode call.
 */
class BlindHarqSpyErrorModel : public NrErrorModel
{
  public:
    /**
     * Record of a single TB decodification call.
     */
    struct DecodeCall
    {
        std::size_t historySize{0}; ///< Prior HARQ outputs passed for Chase/IR combining
        double tbler{0.0};          ///< Resulting transport block error rate
        double sinrEff{0.0};        ///< Resulting EESM effective SINR (linear)
    };

    /**
     * Construct a wrapper around a concrete NrErrorModel.
     *
     * @param inner Underlying concrete NR error model.
     */
    explicit BlindHarqSpyErrorModel(Ptr<NrErrorModel> inner)
        : m_inner(inner)
    {
    }

    /**
     * Get the TypeId of this test error model wrapper.
     *
     * @return TypeId instance.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::BlindHarqSpyErrorModel").SetParent<NrErrorModel>();
        return tid;
    }

    Ptr<NrErrorModelOutput> GetTbDecodificationStats(
        const SpectrumValue& sinr,
        const std::vector<int>& map,
        uint32_t size,
        uint8_t mcs,
        const NrErrorModelHistory& history) override
    {
        Ptr<NrErrorModelOutput> out =
            m_inner->GetTbDecodificationStats(sinr, map, size, mcs, history);
        auto eesmOut = DynamicCast<NrEesmErrorModelOutput>(out);
        m_calls.push_back({history.size(), out->m_tbler, eesmOut ? eesmOut->m_sinrEff : 0.0});
        return out;
    }

    double GetSpectralEfficiencyForCqi(uint8_t cqi) override
    {
        return m_inner->GetSpectralEfficiencyForCqi(cqi);
    }

    double GetSpectralEfficiencyForMcs(uint8_t mcs) const override
    {
        return m_inner->GetSpectralEfficiencyForMcs(mcs);
    }

    uint32_t GetPayloadSize(uint32_t usefulSc,
                            uint8_t mcs,
                            uint8_t rank,
                            uint32_t rbNum,
                            Mode mode) const override
    {
        return m_inner->GetPayloadSize(usefulSc, mcs, rank, rbNum, mode);
    }

    uint32_t GetMaxCbSize(uint32_t tbSize, uint8_t mcs) const override
    {
        return m_inner->GetMaxCbSize(tbSize, mcs);
    }

    uint8_t GetMaxMcs() const override
    {
        return m_inner->GetMaxMcs();
    }

    /**
     * Get all recorded decodification invocations.
     *
     * @return Reference to recorded call log.
     */
    const std::vector<DecodeCall>& GetCalls() const
    {
        return m_calls;
    }

  private:
    Ptr<NrErrorModel> m_inner;       ///< Underlying concrete NR EESM error model
    std::vector<DecodeCall> m_calls; ///< Recorded decode invocations
};

/**
 * RAII test rig driving a real NrSpectrumPhy through its public API (AddExpectedTb, StartRx,
 * chunk processors, and RX/HARQ callbacks). Disposes ns-3 objects and calls Simulator::Destroy()
 * in its destructor before callback target counters go out of scope.
 */
struct BlindHarqSpectrumRig
{
    static constexpr uint16_t CELL_ID = 1;   ///< Serving cell ID
    static constexpr uint32_t NUM_RBS = 4;   ///< Number of RBs in test spectrum model
    static constexpr uint32_t TB_SIZE = 512; ///< Transport block size in bytes (4096 bits)
    static constexpr uint8_t MCS = 14;       ///< MCS index (Table 1, sharp LDPC waterfall)
    static constexpr uint8_t LCID = 3;       ///< Logical channel ID for NrRadioBearerTag

    bool isDownlink{true};                        ///< True for UE DL RX, false for gNB UL RX
    uint32_t deliveredPackets{0};                 ///< Total packets delivered via RxDataEndOk
    uint64_t deliveredBytes{0};                   ///< Total bytes delivered via RxDataEndOk
    std::map<uint16_t, uint32_t> deliveredByRnti; ///< Delivered packets per RNTI
    std::vector<DlHarqInfo> dlHarqFeedbacks;      ///< Recorded DL HARQ feedback notifications
    std::vector<UlHarqInfo> ulHarqFeedbacks;      ///< Recorded UL HARQ feedback notifications

    Ptr<const SpectrumModel> spectrumModel; ///< Test spectrum model
    std::vector<int> rbBitmap;              ///< Active RB indices {0..NUM_RBS-1}
    Ptr<MultiModelSpectrumChannel> channel; ///< Spectrum channel attached to NrSpectrumPhy
    Ptr<NrGnbPhy> stubPhy;                  ///< Minimal NrPhy supplying cellId/bwpId/SCS
    Ptr<NrSpectrumPhy> rxPhy;               ///< Under-test NrSpectrumPhy
    Ptr<BlindHarqSpyErrorModel> spyEm;      ///< Optional spy wrapper around real error model
    uint32_t nextSlot{1};                   ///< Monotonic slot index for SfnSf

    /**
     * Construct a clean NrSpectrumPhy receiver rig.
     *
     * @param dl True for downlink (UE receiver), false for uplink (gNB receiver).
     * @param ueRnti UE RNTI bound on DL receiver (ignored when dl == false).
     * @param errorModelType Concrete NrErrorModel TypeId (NrEesmCcT1 or NrEesmIrT1).
     * @param useSpyWrapper If true, wrap the error model in BlindHarqSpyErrorModel.
     */
    BlindHarqSpectrumRig(bool dl, uint16_t ueRnti, TypeId errorModelType, bool useSpyWrapper)
        : isDownlink(dl)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        spectrumModel = NrSpectrumValueHelper::GetSpectrumModel(NUM_RBS, 2.0e9, 15000.0);
        rbBitmap.reserve(NUM_RBS);
        for (uint32_t rb = 0; rb < NUM_RBS; ++rb)
        {
            rbBitmap.push_back(static_cast<int>(rb));
        }

        channel = CreateObject<MultiModelSpectrumChannel>();
        stubPhy = CreateObject<NrGnbPhy>();
        stubPhy->DoSetCellId(CELL_ID);
        stubPhy->SetBwpId(0);

        rxPhy = CreateObject<NrSpectrumPhy>();
        rxPhy->SetIsGnb(!dl);
        rxPhy->InstallPhy(stubPhy);
        rxPhy->SetChannel(channel);
        rxPhy->SetDataErrorModelEnabled(true);
        rxPhy->SetErrorModelType(errorModelType);
        rxPhy->AssignStreams(1);

        if (dl)
        {
            rxPhy->SetRnti(ueRnti);
        }

        if (useSpyWrapper)
        {
            ObjectFactory factory;
            factory.SetTypeId(errorModelType);
            Ptr<NrErrorModel> inner = DynamicCast<NrErrorModel>(factory.Create());
            NS_ABORT_IF(inner == nullptr);
            spyEm = CreateObject<BlindHarqSpyErrorModel>(inner);
            rxPhy->SetErrorModel(spyEm);
        }

        auto noisePsd = Create<SpectrumValue>(spectrumModel);
        *noisePsd = 1.0; // Unit noise PSD so rxPsd equals linear SINR directly
        rxPhy->SetNoisePowerSpectralDensity(noisePsd);

        Ptr<NrChunkProcessor> dataSinrProc = Create<NrChunkProcessor>();
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, rxPhy));
        rxPhy->AddDataSinrChunkProcessor(dataSinrProc);

        rxPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](BlindHarqSpectrumRig* rig, const Ptr<Packet>& pkt) {
                ++rig->deliveredPackets;
                rig->deliveredBytes += pkt->GetSize();
                NrRadioBearerTag tag;
                if (pkt->PeekPacketTag(tag))
                {
                    ++rig->deliveredByRnti[tag.GetRnti()];
                }
            },
            this));

        rxPhy->SetPhyDlHarqFeedbackCallback(MakeBoundCallback(
            +[](BlindHarqSpectrumRig* rig, const DlHarqInfo& info) {
                rig->dlHarqFeedbacks.push_back(info);
            },
            this));

        rxPhy->SetPhyUlHarqFeedbackCallback(MakeBoundCallback(
            +[](BlindHarqSpectrumRig* rig, const UlHarqInfo& info) {
                rig->ulHarqFeedbacks.push_back(info);
            },
            this));
    }

    /**
     * RAII destructor: disposes ns-3 objects and destroys the simulator before member counters
     * go out of scope.
     */
    ~BlindHarqSpectrumRig()
    {
        if (rxPhy)
        {
            rxPhy->SetErrorModel(nullptr);
            rxPhy->Dispose();
            rxPhy = nullptr;
        }
        if (stubPhy)
        {
            stubPhy->Dispose();
            stubPhy = nullptr;
        }
        channel = nullptr;
        spyEm = nullptr;
        Simulator::Destroy();
    }

    BlindHarqSpectrumRig(const BlindHarqSpectrumRig&) = delete;
    BlindHarqSpectrumRig& operator=(const BlindHarqSpectrumRig&) = delete;

    /**
     * Helper invoked at scheduled reception start time to arm ExpectedTb and invoke StartRx.
     *
     * @param phy Target NrSpectrumPhy.
     * @param tb Expected transport block metadata.
     * @param params Data frame spectrum signal parameters.
     */
    static void StartOneRx(Ptr<NrSpectrumPhy> phy,
                           ExpectedTb tb,
                           Ptr<NrSpectrumSignalParametersDataFrame> params)
    {
        phy->AddExpectedTb(tb);
        phy->StartRx(params);
    }

    /**
     * Receive one transport block through NrSpectrumPhy::StartRx and run until EndRxData finishes.
     *
     * @param rnti Target UE RNTI.
     * @param harqProcessId HARQ process ID (0..31).
     * @param ndi New Data Indicator (1 = new TB, 0 = retransmission).
     * @param rv Redundancy Version (0..3).
     * @param harqFeedbackDisabled True if HARQ feedback is disabled for this TB.
     * @param sinrDb Perceived per-RB SINR in dB.
     * @param pktSizes Sizes in bytes of packets inside the TB PacketBurst.
     */
    void ReceiveTb(uint16_t rnti,
                   uint8_t harqProcessId,
                   uint8_t ndi,
                   uint8_t rv,
                   bool harqFeedbackDisabled,
                   double sinrDb,
                   const std::vector<uint32_t>& pktSizes = {100})
    {
        const double sinrLin = std::pow(10.0, sinrDb / 10.0);
        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        for (uint32_t sz : pktSizes)
        {
            Ptr<Packet> pkt = Create<Packet>(sz);
            pkt->AddPacketTag(NrRadioBearerTag(rnti, LCID, sz));
            pb->AddPacket(pkt);
        }

        auto params = Create<NrSpectrumSignalParametersDataFrame>();
        params->duration = MilliSeconds(1);
        params->psd = Create<SpectrumValue>(spectrumModel);
        *(params->psd) = sinrLin;
        params->cellId = CELL_ID;
        params->rnti = rnti;
        params->packetBurst = pb;

        const uint32_t slotIdx = nextSlot++;
        ExpectedTb expectedTb(ndi,
                              TB_SIZE,
                              MCS,
                              1,
                              rnti,
                              rbBitmap,
                              harqProcessId,
                              rv,
                              isDownlink,
                              0,
                              14,
                              SfnSf(slotIdx / 10, static_cast<uint8_t>(slotIdx % 10), 0, 0),
                              harqFeedbackDisabled);

        Simulator::Schedule(MilliSeconds(1),
                            &BlindHarqSpectrumRig::StartOneRx,
                            rxPhy,
                            expectedTb,
                            params);
        Simulator::Run();
    }
};

/**
 * Deterministic test suite for 3GPP Rel-17 NTN blind HARQ retransmissions with HARQ feedback
 * disabled (3GPP TS 38.321 clause 5.3.2.2 / 5.4.2.2 and TS 38.214):
 * - Soft-combining history (Chase Combining and Incremental Redundancy) must be updated on
 *   corrupted receptions even when HARQ feedback is disabled, and applied to blind repetitions.
 * - Multi-packet TBs must update soft-combining history once per TB (not once per packet) and
 *   deliver all packets of the burst on the first successful decode.
 * - Subsequent blind repetitions (NDI == 0) of an already-decoded TB must not re-deliver the TB
 *   to upper layers, even across intermediate deep-fade repetitions.
 * - A new transmission (NDI == 1) on the same HARQ process must clear both the decoded-TB flag
 *   and any stale soft-combining history.
 * - HARQ state must remain isolated across PIDs (including 32-HARQ PID 31), RNTIs, and mixed
 *   feedback-enabled/feedback-disabled HARQ processes, with zero feedback emitted for disabled TBs.
 */
class NrNtnBlindHarqCombiningAndDedupTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnBlindHarqCombiningAndDedupTestCase()
        : TestCase("Blind HARQ soft combining and duplicate TB suppression with feedback disabled")
    {
    }

  private:
    /**
     * Calibrated SINR operating points for deterministic 1/2/3-attempt LDPC decoding checks.
     */
    struct SinrOperatingPoints
    {
        double fail1Pass2Db{0.0}; ///< 1-TX TBLER == 1.0, 2-TX combined TBLER == 0.0
        double fail2Pass3Db{0.0}; ///< 1-TX & 2-TX TBLER == 1.0, 3-TX combined TBLER == 0.0
        double highDb{0.0};       ///< 1-TX TBLER == 0.0
        double deepFadeDb{0.0};   ///< 1-TX..3-TX TBLER == 1.0
        bool okFail1Pass2{false}; ///< True if fail1Pass2Db calibration succeeded
        bool okFail2Pass3{false}; ///< True if fail2Pass3Db calibration succeeded
    };

    /**
     * Evaluate error-model TBLER after combining numPriorFailed failed identical transmissions.
     *
     * @param em Concrete error model.
     * @param sm Spectrum model.
     * @param rbBitmap Active RB indices.
     * @param sinrDb Per-RB SINR in dB.
     * @param numPriorFailed Number of prior failed transmissions in soft buffer.
     * @return Resulting TBLER in [0, 1].
     */
    static double EvalTbler(const Ptr<NrErrorModel>& em,
                            const Ptr<const SpectrumModel>& sm,
                            const std::vector<int>& rbBitmap,
                            double sinrDb,
                            uint32_t numPriorFailed)
    {
        SpectrumValue sinr(sm);
        sinr += std::pow(10.0, sinrDb / 10.0);
        NrErrorModel::NrErrorModelHistory hist;
        for (uint32_t i = 0; i < numPriorFailed; ++i)
        {
            hist.push_back(em->GetTbDecodificationStats(sinr,
                                                        rbBitmap,
                                                        BlindHarqSpectrumRig::TB_SIZE,
                                                        BlindHarqSpectrumRig::MCS,
                                                        hist));
        }
        return em
            ->GetTbDecodificationStats(sinr,
                                       rbBitmap,
                                       BlindHarqSpectrumRig::TB_SIZE,
                                       BlindHarqSpectrumRig::MCS,
                                       hist)
            ->m_tbler;
    }

    /**
     * Find deterministic SINR operating points on the exact Chase/IR curve of errorModelType.
     *
     * @param errorModelType Concrete NrErrorModel TypeId (NrEesmCcT1 or NrEesmIrT1).
     * @return Calibrated SINR operating points.
     */
    static SinrOperatingPoints CalibrateSinrPoints(TypeId errorModelType)
    {
        ObjectFactory factory;
        factory.SetTypeId(errorModelType);
        Ptr<NrErrorModel> em = DynamicCast<NrErrorModel>(factory.Create());
        NS_ABORT_IF(em == nullptr);

        Ptr<const SpectrumModel> sm =
            NrSpectrumValueHelper::GetSpectrumModel(BlindHarqSpectrumRig::NUM_RBS, 2.0e9, 15000.0);
        std::vector<int> rbBitmap;
        rbBitmap.reserve(BlindHarqSpectrumRig::NUM_RBS);
        for (uint32_t rb = 0; rb < BlindHarqSpectrumRig::NUM_RBS; ++rb)
        {
            rbBitmap.push_back(static_cast<int>(rb));
        }

        auto findCliff = [&](uint32_t numPrior) {
            double lo = -30.0;
            double hi = 40.0;
            for (int iter = 0; iter < 60; ++iter)
            {
                const double mid = 0.5 * (lo + hi);
                if (EvalTbler(em, sm, rbBitmap, mid, numPrior) > 0.5)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            return 0.5 * (lo + hi);
        };

        const double cliff1 = findCliff(0);
        const double cliff2 = findCliff(1);
        const double cliff3 = findCliff(2);

        SinrOperatingPoints pts;
        pts.highDb = cliff1 + 10.0;
        pts.deepFadeDb = cliff3 - 15.0;

        // Pick the center of the deterministic [tbler(0) == 1.0, tbler(1) == 0.0] interval.
        double sum12 = 0.0;
        uint32_t cnt12 = 0;
        for (int i = 0; i <= 200; ++i)
        {
            const double s = cliff2 + (cliff1 - cliff2) * (static_cast<double>(i) / 200.0);
            if (EvalTbler(em, sm, rbBitmap, s, 0) >= 1.0 &&
                EvalTbler(em, sm, rbBitmap, s, 1) <= 0.0)
            {
                sum12 += s;
                ++cnt12;
            }
        }
        if (cnt12 > 0)
        {
            pts.fail1Pass2Db = sum12 / static_cast<double>(cnt12);
            pts.okFail1Pass2 = true;
        }

        // Pick the center of the deterministic [tbler(1) == 1.0, tbler(2) == 0.0] interval.
        double sum23 = 0.0;
        uint32_t cnt23 = 0;
        for (int i = 0; i <= 200; ++i)
        {
            const double s = cliff3 + (cliff2 - cliff3) * (static_cast<double>(i) / 200.0);
            if (EvalTbler(em, sm, rbBitmap, s, 0) >= 1.0 &&
                EvalTbler(em, sm, rbBitmap, s, 1) >= 1.0 &&
                EvalTbler(em, sm, rbBitmap, s, 2) <= 0.0)
            {
                sum23 += s;
                ++cnt23;
            }
        }
        if (cnt23 > 0)
        {
            pts.fail2Pass3Db = sum23 / static_cast<double>(cnt23);
            pts.okFail2Pass3 = true;
        }

        return pts;
    }

    /**
     * Sub-test 1: Verify 2-attempt blind HARQ soft combining (multi-packet TB) and suppression
     * of a 3rd blind repetition after decode success, for both DL/UL and CC/IR error models.
     *
     * @param isDl True for DL (UE RX), false for UL (gNB RX).
     * @param errorModelType NrEesmCcT1 or NrEesmIrT1.
     * @param label Descriptive label for diagnostics.
     */
    void RunTwoAttemptSoftCombiningAndDedup(bool isDl,
                                            TypeId errorModelType,
                                            const std::string& label)
    {
        const auto pts = CalibrateSinrPoints(errorModelType);
        NS_TEST_ASSERT_MSG_EQ(pts.okFail1Pass2,
                              true,
                              label << ": failed to calibrate 2-attempt SINR operating point");

        const uint16_t rnti = 1;
        const uint8_t pid = 4;
        const std::vector<uint32_t> twoPkts = {100, 140};

        BlindHarqSpectrumRig rig(isDl, rnti, errorModelType, true);

        // Attempt 1 (NDI=1, RV=0, feedback disabled): single-TX TBLER == 1.0 -> corrupted.
        rig.ReceiveTb(rnti, pid, 1, 0, true, pts.fail1Pass2Db, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              1u,
                              label << ": attempt 1 must invoke error model once");
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              0u,
                              label << ": attempt 1 (NDI=1) must start with empty soft buffer");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              0u,
                              label << ": corrupted attempt 1 must not deliver packets");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size() + rig.ulHarqFeedbacks.size(),
                              0u,
                              label << ": no HARQ feedback may be emitted when feedback disabled");

        // Attempt 2 (NDI=0, RV=1, feedback disabled): must soft-combine with EXACTLY 1 history
        // entry (not 0 and not 2 for a 2-packet burst), drop TBLER to 0, and deliver both packets.
        const double firstSinrEff = rig.spyEm->GetCalls().back().sinrEff;
        const uint32_t pktsBeforeA2 = rig.deliveredPackets;
        const uint64_t bytesBeforeA2 = rig.deliveredBytes;
        rig.ReceiveTb(rnti, pid, 0, 1, true, pts.fail1Pass2Db, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              2u,
                              label << ": attempt 2 of undecoded TB must invoke error model");
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              1u,
                              label << ": blind HARQ retx 1 must combine with exactly 1 prior "
                                       "failed TX output (not 0 and not per-packet count)");
        NS_TEST_ASSERT_MSG_GT(rig.spyEm->GetCalls().back().sinrEff,
                              firstSinrEff,
                              label << ": Chase/IR soft combining must raise effective SINR");
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().tbler,
                              0.0,
                              label << ": combined attempt 2 must achieve TBLER == 0");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - pktsBeforeA2,
                              2u,
                              label << ": combined attempt 2 must deliver all packets in burst");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredBytes - bytesBeforeA2,
                              240u,
                              label << ": combined attempt 2 must deliver exact TB payload bytes");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size() + rig.ulHarqFeedbacks.size(),
                              0u,
                              label << ": no HARQ feedback may be emitted after combined decode");

        // Attempt 3 (NDI=0, RV=2, feedback disabled, high SNR): TB already decoded on attempt 2,
        // so upper layers must receive zero duplicate packets.
        const uint32_t pktsBeforeA3 = rig.deliveredPackets;
        const uint64_t bytesBeforeA3 = rig.deliveredBytes;
        rig.ReceiveTb(rnti, pid, 0, 2, true, pts.highDb, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - pktsBeforeA3,
                              0u,
                              label << ": blind repetition after decode must not re-deliver TB");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredBytes - bytesBeforeA3,
                              0u,
                              label << ": blind repetition after decode must not add bytes");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              2u,
                              label << ": total delivered packets across blind chain must be 2");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size() + rig.ulHarqFeedbacks.size(),
                              0u,
                              label << ": no HARQ feedback may be emitted on suppressed retx");
    }

    /**
     * Sub-test 2: Verify 3-attempt blind HARQ soft-combining accumulation (history 0 -> 1 -> 2)
     * followed by suppression of a 4th repetition, for both DL/UL and CC/IR error models.
     *
     * @param isDl True for DL (UE RX), false for UL (gNB RX).
     * @param errorModelType NrEesmCcT1 or NrEesmIrT1.
     * @param label Descriptive label for diagnostics.
     */
    void RunThreeAttemptAccumulation(bool isDl, TypeId errorModelType, const std::string& label)
    {
        const auto pts = CalibrateSinrPoints(errorModelType);
        NS_TEST_ASSERT_MSG_EQ(pts.okFail2Pass3,
                              true,
                              label << ": failed to calibrate 3-attempt SINR operating point");

        const uint16_t rnti = 2;
        const uint8_t pid = 7;

        BlindHarqSpectrumRig rig(isDl, rnti, errorModelType, true);

        // Attempt 1 (NDI=1, RV=0): fails (history 0).
        rig.ReceiveTb(rnti, pid, 1, 0, true, pts.fail2Pass3Db, {120});
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              0u,
                              label << ": attempt 1 must have history size 0");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 0u, label << ": attempt 1 must fail");

        // Attempt 2 (NDI=0, RV=1): combines with attempt 1 (history 1), still below 3-TX cliff.
        rig.ReceiveTb(rnti, pid, 0, 1, true, pts.fail2Pass3Db, {120});
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              1u,
                              label << ": attempt 2 must have history size 1");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 0u, label << ": attempt 2 must still fail");

        // Attempt 3 (NDI=0, RV=2): accumulates attempts 1 & 2 (history 2) -> decodes OK once.
        const uint32_t pktsBeforeA3 = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 2, true, pts.fail2Pass3Db, {120});
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              2u,
                              label << ": attempt 3 must accumulate 2 prior failed TX outputs");
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().tbler,
                              0.0,
                              label << ": 3-way combined attempt 3 must achieve TBLER == 0");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - pktsBeforeA3,
                              1u,
                              label << ": 3-way combined attempt 3 must deliver TB once");

        // Attempt 4 (NDI=0, RV=3, high SNR): must not duplicate-deliver.
        const uint32_t pktsBeforeA4 = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 3, true, pts.highDb, {120});
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - pktsBeforeA4,
                              0u,
                              label << ": attempt 4 after 3-way decode must not re-deliver TB");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              1u,
                              label << ": total delivered packets across 4-tx chain must be 1");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size() + rig.ulHarqFeedbacks.size(),
                              0u,
                              label << ": zero HARQ feedback across 4-attempt blind chain");
    }

    /**
     * Sub-test 3 & 4: Verify duplicate suppression when attempt 1 succeeds (including multi-packet
     * burst, intermediate deep-fade repetition, and subsequent new TBs with NDI=1 clearing both
     * decoded state and stale soft-combining history).
     *
     * @param isDl True for DL (UE RX), false for UL (gNB RX).
     */
    void RunFirstSuccessDedupFadeAndNdiReset(bool isDl)
    {
        const std::string dir = isDl ? "DL" : "UL";
        const auto pts = CalibrateSinrPoints(NrEesmIrT1::GetTypeId());
        NS_TEST_ASSERT_MSG_EQ(pts.okFail1Pass2, true, dir << ": IR calibration failed");

        const uint16_t rnti = 3;
        const uint8_t pid = 9;
        const std::vector<uint32_t> twoPkts = {80, 120};

        BlindHarqSpectrumRig rig(isDl, rnti, NrEesmIrT1::GetTypeId(), true);

        // TB #1 Attempt 1 (NDI=1, high SNR): succeeds and delivers BOTH packets of the burst.
        rig.ReceiveTb(rnti, pid, 1, 0, true, pts.highDb, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              2u,
                              dir << ": TB #1 attempt 1 must deliver all packets in burst");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredBytes,
                              200u,
                              dir << ": TB #1 attempt 1 must deliver exact bytes");

        // TB #1 Attempt 2 (NDI=0, RV=1, high SNR): duplicate suppressed.
        uint32_t before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 1, true, pts.highDb, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << ": TB #1 blind retx 1 must not re-deliver TB");

        // TB #1 Attempt 3 (NDI=0, RV=2, deep fade): fails/skipped; must NOT clear decoded state.
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 2, true, pts.deepFadeDb, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << ": TB #1 deep-fade retx 2 must not deliver");

        // TB #1 Attempt 4 (NDI=0, RV=3, high SNR): must STILL remain suppressed after fade!
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 3, true, pts.highDb, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << ": TB #1 retx 3 after deep-fade retx must stay suppressed");

        // TB #2 Attempt 1 (NDI=1, high SNR) on SAME PID: NDI=1 must clear decoded state and
        // start with empty soft buffer (no pollution from TB #1's deep-fade retx).
        const std::size_t callsBeforeTb2 = rig.spyEm->GetCalls().size();
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 1, 0, true, pts.highDb, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              callsBeforeTb2 + 1,
                              dir << ": new TB #2 (NDI=1) must invoke error model");
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              0u,
                              dir << ": new TB #2 (NDI=1) must start with empty soft buffer");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              2u,
                              dir << ": new TB #2 (NDI=1) on reused PID must be delivered");

        // TB #2 Attempt 2 (NDI=0, RV=1, high SNR): duplicate suppressed again.
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 1, true, pts.highDb, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << ": TB #2 blind retx 1 must be suppressed");

        // TB #3 Attempt 1 (NDI=1, fail1Pass2) fails -> Attempt 2 (NDI=0, fail1Pass2) combines
        // with history == 1 and delivers once.
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 1, 0, true, pts.fail1Pass2Db, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              0u,
                              dir << ": TB #3 attempt 1 must flush history");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << ": TB #3 attempt 1 must fail");

        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 1, true, pts.fail1Pass2Db, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              1u,
                              dir << ": TB #3 attempt 2 must soft-combine with TB #3 attempt 1");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              2u,
                              dir << ": TB #3 attempt 2 must deliver both packets");

        // TB #4 Attempt 1 (NDI=1, fail1Pass2) fails and is abandoned without retx ->
        // TB #5 Attempt 1 (NDI=1, fail1Pass2) on SAME PID must flush TB #4's failed buffer and
        // fail (proving no stale soft-combining leakage across new TBs).
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 1, 0, true, pts.fail1Pass2Db, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << ": TB #4 attempt 1 must fail");

        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 1, 0, true, pts.fail1Pass2Db, twoPkts);
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              0u,
                              dir << ": TB #5 (NDI=1) must flush TB #4 failed soft buffer");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << ": TB #5 (NDI=1) must fail without combining TB #4 history");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              6u,
                              dir << ": cumulative deliveries across TB #1..#5 must be 6 packets");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredBytes,
                              600u,
                              dir << ": cumulative bytes across TB #1..#5 must be 600 bytes");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size() + rig.ulHarqFeedbacks.size(),
                              0u,
                              dir << ": zero HARQ feedback throughout disabled sequence");
    }

    /**
     * Sub-test 5: Verify HARQ state isolation across PIDs (including Rel-17 32-HARQ PID 31) and
     * across multiple UEs (RNTIs) on the same gNB UL receiver.
     */
    void RunPidAndRntiIsolation()
    {
        const auto pts = CalibrateSinrPoints(NrEesmCcT1::GetTypeId());
        NS_TEST_ASSERT_MSG_EQ(pts.okFail1Pass2, true, "CC calibration failed");

        // 5a. DL & UL per-PID isolation (PID 0 interleaved with Rel-17 32-HARQ PID 31).
        for (bool isDl : {true, false})
        {
            const std::string dir = isDl ? "DL" : "UL";
            const uint16_t rnti = 5;
            BlindHarqSpectrumRig rig(isDl, rnti, NrEesmCcT1::GetTypeId(), true);

            // PID 0 succeeds on attempt 1.
            rig.ReceiveTb(rnti, 0, 1, 0, true, pts.highDb, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 1u, dir << ": PID 0 attempt 1 delivered");

            // PID 31 fails on attempt 1 (stores soft-combining state for PID 31).
            uint32_t before = rig.deliveredPackets;
            rig.ReceiveTb(rnti, 31, 1, 0, true, pts.fail1Pass2Db, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                                  0u,
                                  dir << ": PID 31 attempt 1 fails");

            // PID 0 blind retx 1 is suppressed and must not disturb PID 31 soft buffer.
            before = rig.deliveredPackets;
            rig.ReceiveTb(rnti, 0, 0, 1, true, pts.highDb, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                                  0u,
                                  dir << ": PID 0 blind retx must be suppressed");

            // PID 31 blind retx 1 must still see its own history == 1 and deliver once.
            before = rig.deliveredPackets;
            rig.ReceiveTb(rnti, 31, 0, 1, true, pts.fail1Pass2Db, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  1u,
                                  dir << ": PID 31 must keep its soft buffer across PID 0 retx");
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                                  1u,
                                  dir << ": PID 31 blind retx 1 must decode and deliver once");

            // PID 31 blind retx 2 must be suppressed.
            before = rig.deliveredPackets;
            rig.ReceiveTb(rnti, 31, 0, 2, true, pts.highDb, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                                  0u,
                                  dir << ": PID 31 blind retx 2 must be suppressed");
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                                  2u,
                                  dir << ": PID 0 + PID 31 total delivered packets must be 2");
            NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size() + rig.ulHarqFeedbacks.size(),
                                  0u,
                                  dir << ": no HARQ feedback emitted during PID isolation test");
        }

        // 5b. UL multi-UE per-RNTI isolation on the same gNB NrSpectrumPhy and same PID 31.
        {
            const uint8_t sharedPid = 31;
            BlindHarqSpectrumRig rig(false, 0, NrEesmCcT1::GetTypeId(), true);

            // UE 5 PID 31 succeeds on attempt 1.
            rig.ReceiveTb(5, sharedPid, 1, 0, true, pts.highDb, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[5], 1u, "UL UE 5 PID 31 attempt 1 delivered");

            // UE 6 PID 31 fails on attempt 1 (must not inherit UE 5's decoded state).
            rig.ReceiveTb(6, sharedPid, 1, 0, true, pts.fail1Pass2Db, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[6], 0u, "UL UE 6 PID 31 attempt 1 fails");

            // UE 6 PID 31 blind retx 1 must combine (history == 1) and deliver (not suppressed
            // by UE 5's decoded PID 31).
            uint32_t beforeUe6 = rig.deliveredByRnti[6];
            rig.ReceiveTb(6, sharedPid, 0, 1, true, pts.fail1Pass2Db, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  1u,
                                  "UL UE 6 PID 31 must soft-combine independently of UE 5");
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[6] - beforeUe6,
                                  1u,
                                  "UL UE 6 PID 31 retx 1 must not be suppressed by UE 5");

            // UE 5 PID 31 blind retx 1 must still be suppressed.
            uint32_t beforeUe5 = rig.deliveredByRnti[5];
            rig.ReceiveTb(5, sharedPid, 0, 1, true, pts.highDb, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[5] - beforeUe5,
                                  0u,
                                  "UL UE 5 PID 31 blind retx must remain suppressed");

            // UE 6 PID 31 blind retx 2 must now be suppressed.
            beforeUe6 = rig.deliveredByRnti[6];
            rig.ReceiveTb(6, sharedPid, 0, 2, true, pts.highDb, {100});
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[6] - beforeUe6,
                                  0u,
                                  "UL UE 6 PID 31 blind retx 2 must be suppressed");
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[5],
                                  1u,
                                  "UL UE 5 total delivered packets must be 1");
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[6],
                                  1u,
                                  "UL UE 6 total delivered packets must be 1");
            NS_TEST_ASSERT_MSG_EQ(rig.ulHarqFeedbacks.size(),
                                  0u,
                                  "No UL HARQ feedback emitted when disabled");
        }
    }

    /**
     * Sub-test 6: Verify partial HARQ disabling non-regression when feedback-enabled and
     * feedback-disabled HARQ PIDs are interleaved on the same NrSpectrumPhy (DL and UL).
     *
     * @param isDl True for DL (UE RX), false for UL (gNB RX).
     */
    void RunMixedEnabledAndDisabledNonRegression(bool isDl)
    {
        const std::string dir = isDl ? "DL" : "UL";
        const auto pts = CalibrateSinrPoints(NrEesmIrT1::GetTypeId());
        NS_TEST_ASSERT_MSG_EQ(pts.okFail1Pass2, true, dir << ": IR calibration failed");

        const uint16_t rnti = 8;
        const uint8_t enabledPid = 1;
        const uint8_t disabledPid = 2;

        BlindHarqSpectrumRig rig(isDl, rnti, NrEesmIrT1::GetTypeId(), true);

        auto fbCount = [&rig, isDl]() -> std::size_t {
            return isDl ? rig.dlHarqFeedbacks.size() : rig.ulHarqFeedbacks.size();
        };

        // 1. Feedback-enabled PID 1 attempt 1 fails -> emits NACK/NotOk, stores soft buffer.
        rig.ReceiveTb(rnti, enabledPid, 1, 0, false, pts.fail1Pass2Db, {100});
        NS_TEST_ASSERT_MSG_EQ(fbCount(), 1u, dir << ": enabled PID fail must emit feedback");
        if (isDl)
        {
            NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                                  DlHarqInfo::NACK,
                                  "DL enabled PID fail must emit NACK");
            NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqProcessId,
                                  enabledPid,
                                  "DL feedback PID mismatch");
        }
        else
        {
            NS_TEST_ASSERT_MSG_EQ(rig.ulHarqFeedbacks.back().m_receptionStatus,
                                  UlHarqInfo::NotOk,
                                  "UL enabled PID fail must emit NotOk");
            NS_TEST_ASSERT_MSG_EQ(rig.ulHarqFeedbacks.back().m_harqProcessId,
                                  enabledPid,
                                  "UL feedback PID mismatch");
        }

        // 2. Feedback-disabled PID 2 attempt 1 fails -> zero feedback, stores soft buffer.
        rig.ReceiveTb(rnti, disabledPid, 1, 0, true, pts.fail1Pass2Db, {100});
        NS_TEST_ASSERT_MSG_EQ(fbCount(), 1u, dir << ": disabled PID fail must not emit feedback");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 0u, dir << ": no TB decoded yet");

        // 3. Feedback-enabled PID 1 retx 1 combines and succeeds -> emits ACK/Ok, delivers once.
        uint32_t before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, enabledPid, 0, 1, false, pts.fail1Pass2Db, {100});
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              1u,
                              dir << ": enabled PID retx must soft-combine");
        NS_TEST_ASSERT_MSG_EQ(fbCount(), 2u, dir << ": enabled PID retx success must emit ACK");
        if (isDl)
        {
            NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                                  DlHarqInfo::ACK,
                                  "DL enabled PID retx success must emit ACK");
        }
        else
        {
            NS_TEST_ASSERT_MSG_EQ(rig.ulHarqFeedbacks.back().m_receptionStatus,
                                  UlHarqInfo::Ok,
                                  "UL enabled PID retx success must emit Ok");
        }
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              1u,
                              dir << ": enabled PID delivered once");

        // 4. Feedback-disabled PID 2 blind retx 1 combines and succeeds -> zero feedback,
        //    delivers once.
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, disabledPid, 0, 1, true, pts.fail1Pass2Db, {100});
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                              1u,
                              dir << ": disabled PID blind retx must soft-combine");
        NS_TEST_ASSERT_MSG_EQ(fbCount(),
                              2u,
                              dir << ": disabled PID decode must not emit HARQ feedback");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              1u,
                              dir << ": disabled PID delivered once");

        // 5. Feedback-disabled PID 2 blind retx 2 -> duplicate suppressed, zero feedback.
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, disabledPid, 0, 2, true, pts.highDb, {100});
        NS_TEST_ASSERT_MSG_EQ(fbCount(), 2u, dir << ": suppressed blind retx must emit no fb");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << ": disabled PID retx 2 suppressed");

        // 6. Feedback-enabled PID 1 new TB (NDI=1) -> emits ACK/Ok and delivers once.
        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, enabledPid, 1, 0, false, pts.highDb, {100});
        NS_TEST_ASSERT_MSG_EQ(fbCount(), 3u, dir << ": enabled PID new TB must emit ACK");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              1u,
                              dir << ": enabled PID new TB delivered");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              3u,
                              dir << ": total delivered packets across mixed sequence must be 3");
    }

    /**
     * Sub-test 7: Verify native ErrorModelType lazy instantiation path (without SetErrorModel)
     * for both DL and UL blind HARQ combining and deduplication.
     *
     * @param isDl True for DL (UE RX), false for UL (gNB RX).
     */
    void RunNativeErrorModelPath(bool isDl)
    {
        const std::string dir = isDl ? "DL" : "UL";
        const auto pts = CalibrateSinrPoints(NrEesmIrT1::GetTypeId());
        NS_TEST_ASSERT_MSG_EQ(pts.okFail1Pass2, true, dir << ": IR calibration failed");

        const uint16_t rnti = 12;
        const uint8_t pid = 3;
        BlindHarqSpectrumRig rig(isDl, rnti, NrEesmIrT1::GetTypeId(), false);

        rig.ReceiveTb(rnti, pid, 1, 0, true, pts.fail1Pass2Db, {150});
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 0u, dir << " native EM: attempt 1 must fail");

        uint32_t before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 1, true, pts.fail1Pass2Db, {150});
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              1u,
                              dir << " native EM: attempt 2 must soft-combine and deliver once");

        before = rig.deliveredPackets;
        rig.ReceiveTb(rnti, pid, 0, 2, true, pts.highDb, {150});
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets - before,
                              0u,
                              dir << " native EM: attempt 3 must not re-deliver TB");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              1u,
                              dir << " native EM: total delivered packets must be 1");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size() + rig.ulHarqFeedbacks.size(),
                              0u,
                              dir << " native EM: zero HARQ feedback emitted");
    }

    void DoRun() override
    {
        for (bool isDl : {true, false})
        {
            const std::string dir = isDl ? "DL" : "UL";

            // 1. 2-attempt blind HARQ soft combining + duplicate suppression (CC and IR).
            RunTwoAttemptSoftCombiningAndDedup(isDl, NrEesmCcT1::GetTypeId(), dir + " CC");
            RunTwoAttemptSoftCombiningAndDedup(isDl, NrEesmIrT1::GetTypeId(), dir + " IR");

            // 2. 3-attempt blind HARQ soft-combining accumulation + duplicate suppression.
            RunThreeAttemptAccumulation(isDl, NrEesmCcT1::GetTypeId(), dir + " CC 3-tx");
            RunThreeAttemptAccumulation(isDl, NrEesmIrT1::GetTypeId(), dir + " IR 3-tx");

            // 3 & 4. Attempt-1 success multi-packet dedup, deep-fade invariance, and NDI=1 reset.
            RunFirstSuccessDedupFadeAndNdiReset(isDl);

            // 6. Partial HARQ disabling mixed enabled/disabled PIDs non-regression.
            RunMixedEnabledAndDisabledNonRegression(isDl);

            // 7. Native ErrorModelType instantiation path (no spy wrapper).
            RunNativeErrorModelPath(isDl);
        }

        // 5. Per-PID (including 32-HARQ PID 31) and per-RNTI isolation.
        RunPidAndRntiIsolation();
    }
};

// -----------------------------------------------------------------------------
// Case 10: UE-side HD-FDD RF mutual exclusion under TA divergence
//          (3GPP TS 38.213 Sec. 11.1, TS 38.101-5, TR 38.821 Sec. 7.3.1.2)
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Minimal UE PHY SAP user mock for deterministic paired FDD UE PHY HD-FDD unit tests.
 */
class UeHdFddTestPhySapUser : public NrUePhySapUser
{
  public:
    /**
     * Optional callback invoked on every SlotIndication.
     */
    std::function<void(SfnSf)> onSlotIndication;

    void ReceivePhyPdu(Ptr<Packet> p) override
    {
        (void)p;
    }

    void ReceiveControlMessage(Ptr<NrControlMessage> msg) override
    {
        (void)msg;
    }

    void SlotIndication(SfnSf s) override
    {
        if (onSlotIndication)
        {
            onSlotIndication(s);
        }
    }

    uint8_t GetNumHarqProcess() const override
    {
        return 16;
    }
};

/**
 * @ingroup tests
 * @brief No-op UE CPHY SAP user stub preventing null dereference on periodic measurement reports.
 */
class UeHdFddTestCphySapUser : public NrUeCphySapUser
{
  public:
    void RecvMasterInformationBlock(uint16_t cellId,
                                    uint32_t arfcn,
                                    NrRrcSap::MasterInformationBlock mib) override
    {
        (void)cellId;
        (void)arfcn;
        (void)mib;
    }

    void RecvSystemInformationBlockType1(uint16_t cellId,
                                         uint32_t arfcn,
                                         NrRrcSap::SystemInformationBlockType1 sib1) override
    {
        (void)cellId;
        (void)arfcn;
        (void)sib1;
    }

    void ReportUeMeasurements(UeMeasurementsParameters params) override
    {
        (void)params;
    }

    void NotifyOutOfSync() override
    {
    }

    void NotifyInSync() override
    {
    }

    void ResetSyncIndicationCounter() override
    {
    }
};

/**
 * @ingroup tests
 * @brief RAII test rig wiring a real paired DL/UL FDD NrUeNetDevice, NrUePhy pair, and
 *        NrSpectrumPhy pair sharing one HdFddUeRfState for deterministic UE-side HD-FDD testing.
 */
struct UeHdFddPairedPhyRig
{
    static constexpr uint16_t CELL_ID = 1;   ///< Serving cell ID
    static constexpr uint16_t UE_RNTI = 1;   ///< Connected UE RNTI
    static constexpr uint64_t UE_IMSI = 1;   ///< UE IMSI
    static constexpr uint32_t TB_SIZE = 512; ///< DL/UL transport block size in bytes
    static constexpr uint8_t MCS = 10;       ///< Fixed MCS index
    static constexpr uint8_t LCID = 3;       ///< Logical channel ID for NrRadioBearerTag

    UeHdFddTestPhySapUser dlPhySapUser;   ///< DL PHY SAP user stub
    UeHdFddTestPhySapUser ulPhySapUser;   ///< UL PHY SAP user stub
    UeHdFddTestCphySapUser dlCphySapUser; ///< DL CPHY SAP user stub
    UeHdFddTestCphySapUser ulCphySapUser; ///< UL CPHY SAP user stub

    uint32_t ulTxDataCount{0};          ///< Count of UL DATA/MSG3 bursts emitted on TxDataTrace
    uint32_t ulTxCtrlCount{0};          ///< Count of UL CTRL/SRS bursts emitted on TxCtrlTrace
    uint32_t ulSrsTraceCount{0};        ///< Count of SRS messages emitted on UePhyTxedCtrlMsgsTrace
    uint32_t dlRxDataTraceCount{0};     ///< Count of DL DATA receptions firing RxDataTrace
    uint32_t dlDeliveredPackets{0};     ///< Count of DL packets delivered via RxDataEndOkCallback
    std::vector<DlHarqInfo> dlHarqFbs;  ///< Recorded DL HARQ feedback indications

    Ptr<Node> node;                          ///< Host UE node
    Ptr<NrUeNetDevice> ueDev;                ///< Paired DL/UL UE net device
    Ptr<BandwidthPartUe> bwpDl;              ///< BWP 0 (DL)
    Ptr<BandwidthPartUe> bwpUl;              ///< BWP 1 (UL)
    Ptr<MultiModelSpectrumChannel> dlChan;   ///< DL spectrum channel
    Ptr<MultiModelSpectrumChannel> ulChan;   ///< UL spectrum channel
    Ptr<NrUePhy> dlPhy;                      ///< DL BWP UE PHY
    Ptr<NrUePhy> ulPhy;                      ///< UL BWP UE PHY
    Ptr<NrSpectrumPhy> dlSpecPhy;            ///< DL BWP UE SpectrumPhy
    Ptr<NrSpectrumPhy> ulSpecPhy;            ///< UL BWP UE SpectrumPhy
    std::vector<int> dlRbBitmap;             ///< All active RB indices on DL BWP

    /**
     * Construct a paired DL/UL FDD UE PHY/SpectrumPhy rig.
     *
     * @param hdFddEnable True to enable UE-side Half-Duplex FDD enforcement.
     * @param switchGuard Configured UE-side HD-FDD Rx<->Tx switching guard.
     */
    UeHdFddPairedPhyRig(bool hdFddEnable, Time switchGuard)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        node = CreateObject<Node>();
        ueDev = CreateObject<NrUeNetDevice>();
        ueDev->SetNode(node);
        ueDev->SetImsi(UE_IMSI);
        ueDev->SetAttribute("NrUeRrc", PointerValue(CreateObject<NrUeRrc>()));
        ueDev->SetAttribute("NrEpcUeNas", PointerValue(CreateObject<NrEpcUeNas>()));
        ueDev->SetAttribute("NrUeComponentCarrierManager",
                            PointerValue(CreateObject<BwpManagerUe>()));

        dlChan = CreateObject<MultiModelSpectrumChannel>();
        ulChan = CreateObject<MultiModelSpectrumChannel>();

        dlSpecPhy = CreateObject<NrSpectrumPhy>();
        ulSpecPhy = CreateObject<NrSpectrumPhy>();
        dlPhy = CreateObject<NrUePhy>();
        ulPhy = CreateObject<NrUePhy>();

        auto configurePhy = [&](Ptr<NrUePhy> phy,
                                Ptr<NrSpectrumPhy> specPhy,
                                Ptr<MultiModelSpectrumChannel> chan,
                                UeHdFddTestPhySapUser* phyUser,
                                UeHdFddTestCphySapUser* cphyUser,
                                uint8_t bwpId,
                                double freqHz,
                                const std::string& pattern) {
            specPhy->SetIsGnb(false);
            specPhy->InstallPhy(phy);
            specPhy->SetDevice(ueDev);
            specPhy->SetChannel(chan);
            specPhy->SetDataErrorModelEnabled(true);
            specPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
            specPhy->AssignStreams(1);

            phy->InstallSpectrumPhy(specPhy);
            phy->SetDevice(ueDev);
            phy->SetBwpId(bwpId);
            phy->InstallCentralFrequency(freqHz);
            phy->SetNumerology(0);
            phy->GetUeCphySapProvider()->SetDlBandwidth(50); // 5 MHz -> 25 RBs at 15 kHz SCS
            phy->SetNumRbPerRbg(1);
            phy->SetTxPower(23.0);
            phy->SetPattern(pattern);
            phy->SetDlCtrlSyms(1);
            phy->SetUlCtrlSyms(1);
            phy->SetDlAmc(CreateObject<NrAmc>());
            phy->SetCam(CreateObject<NrAlwaysOnAccessManager>());
            phy->SetPhySapUser(phyUser);
            phy->SetUeCphySapUser(cphyUser);
            phy->RegisterToGnb(CELL_ID);
            phy->GetUeCphySapProvider()->SetRnti(UE_RNTI);
            phy->SetHalfDuplexFdd(hdFddEnable);
            phy->SetHdFddSwitchGuard(switchGuard);
        };

        configurePhy(dlPhy,
                     dlSpecPhy,
                     dlChan,
                     &dlPhySapUser,
                     &dlCphySapUser,
                     0,
                     2.0e9,
                     "DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|");
        configurePhy(ulPhy,
                     ulSpecPhy,
                     ulChan,
                     &ulPhySapUser,
                     &ulCphySapUser,
                     1,
                     1.9e9,
                     "UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|");

        bwpDl = CreateObject<BandwidthPartUe>();
        bwpDl->SetPhy(dlPhy);
        bwpDl->SetMac(CreateObject<NrUeMac>());
        bwpUl = CreateObject<BandwidthPartUe>();
        bwpUl->SetPhy(ulPhy);
        bwpUl->SetMac(CreateObject<NrUeMac>());
        // SetCcMap attaches a single shared HdFddUeRfState across paired DL and UL BWPs.
        ueDev->SetCcMap({{0, bwpDl}, {1, bwpUl}});

        // Configure unit noise PSD + SINR chunk processor on DL SpectrumPhy for deterministic
        // high-SNR TB decoding in StartRxData / EndRxData tests.
        Ptr<const SpectrumModel> dlSm = dlPhy->GetSpectrumModel();
        auto noisePsd = Create<SpectrumValue>(dlSm);
        *noisePsd = 1.0;
        dlSpecPhy->SetNoisePowerSpectralDensity(noisePsd);

        Ptr<NrChunkProcessor> dataSinrProc = Create<NrChunkProcessor>();
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, dlSpecPhy));
        dlSpecPhy->AddDataSinrChunkProcessor(dataSinrProc);

        dlRbBitmap.reserve(dlPhy->GetRbNum());
        for (uint32_t rb = 0; rb < dlPhy->GetRbNum(); ++rb)
        {
            dlRbBitmap.push_back(static_cast<int>(rb));
        }

        // Connect observable traces and callbacks.
        ulSpecPhy->TraceConnectWithoutContext(
            "TxDataTrace",
            MakeBoundCallback(+[](UeHdFddPairedPhyRig* rig, Time) { ++rig->ulTxDataCount; }, this));
        ulSpecPhy->TraceConnectWithoutContext(
            "TxCtrlTrace",
            MakeBoundCallback(+[](UeHdFddPairedPhyRig* rig, Time) { ++rig->ulTxCtrlCount; }, this));
        ulPhy->TraceConnectWithoutContext(
            "UePhyTxedCtrlMsgsTrace",
            MakeBoundCallback(
                +[](UeHdFddPairedPhyRig* rig,
                    SfnSf,
                    uint16_t,
                    uint16_t,
                    uint8_t,
                    Ptr<const NrControlMessage> msg) {
                    if (msg && msg->GetMessageType() == NrControlMessage::SRS)
                    {
                        ++rig->ulSrsTraceCount;
                    }
                },
                this));
        dlSpecPhy->TraceConnectWithoutContext(
            "RxDataTrace",
            MakeBoundCallback(
                +[](UeHdFddPairedPhyRig* rig,
                    const SfnSf&,
                    Ptr<const SpectrumValue>,
                    const Time&,
                    uint16_t,
                    uint16_t) { ++rig->dlRxDataTraceCount; },
                this));
        dlSpecPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](UeHdFddPairedPhyRig* rig, const Ptr<Packet>&) { ++rig->dlDeliveredPackets; },
            this));
        dlSpecPhy->SetPhyDlHarqFeedbackCallback(MakeBoundCallback(
            +[](UeHdFddPairedPhyRig* rig, const DlHarqInfo& info) {
                rig->dlHarqFbs.push_back(info);
            },
            this));
    }

    /**
     * RAII destructor: detaches SAP/callback pointers, disposes PHYs and SpectrumPhys, breaks
     * net-device reference cycles, and destroys the Simulator before stack mocks unwind.
     */
    ~UeHdFddPairedPhyRig()
    {
        dlPhySapUser.onSlotIndication = nullptr;
        ulPhySapUser.onSlotIndication = nullptr;
        if (dlSpecPhy)
        {
            dlSpecPhy->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
            dlSpecPhy->SetPhyDlHarqFeedbackCallback(NrSpectrumPhy::NrPhyDlHarqFeedbackCallback());
            dlSpecPhy->SetDevice(nullptr);
            dlSpecPhy->Dispose();
            dlSpecPhy = nullptr;
        }
        if (ulSpecPhy)
        {
            ulSpecPhy->SetDevice(nullptr);
            ulSpecPhy->Dispose();
            ulSpecPhy = nullptr;
        }
        if (dlPhy)
        {
            dlPhy->SetPhySapUser(nullptr);
            dlPhy->SetUeCphySapUser(nullptr);
            dlPhy->SetDevice(nullptr);
            dlPhy->Dispose();
            dlPhy = nullptr;
        }
        if (ulPhy)
        {
            ulPhy->SetPhySapUser(nullptr);
            ulPhy->SetUeCphySapUser(nullptr);
            ulPhy->SetDevice(nullptr);
            ulPhy->Dispose();
            ulPhy = nullptr;
        }
        if (ueDev)
        {
            ueDev->Dispose();
            ueDev = nullptr;
        }
        bwpDl = nullptr;
        bwpUl = nullptr;
        dlChan = nullptr;
        ulChan = nullptr;
        node = nullptr;
        Simulator::Destroy();
    }

    UeHdFddPairedPhyRig(const UeHdFddPairedPhyRig&) = delete;
    UeHdFddPairedPhyRig& operator=(const UeHdFddPairedPhyRig&) = delete;

    /**
     * Count DL HARQ ACK indications collected so far.
     *
     * @return Number of DlHarqInfo::ACK feedbacks.
     */
    uint32_t CountDlHarqAcks() const
    {
        uint32_t count = 0;
        for (const auto& fb : dlHarqFbs)
        {
            if (fb.m_harqStatus == DlHarqInfo::ACK)
            {
                ++count;
            }
        }
        return count;
    }

    /**
     * Queue a UL DATA or MSG3 slot allocation and matching MAC PDU on the UL UE PHY.
     *
     * @param sfn Target UL slot SfnSf.
     * @param ulType DciInfoElementTdma::DATA or DciInfoElementTdma::MSG3.
     * @param symStart Starting OFDM symbol index.
     * @param numSym Number of OFDM symbols.
     */
    void QueueUlDataOrMsg3(const SfnSf& sfn,
                           DciInfoElementTdma::VarTtiType ulType,
                           uint8_t symStart,
                           uint8_t numSym)
    {
        auto dci = std::make_shared<DciInfoElementTdma>(UE_RNTI,
                                                        DciInfoElementTdma::UL,
                                                        symStart,
                                                        numSym,
                                                        MCS,
                                                        1,
                                                        nullptr,
                                                        TB_SIZE,
                                                        1,
                                                        0,
                                                        ulType,
                                                        1,
                                                        0);
        dci->m_rbgBitmask.assign(ulPhy->GetRbNum(), true);

        SlotAllocInfo alloc(sfn);
        alloc.m_varTtiAllocInfo.emplace_back(dci);
        ulPhy->GetPhySapProvider()->SetSlotAllocInfo(alloc);

        Ptr<Packet> pkt = Create<Packet>(100);
        pkt->AddPacketTag(NrRadioBearerTag(UE_RNTI, LCID, 100));
        ulPhy->GetPhySapProvider()->SendMacPdu(pkt, sfn, symStart, UE_RNTI);
    }

    /**
     * Queue a UL SRS allocation on the UL UE PHY.
     *
     * @param sfn Target UL slot SfnSf.
     * @param symStart Starting OFDM symbol index (e.g., 13).
     * @param numSym Number of OFDM symbols (e.g., 1).
     */
    void QueueUlSrs(const SfnSf& sfn, uint8_t symStart, uint8_t numSym)
    {
        auto dci = std::make_shared<DciInfoElementTdma>(UE_RNTI,
                                                        DciInfoElementTdma::UL,
                                                        symStart,
                                                        numSym,
                                                        MCS,
                                                        1,
                                                        nullptr,
                                                        0,
                                                        1,
                                                        0,
                                                        DciInfoElementTdma::SRS,
                                                        1,
                                                        0);
        dci->m_rbgBitmask.assign(ulPhy->GetRbNum(), true);

        SlotAllocInfo alloc(sfn);
        alloc.m_varTtiAllocInfo.emplace_back(dci);
        ulPhy->GetPhySapProvider()->SetSlotAllocInfo(alloc);
    }

    /**
     * Build a high-SNR (30 dB) DL DATA spectrum signal parameter burst for UE_RNTI.
     *
     * @param duration Signal duration.
     * @return Constructed NrSpectrumSignalParametersDataFrame.
     */
    Ptr<NrSpectrumSignalParametersDataFrame> MakeDlDataParams(Time duration) const
    {
        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        Ptr<Packet> pkt = Create<Packet>(100);
        pkt->AddPacketTag(NrRadioBearerTag(UE_RNTI, LCID, 100));
        pb->AddPacket(pkt);

        auto params = Create<NrSpectrumSignalParametersDataFrame>();
        params->duration = duration;
        params->psd = Create<SpectrumValue>(dlPhy->GetSpectrumModel());
        *(params->psd) = 1000.0; // 30 dB SINR vs unit noise PSD -> deterministic TBLER == 0
        params->cellId = CELL_ID;
        params->rnti = UE_RNTI;
        params->packetBurst = pb;
        return params;
    }

    /**
     * Schedule an optional AddExpectedTb followed by StartRx on the DL SpectrumPhy.
     *
     * @param at Wall-clock simulation time of arrival.
     * @param duration DL DATA signal duration.
     * @param armExpectedTb If true, call AddExpectedTb immediately prior to StartRx.
     * @param harqPid HARQ process ID for ExpectedTb.
     * @param sfn Slot identifier for ExpectedTb.
     */
    void ScheduleDlDataRx(Time at,
                          Time duration,
                          bool armExpectedTb,
                          uint8_t harqPid,
                          const SfnSf& sfn)
    {
        auto params = MakeDlDataParams(duration);
        ExpectedTb tb(1,
                      TB_SIZE,
                      MCS,
                      1,
                      UE_RNTI,
                      dlRbBitmap,
                      harqPid,
                      0,
                      true,
                      1,
                      13,
                      sfn,
                      false);
        Simulator::Schedule(at, [this, params, armExpectedTb, tb]() {
            if (armExpectedTb)
            {
                dlSpecPhy->AddExpectedTb(tb);
            }
            dlSpecPhy->StartRx(params);
        });
    }
};

/**
 * @ingroup tests
 * @brief Verify UE-side HD-FDD RF mutual exclusion across UlData, MSG3, UlSrs, StartRxData,
 *        and EndRxData when UE TA diverges from the gNB scheduler's TA estimate
 *        (3GPP TS 38.213 Sec. 11.1, TS 38.101-5, TR 38.821 Sec. 7.3.1.2).
 */
class NrNtnUeSideHdFddTaDivergenceTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnUeSideHdFddTaDivergenceTestCase()
        : TestCase("UE-side HD-FDD enforces UlData, MSG3, UlSrs, StartRxData, and EndRxData "
                   "mutual exclusion under TA divergence "
                   "(TS 38.213 Sec. 11.1, TS 38.101-5, TR 38.821 Sec. 7.3.1.2)")
    {
    }

  private:
    /**
     * Sub-test 1 & 2: Verify NrUePhy::UlData suppresses both PUSCH (DATA) and RACH MSG3 when
     * conflicting with active/recent DL RX, Rx-to-Tx switching guard, or broadcast SIB1, while
     * permitting conflict-free and full-duplex transmissions.
     *
     * @param ulType DciInfoElementTdma::DATA or DciInfoElementTdma::MSG3.
     */
    void RunUlDataOrMsg3Suppression(DciInfoElementTdma::VarTtiType ulType)
    {
        const std::string label = (ulType == DciInfoElementTdma::MSG3) ? "UL MSG3" : "UL DATA";
        const Time guard = MicroSeconds(25);

        // (a) Direct overlap with active/recent DL RX must suppress UL DATA / MSG3.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.dlPhy->RecordHdFddDlRx(MilliSeconds(2), MicroSeconds(2900));
            rig.QueueUlDataOrMsg3(SfnSf(0, 2, 0, 0), ulType, 0, 13);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(3500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulTxDataCount,
                                  0u,
                                  label << " overlapping active DL RX must be suppressed on "
                                           "HD-FDD UE (TS 38.213 Sec. 11.1)");
            NS_TEST_ASSERT_MSG_EQ(
                rig.dlPhy->HasHdFddUlTxConflict(MilliSeconds(2), MicroSeconds(2900)),
                false,
                "Suppressed " << label << " must not record phantom UL TX in HdFddUeRfState");
        }

        // (b) Rx-to-Tx switching guard violation (10 us < 25 us) must suppress UL DATA / MSG3.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.dlPhy->RecordHdFddDlRx(MicroSeconds(2100), MicroSeconds(2990));
            rig.QueueUlDataOrMsg3(SfnSf(0, 3, 0, 0), ulType, 0, 13);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(4500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulTxDataCount,
                                  0u,
                                  label << " violating 25 us Rx-to-Tx switching guard (gap=10 us) "
                                           "must be suppressed on HD-FDD UE");
            NS_TEST_ASSERT_MSG_EQ(
                rig.dlPhy->HasHdFddUlTxConflict(MilliSeconds(3), MicroSeconds(3900)),
                false,
                "Guard-suppressed " << label << " must not record phantom UL TX");
        }

        // (c) Overlap with broadcast DL CTRL (SIB1 at subframe 5 slot 0) on paired DL PHY must
        //     suppress UL DATA / MSG3.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.QueueUlDataOrMsg3(SfnSf(0, 5, 0, 0), ulType, 0, 13);
            rig.dlPhy->ScheduleStartEventLoop(0, 0, 0, 0);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(6500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulTxDataCount,
                                  0u,
                                  label << " overlapping paired DL SIB1 broadcast must be "
                                           "suppressed on HD-FDD UE");
        }

        // (d) Live in-progress DL DATA reception started before UL slot: UL DATA / MSG3 must be
        //     suppressed and DL DATA must still complete cleanly without double-drop.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.dlPhy->ScheduleStartEventLoop(0, 0, 0, 0);
            // Shift UL slot timeline by +500 us (fractional TA offset).
            Simulator::Schedule(MicroSeconds(500),
                                &NrUePhy::ScheduleStartEventLoop,
                                rig.ulPhy,
                                0,
                                0,
                                0,
                                0);
            // DL PDSCH arrives at 2.071 ms .. 2.971 ms (no UL allocation exists yet).
            rig.ScheduleDlDataRx(MicroSeconds(2071),
                                 MicroSeconds(900),
                                 true,
                                 0,
                                 SfnSf(0, 2, 0, 0));
            // Queue UL DATA/MSG3 for UL slot 2 (starts at 2.500 ms, mid-PDSCH) only after DL RX
            // has already begun at 2.071 ms.
            Simulator::Schedule(MicroSeconds(2200), [&rig, ulType]() {
                rig.QueueUlDataOrMsg3(SfnSf(0, 2, 0, 0), ulType, 0, 13);
            });

            Simulator::Stop(MicroSeconds(4000));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulTxDataCount,
                                  0u,
                                  label << " starting mid-PDSCH must be suppressed on HD-FDD UE");
            NS_TEST_ASSERT_MSG_EQ(rig.dlDeliveredPackets,
                                  1u,
                                  "Active DL PDSCH must complete without false double-drop when "
                                  "conflicting "
                                      << label << " is suppressed");
        }

        // (e) Conflict-free UL DATA / MSG3 (50 us > 25 us guard) must transmit and record UL TX.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.dlPhy->RecordHdFddDlRx(MicroSeconds(1100), MicroSeconds(1950));
            rig.QueueUlDataOrMsg3(SfnSf(0, 2, 0, 0), ulType, 0, 13);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(3500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulTxDataCount,
                                  1u,
                                  "Conflict-free " << label
                                                   << " (gap=50 us > 25 us) must transmit");
            NS_TEST_ASSERT_MSG_EQ(
                rig.dlPhy->HasHdFddUlTxConflict(MicroSeconds(2200), MicroSeconds(2500)),
                true,
                "Transmitted " << label << " must be recorded in shared HdFddUeRfState");
        }

        // (f) Full-duplex control (HalfDuplexFdd=false): overlapping UL DATA / MSG3 must transmit.
        {
            UeHdFddPairedPhyRig rig(false, guard);
            rig.dlPhy->RecordHdFddDlRx(MilliSeconds(2), MicroSeconds(2900));
            rig.QueueUlDataOrMsg3(SfnSf(0, 2, 0, 0), ulType, 0, 13);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(3500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulTxDataCount,
                                  1u,
                                  "Full-duplex UE must not suppress overlapping " << label);
        }
    }

    /**
     * Sub-test 3: Verify NrUePhy::UlSrs suppresses UL SRS on active/recent DL RX overlap,
     * Rx-to-Tx switching guard violation, and paired DL broadcast SIB1 conflict, while permitting
     * conflict-free and full-duplex SRS transmissions.
     */
    void RunUlSrsSuppression()
    {
        const Time guard = MicroSeconds(25);

        // (a) Direct overlap with active/recent DL RX must suppress UL SRS.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.dlPhy->RecordHdFddDlRx(MicroSeconds(2500), MilliSeconds(3));
            rig.QueueUlSrs(SfnSf(0, 2, 0, 0), 13, 1);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(3500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulSrsTraceCount,
                                  0u,
                                  "UL SRS overlapping DL RX must not fire UePhyTxedCtrlMsgsTrace");
            NS_TEST_ASSERT_MSG_EQ(rig.ulTxCtrlCount,
                                  0u,
                                  "UL SRS overlapping DL RX must not transmit on UL SpectrumPhy");
            NS_TEST_ASSERT_MSG_EQ(
                rig.dlPhy->HasHdFddUlTxConflict(MicroSeconds(2920), MilliSeconds(3)),
                false,
                "Suppressed UL SRS must not record phantom UL TX in HdFddUeRfState");
        }

        // (b) Rx-to-Tx switching guard violation (DL RX ends 10.5 us before sym 13 SRS at
        //     ~2.9285 ms) must suppress UL SRS.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.dlPhy->RecordHdFddDlRx(MicroSeconds(2100), MicroSeconds(2918));
            rig.QueueUlSrs(SfnSf(0, 2, 0, 0), 13, 1);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(3500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulSrsTraceCount,
                                  0u,
                                  "UL SRS violating 25 us Rx-to-Tx guard must be suppressed");
            NS_TEST_ASSERT_MSG_EQ(rig.ulTxCtrlCount,
                                  0u,
                                  "Guard-suppressed UL SRS must not transmit on UL SpectrumPhy");
            NS_TEST_ASSERT_MSG_EQ(
                rig.dlPhy->HasHdFddUlTxConflict(MicroSeconds(2920), MilliSeconds(3)),
                false,
                "Guard-suppressed UL SRS must not record phantom UL TX");
        }

        // (c) UL SRS at slot 4 sym 13 [4.9285 ms, 5.000 ms] immediately adjacent to SIB1 at
        //     subframe 5 slot 0 [5.000 ms, 5.0714 ms] (0 us < 25 us guard) must be suppressed.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.QueueUlSrs(SfnSf(0, 4, 0, 0), 13, 1);
            rig.dlPhy->ScheduleStartEventLoop(0, 0, 0, 0);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(5500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulSrsTraceCount,
                                  0u,
                                  "UL SRS violating switching guard before paired DL SIB1 must "
                                  "be suppressed");
            NS_TEST_ASSERT_MSG_EQ(rig.ulTxCtrlCount,
                                  0u,
                                  "SIB1-conflicting UL SRS must not transmit on UL SpectrumPhy");
        }

        // (d) Conflict-free UL SRS (DL RX ends at 2.850 ms, gap ~78 us > 25 us) must transmit.
        {
            UeHdFddPairedPhyRig rig(true, guard);
            rig.dlPhy->RecordHdFddDlRx(MilliSeconds(2), MicroSeconds(2850));
            rig.QueueUlSrs(SfnSf(0, 2, 0, 0), 13, 1);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(3500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulSrsTraceCount,
                                  1u,
                                  "Conflict-free UL SRS (gap ~78 us > 25 us) must transmit");
            NS_TEST_ASSERT_MSG_EQ(rig.ulTxCtrlCount,
                                  1u,
                                  "Conflict-free UL SRS must transmit on UL SpectrumPhy");
            NS_TEST_ASSERT_MSG_EQ(
                rig.dlPhy->HasHdFddUlTxConflict(MicroSeconds(2930), MicroSeconds(2990)),
                true,
                "Transmitted UL SRS must be recorded in shared HdFddUeRfState");
        }

        // (e) Full-duplex control (HalfDuplexFdd=false): overlapping UL SRS must transmit.
        {
            UeHdFddPairedPhyRig rig(false, guard);
            rig.dlPhy->RecordHdFddDlRx(MicroSeconds(2500), MilliSeconds(3));
            rig.QueueUlSrs(SfnSf(0, 2, 0, 0), 13, 1);
            rig.ulPhy->ScheduleStartEventLoop(0, 0, 0, 0);

            Simulator::Stop(MicroSeconds(3500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.ulSrsTraceCount,
                                  1u,
                                  "Full-duplex UE must not suppress overlapping UL SRS");
            NS_TEST_ASSERT_MSG_EQ(rig.ulTxCtrlCount,
                                  1u,
                                  "Full-duplex UE must transmit overlapping UL SRS");
        }
    }

    /**
     * Sub-test 4: Verify NrSpectrumPhy::StartRxData rejects DL DATA conflicting with UL TX or
     * Tx-to-Rx switching guard, flushes any stale armed ExpectedTb so a subsequent unscheduled
     * DL burst is never falsely decoded, and cleanly recovers once UL TX + guard clears.
     */
    void RunStartRxDataConflictAndStaleTbCleanup()
    {
        const Time guard = MicroSeconds(25);
        UeHdFddPairedPhyRig rig(true, guard);

        // Record UL TX window [2.000 ms, 2.900 ms] on the shared UE RF state.
        rig.ulPhy->RecordHdFddUlTx(MilliSeconds(2), MicroSeconds(2900));

        // (a) Direct UL TX overlap at StartRxData [2.200 ms, 2.700 ms]: must drop DL DATA.
        rig.ScheduleDlDataRx(MicroSeconds(2200), MicroSeconds(500), true, 0, SfnSf(0, 2, 0, 0));

        // (b) Tx-to-Rx switching guard violation at StartRxData [2.910 ms, 3.410 ms]
        //     (gap = 10 us < 25 us): must drop DL DATA and clear armed ExpectedTb.
        rig.ScheduleDlDataRx(MicroSeconds(2910), MicroSeconds(500), true, 1, SfnSf(0, 3, 0, 0));

        // (c) After UL TX + guard clears (4.000 ms), an unscheduled DL DATA burst (no DCI /
        //     no AddExpectedTb) must NOT decode against stale m_transportBlocks left from (b).
        rig.ScheduleDlDataRx(MilliSeconds(4), MicroSeconds(500), false, 1, SfnSf(0, 4, 0, 0));

        Simulator::Stop(MicroSeconds(4700));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rig.dlRxDataTraceCount,
                              0u,
                              "HD-FDD StartRxData must drop UL-conflicting and stale-TB "
                              "unscheduled DL DATA before RxDataTrace");
        NS_TEST_ASSERT_MSG_EQ(rig.dlDeliveredPackets,
                              0u,
                              "HD-FDD StartRxData must deliver zero packets on UL TX conflict, "
                              "guard violation, or stale ExpectedTb");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFbs.size(),
                              0u,
                              "HD-FDD StartRxData must emit zero DL HARQ feedback for dropped "
                              "or unscheduled DL DATA");
        NS_TEST_ASSERT_MSG_EQ(
            rig.ulPhy->HasHdFddDlRxConflict(MicroSeconds(2200), MicroSeconds(2700)),
            false,
            "Dropped StartRxData must not pollute shared HdFddUeRfState with phantom DL RX");

        // (d) Fresh properly scheduled DL DATA after UL TX + guard clears (5.000 ms) must
        //     decode and deliver cleanly.
        const uint32_t rxTraceBefore = rig.dlRxDataTraceCount;
        const uint32_t deliveredBefore = rig.dlDeliveredPackets;
        const uint32_t acksBefore = rig.CountDlHarqAcks();
        rig.ScheduleDlDataRx(MilliSeconds(5), MicroSeconds(500), true, 2, SfnSf(0, 5, 0, 0));
        Simulator::Stop(MicroSeconds(5700));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rig.dlRxDataTraceCount - rxTraceBefore,
                              1u,
                              "Conflict-free scheduled DL DATA must fire RxDataTrace");
        NS_TEST_ASSERT_MSG_EQ(rig.dlDeliveredPackets - deliveredBefore,
                              1u,
                              "Conflict-free scheduled DL DATA must decode and deliver cleanly");
        NS_TEST_ASSERT_MSG_EQ(rig.CountDlHarqAcks() - acksBefore,
                              1u,
                              "Conflict-free scheduled DL DATA must emit DL HARQ ACK");

        // (e) Pre-queued future UL DATA in UL slot 2 [2.500 ms, 3.429 ms] overlapping live DL
        //     PDSCH [2.071 ms, 2.971 ms]: HD-FDD must execute at most one direction (never both)
        //     and avoid double-dropping both directions.
        {
            UeHdFddPairedPhyRig pairRig(true, guard);
            pairRig.dlPhy->ScheduleStartEventLoop(0, 0, 0, 0);
            Simulator::Schedule(MicroSeconds(500),
                                &NrUePhy::ScheduleStartEventLoop,
                                pairRig.ulPhy,
                                0,
                                0,
                                0,
                                0);
            pairRig.QueueUlDataOrMsg3(SfnSf(0, 2, 0, 0), DciInfoElementTdma::DATA, 0, 13);
            pairRig.ScheduleDlDataRx(MicroSeconds(2071),
                                     MicroSeconds(900),
                                     true,
                                     0,
                                     SfnSf(0, 2, 0, 0));

            Simulator::Stop(MicroSeconds(4000));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(
                pairRig.dlDeliveredPackets > 0 && pairRig.ulTxDataCount > 0,
                false,
                "Pre-queued future UL DATA and overlapping DL PDSCH must never execute "
                "simultaneously on HD-FDD UE");
            NS_TEST_ASSERT_MSG_EQ(
                pairRig.dlDeliveredPackets + pairRig.ulTxDataCount,
                1u,
                "Exactly one of overlapping DL PDSCH or future UL DATA must succeed without "
                "double-drop on HD-FDD UE");
        }
    }

    /**
     * Sub-test 5: Verify NrSpectrumPhy::EndRxData aborts an in-progress DL DATA reception if an
     * UL TX occurs during [m_firstRxStart, rxEnd] or violates the switching guard, delivering
     * zero packets and zero HARQ ACKs while resetting SpectrumPhy state cleanly for subsequent
     * non-conflicting DL receptions.
     */
    void RunEndRxDataMidReceptionAbort()
    {
        const Time guard = MicroSeconds(25);

        // (a) Mid-reception UL TX overlap, (b) tail overlap, (c) Rx-to-Tx guard violation,
        //     (d) stale TB cleanup and clean IDLE recovery.
        {
            UeHdFddPairedPhyRig rig(true, guard);

            // (a) DL DATA [2.000 ms, 2.900 ms] starts cleanly; UL TX [2.400 ms, 2.800 ms]
            //     occurs mid-reception.
            rig.ScheduleDlDataRx(MilliSeconds(2), MicroSeconds(900), true, 0, SfnSf(0, 2, 0, 0));
            Simulator::Schedule(MicroSeconds(2400), [&rig]() {
                rig.ulPhy->RecordHdFddUlTx(MicroSeconds(2400), MicroSeconds(2800));
            });

            // (b) DL DATA [4.000 ms, 4.900 ms] starts cleanly; UL TX [4.850 ms, 5.200 ms]
            //     overlaps the tail before EndRxData at 4.900 ms.
            rig.ScheduleDlDataRx(MilliSeconds(4), MicroSeconds(900), true, 1, SfnSf(0, 4, 0, 0));
            Simulator::Schedule(MicroSeconds(4850), [&rig]() {
                rig.ulPhy->RecordHdFddUlTx(MicroSeconds(4850), MicroSeconds(5200));
            });

            // (c) DL DATA [6.000 ms, 6.900 ms] starts cleanly; UL TX [6.910 ms, 7.200 ms] is
            //     committed before EndRxData (gap = 10 us < 25 us switching guard).
            rig.ScheduleDlDataRx(MilliSeconds(6), MicroSeconds(900), true, 2, SfnSf(0, 6, 0, 0));
            Simulator::Schedule(MicroSeconds(6800), [&rig]() {
                rig.ulPhy->RecordHdFddUlTx(MicroSeconds(6910), MicroSeconds(7200));
            });

            // (d1) Unscheduled DL DATA at 8.000 ms after abort must not decode stale TB.
            rig.ScheduleDlDataRx(MilliSeconds(8), MicroSeconds(500), false, 2, SfnSf(0, 8, 0, 0));

            Simulator::Stop(MicroSeconds(8700));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.dlDeliveredPackets,
                                  0u,
                                  "HD-FDD EndRxData must not deliver DL DATA when UL TX "
                                  "overlaps or violates switching guard during reception");
            NS_TEST_ASSERT_MSG_EQ(rig.CountDlHarqAcks(),
                                  0u,
                                  "HD-FDD EndRxData must not emit DL HARQ ACK for a reception "
                                  "aborted by UL TX conflict");

            // (d2) Fresh conflict-free DL DATA at 9.000 ms must decode cleanly, verifying
            //      EndRxData returned NrSpectrumPhy to IDLE and flushed internal state.
            const uint32_t deliveredBefore = rig.dlDeliveredPackets;
            const uint32_t acksBefore = rig.CountDlHarqAcks();
            rig.ScheduleDlDataRx(MilliSeconds(9), MicroSeconds(500), true, 3, SfnSf(0, 9, 0, 0));
            Simulator::Stop(MicroSeconds(9700));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.dlDeliveredPackets - deliveredBefore,
                                  1u,
                                  "NrSpectrumPhy must recover cleanly to IDLE after HD-FDD "
                                  "EndRxData abort and decode subsequent conflict-free DL DATA");
            NS_TEST_ASSERT_MSG_EQ(rig.CountDlHarqAcks() - acksBefore,
                                  1u,
                                  "Subsequent conflict-free DL DATA after EndRxData abort must "
                                  "emit DL HARQ ACK");
        }

        // (e) Full-duplex control (HalfDuplexFdd=false): mid-reception UL TX must not abort DL.
        {
            UeHdFddPairedPhyRig rig(false, guard);
            rig.ScheduleDlDataRx(MilliSeconds(2), MicroSeconds(900), true, 0, SfnSf(0, 2, 0, 0));
            Simulator::Schedule(MicroSeconds(2400), [&rig]() {
                rig.ulPhy->RecordHdFddUlTx(MicroSeconds(2400), MicroSeconds(2800));
            });

            Simulator::Stop(MicroSeconds(3200));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(rig.dlDeliveredPackets,
                                  1u,
                                  "Full-duplex UE EndRxData must decode DL DATA concurrently "
                                  "with UL TX");
            NS_TEST_ASSERT_MSG_EQ(rig.CountDlHarqAcks(),
                                  1u,
                                  "Full-duplex UE EndRxData must emit DL HARQ ACK");
        }
    }

    /**
     * Sub-test 6: Live end-to-end LEO 682 km paired FDD NTN HD-FDD link where the gNB's cached
     * TA estimate diverges by 2.0 ms from the UE's actual TA (true TA ~4.5 ms vs stale gNB TA
     * ~2.5 ms). Even though the diverged gNB scheduler actively co-schedules TA-shifted
     * conflicting DL and UL slots (including UL DATA, UL SRS, and UL CTRL), UE-side HD-FDD must
     * enforce zero UE wall-clock RX/TX overlap and >= 10 us switching guard while keeping both
     * DL and UL UDP flows alive.
     */
    void RunE2eLiveNtnTaDivergence()
    {
        HdFddTraceCollector collector;
        collector.auditStart = Seconds(0.24);
        std::vector<HdFddUeInterval> allUlCtrlTxIntervals;
        bool taDivergenceApplied = false;
        HdFddSimDestroyGuard simGuard;

        // 682 km LEO (~4.50 ms RTT, fractional TA) with HD-FDD enabled and UL SRS active.
        auto s = BuildFddNtnLink(682000.0, false, false, false, true);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));

        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(1))
            ->SetAttribute("EnableSrsInUlSlots", BooleanValue(true));

        // Prevent automatic post-attach NTN TA reports from immediately correcting the injected
        // stale gNB TA estimate during the audited divergence window.
        ueDev->GetPhy(1)->SetAttribute("NtnTaReportPeriod", TimeValue(Seconds(0)));
        ueDev->GetPhy(1)->SetAttribute("NtnTaReportThreshold", TimeValue(Seconds(10)));

        collector.Connect(gnbDev, ueDev, s.ueTa);

        // Also capture every physical UL CTRL/SRS transmission via UL SpectrumPhy TxCtrlTrace.
        ueDev->GetPhy(1)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "TxCtrlTrace",
            MakeBoundCallback(
                +[](std::vector<HdFddUeInterval>* out, Time startT, Time duration) {
                    const Time now = Simulator::Now();
                    if (now < startT)
                    {
                        return;
                    }
                    out->push_back({now, now + duration, "UL_CTRL_ALL"});
                },
                &allUlCtrlTxIntervals,
                collector.auditStart));

        // After RRC attach and initial NTN_TA_REPORT, perturb gNB's cached UE TA estimate by
        // -2.0 ms so gNB schedules UL slots n+4 and n+5 alongside DL slot n, forcing both
        // temporal overlap orderings at the UE antenna while UE stays UL-synced at true TA.
        Simulator::Schedule(Seconds(0.22), [gnbDev, ueDev, &taDivergenceApplied]() {
            const uint16_t rnti = ueDev->GetRrc()->GetRnti();
            auto taMap = gnbDev->GetMac(0)->GetSharedUeTaMap();
            if (rnti > 0 && taMap)
            {
                auto it = taMap->find(rnti);
                if (it != taMap->end() && it->second.hasReport &&
                    it->second.reportedTa > MilliSeconds(2))
                {
                    it->second.reportedTa -= MilliSeconds(2);
                    taDivergenceApplied = true;
                }
            }
        });

        const uint16_t dlPort = 8400;
        const uint16_t ulPort = 8401;
        PacketSinkHelper dlSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSink("ns3::UdpSocketFactory",
                                InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSink.Install(s.ueNodes.Get(0));
        auto ulSinkApps = ulSink.Install(s.remoteHost);
        dlSinkApps.Start(Seconds(0.1));
        dlSinkApps.Stop(Seconds(0.85));
        ulSinkApps.Start(Seconds(0.1));
        ulSinkApps.Stop(Seconds(0.85));

        UdpClientHelper dlClient(s.ueIpIface.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(300));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(3)));
        dlClient.SetAttribute("PacketSize", UintegerValue(500));
        auto dlClientApps = dlClient.Install(s.remoteHost);
        dlClientApps.Start(Seconds(0.24));
        dlClientApps.Stop(Seconds(0.74));

        UdpClientHelper ulClient(s.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(300));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(3)));
        ulClient.SetAttribute("PacketSize", UintegerValue(500));
        auto ulClientApps = ulClient.Install(s.ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.24));
        ulClientApps.Stop(Seconds(0.74));

        Simulator::Stop(Seconds(0.85));
        Simulator::Run();

        const uint16_t rnti = ueDev->GetRrc()->GetRnti();
        NS_TEST_ASSERT_MSG_GT(rnti, 0u, "UE must attach in E2E TA-divergence HD-FDD test");
        NS_TEST_ASSERT_MSG_EQ(taDivergenceApplied,
                              true,
                              "gNB cached UE TA estimate must be perturbed post-attach");

        uint32_t gnbFloorConflicts = 0;
        uint32_t gnbCeilConflicts = 0;
        CountTaShiftedGnbSlotConflicts(collector.dlGnbSlots,
                                       collector.ulGnbSlots,
                                       gnbDev->GetPhy(0)->GetSlotPeriod(),
                                       gnbFloorConflicts,
                                       gnbCeilConflicts);
        NS_TEST_ASSERT_MSG_GT(gnbFloorConflicts + gnbCeilConflicts,
                              0u,
                              "Diverged gNB TA estimate must force conflicting DL/UL gNB slot "
                              "co-scheduling so UE-side HD-FDD enforcement is actively exercised");

        const uint64_t dlRx = DynamicCast<PacketSink>(dlSinkApps.Get(0))->GetTotalRx();
        const uint64_t ulRx = DynamicCast<PacketSink>(ulSinkApps.Get(0))->GetTotalRx();
        NS_TEST_ASSERT_MSG_GT(dlRx,
                              0u,
                              "HD-FDD UE under TA divergence must continue receiving DL traffic");
        NS_TEST_ASSERT_MSG_GT(ulRx,
                              0u,
                              "HD-FDD UE under TA divergence must continue delivering UL traffic");
        NS_TEST_ASSERT_MSG_GT(collector.dlDataIntervals.size(),
                              0u,
                              "HD-FDD UE under TA divergence must record DL DATA receptions");
        NS_TEST_ASSERT_MSG_GT(collector.ulDataIntervals.size(),
                              0u,
                              "HD-FDD UE under TA divergence must record UL DATA transmissions");

        std::vector<HdFddUeInterval> allTx = collector.GetAllTxIntervals();
        allTx.insert(allTx.end(), allUlCtrlTxIntervals.begin(), allUlCtrlTxIntervals.end());

        const auto audit =
            AuditHdFddUeIntervals(collector.GetAllRxIntervals(), allTx, MicroSeconds(10));
        NS_TEST_ASSERT_MSG_EQ(audit.overlapCount,
                              0u,
                              "UE-side HD-FDD must prevent ALL simultaneous UL TX "
                              "(DATA/SRS/CTRL) and DL RX (DATA/CTRL) when UE TA diverges from "
                              "gNB estimate");
        NS_TEST_ASSERT_MSG_EQ(audit.guardViolationCount,
                              0u,
                              "UE-side HD-FDD must maintain >= 10 us Rx<->Tx switching guard "
                              "under TA divergence (min gap="
                                  << audit.minGap.As(Time::US) << ")");
    }

    void DoRun() override
    {
        RunUlDataOrMsg3Suppression(DciInfoElementTdma::DATA);
        RunUlDataOrMsg3Suppression(DciInfoElementTdma::MSG3);
        RunUlSrsSuppression();
        RunStartRxDataConflictAndStaleTbCleanup();
        RunEndRxDataMidReceptionAbort();
        RunE2eLiveNtnTaDivergence();
    }
};

/**
 * @ingroup tests
 * @brief Standalone NR conformance test for MIMO CSI feedback (MimoSignalChunk) feeder-link SNR
 *        cascade across PDSCH MIMO, TX-only feeder config, CSI-RS/CSI-IM combinations,
 *        AlphaCovMat averaging, and the non-PmSearch TriggerDlCqiGeneration fallback path.
 *
 * References: 3GPP TR 38.811 Sec. 6.1.2, TR 38.821 Sec. 6.1.1, TS 38.214 Sec. 5.2.2.1.
 */
class NrNtnMimoCsiFeederCascadeTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnMimoCsiFeederCascadeTestCase()
        : TestCase("Standalone NR MIMO CSI feeder-link SNR cascade across all feedback modes")
    {
    }

  private:
    /**
     * RAII guard destroying simulator state before local trace targets unwind.
     */
    struct SimDestroyGuard
    {
        /**
         * Destroy simulator state on scope exit.
         */
        ~SimDestroyGuard()
        {
            Simulator::Destroy();
        }
    };

    /**
     * Where fixed feeder SNR is attached in standalone tests.
     */
    enum class FeederAttachPoint
    {
        NONE,    ///< Regenerative / no feeder cascade
        UE_RX,   ///< UE DL NrSpectrumPhy::SetFixedFeederSnrLinear
        GNB_TX   ///< gNB DL NrSpectrumPhy::SetFixedFeederSnrLinear only
    };

    /**
     * Steady-state telemetry collected for one standalone MIMO CSI run.
     */
    struct RunMetrics
    {
        uint32_t cqiCount{0};          ///< Steady-state CqiFeedbackTrace samples
        double wbCqiSum{0.0};          ///< Sum of reported wideband CQI indices
        uint32_t tbTotal{0};           ///< Steady-state decoded DL TBs
        uint32_t initTbTotal{0};       ///< Steady-state initial-TX (rv == 0) TBs
        uint32_t initTbCorrupt{0};     ///< Steady-state corrupted initial-TX TBs
        double schedMcsSum{0.0};       ///< Sum of gNB-scheduled MCS across TBs
        double tblerSum{0.0};          ///< Sum of error-model TBLER across TBs
        double decodedSinrDbSum{0.0};  ///< Sum of decoded post-EQ SINR [dB]
        uint32_t decodedSinrCount{0};  ///< Count of positive decoded SINR samples
        double csiSinrDbSum{0.0};      ///< Sum of active-RB CSI SINR [dB] (no-PmSearch path)
        uint32_t csiSinrCount{0};      ///< Count of paired CSI SINR samples
        uint64_t steadyRxBytes{0};     ///< UDP payload bytes delivered during audit window
        uint32_t numRbs{52};           ///< DL BWP RB count
        bool pmSearchIsNull{false};    ///< True when NrUePhy::GetPmSearch() is nullptr

        /**
         * @return Mean reported wideband CQI index.
         */
        double AvgWbCqi() const
        {
            return (cqiCount > 0) ? (wbCqiSum / static_cast<double>(cqiCount)) : -1.0;
        }

        /**
         * @return Mean gNB-scheduled DL MCS.
         */
        double AvgSchedMcs() const
        {
            return (tbTotal > 0) ? (schedMcsSum / static_cast<double>(tbTotal)) : -1.0;
        }

        /**
         * @return Mean error-model TBLER.
         */
        double AvgTbler() const
        {
            return (tbTotal > 0) ? (tblerSum / static_cast<double>(tbTotal)) : 1.0;
        }

        /**
         * @return Empirical initial-TX (rv == 0) BLER.
         */
        double InitTxBler() const
        {
            return (initTbTotal > 0)
                       ? (static_cast<double>(initTbCorrupt) / static_cast<double>(initTbTotal))
                       : 1.0;
        }

        /**
         * @return Mean decoded post-EQ SINR [dB].
         */
        double AvgDecodedSinrDb() const
        {
            return (decodedSinrCount > 0)
                       ? (decodedSinrDbSum / static_cast<double>(decodedSinrCount))
                       : -999.0;
        }

        /**
         * @return Mean active-RB CSI SINR [dB] for the non-PmSearch path.
         */
        double AvgCsiSinrDb() const
        {
            return (csiSinrCount > 0) ? (csiSinrDbSum / static_cast<double>(csiSinrCount)) : -999.0;
        }
    };

    /**
     * Compute TS 38.214 Table 5.2.2.1-2 (NrEesmIrT1) reference wideband CQI and MCS for flat
     * single-layer linear SINR.
     *
     * @param linearSinr Flat per-RB linear SINR.
     * @param numRbs Number of resource blocks.
     * @return Pair of (wbCqi, mcs).
     */
    static std::pair<uint8_t, uint8_t> ComputeRefCqiMcs(double linearSinr, size_t numRbs)
    {
        Ptr<NrAmc> amc = CreateObject<NrAmc>();
        amc->SetDlMode();
        amc->SetErrorModelType(NrEesmIrT1::GetTypeId());
        NrSinrMatrix sinrMat(1, numRbs);
        for (size_t rb = 0; rb < numRbs; ++rb)
        {
            sinrMat(0, rb) = linearSinr;
        }
        const auto mcsParams = amc->GetMaxMcsParams(sinrMat, 4);
        return {mcsParams.wbCqi, mcsParams.mcs};
    }

    /**
     * Run a standalone 600 km LEO FDD NTN MIMO link (no contrib/aerospace dependency).
     *
     * @param csiFeedbackFlags Bitmask of CsiFeedbackFlag values.
     * @param attachPoint Where to attach fixed feeder SNR.
     * @param feederSnrLinear Linear feeder SNR (0 = disabled).
     * @param dualPol2x2 True for 2-port dual-polarized antennas, false for 1x1 single-port.
     * @param rankLimit Maximum MIMO rank limit.
     * @param alphaCovMat NrUePhy::AlphaCovMat moving average factor.
     * @param bypassPmSearch True to leave NrUePhy::m_pmSearch null on 1x1 MIMO chunks.
     * @param satElementGainDb Satellite antenna element gain [dBi].
     * @param ueElementGainDb UE antenna element gain [dBi].
     * @param uniformBwPower True to use UniformPowerAllocBw (constant per-RB PSD).
     * @return Collected steady-state CSI, BLER, SINR, and UDP delivery metrics.
     */
    RunMetrics RunStandaloneMimoLink(uint8_t csiFeedbackFlags,
                                     FeederAttachPoint attachPoint,
                                     double feederSnrLinear,
                                     bool dualPol2x2,
                                     uint8_t rankLimit = 2,
                                     double alphaCovMat = 1.0,
                                     bool bypassPmSearch = false,
                                     double satElementGainDb = 45.0,
                                     double ueElementGainDb = 35.0,
                                     bool uniformBwPower = false)
    {
        const Time auditStart = MilliSeconds(350);
        const Time simStop = MilliSeconds(800);

        RunMetrics m;
        uint64_t rxAtAuditStart = 0;
        Time lastDlDataSinrTime = Time::Min();
        double lastDlDataSinrRaw = 0.0;
        SimDestroyGuard simGuard;

        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        const double satAltM = 600000.0;
        const double approxRttSec = 2.0 * satAltM / nr_ntn::SPEED_OF_LIGHT_MPS;
        const uint32_t kOffset = NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(
            Seconds(approxRttSec * 1.25),
            MilliSeconds(1),
            4);

        Config::SetDefault("ns3::NrGnbRrc::ConnectionRequestTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::ConnectionSetupTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrUeRrc::T300", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrUeRrc::NtnRachLockOffset", TimeValue(Seconds(1)));

        NodeContainer gnbNodes;
        gnbNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        Ptr<LeoCircularOrbitMobilityModel> satMob = CreateObject<LeoCircularOrbitMobilityModel>();
        satMob->SetAttribute("Altitude", DoubleValue(satAltM / 1000.0));
        satMob->SetAttribute("Inclination", DoubleValue(53.0));
        satMob->SetAttribute("Resolution", TimeValue(Seconds(0)));
        satMob->SetAttribute("EarthRotationPeriod", TimeValue(Seconds(nr_ntn::SIDEREAL_DAY_SECONDS)));
        gnbNodes.Get(0)->AggregateObject(satMob);
        satMob->SetPosition(Vector(0.0, 0.0, 0.0));

        const Vector satGeo = satMob->GetGeographicPosition();
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo bandDl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.0e9, 10e6, 1));
        OperationBandInfo bandUl = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(1.9e9, 10e6, 1));

        Ptr<ConstantSpeedPropagationDelayModel> delayModel =
            CreateObject<ConstantSpeedPropagationDelayModel>();
        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        chHelper->SetPropagationDelayModel(delayModel);
        chHelper->AssignChannelsToBands({bandDl, bandUl});
        auto allBwps = CcBwpCreator::GetAllBwps({bandDl, bandUl});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(false));
        nrHelper->SetAttribute("CsiFeedbackFlags", UintegerValue(csiFeedbackFlags));
        nrHelper->SetDlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetUlErrorModel("ns3::NrEesmIrT1");
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("FixedMcsDl", BooleanValue(false));
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(kOffset + 32));
        nrHelper->SetGnbMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbMacAttribute("RaResponseWindowSize", UintegerValue(40));
        nrHelper->SetUeMacAttribute("NumHarqProcess", UintegerValue(32));
        nrHelper->SetGnbPhyAttribute("CsiRsPeriodicity", UintegerValue(10));
        nrHelper->SetUePhyAttribute("AlphaCovMat", DoubleValue(alphaCovMat));
        nrHelper->SetUePhyAttribute("WbPmiUpdateInterval", TimeValue(MilliSeconds(10)));
        nrHelper->SetUePhyAttribute("SbPmiUpdateInterval", TimeValue(MilliSeconds(2)));

        if (!bypassPmSearch)
        {
            NrHelper::MimoPmiParams mimoParams;
            mimoParams.pmSearchMethod = "ns3::NrPmSearchFull";
            mimoParams.fullSearchCb = "ns3::NrCbTwoPort";
            mimoParams.rankLimit = rankLimit;
            mimoParams.subbandSize = 4;
            nrHelper->SetupMimoPmi(mimoParams);
        }

        nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetGnbAntennaAttribute("IsDualPolarized", BooleanValue(dualPol2x2));
        nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetGnbAntennaAttribute("NumHorizontalPorts", UintegerValue(1));
        nrHelper->SetGnbAntennaAttribute("NumVerticalPorts", UintegerValue(1));
        nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(CreateObjectWithAttributes<IsotropicAntennaModel>(
                "Gain",
                DoubleValue(satElementGainDb))));

        nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetUeAntennaAttribute("IsDualPolarized", BooleanValue(dualPol2x2));
        nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumHorizontalPorts", UintegerValue(1));
        nrHelper->SetUeAntennaAttribute("NumVerticalPorts", UintegerValue(1));
        nrHelper->SetUeAntennaAttribute(
            "AntennaElement",
            PointerValue(CreateObjectWithAttributes<IsotropicAntennaModel>(
                "Gain",
                DoubleValue(ueElementGainDb))));

        auto gnbDevs = nrHelper->InstallGnbDevice(gnbNodes, allBwps);
        auto ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);

        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        gnbDev->GetPhy(0)->SetAttribute("Numerology", UintegerValue(0));
        gnbDev->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDev->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
        gnbDev->GetPhy(0)->SetTxPower(46.0);
        if (uniformBwPower)
        {
            gnbDev->GetPhy(0)->SetPowerAllocationType(
                NrSpectrumValueHelper::UNIFORM_POWER_ALLOCATION_BW);
        }
        gnbDev->GetPhy(1)->SetAttribute("Numerology", UintegerValue(0));
        gnbDev->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbDev->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
        ueDev->GetPhy(0)->SetTxPower(45.0);
        ueDev->GetPhy(1)->SetTxPower(45.0);

        if (attachPoint == FeederAttachPoint::UE_RX && feederSnrLinear > 0.0)
        {
            ueDev->GetPhy(0)->GetSpectrumPhy()->SetFixedFeederSnrLinear(feederSnrLinear);
        }
        else if (attachPoint == FeederAttachPoint::GNB_TX && feederSnrLinear > 0.0)
        {
            gnbDev->GetPhy(0)->GetSpectrumPhy()->SetFixedFeederSnrLinear(feederSnrLinear);
        }

        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(ueMob);
        ueTa->SetSatelliteMobility(satMob);
        ueTa->SetPropagationDelayModel(delayModel);
        ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);
        ueDev->GetPhy(1)->SetNtnTimingAdvance(ueTa);

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
        InternetStackHelper internet;
        internet.Install(ueNodes);
        auto ueIp = epcHelper->AssignUeIpv4Address(ueDevs);

        if (bypassPmSearch)
        {
            // Keep MIMO chunk callbacks already wired during InstallUeDevice, while preventing
            // RegisterUeAtGnb() from attaching an NrPmSearch so TriggerDlCqiGeneration() runs
            // its non-PmSearch fallback branch.
            nrHelper->SetAttribute("CsiFeedbackFlags", UintegerValue(CQI_PDSCH_SISO));
        }
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        m.pmSearchIsNull = (ueDev->GetPhy(0)->GetPmSearch() == nullptr);

        ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "CqiFeedbackTrace",
            MakeBoundCallback(
                +[](RunMetrics* out,
                    Time startT,
                    uint16_t,
                    uint8_t wbCqi,
                    uint8_t,
                    uint8_t) {
                    if (Simulator::Now() < startT)
                    {
                        return;
                    }
                    ++out->cqiCount;
                    out->wbCqiSum += static_cast<double>(wbCqi);
                },
                &m,
                auditStart));

        ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "DlDataSinr",
            MakeBoundCallback(
                +[](Time* lastT,
                    double* lastSinr,
                    uint16_t,
                    uint16_t,
                    double avgSinr,
                    uint16_t) {
                    *lastT = Simulator::Now();
                    *lastSinr = avgSinr;
                },
                &lastDlDataSinrTime,
                &lastDlDataSinrRaw));

        ueDev->GetPhy(0)->GetSpectrumPhy()->TraceConnectWithoutContext(
            "RxPacketTraceUe",
            MakeBoundCallback(
                +[](RunMetrics* out,
                    Time startT,
                    Time* lastSinrT,
                    double* lastSinrRaw,
                    RxPacketTraceParams p) {
                    const Time now = Simulator::Now();
                    if (now < startT)
                    {
                        return;
                    }
                    ++out->tbTotal;
                    if (p.m_rv == 0)
                    {
                        ++out->initTbTotal;
                        if (p.m_corrupt)
                        {
                            ++out->initTbCorrupt;
                        }
                    }
                    out->schedMcsSum += static_cast<double>(p.m_mcs);
                    out->tblerSum += p.m_tbler;
                    if (p.m_sinr > 0.0)
                    {
                        out->decodedSinrDbSum += 10.0 * std::log10(p.m_sinr);
                        ++out->decodedSinrCount;
                    }
                    if (*lastSinrT == now && *lastSinrRaw > 0.0 && p.m_rbAssignedNum > 0 &&
                        out->numRbs > 0)
                    {
                        const double activeRbSinr =
                            (*lastSinrRaw) *
                            (static_cast<double>(out->numRbs) /
                             static_cast<double>(p.m_rbAssignedNum));
                        out->csiSinrDbSum += 10.0 * std::log10(activeRbSinr);
                        ++out->csiSinrCount;
                    }
                },
                &m,
                auditStart,
                &lastDlDataSinrTime,
                &lastDlDataSinrRaw));

        const uint16_t port = 9450;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), port));
        auto sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.1));
        sinkApps.Stop(simStop);
        Ptr<PacketSink> sink = DynamicCast<PacketSink>(sinkApps.Get(0));

        UdpClientHelper client(ueIp.GetAddress(0), port);
        client.SetAttribute("MaxPackets", UintegerValue(500));
        client.SetAttribute("Interval", TimeValue(MilliSeconds(4)));
        client.SetAttribute("PacketSize", UintegerValue(500));
        auto clientApps = client.Install(remoteHost);
        clientApps.Start(MilliSeconds(180));
        clientApps.Stop(MilliSeconds(760));

        Simulator::Schedule(MilliSeconds(10), [&m, gnbDev]() {
            m.numRbs = gnbDev->GetPhy(0)->GetRbNum();
        });
        Simulator::Schedule(auditStart, [&rxAtAuditStart, sink]() {
            rxAtAuditStart = sink->GetTotalRx();
        });

        Simulator::Stop(simStop);
        Simulator::Run();

        if (m.numRbs == 0)
        {
            m.numRbs = gnbDev->GetPhy(0)->GetRbNum();
        }
        const uint64_t totalRx = sink->GetTotalRx();
        m.steadyRxBytes = (totalRx >= rxAtAuditStart) ? (totalRx - rxAtAuditStart) : 0;
        return m;
    }

    /**
     * Sub-test 1: Standalone CQI_PDSCH_MIMO across regenerative, 12 dB, and 4 dB feeder SNR
     *             (including Rank-1 single-vs-double-cascade accuracy check).
     */
    void RunPdschMimoMultiSnrCascade()
    {
        const double feeder12DbLin = std::pow(10.0, 12.0 / 10.0);
        const RunMetrics regen =
            RunStandaloneMimoLink(CQI_PDSCH_MIMO, FeederAttachPoint::NONE, 0.0, true, 2);
        const RunMetrics med12Db =
            RunStandaloneMimoLink(CQI_PDSCH_MIMO, FeederAttachPoint::UE_RX, feeder12DbLin, true, 2);
        const RunMetrics low4Db =
            RunStandaloneMimoLink(CQI_PDSCH_MIMO, FeederAttachPoint::UE_RX, 2.5, true, 2);

        NS_TEST_ASSERT_MSG_GT(regen.cqiCount, 5u, "Regenerative MIMO must report CQI");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(regen.AvgWbCqi(),
                                    12.0,
                                    "Regenerative 2x2 MIMO link must report high CQI");
        NS_TEST_ASSERT_MSG_GT(med12Db.cqiCount, 5u, "12 dB feeder MIMO must report CQI");
        NS_TEST_ASSERT_MSG_GT(low4Db.cqiCount, 5u, "4 dB feeder MIMO must report CQI");

        NS_TEST_ASSERT_MSG_GT(med12Db.numRbs, 0u, "DL BWP must have positive RB count");
        const auto [refCqi12, refMcs12] = ComputeRefCqiMcs(feeder12DbLin, med12Db.numRbs);
        const auto [refCqi4, refMcs4] = ComputeRefCqiMcs(2.5, low4Db.numRbs);
        NS_TEST_ASSERT_MSG_GT(refCqi4, 0u, "Reference CQI at 4 dB feeder SNR must be > 0");
        NS_TEST_ASSERT_MSG_GT(refCqi12, refCqi4, "Reference CQI at 12 dB must exceed 4 dB");

        NS_TEST_ASSERT_MSG_LT_OR_EQ(med12Db.AvgWbCqi(),
                                    static_cast<double>(refCqi12) + 1.0,
                                    "12 dB feeder SNR must cap PDSCH MIMO CQI");
        NS_TEST_ASSERT_MSG_LT(med12Db.AvgWbCqi(),
                              regen.AvgWbCqi() - 1.0,
                              "12 dB feeder SNR must reduce CQI below regenerative baseline");
        NS_TEST_ASSERT_MSG_GT(med12Db.AvgWbCqi(),
                              low4Db.AvgWbCqi() + 1.0,
                              "12 dB feeder SNR must yield higher CQI than 4 dB feeder SNR");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(med12Db.InitTxBler(),
                                    0.25,
                                    "12 dB feeder PDSCH MIMO must maintain low DL BLER");
        NS_TEST_ASSERT_MSG_GT(med12Db.steadyRxBytes,
                              8000u,
                              "12 dB feeder PDSCH MIMO must deliver steady-state DL bytes");

        NS_TEST_ASSERT_MSG_LT_OR_EQ(low4Db.AvgWbCqi(),
                                    static_cast<double>(refCqi4) + 1.0,
                                    "4 dB feeder SNR must cap PDSCH MIMO CQI (avgWbCqi="
                                        << low4Db.AvgWbCqi() << ", refCqi4=" << +refCqi4 << ")");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(low4Db.AvgWbCqi(),
                                    1.0,
                                    "4 dB feeder PDSCH MIMO CQI must remain >= 1");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(low4Db.AvgSchedMcs(),
                                    static_cast<double>(refMcs4) + 2.0,
                                    "4 dB feeder scheduled DL MCS must not overshoot");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(low4Db.InitTxBler(),
                                    0.25,
                                    "4 dB feeder PDSCH MIMO must not collapse to 100% DL BLER");
        NS_TEST_ASSERT_MSG_GT(low4Db.steadyRxBytes,
                              8000u,
                              "4 dB feeder PDSCH MIMO must deliver steady-state DL UDP bytes");
        (void)refMcs12;

        // Rank-1 single-cascade precision check at 10 dB feeder SNR: catches 3 dB double-counting
        const RunMetrics r1At10Db =
            RunStandaloneMimoLink(CQI_PDSCH_MIMO, FeederAttachPoint::UE_RX, 10.0, false, 1);
        const auto [refCqi10R1, refMcs10R1] = ComputeRefCqiMcs(10.0, r1At10Db.numRbs);
        (void)refMcs10R1;
        NS_TEST_ASSERT_MSG_GT(r1At10Db.cqiCount, 5u, "Rank-1 10 dB feeder run must emit CQI");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(r1At10Db.AvgWbCqi(),
                                    static_cast<double>(refCqi10R1) + 1.0,
                                    "Rank-1 10 dB feeder CQI must not overshoot");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(r1At10Db.AvgWbCqi(),
                                    static_cast<double>(refCqi10R1) - 1.0,
                                    "Rank-1 10 dB feeder CQI must not double-count feeder SNR "
                                    "(avgWbCqi="
                                        << r1At10Db.AvgWbCqi()
                                        << ", refCqi10=" << +refCqi10R1 << ")");
    }

    /**
     * Sub-test 2: TX-side-only feeder SNR on gNB DL NrSpectrumPhy must propagate through
     *             NrInterference MimoSignalChunk into UE PDSCH MIMO CSI feedback.
     */
    void RunTxSideOnlyFeederSnrPdschMimo()
    {
        const RunMetrics txOnly =
            RunStandaloneMimoLink(CQI_PDSCH_MIMO, FeederAttachPoint::GNB_TX, 2.5, true, 2);
        const auto [refCqi4, refMcs4] = ComputeRefCqiMcs(2.5, txOnly.numRbs);

        NS_TEST_ASSERT_MSG_GT(txOnly.cqiCount, 5u, "TX-side-only feeder MIMO must emit CQI");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(txOnly.AvgWbCqi(),
                                    static_cast<double>(refCqi4) + 1.0,
                                    "TX-side-only feeder SNR must cascade into MimoSignalChunk "
                                    "CQI (avgWbCqi="
                                        << txOnly.AvgWbCqi() << ", refCqi4=" << +refCqi4 << ")");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(txOnly.AvgSchedMcs(),
                                    static_cast<double>(refMcs4) + 2.0,
                                    "TX-side-only feeder SNR must prevent DL MCS overshoot");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(txOnly.InitTxBler(),
                                    0.25,
                                    "TX-side-only feeder SNR must prevent 100% DL BLER collapse");
        NS_TEST_ASSERT_MSG_GT(txOnly.steadyRxBytes,
                              8000u,
                              "TX-side-only feeder SNR must sustain steady-state DL UDP delivery");
    }

    /**
     * Sub-test 3: All CSI-RS / CSI-IM MIMO feedback combinations (CQI_CSI_RS, CQI_CSI_RS|CQI_CSI_IM,
     *             and CQI_PDSCH_MIMO|CQI_CSI_RS with AlphaCovMat < 1) including double-count check.
     */
    void RunAllCsiRsImCombinations()
    {
        // A. Pure CQI_CSI_RS (CsiRsReceived -> GenerateCsiRsCqi)
        const RunMetrics csiRsOnly =
            RunStandaloneMimoLink(CQI_CSI_RS, FeederAttachPoint::UE_RX, 2.5, true, 2);
        const auto [refCqi4, refMcs4] = ComputeRefCqiMcs(2.5, csiRsOnly.numRbs);
        NS_TEST_ASSERT_MSG_GT(csiRsOnly.cqiCount, 5u, "CQI_CSI_RS must emit steady-state CQI");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(csiRsOnly.AvgWbCqi(),
                                    static_cast<double>(refCqi4) + 1.0,
                                    "CQI_CSI_RS must apply feeder SNR cascade (avgWbCqi="
                                        << csiRsOnly.AvgWbCqi() << ", refCqi4=" << +refCqi4 << ")");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(csiRsOnly.AvgWbCqi(),
                                    1.0,
                                    "CQI_CSI_RS at 4 dB feeder SNR must remain >= 1");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(csiRsOnly.AvgSchedMcs(),
                                    static_cast<double>(refMcs4) + 2.0,
                                    "CQI_CSI_RS scheduled MCS must not overshoot");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(csiRsOnly.InitTxBler(),
                                    0.25,
                                    "CQI_CSI_RS must not collapse to 100% DL BLER");
        NS_TEST_ASSERT_MSG_GT(csiRsOnly.steadyRxBytes,
                              8000u,
                              "CQI_CSI_RS must sustain steady-state DL UDP delivery");

        // B. CQI_CSI_RS | CQI_CSI_IM (CsiRsReceived + CsiImEnded)
        const RunMetrics csiRsIm =
            RunStandaloneMimoLink(CQI_CSI_RS | CQI_CSI_IM, FeederAttachPoint::UE_RX, 2.5, true, 2);
        NS_TEST_ASSERT_MSG_GT(csiRsIm.cqiCount,
                              5u,
                              "CQI_CSI_RS|CQI_CSI_IM must emit steady-state CQI");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(csiRsIm.AvgWbCqi(),
                                    static_cast<double>(refCqi4) + 1.0,
                                    "CQI_CSI_RS|CQI_CSI_IM must apply feeder SNR cascade "
                                    "(avgWbCqi="
                                        << csiRsIm.AvgWbCqi() << ", refCqi4=" << +refCqi4 << ")");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(csiRsIm.AvgWbCqi(),
                                    1.0,
                                    "CQI_CSI_RS|CQI_CSI_IM CQI at 4 dB feeder SNR must stay >= 1");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(csiRsIm.InitTxBler(),
                                    0.25,
                                    "CQI_CSI_RS|CQI_CSI_IM must not collapse to 100% DL BLER");
        NS_TEST_ASSERT_MSG_GT(csiRsIm.steadyRxBytes,
                              8000u,
                              "CQI_CSI_RS|CQI_CSI_IM must sustain steady-state DL UDP delivery");

        // C. CQI_PDSCH_MIMO | CQI_CSI_RS with AlphaCovMat = 0.5 at 4 dB and 10 dB (no overshoot
        //    and no double-counting across combined PDSCH + CSI-RS + CalcAvgIntCovMat)
        const RunMetrics combined4Db = RunStandaloneMimoLink(CQI_PDSCH_MIMO | CQI_CSI_RS,
                                                             FeederAttachPoint::UE_RX,
                                                             2.5,
                                                             false,
                                                             1,
                                                             0.5);
        NS_TEST_ASSERT_MSG_GT(combined4Db.cqiCount,
                              5u,
                              "CQI_PDSCH_MIMO|CQI_CSI_RS must emit steady-state CQI");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(combined4Db.AvgWbCqi(),
                                    static_cast<double>(refCqi4) + 1.0,
                                    "CQI_PDSCH_MIMO|CQI_CSI_RS must apply feeder SNR cascade");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(combined4Db.InitTxBler(),
                                    0.25,
                                    "CQI_PDSCH_MIMO|CQI_CSI_RS must not collapse to 100% DL BLER");
        NS_TEST_ASSERT_MSG_GT(combined4Db.steadyRxBytes,
                              8000u,
                              "CQI_PDSCH_MIMO|CQI_CSI_RS must sustain DL UDP delivery");

        const RunMetrics combined10Db = RunStandaloneMimoLink(CQI_PDSCH_MIMO | CQI_CSI_RS,
                                                              FeederAttachPoint::UE_RX,
                                                              10.0,
                                                              false,
                                                              1,
                                                              0.5);
        const auto [refCqi10, refMcs10] = ComputeRefCqiMcs(10.0, combined10Db.numRbs);
        (void)refMcs10;
        NS_TEST_ASSERT_MSG_LT_OR_EQ(combined10Db.AvgWbCqi(),
                                    static_cast<double>(refCqi10) + 1.0,
                                    "CQI_PDSCH_MIMO|CQI_CSI_RS at 10 dB must not overshoot");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(combined10Db.AvgWbCqi(),
                                    static_cast<double>(refCqi10) - 1.0,
                                    "CQI_PDSCH_MIMO|CQI_CSI_RS must not double-count feeder SNR "
                                    "(avgWbCqi="
                                        << combined10Db.AvgWbCqi()
                                        << ", refCqi10=" << +refCqi10 << ")");
    }

    /**
     * Sub-test 4: Exact 3GPP TR 38.811 Sec. 6.1.2 harmonic SINR cascade check via
     *             NrUePhy::TriggerDlCqiGeneration() non-PmSearch fallback (m_pmSearch == nullptr).
     */
    void RunTriggerDlCqiNoPmSearchFallback()
    {
        // Moderate ~11-15 dB service-link SNR with constant per-RB PSD (UniformPowerAllocBw)
        // so harmonic cascade 1/(1/S_svc + 1/S_feeder) is distinctly lower than min(S_svc, S_f)
        // and distinctly higher than a double-counted cascade 1/(1/S_svc + 2/S_feeder).
        const RunMetrics base = RunStandaloneMimoLink(CQI_PDSCH_MIMO,
                                                      FeederAttachPoint::NONE,
                                                      0.0,
                                                      false,
                                                      1,
                                                      1.0,
                                                      true,
                                                      7.0,
                                                      5.0,
                                                      true);
        const RunMetrics f10 = RunStandaloneMimoLink(CQI_PDSCH_MIMO,
                                                     FeederAttachPoint::UE_RX,
                                                     10.0,
                                                     false,
                                                     1,
                                                     1.0,
                                                     true,
                                                     7.0,
                                                     5.0,
                                                     true);
        const RunMetrics f2p5 = RunStandaloneMimoLink(CQI_PDSCH_MIMO,
                                                      FeederAttachPoint::UE_RX,
                                                      2.5,
                                                      false,
                                                      1,
                                                      1.0,
                                                      true,
                                                      7.0,
                                                      5.0,
                                                      true);

        NS_TEST_ASSERT_MSG_EQ(base.pmSearchIsNull,
                              true,
                              "Bypass mode must keep NrUePhy::m_pmSearch null (baseline)");
        NS_TEST_ASSERT_MSG_EQ(f10.pmSearchIsNull,
                              true,
                              "Bypass mode must keep NrUePhy::m_pmSearch null (10 dB)");
        NS_TEST_ASSERT_MSG_EQ(f2p5.pmSearchIsNull,
                              true,
                              "Bypass mode must keep NrUePhy::m_pmSearch null (4 dB)");
        NS_TEST_ASSERT_MSG_GT(base.csiSinrCount,
                              5u,
                              "No-PmSearch baseline must emit paired DlDataSinr samples");
        NS_TEST_ASSERT_MSG_GT(f10.csiSinrCount,
                              5u,
                              "No-PmSearch 10 dB feeder run must emit paired DlDataSinr samples");
        NS_TEST_ASSERT_MSG_GT(f2p5.csiSinrCount,
                              5u,
                              "No-PmSearch 4 dB feeder run must emit paired DlDataSinr samples");

        NS_TEST_ASSERT_MSG_EQ_TOL(base.AvgCsiSinrDb(),
                                  base.AvgDecodedSinrDb(),
                                  0.25,
                                  "Baseline active-RB CSI SINR must match decoded PDSCH SINR");
        NS_TEST_ASSERT_MSG_GT(base.AvgDecodedSinrDb(),
                              9.0,
                              "Moderate baseline service-link SINR should exceed 9 dB");
        NS_TEST_ASSERT_MSG_LT(f10.AvgDecodedSinrDb(),
                              9.5,
                              "10 dB feeder cascade over moderate service link must sit strictly "
                              "below 9.5 dB (separating harmonic cascade from min(S_svc, 10 dB))");

        NS_TEST_ASSERT_MSG_EQ_TOL(f10.AvgCsiSinrDb(),
                                  f10.AvgDecodedSinrDb(),
                                  0.3,
                                  "Non-PmSearch MIMO CSI SINR at 10 dB feeder must match single "
                                  "harmonic cascade 1/(1/S_svc + 1/S_feeder)");
        NS_TEST_ASSERT_MSG_EQ_TOL(f2p5.AvgCsiSinrDb(),
                                  f2p5.AvgDecodedSinrDb(),
                                  0.3,
                                  "Non-PmSearch MIMO CSI SINR at 4 dB feeder must match single "
                                  "harmonic cascade 1/(1/S_svc + 1/S_feeder)");
        NS_TEST_ASSERT_MSG_LT_OR_EQ(f2p5.InitTxBler(),
                                    0.25,
                                    "Non-PmSearch MIMO CSI fallback must prevent DL BLER collapse");
        NS_TEST_ASSERT_MSG_GT(f2p5.steadyRxBytes,
                              8000u,
                              "Non-PmSearch MIMO CSI fallback must sustain DL UDP delivery");
    }

    void DoRun() override
    {
        RunPdschMimoMultiSnrCascade();
        RunTxSideOnlyFeederSnrPdschMimo();
        RunAllCsiRsImCombinations();
        RunTriggerDlCqiNoPmSearchFallback();
    }
};

/**
 * @brief Lightweight MAC SAP provider recording post-reset PDU and BSR calls.
 */
class DeferredMaxRetxMockMacSapProvider : public NrMacSapProvider
{
  public:
    void TransmitPdu(TransmitPduParameters params) override
    {
        ++txPduCount;
        if (isReset)
        {
            ++txPduAfterReset;
        }
        txPdus.push_back(params.pdu->Copy());
    }

    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        ++bsrCount;
        if (isReset)
        {
            ++bsrAfterReset;
        }
        lastBsr = params;
    }

    bool isReset{false};                                  ///< Whether MAC has been reset
    uint32_t txPduCount{0};                               ///< Total TransmitPdu calls
    uint32_t txPduAfterReset{0};                          ///< TransmitPdu calls after reset
    uint32_t bsrCount{0};                                 ///< Total BufferStatusReport calls
    uint32_t bsrAfterReset{0};                            ///< BufferStatusReport calls after reset
    BufferStatusReportParameters lastBsr{};               ///< Most recent BSR parameters
    std::vector<Ptr<Packet>> txPdus;                      ///< Captured transmitted RLC PDUs
};

/**
 * @brief Minimal RLC SAP user sink for standalone RLC AM tests.
 */
class DeferredMaxRetxMockRlcSapUser : public NrRlcSapUser
{
  public:
    void ReceivePdcpPdu(Ptr<Packet> p) override
    {
        ++rxCount;
        rxPdus.push_back(p->Copy());
    }

    uint32_t rxCount{0};             ///< Number of received PDCP PDUs
    std::vector<Ptr<Packet>> rxPdus; ///< Captured PDCP PDUs
};

/**
 * @brief Minimal UE PHY SAP provider for deterministic UE MAC/RRC stack tests.
 */
class DeferredMaxRetxMockPhySapProvider : public NrPhySapProvider
{
  public:
    void SendMacPdu(const Ptr<Packet>& p,
                    const SfnSf& sfn,
                    uint8_t symStart,
                    uint16_t rnti) override
    {
        ++macPduCount;
        if (connectionReleased)
        {
            ++macPduAfterRelease;
        }
        (void)p;
        (void)sfn;
        (void)symStart;
        (void)rnti;
    }

    void SendControlMessage(Ptr<NrControlMessage> msg) override
    {
        ++ctrlMsgCount;
        (void)msg;
    }

    void SendRachPreamble(uint8_t preambleId, uint8_t rnti) override
    {
        lastPreambleId = preambleId;
        lastRaRnti = rnti;
    }

    void SetSlotAllocInfo(const SlotAllocInfo& slotAllocInfo) override
    {
        (void)slotAllocInfo;
    }

    void NotifyConnectionSuccessful() override
    {
    }

    BeamId GetBeamId(uint8_t rnti) const override
    {
        (void)rnti;
        return BeamId(0, 0);
    }

    Ptr<const SpectrumModel> GetSpectrumModel() override
    {
        return nullptr;
    }

    uint16_t GetBwpId() const override
    {
        return bwpId;
    }

    uint16_t GetCellId() const override
    {
        return cellId;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return symbolsPerSlot;
    }

    Time GetSlotPeriod() const override
    {
        return slotPeriod;
    }

    uint32_t GetRbNum() const override
    {
        return rbNum;
    }

    void RegisterToGnb(uint16_t cid) override
    {
        cellId = cid;
    }

    uint32_t GetArfcn() const override
    {
        return arfcn;
    }

    uint16_t bwpId{0};                ///< Component carrier / BWP ID
    uint16_t cellId{1};               ///< Serving cell ID
    uint32_t arfcn{100};              ///< Carrier ARFCN
    uint32_t symbolsPerSlot{14};      ///< OFDM symbols per slot
    Time slotPeriod{MilliSeconds(1)}; ///< Slot duration
    uint32_t rbNum{25};               ///< Number of PRBs
    uint8_t lastPreambleId{0};        ///< Last sent RACH preamble ID
    uint8_t lastRaRnti{1};            ///< Last sent RA-RNTI
    bool connectionReleased{false};   ///< Set once RRC signals connection release
    uint32_t macPduCount{0};          ///< Total MAC PDUs passed to PHY
    uint32_t macPduAfterRelease{0};   ///< MAC PDUs passed to PHY after release
    uint32_t ctrlMsgCount{0};         ///< Total control messages passed to PHY
};

/**
 * @brief Minimal UE CPHY SAP provider for deterministic UE RRC stack tests.
 */
class DeferredMaxRetxMockCphySapProvider : public NrUeCphySapProvider
{
  public:
    void Reset() override
    {
    }

    void StartCellSearch(uint32_t a) override
    {
        arfcn = a;
    }

    void SynchronizeWithGnb(uint16_t cid) override
    {
        cellId = cid;
    }

    void SynchronizeWithGnb(uint16_t cid, uint32_t a) override
    {
        cellId = cid;
        arfcn = a;
    }

    uint16_t GetCellId() override
    {
        return cellId;
    }

    uint32_t GetArfcn() override
    {
        return arfcn;
    }

    void SetNumerology(uint16_t numerology) override
    {
        (void)numerology;
    }

    void SetDlBandwidth(uint16_t dlBandwidth) override
    {
        (void)dlBandwidth;
    }

    void ConfigureUplink(uint32_t ulArfcn, uint16_t ulBandwidth) override
    {
        (void)ulArfcn;
        (void)ulBandwidth;
    }

    void ConfigureReferenceSignalPower(int8_t referenceSignalPower) override
    {
        (void)referenceSignalPower;
    }

    void SetRnti(uint16_t r) override
    {
        rnti = r;
    }

    void SetTransmissionMode(uint8_t txMode) override
    {
        (void)txMode;
    }

    void SetSrsConfigurationIndex(uint16_t srcCi) override
    {
        (void)srcCi;
    }

    void SetPa(double pa) override
    {
        (void)pa;
    }

    void SetRsrpFilterCoefficient(uint8_t rsrpFilterCoefficient) override
    {
        (void)rsrpFilterCoefficient;
    }

    void ResetPhyAfterRlf() override
    {
        ++resetAfterRlfCount;
    }

    void ResetRlfParams() override
    {
    }

    void StartInSyncDetection() override
    {
    }

    void StartRadioLinkMonitoring() override
    {
    }

    void StopRadioLinkMonitoring() override
    {
    }

    Time GetLastDciTime() override
    {
        return Time(0);
    }

    void SetImsi(uint64_t imsi) override
    {
        (void)imsi;
    }

    void SetSymbolsPerSlot(uint32_t symbolsPerSlot) override
    {
        (void)symbolsPerSlot;
    }

    void SetPattern(std::string tddPattern) override
    {
        (void)tddPattern;
    }

    void SetDlCtrlSyms(uint8_t numDlCtrlSyms) override
    {
        (void)numDlCtrlSyms;
    }

    void SetUlCtrlSyms(uint8_t numUlCtrlSyms) override
    {
        (void)numUlCtrlSyms;
    }

    void SetNumRbPerRbg(uint32_t numRbPerRbg) override
    {
        (void)numRbPerRbg;
    }

    uint16_t cellId{1};             ///< Synchronized cell ID
    uint32_t arfcn{100};            ///< Synchronized ARFCN
    uint16_t rnti{0};               ///< Configured UE RNTI
    uint32_t resetAfterRlfCount{0}; ///< Count of ResetPhyAfterRlf calls
};

/**
 * @brief Minimal UE RRC SAP user capturing SRB1 PDCP SAP provider and context-remove requests.
 */
class DeferredMaxRetxMockUeRrcSapUser : public NrUeRrcSapUser
{
  public:
    void Setup(SetupParameters params) override
    {
        lastSetup = params;
    }

    void SendRrcConnectionRequest(RrcConnectionRequest msg) override
    {
        (void)msg;
    }

    void SendRrcConnectionSetupCompleted(RrcConnectionSetupCompleted msg) override
    {
        (void)msg;
    }

    void SendRrcConnectionReconfigurationCompleted(
        RrcConnectionReconfigurationCompleted msg) override
    {
        (void)msg;
    }

    void SendRrcConnectionReestablishmentRequest(RrcConnectionReestablishmentRequest msg) override
    {
        (void)msg;
    }

    void SendRrcConnectionReestablishmentComplete(
        RrcConnectionReestablishmentComplete msg) override
    {
        (void)msg;
    }

    void SendMeasurementReport(MeasurementReport msg) override
    {
        (void)msg;
    }

    void SendIdealUeContextRemoveRequest(uint16_t rnti) override
    {
        ++contextRemoveCount;
        lastRemovedRnti = rnti;
    }

    void SendIdealBwpSwitchIndication(uint16_t rnti, uint8_t bwpId) override
    {
        (void)rnti;
        (void)bwpId;
    }

    SetupParameters lastSetup{};   ///< Most recent Setup parameters (includes SRB1 SAP provider)
    uint32_t contextRemoveCount{0}; ///< Count of SendIdealUeContextRemoveRequest calls
    uint16_t lastRemovedRnti{0};   ///< RNTI passed to SendIdealUeContextRemoveRequest
};

/**
 * @brief AS SAP user proxy that detects synchronous release during UL DCI processing.
 *
 * When NotifyConnectionReleased() is invoked synchronously inside NrUeMac::ProcessUlDci(),
 * this proxy records the violation and skips re-entrant NAS Disconnect() teardown so
 * pre-fix runs report a clean test assertion failure instead of crashing via heap UAF
 * or invalidated std::unordered_map iterators. When invoked outside ProcessUlDci(), it
 * forwards directly to the real NrEpcUeNas AS SAP user so full LeaveConnectedMode()
 * teardown executes end to end.
 */
class GuardedAsSapUserProxy : public NrAsSapUser
{
  public:
    /**
     * @brief Constructor.
     *
     * @param inner Real NrEpcUeNas AS SAP user.
     * @param inProcessUlDci Pointer to flag active during NrUeMac UL DCI processing.
     * @param syncReleaseFlag Output flag set if NotifyConnectionReleased runs inside UL DCI.
     * @param phyReleasedFlag Output flag set whenever NotifyConnectionReleased runs.
     */
    GuardedAsSapUserProxy(NrAsSapUser* inner,
                          const bool* inProcessUlDci,
                          bool* syncReleaseFlag,
                          bool* phyReleasedFlag)
        : m_inner(inner),
          m_inProcessUlDci(inProcessUlDci),
          m_syncReleaseFlag(syncReleaseFlag),
          m_phyReleasedFlag(phyReleasedFlag)
    {
    }

    void NotifyConnectionSuccessful() override
    {
        m_inner->NotifyConnectionSuccessful();
    }

    void NotifyConnectionFailed() override
    {
        m_inner->NotifyConnectionFailed();
    }

    void NotifyConnectionReleased() override
    {
        *m_phyReleasedFlag = true;
        if (*m_inProcessUlDci)
        {
            *m_syncReleaseFlag = true;
            return;
        }
        m_inner->NotifyConnectionReleased();
    }

    void DeactivateQosFlow(uint8_t qfi) override
    {
        m_inner->DeactivateQosFlow(qfi);
    }

    void RecvData(Ptr<Packet> packet, uint8_t qfi) override
    {
        m_inner->RecvData(packet, qfi);
    }

  private:
    NrAsSapUser* m_inner;         ///< Wrapped NrEpcUeNas AS SAP user
    const bool* m_inProcessUlDci; ///< Active while NrUeMac processes an UL DCI
    bool* m_syncReleaseFlag;      ///< Set if release fired synchronously inside UL DCI
    bool* m_phyReleasedFlag;      ///< Set on any NotifyConnectionReleased call
};

/**
 * @brief MAC SAP user invoking a test hook inside NotifyTxOpportunity for re-entrancy checks.
 */
class ReentrantMacSapUser : public NrMacSapUser
{
  public:
    void NotifyTxOpportunity(TxOpportunityParameters txOpParams) override
    {
        ++txOppCount;
        servedLcids.push_back(txOpParams.lcid);
        if (onTxOpp)
        {
            onTxOpp(txOpParams);
        }
    }

    void NotifyHarqDeliveryFailure() override
    {
    }

    void ReceivePdu(ReceivePduParameters rxPduParams) override
    {
        (void)rxPduParams;
    }

    std::function<void(TxOpportunityParameters)> onTxOpp; ///< Hook invoked on TxOpportunity
    uint32_t txOppCount{0};                               ///< Total TxOpportunities observed
    std::vector<uint8_t> servedLcids;                     ///< LCIDs notified in order
};

/**
 * @brief RAII scope guard executing a cleanup action on scope exit.
 */
class ScopedCleanupGuard
{
  public:
    /**
     * @brief Constructor.
     *
     * @param fn Cleanup callable invoked on destruction.
     */
    explicit ScopedCleanupGuard(std::function<void()> fn)
        : m_fn(std::move(fn))
    {
    }

    ~ScopedCleanupGuard()
    {
        if (m_fn)
        {
            m_fn();
        }
    }

    ScopedCleanupGuard(const ScopedCleanupGuard&) = delete;
    ScopedCleanupGuard& operator=(const ScopedCleanupGuard&) = delete;

  private:
    std::function<void()> m_fn; ///< Cleanup callback
};

/**
 * @brief Test deferred RLC max-retx RLF signaling and UE MAC SendRetxData re-entrancy safety.
 *
 * Covers 3GPP TS 38.331 Sec. 5.3.10.3 and 3GPP TS 38.322 Sec. 5.3.2:
 *  1. NrRlcAm::DoNotifyTxOpportunity() must defer m_maxRetxReachedCallback() out of
 *     retransmission assembly so tearing down and freeing the RLC entity (refcount == 1)
 *     inside the callback never causes heap-use-after-free or post-reset MAC calls.
 *  2. NrNtnRlcAm::DoNotifyTxOpportunity() must defer m_maxRetxReachedCallback() for both
 *     complete and re-segmented retransmissions so tearing down the RLC entity never causes
 *     heap-use-after-free or post-reset TransmitPdu / ReportBufferStatus calls.
 *  3. Full real UE protocol stack (NrUeRrc + NrEpcUeNas + NrSimpleUeComponentCarrierManager
 *     + NrUeMac + NrPdcp + NrRlcAm/NrNtnRlcAm) with RlcMaxRetxTriggersRlf=true must complete
 *     UL DCI processing before executing RLF teardown (LeaveConnectedMode, NrUeMac::DoReset,
 *     m_drbMap.clear, m_srb1=nullptr) across NrRlcAm DRBs, NrNtnRlcAm DRBs, SRB1, and both
 *     UseRrcReestablishment=true and false.
 *  4. NrUeMac::SendRetxData() must not dereference invalidated std::unordered_map iterators
 *     if a logical channel's NotifyTxOpportunity triggers MAC Reset() or RemoveLc().
 */
class NrRlcMaxRetxDeferredRlfTestCase : public TestCase
{
  public:
    NrRlcMaxRetxDeferredRlfTestCase()
        : TestCase("RLC-AM and NTN-RLC-AM deferred max-retx RLF and UE MAC SendRetxData safety")
    {
    }

  private:
    /**
     * @brief Build an NrRlcAm STATUS PDU carrying ACK_SN and a list of NACKed SNs.
     *
     * @param ackSn ACK_SN value.
     * @param nacks List of NACKed sequence numbers.
     * @return Serialized RLC control PDU with NrRlcTag attached.
     */
    static Ptr<Packet> MakeRlcAmStatusPdu(uint16_t ackSn, const std::vector<int>& nacks)
    {
        NrRlcAmHeader hdr;
        hdr.SetControlPdu(NrRlcAmHeader::STATUS_PDU);
        hdr.SetAckSn(nr::SequenceNumber10(ackSn));
        for (int nack : nacks)
        {
            hdr.PushNack(nack);
        }
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);
        NrRlcTag tag(Simulator::Now());
        pkt->AddByteTag(tag);
        return pkt;
    }

    /**
     * @brief Build an NrNtnRlcAm 18-bit STATUS PDU carrying ACK_SN and NACKed SNs.
     *
     * @param ackSn ACK_SN value.
     * @param nacks List of NACKed sequence numbers.
     * @return Serialized NTN RLC control PDU with NrRlcTag attached.
     */
    static Ptr<Packet> MakeNtnRlcAmStatusPdu(uint32_t ackSn, const std::vector<uint32_t>& nacks)
    {
        NrNtnRlcAmHeader hdr;
        hdr.SetControlPdu(true);
        hdr.SetAckSn(ackSn);
        for (uint32_t nack : nacks)
        {
            hdr.PushNack(nack);
        }
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);
        NrRlcTag tag(Simulator::Now());
        pkt->AddByteTag(tag);
        return pkt;
    }

    /**
     * @brief Create a new-transmission UL DCI message for NrUeMac.
     *
     * @param rnti UE RNTI.
     * @param tbSize Transport block size in bytes.
     * @param harqId HARQ process ID.
     * @return Constructed NrUlDciMessage.
     */
    static Ptr<NrUlDciMessage> MakeUlDciMessage(uint16_t rnti, uint32_t tbSize, uint8_t harqId)
    {
        auto dci = std::make_shared<DciInfoElementTdma>(rnti,
                                                        DciInfoElementTdma::UL,
                                                        1,
                                                        12,
                                                        10,
                                                        1,
                                                        nullptr,
                                                        tbSize,
                                                        1,
                                                        0,
                                                        DciInfoElementTdma::DATA,
                                                        0,
                                                        1);
        dci->m_harqProcess = harqId;
        Ptr<NrUlDciMessage> msg = Create<NrUlDciMessage>(dci);
        msg->SetKDelay(2);
        return msg;
    }

    /**
     * @brief Deliver a DL RLC PDU wrapped in MAC subheader and radio-bearer tag to NrUeMac.
     *
     * @param mac Target UE MAC.
     * @param rnti UE RNTI.
     * @param lcid Target logical channel ID.
     * @param rlcPdu RLC PDU payload.
     */
    static void DeliverDlRlcPduToMac(Ptr<NrUeMac> mac,
                                     uint16_t rnti,
                                     uint8_t lcid,
                                     Ptr<Packet> rlcPdu)
    {
        NrMacHeaderVs macHdr;
        macHdr.SetLcId(lcid);
        macHdr.SetSize(rlcPdu->GetSize());
        rlcPdu->AddHeader(macHdr);
        NrRadioBearerTag rbTag(rnti, lcid, 0);
        rlcPdu->AddPacketTag(rbTag);
        mac->GetPhySapUser()->ReceivePhyPdu(rlcPdu);
    }

    /**
     * @brief Verify NrRlcAm::DoNotifyTxOpportunity defers m_maxRetxReachedCallback safely.
     *
     * @return true if all NrRlcAm deferral checks passed.
     */
    bool RunNrRlcAmDeferredMaxRetx()
    {
        Config::Reset();
        DeferredMaxRetxMockMacSapProvider mockMac;
        DeferredMaxRetxMockRlcSapUser mockUser;
        Ptr<NrRlcAm> txRlc = CreateObject<NrRlcAm>();
        ScopedCleanupGuard cleanup([&]() {
            if (txRlc)
            {
                txRlc->Dispose();
                txRlc = nullptr;
            }
            Simulator::Destroy();
        });

        txRlc->SetAttribute("MaxRetxThreshold", UintegerValue(2));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(500)));
        txRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(500)));
        txRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(500)));
        txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(5)));
        txRlc->SetRnti(1);
        txRlc->SetLcId(3);
        txRlc->SetNrMacSapProvider(&mockMac);
        txRlc->SetNrRlcSapUser(&mockUser);

        struct NrRlcAmCbState
        {
            bool inTxOpp{false};
            bool cbCalledSynchronously{false};
            uint32_t cbCount{0};
            Time cbTime{Time::Min()};
            DeferredMaxRetxMockMacSapProvider* mockMac{nullptr};
            Ptr<NrRlcAm>* txRlc{nullptr};
        };

        NrRlcAmCbState cbState;
        cbState.mockMac = &mockMac;
        cbState.txRlc = &txRlc;
        uint32_t cbCountImmediatelyAfterTxOpp = 0;
        uint32_t refCountBeforeTrigger = 0;

        txRlc->SetMaxRetxReachedCallback(MakeBoundCallback(
            +[](NrRlcAmCbState* s) {
                ++(s->cbCount);
                s->cbTime = Simulator::Now();
                s->mockMac->isReset = true;
                if (s->inTxOpp)
                {
                    s->cbCalledSynchronously = true;
                    return;
                }
                if (*(s->txRlc))
                {
                    (*(s->txRlc))->Dispose();
                    *(s->txRlc) = nullptr;
                }
            },
            &cbState));

        // Initial TX of 2 separate AMD PDUs (SN 0 and SN 1); send one SDU per TxOpportunity so
        // NrRlcAm does not concatenate both into SN 0. BSR timer stops while empty at t = 6 ms.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            NrMacSapUser::TxOpportunityParameters txOp{100, 0, 0, 0, 1, 3};
            txRlc->DoTransmitPdcpPdu(Create<Packet>(10));
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
            txRlc->DoTransmitPdcpPdu(Create<Packet>(10));
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
        });

        // At t = 10 ms, BSR timer has already stopped. NACK both SN 0 and SN 1 (cancels
        // pollRetransmitTimer because POLL_SN == 1), perform retx #1 of SN 0 while SN 1
        // stays in retxBuffer (so poll timer is not restarted), then NACK again.
        Simulator::Schedule(MilliSeconds(10), [&]() {
            NrMacSapUser::ReceivePduParameters rx1{MakeRlcAmStatusPdu(2, {0, 1}), 1, 3};
            txRlc->GetNrMacSapUser()->ReceivePdu(rx1);
            NrMacSapUser::TxOpportunityParameters txOp{100, 0, 1, 0, 1, 3};
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
            NrMacSapUser::ReceivePduParameters rx2{MakeRlcAmStatusPdu(2, {0, 1}), 1, 3};
            txRlc->GetNrMacSapUser()->ReceivePdu(rx2);
        });

        // At t = 20 ms, zero Simulator timers hold a ref to txRlc (refcount == 1).
        // Retx #2 of SN 0 reaches MaxRetxThreshold == 2.
        const Time triggerTime = MilliSeconds(20);
        Simulator::Schedule(triggerTime, [&]() {
            refCountBeforeTrigger = txRlc->GetReferenceCount();
            NrMacSapUser::TxOpportunityParameters txOp{100, 0, 2, 0, 1, 3};
            cbState.inTxOpp = true;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
            cbState.inTxOpp = false;
            cbCountImmediatelyAfterTxOpp = cbState.cbCount;
        });

        Simulator::Stop(MilliSeconds(30));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(refCountBeforeTrigger,
                              1u,
                              "NrRlcAm precondition: no Simulator event should hold an extra ref "
                              "before triggering max-retx");
        NS_TEST_EXPECT_MSG_EQ(cbState.cbCalledSynchronously,
                              false,
                              "NrRlcAm::DoNotifyTxOpportunity must not invoke "
                              "m_maxRetxReachedCallback synchronously");
        NS_TEST_EXPECT_MSG_EQ(cbCountImmediatelyAfterTxOpp,
                              0u,
                              "NrRlcAm max-retx callback must remain deferred until after "
                              "DoNotifyTxOpportunity returns");
        NS_TEST_EXPECT_MSG_EQ(cbState.cbCount,
                              1u,
                              "NrRlcAm deferred max-retx callback must fire exactly once");
        NS_TEST_EXPECT_MSG_EQ(cbState.cbTime,
                              triggerTime,
                              "NrRlcAm deferred max-retx callback must run at trigger timestamp "
                              "via ScheduleNow");
        NS_TEST_EXPECT_MSG_EQ(mockMac.txPduAfterReset,
                              0u,
                              "NrRlcAm must not call TransmitPdu after callback resets MAC");
        NS_TEST_EXPECT_MSG_EQ(mockMac.bsrAfterReset,
                              0u,
                              "NrRlcAm must not call BufferStatusReport after callback resets MAC");

        return !cbState.cbCalledSynchronously && cbCountImmediatelyAfterTxOpp == 0u &&
               cbState.cbCount == 1u && cbState.cbTime == triggerTime &&
               mockMac.txPduAfterReset == 0u && mockMac.bsrAfterReset == 0u;
    }

    /**
     * @brief Verify NrNtnRlcAm::DoNotifyTxOpportunity defers m_maxRetxReachedCallback safely.
     *
     * @param testResegmentation If true, split the max-retx retransmission across SI_FIRST
     *        and SI_LAST segments.
     * @return true if all NrNtnRlcAm deferral checks passed.
     */
    bool RunNrNtnRlcAmDeferredMaxRetx(bool testResegmentation)
    {
        Config::Reset();
        DeferredMaxRetxMockMacSapProvider mockMac;
        DeferredMaxRetxMockRlcSapUser mockUser;
        Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
        ScopedCleanupGuard cleanup([&]() {
            if (txRlc)
            {
                txRlc->Dispose();
                txRlc = nullptr;
            }
            Simulator::Destroy();
        });

        txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        txRlc->SetAttribute("MaxRetxThreshold", UintegerValue(2));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(600)));
        txRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(200)));
        txRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(50)));
        txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(50)));
        txRlc->SetRnti(1);
        txRlc->SetLcId(3);
        txRlc->SetNrMacSapProvider(&mockMac);
        txRlc->SetNrRlcSapUser(&mockUser);

        struct NrNtnRlcAmCbState
        {
            bool inTxOpp{false};
            bool cbCalledSynchronously{false};
            uint32_t cbCount{0};
            Time cbTime{Time::Min()};
            DeferredMaxRetxMockMacSapProvider* mockMac{nullptr};
            Ptr<NrNtnRlcAm>* txRlc{nullptr};
        };

        NrNtnRlcAmCbState cbState;
        cbState.mockMac = &mockMac;
        cbState.txRlc = &txRlc;
        uint32_t cbCountAfterFirstSegment = 0;
        uint32_t cbCountImmediatelyAfterTxOpp = 0;
        uint32_t refCountBeforeTrigger = 0;

        txRlc->SetMaxRetxReachedCallback(MakeBoundCallback(
            +[](NrNtnRlcAmCbState* s) {
                ++(s->cbCount);
                s->cbTime = Simulator::Now();
                s->mockMac->isReset = true;
                if (s->inTxOpp)
                {
                    s->cbCalledSynchronously = true;
                    return;
                }
                if (*(s->txRlc))
                {
                    (*(s->txRlc))->Dispose();
                    *(s->txRlc) = nullptr;
                }
            },
            &cbState));

        // Initial TX of 2 30-byte SDUs (SN 0 and SN 1).
        Simulator::Schedule(MilliSeconds(1), [&]() {
            txRlc->DoTransmitPdcpPdu(Create<Packet>(30));
            txRlc->DoTransmitPdcpPdu(Create<Packet>(30));
            NrMacSapUser::TxOpportunityParameters txOp{100, 0, 0, 0, 1, 3};
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
        });

        // NACK SN 0 and SN 1 (cancels pollRetransmitTimer), perform retx #1 of SN 0, then
        // NACK SN 0 and SN 1 again so SN 0 reaches retx #2 next while SN 1 remains queued.
        Simulator::Schedule(MilliSeconds(10), [&]() {
            NrMacSapUser::ReceivePduParameters rx1{MakeNtnRlcAmStatusPdu(2, {0, 1}), 1, 3};
            txRlc->GetNrMacSapUser()->ReceivePdu(rx1);
            NrMacSapUser::TxOpportunityParameters txOp{100, 0, 1, 0, 1, 3};
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
            // Drain SN 1 retx #1 so re-NACKing {0, 1} puts SN 0 back at the front of m_retxSnQueue.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
            NrMacSapUser::ReceivePduParameters rx2{MakeNtnRlcAmStatusPdu(2, {0, 1}), 1, 3};
            txRlc->GetNrMacSapUser()->ReceivePdu(rx2);
        });

        const Time triggerTime = MilliSeconds(20);
        Simulator::Schedule(triggerTime, [&]() {
            refCountBeforeTrigger = txRlc->GetReferenceCount();
            if (testResegmentation)
            {
                // 18-bit SN header: SI_FIRST overhead = 4 B -> 20 B grant carries 16 B of 30 B.
                NrMacSapUser::TxOpportunityParameters seg1{20, 0, 2, 0, 1, 3};
                cbState.inTxOpp = true;
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity(seg1);
                cbState.inTxOpp = false;
                cbCountAfterFirstSegment = cbState.cbCount;

                // SI_LAST overhead = 6 B -> 24 B grant carries remaining 14 B and completes SN 0.
                NrMacSapUser::TxOpportunityParameters seg2{24, 0, 3, 0, 1, 3};
                cbState.inTxOpp = true;
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity(seg2);
                cbState.inTxOpp = false;
                cbCountImmediatelyAfterTxOpp = cbState.cbCount;
            }
            else
            {
                NrMacSapUser::TxOpportunityParameters txOp{100, 0, 2, 0, 1, 3};
                cbState.inTxOpp = true;
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity(txOp);
                cbState.inTxOpp = false;
                cbCountImmediatelyAfterTxOpp = cbState.cbCount;
            }
        });

        Simulator::Stop(MilliSeconds(30));
        Simulator::Run();

        const std::string tag = testResegmentation ? "NrNtnRlcAm (re-segmented)" : "NrNtnRlcAm";
        NS_TEST_EXPECT_MSG_EQ(refCountBeforeTrigger,
                              1u,
                              tag << " precondition: no Simulator event should hold an extra ref "
                                     "before triggering max-retx");
        if (testResegmentation)
        {
            NS_TEST_EXPECT_MSG_EQ(cbCountAfterFirstSegment,
                                  0u,
                                  tag << " must not trigger max-retx on non-final SI_FIRST segment");
        }
        NS_TEST_EXPECT_MSG_EQ(cbState.cbCalledSynchronously,
                              false,
                              tag << "::DoNotifyTxOpportunity must not invoke "
                                     "m_maxRetxReachedCallback synchronously");
        NS_TEST_EXPECT_MSG_EQ(cbCountImmediatelyAfterTxOpp,
                              0u,
                              tag << " max-retx callback must remain deferred until after "
                                     "DoNotifyTxOpportunity returns");
        NS_TEST_EXPECT_MSG_EQ(cbState.cbCount,
                              1u,
                              tag << " deferred max-retx callback must fire exactly once");
        NS_TEST_EXPECT_MSG_EQ(cbState.cbTime,
                              triggerTime,
                              tag << " deferred max-retx callback must run at trigger timestamp "
                                     "via ScheduleNow");
        NS_TEST_EXPECT_MSG_EQ(mockMac.txPduAfterReset,
                              0u,
                              tag << " must not invoke TransmitPdu on an already-reset MAC");
        NS_TEST_EXPECT_MSG_EQ(mockMac.bsrAfterReset,
                              0u,
                              tag << " must not invoke BufferStatusReport on an already-reset MAC");

        return !cbState.cbCalledSynchronously && cbCountImmediatelyAfterTxOpp == 0u &&
               cbState.cbCount == 1u && cbState.cbTime == triggerTime &&
               mockMac.txPduAfterReset == 0u && mockMac.bsrAfterReset == 0u &&
               (!testResegmentation || cbCountAfterFirstSegment == 0u);
    }

    /**
     * @brief Exercise full real UE stack RLF teardown on RLC max-retx with multiple active RETX LCs.
     *
     * @param useNtnRlcAm If true, use NrNtnRlcAm for DRBs; otherwise use NrRlcAm.
     * @param useRrcReestablishment Value of NrUeRrc::UseRrcReestablishment.
     * @param triggerOnSrb1 If true, trigger max-retx specifically on SRB1 (LCID 1) while DRB 1
     *        also has pending RETX data in NrUeMac::m_ulBsrReceived.
     * @return true if all full-stack assertions passed.
     */
    bool RunFullUeStackRlcMaxRetxRlf(bool useNtnRlcAm,
                                     bool useRrcReestablishment,
                                     bool triggerOnSrb1)
    {
        Config::Reset();
        Config::SetDefault("ns3::NrRlcAm::MaxRetxThreshold", UintegerValue(2));
        Config::SetDefault("ns3::NrRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(20)));
        Config::SetDefault("ns3::NrRlcAm::BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        Config::SetDefault("ns3::NrNtnRlcAm::MaxRetxThreshold", UintegerValue(2));
        Config::SetDefault("ns3::NrNtnRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(600)));
        Config::SetDefault("ns3::NrNtnRlcAm::BufferStatusReportTimer", TimeValue(MilliSeconds(50)));

        // Stack-allocated mocks declared before RAII guard so they outlive Simulator::Destroy().
        DeferredMaxRetxMockPhySapProvider mockPhy;
        DeferredMaxRetxMockCphySapProvider mockCphy;
        DeferredMaxRetxMockUeRrcSapUser mockRrcSapUser;
        bool inProcessUlDci = false;
        bool syncReleaseDuringUlDci = false;
        bool rlfFiredDuringUlDci = false;
        uint32_t rlfCount = 0;
        Time rlfTime = Time::Min();
        std::string lastRlfCause;

        Ptr<NrUeMac> mac = CreateObject<NrUeMac>();
        Ptr<NrSimpleUeComponentCarrierManager> ccm =
            CreateObject<NrSimpleUeComponentCarrierManager>();
        Ptr<NrUeRrc> rrc = CreateObject<NrUeRrc>();
        Ptr<NrEpcUeNas> nas = CreateObject<NrEpcUeNas>();
        GuardedAsSapUserProxy guardedAsSapUser(nas->GetAsSapUser(),
                                               &inProcessUlDci,
                                               &syncReleaseDuringUlDci,
                                               &mockPhy.connectionReleased);

        ScopedCleanupGuard cleanup([&]() {
            if (rrc)
            {
                ObjectMapValue drbMapVal;
                rrc->GetAttribute("DataRadioBearerMap", drbMapVal);
                for (auto it = drbMapVal.Begin(); it != drbMapVal.End(); ++it)
                {
                    Ptr<NrDataRadioBearerInfo> info =
                        DynamicCast<NrDataRadioBearerInfo>(it->second);
                    if (info)
                    {
                        if (info->m_rlc)
                        {
                            info->m_rlc->Dispose();
                        }
                        if (info->m_pdcp)
                        {
                            info->m_pdcp->Dispose();
                        }
                    }
                }
                PointerValue srb1Val;
                rrc->GetAttribute("Srb1", srb1Val);
                if (auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>())
                {
                    if (srb1->m_rlc)
                    {
                        srb1->m_rlc->Dispose();
                    }
                    if (srb1->m_pdcp)
                    {
                        srb1->m_pdcp->Dispose();
                    }
                }
                PointerValue srb0Val;
                rrc->GetAttribute("Srb0", srb0Val);
                if (auto srb0 = srb0Val.Get<NrSignalingRadioBearerInfo>())
                {
                    if (srb0->m_rlc)
                    {
                        srb0->m_rlc->Dispose();
                    }
                }
            }
            if (nas)
            {
                nas->Dispose();
            }
            if (rrc)
            {
                rrc->Dispose();
            }
            if (ccm)
            {
                ccm->Dispose();
            }
            if (mac)
            {
                mac->Dispose();
            }
            Simulator::Destroy();
            nas = nullptr;
            rrc = nullptr;
            ccm = nullptr;
            mac = nullptr;
        });

        mac->SetNumHarqProcess(16);
        mac->SetPhySapProvider(&mockPhy);
        mac->SetUeCmacSapUser(rrc->GetNrUeCmacSapUser(0));

        ccm->SetNrCcmRrcSapUser(rrc->GetNrCcmRrcSapUser());
        ccm->SetNumberOfComponentCarriers(1);
        ccm->SetComponentCarrierMacSapProviders(0, mac->GetUeMacSapProvider());

        rrc->SetAttribute("RlcMaxRetxTriggersRlf", BooleanValue(true));
        rrc->SetAttribute("UseNtnRlcAm", BooleanValue(useNtnRlcAm));
        rrc->SetAttribute("UseRrcReestablishment", BooleanValue(useRrcReestablishment));
        rrc->SetUseRlcSm(false);
        rrc->InitializeSap();
        rrc->SetNrCcmRrcSapProvider(ccm->GetNrCcmRrcSapProvider());
        rrc->SetNrMacSapProvider(ccm->GetNrMacSapProvider());
        rrc->SetNrUeCphySapProvider(&mockCphy, 0);
        rrc->SetNrUeCmacSapProvider(mac->GetUeCmacSapProvider(), 0);
        rrc->SetNrUeRrcSapUser(&mockRrcSapUser);
        rrc->SetAsSapUser(&guardedAsSapUser);
        rrc->SetImsi(1);
        rrc->InitializeSrb0();

        nas->SetImsi(1);
        nas->SetAsSapProvider(rrc->GetAsSapProvider());

        struct RlfTraceState
        {
            const bool* inProcessUlDci{nullptr};
            bool* rlfFiredDuringUlDci{nullptr};
            uint32_t* rlfCount{nullptr};
            Time* rlfTime{nullptr};
        };

        RlfTraceState rlfTraceState{&inProcessUlDci, &rlfFiredDuringUlDci, &rlfCount, &rlfTime};

        rrc->TraceConnectWithoutContext(
            "RadioLinkFailure",
            MakeBoundCallback(
                +[](RlfTraceState* s,
                    uint64_t /*imsi*/,
                    uint16_t /*cellId*/,
                    uint16_t /*rnti*/) {
                    ++(*(s->rlfCount));
                    *(s->rlfTime) = Simulator::Now();
                    if (*(s->inProcessUlDci))
                    {
                        *(s->rlfFiredDuringUlDci) = true;
                    }
                },
                &rlfTraceState));

        rrc->TraceConnectWithoutContext(
            "RadioLinkFailureCause",
            MakeBoundCallback(
                +[](std::string* causePtr,
                    uint64_t /*imsi*/,
                    uint16_t /*cellId*/,
                    uint16_t /*rnti*/,
                    uint16_t /*oldState*/,
                    std::string cause,
                    int64_t /*t310ElapsedMs*/,
                    int64_t /*msSinceLastHoSuccess*/) { *causePtr = cause; },
                &lastRlfCause));

        auto sendUlDci = [&](uint32_t slotIdx, uint32_t tbSize, uint8_t harqId) {
            SfnSf sfn(0, static_cast<uint8_t>(slotIdx / 10), static_cast<uint16_t>(slotIdx % 10), 0);
            mac->GetPhySapUser()->SlotIndication(sfn);
            Ptr<NrUlDciMessage> dciMsg = MakeUlDciMessage(1, tbSize, harqId);
            inProcessUlDci = true;
            mac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
            inProcessUlDci = false;
        };

        // Bring UE cleanly into CONNECTED_NORMALLY via MIB -> SIB2 -> RAR -> RrcConnectionSetup.
        Simulator::Schedule(MilliSeconds(0), [&]() {
            nas->Connect(1, 100);

            NrRrcSap::MasterInformationBlock mib{};
            mib.dlBandwidth = 25;
            mib.numerology = 0;
            rrc->GetNrUeCphySapUser(0)->RecvMasterInformationBlock(1, 100, mib);

            NrRrcSap::SystemInformation si{};
            si.haveSib2 = true;
            si.sib2.freqInfo.ulCarrierFreq = 100;
            si.sib2.freqInfo.ulBandwidth = 25;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.preambleInfo.numberOfRaPreambles =
                50;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.preambleTransMax =
                10;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
                .raResponseWindowSize = 10;
            si.sib2.radioResourceConfigCommon.rachConfigCommon.txFailParam.connEstFailCount = 2;
            si.sib2.radioResourceConfigCommon.pdschConfigCommon.referenceSignalPower = 0;
            rrc->GetNrUeRrcSapProvider()->RecvSystemInformation(si);
        });

        Simulator::Schedule(MilliSeconds(2), [&]() {
            mac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, 2, 0));
            Ptr<NrRarMessage> rarMsg = Create<NrRarMessage>();
            rarMsg->SetRaRnti(mockPhy.lastRaRnti);
            NrRarMessage::Rar rar{};
            rar.rapId = mockPhy.lastPreambleId;
            rar.rarPayload.raPreambleId = mockPhy.lastPreambleId;
            rar.rarPayload.k2Delay = 2;
            rar.rarPayload.ulMsg3Dci = MakeUlDciMessage(1, 64, 0)->GetDciInfoElement();
            rarMsg->AddRar(rar);
            mac->GetPhySapUser()->ReceiveControlMessage(rarMsg);
        });

        Simulator::Schedule(MilliSeconds(3), [&]() {
            NrRrcSap::RrcConnectionSetup setup{};
            setup.rrcTransactionIdentifier = 0;
            NrRrcSap::SrbToAddMod srb1{};
            srb1.srbIdentity = 1;
            srb1.logicalChannelConfig.priority = 1;
            srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
            srb1.logicalChannelConfig.prioritizedBitRateKbps = 65535;
            srb1.logicalChannelConfig.bucketSizeDurationMs = 65535;
            srb1.logicalChannelConfig.logicalChannelGroup = 0;
            setup.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);
            rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionSetup(setup);
        });

        Simulator::Schedule(MilliSeconds(4), [&]() {
            NrRrcSap::RrcConnectionReconfiguration reconfig{};
            reconfig.rrcTransactionIdentifier = 1;
            reconfig.haveRadioResourceConfigDedicated = true;

            NrRrcSap::DrbToAddMod drb1{};
            drb1.qosFlowIdentity = 1;
            drb1.drbIdentity = 1;
            drb1.rlcConfig.choice = NrRrcSap::RlcConfig::AM;
            drb1.logicalChannelIdentity = 3;
            drb1.logicalChannelConfig.priority = 2;
            drb1.logicalChannelConfig.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            drb1.logicalChannelConfig.prioritizedBitRateKbps = 1000;
            drb1.logicalChannelConfig.bucketSizeDurationMs = 100;
            drb1.logicalChannelConfig.logicalChannelGroup = 1;
            reconfig.radioResourceConfigDedicated.drbToAddModList.push_back(drb1);

            NrRrcSap::DrbToAddMod drb2 = drb1;
            drb2.qosFlowIdentity = 2;
            drb2.drbIdentity = 2;
            drb2.logicalChannelIdentity = 4;
            drb2.logicalChannelConfig.logicalChannelGroup = 2;
            reconfig.radioResourceConfigDedicated.drbToAddModList.push_back(drb2);

            rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(reconfig);
        });

        Time triggerTime;
        Time stopTime;

        if (useNtnRlcAm)
        {
            // Three SDUs per DRB (12 B, 12 B, 22 B after 2 B PDCP header) ensure NrNtnRlcAm
            // reports retxQueueSize >= 24 B so SN 0 (12 B + 4 B header = 16 B) completes in
            // a single SendRetxData() TxOpportunity with zero pending timers (refcount == 1).
            Simulator::Schedule(MilliSeconds(5), [&]() {
                rrc->GetAsSapProvider()->SendData(Create<Packet>(10), 1);
                rrc->GetAsSapProvider()->SendData(Create<Packet>(10), 1);
                rrc->GetAsSapProvider()->SendData(Create<Packet>(20), 1);
                rrc->GetAsSapProvider()->SendData(Create<Packet>(10), 2);
                rrc->GetAsSapProvider()->SendData(Create<Packet>(10), 2);
                rrc->GetAsSapProvider()->SendData(Create<Packet>(20), 2);
            });
            Simulator::Schedule(MilliSeconds(6), [&]() { sendUlDci(6, 200, 0); });
            Simulator::Schedule(MilliSeconds(7), [&]() { sendUlDci(7, 200, 1); });
            Simulator::Schedule(MilliSeconds(8), [&]() { sendUlDci(8, 200, 2); });
            Simulator::Schedule(MilliSeconds(11), [&]() {
                DeliverDlRlcPduToMac(mac, 1, 3, MakeNtnRlcAmStatusPdu(3, {0, 1, 2}));
                DeliverDlRlcPduToMac(mac, 1, 4, MakeNtnRlcAmStatusPdu(3, {0, 1, 2}));
            });
            Simulator::Schedule(MilliSeconds(12), [&]() { sendUlDci(12, 41, 3); });
            Simulator::Schedule(MilliSeconds(13), [&]() { sendUlDci(13, 41, 4); });
            Simulator::Schedule(MilliSeconds(15), [&]() {
                DeliverDlRlcPduToMac(mac, 1, 3, MakeNtnRlcAmStatusPdu(3, {0, 1, 2}));
                DeliverDlRlcPduToMac(mac, 1, 4, MakeNtnRlcAmStatusPdu(3, {0, 1, 2}));
            });
            Simulator::Schedule(MilliSeconds(16), [&]() { sendUlDci(16, 61, 5); });
            triggerTime = MilliSeconds(17);
            stopTime = MilliSeconds(22);
            Simulator::Schedule(triggerTime, [&]() { sendUlDci(17, 200, 6); });
        }
        else if (triggerOnSrb1)
        {
            // Trigger max-retx specifically on SRB1 (LCID 1) while DRB 1 (LCID 3) also has
            // pending RETX data in NrUeMac::m_ulBsrReceived (activeLcsRetx == 2).
            // 1 B payload + 2 B PDCP header + 4 B NrRlcAm header = 7 B (RLC_AM_MIN_TXOP_BYTES).
            Simulator::Schedule(MilliSeconds(5), [&]() {
                NrPdcpSapProvider::TransmitPdcpSduParameters srb1Tx{Create<Packet>(1), 1, 1};
                mockRrcSapUser.lastSetup.srb1SapProvider->TransmitPdcpSdu(srb1Tx);
            });
            Simulator::Schedule(MilliSeconds(6), [&]() { sendUlDci(6, 200, 0); });
            // At t = 27 ms (after SRB1 PollRetransmitTimer at 26 ms), SRB1 does retx #1 while
            // DRB 1 does initial TX so both expire at 47 ms and both enter SendRetxData at 48 ms.
            Simulator::Schedule(MilliSeconds(27), [&]() {
                rrc->GetAsSapProvider()->SendData(Create<Packet>(1), 1);
                sendUlDci(27, 200, 1);
            });
            triggerTime = MilliSeconds(48);
            stopTime = MilliSeconds(53);
            Simulator::Schedule(triggerTime, [&]() { sendUlDci(48, 200, 2); });
        }
        else
        {
            // Both NrRlcAm DRBs (LCID 3 and LCID 4) send 1 B -> 7 B AM PDUs, expire
            // PollRetransmitTimer together at 26 ms and 47 ms, and enter SendRetxData at 48 ms.
            Simulator::Schedule(MilliSeconds(5), [&]() {
                rrc->GetAsSapProvider()->SendData(Create<Packet>(1), 1);
                rrc->GetAsSapProvider()->SendData(Create<Packet>(1), 2);
            });
            Simulator::Schedule(MilliSeconds(6), [&]() { sendUlDci(6, 200, 0); });
            Simulator::Schedule(MilliSeconds(27), [&]() { sendUlDci(27, 200, 1); });
            triggerTime = MilliSeconds(48);
            stopTime = MilliSeconds(53);
            Simulator::Schedule(triggerTime, [&]() { sendUlDci(48, 200, 2); });
        }

        Simulator::Stop(stopTime);
        Simulator::Run();

        ObjectMapValue drbMapVal;
        rrc->GetAttribute("DataRadioBearerMap", drbMapVal);
        PointerValue srb1Val;
        rrc->GetAttribute("Srb1", srb1Val);
        Ptr<NrSignalingRadioBearerInfo> srb1After = srb1Val.Get<NrSignalingRadioBearerInfo>();

        const std::string cfg = std::string(useNtnRlcAm ? "NrNtnRlcAm" : "NrRlcAm") +
                                (triggerOnSrb1 ? "+SRB1" : "+DRB") +
                                (useRrcReestablishment ? "+ReestOn" : "+ReestOff");

        NS_TEST_EXPECT_MSG_EQ(rlfFiredDuringUlDci,
                              false,
                              cfg << ": RadioLinkFailure must not fire synchronously inside "
                                     "NrUeMac::ProcessUlDci");
        NS_TEST_EXPECT_MSG_EQ(syncReleaseDuringUlDci,
                              false,
                              cfg << ": NotifyConnectionReleased must not execute synchronously "
                                     "inside NrUeMac::ProcessUlDci");
        NS_TEST_EXPECT_MSG_EQ(rlfCount, 1u, cfg << ": RLF must be declared exactly once");
        NS_TEST_EXPECT_MSG_EQ(rlfTime,
                              triggerTime,
                              cfg << ": deferred RLF must execute at the trigger timestamp");
        if (useRrcReestablishment)
        {
            NS_TEST_EXPECT_MSG_EQ(lastRlfCause,
                                  "RLC_MAX_RETX",
                                  cfg << ": RLF cause must be RLC_MAX_RETX");
        }
        NS_TEST_EXPECT_MSG_EQ(mockRrcSapUser.contextRemoveCount,
                              1u,
                              cfg << ": UE must notify gNB context removal once on RLF");
        NS_TEST_EXPECT_MSG_EQ(rrc->GetState(),
                              NrUeRrc::IDLE_CELL_SEARCH,
                              cfg << ": UE RRC must finish LeaveConnectedMode in IDLE_CELL_SEARCH");
        NS_TEST_EXPECT_MSG_EQ(mac->GetRnti(),
                              0u,
                              cfg << ": UE MAC RNTI must be cleared by LeaveConnectedMode Reset");
        NS_TEST_EXPECT_MSG_EQ(mockCphy.resetAfterRlfCount,
                              1u,
                              cfg << ": UE PHY must be reset once via LeaveConnectedMode");
        NS_TEST_EXPECT_MSG_EQ(drbMapVal.GetN(),
                              0u,
                              cfg << ": DataRadioBearerMap must be cleared by LeaveConnectedMode");
        NS_TEST_EXPECT_MSG_EQ(srb1After,
                              nullptr,
                              cfg << ": SRB1 must be cleared by LeaveConnectedMode");
        NS_TEST_EXPECT_MSG_EQ(mockPhy.macPduAfterRelease,
                              0u,
                              cfg << ": no MAC PDU may be sent to PHY after connection release");

        return !rlfFiredDuringUlDci && !syncReleaseDuringUlDci && rlfCount == 1u &&
               rlfTime == triggerTime && rrc->GetState() == NrUeRrc::IDLE_CELL_SEARCH &&
               mac->GetRnti() == 0u && mockCphy.resetAfterRlfCount == 1u &&
               drbMapVal.GetN() == 0u && srb1After == nullptr && mockPhy.macPduAfterRelease == 0u;
    }

    /**
     * @brief Verify NrUeMac::SendRetxData handles re-entrant Reset() and RemoveLc() safely.
     */
    void RunUeMacSendRetxDataReentrancySafety()
    {
        // Case A: First LC NotifyTxOpportunity synchronously invokes NrUeMac::Reset() across
        // 4 active RETX LCs (clears m_ulBsrReceived and erases all LCID > 0 from m_lcInfoMap).
        {
            Config::Reset();
            DeferredMaxRetxMockPhySapProvider mockPhy;
            ReentrantMacSapUser lcUser;
            Ptr<NrUeMac> mac = CreateObject<NrUeMac>();
            ScopedCleanupGuard cleanup([&]() {
                if (mac)
                {
                    mac->Dispose();
                    mac = nullptr;
                }
                Simulator::Destroy();
            });

            mac->SetNumHarqProcess(16);
            mac->SetPhySapProvider(&mockPhy);
            mac->GetUeCmacSapProvider()->SetRnti(1);

            struct PostResetTraceState
            {
                bool sawPostResetTrace{false};
                std::size_t ulBsrMapSize{std::numeric_limits<std::size_t>::max()};
            };

            PostResetTraceState traceState;
            mac->TraceConnectWithoutContext(
                "UeMacStateMachineTrace",
                MakeBoundCallback(
                    +[](PostResetTraceState* state,
                        const uint64_t /*imsi*/,
                        const SfnSf /*sfnSf*/,
                        const uint16_t /*nodeId*/,
                        const uint16_t /*rnti*/,
                        const uint8_t /*bwpId*/,
                        const enum NrUeMac::SrBsrMachine /*srState*/,
                        std::unordered_map<uint8_t, NrMacSapProvider::BufferStatusReportParameters>
                            ulBsrReceived,
                        int /*retx*/,
                        std::string nameFunc) {
                        if (nameFunc == "ProcessUlDci" || nameFunc == "SendBufferStatusReport")
                        {
                            state->sawPostResetTrace = true;
                            state->ulBsrMapSize = ulBsrReceived.size();
                        }
                    },
                    &traceState));

            NrUeCmacSapProvider::LogicalChannelConfig lcCfg{};
            lcCfg.priority = 2;
            lcCfg.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            lcCfg.prioritizedBitRateKbps = 1000;
            lcCfg.bucketSizeDurationMs = 100;
            lcCfg.logicalChannelGroup = 1;

            for (uint8_t lcid : {uint8_t{3}, uint8_t{4}, uint8_t{5}, uint8_t{6}})
            {
                mac->GetUeCmacSapProvider()->AddLc(lcid, lcCfg, &lcUser);
                NrMacSapProvider::BufferStatusReportParameters bsr{};
                bsr.rnti = 1;
                bsr.lcid = lcid;
                bsr.retxQueueSize = 20;
                mac->GetUeMacSapProvider()->BufferStatusReport(bsr);
            }

            lcUser.onTxOpp = [&](NrMacSapUser::TxOpportunityParameters /*params*/) {
                mac->GetUeCmacSapProvider()->Reset();
            };

            mac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, 1, 0));
            mac->GetPhySapUser()->ReceiveControlMessage(MakeUlDciMessage(1, 200, 0));

            NS_TEST_ASSERT_MSG_EQ(lcUser.txOppCount,
                                  1u,
                                  "NrUeMac::SendRetxData must stop iterating safely after "
                                  "re-entrant MAC Reset()");
            NS_TEST_ASSERT_MSG_EQ(mac->GetRnti(),
                                  0u,
                                  "NrUeMac RNTI must remain 0 after re-entrant Reset()");
            if (traceState.sawPostResetTrace)
            {
                NS_TEST_ASSERT_MSG_EQ(traceState.ulBsrMapSize,
                                      0u,
                                      "NrUeMac BSR table must remain empty after re-entrant "
                                      "Reset()");
            }
            // Re-adding LCID 3 asserts inside NrUeMac::DoAddLc if Reset() failed to clear it.
            mac->GetUeCmacSapProvider()->AddLc(3, lcCfg, &lcUser);
        }

        // Case B: First LC NotifyTxOpportunity synchronously calls RemoveLc(params.lcid) while
        // a second LC still has pending RETX data.
        {
            Config::Reset();
            DeferredMaxRetxMockPhySapProvider mockPhy;
            ReentrantMacSapUser lcUser;
            Ptr<NrUeMac> mac = CreateObject<NrUeMac>();
            ScopedCleanupGuard cleanup([&]() {
                if (mac)
                {
                    mac->Dispose();
                    mac = nullptr;
                }
                Simulator::Destroy();
            });

            mac->SetNumHarqProcess(16);
            mac->SetPhySapProvider(&mockPhy);
            mac->GetUeCmacSapProvider()->SetRnti(1);

            NrUeCmacSapProvider::LogicalChannelConfig lcCfg{};
            lcCfg.priority = 2;
            lcCfg.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            lcCfg.prioritizedBitRateKbps = 1000;
            lcCfg.bucketSizeDurationMs = 100;
            lcCfg.logicalChannelGroup = 1;

            for (uint8_t lcid : {uint8_t{3}, uint8_t{4}})
            {
                mac->GetUeCmacSapProvider()->AddLc(lcid, lcCfg, &lcUser);
                NrMacSapProvider::BufferStatusReportParameters bsr{};
                bsr.rnti = 1;
                bsr.lcid = lcid;
                bsr.retxQueueSize = 20;
                mac->GetUeMacSapProvider()->BufferStatusReport(bsr);
            }

            bool removedFirst = false;
            lcUser.onTxOpp = [&](NrMacSapUser::TxOpportunityParameters params) {
                if (!removedFirst)
                {
                    removedFirst = true;
                    mac->GetUeCmacSapProvider()->RemoveLc(params.lcid);
                }
            };

            mac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, 1, 0));
            mac->GetPhySapUser()->ReceiveControlMessage(MakeUlDciMessage(1, 200, 0));

            NS_TEST_ASSERT_MSG_EQ(lcUser.txOppCount,
                                  2u,
                                  "NrUeMac::SendRetxData must safely continue serving remaining "
                                  "RETX LCs after re-entrant RemoveLc()");
        }
    }

    void DoRun() override
    {
        bool rlcAndRrcDeferredOk = true;
        rlcAndRrcDeferredOk &= RunNrRlcAmDeferredMaxRetx();
        rlcAndRrcDeferredOk &= RunNrNtnRlcAmDeferredMaxRetx(false);
        rlcAndRrcDeferredOk &= RunNrNtnRlcAmDeferredMaxRetx(true);
        rlcAndRrcDeferredOk &= RunFullUeStackRlcMaxRetxRlf(false, true, false);
        rlcAndRrcDeferredOk &= RunFullUeStackRlcMaxRetxRlf(true, true, false);
        rlcAndRrcDeferredOk &= RunFullUeStackRlcMaxRetxRlf(false, false, false);
        rlcAndRrcDeferredOk &= RunFullUeStackRlcMaxRetxRlf(true, false, false);
        rlcAndRrcDeferredOk &= RunFullUeStackRlcMaxRetxRlf(false, true, true);

        // Guard live re-entrant unordered_map mutation behind RLC/RRC deferral checks so
        // unfixed trees exit cleanly with assertion failure (exit code 1) instead of SIGSEGV,
        // while fixed trees always verify NrUeMac::SendRetxData() iterator safety.
        NS_TEST_EXPECT_MSG_EQ(rlcAndRrcDeferredOk,
                              true,
                              "Deferred RLC max-retx RLF checks must pass before running direct "
                              "NrUeMac::SendRetxData re-entrancy stress");
        if (!rlcAndRrcDeferredOk)
        {
            return;
        }
        RunUeMacSendRetxDataReentrancySafety();
    }
};

/**
 * @ingroup tests
 * @brief Captured NrNtnRlcAm PDU metadata including NrRlcTag transmitting entity ID.
 */
struct NtnRlcEpochTxRecord
{
    Time time{Seconds(0)};  ///< Transmission timestamp
    bool hasRlcTag{false};  ///< True if NrRlcTag found
    uint32_t txEntityId{0}; ///< NrRlcTag txEntityId
    bool isData{false};     ///< True for DATA PDU
    uint32_t sn{0};         ///< DATA PDU SN
    NrNtnRlcAmHeader::SegmentationInfo si{NrNtnRlcAmHeader::SI_COMPLETE}; ///< Segmentation info
    uint16_t so{0};                                                       ///< Segment offset
    bool poll{false};                                                     ///< DATA PDU polling bit
    uint32_t ackSn{0};                                                    ///< STATUS PDU ACK_SN
    std::vector<uint32_t> nacks;                                          ///< STATUS PDU NACK list
    Ptr<Packet> packetCopy;                                               ///< Deep copy of raw PDU
};

/**
 * @ingroup tests
 * @brief Deterministic mock MAC SAP provider inspecting NrRlcTag entity IDs and NrNtnRlcAm headers.
 */
class NtnRlcEpochMacProvider : public NrMacSapProvider
{
  public:
    /**
     * Record NrRlcTag/header fields and optionally forward or drop the PDU.
     *
     * @param params MAC transmit parameters containing the serialized NrNtnRlcAm PDU.
     */
    void TransmitPdu(TransmitPduParameters params) override
    {
        NtnRlcEpochTxRecord rec;
        rec.time = Simulator::Now();
        rec.packetCopy = params.pdu->Copy();

        NrRlcTag rlcTag;
        rec.hasRlcTag = params.pdu->FindFirstMatchingByteTag(rlcTag);
        if (rec.hasRlcTag)
        {
            rec.txEntityId = rlcTag.GetTxEntityId();
        }

        Ptr<Packet> inspect = params.pdu->Copy();
        NrNtnRlcAmHeader hdr;
        inspect->RemoveHeader(hdr);
        rec.isData = hdr.IsDataPdu();
        if (rec.isData)
        {
            rec.sn = hdr.GetSequenceNumber();
            rec.si = hdr.GetSegmentationInfo();
            rec.so = hdr.GetSegmentOffset();
            rec.poll = hdr.GetPollingBit();
            txDatas.push_back(rec);
        }
        else
        {
            rec.ackSn = hdr.GetAckSn();
            rec.nacks = hdr.GetNacks();
            txStatuses.push_back(rec);
        }
        txRecords.push_back(rec);

        if (dropAll)
        {
            return;
        }
        if (rec.isData)
        {
            if (dropNextDataCount > 0)
            {
                --dropNextDataCount;
                return;
            }
            if (dropOnceDataSns.count(rec.sn) > 0)
            {
                dropOnceDataSns.erase(rec.sn);
                return;
            }
        }
        else if (dropAllStatuses)
        {
            return;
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
     * Record the latest buffer status report and peak retransmission queue bytes.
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

    NrMacSapUser* peer{nullptr};                 ///< Peer RLC MAC SAP user
    Time delay{MilliSeconds(5)};                 ///< One-way propagation delay
    bool dropAll{false};                         ///< Drop all transmitted PDUs when true
    bool dropAllStatuses{false};                 ///< Drop all transmitted STATUS PDUs when true
    uint32_t dropNextDataCount{0};               ///< Drop the next N transmitted DATA PDUs
    std::set<uint32_t> dropOnceDataSns;          ///< Drop first DATA PDU for each listed SN
    uint32_t maxRetxBsrBytes{0};                 ///< Peak retxQueueSize observed in BSR
    BufferStatusReportParameters lastBsr{};      ///< Most recent BSR parameters
    std::vector<NtnRlcEpochTxRecord> txRecords;  ///< All captured transmitted PDUs in order
    std::vector<NtnRlcEpochTxRecord> txDatas;    ///< Captured transmitted DATA PDUs
    std::vector<NtnRlcEpochTxRecord> txStatuses; ///< Captured transmitted STATUS PDUs
};

/**
 * @ingroup tests
 * @brief Minimal RLC SAP user recording delivered SDU sizes and leading marker bytes.
 */
class NtnRlcEpochSduUser : public NrRlcSapUser
{
  public:
    /**
     * Record delivered SDU size and first payload byte.
     *
     * @param p Reassembled SDU delivered by RLC.
     */
    void ReceivePdcpPdu(Ptr<Packet> p) override
    {
        rxSizes.push_back(p->GetSize());
        uint8_t firstByte = 0;
        if (p->GetSize() > 0)
        {
            p->CopyData(&firstByte, 1);
        }
        rxFirstBytes.push_back(firstByte);
    }

    std::vector<uint32_t> rxSizes;     ///< Delivered SDU byte sizes in arrival order
    std::vector<uint8_t> rxFirstBytes; ///< Delivered SDU leading bytes in arrival order
};

/**
 * @ingroup tests
 * @brief Minimal PDCP SAP user recording delivered PDCP SDU sizes and leading marker bytes.
 */
class NtnRlcEpochPdcpUser : public NrPdcpSapUser
{
  public:
    /**
     * Record delivered PDCP SDU size and first payload byte.
     *
     * @param params PDCP SDU reception parameters.
     */
    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        if (!params.pdcpSdu)
        {
            return;
        }
        rxSizes.push_back(params.pdcpSdu->GetSize());
        uint8_t firstByte = 0;
        if (params.pdcpSdu->GetSize() > 0)
        {
            params.pdcpSdu->CopyData(&firstByte, 1);
        }
        rxFirstBytes.push_back(firstByte);
    }

    std::vector<uint32_t> rxSizes;     ///< Delivered PDCP SDU byte sizes in arrival order
    std::vector<uint8_t> rxFirstBytes; ///< Delivered PDCP SDU leading bytes in arrival order
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.322 Sec. 5.1.2 entity-epoch tagging, peer entity filtering, and
 *        ReestablishRxSide() invocation in NrNtnRlcAm.
 *
 * Covers:
 *  1. NrRlcTag::SetTxEntityId(m_rlcEntityId) across all 3 transmit paths (new DATA complete and
 *     segmented, retransmitted DATA complete and re-segmented, and STATUS PDU), monotonic entity
 *     IDs across instances, and epoch bump after Reestablish().
 *  2. Intra-CU Inter-DU handover via NrNtnF1UProxy::SwitchDuBearer() after 500 pre-HO SDUs
 *     (UE m_rxNext = 500) where DU 2 starts at SN = 0 (SnDist(0, 500) = 261644 >= 131072):
 *     AcceptPduFromPeerEntity() triggers ReestablishRxSide(), preventing permanent RX blackout.
 *  3. Full RX state cleanup in ReestablishRxSide(): clears stale m_rxMap complete entries and
 *     partial segments (even at m_rxNext = 0), and cancels pending t-Reassembly and
 *     t-StatusProhibit timers.
 *  4. In-flight old-epoch DATA PDUs delayed over long NTN propagation are discarded after peer
 *     switch and cannot corrupt RX delivery, m_rxMap, or STATUS triggers.
 *  5. In-flight old-epoch STATUS PDUs delayed over long NTN propagation are discarded after peer
 *     re-establishment and cannot falsely ACK or falsely NACK new-epoch TX SDUs.
 *  6. Same-entity Reestablish() in 12-bit SN mode triggers peer ReestablishRxSide() while
 *     untagged PDUs (txEntityId == 0) remain accepted without overwriting m_peerRlcEntityId.
 */
class NrNtnRlcAmEntityEpochAndDuSwitchTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnRlcAmEntityEpochAndDuSwitchTestCase()
        : TestCase("NrNtnRlcAm entity epoch tagging, AcceptPduFromPeerEntity, ReestablishRxSide, "
                   "and Intra-CU Inter-DU handover continuity (TS 38.322 Sec. 5.1.2)")
    {
    }

  private:
    /**
     * Create a packet filled with a single marker byte for payload identity checks.
     *
     * @param size Payload size in bytes.
     * @param marker Fill byte written to every position.
     * @return Newly allocated Packet.
     */
    static Ptr<Packet> MakeMarkedPacket(uint32_t size, uint8_t marker)
    {
        std::vector<uint8_t> buf(size, marker);
        return Create<Packet>(buf.data(), size);
    }

    /**
     * Build a synthetic NrNtnRlcAm STATUS PDU carrying an explicit NrRlcTag txEntityId.
     *
     * @param is18Bit True for 18-bit SN format, false for 12-bit.
     * @param ackSn STATUS PDU ACK_SN field.
     * @param nacks List of NACKed sequence numbers.
     * @param txEntityId Transmitting RLC entity ID stamped in NrRlcTag (0 = untagged).
     * @return Serialized STATUS PDU packet with NrRlcTag attached.
     */
    static Ptr<Packet> MakeSyntheticStatusPdu(bool is18Bit,
                                              uint32_t ackSn,
                                              const std::vector<uint32_t>& nacks,
                                              uint32_t txEntityId)
    {
        NrNtnRlcAmHeader hdr;
        hdr.SetControlPdu(is18Bit);
        hdr.SetAckSn(ackSn);
        for (uint32_t nack : nacks)
        {
            hdr.PushNack(nack);
        }
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);
        NrRlcTag tag(Simulator::Now());
        tag.SetTxEntityId(txEntityId);
        pkt->AddByteTag(tag);
        return pkt;
    }

    /**
     * Build a synthetic complete NrNtnRlcAm DATA PDU carrying an explicit NrRlcTag txEntityId.
     *
     * @param is18Bit True for 18-bit SN format, false for 12-bit.
     * @param sn Sequence number.
     * @param payloadSize Payload byte length.
     * @param marker Leading fill byte.
     * @param poll Polling bit.
     * @param txEntityId Transmitting RLC entity ID stamped in NrRlcTag (0 = untagged).
     * @return Serialized DATA PDU packet with NrRlcTag attached.
     */
    static Ptr<Packet> MakeSyntheticDataPdu(bool is18Bit,
                                            uint32_t sn,
                                            uint32_t payloadSize,
                                            uint8_t marker,
                                            bool poll,
                                            uint32_t txEntityId)
    {
        NrNtnRlcAmHeader hdr;
        hdr.SetDataPdu(is18Bit);
        hdr.SetSequenceNumber(sn);
        hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_COMPLETE);
        hdr.SetPollingBit(poll);
        Ptr<Packet> pkt = MakeMarkedPacket(payloadSize, marker);
        pkt->AddHeader(hdr);
        NrRlcTag tag(Simulator::Now());
        tag.SetTxEntityId(txEntityId);
        pkt->AddByteTag(tag);
        return pkt;
    }

    /**
     * Subtest 1: Verify NrRlcTag::SetTxEntityId(m_rlcEntityId) across all 3 NrNtnRlcAm transmit
     * paths (new DATA, retx DATA including re-segmentation, and STATUS PDU) before and after
     * Reestablish().
     */
    void RunTxEntityIdTaggingAllPathsAndReestablish()
    {
        Config::Reset();

        NtnRlcEpochMacProvider aMac;
        NtnRlcEpochMacProvider bMac;
        NtnRlcEpochSduUser aUser;
        NtnRlcEpochSduUser bUser;

        Ptr<NrNtnRlcAm> aRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> bRlc = CreateObject<NrNtnRlcAm>();
        ScopedCleanupGuard cleanup([&]() {
            aMac.peer = nullptr;
            bMac.peer = nullptr;
            if (aRlc)
            {
                aRlc->SetNrMacSapProvider(nullptr);
                aRlc->SetNrRlcSapUser(nullptr);
                aRlc->Dispose();
                aRlc = nullptr;
            }
            if (bRlc)
            {
                bRlc->SetNrMacSapProvider(nullptr);
                bRlc->SetNrRlcSapUser(nullptr);
                bRlc->Dispose();
                bRlc = nullptr;
            }
            Simulator::Destroy();
        });

        aRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        bRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        aRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
        bRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
        aRlc->SetNrMacSapProvider(&aMac);
        bRlc->SetNrMacSapProvider(&bMac);
        aRlc->SetNrRlcSapUser(&aUser);
        bRlc->SetNrRlcSapUser(&bUser);
        aRlc->SetRnti(1);
        aRlc->SetLcId(3);
        bRlc->SetRnti(1);
        bRlc->SetLcId(3);

        // Capture all transmitted PDUs directly without auto-forwarding.
        aMac.peer = nullptr;
        bMac.peer = nullptr;

        auto grantTxOp = [](Ptr<NrNtnRlcAm> rlc, uint32_t bytes) {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = bytes;
            opp.rnti = 1;
            opp.lcid = 3;
            rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        };

        auto enqueueSdu = [](Ptr<NrNtnRlcAm> rlc, uint32_t bytes, uint8_t marker) {
            NrRlcSapProvider::TransmitPdcpPduParameters tp{};
            tp.pdcpPdu = MakeMarkedPacket(bytes, marker);
            tp.rnti = 1;
            tp.lcid = 3;
            rlc->GetNrRlcSapProvider()->TransmitPdcpPdu(tp);
        };

        // 1. Pre-Reestablish new DATA: complete (SN 0) and segmented (SN 1: SI_FIRST + SI_LAST).
        enqueueSdu(aRlc, 100, 0x10);
        enqueueSdu(aRlc, 100, 0x11);
        grantTxOp(aRlc, 104); // SN 0: SI_COMPLETE (exact 4 B hdr + 100 B payload)
        grantTxOp(aRlc, 54);  // SN 1: SI_FIRST (4 B hdr + 50 B)
        grantTxOp(aRlc, 56);  // SN 1: SI_LAST  (6 B hdr + 50 B, SO=50)

        // 2. Pre-Reestablish retx DATA: complete (SN 0) and re-segmented (SN 1: FIRST/MIDDLE/LAST).
        // NACK both SN 0 and SN 1 together so SN 1 stays in m_txedMap while SN 0 retransmits.
        aRlc->GetNrMacSapUser()->ReceivePdu({MakeSyntheticStatusPdu(true, 2, {0, 1}, 0), 1, 3});
        grantTxOp(aRlc, 104); // Retx SN 0: SI_COMPLETE (exact 4 B hdr + 100 B payload)
        grantTxOp(aRlc, 44);  // Retx SN 1: SI_FIRST  (4 B hdr + 40 B)
        grantTxOp(aRlc, 36);  // Retx SN 1: SI_MIDDLE (6 B hdr + 30 B, SO=40)
        grantTxOp(aRlc, 36);  // Retx SN 1: SI_LAST   (6 B hdr + 30 B, SO=70)

        // 3. Pre-Reestablish STATUS PDU on aRlc triggered by a real polled DATA PDU from bRlc.
        enqueueSdu(bRlc, 40, 0x20);
        grantTxOp(bRlc, 80); // bRlc SN 0 with P=1 (txQueue becomes empty)
        NS_TEST_ASSERT_MSG_EQ(bMac.txDatas.size(), 1u, "bRlc must emit 1 initial DATA PDU");
        aRlc->GetNrMacSapUser()->ReceivePdu({bMac.txDatas[0].packetCopy->Copy(), 1, 3});
        grantTxOp(aRlc, 64); // aRlc STATUS PDU

        const std::size_t preReestCount = aMac.txRecords.size();
        NS_TEST_EXPECT_MSG_EQ(preReestCount,
                              8u,
                              "aRlc must emit 8 pre-Reestablish PDUs (3 new, 4 retx, 1 STATUS)");
        NS_TEST_EXPECT_MSG_EQ(aMac.txStatuses.size(),
                              1u,
                              "aRlc must emit 1 pre-Reestablish STATUS PDU");
        if (preReestCount != 8u || bMac.txDatas.empty())
        {
            return;
        }

        const uint32_t idA1 = aMac.txRecords[0].txEntityId;
        const uint32_t idB1 = bMac.txDatas[0].txEntityId;

        NS_TEST_EXPECT_MSG_EQ(aMac.txRecords[0].hasRlcTag,
                              true,
                              "New DATA PDU must carry NrRlcTag");
        NS_TEST_EXPECT_MSG_GT(idA1,
                              0u,
                              "NrNtnRlcAm new DATA PDU must set non-zero NrRlcTag txEntityId");
        NS_TEST_EXPECT_MSG_GT(idB1,
                              idA1,
                              "Distinct NrNtnRlcAm instances must emit strictly increasing "
                              "m_rlcEntityId values");

        for (std::size_t i = 0; i < preReestCount; ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(aMac.txRecords[i].hasRlcTag,
                                  true,
                                  "Pre-Reestablish PDU #" << i << " must carry NrRlcTag");
            NS_TEST_EXPECT_MSG_EQ(aMac.txRecords[i].txEntityId,
                                  idA1,
                                  "All pre-Reestablish new DATA, retx DATA, re-segmented DATA, "
                                  "and STATUS PDUs must carry the same m_rlcEntityId (idx="
                                      << i << ")");
        }
        NS_TEST_EXPECT_MSG_EQ(aMac.txRecords[5].si,
                              NrNtnRlcAmHeader::SI_MIDDLE,
                              "Re-segmented retx must exercise SI_MIDDLE path");
        NS_TEST_EXPECT_MSG_EQ(aMac.txRecords[7].isData,
                              false,
                              "Final pre-Reestablish PDU must be a STATUS control PDU");

        // 4. Reestablish aRlc: ResetEntityEpoch() must bump m_rlcEntityId across all 3 TX paths.
        aRlc->Reestablish();

        enqueueSdu(aRlc, 100, 0x30);
        grantTxOp(aRlc, 120); // Post-Reestablish new DATA SN 0
        aRlc->GetNrMacSapUser()->ReceivePdu({MakeSyntheticStatusPdu(true, 1, {0}, 0), 1, 3});
        grantTxOp(aRlc, 54); // Post-Reestablish retx SN 0: SI_FIRST
        grantTxOp(aRlc, 56); // Post-Reestablish retx SN 0: SI_LAST

        enqueueSdu(bRlc, 40, 0x21);
        grantTxOp(bRlc, 80); // bRlc SN 1 with P=1
        NS_TEST_EXPECT_MSG_EQ(bMac.txDatas.size(), 2u, "bRlc must emit 2nd DATA PDU");
        if (bMac.txDatas.size() < 2u)
        {
            return;
        }
        aRlc->GetNrMacSapUser()->ReceivePdu({bMac.txDatas[1].packetCopy->Copy(), 1, 3});
        grantTxOp(aRlc, 64); // Post-Reestablish STATUS PDU on aRlc

        NS_TEST_EXPECT_MSG_EQ(aMac.txRecords.size(),
                              preReestCount + 4u,
                              "aRlc must emit 4 post-Reestablish PDUs (1 new, 2 retx, 1 STATUS)");
        if (aMac.txRecords.size() != preReestCount + 4u)
        {
            return;
        }

        const uint32_t idA2 = aMac.txRecords[preReestCount].txEntityId;
        NS_TEST_EXPECT_MSG_GT(idA2,
                              idB1,
                              "NrNtnRlcAm::Reestablish() must bump local m_rlcEntityId above all "
                              "previously allocated entities");
        for (std::size_t i = preReestCount; i < aMac.txRecords.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(aMac.txRecords[i].hasRlcTag,
                                  true,
                                  "Post-Reestablish PDU #" << i << " must carry NrRlcTag");
            NS_TEST_EXPECT_MSG_EQ(aMac.txRecords[i].txEntityId,
                                  idA2,
                                  "All post-Reestablish new DATA, retx DATA, and STATUS PDUs must "
                                  "carry bumped m_rlcEntityId (idx="
                                      << i << ")");
        }
        NS_TEST_EXPECT_MSG_EQ(aMac.txRecords.back().isData,
                              false,
                              "Final post-Reestablish PDU must be a STATUS control PDU");
    }

    /**
     * Subtest 2: Verify Intra-CU Inter-DU handover via NrNtnF1UProxy::SwitchDuBearer() after 500
     * pre-HO SDUs (UE m_rxNext = 500) where DU 2 starts fresh at SN = 0.
     *
     * Without AcceptPduFromPeerEntity() + SetTxEntityId(), UE computes
     * SnDist(0, 500) = 261644 >= 131072 and silently discards every DU 2 PDU (permanent blackout).
     */
    void RunIntraCuInterDuHandoverNoRxBlackout()
    {
        Config::Reset();

        NtnRlcEpochMacProvider du1Mac;
        NtnRlcEpochMacProvider du2Mac;
        NtnRlcEpochMacProvider ueMac;
        NtnRlcEpochPdcpUser cuPdcpUser;
        NtnRlcEpochPdcpUser uePdcpUser;

        Ptr<NrPdcp> cuPdcp = CreateObject<NrPdcp>();
        Ptr<NrPdcp> uePdcp = CreateObject<NrPdcp>();
        Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> du2Rlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnF1UProxy> f1u = CreateObject<NrNtnF1UProxy>();

        ScopedCleanupGuard cleanup([&]() {
            du1Mac.peer = nullptr;
            du2Mac.peer = nullptr;
            ueMac.peer = nullptr;
            if (f1u)
            {
                f1u->Dispose();
                f1u = nullptr;
            }
            if (cuPdcp)
            {
                cuPdcp->SetNrPdcpSapUser(nullptr);
                cuPdcp->SetNrRlcSapProvider(nullptr);
                cuPdcp->Dispose();
                cuPdcp = nullptr;
            }
            if (uePdcp)
            {
                uePdcp->SetNrPdcpSapUser(nullptr);
                uePdcp->SetNrRlcSapProvider(nullptr);
                uePdcp->Dispose();
                uePdcp = nullptr;
            }
            for (Ptr<NrNtnRlcAm>* rlcPtr : {&du1Rlc, &ueRlc, &du2Rlc})
            {
                if (*rlcPtr)
                {
                    (*rlcPtr)->SetNrMacSapProvider(nullptr);
                    (*rlcPtr)->SetNrRlcSapUser(nullptr);
                    (*rlcPtr)->Dispose();
                    *rlcPtr = nullptr;
                }
            }
            Simulator::Destroy();
        });

        cuPdcp->SetAttribute("SnFieldLength", UintegerValue(18));
        cuPdcp->SetAttribute("DiscardTimer", TimeValue(MilliSeconds(40)));
        cuPdcp->SetRnti(1);
        cuPdcp->SetLcId(3);
        cuPdcp->SetNrPdcpSapUser(&cuPdcpUser);

        uePdcp->SetAttribute("SnFieldLength", UintegerValue(18));
        uePdcp->SetAttribute("EnableReordering", BooleanValue(true));
        uePdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(100)));
        uePdcp->SetRnti(1);
        uePdcp->SetLcId(3);
        uePdcp->SetNrPdcpSapUser(&uePdcpUser);

        for (Ptr<NrNtnRlcAm> rlc : {du1Rlc, ueRlc, du2Rlc})
        {
            rlc->SetAttribute("SnFieldLength", UintegerValue(18));
            rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(600)));
            rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(100)));
            rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
            rlc->SetAttribute("PollPdu", UintegerValue(64));
            rlc->SetAttribute("PollByte", UintegerValue(1000000));
            rlc->SetLcId(3);
        }
        du1Rlc->SetRnti(1);
        ueRlc->SetRnti(1);
        du2Rlc->SetRnti(7);

        du1Mac.peer = ueRlc->GetNrMacSapUser();
        du2Mac.peer = ueRlc->GetNrMacSapUser();
        ueMac.peer = du1Rlc->GetNrMacSapUser();
        du1Mac.delay = MilliSeconds(10);
        du2Mac.delay = MilliSeconds(10);
        ueMac.delay = MilliSeconds(10);

        du1Rlc->SetNrMacSapProvider(&du1Mac);
        du2Rlc->SetNrMacSapProvider(&du2Mac);
        ueRlc->SetNrMacSapProvider(&ueMac);
        ueRlc->SetNrRlcSapUser(uePdcp->GetNrRlcSapUser());

        f1u->SetAttribute("EnableDddsFlowControl", BooleanValue(false));
        f1u->SetFixedOneWayDelay(MilliSeconds(5));
        f1u->AttachToBearer(cuPdcp, du1Rlc);

        constexpr uint32_t kPreHoSdus = 500;
        constexpr uint32_t kForwardedSdus = 3;
        constexpr uint32_t kNewPostHoSdus = 17;
        constexpr uint32_t kTotalPostHoSdus = kForwardedSdus + kNewPostHoSdus;

        // Phase 1: Deliver 500 SDUs over DU 1 so UE NrNtnRlcAm advances m_rxNext to 500.
        Simulator::Schedule(MilliSeconds(1), [cuPdcp]() {
            for (uint32_t i = 0; i < kPreHoSdus; ++i)
            {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{};
                p.pdcpSdu = MakeMarkedPacket(32, static_cast<uint8_t>(i & 0xFFU));
                p.rnti = 1;
                p.lcid = 3;
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            }
        });

        Simulator::Schedule(MilliSeconds(7), [du1Rlc]() {
            for (uint32_t i = 0; i < kPreHoSdus; ++i)
            {
                NrMacSapUser::TxOpportunityParameters opp{};
                opp.bytes = 64;
                opp.rnti = 1;
                opp.lcid = 3;
                du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            }
        });

        Simulator::Schedule(MilliSeconds(20), [ueRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 64;
            opp.rnti = 1;
            opp.lcid = 3;
            ueRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        // Phase 2: At t=92 ms (after pre-HO DiscardTimer expired at 41 ms), transmit 3 SDUs
        // (PDCP SN 500..502) that are lost on DU 1 air link, leaving UE m_rxNext == 500.
        uint32_t ueRxBeforeSwitch = 0;
        uint32_t du1TxAckBeforeSwitch = 0;
        Simulator::Schedule(MilliSeconds(90), [&]() {
            ueRxBeforeSwitch = static_cast<uint32_t>(uePdcpUser.rxSizes.size());
            du1TxAckBeforeSwitch = du1Rlc->GetTxNextAck();
            du1Mac.dropAll = true;
        });

        Simulator::Schedule(MilliSeconds(92), [cuPdcp]() {
            for (uint32_t i = 0; i < kForwardedSdus; ++i)
            {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{};
                p.pdcpSdu = MakeMarkedPacket(40, static_cast<uint8_t>(0xC0U + i));
                p.rnti = 1;
                p.lcid = 3;
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            }
        });

        Simulator::Schedule(MilliSeconds(98), [du1Rlc]() {
            for (uint32_t i = 0; i < kForwardedSdus; ++i)
            {
                NrMacSapUser::TxOpportunityParameters opp{};
                opp.bytes = 64;
                opp.rnti = 1;
                opp.lcid = 3;
                du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            }
        });

        // Phase 3: Intra-CU Inter-DU handover at t=100 ms: DU 2 starts fresh at RLC SN = 0.
        Simulator::Schedule(MilliSeconds(100), [&]() {
            ueMac.peer = du2Rlc->GetNrMacSapUser();
            f1u->SwitchDuBearer(du2Rlc, NrNtnF1UProxy::DelayProviderCallback(), 7, 3);
            cuPdcp->SetRnti(7);
        });

        Simulator::Schedule(MilliSeconds(101), [cuPdcp]() {
            for (uint32_t i = 0; i < kNewPostHoSdus; ++i)
            {
                NrPdcpSapProvider::TransmitPdcpSduParameters p{};
                p.pdcpSdu = MakeMarkedPacket(40, static_cast<uint8_t>(0xC0U + kForwardedSdus + i));
                p.rnti = 7;
                p.lcid = 3;
                cuPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(p);
            }
        });

        Simulator::Schedule(MilliSeconds(107), [du2Rlc]() {
            for (uint32_t i = 0; i < kTotalPostHoSdus; ++i)
            {
                NrMacSapUser::TxOpportunityParameters opp{};
                opp.bytes = 64;
                opp.rnti = 7;
                opp.lcid = 3;
                du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            }
        });

        Simulator::Schedule(MilliSeconds(125), [ueRlc]() {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = 64;
            opp.rnti = 1;
            opp.lcid = 3;
            ueRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        Simulator::Stop(MilliSeconds(200));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(ueRxBeforeSwitch,
                              kPreHoSdus,
                              "Precondition: all 500 pre-HO SDUs must reach UE over DU 1");
        NS_TEST_EXPECT_MSG_EQ(du1TxAckBeforeSwitch,
                              kPreHoSdus,
                              "Precondition: DU 1 must receive STATUS ACK for all 500 pre-HO SDUs");
        NS_TEST_EXPECT_MSG_EQ(f1u->GetStats().duSwitchCount,
                              1u,
                              "F1-U proxy must record exactly 1 DU switch");
        NS_TEST_EXPECT_MSG_EQ(f1u->GetStats().forwardedTxSduCount,
                              kForwardedSdus,
                              "F1-U SwitchDuBearer must forward 3 unacked PDCP SDUs to DU 2");
        NS_TEST_EXPECT_MSG_EQ(du2Rlc->GetTxNext(),
                              kTotalPostHoSdus,
                              "DU 2 NrNtnRlcAm must transmit SN 0..19 after DU switch");

        if (!du1Mac.txDatas.empty() && !du2Mac.txDatas.empty())
        {
            NS_TEST_EXPECT_MSG_GT(du1Mac.txDatas[0].txEntityId,
                                  0u,
                                  "DU 1 PDUs must carry non-zero m_rlcEntityId");
            NS_TEST_EXPECT_MSG_GT(du2Mac.txDatas[0].txEntityId,
                                  du1Mac.txDatas[0].txEntityId,
                                  "DU 2 NrNtnRlcAm must carry a higher m_rlcEntityId than DU 1");
        }

        NS_TEST_EXPECT_MSG_EQ(
            uePdcpUser.rxSizes.size(),
            kPreHoSdus + kTotalPostHoSdus,
            "UE NrNtnRlcAm must invoke ReestablishRxSide() on DU 2 epoch change and deliver all "
            "20 post-HO SDUs instead of blacking out at SnDist(0, 500) = 261644 >= 131072");

        if (uePdcpUser.rxSizes.size() == kPreHoSdus + kTotalPostHoSdus)
        {
            for (uint32_t i = 0; i < kTotalPostHoSdus; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(uePdcpUser.rxSizes[kPreHoSdus + i],
                                      40u,
                                      "Post-HO SDU #" << i << " size mismatch");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(uePdcpUser.rxFirstBytes[kPreHoSdus + i]),
                    static_cast<uint32_t>(0xC0U + i),
                    "Post-HO SDU #" << i << " payload ordering mismatch");
            }
        }

        NS_TEST_EXPECT_MSG_EQ(du2Rlc->GetTxNextAck(),
                              kTotalPostHoSdus,
                              "Post-HO STATUS PDU from UE must acknowledge DU 2 SN 0..19 "
                              "(not report stale ACK_SN = 500)");
    }

    /**
     * Subtest 3: Verify ReestablishRxSide() clears full RX state (out-of-order m_rxMap entries,
     * partial segments at m_rxNext == 0, pending t-Reassembly, and pending t-StatusProhibit).
     */
    void RunReestablishRxSideFullStateReset()
    {
        // --- Part A: Out-of-order m_rxMap + active t-Reassembly + active t-StatusProhibit ---
        {
            Config::Reset();

            NtnRlcEpochMacProvider du1Mac;
            NtnRlcEpochMacProvider du2Mac;
            NtnRlcEpochMacProvider ueMac;
            NtnRlcEpochSduUser du1User;
            NtnRlcEpochSduUser du2User;
            NtnRlcEpochSduUser ueUser;

            Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> du2Rlc = CreateObject<NrNtnRlcAm>();

            ScopedCleanupGuard cleanup([&]() {
                du1Mac.peer = nullptr;
                du2Mac.peer = nullptr;
                ueMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* rlcPtr : {&du1Rlc, &ueRlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            for (Ptr<NrNtnRlcAm> rlc : {du1Rlc, ueRlc, du2Rlc})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(5)));
                rlc->SetAttribute("PollPdu", UintegerValue(64));
                rlc->SetAttribute("PollByte", UintegerValue(1000000));
                rlc->SetRnti(1);
                rlc->SetLcId(3);
            }
            ueRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(40)));
            ueRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(120)));

            du1Mac.peer = ueRlc->GetNrMacSapUser();
            du2Mac.peer = ueRlc->GetNrMacSapUser();
            ueMac.peer = du1Rlc->GetNrMacSapUser();
            du1Mac.delay = MilliSeconds(5);
            du2Mac.delay = MilliSeconds(5);
            ueMac.delay = MilliSeconds(5);

            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);
            ueRlc->SetNrMacSapProvider(&ueMac);
            du1Rlc->SetNrRlcSapUser(&du1User);
            du2Rlc->SetNrRlcSapUser(&du2User);
            ueRlc->SetNrRlcSapUser(&ueUser);

            // t=0 ms: DU 1 sends SN 0 (P=1) -> UE delivers SN 0 at t=5 ms, learns E_du1.
            Simulator::Schedule(MilliSeconds(0), [du1Rlc]() {
                du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(60, 0xA0), 1, 3});
                du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({100, 0, 0, 0, 1, 3});
            });

            // t=10 ms: UE emits STATUS #0 to DU 1, arming 120 ms t-StatusProhibit (until t=130 ms).
            Simulator::Schedule(MilliSeconds(10), [ueRlc]() {
                ueRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
            });

            // t=15 ms: DU 1 drops SN 1, delivers SN 2 complete (77 B, 0xA2) and SN 3 SI_FIRST
            // -> UE buffers m_rxMap[2], m_rxMap[3] and arms 40 ms t-Reassembly (due at t=60 ms).
            Simulator::Schedule(MilliSeconds(15), [&]() {
                du1Mac.dropOnceDataSns = {1};
                du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(77, 0xA1), 1, 3});
                du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(77, 0xA2), 1, 3});
                du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(80, 0xA3), 1, 3});
                du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({100, 0, 0, 0, 1, 3}); // SN 1 drop
                du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({100, 0, 0, 0, 1, 3}); // SN 2 ok
                du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({44, 0, 0, 0, 1, 3});  // SN 3 first
            });

            // t=30 ms: DU 2 takes over and transmits SN 0 (111 B, 0xB0) and SN 1 (112 B, 0xB1, P=1)
            // -> arrive at UE at t=35 ms, triggering ReestablishRxSide() before either DU 1 timer
            // expires.
            Simulator::Schedule(MilliSeconds(30), [&]() {
                ueMac.peer = du2Rlc->GetNrMacSapUser();
                du2Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(111, 0xB0), 1, 3});
                du2Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(112, 0xB1), 1, 3});
                du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity({150, 0, 0, 0, 1, 3});
                du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity({150, 0, 0, 0, 1, 3});
            });

            // t=40 ms (still 90 ms before DU 1's old t-StatusProhibit expires at t=130 ms!):
            // ReestablishRxSide() cancelled t-StatusProhibit, so UE must emit STATUS #1
            // immediately.
            Simulator::Schedule(MilliSeconds(40), [ueRlc]() {
                ueRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
            });

            // t=170 ms (after both DU 1's old t-Reassembly at t=60 ms and DU 2's new 120 ms
            // t-StatusProhibit at t=160 ms): no stale STATUS PDU may fire.
            Simulator::Schedule(MilliSeconds(170), [ueRlc]() {
                ueRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
            });

            Simulator::Stop(MilliSeconds(200));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                ueUser.rxSizes.size(),
                3u,
                "UE must deliver exactly 3 SDUs (DU1 SN 0 + DU2 SN 0,1) without leaking DU1 "
                "stale buffered m_rxMap[2]");
            if (ueUser.rxSizes.size() == 3u)
            {
                NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes[0], 60u, "SDU 0 must be DU1 SN 0");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.rxFirstBytes[0]),
                                      0xA0u,
                                      "SDU 0 marker mismatch");
                NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes[1], 111u, "SDU 1 must be DU2 SN 0");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.rxFirstBytes[1]),
                                      0xB0u,
                                      "SDU 1 marker mismatch");
                NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes[2], 112u, "SDU 2 must be DU2 SN 1");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.rxFirstBytes[2]),
                                      0xB1u,
                                      "SDU 2 marker mismatch");
            }

            NS_TEST_EXPECT_MSG_EQ(
                ueMac.txStatuses.size(),
                2u,
                "ReestablishRxSide() must cancel old t-StatusProhibit (allowing STATUS #1 at "
                "t=40 ms) and old t-Reassembly (preventing stale STATUS at t=170 ms)");
            if (ueMac.txStatuses.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_EQ(ueMac.txStatuses[1].time,
                                      MilliSeconds(40),
                                      "DU 2 STATUS PDU must be sent immediately at t=40 ms");
                NS_TEST_EXPECT_MSG_EQ(ueMac.txStatuses[1].ackSn,
                                      2u,
                                      "DU 2 STATUS PDU ACK_SN must equal 2");
                NS_TEST_EXPECT_MSG_EQ(ueMac.txStatuses[1].nacks.size(),
                                      0u,
                                      "DU 2 STATUS PDU must report zero stale NACKs from DU 1");
            }
            NS_TEST_EXPECT_MSG_EQ(du2Rlc->GetTxNextAck(),
                                  2u,
                                  "DU 2 TX_Next_Ack must reach 2 after post-reset STATUS PDU");
        }

        // --- Part B: Partial SI_LAST segment in m_rxMap[0] while m_rxNext == 0 ---
        {
            Config::Reset();

            NtnRlcEpochMacProvider du1Mac;
            NtnRlcEpochMacProvider du2Mac;
            NtnRlcEpochMacProvider ueMac;
            NtnRlcEpochSduUser du1User;
            NtnRlcEpochSduUser du2User;
            NtnRlcEpochSduUser ueUser;

            Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> du2Rlc = CreateObject<NrNtnRlcAm>();

            ScopedCleanupGuard cleanup([&]() {
                du1Mac.peer = nullptr;
                du2Mac.peer = nullptr;
                ueMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* rlcPtr : {&du1Rlc, &ueRlc, &du2Rlc})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            for (Ptr<NrNtnRlcAm> rlc : {du1Rlc, ueRlc, du2Rlc})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(5)));
                rlc->SetRnti(1);
                rlc->SetLcId(3);
            }
            du1Mac.peer = ueRlc->GetNrMacSapUser();
            du2Mac.peer = ueRlc->GetNrMacSapUser();
            du1Mac.delay = MilliSeconds(2);
            du2Mac.delay = MilliSeconds(2);
            du1Rlc->SetNrMacSapProvider(&du1Mac);
            du2Rlc->SetNrMacSapProvider(&du2Mac);
            ueRlc->SetNrMacSapProvider(&ueMac);
            du1Rlc->SetNrRlcSapUser(&du1User);
            du2Rlc->SetNrRlcSapUser(&du2User);
            ueRlc->SetNrRlcSapUser(&ueUser);

            // DU 1 drops SI_FIRST (40 B) and delivers SI_LAST (SO=40, 40 B) of an 80 B SN 0,
            // contaminating m_rxMap[0] with segments[40] while m_rxNext remains 0.
            Simulator::Schedule(MilliSeconds(0), [&]() {
                du1Mac.dropNextDataCount = 1;
                du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(80, 0xAA), 1, 3});
                du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({44, 0, 0, 0, 1, 3}); // drop FIRST
                du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({46, 0, 0, 0, 1, 3}); // send LAST
            });

            // DU 2 sends a 60 B SN 0 segmented as SI_FIRST (30 B) + SI_LAST (SO=30, 30 B).
            // Without ReestablishRxSide() clearing m_rxMap[0], stale segments[40] breaks
            // contiguity and SN 0 can never reassemble.
            Simulator::Schedule(MilliSeconds(10), [du2Rlc]() {
                du2Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(60, 0xC5), 1, 3});
                du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity({34, 0, 0, 0, 1, 3}); // SI_FIRST
                du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity({36, 0, 0, 0, 1, 3}); // SI_LAST
            });

            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                ueUser.rxSizes.size(),
                1u,
                "ReestablishRxSide() must purge partial m_rxMap[0] segment from DU 1 even when "
                "m_rxNext == 0 so DU 2 segmented SN 0 reassembles cleanly");
            if (ueUser.rxSizes.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes[0], 60u, "Reassembled DU 2 SN 0 must be 60 B");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.rxFirstBytes[0]),
                                      0xC5u,
                                      "Reassembled DU 2 SN 0 payload must belong to DU 2");
            }
        }
    }

    /**
     * Subtest 4: Verify in-flight old-epoch DATA PDUs delayed by 240 ms NTN propagation are
     * discarded after DU switch and cannot corrupt RX delivery, m_rxMap, or STATUS polling.
     */
    void RunOldEpochInFlightDataPduDiscarded()
    {
        Config::Reset();

        NtnRlcEpochMacProvider du1Mac;
        NtnRlcEpochMacProvider du2Mac;
        NtnRlcEpochMacProvider ueMac;
        NtnRlcEpochSduUser du1User;
        NtnRlcEpochSduUser du2User;
        NtnRlcEpochSduUser ueUser;

        Ptr<NrNtnRlcAm> du1Rlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> du2Rlc = CreateObject<NrNtnRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            du1Mac.peer = nullptr;
            du2Mac.peer = nullptr;
            ueMac.peer = nullptr;
            for (Ptr<NrNtnRlcAm>* rlcPtr : {&du1Rlc, &ueRlc, &du2Rlc})
            {
                if (*rlcPtr)
                {
                    (*rlcPtr)->SetNrMacSapProvider(nullptr);
                    (*rlcPtr)->SetNrRlcSapUser(nullptr);
                    (*rlcPtr)->Dispose();
                    *rlcPtr = nullptr;
                }
            }
            Simulator::Destroy();
        });

        for (Ptr<NrNtnRlcAm> rlc : {du1Rlc, ueRlc, du2Rlc})
        {
            rlc->SetAttribute("SnFieldLength", UintegerValue(18));
            rlc->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(5)));
            rlc->SetAttribute("PollPdu", UintegerValue(64));
            rlc->SetAttribute("PollByte", UintegerValue(1000000));
            rlc->SetRnti(1);
            rlc->SetLcId(3);
        }
        ueRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(40)));
        ueRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));

        du1Mac.peer = ueRlc->GetNrMacSapUser();
        du2Mac.peer = ueRlc->GetNrMacSapUser();
        ueMac.peer = du2Rlc->GetNrMacSapUser();
        du1Mac.delay = MilliSeconds(10);
        du2Mac.delay = MilliSeconds(10);
        ueMac.delay = MilliSeconds(10);

        du1Rlc->SetNrMacSapProvider(&du1Mac);
        du2Rlc->SetNrMacSapProvider(&du2Mac);
        ueRlc->SetNrMacSapProvider(&ueMac);
        du1Rlc->SetNrRlcSapUser(&du1User);
        du2Rlc->SetNrRlcSapUser(&du2User);
        ueRlc->SetNrRlcSapUser(&ueUser);

        // t=0 ms: DU 1 sends SN 0 (50 B, 0xA0) -> arrives at UE at t=10 ms, learning E_du1.
        // Enqueue SN 0..3; send SN 0 immediately so SN 0 has P=0, then capture SN 1 and SN 3 (P=1)
        // to replay after a 240 ms GEO propagation delay (at t=250 ms).
        Ptr<Packet> delayedOldSn1;
        Ptr<Packet> delayedOldSn3Polled;

        Simulator::Schedule(MilliSeconds(0), [du1Rlc]() {
            du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(50, 0xA0), 1, 3});
            du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(99, 0xE1), 1, 3});
            du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(99, 0xE2), 1, 3});
            du1Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(99, 0xE3), 1, 3});
            du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({54, 0, 0, 0, 1, 3}); // SN 0 -> UE
        });

        Simulator::Schedule(MilliSeconds(10), [&]() {
            du1Mac.dropAll = true;
            du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({103, 0, 0, 0, 1, 3}); // SN 1 (0xE1)
            du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({103, 0, 0, 0, 1, 3}); // SN 2 (drop)
            du1Rlc->GetNrMacSapUser()->NotifyTxOpportunity({103, 0, 0, 0, 1, 3}); // SN 3 (P=1)
            if (du1Mac.txDatas.size() >= 4u)
            {
                delayedOldSn1 = du1Mac.txDatas[1].packetCopy->Copy();
                delayedOldSn3Polled = du1Mac.txDatas[3].packetCopy->Copy();
            }
        });

        // t=50 ms: DU 2 takes over and transmits SN 0 (150 B, 0xD0, P=0) -> arrives at UE t=60 ms.
        Simulator::Schedule(MilliSeconds(50), [du2Rlc]() {
            du2Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(150, 0xD0), 1, 3});
            du2Rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(150, 0xD1), 1, 3});
            du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity({154, 0, 0, 0, 1, 3}); // SN 0 (P=0)
        });

        // t=250 ms: Delayed old-epoch DU 1 PDUs (SN 1 aliasing DU 2 SN 1, and SN 3 with P=1)
        // arrive after 240 ms GEO propagation delay -> both must be discarded.
        uint32_t ueRxCountAt245 = 0;
        uint32_t ueRxCountAt265 = 0;
        uint32_t ueStatusCountAt265 = 0;
        Simulator::Schedule(MilliSeconds(245), [&]() {
            ueRxCountAt245 = static_cast<uint32_t>(ueUser.rxSizes.size());
        });

        Simulator::Schedule(MilliSeconds(250), [&]() {
            if (delayedOldSn1)
            {
                ueRlc->GetNrMacSapUser()->ReceivePdu({delayedOldSn1, 1, 3});
            }
            if (delayedOldSn3Polled)
            {
                ueRlc->GetNrMacSapUser()->ReceivePdu({delayedOldSn3Polled, 1, 3});
            }
        });

        // t=260 ms: Grant UE TX opportunity; old-epoch P=1 must NOT trigger any STATUS PDU.
        Simulator::Schedule(MilliSeconds(260), [ueRlc]() {
            ueRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
        });

        Simulator::Schedule(MilliSeconds(265), [&]() {
            ueRxCountAt265 = static_cast<uint32_t>(ueUser.rxSizes.size());
            ueStatusCountAt265 = static_cast<uint32_t>(ueMac.txStatuses.size());
        });

        // t=280 ms: DU 2 sends its real SN 1 (150 B, 0xD1, P=1) -> arrives at UE at t=290 ms.
        Simulator::Schedule(MilliSeconds(280), [du2Rlc]() {
            du2Rlc->GetNrMacSapUser()->NotifyTxOpportunity({200, 0, 0, 0, 1, 3}); // SN 1 (P=1)
        });

        // t=300 ms: UE emits STATUS for DU 2 (ACK_SN=2, 0 NACKs).
        // t=360 ms: Past t-Reassembly from t=250 ms; verify no stale NACK STATUS is emitted.
        Simulator::Schedule(MilliSeconds(300), [ueRlc]() {
            ueRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
        });
        Simulator::Schedule(MilliSeconds(360), [ueRlc]() {
            ueRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
        });

        Simulator::Stop(MilliSeconds(400));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(
            ueRxCountAt245,
            2u,
            "DU 2 SN 0 must trigger ReestablishRxSide() and deliver before old-epoch PDUs arrive");
        NS_TEST_EXPECT_MSG_EQ(
            ueRxCountAt265,
            2u,
            "Delayed old-epoch DATA SN 1 from DU 1 must be discarded and not delivered");
        NS_TEST_EXPECT_MSG_EQ(
            ueStatusCountAt265,
            0u,
            "Delayed old-epoch DATA SN 3 (P=1) from DU 1 must be discarded without triggering "
            "a STATUS PDU");
        NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes.size(),
                              3u,
                              "UE must deliver exactly DU1 SN 0, DU2 SN 0, and real DU2 SN 1");
        if (ueUser.rxSizes.size() == 3u)
        {
            NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes[0], 50u, "SDU 0 must be DU1 SN 0");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.rxFirstBytes[0]),
                                  0xA0u,
                                  "SDU 0 marker mismatch");
            NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes[1], 150u, "SDU 1 must be DU2 SN 0");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.rxFirstBytes[1]),
                                  0xD0u,
                                  "SDU 1 marker mismatch");
            NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes[2],
                                  150u,
                                  "SDU 2 must be real DU2 SN 1 (not 0xE1)");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.rxFirstBytes[2]),
                                  0xD1u,
                                  "SDU 2 marker must be 0xD1");
        }
        NS_TEST_EXPECT_MSG_EQ(
            ueMac.txStatuses.size(),
            1u,
            "Only 1 STATUS PDU (for real DU 2 SN 1 poll) may be sent; old-epoch SN 3 must not "
            "pollute m_rxMap or arm t-Reassembly");
        if (!ueMac.txStatuses.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(ueMac.txStatuses[0].ackSn,
                                  2u,
                                  "STATUS PDU for DU 2 must report ACK_SN = 2");
            NS_TEST_EXPECT_MSG_EQ(ueMac.txStatuses[0].nacks.size(),
                                  0u,
                                  "STATUS PDU for DU 2 must have zero NACKs");
        }
        NS_TEST_EXPECT_MSG_EQ(du2Rlc->GetTxNextAck(), 2u, "DU 2 TX_Next_Ack must advance to 2");
    }

    /**
     * Subtest 5: Verify in-flight old-epoch STATUS PDUs delayed by long NTN propagation are
     * discarded and cannot corrupt TX state via either false ACK (Part A) or false NACK (Part B).
     */
    void RunOldEpochInFlightStatusPduDiscarded()
    {
        // --- Part A: Delayed old-epoch STATUS PDU attempting false ACK ---
        {
            Config::Reset();

            NtnRlcEpochMacProvider txMac;
            NtnRlcEpochMacProvider rxOldMac;
            NtnRlcEpochMacProvider rxNewMac;
            NtnRlcEpochSduUser txUser;
            NtnRlcEpochSduUser rxOldUser;
            NtnRlcEpochSduUser rxNewUser;

            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxOld = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxNew = CreateObject<NrNtnRlcAm>();

            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                rxOldMac.peer = nullptr;
                rxNewMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* rlcPtr : {&txRlc, &rxOld, &rxNew})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            for (Ptr<NrNtnRlcAm> rlc : {txRlc, rxOld, rxNew})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("PollPdu", UintegerValue(64));
                rlc->SetAttribute("PollByte", UintegerValue(1000000));
                rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
                rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(20)));
                rlc->SetRnti(1);
                rlc->SetLcId(3);
            }
            txRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(150)));

            txMac.peer = rxOld->GetNrMacSapUser();
            txMac.delay = MilliSeconds(2);
            rxOldMac.peer = txRlc->GetNrMacSapUser();
            rxOldMac.dropAllStatuses = true; // Capture old STATUS to replay after 245 ms delay
            rxNewMac.peer = txRlc->GetNrMacSapUser();
            rxNewMac.delay = MilliSeconds(5);

            txRlc->SetNrMacSapProvider(&txMac);
            rxOld->SetNrMacSapProvider(&rxOldMac);
            rxNew->SetNrMacSapProvider(&rxNewMac);
            txRlc->SetNrRlcSapUser(&txUser);
            rxOld->SetNrRlcSapUser(&rxOldUser);
            rxNew->SetNrRlcSapUser(&rxNewUser);

            Ptr<Packet> delayedOldAckStatus;

            // Phase 1: Old epoch rxOld receives SN 0..2 and generates real STATUS (ACK_SN=3).
            Simulator::Schedule(MilliSeconds(0), [txRlc]() {
                for (uint32_t i = 0; i < 3; ++i)
                {
                    txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                        {MakeMarkedPacket(80, static_cast<uint8_t>(0x10U + i)), 1, 3});
                    txRlc->GetNrMacSapUser()->NotifyTxOpportunity({120, 0, 0, 0, 1, 3});
                }
            });

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rxOld->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
                if (!rxOldMac.txStatuses.empty())
                {
                    delayedOldAckStatus = rxOldMac.txStatuses[0].packetCopy->Copy();
                }
            });

            // Phase 2: Re-establish txRlc and bind to new peer rxNew (E_rxNew > E_rxOld).
            // Deliver SN 0 and receive real STATUS (ACK_SN=1, E_rxNew) so txRlc learns E_rxNew.
            Simulator::Schedule(MilliSeconds(20), [&]() {
                txRlc->Reestablish();
                txMac.peer = rxNew->GetNrMacSapUser();
                txMac.delay = MilliSeconds(5);
            });

            Simulator::Schedule(MilliSeconds(25), [txRlc]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(100, 0xF0), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({140, 0, 0, 0, 1, 3}); // SN 0 (P=1)
            });

            Simulator::Schedule(MilliSeconds(35), [rxNew]() {
                rxNew->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3}); // ACK_SN=1
            });

            // At t=200 ms: transmit SN 1 (dropped once) and SN 2 (P=1, delivered to rxNew),
            // arming txRlc's 150 ms t-PollRetransmit (due at t=350 ms).
            Simulator::Schedule(MilliSeconds(200), [&]() {
                txMac.dropOnceDataSns = {1};
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(100, 0xF1), 1, 3});
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(100, 0xF2), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({140, 0, 0, 0, 1, 3}); // SN 1 drop
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({140, 0, 0, 0, 1, 3}); // SN 2 P=1
            });

            // Phase 3: At t=250 ms, delayed old-epoch STATUS (ACK_SN=3, E_rxOld < E_rxNew)
            // arrives at txRlc -> must be discarded without advancing TX_Next_Ack or cancelling
            // t-PollRetransmit.
            uint32_t txNextAckAt255 = 0;
            Simulator::Schedule(MilliSeconds(250), [&]() {
                if (delayedOldAckStatus)
                {
                    txRlc->GetNrMacSapUser()->ReceivePdu({delayedOldAckStatus, 1, 3});
                }
            });

            Simulator::Schedule(MilliSeconds(255),
                                [&]() { txNextAckAt255 = txRlc->GetTxNextAck(); });

            // Phase 4: After t-PollRetransmit expires at t=350 ms, grant txRlc at t=355 ms to
            // retransmit SN 1, then grant rxNew at t=380 ms for final real STATUS (ACK_SN=3).
            Simulator::Schedule(MilliSeconds(355), [txRlc]() {
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({140, 0, 0, 0, 1, 3});
            });

            Simulator::Schedule(MilliSeconds(380), [rxNew]() {
                rxNew->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
            });

            Simulator::Stop(MilliSeconds(420));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rxOldMac.txStatuses.size(),
                                  1u,
                                  "Precondition: rxOld must emit 1 old-epoch STATUS PDU");
            if (!rxOldMac.txStatuses.empty() && !rxNewMac.txStatuses.empty())
            {
                NS_TEST_EXPECT_MSG_GT(rxOldMac.txStatuses[0].txEntityId,
                                      0u,
                                      "rxOld STATUS PDU must carry non-zero txEntityId");
                NS_TEST_EXPECT_MSG_GT(rxNewMac.txStatuses[0].txEntityId,
                                      rxOldMac.txStatuses[0].txEntityId,
                                      "rxNew STATUS PDU must carry higher txEntityId than rxOld");
            }
            NS_TEST_EXPECT_MSG_EQ(
                txNextAckAt255,
                1u,
                "Delayed old-epoch STATUS PDU (ACK_SN=3) must be discarded and must NOT falsely "
                "ACK unacknowledged new-epoch SN 1 and SN 2");
            NS_TEST_EXPECT_MSG_EQ(
                rxNewUser.rxSizes.size(),
                3u,
                "txRlc must retain SN 1 and keep t-PollRetransmit alive after discarding old "
                "STATUS PDU so SN 1 recovers and rxNew delivers all 3 SDUs");
            if (rxNewUser.rxSizes.size() == 3u)
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxNewUser.rxFirstBytes[0]),
                                      0xF0u,
                                      "rxNew SDU 0 mismatch");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxNewUser.rxFirstBytes[1]),
                                      0xF1u,
                                      "rxNew SDU 1 mismatch");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxNewUser.rxFirstBytes[2]),
                                      0xF2u,
                                      "rxNew SDU 2 mismatch");
            }
            NS_TEST_EXPECT_MSG_EQ(txRlc->GetTxNextAck(),
                                  3u,
                                  "txRlc TX_Next_Ack must reach 3 after real rxNew STATUS PDU");
        }

        // --- Part B: Delayed old-epoch STATUS PDU attempting false NACK ---
        {
            Config::Reset();

            NtnRlcEpochMacProvider txMac;
            NtnRlcEpochMacProvider rxOldMac;
            NtnRlcEpochMacProvider rxNewMac;
            NtnRlcEpochSduUser txUser;
            NtnRlcEpochSduUser rxOldUser;
            NtnRlcEpochSduUser rxNewUser;

            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxOld = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxNew = CreateObject<NrNtnRlcAm>();

            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                rxOldMac.peer = nullptr;
                rxNewMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* rlcPtr : {&txRlc, &rxOld, &rxNew})
                {
                    if (*rlcPtr)
                    {
                        (*rlcPtr)->SetNrMacSapProvider(nullptr);
                        (*rlcPtr)->SetNrRlcSapUser(nullptr);
                        (*rlcPtr)->Dispose();
                        *rlcPtr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            for (Ptr<NrNtnRlcAm> rlc : {txRlc, rxOld, rxNew})
            {
                rlc->SetAttribute("SnFieldLength", UintegerValue(18));
                rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(600)));
                rlc->SetAttribute("PollPdu", UintegerValue(64));
                rlc->SetAttribute("PollByte", UintegerValue(1000000));
                rlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(10)));
                rlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(10)));
                rlc->SetRnti(1);
                rlc->SetLcId(3);
            }

            txMac.peer = rxOld->GetNrMacSapUser();
            txMac.delay = MilliSeconds(5);
            txMac.dropOnceDataSns = {1};
            rxOldMac.peer = txRlc->GetNrMacSapUser();
            rxOldMac.dropAllStatuses = true;
            rxNewMac.peer = txRlc->GetNrMacSapUser();
            rxNewMac.delay = MilliSeconds(5);

            txRlc->SetNrMacSapProvider(&txMac);
            rxOld->SetNrMacSapProvider(&rxOldMac);
            rxNew->SetNrMacSapProvider(&rxNewMac);
            txRlc->SetNrRlcSapUser(&txUser);
            rxOld->SetNrRlcSapUser(&rxOldUser);
            rxNew->SetNrRlcSapUser(&rxNewUser);

            Ptr<Packet> delayedOldNackStatus;

            // Phase 1: Old epoch rxOld misses SN 1, receives SN 0 and SN 2 -> after t-Reassembly
            // at t=15 ms, emits real STATUS (ACK_SN=3, NACK={1}, E_rxOld).
            Simulator::Schedule(MilliSeconds(0), [txRlc]() {
                for (uint32_t i = 0; i < 3; ++i)
                {
                    txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                        {MakeMarkedPacket(80, static_cast<uint8_t>(0x20U + i)), 1, 3});
                    txRlc->GetNrMacSapUser()->NotifyTxOpportunity({120, 0, 0, 0, 1, 3});
                }
            });

            Simulator::Schedule(MilliSeconds(25), [&]() {
                rxOld->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
                if (!rxOldMac.txStatuses.empty())
                {
                    delayedOldNackStatus = rxOldMac.txStatuses[0].packetCopy->Copy();
                }
            });

            // Phase 2: Re-establish txRlc and bind to rxNew (50 ms air delay so SN 1..2 are in
            // flight when the delayed old-epoch NACK STATUS arrives).
            Simulator::Schedule(MilliSeconds(40), [&]() {
                txRlc->Reestablish();
                txMac.peer = rxNew->GetNrMacSapUser();
                txMac.delay = MilliSeconds(50);
            });

            Simulator::Schedule(MilliSeconds(45), [txRlc]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(100, 0xE0), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({140, 0, 0, 0, 1, 3}); // SN 0
            });

            Simulator::Schedule(MilliSeconds(100), [rxNew]() {
                rxNew->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3}); // ACK_SN=1
            });

            std::size_t txDatasAt255 = 0;
            Simulator::Schedule(MilliSeconds(250), [txRlc]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(100, 0xE1), 1, 3});
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeMarkedPacket(100, 0xE2), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({140, 0, 0, 0, 1, 3}); // SN 1
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({140, 0, 0, 0, 1, 3}); // SN 2
            });

            Simulator::Schedule(MilliSeconds(255), [&]() {
                txDatasAt255 = txMac.txDatas.size();
                txMac.maxRetxBsrBytes = 0;
            });

            // Phase 3: At t=265 ms (240 ms delay), deliver old-epoch STATUS (ACK_SN=3, NACK={1}).
            // Grant txRlc at t=270 ms to verify zero spurious retransmission is triggered.
            std::size_t txDatasAt275 = 0;
            uint32_t retxBsrAt275 = 0;
            uint32_t txNextAckAt275 = 0;
            Simulator::Schedule(MilliSeconds(265), [&]() {
                if (delayedOldNackStatus)
                {
                    txRlc->GetNrMacSapUser()->ReceivePdu({delayedOldNackStatus, 1, 3});
                }
            });

            Simulator::Schedule(MilliSeconds(270), [txRlc]() {
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({200, 0, 0, 0, 1, 3});
            });

            Simulator::Schedule(MilliSeconds(275), [&]() {
                txDatasAt275 = txMac.txDatas.size();
                retxBsrAt275 = txMac.maxRetxBsrBytes;
                txNextAckAt275 = txRlc->GetTxNextAck();
            });

            // Phase 4: SN 1 and SN 2 arrive cleanly at rxNew at t=300 ms; real STATUS at t=310 ms.
            Simulator::Schedule(MilliSeconds(310), [rxNew]() {
                rxNew->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
            });

            Simulator::Stop(MilliSeconds(350));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rxOldMac.txStatuses.size(),
                                  1u,
                                  "Precondition: rxOld must emit 1 old-epoch NACK STATUS PDU");
            if (!rxOldMac.txStatuses.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rxOldMac.txStatuses[0].nacks.size(),
                                      1u,
                                      "Precondition: old-epoch STATUS PDU must carry NACK(1)");
            }
            NS_TEST_EXPECT_MSG_EQ(
                retxBsrAt275,
                0u,
                "Delayed old-epoch NACK STATUS PDU must be discarded without queueing retx BSR");
            NS_TEST_EXPECT_MSG_EQ(
                txDatasAt275,
                txDatasAt255,
                "Delayed old-epoch NACK STATUS PDU must NOT trigger spurious retransmission");
            NS_TEST_EXPECT_MSG_EQ(txNextAckAt275,
                                  1u,
                                  "TX_Next_Ack must stay 1 until real rxNew STATUS arrives");
            NS_TEST_EXPECT_MSG_EQ(rxNewUser.rxSizes.size(),
                                  3u,
                                  "rxNew must deliver all 3 new-epoch SDUs cleanly");
            NS_TEST_EXPECT_MSG_EQ(txRlc->GetTxNextAck(),
                                  3u,
                                  "TX_Next_Ack must reach 3 after real rxNew STATUS PDU");
        }
    }

    /**
     * Subtest 6: Verify same-entity Reestablish() triggers peer ReestablishRxSide() in 12-bit SN
     * mode and untagged PDUs (txEntityId == 0) remain accepted without resetting m_peerRlcEntityId.
     */
    void RunSameEntityReestablish12BitAndUntaggedCompat()
    {
        Config::Reset();

        NtnRlcEpochMacProvider txMac;
        NtnRlcEpochMacProvider rxMac;
        NtnRlcEpochSduUser txUser;
        NtnRlcEpochSduUser rxUser;

        Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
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
        });

        txRlc->SetAttribute("SnFieldLength", UintegerValue(12));
        rxRlc->SetAttribute("SnFieldLength", UintegerValue(12));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(5)));
        txRlc->SetNrMacSapProvider(&txMac);
        rxRlc->SetNrMacSapProvider(&rxMac);
        txRlc->SetNrRlcSapUser(&txUser);
        rxRlc->SetNrRlcSapUser(&rxUser);
        txRlc->SetRnti(1);
        txRlc->SetLcId(3);
        rxRlc->SetRnti(1);
        rxRlc->SetLcId(3);

        txMac.peer = rxRlc->GetNrMacSapUser();
        txMac.delay = MilliSeconds(2);
        rxMac.peer = txRlc->GetNrMacSapUser();
        rxMac.delay = MilliSeconds(2);

        constexpr uint32_t kPreSdus = 100;
        constexpr uint32_t kPostSdus = 5;

        // Phase 1: Deliver 100 12-bit SDUs (SN 0..99) so rxRlc m_rxNext == 100
        // (SnDist(0, 100) = 3996 >= 2048).
        Ptr<Packet> capturedOldSn1;
        uint32_t preReestEntityId = 0;

        Simulator::Schedule(MilliSeconds(0), [&]() {
            for (uint32_t i = 0; i < kPreSdus; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeMarkedPacket(40, static_cast<uint8_t>(i & 0xFFU)), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({80, 0, 0, 0, 1, 3});
            }
            if (txMac.txDatas.size() >= 2u)
            {
                preReestEntityId = txMac.txDatas[0].txEntityId;
                capturedOldSn1 = txMac.txDatas[1].packetCopy->Copy();
            }
        });

        // Phase 2: Re-establish the SAME txRlc entity (bumps m_rlcEntityId via ResetEntityEpoch)
        // and send 5 post-Reestablish SDUs starting at SN 0.
        Simulator::Schedule(MilliSeconds(20), [txRlc]() {
            txRlc->Reestablish();
            for (uint32_t i = 0; i < kPostSdus; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeMarkedPacket(60, static_cast<uint8_t>(0x70U + i)), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({80, 0, 0, 0, 1, 3});
            }
        });

        // Phase 3: Replay captured old-epoch SN 1 (must be discarded), deliver untagged SN 5
        // (txEntityId == 0, must be accepted), then deliver synthetic old-epoch SN 6 (must still
        // be discarded, proving untagged PDU did not clobber m_peerRlcEntityId).
        Simulator::Schedule(MilliSeconds(40), [&]() {
            if (capturedOldSn1)
            {
                rxRlc->GetNrMacSapUser()->ReceivePdu({capturedOldSn1, 1, 3});
            }
            rxRlc->GetNrMacSapUser()->ReceivePdu(
                {MakeSyntheticDataPdu(false, kPostSdus, 60, 0x75, false, 0), 1, 3});
            if (preReestEntityId > 0)
            {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeSyntheticDataPdu(false, kPostSdus + 1, 60, 0x16, false, preReestEntityId),
                     1,
                     3});
            }
        });

        Simulator::Stop(MilliSeconds(60));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(rxRlc->GetWindowSize(),
                              2048u,
                              "12-bit NrNtnRlcAm window size must be 2048");
        NS_TEST_EXPECT_MSG_GT(preReestEntityId,
                              0u,
                              "12-bit pre-Reestablish DATA PDU must carry non-zero txEntityId");
        if (txMac.txDatas.size() >= kPreSdus + kPostSdus)
        {
            NS_TEST_EXPECT_MSG_GT(txMac.txDatas[kPreSdus].txEntityId,
                                  preReestEntityId,
                                  "Same-entity Reestablish() must bump txEntityId on subsequent "
                                  "12-bit DATA PDUs");
        }
        NS_TEST_EXPECT_MSG_EQ(
            rxUser.rxSizes.size(),
            kPreSdus + kPostSdus + 1u,
            "rxRlc must deliver 100 pre-Reestablish SDUs + 5 post-Reestablish SDUs + 1 untagged "
            "SN 5 while discarding both old-epoch PDUs");
        if (rxUser.rxSizes.size() == kPreSdus + kPostSdus + 1u)
        {
            for (uint32_t i = 0; i < kPostSdus; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[kPreSdus + i],
                                      60u,
                                      "12-bit post-Reestablish SDU #" << i << " size mismatch");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxFirstBytes[kPreSdus + i]),
                                      static_cast<uint32_t>(0x70U + i),
                                      "12-bit post-Reestablish SDU #" << i << " marker mismatch");
            }
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxFirstBytes[kPreSdus + kPostSdus]),
                                  0x75u,
                                  "Untagged (txEntityId == 0) 12-bit DATA PDU SN 5 must be "
                                  "accepted for backward compatibility");
        }
    }

    void DoRun() override
    {
        RunTxEntityIdTaggingAllPathsAndReestablish();
        RunIntraCuInterDuHandoverNoRxBlackout();
        RunReestablishRxSideFullStateReset();
        RunOldEpochInFlightDataPduDiscarded();
        RunOldEpochInFlightStatusPduDiscarded();
        RunSameEntityReestablish12BitAndUntaggedCompat();
    }
};

/**
 * @ingroup tests
 * @brief Captured PDU record with RLC size, payload size, and MAC subheader size for multi-PDU TB
 *        verification.
 */
struct MultiPduRlcTxRecord
{
    bool isData{false};                                                    ///< True for DATA PDU
    uint32_t pduSize{0};                                                   ///< Serialized RLC PDU size
    uint32_t payloadSize{0};                                               ///< SDU payload bytes
    uint32_t macSubheaderBytes{0};                                         ///< NrMacHeaderVs size
    uint32_t sn{0};                                                        ///< DATA PDU SN
    NrNtnRlcAmHeader::SegmentationInfo si{NrNtnRlcAmHeader::SI_COMPLETE};  ///< Segmentation info
    uint16_t so{0};                                                        ///< Segment offset
    bool poll{false};                                                      ///< Polling bit
    uint32_t ackSn{0};                                                     ///< STATUS ACK_SN
    std::vector<uint32_t> nacks;                                           ///< STATUS NACK list
};

/**
 * @ingroup tests
 * @brief Deterministic MAC SAP provider recording exact per-PDU RLC and MAC subheader bytes.
 */
class MultiPduInspectMacProvider : public NrMacSapProvider
{
  public:
    /**
     * Record RLC header/payload metadata and NrMacHeaderVs subheader size, and forward to peer.
     *
     * @param params MAC transmit parameters carrying a single RLC PDU.
     */
    void TransmitPdu(TransmitPduParameters params) override
    {
        MultiPduRlcTxRecord rec;
        rec.pduSize = params.pdu->GetSize();

        NrMacHeaderVs macHdr;
        macHdr.SetLcId(params.lcid);
        macHdr.SetSize(static_cast<uint16_t>(
            std::min<uint32_t>(rec.pduSize, std::numeric_limits<uint16_t>::max())));
        rec.macSubheaderBytes = macHdr.GetSerializedSize();

        Ptr<Packet> inspect = params.pdu->Copy();
        NrNtnRlcAmHeader hdr;
        inspect->RemoveHeader(hdr);
        rec.isData = hdr.IsDataPdu();
        if (rec.isData)
        {
            rec.payloadSize = inspect->GetSize();
            rec.sn = hdr.GetSequenceNumber();
            rec.si = hdr.GetSegmentationInfo();
            rec.so = hdr.GetSegmentOffset();
            rec.poll = hdr.GetPollingBit();
            txDatas.push_back(rec);
        }
        else
        {
            rec.payloadSize = 0;
            rec.ackSn = hdr.GetAckSn();
            rec.nacks = hdr.GetNacks();
            txStatuses.push_back(rec);
        }
        txRecords.push_back(rec);

        if (dropAll)
        {
            return;
        }
        if (peer != nullptr)
        {
            NrMacSapUser::ReceivePduParameters rx{};
            rx.p = params.pdu;
            rx.rnti = params.rnti;
            rx.lcid = params.lcid;
            if (delay.IsZero())
            {
                peer->ReceivePdu(rx);
            }
            else
            {
                Simulator::Schedule(delay, &NrMacSapUser::ReceivePdu, peer, rx);
            }
        }
    }

    /**
     * Record the latest buffer status report emitted by RLC.
     *
     * @param params Buffer status report parameters.
     */
    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        lastBsr = params;
        ++bsrCount;
    }

    /**
     * Clear all recorded transmission entries.
     */
    void ClearRecords()
    {
        txRecords.clear();
        txDatas.clear();
        txStatuses.clear();
    }

    /**
     * Sum serialized RLC PDU bytes across txRecords starting at @p startIdx.
     *
     * @param startIdx Starting record index.
     * @return Total RLC PDU bytes emitted from @p startIdx onward.
     */
    uint32_t SumRlcBytes(std::size_t startIdx = 0) const
    {
        uint32_t total = 0;
        for (std::size_t i = startIdx; i < txRecords.size(); ++i)
        {
            total += txRecords[i].pduSize;
        }
        return total;
    }

    /**
     * Sum MAC subPDU bytes (RLC PDU + NrMacHeaderVs) across txRecords starting at @p startIdx.
     *
     * @param startIdx Starting record index.
     * @return Total MAC subPDU bytes emitted from @p startIdx onward.
     */
    uint32_t SumMacBytes(std::size_t startIdx = 0) const
    {
        uint32_t total = 0;
        for (std::size_t i = startIdx; i < txRecords.size(); ++i)
        {
            total += txRecords[i].pduSize + txRecords[i].macSubheaderBytes;
        }
        return total;
    }

    /**
     * Sum DATA payload bytes across txRecords starting at @p startIdx.
     *
     * @param startIdx Starting record index.
     * @return Total SDU payload bytes emitted from @p startIdx onward.
     */
    uint32_t SumPayloadBytes(std::size_t startIdx = 0) const
    {
        uint32_t total = 0;
        for (std::size_t i = startIdx; i < txRecords.size(); ++i)
        {
            total += txRecords[i].payloadSize;
        }
        return total;
    }

    NrMacSapUser* peer{nullptr};                   ///< Peer RLC MAC SAP user
    Time delay{MilliSeconds(2)};                   ///< Propagation delay (0 for immediate)
    bool dropAll{false};                           ///< Drop all transmitted PDUs when true
    BufferStatusReportParameters lastBsr{};        ///< Most recent BSR parameters
    uint32_t bsrCount{0};                          ///< Number of BSR reports observed
    std::vector<MultiPduRlcTxRecord> txRecords;    ///< All captured RLC PDUs in order
    std::vector<MultiPduRlcTxRecord> txDatas;      ///< Captured DATA PDUs in order
    std::vector<MultiPduRlcTxRecord> txStatuses;   ///< Captured STATUS PDUs in order
};

/**
 * @ingroup tests
 * @brief RLC SAP user verifying full byte-for-byte payload integrity on every delivered SDU.
 */
class MultiPduVerifySduUser : public NrRlcSapUser
{
  public:
    /**
     * Record SDU size, first byte, last byte, and whether all bytes equal the first byte.
     *
     * @param p Reassembled SDU packet delivered by RLC.
     */
    void ReceivePdcpPdu(Ptr<Packet> p) override
    {
        const uint32_t sz = p->GetSize();
        rxSizes.push_back(sz);
        std::vector<uint8_t> buf(sz, 0);
        if (sz > 0)
        {
            p->CopyData(buf.data(), sz);
        }
        const uint8_t first = (sz > 0) ? buf[0] : 0;
        bool uniform = true;
        for (uint8_t b : buf)
        {
            if (b != first)
            {
                uniform = false;
                break;
            }
        }
        rxMarkers.push_back(first);
        rxUniform.push_back(uniform);
    }

    std::vector<uint32_t> rxSizes;  ///< Delivered SDU sizes in order
    std::vector<uint8_t> rxMarkers; ///< Leading fill byte of each delivered SDU
    std::vector<bool> rxUniform;    ///< True if every byte of SDU matched leading fill byte
};

/**
 * @ingroup tests
 * @brief Minimal no-op MAC CSCHED SAP provider for direct NrGnbMac unit wiring.
 */
class MultiPduNullMacCschedSapProvider : public NrMacCschedSapProvider
{
  public:
    void CschedCellConfigReq(const struct CschedCellConfigReqParameters&) override
    {
    }

    void CschedUeConfigReq(const struct CschedUeConfigReqParameters&) override
    {
    }

    void CschedLcConfigReq(const struct CschedLcConfigReqParameters&) override
    {
    }

    void CschedLcReleaseReq(const struct CschedLcReleaseReqParameters&) override
    {
    }

    void CschedUeReleaseReq(const struct CschedUeReleaseReqParameters&) override
    {
    }
};

/**
 * @ingroup tests
 * @brief Minimal no-op MAC SCHED SAP provider for direct NrGnbMac unit wiring.
 */
class MultiPduNullMacSchedSapProvider : public NrMacSchedSapProvider
{
  public:
    void SchedDlRlcBufferReq(const struct SchedDlRlcBufferReqParameters&) override
    {
    }

    void SchedDlCqiInfoReq(const SchedDlCqiInfoReqParameters&) override
    {
    }

    void SchedDlTriggerReq(const struct SchedDlTriggerReqParameters&) override
    {
    }

    void SchedUlCqiInfoReq(const SchedUlCqiInfoReqParameters&) override
    {
    }

    void SchedUlTriggerReq(const struct SchedUlTriggerReqParameters&) override
    {
    }

    void SchedUlSrInfoReq(const SchedUlSrInfoReqParameters&) override
    {
    }

    void SchedUlMacCtrlInfoReq(const struct SchedUlMacCtrlInfoReqParameters&) override
    {
    }

    void SchedSetMcs(uint32_t) override
    {
    }

    void SchedDlRachInfoReq(const struct SchedDlRachInfoReqParameters&) override
    {
    }

    uint8_t GetDlCtrlSyms() const override
    {
        return 1;
    }

    uint8_t GetUlCtrlSyms() const override
    {
        return 1;
    }

    bool IsHarqReTxEnable() const override
    {
        return true;
    }

    bool IsMaxSrsReached() const override
    {
        return false;
    }
};

/**
 * @ingroup tests
 * @brief PHY SAP provider capturing MAC subPDUs from NrGnbMac/NrUeMac and forwarding to peer MAC.
 */
class MultiPduForwardingPhySapProvider : public DeferredMaxRetxMockPhySapProvider
{
  public:
    /**
     * Record MAC subPDU size and forward packet to peer UE or gNB MAC PHY SAP user if attached.
     *
     * @param p Serialized MAC subPDU (includes NrMacHeaderVs and NrRadioBearerTag).
     * @param sfn Slot frame/subframe/slot number.
     * @param symStart Starting OFDM symbol.
     * @param rnti Target UE RNTI.
     */
    void SendMacPdu(const Ptr<Packet>& p,
                    const SfnSf& sfn,
                    uint8_t symStart,
                    uint16_t rnti) override
    {
        DeferredMaxRetxMockPhySapProvider::SendMacPdu(p, sfn, symStart, rnti);
        macSubPduSizes.push_back(p->GetSize());
        totalMacBytes += p->GetSize();
        if (uePeer != nullptr)
        {
            uePeer->ReceivePhyPdu(p->Copy());
        }
        if (gnbPeer != nullptr)
        {
            gnbPeer->ReceivePhyPdu(p->Copy());
        }
    }

    /**
     * Clear per-TB captured MAC subPDU counters.
     */
    void ResetCaptured()
    {
        macSubPduSizes.clear();
        totalMacBytes = 0;
    }

    NrUePhySapUser* uePeer{nullptr};     ///< Optional peer UE MAC PHY SAP user
    NrGnbPhySapUser* gnbPeer{nullptr};   ///< Optional peer gNB MAC PHY SAP user
    std::vector<uint32_t> macSubPduSizes; ///< Captured MAC subPDU sizes
    uint32_t totalMacBytes{0};           ///< Cumulative MAC subPDU bytes captured
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.321 Sec. 5.4.3.1 and TS 38.322 Sec. 5.2.3.1 multi-PDU packing in
 *        NrNtnRlcAm::DoNotifyTxOpportunity() across wideband transport blocks.
 *
 * Covers:
 *  1. Wideband DL NEW SDU packing: 1400 B SDUs on 30,000 B TB, 500 B SDUs on 30,000 B TB,
 *     1400 B SDUs on 75,000 B Ka-band Backhaul TB, and 12-bit SN on 12,000 B TB, including
 *     tail segmentation (SI_FIRST -> SI_LAST with exact SO), mid-TB PollPdu/PollByte polling,
 *     and byte-for-byte RX reassembly.
 *  2. 6 B STATUS PDU does not discard the remaining 30 KB TB: STATUS is emitted first and
 *     remaining TB bytes are packed with NEW DATA PDUs in the same DoNotifyTxOpportunity() call.
 *  3. Simultaneous STATUS + multiple RETX + multiple NEW TX in a single TxOpportunity in strict
 *     TS 38.322 priority order (STATUS -> RETX -> NEW), plus RETX tail re-segmentation where
 *     NEW TX never overtakes incomplete RETX.
 *  4. Real NrGnbMac::DoSchedConfigIndication() / DoTransmitPdu() -> NrUeMac::DoReceivePhyPdu()
 *     and real NrUeMac::ProcessUlDci() / DoTransmitPdu() multi-subPDU MAC subheader accounting
 *     proving TB size assertions never overflow on wideband (30 KB) or exact-fit tiny-SDU TBs.
 *  5. TX window limit enforcement inside a single large TxOpportunity (12-bit window = 2048)
 *     and tiny/boundary trailing grant sweep (no 0-byte payload DATA PDUs).
 *  6. Full-stack 50 MHz Ka-band (mu=2, 20/30 GHz, RLC_NTN_AM_ALWAYS, 1400 B UDP packets) DL
 *     throughput regression exceeding the 44.8 Mbps single-PDU ceiling with wideband TBs.
 */
class NrNtnRlcAmMultiPduTxOpportunityTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnRlcAmMultiPduTxOpportunityTestCase()
        : TestCase("NrNtnRlcAm multi-PDU packing per TxOpportunity across wideband TBs "
                   "(TS 38.321 Sec. 5.4.3.1, TS 38.322 Sec. 5.2.3.1)")
    {
    }

  private:
    /**
     * Create a packet filled uniformly with @p marker for byte-level integrity checks.
     *
     * @param size Packet byte length.
     * @param marker Fill byte value.
     * @return Newly created packet.
     */
    static Ptr<Packet> MakeUniformPacket(uint32_t size, uint8_t marker)
    {
        std::vector<uint8_t> buf(size, marker);
        return Create<Packet>(buf.data(), size);
    }

    /**
     * Compute NrMacHeaderVs serialized size for an RLC PDU of @p pduBytes bytes.
     *
     * @param pduBytes RLC PDU size in bytes.
     * @return MAC variable-size subheader bytes (2 for <= 127 B, 3 for > 127 B).
     */
    static uint32_t MacSubheaderSizeFor(uint32_t pduBytes)
    {
        NrMacHeaderVs hdr;
        hdr.SetSize(static_cast<uint16_t>(
            std::min<uint32_t>(pduBytes, std::numeric_limits<uint16_t>::max())));
        return hdr.GetSerializedSize();
    }

    /**
     * Build a synthetic NrNtnRlcAm STATUS PDU with the requested ACK_SN and NACKs.
     *
     * @param is18Bit True for 18-bit SN, false for 12-bit SN.
     * @param ackSn ACK_SN value.
     * @param nacks List of NACKed SNs.
     * @return Serialized STATUS PDU packet with NrRlcTag attached.
     */
    static Ptr<Packet> MakeStatusPdu(bool is18Bit,
                                     uint32_t ackSn,
                                     const std::vector<uint32_t>& nacks)
    {
        NrNtnRlcAmHeader hdr;
        hdr.SetControlPdu(is18Bit);
        hdr.SetAckSn(ackSn);
        for (uint32_t n : nacks)
        {
            hdr.PushNack(n);
        }
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);
        NrRlcTag tag(Simulator::Now());
        pkt->AddByteTag(tag);
        return pkt;
    }

    /**
     * Subtest 1: Verify wideband multi-PDU NEW SDU packing (1400 B and 500 B on 30 KB TB,
     * 1400 B on 75 KB Backhaul TB, and 12-bit SN on 12 KB TB).
     */
    void RunWidebandDlNewSduPacking()
    {
        // --- 1A: 1400 B SDUs on a 30,000 B DL TB (18-bit SN) ---
        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            MultiPduInspectMacProvider rxMac;
            MultiPduVerifySduUser txUser;
            MultiPduVerifySduUser rxUser;

            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                rxMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            txRlc->SetAttribute("PollPdu", UintegerValue(16));
            txRlc->SetAttribute("PollByte", UintegerValue(25000));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrMacSapProvider(&rxMac);
            txRlc->SetNrRlcSapUser(&txUser);
            rxRlc->SetNrRlcSapUser(&rxUser);
            txMac.peer = rxRlc->GetNrMacSapUser();
            rxMac.peer = txRlc->GetNrMacSapUser();
            txMac.delay = MilliSeconds(1);
            rxMac.delay = MilliSeconds(1);

            constexpr uint32_t kNumSdus = 25;
            constexpr uint32_t kSduBytes = 1400;
            constexpr uint32_t kTbBytes = 30000;
            constexpr uint32_t kGrantBytes = kTbBytes - 3; // Scheduler subtracts MAC_SUBHEADER_SIZE

            for (uint32_t i = 0; i < kNumSdus; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x30U + i)), 1, 3});
            }

            // TB #1: single NotifyTxOpportunity() must pack 21 complete 1400 B SDUs + tail segment
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 0, 0, 1, 3});

            const std::size_t tb1Count = txMac.txDatas.size();
            const uint32_t tb1RlcBytes = txMac.SumRlcBytes(0);
            const uint32_t tb1MacBytes = txMac.SumMacBytes(0);
            const uint32_t tb1PayloadBytes = txMac.SumPayloadBytes(0);

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                tb1Count,
                22u,
                "30 KB DL TB with 25x1400 B queued SDUs must emit >=22 RLC PDUs (21 complete + "
                "SI_FIRST tail) in a single DoNotifyTxOpportunity() call");
            NS_TEST_EXPECT_MSG_EQ(txRlc->GetTxNext(),
                                  21u,
                                  "21 complete 1400 B SDUs must finish in TB #1 with SN 21 "
                                  "segmented at tail");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(tb1PayloadBytes,
                                        29400u,
                                        "30 KB DL TB must pack >=29,400 B (>98%) of SDU payload "
                                        "instead of discarding 95.3% after 1 SDU");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(tb1RlcBytes,
                                        kGrantBytes,
                                        "Total RLC bytes in TB #1 must not exceed grant bytes");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                tb1MacBytes,
                kTbBytes,
                "Total MAC bytes (RLC + per-PDU NrMacHeaderVs) in TB #1 must not exceed 30 KB TB");

            bool sawPollInTb1 = false;
            for (const auto& rec : txMac.txDatas)
            {
                if (rec.poll)
                {
                    sawPollInTb1 = true;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(sawPollInTb1,
                                  true,
                                  "Poll bit must be set within TB #1 once PollPdu/PollByte "
                                  "thresholds are crossed");

            uint32_t tailSegBytes = 0;
            if (tb1Count >= 22u)
            {
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.back().si,
                                      NrNtnRlcAmHeader::SI_FIRST,
                                      "Final PDU of TB #1 must be SI_FIRST tail segment of SN 21");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.back().sn,
                                      21u,
                                      "Tail segment of TB #1 must belong to SN 21");
                tailSegBytes = txMac.txDatas.back().payloadSize;
                NS_TEST_EXPECT_MSG_GT(tailSegBytes, 0u, "Tail segment payload must be non-zero");
                NS_TEST_EXPECT_MSG_LT(tailSegBytes,
                                      kSduBytes,
                                      "Tail segment payload must be strictly less than 1400 B");
            }

            // TB #2: finish SN 21 (SI_LAST with exact SO) + pack SN 22..24 (SI_COMPLETE)
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 1, 0, 1, 3});
            if (tb1Count >= 22u && txMac.txDatas.size() > tb1Count)
            {
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[tb1Count].si,
                                      NrNtnRlcAmHeader::SI_LAST,
                                      "First PDU of TB #2 must complete SN 21 with SI_LAST");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[tb1Count].sn,
                                      21u,
                                      "First PDU of TB #2 must belong to SN 21");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(txMac.txDatas[tb1Count].so),
                                      tailSegBytes,
                                      "SI_LAST SO in TB #2 must equal SI_FIRST payload from TB #1");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.back().poll,
                                      true,
                                      "Final buffer-draining PDU in TB #2 must set P=1");
            }
            NS_TEST_EXPECT_MSG_EQ(txRlc->GetTxNext(),
                                  kNumSdus,
                                  "All 25 SDUs must be transmitted within 2 wideband TBs");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.txQueueSize,
                                  0u,
                                  "TX queue BSR must report 0 bytes after draining in TB #2");

            Simulator::Stop(MilliSeconds(20));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  kNumSdus,
                                  "Peer RX must reassemble and deliver all 25x1400 B SDUs");
            if (rxUser.rxSizes.size() == kNumSdus)
            {
                for (uint32_t i = 0; i < kNumSdus; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[i],
                                          kSduBytes,
                                          "Delivered SDU #" << i << " size mismatch");
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[i]),
                                          static_cast<uint32_t>(0x30U + i),
                                          "Delivered SDU #" << i << " ordering/marker mismatch");
                    NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[i],
                                          true,
                                          "Delivered SDU #" << i << " byte integrity mismatch");
                }
            }
        }

        // --- 1B: 500 B SDUs on a 30,000 B DL TB (18-bit SN) ---
        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            MultiPduInspectMacProvider rxMac;
            MultiPduVerifySduUser rxUser;

            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                rxMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrMacSapProvider(&rxMac);
            rxRlc->SetNrRlcSapUser(&rxUser);
            txMac.peer = rxRlc->GetNrMacSapUser();
            txMac.delay = MilliSeconds(0);

            constexpr uint32_t kNumSdus = 70;
            constexpr uint32_t kSduBytes = 500;
            constexpr uint32_t kTbBytes = 30000;
            constexpr uint32_t kGrantBytes = kTbBytes - 3;

            for (uint32_t i = 0; i < kNumSdus; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x40U + (i & 0x7FU))),
                     1,
                     3});
            }

            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 0, 0, 1, 3});
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                txMac.txDatas.size(),
                59u,
                "30 KB DL TB with 500 B packets must pack >=59 RLC PDUs in one TxOpportunity");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(txMac.SumPayloadBytes(0),
                                        29500u,
                                        "30 KB DL TB with 500 B packets must utilize >=29,500 B "
                                        "(>98%) instead of capping at 500 B");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(txMac.SumRlcBytes(0),
                                        kGrantBytes,
                                        "500 B TB #1 total RLC bytes must not exceed grant");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(txMac.SumMacBytes(0),
                                        kTbBytes,
                                        "500 B TB #1 total MAC bytes must not exceed 30 KB TB");

            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 1, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  kNumSdus,
                                  "All 70x500 B SDUs must be delivered cleanly across 2 TBs");
            if (rxUser.rxSizes.size() == kNumSdus)
            {
                for (uint32_t i = 0; i < kNumSdus; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[i],
                                          kSduBytes,
                                          "500 B SDU #" << i << " size mismatch");
                    NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[i],
                                          true,
                                          "500 B SDU #" << i << " byte integrity mismatch");
                }
            }
        }

        // --- 1C: 75,000 B Ka-band Backhaul TB (18-bit SN) + 12-bit SN 12,000 B TB ---
        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            MultiPduVerifySduUser rxUser;

            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrRlcSapUser(&rxUser);
            txMac.peer = rxRlc->GetNrMacSapUser();
            txMac.delay = MilliSeconds(0);

            constexpr uint32_t kBackhaulSdus = 60;
            constexpr uint32_t kSduBytes = 1400;
            constexpr uint32_t kTbBytes = 75000;
            constexpr uint32_t kGrantBytes = kTbBytes - 3;

            for (uint32_t i = 0; i < kBackhaulSdus; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x10U + i)), 1, 3});
            }

            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 0, 0, 1, 3});
            NS_TEST_EXPECT_MSG_GT_OR_EQ(txMac.txDatas.size(),
                                        53u,
                                        "75 KB Backhaul TB must pack >=53 RLC PDUs in one call");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(txMac.SumPayloadBytes(0),
                                        74200u,
                                        "75 KB Backhaul TB must pack >=74,200 B (>98.9%) payload");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(txMac.SumMacBytes(0),
                                        kTbBytes,
                                        "75 KB Backhaul TB total MAC bytes must not exceed 75 KB");

            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 1, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  kBackhaulSdus,
                                  "All 60x1400 B SDUs must be delivered across two 75 KB TBs");
        }

        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            MultiPduVerifySduUser rxUser;

            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(12));
            rxRlc->SetAttribute("SnFieldLength", UintegerValue(12));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrRlcSapUser(&rxUser);
            txMac.peer = rxRlc->GetNrMacSapUser();
            txMac.delay = MilliSeconds(0);

            constexpr uint32_t kNumSdus = 10;
            constexpr uint32_t kSduBytes = 1400;
            constexpr uint32_t kTbBytes = 12000;
            constexpr uint32_t kGrantBytes = kTbBytes - 3;

            for (uint32_t i = 0; i < kNumSdus; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x60U + i)), 1, 3});
            }

            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 0, 0, 1, 3});
            NS_TEST_EXPECT_MSG_GT_OR_EQ(txMac.txDatas.size(),
                                        9u,
                                        "12-bit SN 12 KB TB must pack >=9 RLC PDUs (8 full + tail)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(txMac.SumPayloadBytes(0),
                                        11800u,
                                        "12-bit SN 12 KB TB must pack >=11,800 B (>98%) payload");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(txMac.SumMacBytes(0),
                                        kTbBytes,
                                        "12-bit SN 12 KB TB total MAC bytes must not exceed 12 KB");

            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 1, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  kNumSdus,
                                  "All 10x1400 B SDUs must deliver cleanly in 12-bit SN mode");
        }
    }

    /**
     * Subtest 2: Verify a 6 B STATUS PDU does NOT discard the remainder of a 30 KB DL TB.
     */
    void RunStatusPduDoesNotDiscardRemainingTb()
    {
        Config::Reset();
        MultiPduInspectMacProvider gnbMac;
        MultiPduInspectMacProvider ueMac;
        MultiPduVerifySduUser gnbUser;
        MultiPduVerifySduUser ueUser;

        Ptr<NrNtnRlcAm> gnbRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
        ScopedCleanupGuard cleanup([&]() {
            gnbMac.peer = nullptr;
            ueMac.peer = nullptr;
            for (Ptr<NrNtnRlcAm>* ptr : {&gnbRlc, &ueRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            Simulator::Destroy();
        });

        gnbRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        ueRlc->SetAttribute("SnFieldLength", UintegerValue(18));
        gnbRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(50)));
        ueRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(50)));
        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(3);
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(3);
        gnbRlc->SetNrMacSapProvider(&gnbMac);
        ueRlc->SetNrMacSapProvider(&ueMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        ueRlc->SetNrRlcSapUser(&ueUser);
        gnbMac.peer = ueRlc->GetNrMacSapUser();
        ueMac.peer = gnbRlc->GetNrMacSapUser();
        gnbMac.delay = MilliSeconds(0);
        ueMac.delay = MilliSeconds(0);

        // UE sends 1 polled UL SDU so gNB RLC triggers a 6-byte STATUS PDU (ACK_SN=1, 0 NACKs).
        ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(100, 0xAA), 1, 3});
        ueRlc->GetNrMacSapUser()->NotifyTxOpportunity({120, 0, 0, 0, 1, 3});
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              1u,
                              "Precondition: gNB must receive UE polled SDU to trigger STATUS");

        // Enqueue 25x1400 B DL SDUs on gNB while STATUS PDU is pending.
        constexpr uint32_t kNumSdus = 25;
        constexpr uint32_t kSduBytes = 1400;
        constexpr uint32_t kTbBytes = 30000;
        constexpr uint32_t kGrantBytes = kTbBytes - 3;
        for (uint32_t i = 0; i < kNumSdus; ++i)
        {
            gnbRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x20U + i)), 1, 3});
        }

        // Single 30 KB DL TxOpportunity: must emit 6 B STATUS PDU first AND pack >=21 DATA PDUs!
        gnbRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 0, 0, 1, 3});

        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            gnbMac.txRecords.size(),
            22u,
            "6 B STATUS PDU must NOT discard the remaining 30 KB TB; STATUS + >=21 DATA PDUs "
            "must be emitted in the same DoNotifyTxOpportunity() call");
        NS_TEST_EXPECT_MSG_EQ(gnbMac.txStatuses.size(),
                              1u,
                              "Exactly one STATUS PDU must be emitted in the 30 KB TB");
        if (!gnbMac.txRecords.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(gnbMac.txRecords[0].isData,
                                  false,
                                  "STATUS PDU must have highest priority (emitted first)");
            NS_TEST_EXPECT_MSG_EQ(gnbMac.txRecords[0].pduSize,
                                  6u,
                                  "Zero-NACK STATUS PDU must be 6 bytes");
            NS_TEST_EXPECT_MSG_EQ(gnbMac.txRecords[0].ackSn,
                                  1u,
                                  "STATUS PDU must acknowledge UE SN 0 (ACK_SN=1)");
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(gnbMac.SumPayloadBytes(0),
                                    29400u,
                                    "Remaining 30 KB TB after 6 B STATUS PDU must carry >=29,400 B "
                                    "(>98%) of DL SDU payload");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(gnbMac.SumRlcBytes(0),
                                    kGrantBytes,
                                    "Total RLC bytes (STATUS + DATA) must not exceed grant bytes");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(gnbMac.SumMacBytes(0),
                                    kTbBytes,
                                    "Total MAC bytes (STATUS + DATA + subheaders) must not exceed "
                                    "30 KB TB");
        NS_TEST_EXPECT_MSG_EQ(ueRlc->GetTxNextAck(),
                              1u,
                              "UE TX_Next_Ack must advance to 1 from the 6 B STATUS PDU");

        // Drain remaining DL SDUs in TB #2 and confirm all 25 SDUs arrive byte-for-byte.
        gnbRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 1, 0, 1, 3});
        NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes.size(),
                              kNumSdus,
                              "UE must receive all 25x1400 B DL SDUs cleanly");
        if (ueUser.rxSizes.size() == kNumSdus)
        {
            for (uint32_t i = 0; i < kNumSdus; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes[i],
                                      kSduBytes,
                                      "DL SDU #" << i << " size mismatch");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(ueUser.rxMarkers[i]),
                                      static_cast<uint32_t>(0x20U + i),
                                      "DL SDU #" << i << " marker mismatch");
                NS_TEST_EXPECT_MSG_EQ(ueUser.rxUniform[i],
                                      true,
                                      "DL SDU #" << i << " byte integrity mismatch");
            }
        }
    }

    /**
     * Subtest 3: Verify strict STATUS > RETX > NEW priority with multiple RETX and NEW PDUs in
     * one TxOpportunity, and verify RETX tail re-segmentation prevents NEW TX overtaking RETX.
     */
    void RunMixedStatusRetxNewPriorityAndRetxResegmentation()
    {
        // --- 3A: Simultaneous STATUS + 5 RETX + 5 NEW in ONE 12 KB TxOpportunity ---
        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            MultiPduInspectMacProvider rxMac;
            MultiPduVerifySduUser txUser;
            MultiPduVerifySduUser rxUser;

            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                rxMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            txRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(50)));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrMacSapProvider(&rxMac);
            txRlc->SetNrRlcSapUser(&txUser);
            rxRlc->SetNrRlcSapUser(&rxUser);
            txMac.peer = rxRlc->GetNrMacSapUser();
            rxMac.peer = txRlc->GetNrMacSapUser();
            txMac.delay = MilliSeconds(0);
            rxMac.delay = MilliSeconds(0);

            constexpr uint32_t kSduBytes = 500;

            // Phase 1: Transmit 5 SDUs (SN 0..4) dropped on the wire, then NACK all 5.
            txMac.dropAll = true;
            for (uint32_t i = 0; i < 5; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x10U + i)), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({504, 0, 0, 0, 1, 3});
            }
            txRlc->GetNrMacSapUser()->ReceivePdu(
                {MakeStatusPdu(true, 5, {0, 1, 2, 3, 4}), 1, 3});

            // Trigger a 6 B STATUS PDU on txRlc via a polled peer SDU from rxRlc.
            rxRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(40, 0xCC), 1, 3});
            rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({60, 0, 0, 0, 1, 3});

            // Enqueue 5 NEW SDUs (SN 5..9) while STATUS and 5 RETX SDUs are pending.
            for (uint32_t i = 0; i < 5; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x20U + i)), 1, 3});
            }

            txMac.dropAll = false;
            txMac.ClearRecords();

            // Single 12 KB TxOpportunity must drain STATUS (1) -> RETX (5) -> NEW (5) = 11 PDUs.
            constexpr uint32_t kTbBytes = 12000;
            constexpr uint32_t kGrantBytes = kTbBytes - 3;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({kGrantBytes, 0, 1, 0, 1, 3});

            NS_TEST_EXPECT_MSG_EQ(
                txMac.txRecords.size(),
                11u,
                "Single 12 KB TxOpportunity must pack 1 STATUS + 5 RETX + 5 NEW = 11 RLC PDUs");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(txMac.SumMacBytes(0),
                                        kTbBytes,
                                        "Combined STATUS+RETX+NEW MAC bytes must fit 12 KB TB");
            if (txMac.txRecords.size() == 11u)
            {
                NS_TEST_EXPECT_MSG_EQ(txMac.txRecords[0].isData,
                                      false,
                                      "Record [0] must be STATUS PDU (priority 1)");
                NS_TEST_EXPECT_MSG_EQ(txMac.txRecords[0].ackSn,
                                      1u,
                                      "STATUS PDU must ACK peer SN 0");
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(txMac.txRecords[1 + i].isData,
                                          true,
                                          "Record [" << (1 + i) << "] must be RETX DATA PDU");
                    NS_TEST_EXPECT_MSG_EQ(txMac.txRecords[1 + i].sn,
                                          i,
                                          "RETX PDUs must precede NEW PDUs in SN order (expected "
                                              << i << ")");
                }
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(txMac.txRecords[6 + i].isData,
                                          true,
                                          "Record [" << (6 + i) << "] must be NEW DATA PDU");
                    NS_TEST_EXPECT_MSG_EQ(txMac.txRecords[6 + i].sn,
                                          5u + i,
                                          "NEW PDUs must follow RETX PDUs in SN order (expected "
                                              << (5u + i) << ")");
                }
            }
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.txQueueSize,
                                  0u,
                                  "BSR txQueueSize must be 0 after draining all NEW SDUs");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.retxQueueSize,
                                  0u,
                                  "BSR retxQueueSize must be 0 after draining all RETX SDUs");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.statusPduSize,
                                  0u,
                                  "BSR statusPduSize must be 0 after sending STATUS PDU");
            NS_TEST_EXPECT_MSG_EQ(rxRlc->GetTxNextAck(),
                                  1u,
                                  "Peer TX_Next_Ack must advance to 1");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  10u,
                                  "Peer RX must deliver all 10 SDUs (5 RETX + 5 NEW) in order");
            if (rxUser.rxSizes.size() == 10u)
            {
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[i]),
                                          static_cast<uint32_t>(0x10U + i),
                                          "RETX SDU #" << i << " marker mismatch");
                    NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[i],
                                          true,
                                          "RETX SDU #" << i << " integrity mismatch");
                }
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[5 + i]),
                                          static_cast<uint32_t>(0x20U + i),
                                          "NEW SDU #" << i << " marker mismatch");
                    NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[5 + i],
                                          true,
                                          "NEW SDU #" << i << " integrity mismatch");
                }
            }
        }

        // --- 3B: RETX fills TB with tail re-segmentation; NEW TX must not overtake RETX ---
        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            MultiPduVerifySduUser rxUser;

            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrRlcSapUser(&rxUser);
            txMac.peer = rxRlc->GetNrMacSapUser();
            txMac.delay = MilliSeconds(0);

            constexpr uint32_t kSduBytes = 500;
            txMac.dropAll = true;
            for (uint32_t i = 0; i < 3; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x50U + i)), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({504, 0, 0, 0, 1, 3});
            }
            txRlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(true, 3, {0, 1, 2}), 1, 3});

            // Enqueue 2 NEW SDUs (SN 3, SN 4) while 3 RETX SDUs (SN 0, 1, 2) are queued.
            for (uint32_t i = 0; i < 2; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(0x60U + i)), 1, 3});
            }

            txMac.dropAll = false;
            txMac.ClearRecords();

            // TB #1 (1200 B grant): fits RETX SN 0 (504 B), SN 1 (504+3 B), and SN 2 SI_FIRST.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({1200, 0, 1, 0, 1, 3});
            const std::size_t tb1Count = txMac.txDatas.size();
            NS_TEST_EXPECT_MSG_EQ(tb1Count,
                                  3u,
                                  "1200 B TB must emit RETX SN 0, SN 1, and SI_FIRST of SN 2");
            NS_TEST_EXPECT_MSG_EQ(txRlc->GetTxNext(),
                                  3u,
                                  "NEW TX must NOT overtake an incomplete RETX queue");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(txMac.SumMacBytes(0),
                                        1203u,
                                        "RETX TB #1 total MAC bytes must not exceed 1203 B");
            uint32_t retxFirstSegBytes = 0;
            if (tb1Count == 3u)
            {
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[0].sn, 0u, "TB #1 PDU 0 must be RETX SN 0");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[1].sn, 1u, "TB #1 PDU 1 must be RETX SN 1");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[2].sn, 2u, "TB #1 PDU 2 must be RETX SN 2");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[2].si,
                                      NrNtnRlcAmHeader::SI_FIRST,
                                      "TB #1 PDU 2 must re-segment RETX SN 2 as SI_FIRST");
                retxFirstSegBytes = txMac.txDatas[2].payloadSize;
                NS_TEST_EXPECT_MSG_GT(retxFirstSegBytes, 0u, "RETX SI_FIRST payload must be > 0");
                NS_TEST_EXPECT_MSG_LT(retxFirstSegBytes,
                                      kSduBytes,
                                      "RETX SI_FIRST payload must be < 500 B");
            }

            // TB #2 (2000 B grant): completes RETX SN 2 (SI_LAST) AND sends NEW SN 3 and SN 4.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({2000, 0, 2, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(
                txMac.txDatas.size(),
                tb1Count + 3u,
                "TB #2 must finish RETX SN 2 (SI_LAST) and pack NEW SN 3 and SN 4 in one call");
            if (txMac.txDatas.size() == tb1Count + 3u)
            {
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[tb1Count].sn,
                                      2u,
                                      "TB #2 first PDU must finish RETX SN 2");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[tb1Count].si,
                                      NrNtnRlcAmHeader::SI_LAST,
                                      "TB #2 first PDU must be SI_LAST of RETX SN 2");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(txMac.txDatas[tb1Count].so),
                                      retxFirstSegBytes,
                                      "RETX SI_LAST SO must match TB #1 SI_FIRST payload length");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[tb1Count + 1].sn,
                                      3u,
                                      "TB #2 second PDU must be NEW SN 3");
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[tb1Count + 2].sn,
                                      4u,
                                      "TB #2 third PDU must be NEW SN 4");
            }
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  5u,
                                  "All 5 SDUs (3 RETX incl. re-segmented SN 2 + 2 NEW) must "
                                  "reassemble in order");
            if (rxUser.rxSizes.size() == 5u)
            {
                for (uint32_t i = 0; i < 5; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[i],
                                          kSduBytes,
                                          "SDU #" << i << " size mismatch");
                    NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[i],
                                          true,
                                          "SDU #" << i << " byte integrity mismatch");
                }
            }
        }
    }

    /**
     * Subtest 4: Verify real NrGnbMac::DoSchedConfigIndication() / DoTransmitPdu() ->
     * NrUeMac::DoReceivePhyPdu() and real NrUeMac::ProcessUlDci() / DoTransmitPdu() handle
     * multi-subPDU emission without violating MAC TB size assertions.
     */
    void RunRealGnbMacAndUeMacMultiSubPduBudgetSafety()
    {
        // --- 4A: Real NrGnbMac -> NrUeMac DL TB (30 KB wideband + 200 B exact-fit tiny SDUs) ---
        {
            Config::Reset();
            MultiPduForwardingPhySapProvider gnbPhy;
            MultiPduForwardingPhySapProvider uePhy;
            MultiPduNullMacCschedSapProvider mockCsched;
            MultiPduNullMacSchedSapProvider mockSched;
            MultiPduVerifySduUser ueRlcUser;

            Ptr<NrGnbMac> gnbMac = CreateObject<NrGnbMac>();
            Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
            Ptr<NrNtnRlcAm> gnbRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();

            ScopedCleanupGuard cleanup([&]() {
                gnbPhy.uePeer = nullptr;
                uePhy.gnbPeer = nullptr;
                if (gnbRlc)
                {
                    gnbRlc->SetNrMacSapProvider(nullptr);
                    gnbRlc->SetNrRlcSapUser(nullptr);
                    gnbRlc->Dispose();
                    gnbRlc = nullptr;
                }
                if (ueRlc)
                {
                    ueRlc->SetNrMacSapProvider(nullptr);
                    ueRlc->SetNrRlcSapUser(nullptr);
                    ueRlc->Dispose();
                    ueRlc = nullptr;
                }
                if (gnbMac)
                {
                    gnbMac->Dispose();
                    gnbMac = nullptr;
                }
                if (ueMac)
                {
                    ueMac->Dispose();
                    ueMac = nullptr;
                }
                Simulator::Destroy();
            });

            gnbMac->SetNumHarqProcess(16);
            gnbMac->SetPhySapProvider(&gnbPhy);
            gnbMac->SetNrMacCschedSapProvider(&mockCsched);
            gnbMac->SetNrMacSchedSapProvider(&mockSched);
            gnbMac->SetCurrentSfn(SfnSf(0, 0, 0, 2));

            ueMac->SetNumHarqProcess(16);
            ueMac->SetPhySapProvider(&uePhy);
            ueMac->GetUeCmacSapProvider()->SetRnti(1);

            gnbPhy.uePeer = ueMac->GetPhySapUser();

            gnbRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            ueRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            gnbRlc->SetRnti(1);
            gnbRlc->SetLcId(3);
            ueRlc->SetRnti(1);
            ueRlc->SetLcId(3);
            gnbRlc->SetNrMacSapProvider(gnbMac->GetMacSapProvider());
            ueRlc->SetNrMacSapProvider(ueMac->GetUeMacSapProvider());
            ueRlc->SetNrRlcSapUser(&ueRlcUser);

            gnbMac->GetGnbCmacSapProvider()->AddUe(1);
            NrGnbCmacSapProvider::LcInfo gnbLc{};
            gnbLc.rnti = 1;
            gnbLc.lcId = 3;
            gnbLc.lcGroup = 1;
            gnbLc.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            gnbLc.resourceType = 0;
            gnbMac->GetGnbCmacSapProvider()->AddLc(gnbLc, gnbRlc->GetNrMacSapUser());

            NrUeCmacSapProvider::LogicalChannelConfig ueLc{};
            ueLc.priority = 2;
            ueLc.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            ueLc.prioritizedBitRateKbps = 1000;
            ueLc.bucketSizeDurationMs = 100;
            ueLc.logicalChannelGroup = 1;
            ueMac->GetUeCmacSapProvider()->AddLc(3, ueLc, ueRlc->GetNrMacSapUser());

            auto dispatchDlTb = [&](uint16_t slotIdx, uint32_t tbSize, uint8_t harqId) {
                SfnSf sfn(0, 0, slotIdx, 2);
                gnbMac->SetCurrentSfn(sfn);
                auto dci = std::make_shared<DciInfoElementTdma>(1,
                                                                DciInfoElementTdma::DL,
                                                                1,
                                                                12,
                                                                24,
                                                                1,
                                                                nullptr,
                                                                tbSize,
                                                                1,
                                                                0,
                                                                DciInfoElementTdma::DATA,
                                                                0,
                                                                1);
                dci->m_harqProcess = harqId;
                VarTtiAllocInfo varTti(dci);
                varTti.m_rlcPduInfo.emplace_back(3, tbSize - 3);
                NrMacSchedSapUser::SchedConfigIndParameters ind(sfn);
                ind.m_slotAllocInfo.m_varTtiAllocInfo.push_back(varTti);
                gnbMac->GetNrMacSchedSapUser()->SchedConfigInd(ind);
            };

            // Scenario 1: Real NrGnbMac 30,000 B DL TB with 25x1400 B SDUs
            for (uint32_t i = 0; i < 25; ++i)
            {
                gnbRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(1400, static_cast<uint8_t>(0x10U + i)), 1, 3});
            }
            gnbPhy.ResetCaptured();
            dispatchDlTb(0, 30000, 0);

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                gnbPhy.macSubPduSizes.size(),
                22u,
                "Real NrGnbMac::DoSchedConfigIndication() must emit >=22 MAC subPDUs on a 30 KB "
                "DL TB via a single NotifyTxOpportunity()");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                gnbPhy.totalMacBytes,
                30000u,
                "Real NrGnbMac total MAC subPDU bytes must not exceed 30,000 B TB");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                gnbPhy.totalMacBytes,
                29500u,
                "Real NrGnbMac 30 KB DL TB utilization must exceed 98% (>=29,500 B)");

            dispatchDlTb(1, 30000, 1);
            NS_TEST_EXPECT_MSG_EQ(
                ueRlcUser.rxSizes.size(),
                25u,
                "Real NrGnbMac -> NrUeMac -> NrNtnRlcAm must deliver all 25x1400 B SDUs");
        }

        // --- 4A (Scenario 2): Exact-fit 200 B DL TB with 20 tiny 20 B SDUs in isolated stack ---
        // Verifies per-subPDU 2 B NrMacHeaderVs accounting so NrGnbMac::DoTransmitPdu's
        // m_tbSize >= m_used assertion never trips.
        {
            Config::Reset();
            MultiPduForwardingPhySapProvider gnbPhy;
            MultiPduForwardingPhySapProvider uePhy;
            MultiPduNullMacCschedSapProvider mockCsched;
            MultiPduNullMacSchedSapProvider mockSched;
            MultiPduVerifySduUser ueRlcUser;

            Ptr<NrGnbMac> gnbMac = CreateObject<NrGnbMac>();
            Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
            Ptr<NrNtnRlcAm> gnbRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();

            ScopedCleanupGuard cleanup([&]() {
                gnbPhy.uePeer = nullptr;
                uePhy.gnbPeer = nullptr;
                if (gnbRlc)
                {
                    gnbRlc->SetNrMacSapProvider(nullptr);
                    gnbRlc->SetNrRlcSapUser(nullptr);
                    gnbRlc->Dispose();
                    gnbRlc = nullptr;
                }
                if (ueRlc)
                {
                    ueRlc->SetNrMacSapProvider(nullptr);
                    ueRlc->SetNrRlcSapUser(nullptr);
                    ueRlc->Dispose();
                    ueRlc = nullptr;
                }
                if (gnbMac)
                {
                    gnbMac->Dispose();
                    gnbMac = nullptr;
                }
                if (ueMac)
                {
                    ueMac->Dispose();
                    ueMac = nullptr;
                }
                Simulator::Destroy();
            });

            gnbMac->SetNumHarqProcess(16);
            gnbMac->SetPhySapProvider(&gnbPhy);
            gnbMac->SetNrMacCschedSapProvider(&mockCsched);
            gnbMac->SetNrMacSchedSapProvider(&mockSched);
            gnbMac->SetCurrentSfn(SfnSf(0, 0, 0, 2));

            ueMac->SetNumHarqProcess(16);
            ueMac->SetPhySapProvider(&uePhy);
            ueMac->GetUeCmacSapProvider()->SetRnti(1);

            gnbPhy.uePeer = ueMac->GetPhySapUser();

            gnbRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            ueRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            gnbRlc->SetRnti(1);
            gnbRlc->SetLcId(3);
            ueRlc->SetRnti(1);
            ueRlc->SetLcId(3);
            gnbRlc->SetNrMacSapProvider(gnbMac->GetMacSapProvider());
            ueRlc->SetNrMacSapProvider(ueMac->GetUeMacSapProvider());
            ueRlc->SetNrRlcSapUser(&ueRlcUser);

            gnbMac->GetGnbCmacSapProvider()->AddUe(1);
            NrGnbCmacSapProvider::LcInfo gnbLc{};
            gnbLc.rnti = 1;
            gnbLc.lcId = 3;
            gnbLc.lcGroup = 1;
            gnbLc.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            gnbLc.resourceType = 0;
            gnbMac->GetGnbCmacSapProvider()->AddLc(gnbLc, gnbRlc->GetNrMacSapUser());

            NrUeCmacSapProvider::LogicalChannelConfig ueLc{};
            ueLc.priority = 2;
            ueLc.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            ueLc.prioritizedBitRateKbps = 1000;
            ueLc.bucketSizeDurationMs = 100;
            ueLc.logicalChannelGroup = 1;
            ueMac->GetUeCmacSapProvider()->AddLc(3, ueLc, ueRlc->GetNrMacSapUser());

            auto dispatchDlTb = [&](uint16_t slotIdx, uint32_t tbSize, uint8_t harqId) {
                SfnSf sfn(0, 0, slotIdx, 2);
                gnbMac->SetCurrentSfn(sfn);
                auto dci = std::make_shared<DciInfoElementTdma>(1,
                                                                DciInfoElementTdma::DL,
                                                                1,
                                                                12,
                                                                24,
                                                                1,
                                                                nullptr,
                                                                tbSize,
                                                                1,
                                                                0,
                                                                DciInfoElementTdma::DATA,
                                                                0,
                                                                1);
                dci->m_harqProcess = harqId;
                VarTtiAllocInfo varTti(dci);
                varTti.m_rlcPduInfo.emplace_back(3, tbSize - 3);
                NrMacSchedSapUser::SchedConfigIndParameters ind(sfn);
                ind.m_slotAllocInfo.m_varTtiAllocInfo.push_back(varTti);
                gnbMac->GetNrMacSchedSapUser()->SchedConfigInd(ind);
            };

            for (uint32_t i = 0; i < 20; ++i)
            {
                gnbRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(20, static_cast<uint8_t>(0x80U + i)), 1, 3});
            }
            gnbPhy.ResetCaptured();
            dispatchDlTb(0, 200, 0);

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                gnbPhy.macSubPduSizes.size(),
                7u,
                "Real NrGnbMac 200 B DL TB with 20 B SDUs must pack >=7 MAC subPDUs without "
                "overflowing m_tbSize");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                gnbPhy.totalMacBytes,
                200u,
                "Real NrGnbMac 200 B DL TB total MAC bytes must stay <= 200 B");

            for (uint16_t slot = 1; slot < 6; ++slot)
            {
                dispatchDlTb(slot, 200, static_cast<uint8_t>(slot));
            }
            NS_TEST_EXPECT_MSG_EQ(
                ueRlcUser.rxSizes.size(),
                20u,
                "All 20 tiny 20 B SDUs must deliver cleanly through real NrGnbMac -> NrUeMac");
            if (ueRlcUser.rxSizes.size() == 20u)
            {
                for (uint32_t i = 0; i < 20; ++i)
                {
                    NS_TEST_EXPECT_MSG_EQ(ueRlcUser.rxSizes[i],
                                          20u,
                                          "Tiny SDU #" << i << " size mismatch");
                    NS_TEST_EXPECT_MSG_EQ(ueRlcUser.rxUniform[i],
                                          true,
                                          "Tiny SDU #" << i << " integrity mismatch");
                }
            }
        }

        // --- 4B: Real NrUeMac UL DCI with simultaneous 6 B STATUS + 15 small 20 B DATA SDUs ---
        {
            Config::Reset();
            MultiPduForwardingPhySapProvider uePhy;
            MultiPduInspectMacProvider gnbMacMock;
            MultiPduVerifySduUser gnbRlcUser;
            MultiPduVerifySduUser ueRlcUser;

            Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> gnbRlc = CreateObject<NrNtnRlcAm>();

            ScopedCleanupGuard cleanup([&]() {
                gnbMacMock.peer = nullptr;
                if (ueRlc)
                {
                    ueRlc->SetNrMacSapProvider(nullptr);
                    ueRlc->SetNrRlcSapUser(nullptr);
                    ueRlc->Dispose();
                    ueRlc = nullptr;
                }
                if (gnbRlc)
                {
                    gnbRlc->SetNrMacSapProvider(nullptr);
                    gnbRlc->SetNrRlcSapUser(nullptr);
                    gnbRlc->Dispose();
                    gnbRlc = nullptr;
                }
                if (ueMac)
                {
                    ueMac->Dispose();
                    ueMac = nullptr;
                }
                Simulator::Destroy();
            });

            ueMac->SetNumHarqProcess(16);
            ueMac->SetPhySapProvider(&uePhy);
            ueMac->GetUeCmacSapProvider()->SetRnti(1);

            ueRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            gnbRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            ueRlc->SetRnti(1);
            ueRlc->SetLcId(3);
            gnbRlc->SetRnti(1);
            gnbRlc->SetLcId(3);
            ueRlc->SetNrMacSapProvider(ueMac->GetUeMacSapProvider());
            ueRlc->SetNrRlcSapUser(&ueRlcUser);
            gnbRlc->SetNrMacSapProvider(&gnbMacMock);
            gnbRlc->SetNrRlcSapUser(&gnbRlcUser);
            gnbMacMock.peer = ueRlc->GetNrMacSapUser();
            gnbMacMock.delay = MilliSeconds(0);

            NrUeCmacSapProvider::LogicalChannelConfig ueLc{};
            ueLc.priority = 2;
            ueLc.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
            ueLc.prioritizedBitRateKbps = 1000;
            ueLc.bucketSizeDurationMs = 100;
            ueLc.logicalChannelGroup = 1;
            ueMac->GetUeCmacSapProvider()->AddLc(3, ueLc, ueRlc->GetNrMacSapUser());

            // Trigger 6 B STATUS PDU on ueRlc via a polled DL SDU from gnbRlc.
            gnbRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(32, 0xAB), 1, 3});
            gnbRlc->GetNrMacSapUser()->NotifyTxOpportunity({60, 0, 0, 0, 1, 3});

            // Enqueue 15 small 20 B UL SDUs on ueRlc while STATUS PDU is also pending.
            for (uint32_t i = 0; i < 15; ++i)
            {
                ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(20, static_cast<uint8_t>(0x90U + i)), 1, 3});
            }

            // Deliver UL DCIs via real NrUeMac::ProcessUlDci(): verifies SendNewStatusData(),
            // SendTxData(), and SendBufferStatusReport() never overflow m_ulDci->m_tbSize.
            auto sendUlDci = [&](uint16_t slotIdx, uint32_t tbSize, uint8_t harqId) {
                uePhy.ResetCaptured();
                ueMac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, slotIdx, 0));
                auto dci = std::make_shared<DciInfoElementTdma>(1,
                                                                DciInfoElementTdma::UL,
                                                                1,
                                                                12,
                                                                10,
                                                                1,
                                                                nullptr,
                                                                tbSize,
                                                                1,
                                                                0,
                                                                DciInfoElementTdma::DATA,
                                                                0,
                                                                1);
                dci->m_harqProcess = harqId;
                Ptr<NrUlDciMessage> msg = Create<NrUlDciMessage>(dci);
                msg->SetKDelay(2);
                ueMac->GetPhySapUser()->ReceiveControlMessage(msg);
            };

            sendUlDci(1, 120, 0);
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                uePhy.totalMacBytes,
                120u,
                "Real NrUeMac UL TB (120 B) with STATUS + small DATA + SHORT_BSR must not "
                "overflow tbSize");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                uePhy.macSubPduSizes.size(),
                5u,
                "Real NrUeMac 120 B UL TB must pack STATUS + multiple DATA subPDUs + SHORT_BSR");

            sendUlDci(2, 500, 1);
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                uePhy.totalMacBytes,
                500u,
                "Real NrUeMac UL TB (500 B) must not overflow tbSize");
            NS_TEST_EXPECT_MSG_EQ(ueRlc->GetTxNext(),
                                  15u,
                                  "All 15 UL SDUs must finish across the two UL DCIs");
        }
    }

    /**
     * Subtest 5: Verify 12-bit TX window limit inside a single giant TxOpportunity and verify
     * tiny/exact trailing grant boundaries never emit 0-byte payload DATA PDUs.
     */
    void RunTxWindowBoundaryAndTinyTrailingGrantEdgeCases()
    {
        // --- 5A: 12-bit TX window (2048) inside a single 60 KB grant with 2055 queued SDUs ---
        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                if (txRlc)
                {
                    txRlc->SetNrMacSapProvider(nullptr);
                    txRlc->SetNrRlcSapUser(nullptr);
                    txRlc->Dispose();
                    txRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(12));
            txRlc->SetAttribute("PollPdu", UintegerValue(4096));
            txRlc->SetAttribute("PollByte", UintegerValue(10000000));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);

            const uint32_t windowSize = txRlc->GetWindowSize();
            NS_TEST_EXPECT_MSG_EQ(windowSize, 2048u, "12-bit SN window size must be 2048");

            constexpr uint32_t kExtraSdus = 7;
            constexpr uint32_t kSduBytes = 10;
            for (uint32_t i = 0; i < windowSize + kExtraSdus; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(kSduBytes, static_cast<uint8_t>(i & 0xFFU)), 1, 3});
            }

            // One 60 KB grant is large enough for all 2055 SDUs, but MUST stop at window = 2048.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({60000, 0, 0, 0, 1, 3});

            NS_TEST_EXPECT_MSG_EQ(
                txMac.txDatas.size(),
                windowSize,
                "Single giant TxOpportunity must pack exactly 2048 SDUs and stop at TX window");
            NS_TEST_EXPECT_MSG_EQ(txRlc->GetTxNext(),
                                  windowSize,
                                  "TX_Next must stop at exact 12-bit window boundary (2048)");
            NS_TEST_EXPECT_MSG_EQ(txRlc->GetTxNextAck(),
                                  0u,
                                  "TX_Next_Ack must remain 0 before STATUS arrives");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.txQueueSize,
                                  kExtraSdus * kSduBytes,
                                  "Excess SDUs beyond TX window must stay queued in BSR");
            if (!txMac.txDatas.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    txMac.txDatas.back().poll,
                    true,
                    "Window-stalling 2048th PDU must set P=1 (TS 38.322 Sec. 5.3.3.2)");
            }
        }

        // --- 5B: Tiny grant rejection (<7 B) and exact trailing boundary sweep (104..115 B) ---
        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                if (txRlc)
                {
                    txRlc->SetNrMacSapProvider(nullptr);
                    txRlc->SetNrRlcSapUser(nullptr);
                    txRlc->Dispose();
                    txRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(100, 0x55), 1, 3});

            for (uint32_t tinyGrant = 1; tinyGrant <= 6; ++tinyGrant)
            {
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({tinyGrant, 0, 0, 0, 1, 3});
            }
            NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.size(),
                                  0u,
                                  "Grants < 7 B (18-bit SN min DATA PDU) must emit 0 DATA PDUs");
        }

        for (uint32_t grantBytes = 104; grantBytes <= 115; ++grantBytes)
        {
            Config::Reset();
            MultiPduInspectMacProvider txMac;
            MultiPduVerifySduUser rxUser;
            Ptr<NrNtnRlcAm> txRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                txMac.peer = nullptr;
                for (Ptr<NrNtnRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            rxRlc->SetAttribute("SnFieldLength", UintegerValue(18));
            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrRlcSapUser(&rxUser);
            txMac.peer = rxRlc->GetNrMacSapUser();
            txMac.delay = MilliSeconds(0);

            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(100, 0xA1), 1, 3});
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(100, 0xA2), 1, 3});

            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({grantBytes, 0, 0, 0, 1, 3});
            const uint32_t maxMacBudget = grantBytes + MacSubheaderSizeFor(grantBytes);
            NS_TEST_EXPECT_MSG_LT_OR_EQ(txMac.SumRlcBytes(0),
                                        grantBytes,
                                        "Trailing boundary grant=" << grantBytes
                                                                   << ": RLC bytes exceeded grant");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                txMac.SumMacBytes(0),
                maxMacBudget,
                "Trailing boundary grant=" << grantBytes << ": MAC bytes exceeded TB budget");
            for (const auto& rec : txMac.txDatas)
            {
                NS_TEST_EXPECT_MSG_GT(rec.payloadSize,
                                      0u,
                                      "Trailing boundary grant=" << grantBytes
                                                                 << ": must never emit 0-byte DATA");
            }

            // Drain remainder and confirm both 100 B SDUs reassemble cleanly.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({300, 0, 1, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  2u,
                                  "Trailing boundary grant=" << grantBytes
                                                             << ": both 100 B SDUs must deliver");
            if (rxUser.rxSizes.size() == 2u)
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[0], 100u, "SDU 0 size mismatch");
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[1], 100u, "SDU 1 size mismatch");
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[0], true, "SDU 0 byte integrity mismatch");
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[1], true, "SDU 1 byte integrity mismatch");
            }
        }
    }

    /**
     * Subtest 6: Verify full-stack 100 MHz Ka-band (mu=2, 20/30 GHz, 256-QAM) DL throughput with
     * NrNtnRlcAm and 1400 B UDP packets exceeds the 44.8 Mbps single-PDU ceiling with wideband
     * TBs >= 12,000 B.
     */
    void RunWidebandKaBandDlThroughputRegression()
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        uint32_t maxDlTbSize = 0;
        ScopedCleanupGuard cleanup([&]() { Simulator::Destroy(); });

        const double satAltM = 600000.0; // LEO 600 km
        const double dlFreq = 20.0e9;
        const double ulFreq = 30.0e9;
        const double bw = 100.0e6;
        const uint8_t mu = 2; // 60 kHz SCS, 0.25 ms slot (4000 slots/s)
        const Time slotPeriod = MicroSeconds(250);

        const double approxRttSec = 2.0 * satAltM / nr_ntn::SPEED_OF_LIGHT_MPS;
        const uint32_t kOffset = NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(
            Seconds(approxRttSec * 1.15),
            slotPeriod,
            4);
        const uint32_t harqTimeout = kOffset + 40;

        Config::SetDefault("ns3::NrGnbRrc::QosFlowToRlcMapping",
                           EnumValue(NrGnbRrc::RLC_NTN_AM_ALWAYS));
        Config::SetDefault("ns3::NrUeRrc::UseNtnRlcAm", BooleanValue(true));
        Config::SetDefault("ns3::NrGnbMac::NumHarqProcess", UintegerValue(16));
        Config::SetDefault("ns3::NrUeMac::NumHarqProcess", UintegerValue(16));
        Config::SetDefault("ns3::NrNtnRlcAm::SnFieldLength", UintegerValue(18));
        Config::SetDefault("ns3::NrNtnRlcAm::MaxTxBufferSize", UintegerValue(8 * 1024 * 1024));
        Config::SetDefault("ns3::NrNtnRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(200)));
        Config::SetDefault("ns3::NrNtnRlcAm::ReassemblyTimer", TimeValue(MilliSeconds(100)));
        Config::SetDefault("ns3::NrNtnRlcAm::StatusProhibitTimer", TimeValue(MilliSeconds(20)));
        Config::SetDefault("ns3::NrSpectrumPhy::MaxTaResidualTolerance",
                           TimeValue(MicroSeconds(50)));

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        epcHelper->SetAttribute("S1uLinkDelay", TimeValue(MilliSeconds(0)));
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        nrHelper->SetDlErrorModel("ns3::NrEesmIrT2");
        nrHelper->SetUlErrorModel("ns3::NrEesmIrT2");
        nrHelper->SetGnbDlAmcAttribute("AmcModel", EnumValue(NrAmc::ErrorModel));
        nrHelper->SetGnbUlAmcAttribute("AmcModel", EnumValue(NrAmc::ErrorModel));
        nrHelper->SetSchedulerTypeId(NrMacSchedulerTdmaRR::GetTypeId());
        nrHelper->SetSchedulerAttribute("HarqTimeoutSlots", UintegerValue(harqTimeout));
        nrHelper->SetSchedulerAttribute("EnableNtnInflightBsrAccounting", BooleanValue(true));
        nrHelper->SetSchedulerAttribute("DisableDlHarqFeedback", BooleanValue(true));
        nrHelper->SetSchedulerAttribute("FixedMcsDl", BooleanValue(true));
        nrHelper->SetSchedulerAttribute("StartingMcsDl", UintegerValue(27));
        nrHelper->SetSchedulerAttribute("FixedMcsUl", BooleanValue(true));
        nrHelper->SetSchedulerAttribute("StartingMcsUl", UintegerValue(10));

        NodeContainer gnbNodes;
        NodeContainer ueNodes;
        gnbNodes.Create(1);
        ueNodes.Create(1);

        Ptr<LeoCircularOrbitMobilityModel> satMob = CreateObject<LeoCircularOrbitMobilityModel>();
        satMob->SetAttribute("Altitude", DoubleValue(satAltM / 1000.0));
        satMob->SetAttribute("Inclination", DoubleValue(53.0));
        satMob->SetAttribute("Resolution", TimeValue(Seconds(0)));
        satMob->SetAttribute("EarthRotationPeriod",
                             TimeValue(Seconds(nr_ntn::SIDEREAL_DAY_SECONDS)));
        gnbNodes.Get(0)->AggregateObject(satMob);
        satMob->SetPosition(Vector(0.0, 0.0, 0.0));

        Vector satGeo = satMob->GetGeographicPosition();
        Ptr<GeocentricEcefMobilityModel> ueMob = CreateObject<GeocentricEcefMobilityModel>();
        ueMob->SetGeographicPosition(Vector(satGeo.x, satGeo.y, 0.0));
        ueNodes.Get(0)->AggregateObject(ueMob);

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

        nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetGnbAntennaAttribute("IsDualPolarized", BooleanValue(true));
        nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
        nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
        nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));
        nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetUeAntennaAttribute("IsDualPolarized", BooleanValue(true));
        nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));

        NetDeviceContainer gnbDevs = nrHelper->InstallGnbDevice(gnbNodes, allBwps);
        NetDeviceContainer ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);

        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));

        gnbDev->GetPhy(0)->SetAttribute("Numerology", UintegerValue(mu));
        gnbDev->GetPhy(0)->SetAttribute("Pattern", StringValue("DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|"));
        gnbDev->GetPhy(0)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
        gnbDev->GetPhy(0)->SetTxPower(46.0);
        gnbDev->GetPhy(1)->SetAttribute("Numerology", UintegerValue(mu));
        gnbDev->GetPhy(1)->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbDev->GetPhy(1)->SetAttribute("CellSpecificKoffset", UintegerValue(kOffset));
        ueDev->GetPhy(0)->SetTxPower(45.0);
        ueDev->GetPhy(1)->SetTxPower(45.0);

        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(ueNodes.Get(0)->GetObject<MobilityModel>());
        ueTa->SetSatelliteMobility(gnbNodes.Get(0)->GetObject<MobilityModel>());
        ueTa->SetPropagationDelayModel(delayModel);
        ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);
        ueDev->GetPhy(1)->SetNtnTimingAdvance(ueTa);

        gnbDev->GetMac(0)->TraceConnectWithoutContext(
            "DlScheduling",
            MakeBoundCallback(
                +[](uint32_t* maxTbPtr, NrSchedulingCallbackInfo info) {
                    if (info.m_tbSize > *maxTbPtr)
                    {
                        *maxTbPtr = info.m_tbSize;
                    }
                },
                &maxDlTbSize));

        auto [remoteHost, remoteHostAddr] =
            epcHelper->SetupRemoteHost("10Gb/s", 2500, MilliSeconds(0));
        (void)remoteHostAddr;

        InternetStackHelper internet;
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ueIpIface = epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        const uint16_t dlPort = 7100;
        PacketSinkHelper sinkHelper("ns3::UdpSocketFactory",
                                    InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        ApplicationContainer sinkApps = sinkHelper.Install(ueNodes.Get(0));
        sinkApps.Start(Seconds(0.01));
        sinkApps.Stop(Seconds(0.165));

        // 1400 B UDP packets at 28 us interval = 400 Mbps offered over 100 ms (~5.00 MB),
        // requiring >=12,000 B wideband TBs per 250 us slot even when RLC drains without backlog.
        // Single-PDU bug at mu=2 (0.25 ms slot) hard-caps DL at 44.8 Mbps (<=644 KB over 115 ms).
        UdpClientHelper client(ueIpIface.GetAddress(0), dlPort);
        client.SetAttribute("MaxPackets", UintegerValue(4000));
        client.SetAttribute("Interval", TimeValue(MicroSeconds(28)));
        client.SetAttribute("PacketSize", UintegerValue(1400));
        ApplicationContainer clientApps = client.Install(remoteHost);
        clientApps.Start(Seconds(0.05));
        clientApps.Stop(Seconds(0.15));

        Simulator::Stop(Seconds(0.165));
        Simulator::Run();

        const uint64_t rxBytes = DynamicCast<PacketSink>(sinkApps.Get(0))->GetTotalRx();
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            maxDlTbSize,
            12000u,
            "100 MHz Ka-band (mu=2, 256-QAM) DL link must schedule wideband TBs >= 12,000 B");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            rxBytes,
            3000000u,
            "100 MHz Ka-band DL with NrNtnRlcAm and 1400 B packets must deliver >=3.0 MB "
            "(>240 Mbps over 100 ms burst) instead of being hard-capped at 44.8 Mbps");
    }

    void DoRun() override
    {
        RunWidebandDlNewSduPacking();
        RunStatusPduDoesNotDiscardRemainingTb();
        RunMixedStatusRetxNewPriorityAndRetxResegmentation();
        RunRealGnbMacAndUeMacMultiSubPduBudgetSafety();
        RunTxWindowBoundaryAndTinyTrailingGrantEdgeCases();
        RunWidebandKaBandDlThroughputRegression();
    }
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TR 38.821 Sec. 5.1 / Sec. 6.1.1 and TS 38.213 Sec. 5 transparent
 *        feeder-link SNR cascade and residual Doppler ICI on DL CTRL (RLM/RLF) and UL SRS
 *        in standalone NR builds (without contrib/aerospace).
 */
class NrNtnTransparentDlCtrlAndUlSrsCascadeTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnTransparentDlCtrlAndUlSrsCascadeTestCase()
        : TestCase("Standalone transparent feeder-link SNR cascade and Doppler ICI on DL CTRL "
                   "RLM-RLF and UL SRS")
    {
    }

  private:
    static constexpr uint16_t CELL_ID = 1;           ///< Serving cell ID for isolated rigs
    static constexpr uint16_t NEIGHBOR_CELL_ID = 2;  ///< Neighbor cell ID for interference checks
    static constexpr uint16_t UE_RNTI = 7;           ///< UE C-RNTI for isolated rigs
    static constexpr uint32_t NUM_RBS = 6;           ///< Initial 6-RB grid for isolated rigs
    static constexpr double NOISE_PSD = 1e-17;       ///< Uniform noise PSD [W/Hz]
    static constexpr double SCS_HZ = 15000.0;        ///< Numerology 0 subcarrier spacing [Hz]

    /**
     * RAII guard destroying ns-3 simulator state before local trace targets unwind.
     */
    struct SimDestroyGuard
    {
        /**
         * Destroy simulator state on scope exit.
         */
        ~SimDestroyGuard()
        {
            Simulator::Destroy();
        }
    };

    /**
     * Minimal NrUeCphySapUser mock recording RLM out-of-sync, in-sync, and reset calls.
     */
    class RlmRecordingCphySapUser : public NrUeCphySapUser
    {
      public:
        void RecvMasterInformationBlock(uint16_t,
                                        uint32_t,
                                        NrRrcSap::MasterInformationBlock) override
        {
        }

        void RecvSystemInformationBlockType1(uint16_t,
                                             uint32_t,
                                             NrRrcSap::SystemInformationBlockType1) override
        {
        }

        void ReportUeMeasurements(UeMeasurementsParameters) override
        {
        }

        void NotifyOutOfSync() override
        {
            ++outOfSyncCount;
        }

        void NotifyInSync() override
        {
            ++inSyncCount;
        }

        void ResetSyncIndicationCounter() override
        {
            ++resetCount;
        }

        uint32_t outOfSyncCount{0}; ///< Number of PHY out-of-sync indications
        uint32_t inSyncCount{0};    ///< Number of PHY in-sync indications
        uint32_t resetCount{0};     ///< Number of sync indication counter resets
    };

    /**
     * Compute independent 3GPP TR 38.821 Sec. 6.1.1 reference post-penalty SINR (linear).
     *
     * @param serviceSinrLinear Service-link SINR in linear scale.
     * @param residualCfoHz Residual Doppler CFO [Hz] (0 = none).
     * @param scsHz Subcarrier spacing [Hz].
     * @param feederSnrLinear Transparent feeder-link SNR in linear scale (<= 0 = inf).
     * @return Expected effective cascaded linear SINR.
     */
    static double ComputeExpectedCascadedSinr(double serviceSinrLinear,
                                              double residualCfoHz,
                                              double scsHz,
                                              double feederSnrLinear)
    {
        double eff = serviceSinrLinear;
        if (residualCfoHz != 0.0 && scsHz > 0.0)
        {
            const double x = M_PI * std::abs(residualCfoHz) / scsHz;
            const double sinc = (x > 1e-12) ? (std::sin(x) / x) : 1.0;
            const double alpha = sinc * sinc;
            eff = (alpha * eff) / (1.0 + (1.0 - alpha) * eff);
        }
        if (feederSnrLinear > 0.0)
        {
            eff = (eff * feederSnrLinear) / (eff + feederSnrLinear);
        }
        return eff;
    }

    /**
     * Isolated UE DL CTRL NrSpectrumPhy + NrUePhy harness with RAII disposal.
     */
    struct IsolatedDlCtrlRig
    {
        RlmRecordingCphySapUser cphyUser;        ///< Mock CPHY SAP user capturing RLM calls
        std::vector<double> dlCtrlTraceSinrs;    ///< Linear SINRs reported on NrUePhy DlCtrlSinr
        std::vector<Ptr<SpectrumValue>> spectra; ///< Per-RB SINR spectra from m_interferenceCtrl

        Ptr<Node> ueNode;                        ///< UE host node
        Ptr<ConstantPositionMobilityModel> ueMob;  ///< Stationary UE mobility
        Ptr<ConstantPositionMobilityModel> gnbMob; ///< Stationary gNB mobility
        Ptr<MultiModelSpectrumChannel> channel;  ///< Spectrum channel
        Ptr<NrAlwaysOnAccessManager> cam;        ///< Channel access manager
        Ptr<NrUeNetDevice> ueDev;                ///< UE net device
        Ptr<NrUePhy> uePhy;                      ///< Real NrUePhy under test
        Ptr<NrSpectrumPhy> ueSpecPhy;            ///< UE DL NrSpectrumPhy under test
        Ptr<NrGnbPhy> gnbTxPhy;                  ///< Minimal gNB TX NrPhy
        Ptr<NrSpectrumPhy> gnbTxSpecPhy;         ///< gNB DL TX NrSpectrumPhy
        Ptr<NrSpectrumPhy> nbrTxSpecPhy;         ///< Neighbor gNB TX NrSpectrumPhy
        Ptr<NrChunkProcessor> ctrlSinrProc;      ///< DL CTRL SINR chunk processor
        Ptr<const SpectrumModel> spectrumModel;  ///< DL spectrum model

        /**
         * Construct and wire the isolated UE DL CTRL + RLM rig.
         */
        IsolatedDlCtrlRig()
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            ueNode = CreateObject<Node>();
            ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(0.0, 0.0, 0.0));
            ueNode->AggregateObject(ueMob);

            gnbMob = CreateObject<ConstantPositionMobilityModel>();
            gnbMob->SetPosition(Vector(0.0, 0.0, 600000.0));

            channel = CreateObject<MultiModelSpectrumChannel>();
            cam = CreateObject<NrAlwaysOnAccessManager>();

            ueDev = CreateObject<NrUeNetDevice>();
            ueDev->SetImsi(1);
            ueDev->SetNode(ueNode);

            uePhy = CreateObject<NrUePhy>();
            uePhy->SetBwpId(0);
            uePhy->SetDevice(ueDev);
            uePhy->SetRbOverhead(0.0);
            uePhy->InstallCentralFrequency(2.0e9);
            uePhy->SetNumerology(0);
            uePhy->SetCam(cam);
            uePhy->SetUeCphySapUser(&cphyUser);

            ueSpecPhy = CreateObject<NrSpectrumPhy>();
            ueSpecPhy->SetIsGnb(false);
            ueSpecPhy->InstallPhy(uePhy);
            ueSpecPhy->SetDevice(ueDev);
            ueSpecPhy->SetMobility(ueMob);
            ueSpecPhy->SetChannel(channel);
            ueSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());
            cam->SetNrSpectrumPhy(ueSpecPhy);
            uePhy->InstallSpectrumPhy(ueSpecPhy);

            gnbTxPhy = CreateObject<NrGnbPhy>();
            gnbTxPhy->DoSetCellId(CELL_ID);
            gnbTxPhy->SetBwpId(0);
            gnbTxPhy->SetAttribute("Numerology", UintegerValue(0));

            gnbTxSpecPhy = CreateObject<NrSpectrumPhy>();
            gnbTxSpecPhy->SetIsGnb(true);
            gnbTxSpecPhy->InstallPhy(gnbTxPhy);
            gnbTxSpecPhy->SetMobility(gnbMob);
            gnbTxSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());

            nbrTxSpecPhy = CreateObject<NrSpectrumPhy>();
            nbrTxSpecPhy->SetIsGnb(true);
            nbrTxSpecPhy->SetMobility(gnbMob);
            nbrTxSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());

            ctrlSinrProc = Create<NrChunkProcessor>();
            ctrlSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::ReportDlCtrlSinr, ueSpecPhy));
            ctrlSinrProc->AddCallback(MakeBoundCallback(
                +[](std::vector<Ptr<SpectrumValue>>* out, const SpectrumValue& sinr) {
                    out->push_back(sinr.Copy());
                },
                &spectra));
            ueSpecPhy->AddDlCtrlSinrChunkProcessor(ctrlSinrProc);

            uePhy->TraceConnectWithoutContext(
                "DlCtrlSinr",
                MakeBoundCallback(
                    +[](std::vector<double>* out, uint16_t, uint16_t, double avgSinr, uint16_t) {
                        out->push_back(avgSinr);
                    },
                    &dlCtrlTraceSinrs));

            uePhy->GetUeCphySapProvider()->SynchronizeWithGnb(CELL_ID);
            uePhy->GetUeCphySapProvider()->SetRnti(UE_RNTI);

            spectrumModel = NrSpectrumValueHelper::GetSpectrumModel(NUM_RBS, 2.0e9, SCS_HZ);
            Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(spectrumModel);
            *noisePsd = NOISE_PSD;
            ueSpecPhy->SetNoisePowerSpectralDensity(noisePsd);
        }

        /**
         * RAII destructor detaching raw SAP pointers and destroying ns-3 objects cleanly.
         */
        ~IsolatedDlCtrlRig()
        {
            if (uePhy)
            {
                uePhy->SetUeCphySapUser(nullptr);
            }
            if (ueSpecPhy)
            {
                ueSpecPhy->Dispose();
                ueSpecPhy = nullptr;
            }
            if (uePhy)
            {
                uePhy->Dispose();
                uePhy = nullptr;
            }
            if (gnbTxSpecPhy)
            {
                gnbTxSpecPhy->Dispose();
                gnbTxSpecPhy = nullptr;
            }
            if (gnbTxPhy)
            {
                gnbTxPhy->Dispose();
                gnbTxPhy = nullptr;
            }
            if (nbrTxSpecPhy)
            {
                nbrTxSpecPhy->Dispose();
                nbrTxSpecPhy = nullptr;
            }
            if (channel)
            {
                channel->Dispose();
                channel = nullptr;
            }
            Simulator::Destroy();
        }

        /**
         * Schedule one serving DL CTRL burst (and optional co-channel neighbor-cell interferer).
         *
         * @param at Simulation time to start reception.
         * @param rxSnrLinear Desired signal-to-noise ratio in linear scale.
         * @param interfInrLinear Neighbor interferer-to-noise ratio (0 = none).
         */
        void ScheduleDlCtrlBurst(Time at, double rxSnrLinear, double interfInrLinear = 0.0)
        {
            const Time dur = MicroSeconds(70);
            if (interfInrLinear > 0.0)
            {
                Ptr<SpectrumValue> intPsd = Create<SpectrumValue>(spectrumModel);
                *intPsd = NOISE_PSD * interfInrLinear;
                Ptr<NrSpectrumSignalParametersDlCtrlFrame> intSig =
                    Create<NrSpectrumSignalParametersDlCtrlFrame>();
                intSig->duration = dur;
                intSig->txPhy = nbrTxSpecPhy;
                intSig->psd = intPsd;
                intSig->cellId = NEIGHBOR_CELL_ID;
                intSig->pss = false;
                Simulator::Schedule(at, &NrSpectrumPhy::StartRx, ueSpecPhy, intSig);
            }

            Ptr<SpectrumValue> rxPsd = Create<SpectrumValue>(spectrumModel);
            *rxPsd = NOISE_PSD * rxSnrLinear;
            Ptr<NrSpectrumSignalParametersDlCtrlFrame> sig =
                Create<NrSpectrumSignalParametersDlCtrlFrame>();
            sig->duration = dur;
            sig->txPhy = gnbTxSpecPhy;
            sig->psd = rxPsd;
            sig->cellId = CELL_ID;
            sig->pss = true;
            Simulator::Schedule(at, &NrSpectrumPhy::StartRx, ueSpecPhy, sig);
        }
    };

    /**
     * Isolated gNB UL SRS NrSpectrumPhy + NrGnbPhy harness with RAII disposal.
     */
    struct IsolatedUlSrsRig
    {
        std::vector<double> srsCallbackSinrs;    ///< Band-averaged SINRs from UpdateSrsSinrPerceived
        std::vector<Ptr<SpectrumValue>> spectra; ///< Per-RB SINR spectra from m_interferenceSrs

        Ptr<ConstantPositionMobilityModel> gnbMob; ///< Stationary gNB mobility
        Ptr<ConstantPositionMobilityModel> ueMob;  ///< Stationary UE mobility
        Ptr<MultiModelSpectrumChannel> channel;    ///< Spectrum channel
        Ptr<NrGnbPhy> gnbPhy;                      ///< Minimal gNB UL NrPhy
        Ptr<NrSpectrumPhy> gnbRxSpecPhy;           ///< gNB UL NrSpectrumPhy under test
        Ptr<NrSpectrumPhy> ueTxSpecPhy;            ///< UE UL TX NrSpectrumPhy
        Ptr<NrSpectrumPhy> nbrUeTxSpecPhy;         ///< Interfering neighbor UE TX NrSpectrumPhy
        Ptr<NrChunkProcessor> srsSinrProc;         ///< UL SRS SINR chunk processor
        Ptr<const SpectrumModel> spectrumModel;    ///< UL spectrum model

        /**
         * Construct and wire the isolated gNB UL SRS rig.
         */
        IsolatedUlSrsRig()
        {
            Config::Reset();
            RngSeedManager::SetSeed(1);
            RngSeedManager::SetRun(1);

            spectrumModel = NrSpectrumValueHelper::GetSpectrumModel(NUM_RBS, 1.9e9, SCS_HZ);
            gnbMob = CreateObject<ConstantPositionMobilityModel>();
            gnbMob->SetPosition(Vector(0.0, 0.0, 600000.0));
            ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(0.0, 0.0, 0.0));

            channel = CreateObject<MultiModelSpectrumChannel>();

            gnbPhy = CreateObject<NrGnbPhy>();
            gnbPhy->DoSetCellId(CELL_ID);
            gnbPhy->SetBwpId(1);
            gnbPhy->SetAttribute("Numerology", UintegerValue(0));

            ueTxSpecPhy = CreateObject<NrSpectrumPhy>();
            ueTxSpecPhy->SetIsGnb(false);
            ueTxSpecPhy->SetMobility(ueMob);
            ueTxSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());

            nbrUeTxSpecPhy = CreateObject<NrSpectrumPhy>();
            nbrUeTxSpecPhy->SetIsGnb(false);
            nbrUeTxSpecPhy->SetMobility(ueMob);
            nbrUeTxSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());

            gnbRxSpecPhy = CreateObject<NrSpectrumPhy>();
            gnbRxSpecPhy->SetIsGnb(true);
            gnbRxSpecPhy->InstallPhy(gnbPhy);
            // SetDevice after SetIsGnb(true) initializes m_interferenceSrs.
            gnbRxSpecPhy->SetDevice(nullptr);
            gnbRxSpecPhy->SetMobility(gnbMob);
            gnbRxSpecPhy->SetChannel(channel);
            gnbRxSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());

            Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(spectrumModel);
            *noisePsd = NOISE_PSD;
            gnbRxSpecPhy->SetNoisePowerSpectralDensity(noisePsd);

            srsSinrProc = Create<NrChunkProcessor>();
            srsSinrProc->AddCallback(
                MakeCallback(&NrSpectrumPhy::UpdateSrsSinrPerceived, gnbRxSpecPhy));
            srsSinrProc->AddCallback(MakeBoundCallback(
                +[](std::vector<Ptr<SpectrumValue>>* out, const SpectrumValue& sinr) {
                    out->push_back(sinr.Copy());
                },
                &spectra));
            gnbRxSpecPhy->AddSrsSinrChunkProcessor(srsSinrProc);

            gnbRxSpecPhy->AddSrsSinrReportCallback(MakeBoundCallback(
                +[](std::vector<double>* out, uint16_t, uint16_t, double avgSinr) {
                    out->push_back(avgSinr);
                },
                &srsCallbackSinrs));
        }

        /**
         * RAII destructor disposing ns-3 objects before stack members unwind.
         */
        ~IsolatedUlSrsRig()
        {
            if (gnbRxSpecPhy)
            {
                gnbRxSpecPhy->Dispose();
                gnbRxSpecPhy = nullptr;
            }
            if (gnbPhy)
            {
                gnbPhy->Dispose();
                gnbPhy = nullptr;
            }
            if (ueTxSpecPhy)
            {
                ueTxSpecPhy->Dispose();
                ueTxSpecPhy = nullptr;
            }
            if (nbrUeTxSpecPhy)
            {
                nbrUeTxSpecPhy->Dispose();
                nbrUeTxSpecPhy = nullptr;
            }
            if (channel)
            {
                channel->Dispose();
                channel = nullptr;
            }
            Simulator::Destroy();
        }

        /**
         * Schedule one serving UL SRS burst (and optional co-channel neighbor UL interferer).
         *
         * @param at Simulation time to start reception.
         * @param rxSnrLinear Desired SRS signal-to-noise ratio in linear scale.
         * @param interfInrLinear Neighbor interferer-to-noise ratio (0 = none).
         */
        void ScheduleUlSrsBurst(Time at, double rxSnrLinear, double interfInrLinear = 0.0)
        {
            const Time dur = MicroSeconds(70);
            if (interfInrLinear > 0.0)
            {
                Ptr<SpectrumValue> intPsd = Create<SpectrumValue>(spectrumModel);
                *intPsd = NOISE_PSD * interfInrLinear;
                Ptr<NrSpectrumSignalParametersUlCtrlFrame> intSig =
                    Create<NrSpectrumSignalParametersUlCtrlFrame>();
                intSig->duration = dur;
                intSig->txPhy = nbrUeTxSpecPhy;
                intSig->psd = intPsd;
                intSig->cellId = NEIGHBOR_CELL_ID;
                intSig->ctrlMsgList.push_back(Create<NrSrsMessage>());
                Simulator::Schedule(at, &NrSpectrumPhy::StartRx, gnbRxSpecPhy, intSig);
            }

            Ptr<SpectrumValue> rxPsd = Create<SpectrumValue>(spectrumModel);
            *rxPsd = NOISE_PSD * rxSnrLinear;
            Ptr<NrSpectrumSignalParametersUlCtrlFrame> sig =
                Create<NrSpectrumSignalParametersUlCtrlFrame>();
            sig->duration = dur;
            sig->txPhy = ueTxSpecPhy;
            sig->psd = rxPsd;
            sig->cellId = CELL_ID;
            sig->ctrlMsgList.push_back(Create<NrSrsMessage>());
            Simulator::Schedule(at, [this, sig]() {
                gnbRxSpecPhy->AddExpectedSrsRnti(UE_RNTI);
                gnbRxSpecPhy->StartRx(sig);
            });
        }
    };

    /**
     * Sub-test 1: Verify exact harmonic feeder-link SNR cascade, RX/TX fallback resolution,
     * residual Doppler OFDM ICI, co-channel interference ordering, and RLM out-of-sync /
     * in-sync state transitions on DL CTRL (m_interferenceCtrl -> ReportDlCtrlSinr -> RlfDetection).
     */
    void VerifyDlCtrlFeederCascadeAndDopplerIciExact()
    {
        IsolatedDlCtrlRig rig;

        auto nullFeederCb =
            MakeNullCallback<double, Ptr<const MobilityModel>, Ptr<const MobilityModel>>();
        auto makeConstFeederCb = [](double val) {
            return MakeBoundCallback(
                +[](double v, Ptr<const MobilityModel>, Ptr<const MobilityModel>) { return v; },
                val);
        };

        Ptr<NrNtnDopplerModel> doppler = CreateObject<NrNtnDopplerModel>();
        doppler->SetPreCompensationMode(NrNtnDopplerModel::EPHEMERIS_GNSS);
        doppler->SetAttribute("FixedResidualCfoHz", DoubleValue(3750.0));

        // Burst 0 (t=1 ms): Regenerative baseline (feeder = 0, no Doppler) -> exact 100.0 (+20 dB)
        rig.ScheduleDlCtrlBurst(MilliSeconds(1), 100.0);

        // Burst 1 (t=2 ms): RX-side fixed feeder SNR = 10.0 (+10 dB) -> harmonic 100*10/110
        Simulator::Schedule(MilliSeconds(2) - MicroSeconds(10), [&rig]() {
            rig.ueSpecPhy->SetFixedFeederSnrLinear(10.0);
        });
        rig.ScheduleDlCtrlBurst(MilliSeconds(2), 100.0);

        // Burst 2 (t=3 ms): TX-side-only feeder SNR callback = 2.5 (+4 dB), UE RX cleared
        Simulator::Schedule(MilliSeconds(3) - MicroSeconds(10), [&rig, &makeConstFeederCb]() {
            rig.ueSpecPhy->SetFixedFeederSnrLinear(0.0);
            rig.gnbTxSpecPhy->SetFeederSnrCallback(makeConstFeederCb(2.5));
        });
        rig.ScheduleDlCtrlBurst(MilliSeconds(3), 100.0);

        // Burst 3 (t=4 ms): TX-side feeder blackout = 1e-5 (-50 dB)
        Simulator::Schedule(MilliSeconds(4) - MicroSeconds(10), [&rig, &makeConstFeederCb]() {
            rig.gnbTxSpecPhy->SetFeederSnrCallback(makeConstFeederCb(1e-5));
        });
        rig.ScheduleDlCtrlBurst(MilliSeconds(4), 100.0);

        // Burst 4 (t=5 ms): RX-side residual Doppler CFO = 3750 Hz on 15 kHz SCS (feeder = 0)
        Simulator::Schedule(MilliSeconds(5) - MicroSeconds(10), [&rig, &nullFeederCb, doppler]() {
            rig.gnbTxSpecPhy->SetFeederSnrCallback(nullFeederCb);
            rig.ueSpecPhy->SetNtnDopplerModel(doppler);
        });
        rig.ScheduleDlCtrlBurst(MilliSeconds(5), 100.0);

        // Burst 5 (t=6 ms): TX-side-only residual Doppler CFO = 3750 Hz (UE Doppler cleared)
        Simulator::Schedule(MilliSeconds(6) - MicroSeconds(10), [&rig, doppler]() {
            rig.ueSpecPhy->SetNtnDopplerModel(nullptr);
            rig.gnbTxSpecPhy->SetNtnDopplerModel(doppler);
        });
        rig.ScheduleDlCtrlBurst(MilliSeconds(6), 100.0);

        // Burst 6 (t=7 ms): Combined Doppler CFO (3750 Hz) + feeder SNR (5.0) + co-channel
        // neighbor-cell DL CTRL interferer (INR = 9.0 -> service SINR = 100 / 10 = 10.0)
        Simulator::Schedule(MilliSeconds(7) - MicroSeconds(10), [&rig, &makeConstFeederCb]() {
            rig.gnbTxSpecPhy->SetFeederSnrCallback(makeConstFeederCb(5.0));
        });
        rig.ScheduleDlCtrlBurst(MilliSeconds(7), 100.0, 9.0);

        // Phase B (t=10..209 ms): Enable RLM with TX-side -50 dB feeder blackout (no Doppler)
        // for 200 DL CTRL slots -> must emit 1 NotifyOutOfSync() indication (Qout = -5 dB).
        Simulator::Schedule(MilliSeconds(9), [&rig, &makeConstFeederCb]() {
            rig.gnbTxSpecPhy->SetNtnDopplerModel(nullptr);
            rig.gnbTxSpecPhy->SetFeederSnrCallback(makeConstFeederCb(1e-5));
            rig.uePhy->GetUeCphySapProvider()->StartRadioLinkMonitoring();
        });
        for (uint32_t i = 0; i < 200; ++i)
        {
            rig.ScheduleDlCtrlBurst(MilliSeconds(10 + i), 100.0);
        }

        // Phase C (t=220..319 ms): Start in-sync detection and restore feeder SNR to +50 dB
        // for 100 DL CTRL slots -> must emit 1 NotifyInSync() indication (Qin = -3.9 dB).
        Simulator::Schedule(MilliSeconds(215), [&rig, &makeConstFeederCb]() {
            rig.uePhy->GetUeCphySapProvider()->StartInSyncDetection();
            rig.gnbTxSpecPhy->SetFeederSnrCallback(makeConstFeederCb(1e5));
        });
        for (uint32_t i = 0; i < 100; ++i)
        {
            rig.ScheduleDlCtrlBurst(MilliSeconds(220 + i), 100.0);
        }

        Simulator::Stop(MilliSeconds(330));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rig.dlCtrlTraceSinrs.size(),
                              307u,
                              "All 7 diagnostic + 300 RLM DL CTRL bursts must report DlCtrlSinr");
        NS_TEST_ASSERT_MSG_EQ(rig.spectra.size(),
                              307u,
                              "DL CTRL chunk processor must record all 307 spectra");

        const double exp0 = ComputeExpectedCascadedSinr(100.0, 0.0, SCS_HZ, 0.0);
        const double exp1 = ComputeExpectedCascadedSinr(100.0, 0.0, SCS_HZ, 10.0);
        const double exp2 = ComputeExpectedCascadedSinr(100.0, 0.0, SCS_HZ, 2.5);
        const double exp3 = ComputeExpectedCascadedSinr(100.0, 0.0, SCS_HZ, 1e-5);
        const double exp4 = ComputeExpectedCascadedSinr(100.0, 3750.0, SCS_HZ, 0.0);
        const double exp6 = ComputeExpectedCascadedSinr(10.0, 3750.0, SCS_HZ, 5.0);

        NS_TEST_EXPECT_MSG_EQ_TOL(rig.dlCtrlTraceSinrs[0],
                                  exp0,
                                  1e-5,
                                  "DL CTRL regenerative baseline must remain unpenalized (100.0)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.dlCtrlTraceSinrs[1],
            exp1,
            1e-5,
            "DL CTRL RX-side +10 dB feeder must match exact harmonic cascade 100*10/(100+10)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.dlCtrlTraceSinrs[2],
            exp2,
            1e-5,
            "DL CTRL TX-side-only +4 dB feeder fallback must match harmonic cascade");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.dlCtrlTraceSinrs[3],
            exp3,
            1e-9,
            "DL CTRL TX-side -50 dB feeder blackout must plunge SINR to ~1e-5");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.dlCtrlTraceSinrs[4],
            exp4,
            1e-5,
            "DL CTRL RX-side Doppler CFO (3750 Hz / 15 kHz) must apply OFDM ICI penalty");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.dlCtrlTraceSinrs[5],
            exp4,
            1e-5,
            "DL CTRL TX-side Doppler CFO fallback must apply identical OFDM ICI penalty");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.dlCtrlTraceSinrs[6],
            exp6,
            1e-5,
            "DL CTRL combined Doppler ICI + feeder cascade + co-channel interference must match "
            "ApplyNtnSinrPenalties");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.dlCtrlTraceSinrs[6],
            NrIntfNormChanMat::ApplyNtnSinrPenalties(10.0, 3750.0, SCS_HZ, 5.0),
            1e-9,
            "Reference formula must match NrIntfNormChanMat::ApplyNtnSinrPenalties");

        // Verify every RB in the blackout spectrum is cascaded (not just RB 0).
        for (uint32_t rb = 0; rb < NUM_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(rig.spectra[3]->ValuesAt(rb),
                                      exp3,
                                      1e-9,
                                      "Blackout DL CTRL cascade must apply to every RB (rb="
                                          << rb << ")");
        }

        NS_TEST_EXPECT_MSG_EQ(rig.cphyUser.outOfSyncCount,
                              1u,
                              "200 DL CTRL slots during -50 dB feeder blackout must emit 1 "
                              "RLM NotifyOutOfSync indication");
        NS_TEST_EXPECT_MSG_EQ(rig.cphyUser.inSyncCount,
                              1u,
                              "100 DL CTRL slots after feeder recovery to +50 dB must emit 1 "
                              "RLM NotifyInSync indication");
    }

    /**
     * Sub-test 2: Verify exact harmonic feeder-link SNR cascade, RX/TX fallback resolution,
     * residual Doppler OFDM ICI, and co-channel interference on gNB UL SRS
     * (m_interferenceSrs -> UpdateSrsSinrPerceived -> AddSrsSinrReportCallback).
     */
    void VerifyUlSrsFeederCascadeAndDopplerIciExact()
    {
        IsolatedUlSrsRig rig;

        auto nullFeederCb =
            MakeNullCallback<double, Ptr<const MobilityModel>, Ptr<const MobilityModel>>();
        auto makeConstFeederCb = [](double val) {
            return MakeBoundCallback(
                +[](double v, Ptr<const MobilityModel>, Ptr<const MobilityModel>) { return v; },
                val);
        };

        Ptr<NrNtnDopplerModel> doppler = CreateObject<NrNtnDopplerModel>();
        doppler->SetPreCompensationMode(NrNtnDopplerModel::EPHEMERIS_GNSS);
        doppler->SetAttribute("FixedResidualCfoHz", DoubleValue(3750.0));

        // Burst 0 (t=1 ms): Regenerative baseline -> exact 100.0 (+20 dB)
        rig.ScheduleUlSrsBurst(MilliSeconds(1), 100.0);

        // Burst 1 (t=2 ms): RX-side gNB UL feeder SNR callback = 10.0 (+10 dB)
        Simulator::Schedule(MilliSeconds(2) - MicroSeconds(10), [&rig, &makeConstFeederCb]() {
            rig.gnbRxSpecPhy->SetFeederSnrCallback(makeConstFeederCb(10.0));
        });
        rig.ScheduleUlSrsBurst(MilliSeconds(2), 100.0);

        // Burst 2 (t=3 ms): TX-side UE UL feeder fallback = 2.5 (+4 dB), gNB RX cleared
        Simulator::Schedule(MilliSeconds(3) - MicroSeconds(10), [&rig, &nullFeederCb]() {
            rig.gnbRxSpecPhy->SetFeederSnrCallback(nullFeederCb);
            rig.ueTxSpecPhy->SetFixedFeederSnrLinear(2.5);
        });
        rig.ScheduleUlSrsBurst(MilliSeconds(3), 100.0);

        // Burst 3 (t=4 ms): RX-side gNB UL feeder blackout = 1e-5 (-50 dB)
        Simulator::Schedule(MilliSeconds(4) - MicroSeconds(10), [&rig, &makeConstFeederCb]() {
            rig.ueTxSpecPhy->SetFixedFeederSnrLinear(0.0);
            rig.gnbRxSpecPhy->SetFeederSnrCallback(makeConstFeederCb(1e-5));
        });
        rig.ScheduleUlSrsBurst(MilliSeconds(4), 100.0);

        // Burst 4 (t=5 ms): RX-side gNB Doppler CFO = 3750 Hz on 15 kHz SCS (feeder = 0)
        Simulator::Schedule(MilliSeconds(5) - MicroSeconds(10), [&rig, &nullFeederCb, doppler]() {
            rig.gnbRxSpecPhy->SetFeederSnrCallback(nullFeederCb);
            rig.gnbRxSpecPhy->SetNtnDopplerModel(doppler);
        });
        rig.ScheduleUlSrsBurst(MilliSeconds(5), 100.0);

        // Burst 5 (t=6 ms): TX-side UE Doppler CFO fallback = 3750 Hz
        Simulator::Schedule(MilliSeconds(6) - MicroSeconds(10), [&rig, doppler]() {
            rig.gnbRxSpecPhy->SetNtnDopplerModel(nullptr);
            rig.ueTxSpecPhy->SetNtnDopplerModel(doppler);
        });
        rig.ScheduleUlSrsBurst(MilliSeconds(6), 100.0);

        // Burst 6 (t=7 ms): Combined Doppler CFO (3750 Hz) + gNB feeder SNR (5.0) + co-channel
        // neighbor UL interferer (INR = 9.0 -> service SINR = 100 / 10 = 10.0)
        Simulator::Schedule(MilliSeconds(7) - MicroSeconds(10), [&rig, &makeConstFeederCb]() {
            rig.gnbRxSpecPhy->SetFeederSnrCallback(makeConstFeederCb(5.0));
        });
        rig.ScheduleUlSrsBurst(MilliSeconds(7), 100.0, 9.0);

        Simulator::Stop(MilliSeconds(15));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rig.srsCallbackSinrs.size(),
                              7u,
                              "All 7 UL SRS bursts must invoke UpdateSrsSinrPerceived callbacks");
        NS_TEST_ASSERT_MSG_EQ(rig.spectra.size(),
                              7u,
                              "UL SRS chunk processor must record all 7 spectra");

        const double exp0 = ComputeExpectedCascadedSinr(100.0, 0.0, SCS_HZ, 0.0);
        const double exp1 = ComputeExpectedCascadedSinr(100.0, 0.0, SCS_HZ, 10.0);
        const double exp2 = ComputeExpectedCascadedSinr(100.0, 0.0, SCS_HZ, 2.5);
        const double exp3 = ComputeExpectedCascadedSinr(100.0, 0.0, SCS_HZ, 1e-5);
        const double exp4 = ComputeExpectedCascadedSinr(100.0, 3750.0, SCS_HZ, 0.0);
        const double exp6 = ComputeExpectedCascadedSinr(10.0, 3750.0, SCS_HZ, 5.0);

        NS_TEST_EXPECT_MSG_EQ_TOL(rig.srsCallbackSinrs[0],
                                  exp0,
                                  1e-5,
                                  "UL SRS regenerative baseline must remain unpenalized (100.0)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.srsCallbackSinrs[1],
            exp1,
            1e-5,
            "UL SRS RX-side +10 dB feeder must match exact harmonic cascade 100*10/(100+10)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.srsCallbackSinrs[2],
            exp2,
            1e-5,
            "UL SRS TX-side +4 dB feeder fallback must match harmonic cascade");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.srsCallbackSinrs[3],
            exp3,
            1e-9,
            "UL SRS RX-side -50 dB feeder blackout must plunge SINR to ~1e-5");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.srsCallbackSinrs[4],
            exp4,
            1e-5,
            "UL SRS RX-side Doppler CFO (3750 Hz / 15 kHz) must apply OFDM ICI penalty");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.srsCallbackSinrs[5],
            exp4,
            1e-5,
            "UL SRS TX-side Doppler CFO fallback must apply identical OFDM ICI penalty");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rig.srsCallbackSinrs[6],
            exp6,
            1e-5,
            "UL SRS combined Doppler ICI + feeder cascade + co-channel interference must match "
            "ApplyNtnSinrPenalties");

        for (uint32_t rb = 0; rb < NUM_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(rig.spectra[3]->ValuesAt(rb),
                                      exp3,
                                      1e-9,
                                      "Blackout UL SRS cascade must apply to every RB (rb="
                                          << rb << ")");
        }
    }

    /**
     * Sub-test 3: Live standalone NR FDD LEO-600 link (no contrib/aerospace) with feeder SNR
     * attached on gNB DL TX and UL RX. Plunging feeder SNR to -50 dB (blackout) while service
     * link remains overhead must crush DL CTRL SINR and UL SRS SINR to ~ -50 dB and trigger
     * RLF_T310_EXPIRY so the UE leaves CONNECTED_NORMALLY.
     */
    void VerifyStandaloneLiveLinkFeederBlackoutTriggersRlfAndDegradesSrs()
    {
        struct LiveAudit
        {
            Time blackoutStart{MilliSeconds(300)}; ///< Time when feeder blackout begins
            double preDlCtrlDbSum{0.0};            ///< Pre-blackout DL CTRL SINR sum [dB]
            uint32_t preDlCtrlCount{0};            ///< Pre-blackout DL CTRL sample count
            double postDlCtrlDbSum{0.0};           ///< Blackout DL CTRL SINR sum [dB]
            uint32_t postDlCtrlCount{0};           ///< Blackout DL CTRL sample count
            double preSrsDbSum{0.0};               ///< Pre-blackout UL SRS SINR sum [dB]
            uint32_t preSrsCount{0};               ///< Pre-blackout UL SRS sample count
            double postSrsDbSum{0.0};              ///< Blackout UL SRS SINR sum [dB]
            uint32_t postSrsCount{0};              ///< Blackout UL SRS sample count
            uint32_t outOfSyncCount{0};            ///< RRC PhySyncDetection out-of-sync count
            uint32_t rlfCount{0};                  ///< RRC RadioLinkFailure trace count
            uint32_t t310ExpiryCount{0};           ///< RLF count with cause T310_EXPIRY
            Time rlfTime{Seconds(0)};              ///< Time of first RLF
        };

        LiveAudit audit;
        audit.blackoutStart = MilliSeconds(350);
        SimDestroyGuard simGuard;

        auto s = BuildFddNtnLink(600000.0, false, false, false, false);
        Ptr<NrGnbNetDevice> gnbDev = DynamicCast<NrGnbNetDevice>(s.gnbDevs.Get(0));
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(s.ueDevs.Get(0));
        DynamicCast<NrMacSchedulerNs3>(gnbDev->GetScheduler(1))
            ->SetAttribute("EnableSrsInUlSlots", BooleanValue(true));

        // Configure fast deterministic RLM/RLF thresholds directly on the installed UE RRC/PHY
        // (BuildFddNtnLink resets Config defaults and sets T310=5 s). Standard Qout=-5 dB,
        // Qin=-3.9 dB, 200 sf Qout eval, N310=2, T310=300 ms, RlcMaxRetxTriggersRlf=false.
        ueDev->GetRrc()->SetAttribute("N310", UintegerValue(2));
        ueDev->GetRrc()->SetAttribute("N311", UintegerValue(1));
        ueDev->GetRrc()->SetAttribute("T310", TimeValue(MilliSeconds(300)));
        ueDev->GetRrc()->SetAttribute("RlcMaxRetxTriggersRlf", BooleanValue(false));
        ueDev->GetPhy(0)->SetAttribute("EnableRlfDetection", BooleanValue(true));

        UintegerValue n310Val;
        TimeValue t310Val;
        ueDev->GetRrc()->GetAttribute("N310", n310Val);
        ueDev->GetRrc()->GetAttribute("T310", t310Val);
        NS_TEST_ASSERT_MSG_EQ(n310Val.Get(), 2u, "Standalone live test must use N310=2");
        NS_TEST_ASSERT_MSG_EQ(t310Val.Get(),
                              MilliSeconds(300),
                              "Standalone live test must use T310=300 ms");

        // Attach clear-sky (+50 dB) feeder SNR on gNB DL TX and gNB UL RX (matching
        // NrNtnTransparentRelay attachment points).
        gnbDev->GetPhy(0)->GetSpectrumPhy()->SetFixedFeederSnrLinear(1e5);
        gnbDev->GetPhy(1)->GetSpectrumPhy()->SetFixedFeederSnrLinear(1e5);

        // Plunge transparent feeder link into -50 dB blackout at t = 300 ms while service link
        // remains directly overhead.
        Simulator::Schedule(audit.blackoutStart, [gnbDev]() {
            gnbDev->GetPhy(0)->GetSpectrumPhy()->SetFixedFeederSnrLinear(1e-5);
            gnbDev->GetPhy(1)->GetSpectrumPhy()->SetFixedFeederSnrLinear(1e-5);
        });

        ueDev->GetPhy(0)->TraceConnectWithoutContext(
            "DlCtrlSinr",
            MakeBoundCallback(
                +[](LiveAudit* a, uint16_t, uint16_t, double avgSinrLinear, uint16_t) {
                    if (avgSinrLinear <= 0.0)
                    {
                        return;
                    }
                    const Time now = Simulator::Now();
                    const double sinrDb = 10.0 * std::log10(avgSinrLinear);
                    if (now >= MilliSeconds(160) && now < a->blackoutStart - MilliSeconds(10))
                    {
                        a->preDlCtrlDbSum += sinrDb;
                        ++a->preDlCtrlCount;
                    }
                    else if (now >= a->blackoutStart + MilliSeconds(20) && a->rlfCount == 0)
                    {
                        a->postDlCtrlDbSum += sinrDb;
                        ++a->postDlCtrlCount;
                    }
                },
                &audit));

        gnbDev->GetPhy(1)->GetSpectrumPhy()->AddSrsSinrReportCallback(MakeBoundCallback(
            +[](LiveAudit* a, uint16_t, uint16_t, double avgSinrLinear) {
                if (avgSinrLinear <= 0.0)
                {
                    return;
                }
                const Time now = Simulator::Now();
                const double sinrDb = 10.0 * std::log10(avgSinrLinear);
                if (now >= MilliSeconds(160) && now < a->blackoutStart - MilliSeconds(10))
                {
                    a->preSrsDbSum += sinrDb;
                    ++a->preSrsCount;
                }
                else if (now >= a->blackoutStart + MilliSeconds(20) && a->rlfCount == 0)
                {
                    a->postSrsDbSum += sinrDb;
                    ++a->postSrsCount;
                }
            },
            &audit));

        ueDev->GetRrc()->TraceConnectWithoutContext(
            "PhySyncDetection",
            MakeBoundCallback(
                +[](LiveAudit* a,
                    uint64_t,
                    uint16_t,
                    uint16_t,
                    std::string type,
                    uint8_t) {
                    if (type == "Notify out of sync")
                    {
                        ++a->outOfSyncCount;
                    }
                },
                &audit));

        ueDev->GetRrc()->TraceConnectWithoutContext(
            "RadioLinkFailure",
            MakeBoundCallback(
                +[](LiveAudit* a, uint64_t, uint16_t, uint16_t) {
                    if (a->rlfCount == 0)
                    {
                        a->rlfTime = Simulator::Now();
                    }
                    ++a->rlfCount;
                },
                &audit));

        ueDev->GetRrc()->TraceConnectWithoutContext(
            "RadioLinkFailureCause",
            MakeBoundCallback(
                +[](LiveAudit* a,
                    uint64_t,
                    uint16_t,
                    uint16_t,
                    uint16_t,
                    std::string causeStr,
                    int64_t,
                    int64_t) {
                    if (causeStr == "T310_EXPIRY")
                    {
                        ++a->t310ExpiryCount;
                    }
                },
                &audit));

        const uint16_t dlPort = 7150;
        const uint16_t ulPort = 7151;
        PacketSinkHelper dlSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), dlPort));
        PacketSinkHelper ulSinkHelper("ns3::UdpSocketFactory",
                                      InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        auto dlSinkApps = dlSinkHelper.Install(s.ueNodes.Get(0));
        auto ulSinkApps = ulSinkHelper.Install(s.remoteHost);
        dlSinkApps.Start(Seconds(0.05));
        dlSinkApps.Stop(Seconds(1.50));
        ulSinkApps.Start(Seconds(0.05));
        ulSinkApps.Stop(Seconds(1.50));

        UdpClientHelper dlClient(s.ueIpIface.GetAddress(0), dlPort);
        dlClient.SetAttribute("MaxPackets", UintegerValue(2000));
        dlClient.SetAttribute("Interval", TimeValue(MilliSeconds(1)));
        dlClient.SetAttribute("PacketSize", UintegerValue(200));
        auto dlClientApps = dlClient.Install(s.remoteHost);
        dlClientApps.Start(Seconds(0.15));
        dlClientApps.Stop(Seconds(1.45));

        UdpClientHelper ulClient(s.remoteHostAddr, ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(400));
        ulClient.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
        ulClient.SetAttribute("PacketSize", UintegerValue(120));
        auto ulClientApps = ulClient.Install(s.ueNodes.Get(0));
        ulClientApps.Start(Seconds(0.15));
        ulClientApps.Stop(Seconds(1.45));

        Simulator::Stop(Seconds(1.50));
        Simulator::Run();

        const double preDlCtrlDb =
            (audit.preDlCtrlCount > 0) ? (audit.preDlCtrlDbSum / audit.preDlCtrlCount) : -999.0;
        const double postDlCtrlDb =
            (audit.postDlCtrlCount > 0) ? (audit.postDlCtrlDbSum / audit.postDlCtrlCount) : 999.0;
        const double preSrsDb =
            (audit.preSrsCount > 0) ? (audit.preSrsDbSum / audit.preSrsCount) : -999.0;
        const double postSrsDb =
            (audit.postSrsCount > 0) ? (audit.postSrsDbSum / audit.postSrsCount) : 999.0;

        NS_TEST_ASSERT_MSG_GT(audit.preDlCtrlCount,
                              10u,
                              "Pre-blackout window must collect DL CTRL SINR samples");
        NS_TEST_ASSERT_MSG_GT(audit.postDlCtrlCount,
                              400u,
                              "Blackout window must collect >400 DL CTRL SINR samples for N310=2");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(
            audit.preSrsCount,
            2u,
            "Pre-blackout window must collect at least 2 gNB UL SRS SINR reports");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(
            audit.postSrsCount,
            5u,
            "Blackout window must collect at least 5 gNB UL SRS SINR reports");

        NS_TEST_EXPECT_MSG_GT(preDlCtrlDb,
                              10.0,
                              "Pre-blackout DL CTRL SINR must be high (> +10 dB, got="
                                  << preDlCtrlDb << " dB)");
        NS_TEST_EXPECT_MSG_LT(postDlCtrlDb,
                              -45.0,
                              "Blackout DL CTRL SINR must plunge to ~ -50 dB (<< Qout=-5 dB; got="
                                  << postDlCtrlDb << " dB)");
        NS_TEST_EXPECT_MSG_GT(preSrsDb,
                              10.0,
                              "Pre-blackout gNB UL SRS SINR must be high (> +10 dB, got="
                                  << preSrsDb << " dB)");
        NS_TEST_EXPECT_MSG_LT(postSrsDb,
                              -45.0,
                              "Blackout gNB UL SRS SINR must plunge to ~ -50 dB (got="
                                  << postSrsDb << " dB)");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.outOfSyncCount,
            2u,
            "Feeder blackout must trigger at least N310=2 PHY out-of-sync indications");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(audit.rlfCount,
                                    1u,
                                    "Feeder blackout must trigger RadioLinkFailure via T310");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            audit.t310ExpiryCount,
            1u,
            "Feeder blackout RadioLinkFailure cause must be T310_EXPIRY");
        NS_TEST_EXPECT_MSG_NE(ueDev->GetRrc()->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "UE must not remain wedged in CONNECTED_NORMALLY after feeder "
                              "blackout RLF");
    }

    void DoRun() override
    {
        VerifyDlCtrlFeederCascadeAndDopplerIciExact();
        VerifyUlSrsFeederCascadeAndDopplerIciExact();
        VerifyStandaloneLiveLinkFeederBlackoutTriggersRlfAndDegradesSrs();
    }
};

// -----------------------------------------------------------------------------
// Case 15 & 16: Per-HARQ-process 1-bit toggling NDI missed-initial-TX recovery
//               and NrHarqPhy lifecycle flush (3GPP TS 38.321 Sec. 5.3.2.2,
//               5.4.2.2, and 5.12)
// -----------------------------------------------------------------------------

/**
 * @ingroup tests
 * @brief Calibrated deterministic SINR operating points for NrEesmIrT1 HARQ NDI tests.
 */
struct HarqNdiSinrPoints
{
    double fail1Pass2Db{0.0}; ///< 1-TX TBLER == 1.0 and 2-TX IR combined TBLER == 0.0
    double fail2Pass3Db{0.0}; ///< 1-TX & 2-TX TBLER == 1.0 and 3-TX IR combined TBLER == 0.0
    double highDb{0.0};       ///< 1-TX TBLER == 0.0
    double deepFadeDb{0.0};   ///< 1-TX..4-TX combined TBLER == 1.0
    bool ok{false};           ///< True when calibration found all operating points
};

/**
 * @brief Evaluate NrEesmIrT1 TBLER after combining a sequence of prior failed SINR levels.
 *
 * @param em Concrete NrErrorModel instance.
 * @param sm Spectrum model matching rbBitmap.
 * @param rbBitmap Active RB indices.
 * @param tbSize Transport block size in bytes.
 * @param mcs MCS index.
 * @param priorSinrsDb Sequence of prior failed SINR levels in dB.
 * @param currSinrDb Current reception SINR in dB.
 * @return Resulting TBLER in [0, 1].
 */
double
EvalHarqNdiTbler(const Ptr<NrErrorModel>& em,
                 const Ptr<const SpectrumModel>& sm,
                 const std::vector<int>& rbBitmap,
                 uint32_t tbSize,
                 uint8_t mcs,
                 const std::vector<double>& priorSinrsDb,
                 double currSinrDb)
{
    NrErrorModel::NrErrorModelHistory hist;
    for (double sDb : priorSinrsDb)
    {
        SpectrumValue sinr(sm);
        sinr += std::pow(10.0, sDb / 10.0);
        hist.push_back(em->GetTbDecodificationStats(sinr, rbBitmap, tbSize, mcs, hist));
    }
    SpectrumValue currSinr(sm);
    currSinr += std::pow(10.0, currSinrDb / 10.0);
    return em->GetTbDecodificationStats(currSinr, rbBitmap, tbSize, mcs, hist)->m_tbler;
}

/**
 * @brief Calibrate deterministic 1-TX fail / 2-TX combine / high / deep-fade SINR operating
 *        points on NrEesmIrT1 for a scheduler-produced (numRbs, tbSize, mcs) tuple.
 *
 * @param sm Spectrum model of the under-test PHY.
 * @param numRbs Number of active RBs.
 * @param tbSize Transport block size in bytes.
 * @param mcs MCS index.
 * @return Calibrated SINR operating points.
 */
HarqNdiSinrPoints
CalibrateHarqNdiSinrPoints(const Ptr<const SpectrumModel>& sm,
                           uint32_t numRbs,
                           uint32_t tbSize,
                           uint8_t mcs)
{
    HarqNdiSinrPoints pts{};
    Ptr<NrErrorModel> em = CreateObject<NrEesmIrT1>();
    std::vector<int> rbBitmap;
    rbBitmap.reserve(numRbs);
    for (uint32_t rb = 0; rb < numRbs; ++rb)
    {
        rbBitmap.push_back(static_cast<int>(rb));
    }

    pts.highDb = 30.0;
    pts.deepFadeDb = -20.0;

    bool found12 = false;
    bool found23 = false;
    for (double sinrDb = -5.0; sinrDb <= 25.0; sinrDb += 0.25)
    {
        const double t1 = EvalHarqNdiTbler(em, sm, rbBitmap, tbSize, mcs, {}, sinrDb);
        const double t2 = EvalHarqNdiTbler(em, sm, rbBitmap, tbSize, mcs, {sinrDb}, sinrDb);
        const double t3 =
            EvalHarqNdiTbler(em, sm, rbBitmap, tbSize, mcs, {sinrDb, sinrDb}, sinrDb);
        if (!found12 && t1 == 1.0 && t2 == 0.0)
        {
            pts.fail1Pass2Db = sinrDb;
            found12 = true;
        }
        if (!found23 && t1 == 1.0 && t2 == 1.0 && t3 == 0.0)
        {
            pts.fail2Pass3Db = sinrDb;
            found23 = true;
        }
        if (found12 && found23)
        {
            break;
        }
    }
    if (found12 && found23)
    {
        const double tHigh = EvalHarqNdiTbler(em, sm, rbBitmap, tbSize, mcs, {}, pts.highDb);
        const double tDeep = EvalHarqNdiTbler(
            em,
            sm,
            rbBitmap,
            tbSize,
            mcs,
            {pts.deepFadeDb, pts.deepFadeDb, pts.deepFadeDb},
            pts.deepFadeDb);
        pts.ok = (tHigh == 0.0 && tDeep == 1.0);
    }
    return pts;
}

/**
 * @brief Attach a UE with bidirectional LCIDs 0..3 to a scheduler instance.
 *
 * @param sched Target scheduler.
 * @param rnti UE RNTI.
 */
void
HarqNdiAttachSchedUe(const Ptr<NrMacSchedulerNs3>& sched, uint16_t rnti)
{
    NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
    ueCfg.m_rnti = rnti;
    ueCfg.m_beamId = BeamId(0, 120.0);
    sched->DoCschedUeConfigReq(ueCfg);

    NrMacCschedSapProvider::CschedLcConfigReqParameters lcCfg{};
    lcCfg.m_rnti = rnti;
    lcCfg.m_reconfigureFlag = false;
    nr::LogicalChannelConfigListElement_s lc{};
    lc.m_direction = nr::LogicalChannelConfigListElement_s::Direction_e::DIR_BOTH;
    lc.m_qosBearerType = nr::LogicalChannelConfigListElement_s::QosBearerType_e::QBT_NON_GBR;
    lc.m_fiveQi = 9;
    for (uint8_t i = 0; i < 4; ++i)
    {
        lc.m_logicalChannelGroup = i;
        lc.m_logicalChannelIdentity = i;
        lcCfg.m_logicalChannelConfigList.emplace_back(lc);
    }
    sched->DoCschedLcConfigReq(lcCfg);
}

/**
 * @brief Create a real NrMacSchedulerTdmaRR configured for deterministic HARQ NDI tests.
 *
 * @param schedUser SCHED SAP user mock.
 * @param cschedUser CSCHED SAP user mock.
 * @param numRbs Bandwidth in RBGs (NumRbPerRbg == 1).
 * @param maxHarqReTx Maximum HARQ retransmissions when feedback is enabled.
 * @param disableDlFb Value of DisableDlHarqFeedback.
 * @param disableUlFb Value of DisableUlHarqFeedback.
 * @param blindRetxCount Value of BlindHarqRetxCount.
 * @param rntis UE RNTIs to register.
 * @return Configured scheduler instance.
 */
Ptr<NrMacSchedulerTdmaRR>
CreateHarqNdiScheduler(PartialHarqTestSchedSapUser* schedUser,
                       HdFddTestCschedSapUser* cschedUser,
                       uint16_t numRbs,
                       uint8_t maxHarqReTx,
                       bool disableDlFb,
                       bool disableUlFb,
                       uint8_t blindRetxCount,
                       const std::vector<uint16_t>& rntis)
{
    auto sched = CreateObject<NrMacSchedulerTdmaRR>();
    sched->SetAttribute("FixedMcsDl", BooleanValue(true));
    sched->SetAttribute("StartingMcsDl", UintegerValue(14));
    sched->SetAttribute("FixedMcsUl", BooleanValue(true));
    sched->SetAttribute("StartingMcsUl", UintegerValue(14));
    sched->SetAttribute("EnableHarqReTx", BooleanValue(true));
    sched->SetAttribute("MaxHarqReTx", UintegerValue(maxHarqReTx));
    sched->SetAttribute("HarqTimeoutSlots", UintegerValue(200));
    sched->SetAttribute("DisableDlHarqFeedback", BooleanValue(disableDlFb));
    sched->SetAttribute("DisableUlHarqFeedback", BooleanValue(disableUlFb));
    sched->SetAttribute("BlindHarqRetxCount", UintegerValue(blindRetxCount));
    sched->SetAttribute("EnableSrsInUlSlots", BooleanValue(false));
    sched->SetAttribute("EnableSrsInFSlots", BooleanValue(false));

    Ptr<NrAmc> dlAmc = CreateObject<NrAmc>();
    dlAmc->SetAttribute("ErrorModelType", TypeIdValue(NrEesmIrT1::GetTypeId()));
    Ptr<NrAmc> ulAmc = CreateObject<NrAmc>();
    ulAmc->SetAttribute("ErrorModelType", TypeIdValue(NrEesmIrT1::GetTypeId()));
    sched->InstallDlAmc(dlAmc);
    sched->InstallUlAmc(ulAmc);
    sched->SetDlCtrlSyms(1);
    sched->SetUlCtrlSyms(1);
    sched->SetMacSchedSapUser(schedUser);
    sched->SetMacCschedSapUser(cschedUser);

    NrMacCschedSapProvider::CschedCellConfigReqParameters cellCfg{};
    cellCfg.m_dlBandwidth = numRbs;
    cellCfg.m_ulBandwidth = numRbs;
    sched->DoCschedCellConfigReq(cellCfg);

    for (uint16_t rnti : rntis)
    {
        HarqNdiAttachSchedUe(sched, rnti);
    }
    return sched;
}

/**
 * @brief Find the first DATA DCI for a given direction and RNTI in a SlotAllocInfo.
 *
 * @param alloc Slot allocation returned by the scheduler.
 * @param isDl True for DL DATA, false for UL DATA.
 * @param rnti Target UE RNTI.
 * @return Matching DCI pointer, or nullptr if absent.
 */
std::shared_ptr<DciInfoElementTdma>
FindHarqNdiDataDci(const SlotAllocInfo& alloc, bool isDl, uint16_t rnti)
{
    const auto fmt = isDl ? DciInfoElementTdma::DL : DciInfoElementTdma::UL;
    for (const auto& varTti : alloc.m_varTtiAllocInfo)
    {
        if (varTti.m_dci && varTti.m_dci->m_format == fmt &&
            varTti.m_dci->m_type == DciInfoElementTdma::DATA && varTti.m_dci->m_rnti == rnti)
        {
            return varTti.m_dci;
        }
    }
    return nullptr;
}

/**
 * @ingroup tests
 * @brief Minimal no-op NrGnbPhySapUser stub for deterministic gNB PHY/SpectrumPhy HARQ tests.
 */
class HarqNdiGnbPhySapUser : public NrGnbPhySapUser
{
  public:
    /**
     * Construct a stub with the given RBG width in RBs.
     *
     * @param numRbs Number of RBs in the cell (for CTRL DCI bitmask sizing).
     */
    explicit HarqNdiGnbPhySapUser(uint32_t numRbs)
        : m_numRbs(numRbs)
    {
    }

    void ReceivePhyPdu(Ptr<Packet>) override
    {
    }

    void ReceiveControlMessage(Ptr<NrControlMessage>) override
    {
    }

    void SetCurrentSfn(const SfnSf&) override
    {
    }

    void SlotDlIndication(const SfnSf&, LteNrTddSlotType) override
    {
    }

    void SlotUlIndication(const SfnSf&, LteNrTddSlotType) override
    {
    }

    void UlCqiReport(NrMacSchedSapProvider::SchedUlCqiInfoReqParameters) override
    {
    }

    void ReceiveRachPreamble(uint32_t) override
    {
    }

    void UlHarqFeedback(UlHarqInfo) override
    {
    }

    void BeamChangeReport(BeamId, uint8_t) override
    {
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return 1;
    }

    std::shared_ptr<DciInfoElementTdma> GetDlCtrlDci() const override
    {
        return std::make_shared<DciInfoElementTdma>(0,
                                                    1,
                                                    DciInfoElementTdma::DL,
                                                    DciInfoElementTdma::CTRL,
                                                    std::vector<bool>(m_numRbs, true));
    }

    std::shared_ptr<DciInfoElementTdma> GetUlCtrlDci() const override
    {
        return std::make_shared<DciInfoElementTdma>(13,
                                                    1,
                                                    DciInfoElementTdma::UL,
                                                    DciInfoElementTdma::CTRL,
                                                    std::vector<bool>(m_numRbs, true));
    }

    uint8_t GetDlCtrlSymbols() const override
    {
        return 1;
    }

  private:
    uint32_t m_numRbs{25}; ///< Cell RB count for CTRL DCI bitmask
};

/**
 * @ingroup tests
 * @brief RAII rig wiring a real NrMacSchedulerTdmaRR to a real paired FDD NrUePhy and
 *        NrSpectrumPhy for deterministic DL HARQ NDI toggle and HD-FDD suppression tests.
 */
struct HarqNdiDlSchedulerPhyRig
{
    static constexpr uint16_t CELL_ID = 1; ///< Serving cell ID
    static constexpr uint16_t UE_RNTI = 5; ///< Connected UE RNTI
    static constexpr uint64_t UE_IMSI = 1; ///< UE IMSI
    static constexpr uint8_t LCID = 3;     ///< Logical channel ID for DL data

    UeHdFddTestPhySapUser dlPhySapUser;                     ///< DL UE PHY SAP user stub
    UeHdFddTestPhySapUser ulPhySapUser;                     ///< UL UE PHY SAP user stub
    UeHdFddTestCphySapUser dlCphySapUser;                   ///< DL UE CPHY SAP user stub
    UeHdFddTestCphySapUser ulCphySapUser;                   ///< UL UE CPHY SAP user stub
    HdFddTestCschedSapUser cschedSapUser;                   ///< Scheduler CSCHED SAP user stub
    std::unique_ptr<PartialHarqTestSchedSapUser> schedUser; ///< Scheduler SCHED SAP user stub
    SlotAllocInfo lastAlloc{SfnSf(0, 0, 0, 0)};             ///< Latest DL scheduler allocation

    uint32_t deliveredPackets{0};            ///< Count of packets delivered via RxDataEndOk
    std::vector<DlHarqInfo> dlHarqFeedbacks; ///< Recorded DL HARQ feedbacks
    uint32_t nextSlotIdx{0};                 ///< Current UE PHY slot index
    uint32_t nextSchedSlotIdx{1};            ///< Next scheduler trigger slot index

    Ptr<Node> node;                        ///< UE host node
    Ptr<NrUeNetDevice> ueDev;              ///< UE net device
    Ptr<BandwidthPartUe> bwpDl;            ///< BWP 0 (DL)
    Ptr<BandwidthPartUe> bwpUl;            ///< BWP 1 (UL)
    Ptr<MultiModelSpectrumChannel> dlChan; ///< DL channel
    Ptr<MultiModelSpectrumChannel> ulChan; ///< UL channel
    Ptr<NrUePhy> dlPhy;                    ///< Under-test DL NrUePhy
    Ptr<NrUePhy> ulPhy;                    ///< Paired UL NrUePhy (for HD-FDD state)
    Ptr<NrSpectrumPhy> dlSpecPhy;          ///< Under-test DL NrSpectrumPhy
    Ptr<NrSpectrumPhy> ulSpecPhy;          ///< Paired UL NrSpectrumPhy
    Ptr<BlindHarqSpyErrorModel> spyEm;     ///< Spy error model wrapping NrEesmIrT1
    Ptr<NrMacSchedulerTdmaRR> sched;       ///< Real DL scheduler

    /**
     * Construct the real DL scheduler-to-PHY test rig.
     *
     * @param numHarq Number of HARQ processes in the scheduler.
     * @param maxHarqReTx Maximum HARQ retransmissions.
     * @param disableDlFb DisableDlHarqFeedback attribute value.
     * @param blindRetxCount BlindHarqRetxCount attribute value.
     * @param hdFddEnable Enable UE-side Half-Duplex FDD enforcement.
     * @param switchGuard UE-side HD-FDD switching guard duration.
     */
    HarqNdiDlSchedulerPhyRig(uint8_t numHarq,
                             uint8_t maxHarqReTx,
                             bool disableDlFb,
                             uint8_t blindRetxCount,
                             bool hdFddEnable = false,
                             Time switchGuard = MicroSeconds(10))
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        node = CreateObject<Node>();
        ueDev = CreateObject<NrUeNetDevice>();
        ueDev->SetNode(node);
        ueDev->SetImsi(UE_IMSI);
        ueDev->SetAttribute("NrUeRrc", PointerValue(CreateObject<NrUeRrc>()));
        ueDev->SetAttribute("NrEpcUeNas", PointerValue(CreateObject<NrEpcUeNas>()));
        ueDev->SetAttribute("NrUeComponentCarrierManager",
                            PointerValue(CreateObject<BwpManagerUe>()));

        dlChan = CreateObject<MultiModelSpectrumChannel>();
        ulChan = CreateObject<MultiModelSpectrumChannel>();
        dlSpecPhy = CreateObject<NrSpectrumPhy>();
        ulSpecPhy = CreateObject<NrSpectrumPhy>();
        dlPhy = CreateObject<NrUePhy>();
        ulPhy = CreateObject<NrUePhy>();

        auto configurePhy = [&](Ptr<NrUePhy> phy,
                                Ptr<NrSpectrumPhy> specPhy,
                                Ptr<MultiModelSpectrumChannel> chan,
                                UeHdFddTestPhySapUser* phyUser,
                                UeHdFddTestCphySapUser* cphyUser,
                                uint8_t bwpId,
                                double freqHz,
                                const std::string& pattern) {
            specPhy->SetIsGnb(false);
            specPhy->InstallPhy(phy);
            specPhy->SetDevice(ueDev);
            specPhy->SetChannel(chan);
            specPhy->SetDataErrorModelEnabled(true);
            specPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
            specPhy->AssignStreams(1);

            phy->InstallSpectrumPhy(specPhy);
            phy->SetDevice(ueDev);
            phy->SetBwpId(bwpId);
            phy->InstallCentralFrequency(freqHz);
            phy->SetNumerology(0);
            phy->GetUeCphySapProvider()->SetDlBandwidth(50);
            phy->SetNumRbPerRbg(1);
            phy->SetTxPower(23.0);
            phy->SetPattern(pattern);
            phy->SetDlCtrlSyms(1);
            phy->SetUlCtrlSyms(1);
            phy->SetDlAmc(CreateObject<NrAmc>());
            phy->SetCam(CreateObject<NrAlwaysOnAccessManager>());
            phy->SetPhySapUser(phyUser);
            phy->SetUeCphySapUser(cphyUser);
            phy->RegisterToGnb(CELL_ID);
            phy->GetUeCphySapProvider()->SetRnti(UE_RNTI);
            phy->SetHalfDuplexFdd(hdFddEnable);
            phy->SetHdFddSwitchGuard(switchGuard);
        };

        configurePhy(dlPhy,
                     dlSpecPhy,
                     dlChan,
                     &dlPhySapUser,
                     &dlCphySapUser,
                     0,
                     2.0e9,
                     "DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|");
        configurePhy(ulPhy,
                     ulSpecPhy,
                     ulChan,
                     &ulPhySapUser,
                     &ulCphySapUser,
                     1,
                     1.9e9,
                     "UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|");

        bwpDl = CreateObject<BandwidthPartUe>();
        bwpDl->SetPhy(dlPhy);
        bwpDl->SetMac(CreateObject<NrUeMac>());
        bwpUl = CreateObject<BandwidthPartUe>();
        bwpUl->SetPhy(ulPhy);
        bwpUl->SetMac(CreateObject<NrUeMac>());
        ueDev->SetCcMap({{0, bwpDl}, {1, bwpUl}});

        spyEm = CreateObject<BlindHarqSpyErrorModel>(CreateObject<NrEesmIrT1>());
        dlSpecPhy->SetErrorModel(spyEm);

        auto noisePsd = Create<SpectrumValue>(dlPhy->GetSpectrumModel());
        *noisePsd = 1.0;
        dlSpecPhy->SetNoisePowerSpectralDensity(noisePsd);

        Ptr<NrChunkProcessor> dataSinrProc = Create<NrChunkProcessor>();
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, dlSpecPhy));
        dlSpecPhy->AddDataSinrChunkProcessor(dataSinrProc);

        dlSpecPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](HarqNdiDlSchedulerPhyRig* rig, const Ptr<Packet>&) { ++rig->deliveredPackets; },
            this));
        dlSpecPhy->SetPhyDlHarqFeedbackCallback(MakeBoundCallback(
            +[](HarqNdiDlSchedulerPhyRig* rig, const DlHarqInfo& info) {
                rig->dlHarqFeedbacks.push_back(info);
            },
            this));

        schedUser = std::make_unique<PartialHarqTestSchedSapUser>(
            0,
            numHarq,
            [this](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastAlloc = p.m_slotAllocInfo;
            });
        sched = CreateHarqNdiScheduler(schedUser.get(),
                                       &cschedSapUser,
                                       static_cast<uint16_t>(dlPhy->GetRbNum()),
                                       maxHarqReTx,
                                       disableDlFb,
                                       false,
                                       blindRetxCount,
                                       {UE_RNTI});

        // Start DL UE PHY slot event loop and pause 10 us inside slot 0 DL CTRL.
        dlPhy->ScheduleStartEventLoop(node->GetId(), 0, 0, 0);
        Simulator::Stop(MicroSeconds(10));
        Simulator::Run();
    }

    /**
     * RAII destructor: detaches callbacks/SAPs, disposes objects, and calls Simulator::Destroy()
     * before stack members unwind.
     */
    ~HarqNdiDlSchedulerPhyRig()
    {
        if (sched)
        {
            sched->SetMacSchedSapUser(nullptr);
            sched->SetMacCschedSapUser(nullptr);
            sched->Dispose();
            sched = nullptr;
        }
        if (dlSpecPhy)
        {
            dlSpecPhy->SetErrorModel(nullptr);
            dlSpecPhy->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
            dlSpecPhy->SetPhyDlHarqFeedbackCallback(NrSpectrumPhy::NrPhyDlHarqFeedbackCallback());
            dlSpecPhy->SetDevice(nullptr);
            dlSpecPhy->Dispose();
            dlSpecPhy = nullptr;
        }
        if (ulSpecPhy)
        {
            ulSpecPhy->SetDevice(nullptr);
            ulSpecPhy->Dispose();
            ulSpecPhy = nullptr;
        }
        if (dlPhy)
        {
            dlPhy->SetPhySapUser(nullptr);
            dlPhy->SetUeCphySapUser(nullptr);
            dlPhy->SetDevice(nullptr);
            dlPhy->Dispose();
            dlPhy = nullptr;
        }
        if (ulPhy)
        {
            ulPhy->SetPhySapUser(nullptr);
            ulPhy->SetUeCphySapUser(nullptr);
            ulPhy->SetDevice(nullptr);
            ulPhy->Dispose();
            ulPhy = nullptr;
        }
        if (ueDev)
        {
            ueDev->Dispose();
            ueDev = nullptr;
        }
        spyEm = nullptr;
        bwpDl = nullptr;
        bwpUl = nullptr;
        dlChan = nullptr;
        ulChan = nullptr;
        node = nullptr;
        Simulator::Destroy();
    }

    HarqNdiDlSchedulerPhyRig(const HarqNdiDlSchedulerPhyRig&) = delete;
    HarqNdiDlSchedulerPhyRig& operator=(const HarqNdiDlSchedulerPhyRig&) = delete;

    /**
     * Trigger one DL slot in the real scheduler with optional feedback and RLC buffer bytes.
     *
     * @param feedbacks DL HARQ feedbacks to feed before scheduling.
     * @param bufBytes Pending DL RLC TX queue bytes (0 to skip buffer update).
     * @return Scheduled DL DATA DCI for UE_RNTI, or nullptr if none scheduled.
     */
    std::shared_ptr<DciInfoElementTdma> ScheduleDlSlot(const std::vector<DlHarqInfo>& feedbacks,
                                                       uint32_t bufBytes)
    {
        if (bufBytes > 0)
        {
            NrMacSchedSapProvider::SchedDlRlcBufferReqParameters buf{};
            buf.m_rnti = UE_RNTI;
            buf.m_logicalChannelIdentity = LCID;
            buf.m_rlcTransmissionQueueSize = bufBytes;
            sched->GetMacSchedSapProvider()->SchedDlRlcBufferReq(buf);
        }

        const uint32_t s = nextSchedSlotIdx++;
        SfnSf sfn(s / 10, static_cast<uint8_t>(s % 10), 0, 0);
        lastAlloc = SlotAllocInfo(sfn);
        NrMacSchedSapProvider::SchedDlTriggerReqParameters trig{};
        trig.m_snfSf = sfn;
        trig.m_dlHarqInfoList = feedbacks;
        trig.m_slotType = LteNrTddSlotType::DL;
        sched->GetMacSchedSapProvider()->SchedDlTriggerReq(trig);
        return FindHarqNdiDataDci(lastAlloc, true, UE_RNTI);
    }

    /**
     * Execute one UE DL slot delivering optional DL_DCI and PDSCH burst through NrUePhy and
     * NrSpectrumPhy.
     *
     * @param dci Scheduler-generated DL DATA DCI.
     * @param deliverDci If true, deliver NrDlDciMessage to NrUePhy::PhyCtrlMessagesReceived().
     * @param deliverBurst If true, deliver PDSCH RF burst to NrSpectrumPhy::StartRx().
     * @param sinrDb Per-RB SINR in dB for the PDSCH burst.
     * @param customPkt Optional packet to place inside the burst (defaults to fresh 100 B packet).
     * @param hdFddUlConflictOnPdsch If true, record HD-FDD UL TX on symbols 3..12 (no DL CTRL
     *        conflict on symbol 0, but suppresses NrUePhy::DlData() before AddExpectedTb()).
     */
    void StepDlSlot(const std::shared_ptr<DciInfoElementTdma>& dci,
                    bool deliverDci,
                    bool deliverBurst,
                    double sinrDb,
                    Ptr<Packet> customPkt = nullptr,
                    bool hdFddUlConflictOnPdsch = false)
    {
        const uint32_t slotIdx = nextSlotIdx++;
        const Time tSlot = MilliSeconds(slotIdx);
        const Time symPeriod = dlPhy->GetSymbolPeriod();

        if (hdFddUlConflictOnPdsch)
        {
            ulPhy->RecordHdFddUlTx(tSlot + symPeriod * 3, tSlot + symPeriod * 12);
        }

        if (deliverDci && dci)
        {
            Ptr<NrDlDciMessage> dciMsg = Create<NrDlDciMessage>(dci);
            dciMsg->SetKDelay(0);
            dciMsg->SetK1Delay(2);
            Simulator::Schedule(tSlot + MicroSeconds(20) - Simulator::Now(),
                                &NrUePhy::PhyCtrlMessagesReceived,
                                dlPhy,
                                dciMsg);
        }

        if (deliverBurst && dci)
        {
            Ptr<Packet> pkt = customPkt ? customPkt : Create<Packet>(100);
            NrRadioBearerTag existingTag;
            if (!pkt->PeekPacketTag(existingTag))
            {
                pkt->AddPacketTag(NrRadioBearerTag(dci->m_rnti, LCID, pkt->GetSize()));
            }
            Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
            pb->AddPacket(pkt);

            auto params = Create<NrSpectrumSignalParametersDataFrame>();
            params->duration = symPeriod * dci->m_numSym - MicroSeconds(20);
            params->psd = Create<SpectrumValue>(dlPhy->GetSpectrumModel());
            *(params->psd) = std::pow(10.0, sinrDb / 10.0);
            params->cellId = CELL_ID;
            params->rnti = dci->m_rnti;
            params->packetBurst = pb;

            const Time rxStart = tSlot + symPeriod * dci->m_symStart + MicroSeconds(5);
            Simulator::Schedule(rxStart - Simulator::Now(),
                                &NrSpectrumPhy::StartRx,
                                dlSpecPhy,
                                params);
        }

        const Time nextPause = MilliSeconds(slotIdx + 1) + MicroSeconds(10);
        Simulator::Stop(nextPause - Simulator::Now());
        Simulator::Run();
    }

    /**
     * Build a DlHarqInfo feedback item for UE_RNTI and a given HARQ process ID.
     *
     * @param pid HARQ process ID.
     * @param ack True for ACK, false for NACK.
     * @param rv Redundancy version / retx count.
     * @return Populated DlHarqInfo.
     */
    static DlHarqInfo MakeDlFb(uint8_t pid, bool ack, uint8_t rv)
    {
        DlHarqInfo fb{};
        fb.m_rnti = UE_RNTI;
        fb.m_harqProcessId = pid;
        fb.m_bwpIndex = 0;
        fb.m_harqStatus = ack ? DlHarqInfo::ACK : DlHarqInfo::NACK;
        fb.m_numRetx = rv;
        return fb;
    }
};

/**
 * @ingroup tests
 * @brief RAII rig wiring a real NrMacSchedulerTdmaRR to a real NrGnbPhy and NrSpectrumPhy for
 *        deterministic UL HARQ NDI toggle, BSR-only UL TB, and gNB UE lifecycle flush tests.
 */
struct HarqNdiUlSchedulerPhyRig
{
    static constexpr uint16_t CELL_ID = 1; ///< Cell ID
    static constexpr uint8_t LCID = 3;     ///< Logical channel ID for UL data

    std::unique_ptr<HarqNdiGnbPhySapUser> gnbPhySapUser;    ///< gNB PHY SAP user stub
    HdFddTestCschedSapUser cschedSapUser;                   ///< Scheduler CSCHED SAP user stub
    std::unique_ptr<PartialHarqTestSchedSapUser> schedUser; ///< Scheduler SCHED SAP user stub
    SlotAllocInfo lastAlloc{SfnSf(0, 0, 0, 0)};             ///< Latest UL scheduler allocation

    uint32_t deliveredPackets{0};                    ///< Total UL packets delivered via RxDataEndOk
    uint32_t bsrDeliveredCount{0};                   ///< Delivered SHORT_BSR UL packets
    std::map<uint16_t, uint32_t> deliveredByRnti;    ///< Delivered UL packets per RNTI
    std::map<uint16_t, uint32_t> bsrDeliveredByRnti; ///< Delivered SHORT_BSR packets per RNTI
    std::vector<UlHarqInfo> ulHarqFeedbacks;         ///< Recorded UL HARQ feedbacks
    uint32_t nextSlotIdx{1};                         ///< Next gNB UL slot index to step
    uint32_t nextSchedSlotIdx{1};                    ///< Monotonic scheduler trigger slot index

    Ptr<Node> gnbNode;                      ///< gNB host node
    Ptr<ConstantPositionMobilityModel> mob; ///< gNB mobility model
    Ptr<MultiModelSpectrumChannel> ulChan;  ///< UL spectrum channel
    Ptr<NrAlwaysOnAccessManager> cam;       ///< Always-on channel access manager
    Ptr<NrGnbPhy> gnbPhy;                   ///< Under-test gNB PHY
    Ptr<NrSpectrumPhy> gnbSpecPhy;          ///< Under-test gNB SpectrumPhy
    Ptr<BlindHarqSpyErrorModel> spyEm;      ///< Spy error model wrapping NrEesmIrT1
    Ptr<NrMacSchedulerTdmaRR> sched;        ///< Real UL scheduler
    std::vector<int> rbBitmap;              ///< Full-bandwidth RB indices

    /**
     * Construct the real UL scheduler-to-gNB-PHY test rig.
     *
     * @param numHarq Number of HARQ processes in the scheduler.
     * @param maxHarqReTx Maximum HARQ retransmissions.
     * @param disableUlFb DisableUlHarqFeedback attribute value.
     * @param blindRetxCount BlindHarqRetxCount attribute value.
     * @param rntis Initial UE RNTIs to register on scheduler and gNB PHY (via DoAddUe).
     * @param attachToGnbPhy If true, register each RNTI on gnbPhy via AddUe().
     */
    HarqNdiUlSchedulerPhyRig(uint8_t numHarq,
                             uint8_t maxHarqReTx,
                             bool disableUlFb,
                             uint8_t blindRetxCount,
                             const std::vector<uint16_t>& rntis,
                             bool attachToGnbPhy = true)
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        gnbNode = CreateObject<Node>();
        mob = CreateObject<ConstantPositionMobilityModel>();
        mob->SetPosition(Vector(0.0, 0.0, 100.0));
        gnbNode->AggregateObject(mob);

        ulChan = CreateObject<MultiModelSpectrumChannel>();
        cam = CreateObject<NrAlwaysOnAccessManager>();

        gnbPhy = CreateObject<NrGnbPhy>();
        gnbPhy->DoSetCellId(CELL_ID);
        gnbPhy->SetBwpId(0);
        gnbPhy->InstallCentralFrequency(1.9e9);
        gnbPhy->SetAttribute("Numerology", UintegerValue(0));
        gnbPhy->SetAttribute("Pattern", StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"));
        gnbPhy->SetN2Delay(2);
        gnbPhy->SetCam(cam);

        gnbSpecPhy = CreateObject<NrSpectrumPhy>();
        gnbSpecPhy->SetIsGnb(true);
        gnbSpecPhy->InstallPhy(gnbPhy);
        gnbSpecPhy->SetDevice(nullptr);
        gnbSpecPhy->SetMobility(mob);
        gnbSpecPhy->SetChannel(ulChan);
        gnbSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());
        gnbSpecPhy->SetDataErrorModelEnabled(true);
        gnbSpecPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
        gnbSpecPhy->AssignStreams(1);
        cam->SetNrSpectrumPhy(gnbSpecPhy);

        spyEm = CreateObject<BlindHarqSpyErrorModel>(CreateObject<NrEesmIrT1>());
        gnbSpecPhy->SetErrorModel(spyEm);

        gnbPhy->InstallSpectrumPhy(gnbSpecPhy);
        gnbPhy->GetGnbCphySapProvider()->SetBandwidth(50, 50);

        const uint32_t numRbs = gnbPhy->GetRbNum();
        gnbPhySapUser = std::make_unique<HarqNdiGnbPhySapUser>(numRbs);
        gnbPhy->SetPhySapUser(gnbPhySapUser.get());

        rbBitmap.reserve(numRbs);
        for (uint32_t rb = 0; rb < numRbs; ++rb)
        {
            rbBitmap.push_back(static_cast<int>(rb));
        }

        auto noisePsd = Create<SpectrumValue>(gnbPhy->GetSpectrumModel());
        *noisePsd = 1.0;
        gnbSpecPhy->SetNoisePowerSpectralDensity(noisePsd);

        Ptr<NrChunkProcessor> dataSinrProc = Create<NrChunkProcessor>();
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, gnbSpecPhy));
        gnbSpecPhy->AddDataSinrChunkProcessor(dataSinrProc);

        gnbSpecPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](HarqNdiUlSchedulerPhyRig* rig, const Ptr<Packet>& pkt) {
                ++rig->deliveredPackets;
                NrRadioBearerTag tag;
                if (pkt && pkt->PeekPacketTag(tag))
                {
                    ++rig->deliveredByRnti[tag.GetRnti()];
                    if (tag.GetLcid() == NrMacHeaderFsUl::SHORT_BSR)
                    {
                        ++rig->bsrDeliveredCount;
                        ++rig->bsrDeliveredByRnti[tag.GetRnti()];
                    }
                }
            },
            this));

        gnbSpecPhy->SetPhyUlHarqFeedbackCallback(MakeBoundCallback(
            +[](HarqNdiUlSchedulerPhyRig* rig, const UlHarqInfo& info) {
                rig->ulHarqFeedbacks.push_back(info);
            },
            this));

        if (attachToGnbPhy)
        {
            for (uint16_t rnti : rntis)
            {
                gnbPhy->GetGnbCphySapProvider()->AddUe(rnti);
            }
        }

        schedUser = std::make_unique<PartialHarqTestSchedSapUser>(
            0,
            numHarq,
            [this](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastAlloc = p.m_slotAllocInfo;
            });
        sched = CreateHarqNdiScheduler(schedUser.get(),
                                       &cschedSapUser,
                                       static_cast<uint16_t>(numRbs),
                                       maxHarqReTx,
                                       false,
                                       disableUlFb,
                                       blindRetxCount,
                                       rntis);

        // Start gNB slot loop at t=0 and pause 50 us before slot 1 starts at t=1 ms.
        gnbPhy->ScheduleStartEventLoop(gnbNode->GetId(), 0, 0, 0);
        Simulator::Stop(MicroSeconds(950));
        Simulator::Run();
    }

    /**
     * RAII destructor: detaches callbacks/SAPs, disposes objects, and calls Simulator::Destroy()
     * before stack members unwind.
     */
    ~HarqNdiUlSchedulerPhyRig()
    {
        if (sched)
        {
            sched->SetMacSchedSapUser(nullptr);
            sched->SetMacCschedSapUser(nullptr);
            sched->Dispose();
            sched = nullptr;
        }
        if (gnbSpecPhy)
        {
            gnbSpecPhy->SetErrorModel(nullptr);
            gnbSpecPhy->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
            gnbSpecPhy->SetPhyUlHarqFeedbackCallback(NrSpectrumPhy::NrPhyUlHarqFeedbackCallback());
            gnbSpecPhy->Dispose();
            gnbSpecPhy = nullptr;
        }
        if (gnbPhy)
        {
            gnbPhy->SetPhySapUser(nullptr);
            gnbPhy->Dispose();
            gnbPhy = nullptr;
        }
        spyEm = nullptr;
        cam = nullptr;
        ulChan = nullptr;
        mob = nullptr;
        gnbNode = nullptr;
        Simulator::Destroy();
    }

    HarqNdiUlSchedulerPhyRig(const HarqNdiUlSchedulerPhyRig&) = delete;
    HarqNdiUlSchedulerPhyRig& operator=(const HarqNdiUlSchedulerPhyRig&) = delete;

    /**
     * Build a BSR-only UL MAC PDU matching NrUeMac::SendBufferStatusReport() (fresh Packet UID).
     *
     * @param rnti Transmitting UE RNTI.
     * @param lcg1Level 5-bit SHORT_BSR buffer size level for LCG 1.
     * @return Freshly allocated SHORT_BSR packet with NrRadioBearerTag(SHORT_BSR).
     */
    static Ptr<Packet> MakeShortBsrPacket(uint16_t rnti, uint8_t lcg1Level = 10)
    {
        Ptr<Packet> pkt = Create<Packet>();
        NrMacShortBsrCe hdr;
        hdr.m_bufferSizeLevel_0 = 0;
        hdr.m_bufferSizeLevel_1 = lcg1Level;
        hdr.m_bufferSizeLevel_2 = 0;
        hdr.m_bufferSizeLevel_3 = 0;
        pkt->AddHeader(hdr);
        pkt->AddPacketTag(NrRadioBearerTag(rnti, NrMacHeaderFsUl::SHORT_BSR, 0));
        return pkt;
    }

    /**
     * Build a UlHarqInfo feedback item for a given RNTI and HARQ process ID.
     *
     * @param rnti UE RNTI.
     * @param pid HARQ process ID.
     * @param ok True for Ok, false for NotOk.
     * @param rv Redundancy version / retx count.
     * @return Populated UlHarqInfo.
     */
    static UlHarqInfo MakeUlFb(uint16_t rnti, uint8_t pid, bool ok, uint8_t rv)
    {
        UlHarqInfo fb{};
        fb.m_rnti = rnti;
        fb.m_harqProcessId = pid;
        fb.m_bwpIndex = 0;
        fb.m_receptionStatus = ok ? UlHarqInfo::Ok : UlHarqInfo::NotOk;
        fb.m_numRetx = rv;
        return fb;
    }

    /**
     * Trigger one UL slot in the real scheduler (for the upcoming gNB slot index) with optional
     * UL HARQ feedback, BSR buffer report, or SR bootstrap request.
     *
     * @param rnti Target UE RNTI.
     * @param feedbacks UL HARQ feedbacks to feed before scheduling.
     * @param bsrLevel LCG 1 SHORT_BSR level (0 to skip BSR injection).
     * @param sendSr If true, inject a Scheduling Request via SchedUlSrInfoReq().
     * @param targetSched Optional override scheduler (defaults to rig's sched).
     * @return Pair of full SlotAllocInfo and the extracted UL DATA DCI for rnti.
     */
    std::pair<SlotAllocInfo, std::shared_ptr<DciInfoElementTdma>> ScheduleUlSlot(
        uint16_t rnti,
        const std::vector<UlHarqInfo>& feedbacks,
        uint8_t bsrLevel,
        bool sendSr = false,
        Ptr<NrMacSchedulerTdmaRR> targetSched = nullptr)
    {
        Ptr<NrMacSchedulerTdmaRR> activeSched = targetSched ? targetSched : sched;
        const uint32_t s = nextSchedSlotIdx++;
        SfnSf sfn(s / 10, static_cast<uint8_t>(s % 10), 0, 0);

        if (sendSr)
        {
            NrMacSchedSapProvider::SchedUlSrInfoReqParameters sr{};
            sr.m_snfSf = sfn;
            sr.m_srList.push_back(rnti);
            activeSched->GetMacSchedSapProvider()->SchedUlSrInfoReq(sr);
        }
        if (bsrLevel > 0)
        {
            MacCeElement bsr{};
            bsr.m_rnti = rnti;
            bsr.m_macCeType = MacCeElement::BSR;
            bsr.m_macCeValue.m_bufferStatus = {0, bsrLevel, 0, 0};
            NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters ce{};
            ce.m_sfnSf = sfn;
            ce.m_macCeList.push_back(bsr);
            activeSched->GetMacSchedSapProvider()->SchedUlMacCtrlInfoReq(ce);
        }

        lastAlloc = SlotAllocInfo(sfn);
        NrMacSchedSapProvider::SchedUlTriggerReqParameters trig{};
        trig.m_snfSf = sfn;
        trig.m_ulHarqInfoList = feedbacks;
        trig.m_slotType = LteNrTddSlotType::UL;
        activeSched->GetMacSchedSapProvider()->SchedUlTriggerReq(trig);
        return {lastAlloc, FindHarqNdiDataDci(lastAlloc, false, rnti)};
    }

    /**
     * Execute one gNB UL slot, optionally installing the SlotAllocInfo on NrGnbPhy, delivering
     * an UL RF burst, and invoking a mid-slot callback (e.g., RemoveUe after FillTheEvent).
     *
     * @param allocInfo SlotAllocInfo to install when armGnbSlot is true.
     * @param ulDci Target UL DATA or MSG3 DCI.
     * @param armGnbSlot If true, install allocInfo on gnbPhy via SetSlotAllocInfo().
     * @param deliverBurst If true, deliver UL RF burst to gnbSpecPhy->StartRx().
     * @param sinrDb Per-RB SINR in dB.
     * @param bsrOnly If true, construct a fresh BSR-only UL TB packet.
     * @param customPkt Optional custom packet (ignored when bsrOnly is true).
     * @param midSlotAction Optional action scheduled 100 us into the slot (after FillTheEvent).
     */
    void StepUlSlot(SlotAllocInfo allocInfo,
                    const std::shared_ptr<DciInfoElementTdma>& ulDci,
                    bool armGnbSlot,
                    bool deliverBurst,
                    double sinrDb,
                    bool bsrOnly = false,
                    Ptr<Packet> customPkt = nullptr,
                    std::function<void()> midSlotAction = nullptr)
    {
        const uint32_t slotIdx = nextSlotIdx++;
        const SfnSf sfn(slotIdx / 10, static_cast<uint8_t>(slotIdx % 10), 0, 0);
        const Time tSlot = MilliSeconds(slotIdx);
        const Time symPeriod = gnbPhy->GetSymbolPeriod();

        if (armGnbSlot)
        {
            allocInfo.m_sfnSf = sfn;
            gnbPhy->GetPhySapProvider()->SetSlotAllocInfo(allocInfo);
        }

        if (midSlotAction)
        {
            Simulator::Schedule(tSlot + MicroSeconds(100) - Simulator::Now(),
                                [fn = std::move(midSlotAction)]() { fn(); });
        }

        if (deliverBurst && ulDci)
        {
            Ptr<Packet> pkt;
            if (bsrOnly)
            {
                pkt = MakeShortBsrPacket(ulDci->m_rnti);
            }
            else
            {
                pkt = customPkt ? customPkt : Create<Packet>(100);
                NrRadioBearerTag existingTag;
                if (!pkt->PeekPacketTag(existingTag))
                {
                    pkt->AddPacketTag(NrRadioBearerTag(ulDci->m_rnti, LCID, pkt->GetSize()));
                }
            }
            Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
            pb->AddPacket(pkt);

            auto params = Create<NrSpectrumSignalParametersDataFrame>();
            params->duration = symPeriod * ulDci->m_numSym - NanoSeconds(2);
            params->psd = Create<SpectrumValue>(gnbPhy->GetSpectrumModel());
            *(params->psd) = std::pow(10.0, sinrDb / 10.0);
            params->cellId = CELL_ID;
            params->rnti = ulDci->m_rnti;
            params->packetBurst = pb;

            const Time rxStart = tSlot + symPeriod * ulDci->m_symStart + NanoSeconds(100);
            Simulator::Schedule(rxStart - Simulator::Now(),
                                &NrSpectrumPhy::StartRx,
                                gnbSpecPhy,
                                params);
        }

        const Time nextPause = MilliSeconds(slotIdx + 1) - MicroSeconds(50);
        Simulator::Stop(nextPause - Simulator::Now());
        Simulator::Run();
    }

    /**
     * Probe gnbSpecPhy directly via AddExpectedTb + StartRx (without requiring rnti to be in
     * m_ueAttachedRnti, so DoRemoveUe can be verified independently of DoAddUe).
     *
     * @param rnti Target UE RNTI.
     * @param harqPid HARQ process ID.
     * @param ndi Legacy NDI flag (0 = retx, 1 = new).
     * @param rv Redundancy version.
     * @param tbSize Transport block size in bytes.
     * @param mcs MCS index.
     * @param sinrDb Per-RB SINR in dB.
     */
    void DirectProbeSpectrumPhyUl(uint16_t rnti,
                                  uint8_t harqPid,
                                  uint8_t ndi,
                                  uint8_t rv,
                                  uint32_t tbSize,
                                  uint8_t mcs,
                                  double sinrDb)
    {
        const uint32_t slotIdx = nextSlotIdx++;
        const SfnSf sfn(slotIdx / 10, static_cast<uint8_t>(slotIdx % 10), 0, 0);
        const Time tSlot = MilliSeconds(slotIdx);
        const Time symPeriod = gnbPhy->GetSymbolPeriod();

        Ptr<Packet> pkt = Create<Packet>(100);
        pkt->AddPacketTag(NrRadioBearerTag(rnti, LCID, 100));
        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        pb->AddPacket(pkt);

        auto params = Create<NrSpectrumSignalParametersDataFrame>();
        params->duration = symPeriod * 13 - NanoSeconds(2);
        params->psd = Create<SpectrumValue>(gnbPhy->GetSpectrumModel());
        *(params->psd) = std::pow(10.0, sinrDb / 10.0);
        params->cellId = CELL_ID;
        params->rnti = rnti;
        params->packetBurst = pb;

        ExpectedTb tb(ndi, tbSize, mcs, 1, rnti, rbBitmap, harqPid, rv, false, 0, 13, sfn, false);
        Simulator::Schedule(tSlot + MicroSeconds(5) - Simulator::Now(),
                            [this, tb, params]() {
                                gnbSpecPhy->AddExpectedTb(tb);
                                gnbSpecPhy->StartRx(params);
                            });

        const Time nextPause = MilliSeconds(slotIdx + 1) - MicroSeconds(50);
        Simulator::Stop(nextPause - Simulator::Now());
        Simulator::Run();
    }
};

/**
 * @ingroup tests
 * @brief Lightweight NrGnbNetDevice placeholder registered on a node solely so
 *        NrDeviceRegistry::GetGnbNetDevFromCellId() resolves source/target cell IDs during
 *        standalone UE RRC handover tests without full gNB RRC/BWP instantiation.
 */
class HarqNdiStubGnbNetDevice : public NrGnbNetDevice
{
  protected:
    void DoInitialize() override
    {
    }

    void DoDispose() override
    {
        NrNetDevice::DoDispose();
    }
};

/**
 * @ingroup tests
 * @brief RAII rig wiring real NrUeRrc, NrEpcUeNas, BwpManagerUe, NrUeMac,
 *        NrUePhy, and NrSpectrumPhy for deterministic UE lifecycle HARQ flush verification across
 *        HO, RLF, RRC Release, RrcConnectionReject, and ConnectionTimeout retry paths.
 */
struct UeRrcLifecycleHarqRig
{
    static constexpr uint16_t SRC_CELL_ID = 1; ///< Source serving cell ID
    static constexpr uint16_t TGT_CELL_ID = 2; ///< Target cell ID for HO / re-camp
    static constexpr uint16_t UE_RNTI = 5;     ///< Reused RNTI across lifecycle transitions
    static constexpr uint64_t UE_IMSI = 1;     ///< UE IMSI
    static constexpr uint8_t LCID = 3;         ///< Logical channel ID for DL probe packets

    DeferredMaxRetxMockUeRrcSapUser rrcSapUser; ///< Mock RRC SAP user capturing UL RRC signals
    uint32_t deliveredPackets{0};               ///< Count of packets delivered via RxDataEndOk
    std::vector<DlHarqInfo> dlHarqFeedbacks;    ///< Recorded DL HARQ feedbacks
    uint32_t connectionTimeoutCount{0};         ///< Count of ConnectionTimeout trace firings
    uint32_t rlfCount{0};                       ///< Count of RadioLinkFailure trace firings
    uint32_t nextSlotIdx{0};                    ///< Current UE PHY slot index
    uint32_t arfcn{0};                          ///< Carrier ARFCN configured on uePhy

    Ptr<Node> ueNode;                       ///< UE host node
    Ptr<Node> srcGnbNode;                   ///< Source gNB placeholder node (NrDeviceRegistry)
    Ptr<Node> tgtGnbNode;                   ///< Target gNB placeholder node (NrDeviceRegistry)
    Ptr<NrGnbNetDevice> srcGnbDev;          ///< Source gNB NetDevice (cellId = 1)
    Ptr<NrGnbNetDevice> tgtGnbDev;          ///< Target gNB NetDevice (cellId = 2)
    Ptr<NrUeNetDevice> ueDev;               ///< UE NetDevice
    Ptr<BandwidthPartUe> bwp0;              ///< Primary BWP 0
    Ptr<MultiModelSpectrumChannel> channel; ///< Spectrum channel
    Ptr<ConstantPositionMobilityModel> mob; ///< UE mobility model
    Ptr<NrSpectrumPhy> ueSpecPhy;           ///< Under-test UE NrSpectrumPhy
    Ptr<NrUePhy> uePhy;                     ///< Under-test UE NrUePhy
    Ptr<NrUeMac> ueMac;                     ///< Real NrUeMac
    Ptr<BwpManagerUe> ccm;                  ///< Real UE BWP/CC manager
    Ptr<NrUeRrc> rrc;                       ///< Real NrUeRrc
    Ptr<NrEpcUeNas> nas;                    ///< Real NrEpcUeNas
    Ptr<BlindHarqSpyErrorModel> spyEm;      ///< Spy error model wrapping NrEesmIrT1

    /**
     * Construct a full real UE RRC/NAS/MAC/PHY/SpectrumPhy stack.
     *
     * @param useRrcReestablishment Value of NrUeRrc::UseRrcReestablishment.
     * @param t300 Configured RRC T300 timer duration.
     * @param t310 Configured RRC T310 timer duration.
     */
    UeRrcLifecycleHarqRig(bool useRrcReestablishment = true,
                          Time t300 = MilliSeconds(100),
                          Time t310 = MilliSeconds(5))
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        ueNode = CreateObject<Node>();
        srcGnbNode = CreateObject<Node>();
        tgtGnbNode = CreateObject<Node>();

        srcGnbDev = CreateObject<HarqNdiStubGnbNetDevice>();
        srcGnbDev->SetCellId(SRC_CELL_ID);
        srcGnbNode->AddDevice(srcGnbDev);

        tgtGnbDev = CreateObject<HarqNdiStubGnbNetDevice>();
        tgtGnbDev->SetCellId(TGT_CELL_ID);
        tgtGnbNode->AddDevice(tgtGnbDev);

        mob = CreateObject<ConstantPositionMobilityModel>();
        mob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueNode->AggregateObject(mob);

        channel = CreateObject<MultiModelSpectrumChannel>();
        ueSpecPhy = CreateObject<NrSpectrumPhy>();
        uePhy = CreateObject<NrUePhy>();
        ueMac = CreateObject<NrUeMac>();
        ccm = CreateObject<BwpManagerUe>();
        rrc = CreateObject<NrUeRrc>();
        nas = CreateObject<NrEpcUeNas>();

        ueDev = CreateObject<NrUeNetDevice>();
        ueDev->SetNode(ueNode);
        ueDev->SetImsi(UE_IMSI);
        ueDev->SetAttribute("NrUeRrc", PointerValue(rrc));
        ueDev->SetAttribute("NrEpcUeNas", PointerValue(nas));
        ueDev->SetAttribute("NrUeComponentCarrierManager", PointerValue(ccm));
        ueNode->AddDevice(ueDev);

        ueSpecPhy->SetIsGnb(false);
        ueSpecPhy->InstallPhy(uePhy);
        ueSpecPhy->SetDevice(ueDev);
        ueSpecPhy->SetMobility(mob);
        ueSpecPhy->SetChannel(channel);
        ueSpecPhy->SetAntenna(CreateObject<UniformPlanarArray>());
        ueSpecPhy->SetDataErrorModelEnabled(true);
        ueSpecPhy->SetErrorModelType(NrEesmIrT1::GetTypeId());
        ueSpecPhy->AssignStreams(1);

        spyEm = CreateObject<BlindHarqSpyErrorModel>(CreateObject<NrEesmIrT1>());
        ueSpecPhy->SetErrorModel(spyEm);

        uePhy->InstallSpectrumPhy(ueSpecPhy);
        uePhy->SetDevice(ueDev);
        uePhy->SetBwpId(0);
        uePhy->InstallCentralFrequency(2.0e9);
        uePhy->SetNumerology(0);
        uePhy->GetUeCphySapProvider()->SetDlBandwidth(50);
        uePhy->SetNumRbPerRbg(1);
        uePhy->SetTxPower(23.0);
        uePhy->SetPattern("F|F|F|F|F|F|F|F|F|F|");
        uePhy->SetDlCtrlSyms(1);
        uePhy->SetUlCtrlSyms(1);
        uePhy->SetDlAmc(CreateObject<NrAmc>());
        uePhy->SetCam(CreateObject<NrAlwaysOnAccessManager>());
        arfcn = uePhy->GetUeCphySapProvider()->GetArfcn();

        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(uePhy->GetPhySapProvider());
        uePhy->SetPhySapUser(ueMac->GetPhySapUser());

        bwp0 = CreateObject<BandwidthPartUe>();
        bwp0->SetPhy(uePhy);
        bwp0->SetMac(ueMac);
        ueDev->SetCcMap({{0, bwp0}});

        Ptr<NrChunkProcessor> dataSinrProc = Create<NrChunkProcessor>();
        dataSinrProc->AddCallback(MakeCallback(&NrSpectrumPhy::UpdateSinrPerceived, ueSpecPhy));
        ueSpecPhy->AddDataSinrChunkProcessor(dataSinrProc);

        ueSpecPhy->SetPhyRxDataEndOkCallback(MakeBoundCallback(
            +[](UeRrcLifecycleHarqRig* rig, const Ptr<Packet>&) { ++rig->deliveredPackets; },
            this));
        ueSpecPhy->SetPhyDlHarqFeedbackCallback(MakeBoundCallback(
            +[](UeRrcLifecycleHarqRig* rig, const DlHarqInfo& info) {
                rig->dlHarqFeedbacks.push_back(info);
            },
            this));

        ccm->SetNrCcmRrcSapUser(rrc->GetNrCcmRrcSapUser());
        ccm->SetNumberOfComponentCarriers(1);
        ccm->SetComponentCarrierMacSapProviders(0, ueMac->GetUeMacSapProvider());

        rrc->SetAttribute("UseRrcReestablishment", BooleanValue(useRrcReestablishment));
        rrc->SetAttribute("EnableRachLessHandover", BooleanValue(true));
        rrc->SetAttribute("T300", TimeValue(t300));
        rrc->SetAttribute("T310", TimeValue(t310));
        rrc->SetAttribute("N310", UintegerValue(1));
        rrc->SetUseRlcSm(false);
        rrc->InitializeSap();
        rrc->SetNrCcmRrcSapProvider(ccm->GetNrCcmRrcSapProvider());
        rrc->SetNrMacSapProvider(ccm->GetNrMacSapProvider());
        rrc->SetNrUeCphySapProvider(uePhy->GetUeCphySapProvider(), 0);
        uePhy->SetUeCphySapUser(rrc->GetNrUeCphySapUser(0));
        rrc->SetNrUeCmacSapProvider(ueMac->GetUeCmacSapProvider(), 0);
        ueMac->SetUeCmacSapUser(rrc->GetNrUeCmacSapUser(0));
        rrc->SetNrUeRrcSapUser(&rrcSapUser);
        rrc->SetAsSapUser(nas->GetAsSapUser());
        rrc->SetImsi(UE_IMSI);
        rrc->InitializeSrb0();

        nas->SetImsi(UE_IMSI);
        nas->SetAsSapProvider(rrc->GetAsSapProvider());

        rrc->TraceConnectWithoutContext(
            "ConnectionTimeout",
            MakeBoundCallback(
                +[](uint32_t* cnt, uint64_t, uint16_t, uint16_t, uint8_t) { ++(*cnt); },
                &connectionTimeoutCount));
        rrc->TraceConnectWithoutContext(
            "RadioLinkFailure",
            MakeBoundCallback(
                +[](uint32_t* cnt, uint64_t, uint16_t, uint16_t) { ++(*cnt); },
                &rlfCount));

        RestoreUnitNoisePsd();
        uePhy->ScheduleStartEventLoop(ueNode->GetId(), 0, 0, 0);
        Simulator::Stop(MicroSeconds(10));
        Simulator::Run();
    }

    /**
     * RAII destructor: disposes RRC bearers, RRC, NAS, CCM, MAC, PHY, SpectrumPhy, and devices,
     * then destroys the simulator before stack mocks unwind.
     */
    ~UeRrcLifecycleHarqRig()
    {
        if (rrc)
        {
            ObjectMapValue drbMapVal;
            rrc->GetAttribute("DataRadioBearerMap", drbMapVal);
            for (auto it = drbMapVal.Begin(); it != drbMapVal.End(); ++it)
            {
                if (auto info = DynamicCast<NrDataRadioBearerInfo>(it->second))
                {
                    if (info->m_rlc)
                    {
                        info->m_rlc->Dispose();
                    }
                    if (info->m_pdcp)
                    {
                        info->m_pdcp->Dispose();
                    }
                }
            }
            PointerValue srb1Val;
            rrc->GetAttribute("Srb1", srb1Val);
            if (auto srb1 = srb1Val.Get<NrSignalingRadioBearerInfo>())
            {
                if (srb1->m_rlc)
                {
                    srb1->m_rlc->Dispose();
                }
                if (srb1->m_pdcp)
                {
                    srb1->m_pdcp->Dispose();
                }
            }
            PointerValue srb0Val;
            rrc->GetAttribute("Srb0", srb0Val);
            if (auto srb0 = srb0Val.Get<NrSignalingRadioBearerInfo>())
            {
                if (srb0->m_rlc)
                {
                    srb0->m_rlc->Dispose();
                }
            }
        }
        if (ueSpecPhy)
        {
            ueSpecPhy->SetErrorModel(nullptr);
            ueSpecPhy->SetPhyRxDataEndOkCallback(NrSpectrumPhy::NrPhyRxDataEndOkCallback());
            ueSpecPhy->SetPhyDlHarqFeedbackCallback(NrSpectrumPhy::NrPhyDlHarqFeedbackCallback());
            ueSpecPhy->SetDevice(nullptr);
            ueSpecPhy->Dispose();
            ueSpecPhy = nullptr;
        }
        if (uePhy)
        {
            uePhy->SetPhySapUser(nullptr);
            uePhy->SetUeCphySapUser(nullptr);
            uePhy->SetDevice(nullptr);
            uePhy->Dispose();
            uePhy = nullptr;
        }
        if (nas)
        {
            nas->Dispose();
            nas = nullptr;
        }
        if (rrc)
        {
            rrc->Dispose();
            rrc = nullptr;
        }
        if (ccm)
        {
            ccm->Dispose();
            ccm = nullptr;
        }
        if (ueMac)
        {
            ueMac->Dispose();
            ueMac = nullptr;
        }
        if (ueDev)
        {
            ueDev->SetTargetGnb(nullptr);
            ueDev->Dispose();
            ueDev = nullptr;
        }
        if (srcGnbDev)
        {
            srcGnbDev->Dispose();
            srcGnbDev = nullptr;
        }
        if (tgtGnbDev)
        {
            tgtGnbDev->Dispose();
            tgtGnbDev = nullptr;
        }
        spyEm = nullptr;
        bwp0 = nullptr;
        channel = nullptr;
        mob = nullptr;
        ueNode = nullptr;
        srcGnbNode = nullptr;
        tgtGnbNode = nullptr;
        Simulator::Destroy();
    }

    UeRrcLifecycleHarqRig(const UeRrcLifecycleHarqRig&) = delete;
    UeRrcLifecycleHarqRig& operator=(const UeRrcLifecycleHarqRig&) = delete;

    /**
     * Restore unit noise PSD on ueSpecPhy after any bandwidth/cell-sync reconfiguration.
     */
    void RestoreUnitNoisePsd()
    {
        auto noisePsd = Create<SpectrumValue>(uePhy->GetSpectrumModel());
        *noisePsd = 1.0;
        ueSpecPhy->SetNoisePowerSpectralDensity(noisePsd);
    }

    /**
     * Advance the UE PHY slot loop by numSlots idle slots, pausing 10 us into the next slot.
     *
     * @param numSlots Number of 1 ms slots to advance.
     */
    void AdvanceSlots(uint32_t numSlots)
    {
        nextSlotIdx += numSlots;
        const Time target = MilliSeconds(nextSlotIdx) + MicroSeconds(10);
        if (target > Simulator::Now())
        {
            Simulator::Stop(target - Simulator::Now());
            Simulator::Run();
        }
    }

    /**
     * Build a SystemInformation message containing SIB2 with valid RACH parameters.
     *
     * @param connEstFailCountLimit Configured connEstFailCount limit for T300 retries.
     * @return Populated SystemInformation.
     */
    NrRrcSap::SystemInformation MakeSib2(uint8_t connEstFailCountLimit) const
    {
        NrRrcSap::SystemInformation si{};
        si.haveSib2 = true;
        si.sib2.freqInfo.ulCarrierFreq = arfcn;
        si.sib2.freqInfo.ulBandwidth = 50;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.preambleInfo.numberOfRaPreambles = 50;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.preambleTransMax = 10;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo.raResponseWindowSize =
            10;
        si.sib2.radioResourceConfigCommon.rachConfigCommon.txFailParam.connEstFailCount =
            connEstFailCountLimit;
        si.sib2.radioResourceConfigCommon.pdschConfigCommon.referenceSignalPower = 0;
        return si;
    }

    /**
     * Deliver a RAR matching any contention preamble (0..49) assigning rnti to ueMac.
     *
     * @param rnti Temporary / C-RNTI assigned in the RAR.
     */
    void DeliverRar(uint16_t rnti)
    {
        Ptr<NrRarMessage> rarMsg = Create<NrRarMessage>();
        rarMsg->SetRaRnti(1);
        auto msg3Dci = std::make_shared<DciInfoElementTdma>(rnti,
                                                            DciInfoElementTdma::UL,
                                                            11,
                                                            2,
                                                            10,
                                                            1,
                                                            nullptr,
                                                            64,
                                                            1,
                                                            0,
                                                            DciInfoElementTdma::MSG3,
                                                            0,
                                                            0);
        msg3Dci->m_rbgBitmask.assign(uePhy->GetRbNum(), true);
        for (uint8_t pid = 0; pid < 50; ++pid)
        {
            NrRarMessage::Rar rar{};
            rar.rapId = pid;
            rar.rarPayload.raPreambleId = pid;
            rar.rarPayload.k2Delay = 1;
            rar.rarPayload.ulMsg3Dci = msg3Dci;
            rarMsg->AddRar(rar);
        }
        ueMac->GetPhySapUser()->ReceiveControlMessage(rarMsg);
    }

    /**
     * Camp on cellId and advance RRC to IDLE_CONNECTING (or CONNECTED_NORMALLY) with UE_RNTI.
     *
     * @param cellId Serving cell ID to camp on.
     * @param connEstFailCountLimit SIB2 connEstFailCount limit.
     * @param finishRrcSetup If true, also deliver RrcConnectionSetup to reach CONNECTED_NORMALLY.
     */
    void ConnectToCell(uint16_t cellId, uint8_t connEstFailCountLimit, bool finishRrcSetup)
    {
        nas->Connect(cellId, arfcn);

        NrRrcSap::MasterInformationBlock mib{};
        mib.dlBandwidth = 50;
        mib.numerology = 0;
        rrc->GetNrUeCphySapUser(0)->RecvMasterInformationBlock(cellId, arfcn, mib);
        RestoreUnitNoisePsd();

        rrc->GetNrUeRrcSapProvider()->RecvSystemInformation(MakeSib2(connEstFailCountLimit));
        AdvanceSlots(1); // Let ScheduleNow RACH preamble run before RAR arrives
        DeliverRar(UE_RNTI);
        AdvanceSlots(2); // Let Msg3 finish cleanly before DL DATA probes

        if (finishRrcSetup)
        {
            NrRrcSap::RrcConnectionSetup setup{};
            setup.rrcTransactionIdentifier = 0;
            NrRrcSap::SrbToAddMod srb1{};
            srb1.srbIdentity = 1;
            srb1.logicalChannelConfig.priority = 1;
            srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
            srb1.logicalChannelConfig.prioritizedBitRateKbps = 65535;
            srb1.logicalChannelConfig.bucketSizeDurationMs = 65535;
            srb1.logicalChannelConfig.logicalChannelGroup = 0;
            setup.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);
            rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionSetup(setup);
            AdvanceSlots(1); // Run ScheduleNow DoRecvRrcConnectionSetup
        }
    }

    /**
     * Complete a MAC-reset RRC retry (from IDLE_WAIT_SIB2) by delivering SIB2 and RAR with
     * UE_RNTI.
     *
     * @param connEstFailCountLimit SIB2 connEstFailCount limit.
     */
    void CompleteRetryRach(uint8_t connEstFailCountLimit)
    {
        rrc->GetNrUeRrcSapProvider()->RecvSystemInformation(MakeSib2(connEstFailCountLimit));
        AdvanceSlots(1); // Let ScheduleNow RACH preamble run before RAR arrives
        DeliverRar(UE_RNTI);
        AdvanceSlots(2);
    }

    /**
     * Deliver one scheduler-generated DL DCI + PDSCH burst in the current UE slot and step to
     * the next slot.
     *
     * @param dci Scheduler-generated DL DATA DCI.
     * @param sinrDb Per-RB SINR in dB.
     */
    void StepDlProbeSlot(const std::shared_ptr<DciInfoElementTdma>& dci, double sinrDb)
    {
        const uint32_t slotIdx = nextSlotIdx++;
        const Time tSlot = MilliSeconds(slotIdx);
        const Time symPeriod = uePhy->GetSymbolPeriod();

        Ptr<NrDlDciMessage> dciMsg = Create<NrDlDciMessage>(dci);
        dciMsg->SetKDelay(0);
        dciMsg->SetK1Delay(2);
        Simulator::Schedule(tSlot + MicroSeconds(20) - Simulator::Now(),
                            &NrUePhy::PhyCtrlMessagesReceived,
                            uePhy,
                            dciMsg);

        Ptr<Packet> pkt = Create<Packet>(100);
        pkt->AddPacketTag(NrRadioBearerTag(dci->m_rnti, LCID, 100));
        Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
        pb->AddPacket(pkt);

        auto params = Create<NrSpectrumSignalParametersDataFrame>();
        params->duration = symPeriod * dci->m_numSym - MicroSeconds(20);
        params->psd = Create<SpectrumValue>(uePhy->GetSpectrumModel());
        *(params->psd) = std::pow(10.0, sinrDb / 10.0);
        params->cellId = uePhy->GetCellId();
        params->rnti = dci->m_rnti;
        params->packetBurst = pb;

        const Time rxStart = tSlot + symPeriod * dci->m_symStart + MicroSeconds(5);
        Simulator::Schedule(rxStart - Simulator::Now(),
                            &NrSpectrumPhy::StartRx,
                            ueSpecPhy,
                            params);

        const Time nextPause = MilliSeconds(slotIdx + 1) + MicroSeconds(10);
        Simulator::Stop(nextPause - Simulator::Now());
        Simulator::Run();
    }
};

/**
 * @ingroup tests
 * @brief Verify protocol-level 1-bit toggling NDI missed-initial-TX recovery (DL, UL, BSR-only
 *        UL, blind HARQ, HD-FDD suppression, DCI-level flush with 1-bit wrap-around) AND
 *        NrHarqPhy lifecycle flush on UE HO, RLF, RRC Release, Reject, Timeout, and gNB
 *        DoRemoveUe/DoAddUe + same-slot UlData guard (3GPP TS 38.321 Sec. 5.3.2.2, 5.4.2.2, 5.12).
 */
class NrHarqPhyNdiToggleAndLifecycleFlushTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrHarqPhyNdiToggleAndLifecycleFlushTestCase()
        : TestCase("1-bit toggling NDI missed-initial-TX recovery and NrHarqPhy lifecycle flush "
                   "across UE HO, RLF, Release, Reject, Timeout, and gNB DoRemoveUe, DoAddUe, "
                   "and UlData guard (3GPP TS 38.321 Sec. 5.3.2.2, 5.4.2.2, 5.12)")
    {
    }

  private:
    /**
     * Sub-test 1: DL missed initial TX (DL_DCI dropped) must recover TB #2 on Retx #1 (even with
     * identical Packet::GetUid()), suppress TB #2 Retx #2 (even with fresh Packet::GetUid()), and
     * emit NACK (not false ACK) when TB #3 Retx #1 arrives in deep fade (TBLER == 1.0).
     */
    void RunDlMissedInitialTxRecoveryAndAntiOracle()
    {
        HarqNdiDlSchedulerPhyRig rig(1, 3, false, 0, false);

        // TB #1 initial TX on PID 0 -> decode at high SINR.
        auto dci1 = rig.ScheduleDlSlot({}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci1, nullptr, "DL TB #1 initial DCI must be scheduled");
        const uint8_t pid = dci1->m_harqProcess;
        const auto pts = CalibrateHarqNdiSinrPoints(rig.dlPhy->GetSpectrumModel(),
                                                    rig.dlPhy->GetRbNum(),
                                                    dci1->m_tbSize,
                                                    dci1->m_mcs);
        NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "DL NrEesmIrT1 SINR calibration failed");

        Ptr<Packet> pkt1 = Create<Packet>(100);
        pkt1->AddPacketTag(NrRadioBearerTag(HarqNdiDlSchedulerPhyRig::UE_RNTI,
                                            HarqNdiDlSchedulerPhyRig::LCID,
                                            100));
        rig.StepDlSlot(dci1, true, true, pts.highDb, pkt1->Copy());
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 1u, "DL TB #1 must be delivered once");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size(), 1u, "DL TB #1 must emit ACK");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                              DlHarqInfo::ACK,
                              "DL TB #1 must emit ACK");

        // ACK TB #1 so scheduler reuses the exact same HARQ process for TB #2.
        auto dci2Init =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, true, 0)}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci2Init, nullptr, "DL TB #2 initial DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(+dci2Init->m_harqProcess,
                              +pid,
                              "DL TB #2 must reuse the same HARQ process ID");

        // DROP TB #2 initial TX completely (DL_DCI + burst never reach UE).
        rig.StepDlSlot(dci2Init, false, false, pts.highDb);

        // NACK TB #2 -> scheduler issues TB #2 Retx #1 (legacy m_ndi == 0, toggled 1-bit NDI).
        auto dci2Retx1 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
        NS_TEST_ASSERT_MSG_NE(dci2Retx1, nullptr, "DL TB #2 Retx #1 DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(+dci2Retx1->m_harqProcess, +pid, "Retx #1 must keep PID");
        NS_TEST_ASSERT_MSG_EQ(+dci2Retx1->m_ndi, 0, "Legacy m_ndi on Retx #1 remains 0");

        // Deliver TB #2 Retx #1 using pkt1->Copy() (identical Packet::GetUid() as TB #1 to reject
        // any illegal Packet::GetUid() live-oracle shortcut).
        const std::size_t emCallsBefore = rig.spyEm->GetCalls().size();
        rig.StepDlSlot(dci2Retx1, true, true, pts.highDb, pkt1->Copy());
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredPackets,
            2u,
            "DL TB #2 Retx #1 after missed initial TX must NOT be falsely suppressed by stale "
            "TB #1 decoded state (TS 38.321 Sec. 5.3.2.2)");
        NS_TEST_EXPECT_MSG_EQ(
            rig.spyEm->GetCalls().size(),
            emCallsBefore + 1,
            "DL TB #2 Retx #1 must run NrErrorModel after NDI toggle flush");
        if (rig.spyEm->GetCalls().size() > emCallsBefore)
        {
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  0u,
                                  "DL TB #2 Retx #1 must decode with empty soft buffer");
        }
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size(), 2u, "DL TB #2 Retx #1 must emit fb");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                              DlHarqInfo::ACK,
                              "Decoded DL TB #2 Retx #1 must emit ACK");

        // Suppose gNB missed the ACK and sends TB #2 Retx #2 (untoggled NDI vs TB #2 Retx #1).
        // Use a brand-new Packet (distinct UID) to confirm dedup is driven strictly by NDI, not
        // Packet::GetUid().
        auto dci2Retx2 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 1)}, 0);
        NS_TEST_ASSERT_MSG_NE(dci2Retx2, nullptr, "DL TB #2 Retx #2 DCI must be scheduled");
        const std::size_t emCallsBeforeDup = rig.spyEm->GetCalls().size();
        const uint32_t deliveredBeforeDup = rig.deliveredPackets;
        rig.StepDlSlot(dci2Retx2, true, true, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredPackets,
            deliveredBeforeDup,
            "Untoggled DL TB #2 Retx #2 of already-decoded TB #2 must remain suppressed");
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emCallsBeforeDup,
                              "Duplicate DL TB #2 Retx #2 must short-circuit before NrErrorModel");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                              DlHarqInfo::ACK,
                              "Suppressed duplicate DL TB #2 Retx #2 must still ACK");

        // ACK TB #2, schedule TB #3 on same PID, DROP TB #3 initial TX, then deliver TB #3
        // Retx #1 in deep fade (TBLER == 1.0): MUST emit NACK (NOT false ACK!), then recover
        // on TB #3 Retx #2.
        auto dci3Init =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, true, 2)}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci3Init, nullptr, "DL TB #3 initial DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(+dci3Init->m_harqProcess, +pid, "DL TB #3 must reuse PID");
        rig.StepDlSlot(dci3Init, false, false, pts.highDb);

        auto dci3Retx1 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
        NS_TEST_ASSERT_MSG_NE(dci3Retx1, nullptr, "DL TB #3 Retx #1 DCI must be scheduled");
        const std::size_t emCallsBeforeFade = rig.spyEm->GetCalls().size();
        const uint32_t deliveredBeforeFade = rig.deliveredPackets;
        rig.StepDlSlot(dci3Retx1, true, true, pts.deepFadeDb, pkt1->Copy());
        NS_TEST_EXPECT_MSG_EQ(
            rig.dlHarqFeedbacks.back().m_harqStatus,
            DlHarqInfo::NACK,
            "Deep-fade TBLER=1.0 DL TB #3 Retx #1 after missed initial TX must emit NACK, "
            "NOT false ACK (TS 38.321 Sec. 5.3.2.2)");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              deliveredBeforeFade,
                              "Deep-fade DL TB #3 Retx #1 must deliver 0 packets");
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emCallsBeforeFade + 1,
                              "Deep-fade DL TB #3 Retx #1 must evaluate NrErrorModel");
        if (rig.spyEm->GetCalls().size() > emCallsBeforeFade)
        {
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  0u,
                                  "Deep-fade DL TB #3 Retx #1 must start with empty soft buffer");
        }

        // Feed real NACK to scheduler -> TB #3 Retx #2 at highDb recovers TB #3 cleanly.
        auto dci3Retx2 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 1)}, 0);
        NS_TEST_ASSERT_MSG_NE(dci3Retx2, nullptr, "DL TB #3 Retx #2 DCI must be scheduled");
        rig.StepDlSlot(dci3Retx2, true, true, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              deliveredBeforeFade + 1,
                              "DL TB #3 Retx #2 must deliver TB #3 after NACK recovery");
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                              DlHarqInfo::ACK,
                              "Recovered DL TB #3 Retx #2 must emit ACK");
        if (!rig.spyEm->GetCalls().empty())
        {
            NS_TEST_EXPECT_MSG_EQ(
                rig.spyEm->GetCalls().back().historySize,
                1u,
                "DL TB #3 Retx #2 must combine with TB #3 Retx #1 soft buffer only");
        }
    }

    /**
     * Sub-test 2: When DL TB #1 exhausts max retx undecoded (leaving stale soft-combining
     * history) and TB #2 initial TX is missed, TB #2 Retx #1 must NOT soft-combine against
     * TB #1's stale history, while TB #2 Retx #2 must combine with TB #2 Retx #1 only.
     */
    void RunDlMissedInitialTxStaleHistoryNotPoisoned()
    {
        // Part A: TB #1 exhausts MaxHarqReTx=1 at fail2Pass3Db (2 stale entries in m_dlHistory).
        // Without NDI-toggle flush, TB #2 Retx #1 at fail2Pass3Db combines to 3-TX TBLER==0.0 and
        // falsely decodes + emits false ACK!
        {
            HarqNdiDlSchedulerPhyRig rig(1, 1, false, 0, false);

            auto dci1Init = rig.ScheduleDlSlot({}, 50000);
            NS_TEST_ASSERT_MSG_NE(dci1Init, nullptr, "DL TB #1 initial DCI must be scheduled");
            const uint8_t pid = dci1Init->m_harqProcess;
            const auto pts = CalibrateHarqNdiSinrPoints(rig.dlPhy->GetSpectrumModel(),
                                                        rig.dlPhy->GetRbNum(),
                                                        dci1Init->m_tbSize,
                                                        dci1Init->m_mcs);
            NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "DL NrEesmIrT1 SINR calibration failed");

            rig.StepDlSlot(dci1Init, true, true, pts.fail2Pass3Db);
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 0u, "TB #1 attempt 1 must fail");
            NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                                  DlHarqInfo::NACK,
                                  "TB #1 attempt 1 must emit NACK");

            auto dci1Retx1 =
                rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
            NS_TEST_ASSERT_MSG_NE(dci1Retx1, nullptr, "TB #1 retx 1 must be scheduled");
            rig.StepDlSlot(dci1Retx1, true, true, pts.fail2Pass3Db);
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 0u, "TB #1 retx 1 must fail");

            // Final NACK exhausts MaxHarqReTx=1 -> scheduler frees PID 0 for TB #2 (toggled NDI).
            auto dci2Init =
                rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 1)}, 50000);
            NS_TEST_ASSERT_MSG_NE(dci2Init, nullptr, "TB #2 initial DCI must be scheduled");
            NS_TEST_ASSERT_MSG_EQ(+dci2Init->m_harqProcess, +pid, "TB #2 must reuse PID");
            rig.StepDlSlot(dci2Init, false, false, pts.highDb);

            auto dci2Retx1 =
                rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
            NS_TEST_ASSERT_MSG_NE(dci2Retx1, nullptr, "TB #2 Retx #1 must be scheduled");
            rig.StepDlSlot(dci2Retx1, true, true, pts.fail2Pass3Db);
            NS_TEST_EXPECT_MSG_EQ(
                rig.spyEm->GetCalls().back().historySize,
                0u,
                "TB #2 Retx #1 with toggled NDI must flush TB #1's stale soft-combining history "
                "(TS 38.321 Sec. 5.3.2.2)");
            NS_TEST_EXPECT_MSG_EQ(
                rig.deliveredPackets,
                0u,
                "Single fail2Pass3Db reception of TB #2 must NOT falsely decode via stale TB #1 "
                "soft-combining buffer");
            NS_TEST_EXPECT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                                  DlHarqInfo::NACK,
                                  "Uncombined fail2Pass3Db TB #2 Retx #1 must emit NACK");
        }

        // Part B: Verify TB #2 Retx #2 still soft-combines cleanly with TB #2 Retx #1 (history=1)
        // after TB #1 left stale history in m_dlHistory.
        {
            HarqNdiDlSchedulerPhyRig rig(1, 2, false, 0, false);

            auto dci1Init = rig.ScheduleDlSlot({}, 50000);
            NS_TEST_ASSERT_MSG_NE(dci1Init, nullptr, "DL TB #1 initial DCI expected");
            const uint8_t pid = dci1Init->m_harqProcess;
            const auto pts = CalibrateHarqNdiSinrPoints(rig.dlPhy->GetSpectrumModel(),
                                                        rig.dlPhy->GetRbNum(),
                                                        dci1Init->m_tbSize,
                                                        dci1Init->m_mcs);
            NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "DL NrEesmIrT1 SINR calibration failed");

            rig.StepDlSlot(dci1Init, true, true, pts.deepFadeDb);
            auto dci1Retx1 =
                rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
            rig.StepDlSlot(dci1Retx1, true, true, pts.deepFadeDb);
            auto dci1Retx2 =
                rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 1)}, 0);
            rig.StepDlSlot(dci1Retx2, true, true, pts.deepFadeDb);
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 0u, "TB #1 fails all 3 attempts");

            auto dci2Init =
                rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 2)}, 50000);
            rig.StepDlSlot(dci2Init, false, false, pts.highDb);

            auto dci2Retx1 =
                rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
            rig.StepDlSlot(dci2Retx1, true, true, pts.fail1Pass2Db);
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  0u,
                                  "TB #2 Retx #1 must start with flushed empty soft buffer");
            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets, 0u, "TB #2 Retx #1 alone must fail");

            auto dci2Retx2 =
                rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 1)}, 0);
            rig.StepDlSlot(dci2Retx2, true, true, pts.fail1Pass2Db);
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  1u,
                                  "TB #2 Retx #2 must soft-combine with TB #2 Retx #1 only");
            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  1u,
                                  "TB #2 Retx #2 must decode after clean 2-TX IR combining");
            NS_TEST_EXPECT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                                  DlHarqInfo::ACK,
                                  "Decoded TB #2 Retx #2 must emit ACK");
        }
    }

    /**
     * Sub-test 3: NTN blind HARQ (DisableDlHarqFeedback=true, BlindHarqRetxCount=2) missed
     * initial TX of TB #2 must recover via blind repetitions 1 and 2 with zero HARQ feedback.
     */
    void RunDlBlindHarqMissedInitialTxRecovery()
    {
        HarqNdiDlSchedulerPhyRig rig(1, 3, true, 2, false);

        // TB #1 initial TX + 2 blind repetitions (auto-queued by scheduler).
        auto dci1Init = rig.ScheduleDlSlot({}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci1Init, nullptr, "Blind HARQ TB #1 initial DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(dci1Init->m_harqFeedbackDisabled,
                              true,
                              "Blind HARQ TB #1 must carry harqFeedbackDisabled=true");
        const uint8_t pid = dci1Init->m_harqProcess;
        const auto pts = CalibrateHarqNdiSinrPoints(rig.dlPhy->GetSpectrumModel(),
                                                    rig.dlPhy->GetRbNum(),
                                                    dci1Init->m_tbSize,
                                                    dci1Init->m_mcs);
        NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "Blind HARQ SINR calibration failed");

        rig.StepDlSlot(dci1Init, true, true, pts.highDb);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 1u, "Blind HARQ TB #1 must decode once");

        auto dci1Blind1 = rig.ScheduleDlSlot({}, 0);
        NS_TEST_ASSERT_MSG_NE(dci1Blind1, nullptr, "TB #1 blind retx 1 must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(+dci1Blind1->m_ndi, 0, "Blind retx 1 legacy m_ndi == 0");
        rig.StepDlSlot(dci1Blind1, true, true, pts.highDb);

        auto dci1Blind2 = rig.ScheduleDlSlot({}, 0);
        NS_TEST_ASSERT_MSG_NE(dci1Blind2, nullptr, "TB #1 blind retx 2 must be scheduled");
        rig.StepDlSlot(dci1Blind2, true, true, pts.highDb);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              1u,
                              "TB #1 blind repetitions must remain duplicate-suppressed");

        // TB #2 initial TX on same PID (toggled NDI) -> DROPPED!
        auto dci2Init = rig.ScheduleDlSlot({}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci2Init, nullptr, "Blind HARQ TB #2 initial DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(+dci2Init->m_harqProcess, +pid, "TB #2 must reuse PID");
        NS_TEST_ASSERT_MSG_EQ(+dci2Init->m_ndi, 1, "TB #2 initial TX legacy m_ndi == 1");
        rig.StepDlSlot(dci2Init, false, false, pts.highDb);

        // Blind retx 1 at fail1Pass2Db -> toggled NDI clears TB #1 decoded flag, fails once,
        // populates soft buffer; blind retx 2 at fail1Pass2Db -> soft-combines and delivers TB #2.
        auto dci2Blind1 = rig.ScheduleDlSlot({}, 0);
        NS_TEST_ASSERT_MSG_NE(dci2Blind1, nullptr, "TB #2 blind retx 1 must be scheduled");
        const std::size_t emBeforeB1 = rig.spyEm->GetCalls().size();
        rig.StepDlSlot(dci2Blind1, true, true, pts.fail1Pass2Db);
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeB1 + 1,
                              "TB #2 blind retx 1 must NOT be suppressed by stale TB #1");
        if (rig.spyEm->GetCalls().size() > emBeforeB1)
        {
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  0u,
                                  "TB #2 blind retx 1 must start with empty soft buffer");
        }
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              1u,
                              "Single fail1Pass2Db blind retx 1 must fail before combining");

        auto dci2Blind2 = rig.ScheduleDlSlot({}, 0);
        NS_TEST_ASSERT_MSG_NE(dci2Blind2, nullptr, "TB #2 blind retx 2 must be scheduled");
        rig.StepDlSlot(dci2Blind2, true, true, pts.fail1Pass2Db);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredPackets,
            2u,
            "TB #2 blind retx 2 must soft-combine with blind retx 1 and deliver TB #2 "
            "(TS 38.321 Sec. 5.3.2.2)");
        if (!rig.spyEm->GetCalls().empty())
        {
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  1u,
                                  "TB #2 blind retx 2 must combine with blind retx 1");
        }
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqFeedbacks.size(),
                              0u,
                              "Zero DL HARQ feedback may be emitted when feedback is disabled");
    }

    /**
     * Sub-test 4: DCI-level NDI toggle flush in NrUePhy under HD-FDD DlData() suppression and
     * 1-bit NDI wrap-around (A -> B -> A):
     * - TB #1 (NDI=A) decoded on PID 0.
     * - TB #2 initial TX (NDI=B) DL_DCI dropped.
     * - TB #2 Retx #1 (NDI=B) DL_DCI arrives at NrUePhy::PhyCtrlMessagesReceived(), while its
     *   PDSCH is suppressed by HD-FDD in NrUePhy::DlData() BEFORE AddExpectedTb().
     *   NrUePhy MUST flush NrHarqPhy and advance stored NDI to B at DCI reception time.
     * - TB #2 expires; TB #3 wraps 1-bit NDI back to A (NDI=A). TB #3 initial TX DL_DCI dropped.
     * - TB #3 Retx #1 (NDI=A) arrives cleanly: without the DCI-level flush on TB #2 Retx #1,
     *   stored NDI would remain stuck at A and collide with stale TB #1 decoded state!
     *
     * @param deepFadeSlot10 If true, deliver TB #3 Retx #1 at deepFadeDb (verify NACK vs false
     *        ACK); if false, deliver at highDb (verify TB #3 delivery).
     * @param hdFddSuppressSlot2 If true, suppress Slot 2 PDSCH via HD-FDD before AddExpectedTb()
     *        (verifies DCI-level flush in NrUePhy); if false, drop Slot 2 PDSCH burst in air
     *        after AddExpectedTb().
     */
    void RunDlDciLevelNdiToggleFlushWrapAround(bool deepFadeSlot10, bool hdFddSuppressSlot2)
    {
        HarqNdiDlSchedulerPhyRig rig(1, 1, false, 0, hdFddSuppressSlot2, MicroSeconds(10));

        // Slot 0: TB #1 (NDI = A) decoded cleanly at high SINR.
        auto dci1 = rig.ScheduleDlSlot({}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci1, nullptr, "TB #1 DCI must be scheduled");
        const uint8_t pid = dci1->m_harqProcess;
        const auto pts = CalibrateHarqNdiSinrPoints(rig.dlPhy->GetSpectrumModel(),
                                                    rig.dlPhy->GetRbNum(),
                                                    dci1->m_tbSize,
                                                    dci1->m_mcs);
        NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "HD-FDD DCI-level flush SINR calibration failed");

        rig.StepDlSlot(dci1, true, true, pts.highDb);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 1u, "TB #1 must be decoded");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                              DlHarqInfo::ACK,
                              "TB #1 must emit ACK");

        // Slot 1: TB #2 initial TX (NDI = B != A) -> DL_DCI dropped completely.
        auto dci2Init =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, true, 0)}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci2Init, nullptr, "TB #2 initial DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(+dci2Init->m_harqProcess, +pid, "TB #2 must reuse PID");
        rig.StepDlSlot(dci2Init, false, false, pts.highDb);

        // Slot 2: TB #2 Retx #1 (NDI = B != A) -> DL_DCI received by NrUePhy in symbol 0, while
        // either HD-FDD suppresses NrUePhy::DlData() before AddExpectedTb() or the PDSCH RF burst
        // is completely dropped in air.
        auto dci2Retx1 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
        NS_TEST_ASSERT_MSG_NE(dci2Retx1, nullptr, "TB #2 Retx #1 DCI must be scheduled");
        const std::size_t emBeforeSuppress = rig.spyEm->GetCalls().size();
        const std::size_t fbBeforeSuppress = rig.dlHarqFeedbacks.size();
        rig.StepDlSlot(dci2Retx1,
                       true,
                       hdFddSuppressSlot2,
                       pts.highDb,
                       nullptr,
                       hdFddSuppressSlot2);
        NS_TEST_ASSERT_MSG_EQ(
            rig.spyEm->GetCalls().size(),
            emBeforeSuppress,
            "Precondition: Slot 2 PDSCH must not decode when suppressed or dropped in air");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size(),
                              fbBeforeSuppress,
                              "Precondition: suppressed/dropped Slot 2 PDSCH emits no feedback");
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 1u, "Suppressed/dropped PDSCH delivers 0 pkts");

        // Slot 3: NACK exhausts MaxHarqReTx=1 -> scheduler frees PID 0 and allocates TB #3 whose
        // 1-bit NDI wraps back to A (A -> B -> A). DROP TB #3 initial TX!
        auto dci3Init =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 1)}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci3Init, nullptr, "TB #3 initial DCI must be scheduled");
        NS_TEST_ASSERT_MSG_EQ(+dci3Init->m_harqProcess, +pid, "TB #3 must reuse PID");
        rig.StepDlSlot(dci3Init, false, false, pts.highDb);

        // Slot 4: TB #3 Retx #1 (NDI = A) arrives cleanly without HD-FDD conflict.
        auto dci3Retx1 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
        NS_TEST_ASSERT_MSG_NE(dci3Retx1, nullptr, "TB #3 Retx #1 DCI must be scheduled");
        const std::size_t emBeforeSlot4 = rig.spyEm->GetCalls().size();
        rig.StepDlSlot(dci3Retx1,
                       true,
                       true,
                       deepFadeSlot10 ? pts.deepFadeDb : pts.highDb,
                       nullptr,
                       false);

        NS_TEST_EXPECT_MSG_EQ(
            rig.spyEm->GetCalls().size(),
            emBeforeSlot4 + 1,
            "DCI-level NDI toggle flush in NrUePhy on HD-FDD-suppressed TB #2 Retx #1 must "
            "advance stored NDI (A->B) so wrapped-around TB #3 Retx #1 (NDI=A) is decoded, not "
            "falsely suppressed as stale TB #1 (TS 38.321 Sec. 5.3.2.2)");
        if (deepFadeSlot10)
        {
            NS_TEST_EXPECT_MSG_EQ(
                rig.dlHarqFeedbacks.back().m_harqStatus,
                DlHarqInfo::NACK,
                "Deep-fade wrapped-around TB #3 Retx #1 must emit NACK, not false ACK");
            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  1u,
                                  "Deep-fade wrapped-around TB #3 Retx #1 delivers 0 packets");
        }
        else
        {
            NS_TEST_EXPECT_MSG_EQ(
                rig.deliveredPackets,
                2u,
                "High-SINR wrapped-around TB #3 Retx #1 must deliver TB #3 cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.dlHarqFeedbacks.back().m_harqStatus,
                                  DlHarqInfo::ACK,
                                  "Decoded wrapped-around TB #3 Retx #1 must emit ACK");
        }
    }

    /**
     * Sub-test 4b: Direct HD-FDD DlData() suppression of TB #2 initial TX (DCI arrives in sym 0,
     * PDSCH suppressed in DlData() before AddExpectedTb()), followed by TB #2 Retx #1 recovery.
     */
    void RunDlHdFddInitialTxSuppressionRecovery()
    {
        HarqNdiDlSchedulerPhyRig rig(1, 2, false, 0, true, MicroSeconds(10));

        auto dci1 = rig.ScheduleDlSlot({}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci1, nullptr, "TB #1 DCI must be scheduled");
        const uint8_t pid = dci1->m_harqProcess;
        const auto pts = CalibrateHarqNdiSinrPoints(rig.dlPhy->GetSpectrumModel(),
                                                    rig.dlPhy->GetRbNum(),
                                                    dci1->m_tbSize,
                                                    dci1->m_mcs);
        NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "HD-FDD initial suppression SINR calibration failed");

        rig.StepDlSlot(dci1, true, true, pts.highDb);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 1u, "TB #1 must decode");

        // TB #2 initial TX: DL_DCI received in sym 0, PDSCH suppressed in DlData() by HD-FDD.
        auto dci2Init =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, true, 0)}, 50000);
        NS_TEST_ASSERT_MSG_NE(dci2Init, nullptr, "TB #2 initial DCI must be scheduled");
        const std::size_t emBeforeSup = rig.spyEm->GetCalls().size();
        rig.StepDlSlot(dci2Init, true, true, pts.highDb, nullptr, true);
        NS_TEST_ASSERT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeSup,
                              "Precondition: TB #2 initial PDSCH suppressed by HD-FDD");

        // TB #2 Retx #1 in deep fade must emit NACK (not false ACK), then Retx #2 recovers TB #2.
        auto dci2Retx1 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 0)}, 0);
        NS_TEST_ASSERT_MSG_NE(dci2Retx1, nullptr, "TB #2 Retx #1 DCI must be scheduled");
        rig.StepDlSlot(dci2Retx1, true, true, pts.deepFadeDb, nullptr, false);
        NS_TEST_EXPECT_MSG_EQ(
            rig.dlHarqFeedbacks.back().m_harqStatus,
            DlHarqInfo::NACK,
            "Deep-fade TB #2 Retx #1 after HD-FDD suppressed initial TX must emit NACK");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets, 1u, "Deep-fade Retx #1 delivers 0 packets");

        auto dci2Retx2 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pid, false, 1)}, 0);
        NS_TEST_ASSERT_MSG_NE(dci2Retx2, nullptr, "TB #2 Retx #2 DCI must be scheduled");
        rig.StepDlSlot(dci2Retx2, true, true, pts.highDb, nullptr, false);
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              2u,
                              "TB #2 Retx #2 must recover TB #2 after HD-FDD suppressed initial TX");
    }

    /**
     * Sub-test 5: UL missed initial TX recovery through real NrMacSchedulerTdmaRR -> NrGnbPhy ->
     * NrSpectrumPhy, covering:
     * - UL DATA TB missed initial TX -> deep-fade TBLER=1.0 NotOk (not false Ok) -> Retx #2
     *   recovery (with anti-oracle same-UID check).
     * - BSR-only UL TB (bootstrap SR grant) missed initial TX -> Retx #1 delivers SHORT_BSR.
     * - Untoggled BSR-only UL Retx #2 carrying a brand-new Packet UID (mirroring
     *   NrUeMac::SendBufferStatusReport) remains duplicate-suppressed (anti-oracle check).
     * - BSR-only UL TB missed initial TX at deep-fade TBLER=1.0 emits NotOk (not false Ok).
     * - UL Way 2 (gNB armed initial TX, UE missed UL_DCI -> empty initial slot) recovers cleanly.
     * - UL blind HARQ (DisableUlHarqFeedback=true, BlindHarqRetxCount=2) missed initial TX
     *   recovers via blind repetitions with zero UL HARQ feedback.
     */
    void RunUlMissedInitialTxAndBsrOnlyRecovery()
    {
        const uint16_t rnti = 5;

        // Part A & B: Feedback-enabled UL DATA + BSR-only UL TBs.
        {
            HarqNdiUlSchedulerPhyRig rig(1, 3, false, 0, {rnti}, true);

            // UL TB #1 initial TX decoded at high SINR.
            auto [alloc1, dci1] = rig.ScheduleUlSlot(rnti, {}, 20, false);
            NS_TEST_ASSERT_MSG_NE(dci1, nullptr, "UL TB #1 initial DCI must be scheduled");
            const uint8_t pid = dci1->m_harqProcess;
            const auto pts = CalibrateHarqNdiSinrPoints(rig.gnbPhy->GetSpectrumModel(),
                                                        rig.gnbPhy->GetRbNum(),
                                                        dci1->m_tbSize,
                                                        dci1->m_mcs);
            NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "UL NrEesmIrT1 SINR calibration failed");

            Ptr<Packet> pkt1 = Create<Packet>(100);
            pkt1->AddPacketTag(
                NrRadioBearerTag(rnti, HarqNdiUlSchedulerPhyRig::LCID, pkt1->GetSize()));
            rig.StepUlSlot(alloc1, dci1, true, true, pts.highDb, false, pkt1->Copy());
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 1u, "UL TB #1 must be delivered");
            NS_TEST_ASSERT_MSG_EQ(rig.ulHarqFeedbacks.back().m_receptionStatus,
                                  UlHarqInfo::Ok,
                                  "UL TB #1 must emit UlHarqInfo::Ok");

            // UL TB #2 initial TX on same PID -> MISSED (gNB did not arm slot, no burst).
            auto [alloc2Init, dci2Init] =
                rig.ScheduleUlSlot(rnti, {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, true, 0)},
                                   20,
                                   false);
            NS_TEST_ASSERT_MSG_NE(dci2Init, nullptr, "UL TB #2 initial DCI must be scheduled");
            NS_TEST_ASSERT_MSG_EQ(+dci2Init->m_harqProcess, +pid, "UL TB #2 must reuse PID");
            rig.StepUlSlot(alloc2Init, dci2Init, false, false, pts.highDb);

            // UL TB #2 Retx #1 (toggled NDI, legacy m_ndi=0) at deepFadeDb (TBLER=1.0) using
            // pkt1->Copy() (same UID anti-oracle): MUST emit NotOk, NOT false Ok!
            auto [alloc2Retx1, dci2Retx1] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, false, 0)},
                0,
                false);
            NS_TEST_ASSERT_MSG_NE(dci2Retx1, nullptr, "UL TB #2 Retx #1 must be scheduled");
            const std::size_t emBeforeFade = rig.spyEm->GetCalls().size();
            rig.StepUlSlot(alloc2Retx1, dci2Retx1, true, true, pts.deepFadeDb, false, pkt1->Copy());
            NS_TEST_EXPECT_MSG_EQ(
                rig.ulHarqFeedbacks.back().m_receptionStatus,
                UlHarqInfo::NotOk,
                "Deep-fade TBLER=1.0 UL TB #2 Retx #1 after missed initial TX must emit NotOk, "
                "NOT false Ok (TS 38.321 Sec. 5.4.2.2)");
            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  1u,
                                  "Deep-fade UL TB #2 Retx #1 must deliver 0 packets");
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                                  emBeforeFade + 1,
                                  "Deep-fade UL TB #2 Retx #1 must evaluate NrErrorModel");
            if (rig.spyEm->GetCalls().size() > emBeforeFade)
            {
                NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                      0u,
                                      "UL TB #2 Retx #1 must start with empty soft buffer");
            }

            // UL TB #2 Retx #2 at highDb recovers TB #2 cleanly.
            auto [alloc2Retx2, dci2Retx2] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, false, 1)},
                0,
                false);
            NS_TEST_ASSERT_MSG_NE(dci2Retx2, nullptr, "UL TB #2 Retx #2 must be scheduled");
            rig.StepUlSlot(alloc2Retx2, dci2Retx2, true, true, pts.highDb);
            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                                  2u,
                                  "UL TB #2 Retx #2 must deliver TB #2 cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.ulHarqFeedbacks.back().m_receptionStatus,
                                  UlHarqInfo::Ok,
                                  "Decoded UL TB #2 Retx #2 must emit Ok");

            // Part B: BSR-only UL TB #3 (via SR bootstrap grant) missed initial TX -> Retx #1
            // must deliver SHORT_BSR, while untoggled Retx #2 with a brand-new Packet UID must
            // remain suppressed!
            auto [alloc3Init, dci3Init] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, true, 2)},
                0,
                true);
            NS_TEST_ASSERT_MSG_NE(dci3Init, nullptr, "SR bootstrap UL TB #3 DCI must be scheduled");
            NS_TEST_ASSERT_MSG_EQ(+dci3Init->m_harqProcess, +pid, "UL TB #3 must reuse PID");
            rig.StepUlSlot(alloc3Init, dci3Init, false, false, pts.highDb, true);

            auto [alloc3Retx1, dci3Retx1] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, false, 0)},
                0,
                false);
            NS_TEST_ASSERT_MSG_NE(dci3Retx1, nullptr, "BSR-only UL TB #3 Retx #1 must be scheduled");
            const std::size_t emBeforeBsr = rig.spyEm->GetCalls().size();
            rig.StepUlSlot(alloc3Retx1, dci3Retx1, true, true, pts.highDb, true);
            NS_TEST_EXPECT_MSG_EQ(
                rig.bsrDeliveredCount,
                1u,
                "BSR-only UL TB #3 Retx #1 after missed initial TX must NOT be falsely suppressed "
                "(TS 38.321 Sec. 5.4.2.2)");
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                                  emBeforeBsr + 1,
                                  "BSR-only UL TB #3 Retx #1 must run NrErrorModel");
            NS_TEST_EXPECT_MSG_EQ(rig.ulHarqFeedbacks.back().m_receptionStatus,
                                  UlHarqInfo::Ok,
                                  "Decoded BSR-only UL TB #3 Retx #1 must emit Ok");

            // Untoggled Retx #2 of the SAME BSR-only UL TB #3 carrying a brand-new Packet UID
            // (exact NrUeMac::SendBufferStatusReport behavior): MUST remain duplicate-suppressed!
            auto [alloc3Retx2, dci3Retx2] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, false, 1)},
                0,
                false);
            NS_TEST_ASSERT_MSG_NE(dci3Retx2, nullptr, "BSR-only UL TB #3 Retx #2 must be scheduled");
            const std::size_t emBeforeBsrDup = rig.spyEm->GetCalls().size();
            const uint32_t bsrBeforeDup = rig.bsrDeliveredCount;
            rig.StepUlSlot(alloc3Retx2, dci3Retx2, true, true, pts.highDb, true);
            NS_TEST_EXPECT_MSG_EQ(
                rig.bsrDeliveredCount,
                bsrBeforeDup,
                "Untoggled BSR-only UL Retx #2 with a fresh Packet UID must remain suppressed "
                "(rejects illegal Packet::GetUid() oracle)");
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                                  emBeforeBsrDup,
                                  "Duplicate BSR-only UL Retx #2 must short-circuit before EM");

            // BSR-only UL TB #4 missed initial TX + deep-fade Retx #1 -> MUST emit NotOk!
            auto [alloc4Init, dci4Init] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, true, 2)},
                0,
                true);
            NS_TEST_ASSERT_MSG_NE(dci4Init, nullptr, "BSR-only UL TB #4 initial DCI expected");
            rig.StepUlSlot(alloc4Init, dci4Init, false, false, pts.highDb, true);

            auto [alloc4Retx1, dci4Retx1] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, false, 0)},
                0,
                false);
            NS_TEST_ASSERT_MSG_NE(dci4Retx1, nullptr, "BSR-only UL TB #4 Retx #1 expected");
            rig.StepUlSlot(alloc4Retx1, dci4Retx1, true, true, pts.deepFadeDb, true);
            NS_TEST_EXPECT_MSG_EQ(
                rig.ulHarqFeedbacks.back().m_receptionStatus,
                UlHarqInfo::NotOk,
                "Deep-fade BSR-only UL TB #4 Retx #1 must emit NotOk, NOT false Ok");
            NS_TEST_EXPECT_MSG_EQ(rig.bsrDeliveredCount,
                                  bsrBeforeDup,
                                  "Deep-fade BSR-only UL TB #4 Retx #1 must deliver 0 BSRs");

            // Way 2 non-regression: gNB arms TB #5 initial TX, UE misses UL_DCI (no burst),
            // then TB #5 Retx #1 arrives cleanly and delivers.
            auto [alloc5Init, dci5Init] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, true, 1)},
                20,
                false);
            NS_TEST_ASSERT_MSG_NE(dci5Init, nullptr, "UL TB #5 initial DCI expected");
            rig.StepUlSlot(alloc5Init, dci5Init, true, false, pts.highDb);

            auto [alloc5Retx1, dci5Retx1] = rig.ScheduleUlSlot(
                rnti,
                {HarqNdiUlSchedulerPhyRig::MakeUlFb(rnti, pid, false, 0)},
                0,
                false);
            NS_TEST_ASSERT_MSG_NE(dci5Retx1, nullptr, "UL TB #5 Retx #1 expected");
            const uint32_t deliveredBefore5 = rig.deliveredPackets;
            rig.StepUlSlot(alloc5Retx1, dci5Retx1, true, true, pts.highDb);
            NS_TEST_EXPECT_MSG_EQ(
                rig.deliveredPackets,
                deliveredBefore5 + 1,
                "UL TB #5 Retx #1 after armed empty initial TX slot must deliver cleanly");
        }

        // Part C: UL blind HARQ (DisableUlHarqFeedback=true, BlindHarqRetxCount=2) missed
        // initial TX recovery with zero UL HARQ feedback.
        {
            HarqNdiUlSchedulerPhyRig rig(1, 3, true, 2, {rnti}, true);

            auto [alloc1, dci1] = rig.ScheduleUlSlot(rnti, {}, 20, false);
            NS_TEST_ASSERT_MSG_NE(dci1, nullptr, "UL blind HARQ TB #1 initial DCI expected");
            const auto pts = CalibrateHarqNdiSinrPoints(rig.gnbPhy->GetSpectrumModel(),
                                                        rig.gnbPhy->GetRbNum(),
                                                        dci1->m_tbSize,
                                                        dci1->m_mcs);
            NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "UL blind HARQ SINR calibration failed");

            rig.StepUlSlot(alloc1, dci1, true, true, pts.highDb);
            auto [alloc1B1, dci1B1] = rig.ScheduleUlSlot(rnti, {}, 0, false);
            rig.StepUlSlot(alloc1B1, dci1B1, true, true, pts.highDb);
            auto [alloc1B2, dci1B2] = rig.ScheduleUlSlot(rnti, {}, 0, false);
            rig.StepUlSlot(alloc1B2, dci1B2, true, true, pts.highDb);
            NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 1u, "UL blind TB #1 delivered once");

            // TB #2 initial TX missed -> blind retx 1 & 2 at fail1Pass2Db must soft-combine and
            // deliver TB #2 cleanly with zero UL HARQ feedback.
            auto [alloc2Init, dci2Init] = rig.ScheduleUlSlot(rnti, {}, 20, false);
            NS_TEST_ASSERT_MSG_NE(dci2Init, nullptr, "UL blind TB #2 initial DCI expected");
            rig.StepUlSlot(alloc2Init, dci2Init, false, false, pts.highDb);

            auto [alloc2B1, dci2B1] = rig.ScheduleUlSlot(rnti, {}, 0, false);
            NS_TEST_ASSERT_MSG_NE(dci2B1, nullptr, "UL blind TB #2 retx 1 expected");
            const std::size_t emBeforeB1 = rig.spyEm->GetCalls().size();
            rig.StepUlSlot(alloc2B1, dci2B1, true, true, pts.fail1Pass2Db);
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                                  emBeforeB1 + 1,
                                  "UL blind TB #2 retx 1 must NOT be falsely suppressed");
            NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets, 1u, "Single fail1Pass2Db must fail");

            auto [alloc2B2, dci2B2] = rig.ScheduleUlSlot(rnti, {}, 0, false);
            NS_TEST_ASSERT_MSG_NE(dci2B2, nullptr, "UL blind TB #2 retx 2 expected");
            rig.StepUlSlot(alloc2B2, dci2B2, true, true, pts.fail1Pass2Db);
            NS_TEST_EXPECT_MSG_EQ(
                rig.deliveredPackets,
                2u,
                "UL blind TB #2 retx 2 must soft-combine and deliver TB #2 cleanly");
            NS_TEST_EXPECT_MSG_EQ(rig.ulHarqFeedbacks.size(),
                                  0u,
                                  "Zero UL HARQ feedback may be emitted when feedback is disabled");
        }
    }

    /**
     * Sub-test 6: Per-PID NDI toggle isolation across multiple active HARQ processes (toggling
     * PID A must not disturb PID B's decoded/NDI state).
     */
    void RunMultiPidToggleIsolation()
    {
        HarqNdiDlSchedulerPhyRig rig(4, 3, false, 0, false);

        auto dciA1 = rig.ScheduleDlSlot({}, 50000);
        auto dciB1 = rig.ScheduleDlSlot({}, 50000);
        NS_TEST_ASSERT_MSG_NE(dciA1, nullptr, "PID A TB #1 DCI expected");
        NS_TEST_ASSERT_MSG_NE(dciB1, nullptr, "PID B TB #1 DCI expected");
        const uint8_t pidA = dciA1->m_harqProcess;
        const uint8_t pidB = dciB1->m_harqProcess;
        NS_TEST_ASSERT_MSG_NE(+pidA, +pidB, "PID A and PID B must be distinct");

        const auto pts = CalibrateHarqNdiSinrPoints(rig.dlPhy->GetSpectrumModel(),
                                                    rig.dlPhy->GetRbNum(),
                                                    dciA1->m_tbSize,
                                                    dciA1->m_mcs);
        NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "Multi-PID SINR calibration failed");

        rig.StepDlSlot(dciA1, true, true, pts.highDb);
        rig.StepDlSlot(dciB1, true, true, pts.highDb);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets, 2u, "Both PID A and PID B TB #1 decoded");

        // ACK PID A and keep PID B NACKed (retx of already-decoded PID B TB #1), while PID A
        // gets a new TB #2 whose initial TX is dropped.
        auto dciBRetx1 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pidA, true, 0),
                                HarqNdiDlSchedulerPhyRig::MakeDlFb(pidB, false, 0)},
                               0);
        NS_TEST_ASSERT_MSG_NE(dciBRetx1, nullptr, "PID B Retx #1 expected");
        NS_TEST_ASSERT_MSG_EQ(+dciBRetx1->m_harqProcess, +pidB, "Retx must target PID B");

        auto dciA2Init = rig.ScheduleDlSlot({}, 50000);
        NS_TEST_ASSERT_MSG_NE(dciA2Init, nullptr, "PID A TB #2 initial DCI expected");
        NS_TEST_ASSERT_MSG_EQ(+dciA2Init->m_harqProcess, +pidA, "TB #2 must reuse freed PID A");
        // Drop PID A TB #2 initial TX.
        rig.StepDlSlot(dciA2Init, false, false, pts.highDb);

        auto dciA2Retx1 =
            rig.ScheduleDlSlot({HarqNdiDlSchedulerPhyRig::MakeDlFb(pidA, false, 0)}, 0);
        NS_TEST_ASSERT_MSG_NE(dciA2Retx1, nullptr, "PID A TB #2 Retx #1 expected");
        NS_TEST_ASSERT_MSG_EQ(+dciA2Retx1->m_harqProcess, +pidA, "Retx #1 must target PID A");

        // Deliver PID A TB #2 Retx #1 (toggled) -> MUST decode; deliver PID B TB #1 Retx #1
        // (untoggled) -> MUST stay duplicate-suppressed!
        rig.StepDlSlot(dciA2Retx1, true, true, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              3u,
                              "Toggled PID A TB #2 Retx #1 must deliver TB #2");

        const uint32_t deliveredBeforeB = rig.deliveredPackets;
        rig.StepDlSlot(dciBRetx1, true, true, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredPackets,
            deliveredBeforeB,
            "Toggling PID A must NOT clear PID B's duplicate-suppression state");
    }

    /**
     * Captured 3-PID set of DL initial/retx DCIs generated by a fresh scheduler instance so
     * post-lifecycle target-cell Retx #1 DCIs carry the exact same initial NDI toggle bit as
     * pre-lifecycle source-cell TBs (ensuring NDI toggle cannot mask a missing lifecycle flush).
     */
    struct ThreePidDlDcis
    {
        uint8_t pidA{0};                                  ///< Decoded -> highDb delivery probe
        uint8_t pidB{0};                                  ///< 1x history -> fail1Pass2Db probe
        uint8_t pidC{0};                                  ///< Decoded -> deepFadeDb NACK probe
        std::shared_ptr<DciInfoElementTdma> initA;        ///< Initial TX DCI on pidA
        std::shared_ptr<DciInfoElementTdma> initB;        ///< Initial TX DCI on pidB
        std::shared_ptr<DciInfoElementTdma> initC;        ///< Initial TX DCI on pidC
        std::shared_ptr<DciInfoElementTdma> retxA;        ///< Retx #1 DCI on pidA
        std::shared_ptr<DciInfoElementTdma> retxB;        ///< Retx #1 DCI on pidB
        std::shared_ptr<DciInfoElementTdma> retxC;        ///< Retx #1 DCI on pidC
    };

    /**
     * Generate fresh-scheduler initial TX and Retx #1 DL DCIs across 3 distinct HARQ processes
     * for UE_RNTI on an F-slot TDD pattern.
     *
     * @param numRbs Bandwidth in RBs.
     * @return Populated ThreePidDlDcis.
     */
    ThreePidDlDcis GenerateFreshThreePidDlDcis(uint16_t numRbs)
    {
        HdFddTestCschedSapUser cschedUser;
        SlotAllocInfo lastAlloc(SfnSf(0, 0, 0, 0));
        PartialHarqTestSchedSapUser schedUser(
            0,
            4,
            [&lastAlloc](const NrMacSchedSapUser::SchedConfigIndParameters& p) {
                lastAlloc = p.m_slotAllocInfo;
            });
        auto sched = CreateHarqNdiScheduler(&schedUser,
                                            &cschedUser,
                                            numRbs,
                                            3,
                                            false,
                                            false,
                                            0,
                                            {UeRrcLifecycleHarqRig::UE_RNTI});
        ScopedCleanupGuard cleanup([&]() {
            if (sched)
            {
                sched->SetMacSchedSapUser(nullptr);
                sched->SetMacCschedSapUser(nullptr);
                sched->Dispose();
                sched = nullptr;
            }
        });

        uint32_t slot = 1;
        auto trigDl = [&](const std::vector<DlHarqInfo>& fbs, uint32_t bytes) {
            if (bytes > 0)
            {
                NrMacSchedSapProvider::SchedDlRlcBufferReqParameters buf{};
                buf.m_rnti = UeRrcLifecycleHarqRig::UE_RNTI;
                buf.m_logicalChannelIdentity = UeRrcLifecycleHarqRig::LCID;
                buf.m_rlcTransmissionQueueSize = bytes;
                sched->GetMacSchedSapProvider()->SchedDlRlcBufferReq(buf);
            }
            const uint32_t s = slot++;
            SfnSf sfn(s / 10, static_cast<uint8_t>(s % 10), 0, 0);
            lastAlloc = SlotAllocInfo(sfn);
            NrMacSchedSapProvider::SchedDlTriggerReqParameters trig{};
            trig.m_snfSf = sfn;
            trig.m_dlHarqInfoList = fbs;
            trig.m_slotType = LteNrTddSlotType::F;
            sched->GetMacSchedSapProvider()->SchedDlTriggerReq(trig);
            return FindHarqNdiDataDci(lastAlloc, true, UeRrcLifecycleHarqRig::UE_RNTI);
        };

        auto makeNack = [](uint8_t pid) {
            DlHarqInfo fb{};
            fb.m_rnti = UeRrcLifecycleHarqRig::UE_RNTI;
            fb.m_harqProcessId = pid;
            fb.m_bwpIndex = 0;
            fb.m_harqStatus = DlHarqInfo::NACK;
            fb.m_numRetx = 0;
            return fb;
        };

        ThreePidDlDcis out{};
        out.initA = trigDl({}, 50000);
        out.initB = trigDl({}, 50000);
        out.initC = trigDl({}, 50000);
        NS_ABORT_MSG_IF(!out.initA || !out.initB || !out.initC,
                        "Failed to generate 3 initial DL DCIs");
        out.pidA = out.initA->m_harqProcess;
        out.pidB = out.initB->m_harqProcess;
        out.pidC = out.initC->m_harqProcess;

        std::map<uint8_t, std::shared_ptr<DciInfoElementTdma>> retxByPid;
        for (uint8_t pid : {out.pidA, out.pidB, out.pidC})
        {
            auto retx = trigDl({makeNack(pid)}, 0);
            NS_ABORT_MSG_IF(!retx, "Failed to generate DL Retx #1 DCI");
            retxByPid[retx->m_harqProcess] = retx;
        }
        out.retxA = retxByPid.at(out.pidA);
        out.retxB = retxByPid.at(out.pidB);
        out.retxC = retxByPid.at(out.pidC);
        return out;
    }

    /**
     * Populate pre-lifecycle DL HARQ state on pidA (decoded), pidB (1x fail1Pass2Db history),
     * and pidC (decoded), then after lifecycleAction runs, probe all 3 PIDs with fresh target
     * Retx #1 DCIs carrying the exact same initial NDI toggle bit on the SAME UE_RNTI.
     *
     * @param label Human-readable lifecycle path name for diagnostics.
     * @param rig Active UE RRC lifecycle rig already in pre-event state (UE_RNTI active).
     * @param lifecycleAction Callback executing the RRC lifecycle transition and returning UE to
     *        active reception with the same UE_RNTI.
     */
    void RunUeLifecycleThreePidCheck(const std::string& label,
                                     UeRrcLifecycleHarqRig& rig,
                                     const std::function<void()>& lifecycleAction)
    {
        const uint16_t numRbs = static_cast<uint16_t>(rig.uePhy->GetRbNum());
        const auto preDcis = GenerateFreshThreePidDlDcis(numRbs);
        const auto postDcis = GenerateFreshThreePidDlDcis(numRbs);
        NS_TEST_ASSERT_MSG_EQ(+preDcis.pidA, +postDcis.pidA, label << ": pidA match");
        NS_TEST_ASSERT_MSG_EQ(+preDcis.pidB, +postDcis.pidB, label << ": pidB match");
        NS_TEST_ASSERT_MSG_EQ(+preDcis.pidC, +postDcis.pidC, label << ": pidC match");

        const auto pts = CalibrateHarqNdiSinrPoints(rig.uePhy->GetSpectrumModel(),
                                                    numRbs,
                                                    preDcis.initA->m_tbSize,
                                                    preDcis.initA->m_mcs);
        NS_TEST_ASSERT_MSG_EQ(pts.ok, true, label << ": SINR calibration failed");

        // Pre-event: populate decoded state on pidA & pidC, and 1x soft buffer on pidB.
        rig.StepDlProbeSlot(preDcis.initA, pts.highDb);
        rig.StepDlProbeSlot(preDcis.initB, pts.fail1Pass2Db);
        rig.StepDlProbeSlot(preDcis.initC, pts.highDb);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredPackets,
                              2u,
                              label << ": precondition pidA & pidC decoded, pidB failed");
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks.size(), 3u, label << ": 3 pre-event feedbacks");
        if (rig.dlHarqFeedbacks.size() < 3u)
        {
            return;
        }
        NS_TEST_ASSERT_MSG_EQ(rig.dlHarqFeedbacks[1].m_harqStatus,
                              DlHarqInfo::NACK,
                              label << ": precondition pidB must fail and populate history");

        // Execute the lifecycle transition (HO / RLF / Release / Reject / Timeout) and re-attach
        // with the exact same UE_RNTI.
        lifecycleAction();
        NS_TEST_ASSERT_MSG_EQ(rig.uePhy->GetRnti(),
                              UeRrcLifecycleHarqRig::UE_RNTI,
                              label << ": post-transition UE must hold reused UE_RNTI");
        if (rig.uePhy->GetRnti() != UeRrcLifecycleHarqRig::UE_RNTI)
        {
            return;
        }

        // Probe 1 (pidA at highDb): decoded flag & lastNdi must be flushed -> delivers 1 packet!
        const uint32_t delBeforeA = rig.deliveredPackets;
        const std::size_t emBeforeA = rig.spyEm->GetCalls().size();
        rig.StepDlProbeSlot(postDcis.retxA, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredPackets,
            delBeforeA + 1,
            label << ": post-flush pidA must NOT be falsely suppressed by stale pre-event decode "
                     "(TS 38.321 Sec. 5.12)");
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeA + 1,
                              label << ": post-flush pidA must invoke NrErrorModel");
        if (rig.spyEm->GetCalls().size() > emBeforeA)
        {
            NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().back().historySize,
                                  0u,
                                  label << ": post-flush pidA must have empty soft buffer");
        }

        // Probe 2 (pidC at deepFadeDb): decoded flag flushed -> MUST emit NACK, NOT false ACK!
        const uint32_t delBeforeC = rig.deliveredPackets;
        const std::size_t emBeforeC = rig.spyEm->GetCalls().size();
        const std::size_t fbBeforeC = rig.dlHarqFeedbacks.size();
        rig.StepDlProbeSlot(postDcis.retxC, pts.deepFadeDb);
        NS_TEST_EXPECT_MSG_EQ(rig.dlHarqFeedbacks.size(),
                              fbBeforeC + 1,
                              label << ": post-flush deep-fade pidC must emit feedback");
        if (rig.dlHarqFeedbacks.size() > fbBeforeC)
        {
            NS_TEST_EXPECT_MSG_EQ(
                rig.dlHarqFeedbacks.back().m_harqStatus,
                DlHarqInfo::NACK,
                label << ": post-flush deep-fade pidC must emit NACK, NOT false ACK");
        }
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              delBeforeC,
                              label << ": post-flush deep-fade pidC delivers 0 packets");
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeC + 1,
                              label << ": post-flush deep-fade pidC must evaluate NrErrorModel");

        // Probe 3 (pidB at fail1Pass2Db): soft-combining history flushed -> historySize == 0,
        // MUST fail (NACK) instead of combining with pre-event stale history!
        const uint32_t delBeforeB = rig.deliveredPackets;
        const std::size_t emBeforeB = rig.spyEm->GetCalls().size();
        const std::size_t fbBeforeB = rig.dlHarqFeedbacks.size();
        rig.StepDlProbeSlot(postDcis.retxB, pts.fail1Pass2Db);
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeB + 1,
                              label << ": post-flush pidB must evaluate NrErrorModel");
        if (rig.spyEm->GetCalls().size() > emBeforeB)
        {
            NS_TEST_EXPECT_MSG_EQ(
                rig.spyEm->GetCalls().back().historySize,
                0u,
                label << ": post-flush pidB must NOT retain pre-event soft-combining history");
        }
        if (rig.dlHarqFeedbacks.size() > fbBeforeB)
        {
            NS_TEST_EXPECT_MSG_EQ(
                rig.dlHarqFeedbacks.back().m_harqStatus,
                DlHarqInfo::NACK,
                label << ": post-flush pidB at fail1Pass2Db must fail without stale combining");
        }
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredPackets,
                              delBeforeB,
                              label << ": post-flush pidB must deliver 0 packets on single fail");
    }

    /**
     * Sub-test 1: UE Handover (DoRecvRrcConnectionReconfiguration with mobilityControlInfo ->
     * NrUePhy::DoReset) flushes NrHarqPhy when target cell assigns the same RNTI.
     */
    void RunUeHandoverFlushesHarqPhy()
    {
        UeRrcLifecycleHarqRig rig(true);
        rig.ConnectToCell(UeRrcLifecycleHarqRig::SRC_CELL_ID, 3, true);
        NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "HO precondition: UE must be in CONNECTED_NORMALLY");

        RunUeLifecycleThreePidCheck("UE Handover (DoReset)", rig, [this, &rig]() {
            NrRrcSap::RrcConnectionReconfiguration ho{};
            ho.rrcTransactionIdentifier = 1;
            ho.haveMobilityControlInfo = true;
            ho.mobilityControlInfo.targetPhysCellId = UeRrcLifecycleHarqRig::TGT_CELL_ID;
            ho.mobilityControlInfo.newUeIdentity = UeRrcLifecycleHarqRig::UE_RNTI;
            ho.mobilityControlInfo.haveCarrierFreq = true;
            ho.mobilityControlInfo.carrierFreq.dlCarrierFreq = rig.arfcn;
            ho.mobilityControlInfo.carrierFreq.ulCarrierFreq = rig.arfcn;
            ho.mobilityControlInfo.haveCarrierBandwidth = true;
            ho.mobilityControlInfo.carrierBandwidth.dlBandwidth = 50;
            ho.mobilityControlInfo.carrierBandwidth.ulBandwidth = 50;
            ho.mobilityControlInfo.haveRachConfigDedicated = true;
            ho.mobilityControlInfo.rachConfigDedicated.raPreambleIndex = 1;
            ho.mobilityControlInfo.rachConfigDedicated.raPrachMaskIndex = 0;
            ho.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.preambleInfo
                .numberOfRaPreambles = 50;
            ho.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
                .preambleTransMax = 10;
            ho.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
                .raResponseWindowSize = 10;
            ho.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.txFailParam
                .connEstFailCount = 3;
            ho.mobilityControlInfo.haveServingCellConfigCommon = true;
            ho.mobilityControlInfo.servingCellConfigCommon.dlCtrlSymsNum = 1;
            ho.mobilityControlInfo.servingCellConfigCommon.ulCtrlSymsNum = 1;
            ho.mobilityControlInfo.servingCellConfigCommon.symbolsPerSlot = 14;
            ho.mobilityControlInfo.servingCellConfigCommon.numerology = 0;
            ho.mobilityControlInfo.servingCellConfigCommon.tddPattern = "F|F|F|F|F|F|F|F|F|F|";
            ho.mobilityControlInfo.servingCellConfigCommon.rbgSize = 1;

            ho.haveRadioResourceConfigDedicated = true;
            NrRrcSap::SrbToAddMod srb1{};
            srb1.srbIdentity = 1;
            srb1.logicalChannelConfig.priority = 1;
            srb1.logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
            srb1.logicalChannelConfig.prioritizedBitRateKbps = 65535;
            srb1.logicalChannelConfig.bucketSizeDurationMs = 65535;
            srb1.logicalChannelConfig.logicalChannelGroup = 0;
            ho.radioResourceConfigDedicated.srbToAddModList.push_back(srb1);

            rig.rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReconfiguration(ho);
            rig.AdvanceSlots(1); // Run ScheduleNow DoRecvRrcConnectionReconfiguration + RACH-less HO
            rig.RestoreUnitNoisePsd();
            NS_TEST_ASSERT_MSG_EQ(rig.uePhy->GetCellId(),
                                  UeRrcLifecycleHarqRig::TGT_CELL_ID,
                                  "UE PHY must retune to target cell after HO");
        });
    }

    /**
     * Sub-test 2: UE RLF (T310 expiry -> RadioLinkFailureDetected -> LeaveConnectedMode ->
     * NrUePhy::DoResetPhyAfterRlf) flushes NrHarqPhy for both UseRrcReestablishment=true and
     * UseRrcReestablishment=false.
     *
     * @param useReest Value of NrUeRrc::UseRrcReestablishment.
     */
    void RunUeRlfFlushesHarqPhy(bool useReest)
    {
        const std::string label =
            useReest ? "UE RLF (UseRrcReestablishment=true)"
                     : "UE RLF (UseRrcReestablishment=false)";
        UeRrcLifecycleHarqRig rig(useReest, MilliSeconds(100), MilliSeconds(5));
        rig.ConnectToCell(UeRrcLifecycleHarqRig::SRC_CELL_ID, 3, true);
        NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              label << ": precondition CONNECTED_NORMALLY");

        RunUeLifecycleThreePidCheck(label, rig, [this, &rig, &label]() {
            rig.rrc->GetNrUeCphySapUser(0)->NotifyOutOfSync();
            rig.AdvanceSlots(7); // Advance past T310 = 5 ms so RLF fires and LeaveConnectedMode runs
            NS_TEST_ASSERT_MSG_GT(rig.rlfCount, 0u, label << ": RLF must fire on T310 expiry");
            NS_TEST_ASSERT_MSG_EQ(rig.uePhy->GetRnti(),
                                  0u,
                                  label << ": UE PHY RNTI must reset to 0 after RLF");
            rig.ConnectToCell(UeRrcLifecycleHarqRig::TGT_CELL_ID, 3, true);
        });
    }

    /**
     * Sub-test 3: UE RRC Release (DoRecvRrcConnectionRelease) flushes NrHarqPhy when the UE
     * reconnects with the same RNTI.
     */
    void RunUeRrcReleaseFlushesHarqPhy()
    {
        UeRrcLifecycleHarqRig rig(true);
        rig.ConnectToCell(UeRrcLifecycleHarqRig::SRC_CELL_ID, 3, true);
        NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                              NrUeRrc::CONNECTED_NORMALLY,
                              "RRC Release precondition: CONNECTED_NORMALLY");

        RunUeLifecycleThreePidCheck("UE RRC Release", rig, [this, &rig]() {
            NrRrcSap::RrcConnectionRelease rel{};
            rel.rrcTransactionIdentifier = 0;
            rig.rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionRelease(rel);
            rig.AdvanceSlots(1); // Run ScheduleNow DoRecvRrcConnectionRelease -> LeaveConnectedMode
            NS_TEST_ASSERT_MSG_EQ(rig.uePhy->GetRnti(),
                                  0u,
                                  "UE PHY RNTI must reset to 0 after RRC Release");
            rig.ConnectToCell(UeRrcLifecycleHarqRig::TGT_CELL_ID, 3, true);
        });
    }

    /**
     * Sub-test 4: UE MAC-reset-only RRC retry path NrUeRrc::DoRecvRrcConnectionReject flushes
     * NrHarqPhy per TS 38.321 Sec. 5.12 even though cphySapProvider->Reset() is not invoked.
     */
    void RunUeRrcConnectionRejectFlushesHarqPhy()
    {
        UeRrcLifecycleHarqRig rig(true, MilliSeconds(100), MilliSeconds(5));
        rig.ConnectToCell(UeRrcLifecycleHarqRig::SRC_CELL_ID, 3, false);
        NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                              NrUeRrc::IDLE_CONNECTING,
                              "RrcConnectionReject precondition: IDLE_CONNECTING");

        RunUeLifecycleThreePidCheck("UE RrcConnectionReject (MAC-reset-only retry)",
                                    rig,
                                    [this, &rig]() {
            NrRrcSap::RrcConnectionReject rej{};
            rej.waitTime = 0;
            rig.rrc->GetNrUeRrcSapProvider()->RecvRrcConnectionReject(rej);
            rig.AdvanceSlots(1); // Run DoRecvRrcConnectionReject -> IDLE_CAMPED -> NAS Connect -> IDLE_WAIT_SIB2
            NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                                  NrUeRrc::IDLE_WAIT_SIB2,
                                  "RrcConnectionReject + NAS retry must enter IDLE_WAIT_SIB2");
            rig.CompleteRetryRach(3);
            NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                                  NrUeRrc::IDLE_CONNECTING,
                                  "Retry RACH must return to IDLE_CONNECTING with reused RNTI");
        });
    }

    /**
     * Sub-test 5: UE MAC-reset-only RRC retry path NrUeRrc::ConnectionTimeout (connEstFailCount
     * below limit) flushes NrHarqPhy per TS 38.321 Sec. 5.12.
     */
    void RunUeRrcConnectionTimeoutRetryFlushesHarqPhy()
    {
        UeRrcLifecycleHarqRig rig(true, MilliSeconds(100), MilliSeconds(50));
        rig.ConnectToCell(UeRrcLifecycleHarqRig::SRC_CELL_ID, 3, false);
        NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                              NrUeRrc::IDLE_CONNECTING,
                              "ConnectionTimeout precondition: IDLE_CONNECTING");

        RunUeLifecycleThreePidCheck("UE ConnectionTimeout (MAC-reset-only retry)",
                                    rig,
                                    [this, &rig]() {
            // Advance past T300 = 100 ms so ConnectionTimeout fires its retry branch (count 1 < 3).
            rig.AdvanceSlots(102);
            NS_TEST_ASSERT_MSG_EQ(rig.connectionTimeoutCount,
                                  1u,
                                  "T300 must trigger ConnectionTimeout retry once");
            NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                                  NrUeRrc::IDLE_WAIT_SIB2,
                                  "ConnectionTimeout retry + NAS must enter IDLE_WAIT_SIB2");
            rig.CompleteRetryRach(3);
            NS_TEST_ASSERT_MSG_EQ(rig.rrc->GetState(),
                                  NrUeRrc::IDLE_CONNECTING,
                                  "Retry RACH must return to IDLE_CONNECTING with reused RNTI");
        });
    }

    /**
     * Sub-test 6: gNB DoRemoveUe(rnti) per-RNTI flush (tested independently of DoAddUe),
     * preservation of other RNTIs, same-slot StartVarTti/UlData(dci) guard for removed RNTI, and
     * MSG3 non-regression for an unattached TC-RNTI.
     */
    void RunGnbRemoveUeFlushSameSlotGuardAndRntiIsolation()
    {
        const uint16_t rntiA = 5;
        const uint16_t rntiB = 9;
        const uint16_t rntiMsg3 = 12;

        HarqNdiUlSchedulerPhyRig rig(4, 3, false, 0, {rntiA, rntiB}, true);

        // Populate 3 PIDs for rntiA: pidA decoded, pidB 1x fail1Pass2Db history, pidC decoded.
        auto [allocA1, dciA1] = rig.ScheduleUlSlot(rntiA, {}, 20);
        auto [allocA2, dciA2] = rig.ScheduleUlSlot(rntiA, {}, 20);
        auto [allocA3, dciA3] = rig.ScheduleUlSlot(rntiA, {}, 20);
        NS_TEST_ASSERT_MSG_NE(dciA1, nullptr, "gNB rntiA pidA DCI expected");
        NS_TEST_ASSERT_MSG_NE(dciA2, nullptr, "gNB rntiA pidB DCI expected");
        NS_TEST_ASSERT_MSG_NE(dciA3, nullptr, "gNB rntiA pidC DCI expected");
        const uint8_t pidA = dciA1->m_harqProcess;
        const uint8_t pidB = dciA2->m_harqProcess;
        const uint8_t pidC = dciA3->m_harqProcess;
        const uint32_t tbSize = dciA1->m_tbSize;
        const uint8_t mcs = dciA1->m_mcs;

        const auto pts = CalibrateHarqNdiSinrPoints(rig.gnbPhy->GetSpectrumModel(),
                                                    rig.gnbPhy->GetRbNum(),
                                                    tbSize,
                                                    mcs);
        NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "gNB RemoveUe SINR calibration failed");

        rig.StepUlSlot(allocA1, dciA1, true, true, pts.highDb);
        rig.StepUlSlot(allocA2, dciA2, true, true, pts.fail1Pass2Db);
        rig.StepUlSlot(allocA3, dciA3, true, true, pts.highDb);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[rntiA],
                              2u,
                              "Precondition: rntiA pidA & pidC decoded, pidB failed");

        // Populate 2 PIDs for rntiB: pidBA decoded, pidBB 1x fail1Pass2Db history.
        auto [allocB1, dciB1] = rig.ScheduleUlSlot(rntiB, {}, 20);
        auto [allocB2, dciB2] = rig.ScheduleUlSlot(rntiB, {}, 20);
        NS_TEST_ASSERT_MSG_NE(dciB1, nullptr, "gNB rntiB pidBA DCI expected");
        NS_TEST_ASSERT_MSG_NE(dciB2, nullptr, "gNB rntiB pidBB DCI expected");
        const uint8_t pidBA = dciB1->m_harqProcess;
        const uint8_t pidBB = dciB2->m_harqProcess;
        rig.StepUlSlot(allocB1, dciB1, true, true, pts.highDb);
        rig.StepUlSlot(allocB2, dciB2, true, true, pts.fail1Pass2Db);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[rntiB],
                              1u,
                              "Precondition: rntiB pidBA decoded, pidBB failed");

        // Prepare same-slot non-MSG3 UL DATA allocation at symStart=4, numSym=9 for rntiA.
        // FillTheEvent() schedules StartVarTti at t_slot + 4*sym (~285.7 us); mid-slot
        // RemoveUe(rntiA) fires at t_slot + 100 us BEFORE StartVarTti runs!
        auto sameSlotDci = std::make_shared<DciInfoElementTdma>(rntiA,
                                                                DciInfoElementTdma::UL,
                                                                4,
                                                                9,
                                                                mcs,
                                                                1,
                                                                nullptr,
                                                                tbSize,
                                                                1,
                                                                0,
                                                                DciInfoElementTdma::DATA,
                                                                0,
                                                                0);
        sameSlotDci->m_rbgBitmask.assign(rig.gnbPhy->GetRbNum(), true);
        sameSlotDci->m_harqProcess = pidA;
        SlotAllocInfo sameSlotAlloc(SfnSf(0, 0, 0, 0));
        sameSlotAlloc.m_type = SlotAllocInfo::UL;
        sameSlotAlloc.m_numSymAlloc = 9;
        sameSlotAlloc.m_varTtiAllocInfo.emplace_back(sameSlotDci);

        const uint32_t delBeforeGuard = rig.deliveredByRnti[rntiA];
        const std::size_t fbBeforeGuard = rig.ulHarqFeedbacks.size();
        rig.StepUlSlot(sameSlotAlloc,
                       sameSlotDci,
                       true,
                       true,
                       pts.highDb,
                       false,
                       nullptr,
                       [&rig]() { rig.gnbPhy->GetGnbCphySapProvider()->RemoveUe(rntiA); });
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredByRnti[rntiA],
            delBeforeGuard,
            "NrGnbPhy::UlData() must ignore already-scheduled same-slot non-MSG3 DATA "
            "StartVarTti for removed RNTI so stale HARQ state cannot be re-populated");
        NS_TEST_EXPECT_MSG_EQ(
            rig.ulHarqFeedbacks.size(),
            fbBeforeGuard,
            "Guarded same-slot UlData() for removed RNTI must emit no UL HARQ feedback");

        // Probe gnbSpecPhy DIRECTLY for rntiA WITHOUT calling AddUe(rntiA) to verify
        // DoRemoveUe(rntiA) itself flushed both m_ulDecoded and m_ulHistory!
        const uint32_t delBeforeProbeA = rig.deliveredByRnti[rntiA];
        const std::size_t emBeforeProbeA = rig.spyEm->GetCalls().size();
        rig.DirectProbeSpectrumPhyUl(rntiA, pidA, 0, 1, tbSize, mcs, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredByRnti[rntiA],
            delBeforeProbeA + 1,
            "DoRemoveUe(rntiA) must flush m_ulDecoded[rntiA] (pidA must not be suppressed)");
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeProbeA + 1,
                              "Post-RemoveUe pidA probe must invoke NrErrorModel");

        const uint32_t delBeforeProbeC = rig.deliveredByRnti[rntiA];
        rig.DirectProbeSpectrumPhyUl(rntiA, pidC, 0, 1, tbSize, mcs, pts.deepFadeDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.ulHarqFeedbacks.back().m_receptionStatus,
            UlHarqInfo::NotOk,
            "Post-RemoveUe deep-fade pidC must emit NotOk, NOT false Ok");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredByRnti[rntiA],
                              delBeforeProbeC,
                              "Post-RemoveUe deep-fade pidC delivers 0 packets");

        const uint32_t delBeforeProbeB = rig.deliveredByRnti[rntiA];
        const std::size_t emBeforeProbeB = rig.spyEm->GetCalls().size();
        rig.DirectProbeSpectrumPhyUl(rntiA, pidB, 0, 1, tbSize, mcs, pts.fail1Pass2Db);
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeProbeB + 1,
                              "Post-RemoveUe pidB probe must invoke NrErrorModel");
        if (rig.spyEm->GetCalls().size() > emBeforeProbeB)
        {
            NS_TEST_EXPECT_MSG_EQ(
                rig.spyEm->GetCalls().back().historySize,
                0u,
                "DoRemoveUe(rntiA) must flush m_ulHistory[rntiA] (pidB historySize == 0)");
        }
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredByRnti[rntiA],
                              delBeforeProbeB,
                              "Post-RemoveUe pidB must fail on single fail1Pass2Db reception");

        // Verify rntiB was NOT flushed by DoRemoveUe(rntiA): pidBA stays duplicate-suppressed,
        // and pidBB still soft-combines with its 1x history (historySize == 1) and decodes!
        auto [allocBRetxA, dciBRetxA] = rig.ScheduleUlSlot(
            rntiB,
            {HarqNdiUlSchedulerPhyRig::MakeUlFb(rntiB, pidBA, false, 0)},
            0);
        NS_TEST_ASSERT_MSG_NE(dciBRetxA, nullptr, "rntiB pidBA retx expected");
        const uint32_t delBeforeBRetxA = rig.deliveredByRnti[rntiB];
        rig.StepUlSlot(allocBRetxA, dciBRetxA, true, true, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredByRnti[rntiB],
            delBeforeBRetxA,
            "DoRemoveUe(rntiA) must NOT flush other attached UE rntiB's decoded state");

        auto [allocBRetxB, dciBRetxB] = rig.ScheduleUlSlot(
            rntiB,
            {HarqNdiUlSchedulerPhyRig::MakeUlFb(rntiB, pidBB, false, 0)},
            0);
        NS_TEST_ASSERT_MSG_NE(dciBRetxB, nullptr, "rntiB pidBB retx expected");
        const uint32_t delBeforeBRetxB = rig.deliveredByRnti[rntiB];
        rig.StepUlSlot(allocBRetxB, dciBRetxB, true, true, pts.fail1Pass2Db);
        NS_TEST_EXPECT_MSG_EQ(
            rig.spyEm->GetCalls().back().historySize,
            1u,
            "DoRemoveUe(rntiA) must NOT flush other attached UE rntiB's soft-combining buffer");
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredByRnti[rntiB],
            delBeforeBRetxB + 1,
            "rntiB pidBB must still soft-combine and decode after rntiA was removed");

        // Positive control: MSG3 allocation for unattached TC-RNTI (NOT in m_ueAttachedRnti)
        // must still be accepted by NrGnbPhy::UlData() and decoded cleanly.
        auto msg3Dci = std::make_shared<DciInfoElementTdma>(rntiMsg3,
                                                            DciInfoElementTdma::UL,
                                                            0,
                                                            13,
                                                            mcs,
                                                            1,
                                                            nullptr,
                                                            tbSize,
                                                            1,
                                                            0,
                                                            DciInfoElementTdma::MSG3,
                                                            0,
                                                            0);
        msg3Dci->m_rbgBitmask.assign(rig.gnbPhy->GetRbNum(), true);
        msg3Dci->m_harqProcess = 0;
        SlotAllocInfo msg3Alloc(SfnSf(0, 0, 0, 0));
        msg3Alloc.m_type = SlotAllocInfo::UL;
        msg3Alloc.m_numSymAlloc = 13;
        msg3Alloc.m_varTtiAllocInfo.emplace_back(msg3Dci);
        rig.StepUlSlot(msg3Alloc, msg3Dci, true, true, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredByRnti[rntiMsg3],
            1u,
            "NrGnbPhy::UlData() must continue to accept MSG3 for an unattached TC-RNTI");
    }

    /**
     * Sub-test 7: gNB DoAddUe(rnti) flushes stale per-RNTI UL HARQ state independently of
     * DoRemoveUe(rnti), without disturbing any other attached RNTI.
     */
    void RunGnbAddUeFlushesPerRntiWithoutAffectingOtherUes()
    {
        const uint16_t rntiA = 5;
        const uint16_t rntiB = 9;

        // Attach only rntiB initially; rntiA is NOT attached yet (never had DoRemoveUe called).
        HarqNdiUlSchedulerPhyRig rig(4, 3, false, 0, {rntiA, rntiB}, false);
        rig.gnbPhy->GetGnbCphySapProvider()->AddUe(rntiB);

        // Generate 3 initial UL DCIs for rntiA to learn exact pidA, pidB, pidC, tbSize, mcs.
        auto [allocA1, dciA1] = rig.ScheduleUlSlot(rntiA, {}, 20);
        auto [allocA2, dciA2] = rig.ScheduleUlSlot(rntiA, {}, 20);
        auto [allocA3, dciA3] = rig.ScheduleUlSlot(rntiA, {}, 20);
        NS_TEST_ASSERT_MSG_NE(dciA1, nullptr, "rntiA initial pidA DCI expected");
        NS_TEST_ASSERT_MSG_NE(dciA2, nullptr, "rntiA initial pidB DCI expected");
        NS_TEST_ASSERT_MSG_NE(dciA3, nullptr, "rntiA initial pidC DCI expected");
        const uint8_t pidA = dciA1->m_harqProcess;
        const uint8_t pidB = dciA2->m_harqProcess;
        const uint8_t pidC = dciA3->m_harqProcess;
        const uint32_t tbSize = dciA1->m_tbSize;
        const uint8_t mcs = dciA1->m_mcs;

        const auto pts = CalibrateHarqNdiSinrPoints(rig.gnbPhy->GetSpectrumModel(),
                                                    rig.gnbPhy->GetRbNum(),
                                                    tbSize,
                                                    mcs);
        NS_TEST_ASSERT_MSG_EQ(pts.ok, true, "gNB AddUe SINR calibration failed");

        // Populate rntiB (attached) on pidBA (decoded) and pidBB (1x fail1Pass2Db history).
        auto [allocB1, dciB1] = rig.ScheduleUlSlot(rntiB, {}, 20);
        auto [allocB2, dciB2] = rig.ScheduleUlSlot(rntiB, {}, 20);
        const uint8_t pidBA = dciB1->m_harqProcess;
        const uint8_t pidBB = dciB2->m_harqProcess;
        rig.StepUlSlot(allocB1, dciB1, true, true, pts.highDb);
        rig.StepUlSlot(allocB2, dciB2, true, true, pts.fail1Pass2Db);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[rntiB], 1u, "Precondition: rntiB populated");

        // Populate orphaned pre-attach UL HARQ state for rntiA (e.g., pre-attach MSG3 / residual
        // state before DoAddUe(rntiA)): pidA decoded, pidB 1x history, pidC decoded.
        rig.DirectProbeSpectrumPhyUl(rntiA, pidA, 1, 0, tbSize, mcs, pts.highDb);
        rig.DirectProbeSpectrumPhyUl(rntiA, pidB, 1, 0, tbSize, mcs, pts.fail1Pass2Db);
        rig.DirectProbeSpectrumPhyUl(rntiA, pidC, 1, 0, tbSize, mcs, pts.highDb);
        NS_TEST_ASSERT_MSG_EQ(rig.deliveredByRnti[rntiA],
                              2u,
                              "Precondition: pre-attach rntiA pidA & pidC decoded, pidB failed");

        // Call DoAddUe(rntiA) (WITHOUT calling DoRemoveUe(rntiA)).
        rig.gnbPhy->GetGnbCphySapProvider()->AddUe(rntiA);

        // Probe rntiA through real NrGnbPhy using Retx #1 DCIs (legacy m_ndi=0, initial toggle
        // bit matching pre-attach state) on pidA (highDb), pidC (deepFadeDb), pidB (fail1Pass2Db).
        auto [allocARetxA, dciARetxA] = rig.ScheduleUlSlot(
            rntiA,
            {HarqNdiUlSchedulerPhyRig::MakeUlFb(rntiA, pidA, false, 0)},
            0);
        const uint32_t delBeforeA = rig.deliveredByRnti[rntiA];
        const std::size_t emBeforeA = rig.spyEm->GetCalls().size();
        rig.StepUlSlot(allocARetxA, dciARetxA, true, true, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredByRnti[rntiA],
            delBeforeA + 1,
            "DoAddUe(rntiA) must flush stale pre-attach m_ulDecoded[rntiA] (pidA delivers)");
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeA + 1,
                              "Post-AddUe rntiA pidA must invoke NrErrorModel");

        auto [allocARetxC, dciARetxC] = rig.ScheduleUlSlot(
            rntiA,
            {HarqNdiUlSchedulerPhyRig::MakeUlFb(rntiA, pidC, false, 0)},
            0);
        const uint32_t delBeforeC = rig.deliveredByRnti[rntiA];
        rig.StepUlSlot(allocARetxC, dciARetxC, true, true, pts.deepFadeDb);
        NS_TEST_EXPECT_MSG_EQ(rig.ulHarqFeedbacks.back().m_receptionStatus,
                              UlHarqInfo::NotOk,
                              "Post-AddUe deep-fade rntiA pidC must emit NotOk, NOT false Ok");
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredByRnti[rntiA],
                              delBeforeC,
                              "Post-AddUe deep-fade rntiA pidC delivers 0 packets");

        auto [allocARetxB, dciARetxB] = rig.ScheduleUlSlot(
            rntiA,
            {HarqNdiUlSchedulerPhyRig::MakeUlFb(rntiA, pidB, false, 0)},
            0);
        const uint32_t delBeforeB = rig.deliveredByRnti[rntiA];
        const std::size_t emBeforeB = rig.spyEm->GetCalls().size();
        rig.StepUlSlot(allocARetxB, dciARetxB, true, true, pts.fail1Pass2Db);
        NS_TEST_EXPECT_MSG_EQ(rig.spyEm->GetCalls().size(),
                              emBeforeB + 1,
                              "Post-AddUe rntiA pidB must invoke NrErrorModel");
        if (rig.spyEm->GetCalls().size() > emBeforeB)
        {
            NS_TEST_EXPECT_MSG_EQ(
                rig.spyEm->GetCalls().back().historySize,
                0u,
                "DoAddUe(rntiA) must flush stale pre-attach m_ulHistory[rntiA]");
        }
        NS_TEST_EXPECT_MSG_EQ(rig.deliveredByRnti[rntiA],
                              delBeforeB,
                              "Post-AddUe rntiA pidB must fail without stale combining");

        // Verify rntiB was NOT flushed by DoAddUe(rntiA).
        auto [allocBRetxA, dciBRetxA] = rig.ScheduleUlSlot(
            rntiB,
            {HarqNdiUlSchedulerPhyRig::MakeUlFb(rntiB, pidBA, false, 0)},
            0);
        const uint32_t delBeforeBA = rig.deliveredByRnti[rntiB];
        rig.StepUlSlot(allocBRetxA, dciBRetxA, true, true, pts.highDb);
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredByRnti[rntiB],
            delBeforeBA,
            "DoAddUe(rntiA) must NOT flush other attached UE rntiB's decoded state");

        auto [allocBRetxB, dciBRetxB] = rig.ScheduleUlSlot(
            rntiB,
            {HarqNdiUlSchedulerPhyRig::MakeUlFb(rntiB, pidBB, false, 0)},
            0);
        const uint32_t delBeforeBB = rig.deliveredByRnti[rntiB];
        rig.StepUlSlot(allocBRetxB, dciBRetxB, true, true, pts.fail1Pass2Db);
        NS_TEST_EXPECT_MSG_EQ(
            rig.spyEm->GetCalls().back().historySize,
            1u,
            "DoAddUe(rntiA) must NOT flush other attached UE rntiB's soft-combining buffer");
        NS_TEST_EXPECT_MSG_EQ(
            rig.deliveredByRnti[rntiB],
            delBeforeBB + 1,
            "rntiB pidBB must still soft-combine and decode after DoAddUe(rntiA)");
    }

    void DoRun() override
    {
        RunDlMissedInitialTxRecoveryAndAntiOracle();
        RunDlMissedInitialTxStaleHistoryNotPoisoned();
        RunDlBlindHarqMissedInitialTxRecovery();
        RunDlDciLevelNdiToggleFlushWrapAround(false, true);
        RunDlDciLevelNdiToggleFlushWrapAround(true, true);
        RunDlDciLevelNdiToggleFlushWrapAround(false, false);
        RunDlDciLevelNdiToggleFlushWrapAround(true, false);
        RunDlHdFddInitialTxSuppressionRecovery();
        RunUlMissedInitialTxAndBsrOnlyRecovery();
        RunMultiPidToggleIsolation();
        RunUeHandoverFlushesHarqPhy();
        RunUeRlfFlushesHarqPhy(true);
        RunUeRlfFlushesHarqPhy(false);
        RunUeRrcReleaseFlushesHarqPhy();
        RunUeRrcConnectionRejectFlushesHarqPhy();
        RunUeRrcConnectionTimeoutRetryFlushesHarqPhy();
        RunGnbRemoveUeFlushSameSlotGuardAndRntiIsolation();
        RunGnbAddUeFlushesPerRntiWithoutAffectingOtherUes();
    }
};

/**
 * @ingroup tests
 * @brief Captured NrNtnRlcAm PDU metadata for UL AM retransmission BSR and MAC deadlock tests.
 */
struct UlRetxRlcPduRecord
{
    Time time{Seconds(0)};                                                ///< TX timestamp
    bool isData{false};                                                   ///< True for DATA PDU
    uint32_t sn{0};                                                       ///< DATA PDU SN
    NrNtnRlcAmHeader::SegmentationInfo si{NrNtnRlcAmHeader::SI_COMPLETE}; ///< Segmentation info
    uint16_t so{0};                                                       ///< Segment offset
    bool poll{false};                                                     ///< Polling bit (P)
    uint32_t pduBytes{0};     ///< Serialized RLC PDU bytes (header + payload)
    uint32_t payloadBytes{0}; ///< RLC payload bytes (excluding RLC AM header)
    uint32_t ackSn{0};        ///< STATUS PDU ACK_SN
};

/**
 * @ingroup tests
 * @brief MAC SAP spy capturing NrNtnRlcAm BSRs and PDUs while optionally forwarding to NrUeMac.
 */
class UlRetxSpyMacProvider : public NrMacSapProvider
{
  public:
    /**
     * Record RLC PDU metadata before forwarding to real MAC (which mutates params.pdu in-place).
     *
     * @param params MAC transmit parameters from RLC.
     */
    void TransmitPdu(TransmitPduParameters params) override
    {
        UlRetxRlcPduRecord rec;
        rec.time = Simulator::Now();
        rec.pduBytes = params.pdu->GetSize();

        Ptr<Packet> inspect = params.pdu->Copy();
        NrNtnRlcAmHeader hdr;
        inspect->RemoveHeader(hdr);
        rec.isData = hdr.IsDataPdu();
        if (rec.isData)
        {
            rec.sn = hdr.GetSequenceNumber();
            rec.si = hdr.GetSegmentationInfo();
            rec.so = hdr.GetSegmentOffset();
            rec.poll = hdr.GetPollingBit();
            rec.payloadBytes = inspect->GetSize();
            txDatas.push_back(rec);
        }
        else
        {
            rec.ackSn = hdr.GetAckSn();
            txStatuses.push_back(rec);
        }

        if (forward != nullptr)
        {
            forward->TransmitPdu(params);
        }
        else if (!dropAllData && peer != nullptr)
        {
            NrMacSapUser::ReceivePduParameters rx{};
            rx.p = params.pdu;
            rx.rnti = params.rnti;
            rx.lcid = params.lcid;
            peer->ReceivePdu(rx);
        }
    }

    /**
     * Record RLC BSR parameters and forward to real NrUeMac when attached.
     *
     * @param params Buffer status report parameters from RLC.
     */
    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        lastBsr = params;
        ++bsrCount;
        if (forward != nullptr)
        {
            forward->BufferStatusReport(params);
        }
    }

    /**
     * Reset captured PDU records between test phases.
     */
    void ClearPdus()
    {
        txDatas.clear();
        txStatuses.clear();
    }

    NrMacSapProvider* forward{nullptr};     ///< Optional real NrUeMac SAP provider
    NrMacSapUser* peer{nullptr};            ///< Optional direct peer RLC SAP user
    bool dropAllData{false};                ///< Drop PDUs when not forwarding to real MAC
    BufferStatusReportParameters lastBsr{}; ///< Most recent BSR reported by RLC
    uint32_t bsrCount{0};                   ///< Total BSR reports received
    std::vector<UlRetxRlcPduRecord> txDatas;    ///< Captured DATA PDUs
    std::vector<UlRetxRlcPduRecord> txStatuses; ///< Captured STATUS PDUs
};

/**
 * @ingroup tests
 * @brief RLC SAP user verifying reassembled SDU sizes and uniform payload byte integrity.
 */
class UlRetxSduVerifier : public NrRlcSapUser
{
  public:
    /**
     * Record delivered SDU length, leading marker byte, and uniformity.
     *
     * @param p Reassembled SDU packet delivered by RLC.
     */
    void ReceivePdcpPdu(Ptr<Packet> p) override
    {
        const uint32_t sz = p->GetSize();
        rxSizes.push_back(sz);
        std::vector<uint8_t> buf(sz);
        if (sz > 0)
        {
            p->CopyData(buf.data(), sz);
        }
        const uint8_t marker = (sz > 0) ? buf[0] : 0;
        bool uniform = true;
        for (uint8_t b : buf)
        {
            if (b != marker)
            {
                uniform = false;
                break;
            }
        }
        rxMarkers.push_back(marker);
        rxUniform.push_back(uniform);
    }

    std::vector<uint32_t> rxSizes;  ///< Delivered SDU sizes in order
    std::vector<uint8_t> rxMarkers; ///< Delivered SDU leading marker bytes
    std::vector<bool> rxUniform;    ///< True when every byte of the SDU matched its marker
};

/**
 * @ingroup tests
 * @brief Null CSCHED SAP user for closed-loop gNB scheduler tests.
 */
class UlRetxNullCschedSapUser : public NrMacCschedSapUser
{
  public:
    void CschedCellConfigCnf(const CschedCellConfigCnfParameters&) override
    {
    }

    void CschedUeConfigCnf(const CschedUeConfigCnfParameters&) override
    {
    }

    void CschedLcConfigCnf(const CschedLcConfigCnfParameters&) override
    {
    }

    void CschedLcReleaseCnf(const CschedLcReleaseCnfParameters&) override
    {
    }

    void CschedUeReleaseCnf(const CschedUeReleaseCnfParameters&) override
    {
    }

    void CschedUeConfigUpdateInd(const CschedUeConfigUpdateIndParameters&) override
    {
    }

    void CschedCellConfigUpdateInd(const CschedCellConfigUpdateIndParameters&) override
    {
    }
};

/**
 * @ingroup tests
 * @brief SCHED SAP user collecting new-data UL DCIs emitted by NrMacSchedulerTdmaRR.
 */
class UlRetxDciCollectorSchedSapUser : public NrMacSchedSapUser
{
  public:
    /**
     * Collect new-data UL DATA DCIs from the scheduling indication.
     *
     * @param params Scheduler indication parameters.
     */
    void SchedConfigInd(const SchedConfigIndParameters& params) override
    {
        for (const auto& alloc : params.m_slotAllocInfo.m_varTtiAllocInfo)
        {
            if (alloc.m_dci && alloc.m_dci->m_format == DciInfoElementTdma::UL &&
                alloc.m_dci->m_type == DciInfoElementTdma::DATA && alloc.m_dci->m_ndi == 1)
            {
                ulDcis.push_back(alloc.m_dci);
            }
        }
    }

    Ptr<const SpectrumModel> GetSpectrumModel() const override
    {
        return nullptr;
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return 1;
    }

    uint8_t GetNumHarqProcess() const override
    {
        return 16;
    }

    uint16_t GetBwpId() const override
    {
        return 0;
    }

    uint16_t GetCellId() const override
    {
        return 1;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    void BuildRarList(SlotAllocInfo&) override
    {
    }

    std::vector<std::shared_ptr<DciInfoElementTdma>> ulDcis; ///< Collected UL DATA DCIs
};

/**
 * @ingroup tests
 * @brief Minimal UE PHY SAP provider capturing UL MAC sub-PDUs, SHORT_BSR CEs, and SRs.
 */
class UlRetxCapturePhySapProvider : public NrPhySapProvider
{
  public:
    /**
     * Capture UL MAC sub-PDUs, decode SHORT_BSR CEs, and forward data sub-PDUs to peer gNB RLC.
     *
     * @param p Transmitted MAC sub-PDU.
     */
    void SendMacPdu(const Ptr<Packet>& p, const SfnSf&, uint8_t, uint16_t) override
    {
        totalMacBytes += p->GetSize();
        NrRadioBearerTag tag;
        if (!p->PeekPacketTag(tag))
        {
            return;
        }
        if (tag.GetLcid() == NrMacHeaderFsUl::SHORT_BSR)
        {
            NrMacShortBsrCe bsr;
            p->PeekHeader(bsr);
            lastBsrLevels[0] = bsr.m_bufferSizeLevel_0;
            lastBsrLevels[1] = bsr.m_bufferSizeLevel_1;
            lastBsrLevels[2] = bsr.m_bufferSizeLevel_2;
            lastBsrLevels[3] = bsr.m_bufferSizeLevel_3;
            sawShortBsr = true;
            if (scheduler != nullptr)
            {
                MacCeElement ce{};
                ce.m_rnti = tag.GetRnti();
                ce.m_macCeType = MacCeElement::BSR;
                ce.m_macCeValue.m_bufferStatus = {bsr.m_bufferSizeLevel_0,
                                                  bsr.m_bufferSizeLevel_1,
                                                  bsr.m_bufferSizeLevel_2,
                                                  bsr.m_bufferSizeLevel_3};
                NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters req{};
                req.m_sfnSf = currentSlot;
                req.m_macCeList.push_back(ce);
                scheduler->GetMacSchedSapProvider()->SchedUlMacCtrlInfoReq(req);
            }
            return;
        }

        ++dataSubPduCount;
        if (!dropAllData && gnbRlcPeer != nullptr)
        {
            Ptr<Packet> rlcPdu = p->Copy();
            NrMacHeaderVs macHdr;
            rlcPdu->RemoveHeader(macHdr);
            NrMacSapUser::ReceivePduParameters rx{};
            rx.p = rlcPdu;
            rx.rnti = tag.GetRnti();
            rx.lcid = tag.GetLcid();
            gnbRlcPeer->ReceivePdu(rx);
        }
    }

    /**
     * Forward Scheduling Requests to the optional real gNB scheduler.
     *
     * @param msg Control message transmitted by UE MAC.
     */
    void SendControlMessage(Ptr<NrControlMessage> msg) override
    {
        if (msg && msg->GetMessageType() == NrControlMessage::SR)
        {
            ++srCount;
            if (scheduler != nullptr)
            {
                NrMacSchedSapProvider::SchedUlSrInfoReqParameters sr{};
                sr.m_snfSf = currentSlot;
                sr.m_srList.push_back(DynamicCast<NrSRMessage>(msg)->GetRNTI());
                scheduler->GetMacSchedSapProvider()->SchedUlSrInfoReq(sr);
            }
        }
    }

    void SendRachPreamble(uint8_t, uint8_t) override
    {
    }

    void SetSlotAllocInfo(const SlotAllocInfo&) override
    {
    }

    void NotifyConnectionSuccessful() override
    {
    }

    BeamId GetBeamId(uint8_t) const override
    {
        return BeamId(0, 0);
    }

    Ptr<const SpectrumModel> GetSpectrumModel() override
    {
        return nullptr;
    }

    uint16_t GetBwpId() const override
    {
        return 0;
    }

    uint16_t GetCellId() const override
    {
        return 1;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    uint32_t GetRbNum() const override
    {
        return 10;
    }

    void RegisterToGnb(uint16_t) override
    {
    }

    uint32_t GetArfcn() const override
    {
        return 0;
    }

    /**
     * Reset per-slot capture counters before delivering the next UL DCI.
     */
    void ResetSlotCapture()
    {
        totalMacBytes = 0;
        dataSubPduCount = 0;
        sawShortBsr = false;
    }

    NrMacSapUser* gnbRlcPeer{nullptr};             ///< Optional peer gNB RLC MAC SAP user
    Ptr<NrMacSchedulerNs3> scheduler;              ///< Optional real gNB UL scheduler
    SfnSf currentSlot{0, 0, 0, 0};                 ///< Current slot for scheduler forwarding
    bool dropAllData{false};                       ///< Drop UL data sub-PDUs when true
    uint32_t totalMacBytes{0};                     ///< Total MAC bytes sent in current slot
    uint32_t dataSubPduCount{0};                   ///< Non-BSR MAC sub-PDUs sent in current slot
    uint32_t srCount{0};                           ///< Total SRs emitted by UE MAC
    bool sawShortBsr{false};                       ///< True if SHORT_BSR emitted in current slot
    uint8_t lastBsrLevels[4]{0, 0, 0, 0};          ///< Most recent decoded SHORT_BSR LCG levels
};

/**
 * @ingroup tests
 * @brief Mock NrMacSapUser recording TxOpportunities from real NrUeMac::SendRetxData().
 */
class UlRetxMockMacSapUser : public NrMacSapUser
{
  public:
    /**
     * Record TxOpportunity parameters and optionally transmit a PDU and clear BSR.
     *
     * @param params Transmission opportunity allocated by NrUeMac.
     */
    void NotifyTxOpportunity(TxOpportunityParameters params) override
    {
        txOpps.push_back(params);
        if (macSapProvider != nullptr && emitPduOnTxOpp && params.bytes > 0)
        {
            const uint32_t pduBytes =
                (replyPduBytes > 0) ? std::min(replyPduBytes, params.bytes) : params.bytes;
            NrMacSapProvider::TransmitPduParameters tx{};
            tx.pdu = Create<Packet>(pduBytes);
            tx.rnti = params.rnti;
            tx.lcid = params.lcid;
            tx.layer = params.layer;
            tx.harqProcessId = params.harqId;
            tx.componentCarrierId = params.componentCarrierId;
            macSapProvider->TransmitPdu(tx);

            NrMacSapProvider::BufferStatusReportParameters bsr{};
            bsr.rnti = params.rnti;
            bsr.lcid = params.lcid;
            bsr.retxQueueSize = nextRetxQueueSize;
            macSapProvider->BufferStatusReport(bsr);
        }
    }

    void NotifyHarqDeliveryFailure() override
    {
    }

    void ReceivePdu(ReceivePduParameters) override
    {
    }

    NrMacSapProvider* macSapProvider{nullptr};      ///< Target UE MAC SAP provider
    bool emitPduOnTxOpp{true};                      ///< Transmit synthetic PDU on TxOpp
    uint32_t replyPduBytes{0};                      ///< 0 = use full params.bytes
    uint32_t nextRetxQueueSize{0};                  ///< Follow-up retxQueueSize BSR after TX
    std::vector<TxOpportunityParameters> txOpps;    ///< Recorded TxOpportunities
};

/**
 * @ingroup tests
 * @brief Verify 3GPP TS 38.322 Sec. 5.5 header-inclusive retxQueueSize in NrNtnRlcAm and
 *        3GPP TS 38.321 Sec. 5.4.5 / NrUeMac::SendRetxData() small-RETX admission without UL
 *        deadlock on first UL AM retransmission.
 */
class NrNtnRlcAmUlRetxBsrAndMacDeadlockTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrNtnRlcAmUlRetxBsrAndMacDeadlockTestCase()
        : TestCase("NrNtnRlcAm header-inclusive retxQueueSize and NrUeMac::SendRetxData UL AM "
                   "retransmission deadlock regression (TS 38.322 Sec. 5.5, TS 38.321 Sec. 5.4.5)")
    {
    }

  private:
    /**
     * Create a packet filled uniformly with @p marker for byte-level integrity checks.
     *
     * @param size Packet payload size in bytes.
     * @param marker Fill byte value.
     * @return Newly allocated packet.
     */
    static Ptr<Packet> MakeUniformPacket(uint32_t size, uint8_t marker)
    {
        std::vector<uint8_t> buf(size, marker);
        return Create<Packet>(buf.data(), size);
    }

    /**
     * Build a serialized NrNtnRlcAm STATUS PDU carrying @p ackSn and @p nacks.
     *
     * @param is18Bit True for 18-bit SN, false for 12-bit SN.
     * @param ackSn STATUS PDU ACK_SN.
     * @param nacks List of NACKed sequence numbers.
     * @return Serialized STATUS PDU packet with NrRlcTag attached.
     */
    static Ptr<Packet> MakeStatusPdu(bool is18Bit,
                                     uint32_t ackSn,
                                     const std::vector<uint32_t>& nacks)
    {
        NrNtnRlcAmHeader hdr;
        hdr.SetControlPdu(is18Bit);
        hdr.SetAckSn(ackSn);
        for (uint32_t n : nacks)
        {
            hdr.PushNack(n);
        }
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);
        NrRlcTag tag(Simulator::Now());
        pkt->AddByteTag(tag);
        return pkt;
    }

    /**
     * Build a new-TX UL DCI message for RNTI 1 with transport block size @p tbSize.
     *
     * @param tbSize Transport block size in bytes.
     * @param harqId HARQ process ID.
     * @return Newly constructed UL DCI message.
     */
    static Ptr<NrUlDciMessage> MakeUlDci(uint32_t tbSize, uint8_t harqId)
    {
        auto dci = std::make_shared<DciInfoElementTdma>(1,
                                                        DciInfoElementTdma::UL,
                                                        1,
                                                        12,
                                                        10,
                                                        1,
                                                        nullptr,
                                                        tbSize,
                                                        1,
                                                        0,
                                                        DciInfoElementTdma::DATA,
                                                        0,
                                                        1);
        dci->m_harqProcess = harqId;
        Ptr<NrUlDciMessage> msg = Create<NrUlDciMessage>(dci);
        msg->SetKDelay(2);
        return msg;
    }

    /**
     * Build a default logical channel configuration for LCID 3 / LCG @p lcg.
     *
     * @param lcg Logical channel group index (0..3).
     * @return Logical channel configuration.
     */
    static NrUeCmacSapProvider::LogicalChannelConfig MakeLcConfig(uint8_t lcg)
    {
        NrUeCmacSapProvider::LogicalChannelConfig lc{};
        lc.priority = 2;
        lc.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
        lc.prioritizedBitRateKbps = 1000;
        lc.bucketSizeDurationMs = 100;
        lc.logicalChannelGroup = lcg;
        return lc;
    }

    /**
     * Subtest 1: Verify NrNtnRlcAm BSR retxQueueSize includes RLC AM header overhead on NACK
     * (ProcessStatusPdu), t-PollRetransmit expiry (ExpirePollRetransmitTimer), and partial
     * re-segmentation (SO field), and leaks zero bytes on completion or ACK cancellation.
     *
     * @param snBits RLC AM sequence number bit length (18 or 12).
     */
    void RunRlcRetxBsrHeaderAccounting(uint8_t snBits)
    {
        const bool is18 = (snBits >= 18);
        const uint32_t baseHdr = is18 ? 4u : 3u;
        const uint32_t segHdr = baseHdr + 2u;
        const std::string tag = std::string("[BSR ") + std::to_string(snBits) + "b] ";

        // --- 1A: ProcessStatusPdu() NACK, partial re-segmentation SO header, and ACK cancel ---
        {
            Config::Reset();
            UlRetxSpyMacProvider spyMac;
            spyMac.dropAllData = true;
            Ptr<NrNtnRlcAm> rlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                if (rlc)
                {
                    rlc->SetNrMacSapProvider(nullptr);
                    rlc->SetNrRlcSapUser(nullptr);
                    rlc->Dispose();
                    rlc = nullptr;
                }
                Simulator::Destroy();
            });

            rlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
            rlc->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(10)));
            rlc->SetRnti(1);
            rlc->SetLcId(3);
            rlc->SetNrMacSapProvider(&spyMac);

            // Transmit 3 SDUs: SN 0 (100 B), SN 1 (1400 B), SN 2 (200 B).
            rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(100, 0x10), 1, 3});
            rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(1400, 0x11), 1, 3});
            rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(200, 0x12), 1, 3});
            rlc->GetNrMacSapUser()->NotifyTxOpportunity({3000, 0, 0, 0, 1, 3});

            NS_TEST_EXPECT_MSG_EQ(rlc->GetTxNext(), 3u, tag << "All 3 initial SDUs must be sent");
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.retxQueueSize,
                                  0u,
                                  tag << "In-flight unacked SDUs must not produce phantom retx "
                                         "BSR");

            // NACK SN 0 (100 B) only.
            rlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(is18, 1, {0}), 1, 3});
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                100u + baseHdr,
                tag << "ProcessStatusPdu NACK(0) retxQueueSize must include " << baseHdr
                    << " B RLC AM header (TS 38.322 Sec. 5.5)");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(spyMac.lastBsr.retxQueueSize,
                                        100u + segHdr,
                                        tag << "ProcessStatusPdu NACK(0) retxQueueSize must not "
                                               "over-report beyond SO header bound");

            // NACK SN 0, SN 1, SN 2 together.
            rlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(is18, 3, {0, 1, 2}), 1, 3});
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                (100u + baseHdr) + (1400u + baseHdr) + (200u + baseHdr),
                tag << "Multi-SDU NACK retxQueueSize must include RLC AM header per queued SDU");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                (100u + segHdr) + (1400u + segHdr) + (200u + segHdr),
                tag << "Multi-SDU NACK retxQueueSize must stay bounded by per-SDU header overhead");

            // Partially re-segment SN 0 with a 40 B grant (leaves retxOffset > 0 requiring SO).
            spyMac.ClearPdus();
            rlc->GetNrMacSapUser()->NotifyTxOpportunity({40, 0, 1, 0, 1, 3});
            const uint32_t expectedSeg0 = 40u - baseHdr;
            const uint32_t rem0 = 100u - expectedSeg0;
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas.size(),
                                  1u,
                                  tag << "40 B grant must emit one SI_FIRST segment of SN 0");
            if (!spyMac.txDatas.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spyMac.txDatas[0].si),
                                      static_cast<uint32_t>(NrNtnRlcAmHeader::SI_FIRST),
                                      tag << "40 B grant on 100 B SDU must emit SI_FIRST");
                NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].payloadBytes,
                                      expectedSeg0,
                                      tag << "SI_FIRST payload must equal 40 - baseHdr");
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                (rem0 + segHdr) + (1400u + baseHdr) + (200u + baseHdr),
                tag << "Partially re-segmented SN 0 (retxOffset > 0) must include " << segHdr
                    << " B SO-bearing RLC AM header in retxQueueSize");

            // ACK partially re-segmented SN 0 while keeping SN 1 and SN 2 NACKed: zero header leak.
            rlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(is18, 3, {1, 2}), 1, 3});
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                (1400u + baseHdr) + (200u + baseHdr),
                tag << "After ACK(0), retxQueueSize must preserve header-inclusive volume for "
                       "SN 1 and SN 2");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                (1400u + segHdr) + (200u + segHdr),
                tag << "ACKing partially re-segmented SN 0 must not leak stale header bytes into "
                       "retxQueueSize");

            // ACK unsegmented SN 1 while keeping SN 2 NACKed: zero header leak.
            rlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(is18, 3, {2}), 1, 3});
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                200u + baseHdr,
                tag << "After ACK(1), retxQueueSize must preserve header-inclusive volume for "
                       "SN 2");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                200u + segHdr,
                tag << "ACKing unsegmented SN 1 must not leak stale header bytes into "
                       "retxQueueSize");

            // Grant exact reported retxQueueSize for SN 2: must complete in one SI_COMPLETE PDU.
            spyMac.ClearPdus();
            const uint32_t reportedForSn2 = spyMac.lastBsr.retxQueueSize;
            rlc->GetNrMacSapUser()->NotifyTxOpportunity({reportedForSn2, 0, 2, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas.size(),
                                  1u,
                                  tag << "Grant of reported retxQueueSize must emit SN 2 once");
            if (!spyMac.txDatas.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(spyMac.txDatas[0].si),
                    static_cast<uint32_t>(NrNtnRlcAmHeader::SI_COMPLETE),
                    tag << "Grant of reported retxQueueSize must complete SN 2 as SI_COMPLETE");
                NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].payloadBytes,
                                      200u,
                                      tag << "Completed SN 2 payload must be full 200 B");
            }
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.retxQueueSize,
                                  0u,
                                  tag << "retxQueueSize must drain to exactly 0 after final RETX");
        }

        // --- 1B: ExpirePollRetransmitTimer() header-inclusive retxQueueSize ---
        {
            Config::Reset();
            UlRetxSpyMacProvider spyMac;
            spyMac.dropAllData = true;
            Ptr<NrNtnRlcAm> rlc = CreateObject<NrNtnRlcAm>();
            ScopedCleanupGuard cleanup([&]() {
                if (rlc)
                {
                    rlc->SetNrMacSapProvider(nullptr);
                    rlc->SetNrRlcSapUser(nullptr);
                    rlc->Dispose();
                    rlc = nullptr;
                }
                Simulator::Destroy();
            });

            rlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
            rlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(50)));
            rlc->SetRnti(1);
            rlc->SetLcId(3);
            rlc->SetNrMacSapProvider(&spyMac);

            rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(100, 0x22), 1, 3});
            rlc->GetNrMacSapUser()->NotifyTxOpportunity({200, 0, 0, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.retxQueueSize,
                                  0u,
                                  tag << "retxQueueSize must be 0 before PollRetransmitTimer");

            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                100u + baseHdr,
                tag << "ExpirePollRetransmitTimer retxQueueSize must include " << baseHdr
                    << " B RLC AM header (TS 38.322 Sec. 5.5)");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                100u + segHdr,
                tag << "ExpirePollRetransmitTimer retxQueueSize must stay within header bound");

            spyMac.ClearPdus();
            const uint32_t reportedBytes = spyMac.lastBsr.retxQueueSize;
            rlc->GetNrMacSapUser()->NotifyTxOpportunity({reportedBytes, 0, 1, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas.size(),
                                  1u,
                                  tag << "Grant of timer-reported retxQueueSize must emit 1 PDU");
            if (!spyMac.txDatas.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(spyMac.txDatas[0].si),
                    static_cast<uint32_t>(NrNtnRlcAmHeader::SI_COMPLETE),
                    tag << "Grant of timer-reported retxQueueSize must emit SI_COMPLETE");
                NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].poll,
                                      true,
                                      tag << "Poll-retransmit PDU must set P=1");
            }
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.retxQueueSize,
                                  0u,
                                  tag << "retxQueueSize must drain to 0 after poll retransmission");
        }
    }

    /**
     * Subtest 2: Verify real NrUeMac + NrNtnRlcAm completes the first UL AM retransmission in a
     * single adequate UL grant with SI_COMPLETE, P=1, zero remaining BSR, and intact gNB delivery.
     *
     * @param snBits RLC AM sequence number bit length (18 or 12).
     * @param sduBytes SDU payload size in bytes.
     * @param triggerByPollTimer True to trigger retx via PollRetransmitTimer, false via NACK.
     */
    void RunFirstUlAmRetxNoDeadlock(uint8_t snBits, uint32_t sduBytes, bool triggerByPollTimer)
    {
        Config::Reset();
        const bool is18 = (snBits >= 18);
        const uint32_t baseHdr = is18 ? 4u : 3u;
        const std::string tag = std::string("[FirstUlRetx ") + std::to_string(snBits) + "b " +
                                std::to_string(sduBytes) + "B " +
                                (triggerByPollTimer ? "PollTimer] " : "NACK] ");

        UlRetxCapturePhySapProvider uePhy;
        UlRetxSpyMacProvider spyMac;
        UlRetxSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> gnbRlc = CreateObject<NrNtnRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            spyMac.forward = nullptr;
            gnbMockMac.peer = nullptr;
            for (Ptr<NrNtnRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            Simulator::Destroy();
        });

        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
        ueRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(50)));
        gnbRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(3);
        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(3);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        ueMac->GetUeCmacSapProvider()->AddLc(3, MakeLcConfig(1), ueRlc->GetNrMacSapUser());

        auto sendGrant = [&](uint16_t slotIdx, uint32_t tbSize, uint8_t harqId) {
            uePhy.ResetSlotCapture();
            ueMac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, slotIdx, 0));
            ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(tbSize, harqId));
        };

        // Initial UL TX (dropped on the wire).
        uePhy.dropAllData = true;
        ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(sduBytes, 0x5A), 1, 3});
        sendGrant(1, sduBytes + 100, 0);
        NS_TEST_EXPECT_MSG_EQ(ueRlc->GetTxNext(), 1u, tag << "Initial UL SDU must be sent");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(), 0u, tag << "Dropped initial TX must not RX");

        // Trigger first UL AM retransmission.
        uePhy.dropAllData = false;
        spyMac.ClearPdus();
        if (triggerByPollTimer)
        {
            Simulator::Stop(MilliSeconds(60));
            Simulator::Run();
        }
        else
        {
            ueRlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(is18, 1, {0}), 1, 3});
        }

        NS_TEST_EXPECT_MSG_GT_OR_EQ(spyMac.lastBsr.retxQueueSize,
                                    sduBytes + baseHdr,
                                    tag << "UE RLC must advertise header-inclusive retxQueueSize");

        // One adequate UL grant must transmit complete SDU without fragmenting or deadlocking.
        sendGrant(2, sduBytes + 100, 1);

        NS_TEST_EXPECT_MSG_EQ(
            spyMac.txDatas.size(),
            1u,
            tag << "First UL RETX grant must transmit exactly one complete RLC AM DATA PDU");
        if (!spyMac.txDatas.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].sn, 0u, tag << "Retransmitted SN must be 0");
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(spyMac.txDatas[0].si),
                static_cast<uint32_t>(NrNtnRlcAmHeader::SI_COMPLETE),
                tag << "Adequate UL grant must emit SI_COMPLETE (not deadlocking SI_FIRST)");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].payloadBytes,
                                  sduBytes,
                                  tag << "Retransmitted payload must equal full SDU length");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].poll,
                                  true,
                                  tag << "Buffer-draining RETX PDU must set polling bit P=1");
        }
        NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.retxQueueSize,
                              0u,
                              tag << "UE RLC retxQueueSize must drain to 0 after single RETX");
        NS_TEST_EXPECT_MSG_EQ(uePhy.sawShortBsr, true, tag << "UL TB must carry SHORT_BSR CE");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(uePhy.lastBsrLevels[1]),
                              0u,
                              tag << "UE MAC SHORT_BSR for LCG 1 must drain to level 0");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              1u,
                              tag << "gNB RLC must deliver the retransmitted UL SDU");
        if (gnbUser.rxSizes.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], sduBytes, tag << "Delivered SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x5Au,
                                  tag << "Delivered SDU marker byte");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "Delivered SDU integrity");
        }

        // gNB STATUS PDU triggered by P=1 must advance UE TX_Next_Ack to 1.
        gnbMockMac.peer = ueRlc->GetNrMacSapUser();
        gnbRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
        NS_TEST_EXPECT_MSG_EQ(ueRlc->GetTxNextAck(),
                              1u,
                              tag << "gNB STATUS ACK triggered by RETX poll must advance "
                                     "TX_Next_Ack to 1");
    }

    /**
     * Subtest 3: Verify small first UL grant (legitimate SI_FIRST re-segmentation) followed by
     * adequate second UL grant completes in one SI_LAST PDU through real NrUeMac (proving SO
     * header overhead is included when retxOffset > 0).
     *
     * @param snBits RLC AM sequence number bit length (18 or 12).
     */
    void RunPartialResegmentationSecondGrantCompletion(uint8_t snBits)
    {
        Config::Reset();
        const bool is18 = (snBits >= 18);
        const uint32_t baseHdr = is18 ? 4u : 3u;
        const uint32_t segHdr = baseHdr + 2u;
        const std::string tag = std::string("[PartialReseg ") + std::to_string(snBits) + "b] ";

        UlRetxCapturePhySapProvider uePhy;
        UlRetxSpyMacProvider spyMac;
        UlRetxSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> gnbRlc = CreateObject<NrNtnRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            spyMac.forward = nullptr;
            for (Ptr<NrNtnRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            Simulator::Destroy();
        });

        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
        gnbRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(3);
        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(3);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        ueMac->GetUeCmacSapProvider()->AddLc(3, MakeLcConfig(1), ueRlc->GetNrMacSapUser());

        auto sendGrant = [&](uint16_t slotIdx, uint32_t tbSize, uint8_t harqId) {
            uePhy.ResetSlotCapture();
            ueMac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, slotIdx, 0));
            ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(tbSize, harqId));
        };

        // Initial TX dropped; NACK SN 0 (100 B).
        uePhy.dropAllData = true;
        ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(100, 0x6B), 1, 3});
        sendGrant(1, 200, 0);
        uePhy.dropAllData = false;
        ueRlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(is18, 1, {0}), 1, 3});

        // Grant #1: small 50 B TB (tbLimit=45 -> 43 B RLC TxOpp -> SI_FIRST of 43 - baseHdr B).
        spyMac.ClearPdus();
        sendGrant(2, 50, 1);
        const uint32_t firstSegPayload = 43u - baseHdr;
        const uint32_t remPayload = 100u - firstSegPayload;
        NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas.size(),
                              1u,
                              tag << "Small 50 B UL grant must emit one SI_FIRST segment");
        if (!spyMac.txDatas.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spyMac.txDatas[0].si),
                                  static_cast<uint32_t>(NrNtnRlcAmHeader::SI_FIRST),
                                  tag << "Grant #1 must emit SI_FIRST");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].payloadBytes,
                                  firstSegPayload,
                                  tag << "Grant #1 SI_FIRST payload length mismatch");
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            spyMac.lastBsr.retxQueueSize,
            remPayload + segHdr,
            tag << "Post-SI_FIRST retxQueueSize must include " << segHdr << " B SO header");

        // Grant #2: large 200 B TB must finish remaining bytes in ONE SI_LAST PDU (no SI_MIDDLE).
        spyMac.ClearPdus();
        sendGrant(3, 200, 2);
        NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas.size(),
                              1u,
                              tag << "Grant #2 must finish remaining segment in one SI_LAST PDU");
        if (!spyMac.txDatas.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spyMac.txDatas[0].si),
                                  static_cast<uint32_t>(NrNtnRlcAmHeader::SI_LAST),
                                  tag << "Grant #2 must emit SI_LAST (not SI_MIDDLE + leftover)");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spyMac.txDatas[0].so),
                                  firstSegPayload,
                                  tag << "SI_LAST SO must match Grant #1 SI_FIRST payload length");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].payloadBytes,
                                  remPayload,
                                  tag << "SI_LAST payload must carry all remaining bytes");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].poll,
                                  true,
                                  tag << "Final SI_LAST segment draining buffer must set P=1");
        }
        NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.retxQueueSize,
                              0u,
                              tag << "retxQueueSize must be 0 after SI_LAST completes SDU");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(uePhy.lastBsrLevels[1]),
                              0u,
                              tag << "UE MAC SHORT_BSR LCG 1 must be 0 after SI_LAST");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              1u,
                              tag << "gNB RLC must reassemble and deliver the 100 B SDU");
        if (gnbUser.rxSizes.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], 100u, tag << "Reassembled SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x6Bu,
                                  tag << "Reassembled SDU marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "Reassembled SDU integrity");
        }
    }

    /**
     * Subtest 4: Verify a single UL SDU under continuous air loss progresses through
     * MaxRetxThreshold complete retransmissions via real NrUeMac and triggers the RLF callback.
     *
     * @param snBits RLC AM sequence number bit length (18 or 12).
     */
    void RunSingleSduMaxRetxThresholdRlfProgression(uint8_t snBits)
    {
        Config::Reset();
        const std::string tag = std::string("[MaxRetxRlf ") + std::to_string(snBits) + "b] ";

        UlRetxCapturePhySapProvider uePhy;
        uePhy.dropAllData = true;
        UlRetxSpyMacProvider spyMac;
        uint32_t maxRetxCbCount = 0;

        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            spyMac.forward = nullptr;
            if (ueRlc)
            {
                ueRlc->SetMaxRetxReachedCallback(MakeNullCallback<void>());
                ueRlc->SetNrMacSapProvider(nullptr);
                ueRlc->SetNrRlcSapUser(nullptr);
                ueRlc->Dispose();
                ueRlc = nullptr;
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            Simulator::Destroy();
        });

        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        constexpr uint32_t kMaxRetxThreshold = 3;
        ueRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
        ueRlc->SetAttribute("MaxRetxThreshold", UintegerValue(kMaxRetxThreshold));
        ueRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(35)));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(3);
        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        ueRlc->SetMaxRetxReachedCallback(
            MakeBoundCallback(+[](uint32_t* count) { ++(*count); }, &maxRetxCbCount));
        ueMac->GetUeCmacSapProvider()->AddLc(3, MakeLcConfig(1), ueRlc->GetNrMacSapUser());

        // Transmit a single 100 B UL SDU at t = 1 ms; all air transmissions are dropped.
        // Clear initial TX records afterward so subsequent assertions inspect only RETX PDUs.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(100, 0x44), 1, 3});
            ueMac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, 1, 0));
            ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(200, 0));
            spyMac.ClearPdus();
        });

        // Periodic 200 B UL grants every 10 ms to serve PollRetransmitTimer retransmissions.
        for (uint32_t step = 1; step <= 25; ++step)
        {
            Simulator::Schedule(MilliSeconds(step * 10), [&, step]() {
                if (maxRetxCbCount > 0)
                {
                    return;
                }
                ueMac->GetPhySapUser()->SlotIndication(
                    SfnSf(0,
                          static_cast<uint8_t>((step / 10) % 10),
                          static_cast<uint16_t>(step % 10),
                          0));
                ueMac->GetPhySapUser()->ReceiveControlMessage(
                    MakeUlDci(200, static_cast<uint8_t>(step % 16)));
            });
        }

        Simulator::Stop(MilliSeconds(270));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(ueRlc->GetTxNext(),
                              1u,
                              tag << "Initial UL SDU must be transmitted before RETX loop");
        NS_TEST_EXPECT_MSG_EQ(
            maxRetxCbCount,
            1u,
            tag << "Single UL SDU under persistent loss must increment retxCount across "
                << kMaxRetxThreshold << " complete retransmissions and trigger maxRetx RLF");
        NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas.size(),
                              kMaxRetxThreshold,
                              tag << "Must transmit " << kMaxRetxThreshold
                                  << " complete retransmissions before RLF");
        for (std::size_t i = 0; i < spyMac.txDatas.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spyMac.txDatas[i].si),
                                  static_cast<uint32_t>(NrNtnRlcAmHeader::SI_COMPLETE),
                                  tag << "RETX #" << i
                                      << " must be SI_COMPLETE (not deadlocked SI_FIRST)");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[i].poll,
                                  true,
                                  tag << "RETX #" << i
                                      << " must set P=1 to arm PollRetransmitTimer");
        }
    }

    /**
     * Subtest 5: Direct unit tests of NrUeMac::SendRetxData() verifying small retxQueueSize
     * (1..6 B < RLC_AM_MIN_TXOP_BYTES) is never skipped when TB room >= MinDataSubPduBytes (9 B),
     * while grants with room < 9 B are safely skipped without TB overflow.
     */
    void RunUeMacSendRetxDataSmallQueueUnitTests()
    {
        // --- 5A: retxQueueSize in {1..6} B with tbSize in {14 B (exact min room=9), 200 B} ---
        for (uint32_t retxBytes : {1u, 2u, 3u, 4u, 5u, 6u})
        {
            for (uint32_t tbSize : {14u, 200u})
            {
                Config::Reset();
                UlRetxCapturePhySapProvider uePhy;
                UlRetxMockMacSapUser lcUser;
                Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
                ScopedCleanupGuard cleanup([&]() {
                    lcUser.macSapProvider = nullptr;
                    if (ueMac)
                    {
                        ueMac->Dispose();
                        ueMac = nullptr;
                    }
                    Simulator::Destroy();
                });

                ueMac->SetNumHarqProcess(16);
                ueMac->SetPhySapProvider(&uePhy);
                ueMac->GetUeCmacSapProvider()->SetRnti(1);
                lcUser.macSapProvider = ueMac->GetUeMacSapProvider();
                lcUser.emitPduOnTxOpp = true;
                lcUser.replyPduBytes = 0; // Use full allocated TxOpp to stress TB budget check.
                lcUser.nextRetxQueueSize = 0;
                ueMac->GetUeCmacSapProvider()->AddLc(3, MakeLcConfig(1), &lcUser);

                NrMacSapProvider::BufferStatusReportParameters bsr{};
                bsr.rnti = 1;
                bsr.lcid = 3;
                bsr.retxQueueSize = retxBytes;
                ueMac->GetUeMacSapProvider()->BufferStatusReport(bsr);

                uePhy.ResetSlotCapture();
                ueMac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, 1, 0));
                ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(tbSize, 0));

                const std::string tag = "[UeMacSendRetx retx=" + std::to_string(retxBytes) +
                                        "B tb=" + std::to_string(tbSize) + "B] ";
                NS_TEST_EXPECT_MSG_EQ(
                    lcUser.txOpps.size(),
                    1u,
                    tag << "NrUeMac::SendRetxData() must NOT skip small retxQueueSize < 7 B when "
                           "room >= MinDataSubPduBytes (9 B)");
                if (!lcUser.txOpps.empty())
                {
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(
                        lcUser.txOpps[0].bytes,
                        7u,
                        tag << "Allocated RETX TxOpportunity must be >= RLC_AM_MIN_TXOP_BYTES (7)");
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        lcUser.txOpps[0].bytes,
                        tbSize - 5u - 2u,
                        tag << "Allocated RETX TxOpportunity must fit with MAC subheader and "
                               "SHORT_BSR");
                }
                NS_TEST_EXPECT_MSG_LT_OR_EQ(uePhy.totalMacBytes,
                                            tbSize,
                                            tag << "Total UL MAC bytes must not exceed tbSize");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(uePhy.lastBsrLevels[1]),
                                      0u,
                                      tag << "SHORT_BSR must drain to 0 after LC drains retx");
            }
        }

        // --- 5B: Negative boundary tbSize = 13 B (tbLimit = 8 B < MinDataSubPduBytes = 9 B) ---
        for (uint32_t retxBytes : {4u, 100u})
        {
            Config::Reset();
            UlRetxCapturePhySapProvider uePhy;
            UlRetxMockMacSapUser lcUser;
            Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
            ScopedCleanupGuard cleanup([&]() {
                lcUser.macSapProvider = nullptr;
                if (ueMac)
                {
                    ueMac->Dispose();
                    ueMac = nullptr;
                }
                Simulator::Destroy();
            });

            ueMac->SetNumHarqProcess(16);
            ueMac->SetPhySapProvider(&uePhy);
            ueMac->GetUeCmacSapProvider()->SetRnti(1);
            lcUser.macSapProvider = ueMac->GetUeMacSapProvider();
            ueMac->GetUeCmacSapProvider()->AddLc(3, MakeLcConfig(1), &lcUser);

            NrMacSapProvider::BufferStatusReportParameters bsr{};
            bsr.rnti = 1;
            bsr.lcid = 3;
            bsr.retxQueueSize = retxBytes;
            ueMac->GetUeMacSapProvider()->BufferStatusReport(bsr);

            uePhy.ResetSlotCapture();
            ueMac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, 1, 0));
            ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(13, 0));

            NS_TEST_EXPECT_MSG_EQ(lcUser.txOpps.size(),
                                  0u,
                                  "[UeMacSendRetx tb=13B] Grant with room=8 < 9 B must not "
                                  "invoke NotifyTxOpportunity");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(uePhy.totalMacBytes,
                                        13u,
                                        "[UeMacSendRetx tb=13B] Must not overflow 13 B TB");
        }

        // --- 5C: Multi-LC fair share with LCID 3 (4 B) + LCID 4 (100 B) on 200 B TB ---
        {
            Config::Reset();
            UlRetxCapturePhySapProvider uePhy;
            UlRetxMockMacSapUser lc3User;
            UlRetxMockMacSapUser lc4User;
            Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
            ScopedCleanupGuard cleanup([&]() {
                lc3User.macSapProvider = nullptr;
                lc4User.macSapProvider = nullptr;
                if (ueMac)
                {
                    ueMac->Dispose();
                    ueMac = nullptr;
                }
                Simulator::Destroy();
            });

            ueMac->SetNumHarqProcess(16);
            ueMac->SetPhySapProvider(&uePhy);
            ueMac->GetUeCmacSapProvider()->SetRnti(1);
            lc3User.macSapProvider = ueMac->GetUeMacSapProvider();
            lc4User.macSapProvider = ueMac->GetUeMacSapProvider();
            ueMac->GetUeCmacSapProvider()->AddLc(3, MakeLcConfig(1), &lc3User);
            ueMac->GetUeCmacSapProvider()->AddLc(4, MakeLcConfig(2), &lc4User);

            NrMacSapProvider::BufferStatusReportParameters bsr3{};
            bsr3.rnti = 1;
            bsr3.lcid = 3;
            bsr3.retxQueueSize = 4;
            ueMac->GetUeMacSapProvider()->BufferStatusReport(bsr3);

            NrMacSapProvider::BufferStatusReportParameters bsr4{};
            bsr4.rnti = 1;
            bsr4.lcid = 4;
            bsr4.retxQueueSize = 100;
            ueMac->GetUeMacSapProvider()->BufferStatusReport(bsr4);

            uePhy.ResetSlotCapture();
            ueMac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, 1, 0));
            ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(200, 0));

            NS_TEST_EXPECT_MSG_EQ(lc3User.txOpps.size(),
                                  1u,
                                  "[UeMacSendRetx multi-LC] Small 4 B RETX LCID 3 must be served");
            NS_TEST_EXPECT_MSG_EQ(lc4User.txOpps.size(),
                                  1u,
                                  "[UeMacSendRetx multi-LC] Normal 100 B RETX LCID 4 must be "
                                  "served");
            if (!lc3User.txOpps.empty())
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(lc3User.txOpps[0].bytes,
                                            7u,
                                            "[UeMacSendRetx multi-LC] LCID 3 must receive >= 7 B");
            }
            if (!lc4User.txOpps.empty())
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(lc4User.txOpps[0].bytes,
                                            95u,
                                            "[UeMacSendRetx multi-LC] LCID 4 must receive >= 95 B");
            }
            NS_TEST_EXPECT_MSG_LT_OR_EQ(uePhy.totalMacBytes,
                                        200u,
                                        "[UeMacSendRetx multi-LC] Combined sub-PDUs must fit 200 B "
                                        "TB");
        }
    }

    /**
     * Subtest 6: Verify real NrNtnRlcAm + NrUeMac UL AM retransmission for legitimate small PDUs
     * whose header-inclusive retxQueueSize is still < RLC_AM_MIN_TXOP_BYTES (7 B): tiny SDUs
     * (1..2 B in 18-bit SN, 1..3 B in 12-bit SN) and 1-byte SI_LAST tail in 12-bit SN (1+5=6 B).
     */
    void RunTinySduAnd12BitOneByteTailUlRetx()
    {
        // --- 6A: Tiny SDUs with header-inclusive PDU size in {4, 5, 6} B (< 7 B) ---
        const std::vector<std::pair<uint8_t, uint32_t>> tinyCases = {
            {18, 1}, // 1 + 4 = 5 B
            {18, 2}, // 2 + 4 = 6 B
            {12, 1}, // 1 + 3 = 4 B
            {12, 2}, // 2 + 3 = 5 B
            {12, 3}, // 3 + 3 = 6 B
        };

        for (const auto& [snBits, sduBytes] : tinyCases)
        {
            RunFirstUlAmRetxNoDeadlock(snBits, sduBytes, false);
        }

        // --- 6B: 12-bit SN 1-byte SI_LAST re-segmentation tail (1 + 5 = 6 B < 7 B) ---
        {
            Config::Reset();
            UlRetxCapturePhySapProvider uePhy;
            UlRetxSpyMacProvider spyMac;
            UlRetxSpyMacProvider gnbMockMac;
            UlRetxSduVerifier gnbUser;

            Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
            Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
            Ptr<NrNtnRlcAm> gnbRlc = CreateObject<NrNtnRlcAm>();

            ScopedCleanupGuard cleanup([&]() {
                uePhy.gnbRlcPeer = nullptr;
                spyMac.forward = nullptr;
                for (Ptr<NrNtnRlcAm>* ptr : {&ueRlc, &gnbRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                if (ueMac)
                {
                    ueMac->Dispose();
                    ueMac = nullptr;
                }
                Simulator::Destroy();
            });

            ueMac->SetNumHarqProcess(16);
            ueMac->SetPhySapProvider(&uePhy);
            ueMac->GetUeCmacSapProvider()->SetRnti(1);

            ueRlc->SetAttribute("SnFieldLength", UintegerValue(12));
            gnbRlc->SetAttribute("SnFieldLength", UintegerValue(12));
            ueRlc->SetRnti(1);
            ueRlc->SetLcId(3);
            gnbRlc->SetRnti(1);
            gnbRlc->SetLcId(3);

            spyMac.forward = ueMac->GetUeMacSapProvider();
            ueRlc->SetNrMacSapProvider(&spyMac);
            gnbRlc->SetNrMacSapProvider(&gnbMockMac);
            gnbRlc->SetNrRlcSapUser(&gnbUser);
            uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
            ueMac->GetUeCmacSapProvider()->AddLc(3, MakeLcConfig(1), ueRlc->GetNrMacSapUser());

            auto sendGrant = [&](uint16_t slotIdx, uint32_t tbSize, uint8_t harqId) {
                uePhy.ResetSlotCapture();
                ueMac->GetPhySapUser()->SlotIndication(SfnSf(0, 0, slotIdx, 0));
                ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(tbSize, harqId));
            };

            // Initial TX of 20 B SDU dropped; NACK SN 0 (header-inclusive 20 + 3 = 23 B).
            uePhy.dropAllData = true;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(20, 0x7D), 1, 3});
            sendGrant(1, 200, 0);
            uePhy.dropAllData = false;
            ueRlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(false, 1, {0}), 1, 3});

            // Grant #1: tbSize=29 (tbLimit=24 -> 22 B RLC TxOpp -> 19 B SI_FIRST, leaving 1 B!).
            spyMac.ClearPdus();
            sendGrant(2, 29, 1);
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas.size(),
                                  1u,
                                  "[12b 1B-tail] Grant #1 must emit 19 B SI_FIRST segment");
            if (!spyMac.txDatas.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spyMac.txDatas[0].si),
                                      static_cast<uint32_t>(NrNtnRlcAmHeader::SI_FIRST),
                                      "[12b 1B-tail] Grant #1 must emit SI_FIRST");
                NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].payloadBytes,
                                      19u,
                                      "[12b 1B-tail] Grant #1 must leave exactly 1 byte");
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                spyMac.lastBsr.retxQueueSize,
                6u,
                "[12b 1B-tail] 1 B remaining segment + 5 B 12-bit SO header must report >= 6 B");

            // Grant #2: tbSize=200 must complete the 1 B SI_LAST (6 B PDU < 7 B) without deadlock.
            spyMac.ClearPdus();
            sendGrant(3, 200, 2);
            NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas.size(),
                                  1u,
                                  "[12b 1B-tail] Grant #2 must transmit the 1 B SI_LAST PDU");
            if (!spyMac.txDatas.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spyMac.txDatas[0].si),
                                      static_cast<uint32_t>(NrNtnRlcAmHeader::SI_LAST),
                                      "[12b 1B-tail] Grant #2 must emit SI_LAST");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(spyMac.txDatas[0].so),
                                      19u,
                                      "[12b 1B-tail] SI_LAST SO must be 19");
                NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].payloadBytes,
                                      1u,
                                      "[12b 1B-tail] SI_LAST payload must be 1 byte");
                NS_TEST_EXPECT_MSG_EQ(spyMac.txDatas[0].poll,
                                      true,
                                      "[12b 1B-tail] SI_LAST draining buffer must set P=1");
            }
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.retxQueueSize,
                                  0u,
                                  "[12b 1B-tail] retxQueueSize must drain to 0");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                                  1u,
                                  "[12b 1B-tail] gNB must reassemble and deliver intact 20 B SDU");
            if (gnbUser.rxSizes.size() == 1u)
            {
                NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], 20u, "[12b 1B-tail] SDU size");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                      0x7Du,
                                      "[12b 1B-tail] SDU marker");
                NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, "[12b 1B-tail] SDU integrity");
            }
        }
    }

    /**
     * Subtest 7: Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrNtnRlcAm UL AM
     * retransmission verifying SR -> SHORT_BSR -> UL grant -> RETX delivery -> SHORT_BSR=0 idle
     * with no infinite BSR/grant spin (TS 38.321 Sec. 5.4.5, TS 38.322 Sec. 5.5).
     *
     * @param snBits RLC AM sequence number bit length (18 or 12).
     * @param sduBytes SDU payload size in bytes.
     */
    void RunClosedLoopSchedulerUlAmRetx(uint8_t snBits, uint32_t sduBytes)
    {
        Config::Reset();
        const bool is18 = (snBits >= 18);
        const std::string tag = std::string("[ClosedLoopSched ") + std::to_string(snBits) + "b " +
                                std::to_string(sduBytes) + "B] ";

        UlRetxNullCschedSapUser cschedUser;
        UlRetxDciCollectorSchedSapUser schedUser;
        UlRetxCapturePhySapProvider uePhy;
        UlRetxSpyMacProvider spyMac;
        UlRetxSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrNtnRlcAm> ueRlc = CreateObject<NrNtnRlcAm>();
        Ptr<NrNtnRlcAm> gnbRlc = CreateObject<NrNtnRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            spyMac.forward = nullptr;
            for (Ptr<NrNtnRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        scheduler->SetAttribute("FixedMcsUl", BooleanValue(true));
        scheduler->SetAttribute("StartingMcsUl", UintegerValue(10));
        scheduler->InstallDlAmc(CreateObject<NrAmc>());
        scheduler->InstallUlAmc(CreateObject<NrAmc>());
        scheduler->SetMacSchedSapUser(&schedUser);
        scheduler->SetMacCschedSapUser(&cschedUser);
        NrMacCschedSapProvider::CschedCellConfigReqParameters cell{};
        cell.m_dlBandwidth = 10;
        cell.m_ulBandwidth = 10;
        scheduler->GetMacCschedSapProvider()->CschedCellConfigReq(cell);
        NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
        ueCfg.m_rnti = 1;
        ueCfg.m_beamId = BeamId(0, 0);
        scheduler->GetMacCschedSapProvider()->CschedUeConfigReq(ueCfg);
        scheduler->SetDlCtrlSyms(1);
        scheduler->SetUlCtrlSyms(1);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcReq{};
        lcReq.m_rnti = 1;
        nr::LogicalChannelConfigListElement_s lcElem{};
        lcElem.m_logicalChannelIdentity = 3;
        lcElem.m_logicalChannelGroup = 1;
        lcElem.m_direction = nr::LogicalChannelConfigListElement_s::DIR_BOTH;
        lcElem.m_fiveQi = 9;
        lcReq.m_logicalChannelConfigList.push_back(lcElem);
        scheduler->GetMacCschedSapProvider()->CschedLcConfigReq(lcReq);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(0)));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
        ueRlc->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(10)));
        gnbRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(3);
        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(3);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(3, MakeLcConfig(1), ueRlc->GetNrMacSapUser());

        auto stepSlotAndSchedule = [&]() -> uint32_t {
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            schedUser.ulDcis.clear();
            NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
            req.m_snfSf = uePhy.currentSlot;
            req.m_slotType = LteNrTddSlotType::UL;
            scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
            if (schedUser.ulDcis.empty())
            {
                return 0u;
            }
            Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
            dciMsg->SetKDelay(0);
            ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
            return schedUser.ulDcis.front()->m_tbSize;
        };

        // Phase 1: Initial UL TX dropped on the air.
        uePhy.dropAllData = true;
        ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(sduBytes, 0x3C), 1, 3});
        for (uint32_t s = 0; s < 15 && (ueRlc->GetTxNext() < 1 || uePhy.lastBsrLevels[1] > 0); ++s)
        {
            stepSlotAndSchedule();
        }
        NS_TEST_EXPECT_MSG_EQ(ueRlc->GetTxNext(), 1u, tag << "Initial UL SDU must be transmitted");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(), 0u, tag << "Dropped initial TX must not RX");

        // Phase 2: NACK SN 0 and let real scheduler + UE MAC + NrNtnRlcAm drain closed-loop.
        uePhy.dropAllData = false;
        ueRlc->GetNrMacSapUser()->ReceivePdu({MakeStatusPdu(is18, 1, {0}), 1, 3});

        bool idleAfterDelivery = false;
        for (uint32_t s = 0; s < 20; ++s)
        {
            const uint32_t grantedTb = stepSlotAndSchedule();
            if (gnbUser.rxSizes.size() == 1u && grantedTb == 0u)
            {
                idleAfterDelivery = true;
                break;
            }
        }

        NS_TEST_EXPECT_MSG_EQ(
            gnbUser.rxSizes.size(),
            1u,
            tag << "Closed-loop real scheduler + NrUeMac + NrNtnRlcAm must deliver retransmitted "
                   "UL SDU without deadlocking");
        if (gnbUser.rxSizes.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], sduBytes, tag << "Delivered SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x3Cu,
                                  tag << "Delivered SDU marker byte");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "Delivered SDU integrity");
        }
        NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.retxQueueSize,
                              0u,
                              tag << "UE RLC retxQueueSize must drain to 0");
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(uePhy.lastBsrLevels[1]),
                              0u,
                              tag << "UE MAC SHORT_BSR LCG 1 must drain to level 0");
        NS_TEST_EXPECT_MSG_EQ(idleAfterDelivery,
                              true,
                              tag << "gNB UL scheduler must return to idle (no infinite BSR spin)");
    }

    void DoRun() override
    {
        RunRlcRetxBsrHeaderAccounting(18);
        RunRlcRetxBsrHeaderAccounting(12);

        RunFirstUlAmRetxNoDeadlock(18, 100, false);
        RunFirstUlAmRetxNoDeadlock(18, 125, false);
        RunFirstUlAmRetxNoDeadlock(18, 1400, false);
        RunFirstUlAmRetxNoDeadlock(12, 100, false);
        RunFirstUlAmRetxNoDeadlock(18, 100, true);
        RunFirstUlAmRetxNoDeadlock(12, 100, true);

        RunPartialResegmentationSecondGrantCompletion(18);
        RunPartialResegmentationSecondGrantCompletion(12);

        RunSingleSduMaxRetxThresholdRlfProgression(18);
        RunSingleSduMaxRetxThresholdRlfProgression(12);

        RunUeMacSendRetxDataSmallQueueUnitTests();
        RunTinySduAnd12BitOneByteTailUlRetx();

        RunClosedLoopSchedulerUlAmRetx(18, 100);
        RunClosedLoopSchedulerUlAmRetx(12, 100);
        RunClosedLoopSchedulerUlAmRetx(18, 1);
        RunClosedLoopSchedulerUlAmRetx(12, 1);
    }
};

/**
 * @ingroup tests
 * @brief Timestamped NrRlcAm BufferStatusReport snapshot for STATUS NACK and poll-retx tests.
 */
struct RlcAmBsrRecord
{
    Time time{Seconds(0)};       ///< Simulation timestamp when BufferStatusReport was called
    uint8_t lcid{0};             ///< Logical channel ID
    uint32_t txQueueSize{0};     ///< New TX queue size in bytes
    uint32_t retxQueueSize{0};   ///< Retransmission queue size in bytes
    uint32_t statusPduSize{0};   ///< Pending STATUS PDU size in bytes
};

/**
 * @ingroup tests
 * @brief Captured NrRlcAm PDU metadata (DATA or STATUS) emitted via NrMacSapProvider.
 */
struct RlcAmPduRecord
{
    Time time{Seconds(0)};   ///< Simulation timestamp of TransmitPdu
    bool isData{false};      ///< True for AMD DATA PDU, false for STATUS control PDU
    uint16_t sn{0};          ///< AMD DATA PDU sequence number
    bool poll{false};        ///< AMD DATA PDU polling bit
    uint32_t pduBytes{0};    ///< Serialized RLC PDU size in bytes
    uint16_t ackSn{0};       ///< STATUS PDU ACK_SN
    std::vector<int> nacks;  ///< STATUS PDU NACK_SN entries
};

/**
 * @ingroup tests
 * @brief MAC SAP spy for NrRlcAm recording timestamped BSRs and PDUs, with optional forwarding
 *        to real NrUeMac or BSR-driven peer scheduling.
 */
class RlcAmSpyMacProvider : public NrMacSapProvider
{
  public:
    /**
     * Record NrRlcAm PDU metadata and forward to real MAC or peer RLC entity.
     *
     * @param params MAC transmit parameters from NrRlcAm.
     */
    void TransmitPdu(TransmitPduParameters params) override
    {
        RlcAmPduRecord rec;
        rec.time = Simulator::Now();
        rec.pduBytes = params.pdu->GetSize();

        Ptr<Packet> inspect = params.pdu->Copy();
        NrRlcAmHeader hdr;
        inspect->RemoveHeader(hdr);
        rec.isData = hdr.IsDataPdu();
        if (rec.isData)
        {
            rec.sn = hdr.GetSequenceNumber().GetValue();
            rec.poll = (hdr.GetPollingBit() == NrRlcAmHeader::STATUS_REPORT_IS_REQUESTED);
            txDatas.push_back(rec);
        }
        else
        {
            rec.ackSn = hdr.GetAckSn().GetValue();
            int nackSn = hdr.PopNack();
            while (nackSn >= 0)
            {
                rec.nacks.push_back(nackSn);
                nackSn = hdr.PopNack();
            }
            txStatuses.push_back(rec);
        }

        if (forward != nullptr)
        {
            forward->TransmitPdu(params);
            return;
        }

        if (peer == nullptr)
        {
            return;
        }

        if (rec.isData && dropOnceDataSns.count(rec.sn) > 0)
        {
            dropOnceDataSns.erase(rec.sn);
            return;
        }

        NrMacSapUser::ReceivePduParameters rx{};
        rx.p = params.pdu->Copy();
        rx.rnti = params.rnti;
        rx.lcid = params.lcid;
        if (delay > Seconds(0))
        {
            Simulator::Schedule(delay, &NrMacSapUser::ReceivePdu, peer, rx);
        }
        else
        {
            peer->ReceivePdu(rx);
        }
    }

    /**
     * Record NrRlcAm BSR parameters and optionally forward to real MAC or schedule a single
     * BSR-driven TxOpportunity.
     *
     * @param params Buffer status report parameters from NrRlcAm.
     */
    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        RlcAmBsrRecord rec;
        rec.time = Simulator::Now();
        rec.lcid = params.lcid;
        rec.txQueueSize = params.txQueueSize;
        rec.retxQueueSize = params.retxQueueSize;
        rec.statusPduSize = params.statusPduSize;
        bsrLog.push_back(rec);
        lastBsr = params;

        if (forward != nullptr)
        {
            forward->BufferStatusReport(params);
            return;
        }

        if (bsrDrivenRlc != nullptr &&
            (params.txQueueSize > 0 || params.retxQueueSize > 0 || params.statusPduSize > 0) &&
            !pendingGrant.IsPending())
        {
            NrMacSapUser::TxOpportunityParameters opp{};
            opp.bytes = grantBytes;
            opp.rnti = params.rnti;
            opp.lcid = params.lcid;
            pendingGrant = Simulator::Schedule(grantDelay,
                                               &NrMacSapUser::NotifyTxOpportunity,
                                               bsrDrivenRlc,
                                               opp);
        }
    }

    /**
     * Cancel any pending BSR-driven grant event before object disposal.
     */
    void CancelPending()
    {
        pendingGrant.Cancel();
    }

    NrMacSapProvider* forward{nullptr};     ///< Optional real NrUeMac SAP provider
    NrMacSapUser* peer{nullptr};            ///< Optional peer RLC MAC SAP user
    NrMacSapUser* bsrDrivenRlc{nullptr};    ///< Optional local RLC granted strictly on BSR
    Time delay{Seconds(0)};                 ///< One-way propagation delay to peer RLC
    Time grantDelay{MilliSeconds(1)};       ///< Delay from BSR to BSR-driven TxOpportunity
    uint32_t grantBytes{100};               ///< Bytes granted per BSR-driven TxOpportunity
    std::set<uint16_t> dropOnceDataSns;     ///< Data SNs dropped once on first TX
    EventId pendingGrant;                   ///< Pending BSR-driven grant event
    BufferStatusReportParameters lastBsr{}; ///< Most recent BSR parameters
    std::vector<RlcAmBsrRecord> bsrLog;     ///< Full timestamped BSR history
    std::vector<RlcAmPduRecord> txDatas;    ///< Captured AMD DATA PDUs
    std::vector<RlcAmPduRecord> txStatuses; ///< Captured STATUS control PDUs
};

/**
 * @ingroup tests
 * @brief UE PHY spy extending UlRetxCapturePhySapProvider with deterministic UL BSR TB loss
 *        and SR interception for NrRlcAm deadlock recovery tests.
 */
class RlcAmUlPhyDropSpy : public UlRetxCapturePhySapProvider
{
  public:
    /**
     * Optionally drop an entire UL TB (including SHORT_BSR CE) before delegating to base spy.
     *
     * @param p Transmitted UL MAC sub-PDU.
     * @param sfn Slot frame/subframe/slot identifier.
     * @param symStart Starting OFDM symbol.
     * @param rnti UE RNTI.
     */
    void SendMacPdu(const Ptr<Packet>& p,
                    const SfnSf& sfn,
                    uint8_t symStart,
                    uint16_t rnti) override
    {
        if (dropEntireUlTb)
        {
            totalMacBytes += p->GetSize();
            NrRadioBearerTag tag;
            if (p->PeekPacketTag(tag) && tag.GetLcid() == NrMacHeaderFsUl::SHORT_BSR)
            {
                ++droppedBsrTbCount;
                sawShortBsr = true;
            }
            return;
        }
        UlRetxCapturePhySapProvider::SendMacPdu(p, sfn, symStart, rnti);
    }

    /**
     * Optionally intercept SR control messages without forwarding to gNB scheduler so the test
     * can inject a deterministic bootstrap BSR-only UL grant.
     *
     * @param msg Control message transmitted by UE MAC.
     */
    void SendControlMessage(Ptr<NrControlMessage> msg) override
    {
        if (interceptSr && msg && msg->GetMessageType() == NrControlMessage::SR)
        {
            ++srCount;
            return;
        }
        UlRetxCapturePhySapProvider::SendControlMessage(msg);
    }

    bool dropEntireUlTb{false};     ///< Drop both SHORT_BSR and DATA sub-PDUs when true
    bool interceptSr{false};        ///< Record SR without forwarding to scheduler when true
    uint32_t droppedBsrTbCount{0};  ///< Count of dropped SHORT_BSR TBs
};

/**
 * @ingroup tests
 * @brief Verify NrRlcAm does not deadlock SRB1 (LCID 1) or standard AM DRBs (LCID 3) when a
 *        STATUS PDU NACK covers POLL_SN or when t-PollRetransmit expires with a lost UL BSR TB
 *        or undersized grant (3GPP TS 38.322 Sec. 5.3.2, 5.5; TS 38.321 Sec. 5.4.5).
 */
class NrRlcAmStatusNackAndPollRetxBsrTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrRlcAmStatusNackAndPollRetxBsrTestCase()
        : TestCase("NrRlcAm STATUS NACK covering POLL_SN and ExpirePollRetransmitTimer BSR and "
                   "m_bsrTimer re-arming regression (TS 38.322 Sec. 5.3.2, 5.5; TS 38.321 "
                   "Sec. 5.4.5)")
    {
    }

  private:
    /**
     * Create a packet filled uniformly with @p marker for byte-level integrity checks.
     *
     * @param size SDU payload size in bytes.
     * @param marker Uniform fill byte value.
     * @return Newly created packet.
     */
    static Ptr<Packet> MakeUniformPacket(uint32_t size, uint8_t marker)
    {
        std::vector<uint8_t> buf(size, marker);
        return Create<Packet>(buf.data(), size);
    }

    /**
     * Build a serialized NrRlcAm STATUS PDU carrying @p ackSn and @p nacks.
     *
     * @param ackSn STATUS PDU ACK_SN.
     * @param nacks List of NACKed sequence numbers.
     * @return Serialized STATUS PDU packet with NrRlcTag attached.
     */
    static Ptr<Packet> MakeRlcAmStatusPdu(uint16_t ackSn, const std::vector<int>& nacks)
    {
        NrRlcAmHeader hdr;
        hdr.SetControlPdu(NrRlcAmHeader::STATUS_PDU);
        hdr.SetAckSn(nr::SequenceNumber10(ackSn));
        for (int n : nacks)
        {
            hdr.PushNack(n);
        }
        Ptr<Packet> pkt = Create<Packet>();
        pkt->AddHeader(hdr);
        NrRlcTag tag(Simulator::Now());
        pkt->AddByteTag(tag, 1, hdr.GetSerializedSize());
        return pkt;
    }

    /**
     * Build a new-TX UL DCI message for RNTI 1 with transport block size @p tbSize.
     *
     * @param tbSize Transport block size in bytes.
     * @param harqId HARQ process ID.
     * @return Newly constructed NrUlDciMessage.
     */
    static Ptr<NrUlDciMessage> MakeUlDci(uint32_t tbSize, uint8_t harqId)
    {
        auto dci = std::make_shared<DciInfoElementTdma>(1,
                                                        DciInfoElementTdma::UL,
                                                        1,
                                                        12,
                                                        10,
                                                        1,
                                                        nullptr,
                                                        tbSize,
                                                        1,
                                                        0,
                                                        DciInfoElementTdma::DATA,
                                                        0,
                                                        1);
        dci->m_harqProcess = harqId;
        Ptr<NrUlDciMessage> msg = Create<NrUlDciMessage>(dci);
        msg->SetKDelay(0);
        return msg;
    }

    /**
     * Build a logical channel configuration for SRB1 (LCID 1) or standard AM DRB (LCID 3).
     *
     * @param lcid Logical channel ID (1 for SRB1, 3 for AM DRB).
     * @param lcg Logical channel group (0 for SRB1, 1 for AM DRB).
     * @return Logical channel configuration.
     */
    static NrUeCmacSapProvider::LogicalChannelConfig MakeLcConfig(uint8_t lcid, uint8_t lcg)
    {
        NrUeCmacSapProvider::LogicalChannelConfig lc{};
        lc.priority = (lcid == 1) ? 1 : 2;
        lc.fiveQi = (lcid == 1) ? NrQosFlow::GBR_CONV_VOICE : NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
        lc.prioritizedBitRateKbps = (lcid == 1) ? 65535 : 1000;
        lc.bucketSizeDurationMs = (lcid == 1) ? 65535 : 100;
        lc.logicalChannelGroup = lcg;
        return lc;
    }

    /**
     * Configure a real NrMacSchedulerTdmaRR for single-UE closed-loop UL tests.
     *
     * @param scheduler Target TDMA RR scheduler.
     * @param schedUser SCHED SAP user collecting UL DCIs.
     * @param cschedUser CSCHED SAP user.
     * @param lcid Logical channel ID to configure.
     * @param lcg Logical channel group for @p lcid.
     */
    static void ConfigureUlScheduler(Ptr<NrMacSchedulerTdmaRR> scheduler,
                                     UlRetxDciCollectorSchedSapUser* schedUser,
                                     UlRetxNullCschedSapUser* cschedUser,
                                     uint8_t lcid,
                                     uint8_t lcg)
    {
        scheduler->SetAttribute("FixedMcsUl", BooleanValue(true));
        scheduler->SetAttribute("StartingMcsUl", UintegerValue(14));
        scheduler->InstallDlAmc(CreateObject<NrAmc>());
        scheduler->InstallUlAmc(CreateObject<NrAmc>());
        scheduler->SetMacSchedSapUser(schedUser);
        scheduler->SetMacCschedSapUser(cschedUser);

        NrMacCschedSapProvider::CschedCellConfigReqParameters cell{};
        cell.m_dlBandwidth = 25;
        cell.m_ulBandwidth = 25;
        scheduler->GetMacCschedSapProvider()->CschedCellConfigReq(cell);

        NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
        ueCfg.m_rnti = 1;
        ueCfg.m_beamId = BeamId(0, 0);
        scheduler->GetMacCschedSapProvider()->CschedUeConfigReq(ueCfg);
        scheduler->SetDlCtrlSyms(1);
        scheduler->SetUlCtrlSyms(1);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcReq{};
        lcReq.m_rnti = 1;
        nr::LogicalChannelConfigListElement_s lcElem{};
        lcElem.m_logicalChannelIdentity = lcid;
        lcElem.m_logicalChannelGroup = lcg;
        lcElem.m_direction = nr::LogicalChannelConfigListElement_s::DIR_BOTH;
        lcElem.m_fiveQi =
            (lcid == 1) ? NrQosFlow::GBR_CONV_VOICE : NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
        lcReq.m_logicalChannelConfigList.push_back(lcElem);
        scheduler->GetMacCschedSapProvider()->CschedLcConfigReq(lcReq);
    }

    /**
     * Subtest 1: Verify NrRlcAm::DoReceivePdu() emits an immediate BSR and re-arms m_bsrTimer
     * when a STATUS PDU NACKs SN=0 while covering POLL_SN (SN=1) after m_bsrTimer has already
     * stopped under NTN timer ratios (BufferStatusReportTimer=20 ms, PollRetransmitTimer=300 ms,
     * ReorderingTimer=150 ms).
     *
     * @param lcid Logical channel ID (1 for SRB1, 3 for standard AM DRB).
     */
    void RunStatusNackImmediateAndPeriodicBsr(uint8_t lcid)
    {
        Config::Reset();
        const std::string tag =
            std::string("[StatusNackBsr LCID=") + std::to_string(lcid) + "] ";
        const uint32_t sduBytes = 40;
        const uint32_t expectedPduBytes = sduBytes + 4; // 4 B NrRlcAm fixed header

        RlcAmSpyMacProvider txMac;
        RlcAmSpyMacProvider rxMac;
        UlRetxSduVerifier txUser;
        UlRetxSduVerifier rxUser;

        Ptr<NrRlcAm> txRlc = CreateObject<NrRlcAm>();
        Ptr<NrRlcAm> rxRlc = CreateObject<NrRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            txMac.CancelPending();
            rxMac.CancelPending();
            txMac.peer = nullptr;
            rxMac.peer = nullptr;
            for (Ptr<NrRlcAm>* ptr : {&txRlc, &rxRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            Simulator::Destroy();
        });

        txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(300)));
        txRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        txRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(20)));
        txRlc->SetAttribute("TxOpportunityForRetxAlwaysBigEnough", BooleanValue(false));

        rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        rxRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(300)));
        rxRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(20)));

        txRlc->SetRnti(1);
        txRlc->SetLcId(lcid);
        rxRlc->SetRnti(1);
        rxRlc->SetLcId(lcid);

        txMac.peer = rxRlc->GetNrMacSapUser();
        txMac.dropOnceDataSns = {0};
        txRlc->SetNrMacSapProvider(&txMac);
        rxRlc->SetNrMacSapProvider(&rxMac);
        txRlc->SetNrRlcSapUser(&txUser);
        rxRlc->SetNrRlcSapUser(&rxUser);

        std::size_t bsrCountAtT25 = 0;
        std::size_t bsrCountBeforeStatus = 0;
        std::size_t bsrCountImmediatelyAfterStatus = 0;
        std::size_t bsrCountBeforeRetxGrant = 0;
        std::size_t bsrCountAfterFinalAck = 0;
        std::size_t txDataCountAfterFinalAck = 0;

        // t = 1 ms: transmit SN=0 (dropped) and SN=1 (received, sets POLL_SN=1, arms 300 ms
        // m_pollRetransmitTimer and 20 ms m_bsrTimer). Buffers are now empty.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            NrMacSapUser::TxOpportunityParameters opp{100, 0, 0, 0, 1, lcid};
            txRlc->DoTransmitPdcpPdu(MakeUniformPacket(sduBytes, 0xA1));
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
            txRlc->DoTransmitPdcpPdu(MakeUniformPacket(sduBytes, 0xB2));
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        // Verify m_bsrTimer stopped at t = 21 ms while TX/RETX buffers were empty.
        Simulator::Schedule(MilliSeconds(25), [&]() { bsrCountAtT25 = txMac.bsrLog.size(); });

        // t = 50 ms: STATUS(ACK_SN=2, NACK={0}) covers POLL_SN=1 (cancels m_pollRetransmitTimer)
        // and moves SN=0 into m_retxBuffer. Must emit BSR immediately and re-arm m_bsrTimer.
        Simulator::Schedule(MilliSeconds(50), [&]() {
            bsrCountBeforeStatus = txMac.bsrLog.size();
            txRlc->GetNrMacSapUser()->ReceivePdu({MakeRlcAmStatusPdu(2, {0}), 1, lcid});
            bsrCountImmediatelyAfterStatus = txMac.bsrLog.size();
        });

        // Hold grants across 3 BufferStatusReportTimer periods (70, 90, 110 ms), then grant retx.
        Simulator::Schedule(MilliSeconds(120), [&]() {
            bsrCountBeforeRetxGrant = txMac.bsrLog.size();
            NrMacSapUser::TxOpportunityParameters opp{100, 0, 1, 0, 1, lcid};
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        // t = 125 ms: final STATUS(ACK_SN=2, NACK={}) positively ACKs SN=0.
        Simulator::Schedule(MilliSeconds(125), [&]() {
            txRlc->GetNrMacSapUser()->ReceivePdu({MakeRlcAmStatusPdu(2, {}), 1, lcid});
            bsrCountAfterFinalAck = txMac.bsrLog.size();
            txDataCountAfterFinalAck = txMac.txDatas.size();
        });

        Simulator::Stop(MilliSeconds(500));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(bsrCountBeforeStatus,
                              bsrCountAtT25,
                              tag << "Precondition: m_bsrTimer must have stopped while empty "
                                     "between t=25 ms and t=50 ms");
        NS_TEST_EXPECT_MSG_GT(bsrCountImmediatelyAfterStatus,
                              bsrCountBeforeStatus,
                              tag << "DoReceivePdu() must immediately call "
                                     "DoTransmitBufferStatusReport() when STATUS NACK moves SN=0 "
                                     "into m_retxBuffer");
        if (bsrCountImmediatelyAfterStatus > bsrCountBeforeStatus)
        {
            const RlcAmBsrRecord& imm = txMac.bsrLog[bsrCountBeforeStatus];
            NS_TEST_EXPECT_MSG_EQ(imm.time,
                                  MilliSeconds(50),
                                  tag << "Immediate retx BSR must fire upon STATUS receipt");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(imm.lcid),
                                  static_cast<uint32_t>(lcid),
                                  tag << "Immediate retx BSR LCID must match");
            NS_TEST_EXPECT_MSG_EQ(imm.retxQueueSize,
                                  expectedPduBytes,
                                  tag << "Immediate retx BSR must report full 44 B SN=0 PDU size");
            NS_TEST_EXPECT_MSG_EQ(imm.txQueueSize,
                                  0u,
                                  tag << "Immediate retx BSR txQueueSize must be 0");
        }

        uint32_t periodicRetxBsrs = 0;
        for (std::size_t i = bsrCountImmediatelyAfterStatus; i < bsrCountBeforeRetxGrant; ++i)
        {
            const RlcAmBsrRecord& rec = txMac.bsrLog[i];
            if (rec.time > MilliSeconds(50) && rec.time < MilliSeconds(120) &&
                rec.retxQueueSize == expectedPduBytes)
            {
                ++periodicRetxBsrs;
            }
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            periodicRetxBsrs,
            3u,
            tag << "DoReceivePdu() must re-arm m_bsrTimer so periodic BSRs fire at 70, 90, 110 ms "
                   "while SN=0 remains in m_retxBuffer");

        NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                              2u,
                              tag << "Peer RX must deliver both SDUs in order after SN=0 retx");
        if (rxUser.rxSizes.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[0], sduBytes, tag << "SDU 0 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[0]),
                                  0xA1u,
                                  tag << "SDU 0 marker");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[0], true, tag << "SDU 0 integrity");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[1], sduBytes, tag << "SDU 1 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[1]),
                                  0xB2u,
                                  tag << "SDU 1 marker");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[1], true, tag << "SDU 1 integrity");
        }

        NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                              bsrCountAfterFinalAck,
                              tag << "No further BSRs may fire after final ACK empties all "
                                     "buffers");
        NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.size(),
                              txDataCountAfterFinalAck,
                              tag << "No spurious retransmissions may occur after final ACK");
    }

    /**
     * Subtest 2: Two-peer NTN BSR-driven closed loop (50 ms one-way delay / 100 ms RTT,
     * BufferStatusReportTimer=20 ms, ReorderingTimer=150 ms, PollRetransmitTimer=300 ms).
     * Grants are issued strictly in response to BSRs on both peers. When SN=0 is lost and SN=1
     * (POLL_SN=1) triggers RX t-Reordering expiry, RX sends STATUS(ACK_SN=2, NACK={0}) which
     * arrives before t-PollRetransmit and cancels it; TX must emit a BSR and recover SN=0
     * instead of permanently deadlocking with zero running timers on either side.
     *
     * @param lcid Logical channel ID (1 for SRB1, 3 for standard AM DRB).
     */
    void RunTwoPeerNtnBsrDrivenDeadlockRecovery(uint8_t lcid)
    {
        Config::Reset();
        const std::string tag =
            std::string("[TwoPeerNtnDeadlock LCID=") + std::to_string(lcid) + "] ";
        const uint32_t sduBytes = 40;
        const uint32_t expectedPduBytes = sduBytes + 4;

        RlcAmSpyMacProvider txMac;
        RlcAmSpyMacProvider rxMac;
        UlRetxSduVerifier txUser;
        UlRetxSduVerifier rxUser;

        Ptr<NrRlcAm> txRlc = CreateObject<NrRlcAm>();
        Ptr<NrRlcAm> rxRlc = CreateObject<NrRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            txMac.CancelPending();
            rxMac.CancelPending();
            txMac.peer = nullptr;
            rxMac.peer = nullptr;
            txMac.bsrDrivenRlc = nullptr;
            rxMac.bsrDrivenRlc = nullptr;
            for (Ptr<NrRlcAm>* ptr : {&txRlc, &rxRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            Simulator::Destroy();
        });

        txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(300)));
        txRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        txRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(20)));
        txRlc->SetAttribute("TxOpportunityForRetxAlwaysBigEnough", BooleanValue(false));

        rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        rxRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(300)));
        rxRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(20)));
        rxRlc->SetAttribute("TxOpportunityForRetxAlwaysBigEnough", BooleanValue(false));

        txRlc->SetRnti(1);
        txRlc->SetLcId(lcid);
        rxRlc->SetRnti(1);
        rxRlc->SetLcId(lcid);

        txMac.peer = rxRlc->GetNrMacSapUser();
        rxMac.peer = txRlc->GetNrMacSapUser();
        txMac.bsrDrivenRlc = txRlc->GetNrMacSapUser();
        rxMac.bsrDrivenRlc = rxRlc->GetNrMacSapUser();
        txMac.delay = MilliSeconds(50);
        rxMac.delay = MilliSeconds(50);
        txMac.grantDelay = MilliSeconds(1);
        rxMac.grantDelay = MilliSeconds(1);
        txMac.grantBytes = 100;
        rxMac.grantBytes = 32;
        txMac.dropOnceDataSns = {0};

        txRlc->SetNrMacSapProvider(&txMac);
        rxRlc->SetNrMacSapProvider(&rxMac);
        txRlc->SetNrRlcSapUser(&txUser);
        rxRlc->SetNrRlcSapUser(&rxUser);

        // Separate arrival times so SN=0 (dropped) and SN=1 (received, POLL_SN=1) are distinct
        // AMD PDUs, and TX's m_bsrTimer stops at t = 23 ms while TX/RETX buffers are empty.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            txRlc->DoTransmitPdcpPdu(MakeUniformPacket(sduBytes, 0xC1));
        });
        Simulator::Schedule(MilliSeconds(3), [&]() {
            txRlc->DoTransmitPdcpPdu(MakeUniformPacket(sduBytes, 0xD2));
        });

        Simulator::Stop(MilliSeconds(1000));
        Simulator::Run();

        bool rxSentNack0CoveringPollSn1 = false;
        for (const auto& st : rxMac.txStatuses)
        {
            if (st.ackSn == 2u && st.nacks.size() == 1u && st.nacks[0] == 0)
            {
                rxSentNack0CoveringPollSn1 = true;
                break;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(
            rxSentNack0CoveringPollSn1,
            true,
            tag << "Precondition: RX t-Reordering expiry must emit STATUS(ACK_SN=2, NACK={0}) "
                   "covering POLL_SN=1");

        bool txEmittedRetxBsrAfterStatus = false;
        for (const auto& bsr : txMac.bsrLog)
        {
            if (bsr.time >= MilliSeconds(250) && bsr.retxQueueSize == expectedPduBytes)
            {
                txEmittedRetxBsrAfterStatus = true;
                break;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(txEmittedRetxBsrAfterStatus,
                              true,
                              tag << "TX must emit retx BSR on STATUS NACK covering POLL_SN "
                                     "instead of permanently deadlocking");

        uint32_t sn0RetxBefore400Ms = 0;
        for (const auto& d : txMac.txDatas)
        {
            if (d.sn == 0 && d.time >= MilliSeconds(250) && d.time < MilliSeconds(400))
            {
                ++sn0RetxBefore400Ms;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(sn0RetxBefore400Ms,
                              1u,
                              tag << "TX must retransmit SN=0 promptly after STATUS NACK arrives");

        NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                              2u,
                              tag << "RX must deliver both SDUs without permanent NTN deadlock");
        if (rxUser.rxSizes.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[0], sduBytes, tag << "SDU 0 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[0]),
                                  0xC1u,
                                  tag << "SDU 0 marker");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[0], true, tag << "SDU 0 integrity");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[1], sduBytes, tag << "SDU 1 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[1]),
                                  0xD2u,
                                  tag << "SDU 1 marker");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[1], true, tag << "SDU 1 integrity");
        }

        uint32_t lateBsrs = 0;
        for (const auto& bsr : txMac.bsrLog)
        {
            if (bsr.time >= MilliSeconds(450))
            {
                ++lateBsrs;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(lateBsrs,
                              0u,
                              tag << "TX must return cleanly to idle after final STATUS ACK");
    }

    /**
     * Subtest 3: Verify NrRlcAm::ExpirePollRetransmitTimer() not only sends an immediate BSR
     * but also re-arms m_bsrTimer so periodic BSRs continue while m_retxBufferSize > 0.
     *
     * @param lcid Logical channel ID (1 for SRB1, 3 for standard AM DRB).
     */
    void RunExpirePollRetransmitTimerReArmsBsrTimer(uint8_t lcid)
    {
        Config::Reset();
        const std::string tag =
            std::string("[ExpirePollRetxBsrTimer LCID=") + std::to_string(lcid) + "] ";
        const uint32_t sduBytes = 40;
        const uint32_t expectedPduBytes = sduBytes + 4;

        RlcAmSpyMacProvider txMac;
        UlRetxSduVerifier txUser;
        Ptr<NrRlcAm> txRlc = CreateObject<NrRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            txMac.CancelPending();
            if (txRlc)
            {
                txRlc->SetNrMacSapProvider(nullptr);
                txRlc->SetNrRlcSapUser(nullptr);
                txRlc->Dispose();
                txRlc = nullptr;
            }
            Simulator::Destroy();
        });

        txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        txRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(200)));
        txRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(100)));
        txRlc->SetAttribute("TxOpportunityForRetxAlwaysBigEnough", BooleanValue(false));
        txRlc->SetRnti(1);
        txRlc->SetLcId(lcid);
        txRlc->SetNrMacSapProvider(&txMac);
        txRlc->SetNrRlcSapUser(&txUser);

        std::size_t bsrCountAtT25 = 0;
        std::size_t bsrCountAtT195 = 0;
        std::size_t bsrCountAtT205 = 0;
        std::size_t bsrCountBeforeGrant = 0;
        std::size_t bsrCountAfterAck = 0;

        // t = 1 ms: transmit SN=0 (44 B, P=1 -> m_pollRetransmitTimer at t=201 ms, m_bsrTimer at
        // t=21 ms). m_bsrTimer stops at t=21 ms while TX/RETX buffers are empty.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            txRlc->DoTransmitPdcpPdu(MakeUniformPacket(sduBytes, 0x5A));
            NrMacSapUser::TxOpportunityParameters opp{100, 0, 0, 0, 1, lcid};
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        Simulator::Schedule(MilliSeconds(25), [&]() { bsrCountAtT25 = txMac.bsrLog.size(); });
        Simulator::Schedule(MilliSeconds(195), [&]() { bsrCountAtT195 = txMac.bsrLog.size(); });
        Simulator::Schedule(MilliSeconds(205), [&]() { bsrCountAtT205 = txMac.bsrLog.size(); });

        // Hold grants across 3 BSR timer periods after t=201 ms (221, 241, 261 ms), then grant.
        Simulator::Schedule(MilliSeconds(270), [&]() {
            bsrCountBeforeGrant = txMac.bsrLog.size();
            NrMacSapUser::TxOpportunityParameters opp{100, 0, 1, 0, 1, lcid};
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity(opp);
        });

        Simulator::Schedule(MilliSeconds(275), [&]() {
            txRlc->GetNrMacSapUser()->ReceivePdu({MakeRlcAmStatusPdu(1, {}), 1, lcid});
            bsrCountAfterAck = txMac.bsrLog.size();
        });

        Simulator::Stop(MilliSeconds(550));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(bsrCountAtT195,
                              bsrCountAtT25,
                              tag << "Precondition: m_bsrTimer must stop while buffers are empty");
        NS_TEST_EXPECT_MSG_EQ(bsrCountAtT205,
                              bsrCountAtT195 + 1u,
                              tag << "ExpirePollRetransmitTimer() must emit an immediate BSR at "
                                     "t=201 ms");
        if (bsrCountAtT205 > bsrCountAtT195)
        {
            const RlcAmBsrRecord& imm = txMac.bsrLog[bsrCountAtT195];
            NS_TEST_EXPECT_MSG_EQ(imm.time,
                                  MilliSeconds(201),
                                  tag << "Immediate BSR must fire when PollRetransmitTimer "
                                         "expires");
            NS_TEST_EXPECT_MSG_EQ(imm.retxQueueSize,
                                  expectedPduBytes,
                                  tag << "Immediate BSR must advertise 44 B SN=0 in retxBuffer");
        }

        uint32_t periodicFollowUpBsrs = 0;
        for (std::size_t i = bsrCountAtT205; i < bsrCountBeforeGrant; ++i)
        {
            const RlcAmBsrRecord& rec = txMac.bsrLog[i];
            if (rec.time > MilliSeconds(201) && rec.time < MilliSeconds(270) &&
                rec.retxQueueSize == expectedPduBytes)
            {
                ++periodicFollowUpBsrs;
            }
        }
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            periodicFollowUpBsrs,
            3u,
            tag << "ExpirePollRetransmitTimer() must re-arm m_bsrTimer so periodic BSRs fire at "
                   "221, 241, 261 ms while m_retxBufferSize > 0");
        NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.size(),
                              2u,
                              tag << "Initial TX + single retx must occur");
        NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                              bsrCountAfterAck,
                              tag << "No further BSRs may fire after final STATUS ACK");
    }

    /**
     * Subtest 4A: Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcAm UL recovery on
     * STATUS PDU NACK covering POLL_SN, both cleanly and when the first UL SHORT_BSR TB after
     * STATUS NACK is dropped on the air (requiring re-armed m_bsrTimer to re-trigger SR).
     *
     * @param lcid Logical channel ID (1 for SRB1, 3 for standard AM DRB).
     * @param lcg Logical channel group (0 for SRB1, 1 for AM DRB).
     * @param dropFirstBsrTb If true, drop the first bootstrap UL SHORT_BSR TB after STATUS NACK.
     */
    void RunRealUeMacStatusNackClosedLoopRecovery(uint8_t lcid, uint8_t lcg, bool dropFirstBsrTb)
    {
        Config::Reset();
        const std::string tag = std::string("[RealUeMacStatusNack LCID=") + std::to_string(lcid) +
                                (dropFirstBsrTb ? " LostBsrTB] " : " Clean] ");
        const uint32_t sduBytes = 40;

        UlRetxNullCschedSapUser cschedUser;
        UlRetxDciCollectorSchedSapUser schedUser;
        RlcAmUlPhyDropSpy uePhy;
        RlcAmSpyMacProvider spyMac;
        RlcAmSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcAm> ueRlc = CreateObject<NrRlcAm>();
        Ptr<NrRlcAm> gnbRlc = CreateObject<NrRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            spyMac.CancelPending();
            gnbMockMac.CancelPending();
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            spyMac.forward = nullptr;
            for (Ptr<NrRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureUlScheduler(scheduler, &schedUser, &cschedUser, lcid, lcg);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(0)));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(300)));
        ueRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        ueRlc->SetAttribute("TxOpportunityForRetxAlwaysBigEnough", BooleanValue(false));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(lcid);

        gnbRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(lcid);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeLcConfig(lcid, lcg),
                                             ueRlc->GetNrMacSapUser());

        uint32_t srCountBeforeStatus = 0;
        std::size_t bsrCountQuietStart = 0;
        std::size_t bsrCountBeforeStatus = 0;
        bool droppedSn0 = false;
        auto stepRealSlot = [&]() {
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            schedUser.ulDcis.clear();
            NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
            req.m_snfSf = uePhy.currentSlot;
            req.m_slotType = LteNrTddSlotType::UL;
            scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
            if (!schedUser.ulDcis.empty())
            {
                Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                dciMsg->SetKDelay(0);
                // Drop only the first transmitted AMD PDU (SN=0); deliver all remaining segments
                // and SDU 1 PDUs so gNB waits strictly for SN=0 retransmission.
                if (!droppedSn0 && !spyMac.txDatas.empty())
                {
                    droppedSn0 = true;
                    uePhy.dropAllData = false;
                }
                ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
                if (!droppedSn0 && !spyMac.txDatas.empty())
                {
                    droppedSn0 = true;
                    uePhy.dropAllData = false;
                }
            }
        };

        // Phase 1: transmit SDU 0 (SN=0 dropped on air) at t=1 ms and drain all remaining
        // segments (LCID=3 splits a 40 B SDU into 40 B + 7 B + 5 B across BSR timer refreshes
        // because NrUeMac::SendTxData does not add the 4 B SRB1 header cushion for DRBs).
        Simulator::Schedule(MilliSeconds(1), [&]() {
            uePhy.dropAllData = true;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(sduBytes, 0x11),
                                                           1,
                                                           lcid});
        });
        for (uint32_t tMs = 2; tMs <= 48; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), stepRealSlot);
        }

        Simulator::Schedule(MilliSeconds(49), [&]() {
            uePhy.dropAllData = false;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(sduBytes, 0x22),
                                                           1,
                                                           lcid});
        });
        for (uint32_t tMs = 50; tMs <= 96; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), stepRealSlot);
        }

        // Verify quiet window (t=120..145 ms): m_txonBufferSize == 0 and m_bsrTimer has stopped.
        Simulator::Schedule(MilliSeconds(120), [&]() { bsrCountQuietStart = spyMac.bsrLog.size(); });

        // t = 150 ms (< PollRetransmitTimer=300 ms after last TX <= 96 ms): deliver
        // STATUS(ACK_SN=lastSn+1, NACK={0}) covering POLL_SN=lastSn (cancels poll timer).
        Simulator::Schedule(MilliSeconds(150), [&]() {
            bsrCountBeforeStatus = spyMac.bsrLog.size();
            srCountBeforeStatus = uePhy.srCount;
            if (dropFirstBsrTb)
            {
                uePhy.interceptSr = true;
            }
            const uint16_t ackSn =
                spyMac.txDatas.empty() ? 2u : static_cast<uint16_t>(spyMac.txDatas.back().sn + 1u);
            ueRlc->GetNrMacSapUser()->ReceivePdu({MakeRlcAmStatusPdu(ackSn, {0}), 1, lcid});
        });

        if (dropFirstBsrTb)
        {
            // t = 151 ms: let NrUeMac emit SR #1 (intercepted so we can feed a bootstrap BSR-only
            // UL grant whose SHORT_BSR TB is lost on the air at t = 152 ms).
            Simulator::Schedule(MilliSeconds(151), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            });
            Simulator::Schedule(MilliSeconds(152), [&]() {
                if (uePhy.srCount > srCountBeforeStatus)
                {
                    uePhy.ResetSlotCapture();
                    uePhy.currentSlot.Add(1);
                    ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
                    uePhy.dropEntireUlTb = true;
                    ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(8, 7));
                    uePhy.dropEntireUlTb = false;
                }
                uePhy.interceptSr = false;
            });
        }

        // Step closed-loop real scheduler + UE MAC up to t = 240 ms (well before poll timer
        // expiry at >= 350 ms).
        const uint32_t loopStartMs = dropFirstBsrTb ? 153u : 151u;
        for (uint32_t tMs = loopStartMs; tMs <= 240; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), stepRealSlot);
        }

        Simulator::Stop(MilliSeconds(250));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(droppedSn0,
                              true,
                              tag << "Precondition: SN=0 must be dropped on initial TX");
        NS_TEST_EXPECT_MSG_EQ(bsrCountBeforeStatus,
                              bsrCountQuietStart,
                              tag << "Precondition: m_bsrTimer must have stopped while empty "
                                     "before STATUS NACK arrives");
        if (dropFirstBsrTb)
        {
            NS_TEST_EXPECT_MSG_EQ(uePhy.droppedBsrTbCount,
                                  1u,
                                  tag << "Initial UL SHORT_BSR TB after STATUS NACK must be sent "
                                         "and dropped");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(uePhy.srCount,
                                        srCountBeforeStatus + 2u,
                                        tag << "Re-armed m_bsrTimer must re-trigger SR after lost "
                                               "UL BSR TB");
        }
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              2u,
                              tag << "Closed-loop real scheduler + NrUeMac + NrRlcAm must recover "
                                     "SN=0 and deliver both SDUs before PollRetransmitTimer");
        if (gnbUser.rxSizes.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], sduBytes, tag << "SDU 0 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x11u,
                                  tag << "SDU 0 marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "SDU 0 integrity");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[1], sduBytes, tag << "SDU 1 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[1]),
                                  0x22u,
                                  tag << "SDU 1 marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[1], true, tag << "SDU 1 integrity");
        }
    }

    /**
     * Subtest 4B: Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcAm UL recovery when
     * ExpirePollRetransmitTimer() fires and its single bootstrap UL BSR TB is lost on the air.
     * Without re-arming m_bsrTimer, NrUeMac remains stuck in SR ACTIVE and permanently deadlocks.
     *
     * @param lcid Logical channel ID (1 for SRB1, 3 for standard AM DRB).
     * @param lcg Logical channel group (0 for SRB1, 1 for AM DRB).
     */
    void RunRealUeMacExpirePollRetxLostBsrTbRecovery(uint8_t lcid, uint8_t lcg)
    {
        Config::Reset();
        const std::string tag =
            std::string("[RealUeMacPollRetxLostBsrTb LCID=") + std::to_string(lcid) + "] ";
        const uint32_t sduBytes = 40;

        UlRetxNullCschedSapUser cschedUser;
        UlRetxDciCollectorSchedSapUser schedUser;
        RlcAmUlPhyDropSpy uePhy;
        RlcAmSpyMacProvider spyMac;
        RlcAmSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcAm> ueRlc = CreateObject<NrRlcAm>();
        Ptr<NrRlcAm> gnbRlc = CreateObject<NrRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            spyMac.CancelPending();
            gnbMockMac.CancelPending();
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            spyMac.forward = nullptr;
            for (Ptr<NrRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureUlScheduler(scheduler, &schedUser, &cschedUser, lcid, lcg);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(0)));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(200)));
        ueRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(100)));
        ueRlc->SetAttribute("TxOpportunityForRetxAlwaysBigEnough", BooleanValue(false));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(lcid);

        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(lcid);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeLcConfig(lcid, lcg),
                                             ueRlc->GetNrMacSapUser());

        uint32_t srCountBeforeExpiry = 0;
        std::size_t bsrCountQuietStart = 0;
        std::size_t bsrCountQuietEnd = 0;
        auto stepRealSlot = [&]() {
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            schedUser.ulDcis.clear();
            NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
            req.m_snfSf = uePhy.currentSlot;
            req.m_slotType = LteNrTddSlotType::UL;
            scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
            if (!schedUser.ulDcis.empty())
            {
                Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                dciMsg->SetKDelay(0);
                ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
            }
        };

        // Phase 1: transmit SDU 0 (all initial AMD PDUs dropped on air) and step through
        // t = 50 ms so LCID=3 finishes draining its 40->4->1->0 B remainder and m_bsrTimer stops.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            uePhy.dropAllData = true;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(sduBytes, 0x6E),
                                                           1,
                                                           lcid});
        });
        for (uint32_t tMs = 2; tMs <= 50; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), stepRealSlot);
        }

        // Verify quiet window (t=75..120 ms): m_bsrTimer must have stopped while buffers empty.
        Simulator::Schedule(MilliSeconds(75), [&]() { bsrCountQuietStart = spyMac.bsrLog.size(); });
        Simulator::Schedule(MilliSeconds(120), [&]() { bsrCountQuietEnd = spyMac.bsrLog.size(); });

        // Before PollRetransmitTimer expires (~202 ms for LCID=1, ~242 ms for LCID=3), arm SR
        // interception so the single bootstrap UL BSR TB after ExpirePollRetransmitTimer() is
        // dropped on the air.
        Simulator::Schedule(MilliSeconds(195), [&]() {
            uePhy.dropAllData = false;
            uePhy.interceptSr = true;
            srCountBeforeExpiry = uePhy.srCount;
        });

        bool droppedBootstrap = false;
        for (uint32_t tMs = 200; tMs <= 260; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
                if (!droppedBootstrap && uePhy.srCount > srCountBeforeExpiry)
                {
                    droppedBootstrap = true;
                    uePhy.dropEntireUlTb = true;
                    ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(8, 9));
                    uePhy.dropEntireUlTb = false;
                    uePhy.interceptSr = false;
                }
                else if (!uePhy.interceptSr)
                {
                    schedUser.ulDcis.clear();
                    NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
                    req.m_snfSf = uePhy.currentSlot;
                    req.m_slotType = LteNrTddSlotType::UL;
                    scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
                    if (!schedUser.ulDcis.empty())
                    {
                        Ptr<NrUlDciMessage> dciMsg =
                            Create<NrUlDciMessage>(schedUser.ulDcis.front());
                        dciMsg->SetKDelay(0);
                        ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
                    }
                }
            });
        }

        for (uint32_t tMs = 261; tMs <= 360; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), stepRealSlot);
        }

        Simulator::Stop(MilliSeconds(370));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(bsrCountQuietEnd,
                              bsrCountQuietStart,
                              tag << "Precondition: m_bsrTimer must stop while buffers are empty "
                                     "before PollRetransmitTimer expires");
        NS_TEST_EXPECT_MSG_EQ(uePhy.droppedBsrTbCount,
                              1u,
                              tag << "Precondition: initial UL BSR TB after "
                                     "ExpirePollRetransmitTimer() must be dropped once");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(uePhy.srCount,
                                    srCountBeforeExpiry + 2u,
                                    tag << "Re-armed m_bsrTimer must re-trigger SR in NrUeMac "
                                           "after lost UL BSR TB");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              1u,
                              tag << "gNB must receive retransmitted SDU 0 after m_bsrTimer "
                                     "recovers from lost UL BSR TB");
        if (gnbUser.rxSizes.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], sduBytes, tag << "SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x6Eu,
                                  tag << "SDU marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "SDU integrity");
        }
    }

    /**
     * Subtest 4C: Real NrUeMac + NrRlcAm recovery when an undersized UL grant (tbSize=29 ->
     * 22 B RLC TxOpp < 40/44 B SN=0 retx PDU) arrives after either ExpirePollRetransmitTimer()
     * or STATUS NACK covering POLL_SN. NrUeMac decrements its cached retxQueueSize while NrRlcAm
     * skips the oversized SN=0 PDU; only a re-armed m_bsrTimer restores retxQueueSize so a
     * subsequent sufficient grant (tbSize=100) can transmit SN=0 instead of deadlocking.
     *
     * @param lcid Logical channel ID (1 for SRB1, 3 for standard AM DRB).
     * @param lcg Logical channel group (0 for SRB1, 1 for AM DRB).
     * @param viaPollTimer True to trigger retx via ExpirePollRetransmitTimer(), false via STATUS
     *        PDU NACK covering POLL_SN.
     */
    void RunRealUeMacSmallGrantDeadlockRecovery(uint8_t lcid, uint8_t lcg, bool viaPollTimer)
    {
        Config::Reset();
        const std::string tag = std::string("[RealUeMacSmallGrant LCID=") + std::to_string(lcid) +
                                (viaPollTimer ? " PollTimer] " : " StatusNack] ");
        const uint32_t sduBytes = 40;

        RlcAmUlPhyDropSpy uePhy;
        RlcAmSpyMacProvider spyMac;
        RlcAmSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcAm> ueRlc = CreateObject<NrRlcAm>();
        Ptr<NrRlcAm> gnbRlc = CreateObject<NrRlcAm>();

        ScopedCleanupGuard cleanup([&]() {
            spyMac.CancelPending();
            gnbMockMac.CancelPending();
            uePhy.gnbRlcPeer = nullptr;
            spyMac.forward = nullptr;
            for (Ptr<NrRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            Simulator::Destroy();
        });

        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("PollRetransmitTimer",
                            TimeValue(viaPollTimer ? MilliSeconds(200) : MilliSeconds(300)));
        ueRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        ueRlc->SetAttribute("TxOpportunityForRetxAlwaysBigEnough", BooleanValue(false));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(lcid);

        gnbRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(lcid);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeLcConfig(lcid, lcg),
                                             ueRlc->GetNrMacSapUser());

        uint8_t nextHarqId = 0;
        auto sendDirectGrant = [&](uint32_t tbSize) {
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            ueMac->GetPhySapUser()->ReceiveControlMessage(
                MakeUlDci(tbSize, static_cast<uint8_t>(nextHarqId++ % 16)));
        };

        // Phase 1: transmit SDU 0 (SN=0 dropped; for LCID=3 also drain 4 B and 1 B tail segments
        // at t=22 ms and t=42 ms so m_txonBufferSize reaches 0 cleanly). For STATUS NACK path,
        // also transmit SDU 1 (received by gNB) so POLL_SN is past SN=0.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            uePhy.dropAllData = true;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(sduBytes, 0x3A),
                                                           1,
                                                           lcid});
            sendDirectGrant(100);
            if (lcid == 1)
            {
                uePhy.dropAllData = false;
                if (!viaPollTimer)
                {
                    ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(sduBytes,
                                                                                     0x4B),
                                                                   1,
                                                                   lcid});
                    sendDirectGrant(100);
                }
            }
        });

        if (lcid != 1)
        {
            // Drain LCID=3 SDU 0 tail segments (SN=1: 7 B, SN=2: 5 B). Drop them on poll-timer
            // path (so all 3 segments enter retxBuffer), deliver them on STATUS NACK path.
            Simulator::Schedule(MilliSeconds(22), [&]() {
                uePhy.dropAllData = viaPollTimer;
                sendDirectGrant(100);
            });
            Simulator::Schedule(MilliSeconds(42), [&]() {
                uePhy.dropAllData = viaPollTimer;
                sendDirectGrant(100);
                uePhy.dropAllData = false;
            });
            if (!viaPollTimer)
            {
                Simulator::Schedule(MilliSeconds(43), [&]() {
                    uePhy.dropAllData = false;
                    ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(sduBytes,
                                                                                     0x4B),
                                                                   1,
                                                                   lcid});
                    sendDirectGrant(100);
                });
                Simulator::Schedule(MilliSeconds(64), [&]() { sendDirectGrant(100); });
                Simulator::Schedule(MilliSeconds(84), [&]() { sendDirectGrant(100); });
            }
        }

        // Verify quiet window so m_bsrTimer has stopped while TX/RETX buffers are empty.
        std::size_t bsrCountQuietStart = 0;
        std::size_t bsrCountQuietEnd = 0;
        const uint32_t quietStartMs = (lcid == 1) ? 25u : (viaPollTimer ? 65u : 108u);
        const uint32_t quietEndMs = quietStartMs + 25u;
        Simulator::Schedule(MilliSeconds(quietStartMs),
                            [&]() { bsrCountQuietStart = spyMac.bsrLog.size(); });
        Simulator::Schedule(MilliSeconds(quietEndMs),
                            [&]() { bsrCountQuietEnd = spyMac.bsrLog.size(); });

        const uint32_t statusMs = (lcid == 1) ? 55u : 140u;
        const uint32_t smallGrantMs =
            viaPollTimer ? ((lcid == 1) ? 202u : 244u) : (statusMs + 1u);
        const uint32_t largeGrantMs =
            viaPollTimer ? ((lcid == 1) ? 230u : 272u) : (statusMs + 30u);
        const uint32_t stopMs = largeGrantMs + 30u;

        if (!viaPollTimer)
        {
            Simulator::Schedule(MilliSeconds(statusMs), [&]() {
                const uint16_t ackSn = spyMac.txDatas.empty()
                                           ? 2u
                                           : static_cast<uint16_t>(spyMac.txDatas.back().sn + 1u);
                ueRlc->GetNrMacSapUser()->ReceivePdu({MakeRlcAmStatusPdu(ackSn, {0}), 1, lcid});
            });
        }

        // Undersized grant(s) (tbSize=29 -> 22 B RLC TxOpp < 40/44 B SN=0 retx PDU).
        // On LCID=3 + PollTimer, SN=1 (7 B) and SN=2 (5 B) drain on the first two 29 B grants
        // (leaving NrUeMac cached retxQueueSize=8 B < 40 B), and the third 29 B grant drops SN=0
        // and drains cached retxQueueSize to 0 B.
        uint32_t dataSubPdusOnSmallGrant = 0;
        if (lcid != 1 && viaPollTimer)
        {
            Simulator::Schedule(MilliSeconds(smallGrantMs), [&]() { sendDirectGrant(29); });
            Simulator::Schedule(MilliSeconds(smallGrantMs + 1), [&]() { sendDirectGrant(29); });
            Simulator::Schedule(MilliSeconds(smallGrantMs + 2), [&]() {
                sendDirectGrant(29);
                dataSubPdusOnSmallGrant = uePhy.dataSubPduCount;
            });
        }
        else
        {
            Simulator::Schedule(MilliSeconds(smallGrantMs), [&]() {
                sendDirectGrant(29);
                dataSubPdusOnSmallGrant = uePhy.dataSubPduCount;
            });
        }

        // After BufferStatusReportTimer (20 ms) fires and restores NrUeMac's cached
        // retxQueueSize, deliver a sufficient grant (tbSize=100) and a follow-up grant.
        Simulator::Schedule(MilliSeconds(largeGrantMs), [&]() { sendDirectGrant(100); });
        Simulator::Schedule(MilliSeconds(largeGrantMs + 10), [&]() { sendDirectGrant(100); });

        Simulator::Stop(MilliSeconds(stopMs));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(bsrCountQuietEnd,
                              bsrCountQuietStart,
                              tag << "Precondition: m_bsrTimer must stop while buffers are empty "
                                     "before retransmission trigger");
        NS_TEST_EXPECT_MSG_EQ(dataSubPdusOnSmallGrant,
                              0u,
                              tag << "Precondition: undersized 29 B TB (22 B TxOpp) must not fit "
                                     "40/44 B SN=0 retx PDU");
        const uint32_t expectedSdus = viaPollTimer ? 1u : 2u;
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              expectedSdus,
                              tag << "Re-armed m_bsrTimer must refresh NrUeMac cached "
                                     "retxQueueSize after undersized grant so subsequent 100 B "
                                     "grant completes retransmission without deadlock");
        if (gnbUser.rxSizes.size() == expectedSdus)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], sduBytes, tag << "SDU 0 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x3Au,
                                  tag << "SDU 0 marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "SDU 0 integrity");
            if (!viaPollTimer)
            {
                NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[1], sduBytes, tag << "SDU 1 size");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[1]),
                                      0x4Bu,
                                      tag << "SDU 1 marker");
                NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[1], true, tag << "SDU 1 integrity");
            }
        }
    }

    void DoRun() override
    {
        RunStatusNackImmediateAndPeriodicBsr(1);
        RunStatusNackImmediateAndPeriodicBsr(3);

        RunTwoPeerNtnBsrDrivenDeadlockRecovery(1);
        RunTwoPeerNtnBsrDrivenDeadlockRecovery(3);

        RunExpirePollRetransmitTimerReArmsBsrTimer(1);
        RunExpirePollRetransmitTimerReArmsBsrTimer(3);

        RunRealUeMacStatusNackClosedLoopRecovery(1, 0, false);
        RunRealUeMacStatusNackClosedLoopRecovery(3, 1, false);
        RunRealUeMacStatusNackClosedLoopRecovery(1, 0, true);
        RunRealUeMacStatusNackClosedLoopRecovery(3, 1, true);

        RunRealUeMacExpirePollRetxLostBsrTbRecovery(1, 0);
        RunRealUeMacExpirePollRetxLostBsrTbRecovery(3, 1);

        RunRealUeMacSmallGrantDeadlockRecovery(1, 0, true);
        RunRealUeMacSmallGrantDeadlockRecovery(3, 1, true);
        RunRealUeMacSmallGrantDeadlockRecovery(1, 0, false);
        RunRealUeMacSmallGrantDeadlockRecovery(3, 1, false);
    }
};

/**
 * @ingroup tests
 * @brief Timestamped NrRlcUm BufferStatusReport snapshot for idle-to-active BSR timer tests.
 */
struct RlcUmBsrRecord
{
    Time time{Seconds(0)};       ///< Simulation timestamp when BufferStatusReport was called
    uint8_t lcid{0};             ///< Logical channel ID
    uint32_t txQueueSize{0};     ///< Reported TX queue size in bytes (including UM headers)
    uint16_t txQueueHolDelay{0}; ///< Reported head-of-line delay in milliseconds
    bool expBsrTimer{false};     ///< True when report was triggered by ExpireBsrTimer()
};

/**
 * @ingroup tests
 * @brief MAC SAP spy for NrRlcUm recording timestamped BSRs and PDUs, with optional forwarding
 *        to real NrUeMac or direct loopback to a peer NrRlcUm.
 */
class RlcUmSpyMacProvider : public NrMacSapProvider
{
  public:
    /**
     * Record NrRlcUm PDU metadata and forward to real NrUeMac or peer NrRlcUm.
     *
     * @param params MAC transmit parameters from NrRlcUm.
     */
    void TransmitPdu(TransmitPduParameters params) override
    {
        ++txPduCount;
        txPduSizes.push_back(params.pdu->GetSize());
        if (forward != nullptr)
        {
            forward->TransmitPdu(params);
            return;
        }
        if (peer != nullptr)
        {
            NrMacSapUser::ReceivePduParameters rx{};
            rx.p = params.pdu->Copy();
            rx.rnti = params.rnti;
            rx.lcid = params.lcid;
            peer->ReceivePdu(rx);
        }
    }

    /**
     * Record NrRlcUm BSR parameters and optionally forward to real NrUeMac.
     *
     * @param params Buffer status report parameters from NrRlcUm.
     */
    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        RlcUmBsrRecord rec;
        rec.time = Simulator::Now();
        rec.lcid = params.lcid;
        rec.txQueueSize = params.txQueueSize;
        rec.txQueueHolDelay = params.txQueueHolDelay;
        rec.expBsrTimer = params.expBsrTimer;
        bsrLog.push_back(rec);
        lastBsr = params;

        if (forward != nullptr)
        {
            forward->BufferStatusReport(params);
        }
    }

    NrMacSapProvider* forward{nullptr};     ///< Optional real NrUeMac SAP provider
    NrMacSapUser* peer{nullptr};            ///< Optional direct peer NrRlcUm MAC SAP user
    BufferStatusReportParameters lastBsr{}; ///< Most recent BSR parameters
    std::vector<RlcUmBsrRecord> bsrLog;     ///< Full timestamped BSR history
    uint32_t txPduCount{0};                 ///< Total UMD PDUs handed down by NrRlcUm
    std::vector<uint32_t> txPduSizes;       ///< Serialized sizes of transmitted UMD PDUs
};

/**
 * @ingroup tests
 * @brief Minimal NrUeCmacSapUser stub for NrUeMac sr-TransMax RACH fallback tests.
 */
class RlcUmNullUeCmacSapUser : public NrUeCmacSapUser
{
  public:
    void SetTemporaryCellRnti(uint16_t) override
    {
    }

    void NotifyRandomAccessSuccessful() override
    {
    }

    void NotifyRandomAccessFailed() override
    {
    }
};

/**
 * @ingroup tests
 * @brief UE PHY spy extending RlcAmUlPhyDropSpy with deterministic SR loss, SR timestamping,
 *        and RACH preamble counting for NrRlcUm idle-to-active BSR deadlock tests.
 */
class RlcUmUlPhyLossSpy : public RlcAmUlPhyDropSpy
{
  public:
    /**
     * Record SR timestamps and drop the first @ref dropRemainingSrs SRs before delegating.
     *
     * @param msg Control message transmitted by UE MAC.
     */
    void SendControlMessage(Ptr<NrControlMessage> msg) override
    {
        if (msg && msg->GetMessageType() == NrControlMessage::SR)
        {
            srTimes.push_back(Simulator::Now());
            if (dropRemainingSrs > 0)
            {
                ++srCount;
                ++droppedSrCount;
                --dropRemainingSrs;
                return;
            }
        }
        RlcAmUlPhyDropSpy::SendControlMessage(msg);
    }

    /**
     * Record contention-based RACH preamble transmissions triggered by sr-TransMax fallback.
     *
     * @param preambleId Selected RACH preamble ID.
     * @param raRnti RA-RNTI for the preamble transmission.
     */
    void SendRachPreamble(uint8_t preambleId, uint8_t raRnti) override
    {
        (void)preambleId;
        (void)raRnti;
        ++rachPreambleCount;
        rachTimes.push_back(Simulator::Now());
    }

    uint32_t dropRemainingSrs{0};  ///< Count of upcoming SRs to drop on the air
    uint32_t droppedSrCount{0};    ///< Total SRs dropped on the air
    uint32_t rachPreambleCount{0}; ///< Total RACH preambles emitted by UE MAC
    std::vector<Time> srTimes;     ///< Simulation timestamps of all UE MAC SR transmissions
    std::vector<Time> rachTimes;   ///< Simulation timestamps of all RACH preambles
};

/**
 * @ingroup tests
 * @brief Verify NrRlcUm::DoTransmitPdcpPdu() arms m_bsrTimer on idle-to-active transition so
 *        periodic BSRs drive NrUeMac SR retries up to sr-TransMax and prevent permanent UL
 *        deadlock when initial SR #1, its UL DCI, or the bootstrap SHORT_BSR TB is lost
 *        (3GPP TS 38.321 Sec. 5.4.4, 5.4.5).
 */
class NrRlcUmIdleToActiveBsrTimerAndDeadlockTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     */
    NrRlcUmIdleToActiveBsrTimerAndDeadlockTestCase()
        : TestCase("NrRlcUm idle-to-active m_bsrTimer arming and UL SR and BSR loss deadlock "
                   "regression (TS 38.321 Sec. 5.4.4, 5.4.5)")
    {
    }

  private:
    /**
     * Create a packet filled uniformly with @p marker for byte-level integrity checks.
     *
     * @param size SDU payload size in bytes.
     * @param marker Uniform fill byte value.
     * @return Newly created packet.
     */
    static Ptr<Packet> MakeUniformPacket(uint32_t size, uint8_t marker)
    {
        std::vector<uint8_t> buf(size, marker);
        return Create<Packet>(buf.data(), size);
    }

    /**
     * Build a new-TX UL DCI message for RNTI 1 with transport block size @p tbSize.
     *
     * @param tbSize Transport block size in bytes.
     * @param harqId HARQ process ID.
     * @return Newly constructed NrUlDciMessage.
     */
    static Ptr<NrUlDciMessage> MakeUlDci(uint32_t tbSize, uint8_t harqId)
    {
        auto dci = std::make_shared<DciInfoElementTdma>(1,
                                                        DciInfoElementTdma::UL,
                                                        1,
                                                        12,
                                                        10,
                                                        1,
                                                        nullptr,
                                                        tbSize,
                                                        1,
                                                        0,
                                                        DciInfoElementTdma::DATA,
                                                        0,
                                                        1);
        dci->m_harqProcess = harqId;
        Ptr<NrUlDciMessage> msg = Create<NrUlDciMessage>(dci);
        msg->SetKDelay(0);
        return msg;
    }

    /**
     * Build a logical channel configuration for an RLC UM DRB.
     *
     * @param lcg Logical channel group index (0..3).
     * @return Logical channel configuration.
     */
    static NrUeCmacSapProvider::LogicalChannelConfig MakeUmDrbLcConfig(uint8_t lcg)
    {
        NrUeCmacSapProvider::LogicalChannelConfig lc{};
        lc.priority = 3;
        lc.fiveQi = NrQosFlow::GBR_CONV_VOICE;
        lc.prioritizedBitRateKbps = 1000;
        lc.bucketSizeDurationMs = 100;
        lc.logicalChannelGroup = lcg;
        return lc;
    }

    /**
     * Configure a real NrMacSchedulerTdmaRR for single-UE closed-loop UM UL recovery tests.
     *
     * @param scheduler Target TDMA RR scheduler.
     * @param schedUser SCHED SAP user collecting UL DCIs.
     * @param cschedUser CSCHED SAP user.
     * @param lcid Logical channel ID to configure.
     * @param lcg Logical channel group for @p lcid.
     */
    static void ConfigureUlScheduler(Ptr<NrMacSchedulerTdmaRR> scheduler,
                                     UlRetxDciCollectorSchedSapUser* schedUser,
                                     UlRetxNullCschedSapUser* cschedUser,
                                     uint8_t lcid,
                                     uint8_t lcg)
    {
        scheduler->SetAttribute("FixedMcsUl", BooleanValue(true));
        scheduler->SetAttribute("StartingMcsUl", UintegerValue(14));
        scheduler->InstallDlAmc(CreateObject<NrAmc>());
        scheduler->InstallUlAmc(CreateObject<NrAmc>());
        scheduler->SetMacSchedSapUser(schedUser);
        scheduler->SetMacCschedSapUser(cschedUser);

        NrMacCschedSapProvider::CschedCellConfigReqParameters cell{};
        cell.m_dlBandwidth = 25;
        cell.m_ulBandwidth = 25;
        scheduler->GetMacCschedSapProvider()->CschedCellConfigReq(cell);

        NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
        ueCfg.m_rnti = 1;
        ueCfg.m_beamId = BeamId(0, 0);
        scheduler->GetMacCschedSapProvider()->CschedUeConfigReq(ueCfg);
        scheduler->SetDlCtrlSyms(1);
        scheduler->SetUlCtrlSyms(1);

        NrMacCschedSapProvider::CschedLcConfigReqParameters lcReq{};
        lcReq.m_rnti = 1;
        nr::LogicalChannelConfigListElement_s lcElem{};
        lcElem.m_logicalChannelIdentity = lcid;
        lcElem.m_logicalChannelGroup = lcg;
        lcElem.m_direction = nr::LogicalChannelConfigListElement_s::DIR_BOTH;
        lcElem.m_fiveQi = NrQosFlow::GBR_CONV_VOICE;
        lcReq.m_logicalChannelConfigList.push_back(lcElem);
        scheduler->GetMacCschedSapProvider()->CschedLcConfigReq(lcReq);
    }

    /**
     * Subtest 1: Verify unit-level NrRlcUm m_bsrTimer lifecycle across idle-to-active
     * transition (without any prior TxOpportunity), partial drain, full drain to idle, and a
     * second idle-to-active transition.
     */
    void RunUnitIdleToActiveAndReActivationBsrLifecycle()
    {
        Config::Reset();
        const std::string tag = "[UmUnitLifecycle] ";
        constexpr uint8_t lcid = 3;

        RlcUmSpyMacProvider txMac;
        RlcUmSpyMacProvider rxMac;
        UlRetxSduVerifier txUser;
        UlRetxSduVerifier rxUser;

        Ptr<NrRlcUm> txRlc = CreateObject<NrRlcUm>();
        Ptr<NrRlcUm> rxRlc = CreateObject<NrRlcUm>();

        ScopedCleanupGuard cleanup([&]() {
            txMac.peer = nullptr;
            for (Ptr<NrRlcUm>* ptr : {&txRlc, &rxRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            Simulator::Destroy();
        });

        txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        txRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
        txRlc->SetRnti(1);
        txRlc->SetLcId(lcid);

        rxRlc->SetRnti(1);
        rxRlc->SetLcId(lcid);

        txMac.peer = rxRlc->GetNrMacSapUser();
        txRlc->SetNrMacSapProvider(&txMac);
        rxRlc->SetNrMacSapProvider(&rxMac);
        txRlc->SetNrRlcSapUser(&txUser);
        rxRlc->SetNrRlcSapUser(&rxUser);

        std::size_t bsrCountBeforePartialGrant = 0;
        std::size_t bsrCountBeforeFirstDrain = 0;
        std::size_t bsrCountAfterFirstDrain = 0;
        std::size_t bsrCountEndFirstIdle = 0;
        std::size_t bsrCountBeforeSecondDrain = 0;
        std::size_t bsrCountAfterSecondDrain = 0;

        // Phase A: first idle-to-active arrival at t = 5 ms; hold grants across 3 timer periods
        // (25, 45, 65 ms) so m_bsrTimer must be armed by DoTransmitPdcpPdu() itself.
        Simulator::Schedule(MilliSeconds(5), [&]() {
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(80, 0xA1), 1, lcid});
        });

        // Phase B: partial TxOpportunity (42 B -> 40 B payload + 2 B UM header) leaves 40 B
        // pending, then full drain at t = 120 ms stops m_bsrTimer.
        Simulator::Schedule(MilliSeconds(69),
                            [&]() { bsrCountBeforePartialGrant = txMac.bsrLog.size(); });
        Simulator::Schedule(MilliSeconds(70), [&]() {
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({42, 0, 0, 0, 1, lcid});
        });
        Simulator::Schedule(MilliSeconds(119),
                            [&]() { bsrCountBeforeFirstDrain = txMac.bsrLog.size(); });
        Simulator::Schedule(MilliSeconds(120), [&]() {
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({100, 0, 1, 0, 1, lcid});
            bsrCountAfterFirstDrain = txMac.bsrLog.size();
        });

        // Quiet idle window (120..199 ms): zero BSRs must fire while m_txBuffer is empty.
        Simulator::Schedule(MilliSeconds(199),
                            [&]() { bsrCountEndFirstIdle = txMac.bsrLog.size(); });

        // Phase C: second idle-to-active arrival at t = 200 ms; hold grants across 3 periods
        // (220, 240, 260 ms), then drain at t = 270 ms and confirm idle return.
        Simulator::Schedule(MilliSeconds(200), [&]() {
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(60, 0xB2), 1, lcid});
        });
        Simulator::Schedule(MilliSeconds(269),
                            [&]() { bsrCountBeforeSecondDrain = txMac.bsrLog.size(); });
        Simulator::Schedule(MilliSeconds(270), [&]() {
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({100, 0, 2, 0, 1, lcid});
            bsrCountAfterSecondDrain = txMac.bsrLog.size();
        });

        Simulator::Stop(MilliSeconds(350));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_GT_OR_EQ(txMac.bsrLog.size(),
                                    1u,
                                    tag << "Immediate BSR must fire on idle-to-active SDU arrival");
        if (!txMac.bsrLog.empty())
        {
            const RlcUmBsrRecord& imm = txMac.bsrLog[0];
            NS_TEST_EXPECT_MSG_EQ(imm.time, MilliSeconds(5), tag << "Immediate BSR timestamp");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(imm.lcid),
                                  static_cast<uint32_t>(lcid),
                                  tag << "Immediate BSR LCID");
            NS_TEST_EXPECT_MSG_EQ(imm.txQueueSize,
                                  82u,
                                  tag << "Immediate BSR must report 80 B SDU + 2 B UM header");
            NS_TEST_EXPECT_MSG_EQ(imm.expBsrTimer,
                                  false,
                                  tag << "Immediate BSR must not set expBsrTimer");
        }

        // Phase A periodic BSRs: exact expiries at 25, 45, 65 ms.
        std::vector<RlcUmBsrRecord> phaseAPeriodic;
        for (std::size_t i = 1; i < bsrCountBeforePartialGrant; ++i)
        {
            if (txMac.bsrLog[i].expBsrTimer)
            {
                phaseAPeriodic.push_back(txMac.bsrLog[i]);
            }
        }
        NS_TEST_EXPECT_MSG_EQ(phaseAPeriodic.size(),
                              3u,
                              tag << "DoTransmitPdcpPdu() must arm m_bsrTimer on idle-to-active "
                                     "transition so periodic BSRs fire at 25, 45, 65 ms without "
                                     "any prior TxOpportunity");
        for (std::size_t k = 0; k < std::min<std::size_t>(phaseAPeriodic.size(), 3u); ++k)
        {
            const uint32_t expectedDelayMs = static_cast<uint32_t>((k + 1) * 20u);
            NS_TEST_EXPECT_MSG_EQ(phaseAPeriodic[k].time,
                                  MilliSeconds(5 + expectedDelayMs),
                                  tag << "Phase A periodic BSR #" << (k + 1) << " timestamp");
            NS_TEST_EXPECT_MSG_EQ(phaseAPeriodic[k].txQueueSize,
                                  82u,
                                  tag << "Phase A periodic BSR #" << (k + 1) << " txQueueSize");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(phaseAPeriodic[k].txQueueHolDelay),
                                  expectedDelayMs,
                                  tag << "Phase A periodic BSR #" << (k + 1) << " HOL delay");
        }

        // Phase B periodic BSRs after partial grant (90, 110 ms) with 42 B remaining.
        uint32_t phaseBPeriodic = 0;
        for (std::size_t i = bsrCountBeforePartialGrant; i < bsrCountBeforeFirstDrain; ++i)
        {
            const RlcUmBsrRecord& rec = txMac.bsrLog[i];
            if (rec.expBsrTimer && rec.txQueueSize == 42u)
            {
                ++phaseBPeriodic;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(phaseBPeriodic,
                              2u,
                              tag << "Partial TxOpportunity must keep m_bsrTimer running for the "
                                     "42 B remainder at 90 and 110 ms");

        // Quiet idle window between bursts.
        NS_TEST_EXPECT_MSG_EQ(bsrCountEndFirstIdle,
                              bsrCountAfterFirstDrain,
                              tag << "Draining m_txBuffer must stop m_bsrTimer (zero BSRs while "
                                     "idle)");

        // Phase C: second idle-to-active transition must arm m_bsrTimer again (220, 240, 260 ms).
        std::vector<RlcUmBsrRecord> phaseCPeriodic;
        for (std::size_t i = bsrCountEndFirstIdle; i < bsrCountBeforeSecondDrain; ++i)
        {
            const RlcUmBsrRecord& rec = txMac.bsrLog[i];
            if (rec.expBsrTimer && rec.txQueueSize == 62u)
            {
                phaseCPeriodic.push_back(rec);
            }
        }
        NS_TEST_EXPECT_MSG_EQ(phaseCPeriodic.size(),
                              3u,
                              tag << "Second idle-to-active transition at t=200 ms must arm "
                                     "m_bsrTimer again (periodic BSRs at 220, 240, 260 ms)");
        for (std::size_t k = 0; k < std::min<std::size_t>(phaseCPeriodic.size(), 3u); ++k)
        {
            const uint32_t expectedDelayMs = static_cast<uint32_t>((k + 1) * 20u);
            NS_TEST_EXPECT_MSG_EQ(phaseCPeriodic[k].time,
                                  MilliSeconds(200 + expectedDelayMs),
                                  tag << "Phase C periodic BSR #" << (k + 1) << " timestamp");
        }

        NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                              bsrCountAfterSecondDrain,
                              tag << "Final drain must stop m_bsrTimer cleanly");

        NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                              2u,
                              tag << "Peer NrRlcUm must deliver both SDUs cleanly");
        if (rxUser.rxSizes.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[0], 80u, tag << "SDU 0 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[0]),
                                  0xA1u,
                                  tag << "SDU 0 marker");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[0], true, tag << "SDU 0 integrity");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[1], 60u, tag << "SDU 1 size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(rxUser.rxMarkers[1]),
                                  0xB2u,
                                  tag << "SDU 1 marker");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[1], true, tag << "SDU 1 integrity");
        }
    }

    /**
     * Subtest 2: Verify DoTransmitPdcpPdu() edge cases:
     * (2A) empty-buffer MaxTxBufferSize overflow drop must not arm m_bsrTimer;
     * (2B) non-empty MaxTxBufferSize overflow drop must keep m_bsrTimer running;
     * (2C) PDCP discard early-return path must keep m_bsrTimer running for the buffered SDU;
     * (2D) tiny <= 2 B TxOpportunity before any valid grant must not strand m_bsrTimer;
     * (2E) multi-SDU idle burst followed by silence must keep periodic BSRs running.
     */
    void RunUnitEdgeCasesOverflowDiscardTinyGrantAndBurst()
    {
        constexpr uint8_t lcid = 4;

        // 2A: Overflow on empty buffer must NOT arm m_bsrTimer.
        {
            Config::Reset();
            const std::string tag = "[UmEdge EmptyOverflow] ";
            RlcUmSpyMacProvider txMac;
            uint32_t dropCount = 0;
            Ptr<NrRlcUm> txRlc = CreateObject<NrRlcUm>();
            ScopedCleanupGuard cleanup([&]() {
                if (txRlc)
                {
                    txRlc->SetNrMacSapProvider(nullptr);
                    txRlc->Dispose();
                    txRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            txRlc->SetAttribute("MaxTxBufferSize", UintegerValue(50));
            txRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
            txRlc->SetRnti(1);
            txRlc->SetLcId(lcid);
            txRlc->SetNrMacSapProvider(&txMac);
            txRlc->TraceConnectWithoutContext(
                "TxDrop",
                MakeBoundCallback(
                    +[](uint32_t* count, Ptr<const Packet>) { ++(*count); },
                    &dropCount));

            Simulator::Schedule(MilliSeconds(1), [&]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(100, 0x10), 1, lcid});
            });

            Simulator::Stop(MilliSeconds(85));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(dropCount, 1u, tag << "Oversized SDU must fire TxDrop once");
            NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                                  1u,
                                  tag << "Empty-buffer overflow must not arm periodic m_bsrTimer");
            if (!txMac.bsrLog.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog[0].txQueueSize,
                                      0u,
                                      tag << "Empty-buffer overflow BSR must report 0 bytes");
                NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog[0].expBsrTimer,
                                      false,
                                      tag << "Immediate overflow BSR must not set expBsrTimer");
            }
        }

        // 2B: Overflow on non-empty buffer must keep m_bsrTimer running for stored SDU 1.
        {
            Config::Reset();
            const std::string tag = "[UmEdge NonEmptyOverflow] ";
            RlcUmSpyMacProvider txMac;
            uint32_t dropCount = 0;
            Ptr<NrRlcUm> txRlc = CreateObject<NrRlcUm>();
            ScopedCleanupGuard cleanup([&]() {
                if (txRlc)
                {
                    txRlc->SetNrMacSapProvider(nullptr);
                    txRlc->Dispose();
                    txRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            txRlc->SetAttribute("MaxTxBufferSize", UintegerValue(120));
            txRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
            txRlc->SetRnti(1);
            txRlc->SetLcId(lcid);
            txRlc->SetNrMacSapProvider(&txMac);
            txRlc->TraceConnectWithoutContext(
                "TxDrop",
                MakeBoundCallback(
                    +[](uint32_t* count, Ptr<const Packet>) { ++(*count); },
                    &dropCount));

            Simulator::Schedule(MilliSeconds(1), [&]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(80, 0x20), 1, lcid});
            });
            Simulator::Schedule(MilliSeconds(6), [&]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(80, 0x21), 1, lcid});
            });

            Simulator::Stop(MilliSeconds(75));
            Simulator::Run();

            uint32_t periodicAfterDrop = 0;
            for (const auto& rec : txMac.bsrLog)
            {
                if (rec.time > MilliSeconds(6) && rec.expBsrTimer && rec.txQueueSize == 82u)
                {
                    ++periodicAfterDrop;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(dropCount, 1u, tag << "Second SDU must overflow and drop once");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(periodicAfterDrop,
                                        3u,
                                        tag << "Periodic BSRs must continue firing for buffered "
                                               "SDU 1 after non-empty overflow drop");
        }

        // 2C: PDCP discard early-return path must keep m_bsrTimer running for buffered SDU 1.
        {
            Config::Reset();
            const std::string tag = "[UmEdge PdcpDiscard] ";
            RlcUmSpyMacProvider txMac;
            uint32_t dropCount = 0;
            Ptr<NrRlcUm> txRlc = CreateObject<NrRlcUm>();
            ScopedCleanupGuard cleanup([&]() {
                if (txRlc)
                {
                    txRlc->SetNrMacSapProvider(nullptr);
                    txRlc->Dispose();
                    txRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            txRlc->SetAttribute("MaxTxBufferSize", UintegerValue(1000));
            txRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(true));
            txRlc->SetAttribute("DiscardTimerMs", UintegerValue(15));
            txRlc->SetRnti(1);
            txRlc->SetLcId(lcid);
            txRlc->SetNrMacSapProvider(&txMac);
            txRlc->TraceConnectWithoutContext(
                "TxDrop",
                MakeBoundCallback(
                    +[](uint32_t* count, Ptr<const Packet>) { ++(*count); },
                    &dropCount));

            Simulator::Schedule(MilliSeconds(1), [&]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(80, 0x30), 1, lcid});
            });
            Simulator::Schedule(MilliSeconds(25), [&]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(80, 0x31), 1, lcid});
            });

            Simulator::Stop(MilliSeconds(95));
            Simulator::Run();

            uint32_t periodicBeforeDiscard = 0;
            uint32_t periodicAfterDiscard = 0;
            for (const auto& rec : txMac.bsrLog)
            {
                if (!rec.expBsrTimer || rec.txQueueSize != 82u)
                {
                    continue;
                }
                if (rec.time > MilliSeconds(1) && rec.time < MilliSeconds(25))
                {
                    ++periodicBeforeDiscard;
                }
                else if (rec.time > MilliSeconds(25))
                {
                    ++periodicAfterDiscard;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(dropCount, 1u, tag << "Delayed SDU 2 must be PDCP-discarded");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(periodicBeforeDiscard,
                                        1u,
                                        tag << "m_bsrTimer must fire before discard (t=21 ms)");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(periodicAfterDiscard,
                                        3u,
                                        tag << "m_bsrTimer must continue firing after PDCP "
                                               "discard early return while SDU 1 remains buffered");
        }

        // 2D: Tiny <= 2 B TxOpportunity returns early without arming m_bsrTimer; the timer
        // armed by DoTransmitPdcpPdu() must still drive periodic BSRs.
        {
            Config::Reset();
            const std::string tag = "[UmEdge TinyTxOpp] ";
            RlcUmSpyMacProvider txMac;
            Ptr<NrRlcUm> txRlc = CreateObject<NrRlcUm>();
            ScopedCleanupGuard cleanup([&]() {
                if (txRlc)
                {
                    txRlc->SetNrMacSapProvider(nullptr);
                    txRlc->Dispose();
                    txRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            txRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
            txRlc->SetRnti(1);
            txRlc->SetLcId(lcid);
            txRlc->SetNrMacSapProvider(&txMac);

            Simulator::Schedule(MilliSeconds(1), [&]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(80, 0x40), 1, lcid});
            });
            Simulator::Schedule(MilliSeconds(5), [&]() {
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({2, 0, 0, 0, 1, lcid});
            });

            Simulator::Stop(MilliSeconds(70));
            Simulator::Run();

            uint32_t periodicBsrs = 0;
            for (const auto& rec : txMac.bsrLog)
            {
                if (rec.expBsrTimer && rec.txQueueSize == 82u)
                {
                    ++periodicBsrs;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(txMac.txPduCount,
                                  0u,
                                  tag << "Precondition: 2 B TxOpportunity must not transmit a PDU");
            NS_TEST_EXPECT_MSG_EQ(periodicBsrs,
                                  3u,
                                  tag << "Periodic BSRs must still fire at 21, 41, 61 ms after "
                                         "an unusable 2 B TxOpportunity");
        }

        // 2E: Multi-SDU burst on idle bearer followed by silence keeps periodic BSRs running.
        {
            Config::Reset();
            const std::string tag = "[UmEdge MultiSduBurst] ";
            RlcUmSpyMacProvider txMac;
            Ptr<NrRlcUm> txRlc = CreateObject<NrRlcUm>();
            ScopedCleanupGuard cleanup([&]() {
                if (txRlc)
                {
                    txRlc->SetNrMacSapProvider(nullptr);
                    txRlc->Dispose();
                    txRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            txRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
            txRlc->SetRnti(1);
            txRlc->SetLcId(lcid);
            txRlc->SetNrMacSapProvider(&txMac);

            Simulator::Schedule(MilliSeconds(1), [&]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(40, 0x50), 1, lcid});
            });
            Simulator::Schedule(MilliSeconds(6), [&]() {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformPacket(50, 0x51), 1, lcid});
            });

            Simulator::Stop(MilliSeconds(75));
            Simulator::Run();

            uint32_t periodicBsrs = 0;
            for (const auto& rec : txMac.bsrLog)
            {
                if (rec.time > MilliSeconds(6) && rec.expBsrTimer && rec.txQueueSize == 94u)
                {
                    ++periodicBsrs;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(periodicBsrs,
                                        3u,
                                        tag << "Periodic BSRs must fire at least 3 times after a "
                                               "2-SDU burst stops with no UL grants");
        }
    }

    /**
     * Subtest 3: Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcUm recovery when
     * initial SR #1 is lost on the air, verified across two separate idle-to-active bursts
     * separated by a clean idle quiet window.
     */
    void RunClosedLoopLostInitialSrRecovery()
    {
        Config::Reset();
        const std::string tag = "[UmClosedLoop LostInitialSr] ";
        constexpr uint8_t lcid = 3;
        constexpr uint8_t lcg = 1;

        UlRetxNullCschedSapUser cschedUser;
        UlRetxDciCollectorSchedSapUser schedUser;
        RlcUmNullUeCmacSapUser cmacUser;
        RlcUmUlPhyLossSpy uePhy;
        RlcUmSpyMacProvider spyMac;
        RlcUmSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcUm> ueRlc = CreateObject<NrRlcUm>();
        Ptr<NrRlcUm> gnbRlc = CreateObject<NrRlcUm>();

        ScopedCleanupGuard cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            spyMac.forward = nullptr;
            for (Ptr<NrRlcUm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->SetUeCmacSapUser(nullptr);
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureUlScheduler(scheduler, &schedUser, &cschedUser, lcid, lcg);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(10)));
        ueMac->SetAttribute("SrTransMax", UintegerValue(8));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->SetUeCmacSapUser(&cmacUser);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(lcid);

        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(lcid);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeUmDrbLcConfig(lcg),
                                             ueRlc->GetNrMacSapUser());

        auto stepRealSlot = [&]() {
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            schedUser.ulDcis.clear();
            NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
            req.m_snfSf = uePhy.currentSlot;
            req.m_slotType = LteNrTddSlotType::UL;
            scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
            if (!schedUser.ulDcis.empty())
            {
                Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                dciMsg->SetKDelay(0);
                ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
            }
        };

        std::size_t bsrIdleStart = 0;
        std::size_t bsrIdleEnd = 0;
        uint32_t srIdleStart = 0;
        uint32_t srIdleEnd = 0;

        // Burst #1 at t = 1 ms: drop initial SR #1 on the air.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            uePhy.dropRemainingSrs = 1;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(60, 0x31), 1, lcid});
        });
        for (uint32_t tMs = 2; tMs <= 115; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), stepRealSlot);
        }

        // Verify clean idle return between t = 70 ms and t = 115 ms.
        Simulator::Schedule(MilliSeconds(70), [&]() {
            bsrIdleStart = spyMac.bsrLog.size();
            srIdleStart = uePhy.srCount;
        });
        Simulator::Schedule(MilliSeconds(115), [&]() {
            bsrIdleEnd = spyMac.bsrLog.size();
            srIdleEnd = uePhy.srCount;
        });

        // Burst #2 at t = 120 ms (second idle-to-active transition): drop its initial SR #1 too.
        Simulator::Schedule(MilliSeconds(120), [&]() {
            uePhy.dropRemainingSrs = 1;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(75, 0x42), 1, lcid});
        });
        for (uint32_t tMs = 121; tMs <= 210; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), stepRealSlot);
        }

        Simulator::Stop(MilliSeconds(220));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(uePhy.droppedSrCount,
                              2u,
                              tag << "Precondition: initial SR #1 must be dropped on both bursts");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(uePhy.srCount,
                                    4u,
                                    tag << "Armed m_bsrTimer must re-trigger SR retries in "
                                           "NrUeMac on both idle-to-active bursts");
        NS_TEST_EXPECT_MSG_EQ(bsrIdleEnd,
                              bsrIdleStart,
                              tag << "Bearer must stop periodic BSRs during idle window between "
                                     "bursts");
        NS_TEST_EXPECT_MSG_EQ(srIdleEnd,
                              srIdleStart,
                              tag << "NrUeMac must stop sending SRs during idle window");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              2u,
                              tag << "gNB NrRlcUm must recover both SDUs after lost initial SRs "
                                     "without permanent UL deadlock");
        if (gnbUser.rxSizes.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], 60u, tag << "Burst 1 SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x31u,
                                  tag << "Burst 1 SDU marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "Burst 1 SDU integrity");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[1], 75u, tag << "Burst 2 SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[1]),
                                  0x42u,
                                  tag << "Burst 2 SDU marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[1], true, tag << "Burst 2 SDU integrity");
        }
    }

    /**
     * Subtest 4: Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcUm recovery when
     * initial SR #1 reaches the gNB scheduler and triggers a bootstrap UL DCI, but that UL DCI
     * is lost on the air (leaving gNB m_srBytesPending == 0 and UE MAC stuck in SR ACTIVE).
     */
    void RunClosedLoopLostInitialUlDciRecovery()
    {
        Config::Reset();
        const std::string tag = "[UmClosedLoop LostInitialUlDci] ";
        constexpr uint8_t lcid = 3;
        constexpr uint8_t lcg = 1;

        UlRetxNullCschedSapUser cschedUser;
        UlRetxDciCollectorSchedSapUser schedUser;
        RlcUmNullUeCmacSapUser cmacUser;
        RlcUmUlPhyLossSpy uePhy;
        RlcUmSpyMacProvider spyMac;
        RlcUmSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcUm> ueRlc = CreateObject<NrRlcUm>();
        Ptr<NrRlcUm> gnbRlc = CreateObject<NrRlcUm>();

        ScopedCleanupGuard cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            spyMac.forward = nullptr;
            for (Ptr<NrRlcUm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->SetUeCmacSapUser(nullptr);
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureUlScheduler(scheduler, &schedUser, &cschedUser, lcid, lcg);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(10)));
        ueMac->SetAttribute("SrTransMax", UintegerValue(8));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->SetUeCmacSapUser(&cmacUser);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(lcid);

        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(lcid);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeUmDrbLcConfig(lcg),
                                             ueRlc->GetNrMacSapUser());

        bool dropFirstUlDci = true;
        uint32_t droppedUlDciCount = 0;

        Simulator::Schedule(MilliSeconds(1), [&]() {
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(64, 0x53), 1, lcid});
        });

        for (uint32_t tMs = 2; tMs <= 100; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
                schedUser.ulDcis.clear();
                NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
                req.m_snfSf = uePhy.currentSlot;
                req.m_slotType = LteNrTddSlotType::UL;
                scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
                if (!schedUser.ulDcis.empty())
                {
                    if (dropFirstUlDci)
                    {
                        dropFirstUlDci = false;
                        ++droppedUlDciCount;
                        return;
                    }
                    Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                    dciMsg->SetKDelay(0);
                    ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
                }
            });
        }

        Simulator::Stop(MilliSeconds(110));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(droppedUlDciCount,
                              1u,
                              tag << "Precondition: initial bootstrap UL DCI from SR #1 must be "
                                     "emitted by scheduler and lost on the air");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(uePhy.srCount,
                                    2u,
                                    tag << "Periodic BSR from armed m_bsrTimer must re-trigger SR "
                                           "#2 after initial UL DCI loss");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              1u,
                              tag << "gNB NrRlcUm must deliver SDU after lost initial UL DCI "
                                     "without permanent UL deadlock");
        if (gnbUser.rxSizes.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], 64u, tag << "SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x53u,
                                  tag << "SDU marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "SDU integrity");
        }
    }

    /**
     * Subtest 5: Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcUm recovery when
     * the initial bootstrap SHORT_BSR TB (from an 8 B BSR-only grant that never invokes
     * NrRlcUm::DoNotifyTxOpportunity()) is lost on the air (as under NTN HARQ-disabled mode or
     * low-SNR cell edges).
     */
    void RunClosedLoopLostBootstrapShortBsrTbRecovery()
    {
        Config::Reset();
        const std::string tag = "[UmClosedLoop LostBootstrapBsrTb] ";
        constexpr uint8_t lcid = 3;
        constexpr uint8_t lcg = 1;

        UlRetxNullCschedSapUser cschedUser;
        UlRetxDciCollectorSchedSapUser schedUser;
        RlcUmNullUeCmacSapUser cmacUser;
        RlcUmUlPhyLossSpy uePhy;
        RlcUmSpyMacProvider spyMac;
        RlcUmSpyMacProvider gnbMockMac;
        UlRetxSduVerifier gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcUm> ueRlc = CreateObject<NrRlcUm>();
        Ptr<NrRlcUm> gnbRlc = CreateObject<NrRlcUm>();

        ScopedCleanupGuard cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            spyMac.forward = nullptr;
            for (Ptr<NrRlcUm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->SetUeCmacSapUser(nullptr);
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureUlScheduler(scheduler, &schedUser, &cschedUser, lcid, lcg);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(10)));
        ueMac->SetAttribute("SrTransMax", UintegerValue(8));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->SetUeCmacSapUser(&cmacUser);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(lcid);

        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(lcid);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        gnbRlc->SetNrMacSapProvider(&gnbMockMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeUmDrbLcConfig(lcg),
                                             ueRlc->GetNrMacSapUser());

        uint32_t txPduCountAfterBootstrap = 999u;
        std::size_t bsrAfterDelivery = 0;

        // t = 1 ms: enqueue single SDU on idle UM bearer; intercept SR #1 so we inject a
        // deterministic 8 B BSR-only bootstrap UL grant whose SHORT_BSR TB is lost on the air.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            uePhy.interceptSr = true;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(80, 0x64), 1, lcid});
        });

        // t = 2 ms: NrUeMac sends SR #1 (TO_SEND -> ACTIVE).
        Simulator::Schedule(MilliSeconds(2), [&]() {
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
        });

        // t = 3 ms: deliver 8 B bootstrap UL grant (fits 5 B SHORT_BSR only, no RLC UM TxOpp)
        // and drop the entire UL TB on the air (simulating NTN HARQ-disabled / low-SNR loss).
        Simulator::Schedule(MilliSeconds(3), [&]() {
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            uePhy.dropEntireUlTb = true;
            ueMac->GetPhySapUser()->ReceiveControlMessage(MakeUlDci(8, 0));
            uePhy.dropEntireUlTb = false;
            uePhy.interceptSr = false;
            txPduCountAfterBootstrap = spyMac.txPduCount;
        });

        for (uint32_t tMs = 4; tMs <= 100; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
                schedUser.ulDcis.clear();
                NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
                req.m_snfSf = uePhy.currentSlot;
                req.m_slotType = LteNrTddSlotType::UL;
                scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
                if (!schedUser.ulDcis.empty())
                {
                    Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                    dciMsg->SetKDelay(0);
                    ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
                }
            });
        }

        Simulator::Schedule(MilliSeconds(70), [&]() { bsrAfterDelivery = spyMac.bsrLog.size(); });

        Simulator::Stop(MilliSeconds(120));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(txPduCountAfterBootstrap,
                              0u,
                              tag << "Precondition: 8 B bootstrap grant must carry SHORT_BSR only "
                                     "without invoking NrRlcUm::DoNotifyTxOpportunity()");
        NS_TEST_EXPECT_MSG_EQ(uePhy.droppedBsrTbCount,
                              1u,
                              tag << "Precondition: initial bootstrap SHORT_BSR TB must be sent "
                                     "and lost on the air");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(uePhy.srCount,
                                    2u,
                                    tag << "Armed m_bsrTimer must emit periodic BSR to re-trigger "
                                           "SR #2 after lost bootstrap SHORT_BSR TB");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              1u,
                              tag << "gNB NrRlcUm must deliver 80 B SDU after lost bootstrap "
                                     "SHORT_BSR TB without permanent UL deadlock");
        if (gnbUser.rxSizes.size() == 1u)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], 80u, tag << "SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x64u,
                                  tag << "SDU marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "SDU integrity");
        }
        NS_TEST_EXPECT_MSG_EQ(spyMac.bsrLog.size(),
                              bsrAfterDelivery,
                              tag << "m_bsrTimer must stop cleanly once UM buffer drains");
    }

    /**
     * Subtest 6: Real NrUeMac <-> NrRlcUm under sustained SR outage verifies that periodic BSRs
     * from the armed m_bsrTimer drive SR retries all the way up to sr-TransMax (respecting
     * sr-ProhibitTimer) and trigger contention-based RACH fallback (TS 38.321 Sec. 5.4.4).
     *
     * @param srProhibitTimer Value of NrUeMac::SrProhibitTimer (tests both < and > BSR timer).
     * @param lastSlotMs Final slot tick before stopping (prior to next BSR cycle and RA timeout).
     */
    void RunSrTransMaxProgressionAndRachFallback(Time srProhibitTimer, uint32_t lastSlotMs)
    {
        Config::Reset();
        const std::string tag = std::string("[UmSrTransMax Prohibit=") +
                                std::to_string(srProhibitTimer.GetMilliSeconds()) + "ms] ";
        constexpr uint8_t lcid = 3;
        constexpr uint8_t lcg = 1;
        constexpr uint32_t srTransMax = 4;

        RlcUmNullUeCmacSapUser cmacUser;
        RlcUmUlPhyLossSpy uePhy;
        RlcUmSpyMacProvider spyMac;

        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcUm> ueRlc = CreateObject<NrRlcUm>();

        ScopedCleanupGuard cleanup([&]() {
            spyMac.forward = nullptr;
            if (ueRlc)
            {
                ueRlc->SetNrMacSapProvider(nullptr);
                ueRlc->SetNrRlcSapUser(nullptr);
                ueRlc->Dispose();
                ueRlc = nullptr;
            }
            if (ueMac)
            {
                ueMac->SetUeCmacSapUser(nullptr);
                ueMac->Dispose();
                ueMac = nullptr;
            }
            Simulator::Destroy();
        });

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(srProhibitTimer));
        ueMac->SetAttribute("SrTransMax", UintegerValue(srTransMax));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->SetUeCmacSapUser(&cmacUser);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        NrUeCmacSapProvider::RachConfig rc{};
        rc.numberOfRaPreambles = 50;
        rc.preambleTransMax = 10;
        rc.raResponseWindowSize = 20;
        rc.connEstFailCount = 1;
        ueMac->GetUeCmacSapProvider()->ConfigureRach(rc);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("EnablePdcpDiscarding", BooleanValue(false));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(lcid);

        spyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&spyMac);
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeUmDrbLcConfig(lcg),
                                             ueRlc->GetNrMacSapUser());

        // Drop all SRs (no UL grants ever arrive).
        uePhy.dropRemainingSrs = 100;

        Simulator::Schedule(MilliSeconds(1), [&]() {
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformPacket(60, 0x75), 1, lcid});
        });

        for (uint32_t tMs = 2; tMs <= lastSlotMs; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            });
        }

        Simulator::Stop(MilliSeconds(lastSlotMs + 2));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(uePhy.srCount,
                              srTransMax,
                              tag << "Armed m_bsrTimer must drive NrUeMac SR retries up to "
                                     "sr-TransMax instead of stalling after SR #1");
        for (std::size_t i = 1; i < uePhy.srTimes.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(uePhy.srTimes[i] - uePhy.srTimes[i - 1],
                                        srProhibitTimer,
                                        tag << "Consecutive SR retries must obey sr-ProhibitTimer");
        }
        NS_TEST_EXPECT_MSG_EQ(uePhy.rachPreambleCount,
                              1u,
                              tag << "Reaching sr-TransMax without UL grant must trigger "
                                     "contention-based RACH fallback (TS 38.321 Sec. 5.4.4)");
    }

    void DoRun() override
    {
        RunUnitIdleToActiveAndReActivationBsrLifecycle();
        RunUnitEdgeCasesOverflowDiscardTinyGrantAndBurst();
        RunClosedLoopLostInitialSrRecovery();
        RunClosedLoopLostInitialUlDciRecovery();
        RunClosedLoopLostBootstrapShortBsrTbRecovery();
        RunSrTransMaxProgressionAndRachFallback(MilliSeconds(15), 85);
        RunSrTransMaxProgressionAndRachFallback(MilliSeconds(50), 205);
    }
};

/**
 * @ingroup tests
 * @brief Delivered PDCP SDU record captured by PdcpReordSpyUser.
 */
struct PdcpReordRxRecord
{
    Time time{Seconds(0)}; ///< Simulation timestamp of ReceivePdcpSdu()
    uint32_t marker{0};    ///< Big-endian 32-bit marker encoded in the SDU payload
    uint32_t size{0};      ///< Delivered PDCP SDU size in bytes
    uint16_t rnti{0};      ///< Delivered RNTI
    uint8_t lcid{0};       ///< Delivered LCID
};

/**
 * @ingroup tests
 * @brief NrPdcpSapUser spy recording timestamped SDU deliveries and payload SN markers.
 */
class PdcpReordSpyUser : public NrPdcpSapUser
{
  public:
    /**
     * Record a delivered PDCP SDU along with its simulation timestamp and payload marker.
     *
     * @param params PDCP SDU delivery parameters from NrPdcp.
     */
    void ReceivePdcpSdu(ReceivePdcpSduParameters params) override
    {
        PdcpReordRxRecord rec;
        rec.time = Simulator::Now();
        rec.size = params.pdcpSdu->GetSize();
        rec.rnti = params.rnti;
        rec.lcid = params.lcid;
        if (rec.size >= 4u)
        {
            uint8_t hdr[4] = {0, 0, 0, 0};
            params.pdcpSdu->CopyData(hdr, 4u);
            rec.marker = (static_cast<uint32_t>(hdr[0]) << 24u) |
                         (static_cast<uint32_t>(hdr[1]) << 16u) |
                         (static_cast<uint32_t>(hdr[2]) << 8u) |
                         static_cast<uint32_t>(hdr[3]);
        }
        records.push_back(rec);
    }

    std::vector<PdcpReordRxRecord> records; ///< Delivered SDUs in delivery order
};

/**
 * @ingroup tests
 * @brief Minimal NrRlcSapProvider capturing PDCP DATA PDUs emitted by a TX NrPdcp entity.
 */
class PdcpReordCaptureRlcProvider : public NrRlcSapProvider
{
  public:
    /**
     * Store the transmitted PDCP PDU for selective/out-of-order injection into RX NrPdcp.
     *
     * @param params PDCP PDU transmit parameters from NrPdcp.
     */
    void TransmitPdcpPdu(TransmitPdcpPduParameters params) override
    {
        txPdus.push_back(params.pdcpPdu);
    }

    std::vector<Ptr<Packet>> txPdus; ///< Captured PDCP DATA PDUs
};

/**
 * @ingroup tests
 * @brief Verify NrPdcp RX reordering when EnableReordering=true and ReorderingTimer=Time(0)
 *        (3GPP TS 38.331 Sec. 6.3.2 t-Reordering=ms0, TS 38.323 Sec. 5.2.2.1).
 *
 * Covers:
 *  1. Immediate expiry (0 ms) on single, multi-SN, and modulus-wraparound gaps for both 12-bit
 *     and 18-bit PDCP SN lengths, while keeping TS 38.323 Sec. 5.2.2.1 duplicate/stale
 *     suppression active (DoReceivePdu() scheduling path).
 *  2. Secondary-gap timer re-arming inside ExpireReorderingTimer() under ReorderingTimer=Time(0)
 *     for same-timestamp multi-gap bursts, dynamic RRC reconfiguration to ms0 while a non-zero
 *     timer is running, and post-handover SetAwaitingSnStatusTransfer() replay.
 *  3. Sustained stream crossing the 12-bit half-modulus reordering window (2048) after SN loss
 *     without deadlock or silent window-overflow drops.
 *  4. Reestablish() preservation of ms0 behavior and non-zero ReorderingTimer regression guard.
 */
class NrPdcpZeroReorderingTimerTestCase : public TestCase
{
  public:
    NrPdcpZeroReorderingTimerTestCase()
        : TestCase("NrPdcp RX reordering with ReorderingTimer=Time(0) (3GPP ms0)")
    {
    }

  private:
    /**
     * Build a PDCP SDU payload carrying a big-endian 32-bit sequence marker in its first 4 bytes.
     *
     * @param marker 32-bit identifier written into the payload prefix.
     * @param size Payload length in bytes (must be >= 4).
     * @return Newly allocated packet containing the marked payload.
     */
    static Ptr<Packet> MakeMarkedSdu(uint32_t marker, uint32_t size = 16u)
    {
        std::vector<uint8_t> buf(size, 0x5Au);
        buf[0] = static_cast<uint8_t>((marker >> 24u) & 0xFFu);
        buf[1] = static_cast<uint8_t>((marker >> 16u) & 0xFFu);
        buf[2] = static_cast<uint8_t>((marker >> 8u) & 0xFFu);
        buf[3] = static_cast<uint8_t>(marker & 0xFFu);
        return Create<Packet>(buf.data(), size);
    }

    /**
     * Generate an authentic PDCP DATA PDU with exact sequence number @p sn via @p txPdcp.
     *
     * @param txPdcp Transmitter NrPdcp entity configured with the desired SnFieldLength.
     * @param cap Capturing RLC SAP provider attached to @p txPdcp.
     * @param sn Exact PDCP sequence number to assign.
     * @param rnti UE RNTI.
     * @param lcid Logical channel ID.
     * @return Copy of the encapsulated PDCP DATA PDU.
     */
    static Ptr<Packet> BuildPdcpDataPdu(Ptr<NrPdcp> txPdcp,
                                        PdcpReordCaptureRlcProvider& cap,
                                        uint32_t sn,
                                        uint16_t rnti = 1u,
                                        uint8_t lcid = 3u)
    {
        txPdcp->SetStatus(NrPdcp::Status{sn, 0u});
        cap.txPdus.clear();
        NrPdcpSapProvider::TransmitPdcpSduParameters params{};
        params.pdcpSdu = MakeMarkedSdu(sn);
        params.rnti = rnti;
        params.lcid = lcid;
        txPdcp->GetNrPdcpSapProvider()->TransmitPdcpSdu(params);
        return cap.txPdus.back()->Copy();
    }

    /**
     * Subtest 1: Verify DoReceivePdu() schedules immediate t-Reordering=ms0 expiry on single-SN,
     * multi-SN, and modulus-wraparound gaps while retaining duplicate/stale PDU rejection.
     *
     * @param snFieldLength PDCP SN length in bits (12 or 18).
     */
    void RunSingleAndRepeatedGapWithMs0(uint8_t snFieldLength)
    {
        Config::Reset();
        const std::string tag =
            "[PdcpMs0Gap-" + std::to_string(static_cast<uint32_t>(snFieldLength)) + "b] ";
        const uint32_t mod = (snFieldLength >= 18u) ? 262144u : 4096u;

        PdcpReordCaptureRlcProvider cap;
        PdcpReordSpyUser rxUser;
        Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
        Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();

        std::size_t countAt6ms = 0u;
        uint32_t rxSnAt6ms = 0u;
        std::size_t countAt11ms = 0u;
        uint32_t rxSnAt11ms = 0u;
        std::size_t countAt16ms = 0u;
        uint32_t rxSnAt16ms = 0u;
        std::size_t countAt31ms = 0u;
        uint32_t rxSnAt31ms = 0u;
        std::size_t countAt51ms = 0u;
        uint32_t rxSnAt51ms = 0u;

        ScopedCleanupGuard cleanup([&]() {
            if (txPdcp)
            {
                txPdcp->SetNrRlcSapProvider(nullptr);
                txPdcp->SetNrPdcpSapUser(nullptr);
                txPdcp->Dispose();
                txPdcp = nullptr;
            }
            if (rxPdcp)
            {
                rxPdcp->SetNrRlcSapProvider(nullptr);
                rxPdcp->SetNrPdcpSapUser(nullptr);
                rxPdcp->Dispose();
                rxPdcp = nullptr;
            }
            Simulator::Destroy();
        });

        txPdcp->SetAttribute("SnFieldLength", UintegerValue(snFieldLength));
        txPdcp->SetNrRlcSapProvider(&cap);
        txPdcp->SetRnti(1u);
        txPdcp->SetLcId(3u);

        rxPdcp->SetAttribute("SnFieldLength", UintegerValue(snFieldLength));
        rxPdcp->SetAttribute("EnableReordering", BooleanValue(true));
        rxPdcp->SetAttribute("ReorderingTimer", TimeValue(Time(0)));
        rxPdcp->SetNrPdcpSapUser(&rxUser);
        rxPdcp->SetRnti(1u);
        rxPdcp->SetLcId(3u);

        TimeValue configuredTimer;
        rxPdcp->GetAttribute("ReorderingTimer", configuredTimer);
        NS_TEST_EXPECT_MSG_EQ(configuredTimer.Get(),
                              Time(0),
                              tag << "ReorderingTimer must accept Time(0) (3GPP ms0)");

        // In-order SN 0 at t = 5 ms.
        Simulator::Schedule(MilliSeconds(5), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 0u));
        });
        Simulator::Schedule(MilliSeconds(6), [&]() {
            countAt6ms = rxUser.records.size();
            rxSnAt6ms = rxPdcp->GetStatus().rxSn;
        });

        // Lose SN 1; deliver SN 2 at t = 10 ms. t-Reordering=ms0 must expire at t = 10 ms.
        Simulator::Schedule(MilliSeconds(10), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 2u));
        });
        Simulator::Schedule(MilliSeconds(11), [&]() {
            countAt11ms = rxUser.records.size();
            rxSnAt11ms = rxPdcp->GetStatus().rxSn;
        });

        // Late lost SN 1 and duplicate SN 2 must be dropped by TS 38.323 Sec. 5.2.2.1 window check.
        Simulator::Schedule(MilliSeconds(15), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 1u));
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 2u));
        });
        Simulator::Schedule(MilliSeconds(16), [&]() {
            countAt16ms = rxUser.records.size();
            rxSnAt16ms = rxPdcp->GetStatus().rxSn;
        });

        // In-order SN 3 at t = 20 ms.
        Simulator::Schedule(MilliSeconds(20), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 3u));
        });

        // Multi-SN gap: lose SN 4 and SN 5; deliver SN 6 at t = 30 ms.
        Simulator::Schedule(MilliSeconds(30), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 6u));
        });
        Simulator::Schedule(MilliSeconds(31), [&]() {
            countAt31ms = rxUser.records.size();
            rxSnAt31ms = rxPdcp->GetStatus().rxSn;
        });

        // Late SN 4 and SN 5 at t = 35 ms must be dropped.
        Simulator::Schedule(MilliSeconds(35), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 4u));
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 5u));
        });

        // Wraparound boundary: set RX_DELIV = mod - 2, deliver mod - 2, lose mod - 1, deliver 0.
        Simulator::Schedule(MilliSeconds(40), [&]() {
            rxPdcp->SetStatus(NrPdcp::Status{0u, mod - 2u});
        });
        Simulator::Schedule(MilliSeconds(45), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, mod - 2u));
        });
        Simulator::Schedule(MilliSeconds(50), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 0u));
        });
        Simulator::Schedule(MilliSeconds(51), [&]() {
            countAt51ms = rxUser.records.size();
            rxSnAt51ms = rxPdcp->GetStatus().rxSn;
        });
        Simulator::Schedule(MilliSeconds(55), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, mod - 1u));
        });
        Simulator::Schedule(MilliSeconds(60), [&]() {
            rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 1u));
        });

        Simulator::Stop(MilliSeconds(70));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(countAt6ms, 1u, tag << "In-order SN 0 must be delivered");
        NS_TEST_EXPECT_MSG_EQ(rxSnAt6ms, 1u, tag << "RX_DELIV after SN 0");
        NS_TEST_EXPECT_MSG_EQ(countAt11ms,
                              2u,
                              tag << "SN 2 after lost SN 1 must expire immediately under ms0 "
                                     "instead of deadlocking m_rxDeliv");
        NS_TEST_EXPECT_MSG_EQ(rxSnAt11ms, 3u, tag << "RX_DELIV must advance past lost SN 1 to 3");
        NS_TEST_EXPECT_MSG_EQ(countAt16ms,
                              2u,
                              tag << "Late SN 1 and duplicate SN 2 must be dropped under ms0");
        NS_TEST_EXPECT_MSG_EQ(rxSnAt16ms, 3u, tag << "RX_DELIV unchanged after stale/dup drop");
        NS_TEST_EXPECT_MSG_EQ(countAt31ms,
                              4u,
                              tag << "SN 6 after multi-SN gap (4, 5 lost) must expire immediately");
        NS_TEST_EXPECT_MSG_EQ(rxSnAt31ms, 7u, tag << "RX_DELIV must advance past SN 4-5 gap to 7");
        NS_TEST_EXPECT_MSG_EQ(countAt51ms,
                              6u,
                              tag << "Wrapped SN 0 after lost (mod-1) must expire immediately");
        NS_TEST_EXPECT_MSG_EQ(rxSnAt51ms,
                              1u,
                              tag << "RX_DELIV must wrap cleanly from (mod-1) to 1");
        NS_TEST_EXPECT_MSG_EQ(rxPdcp->GetStatus().rxSn,
                              2u,
                              tag << "Final RX_DELIV after late (mod-1) drop and SN 1 delivery");

        const std::vector<std::pair<uint32_t, Time>> expected = {
            {0u, MilliSeconds(5)},
            {2u, MilliSeconds(10)},
            {3u, MilliSeconds(20)},
            {6u, MilliSeconds(30)},
            {mod - 2u, MilliSeconds(45)},
            {0u, MilliSeconds(50)},
            {1u, MilliSeconds(60)},
        };
        NS_TEST_EXPECT_MSG_EQ(rxUser.records.size(),
                              expected.size(),
                              tag << "Exact delivered SDU count (no deadlock, no stale leaks)");
        const std::size_t nCheck = std::min(rxUser.records.size(), expected.size());
        for (std::size_t i = 0u; i < nCheck; ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].marker,
                                  expected[i].first,
                                  tag << "Delivered SDU marker mismatch at index " << i);
            NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].time,
                                  expected[i].second,
                                  tag << "Delivered SDU timestamp must show 0 ms ms0 delay at "
                                         "index "
                                      << i);
        }
    }

    /**
     * Subtest 2: Verify secondary-gap timer re-arming inside ExpireReorderingTimer() when
     * ReorderingTimer=Time(0), covering same-timestamp multi-gap bursts, dynamic reconfiguration
     * to ms0 while a non-zero timer is pending, and post-HO SetAwaitingSnStatusTransfer() replay.
     */
    void RunSecondaryGapRearmInExpireReorderingTimer()
    {
        // --- Part 2A: Same-timestamp multi-gap burst under ReorderingTimer=Time(0) (18-bit) ---
        {
            Config::Reset();
            const std::string tag = "[PdcpMs0BurstRearm] ";

            PdcpReordCaptureRlcProvider cap;
            PdcpReordSpyUser rxUser;
            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();
            std::size_t countAt11ms = 0u;
            uint32_t rxSnAt11ms = 0u;
            std::size_t countAt21ms = 0u;

            ScopedCleanupGuard cleanup([&]() {
                if (txPdcp)
                {
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (rxPdcp)
                {
                    rxPdcp->SetNrRlcSapProvider(nullptr);
                    rxPdcp->SetNrPdcpSapUser(nullptr);
                    rxPdcp->Dispose();
                    rxPdcp = nullptr;
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(18u));
            txPdcp->SetNrRlcSapProvider(&cap);
            txPdcp->SetRnti(1u);
            txPdcp->SetLcId(3u);

            rxPdcp->SetAttribute("SnFieldLength", UintegerValue(18u));
            rxPdcp->SetAttribute("EnableReordering", BooleanValue(true));
            rxPdcp->SetAttribute("ReorderingTimer", TimeValue(Time(0)));
            rxPdcp->SetNrPdcpSapUser(&rxUser);
            rxPdcp->SetRnti(1u);
            rxPdcp->SetLcId(3u);

            // Single-slot burst with three separate gaps (0, 2, 4 lost) plus contiguous SN 6:
            // SN 1 arms RX_REORD=2; SN 3, 5, 6 advance RX_NEXT=7 while timer is pending so
            // ExpireReorderingTimer() must re-arm for RX_REORD=7 with Time(0).
            Simulator::Schedule(MilliSeconds(10), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 1u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 3u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 5u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 6u));
            });
            Simulator::Schedule(MilliSeconds(11), [&]() {
                countAt11ms = rxUser.records.size();
                rxSnAt11ms = rxPdcp->GetStatus().rxSn;
            });
            Simulator::Schedule(MilliSeconds(20), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 0u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 2u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 4u));
            });
            Simulator::Schedule(MilliSeconds(21), [&]() { countAt21ms = rxUser.records.size(); });
            Simulator::Schedule(MilliSeconds(25), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 7u));
            });

            Simulator::Stop(MilliSeconds(35));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(countAt11ms,
                                  4u,
                                  tag << "ExpireReorderingTimer() must re-arm under ms0 to drain "
                                         "all secondary gaps (SN 1, 3, 5, 6) at t = 10 ms");
            NS_TEST_EXPECT_MSG_EQ(rxSnAt11ms, 7u, tag << "RX_DELIV must advance to 7 after burst");
            NS_TEST_EXPECT_MSG_EQ(countAt21ms,
                                  4u,
                                  tag << "Late SN 0, 2, 4 arriving after ms0 drain must be dropped");
            NS_TEST_EXPECT_MSG_EQ(rxPdcp->GetStatus().rxSn,
                                  8u,
                                  tag << "Final RX_DELIV after SN 7 delivery");

            const std::vector<std::pair<uint32_t, Time>> expected = {
                {1u, MilliSeconds(10)},
                {3u, MilliSeconds(10)},
                {5u, MilliSeconds(10)},
                {6u, MilliSeconds(10)},
                {7u, MilliSeconds(25)},
            };
            NS_TEST_EXPECT_MSG_EQ(rxUser.records.size(),
                                  expected.size(),
                                  tag << "Total delivered SDUs in multi-gap burst");
            const std::size_t nCheck = std::min(rxUser.records.size(), expected.size());
            for (std::size_t i = 0u; i < nCheck; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].marker,
                                      expected[i].first,
                                      tag << "Delivered marker mismatch at index " << i);
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].time,
                                      expected[i].second,
                                      tag << "Delivered timestamp mismatch at index " << i);
            }
        }

        // --- Part 2B: Dynamic RRC reconfig to Time(0) while a non-zero timer is pending ---
        {
            Config::Reset();
            const std::string tag = "[PdcpMs0InflightRearm] ";

            PdcpReordCaptureRlcProvider cap;
            PdcpReordSpyUser rxUser;
            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();
            std::size_t countAt59ms = 0u;
            uint32_t rxSnAt59ms = 0u;
            std::size_t countAt61ms = 0u;
            uint32_t rxSnAt61ms = 0u;
            std::size_t countAt71ms = 0u;

            ScopedCleanupGuard cleanup([&]() {
                if (txPdcp)
                {
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (rxPdcp)
                {
                    rxPdcp->SetNrRlcSapProvider(nullptr);
                    rxPdcp->SetNrPdcpSapUser(nullptr);
                    rxPdcp->Dispose();
                    rxPdcp = nullptr;
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(12u));
            txPdcp->SetNrRlcSapProvider(&cap);
            txPdcp->SetRnti(1u);
            txPdcp->SetLcId(3u);

            rxPdcp->SetAttribute("SnFieldLength", UintegerValue(12u));
            rxPdcp->SetAttribute("EnableReordering", BooleanValue(true));
            rxPdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(50)));
            rxPdcp->SetNrPdcpSapUser(&rxUser);
            rxPdcp->SetRnti(1u);
            rxPdcp->SetLcId(3u);

            // SN 1 at t = 10 ms arms 50 ms timer (RX_REORD=2, fires at t = 60 ms).
            Simulator::Schedule(MilliSeconds(10), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 1u));
            });
            // SN 3 and SN 4 at t = 20 ms create a secondary gap at SN 2 (RX_NEXT=5).
            Simulator::Schedule(MilliSeconds(20), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 3u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 4u));
            });
            // Reconfigure ReorderingTimer to ms0 at t = 30 ms while initial 50 ms timer runs.
            Simulator::Schedule(MilliSeconds(30), [&]() {
                rxPdcp->SetAttribute("ReorderingTimer", TimeValue(Time(0)));
            });
            Simulator::Schedule(MilliSeconds(59), [&]() {
                countAt59ms = rxUser.records.size();
                rxSnAt59ms = rxPdcp->GetStatus().rxSn;
            });
            // At t = 60 ms, ExpireReorderingTimer() delivers SN 1 (RX_DELIV=2 != RX_NEXT=5)
            // and MUST re-arm with ReorderingTimer=Time(0) so SN 3 and SN 4 deliver at t = 60 ms.
            Simulator::Schedule(MilliSeconds(61), [&]() {
                countAt61ms = rxUser.records.size();
                rxSnAt61ms = rxPdcp->GetStatus().rxSn;
            });
            Simulator::Schedule(MilliSeconds(70), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 0u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 2u));
            });
            Simulator::Schedule(MilliSeconds(71), [&]() { countAt71ms = rxUser.records.size(); });
            Simulator::Schedule(MilliSeconds(80), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 5u));
            });

            Simulator::Stop(MilliSeconds(120));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(countAt59ms,
                                  0u,
                                  tag << "In-flight 50 ms timer must not expire before t = 60 ms");
            NS_TEST_EXPECT_MSG_EQ(rxSnAt59ms, 0u, tag << "RX_DELIV before initial timer expiry");
            NS_TEST_EXPECT_MSG_EQ(countAt61ms,
                                  3u,
                                  tag << "ExpireReorderingTimer() must re-arm with ms0 and "
                                         "deliver buffered SN 3 and SN 4 at t = 60 ms");
            NS_TEST_EXPECT_MSG_EQ(rxSnAt61ms,
                                  5u,
                                  tag << "RX_DELIV must advance past secondary gap to 5");
            NS_TEST_EXPECT_MSG_EQ(countAt71ms, 3u, tag << "Late SN 0 and SN 2 must be dropped");
            NS_TEST_EXPECT_MSG_EQ(rxPdcp->GetStatus().rxSn,
                                  6u,
                                  tag << "Final RX_DELIV after SN 5 delivery");

            const std::vector<std::pair<uint32_t, Time>> expected = {
                {1u, MilliSeconds(60)},
                {3u, MilliSeconds(60)},
                {4u, MilliSeconds(60)},
                {5u, MilliSeconds(80)},
            };
            NS_TEST_EXPECT_MSG_EQ(rxUser.records.size(),
                                  expected.size(),
                                  tag << "Exact delivered count after in-flight ms0 reconfig");
            const std::size_t nCheck = std::min(rxUser.records.size(), expected.size());
            for (std::size_t i = 0u; i < nCheck; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].marker,
                                      expected[i].first,
                                      tag << "Delivered marker mismatch at index " << i);
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].time,
                                      expected[i].second,
                                      tag << "Delivered timestamp mismatch at index " << i);
            }
        }

        // --- Part 2C: SetAwaitingSnStatusTransfer() replay with multi-gap and ms0 ---
        {
            Config::Reset();
            const std::string tag = "[PdcpMs0PreSyncReplay] ";

            PdcpReordCaptureRlcProvider cap;
            PdcpReordSpyUser rxUser;
            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();
            std::size_t countAt10ms = 0u;
            std::size_t countAt16ms = 0u;
            uint32_t rxSnAt16ms = 0u;

            ScopedCleanupGuard cleanup([&]() {
                if (txPdcp)
                {
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (rxPdcp)
                {
                    rxPdcp->SetNrRlcSapProvider(nullptr);
                    rxPdcp->SetNrPdcpSapUser(nullptr);
                    rxPdcp->Dispose();
                    rxPdcp = nullptr;
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(18u));
            txPdcp->SetNrRlcSapProvider(&cap);
            txPdcp->SetRnti(1u);
            txPdcp->SetLcId(3u);

            rxPdcp->SetAttribute("SnFieldLength", UintegerValue(18u));
            rxPdcp->SetAttribute("EnableReordering", BooleanValue(true));
            rxPdcp->SetAttribute("ReorderingTimer", TimeValue(Time(0)));
            rxPdcp->SetNrPdcpSapUser(&rxUser);
            rxPdcp->SetRnti(1u);
            rxPdcp->SetLcId(3u);
            rxPdcp->SetAwaitingSnStatusTransfer(true);

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 101u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 103u));
            });
            Simulator::Schedule(MilliSeconds(10), [&]() { countAt10ms = rxUser.records.size(); });
            Simulator::Schedule(MilliSeconds(15), [&]() {
                rxPdcp->SetStatus(NrPdcp::Status{0u, 100u});
            });
            Simulator::Schedule(MilliSeconds(16), [&]() {
                countAt16ms = rxUser.records.size();
                rxSnAt16ms = rxPdcp->GetStatus().rxSn;
            });
            Simulator::Schedule(MilliSeconds(20), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 100u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 102u));
            });
            Simulator::Schedule(MilliSeconds(25), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 104u));
            });

            Simulator::Stop(MilliSeconds(35));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(countAt10ms,
                                  0u,
                                  tag << "Pre-sync PDUs must wait for SN STATUS TRANSFER");
            NS_TEST_EXPECT_MSG_EQ(countAt16ms,
                                  2u,
                                  tag << "Pre-sync replay with SN 100 & 102 lost must deliver "
                                         "both SN 101 and SN 103 at t = 15 ms");
            NS_TEST_EXPECT_MSG_EQ(rxSnAt16ms, 104u, tag << "RX_DELIV after pre-sync replay");
            NS_TEST_EXPECT_MSG_EQ(rxPdcp->GetStatus().rxSn,
                                  105u,
                                  tag << "Final RX_DELIV after late drops and SN 104");

            const std::vector<std::pair<uint32_t, Time>> expected = {
                {101u, MilliSeconds(15)},
                {103u, MilliSeconds(15)},
                {104u, MilliSeconds(25)},
            };
            NS_TEST_EXPECT_MSG_EQ(rxUser.records.size(),
                                  expected.size(),
                                  tag << "Total delivered SDUs in pre-sync replay scenario");
            const std::size_t nCheck = std::min(rxUser.records.size(), expected.size());
            for (std::size_t i = 0u; i < nCheck; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].marker,
                                      expected[i].first,
                                      tag << "Delivered marker mismatch at index " << i);
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].time,
                                      expected[i].second,
                                      tag << "Delivered timestamp mismatch at index " << i);
            }
        }
    }

    /**
     * Subtest 3: Verify a stream exceeding the 12-bit half-modulus reordering window (2048) after
     * initial and mid-stream SN losses delivers every non-lost SDU without deadlock or window
     * overflow drops under ReorderingTimer=Time(0).
     */
    void RunHalfModulusStreamNoDeadlockWithMs0()
    {
        Config::Reset();
        const std::string tag = "[PdcpMs0HalfModStream] ";
        constexpr uint32_t lastSn = 2060u;

        PdcpReordCaptureRlcProvider cap;
        PdcpReordSpyUser rxUser;
        Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
        Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();

        ScopedCleanupGuard cleanup([&]() {
            if (txPdcp)
            {
                txPdcp->SetNrRlcSapProvider(nullptr);
                txPdcp->SetNrPdcpSapUser(nullptr);
                txPdcp->Dispose();
                txPdcp = nullptr;
            }
            if (rxPdcp)
            {
                rxPdcp->SetNrRlcSapProvider(nullptr);
                rxPdcp->SetNrPdcpSapUser(nullptr);
                rxPdcp->Dispose();
                rxPdcp = nullptr;
            }
            Simulator::Destroy();
        });

        txPdcp->SetAttribute("SnFieldLength", UintegerValue(12u));
        txPdcp->SetNrRlcSapProvider(&cap);
        txPdcp->SetRnti(1u);
        txPdcp->SetLcId(3u);

        rxPdcp->SetAttribute("SnFieldLength", UintegerValue(12u));
        rxPdcp->SetAttribute("EnableReordering", BooleanValue(true));
        rxPdcp->SetAttribute("ReorderingTimer", TimeValue(Time(0)));
        rxPdcp->SetNrPdcpSapUser(&rxUser);
        rxPdcp->SetRnti(1u);
        rxPdcp->SetLcId(3u);

        for (uint32_t sn = 0u; sn <= lastSn; ++sn)
        {
            if (sn == 0u || sn == 1000u)
            {
                continue;
            }
            Simulator::Schedule(MicroSeconds(100u * (sn + 1u)), [&, sn]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, sn));
            });
        }

        Simulator::Stop(MilliSeconds(250));
        Simulator::Run();

        constexpr std::size_t expectedCount = 2059u;
        NS_TEST_EXPECT_MSG_EQ(rxUser.records.size(),
                              expectedCount,
                              tag << "All 2059 non-lost SDUs across half-modulus window (2048) "
                                     "must be delivered under ReorderingTimer=Time(0)");
        NS_TEST_EXPECT_MSG_EQ(rxPdcp->GetStatus().rxSn,
                              lastSn + 1u,
                              tag << "RX_DELIV must advance cleanly to 2061 without stalling");

        uint32_t mismatchCount = 0u;
        std::size_t firstMismatchIdx = 0u;
        uint32_t firstExpectedSn = 0u;
        uint32_t firstActualSn = 0u;
        const std::size_t nCheck = std::min(rxUser.records.size(), expectedCount);
        for (std::size_t i = 0u; i < nCheck; ++i)
        {
            const uint32_t expectedSn = static_cast<uint32_t>((i < 999u) ? (i + 1u) : (i + 2u));
            const Time expectedTime = MicroSeconds(100u * (expectedSn + 1u));
            if (rxUser.records[i].marker != expectedSn || rxUser.records[i].time != expectedTime)
            {
                if (mismatchCount == 0u)
                {
                    firstMismatchIdx = i;
                    firstExpectedSn = expectedSn;
                    firstActualSn = rxUser.records[i].marker;
                }
                ++mismatchCount;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(mismatchCount,
                              0u,
                              tag << "Every delivered SDU must match ascending SN and 0 ms delay "
                                     "(first mismatch at idx="
                                  << firstMismatchIdx << ", expectedSn=" << firstExpectedSn
                                  << ", actualSn=" << firstActualSn << ")");
    }

    /**
     * Subtest 4: Verify Reestablish() preserves ReorderingTimer=Time(0) operation and non-zero
     * ReorderingTimer keeps exact deferred expiry, cancellation, and secondary-gap re-arming.
     */
    void RunReestablishAndNonZeroReorderingTimerRegression()
    {
        // --- Part 4A: Reestablish() preserves ReorderingTimer=Time(0) ---
        {
            Config::Reset();
            const std::string tag = "[PdcpMs0Reestablish] ";

            PdcpReordCaptureRlcProvider cap;
            PdcpReordSpyUser rxUser;
            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();
            uint32_t rxSnAfterReestablish = 999u;

            ScopedCleanupGuard cleanup([&]() {
                if (txPdcp)
                {
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (rxPdcp)
                {
                    rxPdcp->SetNrRlcSapProvider(nullptr);
                    rxPdcp->SetNrPdcpSapUser(nullptr);
                    rxPdcp->Dispose();
                    rxPdcp = nullptr;
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(12u));
            txPdcp->SetNrRlcSapProvider(&cap);
            txPdcp->SetRnti(1u);
            txPdcp->SetLcId(3u);

            rxPdcp->SetAttribute("SnFieldLength", UintegerValue(12u));
            rxPdcp->SetAttribute("EnableReordering", BooleanValue(true));
            rxPdcp->SetAttribute("ReorderingTimer", TimeValue(Time(0)));
            rxPdcp->SetNrPdcpSapUser(&rxUser);
            rxPdcp->SetRnti(1u);
            rxPdcp->SetLcId(3u);

            Simulator::Schedule(MilliSeconds(10), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 1u));
            });
            Simulator::Schedule(MilliSeconds(20), [&]() {
                rxPdcp->Reestablish();
                rxSnAfterReestablish = rxPdcp->GetStatus().rxSn;
            });
            Simulator::Schedule(MilliSeconds(30), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 1u));
            });

            Simulator::Stop(MilliSeconds(40));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rxSnAfterReestablish,
                                  0u,
                                  tag << "Reestablish() must reset RX_DELIV to 0");
            NS_TEST_EXPECT_MSG_EQ(rxUser.records.size(),
                                  2u,
                                  tag << "Post-Reestablish SN 1 (SN 0 lost) must also expire "
                                         "immediately under ms0");
            NS_TEST_EXPECT_MSG_EQ(rxPdcp->GetStatus().rxSn,
                                  2u,
                                  tag << "Post-Reestablish RX_DELIV must advance to 2");
            if (rxUser.records.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[0].time,
                                      MilliSeconds(10),
                                      tag << "First SN 1 timestamp");
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[1].time,
                                      MilliSeconds(30),
                                      tag << "Post-Reestablish SN 1 timestamp");
            }
        }

        // --- Part 4B: Non-zero ReorderingTimer=50 ms regression guard ---
        {
            Config::Reset();
            const std::string tag = "[PdcpNonZeroTimerGuard] ";

            PdcpReordCaptureRlcProvider cap;
            PdcpReordSpyUser rxUser;
            Ptr<NrPdcp> txPdcp = CreateObject<NrPdcp>();
            Ptr<NrPdcp> rxPdcp = CreateObject<NrPdcp>();
            std::size_t countAt30ms = 0u;
            std::size_t countAt99ms = 0u;
            std::size_t countAt101ms = 0u;
            uint32_t rxSnAt101ms = 0u;
            std::size_t countAt149ms = 0u;
            std::size_t countAt151ms = 0u;
            uint32_t rxSnAt151ms = 0u;

            ScopedCleanupGuard cleanup([&]() {
                if (txPdcp)
                {
                    txPdcp->SetNrRlcSapProvider(nullptr);
                    txPdcp->SetNrPdcpSapUser(nullptr);
                    txPdcp->Dispose();
                    txPdcp = nullptr;
                }
                if (rxPdcp)
                {
                    rxPdcp->SetNrRlcSapProvider(nullptr);
                    rxPdcp->SetNrPdcpSapUser(nullptr);
                    rxPdcp->Dispose();
                    rxPdcp = nullptr;
                }
                Simulator::Destroy();
            });

            txPdcp->SetAttribute("SnFieldLength", UintegerValue(18u));
            txPdcp->SetNrRlcSapProvider(&cap);
            txPdcp->SetRnti(1u);
            txPdcp->SetLcId(3u);

            rxPdcp->SetAttribute("SnFieldLength", UintegerValue(18u));
            rxPdcp->SetAttribute("EnableReordering", BooleanValue(true));
            rxPdcp->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(50)));
            rxPdcp->SetNrPdcpSapUser(&rxUser);
            rxPdcp->SetRnti(1u);
            rxPdcp->SetLcId(3u);

            // Gap resolved before 50 ms expiry -> in-order delivery and timer cancellation.
            Simulator::Schedule(MilliSeconds(10), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 1u));
            });
            Simulator::Schedule(MilliSeconds(30), [&]() { countAt30ms = rxUser.records.size(); });
            Simulator::Schedule(MilliSeconds(35), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 0u));
            });

            // Two consecutive gaps: SN 3 at t = 50 ms (expires at 100 ms), SN 5 at t = 70 ms
            // (re-armed at 100 ms, expires at 150 ms).
            Simulator::Schedule(MilliSeconds(50), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 3u));
            });
            Simulator::Schedule(MilliSeconds(70), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 5u));
            });
            Simulator::Schedule(MilliSeconds(99), [&]() { countAt99ms = rxUser.records.size(); });
            Simulator::Schedule(MilliSeconds(101), [&]() {
                countAt101ms = rxUser.records.size();
                rxSnAt101ms = rxPdcp->GetStatus().rxSn;
            });
            Simulator::Schedule(MilliSeconds(149), [&]() { countAt149ms = rxUser.records.size(); });
            Simulator::Schedule(MilliSeconds(151), [&]() {
                countAt151ms = rxUser.records.size();
                rxSnAt151ms = rxPdcp->GetStatus().rxSn;
            });
            Simulator::Schedule(MilliSeconds(160), [&]() {
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 2u));
                rxPdcp->GetNrRlcSapUser()->ReceivePdcpPdu(BuildPdcpDataPdu(txPdcp, cap, 4u));
            });

            Simulator::Stop(MilliSeconds(170));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(countAt30ms,
                                  0u,
                                  tag << "Non-zero ReorderingTimer must buffer SN 1 before expiry");
            NS_TEST_EXPECT_MSG_EQ(countAt99ms,
                                  2u,
                                  tag << "SN 3 must remain buffered before t = 100 ms");
            NS_TEST_EXPECT_MSG_EQ(countAt101ms,
                                  3u,
                                  tag << "SN 3 must deliver at t = 100 ms expiry");
            NS_TEST_EXPECT_MSG_EQ(rxSnAt101ms, 4u, tag << "RX_DELIV at t = 101 ms");
            NS_TEST_EXPECT_MSG_EQ(countAt149ms,
                                  3u,
                                  tag << "SN 5 must wait for re-armed 50 ms timer (t = 150 ms)");
            NS_TEST_EXPECT_MSG_EQ(countAt151ms,
                                  4u,
                                  tag << "SN 5 must deliver at re-armed t = 150 ms expiry");
            NS_TEST_EXPECT_MSG_EQ(rxSnAt151ms, 6u, tag << "RX_DELIV at t = 151 ms");

            const std::vector<std::pair<uint32_t, Time>> expected = {
                {0u, MilliSeconds(35)},
                {1u, MilliSeconds(35)},
                {3u, MilliSeconds(100)},
                {5u, MilliSeconds(150)},
            };
            NS_TEST_EXPECT_MSG_EQ(rxUser.records.size(),
                                  expected.size(),
                                  tag << "Exact delivered count (late SN 2, 4 dropped)");
            const std::size_t nCheck = std::min(rxUser.records.size(), expected.size());
            for (std::size_t i = 0u; i < nCheck; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].marker,
                                      expected[i].first,
                                      tag << "Delivered marker mismatch at index " << i);
                NS_TEST_EXPECT_MSG_EQ(rxUser.records[i].time,
                                      expected[i].second,
                                      tag << "Delivered timestamp mismatch at index " << i);
            }
        }
    }

    void DoRun() override
    {
        RunSingleAndRepeatedGapWithMs0(12u);
        RunSingleAndRepeatedGapWithMs0(18u);
        RunSecondaryGapRearmInExpireReorderingTimer();
        RunHalfModulusStreamNoDeadlockWithMs0();
        RunReestablishAndNonZeroReorderingTimerRegression();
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
        AddTestCase(new NrNtnRlcAmStatusAndPollRetxTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHdFddTaShiftGuardAndChannelsTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnHalfDuplexFddTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnPartialHarqDisablingPidCollisionTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnBlindHarqCombiningAndDedupTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnUeSideHdFddTaDivergenceTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnMimoCsiFeederCascadeTestCase(), Duration::QUICK);
        AddTestCase(new NrRlcMaxRetxDeferredRlfTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRlcAmEntityEpochAndDuSwitchTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRlcAmMultiPduTxOpportunityTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnTransparentDlCtrlAndUlSrsCascadeTestCase(), Duration::QUICK);
        AddTestCase(new NrHarqPhyNdiToggleAndLifecycleFlushTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnRlcAmUlRetxBsrAndMacDeadlockTestCase(), Duration::QUICK);
        AddTestCase(new NrRlcAmStatusNackAndPollRetxBsrTestCase(), Duration::QUICK);
        AddTestCase(new NrRlcUmIdleToActiveBsrTimerAndDeadlockTestCase(), Duration::QUICK);
        AddTestCase(new NrPdcpZeroReorderingTimerTestCase(), Duration::QUICK);
        AddTestCase(new NrNtnPartialHarqFeedbackEnabledStarvationTestCase(), Duration::QUICK);
    }
};

static NrNtnPhase2TestSuite g_nrNtnPhase2TestSuite;

} // namespace
