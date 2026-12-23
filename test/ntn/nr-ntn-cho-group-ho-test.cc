// SPDX-License-Identifier: GPL-2.0-only

#include "ns3/applications-module.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/core-module.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/internet-module.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-gnb-rrc.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-ntn-cho-algorithm.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/aerospace-common.h"
#include "ns3/aerospace-sgp4-mobility-model.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/test.h"

#include <set>

using namespace ns3;

namespace
{

// -----------------------------------------------------------------------------
// Case 1: 3GPP Rel-17/18 NTN CHO (CondEventT1, CondEventD1, Elevation CHO)
// -----------------------------------------------------------------------------
class NrNtnChoTriggersAndHandoverTestCase : public TestCase
{
  public:
    NrNtnChoTriggersAndHandoverTestCase()
        : TestCase("3GPP Rel-17 NTN CHO triggers T1, D1, Elevation and live 2-sat handover")
    {
    }

  private:
    class MockHoSapUser : public NrHandoverManagementSapUser
    {
      public:
        std::vector<uint8_t> AddUeMeasReportConfigForHandover(
            NrRrcSap::ReportConfigEutra) override
        {
            return {1};
        }
        void TriggerHandover(uint16_t rnti, uint16_t targetCellId) override
        {
            triggered.emplace_back(rnti, targetCellId);
        }
        bool IsHandoverRestricted(uint16_t, uint16_t) override
        {
            return false;
        }
        std::vector<std::pair<uint16_t, uint16_t>> triggered;
    };

    void DoRun() override
    {
        // --- A. Unit verification of CondEventT1 (time-based) & CondEventD1 (distance-based) ---
        Config::Reset();
        Ptr<GeocentricConstantPositionMobilityModel> ueMob =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        ueMob->SetGeographicPosition(Vector(0.0, 2.5, 0.0)); // ~278 km East of ref1, ~55 km of ref2

        Ptr<GeocentricConstantPositionMobilityModel> sat1 =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        sat1->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        Ptr<GeocentricConstantPositionMobilityModel> sat2 =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        sat2->SetGeographicPosition(Vector(0.0, 3.0, 600000.0));

        // CondEventD1 test
        Ptr<NrNtnChoAlgorithm> choD1 = CreateObject<NrNtnChoAlgorithm>();
        choD1->SetAttribute("TriggerMode", EnumValue(NrNtnChoAlgorithm::COND_EVENT_D1));
        choD1->SetAttribute("D1ServingThresholdM", DoubleValue(200000.0));
        choD1->SetAttribute("D1TargetThresholdM", DoubleValue(150000.0));
        MockHoSapUser mockUserD1;
        choD1->SetNrHandoverManagementSapUser(&mockUserD1);

        Ptr<GeocentricConstantPositionMobilityModel> ref1 =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        ref1->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        Ptr<GeocentricConstantPositionMobilityModel> ref2 =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        ref2->SetGeographicPosition(Vector(0.0, 3.0, 0.0));

        choD1->RegisterServingCell({1, sat1, ref1->GetGeocentricPosition(), Seconds(0)});
        choD1->RegisterNeighborCell({2, sat2, ref2->GetGeocentricPosition(), Seconds(0)});
        choD1->RegisterUeMobility(1, ueMob);
        choD1->EvaluateAllUes();
        NS_TEST_ASSERT_MSG_EQ(mockUserD1.triggered.size(),
                              1,
                              "CondEventD1 must trigger CHO when UE leaves ref1 and enters ref2");
        NS_TEST_ASSERT_MSG_EQ(mockUserD1.triggered[0].second, 2, "CondEventD1 must select cell 2");

        // CondEventT1 test (tServiceStop = 0.5 s, leadTime = 0.2 s -> fires at >= 0.3 s)
        Ptr<NrNtnChoAlgorithm> choT1 = CreateObject<NrNtnChoAlgorithm>();
        choT1->SetAttribute("TriggerMode", EnumValue(NrNtnChoAlgorithm::COND_EVENT_T1));
        choT1->SetAttribute("T1LeadTime", TimeValue(MilliSeconds(200)));
        MockHoSapUser mockUserT1;
        choT1->SetNrHandoverManagementSapUser(&mockUserT1);
        choT1->RegisterServingCell({1, sat1, ref1->GetGeocentricPosition(), MilliSeconds(500)});
        choT1->RegisterNeighborCell({2, sat2, ref2->GetGeocentricPosition(), MilliSeconds(1500)});
        choT1->RegisterUeMobility(1, ueMob);
        choT1->StartEvaluation(MilliSeconds(50));

        Simulator::Schedule(MilliSeconds(200), [this, &mockUserT1]() {
            NS_TEST_ASSERT_MSG_EQ(mockUserT1.triggered.size(),
                                  0,
                                  "CondEventT1 must NOT fire before tServiceStop - T1LeadTime");
        });
        Simulator::Stop(MilliSeconds(450));
        Simulator::Run();
        NS_TEST_ASSERT_MSG_EQ(mockUserT1.triggered.size(),
                              1,
                              "CondEventT1 must trigger once t >= tServiceStop - T1LeadTime");
        choT1->StopEvaluation();
        Simulator::Destroy();

        // --- B. End-to-end 2-Satellite LEO CHO Handover (Elevation mode) ---
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        NodeContainer satNodes;
        satNodes.Create(2);
        // Sat 0 setting at low elevation (~15 deg from UE at lat=0, lon=0)
        Ptr<GeocentricConstantPositionMobilityModel> s0 =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        s0->SetGeographicPosition(Vector(0.0, -14.0, 600000.0));
        satNodes.Get(0)->AggregateObject(s0);
        // Sat 1 overhead at high elevation (~90 deg)
        Ptr<GeocentricConstantPositionMobilityModel> s1 =
            CreateObject<GeocentricConstantPositionMobilityModel>();
        s1->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
        satNodes.Get(1)->AggregateObject(s1);

        NodeContainer ueNodes;
        ueNodes.Create(1);
        Ptr<GeocentricEcefMobilityModel> uMob = CreateObject<GeocentricEcefMobilityModel>();
        uMob->SetGeographicPosition(Vector(0.0, 0.0, 0.0));
        ueNodes.Get(0)->AggregateObject(uMob);

        CcBwpCreator ccBwpCreator;
        OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.0e9, 10e6, 1));
        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        chHelper->AssignChannelsToBands({band});
        auto allBwps = CcBwpCreator::GetAllBwps({band});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetHandoverAlgorithmType("ns3::NrNtnChoAlgorithm");
        nrHelper->SetHandoverAlgorithmAttribute(
            "TriggerMode",
            EnumValue(NrNtnChoAlgorithm::COND_EVENT_ELEVATION));
        nrHelper->SetHandoverAlgorithmAttribute("MinServingElevationDeg", DoubleValue(25.0));
        nrHelper->SetHandoverAlgorithmAttribute("MinTargetElevationDeg", DoubleValue(40.0));

        nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
        nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
        nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));
        nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));

        auto gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        auto ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);
        nrHelper->AddX2Interface(satNodes);

        // Attach NTN TA manager to verify automatic retargeting from Sat 0 to Sat 1 during HO
        Ptr<NrUeNetDevice> ueDev = DynamicCast<NrUeNetDevice>(ueDevs.Get(0));
        Ptr<NrNtnTimingAdvance> ueTa = CreateObject<NrNtnTimingAdvance>();
        ueTa->SetUeMobility(uMob);
        ueTa->SetSatelliteMobility(s0);
        ueDev->GetPhy(0)->SetNtnTimingAdvance(ueTa);

        InternetStackHelper internet;
        internet.Install(ueNodes);
        epcHelper->AssignUeIpv4Address(ueDevs);
        nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(0));

        const uint16_t cell0 = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0))->GetCellId();
        const uint16_t cell1 = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(1))->GetCellId();
        Ptr<NrNtnChoAlgorithm> cho0 =
            DynamicCast<NrNtnChoAlgorithm>(satNodes.Get(0)->GetObject<NrHandoverAlgorithm>());
        // Retrieve CHO algorithm from gNB device if aggregated there
        if (!cho0)
        {
            cho0 = DynamicCast<NrGnbNetDevice>(gnbDevs.Get(0))->GetObject<NrNtnChoAlgorithm>();
        }
        // Register serving/neighbor geometry directly via NrGnbRrc's handover algorithm pointer
        // or trigger at t=0.25s once UE is connected
        uint32_t hoEndOkCount = 0;
        uint16_t finalCellId = 0;
        ueDev->GetRrc()->TraceConnectWithoutContext(
            "HandoverEndOk",
            MakeBoundCallback(
                +[](std::pair<uint32_t*, uint16_t*> out, uint64_t, uint16_t cid, uint16_t) {
                    (*out.first)++;
                    *out.second = cid;
                },
                std::make_pair(&hoEndOkCount, &finalCellId)));

        // Evaluate elevation-based CHO at t=0.25 s
        Simulator::Schedule(MilliSeconds(250), [gnbDevs, ueDev, s0, s1, uMob, cell0, cell1]() {
            PointerValue pv;
            gnbDevs.Get(0)->GetAttribute("NrHandoverAlgorithm", pv);
            Ptr<NrNtnChoAlgorithm> alg = pv.Get<NrNtnChoAlgorithm>();
            if (alg)
            {
                alg->RegisterServingCell({cell0, s0, Vector(0, 0, 0), Seconds(0)});
                alg->RegisterNeighborCell({cell1, s1, Vector(0, 0, 0), Seconds(0)});
                alg->RegisterUeMobility(ueDev->GetRrc()->GetRnti(), uMob);
                alg->EvaluateAllUes();
            }
        });

        Simulator::Stop(Seconds(0.8));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(hoEndOkCount, 1, "Elevation-triggered CHO must complete 1 handover");
        NS_TEST_ASSERT_MSG_EQ(finalCellId, cell1, "UE must be handed over to overhead Sat 1");
        // Verify NrNtnTimingAdvance automatically retargeted from Sat 0 (~1600 km) to Sat 1 (600 km)
        const double oneWayAfterMs = ueTa->GetTrueOneWayDelay().GetMilliSeconds();
        NS_TEST_ASSERT_MSG_LT(oneWayAfterMs,
                              3.0,
                              "NrNtnTimingAdvance must retarget to overhead Sat 1 (~2 ms delay)");
        Simulator::Destroy();
    }
};

// -----------------------------------------------------------------------------
// Case 2: 50-UE Simultaneous RACH-less Group Handover
// -----------------------------------------------------------------------------
class NrNtn50UeRachLessGroupHoTestCase : public TestCase
{
  public:
    NrNtn50UeRachLessGroupHoTestCase()
        : TestCase("50-UE simultaneous RACH-less NTN group handover without preamble exhaustion")
    {
    }

  private:
    void DoRun() override
    {
        Config::Reset();
        RngSeedManager::SetSeed(1);
        RngSeedManager::SetRun(1);

        constexpr uint32_t NUM_UES = 50;
        Config::SetDefault("ns3::NrGnbRrc::EnableRachLessHandover", BooleanValue(true));
        Config::SetDefault("ns3::NrUeRrc::EnableRachLessHandover", BooleanValue(true));
        Config::SetDefault("ns3::NrGnbRrc::HandoverJoiningTimeoutDuration", TimeValue(Seconds(2)));
        Config::SetDefault("ns3::NrGnbRrc::HandoverLeavingTimeoutDuration", TimeValue(Seconds(2)));

        NodeContainer satNodes;
        satNodes.Create(2);
        for (uint32_t i = 0; i < 2; ++i)
        {
            Ptr<GeocentricConstantPositionMobilityModel> mob =
                CreateObject<GeocentricConstantPositionMobilityModel>();
            mob->SetGeographicPosition(Vector(0.0, i * 1.0, 600000.0));
            satNodes.Get(i)->AggregateObject(mob);
        }

        NodeContainer ueNodes;
        ueNodes.Create(NUM_UES);
        for (uint32_t i = 0; i < NUM_UES; ++i)
        {
            Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
            mob->SetGeographicPosition(Vector(0.01 * (i % 5), 0.01 * (i / 5), 0.0));
            ueNodes.Get(i)->AggregateObject(mob);
        }

        CcBwpCreator ccBwpCreator;
        OperationBandInfo band = ccBwpCreator.CreateOperationBandContiguousCc(
            CcBwpCreator::SimpleOperationBandConf(2.0e9, 20e6, 1));
        Ptr<NrChannelHelper> chHelper = CreateObject<NrChannelHelper>();
        chHelper->ConfigureFactories("NTN-Rural", "LOS", "ThreeGpp");
        chHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));
        chHelper->AssignChannelsToBands({band});
        auto allBwps = CcBwpCreator::GetAllBwps({band});

        Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper>();
        Ptr<IdealBeamformingHelper> bfHelper = CreateObject<IdealBeamformingHelper>();
        bfHelper->SetAttribute("BeamformingMethod",
                               TypeIdValue(DirectPathBeamforming::GetTypeId()));

        Ptr<NrHelper> nrHelper = CreateObject<NrHelper>();
        nrHelper->SetEpcHelper(epcHelper);
        nrHelper->SetBeamformingHelper(bfHelper);
        nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
        nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
        nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
        nrHelper->SetGnbAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(45.0))));
        nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
        nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
        nrHelper->SetUeAntennaAttribute(
            "AntennaElement",
            PointerValue(
                CreateObjectWithAttributes<IsotropicAntennaModel>("Gain", DoubleValue(35.0))));

        auto gnbDevs = nrHelper->InstallGnbDevice(satNodes, allBwps);
        auto ueDevs = nrHelper->InstallUeDevice(ueNodes, allBwps);
        nrHelper->AddX2Interface(satNodes);

        InternetStackHelper internet;
        internet.Install(ueNodes);
        epcHelper->AssignUeIpv4Address(ueDevs);
        for (uint32_t i = 0; i < NUM_UES; ++i)
        {
            nrHelper->AttachToGnb(ueDevs.Get(i), gnbDevs.Get(0));
        }

        uint32_t noPreambleFailures = 0;
        DynamicCast<NrGnbNetDevice>(gnbDevs.Get(1))
            ->GetRrc()
            ->TraceConnectWithoutContext(
                "HandoverFailureNoPreamble",
                MakeBoundCallback(
                    +[](uint32_t* c, uint64_t, uint16_t, uint16_t) { ++(*c); },
                    &noPreambleFailures));

        std::set<uint64_t> completedImsis;
        for (uint32_t i = 0; i < NUM_UES; ++i)
        {
            DynamicCast<NrUeNetDevice>(ueDevs.Get(i))
                ->GetRrc()
                ->TraceConnectWithoutContext(
                    "HandoverEndOk",
                    MakeBoundCallback(
                        +[](std::set<uint64_t>* s, uint64_t imsi, uint16_t, uint16_t) {
                            s->insert(imsi);
                        },
                        &completedImsis));
        }

        // Trigger ALL 50 UEs simultaneously at t = 0.25 s (would fail >12 UEs without RACH-less!)
        for (uint32_t i = 0; i < NUM_UES; ++i)
        {
            nrHelper->HandoverRequest(MilliSeconds(250),
                                      ueDevs.Get(i),
                                      gnbDevs.Get(0),
                                      gnbDevs.Get(1));
        }

        Simulator::Stop(Seconds(0.8));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(noPreambleFailures,
                              0,
                              "RACH-less group HO must incur ZERO NC-RACH preamble failures");
        NS_TEST_ASSERT_MSG_EQ(completedImsis.size(),
                              NUM_UES,
                              "All 50 simultaneous UEs must complete RACH-less group handover");
        Simulator::Destroy();
    }
};

class NrNtnChoGroupHoTestSuite : public TestSuite
{
  public:
    NrNtnChoGroupHoTestSuite()
        : TestSuite("nr-ntn-cho-group-ho", Type::SYSTEM)
    {
        AddTestCase(new NrNtnChoTriggersAndHandoverTestCase(), Duration::QUICK);
        AddTestCase(new NrNtn50UeRachLessGroupHoTestCase(), Duration::QUICK);
    }
};

static NrNtnChoGroupHoTestSuite g_nrNtnChoGroupHoTestSuite;

} // namespace
