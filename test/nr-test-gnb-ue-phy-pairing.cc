// Copyright (c) 2026 Tom Henderson
//
// SPDX-License-Identifier: NIST-Software

#include "ns3/antenna-module.h"
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/nr-module.h"
#include "ns3/test.h"

/**
 * @file nr-test-gnb-ue-phy-pairing.cc
 * @ingroup test
 *
 * @brief Test suite `nr-gnb-ue-phy-pairing`: a gNB PHY must work with the UE PHY that is on
 * its own carrier, whatever the index of that bandwidth part at the UE.
 */
namespace ns3
{

/**
 * @ingroup test
 * @brief Beams and MIMO feedback of a UE served on a carrier whose bandwidth part index
 * differs at the gNB and at the UE.
 *
 * Two gNBs, each with one bandwidth part (index 0) on its own carrier: gNB 0 at 2.8 GHz and
 * gNB 1 at 3.5 GHz. The UE has a bandwidth part on each carrier, in that order (index 0 at
 * 2.8 GHz, index 1 at 3.5 GHz), as a UE for an inter-frequency handover has. It attaches to
 * the gNB on the carrier under test. Both gNBs and the UE have uniform planar arrays, and
 * IdealBeamformingHelper computes the beams with CellScanBeamforming.
 *
 * Once the UE is connected, the test checks that:
 * - the beam that NrGnbPhy::GetBeamId() gives for the UE's RNTI, which the scheduler uses to
 *   group UEs, is the beam that the beamforming helper stored for the UE in the gNB's beam
 *   manager, not the default BeamId(0, 0) of a UE that the gNB PHY does not find;
 * - the UE PHY on the serving carrier holds a beam toward the gNB, not the quasi-omni beam;
 * - the UE PHY on the serving carrier has the precoding matrix search that MIMO feedback
 *   needs.
 *
 * On the carrier at 2.8 GHz the two indices are equal; on the carrier at 3.5 GHz the gNB's
 * index is 0 and the UE's is 1.
 */
class NrGnbUePhyPairingTestCase : public TestCase
{
  public:
    /**
     * Constructor.
     * @param servingCarrier the carrier of the serving gNB: 0 (2.8 GHz) or 1 (3.5 GHz)
     */
    NrGnbUePhyPairingTestCase(uint32_t servingCarrier);

  private:
    void DoRun() override;

    /**
     * Check the beams of the connected UE.
     * @param gnbDev the serving gNB
     * @param ueDev the UE
     */
    void CheckBeams(Ptr<NrGnbNetDevice> gnbDev, Ptr<NrUeNetDevice> ueDev);

    uint32_t m_servingCarrier; ///< carrier of the serving gNB
    bool m_checked{false};     ///< whether CheckBeams() ran
};

NrGnbUePhyPairingTestCase::NrGnbUePhyPairingTestCase(uint32_t servingCarrier)
    : TestCase(servingCarrier == 0 ? "Served on the UE's bandwidth part 0 (2.8 GHz)"
                                   : "Served on the UE's bandwidth part 1 (3.5 GHz)"),
      m_servingCarrier(servingCarrier)
{
}

void
NrGnbUePhyPairingTestCase::CheckBeams(Ptr<NrGnbNetDevice> gnbDev, Ptr<NrUeNetDevice> ueDev)
{
    m_checked = true;
    const uint16_t rnti = ueDev->GetRrc()->GetRnti();
    NS_TEST_ASSERT_MSG_NE(rnti, 0, "The UE did not connect");

    auto gnbPhy = NrHelper::GetGnbPhy(gnbDev, 0);
    const BeamId stored = gnbPhy->GetSpectrumPhy()->GetBeamManager()->GetBeamId(ueDev);
    NS_TEST_ASSERT_MSG_NE(stored,
                          OMNI_BEAM_ID,
                          "The beamforming helper stored no beam for the UE at the gNB");
    NS_TEST_ASSERT_MSG_NE(stored,
                          BeamId::GetEmptyBeamId(),
                          "The stored beam is indistinguishable from a UE not found");
    NS_TEST_EXPECT_MSG_EQ(gnbPhy->GetBeamId(rnti),
                          stored,
                          "The gNB PHY does not find the UE's beam from its RNTI");

    auto uePhy = NrHelper::GetUePhy(ueDev, m_servingCarrier);
    NS_TEST_EXPECT_MSG_NE(uePhy->GetSpectrumPhy()->GetBeamManager()->GetBeamId(gnbDev),
                          OMNI_BEAM_ID,
                          "The UE PHY on the serving carrier has no beam toward the gNB");
    NS_TEST_EXPECT_MSG_NE(uePhy->GetPmSearch(),
                          nullptr,
                          "The UE PHY on the serving carrier has no precoding matrix search");
}

void
NrGnbUePhyPairingTestCase::DoRun()
{
    auto epcHelper = CreateObject<NrPointToPointEpcHelper>();
    auto beamformingHelper = CreateObject<IdealBeamformingHelper>();
    beamformingHelper->SetAttribute("BeamformingMethod",
                                    TypeIdValue(CellScanBeamforming::GetTypeId()));
    auto nrHelper = CreateObject<NrHelper>();
    nrHelper->SetBeamformingHelper(beamformingHelper);
    nrHelper->SetEpcHelper(epcHelper);
    nrHelper->SetAttribute("UseIdealRrc", BooleanValue(true));
    nrHelper->SetAttribute("CsiFeedbackFlags", UintegerValue(CQI_PDSCH_MIMO));

    auto channelHelper = CreateObject<NrChannelHelper>();
    channelHelper->ConfigureFactories("UMi", "LOS", "ThreeGpp");
    channelHelper->SetPathlossAttribute("ShadowingEnabled", BooleanValue(false));

    // One band per carrier; the band objects must outlive the bandwidth part vectors
    CcBwpCreator ccBwpCreator;
    CcBwpCreator::SimpleOperationBandConf conf0(2.8e9, 20e6, 1);
    CcBwpCreator::SimpleOperationBandConf conf1(3.5e9, 20e6, 1);
    auto band0 = ccBwpCreator.CreateOperationBandContiguousCc(conf0);
    auto band1 = ccBwpCreator.CreateOperationBandContiguousCc(conf1);
    channelHelper->AssignChannelsToBands({band0, band1});
    auto bwps0 = CcBwpCreator::GetAllBwps({band0});
    auto bwps1 = CcBwpCreator::GetAllBwps({band1});

    NodeContainer gnbNodes;
    gnbNodes.Create(2);
    NodeContainer ueNodes;
    ueNodes.Create(1);
    MobilityHelper mobility;
    auto positions = CreateObject<ListPositionAllocator>();
    positions->Add(Vector(0, 0, 10));
    positions->Add(Vector(200, 0, 10));
    positions->Add(Vector(m_servingCarrier == 0 ? 30 : 230, 20, 1.5));
    mobility.SetPositionAllocator(positions);
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(gnbNodes);
    mobility.Install(ueNodes);

    nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(4));
    nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(4));
    nrHelper->SetGnbAntennaAttribute("AntennaElement",
                                     PointerValue(CreateObject<IsotropicAntennaModel>()));
    nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(2));
    nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(2));
    nrHelper->SetUeAntennaAttribute("AntennaElement",
                                    PointerValue(CreateObject<IsotropicAntennaModel>()));

    NetDeviceContainer gnbDevs;
    gnbDevs.Add(nrHelper->InstallGnbDevice(gnbNodes.Get(0), bwps0));
    gnbDevs.Add(nrHelper->InstallGnbDevice(gnbNodes.Get(1), bwps1));
    auto ueDevs = nrHelper->InstallUeDevice(ueNodes, {bwps0.front(), bwps1.front()});

    nrHelper->AttachToGnb(ueDevs.Get(0), gnbDevs.Get(m_servingCarrier));

    nrHelper->AssignStreams(
        {.ueNodes = ueNodes, .gnbNodes = gnbNodes, .gnbDevs = gnbDevs, .ueDevs = ueDevs});

    Simulator::Schedule(MilliSeconds(200),
                        &NrGnbUePhyPairingTestCase::CheckBeams,
                        this,
                        gnbDevs.Get(m_servingCarrier)->GetObject<NrGnbNetDevice>(),
                        ueDevs.Get(0)->GetObject<NrUeNetDevice>());
    Simulator::Stop(MilliSeconds(250));
    Simulator::Run();
    Simulator::Destroy();

    NS_TEST_ASSERT_MSG_EQ(m_checked, true, "The check did not run");
}

/**
 * @ingroup test
 * @brief Test suite for the pairing of gNB and UE PHYs by carrier.
 */
class NrGnbUePhyPairingTestSuite : public TestSuite
{
  public:
    NrGnbUePhyPairingTestSuite()
        : TestSuite("nr-gnb-ue-phy-pairing", Type::SYSTEM)
    {
        AddTestCase(new NrGnbUePhyPairingTestCase(0), Duration::QUICK);
        AddTestCase(new NrGnbUePhyPairingTestCase(1), Duration::QUICK);
    }
};

static NrGnbUePhyPairingTestSuite
    g_nrGnbUePhyPairingTestSuite; //!< Static variable for test initialization

} // namespace ns3
