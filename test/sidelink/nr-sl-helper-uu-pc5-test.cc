// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

/**
 * @file nr-sl-helper-uu-pc5-test.cc
 * @ingroup test
 *
 * Test that NrSlHelper::InstallUuPc5UeDevice() installs Uu and PC5 MAC, PHY
 * and spectrum PHY types on the intended bandwidth parts, that the
 * SetUu...Attribute() and SetPc5...Attribute() settings reach only their own
 * bandwidth parts, and that the sidelink error model type is taken from the
 * NrSlSpectrumPhy::SlErrorModelType attribute.  Test that the single
 * bandwidth part NrSlHelper::InstallPc5UeDevice() applies the
 * preconfiguration, that the SetSl...() settings reach the installed
 * objects, and the helper's antenna and MCS controller defaults.
 */

#include "ns3/antenna-module.h"
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/nr-module.h"
#include "ns3/spectrum-module.h"
#include "ns3/test.h"

#include <optional>

using namespace ns3;

namespace
{

const uint8_t g_uuBwpId = 0;  //!< Index of the Uu bandwidth part
const uint8_t g_pc5BwpId = 1; //!< Index of the PC5 bandwidth part

/**
 * Install one UE with a Uu bandwidth part (index 0) and a PC5 bandwidth part
 * (index 1), each on its own frequency, with a default preconfiguration.
 *
 * @param nrSlHelper The helper, already configured by the caller
 * @return The installed UE device
 */
Ptr<NrUeNetDevice>
InstallUuPc5Ue(Ptr<NrSlHelper> nrSlHelper)
{
    const double uuFrequency = 3.5e9;
    const double pc5Frequency = 5.89e9;
    const double bandwidth = 20e6;

    NodeContainer ueNodes;
    ueNodes.Create(1);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(ueNodes);

    auto channel = CreateObject<SingleModelSpectrumChannel>();
    std::vector<BandwidthPartInfoPtr> bwps;
    for (auto frequency : {uuFrequency, pc5Frequency})
    {
        auto bwpInfo = std::make_unique<BandwidthPartInfo>();
        bwpInfo->m_bwpId = bwps.size();
        bwpInfo->m_centralFrequency = frequency;
        bwpInfo->m_lowerFrequency = frequency - bandwidth / 2;
        bwpInfo->m_higherFrequency = frequency + bandwidth / 2;
        bwpInfo->SetChannel(channel);
        bwps.push_back(std::move(bwpInfo));
    }
    BandwidthPartInfoPtrVector allBwps(bwps.begin(), bwps.end());

    auto preconfig = CreateObject<NrSlPreconfigurationFactory>()->Create(pc5Frequency, bandwidth);
    NetDeviceContainer devs =
        nrSlHelper->InstallUuPc5UeDevice(ueNodes, allBwps, {g_pc5BwpId}, preconfig);
    return devs.Get(0)->GetObject<NrUeNetDevice>();
}

/**
 * Install one UE with the single bandwidth part NrSlHelper::InstallPc5UeDevice().
 *
 * @param nrSlHelper The helper, already configured by the caller
 * @param factory The preconfiguration factory, or nullptr for the default
 * @return The installed UE device
 */
Ptr<NetDevice>
InstallPc5Ue(Ptr<NrSlHelper> nrSlHelper, Ptr<const NrSlPreconfigurationFactory> factory)
{
    NodeContainer ueNodes;
    ueNodes.Create(1);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(ueNodes);

    auto channel = CreateObject<SingleModelSpectrumChannel>();
    NetDeviceContainer devs =
        nrSlHelper->InstallPc5UeDevice(ueNodes, channel, 5.89e9, 20e6, factory);
    return devs.Get(0);
}

/**
 * Get the sidelink error model type of the PC5 spectrum PHY of a UE installed
 * with InstallUuPc5Ue().
 *
 * @param ueDev The UE device
 * @return The error model type, or TypeId() if the UE has no PC5 spectrum PHY
 *         or no error model
 */
TypeId
GetPc5ErrorModelType(Ptr<NrUeNetDevice> ueDev)
{
    auto spectrumPhy = ueDev->GetPhy(g_pc5BwpId)->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
    if (!spectrumPhy || !spectrumPhy->GetSlErrorModel())
    {
        return TypeId();
    }
    return spectrumPhy->GetSlErrorModel()->GetInstanceTypeId();
}

} // namespace

/**
 * @ingroup nr-test
 *
 * Install one UE with a Uu bandwidth part (index 0) and a PC5 bandwidth part
 * (index 1) and check the installed types and a MAC attribute set per interface.
 */
class NrSlHelperUuPc5TestCase : public TestCase
{
  public:
    NrSlHelperUuPc5TestCase();

  private:
    void DoRun() override;
};

NrSlHelperUuPc5TestCase::NrSlHelperUuPc5TestCase()
    : TestCase("Uu and PC5 bandwidth parts on one UE")
{
}

void
NrSlHelperUuPc5TestCase::DoRun()
{
    const uint32_t uuHarqProcesses = 7;
    const uint32_t pc5HarqProcesses = 5;

    auto nrSlHelper = CreateObject<NrSlHelper>();
    nrSlHelper->SetUuMacAttribute("NumHarqProcess", UintegerValue(uuHarqProcesses));
    nrSlHelper->SetPc5MacAttribute("NumHarqProcess", UintegerValue(pc5HarqProcesses));

    auto ueDev = InstallUuPc5Ue(nrSlHelper);
    NS_TEST_ASSERT_MSG_NE(ueDev, nullptr, "NrUeNetDevice not installed");

    auto uuMac = ueDev->GetMac(g_uuBwpId);
    auto uuPhy = ueDev->GetPhy(g_uuBwpId);
    NS_TEST_EXPECT_MSG_EQ(uuMac->GetInstanceTypeId(), NrUeMac::GetTypeId(), "Uu MAC type");
    NS_TEST_EXPECT_MSG_EQ(uuPhy->GetInstanceTypeId(), NrUePhy::GetTypeId(), "Uu PHY type");
    NS_TEST_EXPECT_MSG_EQ(uuPhy->GetSpectrumPhy()->GetInstanceTypeId(),
                          NrSpectrumPhy::GetTypeId(),
                          "Uu spectrum PHY type");

    auto pc5Mac = ueDev->GetMac(g_pc5BwpId);
    auto pc5Phy = ueDev->GetPhy(g_pc5BwpId);
    NS_TEST_EXPECT_MSG_EQ(pc5Mac->GetInstanceTypeId(), NrSlUeMac::GetTypeId(), "PC5 MAC type");
    NS_TEST_EXPECT_MSG_EQ(pc5Phy->GetInstanceTypeId(), NrSlUePhy::GetTypeId(), "PC5 PHY type");
    NS_TEST_EXPECT_MSG_EQ(pc5Phy->GetSpectrumPhy()->GetInstanceTypeId(),
                          NrSlSpectrumPhy::GetTypeId(),
                          "PC5 spectrum PHY type");

    UintegerValue harqProcesses;
    uuMac->GetAttribute("NumHarqProcess", harqProcesses);
    NS_TEST_EXPECT_MSG_EQ(harqProcesses.Get(), uuHarqProcesses, "Uu MAC attribute");
    pc5Mac->GetAttribute("NumHarqProcess", harqProcesses);
    NS_TEST_EXPECT_MSG_EQ(harqProcesses.Get(), pc5HarqProcesses, "PC5 MAC attribute");

    Simulator::Destroy();
}

/**
 * @ingroup nr-test
 *
 * Install one UE with a Uu and a PC5 bandwidth part and check the type of the
 * sidelink error model of the PC5 spectrum PHY.  The default of the
 * NrSlSpectrumPhy::SlErrorModelType attribute is set to the EPA model; the
 * helper either leaves it alone or overrides it with
 * NrSlHelper::SetSlErrorModelTypeId().
 */
class NrSlHelperErrorModelTypeTestCase : public TestCase
{
  public:
    /**
     * Constructor
     *
     * @param helperTypeId Error model type to pass to
     *        NrSlHelper::SetSlErrorModelTypeId(), or std::nullopt to not call it
     * @param expectedTypeId Expected type of the installed error model
     */
    NrSlHelperErrorModelTypeTestCase(std::optional<TypeId> helperTypeId, TypeId expectedTypeId);

  private:
    void DoRun() override;

    std::optional<TypeId> m_helperTypeId; //!< Type passed to the helper, if any
    TypeId m_expectedTypeId;              //!< Expected error model type
};

NrSlHelperErrorModelTypeTestCase::NrSlHelperErrorModelTypeTestCase(
    std::optional<TypeId> helperTypeId,
    TypeId expectedTypeId)
    : TestCase(helperTypeId ? "Error model type from NrSlHelper::SetSlErrorModelTypeId"
                            : "Error model type from the SlErrorModelType attribute default"),
      m_helperTypeId(helperTypeId),
      m_expectedTypeId(expectedTypeId)
{
}

void
NrSlHelperErrorModelTypeTestCase::DoRun()
{
    Config::SetDefault("ns3::NrSlSpectrumPhy::SlErrorModelType",
                       TypeIdValue(NrSlEpaErrorModel::GetTypeId()));
    auto nrSlHelper = CreateObject<NrSlHelper>();
    if (m_helperTypeId)
    {
        nrSlHelper->SetSlErrorModelTypeId(*m_helperTypeId);
    }

    auto ueDev = InstallUuPc5Ue(nrSlHelper);
    NS_TEST_ASSERT_MSG_NE(ueDev, nullptr, "NrUeNetDevice not installed");
    NS_TEST_EXPECT_MSG_EQ(GetPc5ErrorModelType(ueDev),
                          m_expectedTypeId,
                          "Sidelink error model type");

    Simulator::Destroy();
    Config::Reset();
}

/**
 * @ingroup nr-test
 *
 * Install two UEs with the same helper, changing the error model type with
 * NrSlHelper::SetSlErrorModelTypeId() between the two installs.  Check that
 * each UE keeps the type set before its own install.
 */
class NrSlHelperErrorModelTwoInstallsTestCase : public TestCase
{
  public:
    NrSlHelperErrorModelTwoInstallsTestCase();

  private:
    void DoRun() override;
};

NrSlHelperErrorModelTwoInstallsTestCase::NrSlHelperErrorModelTwoInstallsTestCase()
    : TestCase("Error model type set between two installs")
{
}

void
NrSlHelperErrorModelTwoInstallsTestCase::DoRun()
{
    auto nrSlHelper = CreateObject<NrSlHelper>();
    nrSlHelper->SetSlErrorModelTypeId(NrSlEpaErrorModel::GetTypeId());
    auto firstUe = InstallUuPc5Ue(nrSlHelper);
    nrSlHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    auto secondUe = InstallUuPc5Ue(nrSlHelper);
    NS_TEST_ASSERT_MSG_NE(firstUe, nullptr, "First NrUeNetDevice not installed");
    NS_TEST_ASSERT_MSG_NE(secondUe, nullptr, "Second NrUeNetDevice not installed");

    NS_TEST_EXPECT_MSG_EQ(GetPc5ErrorModelType(firstUe),
                          NrSlEpaErrorModel::GetTypeId(),
                          "First UE error model type");
    NS_TEST_EXPECT_MSG_EQ(GetPc5ErrorModelType(secondUe),
                          NrSlStaticErrorModel::GetTypeId(),
                          "Second UE error model type");

    Simulator::Destroy();
}

/**
 * @ingroup nr-test
 *
 * Install one UE with the single bandwidth part NrSlHelper::InstallPc5UeDevice()
 * and check, through the NrSlHelper::GetPc5...() and NrSlHelper::GetSl...()
 * getters, that the preconfiguration is applied and that the scheduler, MCS
 * controller and error model settings of the helper reach the UE.
 */
class NrSlHelperPc5InstallTestCase : public TestCase
{
  public:
    NrSlHelperPc5InstallTestCase();

  private:
    void DoRun() override;
};

NrSlHelperPc5InstallTestCase::NrSlHelperPc5InstallTestCase()
    : TestCase("Single bandwidth part install with scheduler, MCS controller and error model")
{
}

void
NrSlHelperPc5InstallTestCase::DoRun()
{
    const uint16_t numerology = 1;
    const uint32_t defaultMcs = 7;
    const double targetBler = 0.2;
    const double threshold = 0.05;

    auto nrSlHelper = CreateObject<NrSlHelper>();
    nrSlHelper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(defaultMcs));
    nrSlHelper->SetSlMcsControllerTypeId(NrSlOllaMcsController::GetTypeId());
    nrSlHelper->SetSlMcsControllerAttribute("TargetBler", DoubleValue(targetBler));
    nrSlHelper->SetSlErrorModelTypeId(NrSlStaticErrorModel::GetTypeId());
    nrSlHelper->SetSlErrorModelAttribute("Threshold", DoubleValue(threshold));
    auto factory = CreateObject<NrSlPreconfigurationFactory>();
    factory->SetAttribute("Numerology", UintegerValue(numerology));

    auto ueDev = InstallPc5Ue(nrSlHelper, factory);

    auto pc5Mac = NrSlHelper::GetPc5Mac(ueDev);
    auto pc5Phy = NrSlHelper::GetPc5Phy(ueDev);
    NS_TEST_ASSERT_MSG_NE(pc5Mac, nullptr, "PC5 MAC");
    NS_TEST_ASSERT_MSG_NE(pc5Phy, nullptr, "PC5 PHY");
    NS_TEST_EXPECT_MSG_EQ(pc5Phy->GetNumerology(), numerology, "Preconfigured numerology");

    auto scheduler = NrSlHelper::GetSlScheduler(ueDev);
    NS_TEST_ASSERT_MSG_NE(scheduler, nullptr, "Scheduler");
    UintegerValue mcs;
    scheduler->GetAttribute("DefaultMcs", mcs);
    NS_TEST_EXPECT_MSG_EQ(mcs.Get(), defaultMcs, "Scheduler attribute");

    auto controller = NrSlHelper::GetSlMcsController(ueDev);
    NS_TEST_ASSERT_MSG_NE(controller, nullptr, "MCS controller");
    NS_TEST_EXPECT_MSG_EQ(controller->GetInstanceTypeId(),
                          NrSlOllaMcsController::GetTypeId(),
                          "MCS controller type");
    DoubleValue bler;
    controller->GetAttribute("TargetBler", bler);
    NS_TEST_EXPECT_MSG_EQ(bler.Get(), targetBler, "MCS controller attribute");

    auto errorModel = pc5Phy->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>()->GetSlErrorModel();
    NS_TEST_ASSERT_MSG_NE(errorModel, nullptr, "Error model");
    NS_TEST_EXPECT_MSG_EQ(errorModel->GetInstanceTypeId(),
                          NrSlStaticErrorModel::GetTypeId(),
                          "Error model type");
    DoubleValue errorModelThreshold;
    errorModel->GetAttribute("Threshold", errorModelThreshold);
    NS_TEST_EXPECT_MSG_EQ(errorModelThreshold.Get(), threshold, "Error model attribute");

    Simulator::Destroy();
}

/**
 * @ingroup nr-test
 *
 * Install one UE with the single bandwidth part NrSlHelper::InstallPc5UeDevice()
 * and no preconfiguration factory, and check the defaults: numerology 0, a
 * single isotropic antenna element and no MCS controller.
 */
class NrSlHelperDefaultsTestCase : public TestCase
{
  public:
    NrSlHelperDefaultsTestCase();

  private:
    void DoRun() override;
};

NrSlHelperDefaultsTestCase::NrSlHelperDefaultsTestCase()
    : TestCase("Single bandwidth part install with helper and factory defaults")
{
}

void
NrSlHelperDefaultsTestCase::DoRun()
{
    auto nrSlHelper = CreateObject<NrSlHelper>();
    auto ueDev = InstallPc5Ue(nrSlHelper, nullptr);

    auto pc5Phy = NrSlHelper::GetPc5Phy(ueDev);
    NS_TEST_ASSERT_MSG_NE(pc5Phy, nullptr, "PC5 PHY");
    NS_TEST_EXPECT_MSG_EQ(pc5Phy->GetNumerology(), 0, "Default numerology");

    auto antenna = pc5Phy->GetSpectrumPhy()->GetAntenna()->GetObject<PhasedArrayModel>();
    NS_TEST_ASSERT_MSG_NE(antenna, nullptr, "Antenna");
    NS_TEST_EXPECT_MSG_EQ(antenna->GetNumRows(), 1U, "Antenna rows");
    NS_TEST_EXPECT_MSG_EQ(antenna->GetNumColumns(), 1U, "Antenna columns");
    NS_TEST_EXPECT_MSG_EQ(antenna->GetAntennaElement()->GetInstanceTypeId(),
                          IsotropicAntennaModel::GetTypeId(),
                          "Antenna element");

    NS_TEST_EXPECT_MSG_EQ(NrSlHelper::GetSlMcsController(ueDev), nullptr, "No MCS controller");

    Simulator::Destroy();
}

/**
 * @ingroup nr-test
 *
 * Test suite for NrSlHelper installation of sidelink UEs
 */
class NrSlHelperUuPc5TestSuite : public TestSuite
{
  public:
    NrSlHelperUuPc5TestSuite();
};

NrSlHelperUuPc5TestSuite::NrSlHelperUuPc5TestSuite()
    : TestSuite("nr-sl-helper-uu-pc5", Type::UNIT)
{
    AddTestCase(new NrSlHelperUuPc5TestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlHelperErrorModelTypeTestCase(std::nullopt, NrSlEpaErrorModel::GetTypeId()),
                TestCase::Duration::QUICK);
    AddTestCase(new NrSlHelperErrorModelTypeTestCase(NrSlStaticErrorModel::GetTypeId(),
                                                     NrSlStaticErrorModel::GetTypeId()),
                TestCase::Duration::QUICK);
    AddTestCase(new NrSlHelperErrorModelTwoInstallsTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlHelperPc5InstallTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlHelperDefaultsTestCase, TestCase::Duration::QUICK);
}

/// Static variable for test initialization
static NrSlHelperUuPc5TestSuite g_nrSlHelperUuPc5TestSuite;
