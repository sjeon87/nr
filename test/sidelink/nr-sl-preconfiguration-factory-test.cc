// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

/**
 * @file nr-sl-preconfiguration-factory-test.cc
 * @ingroup test
 *
 * Test that NrSlPreconfigurationFactory writes each attribute to its field of
 * NrSlRrcSap::SidelinkPreconfigNr, that every legal value of an encoded
 * attribute decodes to the value that was set, and that the factory builds
 * the same structure as the hand-built configuration blocks that the
 * scripts used before it, with the values of nr-sl-example.cc and the former
 * NrSlHelper defaults.
 */

#include "ns3/attribute-container.h"
#include "ns3/core-module.h"
#include "ns3/nr-module.h"
#include "ns3/test.h"

#include <bitset>
#include <list>
#include <string>
#include <vector>

using namespace ns3;

namespace
{

/**
 * @brief Build pool 0 by hand, with the TS 38.331 encoded values
 *
 * PSCCH of 1 symbol and 10 RBs, 10-RB subchannels, 100 ms sensing window,
 * selection window 5, at most 3 resources per SCI, sl-MinTimeGapPSFCH of 3
 * slots, reservation periods of 0, 20, 50 and 100 ms, and all RSRP thresholds
 * at -128 dBm.
 *
 * @param slTimeResource The sidelink bitmap
 * @param psfchPeriod The PSFCH period
 * @return The pool
 */
NrSlRrcSap::SlResourcePoolNr
HandBuiltPool(const std::vector<std::bitset<1>>& slTimeResource,
              const NrSlRrcSap::SlPsfchPeriod& psfchPeriod)
{
    NrSlRrcSap::SlResourcePoolNr pool;
    pool.slPscchConfig.setupRelease = NrSlRrcSap::SlPscchConfig::SETUP;
    pool.slPscchConfig.slTimeResourcePscch.resources = NrSlRrcSap::SlTimeResourcePscch::N1;
    pool.slPscchConfig.slFreqResourcePscch.resources = NrSlRrcSap::SlFreqResourcePscch::N10;
    pool.slSubchannelSize.numPrbs = NrSlRrcSap::SlSubchannelSize::N10;
    auto& rp = pool.slUeSelectedConfigRp;
    rp.slSensingWindow.windSize = NrSlRrcSap::SlSensingWindow::MS100;
    rp.slSelectionWindow.windSize = NrSlRrcSap::SlSelectionWindow::N5;
    for (auto period : {NrSlRrcSap::SlResourceReservePeriod::MS0,
                        NrSlRrcSap::SlResourceReservePeriod::MS20,
                        NrSlRrcSap::SlResourceReservePeriod::MS50,
                        NrSlRrcSap::SlResourceReservePeriod::MS100})
    {
        NrSlRrcSap::SlResourceReservePeriod entry;
        entry.period = period;
        rp.slResourceReservePeriodList.push_back(entry);
    }
    rp.slMaxNumPerReserve.maxNumPerRes = NrSlRrcSap::SlMaxNumPerReserve::N3;
    for (auto& threshold : rp.slThresRsrpList)
    {
        threshold.value = 1; // -128 dBm
    }
    pool.slTimeResource = slTimeResource;
    pool.slPsfchConfig.slPsfchPeriod = psfchPeriod;
    pool.slPsfchConfig.slMinTimeGapPsfch.gap = NrSlRrcSap::SlMinTimeGapPsfch::SL3;
    return pool;
}

/**
 * @brief Build a preconfiguration by hand, as the scripts did before the factory
 *
 * @param pool Pool 0
 * @param centerFrequencyHz slCenterFrequency
 * @param bandwidth100kHz SL-BWP-Generic bandwidth in units of 100 kHz
 * @param numerology SL-BWP-Generic numerology
 * @param tddPattern The TDD pattern
 * @return The preconfiguration
 */
NrSlRrcSap::SidelinkPreconfigNr
HandBuiltPreconfig(const NrSlRrcSap::SlResourcePoolNr& pool,
                   double centerFrequencyHz,
                   uint16_t bandwidth100kHz,
                   uint16_t numerology,
                   const std::string& tddPattern)
{
    NrSlRrcSap::SlResourcePoolConfigNr slresoPoolConfigNr;
    slresoPoolConfigNr.haveSlResourcePoolConfigNr = true;
    slresoPoolConfigNr.slResourcePoolId.id = 0;
    slresoPoolConfigNr.slResourcePool = pool;

    NrSlRrcSap::SlBwpPoolConfigCommonNr slBwpPoolConfigCommonNr;
    slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[0] = slresoPoolConfigNr;

    NrSlRrcSap::Bwp bwp;
    bwp.numerology = numerology;
    bwp.symbolsPerSlots = 14;
    bwp.rbPerRbg = 1;
    bwp.bandwidth = bandwidth100kHz;

    NrSlRrcSap::SlBwpGeneric slBwpGeneric;
    slBwpGeneric.bwp = bwp;
    slBwpGeneric.slLengthSymbols = NrSlRrcSap::GetSlLengthSymbolsEnum(14);
    slBwpGeneric.slStartSymbol = NrSlRrcSap::GetSlStartSymbolEnum(0);

    NrSlRrcSap::SlBwpConfigCommonNr slBwpConfigCommonNr;
    slBwpConfigCommonNr.haveSlBwpGeneric = true;
    slBwpConfigCommonNr.slBwpGeneric = slBwpGeneric;
    slBwpConfigCommonNr.haveSlBwpPoolConfigCommonNr = true;
    slBwpConfigCommonNr.slBwpPoolConfigCommonNr = slBwpPoolConfigCommonNr;

    NrSlRrcSap::SlFreqConfigCommonNr slFreConfigCommonNr;
    slFreConfigCommonNr.slCenterFrequency = centerFrequencyHz;
    slFreConfigCommonNr.slBwpList[0] = slBwpConfigCommonNr;

    NrSlRrcSap::SlUeSelectedConfig slUeSelectedPreConfig;
    slUeSelectedPreConfig.slProbResourceKeep = 0;
    NrSlRrcSap::SlPsschTxParameters psschParams;
    psschParams.slMaxTxTransNumPssch = 5;
    slUeSelectedPreConfig.slPsschTxConfigList.slPsschTxParameters[0] = psschParams;

    NrSlRrcSap::SidelinkPreconfigNr slPreConfigNr;
    slPreConfigNr.slPreconfigGeneral.slTddConfig.tddPattern = tddPattern;
    slPreConfigNr.slUeSelectedPreConfig = slUeSelectedPreConfig;
    slPreConfigNr.slPreconfigFreqInfoList[0] = slFreConfigCommonNr;
    return slPreConfigNr;
}

/**
 * @brief Get pool 0 of the first sidelink BWP of a preconfiguration
 * @param preconfig The preconfiguration
 * @return The pool
 */
const NrSlRrcSap::SlResourcePoolNr&
Pool0(const NrSlRrcSap::SidelinkPreconfigNr& preconfig)
{
    return preconfig.slPreconfigFreqInfoList[0]
        .slBwpList[0]
        .slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[0]
        .slResourcePool;
}

} // namespace

/**
 * @ingroup nr-test
 *
 * Base class with a field-by-field comparison of two preconfigurations
 */
class NrSlPreconfigurationFactoryTestBase : public TestCase
{
  protected:
    /**
     * @brief Constructor
     * @param name The test case name
     */
    NrSlPreconfigurationFactoryTestBase(const std::string& name)
        : TestCase(name)
    {
    }

    /**
     * @brief Compare two preconfigurations field by field
     *
     * @param actual The preconfiguration under test
     * @param expected The expected preconfiguration
     * @param label A label for the messages
     */
    void ComparePreconfig(const NrSlRrcSap::SidelinkPreconfigNr& actual,
                          const NrSlRrcSap::SidelinkPreconfigNr& expected,
                          const std::string& label);
};

void
NrSlPreconfigurationFactoryTestBase::ComparePreconfig(
    const NrSlRrcSap::SidelinkPreconfigNr& actual,
    const NrSlRrcSap::SidelinkPreconfigNr& expected,
    const std::string& label)
{
    auto Check = [this, &label](bool equal, const std::string& what) {
        NS_TEST_EXPECT_MSG_EQ(equal, true, label << ": " << what);
    };

    Check(actual.slPreconfigGeneral.slTddConfig.tddPattern ==
              expected.slPreconfigGeneral.slTddConfig.tddPattern,
          "tddPattern");
    Check(actual.slUeSelectedPreConfig.slProbResourceKeep ==
              expected.slUeSelectedPreConfig.slProbResourceKeep,
          "slProbResourceKeep");
    Check(actual.slUeSelectedPreConfig.slPsschTxConfigList.slPsschTxParameters[0]
                  .slMaxTxTransNumPssch ==
              expected.slUeSelectedPreConfig.slPsschTxConfigList.slPsschTxParameters[0]
                  .slMaxTxTransNumPssch,
          "slMaxTxTransNumPssch");

    for (std::size_t f = 0; f < actual.slPreconfigFreqInfoList.size(); ++f)
    {
        const auto& af = actual.slPreconfigFreqInfoList[f];
        const auto& ef = expected.slPreconfigFreqInfoList[f];
        std::string fl = "carrier " + std::to_string(f) + " ";
        Check(af.slCenterFrequency == ef.slCenterFrequency, fl + "slCenterFrequency");
        for (std::size_t b = 0; b < af.slBwpList.size(); ++b)
        {
            const auto& ab = af.slBwpList[b];
            const auto& eb = ef.slBwpList[b];
            std::string bl = fl + "BWP " + std::to_string(b) + " ";
            Check(ab.haveSlBwpGeneric == eb.haveSlBwpGeneric, bl + "haveSlBwpGeneric");
            Check(ab.haveSlBwpPoolConfigCommonNr == eb.haveSlBwpPoolConfigCommonNr,
                  bl + "haveSlBwpPoolConfigCommonNr");
            const auto& ag = ab.slBwpGeneric;
            const auto& eg = eb.slBwpGeneric;
            Check(ag.bwp.numerology == eg.bwp.numerology, bl + "numerology");
            Check(ag.bwp.symbolsPerSlots == eg.bwp.symbolsPerSlots, bl + "symbolsPerSlots");
            Check(ag.bwp.rbPerRbg == eg.bwp.rbPerRbg, bl + "rbPerRbg");
            Check(ag.bwp.bandwidth == eg.bwp.bandwidth, bl + "bandwidth");
            Check(ag.slLengthSymbols.symbols == eg.slLengthSymbols.symbols, bl + "slLengthSymbols");
            Check(ag.slStartSymbol.symbol == eg.slStartSymbol.symbol, bl + "slStartSymbol");
            const auto& apools = ab.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal;
            const auto& epools = eb.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal;
            for (std::size_t p = 0; p < apools.size(); ++p)
            {
                std::string pl = bl + "pool " + std::to_string(p) + " ";
                Check(apools[p].haveSlResourcePoolConfigNr == epools[p].haveSlResourcePoolConfigNr,
                      pl + "haveSlResourcePoolConfigNr");
                Check(apools[p].slResourcePoolId.id == epools[p].slResourcePoolId.id,
                      pl + "slResourcePoolId");
                const auto& ap = apools[p].slResourcePool;
                const auto& ep = epools[p].slResourcePool;
                Check(ap.slPscchConfig.setupRelease == ep.slPscchConfig.setupRelease,
                      pl + "setupRelease");
                Check(ap.slPscchConfig.slTimeResourcePscch.resources ==
                          ep.slPscchConfig.slTimeResourcePscch.resources,
                      pl + "slTimeResourcePscch");
                Check(ap.slPscchConfig.slFreqResourcePscch.resources ==
                          ep.slPscchConfig.slFreqResourcePscch.resources,
                      pl + "slFreqResourcePscch");
                Check(ap.slPsfchConfig.slPsfchPeriod.period ==
                          ep.slPsfchConfig.slPsfchPeriod.period,
                      pl + "slPsfchPeriod");
                Check(ap.slPsfchConfig.slMinTimeGapPsfch.gap ==
                          ep.slPsfchConfig.slMinTimeGapPsfch.gap,
                      pl + "slMinTimeGapPsfch");
                Check(ap.slSubchannelSize.numPrbs == ep.slSubchannelSize.numPrbs,
                      pl + "slSubchannelSize");
                Check(ap.slTimeResource == ep.slTimeResource, pl + "slTimeResource");
                const auto& ar = ap.slUeSelectedConfigRp;
                const auto& er = ep.slUeSelectedConfigRp;
                Check(ar.slSensingWindow.windSize == er.slSensingWindow.windSize,
                      pl + "slSensingWindow");
                Check(ar.slSelectionWindow.windSize == er.slSelectionWindow.windSize,
                      pl + "slSelectionWindow");
                Check(ar.slMultiReserveResource == er.slMultiReserveResource,
                      pl + "slMultiReserveResource");
                Check(ar.slResourceReservePeriodList == er.slResourceReservePeriodList,
                      pl + "slResourceReservePeriodList");
                Check(ar.slMaxNumPerReserve.maxNumPerRes == er.slMaxNumPerReserve.maxNumPerRes,
                      pl + "slMaxNumPerReserve");
                Check(ar.slThresRsrpList == er.slThresRsrpList, pl + "slThresRsrpList");
            }
        }
    }
}

/**
 * @ingroup nr-test
 *
 * The factory builds the same structure as the hand-built blocks it replaces
 */
class NrSlPreconfigurationFactoryGoldenTestCase : public NrSlPreconfigurationFactoryTestBase
{
  public:
    NrSlPreconfigurationFactoryGoldenTestCase()
        : NrSlPreconfigurationFactoryTestBase(
              "Factory output equals the hand-built preconfiguration blocks")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlPreconfigurationFactoryGoldenTestCase::DoRun()
{
    // The block of nr-sl-example.cc with its default values
    {
        auto pool = HandBuiltPool({1, 1, 1, 1, 1, 1, 0, 0, 0, 1, 1, 1},
                                  NrSlRrcSap::SlPsfchPeriod{NrSlRrcSap::SlPsfchPeriod::SL4});
        auto expected = HandBuiltPreconfig(pool, 5.89e9, 400, 2, "DL|DL|DL|F|UL|UL|UL|UL|UL|UL|");

        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("Numerology", UintegerValue(2));
        factory->SetAttribute("TddPattern", StringValue("DL|DL|DL|F|UL|UL|UL|UL|UL|UL|"));
        factory->SetAttribute("TimeResource", StringValue("111111000111"));
        factory->SetAttribute("PsfchPeriod", UintegerValue(4));
        factory->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
        ComparePreconfig(factory->Create(5.89e9, 40e6), expected, "nr-sl-example");
    }

    // The former NrSlHelper defaults for a single sidelink carrier
    {
        auto pool = HandBuiltPool({1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
                                  NrSlRrcSap::SlPsfchPeriod{NrSlRrcSap::SlPsfchPeriod::SL0});
        auto expected = HandBuiltPreconfig(pool, 793e6, 100, 0, "UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|");

        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("ResourceReservePeriodList", StringValue("0,20,50,100"));
        ComparePreconfig(factory->Create(793e6, 10e6), expected, "former NrSlHelper defaults");
    }
}

/**
 * @ingroup nr-test
 *
 * Each attribute is written to its field, and the carrier is taken from a
 * bandwidth part
 */
class NrSlPreconfigurationFactoryFieldsTestCase : public NrSlPreconfigurationFactoryTestBase
{
  public:
    NrSlPreconfigurationFactoryFieldsTestCase()
        : NrSlPreconfigurationFactoryTestBase(
              "Each factory attribute is written to its preconfiguration field")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlPreconfigurationFactoryFieldsTestCase::DoRun()
{
    auto factory = CreateObject<NrSlPreconfigurationFactory>();
    factory->SetAttribute("Numerology", UintegerValue(1));
    factory->SetAttribute("LengthSymbols", UintegerValue(12));
    factory->SetAttribute("StartSymbol", UintegerValue(2));
    factory->SetAttribute("TddPattern", StringValue("DL|F|UL|UL|"));
    factory->SetAttribute("TimeResource", StringValue("1011"));
    factory->SetAttribute("SubchannelSize", UintegerValue(25));
    factory->SetAttribute("PscchSymbols", UintegerValue(2));
    factory->SetAttribute("PscchRbs", UintegerValue(15));
    factory->SetAttribute("SensingWindow", TimeValue(MilliSeconds(1100)));
    factory->SetAttribute("SelectionWindow", UintegerValue(20));
    factory->SetAttribute("ResourceReservePeriodList", StringValue("10,150,1000"));
    factory->SetAttribute("MaxNumPerReserve", UintegerValue(2));
    factory->SetAttribute("PsfchPeriod", UintegerValue(2));
    factory->SetAttribute("MinTimeGapPsfch", UintegerValue(2));
    factory->SetAttribute("ThresRsrp", IntegerValue(-100));
    factory->SetAttribute("ProbResourceKeep", DoubleValue(0.4));
    factory->SetAttribute("MaxTxTransNumPssch", UintegerValue(3));

    auto preconfig = factory->Create(2.6e9, 20e6);
    const auto& carrier = preconfig.slPreconfigFreqInfoList[0];
    const auto& bwp = carrier.slBwpList[0];
    const auto& pool = Pool0(preconfig);

    NS_TEST_EXPECT_MSG_EQ(carrier.slCenterFrequency, 2.6e9, "slCenterFrequency");
    NS_TEST_EXPECT_MSG_EQ(bwp.haveSlBwpGeneric, true, "haveSlBwpGeneric");
    NS_TEST_EXPECT_MSG_EQ(bwp.haveSlBwpPoolConfigCommonNr, true, "haveSlBwpPoolConfigCommonNr");
    NS_TEST_EXPECT_MSG_EQ(bwp.slBwpGeneric.bwp.numerology, 1, "numerology");
    NS_TEST_EXPECT_MSG_EQ(bwp.slBwpGeneric.bwp.bandwidth, 200, "bandwidth in 100 kHz");
    NS_TEST_EXPECT_MSG_EQ(bwp.slBwpGeneric.bwp.symbolsPerSlots, 14, "symbolsPerSlots");
    NS_TEST_EXPECT_MSG_EQ(bwp.slBwpGeneric.bwp.rbPerRbg, 1, "rbPerRbg");
    NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlLengthSymbolsValue(bwp.slBwpGeneric.slLengthSymbols),
                          12,
                          "sl-LengthSymbols");
    NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlStartSymbolValue(bwp.slBwpGeneric.slStartSymbol),
                          2,
                          "sl-StartSymbol");
    NS_TEST_EXPECT_MSG_EQ(preconfig.slPreconfigGeneral.slTddConfig.tddPattern,
                          "DL|F|UL|UL|",
                          "tddPattern");

    const auto& poolConfig = bwp.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[0];
    NS_TEST_EXPECT_MSG_EQ(poolConfig.haveSlResourcePoolConfigNr, true, "pool 0 set");
    NS_TEST_EXPECT_MSG_EQ(poolConfig.slResourcePoolId.id, 0, "pool id");
    for (std::size_t p = 1; p < bwp.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal.size(); ++p)
    {
        NS_TEST_EXPECT_MSG_EQ(
            bwp.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[p].haveSlResourcePoolConfigNr,
            false,
            "only pool 0 is set");
    }
    for (std::size_t b = 1; b < carrier.slBwpList.size(); ++b)
    {
        NS_TEST_EXPECT_MSG_EQ(carrier.slBwpList[b].haveSlBwpGeneric, false, "only BWP 0 is set");
    }

    std::vector<std::bitset<1>> bitmap = {1, 0, 1, 1};
    NS_TEST_EXPECT_MSG_EQ((pool.slTimeResource == bitmap), true, "sl-TimeResource");
    NS_TEST_EXPECT_MSG_EQ(pool.slPscchConfig.setupRelease,
                          NrSlRrcSap::SlPscchConfig::SETUP,
                          "PSCCH setup");
    NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetNrSlSubChSizeValue(pool.slSubchannelSize),
                          25,
                          "sl-SubchannelSize");
    NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlTResoPscchValue(pool.slPscchConfig.slTimeResourcePscch),
                          2,
                          "sl-TimeResourcePSCCH");
    NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlFResoPscchValue(pool.slPscchConfig.slFreqResourcePscch),
                          15,
                          "sl-FreqResourcePSCCH");
    const auto& selected = pool.slUeSelectedConfigRp;
    NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlSensWindowValue(selected.slSensingWindow),
                          1100,
                          "sl-SensingWindow");
    NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlSelWindowValue(selected.slSelectionWindow),
                          20,
                          "sl-SelectionWindow");
    std::list<uint16_t> periods;
    for (const auto& period : selected.slResourceReservePeriodList)
    {
        periods.push_back(NrSlRrcSap::GetSlResoResvPrdValue(period));
    }
    NS_TEST_EXPECT_MSG_EQ((periods == std::list<uint16_t>{10, 150, 1000}),
                          true,
                          "sl-ResourceReservePeriodList");
    NS_TEST_EXPECT_MSG_EQ(+NrSlRrcSap::GetSlMaxNumPerReserveValue(selected.slMaxNumPerReserve),
                          2,
                          "sl-MaxNumPerReserve");
    NS_TEST_EXPECT_MSG_EQ(+NrSlRrcSap::GetSlPsfchPeriodValue(pool.slPsfchConfig.slPsfchPeriod),
                          2,
                          "sl-PSFCH-Period");
    NS_TEST_EXPECT_MSG_EQ(
        +NrSlRrcSap::GetSlMinTimeGapPsfchValue(pool.slPsfchConfig.slMinTimeGapPsfch),
        2,
        "sl-MinTimeGapPSFCH");
    for (const auto& threshold : selected.slThresRsrpList)
    {
        NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlThresRsrpValue(threshold),
                              -100,
                              "sl-Thres-RSRP-List");
    }
    NS_TEST_EXPECT_MSG_EQ(preconfig.slUeSelectedPreConfig.slProbResourceKeep,
                          0.4,
                          "sl-ProbResourceKeep");
    NS_TEST_EXPECT_MSG_EQ(
        +preconfig.slUeSelectedPreConfig.slPsschTxConfigList.slPsschTxParameters[0]
             .slMaxTxTransNumPssch,
        3,
        "sl-MaxTxTransNumPSSCH");

    // The carrier taken from a bandwidth part, with and without m_channelBandwidth
    BandwidthPartInfo bwpInfo;
    bwpInfo.m_centralFrequency = 5.89e9;
    bwpInfo.m_lowerFrequency = 5.89e9 - 20e6;
    bwpInfo.m_higherFrequency = 5.89e9 + 20e6;
    auto fromEdges = factory->Create(bwpInfo);
    NS_TEST_EXPECT_MSG_EQ(fromEdges.slPreconfigFreqInfoList[0].slCenterFrequency,
                          5.89e9,
                          "slCenterFrequency from BandwidthPartInfo");
    NS_TEST_EXPECT_MSG_EQ(
        fromEdges.slPreconfigFreqInfoList[0].slBwpList[0].slBwpGeneric.bwp.bandwidth,
        400,
        "bandwidth from the BandwidthPartInfo band edges");
    bwpInfo.m_channelBandwidth = 30e6;
    auto fromChannelBandwidth = factory->Create(bwpInfo);
    NS_TEST_EXPECT_MSG_EQ(
        fromChannelBandwidth.slPreconfigFreqInfoList[0].slBwpList[0].slBwpGeneric.bwp.bandwidth,
        300,
        "bandwidth from BandwidthPartInfo::m_channelBandwidth");

    // CreatePool() gives the pool that Create() places in pool 0
    auto pool2 = factory->CreatePool();
    NS_TEST_EXPECT_MSG_EQ((pool2.slTimeResource == pool.slTimeResource), true, "CreatePool bitmap");
    NS_TEST_EXPECT_MSG_EQ(pool2.slSubchannelSize.numPrbs,
                          pool.slSubchannelSize.numPrbs,
                          "CreatePool subchannel size");

    // SetThresRsrpList() and the ThresRsrp attribute override each other
    std::vector<int> thresholds(64);
    for (std::size_t i = 0; i < thresholds.size(); ++i)
    {
        thresholds[i] = -128 + 2 * static_cast<int>(i);
    }
    factory->SetThresRsrpList(thresholds);
    auto listPool = factory->CreatePool();
    for (std::size_t i = 0; i < thresholds.size(); ++i)
    {
        NS_TEST_EXPECT_MSG_EQ(
            NrSlRrcSap::GetSlThresRsrpValue(listPool.slUeSelectedConfigRp.slThresRsrpList[i]),
            thresholds[i],
            "SetThresRsrpList entry " << i);
    }
    factory->SetAttribute("ThresRsrp", IntegerValue(-50));
    auto uniformPool = factory->CreatePool();
    for (const auto& threshold : uniformPool.slUeSelectedConfigRp.slThresRsrpList)
    {
        NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlThresRsrpValue(threshold),
                              -50,
                              "ThresRsrp after SetThresRsrpList");
    }
}

/**
 * @ingroup nr-test
 *
 * Every legal value of an encoded attribute decodes to the value that was set
 */
class NrSlPreconfigurationFactoryRoundTripTestCase : public TestCase
{
  public:
    NrSlPreconfigurationFactoryRoundTripTestCase()
        : TestCase("Every legal value of an encoded factory attribute round trips")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlPreconfigurationFactoryRoundTripTestCase::DoRun()
{
    const double frequency = 5.89e9;
    const double bandwidth = 40e6;

    for (uint16_t numerology : {0, 1, 2, 3})
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("Numerology", UintegerValue(numerology));
        auto preconfig = factory->Create(frequency, bandwidth);
        NS_TEST_EXPECT_MSG_EQ(
            preconfig.slPreconfigFreqInfoList[0].slBwpList[0].slBwpGeneric.bwp.numerology,
            numerology,
            "Numerology");
    }
    for (uint16_t length = 7; length <= 14; ++length)
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("LengthSymbols", UintegerValue(length));
        auto preconfig = factory->Create(frequency, bandwidth);
        NS_TEST_EXPECT_MSG_EQ(
            NrSlRrcSap::GetSlLengthSymbolsValue(
                preconfig.slPreconfigFreqInfoList[0].slBwpList[0].slBwpGeneric.slLengthSymbols),
            length,
            "LengthSymbols");
    }
    for (uint16_t start = 0; start <= 7; ++start)
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("LengthSymbols", UintegerValue(7));
        factory->SetAttribute("StartSymbol", UintegerValue(start));
        auto preconfig = factory->Create(frequency, bandwidth);
        NS_TEST_EXPECT_MSG_EQ(
            NrSlRrcSap::GetSlStartSymbolValue(
                preconfig.slPreconfigFreqInfoList[0].slBwpList[0].slBwpGeneric.slStartSymbol),
            start,
            "StartSymbol");
    }
    for (uint16_t size : {10, 15, 20, 25, 50, 75, 100})
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("SubchannelSize", UintegerValue(size));
        NS_TEST_EXPECT_MSG_EQ(
            NrSlRrcSap::GetNrSlSubChSizeValue(factory->CreatePool().slSubchannelSize),
            size,
            "SubchannelSize");
    }
    for (uint16_t symbols : {1, 2, 3})
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("PscchSymbols", UintegerValue(symbols));
        NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlTResoPscchValue(
                                  factory->CreatePool().slPscchConfig.slTimeResourcePscch),
                              symbols,
                              "PscchSymbols");
    }
    for (uint16_t rbs : {10, 12, 15, 20, 25})
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("SubchannelSize", UintegerValue(25));
        factory->SetAttribute("PscchRbs", UintegerValue(rbs));
        NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlFResoPscchValue(
                                  factory->CreatePool().slPscchConfig.slFreqResourcePscch),
                              rbs,
                              "PscchRbs");
    }
    for (uint16_t window : {100, 1100})
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("SensingWindow", TimeValue(MilliSeconds(window)));
        NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlSensWindowValue(
                                  factory->CreatePool().slUeSelectedConfigRp.slSensingWindow),
                              window,
                              "SensingWindow");
    }
    for (uint16_t window : {1, 5, 10, 20})
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("SelectionWindow", UintegerValue(window));
        NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlSelWindowValue(
                                  factory->CreatePool().slUeSelectedConfigRp.slSelectionWindow),
                              window,
                              "SelectionWindow");
    }
    {
        std::list<uint16_t> allPeriods{0,   10,  20,  30,  40,  50,  60,  70,  80,  90,
                                       100, 150, 200, 250, 300, 350, 400, 450, 500, 550,
                                       600, 650, 700, 750, 800, 850, 900, 950, 1000};
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("ResourceReservePeriodList",
                              AttributeContainerValue<UintegerValue>(allPeriods));
        std::list<uint16_t> decoded;
        for (const auto& period :
             factory->CreatePool().slUeSelectedConfigRp.slResourceReservePeriodList)
        {
            decoded.push_back(NrSlRrcSap::GetSlResoResvPrdValue(period));
        }
        NS_TEST_EXPECT_MSG_EQ((decoded == allPeriods), true, "ResourceReservePeriodList");
    }
    for (uint16_t maxNum : {2, 3})
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("MaxNumPerReserve", UintegerValue(maxNum));
        NS_TEST_EXPECT_MSG_EQ(+NrSlRrcSap::GetSlMaxNumPerReserveValue(
                                  factory->CreatePool().slUeSelectedConfigRp.slMaxNumPerReserve),
                              maxNum,
                              "MaxNumPerReserve");
    }
    for (uint16_t period : {0, 1, 2, 4})
    {
        for (uint16_t gap : {2, 3})
        {
            auto factory = CreateObject<NrSlPreconfigurationFactory>();
            factory->SetAttribute("PsfchPeriod", UintegerValue(period));
            factory->SetAttribute("MinTimeGapPsfch", UintegerValue(gap));
            auto pool = factory->CreatePool();
            NS_TEST_EXPECT_MSG_EQ(
                +NrSlRrcSap::GetSlPsfchPeriodValue(pool.slPsfchConfig.slPsfchPeriod),
                period,
                "PsfchPeriod");
            NS_TEST_EXPECT_MSG_EQ(
                +NrSlRrcSap::GetSlMinTimeGapPsfchValue(pool.slPsfchConfig.slMinTimeGapPsfch),
                gap,
                "MinTimeGapPsfch");
        }
    }
    for (int threshold = -128; threshold <= 0; threshold += 2)
    {
        auto factory = CreateObject<NrSlPreconfigurationFactory>();
        factory->SetAttribute("ThresRsrp", IntegerValue(threshold));
        NS_TEST_EXPECT_MSG_EQ(NrSlRrcSap::GetSlThresRsrpValue(
                                  factory->CreatePool().slUeSelectedConfigRp.slThresRsrpList[0]),
                              threshold,
                              "ThresRsrp");
    }
}

/**
 * @ingroup nr-test
 *
 * Test suite for NrSlPreconfigurationFactory
 */
class NrSlPreconfigurationFactoryTestSuite : public TestSuite
{
  public:
    NrSlPreconfigurationFactoryTestSuite();
};

NrSlPreconfigurationFactoryTestSuite::NrSlPreconfigurationFactoryTestSuite()
    : TestSuite("nr-sl-preconfiguration-factory", Type::UNIT)
{
    AddTestCase(new NrSlPreconfigurationFactoryGoldenTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlPreconfigurationFactoryFieldsTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlPreconfigurationFactoryRoundTripTestCase, TestCase::Duration::QUICK);
}

/// Static variable for test initialization
static NrSlPreconfigurationFactoryTestSuite g_nrSlPreconfigurationFactoryTestSuite;
