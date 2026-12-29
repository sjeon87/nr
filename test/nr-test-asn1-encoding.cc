/*
 * Copyright (c) 2011, 2012 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Lluis Parcerisa <lparcerisa@cttc.cat>
 */

/**
 * @ingroup test
 * @file nr-test-asn1-encoding.cc
 *
 * @brief Test suite (nr-test-asn1-encoding) for the ASN.1 encoding and decoding of the NR RRC
 * messages implemented in nr-rrc-header.h. Each test case populates one RRC message type
 * (connection request, setup, setup complete, reconfiguration and its complete, handover
 * preparation info, the connection reestablishment family, connection reject, or measurement
 * report) with representative values, serializes the corresponding header into a packet,
 * deserializes it into a fresh header instance, and asserts field-by-field equality between the
 * original and the decoded content. Additional round-trip cases sweep the DL/UL bandwidth values
 * and enum leaves carried in SCellToAddMod to verify they survive the encode/decode cycle.
 */

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/log.h"
#include "ns3/nr-epc-x2-header.h"
#include "ns3/nr-rrc-header.h"
#include "ns3/nr-rrc-sap.h"
#include "ns3/packet.h"
#include "ns3/ptr.h"
#include "ns3/string.h"
#include "ns3/test.h"

#include <array>
#include <cstdio>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/wait.h>
#include <unistd.h>
#define NR_ASN1_TEST_HAS_FORK 1
#endif

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrAsn1EncodingTest");

/**
 * @ingroup nr-test
 *
 * @brief Contains ASN encoding test utility functions.
 */
class TestUtils
{
  public:
    /**
     * Function to convert packet contents in hex format
     * @param pkt the packet
     * @returns the text string
     */
    static std::string sprintPacketContentsHex(Ptr<Packet> pkt)
    {
        std::vector<uint8_t> buffer(pkt->GetSize());
        std::ostringstream oss(std::ostringstream::out);
        pkt->CopyData(buffer.data(), buffer.size());
        for (auto b : buffer)
        {
            oss << std::setfill('0') << std::setw(2) << std::hex << +b << " ";
        }
        return std::string(oss.str() + "\n");
    }

    /**
     * Function to convert packet contents in binary format
     * @param pkt the packet
     * @returns the text string
     */
    static std::string sprintPacketContentsBin(Ptr<Packet> pkt)
    {
        std::vector<uint8_t> buffer(pkt->GetSize());
        std::ostringstream oss(std::ostringstream::out);
        pkt->CopyData(buffer.data(), buffer.size());
        for (auto b : buffer)
        {
            oss << (std::bitset<8>(b));
        }
        return std::string(oss.str() + "\n");
    }

    /**
     * Function to log packet contents
     * @param pkt the packet
     */
    static void LogPacketContents(Ptr<Packet> pkt)
    {
        NS_LOG_DEBUG("---- SERIALIZED PACKET CONTENTS (HEX): -------");
        NS_LOG_DEBUG("Hex: " << TestUtils::sprintPacketContentsHex(pkt));
        NS_LOG_DEBUG("Bin: " << TestUtils::sprintPacketContentsBin(pkt));
    }

    /**
     * Function to log packet info
     * @param source T
     * @param s the string
     */
    template <class T>
    static void LogPacketInfo(T source, std::string s)
    {
        NS_LOG_DEBUG("--------- " << s.data() << " INFO: -------");
        std::ostringstream oss(std::ostringstream::out);
        source.Print(oss);
        NS_LOG_DEBUG(oss.str());
    }
};

// --------------------------- CLASS NrRrcHeaderTestCase -----------------------------
/**
 * @ingroup nr-test
 *
 * @brief This class provides common functions to be inherited
 * by the children TestCases
 */
class NrRrcHeaderTestCase : public TestCase
{
  public:
    /**
     * Constructor
     * @param s the reference name
     */
    NrRrcHeaderTestCase(std::string s);
    void DoRun() override = 0;
    /**
     * @brief Create radio resource config dedicated
     * @returns NrRrcSap::RadioResourceConfigDedicated
     */
    NrRrcSap::RadioResourceConfigDedicated CreateRadioResourceConfigDedicated();
    /**
     * @brief Assert equal radio resource config dedicated
     * @param rrcd1 NrRrcSap::RadioResourceConfigDedicated # 1
     * @param rrcd2 NrRrcSap::RadioResourceConfigDedicated # 2
     */
    void AssertEqualRadioResourceConfigDedicated(NrRrcSap::RadioResourceConfigDedicated rrcd1,
                                                 NrRrcSap::RadioResourceConfigDedicated rrcd2);

    /**
     * @brief Build an SCellToAddMod whose RadioResourceConfigCommonSCell carries
     *        the given DL and UL bandwidths (in units of 100 kHz).
     * @param dlBandwidth DL bandwidth (100 kHz units, e.g. 200 == 20 MHz)
     * @param ulBandwidth UL bandwidth (100 kHz units)
     * @param dlArfcn SCell DL carrier ARFCN (selects the FR1/FR2 dl-Bandwidth leaf)
     * @param ulArfcn SCell UL carrier ARFCN (selects the FR1/FR2 ul-Bandwidth leaf)
     * @returns the populated NrRrcSap::SCellToAddMod
     */
    NrRrcSap::SCellToAddMod CreateSCellToAddMod(uint16_t dlBandwidth,
                                                uint16_t ulBandwidth,
                                                uint32_t dlArfcn = 42,
                                                uint32_t ulArfcn = 21);

  protected:
    Ptr<Packet> packet; ///< the packet
};

NrRrcHeaderTestCase::NrRrcHeaderTestCase(std::string s)
    : TestCase(s)
{
}

NrRrcSap::RadioResourceConfigDedicated
NrRrcHeaderTestCase::CreateRadioResourceConfigDedicated()
{
    NrRrcSap::RadioResourceConfigDedicated rrd;

    rrd.drbToReleaseList = std::list<uint8_t>(4, 2);

    NrRrcSap::SrbToAddMod srbToAddMod;
    srbToAddMod.srbIdentity = 2;

    NrRrcSap::LogicalChannelConfig logicalChannelConfig;
    logicalChannelConfig.priority = 9;
    logicalChannelConfig.fiveQi = NrQosFlow::GBR_CONV_VOICE;
    logicalChannelConfig.prioritizedBitRateKbps = 128;
    logicalChannelConfig.bucketSizeDurationMs = 100;
    logicalChannelConfig.logicalChannelGroup = 3;
    srbToAddMod.logicalChannelConfig = logicalChannelConfig;

    rrd.srbToAddModList.insert(rrd.srbToAddModList.begin(), srbToAddMod);

    NrRrcSap::DrbToAddMod drbToAddMod;
    drbToAddMod.qosFlowIdentity = 1;
    drbToAddMod.drbIdentity = 1;
    drbToAddMod.logicalChannelIdentity = 5;
    NrRrcSap::RlcConfig rlcConfig;
    rlcConfig.choice = NrRrcSap::RlcConfig::UM_BI_DIRECTIONAL;
    drbToAddMod.rlcConfig = rlcConfig;

    NrRrcSap::LogicalChannelConfig logicalChannelConfig2;
    logicalChannelConfig2.priority = 7;
    logicalChannelConfig2.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
    logicalChannelConfig2.prioritizedBitRateKbps = 256;
    logicalChannelConfig2.bucketSizeDurationMs = 50;
    logicalChannelConfig2.logicalChannelGroup = 2;
    drbToAddMod.logicalChannelConfig = logicalChannelConfig2;

    rrd.drbToAddModList.insert(rrd.drbToAddModList.begin(), drbToAddMod);

    rrd.havePhysicalConfigDedicated = true;
    NrRrcSap::PhysicalConfigDedicated physicalConfigDedicated;
    physicalConfigDedicated.haveSoundingRsUlConfigDedicated = true;
    physicalConfigDedicated.soundingRsUlConfigDedicated.type =
        NrRrcSap::SoundingRsUlConfigDedicated::SETUP;
    physicalConfigDedicated.soundingRsUlConfigDedicated.srsBandwidth = 2;
    physicalConfigDedicated.soundingRsUlConfigDedicated.srsConfigIndex = 12;

    physicalConfigDedicated.haveAntennaInfoDedicated = true;
    physicalConfigDedicated.antennaInfo.transmissionMode = 2;

    physicalConfigDedicated.havePdschConfigDedicated = true;
    physicalConfigDedicated.pdschConfigDedicated.pa = NrRrcSap::PdschConfigDedicated::dB0;

    rrd.physicalConfigDedicated = physicalConfigDedicated;

    NrRrcSap::BwpConfig bwpConfig;
    bwpConfig.arfcn = 2079165;
    bwpConfig.config.numerology = 1;
    bwpConfig.config.ulNumerology = 0;
    bwpConfig.config.ulCarrierFreq = 2082915;
    bwpConfig.config.symbolsPerSlot = 14;
    bwpConfig.config.dlCtrlSymsNum = 1;
    bwpConfig.config.ulCtrlSymsNum = 1;
    bwpConfig.config.tddPattern = "DL|DL|DL|DL|DL|DL|DL|DL|DL|DL|";
    bwpConfig.config.rbgSize = 2;
    rrd.bwpConfigList.push_back(bwpConfig);

    NrRrcSap::QosFlowToBwp qosFlowToBwp;
    qosFlowToBwp.fiveQi = 2;
    qosFlowToBwp.bwpArfcn = 2082915;
    rrd.qosFlowToBwpList.push_back(qosFlowToBwp);

    return rrd;
}

void
NrRrcHeaderTestCase::AssertEqualRadioResourceConfigDedicated(
    NrRrcSap::RadioResourceConfigDedicated rrcd1,
    NrRrcSap::RadioResourceConfigDedicated rrcd2)
{
    NS_TEST_ASSERT_MSG_EQ(rrcd1.srbToAddModList.size(),
                          rrcd2.srbToAddModList.size(),
                          "SrbToAddModList different sizes");

    std::list<NrRrcSap::SrbToAddMod> srcSrbToAddModList = rrcd1.srbToAddModList;
    auto it1 = srcSrbToAddModList.begin();
    std::list<NrRrcSap::SrbToAddMod> dstSrbToAddModList = rrcd2.srbToAddModList;
    auto it2 = dstSrbToAddModList.begin();

    for (; it1 != srcSrbToAddModList.end(); it1++, it2++)
    {
        NS_TEST_ASSERT_MSG_EQ(it1->srbIdentity, it2->srbIdentity, "srbIdentity");
        NS_TEST_ASSERT_MSG_EQ(it1->logicalChannelConfig.priority,
                              it2->logicalChannelConfig.priority,
                              "logicalChannelConfig.priority");
        NS_TEST_ASSERT_MSG_EQ(it1->logicalChannelConfig.prioritizedBitRateKbps,
                              it2->logicalChannelConfig.prioritizedBitRateKbps,
                              "logicalChannelConfig.prioritizedBitRateKbps");
        NS_TEST_ASSERT_MSG_EQ(it1->logicalChannelConfig.bucketSizeDurationMs,
                              it2->logicalChannelConfig.bucketSizeDurationMs,
                              "logicalChannelConfig.bucketSizeDurationMs");
        NS_TEST_ASSERT_MSG_EQ(it1->logicalChannelConfig.logicalChannelGroup,
                              it2->logicalChannelConfig.logicalChannelGroup,
                              "logicalChannelConfig.logicalChannelGroup");
    }

    NS_TEST_ASSERT_MSG_EQ(rrcd1.drbToAddModList.size(),
                          rrcd2.drbToAddModList.size(),
                          "DrbToAddModList different sizes");

    std::list<NrRrcSap::DrbToAddMod> srcDrbToAddModList = rrcd1.drbToAddModList;
    auto it3 = srcDrbToAddModList.begin();
    std::list<NrRrcSap::DrbToAddMod> dstDrbToAddModList = rrcd2.drbToAddModList;
    auto it4 = dstDrbToAddModList.begin();

    for (; it3 != srcDrbToAddModList.end(); it3++, it4++)
    {
        NS_TEST_ASSERT_MSG_EQ(it3->qosFlowIdentity, it4->qosFlowIdentity, "qosFlowIdentity");
        NS_TEST_ASSERT_MSG_EQ(it3->drbIdentity, it4->drbIdentity, "drbIdentity");
        NS_TEST_ASSERT_MSG_EQ(it3->rlcConfig.choice, it4->rlcConfig.choice, "rlcConfig.choice");
        NS_TEST_ASSERT_MSG_EQ(it3->logicalChannelIdentity,
                              it4->logicalChannelIdentity,
                              "logicalChannelIdentity");
        NS_TEST_ASSERT_MSG_EQ(it3->qosFlowIdentity, it4->qosFlowIdentity, "qosFlowIdentity");

        NS_TEST_ASSERT_MSG_EQ(it3->logicalChannelConfig.priority,
                              it4->logicalChannelConfig.priority,
                              "logicalChannelConfig.priority");
        NS_TEST_ASSERT_MSG_EQ(it3->logicalChannelConfig.prioritizedBitRateKbps,
                              it4->logicalChannelConfig.prioritizedBitRateKbps,
                              "logicalChannelConfig.prioritizedBitRateKbps");
        NS_TEST_ASSERT_MSG_EQ(it3->logicalChannelConfig.bucketSizeDurationMs,
                              it4->logicalChannelConfig.bucketSizeDurationMs,
                              "logicalChannelConfig.bucketSizeDurationMs");
        NS_TEST_ASSERT_MSG_EQ(it3->logicalChannelConfig.logicalChannelGroup,
                              it4->logicalChannelConfig.logicalChannelGroup,
                              "logicalChannelConfig.logicalChannelGroup");
    }

    NS_TEST_ASSERT_MSG_EQ(rrcd1.drbToReleaseList.size(),
                          rrcd2.drbToReleaseList.size(),
                          "DrbToReleaseList different sizes");

    std::list<uint8_t> srcDrbToReleaseList = rrcd1.drbToReleaseList;
    std::list<uint8_t> dstDrbToReleaseList = rrcd2.drbToReleaseList;
    auto it5 = srcDrbToReleaseList.begin();
    auto it6 = dstDrbToReleaseList.begin();

    for (; it5 != srcDrbToReleaseList.end(); it5++, it6++)
    {
        NS_TEST_ASSERT_MSG_EQ(*it5, *it6, "element != in DrbToReleaseList");
    }

    NS_TEST_ASSERT_MSG_EQ(rrcd1.havePhysicalConfigDedicated,
                          rrcd2.havePhysicalConfigDedicated,
                          "HavePhysicalConfigDedicated");

    if (rrcd1.havePhysicalConfigDedicated)
    {
        NS_TEST_ASSERT_MSG_EQ(rrcd1.physicalConfigDedicated.haveSoundingRsUlConfigDedicated,
                              rrcd2.physicalConfigDedicated.haveSoundingRsUlConfigDedicated,
                              "haveSoundingRsUlConfigDedicated");

        NS_TEST_ASSERT_MSG_EQ(rrcd1.physicalConfigDedicated.soundingRsUlConfigDedicated.type,
                              rrcd2.physicalConfigDedicated.soundingRsUlConfigDedicated.type,
                              "soundingRsUlConfigDedicated.type");
        NS_TEST_ASSERT_MSG_EQ(
            rrcd1.physicalConfigDedicated.soundingRsUlConfigDedicated.srsBandwidth,
            rrcd2.physicalConfigDedicated.soundingRsUlConfigDedicated.srsBandwidth,
            "soundingRsUlConfigDedicated.srsBandwidth");

        NS_TEST_ASSERT_MSG_EQ(
            rrcd1.physicalConfigDedicated.soundingRsUlConfigDedicated.srsConfigIndex,
            rrcd2.physicalConfigDedicated.soundingRsUlConfigDedicated.srsConfigIndex,
            "soundingRsUlConfigDedicated.srsConfigIndex");

        NS_TEST_ASSERT_MSG_EQ(rrcd1.physicalConfigDedicated.haveAntennaInfoDedicated,
                              rrcd2.physicalConfigDedicated.haveAntennaInfoDedicated,
                              "haveAntennaInfoDedicated");

        if (rrcd1.physicalConfigDedicated.haveAntennaInfoDedicated)
        {
            NS_TEST_ASSERT_MSG_EQ(rrcd1.physicalConfigDedicated.antennaInfo.transmissionMode,
                                  rrcd2.physicalConfigDedicated.antennaInfo.transmissionMode,
                                  "antennaInfo.transmissionMode");
        }

        NS_TEST_ASSERT_MSG_EQ(rrcd1.physicalConfigDedicated.havePdschConfigDedicated,
                              rrcd2.physicalConfigDedicated.havePdschConfigDedicated,
                              "havePdschConfigDedicated");

        if (rrcd1.physicalConfigDedicated.havePdschConfigDedicated)
        {
            NS_TEST_ASSERT_MSG_EQ(rrcd1.physicalConfigDedicated.pdschConfigDedicated.pa,
                                  rrcd2.physicalConfigDedicated.pdschConfigDedicated.pa,
                                  "pdschConfigDedicated.pa");
        }
    }

    NS_TEST_ASSERT_MSG_EQ(rrcd1.bwpConfigList.size(),
                          rrcd2.bwpConfigList.size(),
                          "BwpConfigList different sizes");

    auto bwpIt1 = rrcd1.bwpConfigList.begin();
    auto bwpIt2 = rrcd2.bwpConfigList.begin();
    for (; bwpIt1 != rrcd1.bwpConfigList.end(); bwpIt1++, bwpIt2++)
    {
        NS_TEST_ASSERT_MSG_EQ(bwpIt1->arfcn, bwpIt2->arfcn, "bwpConfig.arfcn");
        NS_TEST_ASSERT_MSG_EQ(+bwpIt1->config.numerology,
                              +bwpIt2->config.numerology,
                              "bwpConfig.config.numerology");
        NS_TEST_ASSERT_MSG_EQ(+bwpIt1->config.ulNumerology,
                              +bwpIt2->config.ulNumerology,
                              "bwpConfig.config.ulNumerology");
        NS_TEST_ASSERT_MSG_EQ(bwpIt1->config.ulCarrierFreq,
                              bwpIt2->config.ulCarrierFreq,
                              "bwpConfig.config.ulCarrierFreq");
        NS_TEST_ASSERT_MSG_EQ(+bwpIt1->config.symbolsPerSlot,
                              +bwpIt2->config.symbolsPerSlot,
                              "bwpConfig.config.symbolsPerSlot");
        NS_TEST_ASSERT_MSG_EQ(+bwpIt1->config.dlCtrlSymsNum,
                              +bwpIt2->config.dlCtrlSymsNum,
                              "bwpConfig.config.dlCtrlSymsNum");
        NS_TEST_ASSERT_MSG_EQ(+bwpIt1->config.ulCtrlSymsNum,
                              +bwpIt2->config.ulCtrlSymsNum,
                              "bwpConfig.config.ulCtrlSymsNum");
        NS_TEST_ASSERT_MSG_EQ(bwpIt1->config.tddPattern,
                              bwpIt2->config.tddPattern,
                              "bwpConfig.config.tddPattern");
        NS_TEST_ASSERT_MSG_EQ(+bwpIt1->config.rbgSize,
                              +bwpIt2->config.rbgSize,
                              "bwpConfig.config.rbgSize");
    }

    NS_TEST_ASSERT_MSG_EQ(rrcd1.qosFlowToBwpList.size(),
                          rrcd2.qosFlowToBwpList.size(),
                          "QosFlowToBwpList different sizes");

    auto qosIt1 = rrcd1.qosFlowToBwpList.begin();
    auto qosIt2 = rrcd2.qosFlowToBwpList.begin();
    for (; qosIt1 != rrcd1.qosFlowToBwpList.end(); qosIt1++, qosIt2++)
    {
        NS_TEST_ASSERT_MSG_EQ(+qosIt1->fiveQi, +qosIt2->fiveQi, "qosFlowToBwp.fiveQi");
        NS_TEST_ASSERT_MSG_EQ(qosIt1->bwpArfcn, qosIt2->bwpArfcn, "qosFlowToBwp.bwpArfcn");
    }
}

NrRrcSap::SCellToAddMod
NrRrcHeaderTestCase::CreateSCellToAddMod(uint16_t dlBandwidth,
                                         uint16_t ulBandwidth,
                                         uint32_t dlArfcn,
                                         uint32_t ulArfcn)
{
    NrRrcSap::SCellToAddMod sctam;
    sctam.sCellIndex = 1; // serialized as INTEGER (1..7)
    sctam.cellIdentification.physCellId = 7;
    sctam.cellIdentification.dlCarrierFreq = dlArfcn;

    // RadioResourceConfigCommonSCell: enable both the non-UL and UL
    // configurations so that the DL and UL bandwidth fields are actually
    // serialized and round-tripped.
    sctam.radioResourceConfigCommonSCell.haveNonUlConfiguration = true;
    sctam.radioResourceConfigCommonSCell.nonUlConfiguration.dlBandwidth = dlBandwidth;
    sctam.radioResourceConfigCommonSCell.nonUlConfiguration.antennaInfoCommon.antennaPortsCount = 1;
    sctam.radioResourceConfigCommonSCell.nonUlConfiguration.pdschConfigCommon.referenceSignalPower =
        -10;
    sctam.radioResourceConfigCommonSCell.nonUlConfiguration.pdschConfigCommon.pb = 0;

    sctam.radioResourceConfigCommonSCell.haveUlConfiguration = true;
    sctam.radioResourceConfigCommonSCell.ulConfiguration.ulFreqInfo.ulCarrierFreq = ulArfcn;
    sctam.radioResourceConfigCommonSCell.ulConfiguration.ulFreqInfo.ulBandwidth = ulBandwidth;
    sctam.radioResourceConfigCommonSCell.ulConfiguration.ulPowerControlCommonSCell.alpha = 0;
    sctam.radioResourceConfigCommonSCell.ulConfiguration.prachConfigSCell.index = 0;

    sctam.haveRadioResourceConfigDedicatedSCell = false;
    return sctam;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Request Test Case
 */
class NrRrcConnectionRequestTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionRequestTestCase();
    void DoRun() override;
};

NrRrcConnectionRequestTestCase::NrRrcConnectionRequestTestCase()
    : NrRrcHeaderTestCase("Testing RrcConnectionRequest")
{
}

void
NrRrcConnectionRequestTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionRequestTestCase ===========");

    NrRrcSap::RrcConnectionRequest msg;
    msg.ueIdentity = 0x83fecafecaULL;

    NrRrcConnectionRequestHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionRequestHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // Remove header
    NrRrcConnectionRequestHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionRequestHeader>(destination, "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetMmec(), destination.GetMmec(), "Different m_mmec!");
    NS_TEST_ASSERT_MSG_EQ(source.GetMtmsi(), destination.GetMtmsi(), "Different m_mTmsi!");

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Setup Test Case
 */
class NrRrcConnectionSetupTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionSetupTestCase();
    void DoRun() override;
};

NrRrcConnectionSetupTestCase::NrRrcConnectionSetupTestCase()
    : NrRrcHeaderTestCase("Testing NrRrcConnectionSetupTestCase")
{
}

void
NrRrcConnectionSetupTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionSetupTestCase ===========");

    NrRrcSap::RrcConnectionSetup msg;
    msg.rrcTransactionIdentifier = 3;
    msg.radioResourceConfigDedicated = CreateRadioResourceConfigDedicated();

    NrRrcConnectionSetupHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionSetupHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrRrcConnectionSetupHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionSetupHeader>(destination, "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetRrcTransactionIdentifier(),
                          destination.GetRrcTransactionIdentifier(),
                          "RrcTransactionIdentifier");

    AssertEqualRadioResourceConfigDedicated(source.GetRadioResourceConfigDedicated(),
                                            destination.GetRadioResourceConfigDedicated());

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Setup Complete Test Case
 */
class NrRrcConnectionSetupCompleteTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionSetupCompleteTestCase();
    void DoRun() override;
};

NrRrcConnectionSetupCompleteTestCase::NrRrcConnectionSetupCompleteTestCase()
    : NrRrcHeaderTestCase("Testing NrRrcConnectionSetupCompleteTestCase")
{
}

void
NrRrcConnectionSetupCompleteTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionSetupCompleteTestCase ===========");

    NrRrcSap::RrcConnectionSetupCompleted msg;
    msg.rrcTransactionIdentifier = 3;

    NrRrcConnectionSetupCompleteHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionSetupCompleteHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // Remove header
    NrRrcConnectionSetupCompleteHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionSetupCompleteHeader>(destination, "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetRrcTransactionIdentifier(),
                          destination.GetRrcTransactionIdentifier(),
                          "RrcTransactionIdentifier");

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Reconfiguration Complete Test Case
 */
class NrRrcConnectionReconfigurationCompleteTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionReconfigurationCompleteTestCase();
    void DoRun() override;
};

NrRrcConnectionReconfigurationCompleteTestCase::NrRrcConnectionReconfigurationCompleteTestCase()
    : NrRrcHeaderTestCase("Testing NrRrcConnectionReconfigurationCompleteTestCase")
{
}

void
NrRrcConnectionReconfigurationCompleteTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionReconfigurationCompleteTestCase ===========");

    NrRrcSap::RrcConnectionReconfigurationCompleted msg;
    msg.rrcTransactionIdentifier = 2;

    NrRrcConnectionReconfigurationCompleteHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionReconfigurationCompleteHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrRrcConnectionReconfigurationCompleteHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionReconfigurationCompleteHeader>(destination,
                                                                           "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetRrcTransactionIdentifier(),
                          destination.GetRrcTransactionIdentifier(),
                          "RrcTransactionIdentifier");

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Reconfiguration Test Case
 */
class NrRrcConnectionReconfigurationTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionReconfigurationTestCase();
    void DoRun() override;
};

NrRrcConnectionReconfigurationTestCase::NrRrcConnectionReconfigurationTestCase()
    : NrRrcHeaderTestCase("Testing NrRrcConnectionReconfigurationTestCase")
{
}

void
NrRrcConnectionReconfigurationTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionReconfigurationTestCase ===========");

    NrRrcSap::RrcConnectionReconfiguration msg{};
    msg.rrcTransactionIdentifier = 2;

    msg.haveMeasConfig = true;

    msg.measConfig.haveQuantityConfig = true;
    msg.measConfig.quantityConfig.filterCoefficientRSRP = 8;
    msg.measConfig.quantityConfig.filterCoefficientRSRQ = 7;

    msg.measConfig.haveMeasGapConfig = true;
    msg.measConfig.measGapConfig.type = NrRrcSap::MeasGapConfig::SETUP;
    msg.measConfig.measGapConfig.gapOffsetChoice = NrRrcSap::MeasGapConfig::GP0;
    msg.measConfig.measGapConfig.gapOffsetValue = 21;

    msg.measConfig.haveSmeasure = true;
    msg.measConfig.sMeasure = 57;

    msg.measConfig.haveSpeedStatePars = true;
    msg.measConfig.speedStatePars.type = NrRrcSap::SpeedStatePars::SETUP;
    msg.measConfig.speedStatePars.mobilityStateParameters.tEvaluation = 240;
    msg.measConfig.speedStatePars.mobilityStateParameters.tHystNormal = 60;
    msg.measConfig.speedStatePars.mobilityStateParameters.nCellChangeMedium = 5;
    msg.measConfig.speedStatePars.mobilityStateParameters.nCellChangeHigh = 13;
    msg.measConfig.speedStatePars.timeToTriggerSf.sfMedium = 25;
    msg.measConfig.speedStatePars.timeToTriggerSf.sfHigh = 75;

    msg.measConfig.measObjectToRemoveList.push_back(23);
    msg.measConfig.measObjectToRemoveList.push_back(13);

    msg.measConfig.reportConfigToRemoveList.push_back(7);
    msg.measConfig.reportConfigToRemoveList.push_back(16);

    msg.measConfig.measIdToRemoveList.push_back(4);
    msg.measConfig.measIdToRemoveList.push_back(18);

    // Set measObjectToAddModList
    NrRrcSap::MeasObjectToAddMod measObjectToAddMod;
    measObjectToAddMod.measObjectId = 3;
    measObjectToAddMod.measObjectEutra.carrierFreq = 21;
    // allowedMeasBandwidth, like every other bandwidth field, is expressed in
    // units of 100 kHz (set from NrComponentCarrier::GetDlBandwidth() in the
    // production code), so 150 == 15 MHz.
    measObjectToAddMod.measObjectEutra.allowedMeasBandwidth = 150;
    measObjectToAddMod.measObjectEutra.presenceAntennaPort1 = true;
    measObjectToAddMod.measObjectEutra.neighCellConfig = 3;
    measObjectToAddMod.measObjectEutra.offsetFreq = -12;
    measObjectToAddMod.measObjectEutra.cellsToRemoveList.push_back(5);
    measObjectToAddMod.measObjectEutra.cellsToRemoveList.push_back(2);
    measObjectToAddMod.measObjectEutra.blackCellsToRemoveList.push_back(1);
    measObjectToAddMod.measObjectEutra.haveCellForWhichToReportCGI = true;
    measObjectToAddMod.measObjectEutra.cellForWhichToReportCGI = 250;
    NrRrcSap::CellsToAddMod cellsToAddMod;
    cellsToAddMod.cellIndex = 20;
    cellsToAddMod.physCellId = 14;
    cellsToAddMod.cellIndividualOffset = 22;
    measObjectToAddMod.measObjectEutra.cellsToAddModList.push_back(cellsToAddMod);
    NrRrcSap::BlackCellsToAddMod blackCellsToAddMod;
    blackCellsToAddMod.cellIndex = 18;
    blackCellsToAddMod.physCellIdRange.start = 128;
    blackCellsToAddMod.physCellIdRange.haveRange = true;
    blackCellsToAddMod.physCellIdRange.range = 128;
    measObjectToAddMod.measObjectEutra.blackCellsToAddModList.push_back(blackCellsToAddMod);
    msg.measConfig.measObjectToAddModList.push_back(measObjectToAddMod);

    // Set reportConfigToAddModList
    NrRrcSap::ReportConfigToAddMod reportConfigToAddMod;
    reportConfigToAddMod.reportConfigId = 22;
    reportConfigToAddMod.reportConfigEutra.triggerType = NrRrcSap::ReportConfigEutra::EVENT;
    reportConfigToAddMod.reportConfigEutra.eventId = NrRrcSap::ReportConfigEutra::EVENT_A2;
    reportConfigToAddMod.reportConfigEutra.threshold1.choice =
        NrRrcSap::ThresholdEutra::THRESHOLD_RSRP;
    reportConfigToAddMod.reportConfigEutra.threshold1.range = 15;
    reportConfigToAddMod.reportConfigEutra.threshold2.choice =
        NrRrcSap::ThresholdEutra::THRESHOLD_RSRQ;
    reportConfigToAddMod.reportConfigEutra.threshold2.range = 10;
    reportConfigToAddMod.reportConfigEutra.reportOnLeave = true;
    reportConfigToAddMod.reportConfigEutra.a3Offset = -25;
    reportConfigToAddMod.reportConfigEutra.hysteresis = 18;
    reportConfigToAddMod.reportConfigEutra.timeToTrigger = 100;
    reportConfigToAddMod.reportConfigEutra.purpose =
        NrRrcSap::ReportConfigEutra::REPORT_STRONGEST_CELLS;
    reportConfigToAddMod.reportConfigEutra.triggerQuantity = NrRrcSap::ReportConfigEutra::RSRQ;
    reportConfigToAddMod.reportConfigEutra.reportQuantity =
        NrRrcSap::ReportConfigEutra::SAME_AS_TRIGGER_QUANTITY;
    reportConfigToAddMod.reportConfigEutra.maxReportCells = 5;
    reportConfigToAddMod.reportConfigEutra.reportInterval = NrRrcSap::ReportConfigEutra::MIN60;
    reportConfigToAddMod.reportConfigEutra.reportAmount = 16;
    msg.measConfig.reportConfigToAddModList.push_back(reportConfigToAddMod);

    // Set measIdToAddModList
    NrRrcSap::MeasIdToAddMod measIdToAddMod;
    NrRrcSap::MeasIdToAddMod measIdToAddMod2;
    measIdToAddMod.measId = 7;
    measIdToAddMod.measObjectId = 6;
    measIdToAddMod.reportConfigId = 5;
    measIdToAddMod2.measId = 4;
    measIdToAddMod2.measObjectId = 8;
    measIdToAddMod2.reportConfigId = 12;
    msg.measConfig.measIdToAddModList.push_back(measIdToAddMod);
    msg.measConfig.measIdToAddModList.push_back(measIdToAddMod2);

    msg.haveMobilityControlInfo = true;
    msg.mobilityControlInfo.targetPhysCellId = 4;
    msg.mobilityControlInfo.haveCarrierFreq = true;
    msg.mobilityControlInfo.carrierFreq.dlCarrierFreq = 3;
    msg.mobilityControlInfo.carrierFreq.ulCarrierFreq = 5;
    msg.mobilityControlInfo.haveCarrierBandwidth = true;
    // Bandwidths are in units of 100 kHz: 500 == 50 MHz, 250 == 25 MHz.
    msg.mobilityControlInfo.carrierBandwidth.dlBandwidth = 500;
    msg.mobilityControlInfo.carrierBandwidth.ulBandwidth = 250;
    msg.mobilityControlInfo.newUeIdentity = 11;
    msg.mobilityControlInfo.haveRachConfigDedicated = true;
    msg.mobilityControlInfo.rachConfigDedicated.raPreambleIndex = 2;
    msg.mobilityControlInfo.rachConfigDedicated.raPrachMaskIndex = 2;
    msg.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.preambleInfo
        .numberOfRaPreambles = 4;
    msg.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
        .preambleTransMax = 3;
    msg.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
        .raResponseWindowSize = 6;

    msg.haveRadioResourceConfigDedicated = true;

    msg.radioResourceConfigDedicated = CreateRadioResourceConfigDedicated();

    // Exercise the secondary-cell (carrier aggregation) path: attach an SCell
    // carrying a RadioResourceConfigCommonSCell with DL and UL bandwidths so
    // that the SCell DL/UL-bandwidth (de)serialization is actually tested.
    msg.haveNonCriticalExtension = true;
    msg.nonCriticalExtension.sCellToAddModList.push_back(
        CreateSCellToAddMod(200 /* 20 MHz */, 200 /* 20 MHz */));

    NrRrcConnectionReconfigurationHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionReconfigurationHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrRrcConnectionReconfigurationHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionReconfigurationHeader>(destination, "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetRrcTransactionIdentifier(),
                          destination.GetRrcTransactionIdentifier(),
                          "RrcTransactionIdentifier");
    NS_TEST_ASSERT_MSG_EQ(source.GetHaveMeasConfig(),
                          destination.GetHaveMeasConfig(),
                          "GetHaveMeasConfig");
    NS_TEST_ASSERT_MSG_EQ(source.GetHaveMobilityControlInfo(),
                          destination.GetHaveMobilityControlInfo(),
                          "GetHaveMobilityControlInfo");
    NS_TEST_ASSERT_MSG_EQ(source.GetHaveRadioResourceConfigDedicated(),
                          destination.GetHaveRadioResourceConfigDedicated(),
                          "GetHaveRadioResourceConfigDedicated");

    if (source.GetHaveMobilityControlInfo())
    {
        NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().targetPhysCellId,
                              destination.GetMobilityControlInfo().targetPhysCellId,
                              "GetMobilityControlInfo().targetPhysCellId");
        NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().haveCarrierFreq,
                              destination.GetMobilityControlInfo().haveCarrierFreq,
                              "GetMobilityControlInfo().haveCarrierFreq");
        NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().haveCarrierBandwidth,
                              destination.GetMobilityControlInfo().haveCarrierBandwidth,
                              "GetMobilityControlInfo().haveCarrierBandwidth");
        NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().newUeIdentity,
                              destination.GetMobilityControlInfo().newUeIdentity,
                              "GetMobilityControlInfo().newUeIdentity");
        NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().haveRachConfigDedicated,
                              destination.GetMobilityControlInfo().haveRachConfigDedicated,
                              "GetMobilityControlInfo().haveRachConfigDedicated");

        if (source.GetMobilityControlInfo().haveCarrierFreq)
        {
            NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().carrierFreq.dlCarrierFreq,
                                  destination.GetMobilityControlInfo().carrierFreq.dlCarrierFreq,
                                  "GetMobilityControlInfo().carrierFreq.dlCarrierFreq");
            NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().carrierFreq.ulCarrierFreq,
                                  destination.GetMobilityControlInfo().carrierFreq.ulCarrierFreq,
                                  "GetMobilityControlInfo().carrierFreq.ulCarrierFreq");
        }

        if (source.GetMobilityControlInfo().haveCarrierBandwidth)
        {
            NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().carrierBandwidth.dlBandwidth,
                                  destination.GetMobilityControlInfo().carrierBandwidth.dlBandwidth,
                                  "GetMobilityControlInfo().carrierBandwidth.dlBandwidth");
            NS_TEST_ASSERT_MSG_EQ(source.GetMobilityControlInfo().carrierBandwidth.ulBandwidth,
                                  destination.GetMobilityControlInfo().carrierBandwidth.ulBandwidth,
                                  "GetMobilityControlInfo().carrierBandwidth.ulBandwidth");
        }

        if (source.GetMobilityControlInfo().haveRachConfigDedicated)
        {
            NS_TEST_ASSERT_MSG_EQ(
                source.GetMobilityControlInfo().rachConfigDedicated.raPreambleIndex,
                destination.GetMobilityControlInfo().rachConfigDedicated.raPreambleIndex,
                "GetMobilityControlInfo().rachConfigDedicated.raPreambleIndex");
            NS_TEST_ASSERT_MSG_EQ(
                source.GetMobilityControlInfo().rachConfigDedicated.raPrachMaskIndex,
                destination.GetMobilityControlInfo().rachConfigDedicated.raPrachMaskIndex,
                "GetMobilityControlInfo().rachConfigDedicated.raPrachMaskIndex");
        }
    }

    if (source.GetHaveRadioResourceConfigDedicated())
    {
        AssertEqualRadioResourceConfigDedicated(source.GetRadioResourceConfigDedicated(),
                                                destination.GetRadioResourceConfigDedicated());
    }

    // Assert the SCell (carrier aggregation) path round-trips, including the
    // DL/UL bandwidth fields that this suite previously never exercised.
    NS_TEST_ASSERT_MSG_EQ(source.GetHaveNonCriticalExtensionConfig(),
                          destination.GetHaveNonCriticalExtensionConfig(),
                          "GetHaveNonCriticalExtensionConfig");
    if (source.GetHaveNonCriticalExtensionConfig())
    {
        auto srcScells = source.GetNonCriticalExtensionConfig().sCellToAddModList;
        auto dstScells = destination.GetNonCriticalExtensionConfig().sCellToAddModList;
        NS_TEST_ASSERT_MSG_EQ(srcScells.size(),
                              dstScells.size(),
                              "sCellToAddModList different sizes");
        auto its = srcScells.begin();
        auto itd = dstScells.begin();
        for (; its != srcScells.end(); its++, itd++)
        {
            NS_TEST_ASSERT_MSG_EQ(its->sCellIndex, itd->sCellIndex, "sCellIndex");
            NS_TEST_ASSERT_MSG_EQ(its->cellIdentification.physCellId,
                                  itd->cellIdentification.physCellId,
                                  "cellIdentification.physCellId");
            NS_TEST_ASSERT_MSG_EQ(
                its->radioResourceConfigCommonSCell.nonUlConfiguration.dlBandwidth,
                itd->radioResourceConfigCommonSCell.nonUlConfiguration.dlBandwidth,
                "SCell nonUlConfiguration.dlBandwidth");
            NS_TEST_ASSERT_MSG_EQ(
                its->radioResourceConfigCommonSCell.ulConfiguration.ulFreqInfo.ulBandwidth,
                itd->radioResourceConfigCommonSCell.ulConfiguration.ulFreqInfo.ulBandwidth,
                "SCell ulConfiguration.ulFreqInfo.ulBandwidth");
        }
    }

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Handover Preparation Info Test Case
 */
class NrHandoverPreparationInfoTestCase : public NrRrcHeaderTestCase
{
  public:
    NrHandoverPreparationInfoTestCase();
    void DoRun() override;
};

NrHandoverPreparationInfoTestCase::NrHandoverPreparationInfoTestCase()
    : NrRrcHeaderTestCase("Testing NrHandoverPreparationInfoTestCase")
{
}

void
NrHandoverPreparationInfoTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrHandoverPreparationInfoTestCase ===========");

    NrRrcSap::HandoverPreparationInfo msg;
    msg.asConfig.sourceDlCarrierFreq = 3;
    msg.asConfig.sourceUeIdentity = 11;
    msg.asConfig.sourceRadioResourceConfig = CreateRadioResourceConfigDedicated();
    msg.asConfig.sourceMasterInformationBlock.numerology = 3;
    msg.asConfig.sourceMasterInformationBlock.dlBandwidth = 50;
    msg.asConfig.sourceMasterInformationBlock.systemFrameNumber = 1;

    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIndication = true;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.cellIdentity = 5;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIdentity = 4;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.plmnIdentityInfo
        .plmnIdentity = 123;

    msg.asConfig.sourceSystemInformationBlockType2.freqInfo.ulBandwidth = 100;
    msg.asConfig.sourceSystemInformationBlockType2.freqInfo.ulCarrierFreq = 10;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .preambleInfo.numberOfRaPreambles = 4;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .raSupervisionInfo.preambleTransMax = 3;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .raSupervisionInfo.raResponseWindowSize = 6;

    msg.asConfig.sourceMeasConfig.haveQuantityConfig = false;
    msg.asConfig.sourceMeasConfig.haveMeasGapConfig = false;
    msg.asConfig.sourceMeasConfig.haveSmeasure = false;
    msg.asConfig.sourceMeasConfig.haveSpeedStatePars = false;

    NrHandoverPreparationInfoHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrHandoverPreparationInfoHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrHandoverPreparationInfoHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrHandoverPreparationInfoHeader>(destination, "DESTINATION");

    // Check that the destination and source headers contain the same values
    AssertEqualRadioResourceConfigDedicated(source.GetAsConfig().sourceRadioResourceConfig,
                                            destination.GetAsConfig().sourceRadioResourceConfig);
    NS_TEST_ASSERT_MSG_EQ(source.GetAsConfig().sourceUeIdentity,
                          destination.GetAsConfig().sourceUeIdentity,
                          "sourceUeIdentity");
    NS_TEST_ASSERT_MSG_EQ(source.GetAsConfig().sourceMasterInformationBlock.numerology,
                          destination.GetAsConfig().sourceMasterInformationBlock.numerology,
                          "numerology");
    NS_TEST_ASSERT_MSG_EQ(source.GetAsConfig().sourceMasterInformationBlock.dlBandwidth,
                          destination.GetAsConfig().sourceMasterInformationBlock.dlBandwidth,
                          "dlBandwidth");
    NS_TEST_ASSERT_MSG_EQ(source.GetAsConfig().sourceMasterInformationBlock.systemFrameNumber,
                          destination.GetAsConfig().sourceMasterInformationBlock.systemFrameNumber,
                          "systemFrameNumber");
    NS_TEST_ASSERT_MSG_EQ(
        source.GetAsConfig()
            .sourceSystemInformationBlockType1.cellAccessRelatedInfo.plmnIdentityInfo.plmnIdentity,
        destination.GetAsConfig()
            .sourceSystemInformationBlockType1.cellAccessRelatedInfo.plmnIdentityInfo.plmnIdentity,
        "plmnIdentity");
    NS_TEST_ASSERT_MSG_EQ(
        source.GetAsConfig().sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIndication,
        destination.GetAsConfig()
            .sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIndication,
        "csgIndication");
    NS_TEST_ASSERT_MSG_EQ(
        source.GetAsConfig().sourceSystemInformationBlockType1.cellAccessRelatedInfo.cellIdentity,
        destination.GetAsConfig()
            .sourceSystemInformationBlockType1.cellAccessRelatedInfo.cellIdentity,
        "cellIdentity");
    NS_TEST_ASSERT_MSG_EQ(
        source.GetAsConfig().sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIdentity,
        destination.GetAsConfig()
            .sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIdentity,
        "csgIdentity");
    NS_TEST_ASSERT_MSG_EQ(source.GetAsConfig().sourceDlCarrierFreq,
                          destination.GetAsConfig().sourceDlCarrierFreq,
                          "sourceDlCarrierFreq");

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Reestablishment Request Test Case
 */
class NrRrcConnectionReestablishmentRequestTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionReestablishmentRequestTestCase();
    void DoRun() override;
};

NrRrcConnectionReestablishmentRequestTestCase::NrRrcConnectionReestablishmentRequestTestCase()
    : NrRrcHeaderTestCase("Testing NrRrcConnectionReestablishmentRequestTestCase")
{
}

void
NrRrcConnectionReestablishmentRequestTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionReestablishmentRequestTestCase ===========");

    NrRrcSap::RrcConnectionReestablishmentRequest msg;
    msg.ueIdentity.cRnti = 12;
    msg.ueIdentity.physCellId = 21;
    msg.reestablishmentCause = NrRrcSap::HANDOVER_FAILURE;

    NrRrcConnectionReestablishmentRequestHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionReestablishmentRequestHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrRrcConnectionReestablishmentRequestHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionReestablishmentRequestHeader>(destination,
                                                                          "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetUeIdentity().cRnti, destination.GetUeIdentity().cRnti, "cRnti");
    NS_TEST_ASSERT_MSG_EQ(source.GetUeIdentity().physCellId,
                          destination.GetUeIdentity().physCellId,
                          "physCellId");
    NS_TEST_ASSERT_MSG_EQ(source.GetReestablishmentCause(),
                          destination.GetReestablishmentCause(),
                          "ReestablishmentCause");

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Reestablishment Test Case
 */
class NrRrcConnectionReestablishmentTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionReestablishmentTestCase();
    void DoRun() override;
};

NrRrcConnectionReestablishmentTestCase::NrRrcConnectionReestablishmentTestCase()
    : NrRrcHeaderTestCase("Testing NrRrcConnectionReestablishmentTestCase")
{
}

void
NrRrcConnectionReestablishmentTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionReestablishmentTestCase ===========");

    NrRrcSap::RrcConnectionReestablishment msg;
    msg.rrcTransactionIdentifier = 2;
    msg.radioResourceConfigDedicated = CreateRadioResourceConfigDedicated();

    NrRrcConnectionReestablishmentHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionReestablishmentHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrRrcConnectionReestablishmentHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionReestablishmentHeader>(destination, "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetRrcTransactionIdentifier(),
                          destination.GetRrcTransactionIdentifier(),
                          "rrcTransactionIdentifier");
    AssertEqualRadioResourceConfigDedicated(source.GetRadioResourceConfigDedicated(),
                                            destination.GetRadioResourceConfigDedicated());

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Reestablishment Complete Test Case
 */
class NrRrcConnectionReestablishmentCompleteTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionReestablishmentCompleteTestCase();
    void DoRun() override;
};

NrRrcConnectionReestablishmentCompleteTestCase::NrRrcConnectionReestablishmentCompleteTestCase()
    : NrRrcHeaderTestCase("Testing NrRrcConnectionReestablishmentCompleteTestCase")
{
}

void
NrRrcConnectionReestablishmentCompleteTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionReestablishmentCompleteTestCase ===========");

    NrRrcSap::RrcConnectionReestablishmentComplete msg;
    msg.rrcTransactionIdentifier = 3;

    NrRrcConnectionReestablishmentCompleteHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionReestablishmentCompleteHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrRrcConnectionReestablishmentCompleteHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionReestablishmentCompleteHeader>(destination,
                                                                           "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetRrcTransactionIdentifier(),
                          destination.GetRrcTransactionIdentifier(),
                          "rrcTransactionIdentifier");

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Rrc Connection Reject Test Case
 */
class NrRrcConnectionRejectTestCase : public NrRrcHeaderTestCase
{
  public:
    NrRrcConnectionRejectTestCase();
    void DoRun() override;
};

NrRrcConnectionRejectTestCase::NrRrcConnectionRejectTestCase()
    : NrRrcHeaderTestCase("Testing NrRrcConnectionRejectTestCase")
{
}

void
NrRrcConnectionRejectTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrRrcConnectionRejectTestCase ===========");

    NrRrcSap::RrcConnectionReject msg;
    msg.waitTime = 2;

    NrRrcConnectionRejectHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrRrcConnectionRejectHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrRrcConnectionRejectHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrRrcConnectionRejectHeader>(destination, "DESTINATION");

    // Check that the destination and source headers contain the same values
    NS_TEST_ASSERT_MSG_EQ(source.GetMessage().waitTime,
                          destination.GetMessage().waitTime,
                          "Different waitTime!");

    packet = nullptr;
}

/**
 * @ingroup nr-test
 *
 * @brief Measurement Report Test Case
 */
class NrMeasurementReportTestCase : public NrRrcHeaderTestCase
{
  public:
    NrMeasurementReportTestCase();
    void DoRun() override;
};

NrMeasurementReportTestCase::NrMeasurementReportTestCase()
    : NrRrcHeaderTestCase("Testing NrMeasurementReportTestCase")
{
}

void
NrMeasurementReportTestCase::DoRun()
{
    packet = Create<Packet>();
    NS_LOG_DEBUG("============= NrMeasurementReportTestCase ===========");

    NrRrcSap::MeasurementReport msg;
    msg.measResults.measId = 5;
    msg.measResults.measResultPCell.rsrpResult = 18;
    msg.measResults.measResultPCell.rsrqResult = 21;
    msg.measResults.haveMeasResultNeighCells = true;

    NrRrcSap::MeasResultEutra mResEutra;
    mResEutra.physCellId = 9;
    mResEutra.haveRsrpResult = true;
    mResEutra.rsrpResult = 33;
    mResEutra.haveRsrqResult = true;
    mResEutra.rsrqResult = 22;
    mResEutra.haveCgiInfo = true;
    mResEutra.cgiInfo.plmnIdentity = 7;
    mResEutra.cgiInfo.cellIdentity = 6;
    mResEutra.cgiInfo.trackingAreaCode = 5;
    msg.measResults.measResultListEutra.push_back(mResEutra);

    msg.measResults.haveMeasResultServFreqList = false;

    NrMeasurementReportHeader source;
    source.SetMessage(msg);

    // Log source info
    TestUtils::LogPacketInfo<NrMeasurementReportHeader>(source, "SOURCE");

    // Add header
    packet->AddHeader(source);

    // Log serialized packet contents
    TestUtils::LogPacketContents(packet);

    // remove header
    NrMeasurementReportHeader destination;
    packet->RemoveHeader(destination);

    // Log destination info
    TestUtils::LogPacketInfo<NrMeasurementReportHeader>(destination, "DESTINATION");

    // Check that the destination and source headers contain the same values
    NrRrcSap::MeasResults srcMeas = source.GetMessage().measResults;
    NrRrcSap::MeasResults dstMeas = destination.GetMessage().measResults;

    NS_TEST_ASSERT_MSG_EQ(srcMeas.measId, dstMeas.measId, "Different measId!");
    NS_TEST_ASSERT_MSG_EQ(srcMeas.measResultPCell.rsrpResult,
                          dstMeas.measResultPCell.rsrpResult,
                          "Different rsrpResult!");
    NS_TEST_ASSERT_MSG_EQ(srcMeas.measResultPCell.rsrqResult,
                          dstMeas.measResultPCell.rsrqResult,
                          "Different rsrqResult!");
    NS_TEST_ASSERT_MSG_EQ(srcMeas.haveMeasResultNeighCells,
                          dstMeas.haveMeasResultNeighCells,
                          "Different haveMeasResultNeighCells!");

    if (srcMeas.haveMeasResultNeighCells)
    {
        auto itsrc = srcMeas.measResultListEutra.begin();
        auto itdst = dstMeas.measResultListEutra.begin();
        for (; itsrc != srcMeas.measResultListEutra.end(); itsrc++, itdst++)
        {
            NS_TEST_ASSERT_MSG_EQ(itsrc->physCellId, itdst->physCellId, "Different physCellId!");

            NS_TEST_ASSERT_MSG_EQ(itsrc->haveCgiInfo, itdst->haveCgiInfo, "Different haveCgiInfo!");
            if (itsrc->haveCgiInfo)
            {
                NS_TEST_ASSERT_MSG_EQ(itsrc->cgiInfo.plmnIdentity,
                                      itdst->cgiInfo.plmnIdentity,
                                      "Different cgiInfo.plmnIdentity!");
                NS_TEST_ASSERT_MSG_EQ(itsrc->cgiInfo.cellIdentity,
                                      itdst->cgiInfo.cellIdentity,
                                      "Different cgiInfo.cellIdentity!");
                NS_TEST_ASSERT_MSG_EQ(itsrc->cgiInfo.trackingAreaCode,
                                      itdst->cgiInfo.trackingAreaCode,
                                      "Different cgiInfo.trackingAreaCode!");
                NS_TEST_ASSERT_MSG_EQ(itsrc->cgiInfo.plmnIdentityList.size(),
                                      itdst->cgiInfo.plmnIdentityList.size(),
                                      "Different cgiInfo.plmnIdentityList.size()!");

                if (!itsrc->cgiInfo.plmnIdentityList.empty())
                {
                    auto itsrc2 = itsrc->cgiInfo.plmnIdentityList.begin();
                    auto itdst2 = itdst->cgiInfo.plmnIdentityList.begin();
                    for (; itsrc2 != itsrc->cgiInfo.plmnIdentityList.begin(); itsrc2++, itdst2++)
                    {
                        NS_TEST_ASSERT_MSG_EQ(*itsrc2, *itdst2, "Different plmnId elements!");
                    }
                }
            }

            NS_TEST_ASSERT_MSG_EQ(itsrc->haveRsrpResult,
                                  itdst->haveRsrpResult,
                                  "Different haveRsrpResult!");
            if (itsrc->haveRsrpResult)
            {
                NS_TEST_ASSERT_MSG_EQ(itsrc->rsrpResult,
                                      itdst->rsrpResult,
                                      "Different rsrpResult!");
            }

            NS_TEST_ASSERT_MSG_EQ(itsrc->haveRsrqResult,
                                  itdst->haveRsrqResult,
                                  "Different haveRsrqResult!");
            if (itsrc->haveRsrqResult)
            {
                NS_TEST_ASSERT_MSG_EQ(itsrc->rsrqResult,
                                      itdst->rsrqResult,
                                      "Different rsrqResult!");
            }
        }
    }

    packet = nullptr;
}

// NR-ARFCNs used by the bandwidth round-trip tests. The FR1/FR2 boundary is at
// NR-ARFCN 2016667 (24.25 GHz, see NrPhy::ArfcnToFrequencyHz). kFr1Arfcn is well
// below it (~0.5 GHz) and kFr2Arfcn is above it (~28 GHz), so the
// SupportedBandwidth CHOICE encodes the fr1 leaf for the former and the fr2 leaf
// for the latter.
static constexpr uint32_t kFr1Arfcn = 100000;  // ~0.5 GHz, FR1
static constexpr uint32_t kFr2Arfcn = 2079167; // ~28 GHz, FR2

/**
 * @ingroup nr-test
 *
 * @brief Bandwidth round-trip sweep test case.
 *
 * Sweeps every supported NR bandwidth (expressed in units of 100 kHz, i.e.
 * MHz * 10) on a carrier of the matching frequency range and asserts that the
 * value is preserved across ASN.1 serialization/deserialization through every
 * header path that carries a SupportedBandwidth CHOICE:
 *   (a) the SCell RadioResourceConfigCommonSCell (DL and UL),
 *   (b) the handover MobilityControlInfo.carrierBandwidth (DL and UL),
 *   (c) the measObject allowedMeasBandwidth,
 *   (d) the HandoverPreparationInfo source MasterInformationBlock dl-Bandwidth,
 *       and
 *   (e) the SIB2 freqInfo ul-Bandwidth.
 *
 * The FR1 set {5,10,15,20,25,30,40,50,60,80,100} MHz is exercised on an FR1
 * carrier and the FR2 set {50,100,200,400} MHz on an FR2 carrier. The 50 and
 * 100 MHz bandwidths are ambiguous across the CHOICE (they appear in both the
 * fr1 and fr2 leaves); the test drives them on both an FR1 and an FR2 carrier
 * and asserts both round-trip to the same value, with the encoded FR matching
 * the carrier.
 */
class NrBandwidthRoundTripTestCase : public NrRrcHeaderTestCase
{
  public:
    NrBandwidthRoundTripTestCase();
    void DoRun() override;

  private:
    /**
     * @brief Round-trip a single (dl,ul) bandwidth pair through the SCell,
     *        MobilityControlInfo and measObject paths of
     *        RrcConnectionReconfiguration, with both carriers at @p arfcn.
     * @param dlBandwidth DL bandwidth in 100 kHz units
     * @param ulBandwidth UL bandwidth in 100 kHz units
     * @param arfcn carrier ARFCN that selects the FR1/FR2 CHOICE leaf
     */
    void CheckReconfiguration(uint16_t dlBandwidth, uint16_t ulBandwidth, uint32_t arfcn);
    /**
     * @brief Round-trip a single DL bandwidth through the HandoverPreparationInfo
     *        source MasterInformationBlock and SIB2 ul-Bandwidth paths, with the
     *        carriers at @p arfcn.
     * @param dlBandwidth DL bandwidth in 100 kHz units
     * @param arfcn carrier ARFCN that selects the FR1/FR2 CHOICE leaf
     */
    void CheckHandoverPreparationInfo(uint16_t dlBandwidth, uint32_t arfcn);
};

NrBandwidthRoundTripTestCase::NrBandwidthRoundTripTestCase()
    : NrRrcHeaderTestCase("Testing NrBandwidthRoundTripTestCase")
{
}

void
NrBandwidthRoundTripTestCase::CheckReconfiguration(uint16_t dlBandwidth,
                                                   uint16_t ulBandwidth,
                                                   uint32_t arfcn)
{
    NrRrcSap::RrcConnectionReconfiguration msg{};
    msg.rrcTransactionIdentifier = 1;

    // (c) measObject allowedMeasBandwidth path, carried on the same ARFCN.
    msg.haveMeasConfig = true;
    msg.measConfig.haveQuantityConfig = false;
    msg.measConfig.haveMeasGapConfig = false;
    msg.measConfig.haveSmeasure = false;
    msg.measConfig.haveSpeedStatePars = false;
    NrRrcSap::MeasObjectToAddMod measObjectToAddMod;
    measObjectToAddMod.measObjectId = 1;
    measObjectToAddMod.measObjectEutra.carrierFreq = arfcn;
    measObjectToAddMod.measObjectEutra.allowedMeasBandwidth = dlBandwidth;
    measObjectToAddMod.measObjectEutra.presenceAntennaPort1 = false;
    measObjectToAddMod.measObjectEutra.neighCellConfig = 0;
    measObjectToAddMod.measObjectEutra.offsetFreq = 0;
    measObjectToAddMod.measObjectEutra.haveCellForWhichToReportCGI = false;
    msg.measConfig.measObjectToAddModList.push_back(measObjectToAddMod);

    // (b) MobilityControlInfo.carrierBandwidth path. haveCarrierFreq is true so
    // the dl/ul carrier ARFCNs (which select the FR) are present.
    msg.haveMobilityControlInfo = true;
    msg.mobilityControlInfo.targetPhysCellId = 4;
    msg.mobilityControlInfo.haveCarrierFreq = true;
    msg.mobilityControlInfo.carrierFreq.dlCarrierFreq = arfcn;
    msg.mobilityControlInfo.carrierFreq.ulCarrierFreq = arfcn;
    msg.mobilityControlInfo.haveCarrierBandwidth = true;
    msg.mobilityControlInfo.carrierBandwidth.dlBandwidth = dlBandwidth;
    msg.mobilityControlInfo.carrierBandwidth.ulBandwidth = ulBandwidth;
    msg.mobilityControlInfo.newUeIdentity = 11;
    msg.mobilityControlInfo.haveRachConfigDedicated = false;
    // radioResourceConfigCommon.rachConfigCommon is always serialized when
    // mobilityControlInfo is present; populate the constrained-enum fields so
    // serialization does not NS_FATAL_ERROR.
    msg.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.preambleInfo
        .numberOfRaPreambles = 4;
    msg.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
        .preambleTransMax = 3;
    msg.mobilityControlInfo.radioResourceConfigCommon.rachConfigCommon.raSupervisionInfo
        .raResponseWindowSize = 6;

    msg.haveRadioResourceConfigDedicated = false;

    // (a) SCell RadioResourceConfigCommonSCell path, DL and UL carriers at arfcn.
    msg.haveNonCriticalExtension = true;
    msg.nonCriticalExtension.sCellToAddModList.push_back(
        CreateSCellToAddMod(dlBandwidth, ulBandwidth, arfcn, arfcn));

    NrRrcConnectionReconfigurationHeader source;
    source.SetMessage(msg);

    Ptr<Packet> p = Create<Packet>();
    p->AddHeader(source);
    NrRrcConnectionReconfigurationHeader destination;
    p->RemoveHeader(destination);

    // MobilityControlInfo.carrierBandwidth
    NS_TEST_ASSERT_MSG_EQ(destination.GetMobilityControlInfo().carrierBandwidth.dlBandwidth,
                          dlBandwidth,
                          "MobilityControlInfo.carrierBandwidth.dlBandwidth round-trip ("
                              << dlBandwidth << " in 100 kHz units, ARFCN " << arfcn << ")");
    NS_TEST_ASSERT_MSG_EQ(destination.GetMobilityControlInfo().carrierBandwidth.ulBandwidth,
                          ulBandwidth,
                          "MobilityControlInfo.carrierBandwidth.ulBandwidth round-trip ("
                              << ulBandwidth << " in 100 kHz units, ARFCN " << arfcn << ")");

    // measObject allowedMeasBandwidth
    auto measObjs = destination.GetMeasConfig().measObjectToAddModList;
    NS_TEST_ASSERT_MSG_EQ(measObjs.size(), 1, "exactly one measObject expected");
    NS_TEST_ASSERT_MSG_EQ(measObjs.front().measObjectEutra.allowedMeasBandwidth,
                          dlBandwidth,
                          "measObject allowedMeasBandwidth round-trip ("
                              << dlBandwidth << " in 100 kHz units, ARFCN " << arfcn << ")");

    // SCell DL/UL bandwidth
    auto scells = destination.GetNonCriticalExtensionConfig().sCellToAddModList;
    NS_TEST_ASSERT_MSG_EQ(scells.size(), 1, "exactly one SCell expected");
    const auto& rrccsc = scells.front().radioResourceConfigCommonSCell;
    NS_TEST_ASSERT_MSG_EQ(rrccsc.nonUlConfiguration.dlBandwidth,
                          dlBandwidth,
                          "SCell nonUlConfiguration.dlBandwidth round-trip ("
                              << dlBandwidth << " in 100 kHz units, ARFCN " << arfcn << ")");
    NS_TEST_ASSERT_MSG_EQ(rrccsc.ulConfiguration.ulFreqInfo.ulBandwidth,
                          ulBandwidth,
                          "SCell ulConfiguration.ulFreqInfo.ulBandwidth round-trip ("
                              << ulBandwidth << " in 100 kHz units, ARFCN " << arfcn << ")");
}

void
NrBandwidthRoundTripTestCase::CheckHandoverPreparationInfo(uint16_t dlBandwidth, uint32_t arfcn)
{
    NrRrcSap::HandoverPreparationInfo msg;
    msg.asConfig.sourceDlCarrierFreq = arfcn;
    msg.asConfig.sourceUeIdentity = 11;
    msg.asConfig.sourceRadioResourceConfig = CreateRadioResourceConfigDedicated();
    msg.asConfig.sourceMasterInformationBlock.numerology = 3;
    msg.asConfig.sourceMasterInformationBlock.dlBandwidth = dlBandwidth;
    msg.asConfig.sourceMasterInformationBlock.systemFrameNumber = 1;

    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIndication = true;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.cellIdentity = 5;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIdentity = 4;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.plmnIdentityInfo
        .plmnIdentity = 123;

    // freqInfo.ulBandwidth also goes through the bandwidth codec; sweep it too,
    // on a UL carrier in the same frequency range.
    msg.asConfig.sourceSystemInformationBlockType2.freqInfo.ulBandwidth = dlBandwidth;
    msg.asConfig.sourceSystemInformationBlockType2.freqInfo.ulCarrierFreq = arfcn;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .preambleInfo.numberOfRaPreambles = 4;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .raSupervisionInfo.preambleTransMax = 3;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .raSupervisionInfo.raResponseWindowSize = 6;

    msg.asConfig.sourceMeasConfig.haveQuantityConfig = false;
    msg.asConfig.sourceMeasConfig.haveMeasGapConfig = false;
    msg.asConfig.sourceMeasConfig.haveSmeasure = false;
    msg.asConfig.sourceMeasConfig.haveSpeedStatePars = false;

    NrHandoverPreparationInfoHeader source;
    source.SetMessage(msg);

    Ptr<Packet> p = Create<Packet>();
    p->AddHeader(source);
    NrHandoverPreparationInfoHeader destination;
    p->RemoveHeader(destination);

    NS_TEST_ASSERT_MSG_EQ(destination.GetAsConfig().sourceMasterInformationBlock.dlBandwidth,
                          dlBandwidth,
                          "HandoverPreparationInfo source MIB dlBandwidth round-trip ("
                              << dlBandwidth << " in 100 kHz units, ARFCN " << arfcn << ")");
    NS_TEST_ASSERT_MSG_EQ(
        destination.GetAsConfig().sourceSystemInformationBlockType2.freqInfo.ulBandwidth,
        dlBandwidth,
        "HandoverPreparationInfo SIB2 ulBandwidth round-trip ("
            << dlBandwidth << " in 100 kHz units, ARFCN " << arfcn << ")");
}

void
NrBandwidthRoundTripTestCase::DoRun()
{
    NS_LOG_DEBUG("============= NrBandwidthRoundTripTestCase ===========");

    // FR1 SupportedBandwidth set {5,10,15,20,25,30,40,50,60,80,100} MHz, in
    // units of 100 kHz (MHz * 10), carried on an FR1 ARFCN.
    const std::vector<uint16_t> fr1Bandwidths100kHz =
        {50, 100, 150, 200, 250, 300, 400, 500, 600, 800, 1000};
    for (uint16_t bw : fr1Bandwidths100kHz)
    {
        CheckReconfiguration(bw, bw, kFr1Arfcn);
        CheckHandoverPreparationInfo(bw, kFr1Arfcn);
    }

    // FR2 SupportedBandwidth set {50,100,200,400} MHz, carried on an FR2 ARFCN.
    const std::vector<uint16_t> fr2Bandwidths100kHz = {500, 1000, 2000, 4000};
    for (uint16_t bw : fr2Bandwidths100kHz)
    {
        CheckReconfiguration(bw, bw, kFr2Arfcn);
        CheckHandoverPreparationInfo(bw, kFr2Arfcn);
    }

    // Ambiguous bandwidths: 50 and 100 MHz exist in both the fr1 and fr2 leaves.
    // Drive each on an FR1 carrier and an FR2 carrier and assert both round-trip
    // to the same value. The CHOICE discriminator is on the wire, so the value
    // is recovered regardless of which FR leaf was chosen at serialize time.
    for (uint16_t bw :
         {static_cast<uint16_t>(500) /* 50 MHz */, static_cast<uint16_t>(1000) /* 100 MHz */})
    {
        CheckReconfiguration(bw, bw, kFr1Arfcn);
        CheckReconfiguration(bw, bw, kFr2Arfcn);
        CheckHandoverPreparationInfo(bw, kFr1Arfcn);
        CheckHandoverPreparationInfo(bw, kFr2Arfcn);
    }

    // Also cross dl != ul to make sure the two fields are not accidentally
    // sharing state through the codec (both within a single FR's set).
    CheckReconfiguration(200 /* 20 MHz */, 100 /* 10 MHz */, kFr1Arfcn);
    CheckReconfiguration(4000 /* 400 MHz */, 500 /* 50 MHz */, kFr2Arfcn);
}

/**
 * @ingroup nr-test
 *
 * @brief Bandwidth enum index round-trip test case.
 *
 * For every valid SupportedBandwidth CHOICE leaf index, builds the
 * corresponding bandwidth (in 100 kHz units) and asserts it survives an ASN.1
 * round-trip. The FR1 leaf has indices 0..10
 * {5,10,15,20,25,30,40,50,60,80,100} MHz and is exercised on an FR1 carrier;
 * the FR2 leaf has indices 0..3 {50,100,200,400} MHz and is exercised on an FR2
 * carrier. This indirectly exercises EnumToFr1Bandwidth / Fr1BandwidthToEnum
 * and EnumToFr2Bandwidth / Fr2BandwidthToEnum for every index.
 */
class NrBandwidthEnumRoundTripTestCase : public NrRrcHeaderTestCase
{
  public:
    NrBandwidthEnumRoundTripTestCase();
    void DoRun() override;

  private:
    /**
     * @brief Round-trip a single bandwidth through the HandoverPreparationInfo
     *        source-MIB path on a carrier at @p arfcn, asserting it is preserved.
     * @param bw100kHz bandwidth in 100 kHz units
     * @param arfcn carrier ARFCN that selects the FR1/FR2 CHOICE leaf
     * @param label human-readable label for the assertion message
     */
    void CheckSourceMibBandwidth(uint16_t bw100kHz, uint32_t arfcn, const std::string& label);
};

NrBandwidthEnumRoundTripTestCase::NrBandwidthEnumRoundTripTestCase()
    : NrRrcHeaderTestCase("Testing NrBandwidthEnumRoundTripTestCase")
{
}

void
NrBandwidthEnumRoundTripTestCase::CheckSourceMibBandwidth(uint16_t bw100kHz,
                                                          uint32_t arfcn,
                                                          const std::string& label)
{
    NrRrcSap::HandoverPreparationInfo msg;
    msg.asConfig.sourceDlCarrierFreq = arfcn;
    msg.asConfig.sourceUeIdentity = 11;
    msg.asConfig.sourceRadioResourceConfig = CreateRadioResourceConfigDedicated();
    msg.asConfig.sourceMasterInformationBlock.numerology = 0;
    msg.asConfig.sourceMasterInformationBlock.dlBandwidth = bw100kHz;
    msg.asConfig.sourceMasterInformationBlock.systemFrameNumber = 0;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIndication = false;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.cellIdentity = 1;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.csgIdentity = 1;
    msg.asConfig.sourceSystemInformationBlockType1.cellAccessRelatedInfo.plmnIdentityInfo
        .plmnIdentity = 1;
    msg.asConfig.sourceSystemInformationBlockType2.freqInfo.ulBandwidth = bw100kHz;
    msg.asConfig.sourceSystemInformationBlockType2.freqInfo.ulCarrierFreq = arfcn;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .preambleInfo.numberOfRaPreambles = 4;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .raSupervisionInfo.preambleTransMax = 3;
    msg.asConfig.sourceSystemInformationBlockType2.radioResourceConfigCommon.rachConfigCommon
        .raSupervisionInfo.raResponseWindowSize = 6;
    msg.asConfig.sourceMeasConfig.haveQuantityConfig = false;
    msg.asConfig.sourceMeasConfig.haveMeasGapConfig = false;
    msg.asConfig.sourceMeasConfig.haveSmeasure = false;
    msg.asConfig.sourceMeasConfig.haveSpeedStatePars = false;

    NrHandoverPreparationInfoHeader source;
    source.SetMessage(msg);

    Ptr<Packet> p = Create<Packet>();
    p->AddHeader(source);
    NrHandoverPreparationInfoHeader destination;
    p->RemoveHeader(destination);

    NS_TEST_ASSERT_MSG_EQ(destination.GetAsConfig().sourceMasterInformationBlock.dlBandwidth,
                          bw100kHz,
                          label << " dlBandwidth round-trip");
}

void
NrBandwidthEnumRoundTripTestCase::DoRun()
{
    NS_LOG_DEBUG("============= NrBandwidthEnumRoundTripTestCase ===========");

    // FR1 leaf: indices 0..10 -> {5,10,15,20,25,30,40,50,60,80,100} MHz, encoded
    // as fr1 on an FR1 carrier.
    const std::vector<uint16_t> fr1MhzByIndex = {5, 10, 15, 20, 25, 30, 40, 50, 60, 80, 100};
    for (std::size_t idx = 0; idx < fr1MhzByIndex.size(); idx++)
    {
        const uint16_t bw100kHz = fr1MhzByIndex[idx] * 10;
        std::ostringstream oss;
        oss << "FR1 enum index " << idx << " (" << fr1MhzByIndex[idx] << " MHz)";
        CheckSourceMibBandwidth(bw100kHz, kFr1Arfcn, oss.str());
    }

    // FR2 leaf: indices 0..3 -> {50,100,200,400} MHz, encoded as fr2 on an FR2
    // carrier.
    const std::vector<uint16_t> fr2MhzByIndex = {50, 100, 200, 400};
    for (std::size_t idx = 0; idx < fr2MhzByIndex.size(); idx++)
    {
        const uint16_t bw100kHz = fr2MhzByIndex[idx] * 10;
        std::ostringstream oss;
        oss << "FR2 enum index " << idx << " (" << fr2MhzByIndex[idx] << " MHz)";
        CheckSourceMibBandwidth(bw100kHz, kFr2Arfcn, oss.str());
    }
}

namespace
{

/**
 * @brief Run @p fn in a forked child process (on POSIX) so NS_FATAL_ERROR / NS_ASSERT
 *        aborts are reported as clean test failures instead of crashing test-runner,
 *        and global Packet::EnableChecking() state stays isolated to the child.
 *
 * @param fn Test body returning true on success and false on assertion failure.
 * @param outcome Human-readable termination summary populated on return.
 * @return True if @p fn completed without crashing and returned true.
 */
bool
RunIsolatedCheck(const std::function<bool()>& fn, std::string* outcome)
{
#ifdef NR_ASN1_TEST_HAS_FORK
    std::cout.flush();
    std::cerr.flush();
    std::clog.flush();
    std::fflush(nullptr);
    const pid_t pid = fork();
    if (pid < 0)
    {
        *outcome = "fork failed";
        return false;
    }
    if (pid == 0)
    {
        const bool ok = fn();
        _exit(ok ? 0 : 2);
    }
    int status = 0;
    if (waitpid(pid, &status, 0) != pid)
    {
        *outcome = "waitpid failed";
        return false;
    }
    std::ostringstream oss;
    if (WIFEXITED(status))
    {
        oss << "exited with status " << WEXITSTATUS(status);
        *outcome = oss.str();
        return WEXITSTATUS(status) == 0;
    }
    if (WIFSIGNALED(status))
    {
        oss << "terminated by signal " << WTERMSIG(status);
    }
    else
    {
        oss << "terminated abnormally";
    }
    *outcome = oss.str();
    return false;
#else
    const bool ok = fn();
    *outcome = ok ? "ok" : "check returned false";
    return ok;
#endif
}

/**
 * @brief Copy all bytes of @p pkt into a contiguous vector.
 *
 * @param pkt Packet to inspect.
 * @return Byte vector containing the packet contents.
 */
std::vector<uint8_t>
CopyPacketBytes(Ptr<const Packet> pkt)
{
    std::vector<uint8_t> bytes(pkt->GetSize(), 0);
    if (!bytes.empty())
    {
        pkt->CopyData(bytes.data(), static_cast<uint32_t>(bytes.size()));
    }
    return bytes;
}

/**
 * @brief Construct a valid DrbToAddMod entry with explicit DRBID, LCID, and QFI.
 *
 * @param drbId DRB identity (1..32).
 * @param lcid Logical channel identity (3..32 for DRBs per TS 38.331 Sec. 6.2.2).
 * @param qfi QoS flow identity (0..63 per TS 38.331 Sec. 6.2.2).
 * @param rlcChoice RLC mode choice.
 * @return Populated DrbToAddMod structure.
 */
NrRrcSap::DrbToAddMod
MakeDrbToAddMod(uint8_t drbId,
                uint8_t lcid,
                uint8_t qfi,
                NrRrcSap::RlcConfig::Direction rlcChoice)
{
    NrRrcSap::DrbToAddMod drb{};
    drb.drbIdentity = drbId;
    drb.logicalChannelIdentity = lcid;
    drb.qosFlowIdentity = qfi;
    drb.rlcConfig.choice = rlcChoice;
    drb.logicalChannelConfig.priority = 7;
    drb.logicalChannelConfig.fiveQi = NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
    drb.logicalChannelConfig.prioritizedBitRateKbps = 256;
    drb.logicalChannelConfig.bucketSizeDurationMs = 50;
    drb.logicalChannelConfig.logicalChannelGroup = 2;
    return drb;
}

/**
 * @brief Compare two DrbToAddMod lists entry-by-entry across all serialized fields.
 *
 * @param a First DRB list.
 * @param b Second DRB list.
 * @return True if both lists match in length and all serialized DRB fields.
 */
bool
EqualDrbToAddModLists(const std::list<NrRrcSap::DrbToAddMod>& a,
                      const std::list<NrRrcSap::DrbToAddMod>& b)
{
    if (a.size() != b.size())
    {
        return false;
    }
    auto itA = a.begin();
    auto itB = b.begin();
    for (; itA != a.end(); ++itA, ++itB)
    {
        if (itA->qosFlowIdentity != itB->qosFlowIdentity ||
            itA->drbIdentity != itB->drbIdentity ||
            itA->logicalChannelIdentity != itB->logicalChannelIdentity ||
            itA->rlcConfig.choice != itB->rlcConfig.choice ||
            itA->logicalChannelConfig.priority != itB->logicalChannelConfig.priority ||
            itA->logicalChannelConfig.fiveQi != itB->logicalChannelConfig.fiveQi ||
            itA->logicalChannelConfig.prioritizedBitRateKbps !=
                itB->logicalChannelConfig.prioritizedBitRateKbps ||
            itA->logicalChannelConfig.bucketSizeDurationMs !=
                itB->logicalChannelConfig.bucketSizeDurationMs ||
            itA->logicalChannelConfig.logicalChannelGroup !=
                itB->logicalChannelConfig.logicalChannelGroup)
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief Build a 2-item X2 LoadInformation CellInformationItem list with known exact byte length.
 *
 * Byte breakdown (see NrEpcX2LoadInformationHeader::Serialize / Deserialize, TS 38.423 9.1.3.1):
 * - Header prefix: 6 bytes (IE id 2B + criticality 1B + length 1B + item count 2B)
 * - Item 0: sourceCellId(2) + ulOverload(2+2) + ulHighIf(2 + (2+2+3)) + rntp(2+4+8) = 29 bytes
 * - Item 1: sourceCellId(2) + ulOverload(2+1) + ulHighIf(2 + 0)       + rntp(2+1+8) = 18 bytes
 * Total exact serialized size = 6 + 29 + 18 = 53 bytes.
 *
 * @return Two-element CellInformationItem vector.
 */
std::vector<NrEpcX2Sap::CellInformationItem>
MakeSampleX2LoadInfoItems()
{
    NrEpcX2Sap::CellInformationItem item0{};
    item0.sourceCellId = 101;
    item0.ulInterferenceOverloadIndicationList = {
        NrEpcX2Sap::HighInterference,
        NrEpcX2Sap::LowInterference,
    };
    NrEpcX2Sap::UlHighInterferenceInformationItem highIf0{};
    highIf0.targetCellId = 202;
    highIf0.ulHighInterferenceIndicationList = {true, false, true};
    item0.ulHighInterferenceInformationList.push_back(highIf0);
    item0.relativeNarrowbandTxBand.rntpPerPrbList = {false, true, true, false};
    item0.relativeNarrowbandTxBand.rntpThreshold = -10;
    item0.relativeNarrowbandTxBand.antennaPorts = 2;
    item0.relativeNarrowbandTxBand.pB = 1;
    item0.relativeNarrowbandTxBand.pdcchInterferenceImpact = 3;

    NrEpcX2Sap::CellInformationItem item1{};
    item1.sourceCellId = 102;
    item1.ulInterferenceOverloadIndicationList = {NrEpcX2Sap::MediumInterference};
    item1.relativeNarrowbandTxBand.rntpPerPrbList = {true};
    item1.relativeNarrowbandTxBand.rntpThreshold = 0;
    item1.relativeNarrowbandTxBand.antennaPorts = 4;
    item1.relativeNarrowbandTxBand.pB = 2;
    item1.relativeNarrowbandTxBand.pdcchInterferenceImpact = 1;

    return {item0, item1};
}

constexpr uint32_t kSampleX2LoadInfoExactBytes = 53;

} // namespace

/**
 * @ingroup nr-test
 *
 * @brief Consolidated regression test covering:
 *        (1) NrRrcConnectionSetupHeader nonCriticalExtension bit overrun and NrAsn1Header stale
 *            m_numSerializationPendingBits across all 8 bit alignments and non-byte-aligned
 *            NrAsn1Header subclasses (3GPP TS 38.331 Sec. 6.2.2, ITU-T X.691);
 *        (2) SerializeDrbToAddModList / DeserializeDrbToAddModList NR DRB LCID (up to 32,
 *            including 8th active DRB LCID=11 and MAX_DRB=11 LCID=11..14) and NR QFI (0..63,
 *            including QFI >= 16) ranges (3GPP TS 38.331 Sec. 6.2.2);
 *        (3) NrEpcX2LoadInformationHeader 2-byte length double-count in SetCellInformationList()
 *            causing uninitialized trailing bytes and Packet::EnableChecking() failure
 *            (3GPP TS 38.423 Sec. 9.1.3.1).
 */
class NrAsn1RrcSetupDrbAndX2LoadInfoTestCase : public NrRrcHeaderTestCase
{
  public:
    NrAsn1RrcSetupDrbAndX2LoadInfoTestCase();
    void DoRun() override;

  private:
    /**
     * @brief Alignment test vector for NrRrcConnectionSetupHeader.
     */
    struct AlignmentVector
    {
        bool havePhys;          ///< Enable empty PhysicalConfigDedicated (adds 11 bits)
        uint32_t numMappings;   ///< Number of qosFlowToBwpList entries (adds 34 bits each)
        uint32_t expectedBits;  ///< Exact ASN.1 PER bit count without nonCriticalExtension
        uint32_t expectedBytes; ///< Exact octet-aligned byte count ceil(expectedBits / 8)
        uint32_t bitRemainder;  ///< expectedBits % 8 in [0, 7]
    };

    /**
     * @brief Build an RrcConnectionSetup message for the given alignment vector.
     *
     * @param vec Alignment parameters.
     * @param tid RRC transaction identifier (0..3).
     * @return Populated RrcConnectionSetup message.
     */
    static NrRrcSap::RrcConnectionSetup BuildSetupMessage(const AlignmentVector& vec, uint8_t tid);

    /**
     * @brief Verify exact consumption, trailing-payload preservation, and byte-identical
     *        re-serialization for an arbitrary NrAsn1Header subclass.
     *
     * @tparam HeaderT Concrete NrAsn1Header subclass.
     * @tparam MsgT Message struct accepted by HeaderT::SetMessage.
     * @tparam VerifyFn Predicate callable type.
     * @param label Human-readable subclass label.
     * @param msg Message to encode and round-trip.
     * @param verifyDecoded Predicate checking decoded message equality against @p msg.
     */
    template <typename HeaderT, typename MsgT, typename VerifyFn>
    void VerifySubclassRoundTripAndReserialize(const std::string& label,
                                               const MsgT& msg,
                                               const VerifyFn& verifyDecoded);

    /**
     * @brief Verify DRB list round-trip through NrRrcConnectionReconfigurationHeader under
     *        Packet::EnableChecking() in an isolated child process.
     *
     * @param label Human-readable scenario label.
     * @param drbs DRB list to encode and decode.
     */
    void VerifyReconfigDrbList(const std::string& label,
                               const std::list<NrRrcSap::DrbToAddMod>& drbs);

    /**
     * @brief Verify DRB list round-trip through NrRrcConnectionSetupHeader under
     *        Packet::EnableChecking() in an isolated child process.
     *
     * @param label Human-readable scenario label.
     * @param drbs DRB list to encode and decode.
     */
    void VerifySetupDrbList(const std::string& label,
                            const std::list<NrRrcSap::DrbToAddMod>& drbs);

    /**
     * @brief Sub-test 1: NrRrcConnectionSetupHeader alignment sweep and NrAsn1Header pending bits.
     */
    void RunRrcSetupAndPendingBitsChecks();

    /**
     * @brief Sub-test 2: DRB LCID (up to 32) and QFI (0..63) ASN.1 range checks.
     */
    void RunDrbLcidQfiRangeChecks();

    /**
     * @brief Sub-test 3: NrEpcX2LoadInformationHeader exact length and EnableChecking checks.
     */
    void RunX2LoadInformationChecks();
};

NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::NrAsn1RrcSetupDrbAndX2LoadInfoTestCase()
    : NrRrcHeaderTestCase("Testing NrAsn1RrcSetupDrbAndX2LoadInfoTestCase")
{
}

void
NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::DoRun()
{
    RunRrcSetupAndPendingBitsChecks();
    RunDrbLcidQfiRangeChecks();
    RunX2LoadInformationChecks();
}

NrRrcSap::RrcConnectionSetup
NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::BuildSetupMessage(const AlignmentVector& vec, uint8_t tid)
{
    NrRrcSap::RrcConnectionSetup msg{};
    msg.rrcTransactionIdentifier = tid;
    msg.radioResourceConfigDedicated.havePhysicalConfigDedicated = vec.havePhys;
    msg.radioResourceConfigDedicated.physicalConfigDedicated.havePdschConfigDedicated = false;
    msg.radioResourceConfigDedicated.physicalConfigDedicated.haveSoundingRsUlConfigDedicated =
        false;
    msg.radioResourceConfigDedicated.physicalConfigDedicated.haveAntennaInfoDedicated = false;
    for (uint32_t i = 0; i < vec.numMappings; ++i)
    {
        NrRrcSap::QosFlowToBwp mapping{};
        mapping.fiveQi = static_cast<uint8_t>(5 + i);
        mapping.bwpArfcn = 632000 + i * 100;
        msg.radioResourceConfigDedicated.qosFlowToBwpList.push_back(mapping);
    }
    return msg;
}

template <typename HeaderT, typename MsgT, typename VerifyFn>
void
NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::VerifySubclassRoundTripAndReserialize(
    const std::string& label,
    const MsgT& msg,
    const VerifyFn& verifyDecoded)
{
    static constexpr std::array<uint8_t, 4> kSentinel = {0xCA, 0xFE, 0xBA, 0xBE};

    HeaderT source;
    source.SetMessage(msg);
    const uint32_t expectedSize = source.GetSerializedSize();

    Ptr<Packet> pkt1 = Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
    pkt1->AddHeader(source);
    const std::vector<uint8_t> pkt1Bytes = CopyPacketBytes(pkt1);
    NS_TEST_ASSERT_MSG_EQ(pkt1Bytes.size(),
                          expectedSize + kSentinel.size(),
                          label << ": packet size after AddHeader mismatch");
    const std::vector<uint8_t> wire1(pkt1Bytes.begin(), pkt1Bytes.begin() + expectedSize);

    HeaderT dest;
    const uint32_t consumed1 = pkt1->RemoveHeader(dest);
    NS_TEST_EXPECT_MSG_EQ(consumed1,
                          expectedSize,
                          label << ": Deserialize must consume exact serialized size");
    NS_TEST_EXPECT_MSG_EQ(dest.GetSerializedSize(),
                          expectedSize,
                          label << ": GetSerializedSize after Deserialize must match source");
    NS_TEST_EXPECT_MSG_EQ(pkt1->GetSize(),
                          kSentinel.size(),
                          label << ": trailing sentinel payload must not be over-consumed");
    const std::vector<uint8_t> remaining1 = CopyPacketBytes(pkt1);
    NS_TEST_EXPECT_MSG_EQ(
        (remaining1 == std::vector<uint8_t>(kSentinel.begin(), kSentinel.end())),
        true,
        label << ": trailing sentinel bytes corrupted after RemoveHeader");
    NS_TEST_EXPECT_MSG_EQ(verifyDecoded(dest, msg),
                          true,
                          label << ": decoded fields after first Deserialize must match source");

    // Re-serialize the deserialized header; stale m_numSerializationPendingBits shifts bits right
    // and corrupts the re-serialized octet stream.
    Ptr<Packet> pkt2 = Create<Packet>();
    pkt2->AddHeader(dest);
    const std::vector<uint8_t> wire2 = CopyPacketBytes(pkt2);
    NS_TEST_EXPECT_MSG_EQ(wire2.size(),
                          wire1.size(),
                          label << ": re-serialized header size mismatch");
    NS_TEST_EXPECT_MSG_EQ((wire2 == wire1),
                          true,
                          label << ": re-serialized bytes after Deserialize must match source "
                                   "bit-for-bit (stale pending bits check)");

    if (wire2 == wire1)
    {
        HeaderT dest2;
        const uint32_t consumed2 = pkt2->RemoveHeader(dest2);
        NS_TEST_EXPECT_MSG_EQ(consumed2,
                              expectedSize,
                              label << ": second Deserialize consumed size mismatch");
        NS_TEST_EXPECT_MSG_EQ(verifyDecoded(dest2, msg),
                              true,
                              label
                                  << ": decoded fields after re-serialization must match source");
    }

    std::string outcome;
    const bool checkedOk = RunIsolatedCheck(
        [&]() -> bool {
            Packet::EnableChecking();
            HeaderT tx;
            tx.SetMessage(msg);
            Ptr<Packet> p =
                Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
            p->AddHeader(tx);
            HeaderT rx;
            const uint32_t c1 = p->RemoveHeader(rx);
            if (c1 != tx.GetSerializedSize() || p->GetSize() != kSentinel.size())
            {
                return false;
            }
            Ptr<Packet> p2 = Create<Packet>();
            p2->AddHeader(rx);
            if (CopyPacketBytes(p2) != wire1)
            {
                return false;
            }
            HeaderT rx2;
            const uint32_t c2 = p2->RemoveHeader(rx2);
            return c2 == tx.GetSerializedSize() && p2->GetSize() == 0 && verifyDecoded(rx2, msg);
        },
        &outcome);
    NS_TEST_EXPECT_MSG_EQ(checkedOk,
                          true,
                          label << ": Packet::EnableChecking() round-trip and re-serialization "
                                   "must not abort ("
                                << outcome << ")");
}

void
NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::RunRrcSetupAndPendingBitsChecks()
{
    static constexpr std::array<uint8_t, 4> kSentinel = {0xDE, 0xAD, 0xBE, 0xEF};

    // Exact ASN.1 PER bit lengths of NrRrcConnectionSetupHeader with nonCriticalExtension absent:
    //   outer DL-CCCH + RRCConnectionSetup-r8 preamble = 14 bits
    //   empty RadioResourceConfigDedicated (ext+6 opts + bwpList(6b) + qosList(7b)) = 20 bits
    //   optional empty PhysicalConfigDedicated (ext+10 opts) = 11 bits
    //   each qosFlowToBwpList entry (fiveQi 8b + ARFCN 26b) = 34 bits
    // These 8 combinations sweep every bit alignment r = expectedBits % 8 in [0..7] without
    // depending on MAX_DRB, LCID, or QFI bit widths.
    const std::array<AlignmentVector, 8> vectors = {{
        {false, 3, 136, 17, 0},
        {true, 2, 113, 15, 1},
        {false, 0, 34, 5, 2},
        {true, 3, 147, 19, 3},
        {false, 1, 68, 9, 4},
        {true, 0, 45, 6, 5},
        {false, 2, 102, 13, 6},
        {true, 1, 79, 10, 7},
    }};

    for (std::size_t idx = 0; idx < vectors.size(); ++idx)
    {
        const AlignmentVector& vec = vectors[idx];
        const uint8_t tid = static_cast<uint8_t>(idx % 4);
        const NrRrcSap::RrcConnectionSetup msg = BuildSetupMessage(vec, tid);

        NrRrcConnectionSetupHeader source;
        source.SetMessage(msg);

        // When nonCriticalExtension optional bit (bit 13) is 0, PreSerialize() must not append
        // 2 spurious bits. For r=0 (136 bits) and r=7 (79 bits) those 2 extra bits inflate the
        // wire length by 1 byte (18 vs 17 and 11 vs 10).
        NS_TEST_EXPECT_MSG_EQ(source.GetSerializedSize(),
                              vec.expectedBytes,
                              "NrRrcConnectionSetupHeader serialized size mismatch at alignment r="
                                  << vec.bitRemainder << " (" << vec.expectedBits << " bits)");

        Ptr<Packet> pkt =
            Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
        pkt->AddHeader(source);
        const std::vector<uint8_t> pktBytes = CopyPacketBytes(pkt);
        const uint32_t srcSize = source.GetSerializedSize();
        NS_TEST_ASSERT_MSG_EQ(pktBytes.size(),
                              srcSize + kSentinel.size(),
                              "Packet size after AddHeader mismatch at alignment r="
                                  << vec.bitRemainder);
        const std::vector<uint8_t> wire1(pktBytes.begin(), pktBytes.begin() + srcSize);

        // Verify bit 13 (byte 1, bit 2 = mask 0x04) indicates nonCriticalExtension is absent.
        NS_TEST_ASSERT_MSG_GT_OR_EQ(wire1.size(),
                                    2u,
                                    "Serialized RRCSetup header must be at least 2 bytes");
        NS_TEST_EXPECT_MSG_EQ((wire1[1] & 0x04),
                              0,
                              "nonCriticalExtension optional presence bit must be 0 at r="
                                  << vec.bitRemainder);

        NrRrcConnectionSetupHeader dest;
        const uint32_t consumed = pkt->RemoveHeader(dest);
        NS_TEST_EXPECT_MSG_EQ(consumed,
                              vec.expectedBytes,
                              "NrRrcConnectionSetupHeader Deserialize consumed wrong byte count at "
                              "alignment r="
                                  << vec.bitRemainder);
        NS_TEST_EXPECT_MSG_EQ(consumed,
                              srcSize,
                              "NrRrcConnectionSetupHeader Deserialize size != GetSerializedSize at "
                              "alignment r="
                                  << vec.bitRemainder);
        NS_TEST_EXPECT_MSG_EQ(dest.GetSerializedSize(),
                              vec.expectedBytes,
                              "Deserialized NrRrcConnectionSetupHeader GetSerializedSize mismatch "
                              "at alignment r="
                                  << vec.bitRemainder);
        NS_TEST_EXPECT_MSG_EQ(pkt->GetSize(),
                              kSentinel.size(),
                              "Trailing payload over-consumed by NrRrcConnectionSetupHeader at r="
                                  << vec.bitRemainder);
        const std::vector<uint8_t> remaining = CopyPacketBytes(pkt);
        NS_TEST_EXPECT_MSG_EQ(
            (remaining == std::vector<uint8_t>(kSentinel.begin(), kSentinel.end())),
            true,
            "Trailing sentinel payload bytes corrupted at alignment r=" << vec.bitRemainder);
        NS_TEST_EXPECT_MSG_EQ(dest.GetRrcTransactionIdentifier(),
                              tid,
                              "Decoded rrcTransactionIdentifier mismatch at r="
                                  << vec.bitRemainder);
        NS_TEST_EXPECT_MSG_EQ(dest.HavePhysicalConfigDedicated(),
                              vec.havePhys,
                              "Decoded havePhysicalConfigDedicated mismatch at r="
                                  << vec.bitRemainder);
        NS_TEST_EXPECT_MSG_EQ(dest.GetRadioResourceConfigDedicated().qosFlowToBwpList.size(),
                              vec.numMappings,
                              "Decoded qosFlowToBwpList size mismatch at r=" << vec.bitRemainder);

        // Re-serialize dest and confirm byte-for-byte identity with wire1.
        Ptr<Packet> pkt2 = Create<Packet>();
        pkt2->AddHeader(dest);
        const std::vector<uint8_t> wire2 = CopyPacketBytes(pkt2);
        NS_TEST_EXPECT_MSG_EQ((wire2 == wire1),
                              true,
                              "Re-serialized NrRrcConnectionSetupHeader bytes corrupted at r="
                                  << vec.bitRemainder);

        if (wire2 == wire1)
        {
            NrRrcConnectionSetupHeader dest2;
            const uint32_t consumed2 = pkt2->RemoveHeader(dest2);
            NS_TEST_EXPECT_MSG_EQ(consumed2,
                                  vec.expectedBytes,
                                  "Second Deserialize consumed wrong size at r="
                                      << vec.bitRemainder);
            NS_TEST_EXPECT_MSG_EQ(dest2.GetRrcTransactionIdentifier(),
                                  tid,
                                  "Re-serialized rrcTransactionIdentifier mismatch at r="
                                      << vec.bitRemainder);
            NS_TEST_EXPECT_MSG_EQ(dest2.GetRadioResourceConfigDedicated().qosFlowToBwpList.size(),
                                  vec.numMappings,
                                  "Re-serialized qosFlowToBwpList size mismatch at r="
                                      << vec.bitRemainder);
        }
    }

    // Verify all 8 alignments under Packet::EnableChecking() (previously crashed with
    // NS_FATAL_ERROR("Removing unexpected header.") on 6 of 8 bit alignments).
    for (std::size_t idx = 0; idx < vectors.size(); ++idx)
    {
        const AlignmentVector& vec = vectors[idx];
        const uint8_t tid = static_cast<uint8_t>(idx % 4);
        const NrRrcSap::RrcConnectionSetup msg = BuildSetupMessage(vec, tid);

        std::string outcome;
        const bool checkedOk = RunIsolatedCheck(
            [&]() -> bool {
                Packet::EnableChecking();
                NrRrcConnectionSetupHeader tx;
                tx.SetMessage(msg);
                Ptr<Packet> p =
                    Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
                p->AddHeader(tx);
                NrRrcConnectionSetupHeader rx;
                const uint32_t c1 = p->RemoveHeader(rx);
                if (tx.GetSerializedSize() != vec.expectedBytes || c1 != vec.expectedBytes ||
                    p->GetSize() != kSentinel.size())
                {
                    return false;
                }
                Ptr<Packet> p2 = Create<Packet>();
                p2->AddHeader(rx);
                NrRrcConnectionSetupHeader rx2;
                const uint32_t c2 = p2->RemoveHeader(rx2);
                return c2 == vec.expectedBytes && p2->GetSize() == 0 &&
                       rx2.GetRrcTransactionIdentifier() == tid &&
                       rx2.GetRadioResourceConfigDedicated().qosFlowToBwpList.size() ==
                           vec.numMappings;
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(
            checkedOk,
            true,
            "NrRrcConnectionSetupHeader under Packet::EnableChecking() failed at r="
                << vec.bitRemainder << " (" << outcome << ")");
    }

    // Verify non-byte-aligned NrAsn1Header subclasses do not leave stale
    // m_numSerializationPendingBits that corrupt re-serialization after Deserialize().
    {
        NrRrcSap::RrcConnectionSetupCompleted msg{};
        msg.rrcTransactionIdentifier = 3;
        VerifySubclassRoundTripAndReserialize<NrRrcConnectionSetupCompleteHeader>(
            "NrRrcConnectionSetupCompleteHeader (10 bits, r=2)",
            msg,
            [](const NrRrcConnectionSetupCompleteHeader& h,
               const NrRrcSap::RrcConnectionSetupCompleted& expected) {
                return h.GetRrcTransactionIdentifier() == expected.rrcTransactionIdentifier;
            });
    }
    {
        NrRrcSap::RrcConnectionReject msg{};
        msg.waitTime = 9;
        VerifySubclassRoundTripAndReserialize<NrRrcConnectionRejectHeader>(
            "NrRrcConnectionRejectHeader (11 bits, r=3)",
            msg,
            [](const NrRrcConnectionRejectHeader& h,
               const NrRrcSap::RrcConnectionReject& expected) {
                return h.GetMessage().waitTime == expected.waitTime;
            });
    }
    {
        NrRrcSap::RrcConnectionRelease msg{};
        msg.rrcTransactionIdentifier = 2;
        VerifySubclassRoundTripAndReserialize<NrRrcConnectionReleaseHeader>(
            "NrRrcConnectionReleaseHeader (15 bits, r=7)",
            msg,
            [](const NrRrcConnectionReleaseHeader& h,
               const NrRrcSap::RrcConnectionRelease& expected) {
                return h.GetMessage().rrcTransactionIdentifier == expected.rrcTransactionIdentifier;
            });
    }
    {
        NrRrcSap::RrcConnectionReestablishmentComplete msg{};
        msg.rrcTransactionIdentifier = 1;
        VerifySubclassRoundTripAndReserialize<NrRrcConnectionReestablishmentCompleteHeader>(
            "NrRrcConnectionReestablishmentCompleteHeader (9 bits, r=1)",
            msg,
            [](const NrRrcConnectionReestablishmentCompleteHeader& h,
               const NrRrcSap::RrcConnectionReestablishmentComplete& expected) {
                return h.GetRrcTransactionIdentifier() == expected.rrcTransactionIdentifier;
            });
    }
    {
        NrRrcSap::RrcConnectionReestablishmentReject msg{};
        VerifySubclassRoundTripAndReserialize<NrRrcConnectionReestablishmentRejectHeader>(
            "NrRrcConnectionReestablishmentRejectHeader (5 bits, r=5)",
            msg,
            [](const NrRrcConnectionReestablishmentRejectHeader&,
               const NrRrcSap::RrcConnectionReestablishmentReject&) { return true; });
    }
    {
        NrRrcSap::RrcConnectionReconfiguration msg{};
        msg.rrcTransactionIdentifier = 2;
        msg.haveRadioResourceConfigDedicated = true;
        VerifySubclassRoundTripAndReserialize<NrRrcConnectionReconfigurationHeader>(
            "NrRrcConnectionReconfigurationHeader (37 bits, r=5)",
            msg,
            [](const NrRrcConnectionReconfigurationHeader& h,
               const NrRrcSap::RrcConnectionReconfiguration& expected) {
                return h.GetRrcTransactionIdentifier() == expected.rrcTransactionIdentifier &&
                       h.GetHaveRadioResourceConfigDedicated() ==
                           expected.haveRadioResourceConfigDedicated;
            });
    }
    {
        NrRrcSap::RrcConnectionReestablishment msg{};
        msg.rrcTransactionIdentifier = 1;
        VerifySubclassRoundTripAndReserialize<NrRrcConnectionReestablishmentHeader>(
            "NrRrcConnectionReestablishmentHeader (33 bits, r=1)",
            msg,
            [](const NrRrcConnectionReestablishmentHeader& h,
               const NrRrcSap::RrcConnectionReestablishment& expected) {
                return h.GetRrcTransactionIdentifier() == expected.rrcTransactionIdentifier;
            });
    }
    {
        NrRrcSap::MeasurementReport msg{};
        msg.measResults.measId = 5;
        msg.measResults.measResultPCell.rsrpResult = 42;
        msg.measResults.measResultPCell.rsrqResult = 17;
        msg.measResults.haveMeasResultNeighCells = false;
        msg.measResults.haveMeasResultServFreqList = false;
        VerifySubclassRoundTripAndReserialize<NrMeasurementReportHeader>(
            "NrMeasurementReportHeader (33 bits, r=1)",
            msg,
            [](const NrMeasurementReportHeader& h, const NrRrcSap::MeasurementReport& expected) {
                const auto& r = h.GetMessage().measResults;
                return r.measId == expected.measResults.measId &&
                       r.measResultPCell.rsrpResult ==
                           expected.measResults.measResultPCell.rsrpResult &&
                       r.measResultPCell.rsrqResult ==
                           expected.measResults.measResultPCell.rsrqResult;
            });
    }
}

void
NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::VerifyReconfigDrbList(
    const std::string& label,
    const std::list<NrRrcSap::DrbToAddMod>& drbs)
{
    static constexpr std::array<uint8_t, 4> kSentinel = {0xAA, 0x55, 0xCC, 0x33};

    std::string outcome;
    const bool ok = RunIsolatedCheck(
        [&]() -> bool {
            Packet::EnableChecking();
            NrRrcSap::RrcConnectionReconfiguration msg{};
            msg.rrcTransactionIdentifier = 2;
            msg.haveRadioResourceConfigDedicated = true;
            msg.radioResourceConfigDedicated.drbToAddModList = drbs;

            NrRrcConnectionReconfigurationHeader tx;
            tx.SetMessage(msg);
            const uint32_t expectedSize = tx.GetSerializedSize();

            Ptr<Packet> pkt =
                Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
            pkt->AddHeader(tx);
            const std::vector<uint8_t> pktBytes = CopyPacketBytes(pkt);
            const std::vector<uint8_t> wire1(pktBytes.begin(), pktBytes.begin() + expectedSize);

            NrRrcConnectionReconfigurationHeader rx;
            const uint32_t consumed = pkt->RemoveHeader(rx);
            if (consumed != expectedSize || pkt->GetSize() != kSentinel.size())
            {
                return false;
            }
            const std::vector<uint8_t> rem = CopyPacketBytes(pkt);
            if (rem != std::vector<uint8_t>(kSentinel.begin(), kSentinel.end()))
            {
                return false;
            }
            if (!EqualDrbToAddModLists(drbs, rx.GetRadioResourceConfigDedicated().drbToAddModList))
            {
                return false;
            }
            Ptr<Packet> pkt2 = Create<Packet>();
            pkt2->AddHeader(rx);
            return CopyPacketBytes(pkt2) == wire1;
        },
        &outcome);
    NS_TEST_EXPECT_MSG_EQ(ok,
                          true,
                          label << " (RrcConnectionReconfiguration) must serialize/deserialize "
                                   "without range assert or corruption ("
                                << outcome << ")");
}

void
NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::VerifySetupDrbList(
    const std::string& label,
    const std::list<NrRrcSap::DrbToAddMod>& drbs)
{
    static constexpr std::array<uint8_t, 4> kSentinel = {0x12, 0x34, 0x56, 0x78};

    std::string outcome;
    const bool ok = RunIsolatedCheck(
        [&]() -> bool {
            Packet::EnableChecking();
            NrRrcSap::RrcConnectionSetup msg{};
            msg.rrcTransactionIdentifier = 1;
            msg.radioResourceConfigDedicated.drbToAddModList = drbs;

            NrRrcConnectionSetupHeader tx;
            tx.SetMessage(msg);
            const uint32_t expectedSize = tx.GetSerializedSize();

            Ptr<Packet> pkt =
                Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
            pkt->AddHeader(tx);
            const std::vector<uint8_t> pktBytes = CopyPacketBytes(pkt);
            const std::vector<uint8_t> wire1(pktBytes.begin(), pktBytes.begin() + expectedSize);

            NrRrcConnectionSetupHeader rx;
            const uint32_t consumed = pkt->RemoveHeader(rx);
            if (consumed != expectedSize || pkt->GetSize() != kSentinel.size())
            {
                return false;
            }
            const std::vector<uint8_t> rem = CopyPacketBytes(pkt);
            if (rem != std::vector<uint8_t>(kSentinel.begin(), kSentinel.end()))
            {
                return false;
            }
            if (!EqualDrbToAddModLists(drbs, rx.GetDrbToAddModList()))
            {
                return false;
            }
            Ptr<Packet> pkt2 = Create<Packet>();
            pkt2->AddHeader(rx);
            return CopyPacketBytes(pkt2) == wire1;
        },
        &outcome);
    NS_TEST_EXPECT_MSG_EQ(ok,
                          true,
                          label << " (RrcConnectionSetup) must serialize/deserialize without "
                                   "range assert or corruption ("
                                << outcome << ")");
}

void
NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::RunDrbLcidQfiRangeChecks()
{
    // 1. 8 active DRBs matching NrUeManager::AddDataRadioBearerInfo + MME allocation order
    //    (skipping DRBID 4 / QFI 2 reserved for sidelink): 8th active DRB gets LCID 11.
    {
        std::list<NrRrcSap::DrbToAddMod> eightDrbs;
        const std::array<uint8_t, 8> drbIds = {3, 5, 6, 7, 8, 9, 10, 11};
        const std::array<uint8_t, 8> qfis = {1, 3, 4, 5, 6, 7, 8, 9};
        for (std::size_t i = 0; i < drbIds.size(); ++i)
        {
            eightDrbs.push_back(MakeDrbToAddMod(
                drbIds[i],
                drbIds[i],
                qfis[i],
                (i % 2 == 0) ? NrRrcSap::RlcConfig::AM : NrRrcSap::RlcConfig::UM_BI_DIRECTIONAL));
        }
        VerifyReconfigDrbList("8 active DRBs (8th DRB LCID=11)", eightDrbs);
        VerifySetupDrbList("8 active DRBs (8th DRB LCID=11)", eightDrbs);
    }

    // 2. 11 active DRBs (full MAX_DRB=11 capacity, LCIDs 3, 5..14, QFIs 1, 3..12).
    {
        std::list<NrRrcSap::DrbToAddMod> elevenDrbs;
        const std::array<uint8_t, 11> drbIds = {3, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14};
        const std::array<uint8_t, 11> qfis = {1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        for (std::size_t i = 0; i < drbIds.size(); ++i)
        {
            elevenDrbs.push_back(
                MakeDrbToAddMod(drbIds[i], drbIds[i], qfis[i], NrRrcSap::RlcConfig::AM));
        }
        VerifyReconfigDrbList("11 active DRBs (MAX_DRB=11, LCID=11..14)", elevenDrbs);
    }

    // 3. NR DRB LCID upper range up to 32 (TS 38.331 LogicalChannelIdentity ::= INTEGER (1..32)).
    {
        std::list<NrRrcSap::DrbToAddMod> highLcidDrbs;
        const std::array<uint8_t, 7> lcids = {3, 10, 11, 16, 24, 31, 32};
        for (std::size_t i = 0; i < lcids.size(); ++i)
        {
            const uint8_t qfi = static_cast<uint8_t>(i == 0 ? 1 : (i + 2));
            highLcidDrbs.push_back(
                MakeDrbToAddMod(lcids[i], lcids[i], qfi, NrRrcSap::RlcConfig::UM_BI_DIRECTIONAL));
        }
        VerifyReconfigDrbList("High NR DRB LCIDs (11..32)", highLcidDrbs);
    }

    // 4. NR QFI >= 16 up to maxQFI=63 (TS 38.331 QFI ::= INTEGER (0..63), 64 values).
    {
        std::list<NrRrcSap::DrbToAddMod> highQfiDrbs;
        const std::array<uint8_t, 9> qfis = {0, 1, 15, 16, 17, 31, 32, 62, 63};
        const std::array<uint8_t, 9> lcids = {3, 5, 6, 7, 8, 9, 10, 11, 12};
        for (std::size_t i = 0; i < qfis.size(); ++i)
        {
            highQfiDrbs.push_back(
                MakeDrbToAddMod(lcids[i], lcids[i], qfis[i], NrRrcSap::RlcConfig::AM));
        }
        VerifyReconfigDrbList("High NR QFIs (0..63, including 16..63)", highQfiDrbs);
        VerifySetupDrbList("High NR QFIs (0..63, including 16..63)", highQfiDrbs);
    }
}

void
NrAsn1RrcSetupDrbAndX2LoadInfoTestCase::RunX2LoadInformationChecks()
{
    // 1. Empty CellInformationList: exact wire size must be 6 bytes (not 8).
    {
        static constexpr std::array<uint8_t, 4> kSentinel = {0xDE, 0xAD, 0xBE, 0xEF};
        NrEpcX2LoadInformationHeader tx;
        NS_TEST_EXPECT_MSG_EQ(tx.GetSerializedSize(),
                              6u,
                              "Default-constructed NrEpcX2LoadInformationHeader size must be 6");
        NS_TEST_EXPECT_MSG_EQ(tx.GetLengthOfIes(),
                              6u,
                              "Default-constructed NrEpcX2LoadInformationHeader IE length must be "
                              "6");

        tx.SetCellInformationList({});
        NS_TEST_EXPECT_MSG_EQ(tx.GetSerializedSize(),
                              6u,
                              "Empty SetCellInformationList() must not double-count 2 bytes");
        NS_TEST_EXPECT_MSG_EQ(tx.GetLengthOfIes(),
                              6u,
                              "Empty SetCellInformationList() IE length must be 6 bytes");

        Ptr<Packet> pkt =
            Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
        pkt->AddHeader(tx);
        NS_TEST_EXPECT_MSG_EQ(pkt->GetSize(),
                              6u + kSentinel.size(),
                              "Packet size with empty LoadInformation header must be 10 bytes");

        NrEpcX2LoadInformationHeader rx;
        const uint32_t consumed = pkt->RemoveHeader(rx);
        NS_TEST_EXPECT_MSG_EQ(consumed,
                              6u,
                              "Deserialize of empty LoadInformation header must consume 6 bytes");
        NS_TEST_EXPECT_MSG_EQ(consumed,
                              tx.GetSerializedSize(),
                              "Empty LoadInformation Deserialize size != GetSerializedSize");
        NS_TEST_EXPECT_MSG_EQ(rx.GetSerializedSize(),
                              6u,
                              "Deserialized empty LoadInformation GetSerializedSize must be 6");
        NS_TEST_EXPECT_MSG_EQ(rx.GetLengthOfIes(),
                              6u,
                              "Deserialized empty LoadInformation GetLengthOfIes must be 6");
        NS_TEST_EXPECT_MSG_EQ(rx.GetCellInformationList().empty(),
                              true,
                              "Deserialized empty LoadInformation cell list must be empty");
        NS_TEST_EXPECT_MSG_EQ(pkt->GetSize(),
                              kSentinel.size(),
                              "Empty LoadInformation must leave zero uninitialized trailing bytes");
        NS_TEST_EXPECT_MSG_EQ(
            (CopyPacketBytes(pkt) == std::vector<uint8_t>(kSentinel.begin(), kSentinel.end())),
            true,
            "Trailing sentinel bytes after empty LoadInformation must be intact");
    }

    // 2. Populated 2-item CellInformationList: exact wire size must be 53 bytes (not 55).
    const std::vector<NrEpcX2Sap::CellInformationItem> items = MakeSampleX2LoadInfoItems();
    {
        static constexpr std::array<uint8_t, 4> kSentinel = {0x11, 0x22, 0x33, 0x44};
        NrEpcX2LoadInformationHeader tx;
        tx.SetCellInformationList(items);
        NS_TEST_EXPECT_MSG_EQ(tx.GetSerializedSize(),
                              kSampleX2LoadInfoExactBytes,
                              "Populated LoadInformation header must not double-count 2 bytes");
        NS_TEST_EXPECT_MSG_EQ(tx.GetLengthOfIes(),
                              kSampleX2LoadInfoExactBytes,
                              "Populated LoadInformation IE length must match exact serialized "
                              "size");

        Ptr<Packet> pkt =
            Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
        pkt->AddHeader(tx);
        NS_TEST_EXPECT_MSG_EQ(pkt->GetSize(),
                              kSampleX2LoadInfoExactBytes + kSentinel.size(),
                              "Packet size with populated LoadInformation header mismatch");

        NrEpcX2LoadInformationHeader rx;
        const uint32_t consumed = pkt->RemoveHeader(rx);
        NS_TEST_EXPECT_MSG_EQ(consumed,
                              kSampleX2LoadInfoExactBytes,
                              "Deserialize of populated LoadInformation must consume 53 bytes");
        NS_TEST_EXPECT_MSG_EQ(consumed,
                              tx.GetSerializedSize(),
                              "Populated LoadInformation Deserialize size != GetSerializedSize");
        NS_TEST_EXPECT_MSG_EQ(rx.GetSerializedSize(),
                              kSampleX2LoadInfoExactBytes,
                              "Deserialized LoadInformation GetSerializedSize mismatch");
        NS_TEST_EXPECT_MSG_EQ(rx.GetLengthOfIes(),
                              kSampleX2LoadInfoExactBytes,
                              "Deserialized LoadInformation GetLengthOfIes mismatch");
        NS_TEST_EXPECT_MSG_EQ(pkt->GetSize(),
                              kSentinel.size(),
                              "Populated LoadInformation left unconsumed trailing bytes");
        NS_TEST_EXPECT_MSG_EQ(
            (CopyPacketBytes(pkt) == std::vector<uint8_t>(kSentinel.begin(), kSentinel.end())),
            true,
            "Trailing sentinel bytes after populated LoadInformation must be intact");

        const auto rxItems = rx.GetCellInformationList();
        NS_TEST_ASSERT_MSG_EQ(rxItems.size(),
                              items.size(),
                              "Deserialized CellInformationList item count mismatch");
        for (std::size_t i = 0; i < items.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(rxItems[i].sourceCellId,
                                  items[i].sourceCellId,
                                  "sourceCellId mismatch at item " << i);
            NS_TEST_EXPECT_MSG_EQ(
                (rxItems[i].ulInterferenceOverloadIndicationList ==
                 items[i].ulInterferenceOverloadIndicationList),
                true,
                "ulInterferenceOverloadIndicationList mismatch at item " << i);
            NS_TEST_ASSERT_MSG_EQ(rxItems[i].ulHighInterferenceInformationList.size(),
                                  items[i].ulHighInterferenceInformationList.size(),
                                  "ulHighInterferenceInformationList size mismatch at item " << i);
            for (std::size_t k = 0; k < items[i].ulHighInterferenceInformationList.size(); ++k)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    rxItems[i].ulHighInterferenceInformationList[k].targetCellId,
                    items[i].ulHighInterferenceInformationList[k].targetCellId,
                    "ulHighInterferenceInformationList targetCellId mismatch");
                NS_TEST_EXPECT_MSG_EQ(
                    (rxItems[i].ulHighInterferenceInformationList[k]
                         .ulHighInterferenceIndicationList ==
                     items[i].ulHighInterferenceInformationList[k]
                         .ulHighInterferenceIndicationList),
                    true,
                    "ulHighInterferenceIndicationList mismatch");
            }
            NS_TEST_EXPECT_MSG_EQ((rxItems[i].relativeNarrowbandTxBand.rntpPerPrbList ==
                                   items[i].relativeNarrowbandTxBand.rntpPerPrbList),
                                  true,
                                  "rntpPerPrbList mismatch at item " << i);
            NS_TEST_EXPECT_MSG_EQ(rxItems[i].relativeNarrowbandTxBand.rntpThreshold,
                                  items[i].relativeNarrowbandTxBand.rntpThreshold,
                                  "rntpThreshold mismatch at item " << i);
            NS_TEST_EXPECT_MSG_EQ(rxItems[i].relativeNarrowbandTxBand.antennaPorts,
                                  items[i].relativeNarrowbandTxBand.antennaPorts,
                                  "antennaPorts mismatch at item " << i);
            NS_TEST_EXPECT_MSG_EQ(rxItems[i].relativeNarrowbandTxBand.pB,
                                  items[i].relativeNarrowbandTxBand.pB,
                                  "pB mismatch at item " << i);
            NS_TEST_EXPECT_MSG_EQ(rxItems[i].relativeNarrowbandTxBand.pdcchInterferenceImpact,
                                  items[i].relativeNarrowbandTxBand.pdcchInterferenceImpact,
                                  "pdcchInterferenceImpact mismatch at item " << i);
        }
    }

    // 3. Stacked NrEpcX2Header + NrEpcX2LoadInformationHeader under Packet::EnableChecking()
    //    for both empty and populated lists (previously crashed with
    //    NS_FATAL_ERROR("Removing unexpected header.")).
    const std::array<std::pair<std::string, std::vector<NrEpcX2Sap::CellInformationItem>>, 2>
        cases = {{
            {"empty CellInformationList", {}},
            {"populated 2-item CellInformationList", items},
        }};
    for (const auto& [label, cellList] : cases)
    {
        const uint32_t expectedBytes = cellList.empty() ? 6u : kSampleX2LoadInfoExactBytes;
        std::string outcome;
        const bool checkedOk = RunIsolatedCheck(
            [&]() -> bool {
                static constexpr std::array<uint8_t, 4> kSentinel = {0x99, 0x88, 0x77, 0x66};
                Packet::EnableChecking();

                NrEpcX2LoadInformationHeader txLoad;
                txLoad.SetCellInformationList(cellList);

                NrEpcX2Header txX2;
                txX2.SetMessageType(NrEpcX2Header::InitiatingMessage);
                txX2.SetProcedureCode(NrEpcX2Header::LoadIndication);
                txX2.SetLengthOfIes(txLoad.GetLengthOfIes());
                txX2.SetNumberOfIes(txLoad.GetNumberOfIes());

                Ptr<Packet> pkt =
                    Create<Packet>(kSentinel.data(), static_cast<uint32_t>(kSentinel.size()));
                pkt->AddHeader(txLoad);
                pkt->AddHeader(txX2);

                NrEpcX2Header rxX2;
                pkt->RemoveHeader(rxX2);
                NrEpcX2LoadInformationHeader rxLoad;
                const uint32_t consumed = pkt->RemoveHeader(rxLoad);
                return txLoad.GetSerializedSize() == expectedBytes &&
                       rxX2.GetProcedureCode() == NrEpcX2Header::LoadIndication &&
                       consumed == expectedBytes && pkt->GetSize() == kSentinel.size() &&
                       rxLoad.GetCellInformationList().size() == cellList.size() &&
                       CopyPacketBytes(pkt) ==
                           std::vector<uint8_t>(kSentinel.begin(), kSentinel.end());
            },
            &outcome);
        NS_TEST_EXPECT_MSG_EQ(
            checkedOk,
            true,
            "NrEpcX2LoadInformationHeader (" << label
                                             << ") under Packet::EnableChecking() must not abort ("
                                             << outcome << ")");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief Asn1Encoding Test Suite
 */
class NrAsn1EncodingSuite : public TestSuite
{
  public:
    NrAsn1EncodingSuite();
};

NrAsn1EncodingSuite::NrAsn1EncodingSuite()
    : TestSuite("nr-test-asn1-encoding", Type::UNIT)
{
    NS_LOG_FUNCTION(this);
    AddTestCase(new NrRrcConnectionRequestTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrRrcConnectionSetupTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrRrcConnectionSetupCompleteTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrRrcConnectionReconfigurationCompleteTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrRrcConnectionReconfigurationTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrHandoverPreparationInfoTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrRrcConnectionReestablishmentRequestTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrRrcConnectionReestablishmentTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrRrcConnectionReestablishmentCompleteTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrRrcConnectionRejectTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrMeasurementReportTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrBandwidthRoundTripTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrBandwidthEnumRoundTripTestCase(), TestCase::Duration::QUICK);
    AddTestCase(new NrAsn1RrcSetupDrbAndX2LoadInfoTestCase(), TestCase::Duration::QUICK);
}

/**
 * @ingroup nr-test
 * Static variable for test initialization
 */
NrAsn1EncodingSuite g_nrAsn1EncodingSuite;
