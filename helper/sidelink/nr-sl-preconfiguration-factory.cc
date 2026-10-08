// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-preconfiguration-factory.h"

#include "ns3/abort.h"
#include "ns3/attribute-container.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/double.h"
#include "ns3/integer.h"
#include "ns3/log.h"
#include "ns3/nr-phy.h"
#include "ns3/nr-spectrum-value-helper.h"
#include "ns3/string.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <set>
#include <sstream>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlPreconfigurationFactory");

NS_OBJECT_ENSURE_REGISTERED(NrSlPreconfigurationFactory);

namespace
{

/**
 * @brief Format a set of legal values for an abort message
 * @param values The legal values
 * @return The values separated by commas
 */
std::string
FormatValues(const std::set<uint16_t>& values)
{
    std::ostringstream oss;
    for (auto it = values.begin(); it != values.end(); ++it)
    {
        oss << (it == values.begin() ? "" : ", ") << *it;
    }
    return oss.str();
}

/**
 * @brief Abort unless a value is one of a set of legal values
 * @param attribute The attribute name, for the message
 * @param value The value
 * @param legal The legal values
 */
void
CheckLegal(const std::string& attribute, uint16_t value, const std::set<uint16_t>& legal)
{
    NS_ABORT_MSG_UNLESS(legal.contains(value),
                        "NrSlPreconfigurationFactory::" << attribute << " is " << value
                                                        << "; legal values are "
                                                        << FormatValues(legal));
}

/// Legal sl-ResourceReservePeriodList values in ms (NrSlRrcSap::SlResourceReservePeriod)
const std::set<uint16_t> LEGAL_RESERVE_PERIODS{0,   10,  20,  30,  40,  50,  60,  70,  80,  90,
                                               100, 150, 200, 250, 300, 350, 400, 450, 500, 550,
                                               600, 650, 700, 750, 800, 850, 900, 950, 1000};

} // namespace

TypeId
NrSlPreconfigurationFactory::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrSlPreconfigurationFactory")
            .SetParent<Object>()
            .SetGroupName("nr")
            .AddConstructor<NrSlPreconfigurationFactory>()
            .AddAttribute("Numerology",
                          "Numerology of the sidelink bandwidth part (SL-BWP-Generic)",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_numerology),
                          MakeUintegerChecker<uint16_t>(0, 3))
            .AddAttribute("LengthSymbols",
                          "Number of symbols used for sidelink in a slot (sl-LengthSymbols)",
                          UintegerValue(14),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_lengthSymbols),
                          MakeUintegerChecker<uint16_t>(7, 14))
            .AddAttribute("StartSymbol",
                          "Index of the first symbol used for sidelink in a slot "
                          "(sl-StartSymbol)",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_startSymbol),
                          MakeUintegerChecker<uint16_t>(0, 7))
            .AddAttribute("TddPattern",
                          "TDD pattern of the sidelink carrier (sl-TDD-Configuration), in the "
                          "form \"DL|F|UL|...\" used by NrGnbPhy::Pattern; sidelink uses the "
                          "UL slots",
                          StringValue("UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|"),
                          MakeStringAccessor(&NrSlPreconfigurationFactory::m_tddPattern),
                          MakeStringChecker())
            .AddAttribute("TimeResource",
                          "Sidelink bitmap over the UL slots of the TDD pattern "
                          "(sl-TimeResource), as a string of 0 and 1; its length is a multiple "
                          "of the number of UL slots and at least the pattern length",
                          StringValue("1111111111"),
                          MakeStringAccessor(&NrSlPreconfigurationFactory::m_timeResource),
                          MakeStringChecker())
            .AddAttribute("SubchannelSize",
                          "Subchannel size in RBs (sl-SubchannelSize): 10, 15, 20, 25, 50, "
                          "75 or 100",
                          UintegerValue(10),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_subchannelSize),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute("PscchSymbols",
                          "Number of PSCCH symbols (sl-TimeResourcePSCCH): 2 or 3, or 1 (not "
                          "a 3GPP value)",
                          UintegerValue(1),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_pscchSymbols),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute("PscchRbs",
                          "Number of PSCCH RBs (sl-FreqResourcePSCCH): 10, 12, 15, 20 or 25, "
                          "at most SubchannelSize",
                          UintegerValue(10),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_pscchRbs),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute("SensingWindow",
                          "Sensing window (sl-SensingWindow): 100 ms or 1100 ms",
                          TimeValue(MilliSeconds(100)),
                          MakeTimeAccessor(&NrSlPreconfigurationFactory::m_sensingWindow),
                          MakeTimeChecker())
            .AddAttribute("SelectionWindow",
                          "Selection window value in slots before numerology scaling "
                          "(sl-SelectionWindowList): 1, 5, 10 or 20",
                          UintegerValue(5),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_selectionWindow),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute(
                "ResourceReservePeriodList",
                "Resource reservation periods in ms allowed in the pool "
                "(sl-ResourceReservePeriodList), e.g. \"0,20,50,100\": each 0, 10 to 100 in "
                "steps of 10, or 150 to 1000 in steps of 50",
                AttributeContainerValue<UintegerValue>(std::list<uint16_t>{0, 100}),
                MakeAttributeContainerAccessor<UintegerValue>(
                    &NrSlPreconfigurationFactory::m_reservePeriodList),
                MakeAttributeContainerChecker<UintegerValue>(MakeUintegerChecker<uint16_t>()))
            .AddAttribute("MaxNumPerReserve",
                          "Maximum number of PSSCH resources that an SCI can indicate, "
                          "including its own (sl-MaxNumPerReserve): 2 or 3",
                          UintegerValue(3),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_maxNumPerReserve),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute("PsfchPeriod",
                          "PSFCH period in slots (sl-PSFCH-Period): 0 (no PSFCH), 1, 2 or 4",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_psfchPeriod),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute("MinTimeGapPsfch",
                          "Minimum time gap in slots between a PSSCH and its PSFCH "
                          "(sl-MinTimeGapPSFCH): 2 or 3; not checked if PsfchPeriod is 0",
                          UintegerValue(3),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_minTimeGapPsfch),
                          MakeUintegerChecker<uint16_t>())
            .AddAttribute("ThresRsrp",
                          "RSRP threshold in dBm for all entries of sl-Thres-RSRP-List: even, "
                          "in [-128, 0]; reading it returns the first entry",
                          IntegerValue(-128),
                          MakeIntegerAccessor(&NrSlPreconfigurationFactory::SetThresRsrp,
                                              &NrSlPreconfigurationFactory::GetThresRsrp),
                          MakeIntegerChecker<int>(-128, 0))
            .AddAttribute("ProbResourceKeep",
                          "Probability of keeping the resource at reselection "
                          "(sl-ProbResourceKeep); 3GPP values are 0, 0.2, 0.4, 0.6 and 0.8, "
                          "but any value in [0, 1] is accepted",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&NrSlPreconfigurationFactory::m_probResourceKeep),
                          MakeDoubleChecker<double>(0.0, 1.0))
            .AddAttribute("MaxTxTransNumPssch",
                          "Maximum number of transmissions of a TB on the PSSCH, including "
                          "the first (sl-MaxTxTransNumPSSCH)",
                          UintegerValue(5),
                          MakeUintegerAccessor(&NrSlPreconfigurationFactory::m_maxTxTransNumPssch),
                          MakeUintegerChecker<uint16_t>(1, 32));
    return tid;
}

NrSlPreconfigurationFactory::NrSlPreconfigurationFactory()
    : m_thresRsrpList(64, -128)
{
    NS_LOG_FUNCTION(this);
}

NrSlPreconfigurationFactory::~NrSlPreconfigurationFactory()
{
    NS_LOG_FUNCTION(this);
}

void
NrSlPreconfigurationFactory::SetThresRsrp(int thresholdDbm)
{
    NS_LOG_FUNCTION(this << thresholdDbm);
    m_thresRsrpList.assign(64, thresholdDbm);
}

int
NrSlPreconfigurationFactory::GetThresRsrp() const
{
    return m_thresRsrpList.front();
}

void
NrSlPreconfigurationFactory::SetThresRsrpList(const std::vector<int>& thresholdsDbm)
{
    NS_LOG_FUNCTION(this);
    NS_ABORT_MSG_IF(thresholdsDbm.size() != 64,
                    "NrSlPreconfigurationFactory::SetThresRsrpList: the list has "
                        << thresholdsDbm.size() << " entries; 64 are required");
    m_thresRsrpList = thresholdsDbm;
}

std::vector<std::bitset<1>>
NrSlPreconfigurationFactory::ParseTimeResource() const
{
    std::vector<std::bitset<1>> bitmap;
    for (const char c : m_timeResource)
    {
        NS_ABORT_MSG_UNLESS(c == '0' || c == '1',
                            "NrSlPreconfigurationFactory::TimeResource \""
                                << m_timeResource << "\" may contain only 0 and 1");
        bitmap.emplace_back(c == '1' ? 1 : 0);
    }
    NS_ABORT_MSG_IF(bitmap.empty(), "NrSlPreconfigurationFactory::TimeResource is empty");
    return bitmap;
}

void
NrSlPreconfigurationFactory::CheckPool() const
{
    CheckLegal("SubchannelSize", m_subchannelSize, {10, 15, 20, 25, 50, 75, 100});
    CheckLegal("PscchSymbols", m_pscchSymbols, {1, 2, 3});
    CheckLegal("PscchRbs", m_pscchRbs, {10, 12, 15, 20, 25});
    NS_ABORT_MSG_IF(m_pscchRbs > m_subchannelSize,
                    "NrSlPreconfigurationFactory::PscchRbs ("
                        << m_pscchRbs << ") exceeds SubchannelSize (" << m_subchannelSize << ")");
    NS_ABORT_MSG_UNLESS(
        m_sensingWindow == MilliSeconds(100) || m_sensingWindow == MilliSeconds(1100),
        "NrSlPreconfigurationFactory::SensingWindow is " << m_sensingWindow.As(Time::MS)
                                                         << "; legal values are 100 ms, 1100 ms");
    CheckLegal("SelectionWindow", m_selectionWindow, {1, 5, 10, 20});
    NS_ABORT_MSG_IF(m_reservePeriodList.empty(),
                    "NrSlPreconfigurationFactory::ResourceReservePeriodList is empty");
    for (const auto period : m_reservePeriodList)
    {
        CheckLegal("ResourceReservePeriodList entry", period, LEGAL_RESERVE_PERIODS);
    }
    CheckLegal("MaxNumPerReserve", m_maxNumPerReserve, {2, 3});
    CheckLegal("PsfchPeriod", m_psfchPeriod, {0, 1, 2, 4});
    if (m_psfchPeriod != 0)
    {
        CheckLegal("MinTimeGapPsfch", m_minTimeGapPsfch, {2, 3});
    }
    for (const auto threshold : m_thresRsrpList)
    {
        NS_ABORT_MSG_IF(threshold < -128 || threshold > 0 || threshold % 2 != 0,
                        "NrSlPreconfigurationFactory: RSRP threshold "
                            << threshold << " dBm is illegal; it must be even and in [-128, 0]");
    }
}

void
NrSlPreconfigurationFactory::CheckBwp(double bandwidthHz) const
{
    NS_ABORT_MSG_IF(m_startSymbol + m_lengthSymbols > 14,
                    "NrSlPreconfigurationFactory::StartSymbol ("
                        << m_startSymbol << ") plus LengthSymbols (" << m_lengthSymbols
                        << ") exceeds the 14 symbols of a slot");

    auto pattern = NrPhy::ParsePattern(m_tddPattern);
    auto numUl =
        static_cast<std::size_t>(std::count(pattern.begin(), pattern.end(), LteNrTddSlotType::UL));
    NS_ABORT_MSG_IF(numUl == 0,
                    "NrSlPreconfigurationFactory::TddPattern \"" << m_tddPattern
                                                                 << "\" has no UL slot");
    auto bitmapLength = ParseTimeResource().size();
    NS_ABORT_MSG_IF(bitmapLength % numUl != 0 || bitmapLength < pattern.size(),
                    "NrSlPreconfigurationFactory::TimeResource has "
                        << bitmapLength << " bits; it must be a multiple of the " << numUl
                        << " UL slots of TddPattern and at least the " << pattern.size()
                        << " slots of the pattern");

    // Upper bound on the RBs of the BWP; the PHY also subtracts its RB overhead
    double rbWidthHz = 15e3 * std::pow(2, m_numerology) * NrSpectrumValueHelper::SUBCARRIERS_PER_RB;
    auto maxRbs = static_cast<uint32_t>(bandwidthHz / rbWidthHz);
    NS_ABORT_MSG_IF(m_subchannelSize > maxRbs,
                    "NrSlPreconfigurationFactory::SubchannelSize ("
                        << m_subchannelSize << " RBs) exceeds the " << maxRbs << " RBs of "
                        << bandwidthHz << " Hz at numerology " << m_numerology);
}

NrSlRrcSap::SlResourcePoolNr
NrSlPreconfigurationFactory::CreatePool() const
{
    NS_LOG_FUNCTION(this);
    CheckPool();

    NrSlRrcSap::SlResourcePoolNr pool;
    pool.slPscchConfig.setupRelease = NrSlRrcSap::SlPscchConfig::SETUP;
    pool.slPscchConfig.slTimeResourcePscch = NrSlRrcSap::GetSlTResoPscchEnum(m_pscchSymbols);
    pool.slPscchConfig.slFreqResourcePscch = NrSlRrcSap::GetSlFResoPscchEnum(m_pscchRbs);
    pool.slSubchannelSize = NrSlRrcSap::GetNrSlSubChSizeEnum(m_subchannelSize);

    auto& selected = pool.slUeSelectedConfigRp;
    selected.slSensingWindow =
        NrSlRrcSap::GetSlSensWindowEnum(static_cast<uint16_t>(m_sensingWindow.GetMilliSeconds()));
    selected.slSelectionWindow = NrSlRrcSap::GetSlSelWindowEnum(m_selectionWindow);
    for (const auto period : m_reservePeriodList)
    {
        selected.slResourceReservePeriodList.push_back(NrSlRrcSap::GetSlResoResvPrdEnum(period));
    }
    selected.slMaxNumPerReserve =
        NrSlRrcSap::GetSlMaxNumPerReserveEnum(static_cast<uint8_t>(m_maxNumPerReserve));
    for (std::size_t i = 0; i < m_thresRsrpList.size(); ++i)
    {
        selected.slThresRsrpList[i] = NrSlRrcSap::GetSlThresRsrpFromValue(m_thresRsrpList[i]);
    }

    pool.slTimeResource = ParseTimeResource();

    pool.slPsfchConfig.slPsfchPeriod =
        NrSlRrcSap::GetSlPsfchPeriodEnum(static_cast<uint8_t>(m_psfchPeriod));
    if (m_minTimeGapPsfch == 2 || m_minTimeGapPsfch == 3)
    {
        pool.slPsfchConfig.slMinTimeGapPsfch =
            NrSlRrcSap::GetSlMinTimeGapPsfchEnum(static_cast<uint8_t>(m_minTimeGapPsfch));
    }
    return pool;
}

NrSlRrcSap::SidelinkPreconfigNr
NrSlPreconfigurationFactory::Create(double centerFrequencyHz, double bandwidthHz) const
{
    NS_LOG_FUNCTION(this << centerFrequencyHz << bandwidthHz);
    NS_ABORT_MSG_UNLESS(centerFrequencyHz > 0,
                        "NrSlPreconfigurationFactory::Create: center frequency "
                            << centerFrequencyHz << " Hz must be positive");
    // SL-BWP-Generic carries the bandwidth in units of 100 kHz
    double bandwidth100kHz = std::round(bandwidthHz / 1e5);
    NS_ABORT_MSG_UNLESS(bandwidthHz > 0 && bandwidth100kHz <= UINT16_MAX &&
                            std::abs(bandwidth100kHz * 1e5 - bandwidthHz) < 1,
                        "NrSlPreconfigurationFactory::Create: bandwidth "
                            << bandwidthHz << " Hz must be a positive multiple of 100 kHz");
    CheckBwp(bandwidthHz);

    NrSlRrcSap::SlResourcePoolConfigNr poolConfig;
    poolConfig.haveSlResourcePoolConfigNr = true;
    poolConfig.slResourcePoolId.id = 0;
    poolConfig.slResourcePool = CreatePool();

    NrSlRrcSap::SlBwpConfigCommonNr slBwp;
    slBwp.haveSlBwpGeneric = true;
    slBwp.slBwpGeneric.bwp.numerology = m_numerology;
    slBwp.slBwpGeneric.bwp.symbolsPerSlots = 14;
    slBwp.slBwpGeneric.bwp.rbPerRbg = 1;
    slBwp.slBwpGeneric.bwp.bandwidth = static_cast<uint16_t>(bandwidth100kHz);
    slBwp.slBwpGeneric.slLengthSymbols = NrSlRrcSap::GetSlLengthSymbolsEnum(m_lengthSymbols);
    slBwp.slBwpGeneric.slStartSymbol = NrSlRrcSap::GetSlStartSymbolEnum(m_startSymbol);
    slBwp.haveSlBwpPoolConfigCommonNr = true;
    slBwp.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[0] = poolConfig;

    NrSlRrcSap::SidelinkPreconfigNr preconfig;
    preconfig.slPreconfigFreqInfoList[0].slCenterFrequency = centerFrequencyHz;
    preconfig.slPreconfigFreqInfoList[0].slBwpList[0] = slBwp;
    preconfig.slPreconfigGeneral.slTddConfig.tddPattern = m_tddPattern;
    preconfig.slUeSelectedPreConfig.slProbResourceKeep = m_probResourceKeep;
    preconfig.slUeSelectedPreConfig.slPsschTxConfigList.slPsschTxParameters[0]
        .slMaxTxTransNumPssch = static_cast<uint8_t>(m_maxTxTransNumPssch);
    return preconfig;
}

NrSlRrcSap::SidelinkPreconfigNr
NrSlPreconfigurationFactory::Create(const BandwidthPartInfo& bwp) const
{
    NS_LOG_FUNCTION(this << bwp.m_bwpId);
    double bandwidthHz = bwp.m_channelBandwidth > 0 ? bwp.m_channelBandwidth
                                                    : bwp.m_higherFrequency - bwp.m_lowerFrequency;
    return Create(bwp.m_centralFrequency, bandwidthHz);
}

} // namespace ns3
