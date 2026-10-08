// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-verification-test-utils.h"

#include "ns3/attribute-container.h"
#include "ns3/nr-sl-preconfiguration-factory.h"
#include "ns3/nr-sl-ue-rrc.h"
#include "ns3/string.h"
#include "ns3/uinteger.h"

#include <algorithm>

SlVerTestCase::SlVerTestCase(const std::string& label)
    : TestCase(label)
{
}

std::string
SlVerTestCase::FileName(const std::string& label)
{
    std::string name = label;
    name.replace(0, std::string("SL_VER.").size(), "sl-ver-");
    std::replace(name.begin(), name.end(), '.', '-');
    return name;
}

Ptr<NrSlCommResourcePool>
CreateSlVerPool(const SlVerPoolConfig& config)
{
    std::string bitmap;
    for (const auto& bit : config.bitmap)
    {
        bitmap += bit.test(0) ? '1' : '0';
    }
    auto factory = CreateObject<NrSlPreconfigurationFactory>();
    factory->SetAttribute("TimeResource", StringValue(bitmap));
    factory->SetAttribute("PscchSymbols", UintegerValue(config.pscchSymbols));
    factory->SetAttribute("MaxNumPerReserve", UintegerValue(config.maxNumPerReserve));
    factory->SetAttribute("PsfchPeriod", UintegerValue(config.psfchPeriod));
    factory->SetAttribute("MinTimeGapPsfch", UintegerValue(config.minTimeGapPsfch));
    factory->SetAttribute("ResourceReservePeriodList",
                          AttributeContainerValue<UintegerValue>(config.reservePeriodsMs));
    factory->SetThresRsrpList(config.thresholdsDbm);

    NrSlRrcSap::SlResourcePoolConfigNr poolConfig;
    poolConfig.haveSlResourcePoolConfigNr = true;
    poolConfig.slResourcePoolId.id = 0;
    poolConfig.slResourcePool = factory->CreatePool();

    NrSlRrcSap::Bwp bwp;
    bwp.numerology = 0;
    bwp.symbolsPerSlots = 14;
    bwp.rbPerRbg = 1;
    // SL-BWP-Generic unit of 100 kHz: 10 RBs of 180 kHz per subchannel
    bwp.bandwidth = 18 * config.subchannels;

    NrSlRrcSap::SlBwpConfigCommonNr bwpConfig;
    bwpConfig.haveSlBwpGeneric = true;
    bwpConfig.slBwpGeneric.bwp = bwp;
    bwpConfig.slBwpGeneric.slLengthSymbols =
        NrSlRrcSap::GetSlLengthSymbolsEnum(config.lengthSymbols);
    bwpConfig.slBwpGeneric.slStartSymbol = NrSlRrcSap::GetSlStartSymbolEnum(config.startSymbol);
    bwpConfig.haveSlBwpPoolConfigCommonNr = true;
    bwpConfig.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[0] = poolConfig;

    std::vector<LteNrTddSlotType> tddPattern(10, LteNrTddSlotType::UL);
    auto physicalPool =
        NrSlUeRrc::GetPhysicalSlPool(poolConfig.slResourcePool.slTimeResource, tddPattern);

    auto pool = CreateObject<NrSlCommResourcePool>();
    pool->SetNrSlBwpConfigMap({{0, bwpConfig}});
    pool->SetNrSlPhysicalPoolMap({{0, {{0, physicalPool}}}});
    pool->SetNrSlSchedulingType(NrSlCommResourcePool::UE_SELECTED);
    pool->SetTddPattern(tddPattern);
    return pool;
}

SfnSf
ToSfnSf(uint64_t slot)
{
    // At numerology 0 there is one slot per subframe and ten per frame
    return SfnSf(static_cast<uint32_t>(slot / 10), static_cast<uint8_t>(slot % 10), 0, 0);
}
