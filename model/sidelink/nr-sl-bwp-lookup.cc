// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-bwp-lookup.h"

#include "nr-sl-ue-mac.h"
#include "nr-sl-ue-phy.h"
#include "nr-sl-ue-rrc.h"

#include "ns3/abort.h"
#include "ns3/log.h"
#include "ns3/nr-phy.h"
#include "ns3/nr-ue-net-device.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlBwpLookup");

bool
NrSlBwpLookup::IsSameSlBwp(double centerFrequencyA, double centerFrequencyB)
{
    return NrPhy::FrequencyHzToArfcn(centerFrequencyA) ==
           NrPhy::FrequencyHzToArfcn(centerFrequencyB);
}

bool
NrSlBwpLookup::GetSlBwpId(Ptr<const NrUeNetDevice> device, double slCenterFrequency, uint8_t& bwpId)
{
    NS_LOG_FUNCTION(device << slCenterFrequency);
    auto rrc = DynamicCast<NrSlUeRrc>(device->GetRrc());
    if (!rrc)
    {
        return false;
    }
    bool found = false;
    for (const auto id : rrc->GetNrSlBwpIdContainer())
    {
        if (IsSameSlBwp(device->GetPhy(id)->GetCentralFrequency(), slCenterFrequency))
        {
            NS_ABORT_MSG_IF(found,
                            "UE with IMSI " << device->GetImsi()
                                            << " has more than one sidelink BWP at "
                                            << slCenterFrequency << " Hz");
            found = true;
            bwpId = id;
        }
    }
    return found;
}

Ptr<NrSlUeMac>
NrSlBwpLookup::GetNrSlUeMac(Ptr<const NrUeNetDevice> device, double slCenterFrequency)
{
    NS_LOG_FUNCTION(device << slCenterFrequency);
    uint8_t bwpId = 0;
    if (!GetSlBwpId(device, slCenterFrequency, bwpId))
    {
        return nullptr;
    }
    auto mac = DynamicCast<NrSlUeMac>(device->GetMac(bwpId));
    NS_ABORT_MSG_UNLESS(mac, "Sidelink BWP " << +bwpId << " has no NrSlUeMac");
    return mac;
}

Ptr<NrSlUePhy>
NrSlBwpLookup::GetNrSlUePhy(Ptr<const NrUeNetDevice> device, double slCenterFrequency)
{
    NS_LOG_FUNCTION(device << slCenterFrequency);
    uint8_t bwpId = 0;
    if (!GetSlBwpId(device, slCenterFrequency, bwpId))
    {
        return nullptr;
    }
    auto phy = DynamicCast<NrSlUePhy>(device->GetPhy(bwpId));
    NS_ABORT_MSG_UNLESS(phy, "Sidelink BWP " << +bwpId << " has no NrSlUePhy");
    return phy;
}

} // namespace ns3
