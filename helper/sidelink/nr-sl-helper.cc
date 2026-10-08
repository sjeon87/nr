// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#include "nr-sl-helper.h"

#include "nr-sl-preconfiguration-factory.h"

#include "ns3/abort.h"
#include "ns3/bandwidth-part-ue.h"
#include "ns3/fatal-error.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/log.h"
#include "ns3/node.h"
#include "ns3/nr-epc-ue-nas.h"
#include "ns3/nr-rrc-sap.h"
#include "ns3/nr-sl-bwp-manager-ue.h"
#include "ns3/nr-sl-chunk-processor.h"
#include "ns3/nr-sl-epc-ue-nas.h"
#include "ns3/nr-sl-error-model.h"
#include "ns3/nr-sl-mcs-controller.h"
#include "ns3/nr-sl-qos-rule.h"
#include "ns3/nr-sl-spectrum-phy.h"
#include "ns3/nr-sl-ue-mac-scheduler-default.h"
#include "ns3/nr-sl-ue-mac-scheduler.h"
#include "ns3/nr-sl-ue-mac.h"
#include "ns3/nr-sl-ue-phy.h"
#include "ns3/nr-sl-ue-rrc.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/nr-ue-mac.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/object-factory.h"
#include "ns3/object-map.h"
#include "ns3/pointer.h"
#include "ns3/simulator.h"
#include "ns3/type-id.h"
#include "ns3/uinteger.h"

#include <memory>
#include <optional>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlHelper");

NS_OBJECT_ENSURE_REGISTERED(NrSlHelper);

NrSlHelper::NrSlHelper()

{
    NS_LOG_FUNCTION(this);
    // Override default configuration of NrHelper factories
    SetUePhyTypeId(NrSlUePhy::GetTypeId());
    SetUeSpectrumTypeId(NrSlSpectrumPhy::GetTypeId());
    SetUeMacTypeId(NrSlUeMac::GetTypeId());
    SetUeBwpManagerTypeId(NrSlBwpManagerUe::GetTypeId());
    SetUeRrcTypeId(NrSlUeRrc::GetTypeId());
    SetEpcUeNasTypeId(NrSlEpcUeNas::GetTypeId());
    // Factories for the Uu BWPs of UEs installed with InstallUuPc5UeDevice()
    m_uuMacFactory.SetTypeId(NrUeMac::GetTypeId());
    m_uuPhyFactory.SetTypeId(NrUePhy::GetTypeId());
    m_uuSpectrumFactory.SetTypeId(NrSpectrumPhy::GetTypeId());
    // Some SL specific factories
    m_ueSlSchedulerFactory.SetTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    // m_mcsControllerFactory is left unset (Object::GetTypeId()) by default;
    // an MCS controller is only created when a concrete subclass is configured
    // No sidelink beamforming: a single isotropic element per UE
    SetUeAntennaAttribute("NumRows", UintegerValue(1));
    SetUeAntennaAttribute("NumColumns", UintegerValue(1));
    SetUeAntennaAttribute("AntennaElement", PointerValue(CreateObject<IsotropicAntennaModel>()));
}

NrSlHelper::~NrSlHelper()
{
    NS_LOG_FUNCTION(this);
}

TypeId
NrSlHelper::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrSlHelper")
                            .SetParent<NrHelper>()
                            .SetGroupName("nr")
                            .AddConstructor<NrSlHelper>();
    return tid;
}

void
NrSlHelper::DoDispose()
{
    NS_LOG_FUNCTION(this);
    NrHelper::DoDispose();
}

NetDeviceContainer
NrSlHelper::InstallPc5UeDevice(
    const NodeContainer& c,
    const std::vector<std::reference_wrapper<BandwidthPartInfoPtr>>& allBwps,
    const NrSlRrcSap::SidelinkPreconfigNr& preconfig)
{
    NS_LOG_FUNCTION(this << c.GetN());
    auto devices = InstallUeDevice(c, allBwps);
    PrepareUeForSidelink(devices);
    InstallNrSlPreConfiguration(devices, preconfig);
    return devices;
}

NetDeviceContainer
NrSlHelper::InstallPc5UeDevice(const NodeContainer& c,
                               Ptr<SpectrumChannel> channel,
                               double centerFrequencyHz,
                               double bandwidthHz,
                               Ptr<const NrSlPreconfigurationFactory> factory)
{
    NS_LOG_FUNCTION(this << c.GetN() << channel << centerFrequencyHz << bandwidthHz << factory);
    NS_ABORT_MSG_UNLESS(channel, "A spectrum channel must be given");
    auto bwpInfo = std::make_unique<BandwidthPartInfo>();
    bwpInfo->m_bwpId = 0;
    bwpInfo->m_centralFrequency = centerFrequencyHz;
    bwpInfo->m_lowerFrequency = centerFrequencyHz - bandwidthHz / 2;
    bwpInfo->m_higherFrequency = centerFrequencyHz + bandwidthHz / 2;
    bwpInfo->m_channelBandwidth = bandwidthHz;
    bwpInfo->SetChannel(channel);
    if (!factory)
    {
        factory = CreateObject<NrSlPreconfigurationFactory>();
    }
    auto preconfig = factory->Create(*bwpInfo);
    BandwidthPartInfoPtrVector allBwps;
    allBwps.emplace_back(bwpInfo);
    return InstallPc5UeDevice(c, allBwps, preconfig);
}

NetDeviceContainer
NrSlHelper::InstallUuPc5UeDevice(
    const NodeContainer& c,
    const std::vector<std::reference_wrapper<BandwidthPartInfoPtr>>& allBwps,
    const std::set<uint8_t>& pc5BwpIds,
    const NrSlRrcSap::SidelinkPreconfigNr& preconfig)
{
    NS_LOG_FUNCTION(this << c.GetN());
    auto devices = InstallUuPc5UeDevice(c, allBwps, pc5BwpIds);
    PrepareUeForSidelink(devices);
    InstallNrSlPreConfiguration(devices, preconfig);
    return devices;
}

NetDeviceContainer
NrSlHelper::InstallUuPc5UeDevice(
    const NodeContainer& c,
    const std::vector<std::reference_wrapper<BandwidthPartInfoPtr>>& allBwps,
    const std::set<uint8_t>& pc5BwpIds)
{
    NS_LOG_FUNCTION(this);
    NS_ABORT_MSG_IF(pc5BwpIds.empty(), "At least one PC5 BWP id must be given");
    NS_ABORT_MSG_IF(*pc5BwpIds.rbegin() >= allBwps.size(),
                    "PC5 BWP id " << +*pc5BwpIds.rbegin() << " is not a valid index of allBwps");
    m_pc5BwpIds = pc5BwpIds;
    auto devices = InstallUeDevice(c, allBwps);
    m_pc5BwpIds.reset();
    return devices;
}

void
NrSlHelper::SetPc5MacAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this);
    SetUeMacAttribute(n, v);
}

void
NrSlHelper::SetPc5PhyAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this);
    SetUePhyAttribute(n, v);
}

void
NrSlHelper::SetPc5SpectrumAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this);
    SetUeSpectrumAttribute(n, v);
}

void
NrSlHelper::SetUuMacAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this);
    m_uuMacFactory.Set(n, v);
}

void
NrSlHelper::SetUuPhyAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this);
    m_uuPhyFactory.Set(n, v);
}

void
NrSlHelper::SetUuSpectrumAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this);
    m_uuSpectrumFactory.Set(n, v);
}

bool
NrSlHelper::IsUuBwp(uint8_t bwpId) const
{
    return m_pc5BwpIds.has_value() && !m_pc5BwpIds->contains(bwpId);
}

ObjectFactory
NrSlHelper::GetUeMacFactory(uint8_t bwpId) const
{
    NS_LOG_FUNCTION(this << +bwpId);
    return IsUuBwp(bwpId) ? m_uuMacFactory : NrHelper::GetUeMacFactory(bwpId);
}

ObjectFactory
NrSlHelper::GetUePhyFactory(uint8_t bwpId) const
{
    NS_LOG_FUNCTION(this << +bwpId);
    return IsUuBwp(bwpId) ? m_uuPhyFactory : NrHelper::GetUePhyFactory(bwpId);
}

ObjectFactory
NrSlHelper::GetUeSpectrumFactory(uint8_t bwpId) const
{
    NS_LOG_FUNCTION(this << +bwpId);
    return IsUuBwp(bwpId) ? m_uuSpectrumFactory : NrHelper::GetUeSpectrumFactory(bwpId);
}

void
NrSlHelper::ActivateNrSlBearer(Time activationTime,
                               NetDeviceContainer ues,
                               const Ptr<NrSlQosRule> rule)
{
    NS_LOG_FUNCTION(this << activationTime.As(Time::S) << ues.GetN()
                         << rule->GetSidelinkInfo().m_dstL2Id << rule->GetSidelinkInfo().m_lcId);
    Simulator::Schedule(activationTime, &NrSlHelper::DoActivateNrSlBearer, this, ues, rule);
}

void
NrSlHelper::DoActivateNrSlBearer(NetDeviceContainer ues, const Ptr<NrSlQosRule> rule)
{
    NS_LOG_FUNCTION(this << ues.GetN() << rule);
    for (auto i = ues.Begin(); i != ues.End(); ++i)
    {
        NS_LOG_DEBUG("Activating SL bearer on "
                     << (*i)->GetNode()->GetId() << " at " << Simulator::Now().As(Time::S)
                     << " destination L2 id " << rule->GetSidelinkInfo().m_dstL2Id << " LC id "
                     << +rule->GetSidelinkInfo().m_lcId);
        ActivateNrSlBearerForUe(*i, Create<NrSlQosRule>(rule));
    }
}

void
NrSlHelper::PrepareUeForSidelink(NetDeviceContainer c)
{
    NS_LOG_FUNCTION(this);
    for (auto i = c.Begin(); i != c.End(); ++i)
    {
        Ptr<NetDevice> netDev = *i;
        Ptr<NrUeNetDevice> nrUeDev = netDev->GetObject<NrUeNetDevice>();
        PrepareSingleUeForSidelink(nrUeDev);
    }
}

void
NrSlHelper::PrepareSingleUeForSidelink(Ptr<NrUeNetDevice> nrUeDev)
{
    NS_LOG_FUNCTION(this);

    // The sidelink BWPs are those with a sidelink MAC
    std::set<uint8_t> slBwpIds;
    for (uint32_t bwpId = 0; bwpId < nrUeDev->GetCcMapSize(); ++bwpId)
    {
        if (nrUeDev->GetMac(bwpId)->GetObject<NrSlUeMac>())
        {
            slBwpIds.insert(static_cast<uint8_t>(bwpId));
        }
    }
    NS_ABORT_MSG_IF(slBwpIds.empty(),
                    "UE on node " << nrUeDev->GetNode()->GetId() << " has no sidelink BWP");

    Ptr<NrSlUeRrc> nrSlUeRrc = nrUeDev->GetRrc()->GetObject<NrSlUeRrc>();
    NS_ASSERT_MSG(nrSlUeRrc, "Error, NrUeRrc object is not of type NrSlUeRrc");
    nrSlUeRrc->SetNrSlEnabled(true);

    Ptr<NrSlEpcUeNas> nrSlEpcUeNas = nrUeDev->GetNas()->GetObject<NrSlEpcUeNas>();
    NS_ASSERT_MSG(nrSlEpcUeNas, "Error, NrEpcUeNas object is not of type NrSlEpcUeNas");
    nrSlEpcUeNas->SetNrSlAsSapProvider(nrSlUeRrc->GetNrSlAsSapProvider());
    nrSlUeRrc->SetNrSlAsSapUser(nrSlEpcUeNas->GetNrSlAsSapUser());

    // SL BWP manager configuration
    Ptr<NrSlBwpManagerUe> slBwpManager = DynamicCast<NrSlBwpManagerUe>(nrUeDev->GetBwpManager());
    slBwpManager->SetNrSlUeBwpmRrcSapUser(nrSlUeRrc->GetNrSlUeBwpmRrcSapUser());
    nrSlUeRrc->SetNrSlUeBwpmRrcSapProvider(slBwpManager->GetNrSlUeBwpmRrcSapProvider());

    nrSlUeRrc->SetNrSlMacSapProvider(slBwpManager->GetNrSlMacSapProviderFromBwpm());

    // Error model and UE MAC AMC
    // Retrieve the CC map from the device so we can set the SL scheduler
    std::map<uint8_t, Ptr<BandwidthPartUe>> ccMap = nrUeDev->GetCcMap();

    for (const auto& itBwps : slBwpIds)
    {
        auto nrSlUeMac = nrUeDev->GetMac(itBwps)->GetObject<NrSlUeMac>();
        NS_LOG_INFO("Installation of SL components on node " << nrUeDev->GetNode()->GetId()
                                                             << " bwpId " << +itBwps);
        nrSlUeRrc->StoreSlBwp(itBwps,
                              ccMap.at(itBwps)->GetArfcn(),
                              ccMap.at(itBwps)->GetUlBandwidth());
        // SAPs between the RRC and the NR UE MAC
        nrSlUeRrc->SetNrSlUeCmacSapProvider(itBwps, nrSlUeMac->GetNrSlUeCmacSapProvider());
        nrSlUeMac->SetNrSlUeCmacSapUser(nrSlUeRrc->GetNrSlUeCmacSapUser());
        // SAPs between the RRC and the NR UE PHY
        auto nrSlUePhy = nrUeDev->GetPhy(itBwps)->GetObject<NrSlUePhy>();
        NS_ASSERT_MSG(nrSlUePhy, "No NrSlUePhy found");
        nrSlUePhy->SetNrSlUeCphySapUser(nrSlUeRrc->GetNrSlUeCphySapUser());
        nrSlUeRrc->SetNrSlUeCphySapProvider(itBwps, nrSlUePhy->GetNrSlUeCphySapProvider());
        // NR SL UE MAC scheduler
        Ptr<NrSlUeMacScheduler> sched = m_ueSlSchedulerFactory.Create<NrSlUeMacScheduler>();
        NS_ABORT_MSG_IF(sched == nullptr, "sched is null");
        // Connect NrSlUeMac and NrSlUeMacScheduler
        sched->SetNrSlUeMac(nrSlUeMac);
        nrSlUeMac->SetAttribute("NrSlUeMacScheduler", PointerValue(sched));
        if (m_mcsControllerFactory.IsTypeIdSet())
        {
            auto defaultSched = sched->GetObject<NrSlUeMacSchedulerDefault>();
            NS_ABORT_MSG_UNLESS(defaultSched,
                                "MCS controller " << m_mcsControllerFactory.GetTypeId().GetName()
                                                  << " requires a scheduler derived from "
                                                     "NrSlUeMacSchedulerDefault, not "
                                                  << sched->GetInstanceTypeId().GetName());
            Ptr<NrSlMcsController> controller = m_mcsControllerFactory.Create<NrSlMcsController>();
            NS_ABORT_MSG_IF(!controller, "Failed to create an MCS controller");
            // Connect NrSlUeMac and NrSlMcsController
            controller->SetNrSlUeMac(nrSlUeMac);
            controller->SetNrSlUeMacScheduler(defaultSched);
            defaultSched->SetAttribute("McsController", PointerValue(controller));
        }
        // Set AMC in the NR SL UE MAC scheduler
        Ptr<NrSlUeMacScheduler> schedNs3 = sched->GetObject<NrSlUeMacScheduler>();
        // SAPs between MAC and PHY
        nrSlUePhy->SetNrSlUePhySapUser(nrSlUeMac->GetNrSlUePhySapUser());
        nrSlUeMac->SetNrSlUePhySapProvider(nrSlUePhy->GetNrSlUePhySapProvider());
        Ptr<NrSlSpectrumPhy> spectrumPhy =
            nrSlUePhy->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
        NS_ASSERT_MSG(spectrumPhy, "Did not find NrSlSpectrumPhy object");
        if (!m_slErrorModelAttributes.empty())
        {
            ObjectFactory errorModelFactory;
            errorModelFactory.SetTypeId(spectrumPhy->GetSlErrorModel()->GetInstanceTypeId());
            for (const auto& [name, value] : m_slErrorModelAttributes)
            {
                errorModelFactory.Set(name, *value);
            }
            spectrumPhy->SetSlErrorModel(errorModelFactory.Create<NrSlErrorModel>());
        }
        // Set SL chunk processor
        Ptr<NrSlChunkProcessor> pSlSinr = Create<NrSlChunkProcessor>();
        pSlSinr->AddCallback(MakeCallback(&NrSlSpectrumPhy::UpdateSlSinrPerceived, spectrumPhy));
        spectrumPhy->AddSlSinrChunkProcessor(pSlSinr);
        Ptr<NrSlChunkProcessor> pSlSignal = Create<NrSlChunkProcessor>();
        pSlSignal->AddCallback(
            MakeCallback(&NrSlSpectrumPhy::UpdateSlSignalPerceived, spectrumPhy));
        spectrumPhy->AddSlSignalChunkProcessor(pSlSignal);

        std::function<void(const Ptr<Packet>&, const SpectrumValue&)> pscchPhyPduCallback;
        pscchPhyPduCallback = std::bind(&NrSlUePhy::PhyPscchPduReceived,
                                        nrSlUePhy,
                                        std::placeholders::_1,
                                        std::placeholders::_2);
        spectrumPhy->SetNrPhyRxPscchEndOkCallback(pscchPhyPduCallback);

        std::function<void(const Ptr<PacketBurst>&, const SpectrumValue&)> psschPhyPduOkCallback;
        psschPhyPduOkCallback = std::bind(&NrSlUePhy::PhyPsschPduReceived,
                                          nrSlUePhy,
                                          std::placeholders::_1,
                                          std::placeholders::_2);
        spectrumPhy->SetNrPhyRxPsschEndOkCallback(psschPhyPduOkCallback);

        std::function<void(uint32_t, SlHarqInfo)> psfchCallback;
        psfchCallback = std::bind(&NrSlUePhy::PhyPsfchReceived,
                                  nrSlUePhy,
                                  std::placeholders::_1,
                                  std::placeholders::_2);
        spectrumPhy->SetNrPhyRxSlPsfchCallback(psfchCallback);

        spectrumPhy->SetPhySlHarqFeedbackCallback(
            MakeCallback(&NrSlUePhy::EnqueueSlHarqFeedback, nrSlUePhy));

        // Set the SAP of NR UE MAC in SL BWP manager
        bool bwpmTest =
            slBwpManager->SetNrSlMacSapProviders(itBwps, nrSlUeMac->GetNrSlMacSapProvider());

        if (!bwpmTest)
        {
            NS_FATAL_ERROR("Error in SetNrSlMacSapProviders");
        }
    }

    // Since now all the BWP for SL are configured, we can configure src L2 id
    // for only SL BWP (s) (see NrUeRrc::DoSetSourceL2Id)
    uint64_t imsi = nrSlUeRrc->GetImsi();
    nrSlUeRrc->SetSourceL2Id(
        static_cast<uint32_t>(imsi & 0xFFFFFF)); // use lower 24 bits of IMSI as source

    nrSlUeRrc->SetNrSlBwpIdContainerInBwpm();
}

void
NrSlHelper::InstallNrSlPreConfiguration(NetDeviceContainer c,
                                        const NrSlRrcSap::SidelinkPreconfigNr preConfig)
{
    NS_LOG_FUNCTION(this);
    for (auto i = c.Begin(); i != c.End(); ++i)
    {
        Ptr<NrUeNetDevice> nrUeDev = (*i)->GetObject<NrUeNetDevice>();
        nrUeDev->GetRrc()->GetObject<NrSlUeRrc>()->SetNrSlPreconfiguration(preConfig);
    }
}

void
NrSlHelper::SetSlErrorModelTypeId(const TypeId& typeId)
{
    NS_LOG_FUNCTION(this << typeId.GetName());
    SetPc5SpectrumAttribute("SlErrorModelType", TypeIdValue(typeId));
}

void
NrSlHelper::SetSlErrorModelAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this << n);
    m_slErrorModelAttributes.emplace_back(n, v.Copy());
}

void
NrSlHelper::SetSlSchedulerTypeId(const TypeId& typeId)
{
    NS_LOG_FUNCTION(this << typeId.GetName());
    m_ueSlSchedulerFactory.SetTypeId(typeId);
}

void
NrSlHelper::SetSlSchedulerAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this << n);
    m_ueSlSchedulerFactory.Set(n, v);
}

void
NrSlHelper::SetSlMcsControllerTypeId(const TypeId& typeId)
{
    NS_LOG_FUNCTION(this << typeId.GetName());
    m_mcsControllerFactory.SetTypeId(typeId);
}

void
NrSlHelper::SetSlMcsControllerAttribute(const std::string& n, const AttributeValue& v)
{
    NS_LOG_FUNCTION(this << n);
    NS_ABORT_MSG_UNLESS(m_mcsControllerFactory.IsTypeIdSet(),
                        "Call SetSlMcsControllerTypeId() before SetSlMcsControllerAttribute("
                            << n << ")");
    m_mcsControllerFactory.Set(n, v);
}

uint8_t
NrSlHelper::GetPc5BwpId(const Ptr<NetDevice>& ueDevice)
{
    NS_ABORT_MSG_UNLESS(ueDevice, "No UE device given");
    auto nrUeDev = ueDevice->GetObject<NrUeNetDevice>();
    NS_ABORT_MSG_UNLESS(nrUeDev,
                        "Device " << ueDevice->GetInstanceTypeId().GetName()
                                  << " is not an NrUeNetDevice");
    std::optional<uint8_t> pc5BwpId;
    for (uint32_t bwpId = 0; bwpId < nrUeDev->GetCcMapSize(); ++bwpId)
    {
        if (nrUeDev->GetMac(bwpId)->GetObject<NrSlUeMac>())
        {
            NS_ABORT_MSG_IF(pc5BwpId,
                            "UE on node " << ueDevice->GetNode()->GetId()
                                          << " has more than one PC5 bandwidth part");
            pc5BwpId = static_cast<uint8_t>(bwpId);
        }
    }
    NS_ABORT_MSG_UNLESS(pc5BwpId,
                        "UE on node " << ueDevice->GetNode()->GetId()
                                      << " has no PC5 bandwidth part");
    return *pc5BwpId;
}

Ptr<NrSlUeMac>
NrSlHelper::GetPc5Mac(const Ptr<NetDevice>& ueDevice)
{
    auto bwpId = GetPc5BwpId(ueDevice);
    return ueDevice->GetObject<NrUeNetDevice>()->GetMac(bwpId)->GetObject<NrSlUeMac>();
}

Ptr<NrSlUePhy>
NrSlHelper::GetPc5Phy(const Ptr<NetDevice>& ueDevice)
{
    auto bwpId = GetPc5BwpId(ueDevice);
    return ueDevice->GetObject<NrUeNetDevice>()->GetPhy(bwpId)->GetObject<NrSlUePhy>();
}

Ptr<NrSlUeMacScheduler>
NrSlHelper::GetSlScheduler(const Ptr<NetDevice>& ueDevice)
{
    PointerValue scheduler;
    GetPc5Mac(ueDevice)->GetAttribute("NrSlUeMacScheduler", scheduler);
    return scheduler.Get<NrSlUeMacScheduler>();
}

Ptr<NrSlMcsController>
NrSlHelper::GetSlMcsController(const Ptr<NetDevice>& ueDevice)
{
    auto scheduler = GetSlScheduler(ueDevice);
    if (!scheduler || !scheduler->GetObject<NrSlUeMacSchedulerDefault>())
    {
        return nullptr;
    }
    PointerValue controller;
    scheduler->GetAttribute("McsController", controller);
    return controller.Get<NrSlMcsController>();
}

void
NrSlHelper::ActivateNrSlBearerForUe(const Ptr<NetDevice>& ueDevice,
                                    const Ptr<NrSlQosRule>& slRule) const
{
    Ptr<NrUeNetDevice> nrUeNetDevice = ueDevice->GetObject<NrUeNetDevice>();
    if (nrUeNetDevice)
    {
        auto nrSlEpcUeNas = nrUeNetDevice->GetNas()->GetObject<NrSlEpcUeNas>();
        NS_ASSERT_MSG(nrSlEpcUeNas, "NrSlEpcUeNas not found");
        Simulator::ScheduleWithContext(ueDevice->GetNode()->GetId(),
                                       Time(),
                                       &NrSlEpcUeNas::ActivateNrSlBearer,
                                       nrSlEpcUeNas,
                                       slRule);
    }
    else
    {
        NS_FATAL_ERROR("Invalid device type: " << ueDevice->GetTypeId().GetName());
    }
}

} // namespace ns3
