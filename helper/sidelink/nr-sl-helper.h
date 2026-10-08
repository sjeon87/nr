// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#ifndef NR_SL_HELPER_H
#define NR_SL_HELPER_H

#include "ns3/net-device-container.h"
#include "ns3/nr-export.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-sl-rrc-sap.h"
#include "ns3/object.h"

#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace ns3
{

class NrUeNetDevice;
class NrSlMcsController;
class NrSlPreconfigurationFactory;
class NrSlQosRule;
class NrSlUeMac;
class NrSlUeMacScheduler;
class NrSlUePhy;

/**
 * @brief Helper class to install and configure NR sidelink on UEs
 *
 * UEs installed with InstallPc5UeDevice() use sidelink (PC5) MAC, PHY and
 * spectrum PHY types on all bandwidth parts.  UEs installed with
 * InstallUuPc5UeDevice() use them on the given PC5 bandwidth parts, and use
 * NrUeMac, NrUePhy and NrSpectrumPhy on the other (Uu) bandwidth parts.  Both
 * install methods return UEs that are ready for sidelink: their protocol
 * stack is connected and the sidelink preconfiguration is applied.
 *
 * As with NrHelper, the Set...() methods apply to the UEs installed after
 * them.  The PC5 MAC, PHY and spectrum PHY are configured with
 * SetPc5MacAttribute(), SetPc5PhyAttribute() and SetPc5SpectrumAttribute();
 * the Uu ones with SetUuMacAttribute(), SetUuPhyAttribute() and
 * SetUuSpectrumAttribute().  The corresponding NrHelper::SetUe...Attribute()
 * and NrHelper::SetUe...TypeId() methods are not available on this class,
 * nor is NrHelper::InstallUeDevice().
 *
 * The constructor sets the UE antenna to a single isotropic element
 * (NrHelper::SetUeAntennaAttribute() with NumRows 1, NumColumns 1 and an
 * IsotropicAntennaModel AntennaElement), since the sidelink model does not
 * use beamforming.  A script that wants an antenna array, for example on
 * the Uu bandwidth parts, sets these attributes before the install.
 *
 * The objects of an installed UE are reached with GetPc5Mac(), GetPc5Phy(),
 * GetSlScheduler() and GetSlMcsController().
 */
class NR_EXPORT NrSlHelper : public NrHelper
{
  public:
    /**
     * @brief Constructor
     */
    NrSlHelper();
    /**
     * @brief Destructor
     */
    ~NrSlHelper() override;
    /**
     * @brief \c GetTypeId, inherited from Object
     *
     * @returns The \c TypeId
     */
    static TypeId GetTypeId();

    /**
     * @brief Install sidelink UEs on the given bandwidth parts
     *
     * All bandwidth parts are installed with the sidelink MAC, PHY and
     * spectrum PHY configured by the SetPc5...Attribute() methods.  The UEs
     * are then prepared for sidelink and given the preconfiguration, whose
     * sidelink BWP must be one of allBwps (see
     * NrSlUeRrc::SetNrSlPreconfiguration()).
     *
     * @param c Node container with the UEs
     * @param allBwps The spectrum configuration that comes from CcBwpHelper
     * @param preconfig The sidelink preconfiguration, for example from
     *        NrSlPreconfigurationFactory::Create()
     * @return a NetDeviceContainer with the net devices that have been installed
     */
    NetDeviceContainer InstallPc5UeDevice(
        const NodeContainer& c,
        const std::vector<std::reference_wrapper<BandwidthPartInfoPtr>>& allBwps,
        const NrSlRrcSap::SidelinkPreconfigNr& preconfig);
    /**
     * @brief Install sidelink UEs on a single carrier with one bandwidth part
     *
     * Builds one bandwidth part of the given center frequency and bandwidth
     * on the given channel, and installs the UEs on it with the
     * preconfiguration that the factory creates for it.  The settings of this
     * helper are not changed.
     *
     * @param c Node container with the UEs
     * @param channel The spectrum channel of the bandwidth part
     * @param centerFrequencyHz The center frequency of the bandwidth part (Hz)
     * @param bandwidthHz The bandwidth of the bandwidth part (Hz)
     * @param factory The preconfiguration factory, or nullptr to use one with
     *        default attribute values
     * @return a NetDeviceContainer with the net devices that have been installed
     */
    NetDeviceContainer InstallPc5UeDevice(const NodeContainer& c,
                                          Ptr<SpectrumChannel> channel,
                                          double centerFrequencyHz,
                                          double bandwidthHz,
                                          Ptr<const NrSlPreconfigurationFactory> factory);
    /**
     * @brief Install sidelink UEs with both Uu and PC5 bandwidth parts
     *
     * The bandwidth parts whose index is in pc5BwpIds are installed with the
     * sidelink MAC, PHY and spectrum PHY configured by the SetPc5...Attribute()
     * methods; the other bandwidth parts are installed with NrUeMac, NrUePhy and
     * NrSpectrumPhy configured by the SetUu...Attribute() methods.  The UEs are
     * then prepared for sidelink and given the preconfiguration, as for
     * InstallPc5UeDevice().
     *
     * @param c Node container with the UEs
     * @param allBwps The spectrum configuration that comes from CcBwpHelper
     * @param pc5BwpIds The indices, within allBwps, of the PC5 bandwidth parts
     * @param preconfig The sidelink preconfiguration
     * @return a NetDeviceContainer with the net devices that have been installed
     */
    NetDeviceContainer InstallUuPc5UeDevice(
        const NodeContainer& c,
        const std::vector<std::reference_wrapper<BandwidthPartInfoPtr>>& allBwps,
        const std::set<uint8_t>& pc5BwpIds,
        const NrSlRrcSap::SidelinkPreconfigNr& preconfig);
    /**
     * @brief Set an attribute for the PC5 (sidelink) UE MAC, before it is created
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetPc5MacAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Set an attribute for the PC5 (sidelink) UE PHY, before it is created
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetPc5PhyAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Set an attribute for the PC5 (sidelink) UE spectrum PHY, before it is created
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetPc5SpectrumAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Set an attribute for the Uu UE MAC of UEs installed with
     *        InstallUuPc5UeDevice(), before it is created
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetUuMacAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Set an attribute for the Uu UE PHY of UEs installed with
     *        InstallUuPc5UeDevice(), before it is created
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetUuPhyAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Set an attribute for the Uu UE spectrum PHY of UEs installed with
     *        InstallUuPc5UeDevice(), before it is created
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetUuSpectrumAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Schedule the activation of a NR sidelink bearer
     *
     * @param activationTime The time to setup the sidelink bearer
     * @param ues The list of UEs where the bearer must be activated
     * @param rule The QoS rule for the bearer (i.e. multicast address and group)
     */
    void ActivateNrSlBearer(Time activationTime,
                            NetDeviceContainer ues,
                            const Ptr<NrSlQosRule> rule);
    /**
     * @brief Set the SL error model TypeId
     *
     * Sets the NrSlSpectrumPhy::SlErrorModelType attribute of the PC5 spectrum
     * PHY; equivalent to SetPc5SpectrumAttribute("SlErrorModelType", ...).
     * Applies to the UEs installed after the call.
     *
     * @param typeId The SL error model type (a subclass of NrSlErrorModel)
     */
    void SetSlErrorModelTypeId(const TypeId& typeId);
    /**
     * @brief Set an attribute of the sidelink error model of the UEs installed later
     *
     * The attribute is set on the error model of the PC5 spectrum PHY, whose
     * type is set by SetSlErrorModelTypeId() or by the
     * NrSlSpectrumPhy::SlErrorModelType attribute.  The install aborts if that
     * type has no attribute of this name.
     *
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetSlErrorModelAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Set the type of the sidelink scheduler of the UEs installed later
     * @param typeId The scheduler type (a subclass of NrSlUeMacScheduler);
     *        the default is NrSlUeMacSchedulerDefault
     */
    void SetSlSchedulerTypeId(const TypeId& typeId);
    /**
     * @brief Set an attribute of the sidelink scheduler of the UEs installed later
     *
     * Call it after SetSlSchedulerTypeId(), if that is called.
     *
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetSlSchedulerAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Set the type of the MCS controller of the UEs installed later
     *
     * By default no MCS controller is installed.  An MCS controller requires
     * a scheduler derived from NrSlUeMacSchedulerDefault; the install aborts
     * otherwise.
     *
     * @param typeId The MCS controller type (a subclass of NrSlMcsController)
     */
    void SetSlMcsControllerTypeId(const TypeId& typeId);
    /**
     * @brief Set an attribute of the MCS controller of the UEs installed later
     *
     * Call it after SetSlMcsControllerTypeId().
     *
     * @param n The attribute name
     * @param v The attribute value
     */
    void SetSlMcsControllerAttribute(const std::string& n, const AttributeValue& v);
    /**
     * @brief Get the sidelink MAC of a UE
     * @param ueDevice A UE device with exactly one PC5 bandwidth part
     * @return The MAC of the PC5 bandwidth part
     */
    static Ptr<NrSlUeMac> GetPc5Mac(const Ptr<NetDevice>& ueDevice);
    /**
     * @brief Get the sidelink PHY of a UE
     * @param ueDevice A UE device with exactly one PC5 bandwidth part
     * @return The PHY of the PC5 bandwidth part
     */
    static Ptr<NrSlUePhy> GetPc5Phy(const Ptr<NetDevice>& ueDevice);
    /**
     * @brief Get the sidelink scheduler of a UE
     * @param ueDevice A UE device with exactly one PC5 bandwidth part
     * @return The scheduler of the PC5 MAC
     */
    static Ptr<NrSlUeMacScheduler> GetSlScheduler(const Ptr<NetDevice>& ueDevice);
    /**
     * @brief Get the MCS controller of a UE
     * @param ueDevice A UE device with exactly one PC5 bandwidth part
     * @return The MCS controller of the scheduler, or nullptr if there is none
     */
    static Ptr<NrSlMcsController> GetSlMcsController(const Ptr<NetDevice>& ueDevice);

  protected:
    /**
     * @brief \c DoDispose method inherited from \c Object
     */
    void DoDispose() override;

    ObjectFactory GetUeMacFactory(uint8_t bwpId) const override;
    ObjectFactory GetUePhyFactory(uint8_t bwpId) const override;
    ObjectFactory GetUeSpectrumFactory(uint8_t bwpId) const override;

  private:
    // Replaced by the SetPc5...() and SetUu...() methods
    using NrHelper::SetUeMacAttribute;
    using NrHelper::SetUeMacTypeId;
    using NrHelper::SetUePhyAttribute;
    using NrHelper::SetUePhyTypeId;
    using NrHelper::SetUeSpectrumAttribute;
    using NrHelper::SetUeSpectrumTypeId;
    // Replaced by InstallPc5UeDevice() and InstallUuPc5UeDevice(), which also
    // prepare the UEs for sidelink and give them the preconfiguration
    using NrHelper::InstallUeDevice;

    /**
     * @brief Install UEs with both Uu and PC5 bandwidth parts
     *
     * The bandwidth parts whose index is in pc5BwpIds are installed with the
     * sidelink MAC, PHY and spectrum PHY configured by the SetPc5...Attribute()
     * methods; the other bandwidth parts are installed with NrUeMac, NrUePhy and
     * NrSpectrumPhy configured by the SetUu...Attribute() methods.  The other UE
     * components are the same as for InstallUeDevice().  The UEs are not yet
     * prepared for sidelink (see PrepareUeForSidelink()).
     *
     * @param c Node container with the UEs
     * @param allBwps The spectrum configuration that comes from CcBwpHelper
     * @param pc5BwpIds The indices, within allBwps, of the PC5 bandwidth parts
     * @return a NetDeviceContainer with the net devices that have been installed
     */
    NetDeviceContainer InstallUuPc5UeDevice(
        const NodeContainer& c,
        const std::vector<std::reference_wrapper<BandwidthPartInfoPtr>>& allBwps,
        const std::set<uint8_t>& pc5BwpIds);
    /**
     * @brief Prepare UEs for sidelink
     *
     * The sidelink (PC5) bandwidth parts of each UE are those with a sidelink
     * MAC: all bandwidth parts of a UE installed with InstallPc5UeDevice(),
     * and the given PC5 bandwidth parts of a UE installed with
     * InstallUuPc5UeDevice().  It is an error for a UE to have none.
     *
     * @param c The \c NetDeviceContainer
     */
    void PrepareUeForSidelink(NetDeviceContainer c);

    /**
     * @brief Install NR sidelink pre-configuration in the UEs expected to use
     *        sidelink.
     *
     * Each UE RRC applies the pre-configuration (see
     * NrSlUeRrc::SetNrSlPreconfiguration()): it is used on the sidelink
     * bandwidth part whose center frequency matches slCenterFrequency,
     * whatever the index of that bandwidth part in the UE, so one
     * pre-configuration serves UEs with different bandwidth part layouts.
     * PrepareUeForSidelink() must be called first.
     *
     * @param c The \c NetDeviceContainer
     * @param preConfig The <tt> struct NrSlRrcSap::SidelinkPreconfigNr </tt>
     */
    void InstallNrSlPreConfiguration(NetDeviceContainer c,
                                     const NrSlRrcSap::SidelinkPreconfigNr preConfig);
    /**
     * @brief Activation of a sidelink bearer
     *
     * @param ues The list of UEs where the bearer must be activated
     * @param rule The QoS rule for the bearer (i.e. multicast address and group)
     */
    void DoActivateNrSlBearer(NetDeviceContainer ues, const Ptr<NrSlQosRule> rule);
    /**
     * @brief Activate NR sidelink bearer
     *
     * @param ueDevice The device of the UE
     * @param slRule The sidelink QoS rule for the new bearer
     */
    void ActivateNrSlBearerForUe(const Ptr<NetDevice>& ueDevice,
                                 const Ptr<NrSlQosRule>& slRule) const;

    /**
     * @brief Whether a bandwidth part uses the Uu factories
     * @param bwpId the index of the bandwidth part within the UE device
     * @return true during InstallUuPc5UeDevice() for a bandwidth part not in the PC5 set
     */
    bool IsUuBwp(uint8_t bwpId) const;

    /**
     * @brief Get the index of the PC5 bandwidth part of a UE
     *
     * Aborts if the device is not an NrUeNetDevice or does not have exactly
     * one PC5 bandwidth part.
     *
     * @param ueDevice The UE device
     * @return The index of the bandwidth part with a sidelink MAC
     */
    static uint8_t GetPc5BwpId(const Ptr<NetDevice>& ueDevice);

    /**
     * @brief Prepare a single UE for sidelink (see PrepareUeForSidelink())
     *
     * @param nrUeDev The Ptr to NR Ue netdevice
     */
    void PrepareSingleUeForSidelink(Ptr<NrUeNetDevice> nrUeDev);

    ObjectFactory m_ueSlSchedulerFactory; //!< UE SL scheduler Object factory
    ObjectFactory m_mcsControllerFactory; //!< MCS controller factory
    /// Attributes of SetSlErrorModelAttribute(), for the error models of the
    /// UEs prepared later
    std::vector<std::pair<std::string, Ptr<AttributeValue>>> m_slErrorModelAttributes;
    ObjectFactory m_uuMacFactory;      //!< UE MAC factory for Uu BWPs
    ObjectFactory m_uuPhyFactory;      //!< UE PHY factory for Uu BWPs
    ObjectFactory m_uuSpectrumFactory; //!< UE spectrum PHY factory for Uu BWPs
    /// PC5 BWP ids of the InstallUuPc5UeDevice() call in progress, if any
    std::optional<std::set<uint8_t>> m_pc5BwpIds;
};

} // namespace ns3

#endif /* NR_SL_HELPER_H */
