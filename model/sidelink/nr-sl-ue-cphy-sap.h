/*
 *   Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
 *
 *   SPDX-License-Identifier: GPL-2.0-only AND NIST-Software
 *
 *
 *
 */

#ifndef NR_SL_UE_CPHY_SAP_H
#define NR_SL_UE_CPHY_SAP_H

#include "nr-sl-rrc-sap.h"

#include "ns3/nr-export.h"
#include "ns3/ptr.h"
#include "ns3/simulator.h"

#include <stdint.h>
#include <string>

namespace ns3
{

class NrSlCommResourcePool;

/**
 * @ingroup nr
 *
 * Service Access Point (SAP) offered by the UE PHY to the UE RRC
 * for control purposes of NR Sidelink
 *
 * This is the PHY SAP Provider, i.e., the part of the SAP that contains
 * the PHY methods called by the RRC
 */
class NR_EXPORT NrSlUeCphySapProvider
{
  public:
    /**
     * @brief Destructor
     */
    virtual ~NrSlUeCphySapProvider();

    /**
     * @brief Configure the PHY of the sidelink bandwidth part
     *
     * Sets the numerology, symbols per slot, channel bandwidth, RBs per RBG
     * and TDD pattern from the sidelink preconfiguration.
     *
     * @param bwp The BWP information element of SL-BWP-Generic
     * @param tddPattern The TDD pattern of the sidelink carrier
     */
    virtual void ConfigureSlBwp(const NrSlRrcSap::Bwp& bwp, const std::string& tddPattern) = 0;

    // Sidelink Communication
    /**
     * @brief Add NR Sidelink communication transmission pool
     *
     * Adds transmission pool for NR Sidelink communication
     *
     * @param txPool The pointer to the NrSlCommResourcePool
     */
    virtual void AddNrSlCommTxPool(Ptr<const NrSlCommResourcePool> txPool) = 0;
    /**
     * @brief Add NR Sidelink communication reception pool
     *
     * Adds reception pool for NR Sidelink communication
     *
     * @param rxPool The pointer to the NrSlCommResourcePool
     */
    virtual void AddNrSlCommRxPool(Ptr<const NrSlCommResourcePool> rxPool) = 0;
    /**
     * @brief Ask the PHY the bandwidth in RBs
     *
     * @return the bandwidth in RBs
     */
    virtual uint32_t GetBwInRbs() const = 0;
    /**
     * @brief Ask the PHY to enable the SD-RSRP measurements
     */
    virtual void EnableUeSdRsrpMeasurements() = 0;
    /**
     * @brief Ask the PHY to disable the SD-RSRP measurements
     */
    virtual void DisableUeSdRsrpMeasurements() = 0;
    /**
     * @brief Ask the PHY to enable the SL-RSRP measurements
     */
    virtual void EnableUeSlRsrpMeasurements() = 0;
    /**
     * @brief Ask the PHY to disable the SL-RSRP measurements
     */
    virtual void DisableUeSlRsrpMeasurements() = 0;
};

/**
 * @ingroup nr
 *
 * Template for the implementation of the NrSlUeCphySapProvider as a member
 * of an owner class of type C to which all methods are forwarded.
 *
 * Usually, methods are forwarded to UE PHY class, which are called by UE RRC
 * to perform NR Sidelink.
 *
 */
template <class C>
class MemberNrSlUeCphySapProvider : public NrSlUeCphySapProvider
{
  public:
    /**
     * @brief Constructor
     *
     * @param owner The owner class
     */
    MemberNrSlUeCphySapProvider(C* owner);
    MemberNrSlUeCphySapProvider() = delete;

    // methods inherited from NrSlUeCphySapProvider go here
    void ConfigureSlBwp(const NrSlRrcSap::Bwp& bwp, const std::string& tddPattern) override;
    // NR Sidelink communication
    void AddNrSlCommTxPool(Ptr<const NrSlCommResourcePool> txPool) override;
    void AddNrSlCommRxPool(Ptr<const NrSlCommResourcePool> rxPool) override;
    uint32_t GetBwInRbs() const override;
    void EnableUeSdRsrpMeasurements() override;
    void DisableUeSdRsrpMeasurements() override;
    void EnableUeSlRsrpMeasurements() override;
    void DisableUeSlRsrpMeasurements() override;

  private:
    C* m_owner; ///< the owner class
};

template <class C>
MemberNrSlUeCphySapProvider<C>::MemberNrSlUeCphySapProvider(C* owner)
    : m_owner(owner)
{
}

template <class C>
void
MemberNrSlUeCphySapProvider<C>::ConfigureSlBwp(const NrSlRrcSap::Bwp& bwp,
                                               const std::string& tddPattern)
{
    m_owner->DoConfigureSlBwp(bwp, tddPattern);
}

// Sidelink communication

template <class C>
void
MemberNrSlUeCphySapProvider<C>::AddNrSlCommTxPool(Ptr<const NrSlCommResourcePool> txPool)
{
    m_owner->DoAddNrSlCommTxPool(txPool);
}

template <class C>
void
MemberNrSlUeCphySapProvider<C>::AddNrSlCommRxPool(Ptr<const NrSlCommResourcePool> rxPool)
{
    m_owner->DoAddNrSlCommRxPool(rxPool);
}

template <class C>
uint32_t
MemberNrSlUeCphySapProvider<C>::GetBwInRbs() const
{
    return m_owner->DoGetBwInRbs();
}

template <class C>
void
MemberNrSlUeCphySapProvider<C>::EnableUeSdRsrpMeasurements()
{
    m_owner->DoEnableUeSdRsrpMeasurements();
}

template <class C>
void
MemberNrSlUeCphySapProvider<C>::DisableUeSdRsrpMeasurements()
{
    m_owner->DoDisableUeSdRsrpMeasurements();
}

template <class C>
void
MemberNrSlUeCphySapProvider<C>::EnableUeSlRsrpMeasurements()
{
    m_owner->DoEnableUeSlRsrpMeasurements();
}

template <class C>
void
MemberNrSlUeCphySapProvider<C>::DisableUeSlRsrpMeasurements()
{
    m_owner->DoDisableUeSlRsrpMeasurements();
}

/**
 * @ingroup nr
 *
 * Service Access Point (SAP) offered by the UE PHY to the UE RRC
 * for control purposes of NR Sidelink
 *
 * This is the CPHY SAP User, i.e., the part of the SAP that contains the RRC
 * methods called by the PHY
 */
class NR_EXPORT NrSlUeCphySapUser
{
  public:
    /**
     * @brief Destructor
     */
    virtual ~NrSlUeCphySapUser();

    /**
     *  Structure used by the Phy to report RSRP measurements to the RRC
     *  for relay selection purposes
     */
    struct NR_EXPORT RsrpElement
    {
        uint32_t l2Id; //!< Layer 2 ID of the measured UE
        double rsrp;   //!< Measured RSRP (dBm)
    };

    /**
     *  Structure used to store RSRP measurements to be reported to the RRC by the PHY
     *  for relay selection purposes
     */
    struct NR_EXPORT RsrpElementsList
    {
        std::vector<struct RsrpElement> rsrpMeasurementsList; ///< List of the RSRP measurements
    };

    /**
     *  @brief Report SD-RSRP measurements to the RRC
     *
     *  @param l the structure containing a list of SD-RSRP measuremnet elements,
     *           including the peer UE L2ID (relay) and related SD-RSRP value
     */
    virtual void ReceiveUeSdRsrpMeasurements(RsrpElementsList l) = 0;
    /**
     *  @brief Report SL-RSRP measurements to the RRC
     *
     *  @param l the structure containing a list of SL-RSRP measuremnet elements,
     *           including the peer UE L2ID (relay) and related SL-RSRP value
     */
    virtual void ReceiveUeSlRsrpMeasurements(RsrpElementsList l) = 0;
    /**
     * @brief Set L1 measurement period in the RRC
     *
     * @param period L1 SL-/SD-RSRP filter period
     */
    virtual void SetRsrpFilterPeriod(Time period) = 0;
};

/**
 * @ingroup nr
 *
 * Template for the implementation of the NrSlUeCphySapUser as a member
 * of an owner class of type C to which all methods are forwarded.
 *
 * Usually, methods are forwarded to UE RRC class, which are called by UE PHY
 * to perform NR Sidelink.
 *
 */
template <class C>
class MemberNrSlUeCphySapUser : public NrSlUeCphySapUser
{
  public:
    /**
     * @brief Constructor
     *
     * @param owner The owner class
     */
    MemberNrSlUeCphySapUser(C* owner);

    // methods inherited from NrSlUeCphySapUser go here
    void ReceiveUeSdRsrpMeasurements(RsrpElementsList l) override;
    void ReceiveUeSlRsrpMeasurements(RsrpElementsList l) override;
    void SetRsrpFilterPeriod(Time period) override;

  private:
    C* m_owner; ///< the owner class
};

template <class C>
MemberNrSlUeCphySapUser<C>::MemberNrSlUeCphySapUser(C* owner)
    : m_owner(owner)
{
}

template <class C>
void
MemberNrSlUeCphySapUser<C>::ReceiveUeSdRsrpMeasurements(RsrpElementsList l)
{
    m_owner->DoReceiveUeSdRsrpMeasurements(l);
}

template <class C>
void
MemberNrSlUeCphySapUser<C>::ReceiveUeSlRsrpMeasurements(RsrpElementsList l)
{
    m_owner->DoReceiveUeSlRsrpMeasurements(l);
}

template <class C>
void
MemberNrSlUeCphySapUser<C>::SetRsrpFilterPeriod(Time period)
{
    m_owner->DoSetRsrpFilterPeriod(period);
}

} // namespace ns3

#endif // NR_SL_UE_CPHY_SAP_H
