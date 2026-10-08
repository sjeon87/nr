// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

#ifndef NR_SL_UE_SVC_NAS_SAP_H
#define NR_SL_UE_SVC_NAS_SAP_H

#include "nr-sl-qos-rule.h"

#include "ns3/nr-export.h"

namespace ns3
{

/**
 * @ingroup nr
 *
 * @brief User part of the Service Access Point (SAP) between the UE service
 *        layer (e.g., the ProSe layer) and the UE NAS
 *
 * This class implements the service Access Point (SAP) for the UE service
 * layer (e.g., the ProSe layer) and the UE NAS. In particular, this class
 * implements the User part of the SAP, i.e., the methods exported by the
 * service layer and called by the UE NAS.
 */
class NR_EXPORT NrSlUeSvcNasSapUser
{
  public:
    /**
     * @brief Destructor
     */
    virtual ~NrSlUeSvcNasSapUser();

    /**
     * @brief Notify the service layer that an NR SL data radio bearer was
     *        activated for a given peer
     *
     * @param peerL2Id the layer 2 ID of the peer UE
     */
    virtual void NotifySvcNrSlDataRadioBearerActivated(uint32_t peerL2Id) = 0;

    /**
     * @brief Notify the service layer that an NR SL data radio bearer was
     *        removed for a given peer
     *
     * @param peerL2Id the layer 2 ID of the peer UE
     */
    virtual void NotifySvcNrSlDataRadioBearerRemoved(uint32_t peerL2Id) = 0;
};

/**
 * @brief Provider part of the Service Access Point (SAP) between the UE
 *        service layer (e.g., the ProSe layer)  and the UE NAS
 *
 * This class implements the service Access Point (SAP) for the UE service
 * layer (e.g., the ProSe layer)  and the UE NAS. In particular, this class
 * implements the Provider part of the SAP, i.e., the methods exported by the
 * UE NAS and called by the service layer.
 *
 */
class NR_EXPORT NrSlUeSvcNasSapProvider
{
  public:
    /**
     * @brief Destructor
     */
    virtual ~NrSlUeSvcNasSapProvider();

    /**
     * @brief Instruct the NAS to activate a NR SL data radio bearer with a given
     *        SL QoS rule
     *
     * @param rule the SL QoS rule used to route data from and to the NR SL
     *            data radio bearer to be activated
     */
    virtual void ActivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule) = 0;

    /**
     * @brief Instruct the NAS to deactivate a NR SL data radio bearer with a given
     *        SL QoS rule
     *
     * @param rule the SL QoS rule used to route data from and to the NR SL
     *            data radio bearer to be deactivated
     */
    virtual void DeactivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule) = 0;

    /**
     * @brief Instruct the NAS to delete a NR SL data radio bearer with a given
     *        SL QoS rule
     *
     * A QoS rule with a non-zero logical channel ID deletes only that bearer;
     * logical channel ID 0 (for example, a QoS rule built for the deletion)
     * deletes all bearers to its destination.
     *
     * @param rule the SL QoS rule used to route data from and to the NR SL
     *            data radio bearer to be deleted
     */
    virtual void DeleteSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule) = 0;
};

/**
 * Template for the implementation of the NrSlUeSvcNasSapUser as a member
 * of an owner class of type C to which all methods are forwarded
 *
 */
template <class C>
class MemberNrSlUeSvcNasSapUser : public NrSlUeSvcNasSapUser
{
  public:
    /**
     * Constructor
     *
     * @param owner the owner class
     */
    MemberNrSlUeSvcNasSapUser(C* owner);
    // inherited from NrSlUeSvcNasSapUser
    void NotifySvcNrSlDataRadioBearerActivated(uint32_t peerL2Id) override;
    void NotifySvcNrSlDataRadioBearerRemoved(uint32_t peerL2Id) override;

  private:
    MemberNrSlUeSvcNasSapUser();
    C* m_owner; ///< the owner class
};

template <class C>
MemberNrSlUeSvcNasSapUser<C>::MemberNrSlUeSvcNasSapUser(C* owner)
    : m_owner(owner)
{
}

template <class C>
MemberNrSlUeSvcNasSapUser<C>::MemberNrSlUeSvcNasSapUser()
{
}

template <class C>
void
MemberNrSlUeSvcNasSapUser<C>::NotifySvcNrSlDataRadioBearerActivated(uint32_t peerL2Id)
{
    m_owner->DoNotifySvcNrSlDataRadioBearerActivated(peerL2Id);
}

template <class C>
void
MemberNrSlUeSvcNasSapUser<C>::NotifySvcNrSlDataRadioBearerRemoved(uint32_t peerL2Id)
{
    m_owner->DoNotifySvcNrSlDataRadioBearerRemoved(peerL2Id);
}

/**
 * Template for the implementation of the NrSlUeSvcNasSapProvider as a member
 * of an owner class of type C to which all methods are forwarded
 *
 */
template <class C>
class MemberNrSlUeSvcNasSapProvider : public NrSlUeSvcNasSapProvider
{
  public:
    /**
     * Constructor
     *
     * @param owner the owner class
     */
    MemberNrSlUeSvcNasSapProvider(C* owner);

    // inherited from NrSlUeSvcNasSapProvider
    void ActivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule) override;
    void DeactivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule) override;
    void DeleteSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule) override;

  private:
    MemberNrSlUeSvcNasSapProvider();
    C* m_owner; ///< the owner class
};

template <class C>
MemberNrSlUeSvcNasSapProvider<C>::MemberNrSlUeSvcNasSapProvider(C* owner)
    : m_owner(owner)
{
}

template <class C>
MemberNrSlUeSvcNasSapProvider<C>::MemberNrSlUeSvcNasSapProvider()
{
}

template <class C>
void
MemberNrSlUeSvcNasSapProvider<C>::ActivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule)
{
    m_owner->DoActivateSvcNrSlDataRadioBearer(rule);
}

template <class C>
void
MemberNrSlUeSvcNasSapProvider<C>::DeactivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule)
{
    m_owner->DoDeactivateSvcNrSlDataRadioBearer(rule);
}

template <class C>
void
MemberNrSlUeSvcNasSapProvider<C>::DeleteSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule)
{
    m_owner->DoDeleteSvcNrSlDataRadioBearer(rule);
}

} // namespace ns3

#endif /* NR_SL_UE_SVC_NAS_SAP_H */
