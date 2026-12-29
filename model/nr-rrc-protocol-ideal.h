// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_RRC_PROTOCOL_IDEAL_H
#define NR_RRC_PROTOCOL_IDEAL_H

#include "nr-rrc-sap.h"

#include "ns3/nr-export.h"
#include "ns3/object.h"
#include "ns3/ptr.h"

#include <map>

namespace ns3
{

class NrUeRrcSapProvider;
class NrUeRrcSapUser;
class NrGnbRrcSapProvider;
class NrUeRrc;

/**
 * @ingroup ue
 * @ingroup gnb
 *
 * @brief RRC message passing from the UE to the GNB
 *
 * Models the transmission of RRC messages from the UE to the gNB in
 * an ideal fashion, without errors and without consuming any radio
 * resources.
 *
 */
class NR_EXPORT NrUeRrcProtocolIdeal : public Object
{
    friend class MemberNrUeRrcSapUser<NrUeRrcProtocolIdeal>;

  public:
    /**
     * @brief NrUeRrcProtocolIdeal constructor
     */
    NrUeRrcProtocolIdeal();
    /**
     * @brief ~NrUeRrcProtocolIdeal
     */
    ~NrUeRrcProtocolIdeal() override;

    // inherited from Object
    void DoDispose() override;
    /**
     * @brief GetTypeId
     * @return the type id of the object
     */
    static TypeId GetTypeId();

    /**
     * @brief SetNrUeRrcSapProvider
     * @param p
     */
    void SetNrUeRrcSapProvider(NrUeRrcSapProvider* p);
    /**
     * @brief GetNrUeRrcSapUser
     * @return
     */
    NrUeRrcSapUser* GetNrUeRrcSapUser();

    /**
     * @brief SetUeRrc
     * @param rrc
     */
    void SetUeRrc(Ptr<NrUeRrc> rrc);

  private:
    // methods forwarded from NrUeRrcSapUser
    void DoSetup(NrUeRrcSapUser::SetupParameters params);
    void DoSendRrcConnectionRequest(NrRrcSap::RrcConnectionRequest msg);
    void DoSendRrcConnectionSetupCompleted(NrRrcSap::RrcConnectionSetupCompleted msg);
    void DoSendRrcConnectionReconfigurationCompleted(
        NrRrcSap::RrcConnectionReconfigurationCompleted msg);
    void DoSendRrcConnectionReestablishmentRequest(
        NrRrcSap::RrcConnectionReestablishmentRequest msg);
    void DoSendRrcConnectionReestablishmentComplete(
        NrRrcSap::RrcConnectionReestablishmentComplete msg);
    void DoSendMeasurementReport(NrRrcSap::MeasurementReport msg);
    /**
     * @brief Send Ideal UE context remove request function
     *
     * Notify eNodeB to release UE context once radio link failure
     * or random access failure is detected. It is needed since no
     * RLF detection mechanism at eNodeB is implemented
     *
     * @param rnti the RNTI of the UE
     */
    void DoSendIdealUeContextRemoveRequest(uint16_t rnti);

    /**
     * @brief Send the UE's same-cell primary-BWP switch indication to the gNB.
     *
     * @param rnti  the RNTI of the UE
     * @param bwpId the new primary BWP/CC index the UE switched to
     */
    void DoSendIdealBwpSwitchIndication(uint16_t rnti, uint8_t bwpId);

    void SetGnbRrcSapProvider();

    Ptr<NrUeRrc> m_rrc;
    uint16_t m_rnti;
    NrUeRrcSapProvider* m_ueRrcSapProvider;
    NrUeRrcSapUser* m_ueRrcSapUser;
    NrGnbRrcSapProvider* m_gnbRrcSapProvider;
};

/**
 * Models the transmission of RRC messages from the UE to the gNB in
 * an ideal fashion, without errors and without consuming any radio
 * resources.
 *
 */
class NR_EXPORT NrGnbRrcProtocolIdeal : public Object
{
    friend class MemberNrGnbRrcSapUser<NrGnbRrcProtocolIdeal>;

  public:
    NrGnbRrcProtocolIdeal();
    ~NrGnbRrcProtocolIdeal() override;

    // inherited from Object
    void DoDispose() override;
    static TypeId GetTypeId();

    void SetNrGnbRrcSapProvider(NrGnbRrcSapProvider* p);
    /**
     * @brief Get the configured gNB RRC SAP provider.
     *
     * @return Pointer to the gNB RRC SAP provider.
     */
    NrGnbRrcSapProvider* GetNrGnbRrcSapProvider() const;
    NrGnbRrcSapUser* GetNrGnbRrcSapUser();

    NrUeRrcSapProvider* GetUeRrcSapProvider(uint16_t rnti);
    void SetUeRrcSapProvider(uint16_t rnti, NrUeRrcSapProvider* p);

    /**
     * @brief Associate a UE RRC instance with an RNTI for ideal-RRC attachment verification.
     *
     * @param rnti The C-RNTI assigned to the UE at this gNB.
     * @param ueRrc Pointer to the UE RRC instance.
     */
    void SetUeRrc(uint16_t rnti, Ptr<NrUeRrc> ueRrc);

  private:
    // methods forwarded from NrGnbRrcSapUser
    void DoSetupUe(uint16_t rnti, NrGnbRrcSapUser::SetupUeParameters params);
    void DoRemoveUe(uint16_t rnti);
    void DoSendSystemInformation(uint16_t cellId, NrRrcSap::SystemInformation msg);
    void SendSystemInformation(uint16_t cellId, NrRrcSap::SystemInformation msg);
    void DoSendRrcConnectionSetup(uint16_t rnti, NrRrcSap::RrcConnectionSetup msg);
    void DoSendRrcConnectionReconfiguration(uint16_t rnti,
                                            NrRrcSap::RrcConnectionReconfiguration msg);
    void DoSendRrcConnectionReestablishment(uint16_t rnti,
                                            NrRrcSap::RrcConnectionReestablishment msg);
    void DoSendRrcConnectionReestablishmentReject(uint16_t rnti,
                                                  NrRrcSap::RrcConnectionReestablishmentReject msg);
    void DoSendRrcConnectionRelease(uint16_t rnti, NrRrcSap::RrcConnectionRelease msg);
    void DoSendRrcConnectionReject(uint16_t rnti, NrRrcSap::RrcConnectionReject msg);
    Ptr<Packet> DoEncodeHandoverPreparationInformation(NrRrcSap::HandoverPreparationInfo msg);
    NrRrcSap::HandoverPreparationInfo DoDecodeHandoverPreparationInformation(Ptr<Packet> p);
    Ptr<Packet> DoEncodeHandoverCommand(NrRrcSap::RrcConnectionReconfiguration msg);
    NrRrcSap::RrcConnectionReconfiguration DoDecodeHandoverCommand(Ptr<Packet> p);

    /**
     * @brief Check whether a tracked UE is still attached to a cell of this gNB with the
     *        expected RNTI.
     *
     * @param rnti Expected UE RNTI at this gNB.
     * @param ueRrc Tracked UE RRC instance (may be null if untracked).
     * @return True if the UE is still attached (or untracked); false if detached or moved.
     */
    bool IsUeAttachedToGnb(uint16_t rnti, Ptr<NrUeRrc> ueRrc) const;

    /**
     * @brief Deliver a scheduled SystemInformation message if the UE is still camped on or
     *        served by the originating cell (3GPP TS 38.331 Sec. 5.2.2.2 and Sec. 5.2.2.4).
     *
     * @param cellId Originating cell ID.
     * @param ueRrc Target UE RRC instance.
     * @param msg SystemInformation message to deliver.
     */
    void DeliverSystemInformation(uint16_t cellId,
                                  Ptr<NrUeRrc> ueRrc,
                                  NrRrcSap::SystemInformation msg);

    /**
     * @brief Deliver a scheduled RrcConnectionReconfiguration if the UE is still attached.
     *
     * @param rnti Expected UE RNTI at this gNB.
     * @param ueSap UE RRC SAP provider to invoke.
     * @param ueRrc Tracked UE RRC instance (may be null if untracked).
     * @param msg RrcConnectionReconfiguration message to deliver.
     */
    void DeliverRrcConnectionReconfiguration(uint16_t rnti,
                                             NrUeRrcSapProvider* ueSap,
                                             Ptr<NrUeRrc> ueRrc,
                                             NrRrcSap::RrcConnectionReconfiguration msg);

    /**
     * @brief Deliver a scheduled RrcConnectionRelease if the UE is still attached.
     *
     * @param rnti Expected UE RNTI at this gNB.
     * @param ueSap UE RRC SAP provider to invoke.
     * @param ueRrc Tracked UE RRC instance (may be null if untracked).
     * @param msg RrcConnectionRelease message to deliver.
     */
    void DeliverRrcConnectionRelease(uint16_t rnti,
                                     NrUeRrcSapProvider* ueSap,
                                     Ptr<NrUeRrc> ueRrc,
                                     NrRrcSap::RrcConnectionRelease msg);

    uint16_t m_rnti;
    NrGnbRrcSapProvider* m_gnbRrcSapProvider;
    NrGnbRrcSapUser* m_gnbRrcSapUser;
    std::map<uint16_t, NrUeRrcSapProvider*> m_gnbRrcSapProviderMap;
    std::map<uint16_t, Ptr<NrUeRrc>> m_ueRrcMap; ///< Tracked UE RRC per RNTI
};

} // namespace ns3

#endif // NR_RRC_PROTOCOL_IDEAL_H
