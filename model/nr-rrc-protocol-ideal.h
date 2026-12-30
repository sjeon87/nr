// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_RRC_PROTOCOL_IDEAL_H
#define NR_RRC_PROTOCOL_IDEAL_H

#include "nr-rrc-sap.h"

#include "ns3/nr-export.h"
#include "ns3/object.h"
#include "ns3/ptr.h"

#include <cstdint>
#include <functional>
#include <map>

namespace ns3
{

class NrUeRrcSapProvider;
class NrUeRrcSapUser;
class NrGnbRrcSapProvider;
class NrGnbRrc;
class NrGnbRrcProtocolIdeal;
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

    /**
     * @brief Resolve the peer gNB RRC and Ideal protocol aggregate for the UE's current cell
     *        and bind this UE's DL RRC SAP provider and RRC instance on the gNB protocol.
     *
     * @param gnbProtoOut Resolved peer NrGnbRrcProtocolIdeal instance.
     * @param gnbRrcOut Resolved peer NrGnbRrc instance.
     * @return True if the peer gNB RRC protocol was resolved; false if disposed or unwired.
     */
    bool ResolveGnbRrcTarget(Ptr<NrGnbRrcProtocolIdeal>& gnbProtoOut, Ptr<NrGnbRrc>& gnbRrcOut);

    /**
     * @brief Resolve the currently active NrGnbRrcSapProvider from a live peer gNB protocol
     *        aggregate without caching raw non-refcounted proxy pointers across simulator events.
     *
     * @param gnbProto Peer NrGnbRrcProtocolIdeal instance.
     * @param gnbRrc Peer NrGnbRrc instance.
     * @return Active NrGnbRrcSapProvider pointer, or nullptr if either peer object is disposed.
     */
    NrGnbRrcSapProvider* ResolveLiveGnbRrcSapProvider(Ptr<NrGnbRrcProtocolIdeal> gnbProto,
                                                      Ptr<NrGnbRrc> gnbRrc) const;

    /**
     * @brief Schedule an ideal UL RRC message to be resolved against the peer gNB's live SAP
     *        provider at delivery time.
     *
     * @param gnbProto Peer NrGnbRrcProtocolIdeal captured at send time.
     * @param gnbRrc Peer NrGnbRrc captured at send time.
     * @param fn Delivery callback invoking the target NrGnbRrcSapProvider method.
     */
    void ScheduleUlToGnb(Ptr<NrGnbRrcProtocolIdeal> gnbProto,
                         Ptr<NrGnbRrc> gnbRrc,
                         std::function<void(NrGnbRrcSapProvider*)> fn);

    /**
     * @brief Deliver a scheduled ideal UL RRC message via the peer gNB's live SAP provider.
     *
     * @param gnbProto Peer NrGnbRrcProtocolIdeal captured at send time.
     * @param gnbRrc Peer NrGnbRrc captured at send time.
     * @param fn Delivery callback invoking the target NrGnbRrcSapProvider method.
     */
    void DeliverUlToGnb(Ptr<NrGnbRrcProtocolIdeal> gnbProto,
                        Ptr<NrGnbRrc> gnbRrc,
                        std::function<void(NrGnbRrcSapProvider*)> fn);

    Ptr<NrUeRrc> m_rrc;                     ///< Peer UE RRC instance
    uint16_t m_rnti;                        ///< Last known UE C-RNTI
    NrUeRrcSapProvider* m_ueRrcSapProvider; ///< UE RRC SAP provider
    NrUeRrcSapUser* m_ueRrcSapUser;         ///< UE RRC SAP user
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
     * @brief Resolve the UE RRC instance matching a UE RRC SAP provider when SetUeRrc() has not
     *        been explicitly invoked.
     *
     * @param ueSap UE RRC SAP provider pointer to match.
     * @return Matching UE RRC pointer, or nullptr if not found.
     */
    Ptr<NrUeRrc> FindUeRrcBySap(NrUeRrcSapProvider* ueSap) const;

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
     * @brief Validate that @p rnti maps to a non-null UE SAP provider and that any tracked UE is
     *        still attached to this gNB with @p rnti before scheduling a DL RRC message.
     *
     * @param rnti Target UE C-RNTI.
     * @param methodName Caller method name for diagnostic logging.
     * @param ueSapOut Resolved non-null UE RRC SAP provider on success.
     * @param ueRrcOut Resolved tracked UE RRC instance (may be null if untracked).
     * @param generationOut Active context setup generation for @p rnti on success.
     * @return True if the DL target is valid and attached; false if the message must be dropped.
     */
    bool ValidateDlUeTarget(uint16_t rnti,
                            const char* methodName,
                            NrUeRrcSapProvider*& ueSapOut,
                            Ptr<NrUeRrc>& ueRrcOut,
                            uint64_t& generationOut) const;

    /**
     * @brief Re-validate at 0-delay delivery time that @p rnti still belongs to the same UE
     *        context generation and SAP provider and that the UE remains attached to this gNB.
     *
     * @param rnti Expected UE C-RNTI at this gNB.
     * @param ueSap UE RRC SAP provider captured at send time.
     * @param ueRrc Tracked UE RRC instance captured at send time (may be null if untracked).
     * @param generation Context setup generation captured at send time.
     * @param msgName Message name for diagnostic logging.
     * @return True if delivery should proceed; false if the scheduled message is stale.
     */
    bool ValidateScheduledDlUeDelivery(uint16_t rnti,
                                       NrUeRrcSapProvider* ueSap,
                                       Ptr<NrUeRrc> ueRrc,
                                       uint64_t generation,
                                       const char* msgName) const;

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
     * @brief Deliver a scheduled RrcConnectionSetup if the UE context is still active and the UE
     *        remains attached to this gNB with @p rnti (3GPP TS 38.331 Sec. 5.3.3.4).
     *
     * @param rnti Expected UE RNTI at this gNB.
     * @param ueSap UE RRC SAP provider to invoke.
     * @param ueRrc Tracked UE RRC instance (may be null if untracked).
     * @param generation Context setup generation captured at send time.
     * @param msg RrcConnectionSetup message to deliver.
     */
    void DeliverRrcConnectionSetup(uint16_t rnti,
                                   NrUeRrcSapProvider* ueSap,
                                   Ptr<NrUeRrc> ueRrc,
                                   uint64_t generation,
                                   NrRrcSap::RrcConnectionSetup msg);

    /**
     * @brief Deliver a scheduled RrcConnectionReconfiguration if the UE is still attached.
     *
     * @param rnti Expected UE RNTI at this gNB.
     * @param ueSap UE RRC SAP provider to invoke.
     * @param ueRrc Tracked UE RRC instance (may be null if untracked).
     * @param generation Context setup generation captured at send time.
     * @param msg RrcConnectionReconfiguration message to deliver.
     */
    void DeliverRrcConnectionReconfiguration(uint16_t rnti,
                                             NrUeRrcSapProvider* ueSap,
                                             Ptr<NrUeRrc> ueRrc,
                                             uint64_t generation,
                                             NrRrcSap::RrcConnectionReconfiguration msg);

    /**
     * @brief Deliver a scheduled RrcConnectionReestablishment if the UE context is still active
     *        and the UE remains attached to this gNB with @p rnti.
     *
     * @param rnti Expected UE RNTI at this gNB.
     * @param ueSap UE RRC SAP provider to invoke.
     * @param ueRrc Tracked UE RRC instance (may be null if untracked).
     * @param generation Context setup generation captured at send time.
     * @param msg RrcConnectionReestablishment message to deliver.
     */
    void DeliverRrcConnectionReestablishment(uint16_t rnti,
                                             NrUeRrcSapProvider* ueSap,
                                             Ptr<NrUeRrc> ueRrc,
                                             uint64_t generation,
                                             NrRrcSap::RrcConnectionReestablishment msg);

    /**
     * @brief Deliver a scheduled RrcConnectionReestablishmentReject if the UE context is still
     *        active and the UE remains attached to this gNB with @p rnti.
     *
     * @param rnti Expected UE RNTI at this gNB.
     * @param ueSap UE RRC SAP provider to invoke.
     * @param ueRrc Tracked UE RRC instance (may be null if untracked).
     * @param generation Context setup generation captured at send time.
     * @param msg RrcConnectionReestablishmentReject message to deliver.
     */
    void DeliverRrcConnectionReestablishmentReject(
        uint16_t rnti,
        NrUeRrcSapProvider* ueSap,
        Ptr<NrUeRrc> ueRrc,
        uint64_t generation,
        NrRrcSap::RrcConnectionReestablishmentReject msg);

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

    /**
     * @brief Deliver a scheduled RrcConnectionReject if the UE context is still active and the UE
     *        remains attached to this gNB with @p rnti (3GPP TS 38.331 Sec. 5.3.3.5).
     *
     * @param rnti Expected UE RNTI at this gNB.
     * @param ueSap UE RRC SAP provider to invoke.
     * @param ueRrc Tracked UE RRC instance (may be null if untracked).
     * @param generation Context setup generation captured at send time.
     * @param msg RrcConnectionReject message to deliver.
     */
    void DeliverRrcConnectionReject(uint16_t rnti,
                                    NrUeRrcSapProvider* ueSap,
                                    Ptr<NrUeRrc> ueRrc,
                                    uint64_t generation,
                                    NrRrcSap::RrcConnectionReject msg);

    uint16_t m_rnti;                                     ///< Legacy RNTI field
    NrGnbRrcSapProvider* m_gnbRrcSapProvider;            ///< Configured gNB RRC SAP provider
    NrGnbRrcSapUser* m_gnbRrcSapUser;                    ///< gNB RRC SAP user owned by this entity
    std::map<uint16_t, NrUeRrcSapProvider*> m_gnbRrcSapProviderMap; ///< UE SAP provider per RNTI
    std::map<uint16_t, Ptr<NrUeRrc>> m_ueRrcMap;         ///< Tracked UE RRC per RNTI
    uint64_t m_nextRntiGeneration{0};                    ///< Monotonic context setup generation
    std::map<uint16_t, uint64_t> m_rntiGenerationMap;    ///< Active setup generation per RNTI
};

} // namespace ns3

#endif // NR_RRC_PROTOCOL_IDEAL_H
