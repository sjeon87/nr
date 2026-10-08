// Copyright (c) 2012 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#ifndef NR_SL_EPC_UE_NAS_H
#define NR_SL_EPC_UE_NAS_H

#include "nr-sl-as-sap.h"
#include "nr-sl-qos-rule.h"
#include "nr-sl-ue-svc-nas-sap.h"

#include "ns3/ipv4-address.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv6-address.h"
#include "ns3/nr-epc-ue-nas.h"
#include "ns3/nr-export.h"

namespace ns3
{

/**
 * @brief UE NAS extended with NR sidelink bearer management
 */
class NR_EXPORT NrSlEpcUeNas : public NrEpcUeNas
{
    /// allow MemberNrSlAsSapUser<NrSlEpcUeNas> class friend access
    friend class MemberNrSlAsSapUser<NrSlEpcUeNas>;
    /// allow MemberNrSlUeSvcNasSapProvider<NrSlEpcUeNas> class friend access
    friend class MemberNrSlUeSvcNasSapProvider<NrSlEpcUeNas>;

  public:
    /**
     * Constructor
     */
    NrSlEpcUeNas();

    /**
     * @brief Get the type ID.
     * @return the object TypeId
     */
    static TypeId GetTypeId();

    // Inherited from NrEpcUeNas
    bool Send(Ptr<Packet> p, uint16_t protocolNumber) override;

    /**
     * Set the NR SL AS SAP provider to interact with the NAS entity
     *
     * @param s the NR SL AS SAP provider
     */
    void SetNrSlAsSapProvider(NrSlAsSapProvider* s);

    /**
     *
     *
     * @return the NR SL AS SAP user exported by this RRC
     */
    NrSlAsSapUser* GetNrSlAsSapUser();

    /**
     * @brief Get the pointer of the UE service layer SAP Provider interface
     *        offered to the service layer by this class
     *
     * @return the pointer of type NrSlUeSvcNasSapProvider
     */
    NrSlUeSvcNasSapProvider* GetNrSlUeSvcNasSapProvider();

    /**
     * @brief Set the pointer for the UE service layer SAP User interface
     *        offered to this class by service layer class
     *
     * @param s the pointer of type NrSlUeSvcNasSapUser
     */
    void SetNrSlUeSvcNasSapUser(NrSlUeSvcNasSapUser* s);

    /**
     * @brief Activate NR Sidelink bearer
     *
     * @param rule The bearer information
     */
    void ActivateNrSlBearer(Ptr<NrSlQosRule> rule);

    /**
     * @brief Delete NR Sidelink bearer
     *
     * The bearer is the active or inactive transmit bearer with the same
     * destination, the same default-bearer flag and a matching packet filter
     * (the QoS rule that was activated, or an equal one); only that bearer is
     * deleted.  If no bearer matches, nothing is deleted.  A receive-only QoS rule
     * removes its destination from the MAC receive list.
     *
     * @param rule The bearer information
     */
    void DeleteNrSlBearer(Ptr<NrSlQosRule> rule);

    /**
     * Add a PacketFilter entry for the specified IPv4 destination on the
     * active default bearer indicated by L2ID.  Custom (non-default) bearers
     * are not modified.
     *
     * @param dstL2Id Destination L2ID of the bearer
     * @param dest Ipv4Address of the destination for the packet filter
     * @return true if a new PacketFilter entry was added, false if one
     *         already existed or no active default bearer was found
     */
    bool AddDestinationToPacketFilters(uint32_t dstL2Id, const Ipv4Address& dest);
    /**
     * Remove the PacketFilter entry for the specified IPv4 destination from
     * the active and inactive default bearers indicated by L2ID.  Custom
     * (non-default) bearers are not modified.
     *
     * @param dstL2Id Destination L2ID of the bearer
     * @param dest Ipv4Address of the destination for the packet filter
     * @return true if a PacketFilter entry was removed, false otherwise
     */
    bool RemoveDestinationFromPacketFilters(uint32_t dstL2Id, const Ipv4Address& dest);

  protected:
    /**
     * @brief Remove the UDP or TCP header from a packet and return its
     *        destination port
     *
     * @param packet the packet, starting with the transport header
     * @param protocol the IP protocol number of the transport header
     * @return the destination port, or 0 if the protocol is not UDP or TCP
     */
    static uint16_t GetDestinationPort(Ptr<Packet> packet, uint8_t protocol);

    /**
     * @brief Remove the UDP or TCP header from the payload of an IPv4 packet
     *        and return its destination port
     *
     * Only the first fragment of a fragmented datagram carries the transport
     * header, so no port is returned for the other fragments.
     *
     * @param packet the packet, starting after the IPv4 header
     * @param ipv4Header the IPv4 header removed from the packet
     * @return the destination port, or 0 if the protocol is not UDP or TCP
     *         or the packet is not the first fragment
     */
    static uint16_t GetDestinationPort(Ptr<Packet> packet, const Ipv4Header& ipv4Header);

    /**
     * @brief Check whether a matching bearer is preferred over another
     *        matching bearer for sending a packet
     *
     * A bearer on an LC ID other than 0 is preferred over one on LC ID 0;
     * otherwise, the bearer whose QoS rule has the lower precedence value is
     * preferred.  Equal bearers are not preferred, so the earlier bearer in
     * the activated bearer list is kept.
     *
     * @param candidate the candidate bearer QoS rule
     * @param current the currently selected bearer QoS rule
     * @return true if the candidate is preferred over the current bearer
     */
    static bool IsPreferredBearer(Ptr<const NrSlQosRule> candidate, Ptr<const NrSlQosRule> current);

    /**
     * @brief Implementation of the method called by the service layer (e.g.,
     *        ProSe layer) to instruct the NAS to activate a sidelink data
     *        radio bearer (SL-DRB)
     *
     * @param rule the SL QoS rule identifying the traffic that will go on this bearer
     */
    void DoActivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule);

    /**
     * @brief Instruct the NAS to delete the NR sidelink data bearer
     *
     * A QoS rule with a non-zero logical channel ID deletes only that bearer;
     * logical channel ID 0 deletes all bearers to the destination.
     *
     * @param rule the SL QoS rule identifying the traffic on the bearer to be deleted
     */
    void DoDeleteSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule);

    std::list<Ptr<NrSlQosRule>> m_slBearersActivatedList; ///< Sidelink NR bearers activated list

    NrSlAsSapProvider* m_nrSlAsSapProvider{nullptr}; //!< NR SL AS SAP provider (offered by RRC)

  private:
    // inherited from Object
    void DoDispose() override;

    /**
     * @brief Send a packet on the activated sidelink bearers whose QoS rule matches
     *        its destination
     *
     * A multicast packet is sent once to each destination L2 ID with a
     * matching bearer; any other packet is sent once, on a single matching
     * bearer.  The bearer is selected with IsPreferredBearer().
     *
     * @tparam Address Ipv4Address or Ipv6Address
     * @param packet the packet
     * @param destination the destination IP address
     * @param remotePort the destination port
     * @return true if the packet was sent on at least one bearer
     */
    template <typename Address>
    bool SendToMatchingBearers(Ptr<Packet> packet, Address destination, uint16_t remotePort);

    /**
     * @brief Notify Nr Sidelink radio bearer activated function
     *
     * @param slInfo The sidelink information
     */
    void DoNotifyNrSlRadioBearerActivated(const struct SidelinkInfo& slInfo);

    /**
     * @brief Notify Nr Sidelink radio bearer removed function
     *
     * @param slInfo The sidelink information
     */
    void DoNotifyNrSlRadioBearerRemoved(const struct SidelinkInfo& slInfo);

    std::list<Ptr<NrSlQosRule>> m_pendingSlBearersList; ///< pending NR Sidelink bearers list

    std::list<Ptr<NrSlQosRule>> m_slBearersInactiveList; ///< Sidelink NR bearers inactive list

    // Service layer <-> NAS interfaces
    NrSlAsSapUser* m_nrSlAsSapUser;                     //!< NR SL AS SAP user (offered to RRC)
    NrSlUeSvcNasSapProvider* m_nrSlUeSvcNasSapProvider; //!< SAP interface to receive calls from the
                                                        //!< service layer instance
    NrSlUeSvcNasSapUser* m_nrSlUeSvcNasSapUser{
        nullptr}; //!< SAP interface to call methods of the service layer instance

    // NrSlUeSvcNasSapProvider functions
    /**
     * @brief Implementation of the method called by the service layer (e.g.,
     *        ProSe layer) to instruct the NAS to deactivate a sidelink data
     *        radio bearer (SL-DRB)
     *
     * @param rule the SL QoS rule identifying the traffic that will go on this bearer
     */
    void DoDeactivateSvcNrSlDataRadioBearer(Ptr<NrSlQosRule> rule);

    /**
     * @brief Method that verifies if the two QoS rules have at least one packet filter
     *        that matches remote address and port
     *
     * @param rule1 First QoS rule to compare
     * @param rule2 Second QoS rule to compare
     *
     * @return true if at least one packet filter matches, false otherwise.
     */
    bool CheckQosRuleFilterMatch(Ptr<NrSlQosRule> rule1, Ptr<NrSlQosRule> rule2);
};

} // namespace ns3

#endif // NR_SL_EPC_UE_NAS_H
