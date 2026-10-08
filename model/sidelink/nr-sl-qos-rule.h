// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

#ifndef NR_SL_QOS_RULE_H
#define NR_SL_QOS_RULE_H

#include "ns3/ipv4-address.h"
#include "ns3/ipv6-address.h"
#include "ns3/nr-export.h"
#include "ns3/nr-qos-rule.h"
#include "ns3/nstime.h"
#include "ns3/simple-ref-count.h"

#include <list>

namespace ns3
{

/**
 * @brief structure to hold sidelink information about a logical channel
 *
 * Corresponds to "Sidelink Transmission/Identification/Other Information"
 * define in TS 38.321.
 */
struct NR_EXPORT SidelinkInfo
{
    /**
     * @brief Indicates the type of communication.  Corresponds to
     * TS 38.212 Table 8.4.1.1-1: Cast type indicator
     */
    enum class CastType
    {
        Broadcast = 0,             ///< Broadcast
        Groupcast = 1,             ///< Groupcast, TS 38.321 positive-negative acknowledgement
        Unicast = 2,               ///< Unicast
        GroupcastNegativeOnly = 3, ///< Groupcast, TS 38.321 negative-only acknowledgement
        Invalid = 4                ///< Not configured
    };

    CastType m_castType{CastType::Invalid}; //!< Cast type
    uint32_t m_srcL2Id{0};                  //!< Source L2 ID
    uint32_t m_dstL2Id{0};                  //!< 24 bit L2 id of remote entity
    bool m_harqEnabled{false};              //!< Whether HARQ is enabled
    Time m_pdb;                             //!< Packet Delay Budget
    bool m_dynamic{false};                  //!< flag for whether LC is dynamic or SPS
    Time m_rri{0};                          //!< Resource Reservation Interval
    uint8_t m_lcId{0};                      //!< Logical channel ID
    uint8_t m_priority{8}; //!< Priority (sl-Priority): 1 is the highest priority, 8 the lowest
};

/**
 * @brief Equality operator.
 *
 * @param a lhs
 * @param b rhs
 * @returns true if operands are equal, false otherwise
 */
NR_EXPORT bool operator==(const SidelinkInfo a, const SidelinkInfo b);

/**
 * @ingroup nr
 *
 * @brief  QoS rule used by sidelink bearers.
 *
 * This class extends NrQosRule with the parameters of a sidelink bearer
 */
class NR_EXPORT NrSlQosRule : public NrQosRule
{
  public:
    /**
     * @brief Indicates the type of bearer (direction of traffic)
     */
    enum class BearerType
    {
        TRANSMIT = 1,
        RECEIVE = 2,
        BIDIRECTIONAL = 3,
        INVALID = 4
    };

    /**
     * @brief Construct a bearer of type bearerType with an associated SidelinkInfo.
     *
     * @param bearerType The bearer type
     * @param slInfo SidelinkInfo structure
     */
    NrSlQosRule(BearerType bearerType, const struct SidelinkInfo& slInfo);

    /**
     * @brief Construct a bearer of type bearerType with an associated SidelinkInfo,
     * and add an IPv4 packet filter (allowing any port) to the bearer.
     *
     * @param bearerType The bearer type
     * @param remoteAddr The IPv4 address of the remote
     * @param slInfo SidelinkInfo structure
     */
    NrSlQosRule(BearerType bearerType, Ipv4Address remoteAddr, const struct SidelinkInfo& slInfo);

    /**
     * @brief Construct a bearer of type bearerType with an associated SidelinkInfo,
     * and add an IPv6 packet filter (allowing any port) to the bearer.
     *
     * @param bearerType The bearer type
     * @param remoteAddr The IPv6 address of the remote
     * @param slInfo SidelinkInfo structure
     */
    NrSlQosRule(BearerType bearerType, Ipv6Address remoteAddr, const struct SidelinkInfo& slInfo);

    /**
     * @brief Construct a bearer of type bearerType with an associated SidelinkInfo,
     * and add an IPv4 packet filter (specific to a port) to the bearer.
     *
     * @param bearerType The bearer type
     * @param remoteAddr The IPv4 address of the remote
     * @param remotePort The port number of the remote
     * @param slInfo SidelinkInfo structure
     */
    NrSlQosRule(BearerType bearerType,
                Ipv4Address remoteAddr,
                uint16_t remotePort,
                const struct SidelinkInfo& slInfo);

    /**
     * @brief Construct a bearer of type bearerType with an associated SidelinkInfo,
     * and add an IPv6 packet filter (specific to a port) to the bearer.
     *
     * @param bearerType The bearer type
     * @param remoteAddr The IPv6 address of the remote
     * @param remotePort The port number of the remote
     * @param slInfo SidelinkInfo structure
     */
    NrSlQosRule(BearerType bearerType,
                Ipv6Address remoteAddr,
                uint16_t remotePort,
                const struct SidelinkInfo& slInfo);

    /**
     * @brief Constructor for copy
     *
     * @param rule The QoS rule to copy
     */
    NrSlQosRule(Ptr<NrSlQosRule> rule);

    ~NrSlQosRule() override;

    /**
     * @brief Function to evaluate if the SL QoS rule matches the remote IPv4 address
     *
     * @param ra the remote address
     * @return true if the QoS rule matches with the parameters, false otherwise.
     */
    bool Matches(Ipv4Address ra) const;

    /**
     * @brief Function to evaluate if the SL QoS rule matches the remote IPv6 address
     *
     * @param ra the remote address
     *
     * @return true if the QoS rule matches with the
     * parameters, false otherwise.
     */
    bool Matches(Ipv6Address ra) const;

    /**
     * @brief Function to evaluate if the SL QoS rule matches the remote IPv6 address
     *        and the remote port
     *
     * @param ra the remote address
     * @param rp the remote port
     *
     * @return true if the QoS rule matches with the parameters, false otherwise.
     */
    bool Matches(Ipv6Address ra, uint16_t rp);

    /**
     * @brief Function to evaluate if the SL QoS rule matches the remote IPv4 address
     *        and the remote port
     *
     * @param ra the remote address
     * @param rp the remote port
     *
     * @return true if the QoS rule matches with the parameters, false otherwise.
     */
    bool Matches(Ipv4Address ra, uint16_t rp);

    /**
     * @brief Gets the SidelinkInfo associated with the QoS rule
     * @return The SidelinkInfo associated with the QoS rule
     */
    struct SidelinkInfo GetSidelinkInfo() const;

    /**
     * @brief Set the lcId of the SidelinkInfo associated with the QoS rule
     *
     * @param lcId The logical channel id to be set
     */
    void SetSidelinkInfoLcId(uint8_t lcId);

    /**
     * @brief Indicates if the QoS rule is for an incoming sidelink bearer
     * @return true if the QoS rule is for an incoming sidelink bearer
     */
    bool IsReceive() const;

    /**
     * @brief Indicates if the QoS rule is for an outgoing sidelink bearer
     * @return true if the QoS rule is for an outgoing sidelink bearer
     */
    bool IsTransmit() const;

    /**
     * @brief Indicates if the QoS rule is for unicast communication
     * @return true if the QoS rule is for the unicast communication
     */
    bool IsUnicast() const;

    /**
     * @brief Indicates if the QoS rule is for a default bearer
     *
     * A default bearer carries the traffic toward its destination L2 ID that
     * is not matched by the more specific packet filters of other (custom)
     * bearers, such as the generic destination filters maintained by a
     * routing protocol.
     *
     * @return true if the QoS rule is for a default bearer
     */
    bool IsDefaultBearer() const;

    BearerType m_bearerType{BearerType::INVALID}; /**< whether the QoS rule applies to transmit or
                                                   * receive bearers, or both
                                                   */
    struct SidelinkInfo m_sidelinkInfo;           //!< SidelinkInfo struct
    bool m_isDefaultBearer{false};                //!< Whether the QoS rule is for a default bearer

  private:
    /**
     * @brief Build a packet filter matching a single remote IPv4 address
     *
     * @param remoteAddr the remote address
     * @return the packet filter (/32 mask, any port)
     */
    static PacketFilter RemoteFilter(Ipv4Address remoteAddr);

    /**
     * @brief Build a packet filter matching a single remote IPv6 address
     *
     * @param remoteAddr the remote address
     * @return the packet filter (/128 prefix, any port)
     */
    static PacketFilter RemoteFilter(Ipv6Address remoteAddr);
};

} // namespace ns3

#endif /* NR_SL_QOS_RULE_H */
