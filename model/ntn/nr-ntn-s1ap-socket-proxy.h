// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_S1AP_SOCKET_PROXY_H
#define NR_NTN_S1AP_SOCKET_PROXY_H

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/nr-epc-gnb-application.h"
#include "ns3/nr-epc-mme-application.h"
#include "ns3/nr-epc-s1ap-sap.h"
#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/ptr.h"

#include <deque>
#include <functional>

namespace ns3
{

/**
 * @ingroup nr
 * @brief Dynamic Feeder-Link / ISL Propagation-Delayed S1-AP / NG-AP Control Plane Proxy.
 *
 * Replaces the 0 ms direct C++ SAP bypass between an onboard Regenerative satellite gNB
 * (NrEpcGnbApplication) and the terrestrial Core Network (NrEpcMmeApplication) with real
 * time-varying satellite-to-gateway (+ optional multi-hop ISL) propagation latency on every
 * S1-AP / NG-AP control message (InitialUeMessage, InitialContextSetupRequest,
 * PathSwitchRequest, PathSwitchRequestAcknowledge, ErabReleaseIndication).
 */
class NR_EXPORT NrNtnS1apDelayProxy : public Object
{
  public:
    static TypeId GetTypeId();

    NrNtnS1apDelayProxy();
    ~NrNtnS1apDelayProxy() override;
    void DoDispose() override;

    typedef Callback<Time> DelayProviderCallback;

    /**
     * @brief Intercept the S1-AP SAP between @p gnbApp and @p mmeApp for @p cellId.
     */
    void Install(uint16_t cellId,
                 Ptr<NrEpcGnbApplication> gnbApp,
                 Ptr<NrEpcMmeApplication> mmeApp,
                 DelayProviderCallback oneWayDelayCb);

    void SetFixedOneWayDelay(Time delay);
    Time GetCurrentOneWayDelay() const;

    uint32_t GetUplinkS1apCount() const;
    uint32_t GetDownlinkS1apCount() const;
    Time GetLastObservedDelay() const;

  private:
    class MmeSapProxy;
    class GnbSapProxy;

    /**
     * @brief Direction of an S1-AP message over the feeder link.
     */
    enum Direction
    {
        UPLINK,  ///< gNB -> MME
        DOWNLINK ///< MME -> gNB
    };

    /**
     * @brief Schedule the delivery of an S1-AP message after the current feeder one-way
     *        delay, never before a message previously sent in the same direction (SCTP
     *        in-order delivery), and keep track of it so that it can be cancelled.
     *
     * @param dir Direction of the message.
     * @param deliver Function delivering the message to the real SAP.
     */
    void ScheduleInOrder(Direction dir, std::function<void()> deliver);

    /**
     * @brief Cancel every S1-AP delivery still in flight.
     */
    void CancelPendingDeliveries();

    NrEpcS1apSapMme* m_realMmeSap{nullptr};
    NrEpcS1apSapGnb* m_realGnbSap{nullptr};
    MmeSapProxy* m_mmeProxy{nullptr};
    GnbSapProxy* m_gnbProxy{nullptr};

    DelayProviderCallback m_delayCb;
    Time m_fixedDelay{MilliSeconds(5)};
    uint32_t m_ulCount{0};
    uint32_t m_dlCount{0};
    Time m_lastDelay{Seconds(0)};
    Time m_lastUlDelivery{Seconds(0)};  ///< Delivery time of the latest uplink message
    Time m_lastDlDelivery{Seconds(0)};  ///< Delivery time of the latest downlink message
    std::deque<EventId> m_pendingUl;    ///< In-flight uplink deliveries, in delivery order
    std::deque<EventId> m_pendingDl;    ///< In-flight downlink deliveries, in delivery order
};

} // namespace ns3

#endif // NR_NTN_S1AP_SOCKET_PROXY_H
