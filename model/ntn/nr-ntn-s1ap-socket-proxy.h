// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_S1AP_SOCKET_PROXY_H
#define NR_NTN_S1AP_SOCKET_PROXY_H

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/ipv4-address.h"
#include "ns3/nr-epc-gnb-application.h"
#include "ns3/nr-epc-mme-application.h"
#include "ns3/nr-epc-s1ap-sap.h"
#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/ptr.h"

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>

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
    /**
     * @brief Get the ns-3 TypeId for this class.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    NrNtnS1apDelayProxy();
    ~NrNtnS1apDelayProxy() override;
    void DoDispose() override;

    typedef Callback<Time> DelayProviderCallback;

    /**
     * @brief Intercept the S1-AP SAP between @p gnbApp and @p mmeApp for @p cellId.
     *
     * If this proxy is already installed, in-flight deliveries are cancelled and the prior
     * peers' real SAP pointers are restored before attaching to the new peers.
     *
     * @param cellId Cell identifier registered on @p mmeApp.
     * @param gnbApp Onboard regenerative gNB application.
     * @param mmeApp Core network MME application.
     * @param oneWayDelayCb Dynamic one-way feeder/ISL delay callback, or null to use fixed delay.
     */
    void Install(uint16_t cellId,
                 Ptr<NrEpcGnbApplication> gnbApp,
                 Ptr<NrEpcMmeApplication> mmeApp,
                 DelayProviderCallback oneWayDelayCb);

    /**
     * @brief Set the fallback fixed one-way feeder delay used when no callback is provided.
     *
     * @param delay One-way propagation delay.
     */
    void SetFixedOneWayDelay(Time delay);

    /**
     * @brief Query the current one-way propagation delay.
     *
     * @return Delay returned by the callback if set, otherwise the fixed delay.
     */
    Time GetCurrentOneWayDelay() const;

    /**
     * @brief Get the number of uplink S1-AP messages intercepted.
     *
     * @return Uplink S1-AP message count.
     */
    uint32_t GetUplinkS1apCount() const;

    /**
     * @brief Get the number of downlink S1-AP messages intercepted.
     *
     * @return Downlink S1-AP message count.
     */
    uint32_t GetDownlinkS1apCount() const;

    /**
     * @brief Get the last clamped one-way delay observed when scheduling a message.
     *
     * @return Last observed one-way delay.
     */
    Time GetLastObservedDelay() const;

  private:
    class MmeSapProxy;
    class GnbSapProxy;
    class PeerDisposeWatcher;
    struct PeerWatchState;
    struct InstallBinding;

    /**
     * @brief Direction of an S1-AP message over the feeder link.
     */
    enum Direction
    {
        UPLINK,  ///< gNB -> MME
        DOWNLINK ///< MME -> gNB
    };

    /**
     * @brief Check whether uplink deliveries can still be forwarded to the peer MME SAP.
     *
     * @return True if an active installation exists and the peer MME has not been disposed.
     */
    bool CanDeliverUplink() const;

    /**
     * @brief Check whether downlink deliveries can still be forwarded to the peer gNB SAP.
     *
     * @return True if an active installation exists and the peer gNB has not been disposed.
     */
    bool CanDeliverDownlink() const;

    /**
     * @brief Schedule the delivery of an S1-AP message after the current feeder one-way
     *        delay, never before a message previously sent in the same direction (SCTP
     *        in-order delivery), and keep track of it so that it can be cancelled.
     *
     * @param dir Direction of the message.
     * @param binding Installation binding that must remain active until scheduling completes.
     * @param deliver Function delivering the message to the real SAP.
     */
    void ScheduleInOrder(Direction dir,
                         const std::shared_ptr<InstallBinding>& binding,
                         std::function<void()> deliver);

    /**
     * @brief Cancel every S1-AP delivery still in flight in the specified direction.
     *
     * @param dir Direction whose in-flight deliveries should be cancelled.
     */
    void CancelPendingDeliveries(Direction dir);

    /**
     * @brief Cancel every S1-AP delivery still in flight in both directions.
     */
    void CancelPendingDeliveries();

    /**
     * @brief Cancel pending deliveries, restore real SAP pointers on live peers, unregister
     *        disposal watchers, and release proxy SAP instances.
     */
    void Detach();

    /**
     * @brief Handle disposal of the currently attached peer gNB application.
     */
    void OnGnbDisposed();

    /**
     * @brief Handle disposal of the currently attached peer MME application.
     */
    void OnMmeDisposed();

    uint16_t m_cellId{0};                       ///< Cell ID registered on m_mmeApp
    bool m_installed{false};                    ///< True while attached to peer applications
    bool m_disposed{false};                     ///< True once DoDispose() or destructor ran
    Ptr<NrEpcGnbApplication> m_gnbApp;          ///< Attached gNB application
    Ptr<NrEpcMmeApplication> m_mmeApp;          ///< Attached MME application
    Ipv4Address m_gnbS1uAddress;                ///< Cached gNB S1-U address from Install()
    NrEpcS1apSapMme* m_realMmeSap{nullptr};     ///< Real MME SAP captured at Install()
    NrEpcS1apSapGnb* m_realGnbSap{nullptr};     ///< Real gNB SAP captured at Install()
    MmeSapProxy* m_mmeProxy{nullptr};           ///< Proxy installed on m_gnbApp
    GnbSapProxy* m_gnbProxy{nullptr};           ///< Proxy installed on m_mmeApp
    std::shared_ptr<PeerWatchState> m_gnbWatch; ///< Shared disposal state for m_gnbApp
    std::shared_ptr<PeerWatchState> m_mmeWatch; ///< Shared disposal state for m_mmeApp
    uint64_t m_gnbWatchToken{0};                ///< Listener token registered on m_gnbWatch
    uint64_t m_mmeWatchToken{0};                ///< Listener token registered on m_mmeWatch
    std::shared_ptr<InstallBinding> m_binding;  ///< Shared guard captured by scheduled lambdas

    DelayProviderCallback m_delayCb;    ///< Dynamic feeder/ISL one-way delay callback
    Time m_fixedDelay{MilliSeconds(5)}; ///< Fallback fixed one-way delay
    uint32_t m_ulCount{0};              ///< Count of intercepted uplink S1-AP messages
    uint32_t m_dlCount{0};              ///< Count of intercepted downlink S1-AP messages
    Time m_lastDelay{Seconds(0)};       ///< Last clamped one-way delay observed
    Time m_lastUlDelivery{Seconds(0)};  ///< Delivery time of the latest uplink message
    Time m_lastDlDelivery{Seconds(0)};  ///< Delivery time of the latest downlink message
    std::deque<EventId> m_pendingUl;    ///< In-flight uplink deliveries, in delivery order
    std::deque<EventId> m_pendingDl;    ///< In-flight downlink deliveries, in delivery order
};

} // namespace ns3

#endif // NR_NTN_S1AP_SOCKET_PROXY_H
