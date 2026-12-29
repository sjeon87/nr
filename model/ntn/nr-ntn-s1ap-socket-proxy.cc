// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-s1ap-socket-proxy.h"

#include "ns3/log.h"
#include "ns3/simulator.h"

#include <map>
#include <utility>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnS1apDelayProxy");
NS_OBJECT_ENSURE_REGISTERED(NrNtnS1apDelayProxy);

/**
 * @brief Shared disposal state observed by proxies attached to a peer Object.
 */
struct NrNtnS1apDelayProxy::PeerWatchState
{
    bool disposed{false};                                ///< True once peer DoDispose() ran
    uint64_t nextToken{1};                               ///< Monotonic listener token generator
    std::map<uint64_t, std::function<void()>> listeners; ///< Active disposal callbacks
};

/**
 * @brief Per-installation binding captured by scheduled S1-AP delivery lambdas.
 */
struct NrNtnS1apDelayProxy::InstallBinding
{
    bool active{true};                       ///< False once Detach(), DoDispose(), or re-Install()
    NrEpcS1apSapMme* realMmeSap{nullptr};    ///< Real MME SAP (valid while active and MME alive)
    NrEpcS1apSapGnb* realGnbSap{nullptr};    ///< Real gNB SAP (valid while active and gNB alive)
    std::shared_ptr<PeerWatchState> mmeWatch; ///< Shared disposal state of the peer MME
    std::shared_ptr<PeerWatchState> gnbWatch; ///< Shared disposal state of the peer gNB

    /**
     * @brief Return the real MME SAP if this binding is active and the peer MME is alive.
     *
     * @return Valid MME SAP pointer, or nullptr if detached or peer MME is disposed.
     */
    NrEpcS1apSapMme* GetLiveMmeSap() const
    {
        if (active && mmeWatch && !mmeWatch->disposed)
        {
            return realMmeSap;
        }
        return nullptr;
    }

    /**
     * @brief Return the real gNB SAP if this binding is active and the peer gNB is alive.
     *
     * @return Valid gNB SAP pointer, or nullptr if detached or peer gNB is disposed.
     */
    NrEpcS1apSapGnb* GetLiveGnbSap() const
    {
        if (active && gnbWatch && !gnbWatch->disposed)
        {
            return realGnbSap;
        }
        return nullptr;
    }
};

/**
 * @brief Internal Object aggregated once per peer application to observe Object::Dispose().
 *
 * Proxies share a single watcher per peer (avoiding ns-3 multiple-aggregation conflicts when
 * several satellite gNBs share one MME) and retain only a std::shared_ptr<PeerWatchState>
 * rather than a strong Ptr<PeerDisposeWatcher>.
 */
class NrNtnS1apDelayProxy::PeerDisposeWatcher : public Object
{
  public:
    /**
     * @brief Get the ns-3 TypeId for the internal peer disposal watcher.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("ns3::NrNtnS1apDelayProxyPeerDisposeWatcher")
                                .SetParent<Object>()
                                .SetGroupName("Nr")
                                .AddConstructor<PeerDisposeWatcher>();
        return tid;
    }

    PeerDisposeWatcher()
        : m_state(std::make_shared<PeerWatchState>())
    {
    }

    ~PeerDisposeWatcher() override
    {
        NotifyDisposed();
    }

    void DoDispose() override
    {
        NotifyDisposed();
        Object::DoDispose();
    }

    /**
     * @brief Access the shared peer disposal state.
     *
     * @return Shared pointer to the watch state.
     */
    std::shared_ptr<PeerWatchState> GetState() const
    {
        return m_state;
    }

    /**
     * @brief Check whether the watched peer has already been disposed.
     *
     * @return True if DoDispose() or destructor has run.
     */
    bool IsDisposed() const
    {
        return !m_state || m_state->disposed;
    }

  private:
    /**
     * @brief Mark the watched peer disposed and notify all registered listeners once.
     */
    void NotifyDisposed()
    {
        if (!m_state || m_state->disposed)
        {
            return;
        }
        m_state->disposed = true;
        // Pop entries one by one so a callback that detaches another listener never
        // invalidates iteration or invokes an already-unregistered callback.
        while (!m_state->listeners.empty())
        {
            auto it = m_state->listeners.begin();
            auto cb = std::move(it->second);
            m_state->listeners.erase(it);
            if (cb)
            {
                cb();
            }
        }
    }

    std::shared_ptr<PeerWatchState> m_state; ///< Shared disposal state observed by proxies
};

/**
 * @brief Uplink S1-AP SAP proxy installed on NrEpcGnbApplication.
 */
class NrNtnS1apDelayProxy::MmeSapProxy : public NrEpcS1apSapMme
{
  public:
    /**
     * @brief Constructor.
     *
     * @param owner Owning delay proxy.
     */
    explicit MmeSapProxy(NrNtnS1apDelayProxy* owner)
        : m_owner(owner)
    {
    }

    void InitialUeMessage(uint64_t mmeUeS1Id,
                          uint16_t gnbUeS1Id,
                          uint64_t stmsi,
                          uint16_t ecgi) override
    {
        if (!m_owner || !m_owner->CanDeliverUplink())
        {
            return;
        }
        std::shared_ptr<InstallBinding> binding = m_owner->m_binding;
        m_owner->ScheduleInOrder(
            UPLINK,
            binding,
            [binding, mmeUeS1Id, gnbUeS1Id, stmsi, ecgi]() {
                if (NrEpcS1apSapMme* sap = binding ? binding->GetLiveMmeSap() : nullptr)
                {
                    sap->InitialUeMessage(mmeUeS1Id, gnbUeS1Id, stmsi, ecgi);
                }
            });
    }

    void ErabReleaseIndication(uint64_t mmeUeS1Id,
                               uint16_t gnbUeS1Id,
                               std::list<ErabToBeReleasedIndication> erabToBeReleaseIndication)
        override
    {
        if (!m_owner || !m_owner->CanDeliverUplink())
        {
            return;
        }
        std::shared_ptr<InstallBinding> binding = m_owner->m_binding;
        m_owner->ScheduleInOrder(
            UPLINK,
            binding,
            [binding, mmeUeS1Id, gnbUeS1Id, erabToBeReleaseIndication]() {
                if (NrEpcS1apSapMme* sap = binding ? binding->GetLiveMmeSap() : nullptr)
                {
                    sap->ErabReleaseIndication(mmeUeS1Id, gnbUeS1Id, erabToBeReleaseIndication);
                }
            });
    }

    void InitialContextSetupResponse(uint64_t mmeUeS1Id,
                                     uint16_t gnbUeS1Id,
                                     std::list<ErabSetupItem> erabSetupList) override
    {
        if (!m_owner || !m_owner->CanDeliverUplink())
        {
            return;
        }
        std::shared_ptr<InstallBinding> binding = m_owner->m_binding;
        m_owner->ScheduleInOrder(
            UPLINK,
            binding,
            [binding, mmeUeS1Id, gnbUeS1Id, erabSetupList]() {
                if (NrEpcS1apSapMme* sap = binding ? binding->GetLiveMmeSap() : nullptr)
                {
                    sap->InitialContextSetupResponse(mmeUeS1Id, gnbUeS1Id, erabSetupList);
                }
            });
    }

    void PathSwitchRequest(
        uint64_t gnbUeS1Id,
        uint64_t mmeUeS1Id,
        uint16_t gci,
        std::list<ErabSwitchedInDownlinkItem> erabToBeSwitchedInDownlinkList) override
    {
        if (!m_owner || !m_owner->CanDeliverUplink())
        {
            return;
        }
        std::shared_ptr<InstallBinding> binding = m_owner->m_binding;
        m_owner->ScheduleInOrder(
            UPLINK,
            binding,
            [binding, gnbUeS1Id, mmeUeS1Id, gci, erabToBeSwitchedInDownlinkList]() {
                if (NrEpcS1apSapMme* sap = binding ? binding->GetLiveMmeSap() : nullptr)
                {
                    sap->PathSwitchRequest(gnbUeS1Id,
                                           mmeUeS1Id,
                                           gci,
                                           erabToBeSwitchedInDownlinkList);
                }
            });
    }

    void UeContextReleaseComplete(uint64_t mmeUeS1Id, uint16_t gnbUeS1Id) override
    {
        if (!m_owner || !m_owner->CanDeliverUplink())
        {
            return;
        }
        std::shared_ptr<InstallBinding> binding = m_owner->m_binding;
        m_owner->ScheduleInOrder(UPLINK, binding, [binding, mmeUeS1Id, gnbUeS1Id]() {
            if (NrEpcS1apSapMme* sap = binding ? binding->GetLiveMmeSap() : nullptr)
            {
                sap->UeContextReleaseComplete(mmeUeS1Id, gnbUeS1Id);
            }
        });
    }

  private:
    NrNtnS1apDelayProxy* m_owner; ///< Owning delay proxy
};

/**
 * @brief Downlink S1-AP SAP proxy installed on NrEpcMmeApplication.
 */
class NrNtnS1apDelayProxy::GnbSapProxy : public NrEpcS1apSapGnb
{
  public:
    /**
     * @brief Constructor.
     *
     * @param owner Owning delay proxy.
     */
    explicit GnbSapProxy(NrNtnS1apDelayProxy* owner)
        : m_owner(owner)
    {
    }

    void InitialContextSetupRequest(uint64_t mmeUeS1Id,
                                    uint16_t gnbUeS1Id,
                                    std::list<ErabToBeSetupItem> erabToBeSetupList) override
    {
        if (!m_owner || !m_owner->CanDeliverDownlink())
        {
            return;
        }
        std::shared_ptr<InstallBinding> binding = m_owner->m_binding;
        m_owner->ScheduleInOrder(
            DOWNLINK,
            binding,
            [binding, mmeUeS1Id, gnbUeS1Id, erabToBeSetupList]() {
                if (NrEpcS1apSapGnb* sap = binding ? binding->GetLiveGnbSap() : nullptr)
                {
                    sap->InitialContextSetupRequest(mmeUeS1Id, gnbUeS1Id, erabToBeSetupList);
                }
            });
    }

    void PathSwitchRequestAcknowledge(
        uint64_t gnbUeS1Id,
        uint64_t mmeUeS1Id,
        uint16_t cgi,
        std::list<ErabSwitchedInUplinkItem> erabToBeSwitchedInUplinkList) override
    {
        if (!m_owner || !m_owner->CanDeliverDownlink())
        {
            return;
        }
        std::shared_ptr<InstallBinding> binding = m_owner->m_binding;
        m_owner->ScheduleInOrder(
            DOWNLINK,
            binding,
            [binding, gnbUeS1Id, mmeUeS1Id, cgi, erabToBeSwitchedInUplinkList]() {
                if (NrEpcS1apSapGnb* sap = binding ? binding->GetLiveGnbSap() : nullptr)
                {
                    sap->PathSwitchRequestAcknowledge(gnbUeS1Id,
                                                      mmeUeS1Id,
                                                      cgi,
                                                      erabToBeSwitchedInUplinkList);
                }
            });
    }

    void UeContextReleaseCommand(uint64_t mmeUeS1Id, uint16_t gnbUeS1Id) override
    {
        if (!m_owner || !m_owner->CanDeliverDownlink())
        {
            return;
        }
        std::shared_ptr<InstallBinding> binding = m_owner->m_binding;
        m_owner->ScheduleInOrder(DOWNLINK, binding, [binding, mmeUeS1Id, gnbUeS1Id]() {
            if (NrEpcS1apSapGnb* sap = binding ? binding->GetLiveGnbSap() : nullptr)
            {
                sap->UeContextReleaseCommand(mmeUeS1Id, gnbUeS1Id);
            }
        });
    }

  private:
    NrNtnS1apDelayProxy* m_owner; ///< Owning delay proxy
};

TypeId
NrNtnS1apDelayProxy::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrNtnS1apDelayProxy")
                            .SetParent<Object>()
                            .SetGroupName("Nr")
                            .AddConstructor<NrNtnS1apDelayProxy>();
    return tid;
}

NrNtnS1apDelayProxy::NrNtnS1apDelayProxy() = default;

NrNtnS1apDelayProxy::~NrNtnS1apDelayProxy()
{
    m_disposed = true;
    Detach();
}

void
NrNtnS1apDelayProxy::DoDispose()
{
    m_disposed = true;
    Detach();
    Object::DoDispose();
}

void
NrNtnS1apDelayProxy::Install(uint16_t cellId,
                             Ptr<NrEpcGnbApplication> gnbApp,
                             Ptr<NrEpcMmeApplication> mmeApp,
                             DelayProviderCallback oneWayDelayCb)
{
    NS_ABORT_MSG_IF(!gnbApp || !mmeApp, "gnbApp and mmeApp must be non-null");

    // Cancel any prior in-flight events and restore prior peers' real SAPs before reinstalling.
    Detach();

    if (m_disposed)
    {
        NS_LOG_WARN("Ignoring Install() on already disposed NrNtnS1apDelayProxy");
        return;
    }

    Ptr<PeerDisposeWatcher> gnbWatcher = gnbApp->GetObject<PeerDisposeWatcher>();
    Ptr<PeerDisposeWatcher> mmeWatcher = mmeApp->GetObject<PeerDisposeWatcher>();
    NrEpcS1apSapGnb* realGnbSap = gnbApp->GetS1apSapGnb();
    NrEpcS1apSapMme* realMmeSap = mmeApp->GetS1apSapMme();
    if (realGnbSap == nullptr || realMmeSap == nullptr ||
        (gnbWatcher && gnbWatcher->IsDisposed()) || (mmeWatcher && mmeWatcher->IsDisposed()))
    {
        NS_LOG_WARN("Ignoring Install() because a peer application is already disposed");
        return;
    }

    if (!gnbWatcher)
    {
        gnbWatcher = CreateObject<PeerDisposeWatcher>();
        gnbApp->AggregateObject(gnbWatcher);
    }
    mmeWatcher = mmeApp->GetObject<PeerDisposeWatcher>();
    if (!mmeWatcher)
    {
        mmeWatcher = CreateObject<PeerDisposeWatcher>();
        mmeApp->AggregateObject(mmeWatcher);
    }

    m_gnbWatch = gnbWatcher->GetState();
    m_mmeWatch = mmeWatcher->GetState();
    m_gnbWatchToken = m_gnbWatch->nextToken++;
    m_gnbWatch->listeners.emplace(m_gnbWatchToken, [this]() { OnGnbDisposed(); });
    m_mmeWatchToken = m_mmeWatch->nextToken++;
    m_mmeWatch->listeners.emplace(m_mmeWatchToken, [this]() { OnMmeDisposed(); });

    m_binding = std::make_shared<InstallBinding>();
    m_binding->active = true;
    m_binding->realMmeSap = realMmeSap;
    m_binding->realGnbSap = realGnbSap;
    m_binding->mmeWatch = m_mmeWatch;
    m_binding->gnbWatch = m_gnbWatch;

    m_cellId = cellId;
    m_gnbApp = gnbApp;
    m_mmeApp = mmeApp;
    m_gnbS1uAddress = gnbApp->GetGnbS1uAddress();
    m_delayCb = oneWayDelayCb;
    m_realMmeSap = realMmeSap;
    m_realGnbSap = realGnbSap;

    m_mmeProxy = new MmeSapProxy(this);
    m_gnbProxy = new GnbSapProxy(this);

    gnbApp->SetS1apSapMme(m_mmeProxy);
    mmeApp->AddGnb(cellId, m_gnbS1uAddress, m_gnbProxy);
    m_installed = true;
}

bool
NrNtnS1apDelayProxy::CanDeliverUplink() const
{
    return !m_disposed && m_installed && m_binding && m_binding->GetLiveMmeSap() != nullptr;
}

bool
NrNtnS1apDelayProxy::CanDeliverDownlink() const
{
    return !m_disposed && m_installed && m_binding && m_binding->GetLiveGnbSap() != nullptr;
}

void
NrNtnS1apDelayProxy::ScheduleInOrder(Direction dir,
                                     const std::shared_ptr<InstallBinding>& binding,
                                     std::function<void()> deliver)
{
    const bool uplink = (dir == UPLINK);
    if (!binding || binding != m_binding ||
        !(uplink ? CanDeliverUplink() : CanDeliverDownlink()))
    {
        return;
    }

    Time d = GetCurrentOneWayDelay();
    if (binding != m_binding || !(uplink ? CanDeliverUplink() : CanDeliverDownlink()))
    {
        return;
    }

    if (d.IsStrictlyNegative())
    {
        NS_LOG_WARN("Negative feeder one-way delay " << d.As(Time::MS) << " clamped to zero");
        d = Time(0);
    }
    m_lastDelay = d;

    (uplink ? m_ulCount : m_dlCount)++;
    Time& lastDelivery = uplink ? m_lastUlDelivery : m_lastDlDelivery;
    std::deque<EventId>& pending = uplink ? m_pendingUl : m_pendingDl;

    // Deliveries complete in FIFO order, so the expired ones sit at the front
    while (!pending.empty() && pending.front().IsExpired())
    {
        pending.pop_front();
    }

    // SCTP (TS 36.412 / TS 38.412) delivers the messages of a stream in order: when the
    // feeder delay shrinks, a later message waits for the earlier one instead of overtaking
    // it. Events with the same timestamp run in scheduling order.
    const Time now = Simulator::Now();
    Time deliveryTime = now + d;
    if (deliveryTime < lastDelivery)
    {
        NS_LOG_LOGIC("Holding S1-AP message until " << lastDelivery.As(Time::MS)
                                                    << " to preserve in-order delivery");
        deliveryTime = lastDelivery;
    }
    lastDelivery = deliveryTime;
    pending.push_back(Simulator::Schedule(deliveryTime - now, std::move(deliver)));
}

void
NrNtnS1apDelayProxy::CancelPendingDeliveries(Direction dir)
{
    const bool uplink = (dir == UPLINK);
    std::deque<EventId>& pending = uplink ? m_pendingUl : m_pendingDl;
    for (auto& ev : pending)
    {
        ev.Cancel();
    }
    pending.clear();
    (uplink ? m_lastUlDelivery : m_lastDlDelivery) = Seconds(0);
}

void
NrNtnS1apDelayProxy::CancelPendingDeliveries()
{
    CancelPendingDeliveries(UPLINK);
    CancelPendingDeliveries(DOWNLINK);
}

void
NrNtnS1apDelayProxy::Detach()
{
    if (m_binding)
    {
        m_binding->active = false;
        m_binding->realMmeSap = nullptr;
        m_binding->realGnbSap = nullptr;
    }

    CancelPendingDeliveries();

    if (m_gnbWatch && m_gnbWatchToken != 0)
    {
        m_gnbWatch->listeners.erase(m_gnbWatchToken);
    }
    m_gnbWatchToken = 0;

    if (m_mmeWatch && m_mmeWatchToken != 0)
    {
        m_mmeWatch->listeners.erase(m_mmeWatchToken);
    }
    m_mmeWatchToken = 0;

    if (m_installed)
    {
        const bool gnbAlive = (m_gnbApp && m_gnbWatch && !m_gnbWatch->disposed &&
                               m_gnbApp->GetS1apSapGnb() != nullptr);
        const bool mmeAlive = (m_mmeApp && m_mmeWatch && !m_mmeWatch->disposed);

        // Restore real SAP pointers on live peers before deleting proxy SAP instances.
        if (gnbAlive)
        {
            m_gnbApp->SetS1apSapMme(mmeAlive ? m_realMmeSap : nullptr);
        }
        if (mmeAlive)
        {
            const Ipv4Address gnbAddr =
                gnbAlive ? m_gnbApp->GetGnbS1uAddress() : m_gnbS1uAddress;
            m_mmeApp->AddGnb(m_cellId, gnbAddr, gnbAlive ? m_realGnbSap : nullptr);
        }
        m_installed = false;
    }

    delete m_mmeProxy;
    delete m_gnbProxy;
    m_mmeProxy = nullptr;
    m_gnbProxy = nullptr;

    m_binding.reset();
    m_gnbWatch.reset();
    m_mmeWatch.reset();
    m_realMmeSap = nullptr;
    m_realGnbSap = nullptr;
    m_gnbApp = nullptr;
    m_mmeApp = nullptr;
    m_cellId = 0;
    m_gnbS1uAddress = Ipv4Address();
    m_delayCb = DelayProviderCallback();
}

void
NrNtnS1apDelayProxy::OnGnbDisposed()
{
    m_gnbWatchToken = 0;
    if (m_binding)
    {
        m_binding->realGnbSap = nullptr;
    }
    m_realGnbSap = nullptr;
    CancelPendingDeliveries(DOWNLINK);
}

void
NrNtnS1apDelayProxy::OnMmeDisposed()
{
    m_mmeWatchToken = 0;
    if (m_binding)
    {
        m_binding->realMmeSap = nullptr;
    }
    m_realMmeSap = nullptr;
    CancelPendingDeliveries(UPLINK);
}

void
NrNtnS1apDelayProxy::SetFixedOneWayDelay(Time delay)
{
    m_fixedDelay = delay;
}

Time
NrNtnS1apDelayProxy::GetCurrentOneWayDelay() const
{
    if (!m_delayCb.IsNull())
    {
        return m_delayCb();
    }
    return m_fixedDelay;
}

uint32_t
NrNtnS1apDelayProxy::GetUplinkS1apCount() const
{
    return m_ulCount;
}

uint32_t
NrNtnS1apDelayProxy::GetDownlinkS1apCount() const
{
    return m_dlCount;
}

Time
NrNtnS1apDelayProxy::GetLastObservedDelay() const
{
    return m_lastDelay;
}

} // namespace ns3
