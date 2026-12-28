// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-s1ap-socket-proxy.h"

#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnS1apDelayProxy");
NS_OBJECT_ENSURE_REGISTERED(NrNtnS1apDelayProxy);

class NrNtnS1apDelayProxy::MmeSapProxy : public NrEpcS1apSapMme
{
  public:
    explicit MmeSapProxy(NrNtnS1apDelayProxy* owner)
        : m_owner(owner)
    {
    }

    void InitialUeMessage(uint64_t mmeUeS1Id,
                          uint16_t gnbUeS1Id,
                          uint64_t stmsi,
                          uint16_t ecgi) override
    {
        NrNtnS1apDelayProxy* owner = m_owner;
        m_owner->ScheduleInOrder(UPLINK, [owner, mmeUeS1Id, gnbUeS1Id, stmsi, ecgi]() {
            if (owner->m_realMmeSap != nullptr)
            {
                owner->m_realMmeSap->InitialUeMessage(mmeUeS1Id, gnbUeS1Id, stmsi, ecgi);
            }
        });
    }

    void ErabReleaseIndication(uint64_t mmeUeS1Id,
                               uint16_t gnbUeS1Id,
                               std::list<ErabToBeReleasedIndication> erabToBeReleaseIndication)
        override
    {
        NrNtnS1apDelayProxy* owner = m_owner;
        m_owner->ScheduleInOrder(
            UPLINK,
            [owner, mmeUeS1Id, gnbUeS1Id, erabToBeReleaseIndication]() {
                if (owner->m_realMmeSap != nullptr)
                {
                    owner->m_realMmeSap->ErabReleaseIndication(mmeUeS1Id,
                                                               gnbUeS1Id,
                                                               erabToBeReleaseIndication);
                }
            });
    }

    void InitialContextSetupResponse(uint64_t mmeUeS1Id,
                                     uint16_t gnbUeS1Id,
                                     std::list<ErabSetupItem> erabSetupList) override
    {
        NrNtnS1apDelayProxy* owner = m_owner;
        m_owner->ScheduleInOrder(UPLINK, [owner, mmeUeS1Id, gnbUeS1Id, erabSetupList]() {
            if (owner->m_realMmeSap != nullptr)
            {
                owner->m_realMmeSap->InitialContextSetupResponse(mmeUeS1Id,
                                                                 gnbUeS1Id,
                                                                 erabSetupList);
            }
        });
    }

    void PathSwitchRequest(
        uint64_t gnbUeS1Id,
        uint64_t mmeUeS1Id,
        uint16_t gci,
        std::list<ErabSwitchedInDownlinkItem> erabToBeSwitchedInDownlinkList) override
    {
        NrNtnS1apDelayProxy* owner = m_owner;
        m_owner->ScheduleInOrder(
            UPLINK,
            [owner, gnbUeS1Id, mmeUeS1Id, gci, erabToBeSwitchedInDownlinkList]() {
                if (owner->m_realMmeSap != nullptr)
                {
                    owner->m_realMmeSap->PathSwitchRequest(gnbUeS1Id,
                                                           mmeUeS1Id,
                                                           gci,
                                                           erabToBeSwitchedInDownlinkList);
                }
            });
    }

    void UeContextReleaseComplete(uint64_t mmeUeS1Id, uint16_t gnbUeS1Id) override
    {
        NrNtnS1apDelayProxy* owner = m_owner;
        m_owner->ScheduleInOrder(UPLINK, [owner, mmeUeS1Id, gnbUeS1Id]() {
            if (owner->m_realMmeSap != nullptr)
            {
                owner->m_realMmeSap->UeContextReleaseComplete(mmeUeS1Id, gnbUeS1Id);
            }
        });
    }

  private:
    NrNtnS1apDelayProxy* m_owner;
};

class NrNtnS1apDelayProxy::GnbSapProxy : public NrEpcS1apSapGnb
{
  public:
    explicit GnbSapProxy(NrNtnS1apDelayProxy* owner)
        : m_owner(owner)
    {
    }

    void InitialContextSetupRequest(uint64_t mmeUeS1Id,
                                    uint16_t gnbUeS1Id,
                                    std::list<ErabToBeSetupItem> erabToBeSetupList) override
    {
        NrNtnS1apDelayProxy* owner = m_owner;
        m_owner->ScheduleInOrder(DOWNLINK, [owner, mmeUeS1Id, gnbUeS1Id, erabToBeSetupList]() {
            if (owner->m_realGnbSap != nullptr)
            {
                owner->m_realGnbSap->InitialContextSetupRequest(mmeUeS1Id,
                                                                gnbUeS1Id,
                                                                erabToBeSetupList);
            }
        });
    }

    void PathSwitchRequestAcknowledge(
        uint64_t gnbUeS1Id,
        uint64_t mmeUeS1Id,
        uint16_t cgi,
        std::list<ErabSwitchedInUplinkItem> erabToBeSwitchedInUplinkList) override
    {
        NrNtnS1apDelayProxy* owner = m_owner;
        m_owner->ScheduleInOrder(
            DOWNLINK,
            [owner, gnbUeS1Id, mmeUeS1Id, cgi, erabToBeSwitchedInUplinkList]() {
                if (owner->m_realGnbSap != nullptr)
                {
                    owner->m_realGnbSap->PathSwitchRequestAcknowledge(
                        gnbUeS1Id,
                        mmeUeS1Id,
                        cgi,
                        erabToBeSwitchedInUplinkList);
                }
            });
    }

    void UeContextReleaseCommand(uint64_t mmeUeS1Id, uint16_t gnbUeS1Id) override
    {
        NrNtnS1apDelayProxy* owner = m_owner;
        m_owner->ScheduleInOrder(DOWNLINK, [owner, mmeUeS1Id, gnbUeS1Id]() {
            if (owner->m_realGnbSap != nullptr)
            {
                owner->m_realGnbSap->UeContextReleaseCommand(mmeUeS1Id, gnbUeS1Id);
            }
        });
    }

  private:
    NrNtnS1apDelayProxy* m_owner;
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
    CancelPendingDeliveries();
    delete m_mmeProxy;
    delete m_gnbProxy;
    m_mmeProxy = nullptr;
    m_gnbProxy = nullptr;
}

void
NrNtnS1apDelayProxy::DoDispose()
{
    // In-flight deliveries hold the raw SAP pointers released below
    CancelPendingDeliveries();
    delete m_mmeProxy;
    delete m_gnbProxy;
    m_mmeProxy = nullptr;
    m_gnbProxy = nullptr;
    m_realMmeSap = nullptr;
    m_realGnbSap = nullptr;
    Object::DoDispose();
}

void
NrNtnS1apDelayProxy::Install(uint16_t cellId,
                             Ptr<NrEpcGnbApplication> gnbApp,
                             Ptr<NrEpcMmeApplication> mmeApp,
                             DelayProviderCallback oneWayDelayCb)
{
    NS_ABORT_MSG_IF(!gnbApp || !mmeApp, "gnbApp and mmeApp must be non-null");
    m_delayCb = oneWayDelayCb;
    m_realMmeSap = mmeApp->GetS1apSapMme();
    m_realGnbSap = gnbApp->GetS1apSapGnb();

    delete m_mmeProxy;
    delete m_gnbProxy;
    m_mmeProxy = new MmeSapProxy(this);
    m_gnbProxy = new GnbSapProxy(this);

    gnbApp->SetS1apSapMme(m_mmeProxy);
    mmeApp->AddGnb(cellId, gnbApp->GetGnbS1uAddress(), m_gnbProxy);
}

void
NrNtnS1apDelayProxy::ScheduleInOrder(Direction dir, std::function<void()> deliver)
{
    Time d = GetCurrentOneWayDelay();
    if (d.IsStrictlyNegative())
    {
        NS_LOG_WARN("Negative feeder one-way delay " << d.As(Time::MS) << " clamped to zero");
        d = Time(0);
    }
    m_lastDelay = d;

    const bool uplink = (dir == UPLINK);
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
NrNtnS1apDelayProxy::CancelPendingDeliveries()
{
    for (auto* pending : {&m_pendingUl, &m_pendingDl})
    {
        for (auto& ev : *pending)
        {
            ev.Cancel();
        }
        pending->clear();
    }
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
