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
        const Time d = m_owner->GetCurrentOneWayDelay();
        m_owner->m_ulCount++;
        m_owner->m_lastDelay = d;
        Simulator::Schedule(d,
                            &NrEpcS1apSapMme::InitialUeMessage,
                            m_owner->m_realMmeSap,
                            mmeUeS1Id,
                            gnbUeS1Id,
                            stmsi,
                            ecgi);
    }

    void ErabReleaseIndication(uint64_t mmeUeS1Id,
                               uint16_t gnbUeS1Id,
                               std::list<ErabToBeReleasedIndication> erabToBeReleaseIndication)
        override
    {
        const Time d = m_owner->GetCurrentOneWayDelay();
        m_owner->m_ulCount++;
        m_owner->m_lastDelay = d;
        Simulator::Schedule(d,
                            &NrEpcS1apSapMme::ErabReleaseIndication,
                            m_owner->m_realMmeSap,
                            mmeUeS1Id,
                            gnbUeS1Id,
                            erabToBeReleaseIndication);
    }

    void InitialContextSetupResponse(uint64_t mmeUeS1Id,
                                     uint16_t gnbUeS1Id,
                                     std::list<ErabSetupItem> erabSetupList) override
    {
        const Time d = m_owner->GetCurrentOneWayDelay();
        m_owner->m_ulCount++;
        m_owner->m_lastDelay = d;
        Simulator::Schedule(d,
                            &NrEpcS1apSapMme::InitialContextSetupResponse,
                            m_owner->m_realMmeSap,
                            mmeUeS1Id,
                            gnbUeS1Id,
                            erabSetupList);
    }

    void PathSwitchRequest(
        uint64_t gnbUeS1Id,
        uint64_t mmeUeS1Id,
        uint16_t gci,
        std::list<ErabSwitchedInDownlinkItem> erabToBeSwitchedInDownlinkList) override
    {
        const Time d = m_owner->GetCurrentOneWayDelay();
        m_owner->m_ulCount++;
        m_owner->m_lastDelay = d;
        Simulator::Schedule(d,
                            &NrEpcS1apSapMme::PathSwitchRequest,
                            m_owner->m_realMmeSap,
                            gnbUeS1Id,
                            mmeUeS1Id,
                            gci,
                            erabToBeSwitchedInDownlinkList);
    }

    void UeContextReleaseComplete(uint64_t mmeUeS1Id, uint16_t gnbUeS1Id) override
    {
        const Time d = m_owner->GetCurrentOneWayDelay();
        m_owner->m_ulCount++;
        m_owner->m_lastDelay = d;
        Simulator::Schedule(d,
                            &NrEpcS1apSapMme::UeContextReleaseComplete,
                            m_owner->m_realMmeSap,
                            mmeUeS1Id,
                            gnbUeS1Id);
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
        const Time d = m_owner->GetCurrentOneWayDelay();
        m_owner->m_dlCount++;
        m_owner->m_lastDelay = d;
        Simulator::Schedule(d,
                            &NrEpcS1apSapGnb::InitialContextSetupRequest,
                            m_owner->m_realGnbSap,
                            mmeUeS1Id,
                            gnbUeS1Id,
                            erabToBeSetupList);
    }

    void PathSwitchRequestAcknowledge(
        uint64_t gnbUeS1Id,
        uint64_t mmeUeS1Id,
        uint16_t cgi,
        std::list<ErabSwitchedInUplinkItem> erabToBeSwitchedInUplinkList) override
    {
        const Time d = m_owner->GetCurrentOneWayDelay();
        m_owner->m_dlCount++;
        m_owner->m_lastDelay = d;
        Simulator::Schedule(d,
                            &NrEpcS1apSapGnb::PathSwitchRequestAcknowledge,
                            m_owner->m_realGnbSap,
                            gnbUeS1Id,
                            mmeUeS1Id,
                            cgi,
                            erabToBeSwitchedInUplinkList);
    }

    void UeContextReleaseCommand(uint64_t mmeUeS1Id, uint16_t gnbUeS1Id) override
    {
        const Time d = m_owner->GetCurrentOneWayDelay();
        m_owner->m_dlCount++;
        m_owner->m_lastDelay = d;
        Simulator::Schedule(d,
                            &NrEpcS1apSapGnb::UeContextReleaseCommand,
                            m_owner->m_realGnbSap,
                            mmeUeS1Id,
                            gnbUeS1Id);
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
    delete m_mmeProxy;
    delete m_gnbProxy;
    m_mmeProxy = nullptr;
    m_gnbProxy = nullptr;
}

void
NrNtnS1apDelayProxy::DoDispose()
{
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
