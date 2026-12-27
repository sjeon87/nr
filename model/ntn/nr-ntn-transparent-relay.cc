// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-transparent-relay.h"

#include "ns3/aerospace-common.h"
#include "ns3/log.h"
#include "ns3/nr-gnb-phy.h"
#include "ns3/nr-spectrum-phy.h"
#include "ns3/simulator.h"

#include <algorithm>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnTransparentRelay");
NS_OBJECT_ENSURE_REGISTERED(NrNtnTransparentRelay);

TypeId
NrNtnTransparentRelay::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrNtnTransparentRelay")
                            .SetParent<Object>()
                            .SetGroupName("Nr")
                            .AddConstructor<NrNtnTransparentRelay>();
    return tid;
}

NrNtnTransparentRelay::NrNtnTransparentRelay() = default;

NrNtnTransparentRelay::~NrNtnTransparentRelay()
{
    Stop();
    DetachGnbFeederSnrCallbacks();
}

void
NrNtnTransparentRelay::DoDispose()
{
    Stop();
    DetachGnbFeederSnrCallbacks();
    m_gnbDev = nullptr;
    m_satMob = nullptr;
    m_gwMob = nullptr;
    m_twoHopDelay = nullptr;
    m_feederController = nullptr;
    m_ueDevs.clear();
    Object::DoDispose();
}

void
NrNtnTransparentRelay::DetachGnbFeederSnrCallbacks()
{
    if (!m_gnbDev)
    {
        return;
    }
    for (uint32_t i = 0; i < m_gnbDev->GetCcMapSize(); ++i)
    {
        Ptr<NrGnbPhy> phy = m_gnbDev->GetPhy(i);
        if (phy && phy->GetSpectrumPhy())
        {
            phy->GetSpectrumPhy()->SetFeederSnrCallback(
                MakeNullCallback<double, Ptr<const MobilityModel>, Ptr<const MobilityModel>>());
        }
    }
}

void
NrNtnTransparentRelay::Configure(Ptr<NrGnbNetDevice> gnbDev,
                                 Ptr<const MobilityModel> satMob,
                                 Ptr<const MobilityModel> gwMob,
                                 Ptr<AerospaceTwoHopPropagationDelayModel> twoHopDelay,
                                 Ptr<AerospaceFeederLinkController> feederController)
{
    if (m_gnbDev && m_gnbDev != gnbDev)
    {
        DetachGnbFeederSnrCallbacks();
    }
    m_gnbDev = gnbDev;
    m_satMob = satMob;
    m_gwMob = gwMob;
    m_twoHopDelay = twoHopDelay;
    m_feederController = feederController;

    if (m_twoHopDelay && m_satMob && m_gwMob)
    {
        m_twoHopDelay->SetGatewayForSatellite(m_satMob, m_gwMob);
    }
    if (m_feederController && m_satMob && m_gwMob)
    {
        m_feederController->Configure(m_satMob, m_gwMob);
    }

    // Attach feeder SNR callback on all gNB UL/DL SpectrumPHYs
    if (m_gnbDev)
    {
        for (uint32_t i = 0; i < m_gnbDev->GetCcMapSize(); ++i)
        {
            Ptr<NrGnbPhy> phy = m_gnbDev->GetPhy(i);
            if (phy && phy->GetSpectrumPhy())
            {
                phy->GetSpectrumPhy()->SetFeederSnrCallback(
                    MakeCallback(&NrNtnTransparentRelay::QueryFeederSnrLinear, this));
            }
        }
    }

    RefreshSib19AndDelay();
}

void
NrNtnTransparentRelay::AttachUeDevice(Ptr<NrUeNetDevice> ueDev)
{
    if (!ueDev)
    {
        return;
    }
    if (std::find(m_ueDevs.begin(), m_ueDevs.end(), ueDev) == m_ueDevs.end())
    {
        m_ueDevs.push_back(ueDev);
    }
    // Feeder-link SNR callbacks stay bound to each satellite gNB's SpectrumPHYs so
    // NrSpectrumPhy::StartRx resolves the transmitting satellite on DL via txSpecPhy
    // and the receiving satellite on UL directly (3GPP TR 38.821 Sec. 5.1, Sec. 6.1.1).
}

void
NrNtnTransparentRelay::SwitchGateway(Ptr<const MobilityModel> newGwMob)
{
    NS_LOG_INFO("Transparent payload Feeder-Link Switchover at " << Simulator::Now());
    m_gwMob = newGwMob;
    ++m_gwSwitchCount;
    if (m_twoHopDelay && m_satMob)
    {
        m_twoHopDelay->SwitchGateway(m_satMob, m_gwMob);
    }
    if (m_feederController)
    {
        m_feederController->SwitchGateway(m_gwMob);
    }
    if (m_gnbDev)
    {
        for (uint32_t i = 0; i < m_gnbDev->GetCcMapSize(); ++i)
        {
            Ptr<NrGnbPhy> phy = m_gnbDev->GetPhy(i);
            if (phy && phy->GetSpectrumPhy())
            {
                phy->GetSpectrumPhy()->NotifyFeederSwitchover();
            }
        }
    }
    RefreshSib19AndDelay();
}

void
NrNtnTransparentRelay::Start(Time sib19RefreshInterval)
{
    m_refreshInterval = sib19RefreshInterval;
    Stop();
    RefreshSib19AndDelay();
    if (m_refreshInterval > Time(0))
    {
        m_refreshEvent = Simulator::Schedule(m_refreshInterval,
                                             &NrNtnTransparentRelay::PeriodicRefresh,
                                             this);
    }
}

void
NrNtnTransparentRelay::Stop()
{
    if (m_refreshEvent.IsPending())
    {
        Simulator::Cancel(m_refreshEvent);
    }
}

void
NrNtnTransparentRelay::PeriodicRefresh()
{
    RefreshSib19AndDelay();
    if (m_refreshInterval > Time(0))
    {
        m_refreshEvent = Simulator::Schedule(m_refreshInterval,
                                             &NrNtnTransparentRelay::PeriodicRefresh,
                                             this);
    }
}

void
NrNtnTransparentRelay::RefreshSib19AndDelay()
{
    if (m_feederController)
    {
        m_feederController->UpdateNow();
    }
    if (!m_gnbDev || !m_satMob)
    {
        return;
    }

    const Vector satPos = aerospace::GetEcefPosition(m_satMob);
    const Vector satVel = m_satMob->GetVelocity();
    const Time taCommon = GetCurrentCommonTa();

    // Compute common TA drift rate = 2 * radial_feeder_speed / c [s/s]
    double taDrift = 0.0;
    if (m_gwMob)
    {
        const Vector gwPos = aerospace::GetEcefPosition(m_gwMob);
        const Vector gwVel = m_gwMob->GetVelocity();
        Vector diff(satPos.x - gwPos.x, satPos.y - gwPos.y, satPos.z - gwPos.z);
        const double d = diff.GetLength();
        if (d > 1.0)
        {
            const double relDot = diff.x * (satVel.x - gwVel.x) + diff.y * (satVel.y - gwVel.y) +
                                  diff.z * (satVel.z - gwVel.z);
            taDrift = 2.0 * (relDot / d) / aerospace::SPEED_OF_LIGHT_MPS;
        }
    }

    Ptr<NrGnbPhy> primaryPhy = m_gnbDev->GetPhy(0);
    if (primaryPhy)
    {
        NrRrcSap::SystemInformationBlockType19 sib19 = primaryPhy->GetSib19();
        sib19.satPositionEcef = satPos;
        sib19.satVelocityEcef = satVel;
        sib19.epochTime = Simulator::Now();
        sib19.taCommonSec = taCommon.GetSeconds();
        sib19.taCommonDriftSecPerSec = taDrift;
        sib19.ntnUlSyncValidityDuration = Seconds(60);
        primaryPhy->SetSib19(sib19);
        primaryPhy->SetSib19Periodicity(m_refreshInterval);
    }
}

double
NrNtnTransparentRelay::QueryFeederSnrLinear(Ptr<const MobilityModel> a,
                                            Ptr<const MobilityModel> b) const
{
    if (!m_feederController)
    {
        return 0.0;
    }
    if (m_satMob && (a || b) && a != m_satMob && b != m_satMob)
    {
        return 0.0;
    }
    return m_feederController->ComputeFeederSnrLinear();
}

Ptr<AerospaceFeederLinkController>
NrNtnTransparentRelay::GetFeederController() const
{
    return m_feederController;
}

Ptr<AerospaceTwoHopPropagationDelayModel>
NrNtnTransparentRelay::GetTwoHopDelayModel() const
{
    return m_twoHopDelay;
}

uint32_t
NrNtnTransparentRelay::GetGatewaySwitchCount() const
{
    return m_gwSwitchCount;
}

Time
NrNtnTransparentRelay::GetCurrentCommonTa() const
{
    if (m_twoHopDelay && m_satMob)
    {
        return m_twoHopDelay->GetFeederRoundTripDelay(m_satMob);
    }
    if (m_feederController)
    {
        return m_feederController->GetCurrentOneWayDelay() * 2;
    }
    return Seconds(0);
}

} // namespace ns3
