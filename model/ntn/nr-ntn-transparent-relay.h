// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_TRANSPARENT_RELAY_H
#define NR_NTN_TRANSPARENT_RELAY_H

#include "ns3/event-id.h"
#include "ns3/mobility-model.h"
#include "ns3/nr-export.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nstime.h"
#include "ns3/aerospace-feeder-link-channel.h"
#include "ns3/aerospace-two-hop-propagation-delay-model.h"
#include "ns3/object.h"
#include "ns3/ptr.h"

#include <vector>

namespace ns3
{

/**
 * @ingroup nr
 * @brief 3GPP Rel-17/18 Transparent (Bent-Pipe) Satellite Payload Relay Manager.
 *
 * Couples a terrestrial gNB (whose RF aperture is mounted on an orbiting satellite node)
 * with a terrestrial Gateway (GW) via:
 *  - AerospaceTwoHopPropagationDelayModel (exact 2-hop delay d(GW,Sat)/c + T_transponder + d(Sat,UE)/c)
 *  - AerospaceFeederLinkController (Ka/Q/V feeder SNR + rain/cloud + HPA OBO nonlinearity injected
 *    into NrSpectrumPhy::SetFeederSnrCallback on DL & UL PHYs)
 *  - Periodic SIB19 ta-Common / ta-CommonDrift / ephemeris broadcast updates on NrGnbPhy
 *  - Dynamic Feeder-Link Switchover via SwitchGateway(newGwMob)
 */
class NR_EXPORT NrNtnTransparentRelay : public Object
{
  public:
    static TypeId GetTypeId();

    NrNtnTransparentRelay();
    ~NrNtnTransparentRelay() override;
    void DoDispose() override;

    /**
     * @brief Bind gNB device, satellite mobility, initial gateway mobility, shared 2-hop delay
     *        model, and feeder-link RF controller.
     */
    void Configure(Ptr<NrGnbNetDevice> gnbDev,
                   Ptr<const MobilityModel> satMob,
                   Ptr<const MobilityModel> gwMob,
                   Ptr<AerospaceTwoHopPropagationDelayModel> twoHopDelay,
                   Ptr<AerospaceFeederLinkController> feederController);

    /**
     * @brief Register UE devices whose DL NrSpectrumPhy should receive the transparent
     *        feeder-link SNR cascade callback.
     */
    void AttachUeDevice(Ptr<NrUeNetDevice> ueDev);

    /**
     * @brief Execute Feeder-Link Switchover from current Gateway to @p newGwMob, updating
     *        2-hop delay, feeder SNR, and SIB19 ta-Common / K_offset immediately.
     */
    void SwitchGateway(Ptr<const MobilityModel> newGwMob);

    void Start(Time sib19RefreshInterval = MilliSeconds(80));
    void Stop();
    void RefreshSib19AndDelay();

    Ptr<AerospaceFeederLinkController> GetFeederController() const;
    Ptr<AerospaceTwoHopPropagationDelayModel> GetTwoHopDelayModel() const;
    uint32_t GetGatewaySwitchCount() const;
    Time GetCurrentCommonTa() const;

  private:
    double QueryFeederSnrLinear(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b) const;
    void PeriodicRefresh();

    Ptr<NrGnbNetDevice> m_gnbDev;
    Ptr<const MobilityModel> m_satMob;
    Ptr<const MobilityModel> m_gwMob;
    Ptr<AerospaceTwoHopPropagationDelayModel> m_twoHopDelay;
    Ptr<AerospaceFeederLinkController> m_feederController;
    std::vector<Ptr<NrUeNetDevice>> m_ueDevs;

    Time m_refreshInterval{MilliSeconds(80)};
    EventId m_refreshEvent;
    uint32_t m_gwSwitchCount{0};
};

} // namespace ns3

#endif // NR_NTN_TRANSPARENT_RELAY_H
