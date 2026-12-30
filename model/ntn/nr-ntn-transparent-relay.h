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
     * @brief Register a UE device associated with this satellite relay.
     *
     * Transparent feeder-link SNR callbacks remain bound to each satellite gNB's SpectrumPHYs
     * rather than overwriting per-UE callbacks, so multi-satellite constellations and handovers
     * resolve each link's own transmitting or receiving satellite feeder controller
     * (3GPP TR 38.821 Sec. 5.1, Sec. 6.1.1).
     *
     * @param ueDev UE net device associated with this relay.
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
    /**
     * Resolve this satellite's instantaneous feeder-link SNR for a link between @p a and @p b.
     *
     * @param a First endpoint mobility model (typically TX mobility).
     * @param b Second endpoint mobility model (typically RX mobility).
     * @return Instantaneous feeder-link SNR in linear scale, or 0.0 when non-null endpoints do not
     *         include this relay's satellite mobility model.
     */
    double QueryFeederSnrLinear(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b) const;

    /**
     * Detach this relay's feeder-link SNR callback from all SpectrumPHYs of the bound gNB.
     */
    void DetachGnbFeederSnrCallbacks();

    /**
     * Resolve the primary DL PHY of the bound gNB device (falling back to BWP 0).
     *
     * @return Primary gNB PHY pointer, or nullptr if no gNB device is bound.
     */
    Ptr<NrGnbPhy> GetPrimaryGnbPhy() const;

    /**
     * Collect all UE devices associated with this relay or registered on the bound gNB
     * (excluding UEs currently attached to a different cell).
     *
     * @return Deduplicated vector of associated UE net devices.
     */
    std::vector<Ptr<NrUeNetDevice>> CollectAssociatedUeDevices() const;

    /**
     * Flush retarded one-way propagation delay history on all associated UEs'
     * NrNtnTimingAdvance instances and record the post-switchover delay sample.
     */
    void FlushUeRetardedDelayHistory();

    /**
     * Enlarge CellSpecificKoffset on all bound gNB PHYs (scaled by each BWP's slot period)
     * whenever post-switchover two-hop RTT exceeds the currently configured K_offset
     * (3GPP TS 38.213 Sec. 4.1).
     */
    void UpdateCellSpecificKoffset();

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
