// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_HELPER_H
#define NR_NTN_HELPER_H

#include "nr-ntn-kpi-collector.h"
#include "nr-ntn-terminal-presets.h"

#include "ns3/cc-bwp-helper.h"
#include "ns3/ideal-beamforming-helper.h"
#include "ns3/ipv4-interface-container.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-export.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-ntn-cho-algorithm.h"
#include "ns3/nr-ntn-doppler-model.h"
#include "ns3/nr-ntn-f1-split.h"
#include "ns3/nr-ntn-s1ap-socket-proxy.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-ntn-transparent-relay.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/aerospace-common.h"
#include "ns3/aerospace-feeder-link-channel.h"
#include "ns3/aerospace-isl-topology.h"
#include "ns3/aerospace-propagation-loss-model.h"
#include "ns3/aerospace-two-hop-propagation-delay-model.h"
#include "ns3/aerospace-visibility-filter.h"
#include "ns3/object.h"
#include "ns3/propagation-delay-model.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ns3
{

/**
 * @ingroup nr
 * @brief Complete bundle of objects produced by NrNtnHelper::InstallScenario().
 */
struct NR_EXPORT NrNtnScenarioResult
{
    NrNtnOrbitPreset orbitPreset;
    NrNtnTerminalPreset terminalPreset;
    aerospace::AerospacePayloadType payloadType{aerospace::AerospacePayloadType::TRANSPARENT};

    NodeContainer satNodes;
    NodeContainer ueNodes;
    NodeContainer gwNodes;
    Ptr<Node> remoteHost;
    Ipv4Address remoteHostAddr;

    Ptr<NrHelper> nrHelper;
    Ptr<NrPointToPointEpcHelper> epcHelper;
    Ptr<IdealBeamformingHelper> bfHelper;
    Ptr<NrChannelHelper> channelHelper;

    OperationBandInfo bandDl;
    OperationBandInfo bandUl;
    NetDeviceContainer gnbDevs;
    NetDeviceContainer ueDevs;
    Ipv4InterfaceContainer ueIpIfaces;

    Ptr<PropagationDelayModel> delayModel;
    Ptr<AerospaceTwoHopPropagationDelayModel> twoHopDelayModel;
    Ptr<AerospaceVisibilityFilter> visibilityFilter;
    Ptr<AerospaceImpairmentPropagationLossModel> impairmentModel;
    Ptr<NrNtnDopplerModel> dopplerModel;

    std::vector<Ptr<NrNtnTransparentRelay>> relays;
    std::vector<Ptr<AerospaceFeederLinkController>> feederControllers;
    std::vector<Ptr<NrNtnS1apDelayProxy>> s1apProxies;
    std::vector<Ptr<NrNtnF1SplitManager>> f1SplitManagers;
    std::vector<Ptr<NrNtnTimingAdvance>> ueTimingAdvances;
    Ptr<AerospaceIslTopology> islTopology;
    Ptr<NrNtnKpiCollector> kpiCollector;

    uint32_t kOffsetSlots{0};
};

/**
 * @ingroup nr
 * @brief Unified one-stop builder for 3GPP Rel-17/18/19 5G NR NTN scenarios.
 *
 * Assembles orbit (LEO/MEO/GEO via self-contained SGP4/SDP4), payload architecture (Transparent
 * bent-pipe 2-hop, Regenerative Full gNB with S1-AP delay & ISL, or Regenerative Split CU/DU
 * with F1-C/F1-U DDDS), terminal preset (Handheld/VSAT/Backhaul), 3GPP NTN channel + impairments
 * + visibility filter, SIB19 + TA + K_offset, Rel-17 HARQ disabling, 18-bit RLC AM / PDCP,
 * Half-Duplex FDD, NTN CHO + RACH-less HO, and NrNtnKpiCollector.
 */
class NR_EXPORT NrNtnHelper : public Object
{
  public:
    static TypeId GetTypeId();

    NrNtnHelper();
    ~NrNtnHelper() override = default;

    // --- Preset & Architecture Selectors ---
    void SetOrbitPreset(NrNtnOrbitPresetId orbitId);
    void SetOrbitPreset(const NrNtnOrbitPreset& customOrbit);
    void SetTerminalPreset(NrNtnTerminalPresetId terminalId);
    void SetTerminalPreset(const NrNtnTerminalPreset& customTerminal);
    void SetPayloadType(aerospace::AerospacePayloadType payloadType);

    // --- Channel & Impairments ---
    void SetScenario(const std::string& scenario);   //!< e.g. "NTN-Rural", "NTN-Urban"
    void SetCondition(const std::string& condition); //!< e.g. "LOS", "Default"
    void SetShadowingEnabled(bool enabled);
    void SetMinElevationDeg(double minElevDeg);
    void SetRainRateMmHr(double rainRateMmHr);
    void SetBuildingEntryLossEnabled(bool enabled, bool thermallyEfficient = false);
    void SetUseIdealRrc(bool useIdealRrc);

    // --- Protocol Overrides (override preset defaults when explicitly set) ---
    void SetDisableHarqFeedback(bool disable);
    void SetHalfDuplexFdd(bool enable);
    void SetUseNtnRlcAm(bool enable);
    void SetEnableCho(bool enable,
                      NrNtnChoAlgorithm::ChoTriggerMode mode =
                          NrNtnChoAlgorithm::COND_EVENT_ELEVATION);
    void SetEnableRachLessHandover(bool enable);
    void SetEnableIsl(bool enable, uint32_t numPlanes = 1, uint32_t satsPerPlane = 1);
    void SetExtraLinkMarginDb(double marginDb);
    void SetSib19Periodicity(Time period);
    void SetAntennaTrackingInterval(Time period);

    /**
     * @brief Build and wire the complete NTN scenario on the provided node containers.
     *
     * Any container without pre-installed MobilityModel will be populated automatically using
     * SGP4 circular/Walker orbits (satellites) and GeocentricEcefMobilityModel (UEs & gateways).
     *
     * @param satNodes Satellite node container (>= 1 node)
     * @param ueNodes  Ground/mobile UE node container (>= 1 node)
     * @param gwNodes  Optional terrestrial gateway nodes (auto-created at nadir if empty)
     * @param attachUes If true, installs Internet stack, assigns IPv4, and attaches UEs to best sat
     */
    NrNtnScenarioResult InstallScenario(NodeContainer satNodes,
                                        NodeContainer ueNodes,
                                        NodeContainer gwNodes = NodeContainer(),
                                        bool attachUes = true);

  private:
    static void PointAntennasLoop(NetDeviceContainer gnbDevs,
                                  NetDeviceContainer ueDevs,
                                  Time period);

    NrNtnOrbitPreset m_orbitPreset;
    NrNtnTerminalPreset m_terminalPreset;
    aerospace::AerospacePayloadType m_payloadType{aerospace::AerospacePayloadType::TRANSPARENT};

    std::string m_scenario{"NTN-Rural"};
    std::string m_condition{"LOS"};
    bool m_shadowingEnabled{false};
    std::optional<double> m_minElevOverrideDeg;
    double m_rainRateMmHr{0.0};
    bool m_belEnabled{false};
    bool m_belThermallyEfficient{false};
    bool m_useIdealRrc{false};

    std::optional<bool> m_disableHarqOverride;
    std::optional<bool> m_hdFddOverride;
    std::optional<bool> m_useNtnRlcAmOverride;
    bool m_enableCho{false};
    NrNtnChoAlgorithm::ChoTriggerMode m_choMode{NrNtnChoAlgorithm::COND_EVENT_ELEVATION};
    bool m_enableRachLessHo{false};
    bool m_enableIsl{false};
    uint32_t m_islPlanes{1};
    uint32_t m_islSatsPerPlane{1};
    double m_extraLinkMarginDb{0.0};
    Time m_sib19Periodicity{MilliSeconds(80)};
    Time m_antennaTrackInterval{MilliSeconds(200)};
};

} // namespace ns3

#endif // NR_NTN_HELPER_H
