// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_TIMING_ADVANCE_H
#define NR_NTN_TIMING_ADVANCE_H

#include "ns3/mobility-model.h"
#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/aerospace-common.h"
#include "ns3/object.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/random-variable-stream.h"

#include <cstdint>

namespace ns3
{

/**
 * @ingroup nr
 * @brief 3GPP TS 38.213 Sec. 4.2 / TS 38.300 Rel-17 NTN Timing Advance (TA) manager.
 *
 * Computes the total uplink timing advance T_TA = T_TA_common + T_TA_UE + T_TA_closedLoop,
 * where:
 *  - T_TA_common compensates the feeder link / reference point delay (from SIB19 ta-Info),
 *  - T_TA_UE compensates the UE-to-satellite service link round-trip delay using GNSS and
 *    ephemeris (with optional Gaussian GNSS position error),
 *  - T_TA_closedLoop accumulates gNB RAR / MAC CE closed-loop timing adjustments.
 */
class NR_EXPORT NrNtnTimingAdvance : public Object
{
  public:
    static TypeId GetTypeId();

    NrNtnTimingAdvance();
    ~NrNtnTimingAdvance() override = default;

    /**
     * @brief Configure the UE and satellite (or gNB) mobility models for open-loop TA.
     */
    void SetUeMobility(Ptr<const MobilityModel> ueMob);
    void SetSatelliteMobility(Ptr<const MobilityModel> satMob);

    /**
     * @brief Optional propagation delay model (e.g., 2-hop transparent) for exact reference RTT.
     */
    void SetPropagationDelayModel(Ptr<const PropagationDelayModel> delayModel);

    /**
     * @brief Update network-broadcast common TA parameters (SIB19 ta-Info).
     */
    void SetTaCommonInfo(const aerospace::AerospaceTaCommonInfo& info);
    aerospace::AerospaceTaCommonInfo GetTaCommonInfo() const;

    /**
     * @brief Update satellite ephemeris and UL sync validity window (SIB19).
     */
    void SetEphemeris(const aerospace::AerospaceEphemerisState& ephemeris);
    bool IsUlSyncValid(Time now) const;

    /**
     * @brief Apply 12-bit RAR timing advance command (TS 38.213 Sec. 4.2, step = 16 * 64 * Tc / 2^mu).
     */
    void ApplyRarTaCommand(uint16_t taCommand12Bit, uint8_t numerology);

    /**
     * @brief Apply 6-bit MAC CE timing advance command (LCID 61, signed offset around 31).
     */
    void ApplyMacCeTaCommand(uint8_t taCommand6Bit, uint8_t numerology);

    /**
     * @brief Reset closed-loop TA adjustment (e.g., upon handover).
     */
    void ResetClosedLoopTa();

    /**
     * @brief Compute instantaneous true one-way propagation delay Tp(t).
     */
    Time GetTrueOneWayDelay() const;

    /**
     * @brief Compute open-loop UE-specific TA = 2 * d_service / c (+ optional GNSS error).
     */
    Time GetUeSpecificTa(Time now) const;

    /**
     * @brief Compute common TA from SIB19 ta-Info at time @p now.
     */
    Time GetCommonTa(Time now) const;

    /**
     * @brief Compute total uplink timing advance T_TA(t) applied by the UE.
     */
    Time GetTotalTa(Time now) const;

    /**
     * @brief Residual timing error delta_TA = 2 * Tp_true - T_TA_applied (zero if ideal).
     */
    Time GetResidualTaError(Time now) const;

    /**
     * @brief Compute minimum cell-specific K_offset slots covering RTT + margin.
     */
    static uint32_t ComputeRequiredKoffsetSlots(Time maxRtt,
                                                Time slotPeriod,
                                                uint32_t marginSlots = 2);

    /**
     * @brief Compute NR basic time unit Tc = 1 / (480e3 * 4096) seconds (~0.509 ns).
     */
    static constexpr double NR_TC_SECONDS = 1.0 / (480000.0 * 4096.0);

    int64_t AssignStreams(int64_t stream);

  private:
    Ptr<const MobilityModel> m_ueMob;
    Ptr<const MobilityModel> m_satMob;
    Ptr<const PropagationDelayModel> m_delayModel;

    aerospace::AerospaceTaCommonInfo m_taCommon{};
    aerospace::AerospaceEphemerisState m_ephemeris{};
    bool m_hasEphemeris{false};

    double m_closedLoopTaSec{0.0};    //!< Closed-loop TA adjustment [s]
    double m_gnssErrorStdM{0.0};      //!< 1-sigma GNSS range estimation error [m] (0 = ideal)
    double m_cachedGnssErrSec{0.0};   //!< Realized round-trip GNSS timing bias [s]
    bool m_useIdealOpenLoopTa{true};  //!< Use live satellite distance if ephemeris not loaded
    Ptr<NormalRandomVariable> m_rng;
};

} // namespace ns3

#endif // NR_NTN_TIMING_ADVANCE_H
