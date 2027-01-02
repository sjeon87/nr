// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_TIMING_ADVANCE_H
#define NR_NTN_TIMING_ADVANCE_H

#include "nr-ntn-common.h"

#include "ns3/mobility-model.h"
#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/random-variable-stream.h"

#include <cstdint>
#include <deque>
#include <utility>

namespace ns3
{

/**
 * @ingroup nr
 * @brief 3GPP TS 38.213 Sec. 4.2 / TS 38.300 Rel-17 NTN Timing Advance (TA) manager.
 *
 * Computes the total uplink timing advance
 * T_TA = (N_TA + N_TA_adj_common + N_TA_adj_UE + N_TA_offset) * Tc, where:
 *  - N_TA_adj_common compensates the feeder link / reference point delay (from SIB19 ta-Info),
 *  - N_TA_adj_UE compensates the UE-to-satellite service link round-trip delay using GNSS and
 *    ephemeris (with optional Gaussian GNSS position error),
 *  - N_TA accumulates gNB RAR (12-bit unsigned) and MAC CE (6-bit signed) closed-loop timing
 *    adjustments,
 *  - N_TA_offset is the cell-specific fixed timing advance offset in Tc units (TS 38.133
 *    Table 7.1.2-2; e.g., 0, 13792, 25600, 39936).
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
    void SetTaCommonInfo(const NrNtnTaCommonInfo& info);
    NrNtnTaCommonInfo GetTaCommonInfo() const;

    /**
     * @brief Clear cached network common TA parameters (e.g., on handover to a cell without
     *        SIB19 / ntn-Config-r17 per 3GPP TS 38.331 Sec. 5.3.5.5.2).
     */
    void ClearTaCommonInfo();

    /**
     * @brief Update satellite ephemeris and UL sync validity window (SIB19).
     */
    void SetEphemeris(const NrNtnEphemerisState& ephemeris);

    /**
     * @brief Clear cached satellite ephemeris and mark ephemeris as unloaded (e.g., on handover
     *        to a cell without SIB19 / ntn-Config-r17 per 3GPP TS 38.331 Sec. 5.3.5.5.2).
     */
    void ClearEphemeris();

    /**
     * @brief Check whether satellite ephemeris assistance is currently loaded.
     *
     * @return True if ephemeris has been loaded and not cleared, false otherwise.
     */
    bool HasEphemeris() const;

    /**
     * @brief Get the currently cached satellite ephemeris state.
     *
     * @return Cached satellite ephemeris state (default-initialized when unloaded).
     */
    NrNtnEphemerisState GetEphemeris() const;

    bool IsUlSyncValid(Time now) const;

    /**
     * @brief Apply 12-bit unsigned RAR timing advance command (TS 38.213 Sec. 4.2).
     *
     * Sets N_TA = T_A * 16 * 64 / 2^mu (in Tc units) for unsigned T_A in {0..3846},
     * overwriting any previous RAR and MAC CE closed-loop timing advance adjustment.
     *
     * @param taCommand12Bit Unsigned 12-bit RAR TA command T_A in {0..3846}.
     * @param numerology Active UL BWP NR subcarrier spacing numerology mu (SCS = 15 * 2^mu kHz).
     */
    void ApplyRarTaCommand(uint16_t taCommand12Bit, uint8_t numerology);

    /**
     * @brief Apply 6-bit MAC CE timing advance command (LCID 61, signed offset around 31).
     *
     * @param taCommand6Bit 6-bit MAC CE TA command T_A in {0..63} (delta = T_A - 31).
     * @param numerology Active UL BWP NR subcarrier spacing numerology mu (SCS = 15 * 2^mu kHz).
     */
    void ApplyMacCeTaCommand(uint8_t taCommand6Bit, uint8_t numerology);

    /**
     * @brief Compute the 3GPP TS 38.213 Sec. 4.2 TA command step duration 16 * 64 * Tc / 2^mu.
     *
     * @param numerology Active UL BWP subcarrier spacing numerology mu (0..6).
     * @return Timing advance command step duration in seconds.
     */
    static double GetTaCommandStepSec(uint8_t numerology);

    /**
     * @brief Configure 1-sigma UE GNSS range estimation error standard deviation.
     *
     * Invalidates any previously cached GNSS timing bias when the configured value changes so
     * resetting to 0.0 immediately restores ideal zero-bias TA and changing to a new positive
     * standard deviation triggers a fresh lazy realization on the next TA evaluation.
     *
     * @param stdM Standard deviation of UE GNSS position error in meters (must be >= 0.0).
     */
    void SetGnssErrorStdMeters(double stdM);

    /**
     * @brief Get configured 1-sigma UE GNSS range estimation error standard deviation.
     *
     * @return Standard deviation of UE GNSS position error in meters.
     */
    double GetGnssErrorStdMeters() const;

    /**
     * @brief Configure fixed timing advance offset N_TA_offset in Tc units (TS 38.213 Sec. 4.2).
     *
     * @param nTaOffsetTc Fixed timing advance offset in Tc units (e.g., 0, 13792, 25600, 39936).
     */
    void SetNTaOffsetTc(uint32_t nTaOffsetTc);

    /**
     * @brief Get configured fixed timing advance offset N_TA_offset in Tc units.
     *
     * @return Fixed timing advance offset in Tc units.
     */
    uint32_t GetNTaOffsetTc() const;

    /**
     * @brief Convert a fixed timing advance offset N_TA_offset in Tc units to a Time duration
     *        (3GPP TS 38.213 Sec. 4.2 / TS 38.133 Table 7.1.2-2).
     *
     * @param nTaOffsetTc Fixed timing advance offset in Tc units.
     * @return Timing advance offset duration N_TA_offset * Tc.
     */
    static Time TaOffsetFromTc(uint32_t nTaOffsetTc);

    /**
     * @brief Get fixed timing advance offset N_TA_offset * Tc as a Time duration.
     *
     * @return Timing advance offset duration.
     */
    Time GetTaOffset() const;

    /**
     * @brief Reset closed-loop TA adjustment (e.g., upon handover).
     */
    void ResetClosedLoopTa();

    /**
     * @brief Compute instantaneous true one-way propagation delay Tp(t).
     *
     * @return Instantaneous one-way propagation delay at Simulator::Now().
     */
    Time GetTrueOneWayDelay() const;

    /**
     * @brief Record the instantaneous propagation delay sample (Simulator::Now(), Tp(now)) into
     *        the retarded-time history buffer.
     */
    void RecordOneWayDelaySample() const;

    /**
     * @brief Flush all recorded retarded one-way propagation delay samples.
     *
     * Call after an in-place propagation delay step discontinuity (e.g., transparent feeder-link
     * gateway switchover per 3GPP TR 38.821 Sec. 5.1 and Sec. 6.2.1) so GetRetardedOneWayDelay()
     * does not linearly interpolate across pre- and post-switchover delays.
     */
    void ResetDelayHistory();

    /**
     * @brief Evaluate one-way propagation delay Tp(txTime) at a retarded transmission instant.
     *
     * MultiModelSpectrumChannel::StartTx() evaluates propagation delay at gNB transmission time
     * t_tx = N * T_slot rather than UE reception time (~t_tx + Tp). Interpolating recorded
     * (t, Tp(t)) samples (or backward-extrapolating dTp/dt before the earliest recorded sample)
     * aligns UE DL slot boundaries to t_tx + Tp(t_tx) across 1-hop and 2-hop NTN orbits.
     *
     * @param txTime Retarded transmission timestamp t_tx to evaluate Tp at.
     * @return Estimated one-way propagation delay Tp(txTime).
     */
    Time GetRetardedOneWayDelay(Time txTime) const;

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
     * @brief Residual timing error delta_TA = (2 * Tp_true + N_TA_offset * Tc) - T_TA_applied
     *        (zero if ideal).
     *
     * @param now Evaluation simulation time.
     * @return Residual timing error relative to the target UL frame boundary.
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

    /**
     * @brief Maximum valid 12-bit RAR TA command index T_A per 3GPP TS 38.213 Sec. 4.2.
     */
    static constexpr uint16_t MAX_RAR_TA_COMMAND = 3846;

    int64_t AssignStreams(int64_t stream);

  private:
    /**
     * @brief Return the realized round-trip GNSS timing bias, lazily sampling once when
     *        GnssErrorStdMeters > 0 and no realization is cached yet.
     *
     * @return Realized round-trip GNSS timing bias in seconds (0.0 when GnssErrorStdMeters == 0).
     */
    double GetGnssTimingBiasSec() const;

    Ptr<const MobilityModel> m_ueMob;
    Ptr<const MobilityModel> m_satMob;
    Ptr<const PropagationDelayModel> m_delayModel;

    NrNtnTaCommonInfo m_taCommon{};
    NrNtnEphemerisState m_ephemeris{};
    bool m_hasEphemeris{false};

    double m_closedLoopTaSec{0.0};    //!< Closed-loop TA adjustment [s]
    uint32_t m_nTaOffsetTc{0};        ///< Fixed N_TA_offset in Tc units (TS 38.213 Sec. 4.2)
    double m_gnssErrorStdM{0.0};      //!< 1-sigma GNSS range estimation error [m] (0 = ideal)
    bool m_useIdealOpenLoopTa{true};  //!< Use live satellite distance if ephemeris not loaded
    Ptr<NormalRandomVariable> m_rng;
    mutable double m_cachedGnssErrSec{0.0};  ///< Realized round-trip GNSS timing bias [s]
    mutable bool m_hasSampledGnssErr{false}; ///< Whether m_cachedGnssErrSec has been realized
    mutable std::deque<std::pair<Time, Time>>
        m_delayHistory; ///< Monotonic (t, Tp(t)) samples for retarded-time evaluation
};

} // namespace ns3

#endif // NR_NTN_TIMING_ADVANCE_H
