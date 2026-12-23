// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_DOPPLER_MODEL_H
#define NR_NTN_DOPPLER_MODEL_H

#include "ns3/mobility-model.h"
#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/aerospace-common.h"
#include "ns3/object.h"
#include "ns3/random-variable-stream.h"

#include <utility>

namespace ns3
{

/**
 * @ingroup nr
 * @brief 3GPP TR 38.811 / TR 38.821 NTN Doppler shift, pre-compensation, and OFDM ICI model.
 *
 * Computes instantaneous radial Doppler shift f_D(t) and Doppler rate df_D/dt between a satellite
 * and terminal, models UE/network frequency pre-compensation (NONE, IDEAL, or realistic
 * EPHEMERIS_GNSS residual CFO), and provides OFDM ICI SINR degradation factors.
 */
class NR_EXPORT NrNtnDopplerModel : public Object
{
  public:
    enum PreCompensationMode : uint8_t
    {
        NONE = 0,           //!< No Doppler pre-compensation (full satellite + UE Doppler)
        IDEAL = 1,          //!< Perfect frequency pre-compensation (0 Hz residual CFO)
        EPHEMERIS_GNSS = 2, //!< Realistic pre-comp with residual CFO from GNSS/ephemeris/LO drift
    };

    static TypeId GetTypeId();

    NrNtnDopplerModel();
    ~NrNtnDopplerModel() override = default;

    void SetPreCompensationMode(PreCompensationMode mode);
    PreCompensationMode GetPreCompensationMode() const;

    void SetCarrierFrequencyHz(double freqHz);
    double GetCarrierFrequencyHz() const;

    /**
     * @brief Compute exact radial Doppler shift [Hz]:
     *   f_D = -(f_c / c) * ((p_rx - p_tx) . (v_rx - v_tx)) / |p_rx - p_tx|
     * Positive when approaching, negative when receding.
     */
    static double ComputeRadialDopplerHz(const Vector& txPos,
                                         const Vector& txVel,
                                         const Vector& rxPos,
                                         const Vector& rxVel,
                                         double carrierFreqHz);

    /**
     * @brief Compute radial Doppler shift between two mobility models [Hz].
     */
    double ComputeRawDopplerHz(Ptr<const MobilityModel> txMob,
                               Ptr<const MobilityModel> rxMob) const;

    /**
     * @brief Compute instantaneous Doppler rate df_D/dt [Hz/s] via finite-difference tangent motion.
     */
    double ComputeDopplerRateHzPerSec(Ptr<const MobilityModel> txMob,
                                      Ptr<const MobilityModel> rxMob) const;

    /**
     * @brief Compute residual carrier frequency offset [Hz] after pre-compensation.
     * @param txMob Transmitter mobility model
     * @param rxMob Receiver mobility model
     * @param ephemerisAge Time elapsed since last SIB19 ephemeris epoch
     * @param feederResidualHz Optional residual feeder-link Doppler for transparent payloads [Hz]
     * @return Residual CFO in Hz
     */
    double ComputeResidualCfoHz(Ptr<const MobilityModel> txMob,
                                Ptr<const MobilityModel> rxMob,
                                Time ephemerisAge = Time(0),
                                double feederResidualHz = 0.0) const;

    /**
     * @brief Compute OFDM ICI factors from normalized CFO eps = |cfo| / scs.
     * @return {signalAttenuation = sinc^2(pi*eps), iciPowerFraction = 1 - sinc^2(pi*eps)}
     */
    static std::pair<double, double> ComputeOfdmIciFactors(double residualCfoHz,
                                                           double subcarrierSpacingHz);

    /**
     * @brief Apply OFDM ICI penalty to linear SINR.
     */
    static double ApplyIciToLinearSinr(double linearSinr,
                                       double residualCfoHz,
                                       double subcarrierSpacingHz);

    int64_t AssignStreams(int64_t stream);

  private:
    PreCompensationMode m_preCompMode{EPHEMERIS_GNSS};
    double m_carrierFreqHz{2.0e9};
    double m_loDriftPpm{0.05};              //!< UE local oscillator residual drift [ppm] (3GPP ~0.05-0.1 ppm)
    double m_gnssVelErrorMps{0.5};          //!< Residual UE velocity / ephemeris error [m/s]
    double m_fixedResidualCfoHz{0.0};       //!< Optional deterministic override residual CFO [Hz]
    Ptr<NormalRandomVariable> m_rng;
};

} // namespace ns3

#endif // NR_NTN_DOPPLER_MODEL_H
