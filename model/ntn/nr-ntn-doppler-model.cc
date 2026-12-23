// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-doppler-model.h"

#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/log.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnDopplerModel");

NS_OBJECT_ENSURE_REGISTERED(NrNtnDopplerModel);

TypeId
NrNtnDopplerModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrNtnDopplerModel")
            .SetParent<Object>()
            .SetGroupName("Nr")
            .AddConstructor<NrNtnDopplerModel>()
            .AddAttribute("PreCompensationMode",
                          "Doppler pre-compensation strategy: NONE, IDEAL, or EPHEMERIS_GNSS.",
                          EnumValue(PreCompensationMode::EPHEMERIS_GNSS),
                          MakeEnumAccessor<PreCompensationMode>(
                              &NrNtnDopplerModel::SetPreCompensationMode,
                              &NrNtnDopplerModel::GetPreCompensationMode),
                          MakeEnumChecker(PreCompensationMode::NONE,
                                          "NONE",
                                          PreCompensationMode::IDEAL,
                                          "IDEAL",
                                          PreCompensationMode::EPHEMERIS_GNSS,
                                          "EPHEMERIS_GNSS"))
            .AddAttribute("CarrierFrequencyHz",
                          "Carrier frequency in Hz for Doppler shift calculation.",
                          DoubleValue(2.0e9),
                          MakeDoubleAccessor(&NrNtnDopplerModel::SetCarrierFrequencyHz,
                                             &NrNtnDopplerModel::GetCarrierFrequencyHz),
                          MakeDoubleChecker<double>(1.0))
            .AddAttribute("LocalOscillatorDriftPpm",
                          "Residual local oscillator frequency error in ppm (default 0.05 ppm).",
                          DoubleValue(0.05),
                          MakeDoubleAccessor(&NrNtnDopplerModel::m_loDriftPpm),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("GnssVelocityErrorMps",
                          "Residual ephemeris/GNSS relative velocity estimation error [m/s].",
                          DoubleValue(0.5),
                          MakeDoubleAccessor(&NrNtnDopplerModel::m_gnssVelErrorMps),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("FixedResidualCfoHz",
                          "If non-zero, overrides computed residual CFO with a fixed value [Hz] "
                          "(useful for controlled ICI sensitivity sweeps).",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&NrNtnDopplerModel::m_fixedResidualCfoHz),
                          MakeDoubleChecker<double>());
    return tid;
}

NrNtnDopplerModel::NrNtnDopplerModel()
{
    m_rng = CreateObject<NormalRandomVariable>();
}

void
NrNtnDopplerModel::SetPreCompensationMode(PreCompensationMode mode)
{
    m_preCompMode = mode;
}

NrNtnDopplerModel::PreCompensationMode
NrNtnDopplerModel::GetPreCompensationMode() const
{
    return m_preCompMode;
}

void
NrNtnDopplerModel::SetCarrierFrequencyHz(double freqHz)
{
    m_carrierFreqHz = freqHz;
}

double
NrNtnDopplerModel::GetCarrierFrequencyHz() const
{
    return m_carrierFreqHz;
}

double
NrNtnDopplerModel::ComputeRadialDopplerHz(const Vector& txPos,
                                          const Vector& txVel,
                                          const Vector& rxPos,
                                          const Vector& rxVel,
                                          double carrierFreqHz)
{
    const Vector relPos(rxPos.x - txPos.x, rxPos.y - txPos.y, rxPos.z - txPos.z);
    const double dist = relPos.GetLength();
    if (dist <= 1e-6)
    {
        return 0.0;
    }
    const Vector relVel(rxVel.x - txVel.x, rxVel.y - txVel.y, rxVel.z - txVel.z);
    const double radialVel = (relPos.x * relVel.x + relPos.y * relVel.y + relPos.z * relVel.z) / dist;
    // Negative radial velocity (distance shrinking) yields positive Doppler shift
    return -(carrierFreqHz / aerospace::SPEED_OF_LIGHT_MPS) * radialVel;
}

double
NrNtnDopplerModel::ComputeRawDopplerHz(Ptr<const MobilityModel> txMob,
                                       Ptr<const MobilityModel> rxMob) const
{
    if (!txMob || !rxMob)
    {
        return 0.0;
    }
    return ComputeRadialDopplerHz(aerospace::GetEcefPosition(txMob),
                                  txMob->GetVelocity(),
                                  aerospace::GetEcefPosition(rxMob),
                                  rxMob->GetVelocity(),
                                  m_carrierFreqHz);
}

double
NrNtnDopplerModel::ComputeDopplerRateHzPerSec(Ptr<const MobilityModel> txMob,
                                              Ptr<const MobilityModel> rxMob) const
{
    if (!txMob || !rxMob)
    {
        return 0.0;
    }
    const Vector relPos = aerospace::GetEcefPosition(rxMob) - aerospace::GetEcefPosition(txMob);
    const Vector relVel = rxMob->GetVelocity() - txMob->GetVelocity();
    const double dist = relPos.GetLength();
    if (dist <= 1e-6)
    {
        return 0.0;
    }
    const double vDotR = relPos.x * relVel.x + relPos.y * relVel.y + relPos.z * relVel.z;
    const double vSq = relVel.x * relVel.x + relVel.y * relVel.y + relVel.z * relVel.z;
    const double radialAccel = (vSq - (vDotR * vDotR) / (dist * dist)) / dist;
    return -(m_carrierFreqHz / aerospace::SPEED_OF_LIGHT_MPS) * radialAccel;
}

double
NrNtnDopplerModel::ComputeResidualCfoHz(Ptr<const MobilityModel> txMob,
                                        Ptr<const MobilityModel> rxMob,
                                        Time ephemerisAge,
                                        double feederResidualHz) const
{
    if (m_fixedResidualCfoHz != 0.0)
    {
        return m_fixedResidualCfoHz;
    }

    switch (m_preCompMode)
    {
    case PreCompensationMode::IDEAL:
        return 0.0;
    case PreCompensationMode::NONE:
        return ComputeRawDopplerHz(txMob, rxMob) + feederResidualHz;
    case PreCompensationMode::EPHEMERIS_GNSS: {
        const double loHz = m_loDriftPpm * 1e-6 * m_carrierFreqHz;
        const double velErrHz = (m_carrierFreqHz / aerospace::SPEED_OF_LIGHT_MPS) * m_gnssVelErrorMps;
        const double rateDriftHz =
            std::abs(ComputeDopplerRateHzPerSec(txMob, rxMob)) *
            std::max(0.0, ephemerisAge.GetSeconds());
        // Root-sum-square of independent residual frequency error terms (conservative bound)
        return std::hypot(loHz, velErrHz) + rateDriftHz + std::abs(feederResidualHz);
    }
    }
    return 0.0;
}

std::pair<double, double>
NrNtnDopplerModel::ComputeOfdmIciFactors(double residualCfoHz, double subcarrierSpacingHz)
{
    if (subcarrierSpacingHz <= 0.0 || residualCfoHz == 0.0)
    {
        return {1.0, 0.0};
    }
    const double eps = std::abs(residualCfoHz) / subcarrierSpacingHz;
    if (eps < 1e-9)
    {
        return {1.0, 0.0};
    }
    // Normalized OFDM useful power fraction alpha = sinc^2(pi * eps)
    const double x = M_PI * eps;
    const double sinc = std::sin(x) / x;
    const double alpha = std::clamp(sinc * sinc, 0.0, 1.0);
    return {alpha, 1.0 - alpha};
}

double
NrNtnDopplerModel::ApplyIciToLinearSinr(double linearSinr,
                                        double residualCfoHz,
                                        double subcarrierSpacingHz)
{
    if (linearSinr <= 0.0 || residualCfoHz == 0.0 || subcarrierSpacingHz <= 0.0)
    {
        return linearSinr;
    }
    const auto [alpha, iciFrac] = ComputeOfdmIciFactors(residualCfoHz, subcarrierSpacingHz);
    return (alpha * linearSinr) / (1.0 + iciFrac * linearSinr);
}

int64_t
NrNtnDopplerModel::AssignStreams(int64_t stream)
{
    m_rng->SetStream(stream);
    return 1;
}

} // namespace ns3
