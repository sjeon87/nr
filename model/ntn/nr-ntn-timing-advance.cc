// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-timing-advance.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnTimingAdvance");

NS_OBJECT_ENSURE_REGISTERED(NrNtnTimingAdvance);

TypeId
NrNtnTimingAdvance::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrNtnTimingAdvance")
            .SetParent<Object>()
            .SetGroupName("Nr")
            .AddConstructor<NrNtnTimingAdvance>()
            .AddAttribute("GnssErrorStdMeters",
                          "Standard deviation of UE GNSS position error in meters (0 = ideal TA).",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&NrNtnTimingAdvance::SetGnssErrorStdMeters,
                                             &NrNtnTimingAdvance::GetGnssErrorStdMeters),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("UseIdealOpenLoopTa",
                          "If true, open-loop TA reads exact live satellite/delay geometry when "
                          "ephemeris is absent or matches true RTT.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NrNtnTimingAdvance::m_useIdealOpenLoopTa),
                          MakeBooleanChecker())
            .AddAttribute("NTaOffsetTc",
                          "Fixed timing advance offset N_TA_offset in Tc units "
                          "(3GPP TS 38.213 Sec. 4.2 / TS 38.133 Table 7.1.2-2; "
                          "e.g., 0, 13792, 25600, 39936).",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NrNtnTimingAdvance::SetNTaOffsetTc,
                                               &NrNtnTimingAdvance::GetNTaOffsetTc),
                          MakeUintegerChecker<uint32_t>());
    return tid;
}

NrNtnTimingAdvance::NrNtnTimingAdvance()
{
    m_rng = CreateObject<NormalRandomVariable>();
}

void
NrNtnTimingAdvance::SetUeMobility(Ptr<const MobilityModel> ueMob)
{
    if (m_ueMob != ueMob)
    {
        m_ueMob = ueMob;
        m_delayHistory.clear();
    }
}

void
NrNtnTimingAdvance::SetSatelliteMobility(Ptr<const MobilityModel> satMob)
{
    if (m_satMob != satMob)
    {
        m_satMob = satMob;
        m_delayHistory.clear();
    }
}

void
NrNtnTimingAdvance::SetPropagationDelayModel(Ptr<const PropagationDelayModel> delayModel)
{
    if (m_delayModel != delayModel)
    {
        m_delayModel = delayModel;
        m_delayHistory.clear();
    }
}

void
NrNtnTimingAdvance::SetTaCommonInfo(const NrNtnTaCommonInfo& info)
{
    m_taCommon = info;
}

NrNtnTaCommonInfo
NrNtnTimingAdvance::GetTaCommonInfo() const
{
    return m_taCommon;
}

void
NrNtnTimingAdvance::ClearTaCommonInfo()
{
    NS_LOG_FUNCTION(this);
    m_taCommon = NrNtnTaCommonInfo{};
}

void
NrNtnTimingAdvance::SetEphemeris(const NrNtnEphemerisState& ephemeris)
{
    m_ephemeris = ephemeris;
    m_hasEphemeris = true;
    if (m_gnssErrorStdM > 0.0)
    {
        const double errM = m_rng->GetValue(0.0, m_gnssErrorStdM * m_gnssErrorStdM);
        m_cachedGnssErrSec = 2.0 * errM / nr_ntn::SPEED_OF_LIGHT_MPS;
        m_hasSampledGnssErr = true;
    }
    else
    {
        m_cachedGnssErrSec = 0.0;
        m_hasSampledGnssErr = false;
    }
}

void
NrNtnTimingAdvance::ClearEphemeris()
{
    NS_LOG_FUNCTION(this);
    m_ephemeris = NrNtnEphemerisState{};
    m_hasEphemeris = false;
    m_cachedGnssErrSec = 0.0;
    m_hasSampledGnssErr = false;
}

bool
NrNtnTimingAdvance::HasEphemeris() const
{
    return m_hasEphemeris;
}

NrNtnEphemerisState
NrNtnTimingAdvance::GetEphemeris() const
{
    return m_ephemeris;
}

bool
NrNtnTimingAdvance::IsUlSyncValid(Time now) const
{
    if (!m_hasEphemeris)
    {
        return m_useIdealOpenLoopTa;
    }
    return (now - m_ephemeris.epochTime) <= m_ephemeris.validityDuration;
}

double
NrNtnTimingAdvance::GetTaCommandStepSec(uint8_t numerology)
{
    NS_ABORT_MSG_IF(numerology > 6, "Invalid NR numerology");
    return 16.0 * 64.0 * NR_TC_SECONDS / static_cast<double>(1U << numerology);
}

void
NrNtnTimingAdvance::ApplyRarTaCommand(uint16_t taCommand12Bit, uint8_t numerology)
{
    NS_LOG_FUNCTION(this << taCommand12Bit << static_cast<uint32_t>(numerology));
    uint16_t taIndex = taCommand12Bit;
    if (taIndex > MAX_RAR_TA_COMMAND)
    {
        NS_LOG_WARN("12-bit RAR TA command " << taIndex << " exceeds TS 38.213 Sec. 4.2 max ("
                                             << MAX_RAR_TA_COMMAND << "); clamping");
        taIndex = MAX_RAR_TA_COMMAND;
    }
    // TS 38.213 Sec. 4.2: N_TA = T_A * 16 * 64 / 2^mu (in Tc units), unsigned T_A in {0..3846}
    const double stepSec = GetTaCommandStepSec(numerology);
    m_closedLoopTaSec = static_cast<double>(taIndex) * stepSec;
}

void
NrNtnTimingAdvance::ApplyMacCeTaCommand(uint8_t taCommand6Bit, uint8_t numerology)
{
    NS_LOG_FUNCTION(this << static_cast<uint32_t>(taCommand6Bit)
                         << static_cast<uint32_t>(numerology));
    // TS 38.213 Sec. 4.2: delta N_TA = (T_A - 31) * 16 * 64 / 2^mu (in Tc units)
    const double stepSec = GetTaCommandStepSec(numerology);
    const int32_t signedDelta = static_cast<int32_t>(taCommand6Bit & 0x3F) - 31;
    m_closedLoopTaSec += static_cast<double>(signedDelta) * stepSec;
}

void
NrNtnTimingAdvance::SetGnssErrorStdMeters(double stdM)
{
    NS_LOG_FUNCTION(this << stdM);
    NS_ABORT_MSG_IF(stdM < 0.0 || !std::isfinite(stdM),
                    "GnssErrorStdMeters must be finite and non-negative");
    if (stdM != m_gnssErrorStdM)
    {
        m_gnssErrorStdM = stdM;
        m_cachedGnssErrSec = 0.0;
        m_hasSampledGnssErr = false;
    }
}

double
NrNtnTimingAdvance::GetGnssErrorStdMeters() const
{
    return m_gnssErrorStdM;
}

void
NrNtnTimingAdvance::SetNTaOffsetTc(uint32_t nTaOffsetTc)
{
    NS_LOG_FUNCTION(this << nTaOffsetTc);
    m_nTaOffsetTc = nTaOffsetTc;
}

uint32_t
NrNtnTimingAdvance::GetNTaOffsetTc() const
{
    return m_nTaOffsetTc;
}

Time
NrNtnTimingAdvance::TaOffsetFromTc(uint32_t nTaOffsetTc)
{
    return Seconds(static_cast<double>(nTaOffsetTc) * NR_TC_SECONDS);
}

Time
NrNtnTimingAdvance::GetTaOffset() const
{
    return TaOffsetFromTc(m_nTaOffsetTc);
}

void
NrNtnTimingAdvance::ResetClosedLoopTa()
{
    m_closedLoopTaSec = 0.0;
}

Time
NrNtnTimingAdvance::GetTrueOneWayDelay() const
{
    if (!m_ueMob || !m_satMob)
    {
        return Time(0);
    }
    if (m_delayModel)
    {
        return m_delayModel->GetDelay(ConstCast<MobilityModel>(m_satMob),
                                      ConstCast<MobilityModel>(m_ueMob));
    }
    const double dist =
        CalculateDistance(nr_ntn::GetEcefPosition(m_ueMob), nr_ntn::GetEcefPosition(m_satMob));
    return Seconds(dist / nr_ntn::SPEED_OF_LIGHT_MPS);
}

void
NrNtnTimingAdvance::ResetDelayHistory()
{
    NS_LOG_FUNCTION(this);
    m_delayHistory.clear();
}

void
NrNtnTimingAdvance::RecordOneWayDelaySample() const
{
    if (!m_ueMob || !m_satMob)
    {
        return;
    }
    const Time now = Simulator::Now();
    const Time tpNow = GetTrueOneWayDelay();
    if (!m_delayHistory.empty() && now < m_delayHistory.back().first)
    {
        m_delayHistory.clear();
    }
    if (!m_delayHistory.empty() && now == m_delayHistory.back().first)
    {
        m_delayHistory.back().second = tpNow;
    }
    else
    {
        m_delayHistory.emplace_back(now, tpNow);
    }

    // Keep enough past samples to bracket t_tx = t_rx - Tp across LEO/MEO/GEO links while
    // retaining at least one bracketing sample older than the cutoff.
    const Time keepWindow = std::max(tpNow * 2, MilliSeconds(20)) + MilliSeconds(50);
    while (m_delayHistory.size() > 2 && (now - m_delayHistory[1].first) > keepWindow)
    {
        m_delayHistory.pop_front();
    }
}

Time
NrNtnTimingAdvance::GetRetardedOneWayDelay(Time txTime) const
{
    if (!m_ueMob || !m_satMob)
    {
        return Time(0);
    }
    RecordOneWayDelaySample();
    const Time now = Simulator::Now();
    const Time tpNow = m_delayHistory.back().second;

    if (txTime >= now || m_delayHistory.empty())
    {
        return tpNow;
    }

    if (txTime >= m_delayHistory.front().first)
    {
        auto it = std::lower_bound(
            m_delayHistory.begin(),
            m_delayHistory.end(),
            txTime,
            [](const std::pair<Time, Time>& entry, Time target) { return entry.first < target; });
        if (it == m_delayHistory.end())
        {
            return m_delayHistory.back().second;
        }
        if (it->first == txTime || it == m_delayHistory.begin())
        {
            return it->second;
        }
        const auto& [t0, tp0] = *(it - 1);
        const auto& [t1, tp1] = *it;
        const double dtSteps = static_cast<double>((t1 - t0).GetTimeStep());
        if (dtSteps <= 0.0)
        {
            return tp1;
        }
        // Do not linearly interpolate across an in-place step discontinuity exceeding physical
        // two-hop orbital delay rates (e.g., transparent feeder-link gateway switchover).
        constexpr double kMaxPhysicalStepRate = 4e-4;
        constexpr double kStepNoiseFloorSec = 1e-6;
        const double dtSec = (t1 - t0).GetSeconds();
        const double dTpSec = std::abs((tp1 - tp0).GetSeconds());
        if (dTpSec > kMaxPhysicalStepRate * dtSec + kStepNoiseFloorSec)
        {
            return tp1;
        }
        const double alpha = static_cast<double>((txTime - t0).GetTimeStep()) / dtSteps;
        const double interpSteps =
            static_cast<double>(tp0.GetTimeStep()) +
            alpha * static_cast<double>((tp1 - tp0).GetTimeStep());
        const int64_t roundedSteps = std::max<int64_t>(0, std::llround(interpSteps));
        return Time(roundedSteps);
    }

    // txTime precedes the earliest recorded sample (e.g., immediately after handover or
    // mid-simulation startup). Guard extrapolation rate to orbital velocities (~60 km/s).
    constexpr double kMaxPhysicalDelayRate = 2e-4;

    // For direct speed-of-light propagation models, evaluate the quantization-free analytical
    // radial velocity rate dTp/dt = (r . v) / (|r| * c) regardless of sample count so short
    // post-handover baselines never suffer 1-ns Time quantization noise.
    const auto constSpeed = DynamicCast<const ConstantSpeedPropagationDelayModel>(m_delayModel);
    if (!m_delayModel || constSpeed)
    {
        const Vector relPos = nr_ntn::GetEcefPosition(m_satMob) - nr_ntn::GetEcefPosition(m_ueMob);
        const double dist = relPos.GetLength();
        if (dist > 1e-6)
        {
            const Vector relVel = m_satMob->GetVelocity() - m_ueMob->GetVelocity();
            const double radialVel =
                (relPos.x * relVel.x + relPos.y * relVel.y + relPos.z * relVel.z) / dist;
            const double speed = constSpeed ? constSpeed->GetSpeed() : nr_ntn::SPEED_OF_LIGHT_MPS;
            if (speed > 0.0)
            {
                const double rate = radialVel / speed;
                if (std::abs(rate) <= kMaxPhysicalDelayRate)
                {
                    const double extrapSec =
                        tpNow.GetSeconds() + rate * (txTime - now).GetSeconds();
                    if (extrapSec >= 0.0)
                    {
                        return Seconds(extrapSec);
                    }
                }
            }
        }
    }

    // For opaque or two-hop delay models, estimate dTp/dt from recorded history only once the
    // baseline spans at least 1 ms, preferring up to 20 ms when available to suppress 1-ns Time
    // quantization amplification on MEO/GEO links. Before 1 ms accumulates, fall back cleanly to
    // the earliest sample tp0 without quantized extrapolation blow-up.
    const auto& [t0, tp0] = m_delayHistory.front();
    if (m_delayHistory.size() >= 2)
    {
        const Time minBaseline = MilliSeconds(1);
        const Time maxBaseline = MilliSeconds(20);
        auto anchorIt = m_delayHistory.begin() + 1;
        while ((anchorIt + 1) != m_delayHistory.end() &&
               (((anchorIt->first - t0) < minBaseline) ||
                (((anchorIt + 1)->first - t0) <= maxBaseline)))
        {
            ++anchorIt;
        }
        const Time baseline = anchorIt->first - t0;
        if (baseline >= minBaseline)
        {
            const double rate = (anchorIt->second - tp0).GetSeconds() / baseline.GetSeconds();
            if (std::abs(rate) <= kMaxPhysicalDelayRate)
            {
                const double extrapSec = tp0.GetSeconds() + rate * (txTime - t0).GetSeconds();
                if (extrapSec >= 0.0)
                {
                    return Seconds(extrapSec);
                }
            }
        }
    }

    return tp0;
}

double
NrNtnTimingAdvance::GetGnssTimingBiasSec() const
{
    if (m_gnssErrorStdM <= 0.0)
    {
        return 0.0;
    }
    if (!m_hasSampledGnssErr)
    {
        const double errM = m_rng->GetValue(0.0, m_gnssErrorStdM * m_gnssErrorStdM);
        m_cachedGnssErrSec = 2.0 * errM / nr_ntn::SPEED_OF_LIGHT_MPS;
        m_hasSampledGnssErr = true;
    }
    return m_cachedGnssErrSec;
}

Time
NrNtnTimingAdvance::GetUeSpecificTa(Time now) const
{
    if (!m_ueMob)
    {
        return Time(0);
    }
    const Vector uePos = nr_ntn::GetEcefPosition(m_ueMob);
    double distM = 0.0;
    if (m_hasEphemeris && !m_useIdealOpenLoopTa)
    {
        Vector predSatPos = m_ephemeris.PredictPosition(now);
        distM = CalculateDistance(uePos, predSatPos);
    }
    else if (m_satMob)
    {
        distM = CalculateDistance(uePos, nr_ntn::GetEcefPosition(m_satMob));
    }
    double taUeSec = (2.0 * distM / nr_ntn::SPEED_OF_LIGHT_MPS) + GetGnssTimingBiasSec();
    return Seconds(std::max(0.0, taUeSec));
}

Time
NrNtnTimingAdvance::GetCommonTa(Time now) const
{
    return Seconds(m_taCommon.Evaluate(now));
}

Time
NrNtnTimingAdvance::GetTotalTa(Time now) const
{
    const double taOffsetSec = static_cast<double>(m_nTaOffsetTc) * NR_TC_SECONDS;
    if (m_useIdealOpenLoopTa && m_delayModel && m_ueMob && m_satMob &&
        m_taCommon.taCommonSec == 0.0 && m_taCommon.taCommonDriftSecPerSec == 0.0 &&
        m_taCommon.taCommonDriftVariant == 0.0)
    {
        // Ideal mode with arbitrary 1-hop or 2-hop propagation delay model (pre-SIB19 or after
        // ClearTaCommonInfo): preserve feeder-link RTT while applying realized GNSS timing bias
        // per 3GPP TS 38.213 Sec. 4.2 and TS 38.133.
        const double totalSec = (GetTrueOneWayDelay() * 2).GetSeconds() + GetGnssTimingBiasSec() +
                                m_closedLoopTaSec + taOffsetSec;
        return Seconds(std::max(0.0, totalSec));
    }
    // TS 38.213 Sec. 4.2: T_TA = (N_TA + N_TA_adj_common + N_TA_adj_UE + N_TA_offset) * Tc
    const double totalSec = GetCommonTa(now).GetSeconds() + GetUeSpecificTa(now).GetSeconds() +
                            m_closedLoopTaSec + taOffsetSec;
    return Seconds(std::max(0.0, totalSec));
}

Time
NrNtnTimingAdvance::GetResidualTaError(Time now) const
{
    return (GetTrueOneWayDelay() * 2) + GetTaOffset() - GetTotalTa(now);
}

uint32_t
NrNtnTimingAdvance::ComputeRequiredKoffsetSlots(Time maxRtt, Time slotPeriod, uint32_t marginSlots)
{
    NS_ABORT_MSG_IF(slotPeriod.IsZero() || slotPeriod.IsNegative(), "Invalid slotPeriod");
    if (maxRtt <= Time(0))
    {
        return 0;
    }
    const double rttSlots =
        static_cast<double>(maxRtt.GetTimeStep()) / static_cast<double>(slotPeriod.GetTimeStep());
    return static_cast<uint32_t>(std::ceil(rttSlots)) + marginSlots;
}

int64_t
NrNtnTimingAdvance::AssignStreams(int64_t stream)
{
    m_rng->SetStream(stream);
    return 1;
}

} // namespace ns3
