// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-timing-advance.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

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
                          MakeDoubleAccessor(&NrNtnTimingAdvance::m_gnssErrorStdM),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("UseIdealOpenLoopTa",
                          "If true, open-loop TA reads exact live satellite/delay geometry when "
                          "ephemeris is absent or matches true RTT.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NrNtnTimingAdvance::m_useIdealOpenLoopTa),
                          MakeBooleanChecker());
    return tid;
}

NrNtnTimingAdvance::NrNtnTimingAdvance()
{
    m_rng = CreateObject<NormalRandomVariable>();
}

void
NrNtnTimingAdvance::SetUeMobility(Ptr<const MobilityModel> ueMob)
{
    m_ueMob = ueMob;
}

void
NrNtnTimingAdvance::SetSatelliteMobility(Ptr<const MobilityModel> satMob)
{
    m_satMob = satMob;
}

void
NrNtnTimingAdvance::SetPropagationDelayModel(Ptr<const PropagationDelayModel> delayModel)
{
    m_delayModel = delayModel;
}

void
NrNtnTimingAdvance::SetTaCommonInfo(const aerospace::AerospaceTaCommonInfo& info)
{
    m_taCommon = info;
}

aerospace::AerospaceTaCommonInfo
NrNtnTimingAdvance::GetTaCommonInfo() const
{
    return m_taCommon;
}

void
NrNtnTimingAdvance::SetEphemeris(const aerospace::AerospaceEphemerisState& ephemeris)
{
    m_ephemeris = ephemeris;
    m_hasEphemeris = true;
    if (m_gnssErrorStdM > 0.0)
    {
        const double errM = m_rng->GetValue(0.0, m_gnssErrorStdM * m_gnssErrorStdM);
        m_cachedGnssErrSec = 2.0 * errM / aerospace::SPEED_OF_LIGHT_MPS;
    }
    else
    {
        m_cachedGnssErrSec = 0.0;
    }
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

void
NrNtnTimingAdvance::ApplyRarTaCommand(uint16_t taCommand12Bit, uint8_t numerology)
{
    // TS 38.213 Sec. 4.2: N_TA = T_A * 16 * 64 / 2^mu (in Tc units)
    const double stepSec = 16.0 * 64.0 * NR_TC_SECONDS / static_cast<double>(1U << numerology);
    // Treat 12-bit command centered at 2048 for signed NTN residual correction when > 0
    const int32_t signedDelta = static_cast<int32_t>(taCommand12Bit) - 2048;
    m_closedLoopTaSec = static_cast<double>(signedDelta) * stepSec;
}

void
NrNtnTimingAdvance::ApplyMacCeTaCommand(uint8_t taCommand6Bit, uint8_t numerology)
{
    // TS 38.213 Sec. 4.2: delta N_TA = (T_A - 31) * 16 * 64 / 2^mu (in Tc units)
    const double stepSec = 16.0 * 64.0 * NR_TC_SECONDS / static_cast<double>(1U << numerology);
    const int32_t signedDelta = static_cast<int32_t>(taCommand6Bit & 0x3F) - 31;
    m_closedLoopTaSec += static_cast<double>(signedDelta) * stepSec;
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
        CalculateDistance(aerospace::GetEcefPosition(m_ueMob), aerospace::GetEcefPosition(m_satMob));
    return Seconds(dist / aerospace::SPEED_OF_LIGHT_MPS);
}

Time
NrNtnTimingAdvance::GetUeSpecificTa(Time now) const
{
    if (!m_ueMob)
    {
        return Time(0);
    }
    const Vector uePos = aerospace::GetEcefPosition(m_ueMob);
    double distM = 0.0;
    if (m_hasEphemeris && !m_useIdealOpenLoopTa)
    {
        Vector predSatPos = m_ephemeris.PredictPosition(now);
        distM = CalculateDistance(uePos, predSatPos);
    }
    else if (m_satMob)
    {
        distM = CalculateDistance(uePos, aerospace::GetEcefPosition(m_satMob));
    }
    double taUeSec = (2.0 * distM / aerospace::SPEED_OF_LIGHT_MPS) + m_cachedGnssErrSec;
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
    if (m_useIdealOpenLoopTa && m_delayModel && m_taCommon.taCommonSec == 0.0 &&
        m_gnssErrorStdM == 0.0)
    {
        // Ideal mode with arbitrary 1-hop or 2-hop propagation delay model
        Time total = GetTrueOneWayDelay() * 2 + Seconds(m_closedLoopTaSec);
        return total.IsNegative() ? Time(0) : total;
    }
    double totalSec =
        GetCommonTa(now).GetSeconds() + GetUeSpecificTa(now).GetSeconds() + m_closedLoopTaSec;
    return Seconds(std::max(0.0, totalSec));
}

Time
NrNtnTimingAdvance::GetResidualTaError(Time now) const
{
    return (GetTrueOneWayDelay() * 2) - GetTotalTa(now);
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
