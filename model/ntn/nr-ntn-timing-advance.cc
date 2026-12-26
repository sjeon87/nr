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
                          MakeDoubleAccessor(&NrNtnTimingAdvance::m_gnssErrorStdM),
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
    }
    else
    {
        m_cachedGnssErrSec = 0.0;
    }
}

void
NrNtnTimingAdvance::ClearEphemeris()
{
    NS_LOG_FUNCTION(this);
    m_ephemeris = NrNtnEphemerisState{};
    m_hasEphemeris = false;
    m_cachedGnssErrSec = 0.0;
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

void
NrNtnTimingAdvance::ApplyRarTaCommand(uint16_t taCommand12Bit, uint8_t numerology)
{
    NS_LOG_FUNCTION(this << taCommand12Bit << static_cast<uint32_t>(numerology));
    NS_ABORT_MSG_IF(numerology > 6, "Invalid NR numerology");
    uint16_t taIndex = taCommand12Bit;
    if (taIndex > MAX_RAR_TA_COMMAND)
    {
        NS_LOG_WARN("12-bit RAR TA command " << taIndex << " exceeds TS 38.213 Sec. 4.2 max ("
                                             << MAX_RAR_TA_COMMAND << "); clamping");
        taIndex = MAX_RAR_TA_COMMAND;
    }
    // TS 38.213 Sec. 4.2: N_TA = T_A * 16 * 64 / 2^mu (in Tc units), unsigned T_A in {0..3846}
    const double stepSec = 16.0 * 64.0 * NR_TC_SECONDS / static_cast<double>(1U << numerology);
    m_closedLoopTaSec = static_cast<double>(taIndex) * stepSec;
}

void
NrNtnTimingAdvance::ApplyMacCeTaCommand(uint8_t taCommand6Bit, uint8_t numerology)
{
    NS_LOG_FUNCTION(this << static_cast<uint32_t>(taCommand6Bit)
                         << static_cast<uint32_t>(numerology));
    NS_ABORT_MSG_IF(numerology > 6, "Invalid NR numerology");
    // TS 38.213 Sec. 4.2: delta N_TA = (T_A - 31) * 16 * 64 / 2^mu (in Tc units)
    const double stepSec = 16.0 * 64.0 * NR_TC_SECONDS / static_cast<double>(1U << numerology);
    const int32_t signedDelta = static_cast<int32_t>(taCommand6Bit & 0x3F) - 31;
    m_closedLoopTaSec += static_cast<double>(signedDelta) * stepSec;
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
NrNtnTimingAdvance::GetTaOffset() const
{
    return Seconds(static_cast<double>(m_nTaOffsetTc) * NR_TC_SECONDS);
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
    double taUeSec = (2.0 * distM / nr_ntn::SPEED_OF_LIGHT_MPS) + m_cachedGnssErrSec;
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
    if (m_useIdealOpenLoopTa && m_delayModel && m_taCommon.taCommonSec == 0.0 &&
        m_taCommon.taCommonDriftSecPerSec == 0.0 && m_taCommon.taCommonDriftVariant == 0.0 &&
        m_gnssErrorStdM == 0.0)
    {
        // Ideal mode with arbitrary 1-hop or 2-hop propagation delay model
        const double totalSec =
            (GetTrueOneWayDelay() * 2).GetSeconds() + m_closedLoopTaSec + taOffsetSec;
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
