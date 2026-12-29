// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-kpi-collector.h"

#include "ns3/log.h"
#include "ns3/node.h"
#include "ns3/nr-gnb-net-device.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nr-ue-rrc.h"
#include "ns3/aerospace-common.h"
#include "ns3/aerospace-satellite-attitude.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrNtnKpiCollector");
NS_OBJECT_ENSURE_REGISTERED(NrNtnKpiCollector);

TypeId
NrNtnKpiCollector::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NrNtnKpiCollector")
                            .SetParent<Object>()
                            .SetGroupName("Nr")
                            .AddConstructor<NrNtnKpiCollector>();
    return tid;
}

NrNtnKpiCollector::NrNtnKpiCollector() = default;

NrNtnKpiCollector::~NrNtnKpiCollector()
{
    Stop();
    DisconnectHandoverTraces();
}

void
NrNtnKpiCollector::DoDispose()
{
    Stop();
    DisconnectHandoverTraces();
    m_gnbDevs = NetDeviceContainer();
    m_ueDevs = NetDeviceContainer();
    m_cellToSatMob.clear();
    m_cellToRelay.clear();
    m_dlSinks.clear();
    m_ulSinks.clear();
    m_dopplerModel = nullptr;
    m_samples.clear();
    Object::DoDispose();
}

void
NrNtnKpiCollector::DisconnectHandoverTraces()
{
    const auto startCb = MakeCallback(&NrNtnKpiCollector::OnUeHandoverStart, this);
    const auto endCb = MakeCallback(&NrNtnKpiCollector::OnUeHandoverEndOk, this);
    for (const auto& rrc : m_connectedUeRrcs)
    {
        if (rrc)
        {
            rrc->TraceDisconnectWithoutContext("HandoverStart", startCb);
            rrc->TraceDisconnectWithoutContext("HandoverEndOk", endCb);
        }
    }
    m_connectedUeRrcs.clear();
}

void
NrNtnKpiCollector::Configure(NetDeviceContainer gnbDevs, NetDeviceContainer ueDevs)
{
    DisconnectHandoverTraces();

    m_gnbDevs = gnbDevs;
    m_ueDevs = ueDevs;
    m_cellToSatMob.clear();

    for (uint32_t i = 0; i < m_gnbDevs.GetN(); ++i)
    {
        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(m_gnbDevs.Get(i));
        if (!gnb || !gnb->GetNode())
        {
            continue;
        }
        Ptr<MobilityModel> mob = gnb->GetNode()->GetObject<MobilityModel>();
        if (mob)
        {
            m_cellToSatMob[gnb->GetCellId()] = mob;
        }
    }

    const auto startCb = MakeCallback(&NrNtnKpiCollector::OnUeHandoverStart, this);
    const auto endCb = MakeCallback(&NrNtnKpiCollector::OnUeHandoverEndOk, this);
    for (uint32_t i = 0; i < m_ueDevs.GetN(); ++i)
    {
        Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(m_ueDevs.Get(i));
        if (!ue || !ue->GetRrc())
        {
            continue;
        }
        Ptr<Object> rrc = ue->GetRrc();
        if (std::find(m_connectedUeRrcs.begin(), m_connectedUeRrcs.end(), rrc) !=
            m_connectedUeRrcs.end())
        {
            continue;
        }
        rrc->TraceConnectWithoutContext("HandoverStart", startCb);
        rrc->TraceConnectWithoutContext("HandoverEndOk", endCb);
        m_connectedUeRrcs.push_back(rrc);
    }
}

void
NrNtnKpiCollector::SetDopplerModel(Ptr<NrNtnDopplerModel> dopplerModel)
{
    m_dopplerModel = dopplerModel;
}

void
NrNtnKpiCollector::SetTransparentRelays(const std::vector<Ptr<NrNtnTransparentRelay>>& relays)
{
    m_cellToRelay.clear();
    for (uint32_t i = 0; i < m_gnbDevs.GetN() && i < relays.size(); ++i)
    {
        Ptr<NrGnbNetDevice> gnb = DynamicCast<NrGnbNetDevice>(m_gnbDevs.Get(i));
        if (gnb && relays[i])
        {
            m_cellToRelay[gnb->GetCellId()] = relays[i];
        }
    }
}

void
NrNtnKpiCollector::RegisterDlPacketSink(uint32_t ueIndex, Ptr<PacketSink> sink)
{
    if (sink)
    {
        m_dlSinks[ueIndex] = sink;
    }
}

void
NrNtnKpiCollector::RegisterUlPacketSink(uint32_t ueIndex, Ptr<PacketSink> sink)
{
    if (sink)
    {
        m_ulSinks[ueIndex] = sink;
    }
}

void
NrNtnKpiCollector::Start(Time interval, Time trafficDuration)
{
    m_interval = interval;
    m_startTime = Simulator::Now();
    m_trafficDuration = trafficDuration;
    Stop();
    SampleNow();
    if (m_interval > Time(0))
    {
        m_sampleEvent = Simulator::Schedule(m_interval, &NrNtnKpiCollector::PeriodicSample, this);
    }
}

void
NrNtnKpiCollector::Stop()
{
    if (m_sampleEvent.IsPending())
    {
        Simulator::Cancel(m_sampleEvent);
    }
}

void
NrNtnKpiCollector::PeriodicSample()
{
    SampleNow();
    if (m_interval > Time(0))
    {
        m_sampleEvent = Simulator::Schedule(m_interval, &NrNtnKpiCollector::PeriodicSample, this);
    }
}

void
NrNtnKpiCollector::OnUeHandoverStart(uint64_t imsi,
                                     uint16_t /*cellId*/,
                                     uint16_t /*rnti*/,
                                     uint16_t /*targetCellId*/)
{
    ++m_totalHoStarts;
    m_hoStartTimeByImsi[imsi] = Simulator::Now();
}

void
NrNtnKpiCollector::OnUeHandoverEndOk(uint64_t imsi, uint16_t /*cellId*/, uint16_t /*rnti*/)
{
    ++m_totalHoCompletions;
    ++m_hoCountByImsi[imsi];
    auto it = m_hoStartTimeByImsi.find(imsi);
    if (it != m_hoStartTimeByImsi.end())
    {
        const double durMs = (Simulator::Now() - it->second).GetSeconds() * 1000.0;
        m_totalHoInterruptionMs += std::max(0.0, durMs);
        m_hoStartTimeByImsi.erase(it);
    }
}

void
NrNtnKpiCollector::SampleNow()
{
    const Time now = Simulator::Now();
    for (uint32_t u = 0; u < m_ueDevs.GetN(); ++u)
    {
        Ptr<NrUeNetDevice> ue = DynamicCast<NrUeNetDevice>(m_ueDevs.Get(u));
        if (!ue || !ue->GetNode())
        {
            continue;
        }
        Ptr<MobilityModel> ueMob = ue->GetNode()->GetObject<MobilityModel>();
        if (!ueMob)
        {
            continue;
        }

        NrNtnKpiSample s;
        s.timeSec = now.GetSeconds();
        s.ueIndex = u;

        uint16_t cellId = 0;
        if (ue->GetRrc())
        {
            cellId = ue->GetRrc()->GetCellId();
        }
        if (cellId == 0 && !m_cellToSatMob.empty())
        {
            cellId = m_cellToSatMob.begin()->first;
        }
        s.servingCellId = cellId;

        Ptr<const MobilityModel> satMob;
        auto satIt = m_cellToSatMob.find(cellId);
        if (satIt != m_cellToSatMob.end())
        {
            satMob = satIt->second;
        }
        else if (!m_cellToSatMob.empty())
        {
            satMob = m_cellToSatMob.begin()->second;
        }

        if (satMob)
        {
            const Vector uePos = aerospace::GetEcefPosition(ueMob);
            const Vector satPos = aerospace::GetEcefPosition(satMob);
            const double distM = CalculateDistance(uePos, satPos);
            s.slantRangeKm = distM / 1000.0;
            s.elevationDeg = AerospaceSatelliteAttitude::ComputeElevationAngleDeg(uePos, satPos);
            s.oneWayDelayMs = (distM / aerospace::SPEED_OF_LIGHT_MPS) * 1000.0;
            s.rttMs = 2.0 * s.oneWayDelayMs;

            if (m_dopplerModel)
            {
                s.rawDopplerHz = m_dopplerModel->ComputeRawDopplerHz(satMob, ueMob);
                s.residualCfoHz = m_dopplerModel->ComputeResidualCfoHz(satMob, ueMob);
            }
        }

        if (ue->GetCcMapSize() > 0 && ue->GetPhy(0))
        {
            Ptr<NrUePhy> phy0 = ue->GetPhy(0);
            s.sib19RxCount = phy0->GetSib19RxCount();
            if (Ptr<NrNtnTimingAdvance> ta = phy0->GetNtnTimingAdvance())
            {
                const Time trueOneWay = ta->GetTrueOneWayDelay();
                if (trueOneWay > Time(0))
                {
                    s.oneWayDelayMs = trueOneWay.GetSeconds() * 1000.0;
                    s.rttMs = 2.0 * s.oneWayDelayMs;
                }
                s.taCommonMs = ta->GetCommonTa(now).GetSeconds() * 1000.0;
                s.taResidualUs = ta->GetResidualTaError(now).GetSeconds() * 1e6;
            }
        }

        auto relIt = m_cellToRelay.find(cellId);
        if (relIt != m_cellToRelay.end() && relIt->second && relIt->second->GetFeederController())
        {
            s.feederSnrDb = relIt->second->GetFeederController()->ComputeFeederSnrDb();
        }

        auto hoIt = m_hoCountByImsi.find(ue->GetImsi());
        if (hoIt != m_hoCountByImsi.end())
        {
            s.handoverCount = hoIt->second;
        }

        auto dlIt = m_dlSinks.find(u);
        if (dlIt != m_dlSinks.end() && dlIt->second)
        {
            s.dlRxBytes = dlIt->second->GetTotalRx();
        }
        auto ulIt = m_ulSinks.find(u);
        if (ulIt != m_ulSinks.end() && ulIt->second)
        {
            s.ulRxBytes = ulIt->second->GetTotalRx();
        }

        m_samples.push_back(s);
    }
}

bool
NrNtnKpiCollector::WriteCsv(const std::string& filename) const
{
    std::ofstream out(filename);
    if (!out.is_open())
    {
        return false;
    }
    out << "time_s,ue_idx,cell_id,slant_range_km,elevation_deg,one_way_delay_ms,rtt_ms,"
           "ta_common_ms,ta_residual_us,raw_doppler_hz,residual_cfo_hz,feeder_snr_db,"
           "sib19_rx_count,handover_count,dl_rx_bytes,ul_rx_bytes\n";
    out << std::fixed << std::setprecision(4);
    for (const auto& s : m_samples)
    {
        out << s.timeSec << "," << s.ueIndex << "," << s.servingCellId << "," << s.slantRangeKm
            << "," << s.elevationDeg << "," << s.oneWayDelayMs << "," << s.rttMs << ","
            << s.taCommonMs << "," << s.taResidualUs << "," << s.rawDopplerHz << ","
            << s.residualCfoHz << "," << s.feederSnrDb << "," << s.sib19RxCount << ","
            << s.handoverCount << "," << s.dlRxBytes << "," << s.ulRxBytes << "\n";
    }
    return out.good();
}

const std::vector<NrNtnKpiSample>&
NrNtnKpiCollector::GetSamples() const
{
    return m_samples;
}

NrNtnKpiSummary
NrNtnKpiCollector::GetSummary(Time throughputWindow) const
{
    NrNtnKpiSummary sum;
    sum.sampleCount = static_cast<uint32_t>(m_samples.size());
    sum.totalHandoverStarts = m_totalHoStarts;
    sum.totalHandoverCompletions = m_totalHoCompletions;
    if (m_totalHoCompletions > 0)
    {
        sum.meanHandoverInterruptionMs =
            m_totalHoInterruptionMs / static_cast<double>(m_totalHoCompletions);
    }

    if (!m_samples.empty())
    {
        double elevAcc = 0.0;
        double rangeAcc = 0.0;
        double rttAcc = 0.0;
        double doppAcc = 0.0;
        for (const auto& s : m_samples)
        {
            sum.minElevationDeg = std::min(sum.minElevationDeg, s.elevationDeg);
            sum.maxElevationDeg = std::max(sum.maxElevationDeg, s.elevationDeg);
            elevAcc += s.elevationDeg;
            rangeAcc += s.slantRangeKm;
            rttAcc += s.rttMs;
            doppAcc += std::abs(s.rawDopplerHz);
            sum.maxAbsTaResidualUs = std::max(sum.maxAbsTaResidualUs, std::abs(s.taResidualUs));
            sum.minFeederSnrDb = std::min(sum.minFeederSnrDb, s.feederSnrDb);
        }
        const double invN = 1.0 / static_cast<double>(m_samples.size());
        sum.meanElevationDeg = elevAcc * invN;
        sum.meanSlantRangeKm = rangeAcc * invN;
        sum.meanRttMs = rttAcc * invN;
        sum.meanAbsDopplerHz = doppAcc * invN;
    }

    for (const auto& [idx, sink] : m_dlSinks)
    {
        if (sink)
        {
            sum.totalDlRxBytes += sink->GetTotalRx();
        }
    }
    for (const auto& [idx, sink] : m_ulSinks)
    {
        if (sink)
        {
            sum.totalUlRxBytes += sink->GetTotalRx();
        }
    }

    double winSec = throughputWindow.GetSeconds();
    if (winSec <= 0.0)
    {
        winSec = m_trafficDuration.GetSeconds();
    }
    if (winSec > 0.0)
    {
        sum.dlThroughputMbps = (static_cast<double>(sum.totalDlRxBytes) * 8.0) / (winSec * 1e6);
        sum.ulThroughputMbps = (static_cast<double>(sum.totalUlRxBytes) * 8.0) / (winSec * 1e6);
    }
    else if (m_samples.size() >= 2)
    {
        // Without an explicit window or traffic duration, integrate per-UE in-window byte
        // deltas over the strictly positive elapsed sampling span.
        double minTimeSec = m_samples.front().timeSec;
        double maxTimeSec = m_samples.front().timeSec;

        struct UeRxBounds
        {
            uint64_t firstDlBytes{0};
            uint64_t lastDlBytes{0};
            uint64_t firstUlBytes{0};
            uint64_t lastUlBytes{0};
        };
        std::map<uint32_t, UeRxBounds> rxByUe;

        for (const auto& s : m_samples)
        {
            minTimeSec = std::min(minTimeSec, s.timeSec);
            maxTimeSec = std::max(maxTimeSec, s.timeSec);
            auto [it, inserted] = rxByUe.emplace(
                s.ueIndex,
                UeRxBounds{s.dlRxBytes, s.dlRxBytes, s.ulRxBytes, s.ulRxBytes});
            if (!inserted)
            {
                it->second.lastDlBytes = s.dlRxBytes;
                it->second.lastUlBytes = s.ulRxBytes;
            }
        }

        const double spanSec = maxTimeSec - minTimeSec;
        if (spanSec > 0.0)
        {
            uint64_t deltaDlBytes = 0;
            uint64_t deltaUlBytes = 0;
            for (const auto& entry : rxByUe)
            {
                const auto& bounds = entry.second;
                if (bounds.lastDlBytes >= bounds.firstDlBytes)
                {
                    deltaDlBytes += (bounds.lastDlBytes - bounds.firstDlBytes);
                }
                if (bounds.lastUlBytes >= bounds.firstUlBytes)
                {
                    deltaUlBytes += (bounds.lastUlBytes - bounds.firstUlBytes);
                }
            }
            sum.dlThroughputMbps = (static_cast<double>(deltaDlBytes) * 8.0) / (spanSec * 1e6);
            sum.ulThroughputMbps = (static_cast<double>(deltaUlBytes) * 8.0) / (spanSec * 1e6);
        }
    }
    return sum;
}

} // namespace ns3
