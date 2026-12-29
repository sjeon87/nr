// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_KPI_COLLECTOR_H
#define NR_NTN_KPI_COLLECTOR_H

#include "ns3/event-id.h"
#include "ns3/mobility-model.h"
#include "ns3/net-device-container.h"
#include "ns3/nr-export.h"
#include "ns3/nr-ntn-doppler-model.h"
#include "ns3/nr-ntn-timing-advance.h"
#include "ns3/nr-ntn-transparent-relay.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/packet-sink.h"
#include "ns3/ptr.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace ns3
{

/**
 * @ingroup nr
 * @brief Single time-series NTN KPI sample for a (UE, serving satellite) pair.
 */
struct NR_EXPORT NrNtnKpiSample
{
    double timeSec{0.0};
    uint32_t ueIndex{0};
    uint16_t servingCellId{0};
    double slantRangeKm{0.0};
    double elevationDeg{0.0};
    double oneWayDelayMs{0.0};
    double rttMs{0.0};
    double taCommonMs{0.0};
    double taResidualUs{0.0};
    double rawDopplerHz{0.0};
    double residualCfoHz{0.0};
    double feederSnrDb{100.0};
    uint32_t sib19RxCount{0};
    uint32_t handoverCount{0};
    uint64_t dlRxBytes{0};
    uint64_t ulRxBytes{0};
};

/**
 * @ingroup nr
 * @brief Aggregate summary statistics over a completed NTN simulation run.
 */
struct NR_EXPORT NrNtnKpiSummary
{
    uint32_t sampleCount{0};
    double minElevationDeg{90.0};
    double meanElevationDeg{0.0};
    double maxElevationDeg{-90.0};
    double meanSlantRangeKm{0.0};
    double meanRttMs{0.0};
    double maxAbsTaResidualUs{0.0};
    double meanAbsDopplerHz{0.0};
    double minFeederSnrDb{100.0};
    uint64_t totalDlRxBytes{0};
    uint64_t totalUlRxBytes{0};
    double dlThroughputMbps{0.0};
    double ulThroughputMbps{0.0};
    uint32_t totalHandoverStarts{0};
    uint32_t totalHandoverCompletions{0};
    double meanHandoverInterruptionMs{0.0};
};

/**
 * @ingroup nr
 * @brief Time-series NTN KPI collector and CSV exporter.
 *
 * Samples live satellite-UE geometry (slant range, elevation), propagation RTT, open/closed-loop
 * TA residual, Doppler/residual CFO, feeder SNR, SIB19 reception count, handover interruption
 * times (via NrUeRrc HandoverStart/HandoverEndOk traces), and application DL/UL byte throughput.
 */
class NR_EXPORT NrNtnKpiCollector : public Object
{
  public:
    static TypeId GetTypeId();

    NrNtnKpiCollector();
    ~NrNtnKpiCollector() override;
    void DoDispose() override;

    /**
     * @brief Bind gNB and UE devices to monitor.
     */
    void Configure(NetDeviceContainer gnbDevs, NetDeviceContainer ueDevs);

    /**
     * @brief Optional bindings for richer Doppler, feeder SNR, and throughput telemetry.
     */
    void SetDopplerModel(Ptr<NrNtnDopplerModel> dopplerModel);
    void SetTransparentRelays(const std::vector<Ptr<NrNtnTransparentRelay>>& relays);
    void RegisterDlPacketSink(uint32_t ueIndex, Ptr<PacketSink> sink);
    void RegisterUlPacketSink(uint32_t ueIndex, Ptr<PacketSink> sink);

    /**
     * @brief Start/stop periodic KPI sampling.
     */
    void Start(Time interval = MilliSeconds(100), Time trafficDuration = Seconds(0));
    void Stop();

    /**
     * @brief Collect one snapshot immediately at Simulator::Now().
     */
    void SampleNow();

    /**
     * @brief Write all collected samples to a standard RFC-4180 CSV file.
     * @return true if file was written successfully
     */
    bool WriteCsv(const std::string& filename) const;

    const std::vector<NrNtnKpiSample>& GetSamples() const;
    NrNtnKpiSummary GetSummary(Time throughputWindow = Seconds(0)) const;

  private:
    void PeriodicSample();
    /**
     * @brief Disconnect handover trace callbacks from all connected UE RRC objects.
     */
    void DisconnectHandoverTraces();
    void OnUeHandoverStart(uint64_t imsi, uint16_t cellId, uint16_t rnti, uint16_t targetCellId);
    void OnUeHandoverEndOk(uint64_t imsi, uint16_t cellId, uint16_t rnti);

    NetDeviceContainer m_gnbDevs;
    NetDeviceContainer m_ueDevs;
    std::vector<Ptr<Object>> m_connectedUeRrcs; ///< UE RRCs with connected handover traces
    std::map<uint16_t, Ptr<const MobilityModel>> m_cellToSatMob;
    std::map<uint16_t, Ptr<NrNtnTransparentRelay>> m_cellToRelay;
    Ptr<NrNtnDopplerModel> m_dopplerModel;

    std::map<uint32_t, Ptr<PacketSink>> m_dlSinks;
    std::map<uint32_t, Ptr<PacketSink>> m_ulSinks;

    std::map<uint64_t, Time> m_hoStartTimeByImsi;
    std::map<uint64_t, uint32_t> m_hoCountByImsi;
    uint32_t m_totalHoStarts{0};
    uint32_t m_totalHoCompletions{0};
    double m_totalHoInterruptionMs{0.0};

    Time m_interval{MilliSeconds(100)};
    Time m_startTime{Seconds(0)};
    Time m_trafficDuration{Seconds(0)};
    EventId m_sampleEvent;
    std::vector<NrNtnKpiSample> m_samples;
};

} // namespace ns3

#endif // NR_NTN_KPI_COLLECTOR_H
