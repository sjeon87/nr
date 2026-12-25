// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_CHO_ALGORITHM_H
#define NR_NTN_CHO_ALGORITHM_H

#include "ns3/event-id.h"
#include "ns3/mobility-model.h"
#include "ns3/nr-export.h"
#include "ns3/nr-handover-algorithm.h"
#include "ns3/nr-handover-management-sap.h"
#include "ns3/nstime.h"
#include "ns3/ptr.h"
#include "ns3/vector.h"

#include <cstdint>
#include <map>
#include <set>
#include <vector>

namespace ns3
{

/**
 * @ingroup nr
 * @brief 3GPP Rel-17/18 NTN Conditional Handover (CHO) Algorithm.
 *
 * Implements UE-autonomous NTN CHO per 3GPP TS 38.300 Sec. 9.2.3.4 and
 * TS 38.331 Sec. 5.3.5.13, 5.5.4.18, and 5.5.4.19.
 *
 * The source gNB pre-prepares candidate target gNB cell(s) over X2 ahead of time
 * and delivers a conditionalReconfiguration (RRCReconfiguration without
 * reconfigurationWithSync) to each connected UE. The UE autonomously evaluates
 * the configured condExecutionCond criteria and executes the stored target
 * condRRCReconfig without requiring further source-gNB downlink signaling:
 *  - COND_EVENT_T1: Time-based CondEventT1 with t1-Threshold and duration-r17
 *  - COND_EVENT_D1: Distance/location-based CondEventD1 with hysteresisLocation-r17,
 *                   timeToTrigger, and leaving conditions D1-3 / D1-4
 *  - HYBRID_A3_NTN: Dual-condition CHO combining CondEventA3 (with A3 hysteresis)
 *                   AND configured NTN condition(s) (CondEventT1 / CondEventD1)
 */
class NR_EXPORT NrNtnChoAlgorithm : public NrHandoverAlgorithm
{
  public:
    /**
     * @brief 3GPP standardized NTN CHO trigger modes (TS 38.331).
     */
    enum ChoTriggerMode : uint8_t
    {
        COND_EVENT_T1 = 1, ///< Time-based CondEventT1 (Earth-fixed cell tService + duration-r17)
        COND_EVENT_D1 = 2, ///< Distance-based CondEventD1 (reference location + hysteresis + TTT)
        HYBRID_A3_NTN = 3, ///< Dual-condition CondEventA3 (with hysteresis) AND one NTN condition
    };

    /**
     * @brief Selection of the single NTN condition paired with CondEventA3 in HYBRID_A3_NTN mode
     *        so condExecutionCond strictly obeys TS 38.331 Sec. 6.3.2 SIZE (1..2).
     */
    enum HybridNtnEventType : uint8_t
    {
        HYBRID_NTN_AUTO = 0, ///< Prefer CondEventT1 when tServiceStop > 0, else CondEventD1
        HYBRID_NTN_T1 = 1,   ///< Pair CondEventA3 with CondEventT1
        HYBRID_NTN_D1 = 2,   ///< Pair CondEventA3 with CondEventD1
    };

    /**
     * @brief NTN cell context registered at the source gNB for CHO candidate preparation.
     */
    struct CellNtnContext
    {
        uint16_t cellId{0};                  ///< Physical cell ID
        Ptr<const MobilityModel> satMob;     ///< Satellite mobility model (optional ephemeris info)
        Vector referenceLocationEcef{0, 0, 0}; ///< Cell reference location in ECEF [m]
        Time tServiceStop{Seconds(0)};       ///< Earth-fixed cell t-Service stop time (0 = none)
    };

    /**
     * @brief Get the TypeId.
     *
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    /**
     * @brief Constructor.
     */
    NrNtnChoAlgorithm();

    /**
     * @brief Destructor.
     */
    ~NrNtnChoAlgorithm() override;

    void SetNrHandoverManagementSapUser(NrHandoverManagementSapUser* s) override;
    NrHandoverManagementSapProvider* GetNrHandoverManagementSapProvider() override;

    /**
     * @brief Register serving satellite cell NTN timing / reference-location context.
     *
     * @param ctx Serving cell NTN context.
     */
    void RegisterServingCell(const CellNtnContext& ctx);

    /**
     * @brief Register a candidate neighbor satellite cell NTN context for CHO pre-preparation.
     *
     * @param ctx Neighbor cell NTN context.
     */
    void RegisterNeighborCell(const CellNtnContext& ctx);

    /**
     * @brief Start periodic CHO candidate preparation refresh for connected UEs.
     *
     * @param period Refresh interval.
     */
    void StartEvaluation(Time period = MilliSeconds(50));

    /**
     * @brief Stop periodic CHO preparation refresh.
     */
    void StopEvaluation();

    /**
     * @brief Prepare or refresh CHO conditionalReconfiguration for all connected UEs.
     */
    void EvaluateAllUes();

    /**
     * @brief Return the number of completed CHO handovers reported to this algorithm.
     *
     * @return Count of completed CHO handovers.
     */
    uint32_t GetTriggeredHandoverCount() const;

    /**
     * @brief Return map of source RNTI to target cell ID for completed CHO handovers.
     *
     * @return Map keyed by source RNTI containing chosen target cell IDs.
     */
    std::map<uint16_t, uint16_t> GetTriggeredTargets() const;

    friend class MemberNrHandoverManagementSapProvider<NrNtnChoAlgorithm>;

  protected:
    void DoInitialize() override;
    void DoDispose() override;
    void DoReportUeMeas(uint16_t rnti, NrRrcSap::MeasResults measResults) override;
    void DoNotifyUeConnected(uint16_t rnti) override;
    void DoNotifyChoCompleted(uint16_t rnti, uint16_t targetCellId) override;

  private:
    /**
     * @brief Build candidate CHO execution conditions from registered cell contexts.
     *
     * @return Vector of candidate cell configurations for UE conditionalReconfiguration.
     */
    std::vector<NrHandoverManagementSapUser::ChoCandidateConfig> BuildCandidateConfigs() const;

    /**
     * @brief Prepare or update CHO candidates for a single connected UE.
     *
     * @param rnti Radio Network Temporary Identity of the UE.
     */
    void PrepareUe(uint16_t rnti);

    /**
     * @brief Periodic callback invoking EvaluateAllUes().
     */
    void PeriodicEvaluate();

    NrHandoverManagementSapUser* m_handoverManagementSapUser{nullptr};         ///< SAP user (gNB RRC)
    NrHandoverManagementSapProvider* m_handoverManagementSapProvider{nullptr}; ///< SAP provider

    ChoTriggerMode m_triggerMode{COND_EVENT_T1};       ///< Standardized 3GPP NTN CHO mode
    HybridNtnEventType m_hybridNtnEvent{HYBRID_NTN_AUTO}; ///< NTN condition paired with A3 in hybrid mode
    Time m_t1LeadTime{MilliSeconds(200)};        ///< CondEventT1 lead time before tServiceStop
    Time m_t1Duration{MilliSeconds(200)};        ///< CondEventT1 duration-r17 validity window
    double m_d1ServingMaxM{250000.0};            ///< CondEventD1 distanceThreshFromReference1 [m]
    double m_d1TargetMaxM{220000.0};             ///< CondEventD1 distanceThreshFromReference2 [m]
    double m_d1HysteresisLocationM{10000.0};     ///< CondEventD1 hysteresisLocation-r17 [m]
    Time m_d1TimeToTrigger{MilliSeconds(160)};   ///< CondEventD1 timeToTrigger
    double m_a3HysteresisDb{2.0};                ///< CondEventA3 hysteresis [dB]
    double m_a3OffsetDb{0.0};                    ///< CondEventA3 offset [dB]
    Time m_a3TimeToTrigger{MilliSeconds(40)};    ///< CondEventA3 timeToTrigger

    CellNtnContext m_servingCell{};                      ///< Serving cell NTN context
    std::map<uint16_t, CellNtnContext> m_neighborCells;  ///< Candidate neighbor NTN contexts
    std::set<uint16_t> m_triggeredRntis;                 ///< RNTIs that completed CHO
    std::map<uint16_t, uint16_t> m_triggeredTargetByRnti; ///< Chosen target cell ID per RNTI

    Time m_evalPeriod{MilliSeconds(50)}; ///< Periodic preparation refresh interval
    EventId m_evalEvent;                 ///< Pending periodic refresh event
    uint32_t m_hoTriggeredCount{0};      ///< Count of completed CHO handovers
};

} // namespace ns3

#endif // NR_NTN_CHO_ALGORITHM_H
