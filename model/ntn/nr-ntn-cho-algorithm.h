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
 * Implements geometry-, time-, location-, and hybrid-RSRP-triggered NTN CHO:
 *  - COND_EVENT_T1: Time-based execution before serving cell tService stop time
 *  - COND_EVENT_D1: Distance/location-based (UE distance from serving reference point > D1_1
 *                   and distance to target reference point < D1_2)
 *  - COND_EVENT_ELEVATION: Elevation-angle / remaining-visibility trigger (serving elevation <
 *                          MinServingElevationDeg and best neighbor elevation > MinTargetElevationDeg)
 *  - HYBRID_A3_NTN: Combines A3 RSRP margin with NTN elevation hysteresis
 *
 * Designed to avoid LEO pass RSRP flat-top ambiguity where A3 fires too late or ping-pongs.
 */
class NR_EXPORT NrNtnChoAlgorithm : public NrHandoverAlgorithm
{
  public:
    enum ChoTriggerMode : uint8_t
    {
        COND_EVENT_ELEVATION = 0, //!< Elevation-angle / visibility-based NTN CHO
        COND_EVENT_T1 = 1,        //!< Time-based CondEventT1 (Earth-fixed cell tService)
        COND_EVENT_D1 = 2,        //!< Distance-based CondEventD1 (reference location)
        HYBRID_A3_NTN = 3,        //!< Hybrid A3 RSRP + elevation hysteresis
    };

    struct CellNtnContext
    {
        uint16_t cellId{0};
        Ptr<const MobilityModel> satMob;
        Vector referenceLocationEcef{0, 0, 0};
        Time tServiceStop{Seconds(0)};
    };

    static TypeId GetTypeId();

    NrNtnChoAlgorithm();
    ~NrNtnChoAlgorithm() override;

    void SetNrHandoverManagementSapUser(NrHandoverManagementSapUser* s) override;
    NrHandoverManagementSapProvider* GetNrHandoverManagementSapProvider() override;

    /**
     * @brief Register serving and candidate neighbor satellite cell geometry / ephemeris context.
     */
    void RegisterServingCell(const CellNtnContext& ctx);
    void RegisterNeighborCell(const CellNtnContext& ctx);

    /**
     * @brief Register UE mobility model keyed by RNTI so geometric CHO criteria can be evaluated.
     */
    void RegisterUeMobility(uint16_t rnti, Ptr<const MobilityModel> ueMob);

    /**
     * @brief Start/stop periodic geometric CHO condition evaluation (for T1 / D1 / Elevation).
     */
    void StartEvaluation(Time period = MilliSeconds(50));
    void StopEvaluation();

    /**
     * @brief Evaluate CHO conditions immediately for all registered UEs.
     */
    void EvaluateAllUes();

    uint32_t GetTriggeredHandoverCount() const;
    std::map<uint16_t, uint16_t> GetTriggeredTargets() const;

    friend class MemberNrHandoverManagementSapProvider<NrNtnChoAlgorithm>;

  protected:
    void DoInitialize() override;
    void DoDispose() override;
    void DoReportUeMeas(uint16_t rnti, NrRrcSap::MeasResults measResults) override;

  private:
    bool EvaluateUeCho(uint16_t rnti, uint16_t& chosenTargetCellId) const;
    void PeriodicEvaluate();

    NrHandoverManagementSapUser* m_handoverManagementSapUser{nullptr};
    NrHandoverManagementSapProvider* m_handoverManagementSapProvider{nullptr};

    ChoTriggerMode m_triggerMode{COND_EVENT_ELEVATION};
    double m_minServingElevDeg{20.0};    //!< Trigger CHO when serving elevation falls below this
    double m_minTargetElevDeg{25.0};     //!< Candidate target must exceed this elevation [deg]
    double m_elevHysteresisDeg{3.0};     //!< Target must beat serving by at least this [deg]
    Time m_t1LeadTime{MilliSeconds(200)}; //!< CondEventT1 lead time before tServiceStop
    double m_d1ServingMaxM{250000.0};    //!< CondEventD1 serving ref-point leave distance [m]
    double m_d1TargetMaxM{220000.0};     //!< CondEventD1 target ref-point enter distance [m]
    double m_a3HysteresisDb{2.0};        //!< Hybrid A3 RSRP hysteresis [dB]

    CellNtnContext m_servingCell{};
    std::map<uint16_t, CellNtnContext> m_neighborCells;
    std::map<uint16_t, Ptr<const MobilityModel>> m_ueMobilities;
    std::set<uint16_t> m_triggeredRntis;
    std::map<uint16_t, uint16_t> m_triggeredTargetByRnti;

    Time m_evalPeriod{MilliSeconds(50)};
    EventId m_evalEvent;
    uint32_t m_hoTriggeredCount{0};
};

} // namespace ns3

#endif // NR_NTN_CHO_ALGORITHM_H
