// Copyright (c) 2013 Budiarto Herman
//
// SPDX-License-Identifier: GPL-2.0-only
//
// Author: Budiarto Herman <budiarto.herman@magister.fi>

#ifndef NR_HANDOVER_MANAGEMENT_SAP_H
#define NR_HANDOVER_MANAGEMENT_SAP_H

#include "nr-rrc-sap.h"

#include "ns3/nr-export.h"

namespace ns3
{

/**
 * @brief Service Access Point (SAP) offered by the handover algorithm instance
 *        to the gNB RRC instance.
 *
 * This is the *Handover Management SAP Provider*, i.e., the part of the SAP
 * that contains the handover algorithm methods called by the gNB RRC
 * instance.
 */
class NR_EXPORT NrHandoverManagementSapProvider
{
  public:
    virtual ~NrHandoverManagementSapProvider() = default;

    /**
     * @brief Send a UE measurement report to handover algorithm.
     * @param rnti Radio Network Temporary Identity, an integer identifying the UE
     *             where the report originates from
     * @param measResults a single report of one measurement identity
     *
     * The received measurement report is a result of the UE measurement
     * configuration previously configured by calling
     * NrHandoverManagementSapUser::AddUeMeasReportConfigForHandover. The report
     * may be stored and utilised for the purpose of making handover decision.
     */
    virtual void ReportUeMeas(uint16_t rnti, NrRrcSap::MeasResults measResults) = 0;

    /**
     * @brief Notify the handover algorithm that a UE entered CONNECTED_NORMALLY
     *        so proactive procedures such as Conditional Handover preparation can begin.
     *
     * @param rnti Radio Network Temporary Identity of the connected UE.
     */
    virtual void NotifyUeConnected(uint16_t rnti)
    {
    }

    /**
     * @brief Notify the handover algorithm that a UE completed a Conditional Handover
     *        to a target cell.
     *
     * @param rnti Radio Network Temporary Identity of the UE on the source cell.
     * @param targetCellId Cell ID of the target cell that completed CHO.
     */
    virtual void NotifyChoCompleted(uint16_t rnti, uint16_t targetCellId)
    {
    }

}; // end of class NrHandoverManagementSapProvider

/**
 * @brief Service Access Point (SAP) offered by the gNB RRC instance to the
 *        handover algorithm instance.
 *
 * This is the *Handover Management SAP User*, i.e., the part of the SAP that
 * contains the gNB RRC methods called by the handover algorithm instance.
 */
class NR_EXPORT NrHandoverManagementSapUser
{
  public:
    virtual ~NrHandoverManagementSapUser() = default;

    /**
     * @brief Request a certain reporting configuration to be fulfilled by the UEs
     *        attached to the gNB entity.
     * @param reportConfig the UE measurement reporting configuration
     * @return the measurement identities associated with this newly added
     *         reporting configuration
     *
     * The gNB RRC entity is expected to configure the same reporting
     * configuration in each of the attached UEs. When later in the simulation a
     * UE measurement report is received from a UE as a result of this
     * configuration, the gNB RRC entity shall forward this report to the
     * handover algorithm through the NrHandoverManagementSapProvider::ReportUeMeas
     * SAP function.
     *
     * @note This function is only valid before the simulation begins.
     */
    virtual std::vector<uint8_t> AddUeMeasReportConfigForHandover(
        NrRrcSap::ReportConfigEutra reportConfig) = 0;

    /**
     * @brief Instruct the eNodeB RRC entity to prepare a handover.
     * @param rnti Radio Network Temporary Identity, an integer identifying the
     *             UE which shall perform the handover
     * @param targetCellId the cell ID of the target eNodeB
     *
     * This function is used by the handover algorithm entity when a handover
     * decision has been reached.
     *
     * The process to produce the decision is up to the implementation of handover
     * algorithm. It is typically based on the reported UE measurements, which are
     * received through the NrHandoverManagementSapProvider::ReportUeMeas function.
     */
    virtual void TriggerHandover(uint16_t rnti, uint16_t targetCellId) = 0;

    /**
     * @brief Query whether handover of a UE toward a candidate target cell is
     *        forbidden by the O-RAN cell switch restriction list.
     * @param rnti Radio Network Temporary Identity of the UE being evaluated
     * @param targetCellId the cell ID of the candidate target cell
     * @return true if the target cell is on the restriction list of the gNB,
     *         installed by the Near-RT RIC (E2SM-RC Style 3/Action 4), in which
     *         case the handover must be blocked; false otherwise
     *
     * The handover algorithm calls this before selecting a target cell so that
     * cells the RIC has restricted are not considered as handover destinations.
     */
    virtual bool IsHandoverRestricted(uint16_t rnti, uint16_t targetCellId) = 0;

    /**
     * @brief Candidate target cell and triggering conditions for Conditional Handover
     *        preparation (3GPP TS 38.300 Sec. 9.2.3.4 / TS 38.331 Sec. 5.3.5.13).
     */
    struct NR_EXPORT ChoCandidateConfig
    {
        uint16_t targetCellId{0}; ///< Candidate target physical cell ID
        std::vector<NrRrcSap::CondTriggerConfig>
            condExecutionCond; ///< Triggering conditions evaluated with logical AND at UE
    };

    /**
     * @brief Query RNTIs of all UEs currently managed by the gNB RRC in connected states.
     *
     * @return Vector of connected UE RNTIs.
     */
    virtual std::vector<uint16_t> GetConnectedUeRntis() const
    {
        return {};
    }

    /**
     * @brief Request the gNB RRC to pre-prepare one or more candidate target cells over X2
     *        and deliver conditionalReconfiguration to the UE for UE-autonomous CHO.
     *
     * @param rnti Radio Network Temporary Identity of the UE.
     * @param candidates Candidate target cells and their conditional execution criteria.
     */
    virtual void PrepareConditionalHandover(uint16_t rnti,
                                            const std::vector<ChoCandidateConfig>& candidates)
    {
    }

}; // end of class NrHandoverManagementSapUser

/**
 * @brief Template for the implementation of the NrHandoverManagementSapProvider
 *        as a member of an owner class of type C to which all methods are
 *        forwarded.
 */
template <class C>
class MemberNrHandoverManagementSapProvider : public NrHandoverManagementSapProvider
{
  public:
    /**
     * Constructor
     *
     * @param owner the owner class
     */
    MemberNrHandoverManagementSapProvider(C* owner);

    // Delete default constructor to avoid misuse
    MemberNrHandoverManagementSapProvider() = delete;

    // inherited from NrHandoverManagementSapProvider
    void ReportUeMeas(uint16_t rnti, NrRrcSap::MeasResults measResults) override;
    void NotifyUeConnected(uint16_t rnti) override;
    void NotifyChoCompleted(uint16_t rnti, uint16_t targetCellId) override;

  private:
    C* m_owner; ///< the owner class

}; // end of class MemberNrHandoverManagementSapProvider

template <class C>
MemberNrHandoverManagementSapProvider<C>::MemberNrHandoverManagementSapProvider(C* owner)
    : m_owner(owner)
{
}

template <class C>
void
MemberNrHandoverManagementSapProvider<C>::ReportUeMeas(uint16_t rnti,
                                                       NrRrcSap::MeasResults measResults)
{
    m_owner->DoReportUeMeas(rnti, measResults);
}

template <class C>
void
MemberNrHandoverManagementSapProvider<C>::NotifyUeConnected(uint16_t rnti)
{
    m_owner->DoNotifyUeConnected(rnti);
}

template <class C>
void
MemberNrHandoverManagementSapProvider<C>::NotifyChoCompleted(uint16_t rnti, uint16_t targetCellId)
{
    m_owner->DoNotifyChoCompleted(rnti, targetCellId);
}

/**
 * @brief Template for the implementation of the NrHandoverManagementSapUser
 *        as a member of an owner class of type C to which all methods are
 *        forwarded.
 */
template <class C>
class MemberNrHandoverManagementSapUser : public NrHandoverManagementSapUser
{
  public:
    /**
     * Constructor
     *
     * @param owner the owner class
     */
    MemberNrHandoverManagementSapUser(C* owner);

    // Delete default constructor to avoid misuse
    MemberNrHandoverManagementSapUser() = delete;

    // inherited from NrHandoverManagementSapUser
    std::vector<uint8_t> AddUeMeasReportConfigForHandover(
        NrRrcSap::ReportConfigEutra reportConfig) override;
    void TriggerHandover(uint16_t rnti, uint16_t targetCellId) override;
    bool IsHandoverRestricted(uint16_t rnti, uint16_t targetCellId) override;
    std::vector<uint16_t> GetConnectedUeRntis() const override;
    void PrepareConditionalHandover(uint16_t rnti,
                                    const std::vector<ChoCandidateConfig>& candidates) override;

  private:
    C* m_owner; ///< the owner class

}; // end of class MemberNrAnrSapUser

template <class C>
MemberNrHandoverManagementSapUser<C>::MemberNrHandoverManagementSapUser(C* owner)
    : m_owner(owner)
{
}

template <class C>
std::vector<uint8_t>
MemberNrHandoverManagementSapUser<C>::AddUeMeasReportConfigForHandover(
    NrRrcSap::ReportConfigEutra reportConfig)
{
    return m_owner->DoAddUeMeasReportConfigForHandover(reportConfig);
}

template <class C>
void
MemberNrHandoverManagementSapUser<C>::TriggerHandover(uint16_t rnti, uint16_t targetCellId)
{
    return m_owner->DoTriggerHandover(rnti, targetCellId);
}

template <class C>
bool
MemberNrHandoverManagementSapUser<C>::IsHandoverRestricted(uint16_t rnti, uint16_t targetCellId)
{
    return m_owner->DoIsHandoverRestricted(rnti, targetCellId);
}

template <class C>
std::vector<uint16_t>
MemberNrHandoverManagementSapUser<C>::GetConnectedUeRntis() const
{
    return m_owner->DoGetConnectedUeRntis();
}

template <class C>
void
MemberNrHandoverManagementSapUser<C>::PrepareConditionalHandover(
    uint16_t rnti,
    const std::vector<ChoCandidateConfig>& candidates)
{
    m_owner->DoPrepareConditionalHandover(rnti, candidates);
}

} // end of namespace ns3

#endif /* NR_HANDOVER_MANAGEMENT_SAP_H */
