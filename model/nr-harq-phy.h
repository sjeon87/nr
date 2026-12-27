// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_HARQ_PHY_MODULE_H
#define NR_HARQ_PHY_MODULE_H

#include "nr-error-model.h"

#include "ns3/nr-export.h"

#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ns3
{

/**
 * @ingroup error-models
 *
 * @brief HARQ functionalities for the PHY layer
 *
 * (i.e., decodification buffers for incremental redundancy management)
 *
 */
class NR_EXPORT NrHarqPhy
{
  public:
    /**
     * @brief Destructor
     */
    ~NrHarqPhy();

    /**
     * @brief Return the info of the HARQ procId in case of retransmissions
     * for DL/UL (asynchronous)
     * @param dl if downlink
     * @param rnti the RNTI
     * @param harqProcId the HARQ proc id
     * @return the vector of the info related to HARQ proc Id
     */
    const NrErrorModel::NrErrorModelHistory& GetHarqProcessInfoDlUl(bool dl,
                                                                    uint16_t rnti,
                                                                    uint8_t harqProcId)
    {
        return dl ? GetHarqProcessInfoDl(rnti, harqProcId) : GetHarqProcessInfoUl(rnti, harqProcId);
    };

    /**
     * @brief Return the info of the HARQ procId in case of retransmissions
     * for DL (asynchronous)
     * @param rnti the RNTI
     * @param harqProcId the HARQ proc id
     * @return the vector of the info related to HARQ proc Id
     */
    const NrErrorModel::NrErrorModelHistory& GetHarqProcessInfoDl(uint16_t rnti,
                                                                  uint8_t harqProcId);

    /**
     * @brief Return the info of the HARQ procId in case of retransmissions
     * for UL (asynchronous)
     * @param rnti the RNTI
     * @param harqProcId the HARQ process id
     * @return the vector of the info related to HARQ proc Id
     */
    const NrErrorModel::NrErrorModelHistory& GetHarqProcessInfoUl(uint16_t rnti,
                                                                  uint8_t harqProcId);

    /**
     * @brief Update the Info associated to the decodification of an HARQ process
     * for DL (asynchronous)
     * @param rnti the RNTI
     * @param harqProcId the HARQ process id
     * @param output output of the error model
     */
    void UpdateDlHarqProcessStatus(uint16_t rnti,
                                   uint8_t harqProcId,
                                   const Ptr<NrErrorModelOutput>& output);

    /**
     * @brief Reset the info associated to the decodification of an HARQ process
     * for DL (asynchronous)
     * @param rnti the RNTI
     * @param id the HARQ process id
     */
    void ResetDlHarqProcessStatus(uint16_t rnti, uint8_t id);

    /**
     * @brief Update the Info associated to the decodification of an HARQ process
     * for UL (asynchronous)
     * @param rnti the RNTI
     * @param harqProcId the HARQ process id
     * @param output output of the error model
     */
    void UpdateUlHarqProcessStatus(uint16_t rnti,
                                   uint8_t harqProcId,
                                   const Ptr<NrErrorModelOutput>& output);

    /**
     * @brief Reset the info associated to the decodification of an HARQ process
     * for UL (asynchronous)
     * @param rnti the RNTI
     * @param id the HARQ process id
     */
    void ResetUlHarqProcessStatus(uint16_t rnti, uint8_t id);

    /**
     * @brief Mark a DL/UL HARQ process as having successfully decoded its current TB
     * @param dl true for downlink, false for uplink
     * @param rnti the RNTI
     * @param harqProcId the HARQ process id
     */
    void IndicateHarqProcessDecoded(bool dl, uint16_t rnti, uint8_t harqProcId);

    /**
     * @brief Clear the decoded status of a DL/UL HARQ process
     * @param dl true for downlink, false for uplink
     * @param rnti the RNTI
     * @param harqProcId the HARQ process id
     */
    void ResetHarqProcessDecoded(bool dl, uint16_t rnti, uint8_t harqProcId);

    /**
     * @brief Check whether the current TB of a DL/UL HARQ process was already decoded
     * @param dl true for downlink, false for uplink
     * @param rnti the RNTI
     * @param harqProcId the HARQ process id
     * @return true if the current TB on this HARQ process has already been decoded
     */
    bool IsHarqProcessDecoded(bool dl, uint16_t rnti, uint8_t harqProcId) const;

    /**
     * @brief Check whether an incoming 1-bit toggling NDI indicates a new transmission
     *        compared with the last observed NDI on this HARQ process (3GPP TS 38.321
     *        Sec. 5.3.2.2, 5.4.2.2, and 5.12).
     *
     * Returns true when no previous NDI is stored (initial reception or after a lifecycle
     * flush) or when the 1-bit NDI differs from the previously stored value.
     *
     * @param dl True for downlink, false for uplink.
     * @param rnti UE RNTI.
     * @param harqProcId HARQ process ID.
     * @param ndiToggle 1-bit toggling NDI carried on PDCCH DCI / ExpectedTb.
     * @return True if NDI is considered toggled (new transmission); false otherwise.
     */
    bool IsNdiToggled(bool dl, uint16_t rnti, uint8_t harqProcId, uint8_t ndiToggle) const;

    /**
     * @brief Record the latest observed 1-bit toggling NDI for a HARQ process.
     *
     * @param dl True for downlink, false for uplink.
     * @param rnti UE RNTI.
     * @param harqProcId HARQ process ID.
     * @param ndiToggle 1-bit toggling NDI value (masked to 0 or 1).
     */
    void UpdateHarqProcessNdi(bool dl, uint16_t rnti, uint8_t harqProcId, uint8_t ndiToggle);

    /**
     * @brief Clear the stored 1-bit toggling NDI for a HARQ process so the next reception
     *        has no previous NDI (3GPP TS 38.321 Sec. 5.12).
     *
     * @param dl True for downlink, false for uplink.
     * @param rnti UE RNTI.
     * @param harqProcId HARQ process ID.
     */
    void ResetHarqProcessNdi(bool dl, uint16_t rnti, uint8_t harqProcId);

    /**
     * @brief Determine whether an incoming DCI / ExpectedTb represents a new transmission,
     *        using protocol-level 1-bit NDI toggle when present and falling back to legacy
     *        NDI == 1 semantics otherwise.
     *
     * @param dl True for downlink, false for uplink.
     * @param rnti UE RNTI.
     * @param harqProcId HARQ process ID.
     * @param hasNdiToggle True if @p ndiToggle carries a 3GPP 1-bit toggling NDI.
     * @param ndiToggle 1-bit toggling NDI value (used when @p hasNdiToggle is true).
     * @param legacyNdi Legacy NDI flag (1 = new TX, 0 = retx; used when @p hasNdiToggle is false).
     * @return True if the reception starts a new TB; false if it is a retransmission.
     */
    bool IsNewTransmission(bool dl,
                           uint16_t rnti,
                           uint8_t harqProcId,
                           bool hasNdiToggle,
                           uint8_t ndiToggle,
                           uint8_t legacyNdi) const;

    /**
     * @brief Flush the soft-combining buffer and decoded flag for a HARQ process and update
     *        its stored NDI state for a new transmission.
     *
     * @param dl True for downlink, false for uplink.
     * @param rnti UE RNTI.
     * @param harqProcId HARQ process ID.
     * @param hasNdiToggle True if @p ndiToggle carries a 3GPP 1-bit toggling NDI.
     * @param ndiToggle 1-bit toggling NDI value to store when @p hasNdiToggle is true.
     */
    void ResetHarqProcessForNewTx(bool dl,
                                  uint16_t rnti,
                                  uint8_t harqProcId,
                                  bool hasNdiToggle,
                                  uint8_t ndiToggle);

    /**
     * @brief Flush all DL and UL HARQ soft-combining buffers, decoded flags, and stored NDI
     *        toggle states across all RNTIs (3GPP TS 38.321 Sec. 5.12).
     */
    void ClearAllHarqBuffers();

    /**
     * @brief Flush all DL and UL HARQ soft-combining buffers, decoded flags, and stored NDI
     *        toggle states for a single RNTI without affecting any other RNTI.
     *
     * @param rnti UE RNTI whose HARQ state is flushed.
     */
    void ClearHarqBuffersForRnti(uint16_t rnti);

    /**
     * @brief Flush DL HARQ soft-combining buffers, decoded flags, and stored NDI toggle states
     *        for a single RNTI.
     *
     * @param rnti UE RNTI whose DL HARQ state is flushed.
     */
    void ClearDlHarqBuffer(uint16_t rnti);

    /**
     * @brief Flush UL HARQ soft-combining buffers, decoded flags, and stored NDI toggle states
     *        for a single RNTI.
     *
     * @param rnti UE RNTI whose UL HARQ state is flushed.
     */
    void ClearUlHarqBuffer(uint16_t rnti);

  protected:
    /**
     * @brief Map between a process id and its HARQ history (a vector of pointers)
     *
     * The HARQ history depends on the error model (LTE error model stores MI (MIESM-based), while
     * NR error model stores SINR (EESM-based)) as well as on the HARQ combining method.
     */
    typedef std::unordered_map<uint8_t, NrErrorModel::NrErrorModelHistory> ProcIdHistoryMap;
    /**
     * @brief Map between an RNTI and its ProcIdHistoryMap
     */
    typedef std::unordered_map<uint16_t, ProcIdHistoryMap> HistoryMap;
    /**
     * @brief Return the HARQ history map of the retransmissions of all process ids of a particular
     * RNTI \param rnti the RNTI \param map the Map between RNTIs and their history \return the
     * HistoryMap of such RNTI
     */
    HistoryMap::iterator GetHistoryMapOf(HistoryMap* map, uint16_t rnti) const;
    /**
     * @brief Return the HARQ history of a particular process id
     * @param procId the process id
     * @param map the Map between processes ids and their history
     * @return the ProcIdHistoryMap of such process id
     */
    ProcIdHistoryMap::iterator GetProcIdHistoryMapOf(ProcIdHistoryMap* map, uint16_t procId) const;

    /**
     * @brief Reset the HARQ history of a particular process id
     * @param rnti the RNTI
     * @param id the HARQ process id
     * @param map the Map between RNTIs and their history
     */
    void ResetHarqProcessStatus(HistoryMap* map, uint16_t rnti, uint8_t harqProcId) const;
    /**
     * @brief Update the HARQ history of a particular process id
     * @param rnti the RNTI
     * @param id the HARQ process id
     * @param map the Map between RNTIs and their history
     * @param output the new HARQ history to be included
     */
    void UpdateHarqProcessStatus(HistoryMap* map,
                                 uint16_t rnti,
                                 uint8_t harqProcId,
                                 const Ptr<NrErrorModelOutput>& output) const;
    /**
     * @brief Return the HARQ history of a particular process id
     * @param rnti the RNTI
     * @param id the HARQ process id
     * @param map the Map between RNTIs and their history
     * @return the HARQ history of such process id
     */
    const NrErrorModel::NrErrorModelHistory& GetHarqProcessInfo(HistoryMap* map,
                                                                uint16_t rnti,
                                                                uint8_t harqProcId) const;

  private:
    /**
     * @brief Map between an RNTI and HARQ process IDs whose current TB is already decoded
     */
    typedef std::unordered_map<uint16_t, std::unordered_set<uint8_t>> DecodedProcessMap;
    /**
     * @brief Map between an RNTI and per-HARQ-process last observed 1-bit toggling NDI
     */
    typedef std::unordered_map<uint16_t, std::unordered_map<uint8_t, uint8_t>> LastNdiMap;

    HistoryMap m_dlHistory;        ///< HARQ history map for DL
    HistoryMap m_ulHistory;        ///< HARQ history map for UL
    DecodedProcessMap m_dlDecoded; ///< Decoded current-TB process map for DL
    DecodedProcessMap m_ulDecoded; ///< Decoded current-TB process map for UL
    LastNdiMap m_dlLastNdi;        ///< Last observed 1-bit toggling NDI map for DL
    LastNdiMap m_ulLastNdi;        ///< Last observed 1-bit toggling NDI map for UL
};

} // namespace ns3

#endif /* NR_HARQ_PHY_MODULE_H */
