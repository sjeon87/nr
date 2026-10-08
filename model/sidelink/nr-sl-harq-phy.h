// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#ifndef NR_SL_HARQ_PHY_MODULE_H
#define NR_SL_HARQ_PHY_MODULE_H

#include "ns3/nr-error-model.h"
#include "ns3/nr-export.h"
#include "ns3/nr-harq-phy.h"
#include "ns3/simple-ref-count.h"

#include <map>
#include <optional>
#include <tuple>

namespace ns3
{

/**
 * @ingroup error-models
 *
 * @brief HARQ functionalities for the SL PHY layer
 *
 * (i.e., decoding buffers for incremental redundancy management)
 *
 * The receive state of a sidelink process (the NDI of the last received
 * transmission, whether its TB has been decoded, and the soft-combining
 * history) is kept per transmitting UE, destination ID, and sidelink
 * process ID, as in TS 38.321 Section 5.22.2.2.1.
 */
class NR_EXPORT NrSlHarqPhy : public NrHarqPhy
{
  public:
    /**
     * @brief Destructor
     */
    ~NrSlHarqPhy();

    /**
     * @brief Whether a reception is a new transmission (a new TB)
     *
     * A reception is a new transmission if its NDI has been toggled
     * compared with the last received transmission on the process, or if
     * no transmission has been received on the process.  A reception whose
     * NDI has not been toggled is also a new transmission if no SCI 1-A of
     * a prior transmission indicated its resource, since a retransmission
     * is indicated by the SCI 1-A of the preceding transmission of its TB.
     * The process is then taken to be no longer associated with its TB,
     * which TS 38.321 Section 5.22.2.2.1 (NOTE 1a) leaves to UE
     * implementation; if the TB has not been decoded, this deviates from the
     * standard, which would combine the reception with the soft buffer of
     * the process.  This method does not change the state of the process;
     * see StartNewTb().
     *
     * @param rnti The RNTI of the transmitting UE
     * @param dstId The destination ID of the SCI format 2A
     * @param harqId The sidelink process ID
     * @param ndi The new data indicator of the SCI format 2A
     * @param announced True if an SCI 1-A of a prior transmission indicated
     *        the resource of the reception
     * @return True if the reception is a new transmission
     */
    bool IsNewTb(uint16_t rnti, uint16_t dstId, uint8_t harqId, uint8_t ndi, bool announced) const;
    /**
     * @brief Start a new TB on a sidelink process
     *
     * Store the NDI, and clear the decoded flag and the soft-combining
     * history of the process.
     *
     * @param rnti The RNTI of the transmitting UE
     * @param dstId The destination ID of the SCI format 2A
     * @param harqId The sidelink process ID
     * @param ndi The new data indicator of the SCI format 2A
     */
    void StartNewTb(uint16_t rnti, uint16_t dstId, uint8_t harqId, uint8_t ndi);
    /**
     * @brief Return the soft-combining history of a sidelink process
     * @param rnti The RNTI of the transmitting UE
     * @param dstId The destination ID of the SCI format 2A
     * @param harqId The sidelink process ID
     * @return the soft-combining history of the process
     */
    const NrErrorModel::NrErrorModelHistory& GetHarqProcessInfoSl(uint16_t rnti,
                                                                  uint16_t dstId,
                                                                  uint8_t harqId);
    /**
     * @brief Add a failed decoding attempt to the soft-combining history of
     *        a sidelink process
     * @param rnti The RNTI of the transmitting UE
     * @param dstId The destination ID of the SCI format 2A
     * @param harqId The sidelink process ID
     * @param output output of the error model
     */
    void UpdateSlDataHarqProcessStatus(uint16_t rnti,
                                       uint16_t dstId,
                                       uint8_t harqId,
                                       const Ptr<NrErrorModelOutput>& output);
    /**
     * @brief Clear the soft-combining history of a sidelink process
     * @param rnti The RNTI of the transmitting UE
     * @param dstId The destination ID of the SCI format 2A
     * @param harqId The sidelink process ID
     */
    void ResetSlDataHarqProcessStatus(uint16_t rnti, uint16_t dstId, uint8_t harqId);
    /**
     * @brief Indicate that the TB of a sidelink process has been decoded
     * @param rnti The RNTI of the transmitting UE
     * @param dstId The destination ID of the SCI format 2A
     * @param harqId The sidelink process ID
     */
    void IndicatePrevDecoded(uint16_t rnti, uint16_t dstId, uint8_t harqId);
    /**
     * @brief Whether the TB of a sidelink process has been decoded
     * @param rnti The RNTI of the transmitting UE
     * @param dstId The destination ID of the SCI format 2A
     * @param harqId The sidelink process ID
     * @return True, if the TB has been decoded; false, otherwise.
     */
    bool IsPrevDecoded(uint16_t rnti, uint16_t dstId, uint8_t harqId) const;

  private:
    /**
     * @brief Receive state of a sidelink process
     */
    struct SlProcessState
    {
        NrErrorModel::NrErrorModelHistory history; //!< Soft-combining history
        bool decoded{false};                       //!< Whether the TB has been decoded
        std::optional<uint8_t> lastNdi; //!< NDI of the last received transmission, if any
    };

    /// Sidelink process key: transmitting UE RNTI, destination ID, process ID
    using SlProcessKey = std::tuple<uint16_t, uint16_t, uint8_t>;

    std::map<SlProcessKey, SlProcessState> m_slProcesses; //!< Receive state per sidelink process
};

} // namespace ns3

#endif /* NR_SL_HARQ_PHY_MODULE_H */
