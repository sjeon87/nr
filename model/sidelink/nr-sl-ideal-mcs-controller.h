// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#ifndef NR_SL_IDEAL_MCS_CONTROLLER_H
#define NR_SL_IDEAL_MCS_CONTROLLER_H

#include "nr-sl-comm-resource-pool.h"
#include "nr-sl-error-model.h"
#include "nr-sl-mcs-controller.h"
#include "nr-sl-phy-mac-common.h"

#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/traced-callback.h"

#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>

namespace ns3
{

/**
 * @ingroup scheduler
 *
 * An ideal MCS controller that learns the most recent SNR of a previous transmission and,
 * if necessary, converts it to an equivalent wideband SNR (for the whole pool bandwidth). It
 * uses the wideband SNR and the currently configured error model to select the highest MCS
 * that provides a BLER at or below a target BLER.  It can also be configured with a margin
 * that will apply an additional offset to the SNR value provided to the error model.
 * In the absence of recent information, MCS 0 will be used.
 *
 * The per-destination channel quality is estimated from the SINR of received
 * transmissions, filtered as the maximum width-normalized sample over the
 * last FilterWindowSize receptions, so that the estimate can track a fading
 * link downward once pre-fade samples age out of the window.  If no sample
 * has been received for StalenessTime, the destination reverts to the
 * no-history behavior (MCS 0 from both selection entry points).
 *
 * To suppress adjustment of broadcast or groupcast L2 IDs, this model uses a MaximumL2Id
 * attribute to indicate the maximum value of L2 ID that will be controlled by this controller.
 * For values greater than this maximum, this controller returns MCS 0.
 * The value is a 32 bit unsigned integer initialized to the value 200.
 */
class NR_EXPORT NrSlIdealMcsController : public NrSlMcsController
{
  public:
    /**
     * @brief Get the type id
     * @return the type id of the class
     */
    static TypeId GetTypeId();

    /**
     * @brief NrSlIdealMcsController constructor
     */
    NrSlIdealMcsController();

    /**
     * Assign a fixed random variable stream number to the random variables
     * used by this model.  Return the number of streams (possibly zero) that
     * have been assigned.
     *
     * @param stream first stream index to use
     * @return the number of stream indices assigned by this model
     */
    int64_t AssignStreams(int64_t stream) override;

    bool HasGetMinSubchannels() const override;

    void Flush(uint32_t dstL2Id) override;

    /**
     * Callback sink to receive success or failure indications about HARQ
     * processes.
     *
     * @param slHarqInfo The HARQ information
     */
    void NotifyHarqFeedbackReceived(const SlHarqInfo& slHarqInfo);

    /**
     * TracedCallback signature for trial results.
     *
     * @param mcs the MCS of the trial
     * @param dstL2Id the destination L2 ID
     * @param success whether the trial was successful or not
     */
    typedef void (*TrialResultCallback)(uint8_t mcs, uint32_t dstL2Id, bool success);

    /**
     * Use binary search to find the highest MCS that provides a BLER less than or
     * equal to the target BLER.  Returns std::nullopt if no MCS meets the target.
     *
     * This is a static utility method that can be used independently of an
     * NrSlIdealMcsController instance; for example, in unit tests that need
     * a selection of MCS from an idealized oracle.
     *
     * @param errorModel The sidelink error model to query
     * @param numerology The numerology
     * @param rv The redundancy version
     * @param snrDb The SNR in dB
     * @param targetBler The target block error rate
     * @param tbSize The transport block size in bytes
     * @param numRbs The number of resource blocks
     * @return The highest MCS with BLER <= targetBler, or std::nullopt
     */
    static std::optional<uint8_t> BinarySearch(Ptr<const NrSlErrorModel> errorModel,
                                               uint16_t numerology,
                                               uint8_t rv,
                                               double snrDb,
                                               double targetBler,
                                               uint32_t tbSize,
                                               uint32_t numRbs);

  protected:
    // override base class methods
    void DoDispose() override;

  private:
    // override base class methods
    void DoSetNrSlUeMacScheduler(Ptr<NrSlUeMacSchedulerDefault> scheduler) override;
    GrantParams DoGetGrantParams(uint32_t dstL2Id,
                                 SidelinkInfo::CastType castType,
                                 uint32_t numRbs,
                                 uint32_t tbSize) override;
    McsSelection DoConfirmGrantMcs(uint32_t dstL2Id,
                                   SidelinkInfo::CastType castType,
                                   uint32_t numRbs,
                                   uint8_t numTx) override;
    std::optional<uint16_t> DoGetMinSubchannels(uint32_t dstL2Id, uint32_t tbSize) override;

    /**
     * Trace sink for PSSCH receptions; stores the SNR sample for
     * transmissions from this controller's source L2 ID
     *
     * @param context the trace context
     * @param traceParams the PSSCH reception trace parameters
     */
    void NotifyRxPssch(std::string context, SlRxDataPacketTraceParams traceParams);
    /**
     * Trace sink for PSCCH receptions; logs non-collision decode failures
     *
     * @param context the trace context
     * @param traceParams the PSCCH reception trace parameters
     */
    void NotifyRxPscch(std::string context, SlRxCtrlPacketTraceParams traceParams);
    /**
     * Connect the PSSCH and PSCCH reception trace sinks
     */
    void ConfigureTraces();

    /**
     * Information recorded every time
     * `NotifyRxPssch()` is triggered
     */
    struct NR_EXPORT TraceEntry
    {
        Time time;        //!< Time the sample was recorded
        double sinrDb;    //!< Sub-band SINR in dB (no wideband correction applied)
        uint32_t rbsUsed; //!< Number of RBs used in the observed transmission
    };

    /**
     * Look up the channel-quality estimate for a destination: the sample with
     * the highest width-normalized quality among the last FilterWindowSize
     * samples.
     *
     * @param dstL2Id the destination L2 ID
     * @return the best recent sample, or std::nullopt if the destination has
     *         no samples or its newest sample is older than StalenessTime
     */
    std::optional<TraceEntry> GetTraceEntry(uint32_t dstL2Id) const;

    /**
     * Select the sample with the highest width-normalized quality.
     *
     * @param samples the samples of one destination; must not be empty
     * @return the best sample
     */
    static const TraceEntry& BestSample(const std::deque<TraceEntry>& samples);

    /**
     * De-normalize the SNR of an observed sample to an allocation width.
     *
     * @param entry the observed sample
     * @param numRbs the allocation width in RBs
     * @return the sub-band SNR in dB at the allocation width
     */
    static double SnrAtWidth(const TraceEntry& entry, uint32_t numRbs);

    /**
     * Select the highest MCS supported by every measured unicast link at a
     * given allocation width and number of transmission attempts.
     *
     * @param lSubch the allocation width in subchannels
     * @param numAttempts the number of transmissions to soft-combine
     * @param slotInfo the slot configuration of the transmitter pool
     * @return the MCS and its deliverable TB size, or an empty
     *         selection if no common MCS can be determined
     */
    McsSelection GetGroupcastMcsAtWidth(uint16_t lSubch,
                                        uint8_t numAttempts,
                                        const NrSlCommResourcePool::SlotInfo& slotInfo) const;

    Ptr<const NrSlErrorModel> m_slErrorModel;                 //!< error model used to predict BLER
    uint32_t m_srcL2Id{std::numeric_limits<uint32_t>::max()}; //!< source L2 id
    uint16_t m_srcRnti{std::numeric_limits<uint16_t>::max()}; //!< source RNTI
    uint32_t m_maximumL2Id{
        std::numeric_limits<uint32_t>::max()}; //!< maximum L2 id value to control;
    std::unordered_map<uint32_t, std::deque<TraceEntry>>
        m_traceMap;              //!< Recent samples per destination, oldest first
    uint32_t m_filterWindowSize; //!< `FilterWindowSize` attribute
    Time m_stalenessTime;        //!< `StalenessTime` attribute
    double m_tblerTarget;        //!< `TargetBler` attribute
    double m_sinrMargin;         //!< `Margin` attribute
    bool m_harqAwareTarget;      //!< `HarqAwareTarget` attribute
    bool m_dynamicNumTx;         //!< `DynamicNumTx` attribute
    TracedCallback<uint8_t, uint32_t, bool> m_trialResultTrace; //!< Trace for trial results
    bool m_adaptiveGroupcastMcs{false};         //!< whether to adapt the groupcast MCS
    uint32_t m_groupcastL2Id{254};              //!< destination L2 ID used for groupcast
    double m_groupcastTblerTarget{0.1};         //!< target BLER for the groupcast adaptation
    Time m_groupcastStalenessTime{Time::Max()}; //!< `GroupcastStalenessTime` attribute
};

} // namespace ns3

#endif /* NR_SL_IDEAL_MCS_CONTROLLER_H */
