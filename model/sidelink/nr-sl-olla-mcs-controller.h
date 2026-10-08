// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#ifndef NR_SL_OLLA_MCS_CONTROLLER_H
#define NR_SL_OLLA_MCS_CONTROLLER_H

#include "nr-sl-comm-resource-pool.h"
#include "nr-sl-error-model.h"
#include "nr-sl-mcs-controller.h"
#include "nr-sl-phy-mac-common.h"

#include "ns3/event-id.h"
#include "ns3/nr-export.h"
#include "ns3/object.h"
#include "ns3/random-variable-stream.h"
#include "ns3/timer.h"

#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace ns3
{

/**
 * @ingroup scheduler
 * TODO: Description
 *
 *
 * To suppress adjustment of broadcast or groupcast L2 IDs, this model uses a MaximumL2Id
 * attribute to indicate the maximum value of L2 ID that will be controlled by this controller.
 * For values greater than this maximum, this controller returns MCS 0.
 * The value is a 32 bit unsigned integer initialized to the value 200.
 */
class NR_EXPORT NrSlOllaMcsController : public NrSlMcsController
{
  public:
    /**
     * @brief Get the type id
     * @return the type id of the class
     */
    static TypeId GetTypeId();

    /**
     * @brief NrSlOllaMcsController constructor
     */
    NrSlOllaMcsController();

    /**
     * @brief Destructor.  Cancels any pending SaveSinr and CQI update events.
     */
    ~NrSlOllaMcsController() override;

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
     * Compute the value of an OLLA offset after decay toward zero at a
     * constant rate.  Decay accumulates from the later of decayStartAt
     * and lastWrittenAt, and stops at zero (the offset never changes
     * sign).
     *
     * This is a static utility method that can be used independently of an
     * NrSlOllaMcsController instance; for example, in unit tests.
     *
     * @param offset the current offset in dB
     * @param decayStartAt the time at which decay begins
     * @param lastWrittenAt the time the offset was last written
     * @param now the current time
     * @param decayRate the decay rate in dB per second (0 returns the
     *        offset unchanged)
     * @return the decayed offset in dB
     */
    static double DecayedOffset(double offset,
                                Time decayStartAt,
                                Time lastWrittenAt,
                                Time now,
                                double decayRate);

    /**
     * Get the target BLER
     *
     * @return the target BLER
     */
    [[nodiscard]] double GetTargetBler() const;
    /**
     * Set the target BLER (must not be 1.0)
     *
     * @param tbler the target BLER
     */
    void SetTargetBler(double tbler);

    /**
     * Get the SINR offset reduction applied on a NACK
     *
     * @return the NACK penalty step in dB
     */
    [[nodiscard]] double GetNackPenaltyStep() const;
    /**
     * Set the SINR offset reduction applied on a NACK; the ACK step is
     * derived from this value and the target BLER
     *
     * @param nackPenalty the NACK penalty step in dB
     */
    void SetNackPenaltyStep(double nackPenalty);

    /**
     * Get the SINR offset increase applied on an ACK
     *
     * @return the ACK step in dB
     */
    [[nodiscard]] double GetAckStep() const;

    /**
     * Get the last SINR the model received
     * for a given L2 ID.
     *
     * @param l2Id
     * The L2 ID to lookup
     *
     * @return The Last SINR for `l2Id` or an empty `std::optional`
     * if there isn't one
     */
    [[nodiscard]] std::optional<double> GetLastSinr(uint32_t l2Id) const;

  protected:
    void NotifyConstructionCompleted() override;
    void DoDispose() override;

  private:
    using L2Id = uint32_t; ///< Layer 2 ID type

    /**
     * Information recorded every time
     * `NotifyRxPssch()` is triggered
     */
    struct NR_EXPORT SinrTraceEntry
    {
        Time receivedAt;  ///< time the sample was saved
        double sinrDb;    ///< wideband SINR in dB, normalized to full band occupancy
        uint32_t poolRbs; ///< total RBs in the resource pool (for de-normalization)
    };

    /**
     * OLLA offset state for a destination
     */
    struct NR_EXPORT SinrDeltaEntry
    {
        Time updatedAt;         ///< time the offset was last written (HARQ feedback or decay)
        double sinrOffsetDelta; ///< cumulative OLLA offset in dB
        /// Start of the current streak of empty MCS selections for this
        /// destination, set when a selection entry point returns no MCS
        /// and cleared by an engaged selection or by HARQ feedback.
        std::optional<Time> nulloptSince;
    };

    /**
     * CQI estimate for a destination, exported to DoGetGrantParams.
     * The sinrDb is the max over the per-destination ring buffer of
     * recent raw SINR samples, periodically gated by `CqiPeriod`.
     */
    struct NR_EXPORT FilteredSinrEntry
    {
        Time timestamp; ///< time the estimate was last updated
        double sinrDb{std::numeric_limits<double>::lowest()}; ///< max-filtered SINR in dB
                                                              ///< (wideband, full band occupancy)
    };

    void DoSetNrSlUeMacScheduler(Ptr<NrSlUeMacSchedulerDefault> scheduler) override;
    GrantParams DoGetGrantParams(uint32_t dstL2Id,
                                 SidelinkInfo::CastType castType,
                                 uint32_t numRbs,
                                 uint32_t tbSize) override;
    McsSelection DoConfirmGrantMcs(uint32_t dstL2Id,
                                   SidelinkInfo::CastType castType,
                                   uint32_t numRbs,
                                   uint8_t numTx) override;

    /**
     * Minimum-width query over the channel estimate (filtered wideband
     * SINR plus the OLLA offset), walking widths as in the grant path.
     * Unlike the selection entry points, this query is side-effect free:
     * the offset decay is computed read-only (the stored offset is not
     * written), no empty-selection streak is started or cleared, and no
     * MCS is pushed to the scheduler, so routing-driven queries cannot
     * perturb the offset-recovery dynamics.
     *
     * @param dstL2Id the destination L2 ID
     * @param tbSize the transport block size in bytes
     * @return the narrowest qualifying width in subchannels, or std::nullopt
     */
    std::optional<uint16_t> DoGetMinSubchannels(uint32_t dstL2Id, uint32_t tbSize) override;
    /**
     * Trace sink for PSSCH receptions; schedules saving of the SINR sample
     * for transmissions from this controller's source L2 ID
     *
     * @param context the trace context
     * @param traceParams the PSSCH reception trace parameters
     */
    void NotifyRxPssch(std::string context, SlRxDataPacketTraceParams traceParams);
    /**
     * Trace sink for HARQ feedback; updates the OLLA offset for the destination
     *
     * @param harqInfo the HARQ feedback information
     */
    void RxHarqFeedback(const SlHarqInfo& harqInfo);

    /**
     * Decay the destination's OLLA offset toward zero if the controller
     * has been returning empty MCS selections for the destination for
     * longer than OffsetRecoveryDelay.  Called from both selection entry
     * points before the offset is read, so the decay is applied lazily at
     * query time; because the scheduler queries every slot while the
     * destination has pending data, this is equivalent to continuous
     * decay.  Without this recovery, an offset that predicts no feasible
     * MCS at any width blocks all transmissions, and with no transmissions
     * there is no HARQ feedback to ever move the offset again.
     *
     * @param dstL2Id the destination L2 ID
     */
    void ApplyOffsetRecovery(uint32_t dstL2Id);

    /**
     * Record whether a selection entry point returned an MCS or an empty
     * selection for the destination.  An empty selection starts the
     * streak (if one is not already running) whose duration determines
     * when offset recovery begins; a returned MCS clears the streak.  A
     * destination with no offset entry is not tracked (there is nothing
     * to decay).
     *
     * @param dstL2Id the destination L2 ID
     * @param mcsReturned true if an MCS was returned, false for an empty
     *        selection
     */
    void TrackSelectionOutcome(uint32_t dstL2Id, bool mcsReturned);
    /**
     * Connect the PSSCH reception and HARQ feedback trace sinks
     */
    void ConfigureTraces();
    /**
     * Save a SINR sample for a destination
     *
     * @param destination the destination L2 ID
     * @param entry the SINR sample
     */
    void SaveSinr(L2Id destination, SinrTraceEntry entry);

    /**
     * Sample the current max over the raw-sample buffer into
     * m_filteredSinrTraces for the given destination, and schedule the
     * next CQI update.  Invoked periodically every `CqiPeriod`.
     *
     * @param destination the destination L2 ID
     */
    void UpdateFilteredSinr(L2Id destination);

    /**
     * Compute the max over the per-destination raw-sample ring buffer
     * and store the result in m_filteredSinrTraces as the current CQI
     * estimate.  The buffer must be non-empty.
     *
     * @param destination the destination L2 ID
     */
    void EmitFilteredSinr(L2Id destination);

    /**
     * SINR estimate for a destination, in the wideband reference frame
     * (full band occupancy)
     */
    struct SinrEstimate
    {
        double filteredSinrDb{0.0};  ///< filtered (CQI) wideband SINR in dB
        double sinrOffsetDelta{0.0}; ///< OLLA offset in dB
        double baseEstimate{0.0};    ///< filtered SINR plus OLLA offset, in dB
    };

    /**
     * Get the SINR estimate for a destination, applying offset recovery
     * first, and fire the SinrEstimate trace.
     *
     * @param dstL2Id the destination L2 ID
     * @return the estimate, or std::nullopt if the destination has no
     *         history or its channel estimate is stale
     */
    std::optional<SinrEstimate> GetSinrEstimate(uint32_t dstL2Id);

    /**
     * De-normalize a wideband SINR estimate to the sub-band SINR at an
     * allocation width.
     *
     * @param widebandSinrDb the wideband SINR in dB
     * @param lSubch the allocation width in subchannels
     * @param subChSize the subchannel size in RBs
     * @return the sub-band SINR in dB
     */
    double SubBandSinr(double widebandSinrDb, uint16_t lSubch, uint16_t subChSize) const;

    /**
     * Calculate the max of the values in the buffer.  Used as the
     * receiver-side filter operator: the cleanest recent sample drives
     * the CQI estimate, suppressing collision-corrupted samples that
     * would otherwise pull the estimate down.
     *
     * @param buffer non-empty deque of SINR values
     * @return the maximum value
     */
    static double Max(const std::deque<double>& buffer);

    std::unordered_map<L2Id, SinrTraceEntry>
        m_sinrTraces; ///< latest raw SINR sample per destination
    std::unordered_map<L2Id, FilteredSinrEntry>
        m_filteredSinrTraces; ///< CQI estimate (max over raw samples, periodically gated)
    std::unordered_map<L2Id, std::deque<double>>
        m_sinrBuffer; ///< ring buffer of recent raw SINR samples per destination
    std::unordered_map<L2Id, SinrDeltaEntry> m_sinrDeltas; ///< OLLA offset per destination
    std::unordered_map<L2Id, std::vector<EventId>> m_saveSinrEvents; ///< pending SaveSinr events
    std::unordered_map<L2Id, EventId> m_cqiUpdateEvents;             ///< pending CQI update events

    Ptr<NrSlErrorModel> m_slErrorModel;       ///< `ErrorModel` attribute
    Ptr<RandomVariableStream> m_rxPsschDelay; ///< `RxPsschDelay` attribute
    Ptr<RandomVariableStream> m_cqiPeriod;    ///< `CqiPeriod` attribute
    L2Id m_srcL2Id{};                         ///< source L2 id;
    L2Id m_maximumL2Id{};                     ///< maximum L2 id value to control;
    /// `TargetBler` attribute,
    /// Initialized to `1.0` to avoid violating
    /// the precondition of `m_targetBler != 0`
    /// for the `PenaltyStep` attribute
    double m_targetBler{1.0};
    double m_nackPenaltyStep;    ///< `PenaltyStep` attribute
    double m_ackStep;            ///< derived from the `PenaltyStep` attribute
    double m_minSinrOffsetDelta; ///< `MinSinrDelta` attribute (a clamping value)
    double m_maxSinrOffsetDelta; ///< `MaxSinrDelta` attribute (a clamping value)
    bool m_enableClamping;       ///< `EnableClamping` attribute
    uint32_t m_medianFilterSize; ///< `MedianFilterSize` attribute (ring-buffer length)
    Time m_stalenessTime;        ///< `StalenessTime` attribute
    bool m_harqAwareTarget;      ///< `HarqAwareTarget` attribute
    bool m_dynamicNumTx;         ///< `DynamicNumTx` attribute
    Time m_offsetRecoveryDelay;  ///< `OffsetRecoveryDelay` attribute
    double m_offsetDecayRate;    ///< `OffsetDecayRate` attribute (dB/s; 0 disables recovery)

    /**
     * TracedCallback signature for the outcome of a HARQ feedback trial.
     *
     * @param mcs the MCS used for the transmission
     * @param dstL2Id the destination L2 ID
     * @param success true if the transmission was received successfully
     */
    typedef void (*TrialResultCallback)(uint8_t mcs, uint32_t dstL2Id, bool success);

    /**
     * TracedCallback signature for the SINR estimate used for MCS selection.
     *
     * Called in DoGetGrantParams() and DoConfirmGrantMcs() with the
     * unfiltered and filtered channel SINR, the cumulative OLLA offset,
     * and the combined SINR estimate (filteredSinrDb + sinrOffsetDb).
     *
     * @param dstL2Id the destination L2 ID
     * @param unfilteredSinrDb the unfiltered (latest observed) channel SINR in dB
     * @param filteredSinrDb the filtered (CQI-gated) channel SINR in dB
     * @param sinrOffsetDb the OLLA offset Delta in dB
     * @param sinrEstimateDb the SINR estimate in dB (filteredSinrDb + sinrOffsetDb)
     */
    TracedCallback<uint32_t, double, double, double, double> m_sinrEstimateTrace;

    TracedCallback<uint8_t, uint32_t, bool> m_trialResultTrace; ///< Trace for trial results
};

} // namespace ns3

#endif /* NR_SL_OLLA_MCS_CONTROLLER_H */
