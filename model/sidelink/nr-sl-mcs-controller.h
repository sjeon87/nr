// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#ifndef NR_SL_MCS_CONTROLLER_H
#define NR_SL_MCS_CONTROLLER_H

#include "nr-sl-comm-resource-pool.h"
#include "nr-sl-error-model.h"
#include "nr-sl-ue-mac.h"

#include "ns3/nr-export.h"
#include "ns3/object.h"
#include "ns3/ptr.h"
#include "ns3/traced-callback.h"

#include <optional>
#include <utility>
#include <vector>

namespace ns3
{

class Node;
class NrSlSpectrumPhy;
class NrSlUeMacSchedulerDefault;

/**
 * @ingroup scheduler
 *
 * @brief Per-grant parameters returned by an MCS controller at grant creation.
 *
 * mcs is the selected MCS, or std::nullopt if the controller predicts that
 * nothing is deliverable at the queried allocation width.  numTx is the
 * per-grant number of transmissions to reserve in SCI-1A; it is set whenever
 * mcs is set.  feasibleTbSize is the largest TB size (in bytes) the
 * controller predicts deliverable at (mcs, numTx, width); controllers
 * without a deliverability predictor leave it std::nullopt and the
 * scheduler sizes the TB from the MCS and width.
 */
struct NR_EXPORT GrantParams
{
    std::optional<uint8_t> mcs;   //!< Selected MCS, or std::nullopt if nothing is deliverable
    std::optional<uint8_t> numTx; //!< Per-grant announced numTx; set whenever mcs is set
    std::optional<uint32_t>
        feasibleTbSize; //!< Largest deliverable TB size in bytes, or std::nullopt
};

/**
 * @ingroup scheduler
 *
 * @brief MCS selection returned by an MCS controller at SPS grant publication.
 *
 * mcs is the selected MCS, or std::nullopt if the controller predicts that
 * nothing is deliverable at the grant's fixed allocation width and per-TB
 * transmission count.  feasibleTbSize is the largest TB size (in bytes) the
 * controller predicts deliverable there; controllers without a
 * deliverability predictor leave it std::nullopt.
 */
struct NR_EXPORT McsSelection
{
    std::optional<uint8_t> mcs; //!< Selected MCS, or std::nullopt if nothing is deliverable
    std::optional<uint32_t>
        feasibleTbSize; //!< Largest deliverable TB size in bytes, or std::nullopt
};

/**
 * @ingroup scheduler
 *
 * This object is compatible with NrSlUeMacSchedulerDefault and any subclasses
 *
 * @brief Abstract interface for all MCS controllers
 */
class NR_EXPORT NrSlMcsController : public Object
{
  public:
    /**
     * @brief Get the type id
     * @return the type id of the class
     */
    static TypeId GetTypeId();

    /**
     * @brief NrSlMcsController constructor
     */
    NrSlMcsController();

    /**
     * Assign a fixed random variable stream number to the random variables
     * used by this model.  Return the number of streams (possibly zero) that
     * have been assigned.
     *
     * @param stream first stream index to use
     * @return the number of stream indices assigned by this model
     */
    virtual int64_t AssignStreams(int64_t stream);

    /**
     * Set the pointer to the NrSlUeMac
     * @param mac The pointer to the NrSlUeMac
     */
    void SetNrSlUeMac(Ptr<NrSlUeMac> mac);

    /**
     * Set the pointer to the NrSlUeMacScheduler
     * @param scheduler The pointer to the NrSlUeMacScheduler
     */
    void SetNrSlUeMacScheduler(Ptr<NrSlUeMacSchedulerDefault> scheduler);

    /**
     * Get the per-grant parameters for the given destination at grant
     * creation.  The allocation width is exact: the controller evaluates
     * candidate MCS values at numRbs resource blocks, not at a narrower
     * width of its own choosing.  Delegates to the subclass
     * DoGetGrantParams() and calls the GrantSelection trace source.
     *
     * @param dstL2Id the destination L2 ID
     * @param castType the cast type for this logical channel
     * @param numRbs the exact allocation width in resource blocks
     * @param tbSize the requested transport block size in bytes
     * @return the selected GrantParams; mcs is std::nullopt if the
     *         controller predicts that nothing is deliverable at this
     *         width, otherwise numTx is also set and feasibleTbSize
     *         reports the TB size deliverable at (mcs, numTx, width)
     */
    GrantParams GetGrantParams(uint32_t dstL2Id,
                               SidelinkInfo::CastType castType,
                               uint32_t numRbs,
                               uint32_t tbSize);

    /**
     * Re-select the MCS for an existing SPS grant at publication time.
     * Both the allocation width and the per-TB transmission count are
     * fixed by the grant: the controller evaluates candidate MCS values
     * at exactly numRbs resource blocks with soft combining over exactly
     * numTx transmissions.  The selection is payload-independent; the
     * scheduler decides payload adequacy after the call.  Delegates to
     * the subclass DoConfirmGrantMcs() and calls the McsConfirmation
     * trace source.
     *
     * @param dstL2Id the destination L2 ID
     * @param castType the cast type for this logical channel
     * @param numRbs the grant's fixed allocation width in resource blocks
     * @param numTx the grant's fixed per-TB transmission count
     * @return the selected McsSelection; mcs is std::nullopt if the
     *         controller predicts that nothing is deliverable at the
     *         fixed width and transmission count
     */
    McsSelection ConfirmGrantMcs(uint32_t dstL2Id,
                                 SidelinkInfo::CastType castType,
                                 uint32_t numRbs,
                                 uint8_t numTx);

    /**
     * Predict the minimum allocation width, in subchannels, able to
     * deliver a transport block of tbSize bytes to the given destination
     * at the controller's configured target.  Unlike GetGrantParams(),
     * this query is not tied to a grant: it consumes no scheduler state,
     * fires no trace source, and has no side effects, so control-plane
     * consumers (such as a routing link-metric manager) may call it at
     * any rate.  Delegates to the subclass DoGetMinSubchannels().
     *
     * @param dstL2Id the destination L2 ID
     * @param tbSize the transport block size in bytes
     * @return the narrowest width in subchannels whose deliverable TB
     *         size is at least tbSize, or std::nullopt if no width
     *         qualifies or the controller has no deliverability
     *         predictor (the base-class default)
     */
    std::optional<uint16_t> GetMinSubchannels(uint32_t dstL2Id, uint32_t tbSize);

    /**
     * Report whether this controller implements the GetMinSubchannels()
     * query.  A consumer should treat std::nullopt from
     * GetMinSubchannels() as "no feasible width" only when this method
     * returns true; otherwise it should fall back to another metric
     * source.  The base implementation returns false.
     *
     * @return true if GetMinSubchannels() is implemented meaningfully
     */
    virtual bool HasGetMinSubchannels() const;

    /**
     * Remove the controller's per-destination state for dstL2Id (for
     * example, SINR history, the OLLA offset, or Thompson sampling arm
     * statistics), so that the next selection for that destination behaves
     * as if no history existed.  An MCS already pushed to the scheduler is
     * not reset; it remains in effect until the controller's next selection
     * for that destination.  The base implementation does nothing.
     *
     * @param dstL2Id the destination L2 ID
     */
    virtual void Flush(uint32_t dstL2Id);

    /**
     * Set the numerology of the associated resource pool.  If not set
     * explicitly, this object will perform a lazy fetch of the value
     * from the associated NrSlUeMac upon the first call to GetGrantParams().
     *
     * @param numerology the numerology value
     */
    void SetNumerology(uint16_t numerology);

    /**
     * TracedCallback signature for grant-parameter selection events.
     *
     * @param params the selected grant parameters (mcs and numTx)
     * @param dstL2Id the destination L2 ID
     * @param castType the cast type for this logical channel
     * @param numRbs the exact allocation width in resource blocks, as
     *        passed to GetGrantParams()
     * @param tbSize the requested transport block size in bytes
     */
    typedef void (*GrantSelectionCallback)(GrantParams params,
                                           uint32_t dstL2Id,
                                           SidelinkInfo::CastType castType,
                                           uint32_t numRbs,
                                           uint32_t tbSize);

    /**
     * TracedCallback signature for publication MCS confirmation events.
     *
     * @param selection the selected MCS and deliverable TB size
     * @param dstL2Id the destination L2 ID
     * @param castType the cast type for this logical channel
     * @param numRbs the grant's fixed allocation width in resource
     *        blocks, as passed to ConfirmGrantMcs()
     * @param numTx the grant's fixed per-TB transmission count
     */
    typedef void (*McsConfirmationCallback)(McsSelection selection,
                                            uint32_t dstL2Id,
                                            SidelinkInfo::CastType castType,
                                            uint32_t numRbs,
                                            uint8_t numTx);

  protected:
    void DoDispose() override;

    /**
     * Build a SlotInfo from the MAC's active transmit pool configuration.
     *
     * @return the SlotInfo for the transmitter pool
     */
    NrSlCommResourcePool::SlotInfo CreateSlotInfo() const;

    /**
     * Convert an allocation width in RBs to whole subchannels, asserting
     * that the allocation spans at least one subchannel.
     *
     * @param numRbs the allocation width in RBs
     * @param subChSize the subchannel size in RBs
     * @return the allocation width in subchannels
     */
    static uint16_t NumSubchannels(uint32_t numRbs, uint16_t subChSize);

    /**
     * Find the highest MCS whose predicted effective BLER at the given
     * SNR and allocation width meets the target BLER, along with the TB
     * size deliverable at that (MCS, width).  The prediction soft-combines
     * numAttempts transmissions (RV sequence {0, 2, 3, 1}) and queries the
     * error model with the full TB size deliverable at each candidate
     * (MCS, width), so the result is payload-independent.
     *
     * @param snrDb the sub-band SNR (or SINR) estimate in dB at the
     *        allocation width
     * @param lSubch the allocation width in subchannels
     * @param numAttempts the number of transmissions to soft-combine
     * @param slotInfo the slot configuration of the transmitter pool
     * @param errorModel the error model used to predict the BLER
     * @param targetBler the target effective BLER
     * @return the highest safe MCS and its deliverable TB size, or all
     *         std::nullopt if no MCS meets the target
     */
    McsSelection HighestSafeMcsAtWidth(double snrDb,
                                       uint16_t lSubch,
                                       uint8_t numAttempts,
                                       const NrSlCommResourcePool::SlotInfo& slotInfo,
                                       Ptr<const NrSlErrorModel> errorModel,
                                       double targetBler) const;

    /**
     * Get the sidelink spectrum PHY of every UE device in the simulation on
     * the sidelink bandwidth part of this controller's scheduler.  Devices
     * without that bandwidth part are skipped.
     *
     * @return the (node, spectrum PHY) pairs, in node list order
     */
    std::vector<std::pair<Ptr<Node>, Ptr<NrSlSpectrumPhy>>> GetNrSlSpectrumPhys() const;

    Ptr<NrSlUeMac> m_mac;                       //!< Pointer to NrSlUeMac
    Ptr<NrSlUeMacSchedulerDefault> m_scheduler; //!< Pointer to NrSlUeMacScheduler
    std::optional<uint16_t> m_numerology;       //!< Numerology of the resource pool

  private:
    /**
     * Subclass implementation of grant-parameter selection.
     *
     * @param dstL2Id the destination L2 ID
     * @param castType the cast type for this logical channel
     * @param numRbs the exact allocation width in resource blocks
     * @param tbSize the requested transport block size in bytes
     * @return the selected GrantParams
     */
    virtual GrantParams DoGetGrantParams(uint32_t dstL2Id,
                                         SidelinkInfo::CastType castType,
                                         uint32_t numRbs,
                                         uint32_t tbSize) = 0;

    /**
     * Subclass implementation of publication MCS re-selection.
     *
     * @param dstL2Id the destination L2 ID
     * @param castType the cast type for this logical channel
     * @param numRbs the grant's fixed allocation width in resource blocks
     * @param numTx the grant's fixed per-TB transmission count
     * @return the selected McsSelection
     */
    virtual McsSelection DoConfirmGrantMcs(uint32_t dstL2Id,
                                           SidelinkInfo::CastType castType,
                                           uint32_t numRbs,
                                           uint8_t numTx) = 0;

    /**
     * Subclass implementation of the minimum-width query.  The base
     * implementation returns std::nullopt: a controller without a
     * deliverability predictor cannot answer.
     *
     * @param dstL2Id the destination L2 ID
     * @param tbSize the transport block size in bytes
     * @return the narrowest qualifying width in subchannels, or std::nullopt
     */
    virtual std::optional<uint16_t> DoGetMinSubchannels(uint32_t dstL2Id, uint32_t tbSize);

    /**
     * Virtual method to allow subclasses to apply post-conditions on setting the scheduler
     * pointer
     * @param scheduler The pointer to the NrSlUeMacScheduler
     */
    virtual void DoSetNrSlUeMacScheduler(Ptr<NrSlUeMacSchedulerDefault> scheduler);

    TracedCallback<GrantParams, uint32_t, SidelinkInfo::CastType, uint32_t, uint32_t>
        m_grantSelectionTrace; //!< Trace source for grant-parameter selection events
    TracedCallback<McsSelection, uint32_t, SidelinkInfo::CastType, uint32_t, uint8_t>
        m_mcsConfirmationTrace; //!< Trace source for publication MCS confirmation events
};

} // namespace ns3

#endif /* NR_SL_MCS_CONTROLLER_H */
