// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#ifndef NR_SL_TRACE_HELPER_H
#define NR_SL_TRACE_HELPER_H

#include "ns3/callback.h"
#include "ns3/node-container.h"
#include "ns3/nr-export.h"
#include "ns3/nr-sl-phy-mac-common.h"
#include "ns3/nr-sl-spectrum-phy.h"
#include "ns3/nr-sl-ue-mac-scheduler-default.h"
#include "ns3/nr-sl-ue-mac-scheduler.h"
#include "ns3/nr-sl-ue-mac.h"
#include "ns3/nstime.h"
#include "ns3/output-stream-wrapper.h"
#include "ns3/ptr.h"
#include "ns3/sfnsf.h"

#include <ostream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ns3
{

class NrSlUeMac;
class OutputStreamWrapper;

/**
 * @brief Helper class to trace NR sidelink sensing, scheduling, and UE positions to files
 */
class NR_EXPORT NrSlTraceHelper
{
  public:
    /**
     * @brief NrSlTraceHelper
     */
    NrSlTraceHelper();
    /**
     * @brief Generate NrSlUePositionTrace.txt that polls UE positions
     *
     * By default, the trace file will be named "NrSlUePositionTrace.txt" unless
     * another trace file name is provided.
     *
     * Traces will be printed every second by default but the interval can be
     * configured to a different value.  If the user configures a recurrence interval
     * of zero, the trace will only be written at simulation time zero.
     *
     * @param n NodeContainer with the UE nodes to trace
     * @param interval Time interval between tracing positions
     * @param traceFileName Optional trace file name for output
     */
    void TraceUePositions(NodeContainer n,
                          Time interval = Seconds(1),
                          std::string traceFileName = "");
    /**
     * @brief Generate a trace file of the operation of the sensing algorithm
     *
     * @param mac The NrSlUeMac instance to trace
     * @param traceFileName Trace file name
     */
    void TraceSensingAlgorithm(Ptr<NrSlUeMac> mac, std::string traceFileName);
    /**
     * @brief Generate a trace file of the operation of the sensing algorithm
     *
     * A fatal error will occur if the Node does not have exactly one NrSlUeMac
     * on the sidelink BWP with the given center frequency.
     *
     * @param node The Node containing the NrSlUeMac instance to trace
     * @param slCenterFrequency The center frequency of the sidelink BWP (Hz)
     * @param traceFileName Trace file name
     */
    void TraceSensingAlgorithm(Ptr<Node> node, double slCenterFrequency, std::string traceFileName);
    /**
     * @brief Generate a trace file of the operation of the scheduling algorithm
     *
     * @param mac The NrSlUeMac instance to trace
     * @param traceFileName Trace file name
     */
    void TraceSchedulingAlgorithm(Ptr<NrSlUeMac> mac, std::string traceFileName);
    /**
     * @brief Generate a trace file of the operation of the scheduling algorithm
     *
     * A fatal error will occur if the Node does not have exactly one NrSlUeMac
     * on the sidelink BWP with the given center frequency.
     *
     * @param node The Node containing the NrSlUeMac instance to trace
     * @param slCenterFrequency The center frequency of the sidelink BWP (Hz)
     * @param traceFileName Trace file name
     */
    void TraceSchedulingAlgorithm(Ptr<Node> node,
                                  double slCenterFrequency,
                                  std::string traceFileName);
    /**
     * @brief Write one execution of the sensing algorithm in the sensing trace format
     *
     * The record starts with a header line '#Trace,key=value,...' holding the
     * given fields followed by the scalar fields of the report.  Each following
     * line is one record, whose first field is its type:
     *
     * - cand,slot,start,len,afterStep5,afterFirstPass,final: an S_A candidate
     *   at step 4, with flags (0 or 1) telling whether it was still present
     *   after step 5 (before step 5a), after the first step-6 pass, and in the
     *   returned set
     * - sci,slot,start,len,prio,rsrp,rsvp,gap1,start1,gap2,start2: a sensed SCI
     * - resv,sci,slot,start,len,prio,rsrp: a step-6 projected reservation of
     *   the sci record with the (0-based) index sci
     * - tx,slot: a slot of the transmit history
     *
     * Slots are normalized slot numbers.  The lists of the report are only
     * filled if the SensingAlgorithm trace source is connected.
     *
     * @param os The output stream
     * @param report The sensing report
     * @param fields Header fields written before those of the report, as (key, value) pairs
     */
    static void WriteSensingTrace(std::ostream& os,
                                  const NrSlUeMac::SensingTraceReport& report,
                                  const std::vector<std::pair<std::string, std::string>>& fields);
    /**
     * @brief Write one created grant in the scheduling trace format
     *
     * The record starts with a header line '#Trace,key=value,...' holding the
     * given fields followed by the scalar fields of the report.  The header's
     * harqEnabled field refers to HARQ feedback, so a grant with blind
     * retransmissions has harqEnabled=0 and nSelected greater than 1.  Each
     * following line is one record, whose first field is its type:
     *
     * - cand,slot,start,len,offered: an S_A candidate returned by sensing, with
     *   a flag (0 or 1) telling whether it was offered to this grant; it was
     *   not if it overlaps an own grant, including an earlier grant of the same
     *   scheduling call
     * - pub,slot,start,len: a resource of a published grant
     * - unpub,dst,slot,start,len,ndi: a resource of an unpublished grant,
     *   including all of its SPS periods
     * - new,slot,start,len,ndi: a resource of the new grant, including all of
     *   its SPS periods
     *
     * Slots are normalized slot numbers.
     *
     * @param os The output stream
     * @param report The scheduling report
     * @param fields Header fields written before those of the report, as (key, value) pairs
     */
    static void WriteSchedulingTrace(
        std::ostream& os,
        const NrSlUeMacSchedulerDefault::SchedulingReport& report,
        const std::vector<std::pair<std::string, std::string>>& fields);
    /**
     * Return the NrSlUeMac of a node on the sidelink BWP with a given center
     * frequency.  There must be exactly one such NrSlUeMac on the node.
     *
     * @param node The node pointer
     * @param slCenterFrequency The center frequency of the sidelink BWP (Hz)
     * @return A pointer to NrSlUeMac
     */
    Ptr<NrSlUeMac> GetNrSlUeMac(Ptr<Node> node, double slCenterFrequency) const;
    /**
     * Return the NrSlUeMacScheduler of a node on the sidelink BWP with a given
     * center frequency.  There must be exactly one NrSlUeMac on that BWP on
     * the node.
     *
     * @param node The node pointer
     * @param slCenterFrequency The center frequency of the sidelink BWP (Hz)
     * @return A pointer to NrSlUeMacScheduler
     */
    Ptr<NrSlUeMacScheduler> GetNrSlUeMacScheduler(Ptr<Node> node, double slCenterFrequency) const;
    /**
     * Return the NrSlSpectrumPhy of a node on the sidelink BWP with a given
     * center frequency.  There must be exactly one such NrSlSpectrumPhy on the
     * node.
     *
     * @param node The node pointer
     * @param slCenterFrequency The center frequency of the sidelink BWP (Hz)
     * @return A pointer to NrSlSpectrumPhy
     */
    Ptr<NrSlSpectrumPhy> GetNrSlSpectrumPhy(Ptr<Node> node, double slCenterFrequency) const;

  private:
    /**
     * @brief Write a trace line and schedule recurrence of this method
     *
     * @param n Node pointer to trace
     * @param interval Time interval between tracing events
     */
    void TraceUePosition(Ptr<Node> n, Time interval);
    /**
     * Trace sink for sensing algorithm
     * @param context context for this trace
     * @param report sensing report.
     */
    void TraceSensing(std::string context, const struct NrSlUeMac::SensingTraceReport& report);

    /**
     * Trace sink for scheduling report
     * @param context the trace context
     * @param report the SchedulingReport
     */
    void TraceScheduling(std::string context,
                         const struct NrSlUeMacSchedulerDefault::SchedulingReport& report);

    std::unordered_map<std::string, Ptr<OutputStreamWrapper>>
        m_traceSensingStreams; //!< container for output streams
    std::unordered_map<std::string, Ptr<OutputStreamWrapper>>
        m_traceSchedulingStreams; //!< container for output streams

    Ptr<OutputStreamWrapper> m_uePositionStream; //!< output stream for UE positions
};

} // namespace ns3

#endif // NR_SL_TRACE_HELPER_H
