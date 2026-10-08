// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-trace-helper.h"

#include "ns3/log.h"
#include "ns3/mobility-model.h"
#include "ns3/nr-sl-bwp-lookup.h"
#include "ns3/nr-sl-ue-mac.h"
#include "ns3/nr-sl-ue-phy.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/output-stream-wrapper.h"
#include "ns3/pointer.h"
#include "ns3/simulator.h"
#include "ns3/trace-helper.h"

#include <list>
#include <set>
#include <sstream>
#include <tuple>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlTraceHelper");

namespace
{

/// A resource identified by its normalized slot, starting subchannel and length
using ResourceKey = std::tuple<uint64_t, uint8_t, uint8_t>;

/**
 * Return the keys of a list of resources.
 *
 * @param resources The list of resources
 * @return The set of keys
 */
std::set<ResourceKey>
ToResourceKeys(const std::list<SlResourceInfo>& resources)
{
    std::set<ResourceKey> keys;
    for (const auto& it : resources)
    {
        keys.emplace(it.sfn.Normalize(), it.slSubchannelStart, it.slSubchannelLength);
    }
    return keys;
}

} // namespace

NrSlTraceHelper::NrSlTraceHelper()
{
    NS_LOG_FUNCTION(this);
}

void
NrSlTraceHelper::TraceUePositions(NodeContainer n, Time interval, std::string traceFileName)
{
    NS_LOG_FUNCTION(this << &n << interval.As(Time::S) << traceFileName);
    AsciiTraceHelper ascii;
    if (traceFileName.empty())
    {
        m_uePositionStream = ascii.CreateFileStream("NrSlUePositionTrace.txt");
    }
    else
    {
        m_uePositionStream = ascii.CreateFileStream(traceFileName);
    }
    // UE positions tracing
    *m_uePositionStream->GetStream() << "Time (s)\tnodeId\tx\ty\tz" << std::endl;
    for (uint32_t i = 0; i < n.GetN(); ++i)
    {
        if (interval != Seconds(0))
        {
            // Reschedule if user set a non-zero recurrence interval
            TraceUePosition(n.Get(i), interval);
        }
    }
}

void
NrSlTraceHelper::TraceUePosition(Ptr<Node> n, Time interval)
{
    NS_LOG_FUNCTION(this);
    const auto mobility = n->GetObject<MobilityModel>();
    if (mobility)
    {
        const auto position = mobility->GetPosition();
        *m_uePositionStream->GetStream()
            << "\t" << Simulator::Now().GetSeconds() << "\t" << n->GetId() << "\t" << position.x
            << "\t" << position.y << "\t" << position.z << std::endl;
        Simulator::Schedule(interval, &NrSlTraceHelper::TraceUePosition, this, n, interval);
    }
}

void
NrSlTraceHelper::TraceSensingAlgorithm(Ptr<NrSlUeMac> mac, std::string traceFileName)
{
    NS_LOG_FUNCTION(this << mac << traceFileName);
    // Each Mac can be uniquely identified by the tuple of its IMSI and its BwpId
    std::string context =
        std::to_string(mac->GetImsi()) + std::string{":"} + std::to_string(mac->GetBwpId());
    NS_ABORT_MSG_IF(m_traceSensingStreams.contains(context),
                    "This Mac already enabled for sensing trace");
    AsciiTraceHelper ascii;
    m_traceSensingStreams.emplace(context, ascii.CreateFileStream(traceFileName));
    mac->TraceConnect("SensingAlgorithm",
                      context,
                      MakeCallback(&NrSlTraceHelper::TraceSensing, this));
}

void
NrSlTraceHelper::TraceSensingAlgorithm(Ptr<Node> node,
                                       double slCenterFrequency,
                                       std::string traceFileName)
{
    NS_LOG_FUNCTION(this << node << slCenterFrequency << traceFileName);
    TraceSensingAlgorithm(GetNrSlUeMac(node, slCenterFrequency), traceFileName);
}

void
NrSlTraceHelper::TraceSchedulingAlgorithm(Ptr<NrSlUeMac> mac, std::string traceFileName)
{
    NS_LOG_FUNCTION(this << mac << traceFileName);
    // Each Mac can be uniquely identified by the tuple of its IMSI and its BwpId
    std::string context =
        std::to_string(mac->GetImsi()) + std::string{":"} + std::to_string(mac->GetBwpId());
    NS_ABORT_MSG_IF(m_traceSchedulingStreams.contains(context),
                    "This Mac already enabled for scheduling trace");
    AsciiTraceHelper ascii;
    m_traceSchedulingStreams.emplace(context, ascii.CreateFileStream(traceFileName));
    PointerValue schedPtr;
    mac->GetAttribute("NrSlUeMacScheduler", schedPtr);
    auto sched = schedPtr.GetObject()->GetObject<NrSlUeMacSchedulerDefault>();
    sched->TraceConnect("SchedulingReport",
                        context,
                        MakeCallback(&NrSlTraceHelper::TraceScheduling, this));
}

void
NrSlTraceHelper::TraceSchedulingAlgorithm(Ptr<Node> node,
                                          double slCenterFrequency,
                                          std::string traceFileName)
{
    NS_LOG_FUNCTION(this << node << slCenterFrequency << traceFileName);
    TraceSchedulingAlgorithm(GetNrSlUeMac(node, slCenterFrequency), traceFileName);
}

void
NrSlTraceHelper::TraceSensing(std::string context,
                              const struct NrSlUeMac::SensingTraceReport& report)
{
    NS_LOG_FUNCTION(this);
    NS_ABORT_MSG_UNLESS(m_traceSensingStreams.contains(context), "Context not found");
    auto stream = m_traceSensingStreams[context]->GetStream();
    std::string::size_type pos = context.find(':');
    NS_ABORT_MSG_UNLESS(pos != std::string::npos, "Error in context string: " << context);
    std::ostringstream time;
    time << Simulator::Now().GetSeconds();
    WriteSensingTrace(*stream,
                      report,
                      {{"time", time.str()},
                       {"node", context.substr(0, pos)},
                       {"bwpId", context.substr(pos + 1)}});
}

void
NrSlTraceHelper::WriteSensingTrace(std::ostream& os,
                                   const NrSlUeMac::SensingTraceReport& report,
                                   const std::vector<std::pair<std::string, std::string>>& fields)
{
    os << "#Trace";
    for (const auto& [key, value] : fields)
    {
        os << "," << key << "=" << value;
    }
    os << ",slot=" << report.m_sfn.Normalize() << ",numerology=" << +report.m_sfn.GetNumerology()
       << ",t0=" << report.m_t0 << ",tproc0=" << +report.m_tProc0 << ",t1=" << +report.m_t1
       << ",t2=" << report.m_t2 << ",subch=" << report.m_subchannels
       << ",lSubch=" << report.m_lSubch << ",prio=" << +report.m_priority
       << ",cResel=" << report.m_cResel << ",pPrimeRsvpTx=" << report.m_pPrimeRsvpTx
       << ",resPct=" << +report.m_resourcePercentage
       << ",mTotal=" << report.m_initialCandidateResourcesSize
       << ",step5aReset=" << report.m_step5aReset
       << ",rsrpIncrease=" << report.m_rsrpThresholdIncrease << "\n";

    auto afterStep5 = ToResourceKeys(report.m_candidatesAfterStep5);
    auto afterFirstPass = ToResourceKeys(report.m_candidatesAfterFirstPass);
    auto returned = ToResourceKeys(report.m_candidates);
    for (const auto& it : report.m_initialCandidates)
    {
        ResourceKey key{it.sfn.Normalize(), it.slSubchannelStart, it.slSubchannelLength};
        os << "cand," << it.sfn.Normalize() << "," << +it.slSubchannelStart << ","
           << +it.slSubchannelLength << "," << afterStep5.contains(key) << ","
           << afterFirstPass.contains(key) << "," << returned.contains(key) << "\n";
    }
    for (const auto& it : report.m_sensingData)
    {
        os << "sci," << it.sfn.Normalize() << "," << +it.sbChStart << "," << +it.sbChLength << ","
           << +it.prio << "," << it.slRsrp << "," << it.rsvp << "," << +it.gapReTx1 << ","
           << +it.sbChStartReTx1 << "," << +it.gapReTx2 << "," << +it.sbChStartReTx2 << "\n";
    }
    for (std::size_t i = 0; i < report.m_reservations.size(); i++)
    {
        for (const auto& it : report.m_reservations[i])
        {
            os << "resv," << i << "," << it.sfn.Normalize() << "," << +it.sbChStart << ","
               << +it.sbChLength << "," << +it.prio << "," << it.slRsrp << "\n";
        }
    }
    for (const auto& it : report.m_transmitHistory)
    {
        os << "tx," << it.Normalize() << "\n";
    }
    os.flush();
}

void
NrSlTraceHelper::TraceScheduling(std::string context,
                                 const struct NrSlUeMacSchedulerDefault::SchedulingReport& report)
{
    NS_LOG_FUNCTION(this);
    NS_ABORT_MSG_UNLESS(m_traceSchedulingStreams.contains(context), "Context not found");
    auto stream = m_traceSchedulingStreams[context]->GetStream();
    std::string::size_type pos = context.find(':');
    NS_ABORT_MSG_UNLESS(pos != std::string::npos, "Error in context string: " << context);
    std::ostringstream time;
    time << Simulator::Now().GetSeconds();
    WriteSchedulingTrace(*stream,
                         report,
                         {{"time", time.str()},
                          {"node", context.substr(0, pos)},
                          {"bwpId", context.substr(pos + 1)}});
}

void
NrSlTraceHelper::WriteSchedulingTrace(
    std::ostream& os,
    const NrSlUeMacSchedulerDefault::SchedulingReport& report,
    const std::vector<std::pair<std::string, std::string>>& fields)
{
    const auto& params = report.m_transmissionParams;
    const auto& grant = report.m_grant;
    NS_ABORT_MSG_IF(grant.slotAllocations.empty(), "Scheduling report for an empty grant");
    os << "#Trace";
    for (const auto& [key, value] : fields)
    {
        os << "," << key << "=" << value;
    }
    os << ",slot=" << report.m_sfn.Normalize() << ",numerology=" << +report.m_sfn.GetNumerology()
       << ",subch=" << report.m_subchannels << ",psfchPeriod=" << report.m_psfchPeriod
       << ",t1=" << +report.m_t1 << ",t2=" << report.m_t2 << ",lSubch=" << params.m_lSubch
       << ",prio=" << +params.m_priority << ",pRsvpTx=" << params.m_pRsvpTx.GetMilliSeconds()
       << ",cResel=" << params.m_cResel << ",dst=" << grant.slotAllocations.begin()->dstL2Id
       << ",dynamic=" << grant.isDynamic << ",harqEnabled=" << grant.harqEnabled
       << ",nSelected=" << +grant.nSelected << ",tbSize=" << grant.tbSize << "\n";

    auto offered = ToResourceKeys(report.m_filteredCandidates);
    for (const auto& it : report.m_candidates)
    {
        ResourceKey key{it.sfn.Normalize(), it.slSubchannelStart, it.slSubchannelLength};
        os << "cand," << it.sfn.Normalize() << "," << +it.slSubchannelStart << ","
           << +it.slSubchannelLength << "," << offered.contains(key) << "\n";
    }
    for (const auto& it : report.m_publishedGrants)
    {
        os << "pub," << it.sfn.Normalize() << "," << +it.slPsschSubChStart << ","
           << +it.slPsschSubChLength << "\n";
    }
    for (const auto& [dst, grants] : report.m_unpublishedGrants)
    {
        for (const auto& unpublished : grants)
        {
            for (const auto& it : unpublished.slotAllocations)
            {
                os << "unpub," << dst << "," << it.sfn.Normalize() << "," << +it.slPsschSubChStart
                   << "," << +it.slPsschSubChLength << "," << +it.ndi << "\n";
            }
        }
    }
    for (const auto& it : grant.slotAllocations)
    {
        os << "new," << it.sfn.Normalize() << "," << +it.slPsschSubChStart << ","
           << +it.slPsschSubChLength << "," << +it.ndi << "\n";
    }
    os.flush();
}

Ptr<NrSlUeMac>
NrSlTraceHelper::GetNrSlUeMac(Ptr<Node> node, double slCenterFrequency) const
{
    NS_LOG_FUNCTION(this << node << slCenterFrequency);
    Ptr<NrSlUeMac> found;
    for (uint32_t i = 0; i < node->GetNDevices(); i++)
    {
        auto device = DynamicCast<NrUeNetDevice>(node->GetDevice(i));
        if (!device)
        {
            continue;
        }
        if (auto mac = NrSlBwpLookup::GetNrSlUeMac(device, slCenterFrequency))
        {
            NS_ABORT_MSG_IF(found,
                            "Node " << node->GetId() << " has more than one NrSlUeMac at "
                                    << slCenterFrequency << " Hz");
            found = mac;
        }
    }
    NS_ABORT_MSG_UNLESS(found,
                        "Node " << node->GetId() << " has no NrSlUeMac at " << slCenterFrequency
                                << " Hz");
    return found;
}

Ptr<NrSlUeMacScheduler>
NrSlTraceHelper::GetNrSlUeMacScheduler(Ptr<Node> node, double slCenterFrequency) const
{
    NS_LOG_FUNCTION(this << node << slCenterFrequency);
    auto mac = GetNrSlUeMac(node, slCenterFrequency);
    PointerValue val;
    mac->GetAttribute("NrSlUeMacScheduler", val);
    NS_ABORT_MSG_UNLESS(val.Get<NrSlUeMacScheduler>(), "No scheduler found");
    return val.Get<NrSlUeMacScheduler>();
}

Ptr<NrSlSpectrumPhy>
NrSlTraceHelper::GetNrSlSpectrumPhy(Ptr<Node> node, double slCenterFrequency) const
{
    NS_LOG_FUNCTION(this << node << slCenterFrequency);
    Ptr<NrSlSpectrumPhy> found;
    for (uint32_t i = 0; i < node->GetNDevices(); i++)
    {
        auto device = DynamicCast<NrUeNetDevice>(node->GetDevice(i));
        if (!device)
        {
            continue;
        }
        if (auto phy = NrSlBwpLookup::GetNrSlUePhy(device, slCenterFrequency))
        {
            NS_ABORT_MSG_IF(found,
                            "Node " << node->GetId() << " has more than one NrSlSpectrumPhy at "
                                    << slCenterFrequency << " Hz");
            found = DynamicCast<NrSlSpectrumPhy>(phy->GetSpectrumPhy());
            NS_ABORT_MSG_UNLESS(found, "Sidelink PHY has no NrSlSpectrumPhy");
        }
    }
    NS_ABORT_MSG_UNLESS(found,
                        "Node " << node->GetId() << " has no NrSlSpectrumPhy at "
                                << slCenterFrequency << " Hz");
    return found;
}

} // namespace ns3
