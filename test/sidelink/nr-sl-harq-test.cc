/*
 *   Copyright (c) 2022 University of Washington
 *
 *   SPDX-License-Identifier: GPL-2.0-only AND NIST-Software
 *
 *
 *
 */

#include "ns3/application-container.h"
#include "ns3/boolean.h"
#include "ns3/cc-bwp-helper.h"
#include "ns3/channel-condition-model.h"
#include "ns3/config.h"
#include "ns3/data-rate.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/ipv4-static-routing-helper.h"
#include "ns3/ipv4.h"
#include "ns3/ipv6-static-routing-helper.h"
#include "ns3/ipv6.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/log.h"
#include "ns3/mobility-helper.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/nr-channel-helper.h"
#include "ns3/nr-control-messages.h"
#include "ns3/nr-eesm-ir-t1.h"
#include "ns3/nr-helper.h"
#include "ns3/nr-phy.h"
#include "ns3/nr-point-to-point-epc-helper.h"
#include "ns3/nr-rrc-sap.h"
#include "ns3/nr-sl-comm-resource-pool.h"
#include "ns3/nr-sl-error-model.h"
#include "ns3/nr-sl-harq-phy.h"
#include "ns3/nr-sl-helper.h"
#include "ns3/nr-sl-phy-mac-common.h"
#include "ns3/nr-sl-preconfiguration-factory.h"
#include "ns3/nr-sl-spectrum-phy.h"
#include "ns3/nr-sl-static-error-model.h"
#include "ns3/nr-sl-ue-mac-harq.h"
#include "ns3/nr-sl-ue-mac-scheduler-default.h"
#include "ns3/nr-sl-ue-mac.h"
#include "ns3/nr-sl-ue-phy.h"
#include "ns3/nr-ue-mac.h"
#include "ns3/nr-ue-net-device.h"
#include "ns3/nr-ue-phy.h"
#include "ns3/nstime.h"
#include "ns3/on-off-helper.h"
#include "ns3/packet-sink-helper.h"
#include "ns3/packet-sink.h"
#include "ns3/pointer.h"
#include "ns3/position-allocator.h"
#include "ns3/ptr.h"
#include "ns3/single-model-spectrum-channel.h"
#include "ns3/spectrum-value.h"
#include "ns3/string.h"
#include "ns3/test.h"
#include "ns3/three-gpp-v2v-propagation-loss-model.h"
#include "ns3/uinteger.h"
#include "ns3/vector.h"

#include <algorithm>
#include <bitset>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <vector>

/**
 * @file nr-sl-harq-test.cc
 * @ingroup test
 *
 */
namespace ns3
{

namespace test
{

NS_LOG_COMPONENT_DEFINE("NrSlHarqTest");

/**
 * @brief Utility function converting a string to an enum
 *
 * @param castType The cast type represented as a string
 * @return The cast type represented as an enum
 */
SidelinkInfo::CastType
ConvertToEnum(const std::string& castType)
{
    if (castType == "groupcast")
    {
        return SidelinkInfo::CastType::GroupcastNegativeOnly;
    }
    else if (castType == "broadcast")
    {
        return SidelinkInfo::CastType::Broadcast;
    }
    else if (castType == "unicast")
    {
        return SidelinkInfo::CastType::Unicast;
    }
    NS_FATAL_ERROR("Unknown cast type " << castType);
}

/**
 * Error model for forcing specific sequences of decode failures, for testing
 *
 * The vector passed in is used to override the m_tbler value on the first
 * UE receiver, instead of calling the static error model.  It applies to
 * the SCI 2A and data decoding.  If the size of
 * the vector is smaller than the number of calls to the error model, the
 * vector is repeatedly reused via modulo arithmetic on its index.
 *
 * As an example, the pattern [0, 1] will result in the SCI 2A having
 * an error rate of 0 and the TB having an error rate of 1.  This pattern
 * will then repeat for each subsequent call to the error model.
 *
 * SCI 1 decoding failures are forced separately, on selected calls of
 * GetSci1ErrorRate(); the static error model is used for the other calls.
 */
class SlHarqTestErrorModel : public NrSlStaticErrorModel
{
  public:
    /**
     * @brief GetTypeId
     * @return the TypeId of the class
     */
    static TypeId GetTypeId();

    SlHarqTestErrorModel();

    double GetSci1ErrorRate(uint8_t mcs, uint8_t numerology, double sinrDb) const override;
    double GetSci2ErrorRate(uint8_t mcs, uint8_t numerology, double sinrDb) const override;
    double GetTbler(uint8_t mcs,
                    uint8_t numerology,
                    uint8_t rv,
                    double sinrDb,
                    uint32_t tbSize,
                    uint32_t numRbs,
                    const NrErrorModel::NrErrorModelHistory& history) const override;

    /**
     * Set the vector of error rates to return, in place of the static error model
     * @param tblerVector the error rates, reused cyclically
     */
    void SetTblerVector(std::vector<double> tblerVector)
    {
        m_tblerVector = tblerVector;
    }

    /**
     * Force SCI-2A decoding failures on selected calls of GetSci2ErrorRate(),
     * numbered from 1, when no error rate vector is set; the static error
     * model is used for the other calls
     * @param calls the numbers of the calls that fail
     */
    void SetSci2FailureCalls(std::set<uint64_t> calls)
    {
        m_sci2FailureCalls = calls;
    }

    /**
     * Force SCI 1 decoding failures on selected calls of GetSci1ErrorRate(),
     * numbered from 1; the static error model is used for the other calls
     * @param calls the numbers of the calls that fail
     */
    void SetSci1FailureCalls(std::set<uint64_t> calls)
    {
        m_sci1FailureCalls = calls;
    }

  private:
    mutable uint64_t m_count{0};               //!< Number of error model calls so far
    mutable std::vector<double> m_tblerVector; //!< Error rates to return, reused cyclically
    mutable uint64_t m_sci2Count{0};           //!< Number of GetSci2ErrorRate() calls so far
    std::set<uint64_t> m_sci2FailureCalls;     //!< GetSci2ErrorRate() calls that fail
    mutable uint64_t m_sci1Count{0};           //!< Number of GetSci1ErrorRate() calls so far
    std::set<uint64_t> m_sci1FailureCalls;     //!< GetSci1ErrorRate() calls that fail
};

NS_OBJECT_ENSURE_REGISTERED(SlHarqTestErrorModel);

SlHarqTestErrorModel::SlHarqTestErrorModel()
{
}

TypeId
SlHarqTestErrorModel::GetTypeId()
{
    static TypeId tid = TypeId("ns3::test::SlHarqTestErrorModel")
                            .SetParent<NrSlStaticErrorModel>()
                            .AddConstructor<SlHarqTestErrorModel>();
    return tid;
}

double
SlHarqTestErrorModel::GetSci1ErrorRate(uint8_t mcs, uint8_t numerology, double sinrDb) const
{
    NS_LOG_FUNCTION(this << mcs << numerology << sinrDb);
    m_sci1Count++;
    if (m_sci1FailureCalls.count(m_sci1Count))
    {
        return 1;
    }
    // NrSlStaticErrorModel::GetSci1ErrorRate() calls the virtual
    // GetSci2ErrorRate(), which would consume the SCI 2A overrides of this class
    return NrSlStaticErrorModel::GetSci2ErrorRate(mcs, numerology, sinrDb);
}

double
SlHarqTestErrorModel::GetSci2ErrorRate(uint8_t mcs, uint8_t numerology, double sinrDb) const
{
    NS_LOG_FUNCTION(this << mcs << numerology << sinrDb);
    if (!m_tblerVector.empty())
    {
        double tbler = m_tblerVector[m_count % m_tblerVector.size()];
        m_count++;
        return tbler;
    }
    m_sci2Count++;
    if (m_sci2FailureCalls.count(m_sci2Count))
    {
        return 1;
    }
    return NrSlStaticErrorModel::GetSci2ErrorRate(mcs, numerology, sinrDb);
}

double
SlHarqTestErrorModel::GetTbler(uint8_t mcs,
                               uint8_t numerology,
                               uint8_t rv,
                               double sinrDb,
                               uint32_t tbSize,
                               uint32_t numRbs,
                               const NrErrorModel::NrErrorModelHistory& history) const
{
    NS_LOG_FUNCTION(this << mcs << numerology << rv << sinrDb << tbSize << history.size());
    if (!m_tblerVector.empty())
    {
        double tbler = m_tblerVector[m_count % m_tblerVector.size()];
        m_count++;
        return tbler;
    }
    else
    {
        return NrSlStaticErrorModel::GetTbler(mcs, numerology, rv, sinrDb, tbSize, numRbs, history);
    }
}

/**
 * @ingroup nr-test
 *
 * @brief Configurable test case for sidelink HARQ operation
 *
 * The test case is configured with the Set*() methods, and the Check*()
 * methods select which counts are checked against expected values at the
 * end of the run.
 */
class TestSidelinkHarq : public TestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    TestSidelinkHarq(const std::string& name)
        : TestCase(name)
    {
    }

    /**
     * Set the cast type
     * @param castType the cast type ("unicast", "groupcast", or "broadcast")
     */
    void SetCastType(std::string castType)
    {
        m_castType = castType;
    }

    /**
     * Set the number of UEs
     * @param numUe the number of UEs
     */
    void SetNumUe(uint32_t numUe)
    {
        m_numUe = numUe;
    }

    /**
     * Set the PSFCH period
     * @param psfchPeriod the PSFCH period (slots)
     */
    void SetPsfchPeriod(uint32_t psfchPeriod)
    {
        m_psfchPeriod = psfchPeriod;
    }

    /**
     * Set whether dynamic (rather than SPS) grants are used
     * @param dynamic true for dynamic grants
     */
    void SetDynamic(bool dynamic)
    {
        m_dynamic = dynamic;
    }

    /**
     * Set whether HARQ is enabled
     * @param harqEnabled true to enable HARQ
     */
    void SetHarqEnabled(bool harqEnabled)
    {
        m_harqEnabled = harqEnabled;
    }

    /**
     * Set the TDD pattern
     * @param tddPattern the TDD pattern
     */
    void SetTddPattern(std::string tddPattern)
    {
        m_tddPattern = tddPattern;
    }

    /**
     * Set the sidelink bitmap
     * @param slBitmap the sidelink bitmap, as a string of 0 and 1
     */
    void SetSlBitmap(const std::string& slBitmap)
    {
        m_slBitmap = slBitmap;
    }

    /**
     * Set the numerology of the sidelink BWP
     * @param numerology the numerology
     */
    void SetNumerology(uint16_t numerology)
    {
        m_numerologyBwpSl = numerology;
    }

    /**
     * Set the sidelink subchannel size
     * @param size the subchannel size (PRBs)
     */
    void SetSlSubchannelSize(uint16_t size)
    {
        m_slSubchannelSize = size;
    }

    /**
     * Set the end of the selection window (T2)
     * @param t2 T2 (slots)
     */
    void SetT2(uint16_t t2)
    {
        m_t2 = t2;
    }

    /**
     * Set the number of packets to send
     * @param numPackets the number of packets
     */
    void SetNumPackets(uint32_t numPackets)
    {
        m_numPackets = numPackets;
    }

    /**
     * Set the distance between UEs
     * @param distance the distance (m)
     */
    void SetDistance(double distance)
    {
        m_interUeDistance = distance;
    }

    // For now, will just install on first receiving UE; can expand to
    // support multiple UEs, or PSFCH channel, in the future
    /**
     * Set the error rates to force on the first receiving UE
     * @param tblerVector the error rates (see SlHarqTestErrorModel)
     */
    void SetTblerVector(std::vector<double> tblerVector)
    {
        m_tblerVector = tblerVector;
    }

    // Set to false on the first receiving UE to evaluate the explicit
    // SCI-2A error model stage (skipped by default), so that a TBLER
    // vector entry at an SCI-2A position can force a decode failure
    /**
     * Set whether the SCI-2A error model is disabled on the first receiving UE
     * @param disable true to disable the SCI-2A error model
     */
    void SetDisableSci2ErrorModel(bool disable)
    {
        m_disableSci2ErrorModel = disable;
    }

    /**
     * Set whether IPv6 (rather than IPv4) is used
     * @param useIpv6 true to use IPv6
     */
    // Force SCI-2A decoding failures on the first receiving UE on selected
    // receptions (numbered from 1), with the explicit SCI-2A error model
    // stage enabled
    void SetSci2FailureCalls(std::set<uint64_t> calls)
    {
        m_sci2FailureCalls = calls;
    }

    // Force SCI 1 decoding failures on the first receiving UE on selected
    // PSCCH receptions (numbered from 1)
    void SetSci1FailureCalls(std::set<uint64_t> calls)
    {
        m_sci1FailureCalls = calls;
    }

    // Drop the first HARQ feedback messages received by the transmitting
    // UE, as if their PSFCH were lost
    void SetNumPsfchToDrop(uint32_t count)
    {
        m_numPsfchToDrop = count;
    }

    // Set the SlMaxNumConsecutiveDtx attribute of the UE MACs
    void SetSlMaxNumConsecutiveDtx(uint32_t max)
    {
        m_slMaxNumConsecutiveDtx = max;
    }

    // Set sl-MaxTxTransNumPSSCH, the number of transmissions of a TB
    void SetSlMaxTxTransNumPssch(uint8_t numTx)
    {
        m_slMaxTxTransNumPssch = numTx;
    }

    // Set sl-MaxNumPerReserve of the resource pool
    void SetSlMaxNumPerReserve(uint16_t maxNumPerReserve)
    {
        m_slMaxNumPerReserve = maxNumPerReserve;
    }

    void SetIpv6(bool useIpv6)
    {
        m_useIpv6 = useIpv6;
    }

    // Allow override of default stop time
    /**
     * Set the simulation stop time
     * @param stopTime the stop time
     */
    void SetSimulationStopTime(Time stopTime)
    {
        m_simulationStopTime = stopTime;
    }

    /**
     * Check the number of application packets received at the end of the run
     * @param expected the expected count
     */
    void CheckAppRxCount(uint32_t expected);
    /**
     * Check the number of HARQ ACKs at the end of the run
     * @param expected the expected count
     */
    void CheckHarqAckCount(uint32_t expected);
    /**
     * Check the number of HARQ NACKs at the end of the run
     * @param expected the expected count
     */
    void CheckHarqNackCount(uint32_t expected);
    /**
     * Check the number of HARQ process allocations at the end of the run
     * @param expected the expected count
     */
    void CheckHarqAllocateCount(uint32_t expected);
    /**
     * Check the number of HARQ process deallocations at the end of the run
     * @param expected the expected count
     */
    void CheckHarqDeallocateCount(uint32_t expected);
    /**
     * Check the number of HARQ packet burst requests at the end of the run
     * @param expected the expected count
     */
    void CheckHarqPacketBurstCount(uint32_t expected);
    /**
     * Check the number of HARQ timeouts at the end of the run
     * @param expected the expected count
     */
    void CheckHarqTimeoutCount(uint32_t expected);
    /**
     * Check the number of HARQ-based sidelink RLF indications at the end of the run
     * @param expected the expected count
     */
    void CheckHarqRlfCount(uint32_t expected);
    /**
     * Check the number of received sidelink data frames at the end of the run
     * @param expected the expected count
     */
    void CheckRxSlDataFrameCount(uint32_t expected);
    /**
     * Check the number of PSCCH decode failures at the end of the run
     * @param expected the expected count
     */
    void CheckPscchDecodeFailure(uint32_t expected);
    /**
     * Check the number of SCI-2A decode failures at the end of the run
     * @param expected the expected count
     */
    void CheckSci2aDecodeFailure(uint32_t expected);
    /**
     * Check the number of TB decode failures at the end of the run
     * @param expected the expected count
     */
    void CheckTbDecodeFailure(uint32_t expected);
    /**
     * Check the number of slots with PSSCH reception events at the end of the run
     * @param expected the expected count
     */
    void CheckPsschRxSlotCount(uint32_t expected);
    /**
     * Check the maximum number of PSSCH reception events in one slot at the end of the run
     * @param expected the expected maximum
     */
    void CheckPsschRxPerSlotMax(uint32_t expected);

    /**
     * @brief Method to listen the packet sink application trace Rx.
     * @param context The trace context
     * @param packet The packet
     * @param from The address of the transmitting node
     * @param to The address of the receiving node
     * @param header The SeqTsSize header
     */
    void ReceivePacket(std::string context,
                       Ptr<const Packet> packet,
                       const Address& from,
                       const Address& to,
                       const SeqTsSizeHeader& header);

  protected:
    /**
     * @brief Configure a single application on UE 0
     * @param remoteAddress Remote address to send to
     * @param localAddress Local address to bind to
     * @param groupAddress6 IPv6 multicast group address
     * @param ueContainer UE node container
     * @param finalSlBearersActivationTime start time for applications
     * @param simulationStopTime simulation stop time
     */
    virtual void ConfigureApplications(Address remoteAddress,
                                       Address localAddress,
                                       Ipv6Address groupAddress6,
                                       const NodeContainer& ueContainer,
                                       Time finalSlBearersActivationTime,
                                       Time simulationStopTime);
    /**
     * @brief Assign IP addresses and activate the sidelink bearers
     * @param nrHelper the NR sidelink helper
     * @param ueContainer UE node container
     * @param ueNetDevices UE net devices
     * @param groupAddress4 IPv4 multicast group address
     * @param groupAddress6 IPv6 multicast group address
     * @param port the application port
     * @param dstL2Id the destination L2 ID
     * @param localAddress set to the local address for the sink applications
     * @param remoteAddress set to the remote address for the client application
     * @param finalSlBearersActivationTime bearer activation time
     */
    virtual void ConfigureQosRules(Ptr<NrSlHelper> nrHelper,
                                   const NodeContainer& ueContainer,
                                   const NetDeviceContainer& ueNetDevices,
                                   Ipv4Address groupAddress4,
                                   Ipv6Address groupAddress6,
                                   uint16_t port,
                                   uint32_t dstL2Id,
                                   Address& localAddress,
                                   Address& remoteAddress,
                                   Time finalSlBearersActivationTime);

    /**
     * @brief Method to listen the NrSpectrumPhy::RxDataTrace
     * @param context The trace context
     * @param sfnsf The SfnSf
     * @param rxPsd Received PSD values
     * @param duration Duration of the reception
     * @param bwpId Bandwidth Part ID
     * @param cellId Cell ID
     */
    void ReceiveSlDataFrame(std::string context,
                            const SfnSf& sfnsf,
                            Ptr<const SpectrumValue> rxPsd,
                            const Time& duration,
                            uint16_t bwpId,
                            uint16_t cellId);

    /**
     * @brief Method to listen the HARQ feedback trace
     * @param context The trace context
     * @param harqInfo The HARQ feedback information
     */
    void ReceiveHarqFeedback(std::string context, const SlHarqInfo& harqInfo);

    /**
     * @brief Method to listen the HARQ allocate trace
     * @param context The trace context
     * @param harqId HARQ process ID
     * @param dstL2Id Destination L2 ID
     * @param multiplePdu Whether allocation is for multiple PDUs
     * @param timeout Timeout
     * @param available Number of remaining available HARQ process IDs
     */
    void HarqAllocate(std::string context,
                      uint8_t harqId,
                      uint32_t dstL2Id,
                      bool multiplePdu,
                      Time timeout,
                      std::size_t available);

    /**
     * @brief Method to listen the HARQ deallocate trace
     * @param context The trace context
     * @param harqId HARQ process ID
     * @param available Number of remaining available HARQ process IDs
     */
    void HarqDeallocate(std::string context, uint8_t harqId, std::size_t available);

    /**
     * @brief Method to listen for requests for packet bursts (retransmissions)
     * @param context The trace context
     * @param dstL2Id Destination L2 ID
     * @param harqId HARQ process ID
     */
    void HarqPacketBurst(std::string context, uint32_t dstL2Id, uint8_t harqId);

    /**
     * @brief Method to listen the HARQ timeout trace
     * @param context The trace context
     * @param harqId HARQ process ID
     */
    void HarqTimeout(std::string context, uint8_t harqId);

    /**
     * @brief Method to listen the HARQ-based sidelink RLF trace
     * @param context The trace context
     * @param dstL2Id The destination L2 ID
     */
    void HarqRlf(std::string context, uint32_t dstL2Id);

    /**
     * @brief Method to listen for PSCCH decode failures
     * @param context The trace context
     * @param oldValue Old value of the count
     * @param newValue New value of the count
     */
    void TraceSlPscchDecodeFailure(std::string context, uint64_t oldValue, uint64_t newValue);

    /**
     * @brief Method to listen for SCI-2a decode failures
     * @param context The trace context
     * @param oldValue Old value of the count
     * @param newValue New value of the count
     */
    void TraceSlSci2aDecodeFailure(std::string context, uint64_t oldValue, uint64_t newValue);

    /**
     * @brief Method to listen for TB decode failures
     * @param context The trace context
     * @param oldValue Old value of the count
     * @param newValue New value of the count
     */
    void TraceSlTbDecodeFailure(std::string context, uint64_t oldValue, uint64_t newValue);

    /**
     * @brief Method to listen for PSSCH reception events on receiving UEs
     * @param context The trace context
     * @param params The PSSCH reception trace parameters
     */
    void TraceRxPsschUe(std::string context, SlRxDataPacketTraceParams params);
    /**
     * @brief Method to listen for the Tx PSD of each transmission of a UE, which
     * checks that the PSCCH has the PSD of its PSSCH (TS 38.213 16.2.2)
     *
     * The first transmission of a UE in a slot is its PSCCH and the second is its
     * PSSCH; a PSFCH, if any, comes last.
     *
     * @param context The trace context
     * @param sfn The slot of the transmission
     * @param psd The Tx PSD
     * @param duration The duration of the transmission
     * @param rnti The RNTI
     * @param imsi The IMSI
     * @param bwpId The BWP ID
     * @param cellId The cell ID
     */
    void TraceTxPsd(std::string context,
                    const SfnSf& sfn,
                    Ptr<const SpectrumValue> psd,
                    const Time& duration,
                    uint16_t rnti,
                    uint64_t imsi,
                    uint16_t bwpId,
                    uint16_t cellId);

    // Utility
    /**
     * Find the width of the smallest square grid that holds the UEs
     * @param numUe the number of UEs
     * @return the grid width
     */
    uint32_t FindGridWidth(uint32_t numUe) const;

    // Virtual members
    void DoRun() override;

    // Constructor arguments, initialized by member initializers
    uint32_t m_numUe{3};                 //!< Number of UEs
    std::string m_castType{"groupcast"}; //!< Cast type
    bool m_harqEnabled{true};            //!< Whether HARQ is enabled
    uint8_t m_slMaxTxTransNumPssch{5};   //!< sl-MaxTxTransNumPSSCH
    uint16_t m_slMaxNumPerReserve{3};    //!< sl-MaxNumPerReserve of the resource pool
    uint16_t m_numerologyBwpSl{2};       //!< Numerology of the sidelink BWP
    uint16_t m_slSubchannelSize{50};     //!< Sidelink subchannel size (PRBs)
    uint16_t m_t1{2};                    //!< Start of the selection window (T1, slots)
    uint16_t m_t2{33}; //!< End of the selection window (T2, slots); default of NrSlUeMac::T2
    uint32_t m_numPackets{10};                                 //!< Number of packets to send
    uint32_t m_udpPacketSize{200};                             //!< UDP packet size (bytes)
    DataRate m_dataRate{DataRate("16Kbps")};                   //!< Application data rate
    std::string m_tddPattern{"DL|DL|DL|F|UL|UL|UL|UL|UL|UL|"}; //!< TDD pattern
    std::string m_slBitmap{"111111000111"};                    //!< Sidelink bitmap
    uint16_t m_psfchPeriod{4};                                 //!< PSFCH period (slots)
    bool m_dynamic{false};             //!< Whether dynamic (rather than SPS) grants are used
    bool m_useIpv6{true};              //!< Whether IPv6 (rather than IPv4) is used
    Time m_simulationStopTime;         //!< Simulation stop time
    double m_interUeDistance{20};      //!< Distance between UEs (m)
    std::vector<double> m_tblerVector; //!< Error rates to force (manual override of error model)
    bool m_disableSci2ErrorModel{
        true}; //!< Whether the SCI-2A error model is disabled (NrSlSpectrumPhy default)
    uint32_t m_numPsfchToDrop{0};          //!< Number of first PSFCH the transmitting UE drops
    uint32_t m_slMaxNumConsecutiveDtx{0};  //!< SlMaxNumConsecutiveDtx attribute value
    std::set<uint64_t> m_sci2FailureCalls; //!< SCI-2A receptions forced to fail (from 1)
    std::set<uint64_t> m_sci1FailureCalls; //!< SCI 1 receptions forced to fail (from 1)

    // Checks
    bool m_checkAppRxCount{false};                 //!< Check the application packets received
    bool m_checkHarqRxCount{false};                //!< Check the HARQ ACKs
    bool m_checkHarqNackCount{false};              //!< Check the HARQ NACKs
    bool m_checkHarqAllocateCount{false};          //!< Check the HARQ process allocations
    bool m_checkHarqDeallocateCount{false};        //!< Check the HARQ process deallocations
    bool m_checkHarqPacketBurstCount{false};       //!< Check the HARQ packet burst requests
    bool m_checkHarqTimeoutCount{false};           //!< Check the HARQ timeouts
    bool m_checkRxSlDataFrameCount{false};         //!< Check the received sidelink data frames
    bool m_checkPscchDecodeFailure{false};         //!< Check the PSCCH decode failures
    bool m_checkSci2aDecodeFailure{false};         //!< Check the SCI-2A decode failures
    bool m_checkTbDecodeFailure{false};            //!< Check the TB decode failures
    uint32_t m_appRxCount{0};                      //!< Application packets received
    uint32_t m_expectedAppRxCount{0};              //!< Expected application packets received
    uint32_t m_harqAckCount{0};                    //!< HARQ ACKs received
    uint32_t m_expectedHarqAckCount{0};            //!< Expected HARQ ACKs
    uint32_t m_harqNackCount{0};                   //!< HARQ NACKs received
    uint32_t m_expectedHarqNackCount{0};           //!< Expected HARQ NACKs
    uint32_t m_harqAllocateCount{0};               //!< HARQ process allocations
    uint32_t m_expectedHarqAllocateCount{0};       //!< Expected HARQ process allocations
    uint32_t m_harqDeallocateCount{0};             //!< HARQ process deallocations
    uint32_t m_expectedHarqDeallocateCount{0};     //!< Expected HARQ process deallocations
    uint32_t m_harqPacketBurstCount{0};            //!< HARQ packet burst requests
    uint32_t m_expectedHarqPacketBurstCount{0};    //!< Expected HARQ packet burst requests
    uint32_t m_harqTimeoutCount{0};                //!< HARQ timeouts
    uint32_t m_expectedHarqTimeoutCount{0};        //!< Expected HARQ timeouts
    bool m_checkHarqRlfCount{false};               //!< Check the HARQ-based RLF indications
    uint32_t m_harqRlfCount{0};                    //!< HARQ-based RLF indications
    uint32_t m_expectedHarqRlfCount{0};            //!< Expected HARQ-based RLF indications
    uint32_t m_rxSlDataFrameCount{0};              //!< Received sidelink data frames
    uint32_t m_expectedRxSlDataFrameCount{0};      //!< Expected received sidelink data frames
    uint32_t m_pscchDecodeFailureCount{0};         //!< PSCCH decode failures
    uint32_t m_expectedPscchDecodeFailureCount{0}; //!< Expected PSCCH decode failures
    uint32_t m_sci2aDecodeFailureCount{0};         //!< SCI-2A decode failures
    uint32_t m_expectedSci2aDecodeFailureCount{0}; //!< Expected SCI-2A decode failures
    uint32_t m_tbDecodeFailureCount{0};            //!< TB decode failures
    uint32_t m_expectedTbDecodeFailureCount{0};    //!< Expected TB decode failures
    bool m_checkPsschRxSlotCount{false};           //!< Check the slots with PSSCH reception events
    uint32_t m_expectedPsschRxSlotCount{0};        //!< Expected slots with PSSCH reception events
    bool m_checkPsschRxPerSlotMax{false}; //!< Check the maximum PSSCH reception events in one slot
    uint32_t m_expectedPsschRxPerSlotMax{
        0}; //!< Expected maximum PSSCH reception events in one slot
    std::map<uint64_t, uint32_t> m_psschRxEventsPerSlot; //!< PSSCH reception events per slot
    uint32_t m_numPsfchDropped{0};                       //!< Number of PSFCH dropped
    /// Per node, the slot of its last Tx PSD reports and the per-RB values of each report
    std::map<std::string, std::pair<uint64_t, std::vector<std::vector<double>>>> m_txPsds;
    uint32_t m_pscchPsdChecks{0}; //!< PSCCH and PSSCH pairs whose PSDs were compared
};

void
TestSidelinkHarq::ConfigureApplications(Address remoteAddress,
                                        Address localAddress,
                                        Ipv6Address groupAddress6,
                                        const NodeContainer& ueContainer,
                                        Time finalSlBearersActivationTime,
                                        Time simulationStopTime)
{
    NS_LOG_FUNCTION(this);
    // Set Application in the UEs
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(m_numPackets * m_udpPacketSize));
    sidelinkClient.SetConstantRate(m_dataRate, m_udpPacketSize);

    ApplicationContainer clientApps = sidelinkClient.Install(ueContainer.Get(0));
    // onoff application will send the first packet at :
    clientApps.Start(finalSlBearersActivationTime);
    clientApps.Stop(simulationStopTime);

    // Output app start, stop and duration

    PacketSinkHelper sidelinkSink("ns3::UdpSocketFactory", localAddress);
    sidelinkSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    NodeContainer sinks;
    for (uint32_t u = 1; u < ueContainer.GetN(); ++u)
    {
        sinks.Add(ueContainer.Get(u));
    }
    ApplicationContainer serverApps = sidelinkSink.Install(sinks);
    serverApps.Start(Seconds(1.0));

    if (m_useIpv6)
    {
        for (uint32_t ac = 0; ac < clientApps.GetN(); ac++)
        {
            clientApps.Get(ac)->GetNode()->GetObject<Ipv6L3Protocol>()->AddMulticastAddress(
                groupAddress6);
        }

        // Set Rx traces
        for (uint32_t ac = 0; ac < serverApps.GetN(); ac++)
        {
            serverApps.Get(ac)->GetNode()->GetObject<Ipv6L3Protocol>()->AddMulticastAddress(
                groupAddress6);
        }
    }

    for (uint32_t i = 0; i < serverApps.GetN(); i++)
    {
        Ptr<PacketSink> sink = DynamicCast<PacketSink>(serverApps.Get(i));
        sink->TraceConnect("RxWithSeqTsSize",
                           std::to_string(serverApps.Get(i)->GetNode()->GetId()),
                           MakeCallback(&TestSidelinkHarq::ReceivePacket, this));
    }
}

void
TestSidelinkHarq::ConfigureQosRules(Ptr<NrSlHelper> nrHelper,
                                    const NodeContainer& ueContainer,
                                    const NetDeviceContainer& ueNetDevices,
                                    Ipv4Address groupAddress4,
                                    Ipv6Address groupAddress6,
                                    uint16_t port,
                                    uint32_t dstL2Id,
                                    Address& localAddress,
                                    Address& remoteAddress,
                                    Time finalSlBearersActivationTime)
{
    NS_LOG_FUNCTION(this);
    Ptr<NrSlQosRule> rule;
    SidelinkInfo slInfo;
    slInfo.m_castType = ConvertToEnum(m_castType);
    slInfo.m_dstL2Id = dstL2Id;
    slInfo.m_rri = MilliSeconds(100);
    slInfo.m_harqEnabled = m_harqEnabled;
    slInfo.m_dynamic = m_dynamic;
    slInfo.m_pdb = Seconds(0); // NrSlUeMac::T2 will be used
    if (!m_useIpv6)
    {
        Ipv4AddressHelper addrHelper;
        addrHelper.SetBase("7.0.0.0", "255.0.0.0");
        auto ueIpIface = addrHelper.Assign(ueNetDevices);
        localAddress = InetSocketAddress(Ipv4Address::GetAny(), port);
        if (m_castType == "groupcast" || m_castType == "broadcast")
        {
            Ipv4StaticRoutingHelper ipv4RoutingHelper;
            Ipv4InterfaceContainer::Iterator i;
            for (i = ueIpIface.Begin(); i != ueIpIface.End(); ++i)
            {
                const auto [ipv4, index] = *i;
                auto ueStaticRouting = ipv4RoutingHelper.GetStaticRouting(ipv4);
                ueStaticRouting->SetDefaultMulticastRoute(index);
            }
            slInfo.m_dstL2Id = 224;
            remoteAddress = InetSocketAddress(groupAddress4, port);
            // The first node is a transmitter; others are receivers
            NetDeviceContainer transmitDevices;
            transmitDevices.Add(ueNetDevices.Get(0));
            rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, groupAddress4, slInfo);
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, transmitDevices, rule);
            NetDeviceContainer receiveDevices;
            for (uint32_t u = 1; u < ueContainer.GetN(); ++u)
            {
                receiveDevices.Add(ueNetDevices.Get(u));
            }
            rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, groupAddress4, slInfo);
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, receiveDevices, rule);
        }
        else
        {
            slInfo.m_dstL2Id = 2; // RNTI of node 1
            remoteAddress = InetSocketAddress(ueIpIface.GetAddress(1, 0), port);
            rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                       ueIpIface.GetAddress(1, 0),
                                       slInfo);
            // Activate on only two NetDevices-- client and server
            NetDeviceContainer transmit;
            transmit.Add(ueNetDevices.Get(0));
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, transmit, rule);
            rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE,
                                       ueIpIface.GetAddress(1, 0),
                                       slInfo);
            NetDeviceContainer receive;
            receive.Add(ueNetDevices.Get(1));
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, receive, rule);
        }
    }
    else
    {
        Ipv6AddressHelper addrHelper;
        // we use a /64 IPv6 net all UEs
        addrHelper.SetBase("7777:f00d::", Ipv6Prefix(64));
        auto ueIpIface = addrHelper.Assign(ueNetDevices);
        localAddress = Inet6SocketAddress(Ipv6Address::GetAny(), port);
        if (m_castType == "groupcast" || m_castType == "broadcast")
        {
            Ipv6StaticRoutingHelper ipv6RoutingHelper;
            Ipv6InterfaceContainer::Iterator i;
            for (i = ueIpIface.Begin(); i != ueIpIface.End(); ++i)
            {
                const auto [ipv6, index] = *i;
                auto ueStaticRouting = ipv6RoutingHelper.GetStaticRouting(ipv6);
                ueStaticRouting->SetDefaultMulticastRoute(index);
            }
            slInfo.m_dstL2Id = 224;
            remoteAddress = Inet6SocketAddress(groupAddress6, port);
            // The first node is a transmitter; others are receivers
            NetDeviceContainer transmitDevices;
            transmitDevices.Add(ueNetDevices.Get(0));
            rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, groupAddress6, slInfo);
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, transmitDevices, rule);
            NetDeviceContainer receiveDevices;
            for (uint32_t u = 1; u < ueContainer.GetN(); ++u)
            {
                receiveDevices.Add(ueNetDevices.Get(u));
            }
            rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, groupAddress6, slInfo);
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, receiveDevices, rule);
        }
        else
        {
            slInfo.m_dstL2Id = 2; // RNTI of node 1
            remoteAddress = Inet6SocketAddress(ueIpIface.GetAddress(1, 0), port);
            rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                       ueIpIface.GetAddress(1, 0),
                                       slInfo);
            // Activate on only two NetDevices-- client and server
            NetDeviceContainer transmit;
            transmit.Add(ueNetDevices.Get(0));
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, transmit, rule);
            rule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE,
                                       ueIpIface.GetAddress(1, 0),
                                       slInfo);
            NetDeviceContainer receive;
            receive.Add(ueNetDevices.Get(1));
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, receive, rule);
        }
    }
}

// Utility function to find the proper grid width for a given number of UEs
uint32_t
TestSidelinkHarq::FindGridWidth(uint32_t numUe) const
{
    auto temp = static_cast<uint32_t>(floor(sqrt(numUe)) * floor(sqrt(numUe)));
    if (temp == numUe)
    {
        // perfect square
        return static_cast<uint32_t>(floor(sqrt(numUe)));
    }
    else
    {
        return static_cast<uint32_t>(floor(sqrt(numUe))) + 1;
    }
}

void
TestSidelinkHarq::CheckAppRxCount(uint32_t expected)
{
    m_checkAppRxCount = true;
    m_expectedAppRxCount = expected;
}

void
TestSidelinkHarq::CheckHarqAckCount(uint32_t expected)
{
    m_checkHarqRxCount = true;
    m_expectedHarqAckCount = expected;
}

void
TestSidelinkHarq::CheckHarqNackCount(uint32_t expected)
{
    m_checkHarqNackCount = true;
    m_expectedHarqNackCount = expected;
}

void
TestSidelinkHarq::CheckHarqAllocateCount(uint32_t expected)
{
    m_checkHarqAllocateCount = true;
    m_expectedHarqAllocateCount = expected;
}

void
TestSidelinkHarq::CheckHarqDeallocateCount(uint32_t expected)
{
    m_checkHarqDeallocateCount = true;
    m_expectedHarqDeallocateCount = expected;
}

void
TestSidelinkHarq::CheckHarqPacketBurstCount(uint32_t expected)
{
    m_checkHarqPacketBurstCount = true;
    m_expectedHarqPacketBurstCount = expected;
}

void
TestSidelinkHarq::CheckHarqTimeoutCount(uint32_t expected)
{
    m_checkHarqTimeoutCount = true;
    m_expectedHarqTimeoutCount = expected;
}

void
TestSidelinkHarq::CheckHarqRlfCount(uint32_t expected)
{
    m_checkHarqRlfCount = true;
    m_expectedHarqRlfCount = expected;
}

void
TestSidelinkHarq::CheckRxSlDataFrameCount(uint32_t expected)
{
    m_checkRxSlDataFrameCount = true;
    m_expectedRxSlDataFrameCount = expected;
}

void
TestSidelinkHarq::CheckPscchDecodeFailure(uint32_t expected)
{
    m_checkPscchDecodeFailure = true;
    m_expectedPscchDecodeFailureCount = expected;
}

void
TestSidelinkHarq::CheckSci2aDecodeFailure(uint32_t expected)
{
    m_checkSci2aDecodeFailure = true;
    m_expectedSci2aDecodeFailureCount = expected;
}

void
TestSidelinkHarq::CheckTbDecodeFailure(uint32_t expected)
{
    m_checkTbDecodeFailure = true;
    m_expectedTbDecodeFailureCount = expected;
}

void
TestSidelinkHarq::CheckPsschRxSlotCount(uint32_t expected)
{
    m_checkPsschRxSlotCount = true;
    m_expectedPsschRxSlotCount = expected;
}

void
TestSidelinkHarq::CheckPsschRxPerSlotMax(uint32_t expected)
{
    m_checkPsschRxPerSlotMax = true;
    m_expectedPsschRxPerSlotMax = expected;
}

void
TestSidelinkHarq::ReceivePacket(std::string context,
                                Ptr<const Packet> packet,
                                const Address& from,
                                const Address& to,
                                const SeqTsSizeHeader& header)
{
    NS_LOG_DEBUG("Receive packet for " << context);
    m_appRxCount++;
}

void
TestSidelinkHarq::ReceiveHarqFeedback(std::string context, const SlHarqInfo& harqInfo)
{
    NS_LOG_DEBUG("Receive HARQ feedback for " << context);
    if (harqInfo.IsReceivedOk())
    {
        NS_LOG_DEBUG("Receive HARQ ACK feedback for " << context);
        m_harqAckCount++;
    }
    else
    {
        NS_LOG_DEBUG("Receive HARQ NACK feedback for " << context);
        m_harqNackCount++;
    }
}

void
TestSidelinkHarq::HarqAllocate(std::string context,
                               uint8_t harqId,
                               uint32_t dstL2Id,
                               bool multiplePdu,
                               Time timeout,
                               std::size_t available)
{
    NS_LOG_DEBUG("HARQ allocation for " << context << " ID " << +harqId);
    m_harqAllocateCount++;
}

void
TestSidelinkHarq::HarqDeallocate(std::string context, uint8_t harqId, std::size_t available)
{
    NS_LOG_DEBUG("HARQ deallocation for " << context << " ID " << +harqId);
    m_harqDeallocateCount++;
}

void
TestSidelinkHarq::HarqPacketBurst(std::string context, uint32_t dstL2Id, uint8_t harqId)
{
    NS_LOG_DEBUG("HARQ packet burst for " << context << " dstL2Id " << dstL2Id << " ID "
                                          << +harqId);
    m_harqPacketBurstCount++;
}

void
TestSidelinkHarq::HarqTimeout(std::string context, uint8_t harqId)
{
    NS_LOG_DEBUG("HARQ timeout for " << context << " ID " << +harqId);
    m_harqTimeoutCount++;
}

void
TestSidelinkHarq::HarqRlf(std::string context, uint32_t dstL2Id)
{
    NS_LOG_DEBUG("HARQ-based RLF for " << context << " dstL2Id " << dstL2Id);
    m_harqRlfCount++;
}

void
TestSidelinkHarq::ReceiveSlDataFrame(std::string context,
                                     const SfnSf& sfnsf,
                                     Ptr<const SpectrumValue> rxPsd,
                                     const Time& duration,
                                     uint16_t bwpId,
                                     uint16_t cellId)
{
    NS_LOG_DEBUG("Receive SL data frame for " << context);
    m_rxSlDataFrameCount++;
}

void
TestSidelinkHarq::TraceSlPscchDecodeFailure(std::string context,
                                            uint64_t oldValue,
                                            uint64_t newValue)
{
    NS_LOG_DEBUG("SL PSCCH decode failure for " << context << " value " << newValue);
    m_pscchDecodeFailureCount++;
}

void
TestSidelinkHarq::TraceSlSci2aDecodeFailure(std::string context,
                                            uint64_t oldValue,
                                            uint64_t newValue)
{
    NS_LOG_DEBUG("SL SCI-2A decode failure for " << context << " value " << newValue);
    m_sci2aDecodeFailureCount++;
}

void
TestSidelinkHarq::TraceSlTbDecodeFailure(std::string context, uint64_t oldValue, uint64_t newValue)
{
    NS_LOG_DEBUG("SL transport block decode failure for " << context << " value " << newValue);
    m_tbDecodeFailureCount++;
}

void
TestSidelinkHarq::TraceRxPsschUe(std::string context, SlRxDataPacketTraceParams params)
{
    uint64_t slotKey = static_cast<uint64_t>(params.m_frameNum) * 1000 +
                       static_cast<uint64_t>(params.m_subframeNum) * 100 +
                       static_cast<uint64_t>(params.m_slotNum);
    NS_LOG_DEBUG("PSSCH reception event for " << context << " slot key " << slotKey << " corrupt "
                                              << params.m_corrupt);
    m_psschRxEventsPerSlot[slotKey]++;
}

void
TestSidelinkHarq::TraceTxPsd(std::string context,
                             const SfnSf& sfn,
                             Ptr<const SpectrumValue> psd,
                             const Time& duration,
                             uint16_t rnti,
                             uint64_t imsi,
                             uint16_t bwpId,
                             uint16_t cellId)
{
    auto& [slot, reports] = m_txPsds[context];
    if (reports.empty() || slot != sfn.Normalize())
    {
        reports.clear();
        slot = sfn.Normalize();
    }
    reports.emplace_back(psd->ConstValuesBegin(), psd->ConstValuesEnd());
    if (reports.size() != 2)
    {
        return;
    }

    const std::vector<double>& pscch = reports.at(0);
    const std::vector<double>& pssch = reports.at(1);
    std::vector<size_t> pscchRbs;
    std::vector<size_t> psschRbs;
    for (size_t i = 0; i < pscch.size(); i++)
    {
        if (pscch.at(i) > 0)
        {
            pscchRbs.push_back(i);
        }
        if (pssch.at(i) > 0)
        {
            psschRbs.push_back(i);
        }
    }
    NS_TEST_ASSERT_MSG_EQ(pscchRbs.empty(), false, "The PSCCH has no power");
    NS_TEST_ASSERT_MSG_EQ(psschRbs.empty(), false, "The PSSCH has no power");
    NS_TEST_ASSERT_MSG_EQ(pscchRbs.front(),
                          psschRbs.front(),
                          "The PSCCH and the PSSCH must start at the same RB");
    NS_TEST_ASSERT_MSG_LT_OR_EQ(pscchRbs.size(),
                                psschRbs.size(),
                                "The PSCCH cannot have more RBs than the PSSCH");
    for (size_t rb : pscchRbs)
    {
        NS_TEST_ASSERT_MSG_EQ_TOL(pscch.at(rb),
                                  pssch.at(rb),
                                  pssch.at(rb) * 1e-9,
                                  "The PSCCH must have the PSD of its PSSCH, RB " << rb);
    }
    m_pscchPsdChecks++;
}

void
TestSidelinkHarq::DoRun()
{
    NS_LOG_FUNCTION(this);
    Time slBearersActivationTime = Seconds(0.9);
    double centralFrequencyBandSl = 5.89e9; // band n47  TDD //Here band is analogous to channel
    double bandwidthBandSl = 40e6;          // Hz
    double txPower = 23;                    // dBm

    // Simulation times
    Time finalSlBearersActivationTime = slBearersActivationTime + Seconds(0.01);
    Time simTime = Seconds(m_numPackets * m_udpPacketSize * 8.0 / m_dataRate.GetBitRate());
    Time simulationStopTime;
    if (m_simulationStopTime.IsZero())
    {
        // Default stop time adds 100 ms after the last packet has been sent by
        // the application.  If there are no failures, this should be sufficient
        // to catch all HARQ events.  If there are timeouts, the stop time
        simulationStopTime = simTime + finalSlBearersActivationTime + MilliSeconds(100);
    }
    else
    {
        simulationStopTime = m_simulationStopTime;
    }

    NodeContainer ueContainer(m_numUe);

    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    Ptr<GridPositionAllocator> positionAllocUe = CreateObject<GridPositionAllocator>();
    positionAllocUe->SetAttribute("GridWidth", UintegerValue(FindGridWidth(m_numUe)));
    positionAllocUe->SetAttribute("DeltaX", DoubleValue(m_interUeDistance));
    positionAllocUe->SetAttribute("DeltaY", DoubleValue(m_interUeDistance));
    positionAllocUe->SetAttribute("Z", DoubleValue(1.6));
    mobility.SetPositionAllocator(positionAllocUe);
    mobility.Install(ueContainer);

    // NR configuration
    auto nrHelper = CreateObject<NrSlHelper>();

    // Basic channel with V2V urban propagation loss model from TR 37.885
    auto channel = CreateObject<SingleModelSpectrumChannel>();
    auto lossModel = CreateObject<ThreeGppV2vUrbanPropagationLossModel>();
    lossModel->SetAttribute("ShadowingEnabled", BooleanValue(false));
    auto channelCondition = CreateObject<AlwaysLosChannelConditionModel>();
    lossModel->SetChannelConditionModel(channelCondition);
    lossModel->SetFrequency(centralFrequencyBandSl);
    channel->AddPropagationLossModel(lossModel);

    // The sidelink fast fading error model is installed in the NrSlSpectrumPhy
    // and needs to be configured separately from the above loss model.
    // The default is a static channel, but the NrSlEpaErrorModel may also be
    // configured for a fading channel
    nrHelper->SetSlErrorModelTypeId(SlHarqTestErrorModel::GetTypeId());

    nrHelper->SetPc5PhyAttribute("TxPower", DoubleValue(txPower));

    // NR Sidelink attribute of UE MAC, which are would be common for all the UEs
    nrHelper->SetPc5MacAttribute("EnableSensing", BooleanValue(false));
    nrHelper->SetPc5MacAttribute("T1", UintegerValue(m_t1));
    nrHelper->SetPc5MacAttribute("T2", UintegerValue(m_t2));
    nrHelper->SetPc5MacAttribute("ActivePoolId", UintegerValue(0));
    nrHelper->SetPc5MacAttribute("SlMaxNumConsecutiveDtx", UintegerValue(m_slMaxNumConsecutiveDtx));

    uint8_t bwpIdForGbrMcptt = 0;

    nrHelper->SetUeBwpManagerTypeId(TypeId::LookupByName("ns3::NrSlBwpManagerUe"));

    nrHelper->SetSlSchedulerTypeId(NrSlUeMacSchedulerDefault::GetTypeId());
    nrHelper->SetSlSchedulerAttribute("DefaultMcs", UintegerValue(14));

    auto slPreconfig = CreateObject<NrSlPreconfigurationFactory>();
    slPreconfig->SetAttribute("Numerology", UintegerValue(m_numerologyBwpSl));
    slPreconfig->SetAttribute("TddPattern", StringValue(m_tddPattern));
    slPreconfig->SetAttribute("TimeResource", StringValue(m_slBitmap));
    slPreconfig->SetAttribute("SubchannelSize", UintegerValue(m_slSubchannelSize));
    slPreconfig->SetAttribute("MaxNumPerReserve", UintegerValue(m_slMaxNumPerReserve));
    slPreconfig->SetAttribute("PsfchPeriod", UintegerValue(m_psfchPeriod));
    slPreconfig->SetAttribute("MaxTxTransNumPssch", UintegerValue(m_slMaxTxTransNumPssch));

    NetDeviceContainer ueNetDevices = nrHelper->InstallPc5UeDevice(ueContainer,
                                                                   channel,
                                                                   centralFrequencyBandSl,
                                                                   bandwidthBandSl,
                                                                   slPreconfig);

    if (!m_tblerVector.empty() || !m_sci2FailureCalls.empty() || !m_sci1FailureCalls.empty())
    {
        // Install the error model override on the first UE receiver
        Ptr<NrUeNetDevice> dev = ueNetDevices.Get(1)->GetObject<NrUeNetDevice>();
        Ptr<NrSlSpectrumPhy> sPhy = dev->GetPhy(0)->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
        NS_ABORT_MSG_UNLESS(sPhy, "No NrSpectrumPhy pointer");
        Ptr<SlHarqTestErrorModel> slHarqTestErrorModel = CreateObject<SlHarqTestErrorModel>();
        slHarqTestErrorModel->SetSci1FailureCalls(m_sci1FailureCalls);
        sPhy->SetSlErrorModel(slHarqTestErrorModel);
        if (!m_tblerVector.empty())
        {
            slHarqTestErrorModel->SetTblerVector(m_tblerVector);
            sPhy->SetAttribute("DisableSci2ErrorModel", BooleanValue(m_disableSci2ErrorModel));
        }
        else if (!m_sci2FailureCalls.empty())
        {
            slHarqTestErrorModel->SetSci2FailureCalls(m_sci2FailureCalls);
            sPhy->SetAttribute("DisableSci2ErrorModel", BooleanValue(false));
        }
    }

    /*
     * Fix the random streams
     */
    int64_t streamBase = 1000;
    int64_t streamsUsed;
    streamsUsed = nrHelper->AssignStreams(ueNetDevices, streamBase);
    NS_LOG_DEBUG("Used " << streamsUsed << " random variable streams in NrHelper");

    /*
     * Configure the IP stack, and activate NR sidelink bearer (s)
     *
     * This example supports IPV4 and IPV6
     */

    InternetStackHelper internet;
    internet.Install(ueContainer);
    streamBase = 2000; // Pick a sufficiently large number to avoid overlap with previous
    streamsUsed = internet.AssignStreams(ueContainer, streamBase);
    NS_LOG_DEBUG("Used " << streamsUsed << " random variable streams in InternetStackHelper");
    uint32_t dstL2Id = 0;
    Ipv4Address groupAddress4("225.0.0.0"); // use multicast address as destination
    Ipv6Address groupAddress6("ff0e::1");   // use multicast address as destination
    Address remoteAddress;
    Address localAddress;
    uint16_t port = 8000;

    ConfigureQosRules(nrHelper,
                      ueContainer,
                      ueNetDevices,
                      groupAddress4,
                      groupAddress6,
                      port,
                      dstL2Id,
                      localAddress,
                      remoteAddress,
                      finalSlBearersActivationTime);

    ConfigureApplications(remoteAddress,
                          localAddress,
                          groupAddress6,
                          ueContainer,
                          finalSlBearersActivationTime,
                          simulationStopTime);

    for (uint32_t i = 0; i < ueNetDevices.GetN(); i++)
    {
        Ptr<NrUeMac> nrUeMac = ns3::NrSlHelper::GetUeMac(ueNetDevices.Get(i), bwpIdForGbrMcptt);
        nrUeMac->TraceConnect("SlHarqRlf",
                              std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                              MakeCallback(&TestSidelinkHarq::HarqRlf, this));
        PointerValue p;
        nrUeMac->GetAttribute("NrSlUeMacHarq", p);
        Ptr<NrSlUeMacHarq> harq = p.Get<NrSlUeMacHarq>();
        harq->TraceConnect("HarqFeedbackReceived",
                           std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                           MakeCallback(&TestSidelinkHarq::ReceiveHarqFeedback, this));
        harq->TraceConnect("Allocate",
                           std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                           MakeCallback(&TestSidelinkHarq::HarqAllocate, this));
        harq->TraceConnect("Deallocate",
                           std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                           MakeCallback(&TestSidelinkHarq::HarqDeallocate, this));
        harq->TraceConnect("RequestPacketBurst",
                           std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                           MakeCallback(&TestSidelinkHarq::HarqPacketBurst, this));
        harq->TraceConnect("Timeout",
                           std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                           MakeCallback(&TestSidelinkHarq::HarqTimeout, this));
    }

    for (uint32_t i = 0; i < ueNetDevices.GetN(); i++)
    {
        Ptr<NrUePhy> nrUePhy = ns3::NrSlHelper::GetUePhy(ueNetDevices.Get(i), bwpIdForGbrMcptt);
        Ptr<NrSpectrumPhy> spectrumPhy = nrUePhy->GetSpectrumPhy();
        spectrumPhy->TraceConnect("RxDataTrace",
                                  std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                                  MakeCallback(&TestSidelinkHarq::ReceiveSlDataFrame, this));
        spectrumPhy->TraceConnect("SlPscchDecodeFailure",
                                  std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                                  MakeCallback(&TestSidelinkHarq::TraceSlPscchDecodeFailure, this));
        spectrumPhy->TraceConnect("SlSci2aDecodeFailure",
                                  std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                                  MakeCallback(&TestSidelinkHarq::TraceSlSci2aDecodeFailure, this));
        spectrumPhy->TraceConnect("SlTbDecodeFailure",
                                  std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                                  MakeCallback(&TestSidelinkHarq::TraceSlTbDecodeFailure, this));
        spectrumPhy->TraceConnect("RxPsschTraceUe",
                                  std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                                  MakeCallback(&TestSidelinkHarq::TraceRxPsschUe, this));
        nrUePhy->TraceConnect("ReportPowerSpectralDensity",
                              std::to_string(ueNetDevices.Get(i)->GetNode()->GetId()),
                              MakeCallback(&TestSidelinkHarq::TraceTxPsd, this));
    }

    if (m_numPsfchToDrop)
    {
        Ptr<NrUePhy> txPhy = ns3::NrSlHelper::GetUePhy(ueNetDevices.Get(0), bwpIdForGbrMcptt);
        Ptr<NrSlUePhy> nrSlUePhy = txPhy->GetObject<NrSlUePhy>();
        Ptr<NrSlSpectrumPhy> sPhy = txPhy->GetSpectrumPhy()->GetObject<NrSlSpectrumPhy>();
        NS_ABORT_MSG_UNLESS(nrSlUePhy && sPhy, "Sidelink PHY objects not found");
        sPhy->SetNrPhyRxSlPsfchCallback([this, nrSlUePhy](uint32_t nodeId, SlHarqInfo harqInfo) {
            if (m_numPsfchDropped < m_numPsfchToDrop)
            {
                m_numPsfchDropped++;
                return;
            }
            nrSlUePhy->PhyPsfchReceived(nodeId, harqInfo);
        });
    }

    Simulator::Stop(simulationStopTime);
    Simulator::Run();
    Simulator::Destroy();

    NS_TEST_ASSERT_MSG_GT(m_pscchPsdChecks, 0, "No PSCCH PSD was checked");

    if (m_numPsfchToDrop)
    {
        NS_TEST_ASSERT_MSG_GT(m_numPsfchDropped, 0, "No PSFCH was dropped");
    }
    if (m_checkAppRxCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_appRxCount,
                              m_expectedAppRxCount,
                              "Did not receive expected number of packets");
    }
    if (m_checkHarqRxCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_harqAckCount,
                              m_expectedHarqAckCount,
                              "Did not receive expected number of HARQ ACKs");
    }
    if (m_checkHarqNackCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_harqNackCount,
                              m_expectedHarqNackCount,
                              "Did not receive expected number of HARQ NACKs");
    }
    if (m_checkHarqAllocateCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_harqAllocateCount,
                              m_expectedHarqAllocateCount,
                              "Did not receive expected number of HARQ allocations");
    }
    if (m_checkHarqDeallocateCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_harqDeallocateCount,
                              m_expectedHarqDeallocateCount,
                              "Did not receive expected number of HARQ deallocations");
    }
    if (m_checkHarqPacketBurstCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_harqPacketBurstCount,
                              m_expectedHarqPacketBurstCount,
                              "Did not receive expected number of HARQ packet bursts");
    }
    if (m_checkHarqTimeoutCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_harqTimeoutCount,
                              m_expectedHarqTimeoutCount,
                              "Did not receive expected number of HARQ timeouts");
    }
    if (m_checkHarqRlfCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_harqRlfCount,
                              m_expectedHarqRlfCount,
                              "Did not receive expected number of HARQ-based RLF indications");
    }
    if (m_checkRxSlDataFrameCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_rxSlDataFrameCount,
                              m_expectedRxSlDataFrameCount,
                              "Did not receive expected number of SL data frames");
    }
    if (m_checkPscchDecodeFailure)
    {
        NS_TEST_ASSERT_MSG_EQ(m_pscchDecodeFailureCount,
                              m_expectedPscchDecodeFailureCount,
                              "Did not receive expected number of PSCCH (SCI 1) decode failures");
    }
    if (m_checkSci2aDecodeFailure)
    {
        NS_TEST_ASSERT_MSG_EQ(m_sci2aDecodeFailureCount,
                              m_expectedSci2aDecodeFailureCount,
                              "Did not receive expected number of SCI-2A decode failures");
    }
    if (m_checkTbDecodeFailure)
    {
        NS_TEST_ASSERT_MSG_EQ(m_tbDecodeFailureCount,
                              m_expectedTbDecodeFailureCount,
                              "Did not receive expected number of transport block decode failures");
    }
    if (m_checkPsschRxSlotCount)
    {
        NS_TEST_ASSERT_MSG_EQ(m_psschRxEventsPerSlot.size(),
                              m_expectedPsschRxSlotCount,
                              "Did not observe PSSCH reception events in expected number of slots");
    }
    if (m_checkPsschRxPerSlotMax)
    {
        uint32_t maxPerSlot = 0;
        for (const auto& it : m_psschRxEventsPerSlot)
        {
            maxPerSlot = std::max(maxPerSlot, it.second);
        }
        NS_TEST_ASSERT_MSG_EQ(maxPerSlot,
                              m_expectedPsschRxPerSlotMax,
                              "Unexpected maximum number of PSSCH reception events in one slot");
    }
}

/**
 * @ingroup nr-test
 *
 * @brief Sidelink HARQ test case with two senders
 */
class TestSidelinkHarqTwoSenders : public TestSidelinkHarq
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    TestSidelinkHarqTwoSenders(const std::string& name)
        : TestSidelinkHarq(name)
    {
    }

  protected:
    // Documented in TestSidelinkHarq
    void ConfigureQosRules(Ptr<NrSlHelper> nrHelper,
                           const NodeContainer& ueContainer,
                           const NetDeviceContainer& ueNetDevices,
                           Ipv4Address groupAddress4,
                           Ipv6Address groupAddress6,
                           uint16_t port,
                           uint32_t dstL2Id,
                           Address& localAddress,
                           Address& remoteAddress,
                           Time finalSlBearersActivationTime) override;
    void ConfigureApplications(Address remoteAddress,
                               Address localAddress,
                               Ipv6Address groupAddress6,
                               const NodeContainer& ueContainer,
                               Time finalSlBearersActivationTime,
                               Time simulationStopTime) override;
};

void
TestSidelinkHarqTwoSenders::ConfigureQosRules(Ptr<NrSlHelper> nrHelper,
                                              const NodeContainer& ueContainer,
                                              const NetDeviceContainer& ueNetDevices,
                                              Ipv4Address groupAddress4,
                                              Ipv6Address groupAddress6,
                                              uint16_t port,
                                              uint32_t dstL2Id,
                                              Address& localAddress,
                                              Address& remoteAddress,
                                              Time finalSlBearersActivationTime)
{
    NS_LOG_FUNCTION(this);
    NS_ABORT_MSG_IF(ueContainer.GetN() < 3, "Must be at least 3 UEs");
    Ptr<NrSlQosRule> transmitRule;
    Ptr<NrSlQosRule> receiveRule;
    SidelinkInfo slInfo;
    slInfo.m_castType = ConvertToEnum(m_castType);
    slInfo.m_dstL2Id = dstL2Id;
    slInfo.m_rri = MilliSeconds(100);
    slInfo.m_harqEnabled = m_harqEnabled;
    slInfo.m_pdb = Seconds(0); // NrSlUeMac::T2 will be used
    if (!m_useIpv6)
    {
        Ipv4AddressHelper addrHelper;
        addrHelper.SetBase("7.0.0.0", "255.0.0.0");
        auto ueIpIface = addrHelper.Assign(ueNetDevices);
        localAddress = InetSocketAddress(Ipv4Address::GetAny(), port);
        if (m_castType == "groupcast" || m_castType == "broadcast")
        {
            Ipv4StaticRoutingHelper ipv4RoutingHelper;
            Ipv4InterfaceContainer::Iterator i;
            for (i = ueIpIface.Begin(); i != ueIpIface.End(); ++i)
            {
                const auto [ipv4, index] = *i;
                auto ueStaticRouting = ipv4RoutingHelper.GetStaticRouting(ipv4);
                ueStaticRouting->SetDefaultMulticastRoute(index);
            }
            slInfo.m_dstL2Id = 224;
            remoteAddress = InetSocketAddress(groupAddress4, port);
            // Two senders in this test case
            NetDeviceContainer transmitDevices;
            transmitDevices.Add(ueNetDevices.Get(0));
            transmitDevices.Add(ueNetDevices.Get(2));
            transmitRule =
                Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, groupAddress4, slInfo);
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime,
                                         transmitDevices,
                                         transmitRule);
            NetDeviceContainer receiveDevices;
            for (uint32_t u = 0; u < ueContainer.GetN(); ++u)
            {
                receiveDevices.Add(ueNetDevices.Get(u));
            }
            receiveRule =
                Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, groupAddress4, slInfo);
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, receiveDevices, receiveRule);
        }
        else
        {
            slInfo.m_dstL2Id = 2; // RNTI of node 1
            remoteAddress = InetSocketAddress(ueIpIface.GetAddress(1, 0), port);
            transmitRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                               ueIpIface.GetAddress(1, 0),
                                               slInfo);
            NetDeviceContainer transmit;
            transmit.Add(ueNetDevices.Get(0));
            transmit.Add(ueNetDevices.Get(2));
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, transmit, transmitRule);
            receiveRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE,
                                              ueIpIface.GetAddress(1, 0),
                                              slInfo);
            NetDeviceContainer receive;
            receive.Add(ueNetDevices.Get(1));
            if (ueContainer.GetN() > 3)
            {
                for (uint32_t u = 3; u < ueContainer.GetN(); ++u)
                {
                    receive.Add(ueNetDevices.Get(u));
                }
            }
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, receive, receiveRule);
        }
    }
    else
    {
        Ipv6AddressHelper addrHelper;
        // we use a /64 IPv6 net all UEs
        addrHelper.SetBase("7777:f00d::", Ipv6Prefix(64));
        auto ueIpIface = addrHelper.Assign(ueNetDevices);
        localAddress = Inet6SocketAddress(Ipv6Address::GetAny(), port);
        if (m_castType == "groupcast" || m_castType == "broadcast")
        {
            Ipv6StaticRoutingHelper ipv6RoutingHelper;
            Ipv6InterfaceContainer::Iterator i;
            for (i = ueIpIface.Begin(); i != ueIpIface.End(); ++i)
            {
                const auto [ipv6, index] = *i;
                auto ueStaticRouting = ipv6RoutingHelper.GetStaticRouting(ipv6);
                ueStaticRouting->SetDefaultMulticastRoute(index);
            }
            slInfo.m_dstL2Id = 224;
            remoteAddress = Inet6SocketAddress(groupAddress6, port);
            // Two senders in this test case
            NetDeviceContainer transmitDevices;
            transmitDevices.Add(ueNetDevices.Get(0));
            transmitDevices.Add(ueNetDevices.Get(2));
            transmitRule =
                Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT, groupAddress6, slInfo);
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime,
                                         transmitDevices,
                                         transmitRule);
            NetDeviceContainer receiveDevices;
            for (uint32_t u = 0; u < ueContainer.GetN(); ++u)
            {
                receiveDevices.Add(ueNetDevices.Get(u));
            }
            receiveRule =
                Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE, groupAddress6, slInfo);
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, receiveDevices, receiveRule);
        }
        else
        {
            slInfo.m_dstL2Id = 2; // RNTI of node 1
            remoteAddress = Inet6SocketAddress(ueIpIface.GetAddress(1, 0), port);
            transmitRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::TRANSMIT,
                                               ueIpIface.GetAddress(1, 0),
                                               slInfo);
            NetDeviceContainer transmit;
            transmit.Add(ueNetDevices.Get(0));
            transmit.Add(ueNetDevices.Get(2));
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, transmit, transmitRule);
            receiveRule = Create<NrSlQosRule>(NrSlQosRule::BearerType::RECEIVE,
                                              ueIpIface.GetAddress(1, 0),
                                              slInfo);
            NetDeviceContainer receive;
            receive.Add(ueNetDevices.Get(1));
            if (ueContainer.GetN() > 3)
            {
                for (uint32_t u = 3; u < ueContainer.GetN(); ++u)
                {
                    receive.Add(ueNetDevices.Get(u));
                }
            }
            nrHelper->ActivateNrSlBearer(finalSlBearersActivationTime, receive, receiveRule);
        }
    }
}

void
TestSidelinkHarqTwoSenders::ConfigureApplications(Address remoteAddress,
                                                  Address localAddress,
                                                  Ipv6Address groupAddress6,
                                                  const NodeContainer& ueContainer,
                                                  Time finalSlBearersActivationTime,
                                                  Time simulationStopTime)
{
    NS_LOG_FUNCTION(this << ueContainer.GetN() << finalSlBearersActivationTime
                         << simulationStopTime);
    NS_ABORT_MSG_IF(ueContainer.GetN() < 3, "Must be at least 3 UEs");
    // Send packets to ueContainer.Get (1), from ueContainer.Get (0) and
    // ueContainer.Get (2)
    OnOffHelper sidelinkClient("ns3::UdpSocketFactory", remoteAddress);
    sidelinkClient.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    sidelinkClient.SetAttribute("MaxBytes", UintegerValue(m_numPackets * m_udpPacketSize));
    sidelinkClient.SetConstantRate(m_dataRate, m_udpPacketSize);
    NodeContainer clientNodes;
    clientNodes.Add(ueContainer.Get(0));
    clientNodes.Add(ueContainer.Get(2));

    ApplicationContainer clientApps = sidelinkClient.Install(clientNodes);
    // onoff application will send the first packet at:
    NS_LOG_DEBUG("Starting at " << finalSlBearersActivationTime.As(Time::S));
    clientApps.Start(finalSlBearersActivationTime);
    clientApps.Stop(simulationStopTime);

    PacketSinkHelper sidelinkSink("ns3::UdpSocketFactory", localAddress);
    sidelinkSink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
    NodeContainer sinks;
    for (uint32_t u = 0; u < ueContainer.GetN(); ++u)
    {
        sinks.Add(ueContainer.Get(u));
    }
    ApplicationContainer serverApps = sidelinkSink.Install(sinks);
    serverApps.Start(Seconds(1.0));

    if (m_useIpv6)
    {
        for (uint32_t ac = 0; ac < clientApps.GetN(); ac++)
        {
            clientApps.Get(ac)->GetNode()->GetObject<Ipv6L3Protocol>()->AddMulticastAddress(
                groupAddress6);
        }

        // Set Rx traces
        for (uint32_t ac = 0; ac < serverApps.GetN(); ac++)
        {
            serverApps.Get(ac)->GetNode()->GetObject<Ipv6L3Protocol>()->AddMulticastAddress(
                groupAddress6);
        }
    }

    for (uint32_t i = 0; i < serverApps.GetN(); i++)
    {
        Ptr<PacketSink> sink = DynamicCast<PacketSink>(serverApps.Get(i));
        sink->TraceConnect("RxWithSeqTsSize",
                           std::to_string(serverApps.Get(i)->GetNode()->GetId()),
                           MakeCallback(&TestSidelinkHarq::ReceivePacket, this));
    }
}

/**
 * @ingroup nr-test
 *
 * @brief Test of the sidelink NDI and of the receive state of sidelink processes
 *
 * The NDI is toggled per (destination, process) by the transmitter, and the
 * receiver keeps its state per (transmitter, destination, process), as in
 * TS 38.321 Sections 5.22.1.3.1 and 5.22.2.2.1.
 */
class TestSidelinkNdi : public TestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    TestSidelinkNdi(const std::string& name)
        : TestCase(name)
    {
    }

  private:
    void DoRun() override;
};

void
TestSidelinkNdi::DoRun()
{
    // Transmitter
    Ptr<NrSlUeMacHarq> harq = CreateObject<NrSlUeMacHarq>();
    harq->InitHarqBuffer(1, 2);
    NS_TEST_ASSERT_MSG_EQ(+harq->GetNdi(10, 0), 0, "NDI before the first TB");
    NS_TEST_ASSERT_MSG_EQ(+harq->ToggleNdi(10, 0), 1, "NDI of the first TB");
    NS_TEST_ASSERT_MSG_EQ(+harq->GetNdi(10, 0), 1, "NDI kept for retransmissions");
    NS_TEST_ASSERT_MSG_EQ(+harq->GetNdi(20, 0), 0, "NDI is per destination");
    auto harqId = harq->AllocateHarqProcessId(10, false, MilliSeconds(100), 0);
    NS_TEST_ASSERT_MSG_EQ(harqId.has_value(), true, "HARQ process ID allocated");
    harq->DeallocateHarqProcessId(harqId.value());
    NS_TEST_ASSERT_MSG_EQ(+harq->GetNdi(10, 0), 1, "NDI kept across deallocation");
    NS_TEST_ASSERT_MSG_EQ(+harq->ToggleNdi(10, 0), 0, "NDI of the second TB");
    harq->Dispose();

    // Receiver
    NrSlHarqPhy phy;
    NS_TEST_ASSERT_MSG_EQ(phy.IsNewTb(1, 10, 0, 0, false), true, "First reception is a new TB");
    phy.StartNewTb(1, 10, 0, 1);
    NS_TEST_ASSERT_MSG_EQ(phy.IsNewTb(1, 10, 0, 1, true),
                          false,
                          "Same NDI, announced, is a retransmission");
    NS_TEST_ASSERT_MSG_EQ(phy.IsNewTb(1, 10, 0, 1, false),
                          true,
                          "Same NDI, not announced, is a new TB");
    NS_TEST_ASSERT_MSG_EQ(phy.IsNewTb(1, 10, 0, 0, true), true, "Toggled NDI is a new TB");
    NS_TEST_ASSERT_MSG_EQ(phy.IsNewTb(1, 20, 0, 1, true), true, "State is per destination");
    NS_TEST_ASSERT_MSG_EQ(phy.IsNewTb(2, 10, 0, 1, true), true, "State is per transmitter");
    NS_TEST_ASSERT_MSG_EQ(phy.IsNewTb(1, 10, 1, 1, true), true, "State is per process");
    phy.UpdateSlDataHarqProcessStatus(1, 10, 0, Create<NrSlErrorModelOutput>(0.5, 0.0, 0));
    NS_TEST_ASSERT_MSG_EQ(phy.GetHarqProcessInfoSl(1, 10, 0).size(), 1, "History kept");
    NS_TEST_ASSERT_MSG_EQ(phy.GetHarqProcessInfoSl(1, 20, 0).size(), 0, "History per destination");
    phy.IndicatePrevDecoded(1, 10, 0);
    NS_TEST_ASSERT_MSG_EQ(phy.IsPrevDecoded(1, 10, 0), true, "TB decoded");
    NS_TEST_ASSERT_MSG_EQ(phy.IsPrevDecoded(1, 20, 0), false, "Decoded flag per destination");
    phy.StartNewTb(1, 10, 0, 0);
    NS_TEST_ASSERT_MSG_EQ(phy.IsPrevDecoded(1, 10, 0), false, "New TB clears decoded flag");
    NS_TEST_ASSERT_MSG_EQ(phy.GetHarqProcessInfoSl(1, 10, 0).size(), 0, "New TB clears history");
}

/**
 * @ingroup nr-test
 *
 * @brief Test of NrSlCommResourcePool::SlotHasPsfch()
 */
class TestSidelinkHarqHasPsfch : public TestCase
{
  public:
    /**
     * Constructor
     * @param name the test case name
     */
    TestSidelinkHarqHasPsfch(const std::string& name)
        : TestCase(name)
    {
    }

  private:
    void DoRun() override;
    /**
     * Create a resource pool
     * @param tddPatternString the TDD pattern
     * @param slBitmap the sidelink bitmap
     * @param psfchPeriod the PSFCH period (slots)
     * @return the resource pool
     */
    Ptr<NrSlCommResourcePool> CreatePool(const std::string& tddPatternString,
                                         const std::vector<std::bitset<1>>& slBitmap,
                                         uint16_t psfchPeriod);
};

Ptr<NrSlCommResourcePool>
TestSidelinkHarqHasPsfch::CreatePool(const std::string& tddPatternString,
                                     const std::vector<std::bitset<1>>& slBitmap,
                                     uint16_t psfchPeriod)
{
    // There are three basic pieces of configuration passed in:
    // 1) the repeating TDD pattern of slots
    // 2) the repeating pattern of SL eligibility in UL slots
    // 3) the PSFCH period

    // Next, we need to plumb the above configuration into the objects that
    // are used in simulations.
    // The above method requires GetSlResourcePoolNr which relies on
    // the SL BWP configuration map to be set
    Ptr<NrSlCommResourcePool> pool = CreateObject<NrSlCommResourcePool>();
    // Configure the slBitmap, which is buried in a chain of IE elements
    NrSlRrcSap::SlBwpConfigCommonNr slBwpConfigCommonNr;
    NrSlRrcSap::SlResourcePoolConfigNr slResourcePoolConfigNr;
    // Start configuring from the bottom up
    slResourcePoolConfigNr.slResourcePool.slTimeResource = slBitmap; // from above
    slResourcePoolConfigNr.slResourcePool.slPsfchConfig.slPsfchPeriod =
        NrSlRrcSap::GetSlPsfchPeriodEnum(psfchPeriod); // from above
    slResourcePoolConfigNr.slResourcePoolId.id = 0;
    slBwpConfigCommonNr.haveSlBwpPoolConfigCommonNr = true;
    slBwpConfigCommonNr.slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[0] = slResourcePoolConfigNr;
    pool->SetNrSlBwpConfigMap({{0, slBwpConfigCommonNr}});

    // Next, configure the TDD pattern, first converting from string to a vector.
    std::vector<LteNrTddSlotType> tddPattern = NrPhy::ParsePattern(tddPatternString);
    pool->SetTddPattern(tddPattern);

    // The call to SlotHasPsfch () relies on the NrSlPhysicalPoolMap being
    // configured.  We can construct it by hand here.
    std::unordered_map<uint8_t, std::unordered_map<uint16_t, std::vector<std::bitset<1>>>>
        mapPerBwp;
    std::unordered_map<uint16_t, std::vector<std::bitset<1>>> mapPerPool;
    std::vector<std::bitset<1>> phyPool = NrSlUeRrc::GetPhysicalSlPool(slBitmap, tddPattern);
    mapPerPool.emplace(0, phyPool);
    mapPerBwp.emplace(0, mapPerPool);
    pool->SetNrSlPhysicalPoolMap(mapPerBwp);
    return pool;
}

/**
 * @def CHECK(a, b)
 * Check that absolute slot a has (b true) or does not have (b false) a PSFCH
 */
void
TestSidelinkHarqHasPsfch::DoRun()
{
    // We want to be able to call the following method for different values of
    // absIndexCurrentSlot and check the return value:
    // bool NrSlCommResourcePool::SlotHasPsfch (uint64_t absIndexCurrentSlot,
    //     uint8_t bwpId, uint16_t poolId)

    // We'll only configure one BWP and one pool, so the indices will always
    // be zero, so only the absIndexCurrentSlot value will determine the
    // result of the test.

    // The repeating TDD pattern can be configured as a string here
    std::string tddPattern = "DL|DL|DL|F|UL|UL|UL|UL|UL|UL|";

    // The repeating pattern of SL eligibility is a vector of bits.  This
    // does not need to be the same periodicity as the TDD pattern
    std::vector<std::bitset<1>> slBitmap = {1, 1, 1, 1, 1, 1, 0, 0, 0, 1, 1, 1};

    uint16_t psfchPeriod = 4;

    Ptr<NrSlCommResourcePool> pool;
    pool = CreatePool(tddPattern, slBitmap, psfchPeriod);

    // Check expected pattern for first repeating period
    // The following pattern is expected for the first configuration, over a
    // period of 80 slots.  The notation below shows the first 20 slots
    // frame (f), subframe (sf), slot (sl), and absolute slot number (abs),
    // whether DL, F, or UL, and whether a SL slot.  For SL slots, 0 means
    // no PSFCH, and P means PSFCH is present.   There are four columns to
    // represent the period after which the pattern repeats.  Therefore, in
    // the first 20 slots, the abs=7 slot has PSFCH, but abs=27, 47, 67
    // do not have PSFCH.  abs=6 does not have PSFCH, but abs=26 does, and
    // this is denoted as '0 P'.
    //
    // slots with PSFCH:  7, 18, 26, 37, 45, 49, 64, 68, 79
    //
    // f 0 sf 0 sl 0 abs 0 DL
    // f 0 sf 0 sl 1 abs 1 DL
    // f 0 sf 0 sl 2 abs 2 DL
    // f 0 sf 0 sl 3 abs 3 F
    // f 0 sf 1 sl 0 abs 4 UL SL 0 0 0 P
    // f 0 sf 1 sl 1 abs 5 UL SL 0 0 P
    // f 0 sf 1 sl 2 abs 6 UL SL 0 P
    // f 0 sf 1 sl 3 abs 7 UL SL P
    // f 0 sf 2 sl 0 abs 8 UL SL 0 0 0 P
    // f 0 sf 2 sl 1 abs 9 UL SL 0 0 P
    // f 0 sf 2 sl 2 abs 10 DL
    // f 0 sf 2 sl 3 abs 11 DL
    // f 0 sf 3 sl 0 abs 12 DL
    // f 0 sf 3 sl 1 abs 13 F
    // f 0 sf 3 sl 2 abs 14 UL
    // f 0 sf 3 sl 3 abs 15 UL
    // f 0 sf 4 sl 0 abs 16 UL
    // f 0 sf 4 sl 1 abs 17 UL SL 0 P
    // f 0 sf 4 sl 2 abs 18 UL SL P
    // f 0 sf 4 sl 3 abs 19 UL SL 0 0 0 P

    // based on the above pattern, check some slots.
#define CHECK(a, b)                                                                                \
    NS_TEST_ASSERT_MSG_EQ(pool->SlotHasPsfch(a, 0, 0), bool(b), "SlotHasPsfch failure for " << a)

    CHECK(0, false);
    CHECK(7, true); // Absolute slot 7 has the first PSFCH
    CHECK(17, false);
    CHECK(18, true);
    CHECK(26, true);
    CHECK(37, true);
    CHECK(45, true);
    CHECK(49, true);
    CHECK(50, false);
    CHECK(51, false);
    CHECK(52, false);
    CHECK(53, false);
    CHECK(64, true);
    CHECK(65, false);
    CHECK(79, true);
    // Check next period:  80+18  = 98 should be true, 99 false
    CHECK(98, true);
    CHECK(99, false);
    // Move ahead in time to near the end of simulation time of 12 seconds
    CHECK(47644, false);
    CHECK(47645, true);
    CHECK(47646, false);
    CHECK(47647, false);

    // Repeat some tests for different PSFCH periods
    psfchPeriod = 2;
    pool = CreatePool(tddPattern, slBitmap, psfchPeriod);
    CHECK(0, false);
    CHECK(5, true);
    CHECK(6, false);
    CHECK(7, true);
    CHECK(17, false);
    CHECK(18, true);
    CHECK(45, true);
    CHECK(79, true);
    CHECK(98, true);
    // Move ahead in time to near the end of simulation time of 12 seconds
    CHECK(47644, false);
    CHECK(47645, true);
    CHECK(47646, false);
    CHECK(47647, true);

    psfchPeriod = 1;
    pool = CreatePool(tddPattern, slBitmap, psfchPeriod);
    CHECK(0, false); // DL slot
    CHECK(1, false); // DL slot
    CHECK(2, false); // DL slot
    CHECK(3, false); // F slots are not SL eligible
    CHECK(4, true);
    CHECK(5, true);
    CHECK(6, true);
    CHECK(7, true);
    CHECK(8, true);
    CHECK(9, true);
    CHECK(10, false);
    CHECK(11, false);
    CHECK(12, false);
    CHECK(13, false);
    CHECK(14, false);
    CHECK(15, false);
    CHECK(16, false);
    CHECK(17, true);
    CHECK(18, true);
    CHECK(19, true);
    CHECK(45, true);
    CHECK(79, true);
    CHECK(98, true);
    // Move ahead in time to near the end of simulation time of 12 seconds
    CHECK(47644, true);
    CHECK(47645, true);
    CHECK(47646, true);
    CHECK(47647, true);

    psfchPeriod = 0;
    pool = CreatePool(tddPattern, slBitmap, psfchPeriod);
    CHECK(0, false);
    CHECK(7, false);
    CHECK(17, false);
    CHECK(18, false);
    CHECK(45, false);
    CHECK(79, false);
    CHECK(98, false);
    // Move ahead in time to near the end of simulation time of 12 seconds
    CHECK(47644, false);
    CHECK(47645, false);
    CHECK(47646, false);
    CHECK(47647, false);
}

/**
 * @ingroup nr-test
 *
 * @brief Sidelink HARQ test suite
 */
class TestSidelinkHarqSuite : public TestSuite
{
  public:
    TestSidelinkHarqSuite()
        : TestSuite("nr-sl-harq", Type::UNIT)
    {
        TestSidelinkHarq* testCase;

        // Step through basic parameter combinations from sidelink-harq-example.cc
        // No packet losses in this case
        testCase = new TestSidelinkHarq("broadcast 2 UE");
        testCase->SetCastType("broadcast");
        testCase->SetPsfchPeriod(0); // Blind retransmissions
        testCase->SetNumUe(2);
        testCase->CheckAppRxCount(10);  // 10 packets * 1 receivers
        testCase->CheckHarqAckCount(0); // No HARQ feedback for broadcast
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("groupcast 2 UE");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->CheckAppRxCount(10);   // 10 packets * 1 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("unicast 2 UE");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->CheckAppRxCount(10);   // 10 packets * 1 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ FB should be received
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("broadcast 3 UE");
        testCase->SetCastType("broadcast");
        testCase->SetPsfchPeriod(0); // Blind retransmissions
        testCase->SetNumUe(3);
        testCase->CheckAppRxCount(20);  // 10 packets * 2 receivers
        testCase->CheckHarqAckCount(0); // No HARQ feedback for broadcast
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("groupcast 3 UE");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->CheckAppRxCount(20);   // 10 packets * 2 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("unicast 3 UE");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(3);
        testCase->CheckAppRxCount(10);   // 10 packets * 1 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ FB should be received
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("broadcast 4 UE");
        testCase->SetCastType("broadcast");
        testCase->SetPsfchPeriod(0); // Blind retransmissions
        testCase->SetNumUe(4);
        testCase->CheckAppRxCount(30);  // 10 packets * 3 receivers
        testCase->CheckHarqAckCount(0); // No HARQ feedback for broadcast
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("groupcast 4 UE");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(4);
        testCase->CheckAppRxCount(30);   // 10 packets * 3 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("unicast 4 UE");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(4);
        testCase->CheckAppRxCount(10);   // 10 packets * 1 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ FB * 1 receivers
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("groupcast 5 UE");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(5);
        testCase->CheckAppRxCount(40);   // 10 packets * 4 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("groupcast 9 UE");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(9);
        testCase->CheckAppRxCount(80);   // 10 packets * 8 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        // HARQ disabled should lead to no HARQ feedback even if PSFCH configured
        testCase = new TestSidelinkHarq("groupcast 3 UE HARQ disabled");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->SetHarqEnabled(false);
        testCase->CheckAppRxCount(20);  // 10 packets * 2 receivers
        testCase->CheckHarqAckCount(0); // HARQ disabled
        AddTestCase(testCase);

        // HARQ enabled but PSFCH period of zero should lead to no HARQ feedback
        testCase = new TestSidelinkHarq("groupcast 3 UE PSFCH period 0");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->SetPsfchPeriod(0);
        testCase->CheckAppRxCount(20);  // 10 packets * 2 receivers
        testCase->CheckHarqAckCount(0); // HARQ disabled by lack of PSFCH
        AddTestCase(testCase);

        // Alternative TDD and SL bitmap patterns
        // See Sphinx documentation about constraints:
        // 1) slBitmap size should be multiple of number of UL slots in TDD pattern
        // 2) resource reservation period (in slots) must be multiple of resultant
        //    phyPool size
        testCase = new TestSidelinkHarq("alternative TDD and SL pattern 1");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->SetTddPattern(std::string("DL|DL|DL|F|UL|UL|UL|UL|UL|UL|"));
        // phyPool.size () will be 20 in the above; reservation period slots = 400
        testCase->SetSlBitmap("111000000111");
        testCase->CheckAppRxCount(20);   // 10 packets * 2 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        // Alternative TDD and SL bitmap patterns
        testCase = new TestSidelinkHarq("alternative TDD and SL pattern 2");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->SetTddPattern(std::string("UL|UL|F|F|DL|DL|UL|DL|DL|DL|"));
        // phyPool.size () will be 40 in the above; reservation period slots = 400
        testCase->SetSlBitmap("111000110010");
        testCase->CheckAppRxCount(20);   // 10 packets * 2 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        // Test blind retransmission
        testCase = new TestSidelinkHarq("blind retransmission groupcast");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->SetPsfchPeriod(0);
        testCase->CheckAppRxCount(20);          // 10 packets * 2 receivers
        testCase->CheckRxSlDataFrameCount(100); // 10 packets * 2 receivers * 5 transmissions
        testCase->CheckHarqAckCount(0);         // no HARQ FB should be received
        AddTestCase(testCase);

        // Test behavior for PSSCH loss without HARQ
        testCase = new TestSidelinkHarq("PSCCH loss without HARQ");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetNumPackets(1);
        testCase->CheckAppRxCount(1);         // 1 packet * 1 receiver
        testCase->CheckRxSlDataFrameCount(1); // 1 packet * 1 receiver * 1 transmissions
        testCase->CheckHarqAckCount(1);       // no HARQ FB should be received
        AddTestCase(testCase);

        // Check numerologies 0, 1, (2 is default numerology and is tested)
        // above).  T2 and SlSubchannelSize vary with numerology.
        testCase = new TestSidelinkHarq("numerology 0");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->SetNumerology(0);
        testCase->SetT2(10);
        testCase->CheckAppRxCount(20);   // 10 packets * 2 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("numerology 1");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->SetNumerology(1);
        testCase->SetT2(17);
        testCase->CheckAppRxCount(20);   // 10 packets * 2 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        // Test various loss conditions.  First tests are no loss (control) case
        // With dynamic grants, we expect to see no timeouts and one deallocation
        testCase = new TestSidelinkHarq("no loss, dynamic grant");
        testCase->SetCastType("groupcast");
        testCase->SetDynamic(true);
        testCase->SetNumUe(2);
        testCase->SetNumPackets(1);
        testCase->CheckHarqAllocateCount(1);    // 1 initial transmission
        testCase->CheckHarqPacketBurstCount(1); // One transmission, no HARQ retransmissions needed
        testCase->CheckPscchDecodeFailure(0);
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(0);
        testCase->CheckHarqAckCount(1);        // Received positive HARQ feedback
        testCase->CheckHarqDeallocateCount(1); // 1 HARQ deallocation observed
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(1); // Application receives data
        AddTestCase(testCase);

        // With SPS grants, we expect to see no timeouts or deallocation
        // The test terminates before the SPS grant is finished
        testCase = new TestSidelinkHarq("no loss, SPS grant");
        testCase->SetCastType("groupcast");
        testCase->SetDynamic(false);
        testCase->SetNumUe(2);
        testCase->SetNumPackets(1);
        testCase->CheckHarqAllocateCount(1);    // 1 initial transmission
        testCase->CheckHarqPacketBurstCount(1); // One transmission, no HARQ retransmissions needed
        testCase->CheckPscchDecodeFailure(0);
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(0);
        testCase->CheckHarqAckCount(1);        // Received positive HARQ feedback
        testCase->CheckHarqDeallocateCount(0); // 0 HARQ deallocations observed
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(1); // Application receives data
        AddTestCase(testCase);

        // Losses can be forced by setting the TBLER to 1 for NrSpectrumPhy
        // receptions for selected packets.  In these initial simple first cases,
        // the first reception is PSCCH, the second is the 2nd-stage SCI header,
        // and the third is the TB.

        // Loss of SCI 1 should result in no HARQ feedback
        testCase = new TestSidelinkHarq("loss of SCI 1 - SPS grant");
        testCase->SetCastType("unicast");
        testCase->SetDynamic(false);
        testCase->SetNumUe(2);
        testCase->SetNumPackets(1);
        // Distance is so large that the SCI-1 will fail to decode
        testCase->SetDistance(100000);
        // Override the default stop time.  The timeout that we want to observe
        // will occur at 1.111750 seconds.
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        // The SCI 2A and transport block will not even be attempted to decode
        testCase->CheckHarqPacketBurstCount(2); // One transmission, one HARQ retransmission
        // HARQ Process ID will be allocated only once during timeframe of
        // this test, at 1.01750 seconds.
        testCase->CheckHarqAllocateCount(1);
        testCase->CheckPscchDecodeFailure(2); // One per transmission
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(0); // Simulation ends before timeout could occur
        // There will be no HARQ deallocations observed since the grant
        // slot allocations exceed the stopping time of this test
        testCase->CheckHarqDeallocateCount(0);
        testCase->CheckHarqAckCount(0);
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // Loss of SCI 1 should result in no HARQ feedback
        // Repeat for dynamic grant
        testCase = new TestSidelinkHarq("loss of SCI 1 - dynamic grant");
        testCase->SetCastType("unicast");
        testCase->SetDynamic(true);
        testCase->SetNumUe(2);
        testCase->SetNumPackets(1);
        // Distance is so large that the SCI-1 will fail to decode
        testCase->SetDistance(100000);
        // Override the default stop time.  The timeout that we want to observe
        // will occur at 1.111750 seconds.
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        // The SCI 2A and transport block will not even be attempted to decode
        testCase->CheckHarqPacketBurstCount(2); // One transmission, one HARQ retransmission
        // HARQ Process ID will be allocated only once during timeframe of
        // this test, at 1.01750 seconds.
        testCase->CheckHarqAllocateCount(1);
        testCase->CheckPscchDecodeFailure(2); // One per transmission
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(
            1); // 1 timeout observed; simulation ends before second timeout observed
        // Unlike the SPS grant, there will be one HARQ deallocations observed
        testCase->CheckHarqDeallocateCount(1);
        testCase->CheckHarqAckCount(0);
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // With negative-only groupcast feedback, a receiver that misses the
        // SCI 1 sends no NACK, so the sender infers an ACK after the first
        // transmission and does not retransmit
        testCase = new TestSidelinkHarq("loss of SCI 1, groupcast - SPS grant");
        testCase->SetCastType("groupcast");
        testCase->SetDynamic(false);
        testCase->SetNumUe(2);
        testCase->SetNumPackets(1);
        testCase->SetDistance(100000);
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        testCase->CheckHarqAllocateCount(1);
        testCase->CheckHarqPacketBurstCount(1);
        testCase->CheckPscchDecodeFailure(1);
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(0);
        testCase->CheckHarqDeallocateCount(0); // SPS grant keeps its HARQ process
        testCase->CheckHarqAckCount(1);
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("loss of SCI 1, groupcast - dynamic grant");
        testCase->SetCastType("groupcast");
        testCase->SetDynamic(true);
        testCase->SetNumUe(2);
        testCase->SetNumPackets(1);
        testCase->SetDistance(100000);
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        testCase->CheckHarqAllocateCount(1);
        testCase->CheckHarqPacketBurstCount(1);
        testCase->CheckPscchDecodeFailure(1);
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(0);
        testCase->CheckHarqDeallocateCount(1); // The inferred ACK frees the process
        testCase->CheckHarqAckCount(1);
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // Loss of 2nd stage SCI should result in no HARQ feedback
        testCase = new TestSidelinkHarq("loss of 2nd stage SCI - SPS grant");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        // Manual override of TB error rate (SCI-2A, TB, SCI-2A, TB)
        // There is no attempted decode of TB because SCI-2A is lost twice
        testCase->SetTblerVector({1, 1, 1, 1});
        // This test exercises the explicit SCI-2A error model stage,
        // which is skipped by default
        testCase->SetDisableSci2ErrorModel(false);
        // Override the default stop time.  The timeout that we want to observe
        // will occur at 1.111750 seconds.
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        // HARQ Process ID will be allocated only once during timeframe of
        // this test, at 1.01750 seconds.
        testCase->CheckHarqAllocateCount(1);
        // The key here is that 2 SCI-2A failures are observed and no HARQ
        // feedback is generated, because there is no decoded process ID
        testCase->CheckHarqPacketBurstCount(
            2); // One transmission, one HARQ retransmission due to no ACK
        testCase->CheckPscchDecodeFailure(0); // 0 PSCCH transmission failure
        testCase->CheckSci2aDecodeFailure(2);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(
            0); // No timeout observed because simulation terminates before timeout
        // There will be no HARQ deallocations observed since the grant
        // slot allocations exceed the stopping time of this test
        testCase->CheckHarqDeallocateCount(0);
        testCase->CheckHarqAckCount(0);
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // Loss of 2nd stage SCI should result in no HARQ feedback
        testCase = new TestSidelinkHarq("loss of 2nd stage SCI - dynamic grant");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(true);
        testCase->SetNumPackets(1);
        // Manual override of TB error rate (SCI-2A, TB, SCI-2A, TB)
        // There is no attempted decode of TB because SCI-2A is lost twice
        testCase->SetTblerVector({1, 1, 1, 1});
        // This test exercises the explicit SCI-2A error model stage,
        // which is skipped by default
        testCase->SetDisableSci2ErrorModel(false);
        // Override the default stop time.  The timeout that we want to observe
        // will occur at 1.111750 seconds.
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        // HARQ Process ID will be allocated only once during timeframe of
        // this test, at 1.01750 seconds.
        testCase->CheckHarqAllocateCount(1);
        // The key here is that 2 SCI-2A failures are observed and no HARQ
        // feedback is generated, because there is no decoded process ID
        testCase->CheckHarqPacketBurstCount(
            2); // One transmission, one HARQ retransmission due to no ACK
        testCase->CheckPscchDecodeFailure(0); // 0 PSCCH transmission failure
        testCase->CheckSci2aDecodeFailure(2);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(1); // 1 timeout observed
        // Unlike the SPS grant, there will be one HARQ deallocations observed
        testCase->CheckHarqDeallocateCount(1);
        testCase->CheckHarqAckCount(0);
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // With the default (single-count) error model setting, a data decode
        // failure attributed to a notional SCI-2A miss is counted as an
        // SCI-2A decode failure and generates no HARQ feedback.  The SCI-2A
        // error rate of 1 makes the attribution certain for both failed
        // transmissions, so, as in the explicit-stage cases above, no NACK
        // is observed and the sender retransmits once due to the missing ACK
        testCase = new TestSidelinkHarq("SCI-2A miss attribution - SPS grant");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        // Manual override of error rates (SCI-2A, TB, SCI-2A, TB)
        testCase->SetTblerVector({1, 1, 1, 1});
        // Override the default stop time.  The timeout that we want to observe
        // will occur at 1.111750 seconds.
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        // HARQ Process ID will be allocated only once during timeframe of
        // this test, at 1.01750 seconds.
        testCase->CheckHarqAllocateCount(1);
        testCase->CheckHarqPacketBurstCount(
            2); // One transmission, one HARQ retransmission due to no ACK
        testCase->CheckPscchDecodeFailure(0); // 0 PSCCH transmission failure
        testCase->CheckSci2aDecodeFailure(2); // Both data failures attributed
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(
            0); // No timeout observed because simulation terminates before timeout
        // There will be no HARQ deallocations observed since the grant
        // slot allocations exceed the stopping time of this test
        testCase->CheckHarqDeallocateCount(0);
        testCase->CheckHarqAckCount(0);
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // Same check for the dynamic grant
        testCase = new TestSidelinkHarq("SCI-2A miss attribution - dynamic grant");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(true);
        testCase->SetNumPackets(1);
        // Manual override of error rates (SCI-2A, TB, SCI-2A, TB)
        testCase->SetTblerVector({1, 1, 1, 1});
        // Override the default stop time.  The timeout that we want to observe
        // will occur at 1.111750 seconds.
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        // HARQ Process ID will be allocated only once during timeframe of
        // this test, at 1.01750 seconds.
        testCase->CheckHarqAllocateCount(1);
        testCase->CheckHarqPacketBurstCount(
            2); // One transmission, one HARQ retransmission due to no ACK
        testCase->CheckPscchDecodeFailure(0); // 0 PSCCH transmission failure
        testCase->CheckSci2aDecodeFailure(2); // Both data failures attributed
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(1); // 1 timeout observed
        // Unlike the SPS grant, there will be one HARQ deallocations observed
        testCase->CheckHarqDeallocateCount(1);
        testCase->CheckHarqAckCount(0);
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // Loss of both TB should result in HARQ feedback and timeout
        testCase = new TestSidelinkHarq("loss of both TB - SPS grant");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        // Manual override of TB error rate (SCI-2A, TB, SCI-2A, TB)
        // There is no attempted decode of TB because SCI-2A is lost twice
        testCase->SetTblerVector({0, 1, 0, 1});
        // Override the default stop time.  The timeout that we want to observe
        // will occur at 1.111750 seconds.
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        // HARQ Process ID will be allocated only once during timeframe of
        // this test, at 1.01750 seconds.
        testCase->CheckHarqAllocateCount(1);
        // The key here is that 2 TB failures are observed and HARQ NACK
        // feedback is generated, and HARQ timeout occurs
        testCase->CheckHarqPacketBurstCount(2); // One transmission, one HARQ retransmission
        testCase->CheckPscchDecodeFailure(0);   // 0 PSCCH transmission failure
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(2);
        testCase->CheckHarqTimeoutCount(
            0); // No timeout observed because simulation terminates before timeout
        // There will be no HARQ deallocations observed since the grant
        // slot allocations exceed the stopping time of this test
        testCase->CheckHarqDeallocateCount(0);
        testCase->CheckHarqAckCount(0);
        testCase->CheckHarqNackCount(2);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // Loss of both TB should result in HARQ feedback and timeout
        testCase = new TestSidelinkHarq("loss of both TB - dynamic grant");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(true);
        testCase->SetNumPackets(1);
        // Manual override of TB error rate (SCI-2A, TB, SCI-2A, TB)
        // There is no attempted decode of TB because SCI-2A is lost twice
        testCase->SetTblerVector({0, 1, 0, 1});
        // Override the default stop time.  The timeout that we want to observe
        // will occur at 1.111750 seconds.
        testCase->SetSimulationStopTime(NanoSeconds(1111750001));
        // HARQ Process ID will be allocated only once during timeframe of
        // this test, at 1.01750 seconds.
        testCase->CheckHarqAllocateCount(1);
        // The key here is that 2 TB failures are observed and HARQ NACK
        // feedback is generated, and HARQ timeout occurs
        testCase->CheckHarqPacketBurstCount(2); // One transmission, one HARQ retransmission
        testCase->CheckPscchDecodeFailure(0);   // 0 PSCCH transmission failure
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(2);
        testCase->CheckHarqTimeoutCount(1); // 1 timeout observed
        // There will be no HARQ deallocations observed since the grant
        // slot allocations exceed the stopping time of this test
        testCase->CheckHarqDeallocateCount(1);
        testCase->CheckHarqAckCount(0);
        testCase->CheckHarqNackCount(2);
        testCase->CheckAppRxCount(0);
        AddTestCase(testCase);

        // Loss of first TB should result in HARQ NACK and a retransmission;
        // success of the retransmission results in no NACK, so the sender
        // infers a HARQ ACK; there is no timeout, and the app should receive
        // the packet.
        testCase = new TestSidelinkHarq("loss of first TB");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        // Manual override of TB error rate (SCI-2A, TB, SCI-2A, TB)
        testCase->SetTblerVector({0, 1, 0, 0});
        // The key here is that the first TB failure causes HARQ NACK, but
        // the second transmission leads to an inferred HARQ ACK and no timeout
        testCase->CheckHarqAllocateCount(1);    // 1 initial transmission
        testCase->CheckHarqPacketBurstCount(2); // One transmission, one HARQ retransmission
        testCase->CheckPscchDecodeFailure(0);   // 0 PSCCH transmission failure
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(1);
        testCase->CheckHarqTimeoutCount(0);
        testCase->CheckHarqDeallocateCount(0); // Test ends before deallocation
        testCase->CheckHarqAckCount(1);        // no NACK after second TB reception
        testCase->CheckHarqNackCount(1);       // first TB loss leads to NACK
        testCase->CheckAppRxCount(1);          // Packet is delivered
        AddTestCase(testCase);

        // Loss of the ACK of the first TB causes a retransmission of a TB
        // that the receiver has already decoded; the receiver should ACK it
        // again without delivering it again.
        testCase = new TestSidelinkHarq("loss of first ACK");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        testCase->SetNumPsfchToDrop(1);
        testCase->CheckHarqAllocateCount(1);    // 1 initial transmission
        testCase->CheckHarqPacketBurstCount(2); // One transmission, one HARQ retransmission
        testCase->CheckPscchDecodeFailure(0);
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckHarqTimeoutCount(0);
        testCase->CheckHarqDeallocateCount(0); // Test ends before deallocation
        testCase->CheckHarqAckCount(1);        // ACK of the retransmission
        testCase->CheckHarqNackCount(0);
        testCase->CheckAppRxCount(1); // Packet is delivered once
        AddTestCase(testCase);

        // With blind retransmissions of SPS grants, both TBs use the same
        // HARQ process.  The first transmission of the second TB is lost
        // (SCI-2A failure on the 6th reception, after five transmissions of
        // the first TB); the receiver should recognize a later transmission
        // of the second TB as a new TB from its NDI and deliver it.  The
        // second transmission (RV 2) cannot be decoded on its own, so the TB
        // is decoded at the third transmission (RV 3).
        testCase = new TestSidelinkHarq("loss of first transmission of second TB, blind");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetPsfchPeriod(0);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(2);
        testCase->SetSci2FailureCalls({6});
        testCase->CheckSci2aDecodeFailure(1);
        testCase->CheckTbDecodeFailure(1); // The second transmission (RV 2)
        testCase->CheckHarqAckCount(0);
        testCase->CheckAppRxCount(2); // Both packets are delivered
        AddTestCase(testCase);

        // Three TBs (A, B, C) of an SPS grant use the same HARQ process, so
        // A and C carry the same NDI.  All transmissions of B are missed (the
        // SCI 1 of each one is failed), so when C arrives, its NDI has not
        // been toggled compared with A.  The first transmission of C is not
        // indicated by the SCI 1 of a prior transmission, so the receiver
        // takes it for a new TB (TS 38.321 Section 5.22.2.2.1, NOTE 1a) and
        // delivers it.  This is checked without HARQ, and with two and three
        // blind transmissions per TB.
        testCase = new TestSidelinkHarq("same NDI after a missed TB, no HARQ");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetHarqEnabled(false);
        testCase->SetNumPackets(3);
        testCase->SetSci1FailureCalls({2});
        testCase->CheckPscchDecodeFailure(1);
        testCase->CheckAppRxCount(2); // A and C are delivered
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("same NDI after a missed TB, two blind transmissions");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetPsfchPeriod(0);
        testCase->SetSlMaxTxTransNumPssch(2);
        testCase->SetNumPackets(3);
        testCase->SetSci1FailureCalls({3, 4});
        testCase->CheckPscchDecodeFailure(2);
        testCase->CheckAppRxCount(2); // A and C are delivered
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("same NDI after a missed TB, three blind transmissions");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetPsfchPeriod(0);
        testCase->SetSlMaxTxTransNumPssch(3);
        testCase->SetNumPackets(3);
        testCase->SetSci1FailureCalls({4, 5, 6});
        testCase->CheckPscchDecodeFailure(3);
        testCase->CheckAppRxCount(2); // A and C are delivered
        AddTestCase(testCase);

        // With sl-MaxNumPerReserve of 2, the SCI 1 of each transmission
        // indicates only the next one.  The first of three blind
        // transmissions is decoded, and the SCI 1 of the second is failed;
        // the second transmission is still received, as the first SCI 1
        // indicated it, and finds the TB decoded.  The third transmission
        // is indicated only by the lost SCI 1, so the receiver takes it for
        // a new TB and decodes it again: the TB is decoded in two slots.
        testCase = new TestSidelinkHarq("duplicate decoding after a missed SCI 1");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetPsfchPeriod(0);
        testCase->SetSlMaxTxTransNumPssch(3);
        testCase->SetSlMaxNumPerReserve(2);
        testCase->SetNumPackets(1);
        testCase->SetSci1FailureCalls({2});
        testCase->CheckPscchDecodeFailure(1);
        testCase->CheckSci2aDecodeFailure(0);
        testCase->CheckTbDecodeFailure(0);
        testCase->CheckPsschRxSlotCount(2); // First and third transmissions
        testCase->CheckAppRxCount(1);       // RLC discards the duplicate
        AddTestCase(testCase);

        // HARQ-based sidelink RLF detection counts the PSFCH reception
        // occasions of unicast transmissions with no feedback.  With all
        // feedback received, no RLF is indicated even when
        // sl-maxNumConsecutiveDTX is 1.
        testCase = new TestSidelinkHarq("HARQ RLF, unicast, all feedback received");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetSlMaxNumConsecutiveDtx(1);
        testCase->CheckHarqAckCount(10);
        testCase->CheckAppRxCount(10);
        testCase->CheckHarqRlfCount(0);
        AddTestCase(testCase);

        // A NACK is a PSFCH reception, so it does not count as DTX
        testCase = new TestSidelinkHarq("HARQ RLF, unicast, NACK");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        testCase->SetSlMaxNumConsecutiveDtx(1);
        // Manual override of TB error rate (SCI-2A, TB, SCI-2A, TB)
        testCase->SetTblerVector({0, 1, 0, 0});
        testCase->CheckHarqNackCount(1);
        testCase->CheckHarqAckCount(1);
        testCase->CheckAppRxCount(1);
        testCase->CheckHarqRlfCount(0);
        AddTestCase(testCase);

        // The feedback of the first transmission is lost, and that of the
        // retransmission is received; one DTX is below
        // sl-maxNumConsecutiveDTX of 2, and the ACK re-initializes the count
        testCase = new TestSidelinkHarq("HARQ RLF, unicast, one feedback lost, max 2");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        testCase->SetNumPsfchToDrop(1);
        testCase->SetSlMaxNumConsecutiveDtx(2);
        testCase->CheckHarqAckCount(1);
        testCase->CheckAppRxCount(1);
        testCase->CheckHarqRlfCount(0);
        AddTestCase(testCase);

        // As above, but one DTX reaches sl-maxNumConsecutiveDTX of 1
        testCase = new TestSidelinkHarq("HARQ RLF, unicast, one feedback lost, max 1");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        testCase->SetNumPsfchToDrop(1);
        testCase->SetSlMaxNumConsecutiveDtx(1);
        testCase->CheckAppRxCount(1);
        testCase->CheckHarqRlfCount(1);
        AddTestCase(testCase);

        // The feedback of both transmissions of the TB is lost; the two DTX
        // reach sl-maxNumConsecutiveDTX of 2
        testCase = new TestSidelinkHarq("HARQ RLF, unicast, all feedback lost");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        testCase->SetNumPsfchToDrop(std::numeric_limits<uint32_t>::max());
        testCase->SetSlMaxNumConsecutiveDtx(2);
        testCase->CheckHarqPacketBurstCount(2); // One transmission, one HARQ retransmission
        testCase->CheckHarqAckCount(0);
        testCase->CheckAppRxCount(1);
        testCase->CheckHarqRlfCount(1);
        AddTestCase(testCase);

        // HARQ-based RLF detection applies to PC5 unicast links only; a
        // negative-only groupcast occasion with no NACK is not DTX
        testCase = new TestSidelinkHarq("HARQ RLF, groupcast, no feedback");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetDynamic(false);
        testCase->SetNumPackets(1);
        testCase->SetSlMaxNumConsecutiveDtx(1);
        testCase->CheckHarqAckCount(1); // Inferred from no NACK
        testCase->CheckAppRxCount(1);
        testCase->CheckHarqRlfCount(0);
        AddTestCase(testCase);

        // Regression test for reception of the first two blind
        // retransmissions on their scheduled slots.  When an SCI 1 is
        // decoded, the receiving UE PHY saves the future resource
        // assignments that it announces (via the ReTx1 and ReTx2 time gap
        // fields) so that the retransmissions can be received even if their
        // own SCI 1 is lost.  A previous implementation error saved the ReTx2
        // assignment using the ReTx1 time gap, causing two reception
        // attempts on the ReTx1 slot and none on the ReTx2 slot.  The
        // packet may still be delivered through the duplicated attempt on
        // the ReTx1 slot, and the failure counter totals are also
        // unaffected, so the discriminating checks are the two slot-based
        // ones: reception attempts must be observed in three distinct slots
        // (initial transmission, ReTx1, and ReTx2), with no more than one
        // attempt in any slot, although each retransmission is announced
        // both by a prior SCI 1 and by its own.  Five blind transmissions
        // are configured (slMaxTxTransNumPssch) and slMaxNumPerReserve is 3.
        // The SCI 1 of the fourth transmission is failed; the fourth
        // transmission is still received, as the SCI 1 of the second and
        // third transmissions announce it.  The fourth and fifth
        // transmissions find the TB already decoded, so they are not
        // reception attempts.  The trailing 0 values are padding that
        // prevents the error model call sequence from wrapping around.
        testCase = new TestSidelinkHarq("blind retransmission, ReTx2 reception on correct slot");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetPsfchPeriod(0);
        testCase->SetNumPackets(1);
        // Manual override of error rates, in order of attempted decodes:
        // initial tx: (SCI-2A ok, TB fail)
        // ReTx1:      (SCI-2A fail; no TB decode, but the trace TBLER
        //             query consumes the following entry)
        // ReTx2:      (SCI-2A ok, TB ok -> delivered)
        // 4th tx:     (SCI-2A ok; TB already decoded)
        // 5th tx:     (SCI-2A ok; TB already decoded)
        testCase->SetTblerVector({0, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
        testCase->SetSci1FailureCalls({4});
        // This test exercises the explicit SCI-2A error model stage,
        // which is skipped by default
        testCase->SetDisableSci2ErrorModel(false);
        testCase->CheckAppRxCount(1);         // Packet is delivered
        testCase->CheckRxSlDataFrameCount(5); // 1 packet * 1 receiver * 5 transmissions
        testCase->CheckPscchDecodeFailure(1); // SCI 1 of the fourth transmission
        testCase->CheckSci2aDecodeFailure(1); // At the ReTx1 occasion
        testCase->CheckTbDecodeFailure(1);    // At the initial transmission
        testCase->CheckHarqAckCount(0);       // No HARQ feedback in blind mode
        testCase->CheckHarqNackCount(0);
        testCase->CheckPsschRxSlotCount(3);  // Initial, ReTx1, and ReTx2 slots
        testCase->CheckPsschRxPerSlotMax(1); // No duplicated attempt in any slot
        AddTestCase(testCase);

        // Test IPv4 in three simple cases
        testCase = new TestSidelinkHarq("broadcast 2 UE IPv4");
        testCase->SetCastType("broadcast");
        testCase->SetPsfchPeriod(0); // Blind retransmissions
        testCase->SetNumUe(2);
        testCase->SetIpv6(false);
        testCase->CheckAppRxCount(10);  // 10 packets * 1 receivers
        testCase->CheckHarqAckCount(0); // No HARQ feedback for broadcast
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("groupcast 2 UE IPv4");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(2);
        testCase->SetIpv6(false);
        testCase->CheckAppRxCount(10);   // 10 packets * 1 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ ACKs inferred from no NACK
        AddTestCase(testCase);

        testCase = new TestSidelinkHarq("unicast 2 UE IPv4");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(2);
        testCase->SetIpv6(false);
        testCase->CheckAppRxCount(10);   // 10 packets * 1 receivers
        testCase->CheckHarqAckCount(10); // 10 HARQ FB should be received
        AddTestCase(testCase);

        // Two senders send to same UE at same time.  Depending on the
        // scheduler and random variable run number, they may pick the same
        // resource for their transmissions, causing a collision reception
        // failure.  However, PSFCH should not collide, and HARQ should recover
        // failures unless collisions persist on the retransmission.
        // Some values for the below may fail to pass if RngRun is different.
        // For instance, if 1st stage SCI collides, one of the two UEs
        // will likely fail to deliver a packet because loss of SCI-1 will
        // cause loss of associated TBs
        testCase = new TestSidelinkHarqTwoSenders("unicast 3 UE two senders");
        testCase->SetCastType("unicast");
        testCase->SetNumUe(3);
        testCase->SetNumPackets(1);
        testCase->CheckHarqAllocateCount(2); // two senders
        // Each SL data frame will have two receivers at this level of tracing
        testCase->CheckRxSlDataFrameCount(4); //  two senders * two receivers
        testCase->CheckAppRxCount(2);         // 2 packets * 1 receivers
        testCase->CheckHarqAckCount(2);       // 2 HARQ ACK should be received
        AddTestCase(testCase);

        // Repeat with groupcast
        testCase = new TestSidelinkHarqTwoSenders("groupcast 3 UE two senders");
        testCase->SetCastType("groupcast");
        testCase->SetNumUe(3);
        testCase->SetNumPackets(1);
        testCase->CheckHarqAllocateCount(2); // two senders
        // Each SL data frame will have two receivers at this level of tracing
        // This test can have two outcomes.  If the two senders cause feedback
        // to be generated at the same time, all attempts to receive PSFCH
        // will fail due to half-duplex considerations, and there will be 5
        // retransmissions for a total of 10 transmissions.  If the feedback
        // is generated at different times, 4 received frames should be observed.
        // testCase->CheckRxSlDataFrameCount (4); //  two senders * two receivers
        testCase->CheckAppRxCount(4);   // 2 packets * 2 receivers
        testCase->CheckHarqAckCount(2); // 1 ACK per sender, inferred from no NACK
        AddTestCase(testCase);

        // Repeat with broadcast
        testCase = new TestSidelinkHarqTwoSenders("broadcast 3 UE two senders");
        testCase->SetCastType("broadcast");
        testCase->SetNumUe(3);
        testCase->SetPsfchPeriod(0); // Blind retransmissions
        testCase->SetNumPackets(1);
        testCase->CheckHarqAllocateCount(2); // two senders
        testCase->CheckAppRxCount(4);        // 2 packets * 2 receivers
        testCase->CheckHarqAckCount(0);      // No HARQ feedback for broadcast
        AddTestCase(testCase);

        // One final specialized test of PSFCH assignment to SL slots
        AddTestCase(new TestSidelinkHarqHasPsfch("PSFCH assignment to SL slots"), Duration::QUICK);
        AddTestCase(new TestSidelinkNdi("sidelink NDI toggle and process state"), Duration::QUICK);
    }
};

static TestSidelinkHarqSuite testSidelinkHarqSuite; //!< sidelink HARQ test suite

} // namespace test
} // namespace ns3
