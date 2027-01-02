// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#define NS_LOG_APPEND_CONTEXT                                                                      \
    do                                                                                             \
    {                                                                                              \
        std::clog << " [ CellId " << GetCellId() << ", bwpId " << GetBwpId() << ", rnti "          \
                  << m_rnti << "] ";                                                               \
    } while (false);

#include "nr-ue-mac.h"

#include "nr-control-messages.h"
#include "nr-mac-header-fs-ul.h"
#include "nr-mac-header-vs.h"
#include "nr-mac-short-bsr-ce.h"
#include "nr-phy-sap.h"
#include "nr-radio-bearer-tag.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/nstime.h"
#include "ns3/random-variable-stream.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <array>
#include <limits>
#include <utility>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrUeMac");
NS_OBJECT_ENSURE_REGISTERED(NrUeMac);

namespace
{
/// Bytes of the C-RNTI MAC CE (1 B fixed-size subheader LCID 58 + 2 B 16-bit C-RNTI,
/// 3GPP TS 38.321 Sec. 6.1.3.2)
constexpr uint32_t CRNTI_CE_BYTES = 3;
/// Bytes of the SHORT_BSR MAC CE, including its subheader, appended to every UL TB
constexpr uint32_t SHORT_BSR_BYTES = 5;
/// Minimum TxOpportunity bytes that RLC AM can use
constexpr uint32_t RLC_AM_MIN_TXOP_BYTES = 7;
/// Minimum truncated STATUS PDU TxOpportunity bytes (3GPP TS 38.322 Sec. 5.3.4: 6 B fixed
/// STATUS header + 3 B for one NACK entry; also above legacy 4 B NrRlcAm STATUS)
constexpr uint32_t RLC_AM_MIN_TRUNCATED_STATUS_BYTES = 9;

/**
 * @param pduBytes Size of a MAC SDU.
 * @return Bytes of the MAC subheader that carries it.
 */
uint32_t
MacSubheaderBytes(uint32_t pduBytes)
{
    NrMacHeaderVs header;
    // Any size beyond the 16-bit L field needs the same, largest, subheader.
    header.SetSize(std::min<uint32_t>(pduBytes, std::numeric_limits<uint16_t>::max()));
    return header.GetSerializedSize();
}

/**
 * @param wanted Bytes the RLC entity would like to send.
 * @param room Bytes available for the sub-PDU, subheader included.
 * @return Largest TxOpportunity, at most @p wanted, whose sub-PDU fits in @p room.
 */
uint32_t
TxOppFitting(uint32_t wanted, uint32_t room)
{
    // Variable-size MAC subheader (3GPP TS 38.321 Sec. 6.2.1): 2 B for payload <= 127 B,
    // 3 B for payload >= 128 B (130 B room fits at most 127 B + 2 B = 129 B because
    // 128 B requires a 3 B subheader = 131 B).
    uint32_t maxFit = 0;
    if (room > 2)
    {
        if (room <= 129)
        {
            maxFit = room - 2;
        }
        else if (room == 130)
        {
            maxFit = 127;
        }
        else
        {
            maxFit = room - 3;
        }
    }
    return std::min(wanted, maxFit);
}

/**
 * @return Bytes of the smallest data sub-PDU: the minimum RLC AM TxOpportunity and its subheader.
 */
uint32_t
MinDataSubPduBytes()
{
    return RLC_AM_MIN_TXOP_BYTES + MacSubheaderBytes(RLC_AM_MIN_TXOP_BYTES);
}
} // namespace

uint8_t NrUeMac::g_raPreambleId = 0;

///////////////////////////////////////////////////////////
// SAP forwarders
///////////////////////////////////////////////////////////

class UeMemberNrUeCmacSapProvider : public NrUeCmacSapProvider
{
  public:
    UeMemberNrUeCmacSapProvider(NrUeMac* mac);

    // inherited from NrUeCmacSapProvider
    void ConfigureRach(RachConfig rc) override;
    void StartContentionBasedRandomAccessProcedure() override;
    void StartNonContentionBasedRandomAccessProcedure(uint16_t rnti,
                                                      uint8_t preambleId,
                                                      uint8_t prachMask) override;
    void AddLc(uint8_t lcId,
               NrUeCmacSapProvider::LogicalChannelConfig lcConfig,
               NrMacSapUser* msu) override;
    void RemoveLc(uint8_t lcId) override;
    void Reset() override;
    void SetRnti(uint16_t rnti) override;
    void NotifyConnectionSuccessful() override;
    void SetImsi(uint64_t imsi) override;
    void RegisterToGnb(uint16_t cellId) override;
    void SetNumHarqProcess(uint8_t numHarqProcess) override;

  private:
    NrUeMac* m_mac;
};

UeMemberNrUeCmacSapProvider::UeMemberNrUeCmacSapProvider(NrUeMac* mac)
    : m_mac(mac)
{
}

void
UeMemberNrUeCmacSapProvider::ConfigureRach(RachConfig rc)
{
    m_mac->DoConfigureRach(rc);
}

void
UeMemberNrUeCmacSapProvider::StartContentionBasedRandomAccessProcedure()
{
    m_mac->DoStartContentionBasedRandomAccessProcedure();
}

void
UeMemberNrUeCmacSapProvider::StartNonContentionBasedRandomAccessProcedure(uint16_t rnti,
                                                                          uint8_t preambleId,
                                                                          uint8_t prachMask)
{
    m_mac->DoStartNonContentionBasedRandomAccessProcedure(rnti, preambleId, prachMask);
}

void
UeMemberNrUeCmacSapProvider::AddLc(uint8_t lcId, LogicalChannelConfig lcConfig, NrMacSapUser* msu)
{
    m_mac->AddLc(lcId, lcConfig, msu);
}

void
UeMemberNrUeCmacSapProvider::RemoveLc(uint8_t lcid)
{
    m_mac->DoRemoveLc(lcid);
}

void
UeMemberNrUeCmacSapProvider::Reset()
{
    m_mac->DoReset();
}

void
UeMemberNrUeCmacSapProvider::SetRnti(uint16_t rnti)
{
    m_mac->SetRnti(rnti);
}

void
UeMemberNrUeCmacSapProvider::NotifyConnectionSuccessful()
{
    m_mac->DoNotifyConnectionSuccessful();
}

void
UeMemberNrUeCmacSapProvider::SetImsi(uint64_t imsi)
{
    m_mac->DoSetImsi(imsi);
}

void
UeMemberNrUeCmacSapProvider::RegisterToGnb(uint16_t cellId)
{
    m_mac->m_phySapProvider->RegisterToGnb(cellId);
}

void
UeMemberNrUeCmacSapProvider::SetNumHarqProcess(uint8_t numHarqProcess)
{
    m_mac->SetNumHarqProcess(numHarqProcess);
}

class UeMemberNrMacSapProvider : public NrMacSapProvider
{
  public:
    UeMemberNrMacSapProvider(NrUeMac* mac);

    // inherited from NrMacSapProvider
    void TransmitPdu(TransmitPduParameters params) override;
    void BufferStatusReport(BufferStatusReportParameters params) override;

  private:
    NrUeMac* m_mac;
};

UeMemberNrMacSapProvider::UeMemberNrMacSapProvider(NrUeMac* mac)
    : m_mac(mac)
{
}

void
UeMemberNrMacSapProvider::TransmitPdu(TransmitPduParameters params)
{
    m_mac->DoTransmitPdu(params);
}

void
UeMemberNrMacSapProvider::BufferStatusReport(BufferStatusReportParameters params)
{
    m_mac->DoTransmitBufferStatusReport(params);
}

class NrUePhySapUser;

class MacUeMemberPhySapUser : public NrUePhySapUser
{
  public:
    MacUeMemberPhySapUser(NrUeMac* mac);

    void ReceivePhyPdu(Ptr<Packet> p) override;

    void ReceiveControlMessage(Ptr<NrControlMessage> msg) override;

    void SlotIndication(SfnSf sfn) override;

    // virtual void NotifyHarqDeliveryFailure (uint8_t harqId);

    uint8_t GetNumHarqProcess() const override;

    bool IsRaResponseWindowOpen() const override;

  private:
    NrUeMac* m_mac;
};

MacUeMemberPhySapUser::MacUeMemberPhySapUser(NrUeMac* mac)
    : m_mac(mac)
{
}

void
MacUeMemberPhySapUser::ReceivePhyPdu(Ptr<Packet> p)
{
    m_mac->DoReceivePhyPdu(p);
}

void
MacUeMemberPhySapUser::ReceiveControlMessage(Ptr<NrControlMessage> msg)
{
    m_mac->DoReceiveControlMessage(msg);
}

void
MacUeMemberPhySapUser::SlotIndication(SfnSf sfn)
{
    m_mac->DoSlotIndication(sfn);
}

uint8_t
MacUeMemberPhySapUser::GetNumHarqProcess() const
{
    return m_mac->GetNumHarqProcess();
}

bool
MacUeMemberPhySapUser::IsRaResponseWindowOpen() const
{
    return m_mac->IsRaResponseWindowOpen();
}

//-----------------------------------------------------------------------

TypeId
NrUeMac::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrUeMac")
            .SetParent<Object>()
            .AddConstructor<NrUeMac>()
            .AddAttribute(
                "NumHarqProcess",
                "Number of concurrent stop-and-wait Hybrid ARQ processes per user",
                UintegerValue(16),
                MakeUintegerAccessor(&NrUeMac::SetNumHarqProcess, &NrUeMac::GetNumHarqProcess),
                MakeUintegerChecker<uint8_t>())
            .AddAttribute("SrProhibitTimer",
                          "Minimum time between two transmissions of the scheduling request "
                          "(sr-ProhibitTimer of 3GPP TS 38.331). While the timer is running the "
                          "pending scheduling request is not transmitted, but it stays pending "
                          "and is sent on the first occasion after the timer expires. Set to zero "
                          "to transmit the scheduling request on every occasion.",
                          TimeValue(MilliSeconds(10)),
                          MakeTimeAccessor(&NrUeMac::m_srProhibitTimer),
                          MakeTimeChecker())
            .AddAttribute("SrTransMax",
                          "Maximum number of transmissions of a pending scheduling request "
                          "(sr-TransMax of 3GPP TS 38.331). Once that many go unanswered the "
                          "request is cancelled and a random access procedure is started to get "
                          "uplink resources instead.",
                          UintegerValue(64),
                          MakeUintegerAccessor(&NrUeMac::m_srTransMax),
                          MakeUintegerChecker<uint32_t>(1))
            .AddAttribute("UseRealisticRachContention",
                          "If true, contention-based RA uses the uniformly selected preamble in "
                          "[0, numberOfRaPreambles - 1] instead of overwriting with the legacy "
                          "monotonic collision-avoidance counter.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrUeMac::m_useRealisticRachContention),
                          MakeBooleanChecker())
            .AddAttribute("EnableMsg4ContentionResolution",
                          "If true, run TS 38.321 ra-ContentionResolutionTimer after Msg3 TX and "
                          "retry RACH if Msg4 is not received within timer + NTN RTT offset.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NrUeMac::m_enableMsg4ContentionResolution),
                          MakeBooleanChecker())
            .AddAttribute("RaContentionResolutionTimer",
                          "TS 38.321 ra-ContentionResolutionTimer duration.",
                          TimeValue(MilliSeconds(64)),
                          MakeTimeAccessor(&NrUeMac::m_raContentionResolutionTimer),
                          MakeTimeChecker())
            .AddTraceSource("UeMacRxedCtrlMsgsTrace",
                            "Ue MAC Control Messages Traces.",
                            MakeTraceSourceAccessor(&NrUeMac::m_macRxedCtrlMsgsTrace),
                            "ns3::NrMacRxTrace::RxedUeMacCtrlMsgsTracedCallback")
            .AddTraceSource("UeMacTxedCtrlMsgsTrace",
                            "Ue MAC Control Messages Traces.",
                            MakeTraceSourceAccessor(&NrUeMac::m_macTxedCtrlMsgsTrace),
                            "ns3::NrMacRxTrace::TxedUeMacCtrlMsgsTracedCallback")
            .AddTraceSource("RaResponseTimeout",
                            "Trace fired upon RA response timeout",
                            MakeTraceSourceAccessor(&NrUeMac::m_raResponseTimeoutTrace),
                            "ns3::NrUeMac::RaResponseTimeoutTracedCallback")
            .AddTraceSource("UeMacStateMachineTrace",
                            "UE MAC state machine trace",
                            MakeTraceSourceAccessor(&NrUeMac::m_macUeStateMachine),
                            "ns3::NrUeMac::UeMacStateMachineTracedCallback");
    return tid;
}

NrUeMac::NrUeMac()
    : Object()
{
    NS_LOG_FUNCTION(this);
    m_cmacSapProvider = new UeMemberNrUeCmacSapProvider(this);
    m_macSapProvider = new UeMemberNrMacSapProvider(this);
    m_phySapUser = new MacUeMemberPhySapUser(this);
    m_raPreambleUniformVariable = CreateObject<UniformRandomVariable>();
}

NrUeMac::~NrUeMac()
{
}

void
NrUeMac::DoDispose()
{
    m_startWaitingForRaResponseEvent.Cancel();
    m_noRaResponseReceivedEvent.Cancel();
    m_raContentionResolutionEvent.Cancel();
    m_miUlHarqProcessesPacket.clear();
    m_miUlHarqProcessesPacketTimer.clear();
    m_ulHarqLastNdi.clear();
    m_ulBsrReceived.clear();
    m_lcInfoMap.clear();
    m_raPreambleUniformVariable = nullptr;
    delete m_macSapProvider;
    delete m_cmacSapProvider;
    delete m_phySapUser;
}

void
NrUeMac::SetRnti(uint16_t rnti)
{
    NS_LOG_FUNCTION(this);
    m_rnti = rnti;
}

void
NrUeMac::DoNotifyConnectionSuccessful()
{
    NS_LOG_FUNCTION(this);
    m_raContentionResolutionEvent.Cancel();
    m_preambleTransmissionCounter = 0;
    m_raForSrFallback = false;
    m_phySapProvider->NotifyConnectionSuccessful();
    if (!IsRandomAccessOngoing() && m_rnti != 0 && m_rnti != std::numeric_limits<uint16_t>::max() &&
        m_srState == INACTIVE && GetTotalBufSize() > 0)
    {
        m_srState = TO_SEND;
        m_srCounter = 0;
        m_lastSrSent = Time::Min();
    }
}

void
NrUeMac::DoSetImsi(uint64_t imsi)
{
    NS_LOG_FUNCTION(this);
    m_imsi = imsi;
}

uint16_t
NrUeMac::GetBwpId() const
{
    if (m_phySapProvider)
    {
        return m_phySapProvider->GetBwpId();
    }
    else
    {
        return UINT16_MAX;
    }
}

uint16_t
NrUeMac::GetCellId() const
{
    if (m_phySapProvider)
    {
        return m_phySapProvider->GetCellId();
    }
    else
    {
        return UINT16_MAX;
    }
}

uint16_t
NrUeMac::GetRnti() const
{
    return m_rnti;
}

uint64_t
NrUeMac::GetImsi() const
{
    return m_imsi;
}

void
NrUeMac::SetCurrentSlot(const SfnSf& sfn)
{
    m_currentSlot = sfn;
}

uint32_t
NrUeMac::GetTotalBufSize() const
{
    uint32_t ret = 0;
    for (const auto& it : m_ulBsrReceived)
    {
        ret += (it.second.txQueueSize + it.second.retxQueueSize + it.second.statusPduSize);
    }
    return ret;
}

void
NrUeMac::SetNumHarqProcess(uint8_t numHarqProcess)
{
    m_numHarqProcess = numHarqProcess;

    m_miUlHarqProcessesPacket.resize(GetNumHarqProcess());
    m_miUlHarqProcessesPacketTimer.resize(GetNumHarqProcess(), 0);
    for (auto it = m_ulHarqLastNdi.begin(); it != m_ulHarqLastNdi.end();)
    {
        if (it->first >= m_numHarqProcess)
        {
            it = m_ulHarqLastNdi.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void
NrUeMac::EnsureUlHarqProcessCapacity(uint8_t harqProcessId)
{
    const std::size_t requiredSize = static_cast<std::size_t>(harqProcessId) + 1u;
    if (requiredSize > m_miUlHarqProcessesPacket.size())
    {
        m_miUlHarqProcessesPacket.resize(requiredSize);
    }
    if (requiredSize > m_miUlHarqProcessesPacketTimer.size())
    {
        m_miUlHarqProcessesPacketTimer.resize(requiredSize, 0);
    }
}

/**
 * @return number of HARQ processes
 */
uint8_t
NrUeMac::GetNumHarqProcess() const
{
    return m_numHarqProcess;
}

// forwarded from MAC SAP
void
NrUeMac::DoTransmitPdu(NrMacSapProvider::TransmitPduParameters params)
{
    NS_LOG_FUNCTION(this);
    if (m_ulDci == nullptr)
    {
        NS_LOG_WARN("Null DCI received for transmission.");
        return;
    }
    if (m_rnti == 0 || m_lcInfoMap.find(params.lcid) == m_lcInfoMap.end())
    {
        NS_LOG_WARN("Dropping TransmitPdu for unconfigured or reset LCID "
                    << static_cast<uint32_t>(params.lcid) << " (RNTI " << m_rnti << ")");
        return;
    }
    NS_ASSERT(m_ulDci);
    NS_ASSERT(m_ulDci->m_harqProcess == params.harqProcessId);
    EnsureUlHarqProcessCapacity(params.harqProcessId);

    m_miUlHarqProcessesPacket.at(params.harqProcessId).m_lcidList.push_back(params.lcid);

    NrMacHeaderVs header;
    header.SetLcId(params.lcid);
    header.SetSize(params.pdu->GetSize());

    params.pdu->AddHeader(header);

    NrRadioBearerTag bearerTag(params.rnti, params.lcid, 0);
    params.pdu->AddPacketTag(bearerTag);

    if (!m_miUlHarqProcessesPacket.at(params.harqProcessId).m_pktBurst)
    {
        m_miUlHarqProcessesPacket.at(params.harqProcessId).m_pktBurst = CreateObject<PacketBurst>();
    }
    m_miUlHarqProcessesPacket.at(params.harqProcessId).m_pktBurst->AddPacket(params.pdu);
    const uint8_t harqTimer = std::max<uint8_t>(
        GetNumHarqProcess(),
        static_cast<uint8_t>(std::min<std::size_t>(m_miUlHarqProcessesPacket.size(),
                                                   std::numeric_limits<uint8_t>::max())));
    m_miUlHarqProcessesPacketTimer.at(params.harqProcessId) = harqTimer;

    m_ulDciTotalUsed += params.pdu->GetSize();

    NS_ASSERT_MSG(m_ulDciTotalUsed <= m_ulDci->m_tbSize,
                  "We used more data than the DCI allowed us.");

    m_phySapProvider->SendMacPdu(params.pdu, m_ulDciSfnsf, m_ulDci->m_symStart, m_ulDci->m_rnti);
}

void
NrUeMac::DoTransmitBufferStatusReport(NrMacSapProvider::BufferStatusReportParameters params)
{
    NS_LOG_FUNCTION(this << static_cast<uint32_t>(params.lcid));

    // The RLC entity of a logical channel that the MAC has dropped (handover, or the
    // DoReset() that precedes a re-establishment) keeps the SAP it was given and can still
    // report a buffer status. Such a report can never be served, because no NrMacSapUser is
    // left to receive the transmission opportunity, and recording it would leave an LCID in
    // m_ulBsrReceived that SendNewStatusData(), SendRetxData() and SendTxData() go on to look
    // up in m_lcInfoMap.
    if (m_lcInfoMap.find(params.lcid) == m_lcInfoMap.end())
    {
        NS_LOG_WARN("Discarding the BSR of LCID " << static_cast<uint32_t>(params.lcid)
                                                  << ", which is not configured in this MAC");
        return;
    }

    auto it = m_ulBsrReceived.find(params.lcid);

    NS_LOG_INFO("Received BSR for LC Id" << static_cast<uint32_t>(params.lcid));

    if (it != m_ulBsrReceived.end())
    {
        // update entry
        (*it).second = params;
    }
    else
    {
        it = m_ulBsrReceived.insert(std::make_pair(params.lcid, params)).first;
    }

    // Re-arm the SR whenever new buffer status arrives while backlogged, as the UE keeps
    // requesting resources while a BSR is pending and no UL-SCH resources are available
    // (3GPP TS 38.321, clauses 5.4.4 and 5.4.5). Suppress PUCCH SR arming while an RA procedure
    // is already ongoing (clause 5.1.1 / 5.4.4) so BSR updates during an in-flight NTN RTT
    // update m_ulBsrReceived without launching an overlapping fallback RACH. Gate both INACTIVE
    // and ACTIVE on GetTotalBufSize() > 0 so an all-zero BSR updates m_ulBsrReceived without
    // waking an INACTIVE MAC into sending a spurious SR.
    if (!IsRandomAccessOngoing() && GetTotalBufSize() > 0 &&
        (m_srState == INACTIVE || m_srState == ACTIVE))
    {
        if (m_srState == INACTIVE)
        {
            // A scheduling request is triggered while no other one is pending, so the count of
            // its transmissions starts over (3GPP TS 38.321, clause 5.4.4).
            m_srCounter = 0;
            NS_LOG_INFO("m_srState = INACTIVE -> TO_SEND, bufSize " << GetTotalBufSize());
            m_macUeStateMachine(m_imsi,
                                m_currentSlot,
                                GetCellId(),
                                m_rnti,
                                GetBwpId(),
                                m_srState,
                                m_ulBsrReceived,
                                1,
                                "DoTransmitBufferStatusReport");
        }
        else
        {
            NS_LOG_INFO("m_srState = ACTIVE (BSR Timer expired) -> TO_SEND, bufSize "
                        << GetTotalBufSize());
            m_macUeStateMachine(m_imsi,
                                m_currentSlot,
                                GetCellId(),
                                m_rnti,
                                GetBwpId(),
                                m_srState,
                                m_ulBsrReceived,
                                0,
                                "DoTransmitBufferStatusReport");
        }
        m_srState = TO_SEND;
    }
}

void
NrUeMac::SendCrntiMacCe(const SfnSf& dataSfn, uint8_t symStart)
{
    NS_LOG_FUNCTION(this);

    if (m_rnti == 0 || m_rnti == std::numeric_limits<uint16_t>::max() || m_ulDci == nullptr)
    {
        NS_LOG_WARN("Cannot send C-RNTI MAC CE without valid active C-RNTI and UL grant");
        return;
    }

    // 3GPP TS 38.321 Sec. 6.1.3.2: 1-byte fixed-size UL MAC subheader (LCID 58) followed by
    // the 16-bit active C-RNTI in network byte order (big-endian).
    const uint8_t crntiBytes[2] = {static_cast<uint8_t>((m_rnti >> 8) & 0xFFu),
                                   static_cast<uint8_t>(m_rnti & 0xFFu)};
    Ptr<Packet> p = Create<Packet>(crntiBytes, sizeof(crntiBytes));

    NrMacHeaderFsUl header;
    header.SetLcId(NrMacHeaderFsUl::C_RNTI);
    p->AddHeader(header);

    // Tag with m_ulDci->m_rnti (T-C-RNTI on Msg3) so NrSpectrumPhy matches the expected Msg3
    // TB while the MAC CE payload identifies the active C-RNTI m_rnti to NrGnbMac.
    NrRadioBearerTag bearerTag(m_ulDci->m_rnti, NrMacHeaderFsUl::C_RNTI, 0);
    p->AddPacketTag(bearerTag);

    m_ulDciTotalUsed += p->GetSize();
    NS_ASSERT_MSG(m_ulDciTotalUsed <= m_ulDci->m_tbSize,
                  "We used more data than the DCI allowed us.");

    m_phySapProvider->SendMacPdu(p, dataSfn, symStart, m_ulDci->m_rnti);
}

void
NrUeMac::SendBufferStatusReport(const SfnSf& dataSfn, uint8_t symStart, bool isNewTx)
{
    NS_LOG_FUNCTION(this);

    if (m_rnti == 0)
    {
        NS_LOG_INFO("MAC not initialized, BSR deferred");
        return;
    }

    // Every UL TB carries a SHORT_BSR, all zero when nothing is buffered: it is then the
    // padding BSR of 3GPP TS 38.321, clause 5.4.5, and no TB is left empty.
    MacCeElement bsr = MacCeElement();
    bsr.m_rnti = m_rnti;
    bsr.m_macCeType = MacCeElement::BSR;

    // BSR is reported for each LCG
    std::unordered_map<uint8_t, NrMacSapProvider::BufferStatusReportParameters>::iterator it;
    std::vector<uint32_t> queue(4, 0); // one value per each of the 4 LCGs, initialized to 0
    for (it = m_ulBsrReceived.begin(); it != m_ulBsrReceived.end(); it++)
    {
        uint8_t lcid = it->first;
        std::unordered_map<uint8_t, LcInfo>::iterator lcInfoMapIt;
        lcInfoMapIt = m_lcInfoMap.find(lcid);
        NS_ASSERT(lcInfoMapIt != m_lcInfoMap.end());
        NS_ASSERT_MSG((lcid != 0) ||
                          (((*it).second.txQueueSize == 0) && ((*it).second.retxQueueSize == 0) &&
                           ((*it).second.statusPduSize == 0)),
                      "BSR should not be used for LCID 0");
        uint8_t lcg = lcInfoMapIt->second.lcConfig.logicalChannelGroup;
        queue.at(lcg) +=
            ((*it).second.txQueueSize + (*it).second.retxQueueSize + (*it).second.statusPduSize);

        // Each non-empty queue goes out in a sub-PDU whose subheader depends on its size.
        using QueueBytes = std::pair<const char*, uint32_t>;
        for (const auto& [kind, bytes] : {QueueBytes{"TX", (*it).second.txQueueSize},
                                          QueueBytes{"RETX", (*it).second.retxQueueSize},
                                          QueueBytes{"STATUS", (*it).second.statusPduSize}})
        {
            if (bytes == 0)
            {
                continue;
            }
            NS_LOG_DEBUG("Adding " << MacSubheaderBytes(bytes) << " bytes for " << kind
                                   << " subheader for LCID:" << +lcid);
            queue.at(lcg) += MacSubheaderBytes(bytes);
        }
    }

    // The next TB carries one SHORT_BSR, whatever the number of LCs and LCGs with data.
    auto firstActiveLcg =
        std::find_if(queue.begin(), queue.end(), [](uint32_t bytes) { return bytes > 0; });
    if (firstActiveLcg != queue.end())
    {
        NS_LOG_DEBUG("Adding " << SHORT_BSR_BYTES << " bytes for SHORT_BSR to LCG "
                               << std::distance(queue.begin(), firstActiveLcg));
        *firstActiveLcg += SHORT_BSR_BYTES;
    }

    NS_LOG_INFO("Sending BSR with this info for the LCG: "
                << queue.at(0) << " " << queue.at(1) << " " << queue.at(2) << " " << queue.at(3));
    // FF API says that all 4 LCGs are always present
    bsr.m_macCeValue.m_bufferStatus.push_back(NrMacShortBsrCe::FromBytesToLevel(queue.at(0)));
    bsr.m_macCeValue.m_bufferStatus.push_back(NrMacShortBsrCe::FromBytesToLevel(queue.at(1)));
    bsr.m_macCeValue.m_bufferStatus.push_back(NrMacShortBsrCe::FromBytesToLevel(queue.at(2)));
    bsr.m_macCeValue.m_bufferStatus.push_back(NrMacShortBsrCe::FromBytesToLevel(queue.at(3)));

    // create the message. It is used only for tracing, but we don't send it...
    Ptr<NrBsrMessage> msg = Create<NrBsrMessage>();
    msg->SetSourceBwpArfcn(m_phySapProvider->GetArfcn());
    msg->SetBsr(bsr);

    m_macTxedCtrlMsgsTrace(m_imsi, m_currentSlot, GetCellId(), bsr.m_rnti, GetBwpId(), msg);

    // Here we send the real SHORT_BSR, as a subpdu.
    Ptr<Packet> p = Create<Packet>();

    // Please note that the levels are defined from the standard. In this case,
    // we have 5 bit available, so use such standard levels. In the future,
    // when LONG BSR will be implemented, this have to change.
    NrMacShortBsrCe header;
    header.m_bufferSizeLevel_0 = NrMacShortBsrCe::FromBytesToLevel(queue.at(0));
    header.m_bufferSizeLevel_1 = NrMacShortBsrCe::FromBytesToLevel(queue.at(1));
    header.m_bufferSizeLevel_2 = NrMacShortBsrCe::FromBytesToLevel(queue.at(2));
    header.m_bufferSizeLevel_3 = NrMacShortBsrCe::FromBytesToLevel(queue.at(3));

    p->AddHeader(header);

    NrRadioBearerTag bearerTag(m_ulDci->m_rnti, NrMacHeaderFsUl::SHORT_BSR, 0);
    p->AddPacketTag(bearerTag);

    m_ulDciTotalUsed += p->GetSize();
    NS_ASSERT_MSG(m_ulDciTotalUsed <= m_ulDci->m_tbSize,
                  "We used more data than the DCI allowed us.");

    m_phySapProvider->SendMacPdu(p, dataSfn, symStart, m_ulDci->m_rnti);

    // The transmitted MAC PDU carries the buffer status, so the pending scheduling requests are
    // cancelled and their sr-ProhibitTimer is stopped (3GPP TS 38.321, clause 5.4.4). The gNB now
    // knows what the UE has, so the transmissions spent asking for this grant no longer count
    // against sr-TransMax: only requests that go unanswered do.
    m_srCounter = 0;
    m_lastSrSent = Time::Min();

    m_macUeStateMachine(m_imsi,
                        m_currentSlot,
                        GetCellId(),
                        m_rnti,
                        GetBwpId(),
                        m_srState,
                        m_ulBsrReceived,
                        isNewTx ? 1 : 0,
                        "SendBufferStatusReport");
}

void
NrUeMac::SetUeCmacSapUser(NrUeCmacSapUser* s)
{
    m_cmacSapUser = s;
}

NrUeCmacSapProvider*
NrUeMac::GetUeCmacSapProvider()
{
    return m_cmacSapProvider;
}

void
NrUeMac::RefreshHarqProcessesPacketBuffer()
{
    NS_LOG_FUNCTION(this);

    const std::size_t harqCount =
        std::min(m_miUlHarqProcessesPacketTimer.size(), m_miUlHarqProcessesPacket.size());
    for (std::size_t i = 0; i < harqCount; i++)
    {
        if (m_miUlHarqProcessesPacketTimer.at(i) == 0 && m_miUlHarqProcessesPacket.at(i).m_pktBurst)
        {
            if (m_miUlHarqProcessesPacket.at(i).m_pktBurst->GetSize() > 0)
            {
                // timer expired: drop packets in buffer for this process
                NS_LOG_INFO("HARQ Proc Id " << i << " packets buffer expired");
                m_miUlHarqProcessesPacket.at(i).m_pktBurst = nullptr;
                m_miUlHarqProcessesPacket.at(i).m_lcidList.clear();
            }
        }
        else
        {
            // m_miUlHarqProcessesPacketTimer.at (i)--;  // ignore HARQ timeout
        }
    }
}

void
NrUeMac::FlushUlHarqBuffers()
{
    NS_LOG_FUNCTION(this);
    for (auto& harqProc : m_miUlHarqProcessesPacket)
    {
        harqProc.m_pktBurst = nullptr;
        harqProc.m_lcidList.clear();
    }
    std::fill(m_miUlHarqProcessesPacketTimer.begin(), m_miUlHarqProcessesPacketTimer.end(), 0);
    m_ulHarqLastNdi.clear();
}

void
NrUeMac::DoSlotIndication(const SfnSf& sfn)
{
    NS_LOG_FUNCTION(this);
    m_currentSlot = sfn;
    NS_LOG_INFO("Slot " << m_currentSlot);

    RefreshHarqProcessesPacketBuffer();

    // 3GPP TS 38.321 Sec. 5.1.1 / Sec. 5.4.4: only one RA procedure may be ongoing at any time;
    // suppress PUCCH SR transmissions and overlapping sr-TransMax fallback RACH restarts while
    // an RA procedure is in progress.
    if (IsRandomAccessOngoing())
    {
        return;
    }

    // A pending scheduling request is transmitted on the first occasion on which
    // sr-ProhibitTimer is not running (3GPP TS 38.321, clause 5.4.4). While the timer runs the
    // request stays pending, so a backlogged UE asks again as soon as it is allowed to, without
    // repeating the request on every slot.
    if (m_srState == TO_SEND && GetTotalBufSize() == 0)
    {
        // All buffered UL data drained (e.g., positive STATUS ACK cleared UL RETX) before SR
        // transmission: cancel the pending SR (3GPP TS 38.321, clause 5.4.4).
        m_srState = INACTIVE;
        m_srCounter = 0;
        m_lastSrSent = Time::Min();
    }
    else if (m_srState == TO_SEND &&
             (m_lastSrSent == Time::Min() || Simulator::Now() - m_lastSrSent >= m_srProhibitTimer))
    {
        if (m_srCounter < m_srTransMax)
        {
            NS_LOG_INFO("Sending SR to PHY in slot " << sfn << ", transmission " << m_srCounter + 1
                                                     << " of " << m_srTransMax);
            SendSR();
            m_srCounter++;
            m_lastSrSent = Simulator::Now();
            m_srState = ACTIVE;
            NS_LOG_INFO("m_srState = TO_SEND -> ACTIVE");
            m_macUeStateMachine(m_imsi,
                                m_currentSlot,
                                GetCellId(),
                                m_rnti,
                                GetBwpId(),
                                m_srState,
                                m_ulBsrReceived,
                                1,
                                "DoSlotIndication");
        }
        else
        {
            // sr-TransMax transmissions went unanswered, so the scheduling request procedure is
            // abandoned: the pending requests are cancelled and a random access procedure is
            // started to get uplink resources instead (3GPP TS 38.321, clause 5.4.4).
            NS_LOG_WARN("Reached sr-TransMax ("
                        << m_srTransMax
                        << ") scheduling requests without a grant, falling back to random access");
            m_srState = INACTIVE;
            m_srCounter = 0;
            m_lastSrSent = Time::Min();
            m_macUeStateMachine(m_imsi,
                                m_currentSlot,
                                GetCellId(),
                                m_rnti,
                                GetBwpId(),
                                m_srState,
                                m_ulBsrReceived,
                                0,
                                "DoSlotIndication");

            if (m_rachConfigured)
            {
                m_raForSrFallback =
                    (m_rnti != 0 && m_rnti != std::numeric_limits<uint16_t>::max());
                m_preambleTransmissionCounter = 0;
                RandomlySelectAndSendRaPreamble();
            }
            else
            {
                NS_LOG_WARN("RACH is not configured, cannot fall back to random access");
            }
        }
    }

    // Feedback missing
}

void
NrUeMac::SendSR() const
{
    NS_LOG_FUNCTION(this);

    if (m_rnti == 0)
    {
        NS_LOG_INFO("MAC not initialized, SR deferred");
        return;
    }

    // create the SR to send to the gNB
    Ptr<NrSRMessage> msg = Create<NrSRMessage>();
    msg->SetSourceBwpArfcn(m_phySapProvider->GetArfcn());
    msg->SetRNTI(m_rnti);

    m_macTxedCtrlMsgsTrace(m_imsi, m_currentSlot, GetCellId(), m_rnti, GetBwpId(), msg);
    m_phySapProvider->SendControlMessage(msg);
}

void
NrUeMac::DoReceivePhyPdu(Ptr<Packet> p)
{
    NS_LOG_FUNCTION(this);

    NrRadioBearerTag tag;
    p->RemovePacketTag(tag);

    if (tag.GetRnti() != m_rnti) // Packet is for another user
    {
        NS_LOG_WARN("Packet is for another user. RNTI does not correspond.");
        return;
    }

    if (!m_raForSrFallback && m_raContentionResolutionEvent.IsPending())
    {
        m_raContentionResolutionEvent.Cancel();
        m_preambleTransmissionCounter = 0;
        if (!IsRandomAccessOngoing() && m_rnti != 0 &&
            m_rnti != std::numeric_limits<uint16_t>::max() && m_srState == INACTIVE &&
            GetTotalBufSize() > 0)
        {
            m_srState = TO_SEND;
            m_srCounter = 0;
            m_lastSrSent = Time::Min();
        }
    }

    NrMacHeaderVs header;
    p->RemoveHeader(header);

    NrMacSapUser::ReceivePduParameters rxParams;
    rxParams.p = p;
    rxParams.rnti = m_rnti;
    rxParams.lcid = header.GetLcId();

    auto it = m_lcInfoMap.find(header.GetLcId());
    // Ignore non-existing lcids
    if (it == m_lcInfoMap.end())
    {
        NS_LOG_WARN("LC info not found for this logical channel id:" << +header.GetLcId());
        return;
    }

    // p can be empty. Well, right now no, but when someone will add CE in downlink,
    // then p can be empty.
    if (rxParams.p->GetSize() > 0)
    {
        NS_LOG_INFO("Call MAC SAP user to receive PDU" << rxParams.p->GetSize());
        it->second.macSapUser->ReceivePdu(rxParams);
    }
    else
    {
        NS_LOG_WARN("Empty packet.");
    }
}

void
NrUeMac::RecvRaResponse(NrBuildRarListElement_s raResponse)
{
    RecvRaResponse(raResponse, m_currentSlot);
}

void
NrUeMac::RecvRaResponse(NrBuildRarListElement_s raResponse, const SfnSf& rxSfnSf)
{
    NS_LOG_FUNCTION(this);
    m_waitingForRaResponse = false;
    m_startWaitingForRaResponseEvent.Cancel();
    m_noRaResponseReceivedEvent.Cancel();
    const bool isConnectedFallbackRa =
        m_raForSrFallback && (m_rnti != 0) && (m_rnti != std::numeric_limits<uint16_t>::max());
    if (raResponse.ulMsg3Dci == nullptr)
    {
        NS_LOG_WARN("Received RAR with null ulMsg3Dci; aborting Msg3 processing");
        m_preambleTransmissionCounter = 0;
        m_raForSrFallback = false;
        if (isConnectedFallbackRa && GetTotalBufSize() > 0 && m_srState == INACTIVE)
        {
            m_srState = TO_SEND;
            m_srCounter = 0;
            m_lastSrSent = Time::Min();
        }
        return;
    }
    NS_LOG_INFO(" IMSI " << m_imsi << " RNTI " << m_rnti << " received RAR for RA preamble ID "
                         << +m_raPreambleId
                         << (isConnectedFallbackRa ? ", preserving active C-RNTI (Msg3 T-C-RNTI = "
                                                   : ", setting T-C-RNTI = ")
                         << raResponse.ulMsg3Dci->m_rnti
                         << (isConnectedFallbackRa ? ")" : "")
                         << " at: " << Simulator::Now().As(Time::MS));
    const uint16_t prevRnti = m_rnti;
    const uint8_t msg3HarqId = raResponse.ulMsg3Dci->m_harqProcess;
    // Save data for MSG3
    m_ulDciSfnsf = rxSfnSf;
    m_ulDciSfnsf.Add(raResponse.k2Delay);
    m_ulDciTotalUsed = 0;
    m_ulDci = raResponse.ulMsg3Dci;

    if (isConnectedFallbackRa)
    {
        // 3GPP TS 38.321 Sec. 5.1.4 / Sec. 5.1.5 / Sec. 6.1.3.2: connected-mode sr-TransMax
        // fallback CBRA preserves the active C-RNTI and active UL HARQ state, skips
        // SetTemporaryCellRnti(), and transmits the C-RNTI MAC CE plus SHORT_BSR on Msg3.
        bool crntiCeSent = false;
        if (m_ulDci->m_tbSize >= CRNTI_CE_BYTES)
        {
            SendCrntiMacCe(m_ulDciSfnsf, m_ulDci->m_symStart);
            crntiCeSent = true;
        }
        else
        {
            NS_LOG_WARN("Connected-mode fallback Msg3 TBS ("
                        << m_ulDci->m_tbSize << " B) is smaller than C-RNTI MAC CE ("
                        << CRNTI_CE_BYTES << " B)");
        }

        if (m_ulDciTotalUsed + SHORT_BSR_BYTES <= m_ulDci->m_tbSize)
        {
            SendBufferStatusReport(m_ulDciSfnsf, m_ulDci->m_symStart, true);
        }

        if (!crntiCeSent)
        {
            m_preambleTransmissionCounter = 0;
            m_raForSrFallback = false;
            if (GetTotalBufSize() > 0)
            {
                m_srState = TO_SEND;
                m_srCounter = 0;
                m_lastSrSent = Time::Min();
            }
            else
            {
                m_srState = INACTIVE;
            }
            return;
        }

        if (m_enableMsg4ContentionResolution)
        {
            // Defer NotifyRandomAccessSuccessful() until a resolving new-TX UL DCI addressed
            // to the active C-RNTI arrives (3GPP TS 38.321 Sec. 5.1.5).
            m_raContentionResolutionEvent.Cancel();
            Time timeout = m_raContentionResolutionTimer +
                           (m_phySapProvider ? m_phySapProvider->GetNtnRaWindowOffset() : Time(0));
            m_raContentionResolutionEvent =
                Simulator::Schedule(timeout, &NrUeMac::RaContentionResolutionTimeout, this);
            m_srState = INACTIVE;
        }
        else
        {
            m_preambleTransmissionCounter = 0;
            m_raForSrFallback = false;
            m_srState = (GetTotalBufSize() > 0) ? ACTIVE : INACTIVE;
            m_cmacSapUser->NotifyRandomAccessSuccessful();
        }
        return;
    }

    m_rnti = raResponse.ulMsg3Dci->m_rnti;

    // Flush stale UL HARQ state before Msg3 transmission (TS 38.321 Sec. 5.1.4 / Sec. 5.12).
    if (m_rnti != prevRnti)
    {
        FlushUlHarqBuffers();
    }
    else
    {
        if (msg3HarqId < m_miUlHarqProcessesPacket.size())
        {
            m_miUlHarqProcessesPacket.at(msg3HarqId).m_pktBurst = nullptr;
            m_miUlHarqProcessesPacket.at(msg3HarqId).m_lcidList.clear();
        }
        if (msg3HarqId < m_miUlHarqProcessesPacketTimer.size())
        {
            m_miUlHarqProcessesPacketTimer.at(msg3HarqId) = 0;
        }
        m_ulHarqLastNdi.erase(msg3HarqId);
    }

    m_cmacSapUser->SetTemporaryCellRnti(m_rnti);
    // in principle we should wait for contention resolution,
    // but in the current NR model when two or more identical
    // preambles are sent no one is received, so there is no need
    // for contention resolution
    m_cmacSapUser->NotifyRandomAccessSuccessful();
    // Trigger Tx opportunity for Message 3 over LC 0
    // this is needed since Message 3's UL GRANT is in the RAR, not in UL-DCIs
    bool contentionResolutionStarted = false;
    const uint8_t lc0Lcid = 0;
    auto lc0InfoIt = m_lcInfoMap.find(lc0Lcid);
    NS_ASSERT_MSG(lc0InfoIt != m_lcInfoMap.end(),
                  "LC0 not mapped to this UE MAC with bwpId:" << GetBwpId());
    auto lc0BsrIt = m_ulBsrReceived.find(lc0Lcid);
    if ((lc0BsrIt != m_ulBsrReceived.end()) && (lc0BsrIt->second.txQueueSize > 0))
    {
        NS_LOG_INFO(
            "Notify RLC about transmission opportunity for sending RRC CONNECTION REQUEST.");
        NS_ASSERT_MSG(raResponse.ulMsg3Dci->m_tbSize > lc0BsrIt->second.txQueueSize,
                      "segmentation of Message 3 is not allowed");
        NrMacSapUser::TxOpportunityParameters txOpParams;
        txOpParams.lcid = lc0Lcid;
        txOpParams.rnti = m_rnti;
        txOpParams.bytes = raResponse.ulMsg3Dci->m_tbSize;
        txOpParams.layer = 0;
        txOpParams.harqId = msg3HarqId;
        txOpParams.componentCarrierId = GetBwpId();

        lc0InfoIt->second.macSapUser->NotifyTxOpportunity(txOpParams);
        lc0BsrIt->second.txQueueSize = 0;
        lc0BsrIt->second.retxQueueSize = 0;
        lc0BsrIt->second.statusPduSize = 0;
        NS_LOG_INFO("BSR erase lcid=" << +lc0Lcid << " reason Msg3 sent");
        m_ulBsrReceived.erase(lc0BsrIt);

        if (m_enableMsg4ContentionResolution)
        {
            m_raContentionResolutionEvent.Cancel();
            Time timeout = m_raContentionResolutionTimer +
                           (m_phySapProvider ? m_phySapProvider->GetNtnRaWindowOffset() : Time(0));
            m_raContentionResolutionEvent =
                Simulator::Schedule(timeout, &NrUeMac::RaContentionResolutionTimeout, this);
            contentionResolutionStarted = true;
        }
    }

    if (!contentionResolutionStarted)
    {
        m_preambleTransmissionCounter = 0;
        if (!IsRandomAccessOngoing() && m_rnti != 0 &&
            m_rnti != std::numeric_limits<uint16_t>::max() && m_srState == INACTIVE &&
            GetTotalBufSize() > 0)
        {
            m_srState = TO_SEND;
            m_srCounter = 0;
            m_lastSrSent = Time::Min();
        }
    }
}

void
NrUeMac::RaContentionResolutionTimeout()
{
    NS_LOG_FUNCTION(this);
    NS_LOG_WARN("Msg4 ra-ContentionResolutionTimer expired for IMSI " << m_imsi);
    RaResponseTimeout(true);
}

void
NrUeMac::ProcessUlDci(const Ptr<NrUlDciMessage>& dciMsg)
{
    NS_LOG_FUNCTION(this);

    SfnSf dataSfn = dciMsg->HasRxSfnSf() ? dciMsg->GetRxSfnSf() : m_currentSlot;
    dataSfn.Add(dciMsg->GetKDelay());

    // Saving the data we need in DoTransmitPdu
    m_ulDciSfnsf = dataSfn;
    m_ulDciTotalUsed = 0;
    m_ulDci = dciMsg->GetDciInfoElement();

    m_macRxedCtrlMsgsTrace(m_imsi, m_currentSlot, GetCellId(), m_rnti, GetBwpId(), dciMsg);

    NS_LOG_INFO("UL DCI received, transmit data in slot "
                << dataSfn << " Harq Process " << +m_ulDci->m_harqProcess << " TBS "
                << m_ulDci->m_tbSize << " total queue " << GetTotalBufSize());

    const uint8_t harqPid = m_ulDci->m_harqProcess;
    bool isNewTx = false;
    if (m_ulDci->m_hasNdiToggle)
    {
        const uint8_t ndiBit = static_cast<uint8_t>(m_ulDci->m_ndiToggle & 1u);
        auto it = m_ulHarqLastNdi.find(harqPid);
        isNewTx = (it == m_ulHarqLastNdi.end()) || (it->second != ndiBit);
        // Update stored NDI before SendNewData() so a re-entrant DoReset() (e.g., RLC
        // max-retx triggering RLF) cannot be overwritten by stale NDI state.
        m_ulHarqLastNdi[harqPid] = ndiBit;
    }
    else if (m_ulDci->m_ndi == 1)
    {
        isNewTx = true;
        m_ulHarqLastNdi.erase(harqPid);
    }
    else if (m_ulDci->m_ndi == 0)
    {
        isNewTx = false;
    }
    else
    {
        return;
    }

    // 3GPP TS 38.321 Sec. 5.1.5: when C-RNTI MAC CE was included in Msg3 for a MAC-initiated
    // random access procedure, receiving a PDCCH UL grant for a new transmission addressed to
    // the active C-RNTI resolves contention and completes the RA procedure.
    if (isNewTx && m_raForSrFallback && m_raContentionResolutionEvent.IsPending() &&
        m_ulDci->m_rnti == m_rnti)
    {
        m_raContentionResolutionEvent.Cancel();
        m_preambleTransmissionCounter = 0;
        m_raForSrFallback = false;
        if (m_cmacSapUser)
        {
            m_cmacSapUser->NotifyRandomAccessSuccessful();
        }
        if (m_rnti == 0 || m_rnti == std::numeric_limits<uint16_t>::max() || m_ulDci == nullptr)
        {
            return;
        }
    }

    const int stateMachineNewTxFlag = isNewTx ? 1 : 0;
    if (!isNewTx)
    {
        // This method will retransmit the data saved in the harq buffer
        TransmitRetx();
        m_macUeStateMachine(m_imsi,
                            m_currentSlot,
                            GetCellId(),
                            m_rnti,
                            GetBwpId(),
                            m_srState,
                            m_ulBsrReceived,
                            stateMachineNewTxFlag,
                            "ProcessUlDci");

        // This method will transmit a new BSR.
        SendBufferStatusReport(dataSfn, m_ulDci->m_symStart, isNewTx);
    }
    else
    {
        SendNewData();
        m_macUeStateMachine(m_imsi,
                            m_currentSlot,
                            GetCellId(),
                            m_rnti,
                            GetBwpId(),
                            m_srState,
                            m_ulBsrReceived,
                            stateMachineNewTxFlag,
                            "ProcessUlDci");

        NS_LOG_INFO("After sending NewData, bufSize " << GetTotalBufSize());

        // Send a new BSR. SendNewData() already took into account the size of
        // the BSR.
        SendBufferStatusReport(dataSfn, m_ulDci->m_symStart, isNewTx);

        NS_LOG_INFO("UL DCI processing done, sent to PHY a total of "
                    << m_ulDciTotalUsed << " B out of " << m_ulDci->m_tbSize
                    << " allocated bytes ");

        if (GetTotalBufSize() == 0)
        {
            m_srState = INACTIVE;
            // The buffer was drained by a transport block that also carried the buffer status,
            // so the pending scheduling requests are cancelled and their sr-ProhibitTimer is
            // stopped (3GPP TS 38.321, clause 5.4.4): a request triggered by data arriving later
            // must not be held back by the request that this grant already answered, and it gets
            // the full sr-TransMax budget of its own.
            m_lastSrSent = Time::Min();
            m_srCounter = 0;
            NS_LOG_INFO("m_srState = ACTIVE -> INACTIVE, bufSize " << GetTotalBufSize());
        }
    }
}

void
NrUeMac::TransmitRetx()
{
    NS_LOG_FUNCTION(this);

    const uint8_t harqProcess = m_ulDci->m_harqProcess;
    if (harqProcess >= m_miUlHarqProcessesPacket.size())
    {
        NS_LOG_WARN("No buffered UL HARQ TB for process "
                    << +harqProcess << " (table size " << m_miUlHarqProcessesPacket.size() << ")");
        return;
    }

    Ptr<PacketBurst> pb = m_miUlHarqProcessesPacket.at(harqProcess).m_pktBurst;

    if (pb == nullptr || pb->GetNPackets() == 0)
    {
        NS_LOG_WARN(
            "The previous transmission did not contain any new data; "
            "probably it was BSR only. To not send an old BSR to the scheduler, "
            "we don't send anything back in this allocation. Eventually, "
            "the Harq timer at gnb will expire, and soon this allocation will be forgotten.");
        return;
    }

    NS_LOG_DEBUG("UE MAC RETX HARQ " << +harqProcess);

    for (auto j = pb->Begin(); j != pb->End(); ++j)
    {
        Ptr<Packet> pkt = (*j)->Copy();
        NrRadioBearerTag bearerTag;
        if (!pkt->PeekPacketTag(bearerTag))
        {
            NS_FATAL_ERROR("No radio bearer tag");
        }
        m_phySapProvider->SendMacPdu(pkt, m_ulDciSfnsf, m_ulDci->m_symStart, m_ulDci->m_rnti);
    }

    EnsureUlHarqProcessCapacity(harqProcess);
    const uint8_t harqTimer = std::max<uint8_t>(
        GetNumHarqProcess(),
        static_cast<uint8_t>(std::min<std::size_t>(m_miUlHarqProcessesPacket.size(),
                                                   std::numeric_limits<uint8_t>::max())));
    m_miUlHarqProcessesPacketTimer.at(harqProcess) = harqTimer;
}

void
NrUeMac::SendRetxData(uint32_t tbLimit, uint32_t activeLcsRetx)
{
    NS_LOG_FUNCTION(this);

    if (activeLcsRetx == 0)
    {
        NS_LOG_INFO("Send Retx called, but active LCS retransmitting is 0");
        return;
    }

    constexpr uint8_t signalingLcid = 1;

    struct RetxCandidate
    {
        uint8_t lcid;
        bool isSignaling;
        uint8_t priority;
        uint32_t retxQueueSize;
    };

    // Snapshot LCIDs before invoking NotifyTxOpportunity() because callbacks may
    // re-entrantly mutate m_ulBsrReceived or m_lcInfoMap (e.g., RemoveLc() or Reset()),
    // invalidating std::unordered_map iterators.
    std::vector<RetxCandidate> retxCandidates;
    retxCandidates.reserve(activeLcsRetx);
    for (const auto& [lcid, bsr] : m_ulBsrReceived)
    {
        if (bsr.retxQueueSize > 0)
        {
            auto lcIt = m_lcInfoMap.find(lcid);
            if (lcIt == m_lcInfoMap.end())
            {
                continue;
            }
            retxCandidates.push_back(RetxCandidate{lcid,
                                                   lcid == signalingLcid,
                                                   lcIt->second.lcConfig.priority,
                                                   bsr.retxQueueSize});
        }
    }

    // Serve RETX LCs per 3GPP TS 38.321 Sec. 5.4.3.1.2: signaling (SRB1) and higher-priority
    // LCs (lower priority value) first; order equal-priority LCs by ascending queue size so
    // equal sharing fills the TB without waste.
    std::sort(retxCandidates.begin(),
              retxCandidates.end(),
              [](const RetxCandidate& a, const RetxCandidate& b) {
                  if (a.isSignaling != b.isSignaling)
                  {
                      return a.isSignaling;
                  }
                  if (a.priority != b.priority)
                  {
                      return a.priority < b.priority;
                  }
                  if (a.retxQueueSize != b.retxQueueSize)
                  {
                      return a.retxQueueSize < b.retxQueueSize;
                  }
                  return a.lcid < b.lcid;
              });

    for (std::size_t i = 0; i < retxCandidates.size(); ++i)
    {
        if (m_rnti == 0 || m_ulDciTotalUsed >= tbLimit)
        {
            break;
        }
        const uint32_t remaining = tbLimit - m_ulDciTotalUsed;
        if (remaining < MinDataSubPduBytes())
        {
            break;
        }

        const auto& cand = retxCandidates[i];
        auto bsrIt = m_ulBsrReceived.find(cand.lcid);
        auto lcIt = m_lcInfoMap.find(cand.lcid);
        if (bsrIt == m_ulBsrReceived.end() || lcIt == m_lcInfoMap.end() ||
            bsrIt->second.retxQueueSize == 0)
        {
            continue;
        }

        // Count remaining active LCs at the same priority level, capped by how many minimum
        // data sub-PDUs fit in remaining TB room so small grants still serve top LCs.
        uint32_t samePrioLeft = 0;
        for (std::size_t j = i; j < retxCandidates.size(); ++j)
        {
            const auto& peer = retxCandidates[j];
            if (peer.isSignaling != cand.isSignaling || peer.priority != cand.priority)
            {
                break;
            }
            auto peerBsrIt = m_ulBsrReceived.find(peer.lcid);
            if (peerBsrIt != m_ulBsrReceived.end() &&
                m_lcInfoMap.find(peer.lcid) != m_lcInfoMap.end() &&
                peerBsrIt->second.retxQueueSize > 0)
            {
                ++samePrioLeft;
            }
        }
        const uint32_t maxFittingLcs = remaining / MinDataSubPduBytes();
        const uint32_t shareCount = std::min(samePrioLeft, maxFittingLcs);
        const uint32_t room = remaining / shareCount;

        auto& bsr = bsrIt->second;
        // Allocate at least RLC_AM_MIN_TXOP_BYTES when room permits so small RETX
        // queues (< 7 B) are never starved (matches SendTxData() floor).
        const uint32_t bytes =
            TxOppFitting(std::max<uint32_t>(bsr.retxQueueSize, RLC_AM_MIN_TXOP_BYTES), room);
        if (bytes < RLC_AM_MIN_TXOP_BYTES)
        {
            NS_LOG_DEBUG("Only " << room << " B left for the RETX of LCID " << +cand.lcid);
            continue;
        }

        NrMacSapUser::TxOpportunityParameters txParams;
        txParams.lcid = cand.lcid;
        txParams.rnti = m_rnti;
        txParams.bytes = bytes;
        txParams.layer = 0;
        txParams.harqId = m_ulDci->m_harqProcess;
        txParams.componentCarrierId = GetBwpId();

        NS_LOG_INFO("Notifying RLC of LCID " << +cand.lcid << " of a TxOpp of " << bytes
                                             << " B for a RETX PDU");

        // Update the cached BSR first: RLC may report its new buffer from within the TxOpportunity.
        bsr.retxQueueSize -= std::min(bytes, bsr.retxQueueSize);
        lcIt->second.macSapUser->NotifyTxOpportunity(txParams);
    }
}

void
NrUeMac::SendTxData(uint32_t tbLimit, uint32_t activeTx)
{
    NS_LOG_FUNCTION(this);

    if (activeTx == 0)
    {
        NS_LOG_DEBUG("No active Tx flows for this UL-DCI");
        return;
    }

    constexpr uint8_t signalingLcid = 1;
    constexpr uint32_t rlcAmWorstCaseHeaderBytes = 4;
    std::array<bool, 256> stalledLcids{};

    // Apply shortest-job first policy to prioritize lcids with less data
    while (m_rnti != 0 && m_ulDciTotalUsed < tbLimit)
    {
        uint32_t availableBytes = tbLimit - m_ulDciTotalUsed;
        if (availableBytes < MinDataSubPduBytes())
        {
            NS_LOG_WARN("Not enough bytes available to send a TxPDU, skipping");
            break;
        }

        uint32_t smallestBufferBytes = std::numeric_limits<uint32_t>::max();
        uint8_t smallestBufferBsrLcid = std::numeric_limits<uint8_t>::max();
        auto signalingIt = m_ulBsrReceived.find(signalingLcid);
        if (signalingIt != m_ulBsrReceived.end() && signalingIt->second.txQueueSize > 0 &&
            signalingIt->second.retxQueueSize == 0 && !stalledLcids[signalingLcid])
        {
            // Prioritize LCID 1 (signaling) when it has pending data.
            // We assume a worst-case RLC AM header of 4 bytes to reduce
            // fragmentation of small signaling SDUs.
            // Example: a 4-byte signaling SDU may need 8 bytes TxOpportunity
            // (4 payload + 4 AM header) to be sent in one shot.
            smallestBufferBsrLcid = signalingLcid;
            smallestBufferBytes = signalingIt->second.txQueueSize + rlcAmWorstCaseHeaderBytes;
            NS_LOG_DEBUG("LCID " << +signalingLcid
                                 << " has signaling priority, selecting it first");
        }
        else
        {
            for (auto& itBsr : m_ulBsrReceived)
            {
                const auto& bsr = itBsr.second;
                // Skip LCIDs with no TX data, pending RETX (3GPP TS 38.322 Sec. 5.2.3.1
                // RETX > TX priority), or zero-byte progress earlier in this TB.
                if (bsr.txQueueSize == 0 || bsr.retxQueueSize > 0 || stalledLcids[bsr.lcid])
                {
                    NS_LOG_DEBUG("LCID " << +bsr.lcid << " has no eligible TX data, skipping");
                    continue;
                }
                if (bsr.txQueueSize < smallestBufferBytes)
                {
                    NS_LOG_DEBUG("LCID " << +bsr.lcid
                                         << " has less data to send so far, prioritizing it");
                    smallestBufferBsrLcid = bsr.lcid;
                    smallestBufferBytes = bsr.txQueueSize;
                }
            }
        }

        if (smallestBufferBytes == std::numeric_limits<uint32_t>::max())
        {
            NS_LOG_INFO("No LCID left to offer transmission opportunity, even though there are "
                        "bytes available.");
            break;
        }

        // We need to allocate at least RLC_AM_MIN_TXOP_BYTES per LCID due to RLC limitations,
        // but at most what fits in availableBytes with the MAC subheader.
        uint32_t bytesPerLcId =
            TxOppFitting(std::max<uint32_t>(smallestBufferBytes, RLC_AM_MIN_TXOP_BYTES),
                         availableBytes);

        auto bsrIt = m_ulBsrReceived.find(smallestBufferBsrLcid);
        auto lcIt = m_lcInfoMap.find(smallestBufferBsrLcid);
        if (bsrIt == m_ulBsrReceived.end() || lcIt == m_lcInfoMap.end())
        {
            break;
        }

        auto& bsr = bsrIt->second;
        NS_LOG_DEBUG("LCID " << +bsr.lcid << " assigned a TxOp of " << bytesPerLcId << "/"
                             << bsr.txQueueSize << ", from the pool of " << availableBytes
                             << "B available");

        NrMacSapUser::TxOpportunityParameters txParams;
        txParams.lcid = bsr.lcid;
        txParams.rnti = m_rnti;
        txParams.bytes = bytesPerLcId;
        txParams.layer = 0;
        txParams.harqId = m_ulDci->m_harqProcess;
        txParams.componentCarrierId = GetBwpId();

        NS_LOG_INFO("Notifying RLC of LCID " << +bsr.lcid
                                             << " of a TxOpp "
                                                "of "
                                             << bytesPerLcId << " B for a TX PDU");
        // Update the cached BSR first: RLC may report its new buffer from within the
        // TxOpportunity. bytesPerLcId can exceed the queue, as it is at least the RLC minimum.
        const uint8_t selectedLcid = bsr.lcid;
        const uint32_t usedBefore = m_ulDciTotalUsed;
        bsr.txQueueSize -= std::min(bytesPerLcId, bsr.txQueueSize);
        lcIt->second.macSapUser->NotifyTxOpportunity(txParams);

        // Guard against zero-byte progress within this TB (e.g., TX window stall or an RLC
        // entity restoring BSR without emitting a PDU) so the loop cannot spin.
        if (m_ulDciTotalUsed == usedBefore)
        {
            stalledLcids[selectedLcid] = true;
        }
    }
}

void
NrUeMac::SendNewData()
{
    NS_LOG_FUNCTION(this);
    const uint8_t harqProcess = m_ulDci->m_harqProcess;
    EnsureUlHarqProcessCapacity(harqProcess);
    // New transmission -> empty pkt buffer queue (for deleting eventual pkts not acked )
    Ptr<PacketBurst> pb = CreateObject<PacketBurst>();
    m_miUlHarqProcessesPacket.at(harqProcess).m_pktBurst = pb;
    m_miUlHarqProcessesPacket.at(harqProcess).m_lcidList.clear();
    NS_LOG_INFO("Reset HARQP " << +harqProcess);

    // Send STATUS first, reserving its MAC subheader and the SHORT_BSR.
    SendNewStatusData();

    if (m_rnti == 0)
    {
        if (m_ulDciTotalUsed == 0 && harqProcess < m_miUlHarqProcessesPacket.size())
        {
            m_miUlHarqProcessesPacket.at(harqProcess).m_pktBurst = nullptr;
            m_miUlHarqProcessesPacket.at(harqProcess).m_lcidList.clear();
        }
        return;
    }

    // Let's count how many LC we have, that are waiting with some data
    uint16_t activeLcsRetx = 0;
    uint16_t activeLcsTx = 0;
    for (const auto& itBsr : m_ulBsrReceived)
    {
        if (itBsr.second.retxQueueSize > 0)
        {
            activeLcsRetx++;
        }
        if (itBsr.second.txQueueSize > 0)
        {
            activeLcsTx++;
        }
    }

    // STATUS admission already reserved the SHORT_BSR.
    // Use the remaining space for retransmissions and new data.
    NS_ASSERT_MSG(m_ulDciTotalUsed + SHORT_BSR_BYTES <= m_ulDci->m_tbSize,
                  "The UL TBS of " << m_ulDci->m_tbSize << " B cannot fit the " << SHORT_BSR_BYTES
                                   << " B SHORT_BSR after " << m_ulDciTotalUsed
                                   << " B of STATUS PDUs");
    const uint32_t tbLimit = m_ulDci->m_tbSize - SHORT_BSR_BYTES;

    if (activeLcsRetx == 0 && activeLcsTx == 0 && m_ulDciTotalUsed < tbLimit)
    {
        NS_LOG_LOGIC("This UE tx opportunity will be wasted: " << tbLimit - m_ulDciTotalUsed
                                                               << " bytes.");
    }

    // Per 3GPP TS 38.321 Sec. 5.4.3.1, admit RETX/TX whenever remaining TB room fits at
    // least one minimum data sub-PDU; each phase serves as many LCs as fit in priority order.
    if (activeLcsRetx > 0)
    {
        if (tbLimit - m_ulDciTotalUsed < MinDataSubPduBytes())
        {
            NS_LOG_DEBUG("The overhead for transmitting retx data is greater than the space for "
                         "transmitting it. Ignore the "
                         << tbLimit - m_ulDciTotalUsed << " B left.");
        }
        else
        {
            SendRetxData(tbLimit, activeLcsRetx);
        }
    }

    if (m_rnti == 0)
    {
        if (m_ulDciTotalUsed == 0 && harqProcess < m_miUlHarqProcessesPacket.size())
        {
            m_miUlHarqProcessesPacket.at(harqProcess).m_pktBurst = nullptr;
            m_miUlHarqProcessesPacket.at(harqProcess).m_lcidList.clear();
        }
        return;
    }

    NS_ASSERT_MSG(m_ulDciTotalUsed <= tbLimit,
                  "The UL TBS of " << m_ulDci->m_tbSize << " B cannot fit the " << SHORT_BSR_BYTES
                                   << " B SHORT_BSR after " << m_ulDciTotalUsed
                                   << " B of STATUS and RETX PDUs");

    if (activeLcsTx > 0)
    {
        if (tbLimit - m_ulDciTotalUsed < MinDataSubPduBytes())
        {
            NS_LOG_DEBUG("The overhead for transmitting new data is greater than the space for "
                         "transmitting it. Ignore the "
                         << tbLimit - m_ulDciTotalUsed << " B left.");
        }
        else
        {
            SendTxData(tbLimit, activeLcsTx);
        }
    }

    // If we did not used the packet burst, explicitly signal it to the HARQ
    // retx, if any.
    if (m_ulDciTotalUsed == 0 && harqProcess < m_miUlHarqProcessesPacket.size())
    {
        m_miUlHarqProcessesPacket.at(harqProcess).m_pktBurst = nullptr;
        m_miUlHarqProcessesPacket.at(harqProcess).m_lcidList.clear();
    }
}

void
NrUeMac::SendNewStatusData()
{
    NS_LOG_FUNCTION(this);

    if (m_ulDci->m_tbSize <= SHORT_BSR_BYTES)
    {
        return;
    }
    const uint32_t tbLimit = m_ulDci->m_tbSize - SHORT_BSR_BYTES;

    constexpr uint8_t signalingLcid = 1;

    struct StatusCandidate
    {
        uint8_t lcid;
        bool isSignaling;
        uint8_t priority;
        uint16_t statusPduSize;
    };

    // Snapshot LCIDs before invoking NotifyTxOpportunity() because callbacks may
    // re-entrantly mutate m_ulBsrReceived or m_lcInfoMap (e.g., RemoveLc() or Reset()),
    // invalidating std::unordered_map iterators.
    std::vector<StatusCandidate> statusCandidates;
    statusCandidates.reserve(m_ulBsrReceived.size());
    for (const auto& [lcid, bsr] : m_ulBsrReceived)
    {
        if (bsr.statusPduSize > 0)
        {
            auto lcIt = m_lcInfoMap.find(lcid);
            if (lcIt == m_lcInfoMap.end())
            {
                continue;
            }
            statusCandidates.push_back(StatusCandidate{lcid,
                                                       lcid == signalingLcid,
                                                       lcIt->second.lcConfig.priority,
                                                       bsr.statusPduSize});
        }
    }

    // Serve pending STATUS PDUs in LCP priority order (3GPP TS 38.321 Sec. 5.4.3.1.2):
    // signaling (SRB1) and higher-priority LCs (lower priority value) first, then smaller
    // pending STATUS first among equal-priority LCs, and LCID ascending for determinism.
    std::sort(statusCandidates.begin(),
              statusCandidates.end(),
              [](const StatusCandidate& a, const StatusCandidate& b) {
                  if (a.isSignaling != b.isSignaling)
                  {
                      return a.isSignaling;
                  }
                  if (a.priority != b.priority)
                  {
                      return a.priority < b.priority;
                  }
                  if (a.statusPduSize != b.statusPduSize)
                  {
                      return a.statusPduSize < b.statusPduSize;
                  }
                  return a.lcid < b.lcid;
              });

    for (const auto& cand : statusCandidates)
    {
        if (m_rnti == 0 || m_ulDciTotalUsed >= tbLimit)
        {
            break;
        }
        auto bsrIt = m_ulBsrReceived.find(cand.lcid);
        auto lcIt = m_lcInfoMap.find(cand.lcid);
        if (bsrIt == m_ulBsrReceived.end() || lcIt == m_lcInfoMap.end())
        {
            continue;
        }

        auto& bsr = bsrIt->second;
        if (bsr.statusPduSize == 0)
        {
            continue;
        }

        // Per 3GPP TS 38.322 Sec. 5.3.4, offer the full STATUS size when it fits or a
        // truncated TxOpportunity (>= RLC_AM_MIN_TRUNCATED_STATUS_BYTES) when an oversized
        // STATUS PDU exceeds the remaining TB room so RLC AM can report a prefix of NACKs
        // instead of deadlocking.
        const uint32_t remaining = tbLimit - m_ulDciTotalUsed;
        const uint32_t txOppBytes = TxOppFitting(bsr.statusPduSize, remaining);
        const bool fitsFull = (txOppBytes == bsr.statusPduSize);
        const bool fitsTruncated = (txOppBytes >= RLC_AM_MIN_TRUNCATED_STATUS_BYTES);
        if (fitsFull || fitsTruncated)
        {
            NrMacSapUser::TxOpportunityParameters txParams;
            txParams.lcid = cand.lcid;
            txParams.rnti = m_rnti;
            txParams.bytes = txOppBytes;
            txParams.layer = 0;
            txParams.harqId = m_ulDci->m_harqProcess;
            txParams.componentCarrierId = GetBwpId();

            NS_LOG_INFO("Notifying RLC of LCID " << +cand.lcid << " of a TxOpp of " << txOppBytes
                                                 << "/" << bsr.statusPduSize
                                                 << " B for a status PDU");

            // Update the cached BSR first: RLC may report its new buffer from within the
            // TxOpportunity.
            bsr.statusPduSize = 0;
            lcIt->second.macSapUser->NotifyTxOpportunity(txParams);
        }
        else
        {
            NS_LOG_WARN("Cannot send StatusPdu of " << bsr.statusPduSize << " B in " << remaining
                                                    << " B remaining TB room");
        }
    }
}

void
NrUeMac::DoReceiveControlMessage(Ptr<NrControlMessage> msg)
{
    NS_LOG_FUNCTION(this << msg);

    switch (msg->GetMessageType())
    {
    case (NrControlMessage::UL_DCI): {
        ProcessUlDci(DynamicCast<NrUlDciMessage>(msg));
        break;
    }
    case (NrControlMessage::RAR): {
        NS_LOG_INFO("Received RAR in slot " << m_currentSlot);

        m_macRxedCtrlMsgsTrace(m_imsi, m_currentSlot, GetCellId(), m_rnti, GetBwpId(), msg);

        if (IsRaResponseWindowOpen())
        {
            Ptr<NrRarMessage> rarMsg = DynamicCast<NrRarMessage>(msg);
            NS_LOG_LOGIC("got RAR with RA-RNTI " << +rarMsg->GetRaRnti() << ", expecting "
                                                 << +m_raRnti);
            for (auto it = rarMsg->RarListBegin(); it != rarMsg->RarListEnd(); ++it)
            {
                if (it->rarPayload.raPreambleId == m_raPreambleId)
                {
                    const SfnSf rxSfn =
                        rarMsg->HasRxSfnSf() ? rarMsg->GetRxSfnSf() : m_currentSlot;
                    RecvRaResponse(it->rarPayload, rxSfn);
                    break;
                }
            }
        }
        break;
    }

    default:
        NS_LOG_LOGIC("Control message not supported/expected: " << msg->GetMessageType());
    }
}

NrUePhySapUser*
NrUeMac::GetPhySapUser()
{
    return m_phySapUser;
}

void
NrUeMac::SetPhySapProvider(NrPhySapProvider* ptr)
{
    m_phySapProvider = ptr;
}

void
NrUeMac::RaResponseTimeout(bool contention)
{
    NS_LOG_FUNCTION(this << contention);
    m_waitingForRaResponse = false;
    m_startWaitingForRaResponseEvent.Cancel();
    m_noRaResponseReceivedEvent.Cancel();
    m_raContentionResolutionEvent.Cancel();
    if (m_phySapProvider)
    {
        m_phySapProvider->ClearRachPreamble();
    }
    // 3GPP TS 38.321 Sec. 5.1.4 / Sec. 5.1.5
    if (m_preambleTransmissionCounter < std::numeric_limits<uint8_t>::max())
    {
        ++m_preambleTransmissionCounter;
    }
    const uint16_t maxLimit = static_cast<uint16_t>(m_rachConfig.preambleTransMax) + 1u;
    const uint8_t traceMaxLimit =
        static_cast<uint8_t>(std::min<uint16_t>(maxLimit, std::numeric_limits<uint8_t>::max()));
    // fire RA response timeout trace
    m_raResponseTimeoutTrace(m_imsi, contention, m_preambleTransmissionCounter, traceMaxLimit);
    if (static_cast<uint16_t>(m_preambleTransmissionCounter) >= maxLimit ||
        m_preambleTransmissionCounter == std::numeric_limits<uint8_t>::max())
    {
        NS_LOG_INFO("RAR timeout, preambleTransMax reached => giving up");
        const bool wasConnectedFallback = m_raForSrFallback;
        m_raForSrFallback = false;
        m_preambleTransmissionCounter = 0;
        m_raPreambleId = 255;
        m_cmacSapUser->NotifyRandomAccessFailed();
        if (wasConnectedFallback && !IsRandomAccessOngoing() && m_rnti != 0 &&
            m_rnti != std::numeric_limits<uint16_t>::max() && m_srState == INACTIVE &&
            GetTotalBufSize() > 0)
        {
            m_srState = TO_SEND;
            m_srCounter = 0;
            m_lastSrSent = Time::Min();
        }
    }
    else
    {
        NS_LOG_INFO("RAR timeout while waiting for raPreambleId " << +m_raPreambleId
                                                                  << " re-send preamble");
        if (contention)
        {
            RandomlySelectAndSendRaPreamble();
        }
        else
        {
            SendRaPreamble(contention);
        }
    }
}

void
NrUeMac::DoConfigureRach(NrUeCmacSapProvider::RachConfig rc)
{
    NS_LOG_FUNCTION(this);
    m_rachConfig = rc;
    m_rachConfigured = true;
}

NrUeCmacSapProvider::RachConfig
NrUeMac::GetRachConfig() const
{
    return m_rachConfig;
}

void
NrUeMac::DoStartContentionBasedRandomAccessProcedure()
{
    NS_LOG_FUNCTION(this);
    m_raForSrFallback = false;
    m_preambleTransmissionCounter = 0;
    RandomlySelectAndSendRaPreamble();
}

void
NrUeMac::RandomlySelectAndSendRaPreamble()
{
    NS_LOG_FUNCTION(this);
    // 3GPP 36.321 5.1.1
    NS_ASSERT_MSG(m_rachConfigured, "RACH not configured " << ", cellId " << GetCellId());
    // assume that there is no Random Access Preambles group B
    m_raPreambleId =
        m_raPreambleUniformVariable->GetInteger(0, m_rachConfig.numberOfRaPreambles - 1);
    NS_LOG_DEBUG(m_currentSlot << " Received System Information, send to PHY the "
                                  "RA preamble: "
                               << +m_raPreambleId << ", cellId " << GetCellId());
    SendRaPreamble(true);
}

void
NrUeMac::SendRaPreamble(bool contention)
{
    NS_LOG_FUNCTION(this << (uint32_t)m_raPreambleId << contention << ", cellId " << GetCellId());

    if (contention && !m_useRealisticRachContention)
    {
        // Legacy collision-avoidance counter preserved when UseRealisticRachContention == false
        m_raPreambleId = g_raPreambleId++;
        bool preambleOverflow = m_raPreambleId == 255;
        m_raPreambleId += preambleOverflow;
        g_raPreambleId += preambleOverflow;
    }
    /*raRnti should be subframeNo -1 */
    m_raRnti = 1;

    // 3GPP TS 38.321 5.1.4: in NTN, ra-ResponseWindow starts after RTT / T_TA offset
    m_startWaitingForRaResponseEvent.Cancel();
    m_noRaResponseReceivedEvent.Cancel();
    m_raContentionResolutionEvent.Cancel();
    m_waitingForRaResponse = false;
    m_phySapProvider->SendRachPreamble(m_raPreambleId, m_raRnti);
    NS_LOG_INFO(" Sent preamble id " << +m_raPreambleId
                                     << " at: " << Simulator::Now().As(Time::MS));
    const Time raOffset = m_phySapProvider->GetNtnRaWindowOffset();
    Time raWindowBegin = raOffset + m_phySapProvider->GetSlotPeriod();
    Time raWindowEnd =
        raOffset + m_phySapProvider->GetSlotPeriod() * (6 + m_rachConfig.raResponseWindowSize);
    m_startWaitingForRaResponseEvent =
        Simulator::Schedule(raWindowBegin, &NrUeMac::StartWaitingForRaResponse, this);
    m_noRaResponseReceivedEvent =
        Simulator::Schedule(raWindowEnd, &NrUeMac::RaResponseTimeout, this, contention);

    // Tracing purposes
    Ptr<NrRachPreambleMessage> rachMsg = Create<NrRachPreambleMessage>();
    rachMsg->SetSourceBwpArfcn(m_phySapProvider->GetArfcn());
    m_macTxedCtrlMsgsTrace(m_imsi, m_currentSlot, GetCellId(), m_rnti, GetBwpId(), rachMsg);
}

void
NrUeMac::StartWaitingForRaResponse()
{
    NS_LOG_FUNCTION(this);
    m_waitingForRaResponse = true;
}

bool
NrUeMac::IsRaResponseWindowOpen() const
{
    return m_waitingForRaResponse ||
           (m_startWaitingForRaResponseEvent.IsPending() &&
            Simulator::Now() >= TimeStep(m_startWaitingForRaResponseEvent.GetTs()));
}

bool
NrUeMac::IsRandomAccessOngoing() const
{
    return m_raForSrFallback || m_waitingForRaResponse ||
           m_startWaitingForRaResponseEvent.IsPending() ||
           m_noRaResponseReceivedEvent.IsPending() || m_raContentionResolutionEvent.IsPending();
}

void
NrUeMac::DoStartNonContentionBasedRandomAccessProcedure(uint16_t rnti,
                                                        [[maybe_unused]] uint8_t preambleId,
                                                        uint8_t prachMask)
{
    NS_LOG_FUNCTION(this << rnti << (uint16_t)preambleId << (uint16_t)prachMask);
    NS_ASSERT_MSG(prachMask == 0,
                  "requested PRACH MASK = " << (uint32_t)prachMask
                                            << ", but only PRACH MASK = 0 is supported");
    m_rnti = rnti;
    m_raPreambleId = preambleId;
    m_raForSrFallback = false;
    m_preambleTransmissionCounter = 0;
    bool contention = false;
    SendRaPreamble(contention);
}

void
NrUeMac::AddLc(uint8_t lcId, NrUeCmacSapProvider::LogicalChannelConfig lcConfig, NrMacSapUser* msu)
{
    NS_LOG_FUNCTION(this << " lcId" << (uint32_t)lcId);
    NS_ASSERT_MSG(m_lcInfoMap.find(lcId) == m_lcInfoMap.end(),
                  "cannot add channel because LCID " << (uint16_t)lcId << " is already present");

    LcInfo lcInfo;
    lcInfo.lcConfig = lcConfig;
    lcInfo.macSapUser = msu;
    m_lcInfoMap[lcId] = lcInfo;
}

void
NrUeMac::DoRemoveLc(uint8_t lcId)
{
    NS_LOG_FUNCTION(this << " lcId" << lcId);
    NS_ASSERT_MSG(m_lcInfoMap.find(lcId) != m_lcInfoMap.end(),
                  "could not find LCID " << (uint16_t)lcId);
    m_lcInfoMap.erase(lcId);
    m_ulBsrReceived.erase(lcId); // empty BSR buffer for this lcId
    // for (auto& harqProcess: m_miUlHarqProcessesPacket)
    //{
    //     uint32_t packets = harqProcess.m_pktBurst->GetNPackets();
    //     auto itPackets = harqProcess.m_pktBurst->GetPackets();
    //     for (uint32_t p = 0; p < packets; p++)
    //     {
    //         uint32_t i = packets-p-1;
    //         if (harqProcess.m_lcidList.at(i) == lcId)
    //         {
    //             // how to erase from packetburst?
    //             //auto it = itPackets.begin();
    //             //std::advance(it, i);
    //             //harqProcess.m_pktBurst->GetPackets().erase(it);
    //             auto it2 = harqProcess.m_lcidList.begin();
    //             std::advance(it2, i);
    //             harqProcess.m_lcidList.erase(it2);
    //         }
    //     }
    // }
}

NrMacSapProvider*
NrUeMac::GetUeMacSapProvider()
{
    return m_macSapProvider;
}

void
NrUeMac::DoReset()
{
    NS_LOG_FUNCTION(this);
    auto it = m_lcInfoMap.begin();
    while (it != m_lcInfoMap.end())
    {
        // don't delete CCCH)
        if (it->first == 0)
        {
            ++it;
        }
        else
        {
            // note: use of postfix operator preserves validity of iterator
            m_lcInfoMap.erase(it++);
        }
    }
    // note: rnti will be assigned by the gNB using RA response message
    m_rnti = 0;
    m_startWaitingForRaResponseEvent.Cancel();
    m_noRaResponseReceivedEvent.Cancel();
    m_raContentionResolutionEvent.Cancel();
    m_waitingForRaResponse = false;
    m_raForSrFallback = false;
    m_preambleTransmissionCounter = 0;
    m_raPreambleId = 255;
    m_raRnti = 0;
    if (m_phySapProvider)
    {
        m_phySapProvider->ClearRachPreamble();
    }
    m_rachConfigured = false;
    m_ulBsrReceived.clear();
    m_srState = INACTIVE;
    m_lastSrSent = Time::Min();
    m_srCounter = 0;
    FlushUlHarqBuffers();
}

//////////////////////////////////////////////

int64_t
NrUeMac::AssignStreams(int64_t stream)
{
    return DoAssignStreams(stream);
}

int64_t
NrUeMac::DoAssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    m_raPreambleUniformVariable->SetStream(stream);
    return 1;
}

} // namespace ns3
