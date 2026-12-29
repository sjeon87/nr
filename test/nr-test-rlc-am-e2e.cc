/*
 * Copyright (c) 2012 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Manuel Requena <manuel.requena@cttc.es>
 *         Nicola Baldo <nbaldo@cttc.es>
 */

/**
 * @ingroup test
 * @file nr-test-rlc-am-e2e.cc
 *
 * @brief Test suite `nr-rlc-am-e2e`: end-to-end delivery over RLC AM under packet loss. Using
 * NrSimpleHelper, a gNB and a UE stack of test RRC/PDCP entities around real NrRlcAm entities are
 * connected through SimpleChannel devices; the gNB RRC generates 1000 SDUs of 100 bytes
 * (continuous or bulk arrival) while the test MACs issue periodic fixed-size transmission
 * opportunities and a RateErrorModel drops downlink PDUs at rates from 0% to 95%. After a
 * loss-dependent settling time the test asserts that transmitted RLC PDUs equal received plus
 * dropped ones, and that AM retransmissions recovered every loss so all RRC SDUs are delivered.
 * Cases sweep the loss rate, the RngRun value and the SDU arrival pattern.
 */

#include "nr-test-rlc-am-e2e.h"

#include "nr-simple-helper.h"
#include "nr-test-entities.h"

#include "ns3/boolean.h"
#include "ns3/config.h"
#include "ns3/error-model.h"
#include "ns3/log.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/nr-amc.h"
#include "ns3/nr-bearer-stats-calculator.h"
#include "ns3/nr-control-messages.h"
#include "ns3/nr-mac-header-fs-ul.h"
#include "ns3/nr-mac-header-vs.h"
#include "ns3/nr-mac-scheduler-tdma-rr.h"
#include "ns3/nr-mac-short-bsr-ce.h"
#include "ns3/nr-ntn-rlc-am.h"
#include "ns3/nr-phy-sap.h"
#include "ns3/nr-radio-bearer-tag.h"
#include "ns3/nr-rlc-am-header.h"
#include "ns3/nr-rlc-am.h"
#include "ns3/nr-rlc-header.h"
#include "ns3/nr-rlc-tag.h"
#include "ns3/nr-rlc-um.h"
#include "ns3/nr-ue-mac.h"
#include "ns3/packet.h"
#include "ns3/pointer.h"
#include "ns3/rng-seed-manager.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrRlcAmE2eTest");

namespace
{

/**
 * @ingroup tests
 * @brief RAII scope guard that disposes ns-3 objects and destroys Simulator before stack
 *        test mocks go out of scope, even on early assertion failure.
 */
class ScopedSimCleanup
{
  public:
    /**
     * Constructor.
     *
     * @param fn Cleanup functor invoked unconditionally on destruction.
     */
    explicit ScopedSimCleanup(std::function<void()> fn)
        : m_fn(std::move(fn))
    {
    }

    ~ScopedSimCleanup()
    {
        if (m_fn)
        {
            m_fn();
        }
    }

    ScopedSimCleanup(const ScopedSimCleanup&) = delete;
    ScopedSimCleanup& operator=(const ScopedSimCleanup&) = delete;

  private:
    std::function<void()> m_fn; ///< Deferred cleanup action
};

/**
 * Create a packet filled uniformly with @p marker for byte-level integrity checks.
 *
 * @param size Payload length in bytes.
 * @param marker Uniform byte fill value.
 * @return Newly allocated packet.
 */
Ptr<Packet>
MakeUniformSduPacket(uint32_t size, uint8_t marker)
{
    std::vector<uint8_t> buf(size, marker);
    return Create<Packet>(buf.data(), size);
}

/**
 * Build a complete single-SDU NrRlcAm AMD DATA PDU with NrRlcTag attached.
 *
 * @param sn 10-bit sequence number.
 * @param payloadBytes SDU payload length in bytes.
 * @param marker Fill byte value.
 * @param poll True to set the polling bit.
 * @return Serialized AMD DATA PDU packet.
 */
Ptr<Packet>
MakeNrRlcAmDataPdu(uint16_t sn, uint32_t payloadBytes, uint8_t marker, bool poll)
{
    Ptr<Packet> p = MakeUniformSduPacket(payloadBytes, marker);
    NrRlcAmHeader hdr;
    hdr.SetDataPdu();
    hdr.SetSequenceNumber(nr::SequenceNumber10(sn));
    hdr.SetResegmentationFlag(NrRlcAmHeader::PDU);
    hdr.SetLastSegmentFlag(NrRlcAmHeader::LAST_PDU_SEGMENT);
    hdr.SetSegmentOffset(0);
    hdr.SetFramingInfo(NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE);
    hdr.SetPollingBit(poll ? NrRlcAmHeader::STATUS_REPORT_IS_REQUESTED
                           : NrRlcAmHeader::STATUS_REPORT_NOT_REQUESTED);
    hdr.PushExtensionBit(NrRlcAmHeader::DATA_FIELD_FOLLOWS);
    p->AddHeader(hdr);
    NrRlcTag tag(Simulator::Now());
    p->AddByteTag(tag, 1, hdr.GetSerializedSize());
    return p;
}

/**
 * Build a serialized NrRlcAm STATUS PDU carrying @p ackSn and @p nacks.
 *
 * @param ackSn ACK_SN value.
 * @param nacks List of NACKed sequence numbers.
 * @return Serialized STATUS PDU packet with NrRlcTag attached.
 */
Ptr<Packet>
MakeNrRlcAmStatusPdu(uint16_t ackSn, const std::vector<int>& nacks)
{
    NrRlcAmHeader hdr;
    hdr.SetControlPdu(NrRlcAmHeader::STATUS_PDU);
    hdr.SetAckSn(nr::SequenceNumber10(ackSn));
    for (int n : nacks)
    {
        hdr.PushNack(n);
    }
    Ptr<Packet> p = Create<Packet>();
    p->AddHeader(hdr);
    NrRlcTag tag(Simulator::Now());
    p->AddByteTag(tag, 1, hdr.GetSerializedSize());
    return p;
}

/**
 * Build a complete single-SDU NrNtnRlcAm AMD DATA PDU with NrRlcTag attached.
 *
 * @param is18Bit True for 18-bit SN, false for 12-bit SN.
 * @param sn Sequence number.
 * @param payloadBytes SDU payload length in bytes.
 * @param marker Fill byte value.
 * @param poll True to set the polling bit.
 * @return Serialized NrNtnRlcAm DATA PDU packet.
 */
Ptr<Packet>
MakeNrNtnRlcAmDataPdu(bool is18Bit, uint32_t sn, uint32_t payloadBytes, uint8_t marker, bool poll)
{
    NrNtnRlcAmHeader hdr;
    hdr.SetDataPdu(is18Bit);
    hdr.SetSequenceNumber(sn);
    hdr.SetSegmentationInfo(NrNtnRlcAmHeader::SI_COMPLETE);
    hdr.SetPollingBit(poll);
    Ptr<Packet> p = MakeUniformSduPacket(payloadBytes, marker);
    p->AddHeader(hdr);
    NrRlcTag tag(Simulator::Now());
    p->AddByteTag(tag, 1, hdr.GetSerializedSize());
    return p;
}

/**
 * Build a new-TX UL DCI message for RNTI 1 with transport block size @p tbSize.
 *
 * @param tbSize Transport block size in bytes.
 * @param harqId HARQ process ID.
 * @return Newly constructed NrUlDciMessage.
 */
Ptr<NrUlDciMessage>
MakeTestUlDci(uint32_t tbSize, uint8_t harqId)
{
    auto dci = std::make_shared<DciInfoElementTdma>(1,
                                                    DciInfoElementTdma::UL,
                                                    1,
                                                    12,
                                                    10,
                                                    1,
                                                    nullptr,
                                                    tbSize,
                                                    1,
                                                    0,
                                                    DciInfoElementTdma::DATA,
                                                    0,
                                                    1);
    dci->m_harqProcess = harqId;
    Ptr<NrUlDciMessage> msg = Create<NrUlDciMessage>(dci);
    msg->SetKDelay(0);
    return msg;
}

/**
 * Build a UE logical channel configuration for SRB1 (LCID 1) or an AM DRB (LCID 3).
 *
 * @param lcid Logical channel ID (1 for SRB1, 3 for AM DRB).
 * @param lcg Logical channel group (0 for SRB1, 1 for AM DRB).
 * @return Logical channel configuration.
 */
NrUeCmacSapProvider::LogicalChannelConfig
MakeTestLcConfig(uint8_t lcid, uint8_t lcg)
{
    NrUeCmacSapProvider::LogicalChannelConfig lc{};
    lc.priority = (lcid == 1) ? 1 : 2;
    lc.fiveQi = (lcid == 1) ? NrQosFlow::GBR_CONV_VOICE : NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
    lc.prioritizedBitRateKbps = (lcid == 1) ? 65535 : 1000;
    lc.bucketSizeDurationMs = (lcid == 1) ? 65535 : 100;
    lc.logicalChannelGroup = lcg;
    return lc;
}

/**
 * @ingroup tests
 * @brief Timestamped snapshot of a BufferStatusReport emitted by an AM RLC entity.
 */
struct AmBsrEvent
{
    Time time{Seconds(0)};     ///< Simulation timestamp of BSR call
    uint8_t lcid{0};           ///< Logical channel ID
    uint32_t txQueueSize{0};   ///< Reported TX queue size in bytes
    uint32_t retxQueueSize{0}; ///< Reported RETX queue size in bytes
    uint16_t statusPduSize{0}; ///< Reported STATUS PDU size in bytes
};

/**
 * @ingroup tests
 * @brief Snapshot of a PDU transmitted by NrRlcAm or NrNtnRlcAm.
 */
struct AmTxPduEvent
{
    Time time{Seconds(0)};       ///< Simulation timestamp of TransmitPdu
    bool isData{true};           ///< True for DATA PDU, false for STATUS PDU
    uint32_t sn{0};              ///< DATA SN or STATUS ACK_SN
    uint32_t pduBytes{0};        ///< Serialized RLC PDU size in bytes
    uint8_t framingInfo{0};      ///< NrRlcAm FI field (unused for NrNtnRlcAm)
    std::vector<uint32_t> nacks; ///< NACKed SNs (STATUS PDUs only)
};

/**
 * @ingroup tests
 * @brief RLC SAP user verifying delivered SDU sizes, markers, and byte uniformity.
 */
class AmSduSink : public NrRlcSapUser
{
  public:
    void ReceivePdcpPdu(Ptr<Packet> p) override
    {
        const uint32_t sz = p->GetSize();
        std::vector<uint8_t> buf(sz);
        if (sz > 0)
        {
            p->CopyData(buf.data(), sz);
        }
        const uint8_t marker = (sz > 0) ? buf[0] : 0;
        const bool uniform =
            std::all_of(buf.begin(), buf.end(), [marker](uint8_t b) { return b == marker; });
        rxSizes.push_back(sz);
        rxMarkers.push_back(marker);
        rxUniform.push_back(uniform);
        rxTimes.push_back(Simulator::Now());
    }

    std::vector<uint32_t> rxSizes;  ///< Delivered SDU sizes
    std::vector<uint8_t> rxMarkers; ///< Leading fill byte of each delivered SDU
    std::vector<bool> rxUniform;    ///< True if every byte of the SDU matched its marker
    std::vector<Time> rxTimes;      ///< Delivery timestamps
};

/**
 * @ingroup tests
 * @brief MAC SAP spy capturing BSRs and transmitted PDUs for NrRlcAm or NrNtnRlcAm, with
 *        optional forwarding to real NrUeMac or direct peer RLC delivery.
 */
class AmRlcSpyMacProvider : public NrMacSapProvider
{
  public:
    /**
     * Constructor.
     *
     * @param ntnHeader True when attached to NrNtnRlcAm, false for NrRlcAm.
     */
    explicit AmRlcSpyMacProvider(bool ntnHeader = false)
        : isNtn(ntnHeader)
    {
    }

    void TransmitPdu(TransmitPduParameters params) override
    {
        AmTxPduEvent ev;
        ev.time = Simulator::Now();
        ev.pduBytes = params.pdu->GetSize();
        if (isNtn)
        {
            NrNtnRlcAmHeader hdr;
            params.pdu->PeekHeader(hdr);
            ev.isData = hdr.IsDataPdu();
            if (ev.isData)
            {
                ev.sn = hdr.GetSequenceNumber();
                txDatas.push_back(ev);
            }
            else
            {
                ev.sn = hdr.GetAckSn();
                ev.nacks = hdr.GetNacks();
                txStatuses.push_back(ev);
            }
        }
        else
        {
            NrRlcAmHeader hdr;
            params.pdu->PeekHeader(hdr);
            ev.isData = hdr.IsDataPdu();
            if (ev.isData)
            {
                ev.sn = hdr.GetSequenceNumber().GetValue();
                ev.framingInfo = hdr.GetFramingInfo();
                txDatas.push_back(ev);
            }
            else
            {
                ev.sn = hdr.GetAckSn().GetValue();
                int nack = hdr.PopNack();
                while (nack != -1)
                {
                    ev.nacks.push_back(static_cast<uint32_t>(nack));
                    nack = hdr.PopNack();
                }
                txStatuses.push_back(ev);
            }
        }

        if (forward != nullptr)
        {
            forward->TransmitPdu(params);
            return;
        }
        if (ev.isData && dropOnceDataSns.count(ev.sn) > 0)
        {
            dropOnceDataSns.erase(ev.sn);
            return;
        }
        if (peer != nullptr)
        {
            NrMacSapUser::ReceivePduParameters rx{};
            rx.p = params.pdu->Copy();
            rx.rnti = params.rnti;
            rx.lcid = params.lcid;
            peer->ReceivePdu(rx);
        }
    }

    void BufferStatusReport(BufferStatusReportParameters params) override
    {
        AmBsrEvent ev;
        ev.time = Simulator::Now();
        ev.lcid = params.lcid;
        ev.txQueueSize = params.txQueueSize;
        ev.retxQueueSize = params.retxQueueSize;
        ev.statusPduSize = params.statusPduSize;
        bsrLog.push_back(ev);
        lastBsr = params;

        if (forward != nullptr)
        {
            forward->BufferStatusReport(params);
        }
    }

    bool isNtn{false};                      ///< True when decoding NrNtnRlcAmHeader
    NrMacSapProvider* forward{nullptr};     ///< Optional real NrUeMac SAP provider
    NrMacSapUser* peer{nullptr};            ///< Optional direct peer RLC MAC SAP user
    std::set<uint32_t> dropOnceDataSns;     ///< DATA SNs to drop once when forwarding to peer
    BufferStatusReportParameters lastBsr{}; ///< Most recent BSR parameters
    std::vector<AmBsrEvent> bsrLog;         ///< Full timestamped BSR history
    std::vector<AmTxPduEvent> txDatas;      ///< Captured DATA PDUs
    std::vector<AmTxPduEvent> txStatuses;   ///< Captured STATUS PDUs
};

/**
 * @ingroup tests
 * @brief Null CSCHED SAP user for closed-loop single-UE scheduler tests.
 */
class AmTestNullCschedSapUser : public NrMacCschedSapUser
{
  public:
    void CschedCellConfigCnf(const CschedCellConfigCnfParameters&) override
    {
    }

    void CschedUeConfigCnf(const CschedUeConfigCnfParameters&) override
    {
    }

    void CschedLcConfigCnf(const CschedLcConfigCnfParameters&) override
    {
    }

    void CschedLcReleaseCnf(const CschedLcReleaseCnfParameters&) override
    {
    }

    void CschedUeReleaseCnf(const CschedUeReleaseCnfParameters&) override
    {
    }

    void CschedUeConfigUpdateInd(const CschedUeConfigUpdateIndParameters&) override
    {
    }

    void CschedCellConfigUpdateInd(const CschedCellConfigUpdateIndParameters&) override
    {
    }
};

/**
 * @ingroup tests
 * @brief SCHED SAP user collecting UL DATA DCIs generated by NrMacSchedulerTdmaRR.
 */
class AmTestDciCollectorSchedSapUser : public NrMacSchedSapUser
{
  public:
    void SchedConfigInd(const SchedConfigIndParameters& params) override
    {
        for (const auto& alloc : params.m_slotAllocInfo.m_varTtiAllocInfo)
        {
            if (alloc.m_dci && alloc.m_dci->m_format == DciInfoElementTdma::UL &&
                alloc.m_dci->m_type == DciInfoElementTdma::DATA)
            {
                ulDcis.push_back(alloc.m_dci);
            }
        }
    }

    Ptr<const SpectrumModel> GetSpectrumModel() const override
    {
        return nullptr;
    }

    uint32_t GetNumRbPerRbg() const override
    {
        return 1;
    }

    uint8_t GetNumHarqProcess() const override
    {
        return 16;
    }

    uint16_t GetBwpId() const override
    {
        return 0;
    }

    uint16_t GetCellId() const override
    {
        return 1;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    void BuildRarList(SlotAllocInfo&) override
    {
    }

    std::vector<std::shared_ptr<DciInfoElementTdma>> ulDcis; ///< Collected UL DATA DCIs
};

/**
 * @ingroup tests
 * @brief UE PHY SAP spy forwarding SRs and SHORT_BSR CEs to NrMacSchedulerTdmaRR and UL RLC
 *        PDUs to peer gNB RLC, with deterministic SR / UL TB / data drop injection.
 */
class AmTestUlPhySpy : public NrPhySapProvider
{
  public:
    void SendMacPdu(const Ptr<Packet>& p, const SfnSf&, uint8_t, uint16_t) override
    {
        totalMacBytes += p->GetSize();
        NrRadioBearerTag tag;
        if (!p->PeekPacketTag(tag))
        {
            return;
        }
        if (dropEntireUlTb)
        {
            if (tag.GetLcid() == NrMacHeaderFsUl::SHORT_BSR)
            {
                ++droppedBsrTbCount;
                sawShortBsr = true;
            }
            return;
        }
        if (tag.GetLcid() == NrMacHeaderFsUl::SHORT_BSR)
        {
            NrMacShortBsrCe bsr;
            p->PeekHeader(bsr);
            lastBsrLevels[0] = bsr.m_bufferSizeLevel_0;
            lastBsrLevels[1] = bsr.m_bufferSizeLevel_1;
            lastBsrLevels[2] = bsr.m_bufferSizeLevel_2;
            lastBsrLevels[3] = bsr.m_bufferSizeLevel_3;
            sawShortBsr = true;
            if (scheduler != nullptr)
            {
                MacCeElement ce{};
                ce.m_rnti = tag.GetRnti();
                ce.m_macCeType = MacCeElement::BSR;
                ce.m_macCeValue.m_bufferStatus = {bsr.m_bufferSizeLevel_0,
                                                  bsr.m_bufferSizeLevel_1,
                                                  bsr.m_bufferSizeLevel_2,
                                                  bsr.m_bufferSizeLevel_3};
                NrMacSchedSapProvider::SchedUlMacCtrlInfoReqParameters req{};
                req.m_sfnSf = currentSlot;
                req.m_macCeList.push_back(ce);
                scheduler->GetMacSchedSapProvider()->SchedUlMacCtrlInfoReq(req);
            }
            return;
        }

        ++dataSubPduCount;
        if (!dropAllData && gnbRlcPeer != nullptr)
        {
            Ptr<Packet> rlcPdu = p->Copy();
            NrMacHeaderVs macHdr;
            rlcPdu->RemoveHeader(macHdr);
            NrMacSapUser::ReceivePduParameters rx{};
            rx.p = rlcPdu;
            rx.rnti = tag.GetRnti();
            rx.lcid = tag.GetLcid();
            gnbRlcPeer->ReceivePdu(rx);
        }
    }

    void SendControlMessage(Ptr<NrControlMessage> msg) override
    {
        if (msg && msg->GetMessageType() == NrControlMessage::SR)
        {
            ++srCount;
            if (dropNextSrs > 0)
            {
                --dropNextSrs;
                ++droppedSrCount;
                return;
            }
            if (interceptSr)
            {
                return;
            }
            if (scheduler != nullptr)
            {
                NrMacSchedSapProvider::SchedUlSrInfoReqParameters sr{};
                sr.m_snfSf = currentSlot;
                sr.m_srList.push_back(DynamicCast<NrSRMessage>(msg)->GetRNTI());
                scheduler->GetMacSchedSapProvider()->SchedUlSrInfoReq(sr);
            }
        }
    }

    void SendRachPreamble(uint8_t, uint8_t) override
    {
    }

    void SetSlotAllocInfo(const SlotAllocInfo&) override
    {
    }

    void NotifyConnectionSuccessful() override
    {
    }

    BeamId GetBeamId(uint8_t) const override
    {
        return BeamId(0, 0);
    }

    Ptr<const SpectrumModel> GetSpectrumModel() override
    {
        return nullptr;
    }

    uint16_t GetBwpId() const override
    {
        return 0;
    }

    uint16_t GetCellId() const override
    {
        return 1;
    }

    uint32_t GetSymbolsPerSlot() const override
    {
        return 14;
    }

    Time GetSlotPeriod() const override
    {
        return MilliSeconds(1);
    }

    uint32_t GetRbNum() const override
    {
        return 25;
    }

    void RegisterToGnb(uint16_t) override
    {
    }

    uint32_t GetArfcn() const override
    {
        return 0;
    }

    /**
     * Reset per-slot capture counters before processing the next slot.
     */
    void ResetSlotCapture()
    {
        totalMacBytes = 0;
        dataSubPduCount = 0;
        sawShortBsr = false;
    }

    NrMacSapUser* gnbRlcPeer{nullptr};    ///< Optional peer gNB RLC MAC SAP user
    Ptr<NrMacSchedulerNs3> scheduler;     ///< Optional real gNB UL scheduler
    SfnSf currentSlot{0, 0, 0, 0};        ///< Current simulation slot
    bool dropAllData{false};              ///< Drop UL data sub-PDUs when true
    bool dropEntireUlTb{false};           ///< Drop entire UL TB (including SHORT_BSR) when true
    bool interceptSr{false};              ///< Record SR without forwarding to scheduler
    uint32_t dropNextSrs{0};              ///< Number of upcoming SRs to drop on air
    uint32_t droppedSrCount{0};           ///< Total SRs dropped on air
    uint32_t droppedBsrTbCount{0};        ///< Total SHORT_BSR TBs dropped on air
    uint32_t srCount{0};                  ///< Total SRs emitted by UE MAC
    uint32_t totalMacBytes{0};            ///< MAC bytes transmitted in current slot
    uint32_t dataSubPduCount{0};          ///< Non-BSR MAC sub-PDUs transmitted in current slot
    bool sawShortBsr{false};              ///< True if SHORT_BSR was sent in current slot
    uint8_t lastBsrLevels[4]{0, 0, 0, 0}; ///< Most recent decoded SHORT_BSR levels per LCG
};

/**
 * Configure a real NrMacSchedulerTdmaRR for single-UE closed-loop UL scheduling tests.
 *
 * @param scheduler Target TDMA RR scheduler.
 * @param schedUser SCHED SAP user collecting UL DCIs.
 * @param cschedUser CSCHED SAP user.
 * @param lcid Logical channel ID to configure.
 * @param lcg Logical channel group for @p lcid.
 */
void
ConfigureTestUlScheduler(Ptr<NrMacSchedulerTdmaRR> scheduler,
                         AmTestDciCollectorSchedSapUser* schedUser,
                         AmTestNullCschedSapUser* cschedUser,
                         uint8_t lcid,
                         uint8_t lcg)
{
    scheduler->SetAttribute("FixedMcsUl", BooleanValue(true));
    scheduler->SetAttribute("StartingMcsUl", UintegerValue(14));
    scheduler->InstallDlAmc(CreateObject<NrAmc>());
    scheduler->InstallUlAmc(CreateObject<NrAmc>());
    scheduler->SetMacSchedSapUser(schedUser);
    scheduler->SetMacCschedSapUser(cschedUser);

    NrMacCschedSapProvider::CschedCellConfigReqParameters cell{};
    cell.m_dlBandwidth = 25;
    cell.m_ulBandwidth = 25;
    scheduler->GetMacCschedSapProvider()->CschedCellConfigReq(cell);

    NrMacCschedSapProvider::CschedUeConfigReqParameters ueCfg{};
    ueCfg.m_rnti = 1;
    ueCfg.m_beamId = BeamId(0, 0);
    scheduler->GetMacCschedSapProvider()->CschedUeConfigReq(ueCfg);
    scheduler->SetDlCtrlSyms(1);
    scheduler->SetUlCtrlSyms(1);

    NrMacCschedSapProvider::CschedLcConfigReqParameters lcReq{};
    lcReq.m_rnti = 1;
    nr::LogicalChannelConfigListElement_s lcElem{};
    lcElem.m_logicalChannelIdentity = lcid;
    lcElem.m_logicalChannelGroup = lcg;
    lcElem.m_direction = nr::LogicalChannelConfigListElement_s::DIR_BOTH;
    lcElem.m_fiveQi = (lcid == 1) ? NrQosFlow::GBR_CONV_VOICE : NrQosFlow::NGBR_VIDEO_TCP_DEFAULT;
    lcReq.m_logicalChannelConfigList.push_back(lcElem);
    scheduler->GetMacCschedSapProvider()->CschedLcConfigReq(lcReq);
}

/**
 * @ingroup tests
 * @brief Verify (1) both NrRlcAm and NrNtnRlcAm arm m_bsrTimer whenever a STATUS PDU is
 *        triggered (Poll, Reordering/Reassembly expiry, StatusProhibit expiry) so DL-only AM
 *        bearers and idle SRB1 do not strand STATUS reports on a single lost SR, UL DCI, or
 *        bootstrap BSR TB, and (2) NrRlcAm::DoTransmitBufferStatusReport() includes 4 B AM header
 *        overhead in r.txQueueSize while NrRlcAm::DoNotifyTxOpportunity() reports residual BSR
 *        when m_retxBufferSize > 0 or m_txonBufferSize > 0 remains, eliminating 3-way
 *        fragmentation + 40 ms stalls on UL AM DRB packets and 20 ms inter-PDU stalls on UL AM
 *        retransmissions (3GPP TS 38.321 Sec. 5.4.4, 5.4.5; TS 38.322 Sec. 5.5).
 */
class NrRlcAmStatusBsrTimerAndTxResidualBsrTestCase : public TestCase
{
  public:
    NrRlcAmStatusBsrTimerAndTxResidualBsrTestCase()
        : TestCase("NrRlcAm and NrNtnRlcAm STATUS BSR timer and NrRlcAm TX header and residual "
                   "BSR")
    {
    }

  private:
    /// Single-loss mode injected on the initial UL STATUS scheduling attempt.
    enum StatusLossMode
    {
        LOST_SR = 0,
        LOST_UL_DCI = 1,
        LOST_BOOTSTRAP_BSR_TB = 2
    };

    /**
     * Unit test: verify NrRlcAm arms m_bsrTimer on all three STATUS trigger paths (in-window and
     * duplicate Poll, ExpireReorderingTimer, ExpireStatusProhibitTimer) and stops cleanly once
     * the STATUS PDU is sent or when prohibit expires without a pending STATUS.
     *
     * @param lcid Logical channel ID (1 for idle SRB1, 3 for DL-only AM DRB).
     */
    void RunNrRlcAmUnitStatusBsrTimerPaths(uint8_t lcid)
    {
        const std::string baseTag =
            std::string("[NrRlcAm StatusBsrTimer LCID=") + std::to_string(lcid) + "] ";

        // Path 1: Poll trigger (in-window SN=0 P=1, then after idle return, duplicate SN=0 P=1).
        {
            Config::Reset();
            const std::string tag = baseTag + "[Poll] ";
            AmRlcSpyMacProvider spyMac(false);
            AmSduSink rxUser;
            Ptr<NrRlcAm> rxRlc = CreateObject<NrRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (rxRlc)
                {
                    rxRlc->SetNrMacSapProvider(nullptr);
                    rxRlc->SetNrRlcSapUser(nullptr);
                    rxRlc->Dispose();
                    rxRlc = nullptr;
                }
                Simulator::Destroy();
            });

            rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            rxRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(30)));
            rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(25)));
            rxRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(500)));
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(lcid);
            rxRlc->SetNrMacSapProvider(&spyMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            std::size_t bsrBeforeGrant1 = 0;
            std::size_t bsrAfterGrant1 = 0;
            std::size_t bsrAtIdleEnd1 = 0;
            std::size_t bsrBeforeDupPoll = 0;
            std::size_t bsrBeforeGrant2 = 0;
            std::size_t bsrAfterGrant2 = 0;

            // t = 5 ms: in-window polled PDU on idle entity; hold grants across 3 BSR periods.
            Simulator::Schedule(MilliSeconds(5), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrRlcAmDataPdu(0, 20, 0x11, true), 1, lcid});
            });
            Simulator::Schedule(MilliSeconds(70), [&]() {
                bsrBeforeGrant1 = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({20, 0, 0, 0, 1, lcid});
                bsrAfterGrant1 = spyMac.bsrLog.size();
            });
            Simulator::Schedule(MilliSeconds(155), [&]() { bsrAtIdleEnd1 = spyMac.bsrLog.size(); });

            // t = 160 ms: duplicate/out-of-window polled PDU (SN=0 outside [1, 513)).
            Simulator::Schedule(MilliSeconds(160), [&]() {
                bsrBeforeDupPoll = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrRlcAmDataPdu(0, 20, 0x11, true), 1, lcid});
            });
            Simulator::Schedule(MilliSeconds(225), [&]() {
                bsrBeforeGrant2 = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({20, 0, 1, 0, 1, lcid});
                bsrAfterGrant2 = spyMac.bsrLog.size();
            });

            Simulator::Stop(MilliSeconds(300));
            Simulator::Run();

            uint32_t periodic1 = 0;
            for (std::size_t i = 0; i < bsrBeforeGrant1; ++i)
            {
                if (spyMac.bsrLog[i].time > MilliSeconds(5) &&
                    spyMac.bsrLog[i].statusPduSize == 4u && spyMac.bsrLog[i].txQueueSize == 0u &&
                    spyMac.bsrLog[i].retxQueueSize == 0u)
                {
                    ++periodic1;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                periodic1,
                3u,
                tag << "In-window poll must arm m_bsrTimer so periodic STATUS BSRs fire at "
                       "25, 45, 65 ms on idle entity");
            NS_TEST_EXPECT_MSG_EQ(bsrAtIdleEnd1,
                                  bsrAfterGrant1,
                                  tag << "m_bsrTimer must stop cleanly once STATUS #1 is sent");

            uint32_t periodic2 = 0;
            for (std::size_t i = bsrBeforeDupPoll; i < bsrBeforeGrant2; ++i)
            {
                if (spyMac.bsrLog[i].time > MilliSeconds(160) &&
                    spyMac.bsrLog[i].statusPduSize == 4u && spyMac.bsrLog[i].txQueueSize == 0u &&
                    spyMac.bsrLog[i].retxQueueSize == 0u)
                {
                    ++periodic2;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                periodic2,
                3u,
                tag << "Duplicate/out-of-window poll must also arm m_bsrTimer for periodic "
                       "STATUS BSRs");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses.size(),
                                  2u,
                                  tag << "Both STATUS PDUs must be transmitted when granted");
            NS_TEST_EXPECT_MSG_EQ(spyMac.bsrLog.size(),
                                  bsrAfterGrant2,
                                  tag << "No further BSRs may fire after STATUS #2 drains");
        }

        // Path 2: ExpireReorderingTimer() trigger (gap with P=0; no poll bit set).
        {
            Config::Reset();
            const std::string tag = baseTag + "[ReorderingExpiry] ";
            AmRlcSpyMacProvider spyMac(false);
            AmSduSink rxUser;
            Ptr<NrRlcAm> rxRlc = CreateObject<NrRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (rxRlc)
                {
                    rxRlc->SetNrMacSapProvider(nullptr);
                    rxRlc->SetNrRlcSapUser(nullptr);
                    rxRlc->Dispose();
                    rxRlc = nullptr;
                }
                Simulator::Destroy();
            });

            rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            rxRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(30)));
            rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(25)));
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(lcid);
            rxRlc->SetNrMacSapProvider(&spyMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            std::size_t bsrBeforeExpiry = 0;
            std::size_t bsrBeforeGrant = 0;
            std::size_t bsrAfterGrant = 0;

            // t = 5 ms: SN=1 with P=0 (SN=0 missing) arms t-Reordering -> expires at t = 35 ms.
            Simulator::Schedule(MilliSeconds(5), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrRlcAmDataPdu(1, 20, 0x22, false), 1, lcid});
            });
            Simulator::Schedule(MilliSeconds(34),
                                [&]() { bsrBeforeExpiry = spyMac.bsrLog.size(); });
            Simulator::Schedule(MilliSeconds(100), [&]() {
                bsrBeforeGrant = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({20, 0, 0, 0, 1, lcid});
                bsrAfterGrant = spyMac.bsrLog.size();
            });

            Simulator::Stop(MilliSeconds(180));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(bsrBeforeExpiry,
                                  0u,
                                  tag << "Precondition: no BSR before t-Reordering expires");
            uint32_t periodic = 0;
            for (std::size_t i = bsrBeforeExpiry; i < bsrBeforeGrant; ++i)
            {
                if (spyMac.bsrLog[i].time > MilliSeconds(35) &&
                    spyMac.bsrLog[i].statusPduSize == 4u)
                {
                    ++periodic;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                periodic,
                3u,
                tag << "ExpireReorderingTimer() must arm m_bsrTimer so periodic STATUS BSRs "
                       "fire at 55, 75, 95 ms");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses.size(),
                                  1u,
                                  tag << "NACK STATUS PDU must transmit when granted");
            if (!spyMac.txStatuses.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses[0].sn, 2u, tag << "ACK_SN must be 2");
                NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses[0].nacks.size(),
                                      1u,
                                      tag << "Missing SN=0 must be NACKed");
            }
            NS_TEST_EXPECT_MSG_EQ(spyMac.bsrLog.size(),
                                  bsrAfterGrant,
                                  tag << "m_bsrTimer must stop cleanly once STATUS is sent");
        }

        // Path 3: ExpireStatusProhibitTimer() trigger (poll deferred during prohibit after
        // previous m_bsrTimer has already expired and stopped).
        {
            Config::Reset();
            const std::string tag = baseTag + "[StatusProhibitExpiry] ";
            AmRlcSpyMacProvider spyMac(false);
            AmSduSink rxUser;
            Ptr<NrRlcAm> rxRlc = CreateObject<NrRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (rxRlc)
                {
                    rxRlc->SetNrMacSapProvider(nullptr);
                    rxRlc->SetNrRlcSapUser(nullptr);
                    rxRlc->Dispose();
                    rxRlc = nullptr;
                }
                Simulator::Destroy();
            });

            rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            rxRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(30)));
            rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(25)));
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(lcid);
            rxRlc->SetNrMacSapProvider(&spyMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            std::size_t bsrAfterStatus1 = 0;
            std::size_t bsrBeforeProhibitExpiry = 0;
            std::size_t bsrBeforeGrant2 = 0;
            std::size_t bsrAfterGrant2 = 0;

            // t = 5 ms: send STATUS #1 immediately -> arms 25 ms t-StatusProhibit (ends t=30 ms).
            // Any m_bsrTimer from t=5 ms expires at t=25 ms while empty and stops.
            Simulator::Schedule(MilliSeconds(5), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrRlcAmDataPdu(0, 20, 0x31, true), 1, lcid});
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({20, 0, 0, 0, 1, lcid});
                bsrAfterStatus1 = spyMac.bsrLog.size();
            });
            // t = 27 ms: poll arrives while t-StatusProhibit is still active and m_bsrTimer
            // stopped.
            Simulator::Schedule(MilliSeconds(27), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrRlcAmDataPdu(1, 20, 0x32, true), 1, lcid});
            });
            Simulator::Schedule(MilliSeconds(29),
                                [&]() { bsrBeforeProhibitExpiry = spyMac.bsrLog.size(); });
            // Hold grants across 3 BSR timer periods after t = 30 ms (50, 70, 90 ms).
            Simulator::Schedule(MilliSeconds(95), [&]() {
                bsrBeforeGrant2 = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({20, 0, 1, 0, 1, lcid});
                bsrAfterGrant2 = spyMac.bsrLog.size();
            });

            Simulator::Stop(MilliSeconds(170));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(bsrBeforeProhibitExpiry,
                                  bsrAfterStatus1,
                                  tag << "Precondition: no BSR while t-StatusProhibit runs and "
                                         "prior m_bsrTimer stopped");
            uint32_t periodic = 0;
            for (std::size_t i = bsrBeforeProhibitExpiry; i < bsrBeforeGrant2; ++i)
            {
                if (spyMac.bsrLog[i].time > MilliSeconds(30) &&
                    spyMac.bsrLog[i].statusPduSize == 4u)
                {
                    ++periodic;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                periodic,
                3u,
                tag << "ExpireStatusProhibitTimer() must arm m_bsrTimer when m_statusPduRequested "
                       "is true so periodic STATUS BSRs fire at 50, 70, 90 ms");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses.size(),
                                  2u,
                                  tag << "Withheld STATUS #2 must transmit when granted");
            NS_TEST_EXPECT_MSG_EQ(spyMac.bsrLog.size(),
                                  bsrAfterGrant2,
                                  tag << "ExpireStatusProhibitTimer() at t=120 ms with no pending "
                                         "STATUS must not emit BSR or arm m_bsrTimer");
        }
    }

    /**
     * Unit test: verify NrNtnRlcAm arms m_bsrTimer on all four STATUS trigger paths
     * (out-of-window/duplicate Poll, in-window Poll, ExpireReassemblyTimer, and
     * ExpireStatusProhibitTimer) for both 18-bit and 12-bit SN lengths.
     *
     * @param snBits Sequence number bit length (18 or 12).
     */
    void RunNrNtnRlcAmUnitStatusBsrTimerPaths(uint8_t snBits)
    {
        const bool is18 = (snBits >= 18);
        const std::string baseTag =
            std::string("[NrNtnRlcAm StatusBsrTimer ") + std::to_string(snBits) + "b] ";

        // Path 1: Out-of-window / duplicate polled DATA PDU (dist >= GetWindowSize()).
        {
            Config::Reset();
            const std::string tag = baseTag + "[OutOfWindowPoll] ";
            AmRlcSpyMacProvider spyMac(true);
            AmSduSink rxUser;
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (rxRlc)
                {
                    rxRlc->SetNrMacSapProvider(nullptr);
                    rxRlc->SetNrRlcSapUser(nullptr);
                    rxRlc->Dispose();
                    rxRlc = nullptr;
                }
                Simulator::Destroy();
            });

            rxRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
            rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            rxRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(30)));
            rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(25)));
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            rxRlc->SetNrMacSapProvider(&spyMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            std::size_t bsrBeforeDupPoll = 0;
            std::size_t bsrBeforeGrant = 0;
            std::size_t bsrAfterGrant = 0;

            // t = 1 ms: in-order SN=0 with P=0 advances RX_Next=1 without triggering STATUS.
            Simulator::Schedule(MilliSeconds(1), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrNtnRlcAmDataPdu(is18, 0, 20, 0x41, false), 1, 3});
            });
            // t = 5 ms: duplicate SN=0 (dist == mod - 1 >= windowSize) with P=1.
            Simulator::Schedule(MilliSeconds(5), [&]() {
                bsrBeforeDupPoll = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrNtnRlcAmDataPdu(is18, 0, 20, 0x41, true), 1, 3});
            });
            Simulator::Schedule(MilliSeconds(70), [&]() {
                bsrBeforeGrant = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({32, 0, 0, 0, 1, 3});
                bsrAfterGrant = spyMac.bsrLog.size();
            });

            Simulator::Stop(MilliSeconds(160));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(bsrBeforeDupPoll,
                                  0u,
                                  tag << "Precondition: P=0 SDU must not trigger BSR");
            uint32_t periodic = 0;
            for (std::size_t i = bsrBeforeDupPoll; i < bsrBeforeGrant; ++i)
            {
                if (spyMac.bsrLog[i].time > MilliSeconds(5) && spyMac.bsrLog[i].statusPduSize == 6u)
                {
                    ++periodic;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                periodic,
                3u,
                tag << "Duplicate/out-of-window poll must arm m_bsrTimer so periodic 6 B STATUS "
                       "BSRs fire at 25, 45, 65 ms");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses.size(),
                                  1u,
                                  tag << "STATUS PDU must transmit when granted");
            NS_TEST_EXPECT_MSG_EQ(spyMac.bsrLog.size(),
                                  bsrAfterGrant,
                                  tag << "m_bsrTimer must stop cleanly once STATUS is sent");
        }

        // Path 2: In-window polled DATA PDU on completely idle receiver.
        {
            Config::Reset();
            const std::string tag = baseTag + "[InWindowPoll] ";
            AmRlcSpyMacProvider spyMac(true);
            AmSduSink rxUser;
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (rxRlc)
                {
                    rxRlc->SetNrMacSapProvider(nullptr);
                    rxRlc->SetNrRlcSapUser(nullptr);
                    rxRlc->Dispose();
                    rxRlc = nullptr;
                }
                Simulator::Destroy();
            });

            rxRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
            rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            rxRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(30)));
            rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(25)));
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            rxRlc->SetNrMacSapProvider(&spyMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            std::size_t bsrBeforeGrant = 0;
            std::size_t bsrAfterGrant = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrNtnRlcAmDataPdu(is18, 0, 20, 0x42, true), 1, 3});
            });
            Simulator::Schedule(MilliSeconds(70), [&]() {
                bsrBeforeGrant = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({32, 0, 0, 0, 1, 3});
                bsrAfterGrant = spyMac.bsrLog.size();
            });

            Simulator::Stop(MilliSeconds(160));
            Simulator::Run();

            uint32_t periodic = 0;
            for (std::size_t i = 0; i < bsrBeforeGrant; ++i)
            {
                if (spyMac.bsrLog[i].time > MilliSeconds(5) && spyMac.bsrLog[i].statusPduSize == 6u)
                {
                    ++periodic;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                periodic,
                3u,
                tag << "In-window poll must arm m_bsrTimer so periodic 6 B STATUS BSRs fire at "
                       "25, 45, 65 ms");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses.size(),
                                  1u,
                                  tag << "STATUS PDU must transmit when granted");
            NS_TEST_EXPECT_MSG_EQ(spyMac.bsrLog.size(),
                                  bsrAfterGrant,
                                  tag << "m_bsrTimer must stop cleanly once STATUS is sent");
        }

        // Path 3: ExpireReassemblyTimer() trigger (gap with P=0; no poll bit).
        {
            Config::Reset();
            const std::string tag = baseTag + "[ReassemblyExpiry] ";
            AmRlcSpyMacProvider spyMac(true);
            AmSduSink rxUser;
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (rxRlc)
                {
                    rxRlc->SetNrMacSapProvider(nullptr);
                    rxRlc->SetNrRlcSapUser(nullptr);
                    rxRlc->Dispose();
                    rxRlc = nullptr;
                }
                Simulator::Destroy();
            });

            rxRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
            rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            rxRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(30)));
            rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(25)));
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            rxRlc->SetNrMacSapProvider(&spyMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            std::size_t bsrBeforeExpiry = 0;
            std::size_t bsrBeforeGrant = 0;
            std::size_t bsrAfterGrant = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrNtnRlcAmDataPdu(is18, 1, 20, 0x43, false), 1, 3});
            });
            Simulator::Schedule(MilliSeconds(34),
                                [&]() { bsrBeforeExpiry = spyMac.bsrLog.size(); });
            Simulator::Schedule(MilliSeconds(100), [&]() {
                bsrBeforeGrant = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({32, 0, 0, 0, 1, 3});
                bsrAfterGrant = spyMac.bsrLog.size();
            });

            Simulator::Stop(MilliSeconds(180));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(bsrBeforeExpiry,
                                  0u,
                                  tag << "Precondition: no BSR before t-Reassembly expires");
            uint32_t periodic = 0;
            for (std::size_t i = bsrBeforeExpiry; i < bsrBeforeGrant; ++i)
            {
                if (spyMac.bsrLog[i].time > MilliSeconds(35) &&
                    spyMac.bsrLog[i].statusPduSize == 9u)
                {
                    ++periodic;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                periodic,
                3u,
                tag << "ExpireReassemblyTimer() must arm m_bsrTimer so periodic 9 B STATUS BSRs "
                       "fire at 55, 75, 95 ms");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses.size(),
                                  1u,
                                  tag << "NACK STATUS PDU must transmit when granted");
            if (!spyMac.txStatuses.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses[0].sn, 2u, tag << "ACK_SN must be 2");
                NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses[0].nacks.size(),
                                      1u,
                                      tag << "Missing SN=0 must be NACKed");
            }
            NS_TEST_EXPECT_MSG_EQ(spyMac.bsrLog.size(),
                                  bsrAfterGrant,
                                  tag << "m_bsrTimer must stop cleanly once STATUS is sent");
        }

        // Path 4: ExpireStatusProhibitTimer() trigger after prior m_bsrTimer stopped.
        {
            Config::Reset();
            const std::string tag = baseTag + "[StatusProhibitExpiry] ";
            AmRlcSpyMacProvider spyMac(true);
            AmSduSink rxUser;
            Ptr<NrNtnRlcAm> rxRlc = CreateObject<NrNtnRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (rxRlc)
                {
                    rxRlc->SetNrMacSapProvider(nullptr);
                    rxRlc->SetNrRlcSapUser(nullptr);
                    rxRlc->Dispose();
                    rxRlc = nullptr;
                }
                Simulator::Destroy();
            });

            rxRlc->SetAttribute("SnFieldLength", UintegerValue(snBits));
            rxRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            rxRlc->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(30)));
            rxRlc->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(25)));
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            rxRlc->SetNrMacSapProvider(&spyMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            std::size_t bsrAfterStatus1 = 0;
            std::size_t bsrBeforeProhibitExpiry = 0;
            std::size_t bsrBeforeGrant2 = 0;
            std::size_t bsrAfterGrant2 = 0;

            Simulator::Schedule(MilliSeconds(5), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrNtnRlcAmDataPdu(is18, 0, 20, 0x44, true), 1, 3});
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({32, 0, 0, 0, 1, 3});
                bsrAfterStatus1 = spyMac.bsrLog.size();
            });
            Simulator::Schedule(MilliSeconds(27), [&]() {
                rxRlc->GetNrMacSapUser()->ReceivePdu(
                    {MakeNrNtnRlcAmDataPdu(is18, 1, 20, 0x45, true), 1, 3});
            });
            Simulator::Schedule(MilliSeconds(29),
                                [&]() { bsrBeforeProhibitExpiry = spyMac.bsrLog.size(); });
            Simulator::Schedule(MilliSeconds(95), [&]() {
                bsrBeforeGrant2 = spyMac.bsrLog.size();
                rxRlc->GetNrMacSapUser()->NotifyTxOpportunity({32, 0, 1, 0, 1, 3});
                bsrAfterGrant2 = spyMac.bsrLog.size();
            });

            Simulator::Stop(MilliSeconds(170));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(bsrBeforeProhibitExpiry,
                                  bsrAfterStatus1,
                                  tag << "Precondition: no BSR while t-StatusProhibit runs");
            uint32_t periodic = 0;
            for (std::size_t i = bsrBeforeProhibitExpiry; i < bsrBeforeGrant2; ++i)
            {
                if (spyMac.bsrLog[i].time > MilliSeconds(30) &&
                    spyMac.bsrLog[i].statusPduSize == 6u)
                {
                    ++periodic;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                periodic,
                3u,
                tag << "ExpireStatusProhibitTimer() must arm m_bsrTimer when m_statusTriggered "
                       "is true so periodic 6 B STATUS BSRs fire at 50, 70, 90 ms");
            NS_TEST_EXPECT_MSG_EQ(spyMac.txStatuses.size(),
                                  2u,
                                  tag << "Withheld STATUS #2 must transmit when granted");
            NS_TEST_EXPECT_MSG_EQ(spyMac.bsrLog.size(),
                                  bsrAfterGrant2,
                                  tag << "ExpireStatusProhibitTimer() with no pending STATUS must "
                                         "not emit BSR or arm m_bsrTimer");
        }
    }

    /**
     * Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcAm/NrNtnRlcAm test verifying
     * that a single lost SR, lost UL DCI, or lost bootstrap SHORT_BSR TB does not strand a
     * STATUS report on a DL-only AM bearer or idle SRB1.
     *
     * @param useNtnRlc True for NrNtnRlcAm (18-bit SN), false for NrRlcAm.
     * @param lcid Logical channel ID (1 for idle SRB1, 3 for DL-only AM DRB).
     * @param lcg Logical channel group (0 for SRB1, 1 for AM DRB).
     * @param viaReordering True to trigger STATUS via Reordering/Reassembly expiry (P=0 gap),
     *        false to trigger via Poll (P=1).
     * @param lossMode Single UL control/grant loss to inject on the first scheduling attempt.
     */
    void RunClosedLoopStrandedStatusRecovery(bool useNtnRlc,
                                             uint8_t lcid,
                                             uint8_t lcg,
                                             bool viaReordering,
                                             StatusLossMode lossMode)
    {
        Config::Reset();
        const std::string tag =
            std::string("[ClosedLoopStatus ") + (useNtnRlc ? "NrNtnRlcAm" : "NrRlcAm") +
            " LCID=" + std::to_string(lcid) + (viaReordering ? " Reord" : " Poll") +
            (lossMode == LOST_SR ? " LostSR] "
                                 : (lossMode == LOST_UL_DCI ? " LostDCI] " : " LostBsrTB] "));

        AmTestNullCschedSapUser cschedUser;
        AmTestDciCollectorSchedSapUser schedUser;
        AmTestUlPhySpy uePhy;
        AmRlcSpyMacProvider ueSpyMac(useNtnRlc);
        AmRlcSpyMacProvider gnbSpyMac(useNtnRlc);
        AmSduSink ueUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlc> ueRlcBase;
        Ptr<NrRlc> gnbRlcBase;
        Ptr<NrRlcAm> ueAm;
        Ptr<NrRlcAm> gnbAm;
        Ptr<NrNtnRlcAm> ueNtn;
        Ptr<NrNtnRlcAm> gnbNtn;

        ScopedSimCleanup cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            ueSpyMac.forward = nullptr;
            gnbSpyMac.peer = nullptr;
            for (Ptr<NrRlc>* ptr : {&ueRlcBase, &gnbRlcBase})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            ueAm = nullptr;
            gnbAm = nullptr;
            ueNtn = nullptr;
            gnbNtn = nullptr;
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureTestUlScheduler(scheduler, &schedUser, &cschedUser, lcid, lcg);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(0)));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        if (useNtnRlc)
        {
            ueNtn = CreateObject<NrNtnRlcAm>();
            gnbNtn = CreateObject<NrNtnRlcAm>();
            ueNtn->SetAttribute("SnFieldLength", UintegerValue(18));
            ueNtn->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            ueNtn->SetAttribute("ReassemblyTimer", TimeValue(MilliSeconds(25)));
            ueNtn->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(20)));
            gnbNtn->SetAttribute("SnFieldLength", UintegerValue(18));
            gnbNtn->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(10)));
            gnbNtn->SetAttribute("PollPdu", UintegerValue(viaReordering ? 100 : 1));
            gnbNtn->SetAttribute("PollByte", UintegerValue(100000));
            ueRlcBase = ueNtn;
            gnbRlcBase = gnbNtn;
        }
        else
        {
            ueAm = CreateObject<NrRlcAm>();
            gnbAm = CreateObject<NrRlcAm>();
            ueAm->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            ueAm->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(25)));
            ueAm->SetAttribute("StatusProhibitTimer", TimeValue(MilliSeconds(20)));
            gnbAm->SetAttribute("PollRetransmitTimer", TimeValue(Seconds(10)));
            gnbAm->SetAttribute("PollPdu", UintegerValue(viaReordering ? 100 : 1));
            gnbAm->SetAttribute("PollByte", UintegerValue(100000));
            ueRlcBase = ueAm;
            gnbRlcBase = gnbAm;
        }

        ueRlcBase->SetRnti(1);
        ueRlcBase->SetLcId(lcid);
        gnbRlcBase->SetRnti(1);
        gnbRlcBase->SetLcId(lcid);

        ueSpyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlcBase->SetNrMacSapProvider(&ueSpyMac);
        ueRlcBase->SetNrRlcSapUser(&ueUser);
        gnbSpyMac.peer = ueRlcBase->GetNrMacSapUser();
        gnbRlcBase->SetNrMacSapProvider(&gnbSpyMac);
        uePhy.gnbRlcPeer = gnbRlcBase->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeTestLcConfig(lcid, lcg),
                                             ueRlcBase->GetNrMacSapUser());

        if (lossMode == LOST_SR)
        {
            uePhy.dropNextSrs = 1;
        }
        else if (lossMode == LOST_BOOTSTRAP_BSR_TB)
        {
            uePhy.interceptSr = true;
        }

        bool droppedFirstDci = false;
        bool droppedBootstrapTb = false;
        uint32_t statusCountAtBootstrapDrop = 0;

        // t = 1 ms: DL gNB RLC transmits either a polled SN=0 or an unpolled gap (SN=0 dropped,
        // SN=1 delivered, SN=2 still buffered on gNB so SN=1 has P=0).
        Simulator::Schedule(MilliSeconds(1), [&]() {
            if (viaReordering)
            {
                gnbSpyMac.dropOnceDataSns = {0};
                gnbRlcBase->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformSduPacket(40, 0x50), 1, lcid});
                gnbRlcBase->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformSduPacket(40, 0x51), 1, lcid});
                gnbRlcBase->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformSduPacket(40, 0x52), 1, lcid});
                gnbRlcBase->GetNrMacSapUser()->NotifyTxOpportunity({44, 0, 0, 0, 1, lcid});
                gnbRlcBase->GetNrMacSapUser()->NotifyTxOpportunity({44, 0, 1, 0, 1, lcid});
            }
            else
            {
                gnbRlcBase->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformSduPacket(40, 0x60), 1, lcid});
                gnbRlcBase->GetNrMacSapUser()->NotifyTxOpportunity({80, 0, 0, 0, 1, lcid});
            }
        });

        for (uint32_t tMs = 2; tMs <= 120; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);

                if (lossMode == LOST_BOOTSTRAP_BSR_TB && !droppedBootstrapTb && uePhy.srCount > 0)
                {
                    droppedBootstrapTb = true;
                    uePhy.dropEntireUlTb = true;
                    // 8 B bootstrap BSR-only grant fits 5 B SHORT_BSR but not STATUS PDU.
                    ueMac->GetPhySapUser()->ReceiveControlMessage(MakeTestUlDci(8, 7));
                    uePhy.dropEntireUlTb = false;
                    uePhy.interceptSr = false;
                    statusCountAtBootstrapDrop = static_cast<uint32_t>(ueSpyMac.txStatuses.size());
                    return;
                }

                schedUser.ulDcis.clear();
                NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
                req.m_snfSf = uePhy.currentSlot;
                req.m_slotType = LteNrTddSlotType::UL;
                scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
                if (!schedUser.ulDcis.empty())
                {
                    if (lossMode == LOST_UL_DCI && !droppedFirstDci)
                    {
                        droppedFirstDci = true;
                        return;
                    }
                    Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                    dciMsg->SetKDelay(0);
                    ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
                }
            });
        }

        Simulator::Stop(MilliSeconds(125));
        Simulator::Run();

        if (lossMode == LOST_SR)
        {
            NS_TEST_EXPECT_MSG_EQ(uePhy.droppedSrCount,
                                  1u,
                                  tag << "Precondition: initial SR #1 must be dropped once");
        }
        else if (lossMode == LOST_UL_DCI)
        {
            NS_TEST_EXPECT_MSG_EQ(droppedFirstDci,
                                  true,
                                  tag << "Precondition: initial UL DCI #1 must be dropped once");
        }
        else
        {
            NS_TEST_EXPECT_MSG_EQ(uePhy.droppedBsrTbCount,
                                  1u,
                                  tag << "Precondition: bootstrap SHORT_BSR TB must be dropped");
            NS_TEST_EXPECT_MSG_EQ(statusCountAtBootstrapDrop,
                                  0u,
                                  tag << "Precondition: 8 B bootstrap TB must not emit STATUS");
        }

        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            uePhy.srCount,
            2u,
            tag << "Armed m_bsrTimer must re-trigger SR #2 in NrUeMac after single UL loss");
        NS_TEST_EXPECT_MSG_EQ(
            ueSpyMac.txStatuses.size(),
            1u,
            tag << "Stranded STATUS PDU must be recovered and transmitted after m_bsrTimer retry");
        if (viaReordering)
        {
            NS_TEST_EXPECT_MSG_GT(
                gnbSpyMac.lastBsr.retxQueueSize,
                0u,
                tag << "Peer gNB RLC must receive recovered NACK STATUS and queue SN=0 for retx");
        }
        else if (useNtnRlc)
        {
            NS_TEST_EXPECT_MSG_EQ(gnbNtn->GetTxNextAck(),
                                  1u,
                                  tag << "Peer gNB NrNtnRlcAm must advance TX_Next_Ack on "
                                         "recovered STATUS");
        }
        else
        {
            // Verify gNB NrRlcAm ACKed SN=0: delivering a stale duplicate STATUS is unnecessary
            // because UE's emitted STATUS carried ACK_SN=1 with 0 NACKs directly to gNB RLC.
            if (!ueSpyMac.txStatuses.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(ueSpyMac.txStatuses[0].sn,
                                      1u,
                                      tag << "Recovered STATUS PDU must carry ACK_SN=1");
                NS_TEST_EXPECT_MSG_EQ(ueSpyMac.txStatuses[0].nacks.size(),
                                      0u,
                                      tag << "Recovered STATUS PDU must have 0 NACKs");
            }
            NS_TEST_EXPECT_MSG_EQ(ueUser.rxSizes.size(),
                                  1u,
                                  tag << "UE must have delivered DL SDU 0");
        }
    }

    /**
     * Unit test: verify NrRlcAm::DoTransmitBufferStatusReport() adds 4 B AM header overhead when
     * m_txonBufferSize > 0, reports 0 when m_txonBufferSize == 0 even if RETX or STATUS is
     * pending, and drains cleanly on Reestablish().
     */
    void RunUnitTxQueueHeaderOverhead()
    {
        const std::string tag = "[UnitTxHeaderBsr] ";

        // 1A: Single SDU sizes {3, 40, 100, 1400} -> exact S + 4 B and 1-PDU unfragmented drain.
        for (const uint32_t sduBytes : {3u, 40u, 100u, 1400u})
        {
            Config::Reset();
            AmRlcSpyMacProvider txMac(false);
            AmRlcSpyMacProvider rxMac(false);
            AmSduSink rxUser;
            Ptr<NrRlcAm> txRlc = CreateObject<NrRlcAm>();
            Ptr<NrRlcAm> rxRlc = CreateObject<NrRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                txMac.peer = nullptr;
                for (Ptr<NrRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txMac.peer = rxRlc->GetNrMacSapUser();
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrMacSapProvider(&rxMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                {MakeUniformSduPacket(sduBytes, 0x7A), 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.txQueueSize,
                                  sduBytes + 4u,
                                  tag << "Single " << sduBytes
                                      << " B SDU must report txQueueSize == S + 4 B");

            // Granting the exact reported txQueueSize must send 1 complete unsegmented PDU.
            const uint32_t grantBytes = txMac.lastBsr.txQueueSize;
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({grantBytes, 0, 0, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.size(),
                                  1u,
                                  tag << "Exact txQueueSize grant for " << sduBytes
                                      << " B SDU must emit 1 PDU");
            if (!txMac.txDatas.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(txMac.txDatas[0].pduBytes,
                                      sduBytes + 4u,
                                      tag << "Emitted AMD PDU size must equal S + 4 B");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(txMac.txDatas[0].framingInfo),
                    static_cast<uint32_t>(NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE),
                    tag << "Emitted AMD PDU must be unfragmented (FI=00)");
            }
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  1u,
                                  tag << "Peer RX must deliver complete " << sduBytes
                                      << " B SDU in 1 PDU");
            if (!rxUser.rxSizes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[0], sduBytes, tag << "Delivered SDU size");
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[0], true, tag << "Delivered SDU integrity");
            }
        }

        // 1B: Multi-SDU queue bounds + empty m_txonBufferSize must report 0 (never 4) when
        // STATUS or RETX triggers BSR, and Reestablish() must reset txQueueSize to 0.
        {
            Config::Reset();
            AmRlcSpyMacProvider spyMac(false);
            AmSduSink rxUser;
            Ptr<NrRlcAm> rlc = CreateObject<NrRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (rlc)
                {
                    rlc->SetNrMacSapProvider(nullptr);
                    rlc->SetNrRlcSapUser(nullptr);
                    rlc->Dispose();
                    rlc = nullptr;
                }
                Simulator::Destroy();
            });

            rlc->SetRnti(1);
            rlc->SetLcId(3);
            rlc->SetNrMacSapProvider(&spyMac);
            rlc->SetNrRlcSapUser(&rxUser);

            // Empty TX queue + STATUS trigger -> txQueueSize MUST be 0 (not 4).
            rlc->GetNrMacSapUser()->ReceivePdu({MakeNrRlcAmDataPdu(0, 20, 0x10, true), 1, 3});
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.statusPduSize,
                                  4u,
                                  tag << "Precondition: STATUS BSR fired");
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.txQueueSize,
                                  0u,
                                  tag << "Empty m_txonBuffer must report txQueueSize == 0 (not 4) "
                                         "on STATUS-only BSR");
            rlc->GetNrMacSapUser()->NotifyTxOpportunity({20, 0, 0, 0, 1, 3});

            // Multi-SDU queue (2 x 40 B): at least 84 B (+4 B header), at most 88 B (+4 B/SDU).
            rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformSduPacket(40, 0x21), 1, 3});
            rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformSduPacket(40, 0x22), 1, 3});
            NS_TEST_EXPECT_MSG_GT_OR_EQ(spyMac.lastBsr.txQueueSize,
                                        84u,
                                        tag << "2 x 40 B SDUs must include >= 4 B AM header");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(spyMac.lastBsr.txQueueSize,
                                        88u,
                                        tag << "2 x 40 B SDUs must not exceed +4 B per SDU");

            // Drain both SDUs in one grant, then NACK SN=0 -> RETX-only BSR must have tx == 0.
            rlc->GetNrMacSapUser()->NotifyTxOpportunity({100, 0, 1, 0, 1, 3});
            rlc->GetNrMacSapUser()->ReceivePdu({MakeNrRlcAmStatusPdu(1, {0}), 1, 3});
            NS_TEST_EXPECT_MSG_GT(spyMac.lastBsr.retxQueueSize,
                                  0u,
                                  tag << "Precondition: NACK moved SN=0 to retxBuffer");
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.txQueueSize,
                                  0u,
                                  tag << "Empty m_txonBuffer must report txQueueSize == 0 (not 4) "
                                         "on RETX-only BSR");

            // Reestablish() must emit zeroed txQueueSize.
            rlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformSduPacket(30, 0x23), 1, 3});
            rlc->Reestablish();
            NS_TEST_EXPECT_MSG_EQ(spyMac.lastBsr.txQueueSize,
                                  0u,
                                  tag << "Reestablish() must clear txQueueSize to 0");
        }
    }

    /**
     * Unit test: verify NrRlcAm::DoNotifyTxOpportunity() synchronously emits a residual BSR
     * when m_txonBufferSize > 0 remains after partial segmentation or multi-SDU transmission,
     * and when m_retxBufferSize > 0 remains after transmitting a RETX PDU.
     */
    void RunUnitResidualTxAndRetxBsr()
    {
        // 2A: Partial single-SDU TX segmentation -> immediate synchronous residual TX BSR.
        {
            Config::Reset();
            const std::string tag = "[UnitResidualTxSeg] ";
            AmRlcSpyMacProvider txMac(false);
            AmRlcSpyMacProvider rxMac(false);
            AmSduSink rxUser;
            Ptr<NrRlcAm> txRlc = CreateObject<NrRlcAm>();
            Ptr<NrRlcAm> rxRlc = CreateObject<NrRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                txMac.peer = nullptr;
                for (Ptr<NrRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txMac.peer = rxRlc->GetNrMacSapUser();
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrMacSapProvider(&rxMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformSduPacket(100, 0x81), 1, 3});
            const std::size_t bsrBefore = txMac.bsrLog.size();

            // 54 B TxOpp sends 50 B payload + 4 B header, leaving 50 B payload in m_txonBuffer.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({54, 0, 0, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                                  bsrBefore + 1u,
                                  tag << "DoNotifyTxOpportunity() must synchronously emit residual "
                                         "BSR when m_txonBufferSize > 0 remains");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.txQueueSize,
                                  54u,
                                  tag << "Residual TX BSR must report 50 B remaining + 4 B header");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.retxQueueSize,
                                  0u,
                                  tag << "Residual TX BSR retxQueueSize must be 0");

            // Granting the exact reported 54 B completes the SDU cleanly with no extra BSR.
            const std::size_t bsrBeforeDrain = txMac.bsrLog.size();
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({54, 0, 1, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                                  bsrBeforeDrain,
                                  tag << "Completing empty TX buffer must not emit spurious BSR");
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(),
                                  1u,
                                  tag << "Peer RX must reassemble 100 B SDU from 2 segments");
            if (!rxUser.rxSizes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes[0], 100u, tag << "Reassembled SDU size");
                NS_TEST_EXPECT_MSG_EQ(rxUser.rxUniform[0], true, tag << "Reassembled SDU bytes");
            }
        }

        // 2B: Multi-SDU queue where TxOpp drains SDU 0 and leaves SDU 1 -> residual TX BSR.
        {
            Config::Reset();
            const std::string tag = "[UnitResidualTxMultiSdu] ";
            AmRlcSpyMacProvider txMac(false);
            AmRlcSpyMacProvider rxMac(false);
            AmSduSink rxUser;
            Ptr<NrRlcAm> txRlc = CreateObject<NrRlcAm>();
            Ptr<NrRlcAm> rxRlc = CreateObject<NrRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                txMac.peer = nullptr;
                for (Ptr<NrRlcAm>* ptr : {&txRlc, &rxRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                Simulator::Destroy();
            });

            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            rxRlc->SetRnti(1);
            rxRlc->SetLcId(3);
            txMac.peer = rxRlc->GetNrMacSapUser();
            txRlc->SetNrMacSapProvider(&txMac);
            rxRlc->SetNrMacSapProvider(&rxMac);
            rxRlc->SetNrRlcSapUser(&rxUser);

            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformSduPacket(60, 0x82), 1, 3});
            txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu({MakeUniformSduPacket(60, 0x83), 1, 3});
            const std::size_t bsrBefore = txMac.bsrLog.size();

            // 64 B grant takes SDU 0 (60 B + 4 B hdr), leaving 60 B SDU 1 in m_txonBuffer.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 0, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                                  bsrBefore + 1u,
                                  tag << "Residual BSR must fire when second SDU remains queued");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.txQueueSize,
                                  64u,
                                  tag << "Residual BSR must report 60 B SDU 1 + 4 B header");

            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({64, 0, 1, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(rxUser.rxSizes.size(), 2u, tag << "Both SDUs delivered");
        }

        // 2C: Multi-PDU RETX buffer (3 x 44 B NACKed PDUs) -> residual RETX BSR after each retx.
        {
            Config::Reset();
            const std::string tag = "[UnitResidualRetx] ";
            AmRlcSpyMacProvider txMac(false);
            Ptr<NrRlcAm> txRlc = CreateObject<NrRlcAm>();
            ScopedSimCleanup cleanup([&]() {
                if (txRlc)
                {
                    txRlc->SetNrMacSapProvider(nullptr);
                    txRlc->SetNrRlcSapUser(nullptr);
                    txRlc->Dispose();
                    txRlc = nullptr;
                }
                Simulator::Destroy();
            });

            txRlc->SetRnti(1);
            txRlc->SetLcId(3);
            txRlc->SetNrMacSapProvider(&txMac);

            // Emit 3 distinct 44 B AMD PDUs (SN=0, 1, 2).
            for (uint32_t i = 0; i < 3; ++i)
            {
                txRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformSduPacket(40, static_cast<uint8_t>(0x90 + i)), 1, 3});
                txRlc->GetNrMacSapUser()->NotifyTxOpportunity({100, 0, 0, 0, 1, 3});
            }
            NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.size(),
                                  3u,
                                  tag << "Precondition: 3 distinct AMD PDUs emitted");

            // NACK all 3 -> m_retxBufferSize == 3 * 44 = 132 B.
            txRlc->GetNrMacSapUser()->ReceivePdu({MakeNrRlcAmStatusPdu(3, {0, 1, 2}), 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.retxQueueSize,
                                  132u,
                                  tag << "Precondition: 3 NACKed 44 B PDUs report 132 B retx");
            const std::size_t bsr0 = txMac.bsrLog.size();

            // Retx #1 (SN=0, 44 B) -> 88 B remains -> immediate residual BSR.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({200, 0, 1, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                                  bsr0 + 1u,
                                  tag << "Retx #1 must synchronously emit residual BSR (88 B)");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.retxQueueSize,
                                  88u,
                                  tag << "Residual retxQueueSize after Retx #1 must be 88 B");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.txQueueSize, 0u, tag << "txQueueSize must be 0");

            // Retx #2 (SN=1, 44 B) -> 44 B remains -> immediate residual BSR.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({200, 0, 2, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                                  bsr0 + 2u,
                                  tag << "Retx #2 must synchronously emit residual BSR (44 B)");
            NS_TEST_EXPECT_MSG_EQ(txMac.lastBsr.retxQueueSize,
                                  44u,
                                  tag << "Residual retxQueueSize after Retx #2 must be 44 B");

            // Retx #3 (SN=2, 44 B) -> 0 B remains -> no spurious BSR.
            txRlc->GetNrMacSapUser()->NotifyTxOpportunity({200, 0, 3, 0, 1, 3});
            NS_TEST_EXPECT_MSG_EQ(txMac.bsrLog.size(),
                                  bsr0 + 2u,
                                  tag << "Draining last retx PDU must not emit spurious BSR");
            NS_TEST_EXPECT_MSG_EQ(txMac.txDatas.size(),
                                  6u,
                                  tag << "3 initial + 3 retx PDUs must be transmitted");
        }
    }

    /**
     * Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcAm test verifying that UL AM
     * DRB (LCID 3) packets do not suffer mandatory 3-way fragmentation + 40 ms (2*BsrTimer)
     * stalls: (A) on a sufficient UL TB (tbSize = sduBytes + 64) the entire SDU fits in 1
     * unfragmented AMD PDU in a single slot; (B) through closed-loop SR + real TDMA RR
     * scheduler (63 B SR bootstrap TB -> 56 B RLC TxOpp), a 40 B SDU completes in 1 unfragmented
     * PDU and 100/200 B SDUs complete in 2 PDUs within < 15 ms (< 20 ms BsrTimer).
     *
     * @param sduBytes UL SDU payload size in bytes.
     * @param directGrantOnly If true, run only the direct sufficient-TB single-PDU check
     *        (e.g., for 1400 B SDUs exceeding single-slot 25-RB MCS 14 TBS).
     */
    void RunClosedLoopUlAmDrbNoFragmentationOrStall(uint32_t sduBytes, bool directGrantOnly)
    {
        // Part A: Real NrUeMac with a sufficient UL TB (sduBytes + 64 B) must transmit any UL AM
        // DRB SDU in 1 unfragmented AMD PDU (S + 4 B, FI=00) with zero fragmentation or stall.
        {
            Config::Reset();
            const std::string tag = std::string("[DirectUlDrb ") + std::to_string(sduBytes) + "B] ";

            AmTestUlPhySpy uePhy;
            AmRlcSpyMacProvider ueSpyMac(false);
            AmRlcSpyMacProvider gnbSpyMac(false);
            AmSduSink gnbUser;

            Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
            Ptr<NrRlcAm> ueRlc = CreateObject<NrRlcAm>();
            Ptr<NrRlcAm> gnbRlc = CreateObject<NrRlcAm>();

            ScopedSimCleanup cleanup([&]() {
                uePhy.gnbRlcPeer = nullptr;
                ueSpyMac.forward = nullptr;
                for (Ptr<NrRlcAm>* ptr : {&ueRlc, &gnbRlc})
                {
                    if (*ptr)
                    {
                        (*ptr)->SetNrMacSapProvider(nullptr);
                        (*ptr)->SetNrRlcSapUser(nullptr);
                        (*ptr)->Dispose();
                        *ptr = nullptr;
                    }
                }
                if (ueMac)
                {
                    ueMac->Dispose();
                    ueMac = nullptr;
                }
                Simulator::Destroy();
            });

            ueMac->SetNumHarqProcess(16);
            ueMac->SetPhySapProvider(&uePhy);
            ueMac->GetUeCmacSapProvider()->SetRnti(1);

            ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
            ueRlc->SetRnti(1);
            ueRlc->SetLcId(3);
            gnbRlc->SetRnti(1);
            gnbRlc->SetLcId(3);

            ueSpyMac.forward = ueMac->GetUeMacSapProvider();
            ueRlc->SetNrMacSapProvider(&ueSpyMac);
            gnbRlc->SetNrMacSapProvider(&gnbSpyMac);
            gnbRlc->SetNrRlcSapUser(&gnbUser);
            uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
            ueMac->GetUeCmacSapProvider()->AddLc(3,
                                                 MakeTestLcConfig(3, 1),
                                                 ueRlc->GetNrMacSapUser());

            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                {MakeUniformSduPacket(sduBytes, 0x5B), 1, 3});
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            ueMac->GetPhySapUser()->ReceiveControlMessage(MakeTestUlDci(sduBytes + 64u, 0));

            NS_TEST_EXPECT_MSG_EQ(ueSpyMac.txDatas.size(),
                                  1u,
                                  tag << "Sufficient UL TB must transmit UL AM DRB SDU in 1 "
                                         "unfragmented AMD PDU");
            if (!ueSpyMac.txDatas.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(ueSpyMac.txDatas[0].pduBytes,
                                      sduBytes + 4u,
                                      tag << "Single AMD PDU must carry full SDU + 4 B AM header");
                NS_TEST_EXPECT_MSG_EQ(
                    static_cast<uint32_t>(ueSpyMac.txDatas[0].framingInfo),
                    static_cast<uint32_t>(NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE),
                    tag << "Single AMD PDU must not be segmented (FI=00)");
            }
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                                  1u,
                                  tag << "gNB must deliver complete SDU in 1 slot without stall");
            if (!gnbUser.rxSizes.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], sduBytes, tag << "Delivered SDU size");
                NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "Delivered SDU bytes");
            }
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(uePhy.lastBsrLevels[1]),
                                  0u,
                                  tag << "Piggybacked SHORT_BSR must drain to 0");
        }

        if (directGrantOnly)
        {
            return;
        }

        // Part B: Full closed-loop SR + real NrMacSchedulerTdmaRR (63 B SR bootstrap TB -> 56 B
        // RLC TxOpp): 40 B SDU fits in 1 PDU; 100 B / 200 B SDUs finish in 2 PDUs with zero
        // 20 ms / 40 ms BsrTimer stall.
        Config::Reset();
        const std::string tag = std::string("[ClosedLoopUlDrb ") + std::to_string(sduBytes) + "B] ";

        AmTestNullCschedSapUser cschedUser;
        AmTestDciCollectorSchedSapUser schedUser;
        AmTestUlPhySpy uePhy;
        AmRlcSpyMacProvider ueSpyMac(false);
        AmRlcSpyMacProvider gnbSpyMac(false);
        AmSduSink gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcAm> ueRlc = CreateObject<NrRlcAm>();
        Ptr<NrRlcAm> gnbRlc = CreateObject<NrRlcAm>();

        ScopedSimCleanup cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            ueSpyMac.forward = nullptr;
            for (Ptr<NrRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureTestUlScheduler(scheduler, &schedUser, &cschedUser, 3, 1);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(0)));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(300)));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(3);

        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(3);

        ueSpyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&ueSpyMac);
        gnbRlc->SetNrMacSapProvider(&gnbSpyMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(3, MakeTestLcConfig(3, 1), ueRlc->GetNrMacSapUser());

        Simulator::Schedule(MilliSeconds(1), [&]() {
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                {MakeUniformSduPacket(sduBytes, 0x5C), 1, 3});
        });

        // Step only up to t = 15 ms (strictly < BufferStatusReportTimer = 20 ms).
        for (uint32_t tMs = 2; tMs <= 15; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
                schedUser.ulDcis.clear();
                NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
                req.m_snfSf = uePhy.currentSlot;
                req.m_slotType = LteNrTddSlotType::UL;
                scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
                if (!schedUser.ulDcis.empty())
                {
                    Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                    dciMsg->SetKDelay(0);
                    ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
                }
            });
        }

        Simulator::Stop(MilliSeconds(16));
        Simulator::Run();

        const uint32_t expectedPdus = (sduBytes + 4u <= 56u) ? 1u : 2u;
        NS_TEST_EXPECT_MSG_EQ(ueSpyMac.txDatas.size(),
                              expectedPdus,
                              tag << "Closed-loop UL AM DRB packet must finish in " << expectedPdus
                                  << " PDU(s) (no 3-way/tail fragmentation)");
        if (expectedPdus == 1u && !ueSpyMac.txDatas.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(ueSpyMac.txDatas[0].pduBytes,
                                  sduBytes + 4u,
                                  tag << "Single AMD PDU must carry full SDU + 4 B AM header");
            NS_TEST_EXPECT_MSG_EQ(
                static_cast<uint32_t>(ueSpyMac.txDatas[0].framingInfo),
                static_cast<uint32_t>(NrRlcAmHeader::FIRST_BYTE | NrRlcAmHeader::LAST_BYTE),
                tag << "Single AMD PDU must not be segmented (FI=00)");
        }
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              1u,
                              tag << "UL AM DRB packet must deliver before BsrTimer (20 ms) with "
                                     "zero 40 ms stall");
        if (!gnbUser.rxSizes.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], sduBytes, tag << "Delivered SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x5Cu,
                                  tag << "Delivered SDU marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "Delivered SDU integrity");
        }
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(uePhy.lastBsrLevels[1]),
                              0u,
                              tag << "Piggybacked SHORT_BSR must drain to 0");
    }

    /**
     * Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcAm test verifying that after a
     * small first UL grant partially segments an UL AM DRB SDU, residual TX BSR updates NrUeMac
     * synchronously so the piggybacked SHORT_BSR requests the full remaining payload + 4 B header
     * and completes delivery on the very next scheduled slot with zero BsrTimer stall.
     */
    void RunClosedLoopPartialTxGrantNoTailStall()
    {
        Config::Reset();
        const std::string tag = "[ClosedLoopPartialTx] ";
        constexpr uint32_t kSduBytes = 100;

        AmTestNullCschedSapUser cschedUser;
        AmTestDciCollectorSchedSapUser schedUser;
        AmTestUlPhySpy uePhy;
        AmRlcSpyMacProvider ueSpyMac(false);
        AmRlcSpyMacProvider gnbSpyMac(false);
        AmSduSink gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcAm> ueRlc = CreateObject<NrRlcAm>();
        Ptr<NrRlcAm> gnbRlc = CreateObject<NrRlcAm>();

        ScopedSimCleanup cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            ueSpyMac.forward = nullptr;
            for (Ptr<NrRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureTestUlScheduler(scheduler, &schedUser, &cschedUser, 3, 1);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(0)));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(300)));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(3);

        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(3);

        ueSpyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&ueSpyMac);
        gnbRlc->SetNrMacSapProvider(&gnbSpyMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(3, MakeTestLcConfig(3, 1), ueRlc->GetNrMacSapUser());

        uint8_t bsrLevelAfterPartialGrant = 0;

        // t = 1 ms: enqueue 100 B SDU; intercept SR so we inject an exact 62 B partial TB at t=2.
        Simulator::Schedule(MilliSeconds(1), [&]() {
            uePhy.interceptSr = true;
            ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                {MakeUniformSduPacket(kSduBytes, 0x6D), 1, 3});
        });

        // t = 2 ms: 62 B UL TB -> 55 B TxOpp -> 51 B payload + 4 B hdr, leaving 49 B payload.
        // Residual TX BSR must advertise 49 + 4 = 53 B so piggybacked SHORT_BSR feeds scheduler.
        Simulator::Schedule(MilliSeconds(2), [&]() {
            uePhy.ResetSlotCapture();
            uePhy.currentSlot.Add(1);
            ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
            ueMac->GetPhySapUser()->ReceiveControlMessage(MakeTestUlDci(62, 0));
            bsrLevelAfterPartialGrant = uePhy.lastBsrLevels[1];
            uePhy.interceptSr = false;
        });

        // Step real scheduler from t = 3..15 ms (strictly < 20 ms BufferStatusReportTimer).
        for (uint32_t tMs = 3; tMs <= 15; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
                schedUser.ulDcis.clear();
                NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
                req.m_snfSf = uePhy.currentSlot;
                req.m_slotType = LteNrTddSlotType::UL;
                scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
                if (!schedUser.ulDcis.empty())
                {
                    Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                    dciMsg->SetKDelay(0);
                    ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
                }
            });
        }

        Simulator::Stop(MilliSeconds(16));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            NrMacShortBsrCe::FromLevelToBytes(bsrLevelAfterPartialGrant),
            60u,
            tag << "Piggybacked SHORT_BSR after 62 B partial TB must reflect 49 B residual + "
                   "4 B RLC hdr + 2 B MAC subhdr + 5 B SHORT_BSR (>= 60 B)");
        NS_TEST_EXPECT_MSG_EQ(ueSpyMac.txDatas.size(),
                              2u,
                              tag << "100 B SDU after 62 B partial grant must finish in exactly "
                                     "2 PDUs (no tail fragmentation)");
        NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes.size(),
                              1u,
                              tag << "100 B SDU must complete delivery before 20 ms BsrTimer");
        if (!gnbUser.rxSizes.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[0], kSduBytes, tag << "Reassembled SDU size");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[0]),
                                  0x6Du,
                                  tag << "Reassembled SDU marker");
            NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[0], true, tag << "Reassembled SDU integrity");
        }
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(uePhy.lastBsrLevels[1]),
                              0u,
                              tag << "Final SHORT_BSR must drain to 0");
    }

    /**
     * Closed-loop real NrMacSchedulerTdmaRR <-> NrUeMac <-> NrRlcAm test verifying that multiple
     * NACKed UL AM PDUs retransmit in consecutive scheduled slots without 20 ms BsrTimer
     * inter-PDU stalls.
     *
     * @param lcid Logical channel ID (1 for SRB1, 3 for AM DRB).
     * @param lcg Logical channel group (0 for SRB1, 1 for AM DRB).
     */
    void RunClosedLoopMultiRetxNoInterPduStalls(uint8_t lcid, uint8_t lcg)
    {
        Config::Reset();
        const std::string tag =
            std::string("[ClosedLoopMultiRetx LCID=") + std::to_string(lcid) + "] ";
        constexpr uint32_t kSduBytes = 40;

        AmTestNullCschedSapUser cschedUser;
        AmTestDciCollectorSchedSapUser schedUser;
        AmTestUlPhySpy uePhy;
        AmRlcSpyMacProvider ueSpyMac(false);
        AmRlcSpyMacProvider gnbSpyMac(false);
        AmSduSink gnbUser;

        Ptr<NrMacSchedulerTdmaRR> scheduler = CreateObject<NrMacSchedulerTdmaRR>();
        Ptr<NrUeMac> ueMac = CreateObject<NrUeMac>();
        Ptr<NrRlcAm> ueRlc = CreateObject<NrRlcAm>();
        Ptr<NrRlcAm> gnbRlc = CreateObject<NrRlcAm>();

        ScopedSimCleanup cleanup([&]() {
            uePhy.gnbRlcPeer = nullptr;
            uePhy.scheduler = nullptr;
            ueSpyMac.forward = nullptr;
            for (Ptr<NrRlcAm>* ptr : {&ueRlc, &gnbRlc})
            {
                if (*ptr)
                {
                    (*ptr)->SetNrMacSapProvider(nullptr);
                    (*ptr)->SetNrRlcSapUser(nullptr);
                    (*ptr)->Dispose();
                    *ptr = nullptr;
                }
            }
            if (ueMac)
            {
                ueMac->Dispose();
                ueMac = nullptr;
            }
            if (scheduler)
            {
                scheduler->Dispose();
                scheduler = nullptr;
            }
            Simulator::Destroy();
        });

        ConfigureTestUlScheduler(scheduler, &schedUser, &cschedUser, lcid, lcg);

        ueMac->SetAttribute("SrProhibitTimer", TimeValue(MilliSeconds(0)));
        ueMac->SetNumHarqProcess(16);
        ueMac->SetPhySapProvider(&uePhy);
        ueMac->GetUeCmacSapProvider()->SetRnti(1);

        ueRlc->SetAttribute("BufferStatusReportTimer", TimeValue(MilliSeconds(20)));
        ueRlc->SetAttribute("PollRetransmitTimer", TimeValue(MilliSeconds(300)));
        ueRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        ueRlc->SetAttribute("TxOpportunityForRetxAlwaysBigEnough", BooleanValue(false));
        ueRlc->SetRnti(1);
        ueRlc->SetLcId(lcid);

        gnbRlc->SetAttribute("ReorderingTimer", TimeValue(MilliSeconds(150)));
        gnbRlc->SetRnti(1);
        gnbRlc->SetLcId(lcid);

        ueSpyMac.forward = ueMac->GetUeMacSapProvider();
        ueRlc->SetNrMacSapProvider(&ueSpyMac);
        gnbRlc->SetNrMacSapProvider(&gnbSpyMac);
        gnbRlc->SetNrRlcSapUser(&gnbUser);
        uePhy.gnbRlcPeer = gnbRlc->GetNrMacSapUser();
        uePhy.scheduler = scheduler;
        ueMac->GetUeCmacSapProvider()->AddLc(lcid,
                                             MakeTestLcConfig(lcid, lcg),
                                             ueRlc->GetNrMacSapUser());

        // Phase 1: send 4 individual 40 B SDUs via direct 100 B grants; drop SN=0, 1, 2 on air
        // and deliver SN=3 so gNB awaits all 3 retransmissions.
        for (uint32_t i = 0; i < 4; ++i)
        {
            Simulator::Schedule(MilliSeconds(1 + i * 5), [&, i]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                uePhy.interceptSr = true;
                uePhy.dropAllData = (i < 3);
                ueRlc->GetNrRlcSapProvider()->TransmitPdcpPdu(
                    {MakeUniformSduPacket(kSduBytes, static_cast<uint8_t>(0xA1 + i)), 1, lcid});
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
                ueMac->GetPhySapUser()->ReceiveControlMessage(
                    MakeTestUlDci(100, static_cast<uint8_t>(i)));
                uePhy.dropAllData = false;
                uePhy.interceptSr = false;
            });
        }

        std::size_t txCountBeforeStatus = 0;
        std::size_t bsrQuietStart = 0;
        std::size_t bsrQuietEnd = 0;

        Simulator::Schedule(MilliSeconds(40), [&]() { bsrQuietStart = ueSpyMac.bsrLog.size(); });
        Simulator::Schedule(MilliSeconds(58), [&]() { bsrQuietEnd = ueSpyMac.bsrLog.size(); });

        // Phase 2: t = 60 ms: STATUS(ACK_SN=4, NACK={0, 1, 2}) moves 3 PDUs (132 B) into retx.
        Simulator::Schedule(MilliSeconds(60), [&]() {
            txCountBeforeStatus = ueSpyMac.txDatas.size();
            ueRlc->GetNrMacSapUser()->ReceivePdu({MakeNrRlcAmStatusPdu(4, {0, 1, 2}), 1, lcid});
        });

        // Step closed-loop scheduler + UE MAC ONLY for 18 ms (t = 61..78 ms, strictly < 20 ms
        // BufferStatusReportTimer). Any 20 ms inter-PDU stall prevents SN=1 and SN=2 recovery.
        for (uint32_t tMs = 61; tMs <= 78; ++tMs)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&]() {
                uePhy.ResetSlotCapture();
                uePhy.currentSlot.Add(1);
                ueMac->GetPhySapUser()->SlotIndication(uePhy.currentSlot);
                schedUser.ulDcis.clear();
                NrMacSchedSapProvider::SchedUlTriggerReqParameters req{};
                req.m_snfSf = uePhy.currentSlot;
                req.m_slotType = LteNrTddSlotType::UL;
                scheduler->GetMacSchedSapProvider()->SchedUlTriggerReq(req);
                if (!schedUser.ulDcis.empty())
                {
                    Ptr<NrUlDciMessage> dciMsg = Create<NrUlDciMessage>(schedUser.ulDcis.front());
                    dciMsg->SetKDelay(0);
                    ueMac->GetPhySapUser()->ReceiveControlMessage(dciMsg);
                }
            });
        }

        Simulator::Stop(MilliSeconds(79));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(txCountBeforeStatus,
                              4u,
                              tag << "Precondition: 4 unfragmented initial AMD PDUs (SN=0..3)");
        NS_TEST_EXPECT_MSG_EQ(bsrQuietEnd,
                              bsrQuietStart,
                              tag << "Precondition: m_bsrTimer stopped while idle before STATUS");
        NS_TEST_EXPECT_MSG_EQ(
            ueSpyMac.txDatas.size(),
            txCountBeforeStatus + 3u,
            tag << "All 3 NACKed PDUs must retransmit within 18 ms (< 20 ms BsrTimer) with zero "
                   "inter-PDU stalls");
        NS_TEST_EXPECT_MSG_EQ(
            gnbUser.rxSizes.size(),
            4u,
            tag << "gNB must deliver all 4 SDUs in order within 18 ms after STATUS NACK={0,1,2}");
        if (gnbUser.rxSizes.size() == 4u)
        {
            for (uint32_t i = 0; i < 4; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(gnbUser.rxSizes[i], kSduBytes, tag << "SDU " << i << " size");
                NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(gnbUser.rxMarkers[i]),
                                      static_cast<uint32_t>(0xA1 + i),
                                      tag << "SDU " << i << " marker");
                NS_TEST_EXPECT_MSG_EQ(gnbUser.rxUniform[i],
                                      true,
                                      tag << "SDU " << i << " integrity");
            }
        }
        NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(uePhy.lastBsrLevels[lcg]),
                              0u,
                              tag << "Final SHORT_BSR must drain to 0 after SN=2 retx");
    }

    void DoRun() override
    {
        RunNrRlcAmUnitStatusBsrTimerPaths(1);
        RunNrRlcAmUnitStatusBsrTimerPaths(3);

        RunNrNtnRlcAmUnitStatusBsrTimerPaths(18);
        RunNrNtnRlcAmUnitStatusBsrTimerPaths(12);

        RunClosedLoopStrandedStatusRecovery(false, 1, 0, false, LOST_SR);
        RunClosedLoopStrandedStatusRecovery(false, 1, 0, false, LOST_UL_DCI);
        RunClosedLoopStrandedStatusRecovery(false, 1, 0, false, LOST_BOOTSTRAP_BSR_TB);
        RunClosedLoopStrandedStatusRecovery(false, 3, 1, false, LOST_SR);
        RunClosedLoopStrandedStatusRecovery(false, 3, 1, true, LOST_SR);

        RunClosedLoopStrandedStatusRecovery(true, 3, 1, false, LOST_SR);
        RunClosedLoopStrandedStatusRecovery(true, 3, 1, false, LOST_UL_DCI);
        RunClosedLoopStrandedStatusRecovery(true, 3, 1, false, LOST_BOOTSTRAP_BSR_TB);
        RunClosedLoopStrandedStatusRecovery(true, 3, 1, true, LOST_SR);

        RunUnitTxQueueHeaderOverhead();
        RunUnitResidualTxAndRetxBsr();

        RunClosedLoopUlAmDrbNoFragmentationOrStall(40, false);
        RunClosedLoopUlAmDrbNoFragmentationOrStall(100, false);
        RunClosedLoopUlAmDrbNoFragmentationOrStall(200, false);
        RunClosedLoopUlAmDrbNoFragmentationOrStall(1400, true);

        RunClosedLoopPartialTxGrantNoTailStall();

        RunClosedLoopMultiRetxNoInterPduStalls(1, 0);
        RunClosedLoopMultiRetxNoInterPduStalls(3, 1);
    }
};

} // namespace

NrRlcAmE2eTestSuite::NrRlcAmE2eTestSuite()
    : TestSuite("nr-rlc-am-e2e", Type::SYSTEM)
{
    // NS_LOG_INFO ("Creating NrRlcAmE2eTestSuite");

    AddTestCase(new NrRlcAmStatusBsrTimerAndTxResidualBsrTestCase(), TestCase::Duration::QUICK);

    double losses[] = {0.0, 0.05, 0.10, 0.15, 0.25, 0.50, 0.75, 0.90, 0.95};
    uint32_t runs[] = {
        1111,  2222,  3333,  4444,  5555,  6666,  7777,  8888,  9999,  11110,
        12221, 13332, 14443, 15554, 16665, 17776, 18887, 19998, 21109, 22220,
        23331, 24442, 25553, 26664, 27775, 28886, 29997, 31108, 32219, 33330,
    };

    for (uint32_t l = 0; l < (sizeof(losses) / sizeof(double)); l++)
    {
        for (uint32_t s = 0; s < (sizeof(runs) / sizeof(uint32_t)); s++)
        {
            for (uint32_t sduArrivalType = 0; sduArrivalType <= 1; ++sduArrivalType)
            {
                std::ostringstream name;
                name << " losses = " << losses[l] * 100 << "%; run = " << runs[s];

                bool bulkSduArrival;
                switch (sduArrivalType)
                {
                case 0:
                    bulkSduArrival = false;
                    name << "; continuous SDU arrival";
                    break;
                case 1:
                    bulkSduArrival = true;
                    name << "; bulk SDU arrival";
                    break;
                default:
                    NS_FATAL_ERROR("unsupported option");
                    break;
                }

                TestCase::Duration testDuration;
                if (l == 1 && s == 0)
                {
                    testDuration = TestCase::Duration::QUICK;
                }
                else if (s <= 4)
                {
                    testDuration = TestCase::Duration::EXTENSIVE;
                }
                else
                {
                    testDuration = TestCase::Duration::TAKES_FOREVER;
                }
                AddTestCase(new NrRlcAmE2eTestCase(name.str(), runs[s], losses[l], bulkSduArrival),
                            testDuration);
            }
        }
    }
}

/**
 * @ingroup nr-test
 * Static variable for test initialization
 */
static NrRlcAmE2eTestSuite nrRlcAmE2eTestSuite;

NrRlcAmE2eTestCase::NrRlcAmE2eTestCase(std::string name,
                                       uint32_t run,
                                       double losses,
                                       bool bulkSduArrival)
    : TestCase(name),
      m_run(run),
      m_losses(losses),
      m_bulkSduArrival(bulkSduArrival),
      m_dlDrops(0),
      m_ulDrops(0)
{
    NS_LOG_INFO("Creating NrRlcAmTestingTestCase: " + name);
}

NrRlcAmE2eTestCase::~NrRlcAmE2eTestCase()
{
}

void
NrRlcAmE2eTestCase::DlDropEvent(Ptr<const Packet> p)
{
    // NS_LOG_FUNCTION (this);
    m_dlDrops++;
}

void
NrRlcAmE2eTestCase::UlDropEvent(Ptr<const Packet> p)
{
    // NS_LOG_FUNCTION (this);
    m_ulDrops++;
}

void
NrRlcAmE2eTestCase::DoRun()
{
    uint16_t numberOfNodes = 1;

    // LogLevel level = (LogLevel) (LOG_LEVEL_ALL | LOG_PREFIX_TIME | LOG_PREFIX_NODE |
    // LOG_PREFIX_FUNC); LogComponentEnable ("NrRlcAmE2eTest", level); LogComponentEnable
    // ("ErrorModel", level); LogComponentEnable ("NrSimpleHelper", level); LogComponentEnable
    // ("NrSimpleNetDevice", level); LogComponentEnable ("SimpleNetDevice", level);
    // LogComponentEnable ("SimpleChannel", level);
    // LogComponentEnable ("NrTestEntities", level);
    // LogComponentEnable ("NrPdcp", level);
    // LogComponentEnable ("NrRlc", level);
    // LogComponentEnable ("NrRlcUm", level);
    // LogComponentEnable ("NrRlcAm", level);

    Config::SetGlobal("RngRun", UintegerValue(m_run));
    Config::SetDefault("ns3::NrRlcAm::PollRetransmitTimer", TimeValue(MilliSeconds(20)));
    Config::SetDefault("ns3::NrRlcAm::ReorderingTimer", TimeValue(MilliSeconds(10)));
    Config::SetDefault("ns3::NrRlcAm::StatusProhibitTimer", TimeValue(MilliSeconds(40)));
    // This test was written for an unlimited transmit buffer (special value of 0)
    Config::SetDefault("ns3::NrRlcAm::MaxTxBufferSize", UintegerValue(0));

    Ptr<NrSimpleHelper> nrSimpleHelper = CreateObject<NrSimpleHelper>();
    // nrSimpleHelper->EnableLogComponents ();
    // nrSimpleHelper->EnableTraces ();

    nrSimpleHelper->SetAttribute("RlcEntity", StringValue("RlcAm"));

    // gNB and UE nodes
    NodeContainer ueNodes;
    NodeContainer gnbNodes;
    gnbNodes.Create(numberOfNodes);
    ueNodes.Create(numberOfNodes);

    // Install NR Devices to the nodes
    NetDeviceContainer nrGnbDevs = nrSimpleHelper->InstallGnbDevice(gnbNodes);
    NetDeviceContainer ueNrDevs = nrSimpleHelper->InstallUeDevice(ueNodes);

    // Note: Just one gNB and UE is supported. Everything is done in InstallGnbDevice and
    // InstallUeDevice

    // Attach one UE per gNB
    // for (uint16_t i = 0; i < numberOfNodes; i++)
    //   {
    //     nrSimpleHelper->Attach (ueNrDevs.Get(i), nrGnbDevs.Get(i));
    //   }

    //   nrSimpleHelper->ActivateEpsBearer (ueNrDevs, NrQosFlow);
    //   (NrQosFlow::NGBR_VIDEO_TCP_DEFAULT), NrQosRule::Default ());

    // Error models: downlink and uplink
    Ptr<RateErrorModel> dlEm = CreateObject<RateErrorModel>();
    // fix the stream so that subsequent test cases get a number from the same stream
    // if RngRun is different, the number shall then be different
    dlEm->AssignStreams(3);
    dlEm->SetAttribute("ErrorRate", DoubleValue(m_losses));
    dlEm->SetAttribute("ErrorUnit", StringValue("ERROR_UNIT_PACKET"));

    //   Ptr<RateErrorModel> ueEm = CreateObjectWithAttributes<RateErrorModel> ("RanVar",
    //   StringValue ("ns3::UniformRandomVariable[Min=0.0|Max=1.0]")); ueEm->SetAttribute
    //   ("ErrorRate", DoubleValue (m_losses)); ueEm->SetAttribute ("ErrorUnit", StringValue
    //   ("ERROR_UNIT_PACKET"));

    // The below hooks will cause drops and receptions to be counted
    ueNrDevs.Get(0)->SetAttribute("ReceiveErrorModel", PointerValue(dlEm));
    ueNrDevs.Get(0)->TraceConnectWithoutContext(
        "PhyRxDrop",
        MakeCallback(&NrRlcAmE2eTestCase::DlDropEvent, this));
    //   nrGnbDevs.Get (0)->SetAttribute ("ReceiveErrorModel", PointerValue (gnbEm));
    //   nrGnbDevs.Get (0)->TraceConnectWithoutContext ("PhyRxDrop", MakeCallback
    //   (&NrRlcAmE2eTestCase::GnbDropEvent, this));

    uint32_t sduSizeBytes = 100;
    uint32_t numSdu = 1000;
    double sduStartTimeSeconds = 0.100;
    double sduStopTimeSeconds;
    double sduArrivalTimeSeconds;
    uint32_t dlTxOppSizeBytes = 150;
    double dlTxOpprTimeSeconds = 0.003;
    uint32_t ulTxOppSizeBytes = 140;
    double ulTxOpprTimeSeconds = 0.003;

    if (m_bulkSduArrival)
    {
        sduStopTimeSeconds = sduStartTimeSeconds + 0.010;
    }
    else
    {
        sduStopTimeSeconds = sduStartTimeSeconds + 10;
    }
    sduArrivalTimeSeconds = (sduStopTimeSeconds - sduStartTimeSeconds) / numSdu;

    // Sending packets from RRC layer
    nrSimpleHelper->m_gnbRrc->SetArrivalTime(Seconds(sduArrivalTimeSeconds));
    nrSimpleHelper->m_gnbRrc->SetPduSize(sduSizeBytes);

    // MAC sends transmission opportunities (TxOpp)
    nrSimpleHelper->m_gnbMac->SetTxOppSize(dlTxOppSizeBytes);
    nrSimpleHelper->m_gnbMac->SetTxOppTime(Seconds(dlTxOpprTimeSeconds));
    nrSimpleHelper->m_gnbMac->SetTxOpportunityMode(NrTestMac::AUTOMATIC_MODE);

    // MAC sends transmission opportunities (TxOpp)
    nrSimpleHelper->m_ueMac->SetTxOppSize(ulTxOppSizeBytes);
    nrSimpleHelper->m_ueMac->SetTxOppTime(Seconds(ulTxOpprTimeSeconds));
    nrSimpleHelper->m_ueMac->SetTxOpportunityMode(NrTestMac::AUTOMATIC_MODE);

    // Start/Stop pseudo-application at RRC layer
    Simulator::Schedule(Seconds(sduStartTimeSeconds), &NrTestRrc::Start, nrSimpleHelper->m_gnbRrc);
    Simulator::Schedule(Seconds(sduStopTimeSeconds), &NrTestRrc::Stop, nrSimpleHelper->m_gnbRrc);

    double maxDlThroughput = (dlTxOppSizeBytes / (dlTxOppSizeBytes + 4.0)) *
                             (dlTxOppSizeBytes / dlTxOpprTimeSeconds) * (1.0 - m_losses);
    const double statusProhibitSeconds = 0.020;
    double pollFrequency = (1.0 / dlTxOpprTimeSeconds) * (1 - m_losses);
    double statusFrequency = std::min(pollFrequency, 1.0 / statusProhibitSeconds);
    const uint32_t numNackSnPerStatusPdu = (ulTxOppSizeBytes * 8 - 14) / 10;
    double maxRetxThroughput =
        ((double)numNackSnPerStatusPdu * (double)dlTxOppSizeBytes) * statusFrequency;
    double throughput = std::min(maxDlThroughput, maxRetxThroughput);
    double totBytes =
        ((sduSizeBytes) * (sduStopTimeSeconds - sduStartTimeSeconds) / sduArrivalTimeSeconds);

    // note: the throughput estimation is valid only for the full buffer
    // case. However, the test sends a finite number of SDUs. Hence, the
    // estimated throughput will only be effective at the beginning of
    // the test. Towards the end of the test, two issues are present:
    //   1) no new data is transmitted, hence less feedback is sent,
    //      hence the transmission rate for the last PDUs to be
    //      retransmitted is much lower. This effect can be best noteed
    //      at very high loss rates, and can be adjusted by timers and
    //      params.
    //   2) throughput is not meaningful, you need to evaluate the time
    //      it takes for all PDUs to be (re)transmitted successfully,
    //      i.e., how long it takes for the TX and reTX queues to deplete.

    // Estimating correctly this effect would require a complex stateful
    // model (e.g., a Markov chain model) so to avoid the hassle we just
    // use a margin here which we empirically determine as something we
    // think reasonable based on the PDU loss rate
    Time margin;
    if (m_losses < 0.07)
    {
        margin = Seconds(0.500);
    }
    else if (m_losses < 0.20)
    {
        margin = Seconds(1);
    }
    else if (m_losses < 0.50)
    {
        margin = Seconds(2);
    }
    else if (m_losses < 0.70)
    {
        margin = Seconds(10);
    }
    else if (m_losses < 0.91)
    {
        margin = Seconds(20);
    }
    else // 0.95
    {
        margin = Seconds(30);
    }
    Time stopTime =
        Seconds(std::max(sduStartTimeSeconds + totBytes / throughput, sduStopTimeSeconds)) + margin;

    NS_LOG_INFO("statusFrequency=" << statusFrequency << ", maxDlThroughput=" << maxDlThroughput
                                   << ", maxRetxThroughput=" << maxRetxThroughput << ", totBytes="
                                   << totBytes << ", stopTime=" << stopTime.As(Time::S));

    Simulator::Stop(stopTime);
    Simulator::Run();

    uint32_t txGnbRrcPdus = nrSimpleHelper->m_gnbRrc->GetTxPdus();
    uint32_t rxUeRrcPdus = nrSimpleHelper->m_ueRrc->GetRxPdus();

    uint32_t txGnbRlcPdus = nrSimpleHelper->m_gnbMac->GetTxPdus();
    uint32_t rxUeRlcPdus = nrSimpleHelper->m_ueMac->GetRxPdus();

    NS_LOG_INFO("Run = " << m_run);
    NS_LOG_INFO("Loss rate (%) = " << uint32_t(m_losses * 100));

    NS_LOG_INFO("RLC PDUs   TX: " << txGnbRlcPdus << "   RX: " << rxUeRlcPdus
                                  << "   LOST: " << m_dlDrops << " ("
                                  << (100.0 * (double)m_dlDrops) / txGnbRlcPdus << "%)");

    NS_TEST_ASSERT_MSG_EQ(txGnbRlcPdus,
                          rxUeRlcPdus + m_dlDrops,
                          "lost RLC PDUs don't match TX + RX");

    NS_LOG_INFO("gNB tx RRC count = " << txGnbRrcPdus);
    NS_LOG_INFO("UE rx RRC count = " << rxUeRrcPdus);

    NS_TEST_ASSERT_MSG_EQ(txGnbRrcPdus,
                          rxUeRrcPdus,
                          "TX PDUs (" << txGnbRrcPdus << ") != RX PDUs (" << rxUeRrcPdus << ")");

    Simulator::Destroy();
}
