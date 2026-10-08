// Copyright (c) 2020 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#include "nr-sl-stats-helper.h"

#include "ns3/abort.h"
#include "ns3/inet-socket-address.h"
#include "ns3/inet6-socket-address.h"
#include "ns3/simulator.h"

#include <sstream>

namespace ns3
{

UeToUePktTxRxOutputStats::UeToUePktTxRxOutputStats()
{
}

void
UeToUePktTxRxOutputStats::SetDb(SQLiteOutput* db, const std::string& tableName)
{
    InitializeTable(db,
                    tableName,
                    {"timeSec DOUBLE NOT NULL",
                     "txRx TEXT NOT NULL",
                     "nodeId INTEGER NOT NULL",
                     "imsi INTEGER NOT NULL",
                     "pktSizeBytes INTEGER NOT NULL",
                     "srcIp TEXT NOT NULL",
                     "srcPort INTEGER NOT NULL",
                     "dstIp TEXT NOT NULL",
                     "dstPort INTEGER NOT NULL",
                     "pktSeqNum INTEGER NOT NULL"});
}

void
UeToUePktTxRxOutputStats::Save(const std::string txRx,
                               const Address& localAddrs,
                               uint32_t nodeId,
                               uint64_t imsi,
                               uint32_t pktSize,
                               const Address& srcAddrs,
                               const Address& dstAddrs,
                               uint32_t seq)
{
    UeToUePktTxRxRow row;
    row.timeSec = Simulator::Now().GetNanoSeconds() / (double)1e9;
    row.txRx = txRx;
    row.nodeId = nodeId;
    row.imsi = imsi;
    row.pktSize = pktSize;
    row.seq = seq;

    std::ostringstream src;
    std::ostringstream dst;
    if (InetSocketAddress::IsMatchingType(srcAddrs))
    {
        auto srcSocket = InetSocketAddress::ConvertFrom(srcAddrs);
        auto dstSocket = InetSocketAddress::ConvertFrom(dstAddrs);
        Ipv4Address srcIp = srcSocket.GetIpv4();
        Ipv4Address dstIp = dstSocket.GetIpv4();
        if (srcIp == Ipv4Address::GetAny())
        {
            // The source address is not set; most likely a TX packet
            srcIp = Ipv4Address::ConvertFrom(localAddrs);
        }
        else if (dstIp == Ipv4Address::GetAny() || dstIp.IsMulticast() || dstIp.IsBroadcast())
        {
            // Use the local address as the destination address
            dstIp = Ipv4Address::ConvertFrom(localAddrs);
        }
        src << srcIp;
        dst << dstIp;
        row.srcPort = srcSocket.GetPort();
        row.dstPort = dstSocket.GetPort();
    }
    else if (Inet6SocketAddress::IsMatchingType(srcAddrs))
    {
        auto srcSocket = Inet6SocketAddress::ConvertFrom(srcAddrs);
        auto dstSocket = Inet6SocketAddress::ConvertFrom(dstAddrs);
        Ipv6Address srcIp = srcSocket.GetIpv6();
        Ipv6Address dstIp = dstSocket.GetIpv6();
        if (srcIp == Ipv6Address::GetAny())
        {
            srcIp = Ipv6Address::ConvertFrom(localAddrs);
        }
        else if (dstIp == Ipv6Address::GetAny() || dstIp.IsMulticast())
        {
            dstIp = Ipv6Address::ConvertFrom(localAddrs);
        }
        src << srcIp;
        dst << dstIp;
        row.srcPort = srcSocket.GetPort();
        row.dstPort = dstSocket.GetPort();
    }
    else
    {
        NS_FATAL_ERROR("Unknown address type!");
    }
    row.srcIp = src.str();
    row.dstIp = dst.str();

    CacheRow(row);
}

void
UeToUePktTxRxOutputStats::BindRow(sqlite3_stmt* stmt, const UeToUePktTxRxRow& row) const
{
    Bind(stmt, 1, row.timeSec);
    Bind(stmt, 2, row.txRx);
    Bind(stmt, 3, row.nodeId);
    Bind(stmt, 4, static_cast<uint32_t>(row.imsi));
    Bind(stmt, 5, row.pktSize);
    Bind(stmt, 6, row.srcIp);
    Bind(stmt, 7, row.srcPort);
    Bind(stmt, 8, row.dstIp);
    Bind(stmt, 9, row.dstPort);
    Bind(stmt, 10, row.seq);
}

UeRlcRxOutputStats::UeRlcRxOutputStats()
{
}

void
UeRlcRxOutputStats::SetDb(SQLiteOutput* db, const std::string& tableName)
{
    InitializeTable(db,
                    tableName,
                    {"timeMs DOUBLE NOT NULL",
                     "imsi INTEGER NOT NULL",
                     "rnti INTEGER NOT NULL",
                     "txRnti INTEGER NOT NULL",
                     "lcid INTEGER NOT NULL",
                     "rxPduSize INTEGER NOT NULL",
                     "delayMicroSec DOUBLE NOT NULL"});
}

void
UeRlcRxOutputStats::Save(uint64_t imsi,
                         uint16_t rnti,
                         uint16_t txRnti,
                         uint8_t lcid,
                         uint32_t rxPduSize,
                         double delaySeconds)
{
    UeRlcRxRow row;
    row.timeMs = Simulator::Now().GetSeconds() * 1000.0;
    row.imsi = imsi;
    row.rnti = rnti;
    row.txRnti = txRnti;
    row.lcid = lcid;
    row.rxPduSize = rxPduSize;
    row.delayMicroSeconds = delaySeconds * 1e6;
    CacheRow(row);
}

void
UeRlcRxOutputStats::BindRow(sqlite3_stmt* stmt, const UeRlcRxRow& row) const
{
    Bind(stmt, 1, row.timeMs);
    Bind(stmt, 2, static_cast<uint32_t>(row.imsi));
    Bind(stmt, 3, row.rnti);
    Bind(stmt, 4, row.txRnti);
    Bind(stmt, 5, static_cast<uint16_t>(row.lcid));
    Bind(stmt, 6, row.rxPduSize);
    Bind(stmt, 7, row.delayMicroSeconds);
}

UeMacPscchTxOutputStats::UeMacPscchTxOutputStats()
{
}

void
UeMacPscchTxOutputStats::SetDb(SQLiteOutput* db, const std::string& tableName)
{
    InitializeTable(db,
                    tableName,
                    {"timeMs DOUBLE NOT NULL",    "imsi INTEGER NOT NULL",
                     "rnti INTEGER NOT NULL",     "frame INTEGER NOT NULL",
                     "subFrame INTEGER NOT NULL", "slot INTEGER NOT NULL",
                     "symStart INTEGER NOT NULL", "symLen INTEGER NOT NULL",
                     "rbStart INTEGER NOT NULL",  "rbLen INTEGER NOT NULL",
                     "priority INTEGER NOT NULL", "mcs INTEGER NOT NULL",
                     "tbSize INTEGER NOT NULL",   "rsvpMs INTEGER NOT NULL",
                     "totSbCh INTEGER NOT NULL",  "sbChStart INTEGER NOT NULL",
                     "sbChLen INTEGER NOT NULL",  "maxNumPerReserve INTEGER NOT NULL",
                     "gapReTx1 INTEGER NOT NULL", "gapReTx2 INTEGER NOT NULL"});
}

void
UeMacPscchTxOutputStats::Save(const SlPscchUeMacStatParameters pscchStatsParams)
{
    CacheRow(pscchStatsParams);
}

void
UeMacPscchTxOutputStats::BindRow(sqlite3_stmt* stmt, const SlPscchUeMacStatParameters& row) const
{
    Bind(stmt, 1, row.timeMs);
    Bind(stmt, 2, static_cast<uint32_t>(row.imsi));
    Bind(stmt, 3, row.rnti);
    Bind(stmt, 4, row.frameNum);
    Bind(stmt, 5, row.subframeNum);
    Bind(stmt, 6, row.slotNum);
    Bind(stmt, 7, row.symStart);
    Bind(stmt, 8, row.symLength);
    Bind(stmt, 9, row.rbStart);
    Bind(stmt, 10, row.rbLength);
    Bind(stmt, 11, row.priority);
    Bind(stmt, 12, row.mcs);
    Bind(stmt, 13, row.tbSize);
    Bind(stmt, 14, row.slResourceReservePeriod);
    Bind(stmt, 15, row.totalSubChannels);
    Bind(stmt, 16, row.slPsschSubChStart);
    Bind(stmt, 17, row.slPsschSubChLength);
    Bind(stmt, 18, row.slMaxNumPerReserve);
    Bind(stmt, 19, row.gapReTx1);
    Bind(stmt, 20, row.gapReTx2);
}

UeMacPsschTxOutputStats::UeMacPsschTxOutputStats()
{
}

void
UeMacPsschTxOutputStats::SetDb(SQLiteOutput* db, const std::string& tableName)
{
    InitializeTable(db, tableName, {"timeMs DOUBLE NOT NULL",
                                    "imsi INTEGER NOT NULL",
                                    "rnti INTEGER NOT NULL",
                                    "srcL2Id INTEGER NOT NULL",
                                    "dstL2Id INTEGER NOT NULL",
                                    "frame INTEGER NOT NULL",
                                    "subFrame INTEGER NOT NULL",
                                    "slot INTEGER NOT NULL",
                                    "symStart INTEGER NOT NULL",
                                    "symLen INTEGER NOT NULL",
                                    "sbChSize INTEGER NOT NULL",
                                    "rbStart INTEGER NOT NULL",
                                    "rbLen INTEGER NOT NULL",
                                    "harqId INTEGER NOT NULL",
                                    "ndi INTEGER NOT NULL",
                                    "firstTx INTEGER NOT NULL",
                                    "rv INTEGER NOT NULL",
                                    "reselCounter INTEGER NOT NULL",
                                    "cReselCounter INTEGER NOT NULL",
                                    "csiReq INTEGER NOT NULL",
                                    "castType INTEGER NOT NULL"});
}

void
UeMacPsschTxOutputStats::Save(const SlPsschUeMacStatParameters psschStatsParams)
{
    CacheRow(psschStatsParams);
}

void
UeMacPsschTxOutputStats::BindRow(sqlite3_stmt* stmt, const SlPsschUeMacStatParameters& row) const
{
    Bind(stmt, 1, row.timeMs);
    Bind(stmt, 2, static_cast<uint32_t>(row.imsi));
    Bind(stmt, 3, row.rnti);
    Bind(stmt, 4, row.srcL2Id);
    Bind(stmt, 5, row.dstL2Id);
    Bind(stmt, 6, row.frameNum);
    Bind(stmt, 7, row.subframeNum);
    Bind(stmt, 8, row.slotNum);
    Bind(stmt, 9, row.symStart);
    Bind(stmt, 10, row.symLength);
    Bind(stmt, 11, row.subChannelSize);
    Bind(stmt, 12, row.rbStart);
    Bind(stmt, 13, row.rbLength);
    Bind(stmt, 14, row.harqId);
    Bind(stmt, 15, row.ndi);
    Bind(stmt, 16, row.firstTx);
    Bind(stmt, 17, row.rv);
    Bind(stmt, 18, row.resoReselCounter);
    Bind(stmt, 19, row.cReselCounter);
    Bind(stmt, 20, row.csiReq);
    Bind(stmt, 21, row.castType);
}

UePhyPscchRxOutputStats::UePhyPscchRxOutputStats()
{
}

void
UePhyPscchRxOutputStats::SetDb(SQLiteOutput* db, const std::string& tableName)
{
    InitializeTable(db,
                    tableName,
                    {"timeMs DOUBLE NOT NULL",
                     "cellId INTEGER NOT NULL",
                     "rnti INTEGER NOT NULL",
                     "bwpId INTEGER NOT NULL",
                     "frame INTEGER NOT NULL",
                     "subFrame INTEGER NOT NULL",
                     "slot INTEGER NOT NULL",
                     "txRnti INTEGER NOT NULL",
                     "dstL2Id INTEGER NOT NULL",
                     "pscchRbStart INTEGER NOT NULL",
                     "pscchRbLen INTEGER NOT NULL",
                     "pscchMcs INTEGER NOT NULL",
                     "avrgSinr DOUBLE NOT NULL",
                     "minSinr DOUBLE NOT NULL",
                     "tbler DOUBLE NOT NULL",
                     "corrupt INTEGER NOT NULL",
                     "psschStartSbCh INTEGER NOT NULL",
                     "psschLenSbCh INTEGER NOT NULL",
                     "maxNumPerReserve INTEGER NOT NULL",
                     "rsvpMs INTEGER NOT NULL"});
}

void
UePhyPscchRxOutputStats::Save(const SlRxCtrlPacketTraceParams pscchStatsParams)
{
    CacheRow(pscchStatsParams);
}

void
UePhyPscchRxOutputStats::BindRow(sqlite3_stmt* stmt, const SlRxCtrlPacketTraceParams& row) const
{
    Bind(stmt, 1, row.m_timeMs);
    Bind(stmt, 2, static_cast<uint32_t>(row.m_cellId));
    Bind(stmt, 3, row.m_rnti);
    Bind(stmt, 4, row.m_bwpId);
    Bind(stmt, 5, row.m_frameNum);
    Bind(stmt, 6, row.m_subframeNum);
    Bind(stmt, 7, row.m_slotNum);
    Bind(stmt, 8, row.m_txRnti);
    Bind(stmt, 9, row.m_dstL2Id);
    Bind(stmt, 10, row.m_rbStart);
    Bind(stmt, 11, row.m_rbAssignedNum);
    Bind(stmt, 12, row.m_mcs);
    Bind(stmt, 13, row.m_sinr);
    Bind(stmt, 14, row.m_sinrMin);
    Bind(stmt, 15, row.m_tbler);
    Bind(stmt, 16, row.m_corrupt ? 1 : 0);
    Bind(stmt, 17, row.m_indexStartSubChannel);
    Bind(stmt, 18, row.m_lengthSubChannel);
    Bind(stmt, 19, row.m_maxNumPerReserve);
    Bind(stmt, 20, row.m_slResourceReservePeriod);
}

UePhyPsschRxOutputStats::UePhyPsschRxOutputStats()
{
}

void
UePhyPsschRxOutputStats::SetDb(SQLiteOutput* db, const std::string& tableName)
{
    InitializeTable(db, tableName, {"timeMs DOUBLE NOT NULL",
                                    "cellId INTEGER NOT NULL",
                                    "rnti INTEGER NOT NULL",
                                    "bwpId INTEGER NOT NULL",
                                    "frame INTEGER NOT NULL",
                                    "subFrame INTEGER NOT NULL",
                                    "slot INTEGER NOT NULL",
                                    "txRnti INTEGER NOT NULL",
                                    "srcL2Id INTEGER NOT NULL",
                                    "dstL2Id INTEGER NOT NULL",
                                    "psschRbStart INTEGER NOT NULL",
                                    "psschRbLen INTEGER NOT NULL",
                                    "psschSymStart INTEGER NOT NULL",
                                    "psschSymLen INTEGER NOT NULL",
                                    "psschMcs INTEGER NOT NULL",
                                    "ndi INTEGER NOT NULL",
                                    "rv INTEGER NOT NULL",
                                    "tbSizeBytes INTEGER NOT NULL",
                                    "avrgSinr DOUBLE NOT NULL",
                                    "minSinr DOUBLE NOT NULL",
                                    "psschTbler DOUBLE NOT NULL",
                                    "psschCorrupt INTEGER NOT NULL",
                                    "sci2Tbler DOUBLE NOT NULL",
                                    "sci2Corrupt INTEGER NOT NULL"});
}

void
UePhyPsschRxOutputStats::Save(const SlRxDataPacketTraceParams psschStatsParams)
{
    CacheRow(psschStatsParams);
}

void
UePhyPsschRxOutputStats::BindRow(sqlite3_stmt* stmt, const SlRxDataPacketTraceParams& row) const
{
    Bind(stmt, 1, row.m_timeMs);
    Bind(stmt, 2, static_cast<uint32_t>(row.m_cellId));
    Bind(stmt, 3, row.m_rnti);
    Bind(stmt, 4, row.m_bwpId);
    Bind(stmt, 5, row.m_frameNum);
    Bind(stmt, 6, row.m_subframeNum);
    Bind(stmt, 7, row.m_slotNum);
    Bind(stmt, 8, row.m_txRnti);
    Bind(stmt, 9, row.m_srcL2Id);
    Bind(stmt, 10, row.m_dstL2Id);
    Bind(stmt, 11, row.m_rbStart);
    Bind(stmt, 12, row.m_rbAssignedNum);
    Bind(stmt, 13, row.m_symStart);
    Bind(stmt, 14, row.m_numSym);
    Bind(stmt, 15, row.m_mcs);
    Bind(stmt, 16, row.m_ndi);
    Bind(stmt, 17, row.m_rv);
    Bind(stmt, 18, row.m_tbSize);
    Bind(stmt, 19, row.m_sinr);
    Bind(stmt, 20, row.m_sinrMin);
    Bind(stmt, 21, row.m_tbler);
    Bind(stmt, 22, row.m_corrupt ? 1 : 0);
    Bind(stmt, 23, row.m_tblerSci2);
    Bind(stmt, 24, row.m_sci2Corrupted ? 1 : 0);
}

} // namespace ns3
