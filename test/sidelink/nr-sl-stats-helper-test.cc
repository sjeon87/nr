// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

/**
 * @file nr-sl-stats-helper-test.cc
 * @ingroup test
 *
 * Test the sidelink stats tables of nr-sl-stats-helper.h.
 *
 * The values of a row are bound to the columns of a table by position, so a
 * value can end up in the wrong column without an error.  To detect this, the
 * tests write a row with a different value in each field, and read it back by
 * column name.  The writing, flushing and replacement of rows is common to all
 * tables and is tested by the nr-sqlite-stats-table test suite.
 */

#include "ns3/inet-socket-address.h"
#include "ns3/inet6-socket-address.h"
#include "ns3/nr-sl-phy-mac-common.h"
#include "ns3/nr-sl-stats-helper.h"
#include "ns3/simulator.h"
#include "ns3/sqlite-output.h"
#include "ns3/test.h"

#include <cstdio>
#include <string>
#include <utility>
#include <vector>

using namespace ns3;

/**
 * @ingroup nr-test
 *
 * Base class with functions to check the contents of a table
 */
class NrSlStatsHelperTestCase : public TestCase
{
  public:
    /**
     * Constructor
     * @param name The test case name
     */
    NrSlStatsHelperTestCase(const std::string& name);

  protected:
    /// Name of the table under test
    static constexpr auto TABLE = "stats";

    /**
     * Write a row to a table and check the table
     * @param db The database
     */
    virtual void RunWithDb(SQLiteOutput& db) = 0;

    /**
     * Read one number from the database
     * @param db The database
     * @param query The SELECT statement, which must return one row
     * @return The first column of the row
     */
    double ReadNumber(const SQLiteOutput& db, const std::string& query) const;

    /**
     * Check the only row of the table
     * @param db The database
     * @param expected The name and the expected value of every column, except SEED and RUN
     */
    void CheckRow(const SQLiteOutput& db,
                  const std::vector<std::pair<std::string, double>>& expected);

  private:
    void DoRun() override;
};

NrSlStatsHelperTestCase::NrSlStatsHelperTestCase(const std::string& name)
    : TestCase(name)
{
}

void
NrSlStatsHelperTestCase::DoRun()
{
    const std::string dbPath = CreateTempDirFilename(GetName() + ".db");
    std::remove(dbPath.c_str());
    {
        SQLiteOutput db(dbPath);
        RunWithDb(db);
    }
    Simulator::Destroy();
    std::remove(dbPath.c_str());
}

double
NrSlStatsHelperTestCase::ReadNumber(const SQLiteOutput& db, const std::string& query) const
{
    sqlite3_stmt* stmt;
    NS_ABORT_MSG_UNLESS(db.SpinPrepare(&stmt, query), "Invalid query: " << query);
    NS_ABORT_MSG_UNLESS(SQLiteOutput::SpinStep(stmt) == SQLITE_ROW, "No result: " << query);
    const auto value = db.RetrieveColumn<double>(stmt, 0);
    SQLiteOutput::SpinFinalize(stmt);
    return value;
}

void
NrSlStatsHelperTestCase::CheckRow(const SQLiteOutput& db,
                                  const std::vector<std::pair<std::string, double>>& expected)
{
    const std::string table(TABLE);
    NS_TEST_ASSERT_MSG_EQ(ReadNumber(db, "SELECT COUNT(*) FROM " + table + ";"),
                          1,
                          "Wrong number of rows");
    // A column that is missing from the expected values would otherwise go unnoticed
    NS_TEST_EXPECT_MSG_EQ(
        ReadNumber(db, "SELECT COUNT(*) FROM pragma_table_info('" + table + "');"),
        expected.size() + 2,
        "The test does not check every column");
    for (const auto& [column, value] : expected)
    {
        NS_TEST_EXPECT_MSG_EQ_TOL(ReadNumber(db, "SELECT " + column + " FROM " + table + ";"),
                                  value,
                                  1e-9,
                                  "Wrong value in column " << column);
    }
}

/**
 * @ingroup nr-test
 *
 * Check the columns written by UeMacPscchTxOutputStats
 */
class NrSlStatsPscchTxTestCase : public NrSlStatsHelperTestCase
{
  public:
    NrSlStatsPscchTxTestCase()
        : NrSlStatsHelperTestCase("pscch-tx")
    {
    }

  private:
    void RunWithDb(SQLiteOutput& db) override;
};

void
NrSlStatsPscchTxTestCase::RunWithDb(SQLiteOutput& db)
{
    SlPscchUeMacStatParameters row;
    row.timeMs = 1.5;
    row.imsi = 2;
    row.rnti = 3;
    row.frameNum = 4;
    row.subframeNum = 5;
    row.slotNum = 6;
    row.symStart = 7;
    row.symLength = 8;
    row.rbStart = 9;
    row.rbLength = 10;
    row.priority = 11;
    row.mcs = 12;
    row.tbSize = 13;
    row.slResourceReservePeriod = 14;
    row.totalSubChannels = 15;
    row.slPsschSubChStart = 16;
    row.slPsschSubChLength = 17;
    row.slMaxNumPerReserve = 18;
    row.gapReTx1 = 19;
    row.gapReTx2 = 20;

    UeMacPscchTxOutputStats stats;
    stats.SetDb(&db, TABLE);
    stats.Save(row);
    stats.EmptyCache();

    CheckRow(db, {{"timeMs", 1.5},   {"imsi", 2},      {"rnti", 3},
                  {"frame", 4},      {"subFrame", 5},  {"slot", 6},
                  {"symStart", 7},   {"symLen", 8},    {"rbStart", 9},
                  {"rbLen", 10},     {"priority", 11}, {"mcs", 12},
                  {"tbSize", 13},    {"rsvpMs", 14},   {"totSbCh", 15},
                  {"sbChStart", 16}, {"sbChLen", 17},  {"maxNumPerReserve", 18},
                  {"gapReTx1", 19},  {"gapReTx2", 20}});
}

/**
 * @ingroup nr-test
 *
 * Check the columns written by UeMacPsschTxOutputStats
 */
class NrSlStatsPsschTxTestCase : public NrSlStatsHelperTestCase
{
  public:
    NrSlStatsPsschTxTestCase()
        : NrSlStatsHelperTestCase("pssch-tx")
    {
    }

  private:
    void RunWithDb(SQLiteOutput& db) override;
};

void
NrSlStatsPsschTxTestCase::RunWithDb(SQLiteOutput& db)
{
    SlPsschUeMacStatParameters row;
    row.timeMs = 1.5;
    row.imsi = 2;
    row.rnti = 3;
    row.srcL2Id = 4;
    row.dstL2Id = 5;
    row.frameNum = 6;
    row.subframeNum = 7;
    row.slotNum = 8;
    row.symStart = 9;
    row.symLength = 10;
    row.subChannelSize = 11;
    row.rbStart = 12;
    row.rbLength = 13;
    row.harqId = 14;
    row.ndi = 15;
    row.firstTx = 16;
    row.rv = 17;
    row.resoReselCounter = 18;
    row.cReselCounter = 19;
    row.csiReq = 20;
    row.castType = 21;

    UeMacPsschTxOutputStats stats;
    stats.SetDb(&db, TABLE);
    stats.Save(row);
    stats.EmptyCache();

    CheckRow(db, {{"timeMs", 1.5}, {"imsi", 2},          {"rnti", 3},           {"srcL2Id", 4},
                  {"dstL2Id", 5},  {"frame", 6},         {"subFrame", 7},       {"slot", 8},
                  {"symStart", 9}, {"symLen", 10},       {"sbChSize", 11},      {"rbStart", 12},
                  {"rbLen", 13},   {"harqId", 14},       {"ndi", 15},           {"firstTx", 16},
                  {"rv", 17},      {"reselCounter", 18}, {"cReselCounter", 19}, {"csiReq", 20},
                  {"castType", 21}});
}

/**
 * @ingroup nr-test
 *
 * Check the columns written by UePhyPscchRxOutputStats
 */
class NrSlStatsPscchRxTestCase : public NrSlStatsHelperTestCase
{
  public:
    NrSlStatsPscchRxTestCase()
        : NrSlStatsHelperTestCase("pscch-rx")
    {
    }

  private:
    void RunWithDb(SQLiteOutput& db) override;
};

void
NrSlStatsPscchRxTestCase::RunWithDb(SQLiteOutput& db)
{
    SlRxCtrlPacketTraceParams row;
    row.m_timeMs = 1.5;
    row.m_cellId = 2;
    row.m_rnti = 3;
    row.m_bwpId = 4;
    row.m_frameNum = 5;
    row.m_subframeNum = 6;
    row.m_slotNum = 7;
    row.m_txRnti = 8;
    row.m_dstL2Id = 9;
    row.m_rbStart = 10;
    row.m_rbAssignedNum = 11;
    row.m_mcs = 12;
    row.m_sinr = 13.25;
    row.m_sinrMin = 14.75;
    row.m_tbler = 0.125;
    row.m_corrupt = true;
    row.m_indexStartSubChannel = 17;
    row.m_lengthSubChannel = 18;
    row.m_maxNumPerReserve = 19;
    row.m_slResourceReservePeriod = 20;

    UePhyPscchRxOutputStats stats;
    stats.SetDb(&db, TABLE);
    stats.Save(row);
    stats.EmptyCache();

    CheckRow(db,
             {{"timeMs", 1.5},
              {"cellId", 2},
              {"rnti", 3},
              {"bwpId", 4},
              {"frame", 5},
              {"subFrame", 6},
              {"slot", 7},
              {"txRnti", 8},
              {"dstL2Id", 9},
              {"pscchRbStart", 10},
              {"pscchRbLen", 11},
              {"pscchMcs", 12},
              {"avrgSinr", 13.25},
              {"minSinr", 14.75},
              {"tbler", 0.125},
              {"corrupt", 1},
              {"psschStartSbCh", 17},
              {"psschLenSbCh", 18},
              {"maxNumPerReserve", 19},
              {"rsvpMs", 20}});
}

/**
 * @ingroup nr-test
 *
 * Check the columns written by UePhyPsschRxOutputStats
 */
class NrSlStatsPsschRxTestCase : public NrSlStatsHelperTestCase
{
  public:
    NrSlStatsPsschRxTestCase()
        : NrSlStatsHelperTestCase("pssch-rx")
    {
    }

  private:
    void RunWithDb(SQLiteOutput& db) override;
};

void
NrSlStatsPsschRxTestCase::RunWithDb(SQLiteOutput& db)
{
    SlRxDataPacketTraceParams row;
    row.m_timeMs = 1.5;
    row.m_cellId = 2;
    row.m_rnti = 3;
    row.m_bwpId = 4;
    row.m_frameNum = 5;
    row.m_subframeNum = 6;
    row.m_slotNum = 7;
    row.m_txRnti = 8;
    row.m_srcL2Id = 9;
    row.m_dstL2Id = 10;
    row.m_rbStart = 11;
    row.m_rbAssignedNum = 12;
    row.m_symStart = 13;
    row.m_numSym = 14;
    row.m_mcs = 15;
    row.m_ndi = 16;
    row.m_rv = 17;
    row.m_tbSize = 18;
    row.m_sinr = 19.25;
    row.m_sinrMin = 20.75;
    row.m_tbler = 0.125;
    // The two flags differ, so that exchanging them is detected
    row.m_corrupt = true;
    row.m_tblerSci2 = 0.375;
    row.m_sci2Corrupted = false;

    UePhyPsschRxOutputStats stats;
    stats.SetDb(&db, TABLE);
    stats.Save(row);
    stats.EmptyCache();

    CheckRow(db, {{"timeMs", 1.5},       {"cellId", 2},        {"rnti", 3},
                  {"bwpId", 4},          {"frame", 5},         {"subFrame", 6},
                  {"slot", 7},           {"txRnti", 8},        {"srcL2Id", 9},
                  {"dstL2Id", 10},       {"psschRbStart", 11}, {"psschRbLen", 12},
                  {"psschSymStart", 13}, {"psschSymLen", 14},  {"psschMcs", 15},
                  {"ndi", 16},           {"rv", 17},           {"tbSizeBytes", 18},
                  {"avrgSinr", 19.25},   {"minSinr", 20.75},   {"psschTbler", 0.125},
                  {"psschCorrupt", 1},   {"sci2Tbler", 0.375}, {"sci2Corrupt", 0}});
}

/**
 * @ingroup nr-test
 *
 * Check the columns written by UeRlcRxOutputStats, which takes the time from
 * the simulator and converts the delay from seconds to microseconds, keeping
 * the fraction
 */
class NrSlStatsRlcRxTestCase : public NrSlStatsHelperTestCase
{
  public:
    NrSlStatsRlcRxTestCase()
        : NrSlStatsHelperTestCase("rlc-rx")
    {
    }

  private:
    void RunWithDb(SQLiteOutput& db) override;
};

void
NrSlStatsRlcRxTestCase::RunWithDb(SQLiteOutput& db)
{
    UeRlcRxOutputStats stats;
    stats.SetDb(&db, TABLE);
    Simulator::Schedule(MicroSeconds(1500), [&stats]() { stats.Save(2, 3, 4, 5, 6, 535.7e-6); });
    Simulator::Run();
    stats.EmptyCache();

    CheckRow(db,
             {{"timeMs", 1.5},
              {"imsi", 2},
              {"rnti", 3},
              {"txRnti", 4},
              {"lcid", 5},
              {"rxPduSize", 6},
              {"delayMicroSec", 535.7}});
}

/**
 * @ingroup nr-test
 *
 * Check the columns written by UeToUePktTxRxOutputStats, and the rules by
 * which the local address replaces the source or the destination address
 */
class NrSlStatsPacketAddressesTestCase : public NrSlStatsHelperTestCase
{
  public:
    NrSlStatsPacketAddressesTestCase()
        : NrSlStatsHelperTestCase("packet-addresses")
    {
    }

  private:
    void RunWithDb(SQLiteOutput& db) override;
};

void
NrSlStatsPacketAddressesTestCase::RunWithDb(SQLiteOutput& db)
{
    /// Addresses of a packet, and the addresses expected in the table
    struct Packet
    {
        std::string src;         ///< Source address from the trace
        std::string dst;         ///< Destination address from the trace
        std::string expectedSrc; ///< Source address in the table
        std::string expectedDst; ///< Destination address in the table
    };

    const std::string local4 = "10.0.0.9";
    const std::string local6 = "2001:db8::9";
    const std::vector<Packet> packets = {
        // Unicast: both addresses are stored as they are
        {"10.0.0.1", "10.0.0.2", "10.0.0.1", "10.0.0.2"},
        {"2001:db8::1", "2001:db8::2", "2001:db8::1", "2001:db8::2"},
        // Unset source, as for a transmitted packet: only the source is replaced, even if the
        // destination is multicast
        {"0.0.0.0", "225.0.0.1", local4, "225.0.0.1"},
        {"::", "ff0e::1", local6, "ff0e::1"},
        // Multicast, broadcast or unset destination, as for a received packet: the destination
        // is replaced, which tells the receivers of a packet apart
        {"10.0.0.1", "225.0.0.1", "10.0.0.1", local4},
        {"10.0.0.1", "255.255.255.255", "10.0.0.1", local4},
        {"10.0.0.1", "0.0.0.0", "10.0.0.1", local4},
        {"2001:db8::1", "ff0e::1", "2001:db8::1", local6},
        {"2001:db8::1", "::", "2001:db8::1", local6},
    };

    UeToUePktTxRxOutputStats stats;
    stats.SetDb(&db, TABLE);
    Simulator::Schedule(MilliSeconds(1500), [&]() {
        for (std::size_t i = 0; i < packets.size(); ++i)
        {
            const auto& packet = packets[i];
            const bool isIpv6 = packet.src.find(':') != std::string::npos;
            const Address local = isIpv6 ? Address(Ipv6Address(local6.c_str()))
                                         : Address(Ipv4Address(local4.c_str()));
            const Address src =
                isIpv6 ? Address(Inet6SocketAddress(Ipv6Address(packet.src.c_str()), 5))
                       : Address(InetSocketAddress(Ipv4Address(packet.src.c_str()), 5));
            const Address dst =
                isIpv6 ? Address(Inet6SocketAddress(Ipv6Address(packet.dst.c_str()), 6))
                       : Address(InetSocketAddress(Ipv4Address(packet.dst.c_str()), 6));
            stats.Save("RX", local, 2, 3, 4, src, dst, i);
        }
    });
    Simulator::Run();
    stats.EmptyCache();

    const std::string count = "SELECT COUNT(*) FROM " + std::string(TABLE);
    NS_TEST_EXPECT_MSG_EQ(ReadNumber(db, count + ";"), packets.size(), "Wrong number of rows");
    for (std::size_t i = 0; i < packets.size(); ++i)
    {
        const auto& packet = packets[i];
        const std::string where = " WHERE pktSeqNum = " + std::to_string(i);
        // The fields other than the addresses are the same in every row
        NS_TEST_EXPECT_MSG_EQ(
            ReadNumber(db,
                       count + where +
                           " AND timeSec = 1.5 AND txRx = 'RX' AND nodeId = 2 AND imsi = 3"
                           " AND pktSizeBytes = 4 AND srcPort = 5 AND dstPort = 6;"),
            1,
            "Wrong value in a field other than the addresses, packet " << i);
        NS_TEST_EXPECT_MSG_EQ(
            ReadNumber(db, count + where + " AND srcIp = '" + packet.expectedSrc + "';"),
            1,
            "Wrong source address for " << packet.src << " to " << packet.dst);
        NS_TEST_EXPECT_MSG_EQ(
            ReadNumber(db, count + where + " AND dstIp = '" + packet.expectedDst + "';"),
            1,
            "Wrong destination address for " << packet.src << " to " << packet.dst);
    }
}

/**
 * @ingroup nr-test
 *
 * Test suite for the sidelink stats tables
 */
class NrSlStatsHelperTestSuite : public TestSuite
{
  public:
    NrSlStatsHelperTestSuite();
};

NrSlStatsHelperTestSuite::NrSlStatsHelperTestSuite()
    : TestSuite("nr-sl-stats-helper", Type::UNIT)
{
    AddTestCase(new NrSlStatsPscchTxTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlStatsPsschTxTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlStatsPscchRxTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlStatsPsschRxTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlStatsRlcRxTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlStatsPacketAddressesTestCase, TestCase::Duration::QUICK);
}

/// Static variable for test initialization
static NrSlStatsHelperTestSuite g_nrSlStatsHelperTestSuite;
