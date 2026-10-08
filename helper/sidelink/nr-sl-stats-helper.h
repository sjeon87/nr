// Copyright (c) 2020 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

#ifndef NR_SL_STATS_HELPER_H
#define NR_SL_STATS_HELPER_H

#include "ns3/address.h"
#include "ns3/nr-export.h"
#include "ns3/nr-sl-phy-mac-common.h"
#include "ns3/nr-sqlite-stats-table.h"
#include "ns3/sqlite-output.h"

#include <limits>
#include <string>
#include <vector>

namespace ns3
{

/**
 * @brief A row of the table written by UeToUePktTxRxOutputStats
 */
struct NR_EXPORT UeToUePktTxRxRow
{
    double timeSec{0.0};  //!< The time in seconds
    std::string txRx{""}; //!< The string indicating the type of node, i.e., TX or RX
    uint32_t nodeId{std::numeric_limits<uint32_t>::max()}; //!< The node id of the TX or RX node
    uint64_t imsi{std::numeric_limits<uint64_t>::max()};   //!< The IMSI of the UE
    uint32_t pktSize{0};                                   //!< The packet size
    std::string srcIp;                                     //!< The source IP address
    uint16_t srcPort{0};                                   //!< The source port
    std::string dstIp;                                     //!< The destination IP address
    uint16_t dstPort{0};                                   //!< The destination port
    uint32_t seq{std::numeric_limits<uint32_t>::max()};    //!< The sequence number of the packet
};

/**
 * @brief Class to listen and store the application level traces of type
 *        TxWithAddresses and RxWithAddresses into a database from an NR
 *        V2X simulation. This class expects both TX and RX nodes to be
 *        a UE, hence, apart from the parameters of the trace source, it methods
 *        require some additional parameters, .e.g., IMSI of the UEs.
 *
 * @see SetDb
 * @see Save
 */
class NR_EXPORT UeToUePktTxRxOutputStats : public NrSqliteStatsTable<UeToUePktTxRxRow>
{
  public:
    /**
     * @brief UeToUePktTxRxOutputStats constructor
     */
    UeToUePktTxRxOutputStats();

    /**
     * @brief Install the output database for packet TX and RX traces from ns-3
     *        apps. In particular, the traces TxWithAddresses and RxWithAddresses.
     * @param db database pointer
     * @param tableName name of the table where the values will be stored
     *
     * The db pointer must be valid through all the lifespan of the class. The
     * method creates, if not exists, a table for storing the values. The table
     * will contain the following columns:
     *
     * - "timeSec DOUBLE NOT NULL, "
     * - "txRx TEXT NOT NULL,"
     * - "nodeId INTEGER NOT NULL,"
     * - "imsi INTEGER NOT NULL,"
     * - "pktSizeBytes INTEGER NOT NULL,"
     * - "srcIp TEXT NOT NULL,"
     * - "srcPort INTEGER NOT NULL,"
     * - "dstIp TEXT NOT NULL,"
     * - "dstPort INTEGER NOT NULL,"
     * - "pktSeqNum INTEGER NOT NULL,"
     * - "SEED INTEGER NOT NULL,"
     * - "RUN INTEGER NOT NULL"
     *
     * Please note that this method, if the db already contains a table with
     * the same name, also clean existing values that has the same
     * Seed/Run pair.
     */
    void SetDb(SQLiteOutput* db, const std::string& tableName);

    /**
     * @brief Store the packet transmissions and receptions from the application
     *        layer in the database.
     *
     * The parameter 'localAddrs' replaces the source address if it is not
     * set (i.e., is '0.0.0.0' or '::'), and otherwise the destination address
     * if it is not set or is a multicast (or IPv4 broadcast) address.
     *
     * @param txRx The string indicating the type of node, i.e., TX or RX
     * @param localAddrs The local IPv4 or IPv6 address of the node
     * @param nodeId The node id
     * @param imsi The IMSI
     * @param pktSize The packet size
     * @param srcAddrs The source address from the trace
     * @param dstAddrs The destination address from the trace
     * @param seq The packet sequence number
     */
    void Save(const std::string txRx,
              const Address& localAddrs,
              uint32_t nodeId,
              uint64_t imsi,
              uint32_t pktSize,
              const Address& srcAddrs,
              const Address& dstAddrs,
              uint32_t seq);

  private:
    void BindRow(sqlite3_stmt* stmt, const UeToUePktTxRxRow& row) const override;
};

/**
 * @brief A row of the table written by UeRlcRxOutputStats
 */
struct NR_EXPORT UeRlcRxRow
{
    double timeMs{0.0};                                       //!< The time in milliseconds
    uint64_t imsi{std::numeric_limits<uint64_t>::max()};      //!< The IMSI of the UE
    uint16_t rnti{std::numeric_limits<uint16_t>::max()};      //!< The RNTI of the UE
    uint16_t txRnti{std::numeric_limits<uint16_t>::max()};    //!< The RNTI of the TX UE
    uint8_t lcid{std::numeric_limits<uint8_t>::max()};        //!< The logical channel id
    uint32_t rxPduSize{std::numeric_limits<uint32_t>::max()}; //!< The received PDU size in bytes
    double delayMicroSeconds{0}; //!< The end-to-end, i.e., from TX RLC entity to RX RLC entity,
                                 //!< delay in microseconds
};

/**
 * @brief Class to listen and store the RxRlcPduWithTxRnti trace of NrUeMac
 *        into a database.
 *
 * We added this trace in NR UE MAC because we were unable to figure out how to use
 * ObjectMapValue for nested SL DRB maps in NrSlUeRrc class. This map should be
 * an attribute to hook functions to the RLC and PDCP traces.
 *
 * @see SetDb
 * @see Save
 */
class NR_EXPORT UeRlcRxOutputStats : public NrSqliteStatsTable<UeRlcRxRow>
{
  public:
    /**
     * @brief UeRlcRxOutputStats constructor
     */
    UeRlcRxOutputStats();

    /**
     * @brief Install the output database for RxRlcPduWithTxRnti trace from NrUeMac.
     *
     * @param db database pointer
     * @param tableName name of the table where the values will be stored
     *
     * The db pointer must be valid through all the lifespan of the class. The
     * method creates, if not exists, a table for storing the values. The table
     * will contain the following columns:
     *
     * - "timeMs DOUBLE NOT NULL,"
     * - "imsi INTEGER NOT NULL,"
     * - "rnti INTEGER NOT NULL,"
     * - "txRnti INTEGER NOT NULL,"
     * - "lcid INTEGER NOT NULL,"
     * - "rxPduSize INTEGER NOT NULL,"
     * - "delayMicroSec DOUBLE NOT NULL,"
     * - "SEED INTEGER NOT NULL,"
     * - "RUN INTEGER NOT NULL"
     *
     * Please note that this method, if the db already contains a table with
     * the same name, also clean existing values that has the same
     * Seed/Run pair.
     */
    void SetDb(SQLiteOutput* db, const std::string& tableName);

    /**
     * @brief Store the RxRlcPduWithTxRnti trace parameters into a local vector, which
     *        acts as a cache.
     *
     * @param imsi
     * @param rnti
     * @param txRnti
     * @param lcid
     * @param rxPduSize
     * @param delaySeconds
     */
    void Save(uint64_t imsi,
              uint16_t rnti,
              uint16_t txRnti,
              uint8_t lcid,
              uint32_t rxPduSize,
              double delaySeconds);

  private:
    void BindRow(sqlite3_stmt* stmt, const UeRlcRxRow& row) const override;
};

/**
 * @brief Class to listen and store the SlPscchScheduling trace of NrUeMac
 *        into a database.
 *
 * @see SetDb
 * @see Save
 */
class NR_EXPORT UeMacPscchTxOutputStats : public NrSqliteStatsTable<SlPscchUeMacStatParameters>
{
  public:
    /**
     * @brief UeMacPscchTxOutputStats constructor
     */
    UeMacPscchTxOutputStats();

    /**
     * @brief Install the output database for PSCCH trace from NrUeMac.
     *
     * @param db database pointer
     * @param tableName name of the table where the values will be stored
     *
     * The db pointer must be valid through all the lifespan of the class. The
     * method creates, if not exists, a table for storing the values. The table
     * will contain the following columns:
     *
     * - "timeMs DOUBLE NOT NULL, "
     * - "imsi INTEGER NOT NULL,"
     * - "rnti INTEGER NOT NULL,"
     * - "frame INTEGER NOT NULL,"
     * - "subFrame INTEGER NOT NULL,"
     * - "slot INTEGER NOT NULL,"
     * - "symStart INTEGER NOT NULL,"
     * - "symLen INTEGER NOT NULL,"
     * - "rbStart INTEGER NOT NULL,"
     * - "rbLen INTEGER NOT NULL,"
     * - "priority INTEGER NOT NULL,"
     * - "mcs INTEGER NOT NULL,"
     * - "tbSize INTEGER NOT NULL,"
     * - "rsvpMs INTEGER NOT NULL,"
     * - "totSbCh INTEGER NOT NULL,"
     * - "sbChStart INTEGER NOT NULL,"
     * - "sbChLen INTEGER NOT NULL,"
     * - "maxNumPerReserve INTEGER NOT NULL,"
     * - "gapReTx1 INTEGER NOT NULL,"
     * - "gapReTx2 INTEGER NOT NULL,"
     * - "SEED INTEGER NOT NULL,"
     * - "RUN INTEGER NOT NULL"
     *
     * Please note that this method, if the db already contains a table with
     * the same name, also clean existing values that has the same
     * Seed/Run pair.
     */
    void SetDb(SQLiteOutput* db, const std::string& tableName);

    /**
     * @brief Store the PSCCH stats parameters into a local vector, which
     *        acts as a cache.
     *
     * @param pscchStatsParams The PSCCH stats parameters
     */
    void Save(const SlPscchUeMacStatParameters pscchStatsParams);

  private:
    void BindRow(sqlite3_stmt* stmt, const SlPscchUeMacStatParameters& row) const override;
};

/**
 * @brief Class to listen and store the SlPsschScheduling trace of NrUeMac
 *        into a database.
 *
 * @see SetDb
 * @see Save
 */
class NR_EXPORT UeMacPsschTxOutputStats : public NrSqliteStatsTable<SlPsschUeMacStatParameters>
{
  public:
    /**
     * @brief UeMacPsschTxOutputStats constructor
     */
    UeMacPsschTxOutputStats();

    /**
     * @brief Install the output database for PSSCH trace from NrUeMac.
     *
     * @param db database pointer
     * @param tableName name of the table where the values will be stored
     *
     * The db pointer must be valid through all the lifespan of the class. The
     * method creates, if not exists, a table for storing the values. The table
     * will contain the following columns:
     *
     * - "timeMs DOUBLE NOT NULL,"
     * - "imsi INTEGER NOT NULL,"
     * - "rnti INTEGER NOT NULL,"
     * - "srcL2Id INTEGER NOT NULL,"
     * - "dstL2Id INTEGER NOT NULL,"
     * - "frame INTEGER NOT NULL,"
     * - "subFrame INTEGER NOT NULL,"
     * - "slot INTEGER NOT NULL,"
     * - "symStart INTEGER NOT NULL,"
     * - "symLen INTEGER NOT NULL,"
     * - "sbChSize INTEGER NOT NULL,"
     * - "rbStart INTEGER NOT NULL,"
     * - "rbLen INTEGER NOT NULL,"
     * - "harqId INTEGER NOT NULL,"
     * - "ndi INTEGER NOT NULL,"
     * - "firstTx INTEGER NOT NULL,"
     * - "rv INTEGER NOT NULL,"
     * - "reselCounter INTEGER NOT NULL,"
     * - "cReselCounter INTEGER NOT NULL,"
     * - "csiReq INTEGER NOT NULL,"
     * - "castType INTEGER NOT NULL,"
     * - "SEED INTEGER NOT NULL,"
     * - "RUN INTEGER NOT NULL"
     *
     * Please note that this method, if the db already contains a table with
     * the same name, also clean existing values that has the same
     * Seed/Run pair.
     */
    void SetDb(SQLiteOutput* db, const std::string& tableName);

    /**
     * @brief Store the PSSCH stats parameters into a local vector, which
     *        acts as a cache.
     *
     * @param psschStatsParams The PSSCH stats parameters
     */
    void Save(const SlPsschUeMacStatParameters psschStatsParams);

  private:
    void BindRow(sqlite3_stmt* stmt, const SlPsschUeMacStatParameters& row) const override;
};

/**
 * @brief Class to listen and store the RxPscchTraceUe trace of NrSpectrumPhy
 *        into a database.
 *
 * The avrgSinr and minSinr columns store linear (not dB) SINR values.
 *
 * @see SetDb
 * @see Save
 */
class NR_EXPORT UePhyPscchRxOutputStats : public NrSqliteStatsTable<SlRxCtrlPacketTraceParams>
{
  public:
    /**
     * @brief UePhyPscchRxOutputStats constructor
     */
    UePhyPscchRxOutputStats();

    /**
     * @brief Install the output database for PSCCH RX trace from NrSpectrumPhy.
     *
     * @param db database pointer
     * @param tableName name of the table where the values will be stored
     *
     * The db pointer must be valid through all the lifespan of the class. The
     * method creates, if not exists, a table for storing the values. The table
     * will contain the following columns:
     *
     * - "timeMs DOUBLE NOT NULL, "
     * - "cellId INTEGER NOT NULL,"
     * - "rnti INTEGER NOT NULL,"
     * - "bwpId INTEGER NOT NULL,"
     * - "frame INTEGER NOT NULL,"
     * - "subFrame INTEGER NOT NULL,"
     * - "slot INTEGER NOT NULL,"
     * - "txRnti INTEGER NOT NULL,"
     * - "dstL2Id INTEGER NOT NULL,"
     * - "pscchRbStart INTEGER NOT NULL,"
     * - "pscchRbLen INTEGER NOT NULL,"
     * - "pscchMcs INTEGER NOT NULL,"
     * - "avrgSinr DOUBLE NOT NULL,"
     * - "minSinr DOUBLE NOT NULL,"
     * - "tbler DOUBLE NOT NULL,"
     * - "corrupt INTEGER NOT NULL,"
     * - "psschStartSbCh INTEGER NOT NULL,"
     * - "psschLenSbCh INTEGER NOT NULL,"
     * - "maxNumPerReserve INTEGER NOT NULL,"
     * - "rsvpMs INTEGER NOT NULL,"
     * - "SEED INTEGER NOT NULL,"
     * - "RUN INTEGER NOT NULL"
     *
     * Please note that this method, if the db already contains a table with
     * the same name, also clean existing values that has the same
     * Seed/Run pair.
     */
    void SetDb(SQLiteOutput* db, const std::string& tableName);

    /**
     * @brief Store the PSCCH stats parameters into a local vector, which
     *        acts as a cache.
     *
     * @param pscchStatsParams The PSCCH stats parameters
     */
    void Save(const SlRxCtrlPacketTraceParams pscchStatsParams);

  private:
    void BindRow(sqlite3_stmt* stmt, const SlRxCtrlPacketTraceParams& row) const override;
};

/**
 * @brief Class to listen and store the RxPsschTraceUe trace of NrSpectrumPhy
 *        into a database.
 *
 * The avrgSinr and minSinr columns store linear (not dB) SINR values.
 *
 * @see SetDb
 * @see Save
 */
class NR_EXPORT UePhyPsschRxOutputStats : public NrSqliteStatsTable<SlRxDataPacketTraceParams>
{
  public:
    /**
     * @brief UePhyPsschRxOutputStats constructor
     */
    UePhyPsschRxOutputStats();

    /**
     * @brief Install the output database for PSSCH RX trace from NrSpectrumPhy.
     *
     * @param db database pointer
     * @param tableName name of the table where the values will be stored
     *
     * The db pointer must be valid through all the lifespan of the class. The
     * method creates, if not exists, a table for storing the values. The table
     * will contain the following columns:
     *
     * - "timeMs DOUBLE NOT NULL, "
     * - "cellId INTEGER NOT NULL,"
     * - "rnti INTEGER NOT NULL,"
     * - "bwpId INTEGER NOT NULL,"
     * - "frame INTEGER NOT NULL,"
     * - "subFrame INTEGER NOT NULL,"
     * - "slot INTEGER NOT NULL,"
     * - "txRnti INTEGER NOT NULL,"
     * - "srcL2Id INTEGER NOT NULL,"
     * - "dstL2Id INTEGER NOT NULL,"
     * - "psschRbStart INTEGER NOT NULL,"
     * - "psschRbLen INTEGER NOT NULL,"
     * - "psschSymStart INTEGER NOT NULL,"
     * - "psschSymLen INTEGER NOT NULL,"
     * - "psschMcs INTEGER NOT NULL,"
     * - "ndi INTEGER NOT NULL,"
     * - "rv INTEGER NOT NULL,"
     * - "tbSizeBytes INTEGER NOT NULL,"
     * - "avrgSinr DOUBLE NOT NULL,"
     * - "minSinr DOUBLE NOT NULL,"
     * - "psschTbler DOUBLE NOT NULL,"
     * - "psschCorrupt INTEGER NOT NULL,"
     * - "sci2Tbler DOUBLE NOT NULL,"
     * - "sci2Corrupt INTEGER NOT NULL,"
     * - "SEED INTEGER NOT NULL,"
     * - "RUN INTEGER NOT NULL"
     *
     * Please note that this method, if the db already contains a table with
     * the same name, also clean existing values that has the same
     * Seed/Run pair.
     */
    void SetDb(SQLiteOutput* db, const std::string& tableName);

    /**
     * @brief Store the PSSCH stats parameters into a local vector, which
     *        acts as a cache.
     *
     * @param psschStatsParams The PSSCH stats parameters
     */
    void Save(const SlRxDataPacketTraceParams psschStatsParams);

  private:
    void BindRow(sqlite3_stmt* stmt, const SlRxDataPacketTraceParams& row) const override;
};

} // namespace ns3

#endif // NR_SL_STATS_HELPER_H
