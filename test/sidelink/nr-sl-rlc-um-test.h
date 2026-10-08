// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

#ifndef NR_SL_RLC_UM_PDB_TEST_H
#define NR_SL_RLC_UM_PDB_TEST_H

#include "nr-sl-test-mock-objects.h"

#include "ns3/nr-sl-rlc.h"
#include "ns3/nstime.h"
#include "ns3/ptr.h"
#include "ns3/test.h"

#include <string>
#include <utility>
#include <vector>

using namespace ns3;

/**
 * @ingroup nr-test
 *
 * @brief TestSuite for RLC UM.
 */
class NrSlRlcUmTestSuite : public TestSuite
{
  public:
    NrSlRlcUmTestSuite();
};

/**
 * @ingroup nr-test
 *
 * @brief Test case used by NrSlRlcUmOneSduTestCase to create topology
 * and to implement functionalities and check if data received corresponds to
 * data sent.
 */
class NrSlRlcUmTestCase : public TestCase
{
  public:
    /**
     * Constructor
     *
     * @param name the test name
     */
    NrSlRlcUmTestCase(std::string name);

    /**
     * Check data received function
     * @param time the time to check
     * @param shouldReceived should have received indicator
     * @param assertMsg the assert message
     */
    void CheckDataReceived(Time time, std::string shouldReceived, std::string assertMsg);

  protected:
    void DoSetup() override;

    Ptr<NrSlTestPdcp> m_txPdcp; ///< the transmit PDCP
    Ptr<NrSlRlc> m_txRlc;       ///< the RLC
    Ptr<NrSlTestMac> m_txMac;   ///< the MAC

  private:
    /**
     * Check data received function
     * @param shouldReceived should have received indicator
     * @param assertMsg the assert message
     */
    void DoCheckDataReceived(std::string shouldReceived, std::string assertMsg);
};

/**
 * @ingroup nr-test
 *
 * @brief Test TX and RX of one PDU without segmentation
 */
class NrSlRlcUmOneSduTestCase : public NrSlRlcUmTestCase
{
  public:
    /**
     * Constructor
     *
     * @param name the test name
     */
    NrSlRlcUmOneSduTestCase(std::string name);

  private:
    void DoRun() override;
};

/**
 * @ingroup nr-test
 *
 * @brief Test Discard Timer / PDB enforcement
 */
class NrSlRlcUmPdbTestCase : public NrSlRlcUmTestCase
{
  public:
    /**
     * Constructor
     *
     * @param name the test name
     */
    NrSlRlcUmPdbTestCase(std::string name);

  private:
    void DoRun() override;
    /**
     * Callback function to receive dropped packets
     * @param p The packet that was dropped.
     */
    void TxDropCallback(Ptr<const Packet> p);

    bool m_pktDrop{false}; ///< Flag to check that a packet was dropped
};

/**
 * @ingroup nr-test
 *
 * @brief Test the receive path in out-of-order and in-order delivery modes
 *
 * PDUs are injected through the MAC SAP, each holding one complete SDU whose
 * size identifies its SN.
 */
class NrSlRlcUmRxTestCase : public TestCase
{
    friend class MemberNrSlRlcSapUser<NrSlRlcUmRxTestCase>;

  public:
    /**
     * Constructor
     *
     * @param name the test name
     */
    NrSlRlcUmRxTestCase(std::string name);

  private:
    void DoRun() override;

    /// Test out-of-order delivery around a hole that is later filled
    void TestOutOfOrderLatePdu();
    /// Test out-of-order delivery around a hole that t-Reordering gives up on
    void TestOutOfOrderExpiry();
    /// Test out-of-order delivery across the SN wrap
    void TestOutOfOrderWrap();
    /// Test in-order delivery around filled and unfilled holes
    void TestInOrder();
    /// Test in-order delivery when VR(UR) advances across the SN wrap
    void TestInOrderWrap();
    /// Test in-order delivery when the window slides past an SN below the wrap
    void TestInOrderWindowSlideAcrossWrap();
    /**
     * Test that out-of-order delivery is byte-exact for SDUs segmented across PDUs
     * received out of order, with a lost PDU and with a duplicated PDU
     */
    void TestOutOfOrderDataIntegrity();

    /**
     * Create the RLC entity under test and clear the record of delivered SDUs
     *
     * @param outOfOrder the value of the OutOfOrderDelivery attribute
     * @return the RLC entity
     */
    Ptr<NrSlRlc> CreateRlc(bool outOfOrder);

    /**
     * Inject a PDU holding one complete SDU
     *
     * @param rlc the RLC entity
     * @param sn the sequence number
     */
    void ReceivePdu(Ptr<NrSlRlc> rlc, uint16_t sn);

    /**
     * Inject a copy of a PDU produced by a transmitting RLC entity
     *
     * @param rlc the RLC entity
     * @param pdu the PDU
     */
    void ReceiveCapturedPdu(Ptr<NrSlRlc> rlc, Ptr<Packet> pdu);

    /**
     * Verify that the delivered SDUs are exactly the expected ones, byte-exact and
     * each delivered once, in any order
     *
     * @param expected the fill byte and size of each expected SDU
     * @param label scenario label for the assertion messages
     */
    void VerifyDeliveredOnce(const std::vector<std::pair<uint8_t, uint32_t>>& expected,
                             const std::string& label);

    /**
     * Called by the RLC entity to deliver an SDU
     *
     * @param p the SDU
     */
    void DoReceiveNrSlPdcpPdu(Ptr<Packet> p);

    MemberNrSlRlcSapUser<NrSlRlcUmRxTestCase> m_sapUser{this}; ///< the SAP offered to RLC
    std::string m_delivered;                                   ///< the SNs delivered, in order
    std::vector<Ptr<Packet>> m_deliveredSdus;                  ///< the SDUs delivered, in order
};

/**
 * @ingroup nr-test
 *
 * @brief Test the header bytes in the buffer status report
 *
 * Queues SDUs, checks that the reported buffer is the data plus the header of
 * the PDUs that carry it, then offers transmission opportunities of the
 * reported size and checks that they drain the buffer.
 */
class NrSlRlcUmBsrTestCase : public TestCase
{
  public:
    /**
     * Constructor
     *
     * @param name the test name
     */
    NrSlRlcUmBsrTestCase(std::string name);

  private:
    void DoRun() override;

    /**
     * Queue SDUs, check the reported buffer, and check the PDUs built from
     * the given transmission opportunities
     *
     * @param sduSizes the sizes of the queued SDUs
     * @param expectedHeader the expected header bytes in the report
     * @param opportunities the transmission opportunities, in bytes
     * @param expectedPduSizes the expected sizes of the PDUs built
     */
    void RunScenario(const std::vector<uint32_t>& sduSizes,
                     uint32_t expectedHeader,
                     const std::vector<uint32_t>& opportunities,
                     const std::vector<uint32_t>& expectedPduSizes);
};

#endif /* NR_SL_RLC_UM_PDB_TEST_H */
