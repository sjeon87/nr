// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#ifndef NR_SL_VERIFICATION_TEST_UTILS_H
#define NR_SL_VERIFICATION_TEST_UTILS_H

#include "ns3/nr-sl-comm-resource-pool.h"
#include "ns3/ptr.h"
#include "ns3/sfnsf.h"
#include "ns3/test.h"

#include <bitset>
#include <cstdint>
#include <list>
#include <string>
#include <vector>

/**
 * @file
 * @ingroup nr-test
 *
 * Utilities shared by the nr-sl-<mechanism>-verification test suites.
 */

using namespace ns3;

/**
 * @ingroup nr-test
 *
 * @brief Base class of the verification test cases
 */
class SlVerTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor
     * @param label Label of the test, SL_VER.<group>.<slug>, used as its name
     */
    explicit SlVerTestCase(const std::string& label);

  protected:
    /**
     * @brief Return the name of the file of a sub-case, without extension
     * @param label Label of the sub-case, e.g. SL_VER.step6.q-rule.a
     * @return The file name, e.g. sl-ver-step6-q-rule-a
     */
    static std::string FileName(const std::string& label);
};

/**
 * @ingroup nr-test
 *
 * @brief Configuration of the resource pool of a verification test
 *
 * Numerology 0 is used, the TDD pattern has only UL slots, and each subchannel
 * has 10 RBs.  By default, the sidelink bitmap is all ones, so that every slot
 * is in the pool, and PSFCH is disabled.
 */
struct SlVerPoolConfig
{
    std::vector<std::bitset<1>> bitmap{std::vector<std::bitset<1>>(10, 1)}; //!< SL bitmap
    uint16_t subchannels{3};                                    //!< Subchannels in the pool
    std::list<uint16_t> reservePeriodsMs{0, 20, 100};           //!< sl-ResourceReservePeriodList
    std::vector<int> thresholdsDbm{std::vector<int>(64, -128)}; //!< sl-Thres-RSRP-List
    uint16_t maxNumPerReserve{3};                               //!< sl-MaxNumPerReserve
    uint16_t psfchPeriod{0};                                    //!< sl-PSFCH-Period (slots)
    uint16_t minTimeGapPsfch{3};                                //!< sl-MinTimeGapPSFCH (slots)
    uint16_t pscchSymbols{1};                                   //!< sl-TimeResourcePSCCH (symbols)
    uint16_t startSymbol{0};                                    //!< sl-StartSymbol
    uint16_t lengthSymbols{14};                                 //!< sl-LengthSymbols
};

/**
 * @ingroup nr-test
 *
 * @brief Create the resource pool of a verification test
 * @param config Configuration of the pool
 * @return The resource pool, with BWP id 0 and pool id 0
 */
Ptr<NrSlCommResourcePool> CreateSlVerPool(const SlVerPoolConfig& config);

/**
 * @ingroup nr-test
 *
 * @brief Convert a normalized slot number to a SfnSf of numerology 0
 * @param slot Normalized slot number
 * @return The SfnSf
 */
SfnSf ToSfnSf(uint64_t slot);

#endif /* NR_SL_VERIFICATION_TEST_UTILS_H */
