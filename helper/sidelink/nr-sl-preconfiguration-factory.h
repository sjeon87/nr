// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#ifndef NR_SL_PRECONFIGURATION_FACTORY_H
#define NR_SL_PRECONFIGURATION_FACTORY_H

#include "ns3/nr-export.h"
#include "ns3/nr-sl-rrc-sap.h"
#include "ns3/nstime.h"
#include "ns3/object.h"

#include <bitset>
#include <list>
#include <string>
#include <vector>

namespace ns3
{

struct BandwidthPartInfo;

/**
 * @ingroup nr
 * @brief Build an NR sidelink preconfiguration from attributes
 *
 * Create() returns the TS 38.331 SL-PreconfigurationNR content
 * (NrSlRrcSap::SidelinkPreconfigNr) of one sidelink carrier with one
 * sidelink bandwidth part and one transmit resource pool (pool id 0).  The
 * attributes take values in natural units (symbols, resource blocks, slots,
 * milliseconds, dBm); the factory encodes them as 38.331 enumerations, so
 * that scripts do not use the NrSlRrcSap::GetSl...Enum() functions.
 *
 * The carrier frequency and bandwidth are not attributes: they are arguments
 * of Create(), or are taken from the bandwidth part on which the UEs use
 * sidelink, so that they cannot disagree with it.
 *
 * Every value is checked when Create() or CreatePool() is called, and an
 * illegal value or combination aborts the simulation with a message that
 * names the attribute.  A script that needs a layout outside this scope
 * (more pools, non-default fields) edits the returned structure; CreatePool()
 * returns a pool built from the current pool attributes for that purpose.
 *
 * The struct fields symbolsPerSlots (14) and rbPerRbg (1), which are not
 * 38.331 fields, are set to constants, and the pool fields that have no
 * attribute keep their NrSlRrcSap defaults.
 */
class NR_EXPORT NrSlPreconfigurationFactory : public Object
{
  public:
    /**
     * @brief Get the type ID.
     * @return the object TypeId
     */
    static TypeId GetTypeId();

    NrSlPreconfigurationFactory();
    ~NrSlPreconfigurationFactory() override;

    /**
     * @brief Create the preconfiguration of a sidelink carrier
     *
     * @param centerFrequencyHz The center frequency of the sidelink bandwidth
     *        part, in Hz
     * @param bandwidthHz The bandwidth of the sidelink bandwidth part, in Hz;
     *        a multiple of 100 kHz
     * @return The preconfiguration, with the carrier in
     *         slPreconfigFreqInfoList[0], its bandwidth part in slBwpList[0]
     *         and the pool in slTxPoolSelectedNormal[0]
     */
    NrSlRrcSap::SidelinkPreconfigNr Create(double centerFrequencyHz, double bandwidthHz) const;

    /**
     * @brief Create the preconfiguration of a sidelink carrier for a bandwidth part
     *
     * The center frequency is BandwidthPartInfo::m_centralFrequency.  The
     * bandwidth is BandwidthPartInfo::m_channelBandwidth if it is set (as by
     * CcBwpCreator), and otherwise the difference of m_higherFrequency and
     * m_lowerFrequency.
     *
     * @param bwp The bandwidth part on which the UEs use sidelink
     * @return The preconfiguration, as for Create(double, double)
     */
    NrSlRrcSap::SidelinkPreconfigNr Create(const BandwidthPartInfo& bwp) const;

    /**
     * @brief Create a resource pool from the current pool attributes
     *
     * For scripts that add pools to the structure returned by Create().
     *
     * @return The resource pool
     */
    NrSlRrcSap::SlResourcePoolNr CreatePool() const;

    /**
     * @brief Set the full sl-Thres-RSRP-List of the pool
     *
     * Entry p_RX + (p_TX - 1) * 8 (1-based) is the threshold for a sensed SCI
     * of priority p_RX and a transmission of priority p_TX.  The ThresRsrp
     * attribute sets all 64 entries to one value; this method and the
     * attribute override each other, the later call winning.
     *
     * @param thresholdsDbm The 64 thresholds in dBm, each even and in [-128, 0]
     */
    void SetThresRsrpList(const std::vector<int>& thresholdsDbm);

  private:
    /**
     * @brief Set all entries of the RSRP threshold list (ThresRsrp attribute)
     * @param thresholdDbm The threshold in dBm
     */
    void SetThresRsrp(int thresholdDbm);

    /**
     * @brief Get the first entry of the RSRP threshold list (ThresRsrp attribute)
     * @return The threshold in dBm
     */
    int GetThresRsrp() const;

    /**
     * @brief Abort if the attribute values are illegal for this carrier
     * @param bandwidthHz The bandwidth of the sidelink bandwidth part, in Hz
     */
    void CheckBwp(double bandwidthHz) const;

    /**
     * @brief Abort if the pool attribute values are illegal
     */
    void CheckPool() const;

    /**
     * @brief Parse the TimeResource attribute
     * @return The sidelink bitmap
     */
    std::vector<std::bitset<1>> ParseTimeResource() const;

    uint16_t m_numerology;                   ///< Numerology of the SL BWP
    uint16_t m_lengthSymbols;                ///< sl-LengthSymbols
    uint16_t m_startSymbol;                  ///< sl-StartSymbol
    std::string m_tddPattern;                ///< sl-TDD-Configuration, simulator form
    std::string m_timeResource;              ///< sl-TimeResource as a string of 0 and 1
    uint16_t m_subchannelSize;               ///< sl-SubchannelSize, in RBs
    uint16_t m_pscchSymbols;                 ///< sl-TimeResourcePSCCH, in symbols
    uint16_t m_pscchRbs;                     ///< sl-FreqResourcePSCCH, in RBs
    Time m_sensingWindow;                    ///< sl-SensingWindow
    uint16_t m_selectionWindow;              ///< sl-SelectionWindowList value, in slots
    std::list<uint16_t> m_reservePeriodList; ///< sl-ResourceReservePeriodList, in ms
    uint16_t m_maxNumPerReserve;             ///< sl-MaxNumPerReserve
    uint16_t m_psfchPeriod;                  ///< sl-PSFCH-Period, in slots
    uint16_t m_minTimeGapPsfch;              ///< sl-MinTimeGapPSFCH, in slots
    std::vector<int> m_thresRsrpList;        ///< sl-Thres-RSRP-List, in dBm
    double m_probResourceKeep;               ///< sl-ProbResourceKeep
    uint16_t m_maxTxTransNumPssch;           ///< sl-MaxTxTransNumPSSCH
};

} // namespace ns3

#endif /* NR_SL_PRECONFIGURATION_FACTORY_H */
