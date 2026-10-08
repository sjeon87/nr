// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

#include "nr-sl-epa-error-model.h"

#include "nr-sl-epa-error-model-data.h"

#include "ns3/abort.h"
#include "ns3/double.h"
#include "ns3/log.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <span>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NrSlEpaErrorModel");

NS_OBJECT_ENSURE_REGISTERED(NrSlEpaErrorModel);

// The link simulation data is from a NIST LLS configuration of 10 RBs per subchannel in and
// a 10 MHz band n14. For numerology 0, 10 RBs (one subchannel) and 50 RBs (five subchannels)
// were simulated; for numerology 1, 10 RBs and 20 RBs (two subchannels) were simulated.
static constexpr uint32_t RB_ONE_SUBCH = 10;       ///< RBs in one subchannel
static constexpr uint32_t RB_ALL_SUBCH_SCS15 = 50; ///< RBs in all subchannels (SCS 15 kHz)
static constexpr uint32_t RB_ALL_SUBCH_SCS30 = 20; ///< RBs in all subchannels (SCS 30 kHz)

static constexpr uint32_t NUM_MCS = 29; ///< Number of MCS values (0-28) in each data table

double
NrSlEpaErrorModel::InterpolateTblerByRbs(double tblerOneSubch,
                                         double tblerAllSubch,
                                         uint32_t numRbs,
                                         uint8_t numerology) const
{
    NS_LOG_FUNCTION(this << tblerOneSubch << tblerAllSubch << numRbs << numerology);
    uint32_t rbsAllSubch = (numerology == 0) ? RB_ALL_SUBCH_SCS15 : RB_ALL_SUBCH_SCS30;

    NS_LOG_DEBUG("numRbs " << numRbs << " rbsOneSubch " << RB_ONE_SUBCH << " rbsAllSubch "
                           << rbsAllSubch);

    // Handle edge case: if numRbs is at or below minimum, return tblerOneSubch
    if (numRbs <= RB_ONE_SUBCH)
    {
        NS_LOG_DEBUG("Returning TBLER for one subchannel: " << tblerOneSubch);
        return tblerOneSubch;
    }

    // If both TBLERs are below the reliability threshold, return zero
    if (tblerOneSubch < m_extrapolationLimit && tblerAllSubch < m_extrapolationLimit)
    {
        NS_LOG_DEBUG("Returning TBLER of zero (both values below reliability threshold)");
        return 0.0;
    }

    // Calculate the weight for interpolation/extrapolation, performed in log domain
    // w = (log(RBs) - log(RBs_1)) / (log(RBs_max) - log(RBs_1))
    double logRb = std::log(static_cast<double>(numRbs));
    double logRb1 = std::log(static_cast<double>(RB_ONE_SUBCH));
    double logRbMax = std::log(static_cast<double>(rbsAllSubch));
    double w = (logRb - logRb1) / (logRbMax - logRb1);

    // Special handling for extrapolation (w > 1) when single-subchannel TBLER is unreliable
    // but multi-subchannel TBLER is reliable. Use power-law extrapolation from the known
    // data point to avoid a problematic log-linear extrapolation with an artificial floor.
    // Alpha is computed dynamically to ensure continuity with log-linear extrapolation
    // at the boundary where tbler1 = m_extrapolationLimit.
    if (w > 1.0 && tblerOneSubch < m_extrapolationLimit && tblerAllSubch >= m_extrapolationLimit)
    {
        // Compute alpha to match log-linear result at boundary (tbler1 = m_extrapolationLimit)
        // alpha = (log(tblerMax) - log(m_extrapolationLimit)) / (log(RBs_max) - log(RBs_1))
        double alpha =
            (std::log(tblerAllSubch) - std::log(m_extrapolationLimit)) / (logRbMax - logRb1);
        double rbRatio = static_cast<double>(numRbs) / static_cast<double>(rbsAllSubch);
        double result = std::min(1.0, tblerAllSubch * std::pow(rbRatio, alpha));
        // If result is below reliability threshold, treat as zero
        if (result < m_extrapolationLimit)
        {
            NS_LOG_DEBUG("Extrapolation result " << result
                                                 << " below reliability threshold, returning 0");
            return 0.0;
        }
        NS_LOG_DEBUG("Extrapolation with unreliable tbler1: using power-law (alpha="
                     << alpha << "), RB ratio=" << rbRatio << ", result=" << result);
        return result;
    }

    // Special handling for interpolation (w <= 1) when multi-subchannel TBLER is unreliable
    // but single-subchannel TBLER is reliable. The larger RB allocation has effectively zero
    // errors at this SNR, so return zero to avoid an artificial floor from floored tblerMax.
    if (w <= 1.0 && tblerAllSubch < m_extrapolationLimit && tblerOneSubch >= m_extrapolationLimit)
    {
        NS_LOG_DEBUG("Interpolation with unreliable tblerAllSubch: returning 0");
        return 0.0;
    }

    // Floor unreliable values to the threshold for standard interpolation/extrapolation
    double tbler1 = std::max(tblerOneSubch, m_extrapolationLimit);
    double tblerMax = std::max(tblerAllSubch, m_extrapolationLimit);

    NS_LOG_DEBUG("TBLER 1 subchannel " << tbler1 << " max subchannels " << tblerMax);

    // Calculate log(TBLER) = (1 - w) * log(TBLER_1) + w * log(TBLER_max)
    double logTbler1 = std::log(tbler1);
    double logTblerMax = std::log(tblerMax);
    double logTblerN = (1.0 - w) * logTbler1 + w * logTblerMax;

    double result = std::min(1.0, std::exp(logTblerN));
    // If result is below reliability threshold, treat as zero
    if (result < m_extrapolationLimit)
    {
        NS_LOG_DEBUG("Interpolated result " << result
                                            << " below reliability threshold, returning 0");
        return 0.0;
    }
    NS_LOG_DEBUG("Returning interpolated/extrapolated TBLER: " << result);
    return result;
}

double
NrSlEpaErrorModel::InterpolateWithErfc(double snrDb, double mu, double sigma) const
{
    NS_LOG_FUNCTION(this << snrDb << mu << sigma);

    // Use the erfc model for the full TBLER range. The erfc parameters
    // (mu, sigma) were fit to the reference data in [0.01, 1.0]. Using
    // erfc everywhere avoids the discontinuity that occurs when switching
    // between table interpolation and erfc at a crossover point.
    double tbler = std::min(1.0, 0.5 * std::erfc((snrDb - mu) / (sigma * std::sqrt(2.0))));
    if (tbler < m_extrapolationLimit)
    {
        NS_LOG_DEBUG("erfc result below extrapolation limit, returning 0");
        return 0.0;
    }
    NS_LOG_DEBUG("erfc result: " << tbler << " at SNR " << snrDb << " (mu=" << mu
                                 << ", sigma=" << sigma << ")");
    return tbler;
}

double
NrSlEpaErrorModel::GetTblerForMcs(double snrDb, uint8_t mcs, const double (*erfcParams)[2]) const
{
    NS_ASSERT_MSG(mcs < NUM_MCS, "Error: mcs " << +mcs << " will overflow error table vector");
    double mu = erfcParams[mcs][0];
    double sigma = erfcParams[mcs][1];
    return InterpolateWithErfc(snrDb, mu, sigma);
}

NrSlEpaErrorModel::NrSlEpaErrorModel()
    : NrSlErrorModel()
{
    NS_LOG_FUNCTION(this);
}

TypeId
NrSlEpaErrorModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NrSlEpaErrorModel")
            .SetParent<NrSlErrorModel>()
            .AddConstructor<NrSlEpaErrorModel>()
            .AddAttribute("Threshold",
                          "Lowest BLER value to accept",
                          DoubleValue(0.01),
                          MakeDoubleAccessor(&NrSlEpaErrorModel::m_threshold),
                          MakeDoubleChecker<double>())
            .AddAttribute("ExtrapolationLimit",
                          "Extrapolate down to this BLER value",
                          DoubleValue(0.0001),
                          MakeDoubleAccessor(&NrSlEpaErrorModel::m_extrapolationLimit),
                          MakeDoubleChecker<double>());
    return tid;
}

double
NrSlEpaErrorModel::GetSci1ErrorRate(uint8_t mcs, uint8_t numerology, double snrDb) const
{
    // The current implementation uses SCI-2 error tables also for SCI-1
    return GetSci2ErrorRate(mcs, numerology, snrDb);
}

double
NrSlEpaErrorModel::GetSci2ErrorRate(uint8_t mcs, uint8_t numerology, double snrDb) const
{
    NS_ABORT_MSG_IF(numerology > 1,
                    "Numerology " << +numerology
                                  << " not supported; 0-1 supported by this error model");
    const std::array<std::span<const double>, 29>* snrValuesByMcs15 = &SnrScs15Ntx1Rb10;
    const std::array<std::span<const double>, 29>* blerValuesByMcs15 = &BlerSci2Scs15Ntx1Rb10;
    const std::array<std::span<const double>, 29>* snrValuesByMcs30 = &SnrScs30Ntx1Rb10;
    const std::array<std::span<const double>, 29>* blerValuesByMcs30 = &BlerSci2Scs30Ntx1Rb10;
    NS_ASSERT_MSG(snrValuesByMcs15->size() > mcs,
                  "Error: mcs " << +mcs << " will overflow error table vector");
    NS_ASSERT_MSG(snrValuesByMcs30->size() > mcs,
                  "Error: mcs " << +mcs << " will overflow error table vector");
    if (numerology == 0)
    {
        return Interpolate(snrDb,
                           (*snrValuesByMcs15)[mcs],
                           (*blerValuesByMcs15)[mcs],
                           m_threshold,
                           m_extrapolationLimit);
    }
    else
    {
        return Interpolate(snrDb,
                           (*snrValuesByMcs30)[mcs],
                           (*blerValuesByMcs30)[mcs],
                           m_threshold,
                           m_extrapolationLimit);
    }
}

// Erfc parameter tables indexed by [number of transmissions - 1]
/// @cond HIDE_FROM_DOXYGEN
static constexpr const double (*ErfcParamsScs15Rb10ByNumTx[])[2] = {ErfcParamsScs15Ntx1Rb10,
                                                                    ErfcParamsScs15Ntx2Rb10,
                                                                    ErfcParamsScs15Ntx3Rb10,
                                                                    ErfcParamsScs15Ntx4Rb10,
                                                                    ErfcParamsScs15Ntx5Rb10};
static constexpr const double (*ErfcParamsScs15Rb50ByNumTx[])[2] = {ErfcParamsScs15Ntx1Rb50,
                                                                    ErfcParamsScs15Ntx2Rb50,
                                                                    ErfcParamsScs15Ntx3Rb50,
                                                                    ErfcParamsScs15Ntx4Rb50,
                                                                    ErfcParamsScs15Ntx5Rb50};
static constexpr const double (*ErfcParamsScs30Rb10ByNumTx[])[2] = {ErfcParamsScs30Ntx1Rb10,
                                                                    ErfcParamsScs30Ntx2Rb10,
                                                                    ErfcParamsScs30Ntx3Rb10,
                                                                    ErfcParamsScs30Ntx4Rb10,
                                                                    ErfcParamsScs30Ntx5Rb10};
static constexpr const double (*ErfcParamsScs30Rb20ByNumTx[])[2] = {ErfcParamsScs30Ntx1Rb20,
                                                                    ErfcParamsScs30Ntx2Rb20,
                                                                    ErfcParamsScs30Ntx3Rb20,
                                                                    ErfcParamsScs30Ntx4Rb20,
                                                                    ErfcParamsScs30Ntx5Rb20};

/// @endcond

double
NrSlEpaErrorModel::GetTblerForNumTx(uint8_t mcs,
                                    uint8_t numerology,
                                    size_t numTx,
                                    double snrDb,
                                    uint32_t numRbs) const
{
    NS_LOG_FUNCTION(this << +mcs << +numerology << numTx << snrDb << numRbs);
    NS_ASSERT_MSG(numTx >= 1, "numTx must be at least 1");
    NS_ABORT_MSG_IF(numerology > 1,
                    "Numerology " << +numerology
                                  << " not supported; 0-1 supported by this error model");
    if (numTx > 5)
    {
        NS_LOG_WARN("No link simulation data for 6 or more transmissions; using 5 instead.");
        numTx = 5;
    }
    //
    // Two step process for the two sets of table data (corresponding to
    // two transport block sizes).  The first step is to obtain a TBLER
    // for the SNR value observed in the simulation, using both sets of
    // table data (one TBLER corresponding to the lowest TB size, and
    // one corresponding to the highest).  The second step is to interpolate
    // or extrapolate to the observed TB size.
    //
    const double (*erfcParamsOneSubch)[2] = (numerology == 0)
                                                ? ErfcParamsScs15Rb10ByNumTx[numTx - 1]
                                                : ErfcParamsScs30Rb10ByNumTx[numTx - 1];
    const double (*erfcParamsAllSubch)[2] = (numerology == 0)
                                                ? ErfcParamsScs15Rb50ByNumTx[numTx - 1]
                                                : ErfcParamsScs30Rb20ByNumTx[numTx - 1];
    double tblerOneSubch = GetTblerForMcs(snrDb, mcs, erfcParamsOneSubch);
    double tblerAllSubch = GetTblerForMcs(snrDb, mcs, erfcParamsAllSubch);
    NS_LOG_DEBUG("TBLER for one subchannel: " << tblerOneSubch
                                              << "; all subchannels: " << tblerAllSubch);
    // Interpolate/extrapolate TBLER based on transport block size
    return InterpolateTblerByRbs(tblerOneSubch, tblerAllSubch, numRbs, numerology);
}

double
NrSlEpaErrorModel::GetTbler(uint8_t mcs,
                            uint8_t numerology,
                            uint8_t rv,
                            double snrDb,
                            uint32_t tbSize,
                            uint32_t numRbs,
                            const NrErrorModel::NrErrorModelHistory& history) const
{
    NS_LOG_FUNCTION(this << mcs << numerology << rv << snrDb << tbSize << numRbs << history.size());
    bool historyDecodable = HasDecodableRv(history);
    if (rv != 0 && rv != 3 && !historyDecodable)
    {
        NS_LOG_DEBUG("Decoding not possible because neither RV 0 nor 3 have been received");
        return 1;
    }
    if (history.empty())
    {
        return GetTblerForNumTx(mcs, numerology, 1, snrDb, numRbs);
    }
    // Retransmission: combine the current snrDb with the SNR history
    // (see the error model documentation for this SNR combining rationale)
    auto averageSnr = GetAverageSnr(snrDb, history);
    NS_LOG_DEBUG("Average SNR of " << averageSnr << " for history size " << history.size());
    double jointTbler = GetTblerForNumTx(mcs, numerology, history.size() + 1, averageSnr, numRbs);
    // The reference curves are unconditional (joint) error probabilities,
    // but the previous attempts are known to have failed, so return the
    // conditional probability of failure given the failed history.  A
    // history that did not permit decoding failed with probability 1.
    double priorJointTbler =
        historyDecodable
            ? GetTblerForNumTx(mcs, numerology, history.size(), GetAverageSnr(history), numRbs)
            : 1.0;
    return ComputeConditionalTbler(jointTbler, priorJointTbler);
}

} // namespace ns3
