// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_TERMINAL_PRESETS_H
#define NR_NTN_TERMINAL_PRESETS_H

#include "ns3/nr-export.h"
#include "ns3/nr-helper.h"
#include "ns3/nstime.h"
#include "ns3/aerospace-common.h"
#include "ns3/uniform-planar-array.h"

#include <cstdint>
#include <string>

namespace ns3
{

/**
 * @ingroup nr
 * @brief Standard 3GPP TR 38.821 NTN orbit presets (LEO / MEO / GEO).
 */
enum class NrNtnOrbitPresetId : uint8_t
{
    LEO_600 = 0,   //!< 600 km circular LEO (inclination 53 deg, period ~96.7 min)
    LEO_1200 = 1,  //!< 1,200 km circular LEO (inclination 53 deg, period ~109.4 min)
    MEO_10000 = 2, //!< 10,000 km circular MEO (inclination 55 deg, period ~348 min)
    GEO_35786 = 3, //!< 35,786 km geostationary orbit (0 deg inclination)
};

/**
 * @ingroup nr
 * @brief Standard 3GPP TR 38.821 NTN terminal presets covering Handheld, VSAT, and Backhaul.
 */
enum class NrNtnTerminalPresetId : uint8_t
{
    HANDHELD_SBAND_FDD = 0,   //!< FR1 S-band (2.0/1.9 GHz, n256), 10 MHz, mu=0, 0 dBi linear, FDD
    HANDHELD_SBAND_HDFDD = 1, //!< Same S-band handheld with Half-Duplex FDD enabled
    HANDHELD_LOWBAND_D2C = 2, //!< FR1 Low-band D2C (750/720 MHz), 10 MHz, mu=0, 0 dBi linear
    VSAT_KABAND_LEO = 3,      //!< Ka-band (20/30 GHz), 50 MHz, mu=2, 0.6 m dish (39.7 dBi), RHCP
    VSAT_KABAND_MEO = 4,      //!< Ka-band MEO VSAT, 18-bit RLC/PDCP, optional HARQ disabling
    VSAT_KABAND_GEO = 5,      //!< Ka-band GEO VSAT, Rel-17 HARQ feedback disabled, 18-bit RLC/PDCP
    BACKHAUL_KABAND_GW = 6,   //!< Ka-band Backhaul/GW (20/30 GHz), 100 MHz, 1.2 m dish (45.7 dBi)
};

/**
 * @ingroup nr
 * @brief Calibrated orbit geometry parameters.
 */
struct NR_EXPORT NrNtnOrbitPreset
{
    NrNtnOrbitPresetId id{NrNtnOrbitPresetId::LEO_600};
    aerospace::AerospaceOrbitType orbitType{aerospace::AerospaceOrbitType::LEO};
    std::string name;
    double altitudeKm{600.0};
    double inclinationDeg{53.0};
    double minElevationDeg{10.0};
    double satAntennaDiameterM{2.0}; //!< Satellite payload aperture diameter [m]
    double satEirpDensityDbwPerMhz{34.0};
    double satGOverTDbK{1.1};
};

/**
 * @ingroup nr
 * @brief Calibrated 3GPP TR 38.821 terminal RF, antenna, PHY, HARQ, and L2 parameters.
 */
struct NR_EXPORT NrNtnTerminalPreset
{
    NrNtnTerminalPresetId id{NrNtnTerminalPresetId::HANDHELD_SBAND_FDD};
    aerospace::AerospaceTerminalType terminalType{aerospace::AerospaceTerminalType::HANDHELD};
    std::string name;

    // Spectrum & Numerology (paired FDD)
    double dlCarrierFreqHz{2.0e9};
    double ulCarrierFreqHz{1.9e9};
    double bandwidthHz{10.0e6};
    uint8_t numerology{0}; //!< mu = 0 (15 kHz) for FR1, mu = 2 (60 kHz) for FR2/Ka

    // UE RF & Antenna
    double ueTxPowerDbm{23.0};
    double ueNoiseFigureDb{7.0};
    double ueAntennaGainDb{0.0};
    double ueApertureDiameterM{0.0}; //!< 0 => isotropic/UPA; >0 => CircularApertureAntennaModel
    UniformPlanarArray::PolarizationMode uePolarization{UniformPlanarArray::LINEAR};

    // Satellite RF & Antenna
    double satTxPowerDbm{46.0};
    double satNoiseFigureDb{3.0};
    double satAntennaGainDb{30.0};
    double satApertureDiameterM{2.0};
    UniformPlanarArray::PolarizationMode satPolarization{UniformPlanarArray::RHCP};

    // Protocol capabilities
    bool halfDuplexFdd{false};
    bool disableHarqFeedback{false};
    bool use18BitNtnRlcAm{false};
    bool use18BitPdcp{false};
    uint32_t numHarqProcesses{32};
    uint32_t rlcMaxTxBufferBytes{5242880}; //!< 5 MB default (expanded for high-BDP VSAT/Backhaul)
};

/**
 * @ingroup nr
 * @brief Factory and link-budget helper for 3GPP TR 38.821 NTN orbit and terminal presets.
 */
class NR_EXPORT NrNtnTerminalPresets
{
  public:
    static NrNtnOrbitPreset GetOrbitPreset(NrNtnOrbitPresetId id);
    static NrNtnTerminalPreset GetTerminalPreset(NrNtnTerminalPresetId id);

    /**
     * @brief Configure UE antenna attributes on NrHelper according to @p preset.
     * Uses CircularApertureAntennaModel when ueApertureDiameterM > 0 (VSAT/Backhaul) or
     * IsotropicAntennaModel (Handheld), with matching PolarizationMode.
     */
    static void ConfigureUeAntenna(Ptr<NrHelper> nrHelper, const NrNtnTerminalPreset& preset);

    /**
     * @brief Configure satellite (gNB) antenna attributes on NrHelper according to @p preset.
     */
    static void ConfigureSatAntenna(Ptr<NrHelper> nrHelper, const NrNtnTerminalPreset& preset);

    /**
     * @brief Compute maximum slant range [m] at minimum elevation angle @p minElevDeg.
     */
    static double ComputeMaxSlantRangeM(double altitudeKm, double minElevDeg);

    /**
     * @brief Compute worst-case one-way propagation delay [s] (1-hop Regenerative or 2-hop
     *        Transparent bent-pipe) at minimum elevation angle.
     */
    static Time ComputeMaxOneWayDelay(double altitudeKm,
                                      double minElevDeg,
                                      bool isTransparent = false,
                                      double minGatewayElevDeg = 10.0);

    /**
     * @brief Compute theoretical circular aperture peak gain [dBi] = 10*log10(eta*(pi*D/lambda)^2).
     */
    static double ComputeDishGainDb(double diameterM,
                                    double frequencyHz,
                                    double efficiency = 0.65);
};

} // namespace ns3

#endif // NR_NTN_TERMINAL_PRESETS_H
