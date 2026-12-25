// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_NTN_COMMON_H
#define NR_NTN_COMMON_H

#include "ns3/mobility-model.h"
#include "ns3/nr-export.h"
#include "ns3/nstime.h"
#include "ns3/vector.h"

#include <cstdint>
#include <ostream>
#include <string>

namespace ns3
{

namespace nr_ntn
{

/// Speed of light in vacuum [m/s] (exact SI definition)
constexpr double SPEED_OF_LIGHT_MPS = 299792458.0;

/// Mean sidereal day duration [s] (WGS84 / IAU)
constexpr double SIDEREAL_DAY_SECONDS = 86164.0905;

/**
 * @brief Return ECEF coordinates [m] for any ns-3 MobilityModel (automatically calling
 *        GetGeocentricPosition() on GeocentricConstantPositionMobilityModel subclasses).
 *
 * @param mob Mobility model to query.
 * @return ECEF position vector [m] (zero vector if @p mob is null).
 */
NR_EXPORT Vector GetEcefPosition(Ptr<const MobilityModel> mob);

/**
 * @brief Compute elevation angle [deg] of a satellite as seen from a ground/air terminal in ECEF.
 *
 * @param terminalEcef Terminal ECEF position [m].
 * @param satEcef Satellite ECEF position [m].
 * @return Elevation angle in degrees in [-90, 90].
 */
NR_EXPORT double ComputeElevationAngleDeg(const Vector& terminalEcef, const Vector& satEcef);

} // namespace nr_ntn

/**
 * @ingroup nr
 * @brief Orbit regime classification for 3GPP NR NTN presets and scenarios.
 */
enum class NrNtnOrbitType : uint8_t
{
    LEO = 0,  //!< Low Earth Orbit (300 - 2000 km)
    MEO = 1,  //!< Medium Earth Orbit (2000 - 35786 km)
    GEO = 2,  //!< Geostationary Earth Orbit (~35786 km)
    HEO = 3,  //!< Highly Elliptical Orbit (e.g., Molniya / Tundra)
    HAPS = 4, //!< High-Altitude Platform Station (~20 km)
};

/**
 * @ingroup nr
 * @brief 3GPP NR NTN satellite payload architecture (TR 38.821 / TS 38.300).
 */
enum class NrNtnPayloadType : uint8_t
{
    TRANSPARENT = 0,           //!< Rel-17/18 bent-pipe RF repeater (gNB on ground)
    REGENERATIVE_FULL_GNB = 1, //!< Rel-19 full gNB onboard satellite
    REGENERATIVE_DU = 2,       //!< TR 38.821 gNB-DU onboard satellite, gNB-CU on ground (F1 split)
};

/**
 * @ingroup nr
 * @brief 3GPP TR 38.821 reference terminal types.
 */
enum class NrNtnTerminalType : uint8_t
{
    HANDHELD = 0, //!< Direct-to-cell handheld (FR1 S/L-band, 0 dBi, 23 dBm)
    VSAT = 1,     //!< Broadband VSAT terminal (FR2 Ka-band, ~39.7 dBi, 33 dBm)
    BACKHAUL = 2, //!< High-capacity backhaul / gateway dish (Ka/Q/V-band, 50+ dBi, 40+ dBm)
};

/**
 * @ingroup nr
 * @brief NTN cell beam footprint movement type.
 */
enum class NrNtnCellType : uint8_t
{
    EARTH_FIXED = 0,  //!< Quasi-Earth-fixed steerable beam footprint
    EARTH_MOVING = 1, //!< Earth-moving nadir-fixed sweeping beam footprint
};

/**
 * @ingroup nr
 * @brief Satellite ephemeris state vector in ECEF coordinates (3GPP TS 38.331 SIB19).
 */
struct NR_EXPORT NrNtnEphemerisState
{
    Vector positionEcef{0.0, 0.0, 0.0};   //!< Position in ECEF [m]
    Vector velocityEcef{0.0, 0.0, 0.0};   //!< Velocity in ECEF [m/s]
    Time epochTime{Seconds(0.0)};         //!< Validity reference epoch time
    Time validityDuration{Seconds(60.0)}; //!< Ephemeris / UL sync validity duration

    /**
     * @brief Linearly extrapolate position in ECEF using velocity for small delta-t.
     *
     * @param now Evaluation time.
     * @return Extrapolated ECEF position [m].
     */
    Vector PredictPosition(Time now) const;
};

/**
 * @ingroup nr
 * @brief Common Timing Advance parameters broadcast by network (3GPP TS 38.331 SIB19 ta-Info).
 */
struct NR_EXPORT NrNtnTaCommonInfo
{
    double taCommonSec{0.0};            //!< Common TA at epoch [s]
    double taCommonDriftSecPerSec{0.0}; //!< 1st derivative of common TA [s/s]
    double taCommonDriftVariant{0.0};   //!< 2nd derivative of common TA [s/s^2]
    Time epochTime{Seconds(0.0)};       //!< Epoch reference time

    /**
     * @brief Evaluate common TA at simulation time @p now.
     *
     * @param now Current simulation time.
     * @return Common TA in seconds (clamped >= 0).
     */
    double Evaluate(Time now) const;
};

/**
 * @brief Convert NrNtnOrbitType to string.
 * @param type Orbit type.
 * @return String representation.
 */
NR_EXPORT std::string ToString(NrNtnOrbitType type);

/**
 * @brief Convert NrNtnPayloadType to string.
 * @param type Payload type.
 * @return String representation.
 */
NR_EXPORT std::string ToString(NrNtnPayloadType type);

/**
 * @brief Convert NrNtnTerminalType to string.
 * @param type Terminal type.
 * @return String representation.
 */
NR_EXPORT std::string ToString(NrNtnTerminalType type);

/**
 * @brief Convert NrNtnCellType to string.
 * @param type Cell type.
 * @return String representation.
 */
NR_EXPORT std::string ToString(NrNtnCellType type);

NR_EXPORT std::ostream& operator<<(std::ostream& os, NrNtnOrbitType type);
NR_EXPORT std::ostream& operator<<(std::ostream& os, NrNtnPayloadType type);
NR_EXPORT std::ostream& operator<<(std::ostream& os, NrNtnTerminalType type);
NR_EXPORT std::ostream& operator<<(std::ostream& os, NrNtnCellType type);

} // namespace ns3

#endif // NR_NTN_COMMON_H
