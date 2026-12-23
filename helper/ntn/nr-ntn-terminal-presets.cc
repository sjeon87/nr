// SPDX-License-Identifier: GPL-2.0-only

#include "nr-ntn-terminal-presets.h"

#include "ns3/circular-aperture-antenna-model.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/pointer.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NrNtnOrbitPreset
NrNtnTerminalPresets::GetOrbitPreset(NrNtnOrbitPresetId id)
{
    NrNtnOrbitPreset p;
    p.id = id;
    switch (id)
    {
    case NrNtnOrbitPresetId::LEO_600:
        p.orbitType = aerospace::AerospaceOrbitType::LEO;
        p.name = "LEO-600";
        p.altitudeKm = 600.0;
        p.inclinationDeg = 53.0;
        p.minElevationDeg = 10.0;
        p.satAntennaDiameterM = 2.0;
        p.satEirpDensityDbwPerMhz = 34.0;
        p.satGOverTDbK = 1.1;
        break;
    case NrNtnOrbitPresetId::LEO_1200:
        p.orbitType = aerospace::AerospaceOrbitType::LEO;
        p.name = "LEO-1200";
        p.altitudeKm = 1200.0;
        p.inclinationDeg = 53.0;
        p.minElevationDeg = 10.0;
        p.satAntennaDiameterM = 2.0;
        p.satEirpDensityDbwPerMhz = 40.0;
        p.satGOverTDbK = 1.1;
        break;
    case NrNtnOrbitPresetId::MEO_10000:
        p.orbitType = aerospace::AerospaceOrbitType::MEO;
        p.name = "MEO-10000";
        p.altitudeKm = 10000.0;
        p.inclinationDeg = 55.0;
        p.minElevationDeg = 10.0;
        p.satAntennaDiameterM = 2.5;
        p.satEirpDensityDbwPerMhz = 46.0;
        p.satGOverTDbK = 10.0;
        break;
    case NrNtnOrbitPresetId::GEO_35786:
        p.orbitType = aerospace::AerospaceOrbitType::GEO;
        p.name = "GEO-35786";
        p.altitudeKm = 35786.0;
        p.inclinationDeg = 0.0;
        p.minElevationDeg = 10.0;
        p.satAntennaDiameterM = 5.0;
        p.satEirpDensityDbwPerMhz = 59.0;
        p.satGOverTDbK = 19.0;
        break;
    }
    return p;
}

NrNtnTerminalPreset
NrNtnTerminalPresets::GetTerminalPreset(NrNtnTerminalPresetId id)
{
    NrNtnTerminalPreset t;
    t.id = id;
    switch (id)
    {
    case NrNtnTerminalPresetId::HANDHELD_SBAND_FDD:
        t.terminalType = aerospace::AerospaceTerminalType::HANDHELD;
        t.name = "Handheld-Sband-FDD";
        t.dlCarrierFreqHz = 2.0e9;
        t.ulCarrierFreqHz = 1.9e9;
        t.bandwidthHz = 10.0e6;
        t.numerology = 0; // 15 kHz SCS
        t.ueTxPowerDbm = 23.0;
        t.ueNoiseFigureDb = 7.0;
        t.ueAntennaGainDb = 0.0;
        t.ueApertureDiameterM = 0.0;
        t.uePolarization = UniformPlanarArray::LINEAR;
        t.satTxPowerDbm = 46.0;
        t.satNoiseFigureDb = 3.0;
        t.satAntennaGainDb = 30.0; // TR 38.821 Set-1 S-band 2 m aperture
        t.satApertureDiameterM = 2.0;
        t.satPolarization = UniformPlanarArray::RHCP;
        t.halfDuplexFdd = false;
        t.disableHarqFeedback = false;
        t.use18BitNtnRlcAm = false;
        t.use18BitPdcp = false;
        t.numHarqProcesses = 32;
        t.rlcMaxTxBufferBytes = 4 * 1024 * 1024;
        break;

    case NrNtnTerminalPresetId::HANDHELD_SBAND_HDFDD:
        t = GetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        t.id = NrNtnTerminalPresetId::HANDHELD_SBAND_HDFDD;
        t.name = "Handheld-Sband-HD-FDD";
        t.halfDuplexFdd = true;
        break;

    case NrNtnTerminalPresetId::HANDHELD_LOWBAND_D2C:
        t = GetTerminalPreset(NrNtnTerminalPresetId::HANDHELD_SBAND_FDD);
        t.id = NrNtnTerminalPresetId::HANDHELD_LOWBAND_D2C;
        t.name = "Handheld-Lowband-D2C";
        t.dlCarrierFreqHz = 750.0e6;
        t.ulCarrierFreqHz = 720.0e6;
        t.bandwidthHz = 10.0e6;
        t.satAntennaGainDb = 26.0;
        break;

    case NrNtnTerminalPresetId::VSAT_KABAND_LEO:
        t.terminalType = aerospace::AerospaceTerminalType::VSAT;
        t.name = "VSAT-KaBand-LEO";
        t.dlCarrierFreqHz = 20.0e9;
        t.ulCarrierFreqHz = 30.0e9;
        t.bandwidthHz = 50.0e6;
        t.numerology = 2; // 60 kHz SCS
        t.ueTxPowerDbm = 33.0;
        t.ueNoiseFigureDb = 1.2;
        t.ueApertureDiameterM = 0.6;
        t.ueAntennaGainDb = 39.7; // TR 38.821 0.6 m Ka-band VSAT
        t.uePolarization = UniformPlanarArray::RHCP;
        t.satTxPowerDbm = 46.0;
        t.satNoiseFigureDb = 3.0;
        t.satApertureDiameterM = 0.5;
        t.satAntennaGainDb = 38.5;
        t.satPolarization = UniformPlanarArray::RHCP;
        t.halfDuplexFdd = false;
        t.disableHarqFeedback = false;
        t.use18BitNtnRlcAm = true;
        t.use18BitPdcp = true;
        t.numHarqProcesses = 32;
        t.rlcMaxTxBufferBytes = 16 * 1024 * 1024;
        break;

    case NrNtnTerminalPresetId::VSAT_KABAND_MEO:
        t = GetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_LEO);
        t.id = NrNtnTerminalPresetId::VSAT_KABAND_MEO;
        t.name = "VSAT-KaBand-MEO";
        t.satTxPowerDbm = 50.0;
        t.satAntennaGainDb = 45.0;
        t.disableHarqFeedback = false;
        t.use18BitNtnRlcAm = true;
        t.use18BitPdcp = true;
        t.rlcMaxTxBufferBytes = 32 * 1024 * 1024;
        break;

    case NrNtnTerminalPresetId::VSAT_KABAND_GEO:
        t = GetTerminalPreset(NrNtnTerminalPresetId::VSAT_KABAND_LEO);
        t.id = NrNtnTerminalPresetId::VSAT_KABAND_GEO;
        t.name = "VSAT-KaBand-GEO";
        t.satTxPowerDbm = 54.0;
        t.satApertureDiameterM = 5.0;
        t.satAntennaGainDb = 58.5; // TR 38.821 GEO Ka-band high-gain spot beam
        t.disableHarqFeedback = true; // Rel-17 HARQ feedback disabling prevents GEO 540ms stalling
        t.use18BitNtnRlcAm = true;
        t.use18BitPdcp = true;
        t.rlcMaxTxBufferBytes = 64 * 1024 * 1024;
        break;

    case NrNtnTerminalPresetId::BACKHAUL_KABAND_GW:
        t.terminalType = aerospace::AerospaceTerminalType::BACKHAUL;
        t.name = "Backhaul-KaBand-GW";
        t.dlCarrierFreqHz = 20.0e9;
        t.ulCarrierFreqHz = 30.0e9;
        t.bandwidthHz = 100.0e6;
        t.numerology = 2; // 60 kHz SCS
        t.ueTxPowerDbm = 43.0;
        t.ueNoiseFigureDb = 1.2;
        t.ueApertureDiameterM = 1.2;
        t.ueAntennaGainDb = 45.7;
        t.uePolarization = UniformPlanarArray::DUAL_CIRCULAR;
        t.satTxPowerDbm = 50.0;
        t.satNoiseFigureDb = 2.5;
        t.satApertureDiameterM = 1.2;
        t.satAntennaGainDb = 45.7;
        t.satPolarization = UniformPlanarArray::DUAL_CIRCULAR;
        t.halfDuplexFdd = false;
        t.disableHarqFeedback = false;
        t.use18BitNtnRlcAm = true;
        t.use18BitPdcp = true;
        t.numHarqProcesses = 32;
        t.rlcMaxTxBufferBytes = 64 * 1024 * 1024;
        break;
    }
    return t;
}

void
NrNtnTerminalPresets::ConfigureUeAntenna(Ptr<NrHelper> nrHelper, const NrNtnTerminalPreset& preset)
{
    NS_ABORT_MSG_IF(!nrHelper, "nrHelper must be non-null");
    nrHelper->SetUeAntennaTypeId("ns3::UniformPlanarArray");
    nrHelper->SetUeAntennaAttribute("NumRows", UintegerValue(1));
    nrHelper->SetUeAntennaAttribute("NumColumns", UintegerValue(1));
    nrHelper->SetUeAntennaAttribute("PolarizationMode", EnumValue(preset.uePolarization));

    if (preset.ueApertureDiameterM > 0.0)
    {
        Ptr<CircularApertureAntennaModel> dish = CreateObject<CircularApertureAntennaModel>();
        dish->SetAttribute("OperatingFrequency", DoubleValue(preset.dlCarrierFreqHz));
        dish->SetAttribute("AntennaCircularApertureRadius",
                           DoubleValue(preset.ueApertureDiameterM / 2.0));
        dish->SetAttribute("AntennaMaxGainDb", DoubleValue(preset.ueAntennaGainDb));
        nrHelper->SetUeAntennaAttribute("AntennaElement", PointerValue(dish));
    }
    else
    {
        Ptr<IsotropicAntennaModel> iso = CreateObject<IsotropicAntennaModel>();
        iso->SetAttribute("Gain", DoubleValue(preset.ueAntennaGainDb));
        nrHelper->SetUeAntennaAttribute("AntennaElement", PointerValue(iso));
    }
}

void
NrNtnTerminalPresets::ConfigureSatAntenna(Ptr<NrHelper> nrHelper, const NrNtnTerminalPreset& preset)
{
    NS_ABORT_MSG_IF(!nrHelper, "nrHelper must be non-null");
    nrHelper->SetGnbAntennaTypeId("ns3::UniformPlanarArray");
    nrHelper->SetGnbAntennaAttribute("NumRows", UintegerValue(1));
    nrHelper->SetGnbAntennaAttribute("NumColumns", UintegerValue(1));
    nrHelper->SetGnbAntennaAttribute("PolarizationMode", EnumValue(preset.satPolarization));

    if (preset.satApertureDiameterM > 0.0 &&
        preset.terminalType != aerospace::AerospaceTerminalType::HANDHELD)
    {
        Ptr<CircularApertureAntennaModel> dish = CreateObject<CircularApertureAntennaModel>();
        dish->SetAttribute("OperatingFrequency", DoubleValue(preset.dlCarrierFreqHz));
        dish->SetAttribute("AntennaCircularApertureRadius",
                           DoubleValue(preset.satApertureDiameterM / 2.0));
        dish->SetAttribute("AntennaMaxGainDb", DoubleValue(preset.satAntennaGainDb));
        nrHelper->SetGnbAntennaAttribute("AntennaElement", PointerValue(dish));
    }
    else
    {
        Ptr<IsotropicAntennaModel> iso = CreateObject<IsotropicAntennaModel>();
        iso->SetAttribute("Gain", DoubleValue(preset.satAntennaGainDb));
        nrHelper->SetGnbAntennaAttribute("AntennaElement", PointerValue(iso));
    }
}

double
NrNtnTerminalPresets::ComputeMaxSlantRangeM(double altitudeKm, double minElevDeg)
{
    constexpr double R = 6371009.0; // Mean spherical Earth radius [m]
    const double h = std::max(0.0, altitudeKm * 1000.0);
    const double elRad = std::max(0.0, minElevDeg) * M_PI / 180.0;
    const double sinEl = std::sin(elRad);
    // Law of cosines: d = sqrt((R*sin(el))^2 + h^2 + 2*R*h) - R*sin(el)
    return std::sqrt(R * R * sinEl * sinEl + h * h + 2.0 * R * h) - R * sinEl;
}

Time
NrNtnTerminalPresets::ComputeMaxOneWayDelay(double altitudeKm,
                                            double minElevDeg,
                                            bool isTransparent,
                                            double minGatewayElevDeg)
{
    const double dService = ComputeMaxSlantRangeM(altitudeKm, minElevDeg);
    double totalDistM = dService;
    if (isTransparent)
    {
        totalDistM += ComputeMaxSlantRangeM(altitudeKm, minGatewayElevDeg);
    }
    return Seconds(totalDistM / aerospace::SPEED_OF_LIGHT_MPS);
}

double
NrNtnTerminalPresets::ComputeDishGainDb(double diameterM, double frequencyHz, double efficiency)
{
    const double lambda = aerospace::SPEED_OF_LIGHT_MPS / std::max(1.0, frequencyHz);
    const double gLin = efficiency * std::pow(M_PI * diameterM / lambda, 2.0);
    return 10.0 * std::log10(std::max(1e-12, gLin));
}

} // namespace ns3
