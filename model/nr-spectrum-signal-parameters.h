// Copyright (c) 2019 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_SPECTRUM_SIGNAL_PARAMETERS_H
#define NR_SPECTRUM_SIGNAL_PARAMETERS_H

#include "ns3/nr-export.h"
#include "ns3/spectrum-signal-parameters.h"

#include <list>

namespace ns3
{

class PacketBurst;
class NrControlMessage;

/**
 * @ingroup spectrum
 *
 * @brief Data signal representation for the module
 *
 * This struct provides the generic signal representation to be used by the module
 * for what regards the data part.
 */
struct NR_EXPORT NrSpectrumSignalParametersDataFrame : public SpectrumSignalParameters
{
    // inherited from SpectrumSignalParameters
    Ptr<SpectrumSignalParameters> Copy() const override;

    /**
     * @brief NrSpectrumSignalParametersDataFrame
     */
    NrSpectrumSignalParametersDataFrame();

    /**
     * @brief NrSpectrumSignalParametersDataFrame copy constructor
     * @param p the object from which we have to copy things
     */
    NrSpectrumSignalParametersDataFrame(const NrSpectrumSignalParametersDataFrame& p);

    Ptr<PacketBurst> packetBurst;                 //!< Packet burst
    std::list<Ptr<NrControlMessage>> ctrlMsgList; //!< List of control messages
    uint16_t cellId;                              //!< CellId
    uint16_t rnti{0};                             //!< RNTI of the transmitting or receiving UE
    double residualCfoHz{0.0};                    //!< Residual NTN Doppler CFO [Hz] (0 = none)
    double subcarrierSpacingHz{0.0};              //!< Subcarrier spacing [Hz] for OFDM ICI
    double feederSnrLinear{0.0};                  //!< Transparent payload feeder SNR (linear, 0 = inf)
    Time txTime{Time::Min()};                     //!< TX timestamp (Time::Min() if unset)
    uint64_t feederSwitchoverEpoch{0};            //!< TX feeder-link switchover epoch
};

/**
 * @ingroup gnb-phy
 * @ingroup ue-phy
 *
 * @brief DL CTRL signal representation for the module
 *
 * This struct provides the generic signal representation to be used by the module
 * for what regards the downlink control part.
 */
struct NR_EXPORT NrSpectrumSignalParametersDlCtrlFrame : public SpectrumSignalParameters
{
    // inherited from SpectrumSignalParameters
    Ptr<SpectrumSignalParameters> Copy() const override;

    /**
     * @brief NrSpectrumSignalParametersDlCtrlFrame
     */
    NrSpectrumSignalParametersDlCtrlFrame();

    /**
     * @brief NrSpectrumSignalParametersDlCtrlFrame copy constructor
     * @param p the object from which we have to copy from
     */
    NrSpectrumSignalParametersDlCtrlFrame(const NrSpectrumSignalParametersDlCtrlFrame& p);

    std::list<Ptr<NrControlMessage>> ctrlMsgList; //!< CTRL message list
    bool pss;                                     //!< PSS (?)
    uint16_t cellId;                              //!< cell id
    double residualCfoHz{0.0};                    //!< Residual NTN Doppler CFO [Hz] (0 = none)
    double subcarrierSpacingHz{0.0};              //!< Subcarrier spacing [Hz] for OFDM ICI
    double feederSnrLinear{0.0};                  //!< Transparent payload feeder SNR (linear, 0 = inf)
    Time txTime{Time::Min()};                     //!< TX timestamp (Time::Min() if unset)
    uint64_t feederSwitchoverEpoch{0};            //!< TX feeder-link switchover epoch
};

/**
 * @ingroup gnb-phy
 * @ingroup ue-phy
 *
 * @brief UL CTRL signal representation for the module
 *
 * This struct provides the generic signal representation to be used by the module
 * for what regards the UL CTRL part.
 */
struct NR_EXPORT NrSpectrumSignalParametersUlCtrlFrame : public SpectrumSignalParameters
{
    // inherited from SpectrumSignalParameters
    Ptr<SpectrumSignalParameters> Copy() const override;

    /**
     * @brief NrSpectrumSignalParametersUlCtrlFrame
     */
    NrSpectrumSignalParametersUlCtrlFrame();

    /**
     * @brief NrSpectrumSignalParametersUlCtrlFrame copy constructor
     * @param p the object from which we have to copy from
     */
    NrSpectrumSignalParametersUlCtrlFrame(const NrSpectrumSignalParametersUlCtrlFrame& p);

    std::list<Ptr<NrControlMessage>> ctrlMsgList; //!< CTRL message list
    uint16_t cellId;                              //!< cell id
    double residualCfoHz{0.0};                    //!< Residual NTN Doppler CFO [Hz] (0 = none)
    double subcarrierSpacingHz{0.0};              //!< Subcarrier spacing [Hz] for OFDM ICI
    double feederSnrLinear{0.0};                  //!< Transparent payload feeder SNR (linear, 0 = inf)
    Time txTime{Time::Min()};                     //!< TX timestamp (Time::Min() if unset)
    uint64_t feederSwitchoverEpoch{0};            //!< TX feeder-link switchover epoch
};

/**
 * @ingroup gnb-phy
 * @ingroup ue-phy
 *
 * @brief DL CSI-RS signal representation
 *
 * This struct provides the CSI-RS signal representation.
 */
struct NR_EXPORT NrSpectrumSignalParametersCsiRs : public SpectrumSignalParameters
{
    // inherited from SpectrumSignalParameters
    Ptr<SpectrumSignalParameters> Copy() const override;

    /**
     * @brief NrSpectrumSignalParametersCsiRs
     */
    NrSpectrumSignalParametersCsiRs();

    /**
     * @brief NrSpectrumSignalParametersCsiRs copy constructor
     * @param p the object from which we have to copy from
     */
    NrSpectrumSignalParametersCsiRs(const NrSpectrumSignalParametersCsiRs& p);

    uint16_t cellId;                   //!< cell id
    uint16_t rnti;                     //!< RNTI
    uint16_t beamId;                   //!< the beam ID to report to gNB
    double residualCfoHz{0.0};         //!< Residual NTN Doppler CFO [Hz] (0 = none)
    double subcarrierSpacingHz{0.0};   //!< Subcarrier spacing [Hz] for OFDM ICI
    double feederSnrLinear{0.0};       //!< Transparent payload feeder SNR (linear, 0 = inf)
    Time txTime{Time::Min()};          //!< TX timestamp (Time::Min() if unset)
    uint64_t feederSwitchoverEpoch{0}; //!< TX feeder-link switchover epoch
};

} // namespace ns3

#endif /* NR_SPECTRUM_SIGNAL_PARAMETERS_H */
