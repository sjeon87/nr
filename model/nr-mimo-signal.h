// Copyright (c) 2024 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only

#ifndef NR_RX_SIGNAL_H
#define NR_RX_SIGNAL_H

#include "nr-amc.h"
#include "nr-mimo-chunk-processor.h"

#include "ns3/nr-export.h"
#include "ns3/uinteger.h"

namespace ns3
{

/// @brief Helper struct for processing and storing received signals for use in CSI feedback
struct NR_EXPORT NrMimoSignal : public SimpleRefCount<NrMimoSignal>
{
    NrMimoSignal() = default;
    /// @brief Constructor that consolidates the different signals in a vector of received chunks.
    /// @param mimoChunks the signal chunks with channel and interference covariance matrices
    NrMimoSignal(const std::vector<MimoSignalChunk>& mimoChunks);

    /// @brief Combine the multiple received PDSCH channel matrices into a single channel matrix.
    /// Each of the individual channel matrices can have pages with all-zero elements when the
    /// corresponding RB was not allocated to that specific UE. Combining all non-zero pages of all
    /// received matrices (all scheduled UEs in the cell) allows computing feedback over all RBs
    /// that were allocated in the current transmission.
    /// @param mimoChunks the vector of received signal chunks, one per UE and per time chunk.
    /// @return a single channel matrix that combines all non-zero pages of the different channel
    /// matrices in mimoChunks
    static ComplexMatrixArray ConsolidateChanSpctMimo(
        const std::vector<MimoSignalChunk>& mimoChunks);

    /// @brief Combine the multiple received PDSCH interference matrices into a single matrix.
    /// This function performs a simple linear average. When there multiple UEs, the interference
    /// matrix in each time chunk is counted multiple times, but this is averaged out.
    /// @param mimoChunks the vector of received signal chunks, one per UE and per time chunk.
    /// @return a single average interference and noise covariance matrix
    static NrCovMat ComputeAvgCovMatMimo(const std::vector<MimoSignalChunk>& mimoChunks);

    /**
     * Check whether this signal carries pending NTN SINR degradation parameters
     * (transparent-payload feeder-link SNR cascade or residual Doppler CFO ICI).
     *
     * @return True when feeder-link cascade or Doppler ICI parameters are active.
     */
    bool HasNtnPenalties() const;

    /**
     * Fold transparent-payload feeder-link noise (3GPP TR 38.811 Sec. 6.1.2) and residual
     * Doppler OFDM ICI into m_chanMat and m_covMat in place, then clear the pending NTN
     * penalty fields so repeated calls are idempotent.
     */
    void ApplyNtnCascade();

    ComplexMatrixArray m_chanMat{}; ///< Channel Matrix; nRxPorts * nTxPorts * nRbs
    NrCovMat m_covMat{}; ///< Interference and noise covariance matrix; nRxPorts * nRxPorts * nRbs
    double m_residualCfoHz{0.0};       ///< Residual NTN Doppler CFO [Hz] (0 = none)
    double m_subcarrierSpacingHz{0.0}; ///< Subcarrier spacing [Hz] for OFDM ICI
    double m_feederSnrLinear{0.0};     ///< Transparent payload feeder SNR (linear, 0 = inf)
};

} // namespace ns3

#endif // NR_RX_SIGNAL_H
