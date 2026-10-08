// Copyright (c) 2020 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
//
// SPDX-License-Identifier: GPL-2.0-only AND NIST-Software

/*
 * Author: Nicola Baldo <nbaldo@cttc.es>
 * This NrSlInterference, authored by NIST
 * is derived from LteInterference originally authored by Nicola Baldo <nbaldo@cttc.es>.
 */
#ifndef NR_SL_INTERFERENCE_H
#define NR_SL_INTERFERENCE_H

#include "ns3/nr-export.h"
#include "ns3/nr-interference-base.h"
#include "ns3/spectrum-value.h"

#include <list>
#include <vector>

namespace ns3
{

class NrSlChunkProcessor;

/**
 * Gaussian interference model for sidelink, i.e., all incoming signals are
 * added to the total interference.
 *
 * NrInterferenceBase combines the signals received at the same time into one
 * desired signal, which requires them to use different RBs.  A sidelink UE
 * instead receives signals from several UEs, whose RBs may overlap, so this
 * class evaluates each of them separately, with the others as interference.
 */
class NR_EXPORT NrSlInterference : public NrInterferenceBase
{
  public:
    NrSlInterference();
    ~NrSlInterference() override;

    /**
     * @brief Get the type ID.
     * @return The object TypeId
     */
    static TypeId GetTypeId();
    void DoDispose() override;

    /**
     * Add a NrSlChunkProcessor that will use the time-vs-frequency SINR
     * calculated by this NrSlInterference instance. Note that all the
     * added NrSlChunkProcessors will work in parallel.
     *
     * @param p The chunk processor for SINR evaluation
     */
    void AddSinrChunkProcessor(Ptr<NrSlChunkProcessor> p);

    /**
     * Add a NrSlChunkProcessor that will use the time-vs-frequency
     * interference calculated by this NrSlInterference instance. Note
     * that all the added NrSlChunkProcessors will work in parallel.
     *
     * @param p The chunk processor for interference evaluation
     */
    void AddInterferenceChunkProcessor(Ptr<NrSlChunkProcessor> p);

    /**
     * Add a NrSlChunkProcessor that will use the time-vs-frequency
     * power calculated by this NrSlInterference instance. Note
     * that all the added NrSlChunkProcessors will work in parallel.
     *
     * @param p The chunk processor for Reference Signal (RS) power evaluation
     */
    void AddRsPowerChunkProcessor(Ptr<NrSlChunkProcessor> p);

    /**
     * Notify that the PHY is starting an RX attempt.  Signals received at the
     * same time are numbered in the order of the calls.
     *
     * @param rxPsd The power spectral density of the signal being RX
     * @return true, since signals with overlapping RBs are also accepted
     */
    bool StartRx(Ptr<const SpectrumValue> rxPsd) override;

    void EndRx() override;

  private:
    // NrChunkProcessor objects are not notified by this class.  The private
    // access makes adding one a compile-time error.
    using NrInterferenceBase::AddInterferenceChunkProcessor;
    using NrInterferenceBase::AddRsPowerChunkProcessor;
    using NrInterferenceBase::AddSinrChunkProcessor;

    void ConditionallyEvaluateChunk() override;

    /// The power spectral density of each signal being received
    std::vector<Ptr<const SpectrumValue>> m_rxSignals;

    /** all the processor instances that need to be notified whenever
    a new reference signal chunk is calculated */
    std::list<Ptr<NrSlChunkProcessor>> m_slRsPowerChunkProcessorList;

    /** all the processor instances that need to be notified whenever
        a new SINR chunk is calculated */
    std::list<Ptr<NrSlChunkProcessor>> m_slSinrChunkProcessorList;

    /** all the processor instances that need to be notified whenever
        a new interference chunk is calculated */
    std::list<Ptr<NrSlChunkProcessor>> m_slInterfChunkProcessorList;
};

} // namespace ns3

#endif /* NR_SL_INTERFERENCE_H */
