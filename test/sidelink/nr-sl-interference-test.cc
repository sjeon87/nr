// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software

/**
 * @file nr-sl-interference-test.cc
 * @ingroup test
 *
 * Test the SINR, interference and received power that NrSlInterference
 * reports through NrSlChunkProcessor, with one entry per signal received at
 * the same time.  The signals are added in the order used by
 * NrSlSpectrumPhy, and the expected values are calculated by hand.
 */

#include "ns3/nr-sl-chunk-processor.h"
#include "ns3/nr-sl-interference.h"
#include "ns3/nstime.h"
#include "ns3/simulator.h"
#include "ns3/spectrum-model.h"
#include "ns3/spectrum-value.h"
#include "ns3/test.h"

#include <limits>
#include <string>
#include <vector>

using namespace ns3;

namespace
{

/// Power spectral density, or SINR, of each RB
using RbValues = std::vector<double>;

constexpr std::size_t NUM_RBS = 4; ///< Number of RBs of the spectrum model
constexpr double NOISE = 2.0;      ///< Noise power spectral density in each RB

} // namespace

/**
 * @ingroup nr-test
 *
 * Base class with an NrSlInterference object and a record of its reports
 */
class NrSlInterferenceTestCase : public TestCase
{
  public:
    /**
     * Constructor
     * @param name The test case name
     */
    NrSlInterferenceTestCase(const std::string& name);

  protected:
    /// The values passed to a chunk processor callback, one per received signal
    using Report = std::vector<SpectrumValue>;

    void DoSetup() override;
    void DoTeardown() override;

    /**
     * Create a power spectral density
     * @param values The value of each RB
     * @return The power spectral density
     */
    Ptr<SpectrumValue> CreatePsd(const RbValues& values) const;

    /**
     * Schedule a signal that the receiver does not try to receive
     * @param start The start time
     * @param duration The duration
     * @param psd The power spectral density of each RB
     */
    void ScheduleInterferer(Time start, Time duration, const RbValues& psd);

    /**
     * Schedule the reception of signals that start and end at the same time
     * @param start The start time
     * @param duration The duration
     * @param psds The power spectral density of each RB, for each signal
     */
    void ScheduleReception(Time start, Time duration, const std::vector<RbValues>& psds);

    /**
     * Check a report
     * @param reports The reports of a chunk processor
     * @param index The index of the report to check
     * @param expected The expected value of each RB, for each signal
     * @param what The reported quantity
     */
    void CheckReport(const std::vector<Report>& reports,
                     std::size_t index,
                     const std::vector<RbValues>& expected,
                     const std::string& what);

    Ptr<NrSlInterference> m_interference; ///< The object under test
    std::vector<Report> m_sinr;           ///< SINR reports
    std::vector<Report> m_interf;         ///< Interference (plus noise) reports
    std::vector<Report> m_rsPower;        ///< Received power reports

  private:
    /**
     * Create a chunk processor that records its reports
     * @param reports The record
     * @return The chunk processor
     */
    Ptr<NrSlChunkProcessor> CreateRecorder(std::vector<Report>& reports) const;

    Ptr<SpectrumModel> m_model; ///< The spectrum model
};

NrSlInterferenceTestCase::NrSlInterferenceTestCase(const std::string& name)
    : TestCase(name)
{
}

void
NrSlInterferenceTestCase::DoSetup()
{
    std::vector<double> centerFrequencies;
    centerFrequencies.reserve(NUM_RBS);
    for (std::size_t rb = 0; rb < NUM_RBS; ++rb)
    {
        centerFrequencies.push_back(5.89e9 + rb * 180e3);
    }
    m_model = Create<SpectrumModel>(centerFrequencies);
    m_interference = CreateObject<NrSlInterference>();
    m_interference->AddSinrChunkProcessor(CreateRecorder(m_sinr));
    m_interference->AddInterferenceChunkProcessor(CreateRecorder(m_interf));
    m_interference->AddRsPowerChunkProcessor(CreateRecorder(m_rsPower));
    m_interference->SetNoisePowerSpectralDensity(CreatePsd(RbValues(NUM_RBS, NOISE)));
}

void
NrSlInterferenceTestCase::DoTeardown()
{
    Simulator::Destroy();
    m_interference->Dispose();
    m_interference = nullptr;
    m_model = nullptr;
}

Ptr<NrSlChunkProcessor>
NrSlInterferenceTestCase::CreateRecorder(std::vector<Report>& reports) const
{
    auto processor = Create<NrSlChunkProcessor>();
    processor->AddCallback(
        NrSlChunkProcessorCallback([&reports](Report report) { reports.push_back(report); }));
    return processor;
}

Ptr<SpectrumValue>
NrSlInterferenceTestCase::CreatePsd(const RbValues& values) const
{
    auto psd = Create<SpectrumValue>(m_model);
    for (std::size_t rb = 0; rb < values.size(); ++rb)
    {
        (*psd)[rb] = values[rb];
    }
    return psd;
}

void
NrSlInterferenceTestCase::ScheduleInterferer(Time start, Time duration, const RbValues& psd)
{
    Simulator::Schedule(start,
                        &NrSlInterference::AddSignal,
                        m_interference,
                        CreatePsd(psd),
                        duration);
}

void
NrSlInterferenceTestCase::ScheduleReception(Time start,
                                            Time duration,
                                            const std::vector<RbValues>& psds)
{
    for (const auto& values : psds)
    {
        auto psd = CreatePsd(values);
        Simulator::Schedule(start, &NrSlInterference::AddSignal, m_interference, psd, duration);
        Simulator::Schedule(start, &NrSlInterference::StartRx, m_interference, psd);
    }
    // Schedule EndRx() from the start time, so that it runs after the expiry of the signals
    Simulator::Schedule(start, [this, duration]() {
        Simulator::Schedule(duration, &NrSlInterference::EndRx, m_interference);
    });
}

void
NrSlInterferenceTestCase::CheckReport(const std::vector<Report>& reports,
                                      std::size_t index,
                                      const std::vector<RbValues>& expected,
                                      const std::string& what)
{
    NS_TEST_ASSERT_MSG_GT(reports.size(), index, what << ": missing report " << index);
    const auto& report = reports[index];
    NS_TEST_ASSERT_MSG_EQ(report.size(), expected.size(), what << ": wrong number of signals");
    for (std::size_t signal = 0; signal < expected.size(); ++signal)
    {
        for (std::size_t rb = 0; rb < NUM_RBS; ++rb)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(report[signal][rb],
                                      expected[signal][rb],
                                      1e-9,
                                      what << " of signal " << signal << " in RB " << rb);
        }
    }
}

/**
 * @ingroup nr-test
 *
 * One signal and noise
 */
class NrSlInterferenceSingleSignalTestCase : public NrSlInterferenceTestCase
{
  public:
    NrSlInterferenceSingleSignalTestCase()
        : NrSlInterferenceTestCase("single-signal")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlInterferenceSingleSignalTestCase::DoRun()
{
    // Each inner vector is one signal, with one value per RB: here the received power spectral
    // density in RBs 0 to 3.  The values differ to detect mixed-up RBs; RB 3 is not used.
    ScheduleReception(MilliSeconds(1), MilliSeconds(1), {{8, 4, 2, 0}});
    Simulator::Run();

    NS_TEST_EXPECT_MSG_EQ(m_sinr.size(), 1, "One report per reception");
    // Without interferers, the SINR of each RB is its signal divided by the noise (NOISE = 2):
    // {8/2, 4/2, 2/2, 0/2}
    CheckReport(m_sinr, 0, {{4, 2, 1, 0}}, "SINR");
    // Only the noise remains: the signal must not count as interference to itself
    CheckReport(m_interf, 0, {{2, 2, 2, 2}}, "Interference");
    // The received power is that of the signal alone, without the noise
    CheckReport(m_rsPower, 0, {{8, 4, 2, 0}}, "Received power");
}

/**
 * @ingroup nr-test
 *
 * An interferer in two of the RBs, during a quarter of the reception.  The
 * reported values are averages over time.
 */
class NrSlInterferencePartialInterfererTestCase : public NrSlInterferenceTestCase
{
  public:
    NrSlInterferencePartialInterfererTestCase()
        : NrSlInterferenceTestCase("partial-interferer")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlInterferencePartialInterfererTestCase::DoRun()
{
    ScheduleReception(MilliSeconds(1), MicroSeconds(1000), {{8, 8, 8, 8}});
    ScheduleInterferer(MicroSeconds(1250), MicroSeconds(250), {6, 6, 0, 0});
    Simulator::Run();

    // In RBs 0 and 1, the SINR is 8 / 2 for 750 us and 8 / (6 + 2) for 250 us
    CheckReport(m_sinr, 0, {{3.25, 3.25, 4, 4}}, "SINR");
    // The interferer counts only in its own RBs, and only while it is present
    CheckReport(m_interf, 0, {{3.5, 3.5, 2, 2}}, "Interference");
    // An interferer must not change the received power of the signal
    CheckReport(m_rsPower, 0, {{8, 8, 8, 8}}, "Received power");
}

/**
 * @ingroup nr-test
 *
 * Two signals received at the same time in different RBs.  Neither reduces
 * the SINR of the other, and the reports follow the order of StartRx().
 */
class NrSlInterferenceSimultaneousOrthogonalTestCase : public NrSlInterferenceTestCase
{
  public:
    NrSlInterferenceSimultaneousOrthogonalTestCase()
        : NrSlInterferenceTestCase("simultaneous-orthogonal")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlInterferenceSimultaneousOrthogonalTestCase::DoRun()
{
    ScheduleReception(MilliSeconds(1), MilliSeconds(1), {{8, 8, 0, 0}, {0, 0, 4, 4}});
    Simulator::Run();

    // Each signal has the same SINR in its own RBs as if it were received alone
    CheckReport(m_sinr, 0, {{4, 4, 0, 0}, {0, 0, 2, 2}}, "SINR");
    // Each signal sees the other as interference, but only in RBs that it does not use
    CheckReport(m_interf, 0, {{2, 2, 6, 6}, {10, 10, 2, 2}}, "Interference");
    // The powers of simultaneous signals are reported separately, not summed
    CheckReport(m_rsPower, 0, {{8, 8, 0, 0}, {0, 0, 4, 4}}, "Received power");
}

/**
 * @ingroup nr-test
 *
 * Two signals received at the same time that share RB 1, where each is
 * interference to the other
 */
class NrSlInterferenceSimultaneousOverlappingTestCase : public NrSlInterferenceTestCase
{
  public:
    NrSlInterferenceSimultaneousOverlappingTestCase()
        : NrSlInterferenceTestCase("simultaneous-overlapping")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlInterferenceSimultaneousOverlappingTestCase::DoRun()
{
    ScheduleReception(MilliSeconds(1), MilliSeconds(1), {{8, 8, 0, 0}, {0, 6, 6, 0}});
    Simulator::Run();

    // The collision lowers the SINR of both signals, but only in the shared RB 1:
    // 8 / (6 + 2) for the first signal and 6 / (8 + 2) for the second
    CheckReport(m_sinr, 0, {{4, 1, 0, 0}, {0, 0.6, 3, 0}}, "SINR");
    // Each signal sees the noise plus the other signal, in every RB that the other uses
    CheckReport(m_interf, 0, {{2, 8, 8, 2}, {10, 10, 2, 2}}, "Interference");
    // The collision must not change the received power of either signal
    CheckReport(m_rsPower, 0, {{8, 8, 0, 0}, {0, 6, 6, 0}}, "Received power");
}

/**
 * @ingroup nr-test
 *
 * A reception of two signals followed by a reception of one signal
 */
class NrSlInterferenceConsecutiveReceptionsTestCase : public NrSlInterferenceTestCase
{
  public:
    NrSlInterferenceConsecutiveReceptionsTestCase()
        : NrSlInterferenceTestCase("consecutive-receptions")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlInterferenceConsecutiveReceptionsTestCase::DoRun()
{
    ScheduleReception(MilliSeconds(1), MilliSeconds(1), {{8, 8, 0, 0}, {0, 6, 6, 0}});
    ScheduleReception(MilliSeconds(3), MilliSeconds(1), {{4, 4, 4, 4}});
    Simulator::Run();

    NS_TEST_EXPECT_MSG_EQ(m_sinr.size(), 2, "One report per reception");
    // Report 1 is the second reception: one signal, with the SINR it would have on its own
    CheckReport(m_sinr, 1, {{2, 2, 2, 2}}, "SINR");
    // Only the noise remains: the expired signals no longer count as interference
    CheckReport(m_interf, 1, {{2, 2, 2, 2}}, "Interference");
    // The power comes from the new signal only, not averaged with the first reception
    CheckReport(m_rsPower, 1, {{4, 4, 4, 4}}, "Received power");
}

/**
 * @ingroup nr-test
 *
 * A change of the noise power spectral density during a reception aborts the
 * reception and discards the signals.  Their expiry after the change must not
 * affect the next reception.
 */
class NrSlInterferenceNoiseResetTestCase : public NrSlInterferenceTestCase
{
  public:
    NrSlInterferenceNoiseResetTestCase()
        : NrSlInterferenceTestCase("noise-reset")
    {
    }

  private:
    void DoRun() override;
};

void
NrSlInterferenceNoiseResetTestCase::DoRun()
{
    ScheduleReception(MilliSeconds(1), MilliSeconds(1), {{8, 8, 8, 8}});
    Simulator::Schedule(MicroSeconds(1500),
                        &NrSlInterference::SetNoisePowerSpectralDensity,
                        m_interference,
                        CreatePsd(RbValues(NUM_RBS, 2 * NOISE)));
    ScheduleReception(MilliSeconds(3), MilliSeconds(1), {{8, 8, 8, 8}});
    Simulator::Run();

    NS_TEST_EXPECT_MSG_EQ(m_sinr.size(), 1, "The aborted reception must not be reported");
    // The SINR of the second reception uses the new noise: 8 / 4
    CheckReport(m_sinr, 0, {{2, 2, 2, 2}}, "SINR");
    // Exactly the new noise: subtracting the discarded signal at its expiry would lower this
    CheckReport(m_interf, 0, {{4, 4, 4, 4}}, "Interference");
    // The received power does not depend on the noise
    CheckReport(m_rsPower, 0, {{8, 8, 8, 8}}, "Received power");
}

/**
 * @ingroup nr-test
 *
 * An ordinary reception after the expiry of a signal so strong that adding it
 * to the sum of signals absorbs an ordinary signal, or makes the sum infinite.
 * The scenario is that of the nr-interference-saturating-signal test suite.
 */
class NrSlInterferenceSaturatingSignalTestCase : public NrSlInterferenceTestCase
{
  public:
    /**
     * Constructor
     * @param name The test case name
     * @param saturatingPsd The saturating power spectral density in each RB, or 0 for no signal
     * @param interfererOutlives Whether the ordinary interferer is present during the reception
     */
    NrSlInterferenceSaturatingSignalTestCase(const std::string& name,
                                             double saturatingPsd,
                                             bool interfererOutlives)
        : NrSlInterferenceTestCase(name),
          m_saturatingPsd(saturatingPsd),
          m_interfererOutlives(interfererOutlives)
    {
    }

  private:
    void DoRun() override;

    double m_saturatingPsd;    ///< Saturating power spectral density in each RB (0 = no signal)
    bool m_interfererOutlives; ///< Whether the interferer is present during the reception
};

void
NrSlInterferenceSaturatingSignalTestCase::DoRun()
{
    // The saturating signal and the interferer start together, while the receiver is idle
    if (m_saturatingPsd != 0)
    {
        ScheduleInterferer(MilliSeconds(1), MilliSeconds(1), RbValues(NUM_RBS, m_saturatingPsd));
    }
    ScheduleInterferer(MilliSeconds(1),
                       MilliSeconds(m_interfererOutlives ? 4 : 1),
                       RbValues(NUM_RBS, 6));
    ScheduleReception(MilliSeconds(3), MilliSeconds(1), {{8, 8, 8, 8}});
    Simulator::Run();

    // The saturating signal must leave no trace, and an interferer that is still present must
    // count in full although it was absorbed
    const double interference = NOISE + (m_interfererOutlives ? 6 : 0);
    CheckReport(m_interf, 0, {RbValues(NUM_RBS, interference)}, "Interference");
    CheckReport(m_sinr, 0, {RbValues(NUM_RBS, 8 / interference)}, "SINR");
}

/**
 * @ingroup nr-test
 *
 * Test suite for NrSlInterference
 */
class NrSlInterferenceTestSuite : public TestSuite
{
  public:
    NrSlInterferenceTestSuite();
};

NrSlInterferenceTestSuite::NrSlInterferenceTestSuite()
    : TestSuite("nr-sl-interference", Type::UNIT)
{
    AddTestCase(new NrSlInterferenceSingleSignalTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlInterferencePartialInterfererTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlInterferenceSimultaneousOrthogonalTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlInterferenceSimultaneousOverlappingTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlInterferenceConsecutiveReceptionsTestCase, TestCase::Duration::QUICK);
    AddTestCase(new NrSlInterferenceNoiseResetTestCase, TestCase::Duration::QUICK);

    const double finite = 1e30;
    const double infinite = std::numeric_limits<double>::infinity();
    AddTestCase(new NrSlInterferenceSaturatingSignalTestCase("saturating-control", 0, false),
                TestCase::Duration::QUICK);
    AddTestCase(new NrSlInterferenceSaturatingSignalTestCase("saturating-finite", finite, false),
                TestCase::Duration::QUICK);
    AddTestCase(
        new NrSlInterferenceSaturatingSignalTestCase("saturating-infinite", infinite, false),
        TestCase::Duration::QUICK);
    AddTestCase(new NrSlInterferenceSaturatingSignalTestCase("saturating-finite-live-interferer",
                                                             finite,
                                                             true),
                TestCase::Duration::QUICK);
}

/// Static variable for test initialization
static NrSlInterferenceTestSuite g_nrSlInterferenceTestSuite;
