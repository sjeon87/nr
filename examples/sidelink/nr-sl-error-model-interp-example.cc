// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

// This example generates block error rate vs. SNR curves for NR sidelink
// error rate models.  Two numerologies are allowed (0 or 1).  One through five
// transmissions are allowed.
//
// Interpolation is performed by this example.  For numerology 0, the number of RBs is swept
// from 10 to 100 (10, 20, 30, 40, 50, 80, 100).  For numerology 1, the number of RBs is swept
// from 10 to 50 (10, 20, 30, 40, 50).  A configurable MCS is used and only one MCS value is
// tested, unlike the nr-sl-error-model-example.cc where the MCS values are swept.
//
// Program Options:
//    --table:       Error model table [static]
//    --numerology:  Numerology [0]
//    --numTx:       Number of transmissions [1]
//    --mcs:         MCS value [0]
//    --writeTraces: Whether to write the gnuplot file [true]
//
// The output is a gnuplot file with all of the relevant curves of the
// error model.
//
// The naming convention for files are as follows:
// - sl-error-model-interp-static-#-mcs-##.pdf (# = number of transmissions, ## MCS)
// - sl-error-model-interp-epa-#-##-mcs-###.pdf (# = numerology, ## = number of transmissions, ### =
// MCS)

#include "ns3/core-module.h"
#include "ns3/nr-module.h"
#include "ns3/stats-module.h"

#include <fstream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlErrorModelInterpExample");

// Forward declaration
double GetErrorRate(std::string table,
                    uint32_t numTx,
                    Ptr<NrSlErrorModel> errorModel,
                    uint8_t mcs,
                    uint8_t numerology,
                    double snrDb,
                    uint32_t numRb);

int
main(int argc, char* argv[])
{
    std::string table{"static"};
    uint32_t numTx{1};
    // The input is a uint16_t so that the default prints out in the command
    // line argument help statements.  Below, it is narrowed to a uint8_t.
    uint16_t numerologyInput{0};
    uint32_t snrMaxDb{0};
    uint8_t mcs{0};
    bool writeTraces{true};

    CommandLine cmd(__FILE__);
    cmd.Usage("Example program to generate plots of TBLER vs. SNR");
    cmd.AddValue("table", "Error model table (static, epa, static-sci2, epa-sci2", table);
    cmd.AddValue("numerology", "Numerology", numerologyInput);
    cmd.AddValue("mcs", "MCS value to use", mcs);
    cmd.AddValue("writeTraces", "Whether to write the gnuplot file", writeTraces);
    cmd.Parse(argc, argv);

    NS_ABORT_MSG_IF(table != "static" && table != "epa", "Table name incorrect");
    NS_ABORT_MSG_IF(numTx < 1 || numTx > 5, "Error, numTx must be between 1 and 5");
    auto numerology = static_cast<uint8_t>(numerologyInput);

    std::ofstream plotfile;
    Gnuplot plot;
    Ptr<NrSlErrorModel> errorModel;
    std::string prefix;
    if (table == "static")
    {
        prefix = "sl-error-model-interp-static-" + std::to_string(numTx) + "-mcs-" +
                 std::to_string(uint16_t(mcs));
        plot = Gnuplot(prefix + ".eps");
        errorModel = CreateObject<NrSlStaticErrorModel>();
        plot.SetTitle("AWGN TBLER vs. SNR, numerology=" + std::to_string(numerology) +
                      " numTx=" + std::to_string(numTx) + " MCS=" + std::to_string(uint16_t(mcs)));
        plot.SetLegend("SNR (dB)", "TBLER");
        snrMaxDb = 30;
    }
    else if (table == "epa")
    {
        prefix = "sl-error-model-interp-epa-" + std::to_string(numerology) + "-" +
                 std::to_string(numTx) + "-mcs-" + std::to_string(uint16_t(mcs));
        plot = Gnuplot(prefix + ".eps");
        errorModel = CreateObject<NrSlEpaErrorModel>();
        plot.SetTitle("EPA TBLER vs. SNR, numerology=" + std::to_string(numerology) +
                      " numTx=" + std::to_string(numTx) + " RBs=" + std::to_string(uint16_t(mcs)));
        plot.SetLegend("SNR (dB)", "TBLER");
        snrMaxDb = 70;
    }
    else
    {
        std::cerr << "Error, table type " << table << " unknown" << std::endl;
    }

    // Define RB counts to plot based on numerology:
    // - Numerology 0: solid for 10, 50 RB; dashed for 20, 30, 40, 80, 100 RB
    // - Numerology 1: solid for 10, 20 RB; dashed for 30, 40, 50 RB
    struct RbConfig
    {
        uint32_t numRbs;
        bool solid; // true = solid line, false = dashed line
    };

    std::vector<RbConfig> rbConfigs;
    if (numerology == 0)
    {
        rbConfigs = {{10, true},
                     {20, false},
                     {30, false},
                     {40, false},
                     {50, true},
                     {80, false},
                     {100, false}};
    }
    else
    {
        // numerology 1
        rbConfigs = {{10, true}, {20, true}, {30, false}, {40, false}, {50, false}};
    }

    for (const auto& rbConfig : rbConfigs)
    {
        Gnuplot2dDataset dataset;
        NS_LOG_INFO("Checking MCS " << +mcs);
        // Find left and right edge of data points for this MCS
        // right edge is first observed non-zero value, plus 1 dB
        // left edge is first observed value of 1, minus 1 dB
        double rightEdge = 30;
        double leftEdge = -10;
        double lastErrorRate = 0;
        for (double snrDb = snrMaxDb; snrDb >= -10; snrDb -= 1)
        {
            auto errorRate =
                GetErrorRate(table, numTx, errorModel, mcs, numerology, snrDb, rbConfig.numRbs);
            if (lastErrorRate == 0 && errorRate > 0)
            {
                rightEdge = snrDb + 1;
                NS_LOG_INFO("Setting right edge to " << rightEdge << " dB for mcs " << +mcs);
            }
            else if (lastErrorRate < 1 && errorRate == 1)
            {
                leftEdge = snrDb - 0.5;
                NS_LOG_INFO("Setting left edge to " << leftEdge << " dB for mcs " << +mcs);
            }
            lastErrorRate = errorRate;
        }
        // Now plot at 0.01 dB increments in the region close to the curve edge
        for (double snrDb = rightEdge; snrDb >= rightEdge - 2; snrDb -= 0.001)
        {
            auto errorRate =
                GetErrorRate(table, numTx, errorModel, mcs, numerology, snrDb, rbConfig.numRbs);
            NS_LOG_DEBUG("adding snrDb " << snrDb << " errorRate " << errorRate);
            dataset.Add(snrDb, errorRate);
        }
        // Now plot at 0.1 dB increments the rest of the way
        for (double snrDb = rightEdge - 2; snrDb >= leftEdge; snrDb -= 0.1)
        {
            auto errorRate =
                GetErrorRate(table, numTx, errorModel, mcs, numerology, snrDb, rbConfig.numRbs);
            NS_LOG_DEBUG("adding snrDb " << snrDb << " errorRate " << errorRate);
            dataset.Add(snrDb, errorRate);
        }
        dataset.SetTitle("RBs = " + std::to_string(rbConfig.numRbs));
        dataset.SetStyle(Gnuplot2dDataset::LINES);
        if (!rbConfig.solid)
        {
            dataset.SetExtra("dashtype \".\""); // dashed line
        }
        plot.AddDataset(dataset);
    }

    plot.SetTerminal("postscript eps color enh \"Times-BoldItalic\"");
    std::string xrangeStr = "set xrange [-10:" + std::to_string(snrMaxDb) + "]";
    plot.SetExtra(xrangeStr + "\n\
set logscale y 10\n\
set grid back\n\
# Set major grid style to be solid black, width 0.8\n\
set style line 101 lc rgb \"black\" lt 1 lw 0.8\n\
# Set minor grid style to be dashed black, width 0.5\n\
set style line 102 lc rgb \"black\" lt 0 lw 0.5\n\
# Enable minor x-grids at 10 minor ticks per major tick\n\
set mxtics 10\n\
set grid xtics mxtics ytics mytics ls 101, ls 102\n\
set yrange [0.00001:5]\n\
set format y \"%h\"\n\
set linetype 1 linewidth 5\n\
set linetype 2 linewidth 5\n\
set linetype 3 linewidth 5\n\
set linetype 4 linewidth 5\n\
set linetype 5 linewidth 5\n\
set linetype 6 linewidth 5\n\
set linetype 7 linewidth 5\n\
set linetype 8 linewidth 5\n\
set linetype 9 linewidth 5\n\
set linetype 10 linewidth 5\n\
set linetype 11 linewidth 5\n\
set linetype 12 linewidth 5\n\
set linetype 13 linewidth 5\n\
set linetype 14 linewidth 5\n\
set linetype 15 linewidth 5\n\
set linetype 16 linewidth 5");

    if (writeTraces)
    {
        plotfile.open(prefix + ".plt", std::ofstream::out);
        plot.GenerateOutput(plotfile);
        plotfile.close();
    }

    return 0;
}

double
GetErrorRate(std::string table,
             uint32_t numTx,
             Ptr<NrSlErrorModel> errorModel,
             uint8_t mcs,
             uint8_t numerology,
             double snrDb,
             uint32_t numRb)
{
    double errorRate{0};
    uint32_t tbSizeUnused{0}; // TB size is unused by these error models
    if (table == "static" || table == "epa")
    {
        // Plot the unconditional TBLER after numTx transmissions, matching
        // the link simulation reference curves
        errorRate =
            errorModel->GetUnconditionalTbler(mcs, numerology, numTx, snrDb, tbSizeUnused, numRb);
    }
    else if (table == "static-sci2" || table == "epa-sci2")
    {
        errorRate = errorModel->GetSci2ErrorRate(mcs, numerology, snrDb);
    }
    return errorRate;
}
