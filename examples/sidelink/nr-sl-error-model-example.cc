// SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
//
// SPDX-License-Identifier: NIST-Software
//

// This example generates block error rate vs. SNR curves for NR sidelink
// error rate models.  Two numerologies are allowed (0 or 1).  One through five
// transmissions are allowed.  For numerology 0, the number of RBs can be set to
// 10 (one subchannel) or 50 (five subchannels).  For numerology 1, the number of RBs
// can be set to 10 (one subchannel) or 20 (two subchannels).  No interpolation is performed.
//
// Program Options:
//    --table:       Error model table [static]
//    --numerology:  Numerology [0]
//    --numTx:       Number of transmissions [1]
//    --rb:          Number of RBs [10]
//    --writeTraces: Whether to write the gnuplot file [true]
//    --snrDb:       If set, print the error rate at this exact SNR (dB)
//                   instead of generating plots [unset]
//    --mcs:         MCS for the --snrDb point query [0]
//
// In the --snrDb point-query mode, the program prints one line per
// transmission count k = 1..numTx with the unconditional (joint) TBLER
// and the per-attempt conditional TBLER at exactly the given SNR,
// exercising the runtime lookup, interpolation, and conditional
// composition (validation level 3).  For the -sci2 tables, the SCI-2
// error rate at the given SNR is printed instead.
//
// The output is a gnuplot file with all of the relevant curves of the
// error model.  The 'static' and 'epa' tables print out all MCS curves,
// while the 'static-sci2' and 'epa-sci2' tables print out only a single
// curve (because the performance is the same for all MCS)
//
// The naming convention for files are as follows:
// - sl-error-model-static-#-##.eps (# = number of transmissions, ## = RB size)
// - sl-error-model-static-sci2.eps
// - sl-error-model-epa-#-##-###.eps (# = numerology, ## = number of transmissions, ### = RB size)
// - sl-error-model-epa-sci2-#.eps (# = numerology)

#include "ns3/core-module.h"
#include "ns3/nr-module.h"
#include "ns3/stats-module.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NrSlErrorModelExample");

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
    uint32_t numRb{10}; // Number of RBs
    uint32_t snrMaxDb{0};
    bool writeTraces{true};
    double snrDb{std::numeric_limits<double>::quiet_NaN()};
    uint16_t mcsInput{0};

    CommandLine cmd(__FILE__);
    cmd.Usage("Example program to generate plots of TBLER vs. SNR");
    cmd.AddValue("table", "Error model table (static, epa, static-sci2, epa-sci2", table);
    cmd.AddValue("numerology", "Numerology", numerologyInput);
    cmd.AddValue("numTx", "Number of transmissions", numTx);
    cmd.AddValue("numRb", "Number of RBs", numRb);
    cmd.AddValue("writeTraces", "Whether to write the gnuplot file", writeTraces);
    cmd.AddValue("snrDb",
                 "If set, print the error rate at this exact SNR (dB) instead of "
                 "generating plots",
                 snrDb);
    cmd.AddValue("mcs", "MCS for the --snrDb point query", mcsInput);
    cmd.Parse(argc, argv);

    NS_ABORT_MSG_IF(table != "static" && table != "epa" && table != "static-sci2" &&
                        table != "epa-sci2",
                    "Table name incorrect");
    NS_ABORT_MSG_IF(numTx < 1 || numTx > 5, "Error, numTx must be between 1 and 5");
    auto numerology = static_cast<uint8_t>(numerologyInput);
    NS_ABORT_MSG_IF(numerology == 0 && (numRb != 10 && numRb != 50),
                    "Error, numRb must be either 10 or 50 with numerology 0");
    NS_ABORT_MSG_IF(numerology == 1 && (numRb != 10 && numRb != 20),
                    "Error, numRb must be either 10 or 20 with numerology 1");

    if (!std::isnan(snrDb))
    {
        // Point-query mode: print the error rate at exactly the given SNR
        // through the C++ error model API, then exit
        NS_ABORT_MSG_IF(mcsInput > 28, "Error, mcs must be between 0 and 28");
        auto mcs = static_cast<uint8_t>(mcsInput);
        Ptr<NrSlErrorModel> pointQueryModel;
        if (table == "static" || table == "static-sci2")
        {
            pointQueryModel = CreateObject<NrSlStaticErrorModel>();
        }
        else
        {
            pointQueryModel = CreateObject<NrSlEpaErrorModel>();
        }
        if (table == "static-sci2" || table == "epa-sci2")
        {
            std::cout << "# table mcs numerology snrDb sci2ErrorRate" << std::endl;
            std::cout << table << " " << +mcs << " " << +numerology << " " << snrDb << " "
                      << std::setprecision(9)
                      << pointQueryModel->GetSci2ErrorRate(mcs, numerology, snrDb) << std::endl;
            return 0;
        }
        uint32_t tbSizeUnused{0}; // TB size is unused by these error models
        std::cout << "# table mcs numerology numRb snrDb numTx joint conditional" << std::endl;
        double priorJoint = 1.0;
        for (uint32_t k = 1; k <= numTx; k++)
        {
            double joint = pointQueryModel->GetUnconditionalTbler(mcs,
                                                                  numerology,
                                                                  k,
                                                                  snrDb,
                                                                  tbSizeUnused,
                                                                  numRb);
            double conditional = (priorJoint > 0) ? (joint / priorJoint) : joint;
            std::cout << table << " " << +mcs << " " << +numerology << " " << numRb << " " << snrDb
                      << " " << k << " " << std::setprecision(9) << joint << " " << conditional
                      << std::endl;
            priorJoint = joint;
        }
        return 0;
    }

    std::ofstream plotfile;
    Gnuplot plot;
    Ptr<NrSlErrorModel> errorModel;
    uint8_t lastMcs{0};
    std::string prefix;
    if (table == "static")
    {
        prefix = "sl-error-model-static-" + std::to_string(numTx) + "-" + std::to_string(numRb);
        plot = Gnuplot(prefix + ".eps");
        errorModel = CreateObject<NrSlStaticErrorModel>();
        plot.SetTitle("AWGN TBLER vs. SNR, numerology=" + std::to_string(numerology) +
                      " numTx=" + std::to_string(numTx) + " RBs=" + std::to_string(numRb));
        plot.SetLegend("SNR (dB)", "TBLER");
        lastMcs = 28;
        snrMaxDb = 30;
    }
    else if (table == "epa")
    {
        prefix = "sl-error-model-epa-" + std::to_string(numerology) + "-" + std::to_string(numTx) +
                 "-" + std::to_string(numRb);
        plot = Gnuplot(prefix + ".eps");
        errorModel = CreateObject<NrSlEpaErrorModel>();
        plot.SetTitle("EPA TBLER vs. SNR, numerology=" + std::to_string(numerology) +
                      " numTx=" + std::to_string(numTx) + " RBs=" + std::to_string(numRb));
        plot.SetLegend("SNR (dB)", "TBLER");
        lastMcs = 28;
        snrMaxDb = 70;
    }
    else if (table == "static-sci2")
    {
        prefix = "sl-error-model-static-sci2";
        plot = Gnuplot(prefix + ".eps");
        errorModel = CreateObject<NrSlStaticErrorModel>();
        plot.SetTitle("AWGN SCI-2 error rate vs. SNR");
        plot.SetLegend("SNR (dB)", "error rate");
        lastMcs = 0;
        snrMaxDb = 30;
    }
    else if (table == "epa-sci2")
    {
        prefix = "sl-error-model-epa-sci2-" + std::to_string(numerology);
        plot = Gnuplot(prefix + ".eps");
        errorModel = CreateObject<NrSlEpaErrorModel>();
        plot.SetTitle("EPA SCI-2 vs. SNR, numerology=" + std::to_string(numerology));
        plot.SetLegend("SNR (dB)", "error rate");
        lastMcs = 0;
        snrMaxDb = 70;
    }
    else
    {
        std::cerr << "Error, table type " << table << " unknown" << std::endl;
    }
    for (uint8_t mcs = 0; mcs <= lastMcs; mcs++)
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
            auto errorRate = GetErrorRate(table, numTx, errorModel, mcs, numerology, snrDb, numRb);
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
            auto errorRate = GetErrorRate(table, numTx, errorModel, mcs, numerology, snrDb, numRb);
            NS_LOG_DEBUG("adding snrDb " << snrDb << " errorRate " << errorRate);
            dataset.Add(snrDb, errorRate);
        }
        // Now plot at 0.1 dB increments the rest of the way
        for (double snrDb = rightEdge - 2; snrDb >= leftEdge; snrDb -= 0.1)
        {
            auto errorRate = GetErrorRate(table, numTx, errorModel, mcs, numerology, snrDb, numRb);
            NS_LOG_DEBUG("adding snrDb " << snrDb << " errorRate " << errorRate);
            dataset.Add(snrDb, errorRate);
        }
        dataset.SetTitle("MCS " + std::to_string(mcs));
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
