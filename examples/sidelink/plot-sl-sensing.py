#!/usr/bin/python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software

"""Plot one execution of the NR sidelink sensing algorithm (TS 38.214 Sec. 8.1.4).

The input is a trace written by NrSlTraceHelper::WriteSensingTrace(), either through
NrSlTraceHelper::TraceSensingAlgorithm() or directly by a test.  Each execution is a
'#Trace,key=value,...' header line followed by records (see WriteSensingTrace()).

The top panel shows the sensing window: the slots of the transmit history (full
height) and the sensed SCIs, colored by RSRP.  The bottom panel shows the selection
window: each subchannel of a pool slot is colored by the most favorable fate in the
algorithm among the step-4 candidates covering it (or, with --by-start, each candidate
is drawn at its starting subchannel only), slots of the selection window outside the
pool are shaded, and the step-6 projected reservations are outlined.

An execution is selected either by --label or by --node and --slot.
"""

import argparse
import sys

import matplotlib
from matplotlib import pyplot
from matplotlib.colors import Normalize
from matplotlib.patches import Patch, Rectangle
from matplotlib.ticker import MaxNLocator

CATEGORIES = {
    "candidate": ("#1f4e9c", "candidate"),
    "step5": ("#8c8c8c", "excluded by step 5"),
    "step5a": ("#9ecae1", "restored by step 5a"),
    "step6": ("#d62728", "excluded by step 6"),
    "step7": ("#ff9f1c", "restored by step 7"),
}
# Order in which a cell covered by several candidates takes its category
CATEGORY_RANK = ["candidate", "step7", "step5a", "step6", "step5"]
NOT_IN_POOL_COLOR = "#e6e6e6"
SEPARATOR_COLOR = "#bdbdbd"
# Slot separators are thinned when a panel shows more than this many slots
MAX_FULL_WIDTH_SLOT_SEPARATORS = 120
TX_COLOR = "#404040"
RESV_COLOR = "black"
RSRP_CMAP = "viridis"


def parse(file_name):
    """Return the list of traced executions in the file."""
    traces = []
    with open(file_name) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            fields = line.split(",")
            if fields[0] == "#Trace":
                header = dict(field.split("=", 1) for field in fields[1:])
                traces.append({"header": header, "cand": [], "sci": [], "resv": [], "tx": []})
            elif traces and fields[0] in ("cand", "sci", "resv", "tx"):
                traces[-1][fields[0]].append(fields[1:])
    return traces


def category(cand, step5a_reset):
    """Return the category of a candidate record (slot,start,len,after5,afterPass1,final)."""
    after_step5, after_first_pass, final = (cand[3] == "1", cand[4] == "1", cand[5] == "1")
    if final:
        if not after_step5 and step5a_reset:
            return "step5a"
        if not after_first_pass:
            return "step7"
        return "candidate"
    if not after_step5 and not step5a_reset:
        return "step5"
    return "step6"


def select(traces, args):
    if args.label is not None:
        return [t for t in traces if t["header"].get("label") == args.label]
    return [
        t
        for t in traces
        if t["header"].get("node") == args.node and t["header"].get("slot") == args.slot
    ]


def axis_range(header, args, key, default):
    value = getattr(args, key)
    if value is None:
        value = header.get(key)
    return default if value is None else int(value)


def setup_axis(ax, subch, title):
    """Label the axis and draw the separators; call after the x limits are set."""
    ax.set_ylim(0, subch)
    ax.set_yticks([s + 0.5 for s in range(subch)], labels=[str(s) for s in range(subch)])
    # Separators are drawn above the resources so that they show on every color
    for s in range(1, subch):
        ax.axhline(s, color=SEPARATOR_COLOR, linewidth=0.5, zorder=2.5)
    xmin, xmax = ax.get_xlim()
    width = 0.5 * min(1.0, MAX_FULL_WIDTH_SLOT_SEPARATORS / max(xmax - xmin, 1))
    for slot in range(int(xmin) + 1, int(xmax)):
        ax.axvline(slot, color=SEPARATOR_COLOR, linewidth=width, zorder=2.5)
    ax.set_ylabel("subchannel")
    ax.xaxis.set_major_locator(MaxNLocator(integer=True))
    ax.set_title(title, fontsize=10)


def plot(trace, args):
    h = trace["header"]
    n = int(h["slot"])
    t0, t1, t2 = int(h["t0"]), int(h["t1"]), int(h["t2"])
    subch = int(h["subch"])
    step5a_reset = h.get("step5aReset") == "1"

    fig, (ax1, ax2) = pyplot.subplots(2, figsize=(8, 6), constrained_layout=True)
    if "label" in h:
        fig.suptitle(h["label"])
    else:
        fig.suptitle(
            "Node %s at time %s s (normalized slot %d)" % (h.get("node"), h.get("time"), n)
        )

    # Sensing window [n - T0, n)
    rsrps = [float(s[4]) for s in trace["sci"]]
    norm = Normalize(min(rsrps) - 1, max(rsrps) + 1) if rsrps else Normalize(-130, -40)
    cmap = matplotlib.colormaps[RSRP_CMAP]
    for tx in trace["tx"]:
        ax1.add_patch(Rectangle((int(tx[0]), 0), 1, subch, color=TX_COLOR, zorder=1))
    annotate = len(trace["sci"]) <= 30
    for sci in trace["sci"]:
        slot, start, length, prio = int(sci[0]), int(sci[1]), int(sci[2]), sci[3]
        ax1.add_patch(
            Rectangle((slot, start), 1, length, color=cmap(norm(float(sci[4]))), zorder=2)
        )
        if annotate:
            ax1.text(
                slot + 0.5,
                start + length / 2,
                "p" + prio,
                ha="center",
                va="center",
                fontsize=6,
                color="white",
                zorder=3,
            )
    ax1.set_xlim(axis_range(h, args, "sensingXmin", n - t0), axis_range(h, args, "sensingXmax", n))
    setup_axis(ax1, subch, "Sensing window (own transmissions: dark gray; sensed SCIs: by RSRP)")
    if rsrps:
        fig.colorbar(matplotlib.cm.ScalarMappable(norm=norm, cmap=cmap), ax=ax1, label="RSRP (dBm)")

    # Selection window [n + T1, n + T2], extended to show projections beyond T2
    xmax_default = n + t2 + 1
    cells = {}
    for cand in trace["cand"]:
        slot, start, length = int(cand[0]), int(cand[1]), int(cand[2])
        cat = category(cand, step5a_reset)
        covered = [start] if args.by_start else range(start, start + length)
        for sc in covered:
            old = cells.get((slot, sc))
            if old is None or CATEGORY_RANK.index(cat) < CATEGORY_RANK.index(old):
                cells[(slot, sc)] = cat
    for (slot, sc), cat in cells.items():
        ax2.add_patch(Rectangle((slot, sc), 1, 1, color=CATEGORIES[cat][0], zorder=1))
    pool_slots = {int(cand[0]) for cand in trace["cand"]}
    for slot in range(n + t1, n + t2 + 1):
        if slot not in pool_slots:
            ax2.add_patch(Rectangle((slot, 0), 1, subch, color=NOT_IN_POOL_COLOR, zorder=1))
    for resv in trace["resv"]:
        slot, start, length = int(resv[1]), int(resv[2]), int(resv[3])
        ax2.add_patch(
            Rectangle(
                (slot + 0.05, start + 0.05),
                0.9,
                length - 0.1,
                fill=False,
                edgecolor=RESV_COLOR,
                linewidth=1.2,
                hatch="//",
                zorder=2,
            )
        )
    for edge in (n + t1, n + t2 + 1):
        ax2.axvline(edge, color="gray", linestyle="dashed", linewidth=0.8)
    ax2.set_xlim(axis_range(h, args, "xmin", n), axis_range(h, args, "xmax", xmax_default))
    setup_axis(
        ax2,
        subch,
        "Selection window [n+T1, n+T2]"
        + (" (candidates at their starting subchannel)" if args.by_start else ""),
    )
    ax2.set_xlabel("Normalized slot number")
    handles = [Patch(color=c, label=label) for c, label in CATEGORIES.values()]
    handles.append(Patch(color=NOT_IN_POOL_COLOR, label="not in pool"))
    handles.append(Patch(facecolor="white", edgecolor=RESV_COLOR, hatch="//", label="reserved"))
    ax2.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.25), ncol=3, fontsize=8)

    subtitle = (
        "L_subCH (contiguous resources needed) = %s, prio_TX=%s, C_resel=%s, "
        "P'rsvp_TX=%s slots, threshold increase %s dB"
    ) % (
        h.get("lSubch"),
        h.get("prio"),
        h.get("cResel"),
        h.get("pPrimeRsvpTx"),
        h.get("rsrpIncrease"),
    )
    if step5a_reset:
        subtitle += ", step 5a reset"
    fig.text(0.5, -0.02, subtitle, ha="center", fontsize=8)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--file", help="Trace file name", default="sl-example-sensing-0.dat")
    parser.add_argument("--list", help="List the traced executions, and exit", action="store_true")
    parser.add_argument("--label", help="Label of the execution to plot")
    parser.add_argument("--node", help="Node of the execution to plot (with --slot)")
    parser.add_argument("--slot", help="Normalized slot of the execution to plot (with --node)")
    parser.add_argument("--out", help="Output file name (default derived from the selection)")
    parser.add_argument("--show", help="Show plot instead of saving it", action="store_true")
    parser.add_argument(
        "--by-start",
        help="Draw each candidate at its starting subchannel only, instead of the subchannels "
        "it covers",
        action="store_true",
    )
    parser.add_argument("--xmin", type=int, help="First slot of the selection panel")
    parser.add_argument("--xmax", type=int, help="End slot (exclusive) of the selection panel")
    parser.add_argument("--sensingXmin", type=int, help="First slot of the sensing panel")
    parser.add_argument("--sensingXmax", type=int, help="End slot (exclusive) of the sensing panel")
    args = parser.parse_args()
    if not args.show:
        matplotlib.use("Agg")

    traces = parse(args.file)
    if args.list:
        for t in traces:
            h = t["header"]
            print(
                "label=%s node=%s slot=%s time=%s"
                % (h.get("label", "-"), h.get("node", "-"), h.get("slot"), h.get("time", "-"))
            )
        return 0

    if args.label is None and (args.node is None or args.slot is None):
        print("Need --label, or both --node and --slot (use --list to see them)")
        return 1
    selected = select(traces, args)
    if not selected:
        print("No matching execution found; exiting without plotting")
        return 1
    if len(selected) > 1:
        print("%d matching executions; plotting the first" % len(selected))
    fig = plot(selected[0], args)

    if args.show:
        pyplot.show()
    else:
        if args.out is not None:
            out = args.out
        elif args.label is not None:
            out = "sl-ver-" + args.label.removeprefix("SL_VER.").replace(".", "-") + ".png"
        else:
            out = "%s-%s-%s.png" % (args.file.rsplit(".", 1)[0], args.slot, args.node)
        fig.savefig(out, bbox_inches="tight")
    return 0


if __name__ == "__main__":
    sys.exit(main())
