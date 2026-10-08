#!/usr/bin/python3
#
# SPDX-FileCopyrightText: NIST contributions are not subject to US copyright
#
# SPDX-License-Identifier: NIST-Software

"""Plot one grant created by the NR sidelink scheduler (TS 38.321 Sec. 5.22.1).

The input is a trace written by NrSlTraceHelper::WriteSchedulingTrace(), either through
NrSlTraceHelper::TraceSchedulingAlgorithm() or directly by a test.  Each created grant is
a '#Trace,key=value,...' header line followed by records (see WriteSchedulingTrace()).

Each subchannel is colored by the candidates covering it (offered to this grant, or
filtered out because of an own grant, or, with --by-start, each candidate is drawn at
its starting subchannel only), with existing grants and then the new grant drawn on
top.  Slots of the selection window without any candidate from sensing are shaded.

An execution is selected either by --label or by --node and --slot.  One scheduling call
can create several grants in the same slot; --index selects among them.
"""

import argparse
import sys

import matplotlib
from matplotlib import pyplot
from matplotlib.patches import Patch, Rectangle
from matplotlib.ticker import MaxNLocator

CATEGORIES = {
    "offered": ("#1f4e9c", "candidate (available to this grant)"),
    "filtered": ("#9ecae1", "candidate (excluded by own grants)"),
    "published": ("#8c8c8c", "existing grant (published)"),
    "unpublished": ("#404040", "existing grant (unpublished)"),
    "initial": ("#d62728", "new grant (initial)"),
    "retx": ("#ff9f1c", "new grant (retransmission)"),
}
NO_CANDIDATE_COLOR = "#e6e6e6"
SEPARATOR_COLOR = "#bdbdbd"
# Slot separators are thinned when the panel shows more than this many slots
MAX_FULL_WIDTH_SLOT_SEPARATORS = 120
RECORD_TYPES = ("cand", "pub", "unpub", "new")


def parse(file_name):
    """Return the list of traced grants in the file."""
    traces = []
    with open(file_name) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            fields = line.split(",")
            if fields[0] == "#Trace":
                header = dict(field.split("=", 1) for field in fields[1:])
                traces.append({"header": header, **{record: [] for record in RECORD_TYPES}})
            elif traces and fields[0] in RECORD_TYPES:
                traces[-1][fields[0]].append(fields[1:])
    return traces


def select(traces, args):
    if args.label is not None:
        return [t for t in traces if t["header"].get("label") == args.label]
    return [
        t
        for t in traces
        if t["header"].get("node") == args.node and t["header"].get("slot") == args.slot
    ]


def draw_resource(ax, slot, start, length, cat, zorder):
    ax.add_patch(Rectangle((slot, start), 1, length, color=CATEGORIES[cat][0], zorder=zorder))


def plot(trace, args):
    h = trace["header"]
    n = int(h["slot"])
    t1, t2 = int(h["t1"]), int(h["t2"])
    subch = int(h["subch"])

    fig, ax = pyplot.subplots(figsize=(8, 3.5), constrained_layout=True)
    if "label" in h:
        fig.suptitle(h["label"])
    else:
        fig.suptitle(
            "Node %s at time %s s (normalized slot %d)" % (h.get("node"), h.get("time"), n)
        )

    # A cell covered by several candidates is offered if any of them is
    cells = {}
    for cand in trace["cand"]:
        slot, start, length, offered = int(cand[0]), int(cand[1]), int(cand[2]), cand[3] == "1"
        covered = [start] if args.by_start else range(start, start + length)
        for sc in covered:
            cells[(slot, sc)] = cells.get((slot, sc), False) or offered
    for (slot, sc), offered in cells.items():
        draw_resource(ax, slot, sc, 1, "offered" if offered else "filtered", 1)
    candidate_slots = {int(cand[0]) for cand in trace["cand"]}
    for slot in range(n + t1, n + t2 + 1):
        if slot not in candidate_slots:
            ax.add_patch(Rectangle((slot, 0), 1, subch, color=NO_CANDIDATE_COLOR, zorder=1))

    for pub in trace["pub"]:
        draw_resource(ax, int(pub[0]), int(pub[1]), int(pub[2]), "published", 2)
    for unpub in trace["unpub"]:
        draw_resource(ax, int(unpub[1]), int(unpub[2]), int(unpub[3]), "unpublished", 2)
    for new in trace["new"]:
        cat = "initial" if new[3] == "1" else "retx"
        draw_resource(ax, int(new[0]), int(new[1]), int(new[2]), cat, 3)

    for edge in (n + t1, n + t2 + 1):
        ax.axvline(edge, color="gray", linestyle="dashed", linewidth=0.8)
    xmin = n if args.xmin is None else args.xmin
    xmax = n + t2 + 1 if args.xmax is None else args.xmax
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(0, subch)
    ax.set_yticks([s + 0.5 for s in range(subch)], labels=[str(s) for s in range(subch)])
    # Separators are drawn above the resources so that they show on every color
    for s in range(1, subch):
        ax.axhline(s, color=SEPARATOR_COLOR, linewidth=0.5, zorder=3.5)
    width = 0.5 * min(1.0, MAX_FULL_WIDTH_SLOT_SEPARATORS / max(xmax - xmin, 1))
    for slot in range(xmin + 1, xmax):
        ax.axvline(slot, color=SEPARATOR_COLOR, linewidth=width, zorder=3.5)
    ax.set_ylabel("subchannel")
    ax.xaxis.set_major_locator(MaxNLocator(integer=True))
    ax.set_xlabel("Normalized slot number")
    ax.set_title(
        "Selection window [n+T1, n+T2]"
        + (" (candidates at their starting subchannel)" if args.by_start else ""),
        fontsize=10,
    )
    handles = [Patch(color=c, label=label) for c, label in CATEGORIES.values()]
    handles.append(Patch(color=NO_CANDIDATE_COLOR, label="no candidates"))
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.25), ncol=3, fontsize=8)

    subtitle = (
        "L_subCH (contiguous resources needed) = %s, prio_TX=%s, C_resel=%s, P_rsvp_TX=%s ms, "
        "nSelected=%s, HARQ feedback=%s, %s"
    ) % (
        h.get("lSubch"),
        h.get("prio"),
        h.get("cResel"),
        h.get("pRsvpTx"),
        h.get("nSelected"),
        h.get("harqEnabled"),
        "dynamic" if h.get("dynamic") == "1" else "SPS",
    )
    fig.text(0.5, -0.08, subtitle, ha="center", fontsize=8)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n", maxsplit=1)[0])
    parser.add_argument("--file", help="Trace file name", default="sl-example-scheduling-0.dat")
    parser.add_argument("--list", help="List the traced grants, and exit", action="store_true")
    parser.add_argument("--label", help="Label of the grant to plot")
    parser.add_argument("--node", help="Node of the grant to plot (with --slot)")
    parser.add_argument("--slot", help="Normalized slot of the grant to plot (with --node)")
    parser.add_argument(
        "--index",
        type=int,
        default=0,
        help="Which of the grants matching the selection to plot (0-based)",
    )
    parser.add_argument("--out", help="Output file name (default derived from the selection)")
    parser.add_argument("--show", help="Show plot instead of saving it", action="store_true")
    parser.add_argument(
        "--by-start",
        help="Draw each candidate at its starting subchannel only, instead of the subchannels "
        "it covers",
        action="store_true",
    )
    parser.add_argument("--xmin", type=int, help="First slot shown")
    parser.add_argument("--xmax", type=int, help="End slot (exclusive) shown, to see SPS periods")
    args = parser.parse_args()
    if not args.show:
        matplotlib.use("Agg")

    traces = parse(args.file)
    if args.list:
        for t in traces:
            h = t["header"]
            print(
                "label=%s node=%s slot=%s time=%s dst=%s dynamic=%s"
                % (
                    h.get("label", "-"),
                    h.get("node", "-"),
                    h.get("slot"),
                    h.get("time", "-"),
                    h.get("dst"),
                    h.get("dynamic"),
                )
            )
        return 0

    if args.label is None and (args.node is None or args.slot is None):
        print("Need --label, or both --node and --slot (use --list to see them)")
        return 1
    selected = select(traces, args)
    if not selected:
        print("No matching grant found; exiting without plotting")
        return 1
    if not 0 <= args.index < len(selected):
        print("--index must be below the %d matching grants" % len(selected))
        return 1
    if len(selected) > 1:
        print("%d matching grants; plotting index %d" % (len(selected), args.index))
    fig = plot(selected[args.index], args)

    if args.show:
        pyplot.show()
    else:
        if args.out is not None:
            out = args.out
        elif args.label is not None:
            out = "sl-ver-" + args.label.removeprefix("SL_VER.").replace(".", "-") + ".png"
        else:
            suffix = "-%d" % args.index if args.index else ""
            out = "%s-%s-%s%s.png" % (args.file.rsplit(".", 1)[0], args.slot, args.node, suffix)
        fig.savefig(out, bbox_inches="tight")
    return 0


if __name__ == "__main__":
    sys.exit(main())
