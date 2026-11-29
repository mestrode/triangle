#!/usr/bin/env python3
"""Structural validation: the Rust serial run vs the Rust MT run of the
same binary (issue #90, the structural-validation step of ticket (f);
ADR 0005 section 3's determinism ruling and section 9's gate hand-off).

The parallel path is validated structurally against the SAME candidate
binary's serial run: the T=1 side runs it with the default thread count,
the T=N side with TRIANGLE_THREADS=N. The pinned C oracle is NOT party
to this comparison (it stays the byte-parity gate of the serial path,
run-harness.sh, unchanged).

Method (the ADR 0005 section 3 split, per family):

- parallel-invariant families (the option string carries no quality and
  no area enforcement: plain, p, pen, r) must be EXACTLY equal: every
  expected output file byte-identical between the two variants (counts
  and attributes).
- refinement families (the option string carries q or a: q20, pq20,
  pq20U120, pa, pq20a, rq20, ra, rpq20U120) are valid within the
  provisional band: the .node and .ele counts within +/- BAND percent
  (default 5.0); the per-family count deltas are recorded in the report
  as the ADR 0005 band-calibration data.
- every variant must pass the mesh checks: the same run repeated with
  the CLI's -C (docheck: check_mesh + check_delaunay) appended to the
  option string must exit 0 on both sides (zero failures), unless
  --no-check is given.

Usage:
  structural_validate.py --candidate BIN [--threads N] [--band 5.0]
      [--case GLOB] [--family GLOB] [--no-check] [--report PATH]

The corpus and the run contract are the harness's own (diff_harness.py,
tools/oracle/README.md); this tool reuses its manifest loading, run-dir
staging and invocation plumbing. Report: one JSON file (default
work/structural/report.json) plus the stdout summary. Exit 0 iff every
entry is green under the method's split.

The full ADR 0005 section 9 gate spec (xl corpus, --pin masks, repeats
tiers, per-family efficiency columns, the MT targets) is the CPX42 gate
rung's, not this tool's; this tool implements the structural compare
step only, and the T axis needs exactly the --threads flag bench.py
already carries.
"""

import argparse
import filecmp
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import diff_harness as dh  # noqa: E402  (the harness's own plumbing)


def log(msg):
    print(msg, flush=True)


def family_is_refinement(family):
    """The ADR 0005 section 3 split: a family with quality (q) or area
    (a) enforcement in its option string runs the enforcequality work
    loop - the phase that scales under T - and is validated within the
    band; every other family is parallel-invariant and must be exactly
    equal."""
    opts = family["options"]
    return "q" in opts or "a" in opts


def count_from_header(path):
    """The first integer of a canonical .node/.ele header line is the
    item count (triangle_io.c's first header field)."""
    with open(path, "r") as f:
        first = f.readline()
    return int(first.split()[0])


def check_argv(family):
    """The same run with the docheck switch appended to the option
    string (C's -C; the CLI mirrors it): the mesh and Delaunay checks
    run and the process exits non-zero on any inconsistency."""
    argv = list(family["argv"])
    if argv and argv[0].startswith("-"):
        argv[0] = argv[0] + "C"
    else:
        argv.insert(0, "-C")
    return argv


def read_count(path, what):
    try:
        return count_from_header(path)
    except (OSError, ValueError, IndexError):
        raise RuntimeError("cannot read the %s count from %s" % (what, path))


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="Rust-vs-Rust structural validation (T=1 vs T=N)")
    ap.add_argument("--candidate", required=True,
                    help="the Rust CLI candidate (both sides of the compare)")
    ap.add_argument("--threads", type=int, default=2,
                    help="the MT variant's TRIANGLE_THREADS (default 2)")
    ap.add_argument("--corpus", default=None,
                    help="corpus dir (default: tools/oracle/work/corpus)")
    ap.add_argument("--work", default=None,
                    help="work dir (default: tools/oracle/work/structural)")
    ap.add_argument("--band", type=float, default=5.0,
                    help="the provisional refinement count band in percent "
                         "(default 5.0, ADR 0005 section 3)")
    ap.add_argument("--case", default=None,
                    help="fnmatch glob over case ids (like run-harness.sh)")
    ap.add_argument("--family", default=None,
                    help="fnmatch glob over family tags")
    ap.add_argument("--no-check", action="store_true",
                    help="skip the -C (docheck) runs")
    ap.add_argument("--report", default=None,
                    help="report JSON path (default <work>/report.json)")
    args = ap.parse_args(argv)

    script_dir = os.path.dirname(os.path.abspath(__file__))
    corpus = args.corpus or os.path.join(script_dir, "work", "corpus")
    work = args.work or os.path.join(script_dir, "work", "structural")
    if args.threads < 1:
        log("[structural] --threads must be >= 1")
        return 2
    candidate = os.path.abspath(args.candidate)
    if not os.path.isfile(candidate):
        log("[structural] no candidate binary at %s" % candidate)
        return 2

    manifest = dh.load_manifest(corpus)
    entries = list(dh.run_entries(manifest, args.case, args.family))
    if not entries:
        log("[structural] no corpus entries matched the filters")
        return 2
    log("[structural] candidate: %s" % candidate)
    log("[structural] variants:   T=1 (default) vs T=%d (TRIANGLE_THREADS)" %
        args.threads)
    log("[structural] entries:    %d (case x family)" % len(entries))
    log("[structural] band:       +/-%.1f%% on refinement counts" % args.band)

    side_dirs = {
        "t1": os.path.join(work, "t1"),
        "tN": os.path.join(work, "t%d" % args.threads),
        "c1": os.path.join(work, "check-t1"),
        "cN": os.path.join(work, "check-t%d" % args.threads),
    }
    env_mt = {"TRIANGLE_THREADS": str(args.threads)}

    rows = []
    failures = []
    for case, family in entries:
        label = "%s/%s" % (case["id"], family["tag"])
        refinement = family_is_refinement(family)
        kind = "band" if refinement else "exact"
        row = {
            "case": case["id"],
            "family": family["tag"],
            "kind": kind,
            "green": False,
        }

        # The two output runs: the serial side (no env) and the MT side.
        d1 = dh.prepare_run_dir(side_dirs["t1"], case, family, corpus)
        dN = dh.prepare_run_dir(side_dirs["tN"], case, family, corpus)
        p1 = dh.run_tool(candidate, d1, family["argv"], {})
        pN = dh.run_tool(candidate, dN, family["argv"], env_mt)
        if p1.returncode != 0 or pN.returncode != 0:
            row["reason"] = "run exit: t1=%d tN=%d" % (
                p1.returncode, pN.returncode)
            rows.append(row)
            failures.append((label, row["reason"]))
            continue

        expected = dh.expected_paths(family)
        missing = [n for n in expected
                   if not (os.path.isfile(os.path.join(d1, n))
                           and os.path.isfile(os.path.join(dN, n)))]
        if missing:
            row["reason"] = "missing outputs: %s" % ", ".join(missing)
            rows.append(row)
            failures.append((label, row["reason"]))
            continue

        if refinement:
            node1 = read_count(os.path.join(d1, "input.1.node"), ".node")
            nodeN = read_count(os.path.join(dN, "input.1.node"), ".node")
            ele1 = read_count(os.path.join(d1, "input.1.ele"), ".ele")
            eleN = read_count(os.path.join(dN, "input.1.ele"), ".ele")
            node_delta = (nodeN - node1) / float(node1) * 100.0
            ele_delta = (eleN - ele1) / float(ele1) * 100.0
            within = (abs(node_delta) <= args.band
                      and abs(ele_delta) <= args.band)
            poly_equal = True
            if "poly" in family["expected"]:
                poly_equal = filecmp.cmp(
                    os.path.join(d1, "input.1.poly"),
                    os.path.join(dN, "input.1.poly"), shallow=False)
            row["node"] = {"t1": node1, "tN": nodeN, "delta_pct": node_delta}
            row["ele"] = {"t1": ele1, "tN": eleN, "delta_pct": ele_delta}
            row["poly_byte_equal"] = poly_equal
            if not within:
                row["reason"] = ("count band exceeded: node %+.3f%% "
                                 "(%d vs %d), ele %+.3f%% (%d vs %d)" %
                                 (node_delta, nodeN, node1,
                                  ele_delta, eleN, ele1))
                rows.append(row)
                failures.append((label, row["reason"]))
                continue
        else:
            differing = [n for n in expected
                         if not filecmp.cmp(os.path.join(d1, n),
                                            os.path.join(dN, n),
                                            shallow=False)]
            if differing:
                row["reason"] = ("parallel-invariant outputs differ: %s" %
                                 ", ".join(differing))
                rows.append(row)
                failures.append((label, row["reason"]))
                continue

        # The mesh checks: both sides must exit 0 with -C appended.
        if not args.no_check:
            c1 = dh.prepare_run_dir(side_dirs["c1"], case, family, corpus)
            cN = dh.prepare_run_dir(side_dirs["cN"], case, family, corpus)
            q1 = dh.run_tool(candidate, c1, check_argv(family), {})
            qN = dh.run_tool(candidate, cN, check_argv(family), env_mt)
            if q1.returncode != 0 or qN.returncode != 0:
                row["reason"] = "docheck exit: t1=%d tN=%d" % (
                    q1.returncode, qN.returncode)
                rows.append(row)
                failures.append((label, row["reason"]))
                continue
            row["checked"] = True

        row["green"] = True
        rows.append(row)

    # The per-family calibration table (the ADR 0005 band-calibration
    # data of the report).
    tags = []
    for case, family in entries:
        if family["tag"] not in tags:
            tags.append(family["tag"])
    log("")
    log("=== per-family summary (t1 vs t%d) ===" % args.threads)
    calibration = []
    for tag in tags:
        fam_rows = [r for r in rows if r["family"] == tag]
        green = sum(1 for r in fam_rows if r["green"])
        kind = fam_rows[0]["kind"]
        if kind == "band":
            nd = [abs(r["node"]["delta_pct"]) for r in fam_rows if "node" in r]
            ed = [abs(r["ele"]["delta_pct"]) for r in fam_rows if "ele" in r]
            cal = {
                "family": tag, "kind": kind, "entries": len(fam_rows),
                "green": green,
                "max_abs_node_delta_pct": max(nd) if nd else None,
                "max_abs_ele_delta_pct": max(ed) if ed else None,
            }
            log("  %-12s band    %2d/%2d green   max |node delta| %+.3f%%   "
                "max |ele delta| %+.3f%%" %
                (tag, green, len(fam_rows),
                 cal["max_abs_node_delta_pct"] or 0.0,
                 cal["max_abs_ele_delta_pct"] or 0.0))
        else:
            cal = {
                "family": tag, "kind": kind, "entries": len(fam_rows),
                "green": green,
            }
            log("  %-12s exact   %2d/%2d green   (byte-identical outputs)" %
                (tag, green, len(fam_rows)))
        calibration.append(cal)

    total = len(rows)
    green = sum(1 for r in rows if r["green"])
    exact_n = sum(1 for r in rows if r["kind"] == "exact")
    band_n = sum(1 for r in rows if r["kind"] == "band")
    checked = sum(1 for r in rows if r.get("checked"))
    verdict = "PASSED" if green == total and not failures else "FAILED"
    log("")
    log("=== structural validation %s: %d/%d entries green "
        "(%d exact, %d within band, %d dochecked) ===" %
        (verdict, green, total, exact_n, band_n, checked))
    for label, reason in failures:
        log("  FAIL %s: %s" % (label, reason))

    report_path = args.report or os.path.join(work, "report.json")
    os.makedirs(os.path.dirname(report_path), exist_ok=True)
    with open(report_path, "w") as f:
        json.dump({
            "candidate": candidate,
            "threads": args.threads,
            "band_pct": args.band,
            "entries": rows,
            "calibration": calibration,
            "green": green,
            "total": total,
            "verdict": verdict,
        }, f, indent=2)
    log("[structural] report: %s" % report_path)
    return 0 if verdict == "PASSED" else 1


if __name__ == "__main__":
    sys.exit(main())
