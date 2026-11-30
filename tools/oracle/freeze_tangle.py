#!/usr/bin/env python3
"""Freeze tangle base-format polys as parity fixtures.

Wayfinder ticket #94 (map #92). Selects the base-format .poly files of
dcm3c/tangle (MIT) that the pinned C oracle meshes, and freezes their
oracle outputs under tests/fixtures/tangle-r0, following the layout and
invocation contract of the oracle-r0 set (ticket #93,
tools/oracle/freeze_fixtures.py): per case the committed inputs
(input.poly verbatim from tangle, input.node a deterministic projection
of the .poly vertex section) and per frozen option family the oracle
outputs plus captured stdout, produced through the exact
differential-harness run contract (fresh run dir, './candidate'
symlink, argv from the manifest, ORACLE_HARNESS_CASE/FAMILY set, stdout
and stderr captured). The fixture-parity gate (ticket #95) treats the
result exactly like oracle-r0.

Selection (the committed SELECTION.json is the authoritative table):
- parse level: only Triangle-compatible base-format inputs (vertices,
  segments, holes, regions sections, exact declared column counts);
  files with tangle extensions (LFS columns, arc or PBC sections) or
  malformed PSLGs (segment endpoints outside the vertex list) are
  excluded with a reason.
- run level: the corpus option families over the 15x8-era option set
  (plain, q20, p, pq20, pq20U120, pa, pq20a, pen). A family is frozen
  iff the oracle exits 0 with sane non-empty outputs within the wall
  cap and under the address-space limit; the sweep records the exit
  status of every family it runs. Failed families are excluded with
  the oracle exit status as the reason.
- The sweep is machine-policy-bound (wall cap, address-space limit);
  re-derivation on other hardware may disagree on borderline cases.
  The committed SELECTION.json is authoritative until an explicit
  refresh ticket, per the fixtures refresh policy in
  tests/fixtures/README.md.

Per-case cap (map ruling, charting 2026-11-30): a case whose committed
total exceeds the gzip limit (default 5 MiB) is stored entirely
gzipped (mtime=0, reproducible); nothing is ever skipped.

Usage:
  python3 tools/oracle/freeze_tangle.py --tangle DIR            freeze from SELECTION.json
  python3 tools/oracle/freeze_tangle.py --tangle DIR --reselect [--only a.poly,b.poly]
  python3 tools/oracle/freeze_tangle.py --tangle DIR --selection-from sweep.jsonl
Options: --out (default tests/fixtures/tangle-r0), --oracle, --gzip-limit,
  --wall-cap (60 s), --vm-limit-kb (3500000), --area-target-elements (200),
  --sweep (sweep jsonl, default tools/oracle/work/tangle-sweep.jsonl).
"""

import argparse
import hashlib
import gzip
import json
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)

import diff_harness as dh  # noqa: E402 (single source of the run contract)

DEFAULT_OUT = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "..", "tests", "fixtures", "tangle-r0"))
DEFAULT_SWEEP = os.path.join(SCRIPT_DIR, "work", "tangle-sweep.jsonl")

# The corpus option families (generate_corpus.py FAMILIES minus the -r
# refine families, which need sealed base meshes out of scope here).
FAMILIES = [
    ("plain", "", "node", ["node", "ele"]),
    ("q20", "-q20", "node", ["node", "ele"]),
    ("p", "-p", "poly", ["node", "ele", "poly"]),
    ("pq20", "-pq20", "poly", ["node", "ele", "poly"]),
    ("pq20U120", "-pq20U120", "poly", ["node", "ele", "poly"]),
    ("pa", "-pa{area}", "poly", ["node", "ele", "poly"]),
    ("pq20a", "-pq20a{area}", "poly", ["node", "ele", "poly"]),
    ("pen", "-pen", "poly", ["node", "ele", "poly", "edge", "neigh"]),
]
FAMILY_TAGS = [f[0] for f in FAMILIES]

def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()

def die(msg):
    print("freeze_tangle.py: %s" % msg, file=sys.stderr)
    sys.exit(1)

def toks(line):
    return line.split("#")[0].split()

def is_int(s):
    try:
        int(s)
        return True
    except ValueError:
        return False

def parse_poly(path):
    """Strict base-format parse; raises ValueError with the exclusion reason."""
    with open(path) as f:
        lines = [toks(l) for l in f if toks(l)]
    i = 0
    def take():
        nonlocal i
        t = lines[i]
        i += 1
        return t
    vh = take()
    if len(vh) != 4:
        raise ValueError("vertex header has %d tokens" % len(vh))
    n, dim, nattr, nmark = int(vh[0]), int(vh[1]), int(vh[2]), int(vh[3])
    if dim != 2:
        raise ValueError("dimension %d" % dim)
    vcols = 3 + nattr + (1 if nmark else 0)
    verts = []
    idxset = set()
    for _ in range(n):
        t = take()
        if len(t) != vcols:
            raise ValueError("vertex line has %d columns, expected %d (LFS/extra column?)" % (len(t), vcols))
        verts.append(t)
        idxset.add(int(t[0]))
    sh = take()
    nseg = int(sh[0])
    segmark = int(sh[1]) if len(sh) == 2 else 0
    if len(sh) > 2:
        raise ValueError("segment header has %d tokens" % len(sh))
    scols = 3 + (1 if segmark else 0)
    for _ in range(nseg):
        t = take()
        if len(t) != scols:
            raise ValueError("segment line has %d columns, expected %d (LFS/extra column?)" % (len(t), scols))
        for endpoint in (int(t[1]), int(t[2])):
            if endpoint not in idxset:
                raise ValueError("segment endpoint %d not a declared vertex (malformed PSLG)" % endpoint)
    hh = take()
    if len(hh) != 1:
        raise ValueError("hole header has %d tokens" % len(hh))
    nh = int(hh[0])
    for _ in range(nh):
        t = take()
        if len(t) != 3:
            raise ValueError("hole line has %d tokens" % len(t))
    if i < len(lines):
        rh = take()
        if len(rh) != 1:
            raise ValueError("trailing section header with %d tokens (arc declaration?)" % len(rh))
        nr = int(rh[0])
        pbc_like = 0
        for _ in range(nr):
            t = take()
            if len(t) == 4 and is_int(t[1]) and is_int(t[2]) and t[3] in ("0", "1"):
                pbc_like += 1
            elif len(t) not in (4, 5):
                raise ValueError("region-ish line has %d tokens" % len(t))
        if pbc_like:
            raise ValueError("4th section looks like a PBC declaration (%d of %d lines)" % (pbc_like, nr))
    if i < len(lines):
        raise ValueError("trailing content after 4th section (arc or PBC): %r" % " ".join(lines[i])[:60])
    return n, nattr, nmark, verts

def bbox_area(verts):
    xs = [float(v[1]) for v in verts]
    ys = [float(v[2]) for v in verts]
    return (max(xs) - min(xs)) * (max(ys) - min(ys))

def write_node_projection(path, n, nattr, nmark, verts):
    with open(path, "w") as f:
        f.write("%d 2 %d %d\n" % (n, nattr, nmark))
        for v in verts:
            f.write(" ".join(v) + "\n")

def run_capped(oracle, rdir, argv, env, wall_cap_s, vm_limit_kb):
    """Run the oracle under the wall cap and the address-space limit."""
    cmd = "ulimit -v %d; exec ./candidate %s" % (vm_limit_kb, " ".join(shlex.quote(a) for a in argv))
    t0 = time.monotonic()
    try:
        proc = subprocess.run(["sh", "-c", cmd], cwd=rdir, env=env,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              timeout=wall_cap_s)
        return proc.returncode, round(time.monotonic() - t0, 2)
    except subprocess.TimeoutExpired:
        return "timeout", round(time.monotonic() - t0, 2)

def sweep(args, only=None):
    """Run the full 8-family sweep with resume; appends to the sweep jsonl."""
    recorded = {}
    if os.path.exists(args.sweep):
        for line in open(args.sweep):
            try:
                j = json.loads(line)
            except ValueError:
                continue
            if "file" in j and len(j.get("exits", {})) == len(FAMILY_TAGS):
                recorded[j["file"]] = j
    names = only or sorted(f for f in os.listdir(args.tangle) if f.endswith(".poly"))
    for name in names:
        if name in recorded:
            print("[sweep] skip %s" % name, flush=True)
            continue
        path = os.path.join(args.tangle, name)
        entry = {"file": name, "reason": "", "exits": {}, "times": {}}
        try:
            n, nattr, nmark, verts = parse_poly(path)
            entry["verts"] = n
            entry["area"] = bbox_area(verts) / args.area_target_elements
            tmp = tempfile.mkdtemp(prefix="tangle-sweep-")
            try:
                shutil.copy(path, os.path.join(tmp, "input.poly"))
                write_node_projection(os.path.join(tmp, "input.node"), n, nattr, nmark, verts)
                for tag, opts, kind_input, _expected in FAMILIES:
                    rdir = os.path.join(tmp, tag)
                    os.makedirs(rdir)
                    shutil.copy(os.path.join(tmp, "input.poly"), os.path.join(rdir, "input.poly"))
                    shutil.copy(os.path.join(tmp, "input.node"), os.path.join(rdir, "input.node"))
                    os.symlink(os.path.abspath(args.oracle), os.path.join(rdir, "candidate"))
                    opts2 = opts.replace("{area}", "%.17g" % entry["area"])
                    argv = [opts2] if opts2 else []
                    argv.append("input." + kind_input)
                    env = dict(os.environ)
                    env["ORACLE_HARNESS_CASE"] = name
                    env["ORACLE_HARNESS_FAMILY"] = tag
                    code, secs = run_capped(args.oracle, rdir, argv, env, args.wall_cap, args.vm_limit_kb)
                    entry["exits"][tag] = code
                    entry["times"][tag] = secs
                    print("[sweep] %s %s -> %s (%.1fs)" % (name, tag, code, secs), flush=True)
            finally:
                shutil.rmtree(tmp, ignore_errors=True)
        except ValueError as e:
            entry["reason"] = str(e)
            print("[sweep] %s EXCL %s" % (name, entry["reason"]), flush=True)
        with open(args.sweep, "a") as f:
            f.write(json.dumps(entry, sort_keys=True) + "\n")

def build_selection(args):
    """Build SELECTION.json from the sweep jsonl."""
    files = {}
    included = 0
    runs = 0
    for line in open(args.sweep):
        try:
            j = json.loads(line)
        except ValueError:
            continue
        name = j.get("file")
        if not name or name in files:
            continue
        if j.get("reason") and not j.get("exits"):
            files[name] = {"excluded": True, "reason": j["reason"]}
            continue
        fams = {}
        for tag in FAMILY_TAGS:
            code = j["exits"].get(tag)
            if code is None:
                fams[tag] = {"frozen": False, "exit": "not_attempted",
                             "reason": "not attempted (sweep incomplete)"}
                continue
            if code == 0:
                fams[tag] = {"frozen": True, "exit": 0, "wall_s": j["times"].get(tag)}
                runs += 1
            elif code == "timeout":
                fams[tag] = {"frozen": False, "exit": "timeout",
                             "reason": "oracle exceeds the %ds wall cap" % args.wall_cap}
            else:
                fams[tag] = {"frozen": False, "exit": code,
                             "reason": "oracle exited %s" % code}
        frozen = any(f["frozen"] for f in fams.values())
        files[name] = {
            "excluded": not frozen,
            "reason": "" if frozen else "no option family meshes under the caps",
            "verts": j.get("verts"),
            "area": j.get("area"),
            "families": fams,
        }
        if frozen:
            included += 1
    selection = {
        "selection_version": 1,
        "kind": "tangle-fixture-selection",
        "derived_by": "tools/oracle/freeze_tangle.py --reselect",
        "policy": {
            "wall_cap_s": args.wall_cap,
            "vm_limit_kb": args.vm_limit_kb,
            "area_target_elements": args.area_target_elements,
            "note": ("machine-policy-bound sweep: re-derivation on other "
                     "hardware may disagree on borderline cases; this table "
                     "is authoritative until an explicit refresh ticket"),
        },
        "files": files,
    }
    with open(os.path.join(args.out, "SELECTION.json"), "w") as f:
        json.dump(selection, f, indent=2, sort_keys=True)
        f.write("\n")
    print("[selection] included files: %d, frozen runs: %d" % (included, runs))
    for name, info in sorted(files.items()):
        if info["excluded"]:
            print("[selection] EXCL %-24s %s" % (name, info["reason"]))
        else:
            frozen = [t for t, v in info["families"].items() if v["frozen"]]
            print("[selection] INCL %-24s families=%s" % (name, ",".join(frozen)))

def load_selection(args):
    path = os.path.join(args.out, "SELECTION.json")
    if not os.path.isfile(path):
        die("missing %s - run with --reselect first" % path)
    with open(path) as f:
        return json.load(f)

def freeze(args, selection, oracle_sha):
    families_meta = {f[0]: f for f in FAMILIES}
    out = args.out
    os.makedirs(out, exist_ok=True)
    manifest = {
        "manifest_version": 1,
        "kind": "frozen-parity-fixtures",
        "generated_by": "tools/oracle/freeze_tangle.py",
        "source": {
            "map": 92,
            "ticket": 94,
            "tangle_repo": "https://github.com/dcm3c/tangle",
            "tangle_commit": "efdcd8ff6edfa228e70070fc4f8f1869b2df6645",
            "tangle_license": "MIT",
            "oracle_recipe": "tools/oracle/build-oracle.sh",
            "oracle_sha256": oracle_sha,
            "selection": "SELECTION.json",
        },
        "invocation_contract": (
            "fresh run dir; the tool is invoked through a symlink named "
            "./candidate with argv from families[tag].argv; ORACLE_HARNESS_CASE "
            "and ORACLE_HARNESS_FAMILY are set; stdout and stderr are captured; "
            "the ./candidate name is load-bearing (the writers embed argv[0] in "
            "the output trailer). A case with gzipped=true stores every file as "
            "logical-name plus .gz. Identical to the oracle-r0 contract in "
            "tests/fixtures/README.md."
        ),
        "input_provenance": {
            "input.poly": "verbatim copy of the tangle .poly file",
            "input.node": "deterministic projection of the .poly vertex section "
                          "(header from the .poly header, vertex lines joined "
                          "with single spaces, same indices and columns)",
        },
        "cases": {},
        "totals": {"cases": 0, "runs": 0, "files": 0, "bytes": 0, "gzipped_cases": []},
    }
    total_runs = 0
    total_files = 0
    total_bytes = 0
    gzipped_cases = []
    for name, info in sorted(selection["files"].items()):
        if info.get("excluded"):
            continue
        frozen_tags = [t for t, v in info["families"].items() if v.get("frozen")]
        if not frozen_tags:
            continue
        case_id = name[:-len(".poly")]
        src = os.path.join(args.tangle, name)
        n, nattr, nmark, verts = parse_poly(src)
        area = bbox_area(verts) / args.area_target_elements
        blobs = {}
        metas = {}
        for fname, input_key in (("input.poly", "poly"), ("input.node", "node")):
            tmpf = tempfile.mktemp()
            if fname == "input.poly":
                shutil.copy(src, tmpf)
            else:
                write_node_projection(tmpf, n, nattr, nmark, verts)
            with open(tmpf, "rb") as f:
                data = f.read()
            os.unlink(tmpf)
            blobs[fname] = data
            metas[input_key] = {"file": fname, "sha256": sha256_bytes(data), "bytes": len(data)}
        families = {}
        family_blobs = {}
        for tag in frozen_tags:
            _tag, opts, kind_input, expected = families_meta[tag]
            total_runs += 1
            run_dir = tempfile.mkdtemp(prefix="freeze-tangle-")
            try:
                shutil.copy(os.path.join(args.tangle, name), os.path.join(run_dir, "input.poly"))
                write_node_projection(os.path.join(run_dir, "input.node"), n, nattr, nmark, verts)
                opts2 = opts.replace("{area}", "%.17g" % area)
                argv = [opts2] if opts2 else []
                argv.append("input." + kind_input)
                family = {"tag": tag, "argv": argv, "expected": expected}
                env = {"ORACLE_HARNESS_CASE": case_id, "ORACLE_HARNESS_FAMILY": tag}
                proc = dh.run_tool(args.oracle, run_dir, argv, env)
                if proc.returncode != 0:
                    die("oracle exited %d (case %s, family %s) - the selection table is stale" % (proc.returncode, case_id, tag))
                sanity = dh.check_sane(run_dir, family)
                if sanity:
                    die("oracle output sanity: %s (case %s, family %s)" % (sanity, case_id, tag))
                files = {}
                for logical in list(expected) + ["oracle-stdout.txt"]:
                    src_path = os.path.join(run_dir, "candidate-stdout.txt" if logical == "oracle-stdout.txt" else "input.1." + logical)
                    if not os.path.isfile(src_path) or os.path.getsize(src_path) == 0:
                        die("oracle produced no non-empty %s (case %s, family %s)" % (logical, case_id, tag))
                    with open(src_path, "rb") as f:
                        data = f.read()
                    stored = logical if logical == "oracle-stdout.txt" else "input.1." + logical
                    rel = tag + "/" + stored
                    family_blobs[rel] = data
                    files[stored] = {"sha256": sha256_bytes(data), "bytes": len(data)}
                families[tag] = {"argv": argv, "expected": expected,
                                  "files": files}
            finally:
                shutil.rmtree(run_dir, ignore_errors=True)
        case_bytes = sum(m["bytes"] for m in metas.values()) + sum(
            m["bytes"] for fam in families.values() for m in fam["files"].values())
        gzip_case = case_bytes > args.gzip_limit
        case_dir = os.path.join(out, case_id)
        os.makedirs(case_dir)
        def store(rel, data):
            dest = os.path.join(case_dir, rel)
            os.makedirs(os.path.dirname(dest), exist_ok=True)
            if gzip_case:
                with open(dest + ".gz", "wb") as f:
                    f.write(gzip.compress(data, 9, mtime=0))
            else:
                with open(dest, "wb") as f:
                    f.write(data)
        for rel, data in blobs.items():
            store(rel, data)
        for rel, data in family_blobs.items():
            store(rel, data)
        if gzip_case:
            gzipped_cases.append(case_id)
        total_files += len(blobs) + len(family_blobs)
        total_bytes += case_bytes
        manifest["cases"][case_id] = {
            "source_file": name,
            "verts": n,
            "area": "%.17g" % area,
            "gzipped": gzip_case,
            "bytes": case_bytes,
            "input": metas,
            "families": families,
        }
    manifest["totals"] = {"cases": len(manifest["cases"]), "runs": total_runs,
                         "files": total_files, "bytes": total_bytes,
                         "gzipped_cases": gzipped_cases}
    with open(os.path.join(out, "MANIFEST.json"), "w") as f:
        json.dump(manifest, f, indent=2, sort_keys=True)
        f.write("\n")
    print("[freeze] cases: %d  runs: %d  files: %d  bytes: %d" % (
        len(manifest["cases"]), total_runs, total_files, total_bytes))
    print("[freeze] oracle sha256: %s" % oracle_sha)
    if gzipped_cases:
        print("[freeze] gzipped cases: %s" % " ".join(gzipped_cases))

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--tangle", required=True, help="tangle checkout directory")
    parser.add_argument("--out", default=DEFAULT_OUT)
    parser.add_argument("--oracle", default=dh.DEFAULT_ORACLE)
    parser.add_argument("--gzip-limit", type=int, default=5 * 1024 * 1024)
    parser.add_argument("--wall-cap", type=int, default=60)
    parser.add_argument("--vm-limit-kb", type=int, default=3500000)
    parser.add_argument("--area-target-elements", type=int, default=200)
    parser.add_argument("--sweep", default=DEFAULT_SWEEP)
    parser.add_argument("--reselect", action="store_true")
    parser.add_argument("--selection-from", default=None,
                        help="build SELECTION.json from a sweep jsonl and exit")
    parser.add_argument("--only", default=None,
                        help="comma-separated file list for the sweep")
    args = parser.parse_args()

    if not (os.path.isfile(args.oracle) and os.access(args.oracle, os.X_OK)):
        die("oracle missing at %s - run tools/oracle/build-oracle.sh first" % args.oracle)
    if not os.path.isdir(args.tangle):
        die("tangle checkout missing at %s" % args.tangle)
    oracle_sha = dh.sha256_file(args.oracle)

    if args.selection_from:
        args.sweep = args.selection_from
        os.makedirs(args.out, exist_ok=True)
        build_selection(args)
        return
    if args.reselect:
        only = [t.strip() for t in args.only.split(",")] if args.only else None
        sweep(args, only)
        os.makedirs(args.out, exist_ok=True)
        build_selection(args)
        return
    selection = load_selection(args)
    for fname in os.listdir(args.out):
        full = os.path.join(args.out, fname)
        if fname != "SELECTION.json":
            if os.path.isdir(full):
                shutil.rmtree(full)
            else:
                os.unlink(full)
    freeze(args, selection, oracle_sha)

if __name__ == "__main__":
    main()
