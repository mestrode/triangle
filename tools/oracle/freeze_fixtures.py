#!/usr/bin/env python3
"""Freeze the sealed differential-harness corpus as parity fixtures.

Wayfinder ticket #93 (map #92). Materializes tests/fixtures/oracle-r0 from
the pinned C oracle and the harness corpus: per case the generated inputs
(input.node, input.poly and the sealed rbase-* base meshes) and per option
family the oracle outputs plus its captured stdout, produced through the
exact differential-harness run contract (fresh run dir, './candidate'
symlink, manifest argv, stdout and stderr captured), so the fixture-parity
gate (ticket #95) compares candidates against bytes from the same code
paths that produce the live gate's oracle side.

Per-case cap (map ruling, charting 2026-11-30): a case whose committed
total exceeds the gzip limit (default 5 MiB) is stored entirely gzipped
(mtime=0, so the freeze stays reproducible); nothing is ever skipped. The
case-level 'gzipped' flag in MANIFEST.json decides the on-disk file name
(logical name plus .gz); the gate resolves names through the manifest.

This script is the explicit refresh act for the frozen fixtures: re-running
it regenerates the fixture set byte-identically from the pinned oracle. Any
intentional change to meshing behavior refreshes fixtures through its own
ticket and PR. Input and rbase hashes recorded in MANIFEST.json (from the
corpus manifest) are re-verified against the bytes actually frozen; a
mismatch aborts the freeze.

Usage:
  python3 tools/oracle/freeze_fixtures.py               default target
  python3 tools/oracle/freeze_fixtures.py --out DIR    custom target
Options: --oracle PATH (default tools/oracle/work/oracle/triangle-oracle),
  --corpus PATH (default tools/oracle/work/corpus),
  --gzip-limit BYTES (default 5 MiB, applied per case).
"""

import argparse
import gzip
import json
import os
import shutil
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)

import diff_harness as dh  # noqa: E402 (single source of the run contract)

DEFAULT_OUT = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "..", "tests", "fixtures", "oracle-r0"))


def die(msg):
    print("freeze_fixtures.py: %s" % msg, file=sys.stderr)
    sys.exit(1)


def read_file(path):
    with open(path, "rb") as f:
        return f.read()

def file_meta(path, data):
    return {"sha256": dh.sha256_file(path), "bytes": len(data)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=DEFAULT_OUT)
    parser.add_argument("--oracle", default=dh.DEFAULT_ORACLE)
    parser.add_argument("--corpus", default=dh.DEFAULT_CORPUS)
    parser.add_argument("--gzip-limit", type=int, default=5 * 1024 * 1024)
    args = parser.parse_args()

    if not (os.path.isfile(args.oracle) and os.access(args.oracle, os.X_OK)):
        die("oracle missing at %s - run tools/oracle/build-oracle.sh first" % args.oracle)
    if not os.path.isfile(os.path.join(args.corpus, "manifest.json")):
        die("corpus missing at %s - run tools/oracle/generate_corpus.py first" % args.corpus)

    oracle_sha = dh.sha256_file(args.oracle)
    manifest = dh.load_manifest(args.corpus)

    out = args.out
    if os.path.exists(out):
        shutil.rmtree(out)
    os.makedirs(out)

    frozen = {
        "manifest_version": 1,
        "kind": "frozen-parity-fixtures",
        "generated_by": "tools/oracle/freeze_fixtures.py",
        "source": {
            "map": 92,
            "ticket": 93,
            "corpus_manifest_version": manifest["manifest_version"],
            "corpus_generator": manifest["generator"],
            "oracle_recipe": "tools/oracle/build-oracle.sh",
            "oracle_sha256": oracle_sha,
        },
        "invocation_contract": (
            "fresh run dir; the tool is invoked through a symlink named "
            "./candidate with argv from families[tag].argv; ORACLE_HARNESS_CASE "
            "and ORACLE_HARNESS_FAMILY are set; stdout and stderr are captured; "
            "the ./candidate name is load-bearing (the writers embed argv[0] in "
            "the output trailer). A case with gzipped=true stores every file as "
            "logical-name plus .gz. See tests/fixtures/README.md."
        ),
        "cases": {},
        "totals": {"cases": 0, "runs": 0, "files": 0, "bytes": 0, "gzipped_cases": []},
    }

    total_runs = 0
    total_files = 0
    total_bytes = 0
    gzipped_cases = []

    for case in manifest["cases"]:
        case_dir = os.path.join(out, case["id"])
        os.makedirs(case_dir)
        corpus_case = os.path.join(args.corpus, case["id"])

        # Collect the whole case first: the per-case cap decision must see
        # the total before anything is written.
        blobs = {}
        metas = {}
        for name in ("input.node", "input.poly"):
            src_path = os.path.join(corpus_case, name)
            data = read_file(src_path)
            blobs[name] = data
            metas[name] = file_meta(src_path, data)
            # The MANIFEST records the corpus manifest's input hashes; verify
            # them against the bytes actually frozen so the record can never
            # silently disagree with the frozen files.
            recorded = case["input"]["node" if name.endswith(".node") else "poly"]["sha256"]
            if metas[name]["sha256"] != recorded:
                die("corpus manifest hash mismatch for %s/%s - the corpus drifted; "
                    "regenerate it with tools/oracle/generate_corpus.py" % (case["id"], name))
        for base in case.get("rbase", {}).values():
            src_dir = os.path.join(corpus_case, base["dir"])
            for fname in sorted(os.listdir(src_dir)):
                src_path = os.path.join(src_dir, fname)
                rel = base["dir"] + "/" + fname
                data = read_file(src_path)
                blobs[rel] = data
                metas[rel] = file_meta(src_path, data)
                recorded = base["files"][fname]
                if metas[rel]["sha256"] != recorded:
                    die("corpus manifest hash mismatch for %s/%s - the corpus drifted; "
                        "regenerate it with tools/oracle/generate_corpus.py" % (case["id"], rel))

        families = {}
        family_blobs = {}
        for family in case["families"]:
            total_runs += 1
            run_dir = tempfile.mkdtemp(prefix="freeze-")
            try:
                dh.stage_inputs(run_dir, case, family, args.corpus)
                env = {"ORACLE_HARNESS_CASE": case["id"], "ORACLE_HARNESS_FAMILY": family["tag"]}
                proc = dh.run_tool(args.oracle, run_dir, family["argv"], env)
                if proc.returncode != 0:
                    die("oracle exited %d (case %s, family %s)" % (proc.returncode, case["id"], family["tag"]))
                sanity = dh.check_sane(run_dir, family)
                if sanity:
                    die("oracle output sanity: %s (case %s, family %s)" % (sanity, case["id"], family["tag"]))
                files = {}
                for name in dh.expected_paths(family) + ["candidate-stdout.txt"]:
                    src_path = os.path.join(run_dir, name)
                    if name == "candidate-stdout.txt":
                        if not os.path.isfile(src_path):
                            die("oracle produced no captured stdout (case %s, family %s)" % (case["id"], family["tag"]))
                        logical = "oracle-stdout.txt"
                    else:
                        if not os.path.isfile(src_path) or os.path.getsize(src_path) == 0:
                            die("oracle did not produce non-empty %s (case %s, family %s)" % (name, case["id"], family["tag"]))
                        logical = name
                    data = read_file(src_path)
                    rel = family["tag"] + "/" + logical
                    family_blobs[rel] = data
                    files[logical] = {
                        "sha256": dh.sha256_file(src_path),
                        "bytes": len(data),
                    }
                families[family["tag"]] = {"argv": family["argv"], "files": files}
            finally:
                shutil.rmtree(run_dir, ignore_errors=True)

        case_bytes = sum(m["bytes"] for m in metas.values()) + sum(
            m["bytes"] for fam in families.values() for m in fam["files"].values()
        )
        gzip_case = case_bytes > args.gzip_limit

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
            gzipped_cases.append(case["id"])
        total_files += len(blobs) + len(family_blobs)
        total_bytes += case_bytes

        frozen["cases"][case["id"]] = {
            "input": case["input"],
            "rbase": case.get("rbase", {}),
            "gzipped": gzip_case,
            "bytes": case_bytes,
            "families": families,
        }

    frozen["totals"] = {
        "cases": len(frozen["cases"]),
        "runs": total_runs,
        "files": total_files,
        "bytes": total_bytes,
        "gzipped_cases": gzipped_cases,
    }

    manifest_path = os.path.join(out, "MANIFEST.json")
    with open(manifest_path, "w") as f:
        json.dump(frozen, f, indent=2, sort_keys=True)
        f.write("\n")

    print("[freeze] cases: %d  runs: %d  files: %d" % (len(frozen["cases"]), total_runs, total_files))
    print("[freeze] oracle sha256: %s" % oracle_sha)
    print("[freeze] fixture bytes (uncompressed): %d" % total_bytes)
    if gzipped_cases:
        print("[freeze] gzipped cases (per-case total above %d bytes): %s" % (args.gzip_limit, " ".join(gzipped_cases)))
    else:
        print("[freeze] no case above the %d-byte per-case cap" % args.gzip_limit)
    print("[freeze] manifest: %s" % manifest_path)


if __name__ == "__main__":
    main()

