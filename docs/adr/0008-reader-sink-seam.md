# ADR 0008: Reader sink seam - the public read_*_from forms over the intake seam

Date: 2026-11-29
Status: accepted (issue #86; the rung's gate results are the PR body)
Related: ADR 0004 (crate API architecture, the day-one surface this
extends), ADR 0006 (the triangle-io extraction below the intake
seam), the intake seam rung (issue #78, PR #79), the deviation
register (D31, the TRI_FILE_OPEN equivalence class; D35 stays free)

## Context

The library interface is sink-based on the write side since day one:
the six Mesh::write_* functions take `w: &mut dyn std::io::Write` and
never open files. The read side was asymmetric: the four public
readers of api.rs (read_nodes, read_poly, read_elements, read_area)
took filename strings, opened the files themselves, and delegated to
the intake seam (io/intake.rs, issue #78) - pub(crate) functions that
already take `impl io::Read`, so the seam already owned the entire
parse-and-convert distance and only the filename opening sat above
it. The asymmetry was flagged in the library-interface review as a
watch item: callers could feed in-memory bytes (Cursor, sockets,
pipes) to every writer but to no reader.

## Decision

1. The surface extension: four new public functions in api.rs, one
   per existing reader, the read-side twins of the write sinks:

   - `pub fn read_nodes_from(r: &mut dyn std::io::Read, io: &mut MeshInput, firstnode: &mut i32) -> Result<(), Error>`
   - `pub fn read_poly_from(r: &mut dyn std::io::Read, io: &mut MeshInput, firstnode: &mut i32) -> Result<(), Error>`
   - `pub fn read_elements_from(r: &mut dyn std::io::Read, io: &mut MeshInput) -> Result<(), Error>`
   - `pub fn read_area_from(r: &mut dyn std::io::Read, io: &mut MeshInput) -> Result<(), Error>`

   Each is a one-line delegation to the existing pub(crate)
   function in io/intake.rs (which takes `impl io::Read`; a
   `&mut dyn Read` satisfies it). The io_error mapping stays in
   intake.rs, untouched.

2. The justification window: triangle is 0.1.0, `publish = false`,
   unpublished, so a v0 surface extension is allowed. ADR 0004's
   day-one surface list is unchanged; this is an addition to it, not
   a revision of it.

3. The adapter invariant: the filename forms become thin adapters
   over the sink forms, preserving their signatures item for item -
   read_nodes(nodefilename, io, firstnode) = File::open (mapped to
   Error::Io exactly as before, D31's equivalence class) plus
   read_nodes_from(&mut file, io, firstnode), same for the other
   three. No parse logic lives in the adapters; the File::open error
   wrapping is the adapter's only own responsibility. Behavior is
   byte-identical by construction.

4. The naming rationale: the `*_from` convention names the
   reader-taking forms, the established idiom for constructors that
   read from a source instead of taking a path.

5. The placement ruling: the new functions are NOT added to the root
   re-exports of lib.rs. The existing read_* fns live in the pub mod
   api path (triangle::api::read_nodes); the new ones follow the
   same placement (triangle::api::read_nodes_from and its three
   siblings).

6. Forward reference: the CLI keeps using the filename adapters
   (rust/crates/triangle-cli) and is unchanged by this rung.

## Consequences

- Callers feed in-memory bytes (Cursor, sockets, pipes) to the
  readers exactly as they can to the writers; the read side is now
  sink-based like the write side.
- The public error surface is unchanged: the open failure still
  wraps into Error::Io at the adapter (D31's TRI_FILE_OPEN
  equivalence class), TRI_FILE_READ (a fgets NULL) still surfaces as
  Error::Io and the raw -1 TODO failures as Error::Input, all mapped
  by intake.rs, which keeps owning the mapping.
- No function-mapping.md row change: the C anchors triangle_read_*
  (triangle_api.c:493-555) map to the same adapter functions; the
  sink forms are an idiomatic addition without a C counterpart,
  recorded here, not in the function map.
- D35 stays free: a surface extension in the idiomatic shell, not a
  transliteration departure; the deviation register is untouched.
- Doc tests grow from 1 to 5 (one runnable example per sink form,
  feature-independent so both feature settings run them); four
  adapter-invariant tests pin the filename/sink equivalence over a
  temp file and a Cursor, asserted field by field.
