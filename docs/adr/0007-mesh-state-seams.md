# ADR 0007: Mesh state seams - scalar fields grouped by MT discipline

Date: 2026-11-29
Status: accepted (issue #84; the rung's gate results are the PR body)
Related: ADR 0002 (core data model), ADR 0005 (parallelism, the MT
milestone this grouping serves), the deviation register (D10, D12, D23
unchanged; D35 stays free)

## Context

C's struct mesh (triangle.h:476) is mirrored in the port as a flat
bag: 36 scalar/special pub(crate) fields on Mesh next to the pools,
queues and row shapes. The rungs deepened every seam around that state
(R3 typed rows behind the accessor chokepoint, #75 standing queues,
#73 output phase, #78 intake, #80/#81 RefCell bridge, #83 liveness),
but the scalar state itself was untouched. ADR 0005's MT milestone
must later classify exactly this state (per-worker counter shards, an
atomic Steiner budget, read-only-after-intake windows); without a
grouping that records the classification, MT would inherit the flat
bag as its shared-mutable baseline.

## Decision

1. Mesh's scalar fields are grouped into seven plain data sub-structs,
   one sub-struct per MT discipline (group | fields | discipline |
   MT treatment):

   | group | fields | discipline | MT treatment |
   |---|---|---|---|
   | input: InputShape | invertices, mesh_dim, nextras, eextras, inelements, insegments, holes, regions | written during the intake/create/load orchestration (transfernodes, reconstruct, form_skeleton's segment count, the api create/load rows, the C-mirrored eextras zero at the delaunay() entry), read-only afterward by the marshal rows, statistics and writers | read-only shared |
   | bounds: Bounds | xmin, xmax, ymin, ymax, xminextreme | written by transfernodes, read by boundingbox and sweeplinedelaunay | read-only after intake |
   | tallies: PredTallies | incirclecount, counterclockcount, orient3dcount, hyperbolacount, circumcentercount, circletopcount | hot-path read-modify-write increments in predicates.rs, the sweepline rows and the aCute scratch; no reader today beyond the increments (the future statistics rows) | per-worker shards, merged at phase end |
   | sizes: SizeAccounting | undeads, edges, hullsize (C declares them adjacently, triangle.h:520/521/525) | running counts mutated at the insertion/construction points, read by the marshal vertex row, the edges accounting and the statistics rows | merged accumulators |
   | phase: PhaseFlags | checksegments, checkquality, cyclefail (triangle.h:532-534) | set at the phase boundaries (the api create/load segment boundary, enforcequality, insertvertex), gating the later rows | phase-serial sandwich per ADR 0005 |
   | search: SearchState | samples, scoutsteps, recenttri | search-path state (locate's sampling and hint, the segment-scout step counter), never output-visible | per-worker hints or phase-serial per ADR 0005's rulings |
   | infinite: InfiniteVertices | infvertex1, infvertex2, infvertex3, infvertex_store (the D12 cluster) | one lifecycle: set by boundingbox, cleared by removebox, accessed only through the slots.rs chokepoint | phase-serial with the sweepline/box rows |

2. Flat-field rulings (the four fields that stay top-level on Mesh,
   each with its discipline doc naming its MT treatment):
   steinerleft (the atomic Steiner budget - no honest group partner;
   the decrement discipline stays at the C call sites), randomseed
   (D10 owned per-run LCG state, phase-serial), lastflip (the
   flipstackers head, checkquality-gated bookkeeping, phase-serial
   with the quality phase), acute_mem (D23, already an owned module
   type, phase-serial with the quality phase).

3. The sub-structs are plain data: no methods, no Drop, no derives;
   all their fields stay pub(crate); every access site stays a field
   access (m.tallies.incirclecount += 1, not a tally method).

4. The mechanical-rename discipline: same statements, longer paths
   (m.field -> m.group.field, self. and core. alike); field names
   unchanged, only the group names are new; the per-field doc
   comments moved verbatim (the C anchors triangle.h:5xx are
   load-bearing); Mesh::new and every Mesh construction site updated
   mechanically; no function-mapping.md row changes (rows are per
   function, fields are not functions).

5. MT swaps seam interiors (shards, atomics, per-worker hints) behind
   these group boundaries without further relocation: the milestone
   replaces PredTallies with per-worker shards merged at phase end,
   SizeAccounting with merged accumulators, steinerleft with the one
   atomic, SearchState with per-worker hints - all behind the same
   group names, so no access site moves again.

6. The C-layout note: the flat C struct mesh stays mirrored
   semantically; the grouping is state layout, not behavior. The
   field-for-field C mirror lives on in the per-field doc comments
   (each keeps its triangle.h anchor); no statement, value or output
   changes.

## Consequences

- Zero behavior change: same statements, longer paths; the
  byte-identity harness (180/180) and the exact test counts are the
  proof.
- The liveness oracle of #83 keeps holding: every grouped field keeps
  its live readers and writers; cargo check emits zero warnings in
  both feature settings.
- Panic-Location metadata shifts (new declaration lines), so release
  binary hashes change without any semantic change; performance
  adjudication for this rung is the diagnostic bench, not binary
  identity.
- D35 stays free: pure restructuring, no behavioral departure; the
  deviation register is untouched.
- The io/eps.rs exception: its cfg(test) fixture rows reference
  Mesh's bounds fields directly and had to be renamed mechanically
  (four sites, test module only); the production EPS writer is
  untouched.
