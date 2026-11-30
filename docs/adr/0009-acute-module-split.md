# ADR 0009: The acute module split - src/acute.rs into the acute/ module group

Date: 2026-11-29
Status: accepted (issue #88; the rung's gate results are the PR body)
Related: ADR 0001 (the staged port this reorganization stays inside),
the R4 reorganization (issue #60: triangle.c split into mesh/,
algorithm/, io/ along its section banners - the precedent this split
follows), the architecture review R2 (this is its candidate 4)

## Context

src/acute.rs was the last unsplit C mirror: a 6,531-line monolith
holding all 26 pub(crate) items of the acute.c transliteration (the
AcutePool struct, its impl, acute_pool_resize, the COMP_CONST module
constant and 23 functions) in exact acute.c file order, plus the 38
construction-pinned unit tests in one trailing test module. The rest
of the crate had already been reorganized along its C files' own
section banners in R4 (issue #60); acute.c was the remaining
monolith. Only four external references exist: the refine.rs call of
find_new_sp_location (the triangle.c:7437 mirror), the mesh/mod.rs
acute_mem field declaration, its eager Mesh::new construction, and
the field's doc comment.

## Decision

1. The partition follows acute.c's own section banners, not the
   stage-1 landing order (the three-PR chronicle is history, not
   structure):

   | submodule | contents | acute.c range |
   | --- | --- | --- |
   | mod.rs | the module doc, the five mod declarations, COMP_CONST | :81 |
   | pool.rs | struct AcutePool, impl AcutePool, acute_pool_resize | :18-78 |
   | steiner.rs | find_new_sp_location, find_new_sp_location_without_max_angle, find_new_sp_location_with_max_angle, longest_shortest_edge | :87-1846 |
   | smoothing.rs | do_smoothing, get_star_points, get_neighbors_vertex | :1858-2249 |
   | wedge.rs | get_wedge_intersection_without_max_angle, get_wedge_intersection_with_max_angle | :2250-2917 |
   | geometry.rs | polygon_angles, test_polygon_angle, line_line_intersection, half_plane_intersection, split_convex_polygon, line_point_location, line_line_segment_intersection, find_poly_centroid, circle_line_intersection, choose_correct_point, point_between_points, test_triangle_angle, min_distance_to_neighbor | :2918 to end of file |

2. Pure movement, mechanically enforced: no signature changes, no
   renames, no visibility changes (everything stays pub(crate) or
   private exactly as before), no reordering of functions within a
   submodule (the C file order is preserved), no body edits. The
   C-banner section comments move with their code to the submodule
   heads (the ACUTE MEMORY POOL block to pool.rs, the NEW STEINER
   POINT FUNCTION banner to steiner.rs). lib.rs stays untouched:
   the existing #[cfg(feature = "acute")] mod acute; gates the
   whole group, so the feature gate is unchanged.

3. The two judgment rulings:
   - longest_shortest_edge lands in steiner.rs, not geometry.rs: its
     only C consumers are the two findNewSPLocation variants
     (acute.c:221 and 843), so it travels with its callers.
   - polygon_angles and test_polygon_angle land in geometry.rs by C
     position (acute.c:2918-2959), even though stage-1 landed them in
     PR B: the split follows the C file's layout, not the landing
     chronicle.

4. COMP_CONST (acute.c:81) stays at the module root (acute/mod.rs):
   it is read by both the geometry functions (lineLineIntersection,
   linePointLocation, circleLineIntersection) and the mesh-coupled
   walkers (getStarPoints, getNeighborsVertex), so no submodule
   owns it. The two body-local tolerances of splitConvexPolygon and
   lineLineSegmentIntersection keep shadowing it exactly as in C.

5. The external path updates, enumerated: algorithm/refine.rs's
   split-triangle call becomes
   crate::acute::steiner::find_new_sp_location; mesh/mod.rs's
   acute_mem field type and its Mesh::new construction become
   crate::acute::pool::AcutePool; the field's doc comment follows;
   two further comment path mentions update (refine.rs's
   family-test comment to acute/steiner.rs, mesh/mod.rs's PredTallies
   doc to the acute/ group).

6. No re-exports: acute/mod.rs declares the five submodules
   pub(crate) and re-exports nothing; cross-submodule references use
   direct crate::acute::... paths (use declarations at the submodule
   heads, full paths where types are named), exactly the R4
   precedent (mesh/pool::Oom is referenced by full path, no
   re-export shims).

7. The 38 tests distribute by the name rule: a test lands in the
   submodule of the function its name leads with (pool 2, steiner 7,
   smoothing 4, wedge 5, geometry 20; the count is exactly
   unchanged). Test bodies move verbatim apart from relocation and
   import lines; the shared fixture helpers (behavior_q,
   behavior_q_u, mesh, vxy, star_fan, lone_tri) duplicate into each
   test module that uses them, per the R4 test precedent
   (algorithm/quality.rs, algorithm/refine.rs and mesh/queues.rs
   each carry their own helper copies).

8. Expectation: compile-time-only. A pure module split does not
   touch codegen: the .text section of a fresh release build is
   expected byte-identical to a fresh master build; only .rodata
   (the file-name and panic-location strings) and the build id
   shift. The rung records the four numbers (candidate and master,
   .text and .rodata sha256 and byte sizes); if .text is identical,
   the rung is compile-time-only and no bench is run.

## Consequences

- acute.c's section structure is now mirrored one-to-one in the file
  tree, like triangle.c's since R4; the last monolith is gone.
- No behavior, signature, visibility or feature-gate change; the
  no-default-features (NO_ACUTE) mirror is unaffected and the
  liveness oracle stays at zero warnings with no dead_code
  allowances added.
- docs/function-mapping.md's Location column and the architecture
  spec's module map name the submodules; the deviation register is
  untouched (D35 stays free: an internal module split in the
  idiomatic shell per the R4 precedent is not a transliteration
  departure).
