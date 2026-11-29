//! The aCute refinement (feature acute): acute.c, the aCute fork's
//! Steiner-point machinery, transliterated 1:1 (assignment:
//! docs/function-mapping.md, the `acute.c` section). The module sits
//! behind cfg(feature = "acute"), the exact inverse of C's NO_ACUTE
//! compile switch, so the crate's default build mirrors the fork's
//! default C build with aCute compiled in.
//!
//! The module landed in three PRs. Stage-1 acute A (#40) landed the
//! pure geometry substrate: the ten acute.c functions whose signatures
//! carry no mesh, no behavior and no otri - nothing but REAL
//! coordinates, in C file order. Stage-1 acute B (#41) landed the
//! mesh-coupled helpers and the acutepool as typed Vec scratch owned
//! by Mesh (the D23 dissolution): the AcutePool of
//! acutepool_init/resize/deinit, doSmoothing, the star walk of
//! getStarPoints/getNeighborsVertex, the wedge intersections
//! getWedgeIntersectionWithoutMaxAngle/getWedgeIntersectionWithMaxAngle,
//! polygonAngles/testPolygonAngle/testTriangleAngle and
//! minDistanceToNeigbor. Stage-1 acute C (#43) landed the
//! findNewSPLocation family and lifted algorithm/algorithm/refine.rs's D16 funnel marker:
//! the dispatcher and its two variants consume the landed substrate,
//! splittriangle calls the family live at triangle.c:7437, and the
//! ahead-of-use dead_code allows of the substrate are retired.
//!
//! Module-level C state mirrored here: compConst (acute.c:81, the "for
//! comparing real numbers" epsilon); PI is C's triangle_config.h:159
//! macro, mirrored as std::f64::consts::PI exactly like options.rs and
//! algorithm/algorithm/quality.rs.
//!
//! Layout (ADR 0009, the acute module split): the C file's own
//! section banners divide the group into five submodules -
//! pool.rs (the ACUTE MEMORY POOL block, acute.c:18-78), steiner.rs
//! (the NEW STEINER POINT FUNCTION family, acute.c:87-1846, with
//! longestShortestEdge placed by its C consumers), smoothing.rs
//! (acute.c:1858-2249, doSmoothing and the star walk), wedge.rs
//! (acute.c:2250-2917, the wedge intersections) and geometry.rs
//! (acute.c:2918 to the end of the file, the pure geometry
//! substrate). COMP_CONST (acute.c:81) stays at this module root:
//! both the geometry functions and the mesh-coupled walkers read it.

pub(crate) mod geometry;
pub(crate) mod pool;
pub(crate) mod smoothing;
pub(crate) mod steiner;
pub(crate) mod wedge;

/// C: `const double compConst = 1.0e-80;` (acute.c:81), directly under
/// the `// for comparing real numbers` comment (acute.c:80). The epsilon
/// of the aCute geometry: lineLineIntersection (acute.c:3005, 3009),
/// linePointLocation (acute.c:3261) and circleLineIntersection
/// (acute.c:3378, 3387) compare against it; splitConvexPolygon
/// (acute.c:3112) and lineLineSegmentIntersection (acute.c:3295) shadow
/// it with local tolerances, exactly as the same-named body-local
/// constants shadow this crate constant. The mesh-coupled readers
/// getStarPoints (acute.c:2109-2110) and getNeighborsVertex (acute.c:
/// 2159-2184) compare vertex coordinates against it; they landed with
/// stage-1 acute, retiring the ahead-of-use state.
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:81)
#[allow(non_upper_case_globals)] // C-parity: the C name verbatim (acute.c:81)
pub(crate) const COMP_CONST: f64 = 1.0e-80;
