//! The one crate-level cfg(test) fixture seam (issue #76): every
//! test module takes its Behavior construction helper and its
//! shared mesh fixtures from here, so the test-side knowledge of
//! how a Behavior and a test mesh are constructed has one owner.
//! This is the io/fixtures.rs of the output-phase consolidation
//! (issue #72) lifted to the crate root, joined by the Behavior
//! builders the modules previously kept as local copies. One named
//! variant per distinct construction shape; variants that differ
//! in construction semantics (Options::new().validate() versus
//! Behavior::default_form()) stay separate variants, never silently
//! equated. Compiled only under cfg(test); invisible in release
//! builds.

use crate::input::Point2;
use crate::mesh::handles::Otri;
use crate::mesh::Mesh;
use crate::options::{Behavior, Options};

/// An assembled Behavior from a closure over Options (the
/// option-gated writer shapes; Options::validate runs C's
/// behavior_update tail exactly like the entry points).
pub(crate) fn behavior_with(setup: impl FnOnce(&mut Options)) -> Behavior {
    let mut opts = Options::new();
    setup(&mut opts);
    opts.validate().expect("validate")
}

/// The plain assembled Behavior (the io/arrays.rs test precedent):
/// Options::new plus the validate tail, no tweaks.
pub(crate) fn behavior() -> Behavior {
    Options::new().validate().expect("validate")
}

/// The weighted (-w) shape of the plain assembled Behavior.
pub(crate) fn weighted_behavior() -> Behavior {
    let mut opts = Options::new();
    opts.weighted();
    opts.validate().expect("validate")
}

/// The Behavior::default_form() shortcut of the predicates tests, a
/// construction path of its own (never silently equated with the
/// Options::new().validate() variants above).
pub(crate) fn behavior_default_form() -> Behavior {
    Behavior::default_form()
}

/// The plain-or-poly Behavior of the algorithm tests (transform,
/// delaunay, segments): Behavior::default_form() plus the fields
/// the case needs, mirroring the C tests' hand-filled structs.
pub(crate) fn behavior_poly(poly: bool) -> Behavior {
    Behavior {
        poly,
        usesegments: poly,
        ..Behavior::default_form()
    }
}

/// A behavior mirroring C's '-pq20' quality flows (the lens and
/// angle thresholds need the derived goodangle), computed through
/// the landed behavior_update exactly like a parsed command line.
pub(crate) fn behavior_poly_q(poly: bool, minangle: f64) -> Behavior {
    let mut b = behavior_poly(poly);
    b.quality = true;
    b.minangle = minangle;
    b.update_derived_fields();
    b
}

/// -q MINANGLE through behavior_update: the quality, refine and
/// acute angle gates read the derived goodangle.
pub(crate) fn behavior_q(minangle: f64) -> Behavior {
    let mut b = Behavior {
        quality: true,
        ..Behavior::default_form()
    };
    b.minangle = minangle;
    b.update_derived_fields();
    b
}

/// -q MINANGLE -u MAXANGLE (the aCute upper bound): the goodangle
/// and maxgoodangle pair the testTriangleAngle gate reads. Only the
/// acute-gated tests use it, so it compiles with the feature.
#[cfg(feature = "acute")]
pub(crate) fn behavior_q_u(minangle: f64, maxangle: f64) -> Behavior {
    let mut b = Behavior {
        quality: true,
        ..Behavior::default_form()
    };
    b.minangle = minangle;
    b.maxangle = maxangle;
    b.update_derived_fields();
    b
}

/// A behavior with minangle (through behavior_update's derived
/// goodangle) and the given nobisect, the -Y semantics gate.
pub(crate) fn behavior_y(minangle: f64, nobisect: i32) -> Behavior {
    let mut b = behavior_q(minangle);
    b.nobisect = nobisect;
    b
}

/// -q -a MAXAREA (fixedarea): splittriangle's area branch, which is
/// findcircumcenter in both feature shapes.
pub(crate) fn behavior_a(maxarea: f64) -> Behavior {
    let mut b = Behavior {
        quality: true,
        fixedarea: true,
        ..Behavior::default_form()
    };
    b.maxarea = maxarea;
    b.update_derived_fields();
    b
}

/// A Behavior the -r reconstruct path runs under: refine implies
/// usesegments even without -p (the raw delaunay rows must carry
/// the subseg slots reconstruct's vertex-stack pun borrows).
/// Relocated from algorithm/segments.rs, where it was equally
/// uncalled (shielded by that module's file-level dead_code
/// allow); it stays the one owner's copy of the -r shape.
#[allow(dead_code)]
pub(crate) fn behavior_refine() -> Behavior {
    Behavior {
        refine: true,
        usesegments: true,
        ..Behavior::default_form()
    }
}

/// The dwyer-off alternation of the plain Behavior (delaunay's
/// non-incremental path).
pub(crate) fn behavior_dwyer_off() -> Behavior {
    Behavior {
        dwyer: false,
        ..behavior_poly(false)
    }
}

/// Test-assembled Behavior with exactly the fields the mesh
/// geometry reads; mirrors the direct C call shapes of the landed
/// init rows (the mesh/mod.rs tests).
pub(crate) fn behavior_init(
    poly: bool,
    order: i32,
    usesegments: bool,
    vararea: bool,
    regionattrib: bool,
    neighbors: bool,
) -> Behavior {
    Behavior {
        poly,
        order,
        usesegments,
        vararea,
        regionattrib,
        neighbors,
        ..Behavior::default_form()
    }
}

/// A fresh core mesh for a load of `numberofpoints` points with
/// `numberofpointattribs` attributes: the pool geometry Mesh::new
/// pins, pre-fed the same input counters the api.rs construct path
/// feeds it.
pub(crate) fn core_mesh(b: &Behavior, numberofpoints: i32, numberofpointattribs: i32) -> Mesh {
    Mesh::new(b, numberofpoints, 2, numberofpointattribs, 0).expect("mesh init")
}

/// A three-point load off the axes (every bound extreme is a
/// distinct fixture point), one attribute per point, explicit
/// markers.
pub(crate) fn three_points() -> ([Point2; 3], [f64; 3], [i32; 3]) {
    (
        [
            Point2 { x: 2.0, y: 3.0 },
            Point2 { x: -1.0, y: 0.5 },
            Point2 { x: 4.0, y: -2.0 },
        ],
        [7.0, 8.0, 9.0],
        [5, 0, -3],
    )
}

/// The two-triangle unit square of the algorithm/algorithm/refine.rs highorder
/// fixture: t1 (a, e, c) bonded to t2 (a, c, d) across t1's
/// orient-2 edge (the diagonal a-c); the vertices are the pool
/// rows 1..=4 in traversal order, the triangles the rows 2 and 3
/// (both returned by row id).
#[allow(clippy::type_complexity)]
pub(crate) fn square_two_triangles(b: &Behavior, eextras: i32) -> (Mesh, u32, u32, [u32; 4]) {
    let mut m = Mesh::new(b, 8, 2, 0, eextras).expect("mesh init");
    let a = m.vx_alloc().expect("vx");
    m.set_vx_x(a, 0.0);
    m.set_vx_y(a, 0.0);
    let e = m.vx_alloc().expect("vx");
    m.set_vx_x(e, 1.0);
    m.set_vx_y(e, 0.0);
    let c = m.vx_alloc().expect("vx");
    m.set_vx_x(c, 1.0);
    m.set_vx_y(c, 1.0);
    let d = m.vx_alloc().expect("vx");
    m.set_vx_x(d, 0.0);
    m.set_vx_y(d, 1.0);
    let t1 = m.make_triangle(b.usesegments, b.vararea).expect("tri");
    m.set_org(t1, a);
    m.set_dest(t1, e);
    m.set_apex(t1, c);
    let t2 = m.make_triangle(b.usesegments, b.vararea).expect("tri");
    m.set_org(t2, a);
    m.set_dest(t2, c);
    m.set_apex(t2, d);
    m.bond(
        Otri {
            tri: t1.tri,
            orient: 2,
        },
        Otri {
            tri: t2.tri,
            orient: 0,
        },
    );
    (m, t1.tri, t2.tri, [a, e, c, d])
}
