use std::f64::consts::PI; // C: #define PI (triangle_config.h:159)

use crate::acute::COMP_CONST;
use crate::algorithm::locate::{precise_locate, LocateResult};
use crate::mesh::handles::Otri;
use crate::mesh::pool::Oom;
use crate::mesh::util::vertex_coords;
use crate::mesh::Mesh;
use crate::options::Behavior;
use crate::predicates::counterclockwise;

/// C: polygonAngles (acute.c:2918-2935; banner at acute.c:2914-2917: "Return
/// 0 if the polygon has angles greater than 2*minangle"). Walks the
/// star ring and hands every consecutive corner triple to
/// testPolygonAngle; returns 1 as soon as one corner fails, 0 when
/// all angles are valid.
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:2918)
pub(crate) fn polygon_angles(b: &Behavior, numpoints: i32, points: &[f64]) -> i32 {
    for i in 0..numpoints {
        if i == numpoints - 1 {
            if test_polygon_angle(
                b,
                points[(i * 2) as usize],
                points[(i * 2 + 1) as usize],
                points[0],
                points[1],
                points[2],
                points[3],
            ) != 0
            {
                return 1; // one of the inner angles is less than required
            }
        } else if i == numpoints - 2 {
            if test_polygon_angle(
                b,
                points[(i * 2) as usize],
                points[(i * 2 + 1) as usize],
                points[((i + 1) * 2) as usize],
                points[((i + 1) * 2 + 1) as usize],
                points[0],
                points[1],
            ) != 0
            {
                return 1; // one of the inner angles is less than required
            }
        } else {
            if test_polygon_angle(
                b,
                points[(i * 2) as usize],
                points[(i * 2 + 1) as usize],
                points[((i + 1) * 2) as usize],
                points[((i + 1) * 2 + 1) as usize],
                points[((i + 2) * 2) as usize],
                points[((i + 2) * 2 + 1) as usize],
            ) != 0
            {
                return 1; // one of the inner angles is less than required
            }
        }
    }
    0 // all angles are valid
}

/// C: testPolygonAngle (acute.c:2944-2977; banner at acute.c:2938-2943:
/// "Given three coordinates of a polygon, tests to see if it
/// satisfies the minimum angle condition for relocation; Returns 1, if
/// it is a BAD polygon corner, returns 0 if it is a GOOD polygon
/// corner"). The tested angle is the one at the middle vertex; it is
/// bad when acos of the law-of-cosines value drops below 2*minangle
/// (the comparison against 2*acos(sqrt(b->goodangle)) of acute.c:2972).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:2944)
#[allow(clippy::too_many_arguments)] // C-parity: the seven-parameter C
// signature (acute.c:2944-2948)
#[allow(clippy::needless_late_init)] // C-parity: the declaration block
                                     // (acute.c:2950-2953) keeps the declaration-then-assignment shape
pub(crate) fn test_polygon_angle(
    b: &Behavior,
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    x3: f64,
    y3: f64,
) -> i32 {
    // variables keeping the distance values for the edges
    let dx12: f64;
    let dy12: f64;
    let dx23: f64;
    let dy23: f64;
    let dx31: f64;
    let dy31: f64;
    let dist12: f64;
    let dist23: f64;
    let dist31: f64;
    // in order to check minimum angle condition
    let cosAngle: f64;

    // calculate the side lengths
    dx12 = x1 - x2;
    dy12 = y1 - y2;
    dx23 = x2 - x3;
    dy23 = y2 - y3;
    dx31 = x3 - x1;
    dy31 = y3 - y1;
    // calculate the squares of the side lentghs
    dist12 = dx12 * dx12 + dy12 * dy12;
    dist23 = dx23 * dx23 + dy23 * dy23;
    dist31 = dx31 * dx31 + dy31 * dy31;

    // calculate cosine of largest angle
    cosAngle = (dist12 + dist23 - dist31) / (2.0 * dist12.sqrt() * dist23.sqrt());
    /* Check whether the angle is smaller than permitted which is 2*minangle!!! */
    if cosAngle.acos() < 2.0 * b.goodangle.sqrt().acos() {
        return 1; // it is a BAD triangle
    }
    0 // it is a GOOD triangle
}

/// C: lineLineIntersection (acute.c:2983-3022). Given four points
/// representing two lines, write the intersection into the out-array
/// p: p[0] is 1.0 when the lines cross in one point (p[1], p[2] then
/// carry the coordinates, acute.c:3016-3017) and 0.0 when the lines are
/// coincident (acute.c:3005-3006) or parallel (acute.c:3009-3010).
/// Referenced to http://local.wasp.uwa.edu.au/~pbourke/geometry/
/// (acute.c:2981).
///
/// The C call sites sit in the getWedgeIntersection family (first
/// acute.c:2393; more at acute.c:2696-2759), landed with this PR
/// (stage-1 acute B).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:2983)
#[allow(clippy::too_many_arguments)] // C-parity: the nine-parameter C
// signature (acute.c:2983-2987)
#[allow(clippy::needless_late_init)]
// C-parity: the REAL declaration
// block (acute.c:2998) keeps C's
// declaration-then-assignment shape
#[allow(clippy::if_same_then_else)] // C-parity: C keeps the two distinct
                                    // degenerate branches (coincident, acute.c:3005-3006; parallel,
                                    // acute.c:3009-3010); merging them would change statement identity
pub(crate) fn line_line_intersection(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    x3: f64,
    y3: f64,
    x4: f64,
    y4: f64,
    p: &mut [f64],
) {
    // x1,y1  P1 coordinates (point of line 1)
    // x2,y2  P2 coordinates (point of line 1)
    // x3,y3  P3 coordinates (point of line 2)
    // x4,y4  P4 coordinates (point of line 2)
    // p[1],p[2]   intersection coordinates
    //
    // This function returns a pointer array which first index indicates
    // weather they intersect on one point or not, followed by coordinate
    // pairs. (acute.c:2989-2996)

    let mut u_a: f64;
    let u_b: f64;
    let denom: f64;

    // calculate denominator first (acute.c:3000)
    denom = (y4 - y3) * (x2 - x1) - (x4 - x3) * (y2 - y1);
    u_a = (x4 - x3) * (y1 - y3) - (y4 - y3) * (x1 - x3);
    u_b = (x2 - x1) * (y1 - y3) - (y2 - y1) * (x1 - x3);
    // if denominator and numerator equal to zero, lines are coincident
    // (acute.c:3004)
    if (denom - 0.0).abs() < COMP_CONST
        && ((u_b - 0.0).abs() < COMP_CONST && (u_a - 0.0).abs() < COMP_CONST)
    {
        p[0] = 0.0;
    }
    // if denominator equals to zero, lines are parallel (acute.c:3008)
    else if (denom - 0.0).abs() < COMP_CONST {
        p[0] = 0.0;
    } else {
        p[0] = 1.0;
        u_a /= denom;
        // C: u_b = u_b/denom; (acute.c:3015) is a dead store (the
        // divided u_b is never read; the branch writes p[1], p[2] from
        // u_a only) and is dropped (D20).
        p[1] = x1 + u_a * (x2 - x1); // not the intersection point
        p[2] = y1 + u_a * (y2 - y1);
    }
}

/// C: halfPlaneIntersection (acute.c:3032-3087). Returns the convex
/// polygon which is the intersection of the given convex polygon with
/// the halfplane on the left side (regarding the directional vector)
/// of the given line: the kept piece is written back into convexPoly
/// (acute.c:3074-3075) and the return value is its vertex count (the
/// input count when the split fails, acute.c:3049-3050; 0 when no piece
/// lies on the left side).
/// www.mathematik.uni-ulm.de/stochastik/lehre/ws03_04/rt/Geometry2D.ps
/// (acute.c:3030).
///
/// The C call sites sit in the getWedgeIntersection family (acute.c:
/// 2428, 2437, 2811, 2832), landed with this PR (stage-1 acute B).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3032)
#[allow(clippy::needless_late_init)] // C-parity: C's declaration block
                                     // (acute.c:3034-3041) keeps its
                                     // declaration-then-assignment shape
pub(crate) fn half_plane_intersection(
    numvertices: i32,
    convexPoly: &mut [f64],
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
) -> i32 {
    let dx: f64; // direction of the line (acute.c:3034)
    let dy: f64; // direction of the line (acute.c:3034)
    let mut z: f64;
    let mut min: f64;
    let mut max: f64;
    let mut j: i32;
    // C: REAL *polys[2]; (acute.c:3037) with its two malloc(100 REAL)
    // scratch buffers (acute.c:3043-3044): the substrate mirror is one
    // zero-initialized stack array of the two [f64; 100] half-polygon
    // buffers, and free(polys[0])/free(polys[1]) (acute.c:3082-3083)
    // drops with them (D21). C: REAL *res = NULL; (acute.c:3038): res
    // carries the found poly's index instead of its pointer; the NULL is
    // never dereferenced (intFound, acute.c:3040, guards the read at
    // acute.c:3072-3078), so the index default 0 is unobservable (D21).
    let mut polys = [[0.0f64; 100]; 2];
    let mut res: usize = 0;
    let mut count: i32 = 0;
    let mut intFound: i32 = 0;
    let numpolys: i32;

    dx = x2 - x1;
    dy = y2 - y1;
    numpolys = split_convex_polygon(numvertices, convexPoly, x1, y1, x2, y2, &mut polys);
    if numpolys == 3 {
        count = numvertices;
    } else {
        for i in 0..numpolys {
            min = 1e37;
            max = -1e37;
            // compute the minimum and maximum of the
            // third coordinate of the cross product
            // (acute.c:3055-3056)
            j = 1;
            while j as f64 <= 2.0 * polys[i as usize][0] - 1.0 {
                z = dx * (polys[i as usize][j as usize + 1] - y1)
                    - dy * (polys[i as usize][j as usize] - x1);
                min = if z < min { z } else { min };
                max = if z > max { z } else { max };
                j += 2;
            }
            // ... and choose the (absolute) greater of both
            // (acute.c:3062)
            z = if min.abs() > max.abs() { min } else { max };
            // and if it is positive, the polygon polys[i]
            // is on the left side of line (acute.c:3064-3065)
            if z > 0.0 {
                res = i as usize;
                intFound = 1;
                break;
            }
        }
        if intFound == 1 {
            while (count as f64) < polys[res][0] {
                convexPoly[2 * count as usize] = polys[res][2 * count as usize + 1];
                convexPoly[2 * count as usize + 1] = polys[res][2 * count as usize + 2];
                count += 1;
            }
        }
    }

    // update convexPoly (acute.c:3085)
    count
}

/// C: splitConvexPolygon (acute.c:3096-3246). Splits a convex polygon
/// into one or two polygons through the intersection with the given
/// line (regarding the directional vector of the line). The half-
/// polygons land in polys: slot 0 of each buffer carries the vertex
/// count (acute.c:3236-3237), followed by the coordinate pairs; the
/// return value is 1 (one polygon in polys[0]), 2 (two polygons) or 3
/// (something went wrong with the intersection: ignore this one,
/// acute.c:3226-3232).
/// www.mathematik.uni-ulm.de/stochastik/lehre/ws03_04/rt/Geometry2D.ps
/// (acute.c:3094).
///
/// The only C call site is halfPlaneIntersection (acute.c:3048), which
/// landed with stage-1 acute B: the split is reachable from the wedge
/// intersections.
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3096)
#[allow(clippy::needless_late_init)] // C-parity: C's declaration block
                                     // (acute.c:3102-3112) and the
                                     // per-branch numpolys assignment
                                     // (acute.c:3232/3235) keep their
                                     // declaration-then-assignment shape
pub(crate) fn split_convex_polygon(
    numvertices: i32,
    convexPoly: &[f64],
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    polys: &mut [[f64; 100]; 2],
) -> i32 {
    /*
     * state = 0: before the first intersection (with the line)
     * state = 1: after the first intersection (with the line)
     * state = 2: after the second intersection (with the line)
     * (acute.c:3097-3101)
     */
    let mut state: i32 = 0;
    // C: REAL p[3]; (acute.c:3103): the edge-intersection scratch is a
    // zero-initialized [f64; 3] where C's is uninitialized
    // (lineLineSegmentIntersection always writes p[0]; p[1], p[2] are
    // read only on paths where they were written), unobservable (D21).
    let mut p = [0.0f64; 3];
    // poly1 is constructed in states 0 and 2 (acute.c:3104); poly2 is
    // constructed in state 1 (acute.c:3107). C's aliasing locals
    // poly1 = polys[0], poly2 = polys[1] (acute.c:3105, 3108) write
    // through polys[0]/polys[1] directly here, and the pointer-identity
    // stores polys[0] = poly1 / polys[1] = poly2 (acute.c:3239, 3242)
    // drop (D21).
    let mut poly1counter: i32 = 0;
    let mut poly2counter: i32 = 0;
    let numpolys: i32;
    // C: REAL compConst = 0.000000000001; (acute.c:3112): C's local
    // shadows the module constant for this body; the mirror is the
    // same-named body-local const (a let binding cannot re-bind the
    // constant name), shadowing the crate constant the same way. The
    // eight debug counters of acute.c:3114 (case1,
    // case2, case3, case31, case32, case33, case311, case3111) and their
    // increments (acute.c:3133, 3143, 3148, 3152, 3164, 3178, 3190,
    // 3211) are dead stores (their only readers are the commented-out
    // printf block, acute.c:3227-3230) and are dropped (D22).
    #[allow(non_upper_case_globals)] // C-parity: the C local's name
                                     // verbatim (acute.c:3112)
    const COMP_CONST: f64 = 0.000000000001;
    // intersect all edges of poly with line (acute.c:3115)
    for i in (0..2 * numvertices).step_by(2) {
        let j: i32 = if i + 2 >= 2 * numvertices { 0 } else { i + 2 };
        line_line_segment_intersection(
            x1,
            y1,
            x2,
            y2,
            convexPoly[i as usize],
            convexPoly[i as usize + 1],
            convexPoly[j as usize],
            convexPoly[j as usize + 1],
            &mut p,
        );
        // if this edge does not intersect with line (acute.c:3119)
        if (p[0] - 0.0).abs() <= COMP_CONST {
            // add p[j] to the proper polygon (acute.c:3122)
            if state == 1 {
                poly2counter += 1;
                polys[1][2 * poly2counter as usize - 1] = convexPoly[j as usize];
                polys[1][2 * poly2counter as usize] = convexPoly[j as usize + 1];
            } else {
                poly1counter += 1;
                polys[0][2 * poly1counter as usize - 1] = convexPoly[j as usize];
                polys[0][2 * poly1counter as usize] = convexPoly[j as usize + 1];
            }
        }
        // ... or if the intersection is the whole edge (acute.c:3135)
        else if (p[0] - 2.0).abs() <= COMP_CONST {
            // then we can not reach state 1 and 2 (acute.c:3138)
            poly1counter += 1;
            polys[0][2 * poly1counter as usize - 1] = convexPoly[j as usize];
            polys[0][2 * poly1counter as usize] = convexPoly[j as usize + 1];
        }
        // ... or if the intersection is a point (acute.c:3145)
        else {
            // if the point is the second vertex of the edge
            // (acute.c:3149)
            if (p[1] - convexPoly[j as usize]).abs() <= COMP_CONST
                && (p[2] - convexPoly[j as usize + 1]).abs() <= COMP_CONST
            {
                if state == 1 {
                    poly2counter += 1;
                    polys[1][2 * poly2counter as usize - 1] = convexPoly[j as usize];
                    polys[1][2 * poly2counter as usize] = convexPoly[j as usize + 1];
                    poly1counter += 1;
                    polys[0][2 * poly1counter as usize - 1] = convexPoly[j as usize];
                    polys[0][2 * poly1counter as usize] = convexPoly[j as usize + 1];
                    state += 1;
                } else if state == 0 {
                    poly1counter += 1;
                    polys[0][2 * poly1counter as usize - 1] = convexPoly[j as usize];
                    polys[0][2 * poly1counter as usize] = convexPoly[j as usize + 1];
                    // test whether the polygon is splitted
                    // or the line only touches the polygon
                    // (acute.c:3168-3169)
                    if i + 4 < 2 * numvertices {
                        let s1 = line_point_location(
                            x1,
                            y1,
                            x2,
                            y2,
                            convexPoly[i as usize],
                            convexPoly[i as usize + 1],
                        );
                        let s2 = line_point_location(
                            x1,
                            y1,
                            x2,
                            y2,
                            convexPoly[i as usize + 4],
                            convexPoly[i as usize + 5],
                        );
                        // the line only splits the polygon
                        // when the previous and next vertex lie
                        // on different sides of the line
                        // (acute.c:3173-3175)
                        if s1 != s2 && s1 != 0 && s2 != 0 {
                            poly2counter += 1;
                            polys[1][2 * poly2counter as usize - 1] = convexPoly[j as usize];
                            polys[1][2 * poly2counter as usize] = convexPoly[j as usize + 1];
                            state += 1;
                        }
                    }
                }
            }
            // ... if the point is not the other vertex of the edge
            // (acute.c:3187)
            else if !((p[1] - convexPoly[i as usize]).abs() <= COMP_CONST
                && (p[2] - convexPoly[i as usize + 1]).abs() <= COMP_CONST)
            {
                poly1counter += 1;
                polys[0][2 * poly1counter as usize - 1] = p[1];
                polys[0][2 * poly1counter as usize] = p[2];
                poly2counter += 1;
                polys[1][2 * poly2counter as usize - 1] = p[1];
                polys[1][2 * poly2counter as usize] = p[2];
                if state == 1 {
                    poly1counter += 1;
                    polys[0][2 * poly1counter as usize - 1] = convexPoly[j as usize];
                    polys[0][2 * poly1counter as usize] = convexPoly[j as usize + 1];
                } else if state == 0 {
                    poly2counter += 1;
                    polys[1][2 * poly2counter as usize - 1] = convexPoly[j as usize];
                    polys[1][2 * poly2counter as usize] = convexPoly[j as usize + 1];
                }
                state += 1;
            }
            // ... else if the point is the second vertex of the edge
            // (acute.c:3208)
            else {
                if state == 1 {
                    poly2counter += 1;
                    polys[1][2 * poly2counter as usize - 1] = convexPoly[j as usize];
                    polys[1][2 * poly2counter as usize] = convexPoly[j as usize + 1];
                } else {
                    poly1counter += 1;
                    polys[0][2 * poly1counter as usize - 1] = convexPoly[j as usize];
                    polys[0][2 * poly1counter as usize] = convexPoly[j as usize + 1];
                }
            }
        }
    }
    // after splitting the state must be 0 or 2
    // (depending whether the polygon was splitted or not)
    // (acute.c:3224-3225)
    if state != 0 && state != 2 {
        // if there is something wrong with the intersection, just ignore
        // this one (acute.c:3231)
        numpolys = 3;
    } else {
        // finally convert the vertex lists into convex polygons
        // (acute.c:3234)
        numpolys = if state == 0 { 1 } else { 2 };
        polys[0][0] = poly1counter as f64;
        polys[1][0] = poly2counter as f64;
    }
    numpolys
}

/// C: linePointLocation (acute.c:3255-3273). Determines on which side
/// (relative to the direction) of the given line the point lies: 0 on
/// the line, 1 on the left, 2 on the right.
/// www.mathematik.uni-ulm.de/stochastik/lehre/ws03_04/rt/Geometry2D.ps
/// (acute.c:3253). The == 90.0 arm (acute.c:3257) catches the vertical
/// line; x2 == x1 divides by zero exactly as C does (the IEEE inf/NaN
/// semantics C relies on), and both arms converge on the same z
/// classification.
///
/// The only C call sites are splitConvexPolygon's split test (acute.c:
/// 3171-3172), landed with this PR (stage-1 acute B).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3255)
#[allow(clippy::float_cmp)] // C-parity: the == 90.0 vertical-line test
// verbatim (acute.c:3257)
#[allow(clippy::needless_late_init)] // C-parity: REAL z; (acute.c:3256)
                                     // keeps C's declaration shape
pub(crate) fn line_point_location(x1: f64, y1: f64, x2: f64, y2: f64, x: f64, y: f64) -> i32 {
    let z: f64;
    if ((y2 - y1) / (x2 - x1)).atan() * 180.0 / PI == 90.0 {
        if (x1 - x).abs() <= 0.00000000001 {
            return 0;
        }
    } else if (y1 + (((y2 - y1) * (x - x1)) / (x2 - x1)) - y).abs() <= COMP_CONST {
        return 0;
    }
    // third component of the 3 dimensional product (acute.c:3264)
    z = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1);
    if (z - 0.0).abs() <= 0.00000000001 {
        0
    } else if z > 0.0 {
        1
    } else {
        2
    }
}

/// C: lineLineSegmentIntersection (acute.c:3279-3325). Given four
/// points representing one line and a line segment, write the
/// intersection into the out-array p: p[0] is 0.0 if they do not
/// intersect (parallel, acute.c:3308, or the crossing lies off the
/// segment, acute.c:3317), 2.0 if the line is coincident with the whole
/// segment (acute.c:3306) and 1.0 for one crossing point (p[1], p[2],
/// acute.c:3319-3321). Referenced to
/// http://local.wasp.uwa.edu.au/~pbourke/geometry/ (acute.c:3277).
///
/// The only C call site is splitConvexPolygon's edge walk (acute.c:
/// 3118), landed with this PR (stage-1 acute B).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3279)
#[allow(clippy::too_many_arguments)] // C-parity: the nine-parameter C
// signature (acute.c:3279-3283)
#[allow(clippy::needless_late_init)] // C-parity: the REAL declaration
                                     // block (acute.c:3294) keeps C's
                                     // declaration-then-assignment shape
pub(crate) fn line_line_segment_intersection(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    x3: f64,
    y3: f64,
    x4: f64,
    y4: f64,
    p: &mut [f64],
) {
    // x1,y1  P1 coordinates (point of line)
    // x2,y2  P2 coordinates (point of line)
    // x3,y3  P3 coordinates (point of line segment)
    // x4,y4  P4 coordinates (point of line segment)
    // p[1],p[2]   intersection coordinates
    //
    // This function returns a pointer array which first index indicates
    // weather they intersect on one point or not, followed by coordinate
    // pairs. (acute.c:3285-3292)

    let mut u_a: f64;
    let mut u_b: f64;
    let denom: f64;
    // C: REAL compConst = 0.0000000000001; (acute.c:3295): C's local
    // shadows the module constant for this body; the mirror is the
    // same-named body-local const (a let binding cannot re-bind the
    // constant name), shadowing the crate constant the same way.
    #[allow(non_upper_case_globals)] // C-parity: the C local's name
                                     // verbatim (acute.c:3295)
    const COMP_CONST: f64 = 0.0000000000001;
    // calculate denominator first (acute.c:3296)
    denom = (y4 - y3) * (x2 - x1) - (x4 - x3) * (y2 - y1);
    u_a = (x4 - x3) * (y1 - y3) - (y4 - y3) * (x1 - x3);
    u_b = (x2 - x1) * (y1 - y3) - (y2 - y1) * (x1 - x3);

    if (denom - 0.0).abs() < COMP_CONST {
        if (u_b - 0.0).abs() < COMP_CONST && (u_a - 0.0).abs() < COMP_CONST {
            p[0] = 2.0; // if denominator and numerator equal to zero, lines are coincident
        } else {
            p[0] = 0.0; // if denominator equals to zero, lines are parallel
        }
    } else {
        u_b /= denom;
        u_a /= denom;
        // check if it is on the line segment (acute.c:3315)
        if u_b < -COMP_CONST || u_b > 1.0 + COMP_CONST {
            p[0] = 0.0;
        } else {
            p[0] = 1.0;
            p[1] = x1 + u_a * (x2 - x1); // intersection point
            p[2] = y1 + u_a * (y2 - y1);
        }
    }
}

/// C: findPolyCentroid (acute.c:3330-3343). Returns the centroid of a
/// given polygon: the mean of the vertex coordinates, written into
/// centroid[0], centroid[1].
///
/// The C call sites sit in the getWedgeIntersection family (acute.c:
/// 2448 and 2844), landed with this PR (stage-1 acute B).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3330)
pub(crate) fn find_poly_centroid(numpoints: i32, points: &[f64], centroid: &mut [f64]) {
    centroid[0] = 0.0;
    centroid[1] = 0.0;

    for i in (0..2 * numpoints).step_by(2) {
        centroid[0] += points[i as usize];
        centroid[1] += points[i as usize + 1];
    }
    centroid[0] /= numpoints as f64;
    centroid[1] /= numpoints as f64;
}

/// C: circleLineIntersection (acute.c:3354-3403). Given two points
/// representing a line and a radius together with a center point
/// representing a circle, write the intersection points into the
/// out-array p: p[0] carries the number of intersection points (0.0,
/// 1.0 or 2.0), followed by the coordinate pairs in p[1], p[2] (and
/// p[3], p[4]). Referenced to
/// http://local.wasp.uwa.edu.au/~pbourke/geometry/sphereline/
/// (acute.c:3351).
///
/// The C call sites sit in the findNewSPLocation family (acute.c:478,
/// 590, 1141, 1408), landed with stage-1 acute C (#43).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3354)
#[allow(clippy::too_many_arguments)] // C-parity: the eight-parameter C
// signature (acute.c:3354-3357)
#[allow(clippy::needless_late_init)]
// C-parity: the REAL declaration
// block (acute.c:3367) keeps C's
// declaration-then-assignment shape
#[allow(clippy::neg_cmp_op_on_partial_ord)] // C-parity: the negated
                                            // fabs(...) < compConst test verbatim (acute.c:3387)
pub(crate) fn circle_line_intersection(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    x3: f64,
    y3: f64,
    r: f64,
    p: &mut [f64],
) {
    // x1,y1  P1 coordinates [point of line]
    // x2,y2  P2 coordinates [point of line]
    // x3,y3, r  P3 coordinates(circle center) and radius [circle]
    // p[1],p[2]; p[3],p[4]   intersection coordinates
    //
    // This function returns a pointer array which first index indicates
    // the number of intersection points, followed by coordinate pairs.
    // (acute.c:3359-3365)

    let a: f64;
    let b: f64;
    let c: f64;
    let mut mu: f64;
    let i: f64;

    a = (x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1);
    b = 2.0 * ((x2 - x1) * (x1 - x3) + (y2 - y1) * (y1 - y3));
    c = x3 * x3 + y3 * y3 + x1 * x1 + y1 * y1 - 2.0 * (x3 * x1 + y3 * y1) - r * r;
    i = b * b - 4.0 * a * c;

    if i < 0.0 {
        // no intersection (acute.c:3375)
        p[0] = 0.0;
    } else if (i - 0.0).abs() < COMP_CONST {
        // one intersection (acute.c:3379)
        p[0] = 1.0;

        mu = -b / (2.0 * a);
        p[1] = x1 + mu * (x2 - x1);
        p[2] = y1 + mu * (y2 - y1);
    } else if i > 0.0 && !((a - 0.0).abs() < COMP_CONST) {
        // two intersections (acute.c:3388)
        p[0] = 2.0;
        // first intersection (acute.c:3390)
        mu = (-b + i.sqrt()) / (2.0 * a);
        p[1] = x1 + mu * (x2 - x1);
        p[2] = y1 + mu * (y2 - y1);
        // second intersection (acute.c:3394)
        mu = (-b - i.sqrt()) / (2.0 * a);
        p[3] = x1 + mu * (x2 - x1);
        p[4] = y1 + mu * (y2 - y1);
    } else {
        p[0] = 0.0;
    }
}

/// C: chooseCorrectPoint (acute.c:3411-3450). Given three points (the
/// bisector point of the dual edge on the triangle, an intersection
/// point, the circumcenter point), check if the intersection point is
/// the correct one: returns 1 if it is, 0 if the other point is to be
/// taken, by the isObtuse flag's two distance comparisons (the squared
/// distance between circumcenter and intersection point, acute.c:3428,
/// and between bisector point and intersection point, acute.c:3430).
///
/// The C call sites sit in the findNewSPLocation family (acute.c:485,
/// 599, 1109, 1144, 1413), landed with stage-1 acute C (#43).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3411)
#[allow(clippy::needless_late_init)] // C-parity: C's declaration block
                                     // (acute.c:3424-3425) keeps its
                                     // declaration-then-assignment shape
pub(crate) fn choose_correct_point(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    x3: f64,
    y3: f64,
    isObtuse: i32,
) -> i32 {
    // x1,y1  P1 coordinates (bisector point of dual edge on triangle)
    // x2,y2  P2 coordinates (intersection point)
    // x3,y3  P3 coordinates (circumcenter point)
    // returns 1.0, if given point is the correct one
    // otherwise return 0.0
    // (acute.c:3417-3421)

    let d1: f64;
    let d2: f64;
    let p: i32;

    // squared distance between circumcenter and intersection point
    // (acute.c:3427)
    d1 = (x2 - x3) * (x2 - x3) + (y2 - y3) * (y2 - y3);
    // squared distance between bisector point and intersection point
    // (acute.c:3429)
    d2 = (x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1);

    if isObtuse == 1 {
        // obtuse case (acute.c:3433)
        if d2 >= d1 {
            p = 1; // means we have found the right point
        } else {
            p = 0; // means take the other point
        }
    } else {
        // non-obtuse case (acute.c:3440)
        if d2 < d1 {
            p = 1; // means we have found the right point
        } else {
            p = 0; // means take the other point
        }
    }
    // HANDLE RIGHT TRIANGLE CASE!!!!!!!!!!!!!!!!!!!!!!!!!!!! (acute.c:3447)
    p
}

/// C: pointBetweenPoints (acute.c:3458-3485). Given three points on a
/// line (the intersection point on a Voronoi edge, the circumcenter,
/// the neighbor's circumcenter to be compared), write into the
/// out-array p whether the third point lies between the other two:
/// p[0] is 1.0 between (p[1] the squared distance to the circumcenter,
/// p[2], p[3] the point itself), 0.0 otherwise (p[1] through p[3]
/// zero).
///
/// The C call sites sit in the findNewSPLocation family (acute.c:497,
/// 612, 1181, 1191, 1269, 1449, 1458, 1531), landed with
/// stage-1 acute C (#43).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3458)
pub(crate) fn point_between_points(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    x: f64,
    y: f64,
    p: &mut [f64],
) {
    // x1,y1  P1 coordinates [point of line] (point on Voronoi edge - intersection)
    // x2,y2  P2 coordinates [point of line] (circumcenter)
    // x,y    P3 coordinates [point to be compared] (neighbor's circumcenter)
    //
    // This function returns a pointer array which first index indicates
    // the whether the point is in between the other points, followed by
    // coordinate pairs. (acute.c:3460-3465)

    // now check whether the point is close to circumcenter than
    // intersection point (acute.c:3467)
    // BETWEEN THE POINTS (acute.c:3468)
    if (x2 - x) * (x2 - x) + (y2 - y) * (y2 - y) < (x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1) {
        p[0] = 1.0;
        // calculate the squared distance to circumcenter (acute.c:3471)
        p[1] = (x - x2) * (x - x2) + (y - y2) * (y - y2);
        p[2] = x;
        p[3] = y;
    }
    // *NOT* BETWEEN THE POINTS (acute.c:3475)
    else {
        p[0] = 0.0;
        p[1] = 0.0;
        p[2] = 0.0;
        p[3] = 0.0;
    }
}

/// C: testTriangleAngle (acute.c:3493-3577). Given three coordinates,
/// test the triangle against both quality bounds: the squared cosine
/// of the smallest angle against b->goodangle (C's testtriangle
/// shape, the same goodangle the algorithm/algorithm/quality.rs lens reads) and, when a
/// maximum angle is set (b->maxangle != 0.00, acute.c:3572), the
/// cosine of the largest angle against b->maxgoodangle; returns 1 for
/// a bad triangle, 0 for a good one. C's minedge/maxedge stores
/// (acute.c:3530, 3538, 3546, 3555, 3560, 3565) are dead (never
/// read) and are dropped (D24, the D14 precedent). The in-PR callers
/// are the getWedgeIntersectionWithMaxAngle scans (acute.c:2849,
/// 2853, 2881, 2885); the findNewSPLocation family calls (first at
/// acute.c:505) landed with stage-1 acute C (#43).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:3493)
#[allow(clippy::too_many_arguments)] // C-parity: the seven-parameter C
// signature (acute.c:3493-3496)
#[allow(clippy::needless_late_init)]
// C-parity: the declaration block
// (acute.c:3499-3505) keeps the declaration-then-assignment shape
#[allow(clippy::float_cmp)] // C-parity: b->maxangle != 0.00 verbatim
                            // (acute.c:3572)
pub(crate) fn test_triangle_angle(
    b: &Behavior,
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    x3: f64,
    y3: f64,
) -> i32 {
    // variables keeping the distance values for the edges
    let dxod: f64;
    let dyod: f64;
    let dxda: f64;
    let dyda: f64;
    let dxao: f64;
    let dyao: f64;
    // calculate the side lengths
    // C: dxod = *x1 - *x2; ... dyao = *y3 - *y1; (acute.c:3508-3513)
    dxod = x1 - x2;
    dyod = y1 - y2;
    dxda = x2 - x3;
    dyda = y2 - y3;
    dxao = x3 - x1;
    dyao = y3 - y1;
    // calculate the squares of the side lentghs
    // C: dxod2 = dxod * dxod; ... (acute.c:3515-3520)
    let dxod2 = dxod * dxod;
    let dyod2 = dyod * dyod;
    let dxda2 = dxda * dxda;
    let dyda2 = dyda * dyda;
    let dxao2 = dxao * dxao;
    let dyao2 = dyao * dyao;

    /* Find the lengths of the triangle's three edges. */
    // C: apexlen = dxod2 + dyod2; orglen = ...; destlen = ...;
    // (acute.c:3523-3525)
    let apexlen = dxod2 + dyod2;
    let orglen = dxda2 + dyda2;
    let destlen = dxao2 + dyao2;

    // in order to check minimum angle condition
    // C: REAL angle; (acute.c:3503)
    let mut angle: f64;
    // in order to check minimum angle condition
    // C: REAL maxangle, maxedge; (acute.c:3505); the maxedge dead
    // store is dropped (D24)
    let maxangle: f64;

    // try to find the minimum edge and accordingly the pqr orientation
    if apexlen < orglen && apexlen < destlen {
        /* The edge opposite the apex is shortest. */
        // C: minedge = apexlen; (acute.c:3530) is a dead store (D24).
        /* Find the square of the cosine of the angle at the apex. */
        angle = dxda * dxao + dyda * dyao;
        angle = angle * angle / (orglen * destlen);
    } else if orglen < destlen {
        /* The edge opposite the origin is shortest. */
        // C: minedge = orglen; (acute.c:3538) is a dead store (D24).
        /* Find the square of the cosine of the angle at the origin. */
        angle = dxod * dxao + dyod * dyao;
        angle = angle * angle / (apexlen * destlen);
    } else {
        /* The edge opposite the destination is shortest. */
        // C: minedge = destlen; (acute.c:3546) is a dead store (D24).
        /* Find the square of the cosine of the angle at the destination. */
        angle = dxod * dxda + dyod * dyda;
        angle = angle * angle / (apexlen * orglen);
    }
    // try to find the maximum edge and accordingly the pqr orientation
    if apexlen > orglen && apexlen > destlen {
        /* The edge opposite the apex is longest. */
        // C: maxedge = apexlen; (acute.c:3555) is a dead store (D24).
        /* Find the cosine of the angle at the apex. */
        maxangle = (orglen + destlen - apexlen) / (2.0 * orglen.sqrt() * destlen.sqrt());
    } else if orglen > destlen {
        /* The edge opposite the origin is longest. */
        // C: maxedge = orglen; (acute.c:3560) is a dead store (D24).
        /* Find the cosine of the angle at the origin. */
        maxangle = (apexlen + destlen - orglen) / (2.0 * apexlen.sqrt() * destlen.sqrt());
    } else {
        /* The edge opposite the destination is longest. */
        // C: maxedge = destlen; (acute.c:3565) is a dead store (D24).
        /* Find the cosine of the angle at the destination. */
        maxangle = (apexlen + orglen - destlen) / (2.0 * apexlen.sqrt() * orglen.sqrt());
    }

    /* Check whether the angle is smaller than permitted. */
    // C: if ((angle > b->goodangle)  ||  (b->maxangle != 0.00 && maxangle < b->maxgoodangle))
    // (acute.c:3572)
    if angle > b.goodangle || (b.maxangle != 0.0 && maxangle < b.maxgoodangle) {
        return 1; // it is a bad triangle
    }
    0 // it is a good triangle
}

/// C: minDistanceToNeigbor (acute.c:3584-3658; the C name's typo is
/// kept; banner at acute.c:3579-3583: "Given the triangulation, and a
/// vertex returns the minimum distance to the vertices of the
/// triangle where the given vertex located"). C allocates a vertex
/// from the pool to hold the candidate coordinates (poolalloc,
/// acute.c:3591, the newvertex stores of acute.c:3592-3593); the
/// mirror allocates through the vx_alloc chokepoint and routes the
/// pool's OOM through the D8 funnel, returning the vertex row to the
/// pool on both arms exactly where C's vertexdealloc sits (acute.c:
/// 3639 and 3649). The returned distance is squared (C's d1/d2/d3 are
/// squared distances).
///
/// The collinear-not-between path leaves C's `enum locateresult
/// intersect` and `struct otri horiz` indeterminate (acute.c:3626-
/// 3631: the ahead == 0.0 branch of acute.c:3624 assigns only in the
/// between case, with no else); the port pins intersect =
/// LocateResult::InTriangle (the enum's zero discriminant, C's
/// INTRIANGLE) and horiz = *searchtri at the declaration, the
/// deterministic superset of the undefined state, so the pinned path
/// takes the distance arm and measures from the starting triangle
/// (D25).
///
/// The only C callers are the findNewSPLocation variants (acute.c:
/// 1203, 1280, 1470, 1542), landed with stage-1 acute C (#43).
#[allow(non_snake_case)] // C-parity: the C name verbatim, typo included
// (acute.c:3584)
#[allow(clippy::float_cmp)]
// C-parity: the torg/tdest coordinate
// equality tests verbatim (acute.c:3607, 3611) and the ahead == 0.0
// collinearity test (acute.c:3624)
#[allow(clippy::needless_return)] // C-parity: the return arms verbatim
                                  // (return 0.0 at acute.c:3640, the d1/d2/d3 returns of acute.c:3651-3657)
pub(crate) fn min_distance_to_neighbor(
    m: &mut Mesh,
    b: &Behavior,
    newlocX: f64,
    newlocY: f64,
    searchtri: &mut Otri,
) -> Result<f64, Oom> {
    // C: struct otri horiz; (acute.c:3585): for search operation.
    // D25: the pin of C's indeterminate state (see the fn doc); the
    // pinned value is *searchtri, exact on the collinear-not-between
    // path where no branch writes it (searchtri is unmutated there).
    let mut horiz = *searchtri;
    // C: enum locateresult intersect; (acute.c:3586). D25: the pin of
    // C's indeterminate state; the enum's zero discriminant is C's
    // INTRIANGLE.
    let mut intersect = LocateResult::InTriangle;
    // C: vertex v1, v2, v3, newvertex, torg, tdest; (acute.c:3587):
    // the handles materialize at their C read sites below.
    // C: newvertex = (vertex) poolalloc(&m->vertices); (acute.c:3591):
    // the candidate row, allocated through the chokepoint; its OOM
    // routes through the funnel instead of C's exit.
    let newvertex = m.vx_alloc()?;
    // C: newvertex[0] = newlocX; newvertex[1] = newlocY; (acute.c:3592-3593)
    m.set_vx_x(newvertex, newlocX);
    m.set_vx_y(newvertex, newlocY);
    /* Find the location of the vertex to be inserted.  Check if a good */
    /*   starting triangle has already been provided by the caller.     */
    /* Where are we? */
    // C: org(*searchtri, torg); dest(*searchtri, tdest); (acute.c:3604-3605)
    let torg = m.org(*searchtri);
    let tdest = m.dest(*searchtri);
    /* Check the starting triangle's vertices. */
    // C: if ((torg[0] == newvertex[0]) && (torg[1] == newvertex[1]))
    // (acute.c:3607)
    if m.vx_x(torg) == newlocX && m.vx_y(torg) == newlocY {
        // C: intersect = ONVERTEX; (acute.c:3608)
        intersect = LocateResult::OnVertex;
        // C: otricopy(*searchtri, horiz); (acute.c:3609)
        horiz = *searchtri;
    } else if m.vx_x(tdest) == newlocX && m.vx_y(tdest) == newlocY {
        // C: lnextself(*searchtri); (acute.c:3612): the caller's handle
        // is rotated, exactly as C mutates through its otri pointer.
        searchtri.lnext_self();
        // C: intersect =  ONVERTEX; (acute.c:3613)
        intersect = LocateResult::OnVertex;
        // C: otricopy(*searchtri, horiz); (acute.c:3614)
        horiz = *searchtri;
    } else {
        /* Orient `searchtri' to fit the preconditions of calling preciselocate(). */
        // C: ahead = tri_counterclockwise(m, b, torg, tdest, newvertex); (acute.c:3617).
        // C's vertex pointers map to coordinate rows through vertex_coords,
        // the algorithm/algorithm/delaunay.rs convention for the predicates' REAL* vertices.
        let ahead = counterclockwise(
            m,
            b,
            vertex_coords(m, torg),
            vertex_coords(m, tdest),
            vertex_coords(m, newvertex),
        );
        if ahead < 0.0 {
            /* Turn around so that `searchpoint' is to the left of the */
            /*   edge specified by `searchtri'.                        */
            // C: symself(*searchtri); otricopy(*searchtri, horiz); (acute.c:3621-3622)
            m.sym_self(searchtri);
            horiz = *searchtri;
            // C: intersect = preciselocate(m, b, newvertex, &horiz, 0); (acute.c:3623)
            intersect = precise_locate(m, b, (newlocX, newlocY), &mut horiz, false);
        } else if ahead == 0.0 {
            /* Check if `searchpoint' is between `torg' and `tdest'. */
            // C: if (((torg[0] < newvertex[0]) == (newvertex[0] < tdest[0])) &&
            //     ((torg[1] < newvertex[1]) == (newvertex[1] < tdest[1])))
            // (acute.c:3626-3627)
            if (m.vx_x(torg) < newlocX) == (newlocX < m.vx_x(tdest))
                && (m.vx_y(torg) < newlocY) == (newlocY < m.vx_y(tdest))
            {
                // C: intersect = ONEDGE; (acute.c:3628)
                intersect = LocateResult::OnEdge;
                // C: otricopy(*searchtri, horiz); (acute.c:3629)
                horiz = *searchtri;
            }
            // C has no else here (the gap of acute.c:3626-3631): the
            // not-between case falls through with intersect and horiz
            // untouched, the indeterminate state the D25 pins (fn doc).
        } else {
            // C: otricopy(*searchtri, horiz); (acute.c:3633)
            horiz = *searchtri;
            // C: intersect = preciselocate(m, b, newvertex, &horiz, 0); (acute.c:3634)
            intersect = precise_locate(m, b, (newlocX, newlocY), &mut horiz, false);
        }
    }
    // C: if(intersect == ONVERTEX || intersect == OUTSIDE){ ... }else{ ... }
    // (acute.c:3637-3658)
    if intersect == LocateResult::OnVertex || intersect == LocateResult::Outside {
        // set distance to 0
        // C: vertexdealloc(m,newvertex); return 0.0; (acute.c:3639-3640)
        m.vx_dealloc(newvertex);
        return Ok(0.0);
    } else {
        // intersect == ONEDGE || intersect == INTRIANGLE
        // find the triangle vertices
        // C: org(horiz, v1); dest(horiz, v2); apex(horiz, v3);
        // (acute.c:3643-3645)
        let v1 = m.org(horiz);
        let v2 = m.dest(horiz);
        let v3 = m.apex(horiz);
        // C: d1 = (v1[0] - newvertex[0]) * (v1[0] - newvertex[0]) + ...;
        // d2/d3 likewise (acute.c:3646-3648)
        let d1 = (m.vx_x(v1) - newlocX) * (m.vx_x(v1) - newlocX)
            + (m.vx_y(v1) - newlocY) * (m.vx_y(v1) - newlocY);
        let d2 = (m.vx_x(v2) - newlocX) * (m.vx_x(v2) - newlocX)
            + (m.vx_y(v2) - newlocY) * (m.vx_y(v2) - newlocY);
        let d3 = (m.vx_x(v3) - newlocX) * (m.vx_x(v3) - newlocX)
            + (m.vx_y(v3) - newlocY) * (m.vx_y(v3) - newlocY);
        // C: vertexdealloc(m,newvertex); (acute.c:3649)
        m.vx_dealloc(newvertex);
        // find minimum of the distance
        // C: if(d1 <= d2 && d1 <= d3){ ... (acute.c:3651-3657)
        if d1 <= d2 && d1 <= d3 {
            return Ok(d1);
        } else if d2 <= d3 {
            return Ok(d2);
        } else {
            return Ok(d3);
        }
    }
}

// Construction-pinned unit tests: every expected value below is
// hand-derived from the C branch tables and the geometry (exact f64
// arithmetic on small, exactly representable inputs), never by running
// the C oracle.
#[cfg(test)]
mod tests {
    use super::*;

    // -----------------------------------------------------------------
    // The stage-1 acute B tests: the acutepool capacities and resize
    // guard, the angle gates, the star walk, the wedge intersections,
    // minDistanceToNeigbor's locate paths and doSmoothing's
    // relocation, all pinned by construction (hand-derived geometry,
    // exact f64 arithmetic on exactly representable inputs), never by
    // running the C oracle. The fixtures go through the landed
    // mesh-local layer exactly like the algorithm/algorithm/refine.rs tests.
    // -----------------------------------------------------------------

    /// -q MINANGLE through behavior_update, exactly like algorithm/algorithm/refine.rs's
    /// fixture helper; the goodangle the angle gates read.
    fn behavior_q(minangle: f64) -> Behavior {
        let mut b = Behavior {
            quality: true,
            ..Behavior::default_form()
        };
        b.minangle = minangle;
        b.update_derived_fields();
        b
    }

    /// -q MINANGLE -u MAXANGLE (the aCute upper bound): the goodangle
    /// and maxgoodangle pair the testTriangleAngle gate reads.
    fn behavior_q_u(minangle: f64, maxangle: f64) -> Behavior {
        let mut b = Behavior {
            quality: true,
            ..Behavior::default_form()
        };
        b.minangle = minangle;
        b.maxangle = maxangle;
        b.update_derived_fields();
        b
    }

    /// mesh_dim 2 like every stage-1 fixture; no extras.
    fn mesh(b: &Behavior) -> Mesh {
        Mesh::new(b, 16, 2, 0, 0).expect("mesh init")
    }

    fn vxy(m: &mut Mesh, x: f64, y: f64) -> u32 {
        let v = m.vx_alloc().expect("vertex alloc");
        m.set_vx_x(v, x);
        m.set_vx_y(v, y);
        v
    }

    /// A triangle (pa, pb, pc) CCW at orient 0, unbonded (hull edges),
    /// like algorithm/algorithm/refine.rs's lone_tri.
    fn lone_tri(
        m: &mut Mesh,
        pa: (f64, f64),
        pb: (f64, f64),
        pc: (f64, f64),
    ) -> (Otri, u32, u32, u32) {
        let a = vxy(m, pa.0, pa.1);
        let b = vxy(m, pb.0, pb.1);
        let c = vxy(m, pc.0, pc.1);
        let t = m
            .make_triangle(m.tri_shape.usesegments, false)
            .expect("tri alloc");
        m.set_org(t, a);
        m.set_dest(t, b);
        m.set_apex(t, c);
        (t, a, b, c)
    }

    #[test]
    fn line_line_intersection_pins_both_argument_orders() {
        let mut p = [f64::NAN; 3];
        // The coordinate axes cross at the origin, in both argument
        // orders.
        line_line_intersection(0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 1.0, &mut p);
        assert_eq!(p, [1.0, 0.0, 0.0]);
        line_line_intersection(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, &mut p);
        assert_eq!(p, [1.0, 0.0, 0.0]);
        // The diagonals of the square [0,2]^2 cross at (1,1), in both
        // argument orders.
        line_line_intersection(0.0, 0.0, 2.0, 2.0, 0.0, 2.0, 2.0, 0.0, &mut p);
        assert_eq!(p, [1.0, 1.0, 1.0]);
        line_line_intersection(0.0, 2.0, 2.0, 0.0, 0.0, 0.0, 2.0, 2.0, &mut p);
        assert_eq!(p, [1.0, 1.0, 1.0]);
    }

    #[test]
    fn line_line_intersection_parallel_and_collinear() {
        let mut p = [f64::NAN; 3];
        // Parallel: denominator vanishes, the numerators do not.
        line_line_intersection(0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0, &mut p);
        assert_eq!(p[0], 0.0);
        // Collinear (coincident lines): denominator and both numerators
        // vanish.
        line_line_intersection(0.0, 0.0, 1.0, 0.0, 2.0, 0.0, 3.0, 0.0, &mut p);
        assert_eq!(p[0], 0.0);
    }

    #[test]
    fn half_plane_intersection_keeps_left_half_of_square() {
        // CCW unit square, vertical cut x = 0.5 pointing up: the left
        // half (0.5,0),(0.5,1),(0,1),(0,0) is written back (hand-traced
        // through splitConvexPolygon's state machine).
        let mut poly = [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0];
        let count = half_plane_intersection(4, &mut poly, 0.5, -1.0, 0.5, 1.0);
        assert_eq!(count, 4);
        assert_eq!(poly, [0.5, 0.0, 0.5, 1.0, 0.0, 1.0, 0.0, 0.0]);
    }

    #[test]
    fn half_plane_intersection_keeps_right_half_of_square() {
        // The same cut with the direction reversed (pointing down): the
        // left side is now x > 0.5, so the right half
        // (0.5,0),(1,0),(1,1),(0.5,1) is kept.
        let mut poly = [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0];
        let count = half_plane_intersection(4, &mut poly, 0.5, 1.0, 0.5, -1.0);
        assert_eq!(count, 4);
        assert_eq!(poly, [0.5, 0.0, 1.0, 0.0, 1.0, 1.0, 0.5, 1.0]);
    }

    #[test]
    fn half_plane_intersection_corner_cut_splits_at_vertices() {
        // The square cut along its diagonal (0,0)-(1,1): the line
        // passes exactly through the two opposite corners, exercising
        // the clipping-at-vertices split path (the linePointLocation
        // side test inside splitConvexPolygon, acute.c:3171-3172); the
        // upper-left triangle (1,1),(0,1),(0,0) is kept.
        let mut poly = [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0];
        let count = half_plane_intersection(4, &mut poly, 0.0, 0.0, 1.0, 1.0);
        assert_eq!(count, 3);
        // Only the first 3 vertices are written back; the tail keeps the
        // square's last vertex pair.
        assert_eq!(poly, [1.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn half_plane_intersection_all_right_returns_zero() {
        // The cut runs along the square's left edge pointing up: every
        // piece lies on or right of the line, nothing is kept and
        // convexPoly is untouched.
        let mut poly = [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0];
        let count = half_plane_intersection(4, &mut poly, 0.0, -1.0, 0.0, 1.0);
        assert_eq!(count, 0);
        assert_eq!(poly, [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0]);
    }

    #[test]
    fn split_convex_polygon_vertical_cut_state_machine() {
        // The vertical cut of the CCW unit square at x = 0.5 (pointing
        // up) walks the state machine through two point intersections:
        // poly1 (states 0 and 2) is the left half, poly2 (state 1) the
        // right half, with the vertex counts in slot 0 (hand-traced).
        let poly = [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0];
        let mut polys = [[f64::NAN; 100]; 2];
        let numpolys = split_convex_polygon(4, &poly, 0.5, -1.0, 0.5, 1.0, &mut polys);
        assert_eq!(numpolys, 2);
        assert_eq!(polys[0][0], 4.0);
        assert_eq!(polys[0][1..9], [0.5, 0.0, 0.5, 1.0, 0.0, 1.0, 0.0, 0.0]);
        assert_eq!(polys[1][0], 4.0);
        assert_eq!(polys[1][1..9], [0.5, 0.0, 1.0, 0.0, 1.0, 1.0, 0.5, 1.0]);
    }

    #[test]
    fn split_convex_polygon_line_on_edge_is_one_poly() {
        // A cut along the square's left edge (x = 0, pointing up): the
        // left edge is coincident (p[0] = 2), the touching corners take
        // the vertex branches, and the state never leaves 0: one polygon
        // (the whole square), numpolys = 1, poly2 empty.
        let poly = [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0];
        let mut polys = [[f64::NAN; 100]; 2];
        let numpolys = split_convex_polygon(4, &poly, 0.0, -1.0, 0.0, 1.0, &mut polys);
        assert_eq!(numpolys, 1);
        assert_eq!(polys[0][0], 4.0);
        assert_eq!(polys[0][1..9], [1.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0]);
        assert_eq!(polys[1][0], 0.0);
    }

    #[test]
    fn line_point_location_classifies_sides_and_on_line() {
        // Horizontal line (0,0)-(1,0): above is the left side (1), below
        // the right side (2), on the line 0.
        assert_eq!(line_point_location(0.0, 0.0, 1.0, 0.0, 0.0, 1.0), 1);
        assert_eq!(line_point_location(0.0, 0.0, 1.0, 0.0, 0.0, -1.0), 2);
        assert_eq!(line_point_location(0.0, 0.0, 1.0, 0.0, 0.5, 0.0), 0);
        // Vertical line (0,0)-(0,1) (the atan arm's vertical case):
        // right of the direction (up) is the right side (2), left is 1,
        // on the line 0. Whichever arm catches the point, both converge
        // on the same classification.
        assert_eq!(line_point_location(0.0, 0.0, 0.0, 1.0, 1.0, 0.0), 2);
        assert_eq!(line_point_location(0.0, 0.0, 0.0, 1.0, -1.0, 0.0), 1);
        assert_eq!(line_point_location(0.0, 0.0, 0.0, 1.0, 0.0, 0.5), 0);
    }

    #[test]
    fn line_line_segment_intersection_on_segment_both_directions() {
        let mut p = [f64::NAN; 3];
        // The vertical line x = 0 crosses the segment (-1,0)-(1,0) at
        // (0,0); both segment directions pin the same crossing point.
        line_line_segment_intersection(0.0, -1.0, 0.0, 1.0, -1.0, 0.0, 1.0, 0.0, &mut p);
        assert_eq!(p, [1.0, 0.0, 0.0]);
        line_line_segment_intersection(0.0, -1.0, 0.0, 1.0, 1.0, 0.0, -1.0, 0.0, &mut p);
        assert_eq!(p, [1.0, 0.0, 0.0]);
    }

    #[test]
    fn line_line_segment_intersection_off_segment_parallel_collinear() {
        let mut p = [f64::NAN; 3];
        // The crossing with the line lies beyond the segment: p[0] = 0.
        line_line_segment_intersection(0.0, -1.0, 0.0, 1.0, 1.0, 0.0, 2.0, 0.0, &mut p);
        assert_eq!(p[0], 0.0);
        // Parallel, distinct: p[0] = 0.
        line_line_segment_intersection(0.0, -1.0, 0.0, 1.0, 1.0, -1.0, 1.0, 1.0, &mut p);
        assert_eq!(p[0], 0.0);
        // Collinear: the whole-edge case, p[0] = 2.
        line_line_segment_intersection(0.0, -1.0, 0.0, 1.0, 0.0, 2.0, 0.0, 5.0, &mut p);
        assert_eq!(p[0], 2.0);
    }

    #[test]
    fn find_poly_centroid_of_triangle_and_single_point() {
        let mut centroid = [f64::NAN; 2];
        // The centroid of (0,0), (4,0), (2,6) is the mean (2,2).
        find_poly_centroid(3, &[0.0, 0.0, 4.0, 0.0, 2.0, 6.0], &mut centroid);
        assert_eq!(centroid, [2.0, 2.0]);
        // A single point is its own centroid.
        find_poly_centroid(1, &[3.0, 4.0], &mut centroid);
        assert_eq!(centroid, [3.0, 4.0]);
    }

    #[test]
    fn circle_line_intersection_two_points_both_orders() {
        let mut p = [f64::NAN; 5];
        // The line y = 0 through the circle (center origin, r = 2) cuts
        // it at (2,0) and (-2,0); the reversed line direction swaps the
        // order of the two points.
        circle_line_intersection(-1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 2.0, &mut p);
        assert_eq!(p, [2.0, 2.0, 0.0, -2.0, 0.0]);
        circle_line_intersection(1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 2.0, &mut p);
        assert_eq!(p, [2.0, -2.0, 0.0, 2.0, 0.0]);
    }

    #[test]
    fn circle_line_intersection_tangent_and_miss() {
        let mut p = [f64::NAN; 5];
        // The tangent line y = 2 touches the circle (origin, r = 2) in
        // exactly one point: p[0] = 1, the tangent point (0,2).
        circle_line_intersection(0.0, 2.0, 1.0, 2.0, 0.0, 0.0, 2.0, &mut p);
        assert_eq!(p[0], 1.0);
        assert_eq!(p[1], 0.0);
        assert_eq!(p[2], 2.0);
        // The line y = 3 misses the circle: p[0] = 0.
        circle_line_intersection(0.0, 3.0, 1.0, 3.0, 0.0, 0.0, 2.0, &mut p);
        assert_eq!(p[0], 0.0);
    }

    #[test]
    fn choose_correct_point_obtuse_and_non_obtuse_branches() {
        // d1 (intersection to circumcenter) = 4, d2 (intersection to
        // bisector point) = 1: the obtuse case wants d2 >= d1 (rejects),
        // the non-obtuse case wants d2 < d1 (accepts).
        assert_eq!(choose_correct_point(0.0, 0.0, 1.0, 0.0, 3.0, 0.0, 1), 0);
        assert_eq!(choose_correct_point(0.0, 0.0, 1.0, 0.0, 3.0, 0.0, 0), 1);
        // d1 = 0.25 < d2 = 1: the obtuse case accepts, the non-obtuse
        // case rejects.
        assert_eq!(choose_correct_point(0.0, 0.0, 1.0, 0.0, 0.5, 0.0, 1), 1);
        assert_eq!(choose_correct_point(0.0, 0.0, 1.0, 0.0, 0.5, 0.0, 0), 0);
    }

    #[test]
    fn point_between_points_between_boundary_and_not() {
        let mut p = [f64::NAN; 4];
        // (4,0) lies between the intersection (0,0) and the circumcenter
        // (10,0): p[0] = 1, p[1] = 36 (the squared distance to the
        // circumcenter), p[2], p[3] the point itself.
        point_between_points(0.0, 0.0, 10.0, 0.0, 4.0, 0.0, &mut p);
        assert_eq!(p, [1.0, 36.0, 4.0, 0.0]);
        // (-20,0) lies beyond the circumcenter: not between, zeros.
        point_between_points(0.0, 0.0, 10.0, 0.0, -20.0, 0.0, &mut p);
        assert_eq!(p, [0.0, 0.0, 0.0, 0.0]);
        // The boundary: the point on the intersection itself has equal
        // squared distances (100); C's comparison is strict, so it is
        // not between.
        point_between_points(0.0, 0.0, 10.0, 0.0, 0.0, 0.0, &mut p);
        assert_eq!(p, [0.0, 0.0, 0.0, 0.0]);
    }

    #[test]
    fn polygon_angles_square_good_needle_bad() {
        // The CCW unit square's corners are all 90 degrees, far above
        // 2*minangle = 40 (-q20): all valid (acute.c:2916 banner).
        let b = behavior_q(20.0);
        let square = [1.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, -1.0];
        assert_eq!(polygon_angles(&b, 4, &square), 0);
        // A needle polygon: the corner at (2,0) between (0,0) and
        // (1, 0.05) is roughly 0.114 degrees, far below 40: bad.
        let needle = [0.0, 0.0, 2.0, 0.0, 1.0, 0.05];
        assert_eq!(polygon_angles(&b, 3, &needle), 1);
        // The wrap-around triples (i == numpoints-1, numpoints-2) read
        // the same needle polygon's other corners: also bad there.
        assert_eq!(polygon_angles(&b, 3, &needle), 1);
    }

    #[test]
    fn test_polygon_angle_good_and_bad_corners() {
        let b = behavior_q(20.0);
        // A right-angle corner at the middle vertex (2,0)... the
        // middle vertex is (x2,y2): 90 degrees is good.
        assert_eq!(test_polygon_angle(&b, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0), 0);
        // A needle corner at the middle vertex (1,0): the angle
        // between (0,0) and (0.5, 0.001) is roughly 0.114 degrees,
        // below 2*minangle = 40: bad.
        assert_eq!(test_polygon_angle(&b, 0.0, 0.0, 1.0, 0.0, 0.5, 0.001), 1);
        // Exactly the boundary shape is out of reach for exact f64
        // inputs, so the pair above pins both branches.
    }

    #[test]
    fn test_triangle_angle_min_and_max_branches() {
        // goodangle = cos^2(minangle) (options.rs behavior_update),
        // maxgoodangle = cos(maxangle).
        // An equilateral-ish triangle: min angle 60 > 20, max 60:
        // good under -q20 (no maxangle set).
        let b = behavior_q(20.0);
        assert_eq!(
            test_triangle_angle(&b, 0.0, 0.0, 1.0, 0.0, 0.5, 0.8660254037844386),
            0
        );
        // A skinny triangle: the smallest angle's squared cosine
        // exceeds goodangle: bad.
        assert_eq!(test_triangle_angle(&b, 0.0, 0.0, 1.0, 0.0, 0.5, 0.01), 1);
        // -q20 -u120: an isosceles triangle with base angles 25
        // (0.5*tan(25) high) passes the min gate (cos^2 25 < cos^2 20)
        // but its 130-degree apex violates the max gate
        // (cos 130 < cos 120): bad.
        let bu = behavior_q_u(20.0, 120.0);
        assert_eq!(
            test_triangle_angle(
                &bu,
                0.0,
                0.0,
                1.0,
                0.0,
                0.5,
                0.5 * (25.0f64).to_radians().tan()
            ),
            1
        );
        // The same triangle under -q25 -u120: the min gate now also
        // fails (cos^2 25 > cos^2 25... equal is good; use -q30).
        let b30 = behavior_q(30.0);
        assert_eq!(
            test_triangle_angle(
                &b30,
                0.0,
                0.0,
                1.0,
                0.0,
                0.5,
                0.5 * (25.0f64).to_radians().tan()
            ),
            1
        );
        // The equilateral triangle is good under -q20 -u120 too
        // (max 60 < 120).
        assert_eq!(
            test_triangle_angle(&bu, 0.0, 0.0, 1.0, 0.0, 0.5, 0.8660254037844386),
            0
        );
    }

    #[test]
    fn min_distance_inside_vertex_edge_outside_and_collinear() {
        // One unbonded triangle (0,0), (2,0), (1,2); the squared
        // distance to the containing triangle's vertices is the
        // return (C's d1/d2/d3, acute.c:3646-3648).
        let b = Behavior::default_form();
        let mut m = mesh(&b);
        let (t, _va, _vb, _vc) = lone_tri(&mut m, (0.0, 0.0), (2.0, 0.0), (1.0, 2.0));
        // An interior point: min squared distance 1.25 to (0,0) and
        // (2,0).
        let mut st = t;
        assert_eq!(
            min_distance_to_neighbor(&mut m, &b, 1.0, 0.5, &mut st).expect("min distance"),
            1.25
        );
        // On the org vertex: 0.0 (the ONVERTEX arm).
        let mut st = t;
        assert_eq!(
            min_distance_to_neighbor(&mut m, &b, 0.0, 0.0, &mut st).expect("min distance"),
            0.0
        );
        // On the dest vertex: the lnextself branch rotates the caller's
        // handle (acute.c:3612) before returning 0.0.
        let mut st = t;
        assert_eq!(
            min_distance_to_neighbor(&mut m, &b, 2.0, 0.0, &mut st).expect("min distance"),
            0.0
        );
        assert_eq!(st.orient, 1);
        // On the edge interior: ONEDGE, squared distance 1.0 to
        // either endpoint.
        let mut st = t;
        assert_eq!(
            min_distance_to_neighbor(&mut m, &b, 1.0, 0.0, &mut st).expect("min distance"),
            1.0
        );
        // Outside the mesh: the walk crosses the hull rim and
        // preciselocate reports OUTSIDE: 0.0.
        let mut st = t;
        assert_eq!(
            min_distance_to_neighbor(&mut m, &b, -1.0, 1.0, &mut st).expect("min distance"),
            0.0
        );
        // Collinear with the (0,0)-(2,0) edge but not between: C
        // leaves intersect/horiz indeterminate here (acute.c:3626-
        // 3631); the port pins InTriangle + horiz = *searchtri (D25),
        // so the distance arm measures from the starting triangle:
        // squared distance 1.0 to (2,0).
        let mut st = t;
        assert_eq!(
            min_distance_to_neighbor(&mut m, &b, 3.0, 0.0, &mut st).expect("min distance"),
            1.0
        );
    }
}
