use std::f64::consts::PI; // C: #define PI (triangle_config.h:159)

use crate::acute::geometry::{
    find_poly_centroid, half_plane_intersection, line_line_intersection, test_triangle_angle,
};
use crate::acute::pool::{acute_pool_resize, AcutePool};
use crate::options::Behavior;

/// C: getWedgeIntersectionWithoutMaxAngle (acute.c:2250-2482; banner at
/// acute.c:2243-2249: "Given the triangulation, list of points and
/// number of points on the star, returns a new location for the point
/// according to surrounding points; returns 1 if new location found,
/// 0 otherwise; this version uses intersection of wedges to find the
/// new location"). Intersects the star's petal wedges (eight wedge
/// lines per star point: the two min-angle lines and six petal-chord
/// lines, acute.c:2339-2384) into a feasible region and writes its
/// centroid into newloc. C's mesh* m parameter carries only the acute
/// pool here (the resize of acute.c:2276 and the buffer pulls of
/// acute.c:2278-2282); the mirror passes the pool (D23) and pulls the
/// five scratch buffers through AcutePool::wedge_scratch where C
/// takes its local pointers. C's fixedarea arm is entirely commented
/// out (the testTriangleAngleArea block, acute.c:2451-2464): a
/// fixedarea run falls through to the final return 0, and the mirror
/// keeps that quirk.
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:2250)
#[allow(clippy::needless_late_init)]
// C-parity: C's declaration
// blocks (acute.c:2252-2274) keep the declaration-then-assignment
// shape
#[allow(clippy::float_cmp)] // C-parity: b->goodangle == 1.0 verbatim
                            // (acute.c:2292) and the p1[0] == 1.0 intersection flag test
                            // (acute.c:2394)
pub(crate) fn get_wedge_intersection_without_max_angle(
    p: &mut AcutePool,
    b: &Behavior,
    numpoints: i32,
    points: &[f64],
    newloc: &mut [f64],
) -> i32 {
    // C's declaration block (acute.c:2252-2274). The REAL locals keep
    // C's declaration-then-assignment shape; the loop-carried scratch
    // picks the deterministic zero superset of C's indeterminate
    // state (D24).
    let mut x0: f64;
    let mut y0: f64;
    let mut x1: f64;
    let mut y1: f64;
    let mut x2: f64;
    let mut y2: f64;
    let mut x01: f64;
    let mut y01: f64;
    let mut d01: f64;
    let mut xmid: f64;
    let mut ymid: f64;
    let mut dist: f64;
    let mut x3: f64;
    let mut y3: f64;
    let mut x_1: f64;
    let mut y_1: f64;
    let mut x_2: f64;
    let mut y_2: f64;
    let mut x_3: f64;
    let mut y_3: f64;
    let mut x_4: f64;
    let mut y_4: f64;
    let mut tempx: f64;
    let mut tempy: f64;
    let alpha: f64;
    // C: REAL p1[3]; (acute.c:2268): zero-init (D24); lineLineIntersection
    // writes it before the reads of the i == 0 block.
    let mut p1 = [0.0f64; 3];
    // C: int numpolypoints; (acute.c:2269): zero-init (D24); the
    // halfplane loops below write it before the centroid read (the
    // numpoints != 0 guard dominates them).
    let mut numpolypoints = 0;

    // C: int i, j; int s, flag, count, num; (acute.c:2271, 2272)
    let mut i: i32;
    let s: i32;
    let mut flag: i32;
    let mut count: i32;
    let mut num: i32;

    let petalcenterconstant: f64;
    let petalradiusconstant: f64;

    // C: acutepool_resize(numpoints, m->acute_mem); (acute.c:2276)
    acute_pool_resize(numpoints, p);

    // C: petalx = m->acute_mem->petalx; ... initialConvexPoly =
    // m->acute_mem->initialpoly; (acute.c:2278-2282): the disjoint
    // borrows of the pull (D23).
    let (petalx, petaly, petalr, wedges, initialConvexPoly) = p.wedge_scratch();

    // C: x0 = points[2*numpoints-4]; ... y1 = points[2*numpoints-1];
    // (acute.c:2284-2287)
    x0 = points[(2 * numpoints - 4) as usize];
    y0 = points[(2 * numpoints - 3) as usize];
    x1 = points[(2 * numpoints - 2) as usize];
    y1 = points[(2 * numpoints - 1) as usize];

    // minimum angle
    // C: alpha = b->minangle*PI/180.0; (acute.c:2290)
    alpha = b.minangle * PI / 180.0;
    // initialize the constants
    // C: if (b->goodangle == 1.0) { ... } else { ... } (acute.c:2292-2298)
    if b.goodangle == 1.0 {
        petalcenterconstant = 0.0;
        petalradiusconstant = 0.0;
    } else {
        petalcenterconstant = 0.5 / (b.minangle * PI / 180.0).tan();
        petalradiusconstant = 0.5 / (b.minangle * PI / 180.0).sin();
    }
    // C: for(i = 0; i < numpoints*2; i= i+2){ (acute.c:2299)
    for i in (0..numpoints * 2).step_by(2) {
        // go to the next point
        x2 = points[i as usize];
        y2 = points[i as usize + 1];

        x01 = x1 - x0;
        y01 = y1 - y0;
        d01 = (x01 * x01 + y01 * y01).sqrt();
        // find the petal of each edge 01;
        petalx[(i / 2) as usize] = x0 + 0.5 * x01 - petalcenterconstant * y01;
        petaly[(i / 2) as usize] = y0 + 0.5 * y01 + petalcenterconstant * x01;
        petalr[(i / 2) as usize] = petalradiusconstant * d01;
        petalx[(numpoints + i / 2) as usize] = petalx[(i / 2) as usize];
        petaly[(numpoints + i / 2) as usize] = petaly[(i / 2) as usize];
        petalr[(numpoints + i / 2) as usize] = petalr[(i / 2) as usize];

        // FIRST FIND THE HALF-PLANE POINTS FOR EACH PETAL
        xmid = (x0 + x1) / 2.0; // mid point of pq
        ymid = (y0 + y1) / 2.0;

        // distance between xmid and petal center
        dist = ((petalx[(i / 2) as usize] - xmid) * (petalx[(i / 2) as usize] - xmid)
            + (petaly[(i / 2) as usize] - ymid) * (petaly[(i / 2) as usize] - ymid))
            .sqrt();
        // find the unit vector goes from mid point to petal center
        // C: ux = ...; uy = ...; (acute.c:2329-2330) are the live stores
        // (read immediately below); the later re-stores of the LINE#1,
        // LINE#2 and petal-vector comment blocks (acute.c:2341-2342,
        // 2352-2353, 2362-2363) are dead and dropped (D24).
        let ux = (petalx[(i / 2) as usize] - xmid) / dist;
        let uy = (petaly[(i / 2) as usize] - ymid) / dist;
        // find the third point other than p and q
        x3 = petalx[(i / 2) as usize] + ux * petalr[(i / 2) as usize];
        y3 = petaly[(i / 2) as usize] + uy * petalr[(i / 2) as usize];
        // FIND THE LINE POINTS BY THE ROTATION MATRIX
        // cw rotation matrix [cosX sinX; -sinX cosX]
        // cw rotation about (x,y) [ux*cosX + uy*sinX + x - x*cosX - y*sinX; -ux*sinX + uy*cosX + y + x*sinX - y*cosX]
        // ccw rotation matrix [cosX -sinX; sinX cosX]
        // ccw rotation about (x,y) [ux*cosX - uy*sinX + x - x*cosX + y*sinX; ux*sinX + uy*cosX + y - x*sinX - y*cosX]
        // LINE #1: (x1,y1) & (x_1,y_1)
        // rotate the vector around p = (x0,y0) in ccw by alpha degrees
        x_1 = x1 * alpha.cos() - y1 * alpha.sin() + x0 - x0 * alpha.cos() + y0 * alpha.sin();
        y_1 = x1 * alpha.sin() + y1 * alpha.cos() + y0 - x0 * alpha.sin() - y0 * alpha.cos();
        // add these to wedges list as lines in order
        wedges[(i * 16) as usize] = x0;
        wedges[(i * 16 + 1) as usize] = y0;
        wedges[(i * 16 + 2) as usize] = x_1;
        wedges[(i * 16 + 3) as usize] = y_1;
        // LINE #2: (x2,y2) & (x_2,y_2)
        // rotate the vector around q = (x1,y1) in cw by alpha degrees
        x_2 = x0 * alpha.cos() + y0 * alpha.sin() + x1 - x1 * alpha.cos() - y1 * alpha.sin();
        y_2 = -x0 * alpha.sin() + y0 * alpha.cos() + y1 + x1 * alpha.sin() - y1 * alpha.cos();
        // add these to wedges list as lines in order
        wedges[(i * 16 + 4) as usize] = x_2;
        wedges[(i * 16 + 5) as usize] = y_2;
        wedges[(i * 16 + 6) as usize] = x1;
        wedges[(i * 16 + 7) as usize] = y1;
        // vector from (petalx, petaly) to (x3,y3)
        // C: ux = x3 - petalx[i/2]; uy = y3 - petaly[i/2]; (acute.c:2362-
        // 2363) are dead stores and dropped (D24); the live part is
        // the tempx/tempy reset below.
        tempx = x3;
        tempy = y3;
        // LINE #3, #4, #5: (x3,y3) & (x_3,y_3)
        for j in 1..4 {
            // rotate the vector around (petalx,petaly) in cw by (60 - alpha)*j degrees
            x_3 = x3 * ((PI / 3.0 - alpha) * j as f64).cos()
                + y3 * ((PI / 3.0 - alpha) * j as f64).sin()
                + petalx[(i / 2) as usize]
                - petalx[(i / 2) as usize] * ((PI / 3.0 - alpha) * j as f64).cos()
                - petaly[(i / 2) as usize] * ((PI / 3.0 - alpha) * j as f64).sin();
            y_3 = -x3 * ((PI / 3.0 - alpha) * j as f64).sin()
                + y3 * ((PI / 3.0 - alpha) * j as f64).cos()
                + petaly[(i / 2) as usize]
                + petalx[(i / 2) as usize] * ((PI / 3.0 - alpha) * j as f64).sin()
                - petaly[(i / 2) as usize] * ((PI / 3.0 - alpha) * j as f64).cos();
            // add these to wedges list as lines in order
            wedges[(i * 16 + 8 + 4 * (j - 1)) as usize] = x_3;
            wedges[(i * 16 + 9 + 4 * (j - 1)) as usize] = y_3;
            wedges[(i * 16 + 10 + 4 * (j - 1)) as usize] = tempx;
            wedges[(i * 16 + 11 + 4 * (j - 1)) as usize] = tempy;
            tempx = x_3;
            tempy = y_3;
        }
        tempx = x3;
        tempy = y3;
        // LINE #6, #7, #8: (x3,y3) & (x_4,y_4)
        for j in 1..4 {
            // rotate the vector around (petalx,petaly) in ccw by (60 - alpha)*j degrees
            x_4 = x3 * ((PI / 3.0 - alpha) * j as f64).cos()
                - y3 * ((PI / 3.0 - alpha) * j as f64).sin()
                + petalx[(i / 2) as usize]
                - petalx[(i / 2) as usize] * ((PI / 3.0 - alpha) * j as f64).cos()
                + petaly[(i / 2) as usize] * ((PI / 3.0 - alpha) * j as f64).sin();
            y_4 = x3 * ((PI / 3.0 - alpha) * j as f64).sin()
                + y3 * ((PI / 3.0 - alpha) * j as f64).cos()
                + petaly[(i / 2) as usize]
                - petalx[(i / 2) as usize] * ((PI / 3.0 - alpha) * j as f64).sin()
                - petaly[(i / 2) as usize] * ((PI / 3.0 - alpha) * j as f64).cos();
            // add these to wedges list as lines in order
            wedges[(i * 16 + 20 + 4 * (j - 1)) as usize] = tempx;
            wedges[(i * 16 + 21 + 4 * (j - 1)) as usize] = tempy;
            wedges[(i * 16 + 22 + 4 * (j - 1)) as usize] = x_4;
            wedges[(i * 16 + 23 + 4 * (j - 1)) as usize] = y_4;
            tempx = x_4;
            tempy = y_4;
        }

        // IF IT IS THE FIRST ONE, FIND THE CONVEX POLYGON
        if i == 0 {
            // line1 & line2: p1
            // C: lineLineIntersection(x0, y0, x_1, y_1, x1, y1, x_2, y_2, p1);
            // (acute.c:2393)
            line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_2, y_2, &mut p1);
            if p1[0] == 1.0 {
                // #0
                initialConvexPoly[0] = p1[1];
                initialConvexPoly[1] = p1[2];
                // #1
                initialConvexPoly[2] = wedges[(i * 16 + 16) as usize];
                initialConvexPoly[3] = wedges[(i * 16 + 17) as usize];
                // #2
                initialConvexPoly[4] = wedges[(i * 16 + 12) as usize];
                initialConvexPoly[5] = wedges[(i * 16 + 13) as usize];
                // #3
                initialConvexPoly[6] = wedges[(i * 16 + 8) as usize];
                initialConvexPoly[7] = wedges[(i * 16 + 9) as usize];
                // #4
                initialConvexPoly[8] = x3;
                initialConvexPoly[9] = y3;
                // #5
                initialConvexPoly[10] = wedges[(i * 16 + 22) as usize];
                initialConvexPoly[11] = wedges[(i * 16 + 23) as usize];
                // #6
                initialConvexPoly[12] = wedges[(i * 16 + 26) as usize];
                initialConvexPoly[13] = wedges[(i * 16 + 27) as usize];
                // #7
                initialConvexPoly[14] = wedges[(i * 16 + 30) as usize];
                initialConvexPoly[15] = wedges[(i * 16 + 31) as usize];
            }
        }

        x0 = x1;
        y0 = y1;
        x1 = x2;
        y1 = y2;
    }

    // HALF PLANE INTERSECTION: START SPLITTING THE INITIAL POLYGON TO FIND FEASIBLE REGION
    if numpoints != 0 {
        // first intersect the opposite located ones
        s = (numpoints - 1) / 2 + 1;
        flag = 0;
        count = 0;
        i = 1;
        num = 8;
        for j in (0..32).step_by(4) {
            numpolypoints = half_plane_intersection(
                num,
                initialConvexPoly,
                wedges[(32 * s + j) as usize],
                wedges[(32 * s + 1 + j) as usize],
                wedges[(32 * s + 2 + j) as usize],
                wedges[(32 * s + 3 + j) as usize],
            );
            if numpolypoints == 0 {
                return 0;
            } else {
                num = numpolypoints;
            }
        }
        count += 1;
        while count < numpoints - 1 {
            for j in (0..32).step_by(4) {
                numpolypoints = half_plane_intersection(
                    num,
                    initialConvexPoly,
                    wedges[(32 * (i + s * flag) + j) as usize],
                    wedges[(32 * (i + s * flag) + 1 + j) as usize],
                    wedges[(32 * (i + s * flag) + 2 + j) as usize],
                    wedges[(32 * (i + s * flag) + 3 + j) as usize],
                );
                if numpolypoints == 0 {
                    return 0;
                } else {
                    num = numpolypoints;
                }
            }
            i += flag;
            flag = (flag + 1) % 2;
            count += 1;
        }
        // IF THERE IS A FEASIBLE INTERSECTION POLYGON, FIND ITS CENTROID AS THE NEW LOCATION
        find_poly_centroid(numpolypoints, initialConvexPoly, newloc);

        if b.fixedarea {
            // C's fixedarea arm is entirely commented out (the
            // testTriangleAngleArea block, acute.c:2451-2464): the
            // fall-through to the final return 0 mirrors C.
        } else {
            return 1;
        }
    }

    // freeing done by acute memory pool (acute.c:2475-2479)
    0
}

/// C: getWedgeIntersectionWithMaxAngle (acute.c:2490-2912; banner at
/// acute.c:2483-2489, shared with the Without variant). The max-angle
/// version of the wedge intersection: ten wedge lines per star point
/// (the two min-angle lines, the max-angle lines of acute.c:2656-2688
/// and up to eight petal-chord lines whose count and spacing follow
/// the petal-center angle alpha = 2*maxangle + minangle - 180
/// (acute.c:2617-2643)), then - when a maximum angle is set - a
/// testTriangleAngle scan of the candidate against every star edge
/// (acute.c:2846-2859) followed by the weighted-alternative loop of
/// acute.c:2862-2893. C's mesh* m parameter carries only the acute
/// pool here (the resize of acute.c:2522 and the buffer pulls of
/// acute.c:2524-2528); the mirror passes the pool (D23).
#[allow(non_snake_case)] // C-parity: the C name verbatim (acute.c:2490)
#[allow(clippy::needless_late_init)]
// C-parity: C's declaration
// blocks (acute.c:2492-2520) keep the declaration-then-assignment
// shape
#[allow(clippy::float_cmp)]
// C-parity: the == 1.0 intersection flag
// tests verbatim (acute.c:2700, 2716, 2736, 2761) and b->goodangle ==
// 1.0 (acute.c:2538)
#[allow(clippy::if_same_then_else)] // C-parity: the skip chain's
// identical continue arms verbatim (acute.c:2802-2807, 2823-2828)
#[allow(clippy::assign_op_pattern)] // C-parity: the newloc stores keep
                                    // C's x = x + y shape verbatim (acute.c:2870-2876)
pub(crate) fn get_wedge_intersection_with_max_angle(
    p: &mut AcutePool,
    b: &Behavior,
    numpoints: i32,
    points: &[f64],
    newloc: &mut [f64],
) -> i32 {
    // C's declaration block (acute.c:2492-2520); same D24 discipline
    // as the Without variant. Additionally: C's initializers
    // `REAL line345 = 4.0, line789 = 4.0;` (acute.c:2512) are dead
    // stores (every branch of the how-many-points tree overwrites
    // both before any read) and are dropped (D24).
    let mut x0: f64;
    let mut y0: f64;
    let mut x1: f64;
    let mut y1: f64;
    let mut x2: f64;
    let mut y2: f64;
    let mut x01: f64;
    let mut y01: f64;
    let mut d01: f64;
    let mut xmid: f64;
    let mut ymid: f64;
    let mut dist: f64;
    let mut x3: f64;
    let mut y3: f64;
    let mut x_1: f64;
    let mut y_1: f64;
    let mut x_2: f64;
    let mut y_2: f64;
    let mut x_3: f64;
    let mut y_3: f64;
    let mut x_4: f64;
    let mut y_4: f64;
    let mut tempx: f64;
    let mut tempy: f64;
    let mut x_5: f64;
    let mut y_5: f64;
    let mut x_6: f64;
    let mut y_6: f64;
    let mut alpha: f64;
    // C: REAL p1[3], p2[3], p3[3], p4[3]; (acute.c:2509): zero-init
    // (D24); the lineLineIntersection calls write them before the
    // reads of the i == 0 switch.
    let mut p1 = [0.0f64; 3];
    let mut p2 = [0.0f64; 3];
    let mut p3 = [0.0f64; 3];
    let mut p4 = [0.0f64; 3];
    // C: int numpolypoints; (acute.c:2510): zero-init (D24), same
    // guard domination as in the Without variant.
    let mut numpolypoints = 0;
    // C: int howManyPoints; (acute.c:2511): keeps the number of points
    // used for representing the wedge. Zero-init (D24): the star loop
    // writes it before the tail's read (the numpoints != 0 guard
    // dominates both).
    let mut howManyPoints = 0;
    // flag keeping which line to skip or construct (acute.c:2512); the
    // dead = 4.0 initializers are dropped (D24).
    let mut line345: f64;
    let mut line789: f64;
    // C: int numBadTriangle; (acute.c:2514)
    let mut numBadTriangle: i32;
    // C: int i, j, k; int s, flag, count, num; int e, n;
    // REAL weight; (acute.c:2515-2518)
    let mut i: i32;
    let s: i32;
    let mut flag: i32;
    let mut count: i32;
    let mut num: i32;
    // C's int e (acute.c:2517) is dropped: the weighted-alternative
    // loop produces its own binding (for e, acute.c:2865), so the
    // declaration is a dead store (D24).
    let n: i32;
    let mut weight: f64;

    let petalcenterconstant: f64;
    let petalradiusconstant: f64;

    // C: acutepool_resize(numpoints, m->acute_mem); (acute.c:2522)
    acute_pool_resize(numpoints, p);

    // C: petalx = m->acute_mem->petalx; ... initialConvexPoly =
    // m->acute_mem->initialpoly; (acute.c:2524-2528)
    let (petalx, petaly, petalr, wedges, initialConvexPoly) = p.wedge_scratch();

    // C: x0 = points[2*numpoints-4]; ... (acute.c:2530-2533)
    x0 = points[(2 * numpoints - 4) as usize];
    y0 = points[(2 * numpoints - 3) as usize];
    x1 = points[(2 * numpoints - 2) as usize];
    y1 = points[(2 * numpoints - 1) as usize];

    // minimum angle
    // C: alpha = b->minangle*PI/180.0; (acute.c:2536) is a dead
    // store (reassigned at acute.c:2547 inside the petal loop
    // before any read) and is dropped (D24).
    // initialize the constants
    // C: if (b->goodangle == 1.0) { ... } else { ... } (acute.c:2538-2544)
    if b.goodangle == 1.0 {
        petalcenterconstant = 0.0;
        petalradiusconstant = 0.0;
    } else {
        petalcenterconstant = 0.5 / (b.minangle * PI / 180.0).tan();
        petalradiusconstant = 0.5 / (b.minangle * PI / 180.0).sin();
    }
    // C: for(i = 0; i < numpoints*2; i= i+2){ (acute.c:2545)
    for i in (0..numpoints * 2).step_by(2) {
        // minimum angle
        // C: alpha = b->minangle*PI/180.0; (acute.c:2547)
        alpha = b.minangle * PI / 180.0;
        // go to the next point
        x2 = points[i as usize];
        y2 = points[i as usize + 1];

        x01 = x1 - x0;
        y01 = y1 - y0;
        d01 = (x01 * x01 + y01 * y01).sqrt();
        // find the petal of each edge 01;
        petalx[(i / 2) as usize] = x0 + 0.5 * x01 - petalcenterconstant * y01;
        petaly[(i / 2) as usize] = y0 + 0.5 * y01 + petalcenterconstant * x01;
        petalr[(i / 2) as usize] = petalradiusconstant * d01;
        petalx[(numpoints + i / 2) as usize] = petalx[(i / 2) as usize];
        petaly[(numpoints + i / 2) as usize] = petaly[(i / 2) as usize];
        petalr[(numpoints + i / 2) as usize] = petalr[(i / 2) as usize];

        // FIRST FIND THE HALF-PLANE POINTS FOR EACH PETAL
        xmid = (x0 + x1) / 2.0; // mid point of pq
        ymid = (y0 + y1) / 2.0;

        // distance between xmid and petal center
        dist = ((petalx[(i / 2) as usize] - xmid) * (petalx[(i / 2) as usize] - xmid)
            + (petaly[(i / 2) as usize] - ymid) * (petaly[(i / 2) as usize] - ymid))
            .sqrt();
        // find the unit vector goes from mid point to petal center
        // C: ux = ...; uy = ...; (acute.c:2580-2581) are the live stores
        // (read immediately below); the later re-stores of the LINE#1,
        // LINE#2, petal-vector, LINE#6 and LINE#10 comment blocks
        // (acute.c:2592-2593, 2603-2604, 2622-2623, 2658-2659,
        // 2682-2683) are dead and dropped (D24).
        let ux = (petalx[(i / 2) as usize] - xmid) / dist;
        let uy = (petaly[(i / 2) as usize] - ymid) / dist;
        // find the third point other than p and q
        x3 = petalx[(i / 2) as usize] + ux * petalr[(i / 2) as usize];
        y3 = petaly[(i / 2) as usize] + uy * petalr[(i / 2) as usize];
        // FIND THE LINE POINTS BY THE ROTATION MATRIX
        // cw rotation matrix [cosX sinX; -sinX cosX]
        // cw rotation about (x,y) [ux*cosX + uy*sinX + x - x*cosX - y*sinX; -ux*sinX + uy*cosX + y + x*sinX - y*cosX]
        // ccw rotation matrix [cosX -sinX; sinX cosX]
        // ccw rotation about (x,y) [ux*cosX - uy*sinX + x - x*cosX + y*sinX; ux*sinX + uy*cosX + y - x*sinX - y*cosX]
        // LINE #1: (x1,y1) & (x_1,y_1)
        // rotate the vector around p = (x0,y0) in ccw by alpha degrees
        x_1 = x1 * alpha.cos() - y1 * alpha.sin() + x0 - x0 * alpha.cos() + y0 * alpha.sin();
        y_1 = x1 * alpha.sin() + y1 * alpha.cos() + y0 - x0 * alpha.sin() - y0 * alpha.cos();
        // add these to wedges list as lines in order
        wedges[(i * 20) as usize] = x0;
        wedges[(i * 20 + 1) as usize] = y0;
        wedges[(i * 20 + 2) as usize] = x_1;
        wedges[(i * 20 + 3) as usize] = y_1;
        // LINE #2: (x2,y2) & (x_2,y_2)
        // rotate the vector around q = (x1,y1) in cw by alpha degrees
        x_2 = x0 * alpha.cos() + y0 * alpha.sin() + x1 - x1 * alpha.cos() - y1 * alpha.sin();
        y_2 = -x0 * alpha.sin() + y0 * alpha.cos() + y1 + x1 * alpha.sin() - y1 * alpha.cos();
        // add these to wedges list as lines in order
        wedges[(i * 20 + 4) as usize] = x_2;
        wedges[(i * 20 + 5) as usize] = y_2;
        wedges[(i * 20 + 6) as usize] = x1;
        wedges[(i * 20 + 7) as usize] = y1;
        // vector from (petalx, petaly) to (x3,y3)
        // C's ux/uy stores here (acute.c:2622-2623) are dead and
        // dropped (D24); the live part is the tempx/tempy reset.
        tempx = x3;
        tempy = y3;

        // DETERMINE HOW MANY POINTS TO USE ACCORDING TO THE MINANGLE-MAXANGLE COMBINATION
        // petal center angle
        // C: alpha = (2.0*b->maxangle + b->minangle - 180.0); (acute.c:2617)
        alpha = 2.0 * b.maxangle + b.minangle - 180.0;
        if alpha <= 0.0 {
            // when only angle lines needed
            // 4 point case
            howManyPoints = 4;
            line345 = 1.0;
            line789 = 1.0;
        } else if alpha <= 5.0 {
            // when only angle lines plus two other lines are needed
            // 6 point case
            howManyPoints = 6;
            line345 = 2.0;
            line789 = 2.0;
        } else if alpha <= 10.0 {
            // when we need more lines
            // 8 point case
            howManyPoints = 8;
            line345 = 3.0;
            line789 = 3.0;
        } else {
            // when we have a big wedge
            // 10 point case
            howManyPoints = 10;
            line345 = 4.0;
            line789 = 4.0;
        }
        // C: alpha = alpha*PI/180.0; (acute.c:2643)
        alpha = alpha * PI / 180.0;
        // LINE #3, #4, #5: (x3,y3) & (x_3,y_3)
        // C: for(j = 1; j < line345; j++){ if(line345 == 1)
        // continue; ... } (acute.c:2645-2647): j is int, line345 REAL;
        // C's continue jumps to the for increment. The continue arm is
        // unreachable (the guard j < line345 fails when line345 == 1).
        let mut j = 1;
        while (j as f64) < line345 {
            if line345 == 1.0 {
                j += 1;
                continue;
            }
            // rotate the vector around (petalx,petaly) in cw by (alpha/3.0)*j degrees
            // (C's comment says (alpha/3.0)*j; C's code uses
            // (alpha/(line345-1.0))*j, acute.c:2649-2650, and the
            // mirror follows the code)
            x_3 = x3 * ((alpha / (line345 - 1.0)) * j as f64).cos()
                + y3 * ((alpha / (line345 - 1.0)) * j as f64).sin()
                + petalx[(i / 2) as usize]
                - petalx[(i / 2) as usize] * ((alpha / (line345 - 1.0)) * j as f64).cos()
                - petaly[(i / 2) as usize] * ((alpha / (line345 - 1.0)) * j as f64).sin();
            y_3 = -x3 * ((alpha / (line345 - 1.0)) * j as f64).sin()
                + y3 * ((alpha / (line345 - 1.0)) * j as f64).cos()
                + petaly[(i / 2) as usize]
                + petalx[(i / 2) as usize] * ((alpha / (line345 - 1.0)) * j as f64).sin()
                - petaly[(i / 2) as usize] * ((alpha / (line345 - 1.0)) * j as f64).cos();
            // add these to wedges list as lines in order
            wedges[(i * 20 + 8 + 4 * (j - 1)) as usize] = x_3;
            wedges[(i * 20 + 9 + 4 * (j - 1)) as usize] = y_3;
            wedges[(i * 20 + 10 + 4 * (j - 1)) as usize] = tempx;
            wedges[(i * 20 + 11 + 4 * (j - 1)) as usize] = tempy;
            tempx = x_3;
            tempy = y_3;
            j += 1;
        }
        // LINE #6: (x2,y2) & (x_3,y_3)
        // vector from q to p (C's ux/uy stores, acute.c:2658-2659, are
        // dead and dropped, D24)
        // rotate the vector around q = (x1,y1) in cw by alpha degrees
        // (C rotates by b->maxangle*PI/180.0 here, acute.c:2661-2662)
        x_5 = x0 * (b.maxangle * PI / 180.0).cos() + y0 * (b.maxangle * PI / 180.0).sin() + x1
            - x1 * (b.maxangle * PI / 180.0).cos()
            - y1 * (b.maxangle * PI / 180.0).sin();
        y_5 = -x0 * (b.maxangle * PI / 180.0).sin()
            + y0 * (b.maxangle * PI / 180.0).cos()
            + y1
            + x1 * (b.maxangle * PI / 180.0).sin()
            - y1 * (b.maxangle * PI / 180.0).cos();
        // add these to wedges list as lines in order
        wedges[(i * 20 + 20) as usize] = x1;
        wedges[(i * 20 + 21) as usize] = y1;
        wedges[(i * 20 + 22) as usize] = x_5;
        wedges[(i * 20 + 23) as usize] = y_5;

        tempx = x3;
        tempy = y3;
        // LINE #7, #8, #9: (x3,y3) & (x_4,y_4)
        // C: for(j = 1; j < line789; j++){ if(line789 == 1)
        // continue; ... } (acute.c:2668-2670), same shape as the
        // LINE#3-5 loop.
        let mut j = 1;
        while (j as f64) < line789 {
            if line789 == 1.0 {
                j += 1;
                continue;
            }
            // rotate the vector around (petalx,petaly) in ccw by (alpha/3.0)*j degrees
            // (C's code uses (alpha/(line789-1.0))*j, acute.c:2672-2673)
            x_4 = x3 * ((alpha / (line789 - 1.0)) * j as f64).cos()
                - y3 * ((alpha / (line789 - 1.0)) * j as f64).sin()
                + petalx[(i / 2) as usize]
                - petalx[(i / 2) as usize] * ((alpha / (line789 - 1.0)) * j as f64).cos()
                + petaly[(i / 2) as usize] * ((alpha / (line789 - 1.0)) * j as f64).sin();
            y_4 = x3 * ((alpha / (line789 - 1.0)) * j as f64).sin()
                + y3 * ((alpha / (line789 - 1.0)) * j as f64).cos()
                + petaly[(i / 2) as usize]
                - petalx[(i / 2) as usize] * ((alpha / (line789 - 1.0)) * j as f64).sin()
                - petaly[(i / 2) as usize] * ((alpha / (line789 - 1.0)) * j as f64).cos();
            // add these to wedges list as lines in order
            wedges[(i * 20 + 24 + 4 * (j - 1)) as usize] = tempx;
            wedges[(i * 20 + 25 + 4 * (j - 1)) as usize] = tempy;
            wedges[(i * 20 + 26 + 4 * (j - 1)) as usize] = x_4;
            wedges[(i * 20 + 27 + 4 * (j - 1)) as usize] = y_4;
            tempx = x_4;
            tempy = y_4;
            j += 1;
        }
        // LINE #10: (x1,y1) & (x_3,y_3)
        // vector from p to q (C's ux/uy stores, acute.c:2682-2683, are
        // dead and dropped, D24)
        // rotate the vector around p = (x0,y0) in ccw by alpha degrees
        // (C rotates by b->maxangle*PI/180.0 here, acute.c:2685-2686)
        x_6 = x1 * (b.maxangle * PI / 180.0).cos() - y1 * (b.maxangle * PI / 180.0).sin() + x0
            - x0 * (b.maxangle * PI / 180.0).cos()
            + y0 * (b.maxangle * PI / 180.0).sin();
        y_6 = x1 * (b.maxangle * PI / 180.0).sin() + y1 * (b.maxangle * PI / 180.0).cos() + y0
            - x0 * (b.maxangle * PI / 180.0).sin()
            - y0 * (b.maxangle * PI / 180.0).cos();
        // add these to wedges list as lines in order
        wedges[(i * 20 + 36) as usize] = x_6;
        wedges[(i * 20 + 37) as usize] = y_6;
        wedges[(i * 20 + 38) as usize] = x0;
        wedges[(i * 20 + 39) as usize] = y0;

        // IF IT IS THE FIRST ONE, FIND THE CONVEX POLYGON
        if i == 0 {
            // C: switch(howManyPoints){ ... } (acute.c:2693-2784)
            match howManyPoints {
                4 => {
                    // line1 & line2 & line3 & line4
                    line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_2, y_2, &mut p1);
                    line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_5, y_5, &mut p2);
                    line_line_intersection(x0, y0, x_6, y_6, x1, y1, x_5, y_5, &mut p3);
                    line_line_intersection(x0, y0, x_6, y_6, x1, y1, x_2, y_2, &mut p4);
                    if p1[0] == 1.0 && p2[0] == 1.0 && p3[0] == 1.0 && p4[0] == 1.0 {
                        // #0
                        initialConvexPoly[0] = p1[1];
                        initialConvexPoly[1] = p1[2];
                        // #1
                        initialConvexPoly[2] = p2[1];
                        initialConvexPoly[3] = p2[2];
                        // #2
                        initialConvexPoly[4] = p3[1];
                        initialConvexPoly[5] = p3[2];
                        // #3
                        initialConvexPoly[6] = p4[1];
                        initialConvexPoly[7] = p4[2];
                    }
                }
                6 => {
                    // line1 & line2 & line3
                    line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_2, y_2, &mut p1);
                    line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_5, y_5, &mut p2);
                    line_line_intersection(x0, y0, x_6, y_6, x1, y1, x_2, y_2, &mut p3);
                    if p1[0] == 1.0 && p2[0] == 1.0 && p3[0] == 1.0 {
                        // #0
                        initialConvexPoly[0] = p1[1];
                        initialConvexPoly[1] = p1[2];
                        // #1
                        initialConvexPoly[2] = p2[1];
                        initialConvexPoly[3] = p2[2];
                        // #2
                        initialConvexPoly[4] = wedges[(i * 20 + 8) as usize];
                        initialConvexPoly[5] = wedges[(i * 20 + 9) as usize];
                        // #3
                        initialConvexPoly[6] = x3;
                        initialConvexPoly[7] = y3;
                        // #4
                        initialConvexPoly[8] = wedges[(i * 20 + 26) as usize];
                        initialConvexPoly[9] = wedges[(i * 20 + 27) as usize];
                        // #5
                        initialConvexPoly[10] = p3[1];
                        initialConvexPoly[11] = p3[2];
                    }
                }
                8 => {
                    // line1 & line2: p1
                    line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_2, y_2, &mut p1);
                    line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_5, y_5, &mut p2);
                    line_line_intersection(x0, y0, x_6, y_6, x1, y1, x_2, y_2, &mut p3);
                    if p1[0] == 1.0 && p2[0] == 1.0 && p3[0] == 1.0 {
                        // #0
                        initialConvexPoly[0] = p1[1];
                        initialConvexPoly[1] = p1[2];
                        // #1
                        initialConvexPoly[2] = p2[1];
                        initialConvexPoly[3] = p2[2];
                        // #2
                        initialConvexPoly[4] = wedges[(i * 20 + 12) as usize];
                        initialConvexPoly[5] = wedges[(i * 20 + 13) as usize];
                        // #3
                        initialConvexPoly[6] = wedges[(i * 20 + 8) as usize];
                        initialConvexPoly[7] = wedges[(i * 20 + 9) as usize];
                        // #4
                        initialConvexPoly[8] = x3;
                        initialConvexPoly[9] = y3;
                        // #5
                        initialConvexPoly[10] = wedges[(i * 20 + 26) as usize];
                        initialConvexPoly[11] = wedges[(i * 20 + 27) as usize];
                        // #6
                        initialConvexPoly[12] = wedges[(i * 20 + 30) as usize];
                        initialConvexPoly[13] = wedges[(i * 20 + 31) as usize];
                        // #7
                        initialConvexPoly[14] = p3[1];
                        initialConvexPoly[15] = p3[2];
                    }
                }
                10 => {
                    // line1 & line2: p1
                    line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_2, y_2, &mut p1);
                    line_line_intersection(x0, y0, x_1, y_1, x1, y1, x_5, y_5, &mut p2);
                    line_line_intersection(x0, y0, x_6, y_6, x1, y1, x_2, y_2, &mut p3);
                    if p1[0] == 1.0 && p2[0] == 1.0 && p3[0] == 1.0 {
                        // #0
                        initialConvexPoly[0] = p1[1];
                        initialConvexPoly[1] = p1[2];
                        // #1
                        initialConvexPoly[2] = p2[1];
                        initialConvexPoly[3] = p2[2];
                        // #2
                        initialConvexPoly[4] = wedges[(i * 20 + 16) as usize];
                        initialConvexPoly[5] = wedges[(i * 20 + 17) as usize];
                        // #3
                        initialConvexPoly[6] = wedges[(i * 20 + 12) as usize];
                        initialConvexPoly[7] = wedges[(i * 20 + 13) as usize];
                        // #4
                        initialConvexPoly[8] = wedges[(i * 20 + 8) as usize];
                        initialConvexPoly[9] = wedges[(i * 20 + 9) as usize];
                        // #5
                        initialConvexPoly[10] = x3;
                        initialConvexPoly[11] = y3;
                        // #6
                        initialConvexPoly[12] = wedges[(i * 20 + 28) as usize];
                        initialConvexPoly[13] = wedges[(i * 20 + 29) as usize];
                        // #7
                        initialConvexPoly[14] = wedges[(i * 20 + 32) as usize];
                        initialConvexPoly[15] = wedges[(i * 20 + 33) as usize];
                        // #8
                        initialConvexPoly[16] = wedges[(i * 20 + 34) as usize];
                        initialConvexPoly[17] = wedges[(i * 20 + 35) as usize];
                        // #9
                        initialConvexPoly[18] = p3[1];
                        initialConvexPoly[19] = p3[2];
                    }
                }
                // C's switch has no default arm (acute.c:2693-2784);
                // the branch tree above assigns 4, 6, 8 or 10 on every
                // path.
                _ => unreachable!("howManyPoints is 4, 6, 8 or 10 (acute.c:2618-2642)"),
            }
        }

        x0 = x1;
        y0 = y1;
        x1 = x2;
        y1 = y2;
    }
    // HALF PLANE INTERSECTION: START SPLITTING THE INITIAL POLYGON TO FIND FEASIBLE REGION
    if numpoints != 0 {
        // first intersect the opposite located ones
        s = (numpoints - 1) / 2 + 1;
        flag = 0;
        count = 0;
        i = 1;
        // C: num = howManyPoints; (acute.c:2799)
        num = howManyPoints;
        for j in (0..40).step_by(4) {
            // in order to skip non-existent lines
            if howManyPoints == 4 && (j == 8 || j == 12 || j == 16 || j == 24 || j == 28 || j == 32)
            {
                continue;
            } else if howManyPoints == 6 && (j == 12 || j == 16 || j == 28 || j == 32) {
                continue;
            } else if howManyPoints == 8 && (j == 16 || j == 32) {
                continue;
            }
            numpolypoints = half_plane_intersection(
                num,
                initialConvexPoly,
                wedges[(40 * s + j) as usize],
                wedges[(40 * s + 1 + j) as usize],
                wedges[(40 * s + 2 + j) as usize],
                wedges[(40 * s + 3 + j) as usize],
            );
            if numpolypoints == 0 {
                return 0;
            } else {
                num = numpolypoints;
            }
        }
        count += 1;
        while count < numpoints - 1 {
            for j in (0..40).step_by(4) {
                // in order to skip non-existent lines
                if howManyPoints == 4
                    && (j == 8 || j == 12 || j == 16 || j == 24 || j == 28 || j == 32)
                {
                    continue;
                } else if howManyPoints == 6 && (j == 12 || j == 16 || j == 28 || j == 32) {
                    continue;
                } else if howManyPoints == 8 && (j == 16 || j == 32) {
                    continue;
                }
                numpolypoints = half_plane_intersection(
                    num,
                    initialConvexPoly,
                    wedges[(40 * (i + s * flag) + j) as usize],
                    wedges[(40 * (i + s * flag) + 1 + j) as usize],
                    wedges[(40 * (i + s * flag) + 2 + j) as usize],
                    wedges[(40 * (i + s * flag) + 3 + j) as usize],
                );
                if numpolypoints == 0 {
                    return 0;
                } else {
                    num = numpolypoints;
                }
            }
            i += flag;
            flag = (flag + 1) % 2;
            count += 1;
        }
        // IF THERE IS A FEASIBLE INTERSECTION POLYGON, FIND ITS CENTROID AS THE NEW LOCATION
        find_poly_centroid(numpolypoints, initialConvexPoly, newloc);

        // C: if(b->maxangle != 0.0){ ... }else{ ... } (acute.c:2846-2902)
        if b.maxangle != 0.0 {
            numBadTriangle = 0;
            for j in (0..numpoints * 2 - 2).step_by(2) {
                if test_triangle_angle(
                    b,
                    newloc[0],
                    newloc[1],
                    points[j as usize],
                    points[j as usize + 1],
                    points[j as usize + 2],
                    points[j as usize + 3],
                ) != 0
                {
                    numBadTriangle += 1;
                }
            }
            if test_triangle_angle(
                b,
                newloc[0],
                newloc[1],
                points[0],
                points[1],
                points[(numpoints * 2 - 2) as usize],
                points[(numpoints * 2 - 1) as usize],
            ) != 0
            {
                numBadTriangle += 1;
            }

            if numBadTriangle == 0 {
                return 1;
            }

            // C: n = (numpoints <= 2) ? 20 : 30; (acute.c:2862)
            n = if numpoints <= 2 { 20 } else { 30 };
            // try points other than centroid
            // C: for(k = 0; k < 2*numpoints; k = k+2){ ... } (acute.c:2864)
            for k in (0..2 * numpoints).step_by(2) {
                // C: for(e = 1; e < n; e = e + 1){ ... } (acute.c:2865)
                for e in 1..n {
                    newloc[0] = 0.0;
                    newloc[1] = 0.0;
                    // C reuses i (the halfplane-walk local, dead since
                    // the while loop); the loop binding shadows it.
                    for i in (0..2 * numpoints).step_by(2) {
                        // C: weight = 1.0/numpoints; (acute.c:2868)
                        weight = 1.0 / numpoints as f64;
                        if i == k {
                            // C: newloc[0] = newloc[0] + 0.1*e*weight*points[i];
                            // (acute.c:2870-2871)
                            newloc[0] = newloc[0] + 0.1 * e as f64 * weight * points[i as usize];
                            newloc[1] =
                                newloc[1] + 0.1 * e as f64 * weight * points[i as usize + 1];
                        } else {
                            // C: weight = (1.0 - 0.1*e*weight)/(double)(numpoints - 1.0);
                            // (acute.c:2873)
                            weight = (1.0 - 0.1 * e as f64 * weight) / (numpoints as f64 - 1.0);
                            // C: newloc[0] = newloc[0] + weight*points[i]; (acute.c:2875-2876)
                            newloc[0] = newloc[0] + weight * points[i as usize];
                            newloc[1] = newloc[1] + weight * points[i as usize + 1];
                        }
                    }
                    numBadTriangle = 0;
                    for j in (0..numpoints * 2 - 2).step_by(2) {
                        if test_triangle_angle(
                            b,
                            newloc[0],
                            newloc[1],
                            points[j as usize],
                            points[j as usize + 1],
                            points[j as usize + 2],
                            points[j as usize + 3],
                        ) != 0
                        {
                            numBadTriangle += 1;
                        }
                    }
                    if test_triangle_angle(
                        b,
                        newloc[0],
                        newloc[1],
                        points[0],
                        points[1],
                        points[(numpoints * 2 - 2) as usize],
                        points[(numpoints * 2 - 1) as usize],
                    ) != 0
                    {
                        numBadTriangle += 1;
                    }

                    if numBadTriangle == 0 {
                        return 1;
                    }
                }
            }
        } else {
            return 1;
        }
    }

    // freeing done by acute memory pool (acute.c:2905-2911)
    0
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

    #[test]
    fn wedge_without_max_angle_finds_the_feasible_region() {
        // The unit-square ring at -q20: the origin sees every ring
        // edge at 90 degrees, well inside every petal (>= 20) and
        // every petal-chord halfplane, so the wedge intersection is
        // nonempty and its centroid is a feasible new location
        // (return 1, acute.c:2471).
        let b = behavior_q(20.0);
        let mut pool = AcutePool::new(20);
        let square = [1.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, -1.0];
        let mut newloc = [0.0f64; 2];
        assert_eq!(
            get_wedge_intersection_without_max_angle(&mut pool, &b, 4, &square, &mut newloc),
            1
        );
        // The centroid lies inside the ring (the feasible region is a
        // convex piece around the origin), never out at a petal tip.
        assert!(newloc[0].abs() < 1.0 && newloc[1].abs() < 1.0);
        // numpoints = 4 stays below the pool's size: no resize.
        assert_eq!(pool.size, 20);
    }

    #[test]
    fn wedge_without_max_angle_fixedarea_falls_through() {
        // C's fixedarea arm is entirely commented out (acute.c:2451-2464):
        // even when the region exists, a fixedarea run falls
        // through to the final return 0. Pinned on the same feasible
        // square ring as the found case.
        let mut b = behavior_q(20.0);
        b.fixedarea = true;
        let mut pool = AcutePool::new(20);
        let square = [1.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, -1.0];
        let mut newloc = [0.0f64; 2];
        assert_eq!(
            get_wedge_intersection_without_max_angle(&mut pool, &b, 4, &square, &mut newloc),
            0
        );
    }

    #[test]
    fn wedge_without_max_angle_infeasible_star_returns_zero() {
        // -q89 on the unit-square ring: the min-angle wedges collapse
        // to slivers hugging each edge; slivers of distinct edges do
        // not overlap, so a halfPlaneIntersection cut empties the
        // polygon and the walk returns 0 (acute.c:2429-2430, 2438-2439).
        let b = behavior_q(89.0);
        let mut pool = AcutePool::new(20);
        let square = [1.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, -1.0];
        let mut newloc = [0.0f64; 2];
        assert_eq!(
            get_wedge_intersection_without_max_angle(&mut pool, &b, 4, &square, &mut newloc),
            0
        );
    }

    #[test]
    fn wedge_with_max_angle_four_point_case() {
        // alpha = 2*80 + 20 - 180 = 0: the 4-point case (acute.c:2617-2623),
        // only angle lines plus the two max-angle lines. The
        // hexagon ring (unit edges) is seen from the origin at 60
        // degrees, inside [20, 80] for every edge: the region exists,
        // and the centroid's triangles against every star edge pass
        // the testTriangleAngle scan (min 60 > 20, max 60 < 80), so
        // the scan accepts it without the k/e alternatives.
        let b = behavior_q_u(20.0, 80.0);
        let mut pool = AcutePool::new(20);
        let s = (3.0f64).sqrt() / 2.0;
        let hexagon = [
            1.0, 0.0, //
            0.5, s, //
            -0.5, s, //
            -1.0, 0.0, //
            -0.5, -s, //
            0.5, -s,
        ];
        let mut newloc = [0.0f64; 2];
        assert_eq!(
            get_wedge_intersection_with_max_angle(&mut pool, &b, 6, &hexagon, &mut newloc),
            1
        );
        assert!(newloc[0].abs() < 1.0 && newloc[1].abs() < 1.0);
        assert_eq!(pool.size, 20);
    }

    #[test]
    fn wedge_with_max_angle_ten_point_case() {
        // alpha = 2*140 + 20 - 180 = 120: the 10-point case
        // (acute.c:2636-2642): the full wedge with eight petal-chord lines and
        // the max-angle lines at 140. The hexagon ring passes the
        // same way (60 degrees against [20, 140]).
        let b = behavior_q_u(20.0, 140.0);
        let mut pool = AcutePool::new(20);
        let s = (3.0f64).sqrt() / 2.0;
        let hexagon = [
            1.0, 0.0, //
            0.5, s, //
            -0.5, s, //
            -1.0, 0.0, //
            -0.5, -s, //
            0.5, -s,
        ];
        let mut newloc = [0.0f64; 2];
        assert_eq!(
            get_wedge_intersection_with_max_angle(&mut pool, &b, 6, &hexagon, &mut newloc),
            1
        );
        assert!(newloc[0].abs() < 1.0 && newloc[1].abs() < 1.0);
    }
}
